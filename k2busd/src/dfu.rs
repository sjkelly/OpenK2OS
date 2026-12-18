//! Guarded CH32V303CBT6 motor DFU tooling for Creality K2 / K2 Plus (`023` axis `230,400`
//! RS485 `0xFD`/`0xF0` bootloader and `022` extruder `115,200` `nozzle_mcu` `0x04FB` bridge).
//!
//! Strictly validates `+0x200` CRC-16/BUYPASS image headers, RISC-V reset/vector tables, and
//! `022` vs `023` shunt variant matching BEFORE sending a single bootloader byte, NEVER sends
//! `0x06` private flash erase on motors, and requires explicit `--execute` for live writes.

use std::fs;
use std::time::{Duration, Instant};

use serde::Serialize;

use crate::proto::{
    build_frame, decode_k2foc_err_detail, find_reply, is_motor_addr, parse_frame, K2FocErrDetail,
    ParsedFrame, FUNC_ERR_DETAIL, FUNC_RS485_ADDR, FUNC_VERSION,
};
use crate::serial::{PollRead, SerialPort};

pub const DFU_HEAD_ACK: u8 = 0x75;
pub const DFU_END_ACK: u8 = 0x20;
pub const DFU_ADDR_BOOT_DEFAULT: u8 = 0xFD;
pub const DFU_ADDR_ASSIGNED_DEFAULT: u8 = 0x85;
pub const DFU_FUNC_BOOT_GET_UID: u8 = 0xA1;
pub const DFU_FUNC_BOOT_ASSIGN_ADDR: u8 = 0xA0;
pub const DFU_FUNC_BOOT_IAP: u8 = 0xF0;
pub const DFU_FUNC_BOOT_PRIVATE_ERASE_FORBIDDEN: u8 = 0x06;
pub const DFU_FUNC_RUNTIME_ENTER_BOOT: u8 = 0x0B;

pub const APP_ICODE_BASE: u32 = 0x0000_3000;
pub const APP_FLASH_BASE: u32 = 0x0800_3000;
pub const MAX_APP_BYTES: usize = 120 * 1024;
pub const MIN_IMAGE_BYTES: usize = 0x220;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum DfuVariant {
    Axis023,
    Extruder022,
}

impl DfuVariant {
    pub fn parse(s: &str) -> Result<Self, String> {
        match s.trim() {
            "023" | "axis" | "axis_023" => Ok(Self::Axis023),
            "022" | "extruder" | "extruder_022" => Ok(Self::Extruder022),
            other => Err(format!(
                "invalid DFU variant {other:?} (expected 023 or 022)"
            )),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct DfuImageInfo {
    pub size_bytes: usize,
    pub version_tag: String,
    pub stored_crc16: u16,
    pub embedded_len: u32,
    pub vector_base_hex: String,
    pub variant: Option<DfuVariant>,
    pub strict_entry_nops: bool,
    pub is_stock_rollback: bool,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct InspectOpts {
    pub expected_variant: Option<DfuVariant>,
    pub allow_stock_rollback: bool,
}

/// MSB-first CRC-16/BUYPASS (`poly=0x8005`, `init=0x0000`, non-reflected, `xorout=0x0000`).
pub fn crc16_buypass(data: &[u8]) -> u16 {
    let mut crc: u16 = 0x0000;
    for &b in data {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x8005;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

/// Creality `mcu_util` 1-byte checksum: bitwise inverse of the modulo-256 sum of data bytes.
#[inline]
pub fn ones_comp_sum(data: &[u8]) -> u8 {
    !data.iter().fold(0u8, |acc, &b| acc.wrapping_add(b))
}

fn read_u16_le(buf: &[u8], off: usize) -> u16 {
    u16::from_le_bytes([buf[off], buf[off + 1]])
}

fn read_u32_le(buf: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]])
}

/// Strictly validate a raw CH32V303 `.bin` image against the K2 C30 bootloader ABI (`+0x200`
/// header, 12-NOP + EBREAK entry block, Mode-3 vectors, CRC-16/BUYPASS, and `022`/`023` variant).
pub fn inspect_dfu_image(
    data: &[u8],
    expected_variant: Option<DfuVariant>,
) -> Result<DfuImageInfo, String> {
    inspect_dfu_image_with_opts(
        data,
        InspectOpts {
            expected_variant,
            allow_stock_rollback: false,
        },
    )
}

/// Validate a CH32V303 `.bin` image with explicit rollback policy:
/// - Always checks size bounds, `+0x000` JAL, Mode-3 vector bounds, printable tag, zero tail,
///   embedded length, and CRC-16/BUYPASS, and NEVER permits cross-variant (`022` <-> `023`) images.
/// - Allows non-`12xNOP+EBREAK` preambles and stock tags (e.g. `mot2_002_081`) only when
///   `opts.allow_stock_rollback` is explicitly enabled.
pub fn inspect_dfu_image_with_opts(data: &[u8], opts: InspectOpts) -> Result<DfuImageInfo, String> {
    if !(MIN_IMAGE_BYTES..=MAX_APP_BYTES).contains(&data.len()) {
        return Err(format!(
            "image size {} B outside allowed [{}..={}] B",
            data.len(),
            MIN_IMAGE_BYTES,
            MAX_APP_BYTES
        ));
    }

    let w0 = read_u32_le(data, 0x000);
    if (w0 & 0x7F) != 0x6F {
        return Err(format!("+0x000 is not a RISC-V JAL opcode (got 0x{w0:08x})"));
    }
    let strict_entry_nops = (0..12usize).all(|i| read_u32_le(data, 0x004 + i * 4) == 0x0000_0013)
        && read_u32_le(data, 0x034) == 0x0010_0073;
    if !strict_entry_nops && !opts.allow_stock_rollback {
        return Err(
            "+0x004..+0x038 missing 12xNOP+EBREAK entry guard (pass --allow-stock-rollback for stock Creality .bin)"
                .to_string(),
        );
    }

    let mut vector_base: Option<u32> = None;
    for &idx in &[3usize, 14, 39, 41, 45] {
        let v = read_u32_le(data, 0x038 + idx * 4);
        let in_icode = v > APP_ICODE_BASE && v < APP_ICODE_BASE + (data.len() as u32);
        let in_flash = v > APP_FLASH_BASE && v < APP_FLASH_BASE + (data.len() as u32);
        if !in_icode && !in_flash {
            return Err(format!(
                "Mode-3 vector slot {idx} = 0x{v:08x} outside app range"
            ));
        }
        let base = if in_icode {
            APP_ICODE_BASE
        } else {
            APP_FLASH_BASE
        };
        if let Some(prev) = vector_base {
            if prev != base {
                return Err(format!(
                    "Mode-3 vector slot {idx} switches base 0x{prev:08x} -> 0x{base:08x}"
                ));
            }
        } else {
            vector_base = Some(base);
        }
    }

    let raw_tag = &data[0x200..0x20C];
    let trimmed_len = raw_tag.iter().rposition(|&b| b != 0).map_or(0, |i| i + 1);
    if trimmed_len == 0
        || !raw_tag[..trimmed_len]
            .iter()
            .all(|&b| b.is_ascii_graphic() || b == b' ')
    {
        return Err("+0x200..+0x20C version tag is empty or non-ASCII".to_string());
    }
    let version_tag = String::from_utf8_lossy(&raw_tag[..trimmed_len]).into_owned();

    let stored_crc16 = read_u16_le(data, 0x20C);
    let embedded_len = read_u32_le(data, 0x20E);
    if data[0x212..0x220].iter().any(|&b| b != 0) {
        return Err("+0x212..+0x220 reserved header tail is non-zero".to_string());
    }
    if embedded_len as usize != data.len() {
        return Err(format!(
            "unstamped or truncated image: header len {embedded_len} != actual {} B",
            data.len()
        ));
    }

    let mut crc_buf = Vec::with_capacity(data.len());
    crc_buf.extend_from_slice(&data[..0x20C]);
    crc_buf.extend_from_slice(&[0u8; 6]);
    crc_buf.extend_from_slice(&data[0x212..]);
    let computed_crc16 = crc16_buypass(&crc_buf);
    if stored_crc16 != computed_crc16 {
        return Err(format!(
            "+0x20C CRC-16/BUYPASS mismatch: stored 0x{stored_crc16:04x} != computed 0x{computed_crc16:04x}"
        ));
    }

    let variant = if version_tag.contains("022") {
        Some(DfuVariant::Extruder022)
    } else if version_tag.contains("023") || version_tag.contains("021") {
        Some(DfuVariant::Axis023)
    } else {
        None
    };

    let mut is_stock_rollback = false;
    if let Some(exp) = opts.expected_variant {
        match variant {
            Some(v) if v == exp => {}
            Some(_) => {
                return Err(format!(
                    "refusing cross-variant DFU: image tag {version_tag:?} does not match expected {exp:?}"
                ));
            }
            None if opts.allow_stock_rollback => {
                is_stock_rollback = true;
            }
            None => {
                return Err(format!(
                    "refusing unverified/stock tag {version_tag:?} for {exp:?} without --allow-stock-rollback"
                ));
            }
        }
    } else if opts.allow_stock_rollback && (variant.is_none() || !strict_entry_nops) {
        is_stock_rollback = true;
    }

    Ok(DfuImageInfo {
        size_bytes: data.len(),
        version_tag,
        stored_crc16,
        embedded_len,
        vector_base_hex: format!("0x{:08x}", vector_base.unwrap_or(APP_ICODE_BASE)),
        variant,
        strict_entry_nops,
        is_stock_rollback,
    })
}

pub trait DfuPort {
    fn write_all(&mut self, data: &[u8]) -> Result<(), String>;
    fn read_some(&mut self, buf: &mut [u8], timeout_ms: u64) -> Result<usize, String>;
    fn reset_input(&mut self) -> Result<(), String>;
    fn sleep_ms(&mut self, ms: u64);
}

pub struct LinuxDfuPort {
    serial: SerialPort,
}

impl LinuxDfuPort {
    pub fn open(path: &str, baud: u32) -> Result<Self, String> {
        let serial = SerialPort::open(path, baud)
            .map_err(|e| format!("failed to open serial port {path} @ {baud}: {e}"))?;
        Ok(Self { serial })
    }
}

impl DfuPort for LinuxDfuPort {
    fn write_all(&mut self, data: &[u8]) -> Result<(), String> {
        self.serial
            .write_all_and_drain(data, None)
            .map_err(|e| format!("serial TX error: {e}"))
    }

    fn read_some(&mut self, buf: &mut [u8], timeout_ms: u64) -> Result<usize, String> {
        let deadline = Instant::now() + Duration::from_millis(timeout_ms.max(1));
        match self.serial.poll_read(buf, deadline, None) {
            Ok(PollRead::Data(n)) => Ok(n),
            Ok(PollRead::Timeout | PollRead::Shutdown) => Ok(0),
            Err(e) => Err(format!("serial RX error: {e}")),
        }
    }

    fn reset_input(&mut self) -> Result<(), String> {
        self.serial
            .reset_input_buffer()
            .map_err(|e| format!("serial flush error: {e}"))
    }

    fn sleep_ms(&mut self, ms: u64) {
        std::thread::sleep(Duration::from_millis(ms));
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Axis023ProbeResult {
    pub runtime_addr: u8,
    pub dfu_addr: u8,
    pub chip_uid_hex: String,
    pub boot_version_hex: String,
    pub boot_version_ascii: String,
    pub sector_size_bytes: u32,
    pub exited_to_app: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Extruder022ProbeResult {
    pub transparent_entered: bool,
    pub boot_version_hex: String,
    pub boot_version_ascii: String,
    pub sector_size_hex: String,
    pub sector_size_bytes: u32,
    pub exited_to_app: bool,
}

#[derive(Debug, Clone)]
pub struct Axis023FlashOpts {
    pub runtime_addr: u8,
    pub dfu_addr: u8,
    pub enter_boot: bool,
    pub chunk_size: usize,
    pub allow_stock_rollback: bool,
    pub verify_wake: bool,
    pub dry_run: bool,
}

impl Default for Axis023FlashOpts {
    fn default() -> Self {
        Self {
            runtime_addr: 0x81,
            dfu_addr: DFU_ADDR_ASSIGNED_DEFAULT,
            enter_boot: true,
            chunk_size: 0,
            allow_stock_rollback: false,
            verify_wake: false,
            dry_run: true,
        }
    }
}

#[derive(Debug, Clone)]
pub struct Extruder022FlashOpts {
    pub enter_transparent: bool,
    pub wait_boot_ms: u64,
    pub allow_stock_rollback: bool,
    pub dry_run: bool,
}

impl Default for Extruder022FlashOpts {
    fn default() -> Self {
        Self {
            enter_transparent: true,
            wait_boot_ms: 0,
            allow_stock_rollback: false,
            dry_run: true,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct DfuFlashReport {
    pub ok: bool,
    pub dry_run: bool,
    pub variant: DfuVariant,
    pub image: DfuImageInfo,
    pub bytes_written: usize,
    pub chunks_sent: usize,
    pub sector_size_bytes: u32,
    pub app_started: bool,
    pub verified_version: Option<String>,
    pub verified_err_detail: Option<K2FocErrDetail>,
    pub detail: String,
}

fn format_hex(bytes: &[u8]) -> String {
    let mut s = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        use std::fmt::Write as _;
        let _ = write!(&mut s, "{b:02x}");
    }
    s
}

fn decode_creality_sector_code(code: u8) -> Option<u32> {
    let s = code as i8;
    if s > 0 {
        Some((s as u32) * 1024)
    } else if s < 0 {
        Some((-(s as i32) as u32) * 4)
    } else {
        None
    }
}

fn parse_sector_size_le(payload: &[u8], default_bytes: u32) -> u32 {
    if payload.len() == 2 && payload[1] == !payload[0] {
        return decode_creality_sector_code(payload[0]).unwrap_or(default_bytes);
    }
    if payload.len() == 1 {
        return decode_creality_sector_code(payload[0]).unwrap_or(default_bytes);
    }
    if payload.len() >= 4 {
        let v = read_u32_le(payload, 0);
        if (128..=8192).contains(&v) {
            return v;
        }
    }
    if payload.len() >= 2 {
        let v = read_u16_le(payload, 0) as u32;
        if (128..=8192).contains(&v) {
            return v;
        }
    }
    default_bytes
}

fn validate_023_dfu_addr(dfu_addr: u8) -> Result<(), String> {
    if !is_motor_addr(dfu_addr) && !(0x81..=0x8F).contains(&dfu_addr) {
        return Err(format!(
            "invalid 023 DFU address 0x{dfu_addr:02x} (expected 0x81..=0x8F)"
        ));
    }
    Ok(())
}

fn xfer_rs485_023<P: DfuPort>(
    port: &mut P,
    addr: u8,
    payload: &[u8],
    expect_func: Option<u8>,
    timeout_ms: u64,
) -> Result<ParsedFrame, String> {
    xfer_rs485_023_expect(port, addr, addr, payload, expect_func, timeout_ms)
}

fn xfer_rs485_023_expect<P: DfuPort>(
    port: &mut P,
    tx_addr: u8,
    expect_addr: u8,
    payload: &[u8],
    expect_func: Option<u8>,
    timeout_ms: u64,
) -> Result<ParsedFrame, String> {
    if payload.len() >= 2 && payload[1] == DFU_FUNC_BOOT_PRIVATE_ERASE_FORBIDDEN {
        return Err("safety block: opcode 0x06 private flash erase is forbidden on motors".into());
    }
    let tx = build_frame(tx_addr, payload)?;
    port.reset_input()?;
    port.write_all(&tx)?;

    let mut rx_buf = Vec::new();
    let mut scratch = [0u8; 256];
    let deadline = Instant::now() + Duration::from_millis(timeout_ms.max(10));
    loop {
        if let (Some(frame), _, _) = find_reply(&rx_buf, expect_addr, expect_func, Some(128)) {
            return parse_frame(&frame);
        }
        let now = Instant::now();
        if now >= deadline {
            break;
        }
        let rem_ms = deadline
            .saturating_duration_since(now)
            .as_millis()
            .clamp(1, timeout_ms as u128) as u64;
        let n = port.read_some(&mut scratch, rem_ms)?;
        if n == 0 {
            break;
        }
        rx_buf.extend_from_slice(&scratch[..n]);
    }
    Err(format!(
        "timeout waiting for 0xF7 reply from addr 0x{expect_addr:02x} func {:?} (rx {} B)",
        expect_func.map(|f| format!("0x{f:02x}")),
        rx_buf.len()
    ))
}

fn check_023_iap_ack(frame: &ParsedFrame, allow_end_ack: bool, step: &str) -> Result<(), String> {
    let ack = frame.payload.first().copied();
    let ok = match ack {
        Some(DFU_HEAD_ACK) => true,
        Some(DFU_END_ACK) => allow_end_ack,
        _ => false,
    };
    if !ok {
        return Err(format!(
            "023 IAP {step} rejected (status=0x{:02x}, payload={})",
            frame.status,
            format_hex(&frame.payload)
        ));
    }
    Ok(())
}

/// Command an already-addressed `023` axis bootloader (`dfu_addr`) to jump back into its app (`0xF0 0x02`).
pub fn start_app_axis_023<P: DfuPort>(port: &mut P, dfu_addr: u8) -> Result<(), String> {
    validate_023_dfu_addr(dfu_addr)?;
    let start_rep = xfer_rs485_023(
        port,
        dfu_addr,
        &[0x00, DFU_FUNC_BOOT_IAP, 0x02],
        Some(DFU_FUNC_BOOT_IAP),
        1000,
    )?;
    check_023_iap_ack(&start_rep, false, "start_app")
}

/// Probe a K2/K2 Plus `023` axis bootloader over `230,400` RS485 (`0x0B` optional -> `0xFD 0xA1` ->
/// `0xFD 0xA0` -> `0xF0` version/sector size). Preserves `0x0802_2B00`/`0x0802_2C00` factory pages.
pub fn probe_axis_023<P: DfuPort>(
    port: &mut P,
    runtime_addr: u8,
    enter_boot: bool,
    dfu_addr: u8,
) -> Result<Axis023ProbeResult, String> {
    probe_axis_023_ex(port, runtime_addr, enter_boot, dfu_addr, false)
}

/// Extended `023` axis bootloader probe that optionally exits back to the application (`0xF0 0x02`)
/// without writing or erasing flash, enabling safe read-only pre-flash bootloader handshakes.
pub fn probe_axis_023_ex<P: DfuPort>(
    port: &mut P,
    runtime_addr: u8,
    enter_boot: bool,
    dfu_addr: u8,
    exit_to_app: bool,
) -> Result<Axis023ProbeResult, String> {
    validate_023_dfu_addr(dfu_addr)?;
    if enter_boot {
        if !is_motor_addr(runtime_addr) && !(0x81..=0x8F).contains(&runtime_addr) {
            return Err(format!(
                "invalid runtime motor address 0x{runtime_addr:02x} for 0x0B entry"
            ));
        }
        // Live `023` motors reset via IWDG immediately without replying to `0x0B 0x00`.
        let _ = xfer_rs485_023(
            port,
            runtime_addr,
            &[0x00, DFU_FUNC_RUNTIME_ENTER_BOOT, 0x00],
            Some(DFU_FUNC_RUNTIME_ENTER_BOOT),
            80,
        );
        port.sleep_ms(120);
    }

    let max_attempts = if enter_boot { 12 } else { 4 };
    let mut uid_rep = None;
    let mut last_uid_err = String::new();
    for attempt in 0..max_attempts {
        match xfer_rs485_023(
            port,
            DFU_ADDR_BOOT_DEFAULT,
            &[
                0x00,
                DFU_FUNC_BOOT_GET_UID,
                DFU_ADDR_BOOT_DEFAULT,
                DFU_ADDR_BOOT_DEFAULT,
            ],
            Some(DFU_FUNC_BOOT_GET_UID),
            250,
        ) {
            Ok(rep) => {
                uid_rep = Some(rep);
                break;
            }
            Err(e) => {
                last_uid_err = e;
                if attempt + 1 < max_attempts {
                    port.sleep_ms(100);
                }
            }
        }
    }
    let uid_rep = uid_rep.ok_or(last_uid_err)?;
    let mut uid = [0u8; 12];
    if uid_rep.payload.len() >= 14 {
        // Live `023` bootloader prefixes `[dev_type=0x02, mode=0x01]` before the 12-byte UID.
        uid.copy_from_slice(&uid_rep.payload[2..14]);
    } else if uid_rep.payload.len() == 12 {
        uid.copy_from_slice(&uid_rep.payload[..12]);
    } else {
        return Err(format!(
            "0xFD 0xA1 returned short UID ({} B, expected 12 B or 14 B [dev_type, mode, uid12])",
            uid_rep.payload.len()
        ));
    }

    let mut assign_payload = Vec::with_capacity(15);
    assign_payload.extend_from_slice(&[0x00, DFU_FUNC_BOOT_ASSIGN_ADDR, dfu_addr]);
    assign_payload.extend_from_slice(&uid);
    // TX goes to `0xFD`, while live `023` replies from the newly assigned `dfu_addr` (e.g. `0x85`).
    let _assign_rep = xfer_rs485_023_expect(
        port,
        DFU_ADDR_BOOT_DEFAULT,
        dfu_addr,
        &assign_payload,
        Some(DFU_FUNC_BOOT_ASSIGN_ADDR),
        400,
    )?;

    let ver_rep = xfer_rs485_023(
        port,
        dfu_addr,
        &[0x00, DFU_FUNC_BOOT_IAP, 0x00],
        Some(DFU_FUNC_BOOT_IAP),
        300,
    )?;
    let sec_rep = xfer_rs485_023(
        port,
        dfu_addr,
        &[0x00, DFU_FUNC_BOOT_IAP, 0x03],
        Some(DFU_FUNC_BOOT_IAP),
        300,
    )?;

    if exit_to_app {
        start_app_axis_023(port, dfu_addr)?;
    }

    Ok(Axis023ProbeResult {
        runtime_addr,
        dfu_addr,
        chip_uid_hex: format_hex(&uid),
        boot_version_hex: format_hex(&ver_rep.payload),
        boot_version_ascii: trimmed_ascii_from_slice(&ver_rep.payload),
        sector_size_bytes: parse_sector_size_le(&sec_rep.payload, 1024),
        exited_to_app: exit_to_app,
    })
}

fn trimmed_ascii_from_slice(raw: &[u8]) -> String {
    let len = raw.iter().rposition(|&b| b != 0).map_or(0, |i| i + 1);
    String::from_utf8_lossy(&raw[..len]).into_owned()
}

/// Flash a validated `k2foc-023-axis.bin` (or stock `023` `.bin`) via `230,400` RS485 `0xFD`/`0xF0`.
pub fn flash_axis_023<P: DfuPort>(
    port: &mut P,
    image: &[u8],
    opts: &Axis023FlashOpts,
) -> Result<DfuFlashReport, String> {
    let info = inspect_dfu_image_with_opts(
        image,
        InspectOpts {
            expected_variant: Some(DfuVariant::Axis023),
            allow_stock_rollback: opts.allow_stock_rollback,
        },
    )?;
    if !(opts.chunk_size == 0 || (16..=240).contains(&opts.chunk_size)) {
        return Err(format!(
            "invalid 023 chunk_size {} (expected 0 for auto or 16..=240)",
            opts.chunk_size
        ));
    }
    validate_023_dfu_addr(opts.dfu_addr)?;

    let eff_dry_chunk = if opts.chunk_size == 0 {
        128
    } else {
        opts.chunk_size
    };
    let planned_chunks = image.len().div_ceil(eff_dry_chunk);
    if opts.dry_run {
        return Ok(DfuFlashReport {
            ok: true,
            dry_run: true,
            variant: DfuVariant::Axis023,
            image: info,
            bytes_written: 0,
            chunks_sent: planned_chunks,
            sector_size_bytes: 128,
            app_started: false,
            verified_version: None,
            verified_err_detail: None,
            detail: format!(
                "dry-run validated 023 image ({} B in {} chunks <= {} B); pass --execute to flash addr 0x{:02x}",
                image.len(),
                planned_chunks,
                eff_dry_chunk,
                opts.dfu_addr
            ),
        });
    }

    let probe = probe_axis_023(port, opts.runtime_addr, opts.enter_boot, opts.dfu_addr)?;
    let eff_chunk = if opts.chunk_size == 0 {
        (probe.sector_size_bytes as usize).clamp(16, 240)
    } else {
        opts.chunk_size
    };
    let upd_rep = xfer_rs485_023(
        port,
        opts.dfu_addr,
        &[0x00, DFU_FUNC_BOOT_IAP, 0x01],
        Some(DFU_FUNC_BOOT_IAP),
        2000,
    )?;
    check_023_iap_ack(&upd_rep, false, "update_request")?;

    let len_le = (image.len() as u32).to_le_bytes();
    let len_payload = [
        0x00,
        DFU_FUNC_BOOT_IAP,
        len_le[0],
        len_le[1],
        len_le[2],
        len_le[3],
    ];
    let len_rep = xfer_rs485_023(
        port,
        opts.dfu_addr,
        &len_payload,
        Some(DFU_FUNC_BOOT_IAP),
        2000,
    )?;
    check_023_iap_ack(&len_rep, false, "app_len")?;

    let mut chunks_sent = 0usize;
    let total_chunks = image.len().div_ceil(eff_chunk);
    for (idx, chunk) in image.chunks(eff_chunk).enumerate() {
        let mut payload = Vec::with_capacity(2 + chunk.len());
        payload.extend_from_slice(&[0x00, DFU_FUNC_BOOT_IAP]);
        payload.extend_from_slice(chunk);

        let is_last = idx + 1 == total_chunks;
        let mut last_err = String::new();
        let mut acked = false;
        for _attempt in 0..3 {
            match xfer_rs485_023(
                port,
                opts.dfu_addr,
                &payload,
                Some(DFU_FUNC_BOOT_IAP),
                1000,
            ) {
                Ok(rep) => {
                    check_023_iap_ack(
                        &rep,
                        is_last,
                        &format!("chunk {}/{}", idx + 1, total_chunks),
                    )?;
                    acked = true;
                    break;
                }
                Err(e) => last_err = e,
            }
        }
        if !acked {
            return Err(format!(
                "023 chunk {}/{} failed after retries: {last_err}",
                idx + 1,
                total_chunks
            ));
        }
        chunks_sent += 1;
    }

    start_app_axis_023(port, opts.dfu_addr)?;

    let mut verified_version = None;
    let mut verified_err_detail = None;
    if opts.verify_wake {
        port.sleep_ms(350);
        let wake_frame = build_frame(0xFE, &[0x00, FUNC_RS485_ADDR, 0x01])?;
        let mut ver_rep = None;
        let mut last_ver_err = String::new();
        for attempt in 0..8 {
            port.reset_input()?;
            port.write_all(&wake_frame)?;
            port.sleep_ms(40);
            match xfer_rs485_023(
                port,
                opts.runtime_addr,
                &[0x00, FUNC_VERSION],
                Some(FUNC_VERSION),
                250,
            ) {
                Ok(rep) => {
                    ver_rep = Some(rep);
                    break;
                }
                Err(e) => {
                    last_ver_err = e;
                    if attempt + 1 < 8 {
                        port.sleep_ms(200);
                    }
                }
            }
        }
        let ver_rep = ver_rep.ok_or(last_ver_err)?;
        let actual_ver = trimmed_ascii_from_slice(&ver_rep.payload);
        if actual_ver != info.version_tag {
            return Err(format!(
                "post-flash 0x0F version mismatch on addr 0x{:02x}: got {:?}, expected {:?}",
                opts.runtime_addr, actual_ver, info.version_tag
            ));
        }
        verified_version = Some(actual_ver);
        verified_err_detail = xfer_rs485_023(
            port,
            opts.runtime_addr,
            &[0x00, FUNC_ERR_DETAIL],
            Some(FUNC_ERR_DETAIL),
            200,
        )
        .ok()
        .and_then(|r| decode_k2foc_err_detail(&r).ok());
    }

    Ok(DfuFlashReport {
        ok: true,
        dry_run: false,
        variant: DfuVariant::Axis023,
        image: info,
        bytes_written: image.len(),
        chunks_sent,
        sector_size_bytes: probe.sector_size_bytes,
        app_started: true,
        verified_version,
        verified_err_detail,
        detail: format!(
            "flashed {} B to 023 motor UID {} via dfu_addr 0x{:02x}",
            image.len(),
            probe.chip_uid_hex,
            opts.dfu_addr
        ),
    })
}

fn read_exact_min<P: DfuPort>(
    port: &mut P,
    min_bytes: usize,
    timeout_ms: u64,
) -> Result<Vec<u8>, String> {
    let mut out = Vec::new();
    let mut scratch = [0u8; 64];
    let deadline = Instant::now() + Duration::from_millis(timeout_ms.max(10));
    while out.len() < min_bytes {
        let now = Instant::now();
        if now >= deadline {
            break;
        }
        let rem_ms = deadline
            .saturating_duration_since(now)
            .as_millis()
            .clamp(1, timeout_ms as u128) as u64;
        let n = port.read_some(&mut scratch, rem_ms)?;
        if n == 0 {
            break;
        }
        out.extend_from_slice(&scratch[..n]);
    }
    if out.len() < min_bytes {
        return Err(format!(
            "short 022 UART bootloader reply ({} B, expected >= {min_bytes} B)",
            out.len()
        ));
    }
    Ok(out)
}

fn send_022_cmd_expect_ack<P: DfuPort>(
    port: &mut P,
    tx: &[u8],
    allow_end_ack: bool,
    timeout_ms: u64,
    step: &str,
) -> Result<Vec<u8>, String> {
    port.reset_input()?;
    port.write_all(tx)?;
    let rx = read_exact_min(port, 2, timeout_ms)?;
    let head = rx[0];
    let comp = rx[1];
    let head_ok = head == DFU_HEAD_ACK || (allow_end_ack && head == DFU_END_ACK);
    if !head_ok || comp != !head {
        return Err(format!(
            "022 {step} unexpected ack bytes {} (expected 0x75 0x8a{})",
            format_hex(&rx),
            if allow_end_ack { " or 0x20 0xdf" } else { "" }
        ));
    }
    Ok(rx)
}

/// Exit `nozzle_mcu` transparent bridge (`0x05 0xFA` -> `0x02 0xFD`, matching stock `mcu_update`
/// `-n` + `-e` + `-s` so `0x02 0xFD` is never sent to `022` inside `0x04FB`), or directly start
/// `022`'s application (`0x02 0xFD`) when `exit_transparent` is false.
pub fn start_app_extruder_022<P: DfuPort>(
    port: &mut P,
    exit_transparent: bool,
) -> Result<(), String> {
    if exit_transparent {
        send_022_cmd_expect_ack(port, &[0x05, 0xFA], false, 1000, "exit_transparent")?;
        send_022_cmd_expect_ack(port, &[0x02, 0xFD], false, 1000, "start_nozzle_app")?;
    } else {
        send_022_cmd_expect_ack(port, &[0x02, 0xFD], false, 1000, "start_022_app")?;
    }
    Ok(())
}

/// Probe `022` extruder bootloader at `115,200` 8N1 (`nozzle_mcu` `0x04FB` transparent mode).
pub fn probe_extruder_022<P: DfuPort>(
    port: &mut P,
    enter_transparent: bool,
) -> Result<Extruder022ProbeResult, String> {
    probe_extruder_022_ex(port, enter_transparent, 0, false)
}

fn read_burst_022<P: DfuPort>(
    port: &mut P,
    first_timeout_ms: u64,
    idle_gap_ms: u64,
) -> Result<Vec<u8>, String> {
    let mut out = Vec::new();
    let mut scratch = [0u8; 64];
    let n0 = port.read_some(&mut scratch, first_timeout_ms.max(10))?;
    if n0 == 0 {
        return Ok(out);
    }
    out.extend_from_slice(&scratch[..n0]);
    while out.len() < 256 {
        let cap = (256 - out.len()).min(scratch.len());
        let n = port.read_some(&mut scratch[..cap], idle_gap_ms.max(5))?;
        if n == 0 {
            break;
        }
        out.extend_from_slice(&scratch[..n]);
    }
    Ok(out)
}

fn decode_022_version_ascii(raw: &[u8]) -> String {
    if raw.len() >= 2 && raw[raw.len() - 1] == ones_comp_sum(&raw[..raw.len() - 1]) {
        trimmed_ascii_from_slice(&raw[..raw.len() - 1])
    } else {
        trimmed_ascii_from_slice(raw)
    }
}

fn handshake_022_nozzle<P: DfuPort>(port: &mut P, wait_boot_ms: u64) -> Result<(), String> {
    let start = Instant::now();
    let max_attempts = if wait_boot_ms == 0 {
        1usize
    } else {
        ((wait_boot_ms / 25).max(8)) as usize
    };
    let mut attempt = 0usize;
    loop {
        attempt += 1;
        port.reset_input()?;
        port.write_all(&[DFU_HEAD_ACK])?;
        let rx = read_burst_022(port, 40, 15)?;
        // Live `nozzle_mcu` replies with 1 byte `[0x75]` (ignoring power-on `0x00` glitch bytes).
        if rx.contains(&DFU_HEAD_ACK) {
            return Ok(());
        }
        if wait_boot_ms == 0
            || attempt >= max_attempts
            || start.elapsed().as_millis() as u64 >= wait_boot_ms
        {
            return Err(format!(
                "022 nozzle_handshake failed waiting for 0x75 (attempts={attempt}, last_rx={})",
                format_hex(&rx)
            ));
        }
        port.sleep_ms(25);
    }
}

/// Extended `022` extruder bootloader probe supporting a configurable `nozzle_mcu` cold-boot retry
/// window (`wait_boot_ms`) and optional non-destructive exit back to app (`exit_to_app`).
pub fn probe_extruder_022_ex<P: DfuPort>(
    port: &mut P,
    enter_transparent: bool,
    wait_boot_ms: u64,
    exit_to_app: bool,
) -> Result<Extruder022ProbeResult, String> {
    if enter_transparent {
        handshake_022_nozzle(port, wait_boot_ms)?;
        send_022_cmd_expect_ack(port, &[0x04, 0xFB], false, 500, "enter_transparent_0x04fb")?;
    }

    let query_res = (|| -> Result<(Vec<u8>, Vec<u8>), String> {
        let mut ver_rx = Vec::new();
        for round in 0..6 {
            port.reset_input()?;
            port.write_all(&[0x00, 0xFF])?;
            ver_rx = read_burst_022(port, 250, 25)?;
            if ver_rx.len() >= 2 {
                break;
            }
            if round + 1 < 6 {
                // Live `022` inside `0x04FB` requires `0x75` priming after its ~1.1-1.5 s boot delay.
                for _ in 0..10 {
                    port.write_all(&[DFU_HEAD_ACK])?;
                    let _ = read_burst_022(port, 35, 10)?;
                    port.sleep_ms(10);
                }
            }
        }
        if ver_rx.len() < 2 {
            return Err(format!(
                "short 022 UART bootloader version reply ({} B, expected >= 2 B)",
                ver_rx.len()
            ));
        }

        port.reset_input()?;
        port.write_all(&[0x03, 0xFC])?;
        let sec_rx = read_burst_022(port, 500, 25)?;
        if sec_rx.len() < 2 {
            return Err(format!(
                "short 022 UART bootloader sector-size reply ({} B, expected >= 2 B)",
                sec_rx.len()
            ));
        }
        Ok((ver_rx, sec_rx))
    })();

    let (ver_rx, sec_rx) = match query_res {
        Ok(pair) => pair,
        Err(e) => {
            if enter_transparent {
                let _ = send_022_cmd_expect_ack(
                    port,
                    &[0x05, 0xFA],
                    false,
                    500,
                    "cleanup_exit_transparent",
                );
                let _ = send_022_cmd_expect_ack(
                    port,
                    &[0x02, 0xFD],
                    false,
                    500,
                    "cleanup_start_nozzle",
                );
            }
            return Err(e);
        }
    };
    let sector_size = parse_sector_size_le(&sec_rx, 256);

    if exit_to_app {
        start_app_extruder_022(port, enter_transparent)?;
    }

    Ok(Extruder022ProbeResult {
        transparent_entered: enter_transparent,
        boot_version_hex: format_hex(&ver_rx),
        boot_version_ascii: decode_022_version_ascii(&ver_rx),
        sector_size_hex: format_hex(&sec_rx),
        sector_size_bytes: sector_size,
        exited_to_app: exit_to_app,
    })
}

/// Flash a validated `k2foc-022-extruder.bin` over `115,200` 8N1 UART bridged through `nozzle_mcu`.
pub fn flash_extruder_022<P: DfuPort>(
    port: &mut P,
    image: &[u8],
    opts: &Extruder022FlashOpts,
) -> Result<DfuFlashReport, String> {
    let info = inspect_dfu_image_with_opts(
        image,
        InspectOpts {
            expected_variant: Some(DfuVariant::Extruder022),
            allow_stock_rollback: opts.allow_stock_rollback,
        },
    )?;
    let planned_sectors = image.len().div_ceil(256);
    if opts.dry_run {
        return Ok(DfuFlashReport {
            ok: true,
            dry_run: true,
            variant: DfuVariant::Extruder022,
            image: info,
            bytes_written: 0,
            chunks_sent: planned_sectors,
            sector_size_bytes: 256,
            app_started: false,
            verified_version: None,
            verified_err_detail: None,
            detail: format!(
                "dry-run validated 022 image ({} B in {} 256-B sectors); pass --execute to flash",
                image.len(),
                planned_sectors
            ),
        });
    }

    let probe = probe_extruder_022_ex(port, opts.enter_transparent, opts.wait_boot_ms, false)?;
    let sector_sz = (probe.sector_size_bytes as usize).clamp(128, 2048);

    send_022_cmd_expect_ack(port, &[0x01, 0xFE], false, 5000, "update_request")?;

    let len_le = (image.len() as u32).to_le_bytes();
    let len_pkt = [
        len_le[0],
        len_le[1],
        len_le[2],
        len_le[3],
        ones_comp_sum(&len_le),
    ];
    send_022_cmd_expect_ack(port, &len_pkt, false, 5000, "app_len")?;

    let total_sectors = image.len().div_ceil(sector_sz);
    let mut chunks_sent = 0usize;
    for (idx, chunk) in image.chunks(sector_sz).enumerate() {
        let mut pkt = Vec::with_capacity(chunk.len() + 1);
        pkt.extend_from_slice(chunk);
        pkt.push(ones_comp_sum(chunk));
        let is_last = idx + 1 == total_sectors;
        let rx = send_022_cmd_expect_ack(
            port,
            &pkt,
            is_last,
            3000,
            &format!("sector {}/{}", idx + 1, total_sectors),
        )?;
        if is_last && rx[0] == DFU_HEAD_ACK {
            // Matching `mcu_util @ 0x11124` ("wait for mcu update done"): if the bootloader ACKs the
            // final chunk with `0x75 0x8A` before CRC-16 finalization, wait for trailing `0x20 0xDF`.
            let done = if rx.len() >= 4 {
                rx[2..4].to_vec()
            } else if rx.len() == 3 {
                let mut d = vec![rx[2]];
                d.extend_from_slice(&read_exact_min(port, 1, 5000)?);
                d
            } else {
                read_exact_min(port, 2, 5000)?
            };
            if done[0] != DFU_END_ACK || done[1] != !DFU_END_ACK {
                return Err(format!(
                    "022 update_done unexpected ack bytes {} (expected 0x20 0xdf)",
                    format_hex(&done)
                ));
            }
        }
        chunks_sent += 1;
    }

    start_app_extruder_022(port, opts.enter_transparent)?;

    Ok(DfuFlashReport {
        ok: true,
        dry_run: false,
        variant: DfuVariant::Extruder022,
        image: info,
        bytes_written: image.len(),
        chunks_sent,
        sector_size_bytes: sector_sz as u32,
        app_started: true,
        verified_version: None,
        verified_err_detail: None,
        detail: format!(
            "flashed {} B to 022 extruder ({} sectors @ {} B)",
            image.len(),
            chunks_sent,
            sector_sz
        ),
    })
}

fn next_dfu_arg<'a>(args: &'a [String], i: &mut usize, flag: &str) -> Result<&'a str, String> {
    *i += 1;
    args.get(*i)
        .map(|s| s.as_str())
        .ok_or_else(|| format!("missing value for {flag}"))
}

fn parse_u8_radix(raw: &str) -> Result<u8, String> {
    if let Some(hex) = raw.strip_prefix("0x").or_else(|| raw.strip_prefix("0X")) {
        u8::from_str_radix(hex, 16).map_err(|_| format!("invalid hex byte {raw:?}"))
    } else {
        raw.parse::<u8>()
            .map_err(|_| format!("invalid byte {raw:?}"))
    }
}

fn parse_u32_flag(args: &[String], i: &mut usize, flag: &str) -> Result<u32, String> {
    let s = next_dfu_arg(args, i, flag)?;
    s.parse::<u32>().map_err(|_| format!("invalid {flag} {s:?}"))
}

fn parse_u64_flag(args: &[String], i: &mut usize, flag: &str) -> Result<u64, String> {
    let s = next_dfu_arg(args, i, flag)?;
    s.parse::<u64>().map_err(|_| format!("invalid {flag} {s:?}"))
}

/// CLI entrypoint for `k2busd dfu ...`. Returns JSON value for stdout printing.
pub fn run_dfu_cli(args: &[String]) -> Result<serde_json::Value, String> {
    let sub = args.first().map(|s| s.as_str()).ok_or_else(|| {
        "usage: k2busd dfu <inspect|probe-023|start-app-023|flash-023|probe-022|start-app-022|flash-022> ..."
            .to_string()
    })?;
    let rest = &args[1..];

    match sub {
        "inspect" => {
            let mut bin_path: Option<String> = None;
            let mut opts = InspectOpts::default();
            let mut i = 0;
            while i < rest.len() {
                match rest[i].as_str() {
                    "--expected-variant" => {
                        opts.expected_variant = Some(DfuVariant::parse(next_dfu_arg(
                            rest,
                            &mut i,
                            "--expected-variant",
                        )?)?);
                    }
                    "--allow-stock-rollback" => opts.allow_stock_rollback = true,
                    other if other.starts_with('-') => {
                        return Err(format!("unknown dfu inspect option {other:?}"));
                    }
                    other => {
                        if bin_path.is_some() {
                            return Err(format!("unexpected extra argument {other:?}"));
                        }
                        bin_path = Some(other.to_string());
                    }
                }
                i += 1;
            }
            let path = bin_path.ok_or_else(|| {
                "usage: k2busd dfu inspect <bin> [--expected-variant 023|022] [--allow-stock-rollback]"
                    .to_string()
            })?;
            let data = fs::read(&path).map_err(|e| format!("failed to read {path}: {e}"))?;
            let info = inspect_dfu_image_with_opts(&data, opts)?;
            Ok(serde_json::json!({ "ok": true, "image": info }))
        }
        "probe-023" => {
            let mut serial = "/dev/ttyS5".to_string();
            let mut baud = 230_400u32;
            let mut addr = 0x81u8;
            let mut dfu_addr = DFU_ADDR_ASSIGNED_DEFAULT;
            let mut enter_boot = false;
            let mut exit_to_app = false;
            let mut i = 0;
            while i < rest.len() {
                match rest[i].as_str() {
                    "--serial" => serial = next_dfu_arg(rest, &mut i, "--serial")?.to_string(),
                    "--baud" => baud = parse_u32_flag(rest, &mut i, "--baud")?,
                    "--addr" => addr = parse_u8_radix(next_dfu_arg(rest, &mut i, "--addr")?)?,
                    "--dfu-addr" => {
                        dfu_addr = parse_u8_radix(next_dfu_arg(rest, &mut i, "--dfu-addr")?)?
                    }
                    "--enter-boot" => enter_boot = true,
                    "--exit-to-app" => exit_to_app = true,
                    other => return Err(format!("unknown dfu probe-023 option {other:?}")),
                }
                i += 1;
            }
            let mut port = LinuxDfuPort::open(&serial, baud)?;
            let probe = probe_axis_023_ex(&mut port, addr, enter_boot, dfu_addr, exit_to_app)?;
            Ok(serde_json::json!({ "ok": true, "probe": probe }))
        }
        "start-app-023" => {
            let mut serial = "/dev/ttyS5".to_string();
            let mut baud = 230_400u32;
            let mut dfu_addr = DFU_ADDR_ASSIGNED_DEFAULT;
            let mut i = 0;
            while i < rest.len() {
                match rest[i].as_str() {
                    "--serial" => serial = next_dfu_arg(rest, &mut i, "--serial")?.to_string(),
                    "--baud" => baud = parse_u32_flag(rest, &mut i, "--baud")?,
                    "--dfu-addr" => {
                        dfu_addr = parse_u8_radix(next_dfu_arg(rest, &mut i, "--dfu-addr")?)?
                    }
                    other => return Err(format!("unknown dfu start-app-023 option {other:?}")),
                }
                i += 1;
            }
            let mut port = LinuxDfuPort::open(&serial, baud)?;
            start_app_axis_023(&mut port, dfu_addr)?;
            Ok(serde_json::json!({
                "ok": true,
                "variant": DfuVariant::Axis023,
                "dfu_addr": format!("0x{dfu_addr:02x}"),
                "app_started": true,
            }))
        }
        "flash-023" => {
            let mut bin_path: Option<String> = None;
            let mut serial = "/dev/ttyS5".to_string();
            let mut baud = 230_400u32;
            let mut opts = Axis023FlashOpts {
                enter_boot: false,
                ..Axis023FlashOpts::default()
            };
            let mut explicit_dry_run = false;
            let mut explicit_execute = false;
            let mut i = 0;
            while i < rest.len() {
                match rest[i].as_str() {
                    "--serial" => serial = next_dfu_arg(rest, &mut i, "--serial")?.to_string(),
                    "--baud" => baud = parse_u32_flag(rest, &mut i, "--baud")?,
                    "--addr" => {
                        opts.runtime_addr = parse_u8_radix(next_dfu_arg(rest, &mut i, "--addr")?)?
                    }
                    "--dfu-addr" => {
                        opts.dfu_addr = parse_u8_radix(next_dfu_arg(rest, &mut i, "--dfu-addr")?)?
                    }
                    "--chunk-size" => {
                        let s = next_dfu_arg(rest, &mut i, "--chunk-size")?;
                        opts.chunk_size = s
                            .parse::<usize>()
                            .map_err(|_| format!("invalid --chunk-size {s:?}"))?;
                    }
                    "--enter-boot" => opts.enter_boot = true,
                    "--allow-stock-rollback" => opts.allow_stock_rollback = true,
                    "--verify-wake" => opts.verify_wake = true,
                    "--dry-run" => explicit_dry_run = true,
                    "--execute" => explicit_execute = true,
                    other if other.starts_with('-') => {
                        return Err(format!("unknown dfu flash-023 option {other:?}"));
                    }
                    other => {
                        if bin_path.is_some() {
                            return Err(format!("unexpected extra argument {other:?}"));
                        }
                        bin_path = Some(other.to_string());
                    }
                }
                i += 1;
            }
            if explicit_dry_run && explicit_execute {
                return Err("conflicting flags: cannot combine --dry-run and --execute".to_string());
            }
            opts.dry_run = !explicit_execute;
            let path = bin_path.ok_or_else(|| "usage: k2busd dfu flash-023 <bin> [OPTIONS]".to_string())?;
            let data = fs::read(&path).map_err(|e| format!("failed to read {path}: {e}"))?;
            if opts.dry_run {
                let mut dummy = NullDfuPort;
                let report = flash_axis_023(&mut dummy, &data, &opts)?;
                Ok(serde_json::to_value(report).map_err(|e| e.to_string())?)
            } else {
                let mut port = LinuxDfuPort::open(&serial, baud)?;
                let report = flash_axis_023(&mut port, &data, &opts)?;
                Ok(serde_json::to_value(report).map_err(|e| e.to_string())?)
            }
        }
        "probe-022" => {
            let mut serial = "/dev/ttyS3".to_string();
            let mut baud = 115_200u32;
            let mut enter_transparent = true;
            let mut wait_boot_ms = 3_000u64;
            let mut exit_to_app = false;
            let mut i = 0;
            while i < rest.len() {
                match rest[i].as_str() {
                    "--serial" => serial = next_dfu_arg(rest, &mut i, "--serial")?.to_string(),
                    "--baud" => baud = parse_u32_flag(rest, &mut i, "--baud")?,
                    "--no-enter-transparent" => enter_transparent = false,
                    "--wait-boot-ms" => wait_boot_ms = parse_u64_flag(rest, &mut i, "--wait-boot-ms")?,
                    "--exit-to-app" => exit_to_app = true,
                    other => return Err(format!("unknown dfu probe-022 option {other:?}")),
                }
                i += 1;
            }
            let mut port = LinuxDfuPort::open(&serial, baud)?;
            let probe =
                probe_extruder_022_ex(&mut port, enter_transparent, wait_boot_ms, exit_to_app)?;
            Ok(serde_json::json!({ "ok": true, "probe": probe }))
        }
        "start-app-022" => {
            let mut serial = "/dev/ttyS3".to_string();
            let mut baud = 115_200u32;
            let mut exit_transparent = true;
            let mut i = 0;
            while i < rest.len() {
                match rest[i].as_str() {
                    "--serial" => serial = next_dfu_arg(rest, &mut i, "--serial")?.to_string(),
                    "--baud" => baud = parse_u32_flag(rest, &mut i, "--baud")?,
                    "--no-exit-transparent" => exit_transparent = false,
                    other => return Err(format!("unknown dfu start-app-022 option {other:?}")),
                }
                i += 1;
            }
            let mut port = LinuxDfuPort::open(&serial, baud)?;
            start_app_extruder_022(&mut port, exit_transparent)?;
            Ok(serde_json::json!({
                "ok": true,
                "variant": DfuVariant::Extruder022,
                "exit_transparent": exit_transparent,
                "app_started": true,
            }))
        }
        "flash-022" => {
            let mut bin_path: Option<String> = None;
            let mut serial = "/dev/ttyS3".to_string();
            let mut baud = 115_200u32;
            let mut opts = Extruder022FlashOpts {
                wait_boot_ms: 3_000,
                ..Extruder022FlashOpts::default()
            };
            let mut explicit_dry_run = false;
            let mut explicit_execute = false;
            let mut i = 0;
            while i < rest.len() {
                match rest[i].as_str() {
                    "--serial" => serial = next_dfu_arg(rest, &mut i, "--serial")?.to_string(),
                    "--baud" => baud = parse_u32_flag(rest, &mut i, "--baud")?,
                    "--no-enter-transparent" => opts.enter_transparent = false,
                    "--wait-boot-ms" => {
                        opts.wait_boot_ms = parse_u64_flag(rest, &mut i, "--wait-boot-ms")?
                    }
                    "--allow-stock-rollback" => opts.allow_stock_rollback = true,
                    "--dry-run" => explicit_dry_run = true,
                    "--execute" => explicit_execute = true,
                    other if other.starts_with('-') => {
                        return Err(format!("unknown dfu flash-022 option {other:?}"));
                    }
                    other => {
                        if bin_path.is_some() {
                            return Err(format!("unexpected extra argument {other:?}"));
                        }
                        bin_path = Some(other.to_string());
                    }
                }
                i += 1;
            }
            if explicit_dry_run && explicit_execute {
                return Err("conflicting flags: cannot combine --dry-run and --execute".to_string());
            }
            opts.dry_run = !explicit_execute;
            let path = bin_path.ok_or_else(|| "usage: k2busd dfu flash-022 <bin> [OPTIONS]".to_string())?;
            let data = fs::read(&path).map_err(|e| format!("failed to read {path}: {e}"))?;
            if opts.dry_run {
                let mut dummy = NullDfuPort;
                let report = flash_extruder_022(&mut dummy, &data, &opts)?;
                Ok(serde_json::to_value(report).map_err(|e| e.to_string())?)
            } else {
                let mut port = LinuxDfuPort::open(&serial, baud)?;
                let report = flash_extruder_022(&mut port, &data, &opts)?;
                Ok(serde_json::to_value(report).map_err(|e| e.to_string())?)
            }
        }
        other => Err(format!("unknown dfu subcommand {other:?}")),
    }
}

struct NullDfuPort;

impl DfuPort for NullDfuPort {
    fn write_all(&mut self, _data: &[u8]) -> Result<(), String> {
        Ok(())
    }

    fn read_some(&mut self, _buf: &mut [u8], _timeout_ms: u64) -> Result<usize, String> {
        Ok(0)
    }

    fn reset_input(&mut self) -> Result<(), String> {
        Ok(())
    }

    fn sleep_ms(&mut self, _ms: u64) {}
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;

    fn make_valid_bin(tag: &str, total_len: usize, use_flash_alias: bool) -> Vec<u8> {
        let mut buf = vec![0u8; total_len];
        buf[0x000..0x004].copy_from_slice(&0x2200_006Fu32.to_le_bytes());
        for i in 0..12usize {
            buf[0x004 + i * 4..0x008 + i * 4].copy_from_slice(&0x0000_0013u32.to_le_bytes());
        }
        buf[0x034..0x038].copy_from_slice(&0x0010_0073u32.to_le_bytes());
        let base = if use_flash_alias {
            APP_FLASH_BASE
        } else {
            APP_ICODE_BASE
        };
        for &idx in &[3usize, 14, 39, 41, 45] {
            buf[0x038 + idx * 4..0x03C + idx * 4].copy_from_slice(&(base + 0x240).to_le_bytes());
        }
        let tag_bytes = tag.as_bytes();
        let n = tag_bytes.len().min(12);
        buf[0x200..0x200 + n].copy_from_slice(&tag_bytes[..n]);
        buf[0x20E..0x212].copy_from_slice(&(total_len as u32).to_le_bytes());
        let mut masked = buf.clone();
        masked[0x20C..0x212].fill(0);
        let crc = crc16_buypass(&masked);
        buf[0x20C..0x20E].copy_from_slice(&crc.to_le_bytes());
        buf
    }

    fn build_reply_frame(addr: u8, status: u8, func: u8, payload: &[u8]) -> Vec<u8> {
        let mut inner = Vec::with_capacity(2 + payload.len());
        inner.push(status);
        inner.push(func);
        inner.extend_from_slice(payload);
        build_frame(addr, &inner).unwrap()
    }

    #[derive(Default)]
    struct MockAxis023Port {
        assigned_dfu_addr: u8,
        expected_len: usize,
        received_image: Vec<u8>,
        app_started: bool,
        saw_forbidden_0x06: bool,
        inject_chunk_timeout_once: bool,
        drop_a1_attempts: usize,
        legacy_12b_uid: bool,
        force_nak_on_update: bool,
        wake_seen: bool,
        runtime_version_tag: String,
        err_detail_payload: Option<Vec<u8>>,
        rx_queue: VecDeque<u8>,
        uid: [u8; 12],
    }

    impl MockAxis023Port {
        fn new(uid: [u8; 12]) -> Self {
            Self {
                uid,
                inject_chunk_timeout_once: true,
                runtime_version_tag: "k2foc_03_023".to_string(),
                ..Self::default()
            }
        }

        fn push_reply(&mut self, addr: u8, func: u8, payload: &[u8]) {
            let f = build_reply_frame(addr, 0x00, func, payload);
            self.rx_queue.extend(f);
        }
    }

    impl DfuPort for MockAxis023Port {
        fn write_all(&mut self, data: &[u8]) -> Result<(), String> {
            let parsed = parse_frame(data)?;
            if parsed.func == DFU_FUNC_BOOT_PRIVATE_ERASE_FORBIDDEN {
                self.saw_forbidden_0x06 = true;
            }
            match (parsed.addr, parsed.func) {
                (0x81..=0x84, DFU_FUNC_RUNTIME_ENTER_BOOT) => {
                    // Live `023` resets immediately via IWDG without replying to `0x0B 0x00`.
                }
                (DFU_ADDR_BOOT_DEFAULT, DFU_FUNC_BOOT_GET_UID) => {
                    if self.drop_a1_attempts > 0 {
                        self.drop_a1_attempts -= 1;
                        return Ok(());
                    }
                    if self.legacy_12b_uid {
                        let uid = self.uid;
                        self.push_reply(DFU_ADDR_BOOT_DEFAULT, DFU_FUNC_BOOT_GET_UID, &uid);
                    } else {
                        let mut p = Vec::with_capacity(14);
                        p.extend_from_slice(&[0x02, 0x01]);
                        p.extend_from_slice(&self.uid);
                        self.push_reply(DFU_ADDR_BOOT_DEFAULT, DFU_FUNC_BOOT_GET_UID, &p);
                    }
                }
                (DFU_ADDR_BOOT_DEFAULT, DFU_FUNC_BOOT_ASSIGN_ADDR) => {
                    assert_eq!(&parsed.payload[1..13], &self.uid);
                    self.assigned_dfu_addr = parsed.payload[0];
                    let a = self.assigned_dfu_addr;
                    let mut p = Vec::with_capacity(14);
                    p.extend_from_slice(&[0x02, 0x01]);
                    p.extend_from_slice(&self.uid);
                    // Live `023` replies from the newly assigned `dfu_addr` (NOT `0xFD`).
                    self.push_reply(a, DFU_FUNC_BOOT_ASSIGN_ADDR, &p);
                }
                (addr, DFU_FUNC_BOOT_IAP) if addr == self.assigned_dfu_addr => {
                    if self.expected_len == 0 && parsed.payload.len() == 1 {
                        match parsed.payload[0] {
                            0x00 => {
                                self.push_reply(addr, DFU_FUNC_BOOT_IAP, b"mot0_023_C30-mot2_002_081")
                            }
                            0x03 => {
                                self.push_reply(addr, DFU_FUNC_BOOT_IAP, &[0xE0]);
                            }
                            0x01 => {
                                if self.force_nak_on_update {
                                    self.push_reply(addr, DFU_FUNC_BOOT_IAP, &[0x1F]);
                                } else {
                                    self.push_reply(addr, DFU_FUNC_BOOT_IAP, &[DFU_HEAD_ACK]);
                                }
                            }
                            0x02 => {
                                self.app_started = true;
                                self.push_reply(addr, DFU_FUNC_BOOT_IAP, &[DFU_HEAD_ACK]);
                            }
                            other => panic!("unexpected 1-B IAP subcmd 0x{other:02x}"),
                        }
                    } else if self.expected_len == 0 && parsed.payload.len() == 4 {
                        self.expected_len = read_u32_le(&parsed.payload, 0) as usize;
                        self.push_reply(addr, DFU_FUNC_BOOT_IAP, &[DFU_HEAD_ACK]);
                    } else if parsed.payload == [0x02]
                        && self.received_image.len() >= self.expected_len
                    {
                        self.app_started = true;
                        self.push_reply(addr, DFU_FUNC_BOOT_IAP, &[DFU_HEAD_ACK]);
                    } else {
                        if self.inject_chunk_timeout_once {
                            self.inject_chunk_timeout_once = false;
                            return Ok(());
                        }
                        self.received_image.extend_from_slice(&parsed.payload);
                        let ack = if self.received_image.len() >= self.expected_len {
                            DFU_END_ACK
                        } else {
                            DFU_HEAD_ACK
                        };
                        self.push_reply(addr, DFU_FUNC_BOOT_IAP, &[ack]);
                    }
                }
                (0xFE, FUNC_RS485_ADDR) if parsed.payload == [0x01] => {
                    self.wake_seen = true;
                }
                (0x81..=0x84, FUNC_VERSION) => {
                    let mut p = [0u8; 12];
                    let bytes = self.runtime_version_tag.as_bytes();
                    let n = bytes.len().min(12);
                    p[..n].copy_from_slice(&bytes[..n]);
                    self.push_reply(parsed.addr, FUNC_VERSION, &p);
                }
                (0x81..=0x84, FUNC_ERR_DETAIL) => {
                    if let Some(p) = self.err_detail_payload.clone() {
                        self.push_reply(parsed.addr, FUNC_ERR_DETAIL, &p);
                    }
                }
                other => panic!("unexpected 023 frame {:?}", other),
            }
            Ok(())
        }

        fn read_some(&mut self, buf: &mut [u8], _timeout_ms: u64) -> Result<usize, String> {
            let mut n = 0;
            while n < buf.len() {
                let Some(b) = self.rx_queue.pop_front() else {
                    break;
                };
                buf[n] = b;
                n += 1;
            }
            Ok(n)
        }

        fn reset_input(&mut self) -> Result<(), String> {
            self.rx_queue.clear();
            Ok(())
        }

        fn sleep_ms(&mut self, _ms: u64) {}
    }

    #[derive(Default)]
    struct MockExtruder022Port {
        transparent: bool,
        awaiting_len: bool,
        expected_len: usize,
        received_image: Vec<u8>,
        app_started: bool,
        nozzle_restarted: bool,
        split_final_done_ack: bool,
        rx_queue: VecDeque<u8>,
    }

    impl DfuPort for MockExtruder022Port {
        fn write_all(&mut self, data: &[u8]) -> Result<(), String> {
            if !self.awaiting_len && self.expected_len == 0 && data == [0x75] {
                if !self.transparent {
                    // Live `nozzle_mcu` replies with 1 byte `[0x75]`.
                    self.rx_queue.push_back(DFU_HEAD_ACK);
                }
                return Ok(());
            }
            if !self.transparent && data == [0x04, 0xFB] {
                self.transparent = true;
                self.rx_queue.extend([0x75, 0x8A]);
                return Ok(());
            }
            if data == [0x00, 0xFF] {
                let ver = b"mot2_022_C30-mot2_002_081";
                self.rx_queue.extend(ver);
                self.rx_queue.push_back(ones_comp_sum(ver));
            } else if data == [0x03, 0xFC] {
                self.rx_queue.extend([0xC0, 0x3F]);
            } else if data == [0x01, 0xFE] {
                self.awaiting_len = true;
                self.rx_queue.extend([0x75, 0x8A]);
            } else if self.awaiting_len {
                assert_eq!(data.len(), 5);
                assert_eq!(data[4], ones_comp_sum(&data[..4]));
                self.expected_len = read_u32_le(data, 0) as usize;
                self.awaiting_len = false;
                self.rx_queue.extend([0x75, 0x8A]);
            } else if data == [0x02, 0xFD] && self.received_image.len() >= self.expected_len {
                if self.transparent {
                    self.app_started = true;
                } else {
                    self.nozzle_restarted = true;
                }
                self.rx_queue.extend([0x75, 0x8A]);
            } else if data == [0x05, 0xFA] {
                self.transparent = false;
                self.app_started = true;
                self.rx_queue.extend([0x75, 0x8A]);
            } else {
                let (chunk, csum) = data.split_at(data.len() - 1);
                assert_eq!(csum[0], ones_comp_sum(chunk));
                self.received_image.extend_from_slice(chunk);
                if self.received_image.len() >= self.expected_len {
                    if self.split_final_done_ack {
                        self.rx_queue
                            .extend([DFU_HEAD_ACK, !DFU_HEAD_ACK, DFU_END_ACK, !DFU_END_ACK]);
                    } else {
                        self.rx_queue.extend([DFU_END_ACK, !DFU_END_ACK]);
                    }
                } else {
                    self.rx_queue.extend([DFU_HEAD_ACK, !DFU_HEAD_ACK]);
                }
            }
            Ok(())
        }

        fn read_some(&mut self, buf: &mut [u8], _timeout_ms: u64) -> Result<usize, String> {
            let mut n = 0;
            while n < buf.len() {
                let Some(b) = self.rx_queue.pop_front() else {
                    break;
                };
                buf[n] = b;
                n += 1;
            }
            Ok(n)
        }

        fn reset_input(&mut self) -> Result<(), String> {
            self.rx_queue.clear();
            Ok(())
        }

        fn sleep_ms(&mut self, _ms: u64) {}
    }

    #[test]
    fn crc16_buypass_and_image_validation_guards() {
        assert_eq!(crc16_buypass(b"123456789"), 0xFEE8);
        assert_eq!(ones_comp_sum(&[0x01, 0x02]), 0xFC);
        assert_eq!(DfuVariant::parse("axis").unwrap(), DfuVariant::Axis023);
        assert_eq!(DfuVariant::parse("023").unwrap(), DfuVariant::Axis023);
        assert_eq!(DfuVariant::parse("extruder").unwrap(), DfuVariant::Extruder022);
        assert_eq!(DfuVariant::parse("022").unwrap(), DfuVariant::Extruder022);
        assert!(DfuVariant::parse("999").is_err());

        let valid_023 = make_valid_bin("k2foc_03_023", 1200, false);
        let info = inspect_dfu_image(&valid_023, Some(DfuVariant::Axis023)).unwrap();
        assert_eq!(info.version_tag, "k2foc_03_023");
        assert!(inspect_dfu_image(&valid_023, Some(DfuVariant::Extruder022)).is_err());

        let valid_022_flash = make_valid_bin("k2foc_03_022", 2200, true);
        let info22 = inspect_dfu_image(&valid_022_flash, Some(DfuVariant::Extruder022)).unwrap();
        assert_eq!(info22.vector_base_hex, "0x08003000");

        let custom_tag = make_valid_bin("custom_fw", 1024, false);
        assert_eq!(inspect_dfu_image(&custom_tag, None).unwrap().variant, None);

        // Reject corrupt size, JAL, NOP, EBREAK, vector, mixed vector bases, tag, length, tail, CRC
        assert!(inspect_dfu_image(&[0u8; 64], None).is_err());
        let mut bad = valid_023.clone();
        bad[0] = 0;
        assert!(inspect_dfu_image(&bad, None).is_err());

        bad = valid_023.clone();
        bad[4] = 0;
        assert!(inspect_dfu_image(&bad, None).is_err());

        bad = valid_023.clone();
        bad[0x034] = 0;
        assert!(inspect_dfu_image(&bad, None).is_err());

        bad = valid_023.clone();
        bad[0x038 + 41 * 4..0x03C + 41 * 4].copy_from_slice(&0x2000_2100u32.to_le_bytes());
        assert!(inspect_dfu_image(&bad, None).is_err());

        // Mixed 0x0000_3000 and 0x0800_3000 vector bases rejected
        bad = valid_023.clone();
        bad[0x038 + 41 * 4..0x03C + 41 * 4]
            .copy_from_slice(&(APP_FLASH_BASE + 0x240).to_le_bytes());
        assert!(inspect_dfu_image(&bad, None).is_err());

        // Wrong embedded length at +0x20E
        bad = valid_023.clone();
        bad[0x20E..0x212].copy_from_slice(&999u32.to_le_bytes());
        assert!(inspect_dfu_image(&bad, None).is_err());

        bad = valid_023.clone();
        bad[0x215] = 0xAA;
        assert!(inspect_dfu_image(&bad, None).is_err());

        bad = valid_023.clone();
        bad[0x20C] ^= 0xFF;
        assert!(inspect_dfu_image(&bad, None).is_err());

        bad = valid_023.clone();
        bad[0x200..0x20C].fill(0);
        assert!(inspect_dfu_image(&bad, None).is_err());
    }

    #[test]
    fn mock_axis_023_and_extruder_022_end_to_end_and_error_paths() {
        let img023 = make_valid_bin("k2foc_03_023", 1200, false);
        let uid = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12];

        let mut port023 = MockAxis023Port::new(uid);
        let dry_rep = flash_axis_023(&mut port023, &img023, &Axis023FlashOpts::default()).unwrap();
        assert!(dry_rep.dry_run);
        assert_eq!(port023.received_image.len(), 0);

        let live_opts = Axis023FlashOpts {
            dry_run: false,
            ..Axis023FlashOpts::default()
        };
        let rep = flash_axis_023(&mut port023, &img023, &live_opts).unwrap();
        assert!(rep.ok && rep.app_started && !rep.dry_run);
        assert_eq!(rep.chunks_sent, img023.len().div_ceil(128));
        assert_eq!(rep.sector_size_bytes, 128);
        assert_eq!(port023.received_image, img023);
        assert!(!port023.saw_forbidden_0x06);

        assert!(xfer_rs485_023(&mut port023, 0xFD, &[0x00, 0x06, 0x00], None, 50).is_err());

        let mut nak_port = MockAxis023Port::new(uid);
        nak_port.force_nak_on_update = true;
        assert!(flash_axis_023(&mut nak_port, &img023, &live_opts).is_err());

        let mut bad_opts = live_opts.clone();
        bad_opts.chunk_size = 8;
        assert!(flash_axis_023(&mut port023, &img023, &bad_opts).is_err());
        bad_opts.chunk_size = 48;
        bad_opts.dfu_addr = 0xFD;
        assert!(flash_axis_023(&mut port023, &img023, &bad_opts).is_err());

        // Runtime address 0x01 rejected for 0x0B entry; timeout/NullDfuPort errors handled cleanly
        let mut null_port = NullDfuPort;
        null_port.sleep_ms(0);
        assert!(probe_axis_023(&mut null_port, 0x01, true, 0x85).is_err());
        assert!(probe_axis_023(&mut null_port, 0x81, false, 0x85).is_err());
        assert!(probe_extruder_022(&mut null_port, true).is_err());

        // Short UID response from 0xFD 0xA1 rejected cleanly
        let short_uid_rep = build_reply_frame(DFU_ADDR_BOOT_DEFAULT, 0x00, DFU_FUNC_BOOT_GET_UID, &[1, 2, 3]);
        struct ShortUidPort(VecDeque<u8>);
        impl DfuPort for ShortUidPort {
            fn write_all(&mut self, _d: &[u8]) -> Result<(), String> { Ok(()) }
            fn read_some(&mut self, b: &mut [u8], _t: u64) -> Result<usize, String> {
                let n = b.len().min(self.0.len());
                for dst in b.iter_mut().take(n) { *dst = self.0.pop_front().unwrap(); }
                Ok(n)
            }
            fn reset_input(&mut self) -> Result<(), String> { Ok(()) }
            fn sleep_ms(&mut self, _ms: u64) {}
        }
        assert!(probe_axis_023(&mut ShortUidPort(short_uid_rep.into()), 0x81, false, 0x85).is_err());

        // 022 extruder 1024-B sector + ~sum + 0x04FB transparent bridge roundtrip
        let img022 = make_valid_bin("k2foc_03_022", 2200, false);
        let mut port022 = MockExtruder022Port::default();
        let dry22 =
            flash_extruder_022(&mut port022, &img022, &Extruder022FlashOpts::default()).unwrap();
        assert!(dry22.dry_run);
        let rep22 = flash_extruder_022(
            &mut port022,
            &img022,
            &Extruder022FlashOpts {
                enter_transparent: true,
                dry_run: false,
                ..Extruder022FlashOpts::default()
            },
        )
        .unwrap();
        assert!(rep22.ok && rep22.app_started);
        assert_eq!(rep22.sector_size_bytes, 256);
        assert_eq!(rep22.chunks_sent, img022.len().div_ceil(256));
        assert_eq!(port022.received_image, img022);
        assert!(port022.nozzle_restarted);
        assert!(!port022.transparent);

        // 022 direct (--no-enter-transparent) + split trailing [0x20, 0xDF] done ack + bad ack error branch
        let mut direct_022 = MockExtruder022Port {
            transparent: true,
            split_final_done_ack: true,
            ..MockExtruder022Port::default()
        };
        let rep22_direct = flash_extruder_022(
            &mut direct_022,
            &img022,
            &Extruder022FlashOpts {
                enter_transparent: false,
                dry_run: false,
                ..Extruder022FlashOpts::default()
            },
        )
        .unwrap();
        assert!(rep22_direct.app_started);
        let mut bad_ack_port = ShortUidPort(VecDeque::from([0x1F, 0xE0]));
        assert!(send_022_cmd_expect_ack(&mut bad_ack_port, &[0x75], false, 50, "bad").is_err());

        assert_eq!(parse_sector_size_le(&[0xE0], 1024), 128);
        assert_eq!(parse_sector_size_le(&[0xC0, 0x3F], 1024), 256);
        assert_eq!(parse_sector_size_le(&[0x02, 0xFD], 1024), 2048);
        assert_eq!(parse_sector_size_le(&[0x01, 0xFE], 512), 1024);
        assert_eq!(parse_sector_size_le(&[0x01], 512), 1024);
        assert_eq!(parse_sector_size_le(&[0x00], 512), 512);
        assert_eq!(parse_sector_size_le(&[0x00, 0xFF], 512), 512);
        assert_eq!(parse_sector_size_le(&[0x00, 0x04], 512), 1024);
    }

    #[test]
    fn linux_dfu_port_pty_roundtrip_and_cli_error_paths() {
        // Real POSIX PTY pair exercises LinuxDfuPort::open, write_all, read_some, reset_input, sleep_ms
        let mut master: libc::c_int = -1;
        let mut slave: libc::c_int = -1;
        assert_eq!(
            unsafe {
                libc::openpty(
                    &mut master,
                    &mut slave,
                    std::ptr::null_mut(),
                    std::ptr::null_mut(),
                    std::ptr::null_mut(),
                )
            },
            0
        );
        let slave_name = unsafe {
            let ptr = libc::ptsname(master);
            assert!(!ptr.is_null());
            std::ffi::CStr::from_ptr(ptr).to_string_lossy().into_owned()
        };

        let mut port = LinuxDfuPort::open(&slave_name, 230_400).unwrap();
        port.reset_input().unwrap();
        port.sleep_ms(1);
        port.write_all(&[0x75, 0x8A]).unwrap();

        let mut master_buf = [0u8; 8];
        let r = unsafe {
            libc::read(
                master,
                master_buf.as_mut_ptr() as *mut libc::c_void,
                master_buf.len(),
            )
        };
        assert_eq!(r, 2);
        assert_eq!(&master_buf[..2], &[0x75, 0x8A]);

        let reply = [0xAAu8, 0x55];
        let w = unsafe { libc::write(master, reply.as_ptr() as *const libc::c_void, reply.len()) };
        assert_eq!(w, 2);
        let mut rx = [0u8; 8];
        let n = port.read_some(&mut rx, 200).unwrap();
        assert_eq!(&rx[..n], &[0xAA, 0x55]);
        // Second read times out cleanly returning Ok(0)
        assert_eq!(port.read_some(&mut rx, 15).unwrap(), 0);
        drop(port);
        unsafe {
            libc::close(slave);
            libc::close(master);
        }

        // CLI option & error branches
        assert!(LinuxDfuPort::open("/dev/definitely_missing_k2foc_tty_99", 230_400).is_err());
        assert_eq!(parse_u8_radix("129").unwrap(), 129);
        assert!(parse_u8_radix("nope").is_err());

        let img023 = make_valid_bin("k2foc_03_023", 1024, false);
        let img022 = make_valid_bin("k2foc_03_022", 1024, false);
        let mut dir = std::env::temp_dir();
        dir.push(format!("k2busd_dfu_cli2_{}", std::process::id()));
        let _ = fs::create_dir_all(&dir);
        let p23 = dir.join("fw023.bin");
        let p22 = dir.join("fw022.bin");
        fs::write(&p23, &img023).unwrap();
        fs::write(&p22, &img022).unwrap();

        let to_vec = |s: &[&str]| -> Vec<String> { s.iter().map(|x| (*x).to_string()).collect() };
        assert!(run_dfu_cli(&to_vec(&[
            "flash-023",
            p23.to_str().unwrap(),
            "--serial",
            "/dev/definitely_missing_k2foc_tty_99",
            "--baud",
            "230400",
            "--enter-boot",
            "--execute",
        ]))
        .is_err());
        assert!(run_dfu_cli(&to_vec(&[
            "probe-023",
            "--serial",
            "/dev/definitely_missing_k2foc_tty_99",
            "--baud",
            "230400",
            "--addr",
            "0x81",
            "--dfu-addr",
            "0x85",
            "--enter-boot",
        ]))
        .is_err());
        assert!(run_dfu_cli(&to_vec(&[
            "probe-022",
            "--serial",
            "/dev/definitely_missing_k2foc_tty_99",
            "--baud",
            "115200",
            "--no-enter-transparent",
        ]))
        .is_err());
        assert!(run_dfu_cli(&to_vec(&[
            "flash-022",
            p22.to_str().unwrap(),
            "--serial",
            "/dev/definitely_missing_k2foc_tty_99",
            "--baud",
            "115200",
            "--no-enter-transparent",
            "--execute",
        ]))
        .is_err());
        assert!(run_dfu_cli(&to_vec(&["inspect"])).is_err());
        assert!(run_dfu_cli(&to_vec(&["inspect", p23.to_str().unwrap(), "--bad"])).is_err());
        assert!(run_dfu_cli(&to_vec(&[])).is_err());

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn dfu_cli_inspect_and_dry_run_flags_work() {
        let img023 = make_valid_bin("k2foc_03_023", 1024, false);
        let img022 = make_valid_bin("k2foc_03_022", 1024, false);
        let mut dir = std::env::temp_dir();
        dir.push(format!("k2busd_dfu_test_{}", std::process::id()));
        let _ = fs::create_dir_all(&dir);
        let p23 = dir.join("fw023.bin");
        let p22 = dir.join("fw022.bin");
        fs::write(&p23, &img023).unwrap();
        fs::write(&p22, &img022).unwrap();

        let args_insp: Vec<String> = [
            "inspect",
            p23.to_str().unwrap(),
            "--expected-variant",
            "023",
        ]
        .iter()
        .map(|s| s.to_string())
        .collect();
        let v_insp = run_dfu_cli(&args_insp).unwrap();
        assert_eq!(v_insp["ok"], serde_json::json!(true));

        let args_dry23: Vec<String> = [
            "flash-023",
            p23.to_str().unwrap(),
            "--addr",
            "0x82",
            "--dfu-addr",
            "0x85",
            "--chunk-size",
            "48",
            "--dry-run",
        ]
        .iter()
        .map(|s| s.to_string())
        .collect();
        let v23 = run_dfu_cli(&args_dry23).unwrap();
        assert_eq!(v23["dry_run"], serde_json::json!(true));

        let args_dry22: Vec<String> = ["flash-022", p22.to_str().unwrap(), "--dry-run"]
            .iter()
            .map(|s| s.to_string())
            .collect();
        let v22 = run_dfu_cli(&args_dry22).unwrap();
        assert_eq!(v22["dry_run"], serde_json::json!(true));

        // Conflicting --dry-run + --execute and cross-variant 023->022 must fail cleanly
        let conflict: Vec<String> = [
            "flash-023",
            p23.to_str().unwrap(),
            "--dry-run",
            "--execute",
        ]
        .iter()
        .map(|s| s.to_string())
        .collect();
        assert!(run_dfu_cli(&conflict).is_err());

        let mismatch: Vec<String> = ["flash-022", p23.to_str().unwrap(), "--dry-run"]
            .iter()
            .map(|s| s.to_string())
            .collect();
        assert!(run_dfu_cli(&mismatch).is_err());

        assert_eq!(
            crate::cli_main_args(vec![
                "k2busd".into(),
                "dfu".into(),
                "inspect".into(),
                p23.to_str().unwrap().into(),
                "--expected-variant".into(),
                "023".into(),
            ]),
            0
        );
        assert_eq!(
            crate::cli_main_args(vec!["k2busd".into(), "dfu".into(), "bogus".into()]),
            1
        );

        let _ = fs::remove_dir_all(&dir);
    }

    #[derive(Default)]
    struct Delayed022Port {
        emit_zero_glitch: bool,
        drops_remaining: usize,
        drop_ver_attempts: usize,
        require_prime_0x75: bool,
        seen_transparent_prime: bool,
        inner: MockExtruder022Port,
    }

    impl DfuPort for Delayed022Port {
        fn write_all(&mut self, data: &[u8]) -> Result<(), String> {
            if data == [DFU_HEAD_ACK] && self.emit_zero_glitch {
                self.emit_zero_glitch = false;
                self.inner.rx_queue.push_back(0x00);
                return Ok(());
            }
            if data == [DFU_HEAD_ACK] && !self.inner.transparent && self.drops_remaining > 0 {
                self.drops_remaining -= 1;
                return Ok(());
            }
            if data == [DFU_HEAD_ACK] && self.inner.transparent {
                self.seen_transparent_prime = true;
                return Ok(());
            }
            if data == [0x00, 0xFF] {
                if self.require_prime_0x75 && !self.seen_transparent_prime {
                    return Ok(());
                }
                if self.drop_ver_attempts > 0 {
                    self.drop_ver_attempts -= 1;
                    return Ok(());
                }
            }
            self.inner.write_all(data)
        }
        fn read_some(&mut self, buf: &mut [u8], timeout_ms: u64) -> Result<usize, String> {
            self.inner.read_some(buf, timeout_ms)
        }
        fn reset_input(&mut self) -> Result<(), String> {
            self.inner.reset_input()
        }
        fn sleep_ms(&mut self, ms: u64) {
            self.inner.sleep_ms(ms)
        }
    }

    #[test]
    fn stock_rollback_start_app_boot_retry_and_verify_wake_work() {
        // 1. Construct a synthetic stock `mot2_002_081` image WITHOUT `12xNOP+EBREAK` preamble
        //    on `0x0800_3000` vector base: blocked without `--allow-stock-rollback`, accepted with it,
        //    while cross-variant `k2foc_03_022` on Axis023 is STILL blocked even with `--allow-stock-rollback`!
        let mut stock_bin = make_valid_bin("mot2_002_081", 1200, true);
        stock_bin[0x004..0x008].copy_from_slice(&0x0000_0513u32.to_le_bytes()); // non-NOP opcode
        stock_bin[0x034..0x038].copy_from_slice(&0x0000_0513u32.to_le_bytes()); // non-EBREAK
        let mut masked = stock_bin.clone();
        masked[0x20C..0x212].fill(0);
        let crc = crc16_buypass(&masked);
        stock_bin[0x20C..0x20E].copy_from_slice(&crc.to_le_bytes());

        assert!(inspect_dfu_image(&stock_bin, None).is_err());
        assert!(inspect_dfu_image_with_opts(
            &stock_bin,
            InspectOpts {
                expected_variant: None,
                allow_stock_rollback: true,
            }
        )
        .unwrap()
        .is_stock_rollback);

        let stock_nop_tag = make_valid_bin("mot2_002_081", 1200, true);
        assert!(inspect_dfu_image(&stock_nop_tag, Some(DfuVariant::Axis023)).is_err());
        let roll_23 = inspect_dfu_image_with_opts(
            &stock_bin,
            InspectOpts {
                expected_variant: Some(DfuVariant::Axis023),
                allow_stock_rollback: true,
            },
        )
        .unwrap();
        assert!(roll_23.is_stock_rollback && !roll_23.strict_entry_nops);

        let bin_022 = make_valid_bin("k2foc_03_022", 1024, false);
        assert!(inspect_dfu_image_with_opts(
            &bin_022,
            InspectOpts {
                expected_variant: Some(DfuVariant::Axis023),
                allow_stock_rollback: true,
            },
        )
        .is_err());

        // 2. Non-destructive `probe_axis_023_ex(..., exit_to_app=true)` with delayed `0xA1` retries,
        //    14-byte `[0x02, 0x01, uid12]` payload, `0xA0` reply from `dfu_addr`, `[0xE0]` sector size,
        //    legacy 12-byte UID compatibility, and `flash_axis_023` `--verify-wake`.
        let uid = [0xAA; 12];
        let mut p23 = MockAxis023Port::new(uid);
        p23.drop_a1_attempts = 5;
        let probe_exit = probe_axis_023_ex(&mut p23, 0x81, true, 0x85, true).unwrap();
        assert!(probe_exit.exited_to_app && p23.app_started);
        assert_eq!(probe_exit.sector_size_bytes, 128);
        assert_eq!(probe_exit.boot_version_ascii, "mot0_023_C30-mot2_002_081");
        assert_eq!(probe_exit.chip_uid_hex, "aaaaaaaaaaaaaaaaaaaaaaaa");

        let mut p23_legacy = MockAxis023Port::new(uid);
        p23_legacy.legacy_12b_uid = true;
        let probe_legacy = probe_axis_023_ex(&mut p23_legacy, 0x81, false, 0x85, false).unwrap();
        assert_eq!(probe_legacy.chip_uid_hex, "aaaaaaaaaaaaaaaaaaaaaaaa");

        p23.app_started = false;
        p23.inject_chunk_timeout_once = false;
        let mut ed_p = Vec::new();
        ed_p.extend_from_slice(&0u32.to_le_bytes());
        ed_p.extend_from_slice(&0.0_f32.to_le_bytes());
        ed_p.extend_from_slice(&0x024Bu16.to_le_bytes());
        ed_p.extend_from_slice(&0x1234u16.to_le_bytes());
        ed_p.extend_from_slice(&0x1234u16.to_le_bytes());
        ed_p.extend_from_slice(&2048u16.to_le_bytes());
        ed_p.extend_from_slice(&2048u16.to_le_bytes());
        ed_p.extend_from_slice(&1020u16.to_le_bytes());
        ed_p.extend_from_slice(&24500u16.to_le_bytes());
        ed_p.push(2);
        ed_p.push(1);
        p23.err_detail_payload = Some(ed_p);

        let bin_023 = make_valid_bin("k2foc_03_023", 1200, false);
        let wake_rep = flash_axis_023(
            &mut p23,
            &bin_023,
            &Axis023FlashOpts {
                verify_wake: true,
                dry_run: false,
                ..Axis023FlashOpts::default()
            },
        )
        .unwrap();
        assert!(p23.wake_seen);
        assert_eq!(wake_rep.verified_version.as_deref(), Some("k2foc_03_023"));
        assert!(wake_rep.verified_err_detail.unwrap().boot_confirmed);

        // Version mismatch after wake must return an explicit error
        let mut bad_ver = MockAxis023Port::new(uid);
        bad_ver.runtime_version_tag = "wrong_tag".to_string();
        assert!(flash_axis_023(
            &mut bad_ver,
            &bin_023,
            &Axis023FlashOpts {
                verify_wake: true,
                dry_run: false,
                ..Axis023FlashOpts::default()
            },
        )
        .is_err());

        // 3. `probe_extruder_022_ex` ignores stray `0x00` glitch, handles 1-byte `0x75`,
        //    requires `0x75` priming inside `0x04FB`, retries `[0x00, 0xFF]` while `022` boots,
        //    strips `0xED` checksum, decodes `[0xC0, 0x3F]` as `256` B, and exits via `0x05FA -> 0x02FD`.
        let mut delayed = Delayed022Port {
            emit_zero_glitch: true,
            drops_remaining: 2,
            drop_ver_attempts: 2,
            require_prime_0x75: true,
            seen_transparent_prime: false,
            inner: MockExtruder022Port::default(),
        };
        let p22 = probe_extruder_022_ex(&mut delayed, true, 1500, true).unwrap();
        assert!(p22.exited_to_app);
        assert!(delayed.seen_transparent_prime);
        assert_eq!(p22.boot_version_ascii, "mot2_022_C30-mot2_002_081");
        assert_eq!(p22.sector_size_hex, "c03f");
        assert_eq!(p22.sector_size_bytes, 256);
        assert_eq!(
            decode_022_version_ascii(b"mot2_022_C30-mot2_002_081\xED"),
            "mot2_022_C30-mot2_002_081"
        );
        assert_eq!(decode_022_version_ascii(&[0x01, 0x05]), "\x01\x05");
        assert!(delayed.inner.app_started && delayed.inner.nozzle_restarted && !delayed.inner.transparent);

        // 3b. When `[0x00, 0xFF]` fails permanently inside `0x04FB`, best-effort cleanup exits
        //     transparent mode (`0x05 0xFA`) and restarts `nozzle_mcu` (`0x02 0xFD`).
        let mut cleanup_port = Delayed022Port {
            drop_ver_attempts: usize::MAX,
            inner: MockExtruder022Port::default(),
            ..Delayed022Port::default()
        };
        assert!(probe_extruder_022_ex(&mut cleanup_port, true, 1000, false).is_err());
        assert!(!cleanup_port.inner.transparent);
        assert!(cleanup_port.inner.app_started && cleanup_port.inner.nozzle_restarted);

        // 4. New CLI flags & subcommands: inspect `--allow-stock-rollback`, `start-app-023`, `start-app-022`, `--verify-wake`, `--wait-boot-ms`
        let mut dir = std::env::temp_dir();
        dir.push(format!("k2busd_dfu_roll_{}", std::process::id()));
        let _ = fs::create_dir_all(&dir);
        let stock_path = dir.join("mot0_023_stock.bin");
        fs::write(&stock_path, &stock_bin).unwrap();
        let to_vec = |s: &[&str]| -> Vec<String> { s.iter().map(|x| (*x).to_string()).collect() };

        assert!(run_dfu_cli(&to_vec(&[
            "inspect",
            stock_path.to_str().unwrap(),
            "--expected-variant",
            "023",
        ]))
        .is_err());
        let ok_stock = run_dfu_cli(&to_vec(&[
            "inspect",
            stock_path.to_str().unwrap(),
            "--expected-variant",
            "023",
            "--allow-stock-rollback",
        ]))
        .unwrap();
        assert_eq!(ok_stock["image"]["is_stock_rollback"], serde_json::json!(true));

        let dry_roll23 = run_dfu_cli(&to_vec(&[
            "flash-023",
            stock_path.to_str().unwrap(),
            "--allow-stock-rollback",
            "--verify-wake",
            "--dry-run",
        ]))
        .unwrap();
        assert_eq!(dry_roll23["dry_run"], serde_json::json!(true));

        let dry_roll22 = run_dfu_cli(&to_vec(&[
            "flash-022",
            stock_path.to_str().unwrap(),
            "--wait-boot-ms",
            "2500",
            "--allow-stock-rollback",
            "--dry-run",
        ]))
        .unwrap();
        assert_eq!(dry_roll22["dry_run"], serde_json::json!(true));

        assert!(run_dfu_cli(&to_vec(&[
            "start-app-023",
            "--serial",
            "/dev/definitely_missing_k2foc_tty_99",
            "--baud",
            "230400",
            "--dfu-addr",
            "0x85",
        ]))
        .is_err());
        assert!(run_dfu_cli(&to_vec(&[
            "start-app-022",
            "--serial",
            "/dev/definitely_missing_k2foc_tty_99",
            "--baud",
            "115200",
            "--no-exit-transparent",
        ]))
        .is_err());
        assert!(run_dfu_cli(&to_vec(&[
            "probe-022",
            "--serial",
            "/dev/definitely_missing_k2foc_tty_99",
            "--wait-boot-ms",
            "not_a_num",
        ]))
        .is_err());
        assert!(run_dfu_cli(&to_vec(&[
            "probe-023",
            "--serial",
            "/dev/definitely_missing_k2foc_tty_99",
            "--exit-to-app",
        ]))
        .is_err());
        assert!(run_dfu_cli(&to_vec(&[
            "probe-022",
            "--serial",
            "/dev/definitely_missing_k2foc_tty_99",
            "--wait-boot-ms",
            "100",
            "--exit-to-app",
        ]))
        .is_err());

        let _ = fs::remove_dir_all(&dir);
    }
}
