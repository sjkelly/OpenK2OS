//! RS485 framing and reply validation matching `k2-extras/k2_motor_proto.py`
//! and `k2-extras/k2_motor_bus.py`.
//!
//! Frame layout:
//!   `0xF7 | addr | len | payload... | crc8`
//!   - `len`  = bytes after the `len` byte (`payload.len() + 1`), valid reply `len >= 3`
//!   - `crc8` = poly 0x07, init 0x00, unreflected, xorout 0x00 over `[len, payload...]`

use serde::{Deserialize, Serialize};

pub const PACK_HEAD: u8 = 0xF7;
pub const PACK_LEN_MIN: u8 = 3; // status + func + crc
pub const MOTOR_ADDR_MIN: u8 = 0x81;
pub const MOTOR_ADDR_MAX: u8 = 0x8F;
pub const TENSIONER_ADDR_X: u8 = 0x21;
pub const TENSIONER_ADDR_Y: u8 = 0x22;
/// Belt-tensioner MCUs (`0x21`/`0x22`) use a ~4.5 ms UART idle end-of-frame
/// timer to reset their RX buffer after hearing another device's reply on the
/// shared RS485 bus. Enforce an 8 ms idle gap when switching from any other
/// bus address to a tensioner.
pub const TENSIONER_TURNAROUND_MS: u64 = 8;
/// Stock `mot*_C30-mot2_002_081` configures `USART3_RX` (`DMA1_Channel3`) with
/// a non-circular 100-byte buffer polled in the main loop on `USART_FLAG_IDLE`.
/// Host TX frames to motor/broadcast addresses must never exceed 100 wire bytes
/// (`payload.len() <= 96`), and any `>= 100`-byte motor reply (`0x15`/`0x16`
/// 167-byte snapshots) requires a post-reply bus-idle settle window so peer
/// motors clear `USART_FLAG_ORE` and reload `DMA1_Channel3` before the next TX.
pub const MOTOR_RX_DMA_BUF_BYTES: usize = 100;
pub const MOTOR_MAX_TX_PAYLOAD_BYTES: usize = MOTOR_RX_DMA_BUF_BYTES - 4;
pub const MOTOR_LARGE_REPLY_SETTLE_MS: u64 = 6;
pub const MOTOR_OUTER_LOOP_HZ: f64 = 7_142.857_142_857;
pub const MOTOR_POLE_PAIRS: f64 = 50.0;

pub const FUNC_CONTROL: u8 = 0x05;
pub const FUNC_SYS_PARAM: u8 = 0x06;
pub const FUNC_FLASH_PARAM: u8 = 0x07;
pub const FUNC_GET: u8 = 0x08;
pub const FUNC_PROTECTION: u8 = 0x0C;
/// Dynamic RS-485 bus baud promotion (`[0x00, 0x0D, baud_code, 0xA5, 0x5A]`) supported across
/// open-source `k2foc-fw`, `k2belt-fw`, and `k2rfid-fw` (always boots at `230,400`, auto-reverts
/// after `10.0 s` without valid `0xF7` bus frames).
pub const FUNC_SET_BAUD: u8 = 0x0D;
pub const SET_BAUD_MAGIC_0: u8 = 0xA5;
pub const SET_BAUD_MAGIC_1: u8 = 0x5A;
pub const BAUD_CODE_230400: u8 = 0x00;
pub const BAUD_CODE_625000: u8 = 0x01;
pub const BAUD_CODE_1250000: u8 = 0x02;
pub const FUNC_RS485_ADDR: u8 = 0x0E;
pub const FUNC_VERSION: u8 = 0x0F;

#[inline]
pub const fn baud_to_code(baud: u32) -> Option<u8> {
    match baud {
        230_400 => Some(BAUD_CODE_230400),
        625_000 => Some(BAUD_CODE_625000),
        1_250_000 => Some(BAUD_CODE_1250000),
        _ => None,
    }
}

#[inline]
pub const fn build_set_baud_payload(baud: u32) -> Option<[u8; 5]> {
    match baud_to_code(baud) {
        Some(code) => Some([0x00, FUNC_SET_BAUD, code, SET_BAUD_MAGIC_0, SET_BAUD_MAGIC_1]),
        None => None,
    }
}
pub const FUNC_STALL_MODE: u8 = 0x11;
pub const FUNC_DEV_UUID: u8 = 0x12;
pub const FUNC_ERR_DETAIL: u8 = 0x13;
pub const FUNC_CUT_DETAIL: u8 = 0x14;
pub const FUNC_POS_DATA: u8 = 0x15;
pub const FUNC_SPD_DATA: u8 = 0x16;
/// Phase 2/3 `k2foc-fw` DMA-safe (`<= 50 B`) post-move `512`-sample SRAM burst trace ring.
pub const FUNC_TRACE_RING: u8 = 0x17;
pub const TRACE_SUB_STATUS: u8 = 0x01;
pub const TRACE_SUB_ARM: u8 = 0x02;
pub const TRACE_SUB_READ_CHUNK: u8 = 0x03;
pub const TRACE_MAX_SAMPLES_PER_CHUNK: usize = 5;
pub const TRACE_RING_CAPACITY: usize = 512;

pub const SYS_PARAM_WRITE: u8 = 0x01;
pub const SYS_PARAM_READ: u8 = 0x02;
pub const SYS_PARAM_APPLY: u8 = 0x03;
pub const SYS_PARAM_UNREADABLE: u8 = 0xAF;

/// Complete `opcode 0x08` (`FUNC_GET`) telemetry sub-IDs (`0x00..=0x12`).
pub const GET_RESERVED: u8 = 0x00;
pub const GET_POS_REF: u8 = 0x01;
pub const GET_SPD_REF: u8 = 0x02;
pub const GET_ID_REF: u8 = 0x03;
pub const GET_IQ_REF: u8 = 0x04;
pub const GET_POS_FDB: u8 = 0x05;
pub const GET_SPD_FDB: u8 = 0x06;
pub const GET_ID_FDB: u8 = 0x07;
pub const GET_IQ_FDB: u8 = 0x08;
pub const GET_IA_FDB: u8 = 0x09;
pub const GET_IB_FDB: u8 = 0x0A;
pub const GET_STEP_PULSE_CNT: u8 = 0x0B;
pub const GET_CTRL_STATE: u8 = 0x0C;
pub const GET_EN_PIN_PB5: u8 = 0x0D;
pub const GET_ZAZEN_ACTIVE: u8 = 0x0E;
pub const GET_ENCODER_RAW_15B: u8 = 0x0F;
pub const GET_ENCODER_POS: u8 = 0x10;
pub const GET_MCU_TEMP: u8 = 0x11;
pub const GET_VBUS: u8 = 0x12;

/// Motor parameters blocked from RAM writes at the bus daemon boundary:
///   0x09, 0x0A, 0x19 - factory encoder/phase calibration values
///   0x5E, 0x6E       - speed/current FAL enable (idle bus lockup bug)
///   0xCC             - unaddressed `#n>` ASCII debug shell (multi-drop collision hazard)
pub const BLOCKED_WRITE_PARAM_IDS: [u8; 6] = [0x09, 0x0A, 0x19, 0x5E, 0x6E, 0xCC];

/// Read-only 3+-byte `(func, subcmd)` motor requests eligible for automatic retry.
const READ_REQUESTS: [(u8, u8); 7] = [
    (FUNC_CONTROL, 0x04),
    (FUNC_SYS_PARAM, SYS_PARAM_READ),
    (FUNC_PROTECTION, 0x0B),
    (FUNC_STALL_MODE, 0x04),
    (FUNC_DEV_UUID, 0x02),
    (FUNC_TRACE_RING, TRACE_SUB_STATUS),
    (FUNC_TRACE_RING, TRACE_SUB_READ_CHUNK),
];

/// Read-only 2-byte `[0x00, func]` motor requests eligible for automatic retry.
const READ_REQUEST_FUNCS_2B: [u8; 5] = [
    FUNC_VERSION,
    FUNC_ERR_DETAIL,
    FUNC_CUT_DETAIL,
    FUNC_POS_DATA,
    FUNC_SPD_DATA,
];

const ERROR_CODE_LABELS: [&str; 14] = [
    "encoder mutation",
    "encoder read error",
    "software peak overcurrent",
    "software continuous overcurrent",
    "hardware overcurrent",
    "speed feedback continuously over limit",
    "position feedback over limit",
    "position command mutation",
    "excessive position tracking error",
    "motor check value abnormal",
    "motor check unstable",
    "motor phase not connected",
    "motor phase resistance mismatch",
    "motor check other error",
];

const WARNING_CODE_LABELS: [&str; 3] = [
    "communication error",
    "motor power supply too low",
    "MCU overheating",
];

const fn make_crc8_table() -> [u8; 256] {
    let mut table = [0u8; 256];
    let mut i = 0usize;
    while i < 256 {
        let mut crc = i as u8;
        let mut bit = 0;
        while bit < 8 {
            if (crc & 0x80) != 0 {
                crc = (crc << 1) ^ 0x07;
            } else {
                crc <<= 1;
            }
            bit += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
}

/// 256-entry compile-time lookup table for CRC8 (polynomial 0x07).
pub const CRC8_TABLE: [u8; 256] = make_crc8_table();

#[inline]
pub fn crc8(data: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &b in data {
        crc = CRC8_TABLE[(crc ^ b) as usize];
    }
    crc
}

#[inline]
pub fn is_broadcast(addr: u8) -> bool {
    addr == 0xFE || addr == 0xFF
}

#[inline]
pub fn is_motor_addr(addr: u8) -> bool {
    (MOTOR_ADDR_MIN..=MOTOR_ADDR_MAX).contains(&addr)
}

#[inline]
pub fn is_tensioner_addr(addr: u8) -> bool {
    addr == TENSIONER_ADDR_X || addr == TENSIONER_ADDR_Y
}

pub fn build_frame(addr: u8, payload: &[u8]) -> Result<Vec<u8>, String> {
    if payload.len() > 254 {
        return Err(format!(
            "payload too long ({} bytes, max 254)",
            payload.len()
        ));
    }
    let len_byte = (payload.len() + 1) as u8;
    let mut frame = Vec::with_capacity(payload.len() + 4);
    frame.push(PACK_HEAD);
    frame.push(addr);
    frame.push(len_byte);
    frame.extend_from_slice(payload);
    let c = crc8(&frame[2..]);
    frame.push(c);
    Ok(frame)
}

#[inline]
pub fn check_crc(frame: &[u8]) -> bool {
    frame.len() >= 4 && crc8(&frame[2..frame.len() - 1]) == frame[frame.len() - 1]
}

/// Function byte the reply must echo, or `None` when not checked (e.g. CFS).
#[inline]
pub fn request_func(addr: u8, payload: &[u8]) -> Option<u8> {
    if (is_motor_addr(addr) || is_tensioner_addr(addr)) && payload.len() >= 2 {
        Some(payload[1])
    } else {
        None
    }
}

/// Whether a request is a side-effect-free read eligible for automatic retry.
#[inline]
pub fn is_read_request(addr: u8, payload: &[u8]) -> bool {
    if is_tensioner_addr(addr) && payload.len() >= 2 && payload[0] == 0x00 {
        return matches!(payload[1], 0x00 | 0x02 | 0x06);
    }
    if !is_motor_addr(addr) || payload.len() < 2 {
        return false;
    }
    if payload.len() == 2 {
        return payload[0] == 0x00 && READ_REQUEST_FUNCS_2B.contains(&payload[1]);
    }
    payload[1] == FUNC_GET || READ_REQUESTS.contains(&(payload[1], payload[2]))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum RejectReason {
    Crc,
    Len,
    Addr,
    Func,
}

impl RejectReason {
    pub fn as_str(self) -> &'static str {
        match self {
            RejectReason::Crc => "crc",
            RejectReason::Len => "len",
            RejectReason::Addr => "addr",
            RejectReason::Func => "func",
        }
    }
}

/// Why a complete frame is not the reply to `(addr, func)`, or `None` if valid.
pub fn reply_problem(frame: &[u8], addr: u8, func: Option<u8>) -> Option<RejectReason> {
    if !check_crc(frame) {
        return Some(RejectReason::Crc);
    }
    if frame[2] < PACK_LEN_MIN {
        return Some(RejectReason::Len);
    }
    if !is_broadcast(addr) && frame[1] != addr {
        return Some(RejectReason::Addr);
    }
    if let Some(expected_func) = func {
        if frame.len() < 5 || frame[4] != expected_func {
            return Some(RejectReason::Func);
        }
    }
    None
}

/// Scan `buf` for the first valid reply to `(addr, func)`.
///
/// Mirrors `k2_motor_proto.find_reply`:
/// - Returns `(Some(frame), rest, rejects)` when a matching reply is found.
/// - Returns `(None, rest, rejects)` when more bytes are needed.
/// - Bad CRC or length skips 1 byte (the `0xF7` may be noise); a valid frame
///   for another address or function is skipped whole.
pub fn find_reply(
    buf: &[u8],
    addr: u8,
    func: Option<u8>,
    max_len: Option<usize>,
) -> (Option<Vec<u8>>, Vec<u8>, Vec<RejectReason>) {
    let mut slice = buf;
    let mut rejects = Vec::new();
    loop {
        let Some(start) = slice.iter().position(|&b| b == PACK_HEAD) else {
            return (None, Vec::new(), rejects);
        };
        slice = &slice[start..];
        if slice.len() < 3 {
            return (None, slice.to_vec(), rejects);
        }
        let total = (slice[2] as usize) + 3;
        if slice[2] < PACK_LEN_MIN || max_len.map_or(false, |m| total > m) {
            rejects.push(RejectReason::Len);
            slice = &slice[1..];
            continue;
        }
        if slice.len() < total {
            return (None, slice.to_vec(), rejects);
        }
        let frame = &slice[..total];
        match reply_problem(frame, addr, func) {
            None => return (Some(frame.to_vec()), slice[total..].to_vec(), rejects),
            Some(why) => {
                rejects.push(why);
                slice = match why {
                    RejectReason::Crc | RejectReason::Len => &slice[1..],
                    RejectReason::Addr | RejectReason::Func => &slice[total..],
                };
            }
        }
    }
}

/// Raw frame scan used in `off` and `log` modes, mirroring `k2_motor_bus._read_frame`
/// when `match is None`.
pub fn find_raw_frame(buf: &[u8], read_len: usize) -> (Option<Vec<u8>>, Vec<u8>) {
    let Some(start) = buf.iter().position(|&b| b == PACK_HEAD) else {
        return (None, Vec::new());
    };
    let slice = &buf[start..];
    if slice.len() >= 3 {
        let frame_len = slice[2] as usize;
        if frame_len < 1 || frame_len + 3 > read_len {
            return (Some(slice[..3].to_vec()), slice[3..].to_vec());
        }
        if slice.len() >= frame_len + 3 {
            let total = frame_len + 3;
            return (Some(slice[..total].to_vec()), slice[total..].to_vec());
        }
    }
    (None, slice.to_vec())
}

/// Enforce daemon-level motor transmit guardrails before any byte hits `/dev/ttyS5`.
///
/// Always blocks:
/// - Frames exceeding the motor MCU's 100-byte `DMA1_Channel3` RX buffer (`payload > 96` B).
/// - Opcode `0x07` (motor flash write/save) on motor or broadcast addresses.
/// - Opcode `0x06` sub-command `0x01` (RAM write) targeting factory calibration
///   IDs (`0x09`, `0x0A`, `0x19`), FAL enables (`0x5E`, `0x6E`), or multi-drop
///   ASCII shell (`0xCC`).
pub fn validate_motor_tx_safety(addr: u8, payload: &[u8]) -> Result<(), String> {
    if !(is_motor_addr(addr) || is_broadcast(addr)) {
        return Ok(());
    }
    if payload.len() > MOTOR_MAX_TX_PAYLOAD_BYTES {
        return Err(format!(
            "blocked for safety: motor TX payload ({} bytes) exceeds 100-byte RX DMA limit (max {})",
            payload.len(),
            MOTOR_MAX_TX_PAYLOAD_BYTES
        ));
    }
    if payload.len() < 2 {
        return Ok(());
    }
    let func = payload[1];
    if func == FUNC_FLASH_PARAM {
        return Err(
            "blocked for safety: motor opcode 0x07 (flash parameter access) is forbidden"
                .to_string(),
        );
    }
    if func == FUNC_SYS_PARAM
        && payload.len() >= 4
        && payload[2] == SYS_PARAM_WRITE
        && BLOCKED_WRITE_PARAM_IDS.contains(&payload[3])
    {
        return Err(format!(
            "blocked for safety: writing motor param 0x{:02x} (calibration, FAL, or ASCII shell) is forbidden",
            payload[3]
        ));
    }
    Ok(())
}

/// Decoded reply frame (`f7 addr len status func payload... crc`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ParsedFrame {
    pub addr: u8,
    pub status: u8,
    pub func: u8,
    pub payload: Vec<u8>,
}

pub fn parse_frame(rx: &[u8]) -> Result<ParsedFrame, String> {
    if rx.len() < 6 {
        return Err(format!("short reply ({} bytes)", rx.len()));
    }
    if rx[0] != PACK_HEAD {
        return Err(format!("bad reply head 0x{:02x}", rx[0]));
    }
    if rx[2] < PACK_LEN_MIN || rx.len() != (rx[2] as usize) + 3 {
        return Err(format!("bad reply length ({})", encode_hex(rx)));
    }
    if !check_crc(rx) {
        return Err(format!("bad reply crc ({})", encode_hex(rx)));
    }
    Ok(ParsedFrame {
        addr: rx[1],
        status: rx[3],
        func: rx[4],
        payload: rx[5..rx.len() - 1].to_vec(),
    })
}

fn decode_bits(mut mask: u32, labels: &[&str]) -> Vec<String> {
    let mut out = Vec::new();
    let mut bit = 0usize;
    while mask != 0 {
        if (mask & 1) != 0 {
            if let Some(label) = labels.get(bit) {
                out.push((*label).to_string());
            } else {
                out.push(format!("bit {bit}"));
            }
        }
        mask >>= 1;
        bit += 1;
    }
    out
}

#[derive(Debug, Clone, Serialize)]
pub struct ProtectionDetail {
    pub status: u8,
    pub stalled: bool,
    pub faulted: bool,
    pub warned: bool,
    pub error_code: u32,
    pub warning_code: u32,
    pub errors: Vec<String>,
    pub warnings: Vec<String>,
    pub has_error: bool,
}

pub fn decode_protection(frame: &ParsedFrame) -> ProtectionDetail {
    let mut err_bytes = [0u8; 4];
    let mut warn_bytes = [0u8; 4];
    let n_err = frame.payload.len().min(4);
    err_bytes[..n_err].copy_from_slice(&frame.payload[..n_err]);
    if frame.payload.len() > 4 {
        let n_warn = (frame.payload.len() - 4).min(4);
        warn_bytes[..n_warn].copy_from_slice(&frame.payload[4..4 + n_warn]);
    }
    let error_code = u32::from_le_bytes(err_bytes);
    let warning_code = u32::from_le_bytes(warn_bytes);
    ProtectionDetail {
        status: frame.status,
        stalled: (frame.status & 0x01) != 0,
        faulted: (frame.status & 0x02) != 0,
        warned: (frame.status & 0x04) != 0,
        error_code,
        warning_code,
        errors: decode_bits(error_code, &ERROR_CODE_LABELS),
        warnings: decode_bits(warning_code, &WARNING_CODE_LABELS),
        has_error: error_code != 0,
    }
}

/// Extended `26`-byte (`24`-byte payload) `k2foc-fw` diagnostic response for `FUNC_ERR_DETAIL` (`0x13`).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct K2FocErrDetail {
    pub status: u8,
    pub error_code: u32,
    pub errors: Vec<String>,
    pub iq_fdb_a: f32,
    pub raw_flash_key: u16,
    pub flash_key_ok: bool,
    pub expected_csum: u16,
    pub actual_csum: u16,
    pub flash_csum_ok: bool,
    pub adc_ia_zero_lsb: u16,
    pub adc_ib_zero_lsb: u16,
    pub measured_loop_r_ohm: f32,
    pub vbus_v: f32,
    pub shunt_probe_code: u8,
    pub shunt_probe: String,
    pub boot_confirmed: bool,
}

/// Decode the extended `24`-byte payload emitted by `k2foc-fw` for `FUNC_ERR_DETAIL` (`0x13`).
pub fn decode_k2foc_err_detail(frame: &ParsedFrame) -> Result<K2FocErrDetail, String> {
    if frame.func != FUNC_ERR_DETAIL {
        return Err(format!(
            "unexpected func 0x{:02x} for FUNC_ERR_DETAIL (0x13)",
            frame.func
        ));
    }
    if frame.payload.len() < 24 {
        return Err(format!(
            "short 0x13 payload ({} B < 24 B k2foc-fw layout; stock mot2_002_081 reply?)",
            frame.payload.len()
        ));
    }
    let p = &frame.payload;
    let error_code = u32::from_le_bytes([p[0], p[1], p[2], p[3]]);
    let iq_fdb_a = f32::from_le_bytes([p[4], p[5], p[6], p[7]]);
    let raw_flash_key = u16::from_le_bytes([p[8], p[9]]);
    let expected_csum = u16::from_le_bytes([p[10], p[11]]);
    let actual_csum = u16::from_le_bytes([p[12], p[13]]);
    let adc_ia_zero_lsb = u16::from_le_bytes([p[14], p[15]]);
    let adc_ib_zero_lsb = u16::from_le_bytes([p[16], p[17]]);
    let r_mohm = u16::from_le_bytes([p[18], p[19]]);
    let vbus_mv = u16::from_le_bytes([p[20], p[21]]);
    let shunt_probe_code = p[22];
    let shunt_probe = match shunt_probe_code {
        0 => "pending",
        1 => "running",
        2 => "passed",
        3 => "faulted",
        _ => "unknown",
    }
    .to_string();
    let boot_confirmed = p[23] != 0;

    Ok(K2FocErrDetail {
        status: frame.status,
        error_code,
        errors: decode_bits(error_code, &ERROR_CODE_LABELS),
        iq_fdb_a,
        raw_flash_key,
        flash_key_ok: raw_flash_key == 0x024B,
        expected_csum,
        actual_csum,
        flash_csum_ok: expected_csum == actual_csum,
        adc_ia_zero_lsb,
        adc_ib_zero_lsb,
        measured_loop_r_ohm: (r_mohm as f32) / 1000.0,
        vbus_v: (vbus_mv as f32) / 1000.0,
        shunt_probe_code,
        shunt_probe,
        boot_confirmed,
    })
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum ParamType {
    Float,
    Int16,
    Uint16,
    Int32,
    Uint32,
}

impl ParamType {
    pub fn as_str(self) -> &'static str {
        match self {
            ParamType::Float => "float",
            ParamType::Int16 => "int16_t",
            ParamType::Uint16 => "uint16_t",
            ParamType::Int32 => "int32_t",
            ParamType::Uint32 => "uint32_t",
        }
    }

    pub fn width(self) -> usize {
        match self {
            ParamType::Int16 | ParamType::Uint16 => 2,
            ParamType::Float | ParamType::Int32 | ParamType::Uint32 => 4,
        }
    }
}

pub fn parse_param_type(s: &str) -> Result<ParamType, String> {
    match s.trim().to_ascii_lowercase().as_str() {
        "float" | "f32" => Ok(ParamType::Float),
        "int16_t" | "int16" | "i16" => Ok(ParamType::Int16),
        "uint16_t" | "uint16" | "u16" => Ok(ParamType::Uint16),
        "int32_t" | "int32" | "i32" | "int" => Ok(ParamType::Int32),
        "uint32_t" | "uint32" | "u32" => Ok(ParamType::Uint32),
        _ => Err(format!(
            "invalid param type {s:?} (expected float, int16_t, uint16_t, int32_t, or uint32_t)"
        )),
    }
}

/// Default wire type for known configurable motor parameter IDs (`mot2_002_081`).
pub fn default_param_type(pid: u8) -> ParamType {
    match pid {
        0x0A => ParamType::Int16,
        0x0C | 0x42 | 0x43 | 0x5E | 0x6E | 0x7A | 0x80 | 0xAD | 0xC8 | 0xCC | 0xD9 => {
            ParamType::Uint16
        }
        _ => ParamType::Float,
    }
}

pub fn encode_param_str(raw: &str, vtype: ParamType) -> Result<Vec<u8>, String> {
    match vtype {
        ParamType::Float => {
            let v = raw
                .trim()
                .parse::<f32>()
                .map_err(|_| format!("invalid float value {raw:?}"))?;
            if !v.is_finite() {
                return Err("float value must be finite".to_string());
            }
            Ok(v.to_le_bytes().to_vec())
        }
        ParamType::Int16 => {
            let v = raw
                .trim()
                .parse::<i16>()
                .map_err(|_| format!("invalid int16_t value {raw:?}"))?;
            Ok(v.to_le_bytes().to_vec())
        }
        ParamType::Uint16 => {
            let v = raw
                .trim()
                .parse::<u16>()
                .map_err(|_| format!("invalid uint16_t value {raw:?}"))?;
            Ok(v.to_le_bytes().to_vec())
        }
        ParamType::Int32 => {
            let v = raw
                .trim()
                .parse::<i32>()
                .map_err(|_| format!("invalid int32_t value {raw:?}"))?;
            Ok(v.to_le_bytes().to_vec())
        }
        ParamType::Uint32 => {
            let v = raw
                .trim()
                .parse::<u32>()
                .map_err(|_| format!("invalid uint32_t value {raw:?}"))?;
            Ok(v.to_le_bytes().to_vec())
        }
    }
}

pub fn decode_param_f64(payload: &[u8], vtype: ParamType) -> Result<f64, String> {
    if payload == [SYS_PARAM_UNREADABLE] {
        return Err("parameter not readable (0xaf)".to_string());
    }
    if payload.len() != vtype.width() {
        return Err(format!(
            "expected {} bytes for {}, got {} ({})",
            vtype.width(),
            vtype.as_str(),
            payload.len(),
            encode_hex(payload)
        ));
    }
    Ok(match vtype {
        ParamType::Float => f32::from_le_bytes(payload.try_into().unwrap()) as f64,
        ParamType::Int16 => i16::from_le_bytes(payload.try_into().unwrap()) as f64,
        ParamType::Uint16 => u16::from_le_bytes(payload.try_into().unwrap()) as f64,
        ParamType::Int32 => i32::from_le_bytes(payload.try_into().unwrap()) as f64,
        ParamType::Uint32 => u32::from_le_bytes(payload.try_into().unwrap()) as f64,
    })
}

pub fn param_values_match(actual: f64, expected: f64, vtype: ParamType) -> bool {
    match vtype {
        ParamType::Float => {
            let a = (actual as f32) as f64;
            let b = (expected as f32) as f64;
            let scale = a.abs().max(b.abs());
            (a - b).abs() <= (1e-6_f64).max(1e-6_f64 * scale)
        }
        _ => actual == expected,
    }
}

pub fn encode_hex(bytes: &[u8]) -> String {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut out = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        out.push(HEX[(b >> 4) as usize] as char);
        out.push(HEX[(b & 0x0F) as usize] as char);
    }
    out
}

pub fn decode_hex(s: &str) -> Result<Vec<u8>, String> {
    let mut nibbles = Vec::with_capacity(s.len());
    for (idx, b) in s.bytes().enumerate() {
        if b.is_ascii_whitespace() {
            continue;
        }
        let val = match b {
            b'0'..=b'9' => b - b'0',
            b'a'..=b'f' => b - b'a' + 10,
            b'A'..=b'F' => b - b'A' + 10,
            _ => {
                return Err(format!(
                    "invalid hex character {:?} at offset {}",
                    b as char, idx
                ));
            }
        };
        nibbles.push(val);
    }
    if nibbles.len() % 2 != 0 {
        return Err("hex string must have an even number of digits".to_string());
    }
    let mut out = Vec::with_capacity(nibbles.len() / 2);
    for pair in nibbles.chunks_exact(2) {
        out.push((pair[0] << 4) | pair[1]);
    }
    Ok(out)
}

/// Wire encoding of a 4-byte `opcode 0x08` (`FUNC_GET`) telemetry channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GetValueType {
    Float32,
    Int32,
    Uint32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct GetChannelSpec {
    pub id: u8,
    /// Short backwards-compatible label emitted by `MOTOR_VALUES`.
    pub label: &'static str,
    /// Canonical firmware signal name (`docs/MOTOR-CONTROLLER.md`).
    pub signal: &'static str,
    pub unit: &'static str,
    pub vtype: GetValueType,
}

/// Complete 19-channel `opcode 0x08` (`FUNC_GET`) telemetry table (`0x00..=0x12`).
pub const GET_CHANNEL_TABLE: [GetChannelSpec; 19] = [
    GetChannelSpec {
        id: GET_RESERVED,
        label: "reserved",
        signal: "reserved",
        unit: "",
        vtype: GetValueType::Uint32,
    },
    GetChannelSpec {
        id: GET_POS_REF,
        label: "pos_ref",
        signal: "pos_ref",
        unit: "rad",
        vtype: GetValueType::Float32,
    },
    GetChannelSpec {
        id: GET_SPD_REF,
        label: "spd_ref",
        signal: "spd_ref",
        unit: "rad/s",
        vtype: GetValueType::Float32,
    },
    GetChannelSpec {
        id: GET_ID_REF,
        label: "id_ref",
        signal: "id_ref",
        unit: "A",
        vtype: GetValueType::Float32,
    },
    GetChannelSpec {
        id: GET_IQ_REF,
        label: "iq_ref",
        signal: "iq_ref",
        unit: "A",
        vtype: GetValueType::Float32,
    },
    GetChannelSpec {
        id: GET_POS_FDB,
        label: "position",
        signal: "pos_fdb",
        unit: "rad",
        vtype: GetValueType::Float32,
    },
    GetChannelSpec {
        id: GET_SPD_FDB,
        label: "speed",
        signal: "spd_fdb",
        unit: "rad/s",
        vtype: GetValueType::Float32,
    },
    GetChannelSpec {
        id: GET_ID_FDB,
        label: "id",
        signal: "id_fdb",
        unit: "A",
        vtype: GetValueType::Float32,
    },
    GetChannelSpec {
        id: GET_IQ_FDB,
        label: "iq",
        signal: "iq_fdb",
        unit: "A",
        vtype: GetValueType::Float32,
    },
    GetChannelSpec {
        id: GET_IA_FDB,
        label: "ia",
        signal: "ia_fdb",
        unit: "A",
        vtype: GetValueType::Float32,
    },
    GetChannelSpec {
        id: GET_IB_FDB,
        label: "ib",
        signal: "ib_fdb",
        unit: "A",
        vtype: GetValueType::Float32,
    },
    GetChannelSpec {
        id: GET_STEP_PULSE_CNT,
        label: "step_cnt",
        signal: "step_pulse_cnt",
        unit: "steps",
        vtype: GetValueType::Int32,
    },
    GetChannelSpec {
        id: GET_CTRL_STATE,
        label: "ctrl_state",
        signal: "ctrl_state",
        unit: "",
        vtype: GetValueType::Uint32,
    },
    GetChannelSpec {
        id: GET_EN_PIN_PB5,
        label: "en_pin",
        signal: "en_pin_PB5",
        unit: "",
        vtype: GetValueType::Uint32,
    },
    GetChannelSpec {
        id: GET_ZAZEN_ACTIVE,
        label: "zazen",
        signal: "zazen_active",
        unit: "",
        vtype: GetValueType::Uint32,
    },
    GetChannelSpec {
        id: GET_ENCODER_RAW_15B,
        label: "enc_raw",
        signal: "encoder_raw_15b",
        unit: "counts",
        vtype: GetValueType::Int32,
    },
    GetChannelSpec {
        id: GET_ENCODER_POS,
        label: "enc_pos",
        signal: "encoder_pos",
        unit: "counts",
        vtype: GetValueType::Int32,
    },
    GetChannelSpec {
        id: GET_MCU_TEMP,
        label: "mcu_temp",
        signal: "mcu_temp",
        unit: "C",
        vtype: GetValueType::Float32,
    },
    GetChannelSpec {
        id: GET_VBUS,
        label: "vbus",
        signal: "vbus",
        unit: "V",
        vtype: GetValueType::Float32,
    },
];

#[inline]
pub fn lookup_get_channel(id: u8) -> Option<GetChannelSpec> {
    GET_CHANNEL_TABLE.get(id as usize).copied()
}

#[inline]
pub fn lookup_get_label(id: u8) -> &'static str {
    lookup_get_channel(id).map_or("value", |spec| spec.label)
}

/// Decode a 4-byte `opcode 0x08` (`FUNC_GET`) payload according to the channel's true wire type
/// (`float32`, `int32`, or `uint32`), fixing integer channel decoding (`0x00`, `0x0b..0x10`).
pub fn decode_get_f64(id: u8, payload: &[u8]) -> Result<f64, String> {
    if payload.len() != 4 {
        return Err(format!(
            "expected 4-byte FUNC_GET payload for channel 0x{id:02x}, got {}",
            payload.len()
        ));
    }
    let raw: [u8; 4] = payload[..4].try_into().unwrap();
    let vtype = lookup_get_channel(id).map_or(GetValueType::Float32, |s| s.vtype);
    let val = match vtype {
        GetValueType::Float32 => {
            let f = f32::from_le_bytes(raw) as f64;
            if !f.is_finite() {
                return Err(format!(
                    "non-finite float32 on FUNC_GET channel 0x{id:02x} ({})",
                    encode_hex(payload)
                ));
            }
            f
        }
        GetValueType::Int32 => i32::from_le_bytes(raw) as f64,
        GetValueType::Uint32 => u32::from_le_bytes(raw) as f64,
    };
    Ok(val)
}

/// Wrap any angular difference in radians into `[-\pi, +\pi)`, handling
/// `singleturn_control_mode = 1` modulo-`2\pi` (`40.000 mm` XY) crossings cleanly.
#[inline]
pub fn wrap_angle_pi(rad: f64) -> f64 {
    const TWO_PI: f64 = 2.0 * std::f64::consts::PI;
    (rad + std::f64::consts::PI).rem_euclid(TWO_PI) - std::f64::consts::PI
}

/// One 4-float record inside an `opcode 0x15` (`pos_data`) or `0x16` (`spd_data`) snapshot.
///
/// Live-verified column layout at `7,142.857 Hz` (`140.0 us` sample period):
/// - `0x15` (`pos_data`, `rad`): `[raw_step_angle, td_pos_ref, pos_fdb, internal_err]`
/// - `0x16` (`spd_data`): `[spd_ref_rad_s, spd_fdb_rad_s, td_spd_rad_s, iq_cmd_a]`
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LoopSample {
    pub col0: f64,
    pub col1: f64,
    pub col2: f64,
    pub col3: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LoopSnapshot {
    pub func: u8,
    pub samples: Vec<LoopSample>,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PosSnapshotMetrics {
    pub sample_count: usize,
    pub omega_rad_s: f64,
    /// RMS tracking error between TD smoothed target (`col1`) and encoder feedback (`col2`) in `um`.
    pub td_err_rms_um: f64,
    pub td_err_max_um: f64,
    /// RMS total tracking error between raw `TIM3` step command (`col0`) and encoder (`col2`) in `um`.
    pub step_err_rms_um: f64,
    pub step_err_max_um: f64,
    /// Effective tracking lag `(td_pos_ref - pos_fdb) / omega` in milliseconds.
    pub td_lag_ms: f64,
    /// Effective total lag `(raw_step - pos_fdb) / omega` in milliseconds.
    pub step_lag_ms: f64,
    pub wrap_crossed: bool,
}

pub fn decode_loop_snapshot(frame: &ParsedFrame) -> Result<LoopSnapshot, String> {
    if frame.func != FUNC_POS_DATA && frame.func != FUNC_SPD_DATA {
        return Err(format!(
            "expected loop snapshot func 0x15 or 0x16, got 0x{:02x}",
            frame.func
        ));
    }
    let Some(&count_u8) = frame.payload.first() else {
        return Err("empty loop snapshot payload".to_string());
    };
    let count = count_u8 as usize;
    let expected_len = 1 + count * 16;
    if count == 0 || frame.payload.len() != expected_len {
        return Err(format!(
            "invalid loop snapshot count={count} payload_len={} (expected {expected_len})",
            frame.payload.len()
        ));
    }
    let mut samples = Vec::with_capacity(count);
    for i in 0..count {
        let base = 1 + i * 16;
        let c0 = f32::from_le_bytes(frame.payload[base..base + 4].try_into().unwrap()) as f64;
        let c1 = f32::from_le_bytes(frame.payload[base + 4..base + 8].try_into().unwrap()) as f64;
        let c2 = f32::from_le_bytes(frame.payload[base + 8..base + 12].try_into().unwrap()) as f64;
        let c3 = f32::from_le_bytes(frame.payload[base + 12..base + 16].try_into().unwrap()) as f64;
        if !(c0.is_finite() && c1.is_finite() && c2.is_finite() && c3.is_finite()) {
            return Err(format!("non-finite float in loop snapshot sample {i}"));
        }
        samples.push(LoopSample {
            col0: c0,
            col1: c1,
            col2: c2,
            col3: c3,
        });
    }
    Ok(LoopSnapshot {
        func: frame.func,
        samples,
    })
}

impl LoopSnapshot {
    /// Compute wrap-safe micrometre tracking error and phase lag from an `opcode 0x15` snapshot.
    pub fn pos_tracking_metrics(&self, mm_per_rev: f64) -> Option<PosSnapshotMetrics> {
        if self.func != FUNC_POS_DATA || self.samples.len() < 2 || mm_per_rev <= 0.0 {
            return None;
        }
        let n = self.samples.len();
        let dt_total = ((n - 1) as f64) / MOTOR_OUTER_LOOP_HZ;
        let mut dtheta_total = 0.0;
        let mut wrap_crossed = false;
        for w in self.samples.windows(2) {
            if (w[1].col0 - w[0].col0).abs() > std::f64::consts::PI
                || (w[1].col1 - w[0].col1).abs() > std::f64::consts::PI
                || (w[1].col2 - w[0].col2).abs() > std::f64::consts::PI
            {
                wrap_crossed = true;
            }
            dtheta_total += wrap_angle_pi(w[1].col0 - w[0].col0);
        }
        let omega = dtheta_total / dt_total;
        let um_per_rad = (mm_per_rev * 1000.0) / (2.0 * std::f64::consts::PI);

        let mut sum_sq_td = 0.0;
        let mut max_td = 0.0_f64;
        let mut sum_sq_step = 0.0;
        let mut max_step = 0.0_f64;
        let mut sum_td_rad = 0.0;
        let mut sum_step_rad = 0.0;

        for s in &self.samples {
            let e_td_rad = wrap_angle_pi(s.col1 - s.col2);
            let e_step_rad = wrap_angle_pi(s.col0 - s.col2);
            let e_td_um = e_td_rad * um_per_rad;
            let e_step_um = e_step_rad * um_per_rad;
            sum_sq_td += e_td_um * e_td_um;
            max_td = max_td.max(e_td_um.abs());
            sum_sq_step += e_step_um * e_step_um;
            max_step = max_step.max(e_step_um.abs());
            sum_td_rad += e_td_rad;
            sum_step_rad += e_step_rad;
        }

        let inv_n = 1.0 / (n as f64);
        let (td_lag_ms, step_lag_ms) = if omega.abs() > 1.0e-3 {
            (
                ((sum_td_rad * inv_n) / omega) * 1000.0,
                ((sum_step_rad * inv_n) / omega) * 1000.0,
            )
        } else {
            (0.0, 0.0)
        };

        Some(PosSnapshotMetrics {
            sample_count: n,
            omega_rad_s: omega,
            td_err_rms_um: (sum_sq_td * inv_n).sqrt(),
            td_err_max_um: max_td,
            step_err_rms_um: (sum_sq_step * inv_n).sqrt(),
            step_err_max_um: max_step,
            td_lag_ms,
            step_lag_ms,
            wrap_crossed,
        })
    }
}

/// 2-phase hybrid stepper (`p = 50` pole pairs) steady-state d-q voltage demand against `Vbus`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct VoltageEllipseMargin {
    pub ud_v: f64,
    pub uq_v: f64,
    pub v_req_v: f64,
    pub vbus_v: f64,
    /// Fraction of `Vbus` consumed (`v_req_v / vbus_v`); `>= 1.0` indicates voltage saturation.
    pub utilization: f64,
    pub headroom_v: f64,
}

pub fn compute_voltage_ellipse_margin(
    r_ohm: f64,
    l_henry: f64,
    ke_v_s_rad: f64,
    spd_rad_s: f64,
    id_a: f64,
    iq_a: f64,
    vbus_v: f64,
) -> VoltageEllipseMargin {
    let omega_e = MOTOR_POLE_PAIRS * spd_rad_s;
    let ud_v = r_ohm * id_a - omega_e * l_henry * iq_a;
    let uq_v = r_ohm * iq_a + omega_e * l_henry * id_a + ke_v_s_rad * spd_rad_s;
    let v_req_v = ud_v.hypot(uq_v);
    let clean_vbus = vbus_v.max(1.0);
    VoltageEllipseMargin {
        ud_v,
        uq_v,
        v_req_v,
        vbus_v,
        utilization: v_req_v / clean_vbus,
        headroom_v: vbus_v - v_req_v,
    }
}

/// Decoded `opcode 0x17` (`FUNC_TRACE_RING`, `TRACE_SUB_STATUS`) reply.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct TraceRingStatus {
    pub captured: u16,
    pub armed: bool,
    pub triggered: bool,
    pub complete: bool,
}

/// Decoded physical `8`-byte `TraceSample8` sample from `opcode 0x17` (`TRACE_SUB_READ_CHUNK`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TraceSampleDecoded {
    pub pos_err_mrad: f64,
    pub iq_a: f64,
    pub leso_z3_rad_s2: f64,
    pub v_utilization: f64,
    pub zazen_active: bool,
    pub fwc_active: bool,
    pub stall_pin_pb3: bool,
    pub fault_active: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TraceChunkDecoded {
    pub start_index: u16,
    pub decimation: u8,
    pub samples: Vec<TraceSampleDecoded>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TraceSummaryReport {
    pub motor: String,
    pub captured: usize,
    pub decimation: u8,
    pub sample_dt_us: f64,
    pub rms_err_mrad: f64,
    pub max_abs_err_mrad: f64,
    pub rms_err_um: Option<f64>,
    pub max_abs_err_um: Option<f64>,
    pub peak_iq_a: f64,
    pub peak_leso_z3_rad_s2: f64,
    pub peak_v_util_pct: f64,
    pub fwc_samples: usize,
    pub zazen_samples: usize,
    pub samples: Vec<TraceSampleDecoded>,
}

pub fn decode_trace_status(frame: &ParsedFrame) -> Result<TraceRingStatus, String> {
    if frame.func != FUNC_TRACE_RING || frame.payload.len() < 3 {
        return Err(format!(
            "invalid trace status reply (func=0x{:02x}, len={})",
            frame.func,
            frame.payload.len()
        ));
    }
    let captured = u16::from_le_bytes([frame.payload[0], frame.payload[1]]);
    let flags = frame.payload[2];
    Ok(TraceRingStatus {
        captured,
        armed: (flags & (1 << 0)) != 0,
        triggered: (flags & (1 << 1)) != 0,
        complete: (flags & (1 << 2)) != 0,
    })
}

pub fn decode_trace_chunk(frame: &ParsedFrame) -> Result<TraceChunkDecoded, String> {
    if frame.func != FUNC_TRACE_RING || frame.payload.len() < 4 {
        return Err(format!(
            "invalid trace chunk header (func=0x{:02x}, len={})",
            frame.func,
            frame.payload.len()
        ));
    }
    let start_index = u16::from_le_bytes([frame.payload[0], frame.payload[1]]);
    let n = frame.payload[2] as usize;
    let decimation = frame.payload[3].max(1);
    if n > TRACE_MAX_SAMPLES_PER_CHUNK || frame.payload.len() != 4 + n * 8 {
        return Err(format!(
            "invalid trace chunk count={} for payload len={}",
            n,
            frame.payload.len()
        ));
    }
    let mut samples = Vec::with_capacity(n);
    for i in 0..n {
        let base = 4 + i * 8;
        let err_raw = i16::from_le_bytes([frame.payload[base], frame.payload[base + 1]]);
        let iq_raw = i16::from_le_bytes([frame.payload[base + 2], frame.payload[base + 3]]);
        let z3_raw = i16::from_le_bytes([frame.payload[base + 4], frame.payload[base + 5]]);
        let v_u8 = frame.payload[base + 6];
        let flags = frame.payload[base + 7];
        samples.push(TraceSampleDecoded {
            pos_err_mrad: (err_raw as f64) * 0.01,
            iq_a: (iq_raw as f64) * 0.001,
            leso_z3_rad_s2: (z3_raw as f64) * 10.0,
            v_utilization: (v_u8 as f64) / 255.0,
            zazen_active: (flags & (1 << 0)) != 0,
            fwc_active: (flags & (1 << 1)) != 0,
            stall_pin_pb3: (flags & (1 << 2)) != 0,
            fault_active: (flags & (1 << 3)) != 0,
        });
    }
    Ok(TraceChunkDecoded {
        start_index,
        decimation,
        samples,
    })
}

pub fn summarize_trace_samples(
    motor: &str,
    decimation: u8,
    mm_per_rev: f64,
    samples: Vec<TraceSampleDecoded>,
) -> TraceSummaryReport {
    let dec = decimation.max(1);
    let sample_dt_us = (dec as f64) * (1_000_000.0 / MOTOR_OUTER_LOOP_HZ);
    let captured = samples.len();
    let mut sum_sq_mrad = 0.0_f64;
    let mut max_abs_mrad = 0.0_f64;
    let mut peak_iq = 0.0_f64;
    let mut peak_z3 = 0.0_f64;
    let mut peak_v = 0.0_f64;
    let mut fwc_samples = 0usize;
    let mut zazen_samples = 0usize;
    for s in &samples {
        sum_sq_mrad += s.pos_err_mrad * s.pos_err_mrad;
        max_abs_mrad = max_abs_mrad.max(s.pos_err_mrad.abs());
        peak_iq = peak_iq.max(s.iq_a.abs());
        peak_z3 = peak_z3.max(s.leso_z3_rad_s2.abs());
        peak_v = peak_v.max(s.v_utilization * 100.0);
        if s.fwc_active {
            fwc_samples += 1;
        }
        if s.zazen_active {
            zazen_samples += 1;
        }
    }
    let rms_err_mrad = if captured > 0 {
        (sum_sq_mrad / (captured as f64)).sqrt()
    } else {
        0.0
    };
    let (rms_err_um, max_abs_err_um) = if mm_per_rev > 0.0 {
        let um_per_mrad = mm_per_rev / (2.0 * std::f64::consts::PI);
        (
            Some(rms_err_mrad * um_per_mrad),
            Some(max_abs_mrad * um_per_mrad),
        )
    } else {
        (None, None)
    };
    TraceSummaryReport {
        motor: motor.to_string(),
        captured,
        decimation: dec,
        sample_dt_us,
        rms_err_mrad,
        max_abs_err_mrad: max_abs_mrad,
        rms_err_um,
        max_abs_err_um,
        peak_iq_a: peak_iq,
        peak_leso_z3_rad_s2: peak_z3,
        peak_v_util_pct: peak_v,
        fwc_samples,
        zazen_samples,
        samples,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn crc8_bitwise(data: &[u8]) -> u8 {
        let mut crc = 0u8;
        for &b in data {
            crc ^= b;
            for _ in 0..8 {
                if (crc & 0x80) != 0 {
                    crc = (crc << 1) ^ 0x07;
                } else {
                    crc <<= 1;
                }
            }
        }
        crc
    }

    #[test]
    fn crc8_table_matches_bitwise_for_all_256_bytes_and_sequences() {
        for b in 0u8..=255 {
            assert_eq!(crc8(&[b]), crc8_bitwise(&[b]), "mismatch on byte {b:#04x}");
            assert_eq!(CRC8_TABLE[b as usize], crc8_bitwise(&[b]));
        }
        let samples: &[&[u8]] = &[
            &[],
            &[0x04, 0x00, 0x11, 0x01],
            &[0x04, 0x00, 0x11, 0x02],
            &[0x0b, 0x00, 0x0c, 0, 0, 0, 0, 0, 0, 0, 0],
            &[0x07, 0x0c, 0x10, 0xc4, 0xa7, 0x18, 0x42],
            &[0x07, 0x0c, 0x10, 0x44, 0xb1, 0x65, 0x0c],
        ];
        for s in samples {
            assert_eq!(crc8(s), crc8_bitwise(s));
        }
    }

    #[test]
    fn known_frames_match_k2_motor_proto() {
        let f1 = build_frame(0x81, &[0x00, 0x11, 0x01]).unwrap();
        assert_eq!(encode_hex(&f1), "f781040011011d");

        let f2 = build_frame(0x81, &[0x00, 0x11, 0x02]).unwrap();
        assert_eq!(encode_hex(&f2), "f7810400110214");

        // Address excluded from CRC
        let f1_y = build_frame(0x82, &[0x00, 0x11, 0x01]).unwrap();
        assert_eq!(f1.last(), f1_y.last());

        // Length counts payload + crc
        let cfs = build_frame(0x01, &[0xff, 0x0a]).unwrap();
        assert_eq!(cfs[2], 3);
        assert_eq!(cfs.len(), 6);

        // Captured real frames
        let healthy = decode_hex("f7 81 0b 00 0c 00 00 00 00 00 00 00 00 fb").unwrap();
        assert!(check_crc(&healthy));

        let cfs_err8 = decode_hex("f7 01 07 0c 10 c4 a7 18 42 50").unwrap();
        assert!(check_crc(&cfs_err8));

        let cfs_cap2 = decode_hex("f7 01 07 0c 10 44 b1 65 0c 18").unwrap();
        assert!(check_crc(&cfs_cap2));
    }

    #[test]
    fn find_reply_noise_late_cfs_wrong_func_bad_crc_and_chunks() {
        let healthy = decode_hex("f7 81 0b 00 0c 00 00 00 00 00 00 00 00 fb").unwrap();
        let cfs_err8 = decode_hex("f7 01 07 0c 10 c4 a7 18 42 50").unwrap();

        // Late CFS reply skipped whole
        let mut combined = cfs_err8.clone();
        combined.extend_from_slice(&healthy);
        let (frame, rest, rejects) = find_reply(&combined, 0x81, Some(0x0c), Some(64));
        assert_eq!(frame.as_deref(), Some(healthy.as_slice()));
        assert!(rest.is_empty());
        assert_eq!(rejects, vec![RejectReason::Addr]);

        // Wrong function skipped whole
        let stall_echo = build_frame(0x81, &[0x00, 0x11, 0x01]).unwrap();
        let mut buf = stall_echo;
        buf.extend_from_slice(&healthy);
        let (frame, rest, rejects) = find_reply(&buf, 0x81, Some(0x0c), Some(64));
        assert_eq!(frame.as_deref(), Some(healthy.as_slice()));
        assert!(rest.is_empty());
        assert_eq!(rejects, vec![RejectReason::Func]);

        // Noise + bad CRC skipped by 1 byte
        let mut bad = healthy.clone();
        *bad.last_mut().unwrap() ^= 0xff;
        let mut noisy = vec![0x00, 0x13];
        noisy.extend_from_slice(&bad);
        noisy.extend_from_slice(&healthy);
        let (frame, rest, rejects) = find_reply(&noisy, 0x81, Some(0x0c), Some(64));
        assert_eq!(frame.as_deref(), Some(healthy.as_slice()));
        assert!(rest.is_empty());
        assert!(rejects.contains(&RejectReason::Crc));

        // Oversize len treated as noise
        let mut oversize = vec![0xf7, 0x01, 0xf0];
        oversize.extend_from_slice(&healthy);
        let (frame, _, rejects) = find_reply(&oversize, 0x81, Some(0x0c), Some(64));
        assert_eq!(frame.as_deref(), Some(healthy.as_slice()));
        assert_eq!(rejects, vec![RejectReason::Len]);

        // Split across chunks waits for rest
        let (f_part, rest, rejects) = find_reply(&healthy[..7], 0x81, Some(0x0c), Some(64));
        assert!(f_part.is_none());
        assert_eq!(rest, &healthy[..7]);
        assert!(rejects.is_empty());

        let mut merged = rest;
        merged.extend_from_slice(&healthy[7..]);
        let (f_full, rest2, rejects2) = find_reply(&merged, 0x81, Some(0x0c), Some(64));
        assert_eq!(f_full.as_deref(), Some(healthy.as_slice()));
        assert!(rest2.is_empty());
        assert!(rejects2.is_empty());

        // Broadcast accepts any sender
        let (f_bcast, _, rejects_b) = find_reply(&cfs_err8, 0xfe, None, Some(64));
        assert_eq!(f_bcast.as_deref(), Some(cfs_err8.as_slice()));
        assert!(rejects_b.is_empty());
    }

    #[test]
    fn request_func_and_read_request_rules() {
        assert_eq!(request_func(0x01, &[0xff, 0x10, 0x01]), None);
        assert_eq!(request_func(0x81, &[0x00, 0x0c, 0x0b]), Some(0x0c));
        assert_eq!(request_func(0x8f, &[0x00, 0x08, 0x11]), Some(0x08));
        assert_eq!(request_func(0x90, &[0x00, 0x0c, 0x0b]), None);

        assert!(is_read_request(0x81, &[0x00, 0x0c, 0x0b])); // protection
        assert!(is_read_request(0x82, &[0x00, 0x06, 0x02, 0x09])); // param read
        assert!(is_read_request(0x81, &[0x00, 0x11, 0x04])); // stall mode read
        assert!(is_read_request(0x81, &[0x00, 0x08, 0x11])); // FUNC_GET temp
        assert!(!is_read_request(0x81, &[0x00, 0x0c, 0x05])); // clear errors
        assert!(!is_read_request(0x81, &[0x00, 0x11, 0x01])); // set stall mode
        assert!(!is_read_request(0x01, &[0x00, 0x0c, 0x0b])); // CFS addr
    }

    #[test]
    fn hex_roundtrip_and_errors() {
        assert_eq!(decode_hex("00 0C 0b").unwrap(), vec![0x00, 0x0c, 0x0b]);
        assert_eq!(decode_hex("").unwrap(), Vec::<u8>::new());
        assert!(decode_hex("0").is_err());
        assert!(decode_hex("0g").is_err());
        assert!(build_frame(0x81, &[0u8; 255]).is_err());
    }

    #[test]
    fn safety_guardrails_block_flash_and_dangerous_ram_writes() {
        // Flash opcode 0x07 always blocked on motor & broadcast addresses (0xFE & 0xFF)
        assert!(validate_motor_tx_safety(0x81, &[0x00, 0x07, 0x06, 0x46]).is_err());
        assert!(validate_motor_tx_safety(0x84, &[0x00, 0x07, 0x03]).is_err());
        assert!(validate_motor_tx_safety(0xFE, &[0x00, 0x07, 0x05, 0x46, 0, 0, 0, 0]).is_err());
        assert!(validate_motor_tx_safety(0xFF, &[0x00, 0x07, 0x05, 0x46, 0, 0, 0, 0]).is_err());

        // Blocked calibration & FAL RAM writes rejected
        for &pid in &BLOCKED_WRITE_PARAM_IDS {
            assert!(
                validate_motor_tx_safety(0x81, &[0x00, 0x06, 0x01, pid, 1, 0]).is_err(),
                "expected param 0x{pid:02x} write to be blocked"
            );
            // Reading the same IDs is allowed!
            assert!(validate_motor_tx_safety(0x81, &[0x00, 0x06, 0x02, pid]).is_ok());
        }

        // Safe RAM writes & apply allowed
        assert!(
            validate_motor_tx_safety(0x81, &[0x00, 0x06, 0x01, 0x46, 0x00, 0x00, 0xc8, 0x42])
                .is_ok()
        );
        assert!(validate_motor_tx_safety(0x81, &[0x00, 0x06, 0x03]).is_ok());

        // Oversize motor/broadcast TX (> 96-byte payload / > 100-byte DMA1_Channel3 RX buffer) blocked
        assert!(validate_motor_tx_safety(0x81, &[0u8; 96]).is_ok());
        assert!(validate_motor_tx_safety(0x81, &[0u8; 97]).is_err());
        assert!(validate_motor_tx_safety(0xFF, &[0u8; 97]).is_err());

        // CFS traffic unaffected
        assert!(validate_motor_tx_safety(0x01, &[0xFF, 0x07, 0x01]).is_ok());
        assert!(validate_motor_tx_safety(0x01, &[0u8; 128]).is_ok());
    }

    #[test]
    fn get_channels_loop_snapshots_and_voltage_ellipse_decode_cleanly() {
        // 1. All 19 `FUNC_GET` channels preserve legacy labels and decode true int32/uint32/f32 types
        assert_eq!(lookup_get_label(GET_POS_FDB), "position");
        assert_eq!(lookup_get_label(GET_SPD_FDB), "speed");
        assert_eq!(lookup_get_label(GET_ID_FDB), "id");
        assert_eq!(lookup_get_label(GET_IQ_FDB), "iq");
        assert_eq!(lookup_get_label(GET_MCU_TEMP), "mcu_temp");
        assert_eq!(lookup_get_label(GET_VBUS), "vbus");
        assert_eq!(lookup_get_label(GET_ZAZEN_ACTIVE), "zazen");
        assert_eq!(lookup_get_label(GET_ENCODER_POS), "enc_pos");

        assert_eq!(
            decode_get_f64(GET_STEP_PULSE_CNT, &(-800_i32).to_le_bytes()).unwrap(),
            -800.0
        );
        assert_eq!(
            decode_get_f64(GET_ENCODER_POS, &26_131_i32.to_le_bytes()).unwrap(),
            26_131.0
        );
        assert_eq!(
            decode_get_f64(GET_ZAZEN_ACTIVE, &1_u32.to_le_bytes()).unwrap(),
            1.0
        );
        let vbus = decode_get_f64(GET_VBUS, &[0x05, 0x99, 0xc5, 0x41]).unwrap();
        assert!((vbus - 24.70).abs() < 0.01);

        // 2. 2-byte read opcodes (`0x0f`, `0x13..=0x16`) are recognized as retryable reads
        for f in [
            FUNC_VERSION,
            FUNC_ERR_DETAIL,
            FUNC_CUT_DETAIL,
            FUNC_POS_DATA,
            FUNC_SPD_DATA,
        ] {
            assert!(is_read_request(0x81, &[0x00, f]), "expected 0x{f:02x} read");
        }
        assert!(!is_read_request(0x81, &[0x00, 0x01])); // reboot is NOT a read!
        assert!(!is_read_request(0x81, &[0x00, 0x0B])); // bootloader is NOT a read!

        // 3. `0x15` loop snapshot across a `2\pi -> 0` wrap boundary (`singleturn_control_mode = 1`)
        let two_pi = 2.0 * std::f64::consts::PI;
        let omega_true = 31.415_926_5; // 200 mm/s on 40 mm/rev 20T GT2
        let dt = 1.0 / MOTOR_OUTER_LOOP_HZ;
        let td_err_rad = 0.0010; // ~6.366 um on 40 mm/rev
        let step_lead_rad = 0.0013;
        let mut payload = vec![0x00, FUNC_POS_DATA, 10];
        for i in 0..10 {
            let theta_td = (two_pi - 0.020 + (i as f64) * omega_true * dt).rem_euclid(two_pi);
            let theta_step = (theta_td + step_lead_rad).rem_euclid(two_pi);
            let theta_fdb = (theta_td - td_err_rad).rem_euclid(two_pi);
            for v in [theta_step, theta_td, theta_fdb, -td_err_rad] {
                payload.extend_from_slice(&(v as f32).to_le_bytes());
            }
        }
        let raw_frame = build_frame(0x81, &payload).unwrap();
        assert_eq!(raw_frame.len(), 167);
        let parsed = parse_frame(&raw_frame).unwrap();
        let snap = decode_loop_snapshot(&parsed).unwrap();
        assert_eq!(snap.samples.len(), 10);
        let m = snap.pos_tracking_metrics(40.0).unwrap();
        assert!(m.wrap_crossed, "expected 2*pi wrap crossing to be detected");
        assert!((m.omega_rad_s - omega_true).abs() < 0.05);
        assert!(
            (m.td_err_rms_um - 6.366).abs() < 0.05,
            "got td_err_rms_um={}",
            m.td_err_rms_um
        );
        assert!(
            (m.td_lag_ms - (td_err_rad / omega_true * 1000.0)).abs() < 0.005,
            "got td_lag_ms={}",
            m.td_lag_ms
        );

        // 4. 2-phase voltage ellipse margin (`023` XY motor @ `138.1 rad/s` with vs without FWC)
        let no_fwc =
            compute_voltage_ellipse_margin(0.78, 0.0014, 0.098_676, 138.1, 0.0, 1.5, 24.5);
        let with_fwc =
            compute_voltage_ellipse_margin(0.78, 0.0014, 0.098_676, 138.1, -0.35, 1.5, 24.5);
        assert!(
            with_fwc.v_req_v < no_fwc.v_req_v,
            "negative id FWC must reduce voltage vector demand: {} vs {}",
            with_fwc.v_req_v,
            no_fwc.v_req_v
        );
    }

    #[test]
    fn param_and_protection_decoders_match_python() {
        let raw = encode_param_str("0.1", ParamType::Float).unwrap();
        let val = decode_param_f64(&raw, ParamType::Float).unwrap();
        assert!(param_values_match(val, 0.1, ParamType::Float));

        assert_eq!(default_param_type(0x0A), ParamType::Int16);
        assert_eq!(default_param_type(0x46), ParamType::Float);
        assert_eq!(decode_param_f64(&[0x01, 0x00], ParamType::Int16).unwrap(), 1.0);
        assert!(decode_param_f64(&[0xAF], ParamType::Float).is_err());

        let faulted = build_frame(0x81, &[0x02, 0x0C, 0x00, 0x01, 0, 0, 0, 0, 0, 0]).unwrap();
        let parsed = parse_frame(&faulted).unwrap();
        let det = decode_protection(&parsed);
        assert!(det.has_error);
        assert!(det.faulted);
        assert_eq!(det.error_code, 0x100);
        assert_eq!(det.errors, vec!["excessive position tracking error"]);

        // `0x17` trace ring read requests are retryable, arm is mutating
        assert!(is_read_request(0x81, &[0x00, FUNC_TRACE_RING, TRACE_SUB_STATUS]));
        assert!(is_read_request(0x81, &[0x00, FUNC_TRACE_RING, TRACE_SUB_READ_CHUNK, 0, 0, 6]));
        assert!(!is_read_request(0x81, &[0x00, FUNC_TRACE_RING, TRACE_SUB_ARM, 1, 1]));

        let mut chunk_payload = vec![0x00, FUNC_TRACE_RING, 0x06, 0x00, 0x02, 0x01];
        // Sample 0: err = +25 (0.25 mrad), iq = -450 (-0.450 A), z3 = 120 (1200 rad/s^2), v = 128 (~50.2%), flags = 0x02 (fwc)
        chunk_payload.extend_from_slice(&25i16.to_le_bytes());
        chunk_payload.extend_from_slice(&(-450i16).to_le_bytes());
        chunk_payload.extend_from_slice(&120i16.to_le_bytes());
        chunk_payload.extend_from_slice(&[128, 0x02]);
        // Sample 1
        chunk_payload.extend_from_slice(&(-25i16).to_le_bytes());
        chunk_payload.extend_from_slice(&300i16.to_le_bytes());
        chunk_payload.extend_from_slice(&(-80i16).to_le_bytes());
        chunk_payload.extend_from_slice(&[64, 0x00]);
        let chunk_wire = build_frame(0x82, &chunk_payload).unwrap();
        assert!(chunk_wire.len() <= 58);
        let chunk_parsed = parse_frame(&chunk_wire).unwrap();
        let chunk = decode_trace_chunk(&chunk_parsed).unwrap();
        assert_eq!(chunk.start_index, 6);
        assert_eq!(chunk.decimation, 1);
        assert_eq!(chunk.samples.len(), 2);
        let rep = summarize_trace_samples("y", chunk.decimation, 40.0, chunk.samples);
        assert_eq!(rep.captured, 2);
        assert_eq!(rep.fwc_samples, 1);
        assert!((rep.peak_iq_a - 0.450).abs() < 1.0e-6);
        assert!((rep.rms_err_mrad - 0.25).abs() < 1.0e-6);
        assert!(rep.rms_err_um.is_some());

        // `decode_trace_status` + `summarize_trace_samples` empty/non-linear (`mm_per_rev = 0`) + invalid error cases
        let st_wire = build_frame(0x81, &[0x00, FUNC_TRACE_RING, 0x00, 0x02, 0x07]).unwrap();
        let st_parsed = parse_frame(&st_wire).unwrap();
        let st_dec = decode_trace_status(&st_parsed).unwrap();
        assert_eq!(st_dec.captured, 512);
        assert!(st_dec.armed && st_dec.triggered && st_dec.complete);
        assert!(decode_trace_status(&parsed).is_err());
        assert!(decode_trace_chunk(&parsed).is_err());
        let empty_rep = summarize_trace_samples("e", 1, 0.0, Vec::new());
        assert_eq!(empty_rep.captured, 0);
        assert!(empty_rep.rms_err_um.is_none());

        // Extended 26 B (24 B payload) `k2foc-fw` `FUNC_ERR_DETAIL` (`0x13`) decoder
        assert!(decode_k2foc_err_detail(&parsed).is_err());
        let short_13 = parse_frame(&build_frame(0x81, &[0x00, FUNC_ERR_DETAIL, 1, 2]).unwrap()).unwrap();
        assert!(decode_k2foc_err_detail(&short_13).is_err());
        for (code, expected_label, boot_flag, key, c_exp, c_act) in [
            (0u8, "pending", 0u8, 0x024Bu16, 0x1234u16, 0x1234u16),
            (1u8, "running", 0u8, 0x024Bu16, 0x1234u16, 0x1234u16),
            (2u8, "passed", 1u8, 0x024Bu16, 0xABCDu16, 0xABCDu16),
            (3u8, "faulted", 1u8, 0xFFFFu16, 0x1111u16, 0x2222u16),
            (9u8, "unknown", 1u8, 0x024Bu16, 0x5555u16, 0x5555u16),
        ] {
            let mut p = vec![0x02u8, FUNC_ERR_DETAIL];
            p.extend_from_slice(&(1u32 << 12).to_le_bytes()); // ERR_BIT_SHUNT_MISMATCH
            p.extend_from_slice(&(-1.25_f32).to_le_bytes());
            p.extend_from_slice(&key.to_le_bytes());
            p.extend_from_slice(&c_exp.to_le_bytes());
            p.extend_from_slice(&c_act.to_le_bytes());
            p.extend_from_slice(&2031u16.to_le_bytes());
            p.extend_from_slice(&2064u16.to_le_bytes());
            p.extend_from_slice(&1030u16.to_le_bytes()); // 1.030 ohm
            p.extend_from_slice(&24550u16.to_le_bytes()); // 24.550 V
            p.push(code);
            p.push(boot_flag);
            let f = parse_frame(&build_frame(0x83, &p).unwrap()).unwrap();
            let ed = decode_k2foc_err_detail(&f).unwrap();
            assert_eq!(ed.status, 0x02);
            assert_eq!(ed.error_code, 1u32 << 12);
            assert_eq!(ed.errors, vec!["motor phase resistance mismatch"]);
            assert!((ed.iq_fdb_a - (-1.25)).abs() < 1e-6);
            assert_eq!(ed.raw_flash_key, key);
            assert_eq!(ed.flash_key_ok, key == 0x024B);
            assert_eq!(ed.flash_csum_ok, c_exp == c_act);
            assert_eq!(ed.adc_ia_zero_lsb, 2031);
            assert_eq!(ed.adc_ib_zero_lsb, 2064);
            assert!((ed.measured_loop_r_ohm - 1.03).abs() < 1e-4);
            assert!((ed.vbus_v - 24.55).abs() < 1e-4);
            assert_eq!(ed.shunt_probe_code, code);
            assert_eq!(ed.shunt_probe, expected_label);
            assert_eq!(ed.boot_confirmed, boot_flag != 0);
        }
    }
}
