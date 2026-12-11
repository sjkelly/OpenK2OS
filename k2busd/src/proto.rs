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
pub const FUNC_SYS_PARAM: u8 = 0x06;
pub const FUNC_FLASH_PARAM: u8 = 0x07;
pub const FUNC_GET: u8 = 0x08;
pub const FUNC_PROTECTION: u8 = 0x0C;

pub const SYS_PARAM_WRITE: u8 = 0x01;
pub const SYS_PARAM_READ: u8 = 0x02;
pub const SYS_PARAM_APPLY: u8 = 0x03;
pub const SYS_PARAM_UNREADABLE: u8 = 0xAF;
pub const GET_MCU_TEMP: u8 = 0x11;

/// Motor parameters blocked from RAM writes at the bus daemon boundary:
///   0x09, 0x0A, 0x19 - factory encoder/phase calibration values
///   0x5E, 0x6E       - speed/current FAL enable (idle bus lockup bug)
pub const BLOCKED_WRITE_PARAM_IDS: [u8; 5] = [0x09, 0x0A, 0x19, 0x5E, 0x6E];

/// Read-only motor requests that can safely be retried once in strict mode.
const READ_REQUESTS: [(u8, u8); 3] = [(0x0C, 0x0B), (0x06, 0x02), (0x11, 0x04)];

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
    if !is_motor_addr(addr) || payload.len() < 3 {
        return false;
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
/// - Opcode `0x07` (motor flash write/save) on motor or broadcast addresses.
/// - Opcode `0x06` sub-command `0x01` (RAM write) targeting factory calibration
///   IDs (`0x09`, `0x0A`, `0x19`) or FAL enables (`0x5E`, `0x6E`).
pub fn validate_motor_tx_safety(addr: u8, payload: &[u8]) -> Result<(), String> {
    if !(is_motor_addr(addr) || is_broadcast(addr)) || payload.len() < 2 {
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
            "blocked for safety: writing motor param 0x{:02x} (calibration or FAL) is forbidden",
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
        0x0C | 0x42 | 0x43 | 0x5E | 0x6E | 0x7A | 0x80 | 0xAD | 0xC8 | 0xD9 => ParamType::Uint16,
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
        // CFS traffic unaffected
        assert!(validate_motor_tx_safety(0x01, &[0xFF, 0x07, 0x01]).is_ok());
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
    }
}
