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
pub const FUNC_GET: u8 = 0x08;

/// Read-only motor requests that can safely be retried once in strict mode.
const READ_REQUESTS: [(u8, u8); 3] = [(0x0C, 0x0B), (0x06, 0x02), (0x11, 0x04)];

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
    if is_motor_addr(addr) && payload.len() >= 2 {
        Some(payload[1])
    } else {
        None
    }
}

/// Whether a request is a side-effect-free motor read eligible for automatic retry.
#[inline]
pub fn is_read_request(addr: u8, payload: &[u8]) -> bool {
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
}
