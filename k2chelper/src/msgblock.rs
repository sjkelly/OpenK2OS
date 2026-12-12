//! Klipper MCU wire protocol message block framing, CRC16-CCITT, signed VLQ
//! integer codec, and 32/64-bit MCU clock conversion helpers
//! (pure-Rust `#![no_std]` port of Klipper `chelper/msgblock.c`).

use crate::pyhelper::errorf_str;

pub const MESSAGE_MIN: usize = 5;
pub const MESSAGE_MAX: usize = 64;
pub const MESSAGE_HEADER_SIZE: usize = 2;
pub const MESSAGE_TRAILER_SIZE: usize = 3;
pub const MESSAGE_POS_LEN: usize = 0;
pub const MESSAGE_POS_SEQ: usize = 1;
pub const MESSAGE_TRAILER_CRC: usize = 3;
pub const MESSAGE_TRAILER_SYNC: usize = 1;
pub const MESSAGE_PAYLOAD_MAX: usize = MESSAGE_MAX - MESSAGE_MIN;
pub const MESSAGE_SEQ_MASK: u8 = 0x0f;
pub const MESSAGE_DEST: u8 = 0x10;
pub const MESSAGE_SYNC: u8 = 0x7e;
pub const MAX_CLOCK: u64 = 0x7fff_ffff_ffff_ffff;
pub const BACKGROUND_PRIORITY_CLOCK: u64 = 0x7fff_ffff_0000_0000;

#[derive(Clone, Copy, Debug)]
pub struct QueueMessage {
    pub len: i32,
    pub msg: [u8; MESSAGE_MAX],
    pub min_clock: u64,
    pub req_clock: u64,
    pub sent_time: f64,
    pub receive_time: f64,
    pub notify_id: u64,
}

impl QueueMessage {
    #[inline]
    pub const fn new() -> Self {
        Self {
            len: 0,
            msg: [0u8; MESSAGE_MAX],
            min_clock: 0,
            req_clock: 0,
            sent_time: 0.0,
            receive_time: 0.0,
            notify_id: 0,
        }
    }
}

impl Default for QueueMessage {
    #[inline]
    fn default() -> Self {
        Self::new()
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ClockEstimate {
    pub conv_clock: u64,
    pub conv_time: f64,
    pub est_freq: f64,
}

/// Compute Klipper's CRC16-CCITT checksum over `buf`.
#[inline]
pub fn msgblock_crc16_ccitt_slice(buf: &[u8]) -> u16 {
    let mut crc: u16 = 0xffff;
    for &b in buf {
        let mut data = b ^ ((crc & 0xff) as u8);
        data ^= data << 4;
        crc = (((data as u16) << 8) | (crc >> 8)) ^ ((data >> 4) as u16) ^ ((data as u16) << 3);
    }
    crc
}

/// CFFI / raw-pointer CRC16-CCITT helper matching `uint16_t msgblock_crc16_ccitt(uint8_t *buf, uint8_t len)`.
#[no_mangle]
pub unsafe extern "C" fn msgblock_crc16_ccitt(buf: *const u8, len: u8) -> u16 {
    if buf.is_null() || len == 0 {
        return 0xffff;
    }
    let slice = core::slice::from_raw_parts(buf, len as usize);
    msgblock_crc16_ccitt_slice(slice)
}

/// Safe slice implementation of `msgblock_check`.
///
/// Returns:
/// - `> 0`: valid frame length (`MESSAGE_MIN..=MESSAGE_MAX`) at the start of `buf`
/// - `0`: need more bytes (`buf.len() < MESSAGE_MIN` or `buf.len() < msglen`)
/// - `< 0`: negated number of leading bytes to discard before resynchronizing
pub fn msgblock_check_slice(need_sync: &mut u8, buf: &[u8]) -> i32 {
    if buf.len() < MESSAGE_MIN {
        return 0;
    }
    if *need_sync == 0 {
        let msglen = buf[MESSAGE_POS_LEN] as usize;
        if (MESSAGE_MIN..=MESSAGE_MAX).contains(&msglen) {
            let msgseq = buf[MESSAGE_POS_SEQ];
            if (msgseq & !MESSAGE_SEQ_MASK) == MESSAGE_DEST {
                if buf.len() < msglen {
                    return 0;
                }
                if buf[msglen - MESSAGE_TRAILER_SYNC] == MESSAGE_SYNC {
                    let msgcrc = ((buf[msglen - MESSAGE_TRAILER_CRC] as u16) << 8)
                        | (buf[msglen - MESSAGE_TRAILER_CRC + 1] as u16);
                    let crc = msgblock_crc16_ccitt_slice(&buf[..msglen - MESSAGE_TRAILER_SIZE]);
                    if crc == msgcrc {
                        return msglen as i32;
                    }
                }
            }
        }
    }

    // Error / resync path: discard bytes up to and including the next `MESSAGE_SYNC`.
    if let Some(pos) = buf.iter().position(|&b| b == MESSAGE_SYNC) {
        *need_sync = 0;
        return -((pos as i32) + 1);
    }
    *need_sync = 1;
    -(buf.len() as i32)
}

/// CFFI / dynamic symbol export for verifying a raw MCU message block
/// (required by `nix/verify-c-helper.py`).
#[no_mangle]
pub unsafe extern "C" fn msgblock_check(
    need_sync: *mut u8,
    buf: *const u8,
    buf_len: i32,
) -> i32 {
    if buf_len < MESSAGE_MIN as i32 {
        return 0;
    }
    if need_sync.is_null() || buf.is_null() {
        return 0;
    }
    let slice = core::slice::from_raw_parts(buf, buf_len as usize);
    msgblock_check_slice(&mut *need_sync, slice)
}

/// Encode `v` in Klipper's signed variable-length quantity (VLQ) format into `out`
/// (`out` must have at least 5 bytes available) and return the number of bytes written (1..=5).
#[inline]
pub fn encode_int(out: &mut [u8], v: u32) -> usize {
    let sv = v as i32;
    let mut i = 0usize;
    if (-((1i32) << 5)..((3i32) << 5)).contains(&sv) {
        out[0] = (v & 0x7f) as u8;
        return 1;
    }
    if (-((1i32) << 12)..((3i32) << 12)).contains(&sv) {
        out[0] = (((v >> 7) & 0x7f) as u8) | 0x80;
        out[1] = (v & 0x7f) as u8;
        return 2;
    }
    if (-((1i32) << 19)..((3i32) << 19)).contains(&sv) {
        out[0] = (((v >> 14) & 0x7f) as u8) | 0x80;
        out[1] = (((v >> 7) & 0x7f) as u8) | 0x80;
        out[2] = (v & 0x7f) as u8;
        return 3;
    }
    if (-((1i32) << 26)..((3i32) << 26)).contains(&sv) {
        out[0] = (((v >> 21) & 0x7f) as u8) | 0x80;
        out[1] = (((v >> 14) & 0x7f) as u8) | 0x80;
        out[2] = (((v >> 7) & 0x7f) as u8) | 0x80;
        out[3] = (v & 0x7f) as u8;
        return 4;
    }
    out[i] = ((v >> 28) as u8) | 0x80;
    i += 1;
    out[i] = (((v >> 21) & 0x7f) as u8) | 0x80;
    i += 1;
    out[i] = (((v >> 14) & 0x7f) as u8) | 0x80;
    i += 1;
    out[i] = (((v >> 7) & 0x7f) as u8) | 0x80;
    i += 1;
    out[i] = (v & 0x7f) as u8;
    5
}

/// Decode a single Klipper VLQ integer from `payload` starting at `*pos`.
#[inline]
pub fn parse_int(payload: &[u8], pos: &mut usize) -> Option<u32> {
    if *pos >= payload.len() {
        return None;
    }
    let mut c = payload[*pos];
    *pos += 1;
    let mut v = (c & 0x7f) as u32;
    if (c & 0x60) == 0x60 {
        v |= (-0x20i32) as u32;
    }
    while (c & 0x80) != 0 {
        if *pos >= payload.len() {
            return None;
        }
        c = payload[*pos];
        *pos += 1;
        v = v.wrapping_shl(7) | ((c & 0x7f) as u32);
    }
    Some(v)
}

/// Decode the VLQ payload of a framed MCU message (`[len, seq, payload..., crc_hi, crc_lo, 0x7e]`)
/// into `data`. Returns `0` on exact match, or `-1` if malformed or length-mismatched.
pub fn msgblock_decode(data: &mut [u32], msg: &[u8]) -> i32 {
    if msg.len() < MESSAGE_MIN {
        return -1;
    }
    let payload = &msg[MESSAGE_HEADER_SIZE..msg.len() - MESSAGE_TRAILER_SIZE];
    let mut pos = 0usize;
    for slot in data.iter_mut() {
        match parse_int(payload, &mut pos) {
            Some(v) => *slot = v,
            None => return -1,
        }
    }
    if pos != payload.len() {
        return -1;
    }
    0
}

/// Raw-pointer wrapper around `msgblock_decode` matching upstream C `msgblock_decode`.
pub unsafe fn msgblock_decode_ptr(
    data: *mut u32,
    data_len: i32,
    msg: *const u8,
    msg_len: i32,
) -> i32 {
    if data_len < 0 || msg_len < MESSAGE_MIN as i32 || msg.is_null() {
        return -1;
    }
    if data_len > 0 && data.is_null() {
        return -1;
    }
    let data_slice = if data_len == 0 {
        &mut []
    } else {
        core::slice::from_raw_parts_mut(data, data_len as usize)
    };
    let msg_slice = core::slice::from_raw_parts(msg, msg_len as usize);
    msgblock_decode(data_slice, msg_slice)
}

/// Construct a `QueueMessage` filled with raw payload bytes `data`.
#[inline]
pub fn message_fill(data: &[u8]) -> QueueMessage {
    let mut qm = QueueMessage::new();
    let n = data.len().min(MESSAGE_MAX);
    qm.msg[..n].copy_from_slice(&data[..n]);
    qm.len = n as i32;
    qm
}

/// Encode a slice of 32-bit VLQ words into a `QueueMessage` payload
/// (`len <= MESSAGE_PAYLOAD_MAX`). Logs `"Encode error"` and returns `None` on overflow.
pub fn encode_msg_u32s(data: &[u32]) -> Option<QueueMessage> {
    let mut qm = QueueMessage::new();
    let mut pos = 0usize;
    let mut scratch = [0u8; 5];
    for &word in data {
        let n = encode_int(&mut scratch, word);
        if pos + n > MESSAGE_PAYLOAD_MAX {
            errorf_str("Encode error");
            return None;
        }
        qm.msg[pos..pos + n].copy_from_slice(&scratch[..n]);
        pos += n;
    }
    qm.len = pos as i32;
    Some(qm)
}

/// Extend a 32-bit MCU clock value to 64 bits relative to `last_clock`.
#[inline]
pub fn clock_from_clock32(last_clock: u64, clock32: u32) -> u64 {
    let diff = clock32.wrapping_sub(last_clock as u32) as i32;
    last_clock.wrapping_add(diff as i64 as u64)
}

/// Convert a 64-bit MCU clock value to host estimated time in seconds.
#[inline]
pub fn clock_to_time(ce: &ClockEstimate, clock: u64) -> f64 {
    let diff = clock.wrapping_sub(ce.conv_clock) as i64;
    ce.conv_time + (diff as f64) / ce.est_freq
}

/// Convert a host time in seconds to the nearest 64-bit MCU clock value.
/// Saturates at `0` and `MAX_CLOCK` so negative deltas before `conv_time` never
/// wrap unsigned `u64` above `MAX_CLOCK`.
#[inline]
pub fn clock_from_time(ce: &ClockEstimate, time: f64) -> u64 {
    let raw = (time - ce.conv_time) * ce.est_freq + 0.5;
    if !(raw >= -9.0e18 && raw <= 9.0e18) {
        return if raw < 0.0 { 0 } else { MAX_CLOCK };
    }
    let delta = raw as i64;
    if delta < 0 {
        ce.conv_clock.saturating_sub(delta.unsigned_abs())
    } else {
        ce.conv_clock.saturating_add(delta as u64).min(MAX_CLOCK)
    }
}

/// Populate a `ClockEstimate` structure.
#[inline]
pub fn clock_fill(ce: &mut ClockEstimate, est_freq: f64, conv_time: f64, conv_clock: u64) {
    ce.est_freq = est_freq;
    ce.conv_time = conv_time;
    ce.conv_clock = conv_clock;
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec::Vec;

    fn frame_payload(seq: u8, payload: &[u8]) -> Vec<u8> {
        let msglen = MESSAGE_MIN + payload.len();
        let mut frame = Vec::with_capacity(msglen);
        frame.push(msglen as u8);
        frame.push(MESSAGE_DEST | (seq & MESSAGE_SEQ_MASK));
        frame.extend_from_slice(payload);
        let crc = msgblock_crc16_ccitt_slice(&frame);
        frame.push((crc >> 8) as u8);
        frame.push((crc & 0xff) as u8);
        frame.push(MESSAGE_SYNC);
        frame
    }

    #[test]
    fn test_crc16_ccitt_known_vectors() {
        // Standard CCITT-FALSE ("123456789" -> 0x29B1? Note Klipper uses reflected/LSB-first CCITT!).
        // Verify empty frame header [5, 0x10]:
        let hdr = [5u8, 0x10u8];
        let crc = unsafe { msgblock_crc16_ccitt(hdr.as_ptr(), hdr.len() as u8) };
        let frame = [5u8, 0x10u8, (crc >> 8) as u8, (crc & 0xff) as u8, MESSAGE_SYNC];
        let mut need_sync = 0u8;
        let checked = unsafe { msgblock_check(&mut need_sync, frame.as_ptr(), frame.len() as i32) };
        assert_eq!(checked, 5);
        assert_eq!(need_sync, 0);
    }

    #[test]
    fn test_msgblock_check_framing_and_resync() {
        let qm = encode_msg_u32s(&[42, 1000, (-5i32) as u32]).unwrap();
        let valid = frame_payload(3, &qm.msg[..qm.len as usize]);

        // Partial data (< MESSAGE_MIN and < msglen) returns 0 without setting need_sync.
        let mut need_sync = 0u8;
        assert_eq!(msgblock_check_slice(&mut need_sync, &valid[..3]), 0);
        assert_eq!(need_sync, 0);
        assert_eq!(
            msgblock_check_slice(&mut need_sync, &valid[..valid.len() - 1]),
            0
        );
        assert_eq!(need_sync, 0);

        // Full valid frame returns frame length.
        assert_eq!(
            msgblock_check_slice(&mut need_sync, &valid),
            valid.len() as i32
        );

        // Corrupted 6-byte frame without trailing sync in chunk sets need_sync = 1 and discards all.
        let bad_no_sync = [6u8, 0x10, 1, 2, 3, 4];
        assert_eq!(msgblock_check_slice(&mut need_sync, &bad_no_sync), -6);
        assert_eq!(need_sync, 1);

        // Next chunk has garbage + 0x7e sync + valid frame:
        let mut stream = Vec::from(&b"junk\x7e"[..]);
        stream.extend_from_slice(&valid);
        let res = msgblock_check_slice(&mut need_sync, &stream);
        assert_eq!(res, -5); // Discards "junk\x7e"
        assert_eq!(need_sync, 0);

        let res2 = msgblock_check_slice(&mut need_sync, &stream[5..]);
        assert_eq!(res2, valid.len() as i32);
    }

    #[test]
    fn test_vlq_boundaries_and_decode_roundtrip() {
        let boundary_values: &[i32] = &[
            i32::MIN,
            i32::MIN + 1,
            -(1 << 26) - 1,
            -(1 << 26),
            -(1 << 19) - 1,
            -(1 << 19),
            -(1 << 12) - 1,
            -(1 << 12),
            -(1 << 5) - 1,
            -(1 << 5), // -32 (1 byte min)
            -31,
            -1,
            0,
            1,
            95,        // (3 << 5) - 1 (1 byte max)
            96,        // 3 << 5 (2 bytes min)
            (3 << 12) - 1,
            3 << 12,
            (3 << 19) - 1,
            3 << 19,
            (3 << 26) - 1,
            3 << 26,
            i32::MAX - 1,
            i32::MAX,
        ];

        // Check expected byte lengths at exact signed VLQ thresholds.
        let mut buf = [0u8; 5];
        assert_eq!(encode_int(&mut buf, (-33i32) as u32), 2);
        assert_eq!(encode_int(&mut buf, (-32i32) as u32), 1);
        assert_eq!(encode_int(&mut buf, 95u32), 1);
        assert_eq!(encode_int(&mut buf, 96u32), 2);
        assert_eq!(encode_int(&mut buf, (-4097i32) as u32), 3);
        assert_eq!(encode_int(&mut buf, (-4096i32) as u32), 2);
        assert_eq!(encode_int(&mut buf, ((3 << 12) - 1) as u32), 2);
        assert_eq!(encode_int(&mut buf, (3 << 12) as u32), 3);
        assert_eq!(encode_int(&mut buf, (-(1 << 26) - 1) as u32), 5);
        assert_eq!(encode_int(&mut buf, (-(1 << 26)) as u32), 4);
        assert_eq!(encode_int(&mut buf, ((3 << 26) - 1) as u32), 4);
        assert_eq!(encode_int(&mut buf, (3 << 26) as u32), 5);

        for chunk in boundary_values.chunks(6) {
            let words: Vec<u32> = chunk.iter().map(|&x| x as u32).collect();
            let qm = encode_msg_u32s(&words).unwrap();
            let framed = frame_payload(7, &qm.msg[..qm.len as usize]);
            let mut decoded = alloc::vec![0u32; words.len()];
            assert_eq!(msgblock_decode(&mut decoded, &framed), 0);
            assert_eq!(decoded, words);

            // Wrong expected word count must return -1.
            let mut too_few = alloc::vec![0u32; words.len() - 1];
            assert_eq!(msgblock_decode(&mut too_few, &framed), -1);
            let mut too_many = alloc::vec![0u32; words.len() + 1];
            assert_eq!(msgblock_decode(&mut too_many, &framed), -1);
        }

        // Payload > 59 bytes must return None.
        let huge = [u32::MAX / 2; 15]; // 15 * 5 = 75 > 59
        assert!(encode_msg_u32s(&huge).is_none());
    }

    #[test]
    fn test_clock_conversions_and_32bit_wraparound() {
        // Wraparound forward across 2^32 boundary:
        let last = 0x0000_0001_ffff_fff0u64;
        let c32 = 0x0000_0020u32; // +0x30 ticks past 2^32 wrap
        assert_eq!(clock_from_clock32(last, c32), 0x0000_0002_0000_0020u64);

        // Slightly behind last_clock across 2^32 boundary:
        let last2 = 0x0000_0002_0000_0010u64;
        let c32_behind = 0xffff_fff0u32; // -0x20 ticks
        assert_eq!(
            clock_from_clock32(last2, c32_behind),
            0x0000_0001_ffff_fff0u64
        );

        let mut ce = ClockEstimate::default();
        clock_fill(&mut ce, 72_000_000.0, 10.0, 720_000_000);
        assert_eq!(clock_from_time(&ce, 10.5), 756_000_000);
        let t = clock_to_time(&ce, 756_000_000);
        assert!((t - 10.5).abs() < 1e-12);
    }
}
