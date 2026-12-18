//! `#![no_std]` CRC-8 (`0xF7`) wire framing and DMA-safe (`<= 63` wire bytes) post-move
//! `512`-sample (`4 KiB` SRAM) burst trace ring buffer (`opcode 0x17`) working identically
//! across multi-drop `/dev/ttyS5` (`k2busd`) and `nozzle_mcu` `64`-byte `transparent_send`.

/// Sync header byte (`0xF7`) shared by all K2 closed-loop servos, belt tensioners, and CFS.
pub const FRAME_HEAD: u8 = 0xF7;
/// Custom Phase 2/3 post-move chunked SRAM trace ring opcode (`<= 63` wire bytes/chunk).
pub const FUNC_TRACE_RING: u8 = 0x17;
pub const TRACE_SUB_STATUS: u8 = 0x01;
pub const TRACE_SUB_ARM: u8 = 0x02;
pub const TRACE_SUB_READ_CHUNK: u8 = 0x03;

/// Max samples per `TRACE_SUB_READ_CHUNK` reply (`5 * 8 = 40` sample bytes + `6` header + `4` frame = `50` wire bytes,
/// strictly `<= 55 B` `nozzle_mcu` `transparent_response` payload cap AND `<= 100 B` stock `DMA1_Channel3` peer RX buffer!).
pub const TRACE_MAX_SAMPLES_PER_CHUNK: usize = 5;
pub const TRACE_RING_CAPACITY: usize = 512;

/// Compact CRC-8 (`poly = 0x07`, `init = 0x00`) over `frame[2..len-1]` matching `k2busd::proto::crc8`.
#[inline]
pub fn crc8_maxim07(bytes: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &b in bytes {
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

/// Encode a `0xF7` frame into a caller-provided stack buffer (zero heap allocation).
/// Returns total wire length (`payload.len() + 4`) or `None` if `out.len() < payload.len() + 4`
/// or `payload.len() > 96` (enforcing the `100`-byte multi-drop DMA safety ceiling!).
pub fn encode_frame_no_alloc(addr: u8, payload: &[u8], out: &mut [u8]) -> Option<usize> {
    if payload.is_empty() || payload.len() > 96 {
        return None;
    }
    let total = payload.len() + 4;
    if out.len() < total {
        return None;
    }
    let len_byte = (payload.len() + 1) as u8;
    out[0] = FRAME_HEAD;
    out[1] = addr;
    out[2] = len_byte;
    out[3..3 + payload.len()].copy_from_slice(payload);
    out[total - 1] = crc8_maxim07(&out[2..total - 1]);
    Some(total)
}

/// Validate and slice a `0xF7` frame in place (`(addr, status, func, data)`).
pub fn decode_frame_no_alloc(frame: &[u8]) -> Option<(u8, u8, u8, &[u8])> {
    if frame.len() < 6 || frame[0] != FRAME_HEAD {
        return None;
    }
    let len_byte = frame[2] as usize;
    if len_byte < 3 || frame.len() != len_byte + 3 {
        return None;
    }
    let expected = crc8_maxim07(&frame[2..frame.len() - 1]);
    if frame[frame.len() - 1] != expected {
        return None;
    }
    Some((frame[1], frame[3], frame[4], &frame[5..frame.len() - 1]))
}

/// `8`-byte fixed-point high-rate servo trace sample (`512 * 8 = 4,096` bytes in `CH32V303` `32 KiB` SRAM).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct TraceSample8 {
    /// Tracking error `\theta_{ref} - \theta_{fdb}` in `0.01 mrad` (`+-327.67 mrad` = `+-2.086 mm` on `40 mm/rev`).
    pub pos_err_0p01_mrad: i16,
    /// Measured torque current `i_q` in `mA` (`+-32.767 A`).
    pub iq_ma: i16,
    /// `LESO` estimated load disturbance acceleration `z_3` scaled by `0.1 rad/s^2` (`+-3,276.7 rad/s^2`).
    pub leso_z3_0p1_rad_s2: i16,
    /// `24 V` voltage-ellipse utilization `0..=255` (`255 = 100%+` full modulation).
    pub v_util_u8: u8,
    /// Bitflags: `bit0 = zazen`, `bit1 = fwc_active`, `bit2 = stall_pin_pb3`, `bit3 = fault`.
    pub flags: u8,
}

impl TraceSample8 {
    #[inline]
    pub fn from_physical(
        pos_err_rad: f32,
        iq_a: f32,
        leso_z3_rad_s2: f32,
        v_util_ratio: f32,
        flags: u8,
    ) -> Self {
        let clamp_i16 = |v: f32| -> i16 {
            if v >= 32_767.0 {
                32_767
            } else if v <= -32_768.0 {
                -32_768
            } else {
                v as i16
            }
        };
        let vu = if v_util_ratio <= 0.0 {
            0u8
        } else if v_util_ratio >= 1.0 {
            255u8
        } else {
            (v_util_ratio * 255.0 + 0.5) as u8
        };
        Self {
            pos_err_0p01_mrad: clamp_i16(pos_err_rad * 100_000.0),
            iq_ma: clamp_i16(iq_a * 1000.0),
            leso_z3_0p1_rad_s2: clamp_i16(leso_z3_rad_s2 * 0.1),
            v_util_u8: vu,
            flags,
        }
    }

    #[inline]
    pub fn to_bytes(self) -> [u8; 8] {
        let e = self.pos_err_0p01_mrad.to_le_bytes();
        let q = self.iq_ma.to_le_bytes();
        let z = self.leso_z3_0p1_rad_s2.to_le_bytes();
        [e[0], e[1], q[0], q[1], z[0], z[1], self.v_util_u8, self.flags]
    }

    #[inline]
    pub fn from_bytes(b: &[u8; 8]) -> Self {
        Self {
            pos_err_0p01_mrad: i16::from_le_bytes([b[0], b[1]]),
            iq_ma: i16::from_le_bytes([b[2], b[3]]),
            leso_z3_0p1_rad_s2: i16::from_le_bytes([b[4], b[5]]),
            v_util_u8: b[6],
            flags: b[7],
        }
    }
}

/// Zero-allocation `512`-sample SRAM burst capture ring buffer (`4 KiB`).
pub struct TraceRing512 {
    buf: [TraceSample8; TRACE_RING_CAPACITY],
    write_idx: usize,
    captured: usize,
    decimation: u8,
    decim_tick: u8,
    armed: bool,
    trigger_on_motion: bool,
    triggered: bool,
}

impl Default for TraceRing512 {
    fn default() -> Self {
        Self::new()
    }
}

impl TraceRing512 {
    pub const fn new() -> Self {
        Self {
            buf: [TraceSample8 {
                pos_err_0p01_mrad: 0,
                iq_ma: 0,
                leso_z3_0p1_rad_s2: 0,
                v_util_u8: 0,
                flags: 0,
            }; TRACE_RING_CAPACITY],
            write_idx: 0,
            captured: 0,
            decimation: 1,
            decim_tick: 0,
            armed: false,
            trigger_on_motion: true,
            triggered: false,
        }
    }

    /// Arm a fresh `512`-sample capture (`decimation = 1..=32` of `7.143 kHz` -> `71.7 ms .. 2.29 s`).
    pub fn arm(&mut self, decimation: u8, trigger_on_motion: bool) {
        self.write_idx = 0;
        self.captured = 0;
        self.decimation = decimation.clamp(1, 32);
        self.decim_tick = 0;
        self.armed = true;
        self.trigger_on_motion = trigger_on_motion;
        self.triggered = !trigger_on_motion;
    }

    #[inline]
    pub fn is_armed(&self) -> bool {
        self.armed
    }

    #[inline]
    pub fn is_triggered(&self) -> bool {
        self.triggered
    }

    #[inline]
    pub fn is_complete(&self) -> bool {
        !self.armed && self.captured > 0
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.captured
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.captured == 0
    }

    /// Push one `7.143 kHz` outer-loop sample; stops automatically once `512` samples fill so the
    /// complete start-of-move transient stays frozen in SRAM for post-`M400` readout!
    pub fn push_outer_tick(&mut self, moving: bool, sample: TraceSample8) {
        if !self.armed {
            return;
        }
        if !self.triggered {
            if moving {
                self.triggered = true;
            } else {
                return;
            }
        }
        self.decim_tick = self.decim_tick.wrapping_add(1);
        if self.decim_tick < self.decimation {
            return;
        }
        self.decim_tick = 0;
        self.buf[self.write_idx] = sample;
        self.write_idx += 1;
        self.captured = self.write_idx;
        if self.captured >= TRACE_RING_CAPACITY {
            self.armed = false;
        }
    }

    /// Encode a DMA-safe (`<= 55` wire bytes) chunk reply for `start_index` (up to `TRACE_MAX_SAMPLES_PER_CHUNK` = 5 samples).
    pub fn encode_chunk_reply(
        &self,
        addr: u8,
        status_byte: u8,
        start_index: u16,
        req_count: u8,
        out_wire: &mut [u8; 64],
    ) -> Option<usize> {
        let start = (start_index as usize).min(self.captured);
        let avail = self.captured.saturating_sub(start);
        let n = avail
            .min((req_count as usize).max(1))
            .min(TRACE_MAX_SAMPLES_PER_CHUNK);

        let mut payload = [0u8; 60];
        payload[0] = status_byte;
        payload[1] = FUNC_TRACE_RING;
        let idx_le = (start as u16).to_le_bytes();
        payload[2] = idx_le[0];
        payload[3] = idx_le[1];
        payload[4] = n as u8;
        payload[5] = self.decimation;
        let mut off = 6;
        for i in 0..n {
            let b = self.buf[start + i].to_bytes();
            payload[off..off + 8].copy_from_slice(&b);
            off += 8;
        }
        encode_frame_no_alloc(addr, &payload[..off], out_wire)
    }
}

/// Decode a `FUNC_TRACE_RING` chunk frame back into `(start_index, decimation, count, [TraceSample8; 5])`.
pub fn decode_trace_chunk_frame(
    wire: &[u8],
) -> Option<(u16, u8, usize, [TraceSample8; TRACE_MAX_SAMPLES_PER_CHUNK])> {
    let (_addr, _st, func, data) = decode_frame_no_alloc(wire)?;
    if func != FUNC_TRACE_RING || data.len() < 4 {
        return None;
    }
    let start_idx = u16::from_le_bytes([data[0], data[1]]);
    let n = data[2] as usize;
    let decim = data[3];
    if n > TRACE_MAX_SAMPLES_PER_CHUNK || data.len() != 4 + n * 8 {
        return None;
    }
    let mut out = [TraceSample8::default(); TRACE_MAX_SAMPLES_PER_CHUNK];
    for (i, slot) in out.iter_mut().enumerate().take(n) {
        let mut raw = [0u8; 8];
        raw.copy_from_slice(&data[4 + i * 8..12 + i * 8]);
        *slot = TraceSample8::from_bytes(&raw);
    }
    Some((start_idx, decim, n, out))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn trace_ring_captures_512_samples_and_chunks_strictly_under_64_wire_bytes() {
        let mut ring = TraceRing512::new();
        ring.arm(2, true);
        // Idle ticks before motion should not trigger capture
        for _ in 0..10 {
            ring.push_outer_tick(false, TraceSample8::default());
        }
        assert_eq!(ring.len(), 0);

        for k in 0..1100 {
            let s = TraceSample8::from_physical(
                (k as f32) * 1.0e-5,
                0.42,
                -120.0,
                0.35,
                0x03,
            );
            ring.push_outer_tick(true, s);
        }
        assert!(ring.is_complete());
        assert_eq!(ring.len(), TRACE_RING_CAPACITY);

        let mut wire = [0u8; 64];
        let mut cursor = 0u16;
        let mut recovered = 0usize;
        while (cursor as usize) < ring.len() {
            let wlen = ring
                .encode_chunk_reply(0x81, 0x00, cursor, 7, &mut wire)
                .expect("encode chunk");
            assert!(
                wlen <= 55,
                "chunk wire len {wlen} must fit <= 55B nozzle_mcu transparent_response payload cap AND <= 100B DMA1_Channel3"
            );
            let (idx, decim, n, samples) =
                decode_trace_chunk_frame(&wire[..wlen]).expect("decode chunk");
            assert_eq!(idx, cursor);
            assert_eq!(decim, 2);
            assert!(n >= 1 && n <= 5);
            assert_eq!(samples[0].iq_ma, 420);
            recovered += n;
            cursor += n as u16;
        }
        assert_eq!(recovered, TRACE_RING_CAPACITY);

        // Edge cases: Default trait, empty check, immediate trigger (`trigger_on_motion = false`), and invalid frames
        let mut r2 = TraceRing512::default();
        assert!(r2.is_empty());
        assert!(!r2.is_armed() && !r2.is_triggered());
        r2.arm(1, false);
        assert!(r2.is_armed() && r2.is_triggered());
        assert!(decode_trace_chunk_frame(&[0xF7, 0x81, 0x02]).is_none());
        let mut non_trace = [0u8; 64];
        let n_nt = encode_frame_no_alloc(0x81, &[0x00, 0x0F, b'a', b'b'], &mut non_trace).unwrap();
        assert!(decode_trace_chunk_frame(&non_trace[..n_nt]).is_none());

        // Saturation, buffer-bound, bad-len, bad-CRC, and malformed trace chunk edges
        let mut tiny = [0u8; 5];
        assert!(encode_frame_no_alloc(0x81, &[], &mut non_trace).is_none());
        assert!(encode_frame_no_alloc(0x81, &[0u8; 97], &mut [0u8; 128]).is_none());
        assert!(encode_frame_no_alloc(0x81, &[0x00, 0x0F], &mut tiny).is_none());
        assert!(decode_frame_no_alloc(&[0xF7, 0x81, 0x02, 0x00, 0x0F, 0x00]).is_none());
        non_trace[n_nt - 1] ^= 0x55;
        assert!(decode_frame_no_alloc(&non_trace[..n_nt]).is_none());

        let sat_hi = TraceSample8::from_physical(9.0, 50.0, 900_000.0, 1.5, 0x0F);
        assert_eq!(sat_hi.pos_err_0p01_mrad, 32_767);
        assert_eq!(sat_hi.iq_ma, 32_767);
        assert_eq!(sat_hi.leso_z3_0p1_rad_s2, 32_767);
        assert_eq!(sat_hi.v_util_u8, 255);
        let sat_lo = TraceSample8::from_physical(-9.0, -50.0, -900_000.0, -0.2, 0x00);
        assert_eq!(sat_lo.pos_err_0p01_mrad, -32_768);
        assert_eq!(sat_lo.iq_ma, -32_768);
        assert_eq!(sat_lo.leso_z3_0p1_rad_s2, -32_768);
        assert_eq!(sat_lo.v_util_u8, 0);

        let mut bad_chunk = [0u8; 64];
        let nb = encode_frame_no_alloc(0x81, &[0x00, FUNC_TRACE_RING, 0, 0, 9, 1], &mut bad_chunk).unwrap();
        assert!(decode_trace_chunk_frame(&bad_chunk[..nb]).is_none());
    }
}
