//! Clean-room PRTouch delta-zip encoder, wire-compatible with `k2prtouch::zip::unzip_data_slice`.
//!
//! Wire layout (`[count, sel[selector_count-1], ..., sel[0], delta_bytes...]`):
//! - Byte `0`: sample count `N` (`0..=64`).
//! - Bytes `1..=selector_count`, where `selector_count = (N + 3) / 4`:
//!   sample `i` places its 2-bit `(width - 1)` code (`0..=3` for 1/2/3/4 LE bytes) in
//!   `sel[selector_count - 1 - (i / 4)]` at bit shift `(i % 4) * 2`.
//! - Following `1 + selector_count`: packed little-endian signed deltas `val[i] - val[i-1]`
//!   (with `val[-1] = 0`).

/// Maximum samples accumulated in a single Klipper packet before flushing (`<= 48` payload bytes).
pub const ZIP_MAX_SAMPLES: usize = 64;
pub const ZIP_MAX_PAYLOAD: usize = 64;

/// Streaming delta-zip accumulator matching Creality's `prtouch` packetizer.
#[derive(Debug, Clone)]
pub struct DeltaZipEncoder {
    count: usize,
    prev: i32,
    /// Per-sample 2-bit width codes (`0..=3` -> `1..=4` bytes).
    widths: [u8; ZIP_MAX_SAMPLES],
    payload: [u8; ZIP_MAX_PAYLOAD],
    payload_len: usize,
}

impl DeltaZipEncoder {
    pub const fn new() -> Self {
        Self {
            count: 0,
            prev: 0,
            widths: [0u8; ZIP_MAX_SAMPLES],
            payload: [0u8; ZIP_MAX_PAYLOAD],
            payload_len: 0,
        }
    }

    pub fn reset(&mut self) {
        self.count = 0;
        self.prev = 0;
        self.payload_len = 0;
    }

    #[inline]
    pub const fn count(&self) -> usize {
        self.count
    }

    /// Total encoded wire length (`1 + ceil(count / 4) + payload_len`) if finalized now.
    #[inline]
    pub const fn encoded_len(&self) -> usize {
        if self.count == 0 {
            0
        } else {
            1 + self.count.div_ceil(4) + self.payload_len
        }
    }

    /// Append one 32-bit sample (`i32` or `u32 as i32`) and return the new total encoded length.
    /// Returns `None` if adding this sample would exceed buffer capacity.
    pub fn push(&mut self, value: i32) -> Option<usize> {
        if self.count >= ZIP_MAX_SAMPLES {
            return None;
        }
        let delta = value.wrapping_sub(self.prev);
        let (width_code, nbytes): (u8, usize) = if (-128..=127).contains(&delta) {
            (0, 1)
        } else if (-32768..=32767).contains(&delta) {
            (1, 2)
        } else if (-8_388_608..=8_388_607).contains(&delta) {
            (2, 3)
        } else {
            (3, 4)
        };
        if self.payload_len + nbytes > self.payload.len() {
            return None;
        }
        let le = delta.to_le_bytes();
        self.payload[self.payload_len..self.payload_len + nbytes].copy_from_slice(&le[..nbytes]);
        self.payload_len += nbytes;
        self.widths[self.count] = width_code;
        self.count += 1;
        self.prev = value;
        Some(self.encoded_len())
    }

    /// Serialize the accumulated samples into `out`, returning the slice written.
    pub fn finalize<'a>(&self, out: &'a mut [u8]) -> Option<&'a [u8]> {
        if self.count == 0 {
            return Some(&out[..0]);
        }
        let sel_count = self.count.div_ceil(4);
        let total = 1 + sel_count + self.payload_len;
        if out.len() < total {
            return None;
        }
        out[0] = self.count as u8;
        for b in &mut out[1..=sel_count] {
            *b = 0;
        }
        for i in 0..self.count {
            let group = i / 4;
            let sel_idx = sel_count - group;
            let shift = (i % 4) * 2;
            out[sel_idx] |= (self.widths[i] & 0x03) << shift;
        }
        out[1 + sel_count..total].copy_from_slice(&self.payload[..self.payload_len]);
        Some(&out[..total])
    }
}

impl Default for DeltaZipEncoder {
    fn default() -> Self {
        Self::new()
    }
}
