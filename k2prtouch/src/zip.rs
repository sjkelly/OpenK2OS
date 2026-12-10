// SPDX-License-Identifier: GPL-3.0-or-later
//! Exact port of `k2-extras/prtouch_open/zip.py::unzip_data`.

/// Return codes:
/// - `>= 0`: number of decoded samples written to `out` (`0..=255`)
/// - `-1`: truncated PRTouch zip header (`blob.len() < 1 + selector_count`)
/// - `-2`: truncated PRTouch zip payload (`payload_pos + width > blob.len()`)
/// - `-3`: output buffer capacity `out.len() < count`
pub fn unzip_data_slice(blob: &[u8], signed: bool, out: &mut [i64]) -> i32 {
    if blob.is_empty() {
        return 0;
    }

    let count = blob[0] as usize;
    if count == 0 {
        return 0;
    }

    let selector_count = (count + 3) / 4;
    let mut payload_pos = 1 + selector_count;
    if blob.len() < payload_pos {
        return -1;
    }

    if out.len() < count {
        return -3;
    }

    let mut accumulator: i64 = 0;
    for sample_index in 0..count {
        let group = sample_index / 4;
        let selector_index = selector_count - group;
        let selector = blob[selector_index];
        let shift = (sample_index % 4) * 2;
        let width = (((selector >> shift) & 0x03) as usize) + 1;

        let end = payload_pos + width;
        if end > blob.len() {
            return -2;
        }

        let delta: i64 = match width {
            1 => (blob[payload_pos] as i8) as i64,
            2 => i16::from_le_bytes([blob[payload_pos], blob[payload_pos + 1]]) as i64,
            3 => {
                let raw24 = (blob[payload_pos] as u32)
                    | ((blob[payload_pos + 1] as u32) << 8)
                    | ((blob[payload_pos + 2] as u32) << 16);
                (((raw24 << 8) as i32) >> 8) as i64
            }
            4 => i32::from_le_bytes([
                blob[payload_pos],
                blob[payload_pos + 1],
                blob[payload_pos + 2],
                blob[payload_pos + 3],
            ]) as i64,
            _ => unreachable!(),
        };

        payload_pos = end;
        accumulator = accumulator.wrapping_add(delta);
        if !signed {
            accumulator &= 0xffff_ffff;
        }
        out[sample_index] = accumulator;
    }

    count as i32
}
