// SPDX-License-Identifier: GPL-3.0-or-later
//! Exact port of `k2-extras/lis2dw_k2.py::LIS2DW_K2._extract_samples`.

use crate::math::round6;

pub const BYTES_PER_SAMPLE: usize = 6;
pub const SAMPLES_PER_BLOCK: i64 = 8;

/// Unpacks concatenated `lis2dw_data` blocks into flat `(ptime, x, y, z)` `f64` quads
/// and computes the final `last_chip_clock` (`seq * 8 + i`).
///
/// Returns:
/// - `>= 0`: number of `(ptime, x, y, z)` samples written
/// - `-1`: invalid `axes_pos` or input lengths
/// - `-2`: `out_samples_f64` capacity too small
pub fn extract_lis2dw_slices(
    concat_data: &[u8],
    block_lens: &[usize],
    sequences: &[u16],
    last_sequence: i64,
    axes_pos: &[i32; 3],
    axes_scale: &[f64; 3],
    time_base: f64,
    chip_base: f64,
    inv_freq: f64,
    out_samples_f64: &mut [f64],
    out_last_chip_clock: &mut i64,
) -> i32 {
    let num_blocks = block_lens.len();
    if sequences.len() < num_blocks {
        return -1;
    }

    let x_pos = axes_pos[0];
    let y_pos = axes_pos[1];
    let z_pos = axes_pos[2];
    if !(0..=2).contains(&x_pos) || !(0..=2).contains(&y_pos) || !(0..=2).contains(&z_pos) {
        return -1;
    }
    let xp = x_pos as usize;
    let yp = y_pos as usize;
    let zp = z_pos as usize;

    let x_scale = axes_scale[0];
    let y_scale = axes_scale[1];
    let z_scale = axes_scale[2];

    let mut count = 0usize;
    let mut seq: i64 = 0;
    let mut i_last: i64 = 0;
    let mut data_off = 0usize;
    let max_samples = out_samples_f64.len() / 4;

    for b in 0..num_blocks {
        let blen = block_lens[b];
        let end_off = match data_off.checked_add(blen) {
            Some(v) if v <= concat_data.len() => v,
            _ => return -1,
        };
        let d = &concat_data[data_off..end_off];
        data_off = end_off;

        let mut seq_diff = (last_sequence - (sequences[b] as i64)) & 0xffff;
        seq_diff -= (seq_diff & 0x8000) << 1;
        seq = last_sequence - seq_diff;

        let msg_cdiff = ((seq * SAMPLES_PER_BLOCK) as f64) - chip_base;
        let n_in_block = d.len() / BYTES_PER_SAMPLE;
        if count + n_in_block > max_samples {
            return -2;
        }

        for idx in 0..n_in_block {
            i_last = idx as i64;
            let base = idx * BYTES_PER_SAMPLE;
            let xlow = d[base] as i32;
            let xhigh = d[base + 1] as i32;
            let ylow = d[base + 2] as i32;
            let yhigh = d[base + 3] as i32;
            let zlow = d[base + 4] as i32;
            let zhigh = d[base + 5] as i32;

            let rx = ((xhigh << 8) | xlow) - ((xhigh & 0x80) << 9);
            let ry = ((yhigh << 8) | ylow) - ((yhigh & 0x80) << 9);
            let rz = ((zhigh << 8) | zlow) - ((zhigh & 0x80) << 9);
            let raw_xyz = [rx as f64, ry as f64, rz as f64];

            let x = round6(raw_xyz[xp] * x_scale);
            let y = round6(raw_xyz[yp] * y_scale);
            let z = round6(raw_xyz[zp] * z_scale);
            let ptime = round6(time_base + (msg_cdiff + (idx as f64)) * inv_freq);

            let out_base = count * 4;
            out_samples_f64[out_base] = ptime;
            out_samples_f64[out_base + 1] = x;
            out_samples_f64[out_base + 2] = y;
            out_samples_f64[out_base + 3] = z;
            count += 1;
        }
    }

    *out_last_chip_clock = seq * SAMPLES_PER_BLOCK + i_last;
    count as i32
}
