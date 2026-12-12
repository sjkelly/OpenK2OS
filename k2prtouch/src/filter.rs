// SPDX-License-Identifier: GPL-3.0-or-later
//! Exact port of `k2-extras/prtouch_open/filter.py` (`TripletMinFilter`,
//! `HighPassIIR`, `LowPassIIR`, `Filter.cal_offset_by_vals`, and
//! `Filter.cal_filter_by_vals`).

use alloc::vec;
use core::f64::consts::PI;

use crate::math::m_fabs;

pub const HP_FILTER_ACQ_FRQ_HZ: f64 = 80.0;
const STACK_CAP: usize = 256;

/// Sliding-window minimum-magnitude over triplets (`TripletMinFilter.apply`).
/// Tie-breaking matches Python `tmp.index(min(tmp))` (picks FIRST minimum: 0, 1, or 2)
/// and emits the original signed value `src[i + min_offset]`.
#[inline]
pub fn apply_triplet_min(src: &[f64], dst: &mut [f64]) {
    let n = src.len();
    if n < 3 {
        dst[..n].copy_from_slice(src);
        return;
    }
    let mut s0 = src[0];
    let mut s1 = src[1];
    let mut a0 = m_fabs(s0);
    let mut a1 = m_fabs(s1);
    for (out_slot, &s2) in dst[..(n - 2)].iter_mut().zip(src[2..n].iter()) {
        let a2 = m_fabs(s2);
        *out_slot = if a0 <= a1 && a0 <= a2 {
            s0
        } else if a1 <= a2 {
            s1
        } else {
            s2
        };
        s0 = s1;
        a0 = a1;
        s1 = s2;
        a1 = a2;
    }
    dst[n - 2] = src[n - 2];
    dst[n - 1] = src[n - 1];
}

/// Single-pole RC high-pass IIR (`HighPassIIR.apply`), in-place on `buf`.
#[inline]
pub fn apply_high_pass_in_place(buf: &mut [f64], cut_frq_hz: f64, acq_frq_hz: f64) {
    if buf.is_empty() {
        return;
    }
    let rc = 1.0 / (2.0 * PI * cut_frq_hz);
    let coff = rc / (rc + 1.0 / acq_frq_hz);

    let mut prev_in = buf[0];
    let mut prev_out = 0.0;
    buf[0] = 0.0;
    for slot in buf.iter_mut().skip(1) {
        let x = *slot;
        let y = (x - prev_in + prev_out) * coff;
        *slot = y;
        prev_in = x;
        prev_out = y;
    }
}

/// Single-pole EMA low-pass (`LowPassIIR.apply`), in-place on `buf`.
#[inline]
pub fn apply_low_pass_in_place(buf: &mut [f64], k: f64) {
    if buf.is_empty() {
        return;
    }
    let one_minus_k = 1.0 - k;
    let mut prev = buf[0];
    for slot in buf.iter_mut().skip(1) {
        let x = *slot;
        prev = prev * one_minus_k + x * k;
        *slot = prev;
    }
}

fn filter_single_channel(
    src: &[f64],
    dst: &mut [f64],
    hft_hz: Option<f64>,
    lft_k1: f64,
) {
    apply_triplet_min(src, dst);
    if let Some(hz) = hft_hz {
        apply_high_pass_in_place(dst, hz, HP_FILTER_ACQ_FRQ_HZ);
    }
    apply_low_pass_in_place(dst, lft_k1);
}

fn finalize_channels(
    s_count: usize,
    ch_slices: &[&[f64]; 4],
    cut_len: usize,
    out_vals: &mut [f64],
    out_vals_len: &mut usize,
    flat_tmp_out: &mut [f64],
    tmp_out_lens: &mut [usize; 4],
) {
    *tmp_out_lens = [0, 0, 0, 0];
    if s_count == 0 {
        *out_vals_len = 0;
        return;
    }

    // Match filter.py lines 210-211 verbatim:
    // if s_count == 0 or not tmp_vals[0]: return [], tmp_vals
    // (When tmp_vals[0] is empty, other channels are returned untrimmed & un-abs'd.)
    if ch_slices[0].is_empty() {
        *out_vals_len = 0;
        let mut off = 0usize;
        for i in 0..s_count {
            let s = ch_slices[i];
            flat_tmp_out[off..off + s.len()].copy_from_slice(s);
            tmp_out_lens[i] = s.len();
            off += s.len();
        }
        return;
    }

    let len0 = ch_slices[0].len();
    let start0 = len0.saturating_sub(cut_len);
    let out_len = len0 - start0;
    let all_cover = ch_slices[..s_count].iter().all(|c| c.len() >= len0);
    if all_cover {
        let dst = &mut out_vals[..out_len];
        match s_count {
            4 => {
                let c0 = &ch_slices[0][start0..len0];
                let c1 = &ch_slices[1][start0..len0];
                let c2 = &ch_slices[2][start0..len0];
                let c3 = &ch_slices[3][start0..len0];
                for k in 0..out_len {
                    dst[k] = m_fabs(c0[k]) + m_fabs(c1[k]) + m_fabs(c2[k]) + m_fabs(c3[k]);
                }
            }
            1 => {
                let c0 = &ch_slices[0][start0..len0];
                for k in 0..out_len {
                    dst[k] = m_fabs(c0[k]);
                }
            }
            _ => {
                for k in 0..out_len {
                    let idx = start0 + k;
                    let mut sum = 0.0;
                    for ch in ch_slices.iter().take(s_count) {
                        sum += m_fabs(ch[idx]);
                    }
                    dst[k] = sum;
                }
            }
        }
    } else {
        for k in 0..out_len {
            let idx = start0 + k;
            let mut sum = 0.0;
            for ch in ch_slices.iter().take(s_count) {
                if idx < ch.len() {
                    sum += m_fabs(ch[idx]);
                }
            }
            out_vals[k] = sum;
        }
    }
    *out_vals_len = out_len;

    let mut off = 0usize;
    for i in 0..s_count {
        let ch = ch_slices[i];
        let start_i = ch.len().saturating_sub(cut_len);
        let trim_len = ch.len() - start_i;
        for k in 0..trim_len {
            flat_tmp_out[off + k] = m_fabs(ch[start_i + k]);
        }
        tmp_out_lens[i] = trim_len;
        off += trim_len;
    }
}

/// Shared execution for `cal_offset_by_vals` (`hft_hz = None`) and
/// `cal_filter_by_vals` (`hft_hz = Some(hz)`).
pub fn apply_filter_chain(
    s_count: usize,
    flat_in: &[f64],
    ch_lens: &[usize],
    hft_hz: Option<f64>,
    lft_k1: f64,
    cut_len: usize,
    out_vals: &mut [f64],
    out_vals_len: &mut usize,
    flat_tmp_out: &mut [f64],
    tmp_out_lens: &mut [usize; 4],
) -> i32 {
    if s_count > 4 || ch_lens.len() < s_count {
        return -1;
    }
    if let Some(hz) = hft_hz {
        if hz == 0.0 {
            return -2;
        }
    }

    let mut max_len = 0usize;
    let mut total_in = 0usize;
    for &l in ch_lens.iter().take(s_count) {
        if l > max_len {
            max_len = l;
        }
        total_in = match total_in.checked_add(l) {
            Some(v) => v,
            None => return -1,
        };
    }
    if flat_in.len() < total_in {
        return -1;
    }

    if max_len <= STACK_CAP {
        let mut bufs = [[0.0f64; STACK_CAP]; 4];
        let mut in_off = 0usize;
        for i in 0..s_count {
            let l = ch_lens[i];
            let src = &flat_in[in_off..in_off + l];
            filter_single_channel(src, &mut bufs[i][..l], hft_hz, lft_k1);
            in_off += l;
        }
        let l0 = if s_count > 0 { ch_lens[0] } else { 0 };
        let l1 = if s_count > 1 { ch_lens[1] } else { 0 };
        let l2 = if s_count > 2 { ch_lens[2] } else { 0 };
        let l3 = if s_count > 3 { ch_lens[3] } else { 0 };
        let slices: [&[f64]; 4] = [
            &bufs[0][..l0],
            &bufs[1][..l1],
            &bufs[2][..l2],
            &bufs[3][..l3],
        ];
        finalize_channels(
            s_count,
            &slices,
            cut_len,
            out_vals,
            out_vals_len,
            flat_tmp_out,
            tmp_out_lens,
        );
    } else {
        let mut v0 = vec![0.0f64; if s_count > 0 { ch_lens[0] } else { 0 }];
        let mut v1 = vec![0.0f64; if s_count > 1 { ch_lens[1] } else { 0 }];
        let mut v2 = vec![0.0f64; if s_count > 2 { ch_lens[2] } else { 0 }];
        let mut v3 = vec![0.0f64; if s_count > 3 { ch_lens[3] } else { 0 }];
        let vecs = [&mut v0[..], &mut v1[..], &mut v2[..], &mut v3[..]];
        let mut in_off = 0usize;
        for i in 0..s_count {
            let l = ch_lens[i];
            let src = &flat_in[in_off..in_off + l];
            filter_single_channel(src, vecs[i], hft_hz, lft_k1);
            in_off += l;
        }
        let slices: [&[f64]; 4] = [&v0[..], &v1[..], &v2[..], &v3[..]];
        finalize_channels(
            s_count,
            &slices,
            cut_len,
            out_vals,
            out_vals_len,
            flat_tmp_out,
            tmp_out_lens,
        );
    }

    0
}
