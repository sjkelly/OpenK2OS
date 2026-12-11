// SPDX-License-Identifier: GPL-3.0-or-later
//! `k2prtouch` — `#![no_std]` C-ABI accelerator for K2-OpenKlipper PRTouch
//! HX711 delta-zip decoding, IIR/triplet filtering, 9-rule contact-detection
//! cascade, and 1600 Hz LIS2DW accelerometer sample unpacking.

#![cfg_attr(all(not(test), not(feature = "std"), panic = "abort"), no_std)]
#![allow(clippy::missing_safety_doc)]

extern crate alloc;

use core::slice;

pub mod filter;
pub mod lis2dw;
pub mod math;
pub mod pres;
pub mod zip;

#[cfg(all(not(test), not(feature = "std"), panic = "abort"))]
mod runtime {
    use core::alloc::{GlobalAlloc, Layout};
    use core::panic::PanicInfo;

    #[cfg_attr(not(target_env = "musl"), link(name = "c"))]
    extern "C" {
        fn malloc(size: usize) -> *mut u8;
        fn free(ptr: *mut u8);
        fn abort() -> !;
    }

    struct LibcAlloc;

    unsafe impl GlobalAlloc for LibcAlloc {
        #[inline]
        unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
            if layout.size() == 0 {
                return layout.align() as *mut u8;
            }
            malloc(layout.size())
        }

        #[inline]
        unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
            if layout.size() != 0 && !ptr.is_null() {
                free(ptr);
            }
        }
    }

    #[global_allocator]
    static ALLOCATOR: LibcAlloc = LibcAlloc;

    #[panic_handler]
    fn panic(_info: &PanicInfo) -> ! {
        unsafe { abort() }
    }

    #[no_mangle]
    pub extern "C" fn rust_eh_personality() {}

    #[no_mangle]
    pub extern "C" fn _Unwind_Resume() -> ! {
        unsafe { abort() }
    }
}

#[inline]
unsafe fn slice_from_raw<'a, T>(ptr: *const T, len: usize) -> &'a [T] {
    if len == 0 || ptr.is_null() {
        &[]
    } else {
        slice::from_raw_parts(ptr, len)
    }
}

#[inline]
unsafe fn slice_from_raw_mut<'a, T>(ptr: *mut T, len: usize) -> &'a mut [T] {
    if len == 0 || ptr.is_null() {
        &mut []
    } else {
        slice::from_raw_parts_mut(ptr, len)
    }
}

/// ABI version probe (`1`).
#[no_mangle]
pub extern "C" fn k2prtouch_abi_version() -> u32 {
    1
}

/// Decode a PRTouch `ticks=` or `datas=` delta-zipped payload.
///
/// Returns:
/// - `>= 0`: sample count written into `out_i64_ptr`
/// - `-1`: truncated header
/// - `-2`: truncated payload
/// - `-3`: `out_i64_ptr` null or `out_cap < count`
#[no_mangle]
pub unsafe extern "C" fn k2prtouch_unzip_data(
    blob_ptr: *const u8,
    blob_len: usize,
    signed_flag: i32,
    out_i64_ptr: *mut i64,
    out_cap: usize,
) -> i32 {
    if blob_len == 0 || blob_ptr.is_null() {
        return 0;
    }
    let blob = slice_from_raw(blob_ptr, blob_len);
    let out = slice_from_raw_mut(out_i64_ptr, out_cap);
    zip::unzip_data_slice(blob, signed_flag != 0, out)
}

/// Exact C-ABI port of `Filter.cal_offset_by_vals(s_count, valss, lft_k1, cut_len)`.
///
/// Channels `0..s_count` are passed packed back-to-back in `flat_in` with lengths
/// `ch_lens[0..s_count]`. Filtered abs-trimmed per-channel outputs are written
/// packed back-to-back into `flat_tmp_out` with output lengths in `tmp_out_lens[0..4]`.
#[no_mangle]
pub unsafe extern "C" fn k2prtouch_cal_offset(
    s_count: usize,
    flat_in: *const f64,
    flat_in_len: usize,
    ch_lens: *const usize,
    lft_k1: f64,
    cut_len: usize,
    out_vals: *mut f64,
    out_vals_cap: usize,
    out_vals_len: *mut usize,
    flat_tmp_out: *mut f64,
    flat_tmp_cap: usize,
    tmp_out_lens: *mut usize,
) -> i32 {
    if out_vals_len.is_null() || tmp_out_lens.is_null() || (s_count > 0 && ch_lens.is_null()) {
        return -1;
    }
    if s_count > 4 {
        return -1;
    }
    let lens = slice_from_raw(ch_lens, s_count);
    let src = slice_from_raw(flat_in, flat_in_len);
    let dst_out = slice_from_raw_mut(out_vals, out_vals_cap);
    let dst_tmp = slice_from_raw_mut(flat_tmp_out, flat_tmp_cap);
    let mut out_len_local = 0usize;
    let mut tmp_lens_local = [0usize; 4];

    let rc = filter::apply_filter_chain(
        s_count,
        src,
        lens,
        None,
        lft_k1,
        cut_len,
        dst_out,
        &mut out_len_local,
        dst_tmp,
        &mut tmp_lens_local,
    );
    if rc == 0 {
        *out_vals_len = out_len_local;
        let out_tmp_lens = slice::from_raw_parts_mut(tmp_out_lens, 4);
        out_tmp_lens.copy_from_slice(&tmp_lens_local);
    }
    rc
}

/// Exact C-ABI port of `Filter.cal_filter_by_vals(s_count, valss, hft_hz, lft_k1, cut_len)`.
#[no_mangle]
pub unsafe extern "C" fn k2prtouch_cal_filter(
    s_count: usize,
    flat_in: *const f64,
    flat_in_len: usize,
    ch_lens: *const usize,
    hft_hz: f64,
    lft_k1: f64,
    cut_len: usize,
    out_vals: *mut f64,
    out_vals_cap: usize,
    out_vals_len: *mut usize,
    flat_tmp_out: *mut f64,
    flat_tmp_cap: usize,
    tmp_out_lens: *mut usize,
) -> i32 {
    if out_vals_len.is_null() || tmp_out_lens.is_null() || (s_count > 0 && ch_lens.is_null()) {
        return -1;
    }
    if s_count > 4 {
        return -1;
    }
    let lens = slice_from_raw(ch_lens, s_count);
    let src = slice_from_raw(flat_in, flat_in_len);
    let dst_out = slice_from_raw_mut(out_vals, out_vals_cap);
    let dst_tmp = slice_from_raw_mut(flat_tmp_out, flat_tmp_cap);
    let mut out_len_local = 0usize;
    let mut tmp_lens_local = [0usize; 4];

    let rc = filter::apply_filter_chain(
        s_count,
        src,
        lens,
        Some(hft_hz),
        lft_k1,
        cut_len,
        dst_out,
        &mut out_len_local,
        dst_tmp,
        &mut tmp_lens_local,
    );
    if rc == 0 {
        *out_vals_len = out_len_local;
        let out_tmp_lens = slice::from_raw_parts_mut(tmp_out_lens, 4);
        out_tmp_lens.copy_from_slice(&tmp_lens_local);
    }
    rc
}

/// Exact C-ABI port of `PressureSampler.check_trigger(arg_index, fit_vals, unfit_vals, min_hold, max_hold)`.
///
/// Returns:
/// - `0`: `(False, None)`
/// - `1`: `(True, 'out_max_hold')`
/// - `2`: `(True, 'fit_all_rules')`
/// - `-1`: degenerate parameters (`pi_count < 4` or null buffer), fall back to Python
#[no_mangle]
pub unsafe extern "C" fn k2prtouch_check_trigger(
    _arg_index: i32,
    fit_ptr: *const f64,
    fit_len: usize,
    _unfit_ptr: *const f64,
    _unfit_len: usize,
    pi_count: usize,
    lft_k1_oft: f64,
    min_hold: f64,
    max_hold: f64,
) -> i32 {
    if fit_len > 0 && fit_ptr.is_null() {
        return -1;
    }
    let fit_vals = slice_from_raw(fit_ptr, fit_len);
    pres::check_trigger_slice(fit_vals, pi_count, lft_k1_oft, min_hold, max_hold)
}

/// Exact C-ABI port of `LIS2DW_K2._extract_samples`.
///
/// Returns:
/// - `>= 0`: sample count written into `out_samples_f64` (`count * 4` `f64`s)
/// - `< 0`: error / insufficient capacity
#[no_mangle]
pub unsafe extern "C" fn k2prtouch_extract_lis2dw(
    concat_data: *const u8,
    concat_len: usize,
    block_lens: *const usize,
    sequences: *const u16,
    num_blocks: usize,
    last_sequence: i64,
    axes_pos: *const i32,
    axes_scale: *const f64,
    time_base: f64,
    chip_base: f64,
    inv_freq: f64,
    out_samples_f64: *mut f64,
    out_max_samples: usize,
    out_last_chip_clock: *mut i64,
) -> i32 {
    if axes_pos.is_null() || axes_scale.is_null() || out_last_chip_clock.is_null() {
        return -1;
    }
    if num_blocks > 0 && (block_lens.is_null() || sequences.is_null()) {
        return -1;
    }
    if concat_len > 0 && concat_data.is_null() {
        return -1;
    }
    if out_max_samples > 0 && out_samples_f64.is_null() {
        return -1;
    }

    let data = slice_from_raw(concat_data, concat_len);
    let lens = slice_from_raw(block_lens, num_blocks);
    let seqs = slice_from_raw(sequences, num_blocks);
    let pos_arr = [
        *axes_pos,
        *axes_pos.add(1),
        *axes_pos.add(2),
    ];
    let scale_arr = [
        *axes_scale,
        *axes_scale.add(1),
        *axes_scale.add(2),
    ];
    let out = slice_from_raw_mut(out_samples_f64, out_max_samples.saturating_mul(4));
    let mut chip_clk: i64 = 0;

    let rc = lis2dw::extract_lis2dw_slices(
        data,
        lens,
        seqs,
        last_sequence,
        &pos_arr,
        &scale_arr,
        time_base,
        chip_base,
        inv_freq,
        out,
        &mut chip_clk,
    );
    if rc >= 0 {
        *out_last_chip_clock = chip_clk;
    }
    rc
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_unzip_empty_and_zero() {
        let mut out = [0i64; 8];
        assert_eq!(zip::unzip_data_slice(&[], true, &mut out), 0);
        assert_eq!(zip::unzip_data_slice(&[0], true, &mut out), 0);
        assert_eq!(zip::unzip_data_slice(&[0, 0xff, 0xff], false, &mut out), 0);
    }

    #[test]
    fn test_unzip_widths_and_reversed_selectors() {
        // 5 samples -> selector_count = 2.
        // Group 0 (samples 0..3) is at blob[2]: widths 1, 2, 3, 4 -> codes 0, 1, 2, 3 -> 0b11_10_01_00 = 0xe4
        // Group 1 (sample 4) is at blob[1]: width 1 -> code 0 -> 0x00
        let blob: [u8; 14] = [
            5,    // count
            0x00, // selector group 1 (newest)
            0xe4, // selector group 0 (oldest)
            0xfe, // s0: -2 (1B) -> acc = -2
            0x00, 0x80, // s1: -32768 (2B) -> acc = -32770
            0x00, 0x00, 0x80, // s2: -8388608 (3B) -> acc = -8421378
            0xff, 0xff, 0xff, 0x7f, // s3: +2147483647 (4B) -> acc = 2139062269
            0x05, // s4: +5 (1B) -> acc = 2139062274
        ];
        let mut out = [0i64; 8];
        let n = zip::unzip_data_slice(&blob, true, &mut out);
        assert_eq!(n, 5);
        assert_eq!(
            &out[..5],
            &[-2, -32770, -8421378, 2139062269, 2139062274]
        );

        // Unsigned masking (& 0xffffffff)
        let mut uout = [0i64; 8];
        let nu = zip::unzip_data_slice(&blob, false, &mut uout);
        assert_eq!(nu, 5);
        assert_eq!(
            &uout[..5],
            &[
                0xffff_fffe,
                0xffff_7ffe,
                0xff7f_7ffe,
                0x7f7f_7ffd,
                0x7f7f_8002,
            ]
        );
    }

    #[test]
    fn test_unzip_truncation_errors() {
        let mut out = [0i64; 16];
        // count=5 requires 1 + 2 = 3 header bytes
        assert_eq!(zip::unzip_data_slice(&[5, 0x00], true, &mut out), -1);
        // count=1, selector=0x03 (4 bytes needed), only 2 payload bytes present
        assert_eq!(zip::unzip_data_slice(&[1, 0x03, 0x11, 0x22], true, &mut out), -2);
    }

    #[test]
    fn test_triplet_min_tie_breaking() {
        // i=0: (-5, 6, 5) -> tie 0 & 2 -> picks index 0 (-5.0)
        // i=1: (6, 5, -5) -> tie 1 & 2 -> picks index 1 (5.0)
        // i=2: (5, -5, 3) -> min is 3.0
        // i=3: (-5, 3, -3) -> tie 1 & 2 -> picks index 1 (3.0)
        let src = [-5.0, 6.0, 5.0, -5.0, 3.0, -3.0];
        let mut dst = [0.0; 6];
        filter::apply_triplet_min(&src, &mut dst);
        assert_eq!(dst, [-5.0, 5.0, 3.0, 3.0, 3.0, -3.0]);
    }

    #[test]
    fn test_check_trigger_rules() {
        // Rule 2: out_max_hold (3 consecutive >= max_hold at end, len >= pi_count/2)
        let mut r2 = [0.0f64; 16];
        r2[13] = 50000.0;
        r2[14] = -55000.0;
        r2[15] = 60000.0;
        assert_eq!(pres::check_trigger_slice(&r2, 32, 0.8, 4000.0, 50000.0), 1);

        // Rule 3: short window without out_max_hold -> 0
        let short = [100.0f64; 20];
        assert_eq!(pres::check_trigger_slice(&short, 32, 0.8, 4000.0, 50000.0), 0);

        // Full 32-sample clean contact ramp -> Rule 9 + all rules pass -> 2 ('fit_all_rules')
        let mut ramp = [100.0f64; 32];
        // Add lone spike at index 10 (> max_hold, neighbours < max_hold/2) to exercise Rule 4!
        ramp[10] = 75000.0;
        ramp[29] = 2000.0;
        ramp[30] = 3500.0;
        ramp[31] = 6000.0;
        assert_eq!(pres::check_trigger_slice(&ramp, 32, 0.8, 4000.0, 50000.0), 2);

        // Near-miss Rule 9: ramp[31] < min_hold
        ramp[29] = 1200.0;
        ramp[30] = 2100.0;
        ramp[31] = 3999.0;
        assert_eq!(pres::check_trigger_slice(&ramp, 32, 0.8, 4000.0, 50000.0), 0);
    }

    #[test]
    fn test_lis2dw_unpack_and_wraparound() {
        // 1 block of 2 samples (12 bytes), sequence 0x0001 with last_sequence 0x0ffff -> wraps to 0x10001
        let data: [u8; 12] = [
            0x00, 0x01, // rx = 256
            0x00, 0xff, // ry = -256
            0x10, 0x00, // rz = 16
            0x04, 0x00, // rx = 4
            0xfc, 0xff, // ry = -4
            0x00, 0x80, // rz = -32768
        ];
        let lens = [12usize];
        let seqs = [0x0001u16];
        let axes_pos = [1, 0, 2]; // swap x/y
        let scale = 9.80665 * 1.952 / 4.0;
        let axes_scale = [-scale, scale, scale];
        let mut out = [0.0f64; 8];
        let mut last_clk = 0i64;

        let n = lis2dw::extract_lis2dw_slices(
            &data,
            &lens,
            &seqs,
            0x0ffff,
            &axes_pos,
            &axes_scale,
            10.0,
            524280.5,
            1.0 / 1600.0,
            &mut out,
            &mut last_clk,
        );
        assert_eq!(n, 2);
        // seq = 0x10001 = 65537 -> 65537 * 8 + 1 = 524297
        assert_eq!(last_clk, 65537 * 8 + 1);
        assert!(out[1] > 0.0); // ry=-256 * (-scale) > 0
        assert!(out[2] > 0.0); // rx=256 * scale > 0
    }
}
