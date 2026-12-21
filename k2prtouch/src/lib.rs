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

    #[test]
    fn test_ffi_abi_and_unzip_wrappers() {
        assert_eq!(k2prtouch_abi_version(), 1);
        let mut out = [0i64; 4];
        unsafe {
            assert_eq!(k2prtouch_unzip_data(core::ptr::null(), 0, 1, out.as_mut_ptr(), out.len()), 0);
            assert_eq!(k2prtouch_unzip_data(core::ptr::null(), 4, 1, out.as_mut_ptr(), out.len()), 0);
            let blob: [u8; 4] = [2, 0x00, 0x03, 0x04];
            assert_eq!(k2prtouch_unzip_data(blob.as_ptr(), blob.len(), 1, out.as_mut_ptr(), 4), 2);
            assert_eq!(&out[..2], &[3, 7]);
            assert_eq!(k2prtouch_unzip_data(blob.as_ptr(), blob.len(), 1, core::ptr::null_mut(), 0), -3);
            assert_eq!(k2prtouch_unzip_data(blob.as_ptr(), 1, 1, out.as_mut_ptr(), 4), -1);
            let trunc: [u8; 3] = [1, 0x03, 0x01];
            assert_eq!(k2prtouch_unzip_data(trunc.as_ptr(), trunc.len(), 1, out.as_mut_ptr(), 4), -2);
        }
        // Direct zip capacity error (-3)
        let mut small = [0i64; 1];
        assert_eq!(zip::unzip_data_slice(&[2, 0x00, 0x01, 0x02], true, &mut small), -3);
    }

    #[test]
    fn test_filter_edge_cases_and_ffi() {
        // Triplet min with n < 3 and all tie/min branches (s0, s1, s2)
        let mut d0 = [];
        filter::apply_triplet_min(&[], &mut d0);
        let mut d1 = [0.0; 1];
        filter::apply_triplet_min(&[-3.0], &mut d1);
        assert_eq!(d1, [-3.0]);
        let mut d2 = [0.0; 2];
        filter::apply_triplet_min(&[2.0, -4.0], &mut d2);
        assert_eq!(d2, [2.0, -4.0]);

        let mut d5 = [0.0; 5];
        filter::apply_triplet_min(&[10.0, 5.0, 1.0, 2.0, 3.0], &mut d5);
        assert_eq!(d5, [1.0, 1.0, 1.0, 2.0, 3.0]);

        // Empty high-pass and low-pass
        filter::apply_high_pass_in_place(&mut [], 2.0, 80.0);
        filter::apply_low_pass_in_place(&mut [], 0.5);

        let mut out_vals = [0.0f64; 400];
        let mut out_len = 99usize;
        let mut flat_tmp = [0.0f64; 1200];
        let mut tmp_lens = [99usize; 4];

        unsafe {
            // Null / range guards for cal_offset and cal_filter
            assert_eq!(
                k2prtouch_cal_offset(
                    1, core::ptr::null(), 0, core::ptr::null(), 0.5, 10,
                    out_vals.as_mut_ptr(), out_vals.len(), &mut out_len,
                    flat_tmp.as_mut_ptr(), flat_tmp.len(), tmp_lens.as_mut_ptr(),
                ),
                -1
            );
            let lens5 = [1usize; 5];
            assert_eq!(
                k2prtouch_cal_offset(
                    5, core::ptr::null(), 0, lens5.as_ptr(), 0.5, 10,
                    out_vals.as_mut_ptr(), out_vals.len(), &mut out_len,
                    flat_tmp.as_mut_ptr(), flat_tmp.len(), tmp_lens.as_mut_ptr(),
                ),
                -1
            );
            assert_eq!(
                k2prtouch_cal_offset(
                    0, core::ptr::null(), 0, core::ptr::null(), 0.5, 10,
                    out_vals.as_mut_ptr(), out_vals.len(), core::ptr::null_mut(),
                    flat_tmp.as_mut_ptr(), flat_tmp.len(), tmp_lens.as_mut_ptr(),
                ),
                -1
            );
            assert_eq!(
                k2prtouch_cal_filter(
                    1, core::ptr::null(), 0, core::ptr::null(), 2.0, 0.5, 10,
                    out_vals.as_mut_ptr(), out_vals.len(), &mut out_len,
                    flat_tmp.as_mut_ptr(), flat_tmp.len(), tmp_lens.as_mut_ptr(),
                ),
                -1
            );
            assert_eq!(
                k2prtouch_cal_filter(
                    5, core::ptr::null(), 0, lens5.as_ptr(), 2.0, 0.5, 10,
                    out_vals.as_mut_ptr(), out_vals.len(), &mut out_len,
                    flat_tmp.as_mut_ptr(), flat_tmp.len(), tmp_lens.as_mut_ptr(),
                ),
                -1
            );

            // s_count == 0 succeeds with zero lengths
            assert_eq!(
                k2prtouch_cal_offset(
                    0, core::ptr::null(), 0, core::ptr::null(), 0.5, 10,
                    out_vals.as_mut_ptr(), out_vals.len(), &mut out_len,
                    flat_tmp.as_mut_ptr(), flat_tmp.len(), tmp_lens.as_mut_ptr(),
                ),
                0
            );
            assert_eq!(out_len, 0);
            assert_eq!(tmp_lens, [0, 0, 0, 0]);

            // hft_hz == 0.0 -> -2
            let one_in = [1.0, 2.0, 3.0, 4.0];
            let one_len = [4usize];
            assert_eq!(
                k2prtouch_cal_filter(
                    1, one_in.as_ptr(), one_in.len(), one_len.as_ptr(), 0.0, 0.5, 4,
                    out_vals.as_mut_ptr(), out_vals.len(), &mut out_len,
                    flat_tmp.as_mut_ptr(), flat_tmp.len(), tmp_lens.as_mut_ptr(),
                ),
                -2
            );

            // s_count == 1 with cal_filter (exercises 1-channel fast path + HP + LP)
            assert_eq!(
                k2prtouch_cal_filter(
                    1, one_in.as_ptr(), one_in.len(), one_len.as_ptr(), 2.0, 0.5, 3,
                    out_vals.as_mut_ptr(), out_vals.len(), &mut out_len,
                    flat_tmp.as_mut_ptr(), flat_tmp.len(), tmp_lens.as_mut_ptr(),
                ),
                0
            );
            assert_eq!(out_len, 3);
            assert_eq!(tmp_lens, [3, 0, 0, 0]);

            // s_count == 2 with cal_offset (exercises generic `_ =>` path)
            let two_in = [-1.0, 2.0, -3.0, 4.0, -2.0, 5.0, -1.0, 3.0];
            let two_lens = [4usize, 4usize];
            assert_eq!(
                k2prtouch_cal_offset(
                    2, two_in.as_ptr(), two_in.len(), two_lens.as_ptr(), 0.5, 2,
                    out_vals.as_mut_ptr(), out_vals.len(), &mut out_len,
                    flat_tmp.as_mut_ptr(), flat_tmp.len(), tmp_lens.as_mut_ptr(),
                ),
                0
            );
            assert_eq!(out_len, 2);
            assert_eq!(tmp_lens, [2, 2, 0, 0]);

            // s_count == 4 with equal lengths (4-channel fast path)
            let four_in = [1.0f64; 16];
            let four_lens = [4usize; 4];
            assert_eq!(
                k2prtouch_cal_offset(
                    4, four_in.as_ptr(), four_in.len(), four_lens.as_ptr(), 0.5, 3,
                    out_vals.as_mut_ptr(), out_vals.len(), &mut out_len,
                    flat_tmp.as_mut_ptr(), flat_tmp.len(), tmp_lens.as_mut_ptr(),
                ),
                0
            );
            assert_eq!(out_len, 3);
            assert_eq!(tmp_lens, [3, 3, 3, 3]);
            assert!((out_vals[0] - 4.0).abs() < 1e-9);

            // ch_slices[0] empty with non-empty ch_slices[1] (untrimmed/un-abs'd branch)
            let ch0_empty_in = [-10.0, -20.0, -30.0];
            let ch0_empty_lens = [0usize, 3usize];
            assert_eq!(
                k2prtouch_cal_offset(
                    2, ch0_empty_in.as_ptr(), ch0_empty_in.len(), ch0_empty_lens.as_ptr(), 1.0, 1,
                    out_vals.as_mut_ptr(), out_vals.len(), &mut out_len,
                    flat_tmp.as_mut_ptr(), flat_tmp.len(), tmp_lens.as_mut_ptr(),
                ),
                0
            );
            assert_eq!(out_len, 0);
            assert_eq!(tmp_lens, [0, 3, 0, 0]);
            assert_eq!(&flat_tmp[..3], &[-10.0, -20.0, -30.0]);

            // Heap path (max_len > 256) + uneven lengths (!all_cover branch)
            let big_in = alloc::vec![2.0f64; 450];
            let big_lens = [270usize, 180usize];
            assert_eq!(
                k2prtouch_cal_filter(
                    2, big_in.as_ptr(), big_in.len(), big_lens.as_ptr(), 1.0, 0.25, 270,
                    out_vals.as_mut_ptr(), out_vals.len(), &mut out_len,
                    flat_tmp.as_mut_ptr(), flat_tmp.len(), tmp_lens.as_mut_ptr(),
                ),
                0
            );
            assert_eq!(out_len, 270);
            assert_eq!(tmp_lens, [270, 180, 0, 0]);
        }

        // Direct validation errors in apply_filter_chain
        assert_eq!(
            filter::apply_filter_chain(
                5, &[], &[0; 5], None, 0.5, 1, &mut out_vals, &mut out_len, &mut flat_tmp, &mut tmp_lens,
            ),
            -1
        );
        assert_eq!(
            filter::apply_filter_chain(
                2, &[], &[usize::MAX, 1], None, 0.5, 1, &mut out_vals, &mut out_len, &mut flat_tmp, &mut tmp_lens,
            ),
            -1
        );
        assert_eq!(
            filter::apply_filter_chain(
                2, &[1.0, 2.0], &[2, 2], None, 0.5, 1, &mut out_vals, &mut out_len, &mut flat_tmp, &mut tmp_lens,
            ),
            -1
        );
    }

    #[test]
    fn test_check_trigger_all_branches_and_ffi() {
        unsafe {
            assert_eq!(k2prtouch_check_trigger(0, core::ptr::null(), 5, core::ptr::null(), 0, 32, 0.8, 4000.0, 50000.0), -1);
            let dummy = [0.0f64; 4];
            assert_eq!(k2prtouch_check_trigger(0, dummy.as_ptr(), 2, core::ptr::null(), 0, 3, 0.8, 4000.0, 50000.0), -1);
            // pi_count = 4, n = 2 -> n >= pi_count / 2 && n < 3 -> -1
            assert_eq!(k2prtouch_check_trigger(0, dummy.as_ptr(), 2, core::ptr::null(), 0, 4, 0.8, 4000.0, 50000.0), -1);
        }

        // Flat signal (max_val - min_val == 0) fails Rule 6
        let flat = [42.0f64; 16];
        assert_eq!(pres::check_trigger_slice(&flat, 16, 0.8, 4000.0, 50000.0), 0);

        // Rule 7 failure: head element exceeds v_prev2
        let mut r7 = [100.0f64; 16];
        r7[5] = 3000.0;
        r7[13] = 2000.0;
        r7[14] = 3500.0;
        r7[15] = 6000.0;
        assert_eq!(pres::check_trigger_slice(&r7, 16, 0.8, 4000.0, 50000.0), 0);

        // Rule 8 failure: elevated early sample passes Rule 7 but fails normalized rise
        let mut r8 = [100.0f64; 32];
        r8[0] = 2000.0;
        r8[29] = 2500.0;
        r8[30] = 3500.0;
        r8[31] = 6000.0;
        assert_eq!(pres::check_trigger_slice(&r8, 32, 0.8, 4000.0, 50000.0), 0);

        // Heap path (pi_count > 256) clean contact ramp returns 2
        let mut big = alloc::vec![100.0f64; 260];
        big[257] = 2000.0;
        big[258] = 3500.0;
        big[259] = 6000.0;
        unsafe {
            assert_eq!(
                k2prtouch_check_trigger(
                    0, big.as_ptr(), big.len(), core::ptr::null(), 0, big.len(), 0.8, 4000.0, 50000.0,
                ),
                2
            );
        }

        // Rule 9 individual floor failures on n-2 and n-3
        let mut r9_prev1 = [100.0f64; 16];
        r9_prev1[13] = 1500.0;
        r9_prev1[14] = 1999.0;
        r9_prev1[15] = 5000.0;
        assert_eq!(pres::check_trigger_slice(&r9_prev1, 16, 0.8, 4000.0, 50000.0), 0);

        let mut r9_prev2 = [100.0f64; 16];
        r9_prev2[13] = 1000.0;
        r9_prev2[14] = 2500.0;
        r9_prev2[15] = 5000.0;
        assert_eq!(pres::check_trigger_slice(&r9_prev2, 16, 0.8, 4000.0, 50000.0), 0);
    }

    #[test]
    fn test_lis2dw_ffi_and_errors() {
        let pos = [0i32, 1, 2];
        let scale = [1.0f64, 1.0, 1.0];
        let mut out = [0.0f64; 8];
        let mut clk = 0i64;
        let data = [0u8; 6];
        let lens = [6usize];
        let seqs = [1u16];

        unsafe {
            // Null guards
            assert_eq!(
                k2prtouch_extract_lis2dw(
                    data.as_ptr(), 6, lens.as_ptr(), seqs.as_ptr(), 1, 1,
                    core::ptr::null(), scale.as_ptr(), 0.0, 0.0, 1.0,
                    out.as_mut_ptr(), 2, &mut clk,
                ),
                -1
            );
            assert_eq!(
                k2prtouch_extract_lis2dw(
                    data.as_ptr(), 6, lens.as_ptr(), seqs.as_ptr(), 1, 1,
                    pos.as_ptr(), core::ptr::null(), 0.0, 0.0, 1.0,
                    out.as_mut_ptr(), 2, &mut clk,
                ),
                -1
            );
            assert_eq!(
                k2prtouch_extract_lis2dw(
                    data.as_ptr(), 6, lens.as_ptr(), seqs.as_ptr(), 1, 1,
                    pos.as_ptr(), scale.as_ptr(), 0.0, 0.0, 1.0,
                    out.as_mut_ptr(), 2, core::ptr::null_mut(),
                ),
                -1
            );
            assert_eq!(
                k2prtouch_extract_lis2dw(
                    data.as_ptr(), 6, core::ptr::null(), seqs.as_ptr(), 1, 1,
                    pos.as_ptr(), scale.as_ptr(), 0.0, 0.0, 1.0,
                    out.as_mut_ptr(), 2, &mut clk,
                ),
                -1
            );
            assert_eq!(
                k2prtouch_extract_lis2dw(
                    core::ptr::null(), 6, lens.as_ptr(), seqs.as_ptr(), 1, 1,
                    pos.as_ptr(), scale.as_ptr(), 0.0, 0.0, 1.0,
                    out.as_mut_ptr(), 2, &mut clk,
                ),
                -1
            );
            assert_eq!(
                k2prtouch_extract_lis2dw(
                    data.as_ptr(), 6, lens.as_ptr(), seqs.as_ptr(), 1, 1,
                    pos.as_ptr(), scale.as_ptr(), 0.0, 0.0, 1.0,
                    core::ptr::null_mut(), 2, &mut clk,
                ),
                -1
            );
            // Valid FFI call
            assert_eq!(
                k2prtouch_extract_lis2dw(
                    data.as_ptr(), 6, lens.as_ptr(), seqs.as_ptr(), 1, 1,
                    pos.as_ptr(), scale.as_ptr(), 1.0, 8.0, 0.001,
                    out.as_mut_ptr(), 2, &mut clk,
                ),
                1
            );
            assert_eq!(clk, 8);
        }

        // Direct slice error paths
        assert_eq!(
            lis2dw::extract_lis2dw_slices(&data, &[6, 6], &[1], 1, &pos, &scale, 0.0, 0.0, 1.0, &mut out, &mut clk),
            -1
        );
        assert_eq!(
            lis2dw::extract_lis2dw_slices(&data, &[6], &[1], 1, &[0, 3, 2], &scale, 0.0, 0.0, 1.0, &mut out, &mut clk),
            -1
        );
        assert_eq!(
            lis2dw::extract_lis2dw_slices(&data, &[12], &[1], 1, &pos, &scale, 0.0, 0.0, 1.0, &mut out, &mut clk),
            -1
        );
        let mut tiny = [0.0f64; 0];
        assert_eq!(
            lis2dw::extract_lis2dw_slices(&data, &[6], &[1], 1, &pos, &scale, 0.0, 0.0, 1.0, &mut tiny, &mut clk),
            -2
        );

        // round6 non-finite, large magnitude, and normal half-to-even
        assert!(math::round6(f64::NAN).is_nan());
        assert_eq!(math::round6(5.0e9), 5.0e9);
        assert_eq!(math::round6(1.000_002_5), 1.000_002);
        assert_eq!(math::round6(1.000_003_5), 1.000_004);
    }
}
