//! Exact `f64` port of Klipper `extras/gcode_arcs.py` + `0003-gcode-arcs-max-deviation.patch`.

use core::f64::consts::PI;
use core::slice;

use crate::math::{m_atan2, m_ceil, m_cos, m_fabs, m_hypot, m_max, m_min, m_sin, m_sqrt};

pub const K2FAST_ARC_PLANE_XY: i32 = 0;
pub const K2FAST_ARC_PLANE_XZ: i32 = 1;
pub const K2FAST_ARC_PLANE_YZ: i32 = 2;

/// Plan a G2/G3 arc into chord segments matching `ArcSupport.planArc` with
/// `0003-gcode-arcs-max-deviation.patch`.
///
/// - `current_pos`: 4 doubles `[x, y, z, e]` in G-code coordinates
/// - `target_pos`:  3 doubles `[x, y, z]` in G-code coordinates
/// - `offset`:      2 doubles `[offset_alpha, offset_beta]` (IJ, IK, or JK)
/// - `plane`:       `0` = XY, `1` = XZ, `2` = YZ
/// - `clockwise`:   non-zero for G2 (CW), `0` for G3 (CCW)
/// - `p_turns`:     `<= 1` for standard Klipper arc / single full circle when start==end;
///                  `> 1` adds `(p_turns - 1)` extra full revolutions
/// - `has_e`:       non-zero when `E` was specified on the G2/G3 command
/// - `as_e`:        `E` parameter value
/// - `absolute_extrude`: non-zero for `M82` absolute E, `0` for `M83` relative E
/// - `resolution`:  `mm_per_arc_segment` (`> 0`)
/// - `max_deviation`: maximum chord midpoint error in mm (`0` = disabled)
/// - `out_xyze`:    output buffer of `out_max_segs * 4` doubles (`[x, y, z, e_param]`)
/// - `out_has_e_move`: optional output pointer set to `1` if `e_per_move != 0`, else `0`
///
/// Returns segment count (`>= 1`). If `segment_count > out_max_segs`, writes up to
/// `out_max_segs` segments without overflowing and returns the full required count.
/// Returns `< 0` on invalid arguments.
#[no_mangle]
pub extern "C" fn k2fast_plan_arc(
    current_pos: *const f64,
    target_pos: *const f64,
    offset: *const f64,
    plane: i32,
    clockwise: i32,
    p_turns: i32,
    has_e: i32,
    as_e: f64,
    absolute_extrude: i32,
    resolution: f64,
    max_deviation: f64,
    out_xyze: *mut f64,
    out_max_segs: usize,
    out_has_e_move: *mut i32,
) -> i32 {
    if current_pos.is_null()
        || target_pos.is_null()
        || offset.is_null()
        || (out_max_segs > 0 && out_xyze.is_null())
        || !(resolution > 0.0)
        || max_deviation < 0.0
    {
        return -1;
    }

    let (alpha_axis, beta_axis, helical_axis) = match plane {
        K2FAST_ARC_PLANE_XY => (0usize, 1usize, 2usize),
        K2FAST_ARC_PLANE_XZ => (0usize, 2usize, 1usize),
        K2FAST_ARC_PLANE_YZ => (1usize, 2usize, 0usize),
        _ => return -1,
    };

    let cur = unsafe { slice::from_raw_parts(current_pos, 4) };
    let tgt = unsafe { slice::from_raw_parts(target_pos, 3) };
    let ofs = unsafe { slice::from_raw_parts(offset, 2) };

    if ofs[0] == 0.0 && ofs[1] == 0.0 {
        return -1;
    }

    let Some(out_floats) = out_max_segs.checked_mul(4) else {
        return -1;
    };
    let out = if out_max_segs > 0 {
        unsafe { slice::from_raw_parts_mut(out_xyze, out_floats) }
    } else {
        &mut [][..]
    };

    let r_p = -ofs[0];
    let r_q = -ofs[1];

    let center_p = cur[alpha_axis] - r_p;
    let center_q = cur[beta_axis] - r_q;
    let rt_alpha = tgt[alpha_axis] - center_p;
    let rt_beta = tgt[beta_axis] - center_q;
    let mut angular_travel = m_atan2(
        r_p * rt_beta - r_q * rt_alpha,
        r_p * rt_alpha + r_q * rt_beta,
    );
    if angular_travel < 0.0 {
        angular_travel += 2.0 * PI;
    }
    if clockwise != 0 {
        angular_travel -= 2.0 * PI;
    }
    if angular_travel == 0.0
        && cur[alpha_axis] == tgt[alpha_axis]
        && cur[beta_axis] == tgt[beta_axis]
    {
        angular_travel = 2.0 * PI;
    }
    if p_turns > 1 {
        let extra = 2.0 * PI * ((p_turns - 1) as f64);
        if clockwise != 0 {
            angular_travel -= extra;
        } else {
            angular_travel += extra;
        }
    }

    let linear_travel = tgt[helical_axis] - cur[helical_axis];
    let radius = m_hypot(r_p, r_q);
    let flat_mm = radius * angular_travel;
    let mm_of_travel = if linear_travel != 0.0 {
        m_hypot(flat_mm, linear_travel)
    } else {
        m_fabs(flat_mm)
    };

    let mut seg_mm = resolution;
    let dev = max_deviation;
    if dev != 0.0 && radius > dev {
        seg_mm = m_min(seg_mm, 2.0 * m_sqrt(2.0 * radius * dev - dev * dev));
    }
    let segments = m_max(1.0, m_ceil(mm_of_travel / seg_mm - 1e-9));
    if !(segments >= 1.0) || segments > (i32::MAX as f64) {
        return -2;
    }
    let seg_cnt = segments as usize;

    let theta_per_segment = angular_travel / segments;
    let linear_per_segment = linear_travel / segments;

    let mut e_base = 0.0f64;
    let mut e_per_move = 0.0f64;
    if has_e != 0 {
        if absolute_extrude != 0 {
            e_base = cur[3];
        }
        e_per_move = (as_e - e_base) / segments;
    }

    if !out_has_e_move.is_null() {
        unsafe {
            *out_has_e_move = if e_per_move != 0.0 { 1 } else { 0 };
        }
    }

    let write_cnt = if seg_cnt < out_max_segs {
        seg_cnt
    } else {
        out_max_segs
    };

    for idx in 0..write_cnt {
        let i = idx + 1;
        let mut c = [0.0f64; 3];
        if i == seg_cnt {
            c[0] = tgt[0];
            c[1] = tgt[1];
            c[2] = tgt[2];
        } else {
            let i_f = i as f64;
            let dist_helical = i_f * linear_per_segment;
            let c_theta = i_f * theta_per_segment;
            let cos_ti = m_cos(c_theta);
            let sin_ti = m_sin(c_theta);
            let rp = -ofs[0] * cos_ti + ofs[1] * sin_ti;
            let rq = -ofs[0] * sin_ti - ofs[1] * cos_ti;
            c[alpha_axis] = center_p + rp;
            c[beta_axis] = center_q + rq;
            c[helical_axis] = cur[helical_axis] + dist_helical;
        }

        let mut e_out = 0.0f64;
        if e_per_move != 0.0 {
            e_out = e_base + e_per_move;
            if absolute_extrude != 0 {
                e_base += e_per_move;
            }
        }

        let base = idx * 4;
        out[base] = c[0];
        out[base + 1] = c[1];
        out[base + 2] = c[2];
        out[base + 3] = e_out;
    }

    seg_cnt as i32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_small_half_circle_and_max_deviation() {
        let cur = [0.3, 0.0, 0.0, 0.0];
        let tgt = [-0.3, 0.0, 0.0];
        let ofs = [-0.3, 0.0];
        let mut out = vec![0.0f64; 128 * 4];
        let mut has_e = 0i32;
        let n = k2fast_plan_arc(
            cur.as_ptr(),
            tgt.as_ptr(),
            ofs.as_ptr(),
            K2FAST_ARC_PLANE_XY,
            0,
            1,
            1,
            1.5,
            0,
            2.0,
            0.01,
            out.as_mut_ptr(),
            128,
            &mut has_e,
        );
        assert!(n >= 2);
        assert_eq!(has_e, 1);

        let mut worst = 0.0f64;
        let mut prev = (0.3f64, 0.0f64);
        let mut e_sum = 0.0f64;
        for k in 0..(n as usize) {
            let x = out[k * 4];
            let y = out[k * 4 + 1];
            e_sum += out[k * 4 + 3];
            let mx = 0.5 * (prev.0 + x);
            let my = 0.5 * (prev.1 + y);
            let miss = (0.3 - m_hypot(mx, my)).abs();
            if miss > worst {
                worst = miss;
            }
            prev = (x, y);
        }
        assert!(worst <= 0.01 + 1e-9);
        assert!((e_sum - 1.5).abs() < 1e-12);
        assert_eq!(out[((n as usize) - 1) * 4], -0.3);
        assert_eq!(out[((n as usize) - 1) * 4 + 1], 0.0);
    }

    #[test]
    fn test_full_circle_and_p_turns() {
        let cur = [2.0, 0.0, 0.0, 0.0];
        let tgt = [2.0, 0.0, 1.0];
        let ofs = [-2.0, 0.0];
        let mut out1 = vec![0.0f64; 256 * 4];
        let mut out2 = vec![0.0f64; 512 * 4];
        let n1 = k2fast_plan_arc(
            cur.as_ptr(),
            tgt.as_ptr(),
            ofs.as_ptr(),
            K2FAST_ARC_PLANE_XY,
            1,
            1,
            0,
            0.0,
            0,
            1.0,
            0.01,
            out1.as_mut_ptr(),
            256,
            core::ptr::null_mut(),
        );
        let n2 = k2fast_plan_arc(
            cur.as_ptr(),
            tgt.as_ptr(),
            ofs.as_ptr(),
            K2FAST_ARC_PLANE_XY,
            1,
            2,
            0,
            0.0,
            0,
            1.0,
            0.01,
            out2.as_mut_ptr(),
            512,
            core::ptr::null_mut(),
        );
        assert!(n1 > 10);
        assert!(n2 > n1);
        assert_eq!(out2[((n2 as usize) - 1) * 4 + 2], 1.0);
    }

    #[test]
    fn test_xz_yz_planes_absolute_e_undersized_buf_and_error_guards() {
        let cur = [10.0, 20.0, 5.0, 100.0];
        let tgt_xz = [20.0, 22.0, 5.0]; // semicircle in XZ, center at (15, 5), helical Y: 20 -> 22
        let ofs_xz = [5.0, 0.0];
        let mut out = vec![0.0f64; 256 * 4];
        let mut has_e = 0i32;

        // Error guards
        assert_eq!(k2fast_plan_arc(core::ptr::null(), tgt_xz.as_ptr(), ofs_xz.as_ptr(), 0, 0, 1, 0, 0.0, 0, 0.5, 0.0, out.as_mut_ptr(), 256, core::ptr::null_mut()), -1);
        assert_eq!(k2fast_plan_arc(cur.as_ptr(), tgt_xz.as_ptr(), ofs_xz.as_ptr(), 9, 0, 1, 0, 0.0, 0, 0.5, 0.0, out.as_mut_ptr(), 256, core::ptr::null_mut()), -1);
        assert_eq!(k2fast_plan_arc(cur.as_ptr(), tgt_xz.as_ptr(), [0.0, 0.0].as_ptr(), 0, 0, 1, 0, 0.0, 0, 0.5, 0.0, out.as_mut_ptr(), 256, core::ptr::null_mut()), -1);
        assert_eq!(k2fast_plan_arc(cur.as_ptr(), tgt_xz.as_ptr(), ofs_xz.as_ptr(), 0, 0, 1, 0, 0.0, 0, 0.0, 0.0, out.as_mut_ptr(), 256, core::ptr::null_mut()), -1);
        assert_eq!(k2fast_plan_arc(cur.as_ptr(), tgt_xz.as_ptr(), ofs_xz.as_ptr(), 0, 0, 1, 0, 0.0, 0, 0.5, -0.1, out.as_mut_ptr(), 256, core::ptr::null_mut()), -1);

        // XZ plane with M82 absolute E (100.0 -> 104.0)
        let n_xz = k2fast_plan_arc(
            cur.as_ptr(),
            tgt_xz.as_ptr(),
            ofs_xz.as_ptr(),
            K2FAST_ARC_PLANE_XZ,
            1,
            1,
            1,
            104.0,
            1,
            0.5,
            0.0,
            out.as_mut_ptr(),
            256,
            &mut has_e,
        );
        assert!(n_xz > 10);
        assert_eq!(has_e, 1);
        let last_xz = &out[((n_xz as usize) - 1) * 4..];
        assert_eq!(last_xz[0], 20.0);
        assert_eq!(last_xz[1], 22.0);
        assert_eq!(last_xz[2], 5.0);
        assert!((last_xz[3] - 104.0).abs() < 1e-12);
        // Verify radius = 5.0 on every XZ point
        for k in 0..(n_xz as usize) {
            let r = m_hypot(out[k * 4] - 15.0, out[k * 4 + 2] - 5.0);
            assert!((r - 5.0).abs() < 1e-9, "XZ radius drift at {k}: {r}");
        }

        // YZ plane CCW with p_turns = 2 and undersized buffer (returns required count without overflow)
        let tgt_yz = [12.0, 20.0, 15.0]; // semicircle in YZ, center at (Y=20, Z=10), helical X: 10 -> 12
        let ofs_yz = [0.0, 5.0];
        let mut tiny = [0.0f64; 2 * 4];
        let req = k2fast_plan_arc(
            cur.as_ptr(),
            tgt_yz.as_ptr(),
            ofs_yz.as_ptr(),
            K2FAST_ARC_PLANE_YZ,
            0,
            2,
            0,
            0.0,
            0,
            1.0,
            0.0,
            tiny.as_mut_ptr(),
            2,
            &mut has_e,
        );
        assert!(req > 20);
        assert_eq!(has_e, 0);
    }
}
