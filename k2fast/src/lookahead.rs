//! Exact `f64` port of Klipper `toolhead.py` (`0007-toolhead-buffer-headroom.patch`):
//! - `Move.calc_junction` (including non-kinematic extra-axis / PA moves!)
//! - `LookAheadQueue.flush(lazy)` backward & forward passes
//! - `Move.set_junction` (`start_v`, `cruise_v`, `end_v`, `accel_t`, `cruise_t`, `decel_t`)

use core::slice;

use crate::math::{m_fabs, m_max, m_min, m_sqrt};

/// `#[repr(C)]` flat move descriptor (160 bytes on both 32-bit ARMv7 and 64-bit x86_64).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct K2FastMove {
    pub axes_r: [f64; 4],
    pub move_d: f64,
    pub accel: f64,
    pub junction_deviation: f64,
    pub max_start_v2: f64,
    pub max_cruise_v2: f64,
    pub delta_v2: f64,
    pub next_junction_v2: f64,
    pub max_mcr_start_v2: f64,
    pub mcr_delta_v2: f64,
    pub start_v: f64,
    pub cruise_v: f64,
    pub end_v: f64,
    pub accel_t: f64,
    pub cruise_t: f64,
    pub decel_t: f64,
    pub is_kinematic_move: u32,
    pub need_calc_junction: u32,
}

#[inline(always)]
fn calc_junction_pair(
    prev: &K2FastMove,
    curr: &mut K2FastMove,
    prev_extra_r: &[f64],
    curr_extra_r: &[f64],
    extra_icv: &[f64],
) {
    let curr_kin = curr.is_kinematic_move != 0;
    let prev_kin = prev.is_kinematic_move != 0;
    if curr_kin != prev_kin {
        return;
    }
    let n_extra = extra_icv.len();
    if !curr_kin {
        for k in 0..n_extra {
            let r_zero = m_fabs(curr_extra_r[k]) < 1e-9;
            let pr_zero = m_fabs(prev_extra_r[k]) < 1e-9;
            if r_zero != pr_zero {
                return;
            }
        }
    }

    let mut max_start_v2 = m_min(
        m_min(curr.max_cruise_v2, prev.max_cruise_v2),
        m_min(prev.next_junction_v2, prev.max_start_v2 + prev.delta_v2),
    );

    for k in 0..n_extra {
        let icv = extra_icv[k];
        if icv >= 0.0 {
            let diff_r = curr_extra_r[k] - prev_extra_r[k];
            if diff_r != 0.0 {
                let ea_v = icv / m_fabs(diff_r);
                let ea_v2 = ea_v * ea_v;
                max_start_v2 = m_min(max_start_v2, ea_v2);
            }
        }
    }

    if curr_kin {
        let junction_cos_theta = -(curr.axes_r[0] * prev.axes_r[0]
            + curr.axes_r[1] * prev.axes_r[1]
            + curr.axes_r[2] * prev.axes_r[2]);
        let sin_theta_d2 = m_sqrt(m_max(0.5 * (1.0 - junction_cos_theta), 0.0));
        let cos_theta_d2 = m_sqrt(m_max(0.5 * (1.0 + junction_cos_theta), 0.0));
        let one_minus_sin_theta_d2 = 1.0 - sin_theta_d2;
        if one_minus_sin_theta_d2 > 0.0 && cos_theta_d2 > 0.0 {
            let r_jd = sin_theta_d2 / one_minus_sin_theta_d2;
            let move_jd_v2 = r_jd * curr.junction_deviation * curr.accel;
            let pmove_jd_v2 = r_jd * prev.junction_deviation * prev.accel;
            let quarter_tan_theta_d2 = 0.25 * sin_theta_d2 / cos_theta_d2;
            let move_centripetal_v2 = curr.delta_v2 * quarter_tan_theta_d2;
            let pmove_centripetal_v2 = prev.delta_v2 * quarter_tan_theta_d2;
            max_start_v2 = m_min(max_start_v2, move_jd_v2);
            max_start_v2 = m_min(max_start_v2, pmove_jd_v2);
            max_start_v2 = m_min(max_start_v2, move_centripetal_v2);
            max_start_v2 = m_min(max_start_v2, pmove_centripetal_v2);
        }
    }

    curr.max_start_v2 = max_start_v2;
    curr.max_mcr_start_v2 = m_min(max_start_v2, prev.max_mcr_start_v2 + prev.mcr_delta_v2);
}

#[inline(always)]
fn set_junction_timings(m: &mut K2FastMove, start_v2: f64, cruise_v2: f64, end_v2: f64) {
    let half_inv_accel = 0.5 / m.accel;
    let accel_d = (cruise_v2 - start_v2) * half_inv_accel;
    let decel_d = (cruise_v2 - end_v2) * half_inv_accel;
    let cruise_d = m.move_d - accel_d - decel_d;
    let start_v = m_sqrt(start_v2);
    let cruise_v = m_sqrt(cruise_v2);
    let end_v = m_sqrt(end_v2);
    m.start_v = start_v;
    m.cruise_v = cruise_v;
    m.end_v = end_v;
    m.accel_t = accel_d / ((start_v + cruise_v) * 0.5);
    m.cruise_t = cruise_d / cruise_v;
    m.decel_t = decel_d / ((end_v + cruise_v) * 0.5);
}

/// Compute `Move.calc_junction` for `(prev, curr)`.
///
/// - When `n_extra == 1` and `prev_extra_r.is_null() && curr_extra_r.is_null()`, uses
///   `prev.axes_r[3]` and `curr.axes_r[3]` directly (standard 4-axis XYZE printer).
/// - Pass `extra_icv[k] < 0.0` for `DummyExtruder` (returns `curr.max_cruise_v2`).
/// Returns `0` on success, `< 0` on null/invalid arguments.
#[no_mangle]
pub extern "C" fn k2fast_calc_junction(
    prev: *const K2FastMove,
    curr: *mut K2FastMove,
    prev_extra_r: *const f64,
    curr_extra_r: *const f64,
    extra_icv: *const f64,
    n_extra: usize,
) -> i32 {
    if prev.is_null() || curr.is_null() {
        return -1;
    }
    if n_extra > 0 && extra_icv.is_null() {
        return -1;
    }
    let p = unsafe { &*prev };
    let c = unsafe { &mut *curr };

    if n_extra == 0 {
        calc_junction_pair(p, c, &[], &[], &[]);
    } else if n_extra == 1 && prev_extra_r.is_null() && curr_extra_r.is_null() {
        let icv = unsafe { slice::from_raw_parts(extra_icv, 1) };
        let pr3 = [p.axes_r[3]];
        let cr3 = [c.axes_r[3]];
        calc_junction_pair(p, c, &pr3, &cr3, icv);
    } else {
        if prev_extra_r.is_null() || curr_extra_r.is_null() {
            return -1;
        }
        let pr = unsafe { slice::from_raw_parts(prev_extra_r, n_extra) };
        let cr = unsafe { slice::from_raw_parts(curr_extra_r, n_extra) };
        let icv = unsafe { slice::from_raw_parts(extra_icv, n_extra) };
        calc_junction_pair(p, c, pr, cr, icv);
    }
    c.need_calc_junction = 0;
    0
}

/// Solve `LookAheadQueue.flush(lazy)` + `Move.set_junction` over `moves[0..n_moves]`
/// with zero heap allocations!
///
/// Any move `i >= 1` with `moves[i].need_calc_junction != 0` also has its 4-axis
/// `calc_junction` against `moves[i - 1]` computed first using `extruder_icv`
/// (`< 0.0` for `DummyExtruder`).
///
/// Returns `flush_count` (`0..=n_moves`), populating `start_v`, `cruise_v`, `end_v`,
/// `accel_t`, `cruise_t`, `decel_t` on `moves[0..flush_count]`.
/// Returns `< 0` on invalid arguments.
#[no_mangle]
pub extern "C" fn k2fast_lookahead_flush(
    moves_ptr: *mut K2FastMove,
    n_moves: usize,
    lazy: i32,
    extruder_icv: f64,
) -> i32 {
    if n_moves == 0 {
        return 0;
    }
    if moves_ptr.is_null() || n_moves > (i32::MAX as usize) {
        return -1;
    }

    let queue = unsafe { slice::from_raw_parts_mut(moves_ptr, n_moves) };

    // Optional fused forward `calc_junction` pass for newly queued moves.
    let icv_arr = [extruder_icv];
    for i in 1..n_moves {
        if queue[i].need_calc_junction != 0 {
            let (left, right) = queue.split_at_mut(i);
            let prev = &left[i - 1];
            let curr = &mut right[0];
            let pr3 = [prev.axes_r[3]];
            let cr3 = [curr.axes_r[3]];
            calc_junction_pair(prev, curr, &pr3, &cr3, &icv_arr);
            curr.need_calc_junction = 0;
        }
    }

    let mut update_flush_count = lazy != 0;
    let mut flush_count = n_moves;
    let mut next_start_v2 = 0.0f64;
    let mut next_mcr_start_v2 = 0.0f64;
    let mut peak_cruise_v2 = 0.0f64;
    let mut pending_cv2_assign = 0usize;

    // Backward pass: store temporary `(start_v2, cruise_v2, next_start_v2, has_cruise)`
    // in the output fields (`start_v, cruise_v, end_v, accel_t`) of `K2FastMove` so
    // zero heap memory is allocated!
    for i in (0..n_moves).rev() {
        let m = &mut queue[i];
        let reachable_start_v2 = next_start_v2 + m.delta_v2;
        let start_v2 = m_min(m.max_start_v2, reachable_start_v2);
        let mut cruise_v2 = 0.0f64;
        let mut has_cruise = false;
        pending_cv2_assign += 1;

        let reach_mcr_start_v2 = next_mcr_start_v2 + m.mcr_delta_v2;
        let mcr_start_v2 = m_min(m.max_mcr_start_v2, reach_mcr_start_v2);
        if mcr_start_v2 < reach_mcr_start_v2 {
            if (mcr_start_v2 + m.mcr_delta_v2 > next_mcr_start_v2) || pending_cv2_assign > 1 {
                if update_flush_count && peak_cruise_v2 != 0.0 {
                    flush_count = i + pending_cv2_assign;
                    update_flush_count = false;
                }
                peak_cruise_v2 = (mcr_start_v2 + reach_mcr_start_v2) * 0.5;
            }
            cruise_v2 = m_min(
                m_min((start_v2 + reachable_start_v2) * 0.5, m.max_cruise_v2),
                peak_cruise_v2,
            );
            has_cruise = true;
            pending_cv2_assign = 0;
        }

        m.start_v = start_v2;
        m.cruise_v = cruise_v2;
        m.end_v = next_start_v2;
        m.accel_t = if has_cruise { 1.0 } else { 0.0 };

        next_start_v2 = start_v2;
        next_mcr_start_v2 = mcr_start_v2;
    }

    if update_flush_count || flush_count == 0 {
        return 0;
    }

    // Forward pass: propagate `cruise_v2` and compute `set_junction` trapezoid timings.
    let mut prev_cruise_v2 = 0.0f64;
    for m in queue.iter_mut().take(flush_count) {
        let start_v2 = m.start_v;
        let mut cruise_v2 = m.cruise_v;
        let next_sv2 = m.end_v;
        let has_cruise = m.accel_t != 0.0;
        if !has_cruise {
            cruise_v2 = m_min(prev_cruise_v2, start_v2);
        }
        set_junction_timings(
            m,
            m_min(start_v2, cruise_v2),
            cruise_v2,
            m_min(next_sv2, cruise_v2),
        );
        prev_cruise_v2 = cruise_v2;
    }

    flush_count as i32
}

/// Packed `double[20 * n_moves]` variant of `k2fast_lookahead_flush` allowing Python
/// CFFI to copy all `n_moves` in a single `double[]` slice write and `ffi.unpack` read.
///
/// Layout per 20-double stride (identical 160-byte stride as `K2FastMove`, with slot 19
/// encoding `bit0 = is_kinematic_move, bit1 = need_calc_junction` as an integer `0.0..=3.0`
/// before in-place conversion to `K2FastMove`).
#[no_mangle]
pub extern "C" fn k2fast_lookahead_flush_f64(
    buf_ptr: *mut f64,
    n_moves: usize,
    lazy: i32,
    extruder_icv: f64,
) -> i32 {
    if n_moves == 0 {
        return 0;
    }
    if buf_ptr.is_null() || n_moves > (i32::MAX as usize) {
        return -1;
    }
    let Some(total_f64) = n_moves.checked_mul(20) else {
        return -1;
    };
    let raw_f64 = unsafe { slice::from_raw_parts_mut(buf_ptr, total_f64) };
    let moves_ptr = buf_ptr as *mut K2FastMove;
    let queue = unsafe { slice::from_raw_parts_mut(moves_ptr, n_moves) };
    for i in 0..n_moves {
        let flags = raw_f64[i * 20 + 19] as u32;
        queue[i].is_kinematic_move = flags & 1;
        queue[i].need_calc_junction = (flags >> 1) & 1;
    }
    k2fast_lookahead_flush(moves_ptr, n_moves, lazy, extruder_icv)
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::mem::{offset_of, size_of};

    #[test]
    fn test_struct_layout_abi_invariants() {
        assert_eq!(size_of::<K2FastMove>(), 160);
        assert_eq!(offset_of!(K2FastMove, is_kinematic_move), 152);
        assert_eq!(offset_of!(K2FastMove, need_calc_junction), 156);
    }

    #[test]
    fn test_collinear_and_extrude_only_lookahead() {
        let accel = 5000.0;
        let mcr_accel = 2500.0;
        let jd = 25.0 * (m_sqrt(2.0) - 1.0) / accel;

        let mk_kin = |dx: f64, dy: f64, de: f64, speed: f64, need_j: u32| -> K2FastMove {
            let d = m_sqrt(dx * dx + dy * dy);
            K2FastMove {
                axes_r: [dx / d, dy / d, 0.0, de / d],
                move_d: d,
                accel,
                junction_deviation: jd,
                max_start_v2: 0.0,
                max_cruise_v2: speed * speed,
                delta_v2: 2.0 * d * accel,
                next_junction_v2: 999_999_999.9,
                max_mcr_start_v2: 0.0,
                mcr_delta_v2: 2.0 * d * mcr_accel,
                is_kinematic_move: 1,
                need_calc_junction: need_j,
                ..Default::default()
            }
        };

        let mut moves = [
            mk_kin(10.0, 0.0, 0.5, 200.0, 0),
            mk_kin(10.0, 0.0, 0.5, 200.0, 1),
            mk_kin(0.0, 10.0, 0.5, 200.0, 1),
        ];

        let flushed = k2fast_lookahead_flush(moves.as_mut_ptr(), moves.len(), 0, 1.0);
        assert_eq!(flushed, 3);
        // Collinear move 0 -> move 1 does not drop to 0 speed, while 90-deg corner slows to SCV (~5 mm/s)
        assert!(moves[0].end_v > 50.0);
        assert!((moves[1].start_v - moves[0].end_v).abs() < 1e-12);
        assert!(moves[1].end_v < 6.0 && moves[1].end_v > 4.5);
        assert_eq!(moves[2].end_v, 0.0);

        // Extrude-only PA moves (patch 0007): two positive extrude-only moves join smoothly!
        let mk_ext = |de: f64, speed: f64, e_accel: f64, need_j: u32| -> K2FastMove {
            let d = de.abs();
            K2FastMove {
                axes_r: [0.0, 0.0, 0.0, if de >= 0.0 { 1.0 } else { -1.0 }],
                move_d: d,
                accel: e_accel,
                junction_deviation: jd,
                max_start_v2: 0.0,
                max_cruise_v2: speed * speed,
                delta_v2: 2.0 * d * e_accel,
                next_junction_v2: 999_999_999.9,
                max_mcr_start_v2: 0.0,
                mcr_delta_v2: 2.0 * d * e_accel,
                is_kinematic_move: 0,
                need_calc_junction: need_j,
                ..Default::default()
            }
        };
        let mut pa_moves = [
            mk_ext(2.0, 20.0, 1000.0, 0),
            mk_ext(2.0, 20.0, 1000.0, 1),
        ];
        assert_eq!(k2fast_lookahead_flush(pa_moves.as_mut_ptr(), 2, 0, 1.0), 2);
        assert!(pa_moves[1].max_start_v2 > 0.0);
        assert!(pa_moves[0].end_v > 10.0);
    }

    #[test]
    fn test_calc_junction_multi_extra_null_guards_and_reversals() {
        let accel = 4000.0;
        let jd = 25.0 * (m_sqrt(2.0) - 1.0) / accel;
        let mk = |ax: [f64; 4], d: f64, spd: f64, kin: u32| -> K2FastMove {
            K2FastMove {
                axes_r: ax,
                move_d: d,
                accel,
                junction_deviation: jd,
                max_start_v2: 0.0,
                max_cruise_v2: spd * spd,
                delta_v2: 2.0 * d * accel,
                next_junction_v2: 999_999_999.9,
                max_mcr_start_v2: 0.0,
                mcr_delta_v2: d * accel,
                is_kinematic_move: kin,
                need_calc_junction: 1,
                ..Default::default()
            }
        };

        let p = mk([1.0, 0.0, 0.0, 0.05], 10.0, 150.0, 1);
        let mut c = mk([1.0, 0.0, 0.0, 0.05], 10.0, 150.0, 1);

        // Null pointer guards
        assert_eq!(
            k2fast_calc_junction(core::ptr::null(), &mut c, core::ptr::null(), core::ptr::null(), core::ptr::null(), 0),
            -1
        );
        assert_eq!(
            k2fast_calc_junction(&p, core::ptr::null_mut(), core::ptr::null(), core::ptr::null(), core::ptr::null(), 0),
            -1
        );
        assert_eq!(
            k2fast_calc_junction(&p, &mut c, core::ptr::null(), core::ptr::null(), core::ptr::null(), 1),
            -1
        );
        let icv2 = [1.0, -1.0];
        assert_eq!(
            k2fast_calc_junction(&p, &mut c, core::ptr::null(), core::ptr::null(), icv2.as_ptr(), 2),
            -1
        );

        // n_extra == 0 (pure XYZ)
        assert_eq!(
            k2fast_calc_junction(&p, &mut c, core::ptr::null(), core::ptr::null(), core::ptr::null(), 0),
            0
        );
        assert!(c.max_start_v2 > 10_000.0);
        assert_eq!(c.need_calc_junction, 0);

        // n_extra == 1 via axes_r[3] shorthand
        let icv1 = [1.0];
        let mut c_ext = mk([1.0, 0.0, 0.0, 0.55], 10.0, 150.0, 1);
        assert_eq!(
            k2fast_calc_junction(&p, &mut c_ext, core::ptr::null(), core::ptr::null(), icv1.as_ptr(), 1),
            0
        );
        // diff_r = 0.5 -> ea_v = 1.0 / 0.5 = 2.0 -> max_start_v2 <= 4.0
        assert!((c_ext.max_start_v2 - 4.0).abs() < 1e-9, "got {}", c_ext.max_start_v2);

        // n_extra == 2 explicit extra arrays (second axis has DummyExtruder icv < 0)
        let pr2 = [0.05, 0.1];
        let cr2 = [0.15, 0.9];
        let mut c_multi = mk([1.0, 0.0, 0.0, 0.15], 10.0, 150.0, 1);
        assert_eq!(
            k2fast_calc_junction(&p, &mut c_multi, pr2.as_ptr(), cr2.as_ptr(), icv2.as_ptr(), 2),
            0
        );
        // First axis caps at (1.0/0.1)^2 = 100.0; second axis ignored because icv < 0
        assert!((c_multi.max_start_v2 - 100.0).abs() < 1e-9);

        // Non-kinematic with mismatched extra-axis activity returns early (max_start_v2 stays 0)
        let p_nk = mk([0.0, 0.0, 0.0, 1.0], 2.0, 20.0, 0);
        let mut c_nk = mk([0.0, 0.0, 0.0, 0.0], 2.0, 20.0, 0);
        let pr_nk = [1.0, 0.0];
        let cr_nk = [0.0, 1.0];
        assert_eq!(
            k2fast_calc_junction(&p_nk, &mut c_nk, pr_nk.as_ptr(), cr_nk.as_ptr(), icv2.as_ptr(), 2),
            0
        );
        assert_eq!(c_nk.max_start_v2, 0.0);

        // Kinematic -> non-kinematic transition leaves max_start_v2 == 0
        let mut c_trans = mk([0.0, 0.0, 0.0, 1.0], 2.0, 20.0, 0);
        assert_eq!(
            k2fast_calc_junction(&p, &mut c_trans, core::ptr::null(), core::ptr::null(), icv1.as_ptr(), 1),
            0
        );
        assert_eq!(c_trans.max_start_v2, 0.0);

        // 180-degree full reversal (`junction_cos_theta == 1.0` -> `sin_theta_d2 == 0.0` -> `r_jd == 0`)
        let mut c_rev = mk([-1.0, 0.0, 0.0, 0.05], 10.0, 150.0, 1);
        assert_eq!(
            k2fast_calc_junction(&p, &mut c_rev, core::ptr::null(), core::ptr::null(), icv1.as_ptr(), 1),
            0
        );
        assert_eq!(c_rev.max_start_v2, 0.0);
    }

    #[test]
    fn test_lazy_flush_and_packed_f64_abi_parity() {
        assert_eq!(k2fast_lookahead_flush(core::ptr::null_mut(), 0, 0, 1.0), 0);
        assert_eq!(k2fast_lookahead_flush(core::ptr::null_mut(), 3, 0, 1.0), -1);
        assert_eq!(k2fast_lookahead_flush_f64(core::ptr::null_mut(), 0, 0, 1.0), 0);
        assert_eq!(k2fast_lookahead_flush_f64(core::ptr::null_mut(), 3, 0, 1.0), -1);

        let accel = 5000.0;
        let mcr_accel = 2500.0;
        let jd = 25.0 * (m_sqrt(2.0) - 1.0) / accel;
        let mk_kin = |dx: f64, dy: f64, spd: f64, need_j: u32| -> K2FastMove {
            let d = m_sqrt(dx * dx + dy * dy);
            K2FastMove {
                axes_r: [dx / d, dy / d, 0.0, 0.0],
                move_d: d,
                accel,
                junction_deviation: jd,
                max_start_v2: 0.0,
                max_cruise_v2: spd * spd,
                delta_v2: 2.0 * d * accel,
                next_junction_v2: 999_999_999.9,
                max_mcr_start_v2: 0.0,
                mcr_delta_v2: 2.0 * d * mcr_accel,
                is_kinematic_move: 1,
                need_calc_junction: need_j,
                ..Default::default()
            }
        };

        // Single move under lazy=1 cannot be flushed yet (returns 0).
        let mut single = [mk_kin(5.0, 0.0, 100.0, 0)];
        assert_eq!(k2fast_lookahead_flush(single.as_mut_ptr(), 1, 1, 1.0), 0);

        // Multi-peak sequence with sharp corner + descending short deceleration segments
        // exercises both `lazy=1` partial flush AND `!has_cruise` propagation!
        let template = vec![
            mk_kin(20.0, 0.0, 200.0, 0),
            mk_kin(0.5, 0.0, 200.0, 1),
            mk_kin(0.5, 0.0, 200.0, 1),
            mk_kin(0.0, 20.0, 200.0, 1),
            mk_kin(0.5, 0.0, 200.0, 1),
            mk_kin(20.0, 0.0, 200.0, 1),
        ];

        // Lazy flush should flush a strict prefix > 0 and < len, then draining the rest yields exact velocity continuity.
        let mut q = template.clone();
        let fc1 = k2fast_lookahead_flush(q.as_mut_ptr(), q.len(), 1, 1.0) as usize;
        assert!(fc1 > 0 && fc1 < q.len(), "lazy fc1={fc1}");
        let boundary_v = q[fc1 - 1].end_v;
        let mut rest = q[fc1..].to_vec();
        let fc2 = k2fast_lookahead_flush(rest.as_mut_ptr(), rest.len(), 0, 1.0) as usize;
        assert_eq!(fc2, rest.len());
        assert!(
            (rest[0].start_v - boundary_v).abs() < 1e-9,
            "lazy flush boundary discontinuity: {} -> {}",
            boundary_v,
            rest[0].start_v
        );

        // Verify `k2fast_lookahead_flush_f64` produces bit-identical timings to `k2fast_lookahead_flush`.
        let mut direct = template.clone();
        assert_eq!(
            k2fast_lookahead_flush(direct.as_mut_ptr(), direct.len(), 0, 1.0),
            direct.len() as i32
        );

        let mut packed = vec![0.0f64; template.len() * 20];
        for (i, m) in template.iter().enumerate() {
            let base = i * 20;
            packed[base..base + 4].copy_from_slice(&m.axes_r);
            packed[base + 4] = m.move_d;
            packed[base + 5] = m.accel;
            packed[base + 6] = m.junction_deviation;
            packed[base + 7] = m.max_start_v2;
            packed[base + 8] = m.max_cruise_v2;
            packed[base + 9] = m.delta_v2;
            packed[base + 10] = m.next_junction_v2;
            packed[base + 11] = m.max_mcr_start_v2;
            packed[base + 12] = m.mcr_delta_v2;
            packed[base + 19] = (m.is_kinematic_move | (m.need_calc_junction << 1)) as f64;
        }
        assert_eq!(
            k2fast_lookahead_flush_f64(packed.as_mut_ptr(), template.len(), 0, 1.0),
            template.len() as i32
        );
        for (i, m) in direct.iter().enumerate() {
            let base = i * 20;
            assert_eq!(packed[base + 13].to_bits(), m.start_v.to_bits());
            assert_eq!(packed[base + 14].to_bits(), m.cruise_v.to_bits());
            assert_eq!(packed[base + 15].to_bits(), m.end_v.to_bits());
            assert_eq!(packed[base + 16].to_bits(), m.accel_t.to_bits());
            assert_eq!(packed[base + 17].to_bits(), m.cruise_t.to_bits());
            assert_eq!(packed[base + 18].to_bits(), m.decel_t.to_bits());
        }
    }
}
