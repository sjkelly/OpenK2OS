//! 7-segment constant-jerk S-curve lookahead reachability, profile solver,
//! and multi-move cubic Taylor slicer (`k2fast`).
//!
//! All arithmetic uses only IEEE-754 `+`, `-`, `*`, `/`, and `sqrt` (`m_sqrt`)
//! so `#![no_std]` ARMv7 Rust and Python `math.sqrt` produce identical profiles.

use crate::engine::K2TrapqSeg;
use crate::math::{m_fabs, m_max, m_min, m_sqrt};

/// Cosine of 5 degrees (`cos(5 * pi / 180)`): maximum deflection angle across
/// which consecutive collinear / unconstrained sub-segments (`bed_mesh` Z-splits
/// and wide curves) coalesce into one continuous tangential S-curve.
pub const SCURVE_COALESCE_COS_MIN: f64 = 0.996_194_698_091_745_5;

/// Cosine of 15 degrees (`cos(15 * pi / 180)`): maximum chord-to-chord deflection
/// across which short constant-curvature `G2`/`G3` arc chords (`<= 2.5 mm`) coalesce
/// into one smooth tangential S-curve cruising at the arc's centripetal speed limit.
pub const SCURVE_ARC_COALESCE_COS_MIN: f64 = 0.965_925_826_289_068_3;
pub const SCURVE_ARC_COALESCE_MAX_CHORD_MM: f64 = 2.5;

/// Master 1D path-distance cubic polynomial segment `s(tau) = s0 + (c1 + (c2 + c3*tau)*tau)*tau`
/// for `tau in [0, dt]`, covering `[s0, s1]`.
#[derive(Clone, Copy, Debug, Default)]
pub struct MasterSeg {
    pub s0: f64,
    pub s1: f64,
    pub dt: f64,
    pub c1: f64,
    pub c2: f64,
    pub c3: f64,
}

impl MasterSeg {
    #[inline(always)]
    pub fn eval_dist(&self, tau: f64) -> f64 {
        if self.c3 == 0.0 {
            (self.c1 + self.c2 * tau) * tau
        } else {
            (self.c1 + (self.c2 + self.c3 * tau) * tau) * tau
        }
    }

    #[inline(always)]
    pub fn eval_vel(&self, tau: f64) -> f64 {
        self.c1 + (2.0 * self.c2 + 3.0 * self.c3 * tau) * tau
    }

    /// Taylor-shift this cubic segment to start at `tau_off in [0, dt]`.
    #[inline(always)]
    pub fn shift_at(&self, tau_off: f64) -> (f64, f64, f64) {
        if tau_off == 0.0 {
            return (self.c1, self.c2, self.c3);
        }
        let c1 = self.c1 + (2.0 * self.c2 + 3.0 * self.c3 * tau_off) * tau_off;
        let c2 = self.c2 + 3.0 * self.c3 * tau_off;
        (c1, c2, self.c3)
    }
}

/// Compute effective jerk for a move whose `move_accel` may have been reduced
/// below `base_max_accel` (e.g. Z-axis or extrude-only limits), preserving the
/// physical jerk ramp time `T_j = base_max_accel / base_max_jerk`.
#[inline(always)]
pub fn calc_move_jerk(
    is_drip: bool,
    move_accel: f64,
    base_max_accel: f64,
    base_max_jerk: f64,
) -> f64 {
    if is_drip
        || base_max_jerk <= 0.0
        || base_max_accel <= 0.0
        || move_accel <= 0.0
        || move_accel >= 1.0e7
    {
        return 0.0;
    }
    if move_accel < base_max_accel {
        base_max_jerk * (move_accel / base_max_accel)
    } else {
        base_max_jerk
    }
}

/// Duration of a symmetric `a(0) = 0 -> a(T) = 0` S-curve velocity change `dv = |vb - va|`.
#[inline(always)]
pub fn scurve_ramp_time(dv: f64, accel: f64, jerk: f64) -> f64 {
    if dv <= 0.0 || accel <= 0.0 {
        return 0.0;
    }
    if jerk <= 0.0 {
        return dv / accel;
    }
    let dv_crit = (accel * accel) / jerk;
    if dv <= dv_crit {
        2.0 * m_sqrt(dv / jerk)
    } else {
        (dv / accel) + (accel / jerk)
    }
}

/// Exact distance covered during a symmetric `a(0) = 0 -> a(T) = 0` S-curve ramp `va -> vb`.
#[inline(always)]
pub fn scurve_ramp_dist(va: f64, vb: f64, accel: f64, jerk: f64) -> f64 {
    let dv = m_fabs(vb - va);
    0.5 * (va + vb) * scurve_ramp_time(dv, accel, jerk)
}

/// Derivative `d / dvp [scurve_ramp_dist(v_bound, vp, accel, jerk)]` for `vp >= v_bound`.
#[inline(always)]
fn scurve_ramp_dist_deriv(v_bound: f64, vp: f64, accel: f64, jerk: f64) -> f64 {
    let dv = vp - v_bound;
    if dv <= 1.0e-15 {
        return 0.0;
    }
    if jerk <= 0.0 {
        return vp / accel;
    }
    let dv_crit = (accel * accel) / jerk;
    if dv <= dv_crit {
        (3.0 * vp - v_bound) / (2.0 * m_sqrt(jerk * dv))
    } else {
        (vp / accel) + (0.5 * accel / jerk)
    }
}

/// Exact maximum squared velocity `v_reach^2 >= base_v2` achievable from `base_v2`
/// over path distance `dist` using a single `a=0 -> a=0` S-curve ramp bounded by
/// `(accel, jerk)`. Reduces to `base_v2 + 2 * dist * accel` when `jerk <= 0`.
#[inline(always)]
pub fn scurve_reachable_v2(base_v2: f64, dist: f64, accel: f64, jerk: f64) -> f64 {
    if dist <= 0.0 || accel <= 0.0 {
        return base_v2;
    }
    if jerk <= 0.0 {
        return base_v2 + 2.0 * dist * accel;
    }
    let v0 = m_sqrt(m_max(0.0, base_v2));
    let tj_max = accel / jerk;
    let dv_crit = accel * tj_max;
    let d_crit = (2.0 * v0 + dv_crit) * tj_max;

    if dist >= d_crit {
        // Accel-saturated closed-form quadratic: (v0 + dv/2) * (dv/A + tj_max) = dist
        let b = v0 + 0.5 * dv_crit;
        let rad = b * b + 2.0 * accel * (dist - v0 * tj_max);
        let dv = m_max(0.0, m_sqrt(m_max(0.0, rad)) - b);
        let v1 = v0 + dv;
        return v1 * v1;
    }

    // Jerk-limited depressed cubic: jerk * u^3 + 2 * v0 * u = dist, u in (0, tj_max).
    // Seed `u` via `r^(3/8)` using only `sqrt` (no libm `cbrt` divergence), then run
    // 6 cancellation-free Newton steps `u = (2 * jerk * u^3 + dist) / (3 * jerk * u^2 + 2 * v0)`.
    let r = dist / (jerk * tj_max * tj_max * tj_max);
    let s1 = m_sqrt(m_max(0.0, r));
    let s2 = m_sqrt(s1);
    let mut u = tj_max * s2 * m_sqrt(s2);
    if v0 > 0.0 {
        let u_lin = dist / (2.0 * v0);
        if u_lin < u {
            u = u_lin;
        }
    }
    if u > tj_max {
        u = tj_max;
    }
    for _ in 0..6 {
        let u2 = u * u;
        let denom = 3.0 * jerk * u2 + 2.0 * v0;
        if denom <= 0.0 {
            break;
        }
        u = (2.0 * jerk * u2 * u + dist) / denom;
    }
    if u < 0.0 {
        u = 0.0;
    } else if u > tj_max {
        u = tj_max;
    }
    let v1 = v0 + jerk * u * u;
    v1 * v1
}

/// Monotone non-decreasing lower envelope `inf_{u >= sqrt(base_v2)} scurve_reachable_v2(u^2, dist, accel, jerk)`
/// for incremental lazy/eager lookahead.
///
/// In constant-jerk S-curves with `a(0) = 0` and `a(T) = 0`, raw `scurve_reachable_v2(v^2, D, A, J)`
/// attains its global minimum over `v >= 0` not at `v = 0`, but at `v* = min(A^2 / (2*J), (J*D^2 / 32)^(1/3))`.
/// Clamping `v < v*` up to `v*` guarantees:
/// 1. Strict monotonicity in `base_v2` (a future move raising tail speed from `0` into `(0, v*)`
///    can never reduce an already-committed exit speed from an earlier lazy flush).
/// 2. Strict S-curve feasibility `scurve_ramp_dist(v0, v1, A, J) <= D` (`|a| <= A`, `|j| <= J`).
#[inline(always)]
pub fn scurve_lookahead_v2(base_v2: f64, dist: f64, accel: f64, jerk: f64) -> f64 {
    if dist <= 0.0 || accel <= 0.0 {
        return base_v2;
    }
    if jerk <= 0.0 {
        return base_v2 + 2.0 * dist * accel;
    }
    let tj_max = accel / jerk;
    let v_star_acc = 0.5 * accel * tj_max;
    if base_v2 >= v_star_acc * v_star_acc {
        return scurve_reachable_v2(base_v2, dist, accel, jerk);
    }
    let d_trans = 2.0 * accel * tj_max * tj_max;
    if dist >= d_trans {
        let v_min = m_max(0.0, m_sqrt(2.0 * accel * dist) - v_star_acc);
        return v_min * v_min;
    }
    let v0 = m_sqrt(m_max(0.0, base_v2));
    let c32 = jerk * dist * dist;
    if 32.0 * v0 * base_v2 >= c32 {
        return scurve_reachable_v2(base_v2, dist, accel, jerk);
    }
    let r = dist / d_trans;
    let s1 = m_sqrt(m_max(0.0, r));
    let s2 = m_sqrt(s1);
    let s3 = m_sqrt(s2);
    let mut u = v_star_acc * s1 * s3;
    let target_u3 = c32 * (1.0 / 32.0);
    for _ in 0..6 {
        let u2 = u * u;
        if u2 <= 0.0 {
            break;
        }
        u = (2.0 * u2 * u + target_u3) / (3.0 * u2);
    }
    let v_min = 3.0 * u;
    v_min * v_min
}

#[inline(always)]
fn append_double_s_ramp(
    out: &mut [MasterSeg; 7],
    cnt: &mut usize,
    s_cursor: &mut f64,
    v_start: f64,
    v_end: f64,
    accel: f64,
    jerk: f64,
) {
    let dv = m_fabs(v_end - v_start);
    if dv <= 1.0e-12 || accel <= 0.0 {
        return;
    }
    let sign = if v_end >= v_start { 1.0 } else { -1.0 };
    if jerk <= 0.0 {
        let dt = dv / accel;
        let c1 = v_start;
        let c2 = 0.5 * sign * accel;
        let d = (c1 + c2 * dt) * dt;
        let s0 = *s_cursor;
        *s_cursor = s0 + d;
        out[*cnt] = MasterSeg {
            s0,
            s1: *s_cursor,
            dt,
            c1,
            c2,
            c3: 0.0,
        };
        *cnt += 1;
        return;
    }

    let dv_crit = (accel * accel) / jerk;
    let (tj, ta, a_peak) = if dv <= dv_crit {
        let tj = m_sqrt(dv / jerk);
        (tj, 0.0, jerk * tj)
    } else {
        let tj = accel / jerk;
        (tj, (dv / accel) - tj, accel)
    };

    if tj > 0.0 {
        let c1 = v_start;
        let c2 = 0.0;
        let c3 = (1.0 / 6.0) * sign * jerk;
        let d = (c1 + (c2 + c3 * tj) * tj) * tj;
        let s0 = *s_cursor;
        *s_cursor = s0 + d;
        out[*cnt] = MasterSeg {
            s0,
            s1: *s_cursor,
            dt: tj,
            c1,
            c2,
            c3,
        };
        *cnt += 1;
    }

    if ta > 0.0 {
        let v_mid1 = v_start + 0.5 * sign * a_peak * tj;
        let c1 = v_mid1;
        let c2 = 0.5 * sign * a_peak;
        let d = (c1 + c2 * ta) * ta;
        let s0 = *s_cursor;
        *s_cursor = s0 + d;
        out[*cnt] = MasterSeg {
            s0,
            s1: *s_cursor,
            dt: ta,
            c1,
            c2,
            c3: 0.0,
        };
        *cnt += 1;
    }

    if tj > 0.0 {
        let v_mid2 = v_end - 0.5 * sign * a_peak * tj;
        let c1 = v_mid2;
        let c2 = 0.5 * sign * a_peak;
        let c3 = -(1.0 / 6.0) * sign * jerk;
        let d = (c1 + (c2 + c3 * tj) * tj) * tj;
        let s0 = *s_cursor;
        *s_cursor = s0 + d;
        out[*cnt] = MasterSeg {
            s0,
            s1: *s_cursor,
            dt: tj,
            c1,
            c2,
            c3,
        };
        *cnt += 1;
    }
}

/// Build the 1..=7 master S-curve cubic segments covering `[0, dist]` with entry
/// speed `v0`, cruise ceiling `v_ceil`, exit speed `v1`, max accel `accel`, and
/// max jerk `jerk`.
pub fn build_master_scurve(
    dist: f64,
    v0: f64,
    v_ceil: f64,
    v1: f64,
    accel: f64,
    jerk: f64,
) -> ([MasterSeg; 7], usize) {
    let mut out = [MasterSeg::default(); 7];
    if dist <= 0.0 || accel <= 0.0 {
        return (out, 0);
    }
    let v_hi = m_max(v0, v1);
    let v_max = m_max(v_hi, v_ceil);
    if v_max <= 0.0 {
        return (out, 0);
    }

    // Pure trapezoidal fallback when jerk == 0
    if jerk <= 0.0 {
        let half_inv_a = 0.5 / accel;
        let vp2 = m_min(v_max * v_max, 0.5 * (v0 * v0 + v1 * v1) + accel * dist);
        let vp = m_max(v_hi, m_sqrt(m_max(0.0, vp2)));
        let accel_d = m_max(0.0, (vp * vp - v0 * v0) * half_inv_a);
        let decel_d = m_max(0.0, (vp * vp - v1 * v1) * half_inv_a);
        let cruise_d = m_max(0.0, dist - accel_d - decel_d);
        let mut cnt = 0usize;
        let mut s_cur = 0.0;
        if accel_d > 0.0 && (v0 + vp) > 0.0 {
            let dt = accel_d / (0.5 * (v0 + vp));
            let c1 = v0;
            let c2 = 0.5 * accel;
            let d = (c1 + c2 * dt) * dt;
            out[cnt] = MasterSeg { s0: s_cur, s1: s_cur + d, dt, c1, c2, c3: 0.0 };
            s_cur += d;
            cnt += 1;
        }
        if cruise_d > 0.0 && vp > 0.0 {
            let dt = cruise_d / vp;
            let d = vp * dt;
            out[cnt] = MasterSeg { s0: s_cur, s1: s_cur + d, dt, c1: vp, c2: 0.0, c3: 0.0 };
            s_cur += d;
            cnt += 1;
        }
        if decel_d > 0.0 && (v1 + vp) > 0.0 {
            let dt = decel_d / (0.5 * (v1 + vp));
            let c1 = vp;
            let c2 = -0.5 * accel;
            let d = (c1 + c2 * dt) * dt;
            out[cnt] = MasterSeg { s0: s_cur, s1: s_cur + d, dt, c1, c2, c3: 0.0 };
            cnt += 1;
        }
        if cnt > 0 {
            out[cnt - 1].s1 = dist;
        }
        return (out, cnt);
    }

    let mut eff_jerk = jerk;
    let d_min = scurve_ramp_dist(v0, v1, accel, eff_jerk);
    let vp: f64;

    if d_min > dist {
        // Tight boundary fallback: raise effective jerk smoothly toward trapezoidal
        // so `v0 -> v1` completes in `dist` without exceeding `accel`.
        let dv = m_fabs(v1 - v0);
        if dv <= 1.0e-12 || (v0 + v1) <= 0.0 {
            eff_jerk = 0.0;
        } else {
            let t_avail = (2.0 * dist) / (v0 + v1);
            let t_min_trap = dv / accel;
            if t_avail <= t_min_trap * (1.0 + 1.0e-12) {
                eff_jerk = 0.0;
            } else if t_avail >= 2.0 * t_min_trap {
                let tj = 0.5 * t_avail;
                eff_jerk = dv / (tj * tj);
            } else {
                let tj = t_avail - t_min_trap;
                eff_jerk = accel / tj;
            }
        }
        vp = v_hi;
    } else {
        let d_at_max =
            scurve_ramp_dist(v0, v_max, accel, eff_jerk) + scurve_ramp_dist(v_max, v1, accel, eff_jerk);
        if d_at_max <= dist {
            vp = v_max;
        } else {
            let mut lo = v_hi;
            let mut hi = v_max;
            let trap_guess = m_sqrt(m_max(0.0, 0.5 * (v0 * v0 + v1 * v1) + accel * dist));
            let mut guess = m_min(hi, m_max(lo, trap_guess));
            let tol_d = 1.0e-12 * m_max(1.0, dist);
            let tol_v = 1.0e-13 * m_max(1.0, v_max);
            for _ in 0..32 {
                let f = scurve_ramp_dist(v0, guess, accel, eff_jerk)
                    + scurve_ramp_dist(guess, v1, accel, eff_jerk)
                    - dist;
                let df = scurve_ramp_dist_deriv(v0, guess, accel, eff_jerk)
                    + scurve_ramp_dist_deriv(v1, guess, accel, eff_jerk);
                if m_fabs(f) <= tol_d {
                    lo = if f <= 0.0 {
                        guess
                    } else {
                        let back = if df > 0.0 {
                            m_max(tol_v, f / df)
                        } else {
                            tol_v
                        };
                        m_max(lo, guess - back)
                    };
                    break;
                }
                if f > 0.0 {
                    hi = guess;
                } else {
                    lo = guess;
                }
                if hi - lo <= tol_v {
                    break;
                }
                if df > 0.0 {
                    let step = f / df;
                    let cand = guess - step;
                    if m_fabs(step) <= tol_v {
                        lo = m_max(lo, m_min(hi, cand) - tol_v);
                        break;
                    }
                    guess = if cand > lo && cand < hi {
                        cand
                    } else {
                        0.5 * (lo + hi)
                    };
                } else {
                    guess = 0.5 * (lo + hi);
                }
            }
            vp = lo;
        }
    }

    // Build accel ramp, measure exact decel ramp, insert exact cruise gap, then append decel ramp.
    let mut cnt = 0usize;
    let mut s_acc = 0.0;
    append_double_s_ramp(&mut out, &mut cnt, &mut s_acc, v0, vp, accel, eff_jerk);

    let mut dec_tmp = [MasterSeg::default(); 7];
    let mut dec_cnt = 0usize;
    let mut s_dec = 0.0;
    append_double_s_ramp(&mut dec_tmp, &mut dec_cnt, &mut s_dec, vp, v1, accel, eff_jerk);

    let d_cruise = dist - s_acc - s_dec;
    let mut s_cur = s_acc;
    if d_cruise > 1.0e-13 && vp > 0.0 {
        let tc = d_cruise / vp;
        let d = vp * tc;
        out[cnt] = MasterSeg {
            s0: s_cur,
            s1: s_cur + d,
            dt: tc,
            c1: vp,
            c2: 0.0,
            c3: 0.0,
        };
        s_cur += d;
        cnt += 1;
    }

    for k in 0..dec_cnt {
        let mut ds = dec_tmp[k];
        let seg_d = ds.s1 - ds.s0;
        ds.s0 = s_cur;
        s_cur += seg_d;
        ds.s1 = s_cur;
        out[cnt] = ds;
        cnt += 1;
    }

    // Degenerate zero-ramp constant-speed move (`v0 == vp == v1 > 0` and `d_cruise <= 1e-13` ultra-tiny move)
    if cnt == 0 && vp > 0.0 {
        let tc = dist / vp;
        out[0] = MasterSeg {
            s0: 0.0,
            s1: dist,
            dt: tc,
            c1: vp,
            c2: 0.0,
            c3: 0.0,
        };
        cnt = 1;
    }

    if cnt > 0 {
        out[cnt - 1].s1 = dist;
    }
    (out, cnt)
}

/// Cursor tracking progress along `master[0..m_cnt]` while slicing across sub-moves.
#[derive(Clone, Copy, Debug, Default)]
pub struct MasterSliceCursor {
    pub seg_idx: usize,
    pub tau: f64,
}

/// Solve `ms.s0 + ms.eval_dist(tau) == s_target` for `tau in [tau_lo, ms.dt]`.
#[inline(always)]
fn solve_tau_at_dist(ms: &MasterSeg, tau_lo: f64, s_target: f64) -> f64 {
    let target_local = s_target - ms.s0;
    if target_local <= ms.eval_dist(tau_lo) {
        return tau_lo;
    }
    if target_local >= ms.eval_dist(ms.dt) {
        return ms.dt;
    }
    // Exact closed-form root for cruise (`c2 == 0, c3 == 0`) and constant-accel/decel (`c3 == 0`)
    // segments, avoiding sub-ULP Newton/bisection stalls when `target_local` is tens of mm.
    if ms.c3 == 0.0 {
        if ms.c2 == 0.0 {
            if ms.c1 > 0.0 {
                return m_min(ms.dt, m_max(tau_lo, target_local / ms.c1));
            }
            return tau_lo;
        }
        let disc = m_max(0.0, ms.c1 * ms.c1 + 4.0 * ms.c2 * target_local);
        let denom = ms.c1 + m_sqrt(disc);
        if denom > 0.0 {
            let tau = (2.0 * target_local) / denom;
            return m_min(ms.dt, m_max(tau_lo, tau));
        }
    }
    let tol_s = 1.0e-12 * m_max(1.0, target_local);
    let tol_t = 1.0e-14 * m_max(1.0, ms.dt);
    let mut lo = tau_lo;
    let mut hi = ms.dt;
    let d_lo = ms.eval_dist(lo);
    let d_hi = ms.eval_dist(hi);
    let mut tau = if d_hi > d_lo {
        lo + (hi - lo) * ((target_local - d_lo) / (d_hi - d_lo))
    } else {
        0.5 * (lo + hi)
    };
    for _ in 0..32 {
        let err = ms.eval_dist(tau) - target_local;
        if m_fabs(err) <= tol_s {
            return tau;
        }
        if err > 0.0 {
            hi = tau;
        } else {
            lo = tau;
        }
        if hi - lo <= tol_t {
            return 0.5 * (lo + hi);
        }
        let v = ms.eval_vel(tau);
        if v > 1.0e-12 {
            let step = err / v;
            let cand = tau - step;
            if m_fabs(step) <= tol_t {
                return m_min(hi, m_max(lo, cand));
            }
            tau = if cand > lo && cand < hi {
                cand
            } else {
                0.5 * (lo + hi)
            };
        } else {
            tau = 0.5 * (lo + hi);
        }
    }
    0.5 * (lo + hi)
}

/// Slice `[s_move_start, s_target]` out of `master[0..m_cnt]` for one sub-move
/// starting at `(sx, sy, sz, se)` with unit ratios `(rx, ry, rz, re)` and
/// `print_time`, emitting up to 7 `K2TrapqSeg`s for XYZ and (optionally) Extruder.
/// Returns `(xyz_segs, e_segs, seg_count, new_print_time)`.
#[allow(clippy::too_many_arguments)]
pub fn slice_master_for_submove(
    master: &[MasterSeg; 7],
    m_cnt: usize,
    cursor: &mut MasterSliceCursor,
    s_target: f64,
    is_last_submove: bool,
    mut print_time: f64,
    mut sx: f64,
    mut sy: f64,
    mut sz: f64,
    mut se: f64,
    rx: f64,
    ry: f64,
    rz: f64,
    re: f64,
    can_pa: f64,
    emit_e: bool,
) -> ([K2TrapqSeg; 7], [K2TrapqSeg; 7], usize, f64) {
    let mut xyz_out = [K2TrapqSeg::default(); 7];
    let mut e_out = [K2TrapqSeg::default(); 7];
    let mut out_cnt = 0usize;

    while cursor.seg_idx < m_cnt && out_cnt < 7 {
        let ms = &master[cursor.seg_idx];
        let consume_rest =
            (is_last_submove && cursor.seg_idx + 1 == m_cnt) || s_target >= ms.s1 - 1.0e-12;

        if consume_rest {
            let dt = ms.dt - cursor.tau;
            if dt > 1.0e-12 {
                let (c1, c2, c3) = ms.shift_at(cursor.tau);
                xyz_out[out_cnt] = K2TrapqSeg {
                    print_time,
                    move_t: dt,
                    c1,
                    c2,
                    c3,
                    start_x: sx,
                    start_y: sy,
                    start_z: sz,
                    axes_r_x: rx,
                    axes_r_y: ry,
                    axes_r_z: rz,
                };
                if emit_e {
                    e_out[out_cnt] = K2TrapqSeg {
                        print_time,
                        move_t: dt,
                        c1: c1 * re,
                        c2: c2 * re,
                        c3: c3 * re,
                        start_x: se,
                        start_y: 0.0,
                        start_z: 0.0,
                        axes_r_x: 1.0,
                        axes_r_y: can_pa,
                        axes_r_z: 0.0,
                    };
                }
                out_cnt += 1;
                print_time += dt;
                let d = if c3 == 0.0 {
                    (c1 + c2 * dt) * dt
                } else {
                    (c1 + (c2 + c3 * dt) * dt) * dt
                };
                sx += rx * d;
                sy += ry * d;
                sz += rz * d;
                se += re * d;
            }
            cursor.seg_idx += 1;
            cursor.tau = 0.0;
            if !is_last_submove && s_target <= ms.s1 + 1.0e-12 {
                break;
            }
        } else {
            let tau_next = solve_tau_at_dist(ms, cursor.tau, s_target);
            let dt = tau_next - cursor.tau;
            if dt > 1.0e-12 {
                let (c1, c2, c3) = ms.shift_at(cursor.tau);
                xyz_out[out_cnt] = K2TrapqSeg {
                    print_time,
                    move_t: dt,
                    c1,
                    c2,
                    c3,
                    start_x: sx,
                    start_y: sy,
                    start_z: sz,
                    axes_r_x: rx,
                    axes_r_y: ry,
                    axes_r_z: rz,
                };
                if emit_e {
                    e_out[out_cnt] = K2TrapqSeg {
                        print_time,
                        move_t: dt,
                        c1: c1 * re,
                        c2: c2 * re,
                        c3: c3 * re,
                        start_x: se,
                        start_y: 0.0,
                        start_z: 0.0,
                        axes_r_x: 1.0,
                        axes_r_y: can_pa,
                        axes_r_z: 0.0,
                    };
                }
                out_cnt += 1;
                print_time += dt;
            }
            cursor.tau = tau_next;
            break;
        }
    }

    (xyz_out, e_out, out_cnt, print_time)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_scurve_lookahead_v2_strictly_monotone_and_feasible() {
        for &(accel, jerk) in &[(5_000.0, 7_500_000.0), (12_000.0, 7_500_000.0), (30_000.0, 7_500_000.0)] {
            for &dist in &[1e-6, 0.001, 0.01, 0.14903, 0.5, 5.0, 50.0] {
                let mut prev_reach = 0.0_f64;
                for k in 0..=200 {
                    let v0 = (k as f64) * 0.25;
                    let base_v2 = v0 * v0;
                    let r_v2 = scurve_lookahead_v2(base_v2, dist, accel, jerk);
                    let raw_v2 = scurve_reachable_v2(base_v2, dist, accel, jerk);
                    assert!(
                        r_v2 <= raw_v2 + 1e-11 * raw_v2.max(1.0),
                        "not feasible: r={} > raw={} at v0={} dist={}",
                        r_v2,
                        raw_v2,
                        v0,
                        dist
                    );
                    if k > 0 {
                        assert!(
                            r_v2 + 1e-11 * prev_reach.max(1.0) >= prev_reach,
                            "non-monotone: r({})={} < prev={} at dist={} accel={}",
                            v0,
                            r_v2,
                            prev_reach,
                            dist,
                            accel
                        );
                    }
                    let d_used = scurve_ramp_dist(v0, r_v2.sqrt(), accel, jerk);
                    assert!(
                        d_used <= dist + 1e-11 * dist.max(1.0),
                        "d_used={} > dist={} at v0={}",
                        d_used,
                        dist,
                        v0
                    );
                    prev_reach = r_v2;
                }
            }
        }
    }

    #[test]
    fn test_scurve_reachable_v2_exact_inverse_across_both_regimes() {
        let accel = 20_000.0;
        let jerk = 5_000_000.0;
        for &v0 in &[0.0, 5.0, 40.0, 250.0] {
            for &dist in &[1e-5, 0.002, 0.05, 0.5, 2.0, 15.0, 80.0] {
                let v1_2 = scurve_reachable_v2(v0 * v0, dist, accel, jerk);
                let v1 = v1_2.sqrt();
                assert!(v1 >= v0);
                let d_back = scurve_ramp_dist(v0, v1, accel, jerk);
                // Accounting for IEEE-754 f64 quantization of `v1^2 = (v0 + dv)^2` when `v0 >> dv`
                let tol = 1e-12 * dist.max(1.0) + 1e-13 * v0 * v0;
                assert!(
                    (d_back - dist).abs() <= tol,
                    "v0={} dist={} -> v1={} d_back={} err={}",
                    v0,
                    dist,
                    v1,
                    d_back,
                    (d_back - dist).abs()
                );
            }
        }
    }

    #[test]
    fn test_7seg_master_scurve_c2_continuity_bounds_and_distance_conservation() {
        let configs = [
            // Full 7-segment cruise move
            (80.0, 10.0, 400.0, 25.0, 20_000.0, 5_000_000.0),
            // Short peak-limited triangular-accel move (no flat accel, no cruise)
            (0.35, 15.0, 500.0, 10.0, 20_000.0, 4_000_000.0),
            // Medium peak-limited trapezoidal-accel move (no cruise)
            (8.0, 0.0, 800.0, 0.0, 20_000.0, 7_500_000.0),
            // Pure acceleration ramp
            (6.4, 0.0, 300.0, 150.0, 20_000.0, 5_000_000.0),
            // Constant-velocity move
            (12.0, 180.0, 180.0, 180.0, 20_000.0, 5_000_000.0),
            // Tight boundary fallback where d_min(J) > dist but d_trap <= dist
            (1.01, 0.0, 200.0, 200.0, 20_000.0, 500_000.0),
        ];

        for &(dist, v0, vmax, v1, accel, jerk) in &configs {
            let (segs, n) = build_master_scurve(dist, v0, vmax, v1, accel, jerk);
            assert!(n >= 1 && n <= 7);

            let mut total_d = 0.0;
            // Entry velocity & zero initial acceleration (except tight trapezoidal fallback)
            assert!((segs[0].c1 - v0).abs() < 1e-9);
            for k in 0..n {
                let s = &segs[k];
                assert!(s.dt > 0.0);
                let d_k = s.eval_dist(s.dt);
                total_d += d_k;
                let a_start = 2.0 * s.c2;
                let a_end = 2.0 * s.c2 + 6.0 * s.c3 * s.dt;
                assert!(a_start.abs() <= accel * (1.0 + 1e-9));
                assert!(a_end.abs() <= accel * (1.0 + 1e-9));
                if k + 1 < n {
                    let v_end = s.eval_vel(s.dt);
                    let next = &segs[k + 1];
                    assert!(
                        (v_end - next.c1).abs() < 1e-9,
                        "vel jump at seg {}: {} vs {}",
                        k,
                        v_end,
                        next.c1
                    );
                    assert!(
                        (a_end - 2.0 * next.c2).abs() < 1e-7,
                        "acc jump at seg {}: {} vs {}",
                        k,
                        a_end,
                        2.0 * next.c2
                    );
                }
            }
            let v_final = segs[n - 1].eval_vel(segs[n - 1].dt);
            assert!((v_final - v1).abs() < 1e-8, "v_final={} vs v1={}", v_final, v1);
            assert!(
                (total_d - dist).abs() < 1e-11,
                "total_d={} vs dist={} (diff={})",
                total_d,
                dist,
                (total_d - dist).abs()
            );
        }
    }

    #[test]
    fn test_slicing_master_scurve_across_20_mesh_splits_preserves_exact_trajectory() {
        let total_dist = 100.0;
        let (master, m_cnt) =
            build_master_scurve(total_dist, 10.0, 350.0, 15.0, 20_000.0, 7_500_000.0);
        assert_eq!(m_cnt, 7);
        let master_total_t: f64 = master[..m_cnt].iter().map(|s| s.dt).sum();

        let mut cursor = MasterSliceCursor::default();
        let mut pt = 1.0;
        let mut cum_s = 0.0;
        let mut total_emitted_segs = 0usize;
        let mut total_sliced_d = 0.0;
        let mut prev_v_end: Option<f64> = None;
        let mut prev_a_end: Option<f64> = None;

        for idx in 0..20 {
            let sub_d = 5.0;
            cum_s += sub_d;
            let sx = idx as f64 * 5.0;
            let (xyz, e_segs, cnt, next_pt) = slice_master_for_submove(
                &master,
                m_cnt,
                &mut cursor,
                cum_s,
                idx == 19,
                pt,
                sx,
                20.0,
                0.2 + 0.001 * (idx as f64),
                sx * 0.04,
                1.0,
                0.0,
                0.0,
                0.04,
                1.0,
                true,
            );
            assert!(cnt >= 1);
            total_emitted_segs += cnt;
            let mut sub_sum = 0.0;
            for k in 0..cnt {
                let seg = &xyz[k];
                let eseg = &e_segs[k];
                assert_eq!(seg.print_time, eseg.print_time);
                assert_eq!(seg.move_t, eseg.move_t);
                if let Some(pv) = prev_v_end {
                    assert!((seg.c1 - pv).abs() < 1e-9);
                }
                if let Some(pa) = prev_a_end {
                    assert!((2.0 * seg.c2 - pa).abs() < 1e-7);
                }
                let dt = seg.move_t;
                let d = (seg.c1 + (seg.c2 + seg.c3 * dt) * dt) * dt;
                sub_sum += d;
                prev_v_end = Some(seg.c1 + (2.0 * seg.c2 + 3.0 * seg.c3 * dt) * dt);
                prev_a_end = Some(2.0 * seg.c2 + 6.0 * seg.c3 * dt);
            }
            assert!((sub_sum - sub_d).abs() < 1e-11);
            total_sliced_d += sub_sum;
            pt = next_pt;
        }

        // Only 20 + 6 = 26 segments total (instead of 20 * 7 = 140!)
        assert!(total_emitted_segs <= 28, "total_emitted_segs={}", total_emitted_segs);
        assert!((total_sliced_d - total_dist).abs() < 1e-10);
        assert!(((pt - 1.0) - master_total_t).abs() < 1e-11);
    }

    #[test]
    fn test_slicing_low_accel_long_mesh_splits_and_cubic_splits_zero_discontinuity() {
        // Exact K2 Plus Layer-1 travel geometry (`Body1_PLA_2m59s.gcode`: ACCEL=500, SCV=9,
        // jerk=7_500_000, 7 bed_mesh splits over 191.266 mm). Previously `solve_tau_at_dist`
        // stalled on a sub-ULP `1e-15` tolerance at the 25 mm split, leaving a 0.178 mm jump
        // that tripped `stepcompress` with `Invalid sequence` under Input Shaper.
        let splits = [25.0, 15.0, 20.0, 25.0, 35.0, 55.0, 16.266];
        let total_dist: f64 = splits.iter().sum();
        let (master, m_cnt) =
            build_master_scurve(total_dist, 7.075, 500.0, 9.0, 500.0, 7_500_000.0);
        assert!(m_cnt >= 4 && m_cnt <= 7);

        // Triangular profile (peak ~309.5 mm/s < 500 mm/s) must NOT emit a spurious cruise gap
        // from an unconverged `build_master_scurve` Newton loop.
        for seg in &master[..m_cnt] {
            if seg.c2 == 0.0 && seg.c3 == 0.0 {
                assert!(
                    seg.dt < 1e-9,
                    "unexpected spurious cruise segment dt={} on triangular move",
                    seg.dt
                );
            }
        }

        let mut cursor = MasterSliceCursor::default();
        let mut pt = 7.342603;
        let mut cum_s = 0.0;
        let mut pos_x = 160.0;
        let mut pos_y = -1.0;
        let rx = -0.2220102;
        let ry = 0.9750443;

        for (idx, &sub_d) in splits.iter().enumerate() {
            cum_s += sub_d;
            let expected_end_x = pos_x + rx * sub_d;
            let expected_end_y = pos_y + ry * sub_d;
            let (xyz, _, cnt, next_pt) = slice_master_for_submove(
                &master,
                m_cnt,
                &mut cursor,
                cum_s,
                idx + 1 == splits.len(),
                pt,
                pos_x,
                pos_y,
                0.855,
                0.0,
                rx,
                ry,
                0.0,
                0.0,
                0.0,
                false,
            );
            assert!(cnt >= 1);
            let mut sub_sum = 0.0;
            for k in 0..cnt {
                let s = &xyz[k];
                let dt = s.move_t;
                sub_sum += (s.c1 + (s.c2 + s.c3 * dt) * dt) * dt;
            }
            assert!(
                (sub_sum - sub_d).abs() < 1e-10,
                "split {idx}: emitted dist {sub_sum} != expected {sub_d} (err={})",
                sub_sum - sub_d
            );
            let last = &xyz[cnt - 1];
            let dt = last.move_t;
            let d_last = (last.c1 + (last.c2 + last.c3 * dt) * dt) * dt;
            let actual_end_x = last.start_x + last.axes_r_x * d_last;
            let actual_end_y = last.start_y + last.axes_r_y * d_last;
            assert!(
                (actual_end_x - expected_end_x).abs() < 1e-9
                    && (actual_end_y - expected_end_y).abs() < 1e-9,
                "split {idx}: seam discontinuity ({actual_end_x},{actual_end_y}) vs ({expected_end_x},{expected_end_y})"
            );
            pos_x = expected_end_x;
            pos_y = expected_end_y;
            pt = next_pt;
        }

        // Also stress cubic jerk-ramp slicing (`c3 != 0`) across large `target_local` values
        // where `1 ULP` of `s_target` exceeds `1e-15`.
        let (cubic_master, cm_cnt) =
            build_master_scurve(60.0, 5.0, 300.0, 5.0, 10_000.0, 100_000.0);
        assert!(cm_cnt >= 4);
        let mut c_cursor = MasterSliceCursor::default();
        let mut c_pt = 0.0;
        let mut c_cum = 0.0;
        for idx in 0..24 {
            let sub_d = 2.5;
            c_cum += sub_d;
            let (xyz, _, cnt, next_pt) = slice_master_for_submove(
                &cubic_master,
                cm_cnt,
                &mut c_cursor,
                c_cum,
                idx == 23,
                c_pt,
                idx as f64 * sub_d,
                0.0,
                0.0,
                0.0,
                1.0,
                0.0,
                0.0,
                0.0,
                0.0,
                false,
            );
            let sub_sum: f64 = xyz[..cnt]
                .iter()
                .map(|s| {
                    let dt = s.move_t;
                    (s.c1 + (s.c2 + s.c3 * dt) * dt) * dt
                })
                .sum();
            assert!(
                (sub_sum - sub_d).abs() < 1e-10,
                "cubic split {idx}: emitted {sub_sum} vs {sub_d}"
            );
            c_pt = next_pt;
        }
    }

    #[test]
    fn test_scurve_zero_jerk_tight_boundary_and_degenerate_cases() {
        // Degenerate zero-distance / zero-accel / zero-velocity returns 0 segments
        assert_eq!(build_master_scurve(0.0, 0.0, 100.0, 0.0, 5000.0, 50000.0).1, 0);
        assert_eq!(build_master_scurve(10.0, 0.0, 100.0, 0.0, 0.0, 50000.0).1, 0);
        assert_eq!(build_master_scurve(10.0, 0.0, 0.0, 0.0, 5000.0, 50000.0).1, 0);

        // Pure trapezoidal fallback (`jerk == 0.0`) with accel + cruise + decel
        let (trap, t_cnt) = build_master_scurve(50.0, 10.0, 200.0, 20.0, 5000.0, 0.0);
        assert_eq!(t_cnt, 3);
        let d_sum: f64 = trap[..t_cnt].iter().map(|s| s.s1 - s.s0).sum();
        assert!((d_sum - 50.0).abs() < 1e-9);
        assert!((trap[t_cnt - 1].s1 - 50.0).abs() < 1e-12);
        for s in &trap[..t_cnt] {
            assert_eq!(s.c3, 0.0);
        }

        // Tight boundary fallback (`d_min > dist`): test all 3 effective-jerk regimes:
        // 1) t_avail <= t_min_trap (falls back to trapezoidal ramp)
        let (tb1, n1) = build_master_scurve(0.5, 0.0, 100.0, 100.0, 10_000.0, 20_000.0);
        assert!(n1 >= 1);
        assert!((tb1[n1 - 1].s1 - 0.5).abs() < 1e-9);

        // 2) t_min_trap < t_avail < 2*t_min_trap (clamped accel + raised jerk)
        // v0=0, v1=100, a=5000 -> t_min_trap=0.02s; need t_avail=0.03s -> dist = 0.5*(100)*0.03 = 1.5
        // With low jerk=10000, d_min > 1.5 -> triggers `eff_jerk = accel / tj`
        let (tb2, n2) = build_master_scurve(1.5, 0.0, 100.0, 100.0, 5000.0, 10_000.0);
        assert!(n2 >= 1);
        assert!((tb2[n2 - 1].s1 - 1.5).abs() < 1e-9);

        // 3) t_avail >= 2*t_min_trap (triangular accel profile with raised jerk)
        // t_avail = 0.05s -> dist = 2.5, with very low jerk=1000 -> triggers `eff_jerk = dv / tj^2`
        let (tb3, n3) = build_master_scurve(2.5, 0.0, 100.0, 100.0, 5000.0, 1_000.0);
        assert!(n3 >= 1);
        assert!((tb3[n3 - 1].s1 - 2.5).abs() < 1e-9);

        // Ultra-tiny constant-speed degenerate move (`d_cruise <= 1e-13`)
        let (tiny, nt) = build_master_scurve(1.0e-14, 50.0, 50.0, 50.0, 5000.0, 50_000.0);
        assert_eq!(nt, 1);
        assert!((tiny[0].s1 - 1.0e-14).abs() < 1e-24);
        assert!((tiny[0].c1 - 50.0).abs() < 1e-12);
    }
}
