//! Core `#![no_std]` 2-phase FOC control laws (`28.571 kHz` inner / `7.143 kHz` outer):
//! - 2-phase orthogonal Park / Inverse Park & `TIM1` 4-PWM dual H-bridge modulation
//! - `144 MHz` (`6.94 ns`) step-edge `\alpha-\beta-\gamma` PLL observer (`StepEdgePll`)
//! - Gao-parameterized Linear Extended State Observer (`LesoObserver`: `\hat{z}_1, \hat{z}_2, \hat{z}_3`)
//! - `24 V` 2-phase voltage-ellipse & negative-`i_d` field-weakening (`FWC`) torque-speed solver
//! - Torque-clamped `PB3` stall homing / cutter actuation, `zazen` idle mode, and 2x2 extruder
//!   torque (`iq_e` / `z3_e`) x `800 Hz` HX711 nozzle load-cell rheology/fault classifier.

use core::f32::consts::TAU;

use crate::board::{
    BoardSpec, INNER_LOOP_DT_S, MCU_SYSCLK_HZ, OUTER_LOOP_DECIMATION, OUTER_LOOP_DT_S,
    STEPPER_POLE_PAIRS, STEP_PULSES_PER_REV, TIM1_PWM_ARR,
};
use crate::math::{
    abs_f32, clamp_f32, copysign_f32, fmadd_f32, fmsub_f32, hypot_f32, max_f32, min_f32,
    sin_cos_f32, sqrt_f32, wrap_angle_2pi_f32, wrap_angle_pi_f32,
};
use crate::trace_proto::{TraceRing512, TraceSample8};

/// 2-phase orthogonal Park transform (`i_\alpha = i_a`, `i_\beta = i_b` -> `(i_d, i_q)`).
#[inline(always)]
pub fn park_2phase(ia: f32, ib: f32, sin_e: f32, cos_e: f32) -> (f32, f32) {
    let id = fmadd_f32(ia, cos_e, ib * sin_e);
    let iq = fmsub_f32(ib, cos_e, ia * sin_e);
    (id, iq)
}

/// 2-phase orthogonal Inverse Park transform (`(v_d, v_q)` -> `(v_a, v_b)`).
#[inline(always)]
pub fn inv_park_2phase(vd: f32, vq: f32, sin_e: f32, cos_e: f32) -> (f32, f32) {
    let va = fmsub_f32(vd, cos_e, vq * sin_e);
    let vb = fmadd_f32(vd, sin_e, vq * cos_e);
    (va, vb)
}

/// Clamp `(v_d, v_q)` onto the circular `24 V` dual-H-bridge voltage disk (`|V| <= v_max`),
/// returning `(vd_clamped, vq_clamped, utilization_ratio)`.
#[inline]
pub fn clamp_voltage_disk(vd: f32, vq: f32, v_max: f32) -> (f32, f32, f32) {
    let vmax_clean = max_f32(v_max, 0.5);
    let mag = hypot_f32(vd, vq);
    let util = mag / vmax_clean;
    if mag > vmax_clean {
        let s = vmax_clean / mag;
        (vd * s, vq * s, util)
    } else {
        (vd, vq, util)
    }
}

/// Neutral `TIM1_CH1..4` duties (`[2520, 2520, 2520, 2520]` = low-side slow-decay recirculation).
pub const NEUTRAL_DUTIES_4PWM: [u16; 4] = [TIM1_PWM_ARR; 4];

/// Convert phase voltages `(v_a, v_b)` across `vbus_v` into `TIM1_CH1..4` (`PA8..PA11`)
/// center-aligned compare registers `[ccr1_a_pos, ccr2_a_neg, ccr3_b_pos, ccr4_b_neg]` (`0..=arr`),
/// using stock `mot0_023`/`mot0_022` (`0x08b2e`) unipolar slow-decay clamping `[arr, arr - |d|]`
/// so `CNT = 0` valley holds `(1, 1)` across the full low-side shunt ADC sampling window with
/// zero `(0, 0)` High-Z coast crossover distortion.
#[inline]
pub fn modulate_4pwm_duties(va: f32, vb: f32, vbus_v: f32, arr: u16) -> [u16; 4] {
    let vbus = max_f32(vbus_v, 1.0);
    let arr_f = arr as f32;
    let to_u16 = |x: f32| -> u16 { clamp_f32(x + 0.5, 0.0, arr_f) as u16 };
    let leg = |v: f32| -> (u16, u16) {
        if !v.is_finite() {
            return (arr, arr);
        }
        let d = clamp_f32((v / vbus) * arr_f, -0.98 * arr_f, 0.98 * arr_f);
        if d >= 0.0 {
            (arr, to_u16(arr_f - d))
        } else {
            (to_u16(arr_f + d), arr)
        }
    };
    let (c1, c2) = leg(va);
    let (c3, c4) = leg(vb);
    [c1, c2, c3, c4]
}

/// Reconstruct ideal terminal phase voltages `(v_a, v_b)` applied by `[ccr1..ccr4]` across `vbus_v`.
#[inline]
pub fn duties_4pwm_to_phase_voltages(ccr: [u16; 4], vbus_v: f32, arr: u16) -> (f32, f32) {
    duties_4pwm_to_phase_voltages_with_deadtime(ccr, vbus_v, arr, 0)
}

/// Reconstruct terminal phase voltages `(v_a, v_b)` accounting for physical `24 V` H-bridge
/// shoot-through deadtime (`deadtime_counts` timer ticks out of `arr`). Sub-deadtime PWM pulses
/// (`|ccr_pos - ccr_neg| <= deadtime_counts`) produce `0.0 V`, matching real power-stage blanking!
#[inline]
pub fn duties_4pwm_to_phase_voltages_with_deadtime(
    ccr: [u16; 4],
    vbus_v: f32,
    arr: u16,
    deadtime_counts: u16,
) -> (f32, f32) {
    let inv_arr = 1.0 / max_f32(arr as f32, 1.0);
    let dt = deadtime_counts as i32;
    let leg_v = |pos: u16, neg: u16| -> f32 {
        let diff = (pos as i32) - (neg as i32);
        let eff = if diff > 0 {
            (diff - dt).max(0)
        } else if diff < 0 {
            (diff + dt).min(0)
        } else {
            0
        };
        (eff as f32) * inv_arr * vbus_v
    };
    (leg_v(ccr[0], ccr[1]), leg_v(ccr[2], ccr[3]))
}

/// Compute maximum steady-state + transient torque current `i_{q,max}(\omega_m, V_{bus})` (`>= 0 A`)
/// and optimal negative-`i_d` field-weakening current `i_{d,opt} <= 0 A` under the 2-phase
/// voltage ellipse `(R*id - we*L*iq)^2 + (R*iq + we*L*id + Ke*wm)^2 <= V_max^2` and `id^2 + iq^2 <= I_max^2`.
pub fn max_iq_and_opt_id_at_speed(
    spec: &BoardSpec,
    omega_mech_rad_s: f32,
    vbus_v: f32,
    v_headroom_ratio: f32,
) -> (f32, f32) {
    let wm = abs_f32(omega_mech_rad_s);
    let we = (STEPPER_POLE_PAIRS as f32) * wm;
    let r = spec.effective_loop_r_ohm();
    let l = spec.l_phase_h;
    let wl = we * l;
    let z2 = r * r + wl * wl;
    let vmax = max_f32(vbus_v * clamp_f32(v_headroom_ratio, 0.50, 0.98), 1.0);
    let bemf = spec.ke_v_s_rad * wm;

    let i_lim = if spec.fwc_enabled {
        spec.i_peak_limit_a
    } else {
        spec.i_cont_limit_a
    };

    // Helper: check whether `(id, iq)` satisfies `Vd^2 + Vq^2 <= vmax^2`
    let v2_of = |id: f32, iq: f32| -> f32 {
        let vd = r * id - wl * iq;
        let vq = r * iq + wl * id + bemf;
        vd * vd + vq * vq
    };

    // 1. Below base speed or when `id = 0` already achieves `i_cont_limit_a`:
    let iq_nom = spec.i_cont_limit_a;
    if v2_of(0.0, iq_nom) <= vmax * vmax {
        return (iq_nom, 0.0);
    }

    // 2. Without FWC (`id = 0`), solve `(r*iq + bemf)^2 + (wl*iq)^2 = vmax^2`:
    //    `z2 * iq^2 + 2*r*bemf*iq + (bemf^2 - vmax^2) <= 0`
    if !spec.fwc_enabled || wm <= spec.fwc_wm_base_rad_s * 0.75 {
        let b_half = r * bemf;
        let c = bemf * bemf - vmax * vmax;
        let disc = b_half * b_half - z2 * c;
        if disc <= 0.0 {
            return (0.0, 0.0);
        }
        let iq = clamp_f32((sqrt_f32(disc) - b_half) / z2, 0.0, iq_nom);
        return (iq, 0.0);
    }

    // 3. With negative-`i_d` FWC: voltage-ellipse center in `(id, iq)` rotor coordinates is
    //    `(id_c, iq_c) = (-wl * bemf / z2, -r * bemf / z2)` with circular radius `R_i = vmax / sqrt(z2)`!
    //    Notice how clean 2-phase isotropic (`Ld == Lq == L`) geometry is: `(Vd^2 + Vq^2) / z2` is an
    //    EXACT circle of radius `R_i = vmax / sqrt(z2)` centered at `(id_c, iq_c)`!
    let z = sqrt_f32(z2);
    let r_volt = vmax / z;
    let id_c = -wl * bemf / z2;
    let iq_c = -r * bemf / z2;

    // We want to maximize `iq >= 0` subject to:
    //   Circle 1 (Current limit): `id^2 + iq^2 <= i_lim^2`, `id in [-i_lim, 0]`
    //   Circle 2 (Voltage disk):  `(id - id_c)^2 + (iq - iq_c)^2 <= r_volt^2`
    // Unconstrained peak of Circle 2 in `id <= 0` is at `id = clamp(id_c, -i_lim, 0)`:
    let id_uncon = clamp_f32(id_c, -i_lim, 0.0);
    let dy2 = r_volt * r_volt - (id_uncon - id_c) * (id_uncon - id_c);
    if dy2 <= 0.0 {
        return (0.0, id_uncon);
    }
    let iq_at_id_c = iq_c + sqrt_f32(dy2);
    if iq_at_id_c <= 0.0 {
        return (0.0, id_uncon);
    }
    if id_uncon * id_uncon + iq_at_id_c * iq_at_id_c <= i_lim * i_lim {
        return (min_f32(iq_at_id_c, spec.i_cont_limit_a), id_uncon);
    }

    // Otherwise the optimum lies on the intersection of Circle 1 (`id^2 + iq^2 = i_lim^2`) and Circle 2!
    let d_c = hypot_f32(id_c, iq_c); // `= bemf / z`
    if d_c < 1.0e-5 {
        return (min_f32(i_lim, spec.i_cont_limit_a), 0.0);
    }
    if d_c > i_lim + r_volt {
        return (0.0, -i_lim);
    }
    if i_lim + d_c <= r_volt {
        return (min_f32(i_lim, spec.i_cont_limit_a), 0.0);
    }
    let a = (i_lim * i_lim - r_volt * r_volt + d_c * d_c) / (2.0 * d_c);
    let h2 = max_f32(0.0, i_lim * i_lim - a * a);
    let h = sqrt_f32(h2);
    let ux = id_c / d_c;
    let uy = iq_c / d_c;
    // Two intersection points `(a*ux -+ h*uy, a*uy +- h*ux)`; pick the one with larger `iq` (`id <= 0`)
    let id1 = a * ux - h * uy;
    let iq1 = a * uy + h * ux;
    let id2 = a * ux + h * uy;
    let iq2 = a * uy - h * ux;
    let (best_iq, best_id) = if iq1 >= iq2 { (iq1, id1) } else { (iq2, id2) };
    (
        clamp_f32(best_iq, 0.0, spec.i_cont_limit_a),
        clamp_f32(best_id, -i_lim, 0.0),
    )
}

/// Compute `i_{d,ref} <= 0` and clamped `i_{q,ref}` for a specific requested torque current `iq_req`
/// at shaft speed `omega_mech_rad_s` on `vbus_v`.
///
/// Above `spec.fwc_wm_base_rad_s` (`120.0 rad/s` on `023`), blends speed-scheduled negative-`i_d`
/// field weakening (`-0.012 A/(rad/s)` -> `-0.217 A` at `138.1 rad/s`, matching live K2 Plus (`F008`)
/// telemetry `-0.213 A` @ `138.1 rad/s`!) with voltage-ellipse saturation protection at `0.76 * Vbus`
/// (accounting for `TIM1` center-aligned dual-ADC current-sampling window + `250 ns` deadtime).
pub fn solve_fwc_current_ref(
    spec: &BoardSpec,
    omega_mech_rad_s: f32,
    iq_req_a: f32,
    vbus_v: f32,
) -> (f32, f32) {
    let wm = abs_f32(omega_mech_rad_s);
    let (iq_max, id_at_max) = max_iq_and_opt_id_at_speed(spec, wm, vbus_v, 0.76);
    let iq_clamped = clamp_f32(iq_req_a, -iq_max, iq_max);
    // Match `max_iq_and_opt_id_at_speed`'s `0.75 * fwc_wm_base_rad_s` floor (`90 rad/s` on `023`)
    // so voltage-ellipse protection (`id_volt`) prevents `100%` voltage clipping during `800 mm/s`
    // acceleration between `90..120 rad/s`, while speed-scheduled `id_sched` still begins at `120 rad/s`.
    if !spec.fwc_enabled || wm <= spec.fwc_wm_base_rad_s * 0.75 {
        return (0.0, iq_clamped);
    }
    let id_sched = -0.012 * max_f32(0.0, wm - spec.fwc_wm_base_rad_s);
    let we = (STEPPER_POLE_PAIRS as f32) * wm;
    let r = spec.effective_loop_r_ohm();
    let wl = we * spec.l_phase_h;
    let vmax = max_f32(vbus_v * 0.76, 1.0);
    let bemf = spec.ke_v_s_rad * wm;
    let iq_abs = abs_f32(iq_clamped);
    let v_no_fwc = hypot_f32(-wl * iq_abs, r * iq_abs + bemf);
    let id_volt = if v_no_fwc > vmax {
        -(v_no_fwc - vmax) / max_f32(wl, 0.05)
    } else {
        0.0
    };
    let id_lim = max_f32(abs_f32(id_at_max), 2.2);
    let id_ref = clamp_f32(min_f32(id_sched, id_volt), -id_lim, 0.0);
    (id_ref, iq_clamped)
}

/// CoreXY Diamond + `24 V` FOC Voltage-Ellipse Kinematic Ceiling (`mm/s^2`) for `k2fast` lookahead!
///
/// Given a move unit direction `(rx, ry)`, requested XY speed `v_xy_mm_s`, supply voltage `vbus_v`,
/// effective moving gantry/carriage mass `eff_mass_kg`, and optional orthogonal diamond thrust boost
/// `orth_boost_max` (`1.0 ..= 1.4142`), returns `(max_safe_v_xy_mm_s, max_safe_accel_xy_mm_s2)`:
/// - Along orthogonal `0°`/`90°` moves (`|rx + ry| == 1` and `|rx - ry| == 1`), Motors A and B share
///   belt load equally (`c_dom = 1.0`), unlocking up to `orth_boost_max * base_accel`.
/// - Along `45°` diagonals (`c_dom = sqrt(2)`), a single motor carries full belt speed `\sqrt{2} * v_{xy}`
///   and belt thrust, tapering acceleration smoothly at `500-800 mm/s` before hitting the `24 V` voltage ellipse!
pub fn corexy_voltage_ellipse_limits(
    spec: &BoardSpec,
    rx: f32,
    ry: f32,
    req_v_xy_mm_s: f32,
    base_accel_mm_s2: f32,
    vbus_v: f32,
    eff_mass_kg: f32,
    orth_boost_max: f32,
    v_headroom_ratio: f32,
) -> (f32, f32) {
    let xy_norm = hypot_f32(rx, ry);
    if xy_norm < 1.0e-4 {
        return (req_v_xy_mm_s, base_accel_mm_s2);
    }
    let ux = rx / xy_norm;
    let uy = ry / xy_norm;
    // CoreXY motor belt projections (`\Delta A = \Delta X - \Delta Y`, `\Delta B = -(\Delta X + \Delta Y)`):
    // Note: in `1:1` CoreXY, `|\Delta A| = |\Delta X - \Delta Y|` and `|\Delta B| = |\Delta X + \Delta Y|`,
    // so for unit Cartesian displacement `(ux, uy)`, `c_dom = max(|ux + uy|, |ux - uy|) in [1.0, sqrt(2)]`!
    let c_dom = max_f32(abs_f32(ux + uy), abs_f32(ux - uy)); // 1.0 on X/Y, 1.4142135 on 45-deg diagonal
    let r_pulley_m = (spec.pulley_mm_per_rev * 1.0e-3) / TAU; // 0.0063662 m for 20T GT2

    // 1. Directional CoreXY diamond acceleration ceiling before voltage taper:
    //    `base_accel_mm_s2` is calibrated for worst-case `45°` diagonal (`c_dom = sqrt(2)`).
    //    On pure X/Y (`c_dom = 1.0`), `sqrt(2) / c_dom = 1.4142`, clamped by `orth_boost_max`.
    let boost = clamp_f32(1.414_213_5 / max_f32(c_dom, 1.0), 1.0, clamp_f32(orth_boost_max, 1.0, 1.414_213_5));
    let diamond_accel = base_accel_mm_s2 * boost;

    // 2. Find zero-margin no-load motor speed ceiling (`iq_avail >= drag_iq_min`) via fast binary search
    //    only if `req_v_xy_mm_s` is high enough that `wm_dom > 110 rad/s`:
    // Effective ADC-windowed + deadtime-compensated linear 2-phase circular voltage headroom
    let eff_headroom = clamp_f32(v_headroom_ratio, 0.50, 0.78);
    let drag_iq = (spec.coulomb_friction_nm / max_f32(spec.ke_v_s_rad, 0.01)) + 0.18;
    let mut safe_v_xy = req_v_xy_mm_s;
    let wm_req = (req_v_xy_mm_s * 1.0e-3 * c_dom) / r_pulley_m;
    let (mut iq_avail, _) = max_iq_and_opt_id_at_speed(spec, wm_req, vbus_v, eff_headroom);

    if iq_avail < drag_iq + 0.35 {
        let mut lo = 50.0_f32;
        let mut hi = req_v_xy_mm_s;
        for _ in 0..12 {
            let mid = 0.5 * (lo + hi);
            let wm_mid = (mid * 1.0e-3 * c_dom) / r_pulley_m;
            let (iq_m, _) = max_iq_and_opt_id_at_speed(spec, wm_mid, vbus_v, eff_headroom);
            if iq_m >= drag_iq + 0.45 {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        safe_v_xy = lo;
        let wm_safe = (safe_v_xy * 1.0e-3 * c_dom) / r_pulley_m;
        iq_avail = max_iq_and_opt_id_at_speed(spec, wm_safe, vbus_v, eff_headroom).0;
    }

    // 3. Available net electromagnetic torque -> Cartesian XY acceleration limit (`mm/s^2`):
    //    Dominant motor belt force `F_belt = tau_net / r_pulley`, and along direction `(ux, uy)`:
    //    `m_eff * a_xy * (c_dom / 2) <= F_belt` (since `F_x = F_A - F_B`, `F_y = -F_A - F_B`:
    //    on pure X `F_A = +F, F_B = -F -> F_x = 2F` (`2 / c_dom = 2.0`), on 45-deg diagonal
    //    `F_B = -F, F_A = 0 -> |F_diag| = sqrt(2)*F` (`2 / c_dom = sqrt(2)`)!).
    let wm_eff = (safe_v_xy * 1.0e-3 * c_dom) / r_pulley_m;
    let net_torque_nm = max_f32(
        0.0,
        spec.ke_v_s_rad * iq_avail
            - spec.coulomb_friction_nm
            - spec.viscous_damping_nm_s_rad * wm_eff,
    );
    let rotor_equiv_mass_kg = spec.rotor_inertia_kg_m2 / (r_pulley_m * r_pulley_m);
    let total_mass_kg = max_f32(eff_mass_kg, 0.15) + c_dom * rotor_equiv_mass_kg;
    let f_belt_n = net_torque_nm / r_pulley_m;
    let f_xy_max_n = f_belt_n * (2.0 / max_f32(c_dom, 1.0));
    let phys_accel_mm_s2 = max_f32(500.0, (f_xy_max_n / total_mass_kg) * 1000.0);

    // Project onto XY portion of the move (`xy_norm` <= 1 when Z moves simultaneously)
    let safe_accel = min_f32(diamond_accel, phys_accel_mm_s2 / xy_norm);
    (safe_v_xy / xy_norm, safe_accel)
}

/// `144 MHz` (`6.94 ns`) Step-Edge `\alpha-\beta-\gamma` Phase-Locked Observer (`StepEdgePll`).
///
/// Reconstructs smooth continuous `(\hat{\theta}_{ref}, \hat{\omega}_{ref}, \hat{\alpha}_{ref})`
/// directly from `TIM3` step pulses and `144 MHz` edge timestamps, eliminating the phase lag and
/// `12.5 µm` step-quantization ripple of stock `7.143 kHz` `TIM3->CNT` finite differencing!
/// Normalize `(turns, rad)` so `rad` remains inside `[0.0, TAU)`, carrying whole revolutions into `turns`.
#[inline]
fn normalize_turns_rad(mut turns: i32, mut rad: f32) -> (i32, f32) {
    if !rad.is_finite() {
        return (turns, 0.0);
    }
    if rad >= TAU || rad < -TAU {
        let k = (rad * (1.0 / TAU)) as i32;
        turns = turns.saturating_add(k);
        rad -= (k as f32) * TAU;
    }
    while rad >= TAU {
        rad -= TAU;
        turns = turns.saturating_add(1);
    }
    while rad < 0.0 {
        rad += TAU;
        turns = turns.saturating_sub(1);
    }
    (turns, rad)
}

/// Signed unwrapped difference `(a_turns, a_rad) - (b_turns, b_rad)` computing integer turn
/// subtraction before `f32` conversion so tracking error preserves full `24`-bit `f32` mantissa
/// precision even at `200,000,000+` cumulative steps.
#[inline]
fn diff_turns_rad(a_turns: i32, a_rad: f32, b_turns: i32, b_rad: f32) -> f32 {
    let dt = a_turns.saturating_sub(b_turns);
    (dt as f32) * TAU + (a_rad - b_rad)
}

#[derive(Debug, Clone, Copy)]
pub struct StepEdgePll {
    pub theta_turns: i32,
    pub theta_hat_rad: f32,
    pub omega_hat_rad_s: f32,
    pub alpha_hat_rad_s2: f32,
    last_step_total: i64,
    last_edge_cycles: u32,
    has_prev_edge: bool,
    idle_time_s: f32,
    bw_rad_s: f32,
    /// 4-tick (`560 µs` exact `TIM1` crystal period) cumulative `TIM3` step history for zero-jitter
    /// polled velocity fusion when hardware edge capture timestamps are unavailable (`None`).
    step_hist: [i64; 4],
    step_hist_idx: u8,
}

impl StepEdgePll {
    pub const fn new_const(bandwidth_rad_s: f32) -> Self {
        Self {
            theta_turns: 0,
            theta_hat_rad: 0.0,
            omega_hat_rad_s: 0.0,
            alpha_hat_rad_s2: 0.0,
            last_step_total: 0,
            last_edge_cycles: 0,
            has_prev_edge: false,
            idle_time_s: 0.0,
            bw_rad_s: bandwidth_rad_s,
            step_hist: [0; 4],
            step_hist_idx: 0,
        }
    }

    pub fn new(bandwidth_rad_s: f32) -> Self {
        Self {
            theta_turns: 0,
            theta_hat_rad: 0.0,
            omega_hat_rad_s: 0.0,
            alpha_hat_rad_s2: 0.0,
            last_step_total: 0,
            last_edge_cycles: 0,
            has_prev_edge: false,
            idle_time_s: 0.0,
            bw_rad_s: clamp_f32(bandwidth_rad_s, 150.0, 2500.0),
            step_hist: [0; 4],
            step_hist_idx: 0,
        }
    }

    pub fn reset(&mut self, initial_theta_rad: f32, step_total: i64, now_cycles: u32) {
        self.theta_turns = step_total.div_euclid(STEP_PULSES_PER_REV as i64) as i32;
        self.theta_hat_rad = wrap_angle_2pi_f32(initial_theta_rad);
        self.omega_hat_rad_s = 0.0;
        self.alpha_hat_rad_s2 = 0.0;
        self.last_step_total = step_total;
        self.last_edge_cycles = now_cycles;
        self.has_prev_edge = false;
        self.idle_time_s = 0.0;
        self.step_hist = [step_total; 4];
        self.step_hist_idx = 0;
    }

    /// Update at `7.143 kHz` (`dt = 140 µs`) using cumulative `TIM3` step count `step_total`
    /// and the `144 MHz` cycle timestamp `latest_edge_cycles` of the most recent step edge.
    ///
    /// Keeps `theta_hat_rad` strictly in `[0, 2\pi)` (`rem_euclid(STEP_PULSES_PER_REV)` in `i64`
    /// prior to `f32` conversion) while tracking `theta_turns: i32` so multi-hour prints never
    /// lose `f32` mantissa precision and multi-turn load slip never wraps `+-pi`.
    pub fn update_outer_tick(
        &mut self,
        step_total: i64,
        latest_edge_cycles: Option<u32>,
        dt_s: f32,
    ) -> (f32, f32, f32) {
        let rad_per_step = TAU / (STEP_PULSES_PER_REV as f32);
        let rev_steps = STEP_PULSES_PER_REV as i64;
        let raw_turns = step_total.div_euclid(rev_steps) as i32;
        let rem_steps = step_total.rem_euclid(rev_steps);
        let raw_theta = (rem_steps as f32) * rad_per_step;

        // 1. Predict forward by `dt_s` in `(theta_turns, [0, 2\pi))`
        //    When `latest_edge_cycles` is `None` (polled `TIM3`), `alpha_hat_rad_s2` is a decoupled
        //    acceleration estimate fed strictly into `iq_ffd` (not back into `theta_hat`) so sharp
        //    accel-to-cruise / cruise-to-decel corners never exhibit 3rd-order predictor overshoot.
        let pred_alpha = if latest_edge_cycles.is_some() {
            self.alpha_hat_rad_s2
        } else {
            0.0
        };
        let (pred_turns, pred_theta) = normalize_turns_rad(
            self.theta_turns,
            self.theta_hat_rad + self.omega_hat_rad_s * dt_s + 0.5 * pred_alpha * dt_s * dt_s,
        );
        self.theta_turns = pred_turns;
        self.theta_hat_rad = pred_theta;
        self.omega_hat_rad_s += pred_alpha * dt_s;

        let d_steps = step_total - self.last_step_total;
        let mut idle_decaying = false;
        if d_steps != 0 {
            self.idle_time_s = 0.0;
            // On abrupt direction reversal, damp old acceleration state immediately so it never fights the turn.
            if ((d_steps > 0 && self.omega_hat_rad_s < -0.5)
                || (d_steps < 0 && self.omega_hat_rad_s > 0.5))
                && latest_edge_cycles.is_none()
            {
                self.alpha_hat_rad_s2 *= 0.25;
            }
            // `144 MHz` inter-edge velocity measurement when hardware input-capture timestamps are
            // available (`Some(edge_cyc)`). When `TIM3` is polled at `35 us` ISR ticks (`None`),
            // the critically-damped triple-pole `\alpha-\beta-\gamma` observer below tracks
            // `TIM3->CNT` with zero steady-state acceleration lag and zero `35 us` polling spikes!
            if let Some(edge_cyc) = latest_edge_cycles {
                if self.has_prev_edge {
                    let d_cyc = edge_cyc.wrapping_sub(self.last_edge_cycles);
                    if d_cyc > 20 {
                        let dt_edge = (d_cyc as f32) / (MCU_SYSCLK_HZ as f32);
                        let omega_edge = ((d_steps as f32) * rad_per_step) / dt_edge;
                        let omega_err = omega_edge - self.omega_hat_rad_s;
                        let q_weight = clamp_f32((d_cyc as f32) / 10_080.0, 0.35, 1.0);
                        self.omega_hat_rad_s += (0.55 * q_weight) * omega_err;
                        self.alpha_hat_rad_s2 += clamp_f32(
                            (0.22 * q_weight) * (omega_err / max_f32(dt_s, 5.0e-5)),
                            -80_000.0,
                            80_000.0,
                        );
                    }
                }
                self.last_edge_cycles = edge_cyc;
                self.has_prev_edge = true;
            }
            self.last_step_total = step_total;
        } else {
            self.idle_time_s += dt_s;
            // If no step arrived for longer than `1.6x` the expected inter-step interval (capped at `5 ms`),
            // decay velocity smoothly to zero
            let expected_step_dt = if abs_f32(self.omega_hat_rad_s) > 0.4 {
                min_f32(rad_per_step / abs_f32(self.omega_hat_rad_s), 0.005)
            } else {
                0.003
            };
            if self.idle_time_s > max_f32(1.6 * expected_step_dt, 2.5 * dt_s) {
                idle_decaying = true;
                self.omega_hat_rad_s *= 0.55;
                self.alpha_hat_rad_s2 *= 0.40;
                if abs_f32(self.omega_hat_rad_s) < 0.05 {
                    self.omega_hat_rad_s = 0.0;
                    self.alpha_hat_rad_s2 = 0.0;
                    self.has_prev_edge = false;
                }
            }
        }

        // 2. Observer correction against `(raw_turns, raw_theta)`:
        //    - With `Some(edge_cyc)` (exact `144 MHz` edge timestamps): critically-damped `\alpha-\beta`
        //      position/velocity fusion paired with the inter-edge acceleration estimate above.
        //    - With `None` (polled `TIM3->CNT`): high-bandwidth `\alpha-\beta` lock fused with an
        //      exact-crystal 4-tick (`560 µs`) `TIM3` step-rate window (`0 ns` period jitter, `4x`
        //      lower quantization ripple than 1-tick diff) + decoupled LPF `alpha_hat` for `iq_ffd`!
        let w = self.bw_rad_s;
        let err = diff_turns_rad(raw_turns, raw_theta, self.theta_turns, self.theta_hat_rad);
        let oldest_step = self.step_hist[self.step_hist_idx as usize];
        self.step_hist[self.step_hist_idx as usize] = step_total;
        self.step_hist_idx = (self.step_hist_idx + 1) & 3;
        if latest_edge_cycles.is_some() || idle_decaying {
            let g_alpha = 1.0 - (1.0 / (1.0 + 2.0 * w * dt_s));
            let g_beta = (w * w * dt_s) / (1.0 + 1.4 * w * dt_s);
            let (corr_turns, corr_theta) =
                normalize_turns_rad(self.theta_turns, self.theta_hat_rad + g_alpha * err);
            self.theta_turns = corr_turns;
            self.theta_hat_rad = corr_theta;
            self.omega_hat_rad_s += g_beta * err;
            self.alpha_hat_rad_s2 = clamp_f32(self.alpha_hat_rad_s2 * 0.96, -90_000.0, 90_000.0);
        } else {
            let dt = max_f32(dt_s, 1.0e-5);
            let prev_w = self.omega_hat_rad_s;
            let omega_win = (((step_total - oldest_step) as f32) * rad_per_step) / (4.0 * dt);
            let w_fast = max_f32(w, 2000.0);
            let g_alpha = 1.0 - (1.0 / (1.0 + 2.0 * w_fast * dt));
            let g_beta = (w_fast * w_fast * dt) / (1.0 + 1.4 * w_fast * dt);
            let (corr_turns, corr_theta) =
                normalize_turns_rad(self.theta_turns, self.theta_hat_rad + g_alpha * err);
            self.theta_turns = corr_turns;
            self.theta_hat_rad = corr_theta;
            self.omega_hat_rad_s += g_beta * err + 0.20 * (omega_win - self.omega_hat_rad_s);
            let alpha_raw = (self.omega_hat_rad_s - prev_w) / dt;
            self.alpha_hat_rad_s2 = clamp_f32(
                self.alpha_hat_rad_s2 + 0.10 * (alpha_raw - self.alpha_hat_rad_s2),
                -90_000.0,
                90_000.0,
            );
        }

        (self.theta_hat_rad, self.omega_hat_rad_s, self.alpha_hat_rad_s2)
    }
}

/// Legacy discrete `7.143 kHz` `TIM3->CNT` differentiator + 1st-order LPF (emulating stock `fhan` lag
/// for direct A/B benchmarking against `StepEdgePll` in SIL tests).
#[derive(Debug, Clone, Copy, Default)]
pub struct DiscreteStepDiff {
    last_steps: i64,
    pub theta_turns: i32,
    pub theta_rad: f32,
    pub omega_filt_rad_s: f32,
}

impl DiscreteStepDiff {
    pub fn update(&mut self, step_total: i64, dt_s: f32) -> (f32, f32) {
        let rad_per_step = TAU / (STEP_PULSES_PER_REV as f32);
        let d_steps = step_total - self.last_steps;
        self.last_steps = step_total;
        let rev_steps = STEP_PULSES_PER_REV as i64;
        self.theta_turns = step_total.div_euclid(rev_steps) as i32;
        let rem_steps = step_total.rem_euclid(rev_steps);
        self.theta_rad = (rem_steps as f32) * rad_per_step;
        let raw_w = ((d_steps as f32) * rad_per_step) / max_f32(dt_s, 1.0e-5);
        // Stock smoothing needed to suppress `12.5 µm` step-count quantization noise (~350 Hz LPF -> ~0.5 ms lag)
        self.omega_filt_rad_s += 0.26 * (raw_w - self.omega_filt_rad_s);
        (self.theta_rad, self.omega_filt_rad_s)
    }
}

/// Gao-parameterized 3rd-order Linear Extended State Observer (`LESO`):
/// Estimates revolution-tracked mechanical angle `(z1_turns, z1_pos_rad in [0, 2\pi))`,
/// shaft angular velocity `z2` (`rad/s`), and lumped external/cogging disturbance acceleration `z3` (`rad/s^2`).
#[derive(Debug, Clone, Copy)]
pub struct LesoObserver {
    pub z1_turns: i32,
    pub z1_pos_rad: f32,
    pub z2_vel_rad_s: f32,
    pub z3_dist_rad_s2: f32,
    initialized: bool,
    pub wp_rad_s: f32,
    pub ws_rad_s: f32,
    pub wd_rad_s: f32,
    pub b0_rad_s2_per_a: f32,
    pub z3_comp_gain: f32,
}

impl LesoObserver {
    pub const fn new_const(spec: &BoardSpec) -> Self {
        let b0 = (spec.ke_v_s_rad / spec.rotor_inertia_kg_m2) * spec.default_leso_b0k;
        Self {
            z1_turns: 0,
            z1_pos_rad: 0.0,
            z2_vel_rad_s: 0.0,
            z3_dist_rad_s2: 0.0,
            initialized: false,
            wp_rad_s: spec.default_leso_wp,
            ws_rad_s: spec.default_leso_ws,
            wd_rad_s: spec.default_leso_wd,
            b0_rad_s2_per_a: b0,
            z3_comp_gain: 0.0,
        }
    }

    pub fn new(spec: &BoardSpec) -> Self {
        let b0 = spec.ke_v_s_rad / max_f32(spec.rotor_inertia_kg_m2, 1.0e-7);
        Self {
            z1_turns: 0,
            z1_pos_rad: 0.0,
            z2_vel_rad_s: 0.0,
            z3_dist_rad_s2: 0.0,
            initialized: false,
            wp_rad_s: spec.default_leso_wp,
            ws_rad_s: spec.default_leso_ws,
            wd_rad_s: spec.default_leso_wd,
            b0_rad_s2_per_a: b0 * max_f32(spec.default_leso_b0k, 0.25),
            z3_comp_gain: 0.0, // Matches stock `z3k = 0` default; configurable in RAM
        }
    }

    pub fn reset_state(&mut self) {
        self.z1_turns = 0;
        self.z1_pos_rad = 0.0;
        self.z2_vel_rad_s = 0.0;
        self.z3_dist_rad_s2 = 0.0;
        self.initialized = false;
    }

    pub fn update(&mut self, wrapped_mech_rad: f32, iq_applied_a: f32, dt_s: f32) -> (f32, f32, f32) {
        let w_meas = wrap_angle_2pi_f32(wrapped_mech_rad);
        if !self.initialized {
            self.z1_turns = 0;
            self.z1_pos_rad = w_meas;
            self.z2_vel_rad_s = 0.0;
            self.z3_dist_rad_s2 = 0.0;
            self.initialized = true;
            return (self.z1_pos_rad, 0.0, 0.0);
        }

        // Discrete + MT6826S-latency-safe observer ceiling (`0.21 / dt_s = 1500 rad/s` @ 7.143 kHz):
        // accounts for the ~140 us SPI encoder pipeline + ZOH phase lag so high-R leadscrew Z/Z1
        // and bare-rotor drives never excite the ~268 Hz torsional limit cycle even when host
        // overrides leave `ws = 3200..4000 rad/s`.
        let w_pos = min_f32(self.ws_rad_s, 0.21 / max_f32(dt_s, 1.0e-5));
        let w_dist = min_f32(self.wd_rad_s, 0.20 * w_pos);
        let err = wrap_angle_pi_f32(w_meas - self.z1_pos_rad);

        let alpha1 = 1.0 - (1.0 / (1.0 + 2.0 * w_pos * dt_s));
        let beta2 = (w_pos * w_pos * dt_s) / (1.0 + 1.5 * w_pos * dt_s);
        let beta3 = w_dist * beta2;

        let (new_turns, new_z1) = normalize_turns_rad(
            self.z1_turns,
            self.z1_pos_rad + dt_s * self.z2_vel_rad_s + alpha1 * err,
        );
        self.z1_turns = new_turns;
        self.z1_pos_rad = new_z1;
        self.z2_vel_rad_s += dt_s * (self.z3_dist_rad_s2 + self.b0_rad_s2_per_a * iq_applied_a) + beta2 * err;
        self.z3_dist_rad_s2 = clamp_f32(self.z3_dist_rad_s2 + beta3 * err, -250_000.0, 250_000.0);

        (self.z1_pos_rad, self.z2_vel_rad_s, self.z3_dist_rad_s2)
    }
}

/// `PB3` emergency / stall output pin mode (`opcode 0x11`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StallPinMode {
    /// `0x01`: Sensorless XY bumper homing (`|iq| <= stall_current_a` torque clamp + `PB3` assert on contact).
    HomingStall = 1,
    /// `0x02`: Print protection (`PB3` asserts only on latched protection error).
    PrintProtection = 2,
    /// `0x03`: Filament-cutter lever stall (`|iq| <= cutter_current_a` + `PB3` assert).
    CutterStall = 3,
}

/// Latched protection error bits matching `k2busd::proto` (`opcode 0x0C` `ERROR_CODE_LABELS`).
pub const ERR_BIT_ENCODER_MUTATION: u32 = 1 << 0;
pub const ERR_BIT_ENCODER_READ: u32 = 1 << 1;
pub const ERR_BIT_PEAK_OVERCURRENT: u32 = 1 << 2;
pub const ERR_BIT_CONT_OVERCURRENT: u32 = 1 << 3;
pub const ERR_BIT_HW_OVERCURRENT: u32 = 1 << 4;
pub const ERR_BIT_OVERSPEED: u32 = 1 << 5;
pub const ERR_BIT_TRACKING_ERROR: u32 = 1 << 8;
pub const ERR_BIT_CAL_INVALID: u32 = 1 << 9;
pub const ERR_BIT_ADC_FAULT: u32 = 1 << 10;
pub const ERR_BIT_PHASE_OPEN: u32 = 1 << 11;
pub const ERR_BIT_SHUNT_MISMATCH: u32 = 1 << 12;
pub const ERR_BIT_PHASE_RUNAWAY: u32 = 1 << 13;
/// Hardware/calibration boot faults that cannot be cleared in RAM via `0x0C` without rebooting.
pub const PERMANENT_BOOT_ERROR_MASK: u32 =
    ERR_BIT_CAL_INVALID | ERR_BIT_ADC_FAULT | ERR_BIT_SHUNT_MISMATCH;
pub const WARN_BIT_COMM_ERROR: u32 = 1 << 0;
pub const WARN_BIT_UNDERVOLTAGE: u32 = 1 << 1;
pub const WARN_BIT_OVERTEMP: u32 = 1 << 2;

/// Complete `#![no_std]` `28.571 kHz` / `7.143 kHz` 2-Phase FOC Controller state.
pub struct FocController {
    pub spec: BoardSpec,
    pub elec_offset_rad: f32,
    pub phase_order_invert: bool,
    pub use_step_edge_pll: bool,

    // Tunable RAM loop gains (`opcode 0x06`)
    pub pos_kp: f32,
    pub spd_kp: f32,
    pub spd_ki: f32,
    pub spd_kc: f32,
    pub cur_kp: f32,
    pub cur_ki: f32,
    pub cur_kc: f32,
    pub protect_peak_cur_a: f32,
    pub fwc_i_max_a: f32,
    pub cont_oc_clear_time_s: f32,
    pub en_ffd_idiq: bool,
    pub en_ffd_uduq: bool,
    /// Total rotor + reflected gantry/filament inertia (`kg*m^2`) for acceleration torque feedforward.
    pub ffd_total_inertia_kg_m2: f32,
    pub zazen_enabled: bool,
    pub stall_mode: StallPinMode,
    pub stall_current_a: f32,
    pub stall_pos_err_rad: f32,
    pub cutter_current_a: f32,

    // Observers & loop integrators
    pub step_pll: StepEdgePll,
    pub legacy_diff: DiscreteStepDiff,
    pub leso: LesoObserver,
    spd_i_a: f32,
    cur_d_i_v: f32,
    cur_q_i_v: f32,
    outer_div: u8,

    // Live setpoints & telemetry (`opcode 0x08`)
    pub pos_ref_turns: i32,
    pub pos_ref_rad: f32,
    pub pos_fdb_unwrapped_rad: f32,
    pub spd_ref_rad_s: f32,
    pub spd_fdb_rad_s: f32,
    pub id_ref_a: f32,
    pub iq_ref_a: f32,
    pub id_fdb_a: f32,
    pub iq_fdb_a: f32,
    pub ia_fdb_a: f32,
    pub ib_fdb_a: f32,
    pub vbus_v: f32,
    pub mcu_temp_c: f32,
    pub v_utilization: f32,
    pub zazen_active: bool,
    /// True while `zazen` sub-deadtime standstill deadband parks all 4 PWM legs at static `[2520; 4]`
    /// (zero `28.571 kHz` MOSFET switching edges when stationary, unloaded, and `|vd|, |vq| < 0.12 V`).
    pub zazen_pwm_parked: bool,
    pub pb3_stall_asserted: bool,
    pub pb9_bridge_enabled: bool,
    pub error_bits: u32,
    pub warning_bits: u32,

    // Timers for `zazen` & protection integrators
    still_timer_s: f32,
    overcurrent_timer_s: f32,
    overspeed_timer_s: f32,
    track_err_timer_s: f32,
    stall_hold_timer_s: f32,
    phase_runaway_timer_s: f32,
    last_v_cmd_v: f32,
    pub prev_encoder_mech_rad: f32,
    cmd_i_envelope_a: f32,
    encoder_mutation_streak: u8,
    hw_oc_streak: u8,
    was_hw_enabled: bool,
    step_zero_anchor_turns: i32,
    step_zero_anchor_rad: f32,
    pending_step_anchor: Option<i64>,
    /// Effective series phase + MOSFET + cable loop resistance (`Ω`) used by `R * i` feedforward
    /// and probation voltage clamping; defaults to `spec.effective_loop_r_ohm()` and updates from
    /// the startup differential shunt probe so `~3.35 Ω` `Z`/`Z1` motors get accurate feedforward.
    pub r_loop_eff_ohm: f32,
    /// First-enable low-power probation clamp (`vmax <= probation_vmax_v()`, `|iq| <= 1.35 A / 0.85 A`)
    /// until closed-loop motion verifies positive mechanical work (`> +0.015 A*rad`).
    pub probation_active: bool,
    pub probation_work_a_rad: f32,
    /// Diagnostic sub-reason for `ERR_BIT_PHASE_RUNAWAY` (`0`=none, `1`=neg-work, `2`=probation-stall,
    /// `3`=locked-rotor-vmax, `4`=non-finite-v).
    pub probation_trip_reason: u8,

    // `4 KiB` DMA-safe post-move SRAM burst trace ring (`opcode 0x17`)
    pub trace_ring: TraceRing512,
}

impl FocController {
    pub const fn new_const(
        spec: BoardSpec,
        elec_offset_rad: f32,
        phase_order_invert: bool,
    ) -> Self {
        let leso = LesoObserver::new_const(&spec);
        Self {
            spec,
            elec_offset_rad,
            phase_order_invert,
            use_step_edge_pll: true,
            pos_kp: spec.default_pos_kp,
            spd_kp: spec.default_spd_kp,
            spd_ki: spec.default_spd_ki,
            spd_kc: spec.default_spd_kc,
            cur_kp: spec.default_cur_kp,
            cur_ki: spec.default_cur_ki,
            cur_kc: 0.5,
            protect_peak_cur_a: spec.i_peak_limit_a,
            fwc_i_max_a: spec.i_peak_limit_a,
            cont_oc_clear_time_s: 0.5,
            en_ffd_idiq: true,
            en_ffd_uduq: true,
            ffd_total_inertia_kg_m2: spec.rotor_inertia_kg_m2,
            zazen_enabled: true,
            stall_mode: StallPinMode::PrintProtection,
            stall_current_a: 0.70,
            stall_pos_err_rad: 0.012,
            cutter_current_a: 1.50,
            step_pll: StepEdgePll::new_const(900.0),
            legacy_diff: DiscreteStepDiff {
                last_steps: 0,
                theta_turns: 0,
                theta_rad: 0.0,
                omega_filt_rad_s: 0.0,
            },
            leso,
            spd_i_a: 0.0,
            cur_d_i_v: 0.0,
            cur_q_i_v: 0.0,
            outer_div: 0,
            pos_ref_turns: 0,
            pos_ref_rad: 0.0,
            pos_fdb_unwrapped_rad: 0.0,
            spd_ref_rad_s: 0.0,
            spd_fdb_rad_s: 0.0,
            id_ref_a: 0.0,
            iq_ref_a: 0.0,
            id_fdb_a: 0.0,
            iq_fdb_a: 0.0,
            ia_fdb_a: 0.0,
            ib_fdb_a: 0.0,
            vbus_v: 24.5,
            mcu_temp_c: 35.0,
            v_utilization: 0.0,
            zazen_active: false,
            zazen_pwm_parked: false,
            pb3_stall_asserted: false,
            pb9_bridge_enabled: false,
            error_bits: 0,
            warning_bits: 0,
            still_timer_s: 0.0,
            overcurrent_timer_s: 0.0,
            overspeed_timer_s: 0.0,
            track_err_timer_s: 0.0,
            stall_hold_timer_s: 0.0,
            phase_runaway_timer_s: 0.0,
            last_v_cmd_v: 0.0,
            prev_encoder_mech_rad: 0.0,
            cmd_i_envelope_a: 0.0,
            encoder_mutation_streak: 0,
            hw_oc_streak: 0,
            was_hw_enabled: false,
            step_zero_anchor_turns: 0,
            step_zero_anchor_rad: 0.0,
            pending_step_anchor: None,
            r_loop_eff_ohm: spec.r_phase_ohm + 2.0 * spec.mos_ron_ohm,
            probation_active: false,
            probation_work_a_rad: 0.0,
            probation_trip_reason: 0,
            trace_ring: TraceRing512::new(),
        }
    }

    pub fn new(spec: BoardSpec, elec_offset_rad: f32, phase_order_invert: bool) -> Self {
        Self {
            spec,
            elec_offset_rad,
            phase_order_invert,
            use_step_edge_pll: true,
            pos_kp: spec.default_pos_kp,
            spd_kp: spec.default_spd_kp,
            spd_ki: spec.default_spd_ki,
            spd_kc: spec.default_spd_kc,
            cur_kp: spec.default_cur_kp,
            cur_ki: spec.default_cur_ki,
            cur_kc: 0.5,
            protect_peak_cur_a: spec.i_peak_limit_a,
            fwc_i_max_a: spec.i_peak_limit_a,
            cont_oc_clear_time_s: 0.5,
            en_ffd_idiq: true,
            en_ffd_uduq: true,
            ffd_total_inertia_kg_m2: spec.rotor_inertia_kg_m2,
            zazen_enabled: true,
            stall_mode: StallPinMode::PrintProtection,
            stall_current_a: 0.70,
            stall_pos_err_rad: 0.012,
            cutter_current_a: 1.50,
            step_pll: StepEdgePll::new(900.0),
            legacy_diff: DiscreteStepDiff::default(),
            leso: LesoObserver::new(&spec),
            spd_i_a: 0.0,
            cur_d_i_v: 0.0,
            cur_q_i_v: 0.0,
            outer_div: 0,
            pos_ref_turns: 0,
            pos_ref_rad: 0.0,
            pos_fdb_unwrapped_rad: 0.0,
            spd_ref_rad_s: 0.0,
            spd_fdb_rad_s: 0.0,
            id_ref_a: 0.0,
            iq_ref_a: 0.0,
            id_fdb_a: 0.0,
            iq_fdb_a: 0.0,
            ia_fdb_a: 0.0,
            ib_fdb_a: 0.0,
            vbus_v: 24.5,
            mcu_temp_c: 35.0,
            v_utilization: 0.0,
            zazen_active: false,
            zazen_pwm_parked: false,
            pb3_stall_asserted: false,
            pb9_bridge_enabled: false,
            error_bits: 0,
            warning_bits: 0,
            still_timer_s: 0.0,
            overcurrent_timer_s: 0.0,
            overspeed_timer_s: 0.0,
            track_err_timer_s: 0.0,
            stall_hold_timer_s: 0.0,
            phase_runaway_timer_s: 0.0,
            last_v_cmd_v: 0.0,
            prev_encoder_mech_rad: 0.0,
            cmd_i_envelope_a: 0.0,
            encoder_mutation_streak: 0,
            hw_oc_streak: 0,
            was_hw_enabled: false,
            step_zero_anchor_turns: 0,
            step_zero_anchor_rad: 0.0,
            pending_step_anchor: None,
            r_loop_eff_ohm: spec.effective_loop_r_ohm(),
            probation_active: false,
            probation_work_a_rad: 0.0,
            probation_trip_reason: 0,
            trace_ring: TraceRing512::new(),
        }
    }

    /// Update effective loop resistance (`Ω`) from the passed startup differential shunt probe,
    /// clamped safely inside `spec.shunt_probe_r_bounds_ohm()`.
    #[inline]
    pub fn set_measured_loop_r_ohm(&mut self, r_ohm: f32) {
        if r_ohm.is_finite() {
            let (r_min, r_max) = self.spec.shunt_probe_r_bounds_ohm();
            self.r_loop_eff_ohm = clamp_f32(r_ohm, r_min, r_max);
        }
    }

    #[inline(always)]
    fn probation_vmax_v(&self) -> f32 {
        clamp_f32(1.8 * self.r_loop_eff_ohm + 1.2, 4.5, 8.0)
    }

    /// Record the step counter observed at the start of the `9 ms` startup shunt probe so any
    /// early `STEP` pulses arriving during the probe are preserved when closed-loop control begins.
    #[inline]
    pub fn latch_pre_enable_step_anchor(&mut self, step_total: i64) {
        if self.pending_step_anchor.is_none() {
            self.pending_step_anchor = Some(step_total);
        }
    }

    /// Clear any pending pre-enable step anchor (e.g. if `PB5` returns `HIGH` mid-probe).
    #[inline]
    pub fn clear_pre_enable_step_anchor(&mut self) {
        self.pending_step_anchor = None;
    }

    pub fn clear_faults(&mut self) {
        self.error_bits = 0;
        self.warning_bits = 0;
        self.overcurrent_timer_s = 0.0;
        self.overspeed_timer_s = 0.0;
        self.track_err_timer_s = 0.0;
        self.stall_hold_timer_s = 0.0;
        self.phase_runaway_timer_s = 0.0;
        self.encoder_mutation_streak = 0;
        self.hw_oc_streak = 0;
        self.cmd_i_envelope_a = 0.0;
        self.probation_trip_reason = 0;
        if self.probation_active {
            self.probation_work_a_rad = 0.0;
        }
        if self.stall_mode == StallPinMode::PrintProtection {
            self.pb3_stall_asserted = false;
        }
    }

    #[inline]
    fn disarm_bridge_outputs(&mut self) -> [u16; 4] {
        self.pb9_bridge_enabled = false;
        self.was_hw_enabled = false;
        self.zazen_active = false;
        self.zazen_pwm_parked = false;
        self.still_timer_s = 0.0;
        self.pending_step_anchor = None;
        self.spd_i_a = 0.0;
        self.cur_d_i_v = 0.0;
        self.cur_q_i_v = 0.0;
        self.id_ref_a = 0.0;
        self.iq_ref_a = 0.0;
        self.cmd_i_envelope_a = 0.0;
        self.v_utilization = 0.0;
        self.last_v_cmd_v = 0.0;
        self.encoder_mutation_streak = 0;
        self.hw_oc_streak = 0;
        if self.stall_mode == StallPinMode::PrintProtection && self.error_bits != 0 {
            self.pb3_stall_asserted = true;
        }
        NEUTRAL_DUTIES_4PWM
    }

    /// Execute one `28.571 kHz` (`35.0 µs`, `TIM1_UP_IRQn`) FOC cycle.
    ///
    /// Inputs match the exact hardware registers read inside `TIM1_UP_IRQn`:
    /// - `pb5_en_low`: `true` when active-LOW `PB5` (`~EN`) is asserted (`0`),
    /// - `encoder_15b`: `0..32,767` from `SPI1` `MT6826S`/`MT6835`,
    /// - `ia_a`, `ib_a`, `vbus_v`, `mcu_temp_c`: scaled `ADC1`/`ADC2` readings,
    /// - `tim3_step_total`: unwrapped `TIM3` step pulse accumulator,
    /// - `latest_step_edge_cycles`: `144 MHz` cycle timestamp of most recent step pulse (`None` if none).
    ///
    /// Returns `[ccr1, ccr2, ccr3, ccr4]` (`0..=2520`) for `TIM1_CH1..4` (`PA8..PA11`).
    #[allow(clippy::too_many_arguments)]
    #[inline]
    pub fn step_28k57(
        &mut self,
        pb5_en_low: bool,
        encoder_15b: u16,
        ia_a: f32,
        ib_a_raw: f32,
        vbus_v: f32,
        mcu_temp_c: f32,
        tim3_step_total: i64,
        latest_step_edge_cycles: Option<u32>,
    ) -> [u16; 4] {
        self.step_28k57_with_adc_sat(
            pb5_en_low,
            encoder_15b,
            ia_a,
            ib_a_raw,
            false,
            vbus_v,
            mcu_temp_c,
            tim3_step_total,
            latest_step_edge_cycles,
        )
    }

    /// Execute one `28.571 kHz` (`35.0 µs`, `TIM1_UP_IRQn`) FOC cycle with explicit 12-bit ADC
    /// rail-saturation visibility (`raw <= 24 || raw >= 4072`).
    #[allow(clippy::too_many_arguments)]
    pub fn step_28k57_with_adc_sat(
        &mut self,
        pb5_en_low: bool,
        encoder_15b: u16,
        ia_a: f32,
        ib_a_raw: f32,
        adc_rail_saturated: bool,
        vbus_v: f32,
        mcu_temp_c: f32,
        tim3_step_total: i64,
        latest_step_edge_cycles: Option<u32>,
    ) -> [u16; 4] {
        let phase_sign = if self.phase_order_invert { -1.0 } else { 1.0 };
        let ib_a = ib_a_raw * phase_sign;
        self.ia_fdb_a = ia_a;
        self.ib_fdb_a = ib_a;
        self.vbus_v = vbus_v;
        self.mcu_temp_c = mcu_temp_c;

        let mech_wrapped_rad = BoardSpec::encoder_15b_to_mech_rad(encoder_15b);
        let elec_rad =
            (STEPPER_POLE_PAIRS as f32) * mech_wrapped_rad - self.elec_offset_rad;
        let (sin_e, cos_e) = sin_cos_f32(elec_rad);
        let (id_meas, iq_meas) = park_2phase(ia_a, ib_a, sin_e, cos_e);
        self.id_fdb_a = id_meas;
        self.iq_fdb_a = iq_meas;

        // Hard UVLO / OVLO gate: prevent linear high-Rds(on) MOSFET conduction below 16 V or > 30 V
        if !vbus_v.is_finite() || vbus_v < 16.0 || vbus_v > 30.0 {
            if !vbus_v.is_finite() || vbus_v < self.spec.min_vbus_v {
                self.warning_bits |= WARN_BIT_UNDERVOLTAGE;
            }
            self.pos_fdb_unwrapped_rad = mech_wrapped_rad;
            self.prev_encoder_mech_rad = mech_wrapped_rad;
            self.spd_fdb_rad_s = 0.0;
            return self.disarm_bridge_outputs();
        }

        // Hardware `~EN` (`PB5` active-LOW) rising/falling edge latch & fault disable
        if !pb5_en_low || self.error_bits != 0 {
            self.pos_fdb_unwrapped_rad = mech_wrapped_rad;
            self.prev_encoder_mech_rad = mech_wrapped_rad;
            self.spd_fdb_rad_s = 0.0;
            return self.disarm_bridge_outputs();
        }

        if !self.was_hw_enabled {
            // `1 -> 0` enable edge: anchor zero tracking error at current rotor angle
            // while preserving any RAM-tuned LESO bandwidths (`ws`, `wd`, `b0k`, `z3k`),
            // and optionally recovering `<= 0.15 rad` of early steps emitted during the `9 ms` shunt probe!
            self.was_hw_enabled = true;
            self.pb9_bridge_enabled = true;
            self.outer_div = 0;
            self.prev_encoder_mech_rad = mech_wrapped_rad;
            self.encoder_mutation_streak = 0;
            self.hw_oc_streak = 0;
            self.phase_runaway_timer_s = 0.0;
            self.leso.reset_state();
            let (z1, _, _) = self.leso.update(mech_wrapped_rad, 0.0, OUTER_LOOP_DT_S);
            let rad_per_step = TAU / (STEP_PULSES_PER_REV as f32);
            let rev_steps = STEP_PULSES_PER_REV as i64;
            let anchor_steps = match self.pending_step_anchor.take() {
                Some(s0) => {
                    let delta = (tim3_step_total - s0).clamp(-76, 76);
                    tim3_step_total - delta
                }
                None => tim3_step_total,
            };
            let anchor_turns = anchor_steps.div_euclid(rev_steps) as i32;
            let anchor_rad = (anchor_steps.rem_euclid(rev_steps) as f32) * rad_per_step;
            let step_turns = tim3_step_total.div_euclid(rev_steps) as i32;
            let step_rad = (tim3_step_total.rem_euclid(rev_steps) as f32) * rad_per_step;
            let (az_turns, az_rad) =
                normalize_turns_rad(self.leso.z1_turns - anchor_turns, z1 - anchor_rad);
            self.step_zero_anchor_turns = az_turns;
            self.step_zero_anchor_rad = az_rad;
            self.step_pll.reset(step_rad, tim3_step_total, latest_step_edge_cycles.unwrap_or(0));
            self.legacy_diff = DiscreteStepDiff {
                last_steps: tim3_step_total,
                theta_turns: step_turns,
                theta_rad: step_rad,
                omega_filt_rad_s: 0.0,
            };
            let (ref_t0, ref_r0) = normalize_turns_rad(
                self.step_zero_anchor_turns.saturating_add(step_turns),
                self.step_zero_anchor_rad + step_rad,
            );
            self.pos_ref_turns = ref_t0;
            self.pos_ref_rad = ref_r0;
            self.pos_fdb_unwrapped_rad = z1;
        } else {
            // Single-tick unphysical SPI angle jump (> 0.35 rad in 35 us = > 10,000 rad/s!)
            let d_enc = abs_f32(wrap_angle_pi_f32(
                mech_wrapped_rad - self.prev_encoder_mech_rad,
            ));
            if d_enc > 0.35 {
                self.encoder_mutation_streak = self.encoder_mutation_streak.saturating_add(1);
                if self.encoder_mutation_streak >= 2 {
                    self.error_bits |= ERR_BIT_ENCODER_MUTATION;
                    return self.disarm_bridge_outputs();
                }
            } else {
                self.prev_encoder_mech_rad = mech_wrapped_rad;
                self.encoder_mutation_streak = 0;
            }
        }

        // Fast 35 us cycle-by-cycle short-circuit / ADC-rail overcurrent trip (`<= 105 us` response):
        // - On `022` (`20 mOhm`, `+-4.125 A` ADC clip, `3.2 A` peak spec), any ADC rail clip or `> 3.90 A`
        //   phase current is a genuine overcurrent.
        // - On `023` (`50 mOhm`, `+-1.650 A` ADC clip, `4.0 A` cont spec, `L = 3.48 mH`), track the
        //   physical `RL` inductive decay envelope (`tau ~ 2.9 ms`) of commanded current so stored
        //   inductive energy decaying after a `> 1.65 A` sprint never false-trips, while an uncommanded
        //   bridge/winding short (`cmd_i_envelope_a < 1.15 A`) trips in `105 us` (`3` ticks)!
        let cmd_i_mag = hypot_f32(self.id_ref_a, self.iq_ref_a);
        self.cmd_i_envelope_a = max_f32(cmd_i_mag, self.cmd_i_envelope_a * 0.988);
        let uncommanded_rail_short = match self.spec.variant {
            crate::board::BoardVariant::ExtruderPancake022 => {
                adc_rail_saturated || abs_f32(ia_a) > 3.90 || abs_f32(ib_a) > 3.90
            }
            crate::board::BoardVariant::Nema17Axis023 => {
                adc_rail_saturated && self.cmd_i_envelope_a < 0.90
            }
        };
        if uncommanded_rail_short {
            self.hw_oc_streak = self.hw_oc_streak.saturating_add(1);
            if self.hw_oc_streak >= 3 {
                self.error_bits |= ERR_BIT_HW_OVERCURRENT | ERR_BIT_PEAK_OVERCURRENT;
                return self.disarm_bridge_outputs();
            }
        } else {
            self.hw_oc_streak = 0;
        }

        // 1:4 Outer Position / Speed / LESO / FWC / Protection Loop (`7.143 kHz` = `140 µs`)
        if self.outer_div == 0 {
            let prev_z1_turns = self.leso.z1_turns;
            let prev_z1 = self.leso.z1_pos_rad;
            let (z1_pos, z2_vel, z3_dist) =
                self.leso.update(mech_wrapped_rad, self.iq_fdb_a, OUTER_LOOP_DT_S);
            self.pos_fdb_unwrapped_rad = z1_pos;
            self.spd_fdb_rad_s = z2_vel;

            let (step_turns, step_theta, step_omega, alpha_ref_rad_s2) = if self.use_step_edge_pll {
                let (th, w, a) = self.step_pll.update_outer_tick(
                    tim3_step_total,
                    latest_step_edge_cycles,
                    OUTER_LOOP_DT_S,
                );
                (self.step_pll.theta_turns, th, w, a)
            } else {
                let (th, w) = self.legacy_diff.update(tim3_step_total, OUTER_LOOP_DT_S);
                (self.legacy_diff.theta_turns, th, w, 0.0)
            };
            // Include `0.5 * OUTER_LOOP_DT_S` (`70 µs`) ZOH mid-window phase lead so `1:4` outer-loop
            // decimation never lags continuous `TIM3` steps during `800-1,100 mm/s` CoreXY sprints!
            let (ref_turns, ref_rad) = normalize_turns_rad(
                self.step_zero_anchor_turns.saturating_add(step_turns),
                self.step_zero_anchor_rad + step_theta + 0.5 * OUTER_LOOP_DT_S * step_omega,
            );
            self.pos_ref_turns = ref_turns;
            self.pos_ref_rad = ref_rad;

            let pos_err = diff_turns_rad(ref_turns, ref_rad, self.leso.z1_turns, z1_pos);
            if self.probation_active {
                let d_z1 = diff_turns_rad(self.leso.z1_turns, z1_pos, prev_z1_turns, prev_z1);
                if abs_f32(self.iq_ref_a) > 0.04 {
                    let work = self.iq_ref_a * d_z1;
                    if work > 0.0 {
                        self.probation_work_a_rad += work;
                    } else if abs_f32(pos_err) > 0.025 && pos_err * d_z1 < 0.0 {
                        // Only accumulate negative work when tracking error is actually diverging
                        // (e.g. 180-deg wrong `elec_offset` or swapped motor phases), never during
                        // healthy gravity-assisted downward Z moves where `pos_err` remains near zero!
                        self.probation_work_a_rad += work;
                    }
                    let neg_work_trip = match self.spec.variant {
                        crate::board::BoardVariant::ExtruderPancake022 => -0.012,
                        crate::board::BoardVariant::Nema17Axis023 => -0.022,
                    };
                    if self.probation_work_a_rad >= 0.015 {
                        self.probation_active = false;
                    } else if self.probation_work_a_rad <= neg_work_trip {
                        self.probation_trip_reason = 1;
                        self.error_bits |= ERR_BIT_PHASE_RUNAWAY;
                    }
                }
            }
            let moving = abs_f32(step_omega) > 0.15 || abs_f32(pos_err) > 0.002;
            if moving {
                self.still_timer_s = 0.0;
                self.zazen_active = false;
            } else {
                self.still_timer_s += OUTER_LOOP_DT_S;
                if self.zazen_enabled && self.still_timer_s >= self.spec.zazen_trigger_s {
                    self.zazen_active = true;
                }
            }

            // Safe linear `zazen` gain scale (`0.45x` gentle holding stiffness, zero `FAL` singularity!)
            let zazen_scale = if self.zazen_active { 0.45 } else { 1.0 };
            let ffd_w = if self.en_ffd_idiq { step_omega } else { 0.0 };
            let spd_cmd = (self.pos_kp * zazen_scale) * pos_err + ffd_w;
            self.spd_ref_rad_s = clamp_f32(
                spd_cmd,
                -self.spec.overspeed_limit_rad_s * 1.15,
                self.spec.overspeed_limit_rad_s * 1.15,
            );

            // Speed PI + back-calculation anti-windup + inertial/viscous + LESO disturbance feedforward
            let spd_err = self.spd_ref_rad_s - z2_vel;
            let mut iq_ffd = 0.0_f32;
            if self.en_ffd_idiq && self.stall_mode == StallPinMode::PrintProtection {
                let kt = max_f32(self.spec.ke_v_s_rad, 0.02);
                let smooth_dir = clamp_f32(step_omega * 8.0, -1.0, 1.0);
                iq_ffd = (self.ffd_total_inertia_kg_m2 * alpha_ref_rad_s2
                    + self.spec.viscous_damping_nm_s_rad * step_omega
                    + self.spec.coulomb_friction_nm * smooth_dir)
                    / kt;
            }
            let iq_leso_comp =
                -self.leso.z3_comp_gain * (z3_dist / max_f32(self.leso.b0_rad_s2_per_a, 100.0));
            let iq_unsat = (self.spd_kp * zazen_scale) * spd_err
                + self.spd_i_a
                + iq_ffd
                + iq_leso_comp;

            // Active torque ceiling (normal vs. torque-clamped HomingStall / CutterStall / boot probation!)
            let base_iq_cap = match self.stall_mode {
                StallPinMode::HomingStall => self.stall_current_a,
                StallPinMode::CutterStall => self.cutter_current_a,
                StallPinMode::PrintProtection => self.spec.i_cont_limit_a,
            };
            let probation_iq_cap = match self.spec.variant {
                crate::board::BoardVariant::ExtruderPancake022 => 0.85,
                crate::board::BoardVariant::Nema17Axis023 => 1.35,
            };
            let mode_iq_cap = if self.probation_active {
                min_f32(base_iq_cap, probation_iq_cap)
            } else {
                base_iq_cap
            };
            let (id_fwc_raw, iq_fwc_raw) = solve_fwc_current_ref(
                &self.spec,
                z2_vel,
                clamp_f32(iq_unsat, -mode_iq_cap, mode_iq_cap),
                vbus_v,
            );
            let fwc_cap = max_f32(self.fwc_i_max_a, 0.1);
            self.id_ref_a = clamp_f32(id_fwc_raw, -fwc_cap, 0.0);
            self.iq_ref_a = clamp_f32(iq_fwc_raw, -fwc_cap, fwc_cap);

            let aw_err = self.iq_ref_a - iq_unsat;
            self.spd_i_a = clamp_f32(
                self.spd_i_a + (self.spd_ki * spd_err + self.spd_kc * aw_err) * OUTER_LOOP_DT_S,
                -mode_iq_cap,
                mode_iq_cap,
            );

            // Torque-clamped stall / cutter detection (`PB3`) & protection checks
            self.evaluate_stall_and_protections(pos_err, z2_vel, z3_dist, adc_rail_saturated);

            // Push to `512`-sample SRAM burst trace ring (`opcode 0x17`)
            let mut flags = 0u8;
            if self.zazen_active {
                flags |= 1 << 0;
            }
            if self.id_ref_a < -0.02 {
                flags |= 1 << 1;
            }
            if self.pb3_stall_asserted {
                flags |= 1 << 2;
            }
            if self.error_bits != 0 {
                flags |= 1 << 3;
            }
            self.trace_ring.push_outer_tick(
                moving,
                TraceSample8::from_physical(
                    pos_err,
                    self.iq_fdb_a,
                    z3_dist,
                    self.v_utilization,
                    flags,
                ),
            );

            if self.error_bits != 0 {
                return self.disarm_bridge_outputs();
            }
        }
        self.outer_div = (self.outer_div + 1) % OUTER_LOOP_DECIMATION;

        // Inner `28.571 kHz` (`35 µs`) Decoupled `d-q` Current PI + `R/L/Ke` Feedforward + 4-PWM
        let err_d = self.id_ref_a - id_meas;
        let err_q = self.iq_ref_a - iq_meas;
        // Anti-windup & proportional-overdrive clamp when `023` `50 mOhm` ADC clips at `+-1.65 A`
        // under `|iq_ref| > 1.65 A`: prevents unclosable ADC-clipped `err_q` from winding `cur_q_i_v`
        // to `24 V` OR adding `cur_kp * (4.0 - 1.65) = +5.9 V` on top of full `R * iq_ref` `vq_ff`!
        if !(adc_rail_saturated && err_d * self.cur_d_i_v > 0.0) {
            self.cur_d_i_v += self.cur_ki * err_d * INNER_LOOP_DT_S;
        }
        if !(adc_rail_saturated && err_q * self.cur_q_i_v > 0.0) {
            self.cur_q_i_v += self.cur_ki * err_q * INNER_LOOP_DT_S;
        }
        let eff_err_d = if adc_rail_saturated && self.en_ffd_uduq && err_d * id_meas > 0.0 {
            clamp_f32(err_d, -0.25, 0.25)
        } else {
            err_d
        };
        let eff_err_q = if adc_rail_saturated && self.en_ffd_uduq && err_q * iq_meas > 0.0 {
            clamp_f32(err_q, -0.25, 0.25)
        } else {
            err_q
        };

        let mut vd_ff = 0.0_f32;
        let mut vq_ff = 0.0_f32;
        if self.en_ffd_uduq {
            // Physical BEMF (`Ke * wm`) and rotational cross-coupling (`+-we * L * i`) follow
            // actual rotor velocity `spd_fdb_rad_s`, blending `0.5 * (spd_ref - spd_fdb)` phase
            // lead ONLY while actually moving (`|spd_fdb| > 2 rad/s`) and tapering smoothly to
            // `0` across `35..70 rad/s` so standstill `pos_kp * pos_err` never bypasses the speed
            // loop into `vq_ff` and a saturated stall/jam never injects phantom BEMF voltages!
            let wm_ff = if self.en_ffd_idiq {
                let dv = self.spd_ref_rad_s - self.spd_fdb_rad_s;
                let move_scale = match self.spec.variant {
                    // `022` (`pos_kp=100`, `spd_kp=0.018`, `cur_kp=0.6`) uses Stage-4 live-verified
                    // low-speed BEMF lead damping to prevent `~5.7 Hz` Coulomb stick-slip under load.
                    crate::board::BoardVariant::ExtruderPancake022 => 1.0,
                    // `023` (`pos_kp=300`) gates standstill BEMF lead so `pos_kp * pos_err` never
                    // bypasses the speed loop into `vq_ff` at `0 rad/s`.
                    crate::board::BoardVariant::Nema17Axis023 => {
                        clamp_f32((abs_f32(self.spd_fdb_rad_s) - 2.0) * 0.25, 0.0, 1.0)
                    }
                };
                let lead_scale = clamp_f32((70.0 - abs_f32(dv)) * (1.0 / 35.0), 0.0, 1.0);
                self.spd_fdb_rad_s + 0.5 * dv * move_scale * lead_scale
            } else {
                self.spd_fdb_rad_s
            };
            let we = (STEPPER_POLE_PAIRS as f32) * wm_ff;
            // Use passive nominal loop resistance (`spec.effective_loop_r_ohm()` = `1.18 Ω` on `023`,
            // `2.40 Ω` on `022`) for `R * i` feedforward so low-current probe over-estimates
            // (`3.3–4.0 Ω` on `023`) never overdrive `vq_ff` into a standstill negative-resistance
            // limit cycle (`probation_vmax_v()` still uses `r_loop_eff_ohm`).
            let r = self.spec.effective_loop_r_ohm();
            let wl = we * self.spec.l_phase_h;
            vd_ff = fmsub_f32(r, self.id_ref_a, wl * self.iq_ref_a);
            vq_ff = fmadd_f32(
                r,
                self.iq_ref_a,
                fmadd_f32(wl, self.id_ref_a, self.spec.ke_v_s_rad * wm_ff),
            );
        }

        let raw_vmax = max_f32(vbus_v * 0.96, 1.0);
        let vmax = if self.probation_active {
            min_f32(raw_vmax, self.probation_vmax_v())
        } else {
            raw_vmax
        };
        self.cur_d_i_v = clamp_f32(self.cur_d_i_v, -vmax, vmax);
        self.cur_q_i_v = clamp_f32(self.cur_q_i_v, -vmax, vmax);

        let vd_raw = fmadd_f32(self.cur_kp, eff_err_d, self.cur_d_i_v + vd_ff);
        let vq_raw = fmadd_f32(self.cur_kp, eff_err_q, self.cur_q_i_v + vq_ff);
        if !vd_raw.is_finite() || !vq_raw.is_finite() {
            self.probation_trip_reason = 4;
            self.error_bits |= ERR_BIT_PHASE_RUNAWAY;
            return self.disarm_bridge_outputs();
        }
        let (vd, vq, v_util) = clamp_voltage_disk(vd_raw, vq_raw, vmax);
        if self.cur_kc > 0.0 && (vd != vd_raw || vq != vq_raw) {
            let aw_gain = clamp_f32(self.cur_kc, 0.0, 2.0) * 0.1;
            self.cur_d_i_v = clamp_f32(self.cur_d_i_v + aw_gain * (vd - vd_raw), -vmax, vmax);
            self.cur_q_i_v = clamp_f32(self.cur_q_i_v + aw_gain * (vq - vq_raw), -vmax, vmax);
        }
        // Zero-switching standstill deadband during `zazen`: when the axis is truly unloaded
        // and inside the H-bridge sub-deadtime voltage floor (`|vd|, |vq| < 0.12 V`, already
        // blanked by `194..525 ns` shoot-through deadtime), snap all 4 PWM legs statically to
        // `[ARR; 4]` (`0` switching transitions) with zero torque discontinuity! Any cogging,
        // gravity load, or step pulse immediately drives `|vq| >= 0.12 V` or `|iq_ref| >= 0.02 A`.
        let sub_deadtime_park = self.zazen_active
            && !self.probation_active
            && abs_f32(self.iq_ref_a) < 0.020
            && abs_f32(self.id_ref_a) < 0.015
            && abs_f32(vd) < 0.12
            && abs_f32(vq) < 0.12;
        self.zazen_pwm_parked = sub_deadtime_park;
        if sub_deadtime_park {
            self.v_utilization = 0.0;
            self.last_v_cmd_v = 0.0;
            return NEUTRAL_DUTIES_4PWM;
        }

        self.v_utilization = v_util;
        // Exact identity: `clamp_voltage_disk` clamped `|(vd, vq)|` to `vmax` (`>= 1.0`) and
        // returned `v_util = mag_raw / vmax`, eliminating a redundant second `hypot_f32`!
        self.last_v_cmd_v = min_f32(v_util, 1.0) * vmax;

        // Compensate `1.5 * INNER_LOOP_DT_S` (`52.5 us`) `TIM1` center-aligned shadow-register +
        // ZOH voltage application delay in Inverse Park so high-speed `100-200 rad/s` (`500-800 mm/s`
        // diagonal) commutation stays strictly orthogonal to the rotor `d`-axis (zero change at 0 rad/s).
        let elec_pwm_rad = fmadd_f32(
            (1.5 * INNER_LOOP_DT_S) * (STEPPER_POLE_PAIRS as f32),
            self.spd_fdb_rad_s,
            elec_rad,
        );
        let (sin_pwm, cos_pwm) = sin_cos_f32(elec_pwm_rad);
        let (va, vb_rot) = inv_park_2phase(vd, vq, sin_pwm, cos_pwm);
        let vb = vb_rot * phase_sign;
        // H-bridge deadtime compensation (`0.52% Vbus ~= 182 ns`):
        // - `023` (`cur_kp = 2.5 V/A`, CoreXY `pos_kp = 300`): wide `1.0 V` knee keeps zero-crossing
        //   small-signal gain near unity (`1.13x`), eliminating the `223 Hz` CoreXY standstill limit cycle.
        // - `022` (`cur_kp = 0.6 V/A`, `pos_kp = 100`): live-verified `250 mV` knee (`4.0/V`, `1.51x`)
        //   tightens extrusion tracking (`27.6 um` RMS live) without bare-rotor chatter.
        let (va_out, vb_out) = if self.en_ffd_uduq {
            let v_dt = 0.0052 * vbus_v;
            let dt_slope = match self.spec.variant {
                crate::board::BoardVariant::ExtruderPancake022 => 4.0,
                crate::board::BoardVariant::Nema17Axis023 => 1.0,
            };
            (
                fmadd_f32(v_dt, clamp_f32(va * dt_slope, -1.0, 1.0), va),
                fmadd_f32(v_dt, clamp_f32(vb * dt_slope, -1.0, 1.0), vb),
            )
        } else {
            (va, vb)
        };
        modulate_4pwm_duties(va_out, vb_out, vbus_v, TIM1_PWM_ARR)
    }

    fn evaluate_stall_and_protections(
        &mut self,
        pos_err: f32,
        omega_fdb: f32,
        z3_dist: f32,
        adc_rail_saturated: bool,
    ) {
        let i_mag = hypot_f32(self.id_fdb_a, self.iq_fdb_a);
        // 1. Hardware/software peak & continuous overcurrent
        if i_mag > self.protect_peak_cur_a * 1.25 {
            self.error_bits |= ERR_BIT_PEAK_OVERCURRENT;
        }
        // On `023` (`50 mOhm`, `+-1.65 A` ADC clip), `PrintProtection` caps `|iq_ref|` at
        // `i_cont_limit_a` (`4.0 A`), while the ADC clips at `1.65 A` per phase (`<= 2.33 A`
        // vector norm). Treat sustained rail-saturated saturation against the ceiling
        // (`hypot(id_ref, iq_ref) >= 0.98 * i_cont_limit_a`) as continuous overcurrent so a
        // locked/jammed `023` coil cannot thermally cook behind ADC clipping!
        let over_cont_limit = if adc_rail_saturated
            && matches!(self.spec.variant, crate::board::BoardVariant::Nema17Axis023)
        {
            i_mag > self.spec.i_cont_limit_a * 1.05
                || hypot_f32(self.id_ref_a, self.iq_ref_a) >= self.spec.i_cont_limit_a * 0.98
        } else {
            i_mag > self.spec.i_cont_limit_a * 1.05
        };
        if over_cont_limit {
            self.overcurrent_timer_s += OUTER_LOOP_DT_S;
            if self.overcurrent_timer_s >= self.spec.cont_oc_trip_s {
                self.error_bits |= ERR_BIT_CONT_OVERCURRENT;
            }
        } else {
            let decay_rate = self.spec.cont_oc_trip_s / max_f32(self.cont_oc_clear_time_s, 0.05);
            self.overcurrent_timer_s =
                max_f32(0.0, self.overcurrent_timer_s - decay_rate * OUTER_LOOP_DT_S);
        }

        // 2. Overspeed
        if abs_f32(omega_fdb) > self.spec.overspeed_limit_rad_s {
            self.overspeed_timer_s += OUTER_LOOP_DT_S;
            if self.overspeed_timer_s >= self.spec.overspeed_trip_s {
                self.error_bits |= ERR_BIT_OVERSPEED;
            }
        } else {
            self.overspeed_timer_s = 0.0;
        }

        // 3. Locked-rotor / stuck-encoder / phase-sign voltage runaway protection (`24 V` coil guard,
        //    essential on `022` where `track_err_limit_rad == 999.0`): even at full rated stall current,
        //    healthy winding `I * R_eff <= 6.0 V`. Sustaining `> 10.5 V` at `< 3.0 rad/s` for `>= 35 ms`
        //    indicates stuck SPI angle, inverted phase/commutation sign, or broken current feedback!
        if !self.probation_active && self.last_v_cmd_v > 10.5 && abs_f32(omega_fdb) < 3.0 {
            self.phase_runaway_timer_s += OUTER_LOOP_DT_S;
            if self.phase_runaway_timer_s >= 0.035 {
                self.probation_trip_reason = 3;
                self.error_bits |= ERR_BIT_PHASE_RUNAWAY;
            }
        } else if self.probation_active
            && self.stall_mode == StallPinMode::PrintProtection
            && (self.last_v_cmd_v >= self.probation_vmax_v() - 0.1
                || (abs_f32(pos_err) > 0.025
                    && abs_f32(self.iq_ref_a)
                        >= match self.spec.variant {
                            crate::board::BoardVariant::ExtruderPancake022 => 0.80,
                            crate::board::BoardVariant::Nema17Axis023 => 1.25,
                        }))
            && abs_f32(omega_fdb) < 1.5
        {
            self.phase_runaway_timer_s += OUTER_LOOP_DT_S;
            if self.phase_runaway_timer_s >= 0.045 {
                self.probation_trip_reason = 2;
                self.error_bits |= ERR_BIT_PHASE_RUNAWAY;
            }
        } else {
            self.phase_runaway_timer_s =
                max_f32(0.0, self.phase_runaway_timer_s - OUTER_LOOP_DT_S);
        }

        // 3. Supply voltage & MCU temperature warnings
        if self.vbus_v < self.spec.min_vbus_v {
            self.warning_bits |= WARN_BIT_UNDERVOLTAGE;
        }
        if self.mcu_temp_c > self.spec.max_mcu_temp_c {
            self.warning_bits |= WARN_BIT_OVERTEMP;
        }

        // 4. Mode-dependent `PB3` stall vs. print tracking-error trip
        match self.stall_mode {
            StallPinMode::HomingStall | StallPinMode::CutterStall => {
                let i_thresh = match self.stall_mode {
                    StallPinMode::HomingStall => self.stall_current_a * 0.82,
                    _ => self.cutter_current_a * 0.82,
                };
                let z3_thresh = max_f32(self.leso.b0_rad_s2_per_a * i_thresh * 0.85, 1200.0);
                let stalled = abs_f32(pos_err) >= self.stall_pos_err_rad
                    && (abs_f32(self.iq_fdb_a) >= i_thresh || abs_f32(z3_dist) > z3_thresh);
                if stalled {
                    self.stall_hold_timer_s += OUTER_LOOP_DT_S;
                    if self.stall_hold_timer_s >= 3.0 * OUTER_LOOP_DT_S {
                        self.pb3_stall_asserted = true;
                    }
                } else {
                    self.stall_hold_timer_s = 0.0;
                    self.pb3_stall_asserted = false;
                }
            }
            StallPinMode::PrintProtection => {
                if abs_f32(pos_err) > self.spec.track_err_limit_rad {
                    self.track_err_timer_s += OUTER_LOOP_DT_S;
                    if self.track_err_timer_s >= self.spec.track_err_trip_s {
                        self.error_bits |= ERR_BIT_TRACKING_ERROR;
                    }
                } else {
                    self.track_err_timer_s =
                        max_f32(0.0, self.track_err_timer_s - OUTER_LOOP_DT_S);
                }
                self.pb3_stall_asserted = self.error_bits != 0;
            }
        }
    }
}

/// 2x2 Extruder Servo Torque (`iq_e`) x `800 Hz` HX711 Nozzle Load-Cell Force (`F_nozzle`)
/// Rheology & Fault Fusion Classifier (Section 3.6 of `MOTOR-FOC-KINEMATICS-INTEGRATION.md`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExtruderRheologyDiagnosis {
    /// Both `iq_e` and `F_nozzle` track the nominal Carreau shear-thinning `Q^n` flow curve.
    HealthyShearThinningFlow,
    /// High extruder motor torque (`> 1.45x` expected) with low/dropping nozzle melt force (`< 0.65x`):
    /// friction/snag is occurring *upstream* of the melt zone (CFS buffer, PTFE tube, spool tangle).
    UpstreamFeedDragOrSnag,
    /// Both extruder motor torque AND nozzle compressive melt force exceed `1.45x` expected:
    /// partial nozzle clog, cold extrusion, or Z-too-low first-layer backpressure.
    DownstreamMeltClogOrColdNozzle,
    /// Sudden simultaneous drop in torque AND nozzle force accompanied by large motor position slip:
    /// hobbed drive gear stripped/ground a divot in the filament!
    DriveGearFilamentStrip,
}

pub fn classify_extruder_torque_vs_nozzle_force(
    measured_iq_a: f32,
    expected_iq_a: f32,
    measured_nozzle_force_n: f32,
    expected_nozzle_force_n: f32,
    pos_err_rad: f32,
) -> ExtruderRheologyDiagnosis {
    let iq_ratio = abs_f32(measured_iq_a) / max_f32(abs_f32(expected_iq_a), 0.05);
    let f_ratio = max_f32(measured_nozzle_force_n, 0.0) / max_f32(expected_nozzle_force_n, 0.25);
    let _ = copysign_f32(1.0, measured_iq_a);

    if iq_ratio < 0.45 && f_ratio < 0.45 && abs_f32(pos_err_rad) > 0.08 {
        ExtruderRheologyDiagnosis::DriveGearFilamentStrip
    } else if iq_ratio > 1.45 && f_ratio < 0.65 {
        ExtruderRheologyDiagnosis::UpstreamFeedDragOrSnag
    } else if iq_ratio > 1.45 && f_ratio > 1.45 {
        ExtruderRheologyDiagnosis::DownstreamMeltClogOrColdNozzle
    } else {
        ExtruderRheologyDiagnosis::HealthyShearThinningFlow
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn park_inv_park_and_4pwm_roundtrip_exact() {
        let (s, c) = sin_cos_f32(1.13);
        let (id, iq) = park_2phase(0.65, -0.42, s, c);
        let (ia2, ib2) = inv_park_2phase(id, iq, s, c);
        assert!((ia2 - 0.65).abs() < 1.0e-5);
        assert!((ib2 - (-0.42)).abs() < 1.0e-5);

        let duties = modulate_4pwm_duties(6.0, -4.5, 24.0, TIM1_PWM_ARR);
        let (va, vb) = duties_4pwm_to_phase_voltages(duties, 24.0, TIM1_PWM_ARR);
        assert!((va - 6.0).abs() < 0.02, "va={va}");
        assert!((vb - (-4.5)).abs() < 0.02, "vb={vb}");
    }

    #[test]
    fn voltage_ellipse_fwc_extends_high_speed_torque_and_tapers_corexy_diagonals() {
        let axis = BoardSpec::NEMA17_AXIS_023;
        // At low speed (`40 rad/s` ~= `127 mm/s` belt), full `4.0 A` is available with `id = 0`
        let (iq_low, id_low) = max_iq_and_opt_id_at_speed(&axis, 40.0, 24.5, 0.92);
        assert!((iq_low - 4.0).abs() < 1.0e-4 && id_low == 0.0);

        // At high speed (`190 rad/s` ~= `605 mm/s` belt = `428 mm/s` 45-deg diagonal),
        // negative-`id` FWC injects `id < -0.5 A` and yields substantially more `iq` than FWC-off!
        let (iq_fwc, id_fwc) = max_iq_and_opt_id_at_speed(&axis, 190.0, 24.5, 0.92);
        let mut no_fwc = axis;
        no_fwc.fwc_enabled = false;
        let (iq_nofwc, _) = max_iq_and_opt_id_at_speed(&no_fwc, 190.0, 24.5, 0.92);
        assert!(id_fwc < -0.5, "id_fwc={id_fwc}");
        assert!(
            iq_fwc > iq_nofwc + 0.5,
            "FWC must boost high-speed torque current: fwc={iq_fwc} vs no_fwc={iq_nofwc}"
        );

        // CoreXY Diamond + Voltage-Ellipse limits:
        // Pure orthogonal X move `(1, 0)` at `250 mm/s` unlocks `+41%` diamond boost (`~28,280 mm/s^2` from `20,000`),
        // whereas a `45°` diagonal `(0.707, 0.707)` at `700 mm/s` (`990 mm/s` single-belt = `311 rad/s`!)
        // smoothly tapers velocity and acceleration to prevent `24 V` saturation!
        let (v_orth, a_orth) = corexy_voltage_ellipse_limits(
            &axis, 1.0, 0.0, 250.0, 20_000.0, 24.5, 0.65, 1.4142, 0.92,
        );
        assert!((v_orth - 250.0).abs() < 0.1);
        assert!(a_orth > 26_000.0, "a_orth={a_orth}");

        let (v_diag_hi, a_diag_hi) = corexy_voltage_ellipse_limits(
            &axis, 0.7071, 0.7071, 950.0, 25_000.0, 24.5, 0.85, 1.4142, 0.76,
        );
        assert!(
            v_diag_hi < 950.0 || a_diag_hi < 25_000.0,
            "expected high-speed diagonal voltage-ellipse taper: v={v_diag_hi} a={a_diag_hi}"
        );
        // Verify live `138.1 rad/s` FWC prediction matches K2 Plus (`-0.213 A` measured on `F008` hardware)
        let (id_138, _) = solve_fwc_current_ref(&axis, 138.1, 0.25, 24.5);
        assert!(
            (id_138 - (-0.217)).abs() < 0.03,
            "id_138={id_138} should match live -0.213A"
        );
    }

    #[test]
    fn extruder_2x2_torque_vs_load_cell_rheology_classifier_separates_all_4_regimes() {
        assert_eq!(
            classify_extruder_torque_vs_nozzle_force(0.85, 0.80, 14.0, 13.5, 0.01),
            ExtruderRheologyDiagnosis::HealthyShearThinningFlow
        );
        assert_eq!(
            classify_extruder_torque_vs_nozzle_force(1.45, 0.80, 6.0, 13.5, 0.02),
            ExtruderRheologyDiagnosis::UpstreamFeedDragOrSnag
        );
        assert_eq!(
            classify_extruder_torque_vs_nozzle_force(1.50, 0.80, 24.0, 13.5, 0.03),
            ExtruderRheologyDiagnosis::DownstreamMeltClogOrColdNozzle
        );
        assert_eq!(
            classify_extruder_torque_vs_nozzle_force(0.20, 0.80, 3.0, 13.5, 0.25),
            ExtruderRheologyDiagnosis::DriveGearFilamentStrip
        );
        // Low flow (`<= 0.03 A` expected) returns HealthyShearThinningFlow safely
        assert_eq!(
            classify_extruder_torque_vs_nozzle_force(0.01, 0.01, 0.1, 0.1, 0.0),
            ExtruderRheologyDiagnosis::HealthyShearThinningFlow
        );
    }

    #[test]
    fn foc_const_ctor_protections_cutter_stall_and_disabled_ffd_branches_work() {
        let mut foc = FocController::new_const(BoardSpec::NEMA17_AXIS_023, 0.0, false);
        foc.en_ffd_idiq = false;
        foc.en_ffd_uduq = false;
        foc.use_step_edge_pll = false;

        // 1a. Frozen-rotor voltage runaway (`|v_cmd| > 10.5 V` @ `< 3 rad/s` for `>= 35 ms`) trips `ERR_BIT_PHASE_RUNAWAY`!
        for _ in 0..1_200 {
            let _ = foc.step_28k57(true, 0, 4.8, 0.0, 18.0, 120.0, 0, None);
        }
        assert_ne!(foc.warning_bits & WARN_BIT_UNDERVOLTAGE, 0);
        assert_ne!(foc.warning_bits & WARN_BIT_OVERTEMP, 0);
        assert_ne!(foc.error_bits & ERR_BIT_PHASE_RUNAWAY, 0);
        assert!(foc.pb3_stall_asserted);
        foc.clear_faults();
        assert_eq!(foc.error_bits, 0);
        assert_eq!(foc.warning_bits, 0);

        // 1b. Moving continuous overload (`4.8 A > 4.2 A` while spinning `> 3 rad/s` for `>= 1.0 s` = `28,572` inner ticks)
        let _ = foc.step_28k57(false, 0, 0.0, 0.0, 24.5, 35.0, 0, None);
        let mut enc_c = 0u32;
        for k in 0..29_000u32 {
            enc_c = (enc_c + 2) & 0x7FFF; // ~11 rad/s moving overload
            let steps_c = ((k * 2 * 3200) / 32768) as i64;
            let (s_e, c_e) = sin_cos_f32(
                (STEPPER_POLE_PAIRS as f32) * BoardSpec::encoder_15b_to_mech_rad(enc_c as u16),
            );
            let (ia_ol, ib_ol) = inv_park_2phase(0.0, 4.8, s_e, c_e);
            let _ = foc.step_28k57(true, enc_c as u16, ia_ol, ib_ol, 18.0, 120.0, steps_c, None);
        }
        assert_ne!(foc.warning_bits & WARN_BIT_UNDERVOLTAGE, 0);
        assert_ne!(foc.warning_bits & WARN_BIT_OVERTEMP, 0);
        assert_ne!(foc.error_bits & ERR_BIT_CONT_OVERCURRENT, 0);
        foc.clear_faults();
        assert_eq!(foc.error_bits, 0);
        assert_eq!(foc.warning_bits, 0);

        // 2. Peak overcurrent latches immediately & drives neutral unipolar PWM duties
        for _ in 0..4 {
            let _ = foc.step_28k57(true, 0, 8.0, 0.0, 24.5, 35.0, 0, None);
        }
        assert_ne!(foc.error_bits & ERR_BIT_PEAK_OVERCURRENT, 0);
        let neutral = foc.step_28k57(true, 0, 0.0, 0.0, 24.5, 35.0, 0, None);
        assert_eq!(neutral, NEUTRAL_DUTIES_4PWM);
        assert!(!foc.pb9_bridge_enabled);
        foc.clear_faults();

        // 3. Pure tracking-error trip (`pos_err = 1.18 rad > 0.30 rad` for `>= 0.10 s` = `2,858` inner ticks in `PrintProtection`)
        let saved_cur_ki = foc.cur_ki;
        foc.cur_ki = 0.0; // Keep voltage below 10.5 V so pure position tracking error trips first
        let _ = foc.step_28k57(false, 0, 0.0, 0.0, 24.5, 35.0, 0, None);
        let _ = foc.step_28k57(true, 0, 0.0, 0.0, 24.5, 35.0, 0, None);
        for _ in 0..3_200 {
            let _ = foc.step_28k57(true, 0, 0.0, 2.0, 24.5, 35.0, 600, None);
        }
        assert_ne!(foc.error_bits & ERR_BIT_TRACKING_ERROR, 0);
        foc.cur_ki = saved_cur_ki;
        foc.clear_faults();

        // 4. Overspeed trip (`|omega| > 314.16 rad/s` for `>= 0.10 s`)
        foc.spec.track_err_limit_rad = 999.0;
        let _ = foc.step_28k57(false, 0, 0.0, 0.0, 24.5, 35.0, 0, None);
        let _ = foc.step_28k57(true, 0, 0.0, 0.0, 24.5, 35.0, 0, None);
        let mut enc = 0u16;
        for _ in 0..3_200 {
            enc = (enc + 75) & 0x7FFF; // ~410 rad/s @ 28.571 kHz
            let _ = foc.step_28k57(true, enc, 0.0, 0.0, 24.5, 35.0, 0, None);
        }
        assert_ne!(foc.error_bits & ERR_BIT_OVERSPEED, 0);
        foc.clear_faults();
        foc.spec.track_err_limit_rad = 0.30;

        // 5. `CutterStall` mode asserts `PB3` after 3 outer ticks above `cutter_current_a * 0.82` (`ib = iq = 1.45 A` @ `elec_rad = 0`)
        foc.stall_mode = StallPinMode::CutterStall;
        let _ = foc.step_28k57(false, 0, 0.0, 0.0, 24.5, 35.0, 0, None);
        let _ = foc.step_28k57(true, 0, 0.0, 0.0, 24.5, 35.0, 0, None);
        for _ in 0..32 {
            let _ = foc.step_28k57(true, 0, 0.0, 1.45, 24.5, 35.0, 100, None);
        }
        assert!(foc.pb3_stall_asserted);
        // `clear_faults` in CutterStall preserves stall pin until retract clears tracking error
        foc.clear_faults();
        for _ in 0..28 {
            let _ = foc.step_28k57(true, 0, 0.0, 0.0, 24.5, 35.0, 0, None);
        }
        assert!(!foc.pb3_stall_asserted);

        // 6. Voltage-circle boundary regimes, pure-Z CoreXY move, StepEdgePll glitch/decay, LESO z3k,
        //    encoder mutation, hardware ADC rail short, UVLO/OVLO, probation graduation, and NaN guard!
        let axis = BoardSpec::NEMA17_AXIS_023;
        let mut no_fwc = axis;
        no_fwc.fwc_enabled = false;
        assert_eq!(max_iq_and_opt_id_at_speed(&no_fwc, 900.0, 24.0, 0.76), (0.0, 0.0));
        let mut low_ilim = axis;
        low_ilim.i_peak_limit_a = 0.8;
        low_ilim.i_cont_limit_a = 0.8;
        assert_eq!(max_iq_and_opt_id_at_speed(&low_ilim, 3500.0, 2.0, 0.50), (0.0, -0.8));
        assert_eq!(max_iq_and_opt_id_at_speed(&axis, 3500.0, 0.1, 0.50).0, 0.0);
        let _ = max_iq_and_opt_id_at_speed(&axis, 260.0, 24.0, 0.76);
        let _ = solve_fwc_current_ref(&axis, 240.0, 3.8, 16.5);
        assert_eq!(
            corexy_voltage_ellipse_limits(&axis, 0.0, 0.0, 120.0, 5000.0, 24.5, 0.65, 1.4, 0.76),
            (120.0, 5000.0)
        );
        assert_eq!(modulate_4pwm_duties(f32::NAN, f32::NAN, 24.0, TIM1_PWM_ARR), NEUTRAL_DUTIES_4PWM);

        let mut pll = StepEdgePll::new(900.0);
        let _ = pll.update_outer_tick(1, None, OUTER_LOOP_DT_S);
        let _ = pll.update_outer_tick(2, Some(1000), OUTER_LOOP_DT_S);
        let _ = pll.update_outer_tick(3, Some(1005), OUTER_LOOP_DT_S); // <= 20-cycle glitch rejected
        let _ = pll.update_outer_tick(5, Some(5000), OUTER_LOOP_DT_S);
        for _ in 0..80 {
            let _ = pll.update_outer_tick(5, None, OUTER_LOOP_DT_S); // idle decay to 0
        }
        assert!(abs_f32(pll.omega_hat_rad_s) < 0.01);

        // UVLO (`12 V < 16 V`) & OVLO (`34 V > 30 V`) disarm bridge immediately
        let mut g = FocController::new(BoardSpec::EXTRUDER_PANCAKE_022, 0.0, true);
        g.leso.z3_comp_gain = 0.35;
        g.en_ffd_uduq = true;
        g.en_ffd_idiq = false;
        g.trace_ring.arm(1, false);
        assert_eq!(g.step_28k57(true, 0, 0.0, 0.0, 12.0, 35.0, 0, None), NEUTRAL_DUTIES_4PWM);
        assert!(!g.pb9_bridge_enabled);
        assert_eq!(g.step_28k57(true, 0, 0.0, 0.0, 34.0, 35.0, 0, None), NEUTRAL_DUTIES_4PWM);
        assert!(!g.pb9_bridge_enabled);
        // While disarmed (PB5 high), encoder feedback angle still updates for telemetry (`0x05`/`0x10`)
        // and any latched `zazen` hold state / timer clears so re-enable begins at `1.0x` stiffness.
        g.zazen_active = true;
        g.still_timer_s = 2.0;
        assert_eq!(g.step_28k57(false, 20_687, 0.0, 0.0, 24.5, 35.0, 0, None), NEUTRAL_DUTIES_4PWM);
        assert!(!g.zazen_active && g.still_timer_s == 0.0);
        assert_eq!(BoardSpec::mech_rad_to_encoder_15b(g.pos_fdb_unwrapped_rad), 20_687);
        assert_eq!(g.spd_fdb_rad_s, 0.0);

        // Encoder single-tick mutation (`> 0.35 rad` jump for 2 ticks) trips `ERR_BIT_ENCODER_MUTATION`
        let _ = g.step_28k57(true, 100, 0.0, 0.0, 24.5, 35.0, 0, None);
        let _ = g.step_28k57(true, 9000, 0.0, 0.0, 24.5, 35.0, 0, None);
        let _ = g.step_28k57(true, 9000, 0.0, 0.0, 24.5, 35.0, 0, None);
        assert_ne!(g.error_bits & ERR_BIT_ENCODER_MUTATION, 0);
        g.clear_faults();

        // Hardware ADC rail short (`adc_rail_saturated = true` for 3 ticks) trips `ERR_BIT_HW_OVERCURRENT`
        for _ in 0..3 {
            let _ = g.step_28k57_with_adc_sat(true, 100, 3.95, 0.0, true, 24.5, 35.0, 0, None);
        }
        assert_ne!(g.error_bits & ERR_BIT_HW_OVERCURRENT, 0);
        g.clear_faults();

        // Circle-1 x Circle-2 voltage-current intersection (`40..95 rad/s`), zero-BEMF (`0 rad/s`),
        // enclosed current circle (`8 rad/s`), CoreXY voltage-ellipse binary search, and NaN output guard!
        let _ = max_iq_and_opt_id_at_speed(&axis, 0.0, 24.0, 0.76);
        let _ = max_iq_and_opt_id_at_speed(&axis, 8.0, 24.0, 0.76);
        let (iq_int, id_int) = max_iq_and_opt_id_at_speed(&axis, 65.0, 24.0, 0.76);
        assert!(iq_int > 1.0 && id_int <= 0.0);
        let (v_taper, a_taper) =
            corexy_voltage_ellipse_limits(&no_fwc, 1.0, 1.0, 1800.0, 30000.0, 18.0, 0.65, 1.4, 0.55);
        assert!(v_taper < 1800.0 && a_taper >= 500.0);
        g.cur_kp = f32::NAN;
        assert_eq!(g.step_28k57(true, 100, 0.0, 0.0, 24.5, 35.0, 0, None), NEUTRAL_DUTIES_4PWM);
        assert_ne!(g.error_bits & ERR_BIT_PHASE_RUNAWAY, 0);

        // 7. Full FWC Circle-1 x Circle-2 sweep, `normalize_turns_rad` edge cases, and probation runaway timeout
        assert_eq!(normalize_turns_rad(5, f32::NAN), (5, 0.0));
        let (t_up, r_up) = normalize_turns_rad(0, 3.5 * TAU);
        assert!(t_up == 3 && (0.0..TAU).contains(&r_up));
        let (t_dn, r_dn) = normalize_turns_rad(2, -1.25 * TAU);
        assert!(t_dn == 0 && (0.0..TAU).contains(&r_dn));
        assert_eq!(normalize_turns_rad(0, TAU), (1, 0.0));

        // Sweep omega & Vbus so `max_iq_and_opt_id_at_speed` traverses Circle-1 x Circle-2 intersection
        for &vbus in &[14.0_f32, 18.0, 24.0] {
            for step in (60..=400).step_by(10) {
                let (iq_lim, id_lim) = max_iq_and_opt_id_at_speed(&axis, step as f32, vbus, 0.76);
                assert!(iq_lim.is_finite() && id_lim.is_finite() && id_lim <= 0.0);
            }
        }
        // Explicitly exercise the high-speed Circle-1 x Circle-2 intersection where unconstrained `iq`
        // falls outside current circle (`id_uncon^2 + iq_at_id_c^2 > i_lim^2`)
        let mut high_ke = axis;
        high_ke.ke_v_s_rad = 0.08;
        high_ke.l_phase_h = 0.001;
        high_ke.i_peak_limit_a = 1.5;
        high_ke.i_cont_limit_a = 1.5;
        for w in (30..=260).step_by(5) {
            let (iq_x, id_x) = max_iq_and_opt_id_at_speed(&high_ke, w as f32, 24.0, 0.76);
            assert!(iq_x >= 0.0 && id_x <= 0.0);
        }

        // Probation locked-rotor runaway timeout (`last_v_cmd_v >= 4.4 && |omega| < 1.5` for `>= 45 ms`)
        let mut prob = FocController::new(BoardSpec::EXTRUDER_PANCAKE_022, 0.0, false);
        prob.probation_active = true;
        let _ = prob.step_28k57(true, 100, 0.0, 0.0, 24.5, 35.0, 0, None);
        for _ in 0..1500 {
            let _ = prob.step_28k57(true, 100, 0.0, 0.0, 24.5, 35.0, 400, None);
        }
        assert_ne!(prob.error_bits & ERR_BIT_PHASE_RUNAWAY, 0);
        prob.clear_faults();
        assert_eq!(prob.probation_work_a_rad, 0.0);

        // 8. `zazen` sub-deadtime zero-switching standstill deadband: parks PWM at `[2520; 4]`
        //    with zero switching transitions when unloaded & `|vd|, |vq| < 0.12 V`, and exits
        //    immediately (`< 35 µs`) on any step pulse or load!
        let mut zp = FocController::new(BoardSpec::NEMA17_AXIS_023, 0.0, false);
        zp.spec.zazen_trigger_s = 0.005;
        let mut last_ccr = NEUTRAL_DUTIES_4PWM;
        for _ in 0..400 {
            last_ccr = zp.step_28k57(true, 1000, 0.001, -0.001, 24.5, 35.0, 0, None);
        }
        assert!(zp.zazen_active, "expected zazen active after standstill");
        assert!(zp.zazen_pwm_parked, "expected zazen_pwm_parked while unloaded & sub-deadtime");
        assert_eq!(last_ccr, NEUTRAL_DUTIES_4PWM);
        assert_eq!(zp.v_utilization, 0.0);
        // Any step motion immediately exits zazen_pwm_parked and energizes windings!
        let mut active_ccr = NEUTRAL_DUTIES_4PWM;
        for s in 1..=20 {
            active_ccr = zp.step_28k57(true, 1000, 0.0, 0.0, 24.5, 35.0, s, None);
        }
        assert!(!zp.zazen_pwm_parked, "motion must immediately exit zazen_pwm_parked");
        assert_ne!(active_ccr, NEUTRAL_DUTIES_4PWM);
    }
}
