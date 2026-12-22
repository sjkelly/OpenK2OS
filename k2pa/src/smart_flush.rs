//! Stage-1 Instrumented Chute Staircase Rheology Solver (`SMART_PRIME_CAL` Stage 1).
//!
//! Converts the existing post-mesh `90 mm` `_CREALITY_FLUSH` over the rear purge chute
//! into a zero-extra-waste multi-rate step-up / step-down extrusion staircase logged by
//! the nozzle strain-gauge load cell (`nozzle_mcu` HX711/CS1237):
//! - Subtracts linear thermal baseline drift between pre-flush and post-flush rest windows.
//! - Fits the Ostwald-de Waele shear-thinning power law `F(Q) = K * Q^n` across steady
//!   flow plateaus (`n in [0.45, 1.0]`).
//! - Extracts low-flow and high-flow exponential pressure relaxation time constants
//!   `\tau_{low}`, `\tau_{high}` via bounded Brent optimization.
//! - Detects extruder gear slip / melt ceiling (`step_released` force drop or slope knee)
//!   to compute a safe `SET_MAX_FLOW` cap.
//! - Counts sharp negative pressure-drop spikes during steady plateaus as a wet-filament
//!   steam-pop diagnostic.

use serde::{Deserialize, Serialize};

use crate::pyfmt::{py_round, Json};
use crate::stats::{brent_minimize_bounded, median, std_dev};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StaircasePlanConfig {
    /// Flush filament length excluding `pre_extrude_mm` retraction recovery (default `90.0 mm`).
    pub total_length_mm: f64,
    /// Retraction recovery lead-in length (default `5.0 mm`, matching `_CREALITY_FLUSH PRE=5`).
    pub pre_extrude_mm: f64,
    /// Nozzle orifice diameter (mm, default `0.4`).
    pub nozzle_diameter_mm: f64,
    /// Filament cross-sectional area (mm^2, default `2.405281875` for `1.75 mm`).
    pub filament_area_mm2: f64,
    /// Optional soft-filament flow cap (mm^3/s; `0.0` = uncapped standard material).
    pub soft_flow_cap_mm3_s: f64,
}

impl Default for StaircasePlanConfig {
    fn default() -> Self {
        let r = 0.5 * 1.75;
        Self {
            total_length_mm: 90.0,
            pre_extrude_mm: 5.0,
            nozzle_diameter_mm: 0.4,
            filament_area_mm2: std::f64::consts::PI * r * r,
            soft_flow_cap_mm3_s: 0.0,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StaircasePlannedSegment {
    pub label: String,
    pub length_mm: f64,
    pub flow_mm3_s: f64,
    pub speed_mm_s: f64,
    pub duration_s: f64,
    pub is_step_pulse: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StaircaseFlushPlan {
    pub total_extrude_mm: f64,
    pub total_duration_s: f64,
    pub base_flow_mm3_s: f64,
    pub segments: Vec<StaircasePlannedSegment>,
}

/// Build a zero-extra-waste staircase flush schedule summing strictly to
/// `cfg.pre_extrude_mm + cfg.total_length_mm`.
pub fn plan_staircase_flush(cfg: &StaircasePlanConfig) -> StaircaseFlushPlan {
    let area = cfg.filament_area_mm2.max(0.5);
    let total_flush = cfg.total_length_mm.max(20.0);
    let pre = cfg.pre_extrude_mm.max(0.0);
    let area_scale = ((cfg.nozzle_diameter_mm.max(0.2) / 0.4).powi(2)).clamp(0.5, 2.25);

    let max_q = if cfg.soft_flow_cap_mm3_s > 0.5 {
        cfg.soft_flow_cap_mm3_s
    } else {
        (24.0 * area_scale).min(36.0)
    };
    let (base_q, pulse_qs, anchor_frac, pulse_fracs, dwell_frac): (
        f64,
        Vec<f64>,
        f64,
        Vec<f64>,
        f64,
    ) = if total_flush >= 105.0 {
        // 5-pulse extended laminar staircase (`120 mm` default): guarantees 3-4 clean laminar
        // plateaus below typical PETG cold-core knees (~15-18 mm^3/s), a long post-M109 ooze
        // refill anchor (~22 mm with PRE=5), and generous settled return dwells (~2.6 s each)
        // for unbiased low-flow anchoring and clean bi-exponential Maxwell tails.
        // Fractions sum strictly to 1.000000:
        //   0.140 + (0.115 + 0.140 + 0.155 + 0.175 + 0.185) + 5 * 0.018 = 0.140 + 0.770 + 0.090 = 1.00!
        let bq = (2.0 * area_scale.sqrt()).min(0.45 * max_q).max(0.8);
        let pqs = vec![
            (bq + 0.15 * (max_q - bq)).max(bq + 0.4),
            (bq + 0.31 * (max_q - bq)).max(bq + 0.8),
            (bq + 0.49 * (max_q - bq)).max(bq + 1.2),
            (bq + 0.71 * (max_q - bq)).max(bq + 1.6),
            max_q.max(bq + 2.0),
        ];
        (bq, pqs, 0.140, vec![0.115, 0.140, 0.155, 0.175, 0.185], 0.018)
    } else {
        // Compact 4-pulse zero-extra-waste staircase (`90 mm` legacy budget):
        //   0.12 + (0.14 + 0.20 + 0.22 + 0.26) + 4 * 0.015 = 0.12 + 0.82 + 0.06 = 1.00!
        let bq = (2.4 * area_scale.sqrt()).min(0.45 * max_q).max(0.8);
        let pqs = vec![
            (bq + 0.22 * (max_q - bq)).max(bq + 0.4),
            (bq + 0.48 * (max_q - bq)).max(bq + 0.8),
            (bq + 0.74 * (max_q - bq)).max(bq + 1.2),
            max_q.max(bq + 1.6),
        ];
        (bq, pqs, 0.120, vec![0.14, 0.20, 0.22, 0.26], 0.015)
    };

    let anchor_len = pre + anchor_frac * total_flush;
    let dwell_len = dwell_frac * total_flush;

    let mut segments = Vec::with_capacity(1 + 2 * pulse_qs.len());
    let mut push_seg = |label: String, len: f64, q: f64, is_pulse: bool| {
        let spd = (q / area).max(0.1);
        let dur = len / spd;
        segments.push(StaircasePlannedSegment {
            label,
            length_mm: len,
            flow_mm3_s: q,
            speed_mm_s: spd,
            duration_s: dur,
            is_step_pulse: is_pulse,
        });
    };

    push_seg("base_anchor".into(), anchor_len, base_q, false);
    for (idx, (&q_p, &frac)) in pulse_qs.iter().zip(pulse_fracs.iter()).enumerate() {
        push_seg(format!("pulse_{}", idx + 1), frac * total_flush, q_p, true);
        push_seg(format!("return_{}", idx + 1), dwell_len, base_q, false);
    }

    // Absorb any sub-ULP rounding residual onto the final pulse so total length is bit-exact.
    let target_total = pre + total_flush;
    let cur_sum: f64 = segments.iter().map(|s| s.length_mm).sum();
    let diff = target_total - cur_sum;
    if diff.abs() > 0.0 && segments.len() >= 2 {
        let last_idx = segments.len() - 2;
        let last_pulse = &mut segments[last_idx];
        last_pulse.length_mm += diff;
        last_pulse.duration_s = last_pulse.length_mm / last_pulse.speed_mm_s;
    }

    let total_extrude_mm = segments.iter().map(|s| s.length_mm).sum();
    let total_duration_s = segments.iter().map(|s| s.duration_s).sum();

    StaircaseFlushPlan {
        total_extrude_mm,
        total_duration_s,
        base_flow_mm3_s: base_q,
        segments,
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StaircaseStepWindow {
    pub label: String,
    pub flow_mm3_s: f64,
    pub t_start: f64,
    pub t_end: f64,
    pub is_step_pulse: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StaircaseAnalyzeInput {
    /// Timestamped load-cell samples `(print_time_s, raw_counts)`.
    pub samples: Vec<(f64, f64)>,
    /// Commanded step windows in `print_time` seconds.
    pub windows: Vec<StaircaseStepWindow>,
    /// Optional pre-flush rest window `[t0, t1]`.
    pub rest_before: Option<(f64, f64)>,
    /// Optional post-flush rest window `[t0, t1]`.
    pub rest_after: Option<(f64, f64)>,
    /// Filament cross-sectional area (mm^2, default `2.405281875`).
    #[serde(default = "default_filament_area")]
    pub filament_area_mm2: f64,
    /// Reference volumetric flow `Q_ref` (mm^3/s, default `4.8`) defining `pa_ref_vel = Q_ref / A_f`.
    #[serde(default = "default_ref_flow")]
    pub ref_flow_mm3_s: f64,
}

fn default_filament_area() -> f64 {
    std::f64::consts::PI * 0.875 * 0.875
}

fn default_ref_flow() -> f64 {
    4.8
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StaircaseStepSummary {
    pub label: String,
    pub flow_mm3_s: f64,
    pub sample_count: usize,
    pub steady_force: f64,
    pub peak_force: f64,
    pub tau_s: Option<f64>,
    pub step_released: bool,
    pub pop_spikes: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StaircaseRheologyResult {
    pub ok: bool,
    pub reason: Option<String>,
    /// Fitted Ostwald-de Waele shear-thinning exponent `n in [0.45, 1.0]`.
    pub pa_exponent: f64,
    /// Onset reference filament velocity `v_c = Q_ref / A_f` (mm/s of filament).
    pub pa_ref_vel: f64,
    /// Low-flow chute pressure relaxation time constant `\tau_{low}` (s, raw chute PA prior `k_0`).
    pub chute_pa_k0: f64,
    /// High-flow chute pressure relaxation time constant `\tau_{high}` (s), if available.
    pub tau_high_s: Option<f64>,
    /// Step-down / post-flush pressure decompression time constant `\tau_{decay}` (s), if available.
    #[serde(default)]
    pub tau_decay_s: Option<f64>,
    /// Recommended 2-state viscoelastic slow PA smoothing window (s, `in [0.065, 0.160]`) when
    /// bi-exponential Maxwell relaxation significantly outperforms single-exponential decay.
    #[serde(default)]
    pub ve_slow_smooth_s: Option<f64>,
    /// Slow viscoelastic PA mode weight `\alpha_{ve} in [0.0, 0.40]` (`0.0` = single-state PA).
    #[serde(default)]
    pub ve_slow_weight: f64,
    /// Viscoelastic decompression lead/lag time `\delta t_{ve}` (s, `in [-0.022, +0.022]`).
    #[serde(default)]
    pub ve_lead_s: f64,
    /// Detected safe continuous volumetric flow ceiling (mm^3/s) if slip or melt knee occurred.
    pub melt_ceiling_mm3_s: Option<f64>,
    /// Detected cold-core super-linear melt knee (mm^3/s) where nozzle force bends >35% above
    /// laminar shear-thinning `K * Q^n` due to unmelted filament core reaching the orifice.
    #[serde(default)]
    pub cold_core_knee_mm3_s: Option<f64>,
    /// Highest non-slipped tested volumetric flow rate (mm^3/s).
    pub max_clean_flow_mm3_s: f64,
    /// Log-log power-law goodness of fit `R^2 in [0, 1]`.
    pub r_squared: f64,
    /// Overall solver confidence in `[0, 1]`.
    pub confidence: f64,
    /// Baseline thermal drift rate (counts/s) subtracted across the staircase.
    pub drift_rate_counts_per_s: f64,
    /// Resting load-cell baseline at staircase start (raw 24-bit HX711 counts).
    #[serde(default)]
    pub rest_raw_counts: f64,
    /// Sign multiplier (`+1.0` or `-1.0`) mapping `polarity * (raw - rest)` to positive compression counts.
    #[serde(default = "default_polarity")]
    pub force_polarity: f64,
    /// Fitted Ostwald-de Waele force scale `K` in raw HX711 counts (`F_hat(Q) = K * Q^pa_exponent`).
    #[serde(default)]
    pub force_k_counts: f64,
    /// Resting RMS noise floor in raw HX711 counts.
    #[serde(default)]
    pub noise_counts: f64,
    /// Total sharp negative pressure-drop transients (steam pops from wet filament).
    pub moisture_pop_count: usize,
    pub wet_filament_warning: bool,
    pub steps: Vec<StaircaseStepSummary>,
}

fn default_polarity() -> f64 {
    1.0
}

fn median_in_window(samples: &[(f64, f64)], t0: f64, t1: f64) -> Option<(f64, f64, f64)> {
    let mut vals = Vec::new();
    let mut ts = Vec::new();
    for &(t, v) in samples {
        if t >= t0 && t <= t1 && t.is_finite() && v.is_finite() {
            ts.push(t);
            vals.push(v);
        }
    }
    if vals.len() < 3 {
        return None;
    }
    let med = median(&vals);
    let robust_sd = mad(&vals, med);
    let sd = if robust_sd > 0.0 {
        robust_sd
    } else {
        std_dev(&vals)
    };
    Some((median(&ts), med, sd))
}

fn mad(vals: &[f64], med: f64) -> f64 {
    if vals.is_empty() {
        return 0.0;
    }
    let mut devs: Vec<f64> = vals.iter().map(|&v| (v - med).abs()).collect();
    1.4826 * median(&mut devs)
}

/// Reject isolated raw HX711 ready-edge bit-glitches (`0` / `8_388_607`) inside a step transient
/// without distorting genuine exponential rise/decay or polymer overshoot.
fn sanitize_transient_pts(
    pts: &[(f64, f64)],
    y0: f64,
    y1: f64,
    noise_floor: f64,
) -> Vec<(f64, f64)> {
    let amp = (y1 - y0).abs();
    let y_lo = y0.min(y1);
    let y_hi = y0.max(y1);
    let margin = (0.75 * amp).max(8.0 * noise_floor);
    pts.iter()
        .copied()
        .filter(|&(_, y)| y >= y_lo - margin && y <= y_hi + margin)
        .collect()
}

/// Fit first-order exponential rise or decay with dead-time `t_d`:
/// `y(t) = y0 + (y1 - y0) * (1 - exp(-(dt - t_d) / tau))` for `dt > t_d`
/// over `pts` (`(t - t_start, force)`) using bounded Brent optimization on `tau in [0.006, 0.300]`.
fn fit_step_tau(pts: &[(f64, f64)], y0: f64, y1: f64) -> Option<f64> {
    let amp = y1 - y0;
    if pts.len() < 5 || amp.abs() < 1.0e-3 {
        return None;
    }
    let mut best_overall_sse = f64::INFINITY;
    let mut best_overall_tau = 0.040;
    for &t_d in &[-0.010, -0.005, 0.0, 0.005, 0.010, 0.018, 0.028] {
        let (tau_cand, sse_cand, _) = brent_minimize_bounded(
            |tau: f64| {
                let inv_tau = 1.0 / tau.max(1.0e-4);
                let mut sse = 0.0;
                for &(dt, y) in pts {
                    let u = dt - t_d;
                    let pred = if u <= 0.0 {
                        y0
                    } else {
                        y0 + amp * (1.0 - (-u * inv_tau).exp())
                    };
                    let e = y - pred;
                    sse += e * e;
                }
                sse
            },
            0.006,
            0.300,
            1.0e-4,
            60,
        );
        if sse_cand < best_overall_sse {
            best_overall_sse = sse_cand;
            best_overall_tau = tau_cand;
        }
    }
    let rms = (best_overall_sse / (pts.len() as f64)).sqrt();
    if rms > 0.45 * amp.abs() || !(0.007..=0.295).contains(&best_overall_tau) {
        None
    } else {
        Some(best_overall_tau)
    }
}

/// Fit 2-state Maxwell viscoelastic step-down relaxation:
/// `y(dt) = y1 + (y0 - y1) * [(1 - alpha) * exp(-u / tau_fast) + alpha * exp(-u / tau_slow)]`
/// solving `alpha in [0.0, 0.40]` in closed form and requiring >= 10% SSE improvement over the
/// best single-exponential decay to avoid overfitting noise on 1-mode Newtonian melts.
fn fit_biexp_viscoelastic_decay(
    pts: &[(f64, f64)],
    y0: f64,
    y1: f64,
    tau_fast_anchor: f64,
) -> Option<(f64, f64)> {
    let amp = y0 - y1;
    if pts.len() < 12 || amp <= 1.0e-3 {
        return None;
    }
    let span_dt = pts.last().map(|p| p.0).unwrap_or(0.0) - pts.first().map(|p| p.0).unwrap_or(0.0);
    if span_dt < 0.32 {
        return None;
    }

    // Normalized relaxation fraction `r_i = (y_i - y1) / (y0 - y1)` decaying `1.0 -> 0.0`
    let norm_pts: Vec<(f64, f64)> = pts.iter().map(|&(dt, y)| (dt, (y - y1) / amp)).collect();
    let tds = [-0.005, 0.0, 0.005, 0.012, 0.020];

    // 1. Best single-exponential normalized SSE baseline
    let mut sse_1 = f64::INFINITY;
    for &t_d in &tds {
        let (_, sse_cand, _) = brent_minimize_bounded(
            |tau: f64| {
                let inv_tau = 1.0 / tau.max(1.0e-4);
                let mut sse = 0.0;
                for &(dt, r) in &norm_pts {
                    let pred = if dt <= t_d {
                        1.0
                    } else {
                        (-(dt - t_d) * inv_tau).exp()
                    };
                    let e = r - pred;
                    sse += e * e;
                }
                sse
            },
            0.006,
            0.300,
            1.0e-4,
            60,
        );
        if sse_cand < sse_1 {
            sse_1 = sse_cand;
        }
    }

    // 2. Bi-exponential Maxwell search with exact closed-form bounded `alpha in [0.0, 0.40]`
    let anchor = tau_fast_anchor.clamp(0.010, 0.055);
    let fast_cands = [
        (0.60 * anchor).clamp(0.008, 0.050),
        (0.80 * anchor).clamp(0.008, 0.052),
        anchor,
        (1.20 * anchor).clamp(0.010, 0.058),
    ];

    let eval_alpha_and_sse = |t_d: f64, tau_f: f64, tau_s: f64| -> (f64, f64) {
        let inv_f = 1.0 / tau_f.max(1.0e-4);
        let inv_s = 1.0 / tau_s.max(1.0e-4);
        let mut num = 0.0;
        let mut den = 0.0;
        for &(dt, r) in &norm_pts {
            if dt > t_d {
                let u = dt - t_d;
                let ef = (-u * inv_f).exp();
                let es = (-u * inv_s).exp();
                let diff = es - ef;
                num += (r - ef) * diff;
                den += diff * diff;
            }
        }
        let alpha = if den > 1.0e-12 {
            (num / den).clamp(0.0, 0.40)
        } else {
            0.0
        };
        let mut sse = 0.0;
        for &(dt, r) in &norm_pts {
            let pred = if dt <= t_d {
                1.0
            } else {
                let u = dt - t_d;
                let ef = (-u * inv_f).exp();
                let es = (-u * inv_s).exp();
                ef + alpha * (es - ef)
            };
            let e = r - pred;
            sse += e * e;
        }
        (alpha, sse)
    };

    let mut best_sse_2 = f64::INFINITY;
    let mut best_tau_slow = 0.100;
    let mut best_alpha = 0.0;

    for &t_d in &tds {
        for &tau_f in &fast_cands {
            let slow_lo = (2.2 * tau_f).max(0.055);
            if slow_lo >= 0.230 {
                continue;
            }
            let (tau_s_cand, sse_cand, _) = brent_minimize_bounded(
                |tau_s: f64| eval_alpha_and_sse(t_d, tau_f, tau_s).1,
                slow_lo,
                0.240,
                1.0e-4,
                50,
            );
            if sse_cand < best_sse_2 {
                let (alpha_cand, sse_exact) = eval_alpha_and_sse(t_d, tau_f, tau_s_cand);
                best_sse_2 = sse_exact;
                best_tau_slow = tau_s_cand;
                best_alpha = alpha_cand;
            }
        }
    }

    let rms_2 = (best_sse_2 / (norm_pts.len() as f64)).sqrt();
    if best_alpha >= 0.06 && best_sse_2 < 0.90 * sse_1 && rms_2 < 0.35 {
        Some((best_tau_slow, best_alpha))
    } else {
        None
    }
}

pub fn analyze_staircase_flush(input: &StaircaseAnalyzeInput) -> StaircaseRheologyResult {
    let area = input.filament_area_mm2.max(0.5);
    let pa_ref_vel = py_round((input.ref_flow_mm3_s.max(0.5)) / area, 4);
    let fail = |reason: String| StaircaseRheologyResult {
        ok: false,
        reason: Some(reason),
        pa_exponent: 1.0,
        pa_ref_vel,
        chute_pa_k0: 0.040,
        tau_high_s: None,
        tau_decay_s: None,
        ve_slow_smooth_s: None,
        ve_slow_weight: 0.0,
        ve_lead_s: 0.0,
        melt_ceiling_mm3_s: None,
        cold_core_knee_mm3_s: None,
        max_clean_flow_mm3_s: 0.0,
        r_squared: 0.0,
        confidence: 0.0,
        drift_rate_counts_per_s: 0.0,
        rest_raw_counts: 0.0,
        force_polarity: 1.0,
        force_k_counts: 0.0,
        noise_counts: 0.0,
        moisture_pop_count: 0,
        wet_filament_warning: false,
        steps: Vec::new(),
    };

    if input.samples.len() < 20 || input.windows.is_empty() {
        return fail("insufficient load-cell samples or step windows".into());
    }

    let mut sorted = input.samples.clone();
    sorted.retain(|&(t, v)| t.is_finite() && v.is_finite());
    sorted.sort_by(|a, b| a.0.total_cmp(&b.0));
    if sorted.len() < 20 {
        return fail("insufficient finite load-cell samples".into());
    }

    let first_t = sorted.first().unwrap().0;
    let last_t = sorted.last().unwrap().0;
    let win_start = input
        .windows
        .iter()
        .map(|w| w.t_start)
        .fold(f64::INFINITY, f64::min);
    let win_end = input
        .windows
        .iter()
        .map(|w| w.t_end)
        .fold(f64::NEG_INFINITY, f64::max);

    let rb = input
        .rest_before
        .and_then(|(a, b)| median_in_window(&sorted, a, b))
        .or_else(|| median_in_window(&sorted, first_t, win_start));
    let ra = input
        .rest_after
        .and_then(|(a, b)| median_in_window(&sorted, a, b))
        .or_else(|| median_in_window(&sorted, win_end, last_t));

    let (t0_base, v0_base, noise_sd, drift_rate) = match (rb, ra) {
        (Some((tb, vb, sdb)), Some((ta, va, sda))) if (ta - tb).abs() > 0.5 => {
            let rest_sd = if sdb > 0.0 && sda > 0.0 {
                sdb.min(sda)
            } else {
                sdb.max(sda)
            };
            (tb, vb, rest_sd, (va - vb) / (ta - tb))
        }
        (Some((tb, vb, sdb)), _) => (tb, vb, sdb, 0.0),
        (None, Some((ta, va, sda))) => (ta, va, sda, 0.0),
        (None, None) => {
            let n_head = (sorted.len() / 10).max(3);
            let head_vals: Vec<f64> = sorted[..n_head].iter().map(|s| s.1).collect();
            let med = median(&head_vals);
            let r_sd = mad(&head_vals, med);
            (
                first_t,
                med,
                if r_sd > 0.0 { r_sd } else { std_dev(&head_vals) },
                0.0,
            )
        }
    };

    // Drift-corrected stream & automatic polarity normalization (`+force` = compression)
    let mut detrended: Vec<(f64, f64)> = sorted
        .iter()
        .map(|&(t, v)| (t, v - (v0_base + drift_rate * (t - t0_base))))
        .collect();

    let active_vals: Vec<f64> = detrended
        .iter()
        .filter(|&&(t, _)| t >= win_start && t <= win_end)
        .map(|s| s.1)
        .collect();
    if active_vals.len() < 12 {
        return fail("no load-cell samples overlapped flush windows".into());
    }
    let med_active = median(&active_vals);
    let sign = if med_active < 0.0 { -1.0 } else { 1.0 };
    if sign < 0.0 {
        for s in &mut detrended {
            s.1 = -s.1;
        }
    }

    let noise_floor = noise_sd.max(1.0);
    let mut summaries = Vec::with_capacity(input.windows.len());
    let mut fit_points: Vec<(f64, f64)> = Vec::new(); // (Q, steady_force)
    let mut base_anchor_pt: Option<(f64, f64)> = None;
    // Settled post-pulse return plateaus: `(q_return, steady_force, preceding_pulse_q)`
    let mut return_anchor_pts: Vec<(f64, f64, f64)> = Vec::new();
    let mut tau_lows: Vec<f64> = Vec::new();
    let mut tau_highs: Vec<f64> = Vec::new();
    // Candidate step-down relaxation windows: `(q_prev, y0_high, y1_low, sanitized_pts, single_exp_tau)`
    let mut decay_candidates: Vec<(f64, f64, f64, Vec<(f64, f64)>, Option<f64>)> = Vec::new();
    let mut last_clean_pulse: Option<(f64, f64)> = None;
    let mut last_win_flow_and_force: Option<(f64, f64)> = None;
    let mut total_pops = 0usize;
    let mut melt_ceiling: Option<f64> = None;
    let mut max_clean_q = 0.0f64;
    let mut prev_steady_force = 0.0f64;
    let mut prev_clean_q = 0.0f64;
    let mut initial_dq_slope: Option<f64> = None;

    for win in &input.windows {
        let dur = (win.t_end - win.t_start).max(0.05);
        let step_samples: Vec<(f64, f64)> = detrended
            .iter()
            .copied()
            .filter(|&(t, _)| t >= win.t_start && t <= win.t_end)
            .collect();
        if step_samples.len() < 4 {
            summaries.push(StaircaseStepSummary {
                label: win.label.clone(),
                flow_mm3_s: win.flow_mm3_s,
                sample_count: step_samples.len(),
                steady_force: 0.0,
                peak_force: 0.0,
                tau_s: None,
                step_released: false,
                pop_spikes: 0,
            });
            continue;
        }

        // Settled plateau window `[t_start + 0.42*dur .. t_end - 0.03]`
        let t_settle = win.t_start + 0.42 * dur;
        let t_tail_end = (win.t_end - 0.03).max(t_settle + 0.02);
        let mut plateau_vals: Vec<f64> = step_samples
            .iter()
            .filter(|&&(t, _)| t >= t_settle && t <= t_tail_end)
            .map(|s| s.1)
            .collect();
        if plateau_vals.len() < 3 {
            plateau_vals = step_samples[step_samples.len() / 2..]
                .iter()
                .map(|s| s.1)
                .collect();
        }
        let steady_force = median(&plateau_vals);

        // Peak force in first 60% vs tail 35% to catch `step_released` hobbed-gear slip!
        let mid_cut = win.t_start + 0.60 * dur;
        let late_cut = win.t_start + 0.65 * dur;
        let early_vals: Vec<f64> = step_samples
            .iter()
            .filter(|&&(t, _)| t >= win.t_start + 0.12 * dur && t <= mid_cut)
            .map(|s| s.1)
            .collect();
        let late_vals: Vec<f64> = step_samples
            .iter()
            .filter(|&&(t, _)| t >= late_cut)
            .map(|s| s.1)
            .collect();
        let peak_force = if !early_vals.is_empty() {
            // Use 85th percentile / robust high plateau so single noise spike doesn't false-trigger
            let mut sv = early_vals.clone();
            sv.sort_by(f64::total_cmp);
            sv[((sv.len() * 85) / 100).min(sv.len() - 1)].max(steady_force)
        } else {
            steady_force
        };
        let late_med = if !late_vals.is_empty() {
            median(&late_vals)
        } else {
            steady_force
        };

        let mut step_released = false;
        if win.is_step_pulse && peak_force > 6.0 * noise_floor {
            // 1) Force release mid-step (`hark_flow_cal` `step_released` signature)
            if late_med < 0.78 * peak_force && (peak_force - late_med) > 4.0 * noise_floor {
                step_released = true;
            }
            // 2) Marginal dF/dQ slope collapse vs first pulse (melt saturation / continuous slip)
            if prev_clean_q > 0.0 && win.flow_mm3_s > prev_clean_q + 2.0 {
                let slope = (steady_force - prev_steady_force) / (win.flow_mm3_s - prev_clean_q);
                if let Some(s0) = initial_dq_slope {
                    if s0 > 0.0 && slope < 0.12 * s0 {
                        step_released = true;
                    }
                } else if slope > 0.0 {
                    initial_dq_slope = Some(slope);
                }
            }
        }

        // Moisture steam-pop detector: isolated sharp negative dips (`< steady - max(5*MAD, 5*noise)`)
        let plat_mad = mad(&plateau_vals, steady_force).max(noise_floor);
        let pop_thresh = steady_force - (5.0 * plat_mad).max(0.14 * steady_force.abs());
        let mut pop_spikes = 0usize;
        let mut in_dip = false;
        let mut dip_len = 0usize;
        for &(t, v) in &step_samples {
            if t < t_settle {
                continue;
            }
            if v < pop_thresh {
                in_dip = true;
                dip_len += 1;
            } else if in_dip {
                if (1..=5).contains(&dip_len) {
                    pop_spikes += 1;
                }
                in_dip = false;
                dip_len = 0;
            }
        }
        if win.is_step_pulse && !step_released {
            total_pops += pop_spikes;
        }

        // Fit exponential rise time constant `\tau` on step-up pulses and step-down relaxation on `return_*` dwells
        let mut decay_prev_q: Option<f64> = None;
        let tau_s = if win.is_step_pulse && !step_released && steady_force > prev_steady_force + 4.0 * noise_floor {
            let rise_end = (win.t_start + 0.90).min(win.t_end);
            let raw_rise_pts: Vec<(f64, f64)> = detrended
                .iter()
                .filter(|&&(t, _)| t >= win.t_start - 0.04 && t <= rise_end)
                .map(|&(t, v)| (t - win.t_start, v))
                .collect();
            let rise_pts = sanitize_transient_pts(&raw_rise_pts, prev_steady_force, steady_force, noise_floor);
            if rise_pts.len() >= 5 {
                let tau = fit_step_tau(&rise_pts, prev_steady_force, steady_force);
                if let Some(tv) = tau {
                    if win.flow_mm3_s <= 13.5 {
                        tau_lows.push(tv);
                    } else {
                        tau_highs.push(tv);
                    }
                }
                tau
            } else {
                None
            }
        } else if !win.is_step_pulse {
            if let Some((q_prev, f_prev)) = last_clean_pulse.take() {
                decay_prev_q = Some(q_prev);
                if f_prev > steady_force + 6.0 * noise_floor {
                    let decay_end = (win.t_start + 0.95).min(win.t_end - 0.01);
                    let raw_decay_pts: Vec<(f64, f64)> = detrended
                        .iter()
                        .filter(|&&(t, _)| t >= win.t_start - 0.03 && t <= decay_end)
                        .map(|&(t, v)| (t - win.t_start, v))
                        .collect();
                    let clean_pts = sanitize_transient_pts(&raw_decay_pts, f_prev, steady_force, noise_floor);
                    let tau_d = if clean_pts.len() >= 5 {
                        fit_step_tau(&clean_pts, f_prev, steady_force)
                    } else {
                        None
                    };
                    if clean_pts.len() >= 8 {
                        decay_candidates.push((q_prev, f_prev, steady_force, clean_pts, tau_d));
                    }
                    tau_d
                } else {
                    None
                }
            } else {
                None
            }
        } else {
            None
        };

        if win.is_step_pulse {
            if step_released {
                last_clean_pulse = None;
                if melt_ceiling.is_none() {
                    let safe_q = if max_clean_q > 0.0 {
                        0.88 * max_clean_q
                    } else {
                        0.75 * win.flow_mm3_s
                    };
                    melt_ceiling = Some(py_round(safe_q, 2));
                }
            } else if melt_ceiling.is_none() && steady_force > 2.0 * noise_floor {
                fit_points.push((win.flow_mm3_s, steady_force));
                if win.flow_mm3_s > max_clean_q {
                    max_clean_q = win.flow_mm3_s;
                }
                prev_clean_q = win.flow_mm3_s;
                prev_steady_force = steady_force;
                last_clean_pulse = Some((win.flow_mm3_s, steady_force));
            } else {
                last_clean_pulse = None;
            }
        } else {
            last_clean_pulse = None;
            if steady_force > 1.8 * noise_floor {
                if let Some(q_prev) = decay_prev_q {
                    return_anchor_pts.push((win.flow_mm3_s, steady_force, q_prev));
                } else if base_anchor_pt.is_none() {
                    base_anchor_pt = Some((win.flow_mm3_s, steady_force));
                }
            }
            prev_steady_force = steady_force.max(0.0);
            if prev_clean_q == 0.0 {
                prev_clean_q = win.flow_mm3_s;
            }
        }
        if !step_released {
            last_win_flow_and_force = Some((win.flow_mm3_s, steady_force));
        }

        summaries.push(StaircaseStepSummary {
            label: win.label.clone(),
            flow_mm3_s: py_round(win.flow_mm3_s, 3),
            sample_count: step_samples.len(),
            steady_force: py_round(steady_force, 2),
            peak_force: py_round(peak_force, 2),
            tau_s: tau_s.map(|t| py_round(t, 4)),
            step_released,
            pop_spikes,
        });
    }

    // Prefer a settled post-pulse `return_*` plateau (guaranteed 100% refilled nozzle, free of
    // post-M109 ooze cavity starvation that often depresses `base_anchor`!) while selecting the
    // lowest-force laminar return so unrelaxed cold-core returns (`pulse_3..5`) cannot bias low-Q.
    let chosen_low_anchor = if !return_anchor_pts.is_empty() {
        let lam_rets: Vec<(f64, f64)> = return_anchor_pts
            .iter()
            .filter(|&&(_, _, q_prev)| q_prev <= 15.0)
            .map(|&(q, f, _)| (q, f))
            .collect();
        let pool: Vec<(f64, f64)> = if !lam_rets.is_empty() {
            lam_rets
        } else {
            return_anchor_pts.iter().map(|&(q, f, _)| (q, f)).collect()
        };
        // Guard against any single unrelaxed return following a cold-core pulse: take the minimum
        // when values diverge > 35%, otherwise median of clean settled laminar returns.
        let mut fs: Vec<f64> = pool.iter().map(|p| p.1).collect();
        fs.sort_by(f64::total_cmp);
        let f_anchor = if fs.len() >= 2 && fs[fs.len() - 1] > 1.35 * fs[0] {
            fs[0]
        } else {
            median(&fs)
        };
        Some((pool[0].0, f_anchor))
    } else {
        base_anchor_pt
    };
    if let Some(low_pt) = chosen_low_anchor {
        fit_points.push(low_pt);
    }

    fit_points.sort_by(|a, b| a.0.total_cmp(&b.0));
    if fit_points.len() < 2 {
        return fail(format!(
            "need at least 2 clean force plateaus to fit rheology (got {})",
            fit_points.len()
        ));
    }

    // Weighted log-log regression: ln(F) = ln(K) + n * ln(Q)
    let fit_log_log = |pts: &[(f64, f64)]| -> Option<(f64, f64, f64)> {
        let mut sw = 0.0;
        let mut sx = 0.0;
        let mut sy = 0.0;
        for &(q, f) in pts {
            if q > 0.1 && f > 0.0 {
                let w = f.sqrt().max(1.0);
                sw += w;
                sx += w * q.ln();
                sy += w * f.ln();
            }
        }
        if sw <= 0.0 {
            return None;
        }
        let mx = sx / sw;
        let my = sy / sw;
        let mut sxx = 0.0;
        let mut sxy = 0.0;
        let mut syy = 0.0;
        for &(q, f) in pts {
            if q > 0.1 && f > 0.0 {
                let w = f.sqrt().max(1.0);
                let dx = q.ln() - mx;
                let dy = f.ln() - my;
                sxx += w * dx * dx;
                sxy += w * dx * dy;
                syy += w * dy * dy;
            }
        }
        if sxx < 1.0e-6 || sxy <= 0.0 {
            return None;
        }
        let n_slope = sxy / sxx;
        let ln_k = my - n_slope * mx;
        let r2_val = if syy > 1.0e-9 {
            ((sxy * sxy) / (sxx * syy)).clamp(0.0, 1.0)
        } else {
            0.0
        };
        Some((ln_k, n_slope, r2_val))
    };

    let Some((mut ln_k_fit, mut raw_n, mut r2)) = fit_log_log(&fit_points) else {
        return fail("non-increasing force vs flow in chute staircase".into());
    };
    let mut final_fit_pts_count = fit_points.len();
    // Above ~15-20 mm^3/s, unmelted cold-core filament entering the melt zone bends F(Q) upward
    // super-linearly (`n_raw > 1.0`, matching `hark_flow_cal.py` `fit_max_flow`); prefer the
    // laminar fully-molten subset (`Q <= 20 mm^3/s`, refining to `Q <= 15` / lowest 3 points
    // before ever touching a 2-point fallback) and detect the cold-core knee where F(Q) exceeds
    // laminar `K * Q^n` by > 35%.
    let mut cold_core_knee: Option<f64> = None;
    let mut laminar_pts: Vec<(f64, f64)> = fit_points
        .iter()
        .copied()
        .filter(|&(q, _)| q <= 20.0)
        .collect();
    if laminar_pts.len() >= 2 {
        if let Some((mut lam_ln_k, mut lam_n, mut lam_r2)) = fit_log_log(&laminar_pts) {
            // Peel off any high-flow point (`Q > 14 mm^3/s`) that already sits >25% above the
            // lower `>= 3`-point laminar power-law fit (early cold-core knee around `15-18 mm^3/s`,
            // e.g. PETG @ 250 C on a 0.4 mm nozzle, which otherwise inflates `lam_n` from 0.71 -> 0.85!).
            while laminar_pts.len() >= 4 && laminar_pts[laminar_pts.len() - 1].0 > 14.0 {
                let (q_top, f_top) = laminar_pts[laminar_pts.len() - 1];
                let sub = &laminar_pts[..laminar_pts.len() - 1];
                if let Some((sub_ln_k, sub_n, sub_r2)) = fit_log_log(sub) {
                    let sub_exp = sub_n.clamp(0.45, 1.0);
                    let f_pred_top = (sub_ln_k.exp() * q_top.powf(sub_exp)).max(noise_floor);
                    let excess_top = (f_top - f_pred_top) / f_pred_top;
                    if sub_r2 >= 0.90 && excess_top > 0.25 && sub_n < lam_n {
                        laminar_pts.pop();
                        lam_ln_k = sub_ln_k;
                        lam_n = sub_n;
                        lam_r2 = sub_r2;
                        continue;
                    }
                }
                break;
            }
            // Right after a cold-to-hot `M109`, unmelted core can already bend `Q ~ 17-19 mm^3/s`
            // super-linearly (`lam_n > 1.15`). Prefer a genuine `>= 3`-point laminar sub-subset
            // (`Q <= 15.0`) before ever falling back to 2 points!
            if lam_n > 1.15 && laminar_pts.len() >= 4 {
                let sub3 = &laminar_pts[..3];
                if let Some((s3_ln_k, s3_n, s3_r2)) = fit_log_log(sub3) {
                    if s3_r2 >= 0.70 && s3_n <= lam_n {
                        laminar_pts.truncate(3);
                        lam_ln_k = s3_ln_k;
                        lam_n = s3_n;
                        lam_r2 = s3_r2;
                    }
                }
            }
            if lam_n > 1.15 && laminar_pts.len() >= 3 {
                let sub_low = &laminar_pts[..2];
                if let Some((sub_ln_k, sub_n, sub_r2)) = fit_log_log(sub_low) {
                    if sub_r2 >= 0.70 && sub_n <= lam_n {
                        laminar_pts.truncate(2);
                        lam_ln_k = sub_ln_k;
                        lam_n = sub_n;
                        lam_r2 = sub_r2;
                    }
                }
            }
            if lam_r2 >= 0.70 {
                let lam_k = lam_ln_k.exp();
                let lam_exp = lam_n.clamp(0.45, 1.0);
                // Re-anchor K to laminar points using clamped `lam_exp` so prediction is exact
                let mut sw = 0.0;
                let mut sk = 0.0;
                for &(q, f) in &laminar_pts {
                    if q > 0.1 && f > 0.0 {
                        let w = f.sqrt().max(1.0);
                        sw += w;
                        sk += w * (f / q.powf(lam_exp));
                    }
                }
                let anchored_k = if sw > 0.0 { sk / sw } else { lam_k };
                let max_lam_q = laminar_pts
                    .iter()
                    .map(|p| p.0)
                    .fold(14.0_f64, f64::min)
                    .max(10.0);
                const COLD_CORE_EXCESS_THRESH: f64 = 0.35;
                let mut prev_pt: Option<(f64, f64)> = None;
                for (idx, &(q, f)) in fit_points.iter().enumerate() {
                    let f_pred = (anchored_k * q.powf(lam_exp)).max(noise_floor);
                    let excess = (f - f_pred) / f_pred;
                    if q > max_lam_q && excess > COLD_CORE_EXCESS_THRESH {
                        let confirmed = idx + 1 >= fit_points.len() || {
                            let (qn, fn_next) = fit_points[idx + 1];
                            let fp_next = (anchored_k * qn.powf(lam_exp)).max(noise_floor);
                            (fn_next - fp_next) / fp_next > COLD_CORE_EXCESS_THRESH
                        };
                        if confirmed {
                            let knee_q = if let Some((pq, pex)) = prev_pt {
                                if excess > pex {
                                    let frac = ((COLD_CORE_EXCESS_THRESH - pex) / (excess - pex))
                                        .clamp(0.0, 1.0);
                                    pq + frac * (q - pq)
                                } else {
                                    q
                                }
                            } else {
                                q
                            };
                            cold_core_knee = Some(py_round(knee_q, 2));
                            break;
                        }
                    }
                    prev_pt = Some((q, excess));
                }
                if raw_n > 1.05 || cold_core_knee.is_some() {
                    ln_k_fit = anchored_k.max(1.0e-6).ln();
                    raw_n = lam_n;
                    r2 = lam_r2;
                    final_fit_pts_count = laminar_pts.len();
                }
            }
        }
    }
    // A 2-point log-log line always yields algebraic `R^2 = 1.000` with zero degrees of freedom;
    // cap reported `r2 <= 0.80` so downstream fusion never treats a 2-point fallback as high-R^2!
    if final_fit_pts_count < 3 {
        r2 = r2.min(0.80);
    }
    let pa_exponent = py_round(raw_n.clamp(0.45, 1.0), 4);
    // Re-anchor force scale `K` against the non-cold-core subset at clamped `pa_exponent`
    let mut k_sw = 0.0;
    let mut k_sum = 0.0;
    let k_cutoff = cold_core_knee.unwrap_or(f64::INFINITY);
    for &(q, f) in &fit_points {
        if q > 0.1 && f > 0.0 && (q <= k_cutoff || k_sw == 0.0) {
            let w = f.sqrt().max(1.0);
            k_sw += w;
            k_sum += w * (f / q.powf(pa_exponent));
        }
    }
    let force_k_counts = if k_sw > 0.0 {
        k_sum / k_sw
    } else {
        ln_k_fit.exp()
    };

    let tau_high_med = if !tau_highs.is_empty() {
        Some(median(&tau_highs))
    } else {
        None
    };
    let tau_high_s = tau_high_med.map(|t| py_round(t, 4));

    // Also include post-flush `[win_end -> rest_after]` step-down relaxation to 0 force when SNR >= 6x noise
    if let Some((q_last, f_last)) = last_win_flow_and_force {
        if f_last > 6.0 * noise_floor && last_t > win_end + 0.18 {
            let post_end = (win_end + 0.95).min(last_t);
            let raw_post_pts: Vec<(f64, f64)> = detrended
                .iter()
                .filter(|&&(t, _)| t >= win_end - 0.03 && t <= post_end)
                .map(|&(t, v)| (t - win_end, v))
                .collect();
            let clean_post = sanitize_transient_pts(&raw_post_pts, f_last, 0.0, noise_floor);
            let tau_post = if clean_post.len() >= 5 {
                fit_step_tau(&clean_post, f_last, 0.0)
            } else {
                None
            };
            if clean_post.len() >= 8 {
                decay_candidates.push((q_last, f_last, 0.0, clean_post, tau_post));
            }
        }
    }

    // Prefer laminar molten step-down transitions (`q_prev <= 1.15 * cold_core_knee`) so unmelted
    // cold-core plug springback at extreme flows doesn't inflate normal-print viscoelastic PA.
    let lam_q_limit = cold_core_knee.map(|k| 1.15 * k).unwrap_or(f64::INFINITY);
    let has_lam_decay = decay_candidates.iter().any(|c| c.0 <= lam_q_limit);

    let mut tau_decays: Vec<f64> = Vec::new();
    for (q_prev, _, _, _, tau_d_opt) in &decay_candidates {
        if has_lam_decay && *q_prev > lam_q_limit {
            continue;
        }
        if let Some(td) = *tau_d_opt {
            tau_decays.push(td);
        }
    }
    let tau_decay_raw = if !tau_decays.is_empty() {
        Some(median(&tau_decays))
    } else {
        None
    };
    let tau_decay_s = tau_decay_raw.map(|t| py_round(t, 4));

    // Reject ooze-headspace & mechanical step-up backlash outliers on `tau_lows`:
    // Physically, polymer decompression (`tau_decay_raw`, guaranteed 100% full orifice and free
    // of extruder backlash/headspace slack) is at least as slow as elastic step-up compression.
    // A step-up rise > 1.25x `tau_decay_raw` (e.g. Run 3's 0.0782s rise vs 0.046s decay = 1.70x)
    // reflects backlash or cavity refill and must fall back cleanly to full-nozzle `tau_decay_raw`!
    let clean_tau_lows: Vec<f64> = if let Some(td) = tau_decay_raw {
        let max_plausible_rise = (1.25 * td).min(td + 0.018);
        tau_lows
            .iter()
            .copied()
            .filter(|&tl| tl <= max_plausible_rise)
            .collect()
    } else if let Some(th) = tau_high_med {
        let max_plausible_rise = (1.85 * th).max(th + 0.035);
        tau_lows
            .iter()
            .copied()
            .filter(|&tl| tl <= max_plausible_rise)
            .collect()
    } else {
        tau_lows.clone()
    };

    let chute_pa_k0 = if !clean_tau_lows.is_empty() {
        median(&clean_tau_lows)
    } else if let Some(td) = tau_decay_raw {
        // Guaranteed full-nozzle decompression compliance (integrates total fast+slow melt capacitance)
        td
    } else if let Some(th) = tau_high_med {
        th * 1.15
    } else {
        0.040
    };

    let mut ve_tau_slows: Vec<f64> = Vec::new();
    let mut ve_alphas: Vec<f64> = Vec::new();
    for (q_prev, y0_hi, y1_lo, clean_pts, _) in &decay_candidates {
        if has_lam_decay && *q_prev > lam_q_limit {
            continue;
        }
        if let Some((ts_slow, alpha_s)) =
            fit_biexp_viscoelastic_decay(clean_pts, *y0_hi, *y1_lo, chute_pa_k0)
        {
            ve_tau_slows.push(ts_slow);
            ve_alphas.push(alpha_s);
        }
    }

    let (ve_slow_smooth_s, ve_slow_weight) = if !ve_tau_slows.is_empty() && !ve_alphas.is_empty() {
        let med_ts = median(&ve_tau_slows);
        let med_alpha = median(&ve_alphas).clamp(0.0, 0.40);
        if med_alpha >= 0.06 {
            (
                Some(py_round((1.38 * med_ts).clamp(0.065, 0.160), 4)),
                py_round(med_alpha, 4),
            )
        } else {
            (None, 0.0)
        }
    } else {
        (None, 0.0)
    };
    // Viscoelastic polymer decompression cannot physically precede elastic compression; clamp
    // `ve_lead_s` to `[0.0, 0.018]` so residual step-up slack never injects negative PA lag.
    let ve_lead_s = if let Some(td) = tau_decay_raw {
        let raw_lead = 0.30 * (td - chute_pa_k0);
        if raw_lead >= 0.0015 {
            py_round(raw_lead.clamp(0.0, 0.018), 4)
        } else {
            0.0
        }
    } else {
        0.0
    };

    let n_factor = ((fit_points.len() as f64 - 1.0) / 3.0).clamp(0.35, 1.0);
    let conf = py_round((r2 * n_factor).clamp(0.0, 1.0), 4);
    let ok = conf >= 0.45 && raw_n > 0.25 && raw_n < 2.50;

    StaircaseRheologyResult {
        ok,
        reason: if ok {
            None
        } else {
            Some(format!(
                "low rheology fit quality (n_raw={raw_n:.3}, R^2={r2:.3}, pts={})",
                fit_points.len()
            ))
        },
        pa_exponent,
        pa_ref_vel,
        chute_pa_k0: py_round(chute_pa_k0.clamp(0.008, 0.250), 4),
        tau_high_s,
        tau_decay_s,
        ve_slow_smooth_s,
        ve_slow_weight,
        ve_lead_s,
        melt_ceiling_mm3_s: melt_ceiling,
        cold_core_knee_mm3_s: cold_core_knee,
        max_clean_flow_mm3_s: py_round(max_clean_q, 2),
        r_squared: py_round(r2, 4),
        confidence: conf,
        drift_rate_counts_per_s: py_round(drift_rate, 3),
        rest_raw_counts: py_round(v0_base, 1),
        force_polarity: sign,
        force_k_counts: py_round(force_k_counts, 2),
        noise_counts: py_round(noise_floor, 2),
        moisture_pop_count: total_pops,
        wet_filament_warning: total_pops >= 3,
        steps: summaries,
    }
}

/// CLI entrypoint (`k2pa smart-flush` reading `StaircaseAnalyzeInput` JSON on stdin).
pub fn run_cli(input: StaircaseAnalyzeInput) -> Result<Json, String> {
    let res = analyze_staircase_flush(&input);
    Ok(Json::obj(vec![
        ("ok", Json::Bool(res.ok)),
        (
            "reason",
            match res.reason {
                Some(r) => Json::Str(r),
                None => Json::Null,
            },
        ),
        ("pa_exponent", Json::Float(res.pa_exponent)),
        ("pa_ref_vel", Json::Float(res.pa_ref_vel)),
        ("chute_pa_k0", Json::Float(res.chute_pa_k0)),
        (
            "tau_high_s",
            match res.tau_high_s {
                Some(t) => Json::Float(t),
                None => Json::Null,
            },
        ),
        (
            "tau_decay_s",
            match res.tau_decay_s {
                Some(t) => Json::Float(t),
                None => Json::Null,
            },
        ),
        (
            "ve_slow_smooth_s",
            match res.ve_slow_smooth_s {
                Some(s) => Json::Float(s),
                None => Json::Null,
            },
        ),
        ("ve_slow_weight", Json::Float(res.ve_slow_weight)),
        ("ve_lead_s", Json::Float(res.ve_lead_s)),
        (
            "melt_ceiling_mm3_s",
            match res.melt_ceiling_mm3_s {
                Some(c) => Json::Float(c),
                None => Json::Null,
            },
        ),
        ("max_clean_flow_mm3_s", Json::Float(res.max_clean_flow_mm3_s)),
        ("r_squared", Json::Float(res.r_squared)),
        ("confidence", Json::Float(res.confidence)),
        (
            "drift_rate_counts_per_s",
            Json::Float(res.drift_rate_counts_per_s),
        ),
        (
            "moisture_pop_count",
            Json::Int(res.moisture_pop_count as i64),
        ),
        (
            "wet_filament_warning",
            Json::Bool(res.wet_filament_warning),
        ),
    ]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn staircase_plan_conserves_exact_95mm_filament_budget() {
        for (noz, cap) in [(0.4, 0.0), (0.6, 0.0), (0.4, 3.6)] {
            let cfg = StaircasePlanConfig {
                total_length_mm: 90.0,
                pre_extrude_mm: 5.0,
                nozzle_diameter_mm: noz,
                soft_flow_cap_mm3_s: cap,
                ..StaircasePlanConfig::default()
            };
            let plan = plan_staircase_flush(&cfg);
            assert!(
                (plan.total_extrude_mm - 95.0).abs() < 1.0e-9,
                "expected 95.0 mm budget, got {}",
                plan.total_extrude_mm
            );
            assert_eq!(plan.segments.len(), 9);
            if cap > 0.0 {
                assert!(plan.segments.iter().all(|s| s.flow_mm3_s <= cap + 1.0e-9));
            }
        }
    }

    #[test]
    fn staircase_solver_recovers_shear_thinning_exponent_tau_drift_slip_and_moisture_pops() {
        let cfg = StaircasePlanConfig::default();
        let plan = plan_staircase_flush(&cfg);

        // True synthetic polymer: F(Q) = 950 * Q^0.62 counts, tau_low = 0.045 s, tau_high = 0.030 s,
        // with inverted strain-bridge polarity (-1), linear thermal drift (+45 counts/s),
        // gappy burst dropouts, 4 wet-filament steam pops, and gear slip at Pulse 4 (24 mm^3/s)!
        let true_n = 0.62f64;
        let k_scale = 950.0f64;
        let base_offset = -12_000.0f64;
        let drift = 45.0f64;

        let mut windows = Vec::new();
        let mut t_cur = 1.0f64;
        for seg in &plan.segments {
            windows.push(StaircaseStepWindow {
                label: seg.label.clone(),
                flow_mm3_s: seg.flow_mm3_s,
                t_start: t_cur,
                t_end: t_cur + seg.duration_s,
                is_step_pulse: seg.is_step_pulse,
            });
            t_cur += seg.duration_s;
        }
        let t_post_end = t_cur + 0.60;

        let mut samples = Vec::new();
        let dt = 0.010f64; // 100 Hz strain gauge
        let mut t = 0.30f64;
        let mut force_state = 0.0f64;
        let mut idx = 0usize;
        while t <= t_post_end {
            let active_win = windows.iter().find(|w| t >= w.t_start && t < w.t_end);
            let (target_f, tau) = match active_win {
                Some(w) => {
                    let mut tf = k_scale * w.flow_mm3_s.powf(true_n);
                    // Inject gear slip (`step_released`) halfway through pulse_4 (24 mm^3/s)!
                    if w.label == "pulse_4" && t > w.t_start + 0.60 * (w.t_end - w.t_start) {
                        tf *= 0.58;
                    }
                    let tau_eff = if w.flow_mm3_s > 13.5 { 0.030 } else { 0.045 };
                    (tf, tau_eff)
                }
                None => (0.0, 0.045),
            };

            // Inject 4 isolated steam-pop negative spikes during pulse_2 and pulse_3 plateaus
            let mut pop = 0.0;
            if let Some(w) = active_win {
                let rel = t - w.t_start;
                if (w.label == "pulse_2" && ((rel - 1.90).abs() < 0.012 || (rel - 2.45).abs() < 0.012))
                    || (w.label == "pulse_3" && ((rel - 1.75).abs() < 0.012 || (rel - 2.30).abs() < 0.012))
                {
                    pop = -900.0;
                }
            }

            // Simulate occasional 20ms PRTouch burst gap without skipping state integration
            if idx % 97 != 50 && idx % 97 != 51 {
                // Deterministic pseudo-noise (+-12 counts)
                let noise = (((idx * 73 + 19) % 25) as f64 - 12.0) * 0.9;
                // Inverted gauge polarity: compression drives raw ADC MORE NEGATIVE
                let raw = base_offset + drift * (t - 0.30) - (force_state + pop) + noise;
                samples.push((t, raw));
            }
            force_state += (target_f - force_state) * (1.0 - (-dt / tau).exp());
            t += dt;
            idx += 1;
        }

        let res = analyze_staircase_flush(&StaircaseAnalyzeInput {
            samples,
            windows,
            rest_before: Some((0.35, 0.95)),
            rest_after: Some((t_cur + 0.25, t_post_end)),
            filament_area_mm2: cfg.filament_area_mm2,
            ref_flow_mm3_s: 4.8,
        });

        assert!(res.ok, "rheology solve failed: {:?}", res.reason);
        assert!(
            (res.pa_exponent - true_n).abs() < 0.04,
            "expected n~{true_n}, got {}",
            res.pa_exponent
        );
        assert!(
            (res.chute_pa_k0 - 0.045).abs() < 0.008,
            "expected tau_low~0.045, got {}",
            res.chute_pa_k0
        );
        assert!(res.r_squared > 0.98, "r2={}", res.r_squared);
        // Pulse 4 slipped -> melt ceiling capped at ~0.88 * Pulse 3 (~16.2 mm^3/s)!
        let ceil = res.melt_ceiling_mm3_s.expect("expected melt_ceiling from pulse_4 slip");
        assert!(
            (14.5..=17.5).contains(&ceil),
            "unexpected melt_ceiling_mm3_s={ceil}"
        );
        assert!(res.steps.iter().any(|s| s.label == "pulse_4" && s.step_released));
        assert!(res.moisture_pop_count >= 3, "pops={}", res.moisture_pop_count);
        assert!(res.wet_filament_warning);
    }

    #[test]
    fn staircase_solver_detects_cold_core_superlinear_knee_and_force_curve() {
        let cfg = StaircasePlanConfig {
            nozzle_diameter_mm: 0.8,
            ..StaircasePlanConfig::default()
        };
        let plan = plan_staircase_flush(&cfg);
        let true_n = 0.65_f64;
        let k_scale = 2600.0_f64;
        let rest_base = -1_630_000.0_f64;

        let mut windows = Vec::new();
        let mut t_cur = 1.0_f64;
        for seg in &plan.segments {
            windows.push(StaircaseStepWindow {
                label: seg.label.clone(),
                flow_mm3_s: seg.flow_mm3_s,
                t_start: t_cur,
                t_end: t_cur + seg.duration_s,
                is_step_pulse: seg.is_step_pulse,
            });
            t_cur += seg.duration_s;
        }

        let mut samples = Vec::new();
        let dt = 0.005_f64;
        let mut t = 0.2_f64;
        while t <= t_cur + 0.8 {
            let mut f = 0.0_f64;
            for w in &windows {
                if t >= w.t_start && t <= w.t_end {
                    let lam = k_scale * w.flow_mm3_s.powf(true_n);
                    // Above 20 mm^3/s, unmelted cold core bends force sharply upward!
                    let cold_extra = if w.flow_mm3_s > 20.0 {
                        lam * 0.055 * (w.flow_mm3_s - 20.0).powf(1.45)
                    } else {
                        0.0
                    };
                    f = lam + cold_extra;
                    break;
                }
            }
            let noise = ((t * 173.0).sin()) * 120.0;
            samples.push((t, rest_base - f + noise));
            t += dt;
        }

        let res = analyze_staircase_flush(&StaircaseAnalyzeInput {
            samples,
            windows,
            rest_before: Some((0.25, 0.90)),
            rest_after: Some((t_cur + 0.20, t_cur + 0.75)),
            filament_area_mm2: cfg.filament_area_mm2,
            ref_flow_mm3_s: 4.8,
        });

        assert!(res.ok, "cold-core solve failed: {:?}", res.reason);
        assert!(
            (res.pa_exponent - true_n).abs() < 0.05,
            "expected laminar n~{true_n}, got {}",
            res.pa_exponent
        );
        let knee = res
            .cold_core_knee_mm3_s
            .expect("expected cold_core_knee_mm3_s on >20 mm^3/s cold-core bend");
        assert!(
            (19.5..=26.5).contains(&knee),
            "unexpected cold_core_knee_mm3_s={knee}"
        );
        assert!((res.force_polarity - (-1.0)).abs() < 1.0e-9);
        assert!(
            (res.force_k_counts - k_scale).abs() / k_scale < 0.15,
            "expected K~{k_scale}, got {}",
            res.force_k_counts
        );
    }

    #[test]
    fn staircase_solver_resists_raw_hx711_bit_glitches_in_rest_windows() {
        let cfg = StaircasePlanConfig {
            nozzle_diameter_mm: 0.8,
            ..StaircasePlanConfig::default()
        };
        let plan = plan_staircase_flush(&cfg);
        let mut windows = Vec::new();
        let mut t_cur = 1.0_f64;
        for seg in &plan.segments {
            windows.push(StaircaseStepWindow {
                label: seg.label.clone(),
                flow_mm3_s: seg.flow_mm3_s,
                t_start: t_cur,
                t_end: t_cur + seg.duration_s,
                is_step_pulse: seg.is_step_pulse,
            });
            t_cur += seg.duration_s;
        }

        let rest_base = -3_157_000.0_f64;
        let k_scale = 1280.0_f64;
        let true_n = 0.72_f64;
        let mut samples = Vec::new();
        let mut t = 0.2_f64;
        let mut idx = 0usize;
        while t <= t_cur + 1.0 {
            let mut f = 0.0_f64;
            for w in &windows {
                if t >= w.t_start && t <= w.t_end {
                    f = k_scale * w.flow_mm3_s.powf(true_n);
                    break;
                }
            }
            let noise = ((t * 137.0).sin()) * 160.0;
            // Inject single raw HX711 ready-edge bit glitches (`0.0` and `+8_388_607.0`) into
            // `rest_before` and `rest_after` when `ned_tftr=0`.
            let raw = if idx == 12 {
                0.0
            } else if t > t_cur + 0.65 && t < t_cur + 0.656 {
                8_388_607.0
            } else {
                rest_base - f + noise
            };
            samples.push((t, raw));
            t += 0.005;
            idx += 1;
        }

        let res = analyze_staircase_flush(&StaircaseAnalyzeInput {
            samples,
            windows,
            rest_before: Some((0.25, 0.90)),
            rest_after: Some((t_cur + 0.60, t_cur + 0.94)),
            filament_area_mm2: cfg.filament_area_mm2,
            ref_flow_mm3_s: 4.8,
        });
        assert!(res.ok, "expected glitch-resistant fit, got {:?}", res.reason);
        assert!(
            res.noise_counts < 400.0,
            "expected MAD noise_counts < 400 despite 3.1M glitch, got {}",
            res.noise_counts
        );
        assert!((res.pa_exponent - true_n).abs() < 0.06);
        assert!((res.force_k_counts - k_scale).abs() / k_scale < 0.15);
    }

    #[test]
    fn staircase_solver_recovers_laminar_sub_knee_fit_when_cold_core_starts_below_20() {
        // Reproduces live K2 Plus post-M109 0.8mm PLA trace where `base_anchor` was still
        // refilling ooze (`665 <= 1.8 * noise`), `return_1@3.6` (`1499`) + `pulse_1@10.7` (`4265`)
        // were laminar, and cold-core super-linear bend already started by `pulse_2@19.2` (`21476`).
        let cfg = StaircasePlanConfig {
            nozzle_diameter_mm: 0.8,
            ..StaircasePlanConfig::default()
        };
        let plan = plan_staircase_flush(&cfg);
        let mut windows = Vec::new();
        let mut t_cur = 1.0_f64;
        for seg in &plan.segments {
            windows.push(StaircaseStepWindow {
                label: seg.label.clone(),
                flow_mm3_s: seg.flow_mm3_s,
                t_start: t_cur,
                t_end: t_cur + seg.duration_s,
                is_step_pulse: seg.is_step_pulse,
            });
            t_cur += seg.duration_s;
        }
        let target_by_label = |lbl: &str| -> f64 {
            match lbl {
                "base_anchor" => 665.0,
                "pulse_1" => 4_265.0,
                "return_1" => 1_499.0,
                "pulse_2" => 21_476.0,
                "return_2" => 5_811.0,
                "pulse_3" => 71_634.0,
                "return_3" => 9_879.0,
                "pulse_4" => 149_004.0,
                "return_4" => 22_039.0,
                _ => 0.0,
            }
        };
        let rest_base = -3_157_000.0_f64;
        let mut samples = Vec::new();
        let mut t = 0.2_f64;
        while t <= t_cur + 1.0 {
            let mut f = 0.0_f64;
            for w in &windows {
                if t >= w.t_start && t <= w.t_end {
                    f = target_by_label(&w.label);
                    break;
                }
            }
            let noise = ((t * 151.0).sin()) * 520.0;
            samples.push((t, rest_base - f + noise));
            t += 0.005;
        }
        let res = analyze_staircase_flush(&StaircaseAnalyzeInput {
            samples,
            windows,
            rest_before: Some((0.25, 0.90)),
            rest_after: Some((t_cur + 0.60, t_cur + 0.94)),
            filament_area_mm2: cfg.filament_area_mm2,
            ref_flow_mm3_s: 4.8,
        });
        assert!(res.ok, "expected sub-knee laminar solve to succeed, got {:?}", res.reason);
        assert!(
            (0.45..=1.0).contains(&res.pa_exponent),
            "expected clamped laminar exponent in [0.45, 1.0], got {}",
            res.pa_exponent
        );
        let knee = res
            .cold_core_knee_mm3_s
            .expect("expected cold_core_knee_mm3_s below 20 mm^3/s");
        assert!(
            (10.5..=19.5).contains(&knee),
            "expected early cold-core knee in [10.5, 19.5], got {knee}"
        );
        assert!(res.force_k_counts > 300.0 && res.force_k_counts < 1200.0);
    }

    #[test]
    fn staircase_solver_identifies_2state_viscoelastic_relaxation_and_asymmetric_decay_lead() {
        let cfg = StaircasePlanConfig::default();
        let plan = plan_staircase_flush(&cfg);

        // 2-mode Maxwell viscoelastic polymer:
        // - Step-up compression develops fast (`tau_rise = 0.025 s`),
        // - Step-down decompression relaxes via `74%` fast mode (`tau_fast = 0.024 s`) +
        //   `26%` slow entanglement/die-swell mode (`tau_slow = 0.115 s`), plus a raw HX711
        //   single-sample bit-glitch inside `return_1`!
        let true_n = 0.68_f64;
        let k_scale = 1100.0_f64;
        let alpha_true = 0.26_f64;
        let tau_fast = 0.024_f64;
        let tau_slow = 0.115_f64;
        let rest_base = -2_450_000.0_f64;

        let mut windows = Vec::new();
        let mut t_cur = 1.0_f64;
        for seg in &plan.segments {
            windows.push(StaircaseStepWindow {
                label: seg.label.clone(),
                flow_mm3_s: seg.flow_mm3_s,
                t_start: t_cur,
                t_end: t_cur + seg.duration_s,
                is_step_pulse: seg.is_step_pulse,
            });
            t_cur += seg.duration_s;
        }
        let t_post_end = t_cur + 0.96;

        let mut samples = Vec::new();
        let dt = 0.005_f64; // 200 Hz effective stream
        let mut t = 0.25_f64;
        let mut f_fast = 0.0_f64;
        let mut f_slow = 0.0_f64;
        let mut idx = 0usize;
        while t <= t_post_end {
            let active_win = windows.iter().find(|w| t >= w.t_start && t < w.t_end);
            let target_total = match active_win {
                Some(w) => k_scale * w.flow_mm3_s.powf(true_n),
                None => 0.0,
            };
            let target_f = (1.0 - alpha_true) * target_total;
            let target_s = alpha_true * target_total;
            let cur_tot = f_fast + f_slow;
            let stepping_up = target_total > cur_tot;
            let tf_eff = if stepping_up { 0.025 } else { tau_fast };
            let ts_eff = if stepping_up { 0.025 } else { tau_slow };

            let noise = ((t * 197.0).sin()) * 25.0;
            // Inject a raw HX711 0-count glitch early in `return_1` to verify `sanitize_transient_pts`!
            let is_ret1_glitch = active_win
                .is_some_and(|w| w.label == "return_1" && (t - (w.t_start + 0.075)).abs() < 0.0024);
            let raw = if is_ret1_glitch {
                0.0
            } else {
                rest_base - (f_fast + f_slow) + noise
            };
            samples.push((t, raw));

            f_fast += (target_f - f_fast) * (1.0 - (-dt / tf_eff).exp());
            f_slow += (target_s - f_slow) * (1.0 - (-dt / ts_eff).exp());
            t += dt;
            idx += 1;
        }
        assert!(idx > 400);

        let res = analyze_staircase_flush(&StaircaseAnalyzeInput {
            samples,
            windows,
            rest_before: Some((0.30, 0.92)),
            rest_after: Some((t_cur + 0.58, t_cur + 0.94)),
            filament_area_mm2: cfg.filament_area_mm2,
            ref_flow_mm3_s: 4.8,
        });

        assert!(res.ok, "2-state VE solve failed: {:?}", res.reason);
        let td = res.tau_decay_s.expect("expected tau_decay_s");
        assert!(
            td > res.chute_pa_k0 + 0.006,
            "expected step-down tau_decay ({td}) > step-up chute_pa_k0 ({})",
            res.chute_pa_k0
        );
        let ve_st = res
            .ve_slow_smooth_s
            .expect("expected 2-state ve_slow_smooth_s on Maxwell relaxation");
        assert!(
            (0.115..=0.160).contains(&ve_st),
            "expected ve_slow_smooth_s ~ 0.158, got {ve_st}"
        );
        assert!(
            (res.ve_slow_weight - alpha_true).abs() < 0.08,
            "expected ve_slow_weight ~ {alpha_true}, got {}",
            res.ve_slow_weight
        );
        assert!(
            res.ve_lead_s > 0.0015,
            "expected positive decompression lead ve_lead_s, got {}",
            res.ve_lead_s
        );
    }

    #[test]
    fn staircase_solver_rejects_post_m109_ooze_headspace_tau_outlier_on_pulse1() {
        // Reproduces live K2 Plus 0.8mm PLA trace right after cold-to-hot `M109 S220`:
        // `pulse_1` (`10.7 mm^3/s`, the sole `<= 13.5` pulse on 0.8mm) takes ~0.26s to refill
        // ooze headspace, whereas already-primed `pulse_2..4` rise in `0.036s` and `return_1..4`
        // relax with `tau_fast = 0.036s` + `16%` slow tail (`tau_slow = 0.115s`).
        let cfg = StaircasePlanConfig {
            nozzle_diameter_mm: 0.8,
            ..StaircasePlanConfig::default()
        };
        let plan = plan_staircase_flush(&cfg);
        let mut windows = Vec::new();
        let mut t_cur = 1.0_f64;
        for seg in &plan.segments {
            windows.push(StaircaseStepWindow {
                label: seg.label.clone(),
                flow_mm3_s: seg.flow_mm3_s,
                t_start: t_cur,
                t_end: t_cur + seg.duration_s,
                is_step_pulse: seg.is_step_pulse,
            });
            t_cur += seg.duration_s;
        }
        let t_post_end = t_cur + 0.95;
        let k_scale = 1400.0_f64;
        let true_n = 0.82_f64;
        let alpha = 0.16_f64;
        let rest_base = -3_160_000.0_f64;

        let mut samples = Vec::new();
        let dt = 0.005_f64;
        let mut t = 0.25_f64;
        let mut f_fast = 0.0_f64;
        let mut f_slow = 0.0_f64;
        while t <= t_post_end {
            let active = windows.iter().find(|w| t >= w.t_start && t < w.t_end);
            let target = match active {
                Some(w) if w.label == "base_anchor" => 250.0, // still refilling ooze cavity
                Some(w) => k_scale * w.flow_mm3_s.powf(true_n),
                None => 0.0,
            };
            let stepping_up = target > (f_fast + f_slow);
            let (tf, ts) = if active.is_some_and(|w| w.label == "pulse_1") && stepping_up {
                (0.260, 0.260) // ooze-headspace refill lag on pulse_1!
            } else if stepping_up {
                (0.036, 0.036)
            } else {
                (0.036, 0.115)
            };
            let noise = ((t * 163.0).sin()) * 90.0;
            samples.push((t, rest_base - (f_fast + f_slow) + noise));
            f_fast += ((1.0 - alpha) * target - f_fast) * (1.0 - (-dt / tf).exp());
            f_slow += (alpha * target - f_slow) * (1.0 - (-dt / ts).exp());
            t += dt;
        }

        let res = analyze_staircase_flush(&StaircaseAnalyzeInput {
            samples,
            windows,
            rest_before: Some((0.30, 0.92)),
            rest_after: Some((t_cur + 0.58, t_cur + 0.93)),
            filament_area_mm2: cfg.filament_area_mm2,
            ref_flow_mm3_s: 4.8,
        });
        assert!(res.ok, "solve failed: {:?}", res.reason);
        assert!(
            res.chute_pa_k0 < 0.065,
            "expected ooze-headspace pulse_1 outlier (0.26s) to be rejected in favor of full-nozzle tau (<0.065s), got {}",
            res.chute_pa_k0
        );
        assert!(
            res.ve_lead_s >= 0.0,
            "ve_lead_s must never become negative from ooze-headspace refill: got {}",
            res.ve_lead_s
        );
        assert!(res.ve_slow_weight >= 0.10, "ve_slow_weight={}", res.ve_slow_weight);
    }

    #[test]
    fn staircase_120mm_5pulse_recovers_petg_laminar_n_and_rejects_backlash_inflated_rise_tau() {
        // Reproduces real K2 Plus Run 3 Generic PETG @ 250 C conditions under the SmartPrime v2
        // 120 mm (+5 mm PRE) 5-pulse staircase:
        // - Post-M109 14.5 mm thermal ooze cavity depresses `base_anchor` to ~30% of steady force
        // - Laminar shear-thinning PETG (`n = 0.71`) with cold-core knee at `15.5 mm^3/s`
        // - Mechanical step-up backlash (`tau_rise = 0.078 s` = 1.70x full-nozzle `tau_decay = 0.046 s`)
        // - Periodic 58 ms PRTouch polling gaps!
        let cfg = StaircasePlanConfig {
            total_length_mm: 120.0,
            pre_extrude_mm: 5.0,
            nozzle_diameter_mm: 0.4,
            ..StaircasePlanConfig::default()
        };
        let plan = plan_staircase_flush(&cfg);
        assert_eq!(plan.segments.len(), 11, "expected 5-pulse 11-segment plan");
        assert!(
            (plan.total_extrude_mm - 125.0).abs() < 1.0e-9,
            "expected exact 125.0 mm budget, got {}",
            plan.total_extrude_mm
        );

        let mut windows = Vec::new();
        let mut t_cur = 1.0_f64;
        for seg in &plan.segments {
            windows.push(StaircaseStepWindow {
                label: seg.label.clone(),
                flow_mm3_s: seg.flow_mm3_s,
                t_start: t_cur,
                t_end: t_cur + seg.duration_s,
                is_step_pulse: seg.is_step_pulse,
            });
            t_cur += seg.duration_s;
        }
        let t_post_end = t_cur + 0.96;

        let true_n = 0.71_f64;
        let k_scale = 1450.0_f64;
        let q_knee = 15.5_f64;
        let alpha = 0.22_f64;
        let tau_fast = 0.036_f64;
        let tau_slow = 0.125_f64;
        let rest_base = -2_810_000.0_f64;

        let mut samples = Vec::new();
        let dt = 0.005_f64;
        let mut t = 0.25_f64;
        let mut f_fast = 0.0_f64;
        let mut f_slow = 0.0_f64;
        let mut idx = 0usize;
        while t <= t_post_end {
            let active = windows.iter().find(|w| t >= w.t_start && t < w.t_end);
            let target = match active {
                Some(w) if w.label == "base_anchor" => {
                    // Depressed by post-M109 ooze cavity refill during early anchor
                    0.30 * k_scale * w.flow_mm3_s.powf(true_n)
                }
                Some(w) => {
                    let lam = k_scale * w.flow_mm3_s.powf(true_n);
                    if w.flow_mm3_s > q_knee {
                        lam * (1.0 + 0.14 * (w.flow_mm3_s - q_knee).powf(1.35))
                    } else {
                        lam
                    }
                }
                None => 0.0,
            };
            let stepping_up = target > (f_fast + f_slow);
            // Step-up carries mechanical gear/headspace backlash (`0.078 s`), while step-down
            // decompression reflects the true full-nozzle viscoelastic capacitance (`~0.046 s`).
            let (tf, ts) = if stepping_up {
                (0.078, 0.078)
            } else {
                (tau_fast, tau_slow)
            };
            // Periodic 55 ms PRTouch burst gap (11 skipped 5 ms ticks every 160 ticks)
            if idx % 160 >= 11 {
                let noise = ((t * 179.0).sin()) * 42.0;
                samples.push((t, rest_base - (f_fast + f_slow) + noise));
            }
            f_fast += ((1.0 - alpha) * target - f_fast) * (1.0 - (-dt / tf).exp());
            f_slow += (alpha * target - f_slow) * (1.0 - (-dt / ts).exp());
            t += dt;
            idx += 1;
        }

        let res = analyze_staircase_flush(&StaircaseAnalyzeInput {
            samples,
            windows,
            rest_before: Some((0.30, 0.92)),
            rest_after: Some((t_cur + 0.58, t_cur + 0.94)),
            filament_area_mm2: cfg.filament_area_mm2,
            ref_flow_mm3_s: 4.8,
        });

        assert!(res.ok, "120mm 5-pulse solve failed: {:?}", res.reason);
        assert!(
            (res.pa_exponent - true_n).abs() < 0.05,
            "expected laminar PETG n~{true_n}, got {} (r2={}, knee={:?})",
            res.pa_exponent,
            res.r_squared,
            res.cold_core_knee_mm3_s
        );
        assert!(
            res.r_squared >= 0.96,
            "expected >=3-point high R^2 >= 0.96, got {}",
            res.r_squared
        );
        assert!(
            res.chute_pa_k0 <= 0.058,
            "expected backlash-inflated 0.078s rise tau to be rejected in favor of full-nozzle tau_decay ({:?}), got {}",
            res.tau_decay_s,
            res.chute_pa_k0
        );
        let knee = res
            .cold_core_knee_mm3_s
            .expect("expected cold-core knee near 15.5 mm^3/s");
        assert!(
            (13.5..=20.0).contains(&knee),
            "unexpected cold_core_knee_mm3_s={knee}"
        );
    }

    #[test]
    fn staircase_2point_fallback_never_reports_fake_r2_one() {
        // When an early cold-core knee forces a 4-pulse staircase down to only 2 laminar points,
        // algebraic `R^2 = 1.000` has zero degrees of freedom and MUST be capped <= 0.80 so
        // Stage-2 fusion never treats a 2-point fallback as a high-R^2 ground-truth sanity gate!
        let cfg = StaircasePlanConfig {
            total_length_mm: 90.0,
            pre_extrude_mm: 5.0,
            nozzle_diameter_mm: 0.8,
            ..StaircasePlanConfig::default()
        };
        let plan = plan_staircase_flush(&cfg);
        let mut windows = Vec::new();
        let mut t_cur = 1.0_f64;
        for seg in &plan.segments {
            windows.push(StaircaseStepWindow {
                label: seg.label.clone(),
                flow_mm3_s: seg.flow_mm3_s,
                t_start: t_cur,
                t_end: t_cur + seg.duration_s,
                is_step_pulse: seg.is_step_pulse,
            });
            t_cur += seg.duration_s;
        }
        let target_by_label = |lbl: &str| -> f64 {
            match lbl {
                "base_anchor" => 665.0,
                "pulse_1" => 4_265.0,
                "return_1" => 1_499.0,
                "pulse_2" => 21_476.0,
                "return_2" => 5_811.0,
                "pulse_3" => 71_634.0,
                "return_3" => 9_879.0,
                "pulse_4" => 149_004.0,
                "return_4" => 22_039.0,
                _ => 0.0,
            }
        };
        let rest_base = -3_157_000.0_f64;
        let mut samples = Vec::new();
        let mut t = 0.2_f64;
        while t <= t_cur + 1.0 {
            let mut f = 0.0_f64;
            for w in &windows {
                if t >= w.t_start && t <= w.t_end {
                    f = target_by_label(&w.label);
                    break;
                }
            }
            samples.push((t, rest_base - f + (t * 151.0).sin() * 120.0));
            t += 0.005;
        }
        let res = analyze_staircase_flush(&StaircaseAnalyzeInput {
            samples,
            windows,
            rest_before: Some((0.25, 0.90)),
            rest_after: Some((t_cur + 0.60, t_cur + 0.94)),
            filament_area_mm2: cfg.filament_area_mm2,
            ref_flow_mm3_s: 4.8,
        });
        assert!(res.ok, "expected fallback solve to succeed: {:?}", res.reason);
        assert!(
            res.r_squared <= 0.80,
            "2-point fallback must cap R^2 <= 0.80, got {}",
            res.r_squared
        );
    }
}
