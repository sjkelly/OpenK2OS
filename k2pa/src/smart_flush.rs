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
    let base_q = (2.4 * area_scale.sqrt()).min(0.45 * max_q).max(0.8);

    // 4 progressive pulse tiers spanning `[0.25 * max_q .. max_q]`
    let pulse_qs = [
        (base_q + 0.22 * (max_q - base_q)).max(base_q + 0.4),
        (base_q + 0.48 * (max_q - base_q)).max(base_q + 0.8),
        (base_q + 0.74 * (max_q - base_q)).max(base_q + 1.2),
        max_q.max(base_q + 1.6),
    ];

    // Fixed fractions of `total_flush` summing strictly to `1.000000`:
    //   anchor: 0.12 (15.8 mm with PRE=5, refilling ~14 mm post-wipe/M109 ooze cavity before pulse_1),
    //   p1=0.14, d1=0.015, p2=0.20, d2=0.015, p3=0.22, d3=0.015, p4=0.26, d4=0.015
    //   0.12 + (0.14 + 0.20 + 0.22 + 0.26) + 4 * 0.015 = 0.12 + 0.82 + 0.06 = 1.00!
    let anchor_len = pre + 0.12 * total_flush;
    let pulse_fracs = [0.14, 0.20, 0.22, 0.26];
    let dwell_len = 0.015 * total_flush;

    let mut segments = Vec::with_capacity(9);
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

/// Fit first-order exponential rise with dead-time `t_d`:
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
    let mut has_low_anchor = false;
    let mut tau_lows: Vec<f64> = Vec::new();
    let mut tau_highs: Vec<f64> = Vec::new();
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

        // Fit exponential rise time constant `\tau` on step-up pulses
        let tau_s = if win.is_step_pulse && !step_released && steady_force > prev_steady_force + 4.0 * noise_floor {
            let rise_end = (win.t_start + 0.90).min(win.t_end);
            let mut rise_pts: Vec<(f64, f64)> = detrended
                .iter()
                .filter(|&&(t, _)| t >= win.t_start - 0.04 && t <= rise_end)
                .map(|&(t, v)| (t - win.t_start, v))
                .collect();
            if rise_pts.len() >= 5 {
                let tau = fit_step_tau(&mut rise_pts, prev_steady_force, steady_force);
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
        } else {
            None
        };

        if win.is_step_pulse {
            if step_released {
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
            }
        } else {
            if steady_force > 1.8 * noise_floor && !has_low_anchor {
                fit_points.push((win.flow_mm3_s, steady_force));
                has_low_anchor = true;
            }
            prev_steady_force = steady_force.max(0.0);
            if prev_clean_q == 0.0 {
                prev_clean_q = win.flow_mm3_s;
            }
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
    // Above ~20 mm^3/s, unmelted cold-core filament entering the melt zone bends F(Q) upward
    // super-linearly (`n_raw > 1.0`, matching `hark_flow_cal.py` `fit_max_flow`); prefer the
    // laminar fully-molten subset (`Q <= 20 mm^3/s`) for shear-thinning `n` and detect the
    // cold-core knee where F(Q) exceeds laminar `K * Q^n` by > 35%.
    let mut cold_core_knee: Option<f64> = None;
    let mut laminar_pts: Vec<(f64, f64)> = fit_points
        .iter()
        .copied()
        .filter(|&(q, _)| q <= 20.0)
        .collect();
    if laminar_pts.len() >= 2 {
        if let Some((mut lam_ln_k, mut lam_n, mut lam_r2)) = fit_log_log(&laminar_pts) {
            // Right after a cold-to-hot `M109`, unmelted core can already bend `pulse_2` (`~19 mm^3/s`)
            // super-linearly (`lam_n > 1.15`). Refine on the lowest-flow pair (`Q <= 14 mm^3/s`) when available.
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
                }
            }
        }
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

    let chute_pa_k0 = if !tau_lows.is_empty() {
        median(&tau_lows)
    } else if !tau_highs.is_empty() {
        median(&tau_highs) * 1.15
    } else {
        0.040
    };
    let tau_high_s = if !tau_highs.is_empty() {
        Some(py_round(median(&tau_highs), 4))
    } else {
        None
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
}
