//! Stage-2 Single-Frame Optical Flow+Z and Non-Linear PA + Flow-Droop Analyzers
//! (`SMART_PRIME_CAL` Stage 2).
//!
//! Fits the entire optical pre-print calibration into **two `1600x1200` snapshots** at
//! `Z = 12.0 mm` (`~33.0 x 24.7 mm` FOV at `~48.5 px/mm`):
//! 1. **Frame 1 (`analyze_flow_smart_frame`) — Zone A (`18.6 x 10.0 mm`):**
//!    - Left sub-zone: 3 isolated Layer-1 vertical lines at `x_rel = -8.6, -6.8, -5.0 mm`
//!      (`1.80 mm` center pitch) -> self-calibrates exact in-frame `px_per_mm`, anchors the X
//!      coordinate origin against `+-2.5 mm` camera offset drift, and measures Layer-1 squished
//!      bead width `w_{L1}`.
//!    - Right sub-zone: 3 adjacent 2-layer cross-raster micro-patches (`3.6 x 9.2 mm` each at
//!      `0.94 * m_prior`, `1.00 * m_prior`, `1.06 * m_prior`) -> solves Z-decoupled Layer-2
//!      `best_flow_ratio` `m_0`, then solves residual first-layer Z height error `\Delta z_0`
//!      from `w_{L1}` and `m_0`.
//! 2. **Frame 2 (`analyze_pa_smart_frame`) — Zone B (`27.0 x 20.0 mm`):**
//!    - 4 vertically stacked counter-propagating zero-retract nested speed-change hairpin pairs
//!      (`pair_spacing = 1.9 mm`, `pitch_y = 4.0 mm`, `fast_len = 12.5 mm`, `slow_len = 5.0 mm`,
//!      laminar `Q_high = 11.5 mm^3/s`, `ACCEL = 2200 mm/s^2`):
//!      - Pair 0 (`y_rel = +6.0 mm`): `Q_slow -> Q_high` at `k_lo = 0.45 * k_prior`
//!      - Pair 1 (`y_rel = +2.0 mm`): `Q_slow -> Q_high` at `k_hm = 0.95 * k_prior`
//!      - Pair 2 (`y_rel = -2.0 mm`): `Q_slow -> Q_mid`  at `k_mid = 1.00 * k_prior`
//!      - Pair 3 (`y_rel = -6.0 mm`): `Q_slow -> Q_high` at `k_hi = 1.55 * k_prior`
//!    - Self-registers true horizontal centerline `x_mid` from the vertical U-turn bars (cancelling
//!      `+-3.5 mm` nozzle-camera `offset_x` drift), uses local bracketed zero-crossing across the
//!      3 `Q_high` pairs (immune to single outer-pair contamination and uncalibrated priors), and
//!      measures symmetric bright-center steady-width droop `flow_droop_beta` (`Pair 1` vs `Pair 2`).

use serde::{Deserialize, Serialize};

use crate::img::{GrayF32, RgbImage};

fn median(vals: &mut [f64]) -> f64 {
    if vals.is_empty() {
        return 0.0;
    }
    vals.sort_by(|a, b| a.total_cmp(b));
    let m = vals.len() / 2;
    if vals.len() % 2 == 1 {
        vals[m]
    } else {
        0.5 * (vals[m - 1] + vals[m])
    }
}

fn trimmed_mean(vals: &mut [f64], trim_frac: f64) -> f64 {
    if vals.is_empty() {
        return 0.0;
    }
    vals.sort_by(|a, b| a.total_cmp(b));
    let k = ((vals.len() as f64) * trim_frac).floor() as usize;
    let slice = if 2 * k < vals.len() {
        &vals[k..vals.len() - k]
    } else {
        vals
    };
    slice.iter().sum::<f64>() / (slice.len() as f64)
}

fn round_n(v: f64, digits: i32) -> f64 {
    let p = 10.0f64.powi(digits);
    (v * p).round() / p
}

/// Carreau-regularized chord-secant effective PA gain `k_eff` over a filament speed step
/// `v_slow -> v_fast` under `\Phi(v) = (k_0 * v_c / n) * ((1 + v / v_c)^n - 1)`:
///   `k_eff = (\Phi(v_fast) - \Phi(v_slow)) / (v_fast - v_slow) = k_0 * S(v_slow, v_fast; n, v_c)`.
pub fn carreau_secant_factor(v_slow: f64, v_fast: f64, n_raw: f64, v_c: f64) -> f64 {
    let n = n_raw.clamp(0.25, 1.0);
    if v_c <= 0.0 || (n - 1.0).abs() <= 1.0e-6 || (v_fast - v_slow).abs() <= 1.0e-6 {
        return 1.0;
    }
    let vs = v_slow.max(0.0);
    let vf = v_fast.max(vs + 1.0e-6);
    let phi_s = (v_c / n) * ((1.0 + vs / v_c).powf(n) - 1.0);
    let phi_f = (v_c / n) * ((1.0 + vf / v_c).powf(n) - 1.0);
    ((phi_f - phi_s) / (vf - vs)).clamp(0.15, 1.0)
}

// ============================================================================
// Frame 1: Single-Frame Self-Calibrated 2-Layer Flow + First-Layer Z Analyzer
// ============================================================================

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SmartFlowFrameConfig {
    /// Prior filament flow multiplier `m_prior` (default `1.00`).
    pub prior_flow_ratio: f64,
    /// Flow multipliers printed on the 3 Layer-2 micro-patches (`[m_low, m_mid, m_high]`).
    pub patch_flows: [f64; 3],
    /// Center-to-center pitch of the 3 isolated Layer-1 left lines (mm, default `1.80`).
    pub line_pitch_mm: f64,
    /// Commanded X offset of Pitch Line 3 (rightmost isolated line) from Zone A center (mm, default `-5.0`).
    pub line3_x_rel_mm: f64,
    /// Commanded X centers of the 3 micro-patches relative to Zone A center (mm, default `[-1.6, 2.8, 7.2]`).
    pub patch_centers_x_rel_mm: [f64; 3],
    /// Commanded Layer-1 line width `w_cmd` (mm, default `0.45` for `0.4 mm` nozzle).
    pub target_l1_width_mm: f64,
    /// Commanded Layer-1 height `h_1` (mm, default `0.20`).
    pub layer1_height_mm: f64,
    /// Layer-2 raster spacing (mm, default `0.40`).
    pub patch_line_spacing_mm: f64,
    /// Nominal fallback `px_per_mm` (default `48.5`).
    pub nominal_px_per_mm: f64,
}

impl Default for SmartFlowFrameConfig {
    fn default() -> Self {
        Self {
            prior_flow_ratio: 1.0,
            patch_flows: [0.94, 1.00, 1.06],
            line_pitch_mm: 1.80,
            line3_x_rel_mm: -5.0,
            patch_centers_x_rel_mm: [-1.6, 2.8, 7.2],
            target_l1_width_mm: 0.45,
            layer1_height_mm: 0.20,
            patch_line_spacing_mm: 0.40,
            nominal_px_per_mm: 48.5,
        }
    }
}

impl SmartFlowFrameConfig {
    pub fn for_nozzle_and_prior(nozzle_d: f64, prior_flow: f64, nominal_px_per_mm: f64) -> Self {
        let m = prior_flow.clamp(0.75, 1.25);
        let nd = nozzle_d.clamp(0.2, 1.0);
        Self {
            prior_flow_ratio: m,
            patch_flows: [
                round_n(0.94 * m, 4),
                round_n(1.00 * m, 4),
                round_n(1.06 * m, 4),
            ],
            line_pitch_mm: round_n((2.6 * nd).clamp(1.80, 2.20), 2),
            line3_x_rel_mm: -5.0,
            patch_centers_x_rel_mm: [-1.6, 2.8, 7.2],
            target_l1_width_mm: round_n((1.12 * nd).max(0.42), 3),
            layer1_height_mm: round_n((0.50 * nd).clamp(0.16, 0.32), 3),
            patch_line_spacing_mm: round_n((0.98 * nd).max(0.38), 3),
            nominal_px_per_mm: nominal_px_per_mm.max(20.0),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SmartPatchMetrics {
    pub flow_ratio: f64,
    pub roi_x0: usize,
    pub roi_x1: usize,
    pub gap_score: f64,
    pub ridge_score: f64,
    pub signed_balance: f64,
    pub defect_score: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SmartFlowFrameResult {
    pub ok: bool,
    pub reason: Option<String>,
    pub px_per_mm: f64,
    pub measured_l1_width_mm: f64,
    pub best_flow_ratio: f64,
    /// Decoupled first-layer nozzle height error `\hat{z}_{L1} - h_{L1}` (mm; `> 0` = nozzle too high).
    pub est_z_error_mm: f64,
    /// Gentle damped & clamped `SET_GCODE_OFFSET Z_ADJUST` recommendation (`[-0.035, +0.035] mm`).
    pub recommended_z_adjust_mm: f64,
    pub confidence: f64,
    pub contrast_snr: f64,
    pub patches: Vec<SmartPatchMetrics>,
}

fn parabolic_vertex_3(pts: [(f64, f64); 3]) -> Option<f64> {
    let (x0, y0) = pts[0];
    let (x1, y1) = pts[1];
    let (x2, y2) = pts[2];
    let d01 = x0 - x1;
    let d02 = x0 - x2;
    let d12 = x1 - x2;
    if d01.abs() < 1e-9 || d02.abs() < 1e-9 || d12.abs() < 1e-9 {
        return None;
    }
    let denom = d01 * d02 * d12;
    // Standard 3-point Lagrange parabola y = A*x^2 + B*x + C
    let a = (x2 * (y1 - y0) + x1 * (y0 - y2) + x0 * (y2 - y1)) / denom;
    let b = (x2 * x2 * (y0 - y1) + x1 * x1 * (y2 - y0) + x0 * x0 * (y1 - y2)) / denom;
    // Note: with x0 < x1 < x2, denom < 0 so convex upward bowl has a > 0 ONLY after sign check:
    // Let's verify on y = (x - 1)^2 at x = 0, 1, 2 -> y = 1, 0, 1:
    // d01 = -1, d02 = -2, d12 = -1 -> denom = -2.
    // num_a = 2*(0 - 1) + 1*(1 - 1) + 0 = -2 -> a = (-2)/(-2) = +1 > 0!
    if a <= 1.0e-6 {
        return None;
    }
    Some(-b / (2.0 * a))
}

fn score_vertical_raster_roi(
    luma: &GrayF32,
    x0: usize,
    x1: usize,
    y0: usize,
    y1: usize,
    period_px: f64,
) -> (f64, f64, f64) {
    let roi_w = x1.saturating_sub(x0);
    let roi_h = y1.saturating_sub(y0);
    if roi_w < 8 || roi_h < 12 {
        return (1.0, 1.0, 2.0);
    }
    let mut col_raw = vec![0.0f64; roi_w];
    for (x, slot) in col_raw.iter_mut().enumerate() {
        let mut s = 0.0;
        for y in y0..y1 {
            s += luma.get(x0 + x, y) as f64;
        }
        *slot = s / (roi_h as f64);
    }
    // Detrend strictly inside `[0..roi_w]` over an integer-period box window (`~2 * period_px`)
    // so dark bare-PEI gaps outside `[x0..x1]` never bleed halo into the patch!
    let half_win = (period_px.round() as usize).max(4).min(roi_w / 2);
    let mut p0 = vec![0.0f64; roi_w];
    for x in 0..roi_w {
        let mut s = 0.0;
        let mut cnt = 0usize;
        let lo = x.saturating_sub(half_win);
        let hi = (x + half_win).min(roi_w - 1);
        for &v in &col_raw[lo..=hi] {
            s += v;
            cnt += 1;
        }
        p0[x] = col_raw[x] - s / (cnt.max(1) as f64);
    }
    let mean_p = p0.iter().sum::<f64>() / (roi_w as f64);
    for v in &mut p0 {
        *v -= mean_p;
    }

    let mut neg_e = 0.0;
    let mut pos_e = 0.0;
    for &v in &p0 {
        if v < 0.0 {
            neg_e += v * v;
        } else {
            pos_e += v * v;
        }
    }
    let neg_rms = (neg_e / (roi_w as f64)).sqrt();
    let pos_rms = (pos_e / (roi_w as f64)).sqrt();

    let mut best_harm = 0.0f64;
    let p_base = period_px.max(4.0);
    for k_step in -4i32..=4 {
        let p = p_base * (1.0 + 0.02 * (k_step as f64));
        let omega = 2.0 * std::f64::consts::PI / p;
        let mut re = 0.0;
        let mut im = 0.0;
        for (i, &v) in p0.iter().enumerate() {
            let ang = omega * (i as f64);
            re += v * ang.cos();
            im += v * ang.sin();
        }
        let amp = 2.0 * re.hypot(im) / (roi_w as f64);
        if amp > best_harm {
            best_harm = amp;
        }
    }

    let mut gy2_sum = 0.0;
    let mut luma_sum = 0.0;
    let mut cnt = 0usize;
    for y in (y0 + 1)..y1.saturating_sub(1) {
        for x in (x0 + 1)..x1.saturating_sub(1) {
            luma_sum += luma.get(x, y) as f64;
            // Measure along-bead (`Y`) surface tearing/rippling so clean parallel under-extrusion
            // valleys across `X` do not inflate over-extrusion `ridge_score`!
            let gy = (luma.get(x, y + 1) - luma.get(x, y - 1)) as f64;
            gy2_sum += gy * gy;
            cnt += 1;
        }
    }
    let norm = (luma_sum / (cnt.max(1) as f64)).max(40.0);
    let along_roughness = (gy2_sum / (cnt.max(1) as f64)).sqrt() / norm;

    let valley_bias = (neg_rms / (pos_rms + 1.0e-6)).clamp(0.35, 2.6);
    let gap_score = (best_harm / norm) * valley_bias;
    let ridge_bias = (pos_rms / (neg_rms + 1.0e-6)).clamp(0.35, 2.6);
    let ridge_score = 0.55 * (pos_rms / norm) * ridge_bias + 0.85 * along_roughness;
    (gap_score, ridge_score, gap_score + ridge_score)
}

pub fn analyze_flow_smart_frame(
    img: &RgbImage,
    cfg: &SmartFlowFrameConfig,
    mut overlay: Option<&mut RgbImage>,
) -> SmartFlowFrameResult {
    let fail = |reason: String, snr: f64| SmartFlowFrameResult {
        ok: false,
        reason: Some(reason),
        px_per_mm: cfg.nominal_px_per_mm,
        measured_l1_width_mm: cfg.target_l1_width_mm,
        best_flow_ratio: cfg.prior_flow_ratio,
        est_z_error_mm: 0.0,
        recommended_z_adjust_mm: 0.0,
        confidence: 0.0,
        contrast_snr: snr,
        patches: Vec::new(),
    };

    let w = img.width;
    let h = img.height;
    if w < 160 || h < 120 {
        return fail("image too small for smart flow frame".into(), 0.0);
    }

    let blur_r = (w.min(h) / 10).max(16);
    let contrast = img.filament_contrast(blur_r);
    let luma = img.to_luma();

    // 1. Scan left 58% of frame for the 3 isolated Layer-1 vertical lines (`x_rel ~ -8.6, -6.8, -5.0 mm`),
    //    filtering by single-line width (`<= 2.2 * target_l1_width_mm`) so `3.6 mm` wide solid patches
    //    are automatically ignored even under `+-3.5 mm` camera offset shift!
    let cx_nom = 0.5 * (w as f64);
    let cy_nom = 0.5 * (h as f64);
    let nom_scale = cfg.nominal_px_per_mm.max(20.0);
    let left_x0 = ((cx_nom + (cfg.line3_x_rel_mm - 2.0 * cfg.line_pitch_mm - 4.2) * nom_scale)
        .round()
        .max(6.0) as usize)
        .min(w / 2);
    let left_x1 = ((w * 58) / 100).max(left_x0 + 32).min(w - 6);
    let line_y0 = ((cy_nom - 3.2 * nom_scale).round().max(8.0) as usize).min(h / 2);
    let line_y1 = ((cy_nom + 3.2 * nom_scale).round().min((h - 8) as f64) as usize).max(line_y0 + 16);

    // Polarity-matched signed luma avoids `filament_contrast`'s `dark_map` creating ghost peaks
    // over glint-free bare black PEI beside bright/white Layer-1 lines.
    let mut border_vals = Vec::new();
    for y in (0..24.min(h)).chain((h.saturating_sub(24))..h) {
        for x in (0..w).step_by(4) {
            border_vals.push(luma.get(x, y) as f64);
        }
    }
    let border_luma = if border_vals.is_empty() {
        0.0
    } else {
        median(&mut border_vals)
    };
    let mut patch_vals = Vec::new();
    let px_lo = (w * 42) / 100;
    let px_hi = (w * 82) / 100;
    for y in (line_y0..line_y1).step_by(4) {
        for x in (px_lo..px_hi).step_by(4) {
            patch_vals.push(luma.get(x, y) as f64);
        }
    }
    let patch_luma = if patch_vals.is_empty() {
        border_luma
    } else {
        median(&mut patch_vals)
    };
    let flow_luma_delta = patch_luma - border_luma;
    let use_signed_luma = flow_luma_delta.abs() >= 20.0;
    let flow_pol = flow_luma_delta.signum();

    let left_w = left_x1 - left_x0;
    let mut left_prof = vec![0.0f64; left_w];
    let inv_h = 1.0 / ((line_y1 - line_y0).max(1) as f64);
    for x in 0..left_w {
        if use_signed_luma {
            let mut s = 0.0;
            for y in line_y0..line_y1 {
                s += luma.get(left_x0 + x, y) as f64;
            }
            left_prof[x] = (flow_pol * (s * inv_h - border_luma)).max(0.0);
        } else {
            let mut s = 0.0;
            for y in line_y0..line_y1 {
                s += contrast.get(left_x0 + x, y) as f64;
            }
            left_prof[x] = s * inv_h;
        }
    }

    let mut sorted_lp = left_prof.clone();
    sorted_lp.sort_by(|a, b| a.total_cmp(b));
    let bg = sorted_lp[(sorted_lp.len() * 15) / 100];
    let hi = sorted_lp[((sorted_lp.len() * 98) / 100).min(sorted_lp.len() - 1)];
    let snr = (hi - bg).max(0.0);
    if snr < 10.0 {
        return fail(format!("low Layer-1 pitch-line contrast (snr={snr:.1})"), snr);
    }
    let exp_p = cfg.line_pitch_mm * nom_scale;
    // Separate wide opaque 2-layer patches (`3.6 mm` each, `>= 175 px`) from isolated squished
    // translucent Layer-1 pitch lines (up to `~1.3 mm = 65 px` with specular meniscus halo).
    let patch_min_w_px = (1.35 * exp_p).max(95.0);
    let max_single_line_px = (2.6 * cfg.target_l1_width_mm * nom_scale).max(0.86 * exp_p);

    // 5-column horizontal box smooth suppresses single-column PEI glint spikes without blurring
    // 88 px pitch spacing.
    let mut sm_prof = vec![0.0f64; left_w];
    for (i, slot) in sm_prof.iter_mut().enumerate() {
        let lo = i.saturating_sub(2);
        let hi = (i + 2).min(left_w - 1);
        let mut s = 0.0;
        for &v in &left_prof[lo..=hi] {
            s += v;
        }
        *slot = s / ((hi - lo + 1) as f64);
    }

    // Locate the left boundary of the first wide 2-layer patch so opaque patches NEVER inflate
    // the binarization threshold above dim translucent Layer-1 line centers!
    let thr_patch = bg + 0.45 * snr;
    let mut first_patch_idx: Option<usize> = None;
    {
        let mut i = 1usize;
        while i + 1 < left_w {
            if sm_prof[i] >= thr_patch {
                let s_idx = i;
                while i + 1 < left_w && sm_prof[i] >= thr_patch {
                    i += 1;
                }
                if ((i - s_idx) as f64) >= patch_min_w_px {
                    first_patch_idx = Some(s_idx);
                    break;
                }
            } else {
                i += 1;
            }
        }
    }

    let scan_end = match first_patch_idx {
        Some(ps) if ps >= 64 => ps.saturating_sub((0.28 * nom_scale).round() as usize).max(48),
        _ => left_w,
    };
    let sub_prof = &sm_prof[..scan_end];
    let mut s_sub = sub_prof.to_vec();
    s_sub.sort_by(|a, b| a.total_cmp(b));
    let sub_bg = s_sub[(s_sub.len() * 15) / 100];
    let sub_hi = s_sub[((s_sub.len() * 98) / 100).min(s_sub.len() - 1)];
    let sub_snr = (sub_hi - sub_bg).max(0.0);
    if sub_snr < 10.0 {
        return fail(format!("low Layer-1 pitch-line contrast (snr={sub_snr:.1})"), snr);
    }

    // Threshold at 0.28 of pre-patch Layer-1 SNR so translucent hollow-core white PETG lines
    // remain single unified blobs, and merge any split double-ridge edges within `0.28 * exp_p`.
    let thr = sub_bg + 0.28 * sub_snr;
    let mut raw_segs: Vec<(usize, usize)> = Vec::new();
    {
        let mut i = 1usize;
        let len = sub_prof.len();
        while i + 1 < len {
            if sub_prof[i] >= thr {
                let s_idx = i;
                while i + 1 < len && sub_prof[i] >= thr {
                    i += 1;
                }
                let e_idx = i;
                if s_idx >= 2 && e_idx + 2 < len && e_idx - s_idx >= 3 {
                    raw_segs.push((s_idx, e_idx));
                }
            } else {
                i += 1;
            }
        }
    }
    let mut merged: Vec<(usize, usize)> = Vec::new();
    for (s_idx, e_idx) in raw_segs {
        if let Some(last) = merged.last_mut() {
            if ((s_idx.saturating_sub(last.1)) as f64) < 0.28 * exp_p
                && ((e_idx - last.0) as f64) <= max_single_line_px
            {
                last.1 = e_idx;
                continue;
            }
        }
        merged.push((s_idx, e_idx));
    }

    let mut centers = Vec::new();
    let mut widths = Vec::new();
    let sub_len = sub_prof.len();
    for (s_idx, e_idx) in merged {
        let mut pk_v = 0.0f64;
        for &v in &sub_prof[s_idx..e_idx] {
            if v > pk_v {
                pk_v = v;
            }
        }
        let half = sub_bg + 0.50 * (pk_v - sub_bg);
        let mut l_pos = s_idx as f64;
        for k in s_idx.max(1)..e_idx {
            if sub_prof[k] >= half {
                if sub_prof[k - 1] <= half {
                    let den = (sub_prof[k] - sub_prof[k - 1]).max(1.0e-6);
                    l_pos = (k - 1) as f64 + (half - sub_prof[k - 1]) / den;
                } else {
                    l_pos = k as f64;
                }
                break;
            }
        }
        let mut r_pos = e_idx as f64;
        for k in (s_idx..e_idx.min(sub_len.saturating_sub(1))).rev() {
            if sub_prof[k] >= half {
                if sub_prof[k + 1] <= half {
                    let den = (sub_prof[k] - sub_prof[k + 1]).max(1.0e-6);
                    r_pos = (k as f64) + (sub_prof[k] - half) / den;
                } else {
                    r_pos = k as f64;
                }
                break;
            }
        }
        let w_px = r_pos - l_pos;
        if w_px >= 4.0 && w_px <= max_single_line_px {
            centers.push((left_x0 as f64) + 0.5 * (l_pos + r_pos));
            widths.push(w_px);
        }
    }

    if centers.len() < 2 {
        return fail(
            format!(
                "need >= 2 isolated Layer-1 pitch lines in Zone A (found {})",
                centers.len()
            ),
            snr,
        );
    }

    // Search all ordered triplets `(a < b < c)` matching expected pitch so stray edge glints or
    // isolated dots can never force a bad consecutive triplet!
    if centers.len() > 3 {
        let mut best_t: Option<(usize, usize, usize)> = None;
        let mut best_err = f64::INFINITY;
        for a in 0..centers.len() {
            for b in (a + 1)..centers.len() {
                let p1 = centers[b] - centers[a];
                if p1 < 0.65 * exp_p || p1 > 1.40 * exp_p {
                    continue;
                }
                for c in (b + 1)..centers.len() {
                    let p2 = centers[c] - centers[b];
                    if p2 < 0.65 * exp_p || p2 > 1.40 * exp_p {
                        continue;
                    }
                    let err = (p1 - exp_p).abs() + (p2 - exp_p).abs() + 1.5 * (p1 - p2).abs();
                    if err < best_err {
                        best_err = err;
                        best_t = Some((a, b, c));
                    }
                }
            }
        }
        if let Some((a, b, c)) = best_t {
            centers = vec![centers[a], centers[b], centers[c]];
            widths = vec![widths[a], widths[b], widths[c]];
        } else {
            let n = centers.len();
            centers = centers[n - 3..].to_vec();
            widths = widths[n - 3..].to_vec();
        }
    }

    let mut pitches: Vec<f64> = centers.windows(2).map(|p| p[1] - p[0]).collect();
    let med_pitch_px = median(&mut pitches);
    let px_per_mm = med_pitch_px / cfg.line_pitch_mm;
    let ppm_lo = (0.65 * nom_scale).max(20.0);
    let ppm_hi = (1.45 * nom_scale).min(140.0);
    if !(ppm_lo..=ppm_hi).contains(&px_per_mm) {
        return fail(
            format!("implausible self-calibrated px_per_mm={px_per_mm:.2} (expected {ppm_lo:.1}..{ppm_hi:.1})"),
            snr,
        );
    }
    let med_w_px = median(&mut widths);
    let measured_l1_width_mm = med_w_px / px_per_mm;

    // Anchor optical X origin directly to the rightmost detected pitch line (`line3_x_rel_mm`)
    let line3_px = *centers.last().unwrap();
    let x_origin_px = line3_px - cfg.line3_x_rel_mm * px_per_mm;

    // 2. Evaluate the 3 adjacent Layer-2 cross-raster micro-patches
    let patch_half_w_px = (1.15 * px_per_mm).round().max(12.0);
    let patch_y0 = ((cy_nom - 2.8 * px_per_mm).round().max(8.0) as usize).min(h / 2);
    let patch_y1 = ((cy_nom + 2.8 * px_per_mm).round().min((h - 8) as f64) as usize).max(patch_y0 + 20);
    let period_px = cfg.patch_line_spacing_mm * px_per_mm;

    let mut patches = Vec::with_capacity(3);
    for k in 0..3 {
        let cx_patch = x_origin_px + cfg.patch_centers_x_rel_mm[k] * px_per_mm;
        let x0 = (cx_patch - patch_half_w_px).round().max(4.0) as usize;
        let x1 = ((cx_patch + patch_half_w_px).round() as usize).min(w.saturating_sub(4));
        if x1 <= x0 + 10 {
            return fail(format!("micro-patch {} clipped outside camera FOV", k + 1), snr);
        }
        let (gap_s, ridge_s, def_s) =
            score_vertical_raster_roi(&luma, x0, x1, patch_y0, patch_y1, period_px);
        patches.push(SmartPatchMetrics {
            flow_ratio: cfg.patch_flows[k],
            roi_x0: x0,
            roi_x1: x1,
            gap_score: round_n(gap_s, 5),
            ridge_score: round_n(ridge_s, 5),
            signed_balance: round_n(ridge_s - gap_s, 5),
            defect_score: round_n(def_s, 5),
        });
    }

    // Solve optimal Layer-2 flow_ratio `m_0`:
    //   1) Parabolic vertex of 3-point `defect_score` if interior convex bowl,
    //   2) Else linear interpolation of `gap_score` down-slope vs `ridge_score` up-slope.
    let f_lo = cfg.patch_flows[0];
    let f_hi = cfg.patch_flows[2];
    let bowl_cand = parabolic_vertex_3([
        (patches[0].flow_ratio, patches[0].defect_score),
        (patches[1].flow_ratio, patches[1].defect_score),
        (patches[2].flow_ratio, patches[2].defect_score),
    ])
    .map(|f| f.clamp(f_lo - 0.025, f_hi + 0.025));

    let gap_falls = patches[0].gap_score > patches[2].gap_score;
    let ridge_rises = patches[2].ridge_score > patches[0].ridge_score;

    let bal_zero_cand = {
        let b0 = patches[0].ridge_score - patches[0].gap_score;
        let b2 = patches[2].ridge_score - patches[2].gap_score;
        if b0 <= 0.0 && b2 >= 0.0 && b2 > b0 + 1.0e-5 {
            let f_cross = f_lo + (0.0 - b0) * (f_hi - f_lo) / (b2 - b0);
            Some(f_cross.clamp(f_lo, f_hi))
        } else {
            None
        }
    };

    let min_idx = patches
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| a.defect_score.total_cmp(&b.defect_score))
        .map(|(idx, _)| idx)
        .unwrap_or(1);

    let best_flow_raw = match (bowl_cand, bal_zero_cand) {
        (Some(bv), Some(zv)) => 0.65 * bv + 0.35 * zv,
        (Some(bv), None) => bv,
        (None, Some(zv)) => zv,
        (None, None) => patches[min_idx].flow_ratio,
    };
    let best_flow_ratio = round_n(best_flow_raw.clamp(0.75, 1.25), 4);

    // 3. Decouple first-layer Z squish error `\Delta z_0` using true Layer-2 `best_flow_ratio`:
    //    Actual volume extruded per mm on the Layer-1 lines (printed at `prior_flow_ratio`):
    //      A_actual = h_1 * w_cmd * (prior_flow_ratio / best_flow_ratio)
    //      z_actual = A_actual / measured_l1_width_mm
    let actual_area_mm2 =
        cfg.layer1_height_mm * cfg.target_l1_width_mm * (cfg.prior_flow_ratio / best_flow_ratio.max(0.5));
    let est_z_actual = actual_area_mm2 / measured_l1_width_mm.max(0.15);
    let est_z_error_mm = round_n(est_z_actual - cfg.layer1_height_mm, 4);

    // Gentle 60% damped micro Z-offset trim (`> 0` error = nozzle too high -> negative Z_ADJUST lowers nozzle),
    // deadbanded inside `+-0.006 mm` and safety-clamped to `[-0.035, +0.035] mm`.
    let recommended_z_adjust_mm = if est_z_error_mm.abs() < 0.006 {
        0.0
    } else {
        round_n((-0.60 * est_z_error_mm).clamp(-0.035, 0.035), 4)
    };

    let edge_def = patches[0].defect_score.max(patches[2].defect_score).max(1.0e-6);
    let bowl_depth = ((patches[0].defect_score.min(patches[2].defect_score) - patches[1].defect_score)
        / edge_def)
        .clamp(-0.2, 1.0);
    let trend_bonus = (if gap_falls { 0.30 } else { 0.0 }) + (if ridge_rises { 0.30 } else { 0.0 });
    let snr_bonus = ((snr - 10.0) / 35.0).clamp(0.0, 0.25);
    let conf = round_n(
        (trend_bonus + snr_bonus + 0.35 * (bowl_depth * 2.5).clamp(0.0, 1.0)).clamp(0.0, 1.0),
        3,
    );
    let ok = conf >= 0.45 && (gap_falls || ridge_rises);

    if let Some(ov) = overlay.as_mut() {
        for &cx_l in &centers {
            let xi = cx_l.round() as i32;
            ov.draw_line(xi, line_y0 as i32, xi, line_y1 as i32, [0, 255, 90]);
        }
        for p in &patches {
            ov.draw_rect(
                p.roi_x0 as i32,
                patch_y0 as i32,
                p.roi_x1 as i32,
                patch_y1 as i32,
                [0, 220, 255],
            );
        }
    }

    SmartFlowFrameResult {
        ok,
        reason: if ok {
            None
        } else {
            Some(format!(
                "weak Layer-2 flow contrast across patches (conf={conf:.2}, gap_falls={gap_falls}, ridge_rises={ridge_rises})"
            ))
        },
        px_per_mm: round_n(px_per_mm, 3),
        measured_l1_width_mm: round_n(measured_l1_width_mm, 4),
        best_flow_ratio,
        est_z_error_mm,
        recommended_z_adjust_mm,
        confidence: conf,
        contrast_snr: round_n(snr, 2),
        patches,
    }
}

// ============================================================================
// Frame 2: Single-Frame 3-Pair Nested Hairpin Non-Linear PA & Flow-Droop Solver
// ============================================================================

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SmartPaFrameConfig {
    /// Prior low-flow baseline PA `k_0` (s, default `0.040`).
    pub prior_pa_k0: f64,
    /// Stage-1 load-cell shear-thinning exponent prior `n in [0.45, 1.0]` (default `0.75`).
    pub prior_pa_exponent: f64,
    /// Reference filament velocity `v_c` (mm/s of filament, default `2.0`).
    pub pa_ref_vel: f64,
    /// Filament cross-sectional area (mm^2, default `2.405281875`).
    pub filament_area_mm2: f64,
    /// Commanded baseline `k_0` values printed on `[Top, Middle(Q_mid), Bottom]` hairpin pairs:
    /// - Legacy 3-pair mode (`pair_k0_high_mid == None`): `[k_low @ Q_high, k_mid @ Q_mid, k_high @ Q_high]`.
    /// - 4-pair hybrid mode (`pair_k0_high_mid == Some(k_hm)`):
    ///   `+1.5*pitch: k_low @ Q_high`, `+0.5*pitch: k_hm @ Q_high`, `-0.5*pitch: k_mid @ Q_mid`, `-1.5*pitch: k_high @ Q_high`.
    pub pair_k0_values: [f64; 3],
    /// Optional 4th central high-flow PA bracket placed in the brightest microscope center (`+0.5*pitch`),
    /// enabling 3-point local bracketed zero-crossing & outlier pair resilience alongside `Q_mid`.
    #[serde(default)]
    pub pair_k0_high_mid: Option<f64>,
    /// Slow wing volumetric flow `Q_slow` (mm^3/s, default `2.0`).
    pub q_slow_mm3_s: f64,
    /// Middle pair fast-zone volumetric flow `Q_mid` (mm^3/s, default `6.0`).
    pub q_mid_mm3_s: f64,
    /// High-flow bracket pairs volumetric flow `Q_high` (mm^3/s, default `11.5`, kept strictly inside
    /// the laminar non-slip hotend envelope so PA accel kicks never saturate hobbed-gear grip).
    pub q_high_mm3_s: f64,
    /// Intra-pair spacing between `+X` and `-X` lines (mm, default `1.9` in 4-pair mode, `2.2` in 3-pair).
    pub pair_spacing_mm: f64,
    /// Vertical center-to-center pitch between stacked hairpin pairs (mm, default `4.0` in 4-pair, `4.6` in 3-pair).
    pub pair_pitch_y_mm: f64,
    /// Fast central segment length (mm, default `12.5` in 4-pair so cruise duration exceeds `smooth_time`).
    pub fast_len_mm: f64,
    /// Slow wing length on each side of the fast segment (mm, default `5.0` in 4-pair, `4.3` in 3-pair).
    #[serde(default = "default_slow_len_mm")]
    pub slow_len_mm: f64,
    /// XY acceleration during Zone B printing (mm/s^2, default `2200.0` to keep peak transient PA demand laminar).
    #[serde(default = "default_zone_b_accel")]
    pub accel_mm_s2: f64,
    pub nominal_px_per_mm: f64,
    pub flip_y: bool,
}

fn default_slow_len_mm() -> f64 {
    4.3
}

fn default_zone_b_accel() -> f64 {
    2200.0
}

impl Default for SmartPaFrameConfig {
    fn default() -> Self {
        let r = 0.5 * 1.75;
        let k0 = 0.040;
        Self {
            prior_pa_k0: k0,
            prior_pa_exponent: 0.75,
            pa_ref_vel: 2.0,
            filament_area_mm2: std::f64::consts::PI * r * r,
            pair_k0_values: [0.45 * k0, k0, 1.50 * k0],
            pair_k0_high_mid: Some(0.95 * k0),
            q_slow_mm3_s: 2.0,
            q_mid_mm3_s: 6.0,
            q_high_mm3_s: 11.5,
            pair_spacing_mm: 1.9,
            pair_pitch_y_mm: 4.0,
            fast_len_mm: 12.5,
            slow_len_mm: 5.0,
            accel_mm_s2: 2200.0,
            nominal_px_per_mm: 48.5,
            flip_y: false,
        }
    }
}

impl SmartPaFrameConfig {
    /// Total centerline-to-centerline X span between left and right vertical U-turn bars (mm).
    pub fn total_len_mm(&self) -> f64 {
        self.fast_len_mm + 2.0 * self.slow_len_mm.max(3.0)
    }

    pub fn for_prior(
        prior_k0: f64,
        prior_n: f64,
        pa_ref_vel: f64,
        nozzle_d: f64,
        max_clean_q: Option<f64>,
        nominal_px_per_mm: f64,
        flip_y: bool,
    ) -> Self {
        let k0 = prior_k0.clamp(0.012, 0.160);
        let n = prior_n.clamp(0.45, 1.0);
        let nd = nozzle_d.clamp(0.2, 1.0);
        let area_scale = ((nd / 0.4).powi(2)).clamp(0.5, 2.2);
        let q_cap = max_clean_q.unwrap_or(20.0 * area_scale).clamp(8.0, 28.0);
        // Keep `q_high` well inside the laminar hotend melt envelope (~11.5 mm^3/s on 0.4 mm)
        // so transient PA acceleration kicks (`Q_high + PA * dQ/dt`) never slip the hobbed gear!
        let q_high = (11.5 * area_scale).min(0.68 * q_cap).max(6.5);
        let q_mid = (0.52 * q_high).max(4.0);
        let q_slow = (0.18 * q_high).clamp(1.6, 3.2);
        let area = std::f64::consts::PI * (0.5 * 1.75) * (0.5 * 1.75);
        let sec_hi = carreau_secant_factor(q_slow / area, q_high / area, n, pa_ref_vel.max(0.5));
        let k_lo = round_n((0.45 * k0).max(0.006), 4);
        let k_hm = round_n((0.98 * k0).max(k_lo + 0.008), 4);
        // Wide asymmetric upper bracket (`1.80 * k0`, compensated by `1 / sec_hi` when `n < 1.0`)
        // ensures fresh uncalibrated spools (including high-VE PETG) bracket cleanly on Run 1!
        let k_hi = round_n(
            (1.80 * k0)
                .max((1.25 * k0) / sec_hi)
                .max(k_hm + 0.010)
                .min(0.200),
            4,
        );
        Self {
            prior_pa_k0: k0,
            prior_pa_exponent: n,
            pa_ref_vel: pa_ref_vel.max(0.5),
            pair_k0_values: [k_lo, round_n(k0, 4), k_hi],
            pair_k0_high_mid: Some(k_hm),
            q_slow_mm3_s: round_n(q_slow, 2),
            q_mid_mm3_s: round_n(q_mid, 2),
            q_high_mm3_s: round_n(q_high, 2),
            pair_spacing_mm: round_n((2.9 * nd).clamp(1.90, 2.30), 2),
            pair_pitch_y_mm: round_n((5.8 * nd).clamp(4.00, 4.40), 2),
            fast_len_mm: 12.5,
            slow_len_mm: 5.0,
            accel_mm_s2: 2200.0,
            nominal_px_per_mm: nominal_px_per_mm.max(20.0),
            flip_y,
            ..Self::default()
        }
    }

    /// Legacy 3-pair Zone B geometry (`9.0 mm` fast, `4.3 mm` slow, `16.0 mm^3/s`) for offline
    /// inspection of pre-v2 captures.
    pub fn legacy_3pair_for_prior(
        prior_k0: f64,
        prior_n: f64,
        pa_ref_vel: f64,
        nozzle_d: f64,
        max_clean_q: Option<f64>,
        nominal_px_per_mm: f64,
        flip_y: bool,
    ) -> Self {
        let k0 = prior_k0.clamp(0.012, 0.160);
        let n = prior_n.clamp(0.45, 1.0);
        let area_scale = ((nozzle_d.clamp(0.2, 1.0) / 0.4).powi(2)).clamp(0.5, 2.2);
        let q_cap = max_clean_q.unwrap_or(20.0 * area_scale).clamp(8.0, 28.0);
        let q_high = (16.0 * area_scale).min(0.88 * q_cap).max(7.5);
        let q_mid = (0.50 * q_high).max(4.5);
        let q_slow = (0.16 * q_high).clamp(1.6, 3.6);
        let dk = (0.40 * k0).max(0.012);
        Self {
            prior_pa_k0: k0,
            prior_pa_exponent: n,
            pa_ref_vel: pa_ref_vel.max(0.5),
            pair_k0_values: [
                round_n((k0 - dk).max(0.006), 4),
                round_n(k0, 4),
                round_n(k0 + dk, 4),
            ],
            pair_k0_high_mid: None,
            q_slow_mm3_s: round_n(q_slow, 2),
            q_mid_mm3_s: round_n(q_mid, 2),
            q_high_mm3_s: round_n(q_high, 2),
            pair_spacing_mm: round_n((3.1 * nozzle_d).clamp(2.20, 2.50), 2),
            pair_pitch_y_mm: round_n((6.3 * nozzle_d).clamp(4.60, 5.05), 2),
            fast_len_mm: 9.0,
            slow_len_mm: 4.3,
            accel_mm_s2: 5000.0,
            nominal_px_per_mm: nominal_px_per_mm.max(20.0),
            flip_y,
            ..Self::default()
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SmartHairpinPairMetrics {
    pub label: String,
    pub commanded_k0: f64,
    pub fast_flow_mm3_s: f64,
    pub valid: bool,
    pub reason: Option<String>,
    pub y_center_px: f64,
    pub px_per_mm: f64,
    pub steady_width_px: f64,
    pub bulge_index: f64,
    pub width_rmse: f64,
    pub gap_penalty: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SmartPaFrameResult {
    pub ok: bool,
    pub reason: Option<String>,
    pub best_pa_k0: f64,
    pub best_pa_exponent: f64,
    pub pa_ref_vel: f64,
    /// Measured high-flow steady width droop coefficient `\beta` (`(s/mm^3)^2`, `>= 0.0`).
    pub flow_droop_beta: f64,
    /// High-flow to mid-flow steady width ratio `0.5*(w_top + w_bot) / w_mid`.
    pub high_to_mid_width_ratio: f64,
    pub px_per_mm: f64,
    pub confidence: f64,
    pub contrast_snr: f64,
    pub pairs: Vec<SmartHairpinPairMetrics>,
}

fn fit_line_ols(pts: &[(f64, f64)]) -> Option<(f64, f64)> {
    if pts.len() < 4 {
        return None;
    }
    let n = pts.len() as f64;
    let mx = pts.iter().map(|p| p.0).sum::<f64>() / n;
    let my = pts.iter().map(|p| p.1).sum::<f64>() / n;
    let mut sxx = 0.0;
    let mut sxy = 0.0;
    for &(x, y) in pts {
        let dx = x - mx;
        sxx += dx * dx;
        sxy += dx * (y - my);
    }
    if sxx < 1.0e-6 {
        return None;
    }
    let m = sxy / sxx;
    Some((m, my - m * mx))
}

/// Glint-resistant 2-pass robust line fit: trims outlier Y centroids (`> max_dev_px` from initial
/// fit) before final OLS so isolated textured-PEI specular glints can never tilt track lines!
fn fit_line_robust(pts: &[(f64, f64)], max_dev_px: f64) -> Option<(f64, f64)> {
    if pts.len() < 4 {
        return None;
    }
    let mut ys: Vec<f64> = pts.iter().map(|p| p.1).collect();
    let y_med = median(&mut ys);
    let pass1: Vec<(f64, f64)> = pts
        .iter()
        .copied()
        .filter(|p| (p.1 - y_med).abs() <= max_dev_px.max(6.0))
        .collect();
    let (m1, c1) = fit_line_ols(if pass1.len() >= 4 { &pass1 } else { pts })?;
    let inliers: Vec<(f64, f64)> = pts
        .iter()
        .copied()
        .filter(|&(x, y)| (y - (m1 * x + c1)).abs() <= 4.0)
        .collect();
    if inliers.len() >= 4 {
        fit_line_ols(&inliers)
    } else {
        Some((m1, c1))
    }
}

fn percentile_sorted(sorted: &[f64], frac: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    let idx = ((sorted.len() - 1) as f64 * frac.clamp(0.0, 1.0)).round() as usize;
    sorted[idx.min(sorted.len() - 1)]
}

/// Measure smooth, specular-immune effective bead width along a 1D cross-section profile `prof`.
/// `peak_ref` is calibrated from the track's 80th-percentile core brightness (`p_body`) rather than
/// raw `max(prof)`, so glossy PETG specular highlights saturate cleanly at `1.05` instead of
/// Sub-pixel geometric outer-edge width across a track cross-section strip.
///
/// Measures the true physical outer-to-outer bead span `(r_sub - l_sub) * dt` instead of
/// luminance-weighted intensity integration so glossy LED-ring specular crown highlights
/// (`luma = 249` beside `30-45` diffuse PETG), hollow-core translucent centers, and internal
/// 1-4 px dark PEI pebble shadows never shrink width or fabricate fake PA bulges, while
/// external isolated moat glints and genuine starved gaps (`0.0`) remain strictly rejected.
fn measure_strip_eff_width(
    prof: &[f64],
    dt: f64,
    bg_floor: f64,
    peak_ref: f64,
) -> (f64, f64, f64) {
    let n = prof.len();
    if n < 5 {
        return (0.0, 0.0, 0.0);
    }
    // Local core brightness capped to `[0.70, 1.45] * (peak_ref - bg_floor)`:
    // - On vignetted matte filaments, `local_core` tracks exact local illumination `(x, y)` so
    //   horizontal/vertical lighting gradients cancel identically at 42% FWHM!
    // - On glossy PETG under coaxial LED-ring specular glare (`249` luma crown vs `35` diffuse
    //   body), the `1.45x` cap prevents specular saturation from lifting `cut` above the diffuse
    //   shoulders, while the `0.70x` floor keeps starved gaps (`0.0`) strictly below `cut`!
    let base_denom = (peak_ref - bg_floor).max(12.0);
    let mid = n / 2;
    let loc_half = (n / 8).max(3);
    let mut loc_buf = Vec::with_capacity(2 * loc_half + 1);
    for &v in &prof[mid.saturating_sub(loc_half)..=(mid + loc_half).min(n - 1)] {
        loc_buf.push(v);
    }
    loc_buf.sort_by(f64::total_cmp);
    let local_core = percentile_sorted(&loc_buf, 0.75) - bg_floor;
    let denom = local_core.clamp(0.70 * base_denom, 1.45 * base_denom).max(12.0);
    let cut = bg_floor + (0.48 * denom).max(5.5);
    let body_cut = bg_floor + (0.55 * denom).max(7.5);
    let lo_lim = ((0.08 * (n as f64)).round() as usize).max(1);
    let hi_lim = n.saturating_sub(1 + lo_lim).max(lo_lim);
    let min_run_len = if dt > 1.25 { 3usize } else { 4usize };

    // 1. Collect contiguous foreground runs (`>= min_run_len` pixels above `cut` with peak >= `body_cut`),
    //    rejecting isolated 1-3 px PEI pebble glints in the dark moat.
    let mut raw_runs: Vec<(usize, usize)> = Vec::new();
    let mut i = lo_lim;
    while i <= hi_lim {
        if prof[i] > cut {
            let s = i;
            let mut rmax = prof[i];
            i += 1;
            while i <= hi_lim && prof[i] > cut {
                if prof[i] > rmax {
                    rmax = prof[i];
                }
                i += 1;
            }
            let e = i - 1;
            if (e - s + 1) >= min_run_len && rmax >= body_cut {
                raw_runs.push((s, e));
            }
        } else {
            i += 1;
        }
    }
    if raw_runs.is_empty() {
        return (0.0, 0.0, 0.0);
    }

    // 2. Merge narrow 1-2 px internal dark PEI pebble shadows inside translucent filament without
    //    bridging across external dark moats onto glints.
    let max_pinhole_gap = 2usize;
    let mut merged: Vec<(usize, usize)> = Vec::with_capacity(raw_runs.len());
    for (s, e) in raw_runs {
        if let Some(last) = merged.last_mut() {
            if s.saturating_sub(last.1) <= max_pinhole_gap + 1 {
                last.1 = e;
                continue;
            }
        }
        merged.push((s, e));
    }

    let mid = n / 2;
    let c_lo = n / 4;
    let c_hi = (3 * n) / 4;
    let c_runs: Vec<(usize, usize)> = merged
        .into_iter()
        .filter(|&(s, e)| e >= c_lo && s <= c_hi)
        .collect();
    if c_runs.is_empty() {
        return (0.0, 0.0, 0.0);
    }

    // 3. Select the track body anchored on `mid`. If a translucent hollow-core bead split into two
    //    symmetric ridges straddling `mid` (no run covers `mid`, one strictly above and one strictly
    //    below within `<= 0.72 * n`), span outer-edge to outer-edge across both ridges; otherwise
    //    pick the single merged run containing or closest to `mid` so external moat glints never attach!
    let (l_idx, r_idx) = if let Some(&cov) = c_runs.iter().find(|&&(s, e)| s <= mid && e >= mid) {
        cov
    } else {
        let above = c_runs.iter().copied().filter(|&(_, e)| e < mid).last();
        let below = c_runs.iter().copied().find(|&(s, _)| s > mid);
        match (above, below) {
            (Some((s_a, _)), Some((_, e_b)))
                if (e_b - s_a) <= ((0.72 * (n as f64)).round() as usize) =>
            {
                (s_a, e_b)
            }
            _ => *c_runs
                .iter()
                .min_by_key(|&&(s, e)| {
                    let c = (s + e) / 2;
                    c.abs_diff(mid)
                })
                .unwrap(),
        }
    };

    let l_sub = if l_idx > 0 && prof[l_idx] > prof[l_idx - 1] {
        (l_idx as f64) - (prof[l_idx] - cut) / (prof[l_idx] - prof[l_idx - 1])
    } else {
        l_idx as f64
    };
    let r_sub = if r_idx + 1 < n && prof[r_idx] > prof[r_idx + 1] {
        (r_idx as f64) + (prof[r_idx] - cut) / (prof[r_idx] - prof[r_idx + 1])
    } else {
        r_idx as f64
    };
    let width = ((r_sub - l_sub) * dt).max(0.0);
    let half_span = 0.5 * ((n - 1) as f64) * dt;
    (width, -half_span + l_sub * dt, -half_span + r_sub * dt)
}

/// Self-register the true horizontal centerline `x_mid_px` of the Zone B hairpin stack directly
/// from its vertical left/right U-turn bars, cancelling `+-3.5 mm` nozzle-camera `offset_x` drift!
///
/// Uses 35th-percentile vertical continuity across inter-track / inter-pair gap bands (completely
/// rejecting pinpoint textured-PEI specular glints) locked to `total_len_mm * px_per_mm +- 12%`.
/// Returns `None` if no crisp U-turn bars exist in the frame (gracefully falling back to `0.5 * w`).
fn detect_hairpin_x_center(
    luma: &GrayF32,
    contrast: &GrayF32,
    pair_ys: &[(f64, f64)],
    total_len_mm: f64,
    px_per_mm: f64,
) -> Option<(f64, f64)> {
    if pair_ys.len() < 2 || px_per_mm < 15.0 {
        return None;
    }
    let w = luma.width;
    let h = luma.height;
    let mut sorted_pairs = pair_ys.to_vec();
    sorted_pairs.sort_by(|a, b| a.0.total_cmp(&b.0));

    // Right vertical bars connect `y_top .. y_bot` inside every pair; left vertical bars connect
    // consecutive pairs across `prev_y_bot .. next_y_top`.
    let mut r_ys = Vec::new();
    for &(yt, yb) in &sorted_pairs {
        let a = (yt + 12.0).round().max(0.0) as usize;
        let b = (yb - 12.0).round().min((h - 1) as f64) as usize;
        for y in a..=b {
            r_ys.push(y);
        }
    }
    let mut l_ys = Vec::new();
    for idx in 0..sorted_pairs.len().saturating_sub(1) {
        let a = (sorted_pairs[idx].1 + 12.0).round().max(0.0) as usize;
        let b = (sorted_pairs[idx + 1].0 - 12.0).round().min((h - 1) as f64) as usize;
        for y in a..=b {
            l_ys.push(y);
        }
    }
    if r_ys.len() < 12 || l_ys.len() < 12 {
        return None;
    }

    // Decide bright-vs-dark polarity from track core vs moat luma
    let x_c0 = (w * 35) / 100;
    let x_c1 = (w * 65) / 100;
    let mut trk_l = Vec::new();
    let mut moat_l = Vec::new();
    for &(yt, yb) in &sorted_pairs {
        let yti = yt.round().clamp(0.0, (h - 1) as f64) as usize;
        let ybi = yb.round().clamp(0.0, (h - 1) as f64) as usize;
        let ymi = (0.5 * (yt + yb)).round().clamp(0.0, (h - 1) as f64) as usize;
        for x in (x_c0..x_c1).step_by(6) {
            trk_l.push(luma.get(x, yti) as f64);
            trk_l.push(luma.get(x, ybi) as f64);
            moat_l.push(luma.get(x, ymi) as f64);
        }
    }
    let trk_med = median(&mut trk_l);
    let moat_med = median(&mut moat_l);
    let use_pos_luma = (trk_med - moat_med) >= 12.0;

    let build_bar_col_profile = |ys: &[usize]| -> Vec<f64> {
        let mut raw = vec![0.0f64; w];
        let mut col_buf = Vec::with_capacity(ys.len());
        for (x, slot) in raw.iter_mut().enumerate() {
            col_buf.clear();
            for &y in ys {
                let v = if use_pos_luma {
                    (luma.get(x, y) as f64 - moat_med).max(0.0)
                } else {
                    contrast.get(x, y) as f64
                };
                col_buf.push(v);
            }
            col_buf.sort_by(f64::total_cmp);
            // 35th percentile vertical continuity: a solid vertical bead scores high across the
            // full moat height, while random textured-PEI glints stay near 0!
            *slot = percentile_sorted(&col_buf, 0.35);
        }
        // 11-column box smoothing (~0.22 mm, narrower than bead width) to center on bar axis
        let mut sm = vec![0.0f64; w];
        let r = 5usize;
        for (x, slot) in sm.iter_mut().enumerate() {
            let lo = x.saturating_sub(r);
            let hi = (x + r).min(w - 1);
            let mut s = 0.0;
            for &v in &raw[lo..=hi] {
                s += v;
            }
            *slot = s / ((hi - lo + 1) as f64);
        }
        sm
    };

    let l_col = build_bar_col_profile(&l_ys);
    let r_col = build_bar_col_profile(&r_ys);
    let exp_span = total_len_mm * px_per_mm;
    let half_w = 0.5 * (w as f64);
    let max_shift = 3.5 * px_per_mm;
    let xl_min = ((half_w - 0.56 * exp_span - max_shift).round().max(12.0)) as usize;
    let xl_max = ((half_w - 0.44 * exp_span + max_shift)
        .round()
        .min((w / 2) as f64)) as usize;
    if xl_max <= xl_min + 4 {
        return None;
    }

    // Background noise floor in central moat region (no vertical bars in x in [38%..62%])
    let mut mid_vals = Vec::new();
    for x in ((w * 38) / 100)..((w * 62) / 100) {
        mid_vals.push(l_col[x]);
        mid_vals.push(r_col[x]);
    }
    let bar_bg = median(&mut mid_vals);
    let min_bar_sig = bar_bg + 10.0;

    let mut best_sc = -1.0f64;
    let mut best_xl = 0usize;
    let mut best_xr = 0usize;
    for xl in (xl_min..=xl_max).step_by(2) {
        let lv = l_col[xl];
        if lv < min_bar_sig {
            continue;
        }
        let xr_lo = (xl + (0.90 * exp_span).round() as usize).min(w.saturating_sub(12));
        let xr_hi = (xl + (1.10 * exp_span).round() as usize).min(w.saturating_sub(12));
        if xr_hi <= xr_lo {
            continue;
        }
        let mut pk_r = xr_lo;
        let mut pk_v = -1.0f64;
        for (xr, &rv) in r_col.iter().enumerate().take(xr_hi + 1).skip(xr_lo) {
            if rv > pk_v {
                pk_v = rv;
                pk_r = xr;
            }
        }
        if pk_v < min_bar_sig {
            continue;
        }
        let xc = 0.5 * ((xl + pk_r) as f64);
        if (xc - half_w).abs() > max_shift {
            continue;
        }
        let sc = lv + pk_v;
        if sc > best_sc {
            best_sc = sc;
            best_xl = xl;
            best_xr = pk_r;
        }
    }
    if best_sc <= 0.0 || best_xr <= best_xl {
        return None;
    }
    let x_mid = 0.5 * ((best_xl + best_xr) as f64);
    let ppm_x = ((best_xr - best_xl) as f64) / total_len_mm.max(1.0);
    Some((x_mid, ppm_x))
}

/// Fast vertical location of a single hairpin pair's `(y_top, y_bot, y_center, px_per_mm)` inside
/// `[y_expected_px - band_half_h_px .. y_expected_px + band_half_h_px]` used both to pre-anchor
/// `detect_hairpin_x_center` and inside `analyze_hairpin_band`.
fn locate_hairpin_pair_ys(
    contrast: &GrayF32,
    y_expected_px: f64,
    band_half_h_px: f64,
    pair_spacing_mm: f64,
    nom_px_per_mm: f64,
) -> Option<(f64, f64, f64)> {
    let w = contrast.width;
    let h = contrast.height;
    let y_band_lo = (y_expected_px - band_half_h_px).round().max(4.0) as usize;
    let y_band_hi = ((y_expected_px + band_half_h_px).round() as usize).min(h.saturating_sub(4));
    if y_band_hi <= y_band_lo + 16 {
        return None;
    }
    let x_proj_lo = (0.30 * (w as f64)).round() as usize;
    let x_proj_hi = (0.70 * (w as f64)).round() as usize;
    let mut row_prof = vec![0.0f64; h];
    for y in y_band_lo..y_band_hi {
        let mut s = 0.0;
        for x in x_proj_lo..x_proj_hi {
            s += contrast.get(x, y) as f64;
        }
        row_prof[y] = s / ((x_proj_hi - x_proj_lo).max(1) as f64);
    }
    let mut smooth = vec![0.0f64; h];
    for y in y_band_lo..y_band_hi {
        let mut s = 0.0;
        let mut cnt = 0;
        for dy in -2isize..=2 {
            let yy = (y as isize) + dy;
            if yy >= y_band_lo as isize && yy < y_band_hi as isize {
                s += row_prof[yy as usize];
                cnt += 1;
            }
        }
        smooth[y] = s / (cnt.max(1) as f64);
    }
    let exp_sep = pair_spacing_mm * nom_px_per_mm;
    let min_sep = (0.62 * exp_sep).max(10.0);
    let max_sep = (1.45 * exp_sep).max(min_sep + 10.0);
    let mut raw_peaks = Vec::new();
    for y in (y_band_lo + 2)..y_band_hi.saturating_sub(2) {
        if smooth[y] >= smooth[y - 1] && smooth[y] >= smooth[y + 1] && smooth[y] > 4.0 {
            raw_peaks.push((smooth[y], y as f64));
        }
    }
    raw_peaks.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut peaks: Vec<(f64, f64)> = Vec::new();
    for (v, y) in raw_peaks {
        if peaks.iter().all(|&(_, py)| (py - y).abs() >= 0.70 * min_sep) {
            peaks.push((v, y));
            if peaks.len() >= 5 {
                break;
            }
        }
    }
    let mut best_pair: Option<(f64, f64, f64)> = None;
    let mut best_score = -1.0f64;
    for i in 0..peaks.len() {
        for j in (i + 1)..peaks.len() {
            let (v1, y1) = peaks[i];
            let (v2, y2) = peaks[j];
            let sep = (y1 - y2).abs();
            if sep < min_sep || sep > max_sep {
                continue;
            }
            let ratio = v1.min(v2) / v1.max(v2).max(1.0e-6);
            if ratio < 0.28 {
                continue;
            }
            let mid = 0.5 * (y1 + y2);
            let center_pen = ((mid - y_expected_px).abs() / band_half_h_px.max(1.0)).min(0.85);
            let sep_pen = ((sep - exp_sep).abs() / exp_sep.max(1.0)).min(0.60);
            let sc = (v1 + v2) * (1.0 - 0.55 * center_pen - 0.35 * sep_pen);
            if sc > best_score {
                best_score = sc;
                let (yt, yb) = if y1 < y2 { (y1, y2) } else { (y2, y1) };
                best_pair = Some((yt, yb, 0.5 * (v1 + v2)));
            }
        }
    }
    best_pair
}

#[allow(clippy::too_many_arguments)]
fn analyze_hairpin_band(
    label: &str,
    commanded_k0: f64,
    fast_flow_mm3_s: f64,
    contrast: &GrayF32,
    luma: &GrayF32,
    x_mid_override: Option<f64>,
    y_expected_px: f64,
    band_half_h_px: f64,
    pair_spacing_mm: f64,
    fast_len_mm: f64,
    slow_len_mm: f64,
    nom_px_per_mm: f64,
    flip_y: bool,
    mut overlay: Option<&mut RgbImage>,
) -> SmartHairpinPairMetrics {
    let fail = |reason: String| SmartHairpinPairMetrics {
        label: label.to_string(),
        commanded_k0,
        fast_flow_mm3_s,
        valid: false,
        reason: Some(reason),
        y_center_px: y_expected_px,
        px_per_mm: nom_px_per_mm,
        steady_width_px: 0.0,
        bulge_index: 0.0,
        width_rmse: 0.0,
        gap_penalty: 0.0,
    };

    let w = contrast.width;
    let h = contrast.height;
    let exp_sep = pair_spacing_mm * nom_px_per_mm;
    let min_sep = (0.62 * exp_sep).max(10.0);

    let Some((y_top0, y_bot0, approx_pk)) = locate_hairpin_pair_ys(
        contrast,
        y_expected_px,
        band_half_h_px,
        pair_spacing_mm,
        nom_px_per_mm,
    ) else {
        return fail(format!("could not locate nested hairpin pair '{label}'"));
    };
    let sep0 = y_bot0 - y_top0;

    // Fit parallel tilted centerlines anchored on detected `x_mid` (or `0.5 * w` fallback).
    // Evaluate 5-column horizontal median of `contrast` at every `(xi, yy)` so 1-3 px textured-PEI
    // specular glints vanish completely instead of pulling dim tracks off-axis!
    let x_mid = x_mid_override.unwrap_or(0.5 * (w as f64));
    let x_proj_lo = (x_mid - 0.22 * (w as f64)).round().max(8.0) as usize;
    let x_proj_hi = (x_mid + 0.22 * (w as f64)).round().min((w - 8) as f64) as usize;
    let fit_dx = ((w as f64) / 96.0).max(2.0);
    let search_r = (0.32 * sep0).max(5.0);
    let contrast_hmed5 = |xi: usize, yy: usize| -> f64 {
        let mut buf = [0.0f64; 5];
        for (slot, dx) in buf.iter_mut().zip([-2isize, -1, 0, 1, 2]) {
            let xx = ((xi as isize) + dx).clamp(0, (w - 1) as isize) as usize;
            *slot = contrast.get(xx, yy) as f64;
        }
        buf.sort_by(f64::total_cmp);
        buf[2]
    };
    let mut top_pts = Vec::new();
    let mut bot_pts = Vec::new();
    let mut x = (x_mid - 0.22 * (w as f64)).max(8.0);
    let x_fit_end = (x_mid + 0.22 * (w as f64)).min((w - 9) as f64);
    while x <= x_fit_end {
        let xi = x.round() as usize;
        for (y0, dst) in [(y_top0, &mut top_pts), (y_bot0, &mut bot_pts)] {
            let y_lo = (y0 - search_r).round().max(0.0) as usize;
            let y_hi = ((y0 + search_r).round() as usize).min(h - 1);
            let mut pk_y = y_lo;
            let mut pk_v = -1.0f64;
            for yy in y_lo..=y_hi {
                let v = contrast_hmed5(xi, yy);
                if v > pk_v {
                    pk_v = v;
                    pk_y = yy;
                }
            }
            if pk_v > approx_pk * 0.35 {
                let rad = (0.18 * sep0).round().max(3.0) as usize;
                let c_lo = pk_y.saturating_sub(rad);
                let c_hi = (pk_y + rad).min(h - 1);
                let mut sw = 0.0;
                let mut sy = 0.0;
                for yy in c_lo..=c_hi {
                    let v = contrast_hmed5(xi, yy);
                    if v >= pk_v * 0.45 {
                        sw += v;
                        sy += v * (yy as f64);
                    }
                }
                if sw > 0.0 {
                    dst.push((x - x_mid, sy / sw));
                }
            }
        }
        x += fit_dx;
    }

    let max_dev_px = (0.22 * sep0).max(8.0);
    let (m_t, c_t) = fit_line_robust(&top_pts, max_dev_px)
        .filter(|&(m, _)| m.abs() < 0.14)
        .unwrap_or((0.0, y_top0));
    let (m_b, c_b) = fit_line_robust(&bot_pts, max_dev_px)
        .filter(|&(m, _)| m.abs() < 0.14)
        .unwrap_or((0.0, y_bot0));
    let slope = 0.5 * (m_t + m_b);
    let sep_px = (c_b - c_t) / (1.0 + slope * slope).sqrt();
    if sep_px < min_sep * 0.75 {
        return fail(format!("collapsed hairpin spacing ({sep_px:.1}px) on '{label}'"));
    }
    let px_per_mm = sep_px / pair_spacing_mm;
    let y_top_at = |xp: f64| c_t + slope * (xp - x_mid);
    let y_bot_at = |xp: f64| c_b + slope * (xp - x_mid);

    let half_fast = 0.5 * fast_len_mm;
    let half_span = (0.40 * sep_px).max(7.0);
    let n_prof = ((2.0 * half_span).round() as usize).max(16);
    let dt = (2.0 * half_span) / (n_prof as f64);
    let col_dx = (px_per_mm / 24.0).clamp(1.0, 2.5);

    // Polarity-matched signed luma baseline for both the inter-track moat check AND width
    // measurement on bright/translucent filament over black PEI (eliminating `filament_contrast`
    // `dark_map` ghosting over glint-free bare PEI pockets).
    let c_lo_mm = -0.36 * half_fast;
    let c_hi_mm = 0.36 * half_fast;
    let mut track_luma_vals = Vec::new();
    let mut xp = (x_mid + c_lo_mm * px_per_mm).max(8.0);
    let x_c_end = (x_mid + c_hi_mm * px_per_mm).min((w - 9) as f64);
    while xp <= x_c_end {
        track_luma_vals.push(luma.sample(xp, y_top_at(xp)));
        track_luma_vals.push(luma.sample(xp, y_bot_at(xp)));
        xp += col_dx;
    }
    let track_luma = if track_luma_vals.is_empty() {
        0.0
    } else {
        median(&mut track_luma_vals)
    };
    let mut moat_luma_vals = Vec::new();
    let mut bg_contrast_vals = Vec::new();
    let gap_half = (0.16 * sep_px).round().max(2.0) as isize;
    for xi in (x_proj_lo..x_proj_hi).step_by(4) {
        let ym = (0.5 * (y_top_at(xi as f64) + y_bot_at(xi as f64))).round() as isize;
        if ym >= 0 && ym < h as isize {
            moat_luma_vals.push(luma.get(xi, ym as usize) as f64);
        }
        for dy in -gap_half..=gap_half {
            let yy = ym + dy;
            if yy >= 0 && yy < h as isize {
                bg_contrast_vals.push(contrast.get(xi, yy as usize) as f64);
            }
        }
    }
    let moat_luma_med = if moat_luma_vals.is_empty() {
        0.0
    } else {
        median(&mut moat_luma_vals)
    };
    bg_contrast_vals.sort_by(|a, b| a.total_cmp(b));
    let bg_contrast = if bg_contrast_vals.is_empty() {
        0.0
    } else {
        percentile_sorted(&bg_contrast_vals, 0.30)
    };
    let luma_delta = track_luma - moat_luma_med;
    let use_pos_luma = luma_delta >= 12.0;
    let check_moat_luma = luma_delta.abs() >= 18.0;
    let moat_pol = luma_delta.signum();
    let moat_sig_thr = 0.42 * luma_delta.abs();
    let bg_floor = if use_pos_luma { 0.0 } else { bg_contrast };

    // 5-column horizontal median suppresses 1-3 px textured-PEI specular glints and dark pinholes
    // along X without blurring 2-4 mm PA bulge transitions!
    let sample_strip = |xp: f64, yc: f64, out: &mut Vec<f64>| {
        out.clear();
        let mut hbuf = [0.0f64; 5];
        for k in 0..=n_prof {
            let yy = yc - half_span + (k as f64) * dt;
            for (slot, dx) in hbuf.iter_mut().zip([-2.0, -1.0, 0.0, 1.0, 2.0]) {
                let xx = (xp + dx).clamp(0.0, (w - 1) as f64);
                *slot = if use_pos_luma {
                    (luma.sample(xx, yy) - moat_luma_med).max(0.0)
                } else {
                    contrast.sample(xx, yy)
                };
            }
            hbuf.sort_by(f64::total_cmp);
            out.push(hbuf[2]);
        }
    };

    // Calibrate separate diffuse body brightness (`p_body_t`, `p_body_b`) across the FULL track
    // span using the 25th percentile of per-column 75th-percentile track-band luminance so coaxial
    // LED-ring specular crown glare (`luma = 249` in the center of glossy PETG!) NEVER inflates
    // `p_ref` above the matte/diffuse wings (`luma = 30-45`) and collapses transition width!
    let mut prof_t = Vec::with_capacity(n_prof + 1);
    let mut prof_b = Vec::with_capacity(n_prof + 1);
    let mut col_body_t = Vec::new();
    let mut col_body_b = Vec::new();
    let mut center_t = Vec::new();
    let mut center_b = Vec::new();
    let band_half = (n_prof / 8).max(3);
    let mid_idx = n_prof / 2;
    let span_half_mm = (half_fast + slow_len_mm - 1.2).max(half_fast);
    let x_ref_lo = (x_mid - span_half_mm * px_per_mm).max(8.0);
    let x_ref_hi = (x_mid + span_half_mm * px_per_mm).min((w - 9) as f64);
    let ref_dx = ((x_ref_hi - x_ref_lo) / 60.0).max(col_dx);
    let mut band_buf = Vec::with_capacity(2 * band_half + 1);
    xp = x_ref_lo;
    while xp <= x_ref_hi {
        sample_strip(xp, y_top_at(xp), &mut prof_t);
        sample_strip(xp, y_bot_at(xp), &mut prof_b);
        let in_c = xp >= (x_mid + c_lo_mm * px_per_mm) && xp <= x_c_end;
        band_buf.clear();
        for &v in &prof_t[mid_idx.saturating_sub(band_half)..=(mid_idx + band_half).min(n_prof)] {
            band_buf.push(v);
            if in_c {
                center_t.push(v);
            }
        }
        band_buf.sort_by(f64::total_cmp);
        let q75_t = percentile_sorted(&band_buf, 0.75);
        if q75_t > bg_floor + 8.0 {
            col_body_t.push(q75_t);
        }
        band_buf.clear();
        for &v in &prof_b[mid_idx.saturating_sub(band_half)..=(mid_idx + band_half).min(n_prof)] {
            band_buf.push(v);
            if in_c {
                center_b.push(v);
            }
        }
        band_buf.sort_by(f64::total_cmp);
        let q75_b = percentile_sorted(&band_buf, 0.75);
        if q75_b > bg_floor + 8.0 {
            col_body_b.push(q75_b);
        }
        xp += ref_dx;
    }
    col_body_t.sort_by(f64::total_cmp);
    col_body_b.sort_by(f64::total_cmp);
    center_t.sort_by(f64::total_cmp);
    center_b.sort_by(f64::total_cmp);
    // Use 35th percentile across the full track span so glossy LED-ring crown glare (which covers
    // <= 50% of the track length) never inflates `p_ref` while matte beads keep exact uniform scale!
    let p_body_t = if col_body_t.len() >= 6 {
        percentile_sorted(&col_body_t, 0.35)
    } else if !center_t.is_empty() {
        percentile_sorted(&center_t, 0.65)
    } else {
        bg_floor
    };
    let p_body_b = if col_body_b.len() >= 6 {
        percentile_sorted(&col_body_b, 0.35)
    } else if !center_b.is_empty() {
        percentile_sorted(&center_b, 0.65)
    } else {
        bg_floor
    };
    let p_center = p_body_t.max(p_body_b);
    if p_center <= bg_floor + 10.0 {
        return fail(format!("weak hairpin center contrast on '{label}'"));
    }
    let p_ref_t0 = p_body_t.max(bg_floor + 14.0).max(0.25 * p_center);
    let p_ref_b0 = p_body_b.max(bg_floor + 14.0).max(0.25 * p_center);

    let mut steady_widths = Vec::new();
    let mut center_diffs = Vec::new();
    xp = (x_mid + c_lo_mm * px_per_mm).max(8.0);
    while xp <= x_c_end {
        sample_strip(xp, y_top_at(xp), &mut prof_t);
        sample_strip(xp, y_bot_at(xp), &mut prof_b);
        let (wt, _, _) = measure_strip_eff_width(&prof_t, dt, bg_floor, p_ref_t0);
        let (wb, _, _) = measure_strip_eff_width(&prof_b, dt, bg_floor, p_ref_b0);
        if wt > 2.0 {
            steady_widths.push(wt);
        }
        if wb > 2.0 {
            steady_widths.push(wb);
        }
        if wt > 2.0 && wb > 2.0 {
            center_diffs.push(wt - wb);
        }
        xp += col_dx;
    }
    if steady_widths.len() < 6 {
        return fail(format!("insufficient steady samples on '{label}'"));
    }
    let w_steady = median(&mut steady_widths);
    // Residual track-to-track steady width bias (due to slight vertical perspective/illumination
    // gradient) subtracted from transition diffs so Left & Right stay independently unbiased!
    let center_bias = if center_diffs.len() >= 4 {
        median(&mut center_diffs)
    } else {
        0.0
    };

    // Keep transition scan windows strictly clear of U-turn corners (`>= 2.2 mm` inside slow wing)
    let win_out = (slow_len_mm - 2.2).clamp(1.4, 2.0);
    let win_in = (0.42 * fast_len_mm).clamp(1.8, 2.5);
    let l_lo_mm = -(half_fast + win_out);
    let l_hi_mm = -(half_fast - win_in);
    let r_lo_mm = half_fast - win_in;
    let r_hi_mm = half_fast + win_out;
    let sign = if flip_y { -1.0 } else { 1.0 };

    let mut l_samples: Vec<(bool, f64)> = Vec::new();
    let mut r_samples: Vec<(bool, f64)> = Vec::new();
    let mut l_moat_hi = 0usize;
    let mut r_moat_hi = 0usize;
    let mut l_cur_run = 0usize;
    let mut l_max_run = 0usize;
    let mut r_cur_run = 0usize;
    let mut r_max_run = 0usize;
    let mut l_cnt = 0usize;
    let mut r_cnt = 0usize;
    let mut trans_sq = 0.0;
    let mut trans_cnt = 0usize;
    let mut gap_cnt = 0usize;

    let scan_lo = (x_mid + l_lo_mm * px_per_mm).max(8.0);
    let scan_hi = (x_mid + r_hi_mm * px_per_mm).min((w - 9) as f64);
    // Check a full vertical moat bridge (`+-0.16 * sep_px`, ~30 px tall = 0.62 mm) using the
    // 25th percentile so a genuine ooze strand crossing the moat (100% bridge coverage) is caught
    // cleanly while 5-8 px textured-PEI specular pebble glints (<25% bridge height) never false-trip!
    let moat_half_y = (0.16 * sep_px).round().clamp(6.0, 16.0) as isize;
    let mut moat_col_buf = Vec::with_capacity((2 * moat_half_y + 1) as usize);
    let moat_thr_eff = moat_sig_thr.max(22.0);
    xp = scan_lo;
    while xp <= scan_hi {
        let x_mm = (xp - x_mid) / px_per_mm;
        let in_l = x_mm >= l_lo_mm && x_mm <= l_hi_mm;
        let in_r = x_mm >= r_lo_mm && x_mm <= r_hi_mm;
        if in_l || in_r {
            let ym = (0.5 * (y_top_at(xp) + y_bot_at(xp))).round() as isize;
            let xi = xp.round().clamp(0.0, (w - 1) as f64) as usize;
            moat_col_buf.clear();
            if check_moat_luma {
                for dy in -moat_half_y..=moat_half_y {
                    let yy = ym + dy;
                    if yy >= 0 && yy < h as isize {
                        let sig = moat_pol * (luma.get(xi, yy as usize) as f64 - moat_luma_med);
                        moat_col_buf.push(sig);
                    }
                }
            }
            let moat_contaminated = if check_moat_luma && moat_col_buf.len() >= 5 {
                moat_col_buf.sort_by(f64::total_cmp);
                percentile_sorted(&moat_col_buf, 0.25) > moat_thr_eff
            } else {
                false
            };

            sample_strip(xp, y_top_at(xp), &mut prof_t);
            sample_strip(xp, y_bot_at(xp), &mut prof_b);
            let (wt, _, _) = measure_strip_eff_width(&prof_t, dt, bg_floor, p_ref_t0);
            let (wb, _, _) = measure_strip_eff_width(&prof_b, dt, bg_floor, p_ref_b0);
            let wt_adj = wt - 0.5 * center_bias;
            let wb_adj = wb + 0.5 * center_bias;
            let (w_dec, w_acc) = if (in_l && !flip_y) || (in_r && flip_y) {
                (wt_adj, wb_adj)
            } else {
                (wb_adj, wt_adj)
            };
            if in_l {
                l_cnt += 1;
                if moat_contaminated {
                    l_moat_hi += 1;
                    l_cur_run += 1;
                    l_max_run = l_max_run.max(l_cur_run);
                } else {
                    l_cur_run = 0;
                }
                l_samples.push((moat_contaminated, sign * (wt_adj - wb_adj)));
            } else {
                r_cnt += 1;
                if moat_contaminated {
                    r_moat_hi += 1;
                    r_cur_run += 1;
                    r_max_run = r_max_run.max(r_cur_run);
                } else {
                    r_cur_run = 0;
                }
                r_samples.push((moat_contaminated, sign * (wb_adj - wt_adj)));
            }
            let rel_d = (w_dec - w_acc) / w_steady;
            trans_sq += rel_d * rel_d;
            trans_cnt += 1;
            let w_hi_col = w_dec.max(w_acc).max(0.35 * w_steady);
            if w_dec.min(w_acc) < 0.30 * w_hi_col {
                gap_cnt += 1;
            }
        }
        xp += col_dx;
    }

    if l_samples.len() < 6 || r_samples.len() < 6 {
        return fail(format!("insufficient transition samples on '{label}'"));
    }
    let l_contam = (l_moat_hi as f64) / (l_cnt.max(1) as f64);
    let r_contam = (r_moat_hi as f64) / (r_cnt.max(1) as f64);
    let l_bad = l_contam >= 0.12 || l_max_run >= 4;
    let r_bad = r_contam >= 0.12 || r_max_run >= 4;
    if l_bad && r_bad {
        return fail(format!(
            "foreign strand contamination across both transition zones on '{label}' (l={l_contam:.2}/run={l_max_run}, r={r_contam:.2}/run={r_max_run})"
        ));
    }
    // Mask any contiguous run of >= 3 contaminated columns (plus +-3 guard margin) so single-sided
    // strands can be excised cleanly while preserving left-right illumination gradient cancellation.
    let clean_side_diffs = |samples: &[(bool, f64)]| -> Vec<f64> {
        let n = samples.len();
        let mut masked = vec![false; n];
        let mut i = 0usize;
        while i < n {
            if samples[i].0 {
                let start = i;
                while i < n && samples[i].0 {
                    i += 1;
                }
                if i - start >= 3 {
                    let lo = start.saturating_sub(3);
                    let hi = (i + 3).min(n);
                    for m in &mut masked[lo..hi] {
                        *m = true;
                    }
                }
            } else {
                i += 1;
            }
        }
        samples
            .iter()
            .zip(masked.iter())
            .filter_map(|(&(_, d), &is_m)| (!is_m).then_some(d))
            .collect()
    };
    let mut l_all: Vec<f64> = l_samples.iter().map(|&(_, d)| d).collect();
    let mut r_all: Vec<f64> = r_samples.iter().map(|&(_, d)| d).collect();
    let bulge_l = trimmed_mean(&mut l_all, 0.15) / w_steady;
    let bulge_r = trimmed_mean(&mut r_all, 0.15) / w_steady;
    let bulge_index = match (l_bad, r_bad) {
        (true, false) => {
            let mut l_clean = clean_side_diffs(&l_samples);
            if l_clean.len() >= 6 && l_clean.len() * 2 >= l_samples.len() {
                0.5 * (trimmed_mean(&mut l_clean, 0.15) / w_steady + bulge_r)
            } else {
                bulge_r
            }
        }
        (false, true) => {
            let mut r_clean = clean_side_diffs(&r_samples);
            if r_clean.len() >= 6 && r_clean.len() * 2 >= r_samples.len() {
                0.5 * (bulge_l + trimmed_mean(&mut r_clean, 0.15) / w_steady)
            } else {
                bulge_l
            }
        }
        (false, false) => 0.5 * (bulge_l + bulge_r),
        (true, true) => unreachable!(),
    };
    let width_rmse = (trans_sq / (trans_cnt.max(1) as f64)).sqrt();
    let gap_penalty = (gap_cnt as f64) / (trans_cnt.max(1) as f64);

    if let Some(ov) = overlay.as_mut() {
        let x0 = scan_lo.round() as i32;
        let x1 = scan_hi.round() as i32;
        ov.draw_line(
            x0,
            y_top_at(x0 as f64).round() as i32,
            x1,
            y_top_at(x1 as f64).round() as i32,
            [0, 255, 80],
        );
        ov.draw_line(
            x0,
            y_bot_at(x0 as f64).round() as i32,
            x1,
            y_bot_at(x1 as f64).round() as i32,
            [0, 255, 80],
        );
    }

    SmartHairpinPairMetrics {
        label: label.to_string(),
        commanded_k0,
        fast_flow_mm3_s,
        valid: true,
        reason: None,
        y_center_px: round_n(0.5 * (c_t + c_b), 2),
        px_per_mm: round_n(px_per_mm, 3),
        steady_width_px: round_n(w_steady, 3),
        bulge_index: round_n(bulge_index, 5),
        width_rmse: round_n(width_rmse, 5),
        gap_penalty: round_n(gap_penalty, 4),
    }
}

pub fn analyze_pa_smart_frame(
    img: &RgbImage,
    cfg: &SmartPaFrameConfig,
    mut overlay: Option<&mut RgbImage>,
) -> SmartPaFrameResult {
    let fail = |reason: String, snr: f64, pairs: Vec<SmartHairpinPairMetrics>| SmartPaFrameResult {
        ok: false,
        reason: Some(reason),
        best_pa_k0: cfg.prior_pa_k0,
        best_pa_exponent: cfg.prior_pa_exponent,
        pa_ref_vel: cfg.pa_ref_vel,
        flow_droop_beta: 0.0,
        high_to_mid_width_ratio: 1.0,
        px_per_mm: cfg.nominal_px_per_mm,
        confidence: 0.0,
        contrast_snr: snr,
        pairs,
    };

    let w = img.width;
    let h = img.height;
    if w < 160 || h < 160 {
        return fail("image too small for smart PA frame".into(), 0.0, Vec::new());
    }

    let blur_r = (w.min(h) / 10).max(16);
    let contrast = img.filament_contrast(blur_r);
    let luma = img.to_luma();
    let (_mask, _thr, snr_f32) = contrast.otsu_mask(14.0);
    let snr = snr_f32 as f64;
    if snr < 10.0 {
        return fail(format!("low contrast snr={snr:.1}"), snr, Vec::new());
    }

    // Pre-locate pairs vertically to lock `y_anchor`, `eff_px_per_mm`, AND self-register true
    // horizontal hairpin centerline `x_mid` from the vertical U-turn bars!
    let cy_nom = 0.5 * (h as f64);
    let pitch_nom_px = cfg.pair_pitch_y_mm * cfg.nominal_px_per_mm;
    let y_dir = if cfg.flip_y { 1.0 } else { -1.0 }; // bed `+Y` -> image `-Y` when `!flip_y`

    // Build ordered pair specs: `(label, y_rel_pitch_mult, commanded_k0, fast_flow, is_high_q)`
    let specs: Vec<(&str, f64, f64, f64, bool)> = if let Some(k_hm) = cfg.pair_k0_high_mid {
        vec![
            ("high_q_low_pa", 1.5, cfg.pair_k0_values[0], cfg.q_high_mm3_s, true),
            ("high_q_mid_pa", 0.5, k_hm, cfg.q_high_mm3_s, true),
            ("mid_q", -0.5, cfg.pair_k0_values[1], cfg.q_mid_mm3_s, false),
            ("high_q_high_pa", -1.5, cfg.pair_k0_values[2], cfg.q_high_mm3_s, true),
        ]
    } else {
        vec![
            ("high_q_low_pa", 1.0, cfg.pair_k0_values[0], cfg.q_high_mm3_s, true),
            ("mid_q", 0.0, cfg.pair_k0_values[1], cfg.q_mid_mm3_s, false),
            ("high_q_high_pa", -1.0, cfg.pair_k0_values[2], cfg.q_high_mm3_s, true),
        ]
    };

    // Anchor frame vertical registration & `px_per_mm` from the full multi-pair stack!
    // Use long-baseline inter-pair pitch (`9.2-12.0 mm`) rather than single-pair `2.0 mm` rough
    // peak spacing (which can jitter +-10% on translucent/glinting filament edges).
    let mut pre_ys: Vec<(f64, f64)> = Vec::new();
    let mut pre_mult_centers: Vec<(f64, f64)> = Vec::new();
    let mut anchor_shifts: Vec<f64> = Vec::new();
    let mut anchor_ppms: Vec<f64> = Vec::new();
    let pre_band_h = (0.56 * pitch_nom_px).max(20.0);
    for &(_, y_mult, _, _, _) in &specs {
        let y_exp = cy_nom + y_dir * y_mult * pitch_nom_px;
        if let Some((yt, yb, _)) = locate_hairpin_pair_ys(
            &contrast,
            y_exp,
            pre_band_h,
            cfg.pair_spacing_mm,
            cfg.nominal_px_per_mm,
        ) {
            pre_ys.push((yt, yb));
            let ym = 0.5 * (yt + yb);
            pre_mult_centers.push((y_mult, ym));
            anchor_shifts.push(ym - y_exp);
            anchor_ppms.push((yb - yt) / cfg.pair_spacing_mm);
        }
    }
    let mut pitch_ppms: Vec<f64> = Vec::new();
    for i in 0..pre_mult_centers.len() {
        for j in (i + 1)..pre_mult_centers.len() {
            let dm = (pre_mult_centers[i].0 - pre_mult_centers[j].0).abs();
            if dm >= 0.9 {
                let dy = (pre_mult_centers[i].1 - pre_mult_centers[j].1).abs();
                pitch_ppms.push(dy / (dm * cfg.pair_pitch_y_mm));
            }
        }
    }
    let raw_eff_ppm = if !pitch_ppms.is_empty() {
        median(&mut pitch_ppms)
    } else if !anchor_ppms.is_empty() {
        median(&mut anchor_ppms)
    } else {
        cfg.nominal_px_per_mm
    };
    let eff_px_per_mm =
        raw_eff_ppm.clamp(0.88 * cfg.nominal_px_per_mm, 1.12 * cfg.nominal_px_per_mm);
    let dy_anchor = if !anchor_shifts.is_empty() {
        median(&mut anchor_shifts)
    } else {
        0.0
    };
    let y_frame_anchor = cy_nom + dy_anchor;
    let pitch_px = cfg.pair_pitch_y_mm * eff_px_per_mm;
    let band_h = (0.50 * pitch_px).max(18.0);

    // Self-register horizontal centerline `x_mid` from vertical U-turn bars (cancels camera `offset_x` drift!)
    let x_mid_detected = detect_hairpin_x_center(
        &luma,
        &contrast,
        &pre_ys,
        cfg.total_len_mm(),
        eff_px_per_mm,
    )
    .map(|(xm, _)| xm);

    let mut pairs = Vec::with_capacity(specs.len());
    for &(lbl, y_mult, k0, q_fast, _) in &specs {
        let y_exp = y_frame_anchor + y_dir * y_mult * pitch_px;
        let m = analyze_hairpin_band(
            lbl,
            k0,
            q_fast,
            &contrast,
            &luma,
            x_mid_detected,
            y_exp,
            band_h,
            cfg.pair_spacing_mm,
            cfg.fast_len_mm,
            cfg.slow_len_mm.max(3.0),
            eff_px_per_mm,
            cfg.flip_y,
            overlay.as_deref_mut(),
        );
        pairs.push(m);
    }

    let mid_pair_opt = pairs.iter().find(|p| p.label == "mid_q" && p.valid);
    let hi_mid_opt = pairs.iter().find(|p| p.label == "high_q_mid_pa" && p.valid);

    // Collect valid high-flow PA bracket pairs sorted by ascending commanded `k_0`
    let mut hi_raw: Vec<(f64, f64, f64)> = specs
        .iter()
        .zip(pairs.iter())
        .filter(|(&(_, _, _, _, is_hi), m)| is_hi && m.valid)
        .map(|(_, m)| (m.commanded_k0, m.bulge_index, m.gap_penalty))
        .collect();
    hi_raw.sort_by(|a, b| a.0.total_cmp(&b.0));

    // Drop starved/peeled high-Q tracks (`gap_penalty >= 0.28` while still under-PA `bulge > 0.08`,
    // distinguishing first-layer bed peels from legitimate over-PA decel gaps) when >= 2 cleaner
    // high-Q points remain.
    let hi_clean: Vec<(f64, f64)> = hi_raw
        .iter()
        .filter(|&&(_, b, gp)| !(gp >= 0.28 && b > 0.08))
        .map(|&(k, b, _)| (k, b))
        .collect();
    let mut hi_pts: Vec<(f64, f64)> = if hi_clean.len() >= 2 {
        hi_clean
    } else {
        hi_raw.iter().map(|&(k, b, _)| (k, b)).collect()
    };

    if hi_pts.len() < 2 {
        return fail(
            "failed to detect at least 2 valid high-flow hairpin pairs in Frame 2".into(),
            snr,
            pairs,
        );
    }

    // 3-point outlier-resilience: if one outer high-Q point violates monotonicity (e.g. a
    // borderline defect or severe saturation) while the other two form a clean decreasing ramp,
    // drop the non-monotonic outer point instead of failing or skewing the slope.
    if hi_pts.len() == 3 {
        let (b0, b1, b2) = (hi_pts[0].1, hi_pts[1].1, hi_pts[2].1);
        if b0 <= b1 && b1 > b2 + 0.02 {
            hi_pts.remove(0);
        } else if b2 >= b1 && b0 > b1 + 0.02 {
            hi_pts.pop();
        }
    }

    // 1. Local piecewise-linear bracketed zero-crossing across valid high-flow PA points!
    //    Interpolating strictly across the adjacent pair straddling `bulge = 0` avoids far-tail
    //    extruder slip / zero-width clipping bias that skews global 2-point extrapolation.
    let k_lo_all = hi_pts.first().unwrap().0;
    let k_hi_all = hi_pts.last().unwrap().0;
    let b_lo_all = hi_pts.first().unwrap().1;
    let b_hi_all = hi_pts.last().unwrap().1;
    if !(k_hi_all > k_lo_all + 1.0e-5) || !(b_lo_all > b_hi_all + 0.015) {
        return fail(
            format!(
                "non-monotonic high-flow PA bracket (b_low={b_lo_all:.4} @ {k_lo_all:.4} vs b_high={b_hi_all:.4} @ {k_hi_all:.4})"
            ),
            snr,
            pairs,
        );
    }

    let mut bracket_seg: Option<((f64, f64), (f64, f64))> = None;
    for win in hi_pts.windows(2) {
        let (ka, ba) = win[0];
        let (kb, bb) = win[1];
        if ba >= -0.02 && bb <= 0.02 && ba > bb + 0.015 {
            bracket_seg = Some(((ka, ba), (kb, bb)));
            break;
        }
    }
    let bracketed = bracket_seg.is_some();
    let min_abs_bulge = hi_pts
        .iter()
        .map(|p| p.1.abs())
        .fold(f64::INFINITY, f64::min);
    if !bracketed && min_abs_bulge > 0.16 {
        return fail(
            format!(
                "missed PA bracket (all high-Q pairs far from zero: min|bulge|={min_abs_bulge:.3} > 0.16)"
            ),
            snr,
            pairs,
        );
    }
    let ((k_a, b_a), (k_b, b_b)) = if let Some(seg) = bracket_seg {
        seg
    } else {
        // Unbracketed: pick the adjacent pair closest to zero with decreasing bulge
        let mut best_win = (hi_pts[0], *hi_pts.last().unwrap());
        let mut best_dist = f64::INFINITY;
        for win in hi_pts.windows(2) {
            if win[0].1 > win[1].1 + 0.015 {
                let d = win[0].1.abs().min(win[1].1.abs());
                if d < best_dist {
                    best_dist = d;
                    best_win = (win[0], win[1]);
                }
            }
        }
        best_win
    };

    let db_dk_high = (b_b - b_a) / (k_b - k_a); // < 0
    let k0_at_prior_n_raw = k_a + (0.0 - b_a) / db_dk_high;
    let span = k_hi_all - k_lo_all;
    let extrap = if bracketed { 0.35 * span } else { 0.22 * span };
    let k0_at_prior_n =
        k0_at_prior_n_raw.clamp((k_lo_all - extrap).max(0.005), k_hi_all + extrap);

    // Convert `k0_at_prior_n` into the true on-bed high-flow secant PA `k_eff_high`:
    let area = cfg.filament_area_mm2.max(0.5);
    let v_slow = cfg.q_slow_mm3_s / area;
    let v_mid = cfg.q_mid_mm3_s / area;
    let v_high = cfg.q_high_mm3_s / area;

    let sec_high_prior =
        carreau_secant_factor(v_slow, v_high, cfg.prior_pa_exponent, cfg.pa_ref_vel);
    let k_eff_high_star = k0_at_prior_n * sec_high_prior;

    // 2. If Middle pair (`v_slow -> v_mid`) is valid, refine `(best_pa_k0, best_pa_exponent)` and
    //    measure symmetric high-vs-mid steady-width flow droop `flow_droop_beta`!
    //    Only fit nonlinear `n` when high-Q PA was cleanly bracketed (never extrapolating a low
    //    `n ~ 0.74` from an unbracketed 2-point ramp into oversized low-speed detail PA!).
    let (best_k0, best_n, high_mid_w_ratio, droop_beta) = if let Some(mid_pair) = mid_pair_opt {
        let (solved_k0, opt_n) = if mid_pair.gap_penalty < 0.20 && bracketed {
            let sec_mid_prior =
                carreau_secant_factor(v_slow, v_mid, cfg.prior_pa_exponent, cfg.pa_ref_vel);
            let k_eff_mid_cmd = mid_pair.commanded_k0 * sec_mid_prior;
            let step_ratio = ((v_mid - v_slow) / (v_high - v_slow).max(1.0e-3)).clamp(0.25, 1.0);
            // Use the full-span symmetric slope across `[k_lo_all..k_hi_all]` to convert `mid_q`'s
            // bulge into `k_eff_mid_star` so one-sided over-PA/under-PA asymmetry cannot bias `n`!
            let db_dk_span = (b_hi_all - b_lo_all) / (k_hi_all - k_lo_all);
            let db_dkeff_high = db_dk_span / sec_high_prior.max(0.15);
            let db_dkeff_mid = db_dkeff_high * step_ratio;
            let k_eff_mid_star = (k_eff_mid_cmd - mid_pair.bulge_index / db_dkeff_mid)
                .clamp(0.45 * k_eff_high_star, 1.85 * k_eff_high_star);

            let target_ratio = (k_eff_high_star / k_eff_mid_star.max(1.0e-5)).clamp(0.45, 1.05);
            let mut opt_n = cfg.prior_pa_exponent;
            let mut best_obj = f64::INFINITY;
            for step in 0..=110 {
                let cand_n = 0.45 + 0.55 * (step as f64) / 110.0;
                let sh = carreau_secant_factor(v_slow, v_high, cand_n, cfg.pa_ref_vel);
                let sm = carreau_secant_factor(v_slow, v_mid, cand_n, cfg.pa_ref_vel);
                let model_ratio = sh / sm.max(1.0e-6);
                let data_err = model_ratio - target_ratio;
                let prior_err = cand_n - cfg.prior_pa_exponent;
                // Regularize single-pair `mid_q` exponent refinement against Stage-1's load-cell
                // prior so sub-pixel (<0.2 px) noise on `mid_q` cannot swing `n` by +-0.18!
                let obj = data_err * data_err + 0.35 * prior_err * prior_err;
                if obj < best_obj {
                    best_obj = obj;
                    opt_n = cand_n;
                }
            }
            let sh_opt = carreau_secant_factor(v_slow, v_high, opt_n, cfg.pa_ref_vel);
            let sm_opt = carreau_secant_factor(v_slow, v_mid, opt_n, cfg.pa_ref_vel);
            let k0_from_high = k_eff_high_star / sh_opt.max(0.15);
            let k0_from_mid = k_eff_mid_star / sm_opt.max(0.15);
            let w_hi = if bracketed && hi_pts.len() >= 3 {
                0.85
            } else {
                0.75
            };
            let solved_k0_raw =
                (w_hi * k0_from_high + (1.0 - w_hi) * k0_from_mid).clamp(0.005, 0.250);
            let solved_k0 = if bracketed {
                solved_k0_raw
            } else {
                solved_k0_raw.clamp((k_lo_all * 0.78).max(0.005), (k_hi_all * 1.22).min(0.160))
            };
            (solved_k0, opt_n)
        } else {
            (k0_at_prior_n, cfg.prior_pa_exponent)
        };

        // 3. High-vs-mid central steady-width droop using shared planar pixel scale (`steady_width_px`
        //    directly, avoiding per-pair `sep_px` jitter!):
        //    Gate strictly on bracketed, unpeeled (`gap_penalty < 0.16 && width_rmse < 0.55`), and
        //    near-balanced PA tracks (`|bulge_index| < 0.22`) so neither a peeled bead (Run 4) nor
        //    heavy over-PA accel slip can poison `flow_droop_beta`!
        let is_clean_mid = mid_pair.gap_penalty < 0.16 && mid_pair.width_rmse < 0.55;
        let is_clean_bal = |p: &SmartHairpinPairMetrics| -> bool {
            p.gap_penalty < 0.16 && p.width_rmse < 0.55 && p.bulge_index.abs() < 0.22
        };
        let top_opt = pairs.iter().find(|p| p.label == "high_q_low_pa" && p.valid);
        let bot_opt = pairs.iter().find(|p| p.label == "high_q_high_pa" && p.valid);
        let w_mid_px = mid_pair.steady_width_px.max(2.0);
        let w_high_opt: Option<f64> = if bracketed && is_clean_mid {
            if cfg.pair_k0_high_mid.is_some() {
                let hm_ok = hi_mid_opt.filter(|p| is_clean_bal(p));
                let bp_ok = bot_opt.filter(|p| is_clean_bal(p));
                match (hm_ok, bp_ok) {
                    (Some(hm), Some(bp)) => Some(0.5 * (hm.steady_width_px + bp.steady_width_px)),
                    (Some(hm), None) => Some(hm.steady_width_px),
                    (None, Some(bp)) => Some(bp.steady_width_px),
                    (None, None) => top_opt.filter(|p| is_clean_bal(p)).map(|tp| tp.steady_width_px),
                }
            } else {
                let tp_ok = top_opt.filter(|p| is_clean_bal(p));
                let bp_ok = bot_opt.filter(|p| is_clean_bal(p));
                match (tp_ok, bp_ok) {
                    (Some(tp), Some(bp)) => Some(0.5 * (tp.steady_width_px + bp.steady_width_px)),
                    (Some(tp), None) => Some(tp.steady_width_px),
                    (None, Some(bp)) => Some(bp.steady_width_px),
                    (None, None) => None,
                }
            }
        } else {
            None
        };
        let (w_ratio, beta) = if let Some(w_high_px) = w_high_opt {
            let wr = (w_high_px / w_mid_px).clamp(0.70, 1.20);
            let dq2 = (cfg.q_high_mm3_s * cfg.q_high_mm3_s - cfg.q_mid_mm3_s * cfg.q_mid_mm3_s).max(20.0);
            let droop_frac = (1.0 - wr - 0.004).max(0.0);
            (wr, (droop_frac / dq2).clamp(0.0, 4.0e-4))
        } else {
            (1.0, 0.0)
        };

        (solved_k0, opt_n, w_ratio, beta)
    } else {
        (k0_at_prior_n, cfg.prior_pa_exponent, 1.0, 0.0)
    };

    let slope_strength = ((b_lo_all - b_hi_all) / 0.16).clamp(0.0, 1.0);
    let mid_bonus = if mid_pair_opt.is_some() { 0.18 } else { 0.0 };
    let multi_pt_bonus = if hi_pts.len() >= 3 { 0.10 } else { 0.0 };
    let raw_conf = (if bracketed { 0.35 } else { 0.10 })
        + 0.42 * slope_strength
        + mid_bonus
        + multi_pt_bonus;
    let conf = round_n(
        if bracketed {
            raw_conf.clamp(0.0, 1.0)
        } else {
            // Cap unbracketed extrapolation confidence so Stage-1 outlier protection stays active
            raw_conf.clamp(0.0, 0.55)
        },
        3,
    );
    let ok = conf >= 0.45;

    SmartPaFrameResult {
        ok,
        reason: if ok {
            None
        } else {
            Some(format!("low smart PA frame confidence ({conf:.2})"))
        },
        best_pa_k0: round_n(best_k0, 4),
        best_pa_exponent: round_n(best_n, 4),
        pa_ref_vel: round_n(cfg.pa_ref_vel, 4),
        flow_droop_beta: round_n(droop_beta, 7),
        high_to_mid_width_ratio: round_n(high_mid_w_ratio, 4),
        px_per_mm: round_n(eff_px_per_mm, 3),
        confidence: conf,
        contrast_snr: round_n(snr, 2),
        pairs,
    }
}
