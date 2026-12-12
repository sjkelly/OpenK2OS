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
//! 2. **Frame 2 (`analyze_pa_smart_frame`) — Zone B (`18.0 x 13.0 mm`):**
//!    - 3 vertically stacked counter-propagating nested speed-change hairpin pairs (`pair_spacing
//!      = 2.2 mm`, `pitch_y = 4.6 mm`, `fast_len = 9.0 mm`):
//!      - Top pair (`y_rel = +4.6 mm`): `Q_slow -> Q_high` at `k_low = 0.78 * k_prior`
//!      - Mid pair (`y_rel =  0.0 mm`): `Q_slow -> Q_mid`  at `k_mid = 1.00 * k_prior`
//!      - Bot pair (`y_rel = -4.6 mm`): `Q_slow -> Q_high` at `k_high = 1.22 * k_prior`
//!    - Solves on-bed zero-crossing high-flow PA, refines low-flow `best_pa_k0` and shear-thinning
//!      `best_pa_exponent` `n in [0.45, 1.0]`, and measures symmetric central steady-width droop
//!      `flow_droop_beta` `\beta` between `Q_mid` and `Q_high` (cancelling vertical illumination
//!      tilt by averaging Top + Bottom pairs at `y = +-4.6 mm` against Middle at `y = 0.0 mm`).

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
    for x in 0..roi_w {
        let mut s = 0.0;
        for y in y0..y1 {
            s += luma.get(x0 + x, y0 + y) as f64;
        }
        col_raw[x] = s / (roi_h as f64);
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

    let left_w = left_x1 - left_x0;
    let mut left_prof = vec![0.0f64; left_w];
    for x in 0..left_w {
        let mut s = 0.0;
        for y in line_y0..line_y1 {
            s += contrast.get(left_x0 + x, y) as f64;
        }
        left_prof[x] = s / ((line_y1 - line_y0) as f64);
    }

    let mut sorted_lp = left_prof.clone();
    sorted_lp.sort_by(|a, b| a.total_cmp(b));
    let bg = sorted_lp[(sorted_lp.len() * 15) / 100];
    let hi = sorted_lp[((sorted_lp.len() * 98) / 100).min(sorted_lp.len() - 1)];
    let snr = (hi - bg).max(0.0);
    if snr < 10.0 {
        return fail(format!("low Layer-1 pitch-line contrast (snr={snr:.1})"), snr);
    }
    let thr = bg + 0.42 * snr;
    let max_single_line_px = (2.3 * cfg.target_l1_width_mm * nom_scale).max(16.0);

    let mut centers = Vec::new();
    let mut widths = Vec::new();
    let mut i = 1usize;
    while i + 1 < left_w {
        if left_prof[i] >= thr {
            let s_idx = i;
            let mut pk_v = left_prof[i];
            let mut pk_i = i;
            while i + 1 < left_w && left_prof[i] >= thr {
                if left_prof[i] > pk_v {
                    pk_v = left_prof[i];
                    pk_i = i;
                }
                i += 1;
            }
            let e_idx = i;
            if s_idx >= 2 && e_idx + 2 < left_w && e_idx - s_idx >= 3 {
                let half = bg + 0.50 * (pk_v - bg);
                let mut l_pos = s_idx as f64;
                for k in (1..=pk_i).rev() {
                    if left_prof[k - 1] <= half && left_prof[k] >= half {
                        let den = (left_prof[k] - left_prof[k - 1]).max(1.0e-6);
                        l_pos = (k - 1) as f64 + (half - left_prof[k - 1]) / den;
                        break;
                    }
                }
                let mut r_pos = e_idx as f64;
                for k in pk_i..(left_w - 1) {
                    if left_prof[k] >= half && left_prof[k + 1] <= half {
                        let den = (left_prof[k] - left_prof[k + 1]).max(1.0e-6);
                        r_pos = (k as f64) + (left_prof[k] - half) / den;
                        break;
                    }
                }
                let w_px = r_pos - l_pos;
                if w_px >= 3.0 && w_px <= max_single_line_px {
                    centers.push((left_x0 as f64) + 0.5 * (l_pos + r_pos));
                    widths.push(w_px);
                }
            }
        } else {
            i += 1;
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

    // Keep the 3 best-spaced consecutive lines if stray edge glint appeared
    if centers.len() > 3 {
        let exp_p = cfg.line_pitch_mm * nom_scale;
        let mut best_start = 0usize;
        let mut best_err = f64::INFINITY;
        for s in 0..=(centers.len() - 3) {
            let p1 = centers[s + 1] - centers[s];
            let p2 = centers[s + 2] - centers[s + 1];
            let err = (p1 - exp_p).abs() + (p2 - exp_p).abs();
            if err < best_err {
                best_err = err;
                best_start = s;
            }
        }
        centers = centers[best_start..best_start + 3].to_vec();
        widths = widths[best_start..best_start + 3].to_vec();
    }

    let mut pitches: Vec<f64> = centers.windows(2).map(|p| p[1] - p[0]).collect();
    let med_pitch_px = median(&mut pitches);
    let px_per_mm = med_pitch_px / cfg.line_pitch_mm;
    if !(20.0..=140.0).contains(&px_per_mm) {
        return fail(format!("implausible self-calibrated px_per_mm={px_per_mm:.2}"), snr);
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
    /// Commanded baseline `k_0` values printed on `[Top, Middle, Bottom]` hairpin pairs:
    /// Top (`Q_high`) = `0.78 * k_prior`, Mid (`Q_mid`) = `1.00 * k_prior`, Bot (`Q_high`) = `1.22 * k_prior`.
    pub pair_k0_values: [f64; 3],
    /// Slow wing volumetric flow `Q_slow` (mm^3/s, default `2.4`).
    pub q_slow_mm3_s: f64,
    /// Middle pair fast-zone volumetric flow `Q_mid` (mm^3/s, default `8.0`).
    pub q_mid_mm3_s: f64,
    /// Top & Bottom pair fast-zone volumetric flow `Q_high` (mm^3/s, default `16.0`).
    pub q_high_mm3_s: f64,
    /// Intra-pair spacing between `+X` and `-X` lines (mm, default `2.2`).
    pub pair_spacing_mm: f64,
    /// Vertical center-to-center pitch between stacked hairpin pairs (mm, default `4.6`).
    pub pair_pitch_y_mm: f64,
    /// Fast central segment length (mm, default `9.0`).
    pub fast_len_mm: f64,
    pub nominal_px_per_mm: f64,
    pub flip_y: bool,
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
            pair_k0_values: [0.78 * k0, k0, 1.22 * k0],
            q_slow_mm3_s: 2.4,
            q_mid_mm3_s: 8.0,
            q_high_mm3_s: 16.0,
            pair_spacing_mm: 2.2,
            pair_pitch_y_mm: 4.6,
            fast_len_mm: 9.0,
            nominal_px_per_mm: 48.5,
            flip_y: false,
        }
    }
}

impl SmartPaFrameConfig {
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
            q_slow_mm3_s: round_n(q_slow, 2),
            q_mid_mm3_s: round_n(q_mid, 2),
            q_high_mm3_s: round_n(q_high, 2),
            pair_spacing_mm: round_n((3.1 * nozzle_d).clamp(2.20, 2.50), 2),
            pair_pitch_y_mm: round_n((6.3 * nozzle_d).clamp(4.60, 5.05), 2),
            fast_len_mm: 9.0,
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
    let lo_c = n / 5;
    let hi_c = (4 * n) / 5;
    let mut peak_i = n / 2;
    let mut peak_v = -1.0f64;
    for (i, &v) in prof.iter().enumerate().take(hi_c + 1).skip(lo_c) {
        if v > peak_v {
            peak_v = v;
            peak_i = i;
        }
    }
    let denom = (peak_ref - bg_floor).max(8.0);
    let cut = bg_floor + 0.14 * denom;
    if peak_v <= cut {
        return (0.0, 0.0, 0.0);
    }
    let mut l_idx = peak_i;
    while l_idx > 0 && prof[l_idx - 1] > cut {
        l_idx -= 1;
    }
    let mut r_idx = peak_i;
    while r_idx + 1 < n && prof[r_idx + 1] > cut {
        r_idx += 1;
    }
    let mut sum = 0.0f64;
    for &v in &prof[l_idx..=r_idx] {
        sum += ((v - bg_floor) / denom).clamp(0.0, 1.25);
    }
    let half_span = 0.5 * ((n - 1) as f64) * dt;
    (
        sum * dt,
        -half_span + (l_idx as f64) * dt,
        -half_span + (r_idx as f64) * dt,
    )
}

#[allow(clippy::too_many_arguments)]
fn analyze_hairpin_band(
    label: &str,
    commanded_k0: f64,
    fast_flow_mm3_s: f64,
    contrast: &GrayF32,
    y_expected_px: f64,
    band_half_h_px: f64,
    pair_spacing_mm: f64,
    fast_len_mm: f64,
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
    let y_band_lo = (y_expected_px - band_half_h_px).round().max(4.0) as usize;
    let y_band_hi = ((y_expected_px + band_half_h_px).round() as usize).min(h.saturating_sub(4));
    if y_band_hi <= y_band_lo + 16 {
        return fail("hairpin search band outside image bounds".into());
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
    let Some((y_top0, y_bot0, approx_pk)) = best_pair else {
        return fail(format!("could not locate nested hairpin pair '{label}'"));
    };
    let sep0 = y_bot0 - y_top0;

    // Fit parallel tilted centerlines
    let x_mid = 0.5 * (w as f64);
    let fit_dx = ((w as f64) / 96.0).max(2.0);
    let search_r = (0.32 * sep0).max(5.0);
    let mut top_pts = Vec::new();
    let mut bot_pts = Vec::new();
    let mut x = 0.28 * (w as f64);
    while x <= 0.72 * (w as f64) {
        let xi = x.round() as usize;
        for (y0, dst) in [(y_top0, &mut top_pts), (y_bot0, &mut bot_pts)] {
            let y_lo = (y0 - search_r).round().max(0.0) as usize;
            let y_hi = ((y0 + search_r).round() as usize).min(h - 1);
            let mut pk_y = y_lo;
            let mut pk_v = -1.0f64;
            for yy in y_lo..=y_hi {
                let v = contrast.get(xi, yy) as f64;
                if v > pk_v {
                    pk_v = v;
                    pk_y = yy;
                }
            }
            if pk_v > approx_pk * 0.38 {
                let rad = (0.18 * sep0).round().max(3.0) as usize;
                let c_lo = pk_y.saturating_sub(rad);
                let c_hi = (pk_y + rad).min(h - 1);
                let mut sw = 0.0;
                let mut sy = 0.0;
                for yy in c_lo..=c_hi {
                    let v = contrast.get(xi, yy) as f64;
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

    let (m_t, c_t) = fit_line_ols(&top_pts)
        .filter(|&(m, _)| m.abs() < 0.14)
        .unwrap_or((0.0, y_top0));
    let (m_b, c_b) = fit_line_ols(&bot_pts)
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

    let mut bg_vals = Vec::new();
    let gap_half = (0.16 * sep_px).round().max(2.0) as isize;
    for xi in (x_proj_lo..x_proj_hi).step_by(4) {
        let ym = (0.5 * (y_top_at(xi as f64) + y_bot_at(xi as f64))).round() as isize;
        for dy in -gap_half..=gap_half {
            let yy = ym + dy;
            if yy >= 0 && yy < h as isize {
                bg_vals.push(contrast.get(xi, yy as usize) as f64);
            }
        }
    }
    bg_vals.sort_by(|a, b| a.total_cmp(b));
    let bg_floor = if bg_vals.is_empty() {
        0.0
    } else {
        bg_vals[(bg_vals.len() * 3) / 10]
    };

    let half_fast = 0.5 * fast_len_mm;
    let half_span = (0.40 * sep_px).max(7.0);
    let n_prof = ((2.0 * half_span).round() as usize).max(16);
    let dt = (2.0 * half_span) / (n_prof as f64);
    let col_dx = (px_per_mm / 24.0).clamp(1.0, 2.5);

    let sample_strip = |xp: f64, yc: f64, out: &mut Vec<f64>| {
        out.clear();
        for k in 0..=n_prof {
            out.push(contrast.sample(xp, yc - half_span + (k as f64) * dt));
        }
    };

    let mut prof_t = Vec::with_capacity(n_prof + 1);
    let mut prof_b = Vec::with_capacity(n_prof + 1);
    let mut center_peaks = Vec::new();
    let c_lo_mm = -0.38 * half_fast;
    let c_hi_mm = 0.38 * half_fast;
    let mut xp = (x_mid + c_lo_mm * px_per_mm).max(8.0);
    let x_c_end = (x_mid + c_hi_mm * px_per_mm).min((w - 9) as f64);
    while xp <= x_c_end {
        sample_strip(xp, y_top_at(xp), &mut prof_t);
        sample_strip(xp, y_bot_at(xp), &mut prof_b);
        let lo_c = prof_t.len() / 5;
        let hi_c = (4 * prof_t.len()) / 5;
        let pt = prof_t[lo_c..=hi_c].iter().copied().fold(0.0f64, f64::max);
        let pb = prof_b[lo_c..=hi_c].iter().copied().fold(0.0f64, f64::max);
        center_peaks.push(pt.max(pb));
        xp += col_dx;
    }
    let p_center = median(&mut center_peaks);
    if p_center <= bg_floor + 10.0 {
        return fail(format!("weak hairpin center contrast on '{label}'"));
    }

    let mut steady_widths = Vec::new();
    xp = (x_mid + c_lo_mm * px_per_mm).max(8.0);
    while xp <= x_c_end {
        sample_strip(xp, y_top_at(xp), &mut prof_t);
        sample_strip(xp, y_bot_at(xp), &mut prof_b);
        let lo_c = prof_t.len() / 5;
        let hi_c = (4 * prof_t.len()) / 5;
        let p_ref = prof_t[lo_c..=hi_c]
            .iter()
            .copied()
            .fold(0.0f64, f64::max)
            .max(prof_b[lo_c..=hi_c].iter().copied().fold(0.0f64, f64::max))
            .max(0.30 * p_center);
        let (wt, _, _) = measure_strip_eff_width(&prof_t, dt, bg_floor, p_ref);
        let (wb, _, _) = measure_strip_eff_width(&prof_b, dt, bg_floor, p_ref);
        if wt > 2.0 {
            steady_widths.push(wt);
        }
        if wb > 2.0 {
            steady_widths.push(wb);
        }
        xp += col_dx;
    }
    if steady_widths.len() < 6 {
        return fail(format!("insufficient steady samples on '{label}'"));
    }
    let w_steady = median(&mut steady_widths);

    let l_lo_mm = -(half_fast + 2.6);
    let l_hi_mm = -(half_fast - 2.0);
    let r_lo_mm = half_fast - 2.0;
    let r_hi_mm = half_fast + 2.6;
    let sign = if flip_y { -1.0 } else { 1.0 };

    let mut l_diffs = Vec::new();
    let mut r_diffs = Vec::new();
    let mut trans_sq = 0.0;
    let mut trans_cnt = 0usize;
    let mut gap_cnt = 0usize;

    let scan_lo = (x_mid + l_lo_mm * px_per_mm).max(8.0);
    let scan_hi = (x_mid + r_hi_mm * px_per_mm).min((w - 9) as f64);
    xp = scan_lo;
    while xp <= scan_hi {
        let x_mm = (xp - x_mid) / px_per_mm;
        let in_l = x_mm >= l_lo_mm && x_mm <= l_hi_mm;
        let in_r = x_mm >= r_lo_mm && x_mm <= r_hi_mm;
        if in_l || in_r {
            sample_strip(xp, y_top_at(xp), &mut prof_t);
            sample_strip(xp, y_bot_at(xp), &mut prof_b);
            let lo_c = prof_t.len() / 5;
            let hi_c = (4 * prof_t.len()) / 5;
            let p_ref = prof_t[lo_c..=hi_c]
                .iter()
                .copied()
                .fold(0.0f64, f64::max)
                .max(prof_b[lo_c..=hi_c].iter().copied().fold(0.0f64, f64::max))
                .max(bg_floor + 14.0)
                .max(0.12 * p_center);
            let (wt, _, _) = measure_strip_eff_width(&prof_t, dt, bg_floor, p_ref);
            let (wb, _, _) = measure_strip_eff_width(&prof_b, dt, bg_floor, p_ref);
            let (w_dec, w_acc) = if (in_l && !flip_y) || (in_r && flip_y) {
                (wt, wb)
            } else {
                (wb, wt)
            };
            if in_l {
                l_diffs.push(sign * (wt - wb));
            } else {
                r_diffs.push(sign * (wb - wt));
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

    if l_diffs.len() < 6 || r_diffs.len() < 6 {
        return fail(format!("insufficient transition samples on '{label}'"));
    }
    let bulge_index = 0.5 * (trimmed_mean(&mut l_diffs, 0.10) + trimmed_mean(&mut r_diffs, 0.10)) / w_steady;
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
    let (_mask, _thr, snr_f32) = contrast.otsu_mask(14.0);
    let snr = snr_f32 as f64;
    if snr < 10.0 {
        return fail(format!("low contrast snr={snr:.1}"), snr, Vec::new());
    }

    // First locate the Middle pair near `0.5 * h` to lock exact vertical registration & `px_per_mm`!
    let cy_nom = 0.5 * (h as f64);
    let pitch_nom_px = cfg.pair_pitch_y_mm * cfg.nominal_px_per_mm;
    let mid_band_h = (0.58 * pitch_nom_px).max(0.14 * (h as f64));

    let mid_pair = analyze_hairpin_band(
        "mid_q",
        cfg.pair_k0_values[1],
        cfg.q_mid_mm3_s,
        &contrast,
        cy_nom,
        mid_band_h,
        cfg.pair_spacing_mm,
        cfg.fast_len_mm,
        cfg.nominal_px_per_mm,
        cfg.flip_y,
        overlay.as_deref_mut(),
    );

    let eff_px_per_mm = if mid_pair.valid {
        mid_pair.px_per_mm
    } else {
        cfg.nominal_px_per_mm
    };
    let y_mid_anchor = if mid_pair.valid {
        mid_pair.y_center_px
    } else {
        cy_nom
    };
    let pitch_px = cfg.pair_pitch_y_mm * eff_px_per_mm;
    let outer_band_h = (0.52 * pitch_px).max(18.0);

    // Image Y grows downward: when `!flip_y`, bed `+Y` (Top pair) sits at `y_mid - pitch_px`
    // and bed `-Y` (Bottom pair) sits at `y_mid + pitch_px` (reversed if `flip_y`).
    let (y_top_exp, y_bot_exp) = if cfg.flip_y {
        (y_mid_anchor + pitch_px, y_mid_anchor - pitch_px)
    } else {
        (y_mid_anchor - pitch_px, y_mid_anchor + pitch_px)
    };

    let top_pair = analyze_hairpin_band(
        "high_q_low_pa",
        cfg.pair_k0_values[0],
        cfg.q_high_mm3_s,
        &contrast,
        y_top_exp,
        outer_band_h,
        cfg.pair_spacing_mm,
        cfg.fast_len_mm,
        eff_px_per_mm,
        cfg.flip_y,
        overlay.as_deref_mut(),
    );
    let bot_pair = analyze_hairpin_band(
        "high_q_high_pa",
        cfg.pair_k0_values[2],
        cfg.q_high_mm3_s,
        &contrast,
        y_bot_exp,
        outer_band_h,
        cfg.pair_spacing_mm,
        cfg.fast_len_mm,
        eff_px_per_mm,
        cfg.flip_y,
        overlay,
    );

    let pairs = vec![top_pair.clone(), mid_pair.clone(), bot_pair.clone()];
    if !top_pair.valid || !bot_pair.valid {
        return fail(
            "failed to detect both bracketed high-flow hairpin pairs in Frame 2".into(),
            snr,
            pairs,
        );
    }

    // 1. Solve optimal baseline `k_0` at `prior_pa_exponent` from Top (`k_low`) vs Bottom (`k_high`)
    //    bulge zero-crossing (under-PA -> bulge > 0, over-PA -> bulge < 0 -> `b_bot < b_top`)!
    let k_lo = top_pair.commanded_k0;
    let k_hi = bot_pair.commanded_k0;
    let b_lo = top_pair.bulge_index;
    let b_hi = bot_pair.bulge_index;
    if !(k_hi > k_lo + 1.0e-5) || !(b_lo > b_hi + 0.015) {
        return fail(
            format!(
                "non-monotonic high-flow PA bracket (b_low={b_lo:.4} @ {k_lo:.4} vs b_high={b_hi:.4} @ {k_hi:.4})"
            ),
            snr,
            pairs,
        );
    }
    let db_dk_high = (b_hi - b_lo) / (k_hi - k_lo); // < 0
    let k0_at_prior_n_raw = k_lo + (0.0 - b_lo) / db_dk_high;
    let span = k_hi - k_lo;
    let k0_at_prior_n = k0_at_prior_n_raw.clamp((k_lo - 0.65 * span).max(0.005), k_hi + 0.65 * span);

    // Convert `k0_at_prior_n` into the true on-bed high-flow secant PA `k_eff_high`:
    let area = cfg.filament_area_mm2.max(0.5);
    let v_slow = cfg.q_slow_mm3_s / area;
    let v_mid = cfg.q_mid_mm3_s / area;
    let v_high = cfg.q_high_mm3_s / area;

    let sec_high_prior =
        carreau_secant_factor(v_slow, v_high, cfg.prior_pa_exponent, cfg.pa_ref_vel);
    let k_eff_high_star = k0_at_prior_n * sec_high_prior;

    // 2. If Middle pair (`v_slow -> v_mid` printed at `k_mid`, `prior_pa_exponent`) is valid,
    //    use its residual bulge to solve `k_eff_mid_star` and refine `(best_pa_k0, best_pa_exponent)`!
    let (best_k0, best_n, high_mid_w_ratio, droop_beta) = if mid_pair.valid {
        let sec_mid_prior =
            carreau_secant_factor(v_slow, v_mid, cfg.prior_pa_exponent, cfg.pa_ref_vel);
        let k_eff_mid_cmd = mid_pair.commanded_k0 * sec_mid_prior;
        // Bulge sensitivity `d(bulge)/d(k_eff)` scales proportionally to speed step `(v_fast - v_slow)`
        let step_ratio = ((v_mid - v_slow) / (v_high - v_slow).max(1.0e-3)).clamp(0.25, 1.0);
        let db_dkeff_high = db_dk_high / sec_high_prior.max(0.15);
        let db_dkeff_mid = db_dkeff_high * step_ratio;
        let k_eff_mid_star = (k_eff_mid_cmd - mid_pair.bulge_index / db_dkeff_mid)
            .clamp(0.45 * k_eff_high_star, 1.85 * k_eff_high_star);

        let target_ratio = (k_eff_high_star / k_eff_mid_star.max(1.0e-5)).clamp(0.45, 1.05);
        // Search `n in [0.45, 1.00]` minimizing `(sec_high(n)/sec_mid(n) - target_ratio)^2`
        // regularized gently toward Stage-1 load-cell `prior_pa_exponent`!
        let mut opt_n = cfg.prior_pa_exponent;
        let mut best_obj = f64::INFINITY;
        for step in 0..=110 {
            let cand_n = 0.45 + 0.55 * (step as f64) / 110.0;
            let sh = carreau_secant_factor(v_slow, v_high, cand_n, cfg.pa_ref_vel);
            let sm = carreau_secant_factor(v_slow, v_mid, cand_n, cfg.pa_ref_vel);
            let model_ratio = sh / sm.max(1.0e-6);
            let data_err = model_ratio - target_ratio;
            let prior_err = cand_n - cfg.prior_pa_exponent;
            let obj = data_err * data_err + 0.08 * prior_err * prior_err;
            if obj < best_obj {
                best_obj = obj;
                opt_n = cand_n;
            }
        }
        let sh_opt = carreau_secant_factor(v_slow, v_high, opt_n, cfg.pa_ref_vel);
        let sm_opt = carreau_secant_factor(v_slow, v_mid, opt_n, cfg.pa_ref_vel);
        let k0_from_high = k_eff_high_star / sh_opt.max(0.15);
        let k0_from_mid = k_eff_mid_star / sm_opt.max(0.15);
        let solved_k0 = (0.70 * k0_from_high + 0.30 * k0_from_mid).clamp(0.005, 0.250);

        // 3. Symmetric central steady-width droop (`0.5*(w_top + w_bot)` vs `w_mid`)
        let w_high_px = 0.5 * (top_pair.steady_width_px + bot_pair.steady_width_px);
        let w_mid_px = mid_pair.steady_width_px.max(1.0);
        // Normalize for minor local px_per_mm perspective difference if any
        let w_high_mm = 0.5
            * (top_pair.steady_width_px / top_pair.px_per_mm
                + bot_pair.steady_width_px / bot_pair.px_per_mm);
        let w_mid_mm = mid_pair.steady_width_px / mid_pair.px_per_mm;
        let _ = (w_high_px, w_mid_px);
        let w_ratio = (w_high_mm / w_mid_mm.max(0.10)).clamp(0.70, 1.20);
        let dq2 = (cfg.q_high_mm3_s * cfg.q_high_mm3_s - cfg.q_mid_mm3_s * cfg.q_mid_mm3_s).max(20.0);
        // Deadband 0.8% optical width jitter before engaging positive slip compensation
        let droop_frac = (1.0 - w_ratio - 0.008).max(0.0);
        let beta = (droop_frac / dq2).clamp(0.0, 4.0e-4);

        (solved_k0, opt_n, w_ratio, beta)
    } else {
        (k0_at_prior_n, cfg.prior_pa_exponent, 1.0, 0.0)
    };

    let bracketed = b_lo >= -0.02 && b_hi <= 0.02;
    let slope_strength = ((b_lo - b_hi) / 0.16).clamp(0.0, 1.0);
    let mid_bonus = if mid_pair.valid { 0.20 } else { 0.0 };
    let conf = round_n(
        ((if bracketed { 0.35 } else { 0.15 }) + 0.45 * slope_strength + mid_bonus).clamp(0.0, 1.0),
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
