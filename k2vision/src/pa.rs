use serde::Serialize;

use crate::img::{GrayF32, RgbImage};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum PaMode {
    Chevron,
    Nested,
}

impl PaMode {
    pub fn parse(s: &str) -> Result<Self, String> {
        match s.to_ascii_lowercase().as_str() {
            "chevron" | "v" => Ok(Self::Chevron),
            "nested" | "zigzag" | "lines" => Ok(Self::Nested),
            other => Err(format!("invalid pa mode '{other}' (use chevron|nested)")),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum ApexDir {
    Auto,
    Right,
    Left,
    Up,
    Down,
}

impl ApexDir {
    pub fn parse(s: &str) -> Result<Self, String> {
        match s.to_ascii_lowercase().as_str() {
            "auto" => Ok(Self::Auto),
            "right" | "+x" => Ok(Self::Right),
            "left" | "-x" => Ok(Self::Left),
            "up" | "-y" => Ok(Self::Up),
            "down" | "+y" => Ok(Self::Down),
            other => Err(format!("invalid apex_dir '{other}' (use auto|right|left|up|down)")),
        }
    }

    fn unit_vec(self) -> (f64, f64) {
        match self {
            Self::Right | Self::Auto => (1.0, 0.0),
            Self::Left => (-1.0, 0.0),
            Self::Up => (0.0, -1.0),
            Self::Down => (0.0, 1.0),
        }
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct PaCandidateMetrics {
    pub pa: f64,
    pub path: String,
    pub valid: bool,
    pub reason: Option<String>,
    pub apex_x: f64,
    pub apex_y: f64,
    pub corner_angle_deg: f64,
    pub steady_width_px: f64,
    pub outer_radius_px: f64,
    pub inner_radius_px: f64,
    pub bulge_index: f64,
    pub width_rmse: f64,
    pub gap_penalty: f64,
    pub contrast_snr: f64,
    pub score: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub px_per_mm: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub decel_width_px: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub accel_width_px: Option<f64>,
}

#[derive(Debug, Clone, Serialize)]
pub struct PaSweepResult {
    pub ok: bool,
    pub reason: Option<String>,
    pub best_pa: f64,
    pub zero_crossing_pa: Option<f64>,
    pub min_score_pa: Option<f64>,
    pub confidence: f64,
    pub bulge_correlation: f64,
    pub candidates: Vec<PaCandidateMetrics>,
}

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

/// Deterministic RANSAC + Huber-IRLS fit of a chevron leg `v = slope * u + intercept`
/// from binned `(u, v)` centerline samples, constrained to converge toward the apex
/// (`slope_range = (-2.5, -0.30)` for `vc > 0`, `(0.30, 2.5)` for `vc < 0`).
/// Completely immune to vertical travel strings, start blobs, and wispy interior strands.
fn fit_leg_ransac(
    pts: &[(f64, f64)],
    slope_lo: f64,
    slope_hi: f64,
    inlier_tol: f64,
) -> Option<(f64, f64)> {
    let n = pts.len();
    if n < 6 {
        return None;
    }
    let u_min = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let u_max = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
    let min_du = ((u_max - u_min) * 0.20).max(8.0);

    // Subsample at most ~48 points evenly for O(K^2 * N) deterministic RANSAC (~0.2 ms)
    let stride = (n / 48).max(1);
    let sample_idx: Vec<usize> = (0..n).step_by(stride).collect();

    let mut best_score = -1.0f64;
    let mut best_model: Option<(f64, f64)> = None;

    for a in 0..sample_idx.len() {
        let (u1, v1) = pts[sample_idx[a]];
        for b in (a + 1)..sample_idx.len() {
            let (u2, v2) = pts[sample_idx[b]];
            let du = u2 - u1;
            if du.abs() < min_du {
                continue;
            }
            let m = (v2 - v1) / du;
            if m < slope_lo || m > slope_hi {
                continue;
            }
            let c = v1 - m * u1;
            // MSAC score: capped squared residual rewards tight inlier consensus
            let mut score = 0.0f64;
            for &(u, v) in pts {
                let r = (v - (m * u + c)).abs();
                if r < inlier_tol {
                    let frac = 1.0 - (r / inlier_tol);
                    score += frac * frac;
                }
            }
            if score > best_score {
                best_score = score;
                best_model = Some((m, c));
            }
        }
    }

    let (m0, c0) = best_model?;
    let inliers: Vec<(f64, f64)> = pts
        .iter()
        .copied()
        .filter(|&(u, v)| (v - (m0 * u + c0)).abs() <= inlier_tol * 1.25)
        .collect();
    if inliers.len() < 6 {
        return Some((m0, c0));
    }
    fit_line_irls(&inliers)
        .filter(|&(m, _)| m >= slope_lo && m <= slope_hi)
        .or(Some((m0, c0)))
}

/// Huber-reweighted IRLS fit of `v = slope * u + intercept`.
fn fit_line_irls(pts: &[(f64, f64)]) -> Option<(f64, f64)> {
    if pts.len() < 6 {
        return None;
    }
    let mut weights = vec![1.0f64; pts.len()];
    let mut slope = 0.0f64;
    let mut intercept = 0.0f64;

    for _iter in 0..6 {
        let mut sw = 0.0;
        let mut su = 0.0;
        let mut sv = 0.0;
        let mut suu = 0.0;
        let mut suv = 0.0;
        for (&(u, v), &w) in pts.iter().zip(weights.iter()) {
            sw += w;
            su += w * u;
            sv += w * v;
            suu += w * u * u;
            suv += w * u * v;
        }
        let denom = sw * suu - su * su;
        if denom.abs() < 1e-9 {
            return None;
        }
        slope = (sw * suv - su * sv) / denom;
        intercept = (sv - slope * su) / sw;

        let mut res: Vec<f64> = pts
            .iter()
            .map(|&(u, v)| (v - (slope * u + intercept)).abs())
            .collect();
        let mad = median(&mut res).max(1.0);
        let delta = 1.5 * mad;
        for (idx, &(u, v)) in pts.iter().enumerate() {
            let r = (v - (slope * u + intercept)).abs();
            weights[idx] = if r <= delta { 1.0 } else { delta / r };
        }
    }
    Some((slope, intercept))
}

/// Measure sub-pixel FWHM width and peak contrast along a line perpendicular to a filament centerline.
fn measure_cross_section(
    contrast: &GrayF32,
    px: f64,
    py: f64,
    nx: f64,
    ny: f64,
    half_span: f64,
    bg_floor: f64,
) -> Option<(f64, f64)> {
    let steps = (half_span * 4.0).round() as usize;
    if steps < 8 {
        return None;
    }
    let dt = (2.0 * half_span) / steps as f64;
    let mut vals = Vec::with_capacity(steps + 1);
    for i in 0..=steps {
        let t = -half_span + i as f64 * dt;
        vals.push(contrast.sample(px + t * nx, py + t * ny));
    }

    // Find peak within central 50% of profile
    let lo_c = steps / 4;
    let hi_c = (3 * steps) / 4;
    let mut peak_i = steps / 2;
    let mut peak_v = -1.0f64;
    for (i, &v) in vals.iter().enumerate().take(hi_c + 1).skip(lo_c) {
        if v > peak_v {
            peak_v = v;
            peak_i = i;
        }
    }
    if peak_v <= bg_floor + 4.0 {
        return Some((0.0, peak_v));
    }
    let half = 0.5 * (peak_v + bg_floor);

    // Walk left from peak to find sub-pixel half-max crossing
    let mut left_t = -half_span;
    let mut found_l = false;
    for i in (1..=peak_i).rev() {
        if vals[i - 1] <= half && vals[i] >= half {
            let denom = (vals[i] - vals[i - 1]).max(1e-6);
            let frac = (half - vals[i - 1]) / denom;
            left_t = -half_span + ((i - 1) as f64 + frac) * dt;
            found_l = true;
            break;
        }
    }
    // Walk right from peak to find sub-pixel half-max crossing
    let mut right_t = half_span;
    let mut found_r = false;
    for i in peak_i..steps {
        if vals[i] >= half && vals[i + 1] <= half {
            let denom = (vals[i] - vals[i + 1]).max(1e-6);
            let frac = (vals[i] - half) / denom;
            right_t = -half_span + (i as f64 + frac) * dt;
            found_r = true;
            break;
        }
    }
    if !found_l || !found_r {
        return None;
    }
    Some(((right_t - left_t).max(0.0), peak_v))
}

/// Auto-detect which cardinal direction the chevron apex points by checking V-shape spread.
fn detect_apex_dir(pixels: &[(usize, usize)], cx: f64, cy: f64) -> ApexDir {
    let dirs = [ApexDir::Right, ApexDir::Left, ApexDir::Up, ApexDir::Down];
    let mut best_dir = ApexDir::Right;
    let mut best_ratio = -1.0f64;

    for dir in dirs {
        let (bx, by) = dir.unit_vec();
        let mut uv: Vec<(f64, f64)> = pixels
            .iter()
            .map(|&(x, y)| {
                let dx = x as f64 - cx;
                let dy = y as f64 - cy;
                (dx * bx + dy * by, -dx * by + dy * bx)
            })
            .collect();
        uv.sort_by(|a, b| a.0.total_cmp(&b.0));
        let n = uv.len();
        if n < 20 {
            continue;
        }
        let open_n = (n / 3).max(5);
        let tip_start = n - (n / 5).max(5);
        let std_v = |slice: &[(f64, f64)]| -> f64 {
            let mean = slice.iter().map(|p| p.1).sum::<f64>() / slice.len() as f64;
            let var = slice.iter().map(|p| (p.1 - mean).powi(2)).sum::<f64>() / slice.len() as f64;
            var.sqrt()
        };
        let open_spread = std_v(&uv[..open_n]);
        let tip_spread = std_v(&uv[tip_start..]);
        let ratio = open_spread / (tip_spread + 1.0);
        if ratio > best_ratio {
            best_ratio = ratio;
            best_dir = dir;
        }
    }
    best_dir
}

/// Analyze a single printed chevron ROI image.
pub fn analyze_pa_single(
    pa: f64,
    path: &str,
    img: &RgbImage,
    apex_dir: ApexDir,
    mut overlay: Option<&mut RgbImage>,
) -> PaCandidateMetrics {
    let fail = |reason: String, snr: f64| PaCandidateMetrics {
        pa,
        path: path.to_string(),
        valid: false,
        reason: Some(reason),
        apex_x: 0.0,
        apex_y: 0.0,
        corner_angle_deg: 0.0,
        steady_width_px: 0.0,
        outer_radius_px: 0.0,
        inner_radius_px: 0.0,
        bulge_index: 0.0,
        width_rmse: 0.0,
        gap_penalty: 0.0,
        contrast_snr: snr,
        score: f64::INFINITY,
        px_per_mm: None,
        decel_width_px: None,
        accel_width_px: None,
    };

    let w = img.width;
    let h = img.height;
    let blur_r = (w.min(h) / 10).max(16);
    let contrast = img.filament_contrast(blur_r);
    let (raw_mask, thr, snr) = contrast.otsu_mask(14.0);
    if snr < 10.0 {
        return fail(format!("low contrast snr={snr:.1}"), snr as f64);
    }
    let mask = raw_mask.clean();
    let min_area = ((w * h) / 2000).max(80);
    let blobs = mask.connected_components(min_area);
    let Some(chevron) = blobs.first() else {
        return fail("no chevron blob found".into(), snr as f64);
    };

    // Estimate background floor from non-mask pixels
    let mut bg_samples = Vec::new();
    let step = ((w * h) / 20_000).max(1);
    for idx in (0..w * h).step_by(step) {
        if mask.data[idx] == 0 {
            bg_samples.push(contrast.data[idx] as f64);
        }
    }
    let bg_floor = median(&mut bg_samples);

    let dir = if apex_dir == ApexDir::Auto {
        detect_apex_dir(&chevron.pixels, chevron.cx, chevron.cy)
    } else {
        apex_dir
    };
    let (bx, by) = dir.unit_vec();

    // Project chevron pixels into (u along bisector toward tip, v perpendicular),
    // retaining pixel contrast so per-slice ridge extraction locks onto the solid chevron legs
    // rather than faint wispy travel strings.
    let mut u_min = f64::INFINITY;
    let mut u_max = f64::NEG_INFINITY;
    let mut uv_pts = Vec::with_capacity(chevron.pixels.len());
    for &(px, py) in &chevron.pixels {
        let dx = px as f64 - chevron.cx;
        let dy = py as f64 - chevron.cy;
        let u = dx * bx + dy * by;
        let v = -dx * by + dy * bx;
        if u < u_min {
            u_min = u;
        }
        if u > u_max {
            u_max = u;
        }
        uv_pts.push((u, v, contrast.get(px, py).max(0.0) as f64));
    }
    let u_span = u_max - u_min;
    if u_span < 20.0 {
        return fail(format!("chevron too small (u_span={u_span:.1}px)"), snr as f64);
    }

    // Center v around the tip's median v so lateral translation does not bias the leg split
    let tip_u_cut = u_max - 0.15 * u_span;
    let mut tip_vs: Vec<f64> = uv_pts
        .iter()
        .filter(|&&(u, _, _)| u >= tip_u_cut)
        .map(|&(_, v, _)| v)
        .collect();
    let v_mid = if tip_vs.is_empty() {
        0.0
    } else {
        median(&mut tip_vs)
    };

    // Extract per-u-slice leg centerline ridges across [u_min + 0.25*span, u_max - 0.15*span],
    // excluding both outer anchor/travel strings on the left and the corner accel zone near u_max.
    let fit_u_lo = u_min + 0.25 * u_span;
    let fit_u_hi = u_max - 0.15 * u_span;
    let n_bins = 64usize;
    let bin_w = ((fit_u_hi - fit_u_lo) / n_bins as f64).max(1.0);
    let mut bins_pos: Vec<Vec<(f64, f64, f64)>> = vec![Vec::new(); n_bins];
    let mut bins_neg: Vec<Vec<(f64, f64, f64)>> = vec![Vec::new(); n_bins];

    for &(u, v, c) in &uv_pts {
        if u >= fit_u_lo && u < fit_u_hi {
            let b = (((u - fit_u_lo) / bin_w) as usize).min(n_bins - 1);
            let vc = v - v_mid;
            if vc > 2.0 {
                bins_pos[b].push((u, vc, c));
            } else if vc < -2.0 {
                bins_neg[b].push((u, vc, c));
            }
        }
    }

    // For each u-slice, group bright foreground pixels along `vc` into contiguous 1D spans
    // (separated by >6 px background gaps), pick the span with the highest integrated contrast
    // `sum(c)` (a solid 35-45 px leg beats a wispy 4 px travel string by ~12:1), and compute
    // that span's exact unbiased contrast-weighted centerline centroid.
    let extract_ridge = |bins: &[Vec<(f64, f64, f64)>]| -> Vec<(f64, f64)> {
        let mut out = Vec::new();
        for slice in bins {
            if slice.is_empty() {
                continue;
            }
            let max_c = slice.iter().map(|p| p.2).fold(0.0f64, f64::max);
            let c_cut = 0.45 * max_c;
            let mut pts: Vec<(f64, f64, f64)> = slice
                .iter()
                .copied()
                .filter(|p| p.2 >= c_cut)
                .collect();
            if pts.is_empty() {
                continue;
            }
            pts.sort_by(|a, b| a.1.total_cmp(&b.1));

            let gap_px = 6.0f64;
            let mut best_sum = -1.0f64;
            let mut best_center = (0.0f64, 0.0f64);

            let mut start = 0usize;
            while start < pts.len() {
                let mut end = start + 1;
                while end < pts.len() && (pts[end].1 - pts[end - 1].1) <= gap_px {
                    end += 1;
                }
                let mut sw = 0.0;
                let mut su = 0.0;
                let mut sv = 0.0;
                for &(u, vc, c) in &pts[start..end] {
                    sw += c;
                    su += c * u;
                    sv += c * vc;
                }
                if sw > best_sum {
                    best_sum = sw;
                    best_center = (su / sw, sv / sw);
                }
                start = end;
            }
            if best_sum > 0.0 {
                out.push(best_center);
            }
        }
        out
    };

    let leg_pos = extract_ridge(&bins_pos);
    let leg_neg = extract_ridge(&bins_neg);
    let inlier_tol = (u_span * 0.035).clamp(4.0, 12.0);

    let Some((m1, c1)) = fit_leg_ransac(&leg_pos, -2.5, -0.30, inlier_tol) else {
        return fail("failed to fit upper chevron leg".into(), snr as f64);
    };
    let Some((m2, c2)) = fit_leg_ransac(&leg_neg, 0.30, 2.5, inlier_tol) else {
        return fail("failed to fit lower chevron leg".into(), snr as f64);
    };
    let dm = m1 - m2;
    if dm.abs() < 0.25 {
        return fail(format!("degenerate leg slopes m1={m1:.3} m2={m2:.3}"), snr as f64);
    }

    // Ideal geometric intersection of the two straight leg centerlines
    let u_apex = (c2 - c1) / dm;
    let vc_apex = m1 * u_apex + c1;
    let v_apex = vc_apex + v_mid;

    let to_img = |u: f64, v: f64| -> (f64, f64) {
        (
            chevron.cx + u * bx - v * by,
            chevron.cy + u * by + v * bx,
        )
    };
    let (apex_x, apex_y) = to_img(u_apex, v_apex);

    // Unit direction vectors pointing from the ideal apex OUTWARD along each leg (decreasing u)
    let raw_d1 = (-1.0f64, -m1);
    let n1 = raw_d1.0.hypot(raw_d1.1);
    let d1_uv = (raw_d1.0 / n1, raw_d1.1 / n1);
    let raw_d2 = (-1.0f64, -m2);
    let n2 = raw_d2.0.hypot(raw_d2.1);
    let d2_uv = (raw_d2.0 / n2, raw_d2.1 / n2);

    // Convert leg directions into image coordinates
    let d1_img = (d1_uv.0 * bx - d1_uv.1 * by, d1_uv.0 * by + d1_uv.1 * bx);
    let d2_img = (d2_uv.0 * bx - d2_uv.1 * by, d2_uv.0 * by + d2_uv.1 * bx);

    let cos_theta = (d1_img.0 * d2_img.0 + d1_img.1 * d2_img.1).clamp(-1.0, 1.0);
    let theta = cos_theta.acos();
    let corner_angle_deg = theta.to_degrees();
    if !(35.0..=145.0).contains(&corner_angle_deg) {
        return fail(
            format!("unexpected corner angle {corner_angle_deg:.1} deg"),
            snr as f64,
        );
    }

    // Exact outward bisector pointing from interior through the apex tip
    let bis_raw = (-(d1_img.0 + d2_img.0), -(d1_img.1 + d2_img.1));
    let bis_norm = bis_raw.0.hypot(bis_raw.1).max(1e-9);
    let bis_x = bis_raw.0 / bis_norm;
    let bis_y = bis_raw.1 / bis_norm;

    // Usable leg length along each leg from apex toward the open end
    let leg_len = (u_apex - u_min) / (-d1_uv.0).max(0.3).min((-d2_uv.0).max(0.3));
    let leg_len = leg_len.max(20.0);

    // Pass 1: measure steady-state nominal line width and steady contrast on the well-lit
    // straight legs past the corner accel zone (~3..6 mm) without drifting into dark vignette corners.
    let rough_half_span = (u_span * 0.25).clamp(16.0, 60.0);
    let mut steady_widths = Vec::new();
    let mut steady_peaks = Vec::new();
    let ds = 2.0f64;
    let s_eff_len = leg_len.min(0.32 * (w.min(h) as f64));
    let s_steady_lo = 0.38 * s_eff_len;
    let s_steady_hi = 0.78 * s_eff_len;

    for &(dx, dy) in &[d1_img, d2_img] {
        let (nx, ny) = (-dy, dx);
        let mut s = s_steady_lo;
        while s <= s_steady_hi {
            let px = apex_x + s * dx;
            let py = apex_y + s * dy;
            if let Some((w_px, peak)) =
                measure_cross_section(&contrast, px, py, nx, ny, rough_half_span, bg_floor)
            {
                if w_px > 2.0 && peak > thr as f64 * 0.7 {
                    steady_widths.push(w_px);
                    steady_peaks.push(peak);
                }
            }
            s += ds;
        }
    }
    if steady_widths.len() < 6 {
        return fail("too few valid steady-state leg cross-sections".into(), snr as f64);
    }
    let w_nom = median(&mut steady_widths);
    let c_nom = median(&mut steady_peaks);
    if w_nom < 3.0 || c_nom <= bg_floor + 8.0 {
        return fail(
            format!("invalid steady leg width={w_nom:.1}px c_nom={c_nom:.1}"),
            snr as f64,
        );
    }

    // Pass 2: measure near-corner leg width uniformity (0.9 * w_nom .. 3.5 * w_nom)
    let fine_half_span = (2.4 * w_nom).max(12.0);
    let mut near_sq_err = 0.0f64;
    let mut near_cnt = 0usize;
    let mut near_starve = 0usize;
    let s_near_lo = 0.9 * w_nom;
    let s_near_hi = (3.5 * w_nom).min(0.45 * leg_len);
    for &(dx, dy) in &[d1_img, d2_img] {
        let (nx, ny) = (-dy, dx);
        let mut s = s_near_lo;
        while s <= s_near_hi {
            let px = apex_x + s * dx;
            let py = apex_y + s * dy;
            if let Some((w_px, peak)) =
                measure_cross_section(&contrast, px, py, nx, ny, fine_half_span, bg_floor)
            {
                let rel_peak = (peak - bg_floor) / (c_nom - bg_floor).max(1.0);
                if rel_peak < 0.35 {
                    near_starve += 1;
                }
                let rel = (w_px - w_nom) / w_nom;
                near_sq_err += rel * rel;
                near_cnt += 1;
            }
            s += (w_nom * 0.15).max(1.0);
        }
    }
    let width_rmse = if near_cnt > 0 {
        (near_sq_err / near_cnt as f64).sqrt()
    } else {
        0.0
    };

    // Pass 3: measure exact radial profile through the geometric apex along the outward bisector.
    // Ideal round-nozzle geometry for a corner of interior angle `theta` and line width `w_nom`:
    //   r_outer_ideal = +0.5 * w_nom                  (semicircular nozzle cap at apex)
    //   r_inner_ideal = -0.5 * w_nom / sin(theta / 2) (inner miter of two meeting edges)
    //   t_ideal       = r_outer_ideal - r_inner_ideal
    let sin_half = (0.5 * theta).sin().max(0.25);
    let r_outer_ideal = 0.5 * w_nom;
    let r_inner_ideal = -0.5 * w_nom / sin_half;
    let t_ideal = r_outer_ideal - r_inner_ideal;

    let r_lo = -2.2 * w_nom / sin_half;
    let r_hi = 2.6 * w_nom;
    let dr = 0.25f64;
    let n_r = ((r_hi - r_lo) / dr).round() as usize;
    let mut r_vals = Vec::with_capacity(n_r + 1);
    let mut apex_peak = 0.0f64;
    let mut r_at_peak = 0.0f64;
    for i in 0..=n_r {
        let r = r_lo + i as f64 * dr;
        let v = contrast.sample(apex_x + r * bis_x, apex_y + r * bis_y);
        if r >= r_inner_ideal * 1.2 && r <= r_outer_ideal * 1.8 && v > apex_peak {
            apex_peak = v;
            r_at_peak = r;
        }
        r_vals.push((r, v));
    }

    let rel_apex_peak = ((apex_peak - bg_floor) / (c_nom - bg_floor).max(1.0)).clamp(0.0, 1.5);
    // Use local apex FWHM when the apex sits brighter in the coaxial LED center, while
    // keeping `c_nom` as a floor so starved/gapped over-PA corners still shrink/open cleanly.
    let half_thr = bg_floor + 0.50 * (apex_peak.max(c_nom) - bg_floor);

    // Find outer and inner half-max edges by walking OUTWARD and INWARD from the
    // actual filament apex ridge (`peak_idx`), so isolated bare-PEI glare clusters
    // further out along the bisector can never hijack `r_outer`.
    let peak_idx = ((r_at_peak - r_lo) / dr)
        .round()
        .clamp(0.0, (r_vals.len() - 1) as f64) as usize;

    let mut r_outer = r_inner_ideal;
    let mut found_outer = false;
    for i in peak_idx..(r_vals.len().saturating_sub(1)) {
        if r_vals[i].1 >= half_thr && r_vals[i + 1].1 < half_thr {
            let denom = (r_vals[i].1 - r_vals[i + 1].1).max(1e-6);
            let frac = (r_vals[i].1 - half_thr) / denom;
            r_outer = r_vals[i].0 + frac * dr;
            found_outer = true;
            break;
        }
    }

    let mut r_inner = r_inner_ideal;
    let mut found_inner = false;
    for i in (1..=peak_idx).rev() {
        if r_vals[i - 1].1 < half_thr && r_vals[i].1 >= half_thr {
            let denom = (r_vals[i].1 - r_vals[i - 1].1).max(1e-6);
            let frac = (half_thr - r_vals[i - 1].1) / denom;
            r_inner = r_vals[i - 1].0 + frac * dr;
            found_inner = true;
            break;
        }
    }

    // Gap / starvation penalty if apex breaks open (severe over-PA)
    let mut gap_penalty = if rel_apex_peak < 0.55 {
        ((0.55 - rel_apex_peak) / 0.55).clamp(0.0, 1.0)
    } else {
        0.0
    };
    if near_cnt > 0 {
        gap_penalty += 0.5 * (near_starve as f64 / near_cnt as f64);
    }

    let (outer_err, thick_err) = if found_outer && found_inner && rel_apex_peak >= 0.40 {
        let t_meas = (r_outer - r_inner).max(0.0);
        (
            (r_outer - r_outer_ideal) / w_nom,
            (t_meas - t_ideal) / w_nom,
        )
    } else {
        // Complete corner gap => strongly negative bulge index (severe over-PA)
        gap_penalty = gap_penalty.max(0.8);
        (-1.0, -1.0)
    };

    // Signed bulge index: positive for under-PA (bulging corner), ~0 at optimal PA, negative for over-PA.
    // Weight `thick_err` (r_outer - r_inner, invariant to small apex_x fit jitter) above `outer_err`.
    let bulge_index = 0.40 * outer_err + 0.60 * thick_err;
    let score = (bulge_index * bulge_index + 0.55 * width_rmse * width_rmse).sqrt()
        + 2.0 * gap_penalty;

    // Optional visual diagnostic overlay
    if let Some(ov) = overlay.as_mut() {
        let draw_leg = |ov: &mut RgbImage, d: (f64, f64), col: [u8; 3]| {
            let x1 = (apex_x + leg_len * 0.85 * d.0).round() as i32;
            let y1 = (apex_y + leg_len * 0.85 * d.1).round() as i32;
            ov.draw_line(apex_x.round() as i32, apex_y.round() as i32, x1, y1, col);
        };
        draw_leg(ov, d1_img, [0, 255, 80]);
        draw_leg(ov, d2_img, [0, 255, 80]);
        ov.draw_cross(apex_x.round() as i32, apex_y.round() as i32, 10, [0, 220, 255]);
        let ox = (apex_x + r_outer * bis_x).round() as i32;
        let oy = (apex_y + r_outer * bis_y).round() as i32;
        ov.draw_cross(ox, oy, 7, [255, 80, 40]);
    }

    PaCandidateMetrics {
        pa,
        path: path.to_string(),
        valid: true,
        reason: None,
        apex_x,
        apex_y,
        corner_angle_deg,
        steady_width_px: w_nom,
        outer_radius_px: r_outer,
        inner_radius_px: r_inner,
        bulge_index,
        width_rmse,
        gap_penalty,
        contrast_snr: snr as f64,
        score,
        px_per_mm: None,
        decel_width_px: None,
        accel_width_px: None,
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
    slice.iter().sum::<f64>() / slice.len() as f64
}

/// Measure smooth, cliff-free effective width of a filament cross-section relative to a shared
/// column peak reference `peak_ref` (so a gap smoothly reads 0.0 px while solid beads read exact width).
fn measure_strip_eff_width(
    prof: &[f64],
    dt: f64,
    bg_floor: f64,
    peak_ref: f64,
) -> (f64, f64, f64, f64) {
    let n = prof.len();
    if n < 5 {
        return (0.0, 0.0, 0.0, 0.0);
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
        return (0.0, peak_v, 0.0, 0.0);
    }

    // Walk outward from peak_i to contiguous lobe bounds above `cut`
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
    let half_span = 0.5 * (n - 1) as f64 * dt;
    let l_off = -half_span + l_idx as f64 * dt;
    let r_off = -half_span + r_idx as f64 * dt;
    (sum * dt, peak_v, l_off, r_off)
}

/// Analyze a single closely-nested speed-change hairpin pair (`+X` forward & `-X` return at the
/// same PA value, spaced `pair_spacing_mm` apart, with fast segment length `fast_len_mm`).
///
/// Computing the matched double-difference `(w_top - w_bot)_L + (w_bot - w_top)_R` between the
/// two counter-propagating lines mathematically cancels horizontal & vertical LED illumination
/// gradients, bed tilt, flow-ratio bias, and filament translucency while achieving 2x PA sensitivity.
pub fn analyze_pa_nested_single(
    pa: f64,
    path: &str,
    img: &RgbImage,
    pair_spacing_mm: f64,
    fast_len_mm: f64,
    flip_y: bool,
    mut overlay: Option<&mut RgbImage>,
) -> PaCandidateMetrics {
    let fail = |reason: String, snr: f64| PaCandidateMetrics {
        pa,
        path: path.to_string(),
        valid: false,
        reason: Some(reason),
        apex_x: 0.0,
        apex_y: 0.0,
        corner_angle_deg: 0.0,
        steady_width_px: 0.0,
        outer_radius_px: 0.0,
        inner_radius_px: 0.0,
        bulge_index: 0.0,
        width_rmse: 0.0,
        gap_penalty: 0.0,
        contrast_snr: snr,
        score: f64::INFINITY,
        px_per_mm: None,
        decel_width_px: None,
        accel_width_px: None,
    };

    let w = img.width;
    let h = img.height;
    if w < 64 || h < 64 || pair_spacing_mm <= 0.2 || fast_len_mm <= 1.0 {
        return fail("invalid image size or nested pattern parameters".into(), 0.0);
    }
    let blur_r = (w.min(h) / 10).max(16);
    let contrast = img.filament_contrast(blur_r);
    let (_mask, _thr, snr) = contrast.otsu_mask(14.0);
    if snr < 10.0 {
        return fail(format!("low contrast snr={snr:.1}"), snr as f64);
    }

    // 1. Locate the two parallel horizontal hairpin lines in the central vertical band
    let x_proj_lo = (0.28 * w as f64).round() as usize;
    let x_proj_hi = (0.72 * w as f64).round() as usize;
    let y_band_lo = (0.34 * h as f64).round() as usize;
    let y_band_hi = (0.66 * h as f64).round() as usize;

    let mut row_prof = vec![0.0f64; h];
    for y in y_band_lo..y_band_hi {
        let mut s = 0.0f64;
        for x in x_proj_lo..x_proj_hi {
            s += contrast.get(x, y) as f64;
        }
        row_prof[y] = s / (x_proj_hi - x_proj_lo).max(1) as f64;
    }

    // Smooth vertical projection lightly (r=3) before peak picking
    let mut smooth = vec![0.0f64; h];
    let sr = 3isize;
    for y in y_band_lo..y_band_hi {
        let mut s = 0.0;
        let mut cnt = 0;
        for dy in -sr..=sr {
            let yy = y as isize + dy;
            if yy >= y_band_lo as isize && yy < y_band_hi as isize {
                s += row_prof[yy as usize];
                cnt += 1;
            }
        }
        smooth[y] = s / cnt.max(1) as f64;
    }

    // Collect local maxima with greedy NMS separated by at least 0.05 * h
    let min_sep = (0.05 * h as f64).max(10.0);
    let max_sep = (0.24 * h as f64).max(min_sep + 8.0);
    let mut raw_peaks = Vec::new();
    for y in (y_band_lo + 2)..(y_band_hi.saturating_sub(2)) {
        if smooth[y] >= smooth[y - 1] && smooth[y] >= smooth[y + 1] && smooth[y] > 4.0 {
            raw_peaks.push((smooth[y], y as f64));
        }
    }
    raw_peaks.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut peaks: Vec<(f64, f64)> = Vec::new();
    for (v, y) in raw_peaks {
        if peaks.iter().all(|&(_, py)| (py - y).abs() >= min_sep) {
            peaks.push((v, y));
            if peaks.len() >= 6 {
                break;
            }
        }
    }

    let y_mid_img = 0.5 * h as f64;
    let mut best_pair: Option<(f64, f64, f64)> = None;
    let mut best_pair_score = -1.0f64;
    for i in 0..peaks.len() {
        for j in (i + 1)..peaks.len() {
            let (v1, y1) = peaks[i];
            let (v2, y2) = peaks[j];
            let sep = (y1 - y2).abs();
            if sep < min_sep || sep > max_sep {
                continue;
            }
            let mid = 0.5 * (y1 + y2);
            if (mid - y_mid_img).abs() > 0.12 * h as f64 {
                continue;
            }
            let ratio = v1.min(v2) / v1.max(v2).max(1e-6);
            if ratio < 0.25 {
                continue;
            }
            let score = (v1 + v2) * (1.0 - 2.0 * (mid - y_mid_img).abs() / h as f64);
            if score > best_pair_score {
                best_pair_score = score;
                let (yt, yb) = if y1 < y2 { (y1, y2) } else { (y2, y1) };
                best_pair = Some((yt, yb, 0.5 * (v1 + v2)));
            }
        }
    }
    let Some((y_top0, y_bot0, approx_peak)) = best_pair else {
        return fail("could not locate paired nested PA hairpin lines".into(), snr as f64);
    };
    let sep0 = y_bot0 - y_top0;

    // 2. Fit exact parallel tilted centerlines y_top(x), y_bot(x) across well-lit center band
    let x_mid_img = 0.5 * w as f64;
    let fit_dx = ((w as f64) / 100.0).max(2.0);
    let search_r = (0.35 * sep0).max(6.0);
    let mut top_pts = Vec::new();
    let mut bot_pts = Vec::new();
    let mut x = 0.26 * w as f64;
    while x <= 0.74 * w as f64 {
        let xi = x.round() as usize;
        for (y0, dst) in [(y_top0, &mut top_pts), (y_bot0, &mut bot_pts)] {
            let y_lo = (y0 - search_r).round().max(0.0) as usize;
            let y_hi = (y0 + search_r).round().min((h - 1) as f64) as usize;
            let mut pk_y = y_lo;
            let mut pk_v = -1.0f64;
            for yy in y_lo..=y_hi {
                let v = contrast.get(xi, yy) as f64;
                if v > pk_v {
                    pk_v = v;
                    pk_y = yy;
                }
            }
            if pk_v > approx_peak * 0.40 {
                let c_lo = pk_y.saturating_sub((0.18 * sep0).round().max(3.0) as usize);
                let c_hi = (pk_y + (0.18 * sep0).round().max(3.0) as usize).min(h - 1);
                let mut sw = 0.0;
                let mut sy = 0.0;
                let thr_c = pk_v * 0.45;
                for yy in c_lo..=c_hi {
                    let v = contrast.get(xi, yy) as f64;
                    if v >= thr_c {
                        sw += v;
                        sy += v * yy as f64;
                    }
                }
                if sw > 0.0 {
                    dst.push((x - x_mid_img, sy / sw));
                }
            }
        }
        x += fit_dx;
    }

    let (m_top, c_top) = fit_line_irls(&top_pts)
        .filter(|&(m, _)| m.abs() < 0.15)
        .unwrap_or((0.0, y_top0));
    let (m_bot, c_bot) = fit_line_irls(&bot_pts)
        .filter(|&(m, _)| m.abs() < 0.15)
        .unwrap_or((0.0, y_bot0));
    let slope = 0.5 * (m_top + m_bot);
    let sep_px = (c_bot - c_top) / (1.0 + slope * slope).sqrt();
    if sep_px < min_sep * 0.8 {
        return fail(format!("collapsed hairpin line spacing ({sep_px:.1}px)"), snr as f64);
    }
    let px_per_mm = sep_px / pair_spacing_mm;
    let y_top_at = |x_px: f64| c_top + slope * (x_px - x_mid_img);
    let y_bot_at = |x_px: f64| c_bot + slope * (x_px - x_mid_img);

    // 3. Background floor from the dark gap midway between the two hairpin lines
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

    // 4. First pass on central steady fast zone to establish reference center peak `p_center`
    let half_fast = 0.5 * fast_len_mm;
    let half_span = (0.42 * sep_px).max(8.0);
    let n_prof = ((half_span * 2.0).round() as usize).max(16);
    let dt = (2.0 * half_span) / n_prof as f64;
    let col_dx = (px_per_mm / 24.0).clamp(1.0, 2.5);

    let sample_strip = |x_px: f64, y_c: f64, out: &mut Vec<f64>| {
        out.clear();
        for k in 0..=n_prof {
            let t = -half_span + k as f64 * dt;
            out.push(contrast.sample(x_px, y_c + t));
        }
    };

    let mut prof_t = Vec::with_capacity(n_prof + 1);
    let mut prof_b = Vec::with_capacity(n_prof + 1);
    let mut center_peaks = Vec::new();
    let c_lo_mm = -0.40 * half_fast;
    let c_hi_mm = 0.40 * half_fast;
    let mut x_px = (x_mid_img + c_lo_mm * px_per_mm).max(8.0);
    let x_c_end = (x_mid_img + c_hi_mm * px_per_mm).min((w - 9) as f64);
    while x_px <= x_c_end {
        sample_strip(x_px, y_top_at(x_px), &mut prof_t);
        sample_strip(x_px, y_bot_at(x_px), &mut prof_b);
        let lo_c = prof_t.len() / 5;
        let hi_c = (4 * prof_t.len()) / 5;
        let pt = prof_t[lo_c..=hi_c].iter().copied().fold(0.0f64, f64::max);
        let pb = prof_b[lo_c..=hi_c].iter().copied().fold(0.0f64, f64::max);
        center_peaks.push(pt.max(pb));
        x_px += col_dx;
    }
    let p_center = median(&mut center_peaks);
    if p_center <= bg_floor + 10.0 {
        return fail(
            format!("weak nested hairpin center contrast ({p_center:.1})"),
            snr as f64,
        );
    }

    // 5. Measure twin-normalized effective width across C_steady, L_win, and R_win
    let l_lo_mm = -(half_fast + 2.8);
    let l_hi_mm = -(half_fast - 2.2);
    let r_lo_mm = half_fast - 2.2;
    let r_hi_mm = half_fast + 2.8;
    let sign = if flip_y { -1.0 } else { 1.0 };

    let mut steady_widths = Vec::new();
    let mut l_diffs = Vec::new();
    let mut r_diffs = Vec::new();
    let mut decel_ws = Vec::new();
    let mut accel_ws = Vec::new();
    let mut trans_sq = 0.0f64;
    let mut trans_cnt = 0usize;
    let mut gap_cnt = 0usize;

    // Collect width samples for overlay drawing
    let mut ov_edges: Vec<(i32, i32, i32, bool)> = Vec::new();

    let scan_lo_px = (x_mid_img + l_lo_mm * px_per_mm).max(8.0);
    let scan_hi_px = (x_mid_img + r_hi_mm * px_per_mm).min((w - 9) as f64);

    // First compute steady center width
    x_px = (x_mid_img + c_lo_mm * px_per_mm).max(8.0);
    while x_px <= x_c_end {
        sample_strip(x_px, y_top_at(x_px), &mut prof_t);
        sample_strip(x_px, y_bot_at(x_px), &mut prof_b);
        let lo_c = prof_t.len() / 5;
        let hi_c = (4 * prof_t.len()) / 5;
        let pt = prof_t[lo_c..=hi_c].iter().copied().fold(0.0f64, f64::max);
        let pb = prof_b[lo_c..=hi_c].iter().copied().fold(0.0f64, f64::max);
        let p_ref = pt.max(pb).max(0.30 * p_center);
        let (wt, _, _, _) = measure_strip_eff_width(&prof_t, dt, bg_floor, p_ref);
        let (wb, _, _, _) = measure_strip_eff_width(&prof_b, dt, bg_floor, p_ref);
        if wt > 2.0 {
            steady_widths.push(wt);
        }
        if wb > 2.0 {
            steady_widths.push(wb);
        }
        x_px += col_dx;
    }
    if steady_widths.len() < 8 {
        return fail("too few valid steady-state hairpin samples".into(), snr as f64);
    }
    let w_steady = median(&mut steady_widths);
    if w_steady < 3.0 {
        return fail(format!("invalid steady line width ({w_steady:.1}px)"), snr as f64);
    }

    // Scan left and right transition windows
    x_px = scan_lo_px;
    while x_px <= scan_hi_px {
        let x_mm = (x_px - x_mid_img) / px_per_mm;
        let in_l = x_mm >= l_lo_mm && x_mm <= l_hi_mm;
        let in_r = x_mm >= r_lo_mm && x_mm <= r_hi_mm;
        if in_l || in_r {
            let yt = y_top_at(x_px);
            let yb = y_bot_at(x_px);
            sample_strip(x_px, yt, &mut prof_t);
            sample_strip(x_px, yb, &mut prof_b);
            let lo_c = prof_t.len() / 5;
            let hi_c = (4 * prof_t.len()) / 5;
            let pt = prof_t[lo_c..=hi_c].iter().copied().fold(0.0f64, f64::max);
            let pb = prof_b[lo_c..=hi_c].iter().copied().fold(0.0f64, f64::max);
            let p_ref = pt.max(pb).max(bg_floor + 14.0).max(0.12 * p_center);
            let (wt, _, lt, rt) = measure_strip_eff_width(&prof_t, dt, bg_floor, p_ref);
            let (wb, _, lb, rb) = measure_strip_eff_width(&prof_b, dt, bg_floor, p_ref);

            let (w_dec, w_acc) = if (in_l && !flip_y) || (in_r && flip_y) {
                (wt, wb)
            } else {
                (wb, wt)
            };
            decel_ws.push(w_dec);
            accel_ws.push(w_acc);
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

            if overlay.is_some() {
                let xi = x_px.round() as i32;
                let top_is_decel = (in_l && !flip_y) || (in_r && flip_y);
                if wt > 1.0 {
                    ov_edges.push((xi, (yt + lt).round() as i32, (yt + rt).round() as i32, top_is_decel));
                }
                if wb > 1.0 {
                    ov_edges.push((xi, (yb + lb).round() as i32, (yb + rb).round() as i32, !top_is_decel));
                }
            }
        }
        x_px += col_dx;
    }

    if l_diffs.len() < 8 || r_diffs.len() < 8 {
        return fail("insufficient transition window samples".into(), snr as f64);
    }
    let d_l = trimmed_mean(&mut l_diffs, 0.10);
    let d_r = trimmed_mean(&mut r_diffs, 0.10);
    let bulge_index = 0.5 * (d_l + d_r) / w_steady;
    let width_rmse = (trans_sq / trans_cnt.max(1) as f64).sqrt();
    let gap_penalty = gap_cnt as f64 / trans_cnt.max(1) as f64;
    let decel_mean = trimmed_mean(&mut decel_ws, 0.10);
    let accel_mean = trimmed_mean(&mut accel_ws, 0.10);
    let score = (bulge_index * bulge_index + 0.55 * width_rmse * width_rmse).sqrt()
        + 1.5 * gap_penalty;

    // Optional rich visual diagnostic overlay
    if let Some(ov) = overlay.as_mut() {
        let x0 = scan_lo_px.round() as i32;
        let x1 = scan_hi_px.round() as i32;
        // Green fitted hairpin centerlines
        ov.draw_line(x0, y_top_at(x0 as f64).round() as i32, x1, y_top_at(x1 as f64).round() as i32, [0, 255, 80]);
        ov.draw_line(x0, y_bot_at(x0 as f64).round() as i32, x1, y_bot_at(x1 as f64).round() as i32, [0, 255, 80]);
        // Window boundary boxes (cyan) for L_win and R_win
        let y_box_lo = (c_top - 0.55 * sep_px).round().max(0.0) as i32;
        let y_box_hi = (c_bot + 0.55 * sep_px).round().min((h - 1) as f64) as i32;
        for (a_mm, b_mm) in [(l_lo_mm, l_hi_mm), (r_lo_mm, r_hi_mm)] {
            let xa = (x_mid_img + a_mm * px_per_mm).round().clamp(0.0, (w - 1) as f64) as i32;
            let xb = (x_mid_img + b_mm * px_per_mm).round().clamp(0.0, (w - 1) as f64) as i32;
            ov.draw_rect(xa, y_box_lo, xb, y_box_hi, [0, 220, 255]);
        }
        // Detected bead edges: orange = DECEL side, magenta = ACCEL side
        for (xi, y_lo, y_hi, is_decel) in ov_edges {
            let col = if is_decel { [255, 140, 0] } else { [220, 60, 255] };
            if xi >= 0 && (xi as usize) < w {
                if y_lo >= 0 && (y_lo as usize) < h {
                    ov.set(xi as usize, y_lo as usize, col);
                }
                if y_hi >= 0 && (y_hi as usize) < h {
                    ov.set(xi as usize, y_hi as usize, col);
                }
            }
        }
    }

    PaCandidateMetrics {
        pa,
        path: path.to_string(),
        valid: true,
        reason: None,
        apex_x: x_mid_img,
        apex_y: 0.5 * (c_top + c_bot),
        corner_angle_deg: slope.atan().to_degrees(),
        steady_width_px: w_steady,
        outer_radius_px: decel_mean,
        inner_radius_px: accel_mean,
        bulge_index,
        width_rmse,
        gap_penalty,
        contrast_snr: snr as f64,
        score,
        px_per_mm: Some(px_per_mm),
        decel_width_px: Some(decel_mean),
        accel_width_px: Some(accel_mean),
    }
}

/// Fit a quadratic `y = a*x^2 + b*x + c` to `pts` and return its vertex if convex (`a > 0`).
fn parabolic_min(pts: &[(f64, f64)]) -> Option<f64> {
    if pts.len() < 3 {
        return None;
    }
    let mut s0 = 0.0;
    let mut s1 = 0.0;
    let mut s2 = 0.0;
    let mut s3 = 0.0;
    let mut s4 = 0.0;
    let mut sy = 0.0;
    let mut sxy = 0.0;
    let mut sx2y = 0.0;
    // Center x for numerical stability
    let x0 = pts.iter().map(|p| p.0).sum::<f64>() / pts.len() as f64;
    for &(px, y) in pts {
        let x = px - x0;
        let x2 = x * x;
        s0 += 1.0;
        s1 += x;
        s2 += x2;
        s3 += x2 * x;
        s4 += x2 * x2;
        sy += y;
        sxy += x * y;
        sx2y += x2 * y;
    }
    // 3x3 normal matrix solve for [c, b, a]
    let m = [[s0, s1, s2], [s1, s2, s3], [s2, s3, s4]];
    let rhs = [sy, sxy, sx2y];
    let det3 = |a: [[f64; 3]; 3]| -> f64 {
        a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
            - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
            + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0])
    };
    let d = det3(m);
    if d.abs() < 1e-18 {
        return None;
    }
    let mut mb = m;
    for i in 0..3 {
        mb[i][1] = rhs[i];
    }
    let mut ma = m;
    for i in 0..3 {
        ma[i][2] = rhs[i];
    }
    let b = det3(mb) / d;
    let a = det3(ma) / d;
    if a <= 1e-9 {
        return None;
    }
    Some(x0 - b / (2.0 * a))
}

fn pearson_r(xs: &[f64], ys: &[f64]) -> f64 {
    let n = xs.len().min(ys.len());
    if n < 2 {
        return 0.0;
    }
    let mx = xs.iter().sum::<f64>() / n as f64;
    let my = ys.iter().sum::<f64>() / n as f64;
    let mut num = 0.0;
    let mut dx2 = 0.0;
    let mut dy2 = 0.0;
    for (&x, &y) in xs.iter().zip(ys.iter()) {
        let dx = x - mx;
        let dy = y - my;
        num += dx * dy;
        dx2 += dx * dx;
        dy2 += dy * dy;
    }
    let den = (dx2 * dy2).sqrt();
    if den < 1e-12 {
        0.0
    } else {
        (num / den).clamp(-1.0, 1.0)
    }
}

/// Aggregate a full PA calibration chevron sweep into a single sub-step PA estimate & confidence.
pub fn analyze_pa_sweep(mut candidates: Vec<PaCandidateMetrics>) -> PaSweepResult {
    candidates.sort_by(|a, b| a.pa.total_cmp(&b.pa));
    let valid: Vec<&PaCandidateMetrics> = candidates.iter().filter(|c| c.valid).collect();
    if valid.len() < 3 {
        return PaSweepResult {
            ok: false,
            reason: Some(format!(
                "need at least 3 valid chevron frames (got {})",
                valid.len()
            )),
            best_pa: 0.0,
            zero_crossing_pa: None,
            min_score_pa: None,
            confidence: 0.0,
            bulge_correlation: 0.0,
            candidates,
        };
    }

    let pa_min = valid.first().unwrap().pa;
    let pa_max = valid.last().unwrap().pa;
    let pa_span = (pa_max - pa_min).max(1e-6);

    // 1. Check monotonicity of signed bulge_index vs PA (expect negative slope: bulge drops as PA rises)
    let xs: Vec<f64> = valid.iter().map(|c| c.pa).collect();
    let bs: Vec<f64> = valid.iter().map(|c| c.bulge_index).collect();
    let corr = pearson_r(&xs, &bs);

    // 2. Find zero-crossing of bulge_index via local bracket interpolation or global linear regression
    let mut zero_pa = None;
    // Prefer direct sign-change bracket near minimum score
    let best_disc_idx = valid
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| a.score.total_cmp(&b.score))
        .map(|(i, _)| i)
        .unwrap();

    for w in valid.windows(2) {
        if w[0].bulge_index >= 0.0 && w[1].bulge_index <= 0.0 {
            let db = w[0].bulge_index - w[1].bulge_index;
            if db > 1e-6 {
                let t = w[0].bulge_index / db;
                zero_pa = Some(w[0].pa + t * (w[1].pa - w[0].pa));
                break;
            }
        }
    }
    if zero_pa.is_none() && corr < -0.5 {
        // Fallback: linear fit of bulge_index(pa) = m*pa + c -> -c/m
        let pts: Vec<(f64, f64)> = valid.iter().map(|c| (c.pa, c.bulge_index)).collect();
        if let Some((m, c)) = fit_line_irls(&pts) {
            if m < -1e-6 {
                let z = -c / m;
                if z >= pa_min - 0.1 * pa_span && z <= pa_max + 0.1 * pa_span {
                    zero_pa = Some(z.clamp(pa_min, pa_max));
                }
            }
        }
    }

    // 3. Parabolic minimum of composite score around the best discrete candidate
    let lo_i = best_disc_idx.saturating_sub(2);
    let hi_i = (best_disc_idx + 2).min(valid.len() - 1);
    let local_pts: Vec<(f64, f64)> = valid[lo_i..=hi_i]
        .iter()
        .map(|c| (c.pa, c.score))
        .collect();
    let min_pa = parabolic_min(&local_pts)
        .filter(|&p| p >= pa_min && p <= pa_max)
        .or_else(|| Some(valid[best_disc_idx].pa));

    let best_pa = match (zero_pa, min_pa) {
        (Some(z), Some(m)) => 0.65 * z + 0.35 * m,
        (Some(z), None) => z,
        (None, Some(m)) => m,
        (None, None) => valid[best_disc_idx].pa,
    };

    // Confidence combines monotonicity (strong negative correlation), estimator agreement,
    // contrast SNR, and bowl depth.
    let mono_conf = ((-corr) - 0.4).clamp(0.0, 0.6) / 0.6;
    let agree_conf = match (zero_pa, min_pa) {
        (Some(z), Some(m)) => (1.0 - (z - m).abs() / (0.25 * pa_span)).clamp(0.0, 1.0),
        _ => 0.5,
    };
    let mean_snr = valid.iter().map(|c| c.contrast_snr).sum::<f64>() / valid.len() as f64;
    let snr_conf = (mean_snr / 40.0).clamp(0.0, 1.0);
    let best_score = valid[best_disc_idx].score;
    let edge_score = valid.first().unwrap().score.max(valid.last().unwrap().score);
    let bowl_conf = if edge_score > 1e-6 {
        ((edge_score - best_score) / edge_score).clamp(0.0, 1.0)
    } else {
        0.0
    };

    let confidence = (0.40 * mono_conf + 0.25 * agree_conf + 0.20 * bowl_conf + 0.15 * snr_conf)
        .clamp(0.0, 1.0);
    let ok = confidence >= 0.45 && corr < -0.5;
    let reason = if ok {
        None
    } else if corr >= -0.5 {
        Some(format!(
            "bulge curve not monotonic across PA sweep (corr={corr:.2})"
        ))
    } else {
        Some(format!("low confidence ({confidence:.2})"))
    };

    PaSweepResult {
        ok,
        reason,
        best_pa,
        zero_crossing_pa: zero_pa,
        min_score_pa: min_pa,
        confidence,
        bulge_correlation: corr,
        candidates,
    }
}
