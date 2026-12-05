use serde::Serialize;

use crate::img::RgbImage;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum FlowMode {
    Lines,
    Patch,
}

impl FlowMode {
    pub fn parse(s: &str) -> Result<Self, String> {
        match s.to_ascii_lowercase().as_str() {
            "lines" | "line" => Ok(Self::Lines),
            "patch" | "patches" | "solid" => Ok(Self::Patch),
            other => Err(format!("invalid flow mode '{other}' (use lines|patch)")),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum RasterAxis {
    Auto,
    Horizontal,
    Vertical,
}

impl RasterAxis {
    pub fn parse(s: &str) -> Result<Self, String> {
        match s.to_ascii_lowercase().as_str() {
            "auto" => Ok(Self::Auto),
            "x" | "h" | "horizontal" => Ok(Self::Horizontal),
            "y" | "v" | "vertical" => Ok(Self::Vertical),
            other => Err(format!("invalid axis '{other}' (use auto|horizontal|vertical)")),
        }
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct FlowCandidateMetrics {
    pub flow_ratio: f64,
    pub path: String,
    pub valid: bool,
    pub reason: Option<String>,
    pub px_per_mm: f64,
    pub measured_width_mm: Option<f64>,
    pub width_ratio: Option<f64>,
    pub gap_score: f64,
    pub ridge_score: f64,
    pub defect_score: f64,
    pub contrast_snr: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct FlowSweepResult {
    pub ok: bool,
    pub mode: FlowMode,
    pub reason: Option<String>,
    pub best_flow_ratio: f64,
    pub confidence: f64,
    pub r_squared: Option<f64>,
    pub candidates: Vec<FlowCandidateMetrics>,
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

/// Choose whether raster lines run horizontally (varying across Y) or vertically (varying across X)
/// by comparing energy of row-means vs column-means.
fn detect_axis(prof_x: &[f64], prof_y: &[f64]) -> RasterAxis {
    let var = |p: &[f64]| -> f64 {
        if p.is_empty() {
            return 0.0;
        }
        let m = p.iter().sum::<f64>() / p.len() as f64;
        p.iter().map(|v| (v - m).powi(2)).sum::<f64>() / p.len() as f64
    };
    // Vertical lines produce strong variation across X (column means);
    // Horizontal lines produce strong variation across Y (row means).
    if var(prof_x) >= var(prof_y) {
        RasterAxis::Vertical
    } else {
        RasterAxis::Horizontal
    }
}

/// Analyze a single frame of isolated parallel single lines printed at known `pitch_mm` and
/// commanded width `target_width_mm`. Self-calibrates `px_per_mm` directly from the line pitch!
pub fn analyze_flow_lines_single(
    flow_ratio: f64,
    path: &str,
    img: &RgbImage,
    pitch_mm: f64,
    target_width_mm: f64,
    axis: RasterAxis,
) -> FlowCandidateMetrics {
    let fail = |reason: String, snr: f64| FlowCandidateMetrics {
        flow_ratio,
        path: path.to_string(),
        valid: false,
        reason: Some(reason),
        px_per_mm: 0.0,
        measured_width_mm: None,
        width_ratio: None,
        gap_score: 0.0,
        ridge_score: 0.0,
        defect_score: f64::INFINITY,
        contrast_snr: snr,
    };

    let w = img.width;
    let h = img.height;
    let blur_r = (w.min(h) / 10).max(16);
    let contrast = img.filament_contrast(blur_r);

    // Central 50% ROI along the line length cleanly excludes line start/end seams and
    // serpentine U-turn loops (~sy +/- 7.5 mm at 48.5 px/mm sit outside y=300..900).
    let x0 = w / 4;
    let x1 = w - x0;
    let y0 = h / 4;
    let y1 = h - y0;

    let mut col_prof = vec![0.0f64; w];
    for x in 0..w {
        let mut s = 0.0;
        for y in y0..y1 {
            s += contrast.get(x, y) as f64;
        }
        col_prof[x] = s / (y1 - y0).max(1) as f64;
    }
    let mut row_prof = vec![0.0f64; h];
    for y in 0..h {
        let mut s = 0.0;
        for x in x0..x1 {
            s += contrast.get(x, y) as f64;
        }
        row_prof[y] = s / (x1 - x0).max(1) as f64;
    }

    let resolved = if axis == RasterAxis::Auto {
        detect_axis(&col_prof, &row_prof)
    } else {
        axis
    };
    let prof = match resolved {
        RasterAxis::Vertical | RasterAxis::Auto => &col_prof,
        RasterAxis::Horizontal => &row_prof,
    };

    // Estimate background floor (20th percentile) and signal peak (98th percentile)
    let mut sorted = prof.to_vec();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let bg = sorted[(sorted.len() as f64 * 0.20) as usize];
    let hi = sorted[((sorted.len() as f64 * 0.98) as usize).min(sorted.len() - 1)];
    let snr = (hi - bg).max(0.0);
    if snr < 10.0 {
        return fail(format!("low contrast snr={snr:.1}"), snr);
    }
    let thr = bg + 0.45 * snr;

    // Extract contiguous above-threshold line spans and sub-pixel FWHM widths + centers
    let mut centers = Vec::new();
    let mut widths = Vec::new();
    let n = prof.len();
    let mut i = 1usize;
    while i + 1 < n {
        if prof[i] >= thr {
            let start = i;
            let mut peak_v = prof[i];
            let mut peak_i = i;
            while i + 1 < n && prof[i] >= thr {
                if prof[i] > peak_v {
                    peak_v = prof[i];
                    peak_i = i;
                }
                i += 1;
            }
            let end = i;
            if start <= 2 || end + 2 >= n || end - start < 3 {
                continue;
            }
            let half = bg + 0.50 * (peak_v - bg);
            // Left sub-pixel crossing scanning outward from peak_i (guaranteed >= half)
            let mut l_pos = start as f64;
            for k in (1..=peak_i).rev() {
                if prof[k - 1] <= half && prof[k] >= half {
                    let den = (prof[k] - prof[k - 1]).max(1e-6);
                    l_pos = (k - 1) as f64 + (half - prof[k - 1]) / den;
                    break;
                }
            }
            // Right sub-pixel crossing scanning outward from peak_i (guaranteed >= half)
            let mut r_pos = end as f64;
            for k in peak_i..(n - 1) {
                if prof[k] >= half && prof[k + 1] <= half {
                    let den = (prof[k] - prof[k + 1]).max(1e-6);
                    r_pos = k as f64 + (prof[k] - half) / den;
                    break;
                }
            }
            let w_px = r_pos - l_pos;
            if w_px >= 2.0 {
                centers.push(0.5 * (l_pos + r_pos));
                widths.push(w_px);
            }
        } else {
            i += 1;
        }
    }

    if centers.len() < 2 {
        return fail(
            format!("need >= 2 isolated lines to self-calibrate pitch (found {})", centers.len()),
            snr,
        );
    }

    let mut pitches: Vec<f64> = centers.windows(2).map(|w| w[1] - w[0]).collect();
    let med_pitch_px = median(&mut pitches);
    if med_pitch_px < 4.0 {
        return fail("degenerate line pitch".into(), snr);
    }
    let px_per_mm = med_pitch_px / pitch_mm;
    let med_w_px = median(&mut widths);
    let w_mm = med_w_px / px_per_mm;
    let ratio = w_mm / target_width_mm;

    FlowCandidateMetrics {
        flow_ratio,
        path: path.to_string(),
        valid: true,
        reason: None,
        px_per_mm,
        measured_width_mm: Some(w_mm),
        width_ratio: Some(ratio),
        gap_score: (1.0 - ratio).max(0.0),
        ridge_score: (ratio - 1.0).max(0.0),
        defect_score: (ratio - 1.0).abs(),
        contrast_snr: snr,
    }
}

/// Analyze a single solid 2-layer raster flow patch at known `line_spacing_mm` and `px_per_mm`.
///
/// Measures two physical defects in the central patch interior:
/// - `gap_score`: periodic dark inter-line valley depth at spatial period `line_spacing_mm * px_per_mm`
///   (strong when under-extruded, vanishes as adjacent lines fuse).
/// - `ridge_score`: excess sharp bright ridge / transverse gradient roughness caused by squished
///   over-extruded material piling up along pass boundaries.
pub fn analyze_flow_patch_single(
    flow_ratio: f64,
    path: &str,
    img: &RgbImage,
    line_spacing_mm: f64,
    px_per_mm: f64,
    axis: RasterAxis,
) -> FlowCandidateMetrics {
    let w = img.width;
    let h = img.height;
    let luma = img.to_luma();
    let blur_r = (w.min(h) / 10).max(16);
    let flat_bg = luma.box_blur(blur_r);

    // Central 40% interior ROI (~12.8x9.6 mm at Z=12 mm, 50 px/mm) stays cleanly
    // inside a 15x12 mm solid patch even with +-1 mm camera centering tolerance.
    let x0 = (w * 3) / 10;
    let x1 = w - x0;
    let y0 = (h * 3) / 10;
    let y1 = h - y0;
    let roi_w = x1 - x0;
    let roi_h = y1 - y0;

    let mut col_prof = vec![0.0f64; roi_w];
    for x in 0..roi_w {
        let mut s = 0.0;
        for y in 0..roi_h {
            let v = luma.get(x0 + x, y0 + y) - flat_bg.get(x0 + x, y0 + y);
            s += v as f64;
        }
        col_prof[x] = s / roi_h.max(1) as f64;
    }
    let mut row_prof = vec![0.0f64; roi_h];
    for y in 0..roi_h {
        let mut s = 0.0;
        for x in 0..roi_w {
            let v = luma.get(x0 + x, y0 + y) - flat_bg.get(x0 + x, y0 + y);
            s += v as f64;
        }
        row_prof[y] = s / roi_w.max(1) as f64;
    }

    let resolved = if axis == RasterAxis::Auto {
        detect_axis(&col_prof, &row_prof)
    } else {
        axis
    };
    let prof = match resolved {
        RasterAxis::Vertical | RasterAxis::Auto => &col_prof,
        RasterAxis::Horizontal => &row_prof,
    };

    // 1. Periodic valley depth & harmonic power at the known raster spacing frequency
    let period_px = (line_spacing_mm * px_per_mm).max(4.0);
    let n = prof.len();
    let mut mean = prof.iter().sum::<f64>() / n.max(1) as f64;
    // Subtract mean
    let p0: Vec<f64> = prof.iter().map(|&v| v - mean).collect();

    // Negative excursions (dark gaps between adjacent passes)
    let mut neg_energy = 0.0;
    let mut pos_energy = 0.0;
    for &v in &p0 {
        if v < 0.0 {
            neg_energy += v * v;
        } else {
            pos_energy += v * v;
        }
    }
    let neg_rms = (neg_energy / n.max(1) as f64).sqrt();
    let pos_rms = (pos_energy / n.max(1) as f64).sqrt();

    // DFT magnitude at fundamental raster frequency f0 = 1/period_px (search +-8% around nominal)
    let mut best_harm = 0.0f64;
    for k_step in -4i32..=4 {
        let p = period_px * (1.0 + 0.02 * k_step as f64);
        let omega = 2.0 * std::f64::consts::PI / p;
        let mut re = 0.0;
        let mut im = 0.0;
        for (i, &v) in p0.iter().enumerate() {
            let a = omega * i as f64;
            re += v * a.cos();
            im += v * a.sin();
        }
        let amp = 2.0 * re.hypot(im) / n.max(1) as f64;
        if amp > best_harm {
            best_harm = amp;
        }
    }

    // Asymmetry separates under-extrusion (deep dark valleys: neg_rms > pos_rms)
    // from over-extrusion (sharp bright squished ridges: pos_rms > neg_rms + high 2D roughness).
    let mut grad2_sum = 0.0;
    let mut grad_cnt = 0usize;
    let mut luma_sum = 0.0;
    for y in (y0 + 1)..(y1 - 1) {
        for x in (x0 + 1)..(x1 - 1) {
            let v = luma.get(x, y) as f64;
            luma_sum += v;
            let gx = luma.get(x + 1, y) as f64 - luma.get(x - 1, y) as f64;
            let gy = luma.get(x, y + 1) as f64 - luma.get(x, y - 1) as f64;
            let d = match resolved {
                RasterAxis::Vertical | RasterAxis::Auto => gx.abs(),
                RasterAxis::Horizontal => gy.abs(),
            };
            grad2_sum += d * d;
            grad_cnt += 1;
        }
    }
    mean = luma_sum / grad_cnt.max(1) as f64;
    let norm = mean.max(40.0);
    let roughness = (grad2_sum / grad_cnt.max(1) as f64).sqrt() / norm;

    // Dark-valley gap score scales with periodic amplitude when valleys are darker than mean
    let valley_bias = (neg_rms / (pos_rms + 1e-6)).clamp(0.4, 2.5);
    let gap_score = (best_harm / norm) * valley_bias;
    // Bright-ridge over-extrusion score scales with positive peak energy + transverse roughness
    let ridge_bias = (pos_rms / (neg_rms + 1e-6)).clamp(0.4, 2.5);
    let ridge_score = (pos_rms / norm) * ridge_bias + 0.6 * roughness;
    let defect_score = gap_score + ridge_score;

    FlowCandidateMetrics {
        flow_ratio,
        path: path.to_string(),
        valid: true,
        reason: None,
        px_per_mm,
        measured_width_mm: None,
        width_ratio: None,
        gap_score,
        ridge_score,
        defect_score,
        contrast_snr: mean,
    }
}

fn parabolic_min(pts: &[(f64, f64)]) -> Option<f64> {
    if pts.len() < 3 {
        return None;
    }
    let x0 = pts.iter().map(|p| p.0).sum::<f64>() / pts.len() as f64;
    let (mut s0, mut s1, mut s2, mut s3, mut s4) = (0.0, 0.0, 0.0, 0.0, 0.0);
    let (mut sy, mut sxy, mut sx2y) = (0.0, 0.0, 0.0);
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
    let mut ma = m;
    for i in 0..3 {
        mb[i][1] = rhs[i];
        ma[i][2] = rhs[i];
    }
    let b = det3(mb) / d;
    let a = det3(ma) / d;
    if a <= 1e-9 {
        return None;
    }
    Some(x0 - b / (2.0 * a))
}

/// Aggregate a flow-ratio sweep (`FlowMode::Lines` or `FlowMode::Patch`) into a best flow ratio.
pub fn analyze_flow_sweep(mode: FlowMode, mut candidates: Vec<FlowCandidateMetrics>) -> FlowSweepResult {
    candidates.sort_by(|a, b| a.flow_ratio.total_cmp(&b.flow_ratio));
    let valid: Vec<&FlowCandidateMetrics> = candidates.iter().filter(|c| c.valid).collect();
    if valid.len() < 3 {
        return FlowSweepResult {
            ok: false,
            mode,
            reason: Some(format!("need at least 3 valid flow frames (got {})", valid.len())),
            best_flow_ratio: 1.0,
            confidence: 0.0,
            r_squared: None,
            candidates,
        };
    }

    let f_min = valid.first().unwrap().flow_ratio;
    let f_max = valid.last().unwrap().flow_ratio;

    match mode {
        FlowMode::Lines => {
            // Linear regression: width_ratio(m) = a + b * m -> solve width_ratio(m*) = 1.0
            let pts: Vec<(f64, f64)> = valid
                .iter()
                .filter_map(|c| c.width_ratio.map(|r| (c.flow_ratio, r)))
                .collect();
            let n = pts.len() as f64;
            let mx = pts.iter().map(|p| p.0).sum::<f64>() / n;
            let my = pts.iter().map(|p| p.1).sum::<f64>() / n;
            let mut sxx = 0.0;
            let mut sxy = 0.0;
            let mut syy = 0.0;
            for &(x, y) in &pts {
                let dx = x - mx;
                let dy = y - my;
                sxx += dx * dx;
                sxy += dx * dy;
                syy += dy * dy;
            }
            if sxx < 1e-12 || sxy <= 0.0 {
                return FlowSweepResult {
                    ok: false,
                    mode,
                    reason: Some("line width did not increase with flow ratio".into()),
                    best_flow_ratio: 1.0,
                    confidence: 0.0,
                    r_squared: Some(0.0),
                    candidates,
                };
            }
            let slope = sxy / sxx;
            let intercept = my - slope * mx;
            let r2 = if syy > 1e-12 {
                ((sxy * sxy) / (sxx * syy)).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let best_raw = (1.0 - intercept) / slope;
            let in_range = best_raw >= f_min - 0.05 && best_raw <= f_max + 0.05;
            let best_flow = best_raw.clamp(f_min - 0.05, f_max + 0.05);
            let conf = (r2 * if in_range { 1.0 } else { 0.4 }).clamp(0.0, 1.0);
            let ok = conf >= 0.65 && in_range;
            FlowSweepResult {
                ok,
                mode,
                reason: if ok {
                    None
                } else if !in_range {
                    Some(format!(
                        "solved flow_ratio {best_raw:.3} outside tested range [{f_min:.3}, {f_max:.3}]"
                    ))
                } else {
                    Some(format!("low regression fit R^2={r2:.3}"))
                },
                best_flow_ratio: best_flow,
                confidence: conf,
                r_squared: Some(r2),
                candidates,
            }
        }
        FlowMode::Patch => {
            // Find bowl minimum of composite defect_score across flow sweep
            let best_idx = valid
                .iter()
                .enumerate()
                .min_by(|(_, a), (_, b)| a.defect_score.total_cmp(&b.defect_score))
                .map(|(i, _)| i)
                .unwrap();
            let lo = best_idx.saturating_sub(2);
            let hi = (best_idx + 2).min(valid.len() - 1);
            let local: Vec<(f64, f64)> = valid[lo..=hi]
                .iter()
                .map(|c| (c.flow_ratio, c.defect_score))
                .collect();
            let best_flow = parabolic_min(&local)
                .filter(|&v| v >= f_min && v <= f_max)
                .unwrap_or(valid[best_idx].flow_ratio);

            let best_def = valid[best_idx].defect_score;
            let left_def = valid.first().unwrap().defect_score;
            let right_def = valid.last().unwrap().defect_score;
            let min_edge = left_def.min(right_def);
            let max_edge = left_def.max(right_def);
            let bowl_depth = if max_edge > 1e-6 {
                ((min_edge - best_def).max(0.0) / max_edge).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let interior = best_idx > 0 && best_idx + 1 < valid.len();
            let conf = ((if interior { 0.35 } else { 0.1 }) + 0.65 * (bowl_depth * 2.5).min(1.0))
                .clamp(0.0, 1.0);
            let ok = conf >= 0.45 && interior;
            FlowSweepResult {
                ok,
                mode,
                reason: if ok {
                    None
                } else if !interior {
                    Some("optimal flow ratio hit sweep boundary; widen test range".into())
                } else {
                    Some(format!("weak defect minimum (confidence={conf:.2})"))
                },
                best_flow_ratio: best_flow,
                confidence: conf,
                r_squared: None,
                candidates,
            }
        }
    }
}
