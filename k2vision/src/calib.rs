use serde::Serialize;

use crate::img::{FrameStats, RgbImage};

#[derive(Debug, Clone, Serialize)]
pub struct FocusSampleResult {
    pub z_mm: f64,
    pub path: String,
    pub stats: FrameStats,
}

#[derive(Debug, Clone, Serialize)]
pub struct FocusSweepResult {
    pub ok: bool,
    pub best_z_mm: f64,
    pub best_tenengrad: f64,
    pub best_laplacian: f64,
    pub samples: Vec<FocusSampleResult>,
}

pub fn analyze_focus_samples(samples: &[(f64, String, &RgbImage)]) -> FocusSweepResult {
    let mut out = Vec::with_capacity(samples.len());
    let mut best_idx = 0usize;
    let mut best_score = -1.0f64;

    for (idx, (z, path, img)) in samples.iter().enumerate() {
        let stats = img.to_luma().frame_stats();
        // Combined normalized sharpness metric: Tenengrad is robust to sensor noise,
        // Laplacian rewards crisp high-frequency filament edges.
        let score = stats.focus_tenengrad + 0.25 * stats.focus_laplacian.sqrt();
        if score > best_score {
            best_score = score;
            best_idx = idx;
        }
        out.push(FocusSampleResult {
            z_mm: *z,
            path: path.clone(),
            stats,
        });
    }

    if out.is_empty() {
        return FocusSweepResult {
            ok: false,
            best_z_mm: 0.0,
            best_tenengrad: 0.0,
            best_laplacian: 0.0,
            samples: out,
        };
    }

    let best = &out[best_idx];
    FocusSweepResult {
        ok: true,
        best_z_mm: best.z_mm,
        best_tenengrad: best.stats.focus_tenengrad,
        best_laplacian: best.stats.focus_laplacian,
        samples: out,
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct DetectedDot {
    pub cx_px: f64,
    pub cy_px: f64,
    pub area_px: usize,
    pub diameter_px: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct OffsetCalResult {
    pub ok: bool,
    pub reason: Option<String>,
    pub px_per_mm: f64,
    pub offset_x_mm: f64,
    pub offset_y_mm: f64,
    pub cam_rotation_deg: f64,
    pub image_width: usize,
    pub image_height: usize,
    pub dots: Vec<DetectedDot>,
}

/// Detect two printed alignment dots at known nozzle coordinates (`dot1_mm`, `dot2_mm`)
/// photographed with the nozzle parked at `cam_pos_mm`.
///
/// Convention:
/// When the nozzle is at `P_nozzle = (x_cam, y_cam)`, the camera's optical axis is centered
/// at `P_bed = P_nozzle - (offset_x, offset_y)`. Thus if the midpoint of the two dots is at
/// `M_bed = (dot1 + dot2) / 2` and appears at pixel `(mx, my)` relative to image center
/// `(W/2, H/2)`, then in the camera's aligned bed frame:
///   `P_bed = M_bed - ((mx - W/2) / px_per_mm, (H/2 - my) / px_per_mm)` (with +X right, +Y up)
/// and:
///   `offset = P_nozzle - P_bed`.
///
/// The signs `(flip_x, flip_y)` let callers match the physical sensor mounting on the toolhead.
pub fn calibrate_offset_two_dots(
    img: &RgbImage,
    dot1_mm: (f64, f64),
    dot2_mm: (f64, f64),
    cam_pos_mm: (f64, f64),
    flip_x: bool,
    flip_y: bool,
    mut overlay: Option<&mut RgbImage>,
) -> OffsetCalResult {
    let w = img.width;
    let h = img.height;
    let blur_r = (w.min(h) / 14).max(12);
    let contrast = img.filament_contrast(blur_r);
    let min_area = ((w * h) / 1_500).max(20);

    // Try progressively stronger isotropic octagonal openings so silk/PETG bridges and
    // chute-drag strands are cleanly severed into the two solid circular calibration discs
    // with minimal centroid pull, while still working on smaller/clean dots at the first pass.
    let min_dim = w.min(h);
    let radii = [
        (min_dim / 48).clamp(4, 25),
        (min_dim / 34).clamp(6, 36),
        (min_dim / 26).clamp(8, 46),
        (min_dim / 21).clamp(10, 56),
    ];

    let mut best_candidates: Vec<DetectedDot> = Vec::new();
    let mut best_snr = 0.0f32;
    let mut prev_r = 0usize;

    for &r_dot in &radii {
        if r_dot == prev_r {
            continue;
        }
        prev_r = r_dot;
        let dot_map = contrast.open_gray(r_dot);
        let (raw_mask, _thr, snr) = dot_map.otsu_mask(16.0);
        if snr > best_snr {
            best_snr = snr;
        }
        let mask = raw_mask.clean();
        let blobs = mask.connected_components(min_area);

        let mut candidates: Vec<DetectedDot> = Vec::new();
        for b in blobs {
            if b.min_x <= 2 || b.min_y <= 2 || b.max_x + 2 >= w || b.max_y + 2 >= h {
                continue;
            }
            let bw = (b.max_x - b.min_x + 1) as f64;
            let bh = (b.max_y - b.min_y + 1) as f64;
            let aspect = (bw / bh).max(bh / bw);
            if aspect > 2.2 {
                continue;
            }
            let fill = b.area as f64 / (bw * bh);
            if fill < 0.40 {
                continue;
            }
            let mut sw = 0.0f64;
            let mut sx = 0.0f64;
            let mut sy = 0.0f64;
            for &(px, py) in &b.pixels {
                let wt = dot_map.get(px, py).max(0.0) as f64;
                sw += wt;
                sx += wt * px as f64;
                sy += wt * py as f64;
            }
            let (cx, cy) = if sw > 0.0 {
                (sx / sw, sy / sw)
            } else {
                (b.cx, b.cy)
            };
            let diam = (4.0 * b.area as f64 / std::f64::consts::PI).sqrt();
            candidates.push(DetectedDot {
                cx_px: cx,
                cy_px: cy,
                area_px: b.area,
                diameter_px: diam,
            });
            if candidates.len() >= 6 {
                break;
            }
        }

        // Pick the largest pair of comparable-size calibration dots (reject stray ooze/specks)
        let mut pair: Vec<DetectedDot> = Vec::new();
        'find_pair: for i in 0..candidates.len() {
            for j in (i + 1)..candidates.len() {
                let a_max = candidates[i].area_px.max(candidates[j].area_px) as f64;
                let a_min = candidates[i].area_px.min(candidates[j].area_px).max(1) as f64;
                if a_max / a_min <= 3.5 {
                    pair.push(candidates[i].clone());
                    pair.push(candidates[j].clone());
                    break 'find_pair;
                }
            }
        }
        if pair.len() == 2 && snr >= 12.0 {
            best_candidates = pair;
            best_snr = snr;
            break;
        }
    }

    let mut candidates = best_candidates;
    let snr = best_snr;

    if candidates.len() < 2 || snr < 12.0 {
        return OffsetCalResult {
            ok: false,
            reason: Some(format!(
                "expected 2 matching calibration dots (found {}, snr={:.1})",
                candidates.len(),
                snr
            )),
            px_per_mm: 0.0,
            offset_x_mm: 0.0,
            offset_y_mm: 0.0,
            cam_rotation_deg: 0.0,
            image_width: w,
            image_height: h,
            dots: candidates,
        };
    }

    // Order the two detected dots to match the vector from dot1_mm -> dot2_mm
    let bed_dx = dot2_mm.0 - dot1_mm.0;
    let bed_dy = dot2_mm.1 - dot1_mm.1;
    let bed_dist = bed_dx.hypot(bed_dy);
    if bed_dist < 0.5 {
        return OffsetCalResult {
            ok: false,
            reason: Some("dot1_mm and dot2_mm are too close (< 0.5 mm)".into()),
            px_per_mm: 0.0,
            offset_x_mm: 0.0,
            offset_y_mm: 0.0,
            cam_rotation_deg: 0.0,
            image_width: w,
            image_height: h,
            dots: candidates,
        };
    }

    let sx = if flip_x { -1.0 } else { 1.0 };
    let sy = if flip_y { 1.0 } else { -1.0 }; // default: image +Y is down, bed +Y is up

    let d01_bx = (candidates[1].cx_px - candidates[0].cx_px) * sx;
    let d01_by = (candidates[1].cy_px - candidates[0].cy_px) * sy;
    if d01_bx * bed_dx + d01_by * bed_dy < 0.0 {
        candidates.swap(0, 1);
    }

    let px_dx = (candidates[1].cx_px - candidates[0].cx_px) * sx;
    let px_dy = (candidates[1].cy_px - candidates[0].cy_px) * sy;
    let px_dist = px_dx.hypot(px_dy);
    let px_per_mm = px_dist / bed_dist;

    let bed_ang = bed_dy.atan2(bed_dx);
    let img_ang = px_dy.atan2(px_dx);
    let mut rot_rad = img_ang - bed_ang;
    while rot_rad > std::f64::consts::PI {
        rot_rad -= 2.0 * std::f64::consts::PI;
    }
    while rot_rad < -std::f64::consts::PI {
        rot_rad += 2.0 * std::f64::consts::PI;
    }

    // Midpoint in pixel coords relative to image center, de-rotated into bed coords
    let mid_px = 0.5 * (candidates[0].cx_px + candidates[1].cx_px);
    let mid_py = 0.5 * (candidates[0].cy_px + candidates[1].cy_px);
    let ex_img = (mid_px - w as f64 / 2.0) * sx / px_per_mm;
    let ey_img = (mid_py - h as f64 / 2.0) * sy / px_per_mm;
    let c = rot_rad.cos();
    let s = rot_rad.sin();
    let ex_bed = c * ex_img + s * ey_img;
    let ey_bed = -s * ex_img + c * ey_img;

    let mid_bed_x = 0.5 * (dot1_mm.0 + dot2_mm.0);
    let mid_bed_y = 0.5 * (dot1_mm.1 + dot2_mm.1);
    let cam_center_bed_x = mid_bed_x - ex_bed;
    let cam_center_bed_y = mid_bed_y - ey_bed;

    let offset_x_mm = cam_pos_mm.0 - cam_center_bed_x;
    let offset_y_mm = cam_pos_mm.1 - cam_center_bed_y;
    let cam_rotation_deg = rot_rad.to_degrees();

    if let Some(ov) = overlay.as_mut() {
        let cx = (w / 2) as i32;
        let cy = (h / 2) as i32;
        ov.draw_cross(cx, cy, 18, [0, 220, 255]);
        for d in &candidates {
            ov.draw_cross(d.cx_px.round() as i32, d.cy_px.round() as i32, 14, [0, 255, 80]);
        }
        ov.draw_line(
            candidates[0].cx_px.round() as i32,
            candidates[0].cy_px.round() as i32,
            candidates[1].cx_px.round() as i32,
            candidates[1].cy_px.round() as i32,
            [255, 220, 0],
        );
    }

    // Sanity bounds so a misprinted/dragged noodle can never poison session camera geometry
    if !(15.0..=200.0).contains(&px_per_mm) || cam_rotation_deg.abs() > 20.0 {
        return OffsetCalResult {
            ok: false,
            reason: Some(format!(
                "dot geometry out of physical bounds (px_per_mm={px_per_mm:.1}, rot={cam_rotation_deg:.1} deg)"
            )),
            px_per_mm,
            offset_x_mm,
            offset_y_mm,
            cam_rotation_deg,
            image_width: w,
            image_height: h,
            dots: candidates,
        };
    }

    OffsetCalResult {
        ok: true,
        reason: None,
        px_per_mm,
        offset_x_mm,
        offset_y_mm,
        cam_rotation_deg,
        image_width: w,
        image_height: h,
        dots: candidates,
    }
}
