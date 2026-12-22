//! Deterministic synthetic nozzle-camera image generators for offline CV unit tests.
//!
//! Models textured PEI bed speckle, uneven off-center nozzle-LED vignetting, and physical
//! extrusion artifacts (PA corner bulge / post-corner dip / over-PA pinch-gap, under-extrusion
//! inter-line gaps vs over-extrusion squished ridges, Gaussian defocus, and 2-dot fiducials).

use crate::img::RgbImage;

/// Simple deterministic xorshift64* PRNG (zero external dependencies).
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self(seed.max(1))
    }

    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }

    /// Approximate normal sample in [-3, 3] via sum of 4 uniforms.
    pub fn gauss(&mut self) -> f64 {
        let mut s = 0.0;
        for _ in 0..4 {
            let u = (self.next_u64() >> 11) as f64 / ((1u64 << 53) as f64);
            s += u;
        }
        (s - 2.0) * 1.732
    }
}

/// Render a textured PEI bed with uneven off-center nozzle-LED illumination gradient.
pub fn make_pei_bed(width: usize, height: usize, base_rgb: [f64; 3], speckle: f64, seed: u64) -> RgbImage {
    let mut rng = Rng::new(seed);
    let mut data = vec![0u8; width * height * 3];
    let lx = width as f64 * 0.44;
    let ly = height as f64 * 0.47;
    let inv_r2 = 1.0 / ((width.max(height) as f64) * 0.95).powi(2);

    for y in 0..height {
        for x in 0..width {
            let dx = x as f64 - lx;
            let dy = y as f64 - ly;
            let vig = (1.0 - 0.30 * (dx * dx + dy * dy) * inv_r2).clamp(0.55, 1.08);
            // Multi-scale PEI grain + sensor read noise
            let grain = (((x * 17 + y * 31) ^ (x * 7)) & 15) as f64 / 15.0 - 0.5;
            let n = rng.gauss() * speckle + grain * speckle * 0.8;
            let i = (y * width + x) * 3;
            for c in 0..3 {
                let v = (base_rgb[c] * vig + n).clamp(0.0, 255.0);
                data[i + c] = v as u8;
            }
        }
    }
    RgbImage {
        width,
        height,
        data,
    }
}

/// Overlay harsh coaxial-LED specular white glints (luma 220..255) and deep black pits (luma 0..6)
/// onto a PEI bed image outside any already-rendered foreground mask, faithfully simulating the
/// K2 Plus textured black PEI plate under its coaxial nozzle-camera LED ring.
pub fn inject_pei_specular_glints(img: &mut RgbImage, seed: u64, fg_luma_thresh: f64) {
    let mut rng = Rng::new(seed);
    let w = img.width;
    let h = img.height;
    let cx = w as f64 * 0.50;
    let cy = h as f64 * 0.50;
    let r_led = w.min(h) as f64 * 0.42;

    // Dense specular glints (2-3 px wide) inside the coaxial LED spotlight ring
    let n_glints = (w * h) / 70;
    for _ in 0..n_glints {
        let gx = (rng.next_u64() as usize) % w;
        let gy = (rng.next_u64() as usize) % h;
        let dist = ((gx as f64 - cx).hypot(gy as f64 - cy)) / r_led;
        if dist > 1.05 {
            continue;
        }
        let p = img.get(gx, gy);
        let lv = 0.299 * p[0] as f64 + 0.587 * p[1] as f64 + 0.114 * p[2] as f64;
        if lv >= fg_luma_thresh {
            continue;
        }
        let peak = (255.0 * (1.1 - 0.7 * dist * dist)).clamp(150.0, 255.0) as u8;
        let rad = 1isize;
        for dy in -rad..=rad {
            for dx in -rad..=rad {
                let x = gx as isize + dx;
                let y = gy as isize + dy;
                if x >= 0 && y >= 0 && (x as usize) < w && (y as usize) < h {
                    let q = img.get(x as usize, y as usize);
                    let ql = 0.299 * q[0] as f64 + 0.587 * q[1] as f64 + 0.114 * q[2] as f64;
                    if ql < fg_luma_thresh {
                        img.set(x as usize, y as usize, [peak, peak, peak.saturating_add(8)]);
                    }
                }
            }
        }
    }
}

fn blend_pixel(img: &mut RgbImage, x: usize, y: usize, fg: [f64; 3], alpha: f64, shade: f64) {
    let a = alpha.clamp(0.0, 1.0);
    if a <= 1e-4 {
        return;
    }
    let bg = img.get(x, y);
    let mut out = [0u8; 3];
    for c in 0..3 {
        let f = (fg[c] * shade).clamp(0.0, 255.0);
        out[c] = ((1.0 - a) * bg[c] as f64 + a * f).clamp(0.0, 255.0) as u8;
    }
    img.set(x, y, out);
}

/// Smooth step transitioning from 1 inside (d <= 0) to 0 outside across edge softness `edge_px`.
fn smooth_edge(signed_dist: f64, edge_px: f64) -> f64 {
    let t = (0.5 - signed_dist / edge_px).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Render a synthetic 90-degree chevron printed at pressure advance `pa` when the true optimal
/// pressure advance is `true_pa`.
///
/// Physical model:
/// - `err = (true_pa - pa) / 0.04`:
///   - `err > 0` (under-PA): outward bulge at the apex + wider pre-corner decel + slight post-corner dip.
///   - `err == 0`: exact uniform round-nozzle bead of width `line_w_px` with semicircular apex cap.
///   - `err < 0` (over-PA): retracted/pinched corner, and for strong over-PA (`err < -0.75`) an
///     actual starvation void right at the apex.
pub fn render_pa_chevron(
    width: usize,
    height: usize,
    pa: f64,
    true_pa: f64,
    line_w_px: f64,
    bed_rgb: [f64; 3],
    fil_rgb: [f64; 3],
    rot_deg: f64,
    seed: u64,
) -> RgbImage {
    let mut img = make_pei_bed(width, height, bed_rgb, 6.0, seed);
    let err = (true_pa - pa) / 0.04; // >0 under-PA bulge, <0 over-PA pinch

    let leg_len = width.min(height) as f64 * 0.50;
    let rot = rot_deg.to_radians();
    let bis = (rot.cos(), rot.sin());
    // Center the chevron symmetrically inside the frame for any orientation
    let ax = width as f64 * 0.50 + 0.32 * leg_len * bis.0;
    let ay = height as f64 * 0.50 + 0.32 * leg_len * bis.1;

    // Two legs at +/- 45 deg pointing backward from the apex bisector
    let a1 = std::f64::consts::PI - std::f64::consts::FRAC_PI_4 + rot;
    let a2 = std::f64::consts::PI + std::f64::consts::FRAC_PI_4 + rot;
    let d1 = (a1.cos(), a1.sin());
    let d2 = (a2.cos(), a2.sin());

    let hw_nom = 0.5 * line_w_px;
    let edge_px = 2.0;

    for y in 0..height {
        for x in 0..width {
            let rx = x as f64 - ax;
            let ry = y as f64 - ay;

            // Project onto leg 1 (approaching corner) and leg 2 (exiting corner)
            let s1 = rx * d1.0 + ry * d1.1;
            let n1 = (-rx * d1.1 + ry * d1.0).abs();
            let s2 = rx * d2.0 + ry * d2.1;
            let n2 = (-rx * d2.1 + ry * d2.0).abs();

            // Distance to leg 1 segment [0, leg_len] with local PA width modulation
            let t1 = s1.clamp(0.0, leg_len);
            let dist1_center = (rx - t1 * d1.0).hypot(ry - t1 * d1.1);
            // Decel zone approaching apex (s1 near 0..2.5*w): swells for under-PA, thins for over-PA
            let decel_env = (-((t1 - 0.8 * line_w_px) / (1.3 * line_w_px)).powi(2)).exp();
            let hw1 = hw_nom * (1.0 + 0.28 * err * decel_env).clamp(0.25, 1.8);

            // Distance to leg 2 segment [0, leg_len]
            let t2 = s2.clamp(0.0, leg_len);
            let dist2_center = (rx - t2 * d2.0).hypot(ry - t2 * d2.1);
            // Post-corner accel dip (s2 around 1.8*w): thins when PA is too low, swells slightly when too high
            let accel_env = (-((t2 - 1.8 * line_w_px) / (1.1 * line_w_px)).powi(2)).exp();
            let hw2 = hw_nom * (1.0 - 0.20 * err * accel_env).clamp(0.25, 1.8);

            let sd_leg1 = dist1_center - hw1;
            let sd_leg2 = dist2_center - hw2;
            let mut sd = sd_leg1.min(sd_leg2);

            // Corner apex bulge blob (under-PA: positive bulge centered slightly outward along bisector)
            if err > 0.0 {
                let bx = ax + 0.30 * line_w_px * err.min(1.5) * bis.0;
                let by = ay + 0.30 * line_w_px * err.min(1.5) * bis.1;
                let bulge_r = hw_nom * (1.0 + 0.55 * err.min(1.6));
                let sd_bulge = (x as f64 - bx).hypot(y as f64 - by) - bulge_r;
                sd = sd.min(sd_bulge);
            } else if err < 0.0 {
                // Over-PA: chamfer/retract the outer apex tip inward, and pinch near apex
                let r_bis = rx * bis.0 + ry * bis.1;
                let cut_plane = hw_nom * (1.0 + 0.70 * err); // shrinks inward as err < 0
                let sd_cut = r_bis - cut_plane;
                sd = sd.max(sd_cut);
                if err < -0.85 {
                    // Severe over-PA starvation void right at the apex
                    let gap_r = hw_nom * ((-err - 0.85) * 1.4).min(1.1);
                    let sd_gap = gap_r - rx.hypot(ry);
                    sd = sd.max(sd_gap);
                }
            }

            let alpha = smooth_edge(sd, edge_px);
            if alpha > 1e-3 {
                // Subtle cylindrical highlight on top of the extruded bead
                let cross = n1.min(n2);
                let shade = 0.90 + 0.14 * (1.0 - (cross / hw_nom).min(1.0).powi(2));
                blend_pixel(&mut img, x, y, fil_rgb, alpha, shade);
            }
        }
    }
    img
}

/// Render isolated parallel vertical lines at known `pitch_mm` and physical width
/// `target_width_mm * (flow_ratio / true_flow)` for testing `FlowMode::Lines`.
pub fn render_flow_lines(
    width: usize,
    height: usize,
    flow_ratio: f64,
    true_flow: f64,
    pitch_mm: f64,
    target_width_mm: f64,
    px_per_mm: f64,
    bed_rgb: [f64; 3],
    fil_rgb: [f64; 3],
    seed: u64,
) -> RgbImage {
    let mut img = make_pei_bed(width, height, bed_rgb, 6.0, seed);
    let pitch_px = pitch_mm * px_per_mm;
    let actual_w_px = target_width_mm * (flow_ratio / true_flow) * px_per_mm;
    let hw = 0.5 * actual_w_px;
    let n_lines = 4usize;
    let start_x = width as f64 * 0.5 - 0.5 * (n_lines - 1) as f64 * pitch_px;
    let y0 = height / 12;
    let y1 = height - y0;

    for y in y0..y1 {
        for x in 0..width {
            let mut min_d = f64::INFINITY;
            for k in 0..n_lines {
                let cx = start_x + k as f64 * pitch_px;
                let d = (x as f64 - cx).abs();
                if d < min_d {
                    min_d = d;
                }
            }
            let alpha = smooth_edge(min_d - hw, 1.8);
            if alpha > 1e-3 {
                let shade = 0.92 + 0.10 * (1.0 - (min_d / hw.max(1.0)).min(1.0).powi(2));
                blend_pixel(&mut img, x, y, fil_rgb, alpha, shade);
            }
        }
    }
    img
}

/// Render a solid 2-layer vertical raster flow patch where:
/// - `flow_ratio < true_flow`: dark inter-line gaps appear between adjacent raster passes
/// - `flow_ratio == true_flow`: smooth, uniform top surface
/// - `flow_ratio > true_flow`: bright squished specular ridges + roughness pile up along pass seams
pub fn render_flow_patch(
    width: usize,
    height: usize,
    flow_ratio: f64,
    true_flow: f64,
    line_spacing_mm: f64,
    px_per_mm: f64,
    fil_rgb: [f64; 3],
    seed: u64,
) -> RgbImage {
    let mut rng = Rng::new(seed);
    let period_px = line_spacing_mm * px_per_mm;
    let delta = (flow_ratio - true_flow) / true_flow; // <0 under, 0 ideal, >0 over
    let mut data = vec![0u8; width * height * 3];

    let lx = width as f64 * 0.45;
    let ly = height as f64 * 0.48;
    let inv_r2 = 1.0 / ((width.max(height) as f64) * 1.1).powi(2);

    for y in 0..height {
        for x in 0..width {
            let dx = x as f64 - lx;
            let dy = y as f64 - ly;
            let vig = (1.0 - 0.18 * (dx * dx + dy * dy) * inv_r2).clamp(0.75, 1.05);

            // Position within the repeating raster pass [-0.5, +0.5], seam at 0.0
            let phase = ((x as f64 / period_px) + 0.5).fract() - 0.5;
            let seam_dist = phase.abs(); // 0 at seam between passes, 0.5 at bead center

            let mut mod_luma = 0.0;
            // Mild natural crown of every printed bead
            mod_luma += 3.0 * (1.0 - 4.0 * (0.5 - seam_dist).powi(2));

            if delta < 0.0 {
                // Under-extrusion: dark inter-line groove right at the seam (width & depth grow with -delta)
                let under = (-delta).clamp(0.0, 0.35);
                let gap_half = (0.04 + 1.4 * under).min(0.42);
                if seam_dist < gap_half {
                    let depth = (1.0 - (seam_dist / gap_half).powi(2)) * (260.0 * under + 15.0 * under.sqrt());
                    mod_luma -= depth;
                }
            } else if delta > 0.0 {
                // Over-extrusion: squished sharp specular ridge along seams + wavy pilling noise
                let over = delta.clamp(0.0, 0.35);
                let ridge_w = 0.14;
                if seam_dist < ridge_w {
                    let wave = 0.75 + 0.5 * ((y as f64 * 0.22 + (x as f64 / period_px).floor() * 1.7).sin());
                    let peak = (1.0 - (seam_dist / ridge_w).powi(2)) * (320.0 * over) * wave;
                    mod_luma += peak;
                }
                // Extra high-frequency surface tearing/roughness when over-extruded
                mod_luma += rng.gauss() * (140.0 * over);
            }

            let noise = rng.gauss() * 2.5;
            let i = (y * width + x) * 3;
            for c in 0..3 {
                let v = (fil_rgb[c] * vig + mod_luma + noise).clamp(0.0, 255.0);
                data[i + c] = v as u8;
            }
        }
    }

    RgbImage {
        width,
        height,
        data,
    }
}

/// Render two printed alignment dots on a PEI bed for testing `calibrate_offset_two_dots`.
pub fn render_offset_dots(
    width: usize,
    height: usize,
    dot1_mm: (f64, f64),
    dot2_mm: (f64, f64),
    cam_pos_mm: (f64, f64),
    true_offset_mm: (f64, f64),
    px_per_mm: f64,
    cam_rot_deg: f64,
    seed: u64,
) -> RgbImage {
    let mut img = make_pei_bed(width, height, [52.0, 48.0, 44.0], 5.5, seed);
    let cam_bed_x = cam_pos_mm.0 - true_offset_mm.0;
    let cam_bed_y = cam_pos_mm.1 - true_offset_mm.1;
    let rot = cam_rot_deg.to_radians();
    let c = rot.cos();
    let s = rot.sin();

    let bed_to_px = |(bx, by): (f64, f64)| -> (f64, f64) {
        let ex_bed = bx - cam_bed_x;
        let ey_bed = by - cam_bed_y;
        // Forward rotation matching calib.rs inverse
        let ex_img = c * ex_bed - s * ey_bed;
        let ey_img = s * ex_bed + c * ey_bed;
        (
            width as f64 / 2.0 + ex_img * px_per_mm,
            height as f64 / 2.0 - ey_img * px_per_mm,
        )
    };

    let p1 = bed_to_px(dot1_mm);
    let p2 = bed_to_px(dot2_mm);
    let r_px = 0.75 * px_per_mm;

    for y in 0..height {
        for x in 0..width {
            let d1 = (x as f64 - p1.0).hypot(y as f64 - p1.1);
            let d2 = (x as f64 - p2.0).hypot(y as f64 - p2.1);
            let a = smooth_edge(d1.min(d2) - r_px, 2.0);
            if a > 1e-3 {
                blend_pixel(&mut img, x, y, [228.0, 226.0, 220.0], a, 1.0);
            }
        }
    }
    img
}

/// Render a synthetic closely-nested speed-change PA hairpin pair (`+X` forward & `-X` return
/// at the same PA value, spaced `pair_spacing_mm` apart, with fast segment length `fast_len_mm`).
///
/// Models real Klipper speed-change physics:
/// - `err = (true_pa - pa) / 0.04`:
///   - `err > 0` (under-PA): DECEL transition bulges wider and ACCEL transition pinches narrower.
///   - `err == 0`: flat uniform bead across both transitions.
///   - `err < 0` (over-PA): ACCEL transition bulges wider and DECEL transition pinches / opens
///     into a gap just into the slow segment.
#[allow(clippy::too_many_arguments)]
pub fn render_pa_nested_hairpin(
    width: usize,
    height: usize,
    pa: f64,
    true_pa: f64,
    px_per_mm: f64,
    pair_spacing_mm: f64,
    fast_len_mm: f64,
    bed_rgb: [f64; 3],
    fil_rgb: [f64; 3],
    cam_rot_deg: f64,
    flip_y: bool,
    seed: u64,
) -> RgbImage {
    render_pa_nested_hairpin_w(
        width,
        height,
        pa,
        true_pa,
        px_per_mm,
        pair_spacing_mm,
        fast_len_mm,
        0.50,
        bed_rgb,
        fil_rgb,
        cam_rot_deg,
        flip_y,
        seed,
    )
}

#[allow(clippy::too_many_arguments)]
pub fn render_pa_nested_hairpin_w(
    width: usize,
    height: usize,
    pa: f64,
    true_pa: f64,
    px_per_mm: f64,
    pair_spacing_mm: f64,
    fast_len_mm: f64,
    line_width_mm: f64,
    bed_rgb: [f64; 3],
    fil_rgb: [f64; 3],
    cam_rot_deg: f64,
    flip_y: bool,
    seed: u64,
) -> RgbImage {
    let mut img = make_pei_bed(width, height, bed_rgb, 6.0, seed);
    let err = (true_pa - pa) / 0.04; // >0 under-PA, <0 over-PA
    let cx = width as f64 * 0.5;
    let cy = height as f64 * 0.5;
    let half_pair = 0.5 * pair_spacing_mm * px_per_mm;
    let half_fast = 0.5 * fast_len_mm;
    let slope = cam_rot_deg.to_radians().tan();
    let hw_nom = 0.5 * line_width_mm * px_per_mm;
    let edge_px = 1.6;

    // Deliberately inject asymmetric left-right & top-bottom lighting tilt to verify
    // double-difference illumination cancellation.
    for y in 0..height {
        for x in 0..width {
            let dx_px = x as f64 - cx;
            let x_mm = dx_px / px_per_mm;
            let yt = cy - half_pair + slope * dx_px;
            let yb = cy + half_pair + slope * dx_px;

            // Default (!flip_y): top line = -X (DECEL at -half_fast, ACCEL at +half_fast),
            //                    bot line = +X (ACCEL at -half_fast, DECEL at +half_fast).
            let eval_line = |is_top: bool| -> f64 {
                let y_line = if is_top { yt } else { yb };
                let dy = (y as f64 - y_line).abs();
                let moves_pos_x = if flip_y { is_top } else { !is_top };
                let (x_acc, x_dec) = if moves_pos_x {
                    (-half_fast + 0.6, half_fast + 1.1)
                } else {
                    (half_fast - 0.6, -half_fast - 1.1)
                };
                let g_acc = (-((x_mm - x_acc) / 1.1).powi(2)).exp();
                let g_dec = (-((x_mm - x_dec) / 1.1).powi(2)).exp();

                // Under-PA (err > 0): decel widens, accel thins; over-PA (err < 0): opposite
                let scale = (1.0 + 0.45 * err * g_dec - 0.35 * err * g_acc).max(0.0);
                // Severe over-PA opens a real gap on the decel side
                if err < -0.55 && g_dec > 0.45 {
                    let gap_s = ((-err - 0.55) / 0.50).clamp(0.0, 1.0);
                    let hw = hw_nom * scale * (1.0 - 0.95 * gap_s);
                    if hw < 0.8 {
                        return 0.0;
                    }
                    return smooth_edge(dy - hw, edge_px) * (1.0 - 0.85 * gap_s);
                }
                let hw = (hw_nom * scale).max(0.5);
                smooth_edge(dy - hw, edge_px)
            };

            let a = eval_line(true).max(eval_line(false));
            if a > 1e-3 {
                // Asymmetric illumination shading: brighter on left & top
                let nx = (x as f64 / width as f64) - 0.5;
                let ny = (y as f64 / height as f64) - 0.5;
                let shade = (1.0 - 0.25 * nx - 0.18 * ny - 0.45 * (nx * nx + ny * ny)).clamp(0.45, 1.15);
                blend_pixel(&mut img, x, y, fil_rgb, a, shade);
            }
        }
    }
    img
}

/// Render a full single-frame Zone A smart flow + first-layer Z image (`3` isolated Layer-1 pitch
/// lines on the left + `3` 2-layer cross-raster micro-patches on the right) with deliberate
/// camera `offset_x_shift_mm` misregistration to test self-calibrated origin anchoring.
#[allow(clippy::too_many_arguments)]
pub fn render_smart_flow_frame(
    width: usize,
    height: usize,
    cfg: &crate::smart_prime::SmartFlowFrameConfig,
    true_flow: f64,
    true_z_error_mm: f64,
    true_px_per_mm: f64,
    offset_x_shift_mm: f64,
    bed_rgb: [f64; 3],
    fil_rgb: [f64; 3],
    seed: u64,
) -> RgbImage {
    let mut img = make_pei_bed(width, height, bed_rgb, 5.5, seed);
    let mut rng = Rng::new(seed ^ 0x9e37_79b9);
    let cx0 = (width as f64) * 0.5 + offset_x_shift_mm * true_px_per_mm;
    let cy0 = (height as f64) * 0.5;

    // 1. Render the 3 isolated Layer-1 pitch lines printed at `cfg.prior_flow_ratio`
    //    and actual nozzle height `z_actual = cfg.layer1_height_mm + true_z_error_mm`:
    //    w_L1 = (h_1 * w_cmd * (m_prior / true_flow)) / z_actual
    let z_actual = (cfg.layer1_height_mm + true_z_error_mm).max(0.08);
    let actual_l1_w_mm = (cfg.layer1_height_mm * cfg.target_l1_width_mm * (cfg.prior_flow_ratio / true_flow))
        / z_actual;
    let hw_line_px = 0.5 * actual_l1_w_mm * true_px_per_mm;
    let line_xs_mm = [
        cfg.line3_x_rel_mm - 2.0 * cfg.line_pitch_mm,
        cfg.line3_x_rel_mm - cfg.line_pitch_mm,
        cfg.line3_x_rel_mm,
    ];
    let ly_lo = (cy0 - 4.4 * true_px_per_mm).round().max(4.0) as usize;
    let ly_hi = ((cy0 + 4.4 * true_px_per_mm).round() as usize).min(height - 4);
    for y in ly_lo..ly_hi {
        for x in 0..width {
            let mut min_d = f64::INFINITY;
            for &lx_mm in &line_xs_mm {
                let lx_px = cx0 + lx_mm * true_px_per_mm;
                min_d = min_d.min(((x as f64) - lx_px).abs());
            }
            let a = smooth_edge(min_d - hw_line_px, 1.8);
            if a > 1.0e-3 {
                blend_pixel(&mut img, x, y, fil_rgb, a, 1.0);
            }
        }
    }

    // 2. Render the 3 adjacent Layer-2 vertical-raster micro-patches (`3.6 x 9.0 mm` each)
    let period_px = cfg.patch_line_spacing_mm * true_px_per_mm;
    let py_lo = (cy0 - 4.4 * true_px_per_mm).round().max(4.0) as usize;
    let py_hi = ((cy0 + 4.4 * true_px_per_mm).round() as usize).min(height - 4);
    for k in 0..3 {
        let pcx = cx0 + cfg.patch_centers_x_rel_mm[k] * true_px_per_mm;
        let px_lo = (pcx - 1.75 * true_px_per_mm).round().max(4.0) as usize;
        let px_hi = ((pcx + 1.75 * true_px_per_mm).round() as usize).min(width - 4);
        let delta = (cfg.patch_flows[k] - true_flow) / true_flow;
        for y in py_lo..py_hi {
            for x in px_lo..px_hi {
                let phase = ((((x as f64) - (px_lo as f64)) / period_px) + 0.5).fract() - 0.5;
                let seam_dist = phase.abs();
                let mut mod_luma = 3.0 * (1.0 - 4.0 * (0.5 - seam_dist).powi(2));
                if delta < 0.0 {
                    let under = (-delta).clamp(0.0, 0.35);
                    let gap_half = (0.04 + 1.4 * under).min(0.42);
                    if seam_dist < gap_half {
                        mod_luma -= (1.0 - (seam_dist / gap_half).powi(2))
                            * (260.0 * under + 15.0 * under.sqrt());
                    }
                } else if delta > 0.0 {
                    let over = delta.clamp(0.0, 0.35);
                    let ridge_w = 0.14;
                    if seam_dist < ridge_w {
                        let wave = 0.75
                            + 0.5
                                * (((y as f64) * 0.22
                                    + (((x - px_lo) as f64) / period_px).floor() * 1.7)
                                    .sin());
                        mod_luma += (1.0 - (seam_dist / ridge_w).powi(2)) * (320.0 * over) * wave;
                    }
                    mod_luma += rng.gauss() * (140.0 * over);
                }
                let n = rng.gauss() * 2.2;
                let mut rgb = [0u8; 3];
                for c in 0..3 {
                    rgb[c] = (fil_rgb[c] + mod_luma + n).clamp(0.0, 255.0) as u8;
                }
                img.set(x, y, rgb);
            }
        }
    }
    img
}

/// Render a full single-frame Zone B smart nested-hairpin non-linear PA & flow-droop image
/// supporting both legacy 3-pair (`pair_k0_high_mid == None`) and 4-pair hybrid v2 layouts,
/// complete with vertical U-turn bars and optional camera `(dx_mm, dy_mm)` offset drift.
#[allow(clippy::too_many_arguments)]
pub fn render_smart_pa_frame(
    width: usize,
    height: usize,
    cfg: &crate::smart_prime::SmartPaFrameConfig,
    true_k0: f64,
    true_exponent: f64,
    true_droop_beta: f64,
    true_px_per_mm: f64,
    bed_rgb: [f64; 3],
    fil_rgb: [f64; 3],
    seed: u64,
) -> RgbImage {
    render_smart_pa_frame_shifted(
        width,
        height,
        cfg,
        true_k0,
        true_exponent,
        true_droop_beta,
        true_px_per_mm,
        0.0,
        0.0,
        bed_rgb,
        fil_rgb,
        seed,
    )
}

#[allow(clippy::too_many_arguments)]
pub fn render_smart_pa_frame_shifted(
    width: usize,
    height: usize,
    cfg: &crate::smart_prime::SmartPaFrameConfig,
    true_k0: f64,
    true_exponent: f64,
    true_droop_beta: f64,
    true_px_per_mm: f64,
    x_shift_mm: f64,
    y_shift_mm: f64,
    bed_rgb: [f64; 3],
    fil_rgb: [f64; 3],
    seed: u64,
) -> RgbImage {
    let mut img = make_pei_bed(width, height, bed_rgb, 6.0, seed);
    let cx = (width as f64) * 0.5 + x_shift_mm * true_px_per_mm;
    let cy = (height as f64) * 0.5 + y_shift_mm * true_px_per_mm;
    let half_pair_px = 0.5 * cfg.pair_spacing_mm * true_px_per_mm;
    let pitch_px = cfg.pair_pitch_y_mm * true_px_per_mm;
    let half_fast = 0.5 * cfg.fast_len_mm;
    let half_total = half_fast + cfg.slow_len_mm.max(3.0);
    let area = cfg.filament_area_mm2;
    let v_slow = cfg.q_slow_mm3_s / area;
    let y_dir = if cfg.flip_y { 1.0 } else { -1.0 };

    let pair_specs: Vec<(f64, f64, f64)> = if let Some(k_hm) = cfg.pair_k0_high_mid {
        vec![
            (cy + y_dir * 1.5 * pitch_px, cfg.pair_k0_values[0], cfg.q_high_mm3_s),
            (cy + y_dir * 0.5 * pitch_px, k_hm, cfg.q_high_mm3_s),
            (cy - y_dir * 0.5 * pitch_px, cfg.pair_k0_values[1], cfg.q_mid_mm3_s),
            (cy - y_dir * 1.5 * pitch_px, cfg.pair_k0_values[2], cfg.q_high_mm3_s),
        ]
    } else {
        vec![
            (cy + y_dir * pitch_px, cfg.pair_k0_values[0], cfg.q_high_mm3_s),
            (cy, cfg.pair_k0_values[1], cfg.q_mid_mm3_s),
            (cy - y_dir * pitch_px, cfg.pair_k0_values[2], cfg.q_high_mm3_s),
        ]
    };

    let hw_bar_px = 0.5 * 0.52 * true_px_per_mm;
    // Precompute vertical bar spans matching real continuous hairpin G-code:
    // right bars bridge `[yc - half_pair_px .. yc + half_pair_px]` inside every pair;
    // left bars bridge consecutive pairs across `prev_y_hi .. next_y_lo`.
    let mut sorted_ycs: Vec<f64> = pair_specs.iter().map(|p| p.0).collect();
    sorted_ycs.sort_by(f64::total_cmp);

    for y in 0..height {
        for x in 0..width {
            let dx_px = (x as f64) - cx;
            let x_mm = dx_px / true_px_per_mm;
            if x_mm.abs() > half_total + 0.55 {
                continue;
            }
            let mut max_a = 0.0f64;
            // Vertical right U-turn bars inside each pair
            let dx_r = (x_mm - half_total).abs() * true_px_per_mm;
            if dx_r <= hw_bar_px + 2.0 {
                for &yc_pair in &sorted_ycs {
                    if (y as f64) >= yc_pair - half_pair_px && (y as f64) <= yc_pair + half_pair_px {
                        let a = smooth_edge(dx_r - hw_bar_px, 1.6);
                        if a > max_a {
                            max_a = a;
                        }
                    }
                }
            }
            // Vertical left connector bars between consecutive pairs
            let dx_l = (x_mm + half_total).abs() * true_px_per_mm;
            if dx_l <= hw_bar_px + 2.0 {
                for win in sorted_ycs.windows(2) {
                    let y0 = win[0] + half_pair_px;
                    let y1 = win[1] - half_pair_px;
                    if (y as f64) >= y0 && (y as f64) <= y1 {
                        let a = smooth_edge(dx_l - hw_bar_px, 1.6);
                        if a > max_a {
                            max_a = a;
                        }
                    }
                }
            }

            if x_mm.abs() <= half_total + 0.1 {
                for &(yc_pair, cmd_k0, q_fast) in &pair_specs {
                    let v_fast = q_fast / area;
                    let true_sec = crate::smart_prime::carreau_secant_factor(
                        v_slow,
                        v_fast,
                        true_exponent,
                        cfg.pa_ref_vel,
                    );
                    let cmd_sec = crate::smart_prime::carreau_secant_factor(
                        v_slow,
                        v_fast,
                        cfg.prior_pa_exponent,
                        cfg.pa_ref_vel,
                    );
                    let true_keff = true_k0 * true_sec;
                    let cmd_keff = cmd_k0 * cmd_sec;
                    let step_scale = ((v_fast - v_slow)
                        / ((cfg.q_high_mm3_s / area) - v_slow).max(1e-3))
                    .clamp(0.25, 1.0);
                    let err = ((true_keff - cmd_keff) / 0.032) * step_scale;

                    // Steady width droop in the fast central zone: w_fast = w_nom * (1 - beta * Q^2)
                    let in_fast_env =
                        1.0 / (1.0 + ((x_mm.abs() - half_fast) / 0.65).clamp(-12.0, 12.0).exp());
                    let droop_mult =
                        1.0 - (true_droop_beta * q_fast * q_fast * in_fast_env).clamp(0.0, 0.22);
                    let hw_nom = 0.5 * 0.50 * droop_mult * true_px_per_mm;

                    for is_top in [true, false] {
                        let y_line = if is_top {
                            yc_pair - half_pair_px
                        } else {
                            yc_pair + half_pair_px
                        };
                        let dy = ((y as f64) - y_line).abs();
                        if dy > 2.6 * hw_nom {
                            continue;
                        }
                        let moves_pos_x = if cfg.flip_y { is_top } else { !is_top };
                        let (x_acc, x_dec) = if moves_pos_x {
                            (-half_fast + 0.6, half_fast + 1.0)
                        } else {
                            (half_fast - 0.6, -half_fast - 1.0)
                        };
                        let g_acc = (-((x_mm - x_acc) / 1.05).powi(2)).exp();
                        let g_dec = (-((x_mm - x_dec) / 1.05).powi(2)).exp();
                        let scale = (1.0 + 0.45 * err * g_dec - 0.35 * err * g_acc).max(0.10);
                        let hw = hw_nom * scale;
                        let a = smooth_edge(dy - hw, 1.6);
                        if a > max_a {
                            max_a = a;
                        }
                    }
                }
            }
            if max_a > 1.0e-3 {
                // Deliberate vertical + horizontal illumination gradient to verify symmetric cancellation
                let nx = (x as f64) / (width as f64) - 0.5;
                let ny = (y as f64) / (height as f64) - 0.5;
                let shade =
                    (1.0 - 0.22 * nx - 0.28 * ny - 0.35 * (nx * nx + ny * ny)).clamp(0.40, 1.12);
                blend_pixel(&mut img, x, y, fil_rgb, max_a, shade);
            }
        }
    }
    img
}
