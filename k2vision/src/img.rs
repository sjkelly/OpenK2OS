use std::fs::File;
use std::io::{self, BufReader, BufWriter};
use std::path::Path;

use zune_jpeg::JpegDecoder;

/// Compact 8-bit RGB image (row-major, 3 bytes per pixel).
#[derive(Debug, Clone)]
pub struct RgbImage {
    pub width: usize,
    pub height: usize,
    pub data: Vec<u8>,
}

/// Floating-point grayscale / scalar image (row-major).
#[derive(Debug, Clone)]
pub struct GrayF32 {
    pub width: usize,
    pub height: usize,
    pub data: Vec<f32>,
}

/// Binary foreground mask (row-major, 0 or 1).
#[derive(Debug, Clone)]
pub struct Mask {
    pub width: usize,
    pub height: usize,
    pub data: Vec<u8>,
}

#[derive(Debug, Clone, serde::Serialize)]
pub struct FrameStats {
    pub width: usize,
    pub height: usize,
    pub focus_tenengrad: f64,
    pub focus_laplacian: f64,
    pub mean_luma: f64,
    pub clipped_dark_pct: f64,
    pub clipped_bright_pct: f64,
}

#[derive(Debug, Clone)]
pub struct Blob {
    pub area: usize,
    pub cx: f64,
    pub cy: f64,
    pub min_x: usize,
    pub min_y: usize,
    pub max_x: usize,
    pub max_y: usize,
    pub pixels: Vec<(usize, usize)>,
}

impl RgbImage {
    #[allow(dead_code)]
    pub fn new(width: usize, height: usize, fill: [u8; 3]) -> Self {
        let mut data = Vec::with_capacity(width * height * 3);
        for _ in 0..(width * height) {
            data.extend_from_slice(&fill);
        }
        Self {
            width,
            height,
            data,
        }
    }

    #[inline]
    pub fn get(&self, x: usize, y: usize) -> [u8; 3] {
        let i = (y * self.width + x) * 3;
        [self.data[i], self.data[i + 1], self.data[i + 2]]
    }

    #[inline]
    pub fn set(&mut self, x: usize, y: usize, rgb: [u8; 3]) {
        if x < self.width && y < self.height {
            let i = (y * self.width + x) * 3;
            self.data[i] = rgb[0];
            self.data[i + 1] = rgb[1];
            self.data[i + 2] = rgb[2];
        }
    }

    pub fn to_luma(&self) -> GrayF32 {
        let n = self.width * self.height;
        let mut out = Vec::with_capacity(n);
        for chunk in self.data.chunks_exact(3) {
            let y = 0.299 * chunk[0] as f32 + 0.587 * chunk[1] as f32 + 0.114 * chunk[2] as f32;
            out.push(y);
        }
        GrayF32 {
            width: self.width,
            height: self.height,
            data: out,
        }
    }

    /// Fit a smooth 2D quadratic surface `c0 + c1*u + c2*v + c3*u^2 + c4*u*v + c5*v^2` to the
    /// bed background pixels (2-pass IRLS so bright/dark printed filament NEVER leaks halos into
    /// the background estimate), then compute illumination-flattened luminance + chroma contrast.
    pub fn filament_contrast(&self, _blur_radius: usize) -> GrayF32 {
        let w = self.width;
        let h = self.height;
        let luma = self.to_luma();

        // Collect background reference samples from the outer border ring (8% margin) to seed
        // background RGB and an initial quadratic illumination model.
        let margin_x = (w / 12).max(4);
        let margin_y = (h / 12).max(4);
        let step = ((w * h) / 25_000).max(1);
        let mut border_pts = Vec::new();
        let mut rs = Vec::new();
        let mut gs = Vec::new();
        let mut bs = Vec::new();
        for y in (0..h).step_by(step) {
            for x in (0..w).step_by(step) {
                if x < margin_x || x >= w - margin_x || y < margin_y || y >= h - margin_y {
                    let p = self.get(x, y);
                    rs.push(p[0]);
                    gs.push(p[1]);
                    bs.push(p[2]);
                    border_pts.push((x, y, luma.get(x, y) as f64));
                }
            }
        }
        let med_u8 = |v: &mut Vec<u8>| -> f64 {
            if v.is_empty() {
                return 128.0;
            }
            v.sort_unstable();
            v[v.len() / 2] as f64
        };
        let bg_r = med_u8(&mut rs);
        let bg_g = med_u8(&mut gs);
        let bg_b = med_u8(&mut bs);
        let bg_y = 0.299 * bg_r + 0.587 * bg_g + 0.114 * bg_b;
        let bg_cr = (bg_r - bg_y) as f32;
        let bg_cb = (bg_b - bg_y) as f32;

        // Pass 1: fit 2D quadratic illumination model to border samples (using robust IRLS)
        let mut coeffs = fit_quad2d_irls(&border_pts, w, h)
            .unwrap_or([bg_y, 0.0, 0.0, 0.0, 0.0, 0.0]);

        // Pass 2: gather interior background pixels whose residual to Pass-1 surface is small
        // (i.e. confirmed bed pixels, excluding filament), and refine the 2D quadratic surface
        // across the whole frame so center vignetting is exact with ZERO foreground halo.
        let mut residuals: Vec<f64> = border_pts
            .iter()
            .map(|&(x, y, val)| (val - eval_quad2d(&coeffs, x, y, w, h)).abs())
            .collect();
        residuals.sort_by(|a, b| a.total_cmp(b));
        let border_mad = if residuals.is_empty() {
            6.0
        } else {
            residuals[residuals.len() / 2].max(3.0)
        };
        let bg_gate = (4.0 * border_mad).clamp(14.0, 36.0);

        let mut bg_pts = Vec::new();
        let step2 = ((w * h) / 15_000).max(1);
        for y in (0..h).step_by(step2) {
            for x in (0..w).step_by(step2) {
                let val = luma.get(x, y) as f64;
                let pred = eval_quad2d(&coeffs, x, y, w, h);
                if (val - pred).abs() <= bg_gate {
                    bg_pts.push((x, y, val));
                }
            }
        }
        if bg_pts.len() >= 30 {
            if let Some(refined) = fit_quad2d_irls(&bg_pts, w, h) {
                coeffs = refined;
            }
        }

        let mut data = Vec::with_capacity(w * h);
        for y in 0..h {
            for x in 0..w {
                let i = y * w + x;
                let r = self.data[i * 3] as f32;
                let b = self.data[i * 3 + 2] as f32;
                let lv = luma.data[i];
                let bg_pred = eval_quad2d(&coeffs, x, y, w, h) as f32;
                let dy = (lv - bg_pred).abs();
                let dcr = (r - lv) - bg_cr;
                let dcb = (b - lv) - bg_cb;
                let chroma = (dcr * dcr + dcb * dcb).sqrt();
                data.push(dy.max(0.85 * chroma));
            }
        }
        GrayF32 {
            width: w,
            height: h,
            data,
        }
    }

    pub fn draw_line(&mut self, x0: i32, y0: i32, x1: i32, y1: i32, color: [u8; 3]) {
        let mut x0 = x0;
        let mut y0 = y0;
        let dx = (x1 - x0).abs();
        let sx = if x0 < x1 { 1 } else { -1 };
        let dy = -(y1 - y0).abs();
        let sy = if y0 < y1 { 1 } else { -1 };
        let mut err = dx + dy;
        loop {
            if x0 >= 0 && y0 >= 0 {
                self.set(x0 as usize, y0 as usize, color);
            }
            if x0 == x1 && y0 == y1 {
                break;
            }
            let e2 = 2 * err;
            if e2 >= dy {
                err += dy;
                x0 += sx;
            }
            if e2 <= dx {
                err += dx;
                y0 += sy;
            }
        }
    }

    pub fn draw_cross(&mut self, cx: i32, cy: i32, radius: i32, color: [u8; 3]) {
        self.draw_line(cx - radius, cy, cx + radius, cy, color);
        self.draw_line(cx, cy - radius, cx, cy + radius, color);
    }

    #[allow(dead_code)]
    pub fn draw_rect(&mut self, x0: i32, y0: i32, x1: i32, y1: i32, color: [u8; 3]) {
        self.draw_line(x0, y0, x1, y0, color);
        self.draw_line(x1, y0, x1, y1, color);
        self.draw_line(x1, y1, x0, y1, color);
        self.draw_line(x0, y1, x0, y0, color);
    }

    pub fn save_png<P: AsRef<Path>>(&self, path: P) -> io::Result<()> {
        let f = File::create(path)?;
        let w = BufWriter::new(f);
        let mut enc = png::Encoder::new(w, self.width as u32, self.height as u32);
        enc.set_color(png::ColorType::Rgb);
        enc.set_depth(png::BitDepth::Eight);
        let mut writer = enc
            .write_header()
            .map_err(|e| io::Error::new(io::ErrorKind::Other, e.to_string()))?;
        writer
            .write_image_data(&self.data)
            .map_err(|e| io::Error::new(io::ErrorKind::Other, e.to_string()))
    }
}

impl GrayF32 {
    #[inline]
    pub fn get(&self, x: usize, y: usize) -> f32 {
        self.data[y * self.width + x]
    }

    /// Bilinear interpolation at floating-point pixel coordinates; clamps to borders.
    pub fn sample(&self, x: f64, y: f64) -> f64 {
        if self.width == 0 || self.height == 0 {
            return 0.0;
        }
        let x = x.clamp(0.0, (self.width - 1) as f64);
        let y = y.clamp(0.0, (self.height - 1) as f64);
        let x0 = x.floor() as usize;
        let y0 = y.floor() as usize;
        let x1 = (x0 + 1).min(self.width - 1);
        let y1 = (y0 + 1).min(self.height - 1);
        let fx = x - x0 as f64;
        let fy = y - y0 as f64;
        let v00 = self.get(x0, y0) as f64;
        let v10 = self.get(x1, y0) as f64;
        let v01 = self.get(x0, y1) as f64;
        let v11 = self.get(x1, y1) as f64;
        let top = v00 + (v10 - v00) * fx;
        let bot = v01 + (v11 - v01) * fx;
        top + (bot - top) * fy
    }

    /// Fast O(W*H) separable box blur (two horizontal/vertical running-sum passes).
    pub fn box_blur(&self, radius: usize) -> GrayF32 {
        if radius == 0 || self.width == 0 || self.height == 0 {
            return self.clone();
        }
        let w = self.width;
        let h = self.height;
        let r = radius as isize;

        // Horizontal pass
        let mut tmp = vec![0.0f32; w * h];
        for y in 0..h {
            let row = &self.data[y * w..(y + 1) * w];
            let mut pref = Vec::with_capacity(w + 1);
            pref.push(0.0f64);
            for &v in row {
                pref.push(pref.last().unwrap() + v as f64);
            }
            for x in 0..w {
                let lo = (x as isize - r).max(0) as usize;
                let hi = (x as isize + r + 1).min(w as isize) as usize;
                tmp[y * w + x] = ((pref[hi] - pref[lo]) / (hi - lo) as f64) as f32;
            }
        }

        // Vertical pass
        let mut out = vec![0.0f32; w * h];
        let mut pref = vec![0.0f64; h + 1];
        for x in 0..w {
            pref[0] = 0.0;
            for y in 0..h {
                pref[y + 1] = pref[y] + tmp[y * w + x] as f64;
            }
            for y in 0..h {
                let lo = (y as isize - r).max(0) as usize;
                let hi = (y as isize + r + 1).min(h as isize) as usize;
                out[y * w + x] = ((pref[hi] - pref[lo]) / (hi - lo) as f64) as f32;
            }
        }

        GrayF32 {
            width: w,
            height: h,
            data: out,
        }
    }

    /// Otsu threshold on a non-negative scalar image, bounded below by a robust background noise floor.
    pub fn otsu_mask(&self, min_threshold: f32) -> (Mask, f32, f32) {
        let mut max_v = 0.0f32;
        for &v in &self.data {
            if v > max_v {
                max_v = v;
            }
        }
        if max_v <= 1e-3 {
            return (
                Mask {
                    width: self.width,
                    height: self.height,
                    data: vec![0; self.width * self.height],
                },
                min_threshold,
                0.0,
            );
        }

        const BINS: usize = 256;
        let mut hist = [0u64; BINS];
        let scale = (BINS - 1) as f32 / max_v;
        for &v in &self.data {
            let b = ((v.max(0.0) * scale) as usize).min(BINS - 1);
            hist[b] += 1;
        }
        let total = self.data.len() as f64;
        let mut sum_all = 0.0f64;
        for (i, &c) in hist.iter().enumerate() {
            sum_all += i as f64 * c as f64;
        }
        let mut w_b = 0.0f64;
        let mut sum_b = 0.0f64;
        let mut best_var = -1.0f64;
        let mut best_bin = 1usize;
        for (i, &c) in hist.iter().enumerate() {
            w_b += c as f64;
            if w_b == 0.0 {
                continue;
            }
            let w_f = total - w_b;
            if w_f == 0.0 {
                break;
            }
            sum_b += i as f64 * c as f64;
            let m_b = sum_b / w_b;
            let m_f = (sum_all - sum_b) / w_f;
            let diff = m_b - m_f;
            let var = w_b * w_f * diff * diff;
            if var > best_var {
                best_var = var;
                best_bin = i;
            }
        }
        let otsu = (best_bin as f32) / scale;
        let thr = otsu.max(min_threshold);
        let mut fg_sum = 0.0f64;
        let mut fg_cnt = 0usize;
        let mut bg_sum = 0.0f64;
        let mut bg_cnt = 0usize;
        let mut m = vec![0u8; self.width * self.height];
        for (i, &v) in self.data.iter().enumerate() {
            if v >= thr {
                m[i] = 1;
                fg_sum += v as f64;
                fg_cnt += 1;
            } else {
                bg_sum += v as f64;
                bg_cnt += 1;
            }
        }
        let snr = if fg_cnt > 0 && bg_cnt > 0 {
            let fg_mean = fg_sum / fg_cnt as f64;
            let bg_mean = bg_sum / bg_cnt as f64;
            (fg_mean - bg_mean).max(0.0) as f32
        } else {
            0.0
        };
        (
            Mask {
                width: self.width,
                height: self.height,
                data: m,
            },
            thr,
            snr,
        )
    }

    /// Compute focus sharpness (Tenengrad & Laplacian variance) and exposure metrics over central ROI.
    pub fn frame_stats(&self) -> FrameStats {
        let w = self.width;
        let h = self.height;
        if w < 3 || h < 3 {
            return FrameStats {
                width: w,
                height: h,
                focus_tenengrad: 0.0,
                focus_laplacian: 0.0,
                mean_luma: 0.0,
                clipped_dark_pct: 0.0,
                clipped_bright_pct: 0.0,
            };
        }
        let mut sum = 0.0f64;
        let mut dark = 0usize;
        let mut bright = 0usize;
        for &v in &self.data {
            sum += v as f64;
            if v <= 5.0 {
                dark += 1;
            } else if v >= 250.0 {
                bright += 1;
            }
        }
        let total = self.data.len() as f64;

        // Focus scores computed in central 60% ROI to avoid edge vignetting
        let x0 = (w / 5).max(1);
        let x1 = (w - w / 5).min(w - 1);
        let y0 = (h / 5).max(1);
        let y1 = (h - h / 5).min(h - 1);

        let mut ten_sum = 0.0f64;
        let mut lap_sum = 0.0f64;
        let mut lap_sq = 0.0f64;
        let mut cnt = 0usize;
        for y in y0..y1 {
            for x in x0..x1 {
                let c = self.get(x, y) as f64;
                let gx = (self.get(x + 1, y - 1) as f64
                    + 2.0 * self.get(x + 1, y) as f64
                    + self.get(x + 1, y + 1) as f64)
                    - (self.get(x - 1, y - 1) as f64
                        + 2.0 * self.get(x - 1, y) as f64
                        + self.get(x - 1, y + 1) as f64);
                let gy = (self.get(x - 1, y + 1) as f64
                    + 2.0 * self.get(x, y + 1) as f64
                    + self.get(x + 1, y + 1) as f64)
                    - (self.get(x - 1, y - 1) as f64
                        + 2.0 * self.get(x, y - 1) as f64
                        + self.get(x + 1, y - 1) as f64);
                ten_sum += gx * gx + gy * gy;

                let lap = self.get(x - 1, y) as f64
                    + self.get(x + 1, y) as f64
                    + self.get(x, y - 1) as f64
                    + self.get(x, y + 1) as f64
                    - 4.0 * c;
                lap_sum += lap;
                lap_sq += lap * lap;
                cnt += 1;
            }
        }
        let cnt_f = cnt.max(1) as f64;
        let lap_mean = lap_sum / cnt_f;
        let lap_var = (lap_sq / cnt_f - lap_mean * lap_mean).max(0.0);

        FrameStats {
            width: w,
            height: h,
            focus_tenengrad: (ten_sum / cnt_f).sqrt(),
            focus_laplacian: lap_var,
            mean_luma: sum / total,
            clipped_dark_pct: 100.0 * dark as f64 / total,
            clipped_bright_pct: 100.0 * bright as f64 / total,
        }
    }
}

impl Mask {
    #[allow(dead_code)]
    #[inline]
    pub fn get(&self, x: usize, y: usize) -> bool {
        self.data[y * self.width + x] != 0
    }

    pub fn erode3(&self) -> Mask {
        let w = self.width;
        let h = self.height;
        let mut out = vec![0u8; w * h];
        for y in 1..h.saturating_sub(1) {
            for x in 1..w.saturating_sub(1) {
                let mut all = true;
                'nb: for dy in 0..3 {
                    for dx in 0..3 {
                        if self.data[(y + dy - 1) * w + (x + dx - 1)] == 0 {
                            all = false;
                            break 'nb;
                        }
                    }
                }
                if all {
                    out[y * w + x] = 1;
                }
            }
        }
        Mask {
            width: w,
            height: h,
            data: out,
        }
    }

    pub fn dilate3(&self) -> Mask {
        let w = self.width;
        let h = self.height;
        let mut out = vec![0u8; w * h];
        for y in 1..h.saturating_sub(1) {
            for x in 1..w.saturating_sub(1) {
                let mut any = false;
                'nb: for dy in 0..3 {
                    for dx in 0..3 {
                        if self.data[(y + dy - 1) * w + (x + dx - 1)] != 0 {
                            any = true;
                            break 'nb;
                        }
                    }
                }
                if any {
                    out[y * w + x] = 1;
                }
            }
        }
        Mask {
            width: w,
            height: h,
            data: out,
        }
    }

    /// 3x3 morphological opening (suppresses isolated PEI speckle) followed by closing (fills tiny pinholes).
    pub fn clean(&self) -> Mask {
        self.erode3().dilate3().dilate3().erode3()
    }

    /// Extract 4-connected foreground components sorted descending by pixel area.
    pub fn connected_components(&self, min_area: usize) -> Vec<Blob> {
        let w = self.width;
        let h = self.height;
        let mut visited = vec![0u8; w * h];
        let mut blobs = Vec::new();
        let mut stack = Vec::new();

        for y in 0..h {
            for x in 0..w {
                let idx = y * w + x;
                if self.data[idx] == 0 || visited[idx] != 0 {
                    continue;
                }
                visited[idx] = 1;
                stack.clear();
                stack.push((x, y));
                let mut pixels = Vec::new();
                let mut sum_x = 0.0f64;
                let mut sum_y = 0.0f64;
                let mut min_x = x;
                let mut max_x = x;
                let mut min_y = y;
                let mut max_y = y;

                while let Some((px, py)) = stack.pop() {
                    pixels.push((px, py));
                    sum_x += px as f64;
                    sum_y += py as f64;
                    if px < min_x {
                        min_x = px;
                    }
                    if px > max_x {
                        max_x = px;
                    }
                    if py < min_y {
                        min_y = py;
                    }
                    if py > max_y {
                        max_y = py;
                    }
                    let nbs = [
                        (px.wrapping_sub(1), py),
                        (px + 1, py),
                        (px, py.wrapping_sub(1)),
                        (px, py + 1),
                    ];
                    for (nx, ny) in nbs {
                        if nx < w && ny < h {
                            let ni = ny * w + nx;
                            if self.data[ni] != 0 && visited[ni] == 0 {
                                visited[ni] = 1;
                                stack.push((nx, ny));
                            }
                        }
                    }
                }
                let area = pixels.len();
                if area >= min_area {
                    blobs.push(Blob {
                        area,
                        cx: sum_x / area as f64,
                        cy: sum_y / area as f64,
                        min_x,
                        min_y,
                        max_x,
                        max_y,
                        pixels,
                    });
                }
            }
        }
        blobs.sort_by(|a, b| b.area.cmp(&a.area));
        blobs
    }
}

#[inline]
fn norm_uv(x: usize, y: usize, w: usize, h: usize) -> (f64, f64) {
    let u = (x as f64 / w.max(1) as f64) * 2.0 - 1.0;
    let v = (y as f64 / h.max(1) as f64) * 2.0 - 1.0;
    (u, v)
}

#[inline]
fn eval_quad2d(c: &[f64; 6], x: usize, y: usize, w: usize, h: usize) -> f64 {
    let (u, v) = norm_uv(x, y, w, h);
    c[0] + c[1] * u + c[2] * v + c[3] * u * u + c[4] * u * v + c[5] * v * v
}

fn solve_6x6(mut a: [[f64; 6]; 6], mut b: [f64; 6]) -> Option<[f64; 6]> {
    for col in 0..6 {
        let mut piv = col;
        let mut best = a[col][col].abs();
        for row in (col + 1)..6 {
            let v = a[row][col].abs();
            if v > best {
                best = v;
                piv = row;
            }
        }
        if best < 1e-12 {
            return None;
        }
        if piv != col {
            a.swap(col, piv);
            b.swap(col, piv);
        }
        let diag = a[col][col];
        for row in (col + 1)..6 {
            let f = a[row][col] / diag;
            if f != 0.0 {
                for k in col..6 {
                    a[row][k] -= f * a[col][k];
                }
                b[row] -= f * b[col];
            }
        }
    }
    let mut x = [0.0f64; 6];
    for i in (0..6).rev() {
        let mut s = b[i];
        for k in (i + 1)..6 {
            s -= a[i][k] * x[k];
        }
        x[i] = s / a[i][i];
    }
    Some(x)
}

fn fit_quad2d_irls(pts: &[(usize, usize, f64)], w: usize, h: usize) -> Option<[f64; 6]> {
    if pts.len() < 12 {
        return None;
    }
    let mut weights = vec![1.0f64; pts.len()];
    let mut coeffs = [0.0f64; 6];
    for _iter in 0..5 {
        let mut ata = [[0.0f64; 6]; 6];
        let mut atb = [0.0f64; 6];
        for (&(x, y, val), &wt) in pts.iter().zip(weights.iter()) {
            let (u, v) = norm_uv(x, y, w, h);
            let phi = [1.0, u, v, u * u, u * v, v * v];
            for r in 0..6 {
                let wp = wt * phi[r];
                atb[r] += wp * val;
                for c in r..6 {
                    ata[r][c] += wp * phi[c];
                }
            }
        }
        for r in 0..6 {
            for c in 0..r {
                ata[r][c] = ata[c][r];
            }
        }
        // Small ridge for stability when border-only samples are collinear
        for k in 1..6 {
            ata[k][k] += 1e-6;
        }
        coeffs = solve_6x6(ata, atb)?;
        let mut res: Vec<f64> = pts
            .iter()
            .map(|&(x, y, val)| (val - eval_quad2d(&coeffs, x, y, w, h)).abs())
            .collect();
        res.sort_by(|a, b| a.total_cmp(b));
        let mad = res[res.len() / 2].max(2.0);
        let delta = 1.5 * mad;
        for (idx, &(x, y, val)) in pts.iter().enumerate() {
            let r = (val - eval_quad2d(&coeffs, x, y, w, h)).abs();
            weights[idx] = if r <= delta { 1.0 } else { delta / r };
        }
    }
    Some(coeffs)
}

pub fn decode_jpeg(bytes: &[u8]) -> io::Result<RgbImage> {
    let mut dec = JpegDecoder::new(bytes);
    let pixels = dec
        .decode()
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, format!("jpeg decode: {e:?}")))?;
    let info = dec
        .info()
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "missing jpeg header"))?;
    let w = info.width as usize;
    let h = info.height as usize;
    let data = match pixels.len() / (w * h) {
        3 => pixels,
        1 => {
            let mut rgb = Vec::with_capacity(w * h * 3);
            for g in pixels {
                rgb.extend_from_slice(&[g, g, g]);
            }
            rgb
        }
        4 => {
            let mut rgb = Vec::with_capacity(w * h * 3);
            for c in pixels.chunks_exact(4) {
                rgb.extend_from_slice(&c[..3]);
            }
            rgb
        }
        c => {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("unsupported jpeg channels: {c}"),
            ));
        }
    };
    Ok(RgbImage {
        width: w,
        height: h,
        data,
    })
}

pub fn load_image<P: AsRef<Path>>(path: P) -> io::Result<RgbImage> {
    let bytes = std::fs::read(path.as_ref())?;
    if bytes.len() >= 2 && bytes[0] == 0xFF && bytes[1] == 0xD8 {
        return decode_jpeg(&bytes);
    }
    if bytes.len() >= 8 && &bytes[..8] == b"\x89PNG\r\n\x1a\n" {
        let dec = png::Decoder::new(BufReader::new(bytes.as_slice()));
        let mut reader = dec
            .read_info()
            .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, format!("png header: {e}")))?;
        let mut buf = vec![0u8; reader.output_buffer_size()];
        let info = reader
            .next_frame(&mut buf)
            .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, format!("png frame: {e}")))?;
        let w = info.width as usize;
        let h = info.height as usize;
        let raw = &buf[..info.buffer_size()];
        let data = match info.color_type {
            png::ColorType::Rgb => raw.to_vec(),
            png::ColorType::Rgba => {
                let mut rgb = Vec::with_capacity(w * h * 3);
                for c in raw.chunks_exact(4) {
                    rgb.extend_from_slice(&c[..3]);
                }
                rgb
            }
            png::ColorType::Grayscale => {
                let mut rgb = Vec::with_capacity(w * h * 3);
                for &g in raw {
                    rgb.extend_from_slice(&[g, g, g]);
                }
                rgb
            }
            png::ColorType::GrayscaleAlpha => {
                let mut rgb = Vec::with_capacity(w * h * 3);
                for c in raw.chunks_exact(2) {
                    rgb.extend_from_slice(&[c[0], c[0], c[0]]);
                }
                rgb
            }
            ct => {
                return Err(io::Error::new(
                    io::ErrorKind::Unsupported,
                    format!("unsupported png color type: {ct:?}"),
                ));
            }
        };
        return Ok(RgbImage {
            width: w,
            height: h,
            data,
        });
    }
    Err(io::Error::new(
        io::ErrorKind::InvalidData,
        format!(
            "unsupported image format (expected JPEG or PNG): {}",
            path.as_ref().display()
        ),
    ))
}
