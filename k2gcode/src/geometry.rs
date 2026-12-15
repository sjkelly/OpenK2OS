use std::f64::consts::{FRAC_PI_2, PI, TAU};

const PRUNE_THRESHOLD: usize = 512;
const MAX_HULL_DURING_SCAN: usize = 256;
const FINAL_SIMPLIFY_EPS_MM: f64 = 0.02;

#[inline]
pub fn round3(v: f64) -> f64 {
    let r = (v * 1000.0).round() / 1000.0;
    if r == 0.0 {
        0.0
    } else {
        r
    }
}

/// Format a rounded float compactly as valid JSON (no spaces, at most 3 decimals).
pub fn format_coord_json(v: f64, out: &mut String) {
    use std::fmt::Write;
    let scaled = (v * 1000.0).round() as i64;
    if scaled == 0 {
        out.push_str("0.0");
        return;
    }
    let neg = scaled < 0;
    let abs = scaled.unsigned_abs();
    let int_part = abs / 1000;
    let frac = abs % 1000;
    if neg {
        out.push('-');
    }
    let _ = write!(out, "{}", int_part);
    out.push('.');
    if frac == 0 {
        out.push('0');
    } else if frac % 100 == 0 {
        let _ = write!(out, "{}", frac / 100);
    } else if frac % 10 == 0 {
        let _ = write!(out, "{:02}", frac / 10);
    } else {
        let _ = write!(out, "{:03}", frac);
    }
}

/// Format fixed 3-decimal coordinate (matching `preprocess_cancellation` `CENTER=x.xxx,y.yyy`).
pub fn format_coord_fixed3(v: f64, out: &mut String) {
    use std::fmt::Write;
    let r = round3(v);
    let _ = write!(out, "{:.3}", r);
}

#[derive(Debug, Clone)]
pub struct FinalGeometry {
    pub min_x: f64,
    pub min_y: f64,
    pub max_x: f64,
    pub max_y: f64,
    pub center: [f64; 2],
    pub polygon: Vec<[f64; 2]>,
}

/// Constant-memory per-object 2D geometry tracker:
/// maintains exact `[min_x, min_y, max_x, max_y]` bounding box plus an
/// incrementally pruned 2D Monotone-Chain convex hull (`O(hull_vertices)` memory).
#[derive(Debug, Clone)]
pub struct GeometryTracker {
    min_x: f64,
    min_y: f64,
    max_x: f64,
    max_y: f64,
    point_count: u64,
    last_pt: Option<[f64; 2]>,
    buf: Vec<[f64; 2]>,
}

impl Default for GeometryTracker {
    fn default() -> Self {
        Self::new()
    }
}

impl GeometryTracker {
    pub fn new() -> Self {
        Self {
            min_x: f64::INFINITY,
            min_y: f64::INFINITY,
            max_x: f64::NEG_INFINITY,
            max_y: f64::NEG_INFINITY,
            point_count: 0,
            last_pt: None,
            buf: Vec::with_capacity(PRUNE_THRESHOLD),
        }
    }

    #[inline]
    pub fn point_count(&self) -> u64 {
        self.point_count
    }

    #[inline]
    pub fn add_point(&mut self, x: f64, y: f64) {
        if !x.is_finite() || !y.is_finite() {
            return;
        }
        if x < self.min_x {
            self.min_x = x;
        }
        if y < self.min_y {
            self.min_y = y;
        }
        if x > self.max_x {
            self.max_x = x;
        }
        if y > self.max_y {
            self.max_y = y;
        }
        self.point_count += 1;

        if let Some(prev) = self.last_pt {
            if (prev[0] - x).abs() <= 1e-7 && (prev[1] - y).abs() <= 1e-7 {
                return;
            }
        }
        self.last_pt = Some([x, y]);
        self.buf.push([x, y]);

        if self.buf.len() >= PRUNE_THRESHOLD {
            self.prune();
        }
    }

    #[inline]
    pub fn add_segment(&mut self, x0: f64, y0: f64, x1: f64, y1: f64) {
        self.add_point(x0, y0);
        self.add_point(x1, y1);
    }

    /// Add start, end, cardinal axis extrema, and smooth chord samples along a G2/G3 XY arc.
    #[allow(clippy::too_many_arguments)]
    pub fn add_arc(
        &mut self,
        x0: f64,
        y0: f64,
        x1: f64,
        y1: f64,
        clockwise: bool,
        i_off: Option<f64>,
        j_off: Option<f64>,
        radius_param: Option<f64>,
    ) {
        self.add_point(x0, y0);

        let (cx, cy, r0) = if i_off.is_some() || j_off.is_some() {
            let io = i_off.unwrap_or(0.0);
            let jo = j_off.unwrap_or(0.0);
            let r = io.hypot(jo);
            (x0 + io, y0 + jo, r)
        } else if let Some(r_raw) = radius_param {
            let dx = x1 - x0;
            let dy = y1 - y0;
            let d = dx.hypot(dy);
            if d <= 1e-9 || !r_raw.is_finite() || r_raw.abs() <= 1e-9 {
                self.add_point(x1, y1);
                return;
            }
            let r = r_raw.abs().max(d * 0.5);
            let h = (r * r - (d * 0.5) * (d * 0.5)).max(0.0).sqrt();
            let mx = (x0 + x1) * 0.5;
            let my = (y0 + y1) * 0.5;
            let nx = -dy / d;
            let ny = dx / d;
            // CCW (+angle): R > 0 (minor arc) -> center on left (+nx, +ny); R < 0 -> right.
            // CW  (-angle): R > 0 (minor arc) -> center on right (-nx, -ny); R < 0 -> left.
            let sign = if (!clockwise && r_raw > 0.0) || (clockwise && r_raw < 0.0) {
                1.0
            } else {
                -1.0
            };
            (mx + sign * h * nx, my + sign * h * ny, r)
        } else {
            self.add_point(x1, y1);
            return;
        };

        if r0 <= 1e-9 || !cx.is_finite() || !cy.is_finite() {
            self.add_point(x1, y1);
            return;
        }

        let r1 = (x1 - cx).hypot(y1 - cy);
        let theta0 = (y0 - cy).atan2(x0 - cx);
        let is_full_circle = (x1 - x0).abs() <= 1e-7 && (y1 - y0).abs() <= 1e-7;

        let sweep = if is_full_circle {
            if clockwise {
                -TAU
            } else {
                TAU
            }
        } else {
            let theta1 = (y1 - cy).atan2(x1 - cx);
            if clockwise {
                let mut s = theta1 - theta0;
                if s >= -1e-12 {
                    s -= TAU;
                }
                s
            } else {
                let mut s = theta1 - theta0;
                if s <= 1e-12 {
                    s += TAU;
                }
                s
            }
        };

        // Check exact cardinal angles (0, pi/2, pi, -pi/2) within sweep
        let cardinals = [0.0, FRAC_PI_2, PI, -FRAC_PI_2];
        for &ang in &cardinals {
            let t = if clockwise {
                let mut delta = theta0 - ang;
                delta = delta.rem_euclid(TAU);
                delta / (-sweep)
            } else {
                let mut delta = ang - theta0;
                delta = delta.rem_euclid(TAU);
                delta / sweep
            };
            if (0.0..=1.0).contains(&t) {
                let r = if is_full_circle {
                    r0
                } else {
                    r0 + (r1 - r0) * t
                };
                self.add_point(cx + r * ang.cos(), cy + r * ang.sin());
            }
        }

        // Sample intermediate points along the arc for smooth convex hull polygon
        let steps = ((sweep.abs() / (PI / 8.0)).ceil() as usize).clamp(2, 16);
        for k in 1..steps {
            let t = (k as f64) / (steps as f64);
            let ang = theta0 + sweep * t;
            let r = if is_full_circle {
                r0
            } else {
                r0 + (r1 - r0) * t
            };
            self.add_point(cx + r * ang.cos(), cy + r * ang.sin());
        }

        self.add_point(x1, y1);
    }

    pub fn merge_from(&mut self, other: &GeometryTracker) {
        if other.point_count == 0 {
            return;
        }
        if other.min_x < self.min_x {
            self.min_x = other.min_x;
        }
        if other.min_y < self.min_y {
            self.min_y = other.min_y;
        }
        if other.max_x > self.max_x {
            self.max_x = other.max_x;
        }
        if other.max_y > self.max_y {
            self.max_y = other.max_y;
        }
        self.point_count += other.point_count;
        for &pt in &other.buf {
            self.buf.push(pt);
            if self.buf.len() >= PRUNE_THRESHOLD {
                self.prune();
            }
        }
    }

    fn prune(&mut self) {
        let hull = monotone_chain_hull(&mut self.buf);
        if hull.len() > MAX_HULL_DURING_SCAN {
            self.buf = simplify_closed_hull(&hull, 0.005);
        } else {
            self.buf = hull;
        }
    }

    pub fn finalize(&mut self) -> Option<FinalGeometry> {
        if self.point_count == 0 {
            return None;
        }
        let hull = monotone_chain_hull(&mut self.buf);
        let simplified = if hull.len() > 4 {
            simplify_closed_hull(&hull, FINAL_SIMPLIFY_EPS_MM)
        } else {
            hull
        };

        let mut rounded: Vec<[f64; 2]> = Vec::with_capacity(simplified.len().max(4));
        for pt in simplified {
            let rp = [round3(pt[0]), round3(pt[1])];
            if rounded.last() != Some(&rp) {
                rounded.push(rp);
            }
        }
        if rounded.len() >= 2 && rounded.first() == rounded.last() {
            rounded.pop();
        }

        // Fallback to 4-corner bounding box for single-point or collinear extrusions
        let polygon = if rounded.len() >= 3 {
            rounded
        } else {
            let x0 = round3(self.min_x);
            let y0 = round3(self.min_y);
            let x1 = round3(self.max_x);
            let y1 = round3(self.max_y);
            vec![[x0, y0], [x0, y1], [x1, y1], [x1, y0]]
        };

        let center = [
            round3((self.min_x + self.max_x) * 0.5),
            round3((self.min_y + self.max_y) * 0.5),
        ];

        Some(FinalGeometry {
            min_x: self.min_x,
            min_y: self.min_y,
            max_x: self.max_x,
            max_y: self.max_y,
            center,
            polygon,
        })
    }
}

#[inline]
fn cross(o: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
}

/// Andrew's Monotone-Chain 2D convex hull in CCW winding order (without repeating first point).
pub fn monotone_chain_hull(points: &mut Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    if points.is_empty() {
        return Vec::new();
    }
    points.sort_unstable_by(|a, b| a[0].total_cmp(&b[0]).then_with(|| a[1].total_cmp(&b[1])));
    points.dedup_by(|a, b| (a[0] - b[0]).abs() <= 1e-9 && (a[1] - b[1]).abs() <= 1e-9);

    let n = points.len();
    if n <= 2 {
        return points.clone();
    }

    let mut lower: Vec<[f64; 2]> = Vec::with_capacity(n);
    for &p in points.iter() {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 0.0 {
            lower.pop();
        }
        lower.push(p);
    }

    let mut upper: Vec<[f64; 2]> = Vec::with_capacity(n);
    for &p in points.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 0.0 {
            upper.pop();
        }
        upper.push(p);
    }

    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

#[inline]
fn point_segment_dist_sq(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let len_sq = dx * dx + dy * dy;
    if len_sq <= 1e-18 {
        let px = p[0] - a[0];
        let py = p[1] - a[1];
        return px * px + py * py;
    }
    let t = (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len_sq).clamp(0.0, 1.0);
    let proj_x = a[0] + t * dx;
    let proj_y = a[1] + t * dy;
    let ex = p[0] - proj_x;
    let ey = p[1] - proj_y;
    ex * ex + ey * ey
}

fn rdp_chain(chain: &[[f64; 2]], eps_sq: f64, out: &mut Vec<[f64; 2]>) {
    if chain.len() <= 2 {
        if let Some(&first) = chain.first() {
            if out.last() != Some(&first) {
                out.push(first);
            }
        }
        if chain.len() == 2 {
            let second = chain[1];
            if out.last() != Some(&second) {
                out.push(second);
            }
        }
        return;
    }

    let a = chain[0];
    let b = chain[chain.len() - 1];
    let mut max_dist_sq = -1.0;
    let mut split_idx = 0usize;
    for (i, &pt) in chain.iter().enumerate().take(chain.len() - 1).skip(1) {
        let d2 = point_segment_dist_sq(pt, a, b);
        if d2 > max_dist_sq {
            max_dist_sq = d2;
            split_idx = i;
        }
    }

    if max_dist_sq > eps_sq {
        rdp_chain(&chain[..=split_idx], eps_sq, out);
        rdp_chain(&chain[split_idx..], eps_sq, out);
    } else {
        if out.last() != Some(&a) {
            out.push(a);
        }
        if out.last() != Some(&b) {
            out.push(b);
        }
    }
}

/// Ramer-Douglas-Peucker simplification of a closed convex polygon (`hull[0..n]`),
/// anchored at vertex `0` and its furthest vertex to preserve diameter extremes.
pub fn simplify_closed_hull(hull: &[[f64; 2]], epsilon: f64) -> Vec<[f64; 2]> {
    let n = hull.len();
    if n <= 4 || epsilon <= 0.0 {
        return hull.to_vec();
    }

    let p0 = hull[0];
    let mut anchor = 1usize;
    let mut best_d2 = -1.0;
    for (i, &p) in hull.iter().enumerate().skip(1) {
        let dx = p[0] - p0[0];
        let dy = p[1] - p0[1];
        let d2 = dx * dx + dy * dy;
        if d2 > best_d2 {
            best_d2 = d2;
            anchor = i;
        }
    }

    let eps_sq = epsilon * epsilon;
    let mut chain1: Vec<[f64; 2]> = Vec::with_capacity(anchor + 1);
    chain1.extend_from_slice(&hull[..=anchor]);

    let mut chain2: Vec<[f64; 2]> = Vec::with_capacity(n - anchor + 1);
    chain2.extend_from_slice(&hull[anchor..]);
    chain2.push(p0);

    let mut out = Vec::with_capacity(n);
    rdp_chain(&chain1, eps_sq, &mut out);
    rdp_chain(&chain2, eps_sq, &mut out);
    if out.len() >= 2 && out.first() == out.last() {
        out.pop();
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_format_coord_and_geometry_arcs_pruning_and_collinear_fallback() {
        let mut s = String::new();
        format_coord_json(-0.0001, &mut s);
        assert_eq!(s, "0.0");
        s.clear();
        format_coord_json(-12.5, &mut s);
        assert_eq!(s, "-12.5");
        s.clear();
        format_coord_json(3.25, &mut s);
        assert_eq!(s, "3.25");
        s.clear();
        format_coord_json(1.125, &mut s);
        assert_eq!(s, "1.125");
        s.clear();
        format_coord_fixed3(-0.0, &mut s);
        assert_eq!(s, "0.000");

        // Full circle arc in GeometryTracker catches all 4 cardinal extrema
        let mut g = GeometryTracker::new();
        g.add_point(f64::NAN, 0.0); // ignored
        g.add_arc(10.0, 0.0, 10.0, 0.0, false, Some(-10.0), Some(0.0), None);
        let fin = g.finalize().expect("circle geometry");
        assert!((fin.min_x - (-10.0)).abs() < 1e-6);
        assert!((fin.max_x - 10.0).abs() < 1e-6);
        assert!((fin.min_y - (-10.0)).abs() < 1e-6);
        assert!((fin.max_y - 10.0).abs() < 1e-6);
        assert!(fin.polygon.len() >= 4);

        // R-parameter major CCW arc (R < 0) from (10,0) to (0,10) is centered at (10,10)
        // and sweeps 270 deg CCW through (20, 10) and (10, 20)
        let mut g_r = GeometryTracker::new();
        g_r.add_arc(10.0, 0.0, 0.0, 10.0, false, None, None, Some(-10.0));
        let fin_r = g_r.finalize().expect("major arc");
        assert!((fin_r.max_x - 20.0).abs() < 1e-6 && (fin_r.max_y - 20.0).abs() < 1e-6);
        assert!((fin_r.min_x - 0.0).abs() < 1e-6 && (fin_r.min_y - 0.0).abs() < 1e-6);

        // R-parameter minor CW arc (R > 0) from (0,10) to (10,0) is centered at (0,0)
        let mut g_cw = GeometryTracker::new();
        g_cw.add_arc(0.0, 10.0, 10.0, 0.0, true, None, None, Some(10.0));
        let fin_cw = g_cw.finalize().expect("cw minor arc");
        assert!((fin_cw.min_x - 0.0).abs() < 1e-6 && (fin_cw.max_x - 10.0).abs() < 1e-6);
        assert!((fin_cw.min_y - 0.0).abs() < 1e-6 && (fin_cw.max_y - 10.0).abs() < 1e-6);

        // > 512 points triggers incremental monotone-chain pruning + merge_from
        let mut g1 = GeometryTracker::new();
        let mut g2 = GeometryTracker::new();
        for k in 0..600 {
            let ang = (k as f64) * TAU / 600.0;
            g1.add_point(50.0 + 20.0 * ang.cos(), 50.0 + 20.0 * ang.sin());
        }
        g2.add_segment(100.0, 100.0, 120.0, 120.0);
        g1.merge_from(&g2);
        let fin_m = g1.finalize().unwrap();
        assert!((fin_m.min_x - 30.0).abs() < 0.05);
        assert!((fin_m.max_x - 120.0).abs() < 1e-6);

        // Collinear extrusion falls back to 4-corner bounding box polygon
        let mut col = GeometryTracker::new();
        col.add_segment(0.0, 5.0, 20.0, 5.0);
        let fin_c = col.finalize().unwrap();
        assert_eq!(fin_c.polygon.len(), 4);
    }
}
