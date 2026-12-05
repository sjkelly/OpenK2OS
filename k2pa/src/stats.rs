//! Numerical primitives that reproduce the NumPy/SciPy operations used by
//! `pa_analysis.py` and `pa_tester.py` (same algorithms and, where it
//! matters, the same floating point evaluation order).

use std::collections::VecDeque;

/// `numpy.add.reduce` on a contiguous float64 array: pairwise summation
/// (8-way unrolled blocks of up to 128, recursive halving above that).
pub fn pairwise_sum(a: &[f64]) -> f64 {
    0.0 + pairwise_inner(a)
}

fn pairwise_inner(a: &[f64]) -> f64 {
    let n = a.len();
    if n < 8 {
        let mut res = 0.0;
        for &x in a {
            res += x;
        }
        res
    } else if n <= 128 {
        let mut r = [0.0f64; 8];
        r.copy_from_slice(&a[..8]);
        let mut i = 8;
        let lim = n - (n % 8);
        while i < lim {
            for j in 0..8 {
                r[j] += a[i + j];
            }
            i += 8;
        }
        let mut res = ((r[0] + r[1]) + (r[2] + r[3])) + ((r[4] + r[5]) + (r[6] + r[7]));
        while i < n {
            res += a[i];
            i += 1;
        }
        res
    } else {
        let mut n2 = n / 2;
        n2 -= n2 % 8;
        pairwise_inner(&a[..n2]) + pairwise_inner(&a[n2..])
    }
}

/// `numpy.mean` (NaN for an empty slice).
pub fn mean(xs: &[f64]) -> f64 {
    if xs.is_empty() {
        return f64::NAN;
    }
    pairwise_sum(xs) / (xs.len() as f64)
}

/// `numpy.var` (ddof=0).
pub fn variance(xs: &[f64]) -> f64 {
    if xs.is_empty() {
        return f64::NAN;
    }
    let m = mean(xs);
    let sq: Vec<f64> = xs
        .iter()
        .map(|&x| {
            let d = x - m;
            d * d
        })
        .collect();
    pairwise_sum(&sq) / (xs.len() as f64)
}

/// `numpy.std` (ddof=0).
pub fn std_dev(xs: &[f64]) -> f64 {
    variance(xs).sqrt()
}

/// `numpy.median` (NaN for empty input or if any value is NaN).
pub fn median(xs: &[f64]) -> f64 {
    if xs.is_empty() || xs.iter().any(|x| x.is_nan()) {
        return f64::NAN;
    }
    let mut v = xs.to_vec();
    let n = v.len();
    let mid = n / 2;
    v.select_nth_unstable_by(mid, f64::total_cmp);
    if n % 2 == 1 {
        v[mid]
    } else {
        let hi = v[mid];
        let lo = v[..mid].iter().copied().fold(f64::NEG_INFINITY, f64::max);
        (lo + hi) / 2.0
    }
}

/// `numpy.arange(start, stop, step)` for floats, including NumPy's fill rule
/// (`start + i * ((start + step) - start)`).
pub fn arange(start: f64, stop: f64, step: f64) -> Vec<f64> {
    let len = ((stop - start) / step).ceil();
    if !(len > 0.0) {
        return Vec::new();
    }
    let len = len as usize;
    let mut out = Vec::with_capacity(len);
    out.push(start);
    if len > 1 {
        let second = start + step;
        out.push(second);
        let delta = second - start;
        for i in 2..len {
            out.push(start + (i as f64) * delta);
        }
    }
    out
}

fn edge_padded_sliding<F: Fn(f64, f64) -> bool>(xs: &[f64], width: usize, evict: F) -> Vec<f64> {
    let n = xs.len();
    if n == 0 || width <= 1 {
        return xs.to_vec();
    }
    let half = width / 2;
    let total = n + 2 * half;
    let get = |i: usize| -> f64 {
        if i < half {
            xs[0]
        } else if i < half + n {
            xs[i - half]
        } else {
            xs[n - 1]
        }
    };
    let mut dq: VecDeque<usize> = VecDeque::with_capacity(width);
    let mut out = Vec::with_capacity(n);
    for i in 0..total {
        let val = get(i);
        while let Some(&back) = dq.back() {
            if evict(get(back), val) {
                dq.pop_back();
            } else {
                break;
            }
        }
        dq.push_back(i);
        if i + 1 >= width {
            let win_start = i + 1 - width;
            while let Some(&front) = dq.front() {
                if front < win_start {
                    dq.pop_front();
                } else {
                    break;
                }
            }
            out.push(get(*dq.front().unwrap()));
        }
    }
    out
}

/// `sliding_window_view(np.pad(x, w // 2, mode="edge"), w).max(axis=1)`.
pub fn sliding_max_edge_padded(xs: &[f64], width: usize) -> Vec<f64> {
    edge_padded_sliding(xs, width, |old, new| old <= new)
}

/// `sliding_window_view(np.pad(x, w // 2, mode="edge"), w).min(axis=1)`.
pub fn sliding_min_edge_padded(xs: &[f64], width: usize) -> Vec<f64> {
    edge_padded_sliding(xs, width, |old, new| old >= new)
}

/// `numpy.interp(xs, xp, fp)` for increasing `xp` (same slope formula).
pub fn interp(xs: &[f64], xp: &[f64], fp: &[f64]) -> Vec<f64> {
    if xp.is_empty() {
        return vec![f64::NAN; xs.len()];
    }
    let last = xp.len() - 1;
    xs.iter()
        .map(|&x| {
            if x > xp[last] {
                fp[last]
            } else if x < xp[0] {
                fp[0]
            } else {
                // j such that xp[j] <= x < xp[j+1]
                let j = xp.partition_point(|&t| t <= x) - 1;
                if j >= last {
                    fp[last]
                } else if xp[j] == x {
                    fp[j]
                } else {
                    let slope = (fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j]);
                    let r = slope * (x - xp[j]) + fp[j];
                    if r.is_nan() {
                        let r2 = slope * (x - xp[j + 1]) + fp[j + 1];
                        if r2.is_nan() && fp[j] == fp[j + 1] {
                            fp[j]
                        } else {
                            r2
                        }
                    } else {
                        r
                    }
                }
            }
        })
        .collect()
}

/// `pa_tester.TriangularWindowFilter(filter_window).smooth(times, values)`.
/// `times` may be one longer than `values` (as in `_calc_pa`).
pub fn triangular_smooth(times: &[f64], values: &[f64], filter_window: f64) -> Vec<f64> {
    let n = values.len();
    if n < 2 {
        return values.to_vec();
    }
    let diffs: Vec<f64> = times.windows(2).map(|w| w[1] - w[0]).collect();
    let dt = mean(&diffs);
    let half_w = 0.5 * filter_window;
    let ratio = half_w / dt;
    let hc = ratio.ceil();
    // max(math.ceil(half_w / dt), 1); NaN/inf dt makes NumPy produce
    // garbage, here the data is returned unfiltered instead.
    if !hc.is_finite() {
        return values.to_vec();
    }
    let h = if hc < 1.0 { 1usize } else { hc as usize };
    if h < 2 {
        return values.to_vec();
    }
    let frac = ratio - (h as f64) + 1.0;
    let center = h - 1;
    let m = 2 * h - 1;
    let mut tri = Vec::with_capacity(m);
    for k in 0..h {
        tri.push(k as f64 + frac);
    }
    for k in (0..(h - 1)).rev() {
        tri.push(k as f64 + frac);
    }
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let lo = i.saturating_sub(center);
        let hi = (i + center + 1).min(n);
        let mut num = 0.0;
        let mut den = 0.0;
        for d in lo..hi {
            let w = tri[d + center - i];
            num += values[d] * w;
            den += w;
        }
        out.push(num / den);
    }
    out
}

/// Solve a 2x2 system with partial pivoting (as LAPACK dgesv would).
pub fn solve_2x2(a: [[f64; 2]; 2], b: [f64; 2]) -> Option<[f64; 2]> {
    let (r0, b0, r1, b1) = if a[1][0].abs() > a[0][0].abs() {
        (a[1], b[1], a[0], b[0])
    } else {
        (a[0], b[0], a[1], b[1])
    };
    if r0[0] == 0.0 || !r0[0].is_finite() {
        return None;
    }
    let f = r1[0] / r0[0];
    let u11 = r1[1] - f * r0[1];
    if u11 == 0.0 || !u11.is_finite() {
        return None;
    }
    let x1 = (b1 - f * b0) / u11;
    let x0 = (b0 - r0[1] * x1) / r0[0];
    if x0.is_finite() && x1.is_finite() {
        Some([x0, x1])
    } else {
        None
    }
}

/// Solve a 3x3 system with Gaussian elimination and partial pivoting.
pub fn solve_3x3(mut a: [[f64; 3]; 3], mut b: [f64; 3]) -> Option<[f64; 3]> {
    for col in 0..3 {
        let mut piv_row = col;
        let mut piv_val = a[col][col].abs();
        for (r, row) in a.iter().enumerate().skip(col + 1) {
            let v = row[col].abs();
            if v > piv_val {
                piv_val = v;
                piv_row = r;
            }
        }
        if piv_val == 0.0 || !piv_val.is_finite() {
            return None;
        }
        if piv_row != col {
            a.swap(col, piv_row);
            b.swap(col, piv_row);
        }
        let diag = a[col][col];
        for r in (col + 1)..3 {
            let factor = a[r][col] / diag;
            a[r][col] = 0.0;
            for c in (col + 1)..3 {
                a[r][c] -= factor * a[col][c];
            }
            b[r] -= factor * b[col];
        }
    }
    let mut x = [0.0; 3];
    for i in (0..3).rev() {
        let mut s = b[i];
        for c in (i + 1)..3 {
            s -= a[i][c] * x[c];
        }
        x[i] = s / a[i][i];
        if !x[i].is_finite() {
            return None;
        }
    }
    Some(x)
}

/// Klipper `mathutil.coordinate_descent` for a single parameter.
/// Returns the final parameter value; `f` is called for every evaluation.
pub fn coordinate_descent_1d<F: FnMut(f64) -> f64>(start: f64, mut f: F) -> f64 {
    let mut x = start;
    let mut dp = 1.0f64;
    let mut best_err = f(x);
    let threshold = 0.00001;
    let mut rounds = 0;
    while dp > threshold && rounds < 10000 {
        rounds += 1;
        let orig = x;
        x = orig + dp;
        let err = f(x);
        if err < best_err {
            best_err = err;
            dp *= 1.1;
            continue;
        }
        x = orig - dp;
        let err = f(x);
        if err < best_err {
            best_err = err;
            dp *= 1.1;
            continue;
        }
        x = orig;
        dp *= 0.9;
    }
    x
}

/// `scipy.optimize.minimize_scalar(f, bounds=(ax, bx), method='bounded',
/// options={'xatol': xatol, 'maxiter': max_iter})`. Returns (x, f(x), nfev).
pub fn brent_minimize_bounded<F>(
    mut f: F,
    ax: f64,
    bx: f64,
    xatol: f64,
    max_iter: usize,
) -> (f64, f64, usize)
where
    F: FnMut(f64) -> f64,
{
    let sqrt_eps = (2.2e-16f64).sqrt();
    let golden_mean = 0.5 * (3.0 - 5.0f64.sqrt());
    let mut a = ax;
    let mut b = bx;
    let mut fulc = a + golden_mean * (b - a);
    let mut nfc = fulc;
    let mut xf = fulc;
    let mut rat: f64 = 0.0;
    let mut e: f64 = 0.0;
    let mut fx = f(xf);
    let mut num = 1usize;
    let mut ffulc = fx;
    let mut fnfc = fx;
    let mut xm = 0.5 * (a + b);
    let mut tol1 = sqrt_eps * xf.abs() + xatol / 3.0;
    let mut tol2 = 2.0 * tol1;

    while (xf - xm).abs() > (tol2 - 0.5 * (b - a)) {
        let mut golden = true;
        if e.abs() > tol1 {
            golden = false;
            let r = (xf - nfc) * (fx - ffulc);
            let mut q = (xf - fulc) * (fx - fnfc);
            let mut p = (xf - fulc) * q - (xf - nfc) * r;
            q = 2.0 * (q - r);
            if q > 0.0 {
                p = -p;
            }
            q = q.abs();
            let r = e;
            e = rat;
            if p.abs() < (0.5 * q * r).abs() && p > q * (a - xf) && p < q * (b - xf) {
                rat = (p + 0.0) / q;
                let x = xf + rat;
                if (x - a) < tol2 || (b - x) < tol2 {
                    let si = if xm - xf >= 0.0 { 1.0 } else { -1.0 };
                    rat = tol1 * si;
                }
            } else {
                golden = true;
            }
        }
        if golden {
            e = if xf >= xm { a - xf } else { b - xf };
            rat = golden_mean * e;
        }
        let si = if rat >= 0.0 { 1.0 } else { -1.0 };
        let x = xf + si * rat.abs().max(tol1);
        let fu = f(x);
        num += 1;
        if fu <= fx {
            if x >= xf {
                a = xf;
            } else {
                b = xf;
            }
            fulc = nfc;
            ffulc = fnfc;
            nfc = xf;
            fnfc = fx;
            xf = x;
            fx = fu;
        } else {
            if x < xf {
                a = x;
            } else {
                b = x;
            }
            if fu <= fnfc || nfc == xf {
                fulc = nfc;
                ffulc = fnfc;
                nfc = x;
                fnfc = fu;
            } else if fu <= ffulc || fulc == xf || fulc == nfc {
                fulc = x;
                ffulc = fu;
            }
        }
        xm = 0.5 * (a + b);
        tol1 = sqrt_eps * xf.abs() + xatol / 3.0;
        tol2 = 2.0 * tol1;
        if num >= max_iter {
            break;
        }
    }
    (xf, fx, num)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pairwise_sum_small_and_large() {
        assert_eq!(pairwise_sum(&[]), 0.0);
        assert_eq!(pairwise_sum(&[1.0, 2.0, 3.0]), 6.0);
        let v: Vec<f64> = (0..1000).map(|i| i as f64).collect();
        assert_eq!(pairwise_sum(&v), 499500.0);
    }

    #[test]
    fn median_odd_and_even() {
        assert_eq!(median(&[3.0, 1.0, 2.0]), 2.0);
        assert_eq!(median(&[4.0, 1.0, 3.0, 2.0]), 2.5);
        assert!(median(&[]).is_nan());
        assert!(median(&[1.0, f64::NAN]).is_nan());
    }

    #[test]
    fn sliding_max_min_match_bruteforce() {
        let data = vec![1.0, 5.0, 2.0, 0.0, 0.0, 4.0, 5.0, 3.0, 1.0];
        let w = 5;
        let half = w / 2;
        let mut padded = vec![data[0]; half];
        padded.extend_from_slice(&data);
        padded.extend(std::iter::repeat(data[data.len() - 1]).take(half));
        let mx: Vec<f64> = padded.windows(w).map(|s| s.iter().copied().fold(f64::MIN, f64::max)).collect();
        let mn: Vec<f64> = padded.windows(w).map(|s| s.iter().copied().fold(f64::MAX, f64::min)).collect();
        assert_eq!(sliding_max_edge_padded(&data, w), mx);
        assert_eq!(sliding_min_edge_padded(&data, w), mn);
    }

    #[test]
    fn arange_matches_numpy_rule() {
        let a = arange(0.0, 0.45 + 1e-9, 0.005);
        assert_eq!(a.len(), 91);
        let b = arange(10.7, 11.0, 0.0005);
        // (11.0 - 10.7) / 0.0005 = 600.0000000000014 -> NumPy also gives 601
        assert_eq!(b.len(), 601);
        let delta = (10.7 + 0.0005) - 10.7;
        assert_eq!(b[600], 10.7 + 600.0 * delta);
    }

    #[test]
    fn interp_matches_numpy() {
        let xp = [0.0, 1.0, 3.0];
        let fp = [10.0, 20.0, 40.0];
        let ys = interp(&[-1.0, 0.0, 0.5, 2.0, 3.0, 5.0], &xp, &fp);
        assert_eq!(ys, vec![10.0, 10.0, 15.0, 30.0, 40.0, 40.0]);
    }

    #[test]
    fn linear_solvers() {
        let s2 = solve_2x2([[2.0, 1.0], [1.0, 3.0]], [5.0, 10.0]).unwrap();
        assert!((s2[0] - 1.0).abs() < 1e-12 && (s2[1] - 3.0).abs() < 1e-12);
        let s3 = solve_3x3([[0.0, 2.0, 1.0], [1.0, -2.0, -3.0], [-1.0, 1.0, 2.0]], [-8.0, 0.0, 3.0]).unwrap();
        assert!((s3[0] + 4.0).abs() < 1e-12 && (s3[1] + 5.0).abs() < 1e-12 && (s3[2] - 2.0).abs() < 1e-12);
        assert!(solve_2x2([[1.0, 2.0], [2.0, 4.0]], [1.0, 2.0]).is_none());
    }

    #[test]
    fn optimizers_find_minimum() {
        let (x, fx, _) = brent_minimize_bounded(|x| (x - 22.222).powi(2) + 3.0, 0.1, 1000.0, 1e-8, 500);
        assert!((x - 22.222).abs() < 1e-6);
        assert!((fx - 3.0).abs() < 1e-10);
        let c = coordinate_descent_1d(10.0, |x| (x - 22.222).powi(2));
        assert!((c - 22.222).abs() < 1e-4);
    }

    #[test]
    fn triangular_smooth_preserves_constant_and_linear_interior() {
        let times: Vec<f64> = (0..100).map(|i| i as f64 * 0.001).collect();
        let sm = triangular_smooth(&times, &vec![42.5; 100], 0.01);
        assert!(sm.iter().all(|v| (v - 42.5).abs() < 1e-12));
        let lin: Vec<f64> = (0..100).map(|i| i as f64).collect();
        let sl = triangular_smooth(&times, &lin, 0.01);
        assert!((sl[50] - 50.0).abs() < 1e-9);
    }
}
