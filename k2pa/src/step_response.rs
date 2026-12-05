//! `k2pa step-response`: the numerical part of pa_tester's
//! `StepResponseTest` (window matching, triangular smoothing, phase 1
//! per-window and phase 2 joint fits of A + B*exp(-C*t) [+ D*t]).
//! Reads JSON on stdin, prints JSON on stdout.

use serde::Deserialize;

use crate::pyfmt::{py_fmt_e, py_fmt_f, py_round, Json};
use crate::stats::{brent_minimize_bounded, coordinate_descent_1d, mean, solve_2x2, solve_3x3, triangular_smooth};

pub const FORCE_EPS: f64 = 1e-5;
const FILTER_SKIP_FRACTION_AT_FRONT: f64 = 0.20;
const PHASE1_FIT_FRACTION: f64 = 0.8;
const PHASE2_TAU_MULT: f64 = 4.0;
const MAX_DRIFT_RATIO: f64 = 0.5;
const WEIGHT_ALPHA: f64 = 10.0;
const WEIGHT_POWER: f64 = 2.0;
const C_MIN: f64 = 0.1;
const C_MAX: f64 = 1000.0;

#[derive(Debug, Clone, Copy)]
pub struct MoveData {
    pub print_time: f64,
    pub move_t: f64,
    pub start_v: f64,
    pub accel: f64,
}

impl From<[f64; 4]> for MoveData {
    fn from(a: [f64; 4]) -> Self {
        MoveData { print_time: a[0], move_t: a[1], start_v: a[2], accel: a[3] }
    }
}

#[derive(Debug, Clone)]
pub struct WindowData {
    pub velocity: f64,
    pub times: Vec<f64>,
    pub data: Vec<f64>,
    pub accel: f64,
    pub idx: usize,
}

/// `pa_tester.velocity_key`.
pub fn velocity_key(v: f64) -> f64 {
    py_round(v, 4)
}

/// `pa_tester.detect_force_sign`.
pub fn detect_force_sign(all_samples: &[(f64, f64)], all_moves: &[MoveData]) -> Option<i32> {
    let cv: Vec<&MoveData> = all_moves.iter().filter(|m| m.accel == 0.0).collect();
    if cv.len() < 2 {
        return None;
    }
    let (m0, m1) = (cv[cv.len() - 2], cv[cv.len() - 1]);
    let times = (m0.print_time, m1.print_time, m1.print_time + m1.move_t);
    let last: Vec<f64> = all_samples.iter().filter(|s| times.1 <= s.0 && s.0 < times.2).map(|s| s.1).collect();
    let prev: Vec<f64> = all_samples.iter().filter(|s| times.0 <= s.0 && s.0 < times.1).map(|s| s.1).collect();
    if last.len() < 2 || prev.len() < 2 {
        return None;
    }
    let diff = prev.iter().sum::<f64>() / prev.len() as f64 - last.iter().sum::<f64>() / last.len() as f64;
    if diff > FORCE_EPS {
        Some(1)
    } else if diff < -FORCE_EPS {
        Some(-1)
    } else {
        None
    }
}

/// `pa_tester._match_samples_to_moves`.
pub fn match_samples_to_moves(
    moves: &[(MoveData, f64)],
    all_samples: &[(f64, f64)],
    move_extra_window: f64,
    max_start_gap: f64,
    start_time_span: f64,
) -> Vec<WindowData> {
    if all_samples.is_empty() {
        return Vec::new();
    }
    let mut samples = all_samples.to_vec();
    samples.sort_by(|a, b| a.0.total_cmp(&b.0)); // list.sort is stable too
    let st: Vec<f64> = samples.iter().map(|s| s.0).collect();
    let half_window = 0.5 * move_extra_window;
    let mut out = Vec::new();
    for (idx, (mv, window_accel)) in moves.iter().enumerate() {
        let start_time = mv.print_time;
        let end_time = mv.print_time + mv.move_t;
        let lo = st.partition_point(|&t| t < start_time - half_window);
        let hi = st.partition_point(|&t| t <= end_time + half_window);
        let has_window = hi > lo;
        if has_window && max_start_gap > 0.0 {
            let span_end = start_time + start_time_span;
            let lo0 = st.partition_point(|&t| t < start_time);
            let hi0 = st.partition_point(|&t| t <= span_end);
            let mut points = Vec::with_capacity(hi0.saturating_sub(lo0) + 2);
            points.push(start_time);
            if hi0 > lo0 {
                points.extend_from_slice(&st[lo0..hi0]);
            }
            points.push(span_end);
            let max_gap = points.windows(2).map(|w| w[1] - w[0]).fold(f64::NEG_INFINITY, f64::max);
            if max_gap > max_start_gap {
                continue;
            }
        }
        if has_window {
            out.push(WindowData {
                velocity: mv.start_v + mv.accel * mv.move_t,
                times: samples[lo..hi].iter().map(|s| s.0).collect(),
                data: samples[lo..hi].iter().map(|s| s.1).collect(),
                accel: *window_accel,
                idx,
            });
        }
    }
    out
}

/// `pa_tester._smooth_windows`.
pub fn smooth_windows(windows: &[WindowData], filter_window: f64) -> Vec<WindowData> {
    windows
        .iter()
        .map(|w| WindowData { data: triangular_smooth(&w.times, &w.data, filter_window), ..w.clone() })
        .collect()
}

/// `pa_tester._group_windows_by_velocity` (dict insertion order kept).
pub fn group_windows_by_velocity(windows: Vec<WindowData>) -> Vec<(f64, Vec<WindowData>)> {
    let mut groups: Vec<(f64, Vec<WindowData>)> = Vec::new();
    for w in windows {
        let vk = velocity_key(w.velocity);
        match groups.iter_mut().find(|g| g.0 == vk) {
            Some(g) => g.1.push(w),
            None => groups.push((vk, vec![w])),
        }
    }
    groups
}

fn filter_cv_moves(all_moves: &[MoveData]) -> Vec<(MoveData, f64)> {
    let mut cv = Vec::new();
    let mut prior_accel = 0.0;
    for m in all_moves {
        if m.accel == 0.0 {
            cv.push((*m, prior_accel));
        }
        prior_accel = m.accel;
    }
    cv
}

struct Prepared {
    dt_fit: Vec<f64>,
    data_fit: Vec<f64>,
    sqrt_w: Vec<f64>,
    data_range: f64,
}

#[derive(Clone)]
struct Solution {
    idx: usize,
    a: f64,
    b: f64,
    c: f64,
    d: Option<f64>,
}

#[derive(Clone)]
struct Fit {
    tau: Option<f64>,
    status: &'static str,
    mse: Option<f64>,
    n_evals: usize,
    n_fits: usize,
    solutions: Option<Vec<Solution>>,
}

impl Fit {
    fn failed(status: &'static str) -> Fit {
        Fit { tau: None, status, mse: None, n_evals: 0, n_fits: 0, solutions: None }
    }
}

struct Fitter {
    max_fit_mse: f64,
    filter_window: f64,
    use_scipy: bool,
}

impl Fitter {
    fn prepare(&self, windows: &[&WindowData], dt_limit: f64, drift: Option<&[Option<f64>]>) -> (Vec<Prepared>, Vec<usize>, f64) {
        let mut out = Vec::new();
        let mut indices = Vec::new();
        let mut dt_max_global = 0.0f64;
        let skip_time = FILTER_SKIP_FRACTION_AT_FRONT * self.filter_window;
        let p = WEIGHT_POWER;
        let gamma = WEIGHT_ALPHA.powf(1.0 / p) - 1.0;
        for w in windows {
            let d = match drift {
                Some(dv) => match dv.get(w.idx).copied().flatten() {
                    Some(d) => d,
                    None => continue,
                },
                None => 0.0,
            };
            if w.times.is_empty() {
                continue;
            }
            let t0 = w.times[0];
            let mut dt_fit = Vec::new();
            let mut data_fit = Vec::new();
            for (&t, &f) in w.times.iter().zip(&w.data) {
                let dt = t - t0;
                let v = f - d * dt;
                if dt >= skip_time && dt < dt_limit {
                    dt_fit.push(dt - skip_time);
                    data_fit.push(v);
                }
            }
            if dt_fit.len() < 3 {
                continue;
            }
            let mx = data_fit.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let mn = data_fit.iter().copied().fold(f64::INFINITY, f64::min);
            let data_range = mx - mn;
            if data_range < FORCE_EPS {
                continue;
            }
            let dt_max = *dt_fit.last().unwrap();
            if !(dt_max > 0.0) {
                continue;
            }
            dt_max_global = dt_max_global.max(dt_max);
            // (gamma / (1 + gamma*t/dt_max)) ** -1 (NumPy takes the reciprocal)
            let sqrt_w = dt_fit.iter().map(|&t| 1.0 / (gamma / (1.0 + gamma * t / dt_max))).collect();
            out.push(Prepared { dt_fit, data_fit, sqrt_w, data_range });
            indices.push(w.idx);
        }
        (out, indices, dt_max_global)
    }

    fn solve_wls(wd: &Prepared, c: f64, fit_drift: bool, scratch: &mut Vec<f64>) -> Option<([f64; 3], f64)> {
        scratch.clear();
        scratch.extend(wd.dt_fit.iter().map(|&t| (-c * t).exp()));
        let n = wd.dt_fit.len();
        let sol = if fit_drift {
            let mut a = [[0.0f64; 3]; 3];
            let mut b = [0.0f64; 3];
            for i in 0..n {
                let sw = wd.sqrt_w[i];
                let x = [sw, sw * scratch[i], sw * wd.dt_fit[i]];
                let y = sw * wd.data_fit[i];
                for r in 0..3 {
                    for k in 0..3 {
                        a[r][k] += x[r] * x[k];
                    }
                    b[r] += x[r] * y;
                }
            }
            solve_3x3(a, b)?
        } else {
            let mut a = [[0.0f64; 2]; 2];
            let mut b = [0.0f64; 2];
            for i in 0..n {
                let sw = wd.sqrt_w[i];
                let x = [sw, sw * scratch[i]];
                let y = sw * wd.data_fit[i];
                for r in 0..2 {
                    for k in 0..2 {
                        a[r][k] += x[r] * x[k];
                    }
                    b[r] += x[r] * y;
                }
            }
            let s = solve_2x2(a, b)?;
            [s[0], s[1], 0.0]
        };
        let mut rss = 0.0;
        for i in 0..n {
            let sw = wd.sqrt_w[i];
            let mut pred = sw * sol[0] + sw * scratch[i] * sol[1];
            if fit_drift {
                pred += sw * wd.dt_fit[i] * sol[2];
            }
            let r = sw * wd.data_fit[i] - pred;
            rss += r * r;
        }
        Some((sol, rss))
    }

    fn cost(window_data: &[Prepared], c: f64, fit_drift: bool, scratch: &mut Vec<f64>) -> f64 {
        if c <= C_MIN || c >= C_MAX {
            return 1e12;
        }
        let mut total = 0.0;
        for wd in window_data {
            match Self::solve_wls(wd, c, fit_drift, scratch) {
                Some((_, rss)) => total += rss / (wd.data_range * wd.data_range),
                None => return 1e12,
            }
        }
        total
    }

    fn build_c_candidates(c0: f64, full: bool) -> Vec<f64> {
        let mut cands = vec![10.0, c0, 2.0 * c0, 10.0 * c0];
        if full {
            cands.extend_from_slice(&[c0 / 10.0, c0 / 2.0, 1.0, 100.0]);
        }
        let mut out: Vec<f64> = Vec::new();
        for c in cands {
            let cr = py_round(c, 4);
            if cr > C_MIN && cr < C_MAX && !out.contains(&cr) {
                out.push(cr);
            }
        }
        out.sort_by(f64::total_cmp);
        out
    }

    fn run_fit(&self, window_data: &[Prepared], fit_drift: bool, n_total: usize, cands: &[f64]) -> Result<Fit, String> {
        let mut scratch = Vec::new();
        let mut evals = 0usize;
        let mut cost = |c: f64| {
            evals += 1;
            Self::cost(window_data, c, fit_drift, &mut scratch)
        };
        let (best_c, best_cost, n_fits) = if self.use_scipy {
            let (x, fx, _) = brent_minimize_bounded(&mut cost, C_MIN, C_MAX, 1e-8, 500);
            (Some(x), fx, 1)
        } else {
            let mut best_c = None;
            let mut best_cost = f64::INFINITY;
            for &c0 in cands {
                let c = coordinate_descent_1d(c0, &mut cost);
                let cst = cost(c);
                if cst < best_cost {
                    best_cost = cst;
                    best_c = Some(c);
                }
            }
            (best_c, best_cost, cands.len())
        };
        let best_c = best_c.ok_or_else(|| "KeyError: 'C' (no finite fit cost)".to_string())?;
        let mse = best_cost / n_total as f64;
        Ok(Fit {
            tau: Some(1.0 / best_c),
            status: if mse > self.max_fit_mse { "high_mse" } else { "ok" },
            mse: Some(mse),
            n_evals: evals,
            n_fits,
            solutions: None,
        })
    }

    fn fit_window_phase1(&self, w: &WindowData, force_sign: f64) -> Result<Fit, String> {
        let dt_last = w.times.last().map(|t| t - w.times[0]).unwrap_or(0.0);
        let dt_limit = dt_last * PHASE1_FIT_FRACTION;
        let (wd, _, dt_max) = self.prepare(&[w], dt_limit, None);
        if wd.is_empty() {
            return Ok(Fit::failed("too_few_after_skip"));
        }
        let n_total = wd[0].dt_fit.len();
        let cands = Self::build_c_candidates(1.0 / dt_max, false);
        let fit = self.run_fit(&wd, true, n_total, &cands)?;
        let c = 1.0 / fit.tau.unwrap();
        let (sol, _) = Self::solve_wls(&wd[0], c, true, &mut Vec::new())
            .ok_or_else(|| "LinAlgError: Singular matrix".to_string())?;
        let status = if force_sign * w.accel * sol[1] > 0.0 {
            "wrong_b_sign"
        } else if sol[2].abs() * dt_limit > sol[1].abs() * MAX_DRIFT_RATIO {
            "high_drift"
        } else {
            fit.status
        };
        Ok(Fit {
            status,
            solutions: Some(vec![Solution { idx: w.idx, a: sol[0], b: sol[1], c, d: Some(sol[2]) }]),
            ..fit
        })
    }

    fn fit_velocity_phase2(&self, windows: &[WindowData], approx_tau: f64, drift: &[Option<f64>]) -> Result<Fit, String> {
        let dt_limit = PHASE2_TAU_MULT * approx_tau;
        let refs: Vec<&WindowData> = windows.iter().collect();
        let (wd, indices, _) = self.prepare(&refs, dt_limit, Some(drift));
        if wd.is_empty() {
            return Ok(Fit::failed("no_valid_windows"));
        }
        let n_total = wd.iter().map(|w| w.dt_fit.len()).sum();
        let cands = Self::build_c_candidates(1.0 / approx_tau, true);
        let fit = self.run_fit(&wd, false, n_total, &cands)?;
        let c = 1.0 / fit.tau.unwrap();
        let mut sols = Vec::new();
        let mut scratch = Vec::new();
        for (w, &idx) in wd.iter().zip(&indices) {
            let (sol, _) = Self::solve_wls(w, c, false, &mut scratch)
                .ok_or_else(|| "LinAlgError: Singular matrix".to_string())?;
            sols.push(Solution { idx, a: sol[0], b: sol[1], c, d: drift[idx] });
        }
        Ok(Fit { solutions: Some(sols), ..fit })
    }
}

/// `StepResponseTest._aggregate_taus` (insertion ordered).
fn aggregate_taus(fits: &[(f64, Fit)]) -> (Vec<(f64, f64)>, Option<f64>) {
    let mut by_v: Vec<(f64, Vec<f64>)> = Vec::new();
    for (vk, fit) in fits {
        if fit.status == "ok" {
            if let Some(tau) = fit.tau {
                match by_v.iter_mut().find(|g| g.0 == *vk) {
                    Some(g) => g.1.push(tau),
                    None => by_v.push((*vk, vec![tau])),
                }
            }
        }
    }
    let agg: Vec<(f64, f64)> = by_v.iter().map(|(v, t)| (*v, mean(t))).collect();
    let overall = if agg.is_empty() { None } else { Some(mean(&agg.iter().map(|a| a.1).collect::<Vec<_>>())) };
    (agg, overall)
}

/// `StepResponseTest._build_report`.
fn build_report(label: &str, fits: &[(f64, Fit)], vtaus: &[(f64, f64)], overall: Option<f64>, n_evals: usize, n_fits: usize) -> Vec<String> {
    let fmt_row = |c: [&str; 9]| {
        format!(
            "  {:<4} {:<6} {:<10} {:<10} {:<8} {:<8} {:<7} {:<8} {:<18}",
            c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7], c[8]
        )
    };
    let ok = fits.iter().filter(|f| f.1.status == "ok").count();
    let fail = fits.len() - ok;
    let mut lines = vec![format!("--- {} Fit Results ---", label)];
    lines.push(fmt_row(["W#", "v", "A", "B", "C", "D", "tau", "MSE", "status"]));
    lines.push(format!("  {}", "-".repeat(76)));
    let mut rows: Vec<(i64, [String; 9])> = Vec::new();
    for (vk, fit) in fits {
        let tau_s = fit.tau.map(|t| py_fmt_f(t, 4)).unwrap_or_else(|| "N/A".into());
        let mse_s = fit.mse.map(|m| py_fmt_e(m, 1)).unwrap_or_else(|| "N/A".into());
        match &fit.solutions {
            Some(sols) if !sols.is_empty() => {
                for s in sols {
                    let idx = (s.idx + 1) as i64;
                    rows.push((idx, [
                        idx.to_string(),
                        py_fmt_f(*vk, 2),
                        py_fmt_f(s.a, 2),
                        py_fmt_f(s.b, 2),
                        py_fmt_f(s.c, 2),
                        s.d.map(|d| py_fmt_f(d, 2)).unwrap_or_else(|| "N/A".into()),
                        tau_s.clone(),
                        mse_s.clone(),
                        fit.status.to_string(),
                    ]));
                }
            }
            _ => rows.push((-1, [
                "-1".into(),
                py_fmt_f(*vk, 2),
                "N/A".into(),
                "N/A".into(),
                "N/A".into(),
                "N/A".into(),
                tau_s,
                mse_s,
                fit.status.to_string(),
            ])),
        }
    }
    rows.sort_by_key(|r| r.0);
    for (_, r) in &rows {
        lines.push(fmt_row([&r[0], &r[1], &r[2], &r[3], &r[4], &r[5], &r[6], &r[7], &r[8]]));
    }
    lines.push(String::new());
    lines.push(format!("  {} fits succeeded: {}  failed: {}  total: {}", label, ok, fail, ok + fail));
    lines.push(String::new());
    if !vtaus.is_empty() {
        lines.push(format!("  {} tau by velocity:", label));
        let mut sorted = vtaus.to_vec();
        sorted.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (v, t) in sorted {
            lines.push(format!("    v={}  mean_tau={}", py_fmt_f(v, 2), py_fmt_f(t, 6)));
        }
        lines.push(String::new());
    }
    if let Some(o) = overall {
        lines.push(format!("  overall_tau={}", py_fmt_f(o, 6)));
        lines.push(String::new());
    }
    let avg = if n_fits > 0 { n_evals as f64 / n_fits as f64 } else { 0.0 };
    lines.push(format!("  Optimization func evals: {} total, {} avg/call", n_evals, py_fmt_f(avg, 1)));
    lines.push(String::new());
    lines
}

fn default_filter_window() -> f64 {
    0.01
}
fn default_max_fit_mse() -> f64 {
    0.001
}
fn default_start_time_span() -> f64 {
    0.04
}
fn default_true() -> bool {
    true
}

#[derive(Debug, Deserialize)]
pub struct StepResponseInput {
    /// Force samples [[print_time, value], ...]
    pub samples: Vec<[f64; 2]>,
    /// All extruder trapq moves [[print_time, move_t, start_v, accel], ...]
    pub moves: Vec<[f64; 4]>,
    #[serde(default = "default_filter_window")]
    pub filter_window: f64,
    #[serde(default = "default_max_fit_mse")]
    pub max_fit_mse: f64,
    #[serde(default)]
    pub max_start_gap: f64,
    #[serde(default = "default_start_time_span")]
    pub start_time_span: f64,
    /// 1 or -1; 0 detects it from the last two constant-velocity moves
    #[serde(default)]
    pub force_sign: i32,
    /// Skip the purge (first) and force sign test (last two) CV moves
    #[serde(default = "default_true")]
    pub skip_bookend_moves: bool,
    /// Bounded Brent (pa_tester use_scipy: True) instead of coordinate descent
    #[serde(default)]
    pub use_scipy: bool,
}

fn status_only(status: &str, force_sign: Option<i32>) -> Json {
    Json::obj(vec![
        ("status", Json::Str(status.into())),
        ("force_sign", force_sign.map(|s| Json::Int(s as i64)).unwrap_or(Json::Null)),
        ("velocity_taus", Json::List(vec![])),
        ("overall_tau", Json::Null),
        ("phase1_velocity_taus", Json::List(vec![])),
        ("phase1_report", Json::List(vec![])),
        ("phase2_report", Json::List(vec![])),
    ])
}

fn pairs_json(v: &[(f64, f64)]) -> Json {
    Json::List(v.iter().map(|&(a, b)| Json::floats(&[a, b])).collect())
}

fn lines_json(v: Vec<String>) -> Json {
    Json::List(v.into_iter().map(Json::Str).collect())
}

pub fn run(input: StepResponseInput) -> Result<Json, String> {
    let samples: Vec<(f64, f64)> = input.samples.iter().map(|s| (s[0], s[1])).collect();
    let moves: Vec<MoveData> = input.moves.iter().map(|&m| m.into()).collect();
    let force_sign = if input.force_sign != 0 {
        input.force_sign.signum()
    } else {
        match detect_force_sign(&samples, &moves) {
            Some(s) => s,
            None => return Ok(status_only("no_force_sign", None)),
        }
    };
    let all_cv = filter_cv_moves(&moves);
    let cv: Vec<(MoveData, f64)> = if !input.skip_bookend_moves {
        all_cv
    } else if all_cv.len() > 3 {
        all_cv[1..all_cv.len() - 2].to_vec()
    } else {
        Vec::new()
    };
    if cv.is_empty() {
        return Ok(status_only("no_moves", Some(force_sign)));
    }
    let windows = match_samples_to_moves(&cv, &samples, 0.0, input.max_start_gap, input.start_time_span);
    if windows.is_empty() {
        return Ok(status_only("no_samples", Some(force_sign)));
    }
    let smoothed = smooth_windows(&windows, input.filter_window);
    let num_windows = smoothed.iter().map(|w| w.idx).max().unwrap() + 1;
    let groups = group_windows_by_velocity(smoothed);
    let fitter = Fitter { max_fit_mse: input.max_fit_mse, filter_window: input.filter_window, use_scipy: input.use_scipy };

    // Phase 1: rough tau fit per window
    let mut p1: Vec<(f64, Fit)> = Vec::new();
    for (vk, group) in &groups {
        for w in group {
            p1.push((*vk, fitter.fit_window_phase1(w, force_sign as f64)?));
        }
    }
    let (p1_taus, p1_overall) = aggregate_taus(&p1);
    let p1_report = build_report(
        "Phase 1 (rough)",
        &p1,
        &p1_taus,
        p1_overall,
        p1.iter().map(|f| f.1.n_evals).sum(),
        p1.iter().map(|f| f.1.n_fits).sum(),
    );
    if p1_taus.len() < groups.len() {
        return Ok(Json::obj(vec![
            ("status", Json::Str("noisy_data".into())),
            ("force_sign", Json::Int(force_sign as i64)),
            ("velocity_taus", Json::List(vec![])),
            ("overall_tau", Json::Null),
            ("phase1_velocity_taus", pairs_json(&p1_taus)),
            ("phase1_report", lines_json(p1_report)),
            ("phase2_report", Json::List(vec![])),
        ]));
    }
    let mut drift: Vec<Option<f64>> = vec![None; num_windows];
    for (_, fit) in &p1 {
        if fit.status == "ok" {
            if let Some(sols) = &fit.solutions {
                for s in sols {
                    drift[s.idx] = s.d;
                }
            }
        }
    }
    // Phase 2: refined joint fit per velocity group
    let mut p2: Vec<(f64, Fit)> = Vec::new();
    for (vk, group) in &groups {
        let approx_tau = p1_taus.iter().find(|t| t.0 == *vk).unwrap().1;
        p2.push((*vk, fitter.fit_velocity_phase2(group, approx_tau, &drift)?));
    }
    let (p2_taus, p2_overall) = aggregate_taus(&p2);
    let p2_report = build_report(
        "Phase 2",
        &p2,
        &p2_taus,
        p2_overall,
        p2.iter().map(|f| f.1.n_evals).sum(),
        p2.iter().map(|f| f.1.n_fits).sum(),
    );
    Ok(Json::obj(vec![
        ("status", Json::Str("ok".into())),
        ("force_sign", Json::Int(force_sign as i64)),
        ("velocity_taus", pairs_json(&p2_taus)),
        ("overall_tau", Json::opt_f(p2_overall)),
        ("phase1_velocity_taus", pairs_json(&p1_taus)),
        ("phase1_report", lines_json(p1_report)),
        ("phase2_report", lines_json(p2_report)),
    ]))
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use crate::pyfmt::dumps;

    /// Purge, 4 slow/fast pairs, then the medium/slow force sign test, with
    /// a first-order nozzle (time constant tau) sampled at 1 kHz.
    pub fn synth(tau: f64, sign: f64, drift: f64, gap_in_first: bool) -> (Vec<[f64; 2]>, Vec<[f64; 4]>) {
        let (slow, fast, med) = (1.0, 5.0, 3.0);
        let (seg, acc_t, dt) = (0.5, 0.04, 0.001);
        let mut moves: Vec<[f64; 4]> = vec![[0.0, 0.5, fast, 0.0]];
        let mut t = 0.5;
        let mut cur = fast;
        let mut plan = Vec::new();
        for _ in 0..4 {
            plan.push(slow);
            plan.push(fast);
        }
        plan.push(med);
        plan.push(slow);
        for v in plan {
            moves.push([t, acc_t, cur, (v - cur) / acc_t]);
            t += acc_t;
            moves.push([t, seg, v, 0.0]);
            t += seg;
            cur = v;
        }
        let n = (t / dt) as usize;
        let mut q = fast;
        let mut out = Vec::new();
        for i in 0..n {
            let ti = i as f64 * dt;
            let m = moves.iter().find(|m| ti >= m[0] && ti < m[0] + m[1]).unwrap();
            let v = m[2] + m[3] * (ti - m[0]);
            q += dt / tau * (v - q);
            let first = 0.5 + acc_t;
            if gap_in_first && ti > first + 0.004 && ti < first + 0.03 {
                continue;
            }
            let noise = 0.5 * ((i as f64 * 12.9898).sin() * 43758.5453).fract();
            out.push([ti, sign * 1000.0 * q + drift * ti + noise]);
        }
        (out, moves)
    }

    fn input(samples: Vec<[f64; 2]>, moves: Vec<[f64; 4]>, gap: f64, sign: i32) -> StepResponseInput {
        StepResponseInput {
            samples,
            moves,
            filter_window: 0.01,
            max_fit_mse: 0.001,
            max_start_gap: gap,
            start_time_span: 0.04,
            force_sign: sign,
            skip_bookend_moves: true,
            use_scipy: false,
        }
    }

    fn overall(j: &Json) -> f64 {
        let s = dumps(j);
        let key = "\"overall_tau\": ";
        let i = s.find(key).unwrap() + key.len();
        s[i..].split(|c| c == ',' || c == '}').next().unwrap().parse().unwrap()
    }

    #[test]
    fn recovers_tau_with_detected_sign_for_both_polarities() {
        for &sign in &[1.0, -1.0] {
            let (s, m) = synth(0.05, sign, 2.0, false);
            let res = run(input(s, m, 0.0, 0)).unwrap();
            let txt = dumps(&res);
            assert!(txt.contains("\"status\": \"ok\""), "{}", txt);
            assert!(txt.contains(&format!("\"force_sign\": {}", sign as i32)), "{}", txt);
            let tau = overall(&res);
            assert!((tau - 0.05).abs() < 0.005, "tau {} {}", tau, txt);
        }
    }

    #[test]
    fn scipy_mode_agrees_with_coordinate_descent() {
        let (s, m) = synth(0.04, 1.0, 0.0, false);
        let a = overall(&run(input(s.clone(), m.clone(), 0.0, 1)).unwrap());
        let mut inp = input(s, m, 0.0, 1);
        inp.use_scipy = true;
        let b = overall(&run(inp).unwrap());
        assert!((a - b).abs() < 1e-5, "{} vs {}", a, b);
    }

    #[test]
    fn max_start_gap_drops_window_with_gap() {
        let (s, m) = synth(0.04, 1.0, 0.0, true);
        let res = run(input(s, m, 0.015, 1)).unwrap();
        let txt = dumps(&res);
        assert!(txt.contains("Phase 1 (rough) fits succeeded: 7  failed: 0  total: 7"), "{}", txt);
        assert!((overall(&res) - 0.04).abs() < 0.004);
    }

    #[test]
    fn error_statuses() {
        let res = run(input(vec![], vec![], 0.0, 1)).unwrap();
        assert!(dumps(&res).contains("\"status\": \"no_moves\""));
        let (_, m) = synth(0.04, 1.0, 0.0, false);
        let res = run(input(vec![[100.0, 1.0]], m.clone(), 0.0, 1)).unwrap();
        assert!(dumps(&res).contains("\"status\": \"no_samples\""));
        let res = run(input(vec![], m, 0.0, 0)).unwrap();
        assert!(dumps(&res).contains("\"status\": \"no_force_sign\""));
    }

    #[test]
    fn velocity_groups_keep_insertion_order() {
        let mk = |v: f64| WindowData { velocity: v, times: vec![], data: vec![], accel: 0.0, idx: 0 };
        let g = group_windows_by_velocity(vec![mk(5.0), mk(1.0), mk(5.00001), mk(1.0)]);
        assert_eq!(g.iter().map(|x| x.0).collect::<Vec<_>>(), vec![5.0, 1.0]);
        assert_eq!(g[0].1.len(), 2);
    }
}
