//! The numerical parts of pa_tester's `SearchOvershootTest`:
//! `k2pa overshoot-eval` (one test move: windows, smoothing, overshoot
//! votes) and `k2pa search-overshoot` (PAPosterior median/CIs and the
//! simulation-corrected PA). Klipper keeps the motion orchestration.

use serde::Deserialize;

use crate::pyfmt::Json;
use crate::stats::{mean, pairwise_sum, triangular_smooth};
use crate::step_response::{group_windows_by_velocity, match_samples_to_moves, smooth_windows, MoveData, FORCE_EPS};

const GRID_ABS_INC: f64 = 0.0005;
const GRID_REL_INC: f64 = 0.005;
const LIKELIHOOD_BETA: f64 = 20.0;
const LIKELIHOOD_FLOOR: f64 = 0.05;

const STEADY_STATE_TAIL: f64 = 0.2;
const OVERSHOOT_THRESHOLD: f64 = 0.99;
const OVERSHOOT_VOTE_FRACTION: f64 = 0.4;
const FORCE_SMOOTH_TIME_SETTLE: f64 = 2.0;
const ZERO_VEL_THRESHOLD: f64 = 0.1;
const PA_CORRECTED_REL_START: f64 = 0.5;
const PA_CORRECTED_ABS_TOL: f64 = 0.002;
const PA_CORRECTED_REL_TOL: f64 = 0.001;
const SIMULATION_SEG_TIME: f64 = 0.0001;

/// `pa_tester.PAPosterior`.
pub struct PaPosterior {
    pub pa_grid: Vec<f64>,
    pub posterior: Vec<f64>,
}

impl PaPosterior {
    pub fn new(pa_min: f64, pa_max: f64) -> PaPosterior {
        let mut current = pa_min.max(GRID_ABS_INC);
        let mut grid = Vec::new();
        while current < pa_max {
            grid.push(current);
            current += GRID_ABS_INC.max(current * GRID_REL_INC);
        }
        let n = grid.len();
        PaPosterior { posterior: vec![1.0 / n as f64; n], pa_grid: grid }
    }

    pub fn update(&mut self, pa: f64, overshoot: bool) {
        let span = 1.0 - 2.0 * LIKELIHOOD_FLOOR;
        for (p, &g) in self.posterior.iter_mut().zip(&self.pa_grid) {
            let ratio = (pa / g).powf(LIKELIHOOD_BETA);
            let mut lik = LIKELIHOOD_FLOOR + span * ratio / (1.0 + ratio);
            if !overshoot {
                lik = 1.0 - lik;
            }
            // likelihood ** LIKELIHOOD_POWER (0.5): NumPy uses sqrt
            *p *= lik.sqrt();
        }
        let s = pairwise_sum(&self.posterior);
        self.posterior.iter_mut().for_each(|p| *p /= s);
    }

    fn cdf(&self) -> Vec<f64> {
        let mut acc = 0.0;
        let c: Vec<f64> = self.posterior.iter().map(|p| { acc += p; acc }).collect();
        let last = *c.last().unwrap();
        c.iter().map(|v| v / last).collect()
    }

    pub fn median(&self) -> f64 {
        let cdf = self.cdf();
        let mut bi = 0;
        for i in 1..cdf.len() {
            if (cdf[i] - 0.5).abs() < (cdf[bi] - 0.5).abs() {
                bi = i;
            }
        }
        self.pa_grid[bi]
    }

    pub fn ci(&self, level: f64) -> (f64, f64) {
        let cdf = self.cdf();
        let n = self.pa_grid.len();
        let half = (1.0 - level) / 2.0;
        let lo = cdf.partition_point(|&v| v < half);
        let hi = cdf.partition_point(|&v| v < 1.0 - half);
        (self.pa_grid[lo.max(1) - 1], self.pa_grid[(hi + 1).min(n - 1)])
    }
}

fn filter_accel_moves(all_moves: &[MoveData]) -> Vec<(MoveData, f64)> {
    all_moves
        .iter()
        .filter(|m| m.accel != 0.0)
        .filter(|m| {
            let end_v = m.start_v + m.accel * m.move_t;
            m.start_v.abs().min(end_v.abs()) >= ZERO_VEL_THRESHOLD
        })
        .map(|m| (*m, m.accel))
        .collect()
}

fn force_settle_time(smooth_time: f64, filter_window: f64) -> f64 {
    FORCE_SMOOTH_TIME_SETTLE * smooth_time.max(filter_window)
}

fn estimate_steady_state(forces: &[f64]) -> f64 {
    let n = forces.len();
    let tail_start = ((n as f64 * (1.0 - STEADY_STATE_TAIL)) as usize).max(1);
    mean(&forces[tail_start.min(n)..])
}

/// `SearchOvershootTest._check_window_overshoot` -> (overshoot, ratio).
fn check_window_overshoot(detrended: &[f64], accel: f64, force_sign: f64) -> Option<(bool, f64)> {
    let n = detrended.len();
    if n < 2 {
        return None;
    }
    let data_end = (n as f64 * (1.0 - STEADY_STATE_TAIL * 0.5)) as usize;
    let data = &detrended[..data_end];
    let abs: Vec<f64> = data.iter().map(|x| x.abs()).collect();
    let mean_abs = mean(&abs);
    if mean_abs < FORCE_EPS {
        return None;
    }
    let sign = if accel < 0.0 { force_sign } else { -force_sign };
    let ratio = sign * mean(data) / mean_abs;
    Some((ratio < OVERSHOOT_THRESHOLD, ratio))
}

#[derive(Debug, Deserialize)]
pub struct OvershootEvalInput {
    pub samples: Vec<[f64; 2]>,
    pub moves: Vec<[f64; 4]>,
    pub smooth_time: f64,
    pub filter_window: f64,
    pub force_sign: f64,
}

pub fn run_overshoot_eval(input: OvershootEvalInput) -> Json {
    let samples: Vec<(f64, f64)> = input.samples.iter().map(|s| (s[0], s[1])).collect();
    let moves: Vec<MoveData> = input.moves.iter().map(|&m| m.into()).collect();
    let status = |s: &str| {
        Json::obj(vec![("status", Json::Str(s.into())), ("overshoot", Json::Bool(false)), ("vel_results", Json::List(vec![]))])
    };
    let accel_moves = filter_accel_moves(&moves);
    if accel_moves.is_empty() {
        return status("no_moves");
    }
    let match_window = 2.0 * force_settle_time(input.smooth_time, input.filter_window);
    let windows = match_samples_to_moves(&accel_moves, &samples, match_window, 0.0, 0.04);
    if windows.is_empty() {
        return status("no_samples");
    }
    let groups = group_windows_by_velocity(smooth_windows(&windows, input.filter_window));
    let mut detected = false;
    let mut results = Vec::new();
    for (vk, group) in &groups {
        let mut ratios = Vec::new();
        let mut n_overshoot = 0i64;
        for w in group {
            let steady = estimate_steady_state(&w.data);
            let detrended: Vec<f64> = w.data.iter().map(|x| x - steady).collect();
            if let Some((ov, ratio)) = check_window_overshoot(&detrended, w.accel, input.force_sign) {
                ratios.push(ratio);
                n_overshoot += ov as i64;
            }
        }
        let has = !ratios.is_empty() && n_overshoot as f64 / ratios.len() as f64 >= OVERSHOOT_VOTE_FRACTION;
        detected |= has;
        results.push(Json::obj(vec![
            ("velocity", Json::Float(*vk)),
            ("overshoot", Json::Bool(has)),
            ("ratios", Json::floats(&ratios)),
            ("n_overshoot", Json::Int(n_overshoot)),
        ]));
    }
    Json::obj(vec![
        ("status", Json::Str("ok".into())),
        ("overshoot", Json::Bool(detected)),
        ("vel_results", Json::List(results)),
    ])
}

// --- simulation helpers for the PA correction ---

/// `SearchOvershootTest._calc_pa`.
fn calc_pa(times: &[f64], positions: &[f64], extruder_pa: f64, smooth_time: f64) -> Vec<f64> {
    let n = positions.len();
    let pa_dt = extruder_pa / SIMULATION_SEG_TIME;
    let diffs: Vec<f64> = positions.windows(2).map(|w| w[1] - w[0]).collect();
    let last = *diffs.last().unwrap();
    let pa_pos: Vec<f64> = (0..n).map(|i| positions[i] + pa_dt * if i + 1 < n { diffs[i] } else { last }).collect();
    let pa_diffs: Vec<f64> = pa_pos.windows(2).map(|w| w[1] - w[0]).collect();
    let smoothed = triangular_smooth(times, &pa_diffs, smooth_time);
    let mut out = Vec::with_capacity(n);
    let mut acc = pa_pos[0];
    out.push(acc);
    for d in smoothed {
        acc += d;
        out.push(acc);
    }
    out
}

/// `SearchOvershootTest._calc_nozzle_flow` (Python loop, or scipy lfilter
/// with zero initial state when use_scipy).
fn calc_nozzle_flow(positions: &[f64], system_pa: f64, use_scipy: bool) -> Vec<f64> {
    let dt_pa = SIMULATION_SEG_TIME / system_pa;
    let mut out = Vec::with_capacity(positions.len());
    if use_scipy {
        let a1 = 1.0 - dt_pa;
        let mut z = 0.0;
        for &x in positions {
            let y = dt_pa * x + z;
            z = a1 * y;
            out.push(y);
        }
    } else {
        let mut last = positions[0];
        out.push(last);
        for &x in &positions[1..] {
            last += (x - last) * dt_pa;
            out.push(last);
        }
    }
    out
}

fn simulate_velocity_step(slow: f64, fast: f64, accel: f64, smooth_time: f64, filter_window: f64) -> (Vec<f64>, Vec<f64>) {
    let accel_time = (fast - slow) / accel;
    let settle = force_settle_time(smooth_time, filter_window);
    let total = 2.0 * settle + accel_time;
    let n = (total / SIMULATION_SEG_TIME + 0.5) as usize;
    let accel_start = settle;
    let accel_end = accel_start + accel_time;
    let times: Vec<f64> = (0..n).map(|i| i as f64 * SIMULATION_SEG_TIME).collect();
    let vels = times
        .iter()
        .map(|&t| if t > accel_end { fast } else { slow + if t < accel_start { 0.0 } else { accel * (t - accel_start) } })
        .collect();
    (times, vels)
}

/// `SearchOvershootTest._find_corrected_pa`.
pub fn find_corrected_pa(
    detected_pa: f64,
    smooth_time: f64,
    filter_window: f64,
    slow: f64,
    fast: f64,
    accel: f64,
    use_scipy: bool,
) -> f64 {
    let (times, vels) = simulate_velocity_step(slow, fast, accel, smooth_time, filter_window);
    if times.len() < 2 {
        return detected_pa;
    }
    let mut acc = 0.0;
    let cmd_pos: Vec<f64> = vels.iter().map(|v| { acc += v; acc * SIMULATION_SEG_TIME }).collect();
    // depends only on the configured (detected) PA, not on system_pa
    let smoothed_pa = calc_pa(&times, &cmd_pos, detected_pa, smooth_time);
    let sim_test = |system_pa: f64| {
        let actual = calc_nozzle_flow(&smoothed_pa, system_pa, use_scipy);
        let force: Vec<f64> = smoothed_pa.iter().zip(&actual).map(|(s, a)| s - a).collect();
        let filtered = triangular_smooth(&times, &force, filter_window);
        let steady = estimate_steady_state(&filtered);
        let detrended: Vec<f64> = filtered.iter().map(|x| x - steady).collect();
        check_window_overshoot(&detrended, 1.0, 1.0).map(|r| r.0).unwrap_or(false)
    };
    let mut left = detected_pa * PA_CORRECTED_REL_START;
    let mut right = detected_pa;
    if !sim_test(left) || sim_test(right) {
        return detected_pa;
    }
    loop {
        let m = 0.5 * (left + right);
        let tol = PA_CORRECTED_ABS_TOL.max(PA_CORRECTED_REL_TOL * m);
        if right - left <= tol {
            return m;
        }
        if sim_test(m) {
            left = m;
        } else {
            right = m;
        }
    }
}

fn default_pa_max() -> f64 {
    2.0
}
fn default_ci_levels() -> Vec<f64> {
    vec![0.90, 0.95]
}

#[derive(Debug, Deserialize)]
pub struct Observation {
    pub pa: f64,
    pub overshoot: bool,
}

#[derive(Debug, Deserialize)]
pub struct Correction {
    pub smooth_time: f64,
    pub filter_window: f64,
    pub slow_velocity: f64,
    pub fast_velocity: f64,
    pub accel: f64,
}

#[derive(Debug, Deserialize)]
pub struct SearchOvershootInput {
    #[serde(default)]
    pub pa_min: f64,
    #[serde(default = "default_pa_max")]
    pub pa_max: f64,
    #[serde(default)]
    pub observations: Vec<Observation>,
    #[serde(default = "default_ci_levels")]
    pub ci_levels: Vec<f64>,
    /// PA to correct; the posterior median when absent
    pub detected_pa: Option<f64>,
    /// Run the simulation correction for this setup
    pub correction: Option<Correction>,
    #[serde(default)]
    pub use_scipy: bool,
}

pub fn run_search_overshoot(input: SearchOvershootInput) -> Result<Json, String> {
    let mut post = PaPosterior::new(input.pa_min, input.pa_max);
    if post.pa_grid.is_empty() {
        return Err("ValueError: empty PA grid (pa_min >= pa_max)".into());
    }
    for o in &input.observations {
        post.update(o.pa, o.overshoot);
    }
    let median = post.median();
    let cis = input
        .ci_levels
        .iter()
        .map(|&l| {
            let (lo, hi) = post.ci(l);
            Json::floats(&[l, lo, hi])
        })
        .collect();
    let pa = input.detected_pa.unwrap_or(median);
    let corrected = input.correction.as_ref().map(|c| {
        find_corrected_pa(pa, c.smooth_time, c.filter_window, c.slow_velocity, c.fast_velocity, c.accel, input.use_scipy)
    });
    Ok(Json::obj(vec![
        ("median", Json::Float(median)),
        ("cis", Json::List(cis)),
        ("grid_size", Json::Int(post.pa_grid.len() as i64)),
        ("corrected_pa", Json::opt_f(corrected)),
    ]))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pyfmt::dumps;

    #[test]
    fn posterior_converges_near_threshold() {
        let true_pa = 0.065;
        let mut post = PaPosterior::new(0.0, 2.0);
        for &pa in &[0.05, 0.1, 0.2, 0.075, 0.06, 0.068, 0.063, 0.066, 0.064, 0.0655] {
            post.update(pa, pa > true_pa);
        }
        let m = post.median();
        assert!((m - true_pa).abs() < 0.01, "median {}", m);
        let (lo, hi) = post.ci(0.9);
        assert!(lo <= m && m <= hi);
    }

    #[test]
    fn corrected_pa_is_lower_than_detected() {
        let (st, fw) = (0.04, 0.02);
        let (slow, fast) = (2.0 / 4.52, 10.0 / 4.52);
        let accel = (fast - slow) / st;
        for &scipy in &[false, true] {
            let c = find_corrected_pa(0.06, st, fw, slow, fast, accel, scipy);
            assert!(c > 0.03 - 1e-12 && c <= 0.06, "corrected {}", c);
        }
    }

    #[test]
    fn overshoot_eval_votes() {
        // accel move slow (1) -> fast (5) at t=1.0 lasting 40 ms, then cruise
        let moves = vec![[0.0, 1.0, 1.0, 0.0], [1.0, 0.04, 1.0, 100.0], [1.04, 0.5, 5.0, 0.0]];
        let mut lag = Vec::new();
        let mut over = Vec::new();
        for i in 0..1600 {
            let t = i as f64 * 0.001;
            let ramp = ((t - 1.0) / 0.04).clamp(0.0, 1.0);
            let base = 100.0 + 400.0 * ramp;
            lag.push([t, if t < 1.0 { 100.0 } else { 500.0 - 400.0 * (-(t - 1.0) / 0.05).exp() }]);
            over.push([t, base + if t > 1.04 { 300.0 * (-(t - 1.04) / 0.02).exp() } else { 300.0 * ramp }]);
        }
        let run = |s: Vec<[f64; 2]>| {
            dumps(&run_overshoot_eval(OvershootEvalInput {
                samples: s,
                moves: moves.clone(),
                smooth_time: 0.04,
                filter_window: 0.01,
                force_sign: 1.0,
            }))
        };
        let a = run(lag);
        assert!(a.contains("\"status\": \"ok\", \"overshoot\": false"), "{}", a);
        let b = run(over);
        assert!(b.contains("\"status\": \"ok\", \"overshoot\": true"), "{}", b);
        let c = dumps(&run_overshoot_eval(OvershootEvalInput {
            samples: vec![], moves: vec![], smooth_time: 0.04, filter_window: 0.01, force_sign: 1.0,
        }));
        assert!(c.contains("no_moves"));
    }
}
