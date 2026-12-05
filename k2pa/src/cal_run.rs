//! `k2pa cal-run <dir> <name>`: drop-in replacement for
//! `pa_analysis.py <dir> <name>` (PA_CAL_RUN logs from the nozzle gauge).

use std::collections::HashMap;
use std::fs;
use std::path::Path;

use crate::pyfmt::{py_fmt_f, py_round, Json};
use crate::stats::{
    arange, interp, mean, median, pairwise_sum, sliding_max_edge_padded,
    sliding_min_edge_padded, std_dev, variance,
};

const STEP_WIN: f64 = 0.45;
const SETTLE: f64 = 0.02;
const FOLD_BIN: f64 = 0.005;
const REVERSAL_FILL: f64 = 0.02;
const OUTLIER: f64 = 30000.0;
const MIN_SNR: f64 = 8.0;
const MAX_DRY: f64 = 0.25;
const MIN_STEP: f64 = 20000.0;
const MIN_FILL: f64 = 0.3;

#[derive(Debug, Clone, Copy)]
pub struct ExtruderMove {
    pub pt: f64,
    pub mt: f64,
    pub sv: f64,
    pub ac: f64,
}

#[derive(Debug, Clone)]
pub struct Block {
    pub k: f64,
    pub balance: f64,
    pub err: f64,
    pub under: f64,
    pub over: f64,
    pub step: f64,
    pub p_fast: f64,
    pub snr: f64,
    pub fill: f64,
}

type Loaded = (Vec<(f64, f64)>, Vec<ExtruderMove>, Vec<(f64, String)>);

/// `list(csv.reader(f))[1:]` for the simple files PA_LOG_STOP writes.
fn rows(path: &Path) -> Result<Vec<Vec<String>>, String> {
    let text = fs::read_to_string(path)
        .map_err(|e| format!("[Errno {}] {}: '{}'", e.raw_os_error().unwrap_or(0), e, path.display()))?;
    Ok(text
        .lines()
        .skip(1)
        .map(|l| l.trim_end_matches('\r'))
        .filter(|l| !l.is_empty())
        .map(|l| l.split(',').map(|s| s.to_string()).collect())
        .collect())
}

fn pyfloat(s: &str) -> Result<f64, String> {
    s.trim()
        .parse::<f64>()
        .map_err(|_| format!("could not convert string to float: '{}'", s))
}

pub fn load(directory: &Path, name: &str) -> Result<Loaded, String> {
    let mut p = Vec::new();
    for r in rows(&directory.join(format!("{}_pressure.csv", name)))? {
        if r.len() != 2 {
            return Err(format!("bad pressure row: {:?}", r));
        }
        p.push((pyfloat(&r[0])?, pyfloat(&r[1])?));
    }
    let mut moves = Vec::new();
    for r in rows(&directory.join(format!("{}_extruder.csv", name)))? {
        let v: Vec<f64> = r.iter().map(|s| pyfloat(s)).collect::<Result<_, _>>()?;
        if v.len() != 5 {
            return Err(format!("bad extruder row: {:?}", r));
        }
        moves.push(ExtruderMove { pt: v[0], mt: v[1], sv: v[2], ac: v[3] });
    }
    let mut marks = Vec::new();
    for r in rows(&directory.join(format!("{}_marks.csv", name)))? {
        if r.len() != 2 {
            return Err(format!("bad marks row: {:?}", r));
        }
        marks.push((pyfloat(&r[0])?, r[1].clone()));
    }
    Ok((p, moves, marks))
}

/// Extruder velocity at each time in `t` (sorted).
fn commanded_rate(t: &[f64], moves: &[ExtruderMove]) -> Vec<f64> {
    let mut v = vec![0.0; t.len()];
    for m in moves {
        let i0 = t.partition_point(|&x| x < m.pt);
        let i1 = t.partition_point(|&x| x < m.pt + m.mt);
        for i in i0..i1.max(i0) {
            v[i] = m.sv + m.ac * (t[i] - m.pt);
        }
    }
    v
}

/// Drop decode glitches: samples far from the 31-sample local median.
fn clean(t: &[f64], raw: &[f64]) -> (Vec<f64>, Vec<f64>) {
    const N: usize = 31;
    const HALF: usize = N / 2;
    let len = raw.len();
    if len <= N {
        return (t.to_vec(), raw.to_vec());
    }
    let mut ot = Vec::with_capacity(len);
    let mut or = Vec::with_capacity(len);
    let mut win = [0.0f64; N];
    for i in 0..len {
        for (j, w) in win.iter_mut().enumerate() {
            *w = raw[(i + j).saturating_sub(HALF).min(len - 1)];
        }
        let (_, med, _) = win.select_nth_unstable_by(HALF, f64::total_cmp);
        if (raw[i] - *med).abs() < OUTLIER {
            ot.push(t[i]);
            or.push(raw[i]);
        }
    }
    (ot, or)
}

/// Mean of vals in FOLD_BIN bins of rel over (0, STEP_WIN).
fn fold(rel: &[f64], vals: &[f64]) -> (Vec<f64>, Vec<f64>) {
    let edges = arange(0.0, STEP_WIN + 1e-9, FOLD_BIN);
    let nb = edges.len() - 1;
    let mut bins: Vec<Vec<f64>> = vec![Vec::new(); nb];
    for (&r, &v) in rel.iter().zip(vals) {
        // np.digitize(r, edges) - 1
        let idx = edges.partition_point(|&e| e <= r) as isize - 1;
        if idx >= 0 && (idx as usize) < nb {
            bins[idx as usize].push(v);
        }
    }
    let bt = edges[..nb].iter().map(|&e| e + FOLD_BIN / 2.0).collect();
    let out = bins.iter().map(|b| if b.is_empty() { f64::NAN } else { mean(b) }).collect();
    (bt, out)
}

/// Python's `float(max(0., x) / step)`: max() keeps the Python 0.0 unless
/// x > 0, and Python float division by zero raises.
fn py_frac(x: f64, step: f64) -> Result<f64, String> {
    if x > 0.0 {
        Ok(x / step) // NumPy float64: inf on zero step
    } else if step == 0.0 {
        Err("ZeroDivisionError: float division by zero".into())
    } else {
        Ok(0.0 / step)
    }
}

pub fn analyse(
    p: &[(f64, f64)],
    moves: &[ExtruderMove],
    marks: &[(f64, String)],
) -> Result<(Vec<Block>, Option<f64>), String> {
    if p.is_empty() {
        // np.array([])[:, 0]
        return Err("IndexError: too many indices for array: array is 1-dimensional, \
                    but 2 were indexed"
            .into());
    }
    let mut ord = p.to_vec();
    ord.sort_by(|a, b| a.0.total_cmp(&b.0));
    let t_all: Vec<f64> = ord.iter().map(|s| s.0).collect();
    let r_all: Vec<f64> = ord.iter().map(|s| s.1).collect();
    let (t, raw) = clean(&t_all, &r_all);

    let mut ends: HashMap<&str, f64> = HashMap::new();
    for (tm, lab) in marks {
        if lab.starts_with("end") {
            ends.insert(&lab[3..], *tm);
        }
    }

    let mut blocks = Vec::new();
    for (t0, lab) in marks {
        let t0 = *t0;
        if !lab.starts_with('k') || !ends.contains_key(&lab[1..]) {
            continue;
        }
        let k_str = &lab[1..];
        let t1 = ends[k_str];
        let mut base_t = Vec::new();
        let mut base_r = Vec::new();
        let mut post_t = Vec::new();
        let mut post_r = Vec::new();
        let mut tb = Vec::new();
        let mut sel_r = Vec::new();
        for (&ti, &ri) in t.iter().zip(&raw) {
            if ti > t0 - 1.2 && ti < t0 - 0.1 {
                base_t.push(ti);
                base_r.push(ri);
            }
            if ti > t1 + 0.5 && ti < t1 + 1.4 {
                post_t.push(ti);
                post_r.push(ri);
            }
            if ti >= t0 - 0.3 && ti <= t1 + 0.8 {
                tb.push(ti);
                sel_r.push(ri);
            }
        }
        if base_r.len() < 10 || tb.len() < 100 {
            continue;
        }
        let b0 = median(&base_r);
        let mut pb: Vec<f64> = if post_r.len() >= 10 {
            let b1 = median(&post_r);
            let tm0 = median(&base_t);
            let tm1 = median(&post_t);
            tb.iter()
                .zip(&sel_r)
                .map(|(&ti, &ri)| ri - (b0 + (b1 - b0) * (ti - tm0) / (tm1 - tm0)))
                .collect()
        } else {
            sel_r.iter().map(|&ri| ri - b0).collect()
        };

        let dt = 0.0005;
        let td = arange(t0 - 0.3, t1 + 0.8, dt);
        if td.is_empty() {
            return Err("ValueError: zero-size array to reduction operation maximum".into());
        }
        let vd = commanded_rate(&td, moves);
        let nfill = 3usize.max(((REVERSAL_FILL / dt) as usize) | 1);
        let vfd = sliding_min_edge_padded(&sliding_max_edge_padded(&vd, nfill), nfill);
        let vmax = vfd.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        if vmax <= 0.0 {
            continue;
        }
        let slow_sel: Vec<f64> =
            vfd.iter().copied().filter(|&v| v > 0.05 * vmax && v < 0.6 * vmax).collect();
        let slow = median(&slow_sel);
        let mid = 0.5 * (slow + vmax);
        let mut ups = Vec::new();
        let mut downs = Vec::new();
        for i in 1..td.len() {
            let a0 = vfd[i - 1] > mid;
            let a1 = vfd[i] > mid;
            if !a0 && a1 {
                ups.push(td[i]);
            }
            if a0 && !a1 {
                downs.push(td[i]);
            }
        }
        let vf = interp(&tb, &td, &vfd);
        let moving: Vec<bool> = vf.iter().map(|&v| v > 0.05 * vmax).collect();
        let n_moving = moving.iter().filter(|&&m| m).count();
        if n_moving < 50 || ups.is_empty() || downs.is_empty() {
            continue;
        }
        // np.corrcoef(pb[moving], vf[moving])[0, 1] < 0  (only the sign matters)
        let pm: Vec<f64> = (0..tb.len()).filter(|&i| moving[i]).map(|i| pb[i]).collect();
        let vm: Vec<f64> = (0..tb.len()).filter(|&i| moving[i]).map(|i| vf[i]).collect();
        let (mp, mv) = (mean(&pm), mean(&vm));
        let mut cov = 0.0;
        let mut vp = 0.0;
        let mut vv = 0.0;
        for (a, b) in pm.iter().zip(&vm) {
            cov += (a - mp) * (b - mv);
            vp += (a - mp) * (a - mp);
            vv += (b - mv) * (b - mv);
        }
        if vp > 0.0 && vv > 0.0 && cov < 0.0 {
            pb.iter_mut().for_each(|x| *x = -*x);
        }
        let mut steady = moving.clone();
        for &e in ups.iter().chain(downs.iter()) {
            for (i, s) in steady.iter_mut().enumerate() {
                if tb[i] > e - 0.05 && tb[i] < e + STEP_WIN {
                    *s = false;
                }
            }
        }
        let mut pf_v = Vec::new();
        let mut ps_v = Vec::new();
        for i in 0..tb.len() {
            if steady[i] {
                if vf[i] > mid {
                    pf_v.push(pb[i]);
                } else if vf[i] <= mid {
                    ps_v.push(pb[i]);
                }
            }
        }
        if pf_v.len() < 20 || ps_v.len() < 20 {
            continue;
        }
        let p_fast = median(&pf_v);
        let p_slow = median(&ps_v);
        let g = (p_fast - p_slow) / (vmax - slow);
        let step = p_fast - p_slow;
        let resid: Vec<f64> = pb
            .iter()
            .zip(&vf)
            .map(|(&pbi, &vfi)| pbi - (p_slow + g * (vfi - slow)))
            .collect();

        let overlay = |events: &[f64]| {
            let mut rel = Vec::new();
            let mut val = Vec::new();
            for &e in events {
                for i in 0..tb.len() {
                    if tb[i] > e && tb[i] < e + STEP_WIN {
                        rel.push(tb[i] - e);
                        val.push(resid[i]);
                    }
                }
            }
            fold(&rel, &val)
        };
        let window_mean = |events: &[f64]| {
            let mut w = vec![false; tb.len()];
            for &e in events {
                for (i, wi) in w.iter_mut().enumerate() {
                    if tb[i] > e && tb[i] < e + STEP_WIN {
                        *wi = true;
                    }
                }
            }
            let sel: Vec<f64> = (0..tb.len()).filter(|&i| w[i]).map(|i| resid[i]).collect();
            if sel.is_empty() {
                f64::NAN
            } else {
                mean(&sel)
            }
        };

        let balance = (window_mean(&ups) - window_mean(&downs)) / step.max(1e-9);
        let (bt, up_r) = overlay(&ups);
        let (_, dn_r) = overlay(&downs);
        let have: Vec<f64> = up_r.iter().chain(dn_r.iter()).copied().filter(|x| !x.is_nan()).collect();
        let total_bins = up_r.len() + dn_r.len();
        let mut over = f64::NAN;
        let mut under = f64::NAN;
        for b in 0..bt.len() {
            if bt[b] > SETTLE {
                if !up_r[b].is_nan() && !(up_r[b] <= over) {
                    over = up_r[b];
                }
                if !dn_r[b].is_nan() && !(dn_r[b] >= under) {
                    under = dn_r[b];
                }
            }
        }
        let under = -under; // -np.nanmin(...), NaN stays NaN
        let rest: Vec<f64> = (0..tb.len())
            .filter(|&i| tb[i] >= t0 - 0.3 && tb[i] < t0)
            .map(|i| pb[i])
            .collect();
        let noise = if rest.len() > 5 { std_dev(&rest) } else { f64::NAN };
        let err = if have.is_empty() {
            f64::NAN
        } else {
            let sq: Vec<f64> = have.iter().map(|x| x * x).collect();
            (pairwise_sum(&sq) / sq.len() as f64).sqrt() / step.max(1e-9)
        };
        // Python max(noise, 1e-9) keeps a NaN noise
        let noise_d = if noise.is_nan() { f64::NAN } else { noise.max(1e-9) };
        let under = py_frac(under, step)?;
        let over = py_frac(over, step)?;
        blocks.push(Block {
            k: pyfloat(k_str)?,
            balance,
            err,
            under,
            over,
            step,
            p_fast,
            snr: step / noise_d,
            fill: have.len() as f64 / total_bins as f64,
        });
    }

    let mut dry = None;
    for (t0, lab) in marks {
        if lab == "dry" {
            let t0 = *t0;
            let sel: Vec<f64> =
                (0..t.len()).filter(|&i| t[i] > t0 && t[i] < t0 + 2.2).map(|i| raw[i]).collect();
            let base: Vec<f64> = (0..t.len())
                .filter(|&i| t[i] > t0 - 1.2 && t[i] < t0 - 0.1)
                .map(|i| raw[i])
                .collect();
            if sel.len() > 30 && base.len() > 10 {
                let bm = median(&base);
                let d: Vec<f64> = sel.iter().map(|x| x - bm).collect();
                let excess = variance(&d) - variance(&base);
                // Python max(0., excess) keeps 0. for NaN
                dry = Some((if excess > 0.0 { excess } else { 0.0 }).sqrt());
            }
        }
    }
    Ok((blocks, dry))
}

/// `numpy.polyfit(x, y, 1)` (least squares line), returns (slope, intercept).
fn polyfit1(x: &[f64], y: &[f64]) -> (f64, f64) {
    let mx = mean(x);
    let my = mean(y);
    let mut sxx = 0.0;
    let mut sxy = 0.0;
    for (&a, &b) in x.iter().zip(y) {
        sxx += (a - mx) * (a - mx);
        sxy += (a - mx) * (b - my);
    }
    let slope = if sxx > 0.0 { sxy / sxx } else { 0.0 };
    (slope, my - slope * mx)
}

pub fn recommend(blocks: Vec<Block>, dry: Option<f64>) -> Result<Json, String> {
    let mut blocks = blocks;
    blocks.sort_by(|a, b| a.k.total_cmp(&b.k));
    let pf = median(&blocks.iter().map(|b| b.p_fast).collect::<Vec<_>>());
    let is_settled = |b: &Block| (b.p_fast - pf).abs() < 0.15 * pf.abs();
    let skipped: Vec<f64> = blocks.iter().filter(|b| !is_settled(b)).map(|b| b.k).collect();
    let settled: Vec<Block> = blocks.iter().filter(|b| is_settled(b)).cloned().collect();
    if settled.len() >= 3 {
        blocks = settled;
    }
    let ks: Vec<f64> = blocks.iter().map(|b| b.k).collect();
    let bal: Vec<f64> = blocks.iter().map(|b| b.balance).collect();
    let mut problems: Vec<String> = Vec::new();
    let mut fitted: Option<f64> = None;
    let mut r2: Option<f64> = None;
    if blocks.len() >= 3 {
        let (slope, icept) = polyfit1(&ks, &bal);
        let bm = mean(&bal);
        let ss_res: Vec<f64> = ks.iter().zip(&bal).map(|(k, b)| (b - (slope * k + icept)).powi(2)).collect();
        let ss_tot: Vec<f64> = bal.iter().map(|b| (b - bm).powi(2)).collect();
        let r = 1.0 - pairwise_sum(&ss_res) / pairwise_sum(&ss_tot).max(1e-12);
        r2 = Some(r);
        if slope <= 0.0 {
            problems.push("step balance does not rise with PA".into());
        } else {
            fitted = Some(-icept / slope);
        }
        if r < 0.9 {
            problems.push(format!("step balance is noisy (R2 {})", py_fmt_f(r, 2)));
        }
    } else {
        problems.push("too few PA values logged".into());
    }
    if let Some(f) = fitted {
        if !(ks[0] <= f && f <= ks[ks.len() - 1]) {
            problems.push("best value is outside the tested range".into());
        }
    }
    let best = fitted.map(|f| {
        let mut bi = 0;
        for i in 1..ks.len() {
            if (ks[i] - f).abs() < (ks[bi] - f).abs() {
                bi = i;
            }
        }
        ks[bi]
    });
    let no_under = blocks.iter().filter(|b| b.under < 0.05).last().map(|b| b.k);
    let snr = median(&blocks.iter().map(|b| b.snr).collect::<Vec<_>>());
    let step = median(&blocks.iter().map(|b| b.step).collect::<Vec<_>>());
    let fill = median(&blocks.iter().map(|b| b.fill).collect::<Vec<_>>());
    if !(step >= MIN_STEP) {
        problems.push(format!(
            "no flow step on the gauge ({} counts): is the filament feeding?",
            py_fmt_f(step, 0)
        ));
    }
    if !(snr >= MIN_SNR) {
        problems.push(format!(
            "gauge noise too high (step/noise {} < {})",
            py_fmt_f(snr, 1),
            py_fmt_f(MIN_SNR, 0)
        ));
    }
    let zero_div = || "ZeroDivisionError: float division by zero".to_string();
    if let Some(d) = dry {
        if d / step.max(1e-9) > MAX_DRY {
            if step == 0.0 {
                return Err(zero_div());
            }
            problems.push(format!(
                "head motion shows on the gauge ({}% of a step)",
                py_fmt_f(100.0 * d / step, 0)
            ));
        }
    }
    if fill < MIN_FILL {
        problems.push(format!(
            "too few gauge samples around the steps ({}%)",
            py_fmt_f(100.0 * fill, 0)
        ));
    }
    if !step.is_finite() {
        return Err(if step.is_nan() {
            "ValueError: cannot convert float NaN to integer".into()
        } else {
            "OverflowError: cannot convert float infinity to integer".into()
        });
    }
    let dry_fraction = match dry {
        Some(d) => {
            if step == 0.0 {
                return Err(zero_div());
            }
            Json::Float(py_round(d / step, 3))
        }
        None => Json::Null,
    };
    let table = blocks
        .iter()
        .map(|b| {
            Json::obj(vec![
                ("k", Json::Float(b.k)),
                ("balance", Json::Float(py_round(b.balance, 4))),
                ("err", Json::Float(py_round(b.err, 4))),
                ("over", Json::Float(py_round(b.over, 3))),
                ("under", Json::Float(py_round(b.under, 3))),
                ("snr", Json::Float(py_round(b.snr, 1))),
                ("fill", Json::Float(py_round(b.fill, 2))),
            ])
        })
        .collect();
    let reliable = problems.is_empty();
    Ok(Json::obj(vec![
        ("best", Json::opt_f(best)),
        ("skipped", Json::floats(&skipped)),
        ("fitted", Json::opt_f(fitted.map(|f| py_round(f, 4)))),
        ("r2", Json::opt_f(r2.map(|r| py_round(r, 3)))),
        ("no_undershoot", Json::opt_f(no_under)),
        ("snr", Json::Float(py_round(snr, 1))),
        ("step", Json::Int(step.round_ties_even() as i64)),
        ("fill", Json::Float(py_round(fill, 2))),
        ("dry_fraction", dry_fraction),
        ("reliable", Json::Bool(reliable)),
        ("problems", Json::List(problems.into_iter().map(Json::Str).collect())),
        ("table", Json::List(table)),
    ]))
}

pub fn run(directory: &Path, name: &str) -> Result<Json, String> {
    let (p, moves, marks) = load(directory, name)?;
    let (blocks, dry) = analyse(&p, &moves, &marks)?;
    if blocks.is_empty() {
        return Ok(Json::obj(vec![
            ("reliable", Json::Bool(false)),
            ("problems", Json::List(vec![Json::Str("no PA blocks found in log".into())])),
        ]));
    }
    recommend(blocks, dry)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pyfmt::dumps;

    /// Port of tools/pa/sim_pa.py (deterministic noise instead of NumPy's RNG).
    fn simulate(tau: f64, ks: &[f64], polarity: f64, dry_amp: f64) -> Loaded {
        let dt = 0.00078125;
        let (v_xy, seg, acc) = (40.0, 14.0, 20000.0);
        let (slow, fast) = (2.0 / 2.405, 12.0 / 2.405);
        let segment = |t: f64, ev: f64| {
            let ta = v_xy / acc;
            let da = 0.5 * acc * ta * ta;
            let tc = (seg - 2.0 * da) / v_xy;
            let r = ev / v_xy;
            (
                vec![
                    ExtruderMove { pt: t, mt: ta, sv: 0.0, ac: acc * r },
                    ExtruderMove { pt: t + ta, mt: tc, sv: v_xy * r, ac: 0.0 },
                    ExtruderMove { pt: t + ta + tc, mt: ta, sv: v_xy * r, ac: -acc * r },
                ],
                t + 2.0 * ta + tc,
            )
        };
        let mut moves = Vec::new();
        let mut marks = vec![(1.0, "dry".to_string())];
        let mut t = 1.0;
        let dry_t = t;
        for _ in 0..6 {
            t = segment(t, 0.0).1;
        }
        t += 1.5;
        let mut block_k = Vec::new();
        for &k in ks {
            t += 1.5;
            marks.push((t, format!("k{}", k)));
            let start = t;
            let mut plan = Vec::new();
            for _ in 0..4 {
                plan.push(slow);
                plan.push(fast);
            }
            plan.push(slow);
            for ev in plan {
                for _ in 0..4 {
                    let (m, nt) = segment(t, ev);
                    moves.extend(m);
                    t = nt;
                }
            }
            marks.push((t, format!("end{}", k)));
            block_k.push((start, t, k));
        }
        let t_end = t + 2.0;
        let ts = arange(0.0, t_end, dt);
        let n = ts.len();
        let mut v = vec![0.0; n];
        for m in &moves {
            for i in 0..n {
                if ts[i] >= m.pt && ts[i] < m.pt + m.mt {
                    v[i] = m.sv + m.ac * (ts[i] - m.pt);
                }
            }
        }
        let w = ((0.038 / dt) as usize).max(1);
        let mut vs = vec![0.0; n];
        for i in 0..n {
            let lo = (i + w / 2).saturating_sub(w - 1);
            let hi = (i + w / 2).min(n - 1);
            vs[i] = v[lo..=hi].iter().sum::<f64>() / w as f64;
        }
        let mut kvec = vec![0.0; n];
        for &(s, e, k) in &block_k {
            for i in 0..n {
                if ts[i] >= s - 0.5 && ts[i] <= e + 1.0 {
                    kvec[i] = k;
                }
            }
        }
        let mut q_out = vec![0.0; n];
        for i in 1..n {
            let j = i - 1;
            let grad = if j == 0 { (vs[1] - vs[0]) / dt } else { (vs[j + 1] - vs[j - 1]) / (2.0 * dt) };
            let q_in = v[j] + kvec[j] * grad;
            q_out[i] = q_out[i - 1] + dt / tau * (q_in - q_out[i - 1]);
        }
        let mut p = Vec::new();
        let mut wstart = 0.037;
        let mut cnt = 0usize;
        while wstart < ts[n - 1] {
            let i0 = (wstart / dt) as usize;
            for i in (i0 + 1)..(i0 + 64).min(n) {
                let noise = 400.0 * ((i as f64 * 12.9898).sin() * 43758.5453).fract();
                let dry_sig = if ts[i] > dry_t && ts[i] < dry_t + 2.2 {
                    dry_amp * (2.0 * std::f64::consts::PI * 7.0 * ts[i]).sin()
                } else {
                    0.0
                };
                let mut raw = polarity * 5000.0 * q_out[i] - 1600000.0 + 300.0 * ts[i] + noise
                    + 600.0 * (2.0 * std::f64::consts::PI * 208.0 * ts[i]).sin()
                    + dry_sig;
                cnt += 1;
                if cnt % 499 == 0 {
                    raw = 2426879.0;
                }
                p.push((ts[i], raw.trunc()));
            }
            wstart += 0.166;
        }
        (p, moves, marks)
    }

    fn field<'a>(j: &'a Json, key: &str) -> &'a Json {
        if let Json::Obj(pairs) = j {
            for (k, v) in pairs {
                if k == key {
                    return v;
                }
            }
        }
        panic!("missing {}", key)
    }

    fn as_f(j: &Json) -> f64 {
        match j {
            Json::Float(x) => *x,
            Json::Int(i) => *i as f64,
            _ => panic!("not a number: {:?}", j),
        }
    }

    #[test]
    fn recovers_simulated_pa_for_both_polarities() {
        let ks = [0.0, 0.01, 0.02, 0.03, 0.04, 0.05, 0.06, 0.08, 0.10];
        for &pol in &[-1.0, 1.0] {
            let (p, m, mk) = simulate(0.045, &ks, pol, 0.0);
            let (blocks, dry) = analyse(&p, &m, &mk).unwrap();
            assert_eq!(blocks.len(), ks.len());
            assert!(dry.is_some());
            let res = recommend(blocks, dry).unwrap();
            let fitted = as_f(field(&res, "fitted"));
            assert!((fitted - 0.045).abs() < 0.01, "fitted {} ({})", fitted, dumps(&res));
            assert!(as_f(field(&res, "r2")) > 0.9, "{}", dumps(&res));
            assert_eq!(field(&res, "table").clone().to_list().len(), ks.len());
        }
    }

    #[test]
    fn dry_wiggle_is_flagged() {
        let ks = [0.0, 0.02, 0.04, 0.06, 0.08];
        let (p, m, mk) = simulate(0.045, &ks, -1.0, 40000.0);
        let (blocks, dry) = analyse(&p, &m, &mk).unwrap();
        let res = recommend(blocks, dry).unwrap();
        let s = dumps(&res);
        assert!(s.contains("head motion shows on the gauge"), "{}", s);
        assert!(s.contains("\"reliable\": false"), "{}", s);
    }

    #[test]
    fn empty_and_short_logs() {
        assert!(analyse(&[], &[], &[]).is_err());
        let short: Vec<(f64, f64)> = (0..20).map(|i| (i as f64 * 0.01, 100.0)).collect();
        let marks = vec![(1.0, "k0.04".to_string()), (5.0, "end0.04".to_string())];
        let (b, d) = analyse(&short, &[], &marks).unwrap();
        assert!(b.is_empty() && d.is_none());
    }

    #[test]
    fn too_few_blocks_reports_problem_and_nan_snr() {
        let b = Block { k: 0.04, balance: 0.1, err: 0.2, under: 0.0, over: 0.1, step: 250000.0, p_fast: 1.0, snr: f64::NAN, fill: 0.9 };
        let s = dumps(&recommend(vec![b], None).unwrap());
        assert!(s.contains("too few PA values logged"), "{}", s);
        assert!(s.contains("gauge noise too high (step/noise nan < 8)"), "{}", s);
        assert!(s.contains("\"snr\": NaN"), "{}", s);
    }

    impl Json {
        fn to_list(self) -> Vec<Json> {
            match self {
                Json::List(l) => l,
                _ => panic!("not a list"),
            }
        }
    }
}
