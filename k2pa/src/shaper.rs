//! Pure-Rust Input Shaper Welch PSD, LIS2DW sample unpacker, and shaper
//! auto-tuner matching Klipper's `extras/shaper_calibrate.py`,
//! `extras/shaper_defs.py`, and `k2-extras/lis2dw_k2.py`.
//!
//! Subcommands (all JSON on stdin -> Python-formatted JSON on stdout):
//! - `k2pa shaper-psd`       Welch PSD (`calc_freq_response`) from `[t,x,y,z]` samples or raw `lis2dw` blocks
//! - `k2pa shaper-fit`       Shaper fitting (`fit_shaper` / `find_best_shaper`)
//! - `k2pa shaper-calibrate` End-to-end Welch PSD + normalization + `find_best_shaper`
//! - `k2pa lis2dw-unpack`    Decode packed `lis2dw_data` blocks into `[ptime, x, y, z]`

use crate::pyfmt::{self, Json};
use crate::stats;
use serde::Deserialize;
use std::f64::consts::{PI, SQRT_2};

pub const MIN_FREQ: f64 = 5.0;
pub const MAX_FREQ: f64 = 200.0;
pub const WINDOW_T_SEC: f64 = 0.5;
pub const MAX_SHAPER_FREQ: f64 = 150.0;
pub const SHAPER_VIBRATION_REDUCTION: f64 = 20.0;
pub const DEFAULT_DAMPING_RATIO: f64 = 0.1;
pub const TEST_DAMPING_RATIOS: [f64; 3] = [0.075, 0.1, 0.15];
pub const AUTOTUNE_SHAPERS: [&str; 5] = ["zv", "mzv", "ei", "2hump_ei", "3hump_ei"];

const TARGET_SMOOTHING: f64 = 0.12;
const BYTES_PER_SAMPLE: usize = 6;
const SAMPLES_PER_BLOCK: i64 = 8;

// ---------------------------------------------------------------------------
// Modified Bessel I0 & Kaiser window
// ---------------------------------------------------------------------------

/// Modified Bessel function of the first kind, order 0:
/// `I_0(x) = sum_{k=0}^inf ((x^2 / 4)^k / (k!)^2)`.
pub fn bessel_i0(x: f64) -> f64 {
    let y = (x * 0.5) * (x * 0.5);
    let mut sum = 1.0;
    let mut term = 1.0;
    let mut k = 1.0;
    while term > sum * 1e-16 {
        term *= y / (k * k);
        sum += term;
        k += 1.0;
    }
    sum
}

/// `numpy.kaiser(m, beta)`.
pub fn kaiser(m: usize, beta: f64) -> Vec<f64> {
    if m == 0 {
        return Vec::new();
    }
    if m == 1 {
        return vec![1.0];
    }
    let alpha = (m as f64 - 1.0) * 0.5;
    let inv_i0_beta = 1.0 / bessel_i0(beta);
    let mut out = Vec::with_capacity(m);
    for n in 0..m {
        let ratio = (n as f64 - alpha) / alpha;
        let arg = (1.0 - ratio * ratio).max(0.0).sqrt();
        out.push(bessel_i0(beta * arg) * inv_i0_beta);
    }
    out
}

// ---------------------------------------------------------------------------
// Power-of-two Radix-2 FFT & Two-for-One Real FFT (`rfft`)
// ---------------------------------------------------------------------------

struct FftPlan {
    n: usize,
    bitrev: Vec<usize>,
    /// Precomputed `(cos, sin)` twiddle factors for stages `len = 2, 4, ..., n`.
    /// Stage `s` (`half = 1 << s`) occupies `twiddles[(half - 1)..(2 * half - 1)]`.
    twiddles: Vec<(f64, f64)>,
}

impl FftPlan {
    fn new(n: usize) -> Self {
        assert!(n >= 1 && n.is_power_of_two(), "FFT size must be a power of 2");
        let bits = n.trailing_zeros();
        let mut bitrev = Vec::with_capacity(n);
        if bits == 0 {
            bitrev.push(0);
        } else {
            let shift = usize::BITS - bits;
            for i in 0..n {
                bitrev.push(i.reverse_bits() >> shift);
            }
        }
        let mut twiddles = Vec::with_capacity(n.saturating_sub(1));
        let mut half = 1usize;
        while half < n {
            let len = half * 2;
            let scale = -2.0 * PI / (len as f64);
            for j in 0..half {
                let angle = scale * (j as f64);
                twiddles.push((angle.cos(), angle.sin()));
            }
            half = len;
        }
        Self { n, bitrev, twiddles }
    }

    /// In-place forward complex DFT of length `self.n`.
    fn fft_in_place(&self, re: &mut [f64], im: &mut [f64]) {
        let n = self.n;
        debug_assert_eq!(re.len(), n);
        debug_assert_eq!(im.len(), n);
        for i in 0..n {
            let j = self.bitrev[i];
            if i < j {
                re.swap(i, j);
                im.swap(i, j);
            }
        }
        // Stage 0 (`half == 1`, `len == 2`, twiddle `(1, 0)` — zero multiplications!)
        if n >= 2 {
            for (r_pair, m_pair) in re.chunks_exact_mut(2).zip(im.chunks_exact_mut(2)) {
                let r0 = r_pair[0];
                let r1 = r_pair[1];
                let m0 = m_pair[0];
                let m1 = m_pair[1];
                r_pair[0] = r0 + r1;
                r_pair[1] = r0 - r1;
                m_pair[0] = m0 + m1;
                m_pair[1] = m0 - m1;
            }
        }
        let mut half = 2usize;
        while half < n {
            let len = half * 2;
            let tw = &self.twiddles[(half - 1)..(len - 1)];
            for (r_blk, m_blk) in re.chunks_exact_mut(len).zip(im.chunks_exact_mut(len)) {
                let (r_lo, r_hi) = r_blk.split_at_mut(half);
                let (m_lo, m_hi) = m_blk.split_at_mut(half);
                for j in 0..half {
                    let (wr, wi) = tw[j];
                    let r1 = r_hi[j];
                    let m1 = m_hi[j];
                    let tr = wr * r1 - wi * m1;
                    let ti = wr * m1 + wi * r1;
                    r_hi[j] = r_lo[j] - tr;
                    m_hi[j] = m_lo[j] - ti;
                    r_lo[j] += tr;
                    m_lo[j] += ti;
                }
            }
            half = len;
        }
    }

    /// Compute `|rfft(a)|^2` and `|rfft(b)|^2` (each of length `n / 2 + 1`)
    /// simultaneously using one complex FFT `z = a + i*b`.
    fn rfft_mag_sq_pair(
        &self,
        a: &[f64],
        b: Option<&[f64]>,
        re_buf: &mut [f64],
        im_buf: &mut [f64],
        out_a: &mut [f64],
        mut out_b: Option<&mut [f64]>,
    ) {
        let n = self.n;
        let half = n / 2;
        re_buf.copy_from_slice(a);
        if let Some(bs) = b {
            im_buf.copy_from_slice(bs);
        } else {
            im_buf.fill(0.0);
        }
        self.fft_in_place(re_buf, im_buf);

        // k = 0 (DC): A[0] = Re(Z[0]), B[0] = Im(Z[0])
        out_a[0] = re_buf[0] * re_buf[0];
        if let Some(ref mut ob) = out_b {
            ob[0] = im_buf[0] * im_buf[0];
        }
        if n == 1 {
            return;
        }
        // 1 <= k < n / 2
        for k in 1..half {
            let mk = n - k;
            let zr_k = re_buf[k];
            let zi_k = im_buf[k];
            let zr_m = re_buf[mk];
            let zi_m = im_buf[mk];

            let ar = 0.5 * (zr_k + zr_m);
            let ai = 0.5 * (zi_k - zi_m);
            out_a[k] = ar * ar + ai * ai;

            if let Some(ref mut ob) = out_b {
                let br = 0.5 * (zi_k + zi_m);
                let bi = -0.5 * (zr_k - zr_m);
                ob[k] = br * br + bi * bi;
            }
        }
        // k = n / 2 (Nyquist): A[n/2] = Re(Z[n/2]), B[n/2] = Im(Z[n/2])
        out_a[half] = re_buf[half] * re_buf[half];
        if let Some(ref mut ob) = out_b {
            ob[half] = im_buf[half] * im_buf[half];
        }
    }
}

/// Convenience `rfft` returning `(re, im)` bins `0..=n/2` (for unit tests).
#[cfg(test)]
pub fn rfft(x: &[f64]) -> Vec<(f64, f64)> {
    let n = x.len();
    let plan = FftPlan::new(n);
    let mut re = x.to_vec();
    let mut im = vec![0.0; n];
    plan.fft_in_place(&mut re, &mut im);
    let bins = n / 2 + 1;
    (0..bins).map(|k| (re[k], im[k])).collect()
}

// ---------------------------------------------------------------------------
// LIS2DW packed sample unpacking (`k2-extras/lis2dw_k2.py`)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Deserialize)]
pub struct Lis2dwBlock {
    pub sequence: u16,
    pub data_hex: String,
}

#[derive(Debug, Clone, Deserialize)]
pub struct Lis2dwUnpackInput {
    pub axes_map: [(usize, f64); 3],
    pub time_base: f64,
    pub chip_base: f64,
    pub inv_freq: f64,
    pub last_sequence: i64,
    #[serde(default)]
    pub request_start_time: Option<f64>,
    #[serde(default)]
    pub request_end_time: Option<f64>,
    pub blocks: Vec<Lis2dwBlock>,
}

#[inline]
fn round6(x: f64) -> f64 {
    if !x.is_finite() || x.abs() >= 1e9 {
        return pyfmt::py_round(x, 6);
    }
    let scaled = x * 1_000_000.0;
    let frac = (scaled - scaled.floor()).abs();
    if (frac - 0.5).abs() < 1e-7 {
        pyfmt::py_round(x, 6)
    } else {
        scaled.round() / 1_000_000.0
    }
}

fn decode_hex(s: &str) -> Result<Vec<u8>, String> {
    let bytes = s.as_bytes();
    if bytes.len() % 2 != 0 {
        return Err(format!("odd hex string length: {}", bytes.len()));
    }
    let mut out = Vec::with_capacity(bytes.len() / 2);
    for chunk in bytes.chunks_exact(2) {
        let hi = hex_nibble(chunk[0]).ok_or_else(|| format!("invalid hex byte: {:?}", chunk[0] as char))?;
        let lo = hex_nibble(chunk[1]).ok_or_else(|| format!("invalid hex byte: {:?}", chunk[1] as char))?;
        out.push((hi << 4) | lo);
    }
    Ok(out)
}

#[inline]
fn hex_nibble(b: u8) -> Option<u8> {
    match b {
        b'0'..=b'9' => Some(b - b'0'),
        b'a'..=b'f' => Some(b - b'a' + 10),
        b'A'..=b'F' => Some(b - b'A' + 10),
        _ => None,
    }
}

pub fn unpack_lis2dw(input: &Lis2dwUnpackInput) -> Result<(Vec<[f64; 4]>, i64), String> {
    for &(pos, _) in &input.axes_map {
        if pos >= 3 {
            return Err(format!("invalid axes_map index {} (expected 0, 1, or 2)", pos));
        }
    }
    let [(x_pos, x_scale), (y_pos, y_scale), (z_pos, z_scale)] = input.axes_map;
    let last_sequence = input.last_sequence;
    let time_base = input.time_base;
    let chip_base = input.chip_base;
    let inv_freq = input.inv_freq;

    let mut samples = Vec::with_capacity(input.blocks.len() * (SAMPLES_PER_BLOCK as usize));
    let mut seq: i64 = 0;
    let mut last_i: i64 = 0;

    for block in &input.blocks {
        let mut seq_diff = (last_sequence - (block.sequence as i64)) & 0xffff;
        seq_diff -= (seq_diff & 0x8000) << 1;
        seq = last_sequence - seq_diff;
        let d = decode_hex(&block.data_hex)?;
        let msg_cdiff = (seq * SAMPLES_PER_BLOCK) as f64 - chip_base;
        let n_samp = d.len() / BYTES_PER_SAMPLE;
        for idx in 0..n_samp {
            last_i = idx as i64;
            let base = idx * BYTES_PER_SAMPLE;
            let xlow = d[base] as i32;
            let xhigh = d[base + 1] as i32;
            let ylow = d[base + 2] as i32;
            let yhigh = d[base + 3] as i32;
            let zlow = d[base + 4] as i32;
            let zhigh = d[base + 5] as i32;

            let rx = ((xhigh << 8) | xlow) - ((xhigh & 0x80) << 9);
            let ry = ((yhigh << 8) | ylow) - ((yhigh & 0x80) << 9);
            let rz = ((zhigh << 8) | zlow) - ((zhigh & 0x80) << 9);
            let raw_xyz = [rx as f64, ry as f64, rz as f64];

            let ptime = round6(time_base + (msg_cdiff + (idx as f64)) * inv_freq);
            if let Some(t_start) = input.request_start_time {
                if ptime < t_start {
                    continue;
                }
            }
            if let Some(t_end) = input.request_end_time {
                if ptime > t_end {
                    continue;
                }
            }
            let x = round6(raw_xyz[x_pos] * x_scale);
            let y = round6(raw_xyz[y_pos] * y_scale);
            let z = round6(raw_xyz[z_pos] * z_scale);
            samples.push([ptime, x, y, z]);
        }
    }
    let last_chip_clock = seq * SAMPLES_PER_BLOCK + last_i;
    Ok((samples, last_chip_clock))
}

// ---------------------------------------------------------------------------
// Welch PSD & Frequency Normalization (`shaper_calibrate.py`)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
pub struct CalibrationData {
    pub name: Option<String>,
    pub freq_bins: Vec<f64>,
    pub psd_sum: Vec<f64>,
    pub psd_x: Vec<f64>,
    pub psd_y: Vec<f64>,
    pub psd_z: Vec<f64>,
    pub normalized: bool,
}

impl CalibrationData {
    pub fn normalize_to_frequencies(&mut self) {
        if self.normalized {
            return;
        }
        normalize_psd_slice(&self.freq_bins, &mut self.psd_sum);
        normalize_psd_slice(&self.freq_bins, &mut self.psd_x);
        normalize_psd_slice(&self.freq_bins, &mut self.psd_y);
        normalize_psd_slice(&self.freq_bins, &mut self.psd_z);
        self.normalized = true;
    }
}

pub fn normalize_psd_slice(freq_bins: &[f64], psd: &mut [f64]) {
    let two_min = 2.0 * MIN_FREQ;
    for (p, &f) in psd.iter_mut().zip(freq_bins.iter()) {
        *p /= f + 0.1;
        if f < two_min {
            let ratio = two_min / (f + 0.1);
            *p *= (-(ratio * ratio) + 1.0).exp();
        }
    }
}

/// Python `1 << int(fs * WINDOW_T_SEC - 1).bit_length()`.
pub fn nfft_for_sampling_freq(fs: f64) -> usize {
    let v = (fs * WINDOW_T_SEC - 1.0).trunc() as i64;
    let abs_v = v.unsigned_abs();
    let bit_len = (64 - abs_v.leading_zeros()) as usize;
    1usize << bit_len
}

fn welch_psd_axis(
    x: &[f64],
    fs: f64,
    nfft: usize,
    window: &[f64],
    scale: f64,
    plan: &FftPlan,
) -> Vec<f64> {
    let overlap = nfft / 2;
    let step = nfft - overlap;
    let n_windows = (x.len() - overlap) / step;
    let n_bins = nfft / 2 + 1;

    let mut psd_acc = vec![0.0; n_bins];
    let mut win_a = vec![0.0; nfft];
    let mut win_b = vec![0.0; nfft];
    let mut re_buf = vec![0.0; nfft];
    let mut im_buf = vec![0.0; nfft];
    let mut mag_a = vec![0.0; n_bins];
    let mut mag_b = vec![0.0; n_bins];
    let norm = scale / fs;

    let mut w = 0usize;
    while w < n_windows {
        let seg_a = &x[(w * step)..(w * step + nfft)];
        let mean_a = stats::mean(seg_a);
        for i in 0..nfft {
            win_a[i] = window[i] * (seg_a[i] - mean_a);
        }

        if w + 1 < n_windows {
            let seg_b = &x[((w + 1) * step)..((w + 1) * step + nfft)];
            let mean_b = stats::mean(seg_b);
            for i in 0..nfft {
                win_b[i] = window[i] * (seg_b[i] - mean_b);
            }
            plan.rfft_mag_sq_pair(
                &win_a,
                Some(&win_b),
                &mut re_buf,
                &mut im_buf,
                &mut mag_a,
                Some(&mut mag_b),
            );
            accumulate_psd_bins(&mut psd_acc, &mag_a, norm);
            accumulate_psd_bins(&mut psd_acc, &mag_b, norm);
            w += 2;
        } else {
            plan.rfft_mag_sq_pair(
                &win_a,
                None,
                &mut re_buf,
                &mut im_buf,
                &mut mag_a,
                None,
            );
            accumulate_psd_bins(&mut psd_acc, &mag_a, norm);
            w += 1;
        }
    }

    let inv_nw = 1.0 / (n_windows as f64);
    for v in &mut psd_acc {
        *v *= inv_nw;
    }
    psd_acc
}

#[inline]
fn accumulate_psd_bins(acc: &mut [f64], mag_sq: &[f64], norm: f64) {
    let n_bins = mag_sq.len();
    if n_bins == 0 {
        return;
    }
    acc[0] += mag_sq[0] * norm;
    if n_bins > 2 {
        let norm2 = 2.0 * norm;
        for k in 1..(n_bins - 1) {
            acc[k] += mag_sq[k] * norm2;
        }
    }
    if n_bins > 1 {
        acc[n_bins - 1] += mag_sq[n_bins - 1] * norm;
    }
}

/// Port of `ShaperCalibrate.calc_freq_response(name, samples)`.
pub fn calc_freq_response(name: Option<String>, samples: &[[f64; 4]]) -> Option<CalibrationData> {
    let n = samples.len();
    if n < 2 {
        return None;
    }
    let t = samples[n - 1][0] - samples[0][0];
    if !(t > 0.0) || !t.is_finite() {
        return None;
    }
    let fs = (n as f64) / t;
    if !fs.is_finite() || fs <= 0.0 {
        return None;
    }
    let m = nfft_for_sampling_freq(fs);
    if n <= m || m == 0 {
        return None;
    }

    let window = kaiser(m, 6.0);
    let win_sq: Vec<f64> = window.iter().map(|&w| w * w).collect();
    let scale = 1.0 / stats::pairwise_sum(&win_sq);
    let plan = FftPlan::new(m);

    let mut xs = Vec::with_capacity(n);
    let mut ys = Vec::with_capacity(n);
    let mut zs = Vec::with_capacity(n);
    for s in samples {
        xs.push(s[1]);
        ys.push(s[2]);
        zs.push(s[3]);
    }

    let px = welch_psd_axis(&xs, fs, m, &window, scale, &plan);
    let py = welch_psd_axis(&ys, fs, m, &window, scale, &plan);
    let pz = welch_psd_axis(&zs, fs, m, &window, scale, &plan);

    let n_bins = m / 2 + 1;
    let df = 1.0 / ((m as f64) * (1.0 / fs));
    let freq_bins: Vec<f64> = (0..n_bins).map(|k| (k as f64) * df).collect();
    let psd_sum: Vec<f64> = (0..n_bins).map(|k| px[k] + py[k] + pz[k]).collect();

    Some(CalibrationData {
        name,
        freq_bins,
        psd_sum,
        psd_x: px,
        psd_y: py,
        psd_z: pz,
        normalized: false,
    })
}

// ---------------------------------------------------------------------------
// Input Shaper Definitions (`extras/shaper_defs.py` + `mathutil.py`)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy)]
pub struct InputShaperCfg {
    pub name: &'static str,
    pub min_freq: f64,
    #[allow(dead_code)]
    pub max_damping_ratio: f64,
}

pub const INPUT_SHAPERS: [InputShaperCfg; 6] = [
    InputShaperCfg { name: "zv", min_freq: 21.0, max_damping_ratio: 0.99 },
    InputShaperCfg { name: "mzv", min_freq: 23.0, max_damping_ratio: 0.99 },
    InputShaperCfg { name: "zvd", min_freq: 29.0, max_damping_ratio: 0.99 },
    InputShaperCfg { name: "ei", min_freq: 29.0, max_damping_ratio: 0.4 },
    InputShaperCfg { name: "2hump_ei", min_freq: 39.0, max_damping_ratio: 0.3 },
    InputShaperCfg { name: "3hump_ei", min_freq: 48.0, max_damping_ratio: 0.2 },
];

pub fn get_shaper_cfg(shaper_name: &str) -> Option<InputShaperCfg> {
    let base = match parse_shaper_call(shaper_name) {
        Some((b, _)) => b,
        None => shaper_name,
    };
    INPUT_SHAPERS.iter().copied().find(|s| s.name == base)
}

fn parse_shaper_call(s: &str) -> Option<(&str, &str)> {
    let rest = s.strip_suffix(')')?;
    let (name_part, args_part) = rest.split_once('(')?;
    let name = name_part.trim_end();
    if name.is_empty() || !name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_') {
        return None;
    }
    Some((name, args_part))
}

fn mat_transp(a: &[Vec<f64>]) -> Vec<Vec<f64>> {
    if a.is_empty() || a[0].is_empty() {
        return Vec::new();
    }
    let cols = a[0].len();
    (0..cols)
        .map(|i| a.iter().map(|row| row[i]).collect())
        .collect()
}

fn mat_mul_transp(a: &[Vec<f64>]) -> Vec<Vec<f64>> {
    let rows = a.len();
    let mut res: Vec<Vec<f64>> = (0..rows)
        .map(|i| {
            (0..=i)
                .map(|j| a[i].iter().zip(a[j].iter()).map(|(x, y)| x * y).sum())
                .collect()
        })
        .collect();
    for i in 0..rows {
        let tail: Vec<f64> = ((i + 1)..rows).map(|j| res[j][i]).collect();
        res[i].extend(tail);
    }
    res
}

fn gaussian_solve(a: &[Vec<f64>], rhs: &[Vec<f64>]) -> Option<Vec<Vec<f64>>> {
    let mut res: Vec<Vec<f64>> = rhs.to_vec();
    let mut m: Vec<Vec<f64>> = a.to_vec();
    let rows_m = m.len();

    for i in (0..rows_m).rev() {
        // Python `abs_col.index(max(abs_col))` picks the first row achieving max.
        let mut best_j = 0usize;
        let mut best_val = m[0][i].abs();
        for j in 1..=i {
            let v = m[j][i].abs();
            if v > best_val {
                best_val = v;
                best_j = j;
            }
        }
        if i != best_j {
            m.swap(i, best_j);
            res.swap(i, best_j);
        }

        if m[i][i].abs() < 1e-10 {
            return None;
        }
        let recipr = 1.0 / m[i][i];
        let m_i: Vec<f64> = m[i][..i].iter().map(|&v| v * recipr).collect();
        let res_i: Vec<f64> = res[i].iter().map(|&v| v * recipr).collect();
        m[i] = m_i.clone();
        res[i] = res_i.clone();

        for j in 0..i {
            let c = m[j][i];
            m[j] = m[j].iter().zip(m_i.iter()).map(|(&mjk, &mik)| mjk - c * mik).collect();
            res[j] = res[j].iter().zip(res_i.iter()).map(|(&rjk, &rik)| rjk - c * rik).collect();
        }
    }

    let mut rest = mat_transp(&res);
    if rest.is_empty() {
        return Some(res);
    }
    for rest_k in &mut rest {
        for i in 1..rows_m {
            let s: f64 = m[i].iter().zip(rest_k[..i].iter()).map(|(&x, &y)| x * y).sum();
            rest_k[i] -= s;
        }
    }
    Some(mat_transp(&rest))
}

fn pseudo_inverse(m: &[Vec<f64>]) -> Option<Vec<Vec<f64>>> {
    let mt = mat_transp(m);
    let mtm = mat_mul_transp(&mt);
    gaussian_solve(&mtm, &mt)
}

pub fn get_zv_shaper(shaper_freq: f64, damping_ratio: f64) -> (Vec<f64>, Vec<f64>) {
    let df = (1.0 - damping_ratio * damping_ratio).sqrt();
    let k = (-damping_ratio * PI / df).exp();
    let t_d = 1.0 / (shaper_freq * df);
    (vec![1.0, k], vec![0.0, 0.5 * t_d])
}

pub fn get_zvd_shaper(shaper_freq: f64, damping_ratio: f64) -> (Vec<f64>, Vec<f64>) {
    let df = (1.0 - damping_ratio * damping_ratio).sqrt();
    let k = (-damping_ratio * PI / df).exp();
    let t_d = 1.0 / (shaper_freq * df);
    (vec![1.0, 2.0 * k, k * k], vec![0.0, 0.5 * t_d, t_d])
}

pub fn get_mzv_coeffs(n: usize, t: f64) -> Result<(Vec<f64>, Vec<f64>), String> {
    if n < 3 {
        return Err(format!("Too small n={}, must be at least 3", n));
    }
    let nf = n as f64;
    if nf <= 2.0 * t + 1.0 + 1e-7 {
        return Err(format!(
            "Too large t={:.6} for n={}, must be less than {:.6}",
            t,
            n,
            0.5 * (nf - 1.0)
        ));
    }
    let tau = t * (nf - 2.0) / (nf - 2.0 * t - 1.0);
    let ts: Vec<f64> = (0..n).map(|i| (i as f64) * t / (nf - 1.0)).collect();
    let mut m: Vec<Vec<f64>> = Vec::with_capacity(1 + 2 * (n - 1));
    let mut f_vec: Vec<f64> = Vec::with_capacity(1 + 2 * (n - 1));
    m.push(vec![1.0; n]);
    f_vec.push(1.0);
    for i in 0..(n - 1) {
        let freq_mult = 2.0 * PI * (1.0 + (i as f64) / tau);
        m.push(ts.iter().map(|&tj| (freq_mult * tj).cos()).collect());
        m.push(ts.iter().map(|&tj| (freq_mult * tj).sin()).collect());
        f_vec.push(0.0);
        f_vec.push(0.0);
    }
    let m_inv = pseudo_inverse(&m)
        .ok_or_else(|| format!("Ill-formed shaper with n={}, t={:.6}", n, t))?;
    let a: Vec<f64> = (0..n)
        .map(|j| f_vec.iter().zip(m_inv[j].iter()).map(|(&fk, &mjk)| fk * mjk).sum())
        .collect();
    if a.iter().any(|&ai| ai < -0.00001) {
        return Err(format!("Negative-valued shaper with n={}, t={:.6}", n, t));
    }
    Ok((a, ts))
}

pub fn get_mzv_shaper(
    shaper_freq: f64,
    damping_ratio: f64,
    n: usize,
    mut t: f64,
    tau: f64,
) -> Result<(Vec<f64>, Vec<f64>), String> {
    let nf = n as f64;
    if tau == 0.0 && t == 0.0 {
        t = 0.75;
    } else if tau != 0.0 {
        t = tau * (nf - 1.0) / (nf + 2.0 * tau - 2.0);
    }
    let (mut a, mut ts) = get_mzv_coeffs(n, t)?;
    let df = (1.0 - damping_ratio * damping_ratio).sqrt();
    let k = (-2.0 * t * damping_ratio * PI / ((nf - 1.0) * df)).exp();
    let t_d = 1.0 / (shaper_freq * df);
    let mut kp = k;
    for i in 1..n {
        ts[i] *= t_d;
        a[i] *= kp;
        kp *= k;
    }
    Ok((a, ts))
}

pub fn get_ei_shaper(shaper_freq: f64, damping_ratio: f64, v_tol: f64) -> (Vec<f64>, Vec<f64>) {
    let df = (1.0 - damping_ratio * damping_ratio).sqrt();
    let t_d = 1.0 / (shaper_freq * df);
    let dr = damping_ratio;

    let a1 = (0.24968 + 0.24961 * v_tol)
        + ((0.80008 + 1.23328 * v_tol) + (0.49599 + 3.17316 * v_tol) * dr) * dr;
    let a3 = (0.25149 + 0.21474 * v_tol)
        + ((-0.83249 + 1.41498 * v_tol) + (0.85181 - 4.90094 * v_tol) * dr) * dr;
    let a2 = 1.0 - a1 - a3;

    let t2 = 0.4999
        + (((0.46159 + 8.57843 * v_tol) * v_tol)
            + (((4.26169 - 108.644 * v_tol) * v_tol)
                + ((1.75601 + 336.989 * v_tol) * v_tol) * dr)
                * dr)
            * dr;

    (vec![a1, a2, a3], vec![0.0, t2 * t_d, t_d])
}

fn shaper_from_expansion_coeffs<const N: usize>(
    shaper_freq: f64,
    damping_ratio: f64,
    t: &[[f64; 4]; N],
    a: &[[f64; 4]; N],
) -> (Vec<f64>, Vec<f64>) {
    let tau = 1.0 / shaper_freq;
    let mut ts = Vec::with_capacity(N);
    let mut amps = Vec::with_capacity(N);
    for i in 0..N {
        let mut u = t[i][3];
        let mut v = a[i][3];
        for j in 0..3 {
            u = u * damping_ratio + t[i][2 - j];
            v = v * damping_ratio + a[i][2 - j];
        }
        ts.push(u * tau);
        amps.push(v);
    }
    (amps, ts)
}

pub fn get_2hump_ei_shaper(shaper_freq: f64, damping_ratio: f64) -> (Vec<f64>, Vec<f64>) {
    const T: [[f64; 4]; 4] = [
        [0.0, 0.0, 0.0, 0.0],
        [0.49890, 0.16270, -0.54262, 6.16180],
        [0.99748, 0.18382, -1.58270, 8.17120],
        [1.49920, -0.09297, -0.28338, 1.85710],
    ];
    const A: [[f64; 4]; 4] = [
        [0.16054, 0.76699, 2.26560, -1.22750],
        [0.33911, 0.45081, -2.58080, 1.73650],
        [0.34089, -0.61533, -0.68765, 0.42261],
        [0.15997, -0.60246, 1.00280, -0.93145],
    ];
    shaper_from_expansion_coeffs(shaper_freq, damping_ratio, &T, &A)
}

pub fn get_3hump_ei_shaper(shaper_freq: f64, damping_ratio: f64) -> (Vec<f64>, Vec<f64>) {
    const T: [[f64; 4]; 5] = [
        [0.0, 0.0, 0.0, 0.0],
        [0.49974, 0.23834, 0.44559, 12.4720],
        [0.99849, 0.29808, -2.36460, 23.3990],
        [1.49870, 0.10306, -2.01390, 17.0320],
        [1.99960, -0.28231, 0.61536, 5.40450],
    ];
    const A: [[f64; 4]; 5] = [
        [0.11275, 0.76632, 3.29160, -1.44380],
        [0.23698, 0.61164, -2.57850, 4.85220],
        [0.30008, -0.19062, -2.14560, 0.13744],
        [0.23775, -0.73297, 0.46885, -2.08650],
        [0.11244, -0.45439, 0.96382, -1.46000],
    ];
    shaper_from_expansion_coeffs(shaper_freq, damping_ratio, &T, &A)
}

pub fn init_shaper(
    shaper_spec: &str,
    shaper_freq: f64,
    damping_ratio: f64,
) -> Result<(Vec<f64>, Vec<f64>), String> {
    let (base_name, raw_args) = match parse_shaper_call(shaper_spec) {
        Some((b, a)) => (b, Some(a.trim())),
        None => (shaper_spec, None),
    };

    let mut pos_args: Vec<f64> = Vec::new();
    let mut kv_args: Vec<(&str, f64)> = Vec::new();
    if let Some(args) = raw_args {
        if !args.is_empty() {
            for part in args.split(',') {
                let part = part.trim();
                if part.is_empty() {
                    continue;
                }
                if let Some((k, v)) = part.split_once('=') {
                    let val: f64 = v
                        .trim()
                        .parse()
                        .map_err(|_| format!("Invalid shaper parameter '{}'", part))?;
                    kv_args.push((k.trim(), val));
                } else {
                    let val: f64 = part
                        .parse()
                        .map_err(|_| format!("Invalid shaper parameter '{}'", part))?;
                    pos_args.push(val);
                }
            }
            if !pos_args.is_empty() && !kv_args.is_empty() {
                return Err(
                    "Mixing named and non-named shaper parameters is not supported".to_string(),
                );
            }
        }
    }

    match base_name {
        "zv" => {
            if !pos_args.is_empty() || !kv_args.is_empty() {
                return Err("zv takes no extra parameters".to_string());
            }
            Ok(get_zv_shaper(shaper_freq, damping_ratio))
        }
        "zvd" => {
            if !pos_args.is_empty() || !kv_args.is_empty() {
                return Err("zvd takes no extra parameters".to_string());
            }
            Ok(get_zvd_shaper(shaper_freq, damping_ratio))
        }
        "mzv" => {
            let mut n = 3usize;
            let mut t = 0.0;
            let mut tau = 0.0;
            if !pos_args.is_empty() {
                if pos_args.len() > 3 {
                    return Err("Too many parameters for mzv".to_string());
                }
                n = pos_args[0] as usize;
                if pos_args.len() >= 2 {
                    t = pos_args[1];
                }
                if pos_args.len() >= 3 {
                    tau = pos_args[2];
                }
            } else {
                for (k, v) in kv_args {
                    match k {
                        "n" => n = v as usize,
                        "t" => t = v,
                        "tau" => tau = v,
                        _ => return Err(format!("Unknown mzv parameter '{}'", k)),
                    }
                }
            }
            get_mzv_shaper(shaper_freq, damping_ratio, n, t, tau)
        }
        "ei" => {
            let mut v_tol = 1.0 / SHAPER_VIBRATION_REDUCTION;
            if !pos_args.is_empty() {
                if pos_args.len() > 1 {
                    return Err("Too many parameters for ei".to_string());
                }
                v_tol = pos_args[0];
            } else {
                for (k, v) in kv_args {
                    match k {
                        "v_tol" => v_tol = v,
                        _ => return Err(format!("Unknown ei parameter '{}'", k)),
                    }
                }
            }
            Ok(get_ei_shaper(shaper_freq, damping_ratio, v_tol))
        }
        "2hump_ei" => {
            if !pos_args.is_empty() || !kv_args.is_empty() {
                return Err("2hump_ei takes no extra parameters".to_string());
            }
            Ok(get_2hump_ei_shaper(shaper_freq, damping_ratio))
        }
        "3hump_ei" => {
            if !pos_args.is_empty() || !kv_args.is_empty() {
                return Err("3hump_ei takes no extra parameters".to_string());
            }
            Ok(get_3hump_ei_shaper(shaper_freq, damping_ratio))
        }
        _ => Err(format!("Unknown shaper {}", base_name)),
    }
}

// ---------------------------------------------------------------------------
// Shaper Estimation, Smoothing, Max Accel, Fitting & Best Selection
// ---------------------------------------------------------------------------

pub fn estimate_shaper(
    shaper: &(Vec<f64>, Vec<f64>),
    test_damping_ratio: f64,
    test_freqs: &[f64],
) -> Vec<f64> {
    let (a, t) = shaper;
    let k = a.len();
    if k == 0 {
        return vec![0.0; test_freqs.len()];
    }
    let inv_d = 1.0 / a.iter().sum::<f64>();
    let t_last = t[k - 1];
    let dr_factor = (1.0 - test_damping_ratio * test_damping_ratio).sqrt();
    let mut dt_tail = Vec::with_capacity(k);
    for &tj in t {
        dt_tail.push(t_last - tj);
    }

    let mut out = Vec::with_capacity(test_freqs.len());
    for &freq in test_freqs {
        let omega = 2.0 * PI * freq;
        let damping = test_damping_ratio * omega;
        let omega_d = omega * dr_factor;
        let mut s_sum = 0.0;
        let mut c_sum = 0.0;
        for j in 0..k {
            let w = a[j] * (-damping * dt_tail[j]).exp();
            let (sin_v, cos_v) = (omega_d * t[j]).sin_cos();
            s_sum += w * sin_v;
            c_sum += w * cos_v;
        }
        out.push((s_sum * s_sum + c_sum * c_sum).sqrt() * inv_d);
    }
    out
}

pub fn estimate_remaining_vibrations(
    shaper: &(Vec<f64>, Vec<f64>),
    test_damping_ratio: f64,
    freq_bins: &[f64],
    psd: &[f64],
) -> (f64, Vec<f64>) {
    let vals = estimate_shaper(shaper, test_damping_ratio, freq_bins);
    let psd_max = psd.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let vibr_threshold = psd_max / SHAPER_VIBRATION_REDUCTION;
    let rem_terms: Vec<f64> = vals
        .iter()
        .zip(psd.iter())
        .map(|(&v, &p)| (v * p - vibr_threshold).max(0.0))
        .collect();
    let all_terms: Vec<f64> = psd.iter().map(|&p| (p - vibr_threshold).max(0.0)).collect();
    let remaining_vibrations = stats::pairwise_sum(&rem_terms);
    let all_vibrations = stats::pairwise_sum(&all_terms);
    (remaining_vibrations / all_vibrations, vals)
}

pub fn get_shaper_smoothing(shaper: &(Vec<f64>, Vec<f64>), accel: f64, scv: f64) -> f64 {
    let half_accel = accel * 0.5;
    let (a, t) = shaper;
    let n = t.len();
    let inv_d = 1.0 / a.iter().sum::<f64>();
    let ts: f64 = (0..n).map(|i| a[i] * t[i]).sum::<f64>() * inv_d;

    let mut offset_90 = 0.0;
    let mut offset_180 = 0.0;
    for i in 0..n {
        let dt = t[i] - ts;
        if t[i] >= ts {
            offset_90 += a[i] * (scv + half_accel * dt) * dt;
        }
        offset_180 += a[i] * half_accel * dt * dt;
    }
    offset_90 *= inv_d * SQRT_2;
    offset_180 *= inv_d;
    offset_90.max(offset_180)
}

fn bisect<F: Fn(f64) -> bool>(func: F) -> f64 {
    let mut left = 1.0;
    let mut right = 1.0;
    if !func(1e-9) {
        return 0.0;
    }
    while !func(left) {
        right = left;
        left *= 0.5;
    }
    if right == left {
        while func(right) {
            right *= 2.0;
        }
    }
    while right - left > 1e-8 {
        let middle = (left + right) * 0.5;
        if func(middle) {
            left = middle;
        } else {
            right = middle;
        }
    }
    left
}

pub fn find_shaper_max_accel(shaper: &(Vec<f64>, Vec<f64>), scv: f64) -> f64 {
    bisect(|test_accel| get_shaper_smoothing(shaper, test_accel, scv) <= TARGET_SMOOTHING)
}

#[derive(Debug, Clone)]
pub struct CalibrationResult {
    pub name: String,
    pub freq: f64,
    pub freq_bins: Vec<f64>,
    pub vals: Vec<f64>,
    pub vibrs: f64,
    pub smoothing: f64,
    pub score: f64,
    pub max_accel: f64,
}

#[derive(Debug, Clone)]
pub enum ShaperFreqsSpec {
    Range(Option<f64>, Option<f64>, Option<f64>),
    List(Vec<f64>),
}

impl Default for ShaperFreqsSpec {
    fn default() -> Self {
        ShaperFreqsSpec::Range(None, None, None)
    }
}

#[derive(Debug, Clone)]
pub struct DatasetPsd {
    #[allow(dead_code)]
    pub name: Option<String>,
    pub freq_bins: Vec<f64>,
    pub psd_sum: Vec<f64>,
}

/// Port of `ShaperCalibrate.fit_shaper`, returning `(selected, all_candidates)`.
/// In Python `fit_shaper` returns `[selected] + results`.
pub fn fit_shaper(
    shaper_name: &str,
    datasets: &[DatasetPsd],
    shaper_freqs: &ShaperFreqsSpec,
    damping_ratio: Option<f64>,
    scv: f64,
    max_smoothing: Option<f64>,
    max_vibrations: Option<f64>,
    test_damping_ratios: Option<&[f64]>,
    max_freq_arg: Option<f64>,
) -> Result<(CalibrationResult, Vec<CalibrationResult>), String> {
    if datasets.is_empty() {
        return Err("fit_shaper requires at least one dataset".to_string());
    }
    for d in datasets {
        if d.freq_bins.is_empty() || d.freq_bins.len() != d.psd_sum.len() {
            return Err("dataset freq_bins and psd_sum must be non-empty and equal length".into());
        }
    }

    let dr = damping_ratio
        .filter(|&v| v != 0.0)
        .unwrap_or(DEFAULT_DAMPING_RATIO);
    let test_drs: &[f64] = match test_damping_ratios {
        Some(s) if !s.is_empty() => s,
        _ => &TEST_DAMPING_RATIOS,
    };

    let shaper_cfg = get_shaper_cfg(shaper_name)
        .ok_or_else(|| format!("Unknown shaper {}", shaper_name))?;

    let test_freqs: Vec<f64> = match shaper_freqs {
        ShaperFreqsSpec::Range(start, end, step) => {
            let freq_end = end.filter(|&v| v != 0.0).unwrap_or(MAX_SHAPER_FREQ);
            let freq_start = start
                .filter(|&v| v != 0.0)
                .unwrap_or(shaper_cfg.min_freq)
                .min(freq_end - 1e-7);
            let freq_step = step.filter(|&v| v != 0.0).unwrap_or(0.2);
            stats::arange(freq_start, freq_end, freq_step)
        }
        ShaperFreqsSpec::List(list) => {
            if list.is_empty() {
                let freq_end = MAX_SHAPER_FREQ;
                let freq_start = shaper_cfg.min_freq.min(freq_end - 1e-7);
                stats::arange(freq_start, freq_end, 0.2)
            } else {
                list.clone()
            }
        }
    };

    if test_freqs.is_empty() {
        return Err("empty shaper test frequency range".to_string());
    }
    let test_freqs_max = test_freqs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let max_freq = max_freq_arg
        .filter(|&v| v != 0.0)
        .unwrap_or(MAX_FREQ)
        .max(test_freqs_max);

    let mut min_freq = max_freq;
    let mut clipped: Vec<(Vec<f64>, Vec<f64>)> = Vec::with_capacity(datasets.len());
    for d in datasets {
        let d_min = d.freq_bins.iter().copied().fold(f64::INFINITY, f64::min);
        min_freq = min_freq.min(d_min);
        let mut fb = Vec::new();
        let mut ps = Vec::new();
        for (&f, &p) in d.freq_bins.iter().zip(d.psd_sum.iter()) {
            if f <= max_freq {
                fb.push(f);
                ps.push(p);
            }
        }
        clipped.push((fb, ps));
    }
    let shaper_freq_bins = stats::arange(min_freq, max_freq, 0.2);

    let mut best_res_idx: Option<usize> = None;
    let mut results: Vec<CalibrationResult> = Vec::with_capacity(test_freqs.len());

    for &test_freq in test_freqs.iter().rev() {
        let mut shaper_vibrations = 0.0;
        let shaper = init_shaper(shaper_name, test_freq, dr)?;
        let shaper_smoothing = get_shaper_smoothing(&shaper, 5000.0, scv);
        if let Some(ms) = max_smoothing {
            if ms != 0.0 && shaper_smoothing > ms {
                if let Some(bi) = best_res_idx {
                    return Ok((results[bi].clone(), results));
                }
            }
        }
        let max_accel = find_shaper_max_accel(&shaper, scv);
        let mut all_shaper_vals: Vec<(&[f64], Vec<f64>)> = Vec::with_capacity(clipped.len());

        for (fb, ps) in &clipped {
            let mut shaper_vals = vec![0.0; fb.len()];
            for &tdr in test_drs {
                let (vibrations, vals) = estimate_remaining_vibrations(&shaper, tdr, fb, ps);
                for (sv, &v) in shaper_vals.iter_mut().zip(vals.iter()) {
                    if v.is_nan() || v > *sv {
                        *sv = v;
                    }
                }
                if vibrations > shaper_vibrations {
                    shaper_vibrations = vibrations;
                }
            }
            all_shaper_vals.push((fb.as_slice(), shaper_vals));
        }

        let shaper_score = shaper_smoothing
            * (shaper_vibrations.powf(1.5) + shaper_vibrations * 0.2 + 0.01);
        let mut interp_vals = vec![0.0; shaper_freq_bins.len()];
        for (fb, vals) in &all_shaper_vals {
            let iv = stats::interp(&shaper_freq_bins, fb, vals);
            for (dst, &v) in interp_vals.iter_mut().zip(iv.iter()) {
                if v.is_nan() || v > *dst {
                    *dst = v;
                }
            }
        }

        results.push(CalibrationResult {
            name: shaper_name.to_string(),
            freq: test_freq,
            freq_bins: shaper_freq_bins.clone(),
            vals: interp_vals,
            vibrs: shaper_vibrations,
            smoothing: shaper_smoothing,
            score: shaper_score,
            max_accel,
        });

        let cur_idx = results.len() - 1;
        match best_res_idx {
            None => best_res_idx = Some(cur_idx),
            Some(bi) if results[bi].vibrs > results[cur_idx].vibrs => best_res_idx = Some(cur_idx),
            _ => {}
        }
    }

    let best_idx = best_res_idx.ok_or_else(|| "no shaper candidates evaluated".to_string())?;
    let best_vibrs = results[best_idx].vibrs;
    let mut selected_idx = best_idx;
    for (idx, res) in results.iter().enumerate().rev() {
        if res.vibrs < best_vibrs * 1.1 + 0.0005
            && (res.score < results[selected_idx].score
                || max_vibrations.map_or(false, |mv| best_vibrs > mv))
        {
            selected_idx = idx;
        }
    }

    Ok((results[selected_idx].clone(), results))
}

#[derive(Debug, Clone)]
pub struct FindBestOutput {
    pub best_index: Option<usize>,
    pub all_shapers: Vec<CalibrationResult>,
    pub logs: Vec<String>,
}

/// Port of `ShaperCalibrate.find_best_shaper`.
pub fn find_best_shaper(
    datasets: &[DatasetPsd],
    shapers: Option<&[String]>,
    damping_ratio: Option<f64>,
    scv: f64,
    shaper_freqs: &ShaperFreqsSpec,
    max_smoothing: Option<f64>,
    max_vibrations: Option<f64>,
    test_damping_ratios: Option<&[f64]>,
    max_freq: Option<f64>,
) -> Result<FindBestOutput, String> {
    let default_names: Vec<String>;
    let shaper_list: &[String] = match shapers {
        Some(s) if !s.is_empty() => s,
        _ => {
            default_names = AUTOTUNE_SHAPERS.iter().map(|s| s.to_string()).collect();
            &default_names
        }
    };

    let mut best_shaper: Option<CalibrationResult> = None;
    let mut all_shapers: Vec<CalibrationResult> = Vec::new();
    let mut logs: Vec<String> = Vec::new();

    for shaper_name in shaper_list {
        let shaper_cfg = match get_shaper_cfg(shaper_name) {
            Some(cfg) => cfg,
            None => {
                logs.push(format!("Unknown shaper {}", shaper_name));
                continue;
            }
        };
        if let Err(e) = init_shaper(shaper_name, shaper_cfg.min_freq, DEFAULT_DAMPING_RATIO) {
            logs.push(format!("Cannot initialize shaper {}: {}", shaper_name, e));
            continue;
        }

        let (mut shaper, results) = fit_shaper(
            shaper_name,
            datasets,
            shaper_freqs,
            damping_ratio,
            scv,
            max_smoothing,
            max_vibrations,
            test_damping_ratios,
            max_freq,
        )?;

        let take_shaper = match &best_shaper {
            None => true,
            Some(bs) => {
                shaper.score * 1.2 < bs.score
                    || (shaper.score * 1.05 < bs.score && shaper.smoothing * 1.1 < bs.smoothing)
                    || max_vibrations
                        .map_or(false, |mv| bs.vibrs > mv && shaper.vibrs < bs.vibrs)
            }
        };
        if take_shaper {
            best_shaper = Some(shaper.clone());
        }

        for s in results.iter().rev() {
            let cur_best = best_shaper.as_ref().unwrap();
            if s.vibrs < cur_best.vibrs && s.smoothing < cur_best.smoothing {
                best_shaper = Some(s.clone());
                shaper = s.clone();
            }
        }

        let rounded_accel = pyfmt::py_round(shaper.max_accel / 100.0, 0) * 100.0;
        logs.push(format!(
            "Fitted shaper '{}' frequency = {} Hz (vibrations = {}%, smoothing ~= {})",
            shaper.name,
            pyfmt::py_fmt_f(shaper.freq, 1),
            pyfmt::py_fmt_f(shaper.vibrs * 100.0, 1),
            pyfmt::py_fmt_f(shaper.smoothing, 3),
        ));
        logs.push(format!(
            "To avoid too much smoothing with '{}', suggested max_accel <= {} mm/sec^2",
            shaper.name,
            pyfmt::py_fmt_f(rounded_accel, 0),
        ));
        all_shapers.push(shaper);
    }

    if let Some(ref bs) = best_shaper {
        if bs.name == "zv" {
            let bs_vibrs = bs.vibrs;
            for tuned in &all_shapers {
                if tuned.name != "zv" && tuned.vibrs * 1.1 < bs_vibrs {
                    best_shaper = Some(tuned.clone());
                    break;
                }
            }
        }
    }

    let best_index = best_shaper.as_ref().and_then(|bs| {
        all_shapers
            .iter()
            .position(|s| s.name == bs.name && s.freq == bs.freq)
    });

    Ok(FindBestOutput {
        best_index,
        all_shapers,
        logs,
    })
}

// ---------------------------------------------------------------------------
// JSON CLI Request / Response Serialization
// ---------------------------------------------------------------------------

#[derive(Debug, Deserialize)]
pub struct ShaperPsdRequest {
    #[serde(default)]
    pub name: Option<String>,
    #[serde(default)]
    pub samples: Option<Vec<[f64; 4]>>,
    #[serde(default)]
    pub lis2dw: Option<Lis2dwUnpackInput>,
    #[serde(default)]
    pub normalize: bool,
}

#[derive(Debug, Deserialize)]
pub struct DatasetInput {
    #[serde(default)]
    pub name: Option<String>,
    pub freq_bins: Vec<f64>,
    pub psd_sum: Vec<f64>,
    #[serde(default = "default_true")]
    pub normalized: bool,
}

fn default_true() -> bool {
    true
}

#[derive(Debug, Deserialize)]
#[serde(untagged)]
pub enum ShaperFreqsInput {
    TaggedRange { range: [Option<f64>; 3] },
    TaggedList { list: Vec<f64> },
    List(Vec<f64>),
}

impl ShaperFreqsInput {
    fn to_spec(&self) -> ShaperFreqsSpec {
        match self {
            ShaperFreqsInput::TaggedRange { range } => {
                ShaperFreqsSpec::Range(range[0], range[1], range[2])
            }
            ShaperFreqsInput::TaggedList { list } | ShaperFreqsInput::List(list) => {
                ShaperFreqsSpec::List(list.clone())
            }
        }
    }
}

#[derive(Debug, Deserialize)]
pub struct ShaperFitRequest {
    pub datasets: Vec<DatasetInput>,
    #[serde(default)]
    pub shapers: Option<Vec<String>>,
    #[serde(default)]
    pub shaper_freqs: Option<ShaperFreqsInput>,
    #[serde(default)]
    pub damping_ratio: Option<f64>,
    #[serde(default)]
    pub scv: Option<f64>,
    #[serde(default)]
    pub max_smoothing: Option<f64>,
    #[serde(default)]
    pub max_vibrations: Option<f64>,
    #[serde(default)]
    pub test_damping_ratios: Option<Vec<f64>>,
    #[serde(default)]
    pub max_freq: Option<f64>,
    #[serde(default)]
    pub include_candidates: bool,
}

#[derive(Debug, Deserialize)]
pub struct ShaperCalibrateRequest {
    #[serde(default)]
    pub name: Option<String>,
    #[serde(default)]
    pub samples: Option<Vec<[f64; 4]>>,
    #[serde(default)]
    pub lis2dw: Option<Lis2dwUnpackInput>,
    #[serde(default)]
    pub shapers: Option<Vec<String>>,
    #[serde(default)]
    pub shaper_freqs: Option<ShaperFreqsInput>,
    #[serde(default)]
    pub damping_ratio: Option<f64>,
    #[serde(default)]
    pub scv: Option<f64>,
    #[serde(default)]
    pub max_smoothing: Option<f64>,
    #[serde(default)]
    pub max_vibrations: Option<f64>,
    #[serde(default)]
    pub test_damping_ratios: Option<Vec<f64>>,
    #[serde(default)]
    pub max_freq: Option<f64>,
}

fn calibration_data_to_json(cd: &CalibrationData, last_chip_clock: Option<i64>) -> Json {
    let mut pairs = vec![
        (
            "name",
            cd.name
                .as_ref()
                .map(|s| Json::Str(s.clone()))
                .unwrap_or(Json::Null),
        ),
        ("freq_bins", Json::floats(&cd.freq_bins)),
        ("psd_sum", Json::floats(&cd.psd_sum)),
        ("psd_x", Json::floats(&cd.psd_x)),
        ("psd_y", Json::floats(&cd.psd_y)),
        ("psd_z", Json::floats(&cd.psd_z)),
    ];
    if let Some(clock) = last_chip_clock {
        pairs.push(("last_chip_clock", Json::Int(clock)));
    }
    Json::obj(pairs)
}

fn result_to_json(r: &CalibrationResult, include_freq_bins: bool) -> Json {
    let mut pairs = vec![
        ("name", Json::Str(r.name.clone())),
        ("freq", Json::Float(r.freq)),
    ];
    if include_freq_bins {
        pairs.push(("freq_bins", Json::floats(&r.freq_bins)));
    }
    pairs.extend([
        ("vals", Json::floats(&r.vals)),
        ("vibrs", Json::Float(r.vibrs)),
        ("smoothing", Json::Float(r.smoothing)),
        ("score", Json::Float(r.score)),
        ("max_accel", Json::Float(r.max_accel)),
    ]);
    Json::obj(pairs)
}

pub fn run_lis2dw_unpack(req: Lis2dwUnpackInput) -> Result<Json, String> {
    let (samples, last_chip_clock) = unpack_lis2dw(&req)?;
    let samp_json = Json::List(samples.iter().map(|s| Json::floats(s)).collect());
    Ok(Json::obj(vec![
        ("samples", samp_json),
        ("last_chip_clock", Json::Int(last_chip_clock)),
    ]))
}

pub fn run_shaper_psd(req: ShaperPsdRequest) -> Result<Json, String> {
    let (samples, last_chip_clock) = match (req.samples, req.lis2dw) {
        (Some(s), None) => (s, None),
        (None, Some(l)) => {
            let (s, c) = unpack_lis2dw(&l)?;
            (s, Some(c))
        }
        (None, None) => return Ok(Json::Null),
        (Some(_), Some(_)) => {
            return Err("specify either 'samples' or 'lis2dw', not both".to_string())
        }
    };
    let mut cd = match calc_freq_response(req.name, &samples) {
        Some(cd) => cd,
        None => return Ok(Json::Null),
    };
    if req.normalize {
        cd.normalize_to_frequencies();
    }
    Ok(calibration_data_to_json(&cd, last_chip_clock))
}

pub fn run_shaper_fit(req: ShaperFitRequest) -> Result<Json, String> {
    let datasets: Vec<DatasetPsd> = req
        .datasets
        .into_iter()
        .map(|mut d| {
            if !d.normalized {
                normalize_psd_slice(&d.freq_bins, &mut d.psd_sum);
            }
            DatasetPsd {
                name: d.name,
                freq_bins: d.freq_bins,
                psd_sum: d.psd_sum,
            }
        })
        .collect();

    let scv = req.scv.unwrap_or(5.0);
    let freq_spec = req
        .shaper_freqs
        .as_ref()
        .map(|f| f.to_spec())
        .unwrap_or_default();

    if req.include_candidates {
        let shaper_name = req
            .shapers
            .as_ref()
            .and_then(|s| s.first())
            .map(|s| s.as_str())
            .ok_or_else(|| "include_candidates requires a shaper name in 'shapers'".to_string())?;
        let (selected, candidates) = fit_shaper(
            shaper_name,
            &datasets,
            &freq_spec,
            req.damping_ratio,
            scv,
            req.max_smoothing,
            req.max_vibrations,
            req.test_damping_ratios.as_deref(),
            req.max_freq,
        )?;
        let shared_bins = Json::floats(&selected.freq_bins);
        let cand_json = Json::List(
            candidates
                .iter()
                .map(|c| result_to_json(c, false))
                .collect(),
        );
        return Ok(Json::obj(vec![
            ("freq_bins", shared_bins),
            ("selected", result_to_json(&selected, false)),
            ("candidates", cand_json),
        ]));
    }

    let out = find_best_shaper(
        &datasets,
        req.shapers.as_deref(),
        req.damping_ratio,
        scv,
        &freq_spec,
        req.max_smoothing,
        req.max_vibrations,
        req.test_damping_ratios.as_deref(),
        req.max_freq,
    )?;

    let shared_bins = out
        .all_shapers
        .first()
        .map(|s| Json::floats(&s.freq_bins))
        .unwrap_or_else(|| Json::List(Vec::new()));
    let best_json = out
        .best_index
        .map(|idx| result_to_json(&out.all_shapers[idx], true))
        .unwrap_or(Json::Null);
    let best_idx_json = out
        .best_index
        .map(|idx| Json::Int(idx as i64))
        .unwrap_or(Json::Null);
    let shapers_json = Json::List(
        out.all_shapers
            .iter()
            .map(|s| result_to_json(s, true))
            .collect(),
    );
    let logs_json = Json::List(out.logs.into_iter().map(Json::Str).collect());

    Ok(Json::obj(vec![
        ("freq_bins", shared_bins),
        ("best", best_json),
        ("best_index", best_idx_json),
        ("shapers", shapers_json),
        ("logs", logs_json),
    ]))
}

pub fn run_shaper_calibrate(req: ShaperCalibrateRequest) -> Result<Json, String> {
    let (samples, last_chip_clock) = match (req.samples, req.lis2dw) {
        (Some(s), None) => (s, None),
        (None, Some(l)) => {
            let (s, c) = unpack_lis2dw(&l)?;
            (s, Some(c))
        }
        (None, None) => return Ok(Json::Null),
        (Some(_), Some(_)) => {
            return Err("specify either 'samples' or 'lis2dw', not both".to_string())
        }
    };
    let mut cd = match calc_freq_response(req.name, &samples) {
        Some(cd) => cd,
        None => return Ok(Json::Null),
    };
    let raw_psd = calibration_data_to_json(&cd, last_chip_clock);
    cd.normalize_to_frequencies();

    let ds = vec![DatasetPsd {
        name: cd.name.clone(),
        freq_bins: cd.freq_bins.clone(),
        psd_sum: cd.psd_sum.clone(),
    }];
    let scv = req.scv.unwrap_or(5.0);
    let freq_spec = req
        .shaper_freqs
        .as_ref()
        .map(|f| f.to_spec())
        .unwrap_or_default();
    let out = find_best_shaper(
        &ds,
        req.shapers.as_deref(),
        req.damping_ratio,
        scv,
        &freq_spec,
        req.max_smoothing,
        req.max_vibrations,
        req.test_damping_ratios.as_deref(),
        req.max_freq,
    )?;

    let best_json = out
        .best_index
        .map(|idx| result_to_json(&out.all_shapers[idx], true))
        .unwrap_or(Json::Null);
    let best_idx_json = out
        .best_index
        .map(|idx| Json::Int(idx as i64))
        .unwrap_or(Json::Null);
    let shapers_json = Json::List(
        out.all_shapers
            .iter()
            .map(|s| result_to_json(s, true))
            .collect(),
    );
    let logs_json = Json::List(out.logs.into_iter().map(Json::Str).collect());

    Ok(Json::obj(vec![
        ("psd", raw_psd),
        ("normalized_psd", calibration_data_to_json(&cd, None)),
        ("best", best_json),
        ("best_index", best_idx_json),
        ("shapers", shapers_json),
        ("logs", logs_json),
    ]))
}

// ---------------------------------------------------------------------------
// Rust Unit Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bessel_i0_and_kaiser_match_known_values() {
        // Known reference values: I0(0) = 1.0, I0(6.0) = 67.23440697647702...
        assert_eq!(bessel_i0(0.0), 1.0);
        assert!((bessel_i0(6.0) - 67.23440697647702).abs() < 1e-12);

        let w = kaiser(1024, 6.0);
        assert_eq!(w.len(), 1024);
        // Symmetric window, endpoints = 1.0 / I0(6.0), midpoint ~ 1.0
        let end_expected = 1.0 / bessel_i0(6.0);
        assert!((w[0] - end_expected).abs() < 1e-15);
        assert!((w[1023] - end_expected).abs() < 1e-15);
        for i in 0..512 {
            assert!((w[i] - w[1023 - i]).abs() < 1e-15);
        }
        assert!(w[511] > 0.99999);
    }

    #[test]
    fn nfft_power_of_two_rule_matches_klipper() {
        // 1600 Hz * 0.5 - 1 = 799 -> 799.bit_length() = 10 -> 1 << 10 = 1024
        assert_eq!(nfft_for_sampling_freq(1600.0), 1024);
        // 3200 Hz * 0.5 - 1 = 1599 -> 11 -> 2048
        assert_eq!(nfft_for_sampling_freq(3200.0), 2048);
        // 1024 Hz * 0.5 - 1 = 511 -> 9 -> 512
        assert_eq!(nfft_for_sampling_freq(1024.0), 512);
        // 1026 Hz * 0.5 - 1 = 512 -> 10 -> 1024
        assert_eq!(nfft_for_sampling_freq(1026.0), 1024);
    }

    #[test]
    fn radix2_rfft_matches_direct_dft_and_pair_trick() {
        let n = 64usize;
        let a: Vec<f64> = (0..n)
            .map(|i| {
                let t = i as f64 / n as f64;
                1.3 + 2.5 * (2.0 * PI * 7.0 * t).cos() - 0.8 * (2.0 * PI * 19.0 * t).sin()
            })
            .collect();
        let b: Vec<f64> = (0..n)
            .map(|i| {
                let t = i as f64 / n as f64;
                -0.4 + 1.1 * (2.0 * PI * 12.0 * t).sin() + 0.5 * (2.0 * PI * 32.0 * t).cos()
            })
            .collect();

        let bins_a = rfft(&a);
        let bins_b = rfft(&b);
        assert_eq!(bins_a.len(), n / 2 + 1);

        // Compare against naive O(N^2) DFT definition
        for k in 0..=(n / 2) {
            let mut dr = 0.0;
            let mut di = 0.0;
            for (idx, &val) in a.iter().enumerate() {
                let ang = -2.0 * PI * (k as f64) * (idx as f64) / (n as f64);
                dr += val * ang.cos();
                di += val * ang.sin();
            }
            assert!((bins_a[k].0 - dr).abs() < 1e-11, "bin {} re", k);
            assert!((bins_a[k].1 - di).abs() < 1e-11, "bin {} im", k);
        }

        // Verify two-for-one real FFT magnitude-squared matches individual rffts
        let plan = FftPlan::new(n);
        let mut re_buf = vec![0.0; n];
        let mut im_buf = vec![0.0; n];
        let mut mag_a = vec![0.0; n / 2 + 1];
        let mut mag_b = vec![0.0; n / 2 + 1];
        plan.rfft_mag_sq_pair(
            &a,
            Some(&b),
            &mut re_buf,
            &mut im_buf,
            &mut mag_a,
            Some(&mut mag_b),
        );
        for k in 0..=(n / 2) {
            let want_a = bins_a[k].0 * bins_a[k].0 + bins_a[k].1 * bins_a[k].1;
            let want_b = bins_b[k].0 * bins_b[k].0 + bins_b[k].1 * bins_b[k].1;
            assert!((mag_a[k] - want_a).abs() < 1e-10);
            assert!((mag_b[k] - want_b).abs() < 1e-10);
        }
    }

    #[test]
    fn all_shaper_defs_match_klipper_reference_coefficients() {
        let (a_zv, t_zv) = init_shaper("zv", 54.8, 0.1).unwrap();
        assert!((a_zv[0] - 1.0).abs() < 1e-15);
        assert!((a_zv[1] - 0.7292476142876709).abs() < 1e-14);
        assert!((t_zv[1] - 0.009170053058934417).abs() < 1e-15);

        let (a_mzv, t_mzv) = init_shaper("mzv", 54.8, 0.1).unwrap();
        let want_a_mzv = [0.2928932188134524, 0.32687415041000684, 0.18239874354058666];
        let want_t_mzv = [0.0, 0.006877539794200813, 0.013755079588401626];
        for i in 0..3 {
            assert!((a_mzv[i] - want_a_mzv[i]).abs() < 1e-14, "mzv A[{}]", i);
            assert!((t_mzv[i] - want_t_mzv[i]).abs() < 1e-15, "mzv T[{}]", i);
        }

        let (a_ei, t_ei) = init_shaper("ei", 54.8, 0.1).unwrap();
        let want_a_ei = [0.35488138, 0.45299809, 0.19212052999999998];
        for i in 0..3 {
            assert!((a_ei[i] - want_a_ei[i]).abs() < 1e-14);
        }
        assert!((t_ei[1] - 0.009256207092101119).abs() < 1e-15);

        let (a_2h, _) = init_shaper("2hump_ei", 54.8, 0.1).unwrap();
        assert!((a_2h[0] - 0.2586675).abs() < 1e-14);
        assert!((a_2h[3] - 0.10882055).abs() < 1e-14);

        let (a_3h, _) = init_shaper("3hump_ei", 54.8, 0.1).unwrap();
        assert!((a_3h[0] - 0.2208542).abs() < 1e-14);
        assert!((a_3h[4] - 0.0751792).abs() < 1e-14);
    }

    #[test]
    fn welch_psd_and_shaper_fit_detect_synthetic_resonance() {
        let fs = 1600.0;
        let n = 16000usize; // 10 seconds at 1600 Hz
        let f_res = 54.8;
        let samples: Vec<[f64; 4]> = (0..n)
            .map(|i| {
                let t = (i as f64) / fs;
                let x = 1000.0 * (2.0 * PI * f_res * t).sin();
                let y = 10.0 * (2.0 * PI * 17.0 * t).cos();
                let z = 5.0 * (2.0 * PI * 80.0 * t).sin();
                [t, x, y, z]
            })
            .collect();

        let mut cd = calc_freq_response(Some("x".into()), &samples).unwrap();
        assert_eq!(cd.freq_bins.len(), 513);
        // Peak of psd_x must be right next to 54.8 Hz (bin 35 = 54.6875 Hz)
        let peak_idx = cd
            .psd_x
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.partial_cmp(b.1).unwrap())
            .unwrap()
            .0;
        assert!((cd.freq_bins[peak_idx] - f_res).abs() < 2.0);

        cd.normalize_to_frequencies();
        let ds = vec![DatasetPsd {
            name: cd.name.clone(),
            freq_bins: cd.freq_bins.clone(),
            psd_sum: cd.psd_sum.clone(),
        }];
        let fit = find_best_shaper(
            &ds,
            None,
            None,
            5.0,
            &ShaperFreqsSpec::default(),
            None,
            None,
            None,
            Some(200.0),
        )
        .unwrap();
        assert_eq!(fit.all_shapers.len(), 5);
        let best = &fit.all_shapers[fit.best_index.unwrap()];
        assert!((best.freq - f_res).abs() < 3.0, "best={:?}", best);
        assert!(best.max_accel > 2000.0);
    }

    #[test]
    fn lis2dw_unpack_handles_sequence_wraparound_and_axes_map() {
        let scale = 9.80665 * 1.952 / 4.0;
        // 1 sample: rx = 100 (0x0064), ry = -200 (0xff38), rz = 300 (0x012c)
        let hex = "640038ff2c01";
        let input = Lis2dwUnpackInput {
            axes_map: [(1, -scale), (0, scale), (2, scale)],
            time_base: 10.0,
            chip_base: 65535.0 * 8.0,
            inv_freq: 1.0 / 1600.0,
            last_sequence: 0x10001,
            request_start_time: None,
            request_end_time: None,
            blocks: vec![
                Lis2dwBlock {
                    sequence: 0xffff,
                    data_hex: hex.to_string(),
                },
                Lis2dwBlock {
                    sequence: 0x0000,
                    data_hex: hex.to_string(),
                },
            ],
        };
        let (samples, last_clock) = unpack_lis2dw(&input).unwrap();
        assert_eq!(samples.len(), 2);
        // Block 0: seq = 0xffff (65535), msg_cdiff = 0 -> ptime = 10.0
        assert_eq!(samples[0][0], 10.0);
        // Block 1: seq = 0x10000 (65536), msg_cdiff = 8 -> ptime = 10.0 + 8/1600 = 10.005
        assert_eq!(samples[1][0], 10.005);
        assert_eq!(samples[0][1], round6(200.0 * scale));
        assert_eq!(samples[0][2], round6(100.0 * scale));
        assert_eq!(samples[0][3], round6(300.0 * scale));
        assert_eq!(last_clock, 0x10000 * 8);
    }
}
