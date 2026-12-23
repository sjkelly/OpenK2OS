//! Creality K2 / K2 Plus native Rust hardware & calibration drivers (`Wave 1.5` Track 2 Phase D):
//!
//! 1. **PRTouch v3 Load-Cell Probing, Nozzle Scrub & `K2MeshGuard`**
//!    (porting `k2-extras/prtouch_mainline.py`, `k2-extras/prtouch_open/*.py`,
//!    `k2-extras/k2_mesh_guard.py`, and `k2-extras/hark_mesh_check.py` directly atop `k2prtouch`).
//! 2. **Dual-Z Optical Bottom Switch Alignment & Saved Z-Tilt**
//!    (porting `k2-extras/k2_z_align.py` and `patches/klipper/0005-z-tilt-save-apply.patch`).
//! 3. **LIS2DW 1600 Hz Accelerometer, Resonance Tester & Load-Cell Pressure Advance**
//!    (porting `k2-extras/lis2dw_k2.py`, `resonance_tester.py` / `shaper_calibrate.py`,
//!    `k2-extras/pa_tester.py`, and `k2-extras/pa_pressure_log.py` directly atop `k2prtouch` & `k2pa`).
//! 4. **Nozzle-Camera Vision Calibration & Strain-Gauge Belt Tensioners**
//!    (porting `k2-extras/k2_nozzle_cam.py` and `k2-extras/k2_belt_tension.py` directly atop
//!    `k2vision` and `k2busd::proto`, with active-low `PF2` / `gpio162` RAII power-gating).
//!
//! All math, DSP, image analysis, and HX711/LIS2DW codecs execute 100% in-process through
//! linked Rust crates (`k2prtouch`, `k2pa`, `k2vision`, `k2busd`) with zero subprocess forks
//! and zero CFFI overhead.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::Duration;

use serde::{Deserialize, Serialize};
use serde_json::{json, Value as JsonValue};

use k2busd::proto::{
    build_frame, find_reply, TENSIONER_ADDR_X, TENSIONER_ADDR_Y, TENSIONER_TURNAROUND_MS,
};
use k2pa::cal_run::{
    analyse as cal_run_analyse, load as cal_run_load, recommend as cal_run_recommend,
    ExtruderMove as CalRunExtruderMove,
};
use k2pa::pyfmt::Json as PaJson;
use k2pa::search_overshoot::{
    find_corrected_pa, run_overshoot_eval, OvershootEvalInput, PaPosterior,
};
use k2pa::shaper::{
    calc_freq_response, find_best_shaper, fit_shaper, CalibrationData, CalibrationResult,
    DatasetPsd, FindBestOutput, ShaperFreqsSpec, DEFAULT_DAMPING_RATIO,
};
use k2pa::smart_flush::{
    analyze_staircase_flush, plan_staircase_flush, StaircaseAnalyzeInput, StaircaseFlushPlan,
    StaircasePlanConfig, StaircaseRheologyResult, StaircaseStepWindow,
};
use k2pa::step_response::{
    detect_force_sign, run as run_step_response, MoveData as PaMoveData, StepResponseInput,
};
use k2prtouch::{filter as prt_filter, lis2dw as prt_lis2dw, pres as prt_pres, zip as prt_zip};
use k2vision::calib::{
    analyze_focus_samples, calibrate_offset_two_dots, FocusSweepResult, OffsetCalResult,
};
use k2vision::flow::{
    analyze_flow_lines_single, analyze_flow_patch_single, analyze_flow_sweep, FlowMode,
    FlowSweepResult, RasterAxis,
};
use k2vision::gpio::{
    wait_for_sub_camera, NozzleCamPower, DEFAULT_GPIO_VALUE, DEFAULT_V4L_BY_ID_DIR,
};
use k2vision::img::{decode_jpeg, load_image, FrameStats, RgbImage};
use k2vision::pa::{
    analyze_pa_nested_single, analyze_pa_single, analyze_pa_sweep, ApexDir, PaMode, PaSweepResult,
};
use k2vision::smart_prime::{
    analyze_flow_smart_frame, analyze_pa_smart_frame, SmartFlowFrameConfig, SmartFlowFrameResult,
    SmartPaFrameConfig, SmartPaFrameResult,
};
use k2vision::v4l2::{CaptureOptions, MjpegCamera};

// ============================================================================
// Common numeric & JSON conversion helpers
// ============================================================================

#[inline]
fn median_f64(values: &[f64]) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    let mut sorted = values.to_vec();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let mid = sorted.len() / 2;
    if sorted.len() % 2 == 1 {
        sorted[mid]
    } else {
        0.5 * (sorted[mid - 1] + sorted[mid])
    }
}

#[inline]
fn round_n(v: f64, places: u32) -> f64 {
    if !v.is_finite() {
        return v;
    }
    let factor = 10f64.powi(places as i32);
    (v * factor).round() / factor
}

/// Convert `k2pa::pyfmt::Json` directly into `serde_json::Value` without string round-tripping.
pub fn pa_json_to_serde(j: &PaJson) -> JsonValue {
    match j {
        PaJson::Null => JsonValue::Null,
        PaJson::Bool(b) => JsonValue::Bool(*b),
        PaJson::Int(i) => json!(*i),
        PaJson::Float(x) => serde_json::Number::from_f64(*x)
            .map(JsonValue::Number)
            .unwrap_or(JsonValue::Null),
        PaJson::Str(s) => JsonValue::String(s.clone()),
        PaJson::List(items) => JsonValue::Array(items.iter().map(pa_json_to_serde).collect()),
        PaJson::Obj(pairs) => {
            let mut map = serde_json::Map::with_capacity(pairs.len());
            for (k, v) in pairs {
                map.insert(k.clone(), pa_json_to_serde(v));
            }
            JsonValue::Object(map)
        }
    }
}

fn pa_json_field<'a>(j: &'a PaJson, key: &str) -> Option<&'a PaJson> {
    if let PaJson::Obj(pairs) = j {
        for (k, v) in pairs {
            if k == key {
                return Some(v);
            }
        }
    }
    None
}

fn pa_json_f64(j: &PaJson) -> Option<f64> {
    match j {
        PaJson::Float(x) if x.is_finite() => Some(*x),
        PaJson::Int(i) => Some(*i as f64),
        _ => None,
    }
}

fn pa_json_str(j: &PaJson) -> Option<&str> {
    match j {
        PaJson::Str(s) => Some(s.as_str()),
        _ => None,
    }
}

fn pa_json_bool(j: &PaJson) -> Option<bool> {
    match j {
        PaJson::Bool(b) => Some(*b),
        _ => None,
    }
}

fn param_str<'a>(params: &'a BTreeMap<String, String>, key: &str) -> Option<&'a str> {
    params
        .get(key)
        .or_else(|| {
            params
                .iter()
                .find(|(k, _)| k.eq_ignore_ascii_case(key))
                .map(|(_, v)| v)
        })
        .map(|s| s.as_str())
}

fn param_f64(params: &BTreeMap<String, String>, key: &str, default: f64) -> Result<f64, String> {
    match param_str(params, key) {
        Some(raw) => raw
            .trim()
            .parse::<f64>()
            .map_err(|_| format!("Invalid float for {key}: '{raw}'")),
        None => Ok(default),
    }
}

fn param_opt_f64(params: &BTreeMap<String, String>, key: &str) -> Result<Option<f64>, String> {
    match param_str(params, key) {
        Some(raw) if !raw.trim().is_empty() => raw
            .trim()
            .parse::<f64>()
            .map(Some)
            .map_err(|_| format!("Invalid float for {key}: '{raw}'")),
        _ => Ok(None),
    }
}

fn param_i32(params: &BTreeMap<String, String>, key: &str, default: i32) -> Result<i32, String> {
    match param_str(params, key) {
        Some(raw) => raw
            .trim()
            .parse::<i32>()
            .map_err(|_| format!("Invalid integer for {key}: '{raw}'")),
        None => Ok(default),
    }
}

fn param_opt_i32(params: &BTreeMap<String, String>, key: &str) -> Result<Option<i32>, String> {
    match param_str(params, key) {
        Some(raw) if !raw.trim().is_empty() => raw
            .trim()
            .parse::<i32>()
            .map(Some)
            .map_err(|_| format!("Invalid integer for {key}: '{raw}'")),
        _ => Ok(None),
    }
}

// ============================================================================
// 1. PRTouch v3 Load-Cell Probing, Nozzle Scrub & K2MeshGuard
// ============================================================================

/// Verbatim K2 MCU `prtouch_v3` command and response format strings (verified against
/// live harvested `gd32f303xe` / `gd32f303xb` dictionaries, preserving `resault_*` [sic]).
pub mod prtouch_proto {
    pub const CMD_CONFIG_PRES: &str =
        "config_prtouch_pres oid=%c idx=%c swp_pin=%u clk_pin=%u sdo_pin=%u";
    pub const CMD_START_PRES: &str =
        "start_prtouch_pres oid=%c cfg_regs=%c acq_tick=%u ned_tftr=%c ned_hftr=%c ned_lftr=%u min_hold=%i max_hold=%i add_hold=%i lmt_dead=%u";
    pub const CMD_STOP_PRES: &str = "stop_prtouch_pres oid=%c sta_swap=%c";
    pub const CMD_READ_PRES: &str = "read_prtouch_pres oid=%c is_src=%c ch=%c idx=%c len=%c";

    pub const CMD_CONFIG_STEP: &str =
        "config_prtouch_step oid=%c oid_xstp=%u oid_ystp=%u oid_zstp=%u swp_pin=%u";
    pub const CMD_START_STEP: &str = "start_prtouch_step oid=%c aqc_tick=%u";
    pub const CMD_STOP_STEP: &str = "stop_prtouch_step oid=%c";
    pub const CMD_READ_STEP: &str = "read_prtouch_step oid=%c idx=%c len=%c";
    pub const CMD_CONT_STEP: &str = "cont_prtouch_step oid=%c";

    pub const CMD_CONFIG_APAX: &str = "config_prtouch_apax oid=%c oid_estp=%c";
    pub const CMD_START_APAX: &str = "start_prtouch_apax oid=%c cfg_regs=%c acq_tick=%u";
    pub const CMD_STOP_APAX: &str = "stop_prtouch_apax oid=%c";

    pub const RESP_ACK: &str = "ack_prtouch oid=%c err=%c expar0=%u expar1=%u";
    pub const RESP_PRES: &str =
        "resault_prtouch_pres oid=%c tri_chxs=%c buf_len=%c ch=%c idx=%c len=%c ticks=%.*s datas=%.*s";
    pub const RESP_STEP: &str =
        "resault_prtouch_step oid=%c buf_len=%c idx=%c len=%c ticks=%.*s datas=%.*s";
    pub const RESP_STEP_CNT: &str = "resault_prtouch_step_cnt oid=%c cnt_x=%i cnt_y=%i cnt_z=%i";
    pub const RESP_APAX: &str =
        "resault_prtouch_apax oid=%c ch=%c len=%c ticks=%.*s datas=%.*s espds=%.*s";

    /// Stock HX711 + step-capture sample period (`1 / 1280 Hz = 0.78125 ms`).
    pub const ACQ_PERIOD_SEC: f64 = 0.000_781_25;
    /// Nozzle MCU circular pressure buffer capacity (`64` samples = `50 ms`).
    pub const PRES_BUF_LEN: usize = 64;
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct PrtouchAck {
    pub oid: u8,
    pub err: u8,
    pub expar0: u32,
    pub expar1: u32,
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct PrtouchPresPacket {
    pub oid: u8,
    pub tri_chxs: u8,
    pub buf_len: u8,
    pub ch: u8,
    pub idx: u8,
    pub len: u8,
    pub ticks: Vec<u8>,
    pub datas: Vec<u8>,
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct PrtouchStepPacket {
    pub oid: u8,
    pub buf_len: u8,
    pub idx: u8,
    pub len: u8,
    pub ticks: Vec<u8>,
    pub datas: Vec<u8>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct PrtouchStepSnapshot {
    pub tick: u32,
    pub step: i32,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DecodedPresWindow {
    pub tri_chxs: u8,
    pub buf_len: u8,
    pub ticks: Vec<u32>,
    pub values: Vec<i64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum TriggerVerdict {
    None,
    OutMaxHold,
    FitAllRules,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StartPresParams {
    pub oid: u8,
    pub cfg_regs: u8,
    pub acq_tick: u32,
    pub ned_tftr: u8,
    pub ned_hftr: u8,
    pub ned_lftr: u32,
    pub min_hold: i32,
    pub max_hold: i32,
    pub add_hold: i32,
    pub lmt_dead: u32,
}

/// Decoupled hardware / MCU interface for PRTouch v3 probing, scrub, and baseline reads.
pub trait PrtouchBackend {
    fn pres_clock_freq(&self) -> f64 {
        120_000_000.0
    }
    fn step_clock_freq(&self) -> f64 {
        120_000_000.0
    }
    fn start_prtouch_step(&mut self, oid: u8, acq_tick: u32) -> Result<PrtouchAck, String>;
    fn stop_prtouch_step(&mut self, oid: u8) -> Result<(), String>;
    fn read_prtouch_step(
        &mut self,
        oid: u8,
        idx: u8,
        len: u8,
    ) -> Result<PrtouchStepPacket, String>;
    fn cont_prtouch_step(&mut self, oid: u8) -> Result<(), String> {
        let _ = oid;
        Ok(())
    }
    fn start_prtouch_pres(&mut self, params: StartPresParams) -> Result<PrtouchAck, String>;
    fn stop_prtouch_pres(&mut self, oid: u8, sta_swap: u8) -> Result<(), String>;
    fn read_prtouch_pres(
        &mut self,
        oid: u8,
        is_src: u8,
        ch: u8,
        idx: u8,
        len: u8,
    ) -> Result<PrtouchPresPacket, String>;
    /// Whether the `PA15 -> !PC7` contact line is currently asserted.
    fn swap_pin_triggered(&mut self) -> Result<bool, String>;
    fn pause_seconds(&mut self, seconds: f64);
    fn get_position(&self) -> [f64; 3];
    fn set_z_position(&mut self, new_z: f64, mark_homed: bool);
    fn clear_z_homing_state(&mut self);
    fn manual_move(&mut self, target: [Option<f64>; 3], speed: f64) -> Result<(), String>;
    /// Execute one hardware-armed Z probing move (`trsync` on `!PC7`), returning `Ok(Some(z))`
    /// on contact edge or `Ok(None)` if full movement completed without trigger.
    fn run_trsync_probing_z(&mut self, target_z: f64, speed: f64) -> Result<Option<f64>, String>;
    fn extruder_temp(&self) -> f64 {
        140.0
    }
    fn homed_axes(&self) -> &str {
        "xyz"
    }
    fn set_fan_cap(&mut self, _cap: Option<f64>) {}
}

/// Decode a delta-zipped `resault_prtouch_pres` packet directly via `k2prtouch::zip`.
pub fn decode_pres_packet(pkt: &PrtouchPresPacket) -> Result<DecodedPresWindow, String> {
    let cap = (pkt.len as usize).max(prtouch_proto::PRES_BUF_LEN) + 4;
    let mut raw_vals = vec![0i64; cap];
    let mut raw_ticks = vec![0i64; cap];

    let n_vals = if pkt.datas.is_empty() {
        0
    } else {
        let rc = prt_zip::unzip_data_slice(&pkt.datas, true, &mut raw_vals);
        if rc < 0 {
            return Err(format!("PRTouch datas unzip failed (code {rc})"));
        }
        rc as usize
    };
    let n_ticks = if pkt.ticks.is_empty() {
        0
    } else {
        let rc = prt_zip::unzip_data_slice(&pkt.ticks, false, &mut raw_ticks);
        if rc < 0 {
            return Err(format!("PRTouch ticks unzip failed (code {rc})"));
        }
        rc as usize
    };
    let n = if n_ticks > 0 && n_vals > 0 {
        n_vals.min(n_ticks)
    } else {
        n_vals
    };
    let ticks = if n_ticks > 0 {
        raw_ticks[..n]
            .iter()
            .map(|&t| (t as u64 & 0xffff_ffff) as u32)
            .collect()
    } else {
        vec![0u32; n]
    };
    let values = raw_vals[..n].to_vec();
    Ok(DecodedPresWindow {
        tri_chxs: pkt.tri_chxs,
        buf_len: pkt.buf_len,
        ticks,
        values,
    })
}

/// Decode raw little-endian `step_buf` (`uint32_t` ticks + `int32_t` Z step counts)
/// from `resault_prtouch_step`.
pub fn decode_step_packet(pkt: &PrtouchStepPacket) -> Vec<PrtouchStepSnapshot> {
    let n = (pkt.ticks.len() / 4).min(pkt.datas.len() / 4);
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let off = i * 4;
        let tick = u32::from_le_bytes([
            pkt.ticks[off],
            pkt.ticks[off + 1],
            pkt.ticks[off + 2],
            pkt.ticks[off + 3],
        ]);
        let step = i32::from_le_bytes([
            pkt.datas[off],
            pkt.datas[off + 1],
            pkt.datas[off + 2],
            pkt.datas[off + 3],
        ]);
        out.push(PrtouchStepSnapshot { tick, step });
    }
    out
}

/// Run `k2prtouch::filter::apply_filter_chain` (high-pass IIR + low-pass IIR + triplet min)
/// directly in-process over up to 4 HX711 channels.
pub fn filter_pressure_channels(
    channels: &[&[f64]],
    hft_hz: Option<f64>,
    lft_k1: f64,
    cut_len: usize,
) -> Result<(Vec<f64>, Vec<Vec<f64>>), String> {
    if channels.is_empty() || channels.len() > 4 {
        return Err(format!(
            "PRTouch filter expects 1..=4 channels, got {}",
            channels.len()
        ));
    }
    let ch_lens: Vec<usize> = channels.iter().map(|c| c.len()).collect();
    let total_in: usize = ch_lens.iter().sum();
    let mut flat_in = Vec::with_capacity(total_in);
    for ch in channels {
        flat_in.extend_from_slice(ch);
    }
    let max_ch = ch_lens.iter().copied().max().unwrap_or(0);
    let mut out_vals = vec![0.0f64; max_ch.max(cut_len) + 4];
    let mut out_len = 0usize;
    let mut flat_tmp = vec![0.0f64; total_in + 16];
    let mut tmp_lens = [0usize; 4];

    let rc = prt_filter::apply_filter_chain(
        channels.len(),
        &flat_in,
        &ch_lens,
        hft_hz,
        lft_k1,
        cut_len,
        &mut out_vals,
        &mut out_len,
        &mut flat_tmp,
        &mut tmp_lens,
    );
    if rc != 0 {
        return Err(format!("k2prtouch filter failed (rc={rc})"));
    }
    out_vals.truncate(out_len);
    let mut per_channel = Vec::with_capacity(channels.len());
    let mut offset = 0usize;
    for &len in &tmp_lens[..channels.len()] {
        per_channel.push(flat_tmp[offset..offset + len].to_vec());
        offset += len;
    }
    Ok((out_vals, per_channel))
}

/// Run the 9-rule PRTouch contact-detection cascade directly via `k2prtouch::pres`.
pub fn evaluate_contact_trigger(
    fit_vals: &[f64],
    pi_count: usize,
    lft_k1_oft: f64,
    min_hold: f64,
    max_hold: f64,
) -> Result<TriggerVerdict, String> {
    match prt_pres::check_trigger_slice(fit_vals, pi_count, lft_k1_oft, min_hold, max_hold) {
        0 => Ok(TriggerVerdict::None),
        1 => Ok(TriggerVerdict::OutMaxHold),
        2 => Ok(TriggerVerdict::FitAllRules),
        rc => Err(format!("degenerate PRTouch trigger parameters (rc={rc})")),
    }
}

/// Schmitt-trigger contact hold counter (`endstop._contact_hysteresis_hold`).
#[inline]
pub fn contact_hysteresis_hold(
    filtered_abs: f64,
    entry_threshold: f64,
    release_threshold: f64,
    previous_hold: u32,
) -> u32 {
    let active_threshold = if previous_hold == 0 {
        entry_threshold
    } else {
        release_threshold
    };
    if filtered_abs >= active_threshold {
        previous_hold + 1
    } else {
        0
    }
}

/// Interpolate the exact Z height (in mm) at `contact_tick` from `step_buf` snapshots
/// (`step_dist_mm` = mm per Z microstep, `z_origin_mm` = Z coordinate at `step == 0`).
pub fn interpolate_contact_z(
    snapshots: &[PrtouchStepSnapshot],
    contact_tick: u32,
    step_dist_mm: f64,
    z_origin_mm: f64,
) -> Option<f64> {
    if snapshots.is_empty() {
        return None;
    }
    if snapshots.len() == 1 {
        return Some(z_origin_mm + (snapshots[0].step as f64) * step_dist_mm);
    }
    let first = snapshots[0];
    let last = snapshots[snapshots.len() - 1];
    let dt_total = last.tick.wrapping_sub(first.tick) as f64;
    if dt_total <= 0.0 {
        return Some(z_origin_mm + (last.step as f64) * step_dist_mm);
    }
    let dt = (contact_tick.wrapping_sub(first.tick) as i32) as f64;
    let frac = (dt / dt_total).clamp(0.0, 1.0);
    let interp_steps = (first.step as f64) + frac * ((last.step - first.step) as f64);
    Some(z_origin_mm + interp_steps * step_dist_mm)
}

// ---- Multi-tap selection (`tap_select.py`) ---------------------------------

#[inline]
pub fn sample_range(values: &[f64]) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    let lo = values.iter().copied().fold(f64::INFINITY, f64::min);
    let hi = values.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    hi - lo
}

/// Return the `size` values with the smallest spread (`max - min`), sorted ascending.
pub fn best_subset(values: &[f64], size: usize) -> Option<Vec<f64>> {
    if size < 1 || values.len() < size {
        return None;
    }
    let mut sorted = values.to_vec();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let mut best_start = 0usize;
    let mut best_span = f64::INFINITY;
    for i in 0..=(sorted.len() - size) {
        let span = sorted[i + size - 1] - sorted[i];
        if span < best_span {
            best_span = span;
            best_start = i;
        }
    }
    Some(sorted[best_start..best_start + size].to_vec())
}

#[derive(Debug, Clone)]
pub struct TapSelectOutcome {
    pub median_z: f64,
    pub collected: Vec<f64>,
    pub best: Vec<f64>,
}

/// Tap until `samples` values inside the trailing `samples + allowed_noisy` window
/// agree within `tolerance`, or error after `max_touches` taps (`tap_select.collect_taps`).
pub fn collect_taps<FTap, FBetween>(
    mut tap: FTap,
    samples: usize,
    tolerance: f64,
    max_touches: usize,
    allowed_noisy: usize,
    mut between: FBetween,
) -> Result<TapSelectOutcome, String>
where
    FTap: FnMut(&[f64]) -> Result<f64, String>,
    FBetween: FnMut() -> Result<(), String>,
{
    if samples < 1 {
        return Err("tap samples must be at least 1".into());
    }
    if tolerance < 0.0 {
        return Err("tap tolerance must not be negative".into());
    }
    if max_touches < samples {
        return Err("tap max_touches must be at least samples".into());
    }
    let window_size = samples + allowed_noisy;
    let mut collected = Vec::with_capacity(max_touches);
    let mut last_best: Option<Vec<f64>> = None;

    for attempt in 1..=max_touches {
        let z = tap(&collected)?;
        collected.push(z);
        let win_start = collected.len().saturating_sub(window_size);
        let window = &collected[win_start..];
        last_best = best_subset(window, samples);
        if let Some(ref b) = last_best {
            if sample_range(b) <= tolerance {
                return Ok(TapSelectOutcome {
                    median_z: median_f64(b),
                    collected,
                    best: b.clone(),
                });
            }
        }
        if attempt < max_touches {
            between()?;
        }
    }

    let best = last_best
        .or_else(|| best_subset(&collected, samples.min(collected.len())))
        .unwrap_or_default();
    let list_str = collected
        .iter()
        .map(|z| format!("{z:.6}"))
        .collect::<Vec<_>>()
        .join(", ");
    Err(format!(
        "PRTouch could not find {} taps within {:.4}mm after {} touches (tightest {} spread {:.4}mm): {}",
        samples,
        tolerance,
        collected.len(),
        best.len(),
        sample_range(&best),
        list_str
    ))
}

/// First-layer hot-nozzle Z compensation (`tap_select.hot_z_comp`).
#[inline]
pub fn hot_z_comp(base_comp: f64, rate_mm_c: f64, print_temp: f64, ref_temp: f64) -> f64 {
    base_comp - rate_mm_c * (print_temp - ref_temp)
}

// ---- Strip-detecting nozzle scrub (`scrub.py`) -----------------------------

pub const SCRUB_MIN_HOLD_LIMITS: (i32, i32) = (100, 50_000);
pub const SCRUB_MAX_HOLD_LIMITS: (i32, i32) = (100, 100_000);
pub const SCRUB_LINE_MAX_SPREAD: f64 = 0.5;

pub fn scaled_holds(
    min_hold: i32,
    max_hold: i32,
    add_hold: i32,
    ratio: f64,
) -> Result<(i32, i32, i32), String> {
    if !(ratio > 0.0) {
        return Err("hold ratio must be above 0".into());
    }
    if (ratio - 1.0).abs() < 1e-12 {
        return Ok((min_hold, max_hold, add_hold));
    }
    let s_min = ((min_hold as f64 * ratio).round() as i32)
        .clamp(SCRUB_MIN_HOLD_LIMITS.0, SCRUB_MIN_HOLD_LIMITS.1);
    let s_max = ((max_hold as f64 * ratio).round() as i32)
        .clamp(SCRUB_MAX_HOLD_LIMITS.0, SCRUB_MAX_HOLD_LIMITS.1)
        .max(s_min);
    Ok((s_min, s_max, add_hold))
}

pub fn scrub_deflection(normal_zs: &[f64], firm_zs: &[f64]) -> Result<f64, String> {
    if normal_zs.is_empty() || normal_zs.len() != firm_zs.len() {
        return Err("need matching, non-empty normal and firm taps".into());
    }
    let diffs: Vec<f64> = normal_zs
        .iter()
        .zip(firm_zs.iter())
        .map(|(n, f)| (n - f).abs())
        .collect();
    Ok(round_n(median_f64(&diffs), 6))
}

#[inline]
pub fn scrub_choose_depth(
    defl: f64,
    threshold: f64,
    tab_depth: f64,
    no_tab_depth: f64,
) -> (bool, f64) {
    let tab = defl > threshold;
    (tab, if tab { tab_depth } else { no_tab_depth })
}

pub fn scrub_check_ends(z_start: f64, z_end: f64, max_spread: f64) -> Result<(), String> {
    if (z_end - z_start).abs() > max_spread {
        return Err(format!(
            "scrub endpoints differ by more than {:.3} mm ({:.4} and {:.4})",
            max_spread, z_start, z_end
        ));
    }
    Ok(())
}

pub fn scrub_check_centre(
    z_start: f64,
    z_centre: f64,
    z_end: f64,
    max_spread: f64,
) -> Result<(), String> {
    if (z_centre - 0.5 * (z_start + z_end)).abs() > max_spread {
        return Err(format!(
            "scrub centre contact {:.4} is more than {:.3} mm from the ends ({:.4} and {:.4})",
            z_centre, max_spread, z_start, z_end
        ));
    }
    Ok(())
}

/// Slope-following scrub waypoints: `start -> centre -> end -> centre -> start`.
pub fn scrub_round_trip(
    start: (f64, f64),
    end: (f64, f64),
    z_start: f64,
    z_centre: f64,
    z_end: f64,
    depth: f64,
) -> [[f64; 3]; 5] {
    let centre = (0.5 * (start.0 + end.0), 0.5 * (start.1 + end.1));
    let a = [start.0, start.1, z_start - depth];
    let c = [centre.0, centre.1, z_centre - depth];
    let b = [end.0, end.1, z_end - depth];
    [a, c, b, c, a]
}

#[inline]
pub fn scrub_clear_z(z_start: f64, z_centre: f64, z_end: f64, retract: f64) -> f64 {
    z_start.max(z_centre).max(z_end) + retract
}

pub fn scrub_run_passes<FPass, FMeasure>(
    mut scrub_pass: FPass,
    mut measure_ends: FMeasure,
    mut z_start: f64,
    mut z_centre: f64,
    mut z_end: f64,
    max_passes: usize,
    shorten_done: f64,
) -> Result<(usize, f64, f64, f64, f64), String>
where
    FPass: FnMut(f64, f64, f64) -> Result<(), String>,
    FMeasure: FnMut() -> Result<(f64, f64), String>,
{
    if max_passes < 1 {
        return Err("max_passes must be at least 1".into());
    }
    let centre_offset = z_centre - 0.5 * (z_start + z_end);
    let mut passes = 0usize;
    let mut shortened = 0.0f64;
    for p in 1..=max_passes {
        passes = p;
        scrub_pass(z_start, z_centre, z_end)?;
        let (next_start, next_end) = measure_ends()?;
        shortened = 0.5 * (z_start + z_end) - 0.5 * (next_start + next_end);
        z_start = next_start;
        z_end = next_end;
        z_centre = 0.5 * (z_start + z_end) + centre_offset;
        if shortened < shorten_done {
            break;
        }
    }
    Ok((passes, shortened, z_start, z_centre, z_end))
}

// ---- K2MeshGuard & BED_MESH_CHECK (`k2_mesh_guard.py`, `hark_mesh_check.py`)

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MeshPointResult {
    pub x: f64,
    pub y: f64,
    pub bed_z: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MeshOutlier {
    pub index: usize,
    pub x: f64,
    pub y: f64,
    pub old_z: f64,
    pub predicted_z: f64,
    pub residual: f64,
}

#[inline]
fn coord_key_i64(v: f64) -> i64 {
    (v * 10_000.0).round() as i64
}

/// Identify mesh points whose `bed_z` differs from their orthogonal-neighbour median
/// by more than `threshold` (`k2_mesh_guard.find_spatial_outliers`).
pub fn find_spatial_outliers(
    base_points: &[(f64, f64)],
    positions: &[MeshPointResult],
    threshold: f64,
) -> Vec<MeshOutlier> {
    if base_points.len() != positions.len() {
        return Vec::new();
    }
    let mut xs_set = BTreeSet::new();
    let mut ys_set = BTreeSet::new();
    for &(x, y) in base_points {
        xs_set.insert(coord_key_i64(x));
        ys_set.insert(coord_key_i64(y));
    }
    let xs: Vec<i64> = xs_set.into_iter().collect();
    let ys: Vec<i64> = ys_set.into_iter().collect();
    let x_lookup: BTreeMap<i64, usize> = xs.iter().enumerate().map(|(i, &k)| (k, i)).collect();
    let y_lookup: BTreeMap<i64, usize> = ys.iter().enumerate().map(|(i, &k)| (k, i)).collect();
    let mut point_lookup: BTreeMap<(i64, i64), usize> = BTreeMap::new();
    for (idx, &(x, y)) in base_points.iter().enumerate() {
        point_lookup.insert((coord_key_i64(x), coord_key_i64(y)), idx);
    }

    let mut outliers = Vec::new();
    for (idx, (&(px, py), res)) in base_points.iter().zip(positions.iter()).enumerate() {
        let xk = coord_key_i64(px);
        let yk = coord_key_i64(py);
        let xi = x_lookup[&xk] as isize;
        let yi = y_lookup[&yk] as isize;
        let mut neigh_zs = Vec::with_capacity(4);
        for (nxi, nyi) in [(xi - 1, yi), (xi + 1, yi), (xi, yi - 1), (xi, yi + 1)] {
            if nxi < 0 || nyi < 0 || (nxi as usize) >= xs.len() || (nyi as usize) >= ys.len() {
                continue;
            }
            if let Some(&n_idx) = point_lookup.get(&(xs[nxi as usize], ys[nyi as usize])) {
                neigh_zs.push(positions[n_idx].bed_z);
            }
        }
        if neigh_zs.len() < 2 {
            continue;
        }
        let predicted_z = median_f64(&neigh_zs);
        let residual = res.bed_z - predicted_z;
        if residual.abs() > threshold {
            outliers.push(MeshOutlier {
                index: idx,
                x: px,
                y: py,
                old_z: res.bed_z,
                predicted_z,
                residual,
            });
        }
    }
    outliers
}

/// Preserve true bed warpage while rejecting an isolated contaminated single tap
/// (`k2_mesh_guard.choose_confirmed_z`).
pub fn choose_confirmed_z(old_z: f64, repeat_zs: &[f64]) -> f64 {
    let mut all = Vec::with_capacity(1 + repeat_zs.len());
    all.push(old_z);
    all.extend_from_slice(repeat_zs);
    median_f64(&all)
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct K2MeshGuardConfig {
    pub enabled: bool,
    pub threshold: f64,
    pub repeat_count: usize,
    pub max_points: usize,
}

impl Default for K2MeshGuardConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            threshold: 0.08,
            repeat_count: 2,
            max_points: 6,
        }
    }
}

#[derive(Debug, Clone)]
pub struct K2MeshGuard {
    pub cfg: K2MeshGuardConfig,
}

impl K2MeshGuard {
    pub fn new(cfg: K2MeshGuardConfig) -> Self {
        Self { cfg }
    }

    /// Re-probe up to `max_points` worst abnormal points and replace isolated outliers
    /// with `choose_confirmed_z`, preserving any trailing relative-reference point.
    pub fn confirm_mesh_positions<FReprobe>(
        &self,
        base_points: &[(f64, f64)],
        positions: &[MeshPointResult],
        mut reprobe: FReprobe,
    ) -> Result<(Vec<MeshPointResult>, Vec<String>), String>
    where
        FReprobe: FnMut(f64, f64, usize) -> Result<Vec<f64>, String>,
    {
        if !self.cfg.enabled {
            return Ok((positions.to_vec(), Vec::new()));
        }
        let mut mesh_positions = positions.to_vec();
        let mut trailing = Vec::new();
        if mesh_positions.len() == base_points.len() + 1 {
            if let Some(last) = mesh_positions.pop() {
                trailing.push(last);
            }
        }
        if mesh_positions.len() != base_points.len() {
            return Ok((
                positions.to_vec(),
                vec![format!(
                    "PRTouch mesh guard: skipped (generated={} probed={})",
                    base_points.len(),
                    mesh_positions.len()
                )],
            ));
        }

        let mut outliers = find_spatial_outliers(base_points, &mesh_positions, self.cfg.threshold);
        let mut msgs = Vec::new();
        if outliers.is_empty() {
            msgs.push("PRTouch mesh guard: no abnormal points".to_string());
            mesh_positions.extend(trailing);
            return Ok((mesh_positions, msgs));
        }

        if outliers.len() > self.cfg.max_points {
            let total = outliers.len();
            outliers.sort_by(|a, b| b.residual.abs().total_cmp(&a.residual.abs()));
            outliers.truncate(self.cfg.max_points);
            msgs.push(format!(
                "PRTouch mesh guard: {} points differ from their neighbours by more than {:.3} mm, so the bed may be warped or dirty. Re-checking the worst {} and carrying on.",
                total,
                self.cfg.threshold,
                outliers.len()
            ));
        }

        msgs.push(format!(
            "PRTouch mesh guard: confirming {} abnormal point{}",
            outliers.len(),
            if outliers.len() == 1 { "" } else { "s" }
        ));

        for out in &outliers {
            let (bx, by) = base_points[out.index];
            let repeats = reprobe(bx, by, self.cfg.repeat_count)?;
            let final_z = choose_confirmed_z(out.old_z, &repeats);
            mesh_positions[out.index].bed_z = final_z;
            let rep_str = repeats
                .iter()
                .map(|z| format!("{z:.6}"))
                .collect::<Vec<_>>()
                .join(",");
            msgs.push(format!(
                "PRTouch mesh guard: X{:.2} Y{:.2} old={:.6} repeat={} final={:.6} residual={:+.6}",
                bx, by, out.old_z, rep_str, final_z, out.residual
            ));
        }

        mesh_positions.extend(trailing);
        Ok((mesh_positions, msgs))
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MeshHealthReport {
    pub ok: bool,
    pub points: usize,
    pub deviation: f64,
    pub slope: f64,
    pub slope_at: Option<((f64, f64), (f64, f64))>,
    pub summary: String,
}

/// Evaluate probed bed-mesh matrix against `MAX_DEVIATION` (mm) and `MAX_SLOPE` (mm/mm)
/// (`hark_mesh_check.py` `BED_MESH_CHECK`).
pub fn check_bed_mesh_matrix(
    matrix: &[Vec<f64>],
    min_xy: (f64, f64),
    max_xy: (f64, f64),
    max_deviation: Option<f64>,
    max_slope: Option<f64>,
) -> Result<MeshHealthReport, String> {
    let rows = matrix.len();
    let cols = matrix.first().map(|r| r.len()).unwrap_or(0);
    if rows == 0 || cols == 0 || matrix.iter().any(|r| r.len() != cols) {
        return Err("The loaded mesh has no points".into());
    }
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for row in matrix {
        for &z in row {
            lo = lo.min(z);
            hi = hi.max(z);
        }
    }
    let deviation = hi - lo;
    let x_step = if cols > 1 {
        (max_xy.0 - min_xy.0) / ((cols - 1) as f64)
    } else {
        0.0
    };
    let y_step = if rows > 1 {
        (max_xy.1 - min_xy.1) / ((rows - 1) as f64)
    } else {
        0.0
    };

    let mut steepest = 0.0f64;
    let mut slope_at: Option<((f64, f64), (f64, f64))> = None;
    if x_step > 0.0 {
        for r in 0..rows {
            for c in 0..(cols - 1) {
                let s = (matrix[r][c + 1] - matrix[r][c]).abs() / x_step;
                if s > steepest {
                    steepest = s;
                    let y = min_xy.1 + (r as f64) * y_step;
                    slope_at = Some((
                        (min_xy.0 + (c as f64) * x_step, y),
                        (min_xy.0 + ((c + 1) as f64) * x_step, y),
                    ));
                }
            }
        }
    }
    if y_step > 0.0 {
        for r in 0..(rows - 1) {
            for c in 0..cols {
                let s = (matrix[r + 1][c] - matrix[r][c]).abs() / y_step;
                if s > steepest {
                    steepest = s;
                    let x = min_xy.0 + (c as f64) * x_step;
                    slope_at = Some((
                        (x, min_xy.1 + (r as f64) * y_step),
                        (x, min_xy.1 + ((r + 1) as f64) * y_step),
                    ));
                }
            }
        }
    }

    let mut summary_parts = Vec::new();
    if let Some(md) = max_deviation {
        if deviation > md {
            summary_parts.push(format!("deviation {deviation:.3}mm (max {md:.3})"));
        }
    }
    if let Some(ms) = max_slope {
        if steepest > ms {
            let where_str = match slope_at {
                Some(((x1, y1), (x2, y2))) => {
                    format!(" between X{x1:.0} Y{y1:.0} and X{x2:.0} Y{y2:.0}")
                }
                None => String::new(),
            };
            summary_parts.push(format!("slope {steepest:.4} mm/mm (max {ms:.4}){where_str}"));
        }
    }

    Ok(MeshHealthReport {
        ok: summary_parts.is_empty(),
        points: rows * cols,
        deviation,
        slope: steepest,
        slope_at,
        summary: summary_parts.join(", "),
    })
}

// ---- PRTouch Mainline Driver (`prtouch_mainline.py` + `endstop.py`) --------

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PrtouchConfig {
    pub pres_oid: u8,
    pub step_oid: u8,
    pub cfg_regs: u8,
    pub pi_count: usize,
    pub min_hold: i32,
    pub max_hold: i32,
    pub add_hold: i32,
    pub ned_tftr: u8,
    pub ned_hftr: u8,
    pub ned_lftr: u32,
    pub pres_dead_samples: u32,
    pub hft_hz: f64,
    pub lft_k1: f64,
    pub lft_k1_oft: f64,
    pub pres_arm_checks: bool,
    pub pres_release_timeout: f64,
    pub probe_fail_dump: bool,
    pub prth_min_fans: f64,
    pub probe_speed: f64,
    pub lift_speed: f64,
    pub sample_retract_dist: f64,
    pub home_samples: usize,
    pub home_start_z: f64,
    pub home_tolerance: f64,
    pub home_settle_time: f64,
    pub home_followup_guard: f64,
    pub home_max_touches: usize,
    pub home_allowed_noisy: usize,
    pub probe_settle_time: f64,
    pub probe_arm_below_z: f64,
    pub probe_minimum_z: f64,
    pub probe_tap_samples: usize,
    pub probe_tap_tolerance: f64,
    pub probe_tap_max_touches: usize,
    pub probe_tap_allowed_noisy: usize,
    pub probe_plane_check: bool,
    pub probe_plane_retries: usize,
    pub no_trigger_retries: usize,
    pub no_trigger_retry_max_distance: f64,
    pub scrub_x_start: f64,
    pub scrub_x_end: f64,
    pub scrub_y_min: f64,
    pub scrub_y_max: f64,
    pub scrub_detect_hold_ratio: f64,
    pub scrub_detect_deflection: f64,
    pub scrub_tab_depth: f64,
    pub scrub_no_tab_depth: f64,
    pub scrub_speed: f64,
    pub scrub_max_passes: usize,
    pub scrub_shorten_done: f64,
    pub scrub_start_z: f64,
    pub scrub_travel_speed: f64,
    pub scrub_min_temp: f64,
    pub scrub_z_max: f64,
}

impl Default for PrtouchConfig {
    fn default() -> Self {
        Self {
            pres_oid: 1,
            step_oid: 2,
            cfg_regs: 60,
            pi_count: 32,
            min_hold: 3000,
            max_hold: 50_000,
            add_hold: 0,
            ned_tftr: 5,
            ned_hftr: 1,
            ned_lftr: 800,
            pres_dead_samples: 128,
            hft_hz: 5.0,
            lft_k1: 0.8,
            lft_k1_oft: 0.8,
            pres_arm_checks: true,
            pres_release_timeout: 0.25,
            probe_fail_dump: true,
            prth_min_fans: 0.5,
            probe_speed: 2.0,
            lift_speed: 5.0,
            sample_retract_dist: 1.5,
            home_samples: 3,
            home_start_z: 2.0,
            home_tolerance: 0.1,
            home_settle_time: 0.5,
            home_followup_guard: 0.5,
            home_max_touches: 0,
            home_allowed_noisy: 0,
            probe_settle_time: 0.75,
            probe_arm_below_z: 0.75,
            probe_minimum_z: -0.60,
            probe_tap_samples: 1,
            probe_tap_tolerance: 0.1,
            probe_tap_max_touches: 0,
            probe_tap_allowed_noisy: 0,
            probe_plane_check: true,
            probe_plane_retries: 1,
            no_trigger_retries: 1,
            no_trigger_retry_max_distance: 2.0,
            scrub_x_start: 173.0,
            scrub_x_end: 223.0,
            scrub_y_min: 353.0,
            scrub_y_max: 356.0,
            scrub_detect_hold_ratio: 1.5,
            scrub_detect_deflection: 0.035,
            scrub_tab_depth: 0.15,
            scrub_no_tab_depth: 0.05,
            scrub_speed: 10.0,
            scrub_max_passes: 3,
            scrub_shorten_done: 0.01,
            scrub_start_z: 5.0,
            scrub_travel_speed: 100.0,
            scrub_min_temp: 130.0,
            scrub_z_max: 350.0,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ScrubStatus {
    pub state: String,
    pub y: f64,
    pub tab: Option<bool>,
    pub deflection: Option<f64>,
    pub depth: Option<f64>,
    pub passes: Option<usize>,
    pub shorten: Option<f64>,
    pub clean: Option<bool>,
    pub error: Option<String>,
}

impl Default for ScrubStatus {
    fn default() -> Self {
        Self {
            state: "none".into(),
            y: 0.0,
            tab: None,
            deflection: None,
            depth: None,
            passes: None,
            shorten: None,
            clean: None,
            error: None,
        }
    }
}

#[derive(Debug, Clone)]
pub struct PrtouchDriver {
    pub cfg: PrtouchConfig,
    pub mesh_guard: K2MeshGuard,
    pub hold_ratio: f64,
    pub probe_active: bool,
    pub last_no_trigger: bool,
    pub last_cleanup_ok: bool,
    pub contact_plane_valid: bool,
    pub last_z_result: Option<f64>,
    pub last_scrub: ScrubStatus,
    pub last_dump_summary: Option<String>,
}

impl PrtouchDriver {
    pub fn new(cfg: PrtouchConfig, mesh_guard_cfg: K2MeshGuardConfig) -> Self {
        Self {
            cfg,
            mesh_guard: K2MeshGuard::new(mesh_guard_cfg),
            hold_ratio: 1.0,
            probe_active: false,
            last_no_trigger: false,
            last_cleanup_ok: false,
            contact_plane_valid: false,
            last_z_result: None,
            last_scrub: ScrubStatus::default(),
            last_dump_summary: None,
        }
    }

    pub fn get_status(&self) -> JsonValue {
        json!({
            "last_z_result": self.last_z_result.unwrap_or(0.0),
            "contact_plane_valid": self.contact_plane_valid,
            "last_scrub": self.last_scrub,
        })
    }

    fn check_ack(&self, label: &str, ack: PrtouchAck) -> Result<(), String> {
        if self.cfg.pres_arm_checks && ack.err != 0 {
            return Err(format!(
                "K2-PRTouch: {} refused by the MCU (ack err={} expar0={} expar1={}); not probing",
                label, ack.err, ack.expar0, ack.expar1
            ));
        }
        Ok(())
    }

    /// Arm step capture + HX711 pressure streaming with fail-closed `ack_prtouch` and
    /// `PA15 -> !PC7` pre-trigger checks (`endstop.probe_prepare`).
    pub fn probe_prepare(&mut self, backend: &mut dyn PrtouchBackend) -> Result<(), String> {
        if self.probe_active {
            return Err("K2-PRTouch pressure session already active".into());
        }
        self.last_no_trigger = false;
        self.last_cleanup_ok = false;

        if self.cfg.prth_min_fans > 0.0 && self.cfg.prth_min_fans < 1.0 {
            backend.set_fan_cap(Some(self.cfg.prth_min_fans));
        }
        let (min_hold, max_hold, add_hold) = scaled_holds(
            self.cfg.min_hold,
            self.cfg.max_hold,
            self.cfg.add_hold,
            self.hold_ratio,
        )?;
        let step_acq = (backend.step_clock_freq() * prtouch_proto::ACQ_PERIOD_SEC) as u32;
        let pres_acq = (backend.pres_clock_freq() * prtouch_proto::ACQ_PERIOD_SEC) as u32;

        let step_ack = backend.start_prtouch_step(self.cfg.step_oid, step_acq)?;
        if let Err(e) = self.check_ack("start_prtouch_step", step_ack) {
            let _ = backend.stop_prtouch_step(self.cfg.step_oid);
            backend.set_fan_cap(None);
            return Err(e);
        }

        let pres_res = backend.start_prtouch_pres(StartPresParams {
            oid: self.cfg.pres_oid,
            cfg_regs: self.cfg.cfg_regs,
            acq_tick: pres_acq,
            ned_tftr: self.cfg.ned_tftr,
            ned_hftr: self.cfg.ned_hftr,
            ned_lftr: self.cfg.ned_lftr,
            min_hold,
            max_hold,
            add_hold,
            lmt_dead: self.cfg.pres_dead_samples,
        });
        match pres_res {
            Ok(ack) => {
                if let Err(e) = self.check_ack("start_prtouch_pres", ack) {
                    let _ = backend.stop_prtouch_pres(self.cfg.pres_oid, 1);
                    let _ = backend.stop_prtouch_step(self.cfg.step_oid);
                    backend.set_fan_cap(None);
                    return Err(e);
                }
            }
            Err(e) => {
                let _ = backend.stop_prtouch_pres(self.cfg.pres_oid, 1);
                let _ = backend.stop_prtouch_step(self.cfg.step_oid);
                backend.set_fan_cap(None);
                return Err(e);
            }
        }

        self.probe_active = true;
        let warmup = ((self.cfg.pres_dead_samples + 8) as f64) * prtouch_proto::ACQ_PERIOD_SEC;
        backend.pause_seconds(warmup);

        if self.cfg.pres_arm_checks && backend.swap_pin_triggered()? {
            self.probe_finish(backend);
            return Err(
                "K2-PRTouch: contact line PA15->PC7 is already triggered after arming, before any movement; refusing to probe. Lift the nozzle clear of the bed, clean it, and retry."
                    .into(),
            );
        }
        Ok(())
    }

    /// Disarm pressure streaming (`sta_swap=1` to release `PA15 -> !PC7`) and step capture.
    pub fn probe_finish(&mut self, backend: &mut dyn PrtouchBackend) {
        if !self.probe_active {
            return;
        }
        let _ = backend.stop_prtouch_pres(self.cfg.pres_oid, 1);
        let _ = backend.stop_prtouch_step(self.cfg.step_oid);
        self.probe_active = false;
        backend.set_fan_cap(None);
        self.last_cleanup_ok = true;

        if !self.cfg.pres_arm_checks {
            return;
        }
        let mut waited = 0.0f64;
        while waited < self.cfg.pres_release_timeout {
            match backend.swap_pin_triggered() {
                Ok(false) => return,
                Ok(true) => {
                    backend.pause_seconds(0.005);
                    waited += 0.005;
                }
                Err(_) => {
                    self.last_cleanup_ok = false;
                    return;
                }
            }
        }
        if backend.swap_pin_triggered().unwrap_or(true) {
            self.last_cleanup_ok = false;
        }
    }

    /// Read and decode the full 64-sample HX711 circular buffer while streaming.
    pub fn read_pressure_window(
        &self,
        backend: &mut dyn PrtouchBackend,
        is_src: u8,
        ch: u8,
    ) -> Result<DecodedPresWindow, String> {
        let mut idx = 0usize;
        let mut tri_chxs = 0u8;
        let mut buf_len = 0u8;
        let mut all_ticks = Vec::with_capacity(prtouch_proto::PRES_BUF_LEN);
        let mut all_vals = Vec::with_capacity(prtouch_proto::PRES_BUF_LEN);

        for _page in 0..16 {
            if idx >= prtouch_proto::PRES_BUF_LEN {
                break;
            }
            let rem = (prtouch_proto::PRES_BUF_LEN - idx) as u8;
            let pkt = backend.read_prtouch_pres(self.cfg.pres_oid, is_src, ch, idx as u8, rem)?;
            if idx == 0 {
                tri_chxs = pkt.tri_chxs;
                buf_len = pkt.buf_len;
            }
            if pkt.len == 0 {
                break;
            }
            let dec = decode_pres_packet(&pkt)?;
            all_ticks.extend_from_slice(&dec.ticks);
            all_vals.extend_from_slice(&dec.values);
            idx += pkt.len as usize;
        }

        Ok(DecodedPresWindow {
            tri_chxs,
            buf_len,
            ticks: all_ticks,
            values: all_vals,
        })
    }

    /// Host-side contact solve over a decoded HX711 window + step-capture buffer:
    /// runs `k2prtouch::filter` + `k2prtouch::pres` 9-rule cascade and interpolates
    /// contact Z from `step_buf`.
    pub fn solve_host_contact_tap(
        &self,
        pres_win: &DecodedPresWindow,
        step_snaps: &[PrtouchStepSnapshot],
        step_dist_mm: f64,
        z_origin_mm: f64,
    ) -> Result<Option<(TriggerVerdict, f64)>, String> {
        if pres_win.values.is_empty() {
            return Ok(None);
        }
        let raw_f64: Vec<f64> = pres_win.values.iter().map(|&v| v as f64).collect();
        let (fit_vals, _) = filter_pressure_channels(
            &[&raw_f64],
            Some(self.cfg.hft_hz),
            self.cfg.lft_k1,
            self.cfg.pi_count,
        )?;
        let (min_hold, max_hold, _) = scaled_holds(
            self.cfg.min_hold,
            self.cfg.max_hold,
            self.cfg.add_hold,
            self.hold_ratio,
        )?;
        let verdict = evaluate_contact_trigger(
            &fit_vals,
            self.cfg.pi_count,
            self.cfg.lft_k1_oft,
            min_hold as f64,
            max_hold as f64,
        )?;
        if verdict == TriggerVerdict::None {
            return Ok(None);
        }
        let contact_tick = pres_win.ticks.last().copied().unwrap_or(0);
        let z = interpolate_contact_z(step_snaps, contact_tick, step_dist_mm, z_origin_mm)
            .ok_or_else(|| "no step snapshots available to interpolate contact Z".to_string())?;
        Ok(Some((verdict, z)))
    }

    /// Execute one hardware-armed probing descent from `start_z` to `target_z` with
    /// optional no-trigger pressure dump and bounded retry (`prtouch_mainline.probing_move`).
    pub fn probing_move(
        &mut self,
        backend: &mut dyn PrtouchBackend,
        target_z: f64,
        speed: f64,
        start_z: f64,
    ) -> Result<f64, String> {
        let distance = (start_z - target_z).abs();
        let mut retry = 0usize;
        loop {
            self.probe_prepare(backend)?;
            let res = backend.run_trsync_probing_z(target_z, speed);
            match res {
                Ok(Some(trigger_z)) => {
                    self.probe_finish(backend);
                    return Ok(trigger_z);
                }
                Ok(None) => {
                    self.last_no_trigger = true;
                    if self.cfg.probe_fail_dump {
                        if let Ok(win) = self.read_pressure_window(backend, 0, 0) {
                            if let (Some(&lo), Some(&hi)) =
                                (win.values.iter().min(), win.values.iter().max())
                            {
                                self.last_dump_summary = Some(format!(
                                    "samples={} min={} max={} range={}",
                                    win.values.len(),
                                    lo,
                                    hi,
                                    hi - lo
                                ));
                            }
                        }
                    }
                    self.probe_finish(backend);
                    if !self.last_cleanup_ok
                        || distance > self.cfg.no_trigger_retry_max_distance
                        || retry >= self.cfg.no_trigger_retries
                    {
                        return Err("No trigger on probe after full movement".into());
                    }
                    retry += 1;
                    backend.manual_move([None, None, Some(start_z)], self.cfg.lift_speed)?;
                }
                Err(e) => {
                    self.probe_finish(backend);
                    return Err(e);
                }
            }
        }
    }

    /// `PRTOUCH_HOME_Z`: multi-tap nozzle contact Z homing defining median contact as `Z = 0`.
    pub fn home_z(
        &mut self,
        backend: &mut dyn PrtouchBackend,
        samples_override: Option<usize>,
        start_z_override: Option<f64>,
        tolerance_override: Option<f64>,
        max_touches_override: Option<usize>,
        allowed_noisy_override: Option<usize>,
    ) -> Result<(f64, Vec<String>), String> {
        let sample_count = samples_override.unwrap_or(self.cfg.home_samples);
        let start_z = start_z_override.unwrap_or(self.cfg.home_start_z);
        let tolerance = tolerance_override.unwrap_or(self.cfg.home_tolerance);
        let max_touches = max_touches_override
            .unwrap_or(self.cfg.home_max_touches)
            .max(sample_count);
        let allowed_noisy = allowed_noisy_override.unwrap_or(self.cfg.home_allowed_noisy);
        let speed = self.cfg.probe_speed;
        let lift_speed = self.cfg.lift_speed;
        let settle = self.cfg.home_settle_time;
        let followup_guard = self.cfg.home_followup_guard;
        let min_z = self.cfg.probe_minimum_z;

        self.contact_plane_valid = false;
        let mut logs = Vec::new();

        let outcome = collect_taps(
            |prev| {
                backend.manual_move([None, None, Some(start_z)], lift_speed)?;
                if settle > 0.0 {
                    backend.pause_seconds(settle);
                }
                let target_z = if prev.is_empty() {
                    min_z
                } else {
                    (median_f64(prev) - followup_guard).max(min_z)
                };
                match self.probing_move(backend, target_z, speed, start_z) {
                    Ok(tz) => {
                        logs.push(format!(
                            "PRTouch tap {}/{}: contact Z={:.6}",
                            prev.len() + 1,
                            sample_count,
                            tz
                        ));
                        backend.manual_move([None, None, Some(start_z)], lift_speed)?;
                        Ok(tz)
                    }
                    Err(e) => {
                        if backend.get_position()[2] < start_z {
                            let _ = backend.manual_move([None, None, Some(start_z)], lift_speed);
                        }
                        backend.clear_z_homing_state();
                        Err(e)
                    }
                }
            },
            sample_count,
            tolerance,
            max_touches,
            allowed_noisy,
            || Ok(()),
        );

        let outcome = match outcome {
            Ok(o) => o,
            Err(e) => {
                backend.clear_z_homing_state();
                return Err(e);
            }
        };

        let spread = sample_range(&outcome.best);
        let cur_z = backend.get_position()[2];
        let retracted_z = cur_z - outcome.median_z;
        backend.set_z_position(retracted_z, true);
        self.contact_plane_valid = true;
        self.last_z_result = Some(outcome.median_z);
        logs.push(format!(
            "PRTouch Z home: median {:.6} spread {:.6}, retracted Z {:.6}",
            outcome.median_z, spread, retracted_z
        ));
        Ok((outcome.median_z, logs))
    }

    /// Probe a single `(x, y)` bed-mesh point with optional contact-plane blob rejection
    /// and multi-tap outlier filtering (`_PRTouchHardwareSession.run_probe`).
    pub fn probe_bed_point(
        &mut self,
        backend: &mut dyn PrtouchBackend,
        enforce_plane_check: bool,
    ) -> Result<f64, String> {
        if self.cfg.probe_settle_time > 0.0 {
            backend.pause_seconds(self.cfg.probe_settle_time);
        }
        let start_z = backend.get_position()[2];
        let samples = self.cfg.probe_tap_samples;
        let tolerance = self.cfg.probe_tap_tolerance;
        let max_touches = self.cfg.probe_tap_max_touches.max(samples);
        let noisy = self.cfg.probe_tap_allowed_noisy;
        let plane_limit = if enforce_plane_check
            && self.cfg.probe_plane_check
            && self.contact_plane_valid
        {
            Some(self.cfg.probe_arm_below_z)
        } else {
            None
        };
        let speed = self.cfg.probe_speed;
        let lift_speed = self.cfg.lift_speed;
        let settle = self.cfg.home_settle_time;
        let min_z = self.cfg.probe_minimum_z;
        let guard = self.cfg.home_followup_guard;
        let plane_retries = self.cfg.probe_plane_retries;

        let outcome = collect_taps(
            |collected| {
                let target_z = if collected.is_empty() {
                    min_z
                } else {
                    (median_f64(collected) - guard).max(min_z)
                };
                let mut last_tz = 0.0;
                for _attempt in 0..=plane_retries {
                    let tz = self.probing_move(backend, target_z, speed, start_z)?;
                    last_tz = tz;
                    if plane_limit.map_or(true, |lim| tz <= lim) {
                        return Ok(tz);
                    }
                    if backend.get_position()[2] < start_z {
                        backend.manual_move([None, None, Some(start_z)], lift_speed)?;
                    }
                    if settle > 0.0 {
                        backend.pause_seconds(settle);
                    }
                }
                let pos = backend.get_position();
                Err(format!(
                    "PRTouch probe at X{:.2} Y{:.2} triggered above the contact plane limit Z={:.4} on {} tries (last Z={:.4}).",
                    pos[0],
                    pos[1],
                    plane_limit.unwrap_or(0.0),
                    plane_retries + 1,
                    last_tz
                ))
            },
            samples,
            tolerance,
            max_touches,
            noisy,
            || Ok(()),
        )?;

        if backend.get_position()[2] < start_z {
            backend.manual_move([None, None, Some(start_z)], lift_speed)?;
        }
        self.last_z_result = Some(outcome.median_z);
        Ok(outcome.median_z)
    }

    fn scrub_tap(
        &mut self,
        backend: &mut dyn PrtouchBackend,
        point: (f64, f64),
        ref_z: Option<f64>,
        hold_ratio: f64,
    ) -> Result<f64, String> {
        let (start_z, target_z, z_speed) = match ref_z {
            None => (self.cfg.scrub_start_z, self.cfg.probe_minimum_z, 10.0),
            Some(rz) => (
                rz + self.cfg.sample_retract_dist,
                (rz - self.cfg.home_followup_guard).max(self.cfg.probe_minimum_z),
                self.cfg.lift_speed,
            ),
        };
        if (backend.get_position()[2] - start_z).abs() > 1e-6 {
            backend.manual_move([None, None, Some(start_z)], z_speed)?;
        }
        backend.manual_move(
            [Some(point.0), Some(point.1), None],
            self.cfg.scrub_travel_speed,
        )?;
        if self.cfg.probe_settle_time > 0.0 {
            backend.pause_seconds(self.cfg.probe_settle_time);
        }
        let prev_ratio = self.hold_ratio;
        self.hold_ratio = hold_ratio;
        let res = self.probing_move(backend, target_z, self.cfg.probe_speed, start_z);
        self.hold_ratio = prev_ratio;
        if backend.get_position()[2] < start_z {
            let _ = backend.manual_move([None, None, Some(start_z)], self.cfg.lift_speed);
        }
        res
    }

    /// `PRTOUCH_SCRUB`: rear-strip flexible-tab deflection detection + slope-following
    /// multi-pass hot nozzle scrub (`prtouch_mainline.cmd_PRTOUCH_SCRUB`).
    pub fn scrub_nozzle(
        &mut self,
        backend: &mut dyn PrtouchBackend,
        min_temp_override: Option<f64>,
        max_passes_override: Option<usize>,
        y_override: Option<f64>,
    ) -> Result<(ScrubStatus, Vec<String>), String> {
        let homed = backend.homed_axes();
        if !["x", "y", "z"].iter().all(|a| homed.contains(a)) {
            return Err("PRTOUCH_SCRUB needs X, Y and Z homed".into());
        }
        let min_temp = min_temp_override.unwrap_or(self.cfg.scrub_min_temp);
        let cur_temp = backend.extruder_temp();
        if cur_temp < min_temp {
            return Err(format!(
                "PRTOUCH_SCRUB needs the nozzle at {min_temp:.0}C or more (it is {cur_temp:.1}C)."
            ));
        }
        let max_passes = max_passes_override.unwrap_or(self.cfg.scrub_max_passes);
        let y = y_override
            .unwrap_or_else(|| 0.5 * (self.cfg.scrub_y_min + self.cfg.scrub_y_max))
            .clamp(self.cfg.scrub_y_min, self.cfg.scrub_y_max);
        let start = (self.cfg.scrub_x_start, y);
        let end = (self.cfg.scrub_x_end, y);
        let centre = (0.5 * (start.0 + end.0), y);

        self.last_scrub = ScrubStatus {
            state: "running".into(),
            y: round_n(y, 3),
            ..ScrubStatus::default()
        };

        let lift_z = self.cfg.scrub_start_z.min(self.cfg.scrub_z_max);
        if backend.get_position()[2] < lift_z {
            backend.manual_move([None, None, Some(lift_z)], 10.0)?;
        }

        let mut normal_zs = Vec::with_capacity(3);
        let mut firm_zs = Vec::with_capacity(3);
        let mut ref_z = None;
        let ratio = self.cfg.scrub_detect_hold_ratio;
        for _ in 0..3 {
            let nz = self.scrub_tap(backend, centre, ref_z, 1.0)?;
            ref_z = Some(nz);
            normal_zs.push(nz);
            let fz = self.scrub_tap(backend, centre, ref_z, ratio)?;
            firm_zs.push(fz);
        }
        let defl = scrub_deflection(&normal_zs, &firm_zs)?;
        let (tab, depth) = scrub_choose_depth(
            defl,
            self.cfg.scrub_detect_deflection,
            self.cfg.scrub_tab_depth,
            self.cfg.scrub_no_tab_depth,
        );

        let z_centre = median_f64(&normal_zs);
        let z_start = self.scrub_tap(backend, start, Some(z_centre), 1.0)?;
        let z_end = self.scrub_tap(backend, end, Some(z_start), 1.0)?;
        scrub_check_ends(z_start, z_end, SCRUB_LINE_MAX_SPREAD)?;
        scrub_check_centre(z_start, z_centre, z_end, SCRUB_LINE_MAX_SPREAD)?;

        let retract = self.cfg.sample_retract_dist;
        let travel_speed = self.cfg.scrub_travel_speed;
        let scrub_speed = self.cfg.scrub_speed;
        let lift_speed = self.cfg.lift_speed;
        let shorten_done = self.cfg.scrub_shorten_done;

        // Run scrub passes iteratively without borrow conflicts on `self` & `backend`.
        let centre_offset = z_centre - 0.5 * (z_start + z_end);
        let mut cur_zs = z_start;
        let mut cur_zc = z_centre;
        let mut cur_ze = z_end;
        let mut passes = 0usize;
        let mut shortened = 0.0f64;

        for p in 1..=max_passes {
            passes = p;
            let cz = scrub_clear_z(cur_zs, cur_zc, cur_ze, retract);
            let path = scrub_round_trip(start, end, cur_zs, cur_zc, cur_ze, depth);
            backend.manual_move([None, None, Some(cz)], lift_speed)?;
            backend.manual_move([Some(path[0][0]), Some(path[0][1]), None], travel_speed)?;
            backend.manual_move([None, None, Some(path[0][2])], lift_speed)?;
            for &[wx, wy, wz] in &path[1..] {
                backend.manual_move([Some(wx), Some(wy), Some(wz)], scrub_speed)?;
            }
            backend.manual_move([None, None, Some(cz)], lift_speed)?;

            let next_start = self.scrub_tap(backend, start, Some(z_centre), 1.0)?;
            let next_end = self.scrub_tap(backend, end, Some(next_start), 1.0)?;
            scrub_check_ends(next_start, next_end, SCRUB_LINE_MAX_SPREAD)?;
            shortened = 0.5 * (cur_zs + cur_ze) - 0.5 * (next_start + next_end);
            cur_zs = next_start;
            cur_ze = next_end;
            cur_zc = 0.5 * (cur_zs + cur_ze) + centre_offset;
            if shortened < shorten_done {
                break;
            }
        }

        if backend.get_position()[2] < lift_z {
            let _ = backend.manual_move([None, None, Some(lift_z)], 10.0);
        }

        let clean = shortened < shorten_done;
        let status = ScrubStatus {
            state: "done".into(),
            y: round_n(y, 3),
            tab: Some(tab),
            deflection: Some(defl),
            depth: Some(depth),
            passes: Some(passes),
            shorten: Some(round_n(shortened, 6)),
            clean: Some(clean),
            error: None,
        };
        self.last_scrub = status.clone();
        let mut logs = vec![format!(
            "PRTouch scrub tab={} deflection={:.4} depth={:.3} passes={} shorten={:.4}",
            tab, defl, depth, passes, shortened
        )];
        if !clean {
            logs.push(format!(
                "PRTouch scrub: the strip contact was still dropping after {passes} passes; check the nozzle"
            ));
        }
        Ok((status, logs))
    }
}

// ============================================================================
// 2. Dual-Z Optical Bottom Switch Alignment & Saved Z-Tilt
// ============================================================================

pub mod z_align_proto {
    pub const CMD_CONFIG_Z_ALIGN: &str = "config_z_align oid=%c";
    pub const CMD_CONFIG_Z_ALIGN_ADD: &str =
        "config_z_align_add oid=%c z_indx=%c zs_pin=%c zd_pin=%c zd_up=%c zes_pin=%c zes_untrig=%c";
    pub const CMD_QUERY_Z_ALIGN: &str =
        "query_z_align oid=%c enable=%c quickSpeed=%u slowSpeed=%u risingDist=%u filterCnt=%c safeDist=%u";
    pub const CMD_Z_ALIGN_FORCE_STOP: &str = "z_align_force_stop oid=%c";
    pub const RESP_Z_ALIGN_STATUS: &str = "z_align_status oid=%c flag=%i deltaError1=%i";
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct ZAlignTimings {
    pub quick_speed_ticks: u32,
    pub slow_speed_ticks: u32,
    pub rising_dist_steps: u32,
    pub safe_dist_steps: u32,
}

/// Exact K2 main-MCU two-edge step timing calculation (`k2_z_align._timings`).
pub fn compute_z_align_timings(
    clock_freq: f64,
    rotation_distance: f64,
    microsteps: u32,
    quick_speed: f64,
    slow_speed: f64,
    rising_dist: f64,
    safe_dist: f64,
) -> ZAlignTimings {
    let step_distance = rotation_distance / (200.0 * (microsteps as f64));
    let speed_ticks = |spd: f64| -> u32 { (clock_freq * step_distance / spd / 2.0) as u32 };
    let dist_steps = |dist: f64| -> u32 { ((dist / step_distance) as u32) * 2 };
    ZAlignTimings {
        quick_speed_ticks: speed_ticks(quick_speed),
        slow_speed_ticks: speed_ticks(slow_speed),
        rising_dist_steps: dist_steps(rising_dist),
        safe_dist_steps: dist_steps(safe_dist),
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ZAlignMotorConfig {
    pub stepper_name: String,
    pub step_pin: String,
    pub dir_pin: String,
    pub endstop_pin: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct K2ZAlignConfig {
    pub oid: u8,
    pub allow_motion: bool,
    pub quick_speed: f64,
    pub slow_speed: f64,
    pub rising_dist: f64,
    pub safe_dist: f64,
    pub filter_count: u8,
    pub timeout_sec: f64,
    pub retries: usize,
    pub retry_tolerance: i32,
    pub position_endstop: f64,
    pub retract_dist: f64,
    pub retract_speed: f64,
    pub zd_up: u8,
    pub zes_untrig: u8,
    pub rotation_distance: f64,
    pub microsteps: u32,
    pub position_max: f64,
    pub z_motors: Vec<ZAlignMotorConfig>,
}

impl Default for K2ZAlignConfig {
    fn default() -> Self {
        Self {
            oid: 3,
            allow_motion: true,
            quick_speed: 10.0,
            slow_speed: 10.0,
            rising_dist: 10.0,
            safe_dist: 40.0,
            filter_count: 10,
            timeout_sec: 60.0,
            retries: 5,
            retry_tolerance: 10,
            position_endstop: 353.0,
            retract_dist: 10.0,
            retract_speed: 10.0,
            zd_up: 1,
            zes_untrig: 1,
            rotation_distance: 8.0,
            microsteps: 16,
            position_max: 355.0,
            z_motors: vec![
                ZAlignMotorConfig {
                    stepper_name: "stepper_z".into(),
                    step_pin: "PB5".into(),
                    dir_pin: "PB4".into(),
                    endstop_pin: "PA15".into(),
                },
                ZAlignMotorConfig {
                    stepper_name: "stepper_z1".into(),
                    step_pin: "PB7".into(),
                    dir_pin: "PB6".into(),
                    endstop_pin: "PA8".into(),
                },
            ],
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ZAlignQueryOutcome {
    Status { flag: i32, delta_error1: i32 },
    Timeout,
    Aborted,
}

pub trait ZAlignBackend {
    fn clock_freq(&self) -> f64 {
        120_000_000.0
    }
    fn print_state(&self) -> (&str, f64) {
        ("standby", 0.0)
    }
    /// True while a pre-print startup macro (`START_PRINT` / `PRINT_START`) is still executing
    /// before Layer 1 begins, so chute-purge extrusions (`_SPOOL_PRINT_START`, `CFS_PRINT_START`)
    /// do not block `SMART_HOME_Z`'s legitimate `KZ_ALIGN_BOTTOM` fallback.
    fn is_preprint_startup(&self) -> bool {
        false
    }
    fn homed_axes(&self) -> &str {
        ""
    }
    fn get_position(&self) -> [f64; 3];
    fn set_z_position(&mut self, z: f64, mark_homed: bool);
    fn clear_z_homing_state(&mut self);
    fn enable_z_stepper(&mut self, stepper_name: &str) -> Result<(), String>;
    fn manual_move_z(&mut self, target_z: f64, speed: f64) -> Result<(), String>;
    /// Snapshot current `(stepper_name, mcu_step_position)` for `hark_plr` bottom reference.
    fn z_stepper_mcu_positions(&self) -> BTreeMap<String, i64>;
    /// Read current optical bottom switch triggered flags (`PA15`, `PA8`).
    fn read_optical_switches(&mut self) -> Vec<bool>;
    fn run_query_z_align(
        &mut self,
        oid: u8,
        timings: ZAlignTimings,
        filter_cnt: u8,
        timeout_sec: f64,
    ) -> Result<ZAlignQueryOutcome, String>;
    fn send_z_align_force_stop(&mut self, oid: u8) -> Result<(), String>;
}

#[derive(Debug, Clone)]
pub struct K2ZAlignDriver {
    pub cfg: K2ZAlignConfig,
    pub switches: Vec<bool>,
    pub active: bool,
    pub force_stop: bool,
    pub last_flag: Option<i32>,
    pub last_delta: Option<i32>,
    pub last_passes: usize,
    pub bottom_mcu: Option<BTreeMap<String, i64>>,
}

impl K2ZAlignDriver {
    pub fn new(cfg: K2ZAlignConfig) -> Self {
        let n = cfg.z_motors.len();
        let initial_trig = cfg.zes_untrig != 0;
        Self {
            cfg,
            switches: vec![initial_trig; n],
            active: false,
            force_stop: false,
            last_flag: None,
            last_delta: None,
            last_passes: 0,
            bottom_mcu: None,
        }
    }

    /// Update switch array from raw GPIO bitmask (`zes_untrig=1` -> low pin means triggered).
    pub fn update_switch_bitmask(&mut self, raw_mask: u32) {
        let untrig = self.cfg.zes_untrig != 0;
        for i in 0..self.switches.len() {
            let pin_high = ((raw_mask >> i) & 1) != 0;
            self.switches[i] = pin_high != untrig;
        }
    }

    pub fn any_switch_triggered(&self) -> bool {
        self.switches.iter().any(|&s| s)
    }

    pub fn describe_switches(&self) -> String {
        self.cfg
            .z_motors
            .iter()
            .zip(self.switches.iter())
            .map(|(m, &trig)| {
                format!(
                    "{} {}",
                    m.endstop_pin,
                    if trig { "TRIGGERED" } else { "open" }
                )
            })
            .collect::<Vec<_>>()
            .join(", ")
    }

    pub fn get_status(&self) -> JsonValue {
        json!({
            "active": self.active,
            "endstop_triggered": self.any_switch_triggered(),
            "switches": self.switches,
            "last_flag": self.last_flag,
            "last_delta": self.last_delta,
            "last_passes": self.last_passes,
            "retries": self.cfg.retries,
            "retry_tolerance": self.cfg.retry_tolerance,
        })
    }

    pub fn status_line(&self) -> String {
        format!(
            "K2 Z bottom switch: {}; active={}; last_flag={:?}; last_delta={:?}",
            self.describe_switches(),
            self.active,
            self.last_flag,
            self.last_delta
        )
    }

    pub fn abort(&mut self, backend: &mut dyn ZAlignBackend) -> Result<bool, String> {
        let was_active = self.active;
        self.force_stop = true;
        backend.send_z_align_force_stop(self.cfg.oid)?;
        self.active = false;
        Ok(was_active)
    }

    /// `KZ_ALIGN_BOTTOM`: supervised dual-Z (`stepper_z` / `stepper_z1`) MCU bottom reference
    /// against `PA15` & `PA8` optical switches (`k2_z_align.cmd_KZ_ALIGN_BOTTOM`).
    pub fn align_bottom(
        &mut self,
        backend: &mut dyn ZAlignBackend,
        confirm: bool,
        retries_override: Option<usize>,
        tolerance_override: Option<i32>,
    ) -> Result<Vec<String>, String> {
        if !self.cfg.allow_motion {
            return Err("K2 Z bottom-reference motion is disabled in the config".into());
        }
        if !confirm {
            return Err("KZ_ALIGN_BOTTOM requires CONFIRM=1".into());
        }
        if self.active {
            return Err("K2 Z bottom-reference motion is already active".into());
        }

        let (state, print_duration) = backend.print_state();
        if state == "paused"
            || (state == "printing" && print_duration > 0.0 && !backend.is_preprint_startup())
        {
            return Err(format!(
                "K2 Z bottom reference refused while print state is {state} (print={print_duration:.3}s)"
            ));
        }

        backend.clear_z_homing_state();
        for motor in &self.cfg.z_motors {
            backend.enable_z_stepper(&motor.stepper_name)?;
        }

        let timings = compute_z_align_timings(
            backend.clock_freq(),
            self.cfg.rotation_distance,
            self.cfg.microsteps,
            self.cfg.quick_speed,
            self.cfg.slow_speed,
            self.cfg.rising_dist,
            self.cfg.safe_dist,
        );
        let dual_z = self.cfg.z_motors.len() > 1;
        let max_passes = retries_override
            .unwrap_or(if dual_z { self.cfg.retries } else { 1 })
            .clamp(1, 20);
        let tolerance = tolerance_override
            .unwrap_or(self.cfg.retry_tolerance)
            .max(1);

        self.last_flag = Some(0);
        self.last_delta = Some(0);
        self.last_passes = 0;
        self.force_stop = false;
        self.active = true;

        let mut logs = Vec::new();
        let mut final_delta = 0i32;

        for attempt in 1..=max_passes {
            if self.force_stop {
                self.active = false;
                let _ = backend.send_z_align_force_stop(self.cfg.oid);
                return Err("K2 Z bottom reference aborted".into());
            }
            let outcome = backend.run_query_z_align(
                self.cfg.oid,
                timings,
                self.cfg.filter_count,
                self.cfg.timeout_sec,
            )?;
            self.last_passes = attempt;

            match outcome {
                ZAlignQueryOutcome::Timeout => {
                    self.active = false;
                    let _ = backend.send_z_align_force_stop(self.cfg.oid);
                    return Err(format!(
                        "K2 Z bottom reference timed out after {:.1}s; abort sent",
                        self.cfg.timeout_sec
                    ));
                }
                ZAlignQueryOutcome::Aborted => {
                    self.active = false;
                    let _ = backend.send_z_align_force_stop(self.cfg.oid);
                    return Err("K2 Z bottom reference aborted".into());
                }
                ZAlignQueryOutcome::Status { flag, delta_error1 } => {
                    self.last_flag = Some(flag);
                    self.last_delta = Some(delta_error1);
                    final_delta = delta_error1;
                    if flag != 1 {
                        self.active = false;
                        let _ = backend.send_z_align_force_stop(self.cfg.oid);
                        return Err(format!(
                            "K2 Z bottom reference failed: flag={flag} delta={delta_error1}"
                        ));
                    }
                    if !dual_z || delta_error1.abs() < tolerance {
                        break;
                    }
                    if attempt < max_passes {
                        logs.push(format!(
                            "K2 Z bottom reference pass {attempt}/{max_passes}: delta={delta_error1} >= {tolerance}, retrying"
                        ));
                    } else {
                        self.active = false;
                        let _ = backend.send_z_align_force_stop(self.cfg.oid);
                        return Err(format!(
                            "K2 Z bottom reference did not converge after {max_passes} passes: delta={delta_error1} (tolerance={tolerance})"
                        ));
                    }
                }
            }
        }

        self.active = false;
        self.force_stop = false;

        backend.set_z_position(self.cfg.position_endstop, true);
        self.bottom_mcu = Some(backend.z_stepper_mcu_positions());
        let mut retracted_to = self.cfg.position_endstop;
        if self.cfg.retract_dist > 0.0 {
            retracted_to = self.cfg.position_endstop - self.cfg.retract_dist;
            backend.manual_move_z(retracted_to, self.cfg.retract_speed)?;
        }
        logs.push(format!(
            "K2 Z bottom reference complete ({} {}): Z={:.6}, retracted to Z={:.6}, delta={}",
            self.last_passes,
            if self.last_passes == 1 {
                "pass"
            } else {
                "passes"
            },
            self.cfg.position_endstop,
            retracted_to,
            final_delta
        ));
        Ok(logs)
    }

    /// `KZ_ALIGN_MEASURE`: 1.0 mm coarse descent + 1.5 mm backoff + 0.05 mm fine creep
    /// locating exact trigger heights for `PA15` and `PA8` (`k2_z_align.cmd_KZ_ALIGN_MEASURE`).
    pub fn measure_switches(
        &mut self,
        backend: &mut dyn ZAlignBackend,
        confirm: bool,
        start_override: Option<f64>,
        speed_override: Option<f64>,
    ) -> Result<(BTreeMap<usize, f64>, Option<f64>, String), String> {
        if !confirm {
            return Err("KZ_ALIGN_MEASURE requires CONFIRM=1".into());
        }
        if !backend.homed_axes().contains('z') {
            return Err("Home Z with the nozzle tap first (G28)".into());
        }
        let (state, _) = backend.print_state();
        if state == "printing" || state == "paused" {
            return Err("KZ_ALIGN_MEASURE refused while printing".into());
        }
        self.switches = backend.read_optical_switches();
        if self.any_switch_triggered() {
            return Err(format!(
                "A bottom switch already reads triggered ({}); raise the bed and try again",
                self.describe_switches()
            ));
        }

        let start = start_override
            .unwrap_or(self.cfg.position_max * 0.8)
            .clamp(0.1, self.cfg.position_max);
        let speed = speed_override.unwrap_or(10.0).clamp(0.5, 20.0);
        let mut z = backend.get_position()[2].max(0.0);
        if start > z {
            backend.manual_move_z(start, speed)?;
            z = start;
        }
        self.switches = backend.read_optical_switches();
        if self.any_switch_triggered() {
            return Err(format!(
                "A switch triggered before Z={start:.1} ({}); run again with a lower START",
                self.describe_switches()
            ));
        }

        let mut found: BTreeMap<usize, f64> = BTreeMap::new();
        let mut remaining: Vec<usize> = (0..self.cfg.z_motors.len()).collect();

        while !remaining.is_empty() {
            // Coarse 1.0 mm steps
            let mut coarse: Option<f64> = None;
            let mut cz = z + 1.0;
            while cz <= self.cfg.position_max + 1e-9 {
                let target = cz.min(self.cfg.position_max);
                backend.manual_move_z(target, speed)?;
                self.switches = backend.read_optical_switches();
                if remaining
                    .iter()
                    .any(|&i| self.switches.get(i).copied().unwrap_or(false))
                {
                    coarse = Some(target);
                    break;
                }
                if target >= self.cfg.position_max {
                    break;
                }
                cz += 1.0;
            }
            let Some(coarse_z) = coarse else {
                break;
            };

            // Back off 1.5 mm and creep in 0.05 mm steps
            let backoff_z = (coarse_z - 1.5).max(0.0);
            backend.manual_move_z(backoff_z, speed)?;
            let fine_end = (coarse_z + 0.5).min(self.cfg.position_max);
            let mut fine: Option<f64> = None;
            let mut fz = backoff_z;
            while fz <= fine_end + 1e-9 {
                let target = fz.min(self.cfg.position_max);
                backend.manual_move_z(target, 2.0)?;
                self.switches = backend.read_optical_switches();
                if remaining
                    .iter()
                    .any(|&i| self.switches.get(i).copied().unwrap_or(false))
                {
                    fine = Some(target);
                    break;
                }
                fz += 0.05;
            }
            let hit_z = fine.unwrap_or(coarse_z);
            self.switches = backend.read_optical_switches();
            let mut still_rem = Vec::new();
            for idx in remaining {
                if self.switches.get(idx).copied().unwrap_or(false) {
                    found.insert(idx, hit_z);
                } else {
                    still_rem.push(idx);
                }
            }
            remaining = still_rem;
            z = hit_z;
        }

        backend.manual_move_z((z - 10.0).max(0.0), speed)?;

        let mut lines = Vec::new();
        for (&idx, &trig_z) in &found {
            lines.push(format!(
                "{} triggers at Z={:.2}",
                self.cfg.z_motors[idx].endstop_pin, trig_z
            ));
        }
        for idx in &remaining {
            lines.push(format!(
                "{} did not trigger before Z={:.1} (position_max)",
                self.cfg.z_motors[*idx].endstop_pin, self.cfg.position_max
            ));
        }
        let suggested = found
            .values()
            .copied()
            .reduce(f64::min)
            .map(|m| round_n(m, 2));
        if let Some(s) = suggested {
            lines.push(format!(
                "Suggested [k2_z_align] position_endstop: {s:.2} (the lowest; too low is safe, too high is not)"
            ));
        }
        Ok((found, suggested, format!("KZ_ALIGN_MEASURE:\n{}", lines.join("\n"))))
    }
}

/// Persistent `Z_TILT_ADJUST` / `Z_TILT_APPLY_SAVED` store (`0005-z-tilt-save-apply.patch`).
#[derive(Debug, Clone)]
pub struct ZTiltSavedStore {
    pub saved_path: PathBuf,
    pub num_steppers: usize,
}

#[derive(Debug, Serialize, Deserialize)]
struct SavedZTiltFile {
    adjustments: Vec<f64>,
}

impl ZTiltSavedStore {
    pub fn new(saved_path: impl Into<PathBuf>, num_steppers: usize) -> Self {
        Self {
            saved_path: saved_path.into(),
            num_steppers,
        }
    }

    pub fn save_adjustments(&self, adjustments: &[f64]) -> Result<(), String> {
        if adjustments.len() != self.num_steppers {
            return Err(format!(
                "expected {} Z adjustments, got {}",
                self.num_steppers,
                adjustments.len()
            ));
        }
        if let Some(parent) = self.saved_path.parent() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("create {}: {e}", parent.display()))?;
        }
        let rounded: Vec<f64> = adjustments.iter().map(|&a| round_n(a, 5)).collect();
        let payload = serde_json::to_vec(&SavedZTiltFile {
            adjustments: rounded,
        })
        .map_err(|e| e.to_string())?;
        let tmp = self.saved_path.with_extension("json.tmp");
        fs::write(&tmp, payload).map_err(|e| format!("write {}: {e}", tmp.display()))?;
        fs::rename(&tmp, &self.saved_path)
            .map_err(|e| format!("rename {}: {e}", self.saved_path.display()))?;
        Ok(())
    }

    pub fn load_saved(&self) -> Option<Vec<f64>> {
        let bytes = fs::read(&self.saved_path).ok()?;
        let parsed: SavedZTiltFile = serde_json::from_slice(&bytes).ok()?;
        if parsed.adjustments.len() == self.num_steppers
            && parsed.adjustments.iter().all(|a| a.is_finite())
        {
            Some(parsed.adjustments)
        } else {
            None
        }
    }

    pub fn has_saved(&self) -> bool {
        self.load_saved().is_some()
    }

    /// `Z_TILT_APPLY_SAVED [MAX=2.0]`: validate saved dual-Z offsets and apply independently
    /// to `stepper_z` / `stepper_z1` without re-probing.
    pub fn apply_saved<FApply>(
        &self,
        max_limit_mm: f64,
        mut apply_steppers: FApply,
    ) -> Result<(Vec<f64>, String), String>
    where
        FApply: FnMut(&[f64]) -> Result<(), String>,
    {
        let adj = self
            .load_saved()
            .ok_or_else(|| "No saved Z tilt (run Z_TILT_ADJUST first)".to_string())?;
        if !(max_limit_mm > 0.0) {
            return Err("MAX must be positive".into());
        }
        let max_abs = adj.iter().map(|a| a.abs()).fold(0.0f64, f64::max);
        if max_abs > max_limit_mm {
            return Err(format!(
                "Saved Z tilt {adj:?} is over {max_limit_mm:.2} mm: run Z_TILT_ADJUST instead"
            ));
        }
        apply_steppers(&adj)?;
        let formatted = adj
            .iter()
            .map(|a| format!("{a:.4}"))
            .collect::<Vec<_>>()
            .join(", ");
        Ok((
            adj,
            format!("Z tilt from the last Z_TILT_ADJUST applied: {formatted}"),
        ))
    }
}

// ============================================================================
// 3. LIS2DW 1600 Hz Accelerometer, Resonance Tester & Load-Cell Pressure Advance
// ============================================================================

pub mod lis2dw_proto {
    pub const CMD_CONFIG_LIS2DW: &str = "config_lis2dw oid=%c spi_oid=%c";
    pub const CMD_QUERY_LIS2DW: &str = "query_lis2dw oid=%c clock=%u rest_ticks=%u";
    pub const CMD_QUERY_LIS2DW_STATUS: &str = "query_lis2dw_status oid=%c";
    pub const RESP_LIS2DW_DATA: &str = "lis2dw_data oid=%c sequence=%hu data=%*s";
    pub const RESP_LIS2DW_STATUS: &str =
        "lis2dw_status oid=%c clock=%u query_ticks=%u next_sequence=%hu buffered=%c fifo=%c limit_count=%hu";

    pub const REG_WHO_AM_I: u8 = 0x0F;
    pub const REG_CTRL1: u8 = 0x20;
    pub const REG_CTRL6: u8 = 0x25;
    pub const REG_FIFO_CTRL: u8 = 0x2E;
    pub const REG_MOD_READ: u8 = 0x80;
    pub const LIS2DW_DEV_ID: u8 = 0x44;

    pub const FREEFALL_ACCEL: f64 = 9.80665;
    /// `9.80665 * 1.952 / 4.0` mm/s^2 per 14-bit LSB at `+-16g`.
    pub const LIS2DW_SCALE: f64 = FREEFALL_ACCEL * 1.952 / 4.0;
    pub const DATA_RATE_HZ: f64 = 1600.0;
    pub const BYTES_PER_SAMPLE: usize = 6;
    pub const SAMPLES_PER_BLOCK: i64 = 8;
}

/// Parse Klipper `axes_map` (e.g. `"x, y, z"` or `"-y, x, -z"`) into `(axes_pos, axes_scale)`.
pub fn parse_axes_map(spec: &str, base_scale: f64) -> Result<([i32; 3], [f64; 3]), String> {
    let parts: Vec<&str> = spec.split(',').map(|s| s.trim()).collect();
    if parts.len() != 3 {
        return Err(format!("axes_map must have 3 comma-separated axes, got '{spec}'"));
    }
    let mut pos = [0i32; 3];
    let mut scale = [base_scale; 3];
    let mut used = [false; 3];
    for (out_idx, raw) in parts.iter().enumerate() {
        let (sign, axis) = if let Some(rest) = raw.strip_prefix('-') {
            (-1.0, rest.trim())
        } else if let Some(rest) = raw.strip_prefix('+') {
            (1.0, rest.trim())
        } else {
            (1.0, *raw)
        };
        let src_idx = match axis.to_ascii_lowercase().as_str() {
            "x" => 0usize,
            "y" => 1usize,
            "z" => 2usize,
            _ => return Err(format!("invalid axis '{raw}' in axes_map '{spec}'")),
        };
        if used[src_idx] {
            return Err(format!("duplicate axis '{axis}' in axes_map '{spec}'"));
        }
        used[src_idx] = true;
        pos[out_idx] = src_idx as i32;
        scale[out_idx] = sign * base_scale;
    }
    Ok((pos, scale))
}

#[derive(Debug, Clone)]
pub struct Lis2dwRawBlock {
    pub sequence: u16,
    pub data: Vec<u8>,
}

/// Linear regression translating 1600 Hz LIS2DW chip sample indices into Klipper `print_time`
/// (`bulk_sensor.ClockSyncRegression`).
#[derive(Debug, Clone)]
pub struct Lis2dwClockSync {
    pub mcu_clock_hz: f64,
    pub nominal_chip_hz: f64,
    pub last_chip_clock: i64,
    samples: Vec<(f64, f64)>, // (print_time, chip_clock)
}

impl Lis2dwClockSync {
    pub fn new(mcu_clock_hz: f64, nominal_chip_hz: f64) -> Self {
        Self {
            mcu_clock_hz,
            nominal_chip_hz,
            last_chip_clock: 0,
            samples: Vec::new(),
        }
    }

    pub fn reset(&mut self, start_print_time: f64, start_chip_clock: i64) {
        self.samples.clear();
        self.last_chip_clock = start_chip_clock;
        self.samples
            .push((start_print_time, start_chip_clock as f64));
    }

    pub fn update(&mut self, print_time: f64, chip_clock: i64) {
        self.samples.push((print_time, chip_clock as f64));
        if self.samples.len() > 24 {
            self.samples.remove(0);
        }
    }

    /// Return `(time_base, chip_base, inv_freq)` for `k2prtouch::lis2dw::extract_lis2dw_slices`.
    pub fn time_translation(&self) -> (f64, f64, f64) {
        if self.samples.is_empty() {
            return (0.0, 0.0, 1.0 / self.nominal_chip_hz);
        }
        if self.samples.len() == 1 {
            return (
                self.samples[0].0,
                self.samples[0].1,
                1.0 / self.nominal_chip_hz,
            );
        }
        let n = self.samples.len() as f64;
        let mean_t = self.samples.iter().map(|s| s.0).sum::<f64>() / n;
        let mean_c = self.samples.iter().map(|s| s.1).sum::<f64>() / n;
        let mut scc = 0.0;
        let mut sct = 0.0;
        for &(t, c) in &self.samples {
            let dc = c - mean_c;
            scc += dc * dc;
            sct += dc * (t - mean_t);
        }
        let inv_freq = if scc > 1.0 && sct > 0.0 {
            (sct / scc).clamp(
                0.5 / self.nominal_chip_hz,
                2.0 / self.nominal_chip_hz,
            )
        } else {
            1.0 / self.nominal_chip_hz
        };
        (mean_t, mean_c, inv_freq)
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Lis2dwStatusReply {
    pub clock: u32,
    pub query_ticks: u32,
    pub next_sequence: u16,
    pub buffered: u8,
    pub fifo: u8,
    pub limit_count: u16,
}

pub trait Lis2dwBackend {
    fn spi_read_reg(&mut self, reg: u8) -> Result<u8, String>;
    fn spi_write_reg(&mut self, reg: u8, val: u8) -> Result<(), String>;
    fn send_query_lis2dw(&mut self, oid: u8, clock: u32, rest_ticks: u32) -> Result<(), String>;
    fn query_lis2dw_status(&mut self, oid: u8) -> Result<Lis2dwStatusReply, String>;
    fn drain_lis2dw_blocks(&mut self) -> Vec<Lis2dwRawBlock>;
    fn clock32_to_print_time(&self, clock32: u32) -> f64;
    fn estimated_print_time(&self) -> f64;
    fn seconds_to_clock(&self, secs: f64) -> u32;
    fn print_time_to_clock(&self, print_time: f64) -> u64 {
        self.seconds_to_clock(print_time) as u64
    }
    fn dwell_for_samples(&mut self, duration_sec: f64) {
        if duration_sec > 0.0 {
            std::thread::sleep(std::time::Duration::from_secs_f64(duration_sec));
        }
    }
}

#[derive(Debug, Clone)]
pub struct Lis2dwK2Driver {
    pub oid: u8,
    pub name: String,
    pub axes_pos: [i32; 3],
    pub axes_scale: [f64; 3],
    pub last_sequence: i64,
    pub last_limit_count: i64,
    pub clock_sync: Lis2dwClockSync,
}

impl Lis2dwK2Driver {
    pub fn new(oid: u8, name: impl Into<String>, axes_map_spec: &str, mcu_clock_hz: f64) -> Result<Self, String> {
        let (axes_pos, axes_scale) = parse_axes_map(axes_map_spec, lis2dw_proto::LIS2DW_SCALE)?;
        Ok(Self {
            oid,
            name: name.into(),
            axes_pos,
            axes_scale,
            last_sequence: 0,
            last_limit_count: 0,
            clock_sync: Lis2dwClockSync::new(mcu_clock_hz, lis2dw_proto::DATA_RATE_HZ),
        })
    }

    /// Unpack raw `lis2dw_data` blocks directly via `k2prtouch::lis2dw::extract_lis2dw_slices`.
    pub fn unpack_blocks(&mut self, blocks: &[Lis2dwRawBlock]) -> Result<Vec<[f64; 4]>, String> {
        if blocks.is_empty() {
            return Ok(Vec::new());
        }
        let total_bytes: usize = blocks.iter().map(|b| b.data.len()).sum();
        let mut concat = Vec::with_capacity(total_bytes);
        let mut lens = Vec::with_capacity(blocks.len());
        let mut seqs = Vec::with_capacity(blocks.len());
        let mut max_samples = 0usize;
        for b in blocks {
            concat.extend_from_slice(&b.data);
            lens.push(b.data.len());
            seqs.push(b.sequence);
            max_samples += b.data.len() / lis2dw_proto::BYTES_PER_SAMPLE + 1;
        }
        let (time_base, chip_base, inv_freq) = self.clock_sync.time_translation();
        let mut out_flat = vec![0.0f64; max_samples * 4];
        let mut last_chip_clk = 0i64;

        let n = prt_lis2dw::extract_lis2dw_slices(
            &concat,
            &lens,
            &seqs,
            self.last_sequence,
            &self.axes_pos,
            &self.axes_scale,
            time_base,
            chip_base,
            inv_freq,
            &mut out_flat,
            &mut last_chip_clk,
        );
        if n < 0 {
            return Err(format!("k2prtouch LIS2DW unpack failed (rc={n})"));
        }
        self.clock_sync.last_chip_clock = last_chip_clk;
        let count = n as usize;
        let mut samples = Vec::with_capacity(count);
        for i in 0..count {
            let base = i * 4;
            samples.push([
                out_flat[base],
                out_flat[base + 1],
                out_flat[base + 2],
                out_flat[base + 3],
            ]);
        }
        Ok(samples)
    }

    pub fn start_measurements(&mut self, backend: &mut dyn Lis2dwBackend) -> Result<(), String> {
        let who = backend.spi_read_reg(lis2dw_proto::REG_WHO_AM_I)?;
        if who != lis2dw_proto::LIS2DW_DEV_ID {
            return Err(format!(
                "Invalid lis2dw id (got 0x{who:02x} vs 0x{:02x})",
                lis2dw_proto::LIS2DW_DEV_ID
            ));
        }
        for (reg, val) in [
            (lis2dw_proto::REG_CTRL6, 0x34u8),
            (lis2dw_proto::REG_FIFO_CTRL, 0xC0u8),
            (lis2dw_proto::REG_CTRL1, 0x94u8),
        ] {
            backend.spi_write_reg(reg, val)?;
            let readback = backend.spi_read_reg(reg)?;
            if readback != val {
                return Err(format!(
                    "Failed to set LIS2DW register [0x{reg:02x}] to 0x{val:02x}: got 0x{readback:02x}"
                ));
            }
        }
        let _ = backend.drain_lis2dw_blocks();
        let start_pt = backend.estimated_print_time() + 0.100;
        let reqclock = (backend.print_time_to_clock(start_pt) & 0xffff_ffff) as u32;
        let rest_ticks = backend.seconds_to_clock(4.0 / lis2dw_proto::DATA_RATE_HZ);
        backend.send_query_lis2dw(self.oid, reqclock, rest_ticks)?;
        self.last_sequence = 0;
        self.last_limit_count = 0;
        self.clock_sync.reset(start_pt, 0);
        self.poll_status(backend)?;
        Ok(())
    }

    pub fn poll_status(&mut self, backend: &mut dyn Lis2dwBackend) -> Result<(), String> {
        let st = backend.query_lis2dw_status(self.oid)?;
        let fifo = st.fifo & 0x1f;
        if fifo > 32 {
            return Err("Unable to query lis2dw fifo".into());
        }
        let mut seq = (self.last_sequence & !0xffff) | (st.next_sequence as i64);
        if seq < self.last_sequence {
            seq += 0x10000;
        }
        self.last_sequence = seq;

        let mut lim = (self.last_limit_count & !0xffff) | (st.limit_count as i64);
        if lim < self.last_limit_count {
            lim += 0x10000;
        }
        self.last_limit_count = lim;

        let msg_count = seq * lis2dw_proto::SAMPLES_PER_BLOCK
            + ((st.buffered as usize / lis2dw_proto::BYTES_PER_SAMPLE) as i64)
            + (fifo as i64);
        let chip_clock = msg_count + 1;
        let pt = backend.clock32_to_print_time(st.clock.wrapping_add(st.query_ticks / 2));
        if self.clock_sync.samples.first().map_or(true, |&(t0, _)| pt >= t0) {
            self.clock_sync.update(pt, chip_clock);
        }
        Ok(())
    }

    pub fn finish_measurements(
        &mut self,
        backend: &mut dyn Lis2dwBackend,
    ) -> Result<Vec<[f64; 4]>, String> {
        self.poll_status(backend)?;
        let stop_res = backend.send_query_lis2dw(self.oid, 0, 0);
        let _ = backend.spi_write_reg(lis2dw_proto::REG_FIFO_CTRL, 0x00);
        let _ = backend.spi_write_reg(lis2dw_proto::REG_CTRL1, 0x00);
        let blocks = backend.drain_lis2dw_blocks();
        let samples = self.unpack_blocks(&blocks)?;
        stop_res?;
        Ok(samples)
    }

    /// `ACCELEROMETER_QUERY`: start 1600 Hz stream on `nozzle_mcu`, dwell `0.20s` so samples
    /// arrive past `reqclock = now + 0.10s`, stop stream, and report `[ax, ay, az]`.
    pub fn accelerometer_query(
        &mut self,
        backend: &mut dyn Lis2dwBackend,
    ) -> Result<([f64; 3], String), String> {
        self.start_measurements(backend)?;
        backend.dwell_for_samples(0.20);
        let samples = self.finish_measurements(backend)?;
        let Some(&last) = samples.last() else {
            return Err("Invalid lis2dw measurements (no samples collected)".into());
        };
        let xyz = [last[1], last[2], last[3]];
        let msg = format!(
            "accelerometer values (x, y, z): {:.6}, {:.6}, {:.6}",
            xyz[0], xyz[1], xyz[2]
        );
        Ok((xyz, msg))
    }
}

// ---- Resonance Tester & In-Process `k2pa` Input Shaper Auto-Tuner ----------

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ShaperAxisFit {
    pub axis: String,
    pub recommended_shaper: String,
    pub recommended_freq_hz: f64,
    pub max_accel: f64,
    pub vibrations: f64,
    pub smoothing: f64,
    pub logs: Vec<String>,
}

/// Compute normalized Welch PSD directly in-process via `k2pa::shaper::calc_freq_response`.
pub fn compute_normalized_psd(
    axis_name: &str,
    samples: &[[f64; 4]],
) -> Result<CalibrationData, String> {
    let mut cd = calc_freq_response(Some(axis_name.to_string()), samples).ok_or_else(|| {
        format!("insufficient accelerometer samples ({}) for Welch PSD", samples.len())
    })?;
    cd.normalize_to_frequencies();
    Ok(cd)
}

/// Auto-tune the optimal Klipper input shaper (`zv`, `mzv`, `ei`, `2hump_ei`, `3hump_ei`)
/// for an axis directly in-process via `k2pa::shaper::find_best_shaper`!
pub fn calibrate_shaper_from_samples(
    axis: &str,
    samples: &[[f64; 4]],
    scv: f64,
    max_smoothing: Option<f64>,
    shapers: Option<&[String]>,
    damping_ratio: Option<f64>,
) -> Result<(ShaperAxisFit, CalibrationData, FindBestOutput), String> {
    let cd = compute_normalized_psd(axis, samples)?;
    let axis_psd = match axis.to_ascii_lowercase().as_str() {
        "x" => cd.psd_x.clone(),
        "y" => cd.psd_y.clone(),
        _ => cd.psd_sum.clone(),
    };
    let dataset = DatasetPsd {
        name: Some(axis.to_string()),
        freq_bins: cd.freq_bins.clone(),
        psd_sum: axis_psd,
    };
    let out = find_best_shaper(
        &[dataset],
        shapers,
        Some(damping_ratio.unwrap_or(DEFAULT_DAMPING_RATIO)),
        scv,
        &ShaperFreqsSpec::default(),
        max_smoothing,
        None,
        None,
        None,
    )?;
    let best_idx = out
        .best_index
        .ok_or_else(|| format!("k2pa::shaper found no valid shaper candidate for axis {axis}"))?;
    let best: &CalibrationResult = &out.all_shapers[best_idx];
    let fit = ShaperAxisFit {
        axis: axis.to_ascii_lowercase(),
        recommended_shaper: best.name.clone(),
        recommended_freq_hz: round_n(best.freq, 1),
        max_accel: (best.max_accel / 100.0).round() * 100.0,
        vibrations: best.vibrs,
        smoothing: best.smoothing,
        logs: out.logs.clone(),
    };
    Ok((fit, cd, out))
}

/// Fit a single named shaper directly via `k2pa::shaper::fit_shaper`.
pub fn fit_single_shaper_in_process(
    shaper_name: &str,
    freq_bins: Vec<f64>,
    psd: Vec<f64>,
    scv: f64,
    max_smoothing: Option<f64>,
) -> Result<CalibrationResult, String> {
    let ds = DatasetPsd {
        name: Some(shaper_name.to_string()),
        freq_bins,
        psd_sum: psd,
    };
    let (selected, _) = fit_shaper(
        shaper_name,
        &[ds],
        &ShaperFreqsSpec::default(),
        Some(DEFAULT_DAMPING_RATIO),
        scv,
        max_smoothing,
        None,
        None,
        None,
    )?;
    Ok(selected)
}

/// Generate `TEST_RESONANCES` oscillating waypoints (`freq_start..=freq_end` at `hz_per_sec`
/// and `accel_per_hz`) around `center_xy` along `axis_vec`.
pub fn generate_resonance_sweep_moves(
    center_xy: (f64, f64),
    axis_vec: (f64, f64),
    freq_start: f64,
    freq_end: f64,
    accel_per_hz: f64,
    hz_per_sec: f64,
) -> Vec<(f64, f64, f64, f64)> {
    // Returns Vec<(target_x, target_y, velocity_mm_s, accel_mm_s2)>
    let norm = (axis_vec.0 * axis_vec.0 + axis_vec.1 * axis_vec.1).sqrt().max(1e-9);
    let ux = axis_vec.0 / norm;
    let uy = axis_vec.1 / norm;
    let mut freq = freq_start.max(5.0);
    let mut sign = 1.0f64;
    let mut out = Vec::new();
    while freq <= freq_end + 1e-9 {
        let t_seg = 0.25 / freq;
        let accel = accel_per_hz * freq;
        let max_v = accel * t_seg;
        let l = 0.5 * accel * t_seg * t_seg;
        let dx = sign * l * ux;
        let dy = sign * l * uy;
        out.push((center_xy.0 + dx, center_xy.1 + dy, max_v, accel));
        sign = -sign;
        freq += 2.0 * t_seg * hz_per_sec;
    }
    out
}

// ---- Load-Cell Pressure Advance (`pa_tester.py` + `pa_pressure_log.py`) ----

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PaStepResponseResult {
    pub status: String,
    pub force_sign: Option<i32>,
    pub overall_tau: Option<f64>,
    pub velocity_taus: Vec<(f64, f64)>,
    pub phase1_report: Vec<String>,
    pub phase2_report: Vec<String>,
}

/// Generate `TEST_PRESSURE_ADVANCE` extrude-only `(distance_mm, velocity_mm_s)` test moves,
/// including golden-ratio `segment_jitter` for K2's 50 ms burst-sampled strain gauge.
pub fn gen_pa_extruder_moves(
    slow_flow_mm3s: f64,
    high_flow_mm3s: f64,
    filament_diameter: f64,
    purge_length: f64,
    segment_time: f64,
    repetitions: usize,
    segment_jitter: f64,
    full_purge: bool,
    gen_force_sign_tail: bool,
) -> Result<Vec<(f64, f64)>, String> {
    if !(high_flow_mm3s > slow_flow_mm3s && slow_flow_mm3s > 0.0) {
        return Err("high_flow must be greater than slow_flow".into());
    }
    let area = PI * (filament_diameter * 0.5).powi(2);
    let slow_v = slow_flow_mm3s / area;
    let fast_v = high_flow_mm3s / area;
    let slow_d = slow_v * segment_time;
    let fast_d = fast_v * segment_time;

    let mut moves = Vec::with_capacity(repetitions * 2 + 4);
    if full_purge {
        moves.push((purge_length, fast_v));
    } else {
        moves.push((fast_d, fast_v));
    }
    if segment_jitter <= 0.0 {
        for _ in 0..repetitions {
            moves.push((slow_d, slow_v));
            moves.push((fast_d, fast_v));
        }
    } else {
        const PHI_CONJ: f64 = 0.618_033_988_7;
        for i in 0..repetitions {
            let js = segment_jitter * (((2 * i) as f64 * PHI_CONJ) % 1.0);
            let jf = segment_jitter * (((2 * i + 1) as f64 * PHI_CONJ) % 1.0);
            moves.push((slow_v * (segment_time + js), slow_v));
            moves.push((fast_v * (segment_time + jf), fast_v));
        }
    }
    if gen_force_sign_tail {
        let med_v = 0.5 * (slow_v + fast_v);
        moves.push((med_v * segment_time, med_v));
        moves.push((slow_d, slow_v));
    }
    Ok(moves)
}

/// Execute `pa_tester` `METHOD=step_response` directly in-process via `k2pa::step_response::run`!
pub fn solve_pa_step_response_in_process(
    samples: Vec<[f64; 2]>,
    moves: Vec<[f64; 4]>,
    filter_window: f64,
    max_fit_mse: f64,
    max_start_gap: f64,
    force_sign: i32,
    skip_bookend_moves: bool,
    use_scipy: bool,
) -> Result<PaStepResponseResult, String> {
    let raw = run_step_response(StepResponseInput {
        samples,
        moves,
        filter_window,
        max_fit_mse,
        max_start_gap,
        start_time_span: 0.04,
        force_sign,
        skip_bookend_moves,
        use_scipy,
    })?;
    let status = pa_json_field(&raw, "status")
        .and_then(pa_json_str)
        .unwrap_or("error")
        .to_string();
    let fsign = pa_json_field(&raw, "force_sign").and_then(|v| match v {
        PaJson::Int(i) => Some(*i as i32),
        _ => None,
    });
    let overall_tau = pa_json_field(&raw, "overall_tau").and_then(pa_json_f64);
    let mut velocity_taus = Vec::new();
    if let Some(PaJson::List(pairs)) = pa_json_field(&raw, "velocity_taus") {
        for item in pairs {
            if let PaJson::List(ab) = item {
                if ab.len() == 2 {
                    if let (Some(v), Some(tau)) = (pa_json_f64(&ab[0]), pa_json_f64(&ab[1])) {
                        velocity_taus.push((v, tau));
                    }
                }
            }
        }
    }
    let extract_lines = |key: &str| -> Vec<String> {
        match pa_json_field(&raw, key) {
            Some(PaJson::List(lines)) => lines
                .iter()
                .filter_map(|l| pa_json_str(l).map(|s| s.to_string()))
                .collect(),
            _ => Vec::new(),
        }
    };
    Ok(PaStepResponseResult {
        status,
        force_sign: fsign,
        overall_tau,
        velocity_taus,
        phase1_report: extract_lines("phase1_report"),
        phase2_report: extract_lines("phase2_report"),
    })
}

/// Evaluate one `METHOD=search_overshoot` trial directly via `k2pa::search_overshoot::run_overshoot_eval`.
pub fn evaluate_pa_overshoot_trial_in_process(
    samples: Vec<[f64; 2]>,
    moves: Vec<[f64; 4]>,
    smooth_time: f64,
    filter_window: f64,
    force_sign: f64,
) -> Result<bool, String> {
    let res = run_overshoot_eval(OvershootEvalInput {
        samples,
        moves,
        smooth_time,
        filter_window,
        force_sign,
    });
    let status = pa_json_field(&res, "status")
        .and_then(pa_json_str)
        .unwrap_or("error");
    if status != "ok" {
        return Err(format!("overshoot evaluation failed: {status}"));
    }
    Ok(pa_json_field(&res, "overshoot")
        .and_then(pa_json_bool)
        .unwrap_or(false))
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PaOvershootSearchResult {
    pub detected_pa: f64,
    pub corrected_pa: f64,
    pub ci90: (f64, f64),
    pub trials: usize,
}

/// Bayesian `PaPosterior` + simulation-corrected PA solver calling `k2pa::search_overshoot` directly.
pub fn finalize_pa_overshoot_search(
    pa_min: f64,
    pa_max: f64,
    observations: &[(f64, bool)],
    smooth_time: f64,
    filter_window: f64,
    slow_velocity: f64,
    fast_velocity: f64,
    accel: f64,
    use_scipy: bool,
) -> Result<PaOvershootSearchResult, String> {
    let mut post = PaPosterior::new(pa_min, pa_max);
    if post.pa_grid.is_empty() {
        return Err("empty PA grid (pa_min >= pa_max)".into());
    }
    for &(pa, ov) in observations {
        post.update(pa, ov);
    }
    let detected = post.median();
    let ci90 = post.ci(0.90);
    let corrected = find_corrected_pa(
        detected,
        smooth_time,
        filter_window,
        slow_velocity,
        fast_velocity,
        accel,
        use_scipy,
    );
    Ok(PaOvershootSearchResult {
        detected_pa: detected,
        corrected_pa: corrected,
        ci90,
        trials: observations.len(),
    })
}

/// Detect load-cell force sign from two trailing constant-velocity moves (`k2pa::step_response`).
pub fn detect_pa_force_sign_in_process(samples: &[(f64, f64)], moves: &[[f64; 4]]) -> Option<i32> {
    let mv: Vec<PaMoveData> = moves.iter().copied().map(PaMoveData::from).collect();
    detect_force_sign(samples, &mv)
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StaticPaSaveEvaluation {
    pub plausible: bool,
    pub raw_pa: f64,
    pub spread: f64,
    pub scale: f64,
    pub scaled_pa: f64,
    pub reason: Option<String>,
}

/// Port of `_PA_STATIC_SAVE` (`PA_CAL_STATIC`): checks `min_pa..=max_pa` and step `max_spread`
/// and applies per-material / nozzle-diameter chute-to-bed scaling (`PLA=1.34`, `PETG=1.13`, `>0.48mm=1.00`).
pub fn evaluate_pa_cal_static_result(
    raw_pa: f64,
    per_velocity_taus: &[f64],
    material: &str,
    nozzle_diameter: f64,
    min_pa: f64,
    max_pa: f64,
    max_spread: f64,
) -> StaticPaSaveEvaluation {
    let spread = if per_velocity_taus.len() > 1 {
        sample_range(per_velocity_taus)
    } else {
        0.0
    };
    let scale = prior_pa_scale(material, nozzle_diameter, None);
    let scaled_pa = round_n(raw_pa * scale, 4);
    if !(min_pa..=max_pa).contains(&raw_pa) {
        return StaticPaSaveEvaluation {
            plausible: false,
            raw_pa,
            spread,
            scale,
            scaled_pa,
            reason: Some(format!(
                "measured PA {raw_pa:.4} outside plausible [{min_pa:.3}, {max_pa:.3}]"
            )),
        };
    }
    if spread > max_spread {
        return StaticPaSaveEvaluation {
            plausible: false,
            raw_pa,
            spread,
            scale,
            scaled_pa,
            reason: Some(format!(
                "step spread {spread:.4} exceeds max_spread {max_spread:.4}"
            )),
        };
    }
    StaticPaSaveEvaluation {
        plausible: true,
        raw_pa,
        spread,
        scale,
        scaled_pa,
        reason: None,
    }
}

/// In-memory & CSV `PA_CAL_RUN` / `PA_CAL_ANALYZE` strain-gauge logger calling `k2pa::cal_run`
/// directly in-process!
#[derive(Debug, Clone, Default)]
pub struct PaPressureLogDriver {
    pub out_dir: PathBuf,
    pub samples: Vec<(f64, f64)>,
    pub moves: Vec<CalRunExtruderMove>,
    pub marks: Vec<(f64, String)>,
    pub last_result: JsonValue,
}

impl PaPressureLogDriver {
    pub fn new(out_dir: impl Into<PathBuf>) -> Self {
        Self {
            out_dir: out_dir.into(),
            samples: Vec::new(),
            moves: Vec::new(),
            marks: Vec::new(),
            last_result: json!({}),
        }
    }

    pub fn clear(&mut self) {
        self.samples.clear();
        self.moves.clear();
        self.marks.clear();
    }

    pub fn record_mark(&mut self, print_time: f64, label: impl Into<String>) {
        self.marks.push((print_time, label.into()));
    }

    pub fn analyze_in_memory(&mut self) -> Result<JsonValue, String> {
        let (blocks, dry) = cal_run_analyse(&self.samples, &self.moves, &self.marks)?;
        let res = cal_run_recommend(blocks, dry)?;
        let val = pa_json_to_serde(&res);
        self.last_result = val.clone();
        Ok(val)
    }

    pub fn analyze_csv_dir(&mut self, name: &str) -> Result<JsonValue, String> {
        let (p, m, mk) = cal_run_load(&self.out_dir, name)?;
        let (blocks, dry) = cal_run_analyse(&p, &m, &mk)?;
        let res = cal_run_recommend(blocks, dry)?;
        let val = pa_json_to_serde(&res);
        self.last_result = val.clone();
        Ok(val)
    }
}

// ============================================================================
// 4. Nozzle-Camera Vision Calibration (`k2vision` In-Process) & Belt Tensioners
// ============================================================================

pub const FILAMENT_AREA_175: f64 = PI * (1.75 * 0.5) * (1.75 * 0.5);

/// OrcaSlicer stadium bead cross-section area for line `width` and layer `height`.
#[inline]
pub fn extrusion_area(width: f64, height: f64) -> f64 {
    (width - height) * height + PI * (height * 0.5).powi(2)
}

#[inline]
pub fn line_e_per_mm(width: f64, height: f64, flow_ratio: f64) -> f64 {
    extrusion_area(width, height) / FILAMENT_AREA_175 * flow_ratio
}

/// Chute-to-bed PA scale prior (`k2_nozzle_cam._prior_pa_scale`).
pub fn prior_pa_scale(
    material: &str,
    nozzle_d: f64,
    custom_material_scales: Option<&BTreeMap<String, f64>>,
) -> f64 {
    if nozzle_d > 0.48 {
        return 1.00;
    }
    let upper = material.trim().to_ascii_uppercase();
    if let Some(map) = custom_material_scales {
        if let Some(&s) = map.get(&upper) {
            return s;
        }
    }
    match upper.as_str() {
        "PLA" => 1.34,
        "PETG" => 1.32,
        _ => 1.00,
    }
}

/// Auto-select nested PA hairpin print speed from load-cell volumetric flow cap (`mm^3/s`).
#[inline]
pub fn auto_nested_pa_speed(bead_area_mm2: f64, flow_cap_mm3s: Option<f64>) -> f64 {
    let q_budget = match flow_cap_mm3s {
        Some(cap) if cap > 4.0 => (0.85 * cap).min(22.0),
        _ => 18.0,
    };
    round_n((q_budget / bead_area_mm2.max(0.02)).clamp(45.0, 95.0), 1)
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FusedPaSweepPlan {
    pub pas: Vec<f64>,
    pub step: f64,
    pub start: f64,
    pub prior_pa: Option<f64>,
    pub prior_scale: Option<f64>,
    pub print_speed_mm_s: f64,
    pub print_flow_mm3s: f64,
}

/// Plan the optical PA sweep `[START .. START + (COUNT-1)*STEP]` and print speed by fusing
/// load-cell volumetric flow cap + load-cell `step_response` raw PA prior (`NOZZLE_CAM_PA_FUSED`).
pub fn plan_fused_pa_sweep(
    mode: PaMode,
    nozzle_d: f64,
    material: &str,
    count: usize,
    loadcell_pa_raw: Option<f64>,
    loadcell_flow_cap: Option<f64>,
    explicit_start: Option<f64>,
    explicit_step: Option<f64>,
    explicit_speed: Option<f64>,
    slot_default_pa: Option<f64>,
) -> FusedPaSweepPlan {
    let count = count.clamp(3, 11);
    let w_line = round_n((1.15 * nozzle_d).max(0.48), 2);
    let e_h = round_n(
        (if nozzle_d <= 0.45 {
            0.50 * nozzle_d
        } else {
            0.45 * nozzle_d
        })
        .clamp(0.16, 0.44),
        2,
    );
    let bead_area = extrusion_area(w_line, e_h);
    let print_speed = match explicit_speed {
        Some(v) => v,
        None => match mode {
            PaMode::Nested => auto_nested_pa_speed(bead_area, loadcell_flow_cap),
            PaMode::Chevron => 120.0,
        },
    };

    let (prior_pa, prior_scale, step, start) = if let Some(pa_raw) = loadcell_pa_raw {
        let scale = prior_pa_scale(material, nozzle_d, None);
        let prior = (pa_raw * scale).clamp(0.008, 0.16);
        let stp = explicit_step.unwrap_or_else(|| round_n(prior * 0.25, 4).clamp(0.006, 0.015));
        let strt = explicit_start
            .unwrap_or_else(|| round_n(prior - stp * ((count / 2) as f64), 4).max(0.0));
        (Some(prior), Some(scale), stp, strt)
    } else {
        let default_step = if nozzle_d >= 0.6 { 0.008 } else { 0.015 };
        let stp = explicit_step.unwrap_or(default_step);
        let centre = slot_default_pa.unwrap_or(if nozzle_d >= 0.6 { 0.025 } else { 0.044 });
        let strt = explicit_start
            .unwrap_or_else(|| round_n(centre - stp * ((count / 2) as f64), 4).max(0.0));
        (None, None, stp, strt)
    };

    let pas: Vec<f64> = (0..count)
        .map(|i| round_n(start + (i as f64) * step, 4))
        .collect();
    FusedPaSweepPlan {
        pas,
        step,
        start,
        prior_pa,
        prior_scale,
        print_speed_mm_s: print_speed,
        print_flow_mm3s: round_n(print_speed * bead_area, 1),
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PaFusionDiagnostics {
    pub measured_width_mm: Option<f64>,
    pub squish_ratio: Option<f64>,
    pub est_z_error_mm: Option<f64>,
    pub empirical_scale: Option<f64>,
    pub sensor_agreement: Option<String>,
}

/// Evaluate self-calibrated optical bead-width Z-squish diagnostics and load-cell/optical
/// sensor-fusion agreement (`k2_nozzle_cam._run_pa_cal`).
pub fn evaluate_optical_squish_and_fusion(
    res: &PaSweepResult,
    nozzle_d: f64,
    flow_ratio: f64,
    loadcell_pa_raw: Option<f64>,
) -> PaFusionDiagnostics {
    let w_line = round_n((1.15 * nozzle_d).max(0.48), 2);
    let e_h = round_n(
        (if nozzle_d <= 0.45 {
            0.50 * nozzle_d
        } else {
            0.45 * nozzle_d
        })
        .clamp(0.16, 0.44),
        2,
    );
    let lz = round_n(
        (e_h - if nozzle_d <= 0.45 { 0.01 } else { 0.0 }).max(0.14),
        2,
    );

    let mut widths_mm: Vec<f64> = res
        .candidates
        .iter()
        .filter(|c| c.valid && c.steady_width_px > 2.0)
        .filter_map(|c| {
            c.px_per_mm
                .filter(|&ppm| ppm > 5.0)
                .map(|ppm| c.steady_width_px / ppm)
        })
        .collect();
    widths_mm.sort_by(|a, b| a.total_cmp(b));

    let (measured_width_mm, squish_ratio, est_z_error_mm) = if !widths_mm.is_empty() {
        let mw = median_f64(&widths_mm);
        let sq = mw / w_line;
        let eff_flow = if nozzle_d <= 0.45 {
            flow_ratio.max(1.00)
        } else {
            flow_ratio
        };
        let est_z_actual = (e_h * eff_flow) * (w_line / mw);
        (
            Some(round_n(mw, 3)),
            Some(round_n(sq, 3)),
            Some(round_n(est_z_actual - lz, 3)),
        )
    } else {
        (None, None, None)
    };

    let (empirical_scale, sensor_agreement) = match (loadcell_pa_raw, res.ok) {
        (Some(raw), true) if raw > 1e-6 => {
            let emp = res.best_pa / raw;
            let agr = if (0.65..=1.65).contains(&emp) {
                "strong"
            } else if (0.45..=2.25).contains(&emp) {
                "moderate"
            } else {
                "divergent"
            };
            (Some(round_n(emp, 3)), Some(agr.to_string()))
        }
        _ => (None, None),
    };

    PaFusionDiagnostics {
        measured_width_mm,
        squish_ratio,
        est_z_error_mm,
        empirical_scale,
        sensor_agreement,
    }
}

/// Injectable frame acquisition trait so `K2NozzleCamDriver` uses `k2vision::v4l2::MjpegCamera`
/// + `NozzleCamPower` (`PF2` / `gpio162`) on real hardware and synthetic `RgbImage`s in tests.
pub trait NozzleCamFrameSource {
    fn capture_rgb_at(
        &mut self,
        bed_x: f64,
        bed_y: f64,
        z_mm: f64,
        opts: &CaptureOptions,
        out_jpeg_path: Option<&Path>,
    ) -> Result<RgbImage, String>;
}

/// Real V4L2 MJPEG nozzle-camera source backed directly by `k2vision::{gpio, v4l2, img}`.
#[derive(Debug, Clone)]
pub struct V4l2NozzleCamSource {
    pub gpio_value_path: PathBuf,
    pub v4l_by_id_dir: PathBuf,
    pub explicit_device: Option<String>,
}

impl Default for V4l2NozzleCamSource {
    fn default() -> Self {
        Self {
            gpio_value_path: PathBuf::from(DEFAULT_GPIO_VALUE),
            v4l_by_id_dir: PathBuf::from(DEFAULT_V4L_BY_ID_DIR),
            explicit_device: None,
        }
    }
}

impl NozzleCamFrameSource for V4l2NozzleCamSource {
    fn capture_rgb_at(
        &mut self,
        _bed_x: f64,
        _bed_y: f64,
        _z_mm: f64,
        opts: &CaptureOptions,
        out_jpeg_path: Option<&Path>,
    ) -> Result<RgbImage, String> {
        let dev = match &self.explicit_device {
            Some(d) => d.clone(),
            None => wait_for_sub_camera(
                &self.v4l_by_id_dir,
                Duration::from_millis(opts.timeout_ms.max(500) as u64),
            )
            .map_err(|e| format!("nozzle camera did not enumerate: {e}"))?
            .to_string_lossy()
            .into_owned(),
        };
        let mut cam = MjpegCamera::open(&dev, opts).map_err(|e| format!("open {dev}: {e}"))?;
        let frame = cam
            .grab_mjpeg(opts.warmup_frames, opts.timeout_ms)
            .map_err(|e| format!("grab frame from {dev}: {e}"))?;
        drop(cam);
        if let Some(out_p) = out_jpeg_path {
            if let Some(parent) = out_p.parent() {
                let _ = fs::create_dir_all(parent);
            }
            fs::write(out_p, &frame.mjpeg)
                .map_err(|e| format!("write {}: {e}", out_p.display()))?;
        }
        decode_jpeg(&frame.mjpeg).map_err(|e| format!("decode captured MJPEG: {e}"))
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct K2NozzleCamConfig {
    pub gpio_value_path: PathBuf,
    pub output_dir: PathBuf,
    pub offset_x: f64,
    pub offset_y: f64,
    pub capture_z: f64,
    pub px_per_mm: f64,
    pub flip_x: bool,
    pub flip_y: bool,
    pub width: u32,
    pub height: u32,
    pub warmup_frames: u32,
    pub bed_min_x: f64,
    pub bed_max_x: f64,
    pub bed_min_y: f64,
    pub bed_max_y: f64,
}

impl Default for K2NozzleCamConfig {
    fn default() -> Self {
        Self {
            gpio_value_path: PathBuf::from(DEFAULT_GPIO_VALUE),
            output_dir: PathBuf::from("/mnt/UDISK/printer_data_mainline/config/nozzle_cam"),
            offset_x: -0.25,
            offset_y: -20.80,
            capture_z: 12.0,
            px_per_mm: 48.5,
            flip_x: false,
            flip_y: false,
            width: 1600,
            height: 1200,
            warmup_frames: 10,
            bed_min_x: 5.0,
            bed_max_x: 345.0,
            bed_min_y: 5.0,
            bed_max_y: 345.0,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PostPrintSurfaceAuditResult {
    pub ok: bool,
    pub image_path: String,
    pub bed_x_mm: f64,
    pub bed_y_mm: f64,
    pub top_z_mm: f64,
    pub capture_z_mm: f64,
    pub foreground_coverage: f64,
    pub mean_luma: f64,
    pub rms_contrast: f64,
    pub gradient_sharpness: f64,
    pub dark_gap_fraction: f64,
    pub specular_ridge_fraction: f64,
    pub fusion_score: f64,
    pub verdict: String,
}

/// Analyze a `1600x1200` coaxial-LED down-facing microscope image of a finished top surface
/// (`Z_cam = top_z + 12.0 mm`), isolating illuminated top-surface plastic from surrounding air/holes
/// via morphological envelope gating so narrow top features (e.g. Benchy chimney) and wide flat
/// skins are scored consistently.
pub fn analyze_post_print_top_surface(
    img: &RgbImage,
    bed_x_mm: f64,
    bed_y_mm: f64,
    top_z_mm: f64,
    capture_z_mm: f64,
    image_path: &str,
) -> PostPrintSurfaceAuditResult {
    let w = img.width;
    let h = img.height;
    if w < 32 || h < 32 {
        return PostPrintSurfaceAuditResult {
            ok: false,
            image_path: image_path.to_string(),
            bed_x_mm: round_n(bed_x_mm, 2),
            bed_y_mm: round_n(bed_y_mm, 2),
            top_z_mm: round_n(top_z_mm, 2),
            capture_z_mm: round_n(capture_z_mm, 2),
            foreground_coverage: 0.0,
            mean_luma: 0.0,
            rms_contrast: 0.0,
            gradient_sharpness: 0.0,
            dark_gap_fraction: 0.0,
            specular_ridge_fraction: 0.0,
            fusion_score: 0.0,
            verdict: "invalid_frame".to_string(),
        };
    }

    let luma = img.to_luma();
    let r_morph = (w.min(h) / 140).clamp(3, 9);
    let close_env = luma.close_gray(r_morph);
    let open_env = luma.open_gray(r_morph);

    let x0 = w / 5;
    let x1 = w - w / 5;
    let y0 = h / 5;
    let y1 = h - h / 5;
    let roi_total = ((x1 - x0) * (y1 - y0)).max(1);

    let mut env_vals = Vec::with_capacity(roi_total / 4 + 16);
    for y in (y0..y1).step_by(2) {
        for x in (x0..x1).step_by(2) {
            env_vals.push(close_env.data[y * w + x]);
        }
    }
    env_vals.sort_by(|a, b| a.total_cmp(b));
    let p95_env = env_vals
        .get((env_vals.len() * 19) / 20)
        .copied()
        .unwrap_or(0.0);
    // Coaxial ring LEDs at `Z_cam = top_z + 12 mm` illuminate the in-focus `top_z` plane >2x brighter
    // than lower stepped decks/roofs (`>= 18 mm` away); `0.76 * p95_env` isolates the true top plane.
    let fg_thresh = (0.76 * p95_env).max(32.0);

    // Build foreground mask and erode by `r_edge` so outer perimeter edges / intentional holes
    // are not misclassified as inter-track under-extrusion trenches.
    let mut fg_mask = vec![false; w * h];
    let mut fg_raw_count = 0usize;
    for y in y0..y1 {
        for x in x0..x1 {
            if close_env.data[y * w + x] >= fg_thresh {
                fg_mask[y * w + x] = true;
                fg_raw_count += 1;
            }
        }
    }
    let r_edge = (r_morph / 2).max(2);
    let mut interior_pts = Vec::with_capacity(fg_raw_count);
    for y in (y0 + r_edge)..(y1.saturating_sub(r_edge)) {
        for x in (x0 + r_edge)..(x1.saturating_sub(r_edge)) {
            let idx = y * w + x;
            if fg_mask[idx]
                && fg_mask[idx - r_edge]
                && fg_mask[idx + r_edge]
                && fg_mask[(y - r_edge) * w + x]
                && fg_mask[(y + r_edge) * w + x]
            {
                interior_pts.push((x, y));
            }
        }
    }

    let coverage = (fg_raw_count as f64) / (roi_total as f64);
    if interior_pts.len() < 80 || p95_env < 32.0 {
        let stats = luma.frame_stats();
        return PostPrintSurfaceAuditResult {
            ok: false,
            image_path: image_path.to_string(),
            bed_x_mm: round_n(bed_x_mm, 2),
            bed_y_mm: round_n(bed_y_mm, 2),
            top_z_mm: round_n(top_z_mm, 2),
            capture_z_mm: round_n(capture_z_mm, 2),
            foreground_coverage: round_n(coverage, 4),
            mean_luma: round_n(stats.mean_luma, 2),
            rms_contrast: 0.0,
            gradient_sharpness: 0.0,
            dark_gap_fraction: 0.0,
            specular_ridge_fraction: 0.0,
            fusion_score: 0.0,
            verdict: "low_contrast_or_out_of_fov".to_string(),
        };
    }

    let n = interior_pts.len() as f64;
    let mut fg_lumas: Vec<f32> = interior_pts
        .iter()
        .map(|&(x, y)| luma.data[y * w + x])
        .collect();
    fg_lumas.sort_by(|a, b| a.total_cmp(b));
    let p50_fg = fg_lumas[fg_lumas.len() / 2] as f64;
    // Clamp the trench ceiling to `1.08 * p50_fg` so coaxial-LED specular glints (240..255) on
    // glossy filament cannot drag `close_env` upward and misclassify normal diffuse plastic
    // (`v ~ p50_fg`) as dark under-extrusion trenches, while keeping full sensitivity to dark gaps.
    let ce_cap = (1.08 * p50_fg).max(26.0);
    let gap_luma_cap = 0.68 * p50_fg;
    // Floor `open_env` at `0.85 * p50_fg` so dark micro-texture or perimeter bore edges cannot
    // inflate `ridge_rel` on normal diffuse plastic, and require genuinely bright specular ridges.
    let oe_floor = (0.85 * p50_fg).max(26.0);
    let ridge_luma_min = (p50_fg + 78.0).max(175.0);

    let mut sum_l = 0.0f64;
    let mut sum_l2 = 0.0f64;
    let mut sum_grad = 0.0f64;
    let mut gap_cnt = 0usize;
    let mut ridge_cnt = 0usize;

    for &(x, y) in &interior_pts {
        let idx = y * w + x;
        let v = luma.data[idx] as f64;
        let ce = (close_env.data[idx] as f64).min(ce_cap).max(26.0);
        let oe = (open_env.data[idx] as f64).max(oe_floor);
        sum_l += v;
        sum_l2 += v * v;
        let gx = (luma.data[idx + 1] - luma.data[idx - 1]).abs() as f64 * 0.5;
        let gy = (luma.data[(y + 1) * w + x] - luma.data[(y - 1) * w + x]).abs() as f64 * 0.5;
        sum_grad += gx.hypot(gy);

        let trench_rel = (ce - v) / ce;
        let ridge_rel = (v - oe) / oe;
        if trench_rel >= 0.34 && v < gap_luma_cap {
            gap_cnt += 1;
        }
        if ridge_rel >= 0.42 && v >= ridge_luma_min {
            ridge_cnt += 1;
        }
    }

    let mean_luma = sum_l / n;
    let rms_contrast = ((sum_l2 / n) - mean_luma * mean_luma).max(0.0).sqrt();
    let grad_sharp = sum_grad / n;
    let gap_frac = (gap_cnt as f64) / n;
    let ridge_frac = (ridge_cnt as f64) / n;
    let fusion_score = (1.0 - (3.2 * gap_frac + 1.8 * ridge_frac)).clamp(0.0, 1.0);
    let verdict = if gap_frac >= 0.10 {
        "under_extruded_gaps"
    } else if ridge_frac >= 0.14 {
        "over_extruded_ridges"
    } else {
        "well_fused"
    };

    PostPrintSurfaceAuditResult {
        ok: true,
        image_path: image_path.to_string(),
        bed_x_mm: round_n(bed_x_mm, 2),
        bed_y_mm: round_n(bed_y_mm, 2),
        top_z_mm: round_n(top_z_mm, 2),
        capture_z_mm: round_n(capture_z_mm, 2),
        foreground_coverage: round_n(coverage, 4),
        mean_luma: round_n(mean_luma, 2),
        rms_contrast: round_n(rms_contrast, 2),
        gradient_sharpness: round_n(grad_sharp, 3),
        dark_gap_fraction: round_n(gap_frac, 4),
        specular_ridge_fraction: round_n(ridge_frac, 4),
        fusion_score: round_n(fusion_score, 3),
        verdict: verdict.to_string(),
    }
}

#[derive(Debug, Clone)]
pub struct K2NozzleCamDriver {
    pub cfg: K2NozzleCamConfig,
    pub last_snapshot: Option<FrameStats>,
    pub last_focus: Option<FocusSweepResult>,
    pub last_offset: Option<OffsetCalResult>,
    pub last_pa: Option<PaSweepResult>,
    pub last_flow: Option<FlowSweepResult>,
    pub smart_prime_plan: Option<SmartPrimePlan>,
    pub last_smart_prime: Option<SmartPrimeCalSummary>,
    pub last_surface_audit: Option<PostPrintSurfaceAuditResult>,
}

impl K2NozzleCamDriver {
    pub fn new(cfg: K2NozzleCamConfig) -> Self {
        Self {
            cfg,
            last_snapshot: None,
            last_focus: None,
            last_offset: None,
            last_pa: None,
            last_flow: None,
            smart_prime_plan: None,
            last_smart_prime: None,
            last_surface_audit: None,
        }
    }

    pub fn get_status(&self) -> JsonValue {
        json!({
            "offset_x": self.cfg.offset_x,
            "offset_y": self.cfg.offset_y,
            "capture_z": self.cfg.capture_z,
            "px_per_mm": self.cfg.px_per_mm,
            "last_snapshot": self.last_snapshot,
            "last_focus": self.last_focus,
            "last_offset": self.last_offset,
            "last_pa": self.last_pa,
            "last_flow": self.last_flow,
            "smart_prime_plan": self.smart_prime_plan,
            "last_smart_prime": self.last_smart_prime,
            "last_surface_audit": self.last_surface_audit,
        })
    }

    /// Nozzle XY coordinates placing the camera optical axis directly over `(bed_x, bed_y)`.
    #[inline]
    pub fn camera_nozzle_xy(&self, bed_x: f64, bed_y: f64) -> (f64, f64) {
        (
            (bed_x + self.cfg.offset_x).clamp(self.cfg.bed_min_x, self.cfg.bed_max_x),
            (bed_y + self.cfg.offset_y).clamp(self.cfg.bed_min_y, self.cfg.bed_max_y),
        )
    }

    /// `NOZZLE_CAM_POWER_OFF`: drive active-low `PF2` (`gpio162`) high (`1\n`) if present.
    pub fn power_off(&self) -> Result<(), String> {
        if self.cfg.gpio_value_path.exists() {
            NozzleCamPower::turn_off_path(&self.cfg.gpio_value_path).map_err(|e| {
                format!(
                    "failed to power off nozzle camera {}: {e}",
                    self.cfg.gpio_value_path.display()
                )
            })?;
        }
        Ok(())
    }

    fn acquire_power_guard(&self, keep_on: bool) -> Result<Option<NozzleCamPower>, String> {
        if self.cfg.gpio_value_path.exists() {
            let guard = NozzleCamPower::turn_on(&self.cfg.gpio_value_path, keep_on).map_err(|e| {
                format!(
                    "failed to power on nozzle camera {}: {e}",
                    self.cfg.gpio_value_path.display()
                )
            })?;
            Ok(Some(guard))
        } else {
            Ok(None)
        }
    }

    fn capture_opts(&self, warmup: Option<u32>, exposure: Option<i32>) -> CaptureOptions {
        CaptureOptions {
            width: self.cfg.width,
            height: self.cfg.height,
            warmup_frames: warmup.unwrap_or(self.cfg.warmup_frames),
            exposure,
            ..CaptureOptions::default()
        }
    }

    /// `NOZZLE_CAM_SNAPSHOT`: RAII power-gate `PF2`, capture frame, and compute `FrameStats`.
    pub fn snapshot(
        &mut self,
        source: &mut dyn NozzleCamFrameSource,
        bed_x: f64,
        bed_y: f64,
        z_mm: f64,
        name: &str,
        keep_power: bool,
        exposure: Option<i32>,
    ) -> Result<(FrameStats, PathBuf), String> {
        if name.is_empty() || name.contains('/') || name.contains("..") {
            return Err(format!("Invalid NAME '{name}'"));
        }
        let _power = self.acquire_power_guard(keep_power)?;
        let out_path = self.cfg.output_dir.join(format!("{name}.jpg"));
        let opts = self.capture_opts(None, exposure);
        let img = source.capture_rgb_at(bed_x, bed_y, z_mm, &opts, Some(&out_path))?;
        let stats = img.to_luma().frame_stats();
        self.last_snapshot = Some(stats.clone());
        Ok((stats, out_path))
    }

    /// `POST_PRINT_SURFACE_AUDIT`: capture 1 down-facing microscope frame at `capture_z_mm`
    /// (`top_z_mm + 12.0 mm`), score top-surface track fusion / gap / ridge fractions, save
    /// `<name>.jpg`, and power `PF2` immediately OFF via RAII guard.
    pub fn post_print_surface_audit(
        &mut self,
        source: &mut dyn NozzleCamFrameSource,
        bed_x: f64,
        bed_y: f64,
        top_z_mm: f64,
        capture_z_mm: f64,
        name: &str,
        exposure: Option<i32>,
    ) -> Result<PostPrintSurfaceAuditResult, String> {
        if name.is_empty() || name.contains('/') || name.contains("..") {
            return Err(format!("Invalid NAME '{name}'"));
        }
        if capture_z_mm < top_z_mm + 8.0 {
            return Err(format!(
                "Refusing surface audit: capture_z ({capture_z_mm:.2} mm) must stay >= top_z + 8.0 mm ({:.2} mm)",
                top_z_mm + 8.0
            ));
        }
        let _power = self.acquire_power_guard(false)?;
        let out_path = self.cfg.output_dir.join(format!("{name}.jpg"));
        let opts = self.capture_opts(None, exposure);
        let img = source.capture_rgb_at(bed_x, bed_y, capture_z_mm, &opts, Some(&out_path))?;
        let stats = img.to_luma().frame_stats();
        self.last_snapshot = Some(stats);
        let res = analyze_post_print_top_surface(
            &img,
            bed_x,
            bed_y,
            top_z_mm,
            capture_z_mm,
            &out_path.to_string_lossy(),
        );
        self.last_surface_audit = Some(res.clone());
        Ok(res)
    }

    /// `NOZZLE_CAM_FOCUS_SWEEP`: sweep `zs`, capture frames with single `PF2` power session,
    /// and score sharpness directly via `k2vision::calib::analyze_focus_samples`!
    pub fn focus_sweep(
        &mut self,
        source: &mut dyn NozzleCamFrameSource,
        bed_x: f64,
        bed_y: f64,
        zs: &[f64],
        exposure: Option<i32>,
    ) -> Result<FocusSweepResult, String> {
        if zs.is_empty() {
            return Err("ZS must list at least one Z height".into());
        }
        let _power = self.acquire_power_guard(false)?;
        let mut captured: Vec<(f64, String, RgbImage)> = Vec::with_capacity(zs.len());
        for (idx, &z) in zs.iter().enumerate() {
            let out_p = self.cfg.output_dir.join(format!("focus_z{z:.1}.jpg"));
            let opts = self.capture_opts(
                Some(if idx == 0 {
                    self.cfg.warmup_frames
                } else {
                    3
                }),
                exposure,
            );
            let img = source.capture_rgb_at(bed_x, bed_y, z, &opts, Some(&out_p))?;
            captured.push((z, out_p.to_string_lossy().into_owned(), img));
        }
        let refs: Vec<(f64, String, &RgbImage)> = captured
            .iter()
            .map(|(z, p, im)| (*z, p.clone(), im))
            .collect();
        let res = analyze_focus_samples(&refs);
        self.last_focus = Some(res.clone());
        Ok(res)
    }

    /// `NOZZLE_CAM_CALIBRATE_OFFSET`: detect 2 fiducial dots directly in-process via
    /// `k2vision::calib::calibrate_offset_two_dots` and update session `(offset_x, offset_y, px_per_mm)`.
    pub fn calibrate_offset(
        &mut self,
        source: &mut dyn NozzleCamFrameSource,
        center_xy: (f64, f64),
        spacing_mm: f64,
        z_mm: Option<f64>,
        exposure: Option<i32>,
    ) -> Result<OffsetCalResult, String> {
        if !(1.5..=14.0).contains(&spacing_mm) {
            return Err("SPACING must be within 1.5..=14.0 mm".into());
        }
        let z_cap = z_mm.unwrap_or(self.cfg.capture_z);
        let dot1 = (center_xy.0 - 0.5 * spacing_mm, center_xy.1);
        let dot2 = (center_xy.0 + 0.5 * spacing_mm, center_xy.1);
        let cam_nozzle_pos = self.camera_nozzle_xy(center_xy.0, center_xy.1);

        let _power = self.acquire_power_guard(false)?;
        let img_p = self.cfg.output_dir.join("offset_dots.jpg");
        let opts = self.capture_opts(None, exposure);
        let img =
            source.capture_rgb_at(center_xy.0, center_xy.1, z_cap, &opts, Some(&img_p))?;
        let res = calibrate_offset_two_dots(
            &img,
            dot1,
            dot2,
            cam_nozzle_pos,
            self.cfg.flip_x,
            self.cfg.flip_y,
            None,
        );
        if res.ok
            && res.offset_x_mm.abs() <= 35.0
            && res.offset_y_mm.abs() <= 35.0
            && (15.0..=200.0).contains(&res.px_per_mm)
        {
            self.cfg.offset_x = res.offset_x_mm;
            self.cfg.offset_y = res.offset_y_mm;
            self.cfg.px_per_mm = res.px_per_mm;
        }
        self.last_offset = Some(res.clone());
        Ok(res)
    }

    /// `NOZZLE_CAM_PA_CAL` / `NOZZLE_CAM_PA_FUSED`: capture each PA station under RAII `PF2`
    /// power guard and run `k2vision::pa::{analyze_pa_nested_single, analyze_pa_single, analyze_pa_sweep}`
    /// directly in-process!
    pub fn analyze_pa_stations(
        &mut self,
        source: &mut dyn NozzleCamFrameSource,
        mode: PaMode,
        apex_dir: ApexDir,
        nozzle_d: f64,
        flow_ratio: f64,
        stations: &[(f64, (f64, f64))],
        z_mm: Option<f64>,
        exposure: Option<i32>,
        loadcell_pa_raw: Option<f64>,
    ) -> Result<(PaSweepResult, PaFusionDiagnostics), String> {
        if stations.len() < 3 {
            return Err("PA sweep requires at least 3 stations".into());
        }
        let z_cap = z_mm.unwrap_or(self.cfg.capture_z);
        let pair_dy = round_n(4.0 * nozzle_d, 1).max(2.6);
        let fast_len = 10.0;

        let _power = self.acquire_power_guard(false)?;
        let mut cands = Vec::with_capacity(stations.len());
        for (idx, &(pa_val, (cx, cy))) in stations.iter().enumerate() {
            let img_p = self.cfg.output_dir.join(format!("pa_{pa_val:.4}.jpg"));
            let opts = self.capture_opts(
                Some(if idx == 0 {
                    self.cfg.warmup_frames
                } else {
                    3
                }),
                exposure,
            );
            let img = source.capture_rgb_at(cx, cy, z_cap, &opts, Some(&img_p))?;
            let path_str = img_p.to_string_lossy().into_owned();
            let metrics = match mode {
                PaMode::Chevron => analyze_pa_single(pa_val, &path_str, &img, apex_dir, None),
                PaMode::Nested => analyze_pa_nested_single(
                    pa_val,
                    &path_str,
                    &img,
                    pair_dy,
                    fast_len,
                    self.cfg.flip_y,
                    None,
                ),
            };
            cands.push(metrics);
        }
        let sweep = analyze_pa_sweep(cands);
        let diag = evaluate_optical_squish_and_fusion(&sweep, nozzle_d, flow_ratio, loadcell_pa_raw);
        self.last_pa = Some(sweep.clone());
        Ok((sweep, diag))
    }

    /// `NOZZLE_CAM_FLOW_CAL`: capture each flow station under RAII `PF2` power guard and run
    /// `k2vision::flow::{analyze_flow_lines_single, analyze_flow_patch_single, analyze_flow_sweep}`
    /// directly in-process!
    pub fn analyze_flow_stations(
        &mut self,
        source: &mut dyn NozzleCamFrameSource,
        mode: FlowMode,
        nozzle_d: f64,
        stations: &[(f64, (f64, f64))],
        z_mm: Option<f64>,
        exposure: Option<i32>,
    ) -> Result<FlowSweepResult, String> {
        if stations.len() < 3 {
            return Err("Flow sweep requires at least 3 stations".into());
        }
        let z_cap = z_mm.unwrap_or(self.cfg.capture_z);
        let pitch_mm = round_n(4.5 * nozzle_d, 1).max(2.0);
        let target_w = round_n((1.12 * nozzle_d).max(0.45), 2);
        let line_spacing = round_n((0.98 * nozzle_d).max(0.40), 2);

        let _power = self.acquire_power_guard(false)?;
        let mut cands = Vec::with_capacity(stations.len());
        for (idx, &(flow_val, (sx, sy))) in stations.iter().enumerate() {
            let img_p = self
                .cfg
                .output_dir
                .join(format!("flow_{flow_val:.3}.jpg"));
            let opts = self.capture_opts(
                Some(if idx == 0 {
                    self.cfg.warmup_frames
                } else {
                    3
                }),
                exposure,
            );
            let img = source.capture_rgb_at(sx, sy, z_cap, &opts, Some(&img_p))?;
            let path_str = img_p.to_string_lossy().into_owned();
            let metrics = match mode {
                FlowMode::Lines => analyze_flow_lines_single(
                    flow_val,
                    &path_str,
                    &img,
                    pitch_mm,
                    target_w,
                    RasterAxis::Auto,
                ),
                FlowMode::Patch => analyze_flow_patch_single(
                    flow_val,
                    &path_str,
                    &img,
                    line_spacing,
                    self.cfg.px_per_mm,
                    RasterAxis::Auto,
                ),
            };
            cands.push(metrics);
        }
        let res = analyze_flow_sweep(mode, cands);
        self.last_flow = Some(res.clone());
        Ok(res)
    }

    /// Analyze pre-existing image files on disk (e.g. `PRINT=0` re-analysis).
    pub fn analyze_saved_pa_files(
        &mut self,
        mode: PaMode,
        apex_dir: ApexDir,
        nozzle_d: f64,
        samples: &[(f64, PathBuf)],
    ) -> Result<PaSweepResult, String> {
        let pair_dy = round_n(4.0 * nozzle_d, 1).max(2.6);
        let mut cands = Vec::with_capacity(samples.len());
        for (pa_val, path) in samples {
            let img = load_image(path).map_err(|e| format!("load {}: {e}", path.display()))?;
            let p_str = path.to_string_lossy().into_owned();
            let m = match mode {
                PaMode::Chevron => analyze_pa_single(*pa_val, &p_str, &img, apex_dir, None),
                PaMode::Nested => analyze_pa_nested_single(
                    *pa_val,
                    &p_str,
                    &img,
                    pair_dy,
                    10.0,
                    self.cfg.flip_y,
                    None,
                ),
            };
            cands.push(m);
        }
        let res = analyze_pa_sweep(cands);
        self.last_pa = Some(res.clone());
        Ok(res)
    }

    /// Capture and analyze Frame 1 (Zone A: Flow + First-Layer Z), routing around the clear east
    /// perimeter of Zone A (`x = cx_a + 10.5`, south to `cam_ay`, then west to `cam_ax`) so the
    /// nozzle never crosses the printed pitch lines or micro-patches.
    /// Set `keep_power_on = true` when Zone B will be printed and imaged immediately afterward so
    /// the USB camera stays enumerated without re-warmup overhead.
    #[allow(clippy::too_many_arguments)]
    pub fn capture_and_analyze_smart_flow_with_move<FMove>(
        &mut self,
        source: &mut dyn NozzleCamFrameSource,
        zone_a_center: (f64, f64),
        flow_cfg: &SmartFlowFrameConfig,
        z_mm: Option<f64>,
        exposure: Option<i32>,
        prewarmed: bool,
        keep_power_on: bool,
        mut move_to_cam_xyz: FMove,
    ) -> Result<SmartFlowFrameResult, String>
    where
        FMove: FnMut(f64, f64, f64) -> Result<(), String>,
    {
        let z_cap = z_mm.unwrap_or(self.cfg.capture_z);
        let _power = self.acquire_power_guard(keep_power_on)?;

        let (cam_ax, cam_ay) = self.camera_nozzle_xy(zone_a_center.0, zone_a_center.1);
        let clear_x = (zone_a_center.0 + 10.5).min(self.cfg.bed_max_x);
        move_to_cam_xyz(clear_x, cam_ay, z_cap)?;
        move_to_cam_xyz(cam_ax, cam_ay, z_cap)?;

        let flow_jpg = self.cfg.output_dir.join("smart_prime_flow.jpg");
        let _ = prewarmed; // prewarmed skips 1.2s USB hub enumeration; V4L2 AE still needs warmup_frames after STREAMON
        let opts_a = self.capture_opts(Some(self.cfg.warmup_frames.max(8)), exposure);
        let img_a =
            source.capture_rgb_at(zone_a_center.0, zone_a_center.1, z_cap, &opts_a, Some(&flow_jpg))?;
        let mut ov_a = img_a.clone();
        let flow_res = analyze_flow_smart_frame(&img_a, flow_cfg, Some(&mut ov_a));
        let _ = ov_a.save_png(self.cfg.output_dir.join("smart_prime_flow_overlay.png"));
        Ok(flow_res)
    }

    /// Capture and analyze Frame 2 (Zone B: Non-Linear PA + Flow Droop), routing straight south
    /// along the bare corridor west of Zone B (`x = cx_b - half_total - 2.0`) to `cam_by` before
    /// moving east to `cam_bx` so the nozzle never passes over any hairpin track.
    #[allow(clippy::too_many_arguments)]
    pub fn capture_and_analyze_smart_pa_with_move<FMove>(
        &mut self,
        source: &mut dyn NozzleCamFrameSource,
        zone_b_center: (f64, f64),
        pa_cfg: &SmartPaFrameConfig,
        z_mm: Option<f64>,
        exposure: Option<i32>,
        keep_power_on: bool,
        mut move_to_cam_xyz: FMove,
    ) -> Result<SmartPaFrameResult, String>
    where
        FMove: FnMut(f64, f64, f64) -> Result<(), String>,
    {
        let z_cap = z_mm.unwrap_or(self.cfg.capture_z);
        let _power = self.acquire_power_guard(keep_power_on)?;

        let (cam_bx, cam_by) = self.camera_nozzle_xy(zone_b_center.0, zone_b_center.1);
        let clear_x = (zone_b_center.0 - 0.5 * pa_cfg.total_len_mm() - 2.0).max(self.cfg.bed_min_x);
        move_to_cam_xyz(clear_x, cam_by, z_cap)?;
        move_to_cam_xyz(cam_bx, cam_by, z_cap)?;

        let pa_jpg = self.cfg.output_dir.join("smart_prime_pa.jpg");
        let opts_b = self.capture_opts(Some(4), exposure);
        let img_b =
            source.capture_rgb_at(zone_b_center.0, zone_b_center.1, z_cap, &opts_b, Some(&pa_jpg))?;
        let mut ov_b = img_b.clone();
        let pa_res = analyze_pa_smart_frame(&img_b, pa_cfg, Some(&mut ov_b));
        let _ = ov_b.save_png(self.cfg.output_dir.join("smart_prime_pa_overlay.png"));
        Ok(pa_res)
    }

    /// Capture Frame 1 (Zone A: Flow + First-Layer Z) and Frame 2 (Zone B: Non-Linear PA + Flow Droop)
    /// under a single RAII `PF2` (`gpio162`) power guard so the camera LED/USB rail is guaranteed
    /// to turn OFF on completion or any motion/V4L2 error.
    #[allow(clippy::too_many_arguments)]
    pub fn capture_and_analyze_smart_prime_with_move<FMove>(
        &mut self,
        source: &mut dyn NozzleCamFrameSource,
        zone_a_center: (f64, f64),
        zone_b_center: (f64, f64),
        flow_cfg: &SmartFlowFrameConfig,
        pa_cfg: &SmartPaFrameConfig,
        z_mm: Option<f64>,
        exposure: Option<i32>,
        prewarmed: bool,
        mut move_to_cam_xyz: FMove,
    ) -> Result<(SmartFlowFrameResult, SmartPaFrameResult), String>
    where
        FMove: FnMut(f64, f64, f64) -> Result<(), String>,
    {
        let z_cap = z_mm.unwrap_or(self.cfg.capture_z);
        let _power = self.acquire_power_guard(false)?;

        let (cam_ax, cam_ay) = self.camera_nozzle_xy(zone_a_center.0, zone_a_center.1);
        // Route around the clear left perimeter at `z_cap` (`-X` above both zones, `-Y` left of
        // both zones, then `+X` below Zone A) so the nozzle never trails ooze across Zone B or Zone A.
        let clear_x = (zone_a_center.0 - 12.0).max(self.cfg.bed_min_x);
        let clear_y = (zone_b_center.1 + 10.5).min(self.cfg.bed_max_y);
        move_to_cam_xyz(clear_x, clear_y, z_cap)?;
        move_to_cam_xyz(clear_x, cam_ay, z_cap)?;
        move_to_cam_xyz(cam_ax, cam_ay, z_cap)?;
        let flow_jpg = self.cfg.output_dir.join("smart_prime_flow.jpg");
        let _ = prewarmed; // prewarmed skips 1.2s USB hub enumeration; V4L2 AE still needs warmup_frames after STREAMON
        let opts_a = self.capture_opts(Some(self.cfg.warmup_frames.max(8)), exposure);
        let img_a =
            source.capture_rgb_at(zone_a_center.0, zone_a_center.1, z_cap, &opts_a, Some(&flow_jpg))?;
        let mut ov_a = img_a.clone();
        let flow_res = analyze_flow_smart_frame(&img_a, flow_cfg, Some(&mut ov_a));
        let _ = ov_a.save_png(self.cfg.output_dir.join("smart_prime_flow_overlay.png"));

        let mut pa_cfg_eff = pa_cfg.clone();
        if flow_res.ok && (20.0..=120.0).contains(&flow_res.px_per_mm) {
            pa_cfg_eff.nominal_px_per_mm = flow_res.px_per_mm;
        }

        let (cam_bx, cam_by) = self.camera_nozzle_xy(zone_b_center.0, zone_b_center.1);
        move_to_cam_xyz(cam_bx, cam_by, z_cap)?;
        let pa_jpg = self.cfg.output_dir.join("smart_prime_pa.jpg");
        let opts_b = self.capture_opts(Some(3), exposure);
        let img_b =
            source.capture_rgb_at(zone_b_center.0, zone_b_center.1, z_cap, &opts_b, Some(&pa_jpg))?;
        let mut ov_b = img_b.clone();
        let pa_res = analyze_pa_smart_frame(&img_b, &pa_cfg_eff, Some(&mut ov_b));
        let _ = ov_b.save_png(self.cfg.output_dir.join("smart_prime_pa_overlay.png"));

        Ok((flow_res, pa_res))
    }
}

// ---- Pre-Print 2-Stage Smart Prime (`SMART_PRIME_PLAN` / `SMART_PRIME_CAL`) -

pub const SMART_PRIME_STRIP_W_MM: f64 = 50.0;
pub const SMART_PRIME_STRIP_H_MM: f64 = 20.0;
pub const SMART_PRIME_CLEARANCE_MM: f64 = 4.0;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SmartPrimePlan {
    pub active: bool,
    pub optical: bool,
    pub reason: Option<String>,
    pub zone_x0: f64,
    pub zone_y0: f64,
    pub zone_x1: f64,
    pub zone_y1: f64,
    pub zone_a_center: (f64, f64),
    pub zone_b_center: (f64, f64),
    pub mesh_area_arg: String,
}

/// Plan an `ExcludeObject`-aware `50 x 20 mm` optical calibration strip on an unused bed margin
/// (`Y_bed >= 26.5 mm` so `camera_nozzle_xy` never clamps at `bed_min_y = 5.0`) and compute the
/// `_MESH_ATTEMPT` `area` argument covering `objects U prime_tower U smart_prime_zone`.
#[allow(clippy::too_many_arguments)]
pub fn plan_smart_prime_zone(
    object_polygons: &[Vec<[f64; 2]>],
    prime_tower: Option<(f64, f64, f64)>,
    mesh_min: (f64, f64),
    mesh_max: (f64, f64),
    probe_count: (usize, usize),
    adaptive_margin: f64,
    purge_safe_y: f64,
    soft_cap: f64,
    optical_requested: bool,
    cam_cfg: Option<&K2NozzleCamConfig>,
) -> SmartPrimePlan {
    let mut keepouts: Vec<(f64, f64, f64, f64)> = Vec::new();
    let mut obj_pts: Vec<[f64; 2]> = Vec::new();
    for poly in object_polygons {
        if poly.is_empty() {
            continue;
        }
        let mut x0 = f64::INFINITY;
        let mut y0 = f64::INFINITY;
        let mut x1 = f64::NEG_INFINITY;
        let mut y1 = f64::NEG_INFINITY;
        for &pt in poly {
            if pt[0].is_finite() && pt[1].is_finite() {
                x0 = x0.min(pt[0]);
                y0 = y0.min(pt[1]);
                x1 = x1.max(pt[0]);
                y1 = y1.max(pt[1]);
                obj_pts.push(pt);
            }
        }
        if x0 <= x1 && y0 <= y1 {
            keepouts.push((
                x0 - SMART_PRIME_CLEARANCE_MM,
                y0 - SMART_PRIME_CLEARANCE_MM,
                x1 + SMART_PRIME_CLEARANCE_MM,
                y1 + SMART_PRIME_CLEARANCE_MM,
            ));
        }
    }

    let valid_tower = prime_tower.filter(|&(_, _, tw)| tw > 0.0);
    if let Some((tx, ty, tw)) = valid_tower {
        keepouts.push((
            tx - SMART_PRIME_CLEARANCE_MM,
            ty - SMART_PRIME_CLEARANCE_MM,
            tx + tw + SMART_PRIME_CLEARANCE_MM,
            ty + tw + SMART_PRIME_CLEARANCE_MM,
        ));
    }

    let mut optical = false;
    let mut reason: Option<String> = None;
    let mut zx0 = 0.0f64;
    let mut zy0 = 0.0f64;
    let mut zx1 = 0.0f64;
    let mut zy1 = 0.0f64;

    if !optical_requested {
        reason = Some("mode=chute (Stage-2 optical strip disabled)".into());
    } else if soft_cap > 0.0 {
        reason = Some(format!(
            "soft filament flow cap ({soft_cap:.1} mm^3/s) uses gentle prime line"
        ));
    } else if let Some(cam) = cam_cfg {
        let x_min_strip = (cam.bed_min_x - cam.offset_x.min(0.0) + 1.0)
            .max(mesh_min.0 + 1.0)
            .max(cam.bed_min_x + 1.0);
        let x_max_strip = (cam.bed_max_x - cam.offset_x.max(0.0) - 1.0)
            .min(mesh_max.0 - 1.0)
            .min(cam.bed_max_x - 1.0);
        // Require `y0 >= (bed_min_y - offset_y + 0.7).max(26.5)` so `camera_nozzle_xy` has full
        // unclamped Y travel over the entire strip, and keep >= 6 mm below `purge_safe_y`.
        let y_min_strip = (cam.bed_min_y - cam.offset_y + 0.7)
            .max(26.5)
            .max(mesh_min.1 + 1.0);
        let y_max_strip = (purge_safe_y - 6.0)
            .min(cam.bed_max_y - cam.offset_y.max(0.0) - 2.0)
            .min(mesh_max.1 - 1.0);

        if x_max_strip - x_min_strip >= SMART_PRIME_STRIP_W_MM
            && y_max_strip - y_min_strip >= SMART_PRIME_STRIP_H_MM
        {
            let max_x0 = x_max_strip - SMART_PRIME_STRIP_W_MM;
            let max_y0 = y_max_strip - SMART_PRIME_STRIP_H_MM;
            let collides = |cx0: f64, cy0: f64| -> bool {
                let cx1 = cx0 + SMART_PRIME_STRIP_W_MM;
                let cy1 = cy0 + SMART_PRIME_STRIP_H_MM;
                keepouts
                    .iter()
                    .any(|&(kx0, ky0, kx1, ky1)| cx0 < kx1 && cx1 > kx0 && cy0 < ky1 && cy1 > ky0)
            };

            let obj_x_pref = if !obj_pts.is_empty() {
                let ox0 = obj_pts.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
                ox0.clamp(x_min_strip, max_x0)
            } else {
                (x_min_strip + 1.5).min(max_x0)
            };

            let mut candidates: Vec<(f64, f64)> = vec![
                // Priority 1: Front margin aligned with object X start (minimizes X mesh expansion),
                // then front-left, front-center, front-right.
                (obj_x_pref, y_min_strip),
                ((x_min_strip + 1.5).min(max_x0), y_min_strip),
                (0.5 * (x_min_strip + max_x0), y_min_strip),
                ((max_x0 - 1.5).max(x_min_strip), y_min_strip),
            ];
            // Front margin fine scan (8 mm step)
            let mut sx = x_min_strip;
            while sx <= max_x0 + 1.0e-6 {
                candidates.push((sx.min(max_x0), y_min_strip));
                sx += 8.0;
            }
            // Left and right margins front-to-rear (10 mm step)
            let mut sy = y_min_strip + 8.0;
            while sy <= max_y0 + 1.0e-6 {
                let yy = sy.min(max_y0);
                candidates.push(((x_min_strip + 1.5).min(max_x0), yy));
                candidates.push(((max_x0 - 1.5).max(x_min_strip), yy));
                sy += 10.0;
            }
            // Rear margin + interior fallback grid (12 mm step)
            let mut gy = y_min_strip + 12.0;
            while gy <= max_y0 + 1.0e-6 {
                let yy = gy.min(max_y0);
                let mut gx = x_min_strip;
                while gx <= max_x0 + 1.0e-6 {
                    candidates.push((gx.min(max_x0), yy));
                    gx += 12.0;
                }
                gy += 12.0;
            }

            if let Some((bx, by)) = candidates
                .into_iter()
                .find(|&(cx0, cy0)| cx0 >= x_min_strip - 1e-6 && cx0 <= max_x0 + 1e-6 && !collides(cx0, cy0))
            {
                optical = true;
                zx0 = round_n(bx.clamp(x_min_strip, max_x0), 2);
                zy0 = round_n(by.clamp(y_min_strip, max_y0), 2);
                zx1 = round_n(zx0 + SMART_PRIME_STRIP_W_MM, 2);
                zy1 = round_n(zy0 + SMART_PRIME_STRIP_H_MM, 2);
            } else {
                reason = Some("full bed plate: no collision-free 50x20 mm optical zone".into());
            }
        } else {
            reason = Some("bed/camera bounds too narrow for 50x20 mm optical zone".into());
        }
    } else {
        reason = Some("nozzle camera not configured (Stage-1 load-cell only)".into());
    }

    let zone_a_center = if optical {
        (round_n(zx0 + 10.5, 2), round_n(zy0 + 10.0, 2))
    } else {
        (0.0, 0.0)
    };
    let zone_b_center = if optical {
        (round_n(zx0 + 36.5, 2), round_n(zy0 + 10.0, 2))
    } else {
        (0.0, 0.0)
    };

    let mesh_area_arg = if !obj_pts.is_empty() && (valid_tower.is_some() || optical) {
        let mut ux0 = obj_pts.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
        let mut uy0 = obj_pts.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
        let mut ux1 = obj_pts.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max);
        let mut uy1 = obj_pts.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
        if let Some((tx, ty, tw)) = valid_tower {
            ux0 = ux0.min(tx);
            uy0 = uy0.min(ty);
            ux1 = ux1.max(tx + tw);
            uy1 = uy1.max(ty + tw);
        }
        if optical {
            ux0 = ux0.min(zx0);
            uy0 = uy0.min(zy0);
            ux1 = ux1.max(zx1);
            uy1 = uy1.max(zy1);
        }
        let margin = adaptive_margin.max(0.0);
        let mut x0 = (ux0 - margin).clamp(mesh_min.0, mesh_max.0);
        let mut y0 = (uy0 - margin).clamp(mesh_min.1, mesh_max.1);
        let mut x1 = (ux1 + margin).clamp(x0, mesh_max.0);
        let mut y1 = (uy1 + margin).clamp(y0, mesh_max.1);
        if (x1 - x0) < 5.0 && (mesh_max.0 - mesh_min.0) >= 5.0 {
            x1 = (x0 + 5.0).min(mesh_max.0);
            x0 = (x1 - 5.0).max(mesh_min.0);
        }
        if (y1 - y0) < 5.0 && (mesh_max.1 - mesh_min.1) >= 5.0 {
            y1 = (y0 + 5.0).min(mesh_max.1);
            y0 = (y1 - 5.0).max(mesh_min.1);
        }
        let px = probe_count.0.max(3);
        let py = probe_count.1.max(3);
        let sx = ((mesh_max.0 - mesh_min.0) / ((px - 1) as f64)).max(1.0);
        let sy = ((mesh_max.1 - mesh_min.1) / ((py - 1) as f64)).max(1.0);
        let cx = (((x1 - x0) / sx).ceil() as usize + 1).clamp(3, px);
        let cy = (((y1 - y0) / sy).ceil() as usize + 1).clamp(3, py);
        format!("MESH_MIN={x0:.1},{y0:.1} MESH_MAX={x1:.1},{y1:.1} PROBE_COUNT={cx},{cy}")
    } else {
        "ADAPTIVE=1".to_string()
    };

    SmartPrimePlan {
        active: true,
        optical,
        reason,
        zone_x0: zx0,
        zone_y0: zy0,
        zone_x1: zx1,
        zone_y1: zy1,
        zone_a_center,
        zone_b_center,
        mesh_area_arg,
    }
}

/// Build Stage-1 zero-extra-waste chute staircase schedule (`k2pa::smart_flush::plan_staircase_flush`).
pub fn build_smart_staircase_plan(
    length_mm: f64,
    pre_mm: f64,
    nozzle_d: f64,
    soft_flow_cap: f64,
) -> StaircaseFlushPlan {
    plan_staircase_flush(&StaircasePlanConfig {
        total_length_mm: length_mm,
        pre_extrude_mm: pre_mm,
        nozzle_diameter_mm: nozzle_d,
        filament_area_mm2: FILAMENT_AREA_175,
        soft_flow_cap_mm3_s: soft_flow_cap,
    })
}

/// Analyze Stage-1 chute staircase load-cell samples (`k2pa::smart_flush::analyze_staircase_flush`).
pub fn analyze_smart_staircase_samples(
    samples: Vec<(f64, f64)>,
    windows: Vec<StaircaseStepWindow>,
    rest_before: Option<(f64, f64)>,
    rest_after: Option<(f64, f64)>,
) -> StaircaseRheologyResult {
    analyze_staircase_flush(&StaircaseAnalyzeInput {
        samples,
        windows,
        rest_before,
        rest_after,
        filament_area_mm2: FILAMENT_AREA_175,
        ref_flow_mm3_s: 4.8,
    })
}

/// Build Zone A G-code (`21 x 16 mm` left half of Smart Prime strip):
/// - Front anchor prime line outside the `cy +- 3.2 mm` measurement ROI
/// - 3 isolated Layer-1 vertical pitch lines (`1.80 mm` pitch -> self-calibrated `px_per_mm` + `w_{L1}`)
/// - 3 adjacent `3.6 x 8.8 mm` 2-layer cross-raster micro-patches (`0.94, 1.00, 1.06 * m_prior`)
pub fn build_smart_prime_zone_a_gcode(
    zone_a_center: (f64, f64),
    cfg: &SmartFlowFrameConfig,
) -> Vec<String> {
    let (cx_a, cy_a) = zone_a_center;
    let h1 = cfg.layer1_height_mm.clamp(0.14, 0.36);
    let z2 = round_n(2.0 * h1, 3);
    let w1 = cfg.target_l1_width_mm.max(0.40);
    let e_l1 = line_e_per_mm(w1, h1, cfg.prior_flow_ratio);

    let y_anchor = cy_a - 6.8;
    let x_p0 = (cx_a - 9.2).min(cx_a + cfg.line3_x_rel_mm - 2.0 * cfg.line_pitch_mm - 0.3);
    let x_p1 = cx_a + 8.8;
    let anchor_len = (x_p1 - x_p0).abs();

    let mut cmds = vec![
        "G90".to_string(),
        "M83".to_string(),
        "M106 S0".to_string(),
        "G1 Z2.000 F1500".to_string(),
        format!("G1 X{x_p0:.3} Y{y_anchor:.3} F15000"),
        format!("G1 Z{h1:.3} F900"),
        // Recover full 2.0 mm Stage-1 post-wipe retract and pressurize hotend along front anchor edge.
        "G1 E2.10000 F1500".to_string(),
        format!(
            "G1 X{x_p1:.3} Y{y_anchor:.3} E{:.5} F1200",
            anchor_len * e_l1 * 1.20
        ),
        format!(
            "G1 X{x_p0:.3} Y{:.3} E{:.5} F1500",
            y_anchor + 0.55,
            anchor_len * e_l1 * 1.05
        ),
    ];

    // 1. 3 isolated Layer-1 vertical pitch lines (`y = cy_a - 4.5 .. cy_a + 4.5`, linked outside ROI)
    let y_line_lo = cy_a - 4.5;
    let y_line_hi = cy_a + 4.5;
    let line_len = y_line_hi - y_line_lo;
    for k in 0..3usize {
        let x_k = cx_a + cfg.line3_x_rel_mm - ((2 - k) as f64) * cfg.line_pitch_mm;
        if k == 0 {
            let dy = (y_line_lo - (y_anchor + 0.55)).abs();
            cmds.push(format!(
                "G1 X{x_k:.3} Y{y_line_lo:.3} E{:.5} F1680",
                dy.hypot(x_k - x_p0) * e_l1
            ));
            cmds.push(format!(
                "G1 X{x_k:.3} Y{y_line_hi:.3} E{:.5} F1680",
                line_len * e_l1
            ));
        } else if k % 2 == 1 {
            cmds.push(format!(
                "G1 X{x_k:.3} Y{y_line_hi:.3} E{:.5} F1680",
                cfg.line_pitch_mm * e_l1
            ));
            cmds.push(format!(
                "G1 X{x_k:.3} Y{y_line_lo:.3} E{:.5} F1680",
                line_len * e_l1
            ));
        } else {
            cmds.push(format!(
                "G1 X{x_k:.3} Y{y_line_lo:.3} E{:.5} F1680",
                cfg.line_pitch_mm * e_l1
            ));
            cmds.push(format!(
                "G1 X{x_k:.3} Y{y_line_hi:.3} E{:.5} F1680",
                line_len * e_l1
            ));
        }
    }

    // 2. Layer-1 horizontal foundation pads for the 3 adjacent `3.6 x 8.8 mm` micro-patches
    let patch_half_w = 1.80;
    let patch_half_h = 4.40;
    let l1_step = w1.max(0.44);
    let e_pad = line_e_per_mm(l1_step, h1, 0.95 * cfg.prior_flow_ratio);
    for &dx in &cfg.patch_centers_x_rel_mm {
        let px0 = cx_a + dx - patch_half_w;
        let px1 = cx_a + dx + patch_half_w;
        let py0 = cy_a - patch_half_h;
        let py1 = cy_a + patch_half_h;
        cmds.push("G1 E-0.30000 F2400".to_string());
        cmds.push(format!("G1 Z{:.3} F1500", h1 + 0.45));
        cmds.push(format!("G1 X{px0:.3} Y{py0:.3} F15000"));
        cmds.push(format!("G1 Z{h1:.3} F900"));
        cmds.push("G1 E0.30000 F2400".to_string());
        let mut y = py0;
        let mut dir_pos = true;
        while y <= py1 + 1.0e-6 {
            let xt = if dir_pos { px1 } else { px0 };
            cmds.push(format!(
                "G1 X{xt:.3} Y{y:.3} E{:.5} F2100",
                (2.0 * patch_half_w) * e_pad
            ));
            y += l1_step;
            if y <= py1 + 1.0e-6 {
                cmds.push(format!("G1 X{xt:.3} Y{y:.3} E{:.5} F2100", l1_step * e_pad));
            }
            dir_pos = !dir_pos;
        }
    }

    // 3. Layer-2 vertical measurement rasters (`0.94, 1.00, 1.06 * m_prior`) with cooling fan on
    cmds.push("M106 S180".to_string());
    let l2_step = cfg.patch_line_spacing_mm.max(0.34);
    for (&dx, &m_patch) in cfg
        .patch_centers_x_rel_mm
        .iter()
        .zip(cfg.patch_flows.iter())
    {
        let px0 = cx_a + dx - patch_half_w;
        let px1 = cx_a + dx + patch_half_w;
        let py0 = cy_a - patch_half_h;
        let py1 = cy_a + patch_half_h;
        let e_l2 = line_e_per_mm(l2_step, h1, m_patch);
        cmds.push("G1 E-0.30000 F2400".to_string());
        cmds.push(format!("G1 Z{:.3} F1500", z2 + 0.50));
        cmds.push(format!("G1 X{px0:.3} Y{py0:.3} F15000"));
        cmds.push(format!("G1 Z{z2:.3} F900"));
        cmds.push("G1 E0.30000 F2400".to_string());
        let mut x = px0;
        let mut dir_up = true;
        while x <= px1 + 1.0e-6 {
            let yt = if dir_up { py1 } else { py0 };
            cmds.push(format!(
                "G1 X{x:.3} Y{yt:.3} E{:.5} F2280",
                (2.0 * patch_half_h) * e_l2
            ));
            x += l2_step;
            if x <= px1 + 1.0e-6 {
                cmds.push(format!("G1 X{x:.3} Y{yt:.3} E{:.5} F2280", l2_step * e_l2));
            }
            dir_up = !dir_up;
        }
    }
    // Anti-ooze retract + outward wipe-detach away from Patch 3 + brief tip-freeze blast before
    // lifting to Z=12 mm so Zone A can be imaged cleanly with zero lift string before Zone B prints.
    let nd_est = (cfg.target_l1_width_mm / 1.12).clamp(0.2, 1.0);
    let cam_ret = smart_prime_camera_retract_mm(nd_est);
    let x_wipe_a = cx_a + 10.2;
    let y_wipe_a = cy_a + 6.4;
    cmds.push(format!("G1 E-{cam_ret:.5} F2400"));
    cmds.push(format!("G1 X{x_wipe_a:.3} Y{y_wipe_a:.3} F9000"));
    cmds.push("M106 S255".to_string());
    cmds.push("G4 P350".to_string());
    cmds.push("G1 Z12.000 F3000".to_string());
    cmds.push("M106 S0".to_string());
    cmds
}

/// Build Zone B G-code (`27 x 20 mm` right portion of Smart Prime strip):
/// 4 stacked (or legacy 3 stacked) counter-propagating zero-retract nested speed-change hairpin
/// pairs printed bottom-to-top in bed `Y` using high-adhesion `0.52*d x 1.35*d` (`2.6x` squish
/// aspect ratio) opaque beads driven by the firmware's non-linear PA engine at laminar `Q_high`.
pub fn build_smart_prime_zone_b_gcode(
    zone_b_center: (f64, f64),
    cfg: &SmartPaFrameConfig,
    nozzle_d: f64,
    flow_ratio: f64,
    smooth_time: f64,
) -> Vec<String> {
    let (cx_b, cy_b) = zone_b_center;
    let nd = nozzle_d.clamp(0.2, 1.0);
    let h1 = round_n((0.52 * nd).clamp(0.18, 0.32), 3);
    let w_line = round_n((1.35 * nd).max(0.54), 3);
    let bead_area = extrusion_area(w_line, h1).max(0.05);
    let e_mm = line_e_per_mm(w_line, h1, flow_ratio.clamp(0.85, 1.15));

    let f_slow = ((cfg.q_slow_mm3_s / bead_area).clamp(10.0, 45.0) * 60.0).round() as i32;
    let f_mid = ((cfg.q_mid_mm3_s / bead_area).clamp(25.0, 200.0) * 60.0).round() as i32;
    let f_high = ((cfg.q_high_mm3_s / bead_area).clamp(40.0, 280.0) * 60.0).round() as i32;

    let l_slow = cfg.slow_len_mm.max(3.0);
    let half_fast = 0.5 * cfg.fast_len_mm;
    let half_total = half_fast + l_slow;
    let l_fast = cfg.fast_len_mm;
    let x_l = cx_b - half_total;
    let x_fl = cx_b - half_fast;
    let x_fr = cx_b + half_fast;
    let x_r = cx_b + half_total;

    // Print bottom-to-top in bed Y so zero travel ever crosses any printed pair:
    // - 4-pair mode (`pair_k0_high_mid = Some(k_hm)`):
    //   `[-1.5*pitch: k_hi @ Q_high, -0.5*pitch: k_mid @ Q_mid, +0.5*pitch: k_hm @ Q_high, +1.5*pitch: k_lo @ Q_high]`
    // - Legacy 3-pair mode (`None`):
    //   `[-1.0*pitch: k_hi @ Q_high, 0.0: k_mid @ Q_mid, +1.0*pitch: k_lo @ Q_high]`
    let ordered_pairs: Vec<(f64, f64, i32)> = if let Some(k_hm) = cfg.pair_k0_high_mid {
        vec![
            (
                cy_b - 1.5 * cfg.pair_pitch_y_mm,
                cfg.pair_k0_values[2],
                f_high,
            ),
            (
                cy_b - 0.5 * cfg.pair_pitch_y_mm,
                cfg.pair_k0_values[1],
                f_mid,
            ),
            (cy_b + 0.5 * cfg.pair_pitch_y_mm, k_hm, f_high),
            (
                cy_b + 1.5 * cfg.pair_pitch_y_mm,
                cfg.pair_k0_values[0],
                f_high,
            ),
        ]
    } else {
        vec![
            (
                cy_b - cfg.pair_pitch_y_mm,
                cfg.pair_k0_values[2],
                f_high,
            ),
            (cy_b, cfg.pair_k0_values[1], f_mid),
            (
                cy_b + cfg.pair_pitch_y_mm,
                cfg.pair_k0_values[0],
                f_high,
            ),
        ]
    };

    let first_y_lo = ordered_pairs[0].0 - 0.5 * cfg.pair_spacing_mm;
    // Keep a wide bare-PEI moat (`>= 1.85 * w_line`, e.g. `1.45 mm` on 0.4mm, `1.75 mm` on 0.8mm)
    // between the bottom lead-in prime bar and `first_y_lo` inside the 20 mm strip (`cy_b +- 10 mm`).
    let y_p1 = (first_y_lo - (1.85 * w_line).max(1.45)).max(cy_b - 9.50);
    let st = smooth_time.clamp(0.010, 0.120);
    let cam_ret = smart_prime_camera_retract_mm(nd);
    let lead_deretract = round_n(cam_ret + 0.25, 3);

    let mut cmds = vec![
        "G90".to_string(),
        "M83".to_string(),
        "M106 S0".to_string(),
        format!(
            "SET_PRESSURE_ADVANCE ADVANCE={:.4} SMOOTH_TIME={st:.3} EXPONENT={:.4} REF_VELOCITY={:.3}",
            ordered_pairs[0].1, cfg.prior_pa_exponent, cfg.pa_ref_vel
        ),
        format!("G1 X{x_r:.3} Y{y_p1:.3} F15000"),
        format!("G1 Z{h1:.3} F900"),
        // Refill Zone A's full anti-ooze camera retract + dwell ooze and pressurize along the lead-in bar!
        format!("G1 E{lead_deretract:.5} F1800"),
        format!(
            "G1 X{x_l:.3} Y{y_p1:.3} E{:.5} F1500",
            (2.0 * half_total) * e_mm * 1.12
        ),
        format!(
            "G1 X{x_l:.3} Y{first_y_lo:.3} E{:.5} F{f_slow}",
            (first_y_lo - y_p1).abs() * e_mm
        ),
    ];

    let mut prev_y_hi = first_y_lo;
    for (idx, &(yc, k0, f_fast)) in ordered_pairs.iter().enumerate() {
        let y_lo = yc - 0.5 * cfg.pair_spacing_mm;
        let y_hi = yc + 0.5 * cfg.pair_spacing_mm;
        if idx > 0 {
            // Emit `SET_PRESSURE_ADVANCE` BEFORE the vertical step `prev_y_hi -> y_lo` so any
            // lookahead flush-stop completes BEFORE turning into Track B, and mildly boost (1.06x)
            // the 2 mm vertical connector so the nozzle arrives at `(x_l, y_lo)` fully pressurized!
            cmds.push(format!(
                "SET_PRESSURE_ADVANCE ADVANCE={k0:.4} SMOOTH_TIME={st:.3} EXPONENT={:.4} REF_VELOCITY={:.3}",
                cfg.prior_pa_exponent, cfg.pa_ref_vel
            ));
            cmds.push(format!(
                "G1 X{x_l:.3} Y{y_lo:.3} E{:.5} F{f_slow}",
                (y_lo - prev_y_hi).abs() * e_mm * 1.06
            ));
        }
        // Note: `idx == 0` already set `SET_PRESSURE_ADVANCE ADVANCE=ordered_pairs[0].1` before
        // the lead-in prime bar, avoiding a duplicate flush-stop right at `(x_l, first_y_lo)`.
        // Forward (+X) at y_lo: slow -> FAST -> slow
        cmds.push(format!(
            "G1 X{x_fl:.3} Y{y_lo:.3} E{:.5} F{f_slow}",
            l_slow * e_mm
        ));
        cmds.push(format!(
            "G1 X{x_fr:.3} Y{y_lo:.3} E{:.5} F{f_fast}",
            l_fast * e_mm
        ));
        cmds.push(format!(
            "G1 X{x_r:.3} Y{y_lo:.3} E{:.5} F{f_slow}",
            l_slow * e_mm
        ));
        // Hairpin U-turn up by `pair_spacing_mm`
        cmds.push(format!(
            "G1 X{x_r:.3} Y{y_hi:.3} E{:.5} F{f_slow}",
            cfg.pair_spacing_mm * e_mm
        ));
        // Return (-X) at y_hi: slow -> FAST -> slow
        cmds.push(format!(
            "G1 X{x_fr:.3} Y{y_hi:.3} E{:.5} F{f_slow}",
            l_slow * e_mm
        ));
        cmds.push(format!(
            "G1 X{x_fl:.3} Y{y_hi:.3} E{:.5} F{f_fast}",
            l_fast * e_mm
        ));
        cmds.push(format!(
            "G1 X{x_l:.3} Y{y_hi:.3} E{:.5} F{f_slow}",
            l_slow * e_mm
        ));
        prev_y_hi = y_hi;
    }

    let cam_ret = smart_prime_camera_retract_mm(nd);
    // Anti-ooze pull + outward wipe-detach AWAY from Zone B + tip-freeze cooling blast/dwell
    // before lifting to Z=12 mm so no molten strand drags across the PA transition tracks.
    let x_wipe = (x_l - 2.0).max(5.0);
    let y_wipe = prev_y_hi + 1.5;
    cmds.push(format!("G1 E-{cam_ret:.5} F2400"));
    cmds.push(format!("G1 X{x_wipe:.3} Y{y_wipe:.3} F9000"));
    cmds.push("M106 S255".to_string());
    cmds.push("G4 P500".to_string());
    cmds.push("G1 Z12.000 F3000".to_string());
    cmds.push("M106 S0".to_string());
    cmds
}

/// Anti-ooze retraction (mm) executed before lifting to `Z = 12 mm` for the 2-frame
/// down-facing nozzle camera inspection (`2.4 mm` on `0.4 mm` nozzle, `3.0 mm` on `0.8 mm`).
pub fn smart_prime_camera_retract_mm(nozzle_d: f64) -> f64 {
    round_n((1.8 + 1.5 * nozzle_d.clamp(0.2, 1.0)).clamp(2.2, 3.2), 3)
}

/// Post-calibration `PRIME=` recovery distance (mm) fed into `_CREALITY_PRIME_LINE` right before
/// Layer 1 to refill both the pre-inspection / post-wipe retraction and any thermal dwell ooze.
pub fn smart_prime_post_camera_prime_mm(nozzle_d: f64, strip_printed: bool) -> f64 {
    let nd = nozzle_d.clamp(0.2, 1.0);
    if strip_printed {
        round_n(
            smart_prime_camera_retract_mm(nd) + (0.5 + 0.5 * nd).clamp(0.6, 1.0),
            2,
        )
    } else {
        // Stage-1 wipe retracted 2.0 mm over the rear chute (`Y=378 -> Y=-1` travel)
        round_n(2.0 + (0.4 + 0.5 * nd).clamp(0.5, 0.9), 2)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SmartPrimePrior {
    pub material: String,
    pub nozzle_d: f64,
    pub prior_flow_ratio: f64,
    pub prior_pa_k0: f64,
    pub prior_pa_exponent: f64,
    pub prior_pa_ref_vel: f64,
    pub prior_flow_droop: f64,
    pub prior_pa_scale: f64,
    /// Optional cached relative `M221` % from a recent optical Zone A run (`0.0` = unused).
    pub cached_m221_pct: f64,
    /// Optional cached `Z_ADJUST` mm from a recent optical Zone A run (`0.0` = unused).
    pub cached_z_adj_mm: f64,
}

impl Default for SmartPrimePrior {
    fn default() -> Self {
        Self {
            material: "PLA".to_string(),
            nozzle_d: 0.4,
            prior_flow_ratio: 0.98,
            prior_pa_k0: 0.040,
            prior_pa_exponent: 0.0,
            prior_pa_ref_vel: 2.0,
            prior_flow_droop: 0.0,
            prior_pa_scale: 0.0,
            cached_m221_pct: 0.0,
            cached_z_adj_mm: 0.0,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SmartPrimeCalSummary {
    pub stage1_ok: bool,
    pub stage2_flow_ok: bool,
    pub stage2_pa_ok: bool,
    pub optical_used: bool,
    /// Relative `M221 S<pct>` applied to the active print (`100 * m_0 / m_prior`, clamped `[90, 110]%`).
    pub active_m221_pct: f64,
    /// Absolute flow multiplier measured on Zone A Layer-2 micro-patches (`m_0`).
    pub measured_flow_ratio: f64,
    /// EMA-blended flow multiplier saved to `hark_cfs_slots.json` for future slices.
    pub learned_flow_ratio: f64,
    /// Damped first-layer `SET_GCODE_OFFSET Z_ADJUST` applied before print start (`+-0.035 mm`).
    pub z_adjust_mm: f64,
    pub est_z_error_mm: f64,
    pub applied_pa_k0: f64,
    pub applied_pa_exponent: f64,
    pub applied_pa_ref_vel: f64,
    pub applied_flow_droop_beta: f64,
    #[serde(default)]
    pub tau_decay_s: Option<f64>,
    #[serde(default)]
    pub applied_ve_slow_smooth_s: f64,
    #[serde(default)]
    pub applied_ve_slow_weight: f64,
    #[serde(default)]
    pub applied_ve_lead_s: f64,
    pub learned_pa_k0: f64,
    pub learned_pa_exponent: f64,
    pub learned_flow_droop_beta: f64,
    pub learned_pa_scale: f64,
    pub melt_ceiling_mm3_s: Option<f64>,
    pub wet_filament_warning: bool,
    pub moisture_pop_count: usize,
}

/// Fuse Stage-1 chute staircase load-cell rheology with Stage-2 optical Flow+Z & PA+Droop frames
/// using confidence gating and EMA slot-learning bounds.
pub fn fuse_smart_prime_results(
    prior: &SmartPrimePrior,
    stage1: Option<&StaircaseRheologyResult>,
    stage2_flow: Option<&SmartFlowFrameResult>,
    stage2_pa: Option<&SmartPaFrameResult>,
) -> SmartPrimeCalSummary {
    let m_prior = prior.prior_flow_ratio.clamp(0.75, 1.25);
    let scale_prior = if prior.prior_pa_scale > 0.25 {
        prior.prior_pa_scale.clamp(0.45, 2.00)
    } else {
        prior_pa_scale(&prior.material, prior.nozzle_d, None)
    };

    let fallback_pa = if prior.prior_pa_k0 > 0.005 {
        prior.prior_pa_k0.clamp(0.008, 0.160)
    } else {
        0.040
    };

    let (stage1_ok, s1_exp, s1_vc, s1_bed_k0, melt_ceiling, wet_warn, pop_cnt, raw_chute_k0, s1_ve_w) =
        if let Some(s1) = stage1 {
            if s1.ok && s1.confidence >= 0.35 {
                // Seed on-bed PA from total Maxwell viscoelastic capacitance when step-down
                // decompression `tau_decay_s >= chute_pa_k0` with a meaningful slow VE tail
                // (`ve_slow_weight >= 0.08`), so fast-elastic step-up rises (e.g. Run 4's 0.031s vs
                // 0.053s decay at 34% VE) never under-seed Zone B below the polymer's real PA!
                let s1_tau_seed = {
                    let ck = s1.chute_pa_k0;
                    let td = s1.tau_decay_s.unwrap_or(ck);
                    if td >= ck - 1.0e-4 && s1.ve_slow_weight >= 0.08 {
                        let tau_mean = if let Some(ve_st) = s1.ve_slow_smooth_s {
                            (1.0 - s1.ve_slow_weight) * ck + s1.ve_slow_weight * (ve_st / 1.38)
                        } else {
                            td
                        };
                        ck.max(td).max(tau_mean)
                    } else {
                        ck
                    }
                };
                let k_bed = (s1_tau_seed * scale_prior).clamp(0.010, 0.160);
                (
                    true,
                    s1.pa_exponent.clamp(0.45, 1.0),
                    s1.pa_ref_vel.clamp(0.5, 10.0),
                    k_bed,
                    s1.melt_ceiling_mm3_s,
                    s1.wet_filament_warning,
                    s1.moisture_pop_count,
                    Some(s1_tau_seed),
                    s1.ve_slow_weight.clamp(0.0, 0.45),
                )
            } else {
                let exp_fb = if prior.prior_pa_exponent >= 0.45 {
                    prior.prior_pa_exponent.clamp(0.45, 1.0)
                } else {
                    1.0
                };
                let vc_fb = if prior.prior_pa_ref_vel >= 0.5 {
                    prior.prior_pa_ref_vel.clamp(0.5, 10.0)
                } else {
                    2.0
                };
                (
                    false,
                    exp_fb,
                    vc_fb,
                    fallback_pa,
                    s1.melt_ceiling_mm3_s,
                    s1.wet_filament_warning,
                    s1.moisture_pop_count,
                    None,
                    0.0,
                )
            }
        } else {
            let exp_fb = if prior.prior_pa_exponent >= 0.45 {
                prior.prior_pa_exponent.clamp(0.45, 1.0)
            } else {
                1.0
            };
            let vc_fb = if prior.prior_pa_ref_vel >= 0.5 {
                prior.prior_pa_ref_vel.clamp(0.5, 10.0)
            } else {
                2.0
            };
            (
                false,
                exp_fb,
                vc_fb,
                fallback_pa,
                None,
                false,
                0,
                None,
                0.0,
            )
        };

    // Frame 1: Flow + Z
    let (stage2_flow_ok, measured_flow, active_m221_pct, learned_flow, z_adjust, est_z_err) =
        if let Some(f1) = stage2_flow {
            if f1.ok && f1.confidence >= 0.45 {
                let m0 = f1.best_flow_ratio.clamp(0.75, 1.25);
                // Slicer already multiplied G-code E by `m_prior`, so active print M221 is relative!
                let rel_pct = round_n((100.0 * (m0 / m_prior)).clamp(90.0, 110.0), 1);
                let ema_m = round_n((0.65 * m0 + 0.35 * m_prior).clamp(0.75, 1.25), 4);
                let z_adj = if f1.confidence >= 0.50 {
                    round_n(f1.recommended_z_adjust_mm.clamp(-0.035, 0.035), 4)
                } else {
                    0.0
                };
                (true, m0, rel_pct, ema_m, z_adj, f1.est_z_error_mm)
            } else {
                (false, m_prior, 100.0, m_prior, 0.0, 0.0)
            }
        } else {
            let cached_m221 = if prior.cached_m221_pct > 1.0 {
                round_n(prior.cached_m221_pct.clamp(90.0, 110.0), 1)
            } else {
                100.0
            };
            let cached_z = if prior.cached_z_adj_mm.abs() >= 0.003 {
                round_n(prior.cached_z_adj_mm.clamp(-0.035, 0.035), 4)
            } else {
                0.0
            };
            (false, m_prior, cached_m221, m_prior, cached_z, 0.0)
        };

    // Frame 2: Non-Linear PA + High-Flow Droop
    let stage1_high_r2 = stage1.is_some_and(|s| s.ok && s.r_squared >= 0.90);
    let (stage2_pa_ok, app_k0, app_exp, app_vc, app_droop, learned_scale) =
        if let Some(p2) = stage2_pa {
            // Allow up to 1.95x chute-to-bed ratio when Zone B produced a clean bracketed high-conf
            // zero-crossing (e.g. fresh PETG spool where `prior_pa_scale = 1.13` under-predicts
            // true on-bed PA ~1.7x chute tau), while keeping tight 1.60x gating on lower-conf fits.
            let max_optical_ratio = if p2.confidence >= 0.78 { 1.95 } else { 1.60 };
            let optical_outlier = stage1_ok
                && stage1_high_r2
                && s1_bed_k0 > 0.010
                && (p2.best_pa_k0 > max_optical_ratio * s1_bed_k0
                    || p2.best_pa_k0 < 0.40 * s1_bed_k0);
            if p2.ok && p2.confidence >= 0.45 && !optical_outlier {
                let k0 = round_n(p2.best_pa_k0.clamp(0.008, 0.180), 4);
                let exp = round_n(p2.best_pa_exponent.clamp(0.45, 1.0), 3);
                let vc = round_n(p2.pa_ref_vel.clamp(0.5, 10.0), 3);
                let droop = if p2.confidence >= 0.72 {
                    // Subtract finite-segment slow viscoelastic transient center lag (`~0.00075 * ve_w`)
                    // so polymer melt lag over a 12.5 mm hairpin never masquerades as steady gear slip!
                    let ve_bias = if stage1_ok { 0.00075 * s1_ve_w } else { 0.0 };
                    round_n((p2.flow_droop_beta - ve_bias).clamp(0.0, 0.00025), 7)
                } else {
                    round_n(prior.prior_flow_droop.clamp(0.0, 0.00025), 7)
                };
                let new_scale = if let Some(chute_k) = raw_chute_k0.filter(|&ck| ck > 0.005) {
                    let emp = (k0 / chute_k).clamp(0.55, 1.85);
                    round_n(0.50 * emp + 0.50 * scale_prior, 3)
                } else {
                    round_n(scale_prior, 3)
                };
                (true, k0, exp, vc, droop, new_scale)
            } else {
                (
                    false,
                    round_n(s1_bed_k0, 4),
                    round_n(s1_exp, 3),
                    round_n(s1_vc, 3),
                    round_n(prior.prior_flow_droop.clamp(0.0, 0.0012), 7),
                    round_n(scale_prior, 3),
                )
            }
        } else {
            (
                false,
                round_n(s1_bed_k0, 4),
                round_n(s1_exp, 3),
                round_n(s1_vc, 3),
                round_n(prior.prior_flow_droop.clamp(0.0, 0.0012), 7),
                round_n(scale_prior, 3),
            )
        };

    let learned_pa_k0 = if stage2_pa_ok || stage1_ok {
        let w_new = if stage2_pa_ok { 0.65 } else { 0.45 };
        if prior.prior_pa_k0 > 0.005 {
            round_n(w_new * app_k0 + (1.0 - w_new) * prior.prior_pa_k0, 4)
        } else {
            app_k0
        }
    } else {
        fallback_pa
    };

    let learned_pa_exponent = if stage2_pa_ok || stage1_ok {
        if prior.prior_pa_exponent >= 0.45 {
            round_n(0.60 * app_exp + 0.40 * prior.prior_pa_exponent, 3)
        } else {
            app_exp
        }
    } else {
        prior.prior_pa_exponent
    };

    let learned_flow_droop_beta = if stage2_pa_ok {
        if prior.prior_flow_droop > 0.0 {
            round_n(0.60 * app_droop + 0.40 * prior.prior_flow_droop, 7)
        } else {
            app_droop
        }
    } else {
        prior.prior_flow_droop
    };

    let mut summary = SmartPrimeCalSummary {
        stage1_ok,
        stage2_flow_ok,
        stage2_pa_ok,
        optical_used: stage2_flow_ok || stage2_pa_ok,
        active_m221_pct,
        measured_flow_ratio: measured_flow,
        learned_flow_ratio: learned_flow,
        z_adjust_mm: z_adjust,
        est_z_error_mm: est_z_err,
        applied_pa_k0: app_k0,
        applied_pa_exponent: app_exp,
        applied_pa_ref_vel: app_vc,
        applied_flow_droop_beta: app_droop,
        tau_decay_s: None,
        applied_ve_slow_smooth_s: 0.095,
        applied_ve_slow_weight: 0.0,
        applied_ve_lead_s: 0.0,
        learned_pa_k0,
        learned_pa_exponent,
        learned_flow_droop_beta,
        learned_pa_scale: learned_scale,
        melt_ceiling_mm3_s: melt_ceiling,
        wet_filament_warning: wet_warn,
        moisture_pop_count: pop_cnt,
    };
    if let Some(s1) = stage1 {
        summary.apply_stage1_viscoelastic(s1);
    }
    summary
}

impl SmartPrimeCalSummary {
    /// Populate 2-state viscoelastic relaxation parameters from a clean Stage-1 chute trace
    /// (also usable when `fresh_optical_cached` keeps cached optical `PA` while running a fresh
    /// Stage-1 chute rheology check at print start).
    pub fn apply_stage1_viscoelastic(&mut self, s1: &StaircaseRheologyResult) {
        if !s1.ok || s1.confidence < 0.35 {
            return;
        }
        self.tau_decay_s = s1.tau_decay_s;
        if let Some(ve_st) = s1.ve_slow_smooth_s {
            self.applied_ve_slow_smooth_s = round_n(ve_st.clamp(0.065, 0.160), 4);
            self.applied_ve_slow_weight = round_n(s1.ve_slow_weight.clamp(0.0, 0.35), 4);
        }
        self.applied_ve_lead_s = round_n(s1.ve_lead_s.clamp(-0.018, 0.018), 4);
    }
}

// ---- K2 Plus Automatic Strain-Gauge Belt Tensioners (`k2_belt_tension.py`) -

pub mod belt_tension_proto {
    pub const FUNC_VERSION: u8 = 0;
    pub const FUNC_READ_FLASH: u8 = 2;
    pub const FUNC_WRITE_FLASH: u8 = 4;
    pub const FUNC_READ_ADC: u8 = 6;
    pub const FUNC_MOVE: u8 = 8;

    pub const UNSET_U32: u32 = 0xffff_ffff;
    pub const STEP_TIME_SEC: f64 = 0.0132;
    pub const TENSION_MIN_N: f64 = -300.0;
    pub const TENSION_MAX_N: f64 = 600.0;

    /// MCU `query_finetuning` command & response from harvested K2 GD32 dictionaries.
    pub const CMD_QUERY_FINETUNING: &str =
        "query_finetuning oid=%c enable=%c speed=%u maxDist=%u filterCnt=%c";
    pub const RESP_FINETUNING_STATUS: &str = "finetuning_status oid=%c flag=%i steps=%u";
}

#[inline]
pub fn belt_parse_flash(data: &[u8]) -> Option<(u32, u32, u32)> {
    if data.len() < 13 {
        return None;
    }
    let place = u32::from_be_bytes([data[1], data[2], data[3], data[4]]);
    let idle_adc = u32::from_be_bytes([data[5], data[6], data[7], data[8]]);
    let full_adc = u32::from_be_bytes([data[9], data[10], data[11], data[12]]);
    Some((place, idle_adc, full_adc))
}

#[inline]
pub fn belt_tension_fit(idle_adc: u32, full_adc: u32, t1: f64, t2: f64) -> Option<(f64, f64)> {
    if idle_adc == belt_tension_proto::UNSET_U32
        || full_adc == belt_tension_proto::UNSET_U32
        || idle_adc == 0
        || full_adc == 0
        || idle_adc == full_adc
    {
        return None;
    }
    let slope = (t2 - t1) / ((full_adc as f64) - (idle_adc as f64));
    Some((slope, t1 - slope * (idle_adc as f64)))
}

#[inline]
pub fn belt_tension_from_adc(adc: u32, fit: (f64, f64)) -> f64 {
    (adc as f64) * fit.0 + fit.1
}

/// Stock K2 Plus nonlinear screw tightening schedule (`k2_belt_tension.next_move`).
/// Returns `Some(0)` when within `mistake` of `target` (never loosens), `None` if >200 attempts.
pub fn belt_next_move(target: f64, current: f64, attempt: usize, mistake: f64) -> Option<u32> {
    if attempt > 200 {
        return None;
    }
    if current >= target * (1.0 - mistake) {
        return Some(0);
    }
    let gap = (target - current).abs().min(10.0);
    let mut mv = (gap as isize) + 2;
    let att = attempt as isize;
    if mv > att {
        mv -= att;
    } else if attempt > 110 {
        mv = 1;
    } else if attempt > 70 {
        mv = 2;
    } else if attempt > 50 {
        mv = 3;
    } else if attempt > 40 {
        mv = 4;
    } else if attempt > 20 && mv > att - 20 {
        mv = mv + 20 - att;
    }
    Some(mv.max(1) as u32)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum BeltAxis {
    X,
    Y,
}

impl BeltAxis {
    pub fn parse(s: &str) -> Result<Self, String> {
        match s.trim().to_ascii_lowercase().as_str() {
            "x" | "mdlx" | "0" => Ok(BeltAxis::X),
            "y" | "mdly" | "1" => Ok(BeltAxis::Y),
            other => Err(format!("AXIS must be X or Y (got '{other}')")),
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            BeltAxis::X => "X",
            BeltAxis::Y => "Y",
        }
    }
}

pub trait BeltTensionBusBackend {
    /// Exchange an RS485 `0xF7` frame (`payload = [status=0, func, data...]`) with `addr`
    /// (`0x21` X or `0x22` Y) and return the raw reply frame bytes.
    fn xfer_frame(&mut self, addr: u8, tx_frame: &[u8], is_read: bool) -> Result<Vec<u8>, String>;
    fn pause_seconds(&mut self, seconds: f64);
    fn run_gcode_script(&mut self, script: &str) -> Result<(), String> {
        let _ = script;
        Ok(())
    }
    /// Current homed axes string (e.g. `"xyz"`, `"z"`, `""`).
    fn homed_axes(&self) -> &str {
        "xyz"
    }
    /// Current toolhead `[x, y, z]` position in mm.
    fn toolhead_position(&self) -> [f64; 3] {
        [175.0, 175.0, 10.0]
    }
    /// Kinematic `([min_x, min_y, min_z], [max_x, max_y, max_z])` envelope in mm.
    fn axis_limits(&self) -> ([f64; 3], [f64; 3]) {
        ([0.0, 0.0, -5.0], [350.0, 350.0, 350.0])
    }
    /// Optional `[k2_cfs]` `purge_safe_y` rear boundary so parking never enters the chute/brush.
    fn cfs_purge_safe_y(&self) -> Option<f64> {
        None
    }
    /// Whether `[hark_maintenance]` is loaded (`MAINTENANCE_DONE ITEM=belt_tensioning`).
    fn has_hark_maintenance(&self) -> bool {
        true
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BeltTensionReading {
    pub hw: String,
    pub sw: String,
    pub place: u32,
    pub idle_adc: u32,
    pub full_adc: u32,
    pub adc: u32,
    pub tension: Option<f64>,
    pub calibrated: bool,
    pub ok: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct K2BeltTensionConfig {
    pub x_addr: u8,
    pub y_addr: u8,
    pub target_n: f64,
    pub tolerance: f64,
    pub settle_mistake: f64,
    pub cal_tension_1: f64,
    pub cal_tension_2: f64,
    pub park_y_margin: f64,
}

impl Default for K2BeltTensionConfig {
    fn default() -> Self {
        Self {
            x_addr: TENSIONER_ADDR_X,
            y_addr: TENSIONER_ADDR_Y,
            target_n: 140.0,
            tolerance: 0.15,
            settle_mistake: 0.02,
            cal_tension_1: 140.0,
            cal_tension_2: 160.0,
            park_y_margin: 20.0,
        }
    }
}

#[derive(Debug, Clone)]
pub struct K2BeltTensionDriver {
    pub cfg: K2BeltTensionConfig,
    pub last_x: Option<BeltTensionReading>,
    pub last_y: Option<BeltTensionReading>,
    last_axis: Option<BeltAxis>,
}

impl K2BeltTensionDriver {
    pub fn new(cfg: K2BeltTensionConfig) -> Self {
        Self {
            cfg,
            last_x: None,
            last_y: None,
            last_axis: None,
        }
    }

    pub fn get_status(&self) -> JsonValue {
        json!({
            "x": self.last_x,
            "y": self.last_y,
        })
    }

    fn addr_for(&self, axis: BeltAxis) -> u8 {
        match axis {
            BeltAxis::X => self.cfg.x_addr,
            BeltAxis::Y => self.cfg.y_addr,
        }
    }

    /// Build, transmit, and validate a tensioner RS485 frame using `k2busd::proto`.
    pub fn request(
        &mut self,
        bus: &mut dyn BeltTensionBusBackend,
        axis: BeltAxis,
        func: u8,
        data: &[u8],
    ) -> Result<Vec<u8>, String> {
        if self.last_axis.map_or(false, |prev| prev != axis) {
            bus.pause_seconds((TENSIONER_TURNAROUND_MS as f64) / 1000.0);
        }
        self.last_axis = Some(axis);
        let addr = self.addr_for(axis);
        let mut payload = Vec::with_capacity(2 + data.len());
        payload.push(0x00);
        payload.push(func);
        payload.extend_from_slice(data);
        let tx = build_frame(addr, &payload)?;
        let is_read = matches!(
            func,
            belt_tension_proto::FUNC_VERSION
                | belt_tension_proto::FUNC_READ_FLASH
                | belt_tension_proto::FUNC_READ_ADC
        );
        let raw_rx = bus.xfer_frame(addr, &tx, is_read)?;
        let (matched, _, _) = find_reply(&raw_rx, addr, Some(func), Some(64));
        let Some(reply) = matched else {
            return Err(format!(
                "Belt tensioner {} (0x{:02x}) did not answer valid reply for func {}",
                axis.label(),
                addr,
                func
            ));
        };
        // Frame: [0xF7, addr, len, status, func, data..., crc]
        Ok(reply[5..reply.len() - 1].to_vec())
    }

    pub fn read_version(
        &mut self,
        bus: &mut dyn BeltTensionBusBackend,
        axis: BeltAxis,
    ) -> Result<(String, String), String> {
        let d = self.request(bus, axis, belt_tension_proto::FUNC_VERSION, &[])?;
        if d.len() >= 4 {
            Ok((
                format!("{:02x}{:02x}", d[0], d[1]),
                format!("{:02x}{:02x}", d[2], d[3]),
            ))
        } else {
            Ok(("?".into(), "?".into()))
        }
    }

    pub fn read_flash(
        &mut self,
        bus: &mut dyn BeltTensionBusBackend,
        axis: BeltAxis,
    ) -> Result<(u32, u32, u32), String> {
        let d = self.request(bus, axis, belt_tension_proto::FUNC_READ_FLASH, &[3])?;
        belt_parse_flash(&d)
            .ok_or_else(|| format!("Belt tensioner {}: short flash reply", axis.label()))
    }

    pub fn write_flash(
        &mut self,
        bus: &mut dyn BeltTensionBusBackend,
        axis: BeltAxis,
        place: u32,
        idle_adc: u32,
        full_adc: u32,
    ) -> Result<(), String> {
        let mut data = Vec::with_capacity(13);
        data.push(3);
        data.extend_from_slice(&place.to_be_bytes());
        data.extend_from_slice(&idle_adc.to_be_bytes());
        data.extend_from_slice(&full_adc.to_be_bytes());
        let d = self.request(bus, axis, belt_tension_proto::FUNC_WRITE_FLASH, &data)?;
        let back = belt_parse_flash(&d);
        if back != Some((place, idle_adc, full_adc)) {
            return Err(format!(
                "Belt tensioner {}: flash write read back {:?}",
                axis.label(),
                back
            ));
        }
        Ok(())
    }

    pub fn read_adc(
        &mut self,
        bus: &mut dyn BeltTensionBusBackend,
        axis: BeltAxis,
    ) -> Result<u32, String> {
        let d = self.request(bus, axis, belt_tension_proto::FUNC_READ_ADC, &[])?;
        if d.len() < 4 {
            return Err(format!("Belt tensioner {}: short ADC reply", axis.label()));
        }
        Ok(u32::from_be_bytes([d[0], d[1], d[2], d[3]]))
    }

    pub fn move_slider(
        &mut self,
        bus: &mut dyn BeltTensionBusBackend,
        axis: BeltAxis,
        tighten: bool,
        steps: u32,
    ) -> Result<Option<u32>, String> {
        if steps >= 0xffff {
            return Err("steps must be 0..65534".into());
        }
        let mut data = Vec::with_capacity(5);
        data.push(if tighten { 1 } else { 0 });
        data.extend_from_slice(&steps.to_be_bytes());
        let d = self.request(bus, axis, belt_tension_proto::FUNC_MOVE, &data)?;
        bus.pause_seconds((steps as f64) * belt_tension_proto::STEP_TIME_SEC);
        if d.len() >= 5 {
            Ok(Some(u32::from_be_bytes([d[1], d[2], d[3], d[4]])))
        } else {
            Ok(None)
        }
    }

    pub fn read_axis(
        &mut self,
        bus: &mut dyn BeltTensionBusBackend,
        axis: BeltAxis,
    ) -> Result<BeltTensionReading, String> {
        let (hw, sw) = self.read_version(bus, axis)?;
        let (place, idle_adc, full_adc) = self.read_flash(bus, axis)?;
        let fit = belt_tension_fit(
            idle_adc,
            full_adc,
            self.cfg.cal_tension_1,
            self.cfg.cal_tension_2,
        );
        let adc = self.read_adc(bus, axis)?;
        let raw_tension = fit.map(|f| belt_tension_from_adc(adc, f));
        let ok = raw_tension
            .map(|t| (t - self.cfg.target_n).abs() <= self.cfg.target_n * self.cfg.tolerance)
            .unwrap_or(false);
        let reading = BeltTensionReading {
            hw,
            sw,
            place,
            idle_adc,
            full_adc,
            adc,
            tension: raw_tension.map(|t| round_n(t, 1)),
            calibrated: fit.is_some(),
            ok,
        };
        match axis {
            BeltAxis::X => self.last_x = Some(reading.clone()),
            BeltAxis::Y => self.last_y = Some(reading.clone()),
        }
        if let Some(t) = raw_tension {
            if !(belt_tension_proto::TENSION_MIN_N < t && t < belt_tension_proto::TENSION_MAX_N) {
                return Err(format!(
                    "Belt tensioner {} reads {:.0} N: strain gauge or calibration out of bounds",
                    axis.label(),
                    t
                ));
            }
        }
        Ok(reading)
    }

    /// Tighten `axis` iteratively until within `settle_mistake` of `target_n` and persist `place`.
    pub fn tighten_axis(
        &mut self,
        bus: &mut dyn BeltTensionBusBackend,
        axis: BeltAxis,
        target_n: f64,
    ) -> Result<f64, String> {
        let info = self.read_axis(bus, axis)?;
        let fit = belt_tension_fit(
            info.idle_adc,
            info.full_adc,
            self.cfg.cal_tension_1,
            self.cfg.cal_tension_2,
        )
        .ok_or_else(|| format!("Belt tensioner {} is not calibrated", axis.label()))?;
        let mut place = info.place;
        let mut tension = belt_tension_from_adc(info.adc, fit);

        for attempt in 1..=201 {
            let Some(steps) = belt_next_move(target_n, tension, attempt, self.cfg.settle_mistake)
            else {
                return Err(format!(
                    "Belt {}: not at {:.0} N after 200 moves ({:.0} N now)",
                    axis.label(),
                    target_n,
                    tension
                ));
            };
            if steps == 0 {
                break;
            }
            self.move_slider(bus, axis, true, steps)?;
            place = place.saturating_add(steps);
            let adc = self.read_adc(bus, axis)?;
            tension = belt_tension_from_adc(adc, fit);
            if !(belt_tension_proto::TENSION_MIN_N < tension
                && tension < belt_tension_proto::TENSION_MAX_N)
            {
                return Err(format!(
                    "Belt {} reads {:.0} N while tightening: stopped",
                    axis.label(),
                    tension
                ));
            }
        }
        self.write_flash(bus, axis, place, info.idle_adc, info.full_adc)?;
        Ok(tension)
    }

    pub fn describe_reading(&self, axis: BeltAxis, info: &BeltTensionReading) -> String {
        if !info.calibrated {
            return format!(
                "{} belt: tensioner not calibrated (flash place {}, ADC {}/{}), firmware {}/{}",
                axis.label(),
                info.place,
                info.idle_adc,
                info.full_adc,
                info.hw,
                info.sw
            );
        }
        let t = info.tension.unwrap_or(0.0);
        format!(
            "{} belt: {:.0} N ({}; target {:.0} +-{:.0}%), slider at {} steps, ADC {}, firmware {}/{}",
            axis.label(),
            t,
            if info.ok { "ok" } else { "out of range" },
            self.cfg.target_n,
            self.cfg.tolerance * 100.0,
            info.place,
            info.adc,
            info.hw,
            info.sw
        )
    }

    /// `BELT_TENSION_STATUS` / `BELT_MDL_INFO`: read both X and Y strain-gauge belt tensioners.
    pub fn cmd_belt_tension_status(
        &mut self,
        bus: &mut dyn BeltTensionBusBackend,
    ) -> Result<Vec<String>, String> {
        let mut lines = Vec::with_capacity(2);
        for axis in [BeltAxis::X, BeltAxis::Y] {
            let info = self.read_axis(bus, axis)?;
            lines.push(self.describe_reading(axis, &info));
        }
        Ok(lines)
    }

    #[inline]
    pub fn park_y(&self, amax_y: f64, cfs_purge_safe_y: Option<f64>) -> f64 {
        let y = amax_y - self.cfg.park_y_margin;
        match cfs_purge_safe_y {
            Some(safe_y) => y.min(safe_y),
            None => y,
        }
    }

    fn disable_xy(bus: &mut dyn BeltTensionBusBackend) -> Result<(), String> {
        bus.run_gcode_script(
            "SET_STEPPER_ENABLE STEPPER=stepper_x ENABLE=0\nSET_STEPPER_ENABLE STEPPER=stepper_y ENABLE=0",
        )
    }

    fn work_axes(bus: &mut dyn BeltTensionBusBackend) -> Result<(), String> {
        bus.run_gcode_script("MOTOR_STALL_MODE DATA=2")?;
        bus.pause_seconds(0.3);
        bus.run_gcode_script(
            "FORCE_MOVE STEPPER=stepper_x DISTANCE=-200 VELOCITY=60\n\
             FORCE_MOVE STEPPER=stepper_y DISTANCE=200 VELOCITY=60\n\
             M400\n\
             FORCE_MOVE STEPPER=stepper_x DISTANCE=200 VELOCITY=60\n\
             FORCE_MOVE STEPPER=stepper_y DISTANCE=-200 VELOCITY=60\n\
             M400",
        )?;
        Self::disable_xy(bus)
    }

    /// `BELT_TENSION` / `BELT_MDL_SET`: home XY if needed, lift Z >= 10 mm, park at rear-center
    /// (bounded by `cfs_purge_safe_y` so `-200/+200` CoreXY `-Y` settle moves have full 200 mm
    /// front clearance), run 2 tighten + settle passes + final tighten, disable XY, and record
    /// `MAINTENANCE_DONE ITEM=belt_tensioning` when both X & Y are tensioned.
    pub fn auto_tension(
        &mut self,
        bus: &mut dyn BeltTensionBusBackend,
        axes: &[BeltAxis],
        target_n: Option<f64>,
        confirm: bool,
    ) -> Result<Vec<(BeltAxis, f64)>, String> {
        if !confirm {
            return Err(
                "BELT_TENSION moves the belt tensioners and the head: BELT_TENSION CONFIRM=1 (AXES=X, Y or XY, TARGET=N)"
                    .into(),
            );
        }
        let mut unique_axes = Vec::with_capacity(2);
        for &ax in axes {
            if !unique_axes.contains(&ax) {
                unique_axes.push(ax);
            }
        }
        if unique_axes.is_empty() {
            return Err("AXES must include X and/or Y".into());
        }
        let target = target_n.unwrap_or(self.cfg.target_n);
        if !(0.0 < target && target <= 300.0) {
            return Err("TARGET must be in (0, 300] N".into());
        }

        let homed_before = bus.homed_axes().to_ascii_lowercase();
        if !homed_before.contains('x') || !homed_before.contains('y') {
            bus.run_gcode_script("G28 X Y")?;
        }
        let homed_now = bus.homed_axes().to_ascii_lowercase();
        let pos = bus.toolhead_position();
        let (amin, amax) = bus.axis_limits();
        let park_x = 0.5 * (amin[0] + amax[0]);
        let park_y = self.park_y(amax[1], bus.cfs_purge_safe_y());

        bus.run_gcode_script("G90")?;
        if homed_now.contains('z') && pos[2] < 10.0 {
            bus.run_gcode_script("G1 Z10 F600")?;
        }
        bus.run_gcode_script(&format!("G1 X{park_x:.1} Y{park_y:.1} F6000\nM400"))?;
        Self::disable_xy(bus)?;

        let mut results = Vec::with_capacity(unique_axes.len());
        for &ax in &unique_axes {
            for _pass in 0..2 {
                self.tighten_axis(bus, ax, target)?;
                Self::work_axes(bus)?;
            }
            let final_t = self.tighten_axis(bus, ax, target)?;
            results.push((ax, round_n(final_t, 1)));
        }

        Self::disable_xy(bus)?;
        for &ax in &unique_axes {
            let _ = self.read_axis(bus, ax)?;
        }
        if unique_axes.contains(&BeltAxis::X)
            && unique_axes.contains(&BeltAxis::Y)
            && bus.has_hark_maintenance()
        {
            bus.run_gcode_script("MAINTENANCE_DONE ITEM=belt_tensioning")?;
        }
        Ok(results)
    }

    /// `BELT_TENSION_MOVE` / `BELT_MDL_MOVE`: manual service slider step (`STEPS=1..=2000`, `DIR=0|1`)
    /// with flash `place` update clamped at `0` (`k2_belt_tension.cmd_BELT_TENSION_MOVE`).
    pub fn cmd_belt_tension_move(
        &mut self,
        bus: &mut dyn BeltTensionBusBackend,
        axis: BeltAxis,
        steps: u32,
        tighten: bool,
        confirm: bool,
    ) -> Result<(Option<u32>, BeltTensionReading, Vec<String>), String> {
        if !confirm {
            return Err(
                "BELT_TENSION_MOVE AXIS=X|Y STEPS=n DIR=0|1 CONFIRM=1 (1 tightens)".into(),
            );
        }
        if !(1..=2000).contains(&steps) {
            return Err("STEPS must be within 1..=2000".into());
        }
        let info = self.read_axis(bus, axis)?;
        let moved = self.move_slider(bus, axis, tighten, steps)?;
        let new_place = if tighten {
            info.place.saturating_add(steps)
        } else {
            info.place.saturating_sub(steps)
        };
        self.write_flash(bus, axis, new_place, info.idle_adc, info.full_adc)?;
        let updated = self.read_axis(bus, axis)?;
        let dir_word = if tighten { "tighter" } else { "looser" };
        let moved_str = moved
            .map(|m| m.to_string())
            .unwrap_or_else(|| "None".to_string());
        let msgs = vec![
            format!(
                "{} tensioner moved {} steps {} (module says {})",
                axis.label(),
                steps,
                dir_word,
                moved_str
            ),
            self.describe_reading(axis, &updated),
        ];
        Ok((moved, updated, msgs))
    }

    /// `BELT_TENSION_CALIBRATE` / `BELT_MDL_CAL`: factory two-point strain-gauge calibration
    /// (`STEP=0` zeroes slider `place`; `STEP=1` records `idle_adc`; `STEP=2` records `full_adc`).
    pub fn cmd_belt_tension_calibrate(
        &mut self,
        bus: &mut dyn BeltTensionBusBackend,
        axis: BeltAxis,
        step: u8,
        tension_override: Option<f64>,
        confirm: bool,
    ) -> Result<String, String> {
        if !confirm {
            return Err(
                "BELT_TENSION_CALIBRATE AXIS=X|Y STEP=0|1|2 [TENSION=N] CONFIRM=1".into(),
            );
        }
        if step > 2 {
            return Err("STEP must be 0, 1, or 2".into());
        }
        let (place, idle_adc, full_adc) = self.read_flash(bus, axis)?;
        if step == 0 {
            self.write_flash(bus, axis, 0, idle_adc, full_adc)?;
            return Ok(format!("{} tensioner: slider position zeroed", axis.label()));
        }
        let default_t = if step == 1 {
            self.cfg.cal_tension_1
        } else {
            self.cfg.cal_tension_2
        };
        let tension = tension_override.unwrap_or(default_t);
        if !(tension > 0.0) {
            return Err("TENSION must be above 0".into());
        }
        let adc = self.read_adc(bus, axis)?;
        if step == 1 {
            self.write_flash(bus, axis, place, adc, full_adc)?;
        } else {
            self.write_flash(bus, axis, place, idle_adc, adc)?;
        }
        Ok(format!(
            "{} tensioner: ADC {} recorded for {:.0} N (point {}; cal_tension_{} in the config must say {:.0})",
            axis.label(),
            adc,
            tension,
            step,
            step,
            tension
        ))
    }
}

// ============================================================================
// In-Print Extrusion Health & Fault Attribution (HX711 Load Cell + FOC `iq`)
// ============================================================================

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct SideRfidSpoolInfo {
    pub raw_record: String,
    pub date_code: String,
    pub supplier: String,
    pub batch: String,
    pub mat_id: String,
    pub color_hex: String,
    pub length_m: String,
    pub serial_num: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct SideRfidDiag {
    pub fw_tag: String,
    pub fm175xx_ok: bool,
    pub chip_version: u8,
    pub card_valid: bool,
    pub pa6_high: bool,
    pub reads_ok: u8,
    pub i2c_errors: u8,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct SideRfidMeta {
    pub tag_kind: String,
    pub uid_hex: String,
    pub ndef_kind: String,
    pub payload: String,
    pub spoolman_id: Option<u32>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SideRfidStatus {
    pub addr: u8,
    pub version: String,
    pub diag: Option<SideRfidDiag>,
    pub raw_tag: String,
    pub spool: Option<SideRfidSpoolInfo>,
    pub meta: Option<SideRfidMeta>,
}

/// Extract a numeric Spoolman spool ID from `web+spoolman:s-42`, `spool:108`, or `SPOOLMAN:42`.
pub fn parse_spoolman_id(payload: &str) -> Option<u32> {
    let lower = payload.trim().to_ascii_lowercase();
    for prefix in ["web+spoolman:s-", "spoolman:s-", "spoolman:", "spool:"] {
        if let Some(rest) = lower.strip_prefix(prefix) {
            let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
            if let Ok(id) = digits.parse::<u32>() {
                return Some(id);
            }
        }
    }
    None
}

/// Parse a 40-byte Creality side-spool RFID ASCII string (identical field map to CFS `0x02`).
pub fn parse_creality_spool_record(raw: &str) -> Option<SideRfidSpoolInfo> {
    let b = raw.as_bytes();
    if b.len() != 40 || !b.iter().all(|c| c.is_ascii_graphic()) {
        return None;
    }
    Some(SideRfidSpoolInfo {
        raw_record: raw.to_string(),
        date_code: raw[0..5].to_string(),
        supplier: raw[5..9].to_string(),
        batch: raw[9..11].to_string(),
        mat_id: raw[11..17].to_string(),
        color_hex: raw[18..24].to_string(),
        length_m: raw[24..28].to_string(),
        serial_num: raw[28..34].to_string(),
    })
}

/// Pure-Rust side-spool RFID reader driver (`0x11`, `rfd0_010_G21` / `k2rfid-fw`).
#[derive(Debug, Clone)]
pub struct K2SideRfidDriver {
    pub addr: u8,
    pub last_status: Option<SideRfidStatus>,
}

impl K2SideRfidDriver {
    pub const ADDR_DEFAULT: u8 = 0x11;
    pub const FUNC_READ_TAG: u8 = 0x02;
    pub const FUNC_READ_DIAG: u8 = 0x0F;
    pub const FUNC_READ_VERSION: u8 = 0x14;
    pub const FUNC_READ_META: u8 = 0x15;

    pub fn new(addr: u8) -> Self {
        Self {
            addr,
            last_status: None,
        }
    }

    pub fn get_status(&self) -> JsonValue {
        match &self.last_status {
            Some(st) => serde_json::to_value(st).unwrap_or_else(|_| json!({})),
            None => json!({ "addr": self.addr, "version": null, "spool": null }),
        }
    }

    fn request(
        &self,
        bus: &mut dyn BeltTensionBusBackend,
        func: u8,
    ) -> Result<Vec<u8>, String> {
        let tx = build_frame(self.addr, &[0x00, func])?;
        let raw_rx = bus.xfer_frame(self.addr, &tx, true)?;
        let (matched, _, _) = find_reply(&raw_rx, self.addr, Some(func), Some(80));
        let Some(reply) = matched else {
            return Err(format!(
                "Side RFID reader (0x{:02x}) did not answer func 0x{:02x}",
                self.addr, func
            ));
        };
        Ok(reply[5..reply.len() - 1].to_vec())
    }

    pub fn read_status(
        &mut self,
        bus: &mut dyn BeltTensionBusBackend,
        read_tag: bool,
    ) -> Result<SideRfidStatus, String> {
        let ver_raw = self.request(bus, Self::FUNC_READ_VERSION)?;
        let nul = ver_raw.iter().position(|&b| b == 0).unwrap_or(ver_raw.len());
        let mut version = String::from_utf8_lossy(&ver_raw[..nul]).into_owned();
        if ver_raw.len() >= 16 && ver_raw[3] == 0 && ver_raw[4..8] == *b"k2r0" {
            let tag_end = ver_raw[4..16]
                .iter()
                .position(|&b| b == 0)
                .unwrap_or(12);
            let fw_tag = String::from_utf8_lossy(&ver_raw[4..4 + tag_end]);
            version = format!("{version} ({fw_tag})");
        }

        let diag = self.request(bus, Self::FUNC_READ_DIAG).ok().and_then(|d| {
            if d.len() >= 18 {
                let end = d[0..12].iter().position(|&b| b == 0).unwrap_or(12);
                Some(SideRfidDiag {
                    fw_tag: String::from_utf8_lossy(&d[0..end]).into_owned(),
                    fm175xx_ok: d[12] != 0,
                    chip_version: d[13],
                    card_valid: d[14] != 0,
                    pa6_high: d[15] != 0,
                    reads_ok: d[16],
                    i2c_errors: d[17],
                })
            } else {
                None
            }
        });

        let meta = self.request(bus, Self::FUNC_READ_META).ok().and_then(|m| {
            if m.len() >= 11 && m[0] != 0 {
                let tag_kind = match m[0] {
                    1 => "creality_mifare",
                    2 => "plain_mifare",
                    3 => "ntag_ndef",
                    4 => "ntag_raw",
                    _ => "unknown",
                }
                .to_string();
                let uid_len = (m[1] as usize).min(7);
                let mut uid_hex = String::with_capacity(uid_len * 2);
                for &b in &m[2..2 + uid_len] {
                    let _ = std::fmt::Write::write_fmt(&mut uid_hex, format_args!("{b:02X}"));
                }
                let ndef_kind = match m[9] {
                    0 => "none",
                    1 => "text",
                    2 => "uri",
                    3 => "json",
                    4 => "spoolman",
                    _ => "other",
                }
                .to_string();
                let plen = (m[10] as usize).min(m.len().saturating_sub(11));
                let payload = String::from_utf8_lossy(&m[11..11 + plen]).into_owned();
                let spoolman_id = parse_spoolman_id(&payload);
                Some(SideRfidMeta {
                    tag_kind,
                    uid_hex,
                    ndef_kind,
                    payload,
                    spoolman_id,
                })
            } else {
                None
            }
        });

        let (raw_tag, spool) = if read_tag {
            let t_raw = self.request(bus, Self::FUNC_READ_TAG)?;
            let s = String::from_utf8_lossy(&t_raw).trim_matches('\0').to_string();
            let parsed = parse_creality_spool_record(&s);
            (s, parsed)
        } else if let Some(prev) = &self.last_status {
            (prev.raw_tag.clone(), prev.spool.clone())
        } else {
            ("unknown".to_string(), None)
        };

        let st = SideRfidStatus {
            addr: self.addr,
            version,
            diag,
            raw_tag,
            spool,
            meta,
        };
        self.last_status = Some(st.clone());
        Ok(st)
    }

    pub fn describe(&self, st: &SideRfidStatus) -> String {
        let diag_str = match &st.diag {
            Some(d) => format!(
                "fw={} fm175xx_ok={} chip=0x{:02x} latched={} pa6={} reads={} i2c_err={}",
                d.fw_tag, d.fm175xx_ok, d.chip_version, d.card_valid, d.pa6_high, d.reads_ok, d.i2c_errors
            ),
            None => "stock-rfid (no 0x0F diag)".to_string(),
        };
        let meta_str = match &st.meta {
            Some(m) if !m.payload.is_empty() => format!(
                " meta=({} uid={} {}:{})",
                m.tag_kind, m.uid_hex, m.ndef_kind, m.payload
            ),
            Some(m) => format!(" meta=({} uid={})", m.tag_kind, m.uid_hex),
            None => String::new(),
        };
        match &st.spool {
            Some(sp) => format!(
                "Side RFID (0x{:02x}): ver={} [{}]{} spool mat={} color=#{} len={}m batch={} ({})",
                st.addr, st.version, diag_str, meta_str, sp.mat_id, sp.color_hex, sp.length_m, sp.batch, sp.raw_record
            ),
            None => format!(
                "Side RFID (0x{:02x}): ver={} [{}]{} tag={}",
                st.addr, st.version, diag_str, meta_str, st.raw_tag
            ),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ExtrusionHealthAction {
    Log,
    Derate,
    Pause,
}

impl ExtrusionHealthAction {
    pub fn parse(raw: &str) -> Result<Self, String> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "log" | "warn" => Ok(Self::Log),
            "derate" | "slow" => Ok(Self::Derate),
            "pause" => Ok(Self::Pause),
            other => Err(format!(
                "invalid extrusion health ACTION={other:?} (expected log, derate, or pause)"
            )),
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Log => "log",
            Self::Derate => "derate",
            Self::Pause => "pause",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ExtrusionFaultKind {
    Healthy,
    PartialClog,
    UpstreamTangle,
    FilamentSlip,
}

impl ExtrusionFaultKind {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Healthy => "healthy",
            Self::PartialClog => "partial_clog",
            Self::UpstreamTangle => "upstream_tangle",
            Self::FilamentSlip => "filament_slip",
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ExtrusionHealthConfig {
    pub enabled: bool,
    pub action: ExtrusionHealthAction,
    pub poll_interval_s: f64,
    pub min_eval_flow_mm3_s: f64,
    pub clog_force_ratio: f64,
    pub severe_clog_force_ratio: f64,
    pub tangle_iq_ratio: f64,
    pub grind_force_ratio: f64,
    pub confirm_count: u32,
}

impl Default for ExtrusionHealthConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            action: ExtrusionHealthAction::Pause,
            poll_interval_s: 2.0,
            min_eval_flow_mm3_s: 3.5,
            clog_force_ratio: 1.70,
            severe_clog_force_ratio: 2.35,
            tangle_iq_ratio: 1.80,
            grind_force_ratio: 0.28,
            confirm_count: 3,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum ExtrusionHealthDecision {
    Healthy,
    Warning(String),
    DerateMaxFlow { new_max_flow_mm3_s: f64, reason: String },
    PausePrint { fault: ExtrusionFaultKind, reason: String },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ExtrusionHealthSample {
    pub print_time: f64,
    pub flow_mm3_s: f64,
    pub nozzle_force_counts: Option<f64>,
    pub expected_force_counts: Option<f64>,
    pub force_ratio: Option<f64>,
    pub motor_iq_a: Option<f64>,
    pub expected_net_iq_a: Option<f64>,
    pub iq_ratio: Option<f64>,
    pub verdict: ExtrusionFaultKind,
}

pub const MAX_PRINT_TELEMETRY_ROWS: usize = 2048;

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct PrintTelemetryContext {
    pub x_mm: f64,
    pub y_mm: f64,
    pub z_mm: f64,
    pub layer: Option<u32>,
    pub nozzle_temp_c: f64,
    pub nozzle_target_c: f64,
    pub heater_pwm: f64,
    pub ff_pwm: f64,
    pub chamber_temp_c: Option<f64>,
    pub part_fan_speed: f64,
    pub speed_e_raw: Option<f64>,
    pub iq_x_a: Option<f64>,
    pub iq_y_a: Option<f64>,
    pub temp_x_c: Option<f64>,
    pub temp_y_c: Option<f64>,
    pub temp_e_c: Option<f64>,
    pub eff_accel_mm_s2: Option<f64>,
    pub z_taper_start_mm: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PrintTelemetryRow {
    pub print_time: f64,
    pub z_mm: f64,
    pub layer: Option<u32>,
    pub flow_mm3_s: f64,
    pub prev_flow_mm3_s: f64,
    pub steady: bool,
    pub nozzle_temp_c: f64,
    pub nozzle_target_c: f64,
    pub heater_pwm: f64,
    pub ff_pwm: f64,
    pub chamber_temp_c: Option<f64>,
    pub part_fan_speed: f64,
    pub raw_hx711: Option<f64>,
    pub rest_raw_counts: Option<f64>,
    pub nozzle_force_counts: Option<f64>,
    pub iq_e_a: Option<f64>,
    pub net_iq_e_a: Option<f64>,
    pub speed_e_raw: Option<f64>,
    pub iq_x_a: Option<f64>,
    pub iq_y_a: Option<f64>,
    pub temp_x_c: Option<f64>,
    pub temp_y_c: Option<f64>,
    pub temp_e_c: Option<f64>,
    pub eff_accel_mm_s2: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PowerLawFitSummary {
    pub sample_count: usize,
    pub flow_min_mm3_s: f64,
    pub flow_max_mm3_s: f64,
    pub exponent_n: f64,
    pub scale_k: f64,
    pub r2: f64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct CoreXyTorqueBandSummary {
    pub sample_count: usize,
    pub mean_eff_accel_mm_s2: f64,
    pub rms_iq_x_a: f64,
    pub rms_iq_y_a: f64,
    pub peak_iq_x_a: f64,
    pub peak_iq_y_a: f64,
    pub ab_rms_ratio: Option<f64>,
    pub peak_temp_x_c: Option<f64>,
    pub peak_temp_y_c: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PrintModelReport {
    pub filename: String,
    pub total_rows: usize,
    pub steady_extrude_rows: usize,
    pub zero_flow_rows: usize,
    pub max_printed_z_mm: f64,
    pub active_pa_exponent: f64,
    pub motor_iq_power_law: Option<PowerLawFitSummary>,
    pub nozzle_force_power_law: Option<PowerLawFitSummary>,
    pub recommended_pa_exponent_ema: Option<f64>,
    pub encoder_speed_samples: usize,
    pub encoder_speed_per_mm3_s: Option<f64>,
    pub encoder_mean_speed_ratio: Option<f64>,
    pub encoder_min_speed_ratio: Option<f64>,
    pub encoder_droop_per_mm3_s: Option<f64>,
    pub tare_start_counts: Option<f64>,
    pub tare_end_counts: Option<f64>,
    pub tare_drift_counts: Option<f64>,
    pub tare_slope_counts_per_c: Option<f64>,
    pub tare_fan_delta_counts: Option<f64>,
    pub corexy_low_z: CoreXyTorqueBandSummary,
    pub corexy_high_z_tapered: CoreXyTorqueBandSummary,
    pub peak_extruder_temp_c: Option<f64>,
    pub hotend_thermal: Option<crate::mcu::HeaterThermalModelSnapshot>,
    pub surface_audit: Option<PostPrintSurfaceAuditResult>,
}

#[derive(Debug, Clone)]
pub struct ExtrusionHealthMonitor {
    pub cfg: ExtrusionHealthConfig,
    /// Calibrated Carreau nozzle force model: `F_hat(Q) = force_k_counts * Q^pa_exponent`.
    pub rest_raw_counts: Option<f64>,
    pub force_polarity: f64,
    pub force_k_counts: f64,
    /// Unadapted Stage-1 open-air chute force scale `K` (never inflated by layer-squeeze
    /// adaptation) used as a conservative floor when checking true air-print collapse.
    pub open_air_force_k_counts: f64,
    pub pa_exponent: f64,
    pub noise_counts: f64,
    /// Calibrated Extruder FOC motor torque current model: `|iq|_hat(Q) = iq_rest_a + iq_k_a * Q^pa_exponent`.
    pub iq_rest_a: f64,
    pub iq_k_a: f64,
    /// Flow rate `Q` (mm^3/s) at which Stage 1 sampled `iq_high`, used to preserve `iq` scale
    /// accurately when `sync_active_pa_exponent` transitions from Stage-1 `n` to optical `n`.
    pub iq_seed_q_ref: f64,
    /// Non-blocking 2-phase HX711 capture state (`None` = idle, `Some(t)` = armed at monotonic `t`).
    pub armed_at_monotonic: Option<f64>,
    pub last_poll_monotonic: Option<f64>,
    pub was_printing: bool,
    pub just_started_print: bool,
    pub just_finished_print: bool,
    pub poll_counter: u64,
    pub derated_this_print: bool,
    pub tripped_this_print: bool,
    pub clog_streak: u32,
    pub tangle_streak: u32,
    pub slip_streak: u32,
    pub polarity_flip_streak: u32,
    pub layer_squeeze_adapt_remaining: u8,
    pub layer_squeeze_adapted: bool,
    pub learn_force_samples: Vec<(f64, f64)>,
    pub learn_iq_samples: Vec<(f64, f64)>,
    pub last_sample: Option<ExtrusionHealthSample>,
    pub last_event: Option<String>,
    pub fault_counts: BTreeMap<String, u64>,
    /// Bounded (`<= 2,048` rows) in-print multi-physics model validation buffer.
    pub telemetry_rows: Vec<PrintTelemetryRow>,
    pub telemetry_decimate_stride: u32,
    pub z_taper_start_mm: f64,
    pub max_printed_z: f64,
    pub top_layer_xy_sum: (f64, f64),
    pub top_layer_xy_count: u32,
    pub last_model_report: Option<PrintModelReport>,
}

impl Default for ExtrusionHealthMonitor {
    fn default() -> Self {
        Self::new(ExtrusionHealthConfig::default())
    }
}

impl ExtrusionHealthMonitor {
    pub fn new(cfg: ExtrusionHealthConfig) -> Self {
        Self {
            cfg,
            rest_raw_counts: None,
            force_polarity: -1.0,
            force_k_counts: 0.0,
            open_air_force_k_counts: 0.0,
            pa_exponent: 0.68,
            noise_counts: 200.0,
            iq_rest_a: 0.08,
            iq_k_a: 0.0,
            iq_seed_q_ref: 12.0,
            armed_at_monotonic: None,
            last_poll_monotonic: None,
            was_printing: false,
            just_started_print: false,
            just_finished_print: false,
            poll_counter: 0,
            derated_this_print: false,
            tripped_this_print: false,
            clog_streak: 0,
            tangle_streak: 0,
            slip_streak: 0,
            polarity_flip_streak: 0,
            layer_squeeze_adapt_remaining: 0,
            layer_squeeze_adapted: false,
            learn_force_samples: Vec::new(),
            learn_iq_samples: Vec::new(),
            last_sample: None,
            last_event: None,
            fault_counts: BTreeMap::new(),
            telemetry_rows: Vec::new(),
            telemetry_decimate_stride: 1,
            z_taper_start_mm: 20.0,
            max_printed_z: 0.0,
            top_layer_xy_sum: (0.0, 0.0),
            top_layer_xy_count: 0,
            last_model_report: None,
        }
    }

    /// Seed the Carreau nozzle-force & FOC motor-torque curves directly from `SMART_PRIME_CAL` Stage 1.
    pub fn seed_from_stage1(
        &mut self,
        s1: &StaircaseRheologyResult,
        foc_iq_rest_and_high: Option<(f64, f64, f64)>,
    ) {
        if s1.rest_raw_counts.is_finite() && s1.rest_raw_counts.abs() > 1.0 {
            self.rest_raw_counts = Some(s1.rest_raw_counts);
            self.force_polarity = if s1.force_polarity < 0.0 { -1.0 } else { 1.0 };
            if s1.noise_counts > 0.0 {
                self.noise_counts = s1.noise_counts.max(50.0);
            }
        }
        if s1.ok && s1.force_k_counts > 10.0 {
            self.force_k_counts = s1.force_k_counts;
            self.open_air_force_k_counts = s1.force_k_counts;
            self.pa_exponent = s1.pa_exponent.clamp(0.45, 1.0);
            self.layer_squeeze_adapt_remaining = 4;
            self.layer_squeeze_adapted = false;
            self.learn_force_samples.clear();
        }
        if let Some((iq_rest, q_high, iq_high)) = foc_iq_rest_and_high {
            let rest_abs = iq_rest.abs().clamp(0.01, 0.45);
            self.iq_rest_a = rest_abs;
            if q_high >= 2.0 && iq_high.abs() > rest_abs + 0.03 {
                let net = iq_high.abs() - rest_abs;
                self.iq_seed_q_ref = q_high.clamp(2.0, 60.0);
                self.iq_k_a = (net / q_high.powf(self.pa_exponent)).clamp(0.005, 0.50);
                self.learn_iq_samples.clear();
            }
        }
        self.reset_streaks();
    }

    /// Synchronize `pa_exponent` with the active fused optical/slot `SET_PRESSURE_ADVANCE EXPONENT=`
    /// while preserving expected force scale at `Q_ref = 12.0 mm^3/s` and `iq` scale at the true
    /// Stage-1 `iq_seed_q_ref`.
    pub fn sync_active_pa_exponent(&mut self, new_exp: f64) {
        if !new_exp.is_finite() {
            return;
        }
        let clamped = new_exp.clamp(0.45, 1.0);
        if (clamped - self.pa_exponent).abs() > 1.0e-3 {
            let de = self.pa_exponent - clamped;
            if self.iq_k_a > 0.0 {
                let scale_iq = self.iq_seed_q_ref.clamp(2.0, 60.0).powf(de);
                self.iq_k_a = (self.iq_k_a * scale_iq).clamp(0.005, 0.50);
            }
            if self.force_k_counts > 10.0 {
                let scale_12 = 12.0_f64.powf(de);
                self.force_k_counts *= scale_12;
            }
            if self.open_air_force_k_counts > 10.0 {
                let scale_12 = 12.0_f64.powf(de);
                self.open_air_force_k_counts *= scale_12;
            }
            self.pa_exponent = clamped;
        }
    }

    pub fn reset_streaks(&mut self) {
        self.clog_streak = 0;
        self.tangle_streak = 0;
        self.slip_streak = 0;
        self.polarity_flip_streak = 0;
    }

    pub fn on_print_state(&mut self, printing: bool) {
        if printing && !self.was_printing {
            self.reset_streaks();
            self.derated_this_print = false;
            self.tripped_this_print = false;
            self.armed_at_monotonic = None;
            self.just_started_print = true;
            self.just_finished_print = false;
            self.poll_counter = 0;
            self.telemetry_rows.clear();
            self.telemetry_decimate_stride = 1;
            self.max_printed_z = 0.0;
            self.top_layer_xy_sum = (0.0, 0.0);
            self.top_layer_xy_count = 0;
        } else if !printing {
            if self.was_printing && !self.telemetry_rows.is_empty() {
                self.just_finished_print = true;
            }
            self.armed_at_monotonic = None;
        }
        self.was_printing = printing;
    }

    /// Evaluate a paired `(print_time, commanded_flow_mm3_s, raw_hx711_median, foc_iq_amps)`
    /// observation during active printing or travel.
    pub fn evaluate_observation(
        &mut self,
        print_time: f64,
        flow_mm3_s: f64,
        prev_flow_mm3_s: f64,
        raw_hx711_opt: Option<f64>,
        foc_iq_opt: Option<f64>,
    ) -> ExtrusionHealthDecision {
        // 1. Zero-flow travel / retract window: track thermal strain-gauge rest drift & idle FOC current!
        if flow_mm3_s <= 0.20 {
            if prev_flow_mm3_s <= 0.20 {
                if let Some(raw) = raw_hx711_opt.filter(|v| v.is_finite()) {
                    match self.rest_raw_counts {
                        None => self.rest_raw_counts = Some(raw),
                        Some(prev_rest) => {
                            // Reject bed-contact spikes (> 90,000 counts) while allowing 100%-fan
                            // strain-gauge thermal drift (~30,000-50,000 counts over 10+ min) to re-zero.
                            if (raw - prev_rest).abs() < 90_000.0 {
                                self.rest_raw_counts = Some(0.70 * prev_rest + 0.30 * raw);
                            }
                        }
                    }
                }
                if let Some(iq) = foc_iq_opt.filter(|v| v.is_finite()) {
                    let iq_abs = iq.abs();
                    if iq_abs < 0.35 {
                        self.iq_rest_a = 0.80 * self.iq_rest_a + 0.20 * iq_abs;
                    }
                }
            } else if let (Some(raw), Some(prev_rest)) = (
                raw_hx711_opt.filter(|v| v.is_finite()),
                self.rest_raw_counts,
            ) {
                // Fast prints often have <300 ms travels (`flow <= 0.20` while `prev_flow > 0.20`).
                // Residual melt pressure can only push `signed = force_polarity * (raw - prev_rest)`
                // positive; when `signed < 0` (non-extrusion direction) and the extruder motor is
                // quiescent (`|iq| < 0.35 A`, excluding active retraction yank), safely track
                // downward thermal tare drift without ever absorbing residual melt pressure.
                let motor_idle = foc_iq_opt.map_or(true, |iq| iq.is_finite() && iq.abs() < 0.35);
                let signed = self.force_polarity * (raw - prev_rest);
                if motor_idle && signed > -90_000.0 && signed < 0.0 {
                    self.rest_raw_counts = Some(0.70 * prev_rest + 0.30 * raw);
                }
            }
            return ExtrusionHealthDecision::Healthy;
        }

        if !self.cfg.enabled || self.tripped_this_print || flow_mm3_s < self.cfg.min_eval_flow_mm3_s {
            return ExtrusionHealthDecision::Healthy;
        }

        // Require quasi-steady extrusion across the 300 ms lookback (matching `record_print_telemetry`
        // `0.78..1.25`) so deretraction / PA deceleration viscoelastic pressure decay never
        // inflates `F_ratio` or masquerades as clogs, tangles, or slips.
        if prev_flow_mm3_s < 0.78 * flow_mm3_s || prev_flow_mm3_s > 1.25 * flow_mm3_s {
            return ExtrusionHealthDecision::Healthy;
        }

        let q_pow = flow_mm3_s.powf(self.pa_exponent.clamp(0.45, 1.0));
        let nozzle_force = match (raw_hx711_opt, self.rest_raw_counts) {
            (Some(raw), Some(rest)) if raw.is_finite() => {
                let signed = self.force_polarity * (raw - rest);
                // If unseeded polarity was inverted on a manual print, require 3 consecutive
                // strong steady-flow observations before flipping so single transients cannot invert it.
                if self.force_k_counts <= 0.0 && signed < -8.0 * self.noise_counts {
                    self.polarity_flip_streak += 1;
                    if self.polarity_flip_streak >= 3 {
                        self.force_polarity = -self.force_polarity;
                        self.polarity_flip_streak = 0;
                        Some((-signed).max(0.0))
                    } else {
                        Some(0.0)
                    }
                } else {
                    self.polarity_flip_streak = 0;
                    Some(signed.max(0.0))
                }
            }
            _ => None,
        };

        // Self-learn baseline if print started without Stage-1 SmartPrime (`force_k_counts == 0` / `iq_k_a == 0`)
        if self.force_k_counts <= 0.0 {
            if let Some(nf) = nozzle_force {
                if nf > 4.0 * self.noise_counts && q_pow > 0.5 {
                    self.learn_force_samples.push((q_pow, nf));
                    if self.learn_force_samples.len() >= 3 {
                        let sum_k: f64 = self
                            .learn_force_samples
                            .iter()
                            .map(|&(qp, f)| f / qp)
                            .sum();
                        self.force_k_counts =
                            sum_k / (self.learn_force_samples.len() as f64);
                    }
                }
            }
        }
        if self.iq_k_a <= 0.0 {
            if let Some(iq) = foc_iq_opt.filter(|v| v.is_finite()) {
                let net = (iq.abs() - self.iq_rest_a).max(0.0);
                if net > 0.04 && q_pow > 0.5 {
                    self.learn_iq_samples.push((q_pow, net));
                    if self.learn_iq_samples.len() >= 3 {
                        let sum_k: f64 = self
                            .learn_iq_samples
                            .iter()
                            .map(|&(qp, niq)| niq / qp)
                            .sum();
                        self.iq_k_a =
                            (sum_k / (self.learn_iq_samples.len() as f64)).clamp(0.005, 0.50);
                    }
                }
            }
        }

        if self.layer_squeeze_adapt_remaining > 0 && self.force_k_counts > 10.0 {
            if let Some(nf) = nozzle_force {
                // High-flow cold-core bursts at print start (`Q > 13 mm^3/s` with `|iq| >= 0.88 A`,
                // e.g. uncapped 18 mm^3/s PETG solid bottom infill) should trigger `DerateMaxFlow`
                // WITHOUT burning the chute-to-bed squeeze-adaptation budget!
                let is_hi_flow_startup_burst = !self.layer_squeeze_adapted
                    && flow_mm3_s > 13.0
                    && foc_iq_opt.is_some_and(|iq| iq.abs() >= 0.88);
                if !is_hi_flow_startup_burst {
                    let ef0 = (self.force_k_counts * q_pow).max(3.0 * self.noise_counts);
                    let open_k = if self.open_air_force_k_counts > 10.0 {
                        self.open_air_force_k_counts
                    } else {
                        self.force_k_counts
                    };
                    let open_ef = (open_k * q_pow).max(3.0 * self.noise_counts);
                    let prev_rem = self.layer_squeeze_adapt_remaining;
                    self.layer_squeeze_adapt_remaining -= 1;
                    // If an initial high-flow burst already triggered `derated_this_print` before
                    // any normal-flow on-bed sample was seen (`!layer_squeeze_adapted`), still
                    // allow ONE bounded chute-to-bed baseline adaptation once flow settles to
                    // normal printing (`Q <= 13 mm^3/s`, `|iq| < 0.86 A`, `nf <= 2.55x open_air`),
                    // capping `force_k` at `2.15x` open-air so genuine severe clogs ALWAYS trip!
                    let first_bed_post_derate = !self.layer_squeeze_adapted
                        && self.derated_this_print
                        && flow_mm3_s <= 13.0
                        && nf <= 2.55 * open_ef;
                    let motor_ok = foc_iq_opt.map_or(true, |iq| iq.abs() < 0.86)
                        && (first_bed_post_derate
                            || (self.clog_streak == 0 && !self.derated_this_print));
                    // On the first steady normal-flow sample (`prev_rem == 4`), on bounded
                    // post-derate bed adaptation, or while continuing an active squeeze adaptation,
                    // adapt from `>= 1.50x`. If sample #1 already matched open-air (`~1.0x`), keep
                    // the strict `> 2.2x` gate so a sudden mid-print clog still trips.
                    let squeeze_thresh = if (prev_rem == 4
                        || self.layer_squeeze_adapted
                        || first_bed_post_derate)
                        && foc_iq_opt.map_or(true, |iq| iq.abs() < 0.86)
                    {
                        1.50
                    } else {
                        2.20
                    };
                    let adapted_force = if nf > squeeze_thresh * ef0 && motor_ok && q_pow > 0.5 {
                        let raw_obs_k = nf / q_pow;
                        let obs_k = if first_bed_post_derate {
                            raw_obs_k.min(2.15 * open_k)
                        } else {
                            raw_obs_k
                        };
                        self.force_k_counts = if !self.layer_squeeze_adapted {
                            obs_k
                        } else {
                            0.45 * self.force_k_counts + 0.55 * obs_k
                        };
                        if first_bed_post_derate {
                            self.clog_streak = 0;
                        }
                        self.layer_squeeze_adapted = true;
                        true
                    } else {
                        false
                    };
                    // Open-air chute Stage-1 `iq_k_a` misses both nozzle-to-bed layer squeeze and
                    // steady gearbox/PTFE kinetic friction. When `force_k_counts` adapts from
                    // open-air chute to bed squeeze (or while `nozzle_force` stays in a strictly
                    // healthy `0.75..1.35x` band), blend `iq_k_a` across the same startup window.
                    if motor_ok && self.tangle_streak == 0 && q_pow > 0.5 && self.iq_k_a > 0.0 {
                        if let Some(iq) = foc_iq_opt.filter(|v| v.is_finite()) {
                            let net = (iq.abs() - self.iq_rest_a).max(0.0);
                            let obs_iq_k = (net / q_pow).clamp(0.005, 0.50);
                            let force_healthy_band = nf >= 0.75 * ef0 && nf <= 1.35 * ef0;
                            let should_adapt_iq = (adapted_force && iq.abs() < 0.86)
                                || (self.layer_squeeze_adapted
                                    && force_healthy_band
                                    && iq.abs() < 0.86)
                                || (force_healthy_band
                                    && obs_iq_k > 1.35 * self.iq_k_a
                                    && iq.abs() < 0.72);
                            if should_adapt_iq {
                                self.iq_k_a = if prev_rem == 4 {
                                    obs_iq_k
                                } else {
                                    0.45 * self.iq_k_a + 0.55 * obs_iq_k
                                };
                                if self.layer_squeeze_adapted && force_healthy_band {
                                    self.force_k_counts =
                                        0.45 * self.force_k_counts + 0.55 * (nf / q_pow);
                                }
                            }
                        }
                    }
                }
            }
        }

        let exp_force = if self.force_k_counts > 10.0 {
            Some((self.force_k_counts * q_pow).max(3.0 * self.noise_counts))
        } else {
            None
        };
        let force_ratio = match (nozzle_force, exp_force) {
            (Some(nf), Some(ef)) if ef > 0.0 => Some(nf / ef),
            _ => None,
        };

        let exp_net_iq = if self.iq_k_a > 0.0 {
            Some((self.iq_k_a * q_pow).max(0.12))
        } else {
            None
        };
        let iq_ratio = match (foc_iq_opt, exp_net_iq) {
            (Some(iq), Some(eiq)) if iq.is_finite() && eiq > 0.0 => {
                Some((iq.abs() - self.iq_rest_a).max(0.0) / eiq)
            }
            _ => None,
        };

        // 2. Orthogonal 3-Way Fault Attribution
        let is_tangle = match (iq_ratio, foc_iq_opt, force_ratio) {
            (Some(riq), Some(iq), Some(rf)) => {
                riq >= self.cfg.tangle_iq_ratio
                    && (iq.abs() - self.iq_rest_a) >= 0.42
                    && rf <= 0.82
            }
            _ => false,
        };

        let is_clog = !is_tangle
            && match (force_ratio, iq_ratio) {
                (Some(rf), Some(riq)) => rf >= self.cfg.clog_force_ratio && riq >= 1.10,
                (Some(rf), None) => rf >= self.cfg.clog_force_ratio,
                _ => false,
            };

        let slip_exp = self.pa_exponent.min(0.70);
        let base_slip_k = if self.open_air_force_k_counts > 10.0 {
            self.open_air_force_k_counts
        } else {
            self.force_k_counts
        };
        let open_air_ef = if base_slip_k > 10.0 {
            (base_slip_k * flow_mm3_s.powf(slip_exp)).max(8.0 * self.noise_counts)
        } else {
            0.0
        };
        let force_collapsed = nozzle_force.is_some_and(|nf| {
            open_air_ef <= 0.0 || nf <= (0.35 * open_air_ef).max(12.0 * self.noise_counts)
        });
        let is_slip = !is_tangle
            && !is_clog
            && flow_mm3_s >= self.cfg.min_eval_flow_mm3_s.max(4.5)
            && force_collapsed
            && match (force_ratio, iq_ratio) {
                (Some(rf), Some(riq)) => rf <= self.cfg.grind_force_ratio && riq <= 0.48,
                (Some(rf), None) => rf <= self.cfg.grind_force_ratio * 0.80,
                _ => false,
            };

        let mut verdict = ExtrusionFaultKind::Healthy;
        if is_clog {
            self.clog_streak += 1;
            self.tangle_streak = 0;
            self.slip_streak = 0;
            verdict = ExtrusionFaultKind::PartialClog;
        } else if is_tangle {
            self.tangle_streak += 1;
            self.clog_streak = 0;
            self.slip_streak = 0;
            verdict = ExtrusionFaultKind::UpstreamTangle;
        } else if is_slip {
            self.slip_streak += 1;
            self.clog_streak = 0;
            self.tangle_streak = 0;
            verdict = ExtrusionFaultKind::FilamentSlip;
        } else {
            self.clog_streak = self.clog_streak.saturating_sub(1);
            self.tangle_streak = self.tangle_streak.saturating_sub(1);
            self.slip_streak = self.slip_streak.saturating_sub(1);
        }

        self.last_sample = Some(ExtrusionHealthSample {
            print_time: round_n(print_time, 2),
            flow_mm3_s: round_n(flow_mm3_s, 2),
            nozzle_force_counts: nozzle_force.map(|v| round_n(v, 1)),
            expected_force_counts: exp_force.map(|v| round_n(v, 1)),
            force_ratio: force_ratio.map(|v| round_n(v, 3)),
            motor_iq_a: foc_iq_opt.map(|v| round_n(v, 3)),
            expected_net_iq_a: exp_net_iq.map(|v| round_n(v, 3)),
            iq_ratio: iq_ratio.map(|v| round_n(v, 3)),
            verdict,
        });

        let need = self.cfg.confirm_count.max(2);

        if self.clog_streak >= 2 {
            let rf = force_ratio.unwrap_or(self.cfg.clog_force_ratio);
            let iq_disp = foc_iq_opt.unwrap_or(0.0);
            if !self.derated_this_print
                && self.cfg.action != ExtrusionHealthAction::Log
                && (self.clog_streak < need || rf < self.cfg.severe_clog_force_ratio)
            {
                self.derated_this_print = true;
                let new_cap = (0.75 * flow_mm3_s).max(4.0);
                let msg = format!(
                    "Extrusion health: elevated melt backpressure ({rf:.2}x baseline, iq={iq_disp:.2}A at Q={flow_mm3_s:.1} mm^3/s) -> auto-derating SET_MAX_FLOW to {new_cap:.1} mm^3/s"
                );
                self.note_event(ExtrusionFaultKind::PartialClog, &msg);
                return ExtrusionHealthDecision::DerateMaxFlow {
                    new_max_flow_mm3_s: round_n(new_cap, 2),
                    reason: msg,
                };
            }
            if self.clog_streak >= need && rf >= self.cfg.severe_clog_force_ratio {
                let msg = format!(
                    "Extrusion health: partial nozzle clog or heat-creep ({rf:.2}x expected melt force, extruder iq={iq_disp:.2}A at Q={flow_mm3_s:.1} mm^3/s)"
                );
                // When FOC extruder torque is available, require genuine elevated motor load
                // (`|iq| >= 0.58 A`) or extreme nozzle-crash force (`rf >= 4.5x`) before halting
                // the print—preventing low-torque fan-tare drift or layer-squeeze spikes from
                // false-pausing a healthy print.
                let torque_confirms_jam =
                    foc_iq_opt.map_or(true, |iq| iq.abs() >= 0.58) || rf >= 4.5;
                self.note_event(ExtrusionFaultKind::PartialClog, &msg);
                if self.cfg.action == ExtrusionHealthAction::Pause && torque_confirms_jam {
                    self.tripped_this_print = true;
                    return ExtrusionHealthDecision::PausePrint {
                        fault: ExtrusionFaultKind::PartialClog,
                        reason: msg,
                    };
                }
                return ExtrusionHealthDecision::Warning(msg);
            }
        }

        if self.tangle_streak >= need {
            let riq = iq_ratio.unwrap_or(self.cfg.tangle_iq_ratio);
            let rf = force_ratio.unwrap_or(0.0);
            let iq_disp = foc_iq_opt.unwrap_or(0.0);
            let msg = format!(
                "Extrusion health: upstream spool tangle or PTFE drag (extruder torque iq={iq_disp:.2}A is {riq:.2}x baseline while nozzle melt force is {rf:.2}x at Q={flow_mm3_s:.1} mm^3/s)"
            );
            self.note_event(ExtrusionFaultKind::UpstreamTangle, &msg);
            if self.cfg.action == ExtrusionHealthAction::Pause {
                self.tripped_this_print = true;
                return ExtrusionHealthDecision::PausePrint {
                    fault: ExtrusionFaultKind::UpstreamTangle,
                    reason: msg,
                };
            }
            return ExtrusionHealthDecision::Warning(msg);
        }

        if self.slip_streak >= need {
            let rf = force_ratio.unwrap_or(0.0);
            let riq = iq_ratio.unwrap_or(0.0);
            let msg = format!(
                "Extrusion health: filament slip/grind or air-printing (melt force {rf:.2}x & motor torque {riq:.2}x collapsed while commanding Q={flow_mm3_s:.1} mm^3/s)"
            );
            self.note_event(ExtrusionFaultKind::FilamentSlip, &msg);
            if self.cfg.action == ExtrusionHealthAction::Pause {
                self.tripped_this_print = true;
                return ExtrusionHealthDecision::PausePrint {
                    fault: ExtrusionFaultKind::FilamentSlip,
                    reason: msg,
                };
            }
            return ExtrusionHealthDecision::Warning(msg);
        }

        ExtrusionHealthDecision::Healthy
    }

    fn note_event(&mut self, kind: ExtrusionFaultKind, msg: &str) {
        *self.fault_counts.entry(kind.as_str().to_string()).or_insert(0) += 1;
        self.last_event = Some(msg.to_string());
    }

    pub fn get_status(&self) -> JsonValue {
        json!({
            "enabled": self.cfg.enabled,
            "action": self.cfg.action.as_str(),
            "poll_interval": self.cfg.poll_interval_s,
            "calibrated_force": self.force_k_counts > 10.0,
            "calibrated_iq": self.iq_k_a > 0.0,
            "rest_raw_counts": self.rest_raw_counts,
            "force_k_counts": round_n(self.force_k_counts, 2),
            "pa_exponent": round_n(self.pa_exponent, 3),
            "iq_rest_a": round_n(self.iq_rest_a, 3),
            "iq_k_a": round_n(self.iq_k_a, 4),
            "derated": self.derated_this_print,
            "tripped": self.tripped_this_print,
            "telemetry_rows": self.telemetry_rows.len(),
            "max_printed_z": round_n(self.max_printed_z, 2),
            "last_sample": self.last_sample,
            "last_event": self.last_event,
            "fault_counts": self.fault_counts,
            "last_model_report": self.last_model_report,
        })
    }

    /// Record a multi-physics print telemetry observation into the bounded (`<= 2,048` rows)
    /// validation buffer. If a long print exceeds `2,048` rows (~68 minutes at 2 s cadence),
    /// existing rows are decimated 2:1 in place so Layer 1 through the final layer remain covered.
    pub fn record_print_telemetry(
        &mut self,
        print_time: f64,
        flow_mm3_s: f64,
        prev_flow_mm3_s: f64,
        raw_hx711: Option<f64>,
        iq_e_a: Option<f64>,
        ctx: &PrintTelemetryContext,
    ) {
        if ctx.z_taper_start_mm > 0.5 {
            self.z_taper_start_mm = ctx.z_taper_start_mm;
        }
        // Track highest extruded Z and the XY centroid of the top-most extruded layer for #4 surface audit
        if flow_mm3_s >= 0.5 && ctx.z_mm.is_finite() && ctx.z_mm > 0.05 {
            if ctx.z_mm > self.max_printed_z + 0.30 {
                self.max_printed_z = ctx.z_mm;
                self.top_layer_xy_sum = (ctx.x_mm, ctx.y_mm);
                self.top_layer_xy_count = 1;
            } else if ctx.z_mm >= self.max_printed_z - 0.35 {
                if ctx.z_mm > self.max_printed_z {
                    self.max_printed_z = ctx.z_mm;
                }
                self.top_layer_xy_sum.0 += ctx.x_mm;
                self.top_layer_xy_sum.1 += ctx.y_mm;
                self.top_layer_xy_count = self.top_layer_xy_count.saturating_add(1);
            }
        }

        self.poll_counter = self.poll_counter.saturating_add(1);
        if self.telemetry_decimate_stride > 1
            && (self.poll_counter % (self.telemetry_decimate_stride as u64)) != 0
            && ctx.iq_x_a.is_none()
        {
            return;
        }

        if self.telemetry_rows.len() >= MAX_PRINT_TELEMETRY_ROWS {
            let mut keep = Vec::with_capacity(MAX_PRINT_TELEMETRY_ROWS / 2 + 1);
            for (i, row) in self.telemetry_rows.drain(..).enumerate() {
                if i % 2 == 0 || row.iq_x_a.is_some() {
                    keep.push(row);
                }
            }
            if keep.len() >= MAX_PRINT_TELEMETRY_ROWS {
                keep.truncate(MAX_PRINT_TELEMETRY_ROWS / 2);
            }
            self.telemetry_rows = keep;
            self.telemetry_decimate_stride = (self.telemetry_decimate_stride * 2).min(32);
        }

        let steady = flow_mm3_s >= self.cfg.min_eval_flow_mm3_s
            && prev_flow_mm3_s >= 0.78 * flow_mm3_s
            && prev_flow_mm3_s <= 1.25 * flow_mm3_s;
        let nozzle_force = match (raw_hx711, self.rest_raw_counts) {
            (Some(raw), Some(rest)) if raw.is_finite() && flow_mm3_s >= 0.5 => {
                Some((self.force_polarity * (raw - rest)).max(0.0))
            }
            _ => None,
        };
        let net_iq_e = iq_e_a
            .filter(|v| v.is_finite())
            .map(|v| (v.abs() - self.iq_rest_a).max(0.0));

        self.telemetry_rows.push(PrintTelemetryRow {
            print_time: round_n(print_time, 2),
            z_mm: round_n(ctx.z_mm, 3),
            layer: ctx.layer,
            flow_mm3_s: round_n(flow_mm3_s, 3),
            prev_flow_mm3_s: round_n(prev_flow_mm3_s, 3),
            steady,
            nozzle_temp_c: round_n(ctx.nozzle_temp_c, 2),
            nozzle_target_c: round_n(ctx.nozzle_target_c, 1),
            heater_pwm: round_n(ctx.heater_pwm, 4),
            ff_pwm: round_n(ctx.ff_pwm, 4),
            chamber_temp_c: ctx.chamber_temp_c.map(|v| round_n(v, 2)),
            part_fan_speed: round_n(ctx.part_fan_speed, 3),
            raw_hx711: raw_hx711.map(|v| round_n(v, 1)),
            rest_raw_counts: self.rest_raw_counts.map(|v| round_n(v, 1)),
            nozzle_force_counts: nozzle_force.map(|v| round_n(v, 1)),
            iq_e_a: iq_e_a.map(|v| round_n(v, 4)),
            net_iq_e_a: net_iq_e.map(|v| round_n(v, 4)),
            speed_e_raw: ctx.speed_e_raw.map(|v| round_n(v, 3)),
            iq_x_a: ctx.iq_x_a.map(|v| round_n(v, 4)),
            iq_y_a: ctx.iq_y_a.map(|v| round_n(v, 4)),
            temp_x_c: ctx.temp_x_c.map(|v| round_n(v, 1)),
            temp_y_c: ctx.temp_y_c.map(|v| round_n(v, 1)),
            temp_e_c: ctx.temp_e_c.map(|v| round_n(v, 1)),
            eff_accel_mm_s2: ctx.eff_accel_mm_s2.map(|v| round_n(v, 0)),
        });
    }

    pub fn top_layer_centroid(&self) -> Option<(f64, f64)> {
        if self.top_layer_xy_count > 0 {
            let c = self.top_layer_xy_count as f64;
            Some((self.top_layer_xy_sum.0 / c, self.top_layer_xy_sum.1 / c))
        } else {
            None
        }
    }

    /// Fit `ln(y) = ln(K) + n * ln(Q)` across steady print segments when `Q_max / Q_min >= 1.55`.
    fn fit_power_law_pairs(pairs: &[(f64, f64)]) -> Option<PowerLawFitSummary> {
        if pairs.len() < 6 {
            return None;
        }
        let mut q_min = f64::INFINITY;
        let mut q_max = 0.0f64;
        for &(q, y) in pairs {
            if !q.is_finite() || !y.is_finite() || q <= 0.5 || y <= 1.0e-6 {
                continue;
            }
            q_min = q_min.min(q);
            q_max = q_max.max(q);
        }
        if !q_min.is_finite() || q_max / q_min < 1.55 {
            return None;
        }
        let valid: Vec<(f64, f64)> = pairs
            .iter()
            .copied()
            .filter(|&(q, y)| q.is_finite() && y.is_finite() && q > 0.5 && y > 1.0e-6)
            .map(|(q, y)| (q.ln(), y.ln()))
            .collect();
        if valid.len() < 6 {
            return None;
        }
        let nf = valid.len() as f64;
        let mx = valid.iter().map(|(x, _)| *x).sum::<f64>() / nf;
        let my = valid.iter().map(|(_, y)| *y).sum::<f64>() / nf;
        let mut sxx = 0.0;
        let mut sxy = 0.0;
        let mut syy = 0.0;
        for &(x, y) in &valid {
            let dx = x - mx;
            let dy = y - my;
            sxx += dx * dx;
            sxy += dx * dy;
            syy += dy * dy;
        }
        if sxx < 1.0e-6 {
            return None;
        }
        let n_slope = sxy / sxx;
        let ln_k = my - n_slope * mx;
        let r2 = if syy > 1.0e-9 {
            ((sxy * sxy) / (sxx * syy)).clamp(0.0, 1.0)
        } else {
            0.0
        };
        if !(0.15..=1.65).contains(&n_slope) {
            return None;
        }
        Some(PowerLawFitSummary {
            sample_count: valid.len(),
            flow_min_mm3_s: round_n(q_min, 2),
            flow_max_mm3_s: round_n(q_max, 2),
            exponent_n: round_n(n_slope, 3),
            scale_k: round_n(ln_k.exp(), 4),
            r2: round_n(r2, 3),
        })
    }

    fn summarize_corexy_band(rows: &[&PrintTelemetryRow]) -> CoreXyTorqueBandSummary {
        let mut n = 0usize;
        let mut sum_acc = 0.0;
        let mut acc_cnt = 0usize;
        let mut sum_ix2 = 0.0;
        let mut sum_iy2 = 0.0;
        let mut pk_ix = 0.0f64;
        let mut pk_iy = 0.0f64;
        let mut pk_tx: Option<f64> = None;
        let mut pk_ty: Option<f64> = None;

        for r in rows {
            if let (Some(ix), Some(iy)) = (r.iq_x_a, r.iq_y_a) {
                if ix.is_finite() && iy.is_finite() {
                    n += 1;
                    sum_ix2 += ix * ix;
                    sum_iy2 += iy * iy;
                    pk_ix = pk_ix.max(ix.abs());
                    pk_iy = pk_iy.max(iy.abs());
                    if let Some(a) = r.eff_accel_mm_s2.filter(|v| v.is_finite() && *v > 0.0) {
                        sum_acc += a;
                        acc_cnt += 1;
                    }
                }
            }
            if let Some(tx) = r.temp_x_c.filter(|v| v.is_finite()) {
                pk_tx = Some(pk_tx.map_or(tx, |p| p.max(tx)));
            }
            if let Some(ty) = r.temp_y_c.filter(|v| v.is_finite()) {
                pk_ty = Some(pk_ty.map_or(ty, |p| p.max(ty)));
            }
        }
        if n == 0 {
            return CoreXyTorqueBandSummary {
                peak_temp_x_c: pk_tx.map(|v| round_n(v, 1)),
                peak_temp_y_c: pk_ty.map(|v| round_n(v, 1)),
                ..CoreXyTorqueBandSummary::default()
            };
        }
        let rms_x = (sum_ix2 / (n as f64)).sqrt();
        let rms_y = (sum_iy2 / (n as f64)).sqrt();
        let ab_ratio = (rms_y > 0.03).then(|| round_n(rms_x / rms_y, 3));
        CoreXyTorqueBandSummary {
            sample_count: n,
            mean_eff_accel_mm_s2: if acc_cnt > 0 {
                round_n(sum_acc / (acc_cnt as f64), 0)
            } else {
                0.0
            },
            rms_iq_x_a: round_n(rms_x, 3),
            rms_iq_y_a: round_n(rms_y, 3),
            peak_iq_x_a: round_n(pk_ix, 3),
            peak_iq_y_a: round_n(pk_iy, 3),
            ab_rms_ratio: ab_ratio,
            peak_temp_x_c: pk_tx.map(|v| round_n(v, 1)),
            peak_temp_y_c: pk_ty.map(|v| round_n(v, 1)),
        }
    }

    /// Build the complete 4-pillar in-print + post-print model validation report.
    pub fn build_model_report(
        &mut self,
        filename: &str,
        hotend_thermal: Option<crate::mcu::HeaterThermalModelSnapshot>,
        surface_audit: Option<PostPrintSurfaceAuditResult>,
    ) -> PrintModelReport {
        let mut iq_pairs = Vec::new();
        let mut force_pairs = Vec::new();
        let mut speed_rows = Vec::new();
        let mut zero_rows = Vec::new();
        let mut steady_cnt = 0usize;
        let mut pk_te: Option<f64> = None;

        for r in &self.telemetry_rows {
            if let Some(te) = r.temp_e_c.filter(|v| v.is_finite()) {
                pk_te = Some(pk_te.map_or(te, |p| p.max(te)));
            }
            if r.flow_mm3_s <= 0.20
                && (r.prev_flow_mm3_s <= 0.20
                    || (r.iq_e_a.map_or(true, |v| v.abs() < 0.35)
                        && matches!(
                            (r.raw_hx711, r.rest_raw_counts),
                            (Some(raw), Some(rest))
                                if {
                                    let signed = self.force_polarity * (raw - rest);
                                    signed > -90_000.0 && signed <= 0.0
                                }
                        )))
            {
                zero_rows.push(r);
            }
            if r.steady {
                steady_cnt += 1;
                if let Some(net_iq) = r.net_iq_e_a.filter(|&v| v >= 0.035) {
                    iq_pairs.push((r.flow_mm3_s, net_iq));
                }
                if r.z_mm >= 1.5 {
                    if let Some(nf) = r
                        .nozzle_force_counts
                        .filter(|&v| v >= (3.5 * self.noise_counts).max(400.0))
                    {
                        force_pairs.push((r.flow_mm3_s, nf));
                    }
                }
                if let Some(spd) = r.speed_e_raw.filter(|v| v.is_finite() && v.abs() > 1.0e-3) {
                    speed_rows.push((r.flow_mm3_s, spd.abs()));
                }
            }
        }

        let iq_fit = Self::fit_power_law_pairs(&iq_pairs);
        let force_fit = Self::fit_power_law_pairs(&force_pairs);
        let rec_ema_exp = iq_fit
            .as_ref()
            .filter(|f| {
                f.sample_count >= 12
                    && f.r2 >= 0.72
                    && (f.flow_max_mm3_s / f.flow_min_mm3_s.max(0.5)) >= 1.75
            })
            .map(|f| {
                round_n(
                    (0.80 * self.pa_exponent + 0.20 * f.exponent_n.clamp(0.45, 1.0))
                        .clamp(0.45, 1.0),
                    3,
                )
            });

        // Closed-loop extruder encoder velocity (`GET_SPEED` 0x06) vs commanded flow Q
        let (enc_scale, enc_mean_ratio, enc_min_ratio, enc_droop) = if speed_rows.len() >= 3 {
            let mut ref_scales: Vec<f64> = speed_rows
                .iter()
                .filter(|&&(q, _)| (3.5..=10.5).contains(&q))
                .map(|&(q, s)| s / q)
                .collect();
            if ref_scales.len() < 2 {
                ref_scales = speed_rows.iter().map(|&(q, s)| s / q).collect();
            }
            ref_scales.sort_by(|a, b| a.total_cmp(b));
            let s0 = ref_scales[ref_scales.len() / 2];
            if s0 > 1.0e-6 {
                let ratios: Vec<(f64, f64)> = speed_rows
                    .iter()
                    .map(|&(q, s)| (q, (s / q) / s0))
                    .collect();
                let mean_r = ratios.iter().map(|(_, r)| *r).sum::<f64>() / (ratios.len() as f64);
                let min_r = ratios
                    .iter()
                    .map(|(_, r)| *r)
                    .fold(f64::INFINITY, f64::min);
                // Fit `ratio(Q) = a - droop * Q` when flow span >= 4 mm^3/s
                let q_lo = ratios.iter().map(|(q, _)| *q).fold(f64::INFINITY, f64::min);
                let q_hi = ratios.iter().map(|(q, _)| *q).fold(0.0f64, f64::max);
                let droop_opt = if ratios.len() >= 6 && (q_hi - q_lo) >= 4.0 {
                    let nf = ratios.len() as f64;
                    let mq = ratios.iter().map(|(q, _)| *q).sum::<f64>() / nf;
                    let mr = mean_r;
                    let mut sqq = 0.0;
                    let mut sqr = 0.0;
                    for &(q, r) in &ratios {
                        sqq += (q - mq) * (q - mq);
                        sqr += (q - mq) * (r - mr);
                    }
                    (sqq > 1.0e-3).then(|| round_n(-(sqr / sqq), 6))
                } else {
                    None
                };
                (
                    Some(round_n(s0, 4)),
                    Some(round_n(mean_r, 4)),
                    Some(round_n(min_r, 4)),
                    droop_opt,
                )
            } else {
                (None, None, None, None)
            }
        } else {
            (None, None, None, None)
        };

        // Zero-flow load-cell thermal & part-fan tare drift analysis
        let tare_vals: Vec<(f64, Option<f64>, f64)> = zero_rows
            .iter()
            .filter_map(|r| {
                let raw = r.raw_hx711.or(r.rest_raw_counts)?;
                if let Some(rest) = r.rest_raw_counts {
                    if (raw - rest).abs() >= 90_000.0 {
                        return None;
                    }
                }
                Some((raw, r.chamber_temp_c, r.part_fan_speed))
            })
            .collect();
        let tare_start = tare_vals.first().map(|v| round_n(v.0, 1));
        let tare_end = tare_vals.last().map(|v| round_n(v.0, 1));
        let tare_drift = match (tare_start, tare_end) {
            (Some(s), Some(e)) => Some(round_n(e - s, 1)),
            _ => None,
        };
        let tare_temp_pts: Vec<(f64, f64)> = tare_vals
            .iter()
            .filter_map(|&(raw, tc_opt, _)| Some((tc_opt?, raw)))
            .collect();
        let tare_slope = if tare_temp_pts.len() >= 4 {
            let t_min = tare_temp_pts
                .iter()
                .map(|(t, _)| *t)
                .fold(f64::INFINITY, f64::min);
            let t_max = tare_temp_pts
                .iter()
                .map(|(t, _)| *t)
                .fold(f64::NEG_INFINITY, f64::max);
            if (t_max - t_min) >= 0.8 {
                let nf = tare_temp_pts.len() as f64;
                let mt = tare_temp_pts.iter().map(|(t, _)| *t).sum::<f64>() / nf;
                let mr = tare_temp_pts.iter().map(|(_, r)| *r).sum::<f64>() / nf;
                let mut stt = 0.0;
                let mut str_ = 0.0;
                for &(t, r) in &tare_temp_pts {
                    stt += (t - mt) * (t - mt);
                    str_ += (t - mt) * (r - mr);
                }
                (stt > 1.0e-3).then(|| round_n(str_ / stt, 1))
            } else {
                None
            }
        } else {
            None
        };
        let low_fan_tares: Vec<f64> = tare_vals
            .iter()
            .filter(|&&(_, _, f)| f < 0.20)
            .map(|&(r, _, _)| r)
            .collect();
        let high_fan_tares: Vec<f64> = tare_vals
            .iter()
            .filter(|&&(_, _, f)| f >= 0.70)
            .map(|&(r, _, _)| r)
            .collect();
        let tare_fan_delta = if !low_fan_tares.is_empty() && !high_fan_tares.is_empty() {
            let ml = low_fan_tares.iter().sum::<f64>() / (low_fan_tares.len() as f64);
            let mh = high_fan_tares.iter().sum::<f64>() / (high_fan_tares.len() as f64);
            Some(round_n(mh - ml, 1))
        } else {
            None
        };

        let z_split = self.z_taper_start_mm.max(1.0);
        let low_z_rows: Vec<&PrintTelemetryRow> = self
            .telemetry_rows
            .iter()
            .filter(|r| r.z_mm < z_split)
            .collect();
        let high_z_rows: Vec<&PrintTelemetryRow> = self
            .telemetry_rows
            .iter()
            .filter(|r| r.z_mm >= z_split)
            .collect();

        let report = PrintModelReport {
            filename: filename.to_string(),
            total_rows: self.telemetry_rows.len(),
            steady_extrude_rows: steady_cnt,
            zero_flow_rows: zero_rows.len(),
            max_printed_z_mm: round_n(self.max_printed_z, 2),
            active_pa_exponent: round_n(self.pa_exponent, 3),
            motor_iq_power_law: iq_fit,
            nozzle_force_power_law: force_fit,
            recommended_pa_exponent_ema: rec_ema_exp,
            encoder_speed_samples: speed_rows.len(),
            encoder_speed_per_mm3_s: enc_scale,
            encoder_mean_speed_ratio: enc_mean_ratio,
            encoder_min_speed_ratio: enc_min_ratio,
            encoder_droop_per_mm3_s: enc_droop,
            tare_start_counts: tare_start,
            tare_end_counts: tare_end,
            tare_drift_counts: tare_drift,
            tare_slope_counts_per_c: tare_slope,
            tare_fan_delta_counts: tare_fan_delta,
            corexy_low_z: Self::summarize_corexy_band(&low_z_rows),
            corexy_high_z_tapered: Self::summarize_corexy_band(&high_z_rows),
            peak_extruder_temp_c: pk_te.map(|v| round_n(v, 1)),
            hotend_thermal,
            surface_audit,
        };
        self.last_model_report = Some(report.clone());
        report
    }

    /// Persist `PrintModelReport` + up to 256 evenly spaced telemetry trace points to
    /// `log_path` (`/mnt/UDISK/printer_data_mainline/logs/print_model_telemetry.jsonl`),
    /// rotating to `.jsonl.1` if the file exceeds 4 MiB.
    pub fn flush_model_report_jsonl(
        &self,
        report: &PrintModelReport,
        log_path: &Path,
        unix_ts: u64,
    ) -> Result<(), String> {
        if let Some(parent) = log_path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        if let Ok(meta) = std::fs::metadata(log_path) {
            if meta.len() > 4 * 1024 * 1024 {
                let bak = log_path.with_extension("jsonl.1");
                let _ = std::fs::rename(log_path, bak);
            }
        }
        let step = (self.telemetry_rows.len() / 256).max(1);
        let trace: Vec<&PrintTelemetryRow> =
            self.telemetry_rows.iter().step_by(step).collect();
        let entry = json!({
            "ts": unix_ts,
            "report": report,
            "trace_sample_count": trace.len(),
            "trace": trace,
        });
        let mut line = serde_json::to_string(&entry).map_err(|e| e.to_string())?;
        line.push('\n');
        use std::io::Write;
        let mut f = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(log_path)
            .map_err(|e| format!("failed to open {}: {e}", log_path.display()))?;
        f.write_all(line.as_bytes())
            .map_err(|e| format!("failed to write {}: {e}", log_path.display()))?;
        Ok(())
    }

    pub fn format_model_report(report: &PrintModelReport) -> String {
        let mut lines = Vec::new();
        lines.push(format!(
            "[ModelAudit] file='{}' rows={} (steady={} zero_Q={}) top_z={:.2}mm active_n={:.3}",
            report.filename,
            report.total_rows,
            report.steady_extrude_rows,
            report.zero_flow_rows,
            report.max_printed_z_mm,
            report.active_pa_exponent
        ));
        let iq_str = match &report.motor_iq_power_law {
            Some(f) => format!(
                "iq_fit: n={:.3} K={:.4} R^2={:.3} ({}pts, Q={:.1}..{:.1})",
                f.exponent_n, f.scale_k, f.r2, f.sample_count, f.flow_min_mm3_s, f.flow_max_mm3_s
            ),
            None => "iq_fit: insufficient Q-span".to_string(),
        };
        let f_str = match &report.nozzle_force_power_law {
            Some(f) => format!(
                "F_fit: n={:.3} K={:.0} R^2={:.3} ({}pts)",
                f.exponent_n, f.scale_k, f.r2, f.sample_count
            ),
            None => "F_fit: insufficient Q-span".to_string(),
        };
        lines.push(format!(
            "  Rheology: {iq_str} | {f_str} | rec_n_ema={:?}",
            report.recommended_pa_exponent_ema
        ));
        lines.push(format!(
            "  Encoder & Tare: speed_pts={} scale={:?} ratio_mean={:?} ratio_min={:?} rotor_droop={:?}/(mm^3/s) | tare_drift={:?}cts slope={:?}cts/C fan_delta={:?}cts",
            report.encoder_speed_samples,
            report.encoder_speed_per_mm3_s,
            report.encoder_mean_speed_ratio,
            report.encoder_min_speed_ratio,
            report.encoder_droop_per_mm3_s,
            report.tare_drift_counts,
            report.tare_slope_counts_per_c,
            report.tare_fan_delta_counts
        ));
        if let Some(ref th) = report.hotend_thermal {
            lines.push(format!(
                "  Hotend FF: samples={} rms_err={:.3}C mean_err={:+.3}C max_droop={:.2}C max_overshoot={:.2}C K_flow={:.5}->{:.5} K_fan={:.4}->{:.4} (low_fan={:?}C high_fan={:?}C)",
                th.sample_count,
                th.rms_err_c,
                th.mean_err_c,
                th.max_droop_c,
                th.max_overshoot_c,
                th.base_flow_gain,
                th.active_flow_gain,
                th.base_fan_gain,
                th.active_fan_gain,
                th.low_fan_mean_err_c,
                th.high_fan_mean_err_c
            ));
        }
        lines.push(format!(
            "  CoreXY FOC: lowZ({}pts acc={:.0}) rms=({:.3},{:.3})A pk=({:.3},{:.3})A A/B={:?} | highZ({}pts acc={:.0}) rms=({:.3},{:.3})A pk=({:.3},{:.3})A A/B={:?} Tmax=({:?},{:?},{:?})C",
            report.corexy_low_z.sample_count,
            report.corexy_low_z.mean_eff_accel_mm_s2,
            report.corexy_low_z.rms_iq_x_a,
            report.corexy_low_z.rms_iq_y_a,
            report.corexy_low_z.peak_iq_x_a,
            report.corexy_low_z.peak_iq_y_a,
            report.corexy_low_z.ab_rms_ratio,
            report.corexy_high_z_tapered.sample_count,
            report.corexy_high_z_tapered.mean_eff_accel_mm_s2,
            report.corexy_high_z_tapered.rms_iq_x_a,
            report.corexy_high_z_tapered.rms_iq_y_a,
            report.corexy_high_z_tapered.peak_iq_x_a,
            report.corexy_high_z_tapered.peak_iq_y_a,
            report.corexy_high_z_tapered.ab_rms_ratio,
            report
                .corexy_high_z_tapered
                .peak_temp_x_c
                .or(report.corexy_low_z.peak_temp_x_c),
            report
                .corexy_high_z_tapered
                .peak_temp_y_c
                .or(report.corexy_low_z.peak_temp_y_c),
            report.peak_extruder_temp_c
        ));
        if let Some(ref sa) = report.surface_audit {
            lines.push(format!(
                "  SurfaceAudit: verdict={} fusion={:.3} gap={:.2}% ridge={:.2}% sharp={:.2} at ({:.1},{:.1}) Z_top={:.2}->Z_cam={:.2}mm ({})",
                sa.verdict,
                sa.fusion_score,
                sa.dark_gap_fraction * 100.0,
                sa.specular_ridge_fraction * 100.0,
                sa.gradient_sharpness,
                sa.bed_x_mm,
                sa.bed_y_mm,
                sa.top_z_mm,
                sa.capture_z_mm,
                sa.image_path
            ));
        }
        lines.join("\n")
    }

    pub fn format_status(&self) -> String {
        let mut out = format!(
            "Extrusion health: enabled={} action={} poll={:.1}s model_F(Q)={:.0}*Q^{:.3} (rest={:?}) model_iq(Q)={:.3}+{:.4}*Q^{:.3}A derated={}",
            self.cfg.enabled,
            self.cfg.action.as_str(),
            self.cfg.poll_interval_s,
            self.force_k_counts,
            self.pa_exponent,
            self.rest_raw_counts.map(|v| v.round() as i64),
            self.iq_rest_a,
            self.iq_k_a,
            self.pa_exponent,
            self.derated_this_print
        );
        if let Some(ref s) = self.last_sample {
            out.push_str(&format!(
                " | last: Q={:.1} mm^3/s F_ratio={:?} iq={:?}A (iq_ratio={:?}) verdict={}",
                s.flow_mm3_s,
                s.force_ratio,
                s.motor_iq_a,
                s.iq_ratio,
                s.verdict.as_str()
            ));
        }
        if let Some(ref ev) = self.last_event {
            out.push_str(&format!(" | last_event: {ev}"));
        }
        out
    }
}

// ============================================================================
// Closed-Loop CoreXY Mechanical Health (Belt Tension + FOC Friction + Shaper)
// ============================================================================

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MechanicalHealthConfig {
    pub max_belt_skew_n: f64,
    pub max_cruise_iq_a: f64,
    pub max_ab_friction_ratio: f64,
    pub shaper_drift_apply_min_hz: f64,
    pub shaper_drift_warn_hz: f64,
    pub shaper_ema_alpha: f64,
}

impl Default for MechanicalHealthConfig {
    fn default() -> Self {
        Self {
            max_belt_skew_n: 15.0,
            max_cruise_iq_a: 1.35,
            max_ab_friction_ratio: 2.20,
            shaper_drift_apply_min_hz: 1.5,
            shaper_drift_warn_hz: 5.5,
            shaper_ema_alpha: 0.50,
        }
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct MechanicalHealthReport {
    pub timestamp_unix: f64,
    pub ok: bool,
    pub tension_x_n: Option<f64>,
    pub tension_y_n: Option<f64>,
    pub belt_delta_n: Option<f64>,
    pub belt_skew_warning: bool,
    pub motor_a_iq_a: Option<f64>,
    pub motor_b_iq_a: Option<f64>,
    pub friction_asymmetry: Option<f64>,
    pub friction_warning: bool,
    pub baseline_freq_x_hz: f64,
    pub baseline_freq_y_hz: f64,
    pub measured_freq_x_hz: Option<f64>,
    pub measured_freq_y_hz: Option<f64>,
    pub applied_freq_x_hz: Option<f64>,
    pub applied_freq_y_hz: Option<f64>,
    pub shaper_type_x: Option<String>,
    pub shaper_type_y: Option<String>,
    pub resonance_drift_warning: bool,
    pub warnings: Vec<String>,
}

#[derive(Debug, Clone)]
pub struct MechanicalHealthMonitor {
    pub cfg: MechanicalHealthConfig,
    pub store_path: Option<PathBuf>,
    pub last_report: Option<MechanicalHealthReport>,
    pub last_recorded_monotonic: Option<f64>,
}

impl Default for MechanicalHealthMonitor {
    fn default() -> Self {
        Self::new(MechanicalHealthConfig::default(), None)
    }
}

impl MechanicalHealthMonitor {
    pub fn new(cfg: MechanicalHealthConfig, store_path: Option<PathBuf>) -> Self {
        let mut mon = Self {
            cfg,
            store_path,
            last_report: None,
            last_recorded_monotonic: None,
        };
        mon.load_persisted();
        mon
    }

    pub fn load_persisted(&mut self) {
        let Some(ref p) = self.store_path else {
            return;
        };
        if let Ok(bytes) = fs::read(p) {
            if let Ok(rep) = serde_json::from_slice::<MechanicalHealthReport>(&bytes) {
                self.last_report = Some(rep);
            }
        }
    }

    pub fn save_persisted(&self) -> Result<(), String> {
        let (Some(ref p), Some(ref rep)) = (&self.store_path, &self.last_report) else {
            return Ok(());
        };
        if let Some(parent) = p.parent() {
            let _ = fs::create_dir_all(parent);
        }
        let body = serde_json::to_vec_pretty(rep).map_err(|e| e.to_string())?;
        let tmp = p.with_extension("json.tmp");
        fs::write(&tmp, body).map_err(|e| e.to_string())?;
        fs::rename(&tmp, p).map_err(|e| e.to_string())
    }

    /// Whether a healthy mechanical check already completed within `max_age_hours`.
    /// Uses in-session `CLOCK_MONOTONIC` when available (immune to un-synced `1970-01-01`
    /// offline boot clocks or Nix build sandboxes), falling back to persisted `timestamp_unix`
    /// across reboots when `CLOCK_REALTIME` is valid.
    pub fn is_fresh(&self, now_unix: f64, max_age_hours: f64) -> bool {
        self.is_fresh_with_monotonic(now_unix, None, max_age_hours)
    }

    pub fn is_fresh_with_monotonic(
        &self,
        now_unix: f64,
        now_monotonic: Option<f64>,
        max_age_hours: f64,
    ) -> bool {
        if max_age_hours <= 0.0 {
            return false;
        }
        let Some(ref rep) = self.last_report else {
            return false;
        };
        if !rep.ok {
            return false;
        }
        let max_age_s = max_age_hours * 3600.0;
        if let (Some(now_m), Some(rec_m)) = (now_monotonic, self.last_recorded_monotonic) {
            if now_m >= rec_m {
                return (now_m - rec_m) <= max_age_s;
            }
        }
        rep.timestamp_unix > 1.0
            && now_unix >= rep.timestamp_unix
            && (now_unix - rep.timestamp_unix) <= max_age_s
    }

    /// Evaluate belt tensions, CoreXY diagonal Motor-A/B FOC currents, and measured shaper peaks,
    /// computing damped shaper updates (bounded against harmonic mis-locks) and persisting report.
    #[allow(clippy::too_many_arguments)]
    pub fn evaluate_and_record(
        &mut self,
        now_unix: f64,
        tension_x_n: Option<f64>,
        tension_y_n: Option<f64>,
        belt_target_n: f64,
        belt_tol_frac: f64,
        motor_a_iq_a: Option<f64>,
        motor_b_iq_a: Option<f64>,
        base_shaper_x: (&str, f64),
        base_shaper_y: (&str, f64),
        meas_shaper_x: Option<(&str, f64)>,
        meas_shaper_y: Option<(&str, f64)>,
        allow_apply_shaper: bool,
    ) -> MechanicalHealthReport {
        let mut warnings = Vec::new();
        let mut belt_skew_warning = false;
        let belt_delta_n = match (tension_x_n, tension_y_n) {
            (Some(tx), Some(ty)) => {
                let d = (tx - ty).abs();
                if d > self.cfg.max_belt_skew_n {
                    belt_skew_warning = true;
                    warnings.push(format!(
                        "CoreXY A/B belt tension differential {:.1} N exceeds {:.1} N (X={:.1} N, Y={:.1} N; run BELT_TENSION CONFIRM=1)",
                        d, self.cfg.max_belt_skew_n, tx, ty
                    ));
                }
                Some(round_n(d, 1))
            }
            _ => None,
        };
        for (label, t_opt) in [("X", tension_x_n), ("Y", tension_y_n)] {
            if let Some(t) = t_opt {
                if (t - belt_target_n).abs() > belt_target_n * belt_tol_frac {
                    belt_skew_warning = true;
                    warnings.push(format!(
                        "{label} belt tension {t:.1} N outside target {belt_target_n:.0} N +-{:.0}%",
                        belt_tol_frac * 100.0
                    ));
                }
            }
        }

        let mut friction_warning = false;
        let friction_asymmetry = match (motor_a_iq_a, motor_b_iq_a) {
            (Some(ia), Some(ib)) => {
                let a = ia.abs();
                let b = ib.abs();
                if a > self.cfg.max_cruise_iq_a || b > self.cfg.max_cruise_iq_a {
                    friction_warning = true;
                    warnings.push(format!(
                        "elevated CoreXY rail/pulley friction current (Motor A={a:.2}A, Motor B={b:.2}A > {:.2}A; check linear rail lubrication)",
                        self.cfg.max_cruise_iq_a
                    ));
                }
                let lo = a.min(b).max(0.05);
                let hi = a.max(b);
                let ratio = hi / lo;
                if hi >= 0.22 && ratio > self.cfg.max_ab_friction_ratio {
                    friction_warning = true;
                    warnings.push(format!(
                        "CoreXY A/B motor friction asymmetry {ratio:.2}x (Motor A={a:.2}A vs Motor B={b:.2}A; check idler bearings or gantry squareness)"
                    ));
                }
                Some(round_n(ratio, 2))
            }
            _ => None,
        };

        let mut resonance_drift_warning = false;
        let mut eval_axis = |axis_label: &str,
                             base_ty: &str,
                             base_f: f64,
                             meas: Option<(&str, f64)>,
                             bounds: (f64, f64)|
         -> (Option<f64>, Option<String>, Option<f64>) {
            let Some((m_ty, m_f)) = meas else {
                return (None, None, None);
            };
            if !(bounds.0..=bounds.1).contains(&m_f) {
                warnings.push(format!(
                    "{axis_label} resonance peak {m_f:.1} Hz outside physical window [{:.0}, {:.0}] Hz (ignored)",
                    bounds.0, bounds.1
                ));
                return (Some(round_n(m_f, 1)), None, None);
            }
            // Guard against 2x harmonic mis-locks (> 35% jump from configured baseline)
            if base_f > 5.0 && ((m_f - base_f).abs() / base_f) > 0.35 {
                resonance_drift_warning = true;
                warnings.push(format!(
                    "{axis_label} resonance shifted >35% ({base_f:.1} -> {m_f:.1} Hz); run full SHAPER_CALIBRATE AXIS={axis_label}"
                ));
                return (Some(round_n(m_f, 1)), None, None);
            }
            let diff = (m_f - base_f).abs();
            if diff >= self.cfg.shaper_drift_warn_hz {
                resonance_drift_warning = true;
                warnings.push(format!(
                    "{axis_label} resonant frequency drifted by {:+.1} Hz ({base_f:.1} -> {m_f:.1} Hz)",
                    m_f - base_f
                ));
            }
            if allow_apply_shaper && (base_f <= 0.0 || diff >= self.cfg.shaper_drift_apply_min_hz) {
                let blended = if base_f > 5.0 {
                    let a = self.cfg.shaper_ema_alpha.clamp(0.1, 1.0);
                    (1.0 - a) * base_f + a * m_f
                } else {
                    m_f
                };
                let chosen_ty = if base_ty.is_empty() { m_ty } else { base_ty };
                return (
                    Some(round_n(m_f, 1)),
                    Some(chosen_ty.to_string()),
                    Some(round_n(blended, 1)),
                );
            }
            (Some(round_n(m_f, 1)), None, None)
        };

        let (mf_x, sty_x, app_x) =
            eval_axis("X", base_shaper_x.0, base_shaper_x.1, meas_shaper_x, (18.0, 95.0));
        let (mf_y, sty_y, app_y) =
            eval_axis("Y", base_shaper_y.0, base_shaper_y.1, meas_shaper_y, (12.0, 68.0));

        let rep = MechanicalHealthReport {
            timestamp_unix: round_n(now_unix, 1),
            ok: !belt_skew_warning && !friction_warning && !resonance_drift_warning,
            tension_x_n: tension_x_n.map(|v| round_n(v, 1)),
            tension_y_n: tension_y_n.map(|v| round_n(v, 1)),
            belt_delta_n,
            belt_skew_warning,
            motor_a_iq_a: motor_a_iq_a.map(|v| round_n(v.abs(), 3)),
            motor_b_iq_a: motor_b_iq_a.map(|v| round_n(v.abs(), 3)),
            friction_asymmetry,
            friction_warning,
            baseline_freq_x_hz: round_n(base_shaper_x.1, 1),
            baseline_freq_y_hz: round_n(base_shaper_y.1, 1),
            measured_freq_x_hz: mf_x,
            measured_freq_y_hz: mf_y,
            applied_freq_x_hz: app_x,
            applied_freq_y_hz: app_y,
            shaper_type_x: sty_x,
            shaper_type_y: sty_y,
            resonance_drift_warning,
            warnings,
        };
        self.last_report = Some(rep.clone());
        let _ = self.save_persisted();
        rep
    }

    pub fn get_status(&self) -> JsonValue {
        match self.last_report {
            Some(ref r) => serde_json::to_value(r).unwrap_or_else(|_| json!({})),
            None => json!({"ok": null, "calibrated": false}),
        }
    }

    pub fn format_status(&self) -> String {
        let Some(ref r) = self.last_report else {
            return "Mechanical health: no check recorded yet (run MECHANICAL_HEALTH_CHECK)".into();
        };
        format!(
            "Mechanical health (ok={}): belts X={:?}N Y={:?}N (delta={:?}N) | FOC cruise A={:?}A B={:?}A (asym={:?}x) | shaper X={:?}Hz (base {:.1}Hz, applied={:?}) Y={:?}Hz (base {:.1}Hz, applied={:?}){}",
            r.ok,
            r.tension_x_n,
            r.tension_y_n,
            r.belt_delta_n,
            r.motor_a_iq_a,
            r.motor_b_iq_a,
            r.friction_asymmetry,
            r.measured_freq_x_hz,
            r.baseline_freq_x_hz,
            r.applied_freq_x_hz,
            r.measured_freq_y_hz,
            r.baseline_freq_y_hz,
            r.applied_freq_y_hz,
            if r.warnings.is_empty() {
                String::new()
            } else {
                format!(" | warnings: {}", r.warnings.join("; "))
            }
        )
    }
}

// ============================================================================
// Project 5 (Phase 1): Closed-Loop FOC Servo ADRC/Kp Autotuning & PA Delay Sync
// ============================================================================

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ServoVibrationMetrics {
    pub sample_count: usize,
    pub sample_rate_hz: f64,
    pub primary_rms_mm_s2: f64,
    pub cross_rms_mm_s2: f64,
    /// Parasitic orthogonal acceleration ratio (`rms(a_perp) / rms(a_par)`): measures
    /// CoreXY Motor-A / Motor-B closed-loop dynamic gain & phase mismatch directly at the nozzle.
    pub cross_axis_leakage: f64,
    /// Structural frame/belt vibration above 35 Hz (`mm/s^2` RMS).
    pub vib_gt35_rms_mm_s2: f64,
    /// High-frequency servo hum / ADRC observer buzz above 120 Hz (`mm/s^2` RMS).
    pub servo_hum_gt120_rms_mm_s2: f64,
}

fn rc_highpass_zero_phase(signal: &[f64], dt: f64, cutoff_hz: f64) -> Vec<f64> {
    if signal.len() < 4 || dt <= 0.0 || cutoff_hz <= 0.0 {
        return vec![0.0; signal.len()];
    }
    let rc = 1.0 / (2.0 * std::f64::consts::PI * cutoff_hz);
    let alpha = (rc / (rc + dt)).clamp(0.0, 0.9999);
    let mut fwd = vec![0.0; signal.len()];
    for i in 1..signal.len() {
        fwd[i] = alpha * (fwd[i - 1] + signal[i] - signal[i - 1]);
    }
    let mut bwd = vec![0.0; signal.len()];
    for i in (0..signal.len() - 1).rev() {
        bwd[i] = alpha * (bwd[i + 1] + fwd[i] - fwd[i + 1]);
    }
    bwd
}

fn rms_slice(xs: &[f64]) -> f64 {
    if xs.is_empty() {
        return 0.0;
    }
    let sum_sq: f64 = xs.iter().map(|v| v * v).sum();
    (sum_sq / (xs.len() as f64)).sqrt()
}

/// Extract CoreXY cross-axis dynamic phase-mismatch leakage, >35 Hz structural vibration,
/// and >120 Hz high-frequency servo hum from `[lis2dw_k2]` `[t, ax, ay, az]` samples.
pub fn analyze_lis2dw_servo_sweep(
    samples: &[[f64; 4]],
    primary_axis: char,
) -> Option<ServoVibrationMetrics> {
    if samples.len() < 16 {
        return None;
    }
    let dt_span = samples.last().unwrap()[0] - samples.first().unwrap()[0];
    let dt = (dt_span / ((samples.len() - 1) as f64)).max(1.0e-4);
    let fs = 1.0 / dt;
    let (p_idx, c_idx) = match primary_axis.to_ascii_lowercase() {
        'x' => (1usize, 2usize),
        'y' => (2usize, 1usize),
        _ => return None,
    };
    let mean_p: f64 = samples.iter().map(|s| s[p_idx]).sum::<f64>() / (samples.len() as f64);
    let mean_c: f64 = samples.iter().map(|s| s[c_idx]).sum::<f64>() / (samples.len() as f64);
    let par: Vec<f64> = samples.iter().map(|s| s[p_idx] - mean_p).collect();
    let perp: Vec<f64> = samples.iter().map(|s| s[c_idx] - mean_c).collect();

    let primary_rms = rms_slice(&par);
    let cross_rms = rms_slice(&perp);
    let leakage = cross_rms / primary_rms.max(250.0);
    let hp35 = rc_highpass_zero_phase(&par, dt, 35.0);
    let hp120 = rc_highpass_zero_phase(&par, dt, 120.0);

    Some(ServoVibrationMetrics {
        sample_count: samples.len(),
        sample_rate_hz: round_n(fs, 1),
        primary_rms_mm_s2: round_n(primary_rms, 1),
        cross_rms_mm_s2: round_n(cross_rms, 1),
        cross_axis_leakage: round_n(leakage, 4),
        vib_gt35_rms_mm_s2: round_n(rms_slice(&hp35), 1),
        servo_hum_gt120_rms_mm_s2: round_n(rms_slice(&hp120), 1),
    })
}

/// Safe maximum `LESO` observer bandwidth (`wp`/`ws`, `rad/s`) bounded conservatively
/// against active mechanical gantry resonance so observer poles never amplify belt hum.
pub fn max_safe_leso_bandwidth_rad_s(shaper_freq_x_hz: f64, shaper_freq_y_hz: f64) -> f64 {
    let fx = if shaper_freq_x_hz > 1.0 {
        shaper_freq_x_hz
    } else {
        40.0
    };
    let fy = if shaper_freq_y_hz > 1.0 {
        shaper_freq_y_hz
    } else {
        40.0
    };
    let min_f = fx.min(fy).clamp(25.0, 120.0);
    // Factory `mot2_002_081` runs `wp = ws = 4000 rad/s` across all stock K2/K2 Plus printers
    // (including uncalibrated `shaper_freq_y = 23.6 Hz`). Only allow raising observer bandwidth
    // above `4000 rad/s` when measured gantry resonance supports it (`115 * f_min`, up to `5000`).
    (min_f * 115.0).clamp(4000.0, 5000.0)
}

/// Estimate effective transient closed-loop servo group delay `\tau_{servo}` (seconds)
/// for cornering & `Synced PA` alignment (`\Delta\tau = \tau_E - \tau_{XY}`).
///
/// Accounts for position-loop `Kp` (`0x46`), velocity/voltage feedforward (`0x42`/`0x43`),
/// `LESO` speed observer bandwidth `ws` (`0x78`), and optional live bracketed lag measurement.
pub fn estimate_servo_group_delay_s(
    pos_kp: f64,
    leso_ws: f64,
    ffd_idiq_enabled: bool,
    measured_cruise_lag_ms: Option<f64>,
) -> f64 {
    let kp_clean = pos_kp.clamp(25.0, 600.0);
    let ws_clean = leso_ws.clamp(500.0, 8000.0);
    // With `en_ffd_idiq = 1`, steady-velocity lag is nearly cancelled by the `fhan` TD
    // differentiator, while corner/PA acceleration steps experience `~0.50 / Kp + 2 / ws`
    // transient lag; without velocity feedforward, full `1.0 / Kp + 2 / ws` lag applies.
    let ffd_factor = if ffd_idiq_enabled { 0.50 } else { 1.00 };
    let model_tau_s = (ffd_factor / kp_clean) + (2.0 / ws_clean);
    match measured_cruise_lag_ms {
        Some(lag_ms) if lag_ms.is_finite() => {
            let meas_s = (lag_ms * 1.0e-3).clamp(-0.015, 0.025);
            // Blend steady cruise lag residual onto transient cornering delay
            (model_tau_s + 0.35 * meas_s).clamp(0.0005, 0.030)
        }
        _ => model_tau_s.clamp(0.0005, 0.030),
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FocCandidateEvaluation {
    pub pos_kp_x: f64,
    pub pos_kp_y: f64,
    pub leso_wp: f64,
    pub leso_ws: f64,
    pub track_err_x_um: f64,
    pub track_err_y_um: f64,
    pub lag_mismatch_ms: f64,
    pub peak_iq_a: f64,
    pub min_vbus_v: f64,
    pub cross_axis_leakage: Option<f64>,
    pub vib_gt35_rms_mm_s2: Option<f64>,
    pub servo_hum_gt120_rms_mm_s2: Option<f64>,
    pub rejected_reason: Option<String>,
    pub cost_score: f64,
}

/// Evaluate and score one CoreXY `(Kp, LESO wp/ws)` candidate against baseline servo hum,
/// A/B tracking error, A/B lag symmetry, cross-axis accelerometer leakage, and bus voltage margin.
#[allow(clippy::too_many_arguments)]
pub fn evaluate_corexy_foc_candidate(
    pos_kp_x: f64,
    pos_kp_y: f64,
    leso_wp: f64,
    leso_ws: f64,
    track_err_x_um: f64,
    track_err_y_um: f64,
    lag_x_ms: f64,
    lag_y_ms: f64,
    peak_iq_a: f64,
    min_vbus_v: f64,
    vib: Option<ServoVibrationMetrics>,
    baseline_hum_mm_s2: Option<f64>,
    max_safe_ws: f64,
    faulted: bool,
) -> FocCandidateEvaluation {
    let lag_mismatch_ms = (lag_x_ms - lag_y_ms).abs();
    let mut rejected: Option<String> = None;
    if faulted {
        rejected = Some("motor protection fault latched during sweep".to_string());
    } else if min_vbus_v > 0.0 && min_vbus_v < 20.5 {
        rejected = Some(format!("DC bus sagged to {min_vbus_v:.2} V (< 20.5 V)"));
    } else if peak_iq_a > 2.6 {
        rejected = Some(format!("excessive sweep torque current {peak_iq_a:.2} A (> 2.6 A)"));
    } else if leso_wp > max_safe_ws + 1.0 || leso_ws > max_safe_ws + 1.0 {
        rejected = Some(format!(
            "LESO bandwidth ({leso_wp:.0}/{leso_ws:.0}) exceeds resonance cap {max_safe_ws:.0} rad/s"
        ));
    } else if let Some(v) = vib {
        let hum_cap = baseline_hum_mm_s2
            .map(|b| (b * 1.65).max(b + 220.0))
            .unwrap_or(1800.0);
        if v.servo_hum_gt120_rms_mm_s2 > hum_cap {
            rejected = Some(format!(
                "high-frequency servo hum {:.0} mm/s^2 exceeds cap {:.0} mm/s^2",
                v.servo_hum_gt120_rms_mm_s2, hum_cap
            ));
        }
    }

    // Effective tracking error combines empirical bracketed tracking error with the analytical
    // dynamic corner transient error (`~ (1/Kp) * accel_scale`) so symmetric higher-stiffness
    // candidates cleanly outscore asymmetric `Kp=100 vs 300` even on short cruise strokes.
    let dyn_transient_x_um = 1800.0 / pos_kp_x.max(25.0);
    let dyn_transient_y_um = 1800.0 / pos_kp_y.max(25.0);
    let asym_kp_penalty = ((pos_kp_x - pos_kp_y).abs() / pos_kp_y.max(100.0)) * 18.0;
    let observer_lag_cost = 2000.0 / leso_ws.max(1000.0);
    let err_cost = 0.5 * (track_err_x_um + track_err_y_um)
        + 0.6 * (track_err_x_um - track_err_y_um).abs()
        + 0.5 * (dyn_transient_x_um + dyn_transient_y_um)
        + (dyn_transient_x_um - dyn_transient_y_um).abs()
        + observer_lag_cost;
    let lag_cost = lag_mismatch_ms * 14.0;
    let vib_cost = match vib {
        Some(v) => {
            v.cross_axis_leakage * 22.0
                + (v.vib_gt35_rms_mm_s2 * 0.0025)
                + (v.servo_hum_gt120_rms_mm_s2 * 0.0060)
        }
        None => 0.0,
    };
    let cost_score = if rejected.is_some() {
        1.0e9
    } else {
        round_n(err_cost + lag_cost + asym_kp_penalty + vib_cost, 3)
    };

    FocCandidateEvaluation {
        pos_kp_x: round_n(pos_kp_x, 1),
        pos_kp_y: round_n(pos_kp_y, 1),
        leso_wp: round_n(leso_wp, 1),
        leso_ws: round_n(leso_ws, 1),
        track_err_x_um: round_n(track_err_x_um, 2),
        track_err_y_um: round_n(track_err_y_um, 2),
        lag_mismatch_ms: round_n(lag_mismatch_ms, 3),
        peak_iq_a: round_n(peak_iq_a, 3),
        min_vbus_v: round_n(min_vbus_v, 2),
        cross_axis_leakage: vib.map(|v| v.cross_axis_leakage),
        vib_gt35_rms_mm_s2: vib.map(|v| v.vib_gt35_rms_mm_s2),
        servo_hum_gt120_rms_mm_s2: vib.map(|v| v.servo_hum_gt120_rms_mm_s2),
        rejected_reason: rejected,
        cost_score,
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ZazenSoakSummary {
    pub duration_s: f64,
    pub polls: usize,
    pub passed: bool,
    pub zazen_observed: BTreeMap<String, bool>,
    pub max_idle_err_um: f64,
    pub max_idle_iq_a: f64,
    pub min_vbus_v: f64,
    pub max_temp_c: f64,
    pub failure_reason: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FocServoAutotuneReport {
    pub timestamp_unix: f64,
    pub ok: bool,
    pub axes: Vec<String>,
    pub baseline_x_kp: f64,
    pub baseline_y_kp: f64,
    pub baseline_e_kp: Option<f64>,
    pub tuned_x_kp: f64,
    pub tuned_y_kp: f64,
    pub tuned_e_kp: Option<f64>,
    pub tuned_leso_wp: f64,
    pub tuned_leso_ws: f64,
    pub tuned_leso_b0k: f64,
    pub tau_servo_xy_ms: f64,
    pub tau_servo_e_ms: Option<f64>,
    pub synced_pa_time_offset_s: Option<f64>,
    pub applied_ram: bool,
    pub persisted_config: bool,
    pub soak: Option<ZazenSoakSummary>,
    pub candidates: Vec<FocCandidateEvaluation>,
    pub warnings: Vec<String>,
}

#[derive(Debug, Clone, Default)]
pub struct FocServoAutotuneMonitor {
    pub store_path: Option<PathBuf>,
    pub last_report: Option<FocServoAutotuneReport>,
}

impl FocServoAutotuneMonitor {
    pub fn new(store_path: Option<PathBuf>) -> Self {
        let mut mon = Self {
            store_path,
            last_report: None,
        };
        mon.load_persisted();
        mon
    }

    pub fn load_persisted(&mut self) {
        let Some(ref p) = self.store_path else {
            return;
        };
        if let Ok(bytes) = fs::read(p) {
            if let Ok(rep) = serde_json::from_slice::<FocServoAutotuneReport>(&bytes) {
                self.last_report = Some(rep);
            }
        }
    }

    pub fn record_and_save(&mut self, rep: FocServoAutotuneReport) -> Result<(), String> {
        self.last_report = Some(rep);
        let (Some(ref p), Some(ref r)) = (&self.store_path, &self.last_report) else {
            return Ok(());
        };
        if let Some(parent) = p.parent() {
            let _ = fs::create_dir_all(parent);
        }
        let body = serde_json::to_vec_pretty(r).map_err(|e| e.to_string())?;
        let tmp = p.with_extension("json.tmp");
        fs::write(&tmp, body).map_err(|e| e.to_string())?;
        fs::rename(&tmp, p).map_err(|e| e.to_string())
    }

    pub fn get_status(&self) -> JsonValue {
        match self.last_report {
            Some(ref r) => serde_json::to_value(r).unwrap_or_else(|_| json!({})),
            None => json!({"ok": null, "calibrated": false}),
        }
    }

    pub fn format_status(&self) -> String {
        let Some(ref r) = self.last_report else {
            return "FOC servo autotune: no run recorded yet (run FOC_SERVO_AUTOTUNE)".into();
        };
        let soak_s = match r.soak {
            Some(ref s) => format!(
                "soak={}({:.0}s, max_err={:.1}um, max_iq={:.3}A)",
                if s.passed { "PASS" } else { "FAIL" },
                s.duration_s,
                s.max_idle_err_um,
                s.max_idle_iq_a
            ),
            None => "soak=skipped".to_string(),
        };
        let pa_s = match r.synced_pa_time_offset_s {
            Some(dt) => format!(" | SyncedPA time_offset={dt:+.4}s (tau_XY={:.2}ms, tau_E={:.2}ms)", r.tau_servo_xy_ms, r.tau_servo_e_ms.unwrap_or(0.0)),
            None => format!(" | tau_XY={:.2}ms", r.tau_servo_xy_ms),
        };
        format!(
            "FOC servo autotune (ok={}, ram={}, saved={}): Kp X={:.0}->{:.0} Y={:.0}->{:.0} E={:?}->{:?} | LESO wp/ws={:.0}/{:.0} b0k={:.2} | {soak_s}{pa_s}{}",
            r.ok,
            r.applied_ram,
            r.persisted_config,
            r.baseline_x_kp,
            r.tuned_x_kp,
            r.baseline_y_kp,
            r.tuned_y_kp,
            r.baseline_e_kp,
            r.tuned_e_kp,
            r.tuned_leso_wp,
            r.tuned_leso_ws,
            r.tuned_leso_b0k,
            if r.warnings.is_empty() {
                String::new()
            } else {
                format!(" | warnings: {}", r.warnings.join("; "))
            }
        )
    }
}

/// Update or insert `(section, key, value)` entries inside a `printer-overrides.cfg` text
/// while preserving all user comments, blank lines, and unrelated sections verbatim.
pub fn upsert_ini_overrides_text(existing: &str, updates: &[(&str, &str, &str)]) -> String {
    let mut lines: Vec<String> = existing.lines().map(String::from).collect();
    for &(want_sec, want_key, want_val) in updates {
        let mut cur_sec = String::new();
        let mut sec_last_content_line: Option<usize> = None;
        let mut replaced = false;

        for (idx, line) in lines.iter_mut().enumerate() {
            let trimmed = line.trim();
            if trimmed.starts_with('[') && trimmed.ends_with(']') && trimmed.len() >= 3 {
                let sec_name = trimmed[1..trimmed.len() - 1].trim();
                cur_sec = sec_name.to_string();
                if cur_sec.eq_ignore_ascii_case(want_sec) {
                    sec_last_content_line = Some(idx);
                }
                continue;
            }
            if cur_sec.eq_ignore_ascii_case(want_sec) {
                if !trimmed.is_empty() {
                    sec_last_content_line = Some(idx);
                }
                if !trimmed.starts_with('#') && !trimmed.starts_with(';') {
                    if let Some((k, _)) = trimmed.split_once(':').or_else(|| trimmed.split_once('='))
                    {
                        if k.trim().eq_ignore_ascii_case(want_key) {
                            *line = format!("{want_key}: {want_val}");
                            replaced = true;
                            break;
                        }
                    }
                }
            }
        }

        if !replaced {
            let entry = format!("{want_key}: {want_val}");
            if let Some(insert_after) = sec_last_content_line {
                lines.insert(insert_after + 1, entry);
            } else {
                if !lines.is_empty() && !lines.last().unwrap().trim().is_empty() {
                    lines.push(String::new());
                }
                lines.push(format!("[{want_sec}]"));
                lines.push(entry);
            }
        }
    }
    let mut out = lines.join("\n");
    if !out.ends_with('\n') {
        out.push('\n');
    }
    out
}

// ============================================================================
// Unified G-Code Command Registry Surface for Wave 2 Host Wiring
// ============================================================================

/// Canonical list of G-code commands provided by `k2_drivers`.
pub const K2_DRIVER_GCODE_COMMANDS: &[&str] = &[
    "PRTOUCH_HOME_Z",
    "PRTOUCH_SCRUB",
    "PRTOUCH_TEST",
    "PRTOUCH_READY",
    "PRTOUCH_OPEN_BASELINE",
    "BED_MESH_CHECK",
    "KZ_ALIGN_STATUS",
    "KZ_ALIGN_BOTTOM",
    "KZ_ALIGN_ABORT",
    "KZ_ALIGN_MEASURE",
    "Z_TILT_APPLY_SAVED",
    "ACCELEROMETER_QUERY",
    "TEST_RESONANCES",
    "SHAPER_CALIBRATE",
    "INPUTSHAPER",
    "TEST_PRESSURE_ADVANCE",
    "PA_CALIBRATE",
    "PA_CAL_RUN",
    "PA_CAL_STATIC",
    "PA_LOG_START",
    "PA_LOG_MARK",
    "PA_LOG_STOP",
    "PA_CAL_ANALYZE",
    "PA_GAUGE_SETUP",
    "NOZZLE_CAM_POWER_OFF",
    "NOZZLE_CAM_SNAPSHOT",
    "NOZZLE_CAM_FOCUS_SWEEP",
    "NOZZLE_CAM_CALIBRATE_OFFSET",
    "NOZZLE_CAM_PA_CAL",
    "NOZZLE_CAM_PA_FUSED",
    "NOZZLE_CAM_FLOW_CAL",
    "SMART_PRIME_PLAN",
    "SMART_PRIME_CAL",
    "POST_PRINT_SURFACE_AUDIT",
    "EXTRUSION_HEALTH_STATUS",
    "SET_EXTRUSION_HEALTH",
    "PRINT_MODEL_REPORT",
    "MECHANICAL_HEALTH_CHECK",
    "MECHANICAL_HEALTH_STATUS",
    "FOC_SERVO_AUTOTUNE",
    "FOC_SERVO_STATUS",
    "BELT_TENSION_STATUS",
    "BELT_TENSION",
    "BELT_TENSION_MOVE",
    "BELT_TENSION_CALIBRATE",
    "BELT_MDL_INFO",
    "BELT_MDL_MOVE",
    "BELT_MDL_SET",
    "BELT_MDL_CAL",
    "SIDE_RFID_STATUS",
    "SIDE_RFID_READ",
];

/// Parse G-code parameter helpers exposed for command handlers.
pub fn parse_confirm_flag(params: &BTreeMap<String, String>) -> Result<bool, String> {
    Ok(param_i32(params, "CONFIRM", 0)? == 1)
}

pub fn parse_optional_axes(params: &BTreeMap<String, String>) -> Vec<BeltAxis> {
    let raw = param_str(params, "AXES").unwrap_or("XY");
    let mut out = Vec::new();
    for ch in raw.chars() {
        match ch.to_ascii_lowercase() {
            'x' if !out.contains(&BeltAxis::X) => out.push(BeltAxis::X),
            'y' if !out.contains(&BeltAxis::Y) => out.push(BeltAxis::Y),
            _ => {}
        }
    }
    if out.is_empty() {
        if let Some(ax_str) = param_str(params, "AXIS") {
            if let Ok(ax) = BeltAxis::parse(ax_str) {
                out.push(ax);
            }
        }
    }
    let _ = (param_f64, param_opt_f64, param_opt_i32);
    out
}

// ============================================================================
// Comprehensive Unit Tests (`#[cfg(test)]`)
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;

    fn temp_test_dir(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "k2klippy_k2_drivers_{}_{}",
            tag,
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    // ---- 1. PRTouch tap contact solve, scrub & K2MeshGuard -----------------

    struct MockPrtouchBackend {
        pos: [f64; 3],
        homed: String,
        temp: f64,
        swap_trig: bool,
        scripted_triggers: VecDeque<Option<f64>>,
        pres_packets: VecDeque<PrtouchPresPacket>,
        fan_caps: Vec<Option<f64>>,
    }

    impl MockPrtouchBackend {
        fn new(triggers: impl IntoIterator<Item = Option<f64>>) -> Self {
            Self {
                pos: [175.0, 175.0, 5.0],
                homed: "xyz".into(),
                temp: 145.0,
                swap_trig: false,
                scripted_triggers: triggers.into_iter().collect(),
                pres_packets: VecDeque::new(),
                fan_caps: Vec::new(),
            }
        }
    }

    impl PrtouchBackend for MockPrtouchBackend {
        fn start_prtouch_step(&mut self, oid: u8, _acq_tick: u32) -> Result<PrtouchAck, String> {
            Ok(PrtouchAck {
                oid,
                err: 0,
                expar0: 0,
                expar1: 0,
            })
        }
        fn stop_prtouch_step(&mut self, _oid: u8) -> Result<(), String> {
            Ok(())
        }
        fn read_prtouch_step(
            &mut self,
            oid: u8,
            idx: u8,
            len: u8,
        ) -> Result<PrtouchStepPacket, String> {
            Ok(PrtouchStepPacket {
                oid,
                buf_len: 0,
                idx,
                len,
                ticks: Vec::new(),
                datas: Vec::new(),
            })
        }
        fn start_prtouch_pres(&mut self, params: StartPresParams) -> Result<PrtouchAck, String> {
            Ok(PrtouchAck {
                oid: params.oid,
                err: 0,
                expar0: 0,
                expar1: 0,
            })
        }
        fn stop_prtouch_pres(&mut self, _oid: u8, _sta_swap: u8) -> Result<(), String> {
            Ok(())
        }
        fn read_prtouch_pres(
            &mut self,
            oid: u8,
            _is_src: u8,
            ch: u8,
            idx: u8,
            _len: u8,
        ) -> Result<PrtouchPresPacket, String> {
            Ok(self.pres_packets.pop_front().unwrap_or(PrtouchPresPacket {
                oid,
                tri_chxs: 0,
                buf_len: 0,
                ch,
                idx,
                len: 0,
                ticks: Vec::new(),
                datas: Vec::new(),
            }))
        }
        fn swap_pin_triggered(&mut self) -> Result<bool, String> {
            Ok(self.swap_trig)
        }
        fn pause_seconds(&mut self, _seconds: f64) {}
        fn get_position(&self) -> [f64; 3] {
            self.pos
        }
        fn set_z_position(&mut self, new_z: f64, mark_homed: bool) {
            self.pos[2] = new_z;
            if mark_homed && !self.homed.contains('z') {
                self.homed.push('z');
            }
        }
        fn clear_z_homing_state(&mut self) {
            self.homed = self.homed.replace('z', "");
        }
        fn manual_move(&mut self, target: [Option<f64>; 3], _speed: f64) -> Result<(), String> {
            for i in 0..3 {
                if let Some(v) = target[i] {
                    self.pos[i] = v;
                }
            }
            Ok(())
        }
        fn run_trsync_probing_z(
            &mut self,
            target_z: f64,
            _speed: f64,
        ) -> Result<Option<f64>, String> {
            match self.scripted_triggers.pop_front().flatten() {
                Some(tz) => {
                    self.pos[2] = tz;
                    Ok(Some(tz))
                }
                None => {
                    self.pos[2] = target_z;
                    Ok(None)
                }
            }
        }
        fn extruder_temp(&self) -> f64 {
            self.temp
        }
        fn homed_axes(&self) -> &str {
            &self.homed
        }
        fn set_fan_cap(&mut self, cap: Option<f64>) {
            self.fan_caps.push(cap);
        }
    }

    #[test]
    fn prtouch_delta_zip_filter_9rule_trigger_and_step_interpolation() {
        // 1. Verify delta-zip decode on a real multi-width compressed packet
        let datas_blob: Vec<u8> = vec![
            5, 0x00, 0xe4, 0xfe, 0x00, 0x80, 0x00, 0x00, 0x80, 0xff, 0xff, 0xff, 0x7f, 0x05,
        ];
        let ticks_blob: Vec<u8> = vec![
            5, 0x00, 0x00, 10, 20, 20, 20, 20, // 5 x 1-byte unsigned tick deltas
        ];
        let pkt = PrtouchPresPacket {
            oid: 1,
            tri_chxs: 1,
            buf_len: 64,
            ch: 0,
            idx: 0,
            len: 5,
            ticks: ticks_blob,
            datas: datas_blob,
        };
        let dec = decode_pres_packet(&pkt).unwrap();
        assert_eq!(dec.values, vec![-2, -32770, -8421378, 2139062269, 2139062274]);
        assert_eq!(dec.ticks, vec![10, 30, 50, 70, 90]);

        // 2. Verify 9-rule contact trigger + step-buffer interpolation
        let mut ramp = vec![100.0f64; 32];
        ramp[10] = 75_000.0; // isolated ADC glitch suppressed by Rule 4
        ramp[29] = 2_000.0;
        ramp[30] = 3_500.0;
        ramp[31] = 6_000.0;
        let verdict = evaluate_contact_trigger(&ramp, 32, 0.8, 4_000.0, 50_000.0).unwrap();
        assert_eq!(verdict, TriggerVerdict::FitAllRules);

        let mut step_ticks = Vec::new();
        let mut step_datas = Vec::new();
        for (tk, st) in [(1_000u32, 800i32), (2_000u32, 400i32)] {
            step_ticks.extend_from_slice(&tk.to_le_bytes());
            step_datas.extend_from_slice(&st.to_le_bytes());
        }
        let snaps = decode_step_packet(&PrtouchStepPacket {
            oid: 2,
            buf_len: 64,
            idx: 0,
            len: 2,
            ticks: step_ticks,
            datas: step_datas,
        });
        // step_dist = 0.0025 mm/step (8mm / 3200), contact_tick = 1500 -> 600 steps -> 1.500 mm
        let z_hit = interpolate_contact_z(&snaps, 1_500, 0.0025, 0.0).unwrap();
        assert!((z_hit - 1.500).abs() < 1e-9);

        // 3. Full host tap solver over steady baseline + crisp contact impulse
        let mut raw_stream = vec![10_000i64; 44];
        raw_stream[41] = 14_000;
        raw_stream[42] = 22_000;
        raw_stream[43] = 38_000;
        let win = DecodedPresWindow {
            tri_chxs: 1,
            buf_len: 44,
            ticks: (0..44).map(|i| 1_000 + i * 20).collect(),
            values: raw_stream,
        };
        let drv = PrtouchDriver::new(PrtouchConfig::default(), K2MeshGuardConfig::default());
        let solved = drv
            .solve_host_contact_tap(&win, &snaps, 0.0025, 0.0)
            .unwrap();
        assert!(solved.is_some());
    }

    #[test]
    fn prtouch_home_z_outlier_rejection_retry_and_nozzle_scrub() {
        // Tap 1 is noisy (+0.35), followed by a clean miss (retried!), then 3 tight taps around -0.040
        let mut cfg = PrtouchConfig::default();
        cfg.home_samples = 3;
        cfg.home_max_touches = 5;
        cfg.home_allowed_noisy = 1;
        cfg.home_tolerance = 0.02;
        cfg.no_trigger_retries = 1;
        cfg.no_trigger_retry_max_distance = 5.0;

        let mut drv = PrtouchDriver::new(cfg, K2MeshGuardConfig::default());
        let mut backend = MockPrtouchBackend::new([
            Some(0.350),  // noisy blob tap
            None,         // missed tap -> auto-retried once
            Some(-0.042), // retry succeeds
            Some(-0.040),
            Some(-0.038),
        ]);
        let (median_z, _logs) = drv.home_z(&mut backend, None, None, None, None, None).unwrap();
        assert!((median_z - (-0.040)).abs() < 1e-6);
        assert!((backend.get_position()[2] - (2.0 - (-0.040))).abs() < 1e-6);
        assert!(drv.contact_plane_valid);

        // PRTOUCH_SCRUB: 3 normal/firm centre pairs (deflection = 0.060 > 0.035 -> tab=true, depth=0.15),
        // initial ends (0.120, 0.140), pass 1 drops ends by 0.030, pass 2 drops by 0.004 (< 0.01 -> clean!)
        let mut scrub_backend = MockPrtouchBackend::new([
            Some(0.130),
            Some(0.070), // pair 1: defl 0.060
            Some(0.131),
            Some(0.071), // pair 2: defl 0.060
            Some(0.129),
            Some(0.069), // pair 3: defl 0.060
            Some(0.120),
            Some(0.140), // initial ends (avg 0.130)
            Some(0.090),
            Some(0.110), // after pass 1 (avg 0.100, shortened = 0.030 >= 0.01)
            Some(0.086),
            Some(0.106), // after pass 2 (avg 0.096, shortened = 0.004 < 0.01 -> done!)
        ]);
        let (status, _) = drv
            .scrub_nozzle(&mut scrub_backend, None, None, Some(354.5))
            .unwrap();
        assert_eq!(status.state, "done");
        assert_eq!(status.tab, Some(true));
        assert_eq!(status.depth, Some(0.15));
        assert_eq!(status.passes, Some(2));
        assert_eq!(status.clean, Some(true));
    }

    #[test]
    fn mesh_contamination_guard_confirms_outliers_and_checks_deviation_slope() {
        // 3x3 mesh where center (1, 1) has a +0.25 mm debris speck while true surface is flat 0.01
        let mut base = Vec::new();
        let mut probed = Vec::new();
        for iy in 0..3 {
            for ix in 0..3 {
                let x = 25.0 + (ix as f64) * 150.0;
                let y = 25.0 + (iy as f64) * 150.0;
                let z = if ix == 1 && iy == 1 { 0.260 } else { 0.010 };
                base.push((x, y));
                probed.push(MeshPointResult { x, y, bed_z: z });
            }
        }
        let guard = K2MeshGuard::new(K2MeshGuardConfig::default());
        let mut reprobed_coords = Vec::new();
        let (cleaned, msgs) = guard
            .confirm_mesh_positions(&base, &probed, |x, y, count| {
                reprobed_coords.push((x, y, count));
                Ok(vec![0.012, 0.010])
            })
            .unwrap();
        assert_eq!(reprobed_coords, vec![(175.0, 175.0, 2)]);
        // Median of [old=0.260, 0.012, 0.010] == 0.012 -> isolated bad reading rejected!
        assert!((cleaned[4].bed_z - 0.012).abs() < 1e-9);
        assert!(msgs.iter().any(|m| m.contains("confirming 1 abnormal point")));

        // BED_MESH_CHECK: clean matrix passes; contaminated matrix fails slope & deviation
        let clean_mat = vec![
            vec![0.010, 0.015, 0.012],
            vec![0.011, 0.012, 0.014],
            vec![0.009, 0.013, 0.011],
        ];
        let rep_ok =
            check_bed_mesh_matrix(&clean_mat, (25.0, 25.0), (325.0, 325.0), Some(1.0), Some(0.02))
                .unwrap();
        assert!(rep_ok.ok);

        let dirty_mat = vec![
            vec![0.0, 0.0, 0.0],
            vec![0.0, 4.5, 0.0],
            vec![0.0, 0.0, 0.0],
        ];
        let rep_bad =
            check_bed_mesh_matrix(&dirty_mat, (25.0, 25.0), (325.0, 325.0), Some(2.0), Some(0.02))
                .unwrap();
        assert!(!rep_bad.ok);
        assert!(rep_bad.summary.contains("deviation") && rep_bad.summary.contains("slope"));
    }

    // ---- 2. KZ_ALIGN_BOTTOM offset/timing math & Z_TILT_APPLY_SAVED --------

    struct MockZAlignBackend {
        z: f64,
        homed: String,
        outcomes: VecDeque<ZAlignQueryOutcome>,
        trigger_heights: Vec<f64>,
        force_stops: usize,
        pstate: &'static str,
        print_dur: f64,
        preprint: bool,
    }

    impl ZAlignBackend for MockZAlignBackend {
        fn print_state(&self) -> (&str, f64) {
            (self.pstate, self.print_dur)
        }
        fn is_preprint_startup(&self) -> bool {
            self.preprint
        }
        fn homed_axes(&self) -> &str {
            &self.homed
        }
        fn get_position(&self) -> [f64; 3] {
            [175.0, 175.0, self.z]
        }
        fn set_z_position(&mut self, z: f64, mark_homed: bool) {
            self.z = z;
            if mark_homed && !self.homed.contains('z') {
                self.homed.push('z');
            }
        }
        fn clear_z_homing_state(&mut self) {
            self.homed = self.homed.replace('z', "");
        }
        fn enable_z_stepper(&mut self, _stepper_name: &str) -> Result<(), String> {
            Ok(())
        }
        fn manual_move_z(&mut self, target_z: f64, _speed: f64) -> Result<(), String> {
            self.z = target_z;
            Ok(())
        }
        fn z_stepper_mcu_positions(&self) -> BTreeMap<String, i64> {
            let mut m = BTreeMap::new();
            m.insert("stepper_z".into(), 141_200);
            m.insert("stepper_z1".into(), 141_204);
            m
        }
        fn read_optical_switches(&mut self) -> Vec<bool> {
            self.trigger_heights.iter().map(|&th| self.z >= th).collect()
        }
        fn run_query_z_align(
            &mut self,
            _oid: u8,
            _timings: ZAlignTimings,
            _filter_cnt: u8,
            _timeout_sec: f64,
        ) -> Result<ZAlignQueryOutcome, String> {
            Ok(self.outcomes.pop_front().unwrap_or(ZAlignQueryOutcome::Timeout))
        }
        fn send_z_align_force_stop(&mut self, _oid: u8) -> Result<(), String> {
            self.force_stops += 1;
            Ok(())
        }
    }

    #[test]
    fn kz_align_bottom_timings_dual_z_convergence_measure_and_z_tilt_saved() {
        // 120 MHz, 8 mm lead, 16 microsteps -> step_distance = 0.0025 mm
        // speed 10 mm/s -> 120e6 * 0.0025 / 10 / 2 = 15_000 ticks
        // rising 10 mm -> (10 / 0.0025) * 2 = 8_000 two-edge steps
        // safe 40 mm -> (40 / 0.0025) * 2 = 32_000 two-edge steps
        let t = compute_z_align_timings(120_000_000.0, 8.0, 16, 10.0, 5.0, 10.0, 40.0);
        assert_eq!(t.quick_speed_ticks, 15_000);
        assert_eq!(t.slow_speed_ticks, 30_000);
        assert_eq!(t.rising_dist_steps, 8_000);
        assert_eq!(t.safe_dist_steps, 32_000);

        let mut drv = K2ZAlignDriver::new(K2ZAlignConfig::default());
        let mut backend = MockZAlignBackend {
            z: 50.0,
            homed: String::new(),
            outcomes: VecDeque::from([
                ZAlignQueryOutcome::Status {
                    flag: 1,
                    delta_error1: 28, // > tolerance 10 -> retry!
                },
                ZAlignQueryOutcome::Status {
                    flag: 1,
                    delta_error1: -3, // < tolerance 10 -> converged!
                },
            ]),
            trigger_heights: vec![352.65, 353.10],
            force_stops: 0,
            pstate: "standby",
            print_dur: 0.0,
            preprint: false,
        };
        let logs = drv.align_bottom(&mut backend, true, None, None).unwrap();
        assert_eq!(drv.last_passes, 2);
        // Position set to 353.0 then retracted by 10.0 -> 343.0
        assert!((backend.z - 343.0).abs() < 1e-9);
        assert!(backend.homed.contains('z'));
        assert!(drv.bottom_mcu.as_ref().unwrap().contains_key("stepper_z1"));
        assert!(logs.iter().any(|l| l.contains("retrying")));

        // Mid-print & paused guards must still refuse KZ_ALIGN_BOTTOM, while pre-print
        // startup (`START_PRINT` after chute purge extrusion) is permitted.
        backend.pstate = "printing";
        backend.print_dur = 169.061;
        backend.preprint = false;
        let err_mid = drv.align_bottom(&mut backend, true, None, None).unwrap_err();
        assert!(err_mid.contains("refused while print state is printing"));

        backend.pstate = "paused";
        backend.preprint = true;
        let err_paused = drv.align_bottom(&mut backend, true, None, None).unwrap_err();
        assert!(err_paused.contains("refused while print state is paused"));

        backend.pstate = "printing";
        backend.print_dur = 169.061;
        backend.preprint = true;
        backend.outcomes.push_back(ZAlignQueryOutcome::Status {
            flag: 1,
            delta_error1: 2,
        });
        assert!(drv.align_bottom(&mut backend, true, None, None).is_ok());
        backend.pstate = "standby";
        backend.print_dur = 0.0;
        backend.preprint = false;

        // KZ_ALIGN_MEASURE finds PA15 @ ~352.65 and PA8 @ ~353.10 and suggests min (352.65)
        backend.z = 340.0;
        let (found, suggested, report) = drv
            .measure_switches(&mut backend, true, Some(350.0), Some(10.0))
            .unwrap();
        assert_eq!(found.len(), 2);
        assert!((found[&0] - 352.65).abs() < 0.06);
        assert!((found[&1] - 353.10).abs() < 0.06);
        assert_eq!(suggested, Some(round_n(found[&0], 2)));
        assert!(report.contains("PA15 triggers") && report.contains("PA8 triggers"));

        // Z_TILT_APPLY_SAVED roundtrip + MAX safety limit
        let dir = temp_test_dir("ztilt");
        let store = ZTiltSavedStore::new(dir.join("hark_z_tilt.json"), 2);
        assert!(!store.has_saved());
        store.save_adjustments(&[-0.14231, 0.14231]).unwrap();
        assert!(store.has_saved());
        let mut applied = Vec::new();
        let (_, msg) = store
            .apply_saved(2.0, |adj| {
                applied = adj.to_vec();
                Ok(())
            })
            .unwrap();
        assert_eq!(applied, vec![-0.14231, 0.14231]);
        assert!(msg.contains("-0.1423, 0.1423"));
        assert!(store.apply_saved(0.05, |_| Ok(())).is_err());
        let _ = fs::remove_dir_all(&dir);
    }

    // ---- 3. LIS2DW + In-Process `k2pa` Shaper & Load-Cell PA Calibration ---

    #[test]
    fn in_process_lis2dw_unpack_and_k2pa_shaper_calibration() {
        // Synthesize 4.0 seconds of 1600 Hz (6400 samples = 800 blocks of 8 samples)
        // resonant X-axis response around 54 Hz packed into real 14-bit LIS2DW blocks!
        let mut drv = Lis2dwK2Driver::new(4, "lis2dw", "x, y, z", 120_000_000.0).unwrap();
        drv.clock_sync.reset(0.0, 0);
        drv.clock_sync.update(4.0, 6400);
        drv.last_sequence = 799;

        let f0 = 54.0;
        let zeta = 0.08;
        let mut blocks = Vec::with_capacity(800);
        for seq in 0..800u16 {
            let mut payload = Vec::with_capacity(48);
            for s in 0..8usize {
                let idx = (seq as usize) * 8 + s;
                let t = (idx as f64) / 1600.0;
                // Chirp instantaneous frequency f(t) = 15 + 30*t Hz -> phase = 2*pi*(15*t + 0.5*30*t^2)
                let f = 15.0 + 30.0 * t;
                let phase = 2.0 * PI * (15.0 * t + 15.0 * t * t);
                let r = f / f0;
                let mag = (f * f) / ((1.0 - r * r).powi(2) + (2.0 * zeta * r).powi(2)).sqrt();
                let ax_mms2 = mag * phase.sin();
                let raw_i16 = ((ax_mms2 / lis2dw_proto::LIS2DW_SCALE).round() as i32)
                    .clamp(-32_000, 32_000) as i16;
                payload.extend_from_slice(&raw_i16.to_le_bytes());
                payload.extend_from_slice(&0i16.to_le_bytes());
                payload.extend_from_slice(&0i16.to_le_bytes());
            }
            blocks.push(Lis2dwRawBlock {
                sequence: seq,
                data: payload,
            });
        }

        let unpacked = drv.unpack_blocks(&blocks).unwrap();
        assert_eq!(unpacked.len(), 6400);

        let (fit, _psd, _all) =
            calibrate_shaper_from_samples("x", &unpacked, 5.0, None, None, None).unwrap();
        assert!(
            ["zv", "mzv", "ei", "2hump_ei", "3hump_ei"]
                .contains(&fit.recommended_shaper.as_str()),
            "unexpected shaper: {}",
            fit.recommended_shaper
        );
        assert!(
            (35.0..=80.0).contains(&fit.recommended_freq_hz),
            "expected shaper freq near 54 Hz resonance, got {:.1} Hz",
            fit.recommended_freq_hz
        );
        assert!(fit.max_accel >= 2000.0);
    }

    struct MockSecondaryLis2dwBackend {
        regs: BTreeMap<u8, u8>,
        mcu_hz: f64,
        /// Non-zero >2^32 SecondarySync offset distinguishing `print_time_to_clock` from `seconds_to_clock`.
        secondary_offset_ticks: u64,
        now_pt: f64,
        active_reqclock: Option<u32>,
        rest_ticks: u32,
        queries: Vec<(u8, u32, u32)>,
        dwells: Vec<f64>,
        blocks: Vec<Lis2dwRawBlock>,
        next_seq: u16,
    }

    impl MockSecondaryLis2dwBackend {
        fn new() -> Self {
            let mut regs = BTreeMap::new();
            regs.insert(lis2dw_proto::REG_WHO_AM_I, lis2dw_proto::LIS2DW_DEV_ID);
            Self {
                regs,
                mcu_hz: 72_000_000.0,
                secondary_offset_ticks: 5_123_456_789,
                now_pt: 42.500,
                active_reqclock: None,
                rest_ticks: 0,
                queries: Vec::new(),
                dwells: Vec::new(),
                blocks: Vec::new(),
                next_seq: 0,
            }
        }

        fn pt_to_clk64(&self, pt: f64) -> u64 {
            self.secondary_offset_ticks + (pt * self.mcu_hz).round() as u64
        }
    }

    impl Lis2dwBackend for MockSecondaryLis2dwBackend {
        fn spi_read_reg(&mut self, reg: u8) -> Result<u8, String> {
            Ok(*self.regs.get(&reg).unwrap_or(&0))
        }
        fn spi_write_reg(&mut self, reg: u8, val: u8) -> Result<(), String> {
            self.regs.insert(reg, val);
            Ok(())
        }
        fn send_query_lis2dw(&mut self, oid: u8, clock: u32, rest_ticks: u32) -> Result<(), String> {
            self.queries.push((oid, clock, rest_ticks));
            if clock == 0 && rest_ticks == 0 {
                self.active_reqclock = None;
            } else {
                self.active_reqclock = Some(clock);
                self.rest_ticks = rest_ticks;
                self.next_seq = 0;
            }
            Ok(())
        }
        fn query_lis2dw_status(&mut self, _oid: u8) -> Result<Lis2dwStatusReply, String> {
            let clk32 = (self.pt_to_clk64(self.now_pt) & 0xffff_ffff) as u32;
            Ok(Lis2dwStatusReply {
                clock: clk32,
                query_ticks: 3_600,
                next_sequence: self.next_seq,
                buffered: 0,
                fifo: 2,
                limit_count: 0,
            })
        }
        fn drain_lis2dw_blocks(&mut self) -> Vec<Lis2dwRawBlock> {
            std::mem::take(&mut self.blocks)
        }
        fn clock32_to_print_time(&self, clock32: u32) -> f64 {
            let cur64 = self.pt_to_clk64(self.now_pt);
            let diff32 = clock32.wrapping_sub((cur64 & 0xffff_ffff) as u32) as i32;
            let clk64 = (cur64 as i64 + diff32 as i64) as u64;
            ((clk64 - self.secondary_offset_ticks) as f64) / self.mcu_hz
        }
        fn estimated_print_time(&self) -> f64 {
            self.now_pt
        }
        fn seconds_to_clock(&self, secs: f64) -> u32 {
            (secs * self.mcu_hz).round() as u32
        }
        fn print_time_to_clock(&self, print_time: f64) -> u64 {
            self.pt_to_clk64(print_time)
        }
        fn dwell_for_samples(&mut self, duration_sec: f64) {
            self.dwells.push(duration_sec);
            let start_pt = self.now_pt + 0.100;
            let expected_reqclock = (self.pt_to_clk64(start_pt) & 0xffff_ffff) as u32;
            self.now_pt += duration_sec;
            // Only stream blocks if reqclock included SecondarySync offset AND dwell >= 0.10s past reqclock!
            if self.active_reqclock == Some(expected_reqclock) && self.now_pt > start_pt {
                let active_sec = self.now_pt - start_pt;
                let total_samples = (active_sec * lis2dw_proto::DATA_RATE_HZ).floor() as usize;
                let n_blocks = total_samples / (lis2dw_proto::SAMPLES_PER_BLOCK as usize);
                let z_1g_raw = ((9806.65 / lis2dw_proto::LIS2DW_SCALE).round() as i32) as i16;
                for seq in 0..(n_blocks as u16) {
                    let mut data = Vec::with_capacity(48);
                    for _ in 0..8 {
                        data.extend_from_slice(&12i16.to_le_bytes());
                        data.extend_from_slice(&(-8i16).to_le_bytes());
                        data.extend_from_slice(&z_1g_raw.to_le_bytes());
                    }
                    self.blocks.push(Lis2dwRawBlock { sequence: seq, data });
                }
                self.next_seq = n_blocks as u16;
            }
        }
    }

    #[test]
    fn lis2dw_accelerometer_query_secondary_mcu_clock_offset_and_dwell() {
        let mut backend = MockSecondaryLis2dwBackend::new();
        let start_pt = backend.now_pt + 0.100;
        let expected_reqclock = (backend.pt_to_clk64(start_pt) & 0xffff_ffff) as u32;
        assert_ne!(
            expected_reqclock,
            backend.seconds_to_clock(start_pt),
            "secondary MCU offset must distinguish print_time_to_clock from seconds_to_clock"
        );

        let mut drv = Lis2dwK2Driver::new(7, "lis2dw", "x, y, z", 72_000_000.0).unwrap();
        let (xyz, msg) = drv.accelerometer_query(&mut backend).unwrap();

        // 1. Verified reqclock used print_time_to_clock(start_pt) and stop sent (0, 0) + FIFO_CTRL=0x00
        assert_eq!(backend.queries.len(), 2);
        assert_eq!(backend.queries[0].0, 7);
        assert_eq!(backend.queries[0].1, expected_reqclock);
        assert_eq!(backend.queries[1], (7, 0, 0));
        assert_eq!(backend.regs.get(&lis2dw_proto::REG_FIFO_CTRL), Some(&0x00));
        assert_eq!(backend.regs.get(&lis2dw_proto::REG_CTRL1), Some(&0x00));

        // 2. Verified 0.20s dwell occurred (~160 samples = 20 blocks streamed) and clock_sync stayed ~1600 Hz
        assert_eq!(backend.dwells, vec![0.20]);
        let (_, _, inv_freq) = drv.clock_sync.time_translation();
        let est_hz = 1.0 / inv_freq;
        assert!(
            (1500.0..=1700.0).contains(&est_hz),
            "expected ~1600 Hz time translation, got {est_hz:.1} Hz"
        );

        // 3. Verified 1g Z acceleration unpacked cleanly
        assert!(xyz[0].abs() < 150.0 && xyz[1].abs() < 150.0);
        assert!((xyz[2] - 9806.65).abs() < 20.0, "got z={} ({msg})", xyz[2]);
        assert!(msg.starts_with("accelerometer values (x, y, z):"));
    }

    #[test]
    fn in_process_k2pa_step_response_overshoot_and_cal_run_pa_solvers() {
        // 1. Step-response first-order nozzle simulation (tau = 0.048 s)
        let true_tau = 0.048;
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
        let mut samples = Vec::with_capacity(n);
        for i in 0..n {
            let ti = (i as f64) * dt;
            let m = moves
                .iter()
                .find(|m| ti >= m[0] && ti < m[0] + m[1])
                .unwrap();
            let v = m[2] + m[3] * (ti - m[0]);
            q += (dt / true_tau) * (v - q);
            samples.push([ti, -1000.0 * q]); // negative strain-gauge polarity!
        }

        let sr = solve_pa_step_response_in_process(
            samples, moves, 0.01, 0.002, 0.015, 0, true, false,
        )
        .unwrap();
        assert_eq!(sr.status, "ok");
        assert_eq!(sr.force_sign, Some(-1));
        let tau = sr.overall_tau.unwrap();
        assert!(
            (tau - true_tau).abs() < 0.005,
            "expected tau ~{true_tau}, got {tau}"
        );

        // Verify PA_CAL_STATIC per-material scaling (PLA 0.4 mm -> x1.34; 0.8 mm -> x1.00)
        let eval_pla = evaluate_pa_cal_static_result(tau, &[tau, tau + 0.004], "PLA", 0.4, 0.01, 0.15, 0.05);
        assert!(eval_pla.plausible);
        assert!((eval_pla.scale - 1.34).abs() < 1e-9);
        assert!((eval_pla.scaled_pa - round_n(tau * 1.34, 4)).abs() < 1e-9);
        let eval_08 = evaluate_pa_cal_static_result(tau, &[tau], "PLA", 0.8, 0.01, 0.15, 0.05);
        assert!((eval_08.scale - 1.00).abs() < 1e-9);

        // 2. Bayesian search_overshoot + simulation correction
        let obs: Vec<(f64, bool)> = [0.03, 0.08, 0.05, 0.06, 0.052, 0.056, 0.054]
            .iter()
            .map(|&pa| (pa, pa > 0.055))
            .collect();
        let ov_res = finalize_pa_overshoot_search(
            0.0,
            1.0,
            &obs,
            0.04,
            0.01,
            2.0 / FILAMENT_AREA_175,
            10.0 / FILAMENT_AREA_175,
            80.0,
            false,
        )
        .unwrap();
        assert!((ov_res.detected_pa - 0.055).abs() < 0.008);
        assert!(ov_res.corrected_pa <= ov_res.detected_pa);
    }

    // ---- 4. Nozzle-Cam Vision Calibration, Fused PA Math & Belt Tensioners -

    struct SyntheticCamSource {
        frames: VecDeque<RgbImage>,
    }

    impl NozzleCamFrameSource for SyntheticCamSource {
        fn capture_rgb_at(
            &mut self,
            _bed_x: f64,
            _bed_y: f64,
            _z_mm: f64,
            _opts: &CaptureOptions,
            _out_jpeg_path: Option<&Path>,
        ) -> Result<RgbImage, String> {
            self.frames
                .pop_front()
                .ok_or_else(|| "no synthetic frame queued".into())
        }
    }

    fn paint_disc(img: &mut RgbImage, cx: f64, cy: f64, r: f64, rgb: [u8; 3]) {
        let x0 = ((cx - r - 1.0).max(0.0)) as usize;
        let x1 = ((cx + r + 1.0).min((img.width - 1) as f64)) as usize;
        let y0 = ((cy - r - 1.0).max(0.0)) as usize;
        let y1 = ((cy + r + 1.0).min((img.height - 1) as f64)) as usize;
        for y in y0..=y1 {
            for x in x0..=x1 {
                let dx = (x as f64) - cx;
                let dy = (y as f64) - cy;
                if dx * dx + dy * dy <= r * r {
                    let idx = (y * img.width + x) * 3;
                    img.data[idx..idx + 3].copy_from_slice(&rgb);
                }
            }
        }
    }

    #[test]
    fn nozzle_cam_fused_pa_planning_pf2_gpio_power_gate_and_offset_cal() {
        // 1. Sensor-fusion PA sweep planning (0.4 mm PLA, load-cell flow cap = 24 mm^3/s,
        //    load-cell PA raw = 0.033 -> prior = 0.033 * 1.34 = 0.04422)
        let plan = plan_fused_pa_sweep(
            PaMode::Nested,
            0.4,
            "PLA",
            7,
            Some(0.033),
            Some(24.0),
            None,
            None,
            None,
            None,
        );
        assert_eq!(plan.pas.len(), 7);
        assert!((plan.prior_scale.unwrap() - 1.34).abs() < 1e-9);
        let mid_pa = plan.pas[3];
        assert!((mid_pa - 0.0442).abs() < 0.002);
        assert!((45.0..=95.0).contains(&plan.print_speed_mm_s));

        // 2. Verify PF2 (gpio162) RAII power-off + in-process 2-dot offset calibration!
        let dir = temp_test_dir("nozzlecam");
        let gpio_file = dir.join("gpio162_value");
        fs::write(&gpio_file, b"1\n").unwrap();

        let mut cfg = K2NozzleCamConfig::default();
        cfg.gpio_value_path = gpio_file.clone();
        cfg.output_dir = dir.join("out");
        cfg.offset_x = 0.0;
        cfg.offset_y = -20.0;
        let mut cam_drv = K2NozzleCamDriver::new(cfg);

        // Render two bright white 6.0 mm spaced dots at 50 px/mm (300 px apart) shifted by
        // (+25 px, -40 px) -> true offset from initial (0, -20) is (+0.50 mm, -20.80 mm)!
        let mut dot_img = RgbImage::new(640, 480, [32, 30, 28]);
        // Center is (320, 240); place midpoint at (320 + 25, 240 + 40) = (345, 280)
        paint_disc(&mut dot_img, 345.0 - 150.0, 280.0, 32.0, [235, 232, 226]);
        paint_disc(&mut dot_img, 345.0 + 150.0, 280.0, 32.0, [235, 232, 226]);

        let mut src = SyntheticCamSource {
            frames: VecDeque::from([dot_img]),
        };
        let off_res = cam_drv
            .calibrate_offset(&mut src, (175.0, 175.0), 6.0, Some(12.0), None)
            .unwrap();
        assert!(off_res.ok, "offset cal failed: {:?}", off_res.reason);
        assert!((off_res.px_per_mm - 50.0).abs() < 1.0);
        // PF2 GPIO must automatically return to "1" (OFF) after calibrate_offset drops guard!
        assert_eq!(fs::read_to_string(&gpio_file).unwrap().trim(), "1");

        // 3. Verify NOZZLE_CAM_FOCUS_SWEEP picks sharpest focal Z height directly via k2vision::calib
        let mut sharp_frame = RgbImage::new(240, 180, [36, 34, 32]);
        paint_disc(&mut sharp_frame, 120.0, 90.0, 42.0, [235, 232, 224]);
        let blur_frame = |src: &RgbImage, rad: usize| -> RgbImage {
            let l = src.to_luma().box_blur(rad);
            let mut data = Vec::with_capacity(src.width * src.height * 3);
            for &v in &l.data {
                let u = v.clamp(0.0, 255.0) as u8;
                data.extend_from_slice(&[u, u, u]);
            }
            RgbImage {
                width: src.width,
                height: src.height,
                data,
            }
        };
        let mut focus_src = SyntheticCamSource {
            frames: VecDeque::from([
                blur_frame(&sharp_frame, 4),
                sharp_frame.clone(),
                blur_frame(&sharp_frame, 6),
            ]),
        };
        let focus_res = cam_drv
            .focus_sweep(&mut focus_src, 175.0, 175.0, &[8.0, 12.0, 16.0], None)
            .unwrap();
        assert!(focus_res.ok);
        assert_eq!(focus_res.best_z_mm, 12.0);
        assert_eq!(fs::read_to_string(&gpio_file).unwrap().trim(), "1");

        // 4. Verify sensor-fusion agreement classification ("strong" vs "divergent")
        let dummy_sweep = PaSweepResult {
            ok: true,
            reason: None,
            best_pa: 0.0442,
            zero_crossing_pa: Some(0.0442),
            min_score_pa: Some(0.0440),
            confidence: 0.92,
            bulge_correlation: -0.96,
            candidates: Vec::new(),
        };
        let diag_strong =
            evaluate_optical_squish_and_fusion(&dummy_sweep, 0.4, 1.0, Some(0.033));
        assert_eq!(diag_strong.sensor_agreement.as_deref(), Some("strong"));
        assert!((diag_strong.empirical_scale.unwrap() - 1.339).abs() < 0.01);

        let diag_div = evaluate_optical_squish_and_fusion(&dummy_sweep, 0.4, 1.0, Some(0.012));
        assert_eq!(diag_div.sensor_agreement.as_deref(), Some("divergent"));

        let _ = fs::remove_dir_all(&dir);
    }

    #[derive(Clone, Copy)]
    struct AxisMockState {
        place: u32,
        adc: u32,
        idle_adc: u32,
        full_adc: u32,
    }

    struct MockBeltBus {
        x: AxisMockState,
        y: AxisMockState,
        homed: String,
        pos: [f64; 3],
        purge_safe_y: Option<f64>,
        has_maint: bool,
        scripts: Vec<String>,
        pauses: Vec<f64>,
    }

    impl MockBeltBus {
        fn new() -> Self {
            Self {
                x: AxisMockState {
                    place: 100,
                    adc: 1120,
                    idle_adc: 1400,
                    full_adc: 1600,
                },
                y: AxisMockState {
                    place: 80,
                    adc: 1200,
                    idle_adc: 1400,
                    full_adc: 1600,
                },
                homed: "z".into(), // XY intentionally unhomed, Z homed at low Z=2.0
                pos: [10.0, 15.0, 2.0],
                purge_safe_y: Some(325.0),
                has_maint: true,
                scripts: Vec::new(),
                pauses: Vec::new(),
            }
        }

        fn state_mut(&mut self, addr: u8) -> &mut AxisMockState {
            if addr == TENSIONER_ADDR_Y {
                &mut self.y
            } else {
                &mut self.x
            }
        }
    }

    impl BeltTensionBusBackend for MockBeltBus {
        fn xfer_frame(
            &mut self,
            addr: u8,
            tx_frame: &[u8],
            _is_read: bool,
        ) -> Result<Vec<u8>, String> {
            let func = tx_frame[4];
            let mut reply_payload = vec![0x00, func];
            let st = self.state_mut(addr);
            match func {
                belt_tension_proto::FUNC_VERSION => {
                    reply_payload.extend_from_slice(&[0x01, 0x02, 0x01, 0x05]);
                }
                belt_tension_proto::FUNC_READ_FLASH => {
                    reply_payload.push(3);
                    reply_payload.extend_from_slice(&st.place.to_be_bytes());
                    reply_payload.extend_from_slice(&st.idle_adc.to_be_bytes());
                    reply_payload.extend_from_slice(&st.full_adc.to_be_bytes());
                }
                belt_tension_proto::FUNC_WRITE_FLASH => {
                    st.place = u32::from_be_bytes([
                        tx_frame[6],
                        tx_frame[7],
                        tx_frame[8],
                        tx_frame[9],
                    ]);
                    st.idle_adc = u32::from_be_bytes([
                        tx_frame[10],
                        tx_frame[11],
                        tx_frame[12],
                        tx_frame[13],
                    ]);
                    st.full_adc = u32::from_be_bytes([
                        tx_frame[14],
                        tx_frame[15],
                        tx_frame[16],
                        tx_frame[17],
                    ]);
                    reply_payload.extend_from_slice(&tx_frame[5..18]);
                }
                belt_tension_proto::FUNC_READ_ADC => {
                    reply_payload.extend_from_slice(&st.adc.to_be_bytes());
                }
                belt_tension_proto::FUNC_MOVE => {
                    let tighten = tx_frame[5] != 0;
                    let steps = u32::from_be_bytes([
                        tx_frame[6],
                        tx_frame[7],
                        tx_frame[8],
                        tx_frame[9],
                    ]);
                    if tighten {
                        st.adc = st.adc.saturating_add(steps * 25);
                    } else {
                        st.adc = st.adc.saturating_sub(steps * 25);
                    }
                    reply_payload.push(tx_frame[5]);
                    reply_payload.extend_from_slice(&steps.to_be_bytes());
                }
                _ => {}
            }
            build_frame(addr, &reply_payload)
        }
        fn pause_seconds(&mut self, seconds: f64) {
            self.pauses.push(seconds);
        }
        fn run_gcode_script(&mut self, script: &str) -> Result<(), String> {
            if script == "G28 X Y" {
                self.homed = "xyz".into();
            } else if script == "G1 Z10 F600" {
                self.pos[2] = 10.0;
            }
            self.scripts.push(script.to_string());
            Ok(())
        }
        fn homed_axes(&self) -> &str {
            &self.homed
        }
        fn toolhead_position(&self) -> [f64; 3] {
            self.pos
        }
        fn cfs_purge_safe_y(&self) -> Option<f64> {
            self.purge_safe_y
        }
        fn has_hark_maintenance(&self) -> bool {
            self.has_maint
        }
    }

    #[test]
    fn belt_tension_rs485_fit_safety_park_move_and_calibrate() {
        // idle_adc=1400 -> 140 N, full_adc=1600 -> 160 N (10 ADC counts/N)
        let fit = belt_tension_fit(1400, 1600, 140.0, 160.0).unwrap();
        assert!((belt_tension_from_adc(1100, fit) - 110.0).abs() < 1e-9);
        assert_eq!(belt_next_move(140.0, 139.0, 1, 0.02), Some(0)); // within 2% -> 0 steps
        assert_eq!(belt_next_move(140.0, 100.0, 201, 0.02), None); // >200 attempts -> None

        // 1. Verify safety sequence in auto_tension: G28 X Y -> G90 -> G1 Z10 -> rear-center park
        //    bounded by cfs_purge_safe_y (min(350-20=330, 325) = 325.0) BEFORE any FORCE_MOVE,
        //    0.3s pause after MOTOR_STALL_MODE DATA=2, final XY disable, and MAINTENANCE_DONE!
        let mut bus = MockBeltBus::new();
        let mut drv = K2BeltTensionDriver::new(K2BeltTensionConfig::default());
        assert!(drv.auto_tension(&mut bus, &[BeltAxis::X], None, false).is_err());

        let out = drv
            .auto_tension(&mut bus, &[BeltAxis::X, BeltAxis::Y], Some(140.0), true)
            .unwrap();
        assert_eq!(out.len(), 2);
        assert!(out[0].1 >= 140.0 * 0.98 && out[1].1 >= 140.0 * 0.98);
        assert_eq!(bus.scripts[0], "G28 X Y");
        assert_eq!(bus.scripts[1], "G90");
        assert_eq!(bus.scripts[2], "G1 Z10 F600");
        assert_eq!(bus.scripts[3], "G1 X175.0 Y325.0 F6000\nM400");
        assert!(bus.scripts[4].contains("SET_STEPPER_ENABLE STEPPER=stepper_x ENABLE=0"));
        // Verify 0.3s settle pauses occurred after MOTOR_STALL_MODE DATA=2 (4 settle cycles for X+Y)
        let stall_pauses = bus
            .pauses
            .iter()
            .filter(|&&p| (p - 0.3).abs() < 1e-9)
            .count();
        assert_eq!(stall_pauses, 4);
        // Verify final scripts include post-tighten XY disable + MAINTENANCE_DONE
        let n_sc = bus.scripts.len();
        assert!(bus.scripts[n_sc - 2].contains("SET_STEPPER_ENABLE STEPPER=stepper_y ENABLE=0"));
        assert_eq!(bus.scripts[n_sc - 1], "MAINTENANCE_DONE ITEM=belt_tensioning");

        // 2. Verify cmd_belt_tension_move (tighten + loosen clamping place >= 0 without underflow)
        assert!(drv
            .cmd_belt_tension_move(&mut bus, BeltAxis::X, 10, true, false)
            .is_err());
        assert!(drv
            .cmd_belt_tension_move(&mut bus, BeltAxis::X, 2500, true, true)
            .is_err());
        let (moved, upd, msgs) = drv
            .cmd_belt_tension_move(&mut bus, BeltAxis::X, 4, true, true)
            .unwrap();
        assert_eq!(moved, Some(4));
        assert!(msgs[0].contains("moved 4 steps tighter"));
        assert!(upd.place > 100);
        // Loosening by more than current place clamps cleanly to 0
        bus.x.place = 3;
        let (_, upd_zero, _) = drv
            .cmd_belt_tension_move(&mut bus, BeltAxis::X, 10, false, true)
            .unwrap();
        assert_eq!(upd_zero.place, 0);

        // 3. Verify cmd_belt_tension_calibrate (STEP=0 zero place, STEP=1 idle_adc, STEP=2 full_adc)
        bus.y.place = 55;
        let m0 = drv
            .cmd_belt_tension_calibrate(&mut bus, BeltAxis::Y, 0, None, true)
            .unwrap();
        assert!(m0.contains("slider position zeroed"));
        assert_eq!(bus.y.place, 0);

        bus.y.adc = 1412;
        let m1 = drv
            .cmd_belt_tension_calibrate(&mut bus, BeltAxis::Y, 1, Some(140.0), true)
            .unwrap();
        assert!(m1.contains("ADC 1412 recorded for 140 N (point 1"));
        assert_eq!(bus.y.idle_adc, 1412);

        bus.y.adc = 1618;
        let m2 = drv
            .cmd_belt_tension_calibrate(&mut bus, BeltAxis::Y, 2, Some(160.0), true)
            .unwrap();
        assert!(m2.contains("ADC 1618 recorded for 160 N (point 2"));
        assert_eq!(bus.y.full_adc, 1618);

        let status_lines = drv.cmd_belt_tension_status(&mut bus).unwrap();
        assert_eq!(status_lines.len(), 2);
        assert!(status_lines[1].contains("Y belt:"));
    }

    #[test]
    fn smart_prime_zone_planning_gcode_and_2stage_fusion() {
        use k2vision::synth::{render_smart_flow_frame, render_smart_pa_frame};

        let cam_cfg = K2NozzleCamConfig::default();
        let centered_obj = vec![vec![
            [120.0, 120.0],
            [230.0, 120.0],
            [230.0, 230.0],
            [120.0, 230.0],
        ]];

        // 1. Normal centered model on K2 Plus: selects front optical zone (y0 >= 26.5)
        //    so `camera_nozzle_xy` stays well above `bed_min_y = 5.0`, and expands adaptive mesh!
        let plan = plan_smart_prime_zone(
            &centered_obj,
            None,
            (5.0, 5.0),
            (345.0, 345.0),
            (9, 9),
            5.0,
            337.0,
            0.0,
            true,
            Some(&cam_cfg),
        );
        assert!(plan.optical);
        assert!(plan.zone_y0 >= 26.5);
        assert!((plan.zone_x1 - plan.zone_x0 - 50.0).abs() < 1e-6);
        assert!((plan.zone_y1 - plan.zone_y0 - 20.0).abs() < 1e-6);
        assert!(plan.mesh_area_arg.starts_with("MESH_MIN="));
        assert!(plan.mesh_area_arg.contains("PROBE_COUNT="));

        // Verify camera optical reachability over both Zone A and Zone B without clamping
        let mut drv = K2NozzleCamDriver::new(cam_cfg.clone());
        let (_, cam_ay) = drv.camera_nozzle_xy(plan.zone_a_center.0, plan.zone_a_center.1);
        let (_, cam_by) = drv.camera_nozzle_xy(plan.zone_b_center.0, plan.zone_b_center.1);
        assert!(cam_ay > cam_cfg.bed_min_y + 1.0);
        assert!(cam_by > cam_cfg.bed_min_y + 1.0);

        // 2. Full-bed plate gracefully falls back to `optical = false` (Stage 1 + legacy prime line)
        let full_plate = vec![vec![
            [6.0, 6.0],
            [344.0, 6.0],
            [344.0, 336.0],
            [6.0, 336.0],
        ]];
        let full_plan = plan_smart_prime_zone(
            &full_plate,
            None,
            (5.0, 5.0),
            (345.0, 345.0),
            (9, 9),
            5.0,
            337.0,
            0.0,
            true,
            Some(&cam_cfg),
        );
        assert!(!full_plan.optical);
        assert_eq!(full_plan.mesh_area_arg, "ADAPTIVE=1");

        // 3. Base K2 without `[k2_nozzle_cam]` gracefully uses Stage-1 only
        let k2_plan = plan_smart_prime_zone(
            &centered_obj,
            None,
            (5.0, 5.0),
            (255.0, 255.0),
            (7, 7),
            5.0,
            252.0,
            0.0,
            true,
            None,
        );
        assert!(!k2_plan.optical);
        assert_eq!(k2_plan.mesh_area_arg, "ADAPTIVE=1");

        // 4. Verify Zone A & Zone B G-code builders + 2-frame synthetic capture & Stage 1+2 fusion
        let flow_cfg = SmartFlowFrameConfig::for_nozzle_and_prior(0.4, 0.98, 48.5);
        let pa_cfg = SmartPaFrameConfig::for_prior(0.044, 0.72, 2.0, 0.4, Some(21.0), 48.5, false);
        assert!(pa_cfg.pair_k0_high_mid.is_some());
        assert!((pa_cfg.accel_mm_s2 - 2200.0).abs() < 1e-6);
        let gcode_a = build_smart_prime_zone_a_gcode(plan.zone_a_center, &flow_cfg);
        let gcode_b = build_smart_prime_zone_b_gcode(plan.zone_b_center, &pa_cfg, 0.4, 1.00, 0.025);
        assert!(gcode_a.len() > 25);
        assert!(gcode_a.iter().any(|l| l == "G1 E-2.40000 F2400"));
        assert!(gcode_a.iter().any(|l| l == "G1 Z12.000 F3000"));
        assert!(gcode_b
            .iter()
            .any(|l| l.contains("EXPONENT=0.7200") && l.contains("REF_VELOCITY=2.000")));
        let pa_cmd_cnt = gcode_b
            .iter()
            .filter(|l| l.starts_with("SET_PRESSURE_ADVANCE "))
            .count();
        assert_eq!(
            pa_cmd_cnt, 4,
            "4-pair Zone B should emit one PA command per pair (no duplicate stall on pair 0)"
        );
        assert!(gcode_b.iter().any(|l| l == "G1 Z0.208 F900"));
        assert!(gcode_b.iter().any(|l| l == "G1 E2.65000 F1800"));
        assert!(gcode_b.iter().any(|l| l == "G1 E-2.40000 F2400"));
        assert!(gcode_b.iter().any(|l| l == "M106 S255"));
        assert!(gcode_b.iter().any(|l| l == "G4 P500"));
        assert!(gcode_b.iter().any(|l| l == "G1 Z12.000 F3000"));
        assert!(gcode_b.iter().any(|l| l == "M106 S0"));
        let x_l = plan.zone_b_center.0 - 0.5 * pa_cfg.total_len_mm();
        let wipe_line = gcode_b
            .iter()
            .find(|l| l.ends_with("F9000"))
            .expect("expected outward wipe move");
        let wipe_x: f64 = wipe_line
            .split_whitespace()
            .find_map(|tok| tok.strip_prefix('X'))
            .unwrap()
            .parse()
            .unwrap();
        assert!(
            wipe_x < x_l,
            "wipe move {wipe_line:?} must move outward (< x_l={x_l:.3}) away from PA tracks"
        );
        assert!((smart_prime_camera_retract_mm(0.8) - 3.0).abs() < 1e-6);
        assert!((smart_prime_post_camera_prime_mm(0.8, true) - 3.90).abs() < 1e-6);
        assert!((smart_prime_post_camera_prime_mm(0.8, false) - 2.80).abs() < 1e-6);

        // Verify Zone B places `SET_PRESSURE_ADVANCE` BEFORE each inter-pair vertical connector
        // (never right after the connector at Track B's left start!) and verify cached optical
        // M221 + Z_adj carry through `fuse_smart_prime_results` when `stage2_flow` is skipped.
        let mut pa_indices: Vec<usize> = gcode_b
            .iter()
            .enumerate()
            .filter_map(|(idx, l)| l.starts_with("SET_PRESSURE_ADVANCE ").then_some(idx))
            .collect();
        assert_eq!(pa_indices.len(), 4);
        for &pa_i in &pa_indices[1..] {
            let next_line = gcode_b.get(pa_i + 1).expect("expected connector after PA");
            assert!(
                next_line.starts_with(&format!("G1 X{x_l:.3} Y")),
                "inter-pair PA command must precede vertical Y connector at x_l={x_l:.3}, got {next_line:?}"
            );
        }
        pa_indices.clear();
        let cached_prior = SmartPrimePrior {
            material: "PETG".to_string(),
            nozzle_d: 0.4,
            prior_flow_ratio: 0.868,
            prior_pa_k0: 0.088,
            prior_pa_exponent: 1.0,
            prior_pa_ref_vel: 2.0,
            prior_flow_droop: 0.0,
            prior_pa_scale: 1.32,
            cached_m221_pct: 91.4,
            cached_z_adj_mm: 0.035,
        };
        let fused_cached = fuse_smart_prime_results(&cached_prior, None, None, None);
        assert!(
            (fused_cached.active_m221_pct - 91.4).abs() < 0.05,
            "cached optical M221 must carry forward when Stage-2 optical is skipped, got {:.2}",
            fused_cached.active_m221_pct
        );
        assert!(
            (fused_cached.z_adjust_mm - 0.035).abs() < 1e-4,
            "cached optical Z_adj must carry forward when Stage-2 optical is skipped, got {:.4}",
            fused_cached.z_adjust_mm
        );

        struct TwoFrameSynthSource {
            frames: Vec<RgbImage>,
            idx: usize,
        }
        impl NozzleCamFrameSource for TwoFrameSynthSource {
            fn capture_rgb_at(
                &mut self,
                _bed_x: f64,
                _bed_y: f64,
                _z_mm: f64,
                _opts: &CaptureOptions,
                _out_jpeg_path: Option<&Path>,
            ) -> Result<RgbImage, String> {
                let im = self.frames[self.idx].clone();
                self.idx += 1;
                Ok(im)
            }
        }

        let img1 = render_smart_flow_frame(
            1200,
            760,
            &flow_cfg,
            1.02,
            0.020,
            49.0,
            0.6,
            [38.0, 36.0, 34.0],
            [215.0, 212.0, 206.0],
            77,
        );
        let img2 = render_smart_pa_frame(
            1280,
            960,
            &pa_cfg,
            0.047,
            0.68,
            0.00024,
            49.0,
            [38.0, 36.0, 34.0],
            [215.0, 212.0, 206.0],
            88,
        );
        let mut src = TwoFrameSynthSource {
            frames: vec![img1.clone(), img2.clone()],
            idx: 0,
        };
        let tmp_out = std::env::temp_dir().join("k2klippy_smart_prime_test");
        drv.cfg.output_dir = tmp_out.clone();
        drv.cfg.gpio_value_path = tmp_out.join("nonexistent_gpio");
        let mut visited = Vec::new();
        let (f_res, p_res) = drv
            .capture_and_analyze_smart_prime_with_move(
                &mut src,
                plan.zone_a_center,
                plan.zone_b_center,
                &flow_cfg,
                &pa_cfg,
                Some(12.0),
                None,
                true,
                |x, y, z| {
                    visited.push((x, y, z));
                    Ok(())
                },
            )
            .unwrap();
        assert_eq!(visited.len(), 4);
        let clear_x = (plan.zone_a_center.0 - 12.0).max(drv.cfg.bed_min_x);
        let clear_y = (plan.zone_b_center.1 + 10.5).min(drv.cfg.bed_max_y);
        let (cam_ax, cam_ay) = drv.camera_nozzle_xy(plan.zone_a_center.0, plan.zone_a_center.1);
        assert!((visited[0].0 - clear_x).abs() < 1e-6 && (visited[0].1 - clear_y).abs() < 1e-6);
        assert!((visited[1].0 - clear_x).abs() < 1e-6 && (visited[1].1 - cam_ay).abs() < 1e-6);
        assert!((visited[2].0 - cam_ax).abs() < 1e-6 && (visited[2].1 - cam_ay).abs() < 1e-6);
        assert!(f_res.ok);
        assert!(p_res.ok);

        // Also verify decoupled Zone A -> Zone B capture helpers route around clear east/west corridors!
        let mut src_split = TwoFrameSynthSource {
            frames: vec![img1, img2],
            idx: 0,
        };
        let mut split_moves_a = Vec::new();
        let f_split = drv
            .capture_and_analyze_smart_flow_with_move(
                &mut src_split,
                plan.zone_a_center,
                &flow_cfg,
                Some(12.0),
                None,
                true,
                true,
                |x, y, z| {
                    split_moves_a.push((x, y, z));
                    Ok(())
                },
            )
            .unwrap();
        assert!(f_split.ok);
        assert_eq!(split_moves_a.len(), 2);
        assert!(split_moves_a[0].0 > plan.zone_a_center.0 + 10.0);
        assert!((split_moves_a[1].0 - cam_ax).abs() < 1e-6);

        let mut split_moves_b = Vec::new();
        let p_split = drv
            .capture_and_analyze_smart_pa_with_move(
                &mut src_split,
                plan.zone_b_center,
                &pa_cfg,
                Some(12.0),
                None,
                false,
                |x, y, z| {
                    split_moves_b.push((x, y, z));
                    Ok(())
                },
            )
            .unwrap();
        assert!(p_split.ok);
        assert_eq!(split_moves_b.len(), 2);
        assert!(split_moves_b[0].0 < plan.zone_b_center.0 - 0.5 * pa_cfg.total_len_mm());

        let st_plan = build_smart_staircase_plan(120.0, 5.0, 0.4, 0.0);
        assert_eq!(st_plan.segments.len(), 11);
        assert!((st_plan.total_extrude_mm - 125.0).abs() < 1e-6);

        let prior = SmartPrimePrior {
            material: "PLA".into(),
            nozzle_d: 0.4,
            prior_flow_ratio: 0.98,
            prior_pa_k0: 0.040,
            prior_pa_exponent: 0.75,
            prior_pa_ref_vel: 2.0,
            prior_flow_droop: 0.0,
            prior_pa_scale: 1.34,
            cached_m221_pct: 0.0,
            cached_z_adj_mm: 0.0,
        };
        let fused = fuse_smart_prime_results(&prior, None, Some(&f_res), Some(&p_res));
        assert!(fused.optical_used);
        // Active M221 is relative to `prior_flow_ratio = 0.98` (~103-104%), not 102%!
        assert!(
            fused.active_m221_pct >= 101.0 && fused.active_m221_pct <= 107.0,
            "unexpected active_m221_pct={} (f_res={:?})",
            fused.active_m221_pct,
            f_res
        );
        assert!(fused.z_adjust_mm < -0.004 && fused.z_adjust_mm >= -0.035);
        assert!((fused.applied_pa_k0 - 0.047).abs() < 0.008);
        assert!(fused.applied_pa_exponent >= 0.55 && fused.applied_pa_exponent <= 0.85);
        assert!(fused.applied_flow_droop_beta > 0.00010);

        // Uncalibrated fresh spool (`prior_pa_k0 == 0.0`): optical measurement is learned directly
        // with zero EMA drag, while double-failure falls back safely to 0.040 (not 0.008).
        let fresh_prior = SmartPrimePrior {
            material: "PETG".into(),
            nozzle_d: 0.4,
            prior_flow_ratio: 0.95,
            prior_pa_k0: 0.0,
            prior_pa_exponent: 0.0,
            prior_pa_ref_vel: 2.0,
            prior_flow_droop: 0.0,
            prior_pa_scale: 0.0,
            cached_m221_pct: 0.0,
            cached_z_adj_mm: 0.0,
        };
        let fresh_fused = fuse_smart_prime_results(&fresh_prior, None, Some(&f_res), Some(&p_res));
        assert!((fresh_fused.learned_pa_k0 - fresh_fused.applied_pa_k0).abs() < 1e-6);
        let fallback_only = fuse_smart_prime_results(&fresh_prior, None, None, None);
        assert!((fallback_only.applied_pa_k0 - 0.040).abs() < 1e-6);
        assert!((fallback_only.learned_pa_k0 - 0.040).abs() < 1e-6);

        // Stage-1 high-R^2 sanity gate rejects 2.2x optical PA outlier (e.g. dragged strand 0.1253 s).
        let s1_clean = StaircaseRheologyResult {
            ok: true,
            reason: None,
            chute_pa_k0: 0.050,
            pa_exponent: 0.80,
            pa_ref_vel: 2.0,
            tau_high_s: Some(0.050),
            tau_decay_s: Some(0.04),
            ve_slow_smooth_s: Some(0.16),
            ve_slow_weight: 0.194,
            ve_lead_s: 0.0,
            r_squared: 0.993,
            confidence: 0.95,
            drift_rate_counts_per_s: 0.0,
            rest_raw_counts: 0.0,
            force_polarity: 1.0,
            force_k_counts: 1000.0,
            max_clean_flow_mm3_s: 24.0,
            cold_core_knee_mm3_s: None,
            melt_ceiling_mm3_s: None,
            wet_filament_warning: false,
            moisture_pop_count: 0,
            noise_counts: 100.0,
            steps: Vec::new(),
        };
        let mut p_outlier = p_res.clone();
        p_outlier.ok = true;
        p_outlier.confidence = 0.70;
        p_outlier.best_pa_k0 = 0.1253;
        let petg_prior = SmartPrimePrior {
            material: "PETG".into(),
            nozzle_d: 0.4,
            prior_flow_ratio: 0.95,
            prior_pa_k0: 0.0,
            prior_pa_exponent: 0.0,
            prior_pa_ref_vel: 2.0,
            prior_flow_droop: 0.0,
            prior_pa_scale: 1.0,
            cached_m221_pct: 0.0,
            cached_z_adj_mm: 0.0,
        };
        let gated = fuse_smart_prime_results(&petg_prior, Some(&s1_clean), Some(&f_res), Some(&p_outlier));
        assert!(!gated.stage2_pa_ok, "2.5x optical PA outlier must be rejected");
        assert!(
            (gated.applied_pa_k0 - 0.050).abs() < 1e-4,
            "expected fallback to Stage-1 s1_bed_k0=0.050, got {}",
            gated.applied_pa_k0
        );
        // Clean bracketed high-confidence (0.88) fresh PETG optical solve at 1.65x Stage-1 chute
        // prior (`0.0825 s` vs `0.050 s`) MUST be accepted so the slot learns its true `pa_scale`!
        let mut p_fresh_petg = p_res.clone();
        p_fresh_petg.ok = true;
        p_fresh_petg.confidence = 0.88;
        p_fresh_petg.best_pa_k0 = 0.0825;
        let accepted =
            fuse_smart_prime_results(&petg_prior, Some(&s1_clean), Some(&f_res), Some(&p_fresh_petg));
        assert!(
            accepted.stage2_pa_ok,
            "high-confidence bracketed 1.65x fresh PETG optical PA should be accepted"
        );
        assert!((accepted.applied_pa_k0 - 0.0825).abs() < 1e-4);
        assert!(accepted.learned_pa_scale > 1.25);

        // Run-4 high-VE PETG regression (`tau_rise=0.0312s << tau_decay=0.053s, ve_w=0.342, ve_st=0.16s`):
        // Stage-1 PA seed MUST use total Maxwell capacitance (~0.060s * 1.32 -> ~0.079s, NOT 0.035s!),
        // and VE transient center lag MUST be subtracted from optical `flow_droop_beta`!
        let s1_run4 = StaircaseRheologyResult {
            chute_pa_k0: 0.0312,
            tau_decay_s: Some(0.053),
            ve_slow_smooth_s: Some(0.16),
            ve_slow_weight: 0.342,
            ve_lead_s: 0.0065,
            pa_exponent: 1.0,
            r_squared: 0.988,
            ..s1_clean.clone()
        };
        let r4_seed = fuse_smart_prime_results(&fresh_prior, Some(&s1_run4), None, None);
        assert!(
            r4_seed.applied_pa_k0 >= 0.075 && r4_seed.applied_pa_k0 <= 0.084,
            "expected Maxwell viscoelastic PA seed ~0.079s on Run-4 PETG, got {}",
            r4_seed.applied_pa_k0
        );
        let mut p_ve_droop = p_res.clone();
        p_ve_droop.ok = true;
        p_ve_droop.confidence = 0.88;
        p_ve_droop.best_pa_k0 = 0.082;
        p_ve_droop.flow_droop_beta = 0.00024;
        let ve_fused =
            fuse_smart_prime_results(&fresh_prior, Some(&s1_run4), Some(&f_res), Some(&p_ve_droop));
        assert!(
            ve_fused.applied_flow_droop_beta < 0.00005,
            "VE transient center lag (~0.00026) should cancel fake flow_droop_beta, got {}",
            ve_fused.applied_flow_droop_beta
        );
        let _ = fs::remove_dir_all(&tmp_out);
    }

    #[test]
    fn extrusion_health_distinguishes_partial_clog_upstream_tangle_and_filament_slip() {
        let mut mon = ExtrusionHealthMonitor::new(ExtrusionHealthConfig::default());
        let s1 = StaircaseRheologyResult {
            ok: true,
            reason: None,
            pa_exponent: 0.65,
            pa_ref_vel: 2.0,
            chute_pa_k0: 0.038,
            tau_high_s: Some(0.025),
            tau_decay_s: Some(0.041),
            ve_slow_smooth_s: None,
            ve_slow_weight: 0.0,
            ve_lead_s: 0.0,
            melt_ceiling_mm3_s: None,
            cold_core_knee_mm3_s: Some(24.0),
            max_clean_flow_mm3_s: 36.0,
            r_squared: 0.98,
            confidence: 0.96,
            drift_rate_counts_per_s: 12.0,
            rest_raw_counts: -1_630_000.0,
            force_polarity: -1.0,
            force_k_counts: 2500.0,
            noise_counts: 180.0,
            moisture_pop_count: 0,
            wet_filament_warning: false,
            steps: Vec::new(),
        };
        // Seed HX711 + FOC baseline: rest iq = 0.08 A, at Q = 16 mm^3/s (16^0.65 = 6.063) iq = 0.38 A -> K_iq ~ 0.0495
        mon.seed_from_stage1(&s1, Some((0.08, 16.0, 0.38)));
        mon.on_print_state(true);

        // 1. Zero-flow travel window tracks thermal rest drift (-1_630_000 -> -1_632_000)
        assert_eq!(
            mon.evaluate_observation(10.0, 0.0, 0.0, Some(-1_632_000.0), Some(0.08)),
            ExtrusionHealthDecision::Healthy
        );
        let rest_now = mon.rest_raw_counts.unwrap();
        assert!(rest_now < -1_630_000.0 && rest_now > -1_632_000.0);

        // Nominal at Q = 16 mm^3/s: F_hat = 2500 * 16^0.65 = 15,157 counts, net_iq_hat = 0.30 A (total 0.38 A)
        let f_nom = 2500.0 * 16.0_f64.powf(0.65);
        assert_eq!(
            mon.evaluate_observation(12.0, 16.0, 16.0, Some(rest_now - f_nom), Some(0.38)),
            ExtrusionHealthDecision::Healthy
        );

        // 2. Partial clog: 2nd elevated-force poll triggers closed-loop SET_MAX_FLOW auto-derate rescue;
        //    3rd severe-force poll (2.6x) pauses print with PartialClog attribution!
        let _ = mon.evaluate_observation(14.0, 16.0, 16.0, Some(rest_now - 1.85 * f_nom), Some(0.62));
        let d2 = mon.evaluate_observation(16.0, 16.0, 16.0, Some(rest_now - 1.90 * f_nom), Some(0.64));
        assert!(
            matches!(d2, ExtrusionHealthDecision::DerateMaxFlow { new_max_flow_mm3_s, .. } if (new_max_flow_mm3_s - 12.0).abs() < 0.1),
            "expected auto-derate on 2nd clog poll, got {d2:?}"
        );
        let d3 = mon.evaluate_observation(18.0, 16.0, 16.0, Some(rest_now - 2.60 * f_nom), Some(0.82));
        assert!(
            matches!(d3, ExtrusionHealthDecision::PausePrint { fault: ExtrusionFaultKind::PartialClog, .. }),
            "expected PartialClog pause on 3rd severe poll, got {d3:?}"
        );

        // 3. New print: Upstream spool tangle (high FOC iq = 0.78 A, normal/low nozzle force = 0.70x)
        mon.on_print_state(false);
        mon.on_print_state(true);
        for t in [20.0, 22.0] {
            assert_eq!(
                mon.evaluate_observation(t, 16.0, 16.0, Some(rest_now - 0.70 * f_nom), Some(0.78)),
                ExtrusionHealthDecision::Healthy
            );
        }
        let dtangle =
            mon.evaluate_observation(24.0, 16.0, 16.0, Some(rest_now - 0.68 * f_nom), Some(0.80));
        assert!(
            matches!(dtangle, ExtrusionHealthDecision::PausePrint { fault: ExtrusionFaultKind::UpstreamTangle, .. }),
            "expected UpstreamTangle pause, got {dtangle:?}"
        );

        // 4. New print: Filament slip / air-printing (commanded Q = 16 mm^3/s, both force 0.12x & net iq 0.10x collapsed)
        mon.on_print_state(false);
        mon.on_print_state(true);
        for t in [30.0, 32.0] {
            assert_eq!(
                mon.evaluate_observation(t, 16.0, 16.0, Some(rest_now - 0.12 * f_nom), Some(0.10)),
                ExtrusionHealthDecision::Healthy
            );
        }
        let dslip =
            mon.evaluate_observation(34.0, 16.0, 16.0, Some(rest_now - 0.10 * f_nom), Some(0.09));
        assert!(
            matches!(dslip, ExtrusionHealthDecision::PausePrint { fault: ExtrusionFaultKind::FilamentSlip, .. }),
            "expected FilamentSlip pause, got {dslip:?}"
        );
    }

    #[test]
    fn extrusion_health_ignores_flow_ramps_healthy_pa_cornering_and_single_polarity_spikes() {
        let mut mon = ExtrusionHealthMonitor::new(ExtrusionHealthConfig::default());
        mon.rest_raw_counts = Some(-3_157_000.0);
        mon.on_print_state(true);

        // Single upward bed-squish spike (+21,000 counts) on an unseeded monitor must NOT invert polarity (-1.0)
        assert_eq!(
            mon.evaluate_observation(1.0, 5.6, 5.6, Some(-3_136_000.0), Some(-0.37)),
            ExtrusionHealthDecision::Healthy
        );
        assert_eq!(mon.force_polarity, -1.0);

        // Seed realistic K2 Plus 0.8mm PLA baseline (`force_k = 1280`, `iq_rest = 0.044`, `iq_k = 0.016`)
        mon.force_k_counts = 1280.0;
        mon.pa_exponent = 0.78;
        mon.iq_rest_a = 0.044;
        mon.iq_k_a = 0.016;

        let q = 5.61_f64;
        let f_exp = 1280.0 * q.powf(0.78);

        // Flow ramp after travel/deretraction (`prev_flow = 0.0 -> flow = 5.61`) with PA spike `iq = -0.55 A`
        for t in [10.0, 12.0, 14.0, 16.0] {
            assert_eq!(
                mon.evaluate_observation(t, q, 0.0, Some(-3_157_000.0), Some(-0.55)),
                ExtrusionHealthDecision::Healthy
            );
        }
        assert_eq!(mon.tangle_streak, 0);

        // Steady-flow curved Benchy hull (`iq = -0.37 A`, healthy nozzle melt force `0.95 * f_exp`)
        for t in [20.0, 22.0, 24.0, 26.0] {
            assert_eq!(
                mon.evaluate_observation(t, q, q, Some(-3_157_000.0 - 0.95 * f_exp), Some(-0.37)),
                ExtrusionHealthDecision::Healthy
            );
        }
        assert_eq!(mon.tangle_streak, 0);
        assert!(!mon.tripped_this_print);
    }

    #[test]
    fn extrusion_health_adapts_stage1_chute_force_to_in_print_layer_squeeze_without_false_clog() {
        let mut mon = ExtrusionHealthMonitor::new(ExtrusionHealthConfig::default());
        let s1 = StaircaseRheologyResult {
            ok: true,
            reason: None,
            pa_exponent: 0.78,
            pa_ref_vel: 1.996,
            chute_pa_k0: 0.0808,
            tau_high_s: Some(0.032),
            tau_decay_s: Some(0.086),
            ve_slow_smooth_s: None,
            ve_slow_weight: 0.0,
            ve_lead_s: 0.0,
            melt_ceiling_mm3_s: None,
            cold_core_knee_mm3_s: Some(19.7),
            max_clean_flow_mm3_s: 36.0,
            r_squared: 0.99,
            confidence: 0.99,
            drift_rate_counts_per_s: 20.0,
            rest_raw_counts: -3_170_618.0,
            force_polarity: -1.0,
            force_k_counts: 1_280.0, // Free-air chute K (`P_exit = 0`)
            noise_counts: 200.0,
            moisture_pop_count: 0,
            wet_filament_warning: false,
            steps: Vec::new(),
        };
        mon.seed_from_stage1(&s1, Some((0.044, 19.2, -0.36)));
        mon.on_print_state(true);

        // In-print 0.32mm / 0.8mm nozzle layer squeeze-film force is ~13,500 * Q^0.78 while
        // healthy extruder FOC current on solid bottom layers can reach ~0.68 A (< 0.90 A).
        let q = 8.2_f64;
        let k_layer = 13_500.0_f64;
        let f_layer = k_layer * q.powf(0.78);
        for t in [10.0, 12.0, 14.0, 16.0, 18.0, 20.0] {
            let dec = mon.evaluate_observation(
                t,
                q,
                q,
                Some(-3_170_618.0 - f_layer),
                Some(-0.68),
            );
            assert_eq!(dec, ExtrusionHealthDecision::Healthy, "unexpected trip at t={t}: {dec:?}");
        }
        assert_eq!(mon.clog_streak, 0);
        assert!(!mon.derated_this_print);
        assert!((mon.force_k_counts - k_layer).abs() / k_layer < 0.12);

        // Once adapted, a genuine in-print partial clog (`2.0x` layer baseline + elevated `iq = 0.95 A`) still auto-derates!
        let _ = mon.evaluate_observation(22.0, q, q, Some(-3_170_618.0 - 2.0 * f_layer), Some(-0.95));
        let d_clog =
            mon.evaluate_observation(24.0, q, q, Some(-3_170_618.0 - 2.0 * f_layer), Some(-0.98));
        assert!(
            matches!(d_clog, ExtrusionHealthDecision::DerateMaxFlow { .. }),
            "expected DerateMaxFlow on genuine in-print clog after layer-squeeze adaptation, got {d_clog:?}"
        );

        // Conversely, if a genuine clog (`|iq| = 0.96 A >= 0.90 A`) hits during the initial
        // squeeze-adapt window itself, `motor_ok` stays false so it refuses to adapt away the clog.
        let mut mon_clog = ExtrusionHealthMonitor::new(ExtrusionHealthConfig::default());
        mon_clog.seed_from_stage1(&s1, Some((0.044, 19.2, -0.36)));
        mon_clog.on_print_state(true);
        let _ = mon_clog.evaluate_observation(
            10.0,
            q,
            q,
            Some(-3_170_618.0 - f_layer),
            Some(-0.96),
        );
        let d_early = mon_clog.evaluate_observation(
            12.0,
            q,
            q,
            Some(-3_170_618.0 - f_layer),
            Some(-0.98),
        );
        assert!(
            matches!(d_early, ExtrusionHealthDecision::DerateMaxFlow { .. }),
            "expected high-current (>=0.90A) clog during squeeze-adapt window to derate, got {d_early:?}"
        );
    }

    #[test]
    fn extrusion_health_high_flow_startup_burst_does_not_lock_out_layer_squeeze_adapt() {
        // Reproduces live `cover_PETG_37m52s.gcode` pause:
        // Stage-1 chute free-air baseline (`force_k = 40,754`, `n = 0.745`), followed by uncapped
        // `Q = 18.0 mm^3/s` solid infill (`|iq| = 0.94..1.00 A`) triggering `DerateMaxFlow`, then
        // normal on-bed PETG printing (`Q = 7.6 mm^3/s`, `nf = 442k = 2.39x` open-air, `|iq| = 0.72 A`).
        let mut mon = ExtrusionHealthMonitor::new(ExtrusionHealthConfig::default());
        let s1 = StaircaseRheologyResult {
            ok: true,
            reason: None,
            pa_exponent: 0.745,
            pa_ref_vel: 2.0,
            chute_pa_k0: 0.046,
            tau_high_s: Some(0.045),
            tau_decay_s: Some(0.046),
            ve_slow_smooth_s: None,
            ve_slow_weight: 0.15,
            ve_lead_s: 0.0,
            melt_ceiling_mm3_s: None,
            cold_core_knee_mm3_s: None,
            max_clean_flow_mm3_s: 24.0,
            r_squared: 0.96,
            confidence: 0.96,
            drift_rate_counts_per_s: 10.0,
            rest_raw_counts: -2_714_000.0,
            force_polarity: -1.0,
            force_k_counts: 40_754.0,
            noise_counts: 350.0,
            moisture_pop_count: 0,
            wet_filament_warning: false,
            steps: Vec::new(),
        };
        mon.seed_from_stage1(&s1, Some((0.044, 24.0, -0.58)));
        mon.on_print_state(true);

        // 1. Initial `Q = 18.0 mm^3/s` cold-core burst (`nf = 750k`, `iq = -0.94 A` then `-1.00 A`):
        //    must trigger `DerateMaxFlow` WITHOUT burning `layer_squeeze_adapt_remaining`!
        let d1 = mon.evaluate_observation(10.0, 18.0, 18.0, Some(-2_714_000.0 - 750_000.0), Some(-0.94));
        assert_eq!(d1, ExtrusionHealthDecision::Healthy);
        let d2 = mon.evaluate_observation(12.0, 18.0, 18.0, Some(-2_714_000.0 - 760_000.0), Some(-1.00));
        assert!(
            matches!(d2, ExtrusionHealthDecision::DerateMaxFlow { .. }),
            "expected DerateMaxFlow on 18 mm^3/s cold-core burst, got {d2:?}"
        );
        assert!(
            mon.layer_squeeze_adapt_remaining > 0,
            "high-flow cold-core burst must NOT exhaust layer_squeeze_adapt_remaining"
        );

        // 2. Subsequent normal-flow on-bed PETG printing (`Q = 9.7` outer wall, then `Q = 7.6`
        //    solid top surface at `442k = 2.39x` free-air chute, `|iq| = 0.72 A`): must adapt
        //    boundedly (`<= 2.15x open_k`) and stay `Healthy` with zero false `PausePrint`!
        assert_eq!(
            mon.evaluate_observation(20.0, 9.71, 9.71, Some(-2_714_000.0 - 225_000.0), Some(-0.35)),
            ExtrusionHealthDecision::Healthy
        );
        for t in [22.0, 24.0, 26.0, 28.0] {
            let dec = mon.evaluate_observation(
                t,
                7.6,
                7.6,
                Some(-2_714_000.0 - 442_000.0),
                Some(-0.72),
            );
            assert_eq!(dec, ExtrusionHealthDecision::Healthy, "false pause on healthy PETG bed squeeze at t={t}: {dec:?}");
        }
        assert!(mon.layer_squeeze_adapted);
        assert!(mon.force_k_counts <= 2.16 * 40_754.0);
        assert!(!mon.tripped_this_print);

        // 3. Genuine mid-print clog AFTER post-derate adaptation (`2.4x` adapted force, `1.10 A`)
        //    must STILL pause the print immediately on streak!
        let adapted_ef = mon.force_k_counts * 8.0_f64.powf(0.745);
        let mut paused = false;
        for t in [40.0, 42.0, 44.0] {
            let dec = mon.evaluate_observation(
                t,
                8.0,
                8.0,
                Some(-2_714_000.0 - 2.4 * adapted_ef),
                Some(-1.10),
            );
            if matches!(dec, ExtrusionHealthDecision::PausePrint { fault: ExtrusionFaultKind::PartialClog, .. }) {
                paused = true;
                break;
            }
        }
        assert!(paused, "genuine mid-print clog after post-derate adaptation must still PausePrint");

        // 4. Genuine Layer-1 severe clog right after a high-flow burst (`3.2x` open-air, `1.05 A`)
        //    must NEVER be adapted away (`nf > 2.55x open_ef` and `|iq| >= 0.86 A`) -> PausePrint!
        let mut mon_sev = ExtrusionHealthMonitor::new(ExtrusionHealthConfig::default());
        mon_sev.seed_from_stage1(&s1, Some((0.044, 24.0, -0.58)));
        mon_sev.on_print_state(true);
        let _ = mon_sev.evaluate_observation(10.0, 18.0, 18.0, Some(-2_714_000.0 - 750_000.0), Some(-0.94));
        let _ = mon_sev.evaluate_observation(12.0, 18.0, 18.0, Some(-2_714_000.0 - 760_000.0), Some(-1.00));
        let open_ef_8 = 40_754.0 * 8.0_f64.powf(0.745);
        let mut sev_paused = false;
        for t in [20.0, 22.0, 24.0] {
            let dec = mon_sev.evaluate_observation(
                t,
                8.0,
                8.0,
                Some(-2_714_000.0 - 3.2 * open_ef_8),
                Some(-1.05),
            );
            if matches!(dec, ExtrusionHealthDecision::PausePrint { fault: ExtrusionFaultKind::PartialClog, .. }) {
                sev_paused = true;
                break;
            }
        }
        assert!(sev_paused, "severe Layer-1 clog (3.2x / 1.05A) after derate must PausePrint");
    }

    #[test]
    fn extrusion_health_rescales_iq_at_stage1_qref_adapts_layer_iq_and_tracks_travel_tare_drift() {
        let mut mon = ExtrusionHealthMonitor::new(ExtrusionHealthConfig::default());
        let s1 = StaircaseRheologyResult {
            ok: true,
            reason: None,
            pa_exponent: 1.0,
            pa_ref_vel: 2.0,
            chute_pa_k0: 0.039,
            tau_high_s: Some(0.025),
            tau_decay_s: Some(0.058),
            ve_slow_smooth_s: Some(0.16),
            ve_slow_weight: 0.311,
            ve_lead_s: 0.0056,
            melt_ceiling_mm3_s: None,
            cold_core_knee_mm3_s: Some(25.4),
            max_clean_flow_mm3_s: 36.0,
            r_squared: 0.96,
            confidence: 0.96,
            drift_rate_counts_per_s: 15.0,
            rest_raw_counts: -3_130_521.5,
            force_polarity: 1.0,
            force_k_counts: 3_000.0,
            noise_counts: 200.0,
            moisture_pop_count: 0,
            wet_filament_warning: false,
            steps: Vec::new(),
        };
        // Stage 1 samples open-air `iq = -0.52 A` at `q_high = 36 mm^3/s` with `n = 1.0`,
        // then cached optical profile switches `pa_exponent` to `0.688`.
        mon.seed_from_stage1(&s1, Some((0.01, 36.0, -0.52)));
        assert!((mon.iq_seed_q_ref - 36.0).abs() < 1e-6);
        let expected_iq_at_36_before = mon.iq_k_a * 36.0_f64.powf(1.0);
        mon.sync_active_pa_exponent(0.688);
        let expected_iq_at_36_after = mon.iq_k_a * 36.0_f64.powf(0.688);
        assert!(
            (expected_iq_at_36_after - expected_iq_at_36_before).abs() < 1e-3,
            "iq scale at q_high=36 must be preserved across n=1.0->0.688: before={expected_iq_at_36_before} after={expected_iq_at_36_after}"
        );

        mon.on_print_state(true);
        let rest0 = -3_130_521.5_f64;

        // Layer 3-5 steady samples adapt BOTH `force_k_counts` and `iq_k_a` cleanly across 4 polls
        let startup = [
            (10.0, 5.72, 72_481.5, -0.386),
            (12.0, 18.37, 153_306.5, -0.437),
            (14.0, 17.40, 174_037.5, -0.485),
            (16.0, 17.36, 168_388.5, -0.528),
        ];
        for (t, q, f, iq) in startup {
            let dec = mon.evaluate_observation(t, q, q, Some(rest0 + f), Some(iq));
            assert_eq!(dec, ExtrusionHealthDecision::Healthy);
        }
        assert!(mon.layer_squeeze_adapted);
        assert!(
            (mon.iq_k_a - 0.073).abs() < 0.015,
            "expected layer-adapted iq_k_a ~ 0.073, got {}",
            mon.iq_k_a
        );

        // Short <300ms travels (`flow=0`, `prev_flow=16`) during fast printing:
        // 1. Residual positive melt pressure (`+82,000 cts`) MUST NOT pull `rest_raw_counts` upward!
        let rest_before_res = mon.rest_raw_counts.unwrap();
        assert_eq!(
            mon.evaluate_observation(20.0, 0.0, 16.0, Some(rest_before_res + 82_000.0), Some(0.04)),
            ExtrusionHealthDecision::Healthy
        );
        assert!((mon.rest_raw_counts.unwrap() - rest_before_res).abs() < 1e-6);

        // 2. Active retraction tug (`|iq| = 0.55 A >= 0.35 A`) MUST NOT pull `rest_raw_counts`!
        assert_eq!(
            mon.evaluate_observation(22.0, 0.0, 16.0, Some(rest_before_res - 35_000.0), Some(-0.55)),
            ExtrusionHealthDecision::Healthy
        );
        assert!((mon.rest_raw_counts.unwrap() - rest_before_res).abs() < 1e-6);

        // 3. Quiescent short travels (`|iq| < 0.35 A`, thermal drift `-36,000 cts`) DO track rest drift
        //    and also feed `build_model_report` `zero_flow_rows` / `tare_drift_counts`!
        for (idx, (t, raw_drifted, tc)) in [
            (24.0, rest0 - 15_000.0, 24.0),
            (26.0, rest0 - 26_000.0, 26.0),
            (28.0, rest0 - 34_000.0, 27.5),
            (30.0, rest0 - 36_000.0, 28.0),
            (32.0, rest0 - 36_000.0, 28.2),
        ]
        .into_iter()
        .enumerate()
        {
            assert_eq!(
                mon.evaluate_observation(t, 0.0, 16.0, Some(raw_drifted), Some(-0.02)),
                ExtrusionHealthDecision::Healthy
            );
            let ctx = PrintTelemetryContext {
                x_mm: 175.0,
                y_mm: 175.0,
                z_mm: 5.0 + (idx as f64) * 3.0,
                layer: Some(20 + (idx as u32) * 8),
                nozzle_temp_c: 220.0,
                nozzle_target_c: 220.0,
                chamber_temp_c: Some(tc),
                part_fan_speed: 1.0,
                ..PrintTelemetryContext::default()
            };
            mon.record_print_telemetry(t, 0.0, 16.0, Some(raw_drifted), Some(-0.02), &ctx);
        }
        let rest_tracked = mon.rest_raw_counts.unwrap();
        assert!(
            rest_tracked < rest0 - 22_000.0 && rest_tracked > rest0 - 37_000.0,
            "expected short-travel thermal drift tracking, got rest={rest_tracked} (rest0={rest0})"
        );
        let rep = mon.build_model_report("run3_benchy.gcode", None, None);
        assert_eq!(rep.zero_flow_rows, 5);
        assert!(rep.tare_drift_counts.is_some());

        // 4. Healthy Layer-61 extrusion under `-36,000 cts` thermal drift stays Healthy (no false tangle!)
        for t in [40.0, 42.0, 44.0, 46.0] {
            let dec = mon.evaluate_observation(
                t,
                13.9,
                13.9,
                Some((rest0 - 36_000.0) + 124_000.0),
                Some(-0.55),
            );
            assert_eq!(dec, ExtrusionHealthDecision::Healthy, "false pause at t={t}");
        }
        assert_eq!(mon.tangle_streak, 0);

        // 5. Genuine upstream spool tangle (`iq = -1.05 A`, collapsed melt force `0.60x`) still pauses!
        let f_exp = mon.force_k_counts * 13.9_f64.powf(0.688);
        for t in [50.0, 52.0] {
            let _ = mon.evaluate_observation(
                t,
                13.9,
                13.9,
                Some(rest_tracked + 0.60 * f_exp),
                Some(-1.05),
            );
        }
        let dtangle = mon.evaluate_observation(
            54.0,
            13.9,
            13.9,
            Some(rest_tracked + 0.58 * f_exp),
            Some(-1.08),
        );
        assert!(
            matches!(
                dtangle,
                ExtrusionHealthDecision::PausePrint {
                    fault: ExtrusionFaultKind::UpstreamTangle,
                    ..
                }
            ),
            "expected genuine upstream tangle pause, got {dtangle:?}"
        );
    }

    #[test]
    fn extrusion_health_live_petg_08mm_layer4_trace_does_not_false_pause() {
        // Exact replay of the live 0.8 mm White PETG Layer 2-4 print trace that previously
        // fell into the 1.70..2.20x squeeze-adapt dead zone on a 1.335x decel transient and
        // false-paused at iq = -0.41 A.
        let mut mon = ExtrusionHealthMonitor::new(ExtrusionHealthConfig::default());
        let s1 = StaircaseRheologyResult {
            ok: true,
            reason: None,
            pa_exponent: 1.0,
            pa_ref_vel: 1.996,
            chute_pa_k0: 0.0141,
            tau_high_s: Some(0.014),
            tau_decay_s: Some(0.0113),
            ve_slow_smooth_s: Some(0.16),
            ve_slow_weight: 0.113,
            ve_lead_s: 0.0,
            melt_ceiling_mm3_s: None,
            cold_core_knee_mm3_s: Some(26.74),
            max_clean_flow_mm3_s: 36.0,
            r_squared: 0.99,
            confidence: 0.99,
            drift_rate_counts_per_s: 12.0,
            rest_raw_counts: -3_172_688.0,
            force_polarity: 1.0,
            force_k_counts: 3_057.0,
            noise_counts: 200.0,
            moisture_pop_count: 0,
            wet_filament_warning: false,
            steps: Vec::new(),
        };
        mon.seed_from_stage1(&s1, Some((0.014, 20.0, -0.324)));
        mon.on_print_state(true);

        let live_rows = [
            (1214.82, 21.733, 4.259, -3_027_665.0, -0.4713),
            (1231.69, 18.804, 0.753, -3_045_752.0, -0.3604),
            (1233.99, 10.922, 17.755, -3_121_734.0, -0.5525),
            (1236.33, 14.128, 18.858, -3_085_887.0, -0.3333),
            (1238.66, 16.682, 18.121, -3_047_475.0, -0.4042),
            (1241.05, 12.238, 12.254, -3_038_411.0, -0.4090),
        ];
        for (pt, q, pq, raw, iq) in live_rows {
            let dec = mon.evaluate_observation(pt, q, pq, Some(raw), Some(iq));
            assert_eq!(
                dec,
                ExtrusionHealthDecision::Healthy,
                "live healthy PETG trace must not derate or pause at pt={pt}: {dec:?}"
            );
        }
        assert!(mon.layer_squeeze_adapted);
        assert_eq!(mon.clog_streak, 0);
        assert!(!mon.derated_this_print);
        assert!(!mon.tripped_this_print);

        // Even if sample #1 hits dead-center of the old 1.70..2.20x dead zone (2.01x, steady Q)
        // with low healthy torque (-0.33 A), it must adapt cleanly instead of locking out adaptation.
        let mut mon_dz = ExtrusionHealthMonitor::new(ExtrusionHealthConfig::default());
        mon_dz.seed_from_stage1(&s1, Some((0.014, 20.0, -0.324)));
        mon_dz.on_print_state(true);
        let rest = -3_172_688.0;
        assert_eq!(
            mon_dz.evaluate_observation(10.0, 14.13, 14.13, Some(rest + 86_801.0), Some(-0.333)),
            ExtrusionHealthDecision::Healthy
        );
        assert!(mon_dz.layer_squeeze_adapted);
        assert_eq!(mon_dz.clog_streak, 0);
        assert_eq!(
            mon_dz.evaluate_observation(12.0, 16.68, 16.68, Some(rest + 125_213.0), Some(-0.404)),
            ExtrusionHealthDecision::Healthy
        );
        assert_eq!(mon_dz.clog_streak, 0);

        // Post-adaptation low-torque fan/tare spike (`|iq| = 0.41 A < 0.58 A`, `rf = 3.0x`) warns
        // without false-pausing, whereas a genuine high-torque clog (`|iq| = 0.72 A`) pauses cleanly.
        mon_dz.layer_squeeze_adapt_remaining = 0;
        let f_adapt = mon_dz.force_k_counts * 12.24;
        let _ = mon_dz.evaluate_observation(20.0, 12.24, 12.24, Some(rest + 3.0 * f_adapt), Some(-0.41));
        let _ = mon_dz.evaluate_observation(22.0, 12.24, 12.24, Some(rest + 3.0 * f_adapt), Some(-0.41));
        let d_low_iq =
            mon_dz.evaluate_observation(24.0, 12.24, 12.24, Some(rest + 3.0 * f_adapt), Some(-0.41));
        assert!(
            matches!(d_low_iq, ExtrusionHealthDecision::Warning(_)),
            "low-torque 0.41A force spike must warn instead of pausing: {d_low_iq:?}"
        );
        assert!(!mon_dz.tripped_this_print);

        let d_real_jam =
            mon_dz.evaluate_observation(26.0, 12.24, 12.24, Some(rest + 3.0 * f_adapt), Some(-0.72));
        assert!(
            matches!(
                d_real_jam,
                ExtrusionHealthDecision::PausePrint {
                    fault: ExtrusionFaultKind::PartialClog,
                    ..
                }
            ),
            "genuine high-torque 0.72A clog must pause: {d_real_jam:?}"
        );
    }

    #[test]
    fn extrusion_health_layer148_bed_squeeze_healthy_force_does_not_false_pause() {
        // Reproduces the exact L148 false-positive pause on the 3DBenchy PETG print:
        // Stage-1 chute K ~ 18,000 at n=1.0 -> startup bed-squeeze adapts force_k_counts to ~40,508
        // -> linear extrapolation at Q=10.03 predicts 406,115 counts, so healthy F=83,857 (rf=0.206)
        // with low iq=0.033 A MUST NOT trip FilamentSlip; only true collapse (F=1,500) trips!
        let mut mon = ExtrusionHealthMonitor::new(ExtrusionHealthConfig::default());
        let s1 = StaircaseRheologyResult {
            ok: true,
            reason: None,
            pa_exponent: 1.0,
            pa_ref_vel: 1.996,
            chute_pa_k0: 0.0568,
            tau_high_s: Some(0.05),
            tau_decay_s: Some(0.0455),
            ve_slow_smooth_s: Some(0.16),
            ve_slow_weight: 0.182,
            ve_lead_s: 0.0,
            melt_ceiling_mm3_s: None,
            cold_core_knee_mm3_s: Some(23.4),
            max_clean_flow_mm3_s: 24.0,
            r_squared: 0.971,
            confidence: 0.95,
            drift_rate_counts_per_s: 0.0,
            rest_raw_counts: -2_753_695.0,
            force_polarity: 1.0,
            force_k_counts: 18_000.0,
            noise_counts: 200.0,
            moisture_pop_count: 0,
            wet_filament_warning: false,
            steps: Vec::new(),
        };
        mon.seed_from_stage1(&s1, Some((0.10, 12.0, -0.50)));
        mon.on_print_state(true);
        mon.force_k_counts = 40_507.68;
        mon.iq_k_a = 0.1075;
        mon.layer_squeeze_adapt_remaining = 0;
        let rest = -2_753_695.0;

        for t in [6915.0, 6917.5, 6919.5, 6921.5] {
            let dec = mon.evaluate_observation(t, 10.03, 10.03, Some(rest + 83_857.0), Some(0.033));
            assert_eq!(
                dec,
                ExtrusionHealthDecision::Healthy,
                "healthy melt force F=83,857 must not false-pause on bed-squeeze extrapolation: {dec:?}"
            );
        }

        // True air-print / filament grind: F=1,500 counts (~7.5x noise, well below open-air floor)
        let _ = mon.evaluate_observation(6930.0, 10.03, 10.03, Some(rest + 1_500.0), Some(0.033));
        let _ = mon.evaluate_observation(6932.0, 10.03, 10.03, Some(rest + 1_500.0), Some(0.033));
        let d_air = mon.evaluate_observation(6934.0, 10.03, 10.03, Some(rest + 1_500.0), Some(0.033));
        assert!(
            matches!(
                d_air,
                ExtrusionHealthDecision::PausePrint {
                    fault: ExtrusionFaultKind::FilamentSlip,
                    ..
                }
            ),
            "true collapsed melt force F=1,500 must still pause with FilamentSlip: {d_air:?}"
        );
    }

    #[test]
    fn mechanical_health_evaluates_belt_skew_foc_friction_damped_shaper_and_freshness() {
        let dir = temp_test_dir("mech_health");
        let store = dir.join("hark_mech_health.json");
        let mut mon = MechanicalHealthMonitor::new(MechanicalHealthConfig::default(), Some(store.clone()));
        assert!(!mon.is_fresh(1_700_000_000.0, 12.0));

        // Healthy belts (141 N / 138 N), balanced FOC cruise friction (0.42 A / 0.45 A),
        // X shaper drifted +3.0 Hz (50.8 -> 53.8 Hz -> 50% EMA = 52.3 Hz), Y unchanged (23.6 -> 24.0 Hz < 1.5 Hz)
        let rep = mon.evaluate_and_record(
            1_700_000_000.0,
            Some(141.0),
            Some(138.0),
            140.0,
            0.15,
            Some(0.42),
            Some(-0.45),
            ("mzv", 50.8),
            ("mzv", 23.6),
            Some(("mzv", 53.8)),
            Some(("mzv", 24.0)),
            true,
        );
        assert!(rep.ok, "expected healthy report: {:?}", rep.warnings);
        assert_eq!(rep.belt_delta_n, Some(3.0));
        assert_eq!(rep.applied_freq_x_hz, Some(52.3));
        assert_eq!(rep.applied_freq_y_hz, None);
        assert!(mon.is_fresh(1_700_000_000.0 + 3600.0, 12.0));
        assert!(!mon.is_fresh(1_700_000_000.0 + 13.0 * 3600.0, 12.0));

        // Reload from disk & verify persistence + 2x harmonic rejection + belt skew detection
        let mut reloaded = MechanicalHealthMonitor::new(MechanicalHealthConfig::default(), Some(store));
        assert!(reloaded.is_fresh(1_700_000_100.0, 12.0));
        let bad_rep = reloaded.evaluate_and_record(
            1_700_050_000.0,
            Some(156.0),
            Some(131.0), // 25 N differential > 15 N!
            140.0,
            0.15,
            Some(1.55), // > 1.35 A rail friction!
            Some(0.45),
            ("mzv", 50.8),
            ("mzv", 23.6),
            Some(("mzv", 92.0)), // >35% harmonic jump -> rejected!
            Some(("mzv", 23.8)),
            true,
        );
        assert!(!bad_rep.ok);
        assert!(bad_rep.belt_skew_warning);
        assert!(bad_rep.friction_warning);
        assert!(bad_rep.resonance_drift_warning);
        assert_eq!(bad_rep.applied_freq_x_hz, None, "harmonic mis-lock must not apply");
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn print_model_report_recovers_power_law_encoder_droop_tare_slope_and_corexy_bands() {
        let mut mon = ExtrusionHealthMonitor::default();
        mon.rest_raw_counts = Some(-10_000.0);
        mon.force_polarity = -1.0;
        mon.noise_counts = 120.0;
        mon.pa_exponent = 0.78;
        mon.iq_rest_a = 0.08;
        mon.on_print_state(true);

        let true_n = 0.76_f64;
        for step in 0..24 {
            let pt = 10.0 + (step as f64) * 2.0;
            let z = 2.0 + (step as f64) * 2.0;
            // Alternate 6 zero-flow travels across rising chamber temperature (26..36 C) and 18 steady flows (4..24 mm^3/s)
            if step % 4 == 0 {
                let tc = 26.0 + (step as f64) * 0.5;
                let fan = if step >= 12 { 1.0 } else { 0.0 };
                let raw = -10_000.0 - 150.0 * (tc - 26.0) + if fan > 0.5 { 400.0 } else { 0.0 };
                let _ = mon.evaluate_observation(pt, 0.0, 0.0, Some(raw), Some(0.08));
                let ctx = PrintTelemetryContext {
                    x_mm: 175.0,
                    y_mm: 175.0,
                    z_mm: z,
                    layer: Some((step + 1) as u32),
                    nozzle_temp_c: 220.0,
                    nozzle_target_c: 220.0,
                    heater_pwm: 0.32,
                    ff_pwm: 0.045 * fan,
                    chamber_temp_c: Some(tc),
                    part_fan_speed: fan,
                    z_taper_start_mm: 20.0,
                    ..PrintTelemetryContext::default()
                };
                mon.record_print_telemetry(pt, 0.0, 0.0, Some(raw), Some(0.08), &ctx);
            } else {
                let q = 4.0 + ((step % 7) as f64) * 3.2; // 4.0 .. 23.2 mm^3/s
                let net_iq = 0.025 * q.powf(true_n);
                let iq_e = 0.08 + net_iq;
                let force = 2200.0 * q.powf(true_n);
                let raw = mon.rest_raw_counts.unwrap() - force; // force_polarity = -1
                let spd_e = 12.0 * q * (1.0 - 0.0005 * q);
                let _ = mon.evaluate_observation(pt, q, q, Some(raw), Some(iq_e));
                let is_high_z = z >= 20.0;
                let ctx = PrintTelemetryContext {
                    x_mm: 172.0,
                    y_mm: 178.0,
                    z_mm: z,
                    layer: Some((step + 1) as u32),
                    nozzle_temp_c: 219.8,
                    nozzle_target_c: 220.0,
                    heater_pwm: 0.45,
                    ff_pwm: 0.14,
                    chamber_temp_c: Some(30.0),
                    part_fan_speed: 1.0,
                    speed_e_raw: Some(spd_e),
                    iq_x_a: Some(if is_high_z { 0.36 } else { 0.52 }),
                    iq_y_a: Some(if is_high_z { 0.35 } else { 0.50 }),
                    temp_x_c: Some(46.5),
                    temp_y_c: Some(47.0),
                    temp_e_c: Some(52.0),
                    eff_accel_mm_s2: Some(if is_high_z { 9500.0 } else { 12000.0 }),
                    z_taper_start_mm: 20.0,
                };
                mon.record_print_telemetry(pt, q, q, Some(raw), Some(iq_e), &ctx);
            }
        }

        let rep = mon.build_model_report("benchy_test.gcode", None, None);
        let iq_fit = rep.motor_iq_power_law.as_ref().expect("iq power law fit");
        assert!((iq_fit.exponent_n - true_n).abs() < 0.03, "iq_fit={iq_fit:?}");
        assert!(iq_fit.r2 > 0.98);
        let f_fit = rep.nozzle_force_power_law.as_ref().expect("force power law fit");
        assert!((f_fit.exponent_n - true_n).abs() < 0.05, "f_fit={f_fit:?}");
        assert!(rep.encoder_droop_per_mm3_s.unwrap() > 0.0003);
        assert!(rep.tare_slope_counts_per_c.is_some());
        assert!(rep.corexy_high_z_tapered.rms_iq_x_a < rep.corexy_low_z.rms_iq_x_a);
        assert_eq!(mon.top_layer_centroid(), Some((172.0, 178.0)));

        let tmp_log = std::env::temp_dir().join("k2_test_print_model_telemetry.jsonl");
        let _ = fs::remove_file(&tmp_log);
        mon.flush_model_report_jsonl(&rep, &tmp_log, 1_700_000_000)
            .expect("flush jsonl");
        let txt = fs::read_to_string(&tmp_log).unwrap();
        assert!(txt.contains("benchy_test.gcode"));
        let _ = fs::remove_file(&tmp_log);
    }

    #[test]
    fn post_print_top_surface_audit_scores_fused_vs_gapped_tracks_and_chimney_ring() {
        let w = 320usize;
        let h = 240usize;
        // 1. Well-fused illuminated chimney ring on dark out-of-focus background
        let mut fused = RgbImage::new(w, h, [0, 0, 0]);
        for y in 0..h {
            for x in 0..w {
                let dx = (x as f64) - 160.0;
                let dy = (y as f64) - 120.0;
                let r = dx.hypot(dy);
                let v = if (24.0..=68.0).contains(&r) {
                    (195.0 + 6.0 * ((x as f64) * 0.4).sin()).round() as u8
                } else if (70.0..=115.0).contains(&r) {
                    // Simulate 6 mm-lower stepped cabin roof (dimmer by inverse-square law with shingle steps)
                    if (x % 18) < 4 { 75u8 } else { 125u8 }
                } else {
                    12u8
                };
                fused.set(x, y, [v, v, v]);
            }
        }
        let res_ok =
            analyze_post_print_top_surface(&fused, 175.0, 175.0, 48.0, 60.0, "/tmp/fused.jpg");
        assert!(res_ok.ok, "res_ok={res_ok:?}");
        assert_eq!(res_ok.verdict, "well_fused");
        assert!(res_ok.fusion_score > 0.88, "fusion={}", res_ok.fusion_score);

        // 2. Under-extruded surface with periodic deep dark inter-track trenches
        let mut gapped = RgbImage::new(w, h, [0, 0, 0]);
        for y in 0..h {
            for x in 0..w {
                let is_gap = (y % 14) < 3;
                let v = if is_gap { 45u8 } else { 170u8 };
                gapped.set(x, y, [v, v, v]);
            }
        }
        let res_gap =
            analyze_post_print_top_surface(&gapped, 175.0, 175.0, 48.0, 60.0, "/tmp/gap.jpg");
        assert!(res_gap.ok);
        assert_eq!(res_gap.verdict, "under_extruded_gaps");
        assert!(res_gap.dark_gap_fraction >= 0.12);

        // 3. Well-fused glossy PLA chimney ring with scattered coaxial-LED specular glints (v=246)
        //    must stay `well_fused` instead of misclassifying normal diffuse plastic (v=158) as dark gaps.
        let mut glossy = RgbImage::new(w, h, [0, 0, 0]);
        for y in 0..h {
            for x in 0..w {
                let dx = (x as f64) - 160.0;
                let dy = (y as f64) - 120.0;
                let r = dx.hypot(dy);
                let v = if (24.0..=68.0).contains(&r) {
                    // Sparse concentric coaxial specular glints (~7% of ring) on smooth diffuse PLA
                    if ((r as usize) % 13 == 0) && ((x + y) % 3 == 0) {
                        246u8
                    } else {
                        (158.0 + 10.0 * ((r as f64) * 0.5).sin()).round() as u8
                    }
                } else {
                    10u8
                };
                glossy.set(x, y, [v, v, v]);
            }
        }
        let res_glossy =
            analyze_post_print_top_surface(&glossy, 175.0, 175.0, 48.0, 60.0, "/tmp/glossy.jpg");
        assert!(res_glossy.ok, "res_glossy={res_glossy:?}");
        assert_eq!(res_glossy.verdict, "well_fused", "res_glossy={res_glossy:?}");
        assert!(res_glossy.dark_gap_fraction < 0.05, "res_glossy={res_glossy:?}");

        // 4. Over-extruded surface with periodic bright specular plow ridges (v=248 on v=165 tracks)
        let mut ridged = RgbImage::new(w, h, [0, 0, 0]);
        for y in 0..h {
            for x in 0..w {
                let v = if (y % 8) < 2 { 248u8 } else { 165u8 };
                ridged.set(x, y, [v, v, v]);
            }
        }
        let res_ridge =
            analyze_post_print_top_surface(&ridged, 175.0, 175.0, 48.0, 60.0, "/tmp/ridge.jpg");
        assert!(res_ridge.ok, "res_ridge={res_ridge:?}");
        assert_eq!(
            res_ridge.verdict, "over_extruded_ridges",
            "res_ridge={res_ridge:?}"
        );
        assert!(res_ridge.specular_ridge_fraction >= 0.14);
    }

    #[test]
    fn foc_servo_autotune_vibration_dsp_candidate_scoring_pa_delay_and_ini_upserts() {
        // 1. `analyze_lis2dw_servo_sweep`: separates primary X motion (8 Hz), cross-axis Y leakage,
        //    and high-frequency >120 Hz servo hum (260 Hz) at 1600 Hz sampling.
        let fs = 1600.0_f64;
        let n = 640usize;
        let mut clean_samples = Vec::with_capacity(n);
        let mut hum_samples = Vec::with_capacity(n);
        for i in 0..n {
            let t = (i as f64) / fs;
            let ax_base = 4000.0 * (2.0 * PI * 8.0 * t).sin() + 300.0 * (2.0 * PI * 52.0 * t).sin();
            let ay_asym = 620.0 * (2.0 * PI * 8.0 * t).sin();
            let ay_sym = 90.0 * (2.0 * PI * 8.0 * t).sin();
            let hum_260 = 1400.0 * (2.0 * PI * 260.0 * t).sin();
            clean_samples.push([t, ax_base, ay_sym, 9800.0]);
            hum_samples.push([t, ax_base + hum_260, ay_asym, 9800.0]);
        }
        let vib_clean = analyze_lis2dw_servo_sweep(&clean_samples, 'x').expect("clean vib");
        let vib_hum = analyze_lis2dw_servo_sweep(&hum_samples, 'x').expect("hum vib");
        assert!((vib_clean.sample_rate_hz - 1600.0).abs() < 2.0);
        assert!(
            vib_clean.cross_axis_leakage < 0.05 && vib_hum.cross_axis_leakage > 0.14,
            "clean={vib_clean:?} hum={vib_hum:?}"
        );
        assert!(
            vib_hum.servo_hum_gt120_rms_mm_s2 > vib_clean.servo_hum_gt120_rms_mm_s2 + 500.0,
            "clean={vib_clean:?} hum={vib_hum:?}"
        );

        // 2. `max_safe_leso_bandwidth_rad_s` & `evaluate_corexy_foc_candidate`:
        //    Symmetric `Kp=300/300` beats stock asymmetric `Kp=100/300`, while servo hum,
        //    DC bus sag (<20.5 V), excessive observer bandwidth, and faults are rejected.
        let max_ws = max_safe_leso_bandwidth_rad_s(84.8, 40.2);
        assert!((4500.0..=4700.0).contains(&max_ws), "max_ws={max_ws}");
        assert_eq!(max_safe_leso_bandwidth_rad_s(0.0, 0.0), 4600.0);
        assert_eq!(max_safe_leso_bandwidth_rad_s(50.8, 23.6), 4000.0);

        let ev_stock_asym = evaluate_corexy_foc_candidate(
            100.0,
            300.0,
            4000.0,
            4000.0,
            7.76,
            2.70,
            0.031,
            0.010,
            0.42,
            24.5,
            Some(vib_clean),
            Some(vib_clean.servo_hum_gt120_rms_mm_s2),
            max_ws,
            false,
        );
        let ev_sym_300 = evaluate_corexy_foc_candidate(
            300.0,
            300.0,
            4000.0,
            4000.0,
            2.36,
            2.70,
            0.010,
            0.010,
            0.48,
            24.5,
            Some(vib_clean),
            Some(vib_clean.servo_hum_gt120_rms_mm_s2),
            max_ws,
            false,
        );
        assert!(ev_stock_asym.rejected_reason.is_none());
        assert!(ev_sym_300.rejected_reason.is_none());
        assert!(
            ev_sym_300.cost_score + 15.0 < ev_stock_asym.cost_score,
            "symmetric Kp=300 must decisively outscore stock asymmetric Kp=100/300: sym={} asym={}",
            ev_sym_300.cost_score,
            ev_stock_asym.cost_score
        );

        let ev_hum_rej = evaluate_corexy_foc_candidate(
            360.0,
            360.0,
            4400.0,
            4400.0,
            2.10,
            2.15,
            0.009,
            0.009,
            0.55,
            24.5,
            Some(vib_hum),
            Some(vib_clean.servo_hum_gt120_rms_mm_s2),
            max_ws,
            false,
        );
        assert!(
            ev_hum_rej
                .rejected_reason
                .as_deref()
                .unwrap_or("")
                .contains("servo hum"),
            "expected hum rejection: {ev_hum_rej:?}"
        );

        let ev_vbus_rej = evaluate_corexy_foc_candidate(
            300.0, 300.0, 4000.0, 4000.0, 2.5, 2.5, 0.01, 0.01, 0.5, 19.8, None, None, max_ws,
            false,
        );
        assert!(ev_vbus_rej.rejected_reason.is_some());

        let ev_fault_rej = evaluate_corexy_foc_candidate(
            300.0, 300.0, 4000.0, 4000.0, 2.5, 2.5, 0.01, 0.01, 0.5, 24.5, None, None, max_ws,
            true,
        );
        assert!(ev_fault_rej.rejected_reason.is_some());

        // 3. `estimate_servo_group_delay_s`: Extruder (`Kp=150`) lags XY (`Kp=300`) by `~+1.67 ms`
        let tau_xy = estimate_servo_group_delay_s(300.0, 4000.0, true, None);
        let tau_e = estimate_servo_group_delay_s(150.0, 4000.0, true, None);
        let delta_tau = tau_e - tau_xy;
        assert!(
            (delta_tau - 0.001_667).abs() < 0.0002,
            "tau_xy={tau_xy} tau_e={tau_e} delta={delta_tau}"
        );

        // 4. `upsert_ini_overrides_text` & `FocServoAutotuneMonitor` JSON persistence
        let orig_cfg = "# User header comment\n[k2_motor_bus]\n# keep this note\nx_controller_pos_loop_pid_param_kp: 100.0\n\n[printer]\nmax_velocity: 800\n";
        let updated = upsert_ini_overrides_text(
            orig_cfg,
            &[
                ("k2_motor_bus", "x_controller_pos_loop_pid_param_kp", "300.0"),
                ("k2_motor_bus", "y_controller_pos_loop_pid_param_kp", "300.0"),
                ("extruder", "time_offset", "0.0017"),
            ],
        );
        assert!(updated.contains("# User header comment"));
        assert!(updated.contains("# keep this note"));
        assert!(updated.contains("x_controller_pos_loop_pid_param_kp: 300.0"));
        assert!(updated.contains("y_controller_pos_loop_pid_param_kp: 300.0"));
        assert!(updated.contains("[extruder]\ntime_offset: 0.0017"));
        assert!(!updated.contains("100.0"));

        let tmp_json = std::env::temp_dir().join("k2_test_hark_foc_autotune.json");
        let _ = fs::remove_file(&tmp_json);
        let mut mon = FocServoAutotuneMonitor::new(Some(tmp_json.clone()));
        let rep = FocServoAutotuneReport {
            timestamp_unix: 1_700_000_123.0,
            ok: true,
            axes: vec!["x".into(), "y".into(), "e".into()],
            baseline_x_kp: 100.0,
            baseline_y_kp: 300.0,
            baseline_e_kp: Some(150.0),
            tuned_x_kp: 300.0,
            tuned_y_kp: 300.0,
            tuned_e_kp: Some(150.0),
            tuned_leso_wp: 4000.0,
            tuned_leso_ws: 4000.0,
            tuned_leso_b0k: 1.0,
            tau_servo_xy_ms: round_n(tau_xy * 1000.0, 3),
            tau_servo_e_ms: Some(round_n(tau_e * 1000.0, 3)),
            synced_pa_time_offset_s: Some(round_n(delta_tau, 4)),
            applied_ram: true,
            persisted_config: true,
            soak: Some(ZazenSoakSummary {
                duration_s: 300.0,
                polls: 300,
                passed: true,
                zazen_observed: BTreeMap::from([("x".into(), true), ("y".into(), true)]),
                max_idle_err_um: 1.8,
                max_idle_iq_a: 0.04,
                min_vbus_v: 24.48,
                max_temp_c: 44.2,
                failure_reason: None,
            }),
            candidates: vec![ev_stock_asym, ev_sym_300],
            warnings: Vec::new(),
        };
        mon.record_and_save(rep.clone()).unwrap();
        let mon_reloaded = FocServoAutotuneMonitor::new(Some(tmp_json.clone()));
        assert_eq!(mon_reloaded.last_report, Some(rep));
        assert!(mon_reloaded.format_status().contains("Kp X=100->300"));
        let _ = fs::remove_file(&tmp_json);
    }

    #[test]
    fn side_rfid_driver_decodes_version_diag_and_40b_creality_spool() {
        struct MockSideRfidBus {
            spool: &'static [u8],
        }
        impl BeltTensionBusBackend for MockSideRfidBus {
            fn xfer_frame(&mut self, addr: u8, tx: &[u8], _is_read: bool) -> Result<Vec<u8>, String> {
                assert_eq!(addr, K2SideRfidDriver::ADDR_DEFAULT);
                let func = tx[4];
                let mut payload = vec![0x00, func];
                match func {
                    K2SideRfidDriver::FUNC_READ_VERSION => {
                        let mut v = [0u8; 27];
                        v[0..4].copy_from_slice(b"010\0");
                        v[4..16].copy_from_slice(b"k2r0_010_001");
                        payload.extend_from_slice(&v);
                    }
                    K2SideRfidDriver::FUNC_READ_DIAG => {
                        let mut d = [0u8; 18];
                        d[0..12].copy_from_slice(b"k2r0_010_001");
                        d[12] = 1; // fm175xx_ok
                        d[13] = 0x88; // chip_version
                        d[14] = 1; // card_valid
                        d[15] = 1; // pa6_high
                        d[16] = 2; // reads_ok
                        d[17] = 0; // i2c_errors
                        payload.extend_from_slice(&d);
                    }
                    K2SideRfidDriver::FUNC_READ_TAG => {
                        payload.extend_from_slice(self.spool);
                    }
                    K2SideRfidDriver::FUNC_READ_META => {
                        let ndef = b"web+spoolman:s-42";
                        payload.push(3); // ntag_ndef
                        payload.push(7); // 7-byte UID
                        payload.extend_from_slice(&[0x04, 0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6]);
                        payload.push(4); // spoolman
                        payload.push(ndef.len() as u8);
                        payload.extend_from_slice(ndef);
                    }
                    _ => return Err("unexpected func".into()),
                }
                build_frame(addr, &payload)
            }
            fn pause_seconds(&mut self, _s: f64) {}
        }

        let mut bus = MockSideRfidBus {
            spool: b"C15240276A21010010FFFFFF0330123456000000",
        };
        let mut drv = K2SideRfidDriver::new(K2SideRfidDriver::ADDR_DEFAULT);
        let st = drv.read_status(&mut bus, true).expect("side rfid read");
        assert_eq!(st.version, "010 (k2r0_010_001)");
        let diag = st.diag.as_ref().expect("diag present");
        assert!(diag.fm175xx_ok && diag.chip_version == 0x88 && diag.card_valid && diag.i2c_errors == 0);
        let sp = st.spool.as_ref().expect("40B spool decoded");
        assert_eq!(sp.mat_id, "101001");
        assert_eq!(sp.color_hex, "FFFFFF");
        assert_eq!(sp.length_m, "0330");
        assert_eq!(sp.supplier, "0276");
        assert_eq!(sp.batch, "A2");
        assert!(drv.describe(&st).contains("mat=101001 color=#FFFFFF"));
        let meta = st.meta.as_ref().expect("0x15 NDEF metadata decoded");
        assert_eq!(meta.tag_kind, "ntag_ndef");
        assert_eq!(meta.uid_hex, "04A1B2C3D4E5F6");
        assert_eq!(meta.ndef_kind, "spoolman");
        assert_eq!(meta.payload, "web+spoolman:s-42");
        assert_eq!(meta.spoolman_id, Some(42));
        assert_eq!(parse_spoolman_id("spool:108"), Some(108));
        assert!(parse_creality_spool_record("unknown").is_none());
    }
}
