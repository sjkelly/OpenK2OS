//! Creality K2 / K2 Plus closed-loop FOC servo motors, 4-slot CFS, OrcaSlicer slot/tool-map store,
//! and `hark_*` thermal/safety/PLR/flow calibration suite.
//!
//! Pure-Rust, zero-fork, in-process implementation porting:
//! - `k2-extras/k2_motor_proto.py` & `k2-extras/k2_motor_bus.py` (atop `k2busd`)
//! - `k2-extras/k2_cfs.py` & `k2-extras/hark_cfs_slots.py` (+ embedded `hark_orca_ids.json`)
//! - `k2-extras/hark_{chamber,plr,safety,fans,pid_profiles,bed_power,maintenance,flow_cal,calib,mesh_check}.py`
//!   and `k2-extras/fan_feedback.py`.

#![deny(warnings)]

use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::fs::{self, File};
use std::io::{Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Condvar, Mutex, OnceLock};

use k2busd::bus::{BusController, CheckMode, SetBaudOutcome, XferParams};
use k2busd::client::{
    ctl_configure_monitor, ctl_monitor, ctl_quiet, ctl_set_baud, ctl_xfer, CtlXferArgs,
};
use k2busd::monitor::{MonitorConfigPatch, MonitorMotorSpec, MonitorSnapshot};
use k2busd::proto::{
    self as bus_proto, GetValueType, ParamType, ParsedFrame, ProtectionDetail, RejectReason,
    VoltageEllipseMargin, BLOCKED_WRITE_PARAM_IDS, FUNC_GET, FUNC_SYS_PARAM, GET_CTRL_STATE,
    GET_ENCODER_POS, GET_ENCODER_RAW_15B, GET_EN_PIN_PB5, GET_IA_FDB, GET_IB_FDB, GET_ID_FDB,
    GET_ID_REF, GET_IQ_FDB, GET_IQ_REF, GET_MCU_TEMP, GET_POS_FDB, GET_POS_REF, GET_RESERVED,
    GET_SPD_FDB, GET_SPD_REF, GET_STEP_PULSE_CNT, GET_VBUS, GET_ZAZEN_ACTIVE, SYS_PARAM_APPLY,
    SYS_PARAM_READ, SYS_PARAM_UNREADABLE, SYS_PARAM_WRITE,
};
use k2busd::serial::LazySerial;
use rustc_hash::FxHashMap;
use serde::{Deserialize, Serialize};
use serde_json::{json, Map, Value};

/// Embedded OrcaSlicer v2.5.0+ filament preset ID mapping (`k2klippy/src/orca_filament_ids.json`).
pub const HARK_ORCA_IDS_JSON: &str = include_str!("orca_filament_ids.json");

// ============================================================================
// Section 0: Decoupled Host / Transport Traits, Atomic JSON I/O & G-Code Params
// ============================================================================

/// Write a UTF-8 JSON file atomically (`<path>.tmp` -> `write_all` -> `sync_all` -> `rename`).
pub fn write_json_atomic(path: &Path, value: &Value, pretty: bool) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("create_dir_all {}: {e}", parent.display()))?;
        }
    }
    let bytes = if pretty {
        serde_json::to_vec_pretty(value).map_err(|e| format!("serialize json: {e}"))?
    } else {
        serde_json::to_vec(value).map_err(|e| format!("serialize json: {e}"))?
    };
    let tmp_name = format!(
        "{}.tmp",
        path.file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("state.json")
    );
    let tmp_path = path.with_file_name(tmp_name);
    {
        let mut fh = File::create(&tmp_path)
            .map_err(|e| format!("create {}: {e}", tmp_path.display()))?;
        fh.write_all(&bytes)
            .map_err(|e| format!("write {}: {e}", tmp_path.display()))?;
        fh.sync_all()
            .map_err(|e| format!("fsync {}: {e}", tmp_path.display()))?;
    }
    fs::rename(&tmp_path, path)
        .map_err(|e| format!("rename {} -> {}: {e}", tmp_path.display(), path.display()))
}

/// Case-insensitive G-code command parameter map (`KEY=VALUE` / `KEY="QUOTED VALUE"`).
#[derive(Debug, Clone, Default)]
pub struct GcodeParams {
    pub command: String,
    params: FxHashMap<String, String>,
}

impl GcodeParams {
    pub fn new(command: impl Into<String>) -> Self {
        Self {
            command: command.into().to_ascii_uppercase(),
            params: FxHashMap::default(),
        }
    }

    pub fn with_param(mut self, key: impl Into<String>, val: impl Into<String>) -> Self {
        self.params
            .insert(key.into().to_ascii_uppercase(), val.into());
        self
    }

    pub fn insert(&mut self, key: impl Into<String>, val: impl Into<String>) {
        self.params
            .insert(key.into().to_ascii_uppercase(), val.into());
    }

    pub fn iter(&self) -> impl Iterator<Item = (&str, &str)> {
        self.params
            .iter()
            .map(|(k, v)| (k.as_str(), v.as_str()))
    }

    /// Parse a full G-code command line such as:
    /// `CFS_SLOT_SET SLOT=A NAME="Hyper PLA" TYPE=PLA COLOR=#FFFFFF NOZZLE=220 PA=0.04`
    pub fn parse_line(line: &str) -> Self {
        let trimmed = line.split(';').next().unwrap_or("").trim();
        let mut chars = trimmed.chars().peekable();
        let mut tokens = Vec::new();
        while let Some(&ch) = chars.peek() {
            if ch.is_whitespace() {
                chars.next();
                continue;
            }
            let mut tok = String::new();
            let mut in_quotes = false;
            while let Some(&c) = chars.peek() {
                if c == '"' {
                    in_quotes = !in_quotes;
                    chars.next();
                    continue;
                }
                if !in_quotes && c.is_whitespace() {
                    break;
                }
                tok.push(c);
                chars.next();
            }
            if !tok.is_empty() {
                tokens.push(tok);
            }
        }
        let cmd = tokens.first().cloned().unwrap_or_default();
        let mut out = Self::new(cmd);
        for tok in tokens.into_iter().skip(1) {
            if let Some((k, v)) = tok.split_once('=') {
                out.insert(k.trim(), v.trim());
            } else {
                out.insert(tok.trim(), "");
            }
        }
        out
    }

    pub fn has(&self, key: &str) -> bool {
        self.params.contains_key(&key.to_ascii_uppercase())
    }

    pub fn get_str(&self, key: &str) -> Option<&str> {
        self.params
            .get(&key.to_ascii_uppercase())
            .map(String::as_str)
    }

    pub fn req_str(&self, key: &str) -> Result<&str, String> {
        self.get_str(key)
            .ok_or_else(|| format!("{}: missing required parameter {key}", self.command))
    }

    pub fn get_i64(&self, key: &str, default: Option<i64>) -> Result<Option<i64>, String> {
        match self.get_str(key) {
            None => Ok(default),
            Some(raw) => parse_int_auto(raw)
                .map(Some)
                .map_err(|e| format!("{}: invalid {key}={raw:?}: {e}", self.command)),
        }
    }

    pub fn req_i64(&self, key: &str) -> Result<i64, String> {
        self.get_i64(key, None)?
            .ok_or_else(|| format!("{}: missing required integer {key}", self.command))
    }

    pub fn get_f64(&self, key: &str, default: Option<f64>) -> Result<Option<f64>, String> {
        match self.get_str(key) {
            None => Ok(default),
            Some(raw) => {
                let v = raw
                    .trim()
                    .parse::<f64>()
                    .map_err(|_| format!("{}: invalid float {key}={raw:?}", self.command))?;
                if !v.is_finite() {
                    return Err(format!("{}: non-finite float {key}={raw:?}", self.command));
                }
                Ok(Some(v))
            }
        }
    }

    pub fn req_f64(&self, key: &str) -> Result<f64, String> {
        self.get_f64(key, None)?
            .ok_or_else(|| format!("{}: missing required float {key}", self.command))
    }
}

pub fn parse_int_auto(raw: &str) -> Result<i64, String> {
    let s = raw.trim();
    if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        i64::from_str_radix(hex, 16).map_err(|_| format!("invalid hex integer {raw:?}"))
    } else if let Ok(v) = s.parse::<i64>() {
        Ok(v)
    } else if let Ok(f) = s.parse::<f64>() {
        if f.is_finite() {
            Ok(f.round() as i64)
        } else {
            Err(format!("non-finite number {raw:?}"))
        }
    } else {
        Err(format!("invalid integer {raw:?}"))
    }
}

#[derive(Debug, Clone)]
pub struct PrintStateSnapshot {
    pub state: String,
    pub filename: String,
    pub print_duration: f64,
    pub total_duration: f64,
    pub filament_used: f64,
    pub sdcard_root: PathBuf,
    pub sdcard_file_path: Option<PathBuf>,
    pub sdcard_is_active: bool,
    pub next_file_position: u64,
    pub is_shutdown: bool,
    pub firmware_retracted: bool,
    pub excluded_objects: Vec<String>,
}

impl Default for PrintStateSnapshot {
    fn default() -> Self {
        Self {
            state: "standby".to_string(),
            filename: String::new(),
            print_duration: 0.0,
            total_duration: 0.0,
            filament_used: 0.0,
            sdcard_root: PathBuf::from("/mnt/UDISK/printer_data/gcodes"),
            sdcard_file_path: None,
            sdcard_is_active: false,
            next_file_position: 0,
            is_shutdown: false,
            firmware_retracted: false,
            excluded_objects: Vec::new(),
        }
    }
}

#[derive(Debug, Clone)]
pub struct ToolheadSnapshot {
    pub position: [f64; 4],
    pub gcode_position: [f64; 4],
    pub base_position: [f64; 4],
    pub homing_position: [f64; 4],
    pub absolute_coord: bool,
    pub absolute_extrude: bool,
    pub speed: f64,
    pub speed_factor: f64,
    pub extrude_factor: f64,
    pub homed_axes: String,
    pub max_velocity: f64,
    pub max_accel: f64,
    pub minimum_cruise_ratio: f64,
    pub square_corner_velocity: f64,
    pub axis_maximum: [f64; 3],
    pub print_time: f64,
    pub estimated_print_time: f64,
    pub extruder_temp: f64,
    pub extruder_target: f64,
    pub extruder_power: f64,
    pub extruder_can_extrude: bool,
    pub filament_diameter: f64,
    pub pressure_advance: f64,
    pub smooth_time: f64,
    pub bed_temp: f64,
    pub bed_target: f64,
    pub bed_power: f64,
    pub chamber_temp: f64,
    pub chamber_target: f64,
    pub chamber_power: f64,
    pub chamber_full_power: f64,
}

impl Default for ToolheadSnapshot {
    fn default() -> Self {
        Self {
            position: [0.0, 0.0, 10.0, 0.0],
            gcode_position: [0.0, 0.0, 10.0, 0.0],
            base_position: [0.0; 4],
            homing_position: [0.0; 4],
            absolute_coord: true,
            absolute_extrude: false,
            speed: 3000.0,
            speed_factor: 1.0,
            extrude_factor: 1.0,
            homed_axes: "xyz".to_string(),
            max_velocity: 800.0,
            max_accel: 20000.0,
            minimum_cruise_ratio: 0.5,
            square_corner_velocity: 5.0,
            axis_maximum: [352.5, 400.0, 360.0],
            print_time: 0.0,
            estimated_print_time: 0.0,
            extruder_temp: 220.0,
            extruder_target: 220.0,
            extruder_power: 0.25,
            extruder_can_extrude: true,
            filament_diameter: 1.75,
            pressure_advance: 0.04,
            smooth_time: 0.04,
            bed_temp: 60.0,
            bed_target: 60.0,
            bed_power: 0.2,
            chamber_temp: 28.0,
            chamber_target: 0.0,
            chamber_power: 0.0,
            chamber_full_power: 1.0,
        }
    }
}

/// Default mainline Klipper config directory on K2 / K2 Plus (`/mnt/UDISK/printer_data_mainline/config`).
pub const DEFAULT_MAINLINE_CONFIG_DIR: &str = "/mnt/UDISK/printer_data_mainline/config";

/// Resolve the active Klipper config directory from `cfg.root_path()`, falling back
/// to `/mnt/UDISK/printer_data_mainline/config` (matching `os.path.dirname(config_file) or ...`).
pub fn resolve_config_dir(cfg: &crate::config::KlipperConfig) -> PathBuf {
    cfg.root_path()
        .and_then(|p| p.parent())
        .filter(|p| !p.as_os_str().is_empty())
        .map(Path::to_path_buf)
        .unwrap_or_else(|| PathBuf::from(DEFAULT_MAINLINE_CONFIG_DIR))
}

fn value_head(v: &Value) -> &Value {
    match v {
        Value::Array(arr) => arr.first().unwrap_or(&Value::Null),
        other => other,
    }
}

pub(crate) fn de_lenient_i64<'de, D>(deserializer: D) -> Result<i64, D::Error>
where
    D: serde::Deserializer<'de>,
{
    let v = Value::deserialize(deserializer)?;
    let v = value_head(&v);
    Ok(match v {
        Value::Number(n) => n
            .as_i64()
            .or_else(|| n.as_f64().filter(|f| f.is_finite()).map(|f| f.round() as i64))
            .unwrap_or(0),
        Value::String(s) => {
            let t = s.trim();
            if t.is_empty() || t.eq_ignore_ascii_case("nil") || t.eq_ignore_ascii_case("none") {
                0
            } else {
                t.parse::<i64>()
                    .or_else(|_| t.parse::<f64>().map(|f| if f.is_finite() { f.round() as i64 } else { 0 }))
                    .unwrap_or(0)
            }
        }
        Value::Bool(b) => i64::from(*b),
        _ => 0,
    })
}

pub(crate) fn de_lenient_u64<'de, D>(deserializer: D) -> Result<u64, D::Error>
where
    D: serde::Deserializer<'de>,
{
    let n = de_lenient_i64(deserializer)?;
    Ok(if n > 0 { n as u64 } else { 0 })
}

pub(crate) fn de_lenient_f64<'de, D>(deserializer: D) -> Result<f64, D::Error>
where
    D: serde::Deserializer<'de>,
{
    let v = Value::deserialize(deserializer)?;
    let v = value_head(&v);
    Ok(match v {
        Value::Number(n) => n.as_f64().filter(|f| f.is_finite()).unwrap_or(0.0),
        Value::String(s) => {
            let t = s.trim();
            if t.is_empty() || t.eq_ignore_ascii_case("nil") || t.eq_ignore_ascii_case("none") {
                0.0
            } else {
                t.parse::<f64>().ok().filter(|f| f.is_finite()).unwrap_or(0.0)
            }
        }
        Value::Bool(b) => {
            if *b {
                1.0
            } else {
                0.0
            }
        }
        _ => 0.0,
    })
}

pub(crate) fn de_lenient_opt_f64<'de, D>(deserializer: D) -> Result<Option<f64>, D::Error>
where
    D: serde::Deserializer<'de>,
{
    let v = Value::deserialize(deserializer)?;
    let v = value_head(&v);
    Ok(match v {
        Value::Null => None,
        Value::Number(n) => n.as_f64().filter(|f| f.is_finite()),
        Value::String(s) => {
            let t = s.trim();
            if t.is_empty() || t.eq_ignore_ascii_case("nil") || t.eq_ignore_ascii_case("none") {
                None
            } else {
                t.parse::<f64>().ok().filter(|f| f.is_finite())
            }
        }
        _ => None,
    })
}

pub(crate) fn de_lenient_bool<'de, D>(deserializer: D) -> Result<bool, D::Error>
where
    D: serde::Deserializer<'de>,
{
    let v = Value::deserialize(deserializer)?;
    let v = value_head(&v);
    Ok(match v {
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().map(|f| f != 0.0).unwrap_or(false),
        Value::String(s) => matches!(
            s.trim().to_ascii_lowercase().as_str(),
            "1" | "true" | "yes" | "on"
        ),
        _ => false,
    })
}

pub(crate) fn de_lenient_string<'de, D>(deserializer: D) -> Result<String, D::Error>
where
    D: serde::Deserializer<'de>,
{
    let v = Value::deserialize(deserializer)?;
    let v = value_head(&v);
    Ok(match v {
        Value::String(s) => s.clone(),
        Value::Number(n) => n.to_string(),
        Value::Bool(b) => b.to_string(),
        _ => String::new(),
    })
}

#[derive(Debug, Clone, Copy, Default)]
pub struct FanReading {
    pub speed: f64,
    pub rpm: Option<f64>,
}

/// Host reactor / Klippy state adapter trait keeping `k2_cfs_hark` completely
/// decoupled from transport/reactor internals while enabling full deterministic testing.
///
/// Safety-critical actuators (`fan_state`, `set_chamber_heater`, `set_toolhead_z_position`)
/// have no silent no-op defaults so a host integration can never omit them accidentally,
/// and `cutter_switch_returned` fails closed (`None`) until wired.
pub trait HostAdapter {
    fn monotonic(&self) -> f64;
    fn wall_time(&self) -> f64 {
        self.monotonic()
    }
    fn pause(&mut self, seconds: f64);
    fn respond_info(&mut self, msg: &str);
    fn respond_raw(&mut self, line: &str);
    fn emit_prompt_delayed(&mut self, _delay_s: f64, lines: &[String]) {
        for line in lines {
            self.respond_raw(&format!("// {line}"));
        }
    }
    fn run_gcode(&mut self, script: &str) -> Result<(), String>;
    fn print_state(&self) -> PrintStateSnapshot;
    fn toolhead_state(&self) -> ToolheadSnapshot;
    fn fan_state(&self, name: &str) -> Option<FanReading>;
    fn nozzle_filament_detected(&self) -> Option<bool> {
        None
    }
    /// Fails closed (`None`) unless the host explicitly reads the knife switch pin.
    fn cutter_switch_returned(&self) -> Option<bool> {
        None
    }
    fn set_chamber_heater(&mut self, target: f64, max_power: f64);
    fn set_heater_pid(
        &mut self,
        _heater: &str,
        _kp: f64,
        _ki: f64,
        _kd: f64,
        _max_power: Option<f64>,
    ) {
    }
    fn set_bed_test_target(
        &mut self,
        target: f64,
        _max_power: f64,
        wait: bool,
    ) -> Result<(), String> {
        let cmd = if wait {
            format!("M190 S{target:.1}")
        } else {
            format!("M140 S{target:.1}")
        };
        self.run_gcode(&cmd)
    }
    fn run_pid_autotune(&mut self, heater: &str, target: f64) -> Result<(f64, f64, f64), String> {
        Err(format!(
            "PID_PROFILE CALIBRATE requires host PID autotune support for {heater} at {target:.1}C"
        ))
    }
    fn set_toolhead_z_position(&mut self, new_z: f64);
    fn read_wake_pin(&mut self, _chip: &str, _pin: &str) -> Result<u8, String> {
        Err("wake-pin GPIO query_gpio_status not implemented by HostAdapter".to_string())
    }
    fn set_wake_pin(&mut self, _chip: &str, _pin: &str, _level: u8) -> Result<(), String> {
        Err("wake-pin GPIO update_digital_out not implemented by HostAdapter".to_string())
    }
    /// Extruder `find_past_position(estimated_print_time)` for `K2Cfs::check_clog`
    /// (falls back to `toolhead_state().position[3]` only when `None`).
    fn past_extruder_position(&self) -> Option<f64> {
        None
    }
    /// `[gcode_macro _PURGE_FAN]` variables (`default` 0..255 + material prefix map).
    fn purge_fan_config(&self) -> (i64, BTreeMap<String, i64>) {
        let mut materials = BTreeMap::new();
        for (k, v) in [("ABS", 0), ("ASA", 0), ("PC", 0), ("PCTG", 0), ("PETG", 0)] {
            materials.insert(k.to_string(), v);
        }
        (30, materials)
    }
    /// `[gcode_macro _CHAMBER_FAN]` `(target, manual)` for `HarkPlr` checkpointing.
    fn chamber_fan_state(&self) -> Option<(f64, i64)> {
        None
    }
    /// Active `bed_mesh` JSON state (`{"name", "params", "matrix"}`) for `HarkPlr`.
    fn bed_mesh_state(&self) -> Option<Value> {
        None
    }
    /// Re-apply (or clear when `None`) `bed_mesh` during `PLR_RESUME`.
    fn restore_bed_mesh(&mut self, _mesh: Option<&Value>) -> Result<(), String> {
        Ok(())
    }
    /// Full `RESTORE_GCODE_STATE MOVE=0` equivalent for `PLR_RESUME`, including
    /// `base_position` (`SET_GCODE_OFFSET Z=-hot_comp`), `homing_position`, and `speed`.
    fn restore_gcode_move_state(&mut self, state: &PlrGcodeState) -> Result<(), String> {
        let coord = if state.absolute_coord { "G90" } else { "G91" };
        let ext = if state.absolute_extrude { "M82" } else { "M83" };
        let z_offset = state.base_position[2] - state.homing_position[2];
        let speed_pct = plr_speed_factor_to_percent(state.speed_factor);
        let extrude_pct = (state.extrude_factor * 100.0).round().clamp(1.0, 500.0) as i64;
        let feed_mm_min = (state.speed * 60.0).max(1.0);
        self.run_gcode(&format!(
            "{coord}\n{ext}\nSET_GCODE_OFFSET X={:.4} Y={:.4} Z={:.4} MOVE=0\nM220 S{speed_pct}\nM221 S{extrude_pct}\nG92 E{:.5}\nG1 F{feed_mm_min:.1}",
            state.base_position[0] - state.homing_position[0],
            state.base_position[1] - state.homing_position[1],
            z_offset,
            state.last_position[3] - state.base_position[3],
        ))
    }
    /// Whether `[output_pin extruder_fan]` exists in the active Klipper config.
    fn has_extruder_fan_pin(&self) -> bool {
        true
    }
    /// Current Z-frame (`PlrZFrame`, `extruder_filament_area`, `saved_z_tilt_adjustments`)
    /// for automatic `HarkPlr` session start and `PLR_RESUME`.
    fn z_frame_state(&self) -> (Option<PlrZFrame>, f64, Option<Vec<f64>>) {
        (None, PI * (1.75 * 0.5) * (1.75 * 0.5), None)
    }
    /// PRTouch / `[pa_pressure_log]` rest reading `(print_time, median_level)` after `relax_s`.
    fn read_flow_cal_rest(&mut self, _relax_s: f64) -> Result<Option<(f64, f64)>, String> {
        Err("FLOW_CAL_RUN needs [pa_pressure_log]".to_string())
    }
    /// PRTouch / `[pa_pressure_log]` flow step `(mid_print_time, window_samples)` at `flow_mm3_s`.
    fn run_flow_cal_step(
        &mut self,
        _flow_mm3_s: f64,
        _step_time_s: f64,
        _extra_s: f64,
        _settle_s: f64,
        _extrude_accel: f64,
    ) -> Result<Option<(f64, Vec<f64>)>, String> {
        Err("FLOW_CAL_RUN needs [pa_pressure_log]".to_string())
    }
}

#[derive(Debug, Clone, Default)]
pub struct BusXferOutcome {
    pub resp: Vec<u8>,
    pub rejects: Vec<RejectReason>,
    pub retried: bool,
    pub read_failed: bool,
    pub suppressed: bool,
}

/// Abstract RS485 + `nozzle_mcu` extruder transparent bridge + wake-pin GPIO transport.
pub trait MotorBusTransport {
    fn rs485_xfer(
        &mut self,
        addr: u8,
        payload: &[u8],
        read_len: usize,
        timeout_ms: u64,
        mode: CheckMode,
        retry: Option<bool>,
    ) -> Result<BusXferOutcome, String>;

    fn set_quiet(&mut self, _quiet: bool, _ttl_ms: Option<u64>) {}
    fn configure_monitor(&mut self, _cfg: &Value) -> bool {
        false
    }
    fn configure_monitor_typed(&mut self, _patch: MonitorConfigPatch) -> Option<bool> {
        None
    }
    fn get_monitor(&mut self) -> Option<Value> {
        None
    }
    fn get_monitor_typed(&mut self) -> Option<MonitorSnapshot> {
        None
    }

    fn has_e_bridge(&self) -> bool {
        false
    }
    fn e_transparent_send(&mut self, _write: &[u8], _timeout_ms: u32) -> Result<Vec<u8>, String> {
        Err("no extruder transparent bridge configured".to_string())
    }

    fn read_wake_pin(&mut self, _chip: &str, _pin: &str) -> Result<u8, String> {
        Err("no MCU wake-pin GPIO reader configured on MotorBusTransport".to_string())
    }
    fn set_wake_pin(&mut self, _chip: &str, _pin: &str, _level: u8) -> Result<(), String> {
        Err("no MCU wake-pin GPIO writer configured on MotorBusTransport".to_string())
    }

    fn set_bus_baud(
        &mut self,
        _baud: u32,
        _verify_addrs: &[u8],
        _force: bool,
    ) -> Result<SetBaudOutcome, String> {
        Err("set_bus_baud not supported on this MotorBusTransport".to_string())
    }

    fn bus_baud(&self) -> u32 {
        230_400
    }
}

pub type TransparentBridgeFn = Box<dyn FnMut(&[u8], u32) -> Result<Vec<u8>, String> + Send>;
pub type WakePinReadFn = Box<dyn FnMut(&str, &str) -> Result<u8, String> + Send>;
pub type WakePinWriteFn = Box<dyn FnMut(&str, &str, u8) -> Result<(), String> + Send>;

/// Production `k2busd` Unix domain socket transport (`/var/run/k2busd.sock`)
/// paired with optional `nozzle_mcu` `transparent_send` and MCU wake-pin GPIO callbacks.
pub struct K2BusdSocketTransport {
    pub socket_path: PathBuf,
    pub e_bridge: Option<TransparentBridgeFn>,
    pub wake_pin_reader: Option<WakePinReadFn>,
    pub wake_pin_writer: Option<WakePinWriteFn>,
}

impl K2BusdSocketTransport {
    pub fn new(socket_path: impl Into<PathBuf>) -> Self {
        Self {
            socket_path: socket_path.into(),
            e_bridge: None,
            wake_pin_reader: None,
            wake_pin_writer: None,
        }
    }

    pub fn with_e_bridge(mut self, bridge: TransparentBridgeFn) -> Self {
        self.e_bridge = Some(bridge);
        self
    }

    pub fn with_wake_pin_bridge(
        mut self,
        reader: WakePinReadFn,
        writer: WakePinWriteFn,
    ) -> Self {
        self.wake_pin_reader = Some(reader);
        self.wake_pin_writer = Some(writer);
        self
    }
}

impl MotorBusTransport for K2BusdSocketTransport {
    fn rs485_xfer(
        &mut self,
        addr: u8,
        payload: &[u8],
        read_len: usize,
        timeout_ms: u64,
        mode: CheckMode,
        retry: Option<bool>,
    ) -> Result<BusXferOutcome, String> {
        bus_proto::validate_motor_tx_safety(addr, payload)?;
        let reply = ctl_xfer(
            &self.socket_path,
            &CtlXferArgs {
                addr,
                payload_hex: bus_proto::encode_hex(payload),
                read_len,
                timeout_ms,
                mode,
                retry,
                force: true,
            },
        )?;
        if reply.get("suppressed").and_then(Value::as_bool) == Some(true) {
            return Ok(BusXferOutcome {
                suppressed: true,
                ..Default::default()
            });
        }
        if reply.get("ok").and_then(Value::as_bool) != Some(true) {
            let err = reply
                .get("error")
                .and_then(Value::as_str)
                .unwrap_or("k2busd xfer failed");
            return Err(format!("Motor bus: k2busd: {err}"));
        }
        let resp_hex = reply.get("resp").and_then(Value::as_str).unwrap_or("");
        let resp = bus_proto::decode_hex(resp_hex)?;
        let mut rejects = Vec::new();
        if let Some(arr) = reply.get("rejects").and_then(Value::as_array) {
            for item in arr {
                if let Some(s) = item.as_str() {
                    match s {
                        "crc" => rejects.push(RejectReason::Crc),
                        "len" => rejects.push(RejectReason::Len),
                        "addr" => rejects.push(RejectReason::Addr),
                        "func" => rejects.push(RejectReason::Func),
                        _ => {}
                    }
                }
            }
        }
        Ok(BusXferOutcome {
            resp,
            rejects,
            retried: reply.get("retried").and_then(Value::as_bool).unwrap_or(false),
            read_failed: reply
                .get("read_failed")
                .and_then(Value::as_bool)
                .unwrap_or(false),
            suppressed: false,
        })
    }

    fn set_quiet(&mut self, quiet: bool, ttl_ms: Option<u64>) {
        let _ = ctl_quiet(&self.socket_path, quiet, ttl_ms);
    }

    fn configure_monitor(&mut self, cfg: &Value) -> bool {
        ctl_configure_monitor(&self.socket_path, cfg)
            .ok()
            .and_then(|v| v.get("ok").and_then(Value::as_bool))
            == Some(true)
    }

    fn get_monitor(&mut self) -> Option<Value> {
        let reply = ctl_monitor(&self.socket_path).ok()?;
        if reply.get("ok").and_then(Value::as_bool) == Some(true) {
            Some(reply)
        } else {
            None
        }
    }

    fn has_e_bridge(&self) -> bool {
        self.e_bridge.is_some()
    }

    fn e_transparent_send(&mut self, write: &[u8], timeout_ms: u32) -> Result<Vec<u8>, String> {
        match self.e_bridge.as_mut() {
            Some(cb) => cb(write, timeout_ms),
            None => Err("no extruder transparent bridge configured".to_string()),
        }
    }

    fn read_wake_pin(&mut self, chip: &str, pin: &str) -> Result<u8, String> {
        match self.wake_pin_reader.as_mut() {
            Some(cb) => cb(chip, pin),
            None => Err(format!(
                "wake-pin GPIO query_gpio_status not wired on K2BusdSocketTransport for {chip}:{pin}"
            )),
        }
    }

    fn set_wake_pin(&mut self, chip: &str, pin: &str, level: u8) -> Result<(), String> {
        match self.wake_pin_writer.as_mut() {
            Some(cb) => cb(chip, pin, level & 1),
            None => Err(format!(
                "wake-pin GPIO update_digital_out not wired on K2BusdSocketTransport for {chip}:{pin}"
            )),
        }
    }

    fn set_bus_baud(
        &mut self,
        baud: u32,
        verify_addrs: &[u8],
        force: bool,
    ) -> Result<SetBaudOutcome, String> {
        let reply = ctl_set_baud(&self.socket_path, baud, force, verify_addrs)?;
        if reply.get("ok").and_then(Value::as_bool) != Some(true) {
            let err = reply
                .get("error")
                .and_then(Value::as_str)
                .unwrap_or("k2busd set_baud failed");
            return Err(err.to_string());
        }
        serde_json::from_value::<SetBaudOutcome>(reply)
            .map_err(|e| format!("invalid set_baud reply: {e}"))
    }
}

/// Zero-IPC in-process `k2busd` transport sharing `Arc<BusController<LazySerial>>` directly
/// across `CPU1` (`k2klippy`) and `CPU0` (`k2busd-mon`) with wait-free `ArcSwap` monitor reads,
/// zero Unix socket syscalls, zero hex string conversions, and zero JSON serialization.
pub struct K2BusdInProcessTransport {
    pub bus: Arc<BusController<LazySerial>>,
    pub e_bridge: Option<TransparentBridgeFn>,
    pub wake_pin_reader: Option<WakePinReadFn>,
    pub wake_pin_writer: Option<WakePinWriteFn>,
}

impl K2BusdInProcessTransport {
    pub fn new(bus: Arc<BusController<LazySerial>>) -> Self {
        Self {
            bus,
            e_bridge: None,
            wake_pin_reader: None,
            wake_pin_writer: None,
        }
    }

    pub fn with_e_bridge(mut self, bridge: TransparentBridgeFn) -> Self {
        self.e_bridge = Some(bridge);
        self
    }

    pub fn with_wake_pin_bridge(
        mut self,
        reader: WakePinReadFn,
        writer: WakePinWriteFn,
    ) -> Self {
        self.wake_pin_reader = Some(reader);
        self.wake_pin_writer = Some(writer);
        self
    }
}

impl MotorBusTransport for K2BusdInProcessTransport {
    fn rs485_xfer(
        &mut self,
        addr: u8,
        payload: &[u8],
        read_len: usize,
        timeout_ms: u64,
        mode: CheckMode,
        retry: Option<bool>,
    ) -> Result<BusXferOutcome, String> {
        bus_proto::validate_motor_tx_safety(addr, payload)?;
        let out = self
            .bus
            .xfer(XferParams {
                addr,
                payload: payload.to_vec(),
                read_len,
                timeout_ms,
                mode,
                retry,
                force: true,
                background: false,
            })
            .map_err(|e| format!("Motor bus: k2busd: {e}"))?;
        if out.suppressed {
            return Ok(BusXferOutcome {
                suppressed: true,
                ..Default::default()
            });
        }
        Ok(BusXferOutcome {
            resp: out.resp,
            rejects: out.rejects,
            retried: out.retried,
            read_failed: out.read_failed,
            suppressed: false,
        })
    }

    fn set_quiet(&mut self, quiet: bool, ttl_ms: Option<u64>) {
        let _ = self.bus.set_quiet(quiet, ttl_ms);
    }

    fn configure_monitor(&mut self, cfg: &Value) -> bool {
        let Ok(patch) = serde_json::from_value::<MonitorConfigPatch>(cfg.clone()) else {
            return false;
        };
        self.bus.configure_monitor(patch).is_ok()
    }

    fn configure_monitor_typed(&mut self, patch: MonitorConfigPatch) -> Option<bool> {
        Some(self.bus.configure_monitor(patch).is_ok())
    }

    fn get_monitor(&mut self) -> Option<Value> {
        serde_json::to_value(self.bus.get_monitor_lockfree()).ok()
    }

    fn get_monitor_typed(&mut self) -> Option<MonitorSnapshot> {
        Some(self.bus.get_monitor_lockfree())
    }

    fn has_e_bridge(&self) -> bool {
        self.e_bridge.is_some()
    }

    fn e_transparent_send(&mut self, write: &[u8], timeout_ms: u32) -> Result<Vec<u8>, String> {
        match self.e_bridge.as_mut() {
            Some(cb) => cb(write, timeout_ms),
            None => Err("no extruder transparent bridge configured".to_string()),
        }
    }

    fn read_wake_pin(&mut self, chip: &str, pin: &str) -> Result<u8, String> {
        match self.wake_pin_reader.as_mut() {
            Some(cb) => cb(chip, pin),
            None => Err(format!(
                "wake-pin GPIO query_gpio_status not wired on K2BusdInProcessTransport for {chip}:{pin}"
            )),
        }
    }

    fn set_wake_pin(&mut self, chip: &str, pin: &str, level: u8) -> Result<(), String> {
        match self.wake_pin_writer.as_mut() {
            Some(cb) => cb(chip, pin, level & 1),
            None => Err(format!(
                "wake-pin GPIO update_digital_out not wired on K2BusdInProcessTransport for {chip}:{pin}"
            )),
        }
    }

    fn set_bus_baud(
        &mut self,
        baud: u32,
        verify_addrs: &[u8],
        force: bool,
    ) -> Result<SetBaudOutcome, String> {
        self.bus.set_bus_baud(baud, verify_addrs, force)
    }

    fn bus_baud(&self) -> u32 {
        self.bus.active_baud()
    }
}

pub const GET_LABELS: &[(u8, &str)] = &[
    (GET_RESERVED, "reserved"),
    (GET_POS_REF, "pos_ref"),
    (GET_SPD_REF, "spd_ref"),
    (GET_ID_REF, "id_ref"),
    (GET_IQ_REF, "iq_ref"),
    (GET_POS_FDB, "position"),
    (GET_SPD_FDB, "speed"),
    (GET_ID_FDB, "id"),
    (GET_IQ_FDB, "iq"),
    (GET_IA_FDB, "ia"),
    (GET_IB_FDB, "ib"),
    (GET_STEP_PULSE_CNT, "step_cnt"),
    (GET_CTRL_STATE, "ctrl_state"),
    (GET_EN_PIN_PB5, "en_pin"),
    (GET_ZAZEN_ACTIVE, "zazen"),
    (GET_ENCODER_RAW_15B, "enc_raw"),
    (GET_ENCODER_POS, "enc_pos"),
    (GET_MCU_TEMP, "mcu_temp"),
    (GET_VBUS, "vbus"),
];

pub fn lookup_get_label(index: u8) -> &'static str {
    bus_proto::lookup_get_label(index)
}

// ============================================================================
// Section 1: Closed-Loop FOC Servo Motor Manager (`k2_motor_proto` + `k2_motor_bus`)
// ============================================================================

pub const FUNC_ENCODER_CALIBRATE: u8 = 0x03;
pub const FUNC_ELEC_OFFSET_CALIBRATE: u8 = 0x04;
pub const FUNC_READ_ADDR: u8 = 0x0E;
pub const FUNC_STALL_MODE: u8 = 0x11;

pub const CALIBRATION_OK_OFFSET: u8 = 0x01;
pub const CALIBRATION_OK_ENCODER: u8 = 0x0C;
pub const CALIBRATION_PROGRESS_ENCODER: u8 = 0xC0;
pub const CALIBRATION_NEAR_ZERO: f64 = 0.15;
pub const MCU_TEMP_MAX: f64 = 115.0;

pub const GET_POSITION: u8 = GET_POS_FDB;
pub const GET_SPEED: u8 = GET_SPD_FDB;
pub const GET_ID: u8 = GET_ID_FDB;
pub const GET_IQ: u8 = GET_IQ_FDB;

pub const WAKE_PAYLOAD: [u8; 3] = [0x00, 0x0E, 0x01];
pub const HANDSHAKE_PAYLOAD: [u8; 3] = [0x00, 0x0E, 0x02];
pub const STATUS_PAYLOAD: [u8; 3] = [0x00, 0x0C, 0x0B];
pub const CLEAR_ERRORS_PAYLOAD: [u8; 3] = [0x00, 0x0C, 0x05];
pub const SYS_PARAM_APPLY_PAYLOAD: [u8; 3] = [0x00, FUNC_SYS_PARAM, SYS_PARAM_APPLY];
pub const CFS_BOX_STATE_PAYLOAD: [u8; 2] = [0x00, 0xA2];

pub const STARTUP_PARAM_IDS: [u8; 15] = [
    0x09, 0x0A, 0x19, 0x46, 0x56, 0x57, 0x66, 0x67, 0x74, 0x76, 0x77, 0x78, 0x79, 0xBB, 0xBC,
];

/// Complete 49-parameter table from `k2_motor_proto.py` (`mot2_002_081`).
pub const SYS_PARAMS_TABLE: &[(&str, u8, ParamType)] = &[
    ("param_elec_offset", 0x09, ParamType::Float),
    ("param_phase_order_invert", 0x0A, ParamType::Int16),
    ("param_stall_mode", 0x0C, ParamType::Uint16),
    ("param_stall_cur_A", 0x0D, ParamType::Float),
    ("param_stall_pos_err_rad", 0x0E, ParamType::Float),
    ("param_ud_cal_set", 0x14, ParamType::Float),
    ("param_motion_dir", 0x15, ParamType::Float),
    (
        "param_encoder_calibtate_official_ud_cal_set",
        0x17,
        ParamType::Float,
    ),
    ("param_elec_offset_err_deg", 0x19, ParamType::Float),
    ("motor_param_R", 0x29, ParamType::Float),
    ("motor_param_L", 0x2A, ParamType::Float),
    ("motor_param_Ke", 0x2B, ParamType::Float),
    ("controller_param_en_feedforward_idiq", 0x42, ParamType::Uint16),
    ("controller_param_en_feedforward_uduq", 0x43, ParamType::Uint16),
    ("controller_pos_loop_pid_param_kp", 0x46, ParamType::Float),
    ("controller_spd_loop_pid_param_kp", 0x56, ParamType::Float),
    ("controller_spd_loop_pid_param_ki", 0x57, ParamType::Float),
    ("controller_spd_loop_pid_param_kc", 0x59, ParamType::Float),
    ("controller_spd_loop_pid_fal_param_en", 0x5E, ParamType::Uint16),
    ("controller_spd_loop_pid_fal_param_a", 0x5F, ParamType::Float),
    ("controller_spd_loop_pid_fal_param_zoom", 0x61, ParamType::Float),
    ("controller_cur_loop_pid_param_kp", 0x66, ParamType::Float),
    ("controller_cur_loop_pid_param_ki", 0x67, ParamType::Float),
    ("controller_cur_loop_pid_param_kc", 0x69, ParamType::Float),
    ("controller_cur_loop_pid_fal_param_en", 0x6E, ParamType::Uint16),
    ("controller_cur_loop_pid_fal_param_a", 0x6F, ParamType::Float),
    ("controller_cur_loop_pid_fal_param_zoom", 0x71, ParamType::Float),
    ("controller_leso_param_b0k", 0x74, ParamType::Float),
    ("controller_leso_param_z3k", 0x76, ParamType::Float),
    ("controller_leso_param_wp", 0x77, ParamType::Float),
    ("controller_leso_param_ws", 0x78, ParamType::Float),
    ("controller_leso_param_wd", 0x79, ParamType::Float),
    ("controller_fwc_param_en", 0x7A, ParamType::Uint16),
    ("controller_fwc_param_I_max", 0x7B, ParamType::Float),
    ("controller_fwc_param_wm_base", 0x7F, ParamType::Float),
    ("controller_cur_filter_param_en", 0x80, ParamType::Uint16),
    ("controller_cur_filter_param_fc", 0x82, ParamType::Float),
    ("protection_param_protect_en", 0xAD, ParamType::Uint16),
    ("protection_param_prt_peak_cur_A", 0xB3, ParamType::Float),
    ("protection_param_prt_continuous_cur_A", 0xB4, ParamType::Float),
    ("protection_param_prt_continuous_time_s", 0xB5, ParamType::Float),
    ("protection_param_prt_over_speed_rad_s", 0xB6, ParamType::Float),
    ("protection_param_prt_over_speed_time_s", 0xB7, ParamType::Float),
    ("protection_param_prt_track_max_err", 0xBB, ParamType::Float),
    ("protection_param_prt_track_err_time", 0xBC, ParamType::Float),
    ("protection_param_power_voltage_min", 0xBD, ParamType::Float),
    ("protection_param_mcu_temp_max", 0xBE, ParamType::Float),
    ("step_controller_param_subdivision", 0xC8, ParamType::Uint16),
    ("zazen_param_zazen_en", 0xD9, ParamType::Uint16),
    ("zazen_param_zazen_trigger_time_s", 0xDA, ParamType::Float),
    ("zazen_param_zazen_gain_spd_kp", 0xDC, ParamType::Float),
    ("zazen_param_zazen_gain_spd_ki", 0xDD, ParamType::Float),
    ("zazen_param_zazen_gain_cur_kp", 0xDE, ParamType::Float),
    ("zazen_param_zazen_gain_cur_ki", 0xDF, ParamType::Float),
    (
        "protection_param_prt_continuous_clear_time_s",
        0xE3,
        ParamType::Float,
    ),
];

pub fn lookup_sys_param_by_id(pid: u8) -> Option<(&'static str, ParamType)> {
    SYS_PARAMS_TABLE
        .iter()
        .find(|&&(_, id, _)| id == pid)
        .map(|&(name, _, ty)| (name, ty))
}

pub fn lookup_sys_param_by_name(name: &str) -> Result<(&'static str, u8, ParamType), String> {
    let want = name.trim();
    SYS_PARAMS_TABLE
        .iter()
        .find(|&&(n, _, _)| n.eq_ignore_ascii_case(want))
        .copied()
        .ok_or_else(|| format!("unknown motor param {name:?}"))
}

pub fn build_sys_param_read(pid: u8) -> [u8; 4] {
    [0x00, FUNC_SYS_PARAM, SYS_PARAM_READ, pid]
}

pub fn build_sys_param_write(
    pid: u8,
    value: f64,
    vtype: ParamType,
) -> Result<Vec<u8>, String> {
    if BLOCKED_WRITE_PARAM_IDS.contains(&pid) {
        let name = lookup_sys_param_by_id(pid)
            .map(|(n, _)| n.to_string())
            .unwrap_or_else(|| format!("0x{pid:02x}"));
        return Err(format!(
            "writing motor param 0x{pid:02x} ({name}) is blocked for safety"
        ));
    }
    if !value.is_finite() {
        return Err("motor param value must be finite".to_string());
    }
    let raw = match vtype {
        ParamType::Float => (value as f32).to_le_bytes().to_vec(),
        ParamType::Int16 => {
            let i = i16::try_from(value.round() as i64)
                .map_err(|_| format!("value {value} out of range for int16_t"))?;
            i.to_le_bytes().to_vec()
        }
        ParamType::Uint16 => {
            let u = u16::try_from(value.round() as i64)
                .map_err(|_| format!("value {value} out of range for uint16_t"))?;
            u.to_le_bytes().to_vec()
        }
        ParamType::Int32 => {
            let i = i32::try_from(value.round() as i64)
                .map_err(|_| format!("value {value} out of range for int32_t"))?;
            i.to_le_bytes().to_vec()
        }
        ParamType::Uint32 => {
            let u = u32::try_from(value.round() as i64)
                .map_err(|_| format!("value {value} out of range for uint32_t"))?;
            u.to_le_bytes().to_vec()
        }
    };
    let mut out = Vec::with_capacity(4 + raw.len());
    out.extend_from_slice(&[0x00, FUNC_SYS_PARAM, SYS_PARAM_WRITE, pid]);
    out.extend_from_slice(&raw);
    bus_proto::validate_motor_tx_safety(0x81, &out)?;
    Ok(out)
}

pub fn is_near_zero_calibration(value: Option<f64>) -> bool {
    match value {
        Some(v) => v.abs() <= CALIBRATION_NEAR_ZERO + 1e-6,
        None => false,
    }
}

pub fn is_extruder_bus_signature(r_ohm: Option<f64>, ke: Option<f64>) -> bool {
    match (r_ohm, ke) {
        (Some(r), Some(k)) => (r - 0.78).abs() <= 1e-3 && (k - 0.098_676_056).abs() <= 1e-3,
        _ => false,
    }
}

pub fn describe_protection(det: &ProtectionDetail) -> String {
    let mut parts = Vec::new();
    if !det.errors.is_empty() {
        parts.push(det.errors.join(", "));
    }
    if !det.warnings.is_empty() {
        parts.push(format!("warning: {}", det.warnings.join(", ")));
    }
    let mut flags = Vec::new();
    if det.stalled {
        flags.push("stall");
    }
    if det.faulted {
        flags.push("error");
    }
    if det.warned {
        flags.push("warning");
    }
    if !flags.is_empty() && det.errors.is_empty() && det.warnings.is_empty() {
        parts.push(format!("status latch {}", flags.join("/")));
    }
    let unknown = det.status & !0x07;
    if unknown != 0 {
        parts.push(format!("unknown status bits 0x{unknown:02x}"));
    }
    if parts.is_empty() {
        "ok".to_string()
    } else {
        parts.join("; ")
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct OffsetCalibResult {
    pub status_code: Option<u8>,
    pub ok: bool,
    pub max_deviation_deg: Option<f64>,
    pub mean_pulse: Option<f64>,
}

pub fn decode_offset_calibration(payload: &[u8]) -> OffsetCalibResult {
    let status_code = payload.first().copied();
    let (max_deviation_deg, mean_pulse) = if payload.len() >= 9 {
        let dev = f32::from_le_bytes(payload[1..5].try_into().unwrap()) as f64;
        let pulse = f32::from_le_bytes(payload[5..9].try_into().unwrap()) as f64;
        (Some(dev), Some(pulse))
    } else {
        (None, None)
    };
    OffsetCalibResult {
        status_code,
        ok: status_code == Some(CALIBRATION_OK_OFFSET),
        max_deviation_deg,
        mean_pulse,
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EncoderCalibResult {
    pub result_code: Option<u8>,
    pub ok: bool,
    pub in_progress: bool,
}

pub fn decode_encoder_calibration(payload: &[u8]) -> EncoderCalibResult {
    let result_code = payload.first().copied();
    EncoderCalibResult {
        result_code,
        ok: result_code == Some(CALIBRATION_OK_ENCODER),
        in_progress: result_code == Some(CALIBRATION_PROGRESS_ENCODER),
    }
}

/// `temperature_sensor motor_<axis>_mcu` status object for Mainsail / HelixScreen graphs.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MotorMcuTempSensor {
    pub name: String,
    pub temperature: f64,
    pub measured_min_temp: f64,
    pub measured_max_temp: f64,
}

impl MotorMcuTempSensor {
    pub fn new(axis: &str) -> Self {
        Self {
            name: format!("motor_{axis}_mcu"),
            temperature: 0.0,
            measured_min_temp: 99_999_999.0,
            measured_max_temp: 0.0,
        }
    }

    pub fn object_name(&self) -> String {
        format!("temperature_sensor {}", self.name)
    }

    pub fn note(&mut self, temp: f64) {
        self.temperature = temp;
        if temp != 0.0 {
            self.measured_min_temp = self.measured_min_temp.min(temp);
            self.measured_max_temp = self.measured_max_temp.max(temp);
        }
    }

    pub fn get_status(&self) -> Value {
        json!({
            "temperature": round2(self.temperature),
            "measured_min_temp": round2(self.measured_min_temp),
            "measured_max_temp": round2(self.measured_max_temp),
        })
    }
}

fn round1(v: f64) -> f64 {
    (v * 10.0).round() / 10.0
}

fn round2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

#[derive(Debug, Clone)]
pub struct WakePinSpec {
    pub label: String,
    pub chip: String,
    pub pin: String,
    pub level: u8,
}

impl WakePinSpec {
    pub fn parse(spec: &str) -> Result<Self, String> {
        let (lhs, rhs) = spec
            .split_once('=')
            .ok_or_else(|| format!("invalid wake_pin {spec:?} (expected [chip:]pin=0|1)"))?;
        let label = lhs.trim().to_string();
        let (chip, pin) = match label.split_once(':') {
            Some((c, p)) => (c.trim().to_string(), p.trim().to_string()),
            None => ("mcu".to_string(), label.clone()),
        };
        let level: u8 = rhs
            .trim()
            .parse::<u8>()
            .map_err(|_| format!("invalid wake_pin level in {spec:?}"))?;
        if level > 1 {
            return Err(format!("wake_pin level must be 0 or 1 in {spec:?}"));
        }
        Ok(Self {
            label,
            chip,
            pin,
            level,
        })
    }
}

#[derive(Debug, Clone)]
pub struct ParamOverrideSpec {
    pub pid: u8,
    pub name: String,
    pub vtype: ParamType,
    pub target: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GuardMode {
    Off,
    Warn,
    Abort,
}

#[derive(Debug, Clone)]
pub struct K2MotorBusConfig {
    pub init_motors: bool,
    pub wake_delay_s: f64,
    pub bus_motors: Vec<(String, u8)>,
    pub extruder_addrs: Vec<u8>,
    pub extruder_motor_mcu: Option<String>,
    pub wake_pins: Vec<WakePinSpec>,
    pub cfs_detect: bool,
    pub cfs_addr: u8,
    pub cfs_uniid: Option<[u8; 12]>,
    pub reply_check: CheckMode,
    pub stall_mode_check: GuardMode,
    pub homing_fault_check: GuardMode,
    pub console_frames: bool,
    pub temp_poll_interval_s: f64,
    pub temp_warn_c: f64,
    pub mcu_temperature_sensors: Vec<String>,
    pub param_overrides: BTreeMap<String, Vec<ParamOverrideSpec>>,
    /// Target active RS-485 bus baud (`230400`, `625000`, or `1250000`). Automatically skipped
    /// (staying at `230400`) whenever a stock CFS hub or non-open-source node is detected.
    pub active_baud: u32,
    /// RS-485 baud used during deep idle standby (`230400` lets FOC drives enter `6 MHz HSE` `-12.7 C` standby).
    pub idle_baud: u32,
}

impl Default for K2MotorBusConfig {
    fn default() -> Self {
        Self {
            init_motors: true,
            wake_delay_s: 2.2,
            bus_motors: vec![
                ("x".into(), 0x81),
                ("y".into(), 0x82),
                ("z".into(), 0x83),
                ("z1".into(), 0x84),
            ],
            extruder_addrs: vec![0x85, 0x81],
            extruder_motor_mcu: Some("nozzle_mcu".into()),
            wake_pins: vec![
                WakePinSpec::parse("PB9=0").unwrap(),
                WakePinSpec::parse("PB10=0").unwrap(),
                WakePinSpec::parse("PB7=1").unwrap(),
                WakePinSpec::parse("PB8=0").unwrap(),
                WakePinSpec::parse("PB5=0").unwrap(),
                WakePinSpec::parse("PB6=1").unwrap(),
                WakePinSpec::parse("PA1=1").unwrap(),
                WakePinSpec::parse("PB15=1").unwrap(),
                WakePinSpec::parse("nozzle_mcu:PB4=0").unwrap(),
                WakePinSpec::parse("nozzle_mcu:PB5=0").unwrap(),
            ],
            cfs_detect: true,
            cfs_addr: 1,
            cfs_uniid: None,
            reply_check: CheckMode::Strict,
            stall_mode_check: GuardMode::Warn,
            homing_fault_check: GuardMode::Off,
            console_frames: false,
            temp_poll_interval_s: 15.0,
            temp_warn_c: 100.0,
            mcu_temperature_sensors: vec![
                "x".into(),
                "y".into(),
                "z".into(),
                "z1".into(),
                "e".into(),
            ],
            param_overrides: BTreeMap::new(),
            active_baud: 1_250_000,
            idle_baud: 230_400,
        }
    }
}

fn parse_guard_mode(raw: &str, key: &str) -> Result<GuardMode, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "off" => Ok(GuardMode::Off),
        "warn" => Ok(GuardMode::Warn),
        "abort" => Ok(GuardMode::Abort),
        _ => Err(format!(
            "k2_motor_bus: {key}={raw:?} must be off, warn, or abort"
        )),
    }
}

fn parse_check_mode(raw: &str) -> Result<CheckMode, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "strict" => Ok(CheckMode::Strict),
        "off" => Ok(CheckMode::Off),
        _ => Err(format!(
            "k2_motor_bus: reply_check={raw:?} must be strict or off"
        )),
    }
}

impl K2MotorBusConfig {
    /// Parse `[k2_motor_bus]` from a loaded `KlipperConfig`, matching `k2_motor_bus.py:410-620` 1:1.
    pub fn from_klipper_config(cfg: &crate::config::KlipperConfig) -> Result<Self, String> {
        const SEC: &str = "k2_motor_bus";
        if !cfg.has_section(SEC) {
            return Ok(Self::default());
        }
        let init_motors = cfg
            .get_bool_or(SEC, "init_motors", false)
            .map_err(|e| e.to_string())?;
        let wake_delay_s = cfg
            .get_f64_or(SEC, "wake_delay", 2.2)
            .map_err(|e| e.to_string())?;
        if wake_delay_s < 0.0 {
            return Err("k2_motor_bus: wake_delay must be >= 0".to_string());
        }

        let bus_motors = if cfg.has_option(SEC, "bus_motors") {
            let items = cfg
                .get_str_list(SEC, "bus_motors")
                .map_err(|e| e.to_string())?;
            let mut motors = Vec::with_capacity(items.len());
            let mut seen = Vec::new();
            for item in items {
                let (name_raw, addr_raw) = item.split_once('=').ok_or_else(|| {
                    format!("bus_motors: invalid entry {item:?} (expected name=addr)")
                })?;
                let name = name_raw.trim().to_ascii_lowercase();
                if name.is_empty() || name == "e" || seen.contains(&name) {
                    return Err("bus_motors: names must be unique and not e".to_string());
                }
                let addr_i = parse_int_auto(addr_raw.trim())?;
                let addr = u8::try_from(addr_i)
                    .map_err(|_| format!("bus_motors: {name} address {addr_i} out of range"))?;
                if !(0x81..=0x8F).contains(&addr) {
                    return Err(format!(
                        "bus_motors: {name} address 0x{addr:02x} is outside 0x81-0x8f"
                    ));
                }
                seen.push(name.clone());
                motors.push((name, addr));
            }
            if motors.is_empty() {
                return Err("bus_motors: at least one bus motor is required".to_string());
            }
            motors
        } else {
            vec![("x".into(), 0x81), ("y".into(), 0x82)]
        };

        let extruder_addrs = if cfg.has_option(SEC, "extruder_addr") {
            let items = cfg
                .get_str_list(SEC, "extruder_addr")
                .map_err(|e| e.to_string())?;
            let mut out = Vec::new();
            for item in items {
                let addr_i = parse_int_auto(item.trim())?;
                let addr = u8::try_from(addr_i)
                    .map_err(|_| format!("extruder_addr: {addr_i} out of range 0..255"))?;
                out.push(addr);
            }
            if out.is_empty() {
                vec![0x81]
            } else {
                out
            }
        } else {
            vec![0x81]
        };

        let extruder_motor_mcu = cfg
            .get_raw(SEC, "extruder_motor_mcu")
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(str::to_string);

        let mut wake_pins = Vec::new();
        if cfg.has_option(SEC, "wake_pins") {
            for spec in cfg
                .get_str_list(SEC, "wake_pins")
                .map_err(|e| e.to_string())?
            {
                wake_pins.push(WakePinSpec::parse(&spec)?);
            }
        }

        let cfs_addr_i = cfg
            .get_int_or(SEC, "cfs_addr", 1)
            .map_err(|e| e.to_string())?;
        if !(1..=127).contains(&cfs_addr_i) {
            return Err("k2_motor_bus: cfs_addr must be between 1 and 127".to_string());
        }
        let cfs_addr = cfs_addr_i as u8;

        let cfs_uniid = match cfg.get_raw(SEC, "cfs_uniid") {
            Some(raw) if !raw.trim().is_empty() => {
                let hex_clean: String = raw.chars().filter(|c| !c.is_whitespace()).collect();
                let bytes = bus_proto::decode_hex(&hex_clean)?;
                if bytes.len() != 12 {
                    return Err(format!(
                        "k2_motor_bus: cfs_uniid must decode to 12 bytes (got {})",
                        bytes.len()
                    ));
                }
                let mut arr = [0u8; 12];
                arr.copy_from_slice(&bytes);
                Some(arr)
            }
            _ => None,
        };

        let cfs_detect = cfg
            .get_bool_or(SEC, "cfs_detect", true)
            .map_err(|e| e.to_string())?;
        let reply_check = parse_check_mode(&cfg.get_str_or(SEC, "reply_check", "strict"))?;
        let stall_mode_check = parse_guard_mode(
            &cfg.get_str_or(SEC, "stall_mode_check", "warn"),
            "stall_mode_check",
        )?;
        let homing_fault_check = parse_guard_mode(
            &cfg.get_str_or(SEC, "homing_fault_check", "off"),
            "homing_fault_check",
        )?;
        let console_frames = cfg
            .get_bool_or(SEC, "console_frames", false)
            .map_err(|e| e.to_string())?;

        let mut temp_poll_interval_s = cfg
            .get_f64_or(SEC, "temp_poll_interval", 0.0)
            .map_err(|e| e.to_string())?;
        if temp_poll_interval_s < 0.0 || (temp_poll_interval_s > 0.0 && temp_poll_interval_s < 5.0)
        {
            return Err("k2_motor_bus: temp_poll_interval must be 0 or at least 5".to_string());
        }
        let temp_warn_c = cfg
            .get_f64_or(SEC, "temp_warn", 100.0)
            .map_err(|e| e.to_string())?;
        if !(temp_warn_c > 0.0 && temp_warn_c <= MCU_TEMP_MAX) {
            return Err(format!(
                "k2_motor_bus: temp_warn must be > 0 and <= {MCU_TEMP_MAX}"
            ));
        }

        let mut allowed_axes: Vec<String> = bus_motors.iter().map(|(n, _)| n.clone()).collect();
        if extruder_motor_mcu.is_some() {
            allowed_axes.push("e".to_string());
        }

        let raw_sensors = cfg
            .get_str_or(SEC, "mcu_temperature_sensors", "none")
            .trim()
            .to_ascii_lowercase();
        let mut mcu_temperature_sensors = Vec::new();
        if !raw_sensors.is_empty() && raw_sensors != "none" {
            for part in raw_sensors.split(',') {
                let axis = part.trim();
                if axis.is_empty() {
                    continue;
                }
                if !allowed_axes.iter().any(|a| a == axis) {
                    return Err(format!(
                        "k2_motor_bus: mcu_temperature_sensors: {axis:?} is not one of {}",
                        allowed_axes.join(", ")
                    ));
                }
                if !mcu_temperature_sensors.iter().any(|a| a == axis) {
                    mcu_temperature_sensors.push(axis.to_string());
                }
            }
        }
        if !mcu_temperature_sensors.is_empty() && temp_poll_interval_s == 0.0 {
            temp_poll_interval_s = 15.0;
        }

        let active_baud = cfg
            .get_int_or(SEC, "active_baud", 1_250_000)
            .map_err(|e| e.to_string())? as u32;
        if !matches!(active_baud, 230_400 | 625_000 | 1_250_000) {
            return Err(format!(
                "k2_motor_bus: active_baud={active_baud} must be 230400, 625000, or 1250000"
            ));
        }
        let idle_baud = cfg
            .get_int_or(SEC, "idle_baud", 230_400)
            .map_err(|e| e.to_string())? as u32;
        if !matches!(idle_baud, 230_400 | 625_000 | 1_250_000) {
            return Err(format!(
                "k2_motor_bus: idle_baud={idle_baud} must be 230400, 625000, or 1250000"
            ));
        }

        let mut out = Self {
            init_motors,
            wake_delay_s,
            bus_motors,
            extruder_addrs,
            extruder_motor_mcu,
            wake_pins,
            cfs_detect,
            cfs_addr,
            cfs_uniid,
            reply_check,
            stall_mode_check,
            homing_fault_check,
            console_frames,
            temp_poll_interval_s,
            temp_warn_c,
            mcu_temperature_sensors,
            param_overrides: BTreeMap::new(),
            active_baud,
            idle_baud,
        };

        for axis in &allowed_axes {
            for &(param_name, pid, vtype) in SYS_PARAMS_TABLE {
                let key = format!("{axis}_{param_name}");
                if !cfg.has_option(SEC, &key) {
                    continue;
                }
                if BLOCKED_WRITE_PARAM_IDS.contains(&pid) {
                    return Err(format!(
                        "k2_motor_bus: {key} (0x{pid:02x}) is blocked for safety"
                    ));
                }
                let val = if vtype == ParamType::Float {
                    cfg.get_f64(SEC, &key).map_err(|e| e.to_string())?
                } else {
                    cfg.get_int(SEC, &key).map_err(|e| e.to_string())? as f64
                };
                out.add_param_override(axis, param_name, val)?;
            }
        }

        Ok(out)
    }

    /// Register a RAM-only (`0x06`) motor parameter override, rejecting unknown and blocked safety IDs.
    pub fn add_param_override(
        &mut self,
        axis: &str,
        param_name_or_id: &str,
        value: f64,
    ) -> Result<(), String> {
        let (canonical, pid, vtype) = if let Ok(id) = parse_int_auto(param_name_or_id) {
            let pid = u8::try_from(id).map_err(|_| format!("param id {id} out of range"))?;
            let (name, vt) = lookup_sys_param_by_id(pid)
                .ok_or_else(|| format!("unknown motor param id 0x{pid:02x}"))?;
            (name, pid, vt)
        } else {
            lookup_sys_param_by_name(param_name_or_id)?
        };
        let norm_val = if vtype == ParamType::Float {
            value
        } else {
            value.round()
        };
        let _ = build_sys_param_write(pid, norm_val, vtype)?;
        let list = self
            .param_overrides
            .entry(axis.to_ascii_lowercase())
            .or_default();
        list.retain(|item| item.pid != pid);
        list.push(ParamOverrideSpec {
            pid,
            name: canonical.to_string(),
            vtype,
            target: norm_val,
        });
        list.sort_by_key(|item| item.pid);
        Ok(())
    }
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct BusErrorCounters {
    pub crc: u64,
    pub len: u64,
    pub addr: u64,
    pub func: u64,
    pub retries: u64,
    pub read_failures: u64,
}

#[derive(Debug, Clone)]
pub struct FaultRecord {
    pub detail: ProtectionDetail,
    pub raw_hex: String,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SetSysParamResult {
    pub ok: bool,
    pub op: &'static str,
    pub value: Option<f64>,
    pub applied: bool,
}

fn read_wake_pin_any(
    host: &mut dyn HostAdapter,
    transport: &mut dyn MotorBusTransport,
    chip: &str,
    pin: &str,
) -> Result<u8, String> {
    match host.read_wake_pin(chip, pin) {
        Ok(v) => Ok(v & 1),
        Err(host_err) => transport
            .read_wake_pin(chip, pin)
            .map(|v| v & 1)
            .map_err(|_| host_err),
    }
}

fn set_wake_pin_any(
    host: &mut dyn HostAdapter,
    transport: &mut dyn MotorBusTransport,
    chip: &str,
    pin: &str,
    level: u8,
) -> Result<(), String> {
    match host.set_wake_pin(chip, pin, level & 1) {
        Ok(()) => Ok(()),
        Err(host_err) => transport
            .set_wake_pin(chip, pin, level & 1)
            .map_err(|_| host_err),
    }
}

/// RAII guard restoring every wake pin already driven if a mid-sequence GPIO or bus error occurs.
struct WakePinRestoreGuard<'a> {
    host: &'a mut dyn HostAdapter,
    transport: &'a mut dyn MotorBusTransport,
    touched: Vec<(String, String, u8)>,
}

impl<'a> WakePinRestoreGuard<'a> {
    fn new(host: &'a mut dyn HostAdapter, transport: &'a mut dyn MotorBusTransport) -> Self {
        Self {
            host,
            transport,
            touched: Vec::new(),
        }
    }

    fn set_and_track(
        &mut self,
        chip: &str,
        pin: &str,
        target_level: u8,
        prior_level: u8,
    ) -> Result<(), String> {
        set_wake_pin_any(&mut *self.host, &mut *self.transport, chip, pin, target_level)?;
        self.touched
            .push((chip.to_string(), pin.to_string(), prior_level));
        Ok(())
    }
}

impl Drop for WakePinRestoreGuard<'_> {
    fn drop(&mut self) {
        for (chip, pin, prior_level) in self.touched.drain(..).rev() {
            let _ = set_wake_pin_any(&mut *self.host, &mut *self.transport, &chip, &pin, prior_level);
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MotorWindingParams {
    pub r_ohm: f64,
    pub l_henry: f64,
    pub ke_v_s_rad: f64,
}

impl MotorWindingParams {
    pub fn default_for_axis(axis: &str) -> Self {
        if axis.eq_ignore_ascii_case("e") {
            Self {
                r_ohm: 2.0,
                l_henry: 0.0012,
                ke_v_s_rad: 0.0463,
            }
        } else {
            Self {
                r_ohm: 0.78,
                l_henry: 0.0014,
                ke_v_s_rad: 0.098_676_056,
            }
        }
    }
}

/// Structured live `opcode 0x08` (`10`-byte DMA-safe) telemetry snapshot for one FOC motor.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MotorTelemetrySample {
    pub motor: String,
    pub vbus_v: Option<f64>,
    pub pos_ref_rad: Option<f64>,
    pub pos_fdb_rad: Option<f64>,
    pub pos_err_mrad: Option<f64>,
    pub pos_err_um: Option<f64>,
    pub spd_ref_rad_s: Option<f64>,
    pub spd_fdb_rad_s: Option<f64>,
    pub id_ref_a: Option<f64>,
    pub id_fdb_a: Option<f64>,
    pub iq_ref_a: Option<f64>,
    pub iq_fdb_a: Option<f64>,
    pub ia_fdb_a: Option<f64>,
    pub ib_fdb_a: Option<f64>,
    pub step_pulse_cnt: Option<i64>,
    pub encoder_pos: Option<i64>,
    pub zazen_active: Option<bool>,
    pub driver_enabled: Option<bool>,
    pub mcu_temp_c: Option<f64>,
    pub voltage_margin: Option<VoltageEllipseMargin>,
}

/// Symmetric 3-point timestamped `0x08` cruise tracking sample (`pos_ref(t1), pos_fdb(t2), pos_ref(t3)`),
/// eliminating inter-frame motion bias without using 167-byte `0x15` DMA-overflow frames.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BracketedTrackingSample {
    pub omega_rad_s: f64,
    pub err_rad: f64,
    pub err_um: f64,
    pub lag_ms: f64,
    pub dt_bracket_ms: f64,
}

/// Compact Moonraker-friendly summary of the last `opcode 0x17` (`FOC_TRACE_READ`) capture.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FocTraceStatusEntry {
    pub motor: String,
    pub captured: usize,
    pub decimation: u8,
    pub sample_dt_us: f64,
    pub rms_err_mrad: f64,
    pub max_abs_err_mrad: f64,
    pub rms_err_um: Option<f64>,
    pub max_abs_err_um: Option<f64>,
    pub peak_iq_a: f64,
    pub peak_leso_z3_rad_s2: f64,
    pub peak_v_util_pct: f64,
    pub fwc_samples: usize,
    pub zazen_samples: usize,
}

impl From<&bus_proto::TraceSummaryReport> for FocTraceStatusEntry {
    fn from(r: &bus_proto::TraceSummaryReport) -> Self {
        Self {
            motor: r.motor.clone(),
            captured: r.captured,
            decimation: r.decimation,
            sample_dt_us: r.sample_dt_us,
            rms_err_mrad: r.rms_err_mrad,
            max_abs_err_mrad: r.max_abs_err_mrad,
            rms_err_um: r.rms_err_um,
            max_abs_err_um: r.max_abs_err_um,
            peak_iq_a: r.peak_iq_a,
            peak_leso_z3_rad_s2: r.peak_leso_z3_rad_s2,
            peak_v_util_pct: r.peak_v_util_pct,
            fwc_samples: r.fwc_samples,
            zazen_samples: r.zazen_samples,
        }
    }
}

/// Closed-loop FOC motor bus controller (`[k2_motor_bus]`).
pub struct K2MotorBus {
    pub cfg: K2MotorBusConfig,
    pub motors_ready: bool,
    pub motors: BTreeMap<String, bool>,
    pub extruder_addr: u8,
    pub e_reported_addr: Option<u8>,
    pub e_fw_version: Option<String>,
    pub e_active_baud: u32,
    pub e_last_activity: Option<std::time::Instant>,
    pub cfs_detected: Option<bool>,
    pub cfs_found_uniid: Option<[u8; 12]>,
    pub calibration_warnings: Vec<String>,
    pub param_override_warnings: Vec<String>,
    pub param_overrides_applied: BTreeMap<String, BTreeMap<String, String>>,
    pub last_faults: BTreeMap<String, FaultRecord>,
    pub temps: BTreeMap<String, f64>,
    pub temp_sensors: BTreeMap<String, MotorMcuTempSensor>,
    pub last_telemetry: BTreeMap<String, MotorTelemetrySample>,
    pub last_trace_summary: BTreeMap<String, FocTraceStatusEntry>,
    winding_cache: FxHashMap<String, MotorWindingParams>,
    temp_hot: FxHashMap<String, bool>,
    verified_sys_params: FxHashMap<(String, u8), f64>,
    temp_x_kp: Option<f64>,
    pub stall_armed: bool,
    pub stall_changed: f64,
    pub bus_errors: BusErrorCounters,
    pub monitor_configured: bool,
    pub monitor_wanted: bool,
    pub monitor_idle_standby: bool,
    pub monitor_fault_interval_ms: u64,
    pub monitor_cfs_addr: u8,
    pub monitor_cfs_interval_ms: u64,
    pub monitor_cfs_cmds: Vec<String>,
    pub active_baud: u32,
    pub fast_open_source_bus: bool,
    last_temp_poll_time: Option<f64>,
}

impl K2MotorBus {
    pub fn new(cfg: K2MotorBusConfig) -> Self {
        let extruder_addr = cfg.extruder_addrs.first().copied().unwrap_or(0x81);
        let motors_ready = !cfg.init_motors;
        let cfs_addr = cfg.cfs_addr;
        let mut temp_sensors = BTreeMap::new();
        for axis in &cfg.mcu_temperature_sensors {
            let key = axis.to_ascii_lowercase();
            temp_sensors.insert(key.clone(), MotorMcuTempSensor::new(&key));
        }
        Self {
            cfg,
            motors_ready,
            motors: BTreeMap::new(),
            extruder_addr,
            e_reported_addr: None,
            e_fw_version: None,
            e_active_baud: 230_400,
            e_last_activity: None,
            cfs_detected: None,
            cfs_found_uniid: None,
            calibration_warnings: Vec::new(),
            param_override_warnings: Vec::new(),
            param_overrides_applied: BTreeMap::new(),
            last_faults: BTreeMap::new(),
            temps: BTreeMap::new(),
            temp_sensors,
            last_telemetry: BTreeMap::new(),
            last_trace_summary: BTreeMap::new(),
            winding_cache: FxHashMap::default(),
            temp_hot: FxHashMap::default(),
            verified_sys_params: FxHashMap::default(),
            temp_x_kp: None,
            stall_armed: false,
            stall_changed: 0.0,
            bus_errors: BusErrorCounters::default(),
            monitor_configured: false,
            monitor_wanted: false,
            monitor_idle_standby: false,
            monitor_fault_interval_ms: 0,
            monitor_cfs_addr: cfs_addr,
            monitor_cfs_interval_ms: 0,
            monitor_cfs_cmds: Vec::new(),
            active_baud: 230_400,
            fast_open_source_bus: false,
            last_temp_poll_time: None,
        }
    }

    pub fn motor_names(&self, has_e: bool) -> Vec<String> {
        let mut names: Vec<String> = self.cfg.bus_motors.iter().map(|(n, _)| n.clone()).collect();
        if has_e {
            names.push("e".to_string());
        }
        names
    }

    pub fn motor_addr(&self, name: &str) -> Result<u8, String> {
        let lower = name.trim().to_ascii_lowercase();
        if lower == "e" {
            return Ok(self.extruder_addr);
        }
        self.cfg
            .bus_motors
            .iter()
            .find(|(n, _)| n == &lower)
            .map(|(_, a)| *a)
            .ok_or_else(|| format!("unknown motor {name:?}"))
    }

    pub fn stall_motors(&self) -> Vec<(String, u8)> {
        self.cfg
            .bus_motors
            .iter()
            .filter(|(n, _)| n == "x" || n == "y")
            .cloned()
            .collect()
    }

    fn account_outcome(&mut self, out: &BusXferOutcome) {
        for r in &out.rejects {
            match r {
                RejectReason::Crc => self.bus_errors.crc += 1,
                RejectReason::Len => self.bus_errors.len += 1,
                RejectReason::Addr => self.bus_errors.addr += 1,
                RejectReason::Func => self.bus_errors.func += 1,
            }
        }
        if out.retried {
            self.bus_errors.retries += 1;
        }
        if out.read_failed {
            self.bus_errors.read_failures += 1;
        }
    }

    /// Build & send one RS485 frame, enforcing motor flash/calibration safety guardrails.
    pub fn xfer(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        addr: u8,
        payload: &[u8],
        read_len: usize,
        timeout_s: f64,
        check: Option<bool>,
        retry: Option<bool>,
    ) -> Result<(Vec<u8>, Vec<u8>), String> {
        bus_proto::validate_motor_tx_safety(addr, payload)?;
        let frame = bus_proto::build_frame(addr, payload)?;
        let mode = match check {
            Some(true) => CheckMode::Strict,
            Some(false) => CheckMode::Off,
            None => self.cfg.reply_check,
        };
        let auto_retry =
            retry.unwrap_or_else(|| mode == CheckMode::Strict && bus_proto::is_read_request(addr, payload));
        let timeout_ms = (timeout_s.max(0.02) * 1000.0).round() as u64;
        let out = transport.rs485_xfer(addr, payload, read_len, timeout_ms, mode, Some(auto_retry))?;
        self.account_outcome(&out);
        Ok((frame, out.resp))
    }

    /// Two-stage drain-and-collect transfer across `nozzle_mcu`'s `transparent_send` bridge.
    pub fn e_xfer(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        addr: u8,
        payload: &[u8],
        timeout_ms: u32,
    ) -> Result<(Vec<u8>, Vec<u8>), String> {
        self.e_xfer_opts(transport, addr, payload, timeout_ms, true)
    }

    /// Effective live `nozzle_mcu <-> 022` `USART3` baud, accounting for the mirrored `10.0 s`
    /// bus-silence deadman in both `k2foc-fw` (`022`) and `k2mcu-core` (`TransparentBridge`).
    pub fn effective_e_baud(&self) -> u32 {
        if self.e_active_baud != 230_400
            && self
                .e_last_activity
                .is_some_and(|t| t.elapsed() >= std::time::Duration::from_secs(10))
        {
            230_400
        } else {
            self.e_active_baud
        }
    }

    /// Transfer a single `0xF7` frame across `nozzle_mcu`'s `transparent_send` bridge, optionally
    /// skipping the `2 ms` pre-drain RPC for fast in-print single-frame telemetry/fault reads.
    fn e_xfer_opts(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        addr: u8,
        payload: &[u8],
        timeout_ms: u32,
        pre_drain: bool,
    ) -> Result<(Vec<u8>, Vec<u8>), String> {
        bus_proto::validate_motor_tx_safety(addr, payload)?;
        // Guard the `9.7 s .. 10.2 s` crystal-skew boundary around `022` / `nozzle_mcu`'s `10.0 s`
        // silence deadman so both endpoints are guaranteed cleanly back at `230,400 bps` before TX.
        if self.e_active_baud != 230_400 {
            if let Some(last) = self.e_last_activity {
                let elapsed = last.elapsed();
                if elapsed >= std::time::Duration::from_millis(9_700) {
                    if let Some(rem) = std::time::Duration::from_millis(10_200).checked_sub(elapsed) {
                        std::thread::sleep(rem);
                    }
                    self.e_active_baud = 230_400;
                }
            }
        }
        let frame = bus_proto::build_frame(addr, payload)?;
        if pre_drain {
            let _ = transport.e_transparent_send(&[], 2);
        }
        let mut data = transport.e_transparent_send(&frame, timeout_ms)?;
        let expected_func = bus_proto::request_func(addr, payload);
        if bus_proto::find_reply(&data, addr, expected_func, None)
            .0
            .is_none()
        {
            if let Ok(more) = transport.e_transparent_send(&[], timeout_ms) {
                data.extend_from_slice(&more);
            }
        }
        if !data.is_empty() {
            self.e_last_activity = Some(std::time::Instant::now());
        }
        Ok((frame, data))
    }

    /// Send a validated request to motor `x`, `y`, `z`, `z1`, or `e` (via `nozzle_mcu`).
    pub fn motor_request(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        name: &str,
        payload: &[u8],
        addr_override: Option<u8>,
        timeout_s: f64,
    ) -> Result<(Option<ParsedFrame>, Vec<u8>), String> {
        let lower = name.trim().to_ascii_lowercase();
        let addr = match addr_override {
            Some(a) => a,
            None => self.motor_addr(&lower)?,
        };
        bus_proto::validate_motor_tx_safety(addr, payload)?;
        let func = bus_proto::request_func(addr, payload);
        let raw;
        let candidate: Option<Vec<u8>>;
        if lower == "e" {
            if !transport.has_e_bridge() {
                return Ok((None, Vec::new()));
            }
            let is_read = bus_proto::is_read_request(addr, payload);
            let is_fast_poll = is_read && matches!(func, Some(FUNC_GET) | Some(0x0C));
            let attempts = if is_read { 2 } else { 1 };
            let mut last_raw = Vec::new();
            let mut found = None;
            for attempt in 0..attempts {
                // Fast in-print telemetry/fault reads (`0x08`/`0x0C`) use a 12 ms window on
                // attempt 1 (< 25 ms `nozzle_mcu` serial RTO, vs ~0.65-3 ms motor turnaround)
                // without an extra pre-drain RPC so `nozzle_mcu` never stalls into `Stepper too
                // far in past`; retries and wake/write commands use the full 50 ms window.
                let (timeout_ms, pre_drain) = if is_fast_poll && attempt == 0 {
                    (12u32, false)
                } else {
                    (50u32, true)
                };
                let (_, r) = self.e_xfer_opts(transport, addr, payload, timeout_ms, pre_drain)?;
                let (f, _, _) = bus_proto::find_reply(&r, addr, func, None);
                last_raw = r;
                if f.is_some() {
                    found = f;
                    break;
                }
            }
            raw = last_raw;
            candidate = found;
        } else {
            let (_, resp) = self.xfer(transport, addr, payload, 64, timeout_s, None, None)?;
            candidate = if resp.is_empty() {
                None
            } else {
                Some(resp.clone())
            };
            raw = resp;
        }

        let Some(resp_bytes) = candidate else {
            return Ok((None, raw));
        };
        let Ok(parsed) = bus_proto::parse_frame(&resp_bytes) else {
            return Ok((None, raw));
        };
        if bus_proto::reply_problem(&resp_bytes, addr, func).is_some() {
            return Ok((None, raw));
        }
        Ok((Some(parsed), resp_bytes))
    }

    fn configured_x_kp_override(&self) -> Option<&ParamOverrideSpec> {
        self.cfg
            .param_overrides
            .get("x")?
            .iter()
            .find(|spec| spec.pid == 0x46)
    }

    fn note_verified_sys_param(&mut self, name: &str, pid: u8, value: f64) {
        let lower = name.to_ascii_lowercase();
        self.verified_sys_params.insert((lower.clone(), pid), value);
        if lower == "x" && pid == 0x46 {
            if let Some(ov) = self.configured_x_kp_override() {
                if bus_proto::param_values_match(value, ov.target, ov.vtype) {
                    self.temp_x_kp = None;
                } else {
                    self.temp_x_kp = Some(value);
                }
            } else {
                self.temp_x_kp = None;
            }
        }
    }

    pub fn read_sys_param(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        name: &str,
        pid: u8,
        vtype_opt: Option<ParamType>,
        timeout_s: f64,
    ) -> Result<Option<f64>, String> {
        let vtype = vtype_opt.unwrap_or_else(|| bus_proto::default_param_type(pid));
        let req = build_sys_param_read(pid);
        let (frame_opt, _) = self.motor_request(transport, name, &req, None, timeout_s)?;
        let Some(frame) = frame_opt else {
            return Ok(None);
        };
        match bus_proto::decode_param_f64(&frame.payload, vtype) {
            Ok(val) => {
                self.note_verified_sys_param(name, pid, val);
                Ok(Some(val))
            }
            Err(_) => Ok(None),
        }
    }

    pub fn write_sys_param(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        name: &str,
        pid: u8,
        value: f64,
        vtype_opt: Option<ParamType>,
        timeout_s: f64,
    ) -> Result<bool, String> {
        let vtype = vtype_opt.unwrap_or_else(|| bus_proto::default_param_type(pid));
        let payload = build_sys_param_write(pid, value, vtype)?;
        let lower = name.to_ascii_lowercase();
        self.verified_sys_params.remove(&(lower.clone(), pid));
        let (frame_opt, _) = self.motor_request(transport, &lower, &payload, None, timeout_s)?;
        let Some(frame) = frame_opt else {
            return Ok(false);
        };
        if frame.payload == [SYS_PARAM_UNREADABLE] {
            return Ok(false);
        }
        if lower == "x" && pid == 0x46 {
            if let Some(ov) = self.configured_x_kp_override() {
                if !bus_proto::param_values_match(value, ov.target, ov.vtype) {
                    self.temp_x_kp = Some(value);
                }
            }
        }
        Ok(true)
    }

    pub fn apply_sys_params(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        name: &str,
        timeout_s: f64,
    ) -> Result<bool, String> {
        let (frame_opt, _) =
            self.motor_request(transport, name, &SYS_PARAM_APPLY_PAYLOAD, None, timeout_s)?;
        Ok(frame_opt.is_some())
    }

    /// Write RAM parameter (`00 06 01`), commit (`00 06 03`), and read-back verify (`00 06 02`).
    pub fn set_sys_param(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        name: &str,
        pid: u8,
        value: f64,
        vtype_opt: Option<ParamType>,
        timeout_s: f64,
    ) -> Result<SetSysParamResult, String> {
        let vtype = vtype_opt.unwrap_or_else(|| bus_proto::default_param_type(pid));
        if !self.write_sys_param(transport, name, pid, value, Some(vtype), timeout_s)? {
            return Ok(SetSysParamResult {
                ok: false,
                op: "write_error",
                value: None,
                applied: false,
            });
        }
        let applied = self.apply_sys_params(transport, name, timeout_s)?;
        let verified = self.read_sys_param(transport, name, pid, Some(vtype), timeout_s)?;
        let Some(v) = verified else {
            return Ok(SetSysParamResult {
                ok: false,
                op: "verify_error",
                value: None,
                applied,
            });
        };
        if !bus_proto::param_values_match(v, value, vtype) {
            return Ok(SetSysParamResult {
                ok: false,
                op: "verify_mismatch",
                value: Some(v),
                applied,
            });
        }
        Ok(SetSysParamResult {
            ok: true,
            op: "write",
            value: Some(v),
            applied,
        })
    }

    /// `G6` self-healing: if motor `x` (`0x81`) has a configured `0x46` (`Kp`) override
    /// (e.g. `100.0`) and a temporary homing/cutter-stall write left it at `300.0`,
    /// restore and verify the configured `Kp` automatically on `MOTOR_STALL_MODE DATA=2`.
    pub fn restore_x_kp_if_needed(
        &mut self,
        transport: &mut dyn MotorBusTransport,
    ) -> Result<bool, String> {
        let Some(ov) = self.configured_x_kp_override().cloned() else {
            return Ok(false);
        };
        let cached = self.verified_sys_params.get(&("x".to_string(), 0x46)).copied();
        if self.temp_x_kp.is_none()
            && (cached.is_none()
                || bus_proto::param_values_match(cached.unwrap(), ov.target, ov.vtype))
        {
            return Ok(false);
        }
        let res = self.set_sys_param(transport, "x", 0x46, ov.target, Some(ov.vtype), 0.2)?;
        Ok(res.ok)
    }

    fn apply_param_overrides_for_axis(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        axis: &str,
    ) -> Result<(), String> {
        let Some(specs) = self.cfg.param_overrides.get(axis).cloned() else {
            return Ok(());
        };
        let mut changed = Vec::new();
        let mut applied_ops = BTreeMap::new();
        for spec in &specs {
            let current =
                self.read_sys_param(transport, axis, spec.pid, Some(spec.vtype), 0.2)?;
            let Some(cur) = current else {
                self.param_override_warnings.push(format!(
                    "motor {} param {} (0x{:02x}): read failed",
                    axis.to_ascii_uppercase(),
                    spec.name,
                    spec.pid
                ));
                applied_ops.insert(spec.name.clone(), "read_error".to_string());
                continue;
            };
            if bus_proto::param_values_match(cur, spec.target, spec.vtype) {
                applied_ops.insert(spec.name.clone(), "unchanged".to_string());
                continue;
            }
            if !self.write_sys_param(
                transport,
                axis,
                spec.pid,
                spec.target,
                Some(spec.vtype),
                0.2,
            )? {
                self.param_override_warnings.push(format!(
                    "motor {} param {} (0x{:02x}): write {} failed",
                    axis.to_ascii_uppercase(),
                    spec.name,
                    spec.pid,
                    spec.target
                ));
                applied_ops.insert(spec.name.clone(), "write_error".to_string());
                continue;
            }
            changed.push(spec.clone());
        }

        if !changed.is_empty() {
            let applied = self.apply_sys_params(transport, axis, 0.2)?;
            if !applied {
                self.param_override_warnings.push(format!(
                    "motor {}: param apply (00 06 03) got no reply",
                    axis.to_ascii_uppercase()
                ));
            }
            for spec in changed {
                match self.read_sys_param(transport, axis, spec.pid, Some(spec.vtype), 0.2)? {
                    None => {
                        self.param_override_warnings.push(format!(
                            "motor {} param {} (0x{:02x}): read-back failed after write {}",
                            axis.to_ascii_uppercase(),
                            spec.name,
                            spec.pid,
                            spec.target
                        ));
                        applied_ops.insert(spec.name, "verify_error".to_string());
                    }
                    Some(v) if !bus_proto::param_values_match(v, spec.target, spec.vtype) => {
                        self.param_override_warnings.push(format!(
                            "motor {} param {} (0x{:02x}): read-back {v} != target {}",
                            axis.to_ascii_uppercase(),
                            spec.name,
                            spec.pid,
                            spec.target
                        ));
                        applied_ops.insert(spec.name, "verify_mismatch".to_string());
                    }
                    Some(_) => {
                        applied_ops.insert(spec.name, "write".to_string());
                    }
                }
            }
        }
        self.param_overrides_applied
            .insert(axis.to_string(), applied_ops);
        Ok(())
    }

    /// Execute the full stock wake-up handshake across GPIO wake pins, RS485 bus motors,
    /// and `nozzle_mcu` extruder motor `e` (up to 3 attempts, catching transient errors per pass).
    pub fn wake_motors(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
    ) -> Result<bool, String> {
        let mut last_err: Option<String> = None;
        for _attempt in 0..3 {
            match self.wake_once(host, transport) {
                Ok(true) => {
                    last_err = None;
                    break;
                }
                Ok(false) => {
                    last_err = None;
                }
                Err(e) => {
                    last_err = Some(e);
                }
            }
        }
        self.motors_ready = !self.motors.is_empty() && self.motors.values().all(|&ok| ok);
        for w in self.calibration_warnings.clone() {
            host.respond_raw(&format!("!! Motor check: {w}"));
        }
        for w in self.param_override_warnings.clone() {
            host.respond_raw(&format!("!! Motor param override: {w}"));
        }
        if self.motors_ready {
            self.sync_busd_monitor(transport);
        }
        if let Some(err) = last_err {
            if !self.motors_ready {
                return Err(err);
            }
        }
        Ok(self.motors_ready)
    }

    fn wake_once(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
    ) -> Result<bool, String> {
        self.motors.clear();
        self.calibration_warnings.clear();
        self.param_override_warnings.clear();
        self.param_overrides_applied.clear();
        self.verified_sys_params.clear();
        self.temp_x_kp = None;

        // 1. Snapshot all prior wake-pin levels first, then hold wake pins under an RAII
        //    `WakePinRestoreGuard` so even a mid-sequence GPIO or bus error restores every
        //    touched pin to its exact prior level.
        let wake_pins = self.cfg.wake_pins.clone();
        let mut prior_levels = Vec::with_capacity(wake_pins.len());
        for wp in &wake_pins {
            let prev = read_wake_pin_any(host, transport, &wp.chip, &wp.pin)?;
            prior_levels.push((wp.chip.clone(), wp.pin.clone(), wp.level, prev));
        }
        {
            let mut pin_guard = WakePinRestoreGuard::new(host, transport);
            for (chip, pin, target_level, prior_level) in &prior_levels {
                pin_guard.set_and_track(chip, pin, *target_level, *prior_level)?;
            }
            if !wake_pins.is_empty() {
                pin_guard.host.pause(0.7);
            }
            let _ = self.xfer(
                pin_guard.transport,
                0xFF,
                &WAKE_PAYLOAD,
                64,
                0.05,
                Some(false),
                Some(false),
            );
            if pin_guard.transport.has_e_bridge() {
                let _ = self.e_xfer(pin_guard.transport, 0xFF, &WAKE_PAYLOAD, 20);
            }
            pin_guard.host.pause(self.cfg.wake_delay_s);

            let bus_motors = self.cfg.bus_motors.clone();
            for (name, addr) in &bus_motors {
                let ok = self.handshake_rs485_motor(pin_guard.host, pin_guard.transport, *addr)?;
                self.motors.insert(name.clone(), ok);
            }
        }

        let bus_motors = self.cfg.bus_motors.clone();
        for (name, addr) in &bus_motors {
            if self.motors.get(name) == Some(&true) {
                self.read_startup_params(transport, name, *addr)?;
                self.apply_param_overrides_for_axis(transport, name)?;
            }
        }

        if transport.has_e_bridge() {
            let e_addrs = self.cfg.extruder_addrs.clone();
            let mut e_ok = false;
            for addr in e_addrs {
                if self.handshake_e_motor(host, transport, addr)? {
                    self.extruder_addr = addr;
                    e_ok = true;
                    break;
                }
            }
            self.motors.insert("e".to_string(), e_ok);
            if e_ok {
                let _ = self.read_extruder_addr(transport);
                let _ = self.read_extruder_version(transport);
                let r_ohm =
                    self.read_sys_param(transport, "e", 0x29, Some(ParamType::Float), 0.2)?;
                let ke =
                    self.read_sys_param(transport, "e", 0x2B, Some(ParamType::Float), 0.2)?;
                if is_extruder_bus_signature(r_ohm, ke) {
                    self.calibration_warnings.push(format!(
                        "extruder motor controller reads bus-motor defaults (R={:.2} ohm, Ke={:.4} instead of ~2.0 ohm / 0.0463): check extruder motor firmware",
                        r_ohm.unwrap_or(0.0),
                        ke.unwrap_or(0.0)
                    ));
                }
                self.apply_param_overrides_for_axis(transport, "e")?;
            }
        }

        Ok(!self.motors.is_empty() && self.motors.values().all(|&ok| ok))
    }

    fn handshake_rs485_motor(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
        addr: u8,
    ) -> Result<bool, String> {
        let mut answered = false;
        for _ in 0..3 {
            let (_, resp) = self.xfer(transport, addr, &HANDSHAKE_PAYLOAD, 64, 0.2, None, None)?;
            if let Ok(parsed) = bus_proto::parse_frame(&resp) {
                if parsed.func == FUNC_READ_ADDR && parsed.payload.first() == Some(&addr) {
                    answered = true;
                    break;
                }
            }
            host.pause(0.5);
        }
        if !answered {
            return Ok(false);
        }
        let _ = self.xfer(transport, addr, &STATUS_PAYLOAD, 64, 0.2, None, None);
        let _ = self.xfer(transport, addr, &CLEAR_ERRORS_PAYLOAD, 64, 0.05, Some(false), Some(false));
        let _ = self.xfer(transport, addr, &CLEAR_ERRORS_PAYLOAD, 64, 0.05, Some(false), Some(false));
        Ok(true)
    }

    fn handshake_e_motor(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
        addr: u8,
    ) -> Result<bool, String> {
        let mut answered = false;
        for attempt in 0..3 {
            let (parsed_opt, _) =
                self.motor_request(transport, "e", &HANDSHAKE_PAYLOAD, Some(addr), 0.2)?;
            if let Some(parsed) = parsed_opt {
                if parsed.func == FUNC_READ_ADDR && parsed.payload.first() == Some(&addr) {
                    answered = true;
                    break;
                }
            }
            if attempt == 0 {
                // If `nozzle_mcu` just soft-reset (`FIRMWARE_RESTART` -> `USART3=230.4k`) while
                // `022` was still inside its 10 s `1.25M`/`625k` window, switch `USART3` up via
                // broadcast `0x0D` and immediately broadcast-demote both sides back to `230.4k`.
                for &code in &[2u8, 1u8] {
                    if let (Ok(up), Ok(down)) = (
                        bus_proto::build_frame(0xFF, &[0x00, 0x0D, code, 0xA5, 0x5A]),
                        bus_proto::build_frame(0xFF, &[0x00, 0x0D, 0x00, 0xA5, 0x5A]),
                    ) {
                        let _ = transport.e_transparent_send(&up, 10);
                        let _ = transport.e_transparent_send(&down, 10);
                    }
                }
                self.e_active_baud = 230_400;
            }
            host.pause(0.5);
        }
        if !answered {
            return Ok(false);
        }
        let _ = self.e_xfer(transport, addr, &[0x00, FUNC_STALL_MODE, 0x02], 50);
        let _ = self.e_xfer(transport, addr, &STATUS_PAYLOAD, 50);
        let _ = self.e_xfer(transport, addr, &CLEAR_ERRORS_PAYLOAD, 50);
        let _ = self.e_xfer(transport, addr, &CLEAR_ERRORS_PAYLOAD, 50);
        Ok(true)
    }

    fn read_startup_params(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        name: &str,
        addr: u8,
    ) -> Result<(), String> {
        let mut param09_near_zero = false;
        for &pid in &STARTUP_PARAM_IDS {
            let vtype = bus_proto::default_param_type(pid);
            let val = self.read_sys_param(transport, name, pid, Some(vtype), 0.2)?;
            if pid == 0x09 && is_near_zero_calibration(val) {
                param09_near_zero = true;
            }
        }
        if param09_near_zero {
            self.calibration_warnings.push(format!(
                "motor {} ({addr:02x}) calibration offset (param 09) is near zero: it may not be calibrated",
                name.to_ascii_uppercase()
            ));
        }
        let _ = self.xfer(transport, addr, &SYS_PARAM_APPLY_PAYLOAD, 64, 0.2, None, None);
        Ok(())
    }

    /// Auto-address CFS box on RS485 (`00 a2`, `0xfe: 00 a1 fe fe`, `0xfe: 00 a0 <addr> <uniid>`).
    pub fn address_cfs(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
    ) -> bool {
        if let Some(uniid) = self.cfs_answer(host, transport) {
            self.cfs_detected = Some(true);
            self.cfs_found_uniid = Some(uniid);
            return true;
        }
        for _attempt in 0..2 {
            let mut ids: Vec<[u8; 12]> = Vec::new();
            if let Some(cfg_id) = self.cfg.cfs_uniid {
                ids.push(cfg_id);
            }
            if let Ok((_, resp)) = self.xfer(
                transport,
                0xFE,
                &[0x00, 0xA1, 0xFE, 0xFE],
                64,
                1.0,
                None,
                None,
            ) {
                if let Some((uid, _mode)) = Self::parse_cfs_uniid_reply(&resp, 0xA1) {
                    if !ids.contains(&uid) {
                        ids.push(uid);
                    }
                }
            }
            for uid in ids {
                let mut assign = Vec::with_capacity(15);
                assign.extend_from_slice(&[0x00, 0xA0, self.cfg.cfs_addr]);
                assign.extend_from_slice(&uid);
                let _ = self.xfer(transport, 0xFE, &assign, 64, 0.2, None, None);
                host.pause(0.5);
                if let Some(confirmed_uid) = self.cfs_answer(host, transport) {
                    self.cfs_detected = Some(true);
                    self.cfs_found_uniid = Some(confirmed_uid);
                    return true;
                }
            }
            host.pause(0.5);
        }
        self.cfs_detected = Some(false);
        false
    }

    fn parse_cfs_uniid_reply(resp: &[u8], expected_cmd: u8) -> Option<([u8; 12], u8)> {
        if resp.len() < 20 || !bus_proto::check_crc(resp) {
            return None;
        }
        let p = &resp[3..resp.len() - 1];
        if p.len() < 16 || p[1] != expected_cmd || p[2] != 1 {
            return None;
        }
        let mut uid = [0u8; 12];
        uid.copy_from_slice(&p[4..16]);
        if uid.iter().all(|&b| b == 0) {
            return None;
        }
        Some((uid, p[3]))
    }

    fn cfs_answer(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
    ) -> Option<[u8; 12]> {
        let (_, resp) = self
            .xfer(
                transport,
                self.cfg.cfs_addr,
                &CFS_BOX_STATE_PAYLOAD,
                64,
                0.2,
                None,
                None,
            )
            .ok()?;
        let (uid, mode) = Self::parse_cfs_uniid_reply(&resp, 0xA2)?;
        if mode == 1 {
            // CFS still in bootloader: broadcast `00 0b 01` start-app and re-check after 2s.
            let _ = self.xfer(
                transport,
                0xFF,
                &[0x00, 0x0B, 0x01],
                64,
                0.05,
                Some(false),
                Some(false),
            );
            host.pause(2.0);
            let (_, resp2) = self
                .xfer(
                    transport,
                    self.cfg.cfs_addr,
                    &CFS_BOX_STATE_PAYLOAD,
                    64,
                    0.2,
                    None,
                    None,
                )
                .ok()?;
            let (uid2, mode2) = Self::parse_cfs_uniid_reply(&resp2, 0xA2)?;
            if mode2 == 1 {
                return None;
            }
            return Some(uid2);
        }
        Some(uid)
    }

    pub fn sync_busd_monitor(&mut self, transport: &mut dyn MotorBusTransport) -> bool {
        let base_temp_interval_ms = if self.cfg.temp_poll_interval_s > 0.0 && self.motors_ready {
            (self.cfg.temp_poll_interval_s * 1000.0).round() as u64
        } else {
            0
        };
        let (fault_interval_ms, temp_interval_ms) = if self.monitor_idle_standby {
            // Deep idle standby: pause 3 s fault wakeups on idle POWER_SAVE FOC drives and
            // stretch motor temperature polling to >= 60 s to keep RS-485 bus quiet.
            let idle_temp_ms = if base_temp_interval_ms > 0 {
                base_temp_interval_ms.max(60_000)
            } else {
                0
            };
            (0, idle_temp_ms)
        } else {
            (self.monitor_fault_interval_ms, base_temp_interval_ms)
        };
        let cfs_addr = self.monitor_cfs_addr;
        let cfs_interval_ms = self.monitor_cfs_interval_ms;
        let enabled = fault_interval_ms > 0
            || temp_interval_ms > 0
            || (cfs_interval_ms > 0 && !self.monitor_cfs_cmds.is_empty());
        let typed_patch = MonitorConfigPatch {
            enabled: Some(enabled),
            motors: Some(
                self.cfg
                    .bus_motors
                    .iter()
                    .map(|(n, a)| MonitorMotorSpec {
                        name: n.clone(),
                        addr: *a,
                    })
                    .collect(),
            ),
            fault_interval_ms: Some(fault_interval_ms),
            temp_interval_ms: Some(temp_interval_ms),
            cfs_addr: Some(cfs_addr),
            cfs_interval_ms: Some(cfs_interval_ms),
            cfs_cmds: Some(self.monitor_cfs_cmds.clone()),
            cfs_grace_ms: None,
            cfs_suppress_ms: None,
            poll_timeout_ms: None,
        };
        let ok = if let Some(typed_ok) = transport.configure_monitor_typed(typed_patch) {
            typed_ok
        } else {
            let motors: Vec<Value> = self
                .cfg
                .bus_motors
                .iter()
                .map(|(n, a)| json!({"name": n, "addr": *a}))
                .collect();
            transport.configure_monitor(&json!({
                "enabled": enabled,
                "motors": motors,
                "fault_interval_ms": fault_interval_ms,
                "temp_interval_ms": temp_interval_ms,
                "cfs_addr": cfs_addr,
                "cfs_interval_ms": cfs_interval_ms,
                "cfs_cmds": self.monitor_cfs_cmds,
            }))
        };
        self.monitor_wanted = true;
        self.monitor_configured = ok && enabled;
        ok
    }

    /// Attempt dynamic RS-485 bus baud promotion/demotion (`230400`/`625000`/`1250000` bps).
    /// Automatically refuses promotion above `230,400 bps` when a stock CFS hub is present unless
    /// `force == true`, and keeps `self.active_baud` synchronized with `k2busd`.
    pub fn set_bus_baud(
        &mut self,
        host: Option<&mut dyn HostAdapter>,
        transport: &mut dyn MotorBusTransport,
        target_baud: u32,
        force: bool,
    ) -> Result<SetBaudOutcome, String> {
        if target_baud != 230_400 && !force && self.cfs_detected == Some(true) {
            return Err("stock CFS detected on RS-485 bus (locked to 230400 bps)".to_string());
        }
        let out = transport.set_bus_baud(target_baud, &[], force)?;
        self.active_baud = out.baud;
        self.fast_open_source_bus = out.fast_open_source_bus;
        // Scale `nozzle_mcu <-> 022` USART3 in lockstep when open-source `k2foc` 022 is present.
        if transport.has_e_bridge() {
            let _ = self.set_e_bus_baud(transport, out.baud);
        }
        if let Some(h) = host {
            if out.baud != out.previous_baud {
                h.respond_info(&format!(
                    "RS-485 bus: {} -> {} bps (fast_oss={}, verified={}, e_baud={})",
                    out.previous_baud,
                    out.baud,
                    out.fast_open_source_bus,
                    out.verified_addrs.len(),
                    self.e_active_baud
                ));
            }
        }
        Ok(out)
    }

    /// Query `022` extruder firmware version (`0x0F`) over `nozzle_mcu` `USART3` transparent bridge.
    pub fn read_extruder_version(
        &mut self,
        transport: &mut dyn MotorBusTransport,
    ) -> Result<Option<String>, String> {
        if !transport.has_e_bridge() {
            return Ok(None);
        }
        let (frame_opt, _) = self.motor_request(transport, "e", &[0x00, 0x0F], None, 0.2)?;
        let ver = frame_opt.and_then(|f| {
            if f.func == 0x0F && !f.payload.is_empty() {
                let s: String = f
                    .payload
                    .iter()
                    .take_while(|&&b| b != 0)
                    .filter(|&&b| (0x21..=0x7E).contains(&b))
                    .map(|&b| b as char)
                    .collect();
                if s.is_empty() { None } else { Some(s) }
            } else {
                None
            }
        });
        if ver.is_some() {
            self.e_fw_version = ver.clone();
        }
        Ok(ver)
    }

    /// Dynamically switch `nozzle_mcu <-> 022` `USART3` baud (`230,400`, `625,000`, `1,250,000`)
    /// via unicast `0x0D <code, 0xA5, 0x5A>` (mirrored by `k2mcu-core` `TransparentBridge` with a
    /// matching `10.0 s` deadman auto-revert to `230,400`). Refuses promotion on stock `mot*` drives.
    pub fn set_e_bus_baud(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        target_baud: u32,
    ) -> Result<u32, String> {
        if !transport.has_e_bridge() {
            return Ok(self.e_active_baud);
        }
        let baud_code = match target_baud {
            230_400 => 0u8,
            625_000 => 1u8,
            1_250_000 => 2u8,
            other => return Err(format!("unsupported extruder USART3 baud {other}")),
        };
        if target_baud != 230_400 {
            if self.e_fw_version.is_none() {
                let _ = self.read_extruder_version(transport);
            }
            let is_oss = self
                .e_fw_version
                .as_deref()
                .is_some_and(|v| v.starts_with("k2foc"));
            if !is_oss {
                return Err("extruder 022 is not verified open-source k2foc (keeping 230400 bps)".to_string());
            }
        }
        self.e_active_baud = self.effective_e_baud();
        if self.e_active_baud == target_baud {
            return Ok(self.e_active_baud);
        }
        let req = [0x00u8, 0x0D, baud_code, 0xA5, 0x5A];
        let (frame_opt, _) = self.motor_request(transport, "e", &req, None, 0.15)?;
        let acked = frame_opt.is_some_and(|f| f.func == 0x0D);
        if !acked {
            return Err(format!("extruder 022 did not ACK 0x0D baud switch to {target_baud}"));
        }
        // Verify link at the new baud via a fast 0x0F version ping (`nozzle_mcu` switched USART3
        // right after forwarding the 0x0D reply).
        if self.read_extruder_version(transport)?.is_some() {
            self.e_active_baud = target_baud;
            Ok(target_baud)
        } else {
            self.e_active_baud = 230_400;
            Err(format!("extruder 022 failed post-switch 0x0F verify at {target_baud}"))
        }
    }

    /// Best-effort automatic promotion to `cfg.active_baud` when all open-source nodes are awake
    /// and no stock CFS is present. Never aborts boot/ready on stock hardware.
    pub fn auto_promote_bus_baud(
        &mut self,
        host: Option<&mut dyn HostAdapter>,
        transport: &mut dyn MotorBusTransport,
    ) {
        if !self.motors_ready || self.cfg.active_baud == 230_400 {
            return;
        }
        if self.cfs_detected != Some(true) && self.active_baud != self.cfg.active_baud {
            let _ = self.set_bus_baud(host, transport, self.cfg.active_baud, false);
        } else if transport.has_e_bridge() && self.e_active_baud != self.cfg.active_baud {
            // Even on CFS-equipped printers (where /dev/ttyS5 stays 230.4k), nozzle_mcu <-> 022
            // is a private point-to-point USART3 link and can safely run at 1.25 Mbps!
            let _ = self.set_e_bus_baud(transport, self.cfg.active_baud);
        }
    }

    /// Toggle deep-idle standby monitor throttling (`fault_interval_ms=0`, `temp_interval_ms>=60000`)
    /// and dynamic RS-485 baud scaling (`1.25M` active <-> `230.4k` `6 MHz HSE` FOC standby).
    /// Restores full configured polling intervals and active baud immediately when `idle == false`.
    pub fn set_busd_monitor_idle(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        idle: bool,
    ) -> bool {
        if self.monitor_idle_standby == idle {
            return false;
        }
        self.monitor_idle_standby = idle;
        let synced = if self.monitor_wanted || self.monitor_configured {
            self.sync_busd_monitor(transport)
        } else {
            true
        };
        if idle {
            if self.active_baud != self.cfg.idle_baud {
                let _ = self.set_bus_baud(None, transport, self.cfg.idle_baud, false);
            } else if transport.has_e_bridge() && self.e_active_baud != self.cfg.idle_baud {
                let _ = self.set_e_bus_baud(transport, self.cfg.idle_baud);
            }
        } else {
            self.auto_promote_bus_baud(None, transport);
        }
        synced
    }

    pub fn update_busd_monitor(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        fault_interval_ms: Option<u64>,
        cfs_addr: Option<u8>,
        cfs_interval_ms: Option<u64>,
        cfs_cmds: Option<&[String]>,
    ) -> bool {
        if let Some(f) = fault_interval_ms {
            self.monitor_fault_interval_ms = f;
        }
        if let Some(a) = cfs_addr {
            self.monitor_cfs_addr = a;
        }
        if let Some(iv) = cfs_interval_ms {
            self.monitor_cfs_interval_ms = iv;
        }
        if let Some(cmds) = cfs_cmds {
            self.monitor_cfs_cmds = cmds.to_vec();
        }
        self.sync_busd_monitor(transport)
    }

    pub fn configure_busd_monitor(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        fault_interval_ms: u64,
        cfs_interval_ms: u64,
        cfs_cmds: &[String],
    ) -> bool {
        self.monitor_fault_interval_ms = fault_interval_ms;
        self.monitor_cfs_addr = self.cfg.cfs_addr;
        self.monitor_cfs_interval_ms = cfs_interval_ms;
        self.monitor_cfs_cmds = cfs_cmds.to_vec();
        self.sync_busd_monitor(transport)
    }

    pub fn query_protection(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        name: &str,
        addr_override: Option<u8>,
    ) -> Result<Option<FaultRecord>, String> {
        let (frame_opt, raw) =
            self.motor_request(transport, name, &STATUS_PAYLOAD, addr_override, 0.2)?;
        let Some(frame) = frame_opt else {
            return Ok(None);
        };
        let detail = bus_proto::decode_protection(&frame);
        let rec = FaultRecord {
            detail,
            raw_hex: bus_proto::encode_hex(&raw),
        };
        self.last_faults
            .insert(name.to_ascii_lowercase(), rec.clone());
        Ok(Some(rec))
    }

    /// Query extended `0x13` (`FUNC_ERR_DETAIL`) diagnostic payload from a motor, decoding
    /// `k2foc-fw`'s 24-byte extended layout when present while tolerating shorter stock replies.
    pub fn query_err_detail(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        name: &str,
    ) -> Result<Option<(ParsedFrame, Option<bus_proto::K2FocErrDetail>)>, String> {
        let (frame_opt, _) =
            self.motor_request(transport, name, &[0x00, bus_proto::FUNC_ERR_DETAIL], None, 0.25)?;
        let Some(frame) = frame_opt else {
            return Ok(None);
        };
        let parsed = bus_proto::decode_k2foc_err_detail(&frame).ok();
        Ok(Some((frame, parsed)))
    }

    pub fn clear_faults(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        name: &str,
        addr_override: Option<u8>,
    ) -> Result<(), String> {
        let lower = name.trim().to_ascii_lowercase();
        let addr = match addr_override {
            Some(a) => a,
            None => self.motor_addr(&lower)?,
        };
        for _ in 0..2 {
            if lower == "e" {
                if transport.has_e_bridge() {
                    let _ = self.e_xfer(transport, addr, &CLEAR_ERRORS_PAYLOAD, 50);
                }
            } else {
                let _ = self.xfer(
                    transport,
                    addr,
                    &CLEAR_ERRORS_PAYLOAD,
                    64,
                    0.05,
                    Some(false),
                    Some(false),
                );
            }
        }
        Ok(())
    }

    pub fn recover_faults(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        names: &[String],
        always_clear: bool,
    ) -> Result<
        (
            BTreeMap<String, Option<FaultRecord>>,
            BTreeMap<String, Option<FaultRecord>>,
            BTreeMap<String, FaultRecord>,
        ),
        String,
    > {
        let mut before = BTreeMap::new();
        for n in names {
            before.insert(n.clone(), self.query_protection(transport, n, None)?);
        }
        let mut after = before.clone();
        for n in names {
            let need = always_clear
                || before
                    .get(n)
                    .and_then(|o| o.as_ref())
                    .map(|r| {
                        r.detail.status != 0
                            || r.detail.error_code != 0
                            || r.detail.warning_code != 0
                    })
                    .unwrap_or(false);
            if need {
                self.clear_faults(transport, n, None)?;
                after.insert(n.clone(), self.query_protection(transport, n, None)?);
            }
        }
        let mut persistent = BTreeMap::new();
        for (n, opt) in &after {
            if let Some(rec) = opt {
                if rec.detail.has_error {
                    persistent.insert(n.clone(), rec.clone());
                }
            }
        }
        Ok((before, after, persistent))
    }

    /// Update or insert a live runtime parameter override in `self.cfg.param_overrides`
    /// (e.g. after `FOC_SERVO_AUTOTUNE`), keeping `MOTOR_PARAM_STATUS` and `MOTOR_STALL_MODE DATA=2`
    /// `G6` restoration synchronized with the newly tuned RAM gain.
    pub fn upsert_runtime_param_override(&mut self, axis: &str, pid: u8, value: f64) {
        let lower = axis.trim().to_ascii_lowercase();
        let (name, vtype) = lookup_sys_param_by_id(pid)
            .map(|(n, ty)| (n.to_string(), ty))
            .unwrap_or_else(|| (format!("0x{pid:02x}"), bus_proto::default_param_type(pid)));
        let list = self.cfg.param_overrides.entry(lower.clone()).or_default();
        if let Some(existing) = list.iter_mut().find(|s| s.pid == pid) {
            existing.target = value;
            existing.vtype = vtype;
        } else {
            list.push(ParamOverrideSpec {
                pid,
                name,
                vtype,
                target: value,
            });
        }
        self.note_verified_sys_param(&lower, pid, value);
    }

    pub fn read_winding_params(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        name: &str,
    ) -> MotorWindingParams {
        let lower = name.trim().to_ascii_lowercase();
        if let Some(&cached) = self.winding_cache.get(&lower) {
            return cached;
        }
        let fallback = MotorWindingParams::default_for_axis(&lower);
        let r = self
            .read_sys_param(transport, &lower, 0x29, Some(ParamType::Float), 0.15)
            .ok()
            .flatten()
            .filter(|&v| v > 0.05 && v < 25.0);
        let l = self
            .read_sys_param(transport, &lower, 0x2A, Some(ParamType::Float), 0.15)
            .ok()
            .flatten()
            .filter(|&v| v > 1.0e-5 && v < 0.1);
        let ke = self
            .read_sys_param(transport, &lower, 0x2B, Some(ParamType::Float), 0.15)
            .ok()
            .flatten()
            .filter(|&v| v > 1.0e-3 && v < 2.0);
        let wp = MotorWindingParams {
            r_ohm: r.unwrap_or(fallback.r_ohm),
            l_henry: l.unwrap_or(fallback.l_henry),
            ke_v_s_rad: ke.unwrap_or(fallback.ke_v_s_rad),
        };
        if r.is_some() && l.is_some() && ke.is_some() {
            self.winding_cache.insert(lower, wp);
        }
        wp
    }

    /// Read a symmetric 3-point timestamped `0x08` tracking bracket (`pos_ref(t1) -> pos_fdb(t2) -> pos_ref(t3)`)
    /// using strictly 10-byte `FUNC_GET` frames (`0%` `DMA1_Channel3` overflow risk on `/dev/ttyS5`
    /// and full support for Extruder `E` over `nozzle_mcu`).
    pub fn read_bracketed_tracking_sample(
        &mut self,
        host: &dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
        name: &str,
        mm_per_rev: f64,
    ) -> Result<Option<BracketedTrackingSample>, String> {
        let t0 = host.monotonic();
        let Some(ref1) = self.read_value(transport, name, GET_POS_REF)? else {
            return Ok(None);
        };
        let t1 = 0.5 * (t0 + host.monotonic());

        let tf0 = host.monotonic();
        let Some(fdb) = self.read_value(transport, name, GET_POS_FDB)? else {
            return Ok(None);
        };
        let t2 = 0.5 * (tf0 + host.monotonic());

        let tr0 = host.monotonic();
        let Some(ref2) = self.read_value(transport, name, GET_POS_REF)? else {
            return Ok(None);
        };
        let t3 = 0.5 * (tr0 + host.monotonic());

        let dt = (t3 - t1).max(1.0e-4);
        let frac = ((t2 - t1) / dt).clamp(0.0, 1.0);
        let dref = bus_proto::wrap_angle_pi(ref2 - ref1);
        let omega = dref / dt;
        let interp_ref = ref1 + frac * dref;
        let err_rad = bus_proto::wrap_angle_pi(interp_ref - fdb);
        let um_per_rad = if mm_per_rev > 0.0 {
            (mm_per_rev * 1000.0) / (2.0 * PI)
        } else {
            0.0
        };
        let lag_ms = if omega.abs() > 1.0 {
            (err_rad / omega) * 1000.0
        } else {
            0.0
        };
        Ok(Some(BracketedTrackingSample {
            omega_rad_s: omega,
            err_rad,
            err_um: err_rad * um_per_rad,
            lag_ms,
            dt_bracket_ms: dt * 1000.0,
        }))
    }

    pub fn read_motor_telemetry(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
        name: &str,
        mm_per_rev: f64,
    ) -> Result<MotorTelemetrySample, String> {
        let lower = name.trim().to_ascii_lowercase();
        let vbus_v = self.read_value(transport, &lower, GET_VBUS)?;
        let pos_ref_rad = self.read_value(transport, &lower, GET_POS_REF)?;
        let pos_fdb_rad = self.read_value(transport, &lower, GET_POS_FDB)?;
        let spd_ref_rad_s = self.read_value(transport, &lower, GET_SPD_REF)?;
        let spd_fdb_rad_s = self.read_value(transport, &lower, GET_SPD_FDB)?;
        let id_ref_a = self.read_value(transport, &lower, GET_ID_REF)?;
        let id_fdb_a = self.read_value(transport, &lower, GET_ID_FDB)?;
        let iq_ref_a = self.read_value(transport, &lower, GET_IQ_REF)?;
        let iq_fdb_a = self.read_value(transport, &lower, GET_IQ_FDB)?;
        let ia_fdb_a = self.read_value(transport, &lower, GET_IA_FDB)?;
        let ib_fdb_a = self.read_value(transport, &lower, GET_IB_FDB)?;
        let step_pulse_cnt = self
            .read_value(transport, &lower, GET_STEP_PULSE_CNT)?
            .map(|v| v.round() as i64);
        let encoder_pos = self
            .read_value(transport, &lower, GET_ENCODER_POS)?
            .map(|v| v.round() as i64);
        let zazen_active = self
            .read_value(transport, &lower, GET_ZAZEN_ACTIVE)?
            .map(|v| v.round() as i64 != 0);
        let driver_enabled = self
            .read_value(transport, &lower, GET_EN_PIN_PB5)?
            .map(|v| v.round() as i64 == 0);
        let mcu_temp_c = self.read_value(transport, &lower, GET_MCU_TEMP)?;
        if let Some(t) = mcu_temp_c {
            self.record_temp(host, &lower, round1(t));
        }

        let (pos_err_mrad, pos_err_um) = match (pos_ref_rad, pos_fdb_rad) {
            (Some(r), Some(f)) => {
                let err = bus_proto::wrap_angle_pi(r - f);
                let um = if mm_per_rev > 0.0 {
                    Some(round2(err * (mm_per_rev * 1000.0) / (2.0 * PI)))
                } else {
                    None
                };
                (Some(round3(err * 1000.0)), um)
            }
            _ => (None, None),
        };

        let voltage_margin = match (vbus_v, spd_fdb_rad_s, id_fdb_a, iq_fdb_a) {
            (Some(vb), Some(spd), Some(id), Some(iq)) if vb > 5.0 => {
                let wp = self.read_winding_params(transport, &lower);
                Some(bus_proto::compute_voltage_ellipse_margin(
                    wp.r_ohm,
                    wp.l_henry,
                    wp.ke_v_s_rad,
                    spd,
                    id,
                    iq,
                    vb,
                ))
            }
            _ => None,
        };

        let sample = MotorTelemetrySample {
            motor: lower.clone(),
            vbus_v: vbus_v.map(round3),
            pos_ref_rad: pos_ref_rad.map(|v| (v * 10000.0).round() / 10000.0),
            pos_fdb_rad: pos_fdb_rad.map(|v| (v * 10000.0).round() / 10000.0),
            pos_err_mrad,
            pos_err_um,
            spd_ref_rad_s: spd_ref_rad_s.map(round3),
            spd_fdb_rad_s: spd_fdb_rad_s.map(round3),
            id_ref_a: id_ref_a.map(|v| (v * 10000.0).round() / 10000.0),
            id_fdb_a: id_fdb_a.map(|v| (v * 10000.0).round() / 10000.0),
            iq_ref_a: iq_ref_a.map(|v| (v * 10000.0).round() / 10000.0),
            iq_fdb_a: iq_fdb_a.map(|v| (v * 10000.0).round() / 10000.0),
            ia_fdb_a: ia_fdb_a.map(|v| (v * 10000.0).round() / 10000.0),
            ib_fdb_a: ib_fdb_a.map(|v| (v * 10000.0).round() / 10000.0),
            step_pulse_cnt,
            encoder_pos,
            zazen_active,
            driver_enabled,
            mcu_temp_c: mcu_temp_c.map(round1),
            voltage_margin,
        };
        self.last_telemetry.insert(lower, sample.clone());
        Ok(sample)
    }

    /// Arm the `k2foc-fw` `512`-sample (`4 KiB`) SRAM trace ring (`opcode 0x17`, `TRACE_SUB_ARM`).
    pub fn arm_foc_trace_ring(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        name: &str,
        decimation: u8,
        trigger_on_motion: bool,
    ) -> Result<u8, String> {
        let decim = decimation.clamp(1, 32);
        let req = [
            0x00,
            bus_proto::FUNC_TRACE_RING,
            bus_proto::TRACE_SUB_ARM,
            decim,
            u8::from(trigger_on_motion),
        ];
        let (frame_opt, _) = self.motor_request(transport, name, &req, None, 0.2)?;
        let Some(frame) = frame_opt else {
            return Err(format!(
                "motor {}: no reply to FOC_TRACE_ARM (opcode 0x17 requires k2foc-fw)",
                name.to_ascii_uppercase()
            ));
        };
        if frame.func != bus_proto::FUNC_TRACE_RING || frame.payload.first() != Some(&0x00) {
            return Err(format!(
                "motor {}: unexpected FOC_TRACE_ARM reply func=0x{:02x} payload={}",
                name.to_ascii_uppercase(),
                frame.func,
                bus_proto::encode_hex(&frame.payload)
            ));
        }
        Ok(frame.payload.get(1).copied().unwrap_or(decim).max(1))
    }

    /// Read up to `max_samples` (`1..=512`) from the `k2foc-fw` SRAM trace ring via DMA-safe
    /// `<= 58 B` `TRACE_SUB_READ_CHUNK` frames (`6` samples per frame — works over `/dev/ttyS5`
    /// and `nozzle_mcu` `e_transparent_send`).
    pub fn read_foc_trace_ring(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        name: &str,
        max_samples: usize,
        mm_per_rev: f64,
    ) -> Result<(bus_proto::TraceRingStatus, bus_proto::TraceSummaryReport), String> {
        let lower = name.trim().to_ascii_lowercase();
        let status_req = [
            0x00,
            bus_proto::FUNC_TRACE_RING,
            bus_proto::TRACE_SUB_STATUS,
        ];
        let (st_frame_opt, _) = self.motor_request(transport, &lower, &status_req, None, 0.2)?;
        let Some(st_frame) = st_frame_opt else {
            return Err(format!(
                "motor {}: no reply to FOC_TRACE_READ status (opcode 0x17 requires k2foc-fw)",
                lower.to_ascii_uppercase()
            ));
        };
        let status = bus_proto::decode_trace_status(&st_frame)?;
        let target = (status.captured as usize).min(max_samples.clamp(1, 512));
        let mut samples = Vec::with_capacity(target);
        let mut decimation = 1u8;
        let mut idx = 0usize;
        while idx < target {
            let want = (target - idx).min(bus_proto::TRACE_MAX_SAMPLES_PER_CHUNK) as u8;
            let idx_le = (idx as u16).to_le_bytes();
            let chunk_req = [
                0x00,
                bus_proto::FUNC_TRACE_RING,
                bus_proto::TRACE_SUB_READ_CHUNK,
                idx_le[0],
                idx_le[1],
                want,
            ];
            if idx > 0 && !lower.eq_ignore_ascii_case("e") {
                // Shared /dev/ttyS5 hosts CH32V003 belt tensioners (0x21/0x22) with a ~4.5 ms
                // UART idle end-of-frame timer; leave a 10 ms gap between 50 B 0x17 chunks so
                // their RX parsers reset instead of overflowing into a bus flood.
                std::thread::sleep(std::time::Duration::from_millis(10));
            }
            let (chunk_opt, _) = self.motor_request(transport, &lower, &chunk_req, None, 0.2)?;
            let Some(chunk_frame) = chunk_opt else {
                return Err(format!(
                    "motor {}: trace chunk read timed out at sample {idx}/{target}",
                    lower.to_ascii_uppercase()
                ));
            };
            let decoded = bus_proto::decode_trace_chunk(&chunk_frame)?;
            decimation = decoded.decimation.max(1);
            if decoded.samples.is_empty() {
                break;
            }
            idx += decoded.samples.len();
            samples.extend(decoded.samples);
        }
        let report = bus_proto::summarize_trace_samples(&lower, decimation, mm_per_rev, samples);
        self.last_trace_summary
            .insert(lower, FocTraceStatusEntry::from(&report));
        Ok((status, report))
    }

    pub fn read_value(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        name: &str,
        index: u8,
    ) -> Result<Option<f64>, String> {
        let (frame_opt, _) =
            self.motor_request(transport, name, &[0x00, FUNC_GET, index], None, 0.1)?;
        let Some(frame) = frame_opt else {
            return Ok(None);
        };
        Ok(bus_proto::decode_get_f64(index, &frame.payload).ok())
    }

    pub fn read_temps(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
    ) -> Result<BTreeMap<String, f64>, String> {
        let names = self.motor_names(transport.has_e_bridge());
        for name in names {
            if let Some(raw_t) = self.read_value(transport, &name, GET_MCU_TEMP)? {
                let temp = round1(raw_t);
                self.record_temp(host, &name, temp);
            }
        }
        Ok(self.temps.clone())
    }

    /// Read RS485 motor temperatures from one `k2busd` `get_monitor` lookup plus `e` over `nozzle_mcu`,
    /// returning `true` when served from cache (`k2_motor_bus.py:1768-1798`).
    pub fn read_temps_cached(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
        max_age_s: f64,
    ) -> Result<bool, String> {
        let max_age_ms = max_age_s.max(0.0) * 1000.0;
        let mut cached: BTreeMap<String, Option<f64>> = BTreeMap::new();

        if let Some(tsnap) = transport.get_monitor_typed() {
            if tsnap.temp_interval_ms == 0 {
                return Ok(false);
            }
            for (name, addr) in &self.cfg.bus_motors {
                let Some(entry) = tsnap.motors.get(name) else {
                    continue;
                };
                if entry.addr != *addr {
                    continue;
                }
                if entry.temp_failures == 0 {
                    if let Some(ref tinfo) = entry.temp {
                        if (tinfo.age_ms as f64) <= max_age_ms {
                            cached.insert(name.clone(), Some(round1(f64::from(tinfo.temp_c))));
                            continue;
                        }
                    }
                } else if let Some(a) = entry.temp_attempt_age_ms {
                    if (a as f64) <= max_age_ms {
                        cached.insert(name.clone(), None);
                    }
                }
            }
        } else {
            let Some(snap) = transport.get_monitor() else {
                return Ok(false);
            };
            if snap
                .get("temp_interval_ms")
                .and_then(Value::as_u64)
                .unwrap_or(0)
                == 0
            {
                return Ok(false);
            }
            let Some(motors_snap) = snap.get("motors").and_then(Value::as_object) else {
                return Ok(false);
            };
            for (name, addr) in &self.cfg.bus_motors {
                let Some(entry) = motors_snap.get(name).and_then(Value::as_object) else {
                    continue;
                };
                if entry.get("addr").and_then(Value::as_u64) != Some(u64::from(*addr)) {
                    continue;
                }
                let failures = entry
                    .get("temp_failures")
                    .and_then(Value::as_u64)
                    .unwrap_or(0);
                let attempt_age = entry.get("temp_attempt_age_ms").and_then(Value::as_f64);
                if failures == 0 {
                    if let Some(tinfo) = entry.get("temp").and_then(Value::as_object) {
                        if let (Some(tc), Some(age_ms)) = (
                            tinfo.get("temp_c").and_then(Value::as_f64),
                            tinfo.get("age_ms").and_then(Value::as_f64),
                        ) {
                            if age_ms <= max_age_ms {
                                cached.insert(name.clone(), Some(round1(tc)));
                                continue;
                            }
                        }
                    }
                }
                if failures > 0 {
                    if let Some(a) = attempt_age {
                        if a <= max_age_ms {
                            cached.insert(name.clone(), None);
                        }
                    }
                }
            }
        }
        if cached.is_empty() {
            return Ok(false);
        }
        let names = self.motor_names(transport.has_e_bridge());
        for name in names {
            let temp_opt = match cached.get(&name) {
                Some(&t) => t,
                None => self.read_value(transport, &name, GET_MCU_TEMP)?.map(round1),
            };
            if let Some(t) = temp_opt {
                self.record_temp(host, &name, t);
            }
        }
        Ok(true)
    }

    /// Periodic idle motor controller temperature poll (`k2_motor_bus.py:1800-1824`).
    pub fn poll_temps_if_idle(
        &mut self,
        now: f64,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
        cfs_last_actuation_time: f64,
    ) -> f64 {
        let interval = self.cfg.temp_poll_interval_s;
        if interval <= 0.0 {
            return f64::INFINITY;
        }
        if let Some(last) = self.last_temp_poll_time {
            if now - last < interval {
                return (last + interval - now).max(0.1);
            }
        }
        if !self.motors_ready {
            self.last_temp_poll_time = Some(now);
            return interval;
        }
        let bus_quiet = !self.stall_armed
            && !(cfs_last_actuation_time > 0.0 && now - cfs_last_actuation_time < 3.0);
        if !bus_quiet {
            return 1.0;
        }
        self.last_temp_poll_time = Some(now);
        let max_age = (2.0 * interval).max(5.0);
        match self.read_temps_cached(host, transport, max_age) {
            Ok(true) => {}
            _ => {
                let _ = self.read_temps(host, transport);
            }
        }
        interval
    }

    pub fn record_temp(&mut self, host: &mut dyn HostAdapter, name: &str, temp: f64) {
        let lower = name.to_ascii_lowercase();
        self.temps.insert(lower.clone(), temp);
        if let Some(sensor) = self.temp_sensors.get_mut(&lower) {
            sensor.note(temp);
        }
        let is_hot = self.temp_hot.get(&lower).copied().unwrap_or(false);
        if temp > self.cfg.temp_warn_c && !is_hot {
            self.temp_hot.insert(lower.clone(), true);
            host.respond_raw(&format!(
                "!! Motor {} controller MCU at {:.0} C (warning above {:.0} C, firmware limit {:.0} C)",
                lower.to_ascii_uppercase(),
                temp,
                self.cfg.temp_warn_c,
                MCU_TEMP_MAX
            ));
        } else if temp < self.cfg.temp_warn_c - 5.0 {
            self.temp_hot.insert(lower, false);
        }
    }

    pub fn read_extruder_addr(
        &mut self,
        transport: &mut dyn MotorBusTransport,
    ) -> Result<Option<u8>, String> {
        let (frame_opt, _) =
            self.motor_request(transport, "e", &HANDSHAKE_PAYLOAD, Some(0xFF), 0.2)?;
        let addr = frame_opt.and_then(|f| {
            if f.func == FUNC_READ_ADDR && f.payload.len() == 1 {
                Some(f.payload[0])
            } else {
                None
            }
        });
        self.e_reported_addr = addr;
        Ok(addr)
    }

    pub fn set_stall_mode(
        &mut self,
        transport: &mut dyn MotorBusTransport,
        mode: u8,
    ) -> Result<Vec<(String, u8, bool)>, String> {
        let attempts = if self.cfg.stall_mode_check == GuardMode::Off {
            1
        } else {
            2
        };
        let mut results = Vec::new();
        for (name, addr) in self.stall_motors() {
            let mut confirmed = false;
            for _ in 0..attempts {
                let (_, resp) = self.xfer(
                    transport,
                    addr,
                    &[0x00, FUNC_STALL_MODE, mode],
                    64,
                    0.2,
                    None,
                    None,
                )?;
                if let Ok(parsed) = bus_proto::parse_frame(&resp) {
                    if bus_proto::reply_problem(&resp, addr, Some(FUNC_STALL_MODE)).is_none()
                        && parsed.payload.first() == Some(&mode)
                    {
                        confirmed = true;
                        break;
                    }
                }
            }
            results.push((name, addr, confirmed));
        }
        Ok(results)
    }

    fn resolve_motor_arg(&self, gcmd: &GcodeParams, has_e: bool) -> Result<String, String> {
        let names = self.motor_names(has_e);
        if let Some(m) = gcmd.get_str("MOTOR") {
            let lower = m.trim().to_ascii_lowercase();
            if !names.contains(&lower) {
                return Err(format!("MOTOR must be one of {}", names.join(", ")));
            }
            return Ok(lower);
        }
        let num = gcmd.req_i64("NUM")?;
        if num >= 1 {
            if let Ok(idx) = usize::try_from(num) {
                if idx <= self.cfg.bus_motors.len() {
                    return Ok(self.cfg.bus_motors[idx - 1].0.clone());
                }
            }
        }
        if num == 5 && has_e {
            return Ok("e".to_string());
        }
        Err(format!(
            "NUM={num} does not match any configured motor ({})",
            names.join(", ")
        ))
    }

    fn resolve_param_arg(&self, gcmd: &GcodeParams) -> Result<(u8, String, ParamType), String> {
        let (pid, name, default_ty) = if let Some(pstr) = gcmd.get_str("PARAM") {
            let (n, id, ty) = lookup_sys_param_by_name(pstr)?;
            (id, n.to_string(), ty)
        } else if let Some(id_str) = gcmd.get_str("ID") {
            let id_i = parse_int_auto(id_str)?;
            let pid = u8::try_from(id_i)
                .map_err(|_| format!("MOTOR_SYS_PARAM: ID {id_i} out of range 0..255"))?;
            let (n, ty) = lookup_sys_param_by_id(pid)
                .map(|(n, ty)| (n.to_string(), ty))
                .unwrap_or_else(|| (format!("0x{pid:02x}"), ParamType::Float));
            (pid, n, ty)
        } else {
            return Err("MOTOR_SYS_PARAM requires ID or PARAM".to_string());
        };
        let vtype = match gcmd.get_str("PARAMS_TYPE") {
            Some(t) => bus_proto::parse_param_type(t)?,
            None => default_ty,
        };
        Ok((pid, name, vtype))
    }

    // --- G-code Command Handlers ---

    pub fn cmd_motor_init(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
    ) -> Result<(), String> {
        let ok = self.wake_motors(host, transport)?;
        if ok && !self.monitor_idle_standby {
            self.auto_promote_bus_baud(Some(host), transport);
        }
        host.respond_info(&format!(
            "Motors {}: {:?} (bus={} bps)",
            if ok { "ready" } else { "NOT ready" },
            self.motors,
            self.active_baud
        ));
        Ok(())
    }

    pub fn cmd_motor_bus_baud(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let Some(baud_i) = gcmd.get_i64("BAUD", None)? else {
            host.respond_info(&format!(
                "RS-485 bus: active={} bps (fast_oss={}, configured_active={}, idle={})",
                self.active_baud,
                self.fast_open_source_bus,
                self.cfg.active_baud,
                self.cfg.idle_baud
            ));
            return Ok(());
        };
        let target = u32::try_from(baud_i)
            .map_err(|_| format!("MOTOR_BUS_BAUD: invalid BAUD={baud_i}"))?;
        let force = gcmd.get_i64("FORCE", Some(0))?.unwrap_or(0) != 0;
        let out = self.set_bus_baud(None, transport, target, force)?;
        if !self.monitor_idle_standby {
            self.cfg.active_baud = out.baud;
        }
        host.respond_info(&format!(
            "RS-485 bus: {} -> {} bps (fast_oss={}, verified={:?})",
            out.previous_baud, out.baud, out.fast_open_source_bus, out.verified_addrs
        ));
        Ok(())
    }

    pub fn cmd_motor_stall_mode(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let mode_i = gcmd.get_i64("DATA", Some(1))?.unwrap_or(1);
        let mode = u8::try_from(mode_i)
            .map_err(|_| format!("MOTOR_STALL_MODE: DATA={mode_i} out of range 0..255"))?;
        self.stall_armed = mode == 1;
        self.stall_changed = host.monotonic();
        transport.set_quiet(mode == 1, if mode == 1 { Some(120_000) } else { None });

        if mode == 1 && self.cfg.homing_fault_check != GuardMode::Off {
            let xy = vec!["x".to_string(), "y".to_string()];
            let (_, _, persistent) = self.recover_faults(transport, &xy, false)?;
            if !persistent.is_empty() {
                let desc = Self::describe_fault_map(&persistent);
                let msg = format!("motor error still latched after a clear: {desc}");
                if self.cfg.homing_fault_check == GuardMode::Abort {
                    return Err(format!(
                        "MOTOR_STALL_MODE: {msg}. Homing stopped; check the axis, then power cycle"
                    ));
                }
                host.respond_raw(&format!("!! MOTOR_STALL_MODE: {msg}"));
            }
        }

        let results = self.set_stall_mode(transport, mode)?;
        let mut confirmed = Vec::new();
        let mut missing = Vec::new();
        for (name, addr, ok) in results {
            if ok {
                confirmed.push(name.to_ascii_uppercase());
            } else {
                missing.push(format!("{} ({addr:02x})", name.to_ascii_uppercase()));
            }
        }
        let meaning = match mode {
            1 => "homing (a stall ends the move)",
            2 => "print protection (a stall or tracking error stops the print)",
            _ => "custom stall mode",
        };
        host.respond_info(&format!(
            "Motors {}: stall mode {mode}, {meaning}",
            if confirmed.is_empty() {
                "none".to_string()
            } else {
                confirmed.join(", ")
            }
        ));
        if !missing.is_empty() && self.cfg.stall_mode_check != GuardMode::Off {
            let msg = format!(
                "stall mode {mode} not confirmed by motor {}",
                missing.join(", ")
            );
            if self.cfg.stall_mode_check == GuardMode::Abort {
                return Err(format!("MOTOR_STALL_MODE: {msg}. Homing stopped"));
            }
            host.respond_raw(&format!("!! MOTOR_STALL_MODE: {msg}"));
        }
        if mode == 2 {
            let _ = self.restore_x_kp_if_needed(transport)?;
        }
        Ok(())
    }

    pub fn cmd_motor_sys_param(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let name = self.resolve_motor_arg(gcmd, transport.has_e_bridge())?;
        let op = gcmd
            .get_i64("DATA", Some(SYS_PARAM_READ as i64))?
            .unwrap_or(SYS_PARAM_READ as i64);
        if !(1..=3).contains(&op) {
            return Err(format!("MOTOR_SYS_PARAM: DATA={op} must be 1, 2, or 3"));
        }
        if op == SYS_PARAM_APPLY as i64 {
            if !self.apply_sys_params(transport, &name, 0.2)? {
                return Err(format!(
                    "MOTOR_SYS_PARAM: motor {} apply (00 06 03) got no reply",
                    name.to_ascii_uppercase()
                ));
            }
            host.respond_info(&format!(
                "Motor {}: system parameters applied",
                name.to_ascii_uppercase()
            ));
            return Ok(());
        }

        let (pid, param_name, vtype) = self.resolve_param_arg(gcmd)?;
        if op == SYS_PARAM_READ as i64 {
            let val = self
                .read_sys_param(transport, &name, pid, Some(vtype), 0.2)?
                .ok_or_else(|| {
                    format!(
                        "MOTOR_SYS_PARAM: motor {} read {param_name} (0x{pid:02x}) failed",
                        name.to_ascii_uppercase()
                    )
                })?;
            host.respond_info(&format!(
                "Motor {} {param_name} (0x{pid:02x}, {}) = {val}",
                name.to_ascii_uppercase(),
                vtype.as_str()
            ));
            return Ok(());
        }

        let raw_val = gcmd
            .get_str("PARAMS")
            .or_else(|| gcmd.get_str("VALUE"))
            .ok_or_else(|| "MOTOR_SYS_PARAM DATA=1 requires PARAMS or VALUE".to_string())?;
        let parsed_val: f64 = raw_val
            .trim()
            .parse::<f64>()
            .map_err(|_| format!("MOTOR_SYS_PARAM: invalid numeric value {raw_val:?}"))?;
        let value = if vtype == ParamType::Float {
            parsed_val
        } else {
            parsed_val.round()
        };
        let _ = build_sys_param_write(pid, value, vtype)?;

        // Idempotent G6 optimization: skip duplicate write if `MOTOR_STALL_MODE DATA=2`
        // already restored and verified motor `x` `0x46` `Kp`.
        if name == "x" && pid == 0x46 && self.temp_x_kp.is_none() {
            if let (Some(ov), Some(&cached)) = (
                self.configured_x_kp_override(),
                self.verified_sys_params.get(&("x".to_string(), 0x46)),
            ) {
                if bus_proto::param_values_match(value, ov.target, vtype)
                    && bus_proto::param_values_match(cached, value, vtype)
                {
                    host.respond_info(&format!(
                        "Motor X {param_name} (0x{pid:02x}) = {cached} (RAM applied & verified)"
                    ));
                    return Ok(());
                }
            }
        }

        let res = self.set_sys_param(transport, &name, pid, value, Some(vtype), 0.2)?;
        if !res.ok {
            return Err(format!(
                "MOTOR_SYS_PARAM: motor {} {param_name} (0x{pid:02x}) target={value} failed ({}, readback={:?})",
                name.to_ascii_uppercase(),
                res.op,
                res.value
            ));
        }
        host.respond_info(&format!(
            "Motor {} {param_name} (0x{pid:02x}) = {} (RAM applied & verified)",
            name.to_ascii_uppercase(),
            res.value.unwrap_or(value)
        ));
        Ok(())
    }

    pub fn cmd_motor_param_status(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let axes = if gcmd.has("MOTOR") {
            vec![self.resolve_motor_arg(gcmd, transport.has_e_bridge())?]
        } else {
            self.motor_names(transport.has_e_bridge())
                .into_iter()
                .filter(|n| self.cfg.param_overrides.contains_key(n))
                .collect()
        };
        let mut lines = Vec::new();
        let mut ok_count = 0usize;
        let mut mismatch_count = 0usize;
        let mut err_count = 0usize;
        for axis in axes {
            let specs = self
                .cfg
                .param_overrides
                .get(&axis)
                .cloned()
                .unwrap_or_default();
            for spec in specs {
                match self.read_sys_param(transport, &axis, spec.pid, Some(spec.vtype), 0.2)? {
                    None => {
                        err_count += 1;
                        lines.push(format!(
                            "{} {} (0x{:02x}): READ_ERROR (cfg={})",
                            axis.to_ascii_uppercase(),
                            spec.name,
                            spec.pid,
                            spec.target
                        ));
                    }
                    Some(live)
                        if bus_proto::param_values_match(live, spec.target, spec.vtype) =>
                    {
                        ok_count += 1;
                        lines.push(format!(
                            "{} {} (0x{:02x}): OK (cfg={}, live={live})",
                            axis.to_ascii_uppercase(),
                            spec.name,
                            spec.pid,
                            spec.target
                        ));
                    }
                    Some(live) => {
                        mismatch_count += 1;
                        lines.push(format!(
                            "{} {} (0x{:02x}): MISMATCH (cfg={}, live={live})",
                            axis.to_ascii_uppercase(),
                            spec.name,
                            spec.pid,
                            spec.target
                        ));
                    }
                }
            }
        }
        if lines.is_empty() {
            host.respond_info("No motor parameter overrides configured");
        } else {
            host.respond_info(&format!(
                "Motor param overrides ({ok_count} ok, {mismatch_count} mismatch, {err_count} error):\n{}",
                lines.join("\n")
            ));
        }
        Ok(())
    }

    pub fn parse_axis_spec(raw: &str, allowed: &[String]) -> Result<Vec<String>, String> {
        let compact: String = raw
            .chars()
            .filter(|c| c.is_ascii_alphanumeric())
            .map(|c| c.to_ascii_lowercase())
            .collect();
        if compact.is_empty() {
            return Err("AXIS is required (e.g. X, XY, XYZZ1, E)".to_string());
        }
        let mut axes = Vec::new();
        let bytes = compact.as_bytes();
        let mut i = 0usize;
        while i < bytes.len() {
            let axis = if compact[i..].starts_with("z1") {
                i += 2;
                "z1".to_string()
            } else {
                let ch = (bytes[i] as char).to_string();
                i += 1;
                ch
            };
            if !allowed.contains(&axis) {
                return Err(format!(
                    "unsupported AXIS={raw:?}; available: {}",
                    allowed
                        .iter()
                        .map(|a| a.to_ascii_uppercase())
                        .collect::<Vec<_>>()
                        .join(", ")
                ));
            }
            if !axes.contains(&axis) {
                axes.push(axis);
            }
        }
        Ok(axes)
    }

    pub fn cmd_motor_calibrate(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let ps = host.print_state();
        if ps.state == "printing" || ps.state == "paused" {
            return Err(format!(
                "MOTOR_CALIBRATE refused while printer state is {}",
                ps.state
            ));
        }
        let allowed = self.motor_names(transport.has_e_bridge());
        let axes = Self::parse_axis_spec(gcmd.get_str("AXIS").unwrap_or(""), &allowed)
            .map_err(|e| format!("MOTOR_CALIBRATE: {e}"))?;
        let confirm = gcmd.get_i64("CONFIRM", Some(0))?.unwrap_or(0);
        let stage_raw = gcmd.get_str("STAGE");

        if axes.iter().any(|a| a == "e") {
            if axes.len() != 1 {
                return Err("MOTOR_CALIBRATE: AXIS=E must be calibrated on its own".to_string());
            }
            let st_raw = stage_raw.ok_or_else(|| {
                "MOTOR_CALIBRATE: AXIS=E requires STAGE=encoder|offset|1|2".to_string()
            })?;
            let stage = match st_raw.trim().to_ascii_lowercase().as_str() {
                "1" | "encoder" => "encoder",
                "2" | "offset" => "offset",
                _ => {
                    return Err(format!(
                        "MOTOR_CALIBRATE: unsupported STAGE={st_raw:?} (use encoder|offset|1|2)"
                    ));
                }
            };
            if stage == "encoder" && host.nozzle_filament_detected() == Some(true) {
                return Err(
                    "MOTOR_CALIBRATE: unload filament before running AXIS=E STAGE=encoder"
                        .to_string(),
                );
            }
            if confirm != 1 {
                return Err(format!(
                    "MOTOR_CALIBRATE AXIS=E STAGE={stage} spins the extruder motor and updates its calibration; unload filament and re-run with CONFIRM=1"
                ));
            }
            if stage == "encoder" {
                let res = self.calibrate_encoder_e(host, transport, 60.0)?;
                if !res.ok {
                    return Err(format!(
                        "MOTOR_CALIBRATE AXIS=E STAGE=encoder failed (result_code={:?}, expected 0x0c)",
                        res.result_code
                    ));
                }
                host.respond_info(
                    "E encoder calibration complete (0x0c). Power-cycle the printer, then run: MOTOR_CALIBRATE AXIS=E STAGE=offset CONFIRM=1",
                );
                return Ok(());
            }
            let res = self.calibrate_elec_offset(host, transport, "e", 60.0)?;
            if !res.ok {
                return Err(format!(
                    "MOTOR_CALIBRATE AXIS=E STAGE=offset failed (status_code={:?})",
                    res.status_code
                ));
            }
            host.respond_info("E offset calibration OK");
            return Ok(());
        }

        if stage_raw.is_some() {
            return Err("MOTOR_CALIBRATE: STAGE is only valid with AXIS=E".to_string());
        }
        if confirm != 1 {
            let _ = host.run_gcode("M84");
            return Err(format!(
                "MOTOR_CALIBRATE moves the selected motor(s) ({}): position the printhead in the middle and the bed at the bottom, then re-run with CONFIRM=1",
                axes.iter()
                    .map(|a| a.to_ascii_uppercase())
                    .collect::<Vec<_>>()
                    .join(",")
            ));
        }

        let mut failed = Vec::new();
        for axis in &axes {
            let res = self.calibrate_elec_offset(host, transport, axis, 60.0)?;
            if !res.ok {
                failed.push(format!(
                    "{} (status={:?})",
                    axis.to_ascii_uppercase(),
                    res.status_code
                ));
            }
        }
        if !failed.is_empty() {
            return Err(format!("MOTOR_CALIBRATE failed for: {}", failed.join(", ")));
        }
        host.respond_info(&format!(
            "MOTOR_CALIBRATE: completed axes={}",
            axes.iter()
                .map(|a| a.to_ascii_uppercase())
                .collect::<Vec<_>>()
                .join(",")
        ));
        Ok(())
    }

    pub fn calibrate_elec_offset(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
        name: &str,
        timeout_s: f64,
    ) -> Result<OffsetCalibResult, String> {
        let payload = [0x00, FUNC_ELEC_OFFSET_CALIBRATE, 0x00];
        if name.eq_ignore_ascii_case("e") {
            let frame_opt = self.wait_e_calibration_reply(
                host,
                transport,
                &payload,
                FUNC_ELEC_OFFSET_CALIBRATE,
                timeout_s,
                false,
            )?;
            return Ok(match frame_opt {
                Some(f) => decode_offset_calibration(&f.payload),
                None => OffsetCalibResult {
                    status_code: None,
                    ok: false,
                    max_deviation_deg: None,
                    mean_pulse: None,
                },
            });
        }
        let addr = self.motor_addr(name)?;
        let (_, resp) = self.xfer(
            transport,
            addr,
            &payload,
            64,
            timeout_s,
            None,
            Some(false),
        )?;
        let Ok(parsed) = bus_proto::parse_frame(&resp) else {
            return Ok(OffsetCalibResult {
                status_code: None,
                ok: false,
                max_deviation_deg: None,
                mean_pulse: None,
            });
        };
        if bus_proto::reply_problem(&resp, addr, Some(FUNC_ELEC_OFFSET_CALIBRATE)).is_some() {
            return Ok(OffsetCalibResult {
                status_code: None,
                ok: false,
                max_deviation_deg: None,
                mean_pulse: None,
            });
        }
        Ok(decode_offset_calibration(&parsed.payload))
    }

    pub fn calibrate_encoder_e(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
        timeout_s: f64,
    ) -> Result<EncoderCalibResult, String> {
        let payload = [0x00, FUNC_ENCODER_CALIBRATE, 0x00];
        let frame_opt = self.wait_e_calibration_reply(
            host,
            transport,
            &payload,
            FUNC_ENCODER_CALIBRATE,
            timeout_s,
            true,
        )?;
        Ok(match frame_opt {
            Some(f) => decode_encoder_calibration(&f.payload),
            None => EncoderCalibResult {
                result_code: None,
                ok: false,
                in_progress: false,
            },
        })
    }

    fn wait_e_calibration_reply(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
        payload: &[u8],
        func: u8,
        timeout_s: f64,
        ignore_in_progress: bool,
    ) -> Result<Option<ParsedFrame>, String> {
        if !transport.has_e_bridge() {
            return Ok(None);
        }
        let addr = self.extruder_addr;
        bus_proto::validate_motor_tx_safety(addr, payload)?;
        let frame = bus_proto::build_frame(addr, payload)?;
        let deadline = host.monotonic() + timeout_s;
        let _ = transport.e_transparent_send(&[], 2);
        let mut buf = transport.e_transparent_send(&frame, 500)?;
        loop {
            loop {
                let (found, rest, _) = bus_proto::find_reply(&buf, addr, Some(func), None);
                buf = rest;
                let Some(raw) = found else {
                    break;
                };
                if let Ok(parsed) = bus_proto::parse_frame(&raw) {
                    if ignore_in_progress
                        && parsed.payload.first() == Some(&CALIBRATION_PROGRESS_ENCODER)
                    {
                        continue;
                    }
                    return Ok(Some(parsed));
                }
            }
            if host.monotonic() >= deadline {
                return Ok(None);
            }
            host.pause(0.25);
            if let Ok(more) = transport.e_transparent_send(&[], 250) {
                buf.extend_from_slice(&more);
            }
        }
    }

    pub fn cmd_motor_fault_check(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
    ) -> Result<(), String> {
        let mut lines = Vec::new();
        for name in self.motor_names(transport.has_e_bridge()) {
            match self.query_protection(transport, &name, None)? {
                None => lines.push(format!("{}: no valid reply", name.to_ascii_uppercase())),
                Some(rec) => {
                    let desc = describe_protection(&rec.detail);
                    let codes = if rec.detail.status != 0
                        || rec.detail.error_code != 0
                        || rec.detail.warning_code != 0
                        || self.cfg.console_frames
                    {
                        format!(
                            " (status {:02x}, error {:08x}, warning {:08x})",
                            rec.detail.status, rec.detail.error_code, rec.detail.warning_code
                        )
                    } else {
                        String::new()
                    };
                    let detail_suffix = if rec.detail.has_error {
                        if let Ok(Some((_, Some(ed)))) = self.query_err_detail(transport, &name) {
                            format!(
                                " detail[probe={} r_loop={:.3}ohm vbus={:.2}V cal_key=0x{:04x} csum=0x{:04x}/0x{:04x} boot={}]",
                                ed.shunt_probe,
                                ed.measured_loop_r_ohm,
                                ed.vbus_v,
                                ed.raw_flash_key,
                                ed.actual_csum,
                                ed.expected_csum,
                                ed.boot_confirmed
                            )
                        } else {
                            String::new()
                        }
                    } else {
                        String::new()
                    };
                    lines.push(format!(
                        "{}: {desc}{codes}{detail_suffix}",
                        name.to_ascii_uppercase()
                    ));
                }
            }
        }
        host.respond_info(&format!("Motor protection\n{}", lines.join("\n")));
        Ok(())
    }

    pub fn cmd_motor_err_detail(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let targets = self.resolve_trace_target_motors(gcmd, transport.has_e_bridge(), "all")?;
        let mut lines = Vec::new();
        for name in targets {
            match self.query_err_detail(transport, &name)? {
                None => lines.push(format!("{}: no valid reply", name.to_ascii_uppercase())),
                Some((frame, Some(ed))) => {
                    let err_note = if ed.errors.is_empty() {
                        String::new()
                    } else {
                        format!(" ({})", ed.errors.join(", "))
                    };
                    lines.push(format!(
                        "{}: status=0x{:02x} err=0x{:08x}{} probe={} r_loop={:.3}ohm vbus={:.2}V cal_key=0x{:04x} csum=0x{:04x}/0x{:04x} adc_zero=({},{}) iq={:.3}A boot_confirmed={}",
                        name.to_ascii_uppercase(),
                        ed.status,
                        ed.error_code,
                        err_note,
                        ed.shunt_probe,
                        ed.measured_loop_r_ohm,
                        ed.vbus_v,
                        ed.raw_flash_key,
                        ed.actual_csum,
                        ed.expected_csum,
                        ed.adc_ia_zero_lsb,
                        ed.adc_ib_zero_lsb,
                        ed.iq_fdb_a,
                        ed.boot_confirmed,
                    ));
                    if self.cfg.console_frames {
                        lines.push(format!(
                            "  raw_0x13={}",
                            bus_proto::encode_hex(&frame.payload)
                        ));
                    }
                }
                Some((frame, None)) => {
                    lines.push(format!(
                        "{}: status=0x{:02x} raw_len={} (non-k2foc/stock reply: {})",
                        name.to_ascii_uppercase(),
                        frame.status,
                        frame.payload.len(),
                        bus_proto::encode_hex(&frame.payload)
                    ));
                }
            }
        }
        host.respond_info(&format!("Motor extended detail\n{}", lines.join("\n")));
        Ok(())
    }

    pub fn cmd_motor_temps(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
    ) -> Result<(), String> {
        let temps = self.read_temps(host, transport)?;
        let summary = if temps.is_empty() {
            "no reply".to_string()
        } else {
            temps
                .iter()
                .map(|(n, t)| format!("{} {:.1} C", n.to_ascii_uppercase(), t))
                .collect::<Vec<_>>()
                .join(", ")
        };
        host.respond_info(&format!(
            "Motor controller MCU temperatures: {summary} (warning above {:.0} C, firmware limit {:.0} C)",
            self.cfg.temp_warn_c, MCU_TEMP_MAX
        ));
        Ok(())
    }

    pub fn cmd_motor_e_addr(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
    ) -> Result<(), String> {
        if !transport.has_e_bridge() {
            return Err("No extruder_motor_mcu configured".to_string());
        }
        let addr = self.read_extruder_addr(transport)?;
        let msg = match addr {
            None => "no reply".to_string(),
            Some(0x80) => {
                "0x80: no address latched. Run MOTOR_INIT (it wakes the controller with its dir and step lines low)"
                    .to_string()
            }
            Some(a) if a != self.extruder_addr => format!(
                "0x{a:02x}, but we talk to 0x{:02x}. The controller latches 0x81 + DIR + 2 * STEP at wake, so its lines were not both low; run MOTOR_INIT",
                self.extruder_addr
            ),
            Some(a) => format!("0x{a:02x} (as expected)"),
        };
        host.respond_info(&format!("Extruder motor controller address: {msg}"));
        Ok(())
    }

    pub fn cmd_motor_values(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let names = self.motor_names(transport.has_e_bridge());
        let name = gcmd
            .get_str("MOTOR")
            .unwrap_or("e")
            .trim()
            .to_ascii_lowercase();
        if !names.contains(&name) {
            return Err(format!("MOTOR must be one of {}", names.join(", ")));
        }
        let raw_idx = gcmd.get_str("INDEX").unwrap_or("5,6,7,8,0x11");
        let mut indices = Vec::new();
        for tok in raw_idx.split(',') {
            let i = parse_int_auto(tok.trim()).map_err(|_| {
                "INDEX must be numbers separated by commas, e.g. INDEX=5,6,0x11".to_string()
            })?;
            let b = u8::try_from(i).map_err(|_| format!("INDEX {i} out of range 0..255"))?;
            indices.push(b);
        }
        let mut parts = Vec::new();
        for idx in indices {
            let val = self.read_value(transport, &name, idx)?;
            let label = lookup_get_label(idx);
            let is_int_ch = bus_proto::lookup_get_channel(idx)
                .is_some_and(|s| matches!(s.vtype, GetValueType::Int32 | GetValueType::Uint32));
            let val_s = match val {
                Some(v) if is_int_ch => format!("{}", v.round() as i64),
                Some(v) => format!("{v:.4}"),
                None => "?".to_string(),
            };
            parts.push(format!("{label}({idx:02x})={val_s}"));
        }
        host.respond_info(&format!(
            "Motor {}: {}",
            name.to_ascii_uppercase(),
            parts.join(" ")
        ));
        Ok(())
    }

    pub fn cmd_motor_telemetry(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let names = self.motor_names(transport.has_e_bridge());
        let raw_motor = gcmd.get_str("MOTOR").unwrap_or("all").trim().to_ascii_lowercase();
        let targets: Vec<String> = if raw_motor == "all" {
            names.clone()
        } else if names.contains(&raw_motor) {
            vec![raw_motor]
        } else {
            Self::parse_axis_spec(&raw_motor, &names)
                .map_err(|_| format!("MOTOR must be all or one of {}", names.join(", ")))?
        };

        let mut lines = Vec::new();
        for axis in targets {
            let mm_per_rev = match axis.as_str() {
                "x" | "y" => 40.0,
                "z" | "z1" => 8.0,
                _ => 22.6,
            };
            let s = self.read_motor_telemetry(host, transport, &axis, mm_per_rev)?;
            let vbus_s = s.vbus_v.map_or("?".into(), |v| format!("{v:.2}V"));
            let temp_s = s.mcu_temp_c.map_or("?".into(), |v| format!("{v:.1}C"));
            let iq_s = s.iq_fdb_a.map_or("?".into(), |v| format!("{v:+.3}A"));
            let id_s = s.id_fdb_a.map_or("?".into(), |v| format!("{v:+.3}A"));
            let spd_s = s.spd_fdb_rad_s.map_or("?".into(), |v| format!("{v:+.2}rad/s"));
            let err_s = s.pos_err_um.map_or("?".into(), |v| format!("{v:+.1}um"));
            let enc_s = s.encoder_pos.map_or("?".into(), |v| format!("{v}"));
            let zaz_s = match s.zazen_active {
                Some(true) => "on",
                Some(false) => "off",
                None => "?",
            };
            let en_s = match s.driver_enabled {
                Some(true) => "en",
                Some(false) => "off",
                None => "?",
            };
            let vm_s = match s.voltage_margin {
                Some(vm) => format!(
                    " Vreq={:.2}V({:.0}%, head={:.2}V)",
                    vm.v_req_v,
                    vm.utilization * 100.0,
                    vm.headroom_v
                ),
                None => String::new(),
            };
            lines.push(format!(
                "{}: state={en_s} zazen={zaz_s} Vbus={vbus_s} iq={iq_s} id={id_s} spd={spd_s} err={err_s} enc={enc_s} temp={temp_s}{vm_s}",
                axis.to_ascii_uppercase()
            ));
        }
        host.respond_info(&format!("FOC Servo Telemetry:\n{}", lines.join("\n")));
        Ok(())
    }

    fn resolve_trace_target_motors(
        &self,
        gcmd: &GcodeParams,
        has_e: bool,
        default_spec: &str,
    ) -> Result<Vec<String>, String> {
        let names = self.motor_names(has_e);
        let raw_motor = gcmd
            .get_str("MOTOR")
            .unwrap_or(default_spec)
            .trim()
            .to_ascii_lowercase();
        if raw_motor == "all" {
            Ok(names)
        } else if names.contains(&raw_motor) {
            Ok(vec![raw_motor])
        } else {
            Self::parse_axis_spec(&raw_motor, &names)
                .map_err(|_| format!("MOTOR must be all or one of {}", names.join(", ")))
        }
    }

    fn sanitize_tmp_trace_out_path(raw: &str) -> Result<std::path::PathBuf, String> {
        let trimmed = raw.trim();
        let fname = trimmed.strip_prefix("/tmp/").unwrap_or(trimmed);
        if fname.is_empty()
            || fname == "."
            || fname.contains("..")
            || fname.contains('/')
            || fname.contains('\\')
            || !fname
                .chars()
                .all(|c| c.is_ascii_alphanumeric() || matches!(c, '.' | '_' | '-'))
        {
            return Err(format!(
                "FOC_TRACE_READ: OUT={raw:?} must be a plain filename under /tmp (e.g. OUT=foc_trace_x.json)"
            ));
        }
        Ok(std::path::Path::new("/tmp").join(fname))
    }

    pub fn cmd_foc_trace_arm(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let targets = self.resolve_trace_target_motors(gcmd, transport.has_e_bridge(), "xy")?;
        let decim_i = gcmd.get_i64("DECIM", Some(1))?.unwrap_or(1);
        if !(1..=32).contains(&decim_i) {
            return Err("FOC_TRACE_ARM: DECIM must be between 1 and 32".to_string());
        }
        let trig_i = gcmd.get_i64("TRIGGER", Some(1))?.unwrap_or(1);
        if !(0..=1).contains(&trig_i) {
            return Err("FOC_TRACE_ARM: TRIGGER must be 0 or 1".to_string());
        }
        let mut armed_axes = Vec::new();
        let mut applied_decim = decim_i as u8;
        for axis in &targets {
            applied_decim =
                self.arm_foc_trace_ring(transport, axis, decim_i as u8, trig_i != 0)?;
            armed_axes.push(axis.to_ascii_uppercase());
        }
        let dt_us = (f64::from(applied_decim)) * (1_000_000.0 / bus_proto::MOTOR_OUTER_LOOP_HZ);
        let window_ms = (512.0 * dt_us) / 1000.0;
        host.respond_info(&format!(
            "FOC Trace Armed: motors={} decim={} ({dt_us:.1}us/sample, {window_ms:.1}ms window, trigger={})",
            armed_axes.join(","),
            applied_decim,
            if trig_i != 0 { "motion" } else { "immediate" }
        ));
        Ok(())
    }

    pub fn cmd_foc_trace_read(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let targets = self.resolve_trace_target_motors(gcmd, transport.has_e_bridge(), "x")?;
        let samples_i = gcmd.get_i64("SAMPLES", Some(512))?.unwrap_or(512);
        if !(1..=512).contains(&samples_i) {
            return Err("FOC_TRACE_READ: SAMPLES must be between 1 and 512".to_string());
        }
        let out_path = match gcmd.get_str("OUT") {
            Some(raw) => Some(Self::sanitize_tmp_trace_out_path(raw)?),
            None => None,
        };

        let mut lines = Vec::new();
        let mut reports = Vec::new();
        for axis in targets {
            let mm_per_rev = match axis.as_str() {
                "x" | "y" => 40.0,
                "z" | "z1" => 8.0,
                _ => 22.6,
            };
            let (status, rep) =
                self.read_foc_trace_ring(transport, &axis, samples_i as usize, mm_per_rev)?;
            let rms_um = rep
                .rms_err_um
                .map_or_else(|| format!("{:.3}mrad", rep.rms_err_mrad), |u| format!("{u:.2}um"));
            let max_um = rep.max_abs_err_um.map_or_else(
                || format!("{:.3}mrad", rep.max_abs_err_mrad),
                |u| format!("{u:.2}um"),
            );
            lines.push(format!(
                "{}: captured={}/{} (armed={}, trig={}, done={}) dt={:.1}us rms_err={} max_err={} peak_iq={:.3}A peak_z3={:.0}rad/s2 peak_V={:.1}% fwc={} zazen={}",
                axis.to_ascii_uppercase(),
                rep.captured,
                status.captured,
                u8::from(status.armed),
                u8::from(status.triggered),
                u8::from(status.complete),
                rep.sample_dt_us,
                rms_um,
                max_um,
                rep.peak_iq_a,
                rep.peak_leso_z3_rad_s2,
                rep.peak_v_util_pct,
                rep.fwc_samples,
                rep.zazen_samples,
            ));
            reports.push(rep);
        }

        if let Some(ref p) = out_path {
            if let Ok(meta) = std::fs::symlink_metadata(p) {
                if meta.file_type().is_symlink() {
                    return Err(format!(
                        "FOC_TRACE_READ: refusing to overwrite symlink {}",
                        p.display()
                    ));
                }
            }
            let payload = if reports.len() == 1 {
                serde_json::to_string_pretty(&reports[0]).map_err(|e| e.to_string())?
            } else {
                serde_json::to_string_pretty(&reports).map_err(|e| e.to_string())?
            };
            std::fs::write(p, payload)
                .map_err(|e| format!("FOC_TRACE_READ: failed writing {}: {e}", p.display()))?;
            lines.push(format!("saved={}", p.display()));
        }

        host.respond_info(&format!("FOC Trace Capture:\n{}", lines.join("\n")));
        Ok(())
    }

    pub fn cmd_motor_bus_send(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let addr_i = gcmd.req_i64("ADDR")?;
        let addr = u8::try_from(addr_i)
            .map_err(|_| format!("MOTOR_BUS_SEND: ADDR={addr_i} must be in 0..255"))?;
        let payload_raw = gcmd.req_str("PAYLOAD")?;
        let payload_clean: String = payload_raw.chars().filter(|c| !c.is_whitespace()).collect();
        let payload = bus_proto::decode_hex(&payload_clean)
            .map_err(|_| "PAYLOAD must be hex bytes, e.g. PAYLOAD=000c0b".to_string())?;
        let read_len_i = gcmd.get_i64("READ_LEN", Some(64))?.unwrap_or(64);
        if !(8..=1024).contains(&read_len_i) {
            return Err("MOTOR_BUS_SEND: READ_LEN must be between 8 and 1024".to_string());
        }
        let read_len = read_len_i as usize;
        let timeout = gcmd.get_f64("TIMEOUT", Some(0.2))?.unwrap_or(0.2);
        if !(0.05..=2.0).contains(&timeout) {
            return Err("MOTOR_BUS_SEND: TIMEOUT must be between 0.05 and 2.0".to_string());
        }
        let check_i = gcmd.get_i64("CHECK", Some(0))?.unwrap_or(0);
        if !(0..=1).contains(&check_i) {
            return Err("MOTOR_BUS_SEND: CHECK must be 0 or 1".to_string());
        }
        let check = check_i == 1;
        let (frame, resp) =
            self.xfer(transport, addr, &payload, read_len, timeout, Some(check), Some(false))?;
        if payload.len() >= 2 && payload[0] == 0x00 && payload[1] == FUNC_SYS_PARAM {
            self.verified_sys_params.clear();
        }
        let mut note = String::new();
        match bus_proto::parse_frame(&resp) {
            Ok(parsed) => {
                if parsed.func == bus_proto::FUNC_PROTECTION && parsed.payload.len() == 8 {
                    let det = bus_proto::decode_protection(&parsed);
                    note = format!("\n{}", describe_protection(&det));
                } else if (0x81..=0x8F).contains(&addr) {
                    let mut flags = Vec::new();
                    if (parsed.status & 0x01) != 0 {
                        flags.push("stalled");
                    }
                    if (parsed.status & 0x02) != 0 {
                        flags.push("faulted");
                    }
                    if (parsed.status & 0x04) != 0 {
                        flags.push("warned");
                    }
                    if !flags.is_empty() {
                        note = format!("\nstatus {:02x}: {}", parsed.status, flags.join(", "));
                    }
                }
            }
            Err(_) => {
                if !resp.is_empty() {
                    note = "\n(not a valid frame)".to_string();
                }
            }
        }
        let sent_hex = frame
            .iter()
            .map(|b| format!("{b:02x}"))
            .collect::<Vec<_>>()
            .join(" ");
        let resp_hex = if resp.is_empty() {
            "(none)".to_string()
        } else {
            resp.iter()
                .map(|b| format!("{b:02x}"))
                .collect::<Vec<_>>()
                .join(" ")
        };
        host.respond_info(&format!("sent {sent_hex}\nresp {resp_hex}{note}"));
        Ok(())
    }

    pub fn cmd_motor_clear_faults(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let block = gcmd.get_i64("BLOCK", Some(0))?.unwrap_or(0) == 1;
        let names = self.motor_names(transport.has_e_bridge());
        let (before, after, persistent) = self.recover_faults(transport, &names, false)?;
        host.respond_info(&format!(
            "Motor faults before: {}\nafter: {}",
            Self::describe_optional_fault_map(&before),
            Self::describe_optional_fault_map(&after)
        ));
        if !persistent.is_empty() {
            let msg = format!(
                "motor error still latched after a clear: {}",
                Self::describe_fault_map(&persistent)
            );
            if block {
                return Err(format!("MOTOR_CLEAR_FAULTS: {msg}"));
            }
            host.respond_raw(&format!("!! MOTOR_CLEAR_FAULTS: {msg}"));
        }
        Ok(())
    }

    pub fn describe_fault_map(map: &BTreeMap<String, FaultRecord>) -> String {
        map.iter()
            .map(|(n, r)| format!("{}: {}", n.to_ascii_uppercase(), describe_protection(&r.detail)))
            .collect::<Vec<_>>()
            .join(", ")
    }

    pub fn describe_optional_fault_map(map: &BTreeMap<String, Option<FaultRecord>>) -> String {
        map.iter()
            .map(|(n, opt)| match opt {
                Some(r) => {
                    format!("{}: {}", n.to_ascii_uppercase(), describe_protection(&r.detail))
                }
                None => format!("{}: no reply", n.to_ascii_uppercase()),
            })
            .collect::<Vec<_>>()
            .join(", ")
    }

    /// `get_status` matching `k2_motor_bus.py:1864-1881` 1:1.
    pub fn get_status(&self) -> Value {
        let mut faults = Map::new();
        for (name, rec) in &self.last_faults {
            faults.insert(
                name.clone(),
                json!({
                    "status": rec.detail.status,
                    "error_code": rec.detail.error_code,
                    "warning_code": rec.detail.warning_code,
                    "errors": rec.detail.errors,
                    "warnings": rec.detail.warnings,
                }),
            );
        }
        json!({
            "motors_ready": self.motors_ready,
            "motors": self.motors,
            "faults": faults,
            "temps": self.temps,
            "e_reported_addr": self.e_reported_addr,
            "e_fw_version": self.e_fw_version,
            "e_bus_baud": self.effective_e_baud(),
            "calibration_warnings": self.calibration_warnings,
            "param_override_warnings": self.param_override_warnings,
            "stall_armed": self.stall_armed,
            "x_kp_unrestored": self.temp_x_kp.is_some(),
            "bus_errors": self.bus_errors,
            "bus_baud": self.active_baud,
            "fast_open_source_bus": self.fast_open_source_bus,
            "telemetry": self.last_telemetry,
            "trace_summary": self.last_trace_summary,
        })
    }

    /// Returns all `temperature_sensor motor_<axis>_mcu` status objects for Klippy subscription.
    pub fn get_temp_sensor_statuses(&self) -> BTreeMap<String, Value> {
        let mut out = BTreeMap::new();
        for sensor in self.temp_sensors.values() {
            out.insert(sensor.object_name(), sensor.get_status());
        }
        out
    }
}

// ============================================================================
// Section 2A: Filament Slot & Tool-Map Store (`hark_cfs_slots.py` + `hark_orca_ids.json`)
// ============================================================================

pub const CFS_SLOT_LETTERS: [&str; 4] = ["A", "B", "C", "D"];
pub const EXTERNAL_SLOT: &str = "E";
pub const ALL_SLOTS: [&str; 5] = ["A", "B", "C", "D", "E"];
pub const TOOL_NAMES: [&str; 4] = ["T0", "T1", "T2", "T3"];
pub const MAX_CFS_BOXES: usize = 4;
pub const SUPPORTED_CFS_BOXES: usize = 1;

pub const NAMED_COLOURS: &[(&str, &str)] = &[
    ("Black", "000000"),
    ("White", "FFFFFF"),
    ("Grey", "808080"),
    ("Silver", "C0C0C0"),
    ("Red", "E53935"),
    ("Orange", "FB8C00"),
    ("Yellow", "FDD835"),
    ("Gold", "FFC107"),
    ("Green", "43A047"),
    ("Lime", "C0CA33"),
    ("Cyan", "26EEEE"),
    ("Blue", "1E88E5"),
    ("Navy", "1A237E"),
    ("Purple", "8E24AA"),
    ("Pink", "EC407A"),
    ("Brown", "6D4C41"),
    ("Beige", "D7CCC8"),
];

/// Normalize a colour name, `RRGGBB`, `#RRGGBB`, or Creality's `#0RRGGBB` / `#RRGGBBAA`.
pub fn norm_colour(value: &str) -> Result<String, String> {
    let trimmed = value.trim();
    for &(name, hex) in NAMED_COLOURS {
        if trimmed.eq_ignore_ascii_case(name) {
            return Ok(hex.to_string());
        }
    }
    let mut s = trimmed.trim_start_matches('#');
    if s.len() == 7 && s.starts_with('0') {
        s = &s[1..];
    } else if s.len() == 8 {
        s = &s[..6];
    }
    if s.len() != 6 || !s.chars().all(|c| c.is_ascii_hexdigit()) {
        return Err("colour must be a name or RRGGBB".to_string());
    }
    Ok(s.to_ascii_uppercase())
}

pub fn colour_display_name(hex: &str) -> String {
    if hex.is_empty() {
        return String::new();
    }
    let upper = hex.to_ascii_uppercase();
    for &(name, h) in NAMED_COLOURS {
        if h == upper {
            return name.to_string();
        }
    }
    format!("#{upper}")
}

fn orca_ids_map() -> &'static (FxHashMap<String, String>, FxHashMap<String, String>) {
    static MAP: OnceLock<(FxHashMap<String, String>, FxHashMap<String, String>)> = OnceLock::new();
    MAP.get_or_init(|| {
        let mut exact = FxHashMap::default();
        let mut lower = FxHashMap::default();
        if let Ok(val) = serde_json::from_str::<Value>(HARK_ORCA_IDS_JSON) {
            if let Some(obj) = val.get("ids").and_then(Value::as_object) {
                for (k, v) in obj {
                    if let Some(id) = v.as_str() {
                        exact.insert(k.clone(), id.to_string());
                        lower.insert(k.to_ascii_lowercase(), id.to_string());
                    }
                }
            }
        }
        (exact, lower)
    })
}

pub const SLOT_PROMPT_DELAY_S: f64 = 0.4;
pub const FILAMENT_TYPE_ORDER: &[&str] =
    &["PLA", "PETG", "ABS", "ASA", "TPU", "PLA-CF", "PETG-CF"];

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct FilamentProfile {
    #[serde(deserialize_with = "de_lenient_string")]
    pub id: String,
    #[serde(deserialize_with = "de_lenient_string")]
    pub source: String,
    #[serde(deserialize_with = "de_lenient_string")]
    pub filament_id: String,
    #[serde(deserialize_with = "de_lenient_string")]
    pub name: String,
    #[serde(deserialize_with = "de_lenient_string")]
    pub brand: String,
    #[serde(rename = "type", deserialize_with = "de_lenient_string")]
    pub material_type: String,
    #[serde(deserialize_with = "de_lenient_string")]
    pub color: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub based_on: Option<String>,
    #[serde(deserialize_with = "de_lenient_i64")]
    pub nozzle_temp: i64,
    #[serde(deserialize_with = "de_lenient_i64")]
    pub nozzle_first: i64,
    #[serde(deserialize_with = "de_lenient_i64")]
    pub min_temp: i64,
    #[serde(deserialize_with = "de_lenient_i64")]
    pub max_temp: i64,
    #[serde(deserialize_with = "de_lenient_i64")]
    pub bed_temp: i64,
    #[serde(deserialize_with = "de_lenient_f64")]
    pub pressure_advance: f64,
    #[serde(deserialize_with = "de_lenient_f64")]
    pub flow_ratio: f64,
    #[serde(deserialize_with = "de_lenient_f64")]
    pub retract_length: f64,
    #[serde(deserialize_with = "de_lenient_f64")]
    pub retract_speed: f64,
    #[serde(deserialize_with = "de_lenient_i64")]
    pub fan_min: i64,
    #[serde(deserialize_with = "de_lenient_i64")]
    pub fan_max: i64,
    #[serde(flatten, default, skip_serializing_if = "BTreeMap::is_empty")]
    pub extra: BTreeMap<String, Value>,
}

impl Default for FilamentProfile {
    fn default() -> Self {
        Self {
            id: String::new(),
            source: "custom".to_string(),
            filament_id: String::new(),
            name: String::new(),
            brand: String::new(),
            material_type: String::new(),
            color: String::new(),
            based_on: None,
            nozzle_temp: 0,
            nozzle_first: 0,
            min_temp: 0,
            max_temp: 0,
            bed_temp: 0,
            pressure_advance: 0.0,
            flow_ratio: 0.0,
            retract_length: 0.0,
            retract_speed: 0.0,
            fan_min: 0,
            fan_max: 0,
            extra: BTreeMap::new(),
        }
    }
}

fn is_zero_f64(v: &f64) -> bool {
    v.abs() <= 1.0e-12
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct CfsSlotRecord {
    #[serde(deserialize_with = "de_lenient_bool")]
    pub loaded: bool,
    #[serde(deserialize_with = "de_lenient_string")]
    pub filament: String,
    #[serde(rename = "type", deserialize_with = "de_lenient_string")]
    pub material_type: String,
    #[serde(deserialize_with = "de_lenient_string")]
    pub name: String,
    #[serde(deserialize_with = "de_lenient_string")]
    pub brand: String,
    #[serde(deserialize_with = "de_lenient_string")]
    pub color: String,
    #[serde(deserialize_with = "de_lenient_string")]
    pub filament_id: String,
    #[serde(deserialize_with = "de_lenient_string")]
    pub source: String,
    #[serde(deserialize_with = "de_lenient_i64")]
    pub nozzle_temp: i64,
    #[serde(deserialize_with = "de_lenient_i64")]
    pub nozzle_first: i64,
    #[serde(deserialize_with = "de_lenient_i64")]
    pub min_temp: i64,
    #[serde(deserialize_with = "de_lenient_i64")]
    pub max_temp: i64,
    #[serde(deserialize_with = "de_lenient_i64")]
    pub bed_temp: i64,
    #[serde(deserialize_with = "de_lenient_f64")]
    pub pressure_advance: f64,
    #[serde(default, skip_serializing_if = "is_zero_f64", deserialize_with = "de_lenient_f64")]
    pub pa_exponent: f64,
    #[serde(default, skip_serializing_if = "is_zero_f64", deserialize_with = "de_lenient_f64")]
    pub pa_ref_velocity: f64,
    #[serde(default, skip_serializing_if = "is_zero_f64", deserialize_with = "de_lenient_f64")]
    pub flow_droop: f64,
    #[serde(default, skip_serializing_if = "is_zero_f64", deserialize_with = "de_lenient_f64")]
    pub pa_scale: f64,
    #[serde(default, skip_serializing_if = "is_zero_f64", deserialize_with = "de_lenient_f64")]
    pub smart_prime_ts: f64,
    #[serde(default, skip_serializing_if = "is_zero_f64", deserialize_with = "de_lenient_f64")]
    pub smart_prime_temp: f64,
    #[serde(default, skip_serializing_if = "is_zero_f64", deserialize_with = "de_lenient_f64")]
    pub smart_prime_nozzle: f64,
    #[serde(default, skip_serializing_if = "is_zero_f64", deserialize_with = "de_lenient_f64")]
    pub smart_prime_m221_pct: f64,
    #[serde(default, skip_serializing_if = "is_zero_f64", deserialize_with = "de_lenient_f64")]
    pub smart_prime_z_adj: f64,
    #[serde(default, skip_serializing_if = "is_zero_f64", deserialize_with = "de_lenient_f64")]
    pub max_clean_flow: f64,
    #[serde(deserialize_with = "de_lenient_f64")]
    pub flow_ratio: f64,
    #[serde(deserialize_with = "de_lenient_f64")]
    pub retract_length: f64,
    #[serde(deserialize_with = "de_lenient_f64")]
    pub retract_speed: f64,
    #[serde(deserialize_with = "de_lenient_i64")]
    pub fan_min: i64,
    #[serde(deserialize_with = "de_lenient_i64")]
    pub fan_max: i64,
    #[serde(flatten, default, skip_serializing_if = "BTreeMap::is_empty")]
    pub extra: BTreeMap<String, Value>,
}

impl Default for CfsSlotRecord {
    fn default() -> Self {
        Self {
            loaded: false,
            filament: String::new(),
            material_type: String::new(),
            name: String::new(),
            brand: String::new(),
            color: String::new(),
            filament_id: String::new(),
            source: "empty".to_string(),
            nozzle_temp: 0,
            nozzle_first: 0,
            min_temp: 0,
            max_temp: 0,
            bed_temp: 0,
            pressure_advance: 0.0,
            pa_exponent: 0.0,
            pa_ref_velocity: 0.0,
            flow_droop: 0.0,
            pa_scale: 0.0,
            smart_prime_ts: 0.0,
            smart_prime_temp: 0.0,
            smart_prime_nozzle: 0.0,
            smart_prime_m221_pct: 0.0,
            smart_prime_z_adj: 0.0,
            max_clean_flow: 0.0,
            flow_ratio: 0.0,
            retract_length: 0.0,
            retract_speed: 0.0,
            fan_min: 0,
            fan_max: 0,
            extra: BTreeMap::new(),
        }
    }
}

impl CfsSlotRecord {
    pub fn from_profile(
        fil: Option<&FilamentProfile>,
        fallback_name: &str,
        colour_override: &str,
        source: &str,
    ) -> Self {
        let mut rec = Self::default();
        let mut chosen_colour = colour_override.to_string();
        if let Some(f) = fil {
            rec.filament = f.id.clone();
            rec.name = f.name.clone();
            rec.material_type = f.material_type.clone();
            rec.brand = f.brand.clone();
            rec.filament_id = f.filament_id.clone();
            rec.nozzle_temp = f.nozzle_temp;
            rec.nozzle_first = f.nozzle_first;
            rec.min_temp = f.min_temp;
            rec.max_temp = f.max_temp;
            rec.bed_temp = f.bed_temp;
            rec.pressure_advance = f.pressure_advance;
            rec.flow_ratio = f.flow_ratio;
            rec.retract_length = f.retract_length;
            rec.retract_speed = f.retract_speed;
            rec.fan_min = f.fan_min;
            rec.fan_max = f.fan_max;
            if chosen_colour.is_empty() {
                chosen_colour = f.color.clone();
            }
        } else {
            rec.name = fallback_name.to_string();
        }
        rec.loaded = true;
        rec.color = if chosen_colour.is_empty() {
            "FFFFFF".to_string()
        } else {
            chosen_colour
        };
        rec.source = source.to_string();
        rec
    }
}

fn json_cast_i64(val: Option<&Value>) -> i64 {
    let v = match val {
        Some(Value::Array(arr)) => arr.first(),
        other => other,
    };
    match v {
        None | Some(Value::Null) => 0,
        Some(Value::Number(n)) => n.as_f64().map(|f| f as i64).unwrap_or(0),
        Some(Value::String(s)) => {
            let t = s.trim();
            if t.is_empty() || t == "nil" {
                0
            } else {
                t.parse::<f64>().map(|f| f as i64).unwrap_or(0)
            }
        }
        _ => 0,
    }
}

fn json_cast_f64(val: Option<&Value>) -> f64 {
    let v = match val {
        Some(Value::Array(arr)) => arr.first(),
        other => other,
    };
    match v {
        None | Some(Value::Null) => 0.0,
        Some(Value::Number(n)) => n.as_f64().unwrap_or(0.0),
        Some(Value::String(s)) => {
            let t = s.trim();
            if t.is_empty() || t == "nil" {
                0.0
            } else {
                t.parse::<f64>().unwrap_or(0.0)
            }
        }
        _ => 0.0,
    }
}

/// Persistent CFS slot records, user filament library, `CFS_TOOL_MAP`, and OrcaSlicer `lane_data` publisher.
pub struct HarkCfsSlots {
    pub store_path: PathBuf,
    pub creality_dir: PathBuf,
    pub materials: Vec<FilamentProfile>,
    pub library: BTreeMap<String, FilamentProfile>,
    pub slots: BTreeMap<String, CfsSlotRecord>,
    pub revision: u64,
    pub tool_map: BTreeMap<String, String>,
    pub tool_map_file: String,
    pub tool_map_used: bool,
}

impl HarkCfsSlots {
    pub fn open(store_path: impl Into<PathBuf>, creality_dir: impl Into<PathBuf>) -> Self {
        let mut mgr = Self {
            store_path: store_path.into(),
            creality_dir: creality_dir.into(),
            materials: Vec::new(),
            library: BTreeMap::new(),
            slots: ALL_SLOTS
                .iter()
                .map(|&s| (s.to_string(), CfsSlotRecord::default()))
                .collect(),
            revision: 0,
            tool_map: BTreeMap::new(),
            tool_map_file: String::new(),
            tool_map_used: false,
        };
        mgr.load_creality_material_database();
        mgr.load_or_seed_store();
        mgr
    }

    pub fn from_klipper_config(cfg: &crate::config::KlipperConfig, config_dir: &Path) -> Self {
        const SEC: &str = "hark_cfs_slots";
        let default_store = config_dir.join("hark_cfs_slots.json");
        let store_path = cfg
            .get_raw(SEC, "store_path")
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(PathBuf::from)
            .unwrap_or(default_store);
        let creality_dir = cfg
            .get_raw(SEC, "creality_dir")
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from("/mnt/UDISK/creality/userdata/box"));
        Self::open(store_path, creality_dir)
    }

    pub fn map_targets() -> Vec<String> {
        let mut out: Vec<String> = CFS_SLOT_LETTERS.iter().map(|&s| s.to_string()).collect();
        out.push(EXTERNAL_SLOT.to_string());
        out
    }

    pub fn load_creality_material_database(&mut self) {
        let path = self.creality_dir.join("material_database.json");
        let Ok(bytes) = fs::read(&path) else {
            return;
        };
        let Ok(data) = serde_json::from_slice::<Value>(&bytes) else {
            return;
        };
        let Some(list) = data
            .get("result")
            .and_then(|r| r.get("list"))
            .and_then(Value::as_array)
        else {
            return;
        };
        let mut seen = FxHashMap::default();
        self.materials.clear();
        for entry in list {
            let base = entry.get("base").unwrap_or(entry);
            let kv = entry.get("kvParam").unwrap_or(&Value::Null);
            let name = base
                .get("name")
                .and_then(Value::as_str)
                .unwrap_or("")
                .trim();
            if name.is_empty() || seen.contains_key(name) {
                continue;
            }
            seen.insert(name.to_string(), true);
            let raw_id = match base.get("id") {
                Some(Value::String(s)) => s.clone(),
                Some(Value::Number(n)) => n.to_string(),
                _ => String::new(),
            };
            let mut min_temp = json_cast_i64(kv.get("nozzle_temperature_range_low"));
            if min_temp == 0 {
                min_temp = json_cast_i64(base.get("minTemp"));
            }
            let mut max_temp = json_cast_i64(kv.get("nozzle_temperature_range_high"));
            if max_temp == 0 {
                max_temp = json_cast_i64(base.get("maxTemp"));
            }
            self.materials.push(FilamentProfile {
                id: format!("cr-{raw_id}"),
                source: "creality".to_string(),
                filament_id: raw_id,
                name: name.to_string(),
                brand: base
                    .get("brand")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string(),
                material_type: base
                    .get("meterialType")
                    .or_else(|| base.get("materialType"))
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string(),
                color: String::new(),
                based_on: None,
                nozzle_temp: json_cast_i64(kv.get("nozzle_temperature")),
                nozzle_first: json_cast_i64(kv.get("nozzle_temperature_initial_layer")),
                min_temp,
                max_temp,
                bed_temp: json_cast_i64(kv.get("hot_plate_temp")),
                pressure_advance: json_cast_f64(kv.get("pressure_advance")),
                flow_ratio: json_cast_f64(kv.get("filament_flow_ratio")),
                retract_length: json_cast_f64(kv.get("filament_retraction_length")),
                retract_speed: json_cast_f64(kv.get("filament_retraction_speed")),
                fan_min: json_cast_i64(kv.get("fan_min_speed")),
                fan_max: json_cast_i64(kv.get("fan_max_speed")),
                extra: BTreeMap::new(),
            });
        }
    }

    fn seed_from_creality(&self) -> BTreeMap<String, CfsSlotRecord> {
        let mut slots: BTreeMap<String, CfsSlotRecord> = ALL_SLOTS
            .iter()
            .map(|&s| (s.to_string(), CfsSlotRecord::default()))
            .collect();
        let path = self.creality_dir.join("material_box_info.json");
        let Ok(bytes) = fs::read(&path) else {
            return slots;
        };
        let Ok(data) = serde_json::from_slice::<Value>(&bytes) else {
            return slots;
        };
        let Some(items) = data
            .get("Material")
            .and_then(|m| m.get("info"))
            .and_then(Value::as_array)
            .and_then(|arr| arr.first())
            .and_then(|first| first.get("list"))
            .and_then(Value::as_array)
        else {
            return slots;
        };
        for item in items {
            let Some(slot) = item.get("materialId").and_then(Value::as_str) else {
                continue;
            };
            if !slots.contains_key(slot) {
                continue;
            }
            let name = item.get("name").and_then(Value::as_str).unwrap_or("");
            let colour = norm_colour(item.get("color").and_then(Value::as_str).unwrap_or("#0000000"))
                .unwrap_or_else(|_| "000000".to_string());
            let source = if item.get("rfid").and_then(Value::as_bool) == Some(true) {
                "creality_rfid"
            } else {
                "creality"
            };
            let fil = self.find_filament(name);
            slots.insert(
                slot.to_string(),
                CfsSlotRecord::from_profile(fil, name, &colour, source),
            );
        }
        slots
    }

    fn load_or_seed_store(&mut self) {
        if let Ok(bytes) = fs::read(&self.store_path) {
            if let Ok(data) = serde_json::from_slice::<Value>(&bytes) {
                if let Some(slots_obj) = data.get("slots").and_then(Value::as_object) {
                    self.library.clear();
                    if let Some(lib_arr) = data.get("library").and_then(Value::as_array) {
                        for item in lib_arr {
                            if let Ok(fp) = serde_json::from_value::<FilamentProfile>(item.clone())
                            {
                                if !fp.id.is_empty() {
                                    self.library.insert(fp.id.clone(), fp);
                                }
                            }
                        }
                    }
                    let mut loaded_slots = BTreeMap::new();
                    for &s in &ALL_SLOTS {
                        let rec = slots_obj
                            .get(s)
                            .and_then(|v| serde_json::from_value::<CfsSlotRecord>(v.clone()).ok())
                            .unwrap_or_default();
                        loaded_slots.insert(s.to_string(), rec);
                    }
                    self.slots = loaded_slots;
                    self.revision = data
                        .get("revision")
                        .and_then(|v| serde_json::from_value::<u64>(v.clone()).ok().or_else(|| {
                            v.as_f64().filter(|f| *f >= 0.0).map(|f| f.round() as u64)
                        }))
                        .unwrap_or(0);
                    self.tool_map.clear();
                    let targets = Self::map_targets();
                    if let Some(tm_obj) = data
                        .get("tool_map")
                        .and_then(|t| t.get("map"))
                        .and_then(Value::as_object)
                    {
                        for (k, v) in tm_obj {
                            if let Some(vs) = v.as_str() {
                                if TOOL_NAMES.contains(&k.as_str())
                                    && targets.iter().any(|t| t == vs)
                                {
                                    self.tool_map.insert(k.clone(), vs.to_string());
                                }
                            }
                        }
                    }
                    self.tool_map_file = data
                        .get("tool_map")
                        .and_then(|t| t.get("file"))
                        .and_then(Value::as_str)
                        .unwrap_or("")
                        .to_string();

                    // Upgrade legacy slots saved before filament settings existed (`hark_cfs_slots.py:259-270`).
                    let mut upgraded = false;
                    let slot_keys: Vec<String> = self.slots.keys().cloned().collect();
                    for slot in slot_keys {
                        let maybe_upgrade = {
                            let rec = &self.slots[&slot];
                            if rec.loaded && rec.filament.is_empty() && !rec.name.is_empty() {
                                self.find_filament(&rec.name).map(|fil| {
                                    let mut up = CfsSlotRecord::from_profile(
                                        Some(fil),
                                        &rec.name,
                                        &rec.color,
                                        &rec.source,
                                    );
                                    up.extra = rec.extra.clone();
                                    up
                                })
                            } else {
                                None
                            }
                        };
                        if let Some(up_rec) = maybe_upgrade {
                            self.slots.insert(slot, up_rec);
                            upgraded = true;
                        }
                    }
                    if upgraded {
                        let _ = self.save(true);
                    }
                    return;
                }
            }
        }
        self.slots = self.seed_from_creality();
        let _ = self.save(true);
    }

    pub fn save(&mut self, slots_changed: bool) -> Result<(), String> {
        if slots_changed {
            self.revision = self.revision.saturating_add(1);
        }
        let lib_vec: Vec<&FilamentProfile> = self.library.values().collect();
        let payload = json!({
            "revision": self.revision,
            "slots": self.slots,
            "library": lib_vec,
            "tool_map": {
                "map": self.tool_map,
                "file": self.tool_map_file,
            },
        });
        write_json_atomic(&self.store_path, &payload, true)
    }

    pub fn find_filament(&self, key: &str) -> Option<&FilamentProfile> {
        if key.is_empty() {
            return None;
        }
        if let Some(f) = self.library.get(key) {
            return Some(f);
        }
        if let Some(f) = self.materials.iter().find(|m| m.id == key) {
            return Some(f);
        }
        let lower = key.to_ascii_lowercase();
        self.library
            .values()
            .find(|f| f.name.to_ascii_lowercase() == lower)
            .or_else(|| {
                self.materials
                    .iter()
                    .find(|m| m.name.to_ascii_lowercase() == lower)
            })
    }

    pub fn orca_filament_id(&self, rec: &CfsSlotRecord) -> String {
        let (exact, lower) = orca_ids_map();
        let mut candidates = vec![rec.name.as_str()];
        if let Some(fil) = self.library.get(&rec.filament) {
            if let Some(base) = fil.based_on.as_deref() {
                candidates.push(base);
            }
        }
        for raw_name in candidates {
            let base_name = raw_name.split(" @").next().unwrap_or("").trim();
            if base_name.is_empty() {
                continue;
            }
            if let Some(fid) = exact
                .get(base_name)
                .or_else(|| lower.get(&base_name.to_ascii_lowercase()))
            {
                return fid.clone();
            }
        }
        String::new()
    }

    /// Generate OrcaSlicer `lane1..lane4` object matching `hark_cfs_slots.py:_lane_values` 1:1.
    pub fn lane_values(&self, cfs_fitted: bool) -> Value {
        let visible: &[&str] = if cfs_fitted {
            &CFS_SLOT_LETTERS
        } else {
            &[EXTERNAL_SLOT]
        };
        let mut lanes = Map::new();
        for index in 0..CFS_SLOT_LETTERS.len() {
            let rec = visible
                .get(index)
                .and_then(|&slot| self.slots.get(slot))
                .cloned()
                .unwrap_or_default();
            let loaded = rec.loaded;
            let color = if loaded && !rec.color.is_empty() {
                format!("#{}", rec.color)
            } else {
                String::new()
            };
            lanes.insert(
                format!("lane{}", index + 1),
                json!({
                    "lane": index.to_string(),
                    "name": if loaded { rec.name.clone() } else { String::new() },
                    "material": if loaded { rec.material_type.clone() } else { String::new() },
                    "vendor": if loaded { rec.brand.clone() } else { String::new() },
                    "color": color,
                    "nozzle_temp": if loaded { rec.nozzle_temp } else { 0 },
                    "bed_temp": if loaded { rec.bed_temp } else { 0 },
                    "pressure_advance": if loaded { rec.pressure_advance } else { 0.0 },
                    "flow_ratio": if loaded { rec.flow_ratio } else { 0.0 },
                    "filament_id": if loaded { self.orca_filament_id(&rec) } else { String::new() },
                    "k2_filament": if loaded { rec.filament.clone() } else { String::new() },
                }),
            );
        }
        Value::Object(lanes)
    }

    fn map_in_force(&self, ps: &PrintStateSnapshot) -> BTreeMap<String, String> {
        if self.tool_map.is_empty() {
            return BTreeMap::new();
        }
        if !self.tool_map_file.is_empty()
            && (ps.state == "printing" || ps.state == "paused")
            && ps.filename.trim_start_matches('/') != self.tool_map_file
        {
            return BTreeMap::new();
        }
        self.tool_map.clone()
    }

    pub fn tool_slots(&self, cfs_fitted: bool, ps: &PrintStateSnapshot) -> BTreeMap<String, String> {
        let explicit = self.map_in_force(ps);
        let mut out = BTreeMap::new();
        if !cfs_fitted {
            for (i, &tool) in TOOL_NAMES.iter().enumerate() {
                let slot = if i == 0
                    || explicit.get(tool).map(String::as_str) == Some(EXTERNAL_SLOT)
                {
                    EXTERNAL_SLOT
                } else {
                    ""
                };
                out.insert(tool.to_string(), slot.to_string());
            }
            return out;
        }
        let external = explicit.values().any(|v| v == EXTERNAL_SLOT);
        for (i, &tool) in TOOL_NAMES.iter().enumerate() {
            let slot = explicit
                .get(tool)
                .cloned()
                .unwrap_or_else(|| {
                    if external {
                        EXTERNAL_SLOT.to_string()
                    } else {
                        CFS_SLOT_LETTERS[i].to_string()
                    }
                });
            out.insert(tool.to_string(), slot);
        }
        out
    }

    pub fn map_external(tools: &BTreeMap<String, String>) -> bool {
        let used: Vec<&str> = tools
            .values()
            .map(String::as_str)
            .filter(|s| !s.is_empty())
            .collect();
        !used.is_empty() && used.iter().all(|&s| s == EXTERNAL_SLOT)
    }

    /// Poll print state so a `CFS_TOOL_MAP` auto-clears when its print finishes.
    pub fn watch_tool_map(&mut self, host: &mut dyn HostAdapter, ps: &PrintStateSnapshot) {
        if self.tool_map.is_empty() {
            return;
        }
        if ps.state == "printing" || ps.state == "paused" {
            self.tool_map_used = true;
        } else if self.tool_map_used {
            self.clear_tool_map();
            host.respond_info("Tool map cleared: the print is over");
        }
    }

    /// On restart, keep a saved `CFS_TOOL_MAP` only if PLR (`hark_plr`) has a pending resume.
    pub fn on_ready_check_plr(&mut self, plr_available: bool) {
        if !self.tool_map.is_empty() && !plr_available {
            self.clear_tool_map();
        }
    }

    pub fn clear_tool_map(&mut self) {
        if !self.tool_map.is_empty() || !self.tool_map_file.is_empty() {
            self.tool_map.clear();
            self.tool_map_file.clear();
            self.tool_map_used = false;
            let _ = self.save(false);
        }
    }

    pub fn parse_slot_param(raw: &str) -> Result<String, String> {
        let up = raw.trim().to_ascii_uppercase();
        let mapped = match up.as_str() {
            "0" => "A",
            "1" => "B",
            "2" => "C",
            "3" => "D",
            "EXT" | "EXTERNAL" => EXTERNAL_SLOT,
            other => other,
        };
        if ALL_SLOTS.contains(&mapped) {
            Ok(mapped.to_string())
        } else {
            Err("SLOT must be A, B, C, D or E (external spool)".to_string())
        }
    }

    fn parse_tool_map_value(tool: &str, raw: &str) -> Result<String, String> {
        let up = raw.trim().to_ascii_uppercase();
        if matches!(up.as_str(), "" | "-" | "AUTO" | "DEFAULT") {
            return Ok(String::new());
        }
        if matches!(up.as_str(), "E" | "EXT" | "EXTERNAL" | "SPOOL") {
            return Ok(EXTERNAL_SLOT.to_string());
        }
        let (box_idx, letter) = if let Ok(num) = up.parse::<usize>() {
            if !(1..=4 * MAX_CFS_BOXES).contains(&num) {
                return Err(format!(
                    "{tool} must be a slot: A, B, C, D, or E for the external spool"
                ));
            }
            (((num - 1) / 4) + 1, CFS_SLOT_LETTERS[(num - 1) % 4])
        } else if up.len() == 1 && CFS_SLOT_LETTERS.contains(&up.as_str()) {
            (1, CFS_SLOT_LETTERS.iter().copied().find(|&s| s == up).unwrap())
        } else if up.len() == 2
            && up.as_bytes()[0].is_ascii_digit()
            && CFS_SLOT_LETTERS.contains(&&up[1..2])
        {
            let b = (up.as_bytes()[0] - b'0') as usize;
            if b == 0 || b > MAX_CFS_BOXES {
                return Err(format!(
                    "{tool} must be a slot: A, B, C, D, or E for the external spool"
                ));
            }
            (
                b,
                CFS_SLOT_LETTERS
                    .iter()
                    .copied()
                    .find(|&s| s == &up[1..2])
                    .unwrap(),
            )
        } else {
            return Err(format!(
                "{tool} must be a slot: A, B, C, D, or E for the external spool"
            ));
        };
        if box_idx > SUPPORTED_CFS_BOXES {
            return Err(format!(
                "{tool}={raw}: only CFS box 1 is supported so far (slots A, B, C, D)"
            ));
        }
        Ok(letter.to_string())
    }

    fn apply_setting_params_to_slot(rec: &mut CfsSlotRecord, gcmd: &GcodeParams) -> Result<(), String> {
        if let Some(v) = gcmd.get_i64("NOZZLE", None)? {
            rec.nozzle_temp = v.clamp(0, 500);
        }
        if let Some(v) = gcmd.get_i64("NOZZLE_FIRST", None)? {
            rec.nozzle_first = v.clamp(0, 500);
        }
        if let Some(v) = gcmd.get_i64("MIN_TEMP", None)? {
            rec.min_temp = v.clamp(0, 500);
        }
        if let Some(v) = gcmd.get_i64("MAX_TEMP", None)? {
            rec.max_temp = v.clamp(0, 500);
        }
        if let Some(v) = gcmd.get_i64("BED", None)? {
            rec.bed_temp = v.clamp(0, 500);
        }
        if let Some(v) = gcmd.get_f64("PA", None)? {
            rec.pressure_advance = v.clamp(0.0, 10.0);
        }
        if let Some(v) = gcmd.get_f64("PA_EXP", None)? {
            rec.pa_exponent = if v > 0.0 { v.clamp(0.25, 1.0) } else { 0.0 };
        }
        if let Some(v) = gcmd.get_f64("PA_VC", None)? {
            rec.pa_ref_velocity = v.clamp(0.0, 50.0);
        }
        if let Some(v) = gcmd.get_f64("FLOW_DROOP", None)? {
            rec.flow_droop = v.clamp(-1.0e-3, 5.0e-3);
        }
        if let Some(v) = gcmd.get_f64("PA_SCALE", None)? {
            rec.pa_scale = v.clamp(0.0, 5.0);
        }
        if let Some(v) = gcmd.get_f64("CAL_TS", None)? {
            rec.smart_prime_ts = v.max(0.0);
        }
        if let Some(v) = gcmd.get_f64("CAL_TEMP", None)? {
            rec.smart_prime_temp = v.clamp(0.0, 500.0);
        }
        if let Some(v) = gcmd.get_f64("CAL_NOZZLE", None)? {
            rec.smart_prime_nozzle = v.clamp(0.0, 4.0);
        }
        if let Some(v) = gcmd.get_f64("M221", None)? {
            rec.smart_prime_m221_pct = if v > 1.0 { v.clamp(85.0, 115.0) } else { 0.0 };
        }
        if let Some(v) = gcmd.get_f64("Z_ADJ", None)? {
            rec.smart_prime_z_adj = v.clamp(-0.08, 0.08);
        }
        if let Some(v) = gcmd.get_f64("MAX_FLOW", None)? {
            rec.max_clean_flow = v.clamp(0.0, 200.0);
        }
        if let Some(v) = gcmd.get_f64("FLOW", None)? {
            rec.flow_ratio = v.clamp(0.0, 10.0);
        }
        if let Some(v) = gcmd.get_f64("RETRACT", None)? {
            rec.retract_length = v.clamp(0.0, 10.0);
        }
        if let Some(v) = gcmd.get_f64("RETRACT_SPEED", None)? {
            rec.retract_speed = v.clamp(0.0, 500.0);
        }
        if let Some(v) = gcmd.get_i64("FAN_MIN", None)? {
            rec.fan_min = v.clamp(0, 500);
        }
        if let Some(v) = gcmd.get_i64("FAN_MAX", None)? {
            rec.fan_max = v.clamp(0, 500);
        }
        Ok(())
    }

    pub fn describe_slot(&self, slot: &str) -> String {
        let label = if slot == EXTERNAL_SLOT {
            "External spool"
        } else {
            slot
        };
        let Some(rec) = self.slots.get(slot) else {
            return format!("{label}: empty");
        };
        if !rec.loaded {
            return format!("{label}: empty");
        }
        let mut out = format!(
            "{label}: {} {} ({}",
            colour_display_name(&rec.color),
            rec.name,
            rec.material_type
        );
        if rec.nozzle_temp > 0 {
            out.push_str(&format!(", {}C", rec.nozzle_temp));
        }
        if rec.pressure_advance > 0.0 {
            out.push_str(&format!(", PA {:.3}", rec.pressure_advance));
        }
        out.push(')');
        out
    }

    fn all_filaments(&self) -> Vec<&FilamentProfile> {
        let mut out: Vec<&FilamentProfile> = self.library.values().collect();
        out.extend(self.materials.iter());
        out
    }

    fn available_material_types(&self) -> Vec<String> {
        let mut present: Vec<String> = self
            .all_filaments()
            .into_iter()
            .map(|m| m.material_type.trim().to_string())
            .filter(|t| !t.is_empty())
            .collect();
        present.sort();
        present.dedup();
        let mut ordered = Vec::new();
        for &known in FILAMENT_TYPE_ORDER {
            if present.iter().any(|p| p == known) {
                ordered.push(known.to_string());
            }
        }
        for p in present {
            if !ordered.contains(&p) {
                ordered.push(p);
            }
        }
        if ordered.is_empty() {
            FILAMENT_TYPE_ORDER.iter().map(|s| (*s).to_string()).collect()
        } else {
            ordered
        }
    }

    fn quote_gcode_val(v: &str) -> String {
        format!("\"{}\"", v.replace('"', ""))
    }

    fn emit_prompt(
        &self,
        host: &mut dyn HostAdapter,
        title: &str,
        lines: &[String],
        buttons: &[(String, String, &'static str)],
        footer: &[(String, String, &'static str)],
    ) {
        let mut out = vec![
            "action:prompt_end".to_string(),
            format!("action:prompt_begin {title}"),
        ];
        for l in lines {
            out.push(format!("action:prompt_text {l}"));
        }
        if !buttons.is_empty() {
            out.push("action:prompt_button_group_start".to_string());
            for (i, (label, gcode, style)) in buttons.iter().enumerate() {
                if i > 0 && i % 3 == 0 {
                    out.push("action:prompt_button_group_end".to_string());
                    out.push("action:prompt_button_group_start".to_string());
                }
                out.push(format!("action:prompt_button {label}|{gcode}|{style}"));
            }
            out.push("action:prompt_button_group_end".to_string());
        }
        for (label, gcode, style) in footer {
            out.push(format!("action:prompt_footer_button {label}|{gcode}|{style}"));
        }
        out.push("action:prompt_show".to_string());
        host.emit_prompt_delayed(SLOT_PROMPT_DELAY_S, &out);
    }

    pub fn cmd_cfs_slots(&self, host: &mut dyn HostAdapter, cfs_fitted: bool) {
        let visible: &[&str] = if cfs_fitted {
            &CFS_SLOT_LETTERS
        } else {
            &[EXTERNAL_SLOT]
        };
        let lines: Vec<String> = visible.iter().map(|s| self.describe_slot(s)).collect();
        host.respond_info(&lines.join("\n"));
        let title = if cfs_fitted {
            "CFS slots"
        } else {
            "External spool"
        };
        let buttons: Vec<(String, String, &'static str)> = visible
            .iter()
            .map(|&s| {
                let lbl = if s == EXTERNAL_SLOT {
                    "Edit spool".to_string()
                } else {
                    format!("Edit {s}")
                };
                (lbl, format!("CFS_SLOT_EDIT SLOT={s}"), "primary")
            })
            .collect();
        let footer = vec![(
            "Close".to_string(),
            "CFS_SLOTS_CLOSE".to_string(),
            "secondary",
        )];
        self.emit_prompt(host, title, &lines, &buttons, &footer);
    }

    pub fn cmd_cfs_slots_close(&self, host: &mut dyn HostAdapter) {
        host.respond_raw("// action:prompt_end");
    }

    pub fn cmd_cfs_slot_edit(
        &self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let slot = Self::parse_slot_param(gcmd.req_str("SLOT")?)?;
        let mtype = gcmd.get_str("TYPE");
        let name = gcmd.get_str("NAME");
        let back = vec![("Back".to_string(), "CFS_SLOTS".to_string(), "secondary")];
        if mtype.is_none() {
            let mut buttons: Vec<(String, String, &'static str)> = self
                .available_material_types()
                .into_iter()
                .map(|t| {
                    (
                        t.clone(),
                        format!("CFS_SLOT_EDIT SLOT={slot} TYPE={t}"),
                        "primary",
                    )
                })
                .collect();
            buttons.push((
                "Empty".to_string(),
                format!("CFS_SLOT_CLEAR SLOT={slot} MENU=1"),
                "warning",
            ));
            self.emit_prompt(
                host,
                &format!("Slot {slot}: material type"),
                &[self.describe_slot(&slot)],
                &buttons,
                &back,
            );
        } else if name.is_none() {
            let mt = mtype.unwrap();
            let mut mats: Vec<&FilamentProfile> = self
                .all_filaments()
                .into_iter()
                .filter(|m| m.material_type == mt)
                .collect();
            mats.sort_by(|a, b| {
                (a.source == "creality", a.brand != "Creality", &a.name).cmp(&(
                    b.source == "creality",
                    b.brand != "Creality",
                    &b.name,
                ))
            });
            let buttons: Vec<(String, String, &'static str)> = mats
                .into_iter()
                .map(|m| {
                    (
                        m.name.clone(),
                        format!(
                            "CFS_SLOT_EDIT SLOT={slot} TYPE={mt} NAME={}",
                            Self::quote_gcode_val(&m.name)
                        ),
                        "primary",
                    )
                })
                .collect();
            self.emit_prompt(
                host,
                &format!("Slot {slot}: {mt} material"),
                &[self.describe_slot(&slot)],
                &buttons,
                &back,
            );
        } else {
            let nm = name.unwrap();
            let buttons: Vec<(String, String, &'static str)> = NAMED_COLOURS
                .iter()
                .map(|&(cname, hex)| {
                    (
                        cname.to_string(),
                        format!(
                            "CFS_SLOT_SET SLOT={slot} NAME={} COLOR={hex} MENU=1",
                            Self::quote_gcode_val(nm)
                        ),
                        "primary",
                    )
                })
                .collect();
            self.emit_prompt(
                host,
                &format!("Slot {slot}: {nm} colour"),
                &[format!("Other colours: CFS_SLOT_SET SLOT={slot} COLOR=RRGGBB")],
                &buttons,
                &back,
            );
        }
        Ok(())
    }

    pub fn cmd_cfs_slot_set_ex(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
        cfs_fitted: bool,
    ) -> Result<(), String> {
        let slot = Self::parse_slot_param(gcmd.req_str("SLOT")?)?;
        let mut rec = self.slots.get(&slot).cloned().unwrap_or_default();
        let prev_loaded = rec.loaded;
        let prev_type = rec.material_type.clone();
        let prev_color = rec.color.clone();
        let prev_brand = rec.brand.clone();
        let colour = match gcmd.get_str("COLOR") {
            Some(c) => norm_colour(c)?,
            None => String::new(),
        };
        let replaced_profile = gcmd.has("FILAMENT") || gcmd.has("NAME");
        if let Some(key) = gcmd.get_str("FILAMENT").or_else(|| gcmd.get_str("NAME")) {
            let fil = self.find_filament(key).cloned();
            if fil.is_none() && gcmd.has("FILAMENT") {
                return Err(format!("Unknown filament {key:?}"));
            }
            let use_col = if !colour.is_empty() {
                colour
            } else {
                rec.color.clone()
            };
            rec = CfsSlotRecord::from_profile(fil.as_ref(), key, &use_col, "manual");
        } else if !colour.is_empty() {
            rec.color = colour;
        }
        if let Some(t) = gcmd.get_str("TYPE") {
            rec.material_type = t.to_string();
        }
        if let Some(b) = gcmd.get_str("BRAND") {
            rec.brand = b.to_string();
        }
        // Changing a loaded spool's material, color, or brand invalidates cached SmartPrime
        // calibration so the next print recalibrates automatically (unless explicit CAL_TS was passed).
        if !replaced_profile && prev_loaded && !gcmd.has("CAL_TS") {
            let type_changed = !rec.material_type.eq_ignore_ascii_case(&prev_type);
            let color_changed = !rec.color.eq_ignore_ascii_case(&prev_color);
            let brand_changed = !rec.brand.eq_ignore_ascii_case(&prev_brand);
            if type_changed || color_changed || brand_changed {
                rec.smart_prime_ts = 0.0;
                rec.smart_prime_temp = 0.0;
                rec.smart_prime_nozzle = 0.0;
                rec.pa_exponent = 0.0;
                rec.pa_ref_velocity = 0.0;
                rec.flow_droop = 0.0;
                rec.pa_scale = 0.0;
                rec.max_clean_flow = 0.0;
                if type_changed {
                    if !gcmd.has("PA") {
                        rec.pressure_advance = 0.0;
                    }
                    if !gcmd.has("FLOW") {
                        rec.flow_ratio = 0.0;
                    }
                }
            }
        }
        Self::apply_setting_params_to_slot(&mut rec, gcmd)?;
        if rec.name.is_empty() || rec.material_type.is_empty() {
            return Err(format!("Slot {slot} needs a filament, or NAME and TYPE"));
        }
        rec.loaded = true;
        rec.source = "manual".to_string();
        self.slots.insert(slot.clone(), rec);
        self.save(true)?;
        host.respond_info(&format!("Slot updated: {}", self.describe_slot(&slot)));
        if gcmd.get_i64("MENU", Some(0))?.unwrap_or(0) != 0 {
            self.cmd_cfs_slots(host, cfs_fitted);
        }
        Ok(())
    }

    pub fn cmd_cfs_slot_set(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        self.cmd_cfs_slot_set_ex(host, gcmd, true)
    }

    pub fn cmd_cfs_slot_clear_ex(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
        cfs_fitted: bool,
    ) -> Result<(), String> {
        let slot = Self::parse_slot_param(gcmd.req_str("SLOT")?)?;
        let mut empty = CfsSlotRecord::default();
        empty.source = "manual".to_string();
        self.slots.insert(slot.clone(), empty);
        self.save(true)?;
        host.respond_info(&format!("CFS slot {slot} marked empty"));
        if gcmd.get_i64("MENU", Some(0))?.unwrap_or(0) != 0 {
            self.cmd_cfs_slots(host, cfs_fitted);
        }
        Ok(())
    }

    pub fn cmd_cfs_slot_clear(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        self.cmd_cfs_slot_clear_ex(host, gcmd, true)
    }

    /// Clear cached SmartPrime / rheology calibration for `slot` (`A..E`) so the next print
    /// runs a full filament calibration. When `reset_priors` is true, also resets learned
    /// `pressure_advance` to `0.0` and restores `flow_ratio` to the base profile default (or `0.0`).
    /// Returns `Ok(true)` if any persisted slot field changed and was saved to disk.
    pub fn invalidate_slot_calibration(
        &mut self,
        slot: &str,
        reset_priors: bool,
    ) -> Result<bool, String> {
        let slot = Self::parse_slot_param(slot)?;
        let Some(existing) = self.slots.get(&slot) else {
            return Ok(false);
        };
        if !existing.loaded {
            return Ok(false);
        }
        let base_flow = if !existing.filament.is_empty() {
            self.find_filament(&existing.filament)
                .map(|f| f.flow_ratio)
                .unwrap_or(0.0)
        } else {
            0.0
        };
        let mut changed = false;
        if let Some(rec) = self.slots.get_mut(&slot) {
            if rec.smart_prime_ts != 0.0
                || rec.smart_prime_temp != 0.0
                || rec.smart_prime_nozzle != 0.0
                || rec.smart_prime_m221_pct != 0.0
                || rec.smart_prime_z_adj.abs() > 1.0e-9
                || rec.pa_exponent != 0.0
                || rec.pa_ref_velocity != 0.0
                || rec.flow_droop.abs() > 1.0e-12
                || rec.pa_scale != 0.0
                || rec.max_clean_flow != 0.0
            {
                changed = true;
            }
            rec.smart_prime_ts = 0.0;
            rec.smart_prime_temp = 0.0;
            rec.smart_prime_nozzle = 0.0;
            rec.smart_prime_m221_pct = 0.0;
            rec.smart_prime_z_adj = 0.0;
            rec.pa_exponent = 0.0;
            rec.pa_ref_velocity = 0.0;
            rec.flow_droop = 0.0;
            rec.pa_scale = 0.0;
            rec.max_clean_flow = 0.0;
            if reset_priors {
                if rec.pressure_advance != 0.0 || (rec.flow_ratio - base_flow).abs() > 1.0e-6 {
                    changed = true;
                }
                rec.pressure_advance = 0.0;
                rec.flow_ratio = base_flow;
            }
        }
        if changed {
            self.save(true)?;
        }
        Ok(changed)
    }

    pub fn cmd_cfs_slot_invalidate_cal(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
        cfs_fitted: bool,
    ) -> Result<Vec<String>, String> {
        let raw_slot = gcmd
            .get_str("SLOT")
            .unwrap_or(if cfs_fitted { "ALL" } else { EXTERNAL_SLOT })
            .trim()
            .to_ascii_uppercase();
        let reset_priors = gcmd.get_i64("RESET_PRIORS", Some(1))?.unwrap_or(1) != 0;
        let reason = gcmd.get_str("REASON").unwrap_or("manual").trim();
        let targets: Vec<String> = if raw_slot == "ALL" {
            ALL_SLOTS.iter().map(|s| (*s).to_string()).collect()
        } else {
            vec![Self::parse_slot_param(&raw_slot)?]
        };
        let mut invalidated_any = false;
        for slot in &targets {
            if self.invalidate_slot_calibration(slot, reset_priors)? {
                invalidated_any = true;
                host.respond_info(&format!(
                    "SmartPrime: invalidated slot {slot} calibration ({reason}); next print will recalibrate"
                ));
            }
        }
        if !invalidated_any && reason.eq_ignore_ascii_case("manual") {
            let label = if raw_slot == "ALL" {
                "all slots".to_string()
            } else {
                format!("slot {}", targets[0])
            };
            host.respond_info(&format!(
                "SmartPrime: {label} calibration cleared; next print will recalibrate"
            ));
        }
        Ok(targets)
    }

    /// Surface an interactive Mainsail / Fluidd `action:prompt_*` warning dialog when a print's
    /// sliced material conflicts with the filament loaded in the target slot.
    pub fn cmd_print_material_mismatch_prompt(
        &self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let filename = gcmd.req_str("FILENAME")?.trim();
        if filename.is_empty() {
            return Err("PRINT_MATERIAL_MISMATCH_PROMPT requires FILENAME".to_string());
        }
        let slot = gcmd
            .get_str("SLOT")
            .and_then(|s| Self::parse_slot_param(s).ok())
            .unwrap_or_else(|| EXTERNAL_SLOT.to_string());
        let file_mat = gcmd.get_str("FILE_MATERIAL").unwrap_or("").trim();
        let slot_mat = gcmd.get_str("SLOT_MATERIAL").unwrap_or("").trim();
        let slot_name = gcmd.get_str("SLOT_NAME").unwrap_or("").trim();
        let extr_t = gcmd.get_f64("EXTR_TEMP", Some(0.0))?.unwrap_or(0.0);
        let bed_t = gcmd.get_f64("BED_TEMP", Some(0.0))?.unwrap_or(0.0);

        let file_desc = match (!file_mat.is_empty(), extr_t > 0.0 || bed_t > 0.0) {
            (true, true) => format!("{file_mat} ({extr_t:.0}C / {bed_t:.0}C)"),
            (true, false) => file_mat.to_string(),
            (false, true) => format!("Temp {extr_t:.0}C / {bed_t:.0}C"),
            (false, false) => "Unknown".to_string(),
        };
        let slot_desc = if !slot_name.is_empty() && !slot_mat.is_empty() {
            format!("{slot_name} ({slot_mat})")
        } else if !slot_mat.is_empty() {
            slot_mat.to_string()
        } else {
            self.describe_slot(&slot)
        };
        let lines = vec![
            format!("File: {filename}"),
            format!("Sliced for: {file_desc}"),
            format!("Loaded in Slot {slot}: {slot_desc}"),
        ];
        host.respond_info(&format!(
            "Material mismatch: '{filename}' is sliced for {file_desc}, but Slot {slot} has {slot_desc} loaded."
        ));

        let safe_for_btn = !filename.contains('|') && !filename.contains('\n') && !filename.contains('\r');
        let mut buttons: Vec<(String, String, &'static str)> = Vec::new();
        if safe_for_btn && !file_mat.is_empty() && !file_mat.contains('|') {
            buttons.push((
                format!("Set Slot {slot} -> {file_mat} & Print"),
                format!(
                    "PRINT_START_OVERRIDE FILENAME={} SET_SLOT={slot} SET_MATERIAL={}",
                    Self::quote_gcode_val(filename),
                    Self::quote_gcode_val(file_mat)
                ),
                "primary",
            ));
        }
        if safe_for_btn {
            buttons.push((
                "Print Anyway".to_string(),
                format!(
                    "PRINT_START_OVERRIDE FILENAME={}",
                    Self::quote_gcode_val(filename)
                ),
                "warning",
            ));
        }
        let footer = vec![(
            "Cancel".to_string(),
            "CFS_SLOTS_CLOSE".to_string(),
            "secondary",
        )];
        self.emit_prompt(host, "Material Mismatch Warning", &lines, &buttons, &footer);
        Ok(())
    }

    /// Confirm starting a print after a material mismatch dialog, optionally updating the target
    /// slot profile first (which clears stale SmartPrime calibration and syncs `lane_data`).
    pub fn cmd_print_start_override(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
        cfs_fitted: bool,
    ) -> Result<Option<String>, String> {
        let filename = gcmd.req_str("FILENAME")?.trim().trim_start_matches('/');
        if filename.is_empty()
            || filename.contains('\n')
            || filename.contains('\r')
            || filename.contains('\0')
        {
            return Err("PRINT_START_OVERRIDE requires a valid FILENAME".to_string());
        }
        host.respond_raw("// action:prompt_end");
        let mut updated_slot: Option<String> = None;
        if let Some(raw_mat) = gcmd.get_str("SET_MATERIAL").map(str::trim).filter(|s| !s.is_empty())
        {
            let slot = gcmd
                .get_str("SET_SLOT")
                .map(Self::parse_slot_param)
                .transpose()?
                .unwrap_or_else(|| EXTERNAL_SLOT.to_string());
            let mat_up = raw_mat.to_ascii_uppercase();
            let gen_name = format!("Generic {mat_up}");
            let set_cmd = GcodeParams::parse_line(&format!(
                "CFS_SLOT_SET SLOT={slot} NAME={} TYPE={} PA=0",
                Self::quote_gcode_val(&gen_name),
                Self::quote_gcode_val(&mat_up),
            ));
            self.cmd_cfs_slot_set_ex(host, &set_cmd, cfs_fitted)?;
            updated_slot = Some(slot);
        }
        let escaped = filename.replace('\\', "\\\\").replace('"', "\\\"");
        host.run_gcode(&format!("SDCARD_PRINT_FILE FILENAME=\"{escaped}\""))?;
        Ok(updated_slot)
    }

    pub fn cmd_cfs_slot_apply(
        &self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
        mut pid_profiles: Option<&mut HarkPidProfiles>,
    ) -> Result<(), String> {
        let slot = Self::parse_slot_param(gcmd.req_str("SLOT")?)?;
        let Some(rec) = self.slots.get(&slot) else {
            return Ok(());
        };
        if !rec.loaded {
            return Ok(());
        }
        if rec.pressure_advance > 0.0 {
            if rec.pa_exponent > 0.0 {
                let vc = if rec.pa_ref_velocity > 0.0 {
                    rec.pa_ref_velocity
                } else {
                    2.0
                };
                host.run_gcode(&format!(
                    "SET_PRESSURE_ADVANCE ADVANCE={:.4} EXPONENT={:.4} REF_VELOCITY={:.3}",
                    rec.pressure_advance, rec.pa_exponent, vc
                ))?;
                host.respond_info(&format!(
                    "CFS slot {slot}: pressure advance {:.4} (n={:.2}, vc={:.1}, {})",
                    rec.pressure_advance, rec.pa_exponent, vc, rec.name
                ));
            } else {
                host.run_gcode(&format!(
                    "SET_PRESSURE_ADVANCE ADVANCE={:.4}",
                    rec.pressure_advance
                ))?;
                host.respond_info(&format!(
                    "CFS slot {slot}: pressure advance {:.4} ({})",
                    rec.pressure_advance, rec.name
                ));
            }
        }
        if rec.flow_droop.abs() > 1.0e-12 {
            host.run_gcode(&format!("SET_FLOW_DROOP BETA={:.6}", rec.flow_droop))?;
        }
        if rec.retract_length > 0.0 {
            let mut cmd = format!("SET_RETRACTION RETRACT_LENGTH={:.3}", rec.retract_length);
            if rec.retract_speed > 0.0 {
                cmd.push_str(&format!(" RETRACT_SPEED={:.1}", rec.retract_speed));
            }
            if host.print_state().firmware_retracted {
                cmd = format!("G11\n{cmd}\nG10");
            }
            host.run_gcode(&cmd)?;
            let spd_note = if rec.retract_speed > 0.0 {
                format!(" at {:.0}mm/s", rec.retract_speed)
            } else {
                String::new()
            };
            host.respond_info(&format!(
                "CFS slot {slot}: retraction {:.2}mm{spd_note} ({})",
                rec.retract_length, rec.name
            ));
        }
        if let Some(pid) = pid_profiles.as_mut() {
            if let Some(msg) = pid.apply_material(host, &rec.material_type, "extruder")? {
                host.respond_info(&format!("CFS slot {slot}: {msg}"));
            }
        }
        Ok(())
    }

    fn new_custom_id(&self, name: &str) -> String {
        let mut slug = String::new();
        let mut prev_dash = false;
        for ch in name.to_ascii_lowercase().chars() {
            if ch.is_ascii_alphanumeric() {
                slug.push(ch);
                prev_dash = false;
            } else if !prev_dash && !slug.is_empty() {
                slug.push('-');
                prev_dash = true;
            }
        }
        let slug = slug.trim_matches('-');
        let truncated: String = slug.chars().take(24).collect();
        let base = format!(
            "u-{}",
            if truncated.is_empty() {
                "filament"
            } else {
                truncated.trim_end_matches('-')
            }
        );
        if !self.library.contains_key(&base) {
            return base;
        }
        let mut n = 2usize;
        loop {
            let cand = format!("{base}-{n}");
            if !self.library.contains_key(&cand) {
                return cand;
            }
            n += 1;
        }
    }

    pub fn cmd_cfs_filament_save(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<String, String> {
        let id_arg = gcmd.get_str("ID");
        let existing = id_arg.and_then(|id| self.library.get(id)).cloned();
        let base = gcmd
            .get_str("BASE")
            .and_then(|b| self.find_filament(b))
            .or_else(|| {
                if existing.is_none() {
                    id_arg.and_then(|id| self.find_filament(id))
                } else {
                    None
                }
            })
            .cloned();

        let mut fil = existing
            .clone()
            .or_else(|| base.clone())
            .unwrap_or_default();
        let name = gcmd
            .get_str("NAME")
            .map(str::to_string)
            .unwrap_or_else(|| fil.name.clone());
        if name.trim().is_empty() {
            return Err("NAME is required".to_string());
        }
        let fid = match &existing {
            Some(ex) => ex.id.clone(),
            None => self.new_custom_id(&name),
        };
        fil.id = fid.clone();
        fil.name = name;
        if existing.is_none() {
            fil.source = "custom".to_string();
            fil.filament_id.clear();
            if let Some(b) = &base {
                fil.based_on = Some(b.name.clone());
            }
        }
        if let Some(t) = gcmd.get_str("TYPE") {
            fil.material_type = t.to_string();
        }
        if let Some(b) = gcmd.get_str("BRAND") {
            fil.brand = b.to_string();
        }
        if let Some(c) = gcmd.get_str("COLOR") {
            fil.color = if c.trim().is_empty() {
                String::new()
            } else {
                norm_colour(c)?
            };
        }
        let mut dummy_slot = CfsSlotRecord::from_profile(Some(&fil), &fil.name, &fil.color, "custom");
        Self::apply_setting_params_to_slot(&mut dummy_slot, gcmd)?;
        fil.nozzle_temp = dummy_slot.nozzle_temp;
        fil.nozzle_first = dummy_slot.nozzle_first;
        fil.min_temp = dummy_slot.min_temp;
        fil.max_temp = dummy_slot.max_temp;
        fil.bed_temp = dummy_slot.bed_temp;
        fil.pressure_advance = dummy_slot.pressure_advance;
        fil.flow_ratio = dummy_slot.flow_ratio;
        fil.retract_length = dummy_slot.retract_length;
        fil.retract_speed = dummy_slot.retract_speed;
        fil.fan_min = dummy_slot.fan_min;
        fil.fan_max = dummy_slot.fan_max;
        if fil.material_type.trim().is_empty() {
            return Err("TYPE is required (e.g. PLA, PETG, ABS)".to_string());
        }

        // Propagate updated settings to any loaded slot referencing this filament ID.
        for rec in self.slots.values_mut() {
            if rec.loaded && rec.filament == fid {
                let col = rec.color.clone();
                let src = rec.source.clone();
                *rec = CfsSlotRecord::from_profile(Some(&fil), &fil.name, &col, &src);
            }
        }
        self.library.insert(fid.clone(), fil.clone());
        self.save(true)?;
        host.respond_info(&format!("Saved custom filament {}: {}", fid, fil.name));
        Ok(fid)
    }

    pub fn cmd_cfs_filament_delete(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let fid = gcmd.req_str("ID")?;
        let removed = self
            .library
            .remove(fid)
            .ok_or_else(|| format!("No custom filament {fid:?}"))?;
        self.save(true)?;
        host.respond_info(&format!("Deleted custom filament {}: {}", fid, removed.name));
        Ok(())
    }

    pub fn cmd_cfs_tool_map(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
        cfs_fitted: bool,
    ) -> Result<(), String> {
        let reset = gcmd.get_i64("RESET", Some(0))?.unwrap_or(0) == 1;
        let quiet = gcmd.get_i64("QUIET", Some(0))?.unwrap_or(0) == 1;
        let filename_opt = gcmd.get_str("FILE").map(str::to_string);
        let mut given: BTreeMap<String, String> = BTreeMap::new();
        for (k, v) in gcmd.iter() {
            if let Some(rest) = k.strip_prefix('T') {
                if !rest.is_empty() && rest.chars().all(|c| c.is_ascii_digit()) {
                    if !TOOL_NAMES.contains(&k) {
                        return Err("This printer has tools T0-T3".to_string());
                    }
                    given.insert(k.to_string(), v.to_string());
                }
            }
        }
        let ps = host.print_state();
        if given.is_empty() && filename_opt.is_none() && !reset {
            let desc = self.describe_tool_map(cfs_fitted, &ps);
            host.respond_info(&format!("Tool map: {desc}"));
            return Ok(());
        }
        if (!given.is_empty() || filename_opt.is_some())
            && (ps.state == "printing" || ps.state == "paused")
        {
            return Err(format!(
                "CFS_TOOL_MAP: the map is set before a print starts ({} is printing)",
                ps.filename
            ));
        }
        let mut mapping = if reset {
            BTreeMap::new()
        } else {
            self.tool_map.clone()
        };
        for (tool, val) in &given {
            let slot = Self::parse_tool_map_value(tool, val)?;
            if slot.is_empty() {
                mapping.remove(tool);
            } else {
                mapping.insert(tool.clone(), slot);
            }
        }
        let has_ext = mapping.values().any(|s| s == EXTERNAL_SLOT);
        let has_cfs = mapping.values().any(|s| s != EXTERNAL_SLOT);
        if !cfs_fitted && has_cfs {
            return Err(
                "This printer has no CFS: filaments can only print from the external spool (E)"
                    .to_string(),
            );
        }
        if cfs_fitted && has_ext && has_cfs {
            return Err(
                "A print uses the external spool or the CFS, not both: the CFS cannot feed while the rear spool is in the toolhead. Map every filament to E, or none."
                    .to_string(),
            );
        }
        let mut fname = match filename_opt {
            Some(f) => f,
            None if reset => String::new(),
            None => self.tool_map_file.clone(),
        };
        if mapping.is_empty() {
            fname.clear();
        }
        self.tool_map = mapping;
        self.tool_map_file = fname.trim().trim_start_matches('/').to_string();
        self.tool_map_used = false;
        self.save(false)?;
        if !quiet {
            let desc = self.describe_tool_map(cfs_fitted, &ps);
            host.respond_info(&format!("Tool map: {desc}"));
        }
        Ok(())
    }

    pub fn describe_tool_map(&self, cfs_fitted: bool, ps: &PrintStateSnapshot) -> String {
        let tools = self.tool_slots(cfs_fitted, ps);
        let mut parts = Vec::new();
        for &t in &TOOL_NAMES {
            let s = tools.get(t).map(String::as_str).unwrap_or("");
            let disp = if s == EXTERNAL_SLOT {
                "external spool"
            } else if s.is_empty() {
                "-"
            } else {
                s
            };
            parts.push(format!("{t} {disp}"));
        }
        let mut out = parts.join(", ");
        if !self.tool_map_file.is_empty() {
            out.push_str(&format!(" (for {})", self.tool_map_file));
        }
        if self.tool_map.is_empty() {
            out.push_str(" (default)");
        }
        out
    }

    pub fn get_status(&self, cfs_fitted: bool, ps: &PrintStateSnapshot) -> Value {
        let tools = self.tool_slots(cfs_fitted, ps);
        let ext = Self::map_external(&tools);
        let lib_vec: Vec<&FilamentProfile> = self.library.values().collect();
        let targets = if cfs_fitted {
            Self::map_targets()
        } else {
            vec![EXTERNAL_SLOT.to_string()]
        };
        json!({
            "slots": self.slots,
            "library": lib_vec,
            "revision": self.revision,
            "materials": self.materials,
            "tool_map": tools,
            "tool_map_set": self.tool_map,
            "tool_map_file": self.tool_map_file,
            "tool_map_external": ext,
            "map_tools": TOOL_NAMES,
            "map_targets": targets,
            "lanes": self.lane_values(cfs_fitted),
        })
    }
}

/// Named heater PID profiles (`[hark_pid_profiles]`), compatible with Python `hark_pid_profiles.json`.
pub struct HarkPidProfiles {
    pub path: PathBuf,
    pub defaults: BTreeMap<String, PidProfileEntry>,
    pub profiles: BTreeMap<String, BTreeMap<String, PidProfileEntry>>,
    pub active: BTreeMap<String, String>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct PidProfileEntry {
    #[serde(deserialize_with = "de_lenient_f64")]
    pub kp: f64,
    #[serde(deserialize_with = "de_lenient_f64")]
    pub ki: f64,
    #[serde(deserialize_with = "de_lenient_f64")]
    pub kd: f64,
    #[serde(default, skip_serializing_if = "Option::is_none", deserialize_with = "de_lenient_opt_f64")]
    pub target: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none", deserialize_with = "de_lenient_opt_f64")]
    pub fan: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub date: Option<String>,
    #[serde(flatten, default, skip_serializing_if = "BTreeMap::is_empty")]
    pub extra: BTreeMap<String, Value>,
}

impl HarkPidProfiles {
    pub fn open(path: impl Into<PathBuf>, defaults: BTreeMap<String, PidProfileEntry>) -> Self {
        let path = path.into();
        let mut profiles: BTreeMap<String, BTreeMap<String, PidProfileEntry>> =
            defaults.keys().map(|k| (k.clone(), BTreeMap::new())).collect();
        if let Ok(bytes) = fs::read(&path) {
            if let Ok(raw_obj) = serde_json::from_slice::<Map<String, Value>>(&bytes) {
                for (heater, val) in raw_obj {
                    if let Some(dest) = profiles.get_mut(&heater) {
                        if let Some(pmap) = val.as_object() {
                            for (pname, entry_val) in pmap {
                                if let Ok(entry) =
                                    serde_json::from_value::<PidProfileEntry>(entry_val.clone())
                                {
                                    dest.insert(pname.clone(), entry);
                                }
                            }
                        }
                    }
                }
            }
        }
        let active = defaults
            .keys()
            .map(|k| (k.clone(), "default".to_string()))
            .collect();
        Self {
            path,
            defaults,
            profiles,
            active,
        }
    }

    pub fn from_klipper_config(
        cfg: &crate::config::KlipperConfig,
        config_dir: &Path,
    ) -> Result<Self, String> {
        const SEC: &str = "hark_pid_profiles";
        let path = cfg
            .get_raw(SEC, "path")
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| config_dir.join("hark_pid_profiles.json"));
        let heaters = if cfg.has_option(SEC, "heaters") {
            let list = cfg
                .get_str_list(SEC, "heaters")
                .map_err(|e| e.to_string())?;
            if list.is_empty() {
                vec!["extruder".to_string()]
            } else {
                list
            }
        } else {
            vec!["extruder".to_string()]
        };
        let mut defaults = BTreeMap::new();
        for h in heaters {
            let kp = cfg.get_f64_or(&h, "pid_kp", 37.904).map_err(|e| e.to_string())?;
            let ki = cfg.get_f64_or(&h, "pid_ki", 6.265).map_err(|e| e.to_string())?;
            let kd = cfg.get_f64_or(&h, "pid_kd", 57.33).map_err(|e| e.to_string())?;
            defaults.insert(
                h,
                PidProfileEntry {
                    kp,
                    ki,
                    kd,
                    target: None,
                    fan: None,
                    note: Some("config".to_string()),
                    date: None,
                    extra: BTreeMap::new(),
                },
            );
        }
        Ok(Self::open(path, defaults))
    }

    pub fn save(&self) -> Result<(), String> {
        let val = serde_json::to_value(&self.profiles).map_err(|e| e.to_string())?;
        write_json_atomic(&self.path, &val, true)
    }

    pub fn get_entry(&self, heater: &str, profile: &str) -> Option<&PidProfileEntry> {
        if profile == "default" {
            self.defaults.get(heater)
        } else {
            self.profiles.get(heater)?.get(profile)
        }
    }

    /// Bumpless PID integral rescaling (`old_integ * old_ki / new_ki`, clamped to `[0, max_integ]`).
    pub fn rescale_integral(old_integ: f64, old_ki: f64, new_ki: f64, max_integ: f64) -> f64 {
        if new_ki <= 0.0 {
            0.0
        } else {
            (old_integ * old_ki / new_ki).clamp(0.0, max_integ)
        }
    }

    pub fn load_profile(
        &mut self,
        host: &mut dyn HostAdapter,
        heater: &str,
        profile: &str,
    ) -> Result<PidProfileEntry, String> {
        let entry = self
            .get_entry(heater, profile)
            .cloned()
            .ok_or_else(|| format!("PID_PROFILE: no profile {profile:?} for {heater}"))?;
        host.set_heater_pid(heater, entry.kp, entry.ki, entry.kd, None);
        self.active.insert(heater.to_string(), profile.to_string());
        Ok(entry)
    }

    pub fn apply_material(
        &mut self,
        host: &mut dyn HostAdapter,
        material: &str,
        heater: &str,
    ) -> Result<Option<String>, String> {
        if !self.defaults.contains_key(heater) {
            return Ok(None);
        }
        let mat = material.trim().to_ascii_lowercase();
        let base = mat
            .replace('-', " ")
            .split_whitespace()
            .next()
            .unwrap_or("")
            .to_string();
        let mut wanted = "default".to_string();
        if let Some(hmap) = self.profiles.get(heater) {
            if !mat.is_empty() && hmap.contains_key(&mat) {
                wanted = mat;
            } else if !base.is_empty() && hmap.contains_key(&base) {
                wanted = base;
            }
        }
        if self.active.get(heater).map(String::as_str) == Some(wanted.as_str()) {
            return Ok(None);
        }
        let v = self.load_profile(host, heater, &wanted)?;
        Ok(Some(format!(
            "hotend PID '{wanted}' (Kp {:.2} Ki {:.3} Kd {:.2})",
            v.kp, v.ki, v.kd
        )))
    }

    fn format_entry_line(profile: &str, v: &PidProfileEntry) -> String {
        let mut extra = Vec::new();
        if let Some(t) = v.target {
            if t != 0.0 {
                extra.push(format!("tuned at {t:.0}C"));
            }
        }
        if let Some(f) = v.fan {
            extra.push(format!("fan {:.0}%", f * 100.0));
        }
        if let Some(note) = &v.note {
            if !note.is_empty() {
                extra.push(note.clone());
            }
        }
        let suffix = if extra.is_empty() {
            String::new()
        } else {
            format!(" ({})", extra.join(", "))
        };
        format!(
            "  {profile}: Kp={:.3} Ki={:.3} Kd={:.3}{suffix}",
            v.kp, v.ki, v.kd
        )
    }

    pub fn cmd_pid_profile(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let heater = gcmd.get_str("HEATER").unwrap_or("extruder").to_string();
        if !self.defaults.contains_key(&heater) {
            return Err(format!("PID_PROFILE: heater {heater:?} is not managed"));
        }
        if let Some(prof) = gcmd.get_str("LOAD") {
            let p = prof.trim().to_ascii_lowercase();
            if p.is_empty() {
                return Err("PID_PROFILE LOAD needs a name".to_string());
            }
            let v = self.load_profile(host, &heater, &p)?;
            host.respond_info(&format!(
                "{heater} PID profile '{p}': Kp={:.3} Ki={:.3} Kd={:.3}",
                v.kp, v.ki, v.kd
            ));
            return Ok(());
        }
        if let Some(prof) = gcmd.get_str("SAVE") {
            let p = prof.trim().to_ascii_lowercase();
            if p.is_empty() {
                return Err("PID_PROFILE SAVE needs a name".to_string());
            }
            if p == "default" {
                return Err(
                    "PID_PROFILE: 'default' is the config's PID; pick another name".to_string(),
                );
            }
            let cur_name = self
                .active
                .get(&heater)
                .map(String::as_str)
                .unwrap_or("default");
            let cur = self.get_entry(&heater, cur_name).cloned().unwrap();
            let prev = self
                .profiles
                .get(&heater)
                .and_then(|m| m.get(&p))
                .cloned();
            let kp = gcmd.get_f64("KP", Some(cur.kp))?.unwrap_or(cur.kp);
            let ki = gcmd.get_f64("KI", Some(cur.ki))?.unwrap_or(cur.ki);
            let kd = gcmd.get_f64("KD", Some(cur.kd))?.unwrap_or(cur.kd);
            if kp <= 0.0 || ki < 0.0 || kd < 0.0 {
                return Err("PID_PROFILE SAVE requires KP > 0 and KI/KD >= 0".to_string());
            }
            let entry = PidProfileEntry {
                kp: round3(kp),
                ki: round3(ki),
                kd: round3(kd),
                target: gcmd.get_f64("TARGET", None)?,
                fan: gcmd.get_f64("FAN", None)?,
                note: gcmd.get_str("NOTE").map(str::to_string),
                date: prev.as_ref().and_then(|e| e.date.clone()),
                extra: prev.map(|e| e.extra).unwrap_or_default(),
            };
            self.profiles
                .entry(heater.clone())
                .or_default()
                .insert(p.clone(), entry.clone());
            self.save()?;
            host.respond_info(&format!(
                "Saved {heater} PID profile '{p}': Kp={:.3} Ki={:.3} Kd={:.3}",
                entry.kp, entry.ki, entry.kd
            ));
            return Ok(());
        }
        if let Some(prof) = gcmd.get_str("CALIBRATE") {
            let p = prof.trim().to_ascii_lowercase();
            if p.is_empty() {
                return Err("PID_PROFILE CALIBRATE needs a name".to_string());
            }
            if p == "default" {
                return Err(
                    "PID_PROFILE: 'default' is the config's PID; pick another name".to_string(),
                );
            }
            let ps = host.print_state();
            if ps.state == "printing" || ps.state == "paused" {
                return Err("PID_PROFILE CALIBRATE is refused during a print".to_string());
            }
            let target = gcmd.req_f64("TARGET")?;
            if !(target > 50.0) {
                return Err("PID_PROFILE CALIBRATE requires TARGET > 50".to_string());
            }
            let fan = gcmd.get_f64("FAN", None)?;
            if let Some(fv) = fan {
                if !(0.0..=1.0).contains(&fv) {
                    return Err("PID_PROFILE CALIBRATE FAN must be between 0.0 and 1.0".to_string());
                }
                host.run_gcode(&format!("M106 S{}", (fv * 255.0).round() as i64))?;
            }
            let tune_res = host.run_pid_autotune(&heater, target);
            if fan.is_some() {
                let _ = host.run_gcode("M107");
            }
            let (kp, ki, kd) = tune_res?;
            let prev = self
                .profiles
                .get(&heater)
                .and_then(|m| m.get(&p))
                .cloned();
            let entry = PidProfileEntry {
                kp: round3(kp),
                ki: round3(ki),
                kd: round3(kd),
                target: Some(target),
                fan,
                note: None,
                date: prev.as_ref().and_then(|e| e.date.clone()),
                extra: prev.map(|e| e.extra).unwrap_or_default(),
            };
            self.profiles
                .entry(heater.clone())
                .or_default()
                .insert(p.clone(), entry.clone());
            self.save()?;
            if self.active.get(&heater).map(String::as_str) == Some(p.as_str()) {
                let _ = self.load_profile(host, &heater, &p)?;
            }
            host.respond_info(&format!(
                "Saved {heater} PID profile '{p}' (tuned at {target:.0}C): Kp={:.3} Ki={:.3} Kd={:.3}. The heater is now off.",
                entry.kp, entry.ki, entry.kd
            ));
            return Ok(());
        }
        if let Some(prof) = gcmd.get_str("REMOVE") {
            let p = prof.trim().to_ascii_lowercase();
            if p.is_empty() {
                return Err("PID_PROFILE REMOVE needs a name".to_string());
            }
            let removed = self
                .profiles
                .get_mut(&heater)
                .and_then(|m| m.remove(&p))
                .is_some();
            if !removed {
                return Err(format!("No {heater} PID profile '{p}'"));
            }
            if self.active.get(&heater).map(String::as_str) == Some(p.as_str()) {
                let _ = self.load_profile(host, &heater, "default")?;
            }
            self.save()?;
            host.respond_info(&format!("Removed {heater} PID profile '{p}'"));
            return Ok(());
        }
        let mut lines = Vec::new();
        for (h, def) in &self.defaults {
            let act = self.active.get(h).map(String::as_str).unwrap_or("default");
            lines.push(format!("{h} (active: {act})"));
            lines.push(Self::format_entry_line("default", def));
            if let Some(pmap) = self.profiles.get(h) {
                for (pname, v) in pmap {
                    lines.push(Self::format_entry_line(pname, v));
                }
            }
        }
        host.respond_info(&lines.join("\n"));
        Ok(())
    }

    pub fn get_status(&self) -> Value {
        let prof_names: BTreeMap<&String, Vec<&String>> = self
            .profiles
            .iter()
            .map(|(h, m)| (h, m.keys().collect()))
            .collect();
        json!({
            "active": self.active,
            "profiles": prof_names,
        })
    }
}

// ============================================================================
// Section 2B: 4-Slot CFS State Machine (`k2-extras/k2_cfs.py`)
// ============================================================================

pub const CFS_STATUS_OK: u8 = 0x00;
pub const CFS_STATUS_BUSY: u8 = 0x03;
pub const CFS_STATUS_ODOMETER_STALLED: u8 = 0x0C;
pub const CFS_STATUS_STAGE7_NO_MOTION: u8 = 0x0E;
pub const CFS_STATUS_UNLOAD_MOTOR_BLOCKED: u8 = 0x19;
pub const CFS_STATUS_SLOT_EVENT: u8 = 0x30;
pub const CFS_STATUS_RUNOUT: u8 = 0x50;

pub const CFS_BOX_STATE_PRINT: u8 = 2;
pub const CFS_BOX_STATE_ERROR: u8 = 4;
pub const CFS_STATE_EVENT_DRAIN: usize = 4;

pub const CFS_MODE_PRINT: u8 = 0x00;
pub const CFS_MODE_IDLE: u8 = 0x01;

pub const CFS_BOX_MODE_IDLE: u8 = 0x00;
pub const CFS_BOX_MODE_PRELOADING: u8 = 0x01;
pub const CFS_BOX_MODE_PRINTING: u8 = 0x02;
pub const CFS_BOX_MODE_WRAPPERING: u8 = 0x03;
pub const CFS_BOX_MODE_ERROR: u8 = 0x04;
pub const CFS_BOX_MODE_TEST: u8 = 0x05;

pub const CFS_TENSION_ENABLE: u8 = 0x00;
pub const CFS_TENSION_DISABLE: u8 = 0x01;

pub const CFS_STATUS_INFO: &[(u8, Option<&str>, Option<&str>, &str)] = &[
    (0x01, Some("PARAMS"), Some("INVALID_PARAM"), "The box rejected a command as invalid."),
    (0x02, Some("CRC"), Some("BAD_CRC"), "The box is rejecting corrupted messages. If this keeps happening, check its cable."),
    (0x03, Some("STATE"), Some("BUSY"), "The box is still finishing another operation."),
    (0x04, Some("LENGTH"), None, "The box rejected the message length."),
    (0x05, Some("EXTRUDE_ERR1"), Some("STAGE0_SENSOR_TIMEOUT"), "Filament never reached the hub's sensor within 7 s. Check that it's seated in the slot gears and not tangled."),
    (0x06, None, Some("BUFFER_FILL_TIMEOUT"), "The buffer did not fill in time."),
    (0x08, Some("EXTRUDE_ERR4"), Some("SLOT_EMPTY"), "There's no filament at this slot's inlet."),
    (0x09, Some("EXTRUDE_ERR5"), Some("STAGE0_ODOMETER_TIMEOUT"), "The hub's measuring wheel didn't turn for 2 s. Check for a tangle, or that the hub is gripping the filament."),
    (0x0A, Some("EXTRUDE_ERR6"), Some("FEED_TIMEOUT"), "The hub fed for 25 s without filament reaching the printhead."),
    (0x0B, Some("EXTRUDE_ERR7"), Some("OVERTRAVEL"), "The hub fed 3 m, but filament never reached the printhead. Check for a disconnected PTFE tube."),
    (0x0C, Some("EXTRUDE_ERR8"), Some("ODOMETER_STALLED"), "The hub's measuring wheel stopped while feeding. Check for a jam or resistance in the path."),
    (0x0D, Some("EXTRUDE_ERR10"), Some("BUFFER_NOT_FULL"), "The buffer didn't report full within 3 s of feeding. Check the PTFE into the buffer."),
    (0x0E, Some("EXTRUDE_ERR9"), Some("STAGE7_NO_MOTION"), "The final load nudge moved under 1.5 mm."),
    (0x13, Some("RETRUDE_ERR1"), Some("UNLOAD_BUFFER_TIMEOUT"), "The hub tried to pull back, but the buffer never released within 5 s, so the filament is likely jammed. Check for a jam between the hub and the printhead."),
    (0x14, None, Some("UNLOAD_HUB_PE_TIMEOUT"), "The retract waited for the hub path to clear, and it never did. Check for filament stuck in the hub."),
    (0x16, None, Some("UNLOAD_NO_FILAMENT"), "This slot shows no filament at its inlet."),
    (0x17, None, Some("UNLOAD_INLET_CLEAR"), "The slot's inlet already showed no filament when the retract started."),
    (0x18, None, Some("UNLOAD_ALL_EMPTY"), "No slot shows filament."),
    (0x19, None, Some("UNLOAD_MOTOR_BLOCKED"), "The hub motor stalled while pulling filament back. Check for a jam."),
    (0x1A, None, Some("UNLOAD_ODOMETER_TIMEOUT"), "The hub pulled back for 40 s without the path clearing."),
    (0x30, None, Some("SLOT_EVENT"), "A spool was inserted or removed."),
    (0x50, None, Some("RUNOUT"), "The spool ran out."),
    (0x51, None, Some("BUFFER_REFILL_STALLED"), "The hub is feeding, but the buffer stays empty. Check the PTFE from the hub into the buffer."),
    (0x52, None, Some("BUFFER_REFILL_NO_MOTION"), "The hub tried to refill the buffer, but the filament moved less than 5 mm. Check for a jam or tangle."),
];

pub fn cfs_status_label(code: Option<u8>) -> String {
    let Some(c) = code else {
        return "no response: the box didn't respond.".to_string();
    };
    if let Some(&(_, creality, name, text)) = CFS_STATUS_INFO.iter().find(|&&(k, _, _, _)| k == c) {
        let mut names = Vec::new();
        if let Some(cr) = creality {
            names.push(cr);
        }
        if let Some(nm) = name {
            names.push(nm);
        }
        let suffix = if names.is_empty() {
            String::new()
        } else {
            format!(" {}", names.join(" / "))
        };
        format!("0x{c:02x}{suffix}: {text}")
    } else {
        format!("0x{c:02x}: The box reported an unknown status.")
    }
}

#[derive(Debug, Clone)]
pub enum CfsActuationError {
    Status { status: u8, message: String },
    Transport(String),
}

impl CfsActuationError {
    pub fn status_code(&self) -> Option<u8> {
        match self {
            Self::Status { status, .. } => Some(*status),
            Self::Transport(_) => None,
        }
    }

    pub fn message(&self) -> &str {
        match self {
            Self::Status { message, .. } | Self::Transport(message) => message,
        }
    }
}

impl std::fmt::Display for CfsActuationError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.message())
    }
}

pub fn cfs_slot_mask(slot: &str) -> Result<u8, String> {
    match slot.trim().to_ascii_uppercase().as_str() {
        "A" => Ok(0x01),
        "B" => Ok(0x02),
        "C" => Ok(0x04),
        "D" => Ok(0x08),
        _ => Err("SLOT must be one of A, B, C, D".to_string()),
    }
}

pub fn cfs_mask_to_slot(mask: u8) -> Option<&'static str> {
    match mask {
        0x01 => Some("A"),
        0x02 => Some("B"),
        0x04 => Some("C"),
        0x08 => Some("D"),
        _ => None,
    }
}

pub fn cfs_slot_index(slot: &str) -> Result<usize, String> {
    match slot.trim().to_ascii_uppercase().as_str() {
        "A" => Ok(0),
        "B" => Ok(1),
        "C" => Ok(2),
        "D" => Ok(3),
        _ => Err("SLOT must be one of A, B, C, D".to_string()),
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct FlushMetadata {
    pub matrix: Option<Vec<Vec<f64>>>,
    pub multiplier: f64,
    pub by_object: bool,
}

/// Parse slicer `; flush_volumes_matrix`, `; flush_multiplier`, and `; print_sequence` comments.
pub fn parse_flush_metadata(text: &str) -> FlushMetadata {
    let mut matrix_str: Option<&str> = None;
    let mut mult_str: Option<&str> = None;
    let mut seq_str: Option<&str> = None;
    for raw_line in text.lines() {
        let trimmed = raw_line.trim_start();
        let Some(after_semi) = trimmed.strip_prefix(';') else {
            continue;
        };
        let Some((key_raw, val_raw)) = after_semi.split_once('=') else {
            continue;
        };
        match key_raw.trim() {
            "flush_volumes_matrix" => matrix_str = Some(val_raw.trim()),
            "flush_multiplier" => mult_str = Some(val_raw.trim()),
            "print_sequence" => seq_str = Some(val_raw.trim()),
            _ => {}
        }
    }
    let mut volumes = Vec::new();
    let mut vol_ok = true;
    if let Some(ms) = matrix_str {
        if !ms.is_empty() {
            for part in ms.split(',') {
                match part.trim().parse::<f64>() {
                    Ok(v) if v >= 0.0 && v.is_finite() => volumes.push(v),
                    _ => {
                        vol_ok = false;
                        break;
                    }
                }
            }
        }
    }
    let matrix = if vol_ok && !volumes.is_empty() {
        let size = ((volumes.len() as f64).sqrt() + 0.5) as usize;
        if size > 0 && size * size == volumes.len() {
            Some(volumes.chunks(size).map(|c| c.to_vec()).collect())
        } else {
            None
        }
    } else {
        None
    };
    let mut multiplier = mult_str
        .and_then(|s| s.split(',').next())
        .and_then(|s| s.trim().parse::<f64>().ok())
        .unwrap_or(1.0);
    if !(multiplier > 0.0) || !multiplier.is_finite() {
        multiplier = 1.0;
    }
    let by_object = seq_str
        .map(|s| s.trim().eq_ignore_ascii_case("by object"))
        .unwrap_or(false);
    FlushMetadata {
        matrix,
        multiplier,
        by_object,
    }
}

/// Read slicer flush metadata from the final `limit` bytes (default 1 MiB) of a G-code file.
pub fn read_flush_metadata(path: &Path, limit: u64) -> Result<FlushMetadata, String> {
    let mut fh = File::open(path).map_err(|e| format!("open {}: {e}", path.display()))?;
    let file_size = fh
        .metadata()
        .map_err(|e| format!("stat {}: {e}", path.display()))?
        .len();
    let offset = file_size.saturating_sub(limit);
    fh.seek(SeekFrom::Start(offset))
        .map_err(|e| format!("seek {}: {e}", path.display()))?;
    let mut tail = Vec::new();
    fh.read_to_end(&mut tail)
        .map_err(|e| format!("read {}: {e}", path.display()))?;
    let slice = if offset > 0 {
        match tail.iter().position(|&b| b == b'\n') {
            Some(pos) => &tail[pos + 1..],
            None => &[],
        }
    } else {
        &tail[..]
    };
    let text = String::from_utf8_lossy(slice);
    Ok(parse_flush_metadata(&text))
}

pub const RFID_RECORD_FIELDS: &[(&str, usize, usize)] = &[
    ("month", 0x00, 1),
    ("day", 0x01, 2),
    ("year", 0x03, 2),
    ("supplier", 0x05, 4),
    ("batch", 0x09, 2),
    ("mat_id", 0x0B, 6),
    ("color", 0x11, 7),
    ("len", 0x18, 4),
    ("number", 0x1C, 6),
    ("reserve", 0x22, 6),
];

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RfidRecordEntry {
    pub record: String,
    pub fields: BTreeMap<String, String>,
}

pub fn decode_rfid_records(p: &[u8]) -> Result<BTreeMap<String, RfidRecordEntry>, String> {
    if p.len() < 2 || p[0] != CFS_STATUS_OK {
        return Err(cfs_status_label(p.first().copied()));
    }
    if !p[2..].is_ascii() {
        return Err("record is not ASCII".to_string());
    }
    let text = std::str::from_utf8(&p[2..]).map_err(|_| "record is not ASCII".to_string())?;
    let mut records = BTreeMap::new();
    for entry in text.split(';') {
        let Some((slot_raw, rec_raw)) = entry.split_once(':') else {
            continue;
        };
        let record = rec_raw.trim_matches('\0').to_string();
        let mut fields = BTreeMap::new();
        let trimmed_lower = record.trim().to_ascii_lowercase();
        if record.len() == 0x28 && trimmed_lower != "busy" && trimmed_lower != "none" {
            for &(name, off, len) in RFID_RECORD_FIELDS {
                fields.insert(name.to_string(), record[off..off + len].to_string());
            }
        }
        records.insert(
            slot_raw.trim().to_string(),
            RfidRecordEntry { record, fields },
        );
    }
    Ok(records)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CfsQueryKind {
    BoxState,
    Measuring,
    BoxMode,
    BufferState,
    RemainLen,
    FilamentSensor,
    HardwareStatus,
    VersionSn,
    MeasuringWheel,
}

impl CfsQueryKind {
    pub const ALL: [Self; 9] = [
        Self::BoxState,
        Self::Measuring,
        Self::BoxMode,
        Self::BufferState,
        Self::RemainLen,
        Self::FilamentSensor,
        Self::HardwareStatus,
        Self::VersionSn,
        Self::MeasuringWheel,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Self::BoxState => "BOX_STATE",
            Self::Measuring => "MEASURING",
            Self::BoxMode => "BOX_MODE",
            Self::BufferState => "BUFFER_STATE",
            Self::RemainLen => "REMAIN_LEN",
            Self::FilamentSensor => "FILAMENT_SENSOR",
            Self::HardwareStatus => "HARDWARE_STATUS",
            Self::VersionSn => "VERSION_SN",
            Self::MeasuringWheel => "MEASURING_WHEEL",
        }
    }

    pub fn from_name(raw: &str) -> Result<Self, String> {
        let up = raw.trim().to_ascii_uppercase();
        Self::ALL
            .iter()
            .copied()
            .find(|k| k.name() == up)
            .ok_or_else(|| {
                let known: Vec<&str> = Self::ALL.iter().map(|k| k.name()).collect();
                format!("Unknown query {up}. Known: {}", known.join(", "))
            })
    }

    pub fn payload(self) -> &'static [u8] {
        match self {
            Self::BoxState => &[0x00, 0xA2],
            Self::Measuring => &[0xFF, 0x0A],
            Self::BoxMode => &[0xFF, 0x0C],
            Self::BufferState => &[0xFF, 0x05],
            Self::RemainLen => &[0xFF, 0x03, 0x0F],
            Self::FilamentSensor => &[0xFF, 0x08, 0x00],
            Self::HardwareStatus => &[0xFF, 0x15],
            Self::VersionSn => &[0xFF, 0x14],
            Self::MeasuringWheel => &[0xFF, 0x0E, 0x01],
        }
    }
}

pub fn cfs_frame_payload(resp: &[u8]) -> Option<&[u8]> {
    if resp.len() >= 5 && resp[0] == 0xF7 {
        let ln = resp[2] as usize;
        if ln >= 1 && 3 + ln - 1 <= resp.len() {
            return Some(&resp[3..3 + ln - 1]);
        }
    }
    None
}

fn hex_spaced(bytes: &[u8]) -> String {
    bytes
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect::<Vec<_>>()
        .join(" ")
}

pub fn cfs_decode_query(kind: CfsQueryKind, p: &[u8]) -> Value {
    match kind {
        CfsQueryKind::BoxState => {
            let echo = bus_proto::encode_hex(&p[..p.len().min(2)]);
            let flags = if p.len() >= 4 {
                bus_proto::encode_hex(&p[2..4])
            } else if p.len() > 2 {
                bus_proto::encode_hex(&p[2..])
            } else {
                String::new()
            };
            let uniid = if p.len() > 4 {
                hex_spaced(&p[4..p.len().min(16)])
            } else {
                String::new()
            };
            json!({"echo": echo, "flags": flags, "uniid": uniid})
        }
        CfsQueryKind::Measuring => {
            let status = p.first().copied();
            let mut out = Map::new();
            out.insert("raw".into(), Value::String(hex_spaced(p)));
            out.insert(
                "status".into(),
                status.map(|s| json!(s)).unwrap_or(Value::Null),
            );
            let body = if p.len() > 2 { &p[2..] } else { &[] };
            if status == Some(CFS_STATUS_SLOT_EVENT) {
                if body.len() == 4 {
                    let mut evs = Map::new();
                    for (i, &letter) in CFS_SLOT_LETTERS.iter().enumerate() {
                        if body[i] != 0 {
                            let label = match body[i] {
                                1 => Value::String("inserted".into()),
                                2 => Value::String("removed".into()),
                                3 => Value::String("rfid_ready".into()),
                                code => json!(code),
                            };
                            evs.insert(letter.into(), label);
                        }
                    }
                    out.insert("slot_events".into(), Value::Object(evs));
                }
                return Value::Object(out);
            }
            if matches!(status, Some(0x01 | 0x02)) || body.len() < 2 {
                return Value::Object(out);
            }
            let temp = body[0] as i8;
            let humidity = body[1];
            out.insert("temperature".into(), json!(temp));
            out.insert("humidity".into(), json!(humidity));
            if body.len() >= 6 {
                let state = body[3];
                let mask = body[4];
                let selection_setting = body[5];
                let state_name = match state {
                    0 => "idle",
                    1 => "preload",
                    2 => "print",
                    3 => "reload",
                    4 => "error",
                    5 => "test",
                    _ => "unknown",
                };
                let mut active_slots = Vec::new();
                for (i, &letter) in CFS_SLOT_LETTERS.iter().enumerate() {
                    if (mask & (1 << i)) != 0 {
                        active_slots.push(letter);
                    }
                }
                let active_slot = if active_slots.len() == 1 {
                    json!(active_slots[0])
                } else {
                    Value::Null
                };
                out.insert("box_state".into(), json!(state));
                out.insert("box_state_name".into(), json!(state_name));
                out.insert("box_runout".into(), json!(status == Some(CFS_STATUS_RUNOUT)));
                out.insert("active_mask".into(), json!(mask));
                out.insert("active_slots".into(), json!(active_slots));
                out.insert("active_slot".into(), active_slot);
                out.insert("selection_setting".into(), json!(selection_setting));
            }
            Value::Object(out)
        }
        CfsQueryKind::BoxMode => {
            if p.len() >= 3 {
                let code = p[2];
                let name = match code {
                    CFS_BOX_MODE_IDLE => "idle",
                    CFS_BOX_MODE_PRELOADING => "preloading",
                    CFS_BOX_MODE_PRINTING => "printing",
                    CFS_BOX_MODE_WRAPPERING => "wrappering",
                    CFS_BOX_MODE_ERROR => "error",
                    CFS_BOX_MODE_TEST => "test",
                    _ => "unknown",
                };
                json!({"box_mode_code": code, "box_mode": name, "raw": hex_spaced(p)})
            } else {
                json!({"raw": hex_spaced(p)})
            }
        }
        CfsQueryKind::BufferState => {
            if p.len() >= 3 {
                let st = p[2];
                let name = match st {
                    0 => "slack",
                    1 => "mid",
                    2 => "tensioned",
                    _ => "?",
                };
                json!({"buffer_state": st, "buffer": name})
            } else {
                json!({"raw": hex_spaced(p)})
            }
        }
        CfsQueryKind::RemainLen => {
            let vals: Vec<u8> = if p.len() > 2 {
                p[2..p.len().min(6)].to_vec()
            } else {
                Vec::new()
            };
            json!({"remain": vals})
        }
        CfsQueryKind::FilamentSensor => {
            if p.len() >= 3 {
                let mask = p[2];
                let slots: Vec<bool> = (0..4).map(|i| ((mask >> i) & 1) != 0).collect();
                json!({"mask": format!("0x{mask:02x}"), "slots_loaded": slots})
            } else {
                json!({"raw": hex_spaced(p)})
            }
        }
        CfsQueryKind::HardwareStatus => json!({"raw": hex_spaced(p)}),
        CfsQueryKind::VersionSn => {
            let body = if p.len() > 2 { &p[2..] } else { &[] };
            let s = String::from_utf8_lossy(body).to_string();
            let chars: Vec<char> = s.chars().collect();
            let (fw, sn) = if chars.len() >= 3 {
                let fw_str = format!("{}.{}.{}", chars[0], chars[1], chars[2]);
                let sn_str: String = chars[3..].iter().collect();
                (fw_str, sn_str)
            } else {
                (s.clone(), String::new())
            };
            json!({"firmware": fw, "sn": sn, "raw_ascii": s})
        }
        CfsQueryKind::MeasuringWheel => {
            if p.len() >= 6 && p[0] == CFS_STATUS_OK {
                let mm = f32::from_be_bytes(p[2..6].try_into().unwrap()) as f64;
                json!({"wheel_mm": mm, "raw": hex_spaced(p)})
            } else {
                json!({"raw": hex_spaced(p)})
            }
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CfsFittedMode {
    Auto,
    Yes,
    No,
}

impl CfsFittedMode {
    pub fn parse(raw: &str) -> Result<Self, String> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "auto" => Ok(Self::Auto),
            "true" | "yes" | "1" => Ok(Self::Yes),
            "false" | "no" | "0" => Ok(Self::No),
            _ => Err("cfs_fitted must be auto, True or False".to_string()),
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Auto => "auto",
            Self::Yes => "yes",
            Self::No => "no",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StallRetryMove {
    pub x: Option<f64>,
    pub y: Option<f64>,
}

pub fn parse_stall_retry_moves(text: &str, x_max: f64, y_max: f64) -> Result<Vec<StallRetryMove>, String> {
    let mut moves = Vec::new();
    for item in text.split(',') {
        let mut mv = StallRetryMove { x: None, y: None };
        let words: Vec<&str> = item.split_whitespace().collect();
        if words.is_empty() {
            return Err(format!(
                "Invalid stall_retry_moves entry {:?} (X 0-{:.0}, Y 0-{:.0})",
                item.trim(),
                x_max,
                y_max
            ));
        }
        for w in words {
            if !w.is_ascii() || w.len() < 2 {
                return Err(format!(
                    "Invalid stall_retry_moves entry {:?} (X 0-{:.0}, Y 0-{:.0})",
                    item.trim(),
                    x_max,
                    y_max
                ));
            }
            let up = w.to_ascii_uppercase();
            let axis = up.as_bytes()[0];
            let Ok(val) = up[1..].parse::<f64>() else {
                return Err(format!(
                    "Invalid stall_retry_moves entry {:?} (X 0-{:.0}, Y 0-{:.0})",
                    item.trim(),
                    x_max,
                    y_max
                ));
            };
            match axis {
                b'X' if mv.x.is_none() && (0.0..=x_max).contains(&val) => mv.x = Some(val),
                b'Y' if mv.y.is_none() && (0.0..=y_max).contains(&val) => mv.y = Some(val),
                _ => {
                    return Err(format!(
                        "Invalid stall_retry_moves entry {:?} (X 0-{:.0}, Y 0-{:.0})",
                        item.trim(),
                        x_max,
                        y_max
                    ));
                }
            }
        }
        moves.push(mv);
    }
    Ok(moves)
}

fn de_lenient_bool_vec<'de, D>(deserializer: D) -> Result<Vec<bool>, D::Error>
where
    D: serde::Deserializer<'de>,
{
    let v = Value::deserialize(deserializer)?;
    let Some(arr) = v.as_array() else {
        return Ok(Vec::new());
    };
    Ok(arr
        .iter()
        .map(|item| match item {
            Value::Bool(b) => *b,
            Value::Number(n) => n.as_f64().map(|f| f != 0.0).unwrap_or(false),
            Value::String(s) => matches!(
                s.trim().to_ascii_lowercase().as_str(),
                "1" | "true" | "yes"
            ),
            _ => false,
        })
        .collect())
}

#[derive(Debug, Clone)]
pub struct K2CfsConfig {
    pub addr: u8,
    pub fitted_mode: CfsFittedMode,
    pub reprobe_interval_s: f64,
    pub allow_actuation: bool,
    pub purge_safe_y: f64,
    pub purge_entry_x: f64,
    pub purge_gate_x: f64,
    pub purge_x: f64,
    pub purge_y: f64,
    pub purge_return_x: f64,
    pub purge_position_tolerance: f64,
    pub purge_speed: f64,
    pub purge_min_z: f64,
    pub toolchange_lift: f64,
    pub toolchange_temp_margin: f64,
    pub purge_retract_length: f64,
    pub purge_retract_speed: f64,
    pub purge_cool_time: f64,
    pub purge_cool_fan: f64,
    pub purge_fans: Vec<String>,
    pub purge_extrude_length: f64,
    pub purge_extrude_speed: f64,
    pub purge_chunk_length: f64,
    pub purge_minimum_actual_length: f64,
    pub clean_left_x: f64,
    pub clean_right_x: f64,
    pub clean_circle_left_x: f64,
    pub clean_circle_right_x: f64,
    pub clean_y: f64,
    pub clean_speed: f64,
    pub clean_circle_speed: f64,
    pub clean_accel: f64,
    pub clean_brush_strokes: usize,
    pub clean_brush_left_x: f64,
    pub clean_brush_right_x: f64,
    pub cutter_x: f64,
    pub cutter_y: f64,
    pub cutter_speed: f64,
    pub cutter_cut_x: f64,
    pub cutter_release_x: f64,
    pub cutter_ram_speed: f64,
    pub cutter_release_speed: f64,
    pub cutter_ram_accel: f64,
    pub cutter_retract_length: f64,
    pub cutter_retract_speed: f64,
    pub cutter_tip_length: f64,
    pub cutter_tip_push_speed: f64,
    pub cutter_tip_pull_speed: f64,
    pub cutter_switch_pin: String,
    pub cutter_cal_start_x: f64,
    pub cutter_cal_min_x: f64,
    pub cutter_cal_max_x: f64,
    pub cutter_stall_offset: f64,
    pub runout_push_length: f64,
    pub runout_purge_length: f64,
    pub unload_fast_pulls: usize,
    pub unload_pull_length: f64,
    pub unload_pull_speed: f64,
    pub unload_final_length: f64,
    pub unload_final_speed: f64,
    pub unload_rewind_pause_ms: u64,
    pub unload_bus_timeout: f64,
    pub unload_sensor_timeout: f64,
    pub unload_clear_tries: usize,
    pub unload_clear_length: f64,
    pub unload_clear_speed: f64,
    pub unload_shake_moves: usize,
    pub unload_shake_distance: f64,
    pub sensor_poll_interval: f64,
    pub load_bus_timeout: f64,
    pub load_timeout: f64,
    pub load_sensor_grace: f64,
    pub load_poll_interval: f64,
    pub load_stage5_timeout: f64,
    pub load_arrival_poll_interval: f64,
    pub load_retries: usize,
    pub load_engage_length: f64,
    pub load_engage_speed: f64,
    pub load_extrude_length: f64,
    pub load_extrude_speed: f64,
    pub load_box_finish_length: u8,
    pub busy_retries: usize,
    pub busy_retry_delay: f64,
    pub stall_retry_motion: bool,
    pub stall_retry_z_lift: f64,
    pub stall_retry_moves: Vec<StallRetryMove>,
    pub path_owner_from_feed_slot: bool,
    pub toolchange_purge_from_file: bool,
    pub clog_detection: bool,
    pub clog_extruder_length: f64,
    pub clog_wheel_reset_length: f64,
    pub filament_sensor_name: String,
    pub manage_runout_sensor: bool,
    pub env_poll_interval: f64,
    pub print_poll_interval: f64,
    pub console_frames: bool,
    pub stats_path: PathBuf,
}

impl Default for K2CfsConfig {
    fn default() -> Self {
        Self {
            addr: 1,
            fitted_mode: CfsFittedMode::Auto,
            reprobe_interval_s: 15.0,
            allow_actuation: false,
            purge_safe_y: 261.0,
            purge_entry_x: 131.0,
            purge_gate_x: 127.0,
            purge_x: 115.0,
            purge_y: 291.5,
            purge_return_x: 205.0,
            purge_position_tolerance: 2.0,
            purge_speed: 100.0,
            purge_min_z: 5.0,
            toolchange_lift: 2.0,
            toolchange_temp_margin: 3.0,
            purge_retract_length: 1.5,
            purge_retract_speed: 30.0,
            purge_cool_time: 5.0,
            purge_cool_fan: 1.0,
            purge_fans: vec!["fan".into(), "fan_generic auxiliary_fan".into()],
            purge_extrude_length: 140.0,
            purge_extrude_speed: 6.0,
            purge_chunk_length: 90.0,
            purge_minimum_actual_length: 160.0,
            clean_left_x: 127.0,
            clean_right_x: 137.0,
            clean_circle_left_x: 146.0,
            clean_circle_right_x: 154.0,
            clean_y: 291.5,
            clean_speed: 200.0,
            clean_circle_speed: 166.666_667,
            clean_accel: 5000.0,
            clean_brush_strokes: 0,
            clean_brush_left_x: 146.0,
            clean_brush_right_x: 158.0,
            cutter_x: 10.0,
            cutter_y: 150.0,
            cutter_speed: 100.0,
            cutter_cut_x: -7.2,
            cutter_release_x: -1.7,
            cutter_ram_speed: 500.0,
            cutter_release_speed: 150.0,
            cutter_ram_accel: 3000.0,
            cutter_retract_length: 2.0,
            cutter_retract_speed: 6.0,
            cutter_tip_length: 7.0,
            cutter_tip_push_speed: 9.0,
            cutter_tip_pull_speed: 5.0,
            cutter_switch_pin: "!nozzle_mcu:PB9".into(),
            cutter_cal_start_x: -5.0,
            cutter_cal_min_x: -9.5,
            cutter_cal_max_x: -5.5,
            cutter_stall_offset: 0.4,
            runout_push_length: 30.0,
            runout_purge_length: 40.0,
            unload_fast_pulls: 3,
            unload_pull_length: 10.0,
            unload_pull_speed: 6.0,
            unload_final_length: 10.0,
            unload_final_speed: 1.0,
            unload_rewind_pause_ms: 0,
            unload_bus_timeout: 30.0,
            unload_sensor_timeout: 10.0,
            unload_clear_tries: 3,
            unload_clear_length: 30.0,
            unload_clear_speed: 3.0,
            unload_shake_moves: 6,
            unload_shake_distance: 8.0,
            sensor_poll_interval: 0.1,
            load_bus_timeout: 15.0,
            load_timeout: 90.0,
            load_sensor_grace: 3.0,
            load_poll_interval: 1.0,
            load_stage5_timeout: 1.0,
            load_arrival_poll_interval: 0.1,
            load_retries: 2,
            load_engage_length: 5.0,
            load_engage_speed: 1.0,
            load_extrude_length: 9.0,
            load_extrude_speed: 3.0,
            load_box_finish_length: 3,
            busy_retries: 2,
            busy_retry_delay: 1.0,
            stall_retry_motion: false,
            stall_retry_z_lift: 10.0,
            stall_retry_moves: parse_stall_retry_moves("Y255, X220, Y40, X40", 262.0, 261.0)
                .unwrap(),
            path_owner_from_feed_slot: true,
            toolchange_purge_from_file: true,
            clog_detection: false,
            clog_extruder_length: 80.0,
            clog_wheel_reset_length: 18.0,
            filament_sensor_name: "filament_sensor".into(),
            manage_runout_sensor: true,
            env_poll_interval: 2.0,
            print_poll_interval: 0.0,
            console_frames: false,
            stats_path: PathBuf::from(DEFAULT_MAINLINE_CONFIG_DIR).join("hark_cfs_stats.json"),
        }
    }
}

fn check_f64_range(
    sec: &str,
    key: &str,
    val: f64,
    min_inc: Option<f64>,
    above: Option<f64>,
    max_inc: Option<f64>,
) -> Result<f64, String> {
    if !val.is_finite() {
        return Err(format!("{sec}: {key} must be finite"));
    }
    if let Some(lo) = min_inc {
        if val < lo {
            return Err(format!("{sec}: {key}={val} must be >= {lo}"));
        }
    }
    if let Some(lo) = above {
        if !(val > lo) {
            return Err(format!("{sec}: {key}={val} must be > {lo}"));
        }
    }
    if let Some(hi) = max_inc {
        if val > hi {
            return Err(format!("{sec}: {key}={val} must be <= {hi}"));
        }
    }
    Ok(val)
}

fn check_i64_range(sec: &str, key: &str, val: i64, min_inc: i64, max_inc: i64) -> Result<i64, String> {
    if !(min_inc..=max_inc).contains(&val) {
        return Err(format!(
            "{sec}: {key}={val} must be between {min_inc} and {max_inc}"
        ));
    }
    Ok(val)
}

impl K2CfsConfig {
    /// Parse `[k2_cfs]` from a loaded `KlipperConfig`, matching `k2_cfs.py:298-600` 1:1.
    pub fn from_klipper_config(
        cfg: &crate::config::KlipperConfig,
        config_dir: &Path,
    ) -> Result<Self, String> {
        const SEC: &str = "k2_cfs";
        let mut d = Self::default();
        d.stats_path = config_dir.join("hark_cfs_stats.json");
        if !cfg.has_section(SEC) {
            return Ok(d);
        }
        let get_f = |k: &str, def: f64| -> Result<f64, String> {
            cfg.get_f64_or(SEC, k, def).map_err(|e| e.to_string())
        };
        let get_i = |k: &str, def: i64| -> Result<i64, String> {
            cfg.get_int_or(SEC, k, def).map_err(|e| e.to_string())
        };
        let get_b = |k: &str, def: bool| -> Result<bool, String> {
            cfg.get_bool_or(SEC, k, def).map_err(|e| e.to_string())
        };

        let addr = check_i64_range(SEC, "addr", get_i("addr", 1)?, 1, 127)? as u8;
        let fitted_mode = CfsFittedMode::parse(&cfg.get_str_or(SEC, "cfs_fitted", "auto"))?;
        let reprobe_interval_s = check_f64_range(
            SEC,
            "cfs_reprobe_interval",
            get_f("cfs_reprobe_interval", 15.0)?,
            Some(5.0),
            None,
            None,
        )?;
        let allow_actuation = get_b("allow_actuation", false)?;
        let purge_safe_y = get_f("purge_safe_y", 261.0)?;
        let purge_entry_x = get_f("purge_entry_x", 131.0)?;
        let purge_gate_x = get_f("purge_gate_x", 127.0)?;
        let purge_x = get_f("purge_x", 115.0)?;
        let purge_y = get_f("purge_y", 291.5)?;
        let purge_return_x = get_f("purge_return_x", 205.0)?;
        let purge_position_tolerance = check_f64_range(
            SEC,
            "purge_position_tolerance",
            get_f("purge_position_tolerance", 2.0)?,
            Some(0.0),
            None,
            Some(10.0),
        )?;
        let purge_speed = check_f64_range(
            SEC,
            "purge_speed",
            get_f("purge_speed", 100.0)?,
            None,
            Some(0.0),
            None,
        )?;
        let purge_min_z = get_f("purge_min_z", 5.0)?;
        let toolchange_lift = check_f64_range(
            SEC,
            "toolchange_lift",
            get_f("toolchange_lift", 2.0)?,
            Some(0.0),
            None,
            None,
        )?;
        let toolchange_temp_margin = check_f64_range(
            SEC,
            "toolchange_temp_margin",
            get_f("toolchange_temp_margin", 3.0)?,
            Some(0.0),
            None,
            Some(10.0),
        )?;
        let purge_retract_length = check_f64_range(
            SEC,
            "purge_retract_length",
            get_f("purge_retract_length", 1.5)?,
            Some(0.0),
            None,
            Some(5.0),
        )?;
        let purge_retract_speed = check_f64_range(
            SEC,
            "purge_retract_speed",
            get_f("purge_retract_speed", 30.0)?,
            None,
            Some(0.0),
            Some(60.0),
        )?;
        let purge_cool_time = check_f64_range(
            SEC,
            "purge_cool_time",
            get_f("purge_cool_time", 5.0)?,
            Some(0.0),
            None,
            Some(10.0),
        )?;
        let purge_cool_fan = check_f64_range(
            SEC,
            "purge_cool_fan",
            get_f("purge_cool_fan", 1.0)?,
            Some(0.0),
            None,
            Some(1.0),
        )?;
        let purge_fans = if cfg.has_option(SEC, "purge_fans") {
            cfg.get_str_list(SEC, "purge_fans")
                .map_err(|e| e.to_string())?
        } else {
            d.purge_fans.clone()
        };
        let purge_extrude_length = check_f64_range(
            SEC,
            "purge_extrude_length",
            get_f("purge_extrude_length", 140.0)?,
            None,
            Some(0.0),
            Some(240.0),
        )?;
        let purge_extrude_speed = check_f64_range(
            SEC,
            "purge_extrude_speed",
            get_f("purge_extrude_speed", 6.0)?,
            None,
            Some(0.0),
            Some(9.58),
        )?;
        let purge_chunk_length = check_f64_range(
            SEC,
            "purge_chunk_length",
            get_f("purge_chunk_length", 90.0)?,
            None,
            Some(0.0),
            Some(90.0),
        )?;
        let purge_minimum_actual_length = check_f64_range(
            SEC,
            "purge_minimum_actual_length",
            get_f("purge_minimum_actual_length", 160.0)?,
            Some(160.0),
            None,
            Some(160.0),
        )?;
        let clean_left_x = get_f("clean_left_x", 127.0)?;
        let clean_right_x = get_f("clean_right_x", 137.0)?;
        let clean_circle_left_x = get_f("clean_circle_left_x", 146.0)?;
        let clean_circle_right_x = get_f("clean_circle_right_x", 154.0)?;
        let clean_y = get_f("clean_y", 291.5)?;
        let clean_speed = check_f64_range(
            SEC,
            "clean_speed",
            get_f("clean_speed", 200.0)?,
            None,
            Some(0.0),
            Some(500.0),
        )?;
        let clean_circle_speed = check_f64_range(
            SEC,
            "clean_circle_speed",
            get_f("clean_circle_speed", 166.666_667)?,
            None,
            Some(0.0),
            Some(500.0),
        )?;
        let clean_accel = check_f64_range(
            SEC,
            "clean_accel",
            get_f("clean_accel", 5000.0)?,
            None,
            Some(0.0),
            Some(20_000.0),
        )?;
        let clean_brush_strokes = check_i64_range(
            SEC,
            "clean_brush_strokes",
            get_i("clean_brush_strokes", 0)?,
            0,
            20,
        )? as usize;
        let clean_brush_left_x = get_f("clean_brush_left_x", 146.0)?;
        let clean_brush_right_x = get_f("clean_brush_right_x", 158.0)?;
        let cutter_x = get_f("cutter_x", 10.0)?;
        let runout_push_length = check_f64_range(
            SEC,
            "runout_push_length",
            get_f("runout_push_length", 30.0)?,
            Some(0.0),
            None,
            Some(60.0),
        )?;
        let runout_purge_length = check_f64_range(
            SEC,
            "runout_purge_length",
            get_f("runout_purge_length", 40.0)?,
            Some(0.0),
            None,
            Some(240.0),
        )?;
        if runout_purge_length > 0.0 && runout_purge_length < 30.0 {
            return Err(
                "k2_cfs: runout_purge_length must be 0 or 30-240 (CFS_PURGE SHORT)".to_string(),
            );
        }
        let cutter_y = get_f("cutter_y", 150.0)?;
        let cutter_speed = check_f64_range(
            SEC,
            "cutter_speed",
            get_f("cutter_speed", 100.0)?,
            None,
            Some(0.0),
            None,
        )?;
        let cutter_cut_x = check_f64_range(
            SEC,
            "cutter_cut_x",
            get_f("cutter_cut_x", -7.2)?,
            Some(-10.0),
            None,
            Some(-5.0),
        )?;
        let cutter_release_x = check_f64_range(
            SEC,
            "cutter_release_x",
            get_f("cutter_release_x", -1.7)?,
            Some(cutter_cut_x),
            None,
            Some(0.0),
        )?;
        let cutter_ram_speed = check_f64_range(
            SEC,
            "cutter_ram_speed",
            get_f("cutter_ram_speed", 500.0)?,
            None,
            Some(0.0),
            Some(500.0),
        )?;
        let cutter_release_speed = check_f64_range(
            SEC,
            "cutter_release_speed",
            get_f("cutter_release_speed", 150.0)?,
            None,
            Some(0.0),
            Some(150.0),
        )?;
        let cutter_ram_accel = check_f64_range(
            SEC,
            "cutter_ram_accel",
            get_f("cutter_ram_accel", 3000.0)?,
            None,
            Some(0.0),
            Some(5000.0),
        )?;
        let cutter_retract_length = check_f64_range(
            SEC,
            "cutter_retract_length",
            get_f("cutter_retract_length", 2.0)?,
            None,
            Some(0.0),
            Some(2.0),
        )?;
        let cutter_retract_speed = check_f64_range(
            SEC,
            "cutter_retract_speed",
            get_f("cutter_retract_speed", 6.0)?,
            None,
            Some(0.0),
            Some(6.0),
        )?;
        let cutter_tip_length = check_f64_range(
            SEC,
            "cutter_tip_length",
            get_f("cutter_tip_length", 7.0)?,
            None,
            Some(0.0),
            Some(7.0),
        )?;
        let cutter_tip_push_speed = check_f64_range(
            SEC,
            "cutter_tip_push_speed",
            get_f("cutter_tip_push_speed", 9.0)?,
            None,
            Some(0.0),
            Some(9.0),
        )?;
        let cutter_tip_pull_speed = check_f64_range(
            SEC,
            "cutter_tip_pull_speed",
            get_f("cutter_tip_pull_speed", 5.0)?,
            None,
            Some(0.0),
            Some(5.0),
        )?;
        let cutter_switch_pin = cfg.get_str_or(SEC, "cutter_switch_pin", "!nozzle_mcu:PB9");
        let cutter_cal_start_x = check_f64_range(
            SEC,
            "cutter_cal_start_x",
            get_f("cutter_cal_start_x", -5.0)?,
            None,
            None,
            Some(0.0),
        )?;
        let cutter_cal_min_x = check_f64_range(
            SEC,
            "cutter_cal_min_x",
            get_f("cutter_cal_min_x", -9.5)?,
            Some(-11.0),
            None,
            None,
        )?;
        let cutter_cal_max_x = check_f64_range(
            SEC,
            "cutter_cal_max_x",
            get_f("cutter_cal_max_x", -5.5)?,
            None,
            None,
            Some(0.0),
        )?;
        let cutter_stall_offset = check_f64_range(
            SEC,
            "cutter_stall_offset",
            get_f("cutter_stall_offset", 0.4)?,
            Some(0.0),
            None,
            Some(2.0),
        )?;

        let unload_fast_pulls = check_i64_range(
            SEC,
            "unload_fast_pulls",
            get_i("unload_fast_pulls", 3)?,
            1,
            3,
        )? as usize;
        let unload_pull_length = check_f64_range(
            SEC,
            "unload_pull_length",
            get_f("unload_pull_length", 10.0)?,
            None,
            Some(0.0),
            Some(20.0),
        )?;
        let unload_pull_speed = check_f64_range(
            SEC,
            "unload_pull_speed",
            get_f("unload_pull_speed", 6.0)?,
            None,
            Some(0.0),
            Some(6.0),
        )?;
        let unload_final_length = check_f64_range(
            SEC,
            "unload_final_length",
            get_f("unload_final_length", 10.0)?,
            None,
            Some(0.0),
            Some(10.0),
        )?;
        let unload_final_speed = check_f64_range(
            SEC,
            "unload_final_speed",
            get_f("unload_final_speed", 1.0)?,
            None,
            Some(0.0),
            Some(1.0),
        )?;
        let unload_rewind_pause_ms = check_i64_range(
            SEC,
            "unload_rewind_pause_ms",
            get_i("unload_rewind_pause_ms", 0)?,
            0,
            1000,
        )? as u64;
        let unload_bus_timeout = check_f64_range(
            SEC,
            "unload_bus_timeout",
            get_f("unload_bus_timeout", 30.0)?,
            None,
            Some(0.0),
            Some(150.0),
        )?;
        let unload_sensor_timeout = check_f64_range(
            SEC,
            "unload_sensor_timeout",
            get_f("unload_sensor_timeout", 10.0)?,
            None,
            Some(0.0),
            Some(15.0),
        )?;
        let unload_clear_tries = check_i64_range(
            SEC,
            "unload_clear_tries",
            get_i("unload_clear_tries", 3)?,
            0,
            5,
        )? as usize;
        let unload_clear_length = check_f64_range(
            SEC,
            "unload_clear_length",
            get_f("unload_clear_length", 30.0)?,
            None,
            Some(0.0),
            Some(60.0),
        )?;
        let unload_clear_speed = check_f64_range(
            SEC,
            "unload_clear_speed",
            get_f("unload_clear_speed", 3.0)?,
            None,
            Some(0.0),
            Some(6.0),
        )?;
        let unload_shake_moves = check_i64_range(
            SEC,
            "unload_shake_moves",
            get_i("unload_shake_moves", 6)?,
            0,
            20,
        )? as usize;
        let unload_shake_distance = check_f64_range(
            SEC,
            "unload_shake_distance",
            get_f("unload_shake_distance", 8.0)?,
            None,
            Some(0.0),
            Some(20.0),
        )?;
        let sensor_poll_interval = check_f64_range(
            SEC,
            "sensor_poll_interval",
            get_f("sensor_poll_interval", 0.1)?,
            Some(0.05),
            None,
            Some(1.0),
        )?;
        let load_bus_timeout = check_f64_range(
            SEC,
            "load_bus_timeout",
            get_f("load_bus_timeout", 15.0)?,
            None,
            Some(0.0),
            Some(30.0),
        )?;
        let load_timeout = check_f64_range(
            SEC,
            "load_timeout",
            get_f("load_timeout", 90.0)?,
            None,
            Some(0.0),
            Some(150.0),
        )?;
        let load_sensor_grace = check_f64_range(
            SEC,
            "load_sensor_grace",
            get_f("load_sensor_grace", 3.0)?,
            Some(0.0),
            None,
            None,
        )?;
        let load_poll_interval = check_f64_range(
            SEC,
            "load_poll_interval",
            get_f("load_poll_interval", 1.0)?,
            Some(0.1),
            None,
            Some(5.0),
        )?;
        let load_stage5_timeout = check_f64_range(
            SEC,
            "load_stage5_timeout",
            get_f("load_stage5_timeout", 1.0)?,
            Some(0.2),
            None,
            Some(30.0),
        )?;
        let load_arrival_poll_interval = check_f64_range(
            SEC,
            "load_arrival_poll_interval",
            get_f("load_arrival_poll_interval", 0.1)?,
            Some(0.05),
            None,
            Some(5.0),
        )?;
        let load_retries =
            check_i64_range(SEC, "load_retries", get_i("load_retries", 2)?, 0, 5)? as usize;
        let load_engage_length = check_f64_range(
            SEC,
            "load_engage_length",
            get_f("load_engage_length", 5.0)?,
            None,
            Some(0.0),
            Some(5.0),
        )?;
        let load_engage_speed = check_f64_range(
            SEC,
            "load_engage_speed",
            get_f("load_engage_speed", 1.0)?,
            None,
            Some(0.0),
            Some(1.0),
        )?;
        let load_extrude_length = check_f64_range(
            SEC,
            "load_extrude_length",
            get_f("load_extrude_length", 9.0)?,
            None,
            Some(0.0),
            Some(9.0),
        )?;
        let load_extrude_speed = check_f64_range(
            SEC,
            "load_extrude_speed",
            get_f("load_extrude_speed", 3.0)?,
            None,
            Some(0.0),
            Some(3.0),
        )?;
        let load_box_finish_length = check_i64_range(
            SEC,
            "load_box_finish_length",
            get_i("load_box_finish_length", 3)?,
            1,
            3,
        )? as u8;
        let busy_retries =
            check_i64_range(SEC, "busy_retries", get_i("busy_retries", 2)?, 0, 10)? as usize;
        let busy_retry_delay = check_f64_range(
            SEC,
            "busy_retry_delay",
            get_f("busy_retry_delay", 1.0)?,
            Some(0.1),
            None,
            Some(5.0),
        )?;
        let stall_retry_motion = get_b("stall_retry_motion", false)?;
        let x_max = cfg
            .get_f64_or("stepper_x", "position_max", 262.0)
            .unwrap_or(262.0);
        let stall_retry_z_lift = check_f64_range(
            SEC,
            "stall_retry_z_lift",
            get_f("stall_retry_z_lift", 10.0)?,
            Some(0.0),
            None,
            Some(50.0),
        )?;
        let stall_retry_moves = parse_stall_retry_moves(
            &cfg.get_str_or(SEC, "stall_retry_moves", "Y255, X220, Y40, X40"),
            x_max,
            purge_safe_y,
        )?;
        let path_owner_from_feed_slot = get_b("path_owner_from_feed_slot", true)?;
        let toolchange_purge_from_file = get_b("toolchange_purge_from_file", true)?;
        let clog_detection = get_b("clog_detection", false)?;
        let clog_extruder_length = check_f64_range(
            SEC,
            "clog_extruder_length",
            get_f("clog_extruder_length", 80.0)?,
            Some(30.0),
            None,
            None,
        )?;
        let clog_wheel_reset_length = check_f64_range(
            SEC,
            "clog_wheel_reset_length",
            get_f("clog_wheel_reset_length", 18.0)?,
            None,
            Some(0.0),
            None,
        )?;
        let filament_sensor_name = cfg.get_str_or(SEC, "filament_sensor_name", "filament_sensor");
        let manage_runout_sensor = get_b("manage_runout_sensor", true)?;
        let env_poll_interval = check_f64_range(
            SEC,
            "env_poll_interval",
            get_f("env_poll_interval", 2.0)?,
            Some(0.0),
            None,
            None,
        )?;
        let print_poll_interval = check_f64_range(
            SEC,
            "print_poll_interval",
            get_f("print_poll_interval", 0.0)?,
            Some(0.0),
            None,
            None,
        )?;
        let console_frames = get_b("console_frames", false)?;
        let stats_path = cfg
            .get_raw(SEC, "stats_path")
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| config_dir.join("hark_cfs_stats.json"));

        Ok(Self {
            addr,
            fitted_mode,
            reprobe_interval_s,
            allow_actuation,
            purge_safe_y,
            purge_entry_x,
            purge_gate_x,
            purge_x,
            purge_y,
            purge_return_x,
            purge_position_tolerance,
            purge_speed,
            purge_min_z,
            toolchange_lift,
            toolchange_temp_margin,
            purge_retract_length,
            purge_retract_speed,
            purge_cool_time,
            purge_cool_fan,
            purge_fans,
            purge_extrude_length,
            purge_extrude_speed,
            purge_chunk_length,
            purge_minimum_actual_length,
            clean_left_x,
            clean_right_x,
            clean_circle_left_x,
            clean_circle_right_x,
            clean_y,
            clean_speed,
            clean_circle_speed,
            clean_accel,
            clean_brush_strokes,
            clean_brush_left_x,
            clean_brush_right_x,
            cutter_x,
            cutter_y,
            cutter_speed,
            cutter_cut_x,
            cutter_release_x,
            cutter_ram_speed,
            cutter_release_speed,
            cutter_ram_accel,
            cutter_retract_length,
            cutter_retract_speed,
            cutter_tip_length,
            cutter_tip_push_speed,
            cutter_tip_pull_speed,
            cutter_switch_pin: cutter_switch_pin.to_string(),
            cutter_cal_start_x,
            cutter_cal_min_x,
            cutter_cal_max_x,
            cutter_stall_offset,
            runout_push_length,
            runout_purge_length,
            unload_fast_pulls,
            unload_pull_length,
            unload_pull_speed,
            unload_final_length,
            unload_final_speed,
            unload_rewind_pause_ms,
            unload_bus_timeout,
            unload_sensor_timeout,
            unload_clear_tries,
            unload_clear_length,
            unload_clear_speed,
            unload_shake_moves,
            unload_shake_distance,
            sensor_poll_interval,
            load_bus_timeout,
            load_timeout,
            load_sensor_grace,
            load_poll_interval,
            load_stage5_timeout,
            load_arrival_poll_interval,
            load_retries,
            load_engage_length,
            load_engage_speed,
            load_extrude_length,
            load_extrude_speed,
            load_box_finish_length,
            busy_retries,
            busy_retry_delay,
            stall_retry_motion,
            stall_retry_z_lift,
            stall_retry_moves,
            path_owner_from_feed_slot,
            toolchange_purge_from_file,
            clog_detection,
            clog_extruder_length,
            clog_wheel_reset_length,
            filament_sensor_name: filament_sensor_name.to_string(),
            manage_runout_sensor,
            env_poll_interval,
            print_poll_interval,
            console_frames,
            stats_path,
        })
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct CfsSlotStatsRecord {
    #[serde(deserialize_with = "de_lenient_u64")]
    pub loads: u64,
    #[serde(deserialize_with = "de_lenient_u64")]
    pub load_failures: u64,
    #[serde(deserialize_with = "de_lenient_u64")]
    pub retried_loads: u64,
    #[serde(deserialize_with = "de_lenient_u64")]
    pub changes_paused: u64,
    #[serde(deserialize_with = "de_lenient_u64")]
    pub clogs: u64,
    #[serde(deserialize_with = "de_lenient_u64")]
    pub runouts: u64,
    #[serde(deserialize_with = "de_lenient_u64")]
    pub cut_misses: u64,
    #[serde(deserialize_with = "de_lenient_bool_vec")]
    pub recent: Vec<bool>,
    #[serde(flatten, default, skip_serializing_if = "BTreeMap::is_empty")]
    pub extra: BTreeMap<String, Value>,
}

#[derive(Debug, Clone)]
pub struct PendingToolchange {
    pub slot: String,
    pub old_slot: String,
    pub start: [f64; 4],
    pub purge_length: Option<f64>,
    pub full_length: Option<f64>,
    pub new_temp: f64,
    pub purge_temp: f64,
}

/// 4-slot Creality Filament System controller (`[k2_cfs]`).
pub struct K2Cfs {
    pub cfg: K2CfsConfig,
    pub fitted: bool,
    pub status: Map<String, Value>,
    pub slot_stats: BTreeMap<String, CfsSlotStatsRecord>,
    pub print_start_transaction: bool,
    pub pending_change: Option<PendingToolchange>,
    pub last_actuation_time: f64,
    pub env_poll_failures: u32,
    pub clog_baseline: Option<(f64, f64)>,
    pub cutter_switch_state: Option<bool>,
    cutter_recording: bool,
    cutter_events: Vec<(f64, bool)>,
    pub last_resp: Vec<u8>,
    flush_cache: Option<((PathBuf, u128, u64), FlushMetadata)>,
    busd_cfs_cfg: Option<(u8, u64, Vec<String>)>,
    last_env_poll_time: Option<f64>,
    pending_cal_invalidations: Vec<(String, String)>,
}

impl K2Cfs {
    pub const RECENT_LOADS: usize = 10;
    pub const RECENT_WARN: usize = 3;

    pub fn new(cfg: K2CfsConfig) -> Self {
        let fitted = cfg.fitted_mode != CfsFittedMode::No;
        let slot_stats = Self::load_stats_from(&cfg.stats_path);
        let mut status = Map::new();
        status.insert("fitted".into(), json!(fitted));
        status.insert("fitted_setting".into(), json!(cfg.fitted_mode.as_str()));
        status.insert("detected".into(), Value::Null);
        status.insert(
            "online".into(),
            if fitted { Value::Null } else { json!(false) },
        );
        status.insert("feed_enabled".into(), Value::Null);
        status.insert("feed_slot".into(), Value::Null);
        status.insert("last_loaded_slot".into(), Value::Null);
        status.insert("running_out".into(), Value::Null);
        status.insert("runout_next".into(), json!(""));
        status.insert("runout_warning".into(), json!(""));
        status.insert("change_pending".into(), Value::Null);
        status.insert("last_change_error".into(), json!(""));
        status.insert("slot_stats".into(), Self::stats_summary_of(&slot_stats));
        Self {
            cfg,
            fitted,
            status,
            slot_stats,
            print_start_transaction: false,
            pending_change: None,
            last_actuation_time: 0.0,
            env_poll_failures: 0,
            clog_baseline: None,
            cutter_switch_state: None,
            cutter_recording: false,
            cutter_events: Vec::new(),
            last_resp: Vec::new(),
            flush_cache: None,
            busd_cfs_cfg: None,
            last_env_poll_time: None,
            pending_cal_invalidations: Vec::new(),
        }
    }

    pub fn take_pending_cal_invalidations(&mut self) -> Vec<(String, String)> {
        std::mem::take(&mut self.pending_cal_invalidations)
    }

    fn load_stats_from(path: &Path) -> BTreeMap<String, CfsSlotStatsRecord> {
        let mut out: BTreeMap<String, CfsSlotStatsRecord> = CFS_SLOT_LETTERS
            .iter()
            .map(|&s| (s.to_string(), CfsSlotStatsRecord::default()))
            .collect();
        if let Ok(bytes) = fs::read(path) {
            if let Ok(val) = serde_json::from_slice::<Value>(&bytes) {
                if let Some(slots_obj) = val.get("slots").and_then(Value::as_object) {
                    for &s in &CFS_SLOT_LETTERS {
                        if let Some(v) = slots_obj.get(s) {
                            if let Ok(mut rec) =
                                serde_json::from_value::<CfsSlotStatsRecord>(v.clone())
                            {
                                if rec.recent.len() > Self::RECENT_LOADS {
                                    rec.recent.drain(..rec.recent.len() - Self::RECENT_LOADS);
                                }
                                out.insert(s.to_string(), rec);
                            }
                        }
                    }
                }
            }
        }
        out
    }

    fn save_stats(&self) {
        let _ = write_json_atomic(&self.cfg.stats_path, &json!({"slots": self.slot_stats}), true);
    }

    fn stats_summary_of(stats: &BTreeMap<String, CfsSlotStatsRecord>) -> Value {
        let mut out = Map::new();
        for (slot, rec) in stats {
            let recent_failures = rec.recent.iter().filter(|&&ok| !ok).count();
            out.insert(
                slot.clone(),
                json!({
                    "loads": rec.loads,
                    "load_failures": rec.load_failures,
                    "recent_failures": recent_failures,
                    "recent": rec.recent.len(),
                }),
            );
        }
        Value::Object(out)
    }

    fn count_stat(&mut self, host: &mut dyn HostAdapter, slot: &str, key: &str, ok: Option<bool>) {
        let Some(rec) = self.slot_stats.get_mut(slot) else {
            return;
        };
        match key {
            "loads" => rec.loads += 1,
            "load_failures" => rec.load_failures += 1,
            "retried_loads" => rec.retried_loads += 1,
            "changes_paused" => rec.changes_paused += 1,
            "clogs" => rec.clogs += 1,
            "runouts" => rec.runouts += 1,
            "cut_misses" => rec.cut_misses += 1,
            _ => {}
        }
        let mut warn_msg = None;
        if let Some(outcome) = ok {
            rec.recent.push(outcome);
            if rec.recent.len() > Self::RECENT_LOADS {
                rec.recent.drain(..rec.recent.len() - Self::RECENT_LOADS);
            }
            let failed = rec.recent.iter().filter(|&&x| !x).count();
            if !outcome && failed >= Self::RECENT_WARN {
                warn_msg = Some(format!(
                    "CFS slot {slot} has failed {failed} of its last {} load attempts. Check its spool turns freely, the filament end is cut clean and its path to the hub is clear.",
                    rec.recent.len()
                ));
            }
        }
        self.status
            .insert("slot_stats".into(), Self::stats_summary_of(&self.slot_stats));
        self.save_stats();
        if let Some(msg) = warn_msg {
            host.respond_info(&msg);
        }
    }

    pub fn note_cutter_switch(&mut self, eventtime: f64, returned: bool) {
        self.cutter_switch_state = Some(returned);
        if self.cutter_recording {
            self.cutter_events.push((eventtime, returned));
        }
    }

    fn current_cutter_returned(&mut self, host: &dyn HostAdapter) -> Option<bool> {
        if let Some(st) = host.cutter_switch_returned() {
            self.cutter_switch_state = Some(st);
        }
        self.cutter_switch_state
    }

    pub fn set_fitted(&mut self, fitted: bool) {
        self.fitted = fitted;
        self.status.insert("fitted".into(), json!(fitted));
        if !fitted {
            self.status.insert("online".into(), json!(false));
            self.status.insert("feed_enabled".into(), Value::Null);
            self.status.insert("active_slot".into(), Value::Null);
            self.status.insert("active_mask".into(), Value::Null);
        }
    }

    pub fn desired_busd_cfs_monitor(&self, bus: &K2MotorBus, printing: bool) -> (u64, Vec<String>) {
        if !self.fitted || self.cfg.fitted_mode == CfsFittedMode::No {
            return (0, Vec::new());
        }
        if bus.cfs_detected == Some(false) {
            return (0, Vec::new());
        }
        let mut interval = self.cfg.env_poll_interval;
        if interval <= 0.0 {
            return (0, Vec::new());
        }
        if self.cfg.print_poll_interval > 0.0 && printing {
            interval = self.cfg.print_poll_interval;
        }
        let mut cmds = vec![bus_proto::encode_hex(CfsQueryKind::Measuring.payload())];
        if printing {
            cmds.push(bus_proto::encode_hex(CfsQueryKind::FilamentSensor.payload()));
            if self.cfg.clog_detection {
                cmds.push(bus_proto::encode_hex(CfsQueryKind::MeasuringWheel.payload()));
            }
        }
        ((interval * 1000.0).round() as u64, cmds)
    }

    pub fn sync_busd_monitor(
        &mut self,
        host: &dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
    ) {
        if !bus.monitor_configured && !bus.monitor_wanted {
            return;
        }
        let printing = host.print_state().state == "printing";
        let (iv_ms, cmds) = self.desired_busd_cfs_monitor(bus, printing);
        let key = (self.cfg.addr, iv_ms, cmds.clone());
        if self.busd_cfs_cfg.as_ref() == Some(&key) {
            return;
        }
        if bus.update_busd_monitor(
            transport,
            None,
            Some(self.cfg.addr),
            Some(iv_ms),
            Some(&cmds),
        ) {
            self.busd_cfs_cfg = Some(key);
        }
    }

    fn require_cfs(&self, bus: &K2MotorBus) -> Result<(), String> {
        if !self.fitted {
            let reason = if self.cfg.fitted_mode == CfsFittedMode::Auto {
                "found"
            } else {
                "on this printer (cfs_fitted: False)"
            };
            return Err(format!(
                "No CFS {reason}: the printer uses the rear spool holder. Use LOAD_FILAMENT / UNLOAD_FILAMENT."
            ));
        }
        if self.status.get("online") == Some(&json!(false)) && bus.cfs_detected == Some(false) {
            return Err(
                "The CFS is not answering. Check its cable and power. If this printer has no CFS, set cfs_fitted: auto or False under [k2_cfs] in printer-overrides.cfg and restart."
                    .to_string(),
            );
        }
        Ok(())
    }

    fn require_actuation(&self) -> Result<(), String> {
        if !self.cfg.allow_actuation {
            return Err("CFS actuation is disabled; set allow_actuation: true".to_string());
        }
        Ok(())
    }

    fn require_idle(&self, host: &dyn HostAdapter) -> Result<(), String> {
        if self.print_start_transaction {
            return Ok(());
        }
        let st = host.print_state().state;
        if st == "printing" || st == "paused" {
            return Err(format!("CFS operation refused while print state is {st}"));
        }
        Ok(())
    }

    fn require_hot_extruder(&self, host: &dyn HostAdapter) -> Result<(), String> {
        let th = host.toolhead_state();
        if !th.extruder_can_extrude {
            return Err(format!(
                "CFS unload requires a preheated extruder (current {:.1}C, target {:.1}C)",
                th.extruder_temp, th.extruder_target
            ));
        }
        Ok(())
    }

    fn require_safe_motion(
        &self,
        host: &dyn HostAdapter,
        gcmd: &GcodeParams,
        command: &str,
    ) -> Result<[f64; 4], String> {
        self.require_actuation()?;
        if gcmd.get_i64("CONFIRM", Some(0))?.unwrap_or(0) != 1 {
            return Err(format!("{command} requires CONFIRM=1"));
        }
        let th = host.toolhead_state();
        let unhomed_z = gcmd.get_i64("UNHOMED_Z", Some(0))?.unwrap_or(0) == 1;
        if unhomed_z {
            if !th.homed_axes.contains('x') || !th.homed_axes.contains('y') {
                return Err(format!("{command} requires X and Y homed"));
            }
            return Ok(th.position);
        }
        if !th.homed_axes.contains('x')
            || !th.homed_axes.contains('y')
            || !th.homed_axes.contains('z')
        {
            return Err("CFS move requires X, Y, and Z homed".to_string());
        }
        if th.position[2] < self.cfg.purge_min_z {
            return Err(format!(
                "CFS move requires Z >= {:.3} (current {:.3})",
                self.cfg.purge_min_z, th.position[2]
            ));
        }
        Ok(th.position)
    }

    fn require_position(
        &self,
        pos: [f64; 4],
        expected_x: f64,
        expected_y: f64,
        desc: &str,
    ) -> Result<(), String> {
        let tol = self.cfg.purge_position_tolerance;
        if (pos[0] - expected_x).abs() > tol || (pos[1] - expected_y).abs() > tol {
            return Err(format!(
                "{desc} requires the toolhead at X{expected_x:.3} Y{expected_y:.3} within {tol:.3}mm (current X{:.3} Y{:.3})",
                pos[0], pos[1]
            ));
        }
        Ok(())
    }

    pub fn run_query(
        &mut self,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        kind: CfsQueryKind,
    ) -> Result<Value, String> {
        let (_, resp) = bus.xfer(transport, self.cfg.addr, kind.payload(), 64, 0.2, None, None)?;
        let Some(p) = cfs_frame_payload(&resp) else {
            return Ok(json!({
                "error": "no/short response",
                "resp": if resp.is_empty() { "(none)".to_string() } else { hex_spaced(&resp) },
            }));
        };
        Ok(cfs_decode_query(kind, p))
    }

    /// Read `MEASURING` (`ff 0a`), draining up to 4 queued `0x30` slot events first.
    pub fn measuring(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
    ) -> Result<Value, String> {
        let mut m = Value::Null;
        for _ in 0..CFS_STATE_EVENT_DRAIN {
            m = self.run_query(bus, transport, CfsQueryKind::Measuring)?;
            let Some(evs) = m.get("slot_events").and_then(Value::as_object).cloned() else {
                break;
            };
            self.note_slot_events(&evs);
        }
        self.note_measuring_box_state(host, &m);
        Ok(m)
    }

    fn note_slot_events(&mut self, events: &Map<String, Value>) {
        if !events.is_empty() {
            let text: Vec<String> = events
                .iter()
                .map(|(s, e)| {
                    let ev_str = e
                        .as_str()
                        .map(str::to_string)
                        .unwrap_or_else(|| e.to_string());
                    if matches!(ev_str.as_str(), "inserted" | "removed" | "rfid_ready") {
                        self.pending_cal_invalidations
                            .push((s.clone(), ev_str.clone()));
                    }
                    format!("{s} {ev_str}")
                })
                .collect();
            self.status
                .insert("last_slot_event".into(), json!(text.join(", ")));
        }
    }

    fn note_measuring_box_state(&mut self, host: &mut dyn HostAdapter, m: &Value) {
        if m.get("box_state").is_some() {
            let box_runout = m
                .get("box_runout")
                .and_then(Value::as_bool)
                .unwrap_or(false);
            let prev_runout = self
                .status
                .get("box_runout")
                .and_then(Value::as_bool)
                .unwrap_or(false);
            if box_runout && !prev_runout {
                if let Some(feed_slot) = self
                    .status
                    .get("feed_slot")
                    .and_then(Value::as_str)
                    .map(str::to_string)
                {
                    self.count_stat(host, &feed_slot, "runouts", None);
                }
            }
            for key in ["box_state", "box_state_name", "box_runout"] {
                if let Some(v) = m.get(key) {
                    self.status.insert(key.into(), v.clone());
                }
            }
            if let Some(st) = m.get("status") {
                self.status.insert("box_status_code".into(), st.clone());
            }
        }
    }

    pub fn run_actuation(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        name: &str,
        payload: &[u8],
        timeout_s: f64,
    ) -> Result<(Vec<u8>, Vec<u8>), CfsActuationError> {
        let opcode = payload[1];
        let mut busy = 0usize;
        loop {
            self.last_actuation_time = host.monotonic();
            let (frame, resp) = bus
                .xfer(transport, self.cfg.addr, payload, 64, timeout_s, None, None)
                .map_err(CfsActuationError::Transport)?;
            self.last_resp = resp.clone();
            if let Some(p) = cfs_frame_payload(&resp) {
                if p.len() >= 2 && p[1] == opcode {
                    if p[0] == CFS_STATUS_OK {
                        return Ok((frame, resp));
                    }
                    if p[0] == CFS_STATUS_BUSY && busy < self.cfg.busy_retries {
                        busy += 1;
                        host.pause(self.cfg.busy_retry_delay);
                        continue;
                    }
                    let note = self.frames_note(&[hex_spaced(&frame), hex_spaced(&resp)]);
                    return Err(CfsActuationError::Status {
                        status: p[0],
                        message: format!("{name} failed: box status {}{note}", cfs_status_label(Some(p[0]))),
                    });
                }
            }
            let resp_desc = if resp.is_empty() {
                "(none)".to_string()
            } else {
                hex_spaced(&resp)
            };
            let why = if resp.is_empty() {
                "the box did not answer"
            } else {
                "the box's answer made no sense"
            };
            let note = self.frames_note(&[hex_spaced(&frame), resp_desc]);
            return Err(CfsActuationError::Transport(format!(
                "{name} failed: {why}{note}"
            )));
        }
    }

    fn frames_note(&self, frames: &[String]) -> String {
        if self.cfg.console_frames && !frames.is_empty() {
            format!("\n{}", frames.join("\n"))
        } else {
            String::new()
        }
    }

    fn hub_mask(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
    ) -> Result<u8, String> {
        let (_, resp) = self
            .run_actuation(
                host,
                bus,
                transport,
                "GET_CONNECTIONS_SENSOR",
                &[0xFF, 0x08, 0x01],
                0.2,
            )
            .map_err(|e| e.to_string())?;
        Ok(cfs_frame_payload(&resp)
            .and_then(|p| p.get(2).copied())
            .unwrap_or(0))
    }

    fn path_mask(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        measuring: &Value,
    ) -> u8 {
        let mask = measuring
            .get("active_mask")
            .and_then(Value::as_u64)
            .unwrap_or(0) as u8;
        let feed_slot = self
            .status
            .get("feed_slot")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        let Ok(slot_mask) = cfs_slot_mask(&feed_slot) else {
            return mask;
        };
        if mask != 0
            || !self.cfg.path_owner_from_feed_slot
            || measuring.get("box_state").and_then(Value::as_u64) == Some(CFS_BOX_STATE_ERROR as u64)
            || host.nozzle_filament_detected() != Some(true)
        {
            return mask;
        }
        match self.hub_mask(host, bus, transport) {
            Ok(hub) if hub == slot_mask => slot_mask,
            _ => mask,
        }
    }

    fn best_effort_stop(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
    ) {
        let _ = self.run_actuation(
            host,
            bus,
            transport,
            "TIGHTEN_UP DISABLE",
            &[0xFF, 0x0F, CFS_TENSION_DISABLE],
            0.2,
        );
        let _ = self.run_actuation(
            host,
            bus,
            transport,
            "SET_BOX_MODE IDLE",
            &[0xFF, 0x04, 0x00, CFS_MODE_IDLE],
            0.2,
        );
    }

    fn set_preloading(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        enable: bool,
    ) -> Result<(), String> {
        let label = if enable {
            "SET_PRE_LOADING ON"
        } else {
            "SET_PRE_LOADING OFF"
        };
        self.run_actuation(
            host,
            bus,
            transport,
            label,
            &[0xFF, 0x0D, 0x0F, u8::from(enable)],
            0.2,
        )
        .map(|_| ())
        .map_err(|e| e.to_string())
    }

    fn finish_unload(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        mask: u8,
    ) -> Result<(), CfsActuationError> {
        self.run_actuation(
            host,
            bus,
            transport,
            "RETRUDE FINISH",
            &[0xFF, 0x11, mask, 0x01],
            self.cfg.unload_bus_timeout,
        )
        .map(|_| ())
    }

    fn clear_hub(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
    ) -> Result<(), String> {
        let present = self.hub_mask(host, bus, transport)?;
        if present == 0 {
            return Ok(());
        }
        host.respond_info(&format!(
            "CFS hub holds filament (mask 0x{present:02x}); rewinding it"
        ));
        self.run_actuation(
            host,
            bus,
            transport,
            "SET_BOX_MODE IDLE",
            &[0xFF, 0x04, 0x00, CFS_MODE_IDLE],
            0.2,
        )
        .map_err(|e| e.to_string())?;
        self.finish_unload(host, bus, transport, present)
            .map_err(|e| e.to_string())?;
        let still = self.hub_mask(host, bus, transport)?;
        if still != 0 {
            return Err(format!(
                "CFS hub still holds filament after rewinding (mask 0x{still:02x})"
            ));
        }
        Ok(())
    }

    fn wait_nozzle_filament(&self, host: &mut dyn HostAdapter, expected: bool, timeout_s: f64, poll_s: f64) -> bool {
        let deadline = host.monotonic() + timeout_s;
        loop {
            if host.nozzle_filament_detected() == Some(expected) {
                return true;
            }
            let now = host.monotonic();
            if now >= deadline {
                return false;
            }
            host.pause((deadline - now).min(poll_s.max(0.02)));
        }
    }

    /// Select the automatic runout failover slot: same material type + same colour + loaded + entry sensor true.
    pub fn matching_slot(
        &self,
        slot: &str,
        loaded_sensors: Option<&[bool]>,
        slots_store: &HarkCfsSlots,
    ) -> Option<String> {
        let old = slots_store.slots.get(slot)?;
        let want_type = old.material_type.trim().to_ascii_uppercase();
        let want_col = old.color.trim().to_ascii_uppercase();
        if want_type.is_empty() {
            return None;
        }
        for (idx, &cand) in CFS_SLOT_LETTERS.iter().enumerate() {
            if cand == slot {
                continue;
            }
            let Some(rec) = slots_store.slots.get(cand) else {
                continue;
            };
            let sensor_ok = loaded_sensors
                .and_then(|arr| arr.get(idx).copied())
                .unwrap_or(true);
            if rec.loaded
                && rec.material_type.trim().to_ascii_uppercase() == want_type
                && rec.color.trim().to_ascii_uppercase() == want_col
                && sensor_ok
            {
                return Some(cand.to_string());
            }
        }
        None
    }

    /// Periodic environment, early-runout, and hub-wheel clog check (`_env_poll`).
    pub fn env_poll(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        slots_store: Option<&HarkCfsSlots>,
        runout_refill_enabled: bool,
    ) -> Result<(), String> {
        if !self.fitted {
            return Ok(());
        }
        self.sync_busd_monitor(host, bus, transport);
        let now = host.monotonic();
        if self.print_start_transaction || (now - self.last_actuation_time) < 5.0 {
            self.clog_baseline = None;
            return Ok(());
        }
        let m = self
            .measuring(host, bus, transport)
            .unwrap_or_else(|_| json!({"error": "exception"}));
        if m.get("temperature").is_some() || m.get("box_state").is_some() {
            self.env_poll_failures = 0;
            self.status.insert("online".into(), json!(true));
            for key in [
                "temperature",
                "humidity",
                "active_mask",
                "active_slots",
                "active_slot",
                "selection_setting",
            ] {
                if let Some(v) = m.get(key) {
                    self.status.insert(key.into(), v.clone());
                }
            }
        } else {
            self.env_poll_failures += 1;
            if self.env_poll_failures >= 3 {
                self.status.insert("online".into(), json!(false));
                let ps = host.print_state();
                if self.cfg.fitted_mode == CfsFittedMode::Auto
                    && self.fitted
                    && self.status.get("detected") == Some(&json!(true))
                    && ps.state != "printing"
                    && ps.state != "paused"
                {
                    self.set_fitted(false);
                    self.sync_busd_monitor(host, bus, transport);
                    host.respond_info(
                        "CFS disconnected: printing from the rear spool holder (external spool) until a CFS is connected again.",
                    );
                    return Ok(());
                }
            }
        }
        self.check_running_out(host, bus, transport, slots_store, runout_refill_enabled);
        self.check_clog(host, bus, transport);
        Ok(())
    }

    pub fn check_running_out(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        slots_store: Option<&HarkCfsSlots>,
        runout_refill_enabled: bool,
    ) {
        let printing = host.print_state().state == "printing";
        let feed_enabled = self
            .status
            .get("feed_enabled")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let feed_slot = self
            .status
            .get("feed_slot")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        if !printing || !feed_enabled || feed_slot.is_empty() {
            if self.status.get("running_out").and_then(Value::as_str).is_some() {
                self.clear_runout_warning();
            }
            return;
        }
        if self.status.get("running_out").and_then(Value::as_str) == Some(feed_slot.as_str()) {
            return;
        }
        let Ok(fres) = self.run_query(bus, transport, CfsQueryKind::FilamentSensor) else {
            return;
        };
        let Some(arr) = fres.get("slots_loaded").and_then(Value::as_array) else {
            return;
        };
        if arr.len() < 4 {
            return;
        }
        let loaded: Vec<bool> = arr.iter().map(|v| v.as_bool().unwrap_or(false)).collect();
        self.status.insert("slots_loaded".into(), json!(loaded));
        let Ok(slot_idx) = cfs_slot_index(&feed_slot) else {
            return;
        };
        if loaded[slot_idx] {
            return;
        }
        let pick = slots_store.and_then(|st| self.matching_slot(&feed_slot, Some(&loaded), st));
        let (next_slot, msg) = match &pick {
            Some(p) if runout_refill_enabled => (
                p.clone(),
                format!(
                    "Slot {feed_slot} is running out. Slot {p} (same filament) takes over automatically when it does."
                ),
            ),
            _ => (
                String::new(),
                format!(
                    "Slot {feed_slot} is running out and no other slot has the same filament. The print will pause when it runs out: have a new spool ready."
                ),
            ),
        };
        self.status.insert("running_out".into(), json!(feed_slot));
        self.status.insert("runout_next".into(), json!(next_slot));
        self.status.insert("runout_warning".into(), json!(msg));
        host.respond_info(&msg);
    }

    pub fn clear_runout_warning(&mut self) {
        self.status.insert("running_out".into(), Value::Null);
        self.status.insert("runout_next".into(), json!(""));
        self.status.insert("runout_warning".into(), json!(""));
    }

    pub fn check_clog(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
    ) {
        let feeding = self
            .status
            .get("feed_enabled")
            .and_then(Value::as_bool)
            .unwrap_or(false)
            || self.status.get("box_state").and_then(Value::as_u64)
                == Some(CFS_BOX_STATE_PRINT as u64);
        let printing = host.print_state().state == "printing";
        let feed_slot = self
            .status
            .get("feed_slot")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        let running_out = self.status.get("running_out").and_then(Value::as_str).is_some();
        let box_runout = self
            .status
            .get("box_runout")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        if !self.cfg.clog_detection
            || !printing
            || !feeding
            || feed_slot.is_empty()
            || running_out
            || box_runout
        {
            self.clog_baseline = None;
            return;
        }
        let Ok(wres) = self.run_query(bus, transport, CfsQueryKind::MeasuringWheel) else {
            self.clog_baseline = None;
            return;
        };
        if wres.get("error").is_some() {
            self.clog_baseline = None;
            return;
        }
        let Some(wheel) = wres.get("wheel_mm").and_then(Value::as_f64) else {
            return;
        };
        let e_pos = host
            .past_extruder_position()
            .unwrap_or_else(|| host.toolhead_state().position[3]);
        self.status.insert("wheel_mm".into(), json!(round2(wheel)));
        match self.clog_baseline {
            None => {
                self.clog_baseline = Some((e_pos, wheel));
            }
            Some((_, w0)) if (wheel - w0).abs() > self.cfg.clog_wheel_reset_length => {
                self.clog_baseline = Some((e_pos, wheel));
            }
            Some((e0, w0)) => {
                let extruded = e_pos - e0;
                if extruded <= self.cfg.clog_extruder_length {
                    return;
                }
                self.clog_baseline = None;
                let msg = format!(
                    "CFS clog check: the extruder fed {:.0} mm but the CFS measuring wheel moved only {:.1} mm, so filament is not coming through from slot {feed_slot}. Print paused: check for a tangle or a jam between the CFS and the toolhead, then RESUME.",
                    extruded,
                    (wheel - w0).abs()
                );
                self.status.insert("last_clog".into(), json!(msg));
                self.count_stat(host, &feed_slot, "clogs", None);
                host.respond_raw(&format!("!! {msg}"));
                let _ = host.run_gcode("PAUSE");
            }
        }
    }

    // --- CFS G-code Commands ---

    pub fn cmd_cfs_status(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
    ) -> Result<(), String> {
        self.require_cfs(bus)?;
        let mut out_lines = Vec::new();
        let mut online = false;
        let mut results = Map::new();
        for kind in CfsQueryKind::ALL {
            let r = if kind == CfsQueryKind::Measuring {
                self.measuring(host, bus, transport)?
            } else {
                self.run_query(bus, transport, kind)?
            };
            if r.get("error").is_none() {
                online = true;
            }
            out_lines.push(format!("{}: {r}", kind.name()));
            results.insert(kind.name().into(), r);
        }
        self.status.insert("online".into(), json!(online));
        if let Some(v) = results.get("VERSION_SN") {
            if let Some(fw) = v.get("firmware") {
                self.status.insert("firmware".into(), fw.clone());
            }
            if let Some(sn) = v.get("sn") {
                self.status.insert("sn".into(), sn.clone());
            }
        }
        if let Some(sl) = results
            .get("FILAMENT_SENSOR")
            .and_then(|v| v.get("slots_loaded"))
        {
            self.status.insert("slots_loaded".into(), sl.clone());
        }
        if let Some(rem) = results.get("REMAIN_LEN").and_then(|v| v.get("remain")) {
            self.status.insert("remain".into(), rem.clone());
        }
        if let Some(b) = results.get("BUFFER_STATE") {
            if let Some(bs) = b.get("buffer_state") {
                self.status.insert("buffer_state".into(), bs.clone());
            }
            if let Some(bn) = b.get("buffer") {
                self.status.insert("buffer".into(), bn.clone());
            }
        }
        if let Some(m) = results.get("MEASURING") {
            for key in [
                "temperature",
                "humidity",
                "active_mask",
                "active_slots",
                "active_slot",
                "selection_setting",
            ] {
                if let Some(val) = m.get(key) {
                    self.status.insert(key.into(), val.clone());
                }
            }
        }
        if let Some(bm) = results.get("BOX_MODE") {
            for key in ["box_mode_code", "box_mode"] {
                if let Some(val) = bm.get(key) {
                    self.status.insert(key.into(), val.clone());
                }
            }
        }
        host.respond_info(&format!(
            "CFS addr {}\n{}",
            self.cfg.addr,
            out_lines.join("\n")
        ));
        Ok(())
    }

    pub fn cmd_cfs_query(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<Value, String> {
        self.require_cfs(bus)?;
        let kind = CfsQueryKind::from_name(gcmd.req_str("CMD")?)?;
        let res = self.run_query(bus, transport, kind)?;
        host.respond_info(&format!("{}: {res}", kind.name()));
        Ok(res)
    }

    fn start_feed(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
        slot: &str,
        require_confirm: bool,
        require_selected: bool,
    ) -> Result<(), String> {
        self.require_actuation()?;
        if require_confirm && gcmd.get_i64("CONFIRM", Some(0))?.unwrap_or(0) != 1 {
            return Err("CFS_FEED_START requires CONFIRM=1".to_string());
        }
        let mask = cfs_slot_mask(slot)?;
        let slot_idx = cfs_slot_index(slot)?;
        let fil = self.run_query(bus, transport, CfsQueryKind::FilamentSensor)?;
        let loaded = fil
            .get("slots_loaded")
            .and_then(Value::as_array)
            .and_then(|a| a.get(slot_idx))
            .and_then(Value::as_bool)
            .unwrap_or(false);
        if !loaded {
            return Err(format!("CFS slot {slot} does not report filament"));
        }
        if host.nozzle_filament_detected() != Some(true) {
            return Err("No filament at nozzle; loaded-path feed only".to_string());
        }
        let m = self.measuring(host, bus, transport)?;
        let old_mask = self.path_mask(host, bus, transport, &m);
        if require_selected && old_mask != mask {
            return Err(format!(
                "T{slot_idx} requests slot {slot} but CFS selected mask is 0x{old_mask:02x}; physical tool change is not implemented"
            ));
        }
        if old_mask != 0 && old_mask != mask {
            return Err(format!(
                "CFS selected mask is 0x{old_mask:02x}; refusing slot {slot}"
            ));
        }

        let mut sent = Vec::new();
        let arm_res = (|| -> Result<(), CfsActuationError> {
            let (f1, _) = self.run_actuation(
                host,
                bus,
                transport,
                "SET_BOX_MODE PRINT",
                &[0xFF, 0x04, mask, CFS_MODE_PRINT],
                0.2,
            )?;
            sent.push(hex_spaced(&f1));
            let (f2, _) = self.run_actuation(
                host,
                bus,
                transport,
                "TIGHTEN_UP ENABLE",
                &[0xFF, 0x0F, CFS_TENSION_ENABLE],
                0.2,
            )?;
            sent.push(hex_spaced(&f2));
            Ok(())
        })();
        if let Err(e) = arm_res {
            self.best_effort_stop(host, bus, transport);
            return Err(e.to_string());
        }

        let verified = self.measuring(host, bus, transport)?;
        let box_mode = self.run_query(bus, transport, CfsQueryKind::BoxMode)?;
        let verified_mask = self.path_mask(host, bus, transport, &verified);
        let bm_code = box_mode.get("box_mode_code").and_then(Value::as_u64);
        if verified_mask != mask || bm_code != Some(CFS_BOX_MODE_IDLE as u64) {
            self.best_effort_stop(host, bus, transport);
            return Err(format!(
                "CFS did not arm steady slot {slot} feed: selection={verified} operation_mode={box_mode}"
            ));
        }
        self.status.insert("feed_enabled".into(), json!(true));
        self.status.insert("active_mask".into(), json!(mask));
        self.status.insert("active_slots".into(), json!([slot]));
        self.status.insert("active_slot".into(), json!(slot));
        self.status.insert(
            "box_mode_code".into(),
            box_mode.get("box_mode_code").cloned().unwrap_or(Value::Null),
        );
        self.status.insert(
            "box_mode".into(),
            box_mode.get("box_mode").cloned().unwrap_or(Value::Null),
        );
        self.status.insert("feed_slot".into(), json!(slot));
        self.sync_busd_monitor(host, bus, transport);
        host.respond_info(&format!(
            "CFS feed armed for slot {slot}{}",
            self.frames_note(&sent)
        ));
        Ok(())
    }

    pub fn cmd_cfs_feed_start(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        if !self.fitted {
            host.respond_info("No CFS: the extruder feeds from the rear spool");
            return Ok(());
        }
        let slot = gcmd.req_str("SLOT")?.trim().to_ascii_uppercase();
        if matches!(slot.as_str(), "E" | "EXT" | "EXTERNAL") {
            host.respond_info("External spool: nothing for the CFS to feed");
            return Ok(());
        }
        self.start_feed(host, bus, transport, gcmd, &slot, true, false)
    }

    pub fn select_tool(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
        tool_idx: usize,
    ) -> Result<(), String> {
        let slot = CFS_SLOT_LETTERS
            .get(tool_idx)
            .copied()
            .ok_or_else(|| "This printer has tools T0-T3".to_string())?;
        if !self.fitted {
            if slot != "A" {
                return Err(
                    "No CFS on this printer: only T0 (the rear spool) exists".to_string()
                );
            }
            return Ok(());
        }
        host.run_gcode("M400")?;
        self.start_feed(host, bus, transport, gcmd, slot, false, true)?;
        host.respond_info(&format!("T{tool_idx} selected already-loaded CFS slot {slot}"));
        Ok(())
    }

    pub fn cmd_cfs_feed_stop(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
    ) -> Result<(), String> {
        if !self.fitted {
            return Ok(());
        }
        self.require_actuation()?;
        let (f1, _) = self
            .run_actuation(
                host,
                bus,
                transport,
                "TIGHTEN_UP DISABLE",
                &[0xFF, 0x0F, CFS_TENSION_DISABLE],
                0.2,
            )
            .map_err(|e| e.to_string())?;
        let (f2, _) = self
            .run_actuation(
                host,
                bus,
                transport,
                "SET_BOX_MODE IDLE",
                &[0xFF, 0x04, 0x00, CFS_MODE_IDLE],
                0.2,
            )
            .map_err(|e| e.to_string())?;
        let verified = self.run_query(bus, transport, CfsQueryKind::BoxMode)?;
        if verified.get("box_mode_code").and_then(Value::as_u64)
            != Some(CFS_BOX_MODE_IDLE as u64)
        {
            return Err(format!("CFS did not enter IDLE mode: {verified}"));
        }
        self.status.insert("feed_enabled".into(), json!(false));
        self.status
            .insert("box_mode_code".into(), json!(CFS_BOX_MODE_IDLE));
        self.status.insert("box_mode".into(), json!("idle"));
        host.respond_info(&format!(
            "CFS feed disarmed{}",
            self.frames_note(&[hex_spaced(&f1), hex_spaced(&f2)])
        ));
        Ok(())
    }

    pub fn cmd_cfs_preload(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        if !self.fitted {
            return Ok(());
        }
        self.require_actuation()?;
        let enable = gcmd.get_i64("ENABLE", Some(1))?.unwrap_or(1) != 0;
        self.set_preloading(host, bus, transport, enable)?;
        let (label, code) = if enable {
            ("TIGHTEN_UP ENABLE", CFS_TENSION_ENABLE)
        } else {
            ("TIGHTEN_UP DISABLE", CFS_TENSION_DISABLE)
        };
        self.run_actuation(host, bus, transport, label, &[0xFF, 0x0F, code], 0.2)
            .map_err(|e| format!("CFS pre-loading change failed: {e}"))?;
        host.respond_info(&format!(
            "CFS pre-loading {}",
            if enable { "on" } else { "off" }
        ));
        Ok(())
    }

    pub fn cmd_cfs_rfid_read(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        self.require_cfs(bus)?;
        if self.print_start_transaction {
            return Err("A CFS transaction is active".to_string());
        }
        let slot_opt = gcmd
            .get_str("SLOT")
            .map(|s| s.trim().to_ascii_uppercase())
            .filter(|s| !s.is_empty());
        let mask = match &slot_opt {
            Some(s) => cfs_slot_mask(s)?,
            None => 0x0F,
        };
        let (_, resp) = bus.xfer(
            transport,
            self.cfg.addr,
            &[0xFF, 0x02, mask],
            260,
            0.5,
            None,
            None,
        )?;
        let Some(p) = cfs_frame_payload(&resp) else {
            return Err("CFS RFID read: no/short response".to_string());
        };
        if p.len() < 2 || p[1] != 0x02 {
            return Err("CFS RFID read: unexpected response".to_string());
        }
        let records = decode_rfid_records(p).map_err(|e| format!("CFS RFID read failed: {e}"))?;
        let (_, rem_resp) = bus.xfer(
            transport,
            self.cfg.addr,
            &[0xFF, 0x03, mask],
            64,
            0.5,
            None,
            None,
        )?;
        let remain: Vec<u8> = cfs_frame_payload(&rem_resp)
            .filter(|rp| rp.len() > 2)
            .map(|rp| rp[2..rp.len().min(6)].to_vec())
            .unwrap_or_default();
        let mut lines = Vec::new();
        let mut rfid_status = Map::new();
        for (idx, &letter) in CFS_SLOT_LETTERS.iter().enumerate() {
            if (mask & (1 << idx)) == 0 {
                continue;
            }
            let left = remain
                .get(idx)
                .filter(|&&r| r <= 100)
                .map(|r| format!("{r}%"))
                .unwrap_or_else(|| "?".to_string());
            match records.get(letter) {
                None => lines.push(format!("{letter}: no record")),
                Some(entry) if !entry.fields.is_empty() => {
                    let f = &entry.fields;
                    lines.push(format!(
                        "{letter}: material {} colour {} supplier {} batch {} length {} date {}-{}-{} serial {} reserve {}, remaining {left}",
                        f.get("mat_id").map(String::as_str).unwrap_or(""),
                        f.get("color").map(String::as_str).unwrap_or(""),
                        f.get("supplier").map(String::as_str).unwrap_or(""),
                        f.get("batch").map(String::as_str).unwrap_or(""),
                        f.get("len").map(String::as_str).unwrap_or(""),
                        f.get("year").map(String::as_str).unwrap_or(""),
                        f.get("month").map(String::as_str).unwrap_or(""),
                        f.get("day").map(String::as_str).unwrap_or(""),
                        f.get("number").map(String::as_str).unwrap_or(""),
                        f.get("reserve").map(String::as_str).unwrap_or(""),
                    ));
                    rfid_status.insert(letter.into(), json!(entry.fields));
                }
                Some(entry) => {
                    let rec_disp = if entry.record.is_empty() {
                        "empty"
                    } else {
                        &entry.record
                    };
                    lines.push(format!("{letter}: {rec_disp}, remaining {left}"));
                    rfid_status.insert(letter.into(), json!(entry.record));
                }
            }
        }
        self.status.insert("rfid".into(), Value::Object(rfid_status));
        host.respond_info(&format!("CFS RFID\n{}", lines.join("\n")));
        Ok(())
    }

    pub fn cmd_cfs_purge_position(
        &self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        self.require_safe_motion(host, gcmd, "CFS_PURGE_POSITION")?;
        let f = self.cfg.purge_speed * 60.0;
        let script = format!(
            "G90\nG1 Y{:.3} F{f:.3}\nG1 X{:.3} F{f:.3}\nG1 Y{:.3} F{f:.3}\nG1 X{:.3} Y{:.3} F{f:.3}\nG1 X{:.3} Y{:.3} F{f:.3}\nM400",
            self.cfg.purge_safe_y,
            self.cfg.purge_entry_x,
            self.cfg.purge_y,
            self.cfg.purge_gate_x,
            self.cfg.purge_y,
            self.cfg.purge_x,
            self.cfg.purge_y,
        );
        host.run_gcode(&script)?;
        host.respond_info(&format!(
            "CFS purge position reached: X{:.3} Y{:.3}",
            self.cfg.purge_x, self.cfg.purge_y
        ));
        Ok(())
    }

    fn ensure_purge_position(
        &self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let pos = self.require_safe_motion(host, gcmd, "CFS_PURGE_POSITION")?;
        let tol = self.cfg.purge_position_tolerance;
        if (pos[0] - self.cfg.purge_x).abs() <= tol && (pos[1] - self.cfg.purge_y).abs() <= tol {
            return Ok(());
        }
        self.cmd_cfs_purge_position(host, gcmd)
    }

    pub fn cmd_cfs_purge_return(
        &self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let pos = self.require_safe_motion(host, gcmd, "CFS_PURGE_RETURN")?;
        self.require_position(pos, self.cfg.purge_x, self.cfg.purge_y, "CFS purge return")?;
        let f = self.cfg.purge_speed * 60.0;
        host.run_gcode(&format!(
            "G90\nG1 Y{:.3} F{f:.3}\nG1 X{:.3} F{f:.3}\nM400",
            self.cfg.purge_safe_y, self.cfg.purge_return_x
        ))?;
        host.respond_info(&format!(
            "CFS purge return reached: X{:.3} Y{:.3}",
            self.cfg.purge_return_x, self.cfg.purge_safe_y
        ));
        Ok(())
    }

    pub fn purge_wipe_script(&self, final_park: bool) -> String {
        let f = self.cfg.clean_speed * 60.0;
        let cf = self.cfg.clean_circle_speed * 60.0;
        let mut lines = vec![
            "G90".to_string(),
            format!("G1 X{:.3} F{f:.3}", self.cfg.clean_right_x),
            format!("G1 X{:.3} F{f:.3}", self.cfg.clean_left_x),
            format!(
                "G1 X{:.3} Y{:.3} F{f:.3}",
                self.cfg.clean_circle_left_x, self.cfg.clean_y
            ),
            format!("G2 I4 J0 P1 F{cf:.3}"),
            format!(
                "G1 X{:.3} Y{:.3} F{f:.3}",
                self.cfg.clean_circle_right_x, self.cfg.clean_y
            ),
            format!("G3 I-4 J0 P1 F{cf:.3}"),
        ];
        for _ in 0..self.cfg.clean_brush_strokes {
            lines.push(format!(
                "G1 X{:.3} Y{:.3} F{f:.3}",
                self.cfg.clean_brush_left_x, self.cfg.clean_y
            ));
            lines.push(format!(
                "G1 X{:.3} Y{:.3} F{f:.3}",
                self.cfg.clean_brush_right_x, self.cfg.clean_y
            ));
        }
        for _ in 0..3 {
            lines.push(format!(
                "G1 X{:.3} Y{:.3} F{f:.3}",
                self.cfg.clean_right_x, self.cfg.clean_y
            ));
            lines.push(format!(
                "G1 X{:.3} Y{:.3} F{f:.3}",
                self.cfg.purge_x, self.cfg.purge_y
            ));
        }
        if final_park {
            lines.push(format!("G1 X{:.3} F{f:.3}", self.cfg.clean_right_x));
            lines.push(format!("G1 Y{:.3} F{f:.3}", self.cfg.purge_safe_y));
            lines.push(format!("G1 X{:.3} F{f:.3}", self.cfg.purge_return_x));
        }
        lines.push("M400".to_string());
        lines.join("\n")
    }

    pub fn cmd_nozzle_wipe(
        &self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let pos = self.require_safe_motion(host, gcmd, "NOZZLE_WIPE")?;
        let park = gcmd.get_i64("PARK", Some(1))?.unwrap_or(1) != 0;
        let tol = self.cfg.purge_position_tolerance;
        let f = self.cfg.purge_speed * 60.0;
        let entry = if (pos[0] - self.cfg.purge_x).abs() <= tol
            && (pos[1] - self.cfg.purge_y).abs() <= tol
        {
            "G90\nM400".to_string()
        } else {
            format!(
                "G90\nG1 Y{:.3} F{f:.3}\nG1 X{:.3} F{f:.3}\nG1 Y{:.3} F{f:.3}\nG1 X{:.3} Y{:.3} F{f:.3}\nG1 X{:.3} Y{:.3} F{f:.3}\nM400",
                self.cfg.purge_safe_y,
                self.cfg.purge_entry_x,
                self.cfg.purge_y,
                self.cfg.purge_gate_x,
                self.cfg.purge_y,
                self.cfg.purge_x,
                self.cfg.purge_y,
            )
        };
        let prior_accel = host.toolhead_state().max_accel;
        host.run_gcode("SAVE_GCODE_STATE NAME=NOZZLE_WIPE")?;
        let res = (|| -> Result<(), String> {
            host.run_gcode(&format!(
                "SET_VELOCITY_LIMIT ACCEL={:.3}",
                self.cfg.clean_accel
            ))?;
            host.run_gcode(&entry)?;
            host.run_gcode(&self.purge_wipe_script(park))
        })();
        let _ = host.run_gcode(&format!("SET_VELOCITY_LIMIT ACCEL={prior_accel:.3}"));
        let _ = host.run_gcode("RESTORE_GCODE_STATE NAME=NOZZLE_WIPE");
        res.map_err(|e| format!("K2 nozzle wipe failed: {e}"))?;
        if park {
            host.respond_info(&format!(
                "K2 nozzle wipe complete; parked at X{:.3} Y{:.3}",
                self.cfg.purge_return_x, self.cfg.purge_safe_y
            ));
        } else {
            host.respond_info("K2 nozzle wipe complete; left at the chute");
        }
        Ok(())
    }

    pub fn cmd_cfs_cutter_position(
        &self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let pos = self.require_safe_motion(host, gcmd, "CFS_CUTTER_POSITION")?;
        self.require_position(
            pos,
            self.cfg.purge_return_x,
            self.cfg.purge_safe_y,
            "CFS cutter position",
        )?;
        let f = self.cfg.cutter_speed * 60.0;
        host.run_gcode(&format!(
            "G90\nG1 Y{:.3} F{f:.3}\nG1 X{:.3} F{f:.3}\nM400",
            self.cfg.cutter_y, self.cfg.cutter_x
        ))?;
        host.respond_info(&format!(
            "CFS cutter staging position reached: X{:.3} Y{:.3} (movement only; cutter not actuated)",
            self.cfg.cutter_x, self.cfg.cutter_y
        ));
        Ok(())
    }

    pub fn cmd_cfs_cutter_return(
        &self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let pos = self.require_safe_motion(host, gcmd, "CFS_CUTTER_RETURN")?;
        self.require_position(
            pos,
            self.cfg.cutter_x,
            self.cfg.cutter_y,
            "CFS cutter return",
        )?;
        let f = self.cfg.cutter_speed * 60.0;
        host.run_gcode(&format!(
            "G90\nG1 Y{:.3} F{f:.3}\nG1 X{:.3} F{f:.3}\nM400",
            self.cfg.purge_safe_y, self.cfg.purge_return_x
        ))?;
        host.respond_info(&format!(
            "CFS cutter return reached: X{:.3} Y{:.3}",
            self.cfg.purge_return_x, self.cfg.purge_safe_y
        ));
        Ok(())
    }

    pub fn cmd_cfs_cutter_sensor(&mut self, host: &mut dyn HostAdapter) {
        let st = match self.current_cutter_returned(host) {
            None => "unknown",
            Some(true) => "1",
            Some(false) => "0",
        };
        host.respond_info(&format!(
            "CFS cutter sensor {} logical={st}",
            self.cfg.cutter_switch_pin
        ));
    }

    pub fn cmd_cfs_cutter_calibrate(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let method = gcmd
            .get_str("METHOD")
            .unwrap_or("SENSOR")
            .trim()
            .to_ascii_uppercase();
        match method.as_str() {
            "SENSOR" => self.cutter_calibrate_sensor(host, gcmd),
            "STALL" => self.cutter_calibrate_stall(host, bus, transport, gcmd),
            _ => Err("METHOD must be SENSOR or STALL".to_string()),
        }
    }

    fn cutter_calibrate_sensor(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let start = gcmd
            .get_f64("START", Some(self.cfg.cutter_cal_start_x))?
            .unwrap();
        let stop = gcmd
            .get_f64("STOP", Some(self.cfg.cutter_cal_min_x))?
            .unwrap();
        let step = gcmd.get_f64("STEP", Some(0.05))?.unwrap();
        let speed = gcmd.get_f64("SPEED", Some(5.0))?.unwrap();
        if start > 0.0
            || stop < -11.0
            || stop >= start
            || !(0.01..=0.5).contains(&step)
            || !(speed > 0.0 && speed <= 20.0)
        {
            return Err(
                "CFS_CUTTER_CALIBRATE: invalid START/STOP/STEP/SPEED (START<=0, -11<=STOP<START, STEP 0.01..0.5, SPEED (0, 20])"
                    .to_string(),
            );
        }
        self.require_idle(host)?;
        self.require_safe_motion(host, gcmd, "CFS_CUTTER_CALIBRATE")?;
        let force = gcmd.get_i64("FORCE", Some(0))?.unwrap_or(0) == 1;
        if host.nozzle_filament_detected() == Some(true) && !force {
            return Err(
                "Filament is at the nozzle: the calibration push would cut it. Unload first (or FORCE=1)"
                    .to_string(),
            );
        }
        if self.current_cutter_returned(host) != Some(true) {
            return Err("The cutter is not in its returned state".to_string());
        }
        let push_rate = speed * 60.0;
        let travel_rate = self.cfg.cutter_speed * 60.0;

        host.run_gcode("SAVE_GCODE_STATE NAME=K2_CUT_CAL")?;
        let mut trip = None;
        let cal_res = (|| -> Result<(), String> {
            host.run_gcode(&format!(
                "G90\nG1 Y{:.3} F{travel_rate:.3}\nG1 X{:.3} F{travel_rate:.3}\nG1 X{start:.3} F{push_rate:.3}\nM400",
                self.cfg.cutter_y, self.cfg.cutter_x
            ))?;
            host.pause(0.2);
            if self.current_cutter_returned(host) != Some(true) {
                return Err(format!(
                    "Knife sensor already tripped at X{start:.2}; use a START nearer 0"
                ));
            }
            let mut x = start;
            while x - step >= stop - 1e-6 {
                x -= step;
                host.run_gcode(&format!("G1 X{x:.3} F{push_rate:.3}\nM400"))?;
                host.pause(0.08);
                if self.current_cutter_returned(host) == Some(false) {
                    trip = Some(x);
                    break;
                }
            }
            Ok(())
        })();
        let _ = host.run_gcode(&format!(
            "G1 X{:.3} F{push_rate:.3}\nG1 X{:.3} F{travel_rate:.3}\nM400",
            self.cfg.cutter_release_x, self.cfg.cutter_x
        ));
        let _ = host.run_gcode("RESTORE_GCODE_STATE NAME=K2_CUT_CAL");
        cal_res?;
        host.pause(0.2);
        let returned = self.current_cutter_returned(host) == Some(true);
        self.status.insert(
            "cutter_cal_x".into(),
            trip.map(|v| json!(round2(v))).unwrap_or(Value::Null),
        );
        let Some(trip_x) = trip else {
            return Err(format!(
                "Knife sensor never tripped between X{start:.2} and X{stop:.2}. If your toolhead's knife sensor never changes (e.g. a Phaetus DXC2), use CFS_CUTTER_CALIBRATE METHOD=STALL CONFIRM=1, which finds the cutter with the motors"
            ));
        };
        let in_range = (self.cfg.cutter_cal_min_x..=self.cfg.cutter_cal_max_x).contains(&trip_x);
        host.respond_info(&format!(
            "CFS cutter: knife sensor trips at X{trip_x:.2} (stock valid range {:.1} to {:.1}: {}). Current cut position X{:.2} is {:.2}mm past it. Knife {} after release.",
            self.cfg.cutter_cal_max_x,
            self.cfg.cutter_cal_min_x,
            if in_range { "OK" } else { "OUT OF RANGE" },
            self.cfg.cutter_cut_x,
            trip_x - self.cfg.cutter_cut_x,
            if returned { "returned" } else { "DID NOT RETURN" }
        ));
        Ok(())
    }

    fn cutter_calibrate_stall(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        if gcmd.get_i64("CONFIRM", Some(0))?.unwrap_or(0) != 1 {
            return Err("CFS_CUTTER_CALIBRATE METHOD=STALL requires CONFIRM=1".to_string());
        }
        let start = gcmd
            .get_f64("START", Some(self.cfg.cutter_cal_start_x))?
            .unwrap();
        let stop = gcmd.get_f64("STOP", Some(-11.0))?.unwrap();
        let step = gcmd.get_f64("STEP", Some(0.1))?.unwrap();
        if start > 0.0 || stop < -11.0 || stop >= start || !(0.05..=0.5).contains(&step) {
            return Err(
                "CFS_CUTTER_CALIBRATE METHOD=STALL: invalid START/STOP/STEP (START<=0, -11<=STOP<START, STEP 0.05..0.5)"
                    .to_string(),
            );
        }
        self.require_idle(host)?;
        self.require_safe_motion(host, gcmd, "CFS_CUTTER_CALIBRATE")?;
        if host.nozzle_filament_detected() == Some(true) {
            return Err(
                "Filament is at the nozzle: the rams would cut it. Unload first".to_string(),
            );
        }
        let prior_accel = host.toolhead_state().max_accel;
        let travel = self.cfg.cutter_speed * 60.0;
        let stage = format!(
            "G90\nG1 Y{:.3} F{travel:.3}\nG1 X{:.3} F{travel:.3}\nM400",
            self.cfg.cutter_y, self.cfg.cutter_x
        );

        let cur_kp = bus.read_sys_param(transport, "x", 0x46, Some(ParamType::Float), 0.2)?;
        let prior_x_kp = cur_kp.filter(|&v| (v - 300.0).abs() > 1e-3);

        for m in ["x", "y"] {
            bus.clear_faults(transport, m, None)?;
        }
        host.run_gcode("SAVE_GCODE_STATE NAME=K2_CUT_STALL")?;

        /// RAII guard restoring motor `x` `Kp` (`0x46`) on every exit, error, or unwind path.
        struct CutterStallKpGuard<'a> {
            bus: &'a mut K2MotorBus,
            transport: &'a mut dyn MotorBusTransport,
            restore_kp: Option<f64>,
        }
        impl Drop for CutterStallKpGuard<'_> {
            fn drop(&mut self) {
                if let Some(prev_kp) = self.restore_kp.take() {
                    let _ = self.bus.set_sys_param(
                        self.transport,
                        "x",
                        0x46,
                        prev_kp,
                        Some(ParamType::Float),
                        0.2,
                    );
                }
            }
        }

        let mut hits: Vec<f64> = Vec::new();
        let mut previous = false;
        let mut x = start;
        let ram_res = {
            let kp_guard = CutterStallKpGuard {
                bus,
                transport,
                restore_kp: prior_x_kp,
            };
            (|| -> Result<(), String> {
                if kp_guard.restore_kp.is_some() {
                    let res = kp_guard.bus.set_sys_param(
                        kp_guard.transport,
                        "x",
                        0x46,
                        300.0,
                        Some(ParamType::Float),
                        0.2,
                    )?;
                    if !res.ok {
                        return Err(
                            "CFS_CUTTER_CALIBRATE: failed setting motor X Kp to 300".into()
                        );
                    }
                }
                host.run_gcode(&stage)?;
                if Self::xy_hit(kp_guard.bus, kp_guard.transport)? {
                    return Err(
                        "The X or Y motor reports a stall before any ram; clear the cutter area and home X"
                            .to_string(),
                    );
                }
                while x >= stop - 1e-6 {
                    host.respond_info(&format!("Cutter calibration: ram to X{x:.2}"));
                    host.run_gcode(&format!(
                        "SET_VELOCITY_LIMIT ACCEL={:.3}\nG1 X{x:.3} Y{:.3} F{:.3}\nM400\nG1 X{:.3} F{travel:.3}\nM400\nSET_VELOCITY_LIMIT ACCEL={prior_accel:.3}",
                        self.cfg.cutter_ram_accel,
                        self.cfg.cutter_y,
                        self.cfg.cutter_ram_speed * 60.0,
                        self.cfg.cutter_x
                    ))?;
                    let now_hit = Self::xy_hit(kp_guard.bus, kp_guard.transport)?;
                    if now_hit {
                        hits.push(x);
                        host.run_gcode(&format!("G28 X\n{stage}"))?;
                        if kp_guard.restore_kp.is_some() {
                            let res = kp_guard.bus.set_sys_param(
                                kp_guard.transport,
                                "x",
                                0x46,
                                300.0,
                                Some(ParamType::Float),
                                0.2,
                            )?;
                            if !res.ok {
                                return Err(
                                    "CFS_CUTTER_CALIBRATE: failed re-stiffening motor X Kp to 300"
                                        .into(),
                                );
                            }
                        }
                        for m in ["x", "y"] {
                            kp_guard.bus.clear_faults(kp_guard.transport, m, None)?;
                        }
                        if previous {
                            break;
                        }
                    }
                    previous = now_hit;
                    x = ((x - step) * 10_000.0).round() / 10_000.0;
                }
                Ok(())
            })()
        };

        let _ = host.run_gcode(&format!(
            "SET_VELOCITY_LIMIT ACCEL={prior_accel:.3}\nRESTORE_GCODE_STATE NAME=K2_CUT_STALL"
        ));
        ram_res?;

        let consecutive = hits.len() >= 2
            && (hits[hits.len() - 1]
                - (((hits[hits.len() - 2] - step) * 10_000.0).round() / 10_000.0))
                .abs()
                < 1e-6;
        if !consecutive {
            self.status.insert("cutter_cal_x".into(), Value::Null);
            let hits_desc = if hits.is_empty() {
                "none".to_string()
            } else {
                hits.iter()
                    .map(|h| format!("{h:.2}"))
                    .collect::<Vec<_>>()
                    .join(", ")
            };
            return Err(format!(
                "No two rams in a row hit the cutter end stop between X{start:.2} and X{stop:.2} (hits: {hits_desc}). The cut position is unchanged."
            ));
        }
        let h_prev = hits[hits.len() - 2];
        let h_last = hits[hits.len() - 1];
        let result = round2(h_last + self.cfg.cutter_stall_offset);
        self.status.insert("cutter_cal_x".into(), json!(result));
        host.respond_info(&format!(
            "CFS cutter (motor stall): end stop hit at X{h_prev:.2} and X{h_last:.2}; cut position X{result:.2} ({:.1} mm short of it). Current cut position X{:.2}. To use it, in printer-overrides.cfg:\n[k2_cfs]\ncutter_cut_x: {result:.2}",
            self.cfg.cutter_stall_offset, self.cfg.cutter_cut_x
        ));
        Ok(())
    }

    fn xy_hit(
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
    ) -> Result<bool, String> {
        for m in ["x", "y"] {
            let rec = bus.query_protection(transport, m, None)?.ok_or_else(|| {
                format!(
                    "The {} motor did not answer its status query; calibration stopped",
                    m.to_ascii_uppercase()
                )
            })?;
            if rec.detail.stalled || rec.detail.has_error {
                return Ok(true);
            }
        }
        Ok(false)
    }

    pub fn cmd_cfs_unload(&self) -> Result<(), String> {
        Err(
            "Standalone CFS_UNLOAD is disabled: Creality requires CUT before RETRUDE. Use CFS_CUT_UNLOAD."
                .to_string(),
        )
    }

    fn flex_filament_path(
        &mut self,
        host: &mut dyn HostAdapter,
        message: &str,
    ) -> Result<bool, String> {
        let th = host.toolhead_state();
        let tol = self.cfg.purge_position_tolerance;
        if (th.position[0] - self.cfg.purge_x).abs() > tol
            || (th.position[1] - self.cfg.purge_y).abs() > tol
        {
            return Ok(false);
        }
        host.respond_info(message);
        let rate = self.cfg.purge_speed * 60.0;
        let origin_z = th.position[2] - th.gcode_position[2];
        let z_lift_raw = (th.position[2] + self.cfg.stall_retry_z_lift).min(th.axis_maximum[2]);
        let z_lift = z_lift_raw - origin_z + 0.001;
        let z_back = th.position[2] - origin_z + 0.001;
        let mut lines = vec![
            "G90".to_string(),
            format!("G1 Z{z_lift:.3} F600"),
            format!("G1 Y{:.3} F{rate:.3}", self.cfg.purge_safe_y),
        ];
        for mv in &self.cfg.stall_retry_moves {
            let mut coords = Vec::new();
            if let Some(x) = mv.x {
                coords.push(format!("X{x:.3}"));
            }
            if let Some(y) = mv.y {
                coords.push(format!("Y{y:.3}"));
            }
            lines.push(format!("G1 {} F{rate:.3}", coords.join(" ")));
        }
        lines.extend([
            format!("G1 Y{:.3} F{rate:.3}", self.cfg.purge_safe_y),
            format!("G1 X{:.3} F{rate:.3}", self.cfg.purge_entry_x),
            format!("G1 Y{:.3} F{rate:.3}", self.cfg.purge_y),
            format!(
                "G1 X{:.3} Y{:.3} F{rate:.3}",
                self.cfg.purge_gate_x, self.cfg.purge_y
            ),
            format!(
                "G1 X{:.3} Y{:.3} F{rate:.3}",
                self.cfg.purge_x, self.cfg.purge_y
            ),
            format!("G1 Z{z_back:.3} F600"),
            "M400".to_string(),
        ]);
        host.run_gcode(&format!(
            "SET_VELOCITY_LIMIT ACCEL={:.3}",
            self.cfg.clean_accel
        ))?;
        let move_res = host.run_gcode(&lines.join("\n"));
        let _ = host.run_gcode(&format!("SET_VELOCITY_LIMIT ACCEL={:.3}", th.max_accel));
        move_res?;
        let count = self
            .status
            .get("stall_retry_motions")
            .and_then(Value::as_u64)
            .unwrap_or(0)
            + 1;
        self.status
            .insert("stall_retry_motions".into(), json!(count));
        Ok(true)
    }

    fn unload_after_cut(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        slot: &str,
        mask: u8,
    ) -> Result<(), String> {
        // Re-verify post-cut state before touching RETRUDE (`k2_cfs.py:2177-2200`).
        self.require_actuation()?;
        self.require_idle(host)?;
        let slot_idx = cfs_slot_index(slot)?;
        let fil = self.run_query(bus, transport, CfsQueryKind::FilamentSensor)?;
        let slot_loaded = fil
            .get("slots_loaded")
            .and_then(Value::as_array)
            .and_then(|a| a.get(slot_idx))
            .and_then(Value::as_bool)
            .unwrap_or(false);
        if !slot_loaded {
            return Err(format!("CFS slot {slot} does not report filament"));
        }
        let m = self.measuring(host, bus, transport)?;
        let pmask = self.path_mask(host, bus, transport, &m);
        if pmask != mask {
            return Err(format!(
                "CFS_UNLOAD slot {slot} requires active mask 0x{mask:02x} (reported 0x{pmask:02x})"
            ));
        }
        if host.nozzle_filament_detected() != Some(true) {
            return Err("CFS unload requires filament at the nozzle sensor".to_string());
        }
        self.require_hot_extruder(host)?;

        let mut finish_sent = false;
        host.run_gcode("SAVE_GCODE_STATE NAME=K2_CFS_UNLOAD")?;
        let res = (|| -> Result<(), String> {
            self.run_actuation(
                host,
                bus,
                transport,
                "SET_BOX_MODE IDLE",
                &[0xFF, 0x04, 0x00, CFS_MODE_IDLE],
                0.2,
            )
            .map_err(|e| e.to_string())?;
            if self.cfg.unload_rewind_pause_ms > 0 {
                host.run_gcode(&format!("G4 P{}", self.cfg.unload_rewind_pause_ms))?;
            }
            for _ in 0..self.cfg.unload_fast_pulls {
                self.run_actuation(
                    host,
                    bus,
                    transport,
                    "RETRUDE START",
                    &[0xFF, 0x11, mask, 0x00],
                    self.cfg.unload_bus_timeout,
                )
                .map_err(|e| e.to_string())?;
                host.run_gcode(&format!(
                    "M83\nG1 E0.010 F60\nG1 E-{:.3} F{:.3}\nM400",
                    self.cfg.unload_pull_length,
                    self.cfg.unload_pull_speed * 60.0
                ))?;
            }
            self.run_actuation(
                host,
                bus,
                transport,
                "RETRUDE START",
                &[0xFF, 0x11, mask, 0x00],
                self.cfg.unload_bus_timeout,
            )
            .map_err(|e| e.to_string())?;
            host.run_gcode(&format!(
                "M83\nG1 E-{:.3} F{:.3}\nM400",
                self.cfg.unload_final_length,
                self.cfg.unload_final_speed * 60.0
            ))?;
            if let Err(err) = self.finish_unload(host, bus, transport, mask) {
                if err.status_code() == Some(CFS_STATUS_UNLOAD_MOTOR_BLOCKED)
                    && self.cfg.stall_retry_motion
                    && self.flex_filament_path(
                        host,
                        "CFS hub motor stalled during the rewind (UNLOAD_MOTOR_BLOCKED); moving the toolhead to free the tube, then retrying",
                    )?
                {
                    self.finish_unload(host, bus, transport, mask)
                        .map_err(|e| e.to_string())?;
                } else {
                    return Err(err.to_string());
                }
            }
            finish_sent = true;
            Ok(())
        })();
        let _ = host.run_gcode("RESTORE_GCODE_STATE NAME=K2_CFS_UNLOAD");
        if let Err(e) = res {
            if !finish_sent {
                let _ = self.finish_unload(host, bus, transport, mask);
            }
            return Err(format!("CFS unload failed: {e}"));
        }

        if !self.wait_nozzle_filament(
            host,
            false,
            self.cfg.unload_sensor_timeout,
            self.cfg.sensor_poll_interval,
        ) && !self.shake_sensor_pin(host)
            && !self.clear_nozzle_stub(host)
        {
            return Err(format!(
                "CFS unload finished but the nozzle sensor still detects filament after {:.1}s",
                self.cfg.unload_sensor_timeout
            ));
        }

        self.status.insert("feed_enabled".into(), json!(false));
        self.status.insert("active_mask".into(), json!(0));
        self.status.insert("active_slots".into(), json!([]));
        self.status.insert("active_slot".into(), Value::Null);
        self.status
            .insert("box_mode_code".into(), json!(CFS_BOX_MODE_IDLE));
        self.status.insert("box_mode".into(), json!("idle"));
        self.status.insert("last_unloaded_slot".into(), json!(slot));
        self.status.insert("feed_slot".into(), Value::Null);
        host.respond_info(&format!(
            "CFS slot {slot} unload complete; nozzle sensor is clear"
        ));
        Ok(())
    }

    fn at_chute(&self, host: &dyn HostAdapter) -> bool {
        let pos = host.toolhead_state().position;
        let tol = self.cfg.purge_position_tolerance;
        (pos[0] - self.cfg.purge_x).abs() <= tol && (pos[1] - self.cfg.purge_y).abs() <= tol
    }

    fn shake_sensor_pin(&self, host: &mut dyn HostAdapter) -> bool {
        if self.cfg.unload_shake_moves == 0 || !self.at_chute(host) {
            return false;
        }
        let far = (self.cfg.purge_x + self.cfg.unload_shake_distance).min(self.cfg.clean_right_x);
        if far <= self.cfg.purge_x {
            return false;
        }
        let f = self.cfg.clean_speed * 60.0;
        let prior_accel = host.toolhead_state().max_accel;
        let mut lines = vec![
            format!("SET_VELOCITY_LIMIT ACCEL={:.3}", self.cfg.clean_accel),
            "G90".to_string(),
        ];
        for _ in 0..self.cfg.unload_shake_moves {
            lines.push(format!("G1 X{far:.3} Y{:.3} F{f:.3}", self.cfg.purge_y));
            lines.push(format!(
                "G1 X{:.3} Y{:.3} F{f:.3}",
                self.cfg.purge_x, self.cfg.purge_y
            ));
        }
        lines.push("M400".to_string());
        let _ = host.run_gcode(&lines.join("\n"));
        let _ = host.run_gcode(&format!("SET_VELOCITY_LIMIT ACCEL={prior_accel:.3}"));
        if self.wait_nozzle_filament(host, false, 1.0, self.cfg.sensor_poll_interval) {
            host.respond_info(
                "CFS unload: the nozzle sensor stayed on with the filament out; shaking the toolhead freed it",
            );
            return true;
        }
        false
    }

    fn clear_nozzle_stub(&self, host: &mut dyn HostAdapter) -> bool {
        if self.cfg.unload_clear_tries == 0
            || !self.at_chute(host)
            || !host.toolhead_state().extruder_can_extrude
        {
            return false;
        }
        let mut pushed = 0.0;
        for _ in 0..self.cfg.unload_clear_tries {
            if host
                .run_gcode(&format!(
                    "M83\nG1 E{:.3} F{:.3}\nM400",
                    self.cfg.unload_clear_length,
                    self.cfg.unload_clear_speed * 60.0
                ))
                .is_err()
            {
                return false;
            }
            pushed += self.cfg.unload_clear_length;
            if self.wait_nozzle_filament(host, false, 1.0, self.cfg.sensor_poll_interval) {
                let _ = host.run_gcode(&format!(
                    "G1 E-{:.3} F{:.3}\nM400",
                    self.cfg.purge_retract_length,
                    self.cfg.purge_retract_speed * 60.0
                ));
                host.respond_info(&format!(
                    "CFS unload: pushed a loose piece of filament out over the chute ({pushed:.0}mm); nozzle sensor now clear"
                ));
                return true;
            }
        }
        false
    }

    pub fn cmd_cfs_cut_unload(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        self.require_cfs(bus)?;
        self.require_actuation()?;
        self.require_idle(host)?;
        if gcmd.get_i64("CONFIRM", Some(0))?.unwrap_or(0) != 1 {
            return Err("CFS_CUT_UNLOAD requires CONFIRM=1".to_string());
        }
        let slot = gcmd.req_str("SLOT")?.trim().to_ascii_uppercase();
        let mask = cfs_slot_mask(&slot)?;
        let slot_idx = cfs_slot_index(&slot)?;
        let pos = self.require_safe_motion(host, gcmd, "CFS_CUT_UNLOAD")?;
        self.require_position(
            pos,
            self.cfg.purge_return_x,
            self.cfg.purge_safe_y,
            "CFS cut/unload",
        )?;

        let fil = self.run_query(bus, transport, CfsQueryKind::FilamentSensor)?;
        let loaded = fil
            .get("slots_loaded")
            .and_then(Value::as_array)
            .and_then(|a| a.get(slot_idx))
            .and_then(Value::as_bool)
            .unwrap_or(false);
        if !loaded {
            return Err(format!("CFS slot {slot} does not report filament"));
        }
        let m = self.measuring(host, bus, transport)?;
        let pmask = self.path_mask(host, bus, transport, &m);
        if pmask != mask {
            return Err(format!(
                "CFS_CUT_UNLOAD slot {slot} requires active mask 0x{mask:02x} (reported 0x{pmask:02x})"
            ));
        }
        if host.nozzle_filament_detected() != Some(true) {
            return Err("CFS cut/unload requires filament at the nozzle sensor".to_string());
        }
        self.require_hot_extruder(host)?;
        if self.current_cutter_returned(host) != Some(true) {
            return Err("CFS cutter is not in its returned state before cutting".to_string());
        }

        let prior_accel = host.toolhead_state().max_accel;
        host.run_gcode("SAVE_GCODE_STATE NAME=K2_CFS_CUT_UNLOAD")?;
        if self.cfg.manage_runout_sensor {
            let _ = host.run_gcode(&format!(
                "SET_FILAMENT_SENSOR SENSOR={} ENABLE=0",
                self.cfg.filament_sensor_name
            ));
        }
        let mut cut_completed = false;
        let res = (|| -> Result<(), String> {
            host.run_gcode(&format!(
                "M83\nG1 E0.010 F60\nG1 E-{:.3} F{:.3}\nM400",
                self.cfg.cutter_retract_length,
                self.cfg.cutter_retract_speed * 60.0
            ))?;
            let travel = self.cfg.cutter_speed * 60.0;
            host.run_gcode(&format!(
                "G90\nG1 Y{:.3} F{travel:.3}\nG1 X{:.3} F{travel:.3}\nM400",
                self.cfg.cutter_y, self.cfg.cutter_x
            ))?;
            if self.current_cutter_returned(host) != Some(true) {
                return Err("cutter did not report returned at staging point".to_string());
            }
            self.cutter_events.clear();
            self.cutter_recording = true;
            host.run_gcode(&format!(
                "SET_VELOCITY_LIMIT ACCEL={:.3}\nG90\nG1 X{:.3} Y{:.3} F{:.3}\nG1 X{:.3} Y{:.3} F{:.3}\nM400",
                self.cfg.cutter_ram_accel,
                self.cfg.cutter_cut_x,
                self.cfg.cutter_y,
                self.cfg.cutter_ram_speed * 60.0,
                self.cfg.cutter_release_x,
                self.cfg.cutter_y,
                self.cfg.cutter_release_speed * 60.0
            ))?;
            host.pause(0.2);
            self.cutter_recording = false;
            let pressed = self.cutter_events.iter().any(|&(_, st)| !st);
            self.status
                .insert("last_cut_sensor_pressed".into(), json!(pressed));
            let key = if pressed {
                "cut_sensor_hits"
            } else {
                "cut_sensor_misses"
            };
            let next_cnt = self
                .status
                .get(key)
                .and_then(Value::as_u64)
                .unwrap_or(0)
                + 1;
            self.status.insert(key.into(), json!(next_cnt));
            if !pressed
                && self
                    .status
                    .get("cut_sensor_hits")
                    .and_then(Value::as_u64)
                    .unwrap_or(0)
                    > 0
            {
                self.count_stat(host, &slot, "cut_misses", None);
            }
            if self.current_cutter_returned(host) != Some(true) {
                return Err("cutter did not return after ram/release".to_string());
            }
            host.run_gcode(&format!(
                "M83\nG1 E-{:.3} F{:.3}\nG1 E{:.3} F{:.3}\nG1 E-{:.3} F{:.3}\nM400",
                self.cfg.cutter_retract_length,
                self.cfg.cutter_retract_speed * 60.0,
                self.cfg.cutter_tip_length,
                self.cfg.cutter_tip_push_speed * 60.0,
                self.cfg.cutter_tip_length,
                self.cfg.cutter_tip_pull_speed * 60.0
            ))?;
            cut_completed = true;
            host.run_gcode(&format!(
                "G90\nG1 Y{:.3} F{travel:.3}\nG1 X{:.3} F{travel:.3}\nG1 Y{:.3} F{travel:.3}\nG1 X{:.3} Y{:.3} F{travel:.3}\nG1 X{:.3} Y{:.3} F{travel:.3}\nM400",
                self.cfg.purge_safe_y,
                self.cfg.purge_entry_x,
                self.cfg.purge_y,
                self.cfg.purge_gate_x,
                self.cfg.purge_y,
                self.cfg.purge_x,
                self.cfg.purge_y
            ))?;
            self.unload_after_cut(host, bus, transport, &slot, mask)
        })();

        let _ = host.run_gcode(&format!("SET_VELOCITY_LIMIT ACCEL={prior_accel:.3}"));
        let _ = host.run_gcode("RESTORE_GCODE_STATE NAME=K2_CFS_CUT_UNLOAD");
        if self.cfg.manage_runout_sensor {
            let _ = host.run_gcode(&format!(
                "SET_FILAMENT_SENSOR SENSOR={} ENABLE=1",
                self.cfg.filament_sensor_name
            ));
        }
        if let Err(e) = res {
            if cut_completed {
                let wipe_cmd = GcodeParams::parse_line("NOZZLE_WIPE CONFIRM=1 PARK=0");
                let _ = self.cmd_nozzle_wipe(host, &wipe_cmd);
            }
            return Err(format!("CFS cut/unload failed: {e}"));
        }
        self.status
            .insert("last_cut_unloaded_slot".into(), json!(slot));
        host.respond_info(&format!("CFS slot {slot} cut and unload complete"));
        Ok(())
    }

    pub fn cmd_cfs_load(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        self.require_cfs(bus)?;
        self.require_actuation()?;
        self.require_idle(host)?;
        if gcmd.get_i64("CONFIRM", Some(0))?.unwrap_or(0) != 1 {
            return Err("CFS_LOAD requires CONFIRM=1".to_string());
        }
        let slot = gcmd.req_str("SLOT")?.trim().to_ascii_uppercase();
        let mask = cfs_slot_mask(&slot)?;
        let slot_idx = cfs_slot_index(&slot)?;

        let pos = self.require_safe_motion(host, gcmd, "CFS_LOAD")?;
        self.require_position(pos, self.cfg.purge_x, self.cfg.purge_y, "CFS load")?;

        let fil = self.run_query(bus, transport, CfsQueryKind::FilamentSensor)?;
        let loaded = fil
            .get("slots_loaded")
            .and_then(Value::as_array)
            .and_then(|a| a.get(slot_idx))
            .and_then(Value::as_bool)
            .unwrap_or(false);
        if !loaded {
            return Err(format!("CFS slot {slot} does not report filament"));
        }
        let m = self.measuring(host, bus, transport)?;
        let old_mask = m
            .get("active_mask")
            .and_then(Value::as_u64)
            .unwrap_or(0) as u8;
        if old_mask != 0 && old_mask != mask {
            return Err(format!(
                "CFS selected mask is 0x{old_mask:02x}; refusing load from slot {slot}"
            ));
        }
        if host.nozzle_filament_detected() != Some(false) {
            return Err("CFS load requires the nozzle filament sensor to be clear".to_string());
        }
        self.require_hot_extruder(host)?;

        let mut saved = false;
        let load_res = (|| -> Result<(), String> {
            self.set_preloading(host, bus, transport, false)?;
            self.clear_hub(host, bus, transport)?;
            self.run_actuation(
                host,
                bus,
                transport,
                "SET_BOX_MODE IDLE",
                &[0xFF, 0x04, 0x00, CFS_MODE_IDLE],
                0.2,
            )
            .map_err(|e| e.to_string())?;
            self.run_actuation(
                host,
                bus,
                transport,
                "TIGHTEN_UP DISABLE",
                &[0xFF, 0x0F, CFS_TENSION_DISABLE],
                0.2,
            )
            .map_err(|e| e.to_string())?;
            host.run_gcode("SAVE_GCODE_STATE NAME=K2_CFS_LOAD")?;
            saved = true;

            self.run_actuation(
                host,
                bus,
                transport,
                "EXTRUDE STAGE 0",
                &[0xFF, 0x10, mask, 0, 0],
                self.cfg.load_bus_timeout,
            )
            .map_err(|e| e.to_string())?;
            self.run_actuation(
                host,
                bus,
                transport,
                "EXTRUDE STAGE 4",
                &[0xFF, 0x10, mask, 4, 0],
                self.cfg.load_bus_timeout,
            )
            .map_err(|e| e.to_string())?;

            let deadline = host.monotonic() + self.cfg.load_timeout;
            let mut err8_retries = 0usize;
            let mut flexed = false;
            loop {
                match self.run_actuation(
                    host,
                    bus,
                    transport,
                    "EXTRUDE STAGE 5",
                    &[0xFF, 0x10, mask, 5, 0],
                    self.cfg.load_stage5_timeout,
                ) {
                    Ok(_) => {}
                    Err(err) => {
                        let has_reply = !self.last_resp.is_empty() || err.status_code().is_some();
                        if has_reply {
                            if self.wait_nozzle_filament(
                                host,
                                true,
                                self.cfg.load_sensor_grace,
                                self.cfg.load_arrival_poll_interval,
                            ) {
                                break;
                            }
                            if err.status_code() == Some(CFS_STATUS_ODOMETER_STALLED)
                                && err8_retries < 2
                            {
                                err8_retries += 1;
                                let mut moved = false;
                                if self.cfg.stall_retry_motion && !flexed {
                                    moved = self.flex_filament_path(
                                        host,
                                        "CFS hub wheel stopped during the load (EXTRUDE_ERR8); moving the toolhead to free the tube, then retrying",
                                    )?;
                                    flexed = moved;
                                }
                                if !moved {
                                    host.respond_info(&format!(
                                        "CFS stage 5 returned EXTRUDE_ERR8; re-sending stage 4 (retry {err8_retries}/2)"
                                    ));
                                }
                                self.run_actuation(
                                    host,
                                    bus,
                                    transport,
                                    "EXTRUDE STAGE 4",
                                    &[0xFF, 0x10, mask, 4, 0],
                                    self.cfg.load_bus_timeout,
                                )
                                .map_err(|e| e.to_string())?;
                                host.pause(self.cfg.load_poll_interval);
                                continue;
                            }
                            return Err(err.to_string());
                        }
                    }
                }
                if host.nozzle_filament_detected() == Some(true) {
                    break;
                }
                let now = host.monotonic();
                if now >= deadline {
                    return Err(format!(
                        "no filament at nozzle sensor after {:.1}s",
                        self.cfg.load_timeout
                    ));
                }
                if self.wait_nozzle_filament(
                    host,
                    true,
                    (deadline - now).min(self.cfg.load_poll_interval),
                    self.cfg.load_arrival_poll_interval,
                ) {
                    break;
                }
            }

            host.run_gcode(&format!(
                "M83\nG1 E{:.3} F{:.3}\nM400",
                self.cfg.load_engage_length,
                self.cfg.load_engage_speed * 60.0
            ))?;
            self.run_actuation(
                host,
                bus,
                transport,
                "EXTRUDE STAGE 6",
                &[0xFF, 0x10, mask, 6, 0],
                self.cfg.load_bus_timeout,
            )
            .map_err(|e| e.to_string())?;
            host.run_gcode(&format!(
                "M83\nG1 E{:.3} F{:.3}\nM400",
                self.cfg.load_extrude_length,
                self.cfg.load_extrude_speed * 60.0
            ))?;
            if let Err(err) = self.run_actuation(
                host,
                bus,
                transport,
                "EXTRUDE STAGE 7",
                &[0xFF, 0x10, mask, 7, self.cfg.load_box_finish_length],
                self.cfg.load_bus_timeout,
            ) {
                if err.status_code() != Some(CFS_STATUS_STAGE7_NO_MOTION)
                    || host.nozzle_filament_detected() != Some(true)
                {
                    return Err(err.to_string());
                }
            }
            let _ = self.run_query(bus, transport, CfsQueryKind::BufferState);
            self.run_actuation(
                host,
                bus,
                transport,
                "SET_BOX_MODE PRINT",
                &[0xFF, 0x04, mask, CFS_MODE_PRINT],
                0.2,
            )
            .map_err(|e| e.to_string())?;
            self.run_actuation(
                host,
                bus,
                transport,
                "TIGHTEN_UP ENABLE",
                &[0xFF, 0x0F, CFS_TENSION_ENABLE],
                0.2,
            )
            .map_err(|e| e.to_string())?;
            Ok(())
        })();

        if saved {
            let _ = host.run_gcode("RESTORE_GCODE_STATE NAME=K2_CFS_LOAD");
        }
        if let Err(e) = load_res {
            self.best_effort_stop(host, bus, transport);
            if host.nozzle_filament_detected() != Some(true) {
                let _ = self.clear_hub(host, bus, transport);
                let _ = self.set_preloading(host, bus, transport, true);
                let _ = self.run_actuation(
                    host,
                    bus,
                    transport,
                    "TIGHTEN_UP ENABLE",
                    &[0xFF, 0x0F, CFS_TENSION_ENABLE],
                    0.2,
                );
            }
            return Err(format!("CFS load failed: {e}"));
        }

        if host.nozzle_filament_detected() != Some(true) {
            self.best_effort_stop(host, bus, transport);
            return Err("CFS load finished but the nozzle sensor is not triggered".to_string());
        }
        let verified = self.measuring(host, bus, transport)?;
        let box_mode = self.run_query(bus, transport, CfsQueryKind::BoxMode)?;
        if verified.get("active_mask").and_then(Value::as_u64) != Some(mask as u64)
            || box_mode.get("box_mode_code").and_then(Value::as_u64)
                != Some(CFS_BOX_MODE_IDLE as u64)
        {
            self.best_effort_stop(host, bus, transport);
            return Err(format!(
                "CFS loaded filament but did not arm steady slot {slot} feed: selection={verified} operation_mode={box_mode}"
            ));
        }

        self.status.insert("feed_enabled".into(), json!(true));
        self.status.insert("active_mask".into(), json!(mask));
        self.status.insert("active_slots".into(), json!([slot]));
        self.status.insert("active_slot".into(), json!(slot));
        self.status.insert(
            "box_mode_code".into(),
            box_mode.get("box_mode_code").cloned().unwrap_or(Value::Null),
        );
        self.status.insert(
            "box_mode".into(),
            box_mode.get("box_mode").cloned().unwrap_or(Value::Null),
        );
        self.status.insert("last_loaded_slot".into(), json!(slot));
        self.status.insert("feed_slot".into(), json!(slot));
        self.sync_busd_monitor(host, bus, transport);
        host.respond_info(&format!(
            "CFS slot {slot} load complete; nozzle sensor is triggered"
        ));
        Ok(())
    }

    pub fn purge_segments(&self, requested_length: f64, clamp: bool) -> (f64, Vec<f64>) {
        let min_len = if clamp {
            self.cfg.purge_minimum_actual_length
        } else {
            0.0
        };
        let actual = requested_length.max(min_len);
        let count = ((actual / self.cfg.purge_chunk_length) - 1e-6)
            .ceil()
            .max(1.0) as usize;
        (actual, vec![actual / count as f64; count])
    }

    /// Compute part-fan duty (`0..=255`) for flushing `slots` matching `k2_cfs.py:_purge_fan` 1:1.
    pub fn purge_fan_for_slots(
        &self,
        host: &dyn HostAdapter,
        slots: &[String],
        slots_store: Option<&HarkCfsSlots>,
    ) -> i64 {
        let (default_fan, materials) = host.purge_fan_config();
        if slots.is_empty() {
            return default_fan.clamp(0, 255);
        }
        let mut min_fan: Option<i64> = None;
        for slot in slots {
            let kind = slots_store
                .and_then(|st| st.slots.get(slot))
                .filter(|r| r.loaded)
                .map(|r| r.material_type.trim().to_ascii_uppercase())
                .unwrap_or_default();
            let mut fan = default_fan;
            for (key, &val) in &materials {
                let prefix = key.trim().to_ascii_uppercase();
                if !prefix.is_empty() && kind.starts_with(&prefix) {
                    fan = val;
                }
            }
            min_fan = Some(match min_fan {
                Some(cur) => cur.min(fan),
                None => fan,
            });
        }
        min_fan.unwrap_or(default_fan).clamp(0, 255)
    }

    pub fn cmd_cfs_purge(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        self.cmd_cfs_purge_with_slots(host, bus, transport, None, gcmd)
    }

    pub fn cmd_cfs_purge_with_slots(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        slots_store: Option<&HarkCfsSlots>,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        self.require_cfs(bus)?;
        self.require_actuation()?;
        self.require_idle(host)?;
        if gcmd.get_i64("CONFIRM", Some(0))?.unwrap_or(0) != 1 {
            return Err("CFS_PURGE requires CONFIRM=1".to_string());
        }
        let pos = self.require_safe_motion(host, gcmd, "CFS_PURGE")?;
        self.require_position(pos, self.cfg.purge_x, self.cfg.purge_y, "CFS purge")?;
        if host.nozzle_filament_detected() != Some(true) {
            return Err("CFS purge requires filament at the nozzle sensor".to_string());
        }
        self.require_hot_extruder(host)?;

        let m = self.measuring(host, bus, transport)?;
        let mask = self.path_mask(host, bus, transport, &m);
        let Some(active_slot_str) = cfs_mask_to_slot(mask) else {
            return Err(format!(
                "CFS purge requires exactly one active slot (reported mask 0x{mask:02x})"
            ));
        };
        let box_mode = self.run_query(bus, transport, CfsQueryKind::BoxMode)?;
        if box_mode.get("box_mode_code").and_then(Value::as_u64) != Some(CFS_BOX_MODE_IDLE as u64)
        {
            return Err(format!(
                "CFS purge requires an idle operation engine (reported {:?})",
                box_mode.get("box_mode")
            ));
        }

        let short = gcmd.get_i64("SHORT", Some(0))?.unwrap_or(0) != 0;
        let change = gcmd.get_i64("CHANGE", Some(0))?.unwrap_or(0) != 0;
        let length = gcmd
            .get_f64("LENGTH", Some(self.cfg.purge_extrude_length))?
            .unwrap();
        let min_allowed = if short { 30.0 } else { 140.0 };
        if !(min_allowed..=360.0).contains(&length) {
            return Err(format!(
                "CFS_PURGE: LENGTH {length} out of range {min_allowed}..360"
            ));
        }
        let speed = gcmd
            .get_f64("SPEED", Some(self.cfg.purge_extrude_speed))?
            .unwrap();
        if speed <= 0.0 || speed > 9.58 {
            return Err(format!("CFS_PURGE: SPEED {speed} out of range (0, 9.58]"));
        }
        let (actual_length, segments) = self.purge_segments(length, !short);
        let mut fan_slots = vec![active_slot_str.to_string()];
        if change {
            if let Some(prev) = self
                .status
                .get("last_unloaded_slot")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
            {
                fan_slots.push(prev.to_string());
            }
        }
        let flush_fan = self.purge_fan_for_slots(host, &fan_slots, slots_store);
        let rate = speed * 60.0;
        let retract = self.cfg.purge_retract_length;
        let mut scripts = Vec::new();
        for (idx, &chunk) in segments.iter().enumerate() {
            let is_final = idx + 1 == segments.len();
            let mut lines = vec!["M83".to_string(), format!("M106 S{flush_fan}")];
            if change && idx == 0 && chunk > 36.0 {
                let rest = chunk - 36.0;
                lines.push(format!("G1 E36.000 F{rate:.3}"));
                for _ in 0..4 {
                    lines.push(format!("G1 E{:.3} F60", rest * 0.02));
                    lines.push(format!("G1 E{:.3} F{rate:.3}", rest * 0.23));
                }
            } else {
                let pre = if idx > 0 { retract } else { 0.0 };
                for pulse in 0..5 {
                    let extra = if pulse == 0 { pre } else { 0.0 };
                    lines.push(format!("G1 E{:.3} F{rate:.3}", chunk * 0.18 + extra));
                    lines.push(format!("G1 E{:.3} F60", chunk * 0.02));
                }
            }
            lines.push("M400".to_string());
            if self.cfg.purge_cool_time > 0.0 {
                lines.push(format!(
                    "M106 S{}",
                    (self.cfg.purge_cool_fan * 255.0).round() as i64
                ));
                lines.push(format!(
                    "G4 P{}",
                    (self.cfg.purge_cool_time * 1000.0).round() as i64
                ));
                lines.push(format!("M106 S{flush_fan}"));
            }
            if retract > 0.0 {
                lines.push(format!(
                    "G1 E-{retract:.3} F{:.3}",
                    self.cfg.purge_retract_speed * 60.0
                ));
            }
            scripts.push(lines.join("\n"));
            scripts.push(self.purge_wipe_script(is_final));
        }

        let prior_accel = host.toolhead_state().max_accel;
        let fans_before = self.capture_fan_speeds(host);
        host.run_gcode("SAVE_GCODE_STATE NAME=K2_CFS_PURGE")?;
        let res = (|| -> Result<(), String> {
            host.run_gcode(&format!(
                "SET_VELOCITY_LIMIT ACCEL={:.3}",
                self.cfg.clean_accel
            ))?;
            for sc in &scripts {
                host.run_gcode(sc)?;
            }
            Ok(())
        })();
        self.restore_fan_speeds(host, &fans_before);
        let _ = host.run_gcode(&format!("SET_VELOCITY_LIMIT ACCEL={prior_accel:.3}"));
        let _ = host.run_gcode("RESTORE_GCODE_STATE NAME=K2_CFS_PURGE");
        res.map_err(|e| format!("CFS purge failed: {e}"))?;

        if host.nozzle_filament_detected() != Some(true) {
            return Err("CFS purge finished but the nozzle sensor is clear".to_string());
        }
        let verified = self.measuring(host, bus, transport)?;
        let bm = self.run_query(bus, transport, CfsQueryKind::BoxMode)?;
        if self.path_mask(host, bus, transport, &verified) != mask
            || bm.get("box_mode_code").and_then(Value::as_u64) != Some(CFS_BOX_MODE_IDLE as u64)
        {
            return Err(format!(
                "CFS purge changed selection or left an operation active: selection={verified} operation_mode={bm}"
            ));
        }
        self.status
            .insert("last_purge_requested_length".into(), json!(length));
        self.status
            .insert("last_purge_length".into(), json!(actual_length));
        self.status.insert("last_purge_speed".into(), json!(speed));
        host.respond_info(&format!(
            "CFS purge complete: requested {length:.3}mm, stock-clamped {actual_length:.3}mm at {speed:.3}mm/s"
        ));
        Ok(())
    }

    fn capture_fan_speeds(&self, host: &dyn HostAdapter) -> Vec<(String, f64)> {
        let mut out = Vec::new();
        for name in &self.cfg.purge_fans {
            if let Some(f) = host.fan_state(name) {
                out.push((name.clone(), f.speed));
            }
        }
        out
    }

    fn restore_fan_speeds(&self, host: &mut dyn HostAdapter, speeds: &[(String, f64)]) {
        let mut lines = Vec::new();
        for (name, spd) in speeds {
            if name == "fan" {
                lines.push(format!("M106 S{}", (spd * 255.0).round() as i64));
            } else {
                let short = name.split_whitespace().last().unwrap_or(name.as_str());
                lines.push(format!("SET_FAN_SPEED FAN={short} SPEED={spd:.3}"));
            }
        }
        if !lines.is_empty() {
            let _ = host.run_gcode(&lines.join("\n"));
        }
    }

    fn load_with_retries(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let slot = gcmd.req_str("SLOT")?.trim().to_ascii_uppercase();
        let attempts = 1 + self.cfg.load_retries;
        for attempt in 1..=attempts {
            match self.cmd_cfs_load(host, bus, transport, gcmd) {
                Ok(()) => {
                    self.count_stat(host, &slot, "loads", Some(true));
                    if attempt > 1 {
                        self.count_stat(host, &slot, "retried_loads", None);
                    }
                    return Ok(());
                }
                Err(e) => {
                    self.count_stat(host, &slot, "load_failures", Some(false));
                    if attempt == attempts || host.nozzle_filament_detected() == Some(true) {
                        return Err(e);
                    }
                    let clean = e.trim_start_matches("CFS load failed: ");
                    let short_err: String = clean.chars().take(120).collect();
                    host.respond_info(&format!(
                        "CFS slot {slot} did not load ({short_err}); trying again ({attempt}/{})",
                        attempts - 1
                    ));
                    host.pause(2.0);
                }
            }
        }
        Ok(())
    }

    pub fn cmd_cfs_slot_stats(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        if let Some(reset) = gcmd.get_str("RESET") {
            let up = reset.trim().to_ascii_uppercase();
            let targets: Vec<&str> = if up == "ALL" {
                CFS_SLOT_LETTERS.to_vec()
            } else {
                CFS_SLOT_LETTERS
                    .iter()
                    .copied()
                    .filter(|&s| up.contains(s))
                    .collect()
            };
            for s in &targets {
                self.slot_stats
                    .insert((*s).to_string(), CfsSlotStatsRecord::default());
            }
            self.status
                .insert("slot_stats".into(), Self::stats_summary_of(&self.slot_stats));
            self.save_stats();
            host.respond_info(&format!("CFS slot counts reset: {up}"));
            return Ok(());
        }
        let mut lines = vec![format!(
            "CFS slot counts (recent = last {} load attempts):",
            Self::RECENT_LOADS
        )];
        for &s in &CFS_SLOT_LETTERS {
            let rec = self.slot_stats.get(s).cloned().unwrap_or_default();
            let recent_fail = rec.recent.iter().filter(|&&ok| !ok).count();
            lines.push(format!(
                "{s}: {} loads, {} failed attempts ({recent_fail} of the last {}), {} loaded on a retry, {} changes paused, {} clogs, {} runouts, {} cut misses",
                rec.loads,
                rec.load_failures,
                rec.recent.len(),
                rec.retried_loads,
                rec.changes_paused,
                rec.clogs,
                rec.runouts,
                rec.cut_misses
            ));
        }
        host.respond_info(&lines.join("\n"));
        Ok(())
    }

    fn raise_to_gate(&self, host: &mut dyn HostAdapter) -> Result<(), String> {
        let th = host.toolhead_state();
        let short = self.cfg.purge_min_z - th.position[2];
        if short <= 0.0 {
            return Ok(());
        }
        let target_z = th.gcode_position[2] + short + 0.001;
        host.run_gcode(&format!("G90\nG1 Z{target_z:.3} F600\nM400"))
    }

    fn gcode_z_for_raw(&self, host: &dyn HostAdapter, raw_z: f64) -> f64 {
        let th = host.toolhead_state();
        let origin_z = th.position[2] - th.gcode_position[2];
        let clamped_raw = if th.axis_maximum[2].is_finite() && th.axis_maximum[2] > 0.0 {
            (raw_z + 0.001).min(th.axis_maximum[2])
        } else {
            raw_z + 0.001
        };
        clamped_raw - origin_z
    }

    fn move_to_cut_start(&self, host: &mut dyn HostAdapter) -> Result<(), String> {
        let f = self.cfg.purge_speed * 60.0;
        host.run_gcode(&format!(
            "G90\nG1 Y{:.3} F{f:.3}\nG1 X{:.3} F{f:.3}\nM400",
            self.cfg.purge_safe_y, self.cfg.purge_return_x
        ))
    }

    fn flush_matrix_for_current_file(&mut self, host: &dyn HostAdapter) -> Option<FlushMetadata> {
        let path = host.print_state().sdcard_file_path?;
        let st = fs::metadata(&path).ok()?;
        let size = st.len();
        let mtime_ns = st
            .modified()
            .ok()
            .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let key = (path.clone(), mtime_ns, size);
        if self.flush_cache.as_ref().map(|(k, _)| k) != Some(&key) {
            let meta = read_flush_metadata(&path, 1024 * 1024).ok()?;
            self.flush_cache = Some((key, meta));
        }
        self.flush_cache.as_ref().map(|(_, m)| m.clone())
    }

    pub fn compute_file_purge(
        &self,
        meta: &FlushMetadata,
        old_slot: &str,
        new_slot: &str,
        old_tool: Option<usize>,
        tool: Option<usize>,
        filament_diameter: f64,
        slots_store: Option<&HarkCfsSlots>,
    ) -> (Option<f64>, Option<f64>) {
        let Some(matrix) = meta.matrix.as_ref() else {
            return (None, None);
        };
        let (src, dst) = match (old_tool, tool) {
            (Some(o), Some(n)) => (o, n),
            _ => (
                cfs_slot_index(old_slot).unwrap_or(0),
                cfs_slot_index(new_slot).unwrap_or(0),
            ),
        };
        if src >= matrix.len() || dst >= matrix[src].len() {
            return (None, None);
        }
        let radius = if filament_diameter > 0.0 {
            filament_diameter * 0.5
        } else {
            0.875
        };
        let area = PI * radius * radius;
        let mult = if meta.by_object {
            meta.multiplier.max(1.0)
        } else {
            meta.multiplier
        };
        let volume = matrix[src][dst] * mult;
        let length = volume / area;
        let (old_type, new_type) = match slots_store {
            Some(st) => (
                st.slots
                    .get(old_slot)
                    .map(|r| r.material_type.to_ascii_uppercase())
                    .unwrap_or_default(),
                st.slots
                    .get(new_slot)
                    .map(|r| r.material_type.to_ascii_uppercase())
                    .unwrap_or_default(),
            ),
            None => (String::new(), String::new()),
        };
        if !old_type.is_empty() && old_type == new_type && !meta.by_object {
            (Some(length.clamp(30.0, 360.0)), None)
        } else {
            let full = length
                .max(self.cfg.purge_extrude_length)
                .max(140.0)
                .min(360.0);
            (None, Some(full))
        }
    }

    pub fn cmd_cfs_print_start(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        slots_store: Option<&HarkCfsSlots>,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        self.require_cfs(bus)?;
        let st = host.print_state().state;
        if st != "printing" {
            return Err(format!(
                "CFS_PRINT_START is only available during START_PRINT (state is {st})"
            ));
        }
        self.pending_change = None;
        self.status.insert("change_pending".into(), Value::Null);
        self.load_and_purge(host, bus, transport, slots_store, gcmd, "CFS_PRINT_START")
    }

    pub fn cmd_cfs_change_slot(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        slots_store: Option<&HarkCfsSlots>,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        self.require_cfs(bus)?;
        self.require_idle(host)?;
        self.load_and_purge(host, bus, transport, slots_store, gcmd, "CFS_CHANGE_SLOT")
    }

    fn load_and_purge(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        slots_store: Option<&HarkCfsSlots>,
        gcmd: &GcodeParams,
        command: &str,
    ) -> Result<(), String> {
        self.require_actuation()?;
        if gcmd.get_i64("CONFIRM", Some(0))?.unwrap_or(0) != 1 {
            return Err(format!("{command} requires CONFIRM=1"));
        }
        let slot = gcmd.req_str("SLOT")?.trim().to_ascii_uppercase();
        let mask = cfs_slot_mask(&slot)?;
        let slot_idx = cfs_slot_index(&slot)?;
        if self.print_start_transaction {
            return Err("CFS print-start transaction is already active".to_string());
        }
        self.require_safe_motion(host, gcmd, command)?;
        self.require_hot_extruder(host)?;
        let fil = self.run_query(bus, transport, CfsQueryKind::FilamentSensor)?;
        let loaded = fil
            .get("slots_loaded")
            .and_then(Value::as_array)
            .and_then(|a| a.get(slot_idx))
            .and_then(Value::as_bool)
            .unwrap_or(false);
        if !loaded {
            return Err(format!("CFS slot {slot} does not report filament"));
        }
        let m = self.measuring(host, bus, transport)?;
        let mut active_mask = self.path_mask(host, bus, transport, &m);
        let nozzle_loaded = host.nozzle_filament_detected() == Some(true);

        let mut restore_temp: Option<f64> = None;
        self.print_start_transaction = true;
        let tx_res = (|| -> Result<(), String> {
            if nozzle_loaded && cfs_mask_to_slot(active_mask).is_none() {
                let hub = self.hub_mask(host, bus, transport)?;
                if cfs_mask_to_slot(hub).is_some() && (active_mask & hub) != 0 {
                    let stray = active_mask & !hub;
                    let _ = self.finish_unload(host, bus, transport, stray);
                    active_mask = self
                        .measuring(host, bus, transport)?
                        .get("active_mask")
                        .and_then(Value::as_u64)
                        .unwrap_or(0) as u8;
                }
            }
            if nozzle_loaded {
                let active_slot = cfs_mask_to_slot(active_mask).ok_or_else(|| {
                    format!(
                        "Nozzle has filament but CFS active mask is 0x{active_mask:02x} (more than one slot selected). Pull back the slot you fed last by hand, then retry"
                    )
                })?;
                if active_mask != mask {
                    let cur_target = host.toolhead_state().extruder_target;
                    let old_temp = slots_store
                        .and_then(|st| st.slots.get(active_slot))
                        .map(|r| r.nozzle_temp as f64)
                        .unwrap_or(0.0);
                    if cur_target > 0.0 && old_temp > cur_target + 1.0 {
                        host.run_gcode(&format!(
                            "M104 S{old_temp:.1}\nTEMPERATURE_WAIT SENSOR=extruder MINIMUM={:.1}",
                            old_temp - self.cfg.toolchange_temp_margin
                        ))?;
                        restore_temp = Some(cur_target);
                    }
                    self.move_to_cut_start(host)?;
                    let unload_cmd = GcodeParams::new("CFS_CUT_UNLOAD")
                        .with_param("SLOT", active_slot)
                        .with_param("CONFIRM", "1");
                    self.cmd_cfs_cut_unload(host, bus, transport, &unload_cmd)?;
                    self.load_with_retries(host, bus, transport, gcmd)?;
                } else {
                    self.start_feed(host, bus, transport, gcmd, &slot, false, true)?;
                    self.ensure_purge_position(host, gcmd)?;
                }
            } else {
                if active_mask != 0 {
                    self.run_actuation(
                        host,
                        bus,
                        transport,
                        "SET_BOX_MODE IDLE",
                        &[0xFF, 0x04, 0x00, CFS_MODE_IDLE],
                        0.2,
                    )
                    .map_err(|e| e.to_string())?;
                    let _ = self.finish_unload(host, bus, transport, active_mask);
                    let left = self
                        .measuring(host, bus, transport)?
                        .get("active_mask")
                        .and_then(Value::as_u64)
                        .unwrap_or(0) as u8;
                    if left != 0 {
                        return Err(format!(
                            "CFS still selects mask 0x{left:02x} after a rewind; pull that slot's filament back by hand"
                        ));
                    }
                }
                self.ensure_purge_position(host, gcmd)?;
                self.load_with_retries(host, bus, transport, gcmd)?;
            }
            self.cmd_cfs_purge_with_slots(host, bus, transport, slots_store, gcmd)
        })();

        self.print_start_transaction = false;
        if let Some(t) = restore_temp {
            let _ = host.run_gcode(&format!("M104 S{t:.1}"));
        }
        if let Err(e) = tx_res {
            self.best_effort_stop(host, bus, transport);
            self.status.insert("feed_enabled".into(), json!(false));
            self.status
                .insert("box_mode_code".into(), json!(CFS_BOX_MODE_IDLE));
            self.status.insert("box_mode".into(), json!("idle"));
            return Err(e);
        }
        self.status
            .insert("last_print_start_slot".into(), json!(slot));
        host.respond_info(&format!(
            "CFS print start complete: slot {slot} loaded, purged, and armed"
        ));
        Ok(())
    }

    pub fn cmd_cfs_toolchange(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        slots_store: Option<&HarkCfsSlots>,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let mut purge_length = gcmd.get_f64("PURGE", None)?;
        if let Some(p) = purge_length {
            if !(30.0..=360.0).contains(&p) {
                return Err(format!("CFS_TOOLCHANGE: PURGE={p} must be between 30 and 360"));
            }
        }
        let purge_fallback = gcmd.get_f64("PURGE_FALLBACK", None)?;
        if let Some(pf) = purge_fallback {
            if !(30.0..=360.0).contains(&pf) {
                return Err(format!(
                    "CFS_TOOLCHANGE: PURGE_FALLBACK={pf} must be between 30 and 360"
                ));
            }
        }
        let slicer_flush = gcmd.get_f64("FLUSH", None)?;
        if let Some(sf) = slicer_flush {
            if !(0.0..=360.0).contains(&sf) {
                return Err(format!("CFS_TOOLCHANGE: FLUSH={sf} must be between 0 and 360"));
            }
        }
        let old_tool = match gcmd.get_i64("OLD_TOOL", None)? {
            Some(v) if (0..=3).contains(&v) => Some(v as usize),
            Some(v) => return Err(format!("CFS_TOOLCHANGE: OLD_TOOL={v} must be in 0..3")),
            None => None,
        };
        let new_tool = match gcmd.get_i64("TOOL", None)? {
            Some(v) if (0..=3).contains(&v) => Some(v as usize),
            Some(v) => return Err(format!("CFS_TOOLCHANGE: TOOL={v} must be in 0..3")),
            None => None,
        };

        self.require_cfs(bus)?;
        self.require_actuation()?;
        let ps = host.print_state();
        if ps.state != "printing" {
            return Err(format!(
                "CFS_TOOLCHANGE is only available while printing (state is {})",
                ps.state
            ));
        }
        let slot = gcmd.req_str("SLOT")?.trim().to_ascii_uppercase();
        let mask = cfs_slot_mask(&slot)?;
        if self.print_start_transaction {
            return Err("A CFS transaction is already active".to_string());
        }

        host.run_gcode("M400")?;
        let m = self.measuring(host, bus, transport)?;
        let active_mask = self.path_mask(host, bus, transport, &m);
        let nozzle_loaded = host.nozzle_filament_detected() == Some(true);
        if nozzle_loaded && active_mask == mask {
            self.start_feed(host, bus, transport, gcmd, &slot, false, true)?;
            host.respond_info(&format!("CFS slot {slot} already loaded"));
            return Ok(());
        }
        let old_slot = cfs_mask_to_slot(active_mask)
            .filter(|_| nozzle_loaded)
            .ok_or_else(|| {
                format!(
                    "CFS tool change needs a loaded slot to change from (nozzle sensor {nozzle_loaded}, active mask 0x{active_mask:02x})"
                )
            })?
            .to_string();

        let mut full_length = None;
        if purge_length.is_none() {
            if let Some(sf) = slicer_flush.filter(|&v| v > 0.0) {
                full_length = Some(sf.max(self.cfg.purge_extrude_length).max(140.0).min(360.0));
            }
        }
        let file_meta = self.flush_matrix_for_current_file(host);
        if purge_length.is_none() && full_length.is_none() && self.cfg.toolchange_purge_from_file {
            if let Some(meta) = &file_meta {
                let (p, f) = self.compute_file_purge(
                    meta,
                    &old_slot,
                    &slot,
                    old_tool,
                    new_tool,
                    host.toolhead_state().filament_diameter,
                    slots_store,
                );
                purge_length = p;
                full_length = f;
            }
        }
        if purge_length.is_none() && full_length.is_none() {
            purge_length = purge_fallback;
        }
        if let Some(pl) = purge_length {
            if file_meta.as_ref().map(|fm| fm.by_object).unwrap_or(false) {
                full_length = Some(pl.max(self.cfg.purge_extrude_length).max(140.0).min(360.0));
                purge_length = None;
            }
        }

        let th = host.toolhead_state();
        let start = th.position;
        let print_temp = th.extruder_target;
        let slot_temp = slots_store
            .and_then(|st| st.slots.get(&slot))
            .map(|r| r.nozzle_temp as f64)
            .filter(|&t| t > 0.0)
            .unwrap_or(print_temp);
        let purge_temp = print_temp.max(slot_temp);
        let target_raw_z = (start[2] + self.cfg.toolchange_lift)
            .max(self.cfg.purge_min_z)
            .min(th.axis_maximum[2]);
        let lift_z = self.gcode_z_for_raw(host, target_raw_z);

        let ctx = PendingToolchange {
            slot: slot.clone(),
            old_slot: old_slot.clone(),
            start,
            purge_length,
            full_length,
            new_temp: slot_temp,
            purge_temp,
        };
        host.run_gcode(&format!(
            "SAVE_GCODE_STATE NAME=K2_CFS_TOOLCHANGE\nG90\nG1 Z{lift_z:.3} F600\nM104 S{purge_temp:.1}"
        ))?;
        match self.execute_change_steps(host, bus, transport, slots_store, &ctx, true, true) {
            Ok(()) => self.finish_change_return(host, &ctx),
            Err(err) => {
                self.pause_failed_change(host, ctx, &err);
                Ok(())
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn execute_change_steps(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        slots_store: Option<&HarkCfsSlots>,
        ctx: &PendingToolchange,
        unload: bool,
        load: bool,
    ) -> Result<(), String> {
        let fans_before = self.capture_fan_speeds(host);
        let zeroed: Vec<(String, f64)> = fans_before.iter().map(|(n, _)| (n.clone(), 0.0)).collect();
        self.restore_fan_speeds(host, &zeroed);
        self.print_start_transaction = true;
        let res = (|| -> Result<(), String> {
            if unload {
                self.move_to_cut_start(host)?;
                self.raise_to_gate(host)?;
                let unload_cmd = GcodeParams::new("CFS_CUT_UNLOAD")
                    .with_param("SLOT", &ctx.old_slot)
                    .with_param("CONFIRM", "1");
                self.cmd_cfs_cut_unload(host, bus, transport, &unload_cmd)?;
            } else {
                self.raise_to_gate(host)?;
                let pos_cmd =
                    GcodeParams::new("CFS_PURGE_POSITION").with_param("CONFIRM", "1");
                self.ensure_purge_position(host, &pos_cmd)?;
            }
            host.run_gcode(&format!(
                "TEMPERATURE_WAIT SENSOR=extruder MINIMUM={:.1}",
                ctx.purge_temp - self.cfg.toolchange_temp_margin
            ))?;
            let mut load_cmd = GcodeParams::new("CFS_LOAD")
                .with_param("SLOT", &ctx.slot)
                .with_param("CONFIRM", "1")
                .with_param("CHANGE", "1");
            if let Some(pl) = ctx.purge_length {
                load_cmd.insert("LENGTH", format!("{pl:.1}"));
                load_cmd.insert("SHORT", "1");
            } else if let Some(fl) = ctx.full_length {
                load_cmd.insert("LENGTH", format!("{fl:.1}"));
            }
            self.raise_to_gate(host)?;
            if load {
                self.load_with_retries(host, bus, transport, &load_cmd)?;
            } else {
                self.start_feed(host, bus, transport, &load_cmd, &ctx.slot, false, true)?;
            }
            self.cmd_cfs_purge_with_slots(host, bus, transport, slots_store, &load_cmd)
        })();
        self.print_start_transaction = false;
        self.restore_fan_speeds(host, &fans_before);
        if res.is_err() {
            self.best_effort_stop(host, bus, transport);
            self.status.insert("feed_enabled".into(), json!(false));
            self.status
                .insert("box_mode_code".into(), json!(CFS_BOX_MODE_IDLE));
            self.status.insert("box_mode".into(), json!("idle"));
        }
        res
    }

    fn finish_change_return(
        &mut self,
        host: &mut dyn HostAdapter,
        ctx: &PendingToolchange,
    ) -> Result<(), String> {
        host.run_gcode(&format!(
            "M104 S{:.1}\nG90\nG1 X{:.3} Y{:.3} F{:.3}\nRESTORE_GCODE_STATE NAME=K2_CFS_TOOLCHANGE MOVE=1 MOVE_SPEED=10",
            ctx.new_temp,
            ctx.start[0],
            ctx.start[1],
            self.cfg.purge_speed * 60.0
        ))?;
        self.status.insert(
            "last_toolchange".into(),
            json!(format!("{}>{}", ctx.old_slot, ctx.slot)),
        );
        host.respond_info(&format!(
            "CFS tool change complete: slot {} to slot {}",
            ctx.old_slot, ctx.slot
        ));
        Ok(())
    }

    fn pause_failed_change(
        &mut self,
        host: &mut dyn HostAdapter,
        ctx: PendingToolchange,
        err: &str,
    ) {
        let slot = ctx.slot.clone();
        let pending_str = format!("{}>{}", ctx.old_slot, ctx.slot);
        let purge_temp = ctx.purge_temp;
        self.pending_change = Some(ctx);
        self.status
            .insert("change_pending".into(), json!(pending_str));
        self.count_stat(host, &slot, "changes_paused", None);
        let clean = err
            .trim_start_matches("CFS load failed: ")
            .trim_start_matches("CFS purge failed: ");
        let short_err: String = clean.chars().take(200).collect();
        self.status
            .insert("last_change_error".into(), json!(short_err));
        let bed_target = host.toolhead_state().bed_target;
        let _ = host.run_gcode(&format!(
            "SET_GCODE_VARIABLE MACRO=PAUSE VARIABLE=extruder_target VALUE={purge_temp:.1}\nSET_GCODE_VARIABLE MACRO=PAUSE VARIABLE=bed_target VALUE={bed_target:.1}"
        ));
        let _ = host.run_gcode("PAUSE_BASE");
        host.respond_raw(&format!(
            "!! Colour change to slot {slot} failed: {}. Print paused at the chute with the nozzle hot. Check slot {slot} (a tangle, the spool turning freely, a clean cut filament end), then Resume to try the change again.",
            short_err.trim_end_matches('.')
        ));
    }

    pub fn cmd_cfs_change_retry(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
    ) -> Result<(), String> {
        self.cmd_cfs_change_retry_with_slots(host, bus, transport, None)
    }

    pub fn cmd_cfs_change_retry_with_slots(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        slots_store: Option<&HarkCfsSlots>,
    ) -> Result<(), String> {
        let Some(mut ctx) = self.pending_change.clone() else {
            return Ok(());
        };
        self.require_cfs(bus)?;
        self.require_actuation()?;
        if host.print_state().state != "paused" {
            self.pending_change = None;
            self.status.insert("change_pending".into(), Value::Null);
            return Ok(());
        }
        if self.print_start_transaction {
            return Err("A CFS transaction is already active".to_string());
        }
        let mask = cfs_slot_mask(&ctx.slot)?;
        let loaded = host.nozzle_filament_detected() == Some(true);
        let m = self.measuring(host, bus, transport)?;
        let active = self.path_mask(host, bus, transport, &m);
        let (unload, load) = if !loaded {
            (false, true)
        } else if active == mask {
            (false, false)
        } else {
            let old = cfs_mask_to_slot(active).ok_or_else(|| {
                format!("The nozzle has filament but the CFS selects mask 0x{active:02x}. Unload it, then Resume.")
            })?;
            ctx.old_slot = old.to_string();
            (true, true)
        };
        host.respond_info(&format!(
            "Trying the colour change to slot {} again",
            ctx.slot
        ));
        host.run_gcode(&format!("M104 S{:.1}", ctx.purge_temp))?;
        if let Err(e) =
            self.execute_change_steps(host, bus, transport, slots_store, &ctx, unload, load)
        {
            let short_err: String = e.chars().take(200).collect();
            self.status
                .insert("last_change_error".into(), json!(short_err));
            return Err(format!(
                "Colour change to slot {} failed again: {}. Still paused: sort out slot {}, then Resume.",
                ctx.slot,
                e.trim_end_matches('.'),
                ctx.slot
            ));
        }
        self.pending_change = None;
        self.status.insert("change_pending".into(), Value::Null);
        self.finish_change_return(host, &ctx)?;
        host.run_gcode("SAVE_GCODE_STATE NAME=PAUSE_STATE")
    }

    pub fn cmd_cfs_runout_refill(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        self.cmd_cfs_runout_refill_with_slots(host, bus, transport, None, gcmd)
    }

    pub fn cmd_cfs_runout_refill_with_slots(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        slots_store: Option<&HarkCfsSlots>,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        self.require_cfs(bus)?;
        let resume = gcmd.get_i64("RESUME", Some(1))?.unwrap_or(1) != 0;
        let slot = gcmd.req_str("SLOT")?.trim().to_ascii_uppercase();
        let mask = cfs_slot_mask(&slot)?;
        if gcmd.get_i64("CONFIRM", Some(0))?.unwrap_or(0) != 1 {
            return Err("CFS_RUNOUT_REFILL requires CONFIRM=1".to_string());
        }
        let st = host.print_state().state;
        if st != "paused" {
            return Err(format!(
                "CFS_RUNOUT_REFILL runs from a runout pause (state is {st})"
            ));
        }
        if self.print_start_transaction {
            return Err("A CFS transaction is already active".to_string());
        }

        self.print_start_transaction = true;
        let res = (|| -> Result<(), String> {
            self.require_actuation()?;
            self.require_hot_extruder(host)?;
            if host.nozzle_filament_detected() == Some(true) {
                return Err("the nozzle sensor still sees filament".to_string());
            }
            self.raise_to_gate(host)?;
            self.ensure_purge_position(host, gcmd)?;
            if self.cfg.runout_push_length > 0.0 {
                host.run_gcode(&format!(
                    "M83\nG1 E{:.1} F300\nM400",
                    self.cfg.runout_push_length
                ))?;
            }
            let mut old_mask = self
                .measuring(host, bus, transport)?
                .get("active_mask")
                .and_then(Value::as_u64)
                .unwrap_or(0) as u8;
            if old_mask != 0 && old_mask != mask {
                self.best_effort_stop(host, bus, transport);
                old_mask = self
                    .measuring(host, bus, transport)?
                    .get("active_mask")
                    .and_then(Value::as_u64)
                    .unwrap_or(0) as u8;
                if old_mask != 0 && old_mask != mask {
                    return Err(format!("the CFS still selects mask 0x{old_mask:02x}"));
                }
            }
            let load_cmd = GcodeParams::new("CFS_LOAD")
                .with_param("SLOT", &slot)
                .with_param("CONFIRM", "1")
                .with_param("CHANGE", "1");
            self.cmd_cfs_load(host, bus, transport, &load_cmd)?;
            let purge_cmd = if self.cfg.runout_purge_length > 0.0 {
                GcodeParams::new("CFS_PURGE")
                    .with_param("CONFIRM", "1")
                    .with_param("SHORT", "1")
                    .with_param("LENGTH", format!("{:.1}", self.cfg.runout_purge_length))
            } else {
                load_cmd
            };
            self.cmd_cfs_purge_with_slots(host, bus, transport, slots_store, &purge_cmd)?;
            let wipe_cmd = GcodeParams::parse_line("NOZZLE_WIPE CONFIRM=1");
            self.cmd_nozzle_wipe(host, &wipe_cmd)?;
            if self.cfg.purge_retract_length > 0.0 {
                host.run_gcode(&format!(
                    "M83\nG1 E{:.3} F{:.3}\nM400",
                    self.cfg.purge_retract_length,
                    self.cfg.purge_retract_speed * 60.0
                ))?;
            }
            Ok(())
        })();
        self.print_start_transaction = false;

        if let Err(e) = res {
            self.best_effort_stop(host, bus, transport);
            self.status.insert("feed_enabled".into(), json!(false));
            self.status
                .insert("box_mode_code".into(), json!(CFS_BOX_MODE_IDLE));
            self.status.insert("box_mode".into(), json!("idle"));
            let short_err: String = e.chars().take(80).collect();
            self.status.insert(
                "last_runout_refill".into(),
                json!(format!("failed: {short_err}")),
            );
            if !resume {
                return Err(format!(
                    "Loading slot {slot} failed ({e}). The print stays paused: load filament, then RESUME."
                ));
            }
            host.respond_raw(&format!(
                "!! Automatic refill from slot {slot} failed ({e}). The print stays paused: load filament, then RESUME."
            ));
            return Ok(());
        }

        self.status.insert("last_runout_refill".into(), json!(slot));
        self.clear_runout_warning();
        if !resume {
            host.respond_info(&format!("Runout: slot {slot} loaded and purged"));
            return Ok(());
        }
        host.respond_info(&format!(
            "Runout: refilled from slot {slot}, resuming the print"
        ));
        host.run_gcode("RESUME")
    }

    pub fn get_status(&self) -> Value {
        let mut out = self.status.clone();
        out.insert(
            "cutter_switch_state".into(),
            self.cutter_switch_state
                .map(|b| json!(b))
                .unwrap_or(Value::Null),
        );
        Value::Object(out)
    }
}

// ============================================================================
// Section 3: `hark_*` Thermal, Safety, PLR, Maintenance & Flow-Calibration Suite
// ============================================================================

// --- 3.1: `HarkChamber` (`k2-extras/hark_chamber.py`) ---

#[derive(Debug, Clone)]
pub struct HarkChamberConfig {
    pub enable: bool,
    pub heater_name: String,
    pub fan_name: String,
    pub min_heat_target: f64,
    pub max_target: f64,
    pub bed_margin: f64,
    pub soft_start_time: f64,
    pub soft_start_power: f64,
    pub fan_spinup_time: f64,
    pub fan_fail_time: f64,
    pub overtemp_margin: f64,
    pub overtemp_time: f64,
    pub wait_margin: f64,
    pub wait_timeout: f64,
    pub heating_gain_time: f64,
    pub heating_gain: f64,
}

impl Default for HarkChamberConfig {
    fn default() -> Self {
        Self {
            enable: false,
            heater_name: "chamber_heater".into(),
            fan_name: "heater_fan ptc_fan".into(),
            min_heat_target: 40.0,
            max_target: 60.0,
            bed_margin: 2.0,
            soft_start_time: 60.0,
            soft_start_power: 0.5,
            fan_spinup_time: 10.0,
            fan_fail_time: 15.0,
            overtemp_margin: 10.0,
            overtemp_time: 30.0,
            wait_margin: 1.0,
            wait_timeout: 1200.0,
            heating_gain_time: 600.0,
            heating_gain: 1.0,
        }
    }
}

impl HarkChamberConfig {
    pub fn from_klipper_config(cfg: &crate::config::KlipperConfig) -> Result<Self, String> {
        const SEC: &str = "hark_chamber";
        if !cfg.has_section(SEC) {
            return Ok(Self::default());
        }
        let enable = cfg
            .get_bool_or(SEC, "enable", false)
            .map_err(|e| e.to_string())?;
        let heater_name = cfg.get_str_or(SEC, "heater", "chamber_heater");
        let fan_name = cfg.get_str_or(SEC, "fan", "heater_fan ptc_fan");
        let min_heat_target = cfg
            .get_f64_or(SEC, "min_heat_target", 40.0)
            .map_err(|e| e.to_string())?;
        let max_target = check_f64_range(
            SEC,
            "max_target",
            cfg.get_f64_or(SEC, "max_target", 60.0)
                .map_err(|e| e.to_string())?,
            None,
            Some(min_heat_target),
            None,
        )?;
        let bed_margin = check_f64_range(
            SEC,
            "bed_margin",
            cfg.get_f64_or(SEC, "bed_margin", 2.0)
                .map_err(|e| e.to_string())?,
            Some(0.0),
            None,
            None,
        )?;
        let soft_start_time = check_f64_range(
            SEC,
            "soft_start_time",
            cfg.get_f64_or(SEC, "soft_start_time", 60.0)
                .map_err(|e| e.to_string())?,
            Some(0.0),
            None,
            None,
        )?;
        let soft_start_power = check_f64_range(
            SEC,
            "soft_start_power",
            cfg.get_f64_or(SEC, "soft_start_power", 0.5)
                .map_err(|e| e.to_string())?,
            None,
            Some(0.0),
            Some(1.0),
        )?;
        let fan_spinup_time = check_f64_range(
            SEC,
            "fan_spinup_time",
            cfg.get_f64_or(SEC, "fan_spinup_time", 10.0)
                .map_err(|e| e.to_string())?,
            Some(0.0),
            None,
            None,
        )?;
        let fan_fail_time = check_f64_range(
            SEC,
            "fan_fail_time",
            cfg.get_f64_or(SEC, "fan_fail_time", 15.0)
                .map_err(|e| e.to_string())?,
            None,
            Some(2.0),
            None,
        )?;
        let overtemp_margin = check_f64_range(
            SEC,
            "overtemp_margin",
            cfg.get_f64_or(SEC, "overtemp_margin", 10.0)
                .map_err(|e| e.to_string())?,
            None,
            Some(0.0),
            None,
        )?;
        let overtemp_time = check_f64_range(
            SEC,
            "overtemp_time",
            cfg.get_f64_or(SEC, "overtemp_time", 30.0)
                .map_err(|e| e.to_string())?,
            Some(0.0),
            None,
            None,
        )?;
        let wait_margin = check_f64_range(
            SEC,
            "wait_margin",
            cfg.get_f64_or(SEC, "wait_margin", 1.0)
                .map_err(|e| e.to_string())?,
            Some(0.0),
            None,
            None,
        )?;
        let wait_timeout = check_f64_range(
            SEC,
            "wait_timeout",
            cfg.get_f64_or(SEC, "wait_timeout", 1200.0)
                .map_err(|e| e.to_string())?,
            None,
            Some(0.0),
            None,
        )?;
        let heating_gain_time = check_f64_range(
            SEC,
            "heating_gain_time",
            cfg.get_f64_or(SEC, "heating_gain_time", 600.0)
                .map_err(|e| e.to_string())?,
            Some(0.0),
            None,
            None,
        )?;
        let heating_gain = check_f64_range(
            SEC,
            "heating_gain",
            cfg.get_f64_or(SEC, "heating_gain", 1.0)
                .map_err(|e| e.to_string())?,
            None,
            Some(0.0),
            None,
        )?;
        Ok(Self {
            enable,
            heater_name: heater_name.to_string(),
            fan_name: fan_name.to_string(),
            min_heat_target,
            max_target,
            bed_margin,
            soft_start_time,
            soft_start_power,
            fan_spinup_time,
            fan_fail_time,
            overtemp_margin,
            overtemp_time,
            wait_margin,
            wait_timeout,
            heating_gain_time,
            heating_gain,
        })
    }
}

pub struct HarkChamber {
    pub cfg: HarkChamberConfig,
    pub requested: f64,
    pub applied: f64,
    pub current_max_power: f64,
    pub fault: Option<String>,
    pub held_for_bed: bool,
    heat_since: Option<f64>,
    power_since: Option<f64>,
    zero_since: Option<f64>,
    over_since: Option<f64>,
    gain_check_since: Option<f64>,
    gain_baseline_temp: Option<f64>,
}

impl HarkChamber {
    pub fn new(cfg: HarkChamberConfig) -> Self {
        Self {
            cfg,
            requested: 0.0,
            applied: 0.0,
            current_max_power: 1.0,
            fault: None,
            held_for_bed: false,
            heat_since: None,
            power_since: None,
            zero_since: None,
            over_since: None,
            gain_check_since: None,
            gain_baseline_temp: None,
        }
    }

    pub fn request_target(&mut self, mut target: f64, source: &str) -> Option<String> {
        if target <= self.cfg.min_heat_target {
            self.requested = 0.0;
            return None;
        }
        if !self.cfg.enable {
            self.requested = 0.0;
            return Some(format!(
                "Chamber heater not enabled ({source} asked for {target:.0}C): set [hark_chamber] enable: True after the supervised test"
            ));
        }
        let mut msg = None;
        if target > self.cfg.max_target {
            msg = Some(format!(
                "Chamber target {target:.0}C capped at {:.0}C (max_target)",
                self.cfg.max_target
            ));
            target = self.cfg.max_target;
        }
        self.fault = None;
        self.requested = target;
        msg
    }

    fn bed_heating(&self, th: &ToolheadSnapshot) -> bool {
        th.bed_target > 0.0 && th.bed_temp < th.bed_target - self.cfg.bed_margin
    }

    fn update_target(&mut self, host: &mut dyn HostAdapter) {
        let th = host.toolhead_state();
        self.held_for_bed = self.requested > 0.0 && self.bed_heating(&th);
        let want = if self.held_for_bed {
            0.0
        } else {
            self.requested
        };
        if (want - self.applied).abs() > 1e-9 {
            self.applied = want;
            host.set_chamber_heater(want, self.current_max_power);
        }
    }

    fn trip(&mut self, host: &mut dyn HostAdapter, why: String) {
        self.fault = Some(why.clone());
        self.requested = 0.0;
        self.power_since = None;
        self.zero_since = None;
        self.over_since = None;
        self.gain_check_since = None;
        self.gain_baseline_temp = None;
        self.applied = 0.0;
        host.set_chamber_heater(0.0, self.current_max_power);
        host.respond_raw(&format!("!! Chamber heater off: {why}"));
    }

    pub fn external_set_temp(&mut self, host: &mut dyn HostAdapter, degrees: f64) {
        self.applied = degrees;
        host.set_chamber_heater(degrees, self.current_max_power);
        if degrees <= 0.0 {
            self.requested = 0.0;
            self.held_for_bed = false;
            return;
        }
        if let Some(msg) = self.request_target(degrees, "SET_HEATER_TEMPERATURE") {
            host.respond_info(&msg);
        }
        self.update_target(host);
    }

    /// Periodic 1 Hz supervision tick enforcing bed-heating hold, soft-start power,
    /// PTC fan tachometer check, and over-temperature cutoff.
    pub fn supervise(&mut self, host: &mut dyn HostAdapter) {
        let now = host.monotonic();
        self.update_target(host);
        let th = host.toolhead_state();
        let full_power = if th.chamber_full_power > 0.0 {
            th.chamber_full_power
        } else {
            1.0
        };
        let soft = if self.applied > 0.0 {
            let since = *self.heat_since.get_or_insert(now);
            (now - since) < self.cfg.soft_start_time
        } else {
            self.heat_since = None;
            false
        };
        let new_max = if soft {
            full_power * self.cfg.soft_start_power
        } else {
            full_power
        };
        if (new_max - self.current_max_power).abs() > 1e-9 {
            self.current_max_power = new_max;
            host.set_chamber_heater(self.applied, new_max);
        }

        let fan_rpm = host.fan_state(&self.cfg.fan_name).and_then(|f| f.rpm);
        if th.chamber_power > 0.0 && fan_rpm.is_some() {
            let p_since = *self.power_since.get_or_insert(now);
            let rpm = fan_rpm.unwrap_or(0.0);
            if (now - p_since) < self.cfg.fan_spinup_time || rpm > 0.0 {
                self.zero_since = None;
            } else {
                let z_since = *self.zero_since.get_or_insert(now);
                if (now - z_since) >= self.cfg.fan_fail_time {
                    self.trip(
                        host,
                        format!("the heater fan has not turned for {:.0} s", now - z_since),
                    );
                    return;
                }
            }
        } else {
            self.power_since = None;
            self.zero_since = None;
        }

        let limit = self.applied.max(self.cfg.min_heat_target) + self.cfg.overtemp_margin;
        if self.applied > 0.0 && th.chamber_temp > limit {
            let o_since = *self.over_since.get_or_insert(now);
            if (now - o_since) >= self.cfg.overtemp_time {
                self.trip(
                    host,
                    format!("chamber {:.1}C, over the {limit:.0}C limit", th.chamber_temp),
                );
                return;
            }
        } else {
            self.over_since = None;
        }

        if self.applied <= 0.0
            || self.held_for_bed
            || th.chamber_power <= 0.5
            || th.chamber_temp >= self.applied - self.cfg.wait_margin
            || self.cfg.heating_gain_time <= 0.0
        {
            self.gain_check_since = None;
            self.gain_baseline_temp = None;
        } else {
            let baseline = *self.gain_baseline_temp.get_or_insert(th.chamber_temp);
            let since = *self.gain_check_since.get_or_insert(now);
            if th.chamber_temp >= baseline + self.cfg.heating_gain {
                self.gain_baseline_temp = Some(th.chamber_temp);
                self.gain_check_since = Some(now);
            } else if (now - since) >= self.cfg.heating_gain_time {
                self.trip(
                    host,
                    format!(
                        "chamber failed to gain {:.1}C over {:.0}s (stuck at {:.1}C; check thermistor/PTC)",
                        self.cfg.heating_gain,
                        now - since,
                        th.chamber_temp
                    ),
                );
            }
        }
    }

    pub fn cmd_chamber_heat(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let target = gcmd.req_f64("TARGET")?;
        if target < 0.0 {
            return Err("CHAMBER_HEAT: TARGET must be >= 0".to_string());
        }
        if let Some(msg) = self.request_target(target, "CHAMBER_HEAT") {
            host.respond_info(&msg);
        }
        self.supervise(host);
        let wait = gcmd.get_i64("WAIT", Some(0))?.unwrap_or(0) != 0;
        if self.requested > 0.0 && wait {
            let timeout = gcmd
                .get_f64("TIMEOUT", Some(self.cfg.wait_timeout))?
                .unwrap();
            self.wait_for_target(host, timeout);
        }
        Ok(())
    }

    /// Stock `M141 S<target>` compatibility (`<= 40°C` leaves PTC off; `> 40°C` requests chamber heat).
    pub fn cmd_m141(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let target = gcmd.get_f64("S", Some(0.0))?.unwrap_or(0.0);
        if let Some(msg) = self.request_target(target, "M141") {
            host.respond_info(&msg);
        }
        self.supervise(host);
        Ok(())
    }

    /// Stock `M191 S<target>` compatibility (`> 40°C` heats and waits).
    pub fn cmd_m191(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let target = gcmd.get_f64("S", Some(0.0))?.unwrap_or(0.0);
        if let Some(msg) = self.request_target(target, "M191") {
            host.respond_info(&msg);
        }
        self.supervise(host);
        if self.requested > 0.0 {
            self.wait_for_target(host, self.cfg.wait_timeout);
        }
        Ok(())
    }

    fn wait_for_target(&mut self, host: &mut dyn HostAdapter, timeout: f64) {
        let deadline = host.monotonic() + timeout;
        while !host.print_state().is_shutdown {
            self.supervise(host);
            if self.requested <= 0.0 {
                host.respond_info("Chamber heating stopped: not waiting");
                return;
            }
            let temp = host.toolhead_state().chamber_temp;
            if temp >= self.requested - self.cfg.wait_margin {
                host.respond_info(&format!("Chamber at {temp:.1}C"));
                return;
            }
            if host.monotonic() >= deadline {
                host.respond_info(&format!(
                    "Chamber {temp:.1}C after {:.0} min, target {:.0}C: carrying on (it keeps heating)",
                    timeout / 60.0,
                    self.requested
                ));
                return;
            }
            host.pause(1.0);
        }
    }

    pub fn cmd_chamber_status(&self, host: &mut dyn HostAdapter) {
        let st = self.get_status(host);
        let tach = host
            .fan_state(&self.cfg.fan_name)
            .and_then(|f| f.rpm)
            .map(|r| format!("{r:.0}"))
            .unwrap_or_else(|| "None".to_string());
        let soft = st
            .get("soft_start")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        host.respond_info(&format!(
            "Chamber heater: {}, requested {:.0}C, heater target {:.0}C, chamber {:.1}C, power {:.2}{}{}, fan tach {tach}, fault {:?}",
            if self.cfg.enable { "enabled" } else { "NOT enabled" },
            self.requested,
            self.applied,
            host.toolhead_state().chamber_temp,
            host.toolhead_state().chamber_power,
            if self.held_for_bed { " (held for the bed)" } else { "" },
            if soft { " (soft start)" } else { "" },
            self.fault
        ));
    }

    pub fn get_status(&self, host: &dyn HostAdapter) -> Value {
        let th = host.toolhead_state();
        let full = if th.chamber_full_power > 0.0 {
            th.chamber_full_power
        } else {
            1.0
        };
        let soft = self.applied > 0.0 && self.current_max_power < full - 1e-6;
        json!({
            "enabled": self.cfg.enable,
            "requested": self.requested,
            "applied": self.applied,
            "held_for_bed": self.held_for_bed,
            "soft_start": soft,
            "fault": self.fault,
            "temperature": th.chamber_temp,
            "power": th.chamber_power,
            "min_heat_target": self.cfg.min_heat_target,
            "max_target": self.cfg.max_target,
        })
    }
}

// --- 3.2: `HarkPlr` (`k2-extras/hark_plr.py`) ---

pub const PLR_HEIGHT_MARGIN: f64 = 1.0;

/// Convert Klipper's `gcode_move.speed_factor` (`1.0 / 60.0` at `100%` in Python `hark_plr.json`,
/// or `1.0` in normalized unit tests) into an `M220 S<percent>` integer (`1..=500`).
pub fn plr_speed_factor_to_percent(raw_speed_factor: f64) -> i64 {
    if !raw_speed_factor.is_finite() || raw_speed_factor <= 0.0 {
        return 100;
    }
    let ratio = if raw_speed_factor < 0.1 {
        raw_speed_factor * 60.0
    } else {
        raw_speed_factor
    };
    (ratio * 100.0).round().clamp(1.0, 500.0) as i64
}

#[derive(Debug, Clone)]
pub struct HarkPlrConfig {
    pub state_path: PathBuf,
    pub enabled: bool,
    pub candidate_interval: f64,
    pub checkpoint_interval: f64,
    pub recovery_lift: f64,
    pub nozzle_standby: f64,
    pub travel_speed: f64,
    pub z_speed: f64,
    pub prime_length: f64,
    pub tilt_warn: f64,
    pub resume_z_offset: f64,
    pub mature_margin: f64,
}

impl Default for HarkPlrConfig {
    fn default() -> Self {
        Self {
            state_path: PathBuf::from(DEFAULT_MAINLINE_CONFIG_DIR).join("hark_plr.json"),
            enabled: true,
            candidate_interval: 0.5,
            checkpoint_interval: 10.0,
            recovery_lift: 3.0,
            nozzle_standby: 140.0,
            travel_speed: 100.0,
            z_speed: 10.0,
            prime_length: 40.0,
            tilt_warn: 0.05,
            resume_z_offset: 0.0,
            mature_margin: 1.0,
        }
    }
}

impl HarkPlrConfig {
    pub fn from_klipper_config(
        cfg: &crate::config::KlipperConfig,
        config_dir: &Path,
    ) -> Result<Self, String> {
        const SEC: &str = "hark_plr";
        let mut d = Self::default();
        d.state_path = config_dir.join("hark_plr.json");
        if !cfg.has_section(SEC) {
            return Ok(d);
        }
        let state_path = cfg
            .get_raw(SEC, "state_path")
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| config_dir.join("hark_plr.json"));
        let enabled = cfg
            .get_bool_or(SEC, "enabled", true)
            .map_err(|e| e.to_string())?;
        let candidate_interval = check_f64_range(
            SEC,
            "candidate_interval",
            cfg.get_f64_or(SEC, "candidate_interval", 0.5)
                .map_err(|e| e.to_string())?,
            Some(0.1),
            None,
            Some(5.0),
        )?;
        let checkpoint_interval = check_f64_range(
            SEC,
            "checkpoint_interval",
            cfg.get_f64_or(SEC, "checkpoint_interval", 10.0)
                .map_err(|e| e.to_string())?,
            Some(0.5),
            None,
            Some(120.0),
        )?;
        let recovery_lift = check_f64_range(
            SEC,
            "recovery_lift",
            cfg.get_f64_or(SEC, "recovery_lift", 3.0)
                .map_err(|e| e.to_string())?,
            Some(1.0),
            None,
            Some(20.0),
        )?;
        let nozzle_standby = check_f64_range(
            SEC,
            "nozzle_standby",
            cfg.get_f64_or(SEC, "nozzle_standby", 140.0)
                .map_err(|e| e.to_string())?,
            Some(0.0),
            None,
            Some(200.0),
        )?;
        let travel_speed = check_f64_range(
            SEC,
            "travel_speed",
            cfg.get_f64_or(SEC, "travel_speed", 100.0)
                .map_err(|e| e.to_string())?,
            None,
            Some(0.0),
            Some(300.0),
        )?;
        let z_speed = check_f64_range(
            SEC,
            "z_speed",
            cfg.get_f64_or(SEC, "z_speed", 10.0)
                .map_err(|e| e.to_string())?,
            None,
            Some(0.0),
            Some(30.0),
        )?;
        let prime_length = check_f64_range(
            SEC,
            "prime_length",
            cfg.get_f64_or(SEC, "prime_length", 40.0)
                .map_err(|e| e.to_string())?,
            Some(0.0),
            None,
            Some(150.0),
        )?;
        let tilt_warn = check_f64_range(
            SEC,
            "tilt_warn",
            cfg.get_f64_or(SEC, "tilt_warn", 0.05)
                .map_err(|e| e.to_string())?,
            Some(0.0),
            None,
            Some(1.0),
        )?;
        let resume_z_offset = check_f64_range(
            SEC,
            "resume_z_offset",
            cfg.get_f64_or(SEC, "resume_z_offset", 0.0)
                .map_err(|e| e.to_string())?,
            Some(-1.0),
            None,
            Some(1.0),
        )?;
        let mature_margin = check_f64_range(
            SEC,
            "mature_margin",
            cfg.get_f64_or(SEC, "mature_margin", 1.0)
                .map_err(|e| e.to_string())?,
            Some(0.0),
            None,
            Some(5.0),
        )?;
        Ok(Self {
            state_path,
            enabled,
            candidate_interval,
            checkpoint_interval,
            recovery_lift,
            nozzle_standby,
            travel_speed,
            z_speed,
            prime_length,
            tilt_warn,
            resume_z_offset,
            mature_margin,
        })
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct PlrZFrame {
    pub motors: BTreeMap<String, f64>,
    #[serde(deserialize_with = "de_lenient_f64")]
    pub position_endstop: f64,
    #[serde(flatten, default, skip_serializing_if = "BTreeMap::is_empty")]
    pub extra: BTreeMap<String, Value>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct PlrGcodeState {
    #[serde(deserialize_with = "de_lenient_bool")]
    pub absolute_coord: bool,
    #[serde(deserialize_with = "de_lenient_bool")]
    pub absolute_extrude: bool,
    pub base_position: [f64; 4],
    pub last_position: [f64; 4],
    pub homing_position: [f64; 4],
    #[serde(deserialize_with = "de_lenient_f64")]
    pub speed: f64,
    #[serde(deserialize_with = "de_lenient_f64")]
    pub speed_factor: f64,
    #[serde(deserialize_with = "de_lenient_f64")]
    pub extrude_factor: f64,
    #[serde(flatten, default, skip_serializing_if = "BTreeMap::is_empty")]
    pub extra: BTreeMap<String, Value>,
}

impl Default for PlrGcodeState {
    fn default() -> Self {
        Self {
            absolute_coord: true,
            absolute_extrude: true,
            base_position: [0.0; 4],
            last_position: [0.0; 4],
            homing_position: [0.0; 4],
            speed: 25.0,
            speed_factor: 1.0 / 60.0,
            extrude_factor: 1.0,
            extra: BTreeMap::new(),
        }
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct PlrFileMeta {
    #[serde(deserialize_with = "de_lenient_string")]
    pub path: String,
    #[serde(deserialize_with = "de_lenient_u64")]
    pub size: u64,
    #[serde(deserialize_with = "de_lenient_f64")]
    pub mtime: f64,
    #[serde(deserialize_with = "de_lenient_u64")]
    pub position: u64,
    #[serde(flatten, default, skip_serializing_if = "BTreeMap::is_empty")]
    pub extra: BTreeMap<String, Value>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct PlrJournal {
    pub version: u32,
    #[serde(deserialize_with = "de_lenient_string")]
    pub session: String,
    #[serde(deserialize_with = "de_lenient_f64")]
    pub saved_at: f64,
    pub file: PlrFileMeta,
    pub gcode: PlrGcodeState,
    #[serde(deserialize_with = "de_lenient_f64")]
    pub max_z: f64,
    pub heaters: BTreeMap<String, f64>,
    pub fans: BTreeMap<String, f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub chamber_fan: Option<Value>,
    pub pressure_advance: [f64; 2],
    pub limits: [f64; 4],
    pub mesh: Option<Value>,
    pub excluded: Vec<String>,
    pub cfs_slot: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub z_tilt_adjustments: Option<Vec<f64>>,
    pub z_frame: Option<PlrZFrame>,
    #[serde(flatten, default, skip_serializing_if = "BTreeMap::is_empty")]
    pub extra: BTreeMap<String, Value>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct PlrCandidate {
    pub id: u64,
    pub file_position: u64,
    pub done_by: f64,
    pub gcode: PlrGcodeState,
}

fn plr_tmp_path(path: &Path) -> PathBuf {
    path.with_file_name(format!(
        "{}.tmp",
        path.file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("hark_plr.json")
    ))
}

enum PlrWorkerOp {
    Write { path: PathBuf, journal: PlrJournal },
    Delete { path: PathBuf },
}

struct PlrWorkerQueue {
    pending: Option<PlrWorkerOp>,
    busy: bool,
    shutdown: bool,
}

/// Single-slot latest-wins background writer pinned to `CPU0` so `HarkPlr` JSON serialization,
/// `rename`, `unlink`, and `fsync` never stall the `CPU1` reactor loop.
struct PlrAsyncWriter {
    shared: Arc<(Mutex<PlrWorkerQueue>, Condvar)>,
    worker: Option<std::thread::JoinHandle<()>>,
}

impl PlrAsyncWriter {
    fn spawn() -> Self {
        let shared = Arc::new((
            Mutex::new(PlrWorkerQueue {
                pending: None,
                busy: false,
                shutdown: false,
            }),
            Condvar::new(),
        ));
        let worker_shared = Arc::clone(&shared);
        let worker = std::thread::Builder::new()
            .name("k2-plr-io".to_string())
            .spawn(move || {
                crate::reactor::pin_thread_sched_other_on_cpu(0);
                crate::reactor::set_current_thread_comm("k2-plr-io");
                loop {
                    let op = {
                        let (lock, cvar) = &*worker_shared;
                        let mut q = lock.lock().unwrap();
                        while q.pending.is_none() && !q.shutdown {
                            q = cvar.wait(q).unwrap();
                        }
                        match q.pending.take() {
                            Some(op) => {
                                q.busy = true;
                                op
                            }
                            None => break,
                        }
                    };
                    match op {
                        PlrWorkerOp::Write { path, journal } => {
                            if let Ok(val) = serde_json::to_value(&journal) {
                                let _ = write_json_atomic(&path, &val, false);
                            }
                        }
                        PlrWorkerOp::Delete { path } => {
                            let _ = fs::remove_file(&path);
                            let _ = fs::remove_file(plr_tmp_path(&path));
                        }
                    }
                    let (lock, cvar) = &*worker_shared;
                    let mut q = lock.lock().unwrap();
                    q.busy = false;
                    cvar.notify_all();
                }
            })
            .ok();
        Self { shared, worker }
    }

    fn enqueue(&self, op: PlrWorkerOp) {
        let (lock, cvar) = &*self.shared;
        let mut q = lock.lock().unwrap();
        q.pending = Some(op);
        cvar.notify_one();
    }

    fn flush(&self) {
        if self.worker.is_none() {
            return;
        }
        let (lock, cvar) = &*self.shared;
        let mut q = lock.lock().unwrap();
        while q.pending.is_some() || q.busy {
            q = cvar.wait(q).unwrap();
        }
    }
}

impl Drop for PlrAsyncWriter {
    fn drop(&mut self) {
        {
            let (lock, cvar) = &*self.shared;
            let mut q = lock.lock().unwrap();
            q.shutdown = true;
            cvar.notify_all();
        }
        if let Some(handle) = self.worker.take() {
            let _ = handle.join();
        }
    }
}

pub struct HarkPlr {
    pub cfg: HarkPlrConfig,
    pub journal: Option<PlrJournal>,
    pub offered: bool,
    pub session: Option<String>,
    pub candidates: Vec<PlrCandidate>,
    pub safe: Option<PlrCandidate>,
    last_written_id: Option<u64>,
    next_candidate_id: u64,
    pub last_note: f64,
    pub last_write_time: f64,
    pub max_z: f64,
    was_state: Option<String>,
    pub resuming: bool,
    pub checkpoints: u64,
    pub last_error: String,
    session_counter: u64,
    use_async_writer: bool,
    async_writer: Option<PlrAsyncWriter>,
    session_source_path: Option<PathBuf>,
    session_rel_path: Option<String>,
    session_file_size: u64,
    session_file_mtime: f64,
    session_mesh: Option<Value>,
    session_mesh_loaded: bool,
}

impl Drop for HarkPlr {
    fn drop(&mut self) {
        self.flush_pending_writes();
    }
}

impl HarkPlr {
    pub fn open(cfg: HarkPlrConfig) -> Self {
        Self::open_with_async_writer(cfg, false)
    }

    pub fn open_with_async_writer(cfg: HarkPlrConfig, use_async_writer: bool) -> Self {
        let async_writer = use_async_writer.then(PlrAsyncWriter::spawn);
        let mut plr = Self {
            cfg,
            journal: None,
            offered: false,
            session: None,
            candidates: Vec::new(),
            safe: None,
            last_written_id: None,
            next_candidate_id: 1,
            last_note: -1e9,
            last_write_time: -1e9,
            max_z: 0.0,
            was_state: None,
            resuming: false,
            checkpoints: 0,
            last_error: String::new(),
            session_counter: 0,
            use_async_writer,
            async_writer,
            session_source_path: None,
            session_rel_path: None,
            session_file_size: 0,
            session_file_mtime: 0.0,
            session_mesh: None,
            session_mesh_loaded: false,
        };
        plr.journal = plr.read_journal();
        plr.offered = plr.journal.is_some();
        plr
    }

    pub fn flush_pending_writes(&self) {
        if let Some(ref writer) = self.async_writer {
            writer.flush();
        }
    }

    pub fn needs_session_mesh(&self, ps: &PrintStateSnapshot) -> bool {
        self.cfg.enabled && ps.state == "printing" && !self.session_mesh_loaded
    }

    pub fn invalidate_session_mesh(&mut self) {
        self.session_mesh = None;
        self.session_mesh_loaded = false;
    }

    fn clear_session_cache(&mut self) {
        self.session_source_path = None;
        self.session_rel_path = None;
        self.session_file_size = 0;
        self.session_file_mtime = 0.0;
        self.session_mesh = None;
        self.session_mesh_loaded = false;
    }

    fn cache_session_file_meta(&mut self, ps: &PrintStateSnapshot) {
        let Some(sd_path) = ps.sdcard_file_path.as_ref() else {
            self.session_source_path = None;
            self.session_rel_path = None;
            self.session_file_size = 0;
            self.session_file_mtime = 0.0;
            return;
        };
        let real_root =
            fs::canonicalize(&ps.sdcard_root).unwrap_or_else(|_| ps.sdcard_root.clone());
        let real_file = fs::canonicalize(sd_path).unwrap_or_else(|_| sd_path.clone());
        let rel_path = real_file
            .strip_prefix(&real_root)
            .unwrap_or(&real_file)
            .to_string_lossy()
            .replace('\\', "/");
        match fs::metadata(&real_file) {
            Ok(meta) => {
                self.session_source_path = Some(sd_path.clone());
                self.session_rel_path = Some(rel_path);
                self.session_file_size = meta.len();
                self.session_file_mtime = Self::file_mtime_secs(&meta);
            }
            Err(_) => {
                self.session_source_path = None;
                self.session_rel_path = None;
                self.session_file_size = 0;
                self.session_file_mtime = 0.0;
            }
        }
    }

    pub fn is_available(&self) -> bool {
        self.offered && self.journal.is_some() && !self.resuming
    }

    pub fn read_journal(&self) -> Option<PlrJournal> {
        self.flush_pending_writes();
        let bytes = fs::read(&self.cfg.state_path).ok()?;
        let val: Value = serde_json::from_slice(&bytes).ok()?;
        if val.get("version").and_then(Value::as_u64) != Some(1) {
            return None;
        }
        serde_json::from_value::<PlrJournal>(val).ok()
    }

    pub fn write_journal(&self, journal: &PlrJournal) -> Result<(), String> {
        if self.use_async_writer {
            if let Some(ref writer) = self.async_writer {
                writer.enqueue(PlrWorkerOp::Write {
                    path: self.cfg.state_path.clone(),
                    journal: journal.clone(),
                });
                return Ok(());
            }
        }
        let val = serde_json::to_value(journal).map_err(|e| e.to_string())?;
        write_json_atomic(&self.cfg.state_path, &val, false)
    }

    pub fn delete_journal(&mut self) {
        if self.use_async_writer {
            if let Some(ref writer) = self.async_writer {
                writer.enqueue(PlrWorkerOp::Delete {
                    path: self.cfg.state_path.clone(),
                });
                self.journal = None;
                self.offered = false;
                return;
            }
        }
        let _ = fs::remove_file(&self.cfg.state_path);
        let _ = fs::remove_file(plr_tmp_path(&self.cfg.state_path));
        self.journal = None;
        self.offered = false;
    }

    pub fn on_ready(&mut self, host: &mut dyn HostAdapter) {
        self.journal = self.read_journal();
        self.offered = self.journal.is_some();
        if let Some(j) = &self.journal {
            host.respond_info(&format!(
                "Power-loss recovery: {} stopped at Z{:.2}. PLR_RESUME CONFIRM=1 carries on from there (bed clear around the part, filament loaded); PLR_DISCARD forgets it.",
                j.file.path, j.gcode.last_position[2]
            ));
        }
    }

    pub fn is_plain_move_line(line: &str) -> bool {
        let trimmed = line.trim_start();
        let bytes = trimmed.as_bytes();
        if bytes.len() < 2 {
            return false;
        }
        let g = bytes[0].to_ascii_uppercase();
        let d = bytes[1];
        if g != b'G' || !matches!(d, b'0' | b'1' | b'2' | b'3') {
            return false;
        }
        !bytes.get(2).map(|b| b.is_ascii_digit()).unwrap_or(false)
    }

    /// Record a candidate move checkpoint right after `virtual_sdcard` runs a `G0..G3` line.
    pub fn after_line(&mut self, host: &dyn HostAdapter, line: &str) {
        if !self.cfg.enabled || self.session.is_none() || self.resuming {
            return;
        }
        if !Self::is_plain_move_line(line) {
            return;
        }
        let now = host.monotonic();
        if (now - self.last_note) < self.cfg.candidate_interval {
            return;
        }
        self.last_note = now;
        let ps = host.print_state();
        let th = host.toolhead_state();
        let id = self.next_candidate_id;
        self.next_candidate_id += 1;
        let cand = PlrCandidate {
            id,
            file_position: ps.next_file_position,
            done_by: th.print_time + self.cfg.mature_margin,
            gcode: PlrGcodeState {
                absolute_coord: th.absolute_coord,
                absolute_extrude: th.absolute_extrude,
                base_position: th.base_position,
                last_position: th.gcode_position,
                homing_position: th.homing_position,
                speed: th.speed,
                speed_factor: th.speed_factor,
                extrude_factor: th.extrude_factor,
                extra: BTreeMap::new(),
            },
        };
        self.max_z = self.max_z.max(th.gcode_position[2]);
        self.candidates.push(cand);
        if self.candidates.len() > 200 {
            let drop_n = self.candidates.len() - 200;
            self.candidates.drain(..drop_n);
        }
        self.promote(th.estimated_print_time);
    }

    fn promote(&mut self, estimated_print_time: f64) {
        while let Some(front) = self.candidates.first() {
            if front.done_by <= estimated_print_time {
                self.safe = Some(self.candidates.remove(0));
            } else {
                break;
            }
        }
    }

    fn file_mtime_secs(meta: &fs::Metadata) -> f64 {
        meta.modified()
            .ok()
            .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
            .map(|d| d.as_secs_f64())
            .unwrap_or(0.0)
    }

    /// Periodic print follower (`_follow`): promotes matured candidates, writes atomic journal
    /// checkpoints, deletes journal on clean finish/cancel, and retains journal on MCU shutdown.
    pub fn follow(
        &mut self,
        host: &dyn HostAdapter,
        cfs_slot: Option<String>,
        z_frame: Option<PlrZFrame>,
        z_tilt_adjustments: Option<Vec<f64>>,
        mesh: Option<Value>,
    ) -> Result<(), String> {
        if !self.cfg.enabled {
            return Ok(());
        }
        let now = host.monotonic();
        let ps = host.print_state();
        let prev = self.was_state.replace(ps.state.clone());

        if ps.state == "printing" && prev.as_deref() != Some("printing") {
            self.offered = false;
            if self.resuming {
                self.resuming = false;
                if self.session_rel_path.is_none()
                    || self.session_source_path.as_ref() != ps.sdcard_file_path.as_ref()
                {
                    self.cache_session_file_meta(&ps);
                }
            } else if prev.as_deref() != Some("paused") {
                self.delete_journal();
                self.session_counter += 1;
                self.session = Some(format!(
                    "plr-{:x}-{}",
                    (host.wall_time() * 1000.0) as u64,
                    self.session_counter
                ));
                self.candidates.clear();
                self.safe = None;
                self.last_written_id = None;
                self.max_z = 0.0;
                self.clear_session_cache();
                self.cache_session_file_meta(&ps);
            }
        }

        let was_active = matches!(prev.as_deref(), Some("printing" | "paused"));
        let ended_cleanly = matches!(ps.state.as_str(), "complete" | "cancelled" | "standby")
            || (ps.state == "error" && !ps.is_shutdown);
        if was_active && ended_cleanly {
            self.delete_journal();
            self.session = None;
            self.clear_session_cache();
            return Ok(());
        }

        if ps.state == "printing" && (!self.session_mesh_loaded || mesh.is_some()) {
            self.session_mesh = mesh;
            self.session_mesh_loaded = true;
        }

        if ps.state != "printing" || self.session.is_none() || !ps.sdcard_is_active {
            return Ok(());
        }

        let th = host.toolhead_state();
        self.promote(th.estimated_print_time);
        let Some(safe) = self.safe.clone() else {
            return Ok(());
        };
        if self.last_written_id == Some(safe.id)
            || (now - self.last_write_time) < self.cfg.checkpoint_interval
        {
            return Ok(());
        }

        let Some(sd_path) = ps.sdcard_file_path.as_ref() else {
            return Ok(());
        };
        if self.session_rel_path.is_none() || self.session_source_path.as_ref() != Some(sd_path) {
            self.cache_session_file_meta(&ps);
        }
        let Some(rel_path) = self.session_rel_path.clone() else {
            return Err(format!("stat {}: missing file metadata", sd_path.display()));
        };

        let mut heaters = BTreeMap::new();
        heaters.insert("extruder".into(), th.extruder_target);
        heaters.insert("heater_bed".into(), th.bed_target);
        heaters.insert("heater_generic chamber_heater".into(), th.chamber_target);

        let mut fans = BTreeMap::new();
        for fname in ["fan", "fan_generic auxiliary_fan", "fan_generic exhaust_fan"] {
            if let Some(fr) = host.fan_state(fname) {
                fans.insert(fname.into(), fr.speed);
            }
        }

        let chamber_fan = host
            .chamber_fan_state()
            .map(|(target, manual)| json!({"target": target, "manual": manual}));

        let journal = PlrJournal {
            version: 1,
            session: self.session.clone().unwrap_or_default(),
            saved_at: host.wall_time(),
            file: PlrFileMeta {
                path: rel_path,
                size: self.session_file_size,
                mtime: self.session_file_mtime,
                position: safe.file_position,
                extra: BTreeMap::new(),
            },
            gcode: safe.gcode,
            max_z: self.max_z,
            heaters,
            fans,
            chamber_fan,
            pressure_advance: [th.pressure_advance, th.smooth_time],
            limits: [
                th.max_velocity,
                th.max_accel,
                th.minimum_cruise_ratio,
                th.square_corner_velocity,
            ],
            mesh: self.session_mesh.clone(),
            excluded: ps.excluded_objects,
            cfs_slot,
            z_tilt_adjustments,
            z_frame,
            extra: BTreeMap::new(),
        };
        self.write_journal(&journal)?;
        self.journal = Some(journal);
        self.last_written_id = Some(safe.id);
        self.last_write_time = now;
        self.checkpoints += 1;
        Ok(())
    }

    pub fn validate(
        &self,
        host: &dyn HostAdapter,
        journal: &PlrJournal,
        z_align_retract_dist: f64,
    ) -> Result<String, String> {
        let ps = host.print_state();
        if ps.state == "printing" || ps.state == "paused" {
            return Err("a print is running".to_string());
        }
        let root = fs::canonicalize(&ps.sdcard_root)
            .map_err(|_| "G-code folder does not exist".to_string())?;
        let candidate_path = root.join(&journal.file.path);
        let real_path = fs::canonicalize(&candidate_path)
            .map_err(|_| format!("{} is gone", journal.file.path))?;
        if !real_path.starts_with(&root) {
            return Err("the saved file is outside the G-code folder".to_string());
        }
        let meta = fs::metadata(&real_path)
            .map_err(|_| format!("{} is gone", journal.file.path))?;
        let cur_mtime = Self::file_mtime_secs(&meta);
        if meta.len() != journal.file.size || (cur_mtime - journal.file.mtime).abs() > 1.0 {
            return Err(format!("{} has changed since the print", journal.file.path));
        }
        if journal.file.position == 0 || journal.file.position > meta.len() {
            return Err(format!("bad file position {}", journal.file.position));
        }
        for arr in [
            &journal.gcode.last_position,
            &journal.gcode.base_position,
            &journal.gcode.homing_position,
        ] {
            if !arr.iter().all(|v| v.is_finite()) {
                return Err("bad saved coordinates".to_string());
            }
        }
        let ext_target = journal.heaters.get("extruder").copied().unwrap_or(0.0);
        if ext_target < 150.0 {
            return Err("the nozzle was not at print temperature".to_string());
        }
        let frame = journal
            .z_frame
            .as_ref()
            .filter(|f| !f.motors.is_empty())
            .ok_or_else(|| {
                "no Z reference was saved (the print did not start from the bottom switches in that session)"
                    .to_string()
            })?;
        Self::check_height(journal, frame, z_align_retract_dist)?;
        Ok(journal.file.path.clone())
    }

    pub fn check_height(
        journal: &PlrJournal,
        frame: &PlrZFrame,
        retract_dist: f64,
    ) -> Result<(), String> {
        if retract_dist <= 0.0 || frame.motors.is_empty() {
            return Ok(());
        }
        let sum: f64 = frame.motors.values().sum();
        let avg = sum / frame.motors.len() as f64;
        let limit = avg - retract_dist - PLR_HEIGHT_MARGIN;
        let tallest = journal.gcode.last_position[2].max(journal.max_z);
        if tallest > limit {
            return Err(format!(
                "the part is {tallest:.1} mm tall and the Z reference would push it into the nozzle above {limit:.1} mm"
            ));
        }
        Ok(())
    }

    /// Compute restored print-frame Z coordinate from bottom-switch endstop and saved `PlrZFrame`.
    pub fn compute_restored_z(
        current_z: f64,
        motor_names: &[&str],
        frame: &PlrZFrame,
        z_tilt_adjustments: Option<&[f64]>,
        tilt_warn: f64,
        resume_z_offset: f64,
    ) -> Result<(f64, Option<String>), String> {
        if motor_names.len() != frame.motors.len()
            || motor_names.iter().any(|&n| !frame.motors.contains_key(n))
        {
            return Err("the Z motors differ from the saved ones".to_string());
        }
        let mut warn = None;
        let mut new_z = if let Some(adjs) =
            z_tilt_adjustments.filter(|a| a.len() == motor_names.len())
        {
            let shifts: Vec<f64> = motor_names
                .iter()
                .zip(adjs.iter())
                .map(|(&n, &adj)| frame.motors[n] - (frame.position_endstop - adj))
                .collect();
            let max_s = shifts.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let min_s = shifts.iter().copied().fold(f64::INFINITY, f64::min);
            let residual = max_s - min_s;
            if residual > tilt_warn {
                warn = Some(format!(
                    "Power-loss recovery: Z motor residual {residual:.3} mm after reapplying saved Z tilt; watch the first layer."
                ));
            }
            current_z + shifts.iter().sum::<f64>() / shifts.len() as f64
        } else {
            let offsets: Vec<f64> = motor_names.iter().map(|&n| frame.motors[n]).collect();
            let max_o = offsets.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let min_o = offsets.iter().copied().fold(f64::INFINITY, f64::min);
            let spread = max_o - min_o;
            if spread > tilt_warn {
                warn = Some(format!(
                    "Power-loss recovery: the Z motors were {spread:.3} mm apart in the print (Z tilt); the resume uses their average. Watch the first layer."
                ));
            }
            let bottom_in_print = offsets.iter().sum::<f64>() / offsets.len() as f64;
            current_z - frame.position_endstop + bottom_in_print
        };
        if resume_z_offset != 0.0 {
            new_z -= resume_z_offset;
        }
        Ok((new_z, warn))
    }

    pub fn cmd_plr_status(&mut self, host: &mut dyn HostAdapter) {
        if self.journal.is_none() {
            self.journal = self.read_journal();
        }
        let Some(j) = &self.journal else {
            host.respond_info(&format!(
                "Power-loss recovery: {}, no interrupted print ({} checkpoints this session)",
                if self.cfg.enabled { "on" } else { "off" },
                self.checkpoints
            ));
            return;
        };
        let g = j.gcode.last_position;
        host.respond_info(&format!(
            "Power-loss recovery: {} at byte {} of {}, X{:.1} Y{:.1} Z{:.2}, slot {}, saved {:.0}",
            j.file.path,
            j.file.position,
            j.file.size,
            g[0],
            g[1],
            g[2],
            j.cfs_slot.as_deref().unwrap_or("-"),
            j.saved_at
        ));
    }

    pub fn cmd_plr_discard(&mut self, host: &mut dyn HostAdapter) {
        self.delete_journal();
        host.respond_info("Power-loss recovery: interrupted print forgotten");
    }

    pub fn cmd_plr_resume(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
        cfs_fitted: bool,
        purge_min_z: f64,
        z_motor_names: &[&str],
        z_align_retract_dist: f64,
    ) -> Result<(), String> {
        if gcmd.get_i64("CONFIRM", Some(0))?.unwrap_or(0) != 1 {
            return Err(
                "PLR_RESUME moves the bed and heats up: check the part is still stuck down and nothing is on the bed around it, then PLR_RESUME CONFIRM=1"
                    .to_string(),
            );
        }
        if self.journal.is_none() {
            self.journal = self.read_journal();
        }
        let journal = self
            .journal
            .clone()
            .ok_or_else(|| "No interrupted print to resume".to_string())?;
        let path = self
            .validate(host, &journal, z_align_retract_dist)
            .map_err(|e| format!("Cannot resume: {e}"))?;

        let restore_res = (|| -> Result<(), String> {
            let saved = journal.gcode.last_position;
            let nozzle = journal.heaters.get("extruder").copied().unwrap_or(0.0);
            let bed = journal.heaters.get("heater_bed").copied().unwrap_or(0.0);
            let chamber = journal
                .heaters
                .get("heater_generic chamber_heater")
                .copied()
                .unwrap_or(0.0);

            host.run_gcode("M107\nM220 S100\nM221 S100\nG90\nM83")?;
            if chamber > 40.0 {
                host.run_gcode(&format!("CHAMBER_HEAT TARGET={chamber:.1}"))?;
            }
            if let Some(cf) = &journal.chamber_fan {
                let cf_target = cf.get("target").and_then(Value::as_f64).unwrap_or(0.0);
                if cf_target > 0.0 {
                    host.run_gcode(&format!("M141 S{cf_target:.1}"))?;
                }
                let cf_manual = cf
                    .get("manual")
                    .and_then(|v| {
                        v.as_i64()
                            .or_else(|| v.as_bool().map(i64::from))
                            .or_else(|| v.as_f64().map(|f| f.round() as i64))
                    })
                    .unwrap_or(0);
                if cf_manual != 0 {
                    host.run_gcode(
                        "SET_GCODE_VARIABLE MACRO=_CHAMBER_FAN VARIABLE=manual VALUE=1",
                    )?;
                }
            }
            if bed > 0.0 {
                host.respond_info("Power-loss recovery: heating the bed");
                host.run_gcode(&format!("M190 S{bed:.1}"))?;
            }
            host.respond_info(&format!(
                "Power-loss recovery: heating the nozzle to {nozzle:.0}C to free it from the part"
            ));
            host.run_gcode(&format!("M109 S{nozzle:.1}"))?;
            host.respond_info("Power-loss recovery: Z from the bottom switches");
            host.run_gcode("KZ_ALIGN_BOTTOM CONFIRM=1")?;
            host.run_gcode(&format!(
                "M104 S{:.1}",
                nozzle.min(self.cfg.nozzle_standby)
            ))?;

            if journal.z_tilt_adjustments.is_some() {
                host.respond_info("Power-loss recovery: reapplying saved Z tilt");
                host.run_gcode("Z_TILT_APPLY_SAVED")?;
            }
            let frame = journal.z_frame.as_ref().unwrap();
            let cur_z = host.toolhead_state().position[2];
            let (restored_z, warn_opt) = Self::compute_restored_z(
                cur_z,
                z_motor_names,
                frame,
                journal.z_tilt_adjustments.as_deref(),
                self.cfg.tilt_warn,
                self.cfg.resume_z_offset,
            )?;
            if let Some(w) = warn_opt {
                host.respond_info(&w);
            }
            host.set_toolhead_z_position(restored_z);

            host.run_gcode("G28 X Y")?;
            host.restore_bed_mesh(journal.mesh.as_ref())?;
            let axis_max_z = host.toolhead_state().axis_maximum[2];
            let clear_z = (saved[2].max(journal.max_z) + self.cfg.recovery_lift)
                .max(purge_min_z)
                .min(axis_max_z);
            host.run_gcode("CFS_PURGE_POSITION CONFIRM=1")?;
            host.run_gcode(&format!(
                "G90\nG1 Z{clear_z:.3} F{:.1}",
                self.cfg.z_speed * 60.0
            ))?;
            host.respond_info(&format!(
                "Power-loss recovery: heating the nozzle to {nozzle:.0}C"
            ));
            host.run_gcode(&format!("M109 S{nozzle:.1}"))?;
            if cfs_fitted {
                if let Some(slot) = &journal.cfs_slot {
                    host.run_gcode(&format!("CFS_CHANGE_SLOT SLOT={slot} CONFIRM=1"))?;
                } else if self.cfg.prime_length > 0.0 {
                    host.run_gcode(&format!(
                        "M83\nG1 E{:.1} F180\nM400",
                        self.cfg.prime_length
                    ))?;
                }
            } else if self.cfg.prime_length > 0.0 {
                host.run_gcode(&format!(
                    "M83\nG1 E{:.1} F180\nM400",
                    self.cfg.prime_length
                ))?;
            }
            host.run_gcode(&format!(
                "G90\nG1 Z{clear_z:.3} F{:.1}",
                self.cfg.z_speed * 60.0
            ))?;
            host.run_gcode(&format!(
                "SET_PRESSURE_ADVANCE ADVANCE={:.6} SMOOTH_TIME={:.6}",
                journal.pressure_advance[0], journal.pressure_advance[1]
            ))?;
            host.run_gcode(&format!(
                "SET_VELOCITY_LIMIT VELOCITY={:.3} ACCEL={:.3} MINIMUM_CRUISE_RATIO={:.3} SQUARE_CORNER_VELOCITY={:.3}",
                journal.limits[0], journal.limits[1], journal.limits[2], journal.limits[3]
            ))?;
            host.run_gcode(&format!(
                "G1 X{:.3} Y{:.3} F{:.1}\nG1 Z{:.3} F{:.1}\nM400",
                saved[0],
                saved[1],
                self.cfg.travel_speed * 60.0,
                saved[2],
                self.cfg.z_speed * 60.0
            ))?;
            host.restore_gcode_move_state(&journal.gcode)?;
            for (fname, &spd) in &journal.fans {
                if fname == "fan" {
                    host.run_gcode(&format!("M106 S{}", (spd * 255.0).round() as i64))?;
                } else {
                    let short = fname.split_whitespace().last().unwrap_or(fname.as_str());
                    host.run_gcode(&format!("SET_FAN_SPEED FAN={short} SPEED={spd:.3}"))?;
                }
            }
            if host.has_extruder_fan_pin() {
                host.run_gcode("SET_PIN PIN=extruder_fan VALUE=1")?;
            }
            Ok(())
        })();

        if let Err(e) = restore_res {
            self.last_error = e.chars().take(200).collect();
            let _ = host.run_gcode("M104 S0");
            return Err(format!(
                "Resume stopped: {e}. The journal is kept: sort it out and PLR_RESUME CONFIRM=1 again, or PLR_DISCARD."
            ));
        }

        self.resuming = true;
        self.offered = false;
        self.session = Some(journal.session.clone());
        self.max_z = journal.max_z;
        self.candidates.clear();
        self.safe = None;
        self.last_written_id = None;
        host.run_gcode(&format!("M23 {path}"))?;
        host.run_gcode(&format!("M26 S{}", journal.file.position))?;
        for obj in &journal.excluded {
            host.run_gcode(&format!("EXCLUDE_OBJECT NAME={obj}"))?;
        }
        host.respond_info(&format!("Power-loss recovery: carrying on with {path}"));
        host.run_gcode("M24")
    }

    pub fn get_status(&self) -> Value {
        let available = self.is_available();
        let (filename, z, saved_at) = match &self.journal {
            Some(j) if available => (
                j.file.path.clone(),
                round2(j.gcode.last_position[2]),
                j.saved_at,
            ),
            _ => (String::new(), 0.0, 0.0),
        };
        json!({
            "enabled": self.cfg.enabled,
            "available": available,
            "filename": filename,
            "z": z,
            "saved_at": saved_at,
            "checkpoints": self.checkpoints,
            "last_error": self.last_error,
        })
    }
}

// --- 3.3: `HarkSafety` & `FanFeedback` (`k2-extras/hark_safety.py`, `k2-extras/fan_feedback.py`) ---

pub const SAFETY_HOMING_STALE_S: f64 = 120.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SafetyAction {
    Cancel,
    Pause,
    Log,
}

impl SafetyAction {
    pub fn parse(raw: &str, key: &str) -> Result<Self, String> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "cancel" => Ok(Self::Cancel),
            "pause" => Ok(Self::Pause),
            "log" => Ok(Self::Log),
            _ => Err(format!(
                "hark_safety: {key}={raw:?} must be cancel, pause, or log"
            )),
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Cancel => "cancel",
            Self::Pause => "pause",
            Self::Log => "log",
        }
    }
}

#[derive(Debug, Clone)]
pub struct HarkSafetyConfig {
    pub poll_interval: f64,
    pub fan_fail_time: f64,
    pub fan_spinup_time: f64,
    pub part_fan_min: f64,
    pub hotend_fan_min: f64,
    pub motor_fail_count: u32,
    pub start_grace: f64,
    pub fan_action: SafetyAction,
    pub xy_action: SafetyAction,
    pub e_action: SafetyAction,
    pub e_addr: Option<u8>,
}

impl Default for HarkSafetyConfig {
    fn default() -> Self {
        Self {
            poll_interval: 3.0,
            fan_fail_time: 15.0,
            fan_spinup_time: 10.0,
            part_fan_min: 0.3,
            hotend_fan_min: 0.99,
            motor_fail_count: 2,
            start_grace: 10.0,
            fan_action: SafetyAction::Pause,
            xy_action: SafetyAction::Cancel,
            e_action: SafetyAction::Pause,
            e_addr: None,
        }
    }
}

impl HarkSafetyConfig {
    pub fn from_klipper_config(cfg: &crate::config::KlipperConfig) -> Result<Self, String> {
        const SEC: &str = "hark_safety";
        if !cfg.has_section(SEC) {
            return Ok(Self::default());
        }
        let poll_interval = check_f64_range(
            SEC,
            "poll_interval",
            cfg.get_f64_or(SEC, "poll_interval", 3.0)
                .map_err(|e| e.to_string())?,
            None,
            Some(0.5),
            None,
        )?;
        let fan_fail_time = check_f64_range(
            SEC,
            "fan_fail_time",
            cfg.get_f64_or(SEC, "fan_fail_time", 15.0)
                .map_err(|e| e.to_string())?,
            None,
            Some(3.0),
            None,
        )?;
        let fan_spinup_time = check_f64_range(
            SEC,
            "fan_spinup_time",
            cfg.get_f64_or(SEC, "fan_spinup_time", 10.0)
                .map_err(|e| e.to_string())?,
            Some(0.0),
            None,
            None,
        )?;
        let part_fan_min = check_f64_range(
            SEC,
            "part_fan_min",
            cfg.get_f64_or(SEC, "part_fan_min", 0.3)
                .map_err(|e| e.to_string())?,
            Some(0.0),
            None,
            Some(1.0),
        )?;
        let hotend_fan_min = check_f64_range(
            SEC,
            "hotend_fan_min",
            cfg.get_f64_or(SEC, "hotend_fan_min", 0.99)
                .map_err(|e| e.to_string())?,
            Some(0.0),
            None,
            Some(1.0),
        )?;
        let mfc = cfg
            .get_int_or(SEC, "motor_fail_count", 2)
            .map_err(|e| e.to_string())?;
        if mfc < 1 {
            return Err("hark_safety: motor_fail_count must be >= 1".to_string());
        }
        let motor_fail_count = u32::try_from(mfc)
            .map_err(|_| format!("hark_safety: motor_fail_count {mfc} out of range"))?;
        let start_grace = check_f64_range(
            SEC,
            "start_grace",
            cfg.get_f64_or(SEC, "start_grace", 10.0)
                .map_err(|e| e.to_string())?,
            Some(0.0),
            None,
            None,
        )?;
        let fan_action =
            SafetyAction::parse(&cfg.get_str_or(SEC, "fan_action", "pause"), "fan_action")?;
        let xy_action =
            SafetyAction::parse(&cfg.get_str_or(SEC, "xy_action", "cancel"), "xy_action")?;
        let e_action =
            SafetyAction::parse(&cfg.get_str_or(SEC, "e_action", "pause"), "e_action")?;
        let e_addr = match cfg.get_raw(SEC, "e_addr") {
            Some(raw) if !raw.trim().is_empty() => {
                let parsed = parse_int_auto(raw.trim())?;
                Some(
                    u8::try_from(parsed)
                        .map_err(|_| format!("hark_safety: e_addr {parsed} out of range 0..255"))?,
                )
            }
            _ => None,
        };
        Ok(Self {
            poll_interval,
            fan_fail_time,
            fan_spinup_time,
            part_fan_min,
            hotend_fan_min,
            motor_fail_count,
            start_grace,
            fan_action,
            xy_action,
            e_action,
            e_addr,
        })
    }
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct SafetyFanSample {
    pub on: bool,
    pub tach: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct SafetyMotorSample {
    pub status: u8,
    pub raw: String,
    pub errors: Vec<String>,
    pub warnings: Vec<String>,
    pub summary: String,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct SafetyFastSnapshot {
    pub tripped: bool,
    pub last_event: Option<Arc<str>>,
    pub fans: BTreeMap<String, SafetyFanSample>,
    pub motors: BTreeMap<String, Option<SafetyMotorSample>>,
}

impl SafetyFastSnapshot {
    pub fn to_json(&self) -> Value {
        let mut fans_map = Map::new();
        for (k, f) in &self.fans {
            fans_map.insert(k.clone(), json!({ "on": f.on, "tach": f.tach }));
        }
        let mut motors_map = Map::new();
        for (k, m_opt) in &self.motors {
            match m_opt {
                None => {
                    motors_map.insert(k.clone(), Value::Null);
                }
                Some(m) => {
                    motors_map.insert(
                        k.clone(),
                        json!({
                            "status": m.status,
                            "raw": m.raw,
                            "errors": m.errors,
                            "warnings": m.warnings,
                            "summary": m.summary,
                        }),
                    );
                }
            }
        }
        json!({
            "tripped": self.tripped,
            "last_event": self.last_event.as_deref(),
            "fans": Value::Object(fans_map),
            "motors": Value::Object(motors_map),
        })
    }
}

pub struct HarkSafety {
    pub cfg: HarkSafetyConfig,
    pub tripped: bool,
    was_printing: bool,
    watch_from: f64,
    pub homing: u32,
    pub homing_changed: f64,
    need_clear: bool,
    fan_on_since: FxHashMap<String, f64>,
    fan_zero_since: FxHashMap<String, f64>,
    motor_bad: FxHashMap<String, u32>,
    motor_warned: FxHashMap<String, Vec<String>>,
    pub last_fans: BTreeMap<String, SafetyFanSample>,
    pub last_motors: BTreeMap<String, Option<SafetyMotorSample>>,
    pub last_event: Option<String>,
}

impl HarkSafety {
    pub fn new(cfg: HarkSafetyConfig) -> Self {
        Self {
            cfg,
            tripped: false,
            was_printing: false,
            watch_from: 0.0,
            homing: 0,
            homing_changed: -1e9,
            need_clear: false,
            fan_on_since: FxHashMap::default(),
            fan_zero_since: FxHashMap::default(),
            motor_bad: FxHashMap::default(),
            motor_warned: FxHashMap::default(),
            last_fans: BTreeMap::new(),
            last_motors: BTreeMap::new(),
            last_event: None,
        }
    }

    pub fn homing_begin(&mut self, now: f64) {
        self.homing += 1;
        self.homing_changed = now;
    }

    pub fn homing_end(&mut self, now: f64) {
        self.homing = self.homing.saturating_sub(1);
        self.homing_changed = now;
    }

    pub fn motors_off(&mut self, now: f64) {
        self.homing = 0;
        self.homing_changed = now;
    }

    pub fn bus_quiet(&mut self, now: f64, bus: &K2MotorBus) -> bool {
        if self.homing > 0 && (now - self.homing_changed) > SAFETY_HOMING_STALE_S {
            self.homing = 0;
        }
        let changed = self.homing_changed.max(bus.stall_changed);
        bus.stall_armed || self.homing > 0 || (now - changed) < 2.0 * self.cfg.poll_interval
    }

    /// Periodic print safety poll (`_poll`): clears stale faults at print start, checks hotend
    /// (`>=99%`) & part (`>=30%`) fan tachometers, and checks closed-loop motor protection codes.
    pub fn poll(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
    ) {
        let now = host.monotonic();
        let printing = host.print_state().state == "printing";
        if printing && !self.was_printing {
            self.need_clear = true;
            self.watch_from = now + self.cfg.start_grace;
            self.tripped = false;
            self.fan_on_since.clear();
            self.fan_zero_since.clear();
            self.motor_bad.clear();
            self.motor_warned.clear();
        }
        self.was_printing = printing;
        let quiet = self.bus_quiet(now, bus);
        if printing && self.need_clear && !quiet {
            self.need_clear = false;
            self.clear_motor_errors(host, bus, transport);
        }
        if printing && !self.tripped && now >= self.watch_from {
            self.check_fans(host, now);
            if !self.tripped && !quiet && !self.need_clear {
                self.check_motors(host, bus, transport);
            }
        }
    }

    fn check_fans(&mut self, host: &mut dyn HostAdapter, now: f64) {
        self.last_fans.clear();
        let specs = [
            (
                "hotend fan",
                "heater_fan hotend_fan",
                self.cfg.hotend_fan_min,
            ),
            ("part fan", "fan", self.cfg.part_fan_min),
        ];
        let mut expected = Vec::new();
        for (label, obj_name, min_spd) in specs {
            let Some(fr) = host.fan_state(obj_name) else {
                continue;
            };
            let Some(rpm) = fr.rpm else {
                continue;
            };
            let on = fr.speed >= min_spd;
            self.last_fans
                .insert(label.into(), SafetyFanSample { on, tach: rpm });
            expected.push((label, on, rpm));
        }
        for (label, on, rpm) in expected {
            if !on {
                self.fan_on_since.remove(label);
                self.fan_zero_since.remove(label);
                continue;
            }
            let since = *self.fan_on_since.entry(label.into()).or_insert(now);
            if (now - since) < self.cfg.fan_spinup_time || rpm > 0.0 {
                self.fan_zero_since.remove(label);
                continue;
            }
            let zero = *self.fan_zero_since.entry(label.into()).or_insert(now);
            if (now - zero) >= self.cfg.fan_fail_time {
                self.trip(
                    host,
                    self.cfg.fan_action,
                    &format!(
                        "the {label} is switched on but has not turned for {:.0} s",
                        now - zero
                    ),
                    label == "hotend fan",
                );
                return;
            }
        }
    }

    fn query_motor_status(
        &self,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        name: &str,
    ) -> Option<FaultRecord> {
        if name == "e" && !transport.has_e_bridge() {
            return None;
        }
        let addr_ov = if name == "e" { self.cfg.e_addr } else { None };
        bus.query_protection(transport, name, addr_ov).ok().flatten()
    }

    fn note_motor_status(&mut self, name: &str, rec_opt: Option<&FaultRecord>) {
        match rec_opt {
            None => {
                self.last_motors.insert(name.into(), None);
            }
            Some(rec) => {
                self.last_motors.insert(
                    name.into(),
                    Some(SafetyMotorSample {
                        status: rec.detail.status,
                        raw: rec.raw_hex.clone(),
                        errors: rec.detail.errors.clone(),
                        warnings: rec.detail.warnings.clone(),
                        summary: describe_protection(&rec.detail),
                    }),
                );
            }
        }
    }

    fn check_motors(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
    ) {
        let names = bus.motor_names(transport.has_e_bridge());
        let mon_snap = transport.get_monitor_typed();
        let max_fault_age_ms = ((self.cfg.poll_interval.max(0.5) * 3.0) * 1000.0) as u64;
        for name in names {
            let rec_opt = if name != "e" {
                let from_mon = mon_snap.as_ref().and_then(|ms| {
                    if !ms.enabled || ms.fault_interval_ms == 0 || ms.quiet {
                        return None;
                    }
                    let entry = ms.motors.get(&name)?;
                    if entry.protection_failures > 0 {
                        return None;
                    }
                    let p = entry.protection.as_ref()?;
                    if p.age_ms > max_fault_age_ms {
                        return None;
                    }
                    let rec = FaultRecord {
                        detail: ProtectionDetail {
                            status: p.status,
                            stalled: p.stalled,
                            faulted: p.faulted,
                            warned: p.warned,
                            error_code: p.error_code,
                            warning_code: p.warning_code,
                            errors: p.errors.clone(),
                            warnings: p.warnings.clone(),
                            has_error: p.has_error,
                        },
                        raw_hex: p.raw.clone(),
                    };
                    bus.last_faults
                        .insert(name.to_ascii_lowercase(), rec.clone());
                    Some(rec)
                });
                match from_mon {
                    Some(r) => Some(r),
                    None => self.query_motor_status(bus, transport, &name),
                }
            } else {
                self.query_motor_status(bus, transport, &name)
            };
            self.note_motor_status(&name, rec_opt.as_ref());
            let Some(rec) = rec_opt else {
                // Never trip on a missing or corrupted reply!
                continue;
            };
            if rec.detail.has_error {
                let bad = self.motor_bad.get(&name).copied().unwrap_or(0) + 1;
                self.motor_bad.insert(name.clone(), bad);
                if bad >= self.cfg.motor_fail_count {
                    let what = rec.detail.errors.join(", ");
                    if name == "e" {
                        self.trip(
                            host,
                            self.cfg.e_action,
                            &format!(
                                "the extruder motor reports {what} ({}): likely a clog or jam",
                                rec.raw_hex
                            ),
                            false,
                        );
                    } else {
                        self.trip(
                            host,
                            self.cfg.xy_action,
                            &format!(
                                "the {} motor reports {what} ({}): stall, collision or driver error",
                                name.to_ascii_uppercase(),
                                rec.raw_hex
                            ),
                            false,
                        );
                    }
                    return;
                }
                continue;
            }
            self.motor_bad.insert(name.clone(), 0);
            self.warn_motor(host, &name, &rec);
        }
    }

    fn warn_motor(&mut self, host: &mut dyn HostAdapter, name: &str, rec: &FaultRecord) {
        let flags: Vec<String> = if !rec.detail.warnings.is_empty() {
            rec.detail.warnings.clone()
        } else if rec.detail.status != 0 {
            vec![describe_protection(&rec.detail)]
        } else {
            Vec::new()
        };
        if self.motor_warned.get(name) == Some(&flags) {
            return;
        }
        self.motor_warned.insert(name.to_string(), flags.clone());
        if flags.is_empty() || rec.detail.warnings.is_empty() {
            return;
        }
        let label = if name == "e" {
            "extruder".to_string()
        } else {
            name.to_ascii_uppercase()
        };
        host.respond_info(&format!(
            "Safety watch warning: {label} motor reports {} ({}); the print carries on",
            flags.join(", "),
            rec.raw_hex
        ));
    }

    fn clear_motor_errors(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
    ) {
        let names = bus.motor_names(transport.has_e_bridge());
        if let Ok((_, _, persistent)) = bus.recover_faults(transport, &names, true) {
            if !persistent.is_empty() {
                let msg = format!(
                    "motor error still latched after a clear at print start: {}",
                    K2MotorBus::describe_fault_map(&persistent)
                );
                self.last_event = Some(msg.clone());
                host.respond_raw(&format!("!! Safety watch: {msg}"));
            }
        }
    }

    fn trip(
        &mut self,
        host: &mut dyn HostAdapter,
        action: SafetyAction,
        why: &str,
        nozzle_off: bool,
    ) {
        self.last_event = Some(format!("{}: {why}", action.as_str()));
        if action == SafetyAction::Log {
            host.respond_info(&format!("Safety watch (log only): {why}"));
            return;
        }
        self.tripped = true;
        let (msg, script) = if action == SafetyAction::Pause {
            if nozzle_off {
                (
                    format!("Print paused by the safety watch: {why}. Nozzle heater off, Resume reheats it"),
                    "PAUSE\nM104 S0",
                )
            } else {
                (format!("Print paused by the safety watch: {why}"), "PAUSE")
            }
        } else {
            (
                format!("Print cancelled by the safety watch: {why}"),
                "CANCEL_PRINT SAFE=1\nTURN_OFF_HEATERS",
            )
        };
        host.respond_raw(&format!("!! {msg}"));
        let _ = host.run_gcode(script);
    }

    pub fn cmd_safety_status(
        &mut self,
        host: &mut dyn HostAdapter,
        bus: &mut K2MotorBus,
        transport: &mut dyn MotorBusTransport,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        if gcmd.get_i64("QUERY", Some(0))?.unwrap_or(0) == 1 {
            for name in bus.motor_names(transport.has_e_bridge()) {
                let rec = self.query_motor_status(bus, transport, &name);
                self.note_motor_status(&name, rec.as_ref());
            }
        }
        let motors = if self.last_motors.is_empty() {
            "not read".to_string()
        } else {
            self.last_motors
                .iter()
                .map(|(n, v)| match v {
                    None => format!("{} no reply", n.to_ascii_uppercase()),
                    Some(m) => format!(
                        "{} {} [{}]",
                        n.to_ascii_uppercase(),
                        m.summary,
                        m.raw
                    ),
                })
                .collect::<Vec<_>>()
                .join(", ")
        };
        host.respond_info(&format!(
            "Safety watch: fans {:?}, motors {motors}, actions fan={} xy={} e={}, last event {:?}",
            self.last_fans,
            self.cfg.fan_action.as_str(),
            self.cfg.xy_action.as_str(),
            self.cfg.e_action.as_str(),
            self.last_event
        ));
        Ok(())
    }

    pub fn cmd_safety_test(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let kind = gcmd.req_str("TYPE")?.trim().to_ascii_uppercase();
        let action = match kind.as_str() {
            "FAN" => self.cfg.fan_action,
            "XY" => self.cfg.xy_action,
            "E" => self.cfg.e_action,
            _ => return Err("TYPE must be FAN, XY or E".to_string()),
        };
        self.trip(
            host,
            action,
            &format!("SAFETY_TEST {kind} (simulated)"),
            false,
        );
        Ok(())
    }

    pub fn fast_snapshot(&self) -> SafetyFastSnapshot {
        SafetyFastSnapshot {
            tripped: self.tripped,
            last_event: self.last_event.as_deref().map(Arc::from),
            fans: self.last_fans.clone(),
            motors: self.last_motors.clone(),
        }
    }

    pub fn get_status(&self) -> Value {
        self.fast_snapshot().to_json()
    }
}

/// Creality MCU `config_fancheck` / `query_fancheck` tachometer adapter (`k2-extras/fan_feedback.py`).
#[derive(Debug, Clone)]
pub struct FanFeedback {
    pub main_fan_count: usize,
    pub print_delay_time: f64,
    pub current_delay_time: f64,
    pub cx_fan_status: BTreeMap<String, u32>,
    pub ptc_fan_speed: BTreeMap<String, u32>,
}

impl FanFeedback {
    pub fn new(main_fan_count: usize) -> Result<Self, String> {
        if !(1..=5).contains(&main_fan_count) {
            return Err("fan0_pin requires between one and five pins".to_string());
        }
        let mut cx = BTreeMap::new();
        for i in 0..5 {
            cx.insert(format!("fan{i}_speed"), 0);
        }
        Ok(Self {
            main_fan_count,
            print_delay_time: 5.0,
            current_delay_time: 2.0,
            cx_fan_status: cx,
            ptc_fan_speed: BTreeMap::new(),
        })
    }

    pub fn from_klipper_config(cfg: &crate::config::KlipperConfig) -> Result<Self, String> {
        const SEC: &str = "fan_feedback";
        if !cfg.has_section(SEC) {
            return Self::new(1);
        }
        let pins = if cfg.has_option(SEC, "fan0_pin") {
            cfg.get_str_list(SEC, "fan0_pin")
                .map_err(|e| e.to_string())?
        } else {
            Vec::new()
        };
        let count = if pins.is_empty() { 1 } else { pins.len() };
        let mut fb = Self::new(count)?;
        fb.print_delay_time = check_f64_range(
            SEC,
            "print_delay_time",
            cfg.get_f64_or(SEC, "print_delay_time", 5.0)
                .map_err(|e| e.to_string())?,
            None,
            Some(0.0),
            None,
        )?;
        fb.current_delay_time = check_f64_range(
            SEC,
            "current_delay_time",
            cfg.get_f64_or(SEC, "current_delay_time", 2.0)
                .map_err(|e| e.to_string())?,
            None,
            Some(0.0),
            None,
        )?;
        Ok(fb)
    }

    /// Format the GD32 MCU `config_fancheck` command padding up to 5 pin slots as required by firmware.
    pub fn format_config_fancheck_cmd(oid: u32, pins: &[(&str, u8)]) -> Result<String, String> {
        if pins.is_empty() || pins.len() > 5 {
            return Err("fancheck group requires 1..=5 pins".to_string());
        }
        let mut padded = pins.to_vec();
        let last = *pins.last().unwrap();
        while padded.len() < 5 {
            padded.push(last);
        }
        let mut fields = vec![format!("config_fancheck oid={oid} fan_num={}", pins.len())];
        for (idx, &(pin, pullup)) in padded.iter().enumerate() {
            fields.push(format!("fan{idx}_pin={pin} pull_up{idx}={pullup}"));
        }
        Ok(fields.join(" "))
    }

    pub fn which_fan_mask(fan_count: usize) -> u8 {
        ((1u16 << fan_count.min(5)) - 1) as u8
    }

    pub fn handle_main_result(&mut self, speeds: [u32; 5]) {
        let mut fan0_speed = speeds[0];
        if self.main_fan_count > 1 {
            let mut abnormal = false;
            for (idx, &spd) in speeds.iter().enumerate().take(self.main_fan_count) {
                self.ptc_fan_speed.insert(format!("fan{idx}_speed"), spd);
                if spd == 0 {
                    abnormal = true;
                }
            }
            if abnormal {
                fan0_speed = 0;
            }
        }
        self.cx_fan_status.insert("fan0_speed".into(), fan0_speed);
    }

    pub fn handle_nozzle_result(&mut self, fan0: u32, fan1: u32) {
        self.cx_fan_status.insert("fan1_speed".into(), fan0);
        self.cx_fan_status.insert("fan2_speed".into(), fan1);
    }

    pub fn get_cx_fan_status(&self) -> Value {
        json!(self.cx_fan_status)
    }

    pub fn cmd_query_fan_check(&self, host: &mut dyn HostAdapter) {
        host.respond_info(&format!("{:?}", self.cx_fan_status));
    }

    pub fn cmd_query_ptc_fan_check(&self, host: &mut dyn HostAdapter) {
        host.respond_info(&format!("{:?}", self.ptc_fan_speed));
    }

    pub fn get_status(&self) -> Value {
        self.get_cx_fan_status()
    }
}

// --- 3.4: `HarkFans` (`k2-extras/hark_fans.py`) ---

pub const FAN_HISTORY_LIMIT: usize = 20;

pub fn scalar_median(values: &[f64]) -> Option<f64> {
    if values.is_empty() {
        return None;
    }
    let mut sorted = values.to_vec();
    sorted.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let mid = sorted.len() / 2;
    if sorted.len() % 2 == 1 {
        Some(sorted[mid])
    } else {
        Some(0.5 * (sorted[mid - 1] + sorted[mid]))
    }
}

pub fn fan_usual_rpm(readings: &[f64], baseline_count: usize) -> Option<f64> {
    let good: Vec<f64> = readings
        .iter()
        .copied()
        .filter(|&r| r > 0.0)
        .take(baseline_count.max(1))
        .collect();
    scalar_median(&good)
}

pub fn fan_judge(rpm: f64, usual: Option<f64>, drop_warn_pct: f64) -> (&'static str, Option<f64>) {
    if rpm <= 0.0 {
        return ("stopped", None);
    }
    let Some(u) = usual.filter(|&v| v > 0.0) else {
        return ("new", None);
    };
    let under = 100.0 * (u - rpm) / u;
    let verdict = if under > drop_warn_pct { "slow" } else { "ok" };
    (verdict, Some(round1(under)))
}

pub fn fan_lowest_turning(steps: &[(f64, f64)]) -> Option<f64> {
    let mut last = None;
    for &(duty, rpm) in steps {
        if rpm <= 0.0 {
            return last;
        }
        last = Some(duty);
    }
    None
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct FanHealthRecord {
    pub rpm: Vec<f64>,
    #[serde(default, deserialize_with = "de_lenient_opt_f64")]
    pub min_duty: Option<f64>,
    pub last: Option<Value>,
    #[serde(flatten, default, skip_serializing_if = "BTreeMap::is_empty")]
    pub extra: BTreeMap<String, Value>,
}

pub struct HarkFans {
    pub path: PathBuf,
    pub part_fan_name: String,
    pub hotend_fan_name: String,
    pub spin_time: f64,
    pub drop_warn: f64,
    pub baseline_count: usize,
    pub min_margin: f64,
    pub records: BTreeMap<String, FanHealthRecord>,
}

impl HarkFans {
    pub fn open(path: impl Into<PathBuf>) -> Self {
        let path = path.into();
        let records = fs::read(&path)
            .ok()
            .and_then(|b| serde_json::from_slice::<BTreeMap<String, FanHealthRecord>>(&b).ok())
            .unwrap_or_default();
        Self {
            path,
            part_fan_name: "fan".into(),
            hotend_fan_name: "heater_fan hotend_fan".into(),
            spin_time: 3.0,
            drop_warn: 15.0,
            baseline_count: 3,
            min_margin: 2.0,
            records,
        }
    }

    pub fn from_klipper_config(
        cfg: &crate::config::KlipperConfig,
        config_dir: &Path,
    ) -> Result<Self, String> {
        const SEC: &str = "hark_fans";
        let path = cfg
            .get_raw(SEC, "stats_path")
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| config_dir.join("hark_fans.json"));
        let mut out = Self::open(path);
        if !cfg.has_section(SEC) {
            return Ok(out);
        }
        out.part_fan_name = cfg.get_str_or(SEC, "part_fan", "fan").to_string();
        out.hotend_fan_name = cfg
            .get_str_or(SEC, "hotend_fan", "heater_fan hotend_fan")
            .to_string();
        out.spin_time = check_f64_range(
            SEC,
            "spin_time",
            cfg.get_f64_or(SEC, "spin_time", 3.0)
                .map_err(|e| e.to_string())?,
            Some(1.0),
            None,
            None,
        )?;
        out.drop_warn = check_f64_range(
            SEC,
            "drop_warn",
            cfg.get_f64_or(SEC, "drop_warn", 15.0)
                .map_err(|e| e.to_string())?,
            None,
            Some(0.0),
            None,
        )?;
        let bc = cfg
            .get_int_or(SEC, "baseline_count", 3)
            .map_err(|e| e.to_string())?;
        if bc < 1 {
            return Err("hark_fans: baseline_count must be >= 1".to_string());
        }
        out.baseline_count = bc as usize;
        out.min_margin = check_f64_range(
            SEC,
            "min_margin",
            cfg.get_f64_or(SEC, "min_margin", 2.0)
                .map_err(|e| e.to_string())?,
            Some(0.0),
            None,
            None,
        )?;
        Ok(out)
    }

    pub fn save(&self) -> Result<(), String> {
        let val = serde_json::to_value(&self.records).map_err(|e| e.to_string())?;
        write_json_atomic(&self.path, &val, true)
    }

    fn fan_obj_name(&self, key: &str) -> Option<&str> {
        match key {
            "part" => Some(&self.part_fan_name),
            "hotend" => Some(&self.hotend_fan_name),
            _ => None,
        }
    }

    pub fn note_reading(&mut self, host: &mut dyn HostAdapter, key: &str, rpm: f64) {
        let rec = self.records.entry(key.to_string()).or_default();
        let usual = fan_usual_rpm(&rec.rpm, self.baseline_count);
        let (verdict, under) = fan_judge(rpm, usual, self.drop_warn);
        rec.rpm.push(rpm.round());
        if rec.rpm.len() > FAN_HISTORY_LIMIT {
            rec.rpm.drain(..rec.rpm.len() - FAN_HISTORY_LIMIT);
        }
        rec.last = Some(json!({
            "rpm": rpm.round() as i64,
            "verdict": verdict,
            "under": under,
            "stamp": round1(host.monotonic()),
        }));
        let _ = self.save();
        let cap = if key == "part" {
            "Part fan"
        } else {
            "Hotend fan"
        };
        match verdict {
            "stopped" => {
                host.respond_raw(&format!("!! {cap}: no tachometer pulses at full speed"))
            }
            "slow" => host.respond_raw(&format!(
                "!! {cap}: {rpm:.0} rpm, {:.0}% under its usual {:.0}",
                under.unwrap_or(0.0),
                usual.unwrap_or(0.0)
            )),
            "new" => host.respond_info(&format!(
                "{cap}: {rpm:.0} rpm at full speed (first readings set its usual)"
            )),
            _ => host.respond_info(&format!(
                "{cap}: {rpm:.0} rpm at full speed (usual {:.0})",
                usual.unwrap_or(0.0)
            )),
        }
    }

    pub fn cmd_fan_check(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let which = gcmd
            .get_str("FAN")
            .unwrap_or("all")
            .trim()
            .to_ascii_lowercase();
        let spin = gcmd.get_i64("SPIN", Some(0))?.unwrap_or(0) != 0;
        let keys: Vec<&str> = match which.as_str() {
            "all" => vec!["part", "hotend"],
            "part" => vec!["part"],
            "hotend" => vec!["hotend"],
            _ => return Err("FAN must be part, hotend or all".to_string()),
        };
        for key in keys {
            let obj_name = self.fan_obj_name(key).unwrap().to_string();
            let Some(mut fr) = host.fan_state(&obj_name) else {
                continue;
            };
            if fr.rpm.is_none() {
                host.respond_info(&format!("{key} fan has no tachometer"));
                continue;
            }
            if key == "part" && spin {
                let was = fr.speed;
                host.run_gcode("M106.1 S255")?;
                host.pause(self.spin_time);
                if let Some(after) = host.fan_state(&obj_name) {
                    fr = after;
                }
                let _ = host.run_gcode(&format!("M106.1 S{}", (was * 255.0).round() as i64));
            }
            if fr.speed < 0.99 {
                host.respond_info(&format!(
                    "{key} fan is at {:.0}%: its rpm is only read at full speed",
                    fr.speed * 100.0
                ));
                continue;
            }
            self.note_reading(host, key, fr.rpm.unwrap_or(0.0));
        }
        Ok(())
    }

    pub fn cmd_fan_health(&self, host: &mut dyn HostAdapter) {
        let mut lines = Vec::new();
        for key in ["part", "hotend"] {
            let Some(rec) = self.records.get(key).filter(|r| !r.rpm.is_empty()) else {
                lines.push(format!("{key} fan: no readings yet (FAN_CHECK)"));
                continue;
            };
            let usual = fan_usual_rpm(&rec.rpm, self.baseline_count)
                .map(|u| format!("{u:.0}"))
                .unwrap_or_else(|| "?".to_string());
            let last_rpm = rec
                .last
                .as_ref()
                .and_then(|l| l.get("rpm"))
                .and_then(Value::as_i64)
                .unwrap_or(0);
            let verdict = rec
                .last
                .as_ref()
                .and_then(|l| l.get("verdict"))
                .and_then(Value::as_str)
                .unwrap_or("?");
            let min_str = rec
                .min_duty
                .map(|d| format!(", minimum {:.0}%", d * 100.0))
                .unwrap_or_default();
            lines.push(format!(
                "{key} fan: usual {usual} rpm, last {last_rpm} ({verdict}), {} readings{min_str}",
                rec.rpm.len()
            ));
        }
        host.respond_info(&format!("Fan health:\n{}", lines.join("\n")));
    }

    pub fn cmd_fan_min_cal(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let key = gcmd
            .get_str("FAN")
            .unwrap_or("part")
            .trim()
            .to_ascii_lowercase();
        if key != "part" {
            return Err("FAN_MIN_CAL is for the part fan".to_string());
        }
        let start = gcmd.get_f64("START", Some(30.0))?.unwrap();
        let step = gcmd.get_f64("STEP", Some(2.0))?.unwrap();
        let hold = gcmd.get_f64("HOLD", Some(2.5))?.unwrap();
        if !(start > 0.0 && start <= 100.0) {
            return Err("FAN_MIN_CAL: START must be in (0, 100]".to_string());
        }
        if !(step > 0.0 && step <= 20.0) {
            return Err("FAN_MIN_CAL: STEP must be in (0, 20]".to_string());
        }
        if !(1.0..=10.0).contains(&hold) {
            return Err("FAN_MIN_CAL: HOLD must be between 1 and 10".to_string());
        }
        let fr0 = host
            .fan_state(&self.part_fan_name)
            .ok_or_else(|| "No part fan".to_string())?;
        if fr0.rpm.is_none() {
            return Err("The part fan has no tachometer".to_string());
        }
        let was = fr0.speed;
        let mut steps = Vec::new();
        let mut duty = start;
        let _ = host.run_gcode("M106.1 S255");
        host.pause(2.0);
        while duty > 0.0 {
            let _ = host.run_gcode(&format!("M106.1 S{}", (duty * 2.55).round() as i64));
            host.pause(hold);
            let rpm = host
                .fan_state(&self.part_fan_name)
                .and_then(|f| f.rpm)
                .unwrap_or(0.0);
            steps.push((duty, rpm));
            if rpm <= 0.0 {
                break;
            }
            duty -= step;
        }
        let _ = host.run_gcode(&format!("M106.1 S{}", (was * 255.0).round() as i64));

        let Some(lowest) = fan_lowest_turning(&steps) else {
            host.respond_info("Fan minimum: calibration found no stop threshold");
            return Ok(());
        };
        let min_duty = round3(((lowest + self.min_margin) / 100.0).min(1.0));
        self.records
            .entry("part".into())
            .or_default()
            .min_duty = Some(min_duty);
        let _ = self.save();
        host.respond_info(&format!(
            "Fan minimum: the part fan stopped below {lowest:.0}%; M106 now raises anything under {:.0}% to it",
            min_duty * 100.0
        ));
        Ok(())
    }

    pub fn get_status(&self) -> Value {
        let mut out = Map::new();
        for (k, rec) in &self.records {
            out.insert(
                k.clone(),
                json!({
                    "usual": fan_usual_rpm(&rec.rpm, self.baseline_count),
                    "last": rec.last,
                    "min_duty": rec.min_duty,
                    "readings": rec.rpm.len(),
                }),
            );
        }
        out.insert(
            "min_duty".into(),
            self.records
                .get("part")
                .and_then(|r| r.min_duty)
                .map(|d| json!(d))
                .unwrap_or(Value::Null),
        );
        Value::Object(out)
    }
}

// --- 3.5: `HarkBedPower` (`k2-extras/hark_bed_power.py`) ---

pub fn bed_power_slope_of(samples: &[(f64, f64)]) -> Option<f64> {
    if samples.len() < 3 {
        return None;
    }
    let n = samples.len() as f64;
    let mt = samples.iter().map(|(t, _)| *t).sum::<f64>() / n;
    let mv = samples.iter().map(|(_, v)| *v).sum::<f64>() / n;
    let den: f64 = samples.iter().map(|(t, _)| (t - mt).powi(2)).sum();
    if den <= 0.0 {
        return None;
    }
    let num: f64 = samples.iter().map(|(t, v)| (t - mt) * (v - mv)).sum();
    Some(num / den)
}

pub fn bed_power_decide(slope: f64, divide: f64) -> &'static str {
    if slope <= divide {
        "110"
    } else {
        "220"
    }
}

pub struct HarkBedPower {
    pub path: PathBuf,
    pub voltage_setting: String,
    pub power_220: f64,
    pub power_110: f64,
    pub pid_220: [f64; 3],
    pub pid_110: [f64; 3],
    pub slope_divide: f64,
    pub test_power: f64,
    pub rise: f64,
    pub start_offset: f64,
    pub end_offset: f64,
    pub max_start_temp: f64,
    pub max_time: f64,
    pub applied: Option<String>,
    pub state: Map<String, Value>,
}

impl HarkBedPower {
    pub fn open(path: impl Into<PathBuf>, voltage_setting: &str) -> Self {
        let path = path.into();
        let state = fs::read(&path)
            .ok()
            .and_then(|b| serde_json::from_slice::<Map<String, Value>>(&b).ok())
            .filter(|m| {
                matches!(
                    m.get("voltage").and_then(Value::as_str),
                    Some("110" | "220")
                )
            })
            .unwrap_or_default();
        Self {
            path,
            voltage_setting: voltage_setting.to_string(),
            power_220: 0.5,
            power_110: 1.0,
            pid_220: [18.578, 0.152, 298.489],
            pid_110: [52.98, 0.849, 826.491],
            slope_divide: 0.35,
            test_power: 0.5,
            rise: 30.0,
            start_offset: 10.0,
            end_offset: 15.0,
            max_start_temp: 60.0,
            max_time: 180.0,
            applied: None,
            state,
        }
    }

    pub fn from_klipper_config(
        cfg: &crate::config::KlipperConfig,
        config_dir: &Path,
    ) -> Result<Self, String> {
        const SEC: &str = "hark_bed_power";
        let path = cfg
            .get_raw(SEC, "state_path")
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| config_dir.join("hark_bed_power.json"));
        if !cfg.has_section(SEC) {
            return Ok(Self::open(path, "auto"));
        }
        let v_raw = cfg.get_str_or(SEC, "voltage", "auto").trim().to_ascii_lowercase();
        if !matches!(v_raw.as_str(), "auto" | "110" | "220") {
            return Err("hark_bed_power: voltage must be auto, 110, or 220".to_string());
        }
        let mut out = Self::open(path, &v_raw);
        out.power_220 = check_f64_range(
            SEC,
            "power_220",
            cfg.get_f64_or(SEC, "power_220", 0.5)
                .map_err(|e| e.to_string())?,
            None,
            Some(0.0),
            Some(1.0),
        )?;
        out.power_110 = check_f64_range(
            SEC,
            "power_110",
            cfg.get_f64_or(SEC, "power_110", 1.0)
                .map_err(|e| e.to_string())?,
            None,
            Some(0.0),
            Some(1.0),
        )?;
        if cfg.has_option(SEC, "pid_220") {
            let p = cfg.get_f64_list(SEC, "pid_220").map_err(|e| e.to_string())?;
            if p.len() != 3 {
                return Err("hark_bed_power: pid_220 requires 3 floats".to_string());
            }
            out.pid_220 = [p[0], p[1], p[2]];
        }
        if cfg.has_option(SEC, "pid_110") {
            let p = cfg.get_f64_list(SEC, "pid_110").map_err(|e| e.to_string())?;
            if p.len() != 3 {
                return Err("hark_bed_power: pid_110 requires 3 floats".to_string());
            }
            out.pid_110 = [p[0], p[1], p[2]];
        }
        out.slope_divide = check_f64_range(
            SEC,
            "slope_divide",
            cfg.get_f64_or(SEC, "slope_divide", 0.35)
                .map_err(|e| e.to_string())?,
            None,
            Some(0.0),
            None,
        )?;
        out.test_power = check_f64_range(
            SEC,
            "test_power",
            cfg.get_f64_or(SEC, "test_power", 0.5)
                .map_err(|e| e.to_string())?,
            None,
            Some(0.0),
            Some(1.0),
        )?;
        out.rise = check_f64_range(
            SEC,
            "rise",
            cfg.get_f64_or(SEC, "rise", 30.0).map_err(|e| e.to_string())?,
            None,
            Some(10.0),
            None,
        )?;
        out.start_offset = check_f64_range(
            SEC,
            "sample_start_offset",
            cfg.get_f64_or(SEC, "sample_start_offset", 10.0)
                .map_err(|e| e.to_string())?,
            Some(0.0),
            None,
            None,
        )?;
        out.end_offset = check_f64_range(
            SEC,
            "sample_end_offset",
            cfg.get_f64_or(SEC, "sample_end_offset", 15.0)
                .map_err(|e| e.to_string())?,
            Some(0.0),
            None,
            None,
        )?;
        out.max_start_temp = check_f64_range(
            SEC,
            "max_start_temp",
            cfg.get_f64_or(SEC, "max_start_temp", 60.0)
                .map_err(|e| e.to_string())?,
            None,
            Some(0.0),
            None,
        )?;
        out.max_time = check_f64_range(
            SEC,
            "max_time",
            cfg.get_f64_or(SEC, "max_time", 180.0)
                .map_err(|e| e.to_string())?,
            None,
            Some(30.0),
            None,
        )?;
        Ok(out)
    }

    pub fn save(&self) -> Result<(), String> {
        write_json_atomic(&self.path, &Value::Object(self.state.clone()), true)
    }

    pub fn power_for(&self, v: &str) -> f64 {
        if v == "110" {
            self.power_110
        } else {
            self.power_220
        }
    }

    pub fn pid_for(&self, v: &str) -> [f64; 3] {
        if v == "110" {
            self.pid_110
        } else {
            self.pid_220
        }
    }

    pub fn on_ready(&mut self, host: &mut dyn HostAdapter) {
        let choice = if matches!(self.voltage_setting.as_str(), "110" | "220") {
            Some(self.voltage_setting.clone())
        } else {
            self.state
                .get("voltage")
                .and_then(Value::as_str)
                .map(str::to_string)
        };
        if let Some(v) = choice {
            self.apply(host, &v);
        }
    }

    pub fn apply(&mut self, host: &mut dyn HostAdapter, voltage: &str) {
        let pwr = self.power_for(voltage);
        let [kp, ki, kd] = self.pid_for(voltage);
        host.set_heater_pid("heater_bed", kp, ki, kd, Some(pwr));
        self.applied = Some(voltage.to_string());
    }

    pub fn calibrate_from_samples(
        &mut self,
        host: &mut dyn HostAdapter,
        samples: &[(f64, f64)],
        save_result: bool,
    ) -> Result<String, String> {
        let trimmed = if samples.len() > 1 {
            &samples[1..]
        } else {
            samples
        };
        let slope = bed_power_slope_of(trimmed).ok_or_else(|| {
            format!(
                "Bed power test: too few samples ({}); is the bed heating?",
                samples.len()
            )
        })?;
        let voltage = bed_power_decide(slope, self.slope_divide).to_string();
        self.apply(host, &voltage);
        if save_result {
            let mut st = self.state.clone();
            st.remove("set_by_hand");
            st.insert("voltage".into(), json!(voltage));
            st.insert("slope".into(), json!(round3(slope)));
            st.insert("test_power".into(), json!(self.test_power));
            st.insert("stamp".into(), json!(round1(host.monotonic())));
            self.state = st;
            let _ = self.save();
        }
        Ok(voltage)
    }

    pub fn cmd_bed_power_calibrate(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let ps = host.print_state();
        let starting = ps.state == "printing" && ps.print_duration == 0.0;
        if (ps.state == "printing" || ps.state == "paused") && !starting {
            return Err("Not during a print".to_string());
        }
        let save_res = gcmd.get_i64("SAVE", Some(1))?.unwrap_or(1) != 0;
        let cur_temp = host.toolhead_state().bed_temp;
        let start_temp = if cur_temp <= self.max_start_temp {
            cur_temp
        } else {
            let s = self.max_start_temp;
            host.respond_info(&format!("Bed at {cur_temp:.0} C: waiting for {s:.0} C first"));
            host.set_bed_test_target(s, 1.0, true)?;
            s
        };
        let target = start_temp + self.rise;
        host.set_bed_test_target(target, self.test_power, false)?;
        let t0 = host.monotonic();
        let mut samples = Vec::new();
        loop {
            if host.print_state().is_shutdown {
                let restore_pwr = self
                    .applied
                    .as_deref()
                    .map(|v| self.power_for(v))
                    .unwrap_or(self.power_220);
                let _ = host.set_bed_test_target(0.0, restore_pwr, false);
                return Err("Bed power calibration aborted due to shutdown".to_string());
            }
            let now = host.monotonic();
            let temp = host.toolhead_state().bed_temp;
            if temp >= target - self.end_offset {
                break;
            }
            if temp > start_temp + self.start_offset {
                samples.push((now, temp));
            }
            if (now - t0) > self.max_time {
                break;
            }
            host.pause(0.1);
        }
        let restore_pwr = self
            .applied
            .as_deref()
            .map(|v| self.power_for(v))
            .unwrap_or(self.power_220);
        let _ = host.set_bed_test_target(0.0, restore_pwr, false);
        let trimmed = if samples.len() > 1 {
            &samples[1..]
        } else {
            &samples[..]
        };
        let measured_slope = bed_power_slope_of(trimmed).unwrap_or(0.0);
        let voltage = self.calibrate_from_samples(host, &samples, save_res)?;
        let slope = if save_res {
            self.state
                .get("slope")
                .and_then(Value::as_f64)
                .unwrap_or(measured_slope)
        } else {
            round3(measured_slope)
        };
        host.respond_info(&format!(
            "Bed heated at {slope:.2} C/s at {:.0}% power: {voltage} V mains; bed max power {:.0}%",
            self.test_power * 100.0,
            self.power_for(&voltage) * 100.0
        ));
        Ok(())
    }

    pub fn cmd_bed_power_status(&self, host: &mut dyn HostAdapter) {
        let Some(v) = &self.applied else {
            host.respond_info(&format!(
                "Bed power: config values (voltage {}, not calibrated: BED_POWER_CALIBRATE, or it runs at the first print)",
                self.voltage_setting
            ));
            return;
        };
        let [kp, ki, kd] = self.pid_for(v);
        host.respond_info(&format!(
            "Bed power: {v} V set; max power {:.0}%, PID {kp}/{ki}/{kd}",
            self.power_for(v) * 100.0
        ));
    }

    pub fn cmd_bed_power_set(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let v = gcmd.req_str("VOLTAGE")?.trim();
        if v != "110" && v != "220" {
            return Err("VOLTAGE must be 110 or 220".to_string());
        }
        self.apply(host, v);
        let mut st = Map::new();
        st.insert("voltage".into(), json!(v));
        st.insert("slope".into(), Value::Null);
        st.insert("set_by_hand".into(), json!(1));
        st.insert("stamp".into(), json!(round1(host.monotonic())));
        self.state = st;
        self.save()?;
        host.respond_info(&format!("Bed power: {v} V set applied and saved"));
        Ok(())
    }

    pub fn get_status(&self) -> Value {
        let power = self.applied.as_deref().map(|v| self.power_for(v));
        json!({
            "voltage": self.applied,
            "setting": self.voltage_setting,
            "calibrated": !self.state.is_empty(),
            "slope": self.state.get("slope").cloned().unwrap_or(Value::Null),
            "power": power,
        })
    }
}

// --- 3.6: `HarkMaintenance` (`k2-extras/hark_maintenance.py`) ---

pub const MAINTENANCE_ITEMS: &[(&str, &str, f64, &str)] = &[
    ("shaper_calibrate", "hours", 500.0, "Input shaper calibration"),
    ("belt_tensioning", "hours", 1000.0, "Belt tension"),
    ("lubrication", "hours", 500.0, "Motion lubrication"),
    ("camera", "hours", 500.0, "Camera lens"),
    ("fans", "hours", 500.0, "Fan inspection"),
    ("nozzle", "grams", 20_000.0, "Nozzle"),
    ("cutter", "cuts", 100_000.0, "Cutter blade"),
    ("ptfe_tube", "hours", 1000.0, "PTFE tube"),
    ("wipe_strip", "hours", 500.0, "Nozzle wipe strip"),
    ("air_filter", "hours", 500.0, "Air filter"),
    ("cfs_ptfe", "hours", 1000.0, "CFS PTFE tubes"),
    ("cfs_desiccant", "hours", 500.0, "CFS desiccant"),
];

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MaintenanceItemProgress {
    pub used: f64,
    pub threshold: f64,
    pub unit: String,
    pub due: bool,
    pub label: String,
}

pub fn maintenance_progress(
    totals: &BTreeMap<String, f64>,
    marks: &BTreeMap<String, f64>,
    thresholds: &BTreeMap<String, f64>,
) -> BTreeMap<String, MaintenanceItemProgress> {
    let mut out = BTreeMap::new();
    for &(name, unit, def_thresh, label) in MAINTENANCE_ITEMS {
        let threshold = thresholds.get(name).copied().unwrap_or(def_thresh);
        let used = (totals.get(unit).copied().unwrap_or(0.0)
            - marks.get(name).copied().unwrap_or(0.0))
        .max(0.0);
        out.insert(
            name.to_string(),
            MaintenanceItemProgress {
                used: round1(used),
                threshold,
                unit: unit.to_string(),
                due: threshold > 0.0 && used >= threshold,
                label: label.to_string(),
            },
        );
    }
    out
}

pub struct HarkMaintenance {
    pub path: PathBuf,
    pub density: f64,
    pub diameter: f64,
    pub thresholds: BTreeMap<String, f64>,
    pub totals: BTreeMap<String, f64>,
    pub marks: BTreeMap<String, f64>,
    pub extra: Map<String, Value>,
    last_duration: f64,
    last_filament: f64,
    last_loads: Option<u64>,
    was_printing: bool,
}

impl HarkMaintenance {
    pub fn open(path: impl Into<PathBuf>) -> Self {
        let path = path.into();
        let mut totals = BTreeMap::from([
            ("hours".to_string(), 0.0),
            ("grams".to_string(), 0.0),
            ("cuts".to_string(), 0.0),
        ]);
        let mut marks = BTreeMap::new();
        let mut extra = Map::new();
        if let Ok(bytes) = fs::read(&path) {
            if let Ok(Value::Object(obj)) = serde_json::from_slice::<Value>(&bytes) {
                for (k, v) in obj {
                    match k.as_str() {
                        "totals" => {
                            if let Some(t_obj) = v.as_object() {
                                for (tk, tv) in t_obj {
                                    if let Ok(f) = serde_json::from_value::<f64>(tv.clone()).or_else(
                                        |_| {
                                            tv.as_str()
                                                .and_then(|s| s.trim().parse::<f64>().ok())
                                                .ok_or(())
                                        },
                                    ) {
                                        if f.is_finite() {
                                            totals.insert(tk.clone(), f);
                                        }
                                    }
                                }
                            }
                        }
                        "items" => {
                            if let Some(m_obj) = v.as_object() {
                                for (mk, mv) in m_obj {
                                    if let Ok(f) = serde_json::from_value::<f64>(mv.clone()).or_else(
                                        |_| {
                                            mv.as_str()
                                                .and_then(|s| s.trim().parse::<f64>().ok())
                                                .ok_or(())
                                        },
                                    ) {
                                        if f.is_finite() {
                                            marks.insert(mk.clone(), f);
                                        }
                                    }
                                }
                            }
                        }
                        _ => {
                            extra.insert(k, v);
                        }
                    }
                }
            }
        }
        let thresholds = MAINTENANCE_ITEMS
            .iter()
            .map(|&(n, _, t, _)| (n.to_string(), t))
            .collect();
        Self {
            path,
            density: 1.24,
            diameter: 1.75,
            thresholds,
            totals,
            marks,
            extra,
            last_duration: 0.0,
            last_filament: 0.0,
            last_loads: None,
            was_printing: false,
        }
    }

    pub fn from_klipper_config(
        cfg: &crate::config::KlipperConfig,
        config_dir: &Path,
    ) -> Result<Self, String> {
        const SEC: &str = "hark_maintenance";
        let path = cfg
            .get_raw(SEC, "state_path")
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| config_dir.join("hark_maintenance.json"));
        let mut out = Self::open(path);
        if !cfg.has_section(SEC) {
            return Ok(out);
        }
        out.density = check_f64_range(
            SEC,
            "filament_density",
            cfg.get_f64_or(SEC, "filament_density", 1.24)
                .map_err(|e| e.to_string())?,
            None,
            Some(0.0),
            None,
        )?;
        out.diameter = check_f64_range(
            SEC,
            "filament_diameter",
            cfg.get_f64_or(SEC, "filament_diameter", 1.75)
                .map_err(|e| e.to_string())?,
            None,
            Some(0.0),
            None,
        )?;
        for &(name, _, def_thresh, _) in MAINTENANCE_ITEMS {
            let t = check_f64_range(
                SEC,
                name,
                cfg.get_f64_or(SEC, name, def_thresh)
                    .map_err(|e| e.to_string())?,
                Some(0.0),
                None,
                None,
            )?;
            out.thresholds.insert(name.to_string(), t);
        }
        Ok(out)
    }

    pub fn save(&self) -> Result<(), String> {
        let mut payload = self.extra.clone();
        payload.insert(
            "totals".into(),
            serde_json::to_value(&self.totals).map_err(|e| e.to_string())?,
        );
        payload.insert(
            "items".into(),
            serde_json::to_value(&self.marks).map_err(|e| e.to_string())?,
        );
        write_json_atomic(&self.path, &Value::Object(payload), true)
    }

    pub fn progress(&self) -> BTreeMap<String, MaintenanceItemProgress> {
        maintenance_progress(&self.totals, &self.marks, &self.thresholds)
    }

    pub fn poll(&mut self, host: &mut dyn HostAdapter, cfs_total_loads: Option<u64>) {
        self.poll_with_save_policy(host, cfs_total_loads, true);
    }

    /// Runtime `CPU1`-friendly poll that accumulates hours/grams in RAM during `"printing"`
    /// without serializing JSON or writing to eMMC on every 1s tick, flushing immediately
    /// whenever leaving `"printing"` (`complete` / `cancelled` / `error` / `paused`).
    pub fn poll_with_save_policy(
        &mut self,
        host: &mut dyn HostAdapter,
        cfs_total_loads: Option<u64>,
        eager_save_while_printing: bool,
    ) {
        let ps = host.print_state();
        let printing = ps.state == "printing";
        let mut changed = false;
        if printing {
            if ps.print_duration >= self.last_duration {
                *self.totals.entry("hours".into()).or_insert(0.0) +=
                    (ps.print_duration - self.last_duration) / 3600.0;
            }
            if ps.filament_used >= self.last_filament {
                let area = PI * (self.diameter * 0.5).powi(2);
                *self.totals.entry("grams".into()).or_insert(0.0) +=
                    (ps.filament_used - self.last_filament) * area * self.density / 1000.0;
            }
            changed = true;
        }
        self.last_duration = ps.print_duration;
        self.last_filament = ps.filament_used;

        let mut cuts_changed = false;
        if let Some(loads) = cfs_total_loads {
            if let Some(prev) = self.last_loads {
                if loads > prev {
                    *self.totals.entry("cuts".into()).or_insert(0.0) += (loads - prev) as f64;
                    changed = true;
                    cuts_changed = true;
                }
            }
            self.last_loads = Some(loads);
        }

        let just_left_printing = self.was_printing && !printing;
        if (changed && (eager_save_while_printing || !printing || cuts_changed))
            || just_left_printing
        {
            let _ = self.save();
        }
        if self.was_printing
            && !printing
            && matches!(ps.state.as_str(), "complete" | "cancelled" | "error")
        {
            let due_labels: Vec<String> = self
                .progress()
                .values()
                .filter(|v| v.due)
                .map(|v| v.label.clone())
                .collect();
            if !due_labels.is_empty() {
                host.respond_info(&format!(
                    "Maintenance due: {} (MAINTENANCE_STATUS)",
                    due_labels.join(", ")
                ));
            }
        }
        self.was_printing = printing;
    }

    pub fn cmd_maintenance_status(&self, host: &mut dyn HostAdapter) {
        let mut lines = vec![format!(
            "{:.1} print hours, {:.0} g through the nozzle, {:.0} cuts",
            self.totals.get("hours").copied().unwrap_or(0.0),
            self.totals.get("grams").copied().unwrap_or(0.0),
            self.totals.get("cuts").copied().unwrap_or(0.0),
        )];
        let prog = self.progress();
        for &(name, unit, _, _) in MAINTENANCE_ITEMS {
            if let Some(v) = prog.get(name) {
                let unit_lbl = match unit {
                    "hours" => "h",
                    "grams" => "g",
                    _ => "cuts",
                };
                let prefix = if v.due { "!! " } else { "   " };
                let suffix = if v.due {
                    format!("DUE, MAINTENANCE_DONE ITEM={name}")
                } else {
                    name.to_string()
                };
                lines.push(format!(
                    "{prefix}{}: {:.0} of {:.0} {unit_lbl} ({suffix})",
                    v.label, v.used, v.threshold
                ));
            }
        }
        host.respond_info(&format!("Maintenance:\n{}", lines.join("\n")));
    }

    pub fn cmd_maintenance_done(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let item = gcmd.req_str("ITEM")?.trim().to_ascii_lowercase();
        let targets: Vec<(&str, &str, &str)> = if item == "all" {
            MAINTENANCE_ITEMS
                .iter()
                .map(|&(n, u, _, l)| (n, u, l))
                .collect()
        } else {
            let &(n, u, _, l) = MAINTENANCE_ITEMS
                .iter()
                .find(|&&(n, _, _, _)| n == item)
                .ok_or_else(|| {
                    let all_names: Vec<&str> =
                        MAINTENANCE_ITEMS.iter().map(|&(n, _, _, _)| n).collect();
                    format!("ITEM must be one of {} or ALL", all_names.join(", "))
                })?;
            vec![(n, u, l)]
        };
        let mut labels = Vec::new();
        for (name, unit, label) in targets {
            let cur = self.totals.get(unit).copied().unwrap_or(0.0);
            self.marks.insert(name.to_string(), cur);
            labels.push(label);
        }
        self.save()?;
        host.respond_info(&format!("Maintenance done: {}", labels.join(", ")));
        Ok(())
    }

    pub fn fast_snapshot(&self) -> MaintenanceFastSnapshot {
        MaintenanceFastSnapshot {
            totals: self.totals.clone(),
            marks: self.marks.clone(),
            thresholds: self.thresholds.clone(),
        }
    }

    pub fn get_status(&self) -> Value {
        self.fast_snapshot().to_json()
    }
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct MaintenanceFastSnapshot {
    pub totals: BTreeMap<String, f64>,
    pub marks: BTreeMap<String, f64>,
    pub thresholds: BTreeMap<String, f64>,
}

impl MaintenanceFastSnapshot {
    pub fn to_json(&self) -> Value {
        let prog = maintenance_progress(&self.totals, &self.marks, &self.thresholds);
        let due: Vec<String> = MAINTENANCE_ITEMS
            .iter()
            .filter_map(|&(name, _, _, _)| {
                prog.get(name).filter(|v| v.due).map(|_| name.to_string())
            })
            .collect();
        json!({
            "totals": self.totals,
            "items": prog,
            "due": due,
        })
    }
}

// --- 3.7: `HarkFlowCal` (`k2-extras/hark_flow_cal.py`) ---

pub const FLOW_MIN_FIT_POINTS: usize = 3;
pub const FLOW_NOISE_FACTOR: f64 = 2.0;

pub fn flow_line_fit(points: &[(f64, f64)]) -> (f64, f64) {
    let n = points.len() as f64;
    let mx = points.iter().map(|(x, _)| *x).sum::<f64>() / n;
    let my = points.iter().map(|(_, y)| *y).sum::<f64>() / n;
    let den: f64 = points.iter().map(|(x, _)| (x - mx).powi(2)).sum();
    let b = if den != 0.0 {
        points.iter().map(|(x, y)| (x - mx) * (y - my)).sum::<f64>() / den
    } else {
        0.0
    };
    (my - b * mx, b)
}

pub fn flow_excess_percent(points: &[(f64, f64)], fit_max: f64) -> Vec<(f64, f64, f64)> {
    let mut out = Vec::with_capacity(points.len());
    for (i, &(f, v)) in points.iter().enumerate() {
        let low: Vec<(f64, f64)> = points[..i]
            .iter()
            .copied()
            .filter(|&(pf, _)| pf <= fit_max)
            .collect();
        if low.len() < FLOW_MIN_FIT_POINTS {
            out.push((f, v, 0.0));
            continue;
        }
        let (a, b) = flow_line_fit(&low);
        let trend = a + b * f;
        let ex = if trend != 0.0 {
            100.0 * (v - trend) / trend
        } else {
            0.0
        };
        out.push((f, v, ex));
    }
    out
}

pub fn flow_baseline_scatter(points: &[(f64, f64)], fit_max: f64) -> f64 {
    let low: Vec<(f64, f64)> = points
        .iter()
        .copied()
        .filter(|&(f, _)| f <= fit_max)
        .collect();
    if low.len() < FLOW_MIN_FIT_POINTS {
        return 0.0;
    }
    let (a, b) = flow_line_fit(&low);
    low.into_iter()
        .filter_map(|(f, v)| {
            let trend = a + b * f;
            if trend != 0.0 {
                Some(((v - trend).abs() / trend) * 100.0)
            } else {
                None
            }
        })
        .fold(0.0_f64, f64::max)
}

pub fn flow_force_released(points: &[(f64, f64)], release_pct: f64) -> bool {
    if points.len() < 2 {
        return false;
    }
    let (f0, v0) = points[points.len() - 2];
    let (f1, v1) = points[points.len() - 1];
    f1 > f0 && v0 > 0.0 && (100.0 * (v0 - v1) / v0) >= release_pct
}

pub fn flow_step_released(window: &[f64], rest: f64, release_pct: f64) -> bool {
    let third = window.len() / 3;
    if third < 3 {
        return false;
    }
    let first = (scalar_median(&window[..third]).unwrap_or(rest) - rest).abs();
    let last = (scalar_median(&window[window.len() - third..]).unwrap_or(rest) - rest).abs();
    first > 0.0 && (100.0 * (first - last) / first) >= release_pct
}

pub fn flow_cap_from_knee(knee: f64, margin: f64, min_cap: f64) -> f64 {
    min_cap.max(((knee - margin) * 2.0).floor() / 2.0)
}

/// Interpolate the volumetric melt-limit knee and safe flow cap (`hark_flow_cal.py:pick_cap`).
pub fn flow_pick_cap(
    points: &[(f64, f64)],
    knee_pct: f64,
    margin: f64,
    fit_max: f64,
    min_cap: f64,
    is_final: bool,
) -> (Option<f64>, Option<f64>, Vec<(f64, f64, f64)>) {
    let rows = flow_excess_percent(points, fit_max);
    let needed =
        |idx: usize| knee_pct.max(FLOW_NOISE_FACTOR * flow_baseline_scatter(&points[..idx], fit_max));
    let mut knee: Option<f64> = None;
    let mut prev: Option<(f64, f64)> = None;
    for (i, &(f, _v, ex)) in rows.iter().enumerate() {
        let need = needed(i);
        let sign = if ex > 0.0 { 1.0 } else { -1.0 };
        if ex.abs() > need {
            if let Some((pf, pex)) = prev {
                let confirmed = (is_final && i + 1 >= rows.len())
                    || (i + 1 < rows.len() && sign * rows[i + 1].2 > needed(i + 1));
                if !confirmed {
                    prev = Some((f, ex));
                    continue;
                }
                let raw_knee = if sign < 0.0 {
                    pf
                } else if ex > pex {
                    pf + (f - pf) * (need - pex) / (ex - pex)
                } else {
                    f
                };
                knee = Some(raw_knee.clamp(pf, f));
                break;
            }
        }
        prev = Some((f, ex));
    }
    match knee {
        None => (None, None, rows),
        Some(k) => (
            Some(flow_cap_from_knee(k, margin, min_cap)),
            Some(round2(k)),
            rows,
        ),
    }
}

/// Convert raw gauge levels `[(flow, mid_time, level)]` into drift-compensated forces
/// using linear interpolation between pre-ramp and post-ramp rest readings `[(time, rest)]`.
pub fn flow_forces_with_rest_drift(
    levels: &[(f64, f64, f64)],
    rests: &[(f64, f64)],
) -> Vec<(f64, f64)> {
    if rests.is_empty() {
        return levels.iter().map(|&(f, _, lv)| (f, lv.abs())).collect();
    }
    let mut out = Vec::with_capacity(levels.len());
    for &(flow, t, level) in levels {
        let mut r = rests[0].1;
        for pair in rests.windows(2) {
            let (t0, r0) = pair[0];
            let (t1, r1) = pair[1];
            if t <= t0 {
                break;
            }
            r = if t >= t1 || t1 <= t0 {
                r1
            } else {
                r0 + (r1 - r0) * (t - t0) / (t1 - t0)
            };
        }
        out.push((flow, (level - r).abs()));
    }
    out
}

#[derive(Debug, Clone)]
pub struct HarkFlowCal {
    pub flows: Vec<f64>,
    pub step_time: f64,
    pub first_step_extra: f64,
    pub settle: f64,
    pub relax: f64,
    pub knee_pct: f64,
    pub margin: f64,
    pub fit_max: f64,
    pub min_cap: f64,
    pub release_pct: f64,
    pub extrude_accel: f64,
    pub last: Map<String, Value>,
}

impl Default for HarkFlowCal {
    fn default() -> Self {
        Self {
            flows: vec![
                8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 24.0, 27.0, 30.0, 34.0, 38.0, 40.0,
            ],
            step_time: 3.0,
            first_step_extra: 2.0,
            settle: 0.9,
            relax: 3.0,
            knee_pct: 4.0,
            margin: 3.0,
            fit_max: 12.0,
            min_cap: 4.0,
            release_pct: 10.0,
            extrude_accel: 2000.0,
            last: Map::new(),
        }
    }
}

impl HarkFlowCal {
    pub fn from_klipper_config(cfg: &crate::config::KlipperConfig) -> Result<Self, String> {
        const SEC: &str = "hark_flow_cal";
        let mut out = Self::default();
        if !cfg.has_section(SEC) {
            return Ok(out);
        }
        if cfg.has_option(SEC, "flows") {
            let fl = cfg.get_f64_list(SEC, "flows").map_err(|e| e.to_string())?;
            if fl.is_empty() || fl.iter().any(|&v| !(v > 0.0)) {
                return Err("hark_flow_cal: flows must all be above 0".to_string());
            }
            out.flows = fl;
        }
        out.step_time = check_f64_range(
            SEC,
            "step_time",
            cfg.get_f64_or(SEC, "step_time", 3.0)
                .map_err(|e| e.to_string())?,
            Some(0.8),
            None,
            Some(10.0),
        )?;
        out.first_step_extra = check_f64_range(
            SEC,
            "first_step_extra",
            cfg.get_f64_or(SEC, "first_step_extra", 2.0)
                .map_err(|e| e.to_string())?,
            Some(0.0),
            None,
            None,
        )?;
        out.settle = check_f64_range(
            SEC,
            "settle",
            cfg.get_f64_or(SEC, "settle", 0.9)
                .map_err(|e| e.to_string())?,
            Some(0.2),
            None,
            None,
        )?;
        out.relax = check_f64_range(
            SEC,
            "relax",
            cfg.get_f64_or(SEC, "relax", 3.0)
                .map_err(|e| e.to_string())?,
            Some(0.6),
            None,
            None,
        )?;
        out.knee_pct = check_f64_range(
            SEC,
            "knee_percent",
            cfg.get_f64_or(SEC, "knee_percent", 4.0)
                .map_err(|e| e.to_string())?,
            None,
            Some(0.0),
            None,
        )?;
        out.margin = check_f64_range(
            SEC,
            "margin",
            cfg.get_f64_or(SEC, "margin", 3.0)
                .map_err(|e| e.to_string())?,
            Some(0.0),
            None,
            None,
        )?;
        out.fit_max = check_f64_range(
            SEC,
            "fit_max_flow",
            cfg.get_f64_or(SEC, "fit_max_flow", 12.0)
                .map_err(|e| e.to_string())?,
            None,
            Some(0.0),
            None,
        )?;
        out.min_cap = check_f64_range(
            SEC,
            "min_cap",
            cfg.get_f64_or(SEC, "min_cap", 4.0)
                .map_err(|e| e.to_string())?,
            None,
            Some(0.0),
            None,
        )?;
        out.release_pct = check_f64_range(
            SEC,
            "release_percent",
            cfg.get_f64_or(SEC, "release_percent", 10.0)
                .map_err(|e| e.to_string())?,
            None,
            Some(0.0),
            None,
        )?;
        out.extrude_accel = check_f64_range(
            SEC,
            "extrude_accel",
            cfg.get_f64_or(SEC, "extrude_accel", 2000.0)
                .map_err(|e| e.to_string())?,
            None,
            Some(0.0),
            None,
        )?;
        Ok(out)
    }
    /// Evaluate a full continuous strain-gauge flow ramp (`[(flow, mid_time, window_samples)]`)
    /// with pre-ramp and post-ramp rest readings, updating `self.last` and optionally applying `SET_MAX_FLOW`.
    pub fn evaluate_ramp(
        &mut self,
        host: &mut dyn HostAdapter,
        step_windows: &[(f64, f64, Vec<f64>)],
        rest_start: (f64, f64),
        rest_end: (f64, f64),
        knee_pct: f64,
        margin: f64,
        apply: bool,
    ) -> Result<Option<f64>, String> {
        let mut levels: Vec<(f64, f64, f64)> = Vec::new();
        let mut measured: Vec<f64> = Vec::new();
        let mut released: Option<f64> = None;
        let mut ramp_cap: Option<f64> = None;
        let mut ramp_knee: Option<f64> = None;

        for (flow, mid_t, win) in step_windows {
            let Some(lv) = scalar_median(win) else {
                continue;
            };
            levels.push((*flow, *mid_t, lv));
            measured.push(*flow);
            let pts_so_far = flow_forces_with_rest_drift(&levels, &[rest_start]);
            if flow_force_released(&pts_so_far, self.release_pct)
                || flow_step_released(win, rest_start.1, self.release_pct)
            {
                released = Some(*flow);
                break;
            }
            let (rc, rk, _) = flow_pick_cap(
                &pts_so_far,
                knee_pct,
                margin,
                self.fit_max,
                self.min_cap,
                false,
            );
            if rk.is_some() {
                ramp_cap = rc;
                ramp_knee = rk;
                break;
            }
        }

        let points = flow_forces_with_rest_drift(&levels, &[rest_start, rest_end]);
        let (mut cap, mut knee, rows) =
            flow_pick_cap(&points, knee_pct, margin, self.fit_max, self.min_cap, true);
        if let Some(rel_flow) = released {
            let below_last = measured
                .iter()
                .copied()
                .filter(|&f| f < rel_flow)
                .last()
                .unwrap_or(rel_flow);
            knee = Some(below_last);
            cap = Some(flow_cap_from_knee(below_last, margin, self.min_cap));
        } else if knee.is_none() && ramp_knee.is_some() {
            cap = ramp_cap;
            knee = ramp_knee;
        }

        let top = points.last().map(|&(f, _)| f).unwrap_or(0.0);
        let verdict = if let Some(rel) = released {
            format!(
                "force dropped at {rel:.0} mm^3/s (the filament stopped being pushed through); max flow {:.1} mm^3/s ({margin} under {})",
                cap.unwrap_or(self.min_cap),
                knee.unwrap_or(rel)
            )
        } else if let Some(k) = knee {
            format!(
                "force leaves the line by {knee_pct}% at {k:.1} mm^3/s; max flow {:.1} mm^3/s ({margin} under)",
                cap.unwrap_or(self.min_cap)
            )
        } else {
            format!(
                "no melt limit found up to {top:.0} mm^3/s (the ramp stayed within {knee_pct:.0}% of a straight line), so at least that much, no cap needed"
            )
        };

        let mut last = Map::new();
        last.insert("cap".into(), cap.map(|c| json!(c)).unwrap_or(Value::Null));
        last.insert("knee".into(), knee.map(|k| json!(k)).unwrap_or(Value::Null));
        last.insert("knee_percent".into(), json!(knee_pct));
        last.insert(
            "released".into(),
            released.map(|r| json!(r)).unwrap_or(Value::Null),
        );
        last.insert(
            "at_least".into(),
            if cap.is_none() { json!(top) } else { Value::Null },
        );
        last.insert(
            "points".into(),
            json!(points
                .iter()
                .map(|&(f, v)| (f, v.round() as i64))
                .collect::<Vec<_>>()),
        );
        last.insert(
            "excess".into(),
            json!(rows.iter().map(|&(_, _, ex)| round1(ex)).collect::<Vec<_>>()),
        );
        last.insert("rest".into(), json!(rest_start.1));
        last.insert("rest_end".into(), json!(rest_end.1));
        let mut applied_flag = 0;
        if apply {
            if let Some(c) = cap {
                host.run_gcode(&format!("SET_MAX_FLOW FLOW={c:.1}"))?;
                applied_flag = 1;
            }
        }
        last.insert("applied".into(), json!(applied_flag));
        last.insert(
            "stamp".into(),
            json!(round1(host.toolhead_state().print_time)),
        );
        last.insert(
            "temperature".into(),
            json!(host.toolhead_state().extruder_target.round() as i64),
        );
        self.last = last;
        host.respond_info(&format!("Flow calibration: {verdict}"));
        Ok(cap)
    }

    pub fn cmd_flow_cal_run(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
        stream_samples: Option<(&[(f64, Vec<f64>)], f64, f64)>,
    ) -> Result<Option<f64>, String> {
        let flows: Vec<f64> = if let Some(raw_f) = gcmd.get_str("FLOWS") {
            let mut parsed = Vec::new();
            for part in raw_f.split(',') {
                let v = part.trim().parse::<f64>().map_err(|_| {
                    "FLOWS must be numbers separated by commas, e.g. FLOWS=6,8,10".to_string()
                })?;
                parsed.push(v);
            }
            parsed
        } else {
            self.flows.clone()
        };
        if flows.is_empty() || flows.iter().any(|&f| !f.is_finite() || !(f > 0.0)) {
            return Err("FLOWS must all be finite numbers above 0".to_string());
        }
        let step_time = gcmd.get_f64("STEP_TIME", Some(self.step_time))?.unwrap();
        if !(0.8..=10.0).contains(&step_time) {
            return Err("FLOW_CAL_RUN: STEP_TIME must be between 0.8 and 10.0".to_string());
        }
        let settle = gcmd.get_f64("SETTLE", Some(self.settle))?.unwrap();
        if settle < 0.2 {
            return Err("FLOW_CAL_RUN: SETTLE must be >= 0.2".to_string());
        }
        if settle >= step_time - 0.2 {
            return Err("SETTLE must leave at least 0.2 s of the step".to_string());
        }
        let relax = gcmd.get_f64("RELAX", Some(self.relax))?.unwrap();
        if relax < 0.6 {
            return Err("FLOW_CAL_RUN: RELAX must be >= 0.6".to_string());
        }
        let knee_pct = gcmd.get_f64("KNEE", Some(self.knee_pct))?.unwrap();
        if !(knee_pct > 0.0) {
            return Err("FLOW_CAL_RUN: KNEE must be > 0".to_string());
        }
        let margin = gcmd.get_f64("MARGIN", Some(self.margin))?.unwrap();
        if margin < 0.0 {
            return Err("FLOW_CAL_RUN: MARGIN must be >= 0".to_string());
        }
        let apply_i = gcmd.get_i64("APPLY", Some(0))?.unwrap_or(0);
        if !(0..=1).contains(&apply_i) {
            return Err("FLOW_CAL_RUN: APPLY must be 0 or 1".to_string());
        }
        let apply = apply_i == 1;

        if !host.toolhead_state().extruder_can_extrude {
            return Err("Nozzle too cold for FLOW_CAL_RUN".to_string());
        }

        if let Some((raw_steps, r0, r1)) = stream_samples {
            let mut windows = Vec::with_capacity(raw_steps.len());
            let mut t = 0.0;
            for (flow, samples) in raw_steps {
                t += step_time;
                windows.push((*flow, t, samples.clone()));
            }
            return self.evaluate_ramp(
                host,
                &windows,
                (0.0, r0),
                (t + relax, r1),
                knee_pct,
                margin,
                apply,
            );
        }

        // Live execution through HostAdapter's PRTouch / [pa_pressure_log] gauge callbacks.
        let rest_start = host.read_flow_cal_rest(relax)?.ok_or_else(|| {
            "No gauge samples: is the strain gauge streaming?".to_string()
        })?;
        let mut windows: Vec<(f64, f64, Vec<f64>)> = Vec::new();
        let mut levels: Vec<(f64, f64, f64)> = Vec::new();
        for (idx, &flow) in flows.iter().enumerate() {
            let extra = if idx == 0 { self.first_step_extra } else { 0.0 };
            let Some((mid_t, win)) =
                host.run_flow_cal_step(flow, step_time, extra, settle, self.extrude_accel)?
            else {
                host.respond_info(&format!(
                    "Flow {flow:.0}: no gauge samples in the window, skipped"
                ));
                continue;
            };
            let Some(lv) = scalar_median(&win) else {
                host.respond_info(&format!(
                    "Flow {flow:.0}: no gauge samples in the window, skipped"
                ));
                continue;
            };
            levels.push((flow, mid_t, lv));
            windows.push((flow, mid_t, win.clone()));
            let pts_so_far = flow_forces_with_rest_drift(&levels, &[rest_start]);
            if flow_force_released(&pts_so_far, self.release_pct)
                || flow_step_released(&win, rest_start.1, self.release_pct)
            {
                break;
            }
            let (_rc, rk, _) = flow_pick_cap(
                &pts_so_far,
                knee_pct,
                margin,
                self.fit_max,
                self.min_cap,
                false,
            );
            if rk.is_some() {
                break;
            }
        }
        let rest_end = host.read_flow_cal_rest(relax)?.unwrap_or(rest_start);
        self.evaluate_ramp(
            host,
            &windows,
            rest_start,
            rest_end,
            knee_pct,
            margin,
            apply,
        )
    }

    pub fn get_status(&self) -> Value {
        json!({"last": self.last})
    }
}

// --- 3.8: `HarkCalib` & `HarkMeshCheck` (`k2-extras/hark_calib.py`, `k2-extras/hark_mesh_check.py`) ---

const CALIB_LAYER_H: f64 = 0.2;
const CALIB_CENTRE: (f64, f64) = (130.0, 130.0);

fn calib_line_area(w: f64, h: f64) -> f64 {
    (w - h) * h + PI * (h * 0.5).powi(2)
}

fn calib_line_spacing(w: f64, h: f64) -> f64 {
    w - h * (1.0 - PI * 0.25)
}

fn calib_digit_segments(ch: char) -> &'static str {
    match ch {
        '0' => "abcdef",
        '1' => "bc",
        '2' => "abged",
        '3' => "abgcd",
        '4' => "fgbc",
        '5' => "afgcd",
        '6' => "afgedc",
        '7' => "abc",
        '8' => "abcdefg",
        '9' => "gfabcd",
        _ => "",
    }
}

struct CalibPathBuilder {
    out: Vec<String>,
    pos: Option<(f64, f64)>,
    z: f64,
    retract: f64,
    retract_speed: f64,
    hop: f64,
}

impl CalibPathBuilder {
    fn new(retract: f64, retract_speed: f64, hop: f64) -> Self {
        Self {
            out: Vec::new(),
            pos: None,
            z: 0.0,
            retract,
            retract_speed,
            hop,
        }
    }

    fn emit(&mut self, line: impl Into<String>) {
        self.out.push(line.into());
    }

    fn travel(
        &mut self,
        x: f64,
        y: f64,
        retract_ov: Option<f64>,
        hop_ov: Option<f64>,
        speed: f64,
    ) {
        if let Some((px, py)) = self.pos {
            if (x - px).hypot(y - py) < 0.01 {
                return;
            }
        }
        let far = match self.pos {
            None => true,
            Some((px, py)) => (x - px).hypot(y - py) > 2.0,
        };
        let r = retract_ov.unwrap_or(self.retract);
        let h = hop_ov.unwrap_or(self.hop);
        let rf = (self.retract_speed * 60.0).round() as i64;
        if far && r > 0.0 {
            self.emit(format!("G1 E-{r:.3} F{rf}"));
        }
        if far && h > 0.0 {
            self.emit(format!("G1 Z{:.3} F600", self.z + h));
        }
        self.emit(format!(
            "G1 X{x:.3} Y{y:.3} F{}",
            (speed * 60.0).round() as i64
        ));
        if far && h > 0.0 {
            self.emit(format!("G1 Z{:.3} F600", self.z));
        }
        if far && r > 0.0 {
            self.emit(format!("G1 E{r:.3} F{rf}"));
        }
        self.pos = Some((x, y));
    }

    fn line(&mut self, x: f64, y: f64, e_per_mm: f64, speed: f64) {
        let (px, py) = self.pos.unwrap_or((x, y));
        let d = (x - px).hypot(y - py);
        self.emit(format!(
            "G1 X{x:.3} Y{y:.3} E{:.5} F{}",
            d * e_per_mm,
            (speed * 60.0).round() as i64
        ));
        self.pos = Some((x, y));
    }

    fn path(&mut self, pts: &[(f64, f64)], e_per_mm: f64, speed: f64) {
        if let Some(&(x0, y0)) = pts.first() {
            self.travel(x0, y0, None, None, 300.0);
            for &(x, y) in &pts[1..] {
                self.line(x, y, e_per_mm, speed);
            }
        }
    }

    fn label(&mut self, mut x: f64, y: f64, text: &str, e_per_mm: f64) {
        let (w, h, gap) = (3.2, 5.6, 1.6);
        for ch in text.chars() {
            for seg in calib_digit_segments(ch).chars() {
                let ((ax, ay), (bx, by)) = match seg {
                    'a' => ((0.0, h), (w, h)),
                    'b' => ((w, h), (w, h * 0.5)),
                    'c' => ((w, h * 0.5), (w, 0.0)),
                    'd' => ((w, 0.0), (0.0, 0.0)),
                    'e' => ((0.0, 0.0), (0.0, h * 0.5)),
                    'f' => ((0.0, h * 0.5), (0.0, h)),
                    'g' => ((0.0, h * 0.5), (w, h * 0.5)),
                    _ => continue,
                };
                self.travel(x + ax, y + ay, None, None, 300.0);
                self.line(x + bx, y + by, e_per_mm, 20.0);
            }
            x += w + gap;
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn square(
        &mut self,
        x0: f64,
        y0: f64,
        size: f64,
        w: f64,
        walls: usize,
        e_per_mm: f64,
        wall_v: f64,
        fill_v: f64,
        along_x: bool,
    ) {
        let s = calib_line_spacing(w, CALIB_LAYER_H);
        for k in (0..walls).rev() {
            let i = w * 0.5 + k as f64 * s;
            let pts = [
                (x0 + i, y0 + i),
                (x0 + size - i, y0 + i),
                (x0 + size - i, y0 + size - i),
                (x0 + i, y0 + size - i),
                (x0 + i, y0 + i),
            ];
            self.path(&pts, e_per_mm, wall_v);
        }
        let lo = w * 0.5 + walls as f64 * s;
        let hi = size - lo;
        if hi - lo < s * 0.5 {
            return;
        }
        let n = (((hi - lo) / s) as usize + 1).max(2);
        let step = (hi - lo) / (n - 1) as f64;
        let mut pts = Vec::with_capacity(n * 2);
        for j in 0..n {
            let c = lo + j as f64 * step;
            let (a, b) = if j % 2 == 0 { (lo, hi) } else { (hi, lo) };
            if along_x {
                pts.push((x0 + a, y0 + c));
                pts.push((x0 + b, y0 + c));
            } else {
                pts.push((x0 + c, y0 + a));
                pts.push((x0 + c, y0 + b));
            }
        }
        self.path(&pts, e_per_mm, fill_v);
    }
}

fn calib_start_lines(
    slot: &str,
    temp: i64,
    bed: i64,
    header: &str,
    objects: &[(String, (f64, f64, f64, f64))],
) -> Vec<String> {
    let tool = if slot == EXTERNAL_SLOT {
        0
    } else {
        cfs_slot_index(slot).unwrap_or(0)
    };
    let mut lines = vec![header.to_string()];
    for (name, (x0, y0, x1, y1)) in objects {
        lines.push(format!(
            "EXCLUDE_OBJECT_DEFINE NAME={name} CENTER={:.1},{:.1} POLYGON=[[{x0:.1},{y0:.1}],[{x1:.1},{y0:.1}],[{x1:.1},{y1:.1}],[{x0:.1},{y1:.1}]]",
            (x0 + x1) * 0.5,
            (y0 + y1) * 0.5
        ));
    }
    lines.extend([
        "M106 S0".into(),
        format!("START_PRINT EXTRUDER_TEMP={temp} BED_TEMP={bed} TOOL={tool}"),
        format!("T{tool}"),
        "M83".into(),
        "G90".into(),
        "G1 Z0.6 F600".into(),
        format!("M104 S{temp}"),
        "G92 E0".into(),
    ]);
    lines
}

pub fn generate_flow_pads_gcode(
    slot: &str,
    rec: &CfsSlotRecord,
    base: f64,
    step: f64,
) -> (Vec<String>, Vec<f64>) {
    let (w, first_w, pad, pitch, layers, walls) = (0.42, 0.5, 30.0, 40.0, 5usize, 2usize);
    let fil_area = PI * 0.875_f64.powi(2);
    let temp = if rec.nozzle_temp > 0 {
        rec.nozzle_temp
    } else {
        220
    };
    let bed = if rec.bed_temp > 0 { rec.bed_temp } else { 55 };
    let ratios: Vec<f64> = (0..9)
        .map(|i| round3(base + (i as f64 - 4.0) * step))
        .collect();
    let names: Vec<String> = ratios
        .iter()
        .map(|r| format!("fr_{:03}", (r * 100.0).round() as i64))
        .collect();
    let origins: Vec<(f64, f64)> = (0..9)
        .map(|i| {
            (
                CALIB_CENTRE.0 + ((i % 3) as f64 - 1.0) * pitch - pad * 0.5,
                CALIB_CENTRE.1 + ((i / 3) as f64 - 1.0) * pitch - pad * 0.5,
            )
        })
        .collect();
    let objects: Vec<(String, (f64, f64, f64, f64))> = names
        .iter()
        .zip(origins.iter())
        .map(|(n, &(x, y))| (n.clone(), (x, y, x + pad, y + pad)))
        .collect();
    let retract = if rec.retract_length > 0.0 {
        rec.retract_length
    } else {
        1.0
    };
    let mut g = CalibPathBuilder::new(retract, 40.0, 0.4);
    let ratio_list = ratios
        .iter()
        .map(|r| format!("{r:.2}"))
        .collect::<Vec<_>>()
        .join(", ");
    g.out = calib_start_lines(
        slot,
        temp,
        bed,
        &format!("; K2 OpenKlipper flow-ratio pads: slot {slot}, {ratio_list}"),
        &objects,
    );
    for layer in 0..layers {
        g.z = CALIB_LAYER_H * (layer + 1) as f64;
        let first = layer == 0;
        let top = layer + 1 == layers;
        g.emit(format!(";LAYER:{layer}"));
        if layer == 1 {
            g.emit("M106 S255");
        }
        let accel = if first {
            2000
        } else if top {
            5000
        } else {
            10000
        };
        g.emit(format!("SET_VELOCITY_LIMIT ACCEL={accel}"));
        g.emit(format!("G1 Z{:.3} F600", g.z));
        for idx in 0..9 {
            let (x0, y0) = origins[idx];
            let lw = if first { first_w } else { w };
            let e = calib_line_area(lw, CALIB_LAYER_H) / fil_area
                * if first { base } else { ratios[idx] };
            g.emit(format!("EXCLUDE_OBJECT_START NAME={}", names[idx]));
            g.square(
                x0,
                y0,
                pad,
                lw,
                walls,
                e,
                if first { 40.0 } else { 120.0 },
                if first {
                    60.0
                } else if top {
                    100.0
                } else {
                    150.0
                },
                layer % 2 == 0,
            );
            g.emit(format!("EXCLUDE_OBJECT_END NAME={}", names[idx]));
        }
    }
    g.emit("SET_VELOCITY_LIMIT ACCEL=2000");
    for k in 0..2 {
        g.z = CALIB_LAYER_H * (layers + 1 + k) as f64;
        g.emit(format!("G1 Z{:.3} F600", g.z));
        let lbl_e = calib_line_area(w, CALIB_LAYER_H) / fil_area * base;
        for idx in 0..9 {
            let (x0, y0) = origins[idx];
            g.emit(format!("EXCLUDE_OBJECT_START NAME={}", names[idx]));
            g.label(
                x0 + 3.0,
                y0 + 3.0,
                &format!("{}", (ratios[idx] * 100.0).round() as i64),
                lbl_e,
            );
            g.emit(format!("EXCLUDE_OBJECT_END NAME={}", names[idx]));
        }
    }
    g.emit(format!("G1 E-{:.2} F2400", g.retract));
    g.emit("G1 Z5 F600");
    (g.out, ratios)
}

pub fn generate_retraction_test_gcode(
    slot: &str,
    rec: &CfsSlotRecord,
    start: f64,
    step: f64,
    count: usize,
) -> (Vec<String>, Vec<f64>) {
    let (w, size, gap_y, pitch, height, walls) = (0.42, 5.0, 20.0, 13.0, 12.0, 2usize);
    let fil_area = PI * 0.875_f64.powi(2);
    let temp = if rec.nozzle_temp > 0 {
        rec.nozzle_temp
    } else {
        220
    };
    let bed = if rec.bed_temp > 0 { rec.bed_temp } else { 55 };
    let speed = if rec.retract_speed > 0.0 {
        rec.retract_speed
    } else {
        40.0
    };
    let lengths: Vec<f64> = (0..count).map(|i| round2(start + i as f64 * step)).collect();
    let x_first = CALIB_CENTRE.0 - pitch * (count.saturating_sub(1)) as f64 * 0.5 - size * 0.5;
    let y_a = CALIB_CENTRE.1 - gap_y * 0.5 - size * 0.5;
    let y_b = CALIB_CENTRE.1 + gap_y * 0.5 - size * 0.5;
    let flow = if rec.flow_ratio > 0.0 {
        rec.flow_ratio
    } else {
        1.0
    };
    let e = calib_line_area(w, CALIB_LAYER_H) / fil_area * flow;
    let objects: Vec<(String, (f64, f64, f64, f64))> = lengths
        .iter()
        .enumerate()
        .map(|(i, &r)| {
            let x = x_first + i as f64 * pitch;
            (
                format!("rt_{:02}", (r * 10.0).round() as i64),
                (x - 2.0, y_a - 9.0, x + size + 2.0, y_b + size),
            )
        })
        .collect();
    let max_len = lengths.iter().copied().fold(0.5_f64, f64::max);
    let mut g = CalibPathBuilder::new(max_len + 0.5, speed, 0.0);
    let len_list = lengths
        .iter()
        .map(|r| format!("{r:.1}"))
        .collect::<Vec<_>>()
        .join(", ");
    g.out = calib_start_lines(
        slot,
        temp,
        bed,
        &format!("; K2 OpenKlipper retraction test: slot {slot}, {len_list} mm at {speed:.0} mm/s"),
        &objects,
    );
    let layers = (height / CALIB_LAYER_H).round() as usize;
    for layer in 0..layers {
        g.z = CALIB_LAYER_H * (layer + 1) as f64;
        let first = layer == 0;
        g.emit(format!(";LAYER:{layer}"));
        if layer == 1 {
            g.emit("M106 S255");
        }
        g.emit(format!(
            "SET_VELOCITY_LIMIT ACCEL={}",
            if first { 2000 } else { 5000 }
        ));
        g.emit(format!("G1 Z{:.3} F600", g.z));
        let v = if first { 25.0 } else { 60.0 };
        let back = layer % 2 == 1;
        let indices: Vec<usize> = if back {
            (0..count).rev().collect()
        } else {
            (0..count).collect()
        };
        for i in indices {
            let r = lengths[i];
            let x = x_first + i as f64 * pitch;
            g.emit(format!("EXCLUDE_OBJECT_START NAME={}", objects[i].0));
            if first {
                g.label(
                    x - 0.5,
                    y_a - 8.0,
                    &format!("{}", (r * 10.0).round() as i64),
                    e,
                );
            }
            let (first_y, second_y) = if (i % 2 == 0) != back {
                (y_a, y_b)
            } else {
                (y_b, y_a)
            };
            g.square(x, first_y, size, w, walls, e, v, v, layer % 2 == 0);
            g.travel(x + w, second_y + w, Some(r), Some(0.0), 150.0);
            g.square(x, second_y, size, w, walls, e, v, v, layer % 2 == 0);
            g.emit(format!("EXCLUDE_OBJECT_END NAME={}", objects[i].0));
        }
    }
    g.emit(format!("G1 E-{:.2} F2400", g.retract));
    g.emit(format!("G1 Z{:.3} F600", height + 5.0));
    (g.out, lengths)
}

#[derive(Debug, Clone, Default)]
pub struct HarkCalib {
    pub pending: Option<Value>,
}

impl HarkCalib {
    pub fn new() -> Self {
        Self { pending: None }
    }

    fn check_slot_for_calib<'a>(
        host: &dyn HostAdapter,
        slots: &'a HarkCfsSlots,
        cfs_fitted: bool,
        gcmd: &GcodeParams,
    ) -> Result<(String, &'a CfsSlotRecord), String> {
        let st = host.print_state().state;
        if st == "printing" || st == "paused" {
            return Err("A print is running".to_string());
        }
        let slot = gcmd.req_str("SLOT")?.trim().to_ascii_uppercase();
        let rec = slots
            .slots
            .get(&slot)
            .ok_or_else(|| "SLOT must be A, B, C, D or E".to_string())?;
        if !rec.loaded {
            return Err(format!("Slot {slot} has no filament set: set it first"));
        }
        if cfs_fitted && slot == EXTERNAL_SLOT {
            return Err("Slot E is the external spool, used without a CFS".to_string());
        }
        if !cfs_fitted && slot != EXTERNAL_SLOT {
            return Err("No CFS: calibrate the external spool, SLOT=E".to_string());
        }
        Ok((slot, rec))
    }

    fn write_and_start(
        host: &mut dyn HostAdapter,
        filename: &str,
        lines: &[String],
    ) -> Result<(), String> {
        let root = host.print_state().sdcard_root;
        fs::create_dir_all(&root).map_err(|e| format!("create_dir_all {}: {e}", root.display()))?;
        let path = root.join(filename);
        let mut content = lines.join("\n");
        content.push('\n');
        fs::write(&path, content).map_err(|e| format!("write {}: {e}", path.display()))?;
        host.respond_info(&format!("Starting {filename}"));
        host.run_gcode(&format!("SDCARD_PRINT_FILE FILENAME={filename}"))
    }

    pub fn cmd_calibrate_flow(
        &mut self,
        host: &mut dyn HostAdapter,
        slots: &HarkCfsSlots,
        cfs_fitted: bool,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let (slot, rec) = Self::check_slot_for_calib(host, slots, cfs_fitted, gcmd)?;
        let default_base = if rec.flow_ratio > 0.0 {
            rec.flow_ratio
        } else {
            0.95
        };
        let base = gcmd.get_f64("BASE", Some(default_base))?.unwrap();
        if !(0.5..=1.5).contains(&base) {
            return Err("CALIBRATE_FLOW: BASE must be between 0.5 and 1.5".to_string());
        }
        let step = gcmd.get_f64("STEP", Some(0.02))?.unwrap();
        if !(0.005..=0.1).contains(&step) {
            return Err("CALIBRATE_FLOW: STEP must be between 0.005 and 0.1".to_string());
        }
        let (mut lines, ratios) = generate_flow_pads_gcode(&slot, rec, base, step);
        let vals = ratios
            .iter()
            .map(|r| format!("{r:.3}"))
            .collect::<Vec<_>>()
            .join(",");
        lines.push("END_PRINT".into());
        lines.push(format!("CALIB_PICK KIND=flow SLOT={slot} VALUES={vals}"));
        Self::write_and_start(host, &format!("calib_flow_slot{slot}.gcode"), &lines)
    }

    pub fn cmd_calibrate_retraction(
        &mut self,
        host: &mut dyn HostAdapter,
        slots: &HarkCfsSlots,
        cfs_fitted: bool,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let (slot, rec) = Self::check_slot_for_calib(host, slots, cfs_fitted, gcmd)?;
        let current = if rec.retract_length > 0.0 {
            rec.retract_length
        } else {
            0.8
        };
        let step = gcmd.get_f64("STEP", Some(0.2))?.unwrap();
        if !(0.05..=1.0).contains(&step) {
            return Err("CALIBRATE_RETRACTION: STEP must be between 0.05 and 1.0".to_string());
        }
        let def_start = round2(current - 3.0 * step).max(0.2);
        let start = gcmd.get_f64("START", Some(def_start))?.unwrap();
        if !(0.0..=5.0).contains(&start) {
            return Err("CALIBRATE_RETRACTION: START must be between 0.0 and 5.0".to_string());
        }
        let (mut lines, lengths) = generate_retraction_test_gcode(&slot, rec, start, step, 7);
        let vals = lengths
            .iter()
            .map(|r| format!("{r:.2}"))
            .collect::<Vec<_>>()
            .join(",");
        lines.push("END_PRINT".into());
        lines.push(format!(
            "CALIB_PICK KIND=retraction SLOT={slot} VALUES={vals}"
        ));
        Self::write_and_start(host, &format!("calib_retraction_slot{slot}.gcode"), &lines)
    }

    pub fn cmd_calib_pick(
        &mut self,
        host: &mut dyn HostAdapter,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let kind = gcmd.req_str("KIND")?.trim().to_ascii_lowercase();
        let item = match kind.as_str() {
            "flow" => "pad",
            "retraction" => "pillar pair",
            _ => return Err("KIND must be flow or retraction".to_string()),
        };
        let slot = gcmd.req_str("SLOT")?.trim().to_ascii_uppercase();
        let mut values = Vec::new();
        for part in gcmd.req_str("VALUES")?.split(',') {
            if !part.trim().is_empty() {
                let v = part
                    .trim()
                    .parse::<f64>()
                    .ok()
                    .filter(|v| v.is_finite())
                    .ok_or_else(|| "VALUES must be finite numbers separated by commas".to_string())?;
                values.push(v);
            }
        }
        self.pending = Some(json!({
            "kind": kind,
            "slot": slot,
            "values": values,
            "label": format!("Pick the best {item} for slot {slot}"),
        }));
        let hint = if kind == "flow" {
            "Look at the tops side-on: the lowest number where the lines have closed up, before ridges."
        } else {
            "Look between each pair of pillars: the shortest retraction with no strings."
        };
        host.respond_raw("// action:prompt_end");
        host.respond_raw(&format!(
            "// action:prompt_begin Pick the best {item} (slot {slot})"
        ));
        host.respond_raw(&format!("// action:prompt_text {hint}"));
        host.respond_raw("// action:prompt_button_group_start");
        for (i, &v) in values.iter().enumerate() {
            if i > 0 && i % 3 == 0 {
                host.respond_raw("// action:prompt_button_group_end");
                host.respond_raw("// action:prompt_button_group_start");
            }
            let disp = if kind == "flow" {
                format!("{v:.2}")
            } else {
                format!("{v:.1}")
            };
            host.respond_raw(&format!(
                "// action:prompt_button {disp}|CALIB_SET KIND={kind} SLOT={slot} VALUE={v}|primary"
            ));
        }
        host.respond_raw("// action:prompt_button_group_end");
        host.respond_raw("// action:prompt_footer_button Keep the old value|CALIB_SKIP|secondary");
        host.respond_raw("// action:prompt_show");
        Ok(())
    }

    pub fn cmd_calib_set(
        &mut self,
        host: &mut dyn HostAdapter,
        slots: &mut HarkCfsSlots,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let kind = gcmd.req_str("KIND")?.trim().to_ascii_lowercase();
        let (param, what) = match kind.as_str() {
            "flow" => ("FLOW", "flow ratio"),
            "retraction" => ("RETRACT", "retraction"),
            _ => return Err("KIND must be flow or retraction".to_string()),
        };
        let slot = gcmd.req_str("SLOT")?.trim().to_ascii_uppercase();
        let value = gcmd.req_f64("VALUE")?;
        let fmt_v = if kind == "flow" {
            format!("{value:.2}")
        } else {
            format!("{value:.1}")
        };
        let set_cmd = GcodeParams::new("CFS_SLOT_SET")
            .with_param("SLOT", &slot)
            .with_param(param, &fmt_v);
        slots.cmd_cfs_slot_set(host, &set_cmd)?;
        self.pending = None;
        host.respond_raw("// action:prompt_end");
        host.respond_info(&format!("Slot {slot} {what} set to {fmt_v}"));
        Ok(())
    }

    pub fn cmd_calib_skip(&mut self, host: &mut dyn HostAdapter) {
        self.pending = None;
        host.respond_raw("// action:prompt_end");
        host.respond_info("Calibration pick closed; the slot keeps its value");
    }

    pub fn get_status(&self) -> Value {
        json!({
            "pending": self.pending.clone().unwrap_or_else(|| json!({})),
        })
    }
}

/// Bed mesh plausibility checker (`k2-extras/hark_mesh_check.py`).
#[derive(Debug, Clone)]
pub struct ZMeshData {
    pub min_x: f64,
    pub max_x: f64,
    pub min_y: f64,
    pub max_y: f64,
    pub matrix: Vec<Vec<f64>>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct MeshCheckMeasurement {
    pub deviation: f64,
    pub slope: f64,
    pub slope_at: Option<((f64, f64), (f64, f64))>,
    pub points: usize,
}

#[derive(Debug, Clone, Default)]
pub struct HarkMeshCheck {
    pub last: Map<String, Value>,
}

impl HarkMeshCheck {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn measure(mesh: &ZMeshData) -> Result<MeshCheckMeasurement, String> {
        if mesh.matrix.is_empty() || mesh.matrix[0].is_empty() {
            return Err("The loaded mesh has no points".to_string());
        }
        let rows = mesh.matrix.len();
        let cols = mesh.matrix[0].len();
        if mesh.matrix.iter().any(|r| r.len() != cols) {
            return Err("The loaded mesh matrix is ragged".to_string());
        }
        let mut min_z = f64::INFINITY;
        let mut max_z = f64::NEG_INFINITY;
        for row in &mesh.matrix {
            for &z in row {
                min_z = min_z.min(z);
                max_z = max_z.max(z);
            }
        }
        let x_step = if cols > 1 {
            (mesh.max_x - mesh.min_x) / (cols - 1) as f64
        } else {
            0.0
        };
        let y_step = if rows > 1 {
            (mesh.max_y - mesh.min_y) / (rows - 1) as f64
        } else {
            0.0
        };
        let mut steepest = 0.0;
        let mut slope_at = None;
        if x_step > 0.0 {
            for (r, row) in mesh.matrix.iter().enumerate() {
                for c in 0..cols - 1 {
                    let s = (row[c + 1] - row[c]).abs() / x_step;
                    if s > steepest {
                        steepest = s;
                        let y = mesh.min_y + r as f64 * y_step;
                        slope_at = Some((
                            (mesh.min_x + c as f64 * x_step, y),
                            (mesh.min_x + (c + 1) as f64 * x_step, y),
                        ));
                    }
                }
            }
        }
        if y_step > 0.0 {
            for r in 0..rows - 1 {
                for c in 0..cols {
                    let s = (mesh.matrix[r + 1][c] - mesh.matrix[r][c]).abs() / y_step;
                    if s > steepest {
                        steepest = s;
                        let x = mesh.min_x + c as f64 * x_step;
                        slope_at = Some((
                            (x, mesh.min_y + r as f64 * y_step),
                            (x, mesh.min_y + (r + 1) as f64 * y_step),
                        ));
                    }
                }
            }
        }
        Ok(MeshCheckMeasurement {
            deviation: max_z - min_z,
            slope: steepest,
            slope_at,
            points: rows * cols,
        })
    }

    pub fn cmd_bed_mesh_check(
        &mut self,
        host: &mut dyn HostAdapter,
        mesh_opt: Option<&ZMeshData>,
        gcmd: &GcodeParams,
    ) -> Result<(), String> {
        let max_dev = gcmd.get_f64("MAX_DEVIATION", None)?;
        let max_slope = gcmd.get_f64("MAX_SLOPE", None)?;
        let report = gcmd.get_i64("REPORT", Some(0))?.unwrap_or(0) != 0;
        let mesh = mesh_opt.ok_or_else(|| "BED_MESH_CHECK: no bed mesh is loaded".to_string())?;
        let res = Self::measure(mesh)?;
        let where_str = match res.slope_at {
            Some(((x1, y1), (x2, y2))) => {
                format!(" between X{x1:.0} Y{y1:.0} and X{x2:.0} Y{y2:.0}")
            }
            None => String::new(),
        };
        let msg = format!(
            "Bed mesh check ({} points): deviation {:.3}mm{}, steepest slope {:.4} mm/mm{}{where_str}",
            res.points,
            res.deviation,
            max_dev
                .map(|d| format!(" (max {d:.3})"))
                .unwrap_or_default(),
            res.slope,
            max_slope
                .map(|s| format!(" (max {s:.4})"))
                .unwrap_or_default(),
        );

        let mut failed = Vec::new();
        let mut summary = Vec::new();
        if let Some(d) = max_dev {
            if res.deviation > d {
                failed.push("deviation");
                summary.push(format!("deviation {:.3}mm (max {d:.3})", res.deviation));
            }
        }
        if let Some(s) = max_slope {
            if res.slope > s {
                failed.push("slope");
                summary.push(format!("slope {:.4} mm/mm (max {s:.4}){where_str}", res.slope));
            }
        }

        let mut st = Map::new();
        st.insert("deviation".into(), json!(res.deviation));
        st.insert("slope".into(), json!(res.slope));
        st.insert("points".into(), json!(res.points));
        st.insert("ok".into(), json!(failed.is_empty()));
        st.insert("summary".into(), json!(summary.join(", ")));
        if let Some(((x1, y1), (x2, y2))) = res.slope_at {
            st.insert("slope_at".into(), json!([[x1, y1], [x2, y2]]));
        } else {
            st.insert("slope_at".into(), Value::Null);
        }
        self.last = st;

        if !failed.is_empty() {
            let text = format!(
                "{msg}\nBed mesh {} over the limit: check the nozzle tip and the plate, then re-run",
                failed.join(" and ")
            );
            if report {
                host.respond_raw(&format!("!! {}", text.replace('\n', "\n!! ")));
                return Ok(());
            }
            return Err(text);
        }
        host.respond_info(&msg);
        Ok(())
    }

    pub fn get_status(&self) -> Value {
        Value::Object(self.last.clone())
    }
}

// --- 3.9: Top-Level Suite Aggregator (`K2CfsHarkSuite`) ---

/// Unified Wave 1.5 coordinator bundling all K2 closed-loop motor, CFS, slot/tool-map,
/// and `hark_*` supervisors for one-call G-code dispatch, single-timer reactor ticking,
/// and Klippy object status queries.
pub struct K2CfsHarkSuite {
    pub motor_bus: K2MotorBus,
    pub cfs_slots: HarkCfsSlots,
    pub pid_profiles: HarkPidProfiles,
    pub cfs: K2Cfs,
    pub chamber: HarkChamber,
    pub plr: HarkPlr,
    pub safety: HarkSafety,
    pub fan_feedback: FanFeedback,
    pub fans: HarkFans,
    pub bed_power: HarkBedPower,
    pub maintenance: HarkMaintenance,
    pub flow_cal: HarkFlowCal,
    pub calib: HarkCalib,
    pub mesh_check: HarkMeshCheck,
    pub cfs_status_revision: u64,
    last_safety_poll_time: Option<f64>,
    pending_optical_cache_clears: Vec<String>,
}

impl K2CfsHarkSuite {
    fn is_cfs_state_command(cmd: &str) -> bool {
        cmd.starts_with("CFS_")
            || matches!(
                cmd,
                "T0" | "T1"
                    | "T2"
                    | "T3"
                    | "PRINT_START_OVERRIDE"
                    | "PRINT_MATERIAL_MISMATCH_PROMPT"
                    | "CALIB_SET"
                    | "PID_PROFILE"
            )
    }

    /// Load every K2 motor, CFS, slot/tool-map, and `hark_*` supervisor directly from `KlipperConfig`,
    /// defaulting all persistent JSON paths to `resolve_config_dir(cfg)` (`/mnt/UDISK/printer_data_mainline/config`).
    pub fn from_klipper_config(cfg: &crate::config::KlipperConfig) -> Result<Self, String> {
        let config_dir = resolve_config_dir(cfg);
        let mut motor_cfg = K2MotorBusConfig::from_klipper_config(cfg)?;
        let cfs_cfg = K2CfsConfig::from_klipper_config(cfg, &config_dir)?;
        if cfs_cfg.fitted_mode == CfsFittedMode::No {
            motor_cfg.cfs_detect = false;
        }
        let mut motor_bus = K2MotorBus::new(motor_cfg);
        let cfs_slots = HarkCfsSlots::from_klipper_config(cfg, &config_dir);
        let pid_profiles = HarkPidProfiles::from_klipper_config(cfg, &config_dir)?;
        let cfs = K2Cfs::new(cfs_cfg);
        let chamber = HarkChamber::new(HarkChamberConfig::from_klipper_config(cfg)?);
        let plr =
            HarkPlr::open_with_async_writer(HarkPlrConfig::from_klipper_config(cfg, &config_dir)?, true);
        let safety_cfg = HarkSafetyConfig::from_klipper_config(cfg)?;
        if cfg.has_section("hark_safety") {
            motor_bus.monitor_fault_interval_ms =
                (safety_cfg.poll_interval * 1000.0).round() as u64;
        }
        motor_bus.monitor_cfs_addr = cfs.cfg.addr;
        let safety = HarkSafety::new(safety_cfg);
        let fan_feedback = FanFeedback::from_klipper_config(cfg)?;
        let fans = HarkFans::from_klipper_config(cfg, &config_dir)?;
        let bed_power = HarkBedPower::from_klipper_config(cfg, &config_dir)?;
        let maintenance = HarkMaintenance::from_klipper_config(cfg, &config_dir)?;
        let flow_cal = HarkFlowCal::from_klipper_config(cfg)?;
        let calib = HarkCalib::new();
        let mesh_check = HarkMeshCheck::new();
        Ok(Self {
            motor_bus,
            cfs_slots,
            pid_profiles,
            cfs,
            chamber,
            plr,
            safety,
            fan_feedback,
            fans,
            bed_power,
            maintenance,
            flow_cal,
            calib,
            mesh_check,
            cfs_status_revision: 0,
            last_safety_poll_time: None,
            pending_optical_cache_clears: Vec::new(),
        })
    }

    pub fn take_pending_optical_cache_clears(&mut self) -> Vec<String> {
        std::mem::take(&mut self.pending_optical_cache_clears)
    }

    /// `klippy:ready` hook: applies saved bed power, offers startup PLR journal (and clears
    /// stale `CFS_TOOL_MAP` when no PLR resume is offered), optionally wakes motors & auto-addresses
    /// the CFS box, and synchronizes `k2busd` background monitoring.
    pub fn on_ready(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
    ) -> Result<(), String> {
        let cfs_fitted_before = self.cfs.fitted;
        let cfs_status_before = self.cfs.status.clone();
        let slots_rev_before = self.cfs_slots.revision;
        let tm_before = self.cfs_slots.tool_map.clone();
        self.bed_power.on_ready(host);
        self.plr.on_ready(host);
        self.cfs_slots.on_ready_check_plr(self.plr.is_available());
        if self.motor_bus.cfg.init_motors {
            let _ = self.motor_bus.wake_motors(host, transport)?;
        }
        if self.motor_bus.cfg.cfs_detect && self.cfs.cfg.fitted_mode != CfsFittedMode::No {
            let found = self.motor_bus.address_cfs(host, transport);
            self.cfs.status.insert("detected".into(), json!(found));
            if found {
                if let Some(uid) = self.motor_bus.cfs_found_uniid {
                    self.cfs
                        .status
                        .insert("uniid".into(), json!(bus_proto::encode_hex(&uid)));
                }
                self.cfs.status.insert("online".into(), json!(true));
                self.cfs.set_fitted(true);
            } else if self.cfs.cfg.fitted_mode == CfsFittedMode::Auto {
                self.cfs.set_fitted(false);
                host.respond_info(
                    "No CFS found: printing from the rear spool holder (external spool). A CFS connected later is picked up while the printer is idle.",
                );
            }
        }
        if self.cfs.fitted != cfs_fitted_before
            || self.cfs_slots.revision != slots_rev_before
            || self.cfs_slots.tool_map != tm_before
            || self.cfs.status != cfs_status_before
        {
            self.cfs_status_revision = self.cfs_status_revision.wrapping_add(1);
        }
        self.motor_bus.sync_busd_monitor(transport);
        self.cfs
            .sync_busd_monitor(host, &mut self.motor_bus, transport);
        if self.motor_bus.motors_ready && !self.cfs.fitted {
            self.motor_bus.auto_promote_bus_baud(Some(host), transport);
        }
        Ok(())
    }

    /// Hook called right after `virtual_sdcard` executes a G-code line so `HarkPlr` can record
    /// matured move checkpoints.
    pub fn on_sdcard_line(&mut self, host: &dyn HostAdapter, line: &str) {
        self.plr.after_line(host, line);
    }

    /// Hook called when `SET_HEATER_TEMPERATURE HEATER=chamber_heater` or `TURN_OFF_HEATERS`
    /// modifies the chamber heater target externally.
    pub fn on_external_chamber_target(&mut self, host: &mut dyn HostAdapter, degrees: f64) {
        self.chamber.external_set_temp(host, degrees);
    }

    /// Unified periodic supervisor tick (`~0.5s`–`1.0s` cadence) driving `HarkChamber::supervise`,
    /// `HarkSafety::poll`, `HarkCfsSlots::watch_tool_map`, `K2Cfs::env_poll`, `K2MotorBus` idle
    /// temperature polling, `HarkMaintenance::poll`, and `HarkPlr::follow`.
    ///
    /// Returns the recommended delay (in seconds) until the next `tick` invocation.
    pub fn tick(
        &mut self,
        now_sec: f64,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
    ) -> f64 {
        // 1. Chamber PTC supervisor (1 Hz)
        self.chamber.supervise(host);

        // 2. Print safety watch (fans + closed-loop motor protection), gated on `poll_interval`
        //    (`hark_safety.py:152`) or immediate print-state transitions.
        let ps = host.print_state();
        let printing_now = ps.state == "printing";
        let safety_iv = self.safety.cfg.poll_interval.max(0.5);
        let due_safety = printing_now != self.safety.was_printing
            || self
                .last_safety_poll_time
                .map(|t| now_sec - t >= safety_iv)
                .unwrap_or(true);
        if due_safety {
            self.last_safety_poll_time = Some(now_sec);
            self.safety.poll(host, &mut self.motor_bus, transport);
        }

        // 3. Tool-map auto-clear watcher
        let ps = host.print_state();
        let tm_before = (
            self.cfs_slots.revision,
            self.cfs_slots.tool_map.len(),
            self.cfs_slots.tool_map_used,
        );
        self.cfs_slots.watch_tool_map(host, &ps);
        if (
            self.cfs_slots.revision,
            self.cfs_slots.tool_map.len(),
            self.cfs_slots.tool_map_used,
        ) != tm_before
        {
            self.cfs_status_revision = self.cfs_status_revision.wrapping_add(1);
        }

        // 4. CFS environment / early-runout / hub-wheel clog check
        let env_iv = if ps.state == "printing" && self.cfs.cfg.print_poll_interval > 0.0 {
            self.cfs.cfg.print_poll_interval
        } else {
            self.cfs.cfg.env_poll_interval
        };
        if self.cfs.fitted
            && env_iv > 0.0
            && self
                .cfs
                .last_env_poll_time
                .map(|t| now_sec - t >= env_iv)
                .unwrap_or(true)
        {
            let cfs_fitted_before = self.cfs.fitted;
            let cfs_status_before = self.cfs.status.clone();
            let slots_rev_before = self.cfs_slots.revision;
            let mut invalidated_any = false;
            self.cfs.last_env_poll_time = Some(now_sec);
            let _ = self.cfs.env_poll(
                host,
                &mut self.motor_bus,
                transport,
                Some(&self.cfs_slots),
                true,
            );
            for (slot, ev_reason) in self.cfs.take_pending_cal_invalidations() {
                invalidated_any = true;
                if !self.pending_optical_cache_clears.contains(&slot) {
                    self.pending_optical_cache_clears.push(slot.clone());
                }
                if self
                    .cfs_slots
                    .invalidate_slot_calibration(&slot, true)
                    .unwrap_or(false)
                {
                    host.respond_info(&format!(
                        "SmartPrime: invalidated slot {slot} calibration (CFS {ev_reason}); next print will recalibrate"
                    ));
                }
            }
            if invalidated_any
                || self.cfs.fitted != cfs_fitted_before
                || self.cfs_slots.revision != slots_rev_before
                || self.cfs.status != cfs_status_before
            {
                self.cfs_status_revision = self.cfs_status_revision.wrapping_add(1);
            }
        }

        // 5. Motor MCU temperature cache / bus poll
        let _ = self.motor_bus.poll_temps_if_idle(
            now_sec,
            host,
            transport,
            self.cfs.last_actuation_time,
        );

        // 6. Maintenance counters (hours, grams, CFS loads/cuts — deferred disk flush while printing)
        let total_cfs_loads: u64 = self.cfs.slot_stats.values().map(|r| r.loads).sum();
        self.maintenance.poll_with_save_policy(
            host,
            if self.cfs.fitted {
                Some(total_cfs_loads)
            } else {
                None
            },
            false,
        );

        // 7. Power-loss recovery journal follower
        let cfs_slot = if self.cfs.fitted {
            self.cfs
                .status
                .get("feed_slot")
                .or_else(|| self.cfs.status.get("active_slot"))
                .and_then(Value::as_str)
                .map(str::to_string)
        } else {
            None
        };
        let (z_frame, _area, z_tilt) = if self.plr.cfg.enabled {
            host.z_frame_state()
        } else {
            (None, 0.0, None)
        };
        let mesh = if self.plr.needs_session_mesh(&ps) {
            host.bed_mesh_state()
        } else {
            None
        };
        let _ = self.plr.follow(host, cfs_slot, z_frame, z_tilt, mesh);

        if ps.state == "printing" && self.plr.cfg.enabled {
            self.plr.cfg.candidate_interval.clamp(0.25, 1.0)
        } else {
            1.0
        }
    }

    /// Dispatch a G-code line if owned by `k2_cfs_hark`, returning `Ok(true)` if handled,
    /// `Ok(false)` if unrecognized, or `Err(msg)` on G-code command error.
    ///
    /// Note: `M141` and `M191` are intentionally NOT intercepted here so `[gcode_macro M141]`
    /// and `[gcode_macro M191]` in `config/mainline_stage2_k2plus.cfg` run unshadowed and call
    /// `CHAMBER_HEAT` + `_CHAMBER_FAN` as designed (`hark_chamber.py:65-70`).
    pub fn dispatch_gcode(
        &mut self,
        host: &mut dyn HostAdapter,
        transport: &mut dyn MotorBusTransport,
        line: &str,
        loaded_mesh: Option<&ZMeshData>,
        z_motor_names: &[&str],
        z_align_retract_dist: f64,
    ) -> Result<bool, String> {
        let gcmd = GcodeParams::parse_line(line);
        let cfs_snap = Self::is_cfs_state_command(&gcmd.command).then(|| {
            (
                self.cfs.fitted,
                self.cfs.status.clone(),
                self.cfs_slots.revision,
                self.cfs_slots.tool_map.clone(),
                self.cfs_slots.tool_map_file.clone(),
                self.cfs_slots.tool_map_used,
            )
        });
        let res = (|| -> Result<bool, String> {
            match gcmd.command.as_str() {
            // Section 1: Closed-loop motors
            "MOTOR_INIT" => self.motor_bus.cmd_motor_init(host, transport)?,
            "MOTOR_BUS_BAUD" => self.motor_bus.cmd_motor_bus_baud(host, transport, &gcmd)?,
            "MOTOR_STALL_MODE" => self.motor_bus.cmd_motor_stall_mode(host, transport, &gcmd)?,
            "MOTOR_SYS_PARAM" => self.motor_bus.cmd_motor_sys_param(host, transport, &gcmd)?,
            "MOTOR_PARAM_STATUS" => {
                self.motor_bus.cmd_motor_param_status(host, transport, &gcmd)?
            }
            "MOTOR_CALIBRATE" => self.motor_bus.cmd_motor_calibrate(host, transport, &gcmd)?,
            "MOTOR_FAULTS" | "MOTOR_FAULT_CHECK" => {
                self.motor_bus.cmd_motor_fault_check(host, transport)?
            }
            "MOTOR_ERR_DETAIL" => {
                self.motor_bus.cmd_motor_err_detail(host, transport, &gcmd)?
            }
            "MOTOR_CLEAR_FAULTS" => {
                self.motor_bus.cmd_motor_clear_faults(host, transport, &gcmd)?
            }
            "MOTOR_TEMPS" => self.motor_bus.cmd_motor_temps(host, transport)?,
            "MOTOR_E_ADDR" => self.motor_bus.cmd_motor_e_addr(host, transport)?,
            "MOTOR_VALUES" => self.motor_bus.cmd_motor_values(host, transport, &gcmd)?,
            "MOTOR_TELEMETRY" => self.motor_bus.cmd_motor_telemetry(host, transport, &gcmd)?,
            "FOC_TRACE_ARM" => self.motor_bus.cmd_foc_trace_arm(host, transport, &gcmd)?,
            "FOC_TRACE_READ" => self.motor_bus.cmd_foc_trace_read(host, transport, &gcmd)?,
            "MOTOR_BUS_SEND" => self.motor_bus.cmd_motor_bus_send(host, transport, &gcmd)?,
            // Section 2A: Slot & Tool-Map Store + PID profiles
            "CFS_SLOTS" => self.cfs_slots.cmd_cfs_slots(host, self.cfs.fitted),
            "CFS_SLOTS_CLOSE" => self.cfs_slots.cmd_cfs_slots_close(host),
            "CFS_SLOT_EDIT" => self.cfs_slots.cmd_cfs_slot_edit(host, &gcmd)?,
            "CFS_SLOT_SET" => {
                self.cfs_slots
                    .cmd_cfs_slot_set_ex(host, &gcmd, self.cfs.fitted)?;
                if let Some(raw) = gcmd.get_str("SLOT") {
                    if let Ok(slot) = HarkCfsSlots::parse_slot_param(raw) {
                        let clear_mem = self
                            .cfs_slots
                            .slots
                            .get(&slot)
                            .map(|r| !r.loaded || r.smart_prime_ts <= 0.0)
                            .unwrap_or(true);
                        if clear_mem && !self.pending_optical_cache_clears.contains(&slot) {
                            self.pending_optical_cache_clears.push(slot);
                        }
                    }
                }
            }
            "CFS_SLOT_CLEAR" => {
                self.cfs_slots
                    .cmd_cfs_slot_clear_ex(host, &gcmd, self.cfs.fitted)?;
                if let Some(raw) = gcmd.get_str("SLOT") {
                    if let Ok(slot) = HarkCfsSlots::parse_slot_param(raw) {
                        if !self.pending_optical_cache_clears.contains(&slot) {
                            self.pending_optical_cache_clears.push(slot);
                        }
                    }
                }
            }
            "CFS_SLOT_INVALIDATE_CAL" => {
                let cleared = self.cfs_slots.cmd_cfs_slot_invalidate_cal(
                    host,
                    &gcmd,
                    self.cfs.fitted,
                )?;
                for slot in cleared {
                    if !self.pending_optical_cache_clears.contains(&slot) {
                        self.pending_optical_cache_clears.push(slot);
                    }
                }
            }
            "PRINT_MATERIAL_MISMATCH_PROMPT" => {
                self.cfs_slots
                    .cmd_print_material_mismatch_prompt(host, &gcmd)?;
            }
            "PRINT_START_OVERRIDE" => {
                if let Some(slot) =
                    self.cfs_slots
                        .cmd_print_start_override(host, &gcmd, self.cfs.fitted)?
                {
                    if !self.pending_optical_cache_clears.contains(&slot) {
                        self.pending_optical_cache_clears.push(slot);
                    }
                }
            }
            "CFS_SLOT_APPLY" => {
                self.cfs_slots
                    .cmd_cfs_slot_apply(host, &gcmd, Some(&mut self.pid_profiles))?
            }
            "CFS_FILAMENT_SAVE" => {
                let _ = self.cfs_slots.cmd_cfs_filament_save(host, &gcmd)?;
            }
            "CFS_FILAMENT_DELETE" => self.cfs_slots.cmd_cfs_filament_delete(host, &gcmd)?,
            "CFS_TOOL_MAP" => {
                self.cfs_slots
                    .cmd_cfs_tool_map(host, &gcmd, self.cfs.fitted)?
            }
            "PID_PROFILE" => self.pid_profiles.cmd_pid_profile(host, &gcmd)?,
            // Section 2B: 4-Slot CFS
            "CFS_STATUS" => self.cfs.cmd_cfs_status(host, &mut self.motor_bus, transport)?,
            "CFS_QUERY" => {
                let _ = self
                    .cfs
                    .cmd_cfs_query(host, &mut self.motor_bus, transport, &gcmd)?;
            }
            "CFS_FEED_START" => {
                self.cfs
                    .cmd_cfs_feed_start(host, &mut self.motor_bus, transport, &gcmd)?
            }
            "CFS_FEED_STOP" => self
                .cfs
                .cmd_cfs_feed_stop(host, &mut self.motor_bus, transport)?,
            "CFS_PRELOAD" => {
                self.cfs
                    .cmd_cfs_preload(host, &mut self.motor_bus, transport, &gcmd)?
            }
            "CFS_RFID_READ" => {
                self.cfs
                    .cmd_cfs_rfid_read(host, &mut self.motor_bus, transport, &gcmd)?
            }
            "CFS_PURGE_POSITION" => self.cfs.cmd_cfs_purge_position(host, &gcmd)?,
            "CFS_PURGE_RETURN" => self.cfs.cmd_cfs_purge_return(host, &gcmd)?,
            "NOZZLE_WIPE" => self.cfs.cmd_nozzle_wipe(host, &gcmd)?,
            "CFS_CUTTER_POSITION" => self.cfs.cmd_cfs_cutter_position(host, &gcmd)?,
            "CFS_CUTTER_RETURN" => self.cfs.cmd_cfs_cutter_return(host, &gcmd)?,
            "CFS_CUTTER_SENSOR" => self.cfs.cmd_cfs_cutter_sensor(host),
            "CFS_CUTTER_CALIBRATE" => {
                self.cfs
                    .cmd_cfs_cutter_calibrate(host, &mut self.motor_bus, transport, &gcmd)?
            }
            "CFS_UNLOAD" => self.cfs.cmd_cfs_unload()?,
            "CFS_CUT_UNLOAD" => {
                self.cfs
                    .cmd_cfs_cut_unload(host, &mut self.motor_bus, transport, &gcmd)?
            }
            "CFS_LOAD" => {
                self.cfs
                    .cmd_cfs_load(host, &mut self.motor_bus, transport, &gcmd)?
            }
            "CFS_PURGE" => self.cfs.cmd_cfs_purge_with_slots(
                host,
                &mut self.motor_bus,
                transport,
                Some(&self.cfs_slots),
                &gcmd,
            )?,
            "CFS_PRINT_START" => self.cfs.cmd_cfs_print_start(
                host,
                &mut self.motor_bus,
                transport,
                Some(&self.cfs_slots),
                &gcmd,
            )?,
            "CFS_CHANGE_SLOT" => self.cfs.cmd_cfs_change_slot(
                host,
                &mut self.motor_bus,
                transport,
                Some(&self.cfs_slots),
                &gcmd,
            )?,
            "CFS_TOOLCHANGE" => self.cfs.cmd_cfs_toolchange(
                host,
                &mut self.motor_bus,
                transport,
                Some(&self.cfs_slots),
                &gcmd,
            )?,
            "CFS_CHANGE_RETRY" => self.cfs.cmd_cfs_change_retry_with_slots(
                host,
                &mut self.motor_bus,
                transport,
                Some(&self.cfs_slots),
            )?,
            "CFS_SLOT_STATS" => self.cfs.cmd_cfs_slot_stats(host, &gcmd)?,
            "CFS_RUNOUT_REFILL" => self.cfs.cmd_cfs_runout_refill_with_slots(
                host,
                &mut self.motor_bus,
                transport,
                Some(&self.cfs_slots),
                &gcmd,
            )?,
            "T0" => self
                .cfs
                .select_tool(host, &mut self.motor_bus, transport, &gcmd, 0)?,
            "T1" => self
                .cfs
                .select_tool(host, &mut self.motor_bus, transport, &gcmd, 1)?,
            "T2" => self
                .cfs
                .select_tool(host, &mut self.motor_bus, transport, &gcmd, 2)?,
            "T3" => self
                .cfs
                .select_tool(host, &mut self.motor_bus, transport, &gcmd, 3)?,
            // Section 3: hark_* suite
            "CHAMBER_HEAT" => self.chamber.cmd_chamber_heat(host, &gcmd)?,
            "CHAMBER_STATUS" => self.chamber.cmd_chamber_status(host),
            "PLR_STATUS" => self.plr.cmd_plr_status(host),
            "PLR_DISCARD" => self.plr.cmd_plr_discard(host),
            "PLR_RESUME" | "RESUME_INTERRUPTED_PRINT" => self.plr.cmd_plr_resume(
                host,
                &gcmd,
                self.cfs.fitted,
                self.cfs.cfg.purge_min_z,
                z_motor_names,
                z_align_retract_dist,
            )?,
            "SAFETY_STATUS" => {
                self.safety
                    .cmd_safety_status(host, &mut self.motor_bus, transport, &gcmd)?
            }
            "SAFETY_TEST" => self.safety.cmd_safety_test(host, &gcmd)?,
            "QUERY_FAN_CHECK" => self.fan_feedback.cmd_query_fan_check(host),
            "QUERY_PTC_FAN_CHECK" => self.fan_feedback.cmd_query_ptc_fan_check(host),
            "FAN_CHECK" => self.fans.cmd_fan_check(host, &gcmd)?,
            "FAN_HEALTH" => self.fans.cmd_fan_health(host),
            "FAN_MIN_CAL" => self.fans.cmd_fan_min_cal(host, &gcmd)?,
            "BED_POWER_CALIBRATE" => self.bed_power.cmd_bed_power_calibrate(host, &gcmd)?,
            "BED_POWER_STATUS" => self.bed_power.cmd_bed_power_status(host),
            "BED_POWER_SET" => self.bed_power.cmd_bed_power_set(host, &gcmd)?,
            "MAINTENANCE_STATUS" => self.maintenance.cmd_maintenance_status(host),
            "MAINTENANCE_DONE" => self.maintenance.cmd_maintenance_done(host, &gcmd)?,
            "FLOW_CAL_RUN" => {
                let _ = self.flow_cal.cmd_flow_cal_run(host, &gcmd, None)?;
            }
            "CALIBRATE_FLOW" => {
                self.calib
                    .cmd_calibrate_flow(host, &self.cfs_slots, self.cfs.fitted, &gcmd)?
            }
            "CALIBRATE_RETRACTION" => {
                self.calib
                    .cmd_calibrate_retraction(host, &self.cfs_slots, self.cfs.fitted, &gcmd)?
            }
            "CALIB_PICK" => self.calib.cmd_calib_pick(host, &gcmd)?,
            "CALIB_SET" => self.calib.cmd_calib_set(host, &mut self.cfs_slots, &gcmd)?,
            "CALIB_SKIP" => self.calib.cmd_calib_skip(host),
            "BED_MESH_CHECK" => {
                self.mesh_check
                    .cmd_bed_mesh_check(host, loaded_mesh, &gcmd)?
            }
            _ => return Ok(false),
        }
            Ok(true)
        })();
        if let Some((fitted, status, rev, tm, tm_file, tm_used)) = cfs_snap {
            if self.cfs.fitted != fitted
                || self.cfs_slots.revision != rev
                || self.cfs_slots.tool_map_used != tm_used
                || self.cfs_slots.tool_map_file != tm_file
                || self.cfs_slots.tool_map != tm
                || self.cfs.status != status
            {
                self.cfs_status_revision = self.cfs_status_revision.wrapping_add(1);
            }
        }
        res
    }

    /// Query a single Klippy printer object status owned by `k2_cfs_hark` in `O(1)` without
    /// serializing the other 18 suite status dictionaries.
    pub fn query_single_status(&self, host: &dyn HostAdapter, object_name: &str) -> Option<Value> {
        match object_name {
            "k2_motor_bus" => Some(self.motor_bus.get_status()),
            "hark_cfs_slots" => {
                let ps = host.print_state();
                Some(self.cfs_slots.get_status(self.cfs.fitted, &ps))
            }
            "hark_pid_profiles" => Some(self.pid_profiles.get_status()),
            "k2_cfs" => Some(self.cfs.get_status()),
            "hark_chamber" => Some(self.chamber.get_status(host)),
            "hark_plr" => Some(self.plr.get_status()),
            "hark_safety" => Some(self.safety.get_status()),
            "fan_feedback" => Some(self.fan_feedback.get_status()),
            "hark_fans" => Some(self.fans.get_status()),
            "hark_bed_power" => Some(self.bed_power.get_status()),
            "hark_maintenance" => Some(self.maintenance.get_status()),
            "hark_flow_cal" => Some(self.flow_cal.get_status()),
            "hark_calib" => Some(self.calib.get_status()),
            "hark_mesh_check" => Some(self.mesh_check.get_status()),
            _ if object_name.starts_with("temperature_sensor motor_") => {
                self.motor_bus.get_temp_sensor_statuses().remove(object_name)
            }
            _ => None,
        }
    }

    /// Collect all Klippy printer object status dictionaries owned by `k2_cfs_hark`.
    pub fn all_statuses(&self, host: &dyn HostAdapter) -> BTreeMap<String, Value> {
        let ps = host.print_state();
        let mut out = BTreeMap::new();
        out.insert("k2_motor_bus".into(), self.motor_bus.get_status());
        for (k, v) in self.motor_bus.get_temp_sensor_statuses() {
            out.insert(k, v);
        }
        out.insert(
            "hark_cfs_slots".into(),
            self.cfs_slots.get_status(self.cfs.fitted, &ps),
        );
        out.insert("hark_pid_profiles".into(), self.pid_profiles.get_status());
        out.insert("k2_cfs".into(), self.cfs.get_status());
        out.insert("hark_chamber".into(), self.chamber.get_status(host));
        out.insert("hark_plr".into(), self.plr.get_status());
        out.insert("hark_safety".into(), self.safety.get_status());
        out.insert("fan_feedback".into(), self.fan_feedback.get_status());
        out.insert("hark_fans".into(), self.fans.get_status());
        out.insert("hark_bed_power".into(), self.bed_power.get_status());
        out.insert("hark_maintenance".into(), self.maintenance.get_status());
        out.insert("hark_flow_cal".into(), self.flow_cal.get_status());
        out.insert("hark_calib".into(), self.calib.get_status());
        out.insert("hark_mesh_check".into(), self.mesh_check.get_status());
        out
    }
}

// ============================================================================
// Section 4: Comprehensive Unit Tests (`#[cfg(test)] mod tests`)
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;
    use std::sync::atomic::{AtomicU64, Ordering};

    struct TempTestDir {
        path: PathBuf,
    }

    impl TempTestDir {
        fn new(label: &str) -> Self {
            static SEQ: AtomicU64 = AtomicU64::new(1);
            let id = SEQ.fetch_add(1, Ordering::Relaxed);
            let path = std::env::temp_dir().join(format!(
                "k2_cfs_hark_test_{label}_{}_{id}",
                std::process::id()
            ));
            let _ = fs::remove_dir_all(&path);
            fs::create_dir_all(&path).expect("create temp test dir");
            Self { path }
        }
    }

    impl Drop for TempTestDir {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.path);
        }
    }

    #[derive(Default)]
    struct MockHost {
        now: f64,
        wall: f64,
        infos: Vec<String>,
        raws: Vec<String>,
        gcodes: Vec<String>,
        ps: PrintStateSnapshot,
        th: ToolheadSnapshot,
        fans: FxHashMap<String, FanReading>,
        nozzle_filament: Option<bool>,
        cutter_returned: Option<bool>,
        chamber_calls: Vec<(f64, f64)>,
        pid_calls: Vec<(String, f64, f64, f64, Option<f64>)>,
        restored_z: Option<f64>,
        restored_meshes: Vec<Option<Value>>,
        chamber_fan: Option<(f64, i64)>,
        bed_mesh: Option<Value>,
        z_frame: Option<PlrZFrame>,
        past_e_pos: Option<f64>,
        autotune_result: Option<(f64, f64, f64)>,
        flow_rest_queue: VecDeque<(f64, f64)>,
        flow_step_fn: Option<Box<dyn FnMut(f64) -> Option<(f64, Vec<f64>)>>>,
        fail_gcode_containing: Option<String>,
        on_gcode: Option<Box<dyn FnMut(&str, &mut ToolheadSnapshot, &mut Option<bool>, &mut Option<bool>)>>,
    }

    impl MockHost {
        fn new() -> Self {
            Self {
                now: 100.0,
                wall: 1_765_000_000.0,
                ps: PrintStateSnapshot::default(),
                th: ToolheadSnapshot::default(),
                cutter_returned: Some(true),
                nozzle_filament: Some(false),
                ..Default::default()
            }
        }
    }

    impl HostAdapter for MockHost {
        fn monotonic(&self) -> f64 {
            self.now
        }
        fn wall_time(&self) -> f64 {
            self.wall
        }
        fn pause(&mut self, seconds: f64) {
            self.now += seconds.max(0.0);
            self.wall += seconds.max(0.0);
        }
        fn respond_info(&mut self, msg: &str) {
            self.infos.push(msg.to_string());
        }
        fn respond_raw(&mut self, line: &str) {
            self.raws.push(line.to_string());
        }
        fn run_gcode(&mut self, script: &str) -> Result<(), String> {
            if let Some(pat) = &self.fail_gcode_containing {
                if script.contains(pat.as_str()) {
                    return Err(format!("simulated gcode failure matching {pat:?}"));
                }
            }
            self.gcodes.push(script.to_string());
            for raw_line in script.lines() {
                let line = raw_line.trim();
                if let Some(rest) = line.strip_prefix("G1 ") {
                    for tok in rest.split_whitespace() {
                        if let Some(xs) = tok.strip_prefix('X') {
                            if let Ok(v) = xs.parse::<f64>() {
                                self.th.position[0] = v;
                                self.th.gcode_position[0] = v;
                            }
                        } else if let Some(ys) = tok.strip_prefix('Y') {
                            if let Ok(v) = ys.parse::<f64>() {
                                self.th.position[1] = v;
                                self.th.gcode_position[1] = v;
                            }
                        } else if let Some(zs) = tok.strip_prefix('Z') {
                            if let Ok(v) = zs.parse::<f64>() {
                                self.th.position[2] = v;
                                self.th.gcode_position[2] = v;
                            }
                        }
                    }
                }
            }
            if let Some(mut cb) = self.on_gcode.take() {
                cb(
                    script,
                    &mut self.th,
                    &mut self.nozzle_filament,
                    &mut self.cutter_returned,
                );
                self.on_gcode = Some(cb);
            }
            Ok(())
        }
        fn print_state(&self) -> PrintStateSnapshot {
            self.ps.clone()
        }
        fn toolhead_state(&self) -> ToolheadSnapshot {
            self.th.clone()
        }
        fn fan_state(&self, name: &str) -> Option<FanReading> {
            self.fans.get(name).copied()
        }
        fn nozzle_filament_detected(&self) -> Option<bool> {
            self.nozzle_filament
        }
        fn cutter_switch_returned(&self) -> Option<bool> {
            self.cutter_returned
        }
        fn set_chamber_heater(&mut self, target: f64, max_power: f64) {
            self.th.chamber_target = target;
            self.chamber_calls.push((target, max_power));
        }
        fn set_heater_pid(
            &mut self,
            heater: &str,
            kp: f64,
            ki: f64,
            kd: f64,
            max_power: Option<f64>,
        ) {
            self.pid_calls
                .push((heater.to_string(), kp, ki, kd, max_power));
        }
        fn run_pid_autotune(
            &mut self,
            _heater: &str,
            _target: f64,
        ) -> Result<(f64, f64, f64), String> {
            self.autotune_result
                .ok_or_else(|| "no mock autotune configured".to_string())
        }
        fn set_toolhead_z_position(&mut self, new_z: f64) {
            self.th.position[2] = new_z;
            self.restored_z = Some(new_z);
        }
        fn past_extruder_position(&self) -> Option<f64> {
            self.past_e_pos
        }
        fn chamber_fan_state(&self) -> Option<(f64, i64)> {
            self.chamber_fan
        }
        fn bed_mesh_state(&self) -> Option<Value> {
            self.bed_mesh.clone()
        }
        fn restore_bed_mesh(&mut self, mesh: Option<&Value>) -> Result<(), String> {
            self.restored_meshes.push(mesh.cloned());
            Ok(())
        }
        fn z_frame_state(&self) -> (Option<PlrZFrame>, f64, Option<Vec<f64>>) {
            (self.z_frame.clone(), PI * 0.875 * 0.875, None)
        }
        fn read_flow_cal_rest(&mut self, _relax_s: f64) -> Result<Option<(f64, f64)>, String> {
            Ok(self.flow_rest_queue.pop_front())
        }
        fn run_flow_cal_step(
            &mut self,
            flow_mm3_s: f64,
            _step_time_s: f64,
            _extra_s: f64,
            _settle_s: f64,
            _extrude_accel: f64,
        ) -> Result<Option<(f64, Vec<f64>)>, String> {
            match self.flow_step_fn.as_mut() {
                Some(cb) => Ok(cb(flow_mm3_s)),
                None => Err("FLOW_CAL_RUN needs [pa_pressure_log]".to_string()),
            }
        }
    }

    #[derive(Clone)]
    struct SimMotorState {
        params: FxHashMap<u8, f64>,
        protection: [u8; 5],
        mcu_temp: f32,
        stall_mode: u8,
        drop_protection_reply: bool,
        calib_offset_reply: Vec<u8>,
        calib_encoder_replies: VecDeque<Vec<u8>>,
        trace_armed: bool,
        trace_decimation: u8,
        trace_samples: Vec<[u8; 8]>,
        err_detail_payload: Option<Vec<u8>>,
        fw_version: String,
        baud: u32,
    }

    impl Default for SimMotorState {
        fn default() -> Self {
            let mut params = FxHashMap::default();
            for &pid in &STARTUP_PARAM_IDS {
                params.insert(pid, if pid == 0x09 { 1.25 } else { 10.0 });
            }
            params.insert(0x46, 300.0); // Default stock flash Kp=300 before override
            params.insert(0x29, 2.05); // Extruder R (~2.0 ohm)
            params.insert(0x2B, 0.0463); // Extruder Ke (~0.0463)
            Self {
                params,
                protection: [0, 0, 0, 0, 0],
                mcu_temp: 42.5,
                stall_mode: 2,
                drop_protection_reply: false,
                calib_offset_reply: {
                    let mut p = vec![CALIBRATION_OK_OFFSET];
                    p.extend_from_slice(&0.42_f32.to_le_bytes());
                    p.extend_from_slice(&1024.0_f32.to_le_bytes());
                    p
                },
                calib_encoder_replies: VecDeque::new(),
                trace_armed: false,
                trace_decimation: 1,
                trace_samples: Vec::new(),
                err_detail_payload: None,
                fw_version: "k2foc_03_022".to_string(),
                baud: 230_400,
            }
        }
    }

    struct MockTransport {
        motors: FxHashMap<u8, SimMotorState>,
        e_addr: u8,
        has_e: bool,
        last_e_timeout_ms: Option<u32>,
        e_calls: Vec<(usize, u32)>,
        drop_e_replies_remaining: usize,
        monitor_configs: Vec<Value>,
        monitor_snapshot: Option<Value>,
        wake_pins: FxHashMap<(String, String), u8>,
        wake_history: Vec<(String, String, u8)>,
        fail_wake_set_on_call: Option<usize>,
        wake_set_calls: usize,
        sys_param_writes: Vec<(u8, u8, f64)>,
        // CFS state (addr 0x01)
        cfs_present: bool,
        cfs_uniid: [u8; 12],
        cfs_slots_mask: u8,
        cfs_active_mask: u8,
        cfs_box_mode: u8,
        cfs_box_state: u8,
        cfs_hub_mask: u8,
        cfs_buffer_state: u8,
        cfs_temp_c: i8,
        cfs_humidity: u8,
        cfs_wheel_mm: f32,
        cfs_remain: [u8; 4],
        cfs_rfid_ascii: String,
        cfs_measuring_queue: VecDeque<Vec<u8>>,
        cfs_stage5_errors: VecDeque<u8>,
        cfs_stage7_status: u8,
        cfs_tx_log: Vec<Vec<u8>>,
        on_cfs_stage5_ok: Option<Box<dyn FnMut()>>,
        bus_baud: u32,
        baud_history: Vec<u32>,
    }

    impl MockTransport {
        fn new() -> Self {
            let mut motors = FxHashMap::default();
            for addr in [0x81u8, 0x82, 0x83, 0x84, 0x85] {
                motors.insert(addr, SimMotorState::default());
            }
            let mut wake_pins = FxHashMap::default();
            wake_pins.insert(("mcu".into(), "PB9".into()), 1);
            wake_pins.insert(("mcu".into(), "PB10".into()), 1);
            wake_pins.insert(("mcu".into(), "PB7".into()), 0);
            wake_pins.insert(("mcu".into(), "PB8".into()), 1);
            wake_pins.insert(("mcu".into(), "PB5".into()), 1);
            wake_pins.insert(("mcu".into(), "PB6".into()), 0);
            wake_pins.insert(("mcu".into(), "PA1".into()), 0);
            wake_pins.insert(("mcu".into(), "PB15".into()), 0);
            wake_pins.insert(("nozzle_mcu".into(), "PB4".into()), 1);
            wake_pins.insert(("nozzle_mcu".into(), "PB5".into()), 1);
            Self {
                motors,
                e_addr: 0x85,
                has_e: true,
                last_e_timeout_ms: None,
                e_calls: Vec::new(),
                drop_e_replies_remaining: 0,
                monitor_configs: Vec::new(),
                monitor_snapshot: None,
                wake_pins,
                wake_history: Vec::new(),
                fail_wake_set_on_call: None,
                wake_set_calls: 0,
                sys_param_writes: Vec::new(),
                cfs_present: true,
                cfs_uniid: [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12],
                cfs_slots_mask: 0x0F,
                cfs_active_mask: 0x00,
                cfs_box_mode: CFS_BOX_MODE_IDLE,
                cfs_box_state: 0,
                cfs_hub_mask: 0,
                cfs_buffer_state: 1,
                cfs_temp_c: 24,
                cfs_humidity: 31,
                cfs_wheel_mm: 125.5,
                cfs_remain: [85, 60, 100, 40],
                cfs_rfid_ascii:
                    "A:71526CR0101010010#FFFFFF0330000123000000;B:none;"
                        .to_string(),
                cfs_measuring_queue: VecDeque::new(),
                cfs_stage5_errors: VecDeque::new(),
                cfs_stage7_status: CFS_STATUS_OK,
                cfs_tx_log: Vec::new(),
                on_cfs_stage5_ok: None,
                bus_baud: 230_400,
                baud_history: Vec::new(),
            }
        }

        fn handle_motor_frame(&mut self, addr: u8, payload: &[u8]) -> Vec<u8> {
            if addr == 0xFF {
                if payload == HANDSHAKE_PAYLOAD {
                    return bus_proto::build_frame(
                        self.e_addr,
                        &[0x00, FUNC_READ_ADDR, self.e_addr],
                    )
                    .unwrap();
                }
                return Vec::new();
            }
            let Some(m) = self.motors.get_mut(&addr) else {
                return Vec::new();
            };
            let func = payload.get(1).copied().unwrap_or(0);
            match func {
                FUNC_READ_ADDR => {
                    if payload.get(2) == Some(&0x02) {
                        bus_proto::build_frame(addr, &[0x00, FUNC_READ_ADDR, addr]).unwrap()
                    } else {
                        Vec::new()
                    }
                }
                0x0C => match payload.get(2).copied() {
                    Some(0x0B) => {
                        if m.drop_protection_reply {
                            return Vec::new();
                        }
                        let mut p = vec![m.protection[0], 0x0C];
                        p.extend_from_slice(&m.protection[1..5]);
                        p.extend_from_slice(&[0, 0, 0, 0]);
                        bus_proto::build_frame(addr, &p).unwrap()
                    }
                    Some(0x05) => {
                        m.protection = [0, 0, 0, 0, 0];
                        bus_proto::build_frame(addr, &[0x00, 0x0C, 0x00]).unwrap()
                    }
                    _ => Vec::new(),
                },
                FUNC_STALL_MODE => {
                    let mode = payload.get(2).copied().unwrap_or(2);
                    m.stall_mode = mode;
                    bus_proto::build_frame(addr, &[0x00, FUNC_STALL_MODE, mode]).unwrap()
                }
                FUNC_GET => {
                    let ch = payload.get(2).copied().unwrap_or(0xFF);
                    let mut p = vec![0x00, FUNC_GET];
                    match ch {
                        bus_proto::GET_RESERVED => p.extend_from_slice(&0u32.to_le_bytes()),
                        bus_proto::GET_POS_REF => p.extend_from_slice(&1.5000_f32.to_le_bytes()),
                        bus_proto::GET_SPD_REF => p.extend_from_slice(&39.27_f32.to_le_bytes()),
                        bus_proto::GET_ID_REF => p.extend_from_slice(&0.0_f32.to_le_bytes()),
                        bus_proto::GET_IQ_REF => p.extend_from_slice(&0.42_f32.to_le_bytes()),
                        bus_proto::GET_POS_FDB => p.extend_from_slice(&1.4996_f32.to_le_bytes()),
                        bus_proto::GET_SPD_FDB => p.extend_from_slice(&39.20_f32.to_le_bytes()),
                        bus_proto::GET_ID_FDB => p.extend_from_slice(&(-0.03_f32).to_le_bytes()),
                        bus_proto::GET_IQ_FDB => p.extend_from_slice(&0.41_f32.to_le_bytes()),
                        bus_proto::GET_IA_FDB => p.extend_from_slice(&0.28_f32.to_le_bytes()),
                        bus_proto::GET_IB_FDB => p.extend_from_slice(&(-0.30_f32).to_le_bytes()),
                        bus_proto::GET_STEP_PULSE_CNT => {
                            p.extend_from_slice(&(-640_i32).to_le_bytes())
                        }
                        bus_proto::GET_CTRL_STATE => p.extend_from_slice(&3_u32.to_le_bytes()),
                        bus_proto::GET_EN_PIN_PB5 => p.extend_from_slice(&0_u32.to_le_bytes()),
                        bus_proto::GET_ZAZEN_ACTIVE => p.extend_from_slice(&1_u32.to_le_bytes()),
                        bus_proto::GET_ENCODER_RAW_15B => {
                            p.extend_from_slice(&7831_u32.to_le_bytes())
                        }
                        bus_proto::GET_ENCODER_POS => p.extend_from_slice(&7831_i32.to_le_bytes()),
                        GET_MCU_TEMP => p.extend_from_slice(&m.mcu_temp.to_le_bytes()),
                        bus_proto::GET_VBUS => p.extend_from_slice(&24.62_f32.to_le_bytes()),
                        _ => return Vec::new(),
                    }
                    bus_proto::build_frame(addr, &p).unwrap()
                }
                FUNC_SYS_PARAM => match payload.get(2).copied() {
                    Some(SYS_PARAM_READ) => {
                        let pid = payload[3];
                        let val = m.params.get(&pid).copied().unwrap_or(0.0);
                        let vtype = bus_proto::default_param_type(pid);
                        let mut p = vec![0x00, FUNC_SYS_PARAM];
                        match vtype {
                            ParamType::Float => p.extend_from_slice(&(val as f32).to_le_bytes()),
                            ParamType::Int16 => {
                                p.extend_from_slice(&(val.round() as i16).to_le_bytes())
                            }
                            ParamType::Uint16 => {
                                p.extend_from_slice(&(val.round() as u16).to_le_bytes())
                            }
                            ParamType::Int32 => {
                                p.extend_from_slice(&(val.round() as i32).to_le_bytes())
                            }
                            ParamType::Uint32 => {
                                p.extend_from_slice(&(val.round() as u32).to_le_bytes())
                            }
                        }
                        bus_proto::build_frame(addr, &p).unwrap()
                    }
                    Some(SYS_PARAM_WRITE) => {
                        let pid = payload[3];
                        let vtype = bus_proto::default_param_type(pid);
                        let val = bus_proto::decode_param_f64(&payload[4..], vtype).unwrap_or(0.0);
                        m.params.insert(pid, val);
                        self.sys_param_writes.push((addr, pid, val));
                        bus_proto::build_frame(addr, &[0x00, FUNC_SYS_PARAM, 0x01]).unwrap()
                    }
                    Some(SYS_PARAM_APPLY) => {
                        bus_proto::build_frame(addr, &[0x00, FUNC_SYS_PARAM, 0x03]).unwrap()
                    }
                    _ => Vec::new(),
                },
                FUNC_ELEC_OFFSET_CALIBRATE => {
                    let mut p = vec![0x00, FUNC_ELEC_OFFSET_CALIBRATE];
                    p.extend_from_slice(&m.calib_offset_reply);
                    bus_proto::build_frame(addr, &p).unwrap()
                }
                FUNC_ENCODER_CALIBRATE => {
                    if let Some(next) = m.calib_encoder_replies.pop_front() {
                        let mut p = vec![0x00, FUNC_ENCODER_CALIBRATE];
                        p.extend_from_slice(&next);
                        bus_proto::build_frame(addr, &p).unwrap()
                    } else {
                        bus_proto::build_frame(
                            addr,
                            &[0x00, FUNC_ENCODER_CALIBRATE, CALIBRATION_OK_ENCODER],
                        )
                        .unwrap()
                    }
                }
                bus_proto::FUNC_TRACE_RING => match payload.get(2).copied() {
                    Some(bus_proto::TRACE_SUB_STATUS) => {
                        let cap = (m.trace_samples.len() as u16).to_le_bytes();
                        let mut flags = 0u8;
                        if m.trace_armed {
                            flags |= 1 << 0;
                        }
                        if !m.trace_samples.is_empty() {
                            flags |= 1 << 1;
                            if !m.trace_armed {
                                flags |= 1 << 2;
                            }
                        }
                        bus_proto::build_frame(
                            addr,
                            &[0x00, bus_proto::FUNC_TRACE_RING, cap[0], cap[1], flags],
                        )
                        .unwrap()
                    }
                    Some(bus_proto::TRACE_SUB_ARM) => {
                        let decim = payload.get(3).copied().unwrap_or(1).clamp(1, 32);
                        m.trace_decimation = decim;
                        m.trace_armed = true;
                        m.trace_samples.clear();
                        bus_proto::build_frame(
                            addr,
                            &[0x00, bus_proto::FUNC_TRACE_RING, 0x00, decim],
                        )
                        .unwrap()
                    }
                    Some(bus_proto::TRACE_SUB_READ_CHUNK) if payload.len() >= 6 => {
                        let start = u16::from_le_bytes([payload[3], payload[4]]) as usize;
                        let req = (payload[5] as usize)
                            .clamp(1, bus_proto::TRACE_MAX_SAMPLES_PER_CHUNK);
                        let st = start.min(m.trace_samples.len());
                        let avail = m.trace_samples.len().saturating_sub(st);
                        let n = avail.min(req);
                        let idx_le = (st as u16).to_le_bytes();
                        let mut p = vec![
                            0x00,
                            bus_proto::FUNC_TRACE_RING,
                            idx_le[0],
                            idx_le[1],
                            n as u8,
                            m.trace_decimation,
                        ];
                        for s in &m.trace_samples[st..st + n] {
                            p.extend_from_slice(s);
                        }
                        let wire = bus_proto::build_frame(addr, &p).unwrap();
                        assert!(
                            wire.len() <= 58,
                            "trace chunk wire frame must stay <= 58B for nozzle_mcu bridge"
                        );
                        wire
                    }
                    _ => Vec::new(),
                },
                bus_proto::FUNC_ERR_DETAIL => {
                    if let Some(ref p) = m.err_detail_payload {
                        let mut frame_p = vec![m.protection[0], bus_proto::FUNC_ERR_DETAIL];
                        frame_p.extend_from_slice(p);
                        bus_proto::build_frame(addr, &frame_p).unwrap()
                    } else {
                        Vec::new()
                    }
                }
                0x0F => {
                    let mut frame_p = vec![0x00, 0x0F];
                    frame_p.extend_from_slice(m.fw_version.as_bytes());
                    bus_proto::build_frame(addr, &frame_p).unwrap()
                }
                0x0D if payload.len() >= 5 && payload[3] == 0xA5 && payload[4] == 0x5A => {
                    let code = payload[2];
                    m.baud = match code {
                        1 => 625_000,
                        2 => 1_250_000,
                        _ => 230_400,
                    };
                    bus_proto::build_frame(addr, &[0x00, 0x0D, code]).unwrap()
                }
                _ => Vec::new(),
            }
        }

        fn handle_cfs_frame(&mut self, addr: u8, payload: &[u8]) -> Vec<u8> {
            if !self.cfs_present {
                return Vec::new();
            }
            self.cfs_tx_log.push(payload.to_vec());
            if payload == [0x00, 0xA2] {
                let mut p = vec![0x00, 0xA2, 0x01, 0x00];
                p.extend_from_slice(&self.cfs_uniid);
                return bus_proto::build_frame(addr, &p).unwrap();
            }
            if payload.first() != Some(&0xFF) || payload.len() < 2 {
                return Vec::new();
            }
            let op = payload[1];
            match op {
                0x0A => {
                    if let Some(queued_payload) = self.cfs_measuring_queue.pop_front() {
                        return bus_proto::build_frame(addr, &queued_payload).unwrap();
                    }
                    let p = vec![
                        CFS_STATUS_OK,
                        0x0A,
                        self.cfs_temp_c as u8,
                        self.cfs_humidity,
                        0x00,
                        self.cfs_box_state,
                        self.cfs_active_mask,
                        self.cfs_active_mask,
                    ];
                    bus_proto::build_frame(addr, &p).unwrap()
                }
                0x0C => bus_proto::build_frame(addr, &[CFS_STATUS_OK, 0x0C, self.cfs_box_mode])
                    .unwrap(),
                0x05 => {
                    bus_proto::build_frame(addr, &[CFS_STATUS_OK, 0x05, self.cfs_buffer_state])
                        .unwrap()
                }
                0x03 => {
                    let mut p = vec![CFS_STATUS_OK, 0x03];
                    p.extend_from_slice(&self.cfs_remain);
                    bus_proto::build_frame(addr, &p).unwrap()
                }
                0x08 => {
                    let sub = payload.get(2).copied().unwrap_or(0);
                    let mask = if sub == 0x01 {
                        self.cfs_hub_mask
                    } else {
                        self.cfs_slots_mask
                    };
                    bus_proto::build_frame(addr, &[CFS_STATUS_OK, 0x08, mask]).unwrap()
                }
                0x14 => {
                    let mut p = vec![CFS_STATUS_OK, 0x14];
                    p.extend_from_slice(b"150CFS001");
                    bus_proto::build_frame(addr, &p).unwrap()
                }
                0x15 => bus_proto::build_frame(addr, &[CFS_STATUS_OK, 0x15, 0x00]).unwrap(),
                0x0E => {
                    let mut p = vec![CFS_STATUS_OK, 0x0E];
                    p.extend_from_slice(&self.cfs_wheel_mm.to_be_bytes());
                    bus_proto::build_frame(addr, &p).unwrap()
                }
                0x02 => {
                    let mut p = vec![CFS_STATUS_OK, 0x02];
                    p.extend_from_slice(self.cfs_rfid_ascii.as_bytes());
                    bus_proto::build_frame(addr, &p).unwrap()
                }
                0x04 => {
                    let mask = payload.get(2).copied().unwrap_or(0);
                    let mode = payload.get(3).copied().unwrap_or(CFS_MODE_IDLE);
                    if mode == CFS_MODE_PRINT {
                        self.cfs_active_mask = mask;
                        self.cfs_hub_mask = mask;
                        self.cfs_box_state = CFS_BOX_STATE_PRINT;
                    } else {
                        self.cfs_box_state = 0;
                    }
                    self.cfs_box_mode = CFS_BOX_MODE_IDLE;
                    bus_proto::build_frame(addr, &[CFS_STATUS_OK, 0x04]).unwrap()
                }
                0x0F | 0x0D => bus_proto::build_frame(addr, &[CFS_STATUS_OK, op]).unwrap(),
                0x11 => {
                    if payload.get(3) == Some(&0x01) {
                        self.cfs_active_mask = 0;
                        self.cfs_hub_mask = 0;
                    }
                    bus_proto::build_frame(addr, &[CFS_STATUS_OK, 0x11]).unwrap()
                }
                0x10 => {
                    let mask = payload.get(2).copied().unwrap_or(0);
                    let stage = payload.get(3).copied().unwrap_or(0);
                    match stage {
                        0 | 4 | 6 => {
                            self.cfs_hub_mask = mask;
                            bus_proto::build_frame(addr, &[CFS_STATUS_OK, 0x10]).unwrap()
                        }
                        5 => {
                            if let Some(err_code) = self.cfs_stage5_errors.pop_front() {
                                return bus_proto::build_frame(addr, &[err_code, 0x10]).unwrap();
                            }
                            if let Some(cb) = self.on_cfs_stage5_ok.as_mut() {
                                cb();
                            }
                            bus_proto::build_frame(addr, &[CFS_STATUS_OK, 0x10]).unwrap()
                        }
                        7 => bus_proto::build_frame(addr, &[self.cfs_stage7_status, 0x10]).unwrap(),
                        _ => bus_proto::build_frame(addr, &[CFS_STATUS_OK, 0x10]).unwrap(),
                    }
                }
                _ => Vec::new(),
            }
        }
    }

    impl MotorBusTransport for MockTransport {
        fn rs485_xfer(
            &mut self,
            addr: u8,
            payload: &[u8],
            _read_len: usize,
            _timeout_ms: u64,
            _mode: CheckMode,
            _retry: Option<bool>,
        ) -> Result<BusXferOutcome, String> {
            bus_proto::validate_motor_tx_safety(addr, payload)?;
            let resp = if addr == 0x01 {
                self.handle_cfs_frame(addr, payload)
            } else {
                self.handle_motor_frame(addr, payload)
            };
            Ok(BusXferOutcome {
                resp,
                ..Default::default()
            })
        }

        fn configure_monitor(&mut self, cfg: &Value) -> bool {
            self.monitor_configs.push(cfg.clone());
            true
        }

        fn get_monitor(&mut self) -> Option<Value> {
            self.monitor_snapshot.clone()
        }

        fn set_bus_baud(
            &mut self,
            baud: u32,
            _verify_addrs: &[u8],
            force: bool,
        ) -> Result<SetBaudOutcome, String> {
            if !matches!(baud, 230_400 | 625_000 | 1_250_000) {
                return Err(format!("unsupported baud {baud}"));
            }
            if baud != 230_400 && self.cfs_present && !force {
                return Err("stock CFS hub detected".to_string());
            }
            let prev = self.bus_baud;
            self.bus_baud = baud;
            self.baud_history.push(baud);
            Ok(SetBaudOutcome {
                ok: true,
                baud,
                previous_baud: prev,
                fast_open_source_bus: baud != 230_400,
                verified_addrs: vec![
                    "0x81:k2foc_03_023".into(),
                    "0x82:k2foc_03_023".into(),
                    "0x21:k2b0_023_002".into(),
                    "0x11:k2r0_010_002".into(),
                ],
                detail: format!("mock switched {prev} -> {baud}"),
            })
        }

        fn bus_baud(&self) -> u32 {
            self.bus_baud
        }

        fn has_e_bridge(&self) -> bool {
            self.has_e
        }

        fn e_transparent_send(
            &mut self,
            write: &[u8],
            timeout_ms: u32,
        ) -> Result<Vec<u8>, String> {
            self.e_calls.push((write.len(), timeout_ms));
            if !write.is_empty() {
                self.last_e_timeout_ms = Some(timeout_ms);
            }
            if self.drop_e_replies_remaining > 0 {
                self.drop_e_replies_remaining -= 1;
                return Ok(Vec::new());
            }
            if write.is_empty() {
                let addr = self.e_addr;
                if let Some(m) = self.motors.get_mut(&addr) {
                    if let Some(next) = m.calib_encoder_replies.pop_front() {
                        let mut p = vec![0x00, FUNC_ENCODER_CALIBRATE];
                        p.extend_from_slice(&next);
                        return bus_proto::build_frame(addr, &p);
                    }
                }
                return Ok(Vec::new());
            }
            let parsed = bus_proto::parse_frame(write)?;
            let mut orig_payload = Vec::with_capacity(2 + parsed.payload.len());
            orig_payload.push(parsed.status);
            orig_payload.push(parsed.func);
            orig_payload.extend_from_slice(&parsed.payload);
            bus_proto::validate_motor_tx_safety(parsed.addr, &orig_payload)?;
            Ok(self.handle_motor_frame(parsed.addr, &orig_payload))
        }

        fn read_wake_pin(&mut self, chip: &str, pin: &str) -> Result<u8, String> {
            Ok(*self
                .wake_pins
                .get(&(chip.to_string(), pin.to_string()))
                .unwrap_or(&0))
        }

        fn set_wake_pin(&mut self, chip: &str, pin: &str, level: u8) -> Result<(), String> {
            self.wake_set_calls += 1;
            if self.fail_wake_set_on_call == Some(self.wake_set_calls) {
                return Err(format!("simulated GPIO write failure on {chip}:{pin}"));
            }
            self.wake_pins
                .insert((chip.to_string(), pin.to_string()), level);
            self.wake_history
                .push((chip.to_string(), pin.to_string(), level));
            Ok(())
        }
    }

    #[test]
    fn test_motor_tx_safety_blocklist_and_sys_params() {
        let (name, pid, ty) = lookup_sys_param_by_name("CONTROLLER_POS_LOOP_PID_PARAM_KP")
            .expect("lookup 0x46 by case-insensitive name");
        assert_eq!(name, "controller_pos_loop_pid_param_kp");
        assert_eq!(pid, 0x46);
        assert_eq!(ty, ParamType::Float);
        assert_eq!(SYS_PARAMS_TABLE.len(), 55);

        // Allowed RAM write to 0x46 succeeds
        let ok_payload = build_sys_param_write(0x46, 100.0, ParamType::Float)
            .expect("0x46 RAM write must be allowed");
        assert_eq!(&ok_payload[..4], &[0x00, 0x06, 0x01, 0x46]);

        // Blocked calibration & FAL IDs must be rejected before hitting the bus
        for &blocked_id in &[0x09u8, 0x0A, 0x19, 0x5E, 0x6E] {
            let vtype = bus_proto::default_param_type(blocked_id);
            assert!(
                build_sys_param_write(blocked_id, 1.0, vtype).is_err(),
                "param 0x{blocked_id:02x} write must be blocked"
            );
            let mut cfg = K2MotorBusConfig::default();
            assert!(
                cfg.add_param_override("x", &format!("0x{blocked_id:02x}"), 1.0)
                    .is_err()
            );
        }

        // Opcode 0x07 (flash write) must be rejected by `K2MotorBus::xfer`
        let mut bus = K2MotorBus::new(K2MotorBusConfig::default());
        let mut tr = MockTransport::new();
        let err = bus
            .xfer(&mut tr, 0x81, &[0x00, 0x07, 0x01, 0x46], 64, 0.2, None, None)
            .expect_err("0x07 flash write must be blocked");
        assert!(err.contains("0x07") || err.contains("flash"));
    }

    #[test]
    fn test_motor_wake_handshake_gpio_restore_and_mcu_temp_sensors() {
        let mut host = MockHost::new();
        let mut tr = MockTransport::new();
        // Inject near-zero 0x09 calibration on Y and bus-default R/Ke on extruder E
        tr.motors.get_mut(&0x82).unwrap().params.insert(0x09, 0.01);
        tr.motors.get_mut(&0x85).unwrap().params.insert(0x29, 0.78);
        tr.motors
            .get_mut(&0x85)
            .unwrap()
            .params
            .insert(0x2B, 0.098_676_056);

        let initial_pins = tr.wake_pins.clone();
        let mut cfg = K2MotorBusConfig::default();
        cfg.add_param_override("x", "controller_pos_loop_pid_param_kp", 100.0)
            .unwrap();
        let mut bus = K2MotorBus::new(cfg);

        assert!(bus.wake_motors(&mut host, &mut tr).unwrap());
        assert!(bus.motors_ready);
        assert_eq!(tr.wake_pins, initial_pins, "wake pins must be restored");
        assert_eq!(bus.extruder_addr, 0x85);
        assert_eq!(bus.e_reported_addr, Some(0x85));
        assert_eq!(bus.calibration_warnings.len(), 2);

        // Temperature polling + hysteresis warning above 100 C
        tr.motors.get_mut(&0x81).unwrap().mcu_temp = 54.3;
        tr.motors.get_mut(&0x82).unwrap().mcu_temp = 104.2;
        let temps = bus.read_temps(&mut host, &mut tr).unwrap();
        assert_eq!(temps.get("x"), Some(&54.3));
        assert_eq!(temps.get("y"), Some(&104.2));
        assert!(host.raws.iter().any(|r| r.contains("Motor Y controller MCU at 104 C")));

        let sensors = bus.get_temp_sensor_statuses();
        let x_sensor = sensors
            .get("temperature_sensor motor_x_mcu")
            .expect("motor_x_mcu status");
        assert_eq!(x_sensor["temperature"], json!(54.3));
        assert_eq!(x_sensor["measured_min_temp"], json!(54.3));
        assert_eq!(x_sensor["measured_max_temp"], json!(54.3));
    }

    #[test]
    fn test_g6_motor_x_kp_self_healing_and_idempotence() {
        let mut host = MockHost::new();
        let mut tr = MockTransport::new();
        let mut cfg = K2MotorBusConfig::default();
        cfg.add_param_override("x", "0x46", 100.0).unwrap();
        let mut bus = K2MotorBus::new(cfg);
        assert!(bus.wake_motors(&mut host, &mut tr).unwrap());

        // After startup override, motor X 0x46 is 100.0 and x_kp_unrestored is false.
        assert_eq!(bus.get_status()["x_kp_unrestored"], json!(false));
        assert_eq!(
            tr.motors[&0x81].params[&0x46],
            100.0,
            "startup override must set X Kp=100"
        );

        // Simulate XY homing macro stiffening motor X Kp to 300.0.
        let stiffen =
            GcodeParams::parse_line("MOTOR_SYS_PARAM MOTOR=x ID=0x46 DATA=1 PARAMS=300");
        bus.cmd_motor_sys_param(&mut host, &mut tr, &stiffen)
            .unwrap();
        assert_eq!(tr.motors[&0x81].params[&0x46], 300.0);
        assert_eq!(bus.get_status()["x_kp_unrestored"], json!(true));

        // Simulate interrupted homing recovery: `MOTOR_STALL_MODE DATA=2` must self-heal Kp -> 100.0!
        let writes_before_restore = tr.sys_param_writes.len();
        let stall_print = GcodeParams::parse_line("MOTOR_STALL_MODE DATA=2");
        bus.cmd_motor_stall_mode(&mut host, &mut tr, &stall_print)
            .unwrap();
        assert_eq!(tr.motors[&0x81].params[&0x46], 100.0);
        assert_eq!(bus.get_status()["x_kp_unrestored"], json!(false));
        assert_eq!(tr.sys_param_writes.len(), writes_before_restore + 1);

        // Subsequent explicit `MOTOR_SYS_PARAM ... PARAMS=100` must skip duplicate bus write!
        let explicit_restore =
            GcodeParams::parse_line("MOTOR_SYS_PARAM MOTOR=x ID=0x46 DATA=1 PARAMS=100");
        bus.cmd_motor_sys_param(&mut host, &mut tr, &explicit_restore)
            .unwrap();
        assert_eq!(
            tr.sys_param_writes.len(),
            writes_before_restore + 1,
            "duplicate Kp=100 write must be skipped when already verified"
        );
    }

    #[test]
    fn test_motor_calibrate_interlocks_and_e_stages() {
        let mut host = MockHost::new();
        let mut tr = MockTransport::new();
        let mut bus = K2MotorBus::new(K2MotorBusConfig::default());
        bus.wake_motors(&mut host, &mut tr).unwrap();

        // Refused while printing
        host.ps.state = "printing".into();
        let cmd = GcodeParams::parse_line("MOTOR_CALIBRATE AXIS=XY CONFIRM=1");
        assert!(bus.cmd_motor_calibrate(&mut host, &mut tr, &cmd).is_err());

        // Refused without CONFIRM=1 (and runs M84)
        host.ps.state = "standby".into();
        let no_confirm = GcodeParams::parse_line("MOTOR_CALIBRATE AXIS=XYZZ1");
        assert!(bus
            .cmd_motor_calibrate(&mut host, &mut tr, &no_confirm)
            .is_err());
        assert!(host.gcodes.iter().any(|g| g == "M84"));

        // Refused on E encoder stage when filament is present
        host.nozzle_filament = Some(true);
        let e_enc = GcodeParams::parse_line("MOTOR_CALIBRATE AXIS=E STAGE=encoder CONFIRM=1");
        assert!(bus.cmd_motor_calibrate(&mut host, &mut tr, &e_enc).is_err());

        // Succeeds on E encoder stage after draining 0xC0 progress frame -> 0x0C complete
        host.nozzle_filament = Some(false);
        tr.motors
            .get_mut(&0x85)
            .unwrap()
            .calib_encoder_replies
            .push_back(vec![CALIBRATION_PROGRESS_ENCODER]);
        tr.motors
            .get_mut(&0x85)
            .unwrap()
            .calib_encoder_replies
            .push_back(vec![CALIBRATION_OK_ENCODER]);
        bus.cmd_motor_calibrate(&mut host, &mut tr, &e_enc).unwrap();

        // XY electrical offset calibration succeeds
        let xy_cal = GcodeParams::parse_line("MOTOR_CALIBRATE AXIS=XY CONFIRM=1");
        bus.cmd_motor_calibrate(&mut host, &mut tr, &xy_cal)
            .unwrap();
    }

    #[test]
    fn test_hark_cfs_slots_creality_seed_orca_lanes_and_tool_map() {
        let dir = TempTestDir::new("cfs_slots");
        let cr_dir = dir.path.join("creality");
        fs::create_dir_all(&cr_dir).unwrap();
        fs::write(
            cr_dir.join("material_database.json"),
            serde_json::to_vec(&json!({
                "result": {
                    "list": [
                        {
                            "base": {
                                "id": "01001",
                                "name": "Hyper PLA",
                                "brand": "Creality",
                                "meterialType": "PLA",
                                "minTemp": 190,
                                "maxTemp": 230
                            },
                            "kvParam": {
                                "nozzle_temperature": "220",
                                "nozzle_temperature_initial_layer": "225",
                                "hot_plate_temp": "55",
                                "pressure_advance": "0.042",
                                "filament_flow_ratio": "0.98",
                                "filament_retraction_length": "0.8",
                                "filament_retraction_speed": "40"
                            }
                        },
                        {
                            "base": {
                                "id": "02001",
                                "name": "Generic PLA",
                                "brand": "Generic",
                                "materialType": "PLA"
                            },
                            "kvParam": {
                                "nozzle_temperature": 215,
                                "hot_plate_temp": 60
                            }
                        }
                    ]
                }
            }))
            .unwrap(),
        )
        .unwrap();
        fs::write(
            cr_dir.join("material_box_info.json"),
            serde_json::to_vec(&json!({
                "Material": {
                    "info": [{
                        "list": [{
                            "materialId": "A",
                            "name": "Generic PLA",
                            "color": "#01E88E5",
                            "rfid": true
                        }]
                    }]
                }
            }))
            .unwrap(),
        )
        .unwrap();

        let store_path = dir.path.join("hark_cfs_slots.json");
        let mut slots = HarkCfsSlots::open(&store_path, &cr_dir);
        let mut host = MockHost::new();

        // Slot A seeded from Creality material_box_info.json with normalized 6-char hex colour + Orca ID!
        assert!(slots.slots["A"].loaded);
        assert_eq!(slots.slots["A"].color, "1E88E5");
        assert_eq!(slots.slots["A"].source, "creality_rfid");
        let lanes = slots.lane_values(true);
        assert_eq!(lanes["lane1"]["color"], json!("#1E88E5"));
        assert_eq!(lanes["lane1"]["filament_id"], json!("OFDSrzZ8"));

        // Save custom filament based on Generic PLA and assign to Slot B
        let save_cmd = GcodeParams::parse_line(
            "CFS_FILAMENT_SAVE NAME=\"My Matte PLA\" BASE=\"Generic PLA\" PA=0.038 RETRACT=0.6 RETRACT_SPEED=45",
        );
        let fid = slots.cmd_cfs_filament_save(&mut host, &save_cmd).unwrap();
        let set_b = GcodeParams::parse_line(&format!(
            "CFS_SLOT_SET SLOT=B FILAMENT={fid} COLOR=Black"
        ));
        slots.cmd_cfs_slot_set(&mut host, &set_b).unwrap();
        let lanes2 = slots.lane_values(true);
        assert_eq!(
            lanes2["lane2"]["filament_id"],
            json!("OFDSrzZ8"),
            "custom filament based on Generic PLA must inherit Orca filament_id"
        );
        assert_eq!(lanes2["lane2"]["color"], json!("#000000"));

        // Without CFS fitted, lane1 reflects External spool E and lane2..4 are empty
        let set_e =
            GcodeParams::parse_line("CFS_SLOT_SET SLOT=E FILAMENT=\"Hyper PLA\" COLOR=White");
        slots.cmd_cfs_slot_set(&mut host, &set_e).unwrap();
        let ext_lanes = slots.lane_values(false);
        assert_eq!(ext_lanes["lane1"]["name"], json!("Hyper PLA"));
        assert_eq!(ext_lanes["lane2"]["name"], json!(""));

        // CFS_SLOT_APPLY with firmware_retracted=true wraps SET_RETRACTION in G11..G10 and switches PID profile!
        host.ps.firmware_retracted = true;
        let pid_path = dir.path.join("hark_pid_profiles.json");
        let mut pid = HarkPidProfiles::open(
            &pid_path,
            BTreeMap::from([(
                "extruder".into(),
                PidProfileEntry {
                    kp: 22.0,
                    ki: 1.8,
                    kd: 68.0,
                    target: None,
                    fan: None,
                    note: None,
                    date: None,
                    extra: BTreeMap::new(),
                },
            )]),
        );
        pid.cmd_pid_profile(
            &mut host,
            &GcodeParams::parse_line("PID_PROFILE SAVE=pla KP=25.5 KI=2.1 KD=71.0"),
        )
        .unwrap();
        assert_eq!(
            HarkPidProfiles::rescale_integral(0.4, 2.0, 4.0, 1.0),
            0.2
        );
        slots
            .cmd_cfs_slot_apply(
                &mut host,
                &GcodeParams::parse_line("CFS_SLOT_APPLY SLOT=B"),
                Some(&mut pid),
            )
            .unwrap();
        assert!(host
            .gcodes
            .iter()
            .any(|g| g.starts_with("G11\nSET_RETRACTION") && g.ends_with("\nG10")));
        assert_eq!(pid.active.get("extruder").map(String::as_str), Some("pla"));

        // CFS_TOOL_MAP rejects mixed External (E) + CFS slots, auto-clears post-print, and respects PLR on restart!
        assert!(slots
            .cmd_cfs_tool_map(
                &mut host,
                &GcodeParams::parse_line("CFS_TOOL_MAP T0=A T1=E"),
                true
            )
            .is_err());
        slots
            .cmd_cfs_tool_map(
                &mut host,
                &GcodeParams::parse_line("CFS_TOOL_MAP T0=C T1=A FILE=benchy.gcode"),
                true,
            )
            .unwrap();
        assert_eq!(slots.tool_map.get("T0").map(String::as_str), Some("C"));

        // Restart check with PLR available retains tool_map; without PLR clears it.
        let mut reopened = HarkCfsSlots::open(&store_path, &cr_dir);
        reopened.on_ready_check_plr(true);
        assert!(!reopened.tool_map.is_empty());

        // Auto-clear when print transitions from printing -> complete
        host.ps.state = "printing".into();
        host.ps.filename = "benchy.gcode".into();
        let ps_printing = host.ps.clone();
        reopened.watch_tool_map(&mut host, &ps_printing);
        host.ps.state = "complete".into();
        let ps_complete = host.ps.clone();
        reopened.watch_tool_map(&mut host, &ps_complete);
        assert!(reopened.tool_map.is_empty());
    }

    #[test]
    fn test_k2_cfs_measuring_slot_event_drain_and_rfid_wheel_decoders() {
        let dir = TempTestDir::new("cfs_decoders");
        let mut host = MockHost::new();
        let mut tr = MockTransport::new();
        let mut bus = K2MotorBus::new(K2MotorBusConfig::default());
        let mut cfg = K2CfsConfig::default();
        cfg.allow_actuation = true;
        cfg.stats_path = dir.path.join("stats.json");
        let mut cfs = K2Cfs::new(cfg);
        cfs.status.insert("feed_slot".into(), json!("C"));

        // Queue a 0x30 SLOT_EVENT (A inserted=1, C rfid_ready=3) followed by a 0x50 RUNOUT measuring frame!
        tr.cfs_measuring_queue
            .push_back(vec![CFS_STATUS_SLOT_EVENT, 0x0A, 1, 0, 3, 0]);
        tr.cfs_measuring_queue.push_back(vec![
            CFS_STATUS_RUNOUT,
            0x0A,
            26,
            34,
            0,
            CFS_BOX_STATE_PRINT,
            0x04,
            0x04,
        ]);
        let m = cfs.measuring(&mut host, &mut bus, &mut tr).unwrap();
        assert_eq!(m["temperature"], json!(26));
        assert_eq!(m["humidity"], json!(34));
        assert_eq!(m["box_runout"], json!(true));
        assert_eq!(
            cfs.status.get("last_slot_event"),
            Some(&json!("A inserted, C rfid_ready"))
        );
        assert_eq!(cfs.slot_stats["C"].runouts, 1);

        // Big-endian float MEASURING_WHEEL + 40-char RFID read
        let wheel = cfs
            .run_query(&mut bus, &mut tr, CfsQueryKind::MeasuringWheel)
            .unwrap();
        assert!((wheel["wheel_mm"].as_f64().unwrap() - 125.5).abs() < 1e-3);

        cfs.cmd_cfs_rfid_read(
            &mut host,
            &mut bus,
            &mut tr,
            &GcodeParams::parse_line("CFS_RFID_READ SLOT=A"),
        )
        .unwrap();
        assert_eq!(cfs.status["rfid"]["A"]["mat_id"], json!("010010"));
    }

    #[test]
    fn test_k2_cfs_load_err8_retry_stage7_tolerance_and_purge_segments() {
        let dir = TempTestDir::new("cfs_load");
        let mut host = MockHost::new();
        let mut tr = MockTransport::new();
        let mut bus = K2MotorBus::new(K2MotorBusConfig::default());
        let mut cfg = K2CfsConfig::default();
        cfg.allow_actuation = true;
        cfg.stats_path = dir.path.join("stats.json");
        let mut cfs = K2Cfs::new(cfg);

        // Standalone CFS_UNLOAD must always error
        assert!(cfs.cmd_cfs_unload().is_err());

        // Position toolhead at purge chute with hot extruder and clear nozzle sensor
        host.th.position = [115.0, 291.5, 10.0, 0.0];
        host.nozzle_filament = Some(false);

        // Inject one 0x0C EXTRUDE_ERR8 on first Stage 5 attempt, then trigger nozzle filament on second Stage 5,
        // and inject 0x0E STAGE7_NO_MOTION on Stage 7 to verify tolerance!
        tr.cfs_stage5_errors.push_back(CFS_STATUS_ODOMETER_STALLED);
        tr.cfs_stage7_status = CFS_STATUS_STAGE7_NO_MOTION;

        // When the second Stage 5 succeeds, flip nozzle filament detected -> true via host pause hook:
        // Wait: MockHost doesn't share state with MockTransport directly, so let's flip `host.nozzle_filament`
        // inside `on_gcode`? Even better: Stage 5 runs before `G1 E5`, and `wait_nozzle_filament` polls `host.nozzle_filament_detected()`!
        // Let's verify how `cmd_cfs_load` checks nozzle filament:
        // 1) First Stage 5 returns 0x0C -> `wait_nozzle_filament(true, 3.0)` sees `false` -> `err8_retries = 1` -> re-sends Stage 4!
        // 2) Second Stage 5 returns `Ok` -> checks `host.nozzle_filament_detected() == Some(true)`!
        // Let's use a shared `Arc<std::sync::atomic::AtomicBool>` between `tr.on_cfs_stage5_ok` and a `HostAdapter` wrapper, or flip `nozzle_filament` via a tiny shared cell!
        let arrived = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let arrived_tx = std::sync::Arc::clone(&arrived);
        tr.on_cfs_stage5_ok = Some(Box::new(move || {
            arrived_tx.store(true, Ordering::SeqCst);
        }));

        struct ArrivalHost {
            inner: MockHost,
            arrived: std::sync::Arc<std::sync::atomic::AtomicBool>,
        }
        impl HostAdapter for ArrivalHost {
            fn monotonic(&self) -> f64 {
                self.inner.monotonic()
            }
            fn pause(&mut self, seconds: f64) {
                self.inner.pause(seconds);
            }
            fn respond_info(&mut self, msg: &str) {
                self.inner.respond_info(msg);
            }
            fn respond_raw(&mut self, line: &str) {
                self.inner.respond_raw(line);
            }
            fn run_gcode(&mut self, script: &str) -> Result<(), String> {
                self.inner.run_gcode(script)
            }
            fn print_state(&self) -> PrintStateSnapshot {
                self.inner.print_state()
            }
            fn toolhead_state(&self) -> ToolheadSnapshot {
                self.inner.toolhead_state()
            }
            fn fan_state(&self, name: &str) -> Option<FanReading> {
                self.inner.fan_state(name)
            }
            fn nozzle_filament_detected(&self) -> Option<bool> {
                if self.arrived.load(Ordering::SeqCst) {
                    Some(true)
                } else {
                    self.inner.nozzle_filament
                }
            }
            fn cutter_switch_returned(&self) -> Option<bool> {
                self.inner.cutter_returned
            }
            fn set_chamber_heater(&mut self, target: f64, max_power: f64) {
                self.inner.set_chamber_heater(target, max_power);
            }
            fn set_toolhead_z_position(&mut self, new_z: f64) {
                self.inner.set_toolhead_z_position(new_z);
            }
        }

        let mut ahost = ArrivalHost {
            inner: host,
            arrived,
        };
        cfs.cmd_cfs_load(
            &mut ahost,
            &mut bus,
            &mut tr,
            &GcodeParams::parse_line("CFS_LOAD SLOT=B CONFIRM=1"),
        )
        .unwrap();

        // Confirm Stage 4 (`ff 10 02 04 00`) was sent TWICE due to EXTRUDE_ERR8 retry, and steady feed armed!
        let stage4_sends = tr
            .cfs_tx_log
            .iter()
            .filter(|p| p.as_slice() == [0xFF, 0x10, 0x02, 0x04, 0x00])
            .count();
        assert_eq!(stage4_sends, 2, "EXTRUDE_ERR8 must re-send stage 4");
        assert_eq!(cfs.get_status()["feed_enabled"], json!(true));
        assert_eq!(cfs.get_status()["feed_slot"], json!("B"));

        // Verify purge chunking & flush metadata calculations
        assert_eq!(cfs.purge_segments(140.0, true), (160.0, vec![80.0, 80.0]));
        assert_eq!(
            cfs.purge_segments(240.0, true),
            (240.0, vec![80.0, 80.0, 80.0])
        );
        assert_eq!(cfs.purge_segments(45.0, false), (45.0, vec![45.0]));

        let meta = parse_flush_metadata(
            "; flush_volumes_matrix = 0,280,140,200\n; flush_multiplier = 1.0\n; print_sequence = by layer\n",
        );
        assert_eq!(meta.matrix.as_ref().unwrap().len(), 2);
        assert!(!meta.by_object);
        let mut slots = HarkCfsSlots::open(dir.path.join("slots.json"), dir.path.join("cr"));
        slots
            .cmd_cfs_slot_set(
                &mut ahost,
                &GcodeParams::parse_line("CFS_SLOT_SET SLOT=A NAME=PLA1 TYPE=PLA"),
            )
            .unwrap();
        slots
            .cmd_cfs_slot_set(
                &mut ahost,
                &GcodeParams::parse_line("CFS_SLOT_SET SLOT=B NAME=PLA2 TYPE=PLA"),
            )
            .unwrap();
        let (short_p, full_p) =
            cfs.compute_file_purge(&meta, "A", "B", Some(0), Some(1), 1.75, Some(&slots));
        assert!(short_p.unwrap() > 110.0 && full_p.is_none());
    }

    #[test]
    fn test_k2_cfs_cutter_calibrate_stall_and_runout_failover() {
        let dir = TempTestDir::new("cfs_cutter_runout");
        let mut host = MockHost::new();
        let mut tr = MockTransport::new();
        let mut cfg_bus = K2MotorBusConfig::default();
        cfg_bus.add_param_override("x", "0x46", 100.0).unwrap();
        let mut bus = K2MotorBus::new(cfg_bus);
        bus.wake_motors(&mut host, &mut tr).unwrap();

        let mut cfg_cfs = K2CfsConfig::default();
        cfg_cfs.allow_actuation = true;
        cfg_cfs.stats_path = dir.path.join("stats.json");
        let mut cfs = K2Cfs::new(cfg_cfs);

        // Share a latch so when G-code rams to X <= -7.50, motor Y (0x82) latches a stall bit (0x01)!
        let stalled_flag = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let stalled_cb = std::sync::Arc::clone(&stalled_flag);
        host.on_gcode = Some(Box::new(move |script, th, _, _| {
            if script.contains("SET_VELOCITY_LIMIT") && th.position[0] <= -7.49 {
                // Note: `run_gcode` processes the ram `G1 X-7.500` then `G1 X10.000`, so inspect script lines!
            }
            for line in script.lines() {
                if let Some(rest) = line.trim().strip_prefix("G1 X-") {
                    if let Some(num_s) = rest.split_whitespace().next() {
                        if let Ok(abs_x) = num_s.parse::<f64>() {
                            if abs_x >= 7.499 {
                                stalled_cb.store(true, Ordering::SeqCst);
                            }
                        }
                    }
                }
            }
        }));

        struct StallTransport {
            inner: MockTransport,
            stalled: std::sync::Arc<std::sync::atomic::AtomicBool>,
        }
        impl MotorBusTransport for StallTransport {
            fn rs485_xfer(
                &mut self,
                addr: u8,
                payload: &[u8],
                read_len: usize,
                timeout_ms: u64,
                mode: CheckMode,
                retry: Option<bool>,
            ) -> Result<BusXferOutcome, String> {
                if addr == 0x82 && payload == STATUS_PAYLOAD && self.stalled.load(Ordering::SeqCst)
                {
                    self.inner.motors.get_mut(&0x82).unwrap().protection[0] = 0x01;
                }
                if payload == CLEAR_ERRORS_PAYLOAD && addr == 0x82 {
                    self.stalled.store(false, Ordering::SeqCst);
                }
                self.inner
                    .rs485_xfer(addr, payload, read_len, timeout_ms, mode, retry)
            }
            fn has_e_bridge(&self) -> bool {
                self.inner.has_e_bridge()
            }
            fn e_transparent_send(&mut self, w: &[u8], t: u32) -> Result<Vec<u8>, String> {
                self.inner.e_transparent_send(w, t)
            }
        }

        let mut strans = StallTransport {
            inner: tr,
            stalled: stalled_flag,
        };
        cfs.cmd_cfs_cutter_calibrate(
            &mut host,
            &mut bus,
            &mut strans,
            &GcodeParams::parse_line(
                "CFS_CUTTER_CALIBRATE METHOD=STALL START=-7.3 STOP=-7.8 STEP=0.1 CONFIRM=1",
            ),
        )
        .unwrap();

        // Consecutive hits at -7.50 and -7.60 + 0.40 offset => -7.20, and motor X Kp restored to 100.0!
        assert_eq!(cfs.get_status()["cutter_cal_x"], json!(-7.2));
        assert_eq!(strans.inner.motors[&0x81].params[&0x46], 100.0);
        assert!(strans
            .inner
            .sys_param_writes
            .iter()
            .any(|&(addr, pid, v)| addr == 0x81 && pid == 0x46 && (v - 300.0).abs() < 1e-3));

        // Same-material + same-colour automatic runout failover (`_matching_slot` + `check_running_out`)
        let mut slots = HarkCfsSlots::open(dir.path.join("slots.json"), dir.path.join("cr"));
        for cmd in [
            "CFS_SLOT_SET SLOT=A NAME=PLA_W1 TYPE=PLA COLOR=White",
            "CFS_SLOT_SET SLOT=B NAME=PLA_BLK TYPE=PLA COLOR=Black",
            "CFS_SLOT_SET SLOT=C NAME=PLA_W2 TYPE=PLA COLOR=#FFFFFF",
            "CFS_SLOT_SET SLOT=D NAME=PETG_W TYPE=PETG COLOR=White",
        ] {
            slots
                .cmd_cfs_slot_set(&mut host, &GcodeParams::parse_line(cmd))
                .unwrap();
        }
        assert_eq!(
            cfs.matching_slot("A", Some(&[false, true, true, true]), &slots),
            Some("C".to_string())
        );

        host.ps.state = "printing".into();
        cfs.status.insert("feed_enabled".into(), json!(true));
        cfs.status.insert("feed_slot".into(), json!("A"));
        strans.inner.cfs_slots_mask = 0b1110; // Slot A entry sensor empty, B/C/D present
        cfs.check_running_out(&mut host, &mut bus, &mut strans, Some(&slots), true);
        assert_eq!(cfs.get_status()["running_out"], json!("A"));
        assert_eq!(cfs.get_status()["runout_next"], json!("C"));
    }

    #[test]
    fn test_hark_chamber_interlocks_soft_start_and_fault_trips() {
        let mut host = MockHost::new();
        let mut cfg = HarkChamberConfig::default();
        cfg.enable = true;
        let mut ch = HarkChamber::new(cfg);

        // S40 and below never turn on PTC heater
        ch.cmd_m141(&mut host, &GcodeParams::parse_line("M141 S40"))
            .unwrap();
        assert_eq!(ch.requested, 0.0);
        assert_eq!(ch.applied, 0.0);

        // TARGET=70 is capped to 60 C, and held at 0 while bed is heating (45 < 100 - 2)
        host.th.bed_target = 100.0;
        host.th.bed_temp = 45.0;
        host.th.chamber_full_power = 1.0;
        ch.cmd_chamber_heat(
            &mut host,
            &GcodeParams::parse_line("CHAMBER_HEAT TARGET=70"),
        )
        .unwrap();
        assert_eq!(ch.requested, 60.0);
        assert!(ch.held_for_bed);
        assert_eq!(ch.applied, 0.0);

        // Bed reaches target -> chamber heater turns on in soft-start (0.5 max power for 60s)
        host.th.bed_temp = 99.0;
        host.th.chamber_power = 0.5;
        host.fans.insert(
            "heater_fan ptc_fan".into(),
            FanReading {
                speed: 1.0,
                rpm: Some(4200.0),
            },
        );
        ch.supervise(&mut host);
        assert!(!ch.held_for_bed);
        assert_eq!(ch.applied, 60.0);
        assert_eq!(ch.get_status(&host)["soft_start"], json!(true));
        assert!((ch.current_max_power - 0.5).abs() < 1e-6);

        // Past 60s soft-start -> full power 1.0
        host.pause(61.0);
        ch.supervise(&mut host);
        assert_eq!(ch.get_status(&host)["soft_start"], json!(false));
        assert!((ch.current_max_power - 1.0).abs() < 1e-6);

        // PTC fan stalls (0 RPM) for 15s (past 10s spinup) -> heater trips off!
        host.fans.insert(
            "heater_fan ptc_fan".into(),
            FanReading {
                speed: 1.0,
                rpm: Some(0.0),
            },
        );
        ch.supervise(&mut host);
        host.pause(15.5);
        ch.supervise(&mut host);
        assert_eq!(ch.applied, 0.0);
        assert!(ch.fault.as_deref().unwrap().contains("heater fan"));

        // Re-request 50 C and simulate overtemp (62 C > 50 + 10) for 30s -> overtemp fault trip!
        host.fans.insert(
            "heater_fan ptc_fan".into(),
            FanReading {
                speed: 1.0,
                rpm: Some(4200.0),
            },
        );
        ch.cmd_chamber_heat(
            &mut host,
            &GcodeParams::parse_line("CHAMBER_HEAT TARGET=50"),
        )
        .unwrap();
        host.th.chamber_temp = 62.5;
        ch.supervise(&mut host);
        host.pause(31.0);
        ch.supervise(&mut host);
        assert_eq!(ch.applied, 0.0);
        assert!(ch.fault.as_deref().unwrap().contains("over the 60C limit"));
    }

    #[test]
    fn test_hark_plr_journal_roundtrip_validation_and_z_frame_math() {
        let dir = TempTestDir::new("plr");
        let gcodes_dir = dir.path.join("gcodes");
        fs::create_dir_all(&gcodes_dir).unwrap();
        let gcode_file = gcodes_dir.join("part.gcode");
        fs::write(&gcode_file, b"G28\nG1 X50 Y60 Z12.4 E10.5\nG1 X80 Y80 Z12.6 E15.0\n").unwrap();

        let mut host = MockHost::new();
        host.ps.sdcard_root = gcodes_dir.clone();
        host.ps.sdcard_file_path = Some(gcode_file.clone());
        host.ps.sdcard_is_active = true;
        host.ps.state = "printing".into();
        host.ps.next_file_position = 27;
        host.ps.excluded_objects = vec!["part_2".into()];
        host.th.gcode_position = [50.0, 60.0, 12.4, 10.5];
        host.th.print_time = 20.0;
        host.th.estimated_print_time = 19.5; // Not yet matured (`done_by = 21.0`)

        let mut cfg = HarkPlrConfig::default();
        cfg.state_path = dir.path.join("hark_plr.json");
        let mut plr = HarkPlr::open(cfg.clone());

        let z_frame = PlrZFrame {
            motors: BTreeMap::from([
                ("stepper_z".into(), 348.20),
                ("stepper_z1".into(), 348.24),
            ]),
            position_endstop: 350.0,
            ..Default::default()
        };

        // Start session, note plain move line, mature candidate, and write checkpoint!
        plr.follow(&host, Some("B".into()), Some(z_frame.clone()), None, None)
            .unwrap();
        plr.after_line(&host, "G1 X50 Y60 Z12.4 E10.5");
        assert!(plr.safe.is_none(), "candidate must wait for lookahead maturity");

        host.th.estimated_print_time = 21.5;
        host.pause(11.0);
        plr.follow(
            &host,
            Some("B".into()),
            Some(z_frame.clone()),
            Some(vec![0.02, -0.02]),
            None,
        )
        .unwrap();
        assert_eq!(plr.checkpoints, 1);
        assert!(cfg.state_path.exists());

        // Simulate MCU power-loss shutdown (`state="error", is_shutdown=true`) -> journal MUST survive!
        host.ps.state = "error".into();
        host.ps.is_shutdown = true;
        plr.follow(&host, None, None, None, None).unwrap();
        assert!(cfg.state_path.exists());

        // Restart & open journal
        host.ps.state = "standby".into();
        host.ps.is_shutdown = false;
        let mut plr2 = HarkPlr::open(cfg.clone());
        plr2.on_ready(&mut host);
        assert!(plr2.is_available());
        assert_eq!(plr2.get_status()["z"], json!(12.4));

        // Height limit check rejects parts taller than `avg(offsets) - retract - 1.0`
        assert!(HarkPlr::check_height(plr2.journal.as_ref().unwrap(), &z_frame, 340.0).is_err());

        // Z-frame restoration math both without and with saved Z-tilt adjustments
        let (z_avg, _) = HarkPlr::compute_restored_z(
            345.0,
            &["stepper_z", "stepper_z1"],
            &z_frame,
            None,
            0.05,
            0.0,
        )
        .unwrap();
        assert!((z_avg - (345.0 - 350.0 + 348.22)).abs() < 1e-6);

        let (z_tilted, _) = HarkPlr::compute_restored_z(
            345.0,
            &["stepper_z", "stepper_z1"],
            &z_frame,
            Some(&[0.02, -0.02]),
            0.05,
            0.1,
        )
        .unwrap();
        // shifts: [348.20 - 349.98 = -1.78, 348.24 - 350.02 = -1.78] => 345.0 - 1.78 - 0.1 = 343.12
        assert!((z_tilted - 343.12).abs() < 1e-6);

        // Execute full PLR_RESUME CONFIRM=1 sequence
        host.th.position[2] = 345.0;
        plr2.cmd_plr_resume(
            &mut host,
            &GcodeParams::parse_line("PLR_RESUME CONFIRM=1"),
            true,
            5.0,
            &["stepper_z", "stepper_z1"],
            5.0,
        )
        .unwrap();
        assert!(host.gcodes.iter().any(|g| g == "KZ_ALIGN_BOTTOM CONFIRM=1"));
        assert!(host
            .gcodes
            .iter()
            .any(|g| g == "CFS_CHANGE_SLOT SLOT=B CONFIRM=1"));
        assert!(host.gcodes.iter().any(|g| g == "M26 S27"));
        assert!(host.gcodes.iter().any(|g| g == "EXCLUDE_OBJECT NAME=part_2"));
        assert_eq!(host.gcodes.last().map(String::as_str), Some("M24"));

        // Normal print completion deletes the journal
        host.ps.state = "printing".into();
        plr2.follow(&host, None, None, None, None).unwrap();
        host.ps.state = "complete".into();
        plr2.follow(&host, None, None, None, None).unwrap();
        assert!(!cfg.state_path.exists());
    }

    #[test]
    fn test_hark_safety_tach_prtouch_guard_and_motor_fault_actions() {
        let mut host = MockHost::new();
        let mut tr = MockTransport::new();
        let mut bus = K2MotorBus::new(K2MotorBusConfig::default());
        bus.wake_motors(&mut host, &mut tr).unwrap();
        let mut safety = HarkSafety::new(HarkSafetyConfig::default());

        // Stale homing count auto-clears after 120s
        safety.homing_begin(host.now);
        assert!(safety.bus_quiet(host.now + 1.0, &bus));
        assert!(!safety.bus_quiet(host.now + 125.0, &bus));

        // Start printing: hotend fan slowed to 60% for PRTouch probing with 0 RPM must NOT trip!
        host.ps.state = "printing".into();
        host.fans.insert(
            "heater_fan hotend_fan".into(),
            FanReading {
                speed: 0.60,
                rpm: Some(0.0),
            },
        );
        safety.poll(&mut host, &mut bus, &mut tr);
        host.pause(35.0);
        safety.poll(&mut host, &mut bus, &mut tr);
        assert!(!safety.tripped, "60% PRTouch hotend fan cap must not trip");

        // Hotend fan at 100% speed with 0 RPM for 15s (past 10s spinup) MUST pause AND turn off nozzle (`M104 S0`)!
        host.fans.insert(
            "heater_fan hotend_fan".into(),
            FanReading {
                speed: 1.0,
                rpm: Some(0.0),
            },
        );
        safety.poll(&mut host, &mut bus, &mut tr); // starts fan_on_since
        host.pause(10.5);
        safety.poll(&mut host, &mut bus, &mut tr); // past spinup -> starts fan_zero_since
        host.pause(15.5);
        safety.poll(&mut host, &mut bus, &mut tr);
        assert!(safety.tripped);
        assert_eq!(host.gcodes.last().map(String::as_str), Some("PAUSE\nM104 S0"));

        // Reset print & test motor fault handling:
        // 1) Dropped reply never trips
        // 2) Two consecutive X tracking errors (0x0080) cancel the print (`CANCEL_PRINT SAFE=1\nTURN_OFF_HEATERS`)
        host.ps.state = "standby".into();
        safety.poll(&mut host, &mut bus, &mut tr);
        host.fans.insert(
            "heater_fan hotend_fan".into(),
            FanReading {
                speed: 1.0,
                rpm: Some(8200.0),
            },
        );
        host.ps.state = "printing".into();
        safety.poll(&mut host, &mut bus, &mut tr); // clears faults at start
        host.pause(11.0);

        tr.motors.get_mut(&0x81).unwrap().drop_protection_reply = true;
        safety.poll(&mut host, &mut bus, &mut tr);
        assert!(!safety.tripped, "missing reply must never trip");

        tr.motors.get_mut(&0x81).unwrap().drop_protection_reply = false;
        // protection bytes: [status=0x02, err_hi=0x00, err_lo=0x80 (track_err), warn_hi=0, warn_lo=0]
        tr.motors.get_mut(&0x81).unwrap().protection = [0x02, 0x00, 0x80, 0x00, 0x00];
        safety.poll(&mut host, &mut bus, &mut tr);
        assert!(!safety.tripped, "1st error < motor_fail_count=2");
        safety.poll(&mut host, &mut bus, &mut tr);
        assert!(safety.tripped, "2nd consecutive X error must cancel");
        assert_eq!(
            host.gcodes.last().map(String::as_str),
            Some("CANCEL_PRINT SAFE=1\nTURN_OFF_HEATERS")
        );
    }

    #[test]
    fn test_fan_feedback_fans_bed_power_maintenance_calib_and_mesh_check() {
        let dir = TempTestDir::new("hark_misc");
        let mut host = MockHost::new();
        host.ps.sdcard_root = dir.path.join("gcodes");

        // 1. FanFeedback: config_fancheck padding & multi-PTC zero-RPM propagation
        let cfg_cmd = FanFeedback::format_config_fancheck_cmd(3, &[("PC6", 1), ("PC7", 1)]).unwrap();
        assert!(cfg_cmd.starts_with("config_fancheck oid=3 fan_num=2"));
        assert!(cfg_cmd.contains("fan4_pin=PC7 pull_up4=1"));
        let mut ff = FanFeedback::new(2).unwrap();
        ff.handle_main_result([4100, 0, 0, 0, 0]);
        assert_eq!(
            ff.cx_fan_status["fan0_speed"], 0,
            "any stopped PTC sub-fan must zero fan0_speed"
        );
        ff.handle_nozzle_result(7800, 8100);
        assert_eq!(ff.cx_fan_status["fan1_speed"], 7800);
        assert_eq!(ff.cx_fan_status["fan2_speed"], 8100);

        // 2. HarkFans: usual_rpm, judge, lowest_turning
        assert_eq!(fan_usual_rpm(&[7500.0, 7600.0, 7400.0, 5000.0], 3), Some(7500.0));
        assert_eq!(fan_judge(6000.0, Some(7500.0), 15.0), ("slow", Some(20.0)));
        assert_eq!(
            fan_lowest_turning(&[(20.0, 2100.0), (16.0, 1400.0), (12.0, 0.0)]),
            Some(16.0)
        );

        // 3. HarkBedPower: 110V vs 220V slope classification
        let mut bp = HarkBedPower::open(dir.path.join("bed_power.json"), "auto");
        let v110 = bp
            .calibrate_from_samples(
                &mut host,
                &[(0.0, 30.0), (10.0, 32.2), (20.0, 34.4), (30.0, 36.6)],
                true,
            )
            .unwrap();
        assert_eq!(v110, "110");
        assert_eq!(bp.get_status()["power"], json!(1.0));
        let v220 = bp
            .calibrate_from_samples(
                &mut host,
                &[(0.0, 30.0), (10.0, 35.5), (20.0, 41.0), (30.0, 46.5)],
                true,
            )
            .unwrap();
        assert_eq!(v220, "220");
        assert_eq!(bp.get_status()["power"], json!(0.5));

        // 4. HarkMaintenance: hours/grams/cuts odometer & MAINTENANCE_DONE
        let mut maint = HarkMaintenance::open(dir.path.join("maint.json"));
        host.ps.state = "printing".into();
        host.ps.print_duration = 505.0 * 3600.0;
        host.ps.filament_used = 1000.0;
        maint.poll(&mut host, Some(10));
        assert!(maint
            .get_status()["due"]
            .as_array()
            .unwrap()
            .contains(&json!("lubrication")));
        maint
            .cmd_maintenance_done(
                &mut host,
                &GcodeParams::parse_line("MAINTENANCE_DONE ITEM=lubrication"),
            )
            .unwrap();
        assert!(!maint
            .get_status()["due"]
            .as_array()
            .unwrap()
            .contains(&json!("lubrication")));

        // 5. HarkCalib: flow pads & retraction test generation + CALIB_SET
        host.ps.state = "standby".into();
        let mut slots = HarkCfsSlots::open(dir.path.join("slots.json"), dir.path.join("cr"));
        slots
            .cmd_cfs_slot_set(
                &mut host,
                &GcodeParams::parse_line("CFS_SLOT_SET SLOT=A NAME=\"Hyper PLA\" TYPE=PLA FLOW=0.98 RETRACT=0.8"),
            )
            .unwrap();
        let mut calib = HarkCalib::new();
        calib
            .cmd_calibrate_flow(
                &mut host,
                &slots,
                true,
                &GcodeParams::parse_line("CALIBRATE_FLOW SLOT=A"),
            )
            .unwrap();
        assert!(dir.path.join("gcodes/calib_flow_slotA.gcode").exists());
        calib
            .cmd_calib_pick(
                &mut host,
                &GcodeParams::parse_line("CALIB_PICK KIND=flow SLOT=A VALUES=0.96,0.98,1.00"),
            )
            .unwrap();
        assert_eq!(calib.get_status()["pending"]["slot"], json!("A"));
        calib
            .cmd_calib_set(
                &mut host,
                &mut slots,
                &GcodeParams::parse_line("CALIB_SET KIND=flow SLOT=A VALUE=0.96"),
            )
            .unwrap();
        assert!((slots.slots["A"].flow_ratio - 0.96).abs() < 1e-6);

        // 6. HarkMeshCheck: deviation & slope pass/fail + REPORT=1
        let mesh = ZMeshData {
            min_x: 10.0,
            max_x: 310.0,
            min_y: 10.0,
            max_y: 310.0,
            matrix: vec![
                vec![0.00, 0.05, 0.10],
                vec![0.02, 0.08, 0.14],
                vec![0.04, 0.12, 1.85], // Bad corner tap!
            ],
        };
        let mut mc = HarkMeshCheck::new();
        assert!(mc
            .cmd_bed_mesh_check(
                &mut host,
                Some(&mesh),
                &GcodeParams::parse_line("BED_MESH_CHECK MAX_DEVIATION=1.0 MAX_SLOPE=0.01")
            )
            .is_err());
        assert_eq!(mc.get_status()["ok"], json!(false));
        mc.cmd_bed_mesh_check(
            &mut host,
            Some(&mesh),
            &GcodeParams::parse_line("BED_MESH_CHECK MAX_DEVIATION=1.0 REPORT=1"),
        )
        .unwrap();
    }

    #[test]
    fn test_hark_flow_cal_linear_drift_interpolated_knee_and_force_release() {
        let mut host = MockHost::new();
        let mut fc = HarkFlowCal::default();

        // Linear rest drift from 10_000 at t=0 to 11_000 at t=20:
        // True force trend: force = 10_000 * flow (perfect line for 8, 10, 12).
        // At flow=14 (t=12, rest=10_600): +2.0% above line (below 4% knee).
        // At flow=16 (t=15, rest=10_750): +6.0% above line -> crosses 4% halfway between 14 and 16 (knee = 15.0)!
        // At flow=18 (t=18, rest=10_900): +11.0% above line -> confirms knee!
        // With margin=3.0 => cap = floor((15.0 - 3.0)*2)/2 = 12.0 mm^3/s!
        let windows = vec![
            (8.0, 3.0, vec![90_150.0; 12]),     // rest=10_150 -> force=80_000
            (10.0, 6.0, vec![110_300.0; 12]),   // rest=10_300 -> force=100_000
            (12.0, 9.0, vec![130_450.0; 12]),   // rest=10_450 -> force=120_000
            (14.0, 12.0, vec![153_400.0; 12]),  // rest=10_600 -> force=142_800 (+2.0%)
            (16.0, 15.0, vec![180_350.0; 12]),  // rest=10_750 -> force=169_600 (+6.0%)
            (18.0, 18.0, vec![210_700.0; 12]),  // rest=10_900 -> force=199_800 (+11.0%)
        ];
        let cap = fc
            .evaluate_ramp(
                &mut host,
                &windows,
                (0.0, 10_000.0),
                (20.0, 11_000.0),
                4.0,
                3.0,
                true,
            )
            .unwrap();
        assert_eq!(cap, Some(12.0));
        assert_eq!(fc.get_status()["last"]["knee"], json!(15.0));
        assert_eq!(fc.get_status()["last"]["applied"], json!(1));
        assert!(host.gcodes.iter().any(|g| g == "SET_MAX_FLOW FLOW=12.0"));

        // Single noisy spike at flow=14 (+5%) followed by on-line flow=16 (+0.5%) must NOT false-trigger!
        let single_spike = vec![
            (8.0, 80_000.0),
            (10.0, 100_000.0),
            (12.0, 120_000.0),
            (14.0, 147_000.0), // +5% single spike
            (16.0, 160_800.0), // +0.5% back on line
        ];
        let (spike_cap, spike_knee, _) = flow_pick_cap(&single_spike, 4.0, 3.0, 12.0, 4.0, true);
        assert_eq!(spike_cap, None);
        assert_eq!(spike_knee, None);

        // Sudden force release (>=10% drop at flow=16) stops immediately and caps below the previous step (14 - 3 = 11.0)!
        let release_windows = vec![
            (8.0, 3.0, vec![90_000.0; 12]),
            (10.0, 6.0, vec![110_000.0; 12]),
            (12.0, 9.0, vec![130_000.0; 12]),
            (14.0, 12.0, vec![150_000.0; 12]),
            (16.0, 15.0, vec![132_000.0; 12]), // Force drops from 140k -> 122k (-12.8%)!
            (18.0, 18.0, vec![200_000.0; 12]), // Must never be reached
        ];
        let rel_cap = fc
            .evaluate_ramp(
                &mut host,
                &release_windows,
                (0.0, 10_000.0),
                (20.0, 10_000.0),
                4.0,
                3.0,
                false,
            )
            .unwrap();
        assert_eq!(rel_cap, Some(11.0));
        assert_eq!(fc.get_status()["last"]["released"], json!(16.0));
    }

    #[test]
    fn test_suite_dispatcher_cut_unload_toolchange_retry_and_runout_refill() {
        let dir = TempTestDir::new("suite_e2e");
        let mut host = MockHost::new();
        let mut tr = MockTransport::new();

        let mut cfs_cfg = K2CfsConfig::default();
        cfs_cfg.allow_actuation = true;
        cfs_cfg.stats_path = dir.path.join("cfs_stats.json");
        let mut plr_cfg = HarkPlrConfig::default();
        plr_cfg.state_path = dir.path.join("plr.json");

        let mut suite = K2CfsHarkSuite {
            motor_bus: K2MotorBus::new(K2MotorBusConfig::default()),
            cfs_slots: HarkCfsSlots::open(dir.path.join("slots.json"), dir.path.join("cr")),
            pid_profiles: HarkPidProfiles::open(dir.path.join("pids.json"), BTreeMap::new()),
            cfs: K2Cfs::new(cfs_cfg),
            chamber: HarkChamber::new(HarkChamberConfig::default()),
            plr: HarkPlr::open(plr_cfg),
            safety: HarkSafety::new(HarkSafetyConfig::default()),
            fan_feedback: FanFeedback::new(1).unwrap(),
            fans: HarkFans::open(dir.path.join("fans.json")),
            bed_power: HarkBedPower::open(dir.path.join("bed.json"), "auto"),
            maintenance: HarkMaintenance::open(dir.path.join("maint.json")),
            flow_cal: HarkFlowCal::default(),
            calib: HarkCalib::new(),
            mesh_check: HarkMeshCheck::new(),
            cfs_status_revision: 0,
            last_safety_poll_time: None,
            pending_optical_cache_clears: Vec::new(),
        };

        // Unrecognized G-code returns Ok(false)
        assert!(!suite
            .dispatch_gcode(
                &mut host,
                &mut tr,
                "G28 X Y",
                None,
                &["stepper_z", "stepper_z1"],
                5.0
            )
            .unwrap());

        // Recognized G-codes dispatch cleanly through K2CfsHarkSuite
        assert!(suite
            .dispatch_gcode(
                &mut host,
                &mut tr,
                "MOTOR_INIT",
                None,
                &["stepper_z", "stepper_z1"],
                5.0
            )
            .unwrap());
        assert!(suite
            .dispatch_gcode(
                &mut host,
                &mut tr,
                "CFS_STATUS",
                None,
                &["stepper_z", "stepper_z1"],
                5.0
            )
            .unwrap());

        // Verify all 19 Klippy status objects (14 modules + 5 motor MCU temperature sensors) are exported!
        let statuses = suite.all_statuses(&host);
        assert_eq!(statuses.len(), 19);
        assert!(statuses.contains_key("k2_motor_bus"));
        assert!(statuses.contains_key("temperature_sensor motor_e_mcu"));
        assert!(statuses.contains_key("hark_cfs_slots"));
        assert!(statuses.contains_key("k2_cfs"));
        assert!(statuses.contains_key("hark_plr"));

        // Verify CFS_RUNOUT_REFILL from paused state loads new slot, purges 40 mm SHORT, wipes, and issues RESUME!
        let filament_present = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let fp_tx = std::sync::Arc::clone(&filament_present);
        tr.on_cfs_stage5_ok = Some(Box::new(move || {
            fp_tx.store(true, Ordering::SeqCst);
        }));

        struct RefillHost {
            inner: MockHost,
            present: std::sync::Arc<std::sync::atomic::AtomicBool>,
        }
        impl HostAdapter for RefillHost {
            fn monotonic(&self) -> f64 {
                self.inner.monotonic()
            }
            fn pause(&mut self, s: f64) {
                self.inner.pause(s);
            }
            fn respond_info(&mut self, m: &str) {
                self.inner.respond_info(m);
            }
            fn respond_raw(&mut self, l: &str) {
                self.inner.respond_raw(l);
            }
            fn run_gcode(&mut self, sc: &str) -> Result<(), String> {
                self.inner.run_gcode(sc)
            }
            fn print_state(&self) -> PrintStateSnapshot {
                self.inner.print_state()
            }
            fn toolhead_state(&self) -> ToolheadSnapshot {
                self.inner.toolhead_state()
            }
            fn fan_state(&self, name: &str) -> Option<FanReading> {
                self.inner.fan_state(name)
            }
            fn nozzle_filament_detected(&self) -> Option<bool> {
                Some(self.present.load(Ordering::SeqCst))
            }
            fn cutter_switch_returned(&self) -> Option<bool> {
                Some(true)
            }
            fn set_chamber_heater(&mut self, target: f64, max_power: f64) {
                self.inner.set_chamber_heater(target, max_power);
            }
            fn set_toolhead_z_position(&mut self, new_z: f64) {
                self.inner.set_toolhead_z_position(new_z);
            }
        }

        host.ps.state = "paused".into();
        host.th.position = [100.0, 100.0, 2.0, 0.0]; // Low Z below purge_min_z=5.0 -> raise_to_gate lifts first!
        let mut rhost = RefillHost {
            inner: host,
            present: filament_present,
        };
        assert!(suite
            .dispatch_gcode(
                &mut rhost,
                &mut tr,
                "CFS_RUNOUT_REFILL SLOT=C CONFIRM=1",
                None,
                &["stepper_z", "stepper_z1"],
                5.0
            )
            .unwrap());
        assert_eq!(suite.cfs.get_status()["last_runout_refill"], json!("C"));
        assert_eq!(suite.cfs.get_status()["feed_slot"], json!("C"));
        assert_eq!(
            rhost.inner.gcodes.last().map(String::as_str),
            Some("RESUME")
        );
    }

    #[test]
    fn test_from_klipper_config_loads_mainline_stage2_k2plus_cfg_and_tick() {
        // Default paths & `allow_actuation` default `false` when `[k2_cfs]` omits `allow_actuation`
        assert!(!K2CfsConfig::default().allow_actuation);
        assert_eq!(
            K2CfsConfig::default().stats_path,
            PathBuf::from("/mnt/UDISK/printer_data_mainline/config/hark_cfs_stats.json")
        );
        assert_eq!(
            HarkPlrConfig::default().state_path,
            PathBuf::from("/mnt/UDISK/printer_data_mainline/config/hark_plr.json")
        );
        let empty_cfg =
            crate::config::KlipperConfig::parse_str("[printer]\nkinematics: corexy\n", None)
                .unwrap();
        assert_eq!(
            resolve_config_dir(&empty_cfg),
            PathBuf::from("/mnt/UDISK/printer_data_mainline/config")
        );

        // Copy real `config/mainline_stage2_k2plus.cfg` into a temp dir so no files are created in repo `config/`!
        let dir = TempTestDir::new("real_k2plus_cfg");
        let repo_cfg_path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../config/mainline_stage2_k2plus.cfg");
        let temp_cfg_path = dir.path.join("mainline_stage2_k2plus.cfg");
        let raw_cfg = fs::read_to_string(&repo_cfg_path).expect("read mainline_stage2_k2plus.cfg");
        let stripped_includes: String = raw_cfg
            .lines()
            .filter(|l| !l.trim_start().starts_with("[include "))
            .collect::<Vec<_>>()
            .join("\n");
        fs::write(&temp_cfg_path, stripped_includes).unwrap();

        let klipper_cfg = crate::config::KlipperConfig::load(&temp_cfg_path)
            .expect("load mainline_stage2_k2plus.cfg");
        let mut suite = K2CfsHarkSuite::from_klipper_config(&klipper_cfg)
            .expect("K2CfsHarkSuite::from_klipper_config");

        // Verify `[k2_motor_bus]` 10 wake pins + 12 RAM overrides (symmetric `x`/`y` Kp = 250)
        assert_eq!(suite.motor_bus.cfg.wake_pins.len(), 10);
        let x_kp = suite
            .motor_bus
            .cfg
            .param_overrides
            .get("x")
            .and_then(|v| v.iter().find(|s| s.pid == 0x46))
            .expect("x_controller_pos_loop_pid_param_kp override");
        assert_eq!(x_kp.target, 250.0);
        let y_kp = suite
            .motor_bus
            .cfg
            .param_overrides
            .get("y")
            .and_then(|v| v.iter().find(|s| s.pid == 0x46))
            .expect("y_controller_pos_loop_pid_param_kp override");
        assert_eq!(y_kp.target, 250.0);
        let total_overrides: usize = suite
            .motor_bus
            .cfg
            .param_overrides
            .values()
            .map(Vec::len)
            .sum();
        assert_eq!(total_overrides, 12);

        // Verify K2 Plus `[k2_cfs]` positions, timeouts, and `stall_retry_moves` (`Y340, X300`)
        assert!(suite.cfs.cfg.allow_actuation);
        assert_eq!(suite.cfs.cfg.purge_safe_y, 345.0);
        assert_eq!(suite.cfs.cfg.purge_y, 378.0);
        assert_eq!(suite.cfs.cfg.cutter_y, 200.0);
        assert_eq!(suite.cfs.cfg.unload_bus_timeout, 150.0);
        assert_eq!(suite.cfs.cfg.unload_rewind_pause_ms, 300);
        assert_eq!(suite.cfs.cfg.stall_retry_moves[0].y, Some(340.0));
        assert_eq!(suite.cfs.cfg.stall_retry_moves[1].x, Some(300.0));

        // Verify `[hark_chamber] enable: True` & paths resolved to `dir.path`
        assert!(suite.chamber.cfg.enable);
        assert_eq!(suite.plr.cfg.state_path, dir.path.join("hark_plr.json"));
        assert_eq!(suite.cfs.cfg.stats_path, dir.path.join("hark_cfs_stats.json"));

        // Verify `M141` and `M191` are NOT shadowed by `dispatch_gcode` (`Ok(false)`), while `CHAMBER_HEAT` IS (`Ok(true)`)
        let mut host = MockHost::new();
        let mut tr = MockTransport::new();
        assert!(!suite
            .dispatch_gcode(&mut host, &mut tr, "M141 S55", None, &["stepper_z", "stepper_z1"], 5.0)
            .unwrap());
        assert!(!suite
            .dispatch_gcode(&mut host, &mut tr, "M191 S55", None, &["stepper_z", "stepper_z1"], 5.0)
            .unwrap());
        assert!(suite
            .dispatch_gcode(
                &mut host,
                &mut tr,
                "CHAMBER_HEAT TARGET=55",
                None,
                &["stepper_z", "stepper_z1"],
                5.0
            )
            .unwrap());
        assert_eq!(suite.chamber.requested, 55.0);

        // Verify `on_ready` + unified `tick` drives chamber, safety, cached motor temps, tool-map watch, maintenance, & PLR
        tr.monitor_snapshot = Some(json!({
            "ok": true,
            "temp_interval_ms": 15000,
            "motors": {
                "x": {"addr": 0x81, "temp_failures": 0, "temp": {"temp_c": 48.6, "age_ms": 120.0}},
                "y": {"addr": 0x82, "temp_failures": 0, "temp": {"temp_c": 49.2, "age_ms": 120.0}},
                "z": {"addr": 0x83, "temp_failures": 0, "temp": {"temp_c": 41.0, "age_ms": 120.0}},
                "z1": {"addr": 0x84, "temp_failures": 0, "temp": {"temp_c": 41.5, "age_ms": 120.0}}
            }
        }));
        suite.on_ready(&mut host, &mut tr).unwrap();
        let next_dt = suite.tick(host.now, &mut host, &mut tr);
        assert!(next_dt > 0.0 && next_dt <= 1.0);
        let statuses = suite.all_statuses(&host);
        assert_eq!(
            statuses["temperature_sensor motor_x_mcu"]["temperature"],
            json!(48.6)
        );
        suite.on_external_chamber_target(&mut host, 0.0);
        assert_eq!(suite.chamber.requested, 0.0);
    }

    #[test]
    fn test_wake_pins_unwired_error_raii_mid_sequence_restore_retry_and_bus_commands() {
        // 1. Production `K2BusdSocketTransport` without wake-pin GPIO callbacks + default `HostAdapter`
        //    must return an explicit error instead of silently updating an in-memory map!
        struct BareHost(MockHost);
        impl HostAdapter for BareHost {
            fn monotonic(&self) -> f64 {
                self.0.monotonic()
            }
            fn pause(&mut self, s: f64) {
                self.0.pause(s);
            }
            fn respond_info(&mut self, m: &str) {
                self.0.respond_info(m);
            }
            fn respond_raw(&mut self, l: &str) {
                self.0.respond_raw(l);
            }
            fn run_gcode(&mut self, sc: &str) -> Result<(), String> {
                self.0.run_gcode(sc)
            }
            fn print_state(&self) -> PrintStateSnapshot {
                self.0.print_state()
            }
            fn toolhead_state(&self) -> ToolheadSnapshot {
                self.0.toolhead_state()
            }
            fn fan_state(&self, name: &str) -> Option<FanReading> {
                self.0.fan_state(name)
            }
            fn set_chamber_heater(&mut self, t: f64, p: f64) {
                self.0.set_chamber_heater(t, p);
            }
            fn set_toolhead_z_position(&mut self, z: f64) {
                self.0.set_toolhead_z_position(z);
            }
        }
        let mut bare_host = BareHost(MockHost::new());
        assert_eq!(
            bare_host.cutter_switch_returned(),
            None,
            "HostAdapter::cutter_switch_returned default must fail closed (None)"
        );
        let mut prod_tr = K2BusdSocketTransport::new("/tmp/k2busd_nonexistent_test.sock");
        assert!(prod_tr.read_wake_pin("mcu", "PB9").is_err());
        assert!(prod_tr.set_wake_pin("mcu", "PB9", 0).is_err());
        let mut unwired_bus = K2MotorBus::new(K2MotorBusConfig::default());
        assert!(unwired_bus
            .wake_motors(&mut bare_host, &mut prod_tr)
            .is_err());
        assert!(!unwired_bus.motors_ready);

        // 2. Mid-sequence GPIO failure on pin #4 during wake pass 1:
        //    RAII `WakePinRestoreGuard` must restore pins #1..#3, AND `wake_motors` must retry pass 2 and succeed!
        let mut host = MockHost::new();
        let mut tr = MockTransport::new();
        let initial_pins = tr.wake_pins.clone();
        tr.fail_wake_set_on_call = Some(4); // Fail on 4th `set_wake_pin` in attempt 1!
        let mut cfg = K2MotorBusConfig::default();
        // Unknown param IDs must be rejected
        assert!(cfg.add_param_override("x", "0xFE", 1.0).is_err());
        cfg.add_param_override("x", "0x46", 100.0).unwrap();
        let mut bus = K2MotorBus::new(cfg);
        bus.update_busd_monitor(&mut tr, Some(3000), Some(1), Some(2000), Some(&["ff0a".into()]));

        assert!(bus.wake_motors(&mut host, &mut tr).unwrap());
        assert!(bus.motors_ready);
        assert_eq!(
            tr.wake_pins, initial_pins,
            "RAII guard + pass 2 completion must restore all 10 wake pins to exact prior levels"
        );
        // `MOTOR_INIT` must preserve CFS monitor config (`cfs_interval_ms == 2000`, `cfs_cmds == ["ff0a"]`)!
        let last_mon = tr.monitor_configs.last().expect("monitor config sent");
        assert_eq!(last_mon["fault_interval_ms"], json!(3000));
        assert_eq!(last_mon["cfs_interval_ms"], json!(2000));
        assert_eq!(last_mon["cfs_cmds"], json!(["ff0a"]));
        // `e` transparent_send timeout must be 50ms (not 200ms)
        assert_eq!(tr.last_e_timeout_ms, Some(50));

        // 3. Integer `MOTOR_SYS_PARAM` value `2.6` rounds to `3` without `verify_mismatch`
        bus.cmd_motor_sys_param(
            &mut host,
            &mut tr,
            &GcodeParams::parse_line("MOTOR_SYS_PARAM MOTOR=x ID=0xAD DATA=1 PARAMS=2.6"),
        )
        .unwrap();
        assert_eq!(tr.motors[&0x81].params[&0xAD], 3.0);

        // 4. 32-bit ARMv7 safety: `NUM=4294967297` (`(1 << 32) + 1`) must NOT truncate to `NUM=1`!
        assert!(bus
            .cmd_motor_sys_param(
                &mut host,
                &mut tr,
                &GcodeParams::parse_line("MOTOR_SYS_PARAM NUM=4294967297 ID=0x46 DATA=2"),
            )
            .is_err());

        // 5. `MOTOR_TEMPS`, `MOTOR_E_ADDR`, `MOTOR_VALUES`, `MOTOR_FAULTS`, and `MOTOR_BUS_SEND`
        bus.cmd_motor_temps(&mut host, &mut tr).unwrap();
        bus.cmd_motor_e_addr(&mut host, &mut tr).unwrap();
        bus.cmd_motor_values(&mut host, &mut tr, &GcodeParams::parse_line("MOTOR_VALUES MOTOR=x INDEX=0x11"))
            .unwrap();
        bus.cmd_motor_fault_check(&mut host, &mut tr).unwrap();
        bus.cmd_motor_bus_send(
            &mut host,
            &mut tr,
            &GcodeParams::parse_line("MOTOR_BUS_SEND ADDR=129 PAYLOAD=000c0b"),
        )
        .unwrap();
        assert!(host
            .infos
            .iter()
            .any(|i| i.contains("mcu_temp(11)=42.5000")));
        assert!(host
            .infos
            .iter()
            .any(|i| i.contains("0x85 (as expected)")));
    }

    #[test]
    fn extruder_fast_poll_uses_12ms_without_predrain_and_falls_back_to_50ms() {
        let mut tr = MockTransport::new();
        let mut bus = K2MotorBus::new(K2MotorBusConfig::default());

        // 1. Fast `FUNC_GET` telemetry read on `"e"` uses a single 12 ms RPC with no pre-drain.
        tr.e_calls.clear();
        let iq = bus.read_value(&mut tr, "e", GET_IQ).unwrap();
        assert!(iq.is_some());
        assert_eq!(tr.e_calls.len(), 1, "fast GET must not issue pre-drain RPC");
        assert!(tr.e_calls[0].0 > 0);
        assert_eq!(tr.e_calls[0].1, 12);

        // 2. Fast `0x0C 0x0B` protection fault poll on `"e"` also uses 12 ms with no pre-drain.
        tr.e_calls.clear();
        let (frame, _) = bus
            .motor_request(&mut tr, "e", &STATUS_PAYLOAD, None, 0.2)
            .unwrap();
        assert!(frame.is_some());
        assert_eq!(tr.e_calls.len(), 1);
        assert!(tr.e_calls[0].0 > 0);
        assert_eq!(tr.e_calls[0].1, 12);

        // 3. When attempt 1 drops its reply (send + follow-up read empty), attempt 2 retries with
        //    the 2 ms pre-drain + 50 ms window and succeeds.
        tr.e_calls.clear();
        tr.drop_e_replies_remaining = 2;
        let iq_retry = bus.read_value(&mut tr, "e", GET_IQ).unwrap();
        assert!(iq_retry.is_some());
        assert_eq!(tr.e_calls.len(), 4, "calls={:?}", tr.e_calls);
        assert_eq!(tr.e_calls[0].1, 12);
        assert_eq!(tr.e_calls[1], (0, 12));
        assert_eq!(tr.e_calls[2], (0, 2)); // retry pre-drain
        assert!(tr.e_calls[3].0 > 0 && tr.e_calls[3].1 == 50);

        // 4. Non-fast `FUNC_SYS_PARAM` read still uses pre-drain + 50 ms on attempt 1.
        tr.e_calls.clear();
        let (param_frame, _) = bus
            .motor_request(&mut tr, "e", &build_sys_param_read(0x46), None, 0.2)
            .unwrap();
        assert!(param_frame.is_some());
        assert_eq!(tr.e_calls.len(), 2);
        assert_eq!(tr.e_calls[0], (0, 2));
        assert!(tr.e_calls[1].0 > 0 && tr.e_calls[1].1 == 50);
    }

    #[test]
    fn test_cfs_safety_interlocks_raii_kp_guard_purge_fan_toolchange_and_utf8_moves() {
        let dir = TempTestDir::new("cfs_audit_fixes");
        let mut host = MockHost::new();
        let mut tr = MockTransport::new();

        // 1. UTF-8 multibyte input in `parse_stall_retry_moves` must return clean `Err`, never panic!
        assert!(parse_stall_retry_moves("é255, X100", 300.0, 300.0).is_err());
        assert!(parse_stall_retry_moves("🔥", 300.0, 300.0).is_err());

        let mut bus_cfg = K2MotorBusConfig::default();
        bus_cfg.add_param_override("x", "0x46", 100.0).unwrap();
        let mut bus = K2MotorBus::new(bus_cfg);
        bus.wake_motors(&mut host, &mut tr).unwrap();

        let mut cfs_cfg = K2CfsConfig::default();
        cfs_cfg.allow_actuation = true;
        cfs_cfg.stall_retry_motion = true;
        cfs_cfg.stats_path = dir.path.join("stats.json");
        let mut cfs = K2Cfs::new(cfs_cfg);

        // 2. Fail-closed cutter switch (`cutter_switch_state == None` & `host.cutter_returned == None`)
        assert_eq!(cfs.cutter_switch_state, None);
        host.cutter_returned = None;
        assert!(cfs
            .cmd_cfs_cutter_calibrate(
                &mut host,
                &mut bus,
                &mut tr,
                &GcodeParams::parse_line("CFS_CUTTER_CALIBRATE METHOD=SENSOR CONFIRM=1"),
            )
            .is_err());
        host.cutter_returned = Some(true);

        // 3. `STALL` requires `CONFIRM=1` even before `require_idle`, and validates `START`/`STOP`/`STEP`!
        host.ps.state = "printing".into();
        let no_conf_err = cfs
            .cmd_cfs_cutter_calibrate(
                &mut host,
                &mut bus,
                &mut tr,
                &GcodeParams::parse_line("CFS_CUTTER_CALIBRATE METHOD=STALL"),
            )
            .unwrap_err();
        assert!(no_conf_err.contains("CONFIRM=1"));
        host.ps.state = "standby".into();
        for bad in [
            "CFS_CUTTER_CALIBRATE METHOD=STALL CONFIRM=1 STEP=0",
            "CFS_CUTTER_CALIBRATE METHOD=STALL CONFIRM=1 STEP=-0.1",
            "CFS_CUTTER_CALIBRATE METHOD=STALL CONFIRM=1 STOP=-12",
            "CFS_CUTTER_CALIBRATE METHOD=STALL CONFIRM=1 START=1",
            "CFS_CUTTER_CALIBRATE METHOD=SENSOR CONFIRM=1 SPEED=0",
            "CFS_CUTTER_CALIBRATE METHOD=SENSOR CONFIRM=1 SPEED=25",
            "CFS_CUTTER_CALIBRATE METHOD=SENSOR CONFIRM=1 STOP=-12",
            "CFS_CUTTER_CALIBRATE METHOD=SENSOR CONFIRM=1 STEP=0.001",
        ] {
            assert!(
                cfs.cmd_cfs_cutter_calibrate(&mut host, &mut bus, &mut tr, &GcodeParams::parse_line(bad))
                    .is_err(),
                "{bad} must fail bounds validation"
            );
        }

        // 4. RAII `CutterStallKpGuard`: if a ram move errors mid-calibration after stiffening `x` `Kp` to `300.0`,
        //    `Drop` MUST still restore `x` `Kp` back to `100.0`!
        host.fail_gcode_containing = Some("X-7.300".into());
        assert!(cfs
            .cmd_cfs_cutter_calibrate(
                &mut host,
                &mut bus,
                &mut tr,
                &GcodeParams::parse_line(
                    "CFS_CUTTER_CALIBRATE METHOD=STALL START=-7.3 STOP=-7.6 STEP=0.1 CONFIRM=1"
                ),
            )
            .is_err());
        host.fail_gcode_containing = None;
        assert_eq!(
            tr.motors[&0x81].params[&0x46],
            100.0,
            "RAII CutterStallKpGuard must restore motor X Kp=100 on mid-ram error"
        );

        // 5. `_purge_fan`: PETG gets `M106 S0`, PLA gets `M106 S30`, and PETG->PLA `CHANGE=1` gets `M106 S0`!
        let mut slots = HarkCfsSlots::open(dir.path.join("slots.json"), dir.path.join("cr"));
        slots
            .cmd_cfs_slot_set(
                &mut host,
                &GcodeParams::parse_line("CFS_SLOT_SET SLOT=A NAME=PLA1 TYPE=PLA"),
            )
            .unwrap();
        slots
            .cmd_cfs_slot_set(
                &mut host,
                &GcodeParams::parse_line("CFS_SLOT_SET SLOT=B NAME=PETG1 TYPE=PETG"),
            )
            .unwrap();
        assert_eq!(
            cfs.purge_fan_for_slots(&host, &["A".into()], Some(&slots)),
            30
        );
        assert_eq!(
            cfs.purge_fan_for_slots(&host, &["B".into()], Some(&slots)),
            0
        );
        assert_eq!(
            cfs.purge_fan_for_slots(&host, &["A".into(), "B".into()], Some(&slots)),
            0
        );

        host.th.position = [115.0, 291.5, 10.0, 0.0];
        host.nozzle_filament = Some(true);
        tr.cfs_active_mask = 0x02; // Slot B (PETG)
        host.gcodes.clear();
        cfs.cmd_cfs_purge_with_slots(
            &mut host,
            &mut bus,
            &mut tr,
            Some(&slots),
            &GcodeParams::parse_line("CFS_PURGE CONFIRM=1 SHORT=1 LENGTH=40"),
        )
        .unwrap();
        assert!(
            host.gcodes.iter().any(|g| g.contains("M106 S0")),
            "PETG purge must run with M106 S0"
        );

        // 6. `CFS_TOOLCHANGE` up-front bounds checks & negative `TOOL` rejection before `M400` / motion
        host.ps.state = "printing".into();
        host.gcodes.clear();
        for bad_tc in [
            "CFS_TOOLCHANGE SLOT=A PURGE=10",
            "CFS_TOOLCHANGE SLOT=A PURGE_FALLBACK=400",
            "CFS_TOOLCHANGE SLOT=A FLUSH=-5",
            "CFS_TOOLCHANGE SLOT=A TOOL=-1",
            "CFS_TOOLCHANGE SLOT=A OLD_TOOL=4",
        ] {
            assert!(cfs
                .cmd_cfs_toolchange(&mut host, &mut bus, &mut tr, Some(&slots), &GcodeParams::parse_line(bad_tc))
                .is_err());
        }
        assert!(
            host.gcodes.is_empty(),
            "bad CFS_TOOLCHANGE params must fail before M400 or any motion"
        );

        // 7. `flex_filament_path` propagates mid-sweep motion error instead of continuing Stage 4 off-chute!
        host.ps.state = "standby".into();
        host.th.position = [115.0, 291.5, 10.0, 0.0];
        host.nozzle_filament = Some(false);
        tr.cfs_active_mask = 0x00;
        tr.cfs_stage5_errors.push_back(CFS_STATUS_ODOMETER_STALLED);
        host.fail_gcode_containing = Some("Y255.000".into());
        let load_err = cfs
            .cmd_cfs_load(
                &mut host,
                &mut bus,
                &mut tr,
                &GcodeParams::parse_line("CFS_LOAD SLOT=A CONFIRM=1"),
            )
            .unwrap_err();
        host.fail_gcode_containing = None;
        assert!(load_err.contains("Y255.000"));
    }

    #[test]
    fn test_forgiving_json_schemas_legacy_slot_upgrade_slot_edit_and_pid_calibrate() {
        let dir = TempTestDir::new("forgiving_json");
        let cr_dir = dir.path.join("creality");
        fs::create_dir_all(&cr_dir).unwrap();
        fs::write(
            cr_dir.join("material_database.json"),
            serde_json::to_vec(&json!({
                "result": {
                    "list": [{
                        "base": {"id": "01001", "name": "Hyper PLA", "brand": "Creality", "materialType": "PLA"},
                        "kvParam": {"nozzle_temperature": 220, "hot_plate_temp": 55, "pressure_advance": 0.04}
                    }]
                }
            }))
            .unwrap(),
        )
        .unwrap();

        // 1. Legacy/partial `hark_cfs_slots.json` with float ints, missing keys, legacy `filament: ""`, and extra fields!
        let store_path = dir.path.join("hark_cfs_slots.json");
        fs::write(
            &store_path,
            serde_json::to_vec(&json!({
                "revision": 7.0,
                "slots": {
                    "A": {"loaded": true, "name": "Hyper PLA", "color": "1E88E5", "source": "manual", "custom_slot_tag": "keepA"},
                    "B": {"loaded": 1, "filament": "u-petg", "name": "My PETG", "type": "PETG", "nozzle_temp": 245.4}
                },
                "library": [
                    {"id": "u-petg", "name": "My PETG", "type": "PETG", "nozzle_temp": 245.0, "extra_lib": 42}
                ]
            }))
            .unwrap(),
        )
        .unwrap();

        let slots = HarkCfsSlots::open(&store_path, &cr_dir);
        assert!(slots.slots["A"].loaded);
        assert_eq!(
            slots.slots["A"].filament, "cr-01001",
            "legacy slot without `filament` ID must upgrade from matching profile"
        );
        assert_eq!(slots.slots["A"].nozzle_temp, 220);
        assert_eq!(
            slots.slots["A"].extra.get("custom_slot_tag"),
            Some(&json!("keepA"))
        );
        assert_eq!(slots.slots["B"].nozzle_temp, 245);
        assert_eq!(
            slots.library["u-petg"].extra.get("extra_lib"),
            Some(&json!(42))
        );

        // 2. `CFS_SLOTS` Edit buttons + 3-step `CFS_SLOT_EDIT` + `MENU=1`
        let mut host = MockHost::new();
        slots.cmd_cfs_slots(&mut host, true);
        assert!(host
            .raws
            .iter()
            .any(|r| r.contains("action:prompt_button Edit A|CFS_SLOT_EDIT SLOT=A|primary")));
        host.raws.clear();
        slots
            .cmd_cfs_slot_edit(&mut host, &GcodeParams::parse_line("CFS_SLOT_EDIT SLOT=A"))
            .unwrap();
        assert!(host
            .raws
            .iter()
            .any(|r| r.contains("CFS_SLOT_CLEAR SLOT=A MENU=1")));
        host.raws.clear();
        slots
            .cmd_cfs_slot_edit(
                &mut host,
                &GcodeParams::parse_line("CFS_SLOT_EDIT SLOT=A TYPE=PLA NAME=\"Hyper PLA\""),
            )
            .unwrap();
        assert!(host
            .raws
            .iter()
            .any(|r| r.contains("CFS_SLOT_SET SLOT=A NAME=\"Hyper PLA\" COLOR=000000 MENU=1")));

        // 3. Forgiving `hark_cfs_stats.json` + `hark_pid_profiles.json` (`date` preserved + `CALIBRATE=`)
        let stats_path = dir.path.join("hark_cfs_stats.json");
        fs::write(
            &stats_path,
            serde_json::to_vec(&json!({
                "slots": {
                    "A": {"loads": 12.0, "recent": [true, 0, "1"], "future_metric": 7}
                }
            }))
            .unwrap(),
        )
        .unwrap();
        let mut cfs_cfg = K2CfsConfig::default();
        cfs_cfg.stats_path = stats_path;
        let cfs = K2Cfs::new(cfs_cfg);
        assert_eq!(cfs.slot_stats["A"].loads, 12);
        assert_eq!(cfs.slot_stats["A"].recent, vec![true, false, true]);
        assert_eq!(
            cfs.slot_stats["A"].extra.get("future_metric"),
            Some(&json!(7))
        );

        let pid_path = dir.path.join("hark_pid_profiles.json");
        fs::write(
            &pid_path,
            serde_json::to_vec(&json!({
                "extruder": {
                    "pla": {"kp": 28.5, "ki": 2.1, "kd": 95.0, "date": "2026-12-06 14:20", "target": 220}
                }
            }))
            .unwrap(),
        )
        .unwrap();
        let mut defs = BTreeMap::new();
        defs.insert(
            "extruder".into(),
            PidProfileEntry {
                kp: 37.904,
                ki: 6.265,
                kd: 57.33,
                note: Some("config".into()),
                ..Default::default()
            },
        );
        let mut pids = HarkPidProfiles::open(&pid_path, defs);
        assert_eq!(
            pids.profiles["extruder"]["pla"].date.as_deref(),
            Some("2026-12-06 14:20")
        );
        // Updating gains preserves `date`!
        pids.cmd_pid_profile(
            &mut host,
            &GcodeParams::parse_line("PID_PROFILE SAVE=pla KP=29.1"),
        )
        .unwrap();
        let saved_json: Value = serde_json::from_slice(&fs::read(&pid_path).unwrap()).unwrap();
        assert_eq!(
            saved_json["extruder"]["pla"]["date"],
            json!("2026-12-06 14:20")
        );

        // `PID_PROFILE CALIBRATE=petg TARGET=245 FAN=0.5` runs M106 -> autotune -> M107 and saves!
        host.autotune_result = Some((31.25, 3.45, 70.125));
        host.gcodes.clear();
        pids.cmd_pid_profile(
            &mut host,
            &GcodeParams::parse_line("PID_PROFILE CALIBRATE=petg TARGET=245 FAN=0.5"),
        )
        .unwrap();
        assert_eq!(host.gcodes.first().map(String::as_str), Some("M106 S128"));
        assert_eq!(host.gcodes.last().map(String::as_str), Some("M107"));
        assert_eq!(pids.profiles["extruder"]["petg"].kp, 31.25);
        assert_eq!(pids.profiles["extruder"]["petg"].target, Some(245.0));
    }

    #[test]
    fn test_plr_python_speed_factor_full_gcode_state_mesh_chamber_fan_extruder_fan_and_flow_cal_dispatch() {
        let dir = TempTestDir::new("plr_and_flow_audit");
        let gcodes_dir = dir.path.join("gcodes");
        fs::create_dir_all(&gcodes_dir).unwrap();
        let gcode_file = gcodes_dir.join("asa_part.gcode");
        fs::write(&gcode_file, b"G28\nG1 X100 Y100 Z8.4 E22.0\nG1 X120 Y120 Z8.4 E25.0\n").unwrap();
        let meta = fs::metadata(&gcode_file).unwrap();
        let mtime = meta
            .modified()
            .unwrap()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_secs_f64();

        // 1. Write a real Python-shaped `hark_plr.json` with `speed_factor = 1.0 / 60.0` (100% in Klipper),
        //    `base_position` carrying `SET_GCODE_OFFSET Z=-0.18` (`hot_comp`), `chamber_fan`, and `mesh`!
        let plr_path = dir.path.join("hark_plr.json");
        let mesh_json = json!({
            "name": "adaptive",
            "params": {"min_x": 50.0, "max_x": 250.0, "min_y": 50.0, "max_y": 250.0},
            "matrix": [[0.01, 0.02], [0.00, -0.01]]
        });
        fs::write(
            &plr_path,
            serde_json::to_vec(&json!({
                "version": 1,
                "session": "py-session-1",
                "saved_at": 1_765_000_000.0,
                "file": {
                    "path": "asa_part.gcode",
                    "size": meta.len(),
                    "mtime": mtime,
                    "position": 28
                },
                "gcode": {
                    "absolute_coord": true,
                    "absolute_extrude": true,
                    "base_position": [0.0, 0.0, -0.18, 10.0],
                    "last_position": [100.0, 100.0, 8.4, 32.5],
                    "homing_position": [0.0, 0.0, 0.0, 0.0],
                    "speed": 120.0,
                    "speed_factor": 1.0 / 60.0,
                    "extrude_factor": 0.98
                },
                "max_z": 8.4,
                "heaters": {
                    "extruder": 260.0,
                    "heater_bed": 100.0,
                    "heater_generic chamber_heater": 55.0
                },
                "fans": {"fan": 0.2},
                "chamber_fan": {"target": 45.0, "manual": 1},
                "pressure_advance": [0.036, 0.04],
                "limits": [500.0, 12000.0, 0.5, 5.0],
                "mesh": mesh_json,
                "excluded": [],
                "cfs_slot": null,
                "z_frame": {
                    "motors": {"stepper_z": 348.5, "stepper_z1": 348.5},
                    "position_endstop": 350.0
                }
            }))
            .unwrap(),
        )
        .unwrap();

        let mut host = MockHost::new();
        host.ps.sdcard_root = gcodes_dir.clone();
        host.th.position[2] = 345.0;

        let mut plr_cfg = HarkPlrConfig::default();
        plr_cfg.state_path = plr_path.clone();
        let mut plr = HarkPlr::open(plr_cfg);
        plr.on_ready(&mut host);
        assert!(plr.is_available(), "startup journal must be offered");

        plr.cmd_plr_resume(
            &mut host,
            &GcodeParams::parse_line("PLR_RESUME CONFIRM=1"),
            false,
            5.0,
            &["stepper_z", "stepper_z1"],
            5.0,
        )
        .unwrap();

        // Must send M220 S100 (never M220 S2!), restore Z=-0.1800 offset, restore mesh, restore chamber_fan, and set extruder_fan=1!
        let all_gcode = host.gcodes.join("\n");
        assert!(
            all_gcode.contains("M220 S100") && !all_gcode.contains("M220 S2"),
            "Python 1/60 speed_factor must resume as M220 S100, got:\n{all_gcode}"
        );
        assert!(all_gcode.contains("SET_GCODE_OFFSET X=0.0000 Y=0.0000 Z=-0.1800 MOVE=0"));
        assert!(all_gcode.contains("M221 S98"));
        assert!(all_gcode.contains("G92 E22.50000"));
        assert!(all_gcode.contains("G1 F7200.0"));
        assert!(all_gcode.contains("M141 S45.0"));
        assert!(all_gcode.contains("SET_GCODE_VARIABLE MACRO=_CHAMBER_FAN VARIABLE=manual VALUE=1"));
        assert!(all_gcode.contains("SET_PIN PIN=extruder_fan VALUE=1"));
        assert_eq!(host.restored_meshes, vec![Some(mesh_json)]);
        assert!(
            !plr.is_available(),
            "PLR `available` must clear immediately after resume"
        );

        // Mid-print checkpoint must record `chamber_fan` AND keep `available == false` while printing!
        host.ps.state = "printing".into();
        host.ps.sdcard_file_path = Some(gcode_file);
        host.ps.sdcard_is_active = true;
        host.ps.next_file_position = 35;
        host.chamber_fan = Some((50.0, 1));
        host.th.print_time = 10.0;
        host.th.estimated_print_time = 15.0;
        plr.follow(&host, None, None, None, None).unwrap(); // clears `resuming`
        host.ps.state = "standby".into();
        plr.follow(&host, None, None, None, None).unwrap();
        host.ps.state = "printing".into();
        plr.follow(&host, None, None, None, None).unwrap(); // starts fresh session
        plr.after_line(&host, "G1 X120 Y120 Z8.4 E25.0");
        host.pause(12.0);
        plr.follow(&host, None, None, None, None).unwrap();
        assert!(
            !plr.is_available(),
            "PLR `available` must stay false mid-print so tool_map does not falsely persist"
        );
        assert_eq!(
            plr.journal.as_ref().unwrap().chamber_fan,
            Some(json!({"target": 50.0, "manual": 1}))
        );

        // 2. `FLOW_CAL_RUN` via `K2CfsHarkSuite::dispatch_gcode` + `FAN_MIN_CAL` / `CALIBRATE_RETRACTION` bounds!
        let mut suite = K2CfsHarkSuite {
            motor_bus: K2MotorBus::new(K2MotorBusConfig::default()),
            cfs_slots: HarkCfsSlots::open(dir.path.join("slots.json"), dir.path.join("cr")),
            pid_profiles: HarkPidProfiles::open(dir.path.join("pids.json"), BTreeMap::new()),
            cfs: K2Cfs::new(K2CfsConfig::default()),
            chamber: HarkChamber::new(HarkChamberConfig::default()),
            plr,
            safety: HarkSafety::new(HarkSafetyConfig::default()),
            fan_feedback: FanFeedback::new(1).unwrap(),
            fans: HarkFans::open(dir.path.join("fans.json")),
            bed_power: HarkBedPower::open(dir.path.join("bed.json"), "auto"),
            maintenance: HarkMaintenance::open(dir.path.join("maint.json")),
            flow_cal: HarkFlowCal::default(),
            calib: HarkCalib::new(),
            mesh_check: HarkMeshCheck::new(),
            cfs_status_revision: 0,
            last_safety_poll_time: None,
            pending_optical_cache_clears: Vec::new(),
        };
        let mut tr = MockTransport::new();
        host.ps.state = "standby".into();
        host.flow_rest_queue.push_back((0.0, 10_000.0));
        host.flow_rest_queue.push_back((20.0, 11_000.0));
        host.flow_step_fn = Some(Box::new(|flow| match flow as i64 {
            8 => Some((3.0, vec![90_150.0; 12])),
            10 => Some((6.0, vec![110_300.0; 12])),
            12 => Some((9.0, vec![130_450.0; 12])),
            14 => Some((12.0, vec![153_400.0; 12])),
            16 => Some((15.0, vec![180_350.0; 12])),
            18 => Some((18.0, vec![210_700.0; 12])),
            _ => None,
        }));
        host.gcodes.clear();
        assert!(suite
            .dispatch_gcode(
                &mut host,
                &mut tr,
                "FLOW_CAL_RUN FLOWS=8,10,12,14,16,18 APPLY=1",
                None,
                &["stepper_z", "stepper_z1"],
                5.0
            )
            .unwrap());
        assert_eq!(suite.flow_cal.get_status()["last"]["cap"], json!(12.0));
        assert!(host.gcodes.iter().any(|g| g == "SET_MAX_FLOW FLOW=12.0"));

        // `FAN_MIN_CAL STEP=0` and `CALIBRATE_RETRACTION START=50` bounds checks
        assert!(suite
            .dispatch_gcode(
                &mut host,
                &mut tr,
                "FAN_MIN_CAL STEP=0",
                None,
                &["stepper_z", "stepper_z1"],
                5.0
            )
            .is_err());
        suite
            .cfs_slots
            .cmd_cfs_slot_set(
                &mut host,
                &GcodeParams::parse_line("CFS_SLOT_SET SLOT=A NAME=PLA1 TYPE=PLA"),
            )
            .unwrap();
        assert!(suite
            .dispatch_gcode(
                &mut host,
                &mut tr,
                "CALIBRATE_RETRACTION SLOT=A START=50",
                None,
                &["stepper_z", "stepper_z1"],
                5.0
            )
            .is_err());
    }

    #[test]
    fn test_cfs_hark_audit_fixes_toolchange_clamp_finite_checks_and_bed_power_save0() {
        let dir = TempTestDir::new("cfs_hark_audit_fixes");

        // 1. HarkFlowCal::cmd_flow_cal_run rejects NaN / Infinity
        let mut fc = HarkFlowCal::default();
        let mut host = MockHost::new();
        assert!(fc
            .cmd_flow_cal_run(&mut host, &GcodeParams::parse_line("FLOW_CAL_RUN FLOWS=inf,10"), None)
            .is_err());
        assert!(fc
            .cmd_flow_cal_run(&mut host, &GcodeParams::parse_line("FLOW_CAL_RUN FLOWS=NaN,10"), None)
            .is_err());

        // 2. HarkCalib::cmd_calib_pick rejects NaN / Infinity
        let mut cal = HarkCalib::new();
        assert!(cal
            .cmd_calib_pick(
                &mut host,
                &GcodeParams::parse_line("CALIB_PICK KIND=flow SLOT=A VALUES=0.95,NaN,1.05")
            )
            .is_err());
        assert!(cal
            .cmd_calib_pick(
                &mut host,
                &GcodeParams::parse_line("CALIB_PICK KIND=retraction SLOT=A VALUES=0.4,inf")
            )
            .is_err());

        // 3. HarkBedPower::cmd_bed_power_calibrate aborts cleanly on shutdown & SAVE=0 doesn't persist
        let mut bp = HarkBedPower::open(dir.path.join("bed_power.json"), "auto");
        host.th.bed_temp = 25.0;
        host.ps.is_shutdown = true;
        let sd_err = bp.cmd_bed_power_calibrate(
            &mut host,
            &GcodeParams::parse_line("BED_POWER_CALIBRATE SAVE=0"),
        );
        assert!(sd_err.is_err(), "BED_POWER_CALIBRATE must abort on shutdown");
        host.ps.is_shutdown = false;

        let samples = vec![(0.0, 26.0), (1.0, 27.0), (2.0, 28.5), (3.0, 30.0)];
        let v = bp.calibrate_from_samples(&mut host, &samples, false).unwrap();
        assert_eq!(v, "220");
        assert!(bp.state.get("slope").is_none());

        // 4. HarkSafety homing_begin / homing_end / motors_off bus_quiet window
        let mut safety = HarkSafety::new(HarkSafetyConfig::default());
        let bus = K2MotorBus::new(K2MotorBusConfig::default());
        assert!(!safety.bus_quiet(100.0, &bus));
        safety.homing_begin(100.0);
        assert!(safety.bus_quiet(100.5, &bus));
        safety.homing_end(101.0);
        assert!(safety.bus_quiet(101.5, &bus));
        assert!(!safety.bus_quiet(120.0, &bus));
        safety.motors_off(130.0);
        assert!(safety.bus_quiet(130.5, &bus));

        // 5. K2Cfs::cmd_cfs_toolchange near axis_maximum[2] clamps lift_z to axis_maximum[2]
        let mut cfs = K2Cfs::new(K2CfsConfig {
            allow_actuation: true,
            toolchange_lift: 5.0,
            purge_min_z: 10.0,
            ..K2CfsConfig::default()
        });
        cfs.fitted = true;
        cfs.status.insert("feed_slot".into(), json!("A"));
        cfs.status.insert("feed_enabled".into(), json!(true));
        host.ps.state = "printing".into();
        host.nozzle_filament = Some(true);
        host.th.position = [100.0, 100.0, 348.0, 0.0];
        host.th.gcode_position = [100.0, 100.0, 348.0, 0.0];
        host.th.axis_maximum = [350.0, 350.0, 350.0];
        host.th.homed_axes = "xyz".into();
        host.th.extruder_target = 220.0;
        host.gcodes.clear();
        let mut bus2 = K2MotorBus::new(K2MotorBusConfig::default());
        let mut tr = MockTransport::new();
        tr.cfs_active_mask = 0x01; // Slot A loaded
        let _ = cfs.cmd_cfs_toolchange(
            &mut host,
            &mut bus2,
            &mut tr,
            None,
            &GcodeParams::parse_line("CFS_TOOLCHANGE SLOT=B"),
        );
        assert!(
            host.gcodes.iter().any(|g| g.contains("G1 Z350.000")),
            "toolchange near Z max must clamp lift to Z350.000, got: {:?}",
            host.gcodes
        );
    }

    #[test]
    fn test_motor_telemetry_integer_get_channels_bracketed_tracking_and_runtime_override() {
        let mut host = MockHost::new();
        let mut tr = MockTransport::new();
        let mut bus = K2MotorBus::new(K2MotorBusConfig::default());
        assert!(bus.wake_motors(&mut host, &mut tr).unwrap());

        // Set realistic winding R, L, Ke on motor X (`0x81`)
        if let Some(mx) = tr.motors.get_mut(&0x81) {
            mx.params.insert(0x29, 0.78);
            mx.params.insert(0x2A, 0.0014);
            mx.params.insert(0x2B, 0.098676);
        }

        // 1. Integer vs float `0x08` channels in `MOTOR_VALUES`:
        //    `step_pulse_cnt` (`0x0b` i32 = -640), `zazen_active` (`0x0e` u32 = 1),
        //    `encoder_raw_15b` (`0x0f` u32 = 7831), `mcu_temp` (`0x11` f32 = 42.5000), `vbus` (`0x12` f32 = 24.6200)
        host.infos.clear();
        bus.cmd_motor_values(
            &mut host,
            &mut tr,
            &GcodeParams::parse_line("MOTOR_VALUES MOTOR=x INDEX=11,14,15,17,18"),
        )
        .unwrap();
        let line = host.infos.last().expect("MOTOR_VALUES output");
        assert!(line.contains("step_cnt(0b)=-640"), "line={line}");
        assert!(line.contains("zazen(0e)=1"), "line={line}");
        assert!(line.contains("enc_raw(0f)=7831"), "line={line}");
        assert!(line.contains("mcu_temp(11)=42.5000"), "line={line}");
        assert!(line.contains("vbus(12)=24.6200"), "line={line}");

        // 2. `read_bracketed_tracking_sample`: 10-byte DMA-safe 3-point tracking bracket
        //    (`1.5000 - 1.4996 = +0.0004 rad` -> `0.0004 * 40 / (2*pi) * 1000 = +2.546 µm`)
        let brk = bus
            .read_bracketed_tracking_sample(&host, &mut tr, "x", 40.0)
            .unwrap()
            .expect("bracketed sample");
        assert!((brk.err_um - 2.5465).abs() < 0.05, "brk={brk:?}");
        assert!((brk.err_rad - 0.0004).abs() < 1.0e-5, "brk={brk:?}");

        // 3. `cmd_motor_telemetry` (`MOTOR_TELEMETRY`): populates `bus.get_status()["telemetry"]`
        //    with voltage-ellipse utilization (`< 30%` at `39.2 rad/s` on `24.62 V` bus) and `zazen` state
        host.infos.clear();
        bus.cmd_motor_telemetry(
            &mut host,
            &mut tr,
            &GcodeParams::parse_line("MOTOR_TELEMETRY MOTOR=x"),
        )
        .unwrap();
        let tel_line = host.infos.last().expect("MOTOR_TELEMETRY output");
        assert!(tel_line.contains("Vbus=24.62V"), "tel_line={tel_line}");
        assert!(tel_line.contains("Vreq="), "tel_line={tel_line}");
        assert!(tel_line.contains("zazen=on"), "tel_line={tel_line}");
        let st = bus.get_status();
        let x_util = st["telemetry"]["x"]["voltage_margin"]["utilization"]
            .as_f64()
            .expect("voltage_margin.utilization");
        assert!((0.05..=0.35).contains(&x_util), "x_util={x_util}");
        assert_eq!(st["telemetry"]["x"]["zazen_active"], json!(true));

        // 4. `upsert_runtime_param_override`: updates configured override so `restore_x_kp_if_needed`
        //    preserves the autotuned `Kp=300` instead of reverting to stock `100`!
        bus.upsert_runtime_param_override("x", 0x46, 300.0);
        let ov = bus
            .cfg
            .param_overrides
            .get("x")
            .and_then(|v| v.iter().find(|s| s.pid == 0x46))
            .expect("x 0x46 override");
        assert_eq!(ov.target, 300.0);
        assert_eq!(ov.name, "controller_pos_loop_pid_param_kp");
        assert!(!bus.restore_x_kp_if_needed(&mut tr).unwrap());
    }

    #[test]
    fn test_foc_trace_arm_and_read_chunked_dma_safe_over_rs485_and_nozzle_bridge() {
        let mut host = MockHost::new();
        let mut tr = MockTransport::new();
        let mut bus = K2MotorBus::new(K2MotorBusConfig::default());
        assert!(bus.wake_motors(&mut host, &mut tr).unwrap());

        // Arm both RS485 motor X (`0x81`) and `nozzle_mcu` extruder motor E (`0x85`) with DECIM=2
        host.infos.clear();
        bus.cmd_foc_trace_arm(
            &mut host,
            &mut tr,
            &GcodeParams::parse_line("FOC_TRACE_ARM MOTOR=xe DECIM=2 TRIGGER=1"),
        )
        .unwrap();
        let arm_line = host.infos.last().expect("FOC_TRACE_ARM output");
        assert!(
            arm_line.contains("motors=X,E") && arm_line.contains("decim=2"),
            "arm_line={arm_line}"
        );

        // Populate 15 synthetic 8-byte trace samples (3 chunks: 6 + 6 + 3) on X and E
        let pack_sample = |err_0p01_mrad: i16, iq_ma: i16, z3_0p1: i16, v_u8: u8, flags: u8| {
            let mut b = [0u8; 8];
            b[0..2].copy_from_slice(&err_0p01_mrad.to_le_bytes());
            b[2..4].copy_from_slice(&iq_ma.to_le_bytes());
            b[4..6].copy_from_slice(&z3_0p1.to_le_bytes());
            b[6] = v_u8;
            b[7] = flags;
            b
        };
        for &addr in &[0x81u8, 0x85u8] {
            let m = tr.motors.get_mut(&addr).unwrap();
            for i in 0..15i16 {
                // `50` * `0.01 mrad` = `0.50 mrad` (`3.183 um` at `40 mm/rev`), `iq = 1.250 A`, `fwc` on last 3 samples
                let flags = if i >= 12 { 1 << 1 } else { 0 };
                m.trace_samples
                    .push(pack_sample(50, 1250, -320, 204, flags));
            }
            m.trace_armed = false;
        }

        // Reject path traversal on `OUT=`
        assert!(bus
            .cmd_foc_trace_read(
                &mut host,
                &mut tr,
                &GcodeParams::parse_line("FOC_TRACE_READ MOTOR=x OUT=../evil.json"),
            )
            .is_err());

        let out_name = format!("k2foc_trace_test_{}.json", std::process::id());
        let out_path = std::path::Path::new("/tmp").join(&out_name);
        let _ = std::fs::remove_file(&out_path);

        host.infos.clear();
        bus.cmd_foc_trace_read(
            &mut host,
            &mut tr,
            &GcodeParams::parse_line(&format!("FOC_TRACE_READ MOTOR=xe SAMPLES=15 OUT={out_name}")),
        )
        .unwrap();
        let read_line = host.infos.last().expect("FOC_TRACE_READ output");
        assert!(read_line.contains("X: captured=15/15"), "read_line={read_line}");
        assert!(read_line.contains("E: captured=15/15"), "read_line={read_line}");
        assert!(read_line.contains("peak_iq=1.250A"), "read_line={read_line}");
        assert!(read_line.contains("fwc=3"), "read_line={read_line}");

        let st = bus.get_status();
        assert_eq!(st["trace_summary"]["x"]["captured"], json!(15));
        assert_eq!(st["trace_summary"]["e"]["fwc_samples"], json!(3));

        let saved_json: Value =
            serde_json::from_str(&std::fs::read_to_string(&out_path).unwrap()).unwrap();
        assert_eq!(saved_json.as_array().unwrap().len(), 2);
        assert_eq!(saved_json[0]["samples"].as_array().unwrap().len(), 15);
        let _ = std::fs::remove_file(&out_path);

        // `MOTOR_ERR_DETAIL` (`0x13`) across k2foc-fw 24 B payload, short stock reply, & fault append
        let mut p13_x = Vec::new();
        p13_x.extend_from_slice(&(1u32 << 12).to_le_bytes()); // shunt mismatch
        p13_x.extend_from_slice(&0.5_f32.to_le_bytes());
        p13_x.extend_from_slice(&0x024Bu16.to_le_bytes());
        p13_x.extend_from_slice(&0x1111u16.to_le_bytes());
        p13_x.extend_from_slice(&0x1111u16.to_le_bytes());
        p13_x.extend_from_slice(&2048u16.to_le_bytes());
        p13_x.extend_from_slice(&2048u16.to_le_bytes());
        p13_x.extend_from_slice(&1950u16.to_le_bytes());
        p13_x.extend_from_slice(&24520u16.to_le_bytes());
        p13_x.push(3); // faulted
        p13_x.push(1); // boot_confirmed
        {
            let mx = tr.motors.get_mut(&0x81).unwrap();
            mx.err_detail_payload = Some(p13_x);
            mx.protection = [0x02, 0x00, 0x10, 0x00, 0x00]; // bit 12
        }
        tr.motors.get_mut(&0x82).unwrap().err_detail_payload = Some(vec![0x01, 0x02]);

        host.infos.clear();
        bus.cmd_motor_err_detail(&mut host, &mut tr, &GcodeParams::parse_line("MOTOR_ERR_DETAIL"))
            .unwrap();
        let det_out = host.infos.last().expect("MOTOR_ERR_DETAIL output");
        assert!(det_out.contains("X: status=0x02 err=0x00001000"), "{det_out}");
        assert!(det_out.contains("probe=faulted r_loop=1.950ohm vbus=24.52V"), "{det_out}");
        assert!(det_out.contains("Y: status=0x00 raw_len=2 (non-k2foc/stock reply: 0102)"), "{det_out}");
        assert!(det_out.contains("Z: no valid reply"), "{det_out}");

        host.infos.clear();
        bus.cmd_motor_fault_check(&mut host, &mut tr).unwrap();
        let fault_out = host.infos.last().expect("MOTOR_FAULTS output");
        assert!(fault_out.contains("detail[probe=faulted r_loop=1.950ohm vbus=24.52V cal_key=0x024b csum=0x1111/0x1111 boot=true]"), "{fault_out}");
    }

    #[test]
    fn test_slot_calibration_invalidation_on_change_command_and_cfs_events() {
        let dir = TempTestDir::new("cal_inv");
        let cr_dir = dir.path.join("creality");
        fs::create_dir_all(&cr_dir).unwrap();
        fs::write(
            cr_dir.join("material_database.json"),
            json!({
                "result": {
                    "list": [
                        {
                            "base": {
                                "id": "00001",
                                "name": "Generic PLA",
                                "brand": "Generic",
                                "meterialType": "PLA"
                            },
                            "kvParam": {
                                "nozzle_temperature": "220",
                                "hot_plate_temp": "60",
                                "filament_flow_ratio": "0.98",
                                "pressure_advance": "0.04"
                            }
                        },
                        {
                            "base": {
                                "id": "00003",
                                "name": "Generic PETG",
                                "brand": "Generic",
                                "meterialType": "PETG"
                            },
                            "kvParam": {
                                "nozzle_temperature": "250",
                                "hot_plate_temp": "70",
                                "filament_flow_ratio": "0.95",
                                "pressure_advance": "0.1"
                            }
                        }
                    ]
                }
            })
            .to_string(),
        )
        .unwrap();

        let mut cfs_cfg = K2CfsConfig::default();
        cfs_cfg.stats_path = dir.path.join("cfs_stats.json");
        let mut plr_cfg = HarkPlrConfig::default();
        plr_cfg.state_path = dir.path.join("plr.json");
        let mut suite = K2CfsHarkSuite {
            motor_bus: K2MotorBus::new(K2MotorBusConfig::default()),
            cfs_slots: HarkCfsSlots::open(dir.path.join("slots.json"), cr_dir),
            pid_profiles: HarkPidProfiles::open(dir.path.join("pids.json"), BTreeMap::new()),
            cfs: K2Cfs::new(cfs_cfg),
            chamber: HarkChamber::new(HarkChamberConfig::default()),
            plr: HarkPlr::open(plr_cfg),
            safety: HarkSafety::new(HarkSafetyConfig::default()),
            fan_feedback: FanFeedback::new(1).unwrap(),
            fans: HarkFans::open(dir.path.join("fans.json")),
            bed_power: HarkBedPower::open(dir.path.join("bed.json"), "auto"),
            maintenance: HarkMaintenance::open(dir.path.join("maint.json")),
            flow_cal: HarkFlowCal::default(),
            calib: HarkCalib::new(),
            mesh_check: HarkMeshCheck::new(),
            cfs_status_revision: 0,
            last_safety_poll_time: None,
            pending_optical_cache_clears: Vec::new(),
        };
        let mut host = MockHost::default();
        let mut tr = MockTransport::new();

        // 1. Seed Slot E as calibrated PLA, then change color without FILAMENT= -> must clear cal.
        suite
            .dispatch_gcode(
                &mut host,
                &mut tr,
                "CFS_SLOT_SET SLOT=E FILAMENT=\"Generic PLA\" COLOR=FFFFFF PA=0.0385 FLOW=0.9107 PA_EXP=0.55 PA_VC=2.0 FLOW_DROOP=0.00008 PA_SCALE=1.25 MAX_FLOW=21.0 CAL_TS=1797737885 CAL_TEMP=220 CAL_NOZZLE=0.8",
                None,
                &[],
                10.0,
            )
            .unwrap();
        assert!(suite.take_pending_optical_cache_clears().is_empty());
        assert_eq!(suite.cfs_slots.slots["E"].smart_prime_ts, 1797737885.0);

        suite
            .dispatch_gcode(
                &mut host,
                &mut tr,
                "CFS_SLOT_SET SLOT=E COLOR=000000",
                None,
                &[],
                10.0,
            )
            .unwrap();
        assert_eq!(suite.cfs_slots.slots["E"].smart_prime_ts, 0.0);
        assert_eq!(suite.cfs_slots.slots["E"].pa_exponent, 0.0);
        assert_eq!(suite.take_pending_optical_cache_clears(), vec!["E".to_string()]);

        // 2. Switch Slot E to Generic PETG + calibrate, then CFS_SLOT_INVALIDATE_CAL RESET_PRIORS=1
        //    must clear learned PA/droop/cal_ts while restoring Generic PETG base flow_ratio (0.95).
        suite
            .dispatch_gcode(
                &mut host,
                &mut tr,
                "CFS_SLOT_SET SLOT=E FILAMENT=\"Generic PETG\" COLOR=FFFFFF PA=0.055 FLOW=0.93 PA_EXP=0.62 FLOW_DROOP=0.00005 PA_SCALE=1.18 CAL_TS=1797739999 CAL_TEMP=250 CAL_NOZZLE=0.8",
                None,
                &[],
                10.0,
            )
            .unwrap();
        suite
            .dispatch_gcode(
                &mut host,
                &mut tr,
                "CFS_SLOT_INVALIDATE_CAL SLOT=E RESET_PRIORS=1 REASON=unload",
                None,
                &[],
                10.0,
            )
            .unwrap();
        let rec_e = &suite.cfs_slots.slots["E"];
        assert_eq!(rec_e.material_type, "PETG");
        assert_eq!(rec_e.smart_prime_ts, 0.0);
        assert_eq!(rec_e.pressure_advance, 0.0);
        assert_eq!(rec_e.pa_exponent, 0.0);
        assert_eq!(rec_e.flow_droop, 0.0);
        assert!((rec_e.flow_ratio - 0.95).abs() < 1e-6);
        assert_eq!(suite.take_pending_optical_cache_clears(), vec!["E".to_string()]);

        // 3. CFS 0x30 SLOT_EVENT (A removed, B inserted) during suite.tick() invalidates A and B
        //    while leaving untouched Slot C's calibration intact.
        for s in ["A", "B", "C"] {
            suite
                .dispatch_gcode(
                    &mut host,
                    &mut tr,
                    &format!("CFS_SLOT_SET SLOT={s} FILAMENT=\"Generic PLA\" COLOR=FFFFFF PA=0.04 FLOW=0.96 CAL_TS=1797739999 CAL_TEMP=220 CAL_NOZZLE=0.4"),
                    None,
                    &[],
                    10.0,
                )
                .unwrap();
        }
        suite.cfs.fitted = true;
        suite.cfs.last_actuation_time = 0.0;
        suite.cfs.last_env_poll_time = None;
        host.now = 100.0;
        tr.cfs_measuring_queue
            .push_back(vec![CFS_STATUS_SLOT_EVENT, 0x0A, 2, 1, 0, 0]);
        tr.cfs_measuring_queue
            .push_back(vec![0x00, 0x0A, 25, 40, 0, 0, 0, 0]);
        let _ = suite.tick(100.0, &mut host, &mut tr);
        assert_eq!(suite.cfs_slots.slots["A"].smart_prime_ts, 0.0);
        assert_eq!(suite.cfs_slots.slots["B"].smart_prime_ts, 0.0);
        assert_eq!(suite.cfs_slots.slots["C"].smart_prime_ts, 1797739999.0);
        let cleared = suite.take_pending_optical_cache_clears();
        assert!(cleared.contains(&"A".to_string()));
        assert!(cleared.contains(&"B".to_string()));
        assert!(!cleared.contains(&"C".to_string()));
    }

    #[test]
    fn test_print_material_mismatch_prompt_and_override() {
        let dir = TempTestDir::new("mm_prompt");
        let cr_dir = dir.path.join("creality");
        fs::create_dir_all(&cr_dir).unwrap();
        fs::write(
            cr_dir.join("material_database.json"),
            json!({
                "result": {
                    "list": [
                        {
                            "base": { "id": "00001", "name": "Generic PLA", "brand": "Generic", "meterialType": "PLA" },
                            "kvParam": { "nozzle_temperature": "220", "hot_plate_temp": "50", "filament_flow_ratio": "0.98", "pressure_advance": "0.04" }
                        },
                        {
                            "base": { "id": "00003", "name": "Generic PETG", "brand": "Generic", "meterialType": "PETG" },
                            "kvParam": { "nozzle_temperature": "250", "hot_plate_temp": "70", "filament_flow_ratio": "0.95", "pressure_advance": "0.1" }
                        }
                    ]
                }
            })
            .to_string(),
        )
        .unwrap();

        let mut cfs_cfg = K2CfsConfig::default();
        cfs_cfg.stats_path = dir.path.join("cfs_stats.json");
        let mut plr_cfg = HarkPlrConfig::default();
        plr_cfg.state_path = dir.path.join("plr.json");
        let mut suite = K2CfsHarkSuite {
            motor_bus: K2MotorBus::new(K2MotorBusConfig::default()),
            cfs_slots: HarkCfsSlots::open(dir.path.join("slots.json"), cr_dir),
            pid_profiles: HarkPidProfiles::open(dir.path.join("pids.json"), BTreeMap::new()),
            cfs: K2Cfs::new(cfs_cfg),
            chamber: HarkChamber::new(HarkChamberConfig::default()),
            plr: HarkPlr::open(plr_cfg),
            safety: HarkSafety::new(HarkSafetyConfig::default()),
            fan_feedback: FanFeedback::new(1).unwrap(),
            fans: HarkFans::open(dir.path.join("fans.json")),
            bed_power: HarkBedPower::open(dir.path.join("bed.json"), "auto"),
            maintenance: HarkMaintenance::open(dir.path.join("maint.json")),
            flow_cal: HarkFlowCal::default(),
            calib: HarkCalib::new(),
            mesh_check: HarkMeshCheck::new(),
            cfs_status_revision: 0,
            last_safety_poll_time: None,
            pending_optical_cache_clears: Vec::new(),
        };
        let mut host = MockHost::default();
        let mut tr = MockTransport::new();

        suite
            .dispatch_gcode(
                &mut host,
                &mut tr,
                "CFS_SLOT_SET SLOT=E FILAMENT=\"Generic PETG\" COLOR=FFFFFF CAL_TS=1797739999",
                None,
                &[],
                10.0,
            )
            .unwrap();
        let _ = suite.take_pending_optical_cache_clears();
        host.raws.clear();
        host.gcodes.clear();

        // 1. PRINT_MATERIAL_MISMATCH_PROMPT emits Mainsail action:prompt dialog with 3 options
        suite
            .dispatch_gcode(
                &mut host,
                &mut tr,
                "PRINT_MATERIAL_MISMATCH_PROMPT FILENAME=\"cableguide_PLA.gcode\" SLOT=E FILE_MATERIAL=PLA SLOT_MATERIAL=PETG SLOT_NAME=\"Generic PETG\" EXTR_TEMP=220 BED_TEMP=50",
                None,
                &[],
                10.0,
            )
            .unwrap();
        assert!(host
            .raws
            .iter()
            .any(|l| l.contains("action:prompt_begin Material Mismatch Warning")));
        assert!(host.raws.iter().any(|l| {
            l.contains("Set Slot E -> PLA & Print|PRINT_START_OVERRIDE FILENAME=\"cableguide_PLA.gcode\" SET_SLOT=E SET_MATERIAL=\"PLA\"|primary")
        }));
        assert!(host.raws.iter().any(|l| {
            l.contains("Print Anyway|PRINT_START_OVERRIDE FILENAME=\"cableguide_PLA.gcode\"|warning")
        }));
        assert!(host
            .raws
            .iter()
            .any(|l| l.contains("action:prompt_footer_button Cancel|CFS_SLOTS_CLOSE|secondary")));
        assert!(host.raws.iter().any(|l| l.contains("action:prompt_show")));

        // 2. PRINT_START_OVERRIDE with SET_SLOT + SET_MATERIAL updates Slot E, clears cal cache,
        //    dismisses prompt, and starts SDCARD_PRINT_FILE.
        host.raws.clear();
        host.gcodes.clear();
        suite
            .dispatch_gcode(
                &mut host,
                &mut tr,
                "PRINT_START_OVERRIDE FILENAME=\"cableguide_PLA.gcode\" SET_SLOT=E SET_MATERIAL=\"PLA\"",
                None,
                &[],
                10.0,
            )
            .unwrap();
        assert!(host.raws.iter().any(|l| l.contains("action:prompt_end")));
        let rec_e = &suite.cfs_slots.slots["E"];
        assert_eq!(rec_e.material_type, "PLA");
        assert_eq!(rec_e.name, "Generic PLA");
        assert_eq!(rec_e.smart_prime_ts, 0.0);
        assert_eq!(rec_e.pressure_advance, 0.0);
        assert_eq!(suite.take_pending_optical_cache_clears(), vec!["E".to_string()]);
        assert!(host
            .gcodes
            .iter()
            .any(|g| g == "SDCARD_PRINT_FILE FILENAME=\"cableguide_PLA.gcode\""));
    }

    #[test]
    fn test_plr_async_writer_session_mesh_cache_and_cfs_revision() {
        use std::sync::atomic::AtomicUsize;

        struct MeshCountingHost {
            inner: MockHost,
            mesh_calls: AtomicUsize,
            mesh: Option<Value>,
        }

        impl HostAdapter for MeshCountingHost {
            fn monotonic(&self) -> f64 {
                self.inner.monotonic()
            }
            fn wall_time(&self) -> f64 {
                self.inner.wall_time()
            }
            fn pause(&mut self, seconds: f64) {
                self.inner.pause(seconds);
            }
            fn respond_info(&mut self, msg: &str) {
                self.inner.respond_info(msg);
            }
            fn respond_raw(&mut self, msg: &str) {
                self.inner.respond_raw(msg);
            }
            fn run_gcode(&mut self, script: &str) -> Result<(), String> {
                self.inner.run_gcode(script)
            }
            fn set_toolhead_z_position(&mut self, new_z: f64) {
                self.inner.set_toolhead_z_position(new_z);
            }
            fn print_state(&self) -> PrintStateSnapshot {
                self.inner.print_state()
            }
            fn toolhead_state(&self) -> ToolheadSnapshot {
                self.inner.toolhead_state()
            }
            fn fan_state(&self, name: &str) -> Option<FanReading> {
                self.inner.fan_state(name)
            }
            fn set_chamber_heater(&mut self, target: f64, max_power: f64) {
                self.inner.set_chamber_heater(target, max_power);
            }
            fn bed_mesh_state(&self) -> Option<Value> {
                self.mesh_calls.fetch_add(1, Ordering::Relaxed);
                self.mesh.clone()
            }
            fn z_frame_state(&self) -> (Option<PlrZFrame>, f64, Option<Vec<f64>>) {
                self.inner.z_frame_state()
            }
        }

        let dir = TempTestDir::new("plr_async_rt");
        let gcodes_dir = dir.path.join("gcodes");
        fs::create_dir_all(&gcodes_dir).unwrap();
        let gcode_file = gcodes_dir.join("async_part.gcode");
        fs::write(&gcode_file, b"G28\nG1 X10 Y10 Z1.0 E1.0\nG1 X20 Y20 Z2.0 E2.0\n").unwrap();

        let mut plr_cfg = HarkPlrConfig::default();
        plr_cfg.state_path = dir.path.join("hark_plr.json");
        plr_cfg.candidate_interval = 0.25;
        plr_cfg.checkpoint_interval = 0.25;
        plr_cfg.mature_margin = 0.0;

        let mut cfs_cfg = K2CfsConfig::default();
        cfs_cfg.stats_path = dir.path.join("cfs_stats.json");
        cfs_cfg.env_poll_interval = 60.0;
        let mut cfs = K2Cfs::new(cfs_cfg);
        cfs.set_fitted(true);

        let mut suite = K2CfsHarkSuite {
            motor_bus: K2MotorBus::new(K2MotorBusConfig::default()),
            cfs_slots: HarkCfsSlots::open(dir.path.join("slots.json"), dir.path.join("cr")),
            pid_profiles: HarkPidProfiles::open(dir.path.join("pids.json"), BTreeMap::new()),
            cfs,
            chamber: HarkChamber::new(HarkChamberConfig::default()),
            plr: HarkPlr::open_with_async_writer(plr_cfg.clone(), true),
            safety: HarkSafety::new(HarkSafetyConfig::default()),
            fan_feedback: FanFeedback::new(1).unwrap(),
            fans: HarkFans::open(dir.path.join("fans.json")),
            bed_power: HarkBedPower::open(dir.path.join("bed.json"), "auto"),
            maintenance: HarkMaintenance::open(dir.path.join("maint.json")),
            flow_cal: HarkFlowCal::default(),
            calib: HarkCalib::new(),
            mesh_check: HarkMeshCheck::new(),
            cfs_status_revision: 0,
            last_safety_poll_time: None,
            pending_optical_cache_clears: Vec::new(),
        };
        let mut tr = MockTransport::new();
        let mut host = MeshCountingHost {
            inner: MockHost::new(),
            mesh_calls: AtomicUsize::new(0),
            mesh: Some(json!({"name": "default", "params": {}, "matrix": [[0.0]]})),
        };
        host.inner.ps.sdcard_root = gcodes_dir;
        host.inner.ps.sdcard_file_path = Some(gcode_file);
        host.inner.ps.sdcard_is_active = true;
        host.inner.ps.state = "printing".into();
        host.inner.ps.next_file_position = 24;
        host.inner.th.gcode_position = [10.0, 10.0, 1.0, 1.0];
        host.inner.th.estimated_print_time = 100.0;
        suite.cfs.last_env_poll_time = Some(0.0);

        // First printing tick fetches bed mesh once and records initial session metadata.
        suite.tick(0.5, &mut host, &mut tr);
        assert_eq!(host.mesh_calls.load(Ordering::Relaxed), 1);

        // Write two checkpoints via async worker without calling bed_mesh_state() again.
        suite.on_sdcard_line(&host, "G1 X10 Y10 Z1.0 E1.0");
        let rev_after_start = suite.cfs_status_revision;
        host.pause(0.5);
        suite.tick(1.0, &mut host, &mut tr);
        host.pause(0.5);
        suite.on_sdcard_line(&host, "G1 X20 Y20 Z2.0 E2.0");
        host.pause(0.5);
        suite.tick(2.0, &mut host, &mut tr);
        assert_eq!(
            host.mesh_calls.load(Ordering::Relaxed),
            1,
            "steady-state printing ticks must not re-query bed_mesh_state()"
        );
        assert_eq!(
            suite.cfs_status_revision, rev_after_start,
            "unchanged CFS/slot state must not bump cfs_status_revision"
        );
        suite.plr.flush_pending_writes();
        assert!(plr_cfg.state_path.exists());
        let saved_val: Value =
            serde_json::from_slice(&fs::read(&plr_cfg.state_path).unwrap()).unwrap();
        assert_eq!(saved_val["file"]["path"], json!("async_part.gcode"));
        assert_eq!(saved_val["mesh"]["name"], json!("default"));

        // Invalidating session mesh triggers exactly one refresh on the next tick.
        suite.plr.invalidate_session_mesh();
        host.pause(0.5);
        suite.tick(2.5, &mut host, &mut tr);
        assert_eq!(host.mesh_calls.load(Ordering::Relaxed), 2);

        // Explicit CFS slot edit bumps cfs_status_revision.
        suite
            .dispatch_gcode(
                &mut host,
                &mut tr,
                "CFS_SLOT_SET SLOT=A NAME=\"PLA Test\" TYPE=PLA COLOR=112233",
                None,
                &[],
                10.0,
            )
            .unwrap();
        assert!(suite.cfs_status_revision > rev_after_start);

        // Clean completion asynchronously deletes both journal and `.tmp` file.
        let tmp_path = plr_tmp_path(&plr_cfg.state_path);
        fs::write(&tmp_path, b"stale").unwrap();
        host.inner.ps.state = "complete".into();
        suite.tick(3.0, &mut host, &mut tr);
        suite.plr.flush_pending_writes();
        assert!(!plr_cfg.state_path.exists());
        assert!(!tmp_path.exists());
    }

    #[test]
    fn test_hark_chamber_heating_gain_watchdog() {
        let cfg_src = crate::config::KlipperConfig::parse_str(
            "[hark_chamber]\nenable: True\nheating_gain_time: 120\nheating_gain: 1.5\n",
            None,
        )
        .unwrap();
        let cfg = HarkChamberConfig::from_klipper_config(&cfg_src).unwrap();
        assert_eq!(cfg.heating_gain_time, 120.0);
        assert_eq!(cfg.heating_gain, 1.5);

        let bad_src = crate::config::KlipperConfig::parse_str(
            "[hark_chamber]\nheating_gain: 0.0\n",
            None,
        )
        .unwrap();
        assert!(HarkChamberConfig::from_klipper_config(&bad_src).is_err());

        let mut host = MockHost::new();
        host.th.bed_target = 0.0;
        host.th.chamber_temp = 25.0;
        host.th.chamber_power = 1.0;
        host.th.chamber_full_power = 1.0;
        host.fans.insert(
            "heater_fan ptc_fan".into(),
            FanReading {
                speed: 1.0,
                rpm: Some(4200.0),
            },
        );

        let mut ch = HarkChamber::new(cfg);
        ch.cmd_chamber_heat(
            &mut host,
            &GcodeParams::parse_line("CHAMBER_HEAT TARGET=55"),
        )
        .unwrap();

        // Held for bed resets gain watchdog.
        host.th.bed_target = 100.0;
        host.th.bed_temp = 60.0;
        ch.supervise(&mut host);
        host.pause(200.0);
        ch.supervise(&mut host);
        assert!(ch.fault.is_none());

        // Bed ready + steady gain resets window without tripping.
        host.th.bed_temp = 100.0;
        ch.supervise(&mut host);
        host.pause(100.0);
        host.th.chamber_temp = 26.6;
        ch.supervise(&mut host);
        host.pause(100.0);
        assert!(ch.fault.is_none());

        // Stuck-cold thermistor at 26.6 C for >= 120 s trips watchdog.
        host.pause(25.0);
        ch.supervise(&mut host);
        assert_eq!(ch.applied, 0.0);
        let fault = ch.fault.as_deref().unwrap_or("");
        assert!(fault.contains("failed to gain 1.5C"), "unexpected fault: {fault}");

        // Already at target does not trip.
        let mut ch2 = HarkChamber::new(HarkChamberConfig {
            enable: true,
            heating_gain_time: 10.0,
            heating_gain: 1.0,
            ..Default::default()
        });
        ch2.cmd_chamber_heat(
            &mut host,
            &GcodeParams::parse_line("CHAMBER_HEAT TARGET=55"),
        )
        .unwrap();
        host.th.chamber_temp = 54.5;
        ch2.supervise(&mut host);
        host.pause(30.0);
        ch2.supervise(&mut host);
        assert!(ch2.fault.is_none());

        // Disabled (`heating_gain_time = 0.0`) never trips.
        let mut ch3 = HarkChamber::new(HarkChamberConfig {
            enable: true,
            heating_gain_time: 0.0,
            heating_gain: 1.0,
            ..Default::default()
        });
        host.th.chamber_temp = 25.0;
        ch3.cmd_chamber_heat(
            &mut host,
            &GcodeParams::parse_line("CHAMBER_HEAT TARGET=55"),
        )
        .unwrap();
        ch3.supervise(&mut host);
        host.pause(1000.0);
        ch3.supervise(&mut host);
        assert!(ch3.fault.is_none());
    }

    #[test]
    fn test_wait_e_calibration_reply_rejects_unsafe_tx() {
        struct CountingEBridgeTransport {
            calls: usize,
        }

        impl MotorBusTransport for CountingEBridgeTransport {
            fn rs485_xfer(
                &mut self,
                _addr: u8,
                _payload: &[u8],
                _read_len: usize,
                _timeout_ms: u64,
                _mode: CheckMode,
                _retry: Option<bool>,
            ) -> Result<BusXferOutcome, String> {
                Ok(BusXferOutcome::default())
            }
            fn has_e_bridge(&self) -> bool {
                true
            }
            fn e_transparent_send(&mut self, _write: &[u8], _timeout_ms: u32) -> Result<Vec<u8>, String> {
                self.calls += 1;
                Ok(Vec::new())
            }
        }

        let mut host = MockHost::new();
        let mut bus = K2MotorBus::new(K2MotorBusConfig::default());
        let mut tr = CountingEBridgeTransport { calls: 0 };

        // Forbidden opcode 0x07 (flash parameter access)
        let err_07 = bus
            .wait_e_calibration_reply(&mut host, &mut tr, &[0x00, 0x07, 0x01, 0x00], 0x07, 0.1, false)
            .unwrap_err();
        assert!(err_07.contains("0x07"), "unexpected error: {err_07}");
        assert_eq!(tr.calls, 0);

        // Forbidden RAM write param 0x5E (FAL enable)
        let err_5e = bus
            .wait_e_calibration_reply(
                &mut host,
                &mut tr,
                &[0x00, FUNC_SYS_PARAM, SYS_PARAM_WRITE, 0x5E, 0x01],
                FUNC_SYS_PARAM,
                0.1,
                false,
            )
            .unwrap_err();
        assert!(err_5e.contains("0x5e"), "unexpected error: {err_5e}");
        assert_eq!(tr.calls, 0);
    }

    #[test]
    fn busd_monitor_idle_standby_throttles_fault_and_stretches_temp() {
        let mut cfg = K2MotorBusConfig::default();
        cfg.temp_poll_interval_s = 15.0;
        let mut bus = K2MotorBus::new(cfg);
        bus.motors_ready = true;
        let mut tr = MockTransport::new();

        assert!(bus.update_busd_monitor(&mut tr, Some(3000), Some(1), Some(0), Some(&[])));
        let active_cfg = tr.monitor_configs.last().unwrap().clone();
        assert_eq!(active_cfg["fault_interval_ms"], 3000);
        assert_eq!(active_cfg["temp_interval_ms"], 15000);

        // Entering idle standby pauses 3 s fault polling and stretches temp polling to 60 s.
        assert!(bus.set_busd_monitor_idle(&mut tr, true));
        assert!(!bus.set_busd_monitor_idle(&mut tr, true));
        let idle_cfg = tr.monitor_configs.last().unwrap().clone();
        assert_eq!(idle_cfg["fault_interval_ms"], 0);
        assert_eq!(idle_cfg["temp_interval_ms"], 60000);

        // Waking immediately restores full configured polling.
        assert!(bus.set_busd_monitor_idle(&mut tr, false));
        let wake_cfg = tr.monitor_configs.last().unwrap().clone();
        assert_eq!(wake_cfg["fault_interval_ms"], 3000);
        assert_eq!(wake_cfg["temp_interval_ms"], 15000);
    }

    #[test]
    fn auto_rs485_baud_scales_with_active_idle_and_guards_cfs() {
        let mut cfg = K2MotorBusConfig::default();
        cfg.active_baud = 1_250_000;
        cfg.idle_baud = 230_400;
        let mut bus = K2MotorBus::new(cfg);
        bus.motors_ready = true;
        let mut host = MockHost::default();
        let mut tr = MockTransport::new();
        bus.extruder_addr = 0x85;

        // With CFS present and stock mot* 022, BOTH /dev/ttyS5 and USART3 stay safely at 230,400 bps.
        bus.cfs_detected = Some(true);
        tr.motors.get_mut(&0x85).unwrap().fw_version = "mot0_022_C30".to_string();
        bus.auto_promote_bus_baud(Some(&mut host), &mut tr);
        assert_eq!(bus.active_baud, 230_400);
        assert_eq!(bus.e_active_baud, 230_400, "stock mot* 022 must NOT promote above 230.4k");
        assert!(tr.baud_history.is_empty());

        // Without CFS and with open-source k2foc_03_022 on E, auto-promotion switches BOTH
        // /dev/ttyS5 and nozzle_mcu <-> 022 USART3 to 1,250,000 bps and exposes e_fw_version!
        bus.cfs_detected = Some(false);
        tr.cfs_present = false;
        tr.motors.get_mut(&0x85).unwrap().fw_version = "k2foc_03_022".to_string();
        bus.e_fw_version = None;
        bus.auto_promote_bus_baud(Some(&mut host), &mut tr);
        assert_eq!(bus.active_baud, 1_250_000);
        assert_eq!(bus.e_active_baud, 1_250_000);
        assert_eq!(bus.e_fw_version.as_deref(), Some("k2foc_03_022"));
        assert!(bus.fast_open_source_bus);
        assert_eq!(bus.get_status()["bus_baud"], 1_250_000);
        assert_eq!(bus.get_status()["e_bus_baud"], 1_250_000);
        assert_eq!(bus.get_status()["e_fw_version"], "k2foc_03_022");

        // Entering deep idle standby demotes BOTH buses back to 230,400 bps for 6 MHz HSE FOC cooling.
        assert!(bus.set_busd_monitor_idle(&mut tr, true));
        assert_eq!(bus.active_baud, 230_400);
        assert_eq!(bus.e_active_baud, 230_400);
        assert_eq!(tr.bus_baud, 230_400);
        assert_eq!(tr.motors[&0x85].baud, 230_400);

        // Waking from idle immediately re-promotes BOTH buses back to 1,250,000 bps!
        assert!(bus.set_busd_monitor_idle(&mut tr, false));
        assert_eq!(bus.active_baud, 1_250_000);
        assert_eq!(bus.e_active_baud, 1_250_000);
        assert_eq!(tr.motors[&0x85].baud, 1_250_000);
        assert_eq!(tr.baud_history, vec![1_250_000, 230_400, 1_250_000]);

        // Manual MOTOR_BUS_BAUD G-code switches to 625,000 bps and updates active target.
        let gcmd = GcodeParams::parse_line("MOTOR_BUS_BAUD BAUD=625000");
        bus.cmd_motor_bus_baud(&mut host, &mut tr, &gcmd).unwrap();
        assert_eq!(bus.active_baud, 625_000);
        assert_eq!(bus.cfg.active_baud, 625_000);
        assert_eq!(bus.e_active_baud, 625_000);

        // Simulate > 10 s silence deadman on `nozzle_mcu <-> 022`: status honestly reports
        // `230,400 bps` and a subsequent promotion re-engages `1,250,000 bps` cleanly!
        bus.e_last_activity = Some(std::time::Instant::now() - std::time::Duration::from_secs(11));
        assert_eq!(bus.effective_e_baud(), 230_400);
        assert_eq!(bus.get_status()["e_bus_baud"], 230_400);
        tr.motors.get_mut(&0x85).unwrap().baud = 230_400;
        assert_eq!(bus.set_e_bus_baud(&mut tr, 1_250_000).unwrap(), 1_250_000);
        assert_eq!(bus.effective_e_baud(), 1_250_000);
        assert_eq!(tr.motors[&0x85].baud, 1_250_000);
    }
}
