#![deny(warnings)]
//! G-code parser, command registry, Jinja2 `[gcode_macro]` runtime, and core host objects.
//!
//! Implements:
//! - Traditional (`G0/G1/G28/M104/M106.1/...` + `N<line>` / `*<csum>`) and extended
//!   (`MACRO KEY=VAL QUOTED="a; b"`) G-code line parsing with quote-aware `;` comment stripping.
//! - Command & mux-command registry with help strings and `rename_existing` chaining.
//! - Built-in Klipper host objects & commands:
//!   * `[gcode_macro <name>]` (`variable_*` state, `SET_GCODE_VARIABLE`, recursion guard)
//!   * `[delayed_gcode <name>]` (`initial_duration`, `UPDATE_DELAYED_GCODE`)
//!   * `[respond]` (`M118`, `RESPOND` with `// `, `!! `, `echo: ` prefixes)
//!   * `[pause_resume]` (`PAUSE`, `RESUME`, `CLEAR_PAUSE`, `CANCEL_PRINT`)
//!   * `[display_status]` (`M73`, `M117`, `SET_DISPLAY_TEXT`)
//!   * `[idle_timeout]` (`SET_IDLE_TIMEOUT`)
//!   * `[print_stats]` (`SET_PRINT_STATS_INFO`, lifecycle tracking)
//!   * `[virtual_sdcard]` (streaming chunked reader with `POSIX_FADV_DONTNEED`,
//!     `M20`/`M21`/`M23`/`M24`/`M25`/`M26`/`M27`, `SDCARD_PRINT_FILE`, `SDCARD_RESET_FILE`).

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;
use std::fs::{self, File};
use std::io::{BufRead, BufReader, Seek, SeekFrom};
use std::os::unix::fs::FileTypeExt;
use std::os::unix::io::AsRawFd;
use std::path::{Component, Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use k2busd::arc_swap::ArcSwap;
use k2busd::bus::BusController;
use k2busd::serial::LazySerial;
use rustc_hash::FxHashMap;
use serde_json::{json, Map as JsonMap, Value as JsonValue};

use crate::config::{ConfigError, KlipperConfig};
use crate::k2_cfs_hark::{
    resolve_config_dir, FanReading, HarkCalib, HarkCfsSlots, HarkPlr, HarkPlrConfig, HostAdapter,
    K2BusdInProcessTransport, K2BusdSocketTransport, K2CfsHarkSuite, MaintenanceFastSnapshot,
    MotorBusTransport, PlrZFrame, PrintStateSnapshot, SafetyFastSnapshot, ToolheadSnapshot,
    ZMeshData,
};
use crate::k2_drivers::{
    analyze_lis2dw_servo_sweep, analyze_smart_staircase_samples, build_smart_prime_zone_a_gcode,
    build_smart_prime_zone_b_gcode, build_smart_staircase_plan, calibrate_shaper_from_samples,
    estimate_servo_group_delay_s, evaluate_corexy_foc_candidate, fuse_smart_prime_results,
    max_safe_leso_bandwidth_rad_s, parse_confirm_flag, parse_optional_axes, plan_smart_prime_zone,
    upsert_ini_overrides_text, BeltAxis, BeltTensionBusBackend, ExtrusionHealthAction,
    ExtrusionHealthConfig, ExtrusionHealthDecision, ExtrusionHealthMonitor,
    FocCandidateEvaluation, FocServoAutotuneMonitor, FocServoAutotuneReport, K2BeltTensionConfig,
    K2BeltTensionDriver, K2MeshGuardConfig, K2NozzleCamConfig, K2NozzleCamDriver,
    K2SideRfidDriver, K2ZAlignConfig,
    K2ZAlignDriver, Lis2dwBackend, Lis2dwK2Driver, Lis2dwRawBlock, Lis2dwStatusReply,
    MechanicalHealthConfig, MechanicalHealthMonitor, PaPressureLogDriver, PrintTelemetryContext,
    PrtouchAck, PrtouchBackend, PrtouchConfig, PrtouchDriver, PrtouchPresPacket, PrtouchStepPacket,
    SmartPrimeCalSummary, SmartPrimePlan, SmartPrimePrior, StartPresParams, V4l2NozzleCamSource,
    ZAlignBackend, ZAlignMotorConfig, ZAlignQueryOutcome, ZAlignTimings, ZTiltSavedStore,
    ZazenSoakSummary, K2_DRIVER_GCODE_COMMANDS,
};
use k2pa::smart_flush::{StaircaseFlushPlan, StaircaseRheologyResult, StaircaseStepWindow};
use k2vision::gpio::{wait_for_sub_camera, NozzleCamPower};
use k2vision::smart_prime::{SmartFlowFrameConfig, SmartPaFrameConfig};
use crate::mcu::{
    default_simulated_dict_json, resolve_temperature_converter, ControlAutoTune, ControlBangBang,
    ControlPid, CoolingFan, FanRpmControlConfig, FilamentSwitchSensor, Heater, HeaterControl,
    HeaterFan, HeaterFlowFeedforwardConfig, HeaterManager, HostThermalSensor, LinearAdcTemperature,
    Mcu, McuAdc, McuAdcPool, McuButtons, McuDigitalOut, McuError, McuPulseCounter, McuPwm,
    McuRegistry, McuTransport, OutputPin, PassiveTempSensor, PinParams, RestartMethod,
    SteinhartHartThermistor, VerifyHeater, PID_PARAM_BASE,
};
use crate::motion::{
    AxisShaperParams, BedMeshProfile, ExcludeObjectDefinition, ExtruderKinConfig,
    FocKinematicsEnvelopeConfig, HomingAbortController, HomingEndstop, InputShaperConfig,
    KinematicsKind, MeshAlgorithm, ScrewThread, ScrewsTiltAdjust, ShaperType, StepperConfig,
    StepperKinSpec, Toolhead, ToolheadConfig, ZKinematicsTaperConfig, ZTilt,
};
use crate::msgproto::ParamValue;
use crate::reactor::{monotonic_sec, Reactor, ReactorWaker, TimerId, NEVER, NOW};
use crate::template::{
    parse_python_literal, CompiledTemplate, EvalContext, PrinterObjectResolver, TemplateActions,
    TemplateError, TemplateValue,
};

struct HostPrinterResolver<'a> {
    host: &'a GCodeHost,
    now: f64,
}

impl PrinterObjectResolver for HostPrinterResolver<'_> {
    fn get_object(&self, name: &str) -> Option<TemplateValue> {
        self.host
            .query_object_status(name, self.now)
            .map(|v| TemplateValue::from_json(&v))
    }

    fn list_object_names(&self) -> Vec<String> {
        self.host.list_objects()
    }
}

const MAX_MACRO_CALL_DEPTH: usize = 32;
const SDCARD_LINES_PER_TICK: usize = 256;
const SDCARD_LIVE_MAX_LINES_PER_TURN: usize = 1024;
const SDCARD_LIVE_MAX_TURN_SEC: f64 = 0.040;
const SDCARD_READ_BUF_BYTES: usize = 64 * 1024;
const SDCARD_FADV_STRIDE_BYTES: u64 = 256 * 1024;
const SDCARD_TRAPQ_TARGET_SEC: f64 = 1.75;
const SDCARD_TOTAL_TARGET_SEC: f64 = 2.75;

/// Error raised during G-code parsing or command execution.
#[derive(Debug, Clone, PartialEq)]
pub struct GCodeError(pub String);

impl GCodeError {
    pub fn new(msg: impl Into<String>) -> Self {
        Self(msg.into())
    }
}

impl fmt::Display for GCodeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.0)
    }
}

impl std::error::Error for GCodeError {}

impl From<ConfigError> for GCodeError {
    fn from(e: ConfigError) -> Self {
        Self(e.to_string())
    }
}

impl From<TemplateError> for GCodeError {
    fn from(e: TemplateError) -> Self {
        Self(e.to_string())
    }
}

/// Parsed single G-code command ready for handler dispatch.
#[derive(Debug, Clone, PartialEq)]
pub struct GCodeCommand {
    pub command: String,
    pub rawparams: String,
    pub params: FxHashMap<String, String>,
    pub traditional: bool,
}

impl GCodeCommand {
    pub fn get_str(&self, key: &str) -> Result<&str, GCodeError> {
        let upper = key.to_ascii_uppercase();
        self.params
            .get(&upper)
            .map(|s| s.as_str())
            .ok_or_else(|| GCodeError::new(format!("Missing '{}' parameter on {}", upper, self.command)))
    }

    pub fn get_opt_str(&self, key: &str) -> Option<&str> {
        self.params
            .get(&key.to_ascii_uppercase())
            .map(|s| s.as_str())
    }

    pub fn get_str_or<'a>(&'a self, key: &str, default: &'a str) -> &'a str {
        self.get_opt_str(key).unwrap_or(default)
    }

    pub fn get_int(&self, key: &str) -> Result<i64, GCodeError> {
        let raw = self.get_str(key)?;
        raw.trim().parse::<i64>().map_err(|_| {
            GCodeError::new(format!(
                "Unable to parse '{}'={:?} as integer on {}",
                key, raw, self.command
            ))
        })
    }

    pub fn get_int_or(&self, key: &str, default: i64) -> Result<i64, GCodeError> {
        match self.get_opt_str(key) {
            Some(raw) if !raw.trim().is_empty() => raw.trim().parse::<i64>().map_err(|_| {
                GCodeError::new(format!(
                    "Unable to parse '{}'={:?} as integer on {}",
                    key, raw, self.command
                ))
            }),
            _ => Ok(default),
        }
    }

    pub fn get_f64(&self, key: &str) -> Result<f64, GCodeError> {
        let raw = self.get_str(key)?;
        let val = raw.trim().parse::<f64>().map_err(|_| {
            GCodeError::new(format!(
                "Unable to parse '{}'={:?} as float on {}",
                key, raw, self.command
            ))
        })?;
        if !val.is_finite() {
            return Err(GCodeError::new(format!(
                "Non-finite float '{}'={:?} on {}",
                key, raw, self.command
            )));
        }
        Ok(val)
    }

    pub fn get_f64_or(&self, key: &str, default: f64) -> Result<f64, GCodeError> {
        match self.get_opt_str(key) {
            Some(raw) if !raw.trim().is_empty() => {
                let val = raw.trim().parse::<f64>().map_err(|_| {
                    GCodeError::new(format!(
                        "Unable to parse '{}'={:?} as float on {}",
                        key, raw, self.command
                    ))
                })?;
                if !val.is_finite() {
                    return Err(GCodeError::new(format!(
                        "Non-finite float '{}'={:?} on {}",
                        key, raw, self.command
                    )));
                }
                Ok(val)
            }
            _ => Ok(default),
        }
    }

    pub fn has_flag(&self, key: &str) -> bool {
        self.params.contains_key(&key.to_ascii_uppercase())
    }
}

/// Parse a single G-code line, returning `Ok(None)` for blank or comment-only lines.
pub fn parse_gcode_line(raw_line: &str) -> Result<Option<GCodeCommand>, GCodeError> {
    let trimmed_cr = raw_line.trim_matches(|c| c == '\r' || c == '\n');

    // Special case: `M117 ` takes raw display text (including semicolons if unquoted, though
    // trailing newline is already stripped).
    let leading_ws_trimmed = trimmed_cr.trim_start();
    if leading_ws_trimmed.is_empty() || leading_ws_trimmed.starts_with(';') {
        return Ok(None);
    }

    // Strip optional `N<digits>` serial line prefix (including compact `N10G1 ...`).
    let (without_lineno, had_lineno) = strip_line_number_prefix(leading_ws_trimmed);
    if without_lineno.is_empty() {
        return Ok(None);
    }

    // Upstream `gcode.py` rule: `M117` and `M118` take the raw remainder string BEFORE
    // semicolon comment stripping so unquoted `;` in display/echo messages is preserved!
    // Only strip trailing `*<digits>` checksum on `M117`/`M118` when a serial `N<digits>`
    // line prefix was present (so `M118 2*3` does not lose `*3`).
    let pre_first_end = without_lineno
        .find(|c: char| c.is_ascii_whitespace())
        .unwrap_or(without_lineno.len());
    let pre_first_tok = &without_lineno[..pre_first_end];
    if pre_first_tok.eq_ignore_ascii_case("M117") || pre_first_tok.eq_ignore_ascii_case("M118") {
        let msg_line = if had_lineno {
            strip_trailing_checksum(without_lineno)
        } else {
            without_lineno
        };
        let cmd_upper = pre_first_tok.to_ascii_uppercase();
        let raw_tail = msg_line[pre_first_end.min(msg_line.len())..]
            .strip_prefix(' ')
            .unwrap_or(&msg_line[pre_first_end.min(msg_line.len())..])
            .trim_end();
        let mut params = FxHashMap::default();
        if !raw_tail.is_empty() {
            params.insert("MSG".to_string(), raw_tail.to_string());
        }
        return Ok(Some(GCodeCommand {
            command: cmd_upper,
            rawparams: raw_tail.to_string(),
            params,
            traditional: true,
        }));
    }

    let cleaned_comment = strip_gcode_semicolon_comment(without_lineno).trim();
    if cleaned_comment.is_empty() {
        return Ok(None);
    }

    // Determine whether this is a traditional G/M/T command before stripping `*<digits>`
    // checksums, so extended commands like `SET_GCODE_VARIABLE ... VALUE=2*3` never have
    // `*3` silently truncated unless framed with a serial `N<digits>` line prefix.
    let prelim_first_end = cleaned_comment
        .find(|c: char| c.is_ascii_whitespace())
        .unwrap_or(cleaned_comment.len());
    let prelim_first_tok = &cleaned_comment[..prelim_first_end];
    let is_traditional_line = split_traditional_prefix(prelim_first_tok, cleaned_comment).is_some();

    let cleaned = if had_lineno || is_traditional_line {
        strip_trailing_checksum(cleaned_comment).trim()
    } else {
        cleaned_comment
    };
    if cleaned.is_empty() {
        return Ok(None);
    }

    let first_end = cleaned
        .find(|c: char| c.is_ascii_whitespace())
        .unwrap_or(cleaned.len());
    let first_tok = &cleaned[..first_end];

    // Note: Traditional G-code allows compact lines without whitespace like `G1X10Y20F6000`!
    if let Some((cmd_upper, rest_start)) = split_traditional_prefix(first_tok, cleaned) {
        let raw_tail = cleaned[rest_start..].trim();
        if cmd_upper == "M23" {
            let mut params = FxHashMap::default();
            if !raw_tail.is_empty() {
                params.insert("MSG".to_string(), raw_tail.to_string());
            }
            return Ok(Some(GCodeCommand {
                command: cmd_upper,
                rawparams: raw_tail.to_string(),
                params,
                traditional: true,
            }));
        }

        let params = parse_traditional_args(raw_tail);
        return Ok(Some(GCodeCommand {
            command: cmd_upper,
            rawparams: raw_tail.to_string(),
            params,
            traditional: true,
        }));
    }

    // Extended Klipper command (`MACRO_NAME KEY=VAL QUOTED="hello world"`).
    let cmd_upper = first_tok.to_ascii_uppercase();
    let rawparams = cleaned[first_end..].trim().to_string();
    let params = parse_extended_args(&rawparams, &cmd_upper)?;
    Ok(Some(GCodeCommand {
        command: cmd_upper,
        rawparams,
        params,
        traditional: false,
    }))
}

fn strip_line_number_prefix(s: &str) -> (&str, bool) {
    let bytes = s.as_bytes();
    if bytes.len() > 1 && (bytes[0] == b'N' || bytes[0] == b'n') && bytes[1].is_ascii_digit() {
        let mut idx = 1usize;
        while idx < bytes.len() && bytes[idx].is_ascii_digit() {
            idx += 1;
        }
        // Accept `N10 G1 ...`, bare `N10`, or compact traditional `N10G1 ...` / `N10M105` / `N10T0`,
        // while preserving extended macro names like `N10_MY_MACRO`.
        let compact_traditional = idx + 1 < bytes.len()
            && matches!(bytes[idx].to_ascii_uppercase(), b'G' | b'M' | b'T')
            && bytes[idx + 1].is_ascii_digit();
        if idx == bytes.len() || bytes[idx].is_ascii_whitespace() || compact_traditional {
            return (s[idx..].trim_start(), true);
        }
    }
    (s, false)
}

fn strip_trailing_checksum(s: &str) -> &str {
    // Strip trailing `*<digits>` checksum outside quotes.
    if let Some(star_pos) = rfind_unquoted_star(s) {
        let after = s[star_pos + 1..].trim();
        if !after.is_empty() && after.bytes().all(|b| b.is_ascii_digit()) {
            return s[..star_pos].trim_end();
        }
    }
    s
}

fn rfind_unquoted_star(s: &str) -> Option<usize> {
    let bytes = s.as_bytes();
    let mut in_single = false;
    let mut in_double = false;
    let mut escaped = false;
    let mut last_star = None;
    for (i, &b) in bytes.iter().enumerate() {
        if escaped {
            escaped = false;
            continue;
        }
        if b == b'\\' && (in_single || in_double) {
            escaped = true;
            continue;
        }
        if b == b'\'' && !in_double {
            in_single = !in_single;
            continue;
        }
        if b == b'"' && !in_single {
            in_double = !in_double;
            continue;
        }
        if !in_single && !in_double && b == b'*' {
            last_star = Some(i);
        }
    }
    last_star
}

fn strip_gcode_semicolon_comment(s: &str) -> &str {
    let bytes = s.as_bytes();
    let mut in_single = false;
    let mut in_double = false;
    let mut escaped = false;
    for (i, &b) in bytes.iter().enumerate() {
        if escaped {
            escaped = false;
            continue;
        }
        if b == b'\\' && (in_single || in_double) {
            escaped = true;
            continue;
        }
        if b == b'\'' && !in_double {
            in_single = !in_single;
            continue;
        }
        if b == b'"' && !in_single {
            in_double = !in_double;
            continue;
        }
        if !in_single && !in_double && b == b';' {
            return &s[..i];
        }
    }
    s
}

/// Detect traditional `[GMT]<digits>[.<digits>]` command prefix (including compact `G1X10Y20`).
fn split_traditional_prefix(first_tok: &str, full_line: &str) -> Option<(String, usize)> {
    let fb = first_tok.as_bytes();
    if fb.len() < 2 {
        return None;
    }
    let lead = fb[0].to_ascii_uppercase();
    if !matches!(lead, b'G' | b'M' | b'T') || !fb[1].is_ascii_digit() {
        return None;
    }
    // If `first_tok` contains `=` or `_`, it's an extended command, not traditional G-code.
    if first_tok.contains('_') || full_line.contains('=') && fb.iter().all(|b| b.is_ascii_alphanumeric() || *b == b'.') {
        // Wait: e.g. `M106.1 S255` has no `=`, while `T0` has no `=`. What if someone calls an
        // overridden macro with extended syntax like `M106 S=255`? Allowing extended parser when
        // `full_line` uses `KEY=VAL` on a whitespace-separated `M106` command is great!
        let after_tok = full_line[first_tok.len()..].trim_start();
        if !after_tok.is_empty() && looks_like_extended_kv(after_tok) {
            return None;
        }
    }

    let mut idx = 1usize;
    while idx < fb.len() && fb[idx].is_ascii_digit() {
        idx += 1;
    }
    if idx < fb.len() && fb[idx] == b'.' && idx + 1 < fb.len() && fb[idx + 1].is_ascii_digit() {
        idx += 1;
        while idx < fb.len() && fb[idx].is_ascii_digit() {
            idx += 1;
        }
    }

    // Either end of token (`G1 X10`) or immediately followed by another traditional axis letter (`G1X10`).
    if idx == fb.len() || fb[idx].is_ascii_alphabetic() {
        let mut cmd = full_line[..idx].to_ascii_uppercase();
        // Normalize `G00` -> `G0`, `G01` -> `G1` while keeping `M107.1` sub-codes intact!
        if !cmd.contains('.') {
            if let Ok(num) = cmd[1..].parse::<u32>() {
                cmd = format!("{}{}", cmd.as_bytes()[0] as char, num);
            }
        }
        Some((cmd, idx))
    } else {
        None
    }
}

fn looks_like_extended_kv(s: &str) -> bool {
    let first_ws = s.find(|c: char| c.is_ascii_whitespace()).unwrap_or(s.len());
    let tok = &s[..first_ws];
    if let Some((k, _)) = tok.split_once('=') {
        !k.is_empty() && k.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_')
    } else {
        false
    }
}

fn parse_traditional_args(tail: &str) -> FxHashMap<String, String> {
    let mut map = FxHashMap::default();
    let bytes = tail.as_bytes();
    let len = bytes.len();
    let mut i = 0usize;
    while i < len {
        while i < len && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= len {
            break;
        }
        if bytes[i].is_ascii_alphabetic() {
            let key = (bytes[i].to_ascii_uppercase() as char).to_string();
            i += 1;
            // Skip any run of spaces/tabs ONLY when followed by a numeric value token
            // (so `G1 X  10` parses `X="10"` while `G28 X Y` keeps `X=""`, `Y=""`).
            let mut peek = i;
            while peek < len && (bytes[peek] == b' ' || bytes[peek] == b'\t') {
                peek += 1;
            }
            if peek < len
                && (bytes[peek].is_ascii_digit() || matches!(bytes[peek], b'+' | b'-' | b'.'))
            {
                i = peek;
            }
            let val_start = i;
            // Capture the full contiguous non-whitespace, non-alphabetic value token so
            // malformed numeric tokens like `X10-5` or `X10,5` surface as parse errors
            // instead of silently truncating to `10`.
            while i < len && !bytes[i].is_ascii_whitespace() && !bytes[i].is_ascii_alphabetic() {
                i += 1;
            }
            map.insert(key, tail[val_start..i].to_string());
        } else {
            i += 1;
        }
    }
    map
}

fn parse_extended_args(
    rawparams: &str,
    command: &str,
) -> Result<FxHashMap<String, String>, GCodeError> {
    let mut map = FxHashMap::default();
    let tokens = shlex_split(rawparams).map_err(|msg| {
        GCodeError::new(format!("Malformed parameters on {}: {}", command, msg))
    })?;
    for tok in tokens {
        let Some((k, v)) = tok.split_once('=') else {
            return Err(GCodeError::new(format!(
                "Malformed parameter {:?} on {} (expected KEY=VALUE)",
                tok, command
            )));
        };
        if k.is_empty() {
            return Err(GCodeError::new(format!(
                "Empty parameter key in {:?} on {}",
                tok, command
            )));
        }
        map.insert(k.to_ascii_uppercase(), v.to_string());
    }
    Ok(map)
}

fn shlex_split(input: &str) -> Result<Vec<String>, &'static str> {
    let mut tokens = Vec::new();
    let mut cur = String::new();
    let mut in_token = false;
    let mut quote: Option<char> = None;
    let mut chars = input.chars().peekable();

    while let Some(ch) = chars.next() {
        if let Some(q) = quote {
            if ch == q {
                quote = None;
            } else if ch == '\\' && q == '"' {
                if let Some(&next) = chars.peek() {
                    if matches!(next, '"' | '\\' | 'n' | 't') {
                        chars.next();
                        match next {
                            'n' => cur.push('\n'),
                            't' => cur.push('\t'),
                            other => cur.push(other),
                        }
                    } else {
                        cur.push('\\');
                    }
                } else {
                    cur.push('\\');
                }
            } else {
                cur.push(ch);
            }
            in_token = true;
        } else if ch == '\'' || ch == '"' {
            quote = Some(ch);
            in_token = true;
        } else if ch.is_ascii_whitespace() {
            if in_token {
                tokens.push(std::mem::take(&mut cur));
                in_token = false;
            }
        } else {
            cur.push(ch);
            in_token = true;
        }
    }

    if quote.is_some() {
        return Err("unclosed quote");
    }
    if in_token {
        tokens.push(cur);
    }
    Ok(tokens)
}

// ============================================================================
// Core Host State & Built-in Klipper Objects
// ============================================================================

/// High-level Klipper host state reported by `webhooks` and `info`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PrinterState {
    Startup,
    Ready,
    Shutdown,
    Error,
}

impl PrinterState {
    pub fn as_str(self) -> &'static str {
        match self {
            PrinterState::Startup => "startup",
            PrinterState::Ready => "ready",
            PrinterState::Shutdown => "shutdown",
            PrinterState::Error => "error",
        }
    }
}

pub type CommandHandler =
    Arc<dyn Fn(&mut GCodeHost, &GCodeCommand) -> Result<(), GCodeError> + Send + Sync>;
pub type OutputListener = Arc<dyn Fn(&str) + Send + Sync>;
pub type RemoteMethodHook = Arc<dyn Fn(&str, &JsonValue) + Send + Sync>;
pub type StatusProvider = Arc<dyn Fn() -> JsonValue + Send + Sync>;

#[derive(Clone)]
struct RegisteredCommand {
    help: String,
    handler: CommandHandler,
}

#[derive(Clone)]
struct MacroEntry {
    section_name: String,
    cmd_name: String,
    template: CompiledTemplate,
    variables: Arc<Mutex<Vec<(String, TemplateValue)>>>,
}

#[derive(Clone)]
struct DelayedGcodeEntry {
    id_upper: String,
    section_name: String,
    initial_duration: f64,
    duration: f64,
    template: CompiledTemplate,
    timer_id: Option<TimerId>,
}

#[derive(Debug, Clone)]
struct SavedGCodeMoveState {
    absolute_coordinates: bool,
    absolute_extrude: bool,
    speed: f64,
    speed_factor: f64,
    extrude_factor: f64,
    homing_origin: [f64; 4],
    gcode_position: [f64; 4],
}

#[derive(Debug, Clone)]
struct GCodeMoveState {
    absolute_coordinates: bool,
    absolute_extrude: bool,
    speed: f64,
    speed_factor: f64,
    extrude_factor: f64,
    position: [f64; 4],
    gcode_position: [f64; 4],
    homing_origin: [f64; 4],
    homed_axes: String,
    axis_minimum: [f64; 4],
    axis_maximum: [f64; 4],
    max_velocity: f64,
    max_accel: f64,
    max_jerk: f64,
    minimum_cruise_ratio: f64,
    square_corner_velocity: f64,
    saved_states: FxHashMap<String, SavedGCodeMoveState>,
}

impl Default for GCodeMoveState {
    fn default() -> Self {
        Self {
            absolute_coordinates: true,
            absolute_extrude: true,
            speed: 1500.0,
            speed_factor: 1.0,
            extrude_factor: 1.0,
            position: [0.0; 4],
            gcode_position: [0.0; 4],
            homing_origin: [0.0; 4],
            homed_axes: String::new(),
            axis_minimum: [-5.0, -5.0, -5.0, 0.0],
            axis_maximum: [350.0, 350.0, 350.0, 0.0],
            max_velocity: 300.0,
            max_accel: 3000.0,
            max_jerk: 0.0,
            minimum_cruise_ratio: 0.5,
            square_corner_velocity: 5.0,
            saved_states: FxHashMap::default(),
        }
    }
}

#[derive(Debug, Clone)]
struct PrintStatsState {
    filename: String,
    state: &'static str,
    message: String,
    start_time: Option<f64>,
    print_start_time: Option<f64>,
    pause_accum: f64,
    last_pause_time: Option<f64>,
    total_duration_frozen: f64,
    print_duration_frozen: f64,
    filament_used: f64,
    total_layer: Option<i64>,
    current_layer: Option<i64>,
}

impl Default for PrintStatsState {
    fn default() -> Self {
        Self {
            filename: String::new(),
            state: "standby",
            message: String::new(),
            start_time: None,
            print_start_time: None,
            pause_accum: 0.0,
            last_pause_time: None,
            total_duration_frozen: 0.0,
            print_duration_frozen: 0.0,
            filament_used: 0.0,
            total_layer: None,
            current_layer: None,
        }
    }
}

impl PrintStatsState {
    fn reset(&mut self) {
        *self = Self::default();
    }

    fn note_start(&mut self, filename: &str, now: f64) {
        if self.state == "paused" {
            if let Some(p_start) = self.last_pause_time.take() {
                if self.print_start_time.is_some() {
                    self.pause_accum += (now - p_start).max(0.0);
                }
            }
            self.state = "printing";
            return;
        }
        self.reset();
        self.filename = filename.to_string();
        self.state = "printing";
        self.start_time = Some(now);
        // Match `klippy/extras/print_stats.py`: `print_duration` remains `0.0` throughout
        // `START_PRINT` (`init_duration`) and begins ticking only on the first extrusion!
        self.print_start_time = None;
    }

    fn note_extrude(&mut self, delta_e: f64, now: f64) {
        if self.state == "printing" && delta_e > 0.0 {
            if self.print_start_time.is_none() {
                self.print_start_time = Some(now);
            }
            self.filament_used += delta_e;
        }
    }

    fn note_pause(&mut self, now: f64) {
        if self.state == "printing" {
            self.state = "paused";
            if self.print_start_time.is_some() {
                self.last_pause_time = Some(now);
            }
        }
    }

    fn freeze_durations(&mut self, now: f64) {
        if let Some(p_start) = self.last_pause_time.take() {
            self.pause_accum += (now - p_start).max(0.0);
        }
        if let Some(st) = self.start_time {
            self.total_duration_frozen = (now - st).max(0.0);
        }
        if let Some(pst) = self.print_start_time {
            self.print_duration_frozen = ((now - pst) - self.pause_accum).max(0.0);
        }
        self.start_time = None;
        self.print_start_time = None;
    }

    fn note_complete(&mut self, now: f64) {
        self.freeze_durations(now);
        self.state = "complete";
    }

    fn note_cancel(&mut self, now: f64) {
        self.freeze_durations(now);
        self.state = "cancelled";
    }

    fn note_error(&mut self, msg: &str, now: f64) {
        self.freeze_durations(now);
        self.state = "error";
        self.message = msg.to_string();
    }

    fn durations(&self, now: f64) -> (f64, f64) {
        let total = match self.start_time {
            Some(st) => (now - st).max(0.0),
            None => self.total_duration_frozen,
        };
        let extra_pause = self
            .last_pause_time
            .map(|p| (now - p).max(0.0))
            .unwrap_or(0.0);
        let print = match self.print_start_time {
            Some(pst) => ((now - pst) - self.pause_accum - extra_pause).max(0.0),
            None => self.print_duration_frozen,
        };
        (total, print)
    }

    fn to_json(&self, now: f64) -> JsonValue {
        let (total, print) = self.durations(now);
        json!({
            "filename": self.filename,
            "total_duration": total,
            "print_duration": print,
            "filament_used": self.filament_used,
            "state": self.state,
            "message": self.message,
            "info": {
                "total_layer": self.total_layer,
                "current_layer": self.current_layer,
            }
        })
    }
}

struct VirtualSdcardState {
    root_dir: Option<PathBuf>,
    selected_rel_path: Option<String>,
    full_path: Option<PathBuf>,
    reader: Option<BufReader<File>>,
    line_scratch: String,
    file_position: u64,
    file_size: u64,
    last_fadvise_offset: u64,
    is_active: bool,
    cmd_from_sd: bool,
    timer_id: Option<TimerId>,
}

impl Default for VirtualSdcardState {
    fn default() -> Self {
        Self {
            root_dir: None,
            selected_rel_path: None,
            full_path: None,
            reader: None,
            line_scratch: String::with_capacity(256),
            file_position: 0,
            file_size: 0,
            last_fadvise_offset: 0,
            is_active: false,
            cmd_from_sd: false,
            timer_id: None,
        }
    }
}

impl VirtualSdcardState {
    fn progress(&self) -> f64 {
        if self.file_size == 0 {
            0.0
        } else {
            (self.file_position as f64 / self.file_size as f64).clamp(0.0, 1.0)
        }
    }

    fn evict_page_cache(&mut self, full_file: bool) {
        let Some(ref reader) = self.reader else {
            return;
        };
        let fd = reader.get_ref().as_raw_fd();
        let len = if full_file {
            0 as libc::off_t
        } else {
            (self.file_position.min(libc::off_t::MAX as u64)) as libc::off_t
        };
        // SAFETY: Best-effort Linux page-cache eviction hint on owned open SD G-code file.
        unsafe {
            let _ = libc::posix_fadvise(fd, 0, len, libc::POSIX_FADV_DONTNEED);
        }
        self.last_fadvise_offset = self.file_position;
    }

    fn close_file(&mut self) {
        self.evict_page_cache(true);
        self.reader = None;
        self.line_scratch.clear();
        if self.line_scratch.capacity() > 1024 {
            self.line_scratch.shrink_to(256);
        }
    }

    fn reset(&mut self) {
        self.close_file();
        self.selected_rel_path = None;
        self.full_path = None;
        self.file_position = 0;
        self.file_size = 0;
        self.last_fadvise_offset = 0;
        self.is_active = false;
    }

    fn to_json(&self) -> JsonValue {
        json!({
            "file_path": self.full_path.as_ref().map(|p| p.display().to_string()),
            "progress": self.progress(),
            "is_active": self.is_active,
            "file_position": self.file_position,
            "file_size": self.file_size,
        })
    }
}

#[derive(Debug, Clone)]
struct VirtualHeater {
    temperature: f64,
    target: f64,
    power: f64,
}

struct HostActions<'a> {
    outputs: Vec<String>,
    remote_calls: Vec<(String, JsonValue)>,
    estop_msg: Option<String>,
    _marker: std::marker::PhantomData<&'a ()>,
}

impl<'a> HostActions<'a> {
    fn new() -> Self {
        Self {
            outputs: Vec::new(),
            remote_calls: Vec::new(),
            estop_msg: None,
            _marker: std::marker::PhantomData,
        }
    }
}

impl<'a> TemplateActions for HostActions<'a> {
    fn respond_info(&mut self, msg: &str) {
        for line in msg.split('\n') {
            self.outputs.push(format!("// {}", line));
        }
    }

    fn call_remote_method(&mut self, method: &str, kwargs: &[(String, TemplateValue)]) {
        let mut map = JsonMap::new();
        for (k, v) in kwargs {
            map.insert(k.clone(), v.to_json());
        }
        self.remote_calls
            .push((method.to_string(), JsonValue::Object(map)));
    }

    fn emergency_stop(&mut self, msg: &str) {
        self.estop_msg = Some(msg.to_string());
    }
}

/// Core Klipper G-code interpreter, macro evaluator, and host object registry.
pub struct GCodeHost {
    config: KlipperConfig,
    state: PrinterState,
    state_message: String,
    restart_requested: Option<&'static str>,
    waker: Option<ReactorWaker>,

    commands: FxHashMap<String, RegisteredCommand>,
    mux_commands: FxHashMap<(String, String, String), CommandHandler>,
    mux_keys: FxHashMap<String, String>,

    macros: FxHashMap<String, MacroEntry>,
    macro_renames: FxHashMap<String, String>,
    active_macro_stack: Vec<String>,

    delayed_gcodes: FxHashMap<String, DelayedGcodeEntry>,

    respond_default_prefix: String,
    is_paused: bool,
    pause_recover_velocity: f64,
    display_progress: f64,
    display_message: Option<String>,
    idle_timeout_sec: f64,
    idle_timeout_template: CompiledTemplate,
    idle_expired: bool,
    in_idle_gcode: bool,
    in_delayed_gcode: bool,
    idle_timer_id: Option<TimerId>,
    last_activity_time: f64,
    last_wait_hw_tick_mono: f64,
    cpu_idle_governor_active: bool,
    cpufreq_supported: Option<bool>,
    cpufreq_policy_dir: PathBuf,
    wifi_iface: String,
    wifi_sysfs_dir: PathBuf,
    wifi_power_save_active: bool,
    sys_led_trigger_path: PathBuf,
    sys_led_idle_active: bool,
    busd_monitor_idle_active: bool,
    cold_boot_thermal_checked: bool,
    thermal_sanity_warning: Option<String>,

    gcode_move: GCodeMoveState,
    print_stats: PrintStatsState,
    sdcard: VirtualSdcardState,

    heaters: FxHashMap<String, VirtualHeater>,
    fans: FxHashMap<String, f64>,
    pins: FxHashMap<String, f64>,
    extra_status_providers: FxHashMap<String, StatusProvider>,

    hw: Option<Box<HardwareRuntime>>,
    failed_registry: Option<McuRegistry>,
    failed_toolhead: Option<Toolhead>,
    suite: Option<Box<K2CfsHarkSuite>>,
    bus_transport: Option<Box<dyn MotorBusTransport + Send>>,
    inprocess_bus: Option<Arc<BusController<LazySerial>>>,
    cached_suite_statuses: FxHashMap<String, JsonValue>,
    #[cfg(test)]
    refresh_cached_suite_status_calls: u64,
    slow_telemetry_dirty: AtomicBool,

    output_listeners: Vec<OutputListener>,
    remote_method_hook: Option<RemoteMethodHook>,
    telemetry_bridge: Arc<HostTelemetryBridge>,
}

struct LiveTelemetryHandles {
    heaters: FxHashMap<String, Arc<Heater>>,
    passive_sensors: FxHashMap<String, Arc<PassiveTempSensor>>,
    host_sensors: FxHashMap<String, HostThermalSensor>,
    fans: FxHashMap<String, Arc<CoolingFan>>,
    heater_fans: Vec<Arc<CoolingFan>>,
    mcus: FxHashMap<String, Arc<Mcu>>,
    inprocess_bus: Option<Arc<BusController<LazySerial>>>,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct GCodeMoveFastSnap {
    pub speed_factor: f64,
    pub speed: f64,
    pub extrude_factor: f64,
    pub absolute_coordinates: bool,
    pub absolute_extrude: bool,
    pub homing_origin: [f64; 4],
    pub position: [f64; 4],
    pub gcode_position: [f64; 4],
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ToolheadFastSnap {
    pub homed_axes_mask: u8,
    pub print_time: f64,
    pub estimated_print_time: f64,
    pub stalls: u64,
    pub position: [f64; 4],
    pub max_velocity: f64,
    pub max_accel: f64,
    pub minimum_cruise_ratio: f64,
    pub square_corner_velocity: f64,
    pub max_jerk: f64,
    pub axis_minimum: [f64; 4],
    pub axis_maximum: [f64; 4],
    pub extruder_pa: f64,
    pub extruder_smooth_time: f64,
    pub extruder_pa_exponent: f64,
    pub extruder_pa_ref_velocity: f64,
    pub extruder_pa_shaper_sync: bool,
    pub extruder_pa_fast_smooth_time: f64,
    pub extruder_pa_slow_smooth_time: f64,
    pub extruder_pa_slow_weight: f64,
    pub extruder_pa_ve_lead: f64,
    pub extruder_time_offset: f64,
    pub extruder_flow_droop_beta: f64,
    pub extruder_max_flow: f64,
}

impl Default for ToolheadFastSnap {
    fn default() -> Self {
        Self {
            homed_axes_mask: 0,
            print_time: 0.0,
            estimated_print_time: 0.0,
            stalls: 0,
            position: [0.0; 4],
            max_velocity: 300.0,
            max_accel: 3000.0,
            minimum_cruise_ratio: 0.5,
            square_corner_velocity: 5.0,
            max_jerk: 0.0,
            axis_minimum: [0.0; 4],
            axis_maximum: [0.0; 4],
            extruder_pa: 0.038,
            extruder_smooth_time: 0.06,
            extruder_pa_exponent: 1.0,
            extruder_pa_ref_velocity: 2.0,
            extruder_pa_shaper_sync: true,
            extruder_pa_fast_smooth_time: 0.0,
            extruder_pa_slow_smooth_time: 0.095,
            extruder_pa_slow_weight: 0.0,
            extruder_pa_ve_lead: 0.0,
            extruder_time_offset: 0.0,
            extruder_flow_droop_beta: 0.0,
            extruder_max_flow: 0.0,
        }
    }
}

impl ToolheadFastSnap {
    pub fn homed_axes_str(&self) -> &'static str {
        match self.homed_axes_mask & 0x07 {
            0 => "",
            1 => "x",
            2 => "y",
            3 => "xy",
            4 => "z",
            5 => "xz",
            6 => "yz",
            _ => "xyz",
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct PrintStatsFastSnap {
    pub filename: Arc<str>,
    pub start_time: Option<f64>,
    pub total_duration_frozen: f64,
    pub print_start_time: Option<f64>,
    pub print_duration_frozen: f64,
    pub pause_accum: f64,
    pub last_pause_time: Option<f64>,
    pub filament_used: f64,
    pub state: Arc<str>,
    pub message: Arc<str>,
    pub total_layer: Option<i64>,
    pub current_layer: Option<i64>,
}

impl Default for PrintStatsFastSnap {
    fn default() -> Self {
        Self {
            filename: Arc::from(""),
            start_time: None,
            total_duration_frozen: 0.0,
            print_start_time: None,
            print_duration_frozen: 0.0,
            pause_accum: 0.0,
            last_pause_time: None,
            filament_used: 0.0,
            state: Arc::from("standby"),
            message: Arc::from(""),
            total_layer: None,
            current_layer: None,
        }
    }
}

impl PrintStatsFastSnap {
    pub fn durations(&self, now: f64) -> (f64, f64) {
        let total = match self.start_time {
            Some(st) => (now - st).max(0.0),
            None => self.total_duration_frozen,
        };
        let extra_pause = self
            .last_pause_time
            .map(|p| (now - p).max(0.0))
            .unwrap_or(0.0);
        let print = match self.print_start_time {
            Some(pst) => ((now - pst) - self.pause_accum - extra_pause).max(0.0),
            None => self.print_duration_frozen,
        };
        (total, print)
    }

    pub fn to_json(&self, now: f64) -> JsonValue {
        let (total, print) = self.durations(now);
        json!({
            "filename": &*self.filename,
            "total_duration": total,
            "print_duration": print,
            "filament_used": self.filament_used,
            "state": &*self.state,
            "message": &*self.message,
            "info": {
                "total_layer": self.total_layer,
                "current_layer": self.current_layer,
            }
        })
    }
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct VirtualSdcardFastSnap {
    pub file_path: Option<Arc<str>>,
    pub progress: f64,
    pub is_active: bool,
    pub file_position: u64,
    pub file_size: u64,
}

impl VirtualSdcardFastSnap {
    pub fn to_json(&self) -> JsonValue {
        json!({
            "file_path": self.file_path.as_deref(),
            "progress": self.progress,
            "is_active": self.is_active,
            "file_position": self.file_position,
            "file_size": self.file_size,
        })
    }
}

#[derive(Default)]
pub struct SlowTelemetrySnapshot {
    pub epoch: u64,
    pub objects_list: Vec<String>,
    pub help_map: JsonValue,
    pub motion_steppers: Arc<[String]>,
    pub objects: FxHashMap<String, JsonValue>,
    pub extra_providers: FxHashMap<String, StatusProvider>,
}

/// Typed, zero-JSON-on-CPU1 telemetry snapshot published via wait-free `ArcSwap`.
#[derive(Clone)]
pub struct FastTelemetrySnapshot {
    pub seq: u64,
    pub eventtime: f64,
    pub state: PrinterState,
    pub state_message: Arc<str>,
    pub thermal_sanity_warning: Option<Arc<str>>,
    pub gcode_move: GCodeMoveFastSnap,
    pub toolhead: ToolheadFastSnap,
    pub pause_resume_is_paused: bool,
    pub display_progress: f64,
    pub display_message: Option<Arc<str>>,
    pub idle_state: &'static str,
    pub idle_printing_time: f64,
    pub idle_timeout_sec: f64,
    pub print_stats: PrintStatsFastSnap,
    pub virtual_sdcard: VirtualSdcardFastSnap,
    pub exclude_current_object: Option<Arc<str>>,
    pub virtual_heaters: Option<Arc<Vec<(String, f64, f64, f64)>>>,
    pub virtual_fans: Option<Arc<Vec<(String, f64)>>>,
    pub safety: Option<Arc<SafetyFastSnapshot>>,
    pub maintenance: Option<Arc<MaintenanceFastSnapshot>>,
    pub slow: Arc<SlowTelemetrySnapshot>,
}

impl Default for FastTelemetrySnapshot {
    fn default() -> Self {
        Self {
            seq: 0,
            eventtime: 0.0,
            state: PrinterState::Startup,
            state_message: Arc::from("Printer is initializing"),
            thermal_sanity_warning: None,
            gcode_move: GCodeMoveFastSnap::default(),
            toolhead: ToolheadFastSnap::default(),
            pause_resume_is_paused: false,
            display_progress: 0.0,
            display_message: None,
            idle_state: "Ready",
            idle_printing_time: 0.0,
            idle_timeout_sec: 600.0,
            print_stats: PrintStatsFastSnap::default(),
            virtual_sdcard: VirtualSdcardFastSnap::default(),
            exclude_current_object: None,
            virtual_heaters: None,
            virtual_fans: None,
            safety: None,
            maintenance: None,
            slow: Arc::new(SlowTelemetrySnapshot {
                epoch: 0,
                objects_list: Vec::new(),
                help_map: JsonValue::Object(JsonMap::new()),
                motion_steppers: Arc::from([]),
                objects: FxHashMap::default(),
                extra_providers: FxHashMap::default(),
            }),
        }
    }
}

/// Wait-free `ArcSwap`-backed telemetry and preemption bridge between `GCodeHost` (`CPU1`)
/// and `k2raker` / `WebhooksServer` (`CPU0`).
///
/// While printing on `CPU1`, `GCodeHost` publishes pure typed `FastTelemetrySnapshot` structs
/// into `fast_snap` (`ArcSwap`) with zero `serde_json` serialization, zero mutex locks, and
/// zero Unix socket syscalls; all JSON materialization happens strictly on `CPU0` readers.
pub struct HostTelemetryBridge {
    fast_snap: ArcSwap<FastTelemetrySnapshot>,
    live_hw: ArcSwap<Option<LiveTelemetryHandles>>,
    next_seq: AtomicU64,
    next_slow_epoch: AtomicU64,
    cpu1_json_rebuilds: AtomicU64,
    restart_kind: Mutex<Option<&'static str>>,
    estop_requested: AtomicBool,
    cancel_wait_requested: AtomicBool,
    last_refresh_ns: AtomicU64,
    telemetry_notify: Mutex<Vec<std::sync::mpsc::SyncSender<()>>>,
}

impl Default for HostTelemetryBridge {
    fn default() -> Self {
        Self::new()
    }
}

impl HostTelemetryBridge {
    pub fn new() -> Self {
        Self {
            fast_snap: ArcSwap::from_pointee(FastTelemetrySnapshot::default()),
            live_hw: ArcSwap::from_pointee(None),
            next_seq: AtomicU64::new(1),
            next_slow_epoch: AtomicU64::new(1),
            cpu1_json_rebuilds: AtomicU64::new(0),
            restart_kind: Mutex::new(None),
            estop_requested: AtomicBool::new(false),
            cancel_wait_requested: AtomicBool::new(false),
            last_refresh_ns: AtomicU64::new(0),
            telemetry_notify: Mutex::new(Vec::new()),
        }
    }

    /// Wait-free load of the latest typed `FastTelemetrySnapshot` (`O(1)`, zero heap allocation).
    #[inline]
    pub fn load_fast_snapshot(&self) -> Arc<FastTelemetrySnapshot> {
        self.fast_snap.load()
    }

    /// Total number of `SlowTelemetrySnapshot` JSON rebuilds performed on `CPU1` (stays flat at
    /// `0` delta throughout active steady-state G-code printing).
    pub fn cpu1_json_rebuild_count(&self) -> u64 {
        self.cpu1_json_rebuilds.load(Ordering::Acquire)
    }

    /// Register a coalesced `try_send(())` wakeup channel notified whenever `fast_snap` updates.
    pub fn register_telemetry_waker(&self, tx: std::sync::mpsc::SyncSender<()>) {
        self.telemetry_notify.lock().unwrap().push(tx);
    }

    fn notify_telemetry_waiters(&self) {
        if let Ok(mut guard) = self.telemetry_notify.try_lock() {
            guard.retain(|tx| match tx.try_send(()) {
                Ok(()) | Err(std::sync::mpsc::TrySendError::Full(())) => true,
                Err(std::sync::mpsc::TrySendError::Disconnected(())) => false,
            });
        }
    }

    pub fn state_snapshot(&self) -> (PrinterState, String) {
        let fast = self.fast_snap.load();
        (fast.state, fast.state_message.to_string())
    }

    pub fn list_objects_cached(&self) -> Vec<String> {
        self.fast_snap.load().slow.objects_list.clone()
    }

    pub fn help_map_cached(&self) -> JsonValue {
        self.fast_snap.load().slow.help_map.clone()
    }

    pub fn request_cancel_wait(&self) {
        self.cancel_wait_requested.store(true, Ordering::Release);
    }

    pub fn clear_cancel_wait(&self) {
        self.cancel_wait_requested.store(false, Ordering::Release);
    }

    pub fn is_estop_requested(&self) -> bool {
        self.estop_requested.load(Ordering::Acquire)
    }

    pub fn restart_requested(&self) -> Option<&'static str> {
        *self.restart_kind.lock().unwrap()
    }

    pub fn request_restart_lockfree(&self, kind: &'static str) {
        *self.restart_kind.lock().unwrap() = Some(kind);
        self.cancel_wait_requested.store(true, Ordering::Release);
    }

    /// Immediately cut heater PWM outputs and transmit `emergency_stop` across all attached MCUs
    /// without waiting for `GCodeHost`'s mutex, waking any active blocking wait in `< 50 ms`.
    pub fn trigger_lockfree_emergency_stop(&self, reason: &str) {
        let msg = if reason.is_empty() {
            "Shutdown due to webhooks/M112 request".to_string()
        } else {
            reason.to_string()
        };
        self.estop_requested.store(true, Ordering::Release);
        self.cancel_wait_requested.store(true, Ordering::Release);
        if let Some(ref hw) = *self.live_hw.load() {
            for h in hw.heaters.values() {
                let _ = h.set_temp(0.0);
            }
            for m in hw.mcus.values() {
                m.send_emergency_stop();
            }
        }
        let mut next = (*self.fast_snap.load()).clone();
        next.seq = self.next_seq.fetch_add(1, Ordering::AcqRel);
        next.eventtime = monotonic_sec();
        next.state = PrinterState::Shutdown;
        next.state_message = Arc::from(msg.as_str());
        self.fast_snap.store(Arc::new(next));
        self.notify_telemetry_waiters();
    }

    pub fn query_object_cached(&self, object_name: &str) -> Option<JsonValue> {
        self.query_object_from_snapshot(&self.fast_snap.load(), object_name, monotonic_sec())
    }

    /// Materialize a single Klipper object's status JSON on `CPU0` from a wait-free
    /// `FastTelemetrySnapshot` + atomic `LiveTelemetryHandles` (zero `CPU1` lock).
    pub fn query_object_from_snapshot(
        &self,
        fast: &FastTelemetrySnapshot,
        object_name: &str,
        now: f64,
    ) -> Option<JsonValue> {
        if let Some(provider) = fast.slow.extra_providers.get(object_name) {
            return Some(provider());
        }
        match object_name {
            "webhooks" => {
                return Some(json!({
                    "state": fast.state.as_str(),
                    "state_message": &*fast.state_message,
                    "can_force_stop_homing": true,
                    "thermal_sanity_warning": fast.thermal_sanity_warning.as_deref(),
                }));
            }
            "system_stats" => {
                return Some(read_live_system_stats());
            }
            "gcode_move" => {
                let gm = &fast.gcode_move;
                return Some(json!({
                    "speed_factor": gm.speed_factor,
                    "speed": gm.speed,
                    "extrude_factor": gm.extrude_factor,
                    "absolute_coordinates": gm.absolute_coordinates,
                    "absolute_extrude": gm.absolute_extrude,
                    "homing_origin": gm.homing_origin,
                    "position": gm.position,
                    "gcode_position": gm.gcode_position,
                }));
            }
            "toolhead" => {
                let th = &fast.toolhead;
                return Some(json!({
                    "homed_axes": th.homed_axes_str(),
                    "print_time": th.print_time,
                    "stalls": th.stalls,
                    "estimated_print_time": th.estimated_print_time,
                    "extruder": "extruder",
                    "position": th.position,
                    "max_velocity": th.max_velocity,
                    "max_accel": th.max_accel,
                    "minimum_cruise_ratio": th.minimum_cruise_ratio,
                    "square_corner_velocity": th.square_corner_velocity,
                    "max_jerk": th.max_jerk,
                    "axis_minimum": th.axis_minimum,
                    "axis_maximum": th.axis_maximum,
                }));
            }
            "motion_report" => {
                return Some(json!({
                    "live_position": fast.gcode_move.position,
                    "live_velocity": 0.0,
                    "live_extruder_velocity": 0.0,
                    "steppers": &*fast.slow.motion_steppers,
                    "trapq": ["toolhead", "extruder"],
                }));
            }
            "pause_resume" => {
                return Some(json!({
                    "is_paused": fast.pause_resume_is_paused,
                }));
            }
            "display_status" => {
                return Some(json!({
                    "progress": fast.display_progress,
                    "message": fast.display_message.as_deref(),
                }));
            }
            "idle_timeout" => {
                let (_, print_dur) = fast.print_stats.durations(now);
                return Some(json!({
                    "state": fast.idle_state,
                    "printing_time": print_dur,
                    "idle_timeout": fast.idle_timeout_sec,
                }));
            }
            "print_stats" => {
                return Some(fast.print_stats.to_json(now));
            }
            "virtual_sdcard" => {
                return Some(fast.virtual_sdcard.to_json());
            }
            "hark_safety" => {
                if let Some(ref s) = fast.safety {
                    return Some(s.to_json());
                }
            }
            "hark_maintenance" => {
                if let Some(ref m) = fast.maintenance {
                    return Some(m.to_json());
                }
            }
            "exclude_object" => {
                if let Some(mut base) = fast.slow.objects.get("exclude_object").cloned() {
                    if let Some(map) = base.as_object_mut() {
                        map.insert(
                            "current_object".to_string(),
                            match fast.exclude_current_object {
                                Some(ref name) => JsonValue::String(name.to_string()),
                                None => JsonValue::Null,
                            },
                        );
                    }
                    return Some(base);
                }
            }
            _ => {}
        }

        let live_hw_arc = self.live_hw.load();
        if let Some(ref hw) = *live_hw_arc {
            if let Some(h) = hw.heaters.get(object_name) {
                let (cur, tgt) = h.get_temp();
                let pwr = h.last_pwm();
                let mut map = JsonMap::with_capacity(7);
                map.insert("temperature".to_string(), json!(cur));
                map.insert("target".to_string(), json!(tgt));
                map.insert("power".to_string(), json!(pwr));
                if object_name == "extruder" {
                    let sim = h.pwm.as_ref().is_some_and(|p| p.mcu.is_fileoutput());
                    map.insert("can_extrude".to_string(), json!(sim || h.can_extrude()));
                    map.insert(
                        "pressure_advance".to_string(),
                        json!(fast.toolhead.extruder_pa),
                    );
                    map.insert(
                        "smooth_time".to_string(),
                        json!(fast.toolhead.extruder_smooth_time),
                    );
                    map.insert(
                        "pa_exponent".to_string(),
                        json!(fast.toolhead.extruder_pa_exponent),
                    );
                    map.insert(
                        "pa_ref_velocity".to_string(),
                        json!(fast.toolhead.extruder_pa_ref_velocity),
                    );
                    map.insert(
                        "pa_shaper_sync".to_string(),
                        json!(fast.toolhead.extruder_pa_shaper_sync),
                    );
                    map.insert(
                        "pa_fast_smooth_time".to_string(),
                        json!(fast.toolhead.extruder_pa_fast_smooth_time),
                    );
                    map.insert(
                        "pa_slow_smooth_time".to_string(),
                        json!(fast.toolhead.extruder_pa_slow_smooth_time),
                    );
                    map.insert(
                        "pa_slow_weight".to_string(),
                        json!(fast.toolhead.extruder_pa_slow_weight),
                    );
                    map.insert(
                        "pa_ve_lead".to_string(),
                        json!(fast.toolhead.extruder_pa_ve_lead),
                    );
                    map.insert(
                        "flow_droop_beta".to_string(),
                        json!(fast.toolhead.extruder_flow_droop_beta),
                    );
                    map.insert(
                        "max_flow".to_string(),
                        json!(fast.toolhead.extruder_max_flow),
                    );
                    let (cur_q, pred_q, ff_pwm) = h.volumetric_flow_telemetry();
                    let th_snap = h.thermal_model_snapshot();
                    map.insert(
                        "current_flow".to_string(),
                        json!((cur_q * 100.0).round() / 100.0),
                    );
                    map.insert(
                        "predicted_flow".to_string(),
                        json!((pred_q * 100.0).round() / 100.0),
                    );
                    map.insert(
                        "flow_feedforward_pwm".to_string(),
                        json!((ff_pwm * 10000.0).round() / 10000.0),
                    );
                    map.insert(
                        "fan_feedforward_gain".to_string(),
                        json!((th_snap.active_fan_gain * 10000.0).round() / 10000.0),
                    );
                    map.insert("thermal_rms_err_c".to_string(), json!(th_snap.rms_err_c));
                    map.insert("thermal_max_droop_c".to_string(), json!(th_snap.max_droop_c));
                    map.insert(
                        "thermal_max_overshoot_c".to_string(),
                        json!(th_snap.max_overshoot_c),
                    );
                    map.insert(
                        "time_offset".to_string(),
                        json!(fast.toolhead.extruder_time_offset),
                    );
                }
                return Some(JsonValue::Object(map));
            }
            if let Some(s) = hw.passive_sensors.get(object_name) {
                let t = s.temperature();
                return Some(json!({
                    "temperature": t,
                    "measured_min_temp": t,
                    "measured_max_temp": t,
                }));
            }
            if let Some(hs) = hw.host_sensors.get(object_name) {
                let t = hs.temperature();
                return Some(json!({
                    "temperature": t,
                    "measured_min_temp": t,
                    "measured_max_temp": t,
                }));
            }
            if let Some(f) = hw.fans.get(object_name) {
                let mut map = JsonMap::with_capacity(5);
                map.insert("speed".to_string(), json!(f.speed()));
                map.insert("rpm".to_string(), json!(f.rpm()));
                if f.tachometer.is_some() {
                    map.insert("rpm_mode".to_string(), json!(f.rpm_mode()));
                }
                if let Some(trpm) = f.target_rpm() {
                    map.insert("target_rpm".to_string(), json!(trpm));
                    map.insert("rpm_stalled".to_string(), json!(f.rpm_stalled()));
                }
                return Some(JsonValue::Object(map));
            }
            for hf_fan in &hw.heater_fans {
                if hf_fan.name == object_name {
                    let mut map = JsonMap::with_capacity(4);
                    map.insert("speed".to_string(), json!(hf_fan.speed()));
                    map.insert("rpm".to_string(), json!(hf_fan.rpm()));
                    if let Some(trpm) = hf_fan.target_rpm() {
                        map.insert("target_rpm".to_string(), json!(trpm));
                        map.insert("rpm_stalled".to_string(), json!(hf_fan.rpm_stalled()));
                    }
                    return Some(JsonValue::Object(map));
                }
            }
            if let Some(axis_raw) = object_name
                .strip_prefix("temperature_sensor motor_")
                .and_then(|s| s.strip_suffix("_mcu"))
            {
                if let Some(ref bus) = hw.inprocess_bus {
                    let mon = bus.get_monitor_lockfree();
                    if let Some(t) = mon
                        .motors
                        .get(axis_raw)
                        .and_then(|m| m.temp.as_ref())
                        .map(|t| (f64::from(t.temp_c) * 10.0).round() / 10.0)
                    {
                        return Some(json!({
                            "temperature": t,
                            "measured_min_temp": t,
                            "measured_max_temp": t,
                        }));
                    }
                }
            }
            if object_name == "mcu" || object_name.starts_with("mcu ") {
                let mcu_key = if object_name == "mcu" {
                    "mcu"
                } else {
                    object_name["mcu ".len()..].trim()
                };
                if let Some(mcu) = hw.mcus.get(mcu_key) {
                    if let Some(mut base) = fast.slow.objects.get(object_name).cloned() {
                        if let Some(map) = base.as_object_mut() {
                            map.insert("last_stats".to_string(), parse_mcu_last_stats_json(mcu));
                        }
                        return Some(base);
                    }
                }
            }
        } else {
            if let Some(ref vh) = fast.virtual_heaters {
                if let Some((_, temp, tgt, pwr)) = vh.iter().find(|(n, _, _, _)| n == object_name)
                {
                    let mut obj = json!({
                        "temperature": *temp,
                        "target": *tgt,
                        "power": *pwr,
                    });
                    if object_name == "extruder" {
                        obj["can_extrude"] = JsonValue::Bool(*temp >= 170.0 || *tgt == 0.0);
                        obj["pressure_advance"] = json!(0.04);
                        obj["smooth_time"] = json!(0.04);
                    }
                    return Some(obj);
                }
            }
            if let Some(ref vf) = fast.virtual_fans {
                if let Some((_, spd)) = vf.iter().find(|(n, _)| n == object_name) {
                    return Some(json!({ "speed": *spd, "rpm": null }));
                }
            }
        }

        fast.slow.objects.get(object_name).cloned()
    }

    pub fn query_objects_filtered_cached(
        &self,
        requested: &FxHashMap<String, Option<Vec<String>>>,
    ) -> JsonMap<String, JsonValue> {
        let fast = self.fast_snap.load();
        self.query_objects_filtered_from_snapshot(&fast, requested, monotonic_sec())
    }

    pub fn query_objects_filtered_from_snapshot(
        &self,
        fast: &FastTelemetrySnapshot,
        requested: &FxHashMap<String, Option<Vec<String>>>,
        now: f64,
    ) -> JsonMap<String, JsonValue> {
        let mut status = JsonMap::new();
        for (obj_name, fields_opt) in requested {
            let Some(full_val) = self.query_object_from_snapshot(fast, obj_name, now) else {
                continue;
            };
            match (fields_opt, full_val) {
                (None, val) => {
                    status.insert(obj_name.clone(), val);
                }
                (Some(fields), JsonValue::Object(mut map)) => {
                    let mut filtered = JsonMap::new();
                    for f in fields {
                        if let Some(v) = map.remove(f) {
                            filtered.insert(f.clone(), v);
                        }
                    }
                    status.insert(obj_name.clone(), JsonValue::Object(filtered));
                }
                (Some(_), other) => {
                    status.insert(obj_name.clone(), other);
                }
            }
        }
        status
    }
}

impl GCodeHost {
    /// Construct and initialize a [`GCodeHost`] from a parsed [`KlipperConfig`].
    pub fn new(config: KlipperConfig) -> Result<Self, GCodeError> {
        let now = monotonic_sec();
        let mut gm = GCodeMoveState::default();
        if config.has_section("printer") {
            gm.max_velocity = config.get_f64_or("printer", "max_velocity", 300.0)?;
            gm.max_accel = config.get_f64_or("printer", "max_accel", 3000.0)?;
            let max_jerk = config.get_f64_or("printer", "max_jerk", 0.0)?;
            if max_jerk < 0.0 {
                return Err(GCodeError::new(
                    "Option 'max_jerk' in section 'printer' must have minimum of 0.0",
                ));
            }
            gm.max_jerk = max_jerk;
            gm.minimum_cruise_ratio =
                config.get_f64_or("printer", "minimum_cruise_ratio", 0.5)?;
            gm.square_corner_velocity =
                config.get_f64_or("printer", "square_corner_velocity", 5.0)?;
        }

        let respond_default_prefix = if config.has_section("respond") {
            let p = config.get_str_or("respond", "default_prefix", "echo:");
            if p.ends_with(' ') {
                p.to_string()
            } else {
                format!("{} ", p)
            }
        } else {
            "echo: ".to_string()
        };

        let idle_timeout_sec = if config.has_section("idle_timeout") {
            config.get_f64_or("idle_timeout", "timeout", 600.0)?
        } else {
            600.0
        };
        let idle_gcode_src = if config.has_section("idle_timeout") && config.has_option("idle_timeout", "gcode") {
            config.get_multiline("idle_timeout", "gcode")?
        } else {
            "TURN_OFF_HEATERS\nM84"
        };
        let idle_timeout_template = CompiledTemplate::compile(idle_gcode_src)?;

        let mut sdcard = VirtualSdcardState::default();
        if config.has_section("virtual_sdcard") {
            if let Ok(raw_p) = config.get_str("virtual_sdcard", "path") {
                sdcard.root_dir = Some(expand_tilde(raw_p));
            }
        }

        let mut heaters = FxHashMap::default();
        heaters.insert(
            "extruder".to_string(),
            VirtualHeater {
                temperature: 25.0,
                target: 0.0,
                power: 0.0,
            },
        );
        if config.has_section("heater_bed") {
            heaters.insert(
                "heater_bed".to_string(),
                VirtualHeater {
                    temperature: 25.0,
                    target: 0.0,
                    power: 0.0,
                },
            );
        }
        for sec in config.sections_with_prefix("heater_generic ") {
            heaters.insert(
                sec.to_string(),
                VirtualHeater {
                    temperature: 25.0,
                    target: 0.0,
                    power: 0.0,
                },
            );
        }

        let mut fans = FxHashMap::default();
        fans.insert("fan".to_string(), 0.0);
        for sec in config.sections_with_prefix("fan_generic ") {
            fans.insert(sec.to_string(), 0.0);
        }

        let mut pins = FxHashMap::default();
        for sec in config.sections_with_prefix("output_pin ") {
            let init_val = config.get_f64_or(sec, "value", 0.0).unwrap_or(0.0);
            pins.insert(sec.to_string(), init_val);
        }

        let pause_recover_velocity = if config.has_section("pause_resume") {
            config.get_f64_or("pause_resume", "recover_velocity", 50.0)?
        } else {
            50.0
        };

        let mut host = Self {
            config,
            state: PrinterState::Startup,
            state_message: "Printer is initializing".to_string(),
            restart_requested: None,
            waker: None,
            commands: FxHashMap::default(),
            mux_commands: FxHashMap::default(),
            mux_keys: FxHashMap::default(),
            macros: FxHashMap::default(),
            macro_renames: FxHashMap::default(),
            active_macro_stack: Vec::new(),
            delayed_gcodes: FxHashMap::default(),
            respond_default_prefix,
            is_paused: false,
            pause_recover_velocity,
            display_progress: 0.0,
            display_message: None,
            idle_timeout_sec,
            idle_timeout_template,
            idle_expired: false,
            in_idle_gcode: false,
            in_delayed_gcode: false,
            idle_timer_id: None,
            last_activity_time: now,
            last_wait_hw_tick_mono: 0.0,
            cpu_idle_governor_active: false,
            cpufreq_supported: None,
            cpufreq_policy_dir: PathBuf::from("/sys/devices/system/cpu/cpufreq/policy0"),
            wifi_iface: "wlan0".to_string(),
            wifi_sysfs_dir: PathBuf::from("/sys/class/net"),
            wifi_power_save_active: false,
            sys_led_trigger_path: PathBuf::from("/sys/class/leds/sys-led/trigger"),
            sys_led_idle_active: false,
            busd_monitor_idle_active: false,
            cold_boot_thermal_checked: false,
            thermal_sanity_warning: None,
            gcode_move: gm,
            print_stats: PrintStatsState::default(),
            sdcard,
            heaters,
            fans,
            pins,
            extra_status_providers: FxHashMap::default(),
            hw: None,
            failed_registry: None,
            failed_toolhead: None,
            suite: None,
            bus_transport: None,
            inprocess_bus: None,
            cached_suite_statuses: FxHashMap::default(),
            #[cfg(test)]
            refresh_cached_suite_status_calls: 0,
            slow_telemetry_dirty: AtomicBool::new(true),
            output_listeners: Vec::new(),
            remote_method_hook: None,
            telemetry_bridge: Arc::new(HostTelemetryBridge::new()),
        };

        host.register_builtin_commands();
        host.load_macros_and_delayed_gcodes()?;
        host.refresh_telemetry_metadata_and_snapshot(now, true);
        Ok(host)
    }

    /// Attach a [`Reactor`] to wire `[delayed_gcode]` timers and `[virtual_sdcard]` streaming.
    pub fn attach_reactor(host_arc: &Arc<Mutex<Self>>, reactor: &mut Reactor) {
        let waker = reactor.waker();
        let now = reactor.monotonic();

        // Register the virtual_sdcard step timer (initially disarmed at NEVER).
        let sd_host = Arc::clone(host_arc);
        let sd_timer = reactor.register_timer(NEVER, move |_, _| {
            let mut guard = sd_host.lock().unwrap();
            guard.step_virtual_sdcard()
        });

        let idle_wake = {
            let guard = host_arc.lock().unwrap();
            now + guard.idle_timeout_sec.max(0.001)
        };
        let idle_host = Arc::clone(host_arc);
        let idle_timer = reactor.register_timer(idle_wake, move |_, eventtime| {
            let mut guard = idle_host.lock().unwrap();
            guard.check_idle_timeout(eventtime)
        });

        let delayed_specs: Vec<(String, f64)> = {
            let mut guard = host_arc.lock().unwrap();
            guard.waker = Some(waker);
            guard.sdcard.timer_id = Some(sd_timer);
            guard.idle_timer_id = Some(idle_timer);
            guard
                .delayed_gcodes
                .values()
                .map(|d| (d.id_upper.clone(), d.initial_duration))
                .collect()
        };

        for (id_upper, init_dur) in delayed_specs {
            let dg_host = Arc::clone(host_arc);
            let id_for_cb = id_upper.clone();
            let wake = if init_dur > 0.0 {
                now + init_dur
            } else {
                NEVER
            };
            let tid = reactor.register_timer(wake, move |_, _| {
                let mut guard = dg_host.lock().unwrap();
                guard.fire_delayed_gcode(&id_for_cb);
                NEVER
            });
            let mut guard = host_arc.lock().unwrap();
            if let Some(entry) = guard.delayed_gcodes.get_mut(&id_upper) {
                entry.timer_id = Some(tid);
            }
        }
    }

    pub fn config(&self) -> &KlipperConfig {
        &self.config
    }

    pub fn config_mut(&mut self) -> &mut KlipperConfig {
        &mut self.config
    }

    pub fn state(&self) -> PrinterState {
        self.state
    }

    pub fn state_message(&self) -> &str {
        &self.state_message
    }

    pub fn telemetry_bridge(&self) -> Arc<HostTelemetryBridge> {
        Arc::clone(&self.telemetry_bridge)
    }

    pub fn heater_by_name(&self, name: &str) -> Option<Arc<Heater>> {
        self.hw
            .as_ref()
            .and_then(|hw| hw.heater_mgr.heaters.get(name).cloned())
    }

    pub fn steady_print_flow_at_print_time(&self, t_sample: f64) -> Option<(f64, f64, bool)> {
        self.hw
            .as_ref()
            .and_then(|hw| hw.toolhead.as_ref())
            .map(|th| th.steady_print_flow_at_print_time(t_sample))
    }

    /// Attach an in-process `k2busd` `BusController` before calling `assemble_hardware`
    /// so `K2MotorBus` / `K2Cfs` / `HarkSafety` execute directly in-memory with zero UDS I/O.
    pub fn set_inprocess_bus(&mut self, bus: Option<Arc<BusController<LazySerial>>>) {
        self.inprocess_bus = bus;
    }

    /// Refresh the `HostTelemetryBridge` wait-free `ArcSwap<FastTelemetrySnapshot>`
    /// (throttled to `>= 80 ms` unless `bypass_throttle == true`).
    ///
    /// When `!self.slow_telemetry_dirty`, only fixed-size typed Rust fields are copied into
    /// `FastTelemetrySnapshot` — zero `serde_json` serialization on `CPU1`!
    pub fn refresh_telemetry_snapshot(&self, now: f64, bypass_throttle: bool) {
        self.refresh_telemetry_inner(now, bypass_throttle, false);
    }

    fn is_fast_hotpath_object(name: &str) -> bool {
        matches!(
            name,
            "webhooks"
                | "system_stats"
                | "gcode_move"
                | "toolhead"
                | "motion_report"
                | "pause_resume"
                | "display_status"
                | "idle_timeout"
                | "print_stats"
                | "virtual_sdcard"
                | "hark_safety"
                | "hark_maintenance"
        )
    }

    fn refresh_telemetry_metadata_and_snapshot(&self, now: f64, force_full_metadata: bool) {
        self.refresh_telemetry_inner(now, force_full_metadata, force_full_metadata);
    }

    fn refresh_telemetry_inner(
        &self,
        now: f64,
        bypass_throttle: bool,
        force_full_metadata: bool,
    ) {
        let now_ns = crate::reactor::monotonic_ns();
        if !bypass_throttle {
            let prev_ns = self.telemetry_bridge.last_refresh_ns.load(Ordering::Acquire);
            if now_ns.saturating_sub(prev_ns) < 80_000_000 {
                return;
            }
        }
        self.telemetry_bridge
            .last_refresh_ns
            .store(now_ns, Ordering::Release);

        let prev = self.telemetry_bridge.fast_snap.load();
        let reuse_str = |existing: &Arc<str>, s: &str| -> Arc<str> {
            if &**existing == s {
                Arc::clone(existing)
            } else {
                Arc::from(s)
            }
        };
        let reuse_opt_str = |existing: &Option<Arc<str>>, s: Option<&str>| -> Option<Arc<str>> {
            match (existing, s) {
                (Some(ex), Some(cur)) if &**ex == cur => Some(Arc::clone(ex)),
                (_, Some(cur)) => Some(Arc::from(cur)),
                (_, None) => None,
            }
        };

        if force_full_metadata {
            if let Some(ref hw) = self.hw {
                let mut mcus = FxHashMap::default();
                for (k, m) in hw.registry.iter() {
                    mcus.insert(k.clone(), Arc::clone(m));
                }
                let mut heaters = FxHashMap::default();
                for (k, h) in &hw.heater_mgr.heaters {
                    heaters.insert(k.clone(), Arc::clone(h));
                }
                let mut passive_sensors = FxHashMap::default();
                for (k, s) in &hw.heater_mgr.passive_sensors {
                    passive_sensors.insert(k.clone(), Arc::clone(s));
                }
                let mut host_sensors = FxHashMap::default();
                for (k, hs) in &hw.heater_mgr.host_sensors {
                    host_sensors.insert(k.clone(), hs.clone());
                }
                let mut fans = FxHashMap::default();
                for (k, f) in &hw.fans {
                    fans.insert(k.clone(), Arc::clone(f));
                }
                let heater_fans = hw
                    .heater_fans
                    .iter()
                    .map(|hf| Arc::clone(&hf.fan))
                    .collect();
                self.telemetry_bridge.live_hw.store(Arc::new(Some(LiveTelemetryHandles {
                    heaters,
                    passive_sensors,
                    host_sensors,
                    fans,
                    heater_fans,
                    mcus,
                    inprocess_bus: self.inprocess_bus.clone(),
                })));
            } else {
                self.telemetry_bridge.live_hw.store(Arc::new(None));
            }
        }

        let slow_dirty = self.slow_telemetry_dirty.swap(false, Ordering::AcqRel);
        let slow_arc = if force_full_metadata || slow_dirty || prev.slow.objects_list.is_empty() {
            self.telemetry_bridge
                .cpu1_json_rebuilds
                .fetch_add(1, Ordering::Relaxed);
            let objs = self.list_objects();
            let help_map = if force_full_metadata || prev.slow.epoch == 0 {
                self.command_help_map()
            } else {
                prev.slow.help_map.clone()
            };
            let motion_steppers: Arc<[String]> = if let Some(ref hw) = self.hw {
                if let Some(ref th) = hw.toolhead {
                    let v: Vec<String> = th
                        .steppers
                        .iter()
                        .map(|s| s.name.clone())
                        .chain(th.extruder_stepper.iter().map(|e| e.name.clone()))
                        .collect();
                    Arc::from(v)
                } else {
                    Arc::from([])
                }
            } else {
                Arc::from([])
            };
            let mut objects = FxHashMap::default();
            for name in &objs {
                if Self::is_fast_hotpath_object(name)
                    || self.extra_status_providers.contains_key(name)
                {
                    continue;
                }
                if let Some(val) = self.query_object_status(name, now) {
                    objects.insert(name.clone(), val);
                }
            }
            let epoch = self
                .telemetry_bridge
                .next_slow_epoch
                .fetch_add(1, Ordering::AcqRel);
            Arc::new(SlowTelemetrySnapshot {
                epoch,
                objects_list: objs,
                help_map,
                motion_steppers,
                objects,
                extra_providers: self.extra_status_providers.clone(),
            })
        } else {
            Arc::clone(&prev.slow)
        };

        let live_pos = self.live_toolhead_position();
        let (
            pt,
            est_pt,
            homed_mask,
            stalls,
            ext_pa,
            ext_st,
            ext_pa_exp,
            ext_pa_vc,
            ext_pa_sync,
            ext_pa_fast_st,
            ext_pa_slow_st,
            ext_pa_slow_w,
            ext_pa_ve_lead,
            ext_time_offset,
            ext_droop,
            ext_max_flow,
        ) = if let Some(ref hw) = self.hw {
            if let Some(ref th) = hw.toolhead {
                let mut mask = 0u8;
                if th.homed_axes[0] {
                    mask |= 1;
                }
                if th.homed_axes[1] {
                    mask |= 2;
                }
                if th.homed_axes[2] {
                    mask |= 4;
                }
                let (pa, st, exp, vc, sync, fast_st, slow_st, slow_w, ve_lead, t_off, droop, mf) = th
                    .extruder_cfg
                    .as_ref()
                    .map(|ec| {
                        (
                            ec.pressure_advance,
                            ec.pressure_advance_smooth_time,
                            ec.pa_exponent,
                            ec.pa_ref_velocity,
                            ec.pa_shaper_sync,
                            ec.pa_fast_smooth_time,
                            ec.pa_slow_smooth_time,
                            ec.pa_slow_weight,
                            ec.pa_ve_lead,
                            ec.time_offset,
                            ec.flow_droop_beta,
                            ec.max_flow,
                        )
                    })
                    .unwrap_or((
                        0.038, 0.06, 1.0, 2.0, true, 0.0, 0.095, 0.0, 0.0, 0.0, 0.0, 0.0,
                    ));
                (
                    th.print_time(),
                    th.primary_mcu
                        .estimated_print_time(k2chelper::get_monotonic()),
                    mask,
                    th.stalls,
                    pa,
                    st,
                    exp,
                    vc,
                    sync,
                    fast_st,
                    slow_st,
                    slow_w,
                    ve_lead,
                    t_off,
                    droop,
                    mf,
                )
            } else {
                (
                    now, now, 0u8, 0u64, 0.038, 0.06, 1.0, 2.0, true, 0.0, 0.095, 0.0, 0.0, 0.0,
                    0.0, 0.0,
                )
            }
        } else {
            (
                now, now, 0u8, 0u64, 0.04, 0.04, 1.0, 2.0, true, 0.0, 0.095, 0.0, 0.0, 0.0, 0.0,
                0.0,
            )
        };

        let exclude_cur_raw: Option<&str> = self
            .hw
            .as_ref()
            .and_then(|hw| hw.toolhead.as_ref())
            .and_then(|th| th.exclude_object.current_object.as_deref());

        let idle_state = if self.print_stats.state == "printing" {
            "Printing"
        } else if self.idle_expired || (now - self.last_activity_time) >= self.idle_timeout_sec {
            "Idle"
        } else {
            "Ready"
        };
        let (_, print_dur) = self.print_stats.durations(now);

        let sd_path_arc = match (&self.sdcard.full_path, &prev.virtual_sdcard.file_path) {
            (None, _) => None,
            (Some(p), Some(ex)) if !force_full_metadata && p.to_str() == Some(&**ex) => {
                Some(Arc::clone(ex))
            }
            (Some(p), _) => Some(Arc::from(p.display().to_string().as_str())),
        };

        let (virtual_heaters, virtual_fans) = if self.hw.is_none() {
            let vh: Vec<(String, f64, f64, f64)> = self
                .heaters
                .iter()
                .map(|(k, h)| (k.clone(), h.temperature, h.target, h.power))
                .collect();
            let vf: Vec<(String, f64)> = self.fans.iter().map(|(k, &v)| (k.clone(), v)).collect();
            (Some(Arc::new(vh)), Some(Arc::new(vf)))
        } else {
            (None, None)
        };

        let (safety_snap, maint_snap) = if let Some(ref suite) = self.suite {
            let s_cur = suite.safety.fast_snapshot();
            let s_arc = match prev.safety {
                Some(ref ps) if **ps == s_cur => Arc::clone(ps),
                _ => Arc::new(s_cur),
            };
            let m_cur = suite.maintenance.fast_snapshot();
            let m_arc = match prev.maintenance {
                Some(ref pm) if **pm == m_cur => Arc::clone(pm),
                _ => Arc::new(m_cur),
            };
            (Some(s_arc), Some(m_arc))
        } else {
            (prev.safety.clone(), prev.maintenance.clone())
        };

        let seq = self
            .telemetry_bridge
            .next_seq
            .fetch_add(1, Ordering::AcqRel);
        let next_fast = FastTelemetrySnapshot {
            seq,
            eventtime: now,
            state: self.state,
            state_message: reuse_str(&prev.state_message, &self.state_message),
            thermal_sanity_warning: reuse_opt_str(
                &prev.thermal_sanity_warning,
                self.thermal_sanity_warning.as_deref(),
            ),
            gcode_move: GCodeMoveFastSnap {
                speed_factor: self.gcode_move.speed_factor,
                speed: self.gcode_move.speed,
                extrude_factor: self.gcode_move.extrude_factor,
                absolute_coordinates: self.gcode_move.absolute_coordinates,
                absolute_extrude: self.gcode_move.absolute_extrude,
                homing_origin: self.gcode_move.homing_origin,
                position: live_pos,
                gcode_position: self.gcode_move.gcode_position,
            },
            toolhead: ToolheadFastSnap {
                homed_axes_mask: homed_mask,
                print_time: pt,
                estimated_print_time: est_pt,
                stalls,
                position: live_pos,
                max_velocity: self.gcode_move.max_velocity,
                max_accel: self.gcode_move.max_accel,
                minimum_cruise_ratio: self.gcode_move.minimum_cruise_ratio,
                square_corner_velocity: self.gcode_move.square_corner_velocity,
                max_jerk: self.gcode_move.max_jerk,
                axis_minimum: self.gcode_move.axis_minimum,
                axis_maximum: self.gcode_move.axis_maximum,
                extruder_pa: ext_pa,
                extruder_smooth_time: ext_st,
                extruder_pa_exponent: ext_pa_exp,
                extruder_pa_ref_velocity: ext_pa_vc,
                extruder_pa_shaper_sync: ext_pa_sync,
                extruder_pa_fast_smooth_time: ext_pa_fast_st,
                extruder_pa_slow_smooth_time: ext_pa_slow_st,
                extruder_pa_slow_weight: ext_pa_slow_w,
                extruder_pa_ve_lead: ext_pa_ve_lead,
                extruder_time_offset: ext_time_offset,
                extruder_flow_droop_beta: ext_droop,
                extruder_max_flow: ext_max_flow,
            },
            pause_resume_is_paused: self.is_paused,
            display_progress: self.display_progress,
            display_message: reuse_opt_str(
                &prev.display_message,
                self.display_message.as_deref(),
            ),
            idle_state,
            idle_printing_time: print_dur,
            idle_timeout_sec: self.idle_timeout_sec,
            print_stats: PrintStatsFastSnap {
                filename: reuse_str(&prev.print_stats.filename, &self.print_stats.filename),
                start_time: self.print_stats.start_time,
                total_duration_frozen: self.print_stats.total_duration_frozen,
                print_start_time: self.print_stats.print_start_time,
                print_duration_frozen: self.print_stats.print_duration_frozen,
                pause_accum: self.print_stats.pause_accum,
                last_pause_time: self.print_stats.last_pause_time,
                filament_used: self.print_stats.filament_used,
                state: reuse_str(&prev.print_stats.state, &self.print_stats.state),
                message: reuse_str(&prev.print_stats.message, &self.print_stats.message),
                total_layer: self.print_stats.total_layer,
                current_layer: self.print_stats.current_layer,
            },
            virtual_sdcard: VirtualSdcardFastSnap {
                file_path: sd_path_arc,
                progress: self.sdcard.progress(),
                is_active: self.sdcard.is_active,
                file_position: self.sdcard.file_position,
                file_size: self.sdcard.file_size,
            },
            exclude_current_object: reuse_opt_str(&prev.exclude_current_object, exclude_cur_raw),
            virtual_heaters,
            virtual_fans,
            safety: safety_snap,
            maintenance: maint_snap,
            slow: slow_arc,
        };
        self.telemetry_bridge.fast_snap.store(Arc::new(next_fast));
        self.telemetry_bridge.notify_telemetry_waiters();
    }

    pub fn restart_requested(&self) -> Option<&'static str> {
        self.restart_requested
            .or_else(|| self.telemetry_bridge.restart_requested())
    }

    pub fn set_ready(&mut self) {
        self.state = PrinterState::Ready;
        self.state_message = "Printer is ready".to_string();
        self.telemetry_bridge
            .estop_requested
            .store(false, Ordering::Release);
        self.telemetry_bridge.clear_cancel_wait();
        self.refresh_telemetry_metadata_and_snapshot(monotonic_sec(), true);
    }

    pub fn set_error(&mut self, message: impl Into<String>) {
        self.state = PrinterState::Error;
        self.state_message = message.into();
        self.refresh_telemetry_metadata_and_snapshot(monotonic_sec(), true);
    }

    pub fn trigger_emergency_stop(&mut self, reason: &str) {
        let now = monotonic_sec();
        self.state = PrinterState::Shutdown;
        self.state_message = if reason.is_empty() {
            "Shutdown due to webhooks/M112 request".to_string()
        } else {
            reason.to_string()
        };
        if let Some(ref mut hw) = self.hw {
            hw.heater_mgr.turn_off_all_heaters();
            hw.registry.emergency_stop_all();
        }
        if self.sdcard.is_active {
            self.sdcard.is_active = false;
            self.print_stats.note_error(&self.state_message, now);
        }
        self.telemetry_bridge
            .estop_requested
            .store(true, Ordering::Release);
        self.telemetry_bridge
            .cancel_wait_requested
            .store(true, Ordering::Release);
        self.refresh_telemetry_metadata_and_snapshot(now, true);
        self.emit_output(&format!("!! {}", self.state_message));
        if let Some(ref waker) = self.waker {
            waker.wake();
        }
    }

    pub fn request_restart(&mut self, kind: &'static str) {
        self.restart_requested = Some(kind);
        self.telemetry_bridge.request_restart_lockfree(kind);
        self.emit_output(&format!("// Requested {}", kind));
        if let Some(ref waker) = self.waker {
            waker.wake();
        }
    }

    pub fn add_output_listener(&mut self, listener: OutputListener) {
        self.output_listeners.push(listener);
    }

    pub fn set_remote_method_hook(&mut self, hook: RemoteMethodHook) {
        self.remote_method_hook = Some(hook);
    }

    pub fn register_status_object(&mut self, name: impl Into<String>, provider: StatusProvider) {
        self.extra_status_providers.insert(name.into(), provider);
        self.slow_telemetry_dirty.store(true, Ordering::Release);
    }

    /// Register a G-code command handler with optional help description.
    ///
    /// If a `[gcode_macro <name>]` already wrapped `<name>` with `rename_existing: <base_name>`,
    /// late registrations (such as Wave 2 motion/driver handlers) install seamlessly under
    /// `<base_name>` while keeping the user/config macro wrapper active at `<name>`.
    pub fn register_command<F>(&mut self, name: &str, help: impl Into<String>, handler: F)
    where
        F: Fn(&mut GCodeHost, &GCodeCommand) -> Result<(), GCodeError> + Send + Sync + 'static,
    {
        let upper = name.to_ascii_uppercase();
        if let Some(renamed_base) = self.macro_renames.get(&upper).cloned() {
            self.insert_command_direct(&renamed_base, help, handler);
            return;
        }
        if self.macros.contains_key(&upper) {
            // Keep explicit `[gcode_macro]` override active when `rename_existing` was not set.
            return;
        }
        self.insert_command_direct(&upper, help, handler);
    }

    fn insert_command_direct<F>(&mut self, upper_name: &str, help: impl Into<String>, handler: F)
    where
        F: Fn(&mut GCodeHost, &GCodeCommand) -> Result<(), GCodeError> + Send + Sync + 'static,
    {
        self.commands.insert(
            upper_name.to_string(),
            RegisteredCommand {
                help: help.into(),
                handler: Arc::new(handler),
            },
        );
    }

    /// Register a Klipper mux G-code command (`cmd`, `key`, `value`).
    pub fn register_mux_command<F>(
        &mut self,
        cmd: &str,
        key: &str,
        value: &str,
        help: impl Into<String>,
        handler: F,
    ) where
        F: Fn(&mut GCodeHost, &GCodeCommand) -> Result<(), GCodeError> + Send + Sync + 'static,
    {
        let cmd_u = cmd.to_ascii_uppercase();
        let key_u = key.to_ascii_uppercase();
        let val_u = value.to_ascii_uppercase();

        if !self.mux_keys.contains_key(&cmd_u) {
            self.mux_keys.insert(cmd_u.clone(), key_u.clone());
            let key_for_closure = key_u.clone();
            let cmd_for_closure = cmd_u.clone();
            self.register_command(&cmd_u, help, move |host, gcmd| {
                let raw_val = gcmd.get_str(&key_for_closure)?.to_ascii_uppercase();
                let mux_fn = host
                    .mux_commands
                    .get(&(
                        cmd_for_closure.clone(),
                        key_for_closure.clone(),
                        raw_val.clone(),
                    ))
                    .cloned()
                    .ok_or_else(|| {
                        GCodeError::new(format!(
                            "Unknown {}={} value on {}",
                            key_for_closure, raw_val, cmd_for_closure
                        ))
                    })?;
                mux_fn(host, gcmd)
            });
        }
        self.mux_commands
            .insert((cmd_u, key_u, val_u), Arc::new(handler));
    }

    /// Rename an existing registered command (used by `[gcode_macro]` `rename_existing`).
    pub fn rename_command(&mut self, old_name: &str, new_name: &str) -> bool {
        let old_u = old_name.to_ascii_uppercase();
        if let Some(existing) = self.commands.remove(&old_u) {
            self.commands.insert(new_name.to_ascii_uppercase(), existing);
            true
        } else {
            false
        }
    }

    /// Map of `{ "CMD": "Help description" }` for `gcode/help` and `HELP`.
    pub fn command_help_map(&self) -> JsonValue {
        let mut names: Vec<&String> = self.commands.keys().collect();
        names.sort();
        let mut map = JsonMap::new();
        for name in names {
            if let Some(cmd) = self.commands.get(name) {
                if !cmd.help.is_empty() {
                    map.insert(name.clone(), JsonValue::String(cmd.help.clone()));
                }
            }
        }
        JsonValue::Object(map)
    }

    pub fn emit_output(&self, line: &str) {
        for listener in &self.output_listeners {
            listener(line);
        }
    }

    pub fn respond_info(&self, msg: &str) {
        for line in msg.split('\n') {
            self.emit_output(&format!("// {}", line));
        }
    }

    pub fn respond_error(&self, msg: &str) {
        self.emit_output(&format!("!! {}", msg));
    }

    /// Execute a multi-line G-code script synchronously.
    pub fn run_script(&mut self, script: &str) -> Result<(), GCodeError> {
        if !self.in_idle_gcode && !self.in_delayed_gcode {
            let now = monotonic_sec();
            self.last_activity_time = now;
            self.idle_expired = false;
            self.arm_idle_timer(now + self.idle_timeout_sec);
            if self.cpu_idle_governor_active {
                self.set_cpu_governor_idle(false);
            }
            if self.wifi_power_save_active {
                self.set_wifi_power_save(false);
            }
            if self.sys_led_idle_active {
                self.set_sys_led_idle(false);
            }
            if self.busd_monitor_idle_active {
                self.set_busd_monitor_idle(false);
            }
        }
        for raw_line in script.split('\n') {
            let Some(gcmd) = parse_gcode_line(raw_line)? else {
                continue;
            };
            if let Err(err) = self.dispatch_command(&gcmd) {
                if let Some(shut_msg) = self.check_and_propagate_mcu_shutdown() {
                    let final_err = if err.0.contains(&shut_msg) {
                        err
                    } else {
                        GCodeError::new(shut_msg)
                    };
                    return Err(final_err);
                }
                if err.0.contains("steppersyncmgr_gen_steps") {
                    self.trigger_emergency_stop(&err.0);
                    return Err(err);
                }
                self.respond_error(&err.0);
                return Err(err);
            }
        }
        if self.active_macro_stack.is_empty() && !self.sdcard.cmd_from_sd {
            if !self.sdcard.is_active {
                self.flush_pending_motion();
                self.refresh_telemetry_snapshot(monotonic_sec(), true);
            } else {
                // Never force a `v = 0` lookahead flush (`flush_pending_motion`) when a background
                // `[delayed_gcode]` timer (e.g. `_CHAMBER_FAN_LOOP` every 10 s) or Moonraker RPC
                // runs during continuous `virtual_sdcard` streaming.
                self.refresh_telemetry_snapshot(monotonic_sec(), false);
            }
        }
        Ok(())
    }

    fn flush_pending_motion(&mut self) {
        if let Some(ref mut hw) = self.hw {
            if let Some(ref mut th) = hw.toolhead {
                let _ = th.flush_step_generation();
                self.gcode_move.position = th.position();
            }
        }
    }

    fn arm_idle_timer(&self, waketime: f64) {
        if let (Some(tid), Some(ref waker)) = (self.idle_timer_id, &self.waker) {
            waker.send_async(move |reactor, _| {
                reactor.update_timer(tid, waketime);
            });
        }
    }

    /// Switch the Linux cpufreq governor and frequency cap on the host SoC (e.g. Allwinner T113-i:
    /// idle caps `scaling_max_freq` to `cpuinfo_min_freq` (`480 MHz @ 0.90 V`) so `SCHED_FIFO` RT
    /// wakeups cannot pin `schedutil` at `1200 MHz`, while active mode restores `cpuinfo_max_freq`
    /// (`1200 MHz @ 1.10 V`) under `performance` for zero PLL-reparenting jitter).
    /// Gracefully no-ops on hosts without writable sysfs cpufreq.
    pub fn set_cpu_governor_idle(&mut self, idle: bool) -> bool {
        if self.cpufreq_supported == Some(false) {
            return false;
        }
        let avail_path = self.cpufreq_policy_dir.join("scaling_available_governors");
        let gov_path = self.cpufreq_policy_dir.join("scaling_governor");
        let Ok(avail) = std::fs::read_to_string(&avail_path) else {
            self.cpufreq_supported = Some(false);
            return false;
        };
        let target = if idle {
            if avail.split_whitespace().any(|g| g == "powersave") {
                "powersave"
            } else if avail.split_whitespace().any(|g| g == "schedutil") {
                "schedutil"
            } else {
                return false;
            }
        } else if avail.split_whitespace().any(|g| g == "performance") {
            "performance"
        } else {
            return false;
        };

        let max_freq_path = self.cpufreq_policy_dir.join("scaling_max_freq");
        if !idle {
            // Restore full clock ceiling BEFORE switching to `performance`.
            if let Ok(max_khz) =
                std::fs::read_to_string(self.cpufreq_policy_dir.join("cpuinfo_max_freq"))
            {
                let trimmed = max_khz.trim();
                if !trimmed.is_empty() {
                    let _ = std::fs::write(&max_freq_path, trimmed);
                }
            }
        }

        match std::fs::write(&gov_path, target) {
            Ok(()) => {
                if idle {
                    // Cap `scaling_max_freq` to `cpuinfo_min_freq` so `SCHED_FIFO` threads waking
                    // `~100-330x/s` cannot spike `schedutil` back to `1200 MHz`.
                    if let Ok(min_khz) =
                        std::fs::read_to_string(self.cpufreq_policy_dir.join("cpuinfo_min_freq"))
                    {
                        let trimmed = min_khz.trim();
                        if !trimmed.is_empty() {
                            let _ = std::fs::write(&max_freq_path, trimmed);
                        }
                    }
                }
                self.cpufreq_supported = Some(true);
                self.cpu_idle_governor_active = idle;
                true
            }
            Err(_) => {
                self.cpufreq_supported = Some(false);
                false
            }
        }
    }

    /// Toggle 802.11 Wi-Fi power save (`iw dev <iface> set power_save on|off`) on a detached
    /// `CPU0` thread. Gracefully no-ops when the interface or `iw` binary is absent.
    pub fn set_wifi_power_save(&mut self, idle: bool) -> bool {
        if !self.wifi_sysfs_dir.join(&self.wifi_iface).exists() {
            self.wifi_power_save_active = false;
            return false;
        }
        if self.wifi_power_save_active == idle {
            return true;
        }
        self.wifi_power_save_active = idle;
        let iface = self.wifi_iface.clone();
        let mode = if idle { "on" } else { "off" };
        let _ = std::thread::Builder::new()
            .name("k2-wifi-ps".to_string())
            .spawn(move || {
                crate::reactor::pin_thread_sched_other_on_cpu(0);
                let _ = std::process::Command::new("iw")
                    .args(["dev", &iface, "set", "power_save", mode])
                    .stdin(std::process::Stdio::null())
                    .stdout(std::process::Stdio::null())
                    .stderr(std::process::Stdio::null())
                    .status();
            });
        true
    }

    /// Toggle `sys-led` (`PG6`) heartbeat trigger (`"none"` during idle standby, `"heartbeat"` active).
    /// Gracefully no-ops when the sysfs LED trigger file is absent or read-only.
    pub fn set_sys_led_idle(&mut self, idle: bool) -> bool {
        if !self.sys_led_trigger_path.exists() {
            self.sys_led_idle_active = false;
            return false;
        }
        if self.sys_led_idle_active == idle {
            return true;
        }
        let trigger = if idle { "none\n" } else { "heartbeat\n" };
        if std::fs::write(&self.sys_led_trigger_path, trigger).is_ok() {
            self.sys_led_idle_active = idle;
            true
        } else {
            false
        }
    }

    /// Throttle `k2busd` background RS-485 monitor during deep idle standby (`fault_interval_ms=0`,
    /// `temp_interval_ms>=60000`) to stop waking idle FOC drives every 3 s, restoring full configured
    /// intervals immediately on wake or whenever heaters/printing are active.
    pub fn set_busd_monitor_idle(&mut self, idle: bool) -> bool {
        let target = idle && self.is_deep_idle_standby();
        if self.busd_monitor_idle_active == target {
            return false;
        }
        let (Some(suite), Some(transport)) = (&mut self.suite, &mut self.bus_transport) else {
            self.busd_monitor_idle_active = false;
            return false;
        };
        let ok = suite
            .motor_bus
            .set_busd_monitor_idle(transport.as_mut(), target);
        self.busd_monitor_idle_active = target;
        ok
    }

    /// True when the printer is in idle-governor standby with no print, SD stream, homing, or
    /// active heater targets (`> 0.0`), allowing reactor background timers to coalesce.
    pub fn is_deep_idle_standby(&self) -> bool {
        if !self.cpu_idle_governor_active
            || self.state != PrinterState::Ready
            || self.print_stats.state == "printing"
            || self.sdcard.is_active
        {
            return false;
        }
        if let Some(ref hw) = self.hw {
            if hw
                .toolhead
                .as_ref()
                .is_some_and(|th| th.is_homing_active())
            {
                return false;
            }
            if hw.heater_mgr.heaters.values().any(|h| h.get_temp().1 > 0.0) {
                return false;
            }
        }
        if self.heaters.values().any(|h| h.target > 0.0) {
            return false;
        }
        true
    }

    fn read_cpu_governor_status(&self) -> Option<(String, Option<u64>)> {
        let gov = std::fs::read_to_string(self.cpufreq_policy_dir.join("scaling_governor"))
            .ok()?
            .trim()
            .to_string();
        let mhz = std::fs::read_to_string(self.cpufreq_policy_dir.join("scaling_cur_freq"))
            .ok()
            .and_then(|s| s.trim().parse::<u64>().ok())
            .map(|khz| khz / 1000);
        Some((gov, mhz))
    }

    /// Evaluate `[idle_timeout]` expiration at `now`, firing `[idle_timeout] gcode:` once when due
    /// and returning the next monotonic waketime for the reactor timer.
    pub fn check_idle_timeout(&mut self, now: f64) -> f64 {
        if self.state != PrinterState::Ready {
            return now + self.idle_timeout_sec.max(0.1);
        }
        if self.print_stats.state == "printing" || self.sdcard.is_active {
            self.last_activity_time = now;
            self.idle_expired = false;
            if self.cpu_idle_governor_active {
                self.set_cpu_governor_idle(false);
            }
            if self.wifi_power_save_active {
                self.set_wifi_power_save(false);
            }
            if self.sys_led_idle_active {
                self.set_sys_led_idle(false);
            }
            if self.busd_monitor_idle_active {
                self.set_busd_monitor_idle(false);
            }
            return now + self.idle_timeout_sec.max(0.1);
        }
        let elapsed = now - self.last_activity_time;
        if elapsed + 1e-6 < self.idle_timeout_sec {
            return now + (self.idle_timeout_sec - elapsed).max(0.01);
        }
        if !self.idle_expired {
            self.idle_expired = true;
            let enter_cpu_idle = self.print_stats.state != "paused";
            let mut actions = HostActions::new();
            let rendered_res = {
                let resolver = HostPrinterResolver { host: self, now };
                let mut eval_ctx = EvalContext::new_lazy(
                    &resolver,
                    TemplateValue::dict(Vec::new()),
                    "",
                    &mut actions,
                );
                self.idle_timeout_template.render(&mut eval_ctx)
            };
            for out_line in &actions.outputs {
                self.emit_output(out_line);
            }
            if let Some(ref hook) = self.remote_method_hook {
                for (method, kwargs_json) in &actions.remote_calls {
                    hook(method, kwargs_json);
                }
            }
            if let Some(estop_reason) = actions.estop_msg {
                self.trigger_emergency_stop(&estop_reason);
                return NEVER;
            }
            match rendered_res {
                Ok(script) => {
                    self.in_idle_gcode = true;
                    let _ = self.run_script(&script);
                    self.in_idle_gcode = false;
                }
                Err(err) => {
                    self.respond_error(&err.to_string());
                }
            }
            if enter_cpu_idle {
                self.set_cpu_governor_idle(true);
                self.set_wifi_power_save(true);
                self.set_sys_led_idle(true);
                self.set_busd_monitor_idle(true);
            }
        }
        NEVER
    }

    fn is_fast_only_builtin_command(cmd_upper: &str) -> bool {
        matches!(
            cmd_upper,
            "G0"
                | "G1"
                | "G2"
                | "G3"
                | "G4"
                | "G90"
                | "G91"
                | "G92"
                | "M82"
                | "M83"
                | "M104"
                | "M105"
                | "M106"
                | "M107"
                | "M109"
                | "M114"
                | "M115"
                | "M117"
                | "M118"
                | "M140"
                | "M190"
                | "M204"
                | "M220"
                | "M221"
                | "M27"
                | "M400"
                | "M73"
                | "RESPOND"
                | "ECHO"
                | "SET_DISPLAY_TEXT"
                | "SET_PRINT_STATS_INFO"
                | "SET_VELOCITY_LIMIT"
                | "SET_PRESSURE_ADVANCE"
                | "SET_HEATER_TEMPERATURE"
                | "TEMPERATURE_WAIT"
                | "EXCLUDE_OBJECT_START"
                | "EXCLUDE_OBJECT_END"
        )
    }

    fn dispatch_command(&mut self, gcmd: &GCodeCommand) -> Result<(), GCodeError> {
        // M112 emergency stop is always honored regardless of state!
        if gcmd.command == "M112" {
            self.trigger_emergency_stop("Shutdown due to M112 command");
            return Ok(());
        }
        if matches!(self.state, PrinterState::Shutdown | PrinterState::Error)
            && !matches!(
                gcmd.command.as_str(),
                "FIRMWARE_RESTART" | "RESTART" | "STATUS" | "HELP"
            )
        {
            let prefix = if self.state == PrinterState::Shutdown {
                "Printer is shutdown"
            } else {
                "Printer is not ready"
            };
            return Err(GCodeError::new(format!("{}: {}", prefix, self.state_message)));
        }

        // Macro wrapper expansion evaluates inner commands through `dispatch_command`; only
        // non-fast leaf commands need to invalidate `SlowTelemetrySnapshot`. Marking dirty
        // AFTER `handler` completes ensures mid-command wait/homing refreshes never clear it
        // before final command state (`k2_z_align`, `z_tilt`, `bed_mesh`, etc.) is stored.
        let is_slow_dirty_cmd = !self.macros.contains_key(&gcmd.command)
            && !Self::is_fast_only_builtin_command(&gcmd.command);

        let handler = self
            .commands
            .get(&gcmd.command)
            .map(|c| Arc::clone(&c.handler))
            .ok_or_else(|| GCodeError::new(format!("Unknown command:\"{}\"", gcmd.command)))?;

        let res = handler(self, gcmd);
        if is_slow_dirty_cmd {
            self.slow_telemetry_dirty.store(true, Ordering::Release);
        }
        res
    }

    /// List all queryable status object names (`objects/list`).
    pub fn list_objects(&self) -> Vec<String> {
        let mut objs = vec![
            "webhooks".to_string(),
            "configfile".to_string(),
            "gcode_move".to_string(),
            "toolhead".to_string(),
            "pause_resume".to_string(),
            "display_status".to_string(),
            "idle_timeout".to_string(),
            "print_stats".to_string(),
            "virtual_sdcard".to_string(),
            "motion_report".to_string(),
            "system_stats".to_string(),
        ];
        if let Some(ref hw) = self.hw {
            objs.push("heaters".to_string());
            objs.push("query_endstops".to_string());
            objs.push("stepper_enable".to_string());
            for mcu_name in hw.registry.iter().map(|(n, _)| n.as_str()) {
                if mcu_name == "mcu" {
                    objs.push("mcu".to_string());
                } else {
                    objs.push(format!("mcu {}", mcu_name));
                }
            }
            for h in hw.heater_mgr.heaters.keys() {
                objs.push(h.clone());
            }
            for s in hw.heater_mgr.passive_sensors.keys() {
                objs.push(s.clone());
            }
            for hs in hw.heater_mgr.host_sensors.keys() {
                objs.push(hs.clone());
            }
            for f in hw.fans.keys() {
                objs.push(f.clone());
            }
            for p in hw.output_pins.keys() {
                objs.push(p.clone());
            }
            for fs_name in hw.filament_sensors.keys() {
                objs.push(fs_name.clone());
            }
            if hw.toolhead.is_some() {
                if self.config.has_section("bed_mesh") {
                    objs.push("bed_mesh".to_string());
                }
                if self.config.has_section("exclude_object") {
                    objs.push("exclude_object".to_string());
                }
                if self.config.has_section("firmware_retraction") {
                    objs.push("firmware_retraction".to_string());
                }
                if self.config.has_section("input_shaper") {
                    objs.push("input_shaper".to_string());
                }
            }
            if hw.z_tilt.is_some() {
                objs.push("z_tilt".to_string());
            }
            if hw.screws_tilt.is_some() {
                objs.push("screws_tilt_adjust".to_string());
            }
            if hw.prtouch.is_some() {
                objs.push("probe".to_string());
                objs.push("prtouch_mainline".to_string());
                objs.push("prtouch_v3".to_string());
            }
            if hw.z_align.is_some() {
                objs.push("k2_z_align".to_string());
            }
            if hw.lis2dw.is_some() {
                objs.push("lis2dw_k2".to_string());
            }
            if self.config.has_section("pa_pressure_log") {
                objs.push("pa_pressure_log".to_string());
            }
            if hw.nozzle_cam.is_some() {
                objs.push("k2_nozzle_cam".to_string());
            }
            if hw.belt_tension.is_some() {
                objs.push("k2_belt_tension".to_string());
            }
            if hw.side_rfid.is_some() {
                objs.push("k2_side_rfid".to_string());
            }
            objs.push("extrusion_health".to_string());
            objs.push("mechanical_health".to_string());
            objs.push("foc_autotune".to_string());
        }
        for h in self.heaters.keys() {
            objs.push(h.clone());
        }
        for f in self.fans.keys() {
            objs.push(f.clone());
        }
        for p in self.pins.keys() {
            objs.push(p.clone());
        }
        if let Some(ref suite) = self.suite {
            let view = LiveHostAdapterView(self);
            for k in suite.all_statuses(&view).into_keys() {
                objs.push(k);
            }
        } else {
            for k in self.cached_suite_statuses.keys() {
                objs.push(k.clone());
            }
        }
        for m in self.macros.values() {
            objs.push(m.section_name.clone());
        }
        for d in self.delayed_gcodes.values() {
            objs.push(d.section_name.clone());
        }
        for extra in self.extra_status_providers.keys() {
            if !objs.contains(extra) {
                objs.push(extra.clone());
            }
        }
        objs.sort();
        objs.dedup();
        objs
    }

    /// Query status for a single object name (`None` if object does not exist).
    pub fn query_object_status(&self, object_name: &str, now: f64) -> Option<JsonValue> {
        if let Some(provider) = self.extra_status_providers.get(object_name) {
            return Some(provider());
        }
        match object_name {
            "webhooks" => Some(json!({
                "state": self.state.as_str(),
                "state_message": self.state_message,
                "can_force_stop_homing": true,
                "thermal_sanity_warning": self.thermal_sanity_warning,
            })),
            "configfile" => Some(self.config.get_status()),
            "gcode_move" => Some(json!({
                "speed_factor": self.gcode_move.speed_factor,
                "speed": self.gcode_move.speed,
                "extrude_factor": self.gcode_move.extrude_factor,
                "absolute_coordinates": self.gcode_move.absolute_coordinates,
                "absolute_extrude": self.gcode_move.absolute_extrude,
                "homing_origin": self.gcode_move.homing_origin,
                "position": self.live_toolhead_position(),
                "gcode_position": self.gcode_move.gcode_position,
            })),
            "toolhead" => {
                let (pt, est_pt, pos, homed) = self.live_toolhead_timing_and_pos(now);
                let stalls = self
                    .hw
                    .as_ref()
                    .and_then(|h| h.toolhead.as_ref())
                    .map(|t| t.stalls)
                    .unwrap_or(0);
                Some(json!({
                    "homed_axes": homed,
                    "print_time": pt,
                    "stalls": stalls,
                    "estimated_print_time": est_pt,
                    "extruder": "extruder",
                    "position": pos,
                    "max_velocity": self.gcode_move.max_velocity,
                    "max_accel": self.gcode_move.max_accel,
                    "minimum_cruise_ratio": self.gcode_move.minimum_cruise_ratio,
                    "square_corner_velocity": self.gcode_move.square_corner_velocity,
                    "max_jerk": self.gcode_move.max_jerk,
                    "axis_minimum": self.gcode_move.axis_minimum,
                    "axis_maximum": self.gcode_move.axis_maximum,
                }))
            }
            "motion_report" => {
                let pos = self.live_toolhead_position();
                let steppers: Vec<String> = if let Some(ref hw) = self.hw {
                    if let Some(ref th) = hw.toolhead {
                        th.steppers
                            .iter()
                            .map(|s| s.name.clone())
                            .chain(th.extruder_stepper.iter().map(|e| e.name.clone()))
                            .collect()
                    } else {
                        Vec::new()
                    }
                } else {
                    Vec::new()
                };
                Some(json!({
                    "live_position": pos,
                    "live_velocity": 0.0,
                    "live_extruder_velocity": 0.0,
                    "steppers": steppers,
                    "trapq": ["toolhead", "extruder"],
                }))
            }
            "system_stats" => Some(read_live_system_stats()),
            "pause_resume" => Some(json!({
                "is_paused": self.is_paused,
            })),
            "display_status" => Some(json!({
                "progress": self.display_progress,
                "message": self.display_message,
            })),
            "idle_timeout" => {
                let idle_state = if self.print_stats.state == "printing" {
                    "Printing"
                } else if self.idle_expired
                    || (now - self.last_activity_time) >= self.idle_timeout_sec
                {
                    "Idle"
                } else {
                    "Ready"
                };
                let (_, print_dur) = self.print_stats.durations(now);
                Some(json!({
                    "state": idle_state,
                    "printing_time": print_dur,
                    "idle_timeout": self.idle_timeout_sec,
                }))
            }
            "print_stats" => Some(self.print_stats.to_json(now)),
            "virtual_sdcard" => Some(self.sdcard.to_json()),
            _ => {
                if let Some(val) = self.query_hardware_or_suite_status(object_name) {
                    return Some(val);
                }
                if let Some(h) = self.heaters.get(object_name) {
                    let mut obj = json!({
                        "temperature": h.temperature,
                        "target": h.target,
                        "power": h.power,
                    });
                    if object_name == "extruder" {
                        obj["can_extrude"] =
                            JsonValue::Bool(h.temperature >= 170.0 || h.target == 0.0);
                        obj["pressure_advance"] = json!(0.04);
                        obj["smooth_time"] = json!(0.04);
                    }
                    return Some(obj);
                }
                if let Some(&spd) = self.fans.get(object_name) {
                    return Some(json!({ "speed": spd, "rpm": null }));
                }
                if let Some(&val) = self.pins.get(object_name) {
                    return Some(json!({ "value": val }));
                }
                if let Some(macro_name) = object_name.strip_prefix("gcode_macro ") {
                    if let Some(m) = self.macros.get(&macro_name.to_ascii_uppercase()) {
                        let guard = m.variables.lock().unwrap();
                        let mut map = JsonMap::new();
                        for (k, v) in guard.iter() {
                            map.insert(k.clone(), v.to_json());
                        }
                        return Some(JsonValue::Object(map));
                    }
                }
                if let Some(dg_name) = object_name.strip_prefix("delayed_gcode ") {
                    if self.delayed_gcodes.contains_key(&dg_name.to_ascii_uppercase()) {
                        return Some(json!({}));
                    }
                }
                None
            }
        }
    }

    /// Query filtered object status map matching Klipper's `objects/query` & `objects/subscribe`.
    pub fn query_objects_filtered(
        &self,
        requested: &FxHashMap<String, Option<Vec<String>>>,
        now: f64,
    ) -> JsonMap<String, JsonValue> {
        let mut status = JsonMap::new();
        for (obj_name, fields_opt) in requested {
            let Some(full_val) = self.query_object_status(obj_name, now) else {
                continue;
            };
            match (fields_opt, full_val) {
                (None, val) => {
                    status.insert(obj_name.clone(), val);
                }
                (Some(fields), JsonValue::Object(mut map)) => {
                    let mut filtered = JsonMap::new();
                    for f in fields {
                        if let Some(v) = map.remove(f) {
                            filtered.insert(f.clone(), v);
                        }
                    }
                    status.insert(obj_name.clone(), JsonValue::Object(filtered));
                }
                (Some(_), other) => {
                    status.insert(obj_name.clone(), other);
                }
            }
        }
        status
    }

    #[cfg(test)]
    #[allow(dead_code)]
    fn build_template_printer_snapshot(&self) -> TemplateValue {
        let now = monotonic_sec();
        let all_names = self.list_objects();
        let mut entries = Vec::with_capacity(all_names.len());
        for name in all_names {
            if let Some(val) = self.query_object_status(&name, now) {
                entries.push((name, TemplateValue::from_json(&val)));
            }
        }
        TemplateValue::dict(entries)
    }

    fn execute_macro(&mut self, cmd_upper: &str, gcmd: &GCodeCommand) -> Result<(), GCodeError> {
        if self.active_macro_stack.contains(&cmd_upper.to_string()) {
            return Err(GCodeError::new(format!(
                "Macro {} called recursively",
                cmd_upper
            )));
        }
        if self.active_macro_stack.len() >= MAX_MACRO_CALL_DEPTH {
            return Err(GCodeError::new(format!(
                "Maximum macro nesting depth ({}) exceeded on {}",
                MAX_MACRO_CALL_DEPTH, cmd_upper
            )));
        }

        let entry = self
            .macros
            .get(cmd_upper)
            .cloned()
            .ok_or_else(|| GCodeError::new(format!("Unknown macro {}", cmd_upper)))?;

        let params_entries: Vec<(String, TemplateValue)> = gcmd
            .params
            .iter()
            .map(|(k, v)| (k.clone(), TemplateValue::Str(v.clone())))
            .collect();
        let params_val = TemplateValue::dict(params_entries);
        let now = monotonic_sec();

        let mut actions = HostActions::new();
        let rendered_res = {
            let resolver = HostPrinterResolver { host: self, now };
            let mut eval_ctx = EvalContext::new_lazy(
                &resolver,
                params_val,
                gcmd.rawparams.clone(),
                &mut actions,
            );
            // In Klipper `gcode_macro`, `variable_*` fields are also bound in the template root scope!
            for (k, v) in entry.variables.lock().unwrap().iter() {
                eval_ctx.set_global(k.clone(), v.clone());
            }
            entry.template.render(&mut eval_ctx)
        };

        for out_line in &actions.outputs {
            self.emit_output(out_line);
        }
        if let Some(ref hook) = self.remote_method_hook {
            for (method, kwargs_json) in &actions.remote_calls {
                hook(method, kwargs_json);
            }
        }
        if let Some(estop_reason) = actions.estop_msg {
            self.trigger_emergency_stop(&estop_reason);
            return Ok(());
        }

        let rendered = rendered_res?;
        self.active_macro_stack.push(cmd_upper.to_string());
        let exec_res = self.run_script(&rendered);
        self.active_macro_stack.pop();
        exec_res
    }

    fn fire_delayed_gcode(&mut self, id_upper: &str) {
        if self.state != PrinterState::Ready {
            return;
        }
        let Some(entry) = self.delayed_gcodes.get(id_upper).cloned() else {
            return;
        };
        let now = monotonic_sec();
        let mut actions = HostActions::new();
        let rendered_res = {
            let resolver = HostPrinterResolver { host: self, now };
            let mut eval_ctx = EvalContext::new_lazy(
                &resolver,
                TemplateValue::dict(Vec::new()),
                "",
                &mut actions,
            );
            entry.template.render(&mut eval_ctx)
        };
        for out_line in &actions.outputs {
            self.emit_output(out_line);
        }
        if let Some(ref hook) = self.remote_method_hook {
            for (method, kwargs_json) in &actions.remote_calls {
                hook(method, kwargs_json);
            }
        }
        if let Some(estop_reason) = actions.estop_msg {
            self.trigger_emergency_stop(&estop_reason);
            return;
        }
        match rendered_res {
            Ok(script) => {
                let prev = self.in_delayed_gcode;
                self.in_delayed_gcode = true;
                let _ = self.run_script(&script);
                self.in_delayed_gcode = prev;
            }
            Err(err) => {
                self.respond_error(&err.to_string());
            }
        }
    }

    // ========================================================================
    // Built-in Commands & Config Macro Loading
    // ========================================================================

    fn register_builtin_commands(&mut self) {
        // Core system commands
        self.register_command("STATUS", "Report the printer status", |host, _| {
            host.respond_info(&host.state_message.clone());
            Ok(())
        });
        self.register_command("HELP", "Report the list of available extended G-Code commands", |host, _| {
            let help_obj = host.command_help_map();
            if let Some(map) = help_obj.as_object() {
                let mut lines = Vec::with_capacity(map.len());
                for (k, v) in map {
                    if !k.starts_with('G') && !k.starts_with('M') && !k.starts_with('T') {
                        lines.push(format!("{}: {}", k, v.as_str().unwrap_or("")));
                    }
                }
                host.respond_info(&lines.join("\n"));
            }
            Ok(())
        });
        self.register_command("RESTART", "Reload config file and restart host software", |host, _| {
            host.request_restart("restart");
            Ok(())
        });
        self.register_command("FIRMWARE_RESTART", "Restart firmware, host, and reload config", |host, _| {
            host.request_restart("firmware_restart");
            Ok(())
        });
        self.register_command("SAVE_CONFIG", "Overwrite config file and restart", |host, _| {
            host.config.save_config()?;
            host.request_restart("save_config_restart");
            Ok(())
        });
        self.register_command("M110", "Set current line number", |_, _| Ok(()));
        self.register_command("M112", "Emergency Stop", |host, _| {
            host.trigger_emergency_stop("Shutdown due to M112 command");
            Ok(())
        });
        self.register_command("M115", "Get firmware version and capabilities", |host, _| {
            host.respond_info("FIRMWARE_NAME:Klipper FIRMWARE_VERSION:v0.12.0-k2klippy-rust");
            Ok(())
        });
        self.register_command("ECHO", "Echo command arguments", |host, gcmd| {
            host.respond_info(&gcmd.rawparams);
            Ok(())
        });

        // Motion / gcode_move baseline + live hardware commands
        let move_handler = |host: &mut GCodeHost, gcmd: &GCodeCommand| -> Result<(), GCodeError> {
            host.exec_linear_move(gcmd)
        };
        self.register_command("G0", "Linear move", move_handler);
        self.register_command("G1", "Linear move", move_handler);
        self.register_command("G2", "Clockwise arc move", |host, gcmd| {
            host.exec_arc_move(gcmd, true)
        });
        self.register_command("G3", "Counter-clockwise arc move", |host, gcmd| {
            host.exec_arc_move(gcmd, false)
        });
        self.register_command("G17", "Select XY arc plane", |host, _| {
            if let Some(ref mut hw) = host.hw {
                if let Some(ref mut th) = hw.toolhead {
                    th.arcs.set_plane_gcode(17).map_err(|e| GCodeError::new(e.to_string()))?;
                }
            }
            Ok(())
        });
        self.register_command("G18", "Select XZ arc plane", |host, _| {
            if let Some(ref mut hw) = host.hw {
                if let Some(ref mut th) = hw.toolhead {
                    th.arcs.set_plane_gcode(18).map_err(|e| GCodeError::new(e.to_string()))?;
                }
            }
            Ok(())
        });
        self.register_command("G19", "Select YZ arc plane", |host, _| {
            if let Some(ref mut hw) = host.hw {
                if let Some(ref mut th) = hw.toolhead {
                    th.arcs.set_plane_gcode(19).map_err(|e| GCodeError::new(e.to_string()))?;
                }
            }
            Ok(())
        });
        self.register_command("G10", "Firmware retract", |host, _| {
            host.exec_firmware_retract(true)
        });
        self.register_command("G11", "Firmware unretract", |host, _| {
            host.exec_firmware_retract(false)
        });
        self.register_command("G4", "Dwell", |host, gcmd| host.exec_dwell(gcmd));
        self.register_command("M400", "Wait for current moves to finish", |host, _| {
            host.wait_moves()
        });
        self.register_command("M114", "Get current position", |host, _| {
            let p = host.gcode_move.gcode_position;
            host.respond_info(&format!(
                "X:{:.3} Y:{:.3} Z:{:.3} E:{:.3}",
                p[0], p[1], p[2], p[3]
            ));
            Ok(())
        });
        self.register_command("G28", "Home axes", |host, gcmd| host.exec_g28(gcmd));
        self.register_command("M84", "Disable steppers", |host, _| host.exec_motor_off());
        self.register_command("M18", "Disable steppers", |host, _| host.exec_motor_off());
        self.register_command("G21", "Set units to millimeters", |_, _| Ok(()));
        self.register_command("G20", "Set units to inches (unsupported)", |_, _| {
            Err(GCodeError::new("Inch units (G20) are not supported"))
        });
        self.register_command("G90", "Use absolute coordinates", |host, _| {
            host.gcode_move.absolute_coordinates = true;
            Ok(())
        });
        self.register_command("G91", "Use relative coordinates", |host, _| {
            host.gcode_move.absolute_coordinates = false;
            Ok(())
        });
        self.register_command("M82", "Use absolute extruder distances", |host, _| {
            host.gcode_move.absolute_extrude = true;
            Ok(())
        });
        self.register_command("M83", "Use relative extruder distances", |host, _| {
            host.gcode_move.absolute_extrude = false;
            Ok(())
        });
        self.register_command("G92", "Set position", |host, gcmd| {
            // Match `klippy/extras/gcode_move.py:cmd_G92`: update virtual `base_position` /
            // `gcode_position` WITHOUT calling `toolhead.set_position(...)`, so per-layer `G92 E0`
            // never forces a `v = 0` lookahead stop or resets `ext_trapq` inside `pressure_advance`!
            let mut any = false;
            for (idx, axis) in ["X", "Y", "Z", "E"].iter().enumerate() {
                if let Some(s) = gcmd.get_opt_str(axis) {
                    if !s.is_empty() {
                        let new_gp = gcmd.get_f64(axis)?;
                        if idx < 3 {
                            let unmeshed = host.gcode_move.gcode_position[idx]
                                + host.gcode_move.homing_origin[idx];
                            host.gcode_move.homing_origin[idx] = unmeshed - new_gp;
                        }
                        host.gcode_move.gcode_position[idx] = new_gp;
                        any = true;
                    }
                }
            }
            if !any {
                for idx in 0..3 {
                    let unmeshed =
                        host.gcode_move.gcode_position[idx] + host.gcode_move.homing_origin[idx];
                    host.gcode_move.homing_origin[idx] = unmeshed;
                    host.gcode_move.gcode_position[idx] = 0.0;
                }
                host.gcode_move.gcode_position[3] = 0.0;
            }
            host.gcode_move.homing_origin[3] = 0.0;
            Ok(())
        });
        self.register_command("M204", "Set default acceleration", |host, gcmd| {
            let accel = if gcmd.get_opt_str("S").is_some() {
                let s = gcmd.get_f64("S")?;
                if s <= 0.0 {
                    return Err(GCodeError::new("M204 acceleration must be > 0"));
                }
                s
            } else if gcmd.get_opt_str("P").is_some() && gcmd.get_opt_str("T").is_some() {
                let p = gcmd.get_f64("P")?;
                let t = gcmd.get_f64("T")?;
                if p <= 0.0 || t <= 0.0 {
                    return Err(GCodeError::new("M204 acceleration must be > 0"));
                }
                p.min(t)
            } else if gcmd.get_opt_str("P").is_some() {
                let p = gcmd.get_f64("P")?;
                if p <= 0.0 {
                    return Err(GCodeError::new("M204 acceleration must be > 0"));
                }
                p
            } else if gcmd.get_opt_str("T").is_some() {
                let t = gcmd.get_f64("T")?;
                if t <= 0.0 {
                    return Err(GCodeError::new("M204 acceleration must be > 0"));
                }
                t
            } else {
                let cmdline = if gcmd.rawparams.is_empty() {
                    gcmd.command.clone()
                } else {
                    format!("{} {}", gcmd.command, gcmd.rawparams)
                };
                host.respond_info(&format!("Invalid M204 command \"{}\"", cmdline));
                return Ok(());
            };
            host.gcode_move.max_accel = accel;
            host.sync_toolhead_limits();
            Ok(())
        });
        self.register_command(
            "SET_VELOCITY_LIMIT",
            "Set printer velocity limits",
            |host, gcmd| {
                let new_vel = if gcmd.get_opt_str("VELOCITY").is_some() {
                    let v = gcmd.get_f64("VELOCITY")?;
                    if v <= 0.0 {
                        return Err(GCodeError::new("VELOCITY must be > 0"));
                    }
                    Some(v)
                } else {
                    None
                };
                let new_acc = if gcmd.get_opt_str("ACCEL").is_some() {
                    let a = gcmd.get_f64("ACCEL")?;
                    if a <= 0.0 {
                        return Err(GCodeError::new("ACCEL must be > 0"));
                    }
                    Some(a)
                } else {
                    None
                };
                let new_mcr = if gcmd.get_opt_str("MINIMUM_CRUISE_RATIO").is_some() {
                    let mcr = gcmd.get_f64("MINIMUM_CRUISE_RATIO")?;
                    if !(0.0..1.0).contains(&mcr) {
                        return Err(GCodeError::new(
                            "MINIMUM_CRUISE_RATIO must be in [0.0, 1.0)",
                        ));
                    }
                    Some(mcr)
                } else {
                    None
                };
                let new_scv = if gcmd.get_opt_str("SQUARE_CORNER_VELOCITY").is_some() {
                    let scv = gcmd.get_f64("SQUARE_CORNER_VELOCITY")?;
                    if scv < 0.0 {
                        return Err(GCodeError::new("SQUARE_CORNER_VELOCITY must be >= 0"));
                    }
                    Some(scv)
                } else {
                    None
                };
                let new_jerk = if gcmd.get_opt_str("JERK").is_some() {
                    let j = gcmd.get_f64("JERK")?;
                    if j < 0.0 {
                        return Err(GCodeError::new("JERK must be >= 0"));
                    }
                    Some(j)
                } else {
                    None
                };
                let has_accel_to_decel = if gcmd.get_opt_str("ACCEL_TO_DECEL").is_some() {
                    let atd = gcmd.get_f64("ACCEL_TO_DECEL")?;
                    if atd <= 0.0 {
                        return Err(GCodeError::new("ACCEL_TO_DECEL must be > 0"));
                    }
                    true
                } else {
                    false
                };

                let mut changed = false;
                if let Some(v) = new_vel {
                    host.gcode_move.max_velocity = v;
                    changed = true;
                }
                if let Some(a) = new_acc {
                    host.gcode_move.max_accel = a;
                    changed = true;
                }
                if let Some(mcr) = new_mcr {
                    host.gcode_move.minimum_cruise_ratio = mcr;
                    changed = true;
                }
                if let Some(scv) = new_scv {
                    host.gcode_move.square_corner_velocity = scv;
                    changed = true;
                }
                if let Some(j) = new_jerk {
                    host.gcode_move.max_jerk = j;
                    changed = true;
                }
                if changed {
                    host.sync_toolhead_limits();
                } else if !has_accel_to_decel {
                    let mut msg = format!(
                        "max_velocity: {:.6}\nmax_accel: {:.6}\nminimum_cruise_ratio: {:.6}\nsquare_corner_velocity: {:.6}",
                        host.gcode_move.max_velocity,
                        host.gcode_move.max_accel,
                        host.gcode_move.minimum_cruise_ratio,
                        host.gcode_move.square_corner_velocity,
                    );
                    if host.gcode_move.max_jerk > 0.0 {
                        msg.push_str(&format!("\nmax_jerk: {:.6}", host.gcode_move.max_jerk));
                    }
                    host.respond_info(&msg);
                }
                Ok(())
            },
        );
        self.register_command("M220", "Set speed factor override percentage", |host, gcmd| {
            let pct = gcmd.get_f64_or("S", 100.0)?;
            if pct <= 0.0 {
                return Err(GCodeError::new("M220 S percentage must be > 0"));
            }
            host.gcode_move.speed_factor = pct / 100.0;
            Ok(())
        });
        self.register_command("M221", "Set extrude factor override percentage", |host, gcmd| {
            let pct = gcmd.get_f64_or("S", 100.0)?;
            if pct <= 0.0 {
                return Err(GCodeError::new("M221 S percentage must be > 0"));
            }
            host.gcode_move.extrude_factor = pct / 100.0;
            Ok(())
        });
        self.register_command("SET_GCODE_OFFSET", "Set a virtual offset to g-code positions", |host, gcmd| {
            let prev_origin = host.gcode_move.homing_origin;
            let mut new_origin = prev_origin;
            for (idx, axis) in ["X", "Y", "Z"].iter().enumerate() {
                if gcmd.get_opt_str(axis).is_some() {
                    new_origin[idx] = gcmd.get_f64(axis)?;
                }
                let adj_key = format!("{}_ADJUST", axis);
                if gcmd.get_opt_str(&adj_key).is_some() {
                    new_origin[idx] += gcmd.get_f64(&adj_key)?;
                }
            }
            let do_move = gcmd.get_int_or("MOVE", 0)? != 0;
            if do_move {
                let spd = if gcmd.get_opt_str("MOVE_SPEED").is_some() {
                    let ms = gcmd.get_f64("MOVE_SPEED")?;
                    if ms <= 0.0 || !ms.is_finite() {
                        return Err(GCodeError::new("MOVE_SPEED must be > 0"));
                    }
                    ms
                } else {
                    (host.gcode_move.speed / 60.0).max(0.1)
                };
                let live_e = host.live_toolhead_position()[3];
                let unmeshed_target = [
                    host.gcode_move.gcode_position[0] + new_origin[0],
                    host.gcode_move.gcode_position[1] + new_origin[1],
                    host.gcode_move.gcode_position[2] + new_origin[2],
                    live_e,
                ];
                let resulting_pos = if let Some(ref mut hw) = host.hw {
                    if let Some(ref mut th) = hw.toolhead {
                        th.move_gcode_to(unmeshed_target, spd)
                            .map_err(|e| GCodeError::new(e.to_string()))?;
                        th.position()
                    } else {
                        unmeshed_target
                    }
                } else {
                    unmeshed_target
                };
                host.gcode_move.homing_origin = new_origin;
                host.gcode_move.position = resulting_pos;
            } else {
                host.gcode_move.homing_origin = new_origin;
                for idx in 0..3 {
                    let unmeshed_cur = host.gcode_move.gcode_position[idx] + prev_origin[idx];
                    host.gcode_move.gcode_position[idx] = unmeshed_cur - new_origin[idx];
                }
            }
            Ok(())
        });
        self.register_command("SAVE_GCODE_STATE", "Save G-Code coordinate state", |host, gcmd| {
            let name = gcmd.get_str_or("NAME", "default").to_string();
            host.save_gcode_state(&name);
            Ok(())
        });
        self.register_command("RESTORE_GCODE_STATE", "Restore a previously saved G-Code state", |host, gcmd| {
            let name = gcmd.get_str_or("NAME", "default").to_string();
            let do_move = gcmd.get_int_or("MOVE", 0)? != 0;
            let move_speed = if gcmd.get_opt_str("MOVE_SPEED").is_some() {
                let ms = gcmd.get_f64("MOVE_SPEED")?;
                if ms <= 0.0 {
                    return Err(GCodeError::new("MOVE_SPEED must be > 0"));
                }
                Some(ms)
            } else {
                None
            };
            host.restore_gcode_state(&name, do_move, move_speed)
        });

        // Baseline + live thermal / fan / pin commands
        self.register_command("M105", "Get extruder and bed temperatures", |host, _| {
            let line = host.format_m105_report();
            host.respond_info(&line);
            Ok(())
        });
        self.register_command("M104", "Set extruder temperature", |host, gcmd| {
            let s = gcmd.get_f64_or("S", 0.0)?;
            host.exec_set_heater_temp("extruder", s, false)
        });
        self.register_command("M109", "Wait for extruder temperature", |host, gcmd| {
            let s = gcmd.get_f64_or("S", 0.0)?;
            host.exec_set_heater_temp("extruder", s, true)
        });
        self.register_command("M140", "Set bed temperature", |host, gcmd| {
            let s = gcmd.get_f64_or("S", 0.0)?;
            host.exec_set_heater_temp("heater_bed", s, false)
        });
        self.register_command("M190", "Wait for bed temperature", |host, gcmd| {
            let s = gcmd.get_f64_or("S", 0.0)?;
            host.exec_set_heater_temp("heater_bed", s, true)
        });
        self.register_command("SET_HEATER_TEMPERATURE", "Sets a heater temperature", |host, gcmd| {
            let heater = gcmd.get_str("HEATER")?.to_string();
            let target = gcmd.get_f64_or("TARGET", 0.0)?;
            host.exec_set_heater_temp(&heater, target, false)
        });
        self.register_command("TURN_OFF_HEATERS", "Turn off all heaters", |host, _| {
            host.exec_turn_off_heaters();
            Ok(())
        });
        self.register_command("TEMPERATURE_WAIT", "Wait for temperature on a sensor", |host, gcmd| {
            host.exec_temperature_wait(gcmd)
        });
        self.register_command("PID_CALIBRATE", "Run PID calibration test", |host, gcmd| {
            host.exec_pid_calibrate(gcmd)
        });
        self.register_command("M106", "Set fan speed", |host, gcmd| {
            let s = gcmd.get_f64_or("S", 255.0)?;
            host.exec_set_fan_speed("fan", (s / 255.0).clamp(0.0, 1.0))
        });
        self.register_command("M107", "Turn off fan", |host, _| {
            host.exec_set_fan_speed("fan", 0.0)
        });
        self.register_command("SET_FAN_SPEED", "Sets the speed of a fan", |host, gcmd| {
            let fan = gcmd.get_str("FAN")?.to_string();
            let speed = gcmd.get_f64_or("SPEED", 0.0)?.clamp(0.0, 1.0);
            host.exec_set_fan_speed(&fan, speed)
        });
        self.register_command(
            "SET_FAN_RPM",
            "Closed-loop PI target-RPM fan control using hardware EXTI tachometer (RPM=0 disables)",
            |host, gcmd| {
                let fan = gcmd.get_str_or("FAN", "fan").to_string();
                let rpm = gcmd.get_f64_or("RPM", 0.0)?;
                host.exec_set_fan_rpm(&fan, rpm)
            },
        );
        self.register_command(
            "SET_FAN_RPM_MODE",
            "Map standard M106/SET_FAN_SPEED linearly to closed-loop target RPM (ENABLE=1|0, optional MAX_RPM)",
            |host, gcmd| {
                let fan = gcmd.get_str_or("FAN", "fan").to_string();
                let enable = gcmd.get_int_or("ENABLE", 1)? != 0;
                let max_rpm = if gcmd.params.contains_key("MAX_RPM") {
                    Some(gcmd.get_f64("MAX_RPM")?)
                } else {
                    None
                };
                host.exec_set_fan_rpm_mode(&fan, enable, max_rpm)
            },
        );
        self.register_command("SET_PIN", "Set the value of an output pin", |host, gcmd| {
            let pin = gcmd.get_str("PIN")?.to_string();
            let value = gcmd.get_f64("VALUE")?;
            host.exec_set_pin(&pin, value)
        });

        // `[gcode_macro]` variable mutation
        self.register_command(
            "SET_GCODE_VARIABLE",
            "Set the value of a G-Code macro variable",
            |host, gcmd| {
                let macro_name = gcmd.get_str("MACRO")?.to_ascii_uppercase();
                let var_name = gcmd.get_str("VARIABLE")?.to_ascii_lowercase();
                let raw_val = gcmd.get_str("VALUE")?;
                let parsed = parse_python_literal(raw_val).map_err(|e| {
                    GCodeError::new(format!(
                        "Unable to parse SET_GCODE_VARIABLE VALUE={:?}: {}",
                        raw_val, e
                    ))
                })?;
                let entry = host.macros.get(&macro_name).ok_or_else(|| {
                    GCodeError::new(format!("Unknown gcode_macro '{}'", macro_name))
                })?;
                let mut guard = entry.variables.lock().unwrap();
                let Some(slot) = guard.iter_mut().find(|(k, _)| k == &var_name) else {
                    return Err(GCodeError::new(format!(
                        "Unknown gcode_macro variable '{}' on '{}'",
                        var_name, macro_name
                    )));
                };
                slot.1 = parsed;
                Ok(())
            },
        );

        // `[delayed_gcode]` dynamic timer rescheduling
        self.register_command(
            "UPDATE_DELAYED_GCODE",
            "Update the duration of a delayed_gcode",
            |host, gcmd| {
                let id = gcmd.get_str("ID")?.to_ascii_uppercase();
                let duration = gcmd.get_f64("DURATION")?;
                if duration < 0.0 {
                    return Err(GCodeError::new("DURATION must be >= 0"));
                }
                let entry = host.delayed_gcodes.get_mut(&id).ok_or_else(|| {
                    GCodeError::new(format!("Unknown delayed_gcode ID={:?}", id))
                })?;
                entry.duration = duration;
                let timer_id = entry.timer_id;
                if let (Some(tid), Some(ref waker)) = (timer_id, &host.waker) {
                    let wake = if duration == 0.0 {
                        NEVER
                    } else {
                        monotonic_sec() + duration
                    };
                    waker.send_async(move |reactor, _| {
                        reactor.update_timer(tid, wake);
                    });
                }
                Ok(())
            },
        );

        // `[respond]` (`M118` & `RESPOND`)
        self.register_command("M118", "Echo message to host console", |host, gcmd| {
            let line = format!("{}{}", host.respond_default_prefix, gcmd.rawparams);
            host.emit_output(&line);
            Ok(())
        });
        self.register_command(
            "RESPOND",
            "Send a message to the host console",
            |host, gcmd| {
                let msg = gcmd.get_str_or("MSG", "");
                let prefix = if let Some(custom_prefix) = gcmd.get_opt_str("PREFIX") {
                    format!("{} ", custom_prefix)
                } else {
                    match gcmd.get_str_or("TYPE", "echo").to_ascii_lowercase().as_str() {
                        "echo" => host.respond_default_prefix.clone(),
                        "echo_no_space" => host.respond_default_prefix.trim_end().to_string(),
                        "command" => "// ".to_string(),
                        "error" => "!! ".to_string(),
                        other => {
                            return Err(GCodeError::new(format!(
                                "Unknown RESPOND TYPE={:?}",
                                other
                            )));
                        }
                    }
                };
                host.emit_output(&format!("{}{}", prefix, msg));
                Ok(())
            },
        );

        // `[pause_resume]` (`PAUSE`, `RESUME`, `CLEAR_PAUSE`, `CANCEL_PRINT`)
        // Registered BEFORE `[gcode_macro]` loading so `rename_existing: PAUSE_BASE` chains cleanly!
        self.register_command("PAUSE", "Pauses the current print", |host, _| {
            host.builtin_pause();
            Ok(())
        });
        self.register_command("RESUME", "Resumes the print from a pause", |host, gcmd| {
            let vel = gcmd.get_f64_or("VELOCITY", host.pause_recover_velocity)?;
            if vel <= 0.0 {
                return Err(GCodeError::new("VELOCITY must be > 0"));
            }
            host.builtin_resume(Some(vel))
        });
        self.register_command(
            "CLEAR_PAUSE",
            "Clears the current paused state without resuming the print",
            |host, _| {
                host.is_paused = false;
                Ok(())
            },
        );
        self.register_command("CANCEL_PRINT", "Cancel the current print", |host, _| {
            host.builtin_cancel_print();
            Ok(())
        });

        // `[display_status]` (`M73`, `M117`, `SET_DISPLAY_TEXT`)
        self.register_command("M73", "Set build percentage", |host, gcmd| {
            if gcmd.get_opt_str("P").is_some() {
                let p = gcmd.get_f64("P")?;
                host.display_progress = (p / 100.0).clamp(0.0, 1.0);
            }
            Ok(())
        });
        self.register_command("M117", "Set display message", |host, gcmd| {
            host.display_message = if gcmd.rawparams.is_empty() {
                None
            } else {
                Some(gcmd.rawparams.clone())
            };
            Ok(())
        });
        self.register_command("SET_DISPLAY_TEXT", "Set or clear the display message", |host, gcmd| {
            let msg = gcmd.get_str_or("MSG", "");
            host.display_message = if msg.is_empty() {
                None
            } else {
                Some(msg.to_string())
            };
            Ok(())
        });

        // `[idle_timeout]`
        self.register_command("SET_IDLE_TIMEOUT", "Set the idle timeout in seconds", |host, gcmd| {
            let t = gcmd.get_f64_or("TIMEOUT", host.idle_timeout_sec)?;
            if t <= 0.0 {
                return Err(GCodeError::new("IDLE_TIMEOUT must be > 0"));
            }
            host.idle_timeout_sec = t;
            host.idle_expired = false;
            host.arm_idle_timer(monotonic_sec() + t);
            host.respond_info(&format!(
                "idle_timeout: Timeout set to {:.2} s",
                host.idle_timeout_sec
            ));
            Ok(())
        });

        self.register_command(
            "SET_CPU_GOVERNOR",
            "Switch host CPU frequency governor (MODE=idle|performance) or report status",
            |host, gcmd| {
                if let Some(mode_raw) = gcmd.get_opt_str("MODE").or_else(|| gcmd.get_opt_str("GOVERNOR")) {
                    let idle = match mode_raw.trim().to_ascii_lowercase().as_str() {
                        "idle" | "schedutil" | "powersave" => true,
                        "performance" | "active" => false,
                        other => {
                            return Err(GCodeError::new(format!(
                                "SET_CPU_GOVERNOR: unsupported mode '{}' (use idle or performance)",
                                other
                            )));
                        }
                    };
                    let changed = host.set_cpu_governor_idle(idle);
                    host.set_wifi_power_save(idle);
                    host.set_sys_led_idle(idle);
                    host.set_busd_monitor_idle(idle);
                    if let Some((gov, mhz)) = host.read_cpu_governor_status() {
                        let freq_str = mhz
                            .map(|f| format!(" ({f} MHz)"))
                            .unwrap_or_default();
                        host.respond_info(&format!(
                            "CPU governor: {gov}{freq_str}{}",
                            if changed { "" } else { " (unchanged)" }
                        ));
                    } else {
                        host.respond_info("CPU governor: unavailable on this host");
                    }
                } else if let Some((gov, mhz)) = host.read_cpu_governor_status() {
                    let freq_str = mhz
                        .map(|f| format!(" ({f} MHz)"))
                        .unwrap_or_default();
                    host.respond_info(&format!("CPU governor: {gov}{freq_str}"));
                } else {
                    host.respond_info("CPU governor: unavailable on this host");
                }
                Ok(())
            },
        );

        // `[print_stats]`
        self.register_command(
            "SET_PRINT_STATS_INFO",
            "Pass slicer info like layer act and total to klipper",
            |host, gcmd| {
                if gcmd.get_opt_str("TOTAL_LAYER").is_some() {
                    let tl = gcmd.get_int("TOTAL_LAYER")?;
                    host.print_stats.total_layer = if tl <= 0 { None } else { Some(tl) };
                }
                if gcmd.get_opt_str("CURRENT_LAYER").is_some() {
                    let cl = gcmd.get_int("CURRENT_LAYER")?;
                    host.print_stats.current_layer = Some(cl.max(0));
                }
                Ok(())
            },
        );

        // `[virtual_sdcard]` (`SDCARD_PRINT_FILE`, `SDCARD_RESET_FILE`, `M20`..`M27`)
        self.register_command(
            "SDCARD_PRINT_FILE",
            "Loads a file and starts SD print",
            |host, gcmd| {
                if host.sdcard.cmd_from_sd {
                    return Err(GCodeError::new(
                        "SDCARD_PRINT_FILE cannot be run from an active SD file",
                    ));
                }
                if host.sdcard.is_active {
                    return Err(GCodeError::new("SD busy"));
                }
                let filename = gcmd.get_str("FILENAME")?;
                host.sdcard_select_file(filename)?;
                host.sdcard_start_print();
                Ok(())
            },
        );
        self.register_command(
            "SDCARD_RESET_FILE",
            "Clears a loaded SD file. Stops the print if necessary",
            |host, _| {
                if host.sdcard.cmd_from_sd {
                    return Err(GCodeError::new(
                        "SDCARD_RESET_FILE cannot be run from an active SD file",
                    ));
                }
                host.sdcard_reset_file();
                Ok(())
            },
        );
        self.register_command("M20", "List SD card", |host, _| {
            let files = host.sdcard_list_files();
            let mut msg = String::from("Begin file list\n");
            for (rel, sz) in files {
                msg.push_str(&format!("{} {}\n", rel, sz));
            }
            msg.push_str("End file list");
            host.respond_info(&msg);
            Ok(())
        });
        self.register_command("M21", "Initialize SD card", |host, _| {
            host.respond_info("SD card ok");
            Ok(())
        });
        self.register_command("M23", "Select SD file", |host, gcmd| {
            if host.sdcard.is_active {
                return Err(GCodeError::new("SD busy"));
            }
            let fname = gcmd.rawparams.trim();
            if fname.is_empty() {
                return Err(GCodeError::new("M23 requires a filename"));
            }
            host.sdcard_select_file(fname)?;
            host.respond_info(&format!(
                "File opened:{} Size:{}\nFile selected",
                fname, host.sdcard.file_size
            ));
            Ok(())
        });
        self.register_command("M24", "Start/resume SD print", |host, _| {
            if host.is_paused {
                host.builtin_resume(None)?;
            } else {
                host.sdcard_start_print();
            }
            Ok(())
        });
        self.register_command("M25", "Pause SD print", |host, _| {
            host.builtin_pause();
            Ok(())
        });
        self.register_command("M26", "Set SD position", |host, gcmd| {
            if host.sdcard.is_active {
                return Err(GCodeError::new("Cannot M26 seek while SD card is active"));
            }
            let pos = gcmd.get_int_or("S", 0)?;
            if pos < 0 {
                return Err(GCodeError::new("M26 S offset must be >= 0"));
            }
            host.sdcard_seek(pos as u64)?;
            Ok(())
        });
        self.register_command("M27", "Report SD print status", |host, _| {
            if host.sdcard.selected_rel_path.is_none() {
                host.respond_info("Not SD printing.");
            } else {
                host.respond_info(&format!(
                    "SD printing byte {}/{}",
                    host.sdcard.file_position, host.sdcard.file_size
                ));
            }
            Ok(())
        });

        // Built-in fallbacks for `SET_MAX_FLOW`, `SET_FLOW_DROOP`, `SET_HEATER_FEEDFORWARD`, and `SET_Z_KINEMATICS_TAPER`
        self.register_command("SET_MAX_FLOW", "Set maximum volumetric flow cap (mm^3/s; 0 disables)", |_, gcmd| {
            let _ = gcmd.get_f64_or("FLOW", 0.0)?;
            Ok(())
        });
        self.register_command("SET_FLOW_DROOP", "Set high-flow slip compensation beta ((s/mm^3)^2; 0 disables)", |_, gcmd| {
            let _ = gcmd.get_f64_or("BETA", 0.0)?;
            Ok(())
        });
        self.register_command("SET_HEATER_FEEDFORWARD", "Configure predictive volumetric-flow & part-fan thermal feedforward", |_, gcmd| {
            let _ = gcmd.get_f64_or("GAIN", 0.0065)?;
            let _ = gcmd.get_f64_or("FAN_GAIN", 0.045)?;
            let _ = gcmd.get_f64_or("LEAD", 1.2)?;
            let _ = gcmd.get_f64_or("MAX", 0.35)?;
            let _ = gcmd.get_int_or("ADAPT", 1)?;
            Ok(())
        });
        self.register_command("SET_Z_KINEMATICS_TAPER", "Configure Z-height-adaptive S-curve jerk/accel/SCV tapering", |_, gcmd| {
            let _ = gcmd.get_int_or("ENABLE", 1)?;
            Ok(())
        });
        self.register_command("SET_FOC_KINEMATICS_ENVELOPE", "Configure CoreXY Diamond + 24V FOC voltage-ellipse kinematics envelope", |_, gcmd| {
            let _ = gcmd.get_int_or("ENABLE", 1)?;
            Ok(())
        });
        self.register_command("MECHANICAL_HEALTH_CHECK", "Run CoreXY belt, FOC friction & resonance drift check", |_, _| {
            Ok(())
        });
        self.register_command("MECHANICAL_HEALTH_STATUS", "Report latest CoreXY mechanical health snapshot", |_, _| {
            Ok(())
        });
        self.register_command("FOC_SERVO_AUTOTUNE", "RAM-only closed-loop FOC servo Kp/LESO autotuning & Synced PA servo delay alignment", |_, _| {
            Ok(())
        });
        self.register_command("FOC_SERVO_STATUS", "Report latest FOC servo autotune snapshot", |_, _| {
            Ok(())
        });
        self.register_command("EXTRUSION_HEALTH_STATUS", "Report live extrusion health & fault attribution model", |_, _| {
            Ok(())
        });
        self.register_command("SET_EXTRUSION_HEALTH", "Configure in-print extrusion health monitor", |_, _| {
            Ok(())
        });
        self.register_command("PRINT_MODEL_REPORT", "Report in-print rheology, hotend energy balance, CoreXY FOC & surface audit", |_, _| {
            Ok(())
        });
        self.register_command("POST_PRINT_SURFACE_AUDIT", "Capture post-print down-facing microscope top-surface fusion audit", |_, _| {
            Ok(())
        });
    }

    fn load_macros_and_delayed_gcodes(&mut self) -> Result<(), GCodeError> {
        let macro_sections: Vec<String> = self
            .config
            .sections_with_prefix("gcode_macro ")
            .into_iter()
            .map(|s| s.to_string())
            .collect();

        for sec in macro_sections {
            let raw_name = sec["gcode_macro ".len()..].trim();
            if raw_name.is_empty() {
                continue;
            }
            let cmd_upper = raw_name.to_ascii_uppercase();
            let description = self
                .config
                .get_str_or(&sec, "description", "G-Code macro")
                .to_string();
            let gcode_src = self.config.get_multiline(&sec, "gcode")?;
            let template = CompiledTemplate::compile(gcode_src)?;

            let mut vars = Vec::new();
            for (opt_key, opt_raw) in self.config.options_with_prefix(&sec, "variable_") {
                let var_name = opt_key["variable_".len()..].to_string();
                let val = parse_python_literal(opt_raw)?;
                vars.push((var_name, val));
            }

            if let Ok(rename_to) = self
                .config
                .get_str(&sec, "rename_existing")
                .map(|s| s.to_string())
            {
                if !rename_to.is_empty() {
                    let rename_upper = rename_to.to_ascii_uppercase();
                    self.rename_command(&cmd_upper, &rename_upper);
                    self.macro_renames
                        .insert(cmd_upper.clone(), rename_upper);
                }
            }

            let entry = MacroEntry {
                section_name: sec.clone(),
                cmd_name: cmd_upper.clone(),
                template,
                variables: Arc::new(Mutex::new(vars)),
            };
            let cmd_for_cb = entry.cmd_name.clone();
            self.macros.insert(cmd_upper.clone(), entry);
            self.insert_command_direct(&cmd_upper, description, move |host, gcmd| {
                host.execute_macro(&cmd_for_cb, gcmd)
            });
        }

        let delayed_sections: Vec<String> = self
            .config
            .sections_with_prefix("delayed_gcode ")
            .into_iter()
            .map(|s| s.to_string())
            .collect();

        for sec in delayed_sections {
            let raw_id = sec["delayed_gcode ".len()..].trim();
            if raw_id.is_empty() {
                continue;
            }
            let id_upper = raw_id.to_ascii_uppercase();
            let initial_duration = self.config.get_f64_or(&sec, "initial_duration", 0.0)?;
            let gcode_src = self.config.get_multiline(&sec, "gcode")?;
            let template = CompiledTemplate::compile(gcode_src)?;
            self.delayed_gcodes.insert(
                id_upper.clone(),
                DelayedGcodeEntry {
                    id_upper,
                    section_name: sec,
                    initial_duration,
                    duration: initial_duration,
                    template,
                    timer_id: None,
                },
            );
        }

        Ok(())
    }

    // ========================================================================
    // Pause / Resume / Cancel & Virtual SD Card Lifecycle
    // ========================================================================

    pub fn save_gcode_state(&mut self, name: &str) {
        let cur_pos = self.live_toolhead_position();
        self.gcode_move.position = cur_pos;
        let gm = &self.gcode_move;
        let saved = SavedGCodeMoveState {
            absolute_coordinates: gm.absolute_coordinates,
            absolute_extrude: gm.absolute_extrude,
            speed: gm.speed,
            speed_factor: gm.speed_factor,
            extrude_factor: gm.extrude_factor,
            homing_origin: gm.homing_origin,
            gcode_position: gm.gcode_position,
        };
        self.gcode_move
            .saved_states
            .insert(name.to_string(), saved);
    }

    pub fn restore_gcode_state(
        &mut self,
        name: &str,
        do_move: bool,
        move_speed_mm_s: Option<f64>,
    ) -> Result<(), GCodeError> {
        let Some(saved) = self.gcode_move.saved_states.get(name).cloned() else {
            return Err(GCodeError::new(format!("Unknown g-code state: {}", name)));
        };
        let cur_pos = self.live_toolhead_position();

        if do_move {
            let spd_mm_s = move_speed_mm_s
                .filter(|&v| v > 0.0)
                .unwrap_or_else(|| ((saved.speed / 60.0) * saved.speed_factor).max(0.1));
            let unmeshed_target = [
                saved.gcode_position[0] + saved.homing_origin[0],
                saved.gcode_position[1] + saved.homing_origin[1],
                saved.gcode_position[2] + saved.homing_origin[2],
                cur_pos[3],
            ];
            let final_pos = if let Some(ref mut hw) = self.hw {
                if let Some(ref mut th) = hw.toolhead {
                    th.move_gcode_to(unmeshed_target, spd_mm_s.max(0.1))
                        .map_err(|e| GCodeError::new(e.to_string()))?;
                    th.position()
                } else {
                    unmeshed_target
                }
            } else {
                unmeshed_target
            };
            self.gcode_move.absolute_coordinates = saved.absolute_coordinates;
            self.gcode_move.absolute_extrude = saved.absolute_extrude;
            self.gcode_move.homing_origin = saved.homing_origin;
            self.gcode_move.speed = saved.speed;
            self.gcode_move.speed_factor = saved.speed_factor;
            self.gcode_move.extrude_factor = saved.extrude_factor;
            self.gcode_move.position = final_pos;
            self.gcode_move.gcode_position[0] = saved.gcode_position[0];
            self.gcode_move.gcode_position[1] = saved.gcode_position[1];
            self.gcode_move.gcode_position[2] = saved.gcode_position[2];
            self.gcode_move.gcode_position[3] = saved.gcode_position[3];
        } else {
            self.gcode_move.absolute_coordinates = saved.absolute_coordinates;
            self.gcode_move.absolute_extrude = saved.absolute_extrude;
            self.gcode_move.homing_origin = saved.homing_origin;
            self.gcode_move.speed = saved.speed;
            self.gcode_move.speed_factor = saved.speed_factor;
            self.gcode_move.extrude_factor = saved.extrude_factor;
            self.gcode_move.position = cur_pos;
            self.gcode_move.gcode_position[3] = saved.gcode_position[3];
            let unmeshed_cur = self
                .hw
                .as_ref()
                .and_then(|hw| hw.toolhead.as_ref())
                .filter(|th| th.bed_mesh.active_profile.is_some())
                .map(|th| th.get_engine_state().bm_last_pos)
                .unwrap_or(cur_pos);
            self.gcode_move.gcode_position[0] = unmeshed_cur[0] - saved.homing_origin[0];
            self.gcode_move.gcode_position[1] = unmeshed_cur[1] - saved.homing_origin[1];
            self.gcode_move.gcode_position[2] = unmeshed_cur[2] - saved.homing_origin[2];
        }
        Ok(())
    }

    pub fn builtin_pause(&mut self) {
        if self.is_paused {
            return;
        }
        self.save_gcode_state("PAUSE_STATE");
        self.is_paused = true;
        self.sdcard_pause_print();
    }

    pub fn builtin_resume(&mut self, velocity: Option<f64>) -> Result<(), GCodeError> {
        if !self.is_paused {
            return Ok(());
        }
        let vel = velocity.unwrap_or(self.pause_recover_velocity).max(0.1);
        if self.gcode_move.saved_states.contains_key("PAUSE_STATE") {
            self.restore_gcode_state("PAUSE_STATE", true, Some(vel))?;
        }
        self.is_paused = false;
        if self.sdcard.selected_rel_path.is_some() && self.print_stats.state == "paused" {
            self.sdcard_start_print();
        }
        Ok(())
    }

    pub fn builtin_cancel_print(&mut self) {
        let now = monotonic_sec();
        self.is_paused = false;
        self.sdcard.is_active = false;
        self.sdcard.close_file();
        self.sdcard.selected_rel_path = None;
        self.sdcard.full_path = None;
        self.sdcard.file_position = 0;
        if matches!(self.print_stats.state, "printing" | "paused") {
            self.print_stats.note_cancel(now);
        }
    }

    /// Invoke `PAUSE` (running any `[gcode_macro PAUSE]` override if registered).
    pub fn execute_pause(&mut self) -> Result<(), GCodeError> {
        self.run_script("PAUSE")
    }

    /// Invoke `RESUME` (running any `[gcode_macro RESUME]` override if registered).
    pub fn execute_resume(&mut self) -> Result<(), GCodeError> {
        self.run_script("RESUME")
    }

    /// Invoke `CANCEL_PRINT` (running any `[gcode_macro CANCEL_PRINT]` override if registered).
    pub fn execute_cancel(&mut self) -> Result<(), GCodeError> {
        if self.commands.contains_key("CANCEL_PRINT") {
            self.run_script("CANCEL_PRINT")?;
        }
        // Guarantee cancellation state even if custom macro omitted `CANCEL_PRINT_BASE`.
        if matches!(self.print_stats.state, "printing" | "paused") {
            self.builtin_cancel_print();
            self.refresh_telemetry_snapshot(monotonic_sec(), true);
        }
        Ok(())
    }

    fn resolve_sdcard_path(&self, rel: &str) -> Result<(String, PathBuf), GCodeError> {
        let root = self.sdcard.root_dir.as_ref().ok_or_else(|| {
            GCodeError::new("virtual_sdcard path is not configured in [virtual_sdcard]")
        })?;
        let trimmed = rel.trim_start_matches('/');
        let rel_path = Path::new(trimmed);
        for comp in rel_path.components() {
            if matches!(
                comp,
                Component::ParentDir | Component::RootDir | Component::Prefix(_)
            ) {
                return Err(GCodeError::new(format!(
                    "Invalid virtual_sdcard filename {:?}",
                    rel
                )));
            }
        }
        let candidate = root.join(rel_path);
        Ok((trimmed.to_string(), candidate))
    }

    fn sdcard_select_file(&mut self, rel: &str) -> Result<(), GCodeError> {
        self.sdcard_reset_file();
        let (clean_rel, full_path) = self.resolve_sdcard_path(rel)?;
        let file = File::open(&full_path).map_err(|e| {
            GCodeError::new(format!(
                "Unable to open virtual_sdcard file '{}': {}",
                full_path.display(),
                e
            ))
        })?;
        let meta = file.metadata().map_err(|e| {
            GCodeError::new(format!(
                "Unable to stat virtual_sdcard file '{}': {}",
                full_path.display(),
                e
            ))
        })?;
        if meta.is_dir() {
            return Err(GCodeError::new(format!(
                "Unable to open virtual_sdcard file '{}': path is a directory",
                full_path.display()
            )));
        }
        // SAFETY: Best-effort sequential streaming hint so Linux page cache does not retain stale readahead.
        unsafe {
            let _ = libc::posix_fadvise(file.as_raw_fd(), 0, 0, libc::POSIX_FADV_SEQUENTIAL);
        }
        self.sdcard.file_size = meta.len();
        self.sdcard.file_position = 0;
        self.sdcard.last_fadvise_offset = 0;
        self.sdcard.selected_rel_path = Some(clean_rel.clone());
        self.sdcard.full_path = Some(full_path);
        self.sdcard.reader = Some(BufReader::with_capacity(SDCARD_READ_BUF_BYTES, file));
        self.print_stats.reset();
        self.print_stats.filename = clean_rel;
        Ok(())
    }

    fn sdcard_seek(&mut self, offset: u64) -> Result<(), GCodeError> {
        let Some(ref mut reader) = self.sdcard.reader else {
            return Err(GCodeError::new("No virtual_sdcard file selected"));
        };
        let clamped = offset.min(self.sdcard.file_size);
        reader.seek(SeekFrom::Start(clamped)).map_err(|e| {
            GCodeError::new(format!("Unable to seek virtual_sdcard file: {}", e))
        })?;
        self.sdcard.file_position = clamped;
        Ok(())
    }

    fn sdcard_start_print(&mut self) {
        let Some(rel_name) = self.sdcard.selected_rel_path.clone() else {
            return;
        };
        let now = monotonic_sec();
        self.telemetry_bridge.clear_cancel_wait();
        self.sdcard.is_active = true;
        self.is_paused = false;
        self.print_stats.note_start(&rel_name, now);
        self.refresh_telemetry_snapshot(now, true);

        if let (Some(tid), Some(ref waker)) = (self.sdcard.timer_id, &self.waker) {
            waker.send_async(move |reactor, _| {
                reactor.update_timer(tid, NOW);
            });
        } else {
            // Synchronous fallback when running unit tests without an attached Reactor loop.
            while self.sdcard.is_active {
                let next = self.step_virtual_sdcard();
                if next >= NEVER * 0.5 {
                    break;
                }
            }
        }
    }

    fn sdcard_pause_print(&mut self) {
        if self.sdcard.is_active {
            let now = monotonic_sec();
            self.sdcard.is_active = false;
            self.print_stats.note_pause(now);
            self.refresh_telemetry_snapshot(now, true);
        }
    }

    fn sdcard_reset_file(&mut self) {
        let now = monotonic_sec();
        if matches!(self.print_stats.state, "printing" | "paused") {
            self.print_stats.note_cancel(now);
        } else {
            self.print_stats.reset();
        }
        self.sdcard.reset();
        self.refresh_telemetry_snapshot(now, true);
    }

    fn sdcard_list_files(&self) -> Vec<(String, u64)> {
        let Some(ref root) = self.sdcard.root_dir else {
            return Vec::new();
        };
        let mut out = Vec::new();
        collect_gcode_files(root, root, &mut out);
        out.sort_by(|a, b| a.0.cmp(&b.0));
        out
    }

    /// Execute lines from the active SD G-code file in strictly `O(1)` bounded RAM:
    /// checks `(trapq_ahead, ring_t)` BEFORE reading at `line_idx == 0` (and every 16 lines),
    /// pausing SD reads whenever `trapq_ahead >= SDCARD_TRAPQ_TARGET_SEC` (`1.75 s`) and
    /// `trapq_ahead + ring_t >= SDCARD_TOTAL_TARGET_SEC` (`2.75 s`) so arbitrarily large
    /// multi-hundred-MiB / multi-GiB G-code files stream with flat RSS and real-time progress.
    pub fn step_virtual_sdcard(&mut self) -> f64 {
        if !self.sdcard.is_active || self.state != PrinterState::Ready {
            return NEVER;
        }

        let sim = self.is_all_mcus_simulated();
        let max_lines = if sim {
            SDCARD_LINES_PER_TICK
        } else {
            SDCARD_LIVE_MAX_LINES_PER_TURN
        };
        let turn_start = monotonic_sec();
        let mut line_buf = std::mem::take(&mut self.sdcard.line_scratch);
        for line_idx in 0..max_lines {
            if !self.sdcard.is_active || self.state != PrinterState::Ready {
                line_buf.clear();
                self.sdcard.line_scratch = line_buf;
                return NEVER;
            }
            if !sim && (line_idx & 15) == 0 {
                if line_idx > 0 && (monotonic_sec() - turn_start) >= SDCARD_LIVE_MAX_TURN_SEC {
                    break;
                }
                let primed_enough = self
                    .hw
                    .as_ref()
                    .and_then(|hw| hw.toolhead.as_ref())
                    .map(|th| {
                        let est_pt = th
                            .primary_mcu
                            .estimated_print_time(k2chelper::get_monotonic());
                        let (trapq_ahead, ring_t, _) = th.buffered_ahead_split(est_pt);
                        trapq_ahead >= SDCARD_TRAPQ_TARGET_SEC
                            && (trapq_ahead + ring_t) >= SDCARD_TOTAL_TARGET_SEC
                    })
                    .unwrap_or(false);
                if primed_enough {
                    break;
                }
            }
            line_buf.clear();
            let read_res = match self.sdcard.reader.as_mut() {
                Some(r) => r.read_line(&mut line_buf),
                None => {
                    self.sdcard.is_active = false;
                    self.sdcard.line_scratch = line_buf;
                    return NEVER;
                }
            };

            match read_res {
                Ok(0) => {
                    // Reached EOF cleanly -> flush motion and transition print_stats to `"complete"`!
                    line_buf.clear();
                    self.sdcard.line_scratch = line_buf;
                    self.flush_pending_motion();
                    self.sdcard.file_position = self.sdcard.file_size;
                    self.sdcard.is_active = false;
                    self.sdcard.close_file();
                    let now = monotonic_sec();
                    self.print_stats.note_complete(now);
                    self.refresh_telemetry_snapshot(now, true);
                    return NEVER;
                }
                Ok(n) => {
                    self.sdcard.file_position = self
                        .sdcard
                        .file_position
                        .saturating_add(n as u64)
                        .min(self.sdcard.file_size);
                    if self.sdcard.file_position.saturating_sub(self.sdcard.last_fadvise_offset)
                        >= SDCARD_FADV_STRIDE_BYTES
                    {
                        self.sdcard.evict_page_cache(false);
                    }

                    self.sdcard.cmd_from_sd = true;
                    let mut is_move_cmd = false;
                    let exec_res = match parse_gcode_line(&line_buf) {
                        Ok(Some(gcmd)) => {
                            is_move_cmd = matches!(gcmd.command.as_str(), "G0" | "G1");
                            self.dispatch_command(&gcmd)
                        }
                        Ok(None) => Ok(()),
                        Err(e) => Err(e),
                    };
                    self.sdcard.cmd_from_sd = false;
                    if !sim && !is_move_cmd && (monotonic_sec() - turn_start) >= 0.015 {
                        if let Some(ref mut hw) = self.hw {
                            if let Some(ref mut th) = hw.toolhead {
                                let _ = th.advance_active_streaming_steps();
                            }
                        }
                    }

                    if let Err(err) = exec_res {
                        line_buf.clear();
                        self.sdcard.line_scratch = line_buf;
                        self.sdcard.is_active = false;
                        self.sdcard.close_file();
                        let now = monotonic_sec();
                        self.print_stats.note_error(&err.0, now);
                        if err.0.contains("steppersyncmgr_gen_steps") {
                            self.trigger_emergency_stop(&err.0);
                        } else {
                            self.refresh_telemetry_snapshot(now, true);
                            self.respond_error(&err.0);
                        }
                        return NEVER;
                    }
                    self.notify_suite_sdcard_line(&line_buf);
                    if line_buf.capacity() > 4096 {
                        line_buf.clear();
                        line_buf.shrink_to(512);
                    }
                }
                Err(io_err) => {
                    let msg = format!("SD card read error: {}", io_err);
                    line_buf.clear();
                    self.sdcard.line_scratch = line_buf;
                    self.sdcard.is_active = false;
                    self.sdcard.close_file();
                    let now = monotonic_sec();
                    self.print_stats.note_error(&msg, now);
                    self.refresh_telemetry_snapshot(now, true);
                    self.respond_error(&msg);
                    return NEVER;
                }
            }
        }
        line_buf.clear();
        self.sdcard.line_scratch = line_buf;

        // Lazy lookahead step generation (`BLKR-K4`): NEVER force `flush_pending_motion()` (`v = 0`
        // stop) or prematurely exit `"NeedPrime"` with `< 2.0 s` queued!
        let mut trapq_ahead_sec = 0.0f64;
        let mut total_ahead_sec = 0.0f64;
        let mut step_err: Option<String> = None;
        let mut stall_diag: Option<String> = None;
        if let Some(ref mut hw) = self.hw {
            if let Some(ref mut th) = hw.toolhead {
                if let Err(e) = th.note_lookahead_step_generation(false) {
                    step_err = Some(e.to_string());
                } else {
                    stall_diag = th.take_stall_diag();
                    if !sim {
                        let est_pt = th
                            .primary_mcu
                            .estimated_print_time(k2chelper::get_monotonic());
                        let (ta, rt, _) = th.buffered_ahead_split(est_pt);
                        trapq_ahead_sec = ta;
                        total_ahead_sec = ta + rt;
                    }
                }
            }
        }
        if let Some(diag) = stall_diag {
            self.respond_info(&diag);
        }
        if let Some(msg) = step_err {
            self.sdcard.is_active = false;
            self.sdcard.close_file();
            let now = monotonic_sec();
            self.print_stats.note_error(&msg, now);
            if msg.contains("steppersyncmgr_gen_steps") {
                self.trigger_emergency_stop(&msg);
            } else {
                self.refresh_telemetry_snapshot(now, true);
                self.respond_error(&msg);
            }
            return NEVER;
        }
        let now = monotonic_sec();
        self.refresh_telemetry_snapshot(now, false);
        if !sim
            && trapq_ahead_sec >= SDCARD_TRAPQ_TARGET_SEC
            && total_ahead_sec >= SDCARD_TOTAL_TARGET_SEC
        {
            return now + (trapq_ahead_sec - 1.35).clamp(0.015, 0.080);
        }
        NOW
    }
}

// ============================================================================
// Wave 2B: Unified Hardware, Motion, K2Drivers & K2CfsHarkSuite Runtime
// ============================================================================

/// Complete K2 / K2 Plus GD32F303 (`gd32f303xe` / `gd32f303xb`) MCU dictionary JSON
/// matching live harvested Creality firmware commands and negative-msgid responses.
pub fn full_k2_gd32_dict_json(mcu_chip: &str) -> String {
    let mut v: JsonValue =
        serde_json::from_str(&default_simulated_dict_json()).expect("valid base simulated dict");
    v["config"]["MCU"] = JsonValue::String(mcu_chip.to_string());
    v["config"]["RESERVE_PINS_serial"] = JsonValue::String("PA2,PA3".to_string());
    if mcu_chip == "gd32f303xb" {
        if let Some(pin_map) = v["enumerations"]["pin"].as_object_mut() {
            pin_map.remove("PD0");
        }
    }
    if let Some(enums) = v["enumerations"].as_object_mut() {
        enums.insert(
            "static_string_id".to_string(),
            json!({
                "Stepper too far in past": 1,
                "Rescheduled timer in the past": 2,
                "ADC out of range": 3,
                "Command request": 4,
            }),
        );
    }

    let cmds = v["commands"].as_object_mut().expect("commands object");
    for (fmt_str, id) in [
        ("query_finetuning oid=%c enable=%c speed=%u maxDist=%u filterCnt=%c", 13),
        ("query_z_align oid=%c enable=%c quickSpeed=%u slowSpeed=%u risingDist=%u filterCnt=%c safeDist=%u", 14),
        ("z_align_force_stop oid=%c", 15),
        ("config_z_align_add oid=%c z_indx=%c zs_pin=%c zd_pin=%c zd_up=%c zes_pin=%c zes_untrig=%c", 16),
        ("config_z_align oid=%c", 17),
        ("query_fancheck oid=%c which_fan=%c", 18),
        ("config_fancheck oid=%c fan_num=%c fan0_pin=%c pull_up0=%c fan1_pin=%c pull_up1=%c fan2_pin=%c pull_up2=%c fan3_pin=%c pull_up3=%c fan4_pin=%c pull_up4=%c", 19),
        ("stop_prtouch_apax oid=%c", 38),
        ("start_prtouch_apax oid=%c cfg_regs=%c acq_tick=%u", 39),
        ("config_prtouch_apax oid=%c oid_estp=%c", 40),
        ("cont_prtouch_step oid=%c", 41),
        ("read_prtouch_step oid=%c idx=%c len=%c", 42),
        ("stop_prtouch_step oid=%c", 43),
        ("start_prtouch_step oid=%c aqc_tick=%u", 44),
        ("config_prtouch_step oid=%c oid_xstp=%u oid_ystp=%u oid_zstp=%u swp_pin=%u", 45),
        ("read_prtouch_pres oid=%c is_src=%c ch=%c idx=%c len=%c", 46),
        ("stop_prtouch_pres oid=%c sta_swap=%c", 47),
        ("start_prtouch_pres oid=%c cfg_regs=%c acq_tick=%u ned_tftr=%c ned_hftr=%c ned_lftr=%u min_hold=%i max_hold=%i add_hold=%i lmt_dead=%u", 48),
        ("config_prtouch_pres oid=%c idx=%c swp_pin=%u clk_pin=%u sdo_pin=%u", 49),
        ("config_spi_shutdown oid=%c spi_oid=%c shutdown_msg=%*s", 52),
        ("spi_send oid=%c data=%*s", 53),
        ("spi_transfer oid=%c data=%*s", 54),
        ("spi_set_bus oid=%c spi_bus=%u mode=%u rate=%u", 55),
        ("config_spi_without_cs oid=%c", 56),
        ("config_spi oid=%c pin=%u cs_active_high=%c", 57),
        ("spi_set_software_bus oid=%c miso_pin=%u mosi_pin=%u sclk_pin=%u mode=%u rate=%u", 60),
        ("query_lis2dw_status oid=%c", 61),
        ("query_lis2dw oid=%c clock=%u rest_ticks=%u", 62),
        ("config_lis2dw oid=%c spi_oid=%c", 63),
        ("transparent_send oid=%c write=%*s timeout_ms=%u", 73),
        ("config_transparent oid=%c", 74),
        ("query_gpio_status oid=%c gpio_pin=%c", 75),
    ] {
        cmds.insert(fmt_str.to_string(), JsonValue::from(id));
    }

    let resps = v["responses"].as_object_mut().expect("responses object");
    for (fmt_str, id) in [
        ("gpio_status oid=%c status=%c", -20),
        ("transparent_response oid=%c read=%*s", -21),
        ("lis2dw_data oid=%c sequence=%hu data=%*s", -25),
        ("lis2dw_status oid=%c clock=%u query_ticks=%u next_sequence=%hu buffered=%c fifo=%c limit_count=%hu", -26),
        ("spi_transfer_response oid=%c response=%*s", -28),
        ("resault_prtouch_pres oid=%c tri_chxs=%c buf_len=%c ch=%c idx=%c len=%c ticks=%.*s datas=%.*s", -30),
        ("resault_prtouch_step oid=%c buf_len=%c idx=%c len=%c ticks=%.*s datas=%.*s", -31),
        ("resault_prtouch_step_cnt oid=%c cnt_x=%i cnt_y=%i cnt_z=%i", -32),
        ("starting", 76),
        ("is_shutdown static_string_id=%hu", 78),
        ("stats count=%u sum=%u sumsq=%u", 81),
        ("finetuning_status oid=%c flag=%i steps=%u", 88),
        ("z_align_status oid=%c flag=%i deltaError1=%i", 89),
        ("fan_status oid=%c fan0_speed=%u fan1_speed=%u fan2_speed=%u fan3_speed=%u fan4_speed=%u", 90),
        ("resault_prtouch_apax oid=%c ch=%c len=%c ticks=%.*s datas=%.*s espds=%.*s", 94),
        ("ack_prtouch oid=%c err=%c expar0=%u expar1=%u", 95),
    ] {
        resps.insert(fmt_str.to_string(), JsonValue::from(id));
    }

    let out = v["output"].as_object_mut().expect("output object");
    out.insert("Timer too close".to_string(), JsonValue::from(80));
    out.insert("allocMax=%u usedMax=%u".to_string(), JsonValue::from(85));

    serde_json::to_string(&v).expect("serialize full_k2_gd32_dict_json")
}

#[derive(Clone)]
struct HomingOverrideConfig {
    axes: String,
    template: CompiledTemplate,
    in_override: bool,
}

#[derive(Clone)]
struct HeaterPidSpec {
    max_power: f64,
    smooth_time: f64,
    high_temp_value: f64,
    high_gains: Option<(f64, f64, f64)>,
}

struct HardwareRuntime {
    registry: McuRegistry,
    _adc_pool: McuAdcPool,
    adc_channels: BTreeMap<String, Arc<McuAdc>>,
    heater_mgr: HeaterManager,
    heater_pid_specs: FxHashMap<String, HeaterPidSpec>,
    fans: FxHashMap<String, Arc<CoolingFan>>,
    heater_fans: Vec<HeaterFan>,
    output_pins: FxHashMap<String, OutputPin>,
    filament_sensors: FxHashMap<String, Arc<FilamentSwitchSensor>>,
    _buttons: Vec<Arc<McuButtons>>,
    cutter_switch_state: Arc<Mutex<Option<bool>>>,
    cutter_pin_query: Option<(Arc<Mcu>, String, bool, u32)>,
    wake_pins: FxHashMap<(String, String), (Arc<Mcu>, u32, u32)>,

    toolhead: Option<Toolhead>,
    stepper_configs: FxHashMap<String, StepperConfig>,
    endstops: FxHashMap<char, HomingEndstop>,
    last_endstop_query: BTreeMap<String, bool>,
    z_tilt: Option<ZTilt>,
    screws_tilt: Option<ScrewsTiltAdjust>,
    homing_override: Option<HomingOverrideConfig>,

    prtouch: Option<PrtouchDriver>,
    prtouch_pres_mcu: Option<Arc<Mcu>>,
    prtouch_step_mcu: Option<Arc<Mcu>>,
    z_align: Option<K2ZAlignDriver>,
    z_align_mcu: Option<Arc<Mcu>>,
    z_align_oid: u8,
    z_align_active_flag: Arc<AtomicBool>,
    z_align_abort_flag: Arc<AtomicBool>,
    z_align_status_rx: Arc<Mutex<Option<(i32, i32)>>>,
    z_tilt_saved: Option<ZTiltSavedStore>,
    z_cold_boot_verified: bool,
    z_motors_lost_power: bool,
    z_at_bottom_switch_plane: bool,
    z_trammed_at_motor_off: bool,
    z_at_bottom_switch_plane_at_motor_off: bool,
    z_last_known_pos: Option<f64>,
    lis2dw: Option<Lis2dwK2Driver>,
    lis2dw_mcu: Option<Arc<Mcu>>,
    lis2dw_spi_oid: u32,
    lis2dw_blocks: Arc<Mutex<Vec<Lis2dwRawBlock>>>,
    pa_log: PaPressureLogDriver,
    nozzle_cam: Option<K2NozzleCamDriver>,
    nozzle_cam_by_id_dir: PathBuf,
    smart_prime_plan: Option<SmartPrimePlan>,
    last_smart_prime: Option<SmartPrimeCalSummary>,
    slot_optical_cal_mono: FxHashMap<String, (f64, f64, f64, String)>,
    swap_tracking_arm_at_mono: f64,
    belt_tension: Option<K2BeltTensionDriver>,
    side_rfid: Option<K2SideRfidDriver>,
    rfid_notify_pending: Arc<AtomicBool>,
    _rfid_notify_btn: Option<Arc<McuButtons>>,
    extrusion_health: ExtrusionHealthMonitor,
    mech_health: MechanicalHealthMonitor,
    foc_autotune: FocServoAutotuneMonitor,
}

impl HardwareRuntime {
    /// Single source of truth for warm-Z readiness shared by `printer.k2_z_align.warm_ready`,
    /// `printer.z_tilt.warm_ready`, and `SMART_HOME_Z` so `START_PRINT` never skips
    /// `KZ_ALIGN_BOTTOM` when `SMART_HOME_Z` will reject warm mode (e.g. after manual `G28`).
    fn is_z_warm_ready(&self, saved_max: f64, macro_forces_probe: bool) -> bool {
        if !self.z_cold_boot_verified {
            return false;
        }
        let has_zt = self.z_tilt.is_some();
        let zt_app = self.z_tilt.as_ref().is_some_and(|zt| zt.applied);
        let zt_saved_ok = self
            .z_tilt
            .as_ref()
            .is_some_and(|zt| zt.has_valid_saved(saved_max));
        if !self.z_motors_lost_power {
            let z_homed_now = self
                .toolhead
                .as_ref()
                .map(|th| th.homed_axes[2])
                .unwrap_or(false);
            z_homed_now
                && (!has_zt
                    || (!macro_forces_probe
                        && (zt_app || (self.z_at_bottom_switch_plane && zt_saved_ok))))
        } else {
            self.z_last_known_pos.is_some()
                && (!has_zt
                    || (!macro_forces_probe
                        && (self.z_trammed_at_motor_off
                            || (self.z_at_bottom_switch_plane_at_motor_off && zt_saved_ok))))
        }
    }
}

const K2_SUITE_COMMANDS: &[&str] = &[
    "MOTOR_INIT",
    "MOTOR_BUS_BAUD",
    "MOTOR_STALL_MODE",
    "MOTOR_SYS_PARAM",
    "MOTOR_PARAM_STATUS",
    "MOTOR_CALIBRATE",
    "MOTOR_FAULTS",
    "MOTOR_FAULT_CHECK",
    "MOTOR_ERR_DETAIL",
    "MOTOR_CLEAR_FAULTS",
    "MOTOR_TEMPS",
    "MOTOR_E_ADDR",
    "MOTOR_VALUES",
    "MOTOR_TELEMETRY",
    "FOC_TRACE_ARM",
    "FOC_TRACE_READ",
    "MOTOR_BUS_SEND",
    "CFS_SLOTS",
    "CFS_SLOTS_CLOSE",
    "CFS_SLOT_EDIT",
    "CFS_SLOT_SET",
    "CFS_SLOT_CLEAR",
    "CFS_SLOT_INVALIDATE_CAL",
    "PRINT_MATERIAL_MISMATCH_PROMPT",
    "PRINT_START_OVERRIDE",
    "CFS_SLOT_APPLY",
    "CFS_FILAMENT_SAVE",
    "CFS_FILAMENT_DELETE",
    "CFS_TOOL_MAP",
    "PID_PROFILE",
    "CFS_STATUS",
    "CFS_QUERY",
    "CFS_FEED_START",
    "CFS_FEED_STOP",
    "CFS_PRELOAD",
    "CFS_RFID_READ",
    "CFS_PURGE_POSITION",
    "CFS_PURGE_RETURN",
    "NOZZLE_WIPE",
    "CFS_CUTTER_POSITION",
    "CFS_CUTTER_RETURN",
    "CFS_CUTTER_SENSOR",
    "CFS_CUTTER_CALIBRATE",
    "CFS_UNLOAD",
    "CFS_CUT_UNLOAD",
    "CFS_LOAD",
    "CFS_PURGE",
    "CFS_PRINT_START",
    "CFS_CHANGE_SLOT",
    "CFS_TOOLCHANGE",
    "CFS_CHANGE_RETRY",
    "CFS_SLOT_STATS",
    "CFS_RUNOUT_REFILL",
    "T0",
    "T1",
    "T2",
    "T3",
    "CHAMBER_HEAT",
    "CHAMBER_STATUS",
    "PLR_STATUS",
    "PLR_DISCARD",
    "PLR_RESUME",
    "RESUME_INTERRUPTED_PRINT",
    "SAFETY_STATUS",
    "SAFETY_TEST",
    "QUERY_FAN_CHECK",
    "QUERY_PTC_FAN_CHECK",
    "FAN_CHECK",
    "FAN_HEALTH",
    "FAN_MIN_CAL",
    "BED_POWER_CALIBRATE",
    "BED_POWER_STATUS",
    "BED_POWER_SET",
    "MAINTENANCE_STATUS",
    "MAINTENANCE_DONE",
    "FLOW_CAL_RUN",
    "CALIBRATE_FLOW",
    "CALIBRATE_RETRACTION",
    "CALIB_PICK",
    "CALIB_SET",
    "CALIB_SKIP",
    "BED_MESH_CHECK",
];

struct LiveHostAdapterView<'a>(&'a GCodeHost);

impl<'a> HostAdapter for LiveHostAdapterView<'a> {
    fn monotonic(&self) -> f64 {
        monotonic_sec()
    }
    fn pause(&mut self, _seconds: f64) {}
    fn respond_info(&mut self, msg: &str) {
        self.0.respond_info(msg);
    }
    fn respond_raw(&mut self, line: &str) {
        self.0.emit_output(line);
    }
    fn run_gcode(&mut self, _script: &str) -> Result<(), String> {
        Err("read-only HostAdapter view cannot execute G-code".into())
    }
    fn print_state(&self) -> PrintStateSnapshot {
        self.0.build_print_state_snapshot()
    }
    fn toolhead_state(&self) -> ToolheadSnapshot {
        self.0.build_toolhead_snapshot()
    }
    fn fan_state(&self, name: &str) -> Option<FanReading> {
        self.0.lookup_fan_reading(name)
    }
    fn nozzle_filament_detected(&self) -> Option<bool> {
        self.0.lookup_nozzle_filament_detected()
    }
    fn cutter_switch_returned(&self) -> Option<bool> {
        self.0.lookup_cutter_switch_returned(false)
    }
    fn set_chamber_heater(&mut self, _target: f64, _max_power: f64) {}
    fn set_toolhead_z_position(&mut self, _new_z: f64) {}
    fn past_extruder_position(&self) -> Option<f64> {
        Some(self.0.live_toolhead_position()[3])
    }
    fn purge_fan_config(&self) -> (i64, BTreeMap<String, i64>) {
        self.0.lookup_purge_fan_config()
    }
    fn chamber_fan_state(&self) -> Option<(f64, i64)> {
        self.0.lookup_chamber_fan_state()
    }
    fn bed_mesh_state(&self) -> Option<JsonValue> {
        self.0.lookup_bed_mesh_plr_state()
    }
    fn has_extruder_fan_pin(&self) -> bool {
        self.0.config.has_section("output_pin extruder_fan")
    }
    fn z_frame_state(&self) -> (Option<PlrZFrame>, f64, Option<Vec<f64>>) {
        self.0.lookup_z_frame_state()
    }
}

struct LiveHostAdapterMut<'a>(&'a mut GCodeHost);

impl<'a> HostAdapter for LiveHostAdapterMut<'a> {
    fn monotonic(&self) -> f64 {
        monotonic_sec()
    }
    fn wall_time(&self) -> f64 {
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_secs_f64())
            .unwrap_or_else(|_| monotonic_sec())
    }
    fn pause(&mut self, seconds: f64) {
        if seconds <= 0.0 {
            return;
        }
        if self.0.is_all_mcus_simulated() {
            std::thread::sleep(Duration::from_secs_f64(seconds.min(0.005)));
            return;
        }
        let deadline = monotonic_sec() + seconds;
        loop {
            match self.0.poll_blocking_wait_preemption() {
                Ok(true) | Err(_) => return,
                Ok(false) => {}
            }
            let remaining = deadline - monotonic_sec();
            if remaining <= 0.0 {
                return;
            }
            std::thread::sleep(Duration::from_secs_f64(remaining.min(0.05)));
        }
    }
    fn respond_info(&mut self, msg: &str) {
        self.0.respond_info(msg);
    }
    fn respond_raw(&mut self, line: &str) {
        self.0.emit_output(line);
    }
    fn run_gcode(&mut self, script: &str) -> Result<(), String> {
        self.0.run_script(script).map_err(|e| e.0)
    }
    fn print_state(&self) -> PrintStateSnapshot {
        self.0.build_print_state_snapshot()
    }
    fn toolhead_state(&self) -> ToolheadSnapshot {
        self.0.build_toolhead_snapshot()
    }
    fn fan_state(&self, name: &str) -> Option<FanReading> {
        self.0.lookup_fan_reading(name)
    }
    fn nozzle_filament_detected(&self) -> Option<bool> {
        self.0.lookup_nozzle_filament_detected()
    }
    fn cutter_switch_returned(&self) -> Option<bool> {
        self.0.lookup_cutter_switch_returned(true)
    }
    fn set_chamber_heater(&mut self, target: f64, max_power: f64) {
        let clamped_mp = max_power.clamp(0.0, 1.0);
        if let Some(ref mut hw) = self.0.hw {
            if let Some(h) = hw.heater_mgr.heaters.get("heater_generic chamber_heater") {
                h.set_max_power_override(clamped_mp);
                let _ = h.set_temp(target);
                if h.pwm.as_ref().is_some_and(|p| p.mcu.is_fileoutput()) {
                    let _ = h.handle_temperature_sample(monotonic_sec(), target.max(25.0));
                }
            }
        } else if let Some(vh) = self.0.heaters.get_mut("heater_generic chamber_heater") {
            vh.target = target;
            vh.power = if target > 0.0 { clamped_mp } else { 0.0 };
        }
    }
    fn set_heater_pid(
        &mut self,
        heater: &str,
        kp: f64,
        ki: f64,
        kd: f64,
        max_power: Option<f64>,
    ) {
        if let Some(ref mut hw) = self.0.hw {
            let key = if hw.heater_mgr.heaters.contains_key(heater) {
                heater.to_string()
            } else {
                format!("heater_generic {}", heater)
            };
            if let Some(h) = hw.heater_mgr.heaters.get(&key) {
                let spec = hw.heater_pid_specs.get(&key).cloned().unwrap_or(HeaterPidSpec {
                    max_power: h.max_power,
                    smooth_time: h.smooth_time,
                    high_temp_value: 280.0,
                    high_gains: None,
                });
                let mp = max_power.unwrap_or(spec.max_power).clamp(0.0, 1.0);
                h.set_control_bumpless_pid(ControlPid::new(
                    mp,
                    spec.smooth_time,
                    kp,
                    ki,
                    kd,
                    spec.high_temp_value,
                    spec.high_gains,
                ));
            }
        }
    }
    fn set_bed_test_target(
        &mut self,
        target: f64,
        max_power: f64,
        wait: bool,
    ) -> Result<(), String> {
        if let Some(ref hw) = self.0.hw {
            if let Some(h) = hw.heater_mgr.heaters.get("heater_bed") {
                h.set_max_power_override(max_power);
            }
        }
        let cmd = if wait {
            format!("M190 S{target:.1}")
        } else {
            format!("M140 S{target:.1}")
        };
        self.0.run_script(&cmd).map_err(|e| e.0)
    }
    fn restore_gcode_move_state(&mut self, state: &crate::k2_cfs_hark::PlrGcodeState) -> Result<(), String> {
        let coord = if state.absolute_coord { "G90" } else { "G91" };
        let ext = if state.absolute_extrude { "M82" } else { "M83" };
        let speed_pct = crate::k2_cfs_hark::plr_speed_factor_to_percent(state.speed_factor);
        let extrude_pct = (state.extrude_factor * 100.0).round().clamp(1.0, 500.0) as i64;
        let feed_mm_min = (state.speed * 60.0).max(1.0);
        // `build_toolhead_snapshot` records `homing_origin` in `base_position` (matching Klipper's total offset).
        self.0
            .run_script(&format!(
                "{coord}\n{ext}\nSET_GCODE_OFFSET X={:.4} Y={:.4} Z={:.4} MOVE=0\nM220 S{speed_pct}\nM221 S{extrude_pct}\nG92 E{:.5}\nG1 F{feed_mm_min:.1}",
                state.base_position[0],
                state.base_position[1],
                state.base_position[2],
                state.last_position[3] - state.base_position[3],
            ))
            .map_err(|e| e.0)
    }
    fn run_pid_autotune(&mut self, heater: &str, target: f64) -> Result<(f64, f64, f64), String> {
        self.0.calibrate_heater_pid(heater, target).map_err(|e| e.0)
    }
    fn set_toolhead_z_position(&mut self, new_z: f64) {
        self.0.gcode_move.position[2] = new_z;
        self.0.gcode_move.gcode_position[2] = new_z - self.0.gcode_move.homing_origin[2];
        if !self.0.gcode_move.homed_axes.contains('z') {
            self.0.gcode_move.homed_axes.push('z');
        }
        if let Some(ref mut hw) = self.0.hw {
            if let Some(ref mut th) = hw.toolhead {
                let mut p = th.position();
                p[2] = new_z;
                let _ = th.set_position(p, "z");
            }
        }
    }
    fn read_wake_pin(&mut self, chip: &str, pin: &str) -> Result<u8, String> {
        self.0.query_wake_pin_gpio(chip, pin)
    }
    fn set_wake_pin(&mut self, chip: &str, pin: &str, level: u8) -> Result<(), String> {
        self.0.write_wake_pin_gpio(chip, pin, level)
    }
    fn past_extruder_position(&self) -> Option<f64> {
        Some(self.0.live_toolhead_position()[3])
    }
    fn purge_fan_config(&self) -> (i64, BTreeMap<String, i64>) {
        self.0.lookup_purge_fan_config()
    }
    fn chamber_fan_state(&self) -> Option<(f64, i64)> {
        self.0.lookup_chamber_fan_state()
    }
    fn bed_mesh_state(&self) -> Option<JsonValue> {
        self.0.lookup_bed_mesh_plr_state()
    }
    fn restore_bed_mesh(&mut self, mesh: Option<&JsonValue>) -> Result<(), String> {
        self.0.restore_bed_mesh_from_plr(mesh)
    }
    fn has_extruder_fan_pin(&self) -> bool {
        self.0.config.has_section("output_pin extruder_fan")
    }
    fn z_frame_state(&self) -> (Option<PlrZFrame>, f64, Option<Vec<f64>>) {
        self.0.lookup_z_frame_state()
    }
}

fn query_mcu_gpio_pin(mcu: &Arc<Mcu>, chip_oid: u32, pin: &str) -> Result<u8, String> {
    if mcu.is_fileoutput() {
        return Ok(0);
    }
    let cmd = format!("query_gpio_status oid={} gpio_pin={}", chip_oid, pin);
    let resp = mcu
        .serial
        .send_with_response(&cmd, "gpio_status", Some(chip_oid), mcu.command_timeout)
        .map_err(|e| e.to_string())?;
    Ok((resp.msg.get_u32("status").unwrap_or(0) & 1) as u8)
}

fn update_mcu_digital_pin(mcu: &Arc<Mcu>, oid: u32, level: u8) -> Result<(), String> {
    let cmd = format!("update_digital_out oid={} value={}", oid, level & 1);
    let bytes = mcu
        .serial
        .msgparser
        .read()
        .unwrap()
        .create_command(&cmd)
        .map_err(|e| e.to_string())?;
    mcu.serial.raw_send(&bytes, 0, 0, None);
    Ok(())
}

impl GCodeHost {
    /// Whether any physical/simulated `[mcu]` section is present in the loaded config.
    pub fn has_mcu_config(&self) -> bool {
        self.config.has_section("mcu")
            || !self.config.sections_with_prefix("mcu ").is_empty()
    }

    pub fn is_all_mcus_simulated(&self) -> bool {
        match self.hw {
            Some(ref hw) => hw.registry.iter().all(|(_, m)| m.is_fileoutput()),
            None => true,
        }
    }

    /// Last `SecondarySync` calibration print-time for the named MCU (used by SIL tests).
    pub fn mcu_last_sync_time(&self, mcu_name: &str) -> Option<f64> {
        self.hw
            .as_ref()
            .and_then(|hw| hw.registry.get(mcu_name))
            .and_then(|m| match &m.clocksync {
                crate::clocksync::McuClockSync::Secondary(s) => {
                    Some(s.read().unwrap().last_sync_time)
                }
                _ => None,
            })
    }

    /// True when at least one physical hardware UART MCU (`path != "/dev/null"`) attached to an
    /// already-configured `is_config == 1` state from before a warm Linux OS reboot.
    pub fn has_real_uart_attached_existing_config(&self) -> bool {
        let Some(ref hw) = self.hw else {
            return false;
        };
        hw.registry.iter().any(|(_, mcu)| {
            mcu.attached_existing_config()
                && matches!(
                    mcu.transport,
                    McuTransport::Uart { ref path, .. } if path != "/dev/null"
                )
        })
    }

    /// True when `assemble_hardware` failed on a physical hardware UART MCU (`path != "/dev/null"`)
    /// retained in `failed_registry` (e.g. stale `is_shutdown=1` watchdog after a warm OS reboot).
    pub fn failed_registry_has_real_uart(&self) -> bool {
        let Some(ref reg) = self.failed_registry else {
            return false;
        };
        reg.iter().any(|(_, mcu)| {
            matches!(
                mcu.transport,
                McuTransport::Uart { ref path, .. } if path != "/dev/null"
            )
        })
    }

    /// Cloneable lock-free handle for `webhooks` `force_stop_homing`.
    pub fn homing_abort_controller(&self) -> Option<HomingAbortController> {
        self.hw
            .as_ref()
            .and_then(|hw| hw.toolhead.as_ref())
            .map(|th| th.homing_abort_controller())
    }

    /// Return a lock-free `zdown_force_stop` abort callback (`[k2_z_align]` webhook) returning
    /// `was_active` and dispatching `z_align_force_stop` immediately to the MCU.
    pub fn z_align_abort_handler(&self) -> Option<Arc<dyn Fn() -> bool + Send + Sync>> {
        let hw = self.hw.as_ref()?;
        hw.z_align.as_ref()?;
        let active_flag = Arc::clone(&hw.z_align_active_flag);
        let abort_flag = Arc::clone(&hw.z_align_abort_flag);
        let mcu_opt = hw.z_align_mcu.clone();
        let oid = hw.z_align_oid;
        Some(Arc::new(move || {
            let was_active = active_flag.swap(false, Ordering::AcqRel);
            abort_flag.store(true, Ordering::Release);
            if let Some(ref mcu) = mcu_opt {
                if !mcu.is_fileoutput() {
                    if let Ok(b) = mcu
                        .serial
                        .msgparser
                        .read()
                        .unwrap()
                        .create_command(&format!("z_align_force_stop oid={}", oid))
                    {
                        mcu.serial.raw_send(&b, 0, 0, None);
                    }
                }
            }
            was_active
        }))
    }

    /// Assemble and connect all MCUs, heaters, sensors, fans, output pins, steppers, `Toolhead`,
    /// `K2Drivers`, and `K2CfsHarkSuite` from the active `KlipperConfig`.
    ///
    /// If MCU attach or `finalize_all` fails (e.g. an MCU booted in `is_shutdown=1`), connected
    /// MCU handles are retained in `self.failed_registry` so `FIRMWARE_RESTART` can send `"reset"`!
    pub fn assemble_hardware(&mut self) -> Result<(), String> {
        self.failed_registry = None;
        self.failed_toolhead = None;
        if !self.has_mcu_config() {
            return Ok(());
        }
        let mut registry = McuRegistry::new();
        let mut hold_toolhead: Option<Toolhead> = None;
        match self.assemble_hardware_with_registry(&mut registry, &mut hold_toolhead) {
            Ok(()) => Ok(()),
            Err(err) => {
                // Retain `hold_toolhead` alongside `registry` because `Toolhead::drop` calls
                // `mcu.serial.disconnect()` — keeping it alive preserves open MCU serialqueues
                // until `shutdown_hardware(true)` sends `"reset"` on `FIRMWARE_RESTART`!
                self.failed_toolhead = hold_toolhead;
                self.failed_registry = Some(registry);
                Err(err)
            }
        }
    }

    fn assemble_hardware_with_registry(
        &mut self,
        registry: &mut McuRegistry,
        hold_toolhead: &mut Option<Toolhead>,
    ) -> Result<(), String> {
        if self.config.has_section("duplicate_pin_override") {
            if let Ok(pins_val) = self.config.get_str("duplicate_pin_override", "pins") {
                registry
                    .pins
                    .apply_duplicate_pin_override(pins_val)
                    .map_err(|e| e.to_string())?;
            }
        }
        for sec in self.config.sections_with_prefix("multi_pin ") {
            let mp_name = sec["multi_pin ".len()..].trim();
            if let Ok(raw_pins) = self.config.get_str(sec, "pins") {
                let list: Vec<String> = raw_pins
                    .split([',', '\n'])
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .map(ToString::to_string)
                    .collect();
                if !list.is_empty() {
                    registry
                        .pins
                        .register_multi_pin(mp_name, list)
                        .map_err(|e| e.to_string())?;
                }
            }
        }

        // 1. Register & identify MCUs (`mcu` first, then `mcu <subname>`).
        let mut mcu_sections: Vec<(String, String)> = Vec::new();
        if self.config.has_section("mcu") {
            mcu_sections.push(("mcu".to_string(), "mcu".to_string()));
        }
        for sec in self.config.sections_with_prefix("mcu ") {
            let sub = sec["mcu ".len()..].trim().to_string();
            if !sub.is_empty() {
                mcu_sections.push((sec.to_string(), sub));
            }
        }
        for (sec, mcu_name) in &mcu_sections {
            let serial = self.config.get_str_or(sec, "serial", "/dev/null");
            let baud = self
                .config
                .get_int_or(sec, "baud", 230_400)
                .map_err(|e| e.to_string())?
                .max(1200) as u32;
            let rm_str = self.config.get_str_or(sec, "restart_method", "command");
            let restart_method = match rm_str.trim().to_ascii_lowercase().as_str() {
                "cheetah" => RestartMethod::Cheetah,
                "arduino" => RestartMethod::Arduino,
                "rpi_usb" => RestartMethod::RpiUsb,
                "none" => RestartMethod::None,
                _ => RestartMethod::Command,
            };
            let transport = if serial == "/dev/null" {
                let chip = if mcu_name == "nozzle_mcu" {
                    "gd32f303xb"
                } else {
                    "gd32f303xe"
                };
                McuTransport::SimulatedNull {
                    dict_json: Some(full_k2_gd32_dict_json(chip)),
                    mcu_freq: 120_000_000.0,
                }
            } else if let Some(sock_p) = serial.strip_prefix("unix:") {
                McuTransport::UnixSocket {
                    path: sock_p.to_string(),
                }
            } else {
                let meta = fs::metadata(serial).map_err(|e| {
                    format!(
                        "Unable to open MCU '{}' serial port '{}': {}",
                        mcu_name, serial, e
                    )
                })?;
                if meta.file_type().is_socket() {
                    McuTransport::UnixSocket {
                        path: serial.to_string(),
                    }
                } else {
                    McuTransport::Uart {
                        path: serial.to_string(),
                        baud,
                    }
                }
            };
            registry
                .register_mcu(mcu_name, transport, restart_method)
                .map_err(|e| e.to_string())?;
        }
        registry
            .connect_all_identify()
            .map_err(|e| e.to_string())?;

        // 2. Custom thermistors, `[adc_temperature *]`, ADCs, Heaters & Passive/Host Temperature Sensors.
        let mut heater_mgr = HeaterManager::new();
        let mut adc_pool = McuAdcPool::new();
        let mut adc_channels: BTreeMap<String, Arc<McuAdc>> = BTreeMap::new();
        let mut heater_pid_specs = FxHashMap::default();

        for sec in self.config.sections_with_prefix("thermistor ") {
            let t_name = sec["thermistor ".len()..].trim().to_string();
            let t1 = self.config.get_f64(sec, "temperature1").map_err(|e| e.to_string())?;
            let r1 = self.config.get_f64(sec, "resistance1").map_err(|e| e.to_string())?;
            let th = if self.config.has_option(sec, "beta") {
                let beta = self.config.get_f64(sec, "beta").map_err(|e| e.to_string())?;
                SteinhartHartThermistor::from_beta(4700.0, 0.0, t1, r1, beta)
                    .map_err(|e| e.to_string())?
            } else {
                let t2 = self.config.get_f64(sec, "temperature2").map_err(|e| e.to_string())?;
                let r2 = self.config.get_f64(sec, "resistance2").map_err(|e| e.to_string())?;
                let t3 = self.config.get_f64(sec, "temperature3").map_err(|e| e.to_string())?;
                let r3 = self.config.get_f64(sec, "resistance3").map_err(|e| e.to_string())?;
                SteinhartHartThermistor::from_three_points(4700.0, 0.0, t1, r1, t2, r2, t3, r3)
                    .map_err(|e| e.to_string())?
            };
            heater_mgr.custom_thermistors.insert(t_name, th);
        }

        for sec in self.config.sections_with_prefix("adc_temperature ") {
            let a_name = sec["adc_temperature ".len()..].trim().to_string();
            let is_voltage = self.config.has_option(sec, "voltage1");
            let mut table = Vec::new();
            let mut idx = 1usize;
            loop {
                let t_key = format!("temperature{idx}");
                if !self.config.has_option(sec, &t_key) {
                    break;
                }
                let temp = self.config.get_f64(sec, &t_key).map_err(|e| e.to_string())?;
                let val_key = if is_voltage {
                    format!("voltage{idx}")
                } else {
                    format!("resistance{idx}")
                };
                let val = self.config.get_f64(sec, &val_key).map_err(|e| e.to_string())?;
                table.push((temp, val));
                idx += 1;
            }
            let lin = if is_voltage {
                let adc_v = self.config.get_f64_or(sec, "adc_voltage", 5.0).map_err(|e| e.to_string())?;
                let v_off = self
                    .config
                    .get_f64_or(sec, "voltage_offset", 0.0)
                    .map_err(|e| e.to_string())?;
                LinearAdcTemperature::from_voltage_table(adc_v, v_off, &table)
                    .map_err(|e| e.to_string())?
            } else {
                let pullup = self
                    .config
                    .get_f64_or(sec, "pullup_resistor", 4700.0)
                    .map_err(|e| e.to_string())?;
                let inline_r = self
                    .config
                    .get_f64_or(sec, "inline_resistor", 0.0)
                    .map_err(|e| e.to_string())?;
                LinearAdcTemperature::from_resistance_table(pullup, inline_r, &table)
                    .map_err(|e| e.to_string())?
            };
            heater_mgr.custom_adc_tables.insert(a_name, lin);
        }

        let mut heater_defs: Vec<(String, String, String)> = Vec::new();
        if self.config.has_section("extruder")
            && self.config.has_option("extruder", "heater_pin")
            && self.config.has_option("extruder", "sensor_pin")
        {
            heater_defs.push(("extruder".into(), "extruder".into(), "T".into()));
        }
        if self.config.has_section("heater_bed")
            && self.config.has_option("heater_bed", "heater_pin")
            && self.config.has_option("heater_bed", "sensor_pin")
        {
            heater_defs.push(("heater_bed".into(), "heater_bed".into(), "B".into()));
        }
        for sec in self.config.sections_with_prefix("heater_generic ") {
            if self.config.has_option(sec, "heater_pin")
                && self.config.has_option(sec, "sensor_pin")
            {
                let short = sec["heater_generic ".len()..].trim().to_string();
                let gid = self.config.get_str_or(sec, "gcode_id", "").to_string();
                heater_defs.push((sec.to_string(), short, gid));
            }
        }

        for (sec, short_name, gcode_id) in heater_defs {
            let hpin_str = self.config.get_str(&sec, "heater_pin").map_err(|e| e.to_string())?;
            let hpin_pp = registry
                .pins
                .lookup_pin(hpin_str, true, false, None)
                .map_err(|e| e.to_string())?;
            let hmcu = registry
                .get(&hpin_pp.chip_name)
                .cloned()
                .ok_or_else(|| format!("Unknown MCU '{}' on {}", hpin_pp.chip_name, sec))?;

            let pwm_cycle = self
                .config
                .get_f64_or(&sec, "pwm_cycle_time", 0.100)
                .map_err(|e| e.to_string())?;
            let max_power = self
                .config
                .get_f64_or(&sec, "max_power", 1.0)
                .map_err(|e| e.to_string())?;
            let smooth_time = self
                .config
                .get_f64_or(&sec, "smooth_time", 1.0)
                .map_err(|e| e.to_string())?;
            let min_temp = self
                .config
                .get_f64_or(&sec, "min_temp", -273.15)
                .map_err(|e| e.to_string())?;
            let max_temp = self
                .config
                .get_f64_or(&sec, "max_temp", 99_999_999.9)
                .map_err(|e| e.to_string())?;
            let min_extrude = self
                .config
                .get_f64_or(&sec, "min_extrude_temp", 170.0)
                .map_err(|e| e.to_string())?;

            let pwm = McuPwm::new(Arc::clone(&hmcu), &hpin_pp, pwm_cycle, 5.0, false, 0.0, 0.0);

            let sensor_type = self.config.get_str(&sec, "sensor_type").map_err(|e| e.to_string())?;
            let pullup = self
                .config
                .get_f64_or(&sec, "pullup_resistor", 4700.0)
                .map_err(|e| e.to_string())?;
            let inline_res = self
                .config
                .get_f64_or(&sec, "inline_resistor", 0.0)
                .map_err(|e| e.to_string())?;
            let spin_str = self.config.get_str(&sec, "sensor_pin").map_err(|e| e.to_string())?;
            let spin_pp = registry
                .pins
                .lookup_pin(spin_str, false, false, Some("adc"))
                .map_err(|e| e.to_string())?;
            let smcu = registry
                .get(&spin_pp.chip_name)
                .cloned()
                .ok_or_else(|| format!("Unknown sensor MCU '{}' on {}", spin_pp.chip_name, sec))?;
            let mcu_chip = smcu.get_constant_str("MCU");
            let converter = resolve_temperature_converter(
                sensor_type,
                pullup,
                inline_res,
                3.3,
                0.0,
                mcu_chip.as_deref(),
                &heater_mgr.custom_thermistors,
                &heater_mgr.custom_adc_tables,
            )
            .map_err(|e| e.to_string())?;

            let ctrl_kind = self
                .config
                .get_str_or(&sec, "control", "pid")
                .to_ascii_lowercase();
            let high_val = self
                .config
                .get_f64_or(&sec, "high_temp_value", 280.0)
                .map_err(|e| e.to_string())?;
            let high_gains = if self.config.has_option(&sec, "pid_kp_high_temp") {
                Some((
                    self.config
                        .get_f64(&sec, "pid_kp_high_temp")
                        .map_err(|e| e.to_string())?,
                    self.config
                        .get_f64(&sec, "pid_ki_high_temp")
                        .map_err(|e| e.to_string())?,
                    self.config
                        .get_f64(&sec, "pid_kd_high_temp")
                        .map_err(|e| e.to_string())?,
                ))
            } else {
                None
            };
            heater_pid_specs.insert(
                sec.clone(),
                HeaterPidSpec {
                    max_power,
                    smooth_time,
                    high_temp_value: high_val,
                    high_gains,
                },
            );

            let control = if ctrl_kind == "watermark" {
                let delta = self
                    .config
                    .get_f64_or(&sec, "max_delta", 2.0)
                    .map_err(|e| e.to_string())?;
                HeaterControl::Watermark(ControlBangBang::new(max_power, delta))
            } else {
                let kp = self
                    .config
                    .get_f64_or(&sec, "pid_kp", 15.0)
                    .map_err(|e| e.to_string())?;
                let ki = self
                    .config
                    .get_f64_or(&sec, "pid_ki", 1.0)
                    .map_err(|e| e.to_string())?;
                let kd = self
                    .config
                    .get_f64_or(&sec, "pid_kd", 50.0)
                    .map_err(|e| e.to_string())?;
                HeaterControl::Pid(ControlPid::new(
                    max_power,
                    smooth_time,
                    kp,
                    ki,
                    kd,
                    high_val,
                    high_gains,
                ))
            };

            let vh_sec = format!("verify_heater {}", short_name);
            let verify = if self.config.has_section(&vh_sec) {
                let def_err = 120.0;
                let def_gt = if sec == "heater_bed" { 60.0 } else { 20.0 };
                Some(VerifyHeater::new(
                    &sec,
                    self.config.get_f64_or(&vh_sec, "max_error", def_err).map_err(|e| e.to_string())?,
                    self.config
                        .get_f64_or(&vh_sec, "check_gain_time", def_gt)
                        .map_err(|e| e.to_string())?,
                    self.config.get_f64_or(&vh_sec, "hysteresis", 5.0).map_err(|e| e.to_string())?,
                    self.config.get_f64_or(&vh_sec, "heating_gain", 2.0).map_err(|e| e.to_string())?,
                ))
            } else {
                Some(VerifyHeater::for_extruder_default(&sec))
            };

            let heater = Heater::new(
                &sec,
                &gcode_id,
                min_temp,
                max_temp,
                min_extrude,
                max_power,
                smooth_time,
                pwm_cycle,
                Some(pwm),
                converter,
                control,
                verify,
            );
            let is_extruder = sec == "extruder";
            let default_ff_gain = if is_extruder { 0.0065 } else { 0.0 };
            let default_fan_gain = if is_extruder { 0.045 } else { 0.0 };
            let ff_gain = self
                .config
                .get_f64_or(&sec, "flow_feedforward_gain", default_ff_gain)
                .map_err(|e| e.to_string())?;
            let ff_fan_gain = self
                .config
                .get_f64_or(&sec, "flow_feedforward_fan_gain", default_fan_gain)
                .map_err(|e| e.to_string())?;
            let ff_lead = self
                .config
                .get_f64_or(&sec, "flow_feedforward_lead", 1.2)
                .map_err(|e| e.to_string())?;
            let ff_win = self
                .config
                .get_f64_or(&sec, "flow_feedforward_window", 0.8)
                .map_err(|e| e.to_string())?;
            let ff_max = self
                .config
                .get_f64_or(&sec, "flow_feedforward_max", 0.35)
                .map_err(|e| e.to_string())?;
            let ff_adapt = self
                .config
                .get_bool_or(&sec, "flow_feedforward_adaptive", is_extruder)
                .map_err(|e| e.to_string())?;
            heater.set_flow_feedforward_config(HeaterFlowFeedforwardConfig {
                gain_pwm_per_mm3_s: ff_gain,
                fan_gain_pwm: ff_fan_gain,
                lead_time_s: ff_lead,
                window_s: ff_win,
                max_pwm_boost: ff_max,
                adaptive: ff_adapt,
            });
            let (min_adc, max_adc) = heater.adc_range();
            let adc = adc_pool.get_or_create(&smcu, &spin_pp.pin, min_adc, max_adc);
            adc_channels.insert(sec.clone(), Arc::clone(&adc));
            heater.attach_adc(&adc);
            heater_mgr.register_heater(heater);
        }

        for sec in self.config.sections_with_prefix("temperature_sensor ") {
            if !self.config.has_option(sec, "sensor_type") {
                continue;
            }
            let stype = self.config.get_str(sec, "sensor_type").map_err(|e| e.to_string())?;
            let min_temp = self
                .config
                .get_f64_or(sec, "min_temp", -273.15)
                .map_err(|e| e.to_string())?;
            let max_temp = self
                .config
                .get_f64_or(sec, "max_temp", 99_999_999.9)
                .map_err(|e| e.to_string())?;
            let gid = self.config.get_str(sec, "gcode_id").ok().map(ToString::to_string);

            if stype == "temperature_host" {
                let hs = HostThermalSensor::new(
                    sec,
                    self.config.get_str(sec, "sensor_path").ok(),
                    min_temp,
                    max_temp,
                );
                let _ = hs.sample();
                heater_mgr.host_sensors.insert(sec.to_string(), hs);
            } else if stype == "temperature_mcu" {
                let smcu_name = self.config.get_str_or(sec, "sensor_mcu", "mcu");
                let smcu = registry
                    .get(smcu_name)
                    .cloned()
                    .ok_or_else(|| format!("Unknown sensor_mcu '{}' on {}", smcu_name, sec))?;
                let chip = smcu.get_constant_str("MCU");
                let conv = resolve_temperature_converter(
                    "temperature_mcu",
                    4700.0,
                    0.0,
                    3.3,
                    0.0,
                    chip.as_deref(),
                    &heater_mgr.custom_thermistors,
                    &heater_mgr.custom_adc_tables,
                )
                .map_err(|e| e.to_string())?;
                let a1 = conv.calc_adc(min_temp);
                let a2 = conv.calc_adc(max_temp);
                let sensor = PassiveTempSensor::new(sec, gid, min_temp, max_temp, conv);
                let adc = adc_pool.get_or_create(&smcu, "ADC_TEMPERATURE", a1.min(a2), a1.max(a2));
                adc_channels.insert(sec.to_string(), Arc::clone(&adc));
                sensor.attach_adc(&adc);
                heater_mgr.register_passive_sensor(sensor);
            } else {
                let pullup = self
                    .config
                    .get_f64_or(sec, "pullup_resistor", 4700.0)
                    .map_err(|e| e.to_string())?;
                let inline_res = self
                    .config
                    .get_f64_or(sec, "inline_resistor", 0.0)
                    .map_err(|e| e.to_string())?;
                let spin_str = self.config.get_str(sec, "sensor_pin").map_err(|e| e.to_string())?;
                let spin_pp = registry
                    .pins
                    .lookup_pin(spin_str, false, false, Some("adc"))
                    .map_err(|e| e.to_string())?;
                let smcu = registry
                    .get(&spin_pp.chip_name)
                    .cloned()
                    .ok_or_else(|| format!("Unknown MCU '{}' on {}", spin_pp.chip_name, sec))?;
                let chip = smcu.get_constant_str("MCU");
                let conv = resolve_temperature_converter(
                    stype,
                    pullup,
                    inline_res,
                    3.3,
                    0.0,
                    chip.as_deref(),
                    &heater_mgr.custom_thermistors,
                    &heater_mgr.custom_adc_tables,
                )
                .map_err(|e| e.to_string())?;
                let a1 = conv.calc_adc(min_temp);
                let a2 = conv.calc_adc(max_temp);
                let sensor = PassiveTempSensor::new(sec, gid, min_temp, max_temp, conv);
                let adc = adc_pool.get_or_create(&smcu, &spin_pp.pin, a1.min(a2), a1.max(a2));
                adc_channels.insert(sec.to_string(), Arc::clone(&adc));
                sensor.attach_adc(&adc);
                heater_mgr.register_passive_sensor(sensor);
            }
        }

        // 3. Fans (`[fan]`, `[fan_generic *]`, `[heater_fan *]`), `[output_pin *]`, `[filament_switch_sensor *]`.
        let mut fans = FxHashMap::default();
        let mut heater_fans = Vec::new();
        let mut fan_sections: Vec<(String, bool)> = Vec::new();
        if self.config.has_section("fan") && self.config.has_option("fan", "pin") {
            fan_sections.push(("fan".to_string(), false));
        }
        for sec in self.config.sections_with_prefix("fan_generic ") {
            if self.config.has_option(sec, "pin") {
                fan_sections.push((sec.to_string(), false));
            }
        }
        for sec in self.config.sections_with_prefix("heater_fan ") {
            if self.config.has_option(sec, "pin") {
                fan_sections.push((sec.to_string(), true));
            }
        }

        for (sec, is_heater_fan) in fan_sections {
            let pin_spec = self.config.get_str(&sec, "pin").map_err(|e| e.to_string())?;
            let expanded = registry
                .pins
                .expand_pins(pin_spec, true, false)
                .map_err(|e| e.to_string())?;
            let cycle_time = self
                .config
                .get_f64_or(&sec, "cycle_time", 0.010)
                .map_err(|e| e.to_string())?;
            let hw_pwm = self
                .config
                .get_bool_or(&sec, "hardware_pwm", false)
                .map_err(|e| e.to_string())?;
            let shutdown_spd = self
                .config
                .get_f64_or(
                    &sec,
                    "shutdown_speed",
                    if is_heater_fan { 1.0 } else { 0.0 },
                )
                .map_err(|e| e.to_string())?
                .clamp(0.0, 1.0);
            let mut pwms = Vec::with_capacity(expanded.len());
            for pp in &expanded {
                let claim_spec = format!(
                    "{}{}:{}",
                    if pp.invert { "!" } else { "" },
                    pp.chip_name,
                    pp.pin
                );
                let claimed = registry
                    .pins
                    .lookup_pin(&claim_spec, true, false, None)
                    .map_err(|e| e.to_string())?;
                let fmcu = registry
                    .get(&claimed.chip_name)
                    .cloned()
                    .ok_or_else(|| format!("Unknown fan MCU '{}' on {}", claimed.chip_name, sec))?;
                pwms.push(McuPwm::new(
                    fmcu,
                    &claimed,
                    cycle_time,
                    0.0,
                    hw_pwm,
                    0.0,
                    if shutdown_spd >= 0.5 { 1.0 } else { 0.0 },
                ));
            }

            let mut enable_pins = Vec::new();
            if let Ok(en_spec) = self.config.get_str(&sec, "enable_pin") {
                for pp in registry
                    .pins
                    .expand_pins(en_spec, true, false)
                    .map_err(|e| e.to_string())?
                {
                    let claim_spec = format!(
                        "{}{}:{}",
                        if pp.invert { "!" } else { "" },
                        pp.chip_name,
                        pp.pin
                    );
                    let claimed = registry
                        .pins
                        .lookup_pin(&claim_spec, true, false, None)
                        .map_err(|e| e.to_string())?;
                    let emcu = registry
                        .get(&claimed.chip_name)
                        .cloned()
                        .ok_or_else(|| format!("Unknown enable_pin MCU on {}", sec))?;
                    enable_pins.push(McuDigitalOut::new(
                        emcu,
                        &claimed,
                        false,
                        shutdown_spd >= 0.5,
                        false,
                        0.0,
                    ));
                }
            }

            let tach = if let Ok(tach_spec) = self.config.get_str(&sec, "tachometer_pin") {
                let tpp = registry
                    .pins
                    .lookup_pin(tach_spec, false, true, None)
                    .map_err(|e| e.to_string())?;
                let tmcu = registry
                    .get(&tpp.chip_name)
                    .cloned()
                    .ok_or_else(|| format!("Unknown tachometer MCU on {}", sec))?;
                let ppr = self
                    .config
                    .get_int_or(&sec, "tachometer_ppr", 2)
                    .map_err(|e| e.to_string())?
                    .max(1) as u32;
                let poll = self
                    .config
                    .get_f64_or(&sec, "tachometer_poll_interval", 0.0015)
                    .map_err(|e| e.to_string())?;
                Some(McuPulseCounter::new(tmcu, &tpp, 1.0, poll, ppr))
            } else {
                None
            };

            let max_power = self
                .config
                .get_f64_or(&sec, "max_power", 1.0)
                .map_err(|e| e.to_string())?;
            let kick = self
                .config
                .get_f64_or(&sec, "kick_start_time", 0.1)
                .map_err(|e| e.to_string())?;
            let off_below = self
                .config
                .get_f64_or(&sec, "off_below", 0.0)
                .map_err(|e| e.to_string())?;
            let def_rpm = FanRpmControlConfig::default();
            let rpm_cfg = FanRpmControlConfig {
                max_rpm: self
                    .config
                    .get_f64_or(&sec, "rpm_max", def_rpm.max_rpm)
                    .map_err(|e| e.to_string())?
                    .max(1000.0),
                kp: self
                    .config
                    .get_f64_or(&sec, "rpm_kp", def_rpm.kp)
                    .map_err(|e| e.to_string())?
                    .max(0.0),
                ki: self
                    .config
                    .get_f64_or(&sec, "rpm_ki", def_rpm.ki)
                    .map_err(|e| e.to_string())?
                    .max(0.0),
                min_duty: self
                    .config
                    .get_f64_or(&sec, "rpm_min_duty", def_rpm.min_duty)
                    .map_err(|e| e.to_string())?
                    .clamp(0.05, 1.0),
                stall_timeout_s: self
                    .config
                    .get_f64_or(&sec, "rpm_stall_timeout", def_rpm.stall_timeout_s)
                    .map_err(|e| e.to_string())?
                    .max(0.5),
                rpm_mode: self
                    .config
                    .get_bool_or(&sec, "rpm_mode", def_rpm.rpm_mode)
                    .map_err(|e| e.to_string())?,
            };

            let fan = CoolingFan::new_with_rpm_cfg(
                &sec,
                pwms,
                enable_pins,
                tach,
                max_power,
                kick,
                off_below,
                rpm_cfg,
            );
            fans.insert(sec.clone(), Arc::clone(&fan));

            if is_heater_fan {
                let heater_list_raw = self.config.get_str_or(&sec, "heater", "extruder");
                let mut watch_heaters = Vec::new();
                for h_tok in heater_list_raw.split(',').map(str::trim).filter(|s| !s.is_empty()) {
                    if let Some(h) = heater_mgr
                        .heaters
                        .get(h_tok)
                        .or_else(|| heater_mgr.heaters.get(&format!("heater_generic {}", h_tok)))
                    {
                        watch_heaters.push(Arc::clone(h));
                    }
                }
                let h_temp = self
                    .config
                    .get_f64_or(&sec, "heater_temp", 50.0)
                    .map_err(|e| e.to_string())?;
                let f_spd = self
                    .config
                    .get_f64_or(&sec, "fan_speed", 1.0)
                    .map_err(|e| e.to_string())?;
                heater_fans.push(HeaterFan::new(fan, watch_heaters, h_temp, f_spd));
            }
        }

        let mut output_pins = FxHashMap::default();
        for sec in self.config.sections_with_prefix("output_pin ") {
            if !self.config.has_option(sec, "pin") {
                continue;
            }
            let pin_spec = self.config.get_str(sec, "pin").map_err(|e| e.to_string())?;
            let is_pwm = self
                .config
                .get_bool_or(sec, "pwm", false)
                .map_err(|e| e.to_string())?;
            let scale = self
                .config
                .get_f64_or(sec, "scale", 1.0)
                .map_err(|e| e.to_string())?
                .max(1.0e-6);
            let init_val = self
                .config
                .get_f64_or(sec, "value", 0.0)
                .map_err(|e| e.to_string())?;
            let shut_val = self
                .config
                .get_f64_or(sec, "shutdown_value", 0.0)
                .map_err(|e| e.to_string())?;
            let expanded = registry
                .pins
                .expand_pins(pin_spec, true, false)
                .map_err(|e| e.to_string())?;

            let out_pin = if is_pwm {
                let cycle_time = self
                    .config
                    .get_f64_or(sec, "cycle_time", 0.100)
                    .map_err(|e| e.to_string())?;
                let hw_pwm = self
                    .config
                    .get_bool_or(sec, "hardware_pwm", false)
                    .map_err(|e| e.to_string())?;
                let mut pwms = Vec::with_capacity(expanded.len());
                for pp in &expanded {
                    let claim_spec = format!(
                        "{}{}:{}",
                        if pp.invert { "!" } else { "" },
                        pp.chip_name,
                        pp.pin
                    );
                    let claimed = registry
                        .pins
                        .lookup_pin(&claim_spec, true, false, None)
                        .map_err(|e| e.to_string())?;
                    let pmcu = registry
                        .get(&claimed.chip_name)
                        .cloned()
                        .ok_or_else(|| format!("Unknown output_pin MCU on {}", sec))?;
                    let norm_init = (init_val / scale).clamp(0.0, 1.0);
                    let norm_shut = if (shut_val / scale) >= 0.5 { 1.0 } else { 0.0 };
                    pwms.push(McuPwm::new(
                        pmcu,
                        &claimed,
                        cycle_time,
                        0.0,
                        hw_pwm,
                        norm_init,
                        norm_shut,
                    ));
                }
                OutputPin::new_pwm(sec, pwms, scale, init_val, shut_val)
            } else {
                let b_init = (init_val / scale) >= 0.5;
                let b_shut = (shut_val / scale) >= 0.5;
                let mut digs = Vec::with_capacity(expanded.len());
                for pp in &expanded {
                    let claim_spec = format!(
                        "{}{}:{}",
                        if pp.invert { "!" } else { "" },
                        pp.chip_name,
                        pp.pin
                    );
                    let claimed = registry
                        .pins
                        .lookup_pin(&claim_spec, true, false, None)
                        .map_err(|e| e.to_string())?;
                    let dmcu = registry
                        .get(&claimed.chip_name)
                        .cloned()
                        .ok_or_else(|| format!("Unknown output_pin MCU on {}", sec))?;
                    digs.push(McuDigitalOut::new(dmcu, &claimed, b_init, b_shut, false, 0.0));
                }
                OutputPin::new_digital(sec, digs, b_init, b_shut)
            };
            output_pins.insert(sec.to_string(), out_pin);
        }

        let mut filament_sensors = FxHashMap::default();
        let mut buttons = Vec::new();
        for sec in self.config.sections_with_prefix("filament_switch_sensor ") {
            if !self.config.has_option(sec, "switch_pin") {
                continue;
            }
            let sw_spec = self.config.get_str(sec, "switch_pin").map_err(|e| e.to_string())?;
            let pp = registry
                .pins
                .lookup_pin(sw_spec, true, true, None)
                .map_err(|e| e.to_string())?;
            let bmcu = registry
                .get(&pp.chip_name)
                .cloned()
                .ok_or_else(|| format!("Unknown switch_pin MCU on {}", sec))?;
            let pause_on_runout = self
                .config
                .get_bool_or(sec, "pause_on_runout", true)
                .map_err(|e| e.to_string())?;
            let runout_gcode = self
                .config
                .get_multiline(sec, "runout_gcode")
                .ok()
                .map(ToString::to_string);
            let insert_gcode = self
                .config
                .get_multiline(sec, "insert_gcode")
                .ok()
                .map(ToString::to_string);
            let fs_obj = FilamentSwitchSensor::new(
                sec,
                pause_on_runout,
                runout_gcode,
                insert_gcode,
                bmcu.is_fileoutput(),
            );
            let fs_cb = Arc::clone(&fs_obj);
            let btn = McuButtons::new(
                bmcu,
                vec![(
                    pp,
                    Arc::new(move |_pt, state| {
                        fs_cb.note_filament_present(state);
                    }),
                )],
            );
            buttons.push(btn);
            filament_sensors.insert(sec.to_string(), fs_obj);
        }

        let cutter_switch_state: Arc<Mutex<Option<bool>>> = Arc::new(Mutex::new(None));
        let mut cutter_pin_query: Option<(Arc<Mcu>, String, bool, u32)> = None;
        if self.config.has_section("k2_cfs") {
            let c_spec = self
                .config
                .get_str_or("k2_cfs", "cutter_switch_pin", "!nozzle_mcu:PB9");
            if let Ok(cpp) = registry.pins.lookup_pin(c_spec, true, true, None) {
                if let Some(cmcu) = registry.get(&cpp.chip_name).cloned() {
                    let q_oid = cmcu.create_oid();
                    let pin_name = cpp.pin.clone();
                    let inv = cpp.invert;
                    let cs_arc = Arc::clone(&cutter_switch_state);
                    let btn = McuButtons::new(
                        Arc::clone(&cmcu),
                        vec![(
                            cpp,
                            Arc::new(move |_pt, state| {
                                *cs_arc.lock().unwrap() = Some(state);
                            }),
                        )],
                    );
                    buttons.push(btn);
                    cutter_pin_query = Some((cmcu, pin_name, inv, q_oid));
                }
            }
        }

        // 4. Motion Engine (`Toolhead`), Steppers, Endstops, Shaper, BedMesh, ZTilt & ScrewsTilt.
        let primary_mcu = registry
            .primary_mcu()
            .cloned()
            .ok_or_else(|| "No primary [mcu] configured".to_string())?;

        let kin_str = self
            .config
            .get_str_or("printer", "kinematics", "none")
            .to_ascii_lowercase();
        let mut stepper_configs = FxHashMap::default();
        let mut endstops = FxHashMap::default();
        let mut stepper_oid_by_name: FxHashMap<String, u32> = FxHashMap::default();

        let toolhead = if kin_str != "none" && self.config.has_section("stepper_x") {
            let kin_kind = if kin_str == "corexy" {
                KinematicsKind::CoreXY
            } else {
                KinematicsKind::Cartesian
            };
            let min_x = self.config.get_f64_or("stepper_x", "position_min", 0.0).unwrap_or(0.0);
            let max_x = self.config.get_f64_or("stepper_x", "position_max", 350.0).unwrap_or(350.0);
            let min_y = self.config.get_f64_or("stepper_y", "position_min", 0.0).unwrap_or(0.0);
            let max_y = self.config.get_f64_or("stepper_y", "position_max", 350.0).unwrap_or(350.0);
            let min_z = self.config.get_f64_or("stepper_z", "position_min", 0.0).unwrap_or(0.0);
            let max_z = self.config.get_f64_or("stepper_z", "position_max", 350.0).unwrap_or(350.0);

            self.gcode_move.axis_minimum = [min_x, min_y, min_z, 0.0];
            self.gcode_move.axis_maximum = [max_x, max_y, max_z, 0.0];

            let z_taper = ZKinematicsTaperConfig {
                enabled: self
                    .config
                    .get_bool_or("printer", "z_taper_enable", false)
                    .map_err(|e| e.to_string())?,
                start_z_mm: self
                    .config
                    .get_f64_or("printer", "z_taper_start", 50.0)
                    .map_err(|e| e.to_string())?
                    .max(0.0),
                end_z_mm: self
                    .config
                    .get_f64_or("printer", "z_taper_end", max_z.max(100.0))
                    .map_err(|e| e.to_string())?,
                min_accel_scale: self
                    .config
                    .get_f64_or("printer", "z_taper_min_accel_scale", 0.45)
                    .map_err(|e| e.to_string())?
                    .clamp(0.05, 1.0),
                min_jerk_scale: self
                    .config
                    .get_f64_or("printer", "z_taper_min_jerk_scale", 0.35)
                    .map_err(|e| e.to_string())?
                    .clamp(0.05, 1.0),
                min_scv_scale: self
                    .config
                    .get_f64_or("printer", "z_taper_min_scv_scale", 0.65)
                    .map_err(|e| e.to_string())?
                    .clamp(0.10, 1.0),
            };

            let foc_envelope = FocKinematicsEnvelopeConfig {
                enabled: self
                    .config
                    .get_bool_or("printer", "foc_envelope_enable", false)
                    .map_err(|e| e.to_string())?,
                vbus_v: self
                    .config
                    .get_f64_or("printer", "foc_envelope_vbus", 24.5)
                    .map_err(|e| e.to_string())?
                    .clamp(18.0, 30.0),
                eff_mass_kg: self
                    .config
                    .get_f64_or("printer", "foc_envelope_mass_kg", 0.65)
                    .map_err(|e| e.to_string())?
                    .clamp(0.15, 5.0),
                orth_boost_max: self
                    .config
                    .get_f64_or("printer", "foc_envelope_orth_boost", 1.0)
                    .map_err(|e| e.to_string())?
                    .clamp(1.0, 1.414_213_5),
                headroom_ratio: self
                    .config
                    .get_f64_or("printer", "foc_envelope_headroom", 0.76)
                    .map_err(|e| e.to_string())?
                    .clamp(0.50, 0.78),
            };

            let th_cfg = ToolheadConfig {
                kinematics: kin_kind,
                max_velocity: self.gcode_move.max_velocity,
                max_accel: self.gcode_move.max_accel,
                max_jerk: self.gcode_move.max_jerk,
                minimum_cruise_ratio: self.gcode_move.minimum_cruise_ratio,
                square_corner_velocity: self.gcode_move.square_corner_velocity,
                max_z_velocity: self
                    .config
                    .get_f64_or("printer", "max_z_velocity", self.gcode_move.max_velocity)
                    .map_err(|e| e.to_string())?,
                max_z_accel: self
                    .config
                    .get_f64_or("printer", "max_z_accel", self.gcode_move.max_accel)
                    .map_err(|e| e.to_string())?,
                buffer_headroom: self
                    .config
                    .get_f64_or("printer", "buffer_headroom", 0.0)
                    .map_err(|e| e.to_string())?,
                limits_min: [min_x, min_y, min_z],
                limits_max: [max_x, max_y, max_z],
                z_taper,
                foc_envelope,
            };

            let mut th = Toolhead::new(Arc::clone(&primary_mcu), th_cfg).map_err(|e| e.to_string())?;

            let mut rail_defs: Vec<(String, StepperKinSpec, &'static str)> = vec![
                (
                    "stepper_x".into(),
                    if kin_kind == KinematicsKind::CoreXY {
                        StepperKinSpec::CoreXY(b'+')
                    } else {
                        StepperKinSpec::Cartesian(b'x')
                    },
                    "stepper_x",
                ),
                (
                    "stepper_y".into(),
                    if kin_kind == KinematicsKind::CoreXY {
                        StepperKinSpec::CoreXY(b'-')
                    } else {
                        StepperKinSpec::Cartesian(b'y')
                    },
                    "stepper_y",
                ),
            ];
            if self.config.has_section("stepper_z") {
                rail_defs.push(("stepper_z".into(), StepperKinSpec::Cartesian(b'z'), "stepper_z"));
            }
            for extra_z in ["stepper_z1", "stepper_z2", "stepper_z3"] {
                if self.config.has_section(extra_z) {
                    rail_defs.push((
                        extra_z.into(),
                        StepperKinSpec::Cartesian(b'z'),
                        "stepper_z",
                    ));
                }
            }

            for (sec, kin_spec, primary_rail) in rail_defs {
                let scfg = parse_stepper_section(&self.config, registry, &sec, primary_rail)?;
                let st_mcu = registry
                    .get(&scfg.step_pin.chip_name)
                    .cloned()
                    .ok_or_else(|| format!("Unknown stepper MCU on {}", sec))?;
                let en_opt = if let Ok(en_str) = self.config.get_str(&sec, "enable_pin") {
                    let epp = registry
                        .pins
                        .lookup_pin(en_str, true, false, Some("stepper_enable"))
                        .map_err(|e| e.to_string())?;
                    let emcu = registry
                        .get(&epp.chip_name)
                        .cloned()
                        .ok_or_else(|| format!("Unknown enable_pin MCU on {}", sec))?;
                    Some((emcu, epp))
                } else {
                    None
                };
                let idx = th
                    .add_kinematic_stepper(&scfg, st_mcu, en_opt, kin_spec)
                    .map_err(|e| e.to_string())?;
                stepper_oid_by_name.insert(sec.clone(), th.steppers[idx].oid);
                stepper_configs.insert(sec, scfg);
            }

            // Configure extruder stepper if present
            if self.config.has_section("extruder")
                && self.config.has_option("extruder", "step_pin")
            {
                let e_scfg =
                    parse_stepper_section(&self.config, registry, "extruder", "extruder")?;
                let e_mcu = registry
                    .get(&e_scfg.step_pin.chip_name)
                    .cloned()
                    .ok_or_else(|| "Unknown extruder MCU".to_string())?;
                let e_en = if let Ok(en_str) = self.config.get_str("extruder", "enable_pin") {
                    let epp = registry
                        .pins
                        .lookup_pin(en_str, true, false, Some("stepper_enable"))
                        .map_err(|e| e.to_string())?;
                    let emcu = registry
                        .get(&epp.chip_name)
                        .cloned()
                        .ok_or_else(|| "Unknown extruder enable_pin MCU".to_string())?;
                    Some((emcu, epp))
                } else {
                    None
                };
                let noz_d = self
                    .config
                    .get_f64_or("extruder", "nozzle_diameter", 0.400)
                    .map_err(|e| e.to_string())?;
                let fil_d = self
                    .config
                    .get_f64_or("extruder", "filament_diameter", 1.750)
                    .map_err(|e| e.to_string())?;
                let ext_kin = ExtruderKinConfig {
                    nozzle_diameter: noz_d,
                    filament_diameter: fil_d,
                    max_extrude_cross_section: self
                        .config
                        .get_f64_or("extruder", "max_extrude_cross_section", 4.0 * noz_d * noz_d)
                        .map_err(|e| e.to_string())?,
                    max_extrude_only_distance: self
                        .config
                        .get_f64_or("extruder", "max_extrude_only_distance", 50.0)
                        .map_err(|e| e.to_string())?,
                    max_e_velocity: self
                        .config
                        .get_f64_or(
                            "extruder",
                            "max_extrude_only_velocity",
                            self.gcode_move.max_velocity,
                        )
                        .map_err(|e| e.to_string())?,
                    max_e_accel: self
                        .config
                        .get_f64_or(
                            "extruder",
                            "max_extrude_only_accel",
                            self.gcode_move.max_accel,
                        )
                        .map_err(|e| e.to_string())?,
                    instant_corner_v: self
                        .config
                        .get_f64_or("extruder", "instantaneous_corner_velocity", 1.0)
                        .map_err(|e| e.to_string())?,
                    pressure_advance: self
                        .config
                        .get_f64_or("extruder", "pressure_advance", 0.0)
                        .map_err(|e| e.to_string())?,
                    pressure_advance_smooth_time: self
                        .config
                        .get_f64_or("extruder", "pressure_advance_smooth_time", 0.040)
                        .map_err(|e| e.to_string())?,
                    pa_exponent: self
                        .config
                        .get_f64_or("extruder", "pressure_advance_exponent", 1.0)
                        .map_err(|e| e.to_string())?
                        .clamp(0.25, 1.0),
                    pa_ref_velocity: self
                        .config
                        .get_f64_or("extruder", "pressure_advance_ref_velocity", 2.0)
                        .map_err(|e| e.to_string())?
                        .max(0.05),
                    pa_shaper_sync: self
                        .config
                        .get_bool_or("extruder", "pa_shaper_sync", true)
                        .map_err(|e| e.to_string())?,
                    pa_fast_smooth_time: self
                        .config
                        .get_f64_or("extruder", "pa_fast_smooth_time", 0.0)
                        .map_err(|e| e.to_string())?
                        .clamp(0.0, 0.200),
                    pa_slow_smooth_time: self
                        .config
                        .get_f64_or("extruder", "pa_slow_smooth_time", 0.095)
                        .map_err(|e| e.to_string())?
                        .clamp(0.0, 0.240),
                    pa_slow_weight: self
                        .config
                        .get_f64_or("extruder", "pa_slow_weight", 0.0)
                        .map_err(|e| e.to_string())?
                        .clamp(0.0, 0.50),
                    pa_ve_lead: self
                        .config
                        .get_f64_or("extruder", "pa_ve_lead", 0.0)
                        .map_err(|e| e.to_string())?
                        .clamp(-0.040, 0.040),
                    time_offset: self
                        .config
                        .get_f64_or("extruder", "time_offset", 0.0)
                        .map_err(|e| e.to_string())?
                        .clamp(-0.025, 0.025),
                    flow_droop_beta: self
                        .config
                        .get_f64_or("extruder", "flow_droop_beta", 0.0)
                        .map_err(|e| e.to_string())?,
                    max_flow: 0.0,
                };
                th.setup_extruder(&e_scfg, ext_kin, e_mcu, e_en)
                    .map_err(|e| e.to_string())?;
                stepper_configs.insert("extruder".to_string(), e_scfg);
            }

            // Configure X/Y/Z HomingEndstops (mapping `probe:z_virtual_endstop` to `prtouch_mainline` `step_swap_pin` `!PC7`)
            for (sec, axis_ch, axis_byte) in [
                ("stepper_x", 'x', b'x'),
                ("stepper_y", 'y', b'y'),
                ("stepper_z", 'z', b'z'),
            ] {
                if !self.config.has_section(sec) {
                    continue;
                }
                let Ok(raw_es) = self.config.get_str(sec, "endstop_pin") else {
                    continue;
                };
                let resolved_es = if raw_es.trim() == "probe:z_virtual_endstop" {
                    if self.config.has_section("prtouch_mainline") {
                        self.config
                            .get_str_or("prtouch_mainline", "step_swap_pin", "!PC7")
                    } else if self.config.has_section("prtouch_v3") {
                        self.config
                            .get_str_or("prtouch_v3", "step_swap_pin", "!PC7")
                    } else {
                        continue;
                    }
                } else {
                    raw_es
                };
                let es_pp = registry
                    .pins
                    .lookup_pin(resolved_es, true, true, Some("endstop"))
                    .map_err(|e| e.to_string())?;
                let es_mcu = registry
                    .get(&es_pp.chip_name)
                    .cloned()
                    .ok_or_else(|| format!("Unknown endstop MCU '{}' on {}", es_pp.chip_name, sec))?;
                let stepper_mcus: Vec<Arc<Mcu>> = th
                    .steppers
                    .iter()
                    .filter(|s| s.is_active_axis(axis_byte))
                    .map(|s| Arc::clone(&s.mcu))
                    .collect();
                let he = HomingEndstop::new(sec, es_mcu, &es_pp, &stepper_mcus)
                    .map_err(|e| e.to_string())?;
                endstops.insert(axis_ch, he);
            }

            // Configure GcodeArcs & FirmwareRetraction & BedMesh metadata
            if self.config.has_section("gcode_arcs") {
                th.arcs.mm_per_arc_segment = self
                    .config
                    .get_f64_or("gcode_arcs", "resolution", 1.0)
                    .map_err(|e| e.to_string())?;
            }
            if self.config.has_section("firmware_retraction") {
                th.firmware_retraction.set_params(
                    Some(
                        self.config
                            .get_f64_or("firmware_retraction", "retract_length", 0.0)
                            .map_err(|e| e.to_string())?,
                    ),
                    Some(
                        self.config
                            .get_f64_or("firmware_retraction", "retract_speed", 20.0)
                            .map_err(|e| e.to_string())?,
                    ),
                    Some(
                        self.config
                            .get_f64_or("firmware_retraction", "unretract_extra_length", 0.0)
                            .map_err(|e| e.to_string())?,
                    ),
                    Some(
                        self.config
                            .get_f64_or("firmware_retraction", "unretract_speed", 10.0)
                            .map_err(|e| e.to_string())?,
                    ),
                );
            }
            if self.config.has_section("bed_mesh") {
                th.bed_mesh.fade_start = self
                    .config
                    .get_f64_or("bed_mesh", "fade_start", 1.0)
                    .map_err(|e| e.to_string())?;
                th.bed_mesh.fade_end = self
                    .config
                    .get_f64_or("bed_mesh", "fade_end", 10.0)
                    .map_err(|e| e.to_string())?;
                th.bed_mesh.fade_target = self
                    .config
                    .get_f64_or("bed_mesh", "fade_target", 0.0)
                    .map_err(|e| e.to_string())?;
                th.bed_mesh.split_delta_z = self
                    .config
                    .get_f64_or("bed_mesh", "split_delta_z", 0.025)
                    .map_err(|e| e.to_string())?;
                th.bed_mesh.move_check_distance = self
                    .config
                    .get_f64_or("bed_mesh", "move_check_distance", 5.0)
                    .map_err(|e| e.to_string())?;
                th.sync_engine_config();
            }

            Some(th)
        } else {
            None
        };

        // 5. Leveling (`[z_tilt]`, `[screws_tilt_adjust]`, `[homing_override]`) & `K2Drivers` MCU OIDs.
        let config_dir = resolve_config_dir(&self.config);
        let z_tilt_json_path = config_dir.join("hark_z_tilt.json");

        let z_tilt = if self.config.has_section("z_tilt") {
            let z_positions = parse_xy_pair_lines(
                self.config
                    .get_multiline("z_tilt", "z_positions")
                    .map_err(|e| e.to_string())?,
            )?;
            let probe_pts = parse_xy_pair_lines(
                self.config
                    .get_multiline("z_tilt", "points")
                    .map_err(|e| e.to_string())?,
            )?;
            Some(
                ZTilt::new(
                    z_positions,
                    probe_pts,
                    self.config
                        .get_f64_or("z_tilt", "speed", 50.0)
                        .map_err(|e| e.to_string())?,
                    self.config
                        .get_f64_or("z_tilt", "horizontal_move_z", 5.0)
                        .map_err(|e| e.to_string())?,
                    self.config
                        .get_int_or("z_tilt", "retries", 0)
                        .map_err(|e| e.to_string())?
                        .max(0) as u32,
                    self.config
                        .get_f64_or("z_tilt", "retry_tolerance", 0.0)
                        .map_err(|e| e.to_string())?,
                    &z_tilt_json_path,
                )
                .map_err(|e| e.to_string())?,
            )
        } else {
            None
        };

        let z_tilt_saved = z_tilt
            .as_ref()
            .map(|zt| ZTiltSavedStore::new(&z_tilt_json_path, zt.z_positions.len()));

        let screws_tilt = if self.config.has_section("screws_tilt_adjust") {
            let mut screws = Vec::new();
            for idx in 1..=16 {
                let skey = format!("screw{}", idx);
                if !self.config.has_option("screws_tilt_adjust", &skey) {
                    break;
                }
                let coords = self
                    .config
                    .get_f64_list("screws_tilt_adjust", &skey)
                    .map_err(|e| e.to_string())?;
                if coords.len() >= 2 {
                    let nkey = format!("screw{}_name", idx);
                    let sname = self
                        .config
                        .get_str_or("screws_tilt_adjust", &nkey, &skey)
                        .to_string();
                    screws.push(([coords[0], coords[1]], sname));
                }
            }
            let thread = ScrewThread::parse(self.config.get_str_or(
                "screws_tilt_adjust",
                "screw_thread",
                "CW-M4",
            ))
            .map_err(|e| e.to_string())?;
            Some(ScrewsTiltAdjust::new(screws, thread).map_err(|e| e.to_string())?)
        } else {
            None
        };

        let homing_override = if self.config.has_section("homing_override") {
            let axes = self
                .config
                .get_str_or("homing_override", "axes", "xyz")
                .to_ascii_lowercase();
            let src = self
                .config
                .get_multiline("homing_override", "gcode")
                .map_err(|e| e.to_string())?;
            let template = CompiledTemplate::compile(src).map_err(|e| e.to_string())?;
            Some(HomingOverrideConfig {
                axes,
                template,
                in_override: false,
            })
        } else {
            None
        };

        // PRTouch (`[prtouch_mainline]` or `[prtouch_v3]`)
        let prt_sec = if self.config.has_section("prtouch_mainline") {
            Some("prtouch_mainline")
        } else if self.config.has_section("prtouch_v3") {
            Some("prtouch_v3")
        } else {
            None
        };
        let mut prtouch_pres_mcu = None;
        let mut prtouch_step_mcu = None;
        let prtouch = if let Some(sec) = prt_sec {
            let mut pcfg = PrtouchConfig::default();
            pcfg.probe_speed = self
                .config
                .get_f64_or(sec, "speed", pcfg.probe_speed)
                .map_err(|e| e.to_string())?;
            pcfg.lift_speed = self
                .config
                .get_f64_or(sec, "lift_speed", pcfg.lift_speed)
                .map_err(|e| e.to_string())?;
            pcfg.sample_retract_dist = self
                .config
                .get_f64_or(sec, "sample_retract_dist", 2.0)
                .map_err(|e| e.to_string())?;
            pcfg.home_samples = self
                .config
                .get_int_or(sec, "home_samples", pcfg.home_samples as i64)
                .map_err(|e| e.to_string())?
                .max(1) as usize;
            pcfg.home_start_z = self
                .config
                .get_f64_or(sec, "home_start_z", pcfg.home_start_z)
                .map_err(|e| e.to_string())?;
            pcfg.home_tolerance = self
                .config
                .get_f64_or(sec, "home_samples_tolerance", pcfg.home_tolerance)
                .map_err(|e| e.to_string())?;
            pcfg.home_settle_time = self
                .config
                .get_f64_or(sec, "home_settle_time", pcfg.home_settle_time)
                .map_err(|e| e.to_string())?;
            pcfg.home_followup_guard = self
                .config
                .get_f64_or(sec, "home_followup_guard", pcfg.home_followup_guard)
                .map_err(|e| e.to_string())?;
            pcfg.home_max_touches = self
                .config
                .get_int_or(sec, "home_max_touches", pcfg.home_max_touches as i64)
                .map_err(|e| e.to_string())?
                .max(0) as usize;
            pcfg.home_allowed_noisy = self
                .config
                .get_int_or(sec, "home_allowed_noisy", pcfg.home_allowed_noisy as i64)
                .map_err(|e| e.to_string())?
                .max(0) as usize;
            pcfg.probe_settle_time = self
                .config
                .get_f64_or(sec, "probe_settle_time", pcfg.probe_settle_time)
                .map_err(|e| e.to_string())?;
            pcfg.probe_arm_below_z = self
                .config
                .get_f64_or(sec, "probe_arm_below_z", pcfg.probe_arm_below_z)
                .map_err(|e| e.to_string())?;
            pcfg.probe_minimum_z = self
                .config
                .get_f64_or(sec, "probe_minimum_z", pcfg.probe_minimum_z)
                .map_err(|e| e.to_string())?;
            pcfg.probe_plane_check = self
                .config
                .get_bool_or(sec, "probe_plane_check", pcfg.probe_plane_check)
                .map_err(|e| e.to_string())?;
            pcfg.probe_plane_retries = self
                .config
                .get_int_or(sec, "probe_plane_retries", pcfg.probe_plane_retries as i64)
                .map_err(|e| e.to_string())?
                .max(0) as usize;
            pcfg.probe_tap_samples = self
                .config
                .get_int_or(sec, "probe_tap_samples", pcfg.probe_tap_samples as i64)
                .map_err(|e| e.to_string())?
                .max(1) as usize;
            pcfg.probe_tap_tolerance = self
                .config
                .get_f64_or(sec, "probe_tap_tolerance", pcfg.probe_tap_tolerance)
                .map_err(|e| e.to_string())?;
            pcfg.probe_tap_max_touches = self
                .config
                .get_int_or(
                    sec,
                    "probe_tap_max_touches",
                    pcfg.probe_tap_max_touches as i64,
                )
                .map_err(|e| e.to_string())?
                .max(0) as usize;
            pcfg.probe_tap_allowed_noisy = self
                .config
                .get_int_or(
                    sec,
                    "probe_tap_allowed_noisy",
                    pcfg.probe_tap_allowed_noisy as i64,
                )
                .map_err(|e| e.to_string())?
                .max(0) as usize;
            pcfg.no_trigger_retries = self
                .config
                .get_int_or(sec, "probe_no_trigger_retries", 0)
                .map_err(|e| e.to_string())?
                .max(0) as usize;
            pcfg.no_trigger_retry_max_distance = self
                .config
                .get_f64_or(
                    sec,
                    "probe_no_trigger_retry_max_distance",
                    pcfg.no_trigger_retry_max_distance,
                )
                .map_err(|e| e.to_string())?;
            pcfg.pres_arm_checks = self
                .config
                .get_bool_or(sec, "pres_arm_checks", pcfg.pres_arm_checks)
                .map_err(|e| e.to_string())?;
            pcfg.pres_release_timeout = self
                .config
                .get_f64_or(sec, "pres_release_timeout", pcfg.pres_release_timeout)
                .map_err(|e| e.to_string())?;
            pcfg.probe_fail_dump = self
                .config
                .get_bool_or(sec, "probe_fail_dump", pcfg.probe_fail_dump)
                .map_err(|e| e.to_string())?;
            pcfg.prth_min_fans = self
                .config
                .get_f64_or(sec, "prth_min_fans", pcfg.prth_min_fans)
                .map_err(|e| e.to_string())?;
            pcfg.cfg_regs = self
                .config
                .get_int_or(sec, "pres_cfg_regs", pcfg.cfg_regs as i64)
                .map_err(|e| e.to_string())? as u8;
            if let Ok(holds) = self.config.get_f64_list(sec, "pres_tri_hold") {
                if holds.len() >= 3 {
                    pcfg.min_hold = holds[0] as i32;
                    pcfg.max_hold = holds[1] as i32;
                    pcfg.add_hold = holds[2] as i32;
                }
            }
            pcfg.scrub_x_start = self
                .config
                .get_f64_or(sec, "scrub_x_start", pcfg.scrub_x_start)
                .map_err(|e| e.to_string())?;
            pcfg.scrub_x_end = self
                .config
                .get_f64_or(sec, "scrub_x_end", pcfg.scrub_x_end)
                .map_err(|e| e.to_string())?;
            pcfg.scrub_y_min = self
                .config
                .get_f64_or(sec, "scrub_y_min", pcfg.scrub_y_min)
                .map_err(|e| e.to_string())?;
            pcfg.scrub_y_max = self
                .config
                .get_f64_or(sec, "scrub_y_max", pcfg.scrub_y_max)
                .map_err(|e| e.to_string())?;
            if let Some(sc_z) = stepper_configs.get("stepper_z") {
                pcfg.scrub_z_max = sc_z.position_max;
            }

            let pres_swp_raw = self.config.get_str_or(sec, "pres_swap_pin", "nozzle_mcu:PA15");
            let pres_swp_pp = PinParams::parse(pres_swp_raw, true, true).map_err(|e| e.to_string())?;
            let cs0_raw = self
                .config
                .get_str_or(sec, "pres_cs0_pin", "nozzle_mcu:PB13, nozzle_mcu:PB14");
            let mut cs0_parts = cs0_raw.split(',').map(str::trim);
            let clk_pp = PinParams::parse(cs0_parts.next().unwrap_or("nozzle_mcu:PB13"), true, true)
                .map_err(|e| e.to_string())?;
            let sdo_pp = PinParams::parse(cs0_parts.next().unwrap_or("nozzle_mcu:PB14"), true, true)
                .map_err(|e| e.to_string())?;

            if let Some(pmcu) = registry.get(&pres_swp_pp.chip_name).cloned() {
                let has_prt = pmcu
                    .serial
                    .msgparser
                    .read()
                    .unwrap()
                    .get_message_by_name("config_prtouch_pres")
                    .is_some();
                if has_prt {
                    let p_oid = pmcu.create_oid();
                    pcfg.pres_oid = p_oid as u8;
                    let swp_p = pres_swp_pp.pin;
                    let clk_p = clk_pp.pin;
                    let sdo_p = sdo_pp.pin;
                    pmcu.register_config_callback(move |m| {
                        m.add_config_cmd(
                            format!(
                                "config_prtouch_pres oid={} idx=0 swp_pin={} clk_pin={} sdo_pin={}",
                                p_oid, swp_p, clk_p, sdo_p
                            ),
                            false,
                            false,
                        );
                        Ok(())
                    });
                    prtouch_pres_mcu = Some(pmcu);
                }
            }

            let step_swp_raw = self.config.get_str_or(sec, "step_swap_pin", "!PC7");
            let step_swp_pp = PinParams::parse(step_swp_raw, true, true).map_err(|e| e.to_string())?;
            if let Some(smcu) = registry.get(&step_swp_pp.chip_name).cloned() {
                let has_step = smcu
                    .serial
                    .msgparser
                    .read()
                    .unwrap()
                    .get_message_by_name("config_prtouch_step")
                    .is_some();
                if has_step {
                    let s_oid = smcu.create_oid();
                    pcfg.step_oid = s_oid as u8;
                    let x_oid = stepper_oid_by_name.get("stepper_x").copied().unwrap_or(0);
                    let y_oid = stepper_oid_by_name.get("stepper_y").copied().unwrap_or(0);
                    let z_oid = stepper_oid_by_name.get("stepper_z").copied().unwrap_or(0);
                    let swp_p = step_swp_pp.pin;
                    smcu.register_config_callback(move |m| {
                        m.add_config_cmd(
                            format!(
                                "config_prtouch_step oid={} oid_xstp={} oid_ystp={} oid_zstp={} swp_pin={}",
                                s_oid, x_oid, y_oid, z_oid, swp_p
                            ),
                            false,
                            false,
                        );
                        Ok(())
                    });
                    prtouch_step_mcu = Some(smcu);
                }
            }

            let mg_cfg = K2MeshGuardConfig {
                enabled: self
                    .config
                    .get_bool_or(sec, "mesh_guard_enabled", true)
                    .map_err(|e| e.to_string())?,
                threshold: self
                    .config
                    .get_f64_or(sec, "mesh_guard_residual", 0.08)
                    .map_err(|e| e.to_string())?,
                repeat_count: self
                    .config
                    .get_int_or(sec, "mesh_guard_samples", 2)
                    .map_err(|e| e.to_string())?
                    .max(1) as usize,
                max_points: self
                    .config
                    .get_int_or(sec, "mesh_guard_max_points", 6)
                    .map_err(|e| e.to_string())?
                    .max(1) as usize,
            };
            Some(PrtouchDriver::new(pcfg, mg_cfg))
        } else {
            None
        };

        // `[k2_z_align]`
        let z_align_status_rx: Arc<Mutex<Option<(i32, i32)>>> = Arc::new(Mutex::new(None));
        let z_align_active_flag = Arc::new(AtomicBool::new(false));
        let z_align_abort_flag = Arc::new(AtomicBool::new(false));
        let mut z_align_oid = 0u8;
        let mut z_align_mcu = None;
        let z_align = if self.config.has_section("k2_z_align") {
            let mut zcfg = K2ZAlignConfig::default();
            zcfg.allow_motion = self
                .config
                .get_bool_or("k2_z_align", "allow_motion", true)
                .map_err(|e| e.to_string())?;
            zcfg.position_endstop = self
                .config
                .get_f64_or("k2_z_align", "position_endstop", zcfg.position_endstop)
                .map_err(|e| e.to_string())?;
            zcfg.quick_speed = self
                .config
                .get_f64_or("k2_z_align", "quick_speed", zcfg.quick_speed)
                .map_err(|e| e.to_string())?;
            zcfg.slow_speed = self
                .config
                .get_f64_or("k2_z_align", "slow_speed", zcfg.slow_speed)
                .map_err(|e| e.to_string())?;
            zcfg.rising_dist = self
                .config
                .get_f64_or("k2_z_align", "rising_dist", zcfg.rising_dist)
                .map_err(|e| e.to_string())?;
            zcfg.safe_dist = self
                .config
                .get_f64_or("k2_z_align", "safe_dist", zcfg.safe_dist)
                .map_err(|e| e.to_string())?;
            zcfg.filter_count = self
                .config
                .get_int_or("k2_z_align", "filter_count", zcfg.filter_count as i64)
                .map_err(|e| e.to_string())? as u8;
            zcfg.timeout_sec = self
                .config
                .get_f64_or("k2_z_align", "timeout", zcfg.timeout_sec)
                .map_err(|e| e.to_string())?;
            zcfg.retries = self
                .config
                .get_int_or("k2_z_align", "retries", zcfg.retries as i64)
                .map_err(|e| e.to_string())?
                .clamp(1, 20) as usize;
            zcfg.retry_tolerance = self
                .config
                .get_int_or("k2_z_align", "retry_tolerance", zcfg.retry_tolerance as i64)
                .map_err(|e| e.to_string())?
                .max(1) as i32;
            zcfg.retract_dist = self
                .config
                .get_f64_or("k2_z_align", "retract_dist", zcfg.retract_dist)
                .map_err(|e| e.to_string())?;
            zcfg.retract_speed = self
                .config
                .get_f64_or("k2_z_align", "retract_speed", zcfg.retract_speed)
                .map_err(|e| e.to_string())?;
            zcfg.zd_up = self
                .config
                .get_int_or("k2_z_align", "zd_up", zcfg.zd_up as i64)
                .map_err(|e| e.to_string())? as u8;
            zcfg.zes_untrig = self
                .config
                .get_int_or("k2_z_align", "zes_untrig", zcfg.zes_untrig as i64)
                .map_err(|e| e.to_string())? as u8;

            if let Some(sc_z) = stepper_configs.get("stepper_z") {
                zcfg.rotation_distance = sc_z.rotation_distance;
                zcfg.microsteps = sc_z.microsteps;
                zcfg.position_max = sc_z.position_max;
            }

            let es_raw = self.config.get_str_or("k2_z_align", "endstop_pin", "PA15, PA8");
            let es_pins: Vec<PinParams> = es_raw
                .split(',')
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .map(|s| PinParams::parse(s, true, true))
                .collect::<Result<Vec<_>, _>>()
                .map_err(|e| e.to_string())?;

            let mut motors = Vec::new();
            for (idx, z_sec) in ["stepper_z", "stepper_z1", "stepper_z2", "stepper_z3"]
                .iter()
                .enumerate()
            {
                if let (Some(sc), Some(ep)) = (stepper_configs.get(*z_sec), es_pins.get(idx)) {
                    motors.push(ZAlignMotorConfig {
                        stepper_name: (*z_sec).to_string(),
                        step_pin: sc.step_pin.pin.clone(),
                        dir_pin: sc.dir_pin.pin.clone(),
                        endstop_pin: ep.pin.clone(),
                    });
                }
            }
            if !motors.is_empty() {
                zcfg.z_motors = motors;
            }

            let has_za = primary_mcu
                .serial
                .msgparser
                .read()
                .unwrap()
                .get_message_by_name("config_z_align")
                .is_some();
            if has_za {
                let za_oid = primary_mcu.create_oid();
                zcfg.oid = za_oid as u8;
                z_align_oid = zcfg.oid;
                let motors_for_cfg = zcfg.z_motors.clone();
                let zd_up = zcfg.zd_up;
                let zes_untrig = zcfg.zes_untrig;
                let rx_arc = Arc::clone(&z_align_status_rx);
                primary_mcu.register_config_callback(move |m| {
                    m.add_config_cmd(format!("config_z_align oid={}", za_oid), false, false);
                    for (idx, zm) in motors_for_cfg.iter().enumerate() {
                        m.add_config_cmd(
                            format!(
                                "config_z_align_add oid={} z_indx={} zs_pin={} zd_pin={} zd_up={} zes_pin={} zes_untrig={}",
                                za_oid, idx, zm.step_pin, zm.dir_pin, zd_up, zm.endstop_pin, zes_untrig
                            ),
                            false,
                            false,
                        );
                    }
                    let rx_cb = Arc::clone(&rx_arc);
                    m.serial
                        .register_response("z_align_status", Some(za_oid), move |resp| {
                            let flag = resp.msg.get_i32("flag").unwrap_or(0);
                            let delta = resp.msg.get_i32("deltaError1").unwrap_or(0);
                            // `flag == 0` is an in-progress status frame (`k2_z_align.py:148`);
                            // only record completion on terminal `flag == 1` (ok) or `flag == 2` (fail).
                            if flag == 1 || flag == 2 {
                                *rx_cb.lock().unwrap() = Some((flag, delta));
                            }
                        });
                    Ok(())
                });
                z_align_mcu = Some(Arc::clone(&primary_mcu));
            }
            Some(K2ZAlignDriver::new(zcfg))
        } else {
            None
        };

        // `[lis2dw_k2]`
        let lis2dw_blocks: Arc<Mutex<Vec<Lis2dwRawBlock>>> = Arc::new(Mutex::new(Vec::new()));
        let mut lis2dw_mcu = None;
        let mut lis2dw_spi_oid = 0u32;
        let lis2dw = if self.config.has_section("lis2dw_k2") {
            let cs_raw = self.config.get_str_or("lis2dw_k2", "cs_pin", "nozzle_mcu:PA4");
            let cs_pp = PinParams::parse(cs_raw, true, false).map_err(|e| e.to_string())?;
            let axes_map = self.config.get_str_or("lis2dw_k2", "axes_map", "x,z,y");
            let spi_speed = self
                .config
                .get_int_or("lis2dw_k2", "spi_speed", 5_000_000)
                .map_err(|e| e.to_string())?
                .max(10_000) as u32;
            let sclk_pp = PinParams::parse(
                self.config
                    .get_str_or("lis2dw_k2", "spi_software_sclk_pin", "nozzle_mcu:PA5"),
                false,
                false,
            )
            .map_err(|e| e.to_string())?;
            let mosi_pp = PinParams::parse(
                self.config
                    .get_str_or("lis2dw_k2", "spi_software_mosi_pin", "nozzle_mcu:PA7"),
                false,
                false,
            )
            .map_err(|e| e.to_string())?;
            let miso_pp = PinParams::parse(
                self.config
                    .get_str_or("lis2dw_k2", "spi_software_miso_pin", "nozzle_mcu:PA6"),
                false,
                false,
            )
            .map_err(|e| e.to_string())?;

            let mut lis_oid_u8 = 1u8;
            let mut mcu_hz = 120_000_000.0;
            if let Some(lmcu) = registry.get(&cs_pp.chip_name).cloned() {
                mcu_hz = lmcu.mcu_freq();
                let has_lis = lmcu
                    .serial
                    .msgparser
                    .read()
                    .unwrap()
                    .get_message_by_name("config_lis2dw")
                    .is_some();
                if has_lis {
                    let s_oid = lmcu.create_oid();
                    let l_oid = lmcu.create_oid();
                    lis2dw_spi_oid = s_oid;
                    lis_oid_u8 = l_oid as u8;
                    let cs_p = cs_pp.pin;
                    let cs_hi = cs_pp.invert as u8;
                    let miso_p = miso_pp.pin;
                    let mosi_p = mosi_pp.pin;
                    let sclk_p = sclk_pp.pin;
                    let blk_arc = Arc::clone(&lis2dw_blocks);
                    lmcu.register_config_callback(move |m| {
                        m.add_config_cmd(
                            format!(
                                "config_spi oid={} pin={} cs_active_high={}",
                                s_oid, cs_p, cs_hi
                            ),
                            false,
                            false,
                        );
                        m.add_config_cmd(
                            format!(
                                "spi_set_software_bus oid={} miso_pin={} mosi_pin={} sclk_pin={} mode=3 rate={}",
                                s_oid, miso_p, mosi_p, sclk_p, spi_speed
                            ),
                            false,
                            false,
                        );
                        m.add_config_cmd(
                            format!("config_lis2dw oid={} spi_oid={}", l_oid, s_oid),
                            false,
                            false,
                        );
                        let blk_cb = Arc::clone(&blk_arc);
                        m.serial
                            .register_response("lis2dw_data", Some(l_oid), move |resp| {
                                let seq = resp.msg.get_u32("sequence").unwrap_or(0) as u16;
                                let data = resp.msg.get_bytes("data").unwrap_or(&[]).to_vec();
                                blk_cb.lock().unwrap().push(Lis2dwRawBlock {
                                    sequence: seq,
                                    data,
                                });
                            });
                        Ok(())
                    });
                    lis2dw_mcu = Some(lmcu);
                }
            }
            Some(Lis2dwK2Driver::new(lis_oid_u8, "lis2dw_k2", axes_map, mcu_hz)?)
        } else {
            None
        };

        // `[k2_nozzle_cam]` & `[k2_belt_tension]` & `[pa_pressure_log]`
        let pa_out_dir = if self.config.has_section("pa_pressure_log") {
            PathBuf::from(self.config.get_str_or(
                "pa_pressure_log",
                "output_dir",
                "/tmp/pa_cal",
            ))
        } else {
            PathBuf::from("/tmp/pa_cal")
        };
        let pa_log = PaPressureLogDriver::new(pa_out_dir);

        let mut nozzle_cam_by_id_dir = PathBuf::from("/dev/v4l/by-id");
        let nozzle_cam = if self.config.has_section("k2_nozzle_cam") {
            let mut ncfg = K2NozzleCamConfig::default();
            ncfg.gpio_value_path = PathBuf::from(self.config.get_str_or(
                "k2_nozzle_cam",
                "gpio_value",
                "/sys/class/gpio/gpio162/value",
            ));
            nozzle_cam_by_id_dir = PathBuf::from(self.config.get_str_or(
                "k2_nozzle_cam",
                "by_id_dir",
                "/dev/v4l/by-id",
            ));
            ncfg.output_dir = PathBuf::from(self.config.get_str_or(
                "k2_nozzle_cam",
                "output_dir",
                "/mnt/UDISK/printer_data_mainline/config/nozzle_cam",
            ));
            ncfg.offset_x = self
                .config
                .get_f64_or("k2_nozzle_cam", "offset_x", ncfg.offset_x)
                .map_err(|e| e.to_string())?;
            ncfg.offset_y = self
                .config
                .get_f64_or("k2_nozzle_cam", "offset_y", ncfg.offset_y)
                .map_err(|e| e.to_string())?;
            ncfg.capture_z = self
                .config
                .get_f64_or("k2_nozzle_cam", "capture_z", ncfg.capture_z)
                .map_err(|e| e.to_string())?;
            ncfg.px_per_mm = self
                .config
                .get_f64_or("k2_nozzle_cam", "px_per_mm", ncfg.px_per_mm)
                .map_err(|e| e.to_string())?;
            ncfg.flip_x = self
                .config
                .get_bool_or("k2_nozzle_cam", "flip_x", ncfg.flip_x)
                .map_err(|e| e.to_string())?;
            ncfg.flip_y = self
                .config
                .get_bool_or("k2_nozzle_cam", "flip_y", ncfg.flip_y)
                .map_err(|e| e.to_string())?;
            ncfg.width = self
                .config
                .get_int_or("k2_nozzle_cam", "width", ncfg.width as i64)
                .map_err(|e| e.to_string())?
                .max(16) as u32;
            ncfg.height = self
                .config
                .get_int_or("k2_nozzle_cam", "height", ncfg.height as i64)
                .map_err(|e| e.to_string())?
                .max(16) as u32;
            ncfg.warmup_frames = self
                .config
                .get_int_or("k2_nozzle_cam", "warmup_frames", ncfg.warmup_frames as i64)
                .map_err(|e| e.to_string())?
                .max(0) as u32;
            Some(K2NozzleCamDriver::new(ncfg))
        } else {
            None
        };

        let belt_tension = if self.config.has_section("k2_belt_tension") {
            let mut bcfg = K2BeltTensionConfig::default();
            bcfg.target_n = self
                .config
                .get_f64_or("k2_belt_tension", "target", bcfg.target_n)
                .map_err(|e| e.to_string())?;
            bcfg.tolerance = self
                .config
                .get_f64_or("k2_belt_tension", "tolerance", bcfg.tolerance)
                .map_err(|e| e.to_string())?;
            Some(K2BeltTensionDriver::new(bcfg))
        } else {
            None
        };

        let rfid_notify_pending = Arc::new(AtomicBool::new(false));
        let mut rfid_notify_btn: Option<Arc<McuButtons>> = None;
        let side_rfid = if self.config.has_section("k2_side_rfid")
            || self.config.has_section("k2_motor_bus")
        {
            if let Ok(pin_spec) = self.config.get_str("k2_side_rfid", "notify_pin") {
                if let Ok(pp) = registry.pins.lookup_pin(pin_spec, true, true, None) {
                    if let Some(nmcu) = registry.get(&pp.chip_name).cloned() {
                        let flag = Arc::clone(&rfid_notify_pending);
                        let cb = Arc::new(move |_et: f64, pressed: bool| {
                            if pressed {
                                flag.store(true, Ordering::Release);
                            }
                        });
                        rfid_notify_btn = Some(McuButtons::new(nmcu, vec![(pp, cb)]));
                    }
                }
            }
            Some(K2SideRfidDriver::new(K2SideRfidDriver::ADDR_DEFAULT))
        } else {
            None
        };

        // 6. `K2CfsHarkSuite` + `[k2_motor_bus]` MCU wake-pins & `nozzle_mcu` `transparent_send` OIDs.
        let has_k2_suite = self.config.has_section("k2_motor_bus")
            || self.config.has_section("k2_cfs")
            || self.config.has_section("hark_cfs_slots")
            || self.config.has_section("hark_chamber")
            || self.config.has_section("hark_plr")
            || self.config.has_section("hark_safety");

        let mut wake_pins: FxHashMap<(String, String), (Arc<Mcu>, u32, u32)> = FxHashMap::default();
        let mut bus_transport: Option<Box<dyn MotorBusTransport + Send>> = None;
        let suite = if has_k2_suite {
            let loaded_suite = K2CfsHarkSuite::from_klipper_config(&self.config)?;
            let mut first_chip_oid: FxHashMap<String, u32> = FxHashMap::default();
            for wp in &loaded_suite.motor_bus.cfg.wake_pins {
                if wake_pins.contains_key(&(wp.chip.clone(), wp.pin.clone())) {
                    continue;
                }
                if let Some(wmcu) = registry.get(&wp.chip).cloned() {
                    let oid = wmcu.create_oid();
                    let chip_oid = *first_chip_oid.entry(wp.chip.clone()).or_insert(oid);
                    let pin_for_cfg = wp.pin.clone();
                    wmcu.register_config_callback(move |m| {
                        m.add_config_cmd(
                            format!(
                                "config_digital_out oid={} pin={} value=0 default_value=0 max_duration=0",
                                oid, pin_for_cfg
                            ),
                            false,
                            false,
                        );
                        Ok(())
                    });
                    wake_pins.insert((wp.chip.clone(), wp.pin.clone()), (wmcu, oid, chip_oid));
                }
            }

            let wp_for_read = wake_pins.clone();
            let wp_for_write = wake_pins.clone();
            let wake_reader: crate::k2_cfs_hark::WakePinReadFn = Box::new(move |chip, pin| {
                let Some((mcu, _oid, chip_oid)) =
                    wp_for_read.get(&(chip.to_string(), pin.to_string()))
                else {
                    return Err(format!("wake pin {}:{} not configured", chip, pin));
                };
                query_mcu_gpio_pin(mcu, *chip_oid, pin)
            });
            let wake_writer: crate::k2_cfs_hark::WakePinWriteFn =
                Box::new(move |chip, pin, level| {
                    let Some((mcu, oid, _chip_oid)) =
                        wp_for_write.get(&(chip.to_string(), pin.to_string()))
                    else {
                        return Err(format!("wake pin {}:{} not configured", chip, pin));
                    };
                    update_mcu_digital_pin(mcu, *oid, level)
                });

            let mut e_bridge_opt: Option<crate::k2_cfs_hark::TransparentBridgeFn> = None;
            if let Some(ref e_mcu_name) = loaded_suite.motor_bus.cfg.extruder_motor_mcu {
                if let Some(emcu) = registry.get(e_mcu_name).cloned() {
                    let has_trans = emcu
                        .serial
                        .msgparser
                        .read()
                        .unwrap()
                        .get_message_by_name("config_transparent")
                        .is_some();
                    if has_trans {
                        let e_oid = emcu.create_oid();
                        let e_cq_addr = emcu.serial.alloc_command_queue() as usize;
                        emcu.register_config_callback(move |m| {
                            m.add_config_cmd(
                                format!("config_transparent oid={}", e_oid),
                                false,
                                false,
                            );
                            Ok(())
                        });
                        e_bridge_opt = Some(Box::new(move |write, timeout_ms| {
                            if emcu.is_fileoutput() {
                                return Ok(Vec::new());
                            }
                            let cmd_bytes = emcu
                                .serial
                                .msgparser
                                .read()
                                .unwrap()
                                .lookup_command(
                                    "transparent_send oid=%c write=%*s timeout_ms=%u",
                                )
                                .map_err(|e| e.to_string())?
                                .encode(&[
                                    ParamValue::Int(e_oid as i64),
                                    ParamValue::Bytes(write.to_vec()),
                                    ParamValue::Int(timeout_ms as i64),
                                ])
                                .map_err(|e| e.to_string())?;
                            let wait = Duration::from_millis((timeout_ms as u64).saturating_add(500))
                                .max(emcu.command_timeout);
                            let resp = emcu
                                .serial
                                .send_bytes_with_response_cq(
                                    &cmd_bytes,
                                    "transparent_response",
                                    Some(e_oid),
                                    Some(e_cq_addr as *mut k2chelper::CommandQueue),
                                    wait,
                                )
                                .map_err(|e| e.to_string())?;
                            Ok(resp.msg.get_bytes("read").unwrap_or(&[]).to_vec())
                        }));
                    }
                }
            }

            bus_transport = Some(if let Some(ref bus) = self.inprocess_bus {
                let mut tr = K2BusdInProcessTransport::new(Arc::clone(bus))
                    .with_wake_pin_bridge(wake_reader, wake_writer);
                if let Some(eb) = e_bridge_opt {
                    tr = tr.with_e_bridge(eb);
                }
                Box::new(tr)
            } else {
                let bus_sock = self.config.get_str_or(
                    "k2_motor_bus",
                    "bus_socket",
                    "/var/run/k2busd.sock",
                );
                let mut tr = K2BusdSocketTransport::new(bus_sock)
                    .with_wake_pin_bridge(wake_reader, wake_writer);
                if let Some(eb) = e_bridge_opt {
                    tr = tr.with_e_bridge(eb);
                }
                Box::new(tr)
            });
            Some(Box::new(loaded_suite))
        } else {
            None
        };

        // Park `toolhead` in `hold_toolhead` across `finalize_all` + `bind_mcu_queues` so an error
        // does not drop `Toolhead` (which disconnects MCU serialqueues) before `FIRMWARE_RESTART`!
        *hold_toolhead = toolhead;

        // 7. Finalize ALL MCU configurations (`config_crc` check + `finalize_config` / auto-reset)!
        registry
            .finalize_all(true)
            .map_err(|e| e.to_string())?;

        // 8. Bind `Toolhead` `StepperSync` move queues, configure `InputShaper`, and load saved `bed_mesh`
        //    BEFORE moving `registry` out, so any `bind_mcu_queues` failure still retains `registry`!
        if let Some(ref mut th) = *hold_toolhead {
            th.bind_mcu_queues().map_err(|e| e.to_string())?;
            if self.config.has_section("input_shaper") {
                let st_x = ShaperType::parse(self.config.get_str_or(
                    "input_shaper",
                    "shaper_type_x",
                    self.config.get_str_or("input_shaper", "shaper_type", "mzv"),
                ))
                .map_err(|e| e.to_string())?;
                let st_y = ShaperType::parse(self.config.get_str_or(
                    "input_shaper",
                    "shaper_type_y",
                    self.config.get_str_or("input_shaper", "shaper_type", "mzv"),
                ))
                .map_err(|e| e.to_string())?;
                let def_damp = self
                    .config
                    .get_f64_or("input_shaper", "damping_ratio", 0.1)
                    .unwrap_or(0.1);
                let is_cfg = InputShaperConfig {
                    x: AxisShaperParams {
                        shaper_type: st_x,
                        freq: self
                            .config
                            .get_f64_or("input_shaper", "shaper_freq_x", 0.0)
                            .map_err(|e| e.to_string())?,
                        damping_ratio: self
                            .config
                            .get_f64_or("input_shaper", "damping_ratio_x", def_damp)
                            .map_err(|e| e.to_string())?,
                    },
                    y: AxisShaperParams {
                        shaper_type: st_y,
                        freq: self
                            .config
                            .get_f64_or("input_shaper", "shaper_freq_y", 0.0)
                            .map_err(|e| e.to_string())?,
                        damping_ratio: self
                            .config
                            .get_f64_or("input_shaper", "damping_ratio_y", def_damp)
                            .map_err(|e| e.to_string())?,
                    },
                };
                th.set_input_shaper(is_cfg).map_err(|e| e.to_string())?;
            }

            let saved_mesh_profiles = parse_saved_bed_mesh_profiles(&self.config);
            let mut default_profile = None;
            for prof in saved_mesh_profiles {
                if prof.name == "default" {
                    default_profile = Some(prof.clone());
                }
                th.bed_mesh
                    .profiles
                    .insert(prof.name.clone(), prof);
            }
            if let Some(def_prof) = default_profile {
                let _ = th.load_bed_mesh_profile(def_prof);
            }
        }

        let mut eh_cfg = ExtrusionHealthConfig::default();
        if self.config.has_section("extrusion_health") {
            eh_cfg.enabled = self
                .config
                .get_bool_or("extrusion_health", "enable", eh_cfg.enabled)
                .map_err(|e| e.to_string())?;
            if let Ok(act_raw) = self.config.get_str("extrusion_health", "action") {
                eh_cfg.action = ExtrusionHealthAction::parse(act_raw)?;
            }
            eh_cfg.poll_interval_s = self
                .config
                .get_f64_or("extrusion_health", "poll_interval", eh_cfg.poll_interval_s)
                .map_err(|e| e.to_string())?
                .max(0.8);
            eh_cfg.min_eval_flow_mm3_s = self
                .config
                .get_f64_or("extrusion_health", "min_flow", eh_cfg.min_eval_flow_mm3_s)
                .map_err(|e| e.to_string())?
                .max(0.5);
            eh_cfg.clog_force_ratio = self
                .config
                .get_f64_or("extrusion_health", "clog_ratio", eh_cfg.clog_force_ratio)
                .map_err(|e| e.to_string())?
                .max(1.20);
            eh_cfg.severe_clog_force_ratio = self
                .config
                .get_f64_or(
                    "extrusion_health",
                    "severe_clog_ratio",
                    eh_cfg.severe_clog_force_ratio,
                )
                .map_err(|e| e.to_string())?
                .max(eh_cfg.clog_force_ratio + 0.15);
            eh_cfg.tangle_iq_ratio = self
                .config
                .get_f64_or("extrusion_health", "tangle_ratio", eh_cfg.tangle_iq_ratio)
                .map_err(|e| e.to_string())?
                .max(1.25);
            eh_cfg.grind_force_ratio = self
                .config
                .get_f64_or("extrusion_health", "grind_ratio", eh_cfg.grind_force_ratio)
                .map_err(|e| e.to_string())?
                .clamp(0.05, 0.70);
            eh_cfg.confirm_count = self
                .config
                .get_f64_or("extrusion_health", "confirm_count", eh_cfg.confirm_count as f64)
                .map_err(|e| e.to_string())?
                .round()
                .clamp(2.0, 12.0) as u32;
        }
        let extrusion_health = ExtrusionHealthMonitor::new(eh_cfg);
        let mech_store_path = Some(resolve_config_dir(&self.config).join("hark_mech_health.json"));
        let mech_health =
            MechanicalHealthMonitor::new(MechanicalHealthConfig::default(), mech_store_path);
        let foc_store_path = Some(resolve_config_dir(&self.config).join("hark_foc_autotune.json"));
        let foc_autotune = FocServoAutotuneMonitor::new(foc_store_path);

        let toolhead = hold_toolhead.take();
        let owned_registry = std::mem::replace(registry, McuRegistry::new());
        let hw = Box::new(HardwareRuntime {
            registry: owned_registry,
            _adc_pool: adc_pool,
            adc_channels,
            heater_mgr,
            heater_pid_specs,
            fans,
            heater_fans,
            output_pins,
            filament_sensors,
            _buttons: buttons,
            cutter_switch_state,
            cutter_pin_query,
            wake_pins,
            toolhead,
            stepper_configs,
            endstops,
            last_endstop_query: BTreeMap::new(),
            z_tilt,
            screws_tilt,
            homing_override,
            prtouch,
            prtouch_pres_mcu,
            prtouch_step_mcu,
            z_align,
            z_align_mcu,
            z_align_oid,
            z_align_active_flag,
            z_align_abort_flag,
            z_align_status_rx,
            z_tilt_saved,
            z_cold_boot_verified: false,
            z_motors_lost_power: true,
            z_at_bottom_switch_plane: false,
            z_trammed_at_motor_off: false,
            z_at_bottom_switch_plane_at_motor_off: false,
            z_last_known_pos: None,
            lis2dw,
            lis2dw_mcu,
            lis2dw_spi_oid,
            lis2dw_blocks,
            pa_log,
            nozzle_cam,
            nozzle_cam_by_id_dir,
            smart_prime_plan: None,
            last_smart_prime: None,
            slot_optical_cal_mono: FxHashMap::default(),
            swap_tracking_arm_at_mono: monotonic_sec() + 1.0,
            belt_tension,
            side_rfid,
            rfid_notify_pending,
            _rfid_notify_btn: rfid_notify_btn,
            extrusion_health,
            mech_health,
            foc_autotune,
        });

        self.hw = Some(hw);
        self.suite = suite;
        self.bus_transport = bus_transport;
        self.refresh_cached_suite_statuses();
        self.register_hardware_and_k2_commands();
        self.refresh_telemetry_metadata_and_snapshot(monotonic_sec(), true);
        Ok(())
    }

    /// Run `K2CfsHarkSuite::on_ready` (motor wake + CFS auto-addressing + PLR startup prompt).
    pub fn on_ready_suite(&mut self) {
        // Warm-seed cutter switch state if `buttons_state` had no transition at boot.
        let _ = self.lookup_cutter_switch_returned(true);
        let (Some(mut suite), Some(mut transport)) =
            (self.suite.take(), self.bus_transport.take())
        else {
            return;
        };
        let res = {
            let mut adapter = LiveHostAdapterMut(self);
            suite.on_ready(&mut adapter, &mut *transport)
        };
        if let Err(err) = res {
            self.respond_info(&format!("k2_motor_bus startup warning: {}", err));
        }
        self.suite = Some(suite);
        self.bus_transport = Some(transport);
        if let Some(ref mut hw) = self.hw {
            hw.swap_tracking_arm_at_mono = monotonic_sec() + 1.0;
        }
        self.apply_pending_optical_cache_clears();
        self.refresh_cached_suite_statuses();
        self.slow_telemetry_dirty.store(true, Ordering::Release);
        self.refresh_telemetry_snapshot(monotonic_sec(), true);
    }

    /// Immediately arm physical filament-switch swap tracking (used after startup sync settles
    /// and in deterministic unit tests).
    pub fn arm_filament_swap_tracking(&mut self) {
        if let Some(ref mut hw) = self.hw {
            hw.swap_tracking_arm_at_mono = 0.0;
            for fs_obj in hw.filament_sensors.values() {
                fs_obj.arm_swap_tracking();
            }
        }
    }

    fn apply_pending_optical_cache_clears(&mut self) {
        let slots = self
            .suite
            .as_mut()
            .map(|s| s.take_pending_optical_cache_clears())
            .unwrap_or_default();
        if slots.is_empty() {
            return;
        }
        if let Some(ref mut hw) = self.hw {
            for slot in slots {
                hw.slot_optical_cal_mono.remove(&slot);
            }
        }
    }

    fn invalidate_slot_smart_prime(&mut self, slot: &str, reset_priors: bool, reason: &str) {
        let slot_key = slot.trim().to_ascii_uppercase();
        let mem_removed = self
            .hw
            .as_mut()
            .and_then(|hw| hw.slot_optical_cal_mono.remove(&slot_key))
            .is_some();
        let disk_changed = self
            .suite
            .as_mut()
            .and_then(|s| {
                s.cfs_slots
                    .invalidate_slot_calibration(&slot_key, reset_priors)
                    .ok()
            })
            .unwrap_or(false);
        if mem_removed || disk_changed {
            self.refresh_cached_suite_statuses();
            self.slow_telemetry_dirty.store(true, Ordering::Release);
            self.respond_info(&format!(
                "SmartPrime: invalidated slot {} calibration ({}); next print will recalibrate",
                slot_key, reason
            ));
        }
    }

    /// Scan all attached MCUs for firmware `is_shutdown` and transition `GCodeHost` to
    /// `PrinterState::Shutdown` (turning off heaters, stopping SD print, and logging
    /// `!! MCU '<name>' shutdown: <reason>`) if not already in `Shutdown`.
    pub fn check_and_propagate_mcu_shutdown(&mut self) -> Option<String> {
        let (found, diag_mcu) = self.hw.as_ref().and_then(|hw| {
            hw.registry.iter().find_map(|(name, mcu)| {
                if mcu.is_shutdown() {
                    let reason = mcu
                        .shutdown_reason()
                        .unwrap_or_else(|| "firmware reported is_shutdown=1".to_string());
                    Some((
                        format!("MCU '{}' shutdown: {}", name, reason),
                        (name.clone(), Arc::clone(mcu)),
                    ))
                } else {
                    None
                }
            })
        })?;

        if self.state != PrinterState::Shutdown {
            let now = monotonic_sec();
            let (mcu_name, mcu) = diag_mcu;
            let serial_stats = mcu.serial.stats_string();
            let clock_dbg = mcu.clocksync.dump_debug();
            self.state = PrinterState::Shutdown;
            self.state_message = found.clone();
            if let Some(ref mut hw) = self.hw {
                hw.heater_mgr.turn_off_all_heaters();
            }
            if self.sdcard.is_active {
                self.sdcard.is_active = false;
                self.print_stats.note_error(&self.state_message, now);
            }
            self.telemetry_bridge
                .estop_requested
                .store(true, Ordering::Release);
            self.telemetry_bridge
                .cancel_wait_requested
                .store(true, Ordering::Release);
            self.refresh_telemetry_metadata_and_snapshot(now, true);
            self.emit_output(&format!("!! {}", found));
            if let Some(ref waker) = self.waker {
                waker.wake();
            }
            let mut stepper_diag_line: Option<String> = None;
            let has_debug_read = !mcu.is_fileoutput()
                && !mcu.serial.is_closed()
                && mcu
                    .serial
                    .msgparser
                    .read()
                    .unwrap()
                    .get_message_by_name("debug_read")
                    .is_some();
            if has_debug_read {
                let mut words = [0u32; 4];
                let mut ok_all = true;
                for (i, addr) in [0xE000_ED30u32, 0xE000_ED34, 0xE000_ED38, 0xE000_ED3C]
                    .into_iter()
                    .enumerate()
                {
                    let cmd = format!("debug_read order=2 addr={addr}");
                    match mcu.serial.send_with_response(
                        &cmd,
                        "debug_result",
                        None,
                        Duration::from_millis(150),
                    ) {
                        Ok(resp) => {
                            words[i] = resp.msg.get_u32("val").unwrap_or(0);
                        }
                        Err(_) => {
                            ok_all = false;
                            break;
                        }
                    }
                }
                if ok_all {
                    let idx = words[0] & 0xFFFF;
                    let count = words[0] >> 16;
                    let diff_ticks = words[3] as i32;
                    let freq_mhz = (mcu.mcu_freq() / 1_000_000.0).max(1.0);
                    let diff_ms = (diff_ticks as f64) / (freq_mhz * 1_000.0);
                    stepper_diag_line = Some(format!(
                        "MCU '{}' last_stepper_diag: stepper_idx={} count={} waketime={:#010x} now={:#010x} diff={} ({:.3} ms)",
                        mcu_name, idx, count, words[1], words[2], diff_ticks, diff_ms
                    ));
                }
            }
            self.emit_output(&format!("// MCU '{}' stats: {}", mcu_name, serial_stats));
            self.emit_output(&format!("// MCU '{}' {}", mcu_name, clock_dbg));
            if let Some(line) = stepper_diag_line {
                self.emit_output(&format!("// {}", line));
            }
        }
        Some(found)
    }

    /// Periodic `100 ms` hardware supervisor tick:
    /// - propagates asynchronous MCU firmware `shutdown` / `is_shutdown` transitions immediately,
    /// - updates `[heater_fan *]` speeds from live heater temperatures/targets,
    /// - samples `[temperature_sensor]` `temperature_host` zones,
    /// - checks `VerifyHeater` watchdogs (`thermal_fault` -> emergency shutdown),
    /// - services `[filament_switch_sensor *]` runout triggers (`PAUSE` + `runout_gcode`),
    /// - flushes finalized background lookahead steps without forcing a `v = 0` stop.
    pub fn periodic_hardware_tick(&mut self, now: f64) {
        if self.telemetry_bridge.is_estop_requested() && self.state != PrinterState::Shutdown {
            let reason = self.telemetry_bridge.state_snapshot().1;
            self.trigger_emergency_stop(&reason);
            return;
        }
        if self.state != PrinterState::Ready {
            self.refresh_telemetry_snapshot(now, false);
            return;
        }
        if self.check_and_propagate_mcu_shutdown().is_some() {
            return;
        }
        let mut thermal_fault: Option<String> = None;
        let mut stepgen_fault: Option<String> = None;
        let mut stall_diag: Option<String> = None;
        let mut runout_actions: Vec<(bool, Option<String>)> = Vec::new();
        let mut filament_swap_detected = false;
        let cfs_owns_toolhead = self
            .suite
            .as_ref()
            .map(|s| {
                if !s.cfs.fitted {
                    return false;
                }
                let active_slot = s
                    .cfs
                    .status
                    .get("active_slot")
                    .and_then(|v| v.as_str())
                    .unwrap_or("");
                let active_mask = s
                    .cfs
                    .status
                    .get("active_mask")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(0);
                let recent_cfs =
                    s.cfs.last_actuation_time > 0.0 && (now - s.cfs.last_actuation_time).abs() < 5.0;
                !active_slot.is_empty() || active_mask != 0 || recent_cfs
            })
            .unwrap_or(false);

        if let Some(ref mut hw) = self.hw {
            let raw_now = k2chelper::get_monotonic();
            let pt = hw
                .registry
                .primary_mcu()
                .map(|m| m.estimated_print_time(raw_now) + 0.100)
                .unwrap_or(raw_now);
            for hf in &hw.heater_fans {
                let _ = hf.update(pt);
            }
            for hs in hw.heater_mgr.host_sensors.values() {
                let _ = hs.sample();
            }
            if !hw.registry.iter().all(|(_, m)| m.is_fileoutput()) {
                if let Err(err) = hw.heater_mgr.check_all_verify_heaters(now) {
                    thermal_fault = Some(err.to_string());
                }
            }
            let mono_now = monotonic_sec();
            if mono_now >= hw.swap_tracking_arm_at_mono {
                for fs_obj in hw.filament_sensors.values() {
                    if !fs_obj.swap_tracking_armed.load(Ordering::Acquire) {
                        fs_obj.arm_swap_tracking();
                    }
                }
            }
            if self.print_stats.state == "printing" {
                for fs_obj in hw.filament_sensors.values() {
                    if fs_obj.runout_triggered.swap(false, Ordering::AcqRel) {
                        runout_actions.push((fs_obj.pause_on_runout, fs_obj.runout_gcode.clone()));
                    }
                    if cfs_owns_toolhead {
                        fs_obj.swap_detected.store(false, Ordering::Release);
                    }
                }
            } else {
                for fs_obj in hw.filament_sensors.values() {
                    fs_obj.runout_triggered.store(false, Ordering::Release);
                    if fs_obj.swap_detected.swap(false, Ordering::AcqRel) {
                        filament_swap_detected = true;
                    }
                }
            }
            if let Some(ref mut th) = hw.toolhead {
                th.maybe_calibrate_clocks();
                let is_idle_tick = !self.sdcard.is_active;
                if th.pending_ring_time().0 > 0 || th.need_step_gen_time > th.last_step_gen_time {
                    if let Err(err) = th.note_lookahead_step_generation(is_idle_tick) {
                        let msg = err.to_string();
                        if msg.contains("steppersyncmgr_gen_steps") {
                            stepgen_fault = Some(msg);
                        }
                    } else {
                        stall_diag = th.take_stall_diag();
                    }
                }
                let part_fan = hw.fans.get("fan").map(|f| f.speed()).unwrap_or(0.0);
                if let Some(ext_h) = hw.heater_mgr.heaters.get("extruder") {
                    let ff_cfg = ext_h.flow_feedforward_config();
                    let est_now = th.primary_mcu.estimated_print_time(raw_now);
                    let (cur_q, pred_q) = th.sample_volumetric_flow(
                        est_now,
                        ff_cfg.lead_time_s,
                        ff_cfg.window_s,
                    );
                    ext_h.set_thermal_load_telemetry(cur_q, pred_q, part_fan);
                }
            }
        }

        if let Some(reason) = thermal_fault.or(stepgen_fault) {
            self.trigger_emergency_stop(&reason);
            return;
        }
        if let Some(diag) = stall_diag {
            self.respond_info(&diag);
        }
        if filament_swap_detected && !cfs_owns_toolhead {
            self.invalidate_slot_smart_prime("E", true, "filament sensor swap");
        }
        for (do_pause, script_opt) in runout_actions {
            if do_pause {
                let _ = self.execute_pause();
            }
            if let Some(script) = script_opt {
                let _ = self.run_script(&script);
            }
        }
        self.refresh_telemetry_snapshot(now, false);
    }

    /// Periodic `K2CfsHarkSuite::tick` (`0.5s`–`1.0s` cadence); returns delay until next tick.
    pub fn periodic_suite_tick(&mut self, now: f64) -> f64 {
        if self.state != PrinterState::Ready {
            return 1.0;
        }
        // While `virtual_sdcard` is actively streaming on real hardware, let `step_virtual_sdcard`
        // finish priming at least `1.2 s` of lookahead/`serialqueue` cushion before blocking on
        // synchronous RS485 motor-status polling.
        if self.sdcard.is_active && !self.is_all_mcus_simulated() {
            let under_primed = self
                .hw
                .as_ref()
                .and_then(|hw| hw.toolhead.as_ref())
                .map(|th| {
                    let est_pt = th
                        .primary_mcu
                        .estimated_print_time(k2chelper::get_monotonic());
                    th.buffered_ahead_time(est_pt) < 1.2
                })
                .unwrap_or(false);
            if under_primed {
                return 0.05;
            }
        }
        // Never stack `suite.tick()` (`SafetyWatch` `nozzle_mcu` `0x0C`/temp poll) and
        // `tick_extrusion_health()` Phase-2 harvest (`read_prtouch_pres` + `E` `GET_IQ`) in the
        // exact same reactor tick during active printing: stagger them so `nozzle_mcu` always gets
        // clean step-flush ticks in between.
        let eh_harvest_due = self.print_stats.state == "printing"
            && self
                .hw
                .as_ref()
                .and_then(|hw| hw.extrusion_health.armed_at_monotonic)
                .is_some_and(|t_arm| now - t_arm >= 0.055);
        if eh_harvest_due {
            if let Some(ref mut hw) = self.hw {
                if let Some(ref mut th) = hw.toolhead {
                    let _ = th.advance_active_streaming_steps();
                }
            }
            // Step any closed-loop target-RPM fan PI controllers (instant no-op in standard open-loop mode).
        let mut rpm_warns = Vec::new();
        if let Some(ref hw) = self.hw {
            let pt = if let Some(ref th) = hw.toolhead {
                th.nonblocking_fan_print_time()
            } else {
                hw.registry
                    .primary_mcu()
                    .map(|m| m.estimated_print_time(k2chelper::get_monotonic()) + 0.1)
                    .unwrap_or(0.1)
            };
            for fan in hw.fans.values() {
                if let Some(w) = fan.step_rpm_control(now, pt) {
                    rpm_warns.push(w);
                }
            }
        }
        for w in rpm_warns {
            self.emit_output(&w);
        }
        self.maybe_check_cold_boot_thermal_sanity();
        let eh_delay = self.tick_extrusion_health(now);
            self.refresh_telemetry_snapshot(now, false);
            return eh_delay.unwrap_or(0.25).clamp(0.055, 0.25);
        }

        let (Some(mut suite), Some(mut transport)) =
            (self.suite.take(), self.bus_transport.take())
        else {
            return 1.0;
        };
        let was_tripped = suite.safety.tripped;
        let cfs_rev_before = suite.cfs_status_revision;
        let next_delay = {
            let mut adapter = LiveHostAdapterMut(self);
            suite.tick(now, &mut adapter, &mut *transport)
        };
        let tripped_changed = suite.safety.tripped != was_tripped;
        let cfs_rev_changed = suite.cfs_status_revision != cfs_rev_before;
        self.suite = Some(suite);
        self.bus_transport = Some(transport);
        self.apply_pending_optical_cache_clears();
        if self.print_stats.state != "printing" || tripped_changed || cfs_rev_changed {
            self.refresh_cached_suite_statuses();
            if tripped_changed || cfs_rev_changed {
                self.slow_telemetry_dirty.store(true, Ordering::Release);
            }
        }
        if self.sdcard.is_active {
            if let Some(ref mut hw) = self.hw {
                if let Some(ref mut th) = hw.toolhead {
                    let _ = th.advance_active_streaming_steps();
                }
            }
        }
        // Step any closed-loop target-RPM fan PI controllers (instant no-op in standard open-loop mode).
        let mut rpm_warns = Vec::new();
        if let Some(ref hw) = self.hw {
            let pt = if let Some(ref th) = hw.toolhead {
                th.nonblocking_fan_print_time()
            } else {
                hw.registry
                    .primary_mcu()
                    .map(|m| m.estimated_print_time(k2chelper::get_monotonic()) + 0.1)
                    .unwrap_or(0.1)
            };
            for fan in hw.fans.values() {
                if let Some(w) = fan.step_rpm_control(now, pt) {
                    rpm_warns.push(w);
                }
            }
        }
        for w in rpm_warns {
            self.emit_output(&w);
        }
        self.maybe_check_cold_boot_thermal_sanity();
        let eh_delay = self.tick_extrusion_health(now);
        // Event-driven side-spool RFID tap (`PA6 -> mcu:PA5` via `McuButtons`): zero periodic
        // RS-485 traffic until the hardware notify line actually rises on a physical spool tap!
        if self
            .hw
            .as_ref()
            .is_some_and(|hw| hw.rfid_notify_pending.swap(false, Ordering::AcqRel))
        {
            if let Some(mut rfid) = self.hw.as_mut().and_then(|hw| hw.side_rfid.take()) {
                let res = {
                    let mut backend = LiveBeltTensionBackend { host: self };
                    rfid.read_status(&mut backend, true)
                        .map(|st| rfid.describe(&st))
                };
                if let Some(ref mut hw) = self.hw {
                    hw.side_rfid = Some(rfid);
                }
                if let Ok(msg) = res {
                    self.respond_info(&format!("Side RFID tap: {msg}"));
                    self.slow_telemetry_dirty.store(true, Ordering::Release);
                }
            }
        }
        self.refresh_telemetry_snapshot(now, tripped_changed);
        match eh_delay {
            Some(d) => next_delay.clamp(0.25, 2.0).min(d.clamp(0.055, 2.0)),
            None => next_delay.clamp(0.25, 2.0),
        }
    }

    /// Cleanly disconnect MCUs (sending firmware `reset` / `clear_shutdown` on `firmware_restart`,
    /// including MCUs retained in `failed_registry` after an `is_shutdown=1` boot error!).
    pub fn shutdown_hardware(&mut self, firmware_restart: bool) {
        let reset_and_disconnect = |reg: &McuRegistry| {
            if firmware_restart {
                reg.force_reset_all();
            }
            for (_, mcu) in reg.iter() {
                mcu.serial.disconnect();
            }
        };

        if let Some(ref mut hw) = self.hw {
            hw.heater_mgr.turn_off_all_heaters();
            reset_and_disconnect(&hw.registry);
        }
        if let Some(ref failed_reg) = self.failed_registry.take() {
            reset_and_disconnect(failed_reg);
        }
        let _ = self.failed_toolhead.take();
    }

    fn invalidate_plr_session_mesh(&mut self) {
        if let Some(ref mut suite) = self.suite {
            suite.plr.invalidate_session_mesh();
        }
    }

    fn refresh_cached_suite_statuses(&mut self) {
        #[cfg(test)]
        {
            self.refresh_cached_suite_status_calls += 1;
        }
        let Some(ref suite) = self.suite else {
            return;
        };
        let map = {
            let view = LiveHostAdapterView(self);
            suite.all_statuses(&view)
        };
        self.cached_suite_statuses.clear();
        for (k, v) in map {
            self.cached_suite_statuses.insert(k, v);
        }
    }

    fn notify_suite_sdcard_line(&mut self, line: &str) {
        let Some(mut suite) = self.suite.take() else {
            return;
        };
        {
            let view = LiveHostAdapterView(self);
            suite.on_sdcard_line(&view, line);
        }
        self.suite = Some(suite);
    }

    fn live_toolhead_position(&self) -> [f64; 4] {
        if let Some(ref hw) = self.hw {
            if let Some(ref th) = hw.toolhead {
                return th.position();
            }
        }
        self.gcode_move.position
    }

    fn live_toolhead_timing_and_pos(&self, now: f64) -> (f64, f64, [f64; 4], String) {
        if let Some(ref hw) = self.hw {
            if let Some(ref th) = hw.toolhead {
                let mut homed = String::new();
                if th.homed_axes[0] {
                    homed.push('x');
                }
                if th.homed_axes[1] {
                    homed.push('y');
                }
                if th.homed_axes[2] {
                    homed.push('z');
                }
                return (
                    th.print_time(),
                    th.primary_mcu.estimated_print_time(k2chelper::get_monotonic()),
                    th.position(),
                    homed,
                );
            }
        }
        (
            0.0,
            now,
            self.gcode_move.position,
            self.gcode_move.homed_axes.clone(),
        )
    }

    fn sync_toolhead_limits(&mut self) {
        if let Some(ref mut hw) = self.hw {
            if let Some(ref mut th) = hw.toolhead {
                th.cfg.max_velocity = self.gcode_move.max_velocity;
                th.cfg.max_accel = self.gcode_move.max_accel;
                th.cfg.max_jerk = self.gcode_move.max_jerk;
                th.cfg.minimum_cruise_ratio = self.gcode_move.minimum_cruise_ratio;
                th.cfg.square_corner_velocity = self.gcode_move.square_corner_velocity;
                th.sync_engine_config();
            }
        }
    }

    fn build_print_state_snapshot(&self) -> PrintStateSnapshot {
        let now = monotonic_sec();
        let (total_dur, print_dur) = self.print_stats.durations(now);
        let (retracted, excluded) = if let Some(ref hw) = self.hw {
            if let Some(ref th) = hw.toolhead {
                (
                    th.firmware_retraction.is_retracted,
                    th.exclude_object
                        .excluded_objects
                        .iter()
                        .cloned()
                        .collect(),
                )
            } else {
                (false, Vec::new())
            }
        } else {
            (false, Vec::new())
        };
        PrintStateSnapshot {
            state: self.print_stats.state.to_string(),
            filename: self.print_stats.filename.clone(),
            print_duration: print_dur,
            total_duration: total_dur,
            filament_used: self.print_stats.filament_used,
            sdcard_root: self
                .sdcard
                .root_dir
                .clone()
                .unwrap_or_else(|| PathBuf::from("/mnt/UDISK/printer_data/gcodes")),
            sdcard_file_path: self.sdcard.full_path.clone(),
            sdcard_is_active: self.sdcard.is_active,
            next_file_position: self.sdcard.file_position,
            is_shutdown: self.state == PrinterState::Shutdown,
            firmware_retracted: retracted,
            excluded_objects: excluded,
        }
    }

    fn build_toolhead_snapshot(&self) -> ToolheadSnapshot {
        let now = monotonic_sec();
        let (pt, est_pt, pos, homed) = self.live_toolhead_timing_and_pos(now);
        let (
            ext_temp,
            ext_tgt,
            ext_pwr,
            ext_can,
            fil_d,
            pa,
            pa_st,
            bed_temp,
            bed_tgt,
            bed_pwr,
            ch_temp,
            ch_tgt,
            ch_pwr,
            ch_max_pwr,
        ) = if let Some(ref hw) = self.hw {
            let (et, etg, ep, ec) = hw
                .heater_mgr
                .heaters
                .get("extruder")
                .map(|h| {
                    let (c, t) = h.get_temp();
                    (c, t, h.last_pwm(), h.can_extrude() || h.pwm.as_ref().is_some_and(|p| p.mcu.is_fileoutput()))
                })
                .unwrap_or((25.0, 0.0, 0.0, true));
            let (fd, pa_v, st_v) = hw
                .toolhead
                .as_ref()
                .and_then(|th| th.extruder_cfg.as_ref())
                .map(|ecfg| {
                    (
                        ecfg.filament_diameter,
                        ecfg.pressure_advance,
                        ecfg.pressure_advance_smooth_time,
                    )
                })
                .unwrap_or((1.75, 0.038, 0.06));
            let (bt, btg, bp) = hw
                .heater_mgr
                .heaters
                .get("heater_bed")
                .map(|h| {
                    let (c, t) = h.get_temp();
                    (c, t, h.last_pwm())
                })
                .unwrap_or((25.0, 0.0, 0.0));
            let sensor_ch_temp = hw
                .heater_mgr
                .passive_sensors
                .get("temperature_sensor chamber_temperature")
                .map(|s| s.temperature());
            let (ct, ctg, cp, cmp) = hw
                .heater_mgr
                .heaters
                .get("heater_generic chamber_heater")
                .map(|h| {
                    let (c, t) = h.get_temp();
                    (sensor_ch_temp.unwrap_or(c), t, h.last_pwm(), h.max_power)
                })
                .unwrap_or((sensor_ch_temp.unwrap_or(25.0), 0.0, 0.0, 1.0));
            (et, etg, ep, ec, fd, pa_v, st_v, bt, btg, bp, ct, ctg, cp, cmp)
        } else {
            let ext = self.heaters.get("extruder");
            let bed = self.heaters.get("heater_bed");
            let ch = self.heaters.get("heater_generic chamber_heater");
            (
                ext.map(|h| h.temperature).unwrap_or(25.0),
                ext.map(|h| h.target).unwrap_or(0.0),
                ext.map(|h| h.power).unwrap_or(0.0),
                true,
                1.75,
                0.04,
                0.04,
                bed.map(|h| h.temperature).unwrap_or(25.0),
                bed.map(|h| h.target).unwrap_or(0.0),
                bed.map(|h| h.power).unwrap_or(0.0),
                ch.map(|h| h.temperature).unwrap_or(25.0),
                ch.map(|h| h.target).unwrap_or(0.0),
                ch.map(|h| h.power).unwrap_or(0.0),
                1.0,
            )
        };

        ToolheadSnapshot {
            position: pos,
            gcode_position: self.gcode_move.gcode_position,
            base_position: self.gcode_move.homing_origin,
            homing_position: self.gcode_move.homing_origin,
            absolute_coord: self.gcode_move.absolute_coordinates,
            absolute_extrude: self.gcode_move.absolute_extrude,
            speed: self.gcode_move.speed / 60.0,
            speed_factor: self.gcode_move.speed_factor,
            extrude_factor: self.gcode_move.extrude_factor,
            homed_axes: homed,
            max_velocity: self.gcode_move.max_velocity,
            max_accel: self.gcode_move.max_accel,
            minimum_cruise_ratio: self.gcode_move.minimum_cruise_ratio,
            square_corner_velocity: self.gcode_move.square_corner_velocity,
            axis_maximum: [
                self.gcode_move.axis_maximum[0],
                self.gcode_move.axis_maximum[1],
                self.gcode_move.axis_maximum[2],
            ],
            print_time: pt,
            estimated_print_time: est_pt,
            extruder_temp: ext_temp,
            extruder_target: ext_tgt,
            extruder_power: ext_pwr,
            extruder_can_extrude: ext_can,
            filament_diameter: fil_d,
            pressure_advance: pa,
            smooth_time: pa_st,
            bed_temp,
            bed_target: bed_tgt,
            bed_power: bed_pwr,
            chamber_temp: ch_temp,
            chamber_target: ch_tgt,
            chamber_power: ch_pwr,
            chamber_full_power: ch_max_pwr,
        }
    }

    fn lookup_fan_reading(&self, name: &str) -> Option<FanReading> {
        if let Some(ref hw) = self.hw {
            let fan = hw
                .fans
                .get(name)
                .or_else(|| hw.fans.get(&format!("fan_generic {}", name)))
                .or_else(|| hw.fans.get(&format!("heater_fan {}", name)))?;
            Some(FanReading {
                speed: fan.speed(),
                rpm: fan.rpm(),
            })
        } else {
            self.fans
                .get(name)
                .or_else(|| self.fans.get(&format!("fan_generic {}", name)))
                .map(|&spd| FanReading {
                    speed: spd,
                    rpm: None,
                })
        }
    }

    fn lookup_nozzle_filament_detected(&self) -> Option<bool> {
        let hw = self.hw.as_ref()?;
        hw.filament_sensors
            .get("filament_switch_sensor filament_sensor")
            .or_else(|| hw.filament_sensors.values().next())
            .map(|s| s.filament_detected.load(Ordering::Acquire))
    }

    fn lookup_cutter_switch_returned(&self, allow_live_query: bool) -> Option<bool> {
        let hw = self.hw.as_ref()?;
        if let Some(cached) = *hw.cutter_switch_state.lock().unwrap() {
            return Some(cached);
        }
        if allow_live_query {
            if let Some((ref mcu, ref pin, invert, q_oid)) = hw.cutter_pin_query {
                if mcu.is_fileoutput() {
                    return Some(true);
                }
                if let Ok(raw) = query_mcu_gpio_pin(mcu, q_oid, pin) {
                    let logical = (raw != 0) ^ invert;
                    *hw.cutter_switch_state.lock().unwrap() = Some(logical);
                    return Some(logical);
                }
            }
        }
        None
    }

    fn query_wake_pin_gpio(&self, chip: &str, pin: &str) -> Result<u8, String> {
        let hw = self
            .hw
            .as_ref()
            .ok_or_else(|| "hardware runtime not initialized".to_string())?;
        let Some((mcu, _oid, chip_oid)) =
            hw.wake_pins.get(&(chip.to_string(), pin.to_string()))
        else {
            return Err(format!("wake pin {}:{} not configured", chip, pin));
        };
        query_mcu_gpio_pin(mcu, *chip_oid, pin)
    }

    fn write_wake_pin_gpio(&self, chip: &str, pin: &str, level: u8) -> Result<(), String> {
        let hw = self
            .hw
            .as_ref()
            .ok_or_else(|| "hardware runtime not initialized".to_string())?;
        let Some((mcu, oid, _chip_oid)) =
            hw.wake_pins.get(&(chip.to_string(), pin.to_string()))
        else {
            return Err(format!("wake pin {}:{} not configured", chip, pin));
        };
        update_mcu_digital_pin(mcu, *oid, level)
    }

    fn lookup_purge_fan_config(&self) -> (i64, BTreeMap<String, i64>) {
        let mut def_val = 30i64;
        let mut mats = BTreeMap::new();
        for (k, v) in [("ABS", 0), ("ASA", 0), ("PC", 0), ("PCTG", 0), ("PETG", 0)] {
            mats.insert(k.to_string(), v);
        }
        if let Some(m) = self.macros.get("_PURGE_FAN") {
            let guard = m.variables.lock().unwrap();
            for (k, v) in guard.iter() {
                if k == "default" {
                    if let Some(i) = template_val_as_i64(v) {
                        def_val = i;
                    }
                } else if let Some(mat) = k.strip_prefix("fan_") {
                    if let Some(i) = template_val_as_i64(v) {
                        mats.insert(mat.to_ascii_uppercase(), i);
                    }
                }
            }
        }
        (def_val, mats)
    }

    fn lookup_chamber_fan_state(&self) -> Option<(f64, i64)> {
        let m = self.macros.get("_CHAMBER_FAN")?;
        let guard = m.variables.lock().unwrap();
        let mut target = 0.0;
        let mut manual = 0i64;
        for (k, v) in guard.iter() {
            if k == "target" {
                target = template_val_as_f64(v).unwrap_or(0.0);
            } else if k == "manual" {
                manual = template_val_as_i64(v).unwrap_or(0);
            }
        }
        Some((target, manual))
    }

    fn lookup_bed_mesh_plr_state(&self) -> Option<JsonValue> {
        let hw = self.hw.as_ref()?;
        let th = hw.toolhead.as_ref()?;
        let name = th.bed_mesh.active_profile.as_ref()?;
        let prof = th.bed_mesh.profiles.get(name)?;
        let rows = matrix_rows(&prof.probed_matrix, prof.x_count, prof.y_count);
        Some(json!({
            "name": name,
            "params": {
                "min_x": prof.mesh_x_min,
                "max_x": prof.mesh_x_max,
                "min_y": prof.mesh_y_min,
                "max_y": prof.mesh_y_max,
                "x_count": prof.x_count,
                "y_count": prof.y_count,
                "mesh_x_pps": prof.x_pps,
                "mesh_y_pps": prof.y_pps,
                "algo": match prof.algo {
                    MeshAlgorithm::Lagrange => "lagrange",
                    MeshAlgorithm::Bicubic => "bicubic",
                },
                "tension": prof.tension,
            },
            "matrix": rows,
        }))
    }

    fn restore_bed_mesh_from_plr(&mut self, mesh: Option<&JsonValue>) -> Result<(), String> {
        let Some(ref mut hw) = self.hw else {
            return Ok(());
        };
        let Some(ref mut th) = hw.toolhead else {
            return Ok(());
        };
        let Some(val) = mesh else {
            th.bed_mesh.clear();
            th.sync_engine_config();
            return Ok(());
        };
        let name = val
            .get("name")
            .and_then(JsonValue::as_str)
            .unwrap_or("plr_restored")
            .to_string();
        let params = val.get("params").unwrap_or(&JsonValue::Null);
        let rows = val
            .get("matrix")
            .and_then(JsonValue::as_array)
            .ok_or_else(|| "PLR mesh missing matrix array".to_string())?;
        let y_count = rows.len();
        let x_count = rows
            .first()
            .and_then(JsonValue::as_array)
            .map(Vec::len)
            .unwrap_or(0);
        if x_count < 2 || y_count < 2 {
            return Err("PLR mesh matrix smaller than 2x2".into());
        }
        let mut flat = Vec::with_capacity(x_count * y_count);
        for row in rows {
            let arr = row
                .as_array()
                .ok_or_else(|| "PLR mesh row is not an array".to_string())?;
            if arr.len() != x_count {
                return Err("PLR mesh row width mismatch".into());
            }
            for cell in arr {
                flat.push(cell.as_f64().unwrap_or(0.0));
            }
        }
        let algo = match params
            .get("algo")
            .and_then(JsonValue::as_str)
            .unwrap_or("bicubic")
        {
            "lagrange" => MeshAlgorithm::Lagrange,
            _ => MeshAlgorithm::Bicubic,
        };
        let prof = BedMeshProfile {
            name,
            probed_matrix: flat,
            x_count,
            y_count,
            mesh_x_min: params.get("min_x").and_then(JsonValue::as_f64).unwrap_or(5.0),
            mesh_x_max: params.get("max_x").and_then(JsonValue::as_f64).unwrap_or(345.0),
            mesh_y_min: params.get("min_y").and_then(JsonValue::as_f64).unwrap_or(5.0),
            mesh_y_max: params.get("max_y").and_then(JsonValue::as_f64).unwrap_or(345.0),
            x_pps: params.get("mesh_x_pps").and_then(JsonValue::as_u64).unwrap_or(2) as usize,
            y_pps: params.get("mesh_y_pps").and_then(JsonValue::as_u64).unwrap_or(2) as usize,
            algo,
            tension: params.get("tension").and_then(JsonValue::as_f64).unwrap_or(0.2),
        };
        th.load_bed_mesh_profile(prof).map_err(|e| e.to_string())
    }

    fn lookup_z_frame_state(&self) -> (Option<PlrZFrame>, f64, Option<Vec<f64>>) {
        let Some(ref hw) = self.hw else {
            return (None, std::f64::consts::PI * 0.875 * 0.875, None);
        };
        let area = hw
            .toolhead
            .as_ref()
            .and_then(|th| th.extruder_cfg.as_ref())
            .map(|ec| {
                let r = 0.5 * ec.filament_diameter;
                std::f64::consts::PI * r * r
            })
            .unwrap_or(std::f64::consts::PI * 0.875 * 0.875);
        let saved_zt = hw.z_tilt.as_ref().and_then(|zt| {
            if !zt.last_adjustments.is_empty() {
                Some(zt.last_adjustments.clone())
            } else {
                zt.load_saved()
            }
        });
        let z_frame = hw.z_align.as_ref().and_then(|za| {
            let status = za.get_status();
            let bm = status.get("bottom_mcu")?.as_object()?;
            let mut motors = BTreeMap::new();
            for (k, v) in bm {
                if let Some(f) = v.as_f64() {
                    motors.insert(k.clone(), f);
                }
            }
            if motors.is_empty() {
                return None;
            }
            Some(PlrZFrame {
                motors,
                position_endstop: za.cfg.position_endstop,
                extra: BTreeMap::new(),
            })
        });
        (z_frame, area, saved_zt)
    }

    fn active_loaded_z_mesh_data(&self) -> Option<ZMeshData> {
        let hw = self.hw.as_ref()?;
        let th = hw.toolhead.as_ref()?;
        let name = th.bed_mesh.active_profile.as_ref()?;
        let prof = th.bed_mesh.profiles.get(name)?;
        Some(ZMeshData {
            min_x: prof.mesh_x_min,
            max_x: prof.mesh_x_max,
            min_y: prof.mesh_y_min,
            max_y: prof.mesh_y_max,
            matrix: matrix_rows(&prof.probed_matrix, prof.x_count, prof.y_count),
        })
    }

    fn query_hardware_or_suite_status(&self, object_name: &str) -> Option<JsonValue> {
        if let Some(ref suite) = self.suite {
            let view = LiveHostAdapterView(self);
            if let Some(v) = suite.query_single_status(&view, object_name) {
                return Some(v);
            }
        } else if let Some(v) = self.cached_suite_statuses.get(object_name) {
            return Some(v.clone());
        }

        let hw = self.hw.as_ref()?;

        if object_name == "mcu" || object_name.starts_with("mcu ") {
            let mcu_key = if object_name == "mcu" {
                "mcu"
            } else {
                object_name["mcu ".len()..].trim()
            };
            let mcu = hw.registry.get(mcu_key)?;
            let (id_ver, id_build_ver) = mcu.get_version_info();
            let mcu_version = if !id_ver.is_empty() {
                id_ver
            } else {
                mcu.get_constant_str("version")
                    .unwrap_or_else(|| "v0.12.0-k2".into())
            };
            let mcu_build_versions = if !id_build_ver.is_empty() {
                id_build_ver
            } else {
                mcu.get_constant_str("build_versions").unwrap_or_default()
            };
            return Some(json!({
                "mcu_version": mcu_version,
                "mcu_build_versions": mcu_build_versions,
                "mcu_constants": {
                    "MCU": mcu.get_constant_str("MCU").unwrap_or_else(|| "gd32f303xe".into()),
                    "CLOCK_FREQ": mcu.mcu_freq() as u64,
                    "ADC_MAX": mcu.get_constant_i64("ADC_MAX").unwrap_or(4095),
                },
                "last_stats": parse_mcu_last_stats_json(mcu),
            }));
        }

        if object_name == "heaters" {
            let avail_heaters: Vec<String> = hw.heater_mgr.heaters.keys().cloned().collect();
            let mut avail_sensors: Vec<String> = avail_heaters.clone();
            avail_sensors.extend(hw.heater_mgr.passive_sensors.keys().cloned());
            avail_sensors.extend(hw.heater_mgr.host_sensors.keys().cloned());
            if let Some(ref suite) = self.suite {
                for k in suite.motor_bus.get_temp_sensor_statuses().into_keys() {
                    if !avail_sensors.contains(&k) {
                        avail_sensors.push(k);
                    }
                }
            } else {
                for k in self.cached_suite_statuses.keys() {
                    if k.starts_with("temperature_sensor ") && !avail_sensors.contains(k) {
                        avail_sensors.push(k.clone());
                    }
                }
            }
            return Some(json!({
                "available_heaters": avail_heaters,
                "available_sensors": avail_sensors,
                "available_monitors": [],
            }));
        }

        if let Some(h) = hw.heater_mgr.heaters.get(object_name) {
            let (cur, tgt) = h.get_temp();
            let mut obj = json!({
                "temperature": cur,
                "target": tgt,
                "power": h.last_pwm(),
            });
            if object_name == "extruder" {
                let (pa, st, exp, vc, sync, fast_st, slow_st, slow_w, ve_lead, t_off, droop, max_flow) =
                    hw.toolhead
                        .as_ref()
                        .and_then(|th| th.extruder_cfg.as_ref())
                        .map(|ec| {
                            (
                                ec.pressure_advance,
                                ec.pressure_advance_smooth_time,
                                ec.pa_exponent,
                                ec.pa_ref_velocity,
                                ec.pa_shaper_sync,
                                ec.pa_fast_smooth_time,
                                ec.pa_slow_smooth_time,
                                ec.pa_slow_weight,
                                ec.pa_ve_lead,
                                ec.time_offset,
                                ec.flow_droop_beta,
                                ec.max_flow,
                            )
                        })
                        .unwrap_or((
                            0.038, 0.06, 1.0, 2.0, true, 0.0, 0.095, 0.0, 0.0, 0.0, 0.0, 0.0,
                        ));
                let (cur_q, pred_q, ff_pwm) = h.volumetric_flow_telemetry();
                let th_snap = h.thermal_model_snapshot();
                obj["can_extrude"] = JsonValue::Bool(
                    h.can_extrude() || h.pwm.as_ref().is_some_and(|p| p.mcu.is_fileoutput()),
                );
                obj["pressure_advance"] = json!(pa);
                obj["smooth_time"] = json!(st);
                obj["pa_exponent"] = json!(exp);
                obj["pa_ref_velocity"] = json!(vc);
                obj["pa_shaper_sync"] = json!(sync);
                obj["pa_fast_smooth_time"] = json!(fast_st);
                obj["pa_slow_smooth_time"] = json!(slow_st);
                obj["pa_slow_weight"] = json!(slow_w);
                obj["pa_ve_lead"] = json!(ve_lead);
                obj["flow_droop_beta"] = json!(droop);
                obj["max_flow"] = json!(max_flow);
                obj["current_flow"] = json!((cur_q * 100.0).round() / 100.0);
                obj["predicted_flow"] = json!((pred_q * 100.0).round() / 100.0);
                obj["flow_feedforward_pwm"] = json!((ff_pwm * 10000.0).round() / 10000.0);
                obj["fan_feedforward_gain"] =
                    json!((th_snap.active_fan_gain * 10000.0).round() / 10000.0);
                obj["thermal_rms_err_c"] = json!(th_snap.rms_err_c);
                obj["thermal_max_droop_c"] = json!(th_snap.max_droop_c);
                obj["thermal_max_overshoot_c"] = json!(th_snap.max_overshoot_c);
                obj["time_offset"] = json!(t_off);
            }
            return Some(obj);
        }

        if let Some(s) = hw.heater_mgr.passive_sensors.get(object_name) {
            let t = s.temperature();
            return Some(json!({
                "temperature": t,
                "measured_min_temp": t,
                "measured_max_temp": t,
            }));
        }

        if let Some(hs) = hw.heater_mgr.host_sensors.get(object_name) {
            let t = hs.temperature();
            return Some(json!({
                "temperature": t,
                "measured_min_temp": t,
                "measured_max_temp": t,
            }));
        }

        if let Some(fan) = hw.fans.get(object_name) {
            let mut map = JsonMap::with_capacity(5);
            map.insert("speed".to_string(), json!(fan.speed()));
            map.insert("rpm".to_string(), json!(fan.rpm()));
            if fan.tachometer.is_some() {
                map.insert("rpm_mode".to_string(), json!(fan.rpm_mode()));
            }
            if let Some(trpm) = fan.target_rpm() {
                map.insert("target_rpm".to_string(), json!(trpm));
                map.insert("rpm_stalled".to_string(), json!(fan.rpm_stalled()));
            }
            return Some(JsonValue::Object(map));
        }

        if let Some(pin) = hw.output_pins.get(object_name) {
            return Some(json!({
                "value": pin.value(),
            }));
        }

        if let Some(fs_obj) = hw.filament_sensors.get(object_name) {
            return Some(json!({
                "filament_detected": fs_obj.filament_detected.load(Ordering::Acquire),
                "enabled": fs_obj.enabled.load(Ordering::Acquire),
            }));
        }

        match object_name {
            "stepper_enable" => {
                let map = hw
                    .toolhead
                    .as_ref()
                    .map(|th| th.stepper_enable.status())
                    .unwrap_or_default();
                Some(json!({ "steppers": map }))
            }
            "query_endstops" => Some(json!({
                "last_query": hw.last_endstop_query,
            })),
            "firmware_retraction" => {
                let fr = hw.toolhead.as_ref()?.firmware_retraction;
                Some(json!({
                    "retract_length": fr.retract_length,
                    "retract_speed": fr.retract_speed,
                    "unretract_extra_length": fr.unretract_extra_length,
                    "unretract_speed": fr.unretract_speed,
                }))
            }
            "input_shaper" => {
                let is = &hw.toolhead.as_ref()?.input_shaper;
                Some(json!({
                    "shaper_type_x": is.x.shaper_type.as_str(),
                    "shaper_freq_x": is.x.freq,
                    "damping_ratio_x": is.x.damping_ratio,
                    "shaper_type_y": is.y.shaper_type.as_str(),
                    "shaper_freq_y": is.y.freq,
                    "damping_ratio_y": is.y.damping_ratio,
                }))
            }
            "bed_mesh" => {
                let bm = &hw.toolhead.as_ref()?.bed_mesh;
                let mut profiles_json = JsonMap::new();
                for (pname, prof) in &bm.profiles {
                    profiles_json.insert(
                        pname.clone(),
                        json!({
                            "points": matrix_rows(&prof.probed_matrix, prof.x_count, prof.y_count),
                            "mesh_params": {
                                "min_x": prof.mesh_x_min,
                                "max_x": prof.mesh_x_max,
                                "min_y": prof.mesh_y_min,
                                "max_y": prof.mesh_y_max,
                                "x_count": prof.x_count,
                                "y_count": prof.y_count,
                                "mesh_x_pps": prof.x_pps,
                                "mesh_y_pps": prof.y_pps,
                                "algo": match prof.algo {
                                    MeshAlgorithm::Lagrange => "lagrange",
                                    MeshAlgorithm::Bicubic => "bicubic",
                                },
                                "tension": prof.tension,
                            }
                        }),
                    );
                }
                if let Some(ref active_name) = bm.active_profile {
                    if let Some(prof) = bm.profiles.get(active_name) {
                        return Some(json!({
                            "profile_name": active_name,
                            "mesh_min": [prof.mesh_x_min, prof.mesh_y_min],
                            "mesh_max": [prof.mesh_x_max, prof.mesh_y_max],
                            "probed_matrix": matrix_rows(&prof.probed_matrix, prof.x_count, prof.y_count),
                            "mesh_matrix": matrix_rows(&bm.active_grid, bm.grid_x_cnt, bm.grid_y_cnt),
                            "profiles": profiles_json,
                        }));
                    }
                }
                Some(json!({
                    "profile_name": "",
                    "mesh_min": [0.0, 0.0],
                    "mesh_max": [0.0, 0.0],
                    "probed_matrix": [[]],
                    "mesh_matrix": [[]],
                    "profiles": profiles_json,
                }))
            }
            "exclude_object" => {
                let eo = &hw.toolhead.as_ref()?.exclude_object;
                let objs: Vec<JsonValue> = eo
                    .objects
                    .iter()
                    .map(|o| {
                        json!({
                            "name": o.name,
                            "center": o.center,
                            "polygon": o.polygon,
                        })
                    })
                    .collect();
                let excl: Vec<String> = eo.excluded_objects.iter().cloned().collect();
                Some(json!({
                    "objects": objs,
                    "excluded_objects": excl,
                    "current_object": eo.current_object,
                }))
            }
            "z_tilt" => {
                let zt = hw.z_tilt.as_ref()?;
                let z_en = hw
                    .toolhead
                    .as_ref()
                    .and_then(|th| th.stepper_enable.status().get("stepper_z").copied())
                    .unwrap_or(false);
                let saved_valid = zt.has_valid_saved(2.0);
                let warm_ready = hw.is_z_warm_ready(2.0, false);
                Some(json!({
                    "applied": zt.applied,
                    "saved": zt.load_saved().is_some(),
                    "saved_valid": saved_valid,
                    "z_enabled": z_en,
                    "warm_ready": warm_ready,
                    "adjustments": zt.last_adjustments,
                }))
            }
            "screws_tilt_adjust" => {
                let st = hw.screws_tilt.as_ref()?;
                let mut res_map = JsonMap::new();
                for (k, adj) in &st.last_results {
                    res_map.insert(
                        k.clone(),
                        json!({
                            "z": adj.z,
                            "sign": adj.sign,
                            "adjust": adj.adjust,
                            "is_base": adj.is_base,
                        }),
                    );
                }
                Some(json!({
                    "error": st.max_diff_error,
                    "max_deviation": null,
                    "results": res_map,
                }))
            }
            "probe" => {
                let prt = hw.prtouch.as_ref()?;
                Some(json!({
                    "name": "prtouch_mainline",
                    "last_query": false,
                    "last_z_result": prt.get_status().get("last_z_result").cloned().unwrap_or(json!(0.0)),
                }))
            }
            "prtouch_mainline" | "prtouch_v3" => Some(hw.prtouch.as_ref()?.get_status()),
            "k2_z_align" => {
                let mut st = hw.z_align.as_ref()?.get_status();
                let warm_ready = hw.is_z_warm_ready(2.0, false);
                if let Some(obj) = st.as_object_mut() {
                    obj.insert("session_homed".to_string(), json!(hw.z_cold_boot_verified));
                    obj.insert("z_motors_held".to_string(), json!(!hw.z_motors_lost_power));
                    obj.insert("warm_ready".to_string(), json!(warm_ready));
                }
                Some(st)
            }
            "lis2dw_k2" => Some(json!({ "name": hw.lis2dw.as_ref()?.name })),
            "pa_pressure_log" => Some(json!({ "last_result": hw.pa_log.last_result })),
            "k2_nozzle_cam" => Some(hw.nozzle_cam.as_ref()?.get_status()),
            "k2_belt_tension" => Some(hw.belt_tension.as_ref()?.get_status()),
            "k2_side_rfid" => Some(hw.side_rfid.as_ref()?.get_status()),
            "extrusion_health" => Some(hw.extrusion_health.get_status()),
            "mechanical_health" => Some(hw.mech_health.get_status()),
            "foc_autotune" => Some(hw.foc_autotune.get_status()),
            _ => None,
        }
    }

    // ---- Built-in Motion / Thermal / Fan / Pin Execution -------------------

    fn exec_linear_move(&mut self, gcmd: &GCodeCommand) -> Result<(), GCodeError> {
        if let Some(f_str) = gcmd.get_opt_str("F") {
            if !f_str.is_empty() {
                let f = gcmd.get_f64("F")?;
                if f > 0.0 {
                    self.gcode_move.speed = f;
                }
            }
        }
        let mut new_gp = self.gcode_move.gcode_position;
        for (idx, axis) in ["X", "Y", "Z"].iter().enumerate() {
            if let Some(s) = gcmd.get_opt_str(axis) {
                if !s.is_empty() {
                    let v = gcmd.get_f64(axis)?;
                    new_gp[idx] = if self.gcode_move.absolute_coordinates {
                        v
                    } else {
                        new_gp[idx] + v
                    };
                }
            }
        }
        let mut delta_e = 0.0;
        if let Some(s) = gcmd.get_opt_str("E") {
            if !s.is_empty() {
                let v = gcmd.get_f64("E")?;
                let prev_e = new_gp[3];
                // Upstream Klipper (`gcode_move.py`): `E` is absolute ONLY when BOTH
                // `absolute_coordinates` (`G90`) AND `absolute_extrude` (`M82`) are active.
                let eff_abs_e =
                    self.gcode_move.absolute_coordinates && self.gcode_move.absolute_extrude;
                let next_e = if eff_abs_e { v } else { prev_e + v };
                delta_e = (next_e - prev_e) * self.gcode_move.extrude_factor;
                new_gp[3] = next_e;
            }
        }
        // Always derive un-meshed XYZ from `new_gp[0..3] + homing_origin[0..3]` (never from
        // post-mesh `th.position()[2]`) so `[bed_mesh]` Z compensation never accumulates across
        // XY-only moves!
        let live_e = self.live_toolhead_position()[3];
        let unmeshed_pos = [
            new_gp[0] + self.gcode_move.homing_origin[0],
            new_gp[1] + self.gcode_move.homing_origin[1],
            new_gp[2] + self.gcode_move.homing_origin[2],
            live_e + delta_e,
        ];
        let mut resulting_th_pos = unmeshed_pos;

        if let Some(ref mut hw) = self.hw {
            if delta_e.abs() > 1.0e-12 {
                if let Some(ext_h) = hw.heater_mgr.heaters.get("extruder") {
                    let sim = ext_h.pwm.as_ref().is_some_and(|p| p.mcu.is_fileoutput());
                    if !sim && !ext_h.can_extrude() {
                        return Err(GCodeError::new(format!(
                            "Extrude below minimum temp ({:.1}C < {:.1}C)",
                            ext_h.get_temp().0,
                            ext_h.min_extrude_temp
                        )));
                    }
                }
            }
            if let Some(ref mut th) = hw.toolhead {
                if let Some(ref curr_obj) = th.exclude_object.current_object {
                    if th.exclude_object.excluded_objects.contains(curr_obj) {
                        self.gcode_move.gcode_position = new_gp;
                        return Ok(());
                    }
                }
                let speed_mm_s =
                    ((self.gcode_move.speed / 60.0) * self.gcode_move.speed_factor).max(0.1);
                th.move_gcode_to(unmeshed_pos, speed_mm_s)
                    .map_err(|e| GCodeError::new(e.to_string()))?;
                resulting_th_pos = th.position();
            }
        }

        self.gcode_move.gcode_position = new_gp;
        self.gcode_move.position = resulting_th_pos;
        if delta_e > 0.0 {
            self.print_stats.note_extrude(delta_e, monotonic_sec());
        }
        Ok(())
    }

    fn exec_arc_move(&mut self, gcmd: &GCodeCommand, clockwise: bool) -> Result<(), GCodeError> {
        if let Some(f_str) = gcmd.get_opt_str("F") {
            if !f_str.is_empty() {
                let f = gcmd.get_f64("F")?;
                if f > 0.0 {
                    self.gcode_move.speed = f;
                }
            }
        }
        let live_e = self.live_toolhead_position()[3];
        let start_unmeshed = [
            self.gcode_move.gcode_position[0] + self.gcode_move.homing_origin[0],
            self.gcode_move.gcode_position[1] + self.gcode_move.homing_origin[1],
            self.gcode_move.gcode_position[2] + self.gcode_move.homing_origin[2],
            live_e,
        ];
        let mut new_gp = self.gcode_move.gcode_position;
        for (idx, axis) in ["X", "Y", "Z"].iter().enumerate() {
            if let Some(s) = gcmd.get_opt_str(axis) {
                if !s.is_empty() {
                    let v = gcmd.get_f64(axis)?;
                    new_gp[idx] = if self.gcode_move.absolute_coordinates {
                        v
                    } else {
                        new_gp[idx] + v
                    };
                }
            }
        }
        let target_xyz = [
            new_gp[0] + self.gcode_move.homing_origin[0],
            new_gp[1] + self.gcode_move.homing_origin[1],
            new_gp[2] + self.gcode_move.homing_origin[2],
        ];

        let eff_abs_e =
            self.gcode_move.absolute_coordinates && self.gcode_move.absolute_extrude;
        let mut e_arg = None;
        let mut delta_e = 0.0;
        if let Some(s) = gcmd.get_opt_str("E") {
            if !s.is_empty() {
                let v = gcmd.get_f64("E")?;
                let prev_e = new_gp[3];
                let next_e = if eff_abs_e { v } else { prev_e + v };
                delta_e = (next_e - prev_e) * self.gcode_move.extrude_factor;
                new_gp[3] = next_e;
                e_arg = Some(if eff_abs_e {
                    live_e + delta_e
                } else {
                    delta_e
                });
            }
        }

        if let Some(ref mut hw) = self.hw {
            if let Some(ref th) = hw.toolhead {
                if let Some(ref curr_obj) = th.exclude_object.current_object {
                    if th.exclude_object.excluded_objects.contains(curr_obj) {
                        self.gcode_move.gcode_position = new_gp;
                        return Ok(());
                    }
                }
            }
            if delta_e.abs() > 1.0e-12 {
                if let Some(ext_h) = hw.heater_mgr.heaters.get("extruder") {
                    let sim = ext_h.pwm.as_ref().is_some_and(|p| p.mcu.is_fileoutput());
                    if !sim && !ext_h.can_extrude() {
                        return Err(GCodeError::new("Extrude below minimum temp"));
                    }
                }
            }
            if let Some(ref mut th) = hw.toolhead {
                let plane = th.arcs.plane;
                let (ax0, ax1, off_k0, off_k1) = match plane {
                    1 => (0usize, 2usize, "I", "K"),
                    2 => (1usize, 2usize, "J", "K"),
                    _ => (0usize, 1usize, "I", "J"),
                };
                let offset_2d = if gcmd.get_opt_str("R").is_some() {
                    let r = gcmd.get_f64("R")?;
                    arc_radius_to_offset(
                        [start_unmeshed[ax0], start_unmeshed[ax1]],
                        [target_xyz[ax0], target_xyz[ax1]],
                        r,
                        clockwise,
                    )?
                } else {
                    [gcmd.get_f64_or(off_k0, 0.0)?, gcmd.get_f64_or(off_k1, 0.0)?]
                };
                let p_turns = gcmd.get_int_or("P", 1)?.max(1) as i32;
                let waypoints = th
                    .arcs
                    .plan_arc(
                        start_unmeshed,
                        target_xyz,
                        offset_2d,
                        clockwise,
                        p_turns,
                        e_arg,
                        eff_abs_e,
                    )
                    .map_err(|e| GCodeError::new(e.to_string()))?;
                let speed_mm_s =
                    ((self.gcode_move.speed / 60.0) * self.gcode_move.speed_factor).max(0.1);
                for wp in waypoints {
                    if let Err(e) = th.move_gcode_to(wp, speed_mm_s) {
                        let actual_pos = th.position();
                        let unmeshed = if th.bed_mesh.active_profile.is_some() {
                            th.get_engine_state().bm_last_pos
                        } else {
                            actual_pos
                        };
                        self.gcode_move.position = actual_pos;
                        for i in 0..3 {
                            self.gcode_move.gcode_position[i] =
                                unmeshed[i] - self.gcode_move.homing_origin[i];
                        }
                        return Err(GCodeError::new(e.to_string()));
                    }
                }
                self.gcode_move.position = th.position();
                self.gcode_move.gcode_position = new_gp;
                if delta_e > 0.0 {
                    self.print_stats.note_extrude(delta_e, monotonic_sec());
                }
                return Ok(());
            }
        }

        self.gcode_move.gcode_position = new_gp;
        self.gcode_move.position = [
            target_xyz[0],
            target_xyz[1],
            target_xyz[2],
            live_e + delta_e,
        ];
        if delta_e > 0.0 {
            self.print_stats.note_extrude(delta_e, monotonic_sec());
        }
        Ok(())
    }

    fn exec_firmware_retract(&mut self, retract: bool) -> Result<(), GCodeError> {
        if let Some(ref mut hw) = self.hw {
            if let Some(ref th) = hw.toolhead {
                if let Some(ref curr_obj) = th.exclude_object.current_object {
                    if th.exclude_object.excluded_objects.contains(curr_obj) {
                        return Ok(());
                    }
                }
            }
            let will_move_e = hw.toolhead.as_ref().is_some_and(|th| {
                if retract {
                    !th.firmware_retraction.is_retracted
                        && th.firmware_retraction.retract_length > 0.0
                } else {
                    th.firmware_retraction.is_retracted
                        && th.firmware_retraction.unretract_length() > 0.0
                }
            });
            if will_move_e {
                if let Some(ext_h) = hw.heater_mgr.heaters.get("extruder") {
                    let sim = ext_h.pwm.as_ref().is_some_and(|p| p.mcu.is_fileoutput());
                    if !sim && !ext_h.can_extrude() {
                        return Err(GCodeError::new(format!(
                            "Extrude below minimum temp ({:.1}C < {:.1}C)",
                            ext_h.get_temp().0,
                            ext_h.min_extrude_temp
                        )));
                    }
                }
            }
            if let Some(ref mut th) = hw.toolhead {
                th.execute_firmware_retract(retract)
                    .map_err(|e| GCodeError::new(e.to_string()))?;
                self.gcode_move.position = th.position();
            }
        }
        Ok(())
    }

    fn exec_dwell(&mut self, gcmd: &GCodeCommand) -> Result<(), GCodeError> {
        let delay_s = if gcmd.get_opt_str("P").is_some() {
            (gcmd.get_f64("P")? / 1000.0).max(0.0)
        } else if gcmd.get_opt_str("S").is_some() {
            gcmd.get_f64("S")?.max(0.0)
        } else {
            0.0
        };
        if delay_s <= 0.0 {
            return Ok(());
        }
        if self.is_all_mcus_simulated() {
            if let Some(ref mut hw) = self.hw {
                if let Some(ref mut th) = hw.toolhead {
                    th.dwell(delay_s)
                        .map_err(|e| GCodeError::new(e.to_string()))?;
                }
            }
            return Ok(());
        }
        // Chunk `G4` in `<= 0.500 s` increments (`BLKR-K2`, matching `klippy/extras/gcode_move.py`)
        // so `90 × G4 P1000` in `_HEAT_SOAK` dwells in real wall-clock time without wrapping
        // 32-bit `120 MHz` `clock32` (`35.79 s`).
        let mut remaining = delay_s;
        let mut last_end_pt = 0.0;
        while remaining > 0.0 {
            let chunk = remaining.min(0.500);
            remaining -= chunk;
            let mut chunk_end_pt = 0.0;
            if let Some(ref mut hw) = self.hw {
                if let Some(ref mut th) = hw.toolhead {
                    chunk_end_pt = th
                        .dwell(chunk)
                        .map_err(|e| GCodeError::new(e.to_string()))?;
                }
            }
            if chunk_end_pt > 0.0 {
                last_end_pt = chunk_end_pt;
                let wait_pt = (chunk_end_pt - 0.500).max(0.0);
                if wait_pt > 0.0 {
                    self.wait_until_print_time_reached(wait_pt)?;
                }
            }
        }
        if last_end_pt > 0.0 {
            let final_wait = (last_end_pt - 0.250).max(0.0);
            if final_wait > 0.0 {
                self.wait_until_print_time_reached(final_wait)?;
            }
        }
        Ok(())
    }

    /// Best-effort RS485 homing-override error unwind: clears sensorless stall latch (`000c0b`)
    /// on X (`129`) & Y (`130`), disarms stall mode back to print protection (`DATA=2`), and
    /// restores Motor X position-loop `Kp` (`ID=70`) to its pre-homing baseline (`100`), even if
    /// an MCU just transitioned `GCodeHost` to `PrinterState::Shutdown`!
    fn unwind_homing_override_rs485_safety(&mut self, baseline_x_kp: f64) {
        let (Some(mut suite), Some(mut transport)) =
            (self.suite.take(), self.bus_transport.take())
        else {
            return;
        };
        {
            let mut adapter = LiveHostAdapterMut(self);
            let _ = suite.dispatch_gcode(
                &mut adapter,
                &mut *transport,
                "MOTOR_BUS_SEND ADDR=129 PAYLOAD=000c0b",
                None,
                &[],
                10.0,
            );
            let _ = suite.dispatch_gcode(
                &mut adapter,
                &mut *transport,
                "MOTOR_BUS_SEND ADDR=130 PAYLOAD=000c0b",
                None,
                &[],
                10.0,
            );
            let _ = suite.dispatch_gcode(
                &mut adapter,
                &mut *transport,
                "MOTOR_STALL_MODE DATA=2",
                None,
                &[],
                10.0,
            );
            let kp_cmd = format!(
                "MOTOR_SYS_PARAM NUM=1 DATA=1 ID=70 PARAMS={} PARAMS_TYPE=float",
                baseline_x_kp
            );
            let _ = suite.dispatch_gcode(
                &mut adapter,
                &mut *transport,
                &kp_cmd,
                None,
                &[],
                10.0,
            );
        }
        self.suite = Some(suite);
        self.bus_transport = Some(transport);
        self.refresh_cached_suite_statuses();
        self.slow_telemetry_dirty.store(true, Ordering::Release);
    }

    fn exec_motor_off(&mut self) -> Result<(), GCodeError> {
        self.gcode_move.homed_axes.clear();
        if let Some(ref mut hw) = self.hw {
            let was_trammed = hw.z_tilt.as_ref().is_some_and(|zt| zt.applied);
            if let Some(ref mut zt) = hw.z_tilt {
                zt.note_motor_off();
            }
            if let Some(ref mut th) = hw.toolhead {
                if th.homed_axes[2] {
                    hw.z_last_known_pos = Some(th.position()[2]);
                    hw.z_trammed_at_motor_off = was_trammed;
                    hw.z_at_bottom_switch_plane_at_motor_off = hw.z_at_bottom_switch_plane;
                }
                hw.z_motors_lost_power = true;
                hw.z_at_bottom_switch_plane = false;
                th.flush_step_generation()
                    .map_err(|e| GCodeError::new(e.to_string()))?;
                let pt = th.get_last_move_time().map_err(|e| GCodeError::new(e.to_string()))?;
                th.stepper_enable
                    .motor_off(pt)
                    .map_err(|e| GCodeError::new(e.to_string()))?;
                th.clear_homing_state("xyz");
            }
        }
        if let Some(ref mut suite) = self.suite {
            suite.safety.motors_off(monotonic_sec());
        }
        Ok(())
    }

    fn clear_axis_homing_and_sync(&mut self, axes: &str) {
        if let Some(ref mut hw) = self.hw {
            if let Some(ref mut th) = hw.toolhead {
                th.clear_homing_state(axes);
                let pos = th.position();
                let homed = th.homed_axes;
                self.gcode_move.position = pos;
                let mut h_str = String::new();
                if homed[0] {
                    h_str.push('x');
                }
                if homed[1] {
                    h_str.push('y');
                }
                if homed[2] {
                    h_str.push('z');
                }
                self.gcode_move.homed_axes = h_str;
            }
        }
    }

    fn exec_g28(&mut self, gcmd: &GCodeCommand) -> Result<(), GCodeError> {
        if let Some(ref mut suite) = self.suite {
            suite.safety.homing_begin(monotonic_sec());
        }
        let res = self.exec_g28_inner(gcmd);
        if let Some(ref mut suite) = self.suite {
            suite.safety.homing_end(monotonic_sec());
        }
        res
    }

    fn exec_g28_inner(&mut self, gcmd: &GCodeCommand) -> Result<(), GCodeError> {
        let req_x = gcmd.has_flag("X");
        let req_y = gcmd.has_flag("Y");
        let req_z = gcmd.has_flag("Z");
        let home_all = !req_x && !req_y && !req_z;

        // 1. Check `[homing_override]` if not already inside `[homing_override]`!
        let override_tpl = if let Some(ref mut hw) = self.hw {
            if let Some(ref mut ho) = hw.homing_override {
                let matches_axis = home_all
                    || (req_x && ho.axes.contains('x'))
                    || (req_y && ho.axes.contains('y'))
                    || (req_z && ho.axes.contains('z'));
                if !ho.in_override && matches_axis {
                    ho.in_override = true;
                    Some(ho.template.clone())
                } else {
                    None
                }
            } else {
                None
            }
        } else {
            None
        };

        if let Some(tpl) = override_tpl {
            let saved_max_velocity = self.gcode_move.max_velocity;
            let saved_max_accel = self.gcode_move.max_accel;
            let saved_max_jerk = self.gcode_move.max_jerk;
            let saved_mcr = self.gcode_move.minimum_cruise_ratio;
            let saved_scv = self.gcode_move.square_corner_velocity;
            let baseline_x_kp = self
                .config
                .get_f64("k2_motor_bus", "x_controller_pos_loop_pid_param_kp")
                .unwrap_or(100.0);
            let res = self.eval_and_run_template(&tpl, gcmd);
            if let Some(ref mut hw) = self.hw {
                if let Some(ref mut ho) = hw.homing_override {
                    ho.in_override = false;
                }
            }
            if res.is_err() {
                let _ = self.check_and_propagate_mcu_shutdown();
                self.gcode_move.max_velocity = saved_max_velocity;
                self.gcode_move.max_accel = saved_max_accel;
                self.gcode_move.max_jerk = saved_max_jerk;
                self.gcode_move.minimum_cruise_ratio = saved_mcr;
                self.gcode_move.square_corner_velocity = saved_scv;
                self.sync_toolhead_limits();
                self.unwind_homing_override_rs485_safety(baseline_x_kp);
            }
            return res;
        }

        // 2. Physical or simulated axis homing
        if self
            .hw
            .as_ref()
            .is_some_and(|hw| hw.toolhead.is_some())
        {
            let is_sim = self.is_all_mcus_simulated();
            let z_uses_virtual_probe = self
                .config
                .get_str("stepper_z", "endstop_pin")
                .map(|s| s.trim() == "probe:z_virtual_endstop")
                .unwrap_or(false);
            let pre_home_unmeshed_z = if !(home_all || req_z) {
                self.hw
                    .as_ref()
                    .and_then(|hw| hw.toolhead.as_ref())
                    .and_then(|th| {
                        th.bed_mesh
                            .active_profile
                            .as_ref()
                            .map(|_| th.get_engine_state().bm_last_pos[2])
                    })
            } else {
                None
            };

            for (flag, ch, sec_name, ax_idx) in [
                (home_all || req_x, 'x', "stepper_x", 0usize),
                (home_all || req_y, 'y', "stepper_y", 1usize),
                (home_all || req_z, 'z', "stepper_z", 2usize),
            ] {
                if !flag {
                    continue;
                }
                let (scfg_opt, has_es) = {
                    let hw = self.hw.as_ref().unwrap();
                    (
                        hw.stepper_configs.get(sec_name).cloned(),
                        hw.endstops.contains_key(&ch),
                    )
                };
                let Some(scfg) = scfg_opt else {
                    continue;
                };
                let axis_s = ch.to_string();

                if is_sim || !has_es {
                    let th = self.hw.as_mut().unwrap().toolhead.as_mut().unwrap();
                    let mut p = th.position();
                    p[ax_idx] = scfg.position_endstop;
                    th.set_position(p, &axis_s)
                        .map_err(|e| GCodeError::new(e.to_string()))?;
                    continue;
                }

                let arm_prtouch = ch == 'z' && z_uses_virtual_probe;
                let span = (scfg.position_max - scfg.position_min).abs() + 10.0;
                let dir_sign = if scfg.homing_positive_dir { 1.0 } else { -1.0 };

                // Drain any prior queued motion (e.g. `G1 Y10` before `G28 X` or `!PA9` enable)
                // so the closed-loop FOC servo is stationary before Pass 1 arms `endstop_home`.
                self.wait_moves()?;

                let target_p = {
                    let th = self.hw.as_mut().unwrap().toolhead.as_mut().unwrap();
                    let mut start_p = th.position();
                    start_p[ax_idx] = scfg.position_endstop - dir_sign * span;
                    th.set_position(start_p, &axis_s)
                        .map_err(|e| GCodeError::new(e.to_string()))?;
                    let mut tgt = start_p;
                    tgt[ax_idx] = scfg.position_endstop;
                    tgt
                };

                // Pass 1 homing move (with fail-closed PRTouch arming when homing Z via `probe:z_virtual_endstop`)
                let mut prt_guard = if arm_prtouch {
                    self.hw.as_mut().and_then(|h| h.prtouch.take())
                } else {
                    None
                };
                if let Some(ref mut prt) = prt_guard {
                    let prep = {
                        let mut backend = LivePrtouchBackend { host: self };
                        prt.probe_prepare(&mut backend)
                    };
                    if let Err(e) = prep {
                        if let Some(ref mut hw) = self.hw {
                            hw.prtouch = prt_guard;
                        }
                        self.clear_axis_homing_and_sync(&axis_s);
                        return Err(GCodeError::new(e));
                    }
                }

                let hres_res = {
                    let hw = self.hw.as_mut().unwrap();
                    let th = hw.toolhead.as_mut().unwrap();
                    let es = hw.endstops.get(&ch).unwrap();
                    es.home_move(
                        th,
                        target_p,
                        scfg.homing_speed.max(1.0),
                        0.000_015,
                        4,
                        0.0,
                    )
                };

                if let Some(mut prt) = prt_guard.take() {
                    {
                        let mut backend = LivePrtouchBackend { host: self };
                        prt.probe_finish(&mut backend);
                    }
                    if let Some(ref mut hw) = self.hw {
                        hw.prtouch = Some(prt);
                    }
                }

                let hres = match hres_res {
                    Ok(h) => h,
                    Err(e) => {
                        self.clear_axis_homing_and_sync(&axis_s);
                        return Err(GCodeError::new(e.to_string()));
                    }
                };
                if hres.forced_stop {
                    self.clear_axis_homing_and_sync("xyz");
                    return Err(GCodeError::new("Homing stopped by force_stop_homing"));
                }
                if !hres.triggered {
                    self.clear_axis_homing_and_sync(&axis_s);
                    return Err(GCodeError::new(format!(
                        "No trigger on {} after full movement",
                        ch
                    )));
                }
                {
                    let th = self.hw.as_mut().unwrap().toolhead.as_mut().unwrap();
                    let mut settled = th.position();
                    settled[ax_idx] = scfg.position_endstop;
                    if let Err(e) = th.set_position(settled, &axis_s) {
                        self.clear_axis_homing_and_sync(&axis_s);
                        return Err(GCodeError::new(e.to_string()));
                    }
                }

                // Pass 2 retract + physical settle (`self.wait_moves()?`) + fine re-tap
                // (`klippy/extras/homing.py:199-228`):
                // Drain the physical `homing_retract_dist` backoff move completely on the MCU so
                // X/Y closed-loop FOC tracking error relaxes to `0.000 rad` off the hard stop
                // BEFORE shifting kinematic start outward and arming Pass 2 `trsync` + `endstop_home`!
                if scfg.homing_retract_dist > 0.0 && scfg.second_homing_speed > 0.0 {
                    let ret_p = {
                        let th = self.hw.as_mut().unwrap().toolhead.as_mut().unwrap();
                        let mut rp = th.position();
                        rp[ax_idx] -= dir_sign * scfg.homing_retract_dist;
                        if let Err(e) = th.move_to(rp, scfg.homing_retract_speed.max(1.0)) {
                            self.clear_axis_homing_and_sync(&axis_s);
                            return Err(GCodeError::new(e.to_string()));
                        }
                        rp
                    };
                    if let Err(e) = self.wait_moves() {
                        self.clear_axis_homing_and_sync(&axis_s);
                        return Err(e);
                    }

                    let (second_start, second_tgt) = {
                        let th = self.hw.as_mut().unwrap().toolhead.as_mut().unwrap();
                        let mut s_start = ret_p;
                        s_start[ax_idx] = ret_p[ax_idx] - dir_sign * scfg.homing_retract_dist;
                        if let Err(e) = th.set_position(s_start, "") {
                            self.clear_axis_homing_and_sync(&axis_s);
                            return Err(GCodeError::new(e.to_string()));
                        }
                        let mut s_tgt = s_start;
                        s_tgt[ax_idx] = scfg.position_endstop;
                        (s_start, s_tgt)
                    };

                    let mut prt_guard2 = if arm_prtouch {
                        self.hw.as_mut().and_then(|h| h.prtouch.take())
                    } else {
                        None
                    };
                    if let Some(ref mut prt) = prt_guard2 {
                        let prep = {
                            let mut backend = LivePrtouchBackend { host: self };
                            prt.probe_prepare(&mut backend)
                        };
                        if let Err(e) = prep {
                            if let Some(ref mut hw) = self.hw {
                                hw.prtouch = prt_guard2;
                            }
                            self.clear_axis_homing_and_sync(&axis_s);
                            return Err(GCodeError::new(e));
                        }
                    }

                    let hres2_res = {
                        let hw = self.hw.as_mut().unwrap();
                        let th = hw.toolhead.as_mut().unwrap();
                        let es = hw.endstops.get(&ch).unwrap();
                        es.home_move(
                            th,
                            second_tgt,
                            scfg.second_homing_speed.max(0.5),
                            0.000_015,
                            4,
                            0.0,
                        )
                    };

                    if let Some(mut prt) = prt_guard2.take() {
                        {
                            let mut backend = LivePrtouchBackend { host: self };
                            prt.probe_finish(&mut backend);
                        }
                        if let Some(ref mut hw) = self.hw {
                            hw.prtouch = Some(prt);
                        }
                    }

                    let hres2 = match hres2_res {
                        Ok(h) => h,
                        Err(e) => {
                            self.clear_axis_homing_and_sync(&axis_s);
                            return Err(GCodeError::new(e.to_string()));
                        }
                    };
                    if hres2.forced_stop {
                        self.clear_axis_homing_and_sync("xyz");
                        return Err(GCodeError::new("Homing stopped by force_stop_homing"));
                    }
                    if !hres2.triggered {
                        self.clear_axis_homing_and_sync(&axis_s);
                        return Err(GCodeError::new(format!(
                            "No trigger on {} after full movement",
                            ch
                        )));
                    }
                    if (hres2.trigger_pos[ax_idx] - second_start[ax_idx]).abs() < 1e-6 {
                        self.clear_axis_homing_and_sync(&axis_s);
                        return Err(GCodeError::new(format!(
                            "Endstop {} still triggered after retract",
                            ch
                        )));
                    }
                    let th = self.hw.as_mut().unwrap().toolhead.as_mut().unwrap();
                    let mut final_p = th.position();
                    final_p[ax_idx] = scfg.position_endstop;
                    if let Err(e) = th.set_position(final_p, &axis_s) {
                        self.clear_axis_homing_and_sync(&axis_s);
                        return Err(GCodeError::new(e.to_string()));
                    }
                }
            }

            if let Some(uz) = pre_home_unmeshed_z {
                if let Some(ref mut hw) = self.hw {
                    if let Some(ref mut th) = hw.toolhead {
                        let mut st = th.get_engine_state();
                        st.bm_last_pos[2] = uz;
                        st.gm_last_pos[2] = uz;
                        th.set_engine_state(&st);
                    }
                }
            }

            let (pos, unmeshed_z, homed_flags, has_zt, zt_applied) = {
                let hw = self.hw.as_ref().unwrap();
                let th = hw.toolhead.as_ref().unwrap();
                let p = th.position();
                let uz = pre_home_unmeshed_z.unwrap_or(p[2]);
                (
                    p,
                    uz,
                    th.homed_axes,
                    hw.z_tilt.is_some(),
                    hw.z_tilt.as_ref().is_some_and(|zt| zt.applied),
                )
            };
            self.gcode_move.position = pos;
            self.gcode_move.gcode_position[0] =
                self.gcode_move.position[0] - self.gcode_move.homing_origin[0];
            self.gcode_move.gcode_position[1] =
                self.gcode_move.position[1] - self.gcode_move.homing_origin[1];
            self.gcode_move.gcode_position[2] = unmeshed_z - self.gcode_move.homing_origin[2];
            let mut h_str = String::new();
            if homed_flags[0] {
                h_str.push('x');
            }
            if homed_flags[1] {
                h_str.push('y');
            }
            if homed_flags[2] {
                h_str.push('z');
            }
            self.gcode_move.homed_axes = h_str;
            if (home_all || req_z) && homed_flags[2] {
                if let Some(ref mut hw) = self.hw {
                    hw.z_motors_lost_power = false;
                    hw.z_last_known_pos = Some(pos[2]);
                    if !has_zt || zt_applied {
                        hw.z_cold_boot_verified = true;
                    }
                }
            }
            return Ok(());
        }

        // Virtual baseline fallback (`kinematics: none`)
        let mut axes = String::new();
        if home_all {
            axes.push_str("xyz");
        } else {
            for (flag, ch) in [(req_x, 'x'), (req_y, 'y'), (req_z, 'z')] {
                if flag || self.gcode_move.homed_axes.contains(ch) {
                    axes.push(ch);
                }
            }
        }
        self.gcode_move.homed_axes = axes;
        Ok(())
    }

    fn eval_and_run_template(
        &mut self,
        template: &CompiledTemplate,
        gcmd: &GCodeCommand,
    ) -> Result<(), GCodeError> {
        let params_entries: Vec<(String, TemplateValue)> = gcmd
            .params
            .iter()
            .map(|(k, v)| (k.clone(), TemplateValue::Str(v.clone())))
            .collect();
        let params_val = TemplateValue::dict(params_entries);
        let now = monotonic_sec();
        let mut actions = HostActions::new();
        let rendered_res = {
            let resolver = HostPrinterResolver { host: self, now };
            let mut ctx = EvalContext::new_lazy(
                &resolver,
                params_val,
                gcmd.rawparams.clone(),
                &mut actions,
            );
            template.render(&mut ctx)
        };
        for line in &actions.outputs {
            self.emit_output(line);
        }
        if let Some(ref hook) = self.remote_method_hook {
            for (method, kwargs_json) in &actions.remote_calls {
                hook(method, kwargs_json);
            }
        }
        if let Some(estop_reason) = actions.estop_msg {
            self.trigger_emergency_stop(&estop_reason);
            return Ok(());
        }
        let script = rendered_res?;
        self.run_script(&script)
    }

    fn format_m105_report(&self) -> String {
        if let Some(ref hw) = self.hw {
            if !hw.heater_mgr.heaters.is_empty() {
                return hw.heater_mgr.format_m105();
            }
        }
        let ext = self
            .heaters
            .get("extruder")
            .map(|h| (h.temperature, h.target))
            .unwrap_or((25.0, 0.0));
        if let Some(bed) = self.heaters.get("heater_bed") {
            format!(
                "B:{:.1} /{:.1} T:{:.1} /{:.1}",
                bed.temperature, bed.target, ext.0, ext.1
            )
        } else {
            format!("T:{:.1} /{:.1}", ext.0, ext.1)
        }
    }

    fn poll_blocking_wait_preemption(&mut self) -> Result<bool, GCodeError> {
        if self.telemetry_bridge.is_estop_requested() && self.state != PrinterState::Shutdown {
            let reason = self.telemetry_bridge.state_snapshot().1;
            self.trigger_emergency_stop(&reason);
        }
        if let Some(shut_msg) = self.check_and_propagate_mcu_shutdown() {
            return Err(GCodeError::new(shut_msg));
        }
        if self.state == PrinterState::Shutdown {
            return Err(GCodeError::new("Printer is shutdown"));
        }
        if self.restart_requested().is_some() {
            return Ok(true);
        }
        if self
            .telemetry_bridge
            .cancel_wait_requested
            .swap(false, Ordering::AcqRel)
        {
            return Err(GCodeError::new("Wait cancelled"));
        }
        let now = monotonic_sec();
        if now >= self.last_wait_hw_tick_mono + 0.100 {
            self.last_wait_hw_tick_mono = now;
            let mut thermal_fault: Option<String> = None;
            if let Some(ref mut hw) = self.hw {
                let raw_now = k2chelper::get_monotonic();
                let pt = hw
                    .registry
                    .primary_mcu()
                    .map(|m| m.estimated_print_time(raw_now) + 0.100)
                    .unwrap_or(raw_now);
                for hf in &hw.heater_fans {
                    let _ = hf.update(pt);
                }
                for hs in hw.heater_mgr.host_sensors.values() {
                    let _ = hs.sample();
                }
                if !hw.registry.iter().all(|(_, m)| m.is_fileoutput()) {
                    if let Err(err) = hw.heater_mgr.check_all_verify_heaters(now) {
                        thermal_fault = Some(err.to_string());
                    }
                }
                if let Some(ref mut th) = hw.toolhead {
                    // Keep secondary MCU clock_adj (e.g. nozzle_mcu) locked at ~1 Hz across
                    // blocking M109/M190/TEMPERATURE_WAIT/PID_CALIBRATE/M400 waits.
                    th.maybe_calibrate_clocks();
                    let part_fan = hw.fans.get("fan").map(|f| f.speed()).unwrap_or(0.0);
                    if let Some(ext_h) = hw.heater_mgr.heaters.get("extruder") {
                        let ff_cfg = ext_h.flow_feedforward_config();
                        let est_now = th.primary_mcu.estimated_print_time(raw_now);
                        let (cur_q, pred_q) =
                            th.sample_volumetric_flow(est_now, ff_cfg.lead_time_s, ff_cfg.window_s);
                        ext_h.set_thermal_load_telemetry(cur_q, pred_q, part_fan);
                    }
                }
            }
            if let Some(reason) = thermal_fault {
                self.trigger_emergency_stop(&reason);
                return Err(GCodeError::new(reason));
            }
        }
        self.refresh_telemetry_snapshot(now, false);
        Ok(false)
    }

    fn exec_set_heater_temp(
        &mut self,
        heater_name: &str,
        target: f64,
        wait: bool,
    ) -> Result<(), GCodeError> {
        let mut wait_heater: Option<Arc<Heater>> = None;
        let mut handled_hw = false;
        let mut is_chamber = false;
        if let Some(ref mut hw) = self.hw {
            let key = if hw.heater_mgr.heaters.contains_key(heater_name) {
                heater_name.to_string()
            } else {
                format!("heater_generic {}", heater_name)
            };
            if let Some(heater) = hw.heater_mgr.heaters.get(&key).cloned() {
                is_chamber = key == "heater_generic chamber_heater";
                heater
                    .set_temp(target)
                    .map_err(|e| GCodeError::new(e.to_string()))?;
                let sim = heater.pwm.as_ref().is_some_and(|p| p.mcu.is_fileoutput());
                if sim {
                    let _ = heater.handle_temperature_sample(monotonic_sec(), target.max(25.0));
                } else if wait && target > 0.0 {
                    wait_heater = Some(heater);
                }
                handled_hw = true;
            }
        }
        if is_chamber {
            if let Some(mut suite) = self.suite.take() {
                {
                    let mut adapter = LiveHostAdapterMut(self);
                    suite.on_external_chamber_target(&mut adapter, target);
                }
                self.suite = Some(suite);
            }
        }
        if let Some(heater) = wait_heater {
            // Flush any buffered lookahead moves and transition ToolHead into NeedPrime so
            // `print_time` is never left frozen at a pre-wait timestamp after M109/M190.
            self.wait_moves()?;
            self.refresh_telemetry_snapshot(monotonic_sec(), true);
            let deadline = monotonic_sec() + 600.0;
            let mut preempted = false;
            while heater.is_busy() && monotonic_sec() < deadline {
                if self.poll_blocking_wait_preemption()? {
                    preempted = true;
                    break;
                }
                std::thread::sleep(Duration::from_millis(50));
            }
            if !preempted && heater.is_busy() {
                return Err(GCodeError::new(format!(
                    "Timed out waiting for heater '{}' to reach {:.1}C",
                    heater_name, target
                )));
            }
        }
        if !handled_hw {
            let key = if self.heaters.contains_key(heater_name) {
                heater_name.to_string()
            } else {
                format!("heater_generic {}", heater_name)
            };
            if self.hw.is_some()
                && !self.is_all_mcus_simulated()
                && !self.heaters.contains_key(&key)
            {
                return Err(GCodeError::new(format!("Unknown heater '{}'", heater_name)));
            }
            is_chamber = key == "heater_generic chamber_heater";
            let entry = self.heaters.entry(key).or_insert(VirtualHeater {
                temperature: 25.0,
                target: 0.0,
                power: 0.0,
            });
            entry.target = target;
            entry.temperature = target.max(25.0);
            if is_chamber {
                if let Some(mut suite) = self.suite.take() {
                    {
                        let mut adapter = LiveHostAdapterMut(self);
                        suite.on_external_chamber_target(&mut adapter, target);
                    }
                    self.suite = Some(suite);
                }
            }
        }
        Ok(())
    }

    fn exec_turn_off_heaters(&mut self) {
        if let Some(ref mut hw) = self.hw {
            hw.heater_mgr.turn_off_all_heaters();
        }
        for h in self.heaters.values_mut() {
            h.target = 0.0;
            h.power = 0.0;
        }
        if let Some(mut suite) = self.suite.take() {
            {
                let mut adapter = LiveHostAdapterMut(self);
                suite.on_external_chamber_target(&mut adapter, 0.0);
            }
            self.suite = Some(suite);
        }
    }

    fn exec_temperature_wait(&mut self, gcmd: &GCodeCommand) -> Result<(), GCodeError> {
        let sensor_name = gcmd.get_str("SENSOR")?;
        let min_opt = if gcmd.get_opt_str("MINIMUM").is_some() {
            Some(gcmd.get_f64("MINIMUM")?)
        } else {
            None
        };
        let max_opt = if gcmd.get_opt_str("MAXIMUM").is_some() {
            Some(gcmd.get_f64("MAXIMUM")?)
        } else {
            None
        };
        if self.is_all_mcus_simulated() || (min_opt.is_none() && max_opt.is_none()) {
            return Ok(());
        }
        // Flush lookahead and re-enter NeedPrime before blocking on TEMPERATURE_WAIT so
        // post-wait moves re-prime `print_time` from the live MCU clock instead of stalling in the past.
        self.wait_moves()?;
        self.refresh_telemetry_snapshot(monotonic_sec(), true);
        let deadline = monotonic_sec() + 600.0;
        while monotonic_sec() < deadline {
            if self.poll_blocking_wait_preemption()? {
                return Ok(());
            }
            let cur = self
                .read_any_sensor_temp(&sensor_name)
                .ok_or_else(|| GCodeError::new(format!("Unknown sensor '{}'", sensor_name)))?;
            let min_ok = min_opt.map(|m| cur >= m).unwrap_or(true);
            let max_ok = max_opt.map(|m| cur <= m).unwrap_or(true);
            if min_ok && max_ok {
                return Ok(());
            }
            std::thread::sleep(Duration::from_millis(50));
        }
        Err(GCodeError::new(format!(
            "TEMPERATURE_WAIT timed out on '{}'",
            sensor_name
        )))
    }

    fn read_any_sensor_temp(&self, name: &str) -> Option<f64> {
        if let Some(ref hw) = self.hw {
            if let Some(h) = hw
                .heater_mgr
                .heaters
                .get(name)
                .or_else(|| hw.heater_mgr.heaters.get(&format!("heater_generic {}", name)))
            {
                return Some(h.get_temp().0);
            }
            if let Some(s) = hw.heater_mgr.passive_sensors.get(name).or_else(|| {
                hw.heater_mgr
                    .passive_sensors
                    .get(&format!("temperature_sensor {}", name))
            }) {
                return Some(s.temperature());
            }
            if let Some(hs) = hw.heater_mgr.host_sensors.get(name).or_else(|| {
                hw.heater_mgr
                    .host_sensors
                    .get(&format!("temperature_sensor {}", name))
            }) {
                return Some(hs.temperature());
            }
        }
        if let Some(temp) = self
            .cached_suite_statuses
            .get(name)
            .or_else(|| self.cached_suite_statuses.get(&format!("temperature_sensor {}", name)))
            .and_then(|v| v.get("temperature"))
            .and_then(JsonValue::as_f64)
        {
            return Some(temp);
        }
        self.heaters.get(name).map(|h| h.temperature)
    }

    fn calibrate_heater_pid(
        &mut self,
        heater_name: &str,
        target: f64,
    ) -> Result<(f64, f64, f64), GCodeError> {
        let Some(ref mut hw) = self.hw else {
            return Ok((15.0, 1.0, 50.0));
        };
        let key = if hw.heater_mgr.heaters.contains_key(heater_name) {
            heater_name.to_string()
        } else {
            format!("heater_generic {}", heater_name)
        };
        let heater = hw
            .heater_mgr
            .heaters
            .get(&key)
            .cloned()
            .ok_or_else(|| GCodeError::new(format!("Unknown heater '{}'", heater_name)))?;

        if heater.pwm.as_ref().is_some_and(|p| p.mcu.is_fileoutput()) {
            return Ok((14.296, 1.271, 40.206));
        }

        let autotune = ControlAutoTune::new(heater.max_power, target);
        let prev_ctrl = heater.set_control(HeaterControl::AutoTune(autotune));
        if let Err(e) = heater.set_temp(target) {
            let _ = heater.set_control(prev_ctrl);
            return Err(GCodeError::new(e.to_string()));
        }

        self.refresh_telemetry_snapshot(monotonic_sec(), true);
        let deadline = monotonic_sec() + 900.0;
        while heater.is_busy() && monotonic_sec() < deadline {
            match self.poll_blocking_wait_preemption() {
                Ok(true) => {
                    let _ = heater.set_temp(0.0);
                    let _ = heater.set_control(prev_ctrl);
                    return Err(GCodeError::new("PID_CALIBRATE cancelled"));
                }
                Err(e) => {
                    let _ = heater.set_temp(0.0);
                    let _ = heater.set_control(prev_ctrl);
                    return Err(e);
                }
                Ok(false) => {}
            }
            if self.state == PrinterState::Shutdown {
                let _ = heater.set_temp(0.0);
                let _ = heater.set_control(prev_ctrl);
                return Err(GCodeError::new("PID_CALIBRATE aborted due to shutdown"));
            }
            std::thread::sleep(Duration::from_millis(50));
        }
        let timed_out = heater.is_busy();
        let _ = heater.set_temp(0.0);
        let finished_ctrl = heater.set_control(prev_ctrl);
        if timed_out {
            return Err(GCodeError::new(format!(
                "PID_CALIBRATE timed out on '{}'",
                heater_name
            )));
        }
        match finished_ctrl {
            HeaterControl::AutoTune(at) => at
                .calc_final_pid()
                .map_err(|e| GCodeError::new(e.to_string())),
            _ => Err(GCodeError::new("PID_CALIBRATE control state lost")),
        }
    }

    fn exec_pid_calibrate(&mut self, gcmd: &GCodeCommand) -> Result<(), GCodeError> {
        let heater_name = gcmd.get_str("HEATER")?.to_string();
        let target = gcmd.get_f64("TARGET")?;
        let (kp, ki, kd) = self.calibrate_heater_pid(&heater_name, target)?;
        let sec = if self.config.has_section(&heater_name) {
            heater_name.clone()
        } else {
            format!("heater_generic {}", heater_name)
        };
        let high_thresh = self.config.get_f64(&sec, "high_temp_value").ok();
        let high_cfg = self.config.has_option(&sec, "pid_kp_high_temp");
        let save_high =
            ControlAutoTune::should_save_as_high_temp(&sec, target, high_thresh, high_cfg);
        if save_high {
            self.config
                .set_save_config(&sec, "pid_Kp_high_temp", format!("{:.3}", kp));
            self.config
                .set_save_config(&sec, "pid_Ki_high_temp", format!("{:.3}", ki));
            self.config
                .set_save_config(&sec, "pid_Kd_high_temp", format!("{:.3}", kd));
        } else {
            self.config.set_save_config(&sec, "control", "pid");
            self.config
                .set_save_config(&sec, "pid_kp", format!("{:.3}", kp));
            self.config
                .set_save_config(&sec, "pid_ki", format!("{:.3}", ki));
            self.config
                .set_save_config(&sec, "pid_kd", format!("{:.3}", kd));
        }
        self.respond_info(&format!(
            "PID parameters: pid_Kp={:.3} pid_Ki={:.3} pid_Kd={:.3}\n\
             The SAVE_CONFIG command will update the printer config file\n\
             with these parameters and restart the printer.",
            kp, ki, kd
        ));
        let _ = PID_PARAM_BASE;
        Ok(())
    }

    fn exec_set_fan_speed(&mut self, fan_name: &str, speed: f64) -> Result<(), GCodeError> {
        let clamped = speed.clamp(0.0, 1.0);
        if let Some(ref mut hw) = self.hw {
            let key = if hw.fans.contains_key(fan_name) {
                fan_name.to_string()
            } else {
                format!("fan_generic {}", fan_name)
            };
            if let Some(fan) = hw.fans.get(&key).cloned() {
                let pt = if let Some(ref th) = hw.toolhead {
                    th.nonblocking_fan_print_time()
                } else {
                    hw.registry
                        .primary_mcu()
                        .map(|m| m.estimated_print_time(k2chelper::get_monotonic()) + 0.1)
                        .unwrap_or(0.1)
                };
                fan.set_speed_or_rpm(pt, clamped)
                    .map_err(GCodeError::new)?;
                return Ok(());
            } else if !self.is_all_mcus_simulated()
                && !self.fans.contains_key(fan_name)
                && !self.fans.contains_key(&key)
            {
                return Err(GCodeError::new(format!("Unknown fan '{}'", fan_name)));
            }
        }
        let key = if self.fans.contains_key(fan_name) {
            fan_name.to_string()
        } else {
            format!("fan_generic {}", fan_name)
        };
        self.fans.insert(key, clamped);
        Ok(())
    }

    fn exec_set_fan_rpm(&mut self, fan_name: &str, target_rpm: f64) -> Result<(), GCodeError> {
        let Some(ref hw) = self.hw else {
            return Err(GCodeError::new(
                "SET_FAN_RPM requires configured fan hardware with tachometer_pin",
            ));
        };
        let norm = fan_name.trim().to_ascii_lowercase();
        let heater_key = if norm.starts_with("heater_fan ") {
            norm.clone()
        } else {
            format!("heater_fan {norm}")
        };
        if hw.heater_fans.iter().any(|hf| hf.fan.name == heater_key) {
            return Err(GCodeError::new(format!(
                "Fan '{heater_key}' is thermally controlled by its heater and cannot be manually overridden with SET_FAN_RPM"
            )));
        }
        let fan = hw
            .fans
            .get(&norm)
            .or_else(|| {
                if norm == "part" || norm == "part_fan" {
                    hw.fans.get("fan")
                } else {
                    None
                }
            })
            .or_else(|| hw.fans.get(&format!("fan_generic {norm}")))
            .cloned()
            .ok_or_else(|| GCodeError::new(format!("Unknown fan '{fan_name}'")))?;
        let pt = if let Some(ref th) = hw.toolhead {
            th.nonblocking_fan_print_time()
        } else {
            hw.registry
                .primary_mcu()
                .map(|m| m.estimated_print_time(k2chelper::get_monotonic()) + 0.1)
                .unwrap_or(0.1)
        };
        let engaged = fan
            .set_target_rpm(pt, target_rpm)
            .map_err(GCodeError::new)?;
        match engaged {
            Some(rpm) => self.respond_info(&format!(
                "Closed-loop fan '{}' targeting {:.0} RPM (current={:.0} RPM, duty={:.0}%)",
                fan.name,
                rpm,
                fan.rpm().unwrap_or(0.0),
                fan.speed() * 100.0
            )),
            None => self.respond_info(&format!(
                "Closed-loop fan '{}' disabled (speed=0%)",
                fan.name
            )),
        }
        Ok(())
    }

    fn exec_set_fan_rpm_mode(
        &mut self,
        fan_name: &str,
        enable: bool,
        max_rpm: Option<f64>,
    ) -> Result<(), GCodeError> {
        let Some(ref hw) = self.hw else {
            return Err(GCodeError::new(
                "SET_FAN_RPM_MODE requires configured fan hardware with tachometer_pin",
            ));
        };
        let norm = fan_name.trim().to_ascii_lowercase();
        let heater_key = if norm.starts_with("heater_fan ") {
            norm.clone()
        } else {
            format!("heater_fan {norm}")
        };
        if hw.heater_fans.iter().any(|hf| hf.fan.name == heater_key) {
            return Err(GCodeError::new(format!(
                "Fan '{heater_key}' is thermally controlled and cannot use SET_FAN_RPM_MODE"
            )));
        }
        let fan = hw
            .fans
            .get(&norm)
            .or_else(|| {
                if norm == "part" || norm == "part_fan" {
                    hw.fans.get("fan")
                } else {
                    None
                }
            })
            .or_else(|| hw.fans.get(&format!("fan_generic {norm}")))
            .cloned()
            .ok_or_else(|| GCodeError::new(format!("Unknown fan '{fan_name}'")))?;
        let eff_max = fan.set_rpm_mode(enable, max_rpm).map_err(GCodeError::new)?;
        self.respond_info(&format!(
            "Fan '{}' M106 RPM mode {} (max_rpm={:.0})",
            fan.name,
            if enable { "ENABLED" } else { "DISABLED" },
            eff_max
        ));
        Ok(())
    }

    fn maybe_check_cold_boot_thermal_sanity(&mut self) {
        if self.cold_boot_thermal_checked || self.state != PrinterState::Ready {
            return;
        }
        let Some(ref hw) = self.hw else {
            return;
        };
        let mut readings: Vec<(String, f64, f64)> = Vec::new();
        for (name, h) in &hw.heater_mgr.heaters {
            let (temp, target) = h.get_temp();
            if temp.is_finite() && temp > -20.0 && temp != 0.0 {
                readings.push((name.clone(), temp, target));
            }
        }
        if readings.len() < 2 {
            return;
        }
        self.cold_boot_thermal_checked = true;
        let refs: Vec<(&str, f64, f64)> = readings
            .iter()
            .map(|(n, t, tgt)| (n.as_str(), *t, *tgt))
            .collect();
        if let Some(warn) = check_cold_boot_thermal_sanity(&refs) {
            self.emit_output(&warn);
            self.thermal_sanity_warning = Some(warn);
        }
    }

    fn exec_set_pin(&mut self, pin_name: &str, value: f64) -> Result<(), GCodeError> {
        let key = if pin_name.starts_with("output_pin ") {
            pin_name.to_string()
        } else {
            format!("output_pin {}", pin_name)
        };
        if let Some(ref mut hw) = self.hw {
            if let Some(pin) = hw.output_pins.get(&key) {
                let pt = if let Some(ref th) = hw.toolhead {
                    th.nonblocking_fan_print_time()
                } else {
                    hw.registry
                        .primary_mcu()
                        .map(|m| m.estimated_print_time(k2chelper::get_monotonic()) + 0.1)
                        .unwrap_or(0.1)
                };
                pin.set_value(pt, value)
                    .map_err(|e| GCodeError::new(e.to_string()))?;
                return Ok(());
            } else if !self.is_all_mcus_simulated() && !self.pins.contains_key(&key) {
                return Err(GCodeError::new(format!("Unknown output_pin '{}'", pin_name)));
            }
        }
        self.pins.insert(key, value);
        Ok(())
    }

    // ---- Extended Hardware, Leveling, K2Drivers & K2CfsHarkSuite Commands --

    fn register_hardware_and_k2_commands(&mut self) {
        // Motion / kinematics / sensor commands
        self.register_command(
            "QUERY_ENDSTOPS",
            "Report on the status of each endstop",
            |host, _| {
                let Some(ref mut hw) = host.hw else {
                    host.respond_info("x:open y:open z:open");
                    return Ok(());
                };
                let mut parts = Vec::new();
                for ch in ['x', 'y', 'z'] {
                    if let Some(es) = hw.endstops.get(&ch) {
                        let trig = es
                            .query_state()
                            .map_err(|e| GCodeError::new(e.to_string()))?;
                        hw.last_endstop_query.insert(ch.to_string(), trig);
                        parts.push(format!(
                            "{}:{}",
                            ch,
                            if trig { "TRIGGERED" } else { "open" }
                        ));
                    }
                }
                host.respond_info(&parts.join(" "));
                Ok(())
            },
        );

        self.register_command(
            "QUERY_ADC",
            "Report the last value of an analog pin",
            |host, gcmd| {
                let Some(ref hw) = host.hw else {
                    host.respond_info("Available ADC objects: none");
                    return Ok(());
                };
                let Some(name) = gcmd.get_opt_str("NAME") else {
                    let names: Vec<String> =
                        hw.adc_channels.keys().map(|k| format!("\"{k}\"")).collect();
                    host.respond_info(&format!("Available ADC objects: {}", names.join(", ")));
                    return Ok(());
                };
                let Some(adc) = hw.adc_channels.get(name) else {
                    let names: Vec<String> =
                        hw.adc_channels.keys().map(|k| format!("\"{k}\"")).collect();
                    host.respond_info(&format!(
                        "ADC object \"{name}\" not found. Available ADC objects: {}",
                        names.join(", ")
                    ));
                    return Ok(());
                };
                let (value, timestamp) = adc.last_value();
                let mut msg = format!(
                    "ADC object \"{name}\" has value {value:.6} (timestamp {timestamp:.3})"
                );
                let pullup = gcmd.get_f64_or("PULLUP", 0.0)?;
                if pullup > 0.0 {
                    let v = value.clamp(0.00001, 0.99999);
                    let r = pullup * v / (1.0 - v);
                    msg.push_str(&format!("\n resistance {r:.3} (with {pullup:.0} pullup)"));
                }
                host.respond_info(&msg);
                Ok(())
            },
        );

        self.register_command(
            "SET_PRESSURE_ADVANCE",
            "Set pressure advance parameters",
            |host, gcmd| {
                let Some(ref mut hw) = host.hw else {
                    return Ok(());
                };
                let Some(ref mut th) = hw.toolhead else {
                    return Ok(());
                };
                let (
                    cur_pa,
                    cur_st,
                    cur_exp,
                    cur_vc,
                    cur_sync,
                    cur_fast_st,
                    cur_slow_st,
                    cur_slow_w,
                    cur_ve_lead,
                    cur_time_offset,
                ) = th
                    .extruder_cfg
                    .as_ref()
                    .map(|ec| {
                        (
                            ec.pressure_advance,
                            ec.pressure_advance_smooth_time,
                            ec.pa_exponent,
                            ec.pa_ref_velocity,
                            ec.pa_shaper_sync,
                            ec.pa_fast_smooth_time,
                            ec.pa_slow_smooth_time,
                            ec.pa_slow_weight,
                            ec.pa_ve_lead,
                            ec.time_offset,
                        )
                    })
                    .unwrap_or((0.0, 0.04, 1.0, 2.0, true, 0.0, 0.095, 0.0, 0.0, 0.0));
                let pa = gcmd.get_f64_or("ADVANCE", cur_pa)?;
                let st = gcmd.get_f64_or("SMOOTH_TIME", cur_st)?;
                let has_nl_arg = gcmd.get_opt_str("EXPONENT").is_some()
                    || gcmd.get_opt_str("REF_VELOCITY").is_some();
                let has_ve_arg = gcmd.get_opt_str("SHAPER_SYNC").is_some()
                    || gcmd.get_opt_str("FAST_SMOOTH_TIME").is_some()
                    || gcmd.get_opt_str("SLOW_SMOOTH_TIME").is_some()
                    || gcmd.get_opt_str("SLOW_WEIGHT").is_some()
                    || gcmd.get_opt_str("VE_LEAD").is_some();
                let has_to_arg = gcmd.get_opt_str("TIME_OFFSET").is_some();
                let exp = gcmd.get_f64_or("EXPONENT", cur_exp)?;
                let vc = gcmd.get_f64_or("REF_VELOCITY", cur_vc)?;
                let shaper_sync = if gcmd.get_opt_str("SHAPER_SYNC").is_some() {
                    gcmd.get_int("SHAPER_SYNC")? != 0
                } else {
                    cur_sync
                };
                let fast_st = gcmd.get_f64_or("FAST_SMOOTH_TIME", cur_fast_st)?;
                let slow_st = gcmd.get_f64_or("SLOW_SMOOTH_TIME", cur_slow_st)?;
                let slow_w = gcmd.get_f64_or("SLOW_WEIGHT", cur_slow_w)?;
                let ve_lead = gcmd.get_f64_or("VE_LEAD", cur_ve_lead)?;
                let time_offset = gcmd.get_f64_or("TIME_OFFSET", cur_time_offset)?;
                if has_nl_arg {
                    if !(0.25..=1.0).contains(&exp) {
                        return Err(GCodeError::new(
                            "EXPONENT must be within 0.25..=1.0",
                        ));
                    }
                    if vc <= 0.0 {
                        return Err(GCodeError::new("REF_VELOCITY must be > 0"));
                    }
                }
                if has_ve_arg {
                    if !(0.0..=0.200).contains(&fast_st) {
                        return Err(GCodeError::new(
                            "FAST_SMOOTH_TIME must be within 0.0..=0.200",
                        ));
                    }
                    if !(0.0..=0.240).contains(&slow_st) {
                        return Err(GCodeError::new(
                            "SLOW_SMOOTH_TIME must be within 0.0..=0.240",
                        ));
                    }
                    if !(0.0..=0.50).contains(&slow_w) {
                        return Err(GCodeError::new(
                            "SLOW_WEIGHT must be within 0.0..=0.50",
                        ));
                    }
                    if !(-0.040..=0.040).contains(&ve_lead) {
                        return Err(GCodeError::new(
                            "VE_LEAD must be within -0.040..=0.040",
                        ));
                    }
                }
                if has_to_arg && !(-0.025..=0.025).contains(&time_offset) {
                    return Err(GCodeError::new(
                        "TIME_OFFSET must be within -0.025..=0.025",
                    ));
                }
                if has_nl_arg || (exp - 1.0).abs() > 1.0e-6 {
                    th.set_pressure_advance_nl(pa, st, exp, vc)
                        .map_err(|e| GCodeError::new(e.to_string()))?;
                } else {
                    th.set_pressure_advance(pa, st)
                        .map_err(|e| GCodeError::new(e.to_string()))?;
                }
                if has_ve_arg {
                    th.set_pressure_advance_viscoelastic(
                        shaper_sync,
                        fast_st,
                        slow_st,
                        slow_w,
                        ve_lead,
                    )
                    .map_err(|e| GCodeError::new(e.to_string()))?;
                }
                if has_to_arg {
                    th.set_extruder_time_offset(time_offset)
                        .map_err(|e| GCodeError::new(e.to_string()))?;
                }
                let mut msg = format!(
                    "pressure_advance: {:.6}\npressure_advance_smooth_time: {:.6}",
                    pa, st
                );
                if has_nl_arg || (exp - 1.0).abs() > 1.0e-6 {
                    msg.push_str(&format!(
                        "\npressure_advance_exponent: {:.4}\npressure_advance_ref_velocity: {:.4}",
                        exp, vc
                    ));
                }
                if has_ve_arg || slow_w > 1.0e-6 || ve_lead.abs() > 1.0e-6 {
                    msg.push_str(&format!(
                        "\npa_shaper_sync: {}\npa_fast_smooth_time: {:.4}\npa_slow_smooth_time: {:.4}\npa_slow_weight: {:.4}\npa_ve_lead: {:+.4}",
                        if shaper_sync { 1 } else { 0 },
                        fast_st,
                        slow_st,
                        slow_w,
                        ve_lead
                    ));
                }
                if has_to_arg || time_offset.abs() > 1.0e-6 {
                    msg.push_str(&format!("\ntime_offset: {:+.4}", time_offset));
                }
                host.respond_info(&msg);
                Ok(())
            },
        );

        self.register_command(
            "SET_INPUT_SHAPER",
            "Set cartesian parameters for input shaper",
            |host, gcmd| {
                let Some(ref mut hw) = host.hw else {
                    return Ok(());
                };
                let Some(ref mut th) = hw.toolhead else {
                    return Ok(());
                };
                let mut cfg = th.input_shaper.clone();
                if let Some(st) = gcmd.get_opt_str("SHAPER_TYPE") {
                    let parsed = ShaperType::parse(st).map_err(|e| GCodeError::new(e.to_string()))?;
                    cfg.x.shaper_type = parsed;
                    cfg.y.shaper_type = parsed;
                }
                if let Some(stx) = gcmd.get_opt_str("SHAPER_TYPE_X") {
                    cfg.x.shaper_type =
                        ShaperType::parse(stx).map_err(|e| GCodeError::new(e.to_string()))?;
                }
                if let Some(sty) = gcmd.get_opt_str("SHAPER_TYPE_Y") {
                    cfg.y.shaper_type =
                        ShaperType::parse(sty).map_err(|e| GCodeError::new(e.to_string()))?;
                }
                cfg.x.freq = gcmd.get_f64_or("SHAPER_FREQ_X", cfg.x.freq)?;
                cfg.y.freq = gcmd.get_f64_or("SHAPER_FREQ_Y", cfg.y.freq)?;
                cfg.x.damping_ratio = gcmd.get_f64_or("DAMPING_RATIO_X", cfg.x.damping_ratio)?;
                cfg.y.damping_ratio = gcmd.get_f64_or("DAMPING_RATIO_Y", cfg.y.damping_ratio)?;
                th.set_input_shaper(cfg.clone())
                    .map_err(|e| GCodeError::new(e.to_string()))?;
                host.respond_info(&format!(
                    "shaper_type_x:{} shaper_freq_x:{:.3} damping_ratio_x:{:.6}\n\
                     shaper_type_y:{} shaper_freq_y:{:.3} damping_ratio_y:{:.6}",
                    cfg.x.shaper_type.as_str(),
                    cfg.x.freq,
                    cfg.x.damping_ratio,
                    cfg.y.shaper_type.as_str(),
                    cfg.y.freq,
                    cfg.y.damping_ratio
                ));
                Ok(())
            },
        );

        self.register_command(
            "SET_RETRACTION",
            "Set firmware retraction parameters",
            |host, gcmd| {
                let Some(ref mut hw) = host.hw else {
                    return Ok(());
                };
                let Some(ref mut th) = hw.toolhead else {
                    return Ok(());
                };
                let rl = gcmd
                    .get_opt_str("RETRACT_LENGTH")
                    .map(|_| gcmd.get_f64("RETRACT_LENGTH"))
                    .transpose()?;
                let rs = gcmd
                    .get_opt_str("RETRACT_SPEED")
                    .map(|_| gcmd.get_f64("RETRACT_SPEED"))
                    .transpose()?;
                let uel = gcmd
                    .get_opt_str("UNRETRACT_EXTRA_LENGTH")
                    .map(|_| gcmd.get_f64("UNRETRACT_EXTRA_LENGTH"))
                    .transpose()?;
                let us = gcmd
                    .get_opt_str("UNRETRACT_SPEED")
                    .map(|_| gcmd.get_f64("UNRETRACT_SPEED"))
                    .transpose()?;
                th.firmware_retraction.set_params(rl, rs, uel, us);
                Ok(())
            },
        );

        self.register_command(
            "GET_RETRACTION",
            "Report firmware retraction parameters",
            |host, _| {
                if let Some(ref hw) = host.hw {
                    if let Some(ref th) = hw.toolhead {
                        let fr = th.firmware_retraction;
                        host.respond_info(&format!(
                            "RETRACT_LENGTH={:.5} RETRACT_SPEED={:.5} UNRETRACT_EXTRA_LENGTH={:.5} UNRETRACT_SPEED={:.5}",
                            fr.retract_length, fr.retract_speed, fr.unretract_extra_length, fr.unretract_speed
                        ));
                    }
                }
                Ok(())
            },
        );

        self.register_command(
            "SET_KINEMATIC_POSITION",
            "Force a low-level kinematic position",
            |host, gcmd| {
                let mut pos = host.live_toolhead_position();
                if gcmd.get_opt_str("X").is_some() {
                    pos[0] = gcmd.get_f64("X")?;
                }
                if gcmd.get_opt_str("Y").is_some() {
                    pos[1] = gcmd.get_f64("Y")?;
                }
                if gcmd.get_opt_str("Z").is_some() {
                    pos[2] = gcmd.get_f64("Z")?;
                }
                let set_homed = gcmd.get_str_or("SET_HOMED", "xyz").to_ascii_lowercase();
                let clear = gcmd
                    .get_opt_str("CLEAR_HOMED")
                    .or_else(|| gcmd.get_opt_str("CLEAR"))
                    .unwrap_or("")
                    .to_ascii_lowercase();
                if let Some(ref mut hw) = host.hw {
                    if let Some(ref mut th) = hw.toolhead {
                        th.set_position(pos, &set_homed)
                            .map_err(|e| GCodeError::new(e.to_string()))?;
                        if !clear.is_empty() {
                            th.clear_homing_state(&clear);
                        }
                        let mut h_str = String::new();
                        if th.homed_axes[0] {
                            h_str.push('x');
                        }
                        if th.homed_axes[1] {
                            h_str.push('y');
                        }
                        if th.homed_axes[2] {
                            h_str.push('z');
                        }
                        host.gcode_move.homed_axes = h_str;
                    }
                } else {
                    let mut h_str = String::new();
                    for ax in ['x', 'y', 'z'] {
                        if (host.gcode_move.homed_axes.contains(ax) || set_homed.contains(ax))
                            && !clear.contains(ax)
                        {
                            h_str.push(ax);
                        }
                    }
                    host.gcode_move.homed_axes = h_str;
                }
                host.gcode_move.position = pos;
                for i in 0..3 {
                    host.gcode_move.gcode_position[i] = pos[i] - host.gcode_move.homing_origin[i];
                }
                Ok(())
            },
        );

        self.register_command(
            "FORCE_MOVE",
            "Manually move a stepper; invalidates kinematics",
            |host, gcmd| {
                let stepper = gcmd.get_str("STEPPER")?.to_string();
                let dist = gcmd.get_f64("DISTANCE")?;
                let vel = gcmd.get_f64("VELOCITY")?;
                let accel = gcmd.get_f64_or("ACCEL", 0.0)?;
                if let Some(ref mut hw) = host.hw {
                    if stepper.contains('z') {
                        hw.z_cold_boot_verified = false;
                        hw.z_at_bottom_switch_plane = false;
                        hw.z_last_known_pos = None;
                        if let Some(ref mut zt) = hw.z_tilt {
                            zt.applied = false;
                        }
                    }
                    if let Some(ref mut th) = hw.toolhead {
                        th.force_manual_move(&stepper, dist, vel, accel)
                            .map_err(|e| GCodeError::new(e.to_string()))?;
                    }
                }
                Ok(())
            },
        );

        self.register_command(
            "SET_STEPPER_ENABLE",
            "Enable/disable individual stepper by name",
            |host, gcmd| {
                let stepper = gcmd.get_str("STEPPER")?.to_string();
                let enable = gcmd.get_int_or("ENABLE", 1)? != 0;
                if let Some(ref mut hw) = host.hw {
                    let was_trammed = hw.z_tilt.as_ref().is_some_and(|zt| zt.applied);
                    if let Some(ref mut th) = hw.toolhead {
                        th.flush_step_generation()
                            .map_err(|e| GCodeError::new(e.to_string()))?;
                        let pt = th
                            .get_last_move_time()
                            .map_err(|e| GCodeError::new(e.to_string()))?;
                        th.stepper_enable
                            .set_motors_enable(&[stepper.clone()], pt, enable)
                            .map_err(|e| GCodeError::new(e.to_string()))?;
                        if !enable {
                            let s_low = stepper.to_ascii_lowercase();
                            if s_low.starts_with("stepper_x") || s_low.starts_with("stepper_y") {
                                th.clear_homing_state("xy");
                            } else if s_low.starts_with("stepper_z") {
                                if th.homed_axes[2] {
                                    hw.z_last_known_pos = Some(th.position()[2]);
                                    hw.z_trammed_at_motor_off = was_trammed;
                                    hw.z_at_bottom_switch_plane_at_motor_off =
                                        hw.z_at_bottom_switch_plane;
                                }
                                hw.z_motors_lost_power = true;
                                hw.z_at_bottom_switch_plane = false;
                                if let Some(ref mut zt) = hw.z_tilt {
                                    zt.note_motor_off();
                                }
                                th.clear_homing_state("z");
                            }
                            let mut h_str = String::new();
                            if th.homed_axes[0] {
                                h_str.push('x');
                            }
                            if th.homed_axes[1] {
                                h_str.push('y');
                            }
                            if th.homed_axes[2] {
                                h_str.push('z');
                            }
                            host.gcode_move.homed_axes = h_str;
                        }
                    }
                }
                Ok(())
            },
        );

        self.register_command(
            "SET_FILAMENT_SENSOR",
            "Sets the filament sensor on/off",
            |host, gcmd| {
                let sensor = gcmd.get_str("SENSOR")?;
                let enable = gcmd.get_int_or("ENABLE", 1)? != 0;
                if let Some(ref hw) = host.hw {
                    let key = if hw.filament_sensors.contains_key(sensor) {
                        sensor.to_string()
                    } else {
                        format!("filament_switch_sensor {}", sensor)
                    };
                    if let Some(fs_obj) = hw.filament_sensors.get(&key) {
                        fs_obj.enabled.store(enable, Ordering::Release);
                    }
                }
                Ok(())
            },
        );

        self.register_command(
            "QUERY_FILAMENT_SENSOR",
            "Query the status of the Filament Sensor",
            |host, gcmd| {
                let sensor = gcmd.get_str("SENSOR")?;
                if let Some(ref hw) = host.hw {
                    let key = if hw.filament_sensors.contains_key(sensor) {
                        sensor.to_string()
                    } else {
                        format!("filament_switch_sensor {}", sensor)
                    };
                    if let Some(fs_obj) = hw.filament_sensors.get(&key) {
                        let det = fs_obj.filament_detected.load(Ordering::Acquire);
                        host.respond_info(&format!(
                            "Filament Sensor {}: filament {}",
                            sensor,
                            if det { "detected" } else { "not detected" }
                        ));
                    }
                }
                Ok(())
            },
        );

        // Exclude object commands
        self.register_command(
            "EXCLUDE_OBJECT_DEFINE",
            "Define an object for exclusion",
            |host, gcmd| {
                let Some(ref mut hw) = host.hw else {
                    return Ok(());
                };
                let Some(ref mut th) = hw.toolhead else {
                    return Ok(());
                };
                if gcmd.get_int_or("RESET", 0)? != 0 {
                    th.exclude_object.clear();
                    th.sync_engine_config();
                    return Ok(());
                }
                if let Some(name) = gcmd.get_opt_str("NAME") {
                    let center = gcmd.get_opt_str("CENTER").and_then(|c| {
                        let mut it = c.split(',').filter_map(|v| v.trim().parse::<f64>().ok());
                        Some([it.next()?, it.next()?])
                    });
                    let polygon = gcmd
                        .get_opt_str("POLYGON")
                        .and_then(|p| serde_json::from_str::<Vec<[f64; 2]>>(p).ok())
                        .unwrap_or_default();
                    th.exclude_object.define_object(ExcludeObjectDefinition {
                        name: name.to_string(),
                        center,
                        polygon,
                    });
                    th.sync_engine_config();
                }
                Ok(())
            },
        );

        self.register_command(
            "EXCLUDE_OBJECT_START",
            "Mark start of named object G-code",
            |host, gcmd| {
                let name = gcmd.get_str("NAME")?.to_string();
                if let Some(ref mut hw) = host.hw {
                    if let Some(ref mut th) = hw.toolhead {
                        th.exclude_object.current_object = Some(name);
                    }
                }
                Ok(())
            },
        );

        self.register_command(
            "EXCLUDE_OBJECT_END",
            "Mark end of named object G-code",
            |host, _| {
                if let Some(ref mut hw) = host.hw {
                    if let Some(ref mut th) = hw.toolhead {
                        th.exclude_object.current_object = None;
                    }
                }
                Ok(())
            },
        );

        self.register_command(
            "EXCLUDE_OBJECT",
            "Cancel moves inside a specified object",
            |host, gcmd| {
                let Some(ref mut hw) = host.hw else {
                    return Ok(());
                };
                let Some(ref mut th) = hw.toolhead else {
                    return Ok(());
                };
                if gcmd.get_int_or("RESET", 0)? != 0 {
                    th.exclude_object.excluded_objects.clear();
                    th.exclude_object.current_object = None;
                    th.sync_engine_config();
                    return Ok(());
                }
                if let Some(name) = gcmd.get_opt_str("NAME") {
                    th.exclude_object.exclude(name);
                    th.sync_engine_config();
                }
                Ok(())
            },
        );

        // Bed mesh commands (`BED_MESH_CLEAR`, `BED_MESH_PROFILE`, `BED_MESH_OUTPUT`, `BED_MESH_CALIBRATE`)
        self.register_command("BED_MESH_CLEAR", "Clear the Mesh so no z-adjustment is made", |host, _| {
            if let Some(ref mut hw) = host.hw {
                if let Some(ref mut th) = hw.toolhead {
                    th.bed_mesh.clear();
                    th.sync_engine_config();
                }
            }
            host.invalidate_plr_session_mesh();
            Ok(())
        });

        self.register_command("BED_MESH_PROFILE", "Bed Mesh Persistent Storage management", |host, gcmd| {
            if let Some(load_name) = gcmd.get_opt_str("LOAD") {
                if let Some(ref mut hw) = host.hw {
                    if let Some(ref mut th) = hw.toolhead {
                        let prof = th
                            .bed_mesh
                            .profiles
                            .get(load_name)
                            .cloned()
                            .ok_or_else(|| {
                                GCodeError::new(format!(
                                    "bed_mesh: Unknown profile [{}]",
                                    load_name
                                ))
                            })?;
                        th.load_bed_mesh_profile(prof)
                            .map_err(|e| GCodeError::new(e.to_string()))?;
                    }
                }
                host.invalidate_plr_session_mesh();
            } else if let Some(rem_name) = gcmd.get_opt_str("REMOVE") {
                let mut cleared_active = false;
                if let Some(ref mut hw) = host.hw {
                    if let Some(ref mut th) = hw.toolhead {
                        th.bed_mesh.profiles.remove(rem_name);
                        if th.bed_mesh.active_profile.as_deref() == Some(rem_name) {
                            th.bed_mesh.clear();
                            th.sync_engine_config();
                            cleared_active = true;
                        }
                    }
                }
                if cleared_active {
                    host.invalidate_plr_session_mesh();
                }
                host.config
                    .remove_save_section(&format!("bed_mesh {}", rem_name));
            } else if let Some(save_name) = gcmd.get_opt_str("SAVE") {
                host.save_active_bed_mesh_profile(save_name)?;
            }
            Ok(())
        });

        self.register_command("BED_MESH_OUTPUT", "Retrieve interpolated grid of probed z-points", |host, _| {
            if let Some(val) = host.query_object_status("bed_mesh", monotonic_sec()) {
                host.respond_info(&val.to_string());
            }
            Ok(())
        });

        self.register_command("BED_MESH_CALIBRATE", "Perform Mesh Bed Leveling", |host, gcmd| {
            host.exec_bed_mesh_calibrate(gcmd)
        });

        // Leveling (`PROBE`, `PROBE_ACCURACY`, `Z_TILT_ADJUST`, `SCREWS_TILT_CALCULATE`)
        self.register_command("PROBE", "Probe Z-height at current XY position", |host, gcmd| {
            let probe_spd = if gcmd.get_opt_str("PROBE_SPEED").is_some() {
                let s = gcmd.get_f64("PROBE_SPEED")?;
                if s <= 0.0 {
                    return Err(GCodeError::new("PROBE_SPEED must be > 0"));
                }
                Some(s)
            } else {
                None
            };
            let lift_spd = if gcmd.get_opt_str("LIFT_SPEED").is_some() {
                let s = gcmd.get_f64("LIFT_SPEED")?;
                if s <= 0.0 {
                    return Err(GCodeError::new("LIFT_SPEED must be > 0"));
                }
                Some(s)
            } else {
                None
            };
            let z = host.probe_single_point_with_speeds(false, probe_spd, lift_spd)?;
            host.respond_info(&format!("Result is z={:.6}", z));
            Ok(())
        });

        self.register_command(
            "PROBE_ACCURACY",
            "Probe Z-height accuracy at current XY position",
            |host, gcmd| host.exec_probe_accuracy(gcmd),
        );

        self.register_command("Z_TILT_ADJUST", "Adjust the Z tilt", |host, _| {
            host.exec_z_tilt_adjust()
        });

        self.register_command(
            "SCREWS_TILT_CALCULATE",
            "Tool to help adjust bed leveling screws by calculating the number of turns to level it",
            |host, gcmd| host.exec_screws_tilt_calculate(gcmd),
        );

        // Hark helper utilities (`SET_MAX_FLOW`, `SET_FLOW_DROOP`, `FASTPATH_STATUS`, `RUN_SAFE`, `RELOAD_GCODE_MACROS`, `OKL_UPDATE*`)
        self.register_command("SET_MAX_FLOW", "Set maximum volumetric flow cap (mm^3/s; 0 disables)", |host, gcmd| {
            if gcmd.get_int_or("RESET_STATS", 0)? != 0 {
                if let Some(ref mut hw) = host.hw {
                    if let Some(ref mut th) = hw.toolhead {
                        th.reset_flow_cap_stats();
                    }
                }
            }
            if gcmd.get_opt_str("FLOW").is_some() {
                let flow = gcmd.get_f64("FLOW")?.max(0.0);
                if let Some(ref mut hw) = host.hw {
                    if let Some(ref mut th) = hw.toolhead {
                        if let Some(ref mut ec) = th.extruder_cfg {
                            ec.max_flow = flow;
                        }
                        if flow <= 0.0 {
                            th.reset_flow_cap_stats();
                        }
                        th.sync_engine_config();
                    }
                }
            } else {
                let (cur, capped, peak_q) = host
                    .hw
                    .as_ref()
                    .and_then(|h| h.toolhead.as_ref())
                    .map(|th| {
                        let mf = th.extruder_cfg.as_ref().map(|e| e.max_flow).unwrap_or(0.0);
                        let (c, pq) = th.flow_cap_stats();
                        (mf, c, pq)
                    })
                    .unwrap_or((0.0, 0, 0.0));
                host.respond_info(&format!(
                    "max_flow: {:.2} mm^3/s (capped_moves={} peak_requested_flow={:.2} mm^3/s)",
                    cur, capped, peak_q
                ));
            }
            Ok(())
        });

        self.register_command(
            "SET_HEATER_FEEDFORWARD",
            "Configure predictive volumetric-flow & part-fan hotend PWM feedforward (GAIN, FAN_GAIN, LEAD, WINDOW, MAX, ADAPT, RESET_STATS)",
            |host, gcmd| {
                let heater_name = gcmd.get_str_or("HEATER", "extruder").trim();
                let Some(h) = host
                    .hw
                    .as_ref()
                    .and_then(|hw| hw.heater_mgr.heaters.get(heater_name))
                    .cloned()
                else {
                    return Err(GCodeError::new(format!("Unknown heater '{}'", heater_name)));
                };
                let mut cfg = h.flow_feedforward_config();
                let mut changed = false;
                if gcmd.get_opt_str("GAIN").is_some() {
                    cfg.gain_pwm_per_mm3_s = gcmd.get_f64("GAIN")?.clamp(0.0, 0.10);
                    changed = true;
                }
                if gcmd.get_opt_str("FAN_GAIN").is_some() {
                    cfg.fan_gain_pwm = gcmd.get_f64("FAN_GAIN")?.clamp(0.0, 0.25);
                    changed = true;
                }
                if gcmd.get_opt_str("LEAD").is_some() {
                    cfg.lead_time_s = gcmd.get_f64("LEAD")?.clamp(0.0, 5.0);
                    changed = true;
                }
                if gcmd.get_opt_str("WINDOW").is_some() {
                    cfg.window_s = gcmd.get_f64("WINDOW")?.clamp(0.10, 3.0);
                    changed = true;
                }
                if gcmd.get_opt_str("MAX").is_some() {
                    cfg.max_pwm_boost = gcmd.get_f64("MAX")?.clamp(0.0, h.max_power);
                    changed = true;
                }
                if gcmd.get_opt_str("ADAPT").is_some() {
                    cfg.adaptive = gcmd.get_int("ADAPT")? != 0;
                    changed = true;
                }
                if changed {
                    h.set_flow_feedforward_config(cfg);
                    cfg = h.flow_feedforward_config();
                }
                if gcmd.get_int_or("RESET_STATS", 0)? != 0 {
                    h.reset_thermal_model_stats();
                }
                let (cur_q, pred_q, last_ff) = h.volumetric_flow_telemetry();
                let snap = h.thermal_model_snapshot();
                host.respond_info(&format!(
                    "Heater {} feedforward: gain={:.5} pwm/(mm^3/s) fan_gain={:.4} lead={:.2}s window={:.2}s max_boost={:.2} adapt={} (cur_Q={:.2} pred_Q={:.2} mm^3/s ff_pwm={:.4} samples={} rms_err={:.3}C max_droop={:.2}C)",
                    heater_name,
                    cfg.gain_pwm_per_mm3_s,
                    cfg.fan_gain_pwm,
                    cfg.lead_time_s,
                    cfg.window_s,
                    cfg.max_pwm_boost,
                    cfg.adaptive,
                    cur_q,
                    pred_q,
                    last_ff,
                    snap.sample_count,
                    snap.rms_err_c,
                    snap.max_droop_c
                ));
                Ok(())
            },
        );

        self.register_command(
            "SET_Z_KINEMATICS_TAPER",
            "Configure Z-height-adaptive S-curve jerk, accel, and SCV tapering",
            |host, gcmd| {
                let Some(ref mut hw) = host.hw else {
                    return Ok(());
                };
                let Some(ref mut th) = hw.toolhead else {
                    return Ok(());
                };
                let mut zt = th.cfg.z_taper;
                let mut changed = false;
                if gcmd.get_opt_str("ENABLE").is_some() {
                    zt.enabled = gcmd.get_int("ENABLE")? != 0;
                    changed = true;
                }
                if gcmd.get_opt_str("START_Z").is_some() {
                    zt.start_z_mm = gcmd.get_f64("START_Z")?.max(0.0);
                    changed = true;
                }
                if gcmd.get_opt_str("END_Z").is_some() {
                    zt.end_z_mm = gcmd.get_f64("END_Z")?.max(zt.start_z_mm + 1.0);
                    changed = true;
                }
                if gcmd.get_opt_str("MIN_ACCEL_SCALE").is_some() {
                    zt.min_accel_scale = gcmd.get_f64("MIN_ACCEL_SCALE")?.clamp(0.05, 1.0);
                    changed = true;
                }
                if gcmd.get_opt_str("MIN_JERK_SCALE").is_some() {
                    zt.min_jerk_scale = gcmd.get_f64("MIN_JERK_SCALE")?.clamp(0.05, 1.0);
                    changed = true;
                }
                if gcmd.get_opt_str("MIN_SCV_SCALE").is_some() {
                    zt.min_scv_scale = gcmd.get_f64("MIN_SCV_SCALE")?.clamp(0.10, 1.0);
                    changed = true;
                }
                if changed {
                    if zt.end_z_mm <= zt.start_z_mm {
                        zt.end_z_mm = zt.start_z_mm + 1.0;
                    }
                    th.cfg.z_taper = zt;
                    th.sync_engine_config();
                }
                host.respond_info(&format!(
                    "Z kinematics taper: enabled={} start_z={:.1}mm end_z={:.1}mm min_accel_scale={:.2} min_jerk_scale={:.2} min_scv_scale={:.2}",
                    zt.enabled,
                    zt.start_z_mm,
                    zt.end_z_mm,
                    zt.min_accel_scale,
                    zt.min_jerk_scale,
                    zt.min_scv_scale
                ));
                Ok(())
            },
        );

        self.register_command(
            "SET_FOC_KINEMATICS_ENVELOPE",
            "Configure CoreXY Diamond + 24V FOC 2-phase voltage-ellipse kinematics envelope",
            |host, gcmd| {
                let live_vbus = host.suite.as_ref().and_then(|s| {
                    s.motor_bus
                        .last_telemetry
                        .get("x")
                        .and_then(|t| t.vbus_v)
                        .or_else(|| s.motor_bus.last_telemetry.get("y").and_then(|t| t.vbus_v))
                });
                let Some(ref mut hw) = host.hw else {
                    return Ok(());
                };
                let Some(ref mut th) = hw.toolhead else {
                    return Ok(());
                };
                let mut fe = th.cfg.foc_envelope;
                let mut changed = false;
                if let Some(vb) = live_vbus {
                    if gcmd.get_opt_str("VBUS").is_none() && (18.0..=30.0).contains(&vb) {
                        fe.vbus_v = vb;
                        changed = true;
                    }
                }
                if gcmd.get_opt_str("ENABLE").is_some() {
                    fe.enabled = gcmd.get_int("ENABLE")? != 0;
                    changed = true;
                }
                if gcmd.get_opt_str("VBUS").is_some() {
                    fe.vbus_v = gcmd.get_f64("VBUS")?.clamp(18.0, 30.0);
                    changed = true;
                }
                if gcmd.get_opt_str("MASS_KG").is_some() {
                    fe.eff_mass_kg = gcmd.get_f64("MASS_KG")?.clamp(0.15, 5.0);
                    changed = true;
                }
                if gcmd.get_opt_str("ORTH_BOOST").is_some() {
                    fe.orth_boost_max = gcmd.get_f64("ORTH_BOOST")?.clamp(1.0, 1.414_213_5);
                    changed = true;
                }
                if gcmd.get_opt_str("HEADROOM").is_some() {
                    fe.headroom_ratio = gcmd.get_f64("HEADROOM")?.clamp(0.50, 0.78);
                    changed = true;
                }
                if changed {
                    th.cfg.foc_envelope = fe;
                    th.sync_engine_config();
                }
                let (_, tapered_moves, _) = th.foc_envelope_stats();
                host.respond_info(&format!(
                    "FOC kinematics envelope: enabled={} vbus={:.2}V mass={:.2}kg orth_boost={:.3}x headroom={:.2} tapered_moves={tapered_moves}",
                    fe.enabled, fe.vbus_v, fe.eff_mass_kg, fe.orth_boost_max, fe.headroom_ratio
                ));
                Ok(())
            },
        );

        self.register_command(
            "SET_FLOW_DROOP",
            "Set quadratic high-flow extruder slip compensation beta ((s/mm^3)^2; 0 disables)",
            |host, gcmd| {
                if gcmd.get_opt_str("BETA").is_some() {
                    let beta = gcmd.get_f64("BETA")?;
                    if !(-0.005..=0.005).contains(&beta) {
                        return Err(GCodeError::new("BETA must be within -0.005..=0.005"));
                    }
                    if let Some(ref mut hw) = host.hw {
                        if let Some(ref mut th) = hw.toolhead {
                            th.set_flow_droop(beta)
                                .map_err(|e| GCodeError::new(e.to_string()))?;
                        }
                    }
                }
                let cur = host
                    .hw
                    .as_ref()
                    .and_then(|h| h.toolhead.as_ref())
                    .map(|th| th.flow_droop())
                    .unwrap_or(0.0);
                host.respond_info(&format!("flow_droop_beta: {:.7}", cur));
                Ok(())
            },
        );

        self.register_command("FASTPATH_STATUS", "Report native Rust motion engine status", |host, _| {
            let extra = host
                .hw
                .as_ref()
                .and_then(|h| h.toolhead.as_ref())
                .map(|th| {
                    let mf = th.extruder_cfg.as_ref().map(|e| e.max_flow).unwrap_or(0.0);
                    let (capped, peak_q) = th.flow_cap_stats();
                    let zt = th.cfg.z_taper;
                    format!(
                        " max_flow={mf:.1} flow_capped_moves={capped} peak_req_flow={peak_q:.1} z_taper={}({:.0}..{:.0}mm)",
                        zt.enabled, zt.start_z_mm, zt.end_z_mm
                    )
                })
                .unwrap_or_default();
            host.respond_info(&format!(
                "k2_fastpath: native_loaded=True enabled=True direct_trapq=True lib=in-process-rust{extra}"
            ));
            Ok(())
        });

        self.register_command(
            "RUN_SAFE",
            "Run a macro and always run a cleanup macro after it",
            |host, gcmd| {
                let run_macro = gcmd.get_str("RUN")?.to_string();
                let finally_macro = gcmd.get_opt_str("FINALLY").map(ToString::to_string);
                let on_error = gcmd.get_str_or("ON_ERROR", "raise").to_ascii_lowercase();
                if on_error != "raise" && on_error != "report" {
                    return Err(GCodeError::new("ON_ERROR must be raise or report"));
                }
                let forwarded = format_forwarded_params(gcmd, &["RUN", "FINALLY", "ON_ERROR"]);
                let run_line = if forwarded.is_empty() {
                    run_macro.clone()
                } else {
                    format!("{} {}", run_macro, forwarded)
                };
                let run_err = host.run_script(&run_line).err();
                if let Some(cleanup) = finally_macro {
                    let clean_line = if forwarded.is_empty() {
                        cleanup
                    } else {
                        format!("{} {}", cleanup, forwarded)
                    };
                    host.run_script(&clean_line)?;
                }
                if let Some(err) = run_err {
                    if on_error == "raise" {
                        return Err(err);
                    }
                    host.respond_info(&format!("{} failed: {}", run_macro, err));
                }
                Ok(())
            },
        );

        self.register_command(
            "RELOAD_GCODE_MACROS",
            "Reload macro G-code from the config files without a restart",
            |host, _| {
                if matches!(host.print_stats.state, "printing" | "paused") {
                    return Err(GCodeError::new(format!(
                        "RELOAD_GCODE_MACROS: not while a print is {}",
                        host.print_stats.state
                    )));
                }
                let Some(root_p) = host.config.root_path().map(Path::to_path_buf) else {
                    return Err(GCodeError::new("RELOAD_GCODE_MACROS: config was loaded in-memory"));
                };
                let fresh = KlipperConfig::load(&root_p)?;
                let mut updated = 0usize;
                for entry in host.macros.values_mut() {
                    if fresh.has_section(&entry.section_name) {
                        if let Ok(src) = fresh.get_multiline(&entry.section_name, "gcode") {
                            entry.template = CompiledTemplate::compile(src)?;
                            updated += 1;
                        }
                    }
                }
                host.respond_info(&format!("RELOAD_GCODE_MACROS: reloaded {} macros", updated));
                Ok(())
            },
        );

        self.register_command("OKL_UPDATE_CHECK", "Check for K2-OpenKlipper OS updates", |host, _| {
            host.respond_info("K2-OpenKlipper OS updates are managed declaratively via Nix (`nix run '.#deploy-os'`).");
            Ok(())
        });
        self.register_command("OKL_UPDATE", "Report K2-OpenKlipper OS update command", |host, _| {
            host.respond_info("Run `nix run '.#deploy-os'` from your workstation to deploy an atomic A/B OS image.");
            Ok(())
        });

        self.register_command(
            "SMART_HOME_Z",
            "Warm-Z fast homing + Z_TILT_APPLY_SAVED + single PRTOUCH_HOME_Z tap with auto-fallback on cold boot or Z/tilt drift",
            |host, gcmd| host.exec_smart_home_z(gcmd),
        );

        // Register all `K2_DRIVER_GCODE_COMMANDS` (except `BED_MESH_CHECK` which `K2CfsHarkSuite` dispatches!)
        for &cmd_name in K2_DRIVER_GCODE_COMMANDS {
            if cmd_name == "BED_MESH_CHECK" {
                continue;
            }
            let canonical = cmd_name.to_string();
            self.register_command(cmd_name, format!("K2 hardware driver command {}", cmd_name), move |host, gcmd| {
                host.dispatch_k2_driver_command(&canonical, gcmd)
            });
        }

        // Register all 48+ `K2CfsHarkSuite` commands (preserving `rename_existing` for `T0..T3` -> `M8800..M8803`!)
        for &cmd_name in K2_SUITE_COMMANDS {
            let canonical = cmd_name.to_string();
            self.register_command(cmd_name, format!("K2 CFS / Hark command {}", cmd_name), move |host, gcmd| {
                host.dispatch_k2_suite_command(&canonical, gcmd)
            });
        }
    }

    fn dispatch_k2_suite_command(
        &mut self,
        canonical_cmd: &str,
        gcmd: &GCodeCommand,
    ) -> Result<(), GCodeError> {
        let line = reconstruct_extended_line(canonical_cmd, gcmd);

        // Special re-entrancy-safe handling for `PLR_RESUME` / `RESUME_INTERRUPTED_PRINT` and
        // `CALIBRATE_FLOW` / `CALIBRATE_RETRACTION`, which run sub-G-code scripts that invoke
        // other `K2CfsHarkSuite` commands (`MOTOR_STALL_MODE`, `CFS_TOOLCHANGE`, etc.)!
        if matches!(canonical_cmd, "PLR_RESUME" | "RESUME_INTERRUPTED_PRINT") {
            let Some(ref mut suite) = self.suite else {
                return Err(GCodeError::new("K2 suite is not configured"));
            };
            let cfs_fitted = suite.cfs.fitted;
            let purge_min_z = suite.cfs.cfg.purge_min_z;
            let mut plr = std::mem::replace(
                &mut suite.plr,
                HarkPlr::open(HarkPlrConfig {
                    enabled: false,
                    ..HarkPlrConfig::default()
                }),
            );
            let parsed = crate::k2_cfs_hark::GcodeParams::parse_line(&line);
            let z_names_owned = self.z_motor_names_vec();
            let z_refs: Vec<&str> = z_names_owned.iter().map(String::as_str).collect();
            let z_ret = self
                .hw
                .as_ref()
                .and_then(|hw| hw.z_align.as_ref())
                .map(|za| za.cfg.retract_dist)
                .unwrap_or(10.0);
            let res = {
                let mut adapter = LiveHostAdapterMut(self);
                plr.cmd_plr_resume(
                    &mut adapter,
                    &parsed,
                    cfs_fitted,
                    purge_min_z,
                    &z_refs,
                    z_ret,
                )
            };
            if let Some(ref mut suite_back) = self.suite {
                suite_back.plr = plr;
            }
            self.refresh_cached_suite_statuses();
            return res.map_err(GCodeError::new);
        }

        if matches!(canonical_cmd, "CALIBRATE_FLOW" | "CALIBRATE_RETRACTION") {
            let Some(ref mut suite) = self.suite else {
                return Err(GCodeError::new("K2 suite is not configured"));
            };
            let cfs_fitted = suite.cfs.fitted;
            let cfg_dir = resolve_config_dir(&self.config);
            let slots_taken = std::mem::replace(
                &mut suite.cfs_slots,
                HarkCfsSlots::from_klipper_config(&self.config, &cfg_dir),
            );
            let mut calib = std::mem::replace(&mut suite.calib, HarkCalib::new());
            let parsed = crate::k2_cfs_hark::GcodeParams::parse_line(&line);
            let res = {
                let mut adapter = LiveHostAdapterMut(self);
                if canonical_cmd == "CALIBRATE_FLOW" {
                    calib.cmd_calibrate_flow(&mut adapter, &slots_taken, cfs_fitted, &parsed)
                } else {
                    calib.cmd_calibrate_retraction(&mut adapter, &slots_taken, cfs_fitted, &parsed)
                }
            };
            if let Some(ref mut suite_back) = self.suite {
                suite_back.cfs_slots = slots_taken;
                suite_back.calib = calib;
            }
            self.refresh_cached_suite_statuses();
            return res.map_err(GCodeError::new);
        }

        self.refresh_cached_suite_statuses();
        let (Some(mut suite), Some(mut transport)) =
            (self.suite.take(), self.bus_transport.take())
        else {
            return Err(GCodeError::new(format!(
                "{} requires [k2_motor_bus] / [k2_cfs] suite",
                canonical_cmd
            )));
        };
        let loaded_mesh = self.active_loaded_z_mesh_data();
        let z_names_owned = self.z_motor_names_vec();
        let z_refs: Vec<&str> = z_names_owned.iter().map(String::as_str).collect();
        let z_ret = self
            .hw
            .as_ref()
            .and_then(|hw| hw.z_align.as_ref())
            .map(|za| za.cfg.retract_dist)
            .unwrap_or(10.0);

        let res = {
            let mut adapter = LiveHostAdapterMut(self);
            suite.dispatch_gcode(
                &mut adapter,
                &mut *transport,
                &line,
                loaded_mesh.as_ref(),
                &z_refs,
                z_ret,
            )
        };
        self.suite = Some(suite);
        self.bus_transport = Some(transport);
        self.apply_pending_optical_cache_clears();
        self.refresh_cached_suite_statuses();

        match res {
            Ok(_) => Ok(()),
            Err(msg) => Err(GCodeError::new(msg)),
        }
    }

    fn z_motor_names_vec(&self) -> Vec<String> {
        if let Some(ref hw) = self.hw {
            if let Some(ref za) = hw.z_align {
                return za
                    .cfg
                    .z_motors
                    .iter()
                    .map(|m| m.stepper_name.clone())
                    .collect();
            }
        }
        vec!["stepper_z".to_string(), "stepper_z1".to_string()]
    }

    fn probe_single_point(
        &mut self,
        enforce_plane: bool,
        speed_override: Option<f64>,
    ) -> Result<f64, GCodeError> {
        self.probe_single_point_with_speeds(enforce_plane, speed_override, None)
    }

    fn probe_single_point_with_speeds(
        &mut self,
        enforce_plane: bool,
        speed_override: Option<f64>,
        lift_speed_override: Option<f64>,
    ) -> Result<f64, GCodeError> {
        if self.is_all_mcus_simulated() {
            return Ok(0.0);
        }
        self.wait_moves()?;
        let Some(mut prtouch) = self.hw.as_mut().and_then(|hw| hw.prtouch.take()) else {
            return Err(GCodeError::new("No [prtouch_mainline] probe configured"));
        };
        let prev_speed = prtouch.cfg.probe_speed;
        let prev_lift = prtouch.cfg.lift_speed;
        if let Some(spd) = speed_override {
            prtouch.cfg.probe_speed = spd.max(0.25);
        }
        if let Some(lspd) = lift_speed_override {
            prtouch.cfg.lift_speed = lspd.max(0.5);
        }
        let res = {
            let mut backend = LivePrtouchBackend { host: self };
            prtouch.probe_bed_point(&mut backend, enforce_plane)
        };
        prtouch.cfg.probe_speed = prev_speed;
        prtouch.cfg.lift_speed = prev_lift;
        if let Some(ref mut hw) = self.hw {
            hw.prtouch = Some(prtouch);
        }
        res.map_err(GCodeError::new)
    }

    fn exec_probe_accuracy(&mut self, gcmd: &GCodeCommand) -> Result<(), GCodeError> {
        let sample_count = gcmd.get_int_or("SAMPLES", 10)?;
        if sample_count < 1 {
            return Err(GCodeError::new("SAMPLES must be >= 1"));
        }
        let sample_count = sample_count as usize;

        let (cfg_probe_spd, cfg_lift_spd, cfg_retract) = self
            .hw
            .as_ref()
            .and_then(|hw| hw.prtouch.as_ref())
            .map(|p| {
                (
                    p.cfg.probe_speed,
                    p.cfg.lift_speed,
                    p.cfg.sample_retract_dist,
                )
            })
            .unwrap_or((2.0, 5.0, 2.0));

        let probe_spd = gcmd.get_f64_or("PROBE_SPEED", cfg_probe_spd)?;
        if probe_spd <= 0.0 {
            return Err(GCodeError::new("PROBE_SPEED must be > 0"));
        }
        let lift_spd = gcmd.get_f64_or("LIFT_SPEED", cfg_lift_spd)?;
        if lift_spd <= 0.0 {
            return Err(GCodeError::new("LIFT_SPEED must be > 0"));
        }
        let sample_retract_dist = gcmd.get_f64_or("SAMPLE_RETRACT_DIST", cfg_retract)?;
        if sample_retract_dist <= 0.0 {
            return Err(GCodeError::new("SAMPLE_RETRACT_DIST must be > 0"));
        }

        if !self.is_all_mcus_simulated()
            && self
                .hw
                .as_ref()
                .and_then(|hw| hw.prtouch.as_ref())
                .is_none()
        {
            return Err(GCodeError::new("No [prtouch_mainline] probe configured"));
        }

        self.wait_moves()?;
        let start_pos = self.live_toolhead_position();
        self.respond_info(&format!(
            "PROBE_ACCURACY at X:{:.3} Y:{:.3} Z:{:.3} (samples={} retract={:.3} speed={:.1} lift_speed={:.1})",
            start_pos[0],
            start_pos[1],
            start_pos[2],
            sample_count,
            sample_retract_dist,
            probe_spd,
            lift_spd
        ));

        let z_min = self.gcode_move.axis_minimum[2];
        let z_max = self.gcode_move.axis_maximum[2];
        let mut positions = Vec::with_capacity(sample_count);

        for _ in 0..sample_count {
            let z = self.probe_single_point_with_speeds(false, Some(probe_spd), Some(lift_spd))?;
            positions.push(z);

            let retract_z = (z + sample_retract_dist).clamp(z_min, z_max);
            let mut p = self.live_toolhead_position();
            p[0] = start_pos[0];
            p[1] = start_pos[1];
            p[2] = retract_z;
            if let Some(ref mut hw) = self.hw {
                if let Some(ref mut th) = hw.toolhead {
                    th.move_to(p, lift_spd.max(0.5))
                        .map_err(|e| GCodeError::new(e.to_string()))?;
                }
            }
            self.gcode_move.position = p;
            for i in 0..3 {
                self.gcode_move.gcode_position[i] = p[i] - self.gcode_move.homing_origin[i];
            }
            self.wait_moves()?;
        }

        let max_value = positions
            .iter()
            .copied()
            .fold(f64::NEG_INFINITY, f64::max);
        let min_value = positions.iter().copied().fold(f64::INFINITY, f64::min);
        let range_value = max_value - min_value;
        let avg_value = positions.iter().sum::<f64>() / (positions.len() as f64);

        let mut sorted = positions.clone();
        sorted.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let mid = sorted.len() / 2;
        let median_value = if sorted.len() % 2 == 1 {
            sorted[mid]
        } else {
            0.5 * (sorted[mid - 1] + sorted[mid])
        };
        let deviation_sum: f64 = positions
            .iter()
            .map(|&z| (z - avg_value) * (z - avg_value))
            .sum();
        let sigma = (deviation_sum / (positions.len() as f64)).sqrt();

        self.respond_info(&format!(
            "probe accuracy results: maximum {:.6}, minimum {:.6}, range {:.6}, average {:.6}, median {:.6}, standard deviation {:.6}",
            max_value, min_value, range_value, avg_value, median_value, sigma
        ));
        Ok(())
    }

    fn exec_z_tilt_adjust(&mut self) -> Result<(), GCodeError> {
        let (pts, spd, h_z, retries, tol, z_count) = {
            let hw = self
                .hw
                .as_mut()
                .ok_or_else(|| GCodeError::new("hardware runtime not active"))?;
            let zt = hw
                .z_tilt
                .as_mut()
                .ok_or_else(|| GCodeError::new("[z_tilt] is not configured"))?;
            zt.applied = false;
            (
                zt.probe_points.clone(),
                zt.speed,
                zt.horizontal_move_z,
                zt.max_retries.max(1),
                zt.retry_tolerance,
                zt.z_positions.len(),
            )
        };

        // Accumulate cumulative lead-screw adjustment across all retry passes (`0005-z-tilt-save-apply.patch`
        // `self.run_total`) so `hark_z_tilt.json` stores the full correction from `KZ_ALIGN_BOTTOM` to a
        // level bed rather than only the final converged residual!
        let mut run_total = vec![0.0f64; z_count];

        let mut last_span = f64::INFINITY;
        for _attempt in 0..retries {
            let mut probed = Vec::with_capacity(pts.len());
            for &[px, py] in &pts {
                self.move_xy_at_safe_z(px, py, h_z, spd)?;
                let pz = self.probe_single_point(false, None)?;
                probed.push([px, py, pz]);
            }
            self.lift_z_to(h_z, 5.0)?;

            let span = probed
                .iter()
                .map(|p| p[2])
                .fold(f64::NEG_INFINITY, f64::max)
                - probed.iter().map(|p| p[2]).fold(f64::INFINITY, f64::min);
            last_span = span;

            let converged = tol <= 0.0 || span <= tol;
            let adj = {
                let Some(ref mut hw) = self.hw else {
                    break;
                };
                let (Some(ref mut zt), Some(ref mut th)) = (&mut hw.z_tilt, &mut hw.toolhead)
                else {
                    break;
                };
                let adj = zt
                    .solve_adjustments(&probed)
                    .map_err(|e| GCodeError::new(e.to_string()))?;
                zt.adjust_steppers(th, &adj, 5.0, false)
                    .map_err(|e| GCodeError::new(e.to_string()))?;
                for (tot, &a) in run_total.iter_mut().zip(adj.iter()) {
                    *tot += a;
                }
                hw.z_at_bottom_switch_plane = false;
                if converged {
                    zt.save_adjustments(&run_total)
                        .map_err(|e| GCodeError::new(e.to_string()))?;
                    if th.homed_axes[2] {
                        hw.z_cold_boot_verified = true;
                        hw.z_motors_lost_power = false;
                        hw.z_last_known_pos = Some(th.position()[2]);
                    }
                } else {
                    zt.applied = false;
                }
                self.gcode_move.position = th.position();
                let unmeshed_z = if th.bed_mesh.active_profile.is_some() {
                    th.get_engine_state().bm_last_pos[2]
                } else {
                    self.gcode_move.position[2]
                };
                self.gcode_move.gcode_position[2] =
                    unmeshed_z - self.gcode_move.homing_origin[2];
                adj
            };
            self.wait_moves()?;

            if converged {
                self.respond_info(&format!(
                    "z_tilt: adjustments {:?} (total {:?}, span {:.4} mm)",
                    adj, run_total, span
                ));
                return Ok(());
            }
        }
        Err(GCodeError::new(format!(
            "z_tilt: Too many retries (span {:.4} mm > tolerance {:.4} mm)",
            last_span, tol
        )))
    }

    fn exec_screws_tilt_calculate(&mut self, gcmd: &GCodeCommand) -> Result<(), GCodeError> {
        let (screws, spd, h_z) = {
            let st = self
                .hw
                .as_ref()
                .and_then(|hw| hw.screws_tilt.as_ref())
                .ok_or_else(|| GCodeError::new("[screws_tilt_adjust] is not configured"))?;
            let s_spd = self
                .config
                .get_f64_or("screws_tilt_adjust", "speed", 50.0)
                .unwrap_or(50.0);
            let s_hz = self
                .config
                .get_f64_or("screws_tilt_adjust", "horizontal_move_z", 5.0)
                .unwrap_or(5.0);
            (st.screws.clone(), s_spd, s_hz)
        };
        let dir_opt = gcmd.get_opt_str("DIRECTION").map(ToString::to_string);
        let max_dev = if gcmd.get_opt_str("MAX_DEVIATION").is_some() {
            Some(gcmd.get_f64("MAX_DEVIATION")?)
        } else {
            None
        };

        let mut probed_z = Vec::with_capacity(screws.len());
        for &([sx, sy], _) in &screws {
            self.move_xy_at_safe_z(sx, sy, h_z, spd)?;
            probed_z.push(self.probe_single_point(false, None)?);
        }
        self.lift_z_to(h_z, 5.0)?;

        let adjustments = {
            let st = self
                .hw
                .as_mut()
                .and_then(|hw| hw.screws_tilt.as_mut())
                .ok_or_else(|| GCodeError::new("[screws_tilt_adjust] lost"))?;
            st.calculate(&probed_z, dir_opt.as_deref(), max_dev)
                .map_err(|e| GCodeError::new(e.to_string()))?
        };
        let mut lines = Vec::with_capacity(adjustments.len());
        for adj in adjustments {
            if adj.is_base {
                lines.push(format!("{} (base) : z={:.5}", adj.name, adj.z));
            } else {
                lines.push(format!(
                    "{} : z={:.5}, adjust {} {}",
                    adj.name, adj.z, adj.sign, adj.adjust
                ));
            }
        }
        self.respond_info(&lines.join("\n"));
        Ok(())
    }

    fn exec_bed_mesh_calibrate(&mut self, gcmd: &GCodeCommand) -> Result<(), GCodeError> {
        if !self.config.has_section("bed_mesh") {
            return Err(GCodeError::new("[bed_mesh] is not configured"));
        }
        let profile_name = gcmd.get_str_or("PROFILE", "default").to_string();
        let min_xy = self
            .config
            .get_f64_list("bed_mesh", "mesh_min")
            .unwrap_or_else(|_| vec![5.0, 5.0]);
        let max_xy = self
            .config
            .get_f64_list("bed_mesh", "mesh_max")
            .unwrap_or_else(|_| vec![345.0, 345.0]);
        let counts = self
            .config
            .get_f64_list("bed_mesh", "probe_count")
            .unwrap_or_else(|_| vec![5.0, 5.0]);
        let pps = self
            .config
            .get_f64_list("bed_mesh", "mesh_pps")
            .unwrap_or_else(|_| vec![2.0, 2.0]);
        let cfg_x_cnt = (counts.first().copied().unwrap_or(5.0) as usize).max(2);
        let cfg_y_cnt = (counts.get(1).copied().unwrap_or(cfg_x_cnt as f64) as usize).max(2);
        let spd = self.config.get_f64_or("bed_mesh", "speed", 150.0).unwrap_or(150.0);
        let h_z = self
            .config
            .get_f64_or("bed_mesh", "horizontal_move_z", 1.5)
            .unwrap_or(1.5);
        let cfg_algo = match self
            .config
            .get_str_or("bed_mesh", "algorithm", "bicubic")
            .to_ascii_lowercase()
            .as_str()
        {
            "lagrange" => MeshAlgorithm::Lagrange,
            _ => MeshAlgorithm::Bicubic,
        };
        let tension = self
            .config
            .get_f64_or("bed_mesh", "bicubic_tension", 0.2)
            .unwrap_or(0.2);
        let cfg_margin = self
            .config
            .get_f64_or("bed_mesh", "adaptive_margin", 0.0)
            .unwrap_or(0.0);

        let cfg_min_x = min_xy.first().copied().unwrap_or(5.0);
        let cfg_min_y = min_xy.get(1).copied().unwrap_or(5.0);
        let cfg_max_x = max_xy.first().copied().unwrap_or(345.0);
        let cfg_max_y = max_xy.get(1).copied().unwrap_or(345.0);

        let mut min_x = cfg_min_x;
        let mut min_y = cfg_min_y;
        let mut max_x = cfg_max_x;
        let mut max_y = cfg_max_y;
        let mut x_cnt = cfg_x_cnt;
        let mut y_cnt = cfg_y_cnt;
        let mut is_custom_or_adaptive = false;

        let adaptive = gcmd.get_int_or("ADAPTIVE", 0)? != 0;
        if adaptive {
            is_custom_or_adaptive = true;
            let margin = gcmd.get_f64_or("ADAPTIVE_MARGIN", cfg_margin)?.max(0.0);
            let mut obj_pts: Vec<[f64; 2]> = Vec::new();
            if let Some(ref hw) = self.hw {
                if let Some(ref th) = hw.toolhead {
                    for obj in &th.exclude_object.objects {
                        if th.exclude_object.excluded_objects.contains(&obj.name) {
                            continue;
                        }
                        if !obj.polygon.is_empty() {
                            obj_pts.extend_from_slice(&obj.polygon);
                        } else if let Some(c) = obj.center {
                            obj_pts.push(c);
                        }
                    }
                }
            }
            if !obj_pts.is_empty() {
                let raw_x0 = obj_pts.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min) - margin;
                let raw_y0 = obj_pts.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min) - margin;
                let raw_x1 =
                    obj_pts.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max) + margin;
                let raw_y1 =
                    obj_pts.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max) + margin;

                let mut x0 = raw_x0.clamp(cfg_min_x, cfg_max_x);
                let mut y0 = raw_y0.clamp(cfg_min_y, cfg_max_y);
                let mut x1 = raw_x1.clamp(x0, cfg_max_x);
                let mut y1 = raw_y1.clamp(y0, cfg_max_y);

                // Guarantee non-degenerate (>= 5 mm) span within configured bounds.
                if (x1 - x0) < 5.0 && (cfg_max_x - cfg_min_x) >= 5.0 {
                    let mid = 0.5 * (x0 + x1);
                    x0 = (mid - 2.5).max(cfg_min_x);
                    x1 = (x0 + 5.0).min(cfg_max_x);
                    x0 = (x1 - 5.0).max(cfg_min_x);
                }
                if (y1 - y0) < 5.0 && (cfg_max_y - cfg_min_y) >= 5.0 {
                    let mid = 0.5 * (y0 + y1);
                    y0 = (mid - 2.5).max(cfg_min_y);
                    y1 = (y0 + 5.0).min(cfg_max_y);
                    y0 = (y1 - 5.0).max(cfg_min_y);
                }

                let sx = ((cfg_max_x - cfg_min_x) / ((cfg_x_cnt - 1).max(1) as f64)).max(1.0);
                let sy = ((cfg_max_y - cfg_min_y) / ((cfg_y_cnt - 1).max(1) as f64)).max(1.0);
                let cx = (((x1 - x0) / sx).ceil() as usize + 1).clamp(3, cfg_x_cnt.max(3));
                let cy = (((y1 - y0) / sy).ceil() as usize + 1).clamp(3, cfg_y_cnt.max(3));

                min_x = x0;
                min_y = y0;
                max_x = x1;
                max_y = y1;
                x_cnt = cx;
                y_cnt = cy;
            }
        }

        let parse_pair_f64 = |raw: &str, param: &str| -> Result<(f64, f64), GCodeError> {
            let mut it = raw.split(',').map(str::trim).filter(|s| !s.is_empty());
            let a_str = it
                .next()
                .ok_or_else(|| GCodeError::new(format!("Invalid {}={:?}", param, raw)))?;
            let b_str = it
                .next()
                .ok_or_else(|| GCodeError::new(format!("Invalid {}={:?}", param, raw)))?;
            let a = a_str
                .parse::<f64>()
                .map_err(|_| GCodeError::new(format!("Invalid float in {}={:?}", param, raw)))?;
            let b = b_str
                .parse::<f64>()
                .map_err(|_| GCodeError::new(format!("Invalid float in {}={:?}", param, raw)))?;
            if !a.is_finite() || !b.is_finite() {
                return Err(GCodeError::new(format!("Non-finite float in {}={:?}", param, raw)));
            }
            Ok((a, b))
        };

        if let Some(raw_min) = gcmd.get_opt_str("MESH_MIN") {
            let (mx, my) = parse_pair_f64(raw_min, "MESH_MIN")?;
            min_x = mx;
            min_y = my;
            is_custom_or_adaptive = true;
        }
        if let Some(raw_max) = gcmd.get_opt_str("MESH_MAX") {
            let (mx, my) = parse_pair_f64(raw_max, "MESH_MAX")?;
            max_x = mx;
            max_y = my;
            is_custom_or_adaptive = true;
        }
        if max_x <= min_x || max_y <= min_y {
            return Err(GCodeError::new(format!(
                "bed_mesh: invalid bounds min=({min_x:.2},{min_y:.2}) max=({max_x:.2},{max_y:.2})"
            )));
        }
        if let Some(raw_cnt) = gcmd.get_opt_str("PROBE_COUNT") {
            let parts: Vec<&str> = raw_cnt
                .split(',')
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .collect();
            if parts.is_empty() || parts.len() > 2 {
                return Err(GCodeError::new(format!("Invalid PROBE_COUNT={:?}", raw_cnt)));
            }
            let cx = parts[0]
                .parse::<usize>()
                .map_err(|_| GCodeError::new(format!("Invalid PROBE_COUNT={:?}", raw_cnt)))?;
            let cy = if parts.len() == 2 {
                parts[1]
                    .parse::<usize>()
                    .map_err(|_| GCodeError::new(format!("Invalid PROBE_COUNT={:?}", raw_cnt)))?
            } else {
                cx
            };
            if cx < 2 || cy < 2 {
                return Err(GCodeError::new("PROBE_COUNT must be >= 2"));
            }
            x_cnt = cx;
            y_cnt = cy;
            is_custom_or_adaptive = true;
        }

        let probe_speed = if gcmd.get_opt_str("PROBE_SPEED").is_some() {
            let ps = gcmd.get_f64("PROBE_SPEED")?;
            if ps <= 0.0 {
                return Err(GCodeError::new("PROBE_SPEED must be > 0"));
            }
            Some(ps)
        } else {
            None
        };

        let algo = if (x_cnt < 4 || y_cnt < 4) && cfg_algo == MeshAlgorithm::Bicubic {
            MeshAlgorithm::Lagrange
        } else {
            cfg_algo
        };

        if let Some(ref mut hw) = self.hw {
            if let Some(ref mut th) = hw.toolhead {
                th.bed_mesh.clear();
                th.sync_engine_config();
            }
        }

        let mut flat = Vec::with_capacity(x_cnt * y_cnt);
        for yi in 0..y_cnt {
            let py = min_y + (max_y - min_y) * (yi as f64) / ((y_cnt - 1) as f64);
            let mut row_vals = vec![0.0; x_cnt];
            for step_i in 0..x_cnt {
                let xi = if yi % 2 == 1 { x_cnt - 1 - step_i } else { step_i };
                let px = min_x + (max_x - min_x) * (xi as f64) / ((x_cnt - 1) as f64);
                self.move_xy_at_safe_z(px, py, h_z, spd)?;
                row_vals[xi] = self.probe_single_point(true, probe_speed)?;
            }
            flat.extend_from_slice(&row_vals);
        }
        self.lift_z_to(h_z.max(5.0), 5.0)?;

        let profile = BedMeshProfile {
            name: profile_name.clone(),
            probed_matrix: flat,
            x_count: x_cnt,
            y_count: y_cnt,
            mesh_x_min: min_x,
            mesh_x_max: max_x,
            mesh_y_min: min_y,
            mesh_y_max: max_y,
            x_pps: pps.first().copied().unwrap_or(2.0) as usize,
            y_pps: pps.get(1).copied().unwrap_or(2.0) as usize,
            algo,
            tension,
        };

        if let Some(ref mut hw) = self.hw {
            if let Some(ref mut th) = hw.toolhead {
                th.load_bed_mesh_profile(profile)
                    .map_err(|e| GCodeError::new(e.to_string()))?;
            }
        }
        self.invalidate_plr_session_mesh();
        if !is_custom_or_adaptive {
            self.save_active_bed_mesh_profile(&profile_name)?;
        }
        self.respond_info(&format!("Mesh Bed Leveling Complete (profile '{}')", profile_name));
        Ok(())
    }

    fn save_active_bed_mesh_profile(&mut self, save_name: &str) -> Result<(), GCodeError> {
        let Some(ref mut hw) = self.hw else {
            return Ok(());
        };
        let Some(ref mut th) = hw.toolhead else {
            return Ok(());
        };
        let Some(ref active_name) = th.bed_mesh.active_profile else {
            return Err(GCodeError::new("bed_mesh: No active mesh to save"));
        };
        let Some(mut prof) = th.bed_mesh.profiles.get(active_name).cloned() else {
            return Err(GCodeError::new("bed_mesh: Active mesh profile missing"));
        };
        prof.name = save_name.to_string();
        th.bed_mesh.profiles.insert(save_name.to_string(), prof.clone());
        let sec = format!("bed_mesh {}", save_name);
        let rows = matrix_rows(&prof.probed_matrix, prof.x_count, prof.y_count);
        let mut pts_str = String::new();
        for row in rows {
            pts_str.push_str("\n  ");
            let formatted: Vec<String> = row.iter().map(|v| format!("{:.6}", v)).collect();
            pts_str.push_str(&formatted.join(", "));
        }
        self.config.set_save_config(&sec, "version", "1");
        self.config.set_save_config(&sec, "points", pts_str);
        self.config
            .set_save_config(&sec, "x_count", prof.x_count.to_string());
        self.config
            .set_save_config(&sec, "y_count", prof.y_count.to_string());
        self.config
            .set_save_config(&sec, "mesh_x_pps", prof.x_pps.to_string());
        self.config
            .set_save_config(&sec, "mesh_y_pps", prof.y_pps.to_string());
        self.config.set_save_config(
            &sec,
            "algo",
            match prof.algo {
                MeshAlgorithm::Lagrange => "lagrange",
                MeshAlgorithm::Bicubic => "bicubic",
            },
        );
        self.config
            .set_save_config(&sec, "tension", format!("{:.2}", prof.tension));
        self.config
            .set_save_config(&sec, "min_x", format!("{:.2}", prof.mesh_x_min));
        self.config
            .set_save_config(&sec, "max_x", format!("{:.2}", prof.mesh_x_max));
        self.config
            .set_save_config(&sec, "min_y", format!("{:.2}", prof.mesh_y_min));
        self.config
            .set_save_config(&sec, "max_y", format!("{:.2}", prof.mesh_y_max));
        Ok(())
    }

    fn move_z_to(&mut self, z: f64, speed_mm_s: f64) -> Result<(), GCodeError> {
        let mut p = self.live_toolhead_position();
        if (p[2] - z).abs() > 1e-6 {
            p[2] = z;
            if let Some(ref mut hw) = self.hw {
                if let Some(ref mut th) = hw.toolhead {
                    th.move_to(p, speed_mm_s.max(1.0))
                        .map_err(|e| GCodeError::new(e.to_string()))?;
                }
            }
            self.gcode_move.position = p;
            self.gcode_move.gcode_position[2] = p[2] - self.gcode_move.homing_origin[2];
            self.wait_moves()?;
        }
        Ok(())
    }

    /// Two-stage rapid Z approach: traverse long Z strokes (`> target_z + 5 mm`, e.g. `339.5 -> 10 mm`
    /// or `180 -> 10 mm`) at full `[printer] max_z_velocity` (`30 mm/s` on K2 Plus, `20 mm/s` on K2),
    /// then settle the final `5 mm` into `target_z` at `10 mm/s`.
    fn fast_approach_z(&mut self, target_z: f64, max_z_vel: f64) -> Result<(), GCodeError> {
        let cur_z = self.live_toolhead_position()[2];
        let stage1_z = target_z + 5.0;
        if cur_z > stage1_z + 2.0 {
            self.move_z_to(stage1_z, max_z_vel.max(10.0))?;
        }
        self.move_z_to(target_z, 10.0)
    }

    fn run_prtouch_home_z_tap(
        &mut self,
        probe_spd: Option<f64>,
        lift_spd: Option<f64>,
        samples: Option<usize>,
        start_z: Option<f64>,
        tol: Option<f64>,
        max_t: Option<usize>,
        noisy: Option<usize>,
    ) -> Result<f64, String> {
        if self.is_all_mcus_simulated() {
            let mut p = self.live_toolhead_position();
            p[2] = 0.0;
            if let Some(ref mut hw) = self.hw {
                if let Some(ref mut th) = hw.toolhead {
                    th.set_position(p, "z").map_err(|e| e.to_string())?;
                }
                hw.z_motors_lost_power = false;
                hw.z_at_bottom_switch_plane = false;
                hw.z_last_known_pos = Some(0.0);
                if hw.z_tilt.as_ref().map(|zt| zt.applied).unwrap_or(true) {
                    hw.z_cold_boot_verified = true;
                }
            }
            self.gcode_move.position = p;
            self.gcode_move.gcode_position[2] = -self.gcode_move.homing_origin[2];
            if !self.gcode_move.homed_axes.contains('z') {
                self.gcode_move.homed_axes.push('z');
            }
            self.respond_info("PRTOUCH_HOME_Z: simulated contact plane Z=0.000");
            return Ok(0.0);
        }
        self.wait_moves().map_err(|e| e.0)?;
        let Some(mut prtouch) = self.hw.as_mut().and_then(|hw| hw.prtouch.take()) else {
            return Err("[prtouch_mainline] is not configured".to_string());
        };
        let prev_probe_spd = prtouch.cfg.probe_speed;
        let prev_lift_spd = prtouch.cfg.lift_speed;
        if let Some(ps) = probe_spd {
            prtouch.cfg.probe_speed = ps.max(0.25);
        }
        if let Some(ls) = lift_spd {
            prtouch.cfg.lift_speed = ls.max(0.5);
        }
        let res = {
            let mut backend = LivePrtouchBackend { host: self };
            prtouch.home_z(&mut backend, samples, start_z, tol, max_t, noisy)
        };
        prtouch.cfg.probe_speed = prev_probe_spd;
        prtouch.cfg.lift_speed = prev_lift_spd;
        if let Some(ref mut hw) = self.hw {
            hw.prtouch = Some(prtouch);
        }
        match res {
            Ok((median_z, msgs)) => {
                for m in msgs {
                    self.respond_info(&m);
                }
                let cur_z = self.live_toolhead_position()[2];
                if let Some(ref mut hw) = self.hw {
                    hw.z_motors_lost_power = false;
                    hw.z_at_bottom_switch_plane = false;
                    hw.z_last_known_pos = Some(cur_z);
                    if hw.z_tilt.as_ref().map(|zt| zt.applied).unwrap_or(true) {
                        hw.z_cold_boot_verified = true;
                    }
                }
                Ok(median_z)
            }
            Err(err) => {
                if let Some(ref mut hw) = self.hw {
                    hw.z_cold_boot_verified = false;
                }
                Err(err)
            }
        }
    }

    /// `SMART_HOME_Z`: Cuts pre-print Z homing & dual-Z leveling from `~103-152 s` down to `~8-12 s`:
    /// - When Z has been referenced in this boot session (`z_cold_boot_verified`) and Z steppers held
    ///   power (or `z_last_known_pos` + trammed/saved `z_tilt` are within tolerance), skips the `56 s`
    ///   full-stroke `KZ_ALIGN_BOTTOM` and `47 s` multi-pass `Z_TILT_ADJUST`, applies `Z_TILT_APPLY_SAVED`
    ///   when needed, fast-approaches at `max_z_velocity` (`30 mm/s` on K2 Plus), and verifies `Z = 0`
    ///   with a single `PRTOUCH_HOME_Z` tap.
    /// - Automatically falls back to full `KZ_ALIGN_BOTTOM CONFIRM=1` + `Z_TILT_ADJUST` + `PRTOUCH_HOME_Z`
    ///   on cold boot, `FORCE_COLD=1`, missing saved tilt, or measured Z/tilt drift (`|median_z| > tol`).
    fn exec_smart_home_z(&mut self, gcmd: &GCodeCommand) -> Result<(), GCodeError> {
        let probe_spd = if gcmd.get_opt_str("PROBE_SPEED").is_some() {
            let s = gcmd.get_f64("PROBE_SPEED")?;
            if s <= 0.0 {
                return Err(GCodeError::new("PROBE_SPEED must be > 0"));
            }
            Some(s)
        } else {
            Some(1.0)
        };
        let lift_spd = if gcmd.get_opt_str("LIFT_SPEED").is_some() {
            let s = gcmd.get_f64("LIFT_SPEED")?;
            if s <= 0.0 {
                return Err(GCodeError::new("LIFT_SPEED must be > 0"));
            }
            Some(s)
        } else {
            None
        };
        let samples = gcmd
            .get_opt_str("SAMPLES")
            .map(|_| gcmd.get_int("SAMPLES").map(|v| v.max(1) as usize))
            .transpose()?;
        let explicit_drift_tol = if gcmd.get_opt_str("DRIFT_TOL").is_some() {
            let d = gcmd.get_f64("DRIFT_TOL")?;
            if d <= 0.0 {
                return Err(GCodeError::new("DRIFT_TOL must be > 0"));
            }
            Some(d)
        } else {
            None
        };
        let saved_max = gcmd.get_f64_or("SAVED_MAX", 2.0)?;
        if saved_max <= 0.0 {
            return Err(GCodeError::new("SAVED_MAX must be > 0"));
        }
        let force_cold = gcmd.get_int_or("FORCE_COLD", 0)? != 0;
        let (def_cx, def_cy) = if self.gcode_move.axis_maximum[0] > 300.0 {
            (175.0, 175.0)
        } else {
            (130.0, 125.0)
        };
        let cx = gcmd.get_f64_or("HOME_XY_X", def_cx)?;
        let cy = gcmd.get_f64_or("HOME_XY_Y", def_cy)?;
        let max_z_vel = self
            .config
            .get_f64_or("printer", "max_z_velocity", 20.0)
            .unwrap_or(20.0)
            .clamp(5.0, 60.0);
        let home_start_z = self
            .hw
            .as_ref()
            .and_then(|h| h.prtouch.as_ref())
            .map(|p| p.cfg.home_start_z)
            .unwrap_or(5.0)
            .max(2.0);

        let macro_forces_probe = self
            .macros
            .get("_Z_TILT_START")
            .and_then(|m| {
                let vars = m.variables.lock().unwrap();
                vars.iter().find(|(k, _)| k == "mode").and_then(|(_, v)| match v {
                    TemplateValue::Str(s) => Some(s.trim().eq_ignore_ascii_case("probe")),
                    _ => None,
                })
            })
            .unwrap_or(false);

        let (
            can_try_warm,
            motors_were_off,
            saved_z_opt,
            was_trammed_off,
            was_at_bottom,
            has_z_tilt,
            zt_already_applied,
            has_z_align,
            has_prtouch,
        ) = if let Some(ref hw) = self.hw {
            let has_zt = hw.z_tilt.is_some();
            let zt_app = hw.z_tilt.as_ref().is_some_and(|zt| zt.applied);
            let at_bottom = if hw.z_motors_lost_power {
                hw.z_at_bottom_switch_plane_at_motor_off
            } else {
                hw.z_at_bottom_switch_plane
            };
            let warm_ok = !force_cold && hw.is_z_warm_ready(saved_max, macro_forces_probe);
            (
                warm_ok,
                hw.z_motors_lost_power,
                hw.z_last_known_pos,
                hw.z_trammed_at_motor_off,
                at_bottom,
                has_zt,
                zt_app,
                hw.z_align.is_some(),
                hw.prtouch.is_some(),
            )
        } else {
            // Pure virtual GCodeHost without HardwareRuntime
            if !self.gcode_move.homed_axes.contains('x')
                || !self.gcode_move.homed_axes.contains('y')
            {
                self.run_script("G28 X Y")?;
            }
            if !self.gcode_move.homed_axes.contains('z') {
                self.gcode_move.homed_axes.push('z');
            }
            return Ok(());
        };

        if self.config.has_section("output_pin extruder_fan") {
            let _ = self.exec_set_pin("extruder_fan", 0.0);
        }

        let mut came_from_warm_fallback = false;
        if can_try_warm {
            let t_warm = monotonic_sec();
            if motors_were_off {
                let restore_z = saved_z_opt.unwrap_or(home_start_z);
                let mut p = self.live_toolhead_position();
                p[2] = restore_z;
                if let Some(ref mut hw) = self.hw {
                    if let Some(ref mut th) = hw.toolhead {
                        th.set_position(p, "z")
                            .map_err(|e| GCodeError::new(e.to_string()))?;
                        let pt = th
                            .get_last_move_time()
                            .map_err(|e| GCodeError::new(e.to_string()))?;
                        let z_names: Vec<String> = th
                            .steppers
                            .iter()
                            .filter(|s| s.is_active_axis(b'z'))
                            .map(|s| s.name.clone())
                            .collect();
                        if !z_names.is_empty() {
                            let _ = th.stepper_enable.set_motors_enable(&z_names, pt, true);
                        }
                    }
                    hw.z_motors_lost_power = false;
                }
                self.gcode_move.position = p;
                self.gcode_move.gcode_position[2] = restore_z - self.gcode_move.homing_origin[2];
                if !self.gcode_move.homed_axes.contains('z') {
                    self.gcode_move.homed_axes.push('z');
                }
                if restore_z < home_start_z {
                    self.lift_z_to(home_start_z, 5.0)?;
                }
            } else {
                self.lift_z_to(home_start_z, 10.0)?;
            }

            if !self.gcode_move.homed_axes.contains('x')
                || !self.gcode_move.homed_axes.contains('y')
            {
                self.run_script("G28 X Y")?;
            }

            let mut tilt_ready = true;
            if has_z_tilt {
                if motors_were_off && was_trammed_off {
                    if let Some(ref mut hw) = self.hw {
                        if let Some(ref mut zt) = hw.z_tilt {
                            zt.applied = true;
                        }
                        hw.z_at_bottom_switch_plane = false;
                    }
                } else if !zt_already_applied {
                    let apply_res = {
                        let hw = self.hw.as_mut().unwrap();
                        let (Some(ref mut zt), Some(ref mut th)) =
                            (&mut hw.z_tilt, &mut hw.toolhead)
                        else {
                            return Err(GCodeError::new("[z_tilt] lost"));
                        };
                        let res = zt.apply_saved_with_status(th, saved_max, 5.0, true);
                        if res.is_ok() {
                            hw.z_at_bottom_switch_plane = false;
                            self.gcode_move.position = th.position();
                            self.gcode_move.gcode_position[2] =
                                self.gcode_move.position[2] - self.gcode_move.homing_origin[2];
                        }
                        res
                    };
                    match apply_res {
                        Ok(adj) => {
                            self.wait_moves()?;
                            self.respond_info(&format!(
                                "SMART_HOME_Z: applied saved Z tilt {:?}",
                                adj
                            ));
                        }
                        Err(e) => {
                            self.respond_info(&format!(
                                "SMART_HOME_Z: could not apply saved Z tilt ({}) -> falling back to full leveling",
                                e
                            ));
                            tilt_ready = false;
                        }
                    }
                }
            }

            if tilt_ready {
                self.move_xy_at_safe_z(cx, cy, home_start_z, 200.0)?;
                self.fast_approach_z(home_start_z, max_z_vel)?;
                let eff_drift_tol = explicit_drift_tol.unwrap_or(if was_at_bottom {
                    0.90
                } else if motors_were_off {
                    0.35
                } else {
                    0.50
                });
                let tap_res = if has_prtouch || self.is_all_mcus_simulated() {
                    self.run_prtouch_home_z_tap(
                        probe_spd,
                        lift_spd,
                        Some(samples.unwrap_or(1)),
                        None,
                        None,
                        None,
                        None,
                    )
                } else {
                    Ok(0.0)
                };

                match tap_res {
                    Ok(median_z) if median_z.abs() <= eff_drift_tol => {
                        self.move_z_to(home_start_z, 10.0)?;
                        if let Some(ref mut hw) = self.hw {
                            hw.z_cold_boot_verified = true;
                            hw.z_motors_lost_power = false;
                            hw.z_at_bottom_switch_plane = false;
                            hw.z_last_known_pos = Some(home_start_z);
                        }
                        self.respond_info(&format!(
                            "SMART_HOME_Z: warm fast-home complete (drift {:+.4} mm <= {:.3} mm, {:.2}s)",
                            median_z,
                            eff_drift_tol,
                            monotonic_sec() - t_warm
                        ));
                        return Ok(());
                    }
                    Ok(median_z) => {
                        self.respond_info(&format!(
                            "SMART_HOME_Z: warm tap drift {:+.4} mm exceeds {:.3} mm -> falling back to full KZ_ALIGN_BOTTOM + Z_TILT_ADJUST",
                            median_z, eff_drift_tol
                        ));
                    }
                    Err(err) => {
                        self.respond_info(&format!(
                            "SMART_HOME_Z: warm tap missed ({}) -> falling back to full KZ_ALIGN_BOTTOM + Z_TILT_ADJUST",
                            err
                        ));
                    }
                }
            }
            came_from_warm_fallback = true;
        }

        // Cold boot or Z/tilt drift fallback: establish optical bottom-switch reference,
        // fast-climb at `max_z_velocity`, tap Z, run `Z_TILT_ADJUST` (persisting cumulative
        // `run_total` to `hark_z_tilt.json`), and re-zero Z on the trammed bed.
        let t_cold = monotonic_sec();
        let already_at_bottom = !came_from_warm_fallback
            && !force_cold
            && self.hw.as_ref().is_some_and(|hw| {
                !hw.z_motors_lost_power
                    && hw.z_at_bottom_switch_plane
                    && hw.toolhead.as_ref().is_some_and(|th| th.homed_axes[2])
            });
        if has_z_align && !already_at_bottom {
            self.run_script("KZ_ALIGN_BOTTOM CONFIRM=1")?;
        }
        if !self.gcode_move.homed_axes.contains('x') || !self.gcode_move.homed_axes.contains('y') {
            self.run_script("G28 X Y")?;
        }
        if !self.gcode_move.homed_axes.contains('z') {
            // Non-`k2_z_align` configuration fallback
            self.run_script("G28 Z")?;
        }

        self.move_xy_at_safe_z(cx, cy, home_start_z, 200.0)?;
        self.fast_approach_z(home_start_z, max_z_vel)?;
        if has_prtouch || self.is_all_mcus_simulated() {
            self.run_prtouch_home_z_tap(probe_spd, lift_spd, samples, None, None, None, None)
                .map_err(GCodeError::new)?;
        }

        if has_z_tilt {
            self.exec_z_tilt_adjust()?;
            self.move_xy_at_safe_z(cx, cy, home_start_z, 200.0)?;
            self.fast_approach_z(home_start_z, max_z_vel)?;
            if has_prtouch || self.is_all_mcus_simulated() {
                self.run_prtouch_home_z_tap(probe_spd, lift_spd, samples, None, None, None, None)
                    .map_err(GCodeError::new)?;
            }
        }

        self.move_z_to(home_start_z, 10.0)?;
        if let Some(ref mut hw) = self.hw {
            hw.z_cold_boot_verified = true;
            hw.z_motors_lost_power = false;
            hw.z_at_bottom_switch_plane = false;
            hw.z_last_known_pos = Some(home_start_z);
        }
        self.respond_info(&format!(
            "SMART_HOME_Z: full reference + leveling complete ({:.2}s)",
            monotonic_sec() - t_cold
        ));
        Ok(())
    }

    fn lift_z_to(&mut self, z: f64, speed_mm_s: f64) -> Result<(), GCodeError> {
        let mut p = self.live_toolhead_position();
        if p[2] < z {
            p[2] = z;
            if let Some(ref mut hw) = self.hw {
                if let Some(ref mut th) = hw.toolhead {
                    th.move_to(p, speed_mm_s.max(1.0))
                        .map_err(|e| GCodeError::new(e.to_string()))?;
                }
            }
            self.gcode_move.position = p;
            self.gcode_move.gcode_position[2] = p[2] - self.gcode_move.homing_origin[2];
            self.wait_moves()?;
        }
        Ok(())
    }

    fn move_xy_at_safe_z(
        &mut self,
        x: f64,
        y: f64,
        safe_z: f64,
        speed_mm_s: f64,
    ) -> Result<(), GCodeError> {
        self.lift_z_to(safe_z, 5.0)?;
        let mut p = self.live_toolhead_position();
        p[0] = x;
        p[1] = y;
        if let Some(ref mut hw) = self.hw {
            if let Some(ref mut th) = hw.toolhead {
                th.move_to(p, speed_mm_s.max(1.0))
                    .map_err(|e| GCodeError::new(e.to_string()))?;
            }
        }
        self.gcode_move.position = p;
        self.gcode_move.gcode_position[0] = x - self.gcode_move.homing_origin[0];
        self.gcode_move.gcode_position[1] = y - self.gcode_move.homing_origin[1];
        self.wait_moves()?;
        Ok(())
    }

    fn dispatch_k2_driver_command(
        &mut self,
        cmd: &str,
        gcmd: &GCodeCommand,
    ) -> Result<(), GCodeError> {
        let bparams: BTreeMap<String, String> = gcmd
            .params
            .iter()
            .map(|(k, v)| (k.clone(), v.clone()))
            .collect();

        match cmd {
            "PRTOUCH_HOME_Z" => {
                let probe_spd = if gcmd.get_opt_str("PROBE_SPEED").is_some() {
                    let s = gcmd.get_f64("PROBE_SPEED")?;
                    if s <= 0.0 {
                        return Err(GCodeError::new("PROBE_SPEED must be > 0"));
                    }
                    Some(s)
                } else {
                    None
                };
                let lift_spd = if gcmd.get_opt_str("LIFT_SPEED").is_some() {
                    let s = gcmd.get_f64("LIFT_SPEED")?;
                    if s <= 0.0 {
                        return Err(GCodeError::new("LIFT_SPEED must be > 0"));
                    }
                    Some(s)
                } else {
                    None
                };
                let samples = gcmd
                    .get_opt_str("SAMPLES")
                    .map(|_| gcmd.get_int("SAMPLES").map(|v| v.max(1) as usize))
                    .transpose()?;
                let start_z = gcmd
                    .get_opt_str("START_Z")
                    .map(|_| gcmd.get_f64("START_Z"))
                    .transpose()?;
                let tol = gcmd
                    .get_opt_str("SAMPLES_TOLERANCE")
                    .map(|_| gcmd.get_f64("SAMPLES_TOLERANCE"))
                    .transpose()?;
                let max_t = gcmd
                    .get_opt_str("MAX_TOUCHES")
                    .map(|_| gcmd.get_int("MAX_TOUCHES").map(|v| v.max(0) as usize))
                    .transpose()?;
                let noisy = gcmd
                    .get_opt_str("ALLOWED_NOISY")
                    .map(|_| gcmd.get_int("ALLOWED_NOISY").map(|v| v.max(0) as usize))
                    .transpose()?;
                self.run_prtouch_home_z_tap(probe_spd, lift_spd, samples, start_z, tol, max_t, noisy)
                    .map(|_| ())
                    .map_err(GCodeError::new)
            }
            "PRTOUCH_SCRUB" => {
                let Some(mut prtouch) = self.hw.as_mut().and_then(|hw| hw.prtouch.take()) else {
                    return Err(GCodeError::new("[prtouch_mainline] is not configured"));
                };
                let min_t = gcmd
                    .get_opt_str("MIN_TEMP")
                    .map(|_| gcmd.get_f64("MIN_TEMP"))
                    .transpose()?;
                let passes = gcmd
                    .get_opt_str("MAX_PASSES")
                    .map(|_| gcmd.get_int("MAX_PASSES").map(|v| v.max(1) as usize))
                    .transpose()?;
                let y_ov = gcmd
                    .get_opt_str("Y")
                    .map(|_| gcmd.get_f64("Y"))
                    .transpose()?;
                let res = {
                    let mut backend = LivePrtouchBackend { host: self };
                    prtouch.scrub_nozzle(&mut backend, min_t, passes, y_ov)
                };
                if let Some(ref mut hw) = self.hw {
                    hw.prtouch = Some(prtouch);
                }
                let (_st, msgs) = res.map_err(GCodeError::new)?;
                for m in msgs {
                    self.respond_info(&m);
                }
                Ok(())
            }
            "PRTOUCH_READY" | "PRTOUCH_TEST" | "PRTOUCH_OPEN_BASELINE" => {
                let Some(ref hw) = self.hw else {
                    return Ok(());
                };
                if let Some(ref prt) = hw.prtouch {
                    self.respond_info(&format!("{}: {}", cmd, prt.get_status()));
                }
                Ok(())
            }
            "KZ_ALIGN_STATUS" => {
                if let Some(ref hw) = self.hw {
                    if let Some(ref za) = hw.z_align {
                        self.respond_info(&za.status_line());
                    }
                }
                Ok(())
            }
            "KZ_ALIGN_ABORT" => {
                let Some(mut za) = self.hw.as_mut().and_then(|hw| hw.z_align.take()) else {
                    return Err(GCodeError::new("[k2_z_align] is not configured"));
                };
                if let Some(ref hw) = self.hw {
                    hw.z_align_active_flag.store(false, Ordering::Release);
                    hw.z_align_abort_flag.store(true, Ordering::Release);
                }
                let res = {
                    let mut backend = LiveZAlignBackend { host: self };
                    za.abort(&mut backend)
                };
                if let Some(ref mut hw) = self.hw {
                    hw.z_align = Some(za);
                }
                let stopped = res.map_err(GCodeError::new)?;
                self.respond_info(if stopped {
                    "KZ_ALIGN_ABORT: force stop sent"
                } else {
                    "KZ_ALIGN_ABORT: not active"
                });
                Ok(())
            }
            "KZ_ALIGN_BOTTOM" => {
                let confirm = parse_confirm_flag(&bparams).map_err(GCodeError::new)?;
                let retries = gcmd
                    .get_opt_str("RETRIES")
                    .map(|_| gcmd.get_int("RETRIES").map(|v| v.clamp(1, 20) as usize))
                    .transpose()?;
                let tol = if gcmd.get_opt_str("RETRY_TOLERANCE").is_some() {
                    Some(gcmd.get_int("RETRY_TOLERANCE")?.max(1) as i32)
                } else if gcmd.get_opt_str("TOLERANCE").is_some() {
                    Some(gcmd.get_int("TOLERANCE")?.max(1) as i32)
                } else {
                    None
                };
                let Some(mut za) = self.hw.as_mut().and_then(|hw| hw.z_align.take()) else {
                    return Err(GCodeError::new("[k2_z_align] is not configured"));
                };
                if let Some(ref mut hw) = self.hw {
                    hw.z_align_abort_flag.store(false, Ordering::Release);
                    hw.z_align_active_flag.store(true, Ordering::Release);
                    if let Some(ref mut zt) = hw.z_tilt {
                        zt.applied = false;
                    }
                }
                let res = {
                    let mut backend = LiveZAlignBackend { host: self };
                    za.align_bottom(&mut backend, confirm, retries, tol)
                };
                if let Some(ref mut hw) = self.hw {
                    hw.z_align_active_flag.store(false, Ordering::Release);
                    hw.z_align = Some(za);
                }
                match res {
                    Ok(msgs) => {
                        let cur_z = self.live_toolhead_position()[2];
                        if let Some(ref mut hw) = self.hw {
                            hw.z_motors_lost_power = false;
                            hw.z_at_bottom_switch_plane = true;
                            hw.z_last_known_pos = Some(cur_z);
                        }
                        for m in msgs {
                            self.respond_info(&m);
                        }
                        Ok(())
                    }
                    Err(e) => {
                        if let Some(ref mut hw) = self.hw {
                            hw.z_cold_boot_verified = false;
                            hw.z_at_bottom_switch_plane = false;
                            hw.z_last_known_pos = None;
                        }
                        Err(GCodeError::new(e))
                    }
                }
            }
            "KZ_ALIGN_MEASURE" => {
                let confirm = parse_confirm_flag(&bparams).map_err(GCodeError::new)?;
                let start_z = gcmd
                    .get_opt_str("START")
                    .map(|_| gcmd.get_f64("START"))
                    .transpose()?;
                let speed = gcmd
                    .get_opt_str("SPEED")
                    .map(|_| gcmd.get_f64("SPEED"))
                    .transpose()?;
                let Some(mut za) = self.hw.as_mut().and_then(|hw| hw.z_align.take()) else {
                    return Err(GCodeError::new("[k2_z_align] is not configured"));
                };
                let res = {
                    let mut backend = LiveZAlignBackend { host: self };
                    za.measure_switches(&mut backend, confirm, start_z, speed)
                };
                if let Some(ref mut hw) = self.hw {
                    hw.z_align = Some(za);
                }
                let (_map, _endstop, summary) = res.map_err(GCodeError::new)?;
                self.respond_info(&summary);
                Ok(())
            }
            "Z_TILT_APPLY_SAVED" => {
                let max_lim = gcmd.get_f64_or("MAX", 2.0)?;
                let lift_spd = gcmd.get_f64_or("SPEED", 5.0)?;
                let adj = {
                    let Some(ref mut hw) = self.hw else {
                        return Err(GCodeError::new("hardware runtime not active"));
                    };
                    let (Some(ref mut zt), Some(ref mut th)) = (&mut hw.z_tilt, &mut hw.toolhead)
                    else {
                        return Err(GCodeError::new("[z_tilt] is not configured"));
                    };
                    let _ = hw.z_tilt_saved.as_ref().map(|s| s.has_saved());
                    let adj = zt
                        .apply_saved(th, max_lim, lift_spd)
                        .map_err(|e| GCodeError::new(e.to_string()))?;
                    hw.z_at_bottom_switch_plane = false;
                    self.gcode_move.position = th.position();
                    self.gcode_move.gcode_position[2] =
                        self.gcode_move.position[2] - self.gcode_move.homing_origin[2];
                    adj
                };
                self.wait_moves()?;
                self.respond_info(&format!("Applied saved Z tilt adjustments: {:?}", adj));
                Ok(())
            }
            "ACCELEROMETER_QUERY" => {
                let Some(mut lis) = self.hw.as_mut().and_then(|hw| hw.lis2dw.take()) else {
                    return Err(GCodeError::new("[lis2dw_k2] is not configured"));
                };
                let res = {
                    let mut backend = LiveLis2dwBackend::new(self);
                    lis.accelerometer_query(&mut backend)
                };
                if let Some(ref mut hw) = self.hw {
                    hw.lis2dw = Some(lis);
                }
                let (_xyz, msg) = res.map_err(GCodeError::new)?;
                self.respond_info(&msg);
                Ok(())
            }
            "TEST_RESONANCES" | "SHAPER_CALIBRATE" | "INPUTSHAPER" => {
                let axes: Vec<String> = if let Some(a) = gcmd
                    .get_opt_str("AXIS")
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                {
                    vec![a.to_ascii_uppercase()]
                } else if cmd == "TEST_RESONANCES" {
                    vec!["X".to_string()]
                } else {
                    vec!["X".to_string(), "Y".to_string()]
                };
                let mut axis_vecs = Vec::with_capacity(axes.len());
                for axis in axes {
                    let vec = parse_resonance_axis_unit_vec(&axis)?;
                    axis_vecs.push((axis, vec));
                }
                let cfg_f_min = self
                    .config
                    .get_f64_or("resonance_tester", "min_freq", 5.0)
                    .unwrap_or(5.0);
                let cfg_f_max = self
                    .config
                    .get_f64_or("resonance_tester", "max_freq", 133.33)
                    .unwrap_or(133.33);
                let cfg_aph = self
                    .config
                    .get_f64_or("resonance_tester", "accel_per_hz", 75.0)
                    .unwrap_or(75.0);
                let cfg_hps = self
                    .config
                    .get_f64_or("resonance_tester", "hz_per_sec", 1.0)
                    .unwrap_or(1.0);

                let freq_start = gcmd.get_f64_or("FREQ_START", cfg_f_min)?.max(1.0);
                let freq_end = gcmd.get_f64_or("FREQ_END", cfg_f_max)?;
                if freq_end <= freq_start {
                    return Err(GCodeError::new("FREQ_END must be > FREQ_START"));
                }
                let accel_per_hz = gcmd.get_f64_or("ACCEL_PER_HZ", cfg_aph)?.max(1.0);
                let mut hz_per_sec = gcmd.get_f64_or("HZ_PER_SEC", cfg_hps)?.max(0.1);
                if self.is_all_mcus_simulated() && gcmd.get_opt_str("HZ_PER_SEC").is_none() {
                    hz_per_sec = hz_per_sec.max(25.0);
                }
                let probe_pt = self.resolve_resonance_probe_point(gcmd.get_opt_str("POINT"))?;

                for (axis, (vx, vy)) in axis_vecs {
                    // 1. Move to probe point before starting accelerometer stream.
                    self.move_and_wait_resonance_point(probe_pt)?;

                    let Some(mut lis) = self.hw.as_mut().and_then(|hw| hw.lis2dw.take()) else {
                        return Err(GCodeError::new("[lis2dw_k2] is not configured"));
                    };
                    let start_res = {
                        let mut backend = LiveLis2dwBackend::new(self);
                        lis.start_measurements(&mut backend)
                    };
                    if let Err(err) = start_res {
                        if let Some(ref mut hw) = self.hw {
                            hw.lis2dw = Some(lis);
                        }
                        return Err(GCodeError::new(err));
                    }

                    // 2. Execute `resonance_tester.py` frequency-sweep vibration strokes + M400 wait!
                    let sweep_res = self.run_resonance_vibration_sweep(
                        probe_pt,
                        vx,
                        vy,
                        freq_start,
                        freq_end,
                        accel_per_hz,
                        hz_per_sec,
                    );

                    // 3. Always stop & collect accelerometer stream even if sweep was interrupted.
                    let finish_res = {
                        let mut backend = LiveLis2dwBackend::new(self);
                        lis.finish_measurements(&mut backend)
                    };
                    if let Some(ref mut hw) = self.hw {
                        hw.lis2dw = Some(lis);
                    }
                    sweep_res?;
                    let samples = finish_res.map_err(GCodeError::new)?;

                    if cmd != "TEST_RESONANCES" && samples.len() >= 16 {
                        let (fit, _, _) = calibrate_shaper_from_samples(
                            &axis,
                            &samples,
                            self.gcode_move.square_corner_velocity,
                            None,
                            None,
                            Some(0.1),
                        )
                        .map_err(GCodeError::new)?;
                        self.apply_calibrated_axis_shaper(
                            &axis,
                            &fit.recommended_shaper,
                            fit.recommended_freq_hz,
                        );
                        self.respond_info(&format!(
                            "Recommended shaper on {}: {} @ {:.1} Hz (max_accel <= {:.0} mm/s^2)",
                            axis, fit.recommended_shaper, fit.recommended_freq_hz, fit.max_accel
                        ));
                    } else {
                        self.respond_info(&format!(
                            "{} completed on axis {} ({} samples)",
                            cmd,
                            axis,
                            samples.len()
                        ));
                    }
                }
                Ok(())
            }
            "PA_LOG_START" => {
                if let Some(ref mut hw) = self.hw {
                    hw.pa_log.clear();
                }
                self.respond_info("PA pressure logger started");
                Ok(())
            }
            "PA_LOG_MARK" => {
                let label = gcmd.get_str_or("LABEL", "mark").to_string();
                let pt = self.live_toolhead_timing_and_pos(monotonic_sec()).0;
                if let Some(ref mut hw) = self.hw {
                    hw.pa_log.record_mark(pt, label);
                }
                Ok(())
            }
            "PA_LOG_STOP" => {
                self.respond_info("PA pressure logger stopped");
                Ok(())
            }
            "PA_CAL_ANALYZE" => {
                let Some(ref mut hw) = self.hw else {
                    return Err(GCodeError::new("hardware not initialized"));
                };
                let val = if let Some(dir_name) = gcmd.get_opt_str("NAME") {
                    hw.pa_log
                        .analyze_csv_dir(dir_name)
                        .map_err(GCodeError::new)?
                } else {
                    hw.pa_log.analyze_in_memory().map_err(GCodeError::new)?
                };
                self.respond_info(&format!("PA_CAL_ANALYZE: {}", val));
                Ok(())
            }
            "TEST_PRESSURE_ADVANCE" | "PA_CALIBRATE" | "PA_CAL_RUN" | "PA_CAL_STATIC"
            | "PA_GAUGE_SETUP" => {
                self.respond_info(&format!(
                    "{}: legacy Python-era command replaced by FILAMENT_CAL_CHUTE / SMART_PRIME_CAL MODE=chute_only",
                    cmd
                ));
                Ok(())
            }
            "NOZZLE_CAM_POWER_OFF" => {
                if let Some(ref hw) = self.hw {
                    if let Some(ref nc) = hw.nozzle_cam {
                        nc.power_off().map_err(GCodeError::new)?;
                    }
                }
                self.respond_info("Nozzle camera powered off");
                Ok(())
            }
            "NOZZLE_CAM_SNAPSHOT" => {
                let Some(mut nc) = self.hw.as_mut().and_then(|hw| hw.nozzle_cam.take()) else {
                    return Err(GCodeError::new("[k2_nozzle_cam] is not configured"));
                };
                let cur = self.live_toolhead_position();
                let bx = gcmd.get_f64_or("X", cur[0])?;
                let by = gcmd.get_f64_or("Y", cur[1])?;
                let bz = gcmd.get_f64_or("Z", nc.cfg.capture_z)?;
                let name = gcmd.get_str_or("NAME", "snapshot");
                let keep = gcmd.get_int_or("KEEP_ON", 0)? != 0;
                let exp = gcmd
                    .get_opt_str("EXPOSURE")
                    .map(|_| gcmd.get_int("EXPOSURE").map(|v| v as i32))
                    .transpose()?;
                let by_id = self
                    .hw
                    .as_ref()
                    .map(|h| h.nozzle_cam_by_id_dir.clone())
                    .unwrap_or_else(|| PathBuf::from("/dev/v4l/by-id"));
                let gpio_p = nc.cfg.gpio_value_path.clone();
                let (cam_x, cam_y) = nc.camera_nozzle_xy(bx, by);
                let _ = self.move_xy_at_safe_z(cam_x, cam_y, bz, 100.0);
                if (self.live_toolhead_position()[2] - bz).abs() > 0.02 {
                    let _ = self.run_script(&format!("G90\nG1 Z{bz:.3} F600\nM400"));
                }
                let mut src = V4l2NozzleCamSource {
                    gpio_value_path: gpio_p,
                    v4l_by_id_dir: by_id,
                    explicit_device: gcmd.get_opt_str("DEVICE").map(ToString::to_string),
                };
                let res = nc.snapshot(&mut src, bx, by, bz, name, keep, exp);
                if let Some(ref mut hw) = self.hw {
                    hw.nozzle_cam = Some(nc);
                }
                let (stats, path) = res.map_err(GCodeError::new)?;
                self.respond_info(&format!(
                    "Saved nozzle cam snapshot {} ({}x{})",
                    path.display(),
                    stats.width,
                    stats.height
                ));
                Ok(())
            }
            "NOZZLE_CAM_FOCUS_SWEEP"
            | "NOZZLE_CAM_CALIBRATE_OFFSET"
            | "NOZZLE_CAM_PA_CAL"
            | "NOZZLE_CAM_PA_FUSED"
            | "NOZZLE_CAM_FLOW_CAL" => {
                let Some(ref hw) = self.hw else {
                    return Err(GCodeError::new("hardware not initialized"));
                };
                if hw.nozzle_cam.is_none() {
                    return Err(GCodeError::new("[k2_nozzle_cam] is not configured"));
                }
                self.respond_info(&format!("{}: ready", cmd));
                Ok(())
            }
            "SMART_PRIME_PLAN" => self.exec_smart_prime_plan(gcmd),
            "SMART_PRIME_CAL" => self.exec_smart_prime_cal(gcmd),
            "POST_PRINT_SURFACE_AUDIT" => self.exec_post_print_surface_audit(gcmd),
            "EXTRUSION_HEALTH_STATUS" => {
                let Some(ref hw) = self.hw else {
                    return Err(GCodeError::new("hardware not initialized"));
                };
                self.respond_info(&hw.extrusion_health.format_status());
                Ok(())
            }
            "SET_EXTRUSION_HEALTH" => self.exec_set_extrusion_health(gcmd),
            "PRINT_MODEL_REPORT" => self.exec_print_model_report(gcmd),
            "MECHANICAL_HEALTH_CHECK" => self.exec_mechanical_health_check(gcmd),
            "MECHANICAL_HEALTH_STATUS" => {
                let Some(ref hw) = self.hw else {
                    return Err(GCodeError::new("hardware not initialized"));
                };
                self.respond_info(&hw.mech_health.format_status());
                Ok(())
            }
            "FOC_SERVO_AUTOTUNE" => self.exec_foc_servo_autotune(gcmd),
            "FOC_SERVO_STATUS" => {
                let Some(ref hw) = self.hw else {
                    return Err(GCodeError::new("hardware not initialized"));
                };
                self.respond_info(&hw.foc_autotune.format_status());
                Ok(())
            }
            "BELT_TENSION_STATUS" | "BELT_MDL_INFO" => {
                let Some(mut bt) = self.hw.as_mut().and_then(|hw| hw.belt_tension.take()) else {
                    return Err(GCodeError::new("[k2_belt_tension] is not configured"));
                };
                let res = {
                    let mut backend = LiveBeltTensionBackend { host: self };
                    bt.cmd_belt_tension_status(&mut backend)
                };
                if let Some(ref mut hw) = self.hw {
                    hw.belt_tension = Some(bt);
                }
                let lines = res.map_err(GCodeError::new)?;
                for l in lines {
                    self.respond_info(&l);
                }
                Ok(())
            }
            "BELT_TENSION" | "BELT_MDL_SET" => {
                let confirm = parse_confirm_flag(&bparams).map_err(GCodeError::new)?;
                let axes = parse_optional_axes(&bparams);
                let target_n = gcmd
                    .get_opt_str("TARGET")
                    .map(|_| gcmd.get_f64("TARGET"))
                    .transpose()?;
                let Some(mut bt) = self.hw.as_mut().and_then(|hw| hw.belt_tension.take()) else {
                    return Err(GCodeError::new("[k2_belt_tension] is not configured"));
                };
                let res = {
                    let mut backend = LiveBeltTensionBackend { host: self };
                    bt.auto_tension(&mut backend, &axes, target_n, confirm)
                };
                if let Some(ref mut hw) = self.hw {
                    hw.belt_tension = Some(bt);
                }
                let results = res.map_err(GCodeError::new)?;
                for (ax, t) in results {
                    self.respond_info(&format!("{} belt tensioned to {:.1} N", ax.label(), t));
                }
                Ok(())
            }
            "BELT_TENSION_MOVE" | "BELT_MDL_MOVE" => {
                let confirm = parse_confirm_flag(&bparams).map_err(GCodeError::new)?;
                let ax = BeltAxis::parse(gcmd.get_str("AXIS")?).map_err(GCodeError::new)?;
                let steps = gcmd.get_int("STEPS")?.max(0) as u32;
                let tighten = gcmd.get_int_or("DIR", 1)? != 0;
                let Some(mut bt) = self.hw.as_mut().and_then(|hw| hw.belt_tension.take()) else {
                    return Err(GCodeError::new("[k2_belt_tension] is not configured"));
                };
                let res = {
                    let mut backend = LiveBeltTensionBackend { host: self };
                    bt.cmd_belt_tension_move(&mut backend, ax, steps, tighten, confirm)
                };
                if let Some(ref mut hw) = self.hw {
                    hw.belt_tension = Some(bt);
                }
                let (_, _, msgs) = res.map_err(GCodeError::new)?;
                for m in msgs {
                    self.respond_info(&m);
                }
                Ok(())
            }
            "BELT_TENSION_CALIBRATE" | "BELT_MDL_CAL" => {
                let confirm = parse_confirm_flag(&bparams).map_err(GCodeError::new)?;
                let ax = BeltAxis::parse(gcmd.get_str("AXIS")?).map_err(GCodeError::new)?;
                let step_raw = gcmd.get_int("STEP")?;
                if !(0..=255).contains(&step_raw) {
                    return Err(GCodeError::new(format!(
                        "BELT_TENSION_CALIBRATE STEP={} out of range [0, 255]",
                        step_raw
                    )));
                }
                let step = step_raw as u8;
                let t_ov = gcmd
                    .get_opt_str("TENSION")
                    .map(|_| gcmd.get_f64("TENSION"))
                    .transpose()?;
                let Some(mut bt) = self.hw.as_mut().and_then(|hw| hw.belt_tension.take()) else {
                    return Err(GCodeError::new("[k2_belt_tension] is not configured"));
                };
                let res = {
                    let mut backend = LiveBeltTensionBackend { host: self };
                    bt.cmd_belt_tension_calibrate(&mut backend, ax, step, t_ov, confirm)
                };
                if let Some(ref mut hw) = self.hw {
                    hw.belt_tension = Some(bt);
                }
                let msg = res.map_err(GCodeError::new)?;
                self.respond_info(&msg);
                Ok(())
            }
            "SIDE_RFID_STATUS" | "SIDE_RFID_READ" => {
                let read_tag = cmd == "SIDE_RFID_READ";
                let Some(mut rfid) = self.hw.as_mut().and_then(|hw| hw.side_rfid.take()) else {
                    return Err(GCodeError::new("[k2_side_rfid] / [k2_motor_bus] is not configured"));
                };
                let res = {
                    let mut backend = LiveBeltTensionBackend { host: self };
                    rfid.read_status(&mut backend, read_tag)
                        .map(|st| rfid.describe(&st))
                };
                if let Some(ref mut hw) = self.hw {
                    hw.side_rfid = Some(rfid);
                }
                let msg = res.map_err(GCodeError::new)?;
                self.respond_info(&msg);
                Ok(())
            }
            _ => Err(GCodeError::new(format!("Unhandled K2 driver command {}", cmd))),
        }
    }

    fn compute_smart_prime_plan_from_state(
        &self,
        prime_tower: Option<(f64, f64, f64)>,
        soft_cap: f64,
        optical_requested: bool,
    ) -> SmartPrimePlan {
        let mut polys: Vec<Vec<[f64; 2]>> = Vec::new();
        if let Some(ref hw) = self.hw {
            if let Some(ref th) = hw.toolhead {
                for obj in &th.exclude_object.objects {
                    if th.exclude_object.excluded_objects.contains(&obj.name) {
                        continue;
                    }
                    if !obj.polygon.is_empty() {
                        polys.push(obj.polygon.clone());
                    } else if let Some(c) = obj.center {
                        polys.push(vec![c]);
                    }
                }
            }
        }

        let default_max = if self.gcode_move.axis_maximum[0] > 300.0 {
            345.0
        } else {
            255.0
        };
        let min_xy = self
            .config
            .get_f64_list("bed_mesh", "mesh_min")
            .unwrap_or_else(|_| vec![5.0, 5.0]);
        let max_xy = self
            .config
            .get_f64_list("bed_mesh", "mesh_max")
            .unwrap_or_else(|_| vec![default_max, default_max]);
        let p_cnt = self
            .config
            .get_int_list("bed_mesh", "probe_count")
            .unwrap_or_else(|_| vec![7, 7]);
        let cfg_x_cnt = p_cnt.first().copied().unwrap_or(7).max(3) as usize;
        let cfg_y_cnt = p_cnt.get(1).copied().unwrap_or(cfg_x_cnt as i64).max(3) as usize;
        let adaptive_margin = self
            .config
            .get_f64_or("bed_mesh", "adaptive_margin", 5.0)
            .unwrap_or(5.0);
        let purge_safe_y = self
            .suite
            .as_ref()
            .map(|s| s.cfs.cfg.purge_safe_y)
            .unwrap_or_else(|| {
                self.config
                    .get_f64_or(
                        "k2_cfs",
                        "purge_safe_y",
                        if default_max > 300.0 { 337.0 } else { 252.0 },
                    )
                    .unwrap_or(if default_max > 300.0 { 337.0 } else { 252.0 })
            });
        let cam_cfg = self
            .hw
            .as_ref()
            .and_then(|h| h.nozzle_cam.as_ref().map(|nc| &nc.cfg));

        plan_smart_prime_zone(
            &polys,
            prime_tower,
            (
                min_xy.first().copied().unwrap_or(5.0),
                min_xy.get(1).copied().unwrap_or(5.0),
            ),
            (
                max_xy.first().copied().unwrap_or(default_max),
                max_xy.get(1).copied().unwrap_or(default_max),
            ),
            (cfg_x_cnt, cfg_y_cnt),
            adaptive_margin,
            purge_safe_y,
            soft_cap,
            optical_requested,
            cam_cfg,
        )
    }

    /// `SMART_PRIME_PLAN`: Select an `ExcludeObject`-aware `42 x 16 mm` optical calibration strip
    /// on an unused bed margin and update `_MESH_ATTEMPT` `variable_area` so adaptive bed meshing
    /// covers `objects U prime_tower U smart_prime_zone`.
    fn exec_smart_prime_plan(&mut self, gcmd: &GCodeCommand) -> Result<(), GCodeError> {
        let tx = gcmd.get_f64_or("TOWER_X", 0.0)?;
        let ty = gcmd.get_f64_or("TOWER_Y", 0.0)?;
        let tw = gcmd.get_f64_or("TOWER_W", 0.0)?;
        let soft_cap = gcmd.get_f64_or("SOFT_CAP", 0.0)?.max(0.0);
        let mode = gcmd.get_str_or("MODE", "auto").trim().to_ascii_lowercase();
        let optical_requested =
            !matches!(mode.as_str(), "off" | "0" | "false" | "chute" | "chute_only");
        let tower = if tw > 0.0 { Some((tx, ty, tw)) } else { None };

        let plan = self.compute_smart_prime_plan_from_state(tower, soft_cap, optical_requested);

        if let Some(entry) = self.macros.get("_MESH_ATTEMPT") {
            let mut vars = entry.variables.lock().unwrap();
            if let Some(slot) = vars.iter_mut().find(|(k, _)| k == "area") {
                slot.1 = TemplateValue::Str(plan.mesh_area_arg.clone());
            }
            self.slow_telemetry_dirty.store(true, Ordering::Release);
        }

        if let Some(ref mut hw) = self.hw {
            if let Some(ref mut nc) = hw.nozzle_cam {
                nc.smart_prime_plan = Some(plan.clone());
            }
            hw.smart_prime_plan = Some(plan.clone());
        }

        if plan.optical {
            self.respond_info(&format!(
                "SmartPrime: planned Stage-2 optical zone [{:.1}..{:.1}, {:.1}..{:.1}] (mesh: {})",
                plan.zone_x0, plan.zone_x1, plan.zone_y0, plan.zone_y1, plan.mesh_area_arg
            ));
        } else {
            self.respond_info(&format!(
                "SmartPrime: Stage-1 chute calibration only ({})",
                plan.reason.as_deref().unwrap_or("optical disabled")
            ));
        }
        Ok(())
    }

    /// Execute the 9-segment zero-extra-waste Stage-1 chute staircase while streaming 56 ms
    /// PRTouch strain-gauge windows (`min_hold=50000, max_hold=100000` so pressure jumps never
    /// trigger bed-tap buffer freeze), returning `Ok(None)` in simulated-MCU mode.
    fn run_stage1_staircase_with_loadcell(
        &mut self,
        stair_plan: &StaircaseFlushPlan,
    ) -> Result<Option<StaircaseRheologyResult>, GCodeError> {
        self.wait_moves()?;

        let can_stream = !self.is_all_mcus_simulated()
            && self
                .hw
                .as_ref()
                .is_some_and(|h| h.prtouch.is_some() && h.prtouch_pres_mcu.is_some());

        if !can_stream {
            let mut script = String::with_capacity(stair_plan.segments.len() * 28 + 16);
            for seg in &stair_plan.segments {
                let feed = (seg.speed_mm_s * 60.0).round().max(6.0) as i32;
                script.push_str(&format!("G1 E{:.5} F{}\n", seg.length_mm, feed));
            }
            script.push_str("M400");
            self.run_script(&script)?;
            return Ok(None);
        }

        let Some(prtouch) = self.hw.as_mut().and_then(|h| h.prtouch.take()) else {
            return Ok(None);
        };
        let pres_mcu = self
            .hw
            .as_ref()
            .and_then(|h| h.prtouch_pres_mcu.clone())
            .unwrap();
        let pcfg = prtouch.cfg.clone();
        let pres_acq = (pres_mcu.mcu_freq() * 0.000_781_25) as u32;

        let start_window = |host: &mut GCodeHost| -> Result<(), String> {
            let mut backend = LivePrtouchBackend { host };
            // Disable on-MCU tap high-pass/triplet filters (`ned_tftr=0, ned_hftr=0, ned_lftr=0`,
            // matching `pa_pressure_log.py` / `prtouch_open/pres.py:start_streaming`) so steady-state
            // DC extrusion melt force plateaus are preserved rather than differentiated to zero.
            let _ = backend.start_prtouch_pres(StartPresParams {
                oid: pcfg.pres_oid,
                cfg_regs: pcfg.cfg_regs,
                acq_tick: pres_acq,
                ned_tftr: 0,
                ned_hftr: 0,
                ned_lftr: 0,
                min_hold: 50_000,
                max_hold: 100_000,
                add_hold: pcfg.add_hold,
                lmt_dead: 0,
            })?;
            Ok(())
        };

        let harvest_window =
            |host: &mut GCodeHost, prt: &PrtouchDriver, out: &mut Vec<(f64, f64)>| {
                let mut backend = LivePrtouchBackend { host };
                // `is_src=1` reads the raw 24-bit HX711/CS1237 `buf_data` ring directly (`~ -1.6M`
                // resting counts, ~200 counts RMS noise), bypassing `ftr_data` (`is_src=0`) which
                // scales new samples by `ned_lftr / 1000`.
                if let Ok(win) = prt.read_pressure_window(&mut backend, 1, 0) {
                    for (idx, (&tk, &val)) in win.ticks.iter().zip(win.values.iter()).enumerate() {
                        if idx > 0 && tk != 0 {
                            let pt = pres_mcu.clock_to_print_time(pres_mcu.clock32_to_clock64(tk));
                            out.push((pt, val as f64));
                        }
                    }
                }
                let _ = backend.stop_prtouch_pres(pcfg.pres_oid, 0);
            };

        let saved_stage1_accel = self.gcode_move.max_accel;
        let mut samples: Vec<(f64, f64)> = Vec::with_capacity(16 * 128);
        let mut streaming = false;
        let iq_rest_opt = self.read_motor_iq_amps("e");
        let mut iq_high_sample: Option<(f64, f64)> = None;

        let stream_res = (|| -> Result<Option<StaircaseRheologyResult>, GCodeError> {
            if saved_stage1_accel > 2000.0 {
                self.run_script("SET_VELOCITY_LIMIT ACCEL=2000")?;
            }

            // 1. Pre-flush baseline rest window (~0.35 s) for thermal drift subtraction
            if start_window(self).is_ok() {
                streaming = true;
                for _ in 0..6 {
                    std::thread::sleep(Duration::from_millis(58));
                    harvest_window(self, &prtouch, &mut samples);
                    streaming = false;
                    if start_window(self).is_ok() {
                        streaming = true;
                    }
                }
            }
            let rest_before = if samples.len() >= 4 {
                let mut ts: Vec<f64> = samples.iter().map(|s| s.0).collect();
                ts.sort_by(|a, b| a.total_cmp(b));
                Some((ts[0], *ts.last().unwrap()))
            } else {
                None
            };

            // 2. Anchor `print_time` 200 ms ahead and pre-generate all 9 staircase `queue_step`
            //    commands onto `nozzle_mcu`'s RT `SerialQueue` pacing thread (`flush_step_generation`)
            //    so synchronous `read_prtouch_pres` UART round-trips inside macros/SD prints can
            //    never starve step generation (`Stepper too far in past`).
            let mut t_cursor = if let Some(ref mut hw) = self.hw {
                if let Some(ref mut th) = hw.toolhead {
                    th.dwell(0.200).map_err(|e| GCodeError::new(e.to_string()))?
                } else {
                    0.0
                }
            } else {
                0.0
            };

            let mut windows = Vec::with_capacity(stair_plan.segments.len());
            let mut script = String::with_capacity(stair_plan.segments.len() * 32);
            let mut iq_probe_window: Option<(f64, f64, f64)> = None;
            for seg in &stair_plan.segments {
                let feed = (seg.speed_mm_s * 60.0).max(6.0);
                script.push_str(&format!("G1 E{:.5} F{:.3}\n", seg.length_mm, feed));
                if seg.label == "pulse_2" {
                    iq_probe_window = Some((
                        t_cursor + 0.50 * seg.duration_s,
                        t_cursor + 0.92 * seg.duration_s,
                        seg.flow_mm3_s,
                    ));
                }
                windows.push(StaircaseStepWindow {
                    label: seg.label.clone(),
                    flow_mm3_s: seg.flow_mm3_s,
                    t_start: t_cursor,
                    t_end: t_cursor + seg.duration_s,
                    is_step_pulse: seg.is_step_pulse,
                });
                t_cursor += seg.duration_s;
            }
            self.run_script(&script)?;

            let mut t_moves_end = t_cursor;
            if let Some(ref mut hw) = self.hw {
                if let Some(ref mut th) = hw.toolhead {
                    th.flush_step_generation()
                        .map_err(|e| GCodeError::new(e.to_string()))?;
                    t_moves_end = t_moves_end.max(th.need_flush_time);
                }
            }

            // 3. Harvest 58 ms HX711 windows through post-flush pressure relaxation
            let wall_deadline = monotonic_sec() + stair_plan.total_duration_s + 8.0;
            while monotonic_sec() < wall_deadline {
                if let Some(reason) = self.check_and_propagate_mcu_shutdown() {
                    return Err(GCodeError::new(reason));
                }
                std::thread::sleep(Duration::from_millis(58));
                if streaming {
                    harvest_window(self, &prtouch, &mut samples);
                    streaming = false;
                }
                let est_pt = pres_mcu.estimated_print_time(k2chelper::get_monotonic());
                if iq_high_sample.is_none() {
                    if let Some((t_p0, t_p1, q_probe)) = iq_probe_window {
                        if est_pt >= t_p0 && est_pt <= t_p1 {
                            if let Some(iq_val) = self.read_motor_iq_amps("e") {
                                iq_high_sample = Some((q_probe, iq_val));
                            }
                        }
                    }
                }
                if est_pt >= t_moves_end + 0.96 {
                    break;
                }
                if start_window(self).is_ok() {
                    streaming = true;
                }
            }

            let rest_after = Some((t_moves_end + 0.58, t_moves_end + 0.94));
            samples.sort_by(|a, b| a.0.total_cmp(&b.0));
            if samples.len() < 24 {
                return Ok(None);
            }
            Ok(Some(analyze_smart_staircase_samples(
                samples,
                windows,
                rest_before,
                rest_after,
            )))
        })();

        // Unconditionally release PRTouch pressure stream (`sta_swap=1`), restore driver & accel!
        {
            let mut backend = LivePrtouchBackend { host: self };
            let _ = backend.stop_prtouch_pres(pcfg.pres_oid, 1);
        }
        if let Some(ref mut hw) = self.hw {
            hw.prtouch = Some(prtouch);
        }
        if saved_stage1_accel > 2000.0 {
            let _ = self.run_script(&format!("SET_VELOCITY_LIMIT ACCEL={saved_stage1_accel:.0}"));
        }
        let res = stream_res?;
        if let (Some(ref s1), Some(ref mut hw)) = (&res, self.hw.as_mut()) {
            let foc_seed = match (iq_rest_opt, iq_high_sample) {
                (Some(r_iq), Some((q_hi, hi_iq))) => Some((r_iq, q_hi, hi_iq)),
                _ => None,
            };
            hw.extrusion_health.seed_from_stage1(s1, foc_seed);
        }
        self.wait_moves()?;
        Ok(res)
    }

    /// `SMART_PRIME_CAL`: 2-Stage Pre-Print Load-Cell + Nozzle-Camera Calibration:
    /// - Stage 1: Zero-extra-waste `90 mm` (`+ 5 mm` PRE) multi-rate staircase over the chute,
    ///   pre-powering nozzle camera `PF2` (`gpio162`) right before the `5.0 s` `M106 S255` blast.
    /// - Stage 2: 2-snapshot optical Flow+Z (Zone A) + Non-Linear PA & Flow-Droop (Zone B) strip
    ///   with automatic fallback to Stage-1 + `_CREALITY_PRIME_LINE` whenever unavailable.
    fn exec_smart_prime_cal(&mut self, gcmd: &GCodeCommand) -> Result<(), GCodeError> {
        let slot = gcmd.get_str_or("SLOT", "E").trim().to_ascii_uppercase();
        let material_arg_opt = gcmd
            .get_opt_str("MATERIAL")
            .map(|s| s.trim())
            .filter(|s| !s.is_empty())
            .map(ToString::to_string);
        let material_arg = material_arg_opt
            .clone()
            .unwrap_or_else(|| "PLA".to_string());
        let length_mm = gcmd.get_f64_or("LENGTH", 90.0)?.max(20.0);
        let pre_mm = gcmd.get_f64_or("PRE", 5.0)?.max(0.0);
        let fan_pwm = gcmd.get_int_or("FAN", 180)?.clamp(0, 255);
        let flow_cap = gcmd.get_f64_or("FLOW_CAP", 0.0)?.max(0.0);
        let mode = gcmd.get_str_or("MODE", "auto").trim().to_ascii_lowercase();
        let do_save = gcmd.get_int_or("SAVE", 1)? != 0;
        let force_cal = gcmd.get_int_or("FORCE", 0)? != 0 || mode == "always";
        let reuse_hours = gcmd.get_f64_or("REUSE_HOURS", 0.0)?.max(0.0);
        let auto_flow_cap = gcmd.get_int_or("AUTO_FLOW_CAP", 1)? != 0;
        let target_temp = gcmd.get_f64_or(
            "TEMP",
            self.hw
                .as_ref()
                .and_then(|h| h.heater_mgr.heaters.get("extruder"))
                .map(|eh| {
                    let (cur, tgt) = eh.get_temp();
                    if tgt > 0.0 { tgt } else { cur }
                })
                .unwrap_or(220.0),
        )?;
        let exposure = gcmd
            .get_opt_str("EXPOSURE")
            .map(|_| gcmd.get_int("EXPOSURE").map(|v| v as i32))
            .transpose()?;

        // Soft TPU/TPE fast bypass: gentle capped flush + standard prime line
        if flow_cap > 0.0 {
            self.run_script(&format!(
                "_CREALITY_FLUSH LENGTH={length_mm:.1} PRE={pre_mm:.1} FAN={fan_pwm} FAN_AFTER=0 SPEED={:.3}\n\
                 _CREALITY_PRIME_LINE FLOW={flow_cap:.1}",
                flow_cap / 2.405
            ))?;
            return Ok(());
        }

        let (nozzle_d, smooth_time, cfg_pa, cfg_exp, cfg_vc, cfg_droop) = self
            .hw
            .as_ref()
            .and_then(|h| h.toolhead.as_ref())
            .and_then(|th| th.extruder_cfg.as_ref())
            .map(|ec| {
                (
                    ec.nozzle_diameter,
                    ec.pressure_advance_smooth_time,
                    ec.pressure_advance,
                    ec.pa_exponent,
                    ec.pa_ref_velocity,
                    ec.flow_droop_beta,
                )
            })
            .unwrap_or((0.4, 0.04, 0.040, 1.0, 2.0, 0.0));

        let default_flow_for_material = |mat: &str| -> f64 {
            let m = mat.trim().to_ascii_uppercase();
            if m.starts_with("PETG")
                || m.starts_with("ABS")
                || m.starts_with("ASA")
                || m.starts_with("PA")
                || m.starts_with("PC")
            {
                0.95
            } else {
                0.98
            }
        };
        let mut prior = SmartPrimePrior {
            material: material_arg.clone(),
            nozzle_d,
            prior_flow_ratio: default_flow_for_material(&material_arg),
            prior_pa_k0: if cfg_pa > 0.004 { cfg_pa } else { 0.0 },
            prior_pa_exponent: if cfg_exp < 0.999 { cfg_exp } else { 0.0 },
            prior_pa_ref_vel: cfg_vc.max(0.5),
            prior_flow_droop: cfg_droop.max(0.0),
            prior_pa_scale: 0.0,
            cached_m221_pct: 0.0,
            cached_z_adj_mm: 0.0,
        };
        let now_unix = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_secs_f64())
            .unwrap_or(0.0);
        let mut slot_loaded = false;
        let mut material_matches = true;
        let mut fresh_optical_cached = false;
        let mut cached_max_clean_flow = 0.0_f64;
        if let Some(ref suite) = self.suite {
            if let Some(rec) = suite.cfs_slots.slots.get(&slot) {
                if rec.loaded {
                    slot_loaded = true;
                    let rec_mat = rec.material_type.trim();
                    if material_arg_opt.is_none() && !rec_mat.is_empty() {
                        prior.material = rec_mat.to_string();
                        prior.prior_flow_ratio = default_flow_for_material(rec_mat);
                    }
                    material_matches = match (&material_arg_opt, rec_mat) {
                        (Some(arg), rm) if !rm.is_empty() => arg.eq_ignore_ascii_case(rm),
                        _ => true,
                    };
                    let temp_matches = rec.smart_prime_temp <= 0.0
                        || (rec.smart_prime_temp - target_temp).abs() <= 8.0;
                    let nozzle_matches = rec.smart_prime_nozzle <= 0.0
                        || (rec.smart_prime_nozzle - nozzle_d).abs() <= 0.05;
                    let has_calibrated_prior =
                        rec.smart_prime_ts > 0.0 && material_matches && temp_matches && nozzle_matches;

                    if material_matches && rec.flow_ratio > 0.5 {
                        prior.prior_flow_ratio = rec.flow_ratio;
                    }
                    if has_calibrated_prior {
                        if rec.pressure_advance > 0.004 {
                            prior.prior_pa_k0 = rec.pressure_advance;
                        }
                        if rec.pa_exponent >= 0.45 {
                            prior.prior_pa_exponent = rec.pa_exponent;
                        }
                        if rec.pa_ref_velocity >= 0.5 {
                            prior.prior_pa_ref_vel = rec.pa_ref_velocity;
                        }
                        if rec.flow_droop > 0.0 {
                            prior.prior_flow_droop = rec.flow_droop;
                        }
                        if rec.pa_scale > 0.25 {
                            prior.prior_pa_scale = rec.pa_scale;
                        }
                        if rec.max_clean_flow > 2.0 {
                            cached_max_clean_flow = rec.max_clean_flow;
                        }
                    } else {
                        // Fresh or invalidated slot: never carry stale PA / droop / scale priors
                        // from a prior spool or uncalibrated stock profile into EMA learning.
                        prior.prior_pa_k0 = 0.0;
                        prior.prior_pa_exponent = 0.0;
                        prior.prior_flow_droop = 0.0;
                        prior.prior_pa_scale = 0.0;
                    }
                    if !force_cal
                        && reuse_hours > 0.0
                        && has_calibrated_prior
                        && now_unix >= rec.smart_prime_ts
                        && (now_unix - rec.smart_prime_ts) <= reuse_hours * 3600.0
                        && rec.flow_ratio > 0.5
                        && rec.pressure_advance > 0.004
                    {
                        fresh_optical_cached = true;
                        // Preserve calibrated Zone-A relative M221 & Z_ADJUST across `< reuse_hours`
                        // cached prints (falling back to learned flow vs material nominal if older
                        // `hark_cfs_slots.json` predates `smart_prime_m221_pct`).
                        prior.cached_m221_pct = if rec.smart_prime_m221_pct > 1.0 {
                            rec.smart_prime_m221_pct.clamp(90.0, 110.0)
                        } else {
                            let nom = default_flow_for_material(&prior.material).max(0.5);
                            (100.0 * (rec.flow_ratio / nom)).clamp(90.0, 110.0)
                        };
                        prior.cached_z_adj_mm = rec.smart_prime_z_adj.clamp(-0.035, 0.035);
                    }
                }
            }
        }

        let now_mono = monotonic_sec();
        if !force_cal
            && reuse_hours > 0.0
            && slot_loaded
            && material_matches
            && !fresh_optical_cached
        {
            if let Some((cal_m, cal_t, cal_nd, cal_mat)) = self
                .hw
                .as_ref()
                .and_then(|h| h.slot_optical_cal_mono.get(&slot))
            {
                if now_mono >= *cal_m
                    && (now_mono - *cal_m) <= reuse_hours * 3600.0
                    && (*cal_t - target_temp).abs() <= 8.0
                    && (*cal_nd - nozzle_d).abs() <= 0.05
                    && (cal_mat.is_empty() || cal_mat.eq_ignore_ascii_case(&prior.material))
                {
                    fresh_optical_cached = true;
                }
            }
        }

        let optical_requested = !fresh_optical_cached
            && !matches!(mode.as_str(), "off" | "0" | "false" | "chute" | "chute_only");
        if fresh_optical_cached {
            self.respond_info(&format!(
                "SmartPrime: slot {} optical profile is fresh (< {:.1}h at {:.0}C, {:.2}mm nozzle); running Stage-1 chute rheology + fast prime line",
                slot, reuse_hours, target_temp, nozzle_d
            ));
        }
        let plan = self
            .hw
            .as_ref()
            .and_then(|h| h.smart_prime_plan.clone())
            .unwrap_or_else(|| {
                self.compute_smart_prime_plan_from_state(None, flow_cap, optical_requested)
            });
        let want_optical = optical_requested
            && plan.optical
            && self.hw.as_ref().is_some_and(|h| h.nozzle_cam.is_some());

        // ---- Stage 1: Instrumented Chute Staircase + Pre-Powered Camera Snap-Off ----
        self.run_script("CFS_PURGE_POSITION CONFIRM=1\nM83")?;
        if fan_pwm > 0 {
            self.run_script(&format!("M106 S{}", fan_pwm))?;
        }
        let stair_plan = build_smart_staircase_plan(length_mm, pre_mm, nozzle_d, 0.0);
        let stage1_res = self.run_stage1_staircase_with_loadcell(&stair_plan)?;

        // Pre-power nozzle camera `PF2` (`gpio162`) right before the 5 s `M106 S255` blast
        // so USB enumeration + auto-exposure settle with 0.0 s added wait!
        let mut prewarmed_cam = false;
        if want_optical {
            if let Some(gpio_p) = self
                .hw
                .as_ref()
                .and_then(|h| h.nozzle_cam.as_ref())
                .map(|nc| nc.cfg.gpio_value_path.clone())
            {
                if gpio_p.exists() && NozzleCamPower::turn_on(&gpio_p, true).is_ok() {
                    prewarmed_cam = true;
                }
            }
        }

        let orig_accel = self.gcode_move.max_accel;
        let orig_scv = self.gcode_move.square_corner_velocity;
        let orig_mcr = self.gcode_move.minimum_cruise_ratio;
        let orig_shaper = self
            .hw
            .as_ref()
            .and_then(|h| h.toolhead.as_ref())
            .map(|th| th.input_shaper.clone());

        let mut strip_printed = false;
        let mut zone_a_z_applied = false;
        let post_flush_res = (|| -> Result<
            (Option<k2vision::smart_prime::SmartFlowFrameResult>, Option<k2vision::smart_prime::SmartPaFrameResult>),
            GCodeError,
        > {
            // Standard 5.0 s snap-off blast + 2.0 mm retract + nozzle wipe
            self.run_script("M106 S255\nG4 P5000\nG1 E-2.0 F1800\nM400\nM106 S0\nNOZZLE_WIPE CONFIRM=1")?;

            if let Some(ref s1) = stage1_res {
                if s1.wet_filament_warning {
                    self.respond_info(&format!(
                        "SmartPrime: wet filament warning ({} steam-pop pressure drops detected over chute)",
                        s1.moisture_pop_count
                    ));
                }
                let mut applied_dynamic_cap: Option<f64> = None;
                if let Some(ceil) = s1.melt_ceiling_mm3_s {
                    self.run_script(&format!("SET_MAX_FLOW FLOW={:.2}", ceil))?;
                    applied_dynamic_cap = Some(ceil);
                    self.respond_info(&format!(
                        "SmartPrime: load-cell slip/melt ceiling -> SET_MAX_FLOW FLOW={:.1} mm^3/s",
                        ceil
                    ));
                } else if auto_flow_cap {
                    if let Some(knee) = s1.cold_core_knee_mm3_s {
                        let ff_on = self
                            .hw
                            .as_ref()
                            .and_then(|h| h.heater_mgr.heaters.get("extruder"))
                            .is_some_and(|eh| eh.flow_feedforward_config().gain_pwm_per_mm3_s > 0.0);
                        // Predictive hotend thermal feedforward lifts sustainable melt capacity ~15%
                        // above the un-preheated staircase cold-core knee.
                        let cap = ((if ff_on { 1.15 } else { 0.95 }) * knee).max(4.0);
                        self.run_script(&format!("SET_MAX_FLOW FLOW={:.2}", cap))?;
                        applied_dynamic_cap = Some(cap);
                        self.respond_info(&format!(
                            "SmartPrime: cold-core melt knee at {:.1} mm^3/s -> SET_MAX_FLOW FLOW={:.1} mm^3/s (thermal_ff={})",
                            knee, cap, ff_on
                        ));
                    } else if fresh_optical_cached
                        && cached_max_clean_flow > 2.0
                        && cached_max_clean_flow < 20.0
                    {
                        let ff_on = self
                            .hw
                            .as_ref()
                            .and_then(|h| h.heater_mgr.heaters.get("extruder"))
                            .is_some_and(|eh| eh.flow_feedforward_config().gain_pwm_per_mm3_s > 0.0);
                        let cap = ((if ff_on { 1.15 } else { 0.95 }) * cached_max_clean_flow).max(4.0);
                        self.run_script(&format!("SET_MAX_FLOW FLOW={:.2}", cap))?;
                        applied_dynamic_cap = Some(cap);
                        self.respond_info(&format!(
                            "SmartPrime: cached slot melt knee at {:.1} mm^3/s -> SET_MAX_FLOW FLOW={:.1} mm^3/s (thermal_ff={})",
                            cached_max_clean_flow, cap, ff_on
                        ));
                    }
                }
                if s1.ok {
                    let total_n: usize = s1.steps.iter().map(|st| st.sample_count).sum();
                    let step_diag: Vec<String> = s1
                        .steps
                        .iter()
                        .map(|st| {
                            format!(
                                "{}@{:.1}:{:.0}{}",
                                st.label,
                                st.flow_mm3_s,
                                st.steady_force,
                                st.tau_s.map(|t| format!("({t:.3}s)")).unwrap_or_default()
                            )
                        })
                        .collect();
                    self.respond_info(&format!(
                        "SmartPrime Stage 1: chute_k0={:.4}s tau_decay={:?}s ve_w={:.3} ve_st={:?}s ve_lead={:+.4}s n={:.3} R^2={:.3} max_clean_Q={:.1} mm^3/s knee={:?} ({} samples; steps=[{}])",
                        s1.chute_pa_k0,
                        s1.tau_decay_s,
                        s1.ve_slow_weight,
                        s1.ve_slow_smooth_s,
                        s1.ve_lead_s,
                        s1.pa_exponent,
                        s1.r_squared,
                        s1.max_clean_flow_mm3_s,
                        s1.cold_core_knee_mm3_s.or(applied_dynamic_cap),
                        total_n,
                        step_diag.join(", ")
                    ));
                } else if let Some(ref reason) = s1.reason {
                    let step_diag: Vec<String> = s1
                        .steps
                        .iter()
                        .map(|st| {
                            format!(
                                "{}@{:.1}:n={},f={:.0}{}",
                                st.label,
                                st.flow_mm3_s,
                                st.sample_count,
                                st.steady_force,
                                if st.step_released { "(rel)" } else { "" }
                            )
                        })
                        .collect();
                    self.respond_info(&format!(
                        "SmartPrime Stage 1 fallback: {reason} (noise={:.0}, steps=[{}])",
                        s1.noise_counts,
                        step_diag.join(", ")
                    ));
                }
            }

            if !want_optical {
                return Ok((None, None));
            }

            let explicit_dev = gcmd.get_opt_str("DEVICE").map(ToString::to_string);
            let by_id_dir = self
                .hw
                .as_ref()
                .map(|h| h.nozzle_cam_by_id_dir.clone())
                .unwrap_or_else(|| PathBuf::from("/dev/v4l/by-id"));
            let cam_ready = explicit_dev.is_some()
                || (!self.is_all_mcus_simulated()
                    && wait_for_sub_camera(&by_id_dir, Duration::from_millis(900)).is_ok());

            if !cam_ready {
                self.respond_info(
                    "SmartPrime: nozzle camera did not enumerate; falling back to Stage-1 rheology + prime line",
                );
                return Ok((None, None));
            }

            let (cam_ppm, cam_flip_y, cam_z, gpio_p) = {
                let nc = self.hw.as_ref().unwrap().nozzle_cam.as_ref().unwrap();
                (
                    nc.cfg.px_per_mm,
                    nc.cfg.flip_y,
                    nc.cfg.capture_z,
                    nc.cfg.gpio_value_path.clone(),
                )
            };

            let stage1_probe = fuse_smart_prime_results(&prior, stage1_res.as_ref(), None, None);
            let max_clean_q = stage1_res
                .as_ref()
                .filter(|s| s.ok)
                .map(|s| s.max_clean_flow_mm3_s);
            let flow_cfg =
                SmartFlowFrameConfig::for_nozzle_and_prior(nozzle_d, prior.prior_flow_ratio, cam_ppm);
            let mut pa_cfg = SmartPaFrameConfig::for_prior(
                stage1_probe.applied_pa_k0,
                stage1_probe.applied_pa_exponent,
                stage1_probe.applied_pa_ref_vel,
                nozzle_d,
                max_clean_q,
                cam_ppm,
                cam_flip_y,
            );

            self.run_script("SET_VELOCITY_LIMIT ACCEL=5000 SQUARE_CORNER_VELOCITY=2.0 MINIMUM_CRUISE_RATIO=0.0")?;
            if orig_shaper.is_some() {
                self.run_script("SET_INPUT_SHAPER SHAPER_FREQ_X=0 SHAPER_FREQ_Y=0")?;
            }

            // Stage 2A: Print Zone A -> immediately capture & analyze Flow + First-Layer Z while
            // keeping `PF2` powered ON so Zone B prints with calibrated Flow, Z-height, and px/mm!
            let gcode_a = build_smart_prime_zone_a_gcode(plan.zone_a_center, &flow_cfg);
            self.run_script(&gcode_a.join("\n"))?;
            self.run_script("M400")?;
            strip_printed = true;

            let mut src = V4l2NozzleCamSource {
                gpio_value_path: gpio_p,
                v4l_by_id_dir: by_id_dir,
                explicit_device: explicit_dev,
            };
            let flow_cap_res = {
                let Some(mut nc) = self.hw.as_mut().and_then(|h| h.nozzle_cam.take()) else {
                    return Ok((None, None));
                };
                let res = nc.capture_and_analyze_smart_flow_with_move(
                    &mut src,
                    plan.zone_a_center,
                    &flow_cfg,
                    Some(cam_z),
                    exposure,
                    prewarmed_cam,
                    true, // keep PF2 powered ON across Zone B print & capture
                    |cx, cy, cz| -> Result<(), String> {
                        self.move_xy_at_safe_z(cx, cy, cz, 180.0)
                            .map_err(|e| e.0)?;
                        if (self.live_toolhead_position()[2] - cz).abs() > 0.02 {
                            self.run_script(&format!("G90\nG1 Z{cz:.3} F600"))
                                .map_err(|e| e.0)?;
                        }
                        self.wait_moves().map_err(|e| e.0)
                    },
                );
                if let Some(ref mut hw) = self.hw {
                    hw.nozzle_cam = Some(nc);
                }
                res
            };
            let f_res = match flow_cap_res {
                Ok(res) => res,
                Err(err) => {
                    self.respond_info(&format!(
                        "SmartPrime: Zone A optical capture failed ({err}); using Stage-1 rheology"
                    ));
                    return Ok((None, None));
                }
            };

            let mut flow_for_b = prior.prior_flow_ratio;
            if f_res.ok && f_res.confidence >= 0.45 {
                flow_for_b = f_res.best_flow_ratio.clamp(0.75, 1.25);
                if (20.0..=120.0).contains(&f_res.px_per_mm) {
                    pa_cfg.nominal_px_per_mm = f_res.px_per_mm;
                }
                let z_adj_a = if f_res.confidence >= 0.50 {
                    (f_res.recommended_z_adjust_mm.clamp(-0.035, 0.035) * 10_000.0).round()
                        / 10_000.0
                } else {
                    0.0
                };
                if z_adj_a.abs() >= 0.003 {
                    self.run_script(&format!(
                        "SET_GCODE_OFFSET Z_ADJUST={z_adj_a:.4} MOVE=0"
                    ))?;
                    zone_a_z_applied = true;
                }
                self.respond_info(&format!(
                    "SmartPrime Zone A: flow={flow_for_b:.4} Z_err={:+.3}mm Z_adjust={z_adj_a:+.4}mm ppm={:.2} -> printing Zone B at ACCEL={:.0}",
                    f_res.est_z_error_mm,
                    pa_cfg.nominal_px_per_mm,
                    pa_cfg.accel_mm_s2
                ));
            }

            // Stage 2B: Print 4-pair laminar Zone B at calibrated Flow & Z-height, then image Zone B!
            self.run_script(&format!(
                "SET_VELOCITY_LIMIT ACCEL={:.0} SQUARE_CORNER_VELOCITY=2.0 MINIMUM_CRUISE_RATIO=0.0",
                pa_cfg.accel_mm_s2
            ))?;
            let gcode_b = build_smart_prime_zone_b_gcode(
                plan.zone_b_center,
                &pa_cfg,
                nozzle_d,
                flow_for_b,
                smooth_time,
            );
            self.run_script(&gcode_b.join("\n"))?;
            self.run_script("M400")?;

            let pa_cap_res = {
                let Some(mut nc) = self.hw.as_mut().and_then(|h| h.nozzle_cam.take()) else {
                    return Ok((Some(f_res), None));
                };
                let res = nc.capture_and_analyze_smart_pa_with_move(
                    &mut src,
                    plan.zone_b_center,
                    &pa_cfg,
                    Some(cam_z),
                    exposure,
                    false, // release PF2 power after Zone B capture
                    |cx, cy, cz| -> Result<(), String> {
                        self.move_xy_at_safe_z(cx, cy, cz, 180.0)
                            .map_err(|e| e.0)?;
                        if (self.live_toolhead_position()[2] - cz).abs() > 0.02 {
                            self.run_script(&format!("G90\nG1 Z{cz:.3} F600"))
                                .map_err(|e| e.0)?;
                        }
                        self.wait_moves().map_err(|e| e.0)
                    },
                );
                if let Some(ref mut hw) = self.hw {
                    hw.nozzle_cam = Some(nc);
                }
                res
            };
            match pa_cap_res {
                Ok(p_res) => Ok((Some(f_res), Some(p_res))),
                Err(err) => {
                    self.respond_info(&format!(
                        "SmartPrime: Zone B optical capture failed ({err}); keeping Zone A Flow+Z and Stage-1 PA"
                    ));
                    Ok((Some(f_res), None))
                }
            }
        })();

        // Unconditionally power OFF nozzle camera `PF2` and restore Input Shaper + velocity limits!
        if let Some(ref hw) = self.hw {
            if let Some(ref nc) = hw.nozzle_cam {
                let _ = nc.power_off();
            }
        }
        if let Some(sh) = orig_shaper {
            if let Some(ref mut hw) = self.hw {
                if let Some(ref mut th) = hw.toolhead {
                    let _ = th.set_input_shaper(sh);
                }
            }
        }
        let _ = self.run_script(&format!(
            "M106 S0\nSET_VELOCITY_LIMIT ACCEL={orig_accel:.0} SQUARE_CORNER_VELOCITY={orig_scv:.2} MINIMUM_CRUISE_RATIO={orig_mcr:.2}"
        ));

        let (s2_flow, s2_pa) = post_flush_res?;
        // When `fresh_optical_cached` reused a recent down-facing camera profile (`REUSE_HOURS`),
        // keep the cached optical `(PA, n, vc, flow_droop, flow_ratio)` intact instead of
        // overwriting them with Stage-1 free-air chute `chute_pa_k0 * pa_scale`.
        let stage1_for_pa = if fresh_optical_cached && s2_flow.is_none() && s2_pa.is_none() {
            None
        } else {
            stage1_res.as_ref()
        };
        let mut summary =
            fuse_smart_prime_results(&prior, stage1_for_pa, s2_flow.as_ref(), s2_pa.as_ref());
        if let Some(ref s1) = stage1_res {
            if s1.ok {
                summary.stage1_ok = true;
                summary.apply_stage1_viscoelastic(s1);
            }
        }

        if let Some(ref mut hw) = self.hw {
            if let Some(ref mut nc) = hw.nozzle_cam {
                nc.last_smart_prime = Some(summary.clone());
            }
            if summary.optical_used && !slot.is_empty() {
                hw.slot_optical_cal_mono.insert(
                    slot.clone(),
                    (monotonic_sec(), target_temp, nozzle_d, prior.material.clone()),
                );
            }
            hw.extrusion_health
                .sync_active_pa_exponent(summary.applied_pa_exponent);
            hw.last_smart_prime = Some(summary.clone());
        }

        // Apply fused non-linear PA (+ Stage-1 2-state viscoelastic melt parameters), high-flow droop,
        // relative M221, and damped Z_ADJUST:
        let pa_cmd = if summary.stage1_ok {
            format!(
                "SET_PRESSURE_ADVANCE ADVANCE={:.4} SMOOTH_TIME={:.3} EXPONENT={:.3} REF_VELOCITY={:.3} SLOW_SMOOTH_TIME={:.3} SLOW_WEIGHT={:.3} VE_LEAD={:.4}",
                summary.applied_pa_k0,
                smooth_time,
                summary.applied_pa_exponent,
                summary.applied_pa_ref_vel,
                summary.applied_ve_slow_smooth_s,
                summary.applied_ve_slow_weight,
                summary.applied_ve_lead_s
            )
        } else {
            format!(
                "SET_PRESSURE_ADVANCE ADVANCE={:.4} SMOOTH_TIME={:.3} EXPONENT={:.3} REF_VELOCITY={:.3}",
                summary.applied_pa_k0,
                smooth_time,
                summary.applied_pa_exponent,
                summary.applied_pa_ref_vel
            )
        };
        self.run_script(&format!(
            "{pa_cmd}\nSET_FLOW_DROOP BETA={:.7}",
            summary.applied_flow_droop_beta
        ))?;

        if (summary.active_m221_pct - 100.0).abs() >= 0.4 {
            self.run_script(&format!("M221 S{:.1}", summary.active_m221_pct))?;
        }
        if !zone_a_z_applied && summary.z_adjust_mm.abs() >= 0.003 {
            self.run_script(&format!(
                "SET_GCODE_OFFSET Z_ADJUST={:.4} MOVE=0",
                summary.z_adjust_mm
            ))?;
        }

        if do_save
            && !slot.is_empty()
            && slot_loaded
            && self.suite.is_some()
            && (summary.stage1_ok || summary.optical_used)
        {
            if !material_matches {
                self.respond_info(&format!(
                    "SmartPrime: slot {slot} material does not match print MATERIAL={}; applied calibration for this print without overwriting slot {slot}",
                    prior.material
                ));
            } else {
                let max_q_save = stage1_res
                    .as_ref()
                    .and_then(|s| {
                        s.melt_ceiling_mm3_s.or(s.cold_core_knee_mm3_s).or_else(|| {
                            // Never overwrite a lower real cached cold-core knee with `24.0` when
                            // a `< reuse_hours` cached Stage-1 staircase reported `knee=None`!
                            if s.ok
                                && s.max_clean_flow_mm3_s > 0.0
                                && !(fresh_optical_cached
                                    && cached_max_clean_flow > 2.0
                                    && cached_max_clean_flow < s.max_clean_flow_mm3_s)
                            {
                                Some(s.max_clean_flow_mm3_s)
                            } else {
                                None
                            }
                        })
                    })
                    .unwrap_or(0.0);
                let mut slot_cmd = if fresh_optical_cached && !summary.optical_used {
                    format!("CFS_SLOT_SET SLOT={slot}")
                } else {
                    format!(
                        "CFS_SLOT_SET SLOT={} PA={:.4} FLOW={:.4} PA_EXP={:.3} PA_VC={:.3} FLOW_DROOP={:.7} PA_SCALE={:.3}",
                        slot,
                        summary.learned_pa_k0,
                        summary.learned_flow_ratio,
                        summary.learned_pa_exponent,
                        summary.applied_pa_ref_vel,
                        summary.learned_flow_droop_beta,
                        summary.learned_pa_scale
                    )
                };
                if max_q_save > 0.0 {
                    slot_cmd.push_str(&format!(" MAX_FLOW={max_q_save:.2}"));
                }
                if summary.optical_used && now_unix > 0.0 {
                    slot_cmd.push_str(&format!(
                        " CAL_TS={now_unix:.0} CAL_TEMP={target_temp:.1} CAL_NOZZLE={nozzle_d:.3} M221={:.1} Z_ADJ={:.4}",
                        summary.active_m221_pct, summary.z_adjust_mm
                    ));
                }
                if slot_cmd.contains('=') && slot_cmd != format!("CFS_SLOT_SET SLOT={slot}") {
                    let _ = self.run_script(&slot_cmd);
                }
            }
        }

        self.respond_info(&format!(
            "SmartPrime complete (optical={}): PA k0={:.4}s n={:.3} vc={:.2} ve_w={:.3} ve_lead={:+.4}s droop={:.6} M221={:.1}% (flow={:.3}) Z_adj={:+.3}mm",
            summary.optical_used,
            summary.applied_pa_k0,
            summary.applied_pa_exponent,
            summary.applied_pa_ref_vel,
            summary.applied_ve_slow_weight,
            summary.applied_ve_lead_s,
            summary.applied_flow_droop_beta,
            summary.active_m221_pct,
            summary.measured_flow_ratio,
            summary.z_adjust_mm
        ));

        let run_prime_line =
            gcmd.get_int_or("PRIME_LINE", if mode == "chute_only" { 0 } else { 1 })? != 0;
        if run_prime_line {
            let prime_recover =
                crate::k2_drivers::smart_prime_post_camera_prime_mm(nozzle_d, strip_printed);
            let active_cap = self
                .hw
                .as_ref()
                .and_then(|h| h.toolhead.as_ref())
                .and_then(|th| th.extruder_cfg.as_ref())
                .map(|ec| ec.max_flow)
                .unwrap_or(0.0);
            let mut prime_flow = (12.0 * (nozzle_d / 0.4).clamp(1.0, 1.5)).min(18.0);
            if active_cap > 1.0 {
                prime_flow = prime_flow.min(0.85 * active_cap).max(4.0);
            }
            if self.commands.contains_key("_CREALITY_PRIME_LINE") {
                self.run_script(&format!(
                    "_CREALITY_PRIME_LINE PRIME={prime_recover:.2} FLOW={prime_flow:.1}"
                ))?;
            } else {
                let pre_takeup = (prime_recover - 0.8).max(0.0);
                let tip_tack = prime_recover.min(0.8);
                let f_anchor = ((prime_flow / 1.2) * 60.0).max(300.0);
                self.run_script(&format!(
                    "G90\nM83\nG1 Z3.0 F600\nG1 X105.0 Y-1.0 F30000\n\
                     G1 E{pre_takeup:.3} F1200\nG1 Z0.3 F1200\nG1 E{tip_tack:.3} F300\n\
                     G1 X130.0 E9.0 F{f_anchor:.0}\nG91\nG1 X1.0 Z-0.3\nG1 X4.0\n\
                     G1 Z1.0 F600\nG90\nG92 E0"
                ))?;
            }
        }

        Ok(())
    }

    /// Read any closed-loop FOC 32-bit float register (`GET_POSITION=0x05`, `GET_SPEED=0x06`,
    /// `GET_ID=0x07`, `GET_IQ=0x08`) for `"x"`, `"y"`, `"z"`, `"z1"`, or `"e"` without lookahead flush.
    fn read_motor_reg_value(&mut self, motor_name: &str, reg: u8) -> Option<f64> {
        if self.is_all_mcus_simulated() {
            return None;
        }
        let (Some(mut suite), Some(mut transport)) =
            (self.suite.take(), self.bus_transport.take())
        else {
            return None;
        };
        let val = if motor_name == "e" && !transport.has_e_bridge() {
            None
        } else {
            suite
                .motor_bus
                .read_value(&mut *transport, motor_name, reg)
                .ok()
                .flatten()
        };
        self.suite = Some(suite);
        self.bus_transport = Some(transport);
        val
    }

    /// Read closed-loop FOC q-axis torque current `iq` (Amperes) for `"x"`, `"y"`, `"z"`, `"z1"`, or `"e"`.
    #[inline]
    fn read_motor_iq_amps(&mut self, motor_name: &str) -> Option<f64> {
        self.read_motor_reg_value(motor_name, crate::k2_cfs_hark::GET_IQ)
    }

    #[inline]
    fn read_cached_motor_temp(&self, motor_name: &str) -> Option<f64> {
        self.suite
            .as_ref()
            .and_then(|s| s.motor_bus.temps.get(motor_name).copied())
    }

    fn default_print_model_log_path(&self) -> PathBuf {
        resolve_config_dir(&self.config)
            .parent()
            .map(|p| p.join("logs").join("print_model_telemetry.jsonl"))
            .unwrap_or_else(|| {
                PathBuf::from("/mnt/UDISK/printer_data_mainline/logs/print_model_telemetry.jsonl")
            })
    }

    /// Non-blocking 2-phase (`Arm -> Harvest`) in-print extrusion health supervisor + multi-physics
    /// model telemetry collector (`#1` rheology/encoder/tare + `#2` thermal FF + `#3` CoreXY FOC).
    fn tick_extrusion_health(&mut self, now: f64) -> Option<f64> {
        let printing = self.print_stats.state == "printing";
        let (was_armed, started_edge, finished_edge) = self
            .hw
            .as_mut()
            .map(|hw| {
                let prev = hw.extrusion_health.armed_at_monotonic;
                hw.extrusion_health.on_print_state(printing);
                let st = std::mem::replace(&mut hw.extrusion_health.just_started_print, false);
                let fin = std::mem::replace(&mut hw.extrusion_health.just_finished_print, false);
                (prev, st, fin)
            })
            .unwrap_or((None, false, false));

        if started_edge {
            if let Some(ext_h) = self
                .hw
                .as_ref()
                .and_then(|hw| hw.heater_mgr.heaters.get("extruder"))
            {
                ext_h.reset_thermal_model_stats();
            }
        }

        if !printing {
            if was_armed.is_some() {
                if let Some(pres_oid) = self
                    .hw
                    .as_ref()
                    .and_then(|h| h.prtouch.as_ref())
                    .map(|p| p.cfg.pres_oid)
                {
                    let mut backend = LivePrtouchBackend { host: self };
                    let _ = backend.stop_prtouch_pres(pres_oid, 1);
                }
            }
            if finished_edge {
                let fname = self.print_stats.filename.clone();
                let log_path = self.default_print_model_log_path();
                let simulated = self.is_all_mcus_simulated();
                let unix_ts = std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .map(|d| d.as_secs())
                    .unwrap_or(0);
                let msg_opt = self.hw.as_mut().map(|hw| {
                    let th_snap = hw
                        .heater_mgr
                        .heaters
                        .get("extruder")
                        .map(|h| h.thermal_model_snapshot());
                    let sa_snap = hw
                        .nozzle_cam
                        .as_ref()
                        .and_then(|nc| nc.last_surface_audit.clone());
                    let rep = hw
                        .extrusion_health
                        .build_model_report(&fname, th_snap, sa_snap);
                    if !simulated {
                        let _ = hw
                            .extrusion_health
                            .flush_model_report_jsonl(&rep, &log_path, unix_ts);
                    }
                    ExtrusionHealthMonitor::format_model_report(&rep)
                });
                if let Some(msg) = msg_opt {
                    self.slow_telemetry_dirty.store(true, Ordering::Release);
                    self.respond_info(&msg);
                }
            }
            return None;
        }

        if self.is_all_mcus_simulated() {
            return None;
        }

        let bus_busy = self
            .suite
            .as_ref()
            .is_some_and(|s| s.safety.homing > 0 || s.motor_bus.stall_armed);
        let (
            enabled,
            armed_at,
            last_poll,
            poll_iv,
            min_flow,
            homing_or_shallow,
            has_prtouch,
            buf_ahead,
            next_poll_idx,
        ) = {
            let Some(ref hw) = self.hw else {
                return None;
            };
            let Some(ref th) = hw.toolhead else {
                return None;
            };
            let est_pt = th.primary_mcu.estimated_print_time(k2chelper::get_monotonic());
            let ahead = th.buffered_ahead_time(est_pt);
            // Skip below Z = 1.0 mm (first 2-3 layers) where upward PEI bed-squish reaction
            // force opposes downward internal melt-drag force on the nozzle strain gauge, and
            // require >= 1.25 s of buffered lookahead before polling `nozzle_mcu`.
            let shallow = th.is_homing_active() || th.position()[2] < 1.0 || ahead < 1.25;
            (
                hw.extrusion_health.cfg.enabled && !hw.extrusion_health.tripped_this_print,
                hw.extrusion_health.armed_at_monotonic,
                hw.extrusion_health.last_poll_monotonic,
                hw.extrusion_health.cfg.poll_interval_s.max(0.8),
                hw.extrusion_health.cfg.min_eval_flow_mm3_s,
                shallow,
                hw.prtouch.is_some() && hw.prtouch_pres_mcu.is_some(),
                ahead,
                hw.extrusion_health.poll_counter,
            )
        };

        if !enabled || bus_busy || homing_or_shallow || !has_prtouch {
            return None;
        }

        if let Some(t_arm) = armed_at {
            let elapsed = now - t_arm;
            if elapsed < 0.055 {
                return Some((0.060 - elapsed).max(0.020));
            }
            // Phase 2: Harvest 64-sample HX711 window (< 3 ms, 0 ms sleep!) & immediately release `sta_swap=1`
            let (Some(prtouch), Some(pres_mcu)) = (
                self.hw.as_mut().and_then(|h| h.prtouch.take()),
                self.hw.as_ref().and_then(|h| h.prtouch_pres_mcu.clone()),
            ) else {
                return None;
            };
            let pres_oid = prtouch.cfg.pres_oid;
            let mut pts = Vec::with_capacity(64);
            let mut vals = Vec::with_capacity(64);
            {
                let mut backend = LivePrtouchBackend { host: self };
                if let Ok(win) = prtouch.read_pressure_window(&mut backend, 1, 0) {
                    for (idx, (&tk, &v)) in win.ticks.iter().zip(win.values.iter()).enumerate() {
                        if idx > 0 && tk != 0 {
                            let pt = pres_mcu.clock_to_print_time(pres_mcu.clock32_to_clock64(tk));
                            pts.push(pt);
                            vals.push(v as f64);
                        }
                    }
                }
                let _ = backend.stop_prtouch_pres(pres_oid, 1);
            }
            if let Some(ref mut hw) = self.hw {
                hw.prtouch = Some(prtouch);
                hw.extrusion_health.armed_at_monotonic = None;
                hw.extrusion_health.last_poll_monotonic = Some(now);
                if let Some(ref mut th) = hw.toolhead {
                    let _ = th.advance_active_streaming_steps();
                }
            }

            if vals.len() < 4 {
                return None;
            }
            pts.sort_by(|a, b| a.total_cmp(b));
            vals.sort_by(|a, b| a.total_cmp(b));
            let pt_med = pts[pts.len() / 2];
            let raw_med = vals[vals.len() / 2];

            let (flow_q, prev_q, retract_transient, now_q) = self
                .hw
                .as_ref()
                .and_then(|h| h.toolhead.as_ref())
                .map(|th| {
                    let (fq, pq, rt) = th.steady_print_flow_at_print_time(pt_med);
                    let est_now = th
                        .primary_mcu
                        .estimated_print_time(k2chelper::get_monotonic());
                    let nq = th.flow_at_print_time(est_now);
                    (fq, pq, rt, nq)
                })
                .unwrap_or((0.0, 0.0, false, 0.0));
            let flow_dropped_before_iq = flow_q >= min_flow && now_q < 0.60 * flow_q;
            let eval_prev_q = if retract_transient || flow_dropped_before_iq {
                0.0
            } else {
                prev_q
            };
            let skip_travel_retract = (retract_transient || flow_dropped_before_iq) && flow_q <= 0.20;

            let foc_iq = if flow_q <= 0.20 || flow_q >= min_flow {
                self.read_motor_iq_amps("e")
            } else {
                None
            };
            // Optional `GET_SPEED` is only logged for offline model fitting (not real-time fault
            // evaluation); stagger it to every 4th harvest (`% 4 == 2`, offset from CoreXY `iq`
            // on `% 4 == 0`) with generous lookahead so `nozzle_mcu` never sees stacked UART polls.
            let speed_e = if flow_q >= min_flow && buf_ahead >= 1.75 && (next_poll_idx % 4) == 2 {
                self.read_motor_reg_value("e", crate::k2_cfs_hark::GET_SPEED)
            } else {
                None
            };
            // Every 4th harvest (~8 s cadence), when >= 1.50 s of lookahead is buffered, sample
            // CoreXY Motor A (`x`) & Motor B (`y`) closed-loop FOC torque current (`GET_IQ`).
            let (iq_x, iq_y) = if buf_ahead >= 1.50 && (next_poll_idx % 4) == 0 {
                (self.read_motor_iq_amps("x"), self.read_motor_iq_amps("y"))
            } else {
                (None, None)
            };
            let temp_x = self.read_cached_motor_temp("x");
            let temp_y = self.read_cached_motor_temp("y");
            let temp_e = self.read_cached_motor_temp("e");
            let cur_layer = self
                .print_stats
                .current_layer
                .and_then(|c| u32::try_from(c).ok());

            let decision = self
                .hw
                .as_mut()
                .map(|hw| {
                    let dec = if skip_travel_retract {
                        ExtrusionHealthDecision::Healthy
                    } else {
                        hw.extrusion_health.evaluate_observation(
                            pt_med,
                            flow_q,
                            eval_prev_q,
                            Some(raw_med),
                            foc_iq,
                        )
                    };
                    let (pos, eff_acc, zt_start) = hw
                        .toolhead
                        .as_ref()
                        .map(|th| {
                            let p = th.position();
                            let zt = th.cfg.z_taper;
                            let scale = if zt.enabled
                                && p[2] > zt.start_z_mm
                                && zt.end_z_mm > zt.start_z_mm
                            {
                                let f = ((p[2] - zt.start_z_mm) / (zt.end_z_mm - zt.start_z_mm))
                                    .clamp(0.0, 1.0);
                                1.0 - f * (1.0 - zt.min_accel_scale.clamp(0.1, 1.0))
                            } else {
                                1.0
                            };
                            (
                                p,
                                Some(th.cfg.max_accel * scale),
                                if zt.enabled { zt.start_z_mm } else { 20.0 },
                            )
                        })
                        .unwrap_or(([0.0, 0.0, 0.0, 0.0], None, 20.0));
                    let (nt, ntarget, hpwm, ffpwm) = hw
                        .heater_mgr
                        .heaters
                        .get("extruder")
                        .map(|h| {
                            let (t, tgt) = h.get_temp();
                            let (_, _, ff) = h.volumetric_flow_telemetry();
                            (t, tgt, h.last_pwm(), ff)
                        })
                        .unwrap_or((0.0, 0.0, 0.0, 0.0));
                    let ch_temp = hw
                        .heater_mgr
                        .passive_sensors
                        .get("temperature_sensor chamber_temperature")
                        .map(|s| s.temperature());
                    let pfan = hw.fans.get("fan").map(|f| f.speed()).unwrap_or(0.0);
                    let ctx = PrintTelemetryContext {
                        x_mm: pos[0],
                        y_mm: pos[1],
                        z_mm: pos[2],
                        layer: cur_layer,
                        nozzle_temp_c: nt,
                        nozzle_target_c: ntarget,
                        heater_pwm: hpwm,
                        ff_pwm: ffpwm,
                        chamber_temp_c: ch_temp,
                        part_fan_speed: pfan,
                        speed_e_raw: speed_e,
                        iq_x_a: iq_x,
                        iq_y_a: iq_y,
                        temp_x_c: temp_x,
                        temp_y_c: temp_y,
                        temp_e_c: temp_e,
                        eff_accel_mm_s2: eff_acc,
                        z_taper_start_mm: zt_start,
                    };
                    hw.extrusion_health.record_print_telemetry(
                        pt_med,
                        flow_q,
                        eval_prev_q,
                        Some(raw_med),
                        foc_iq,
                        &ctx,
                    );
                    dec
                })
                .unwrap_or(ExtrusionHealthDecision::Healthy);

            match decision {
                ExtrusionHealthDecision::Healthy => {}
                ExtrusionHealthDecision::Warning(msg) => {
                    self.respond_info(&msg);
                }
                ExtrusionHealthDecision::DerateMaxFlow {
                    new_max_flow_mm3_s,
                    reason,
                } => {
                    self.respond_info(&reason);
                    let _ = self.run_script(&format!("SET_MAX_FLOW FLOW={new_max_flow_mm3_s:.2}"));
                }
                ExtrusionHealthDecision::PausePrint { reason, .. } => {
                    self.respond_error(&reason);
                    let _ = self.run_script("PAUSE");
                }
            }
            return None;
        }

        // Phase 1: Arm HX711 ring buffer once every `poll_interval_s` (< 2 ms, 0 ms sleep!)
        if last_poll.is_some_and(|lp| now - lp < poll_iv) {
            return None;
        }
        let (Some(pcfg), Some(pres_mcu)) = (
            self.hw
                .as_ref()
                .and_then(|h| h.prtouch.as_ref())
                .map(|p| p.cfg.clone()),
            self.hw.as_ref().and_then(|h| h.prtouch_pres_mcu.clone()),
        ) else {
            return None;
        };
        let pres_acq = (pres_mcu.mcu_freq() * crate::k2_drivers::prtouch_proto::ACQ_PERIOD_SEC)
            .round()
            .max(1.0) as u32;
        let arm_ok = {
            let mut backend = LivePrtouchBackend { host: self };
            backend
                .start_prtouch_pres(StartPresParams {
                    oid: pcfg.pres_oid,
                    cfg_regs: pcfg.cfg_regs,
                    acq_tick: pres_acq,
                    ned_tftr: 0,
                    ned_hftr: 0,
                    ned_lftr: 0,
                    min_hold: 50_000,
                    max_hold: 100_000,
                    add_hold: pcfg.add_hold,
                    lmt_dead: 0,
                })
                .is_ok()
        };
        if arm_ok {
            if let Some(ref mut hw) = self.hw {
                hw.extrusion_health.armed_at_monotonic = Some(now);
            }
            return Some(0.065);
        }
        None
    }

    fn exec_set_extrusion_health(&mut self, gcmd: &GCodeCommand) -> Result<(), GCodeError> {
        let Some(ref mut hw) = self.hw else {
            return Err(GCodeError::new("hardware not initialized"));
        };
        let cfg = &mut hw.extrusion_health.cfg;
        if gcmd.get_opt_str("ENABLE").is_some() {
            cfg.enabled = gcmd.get_int("ENABLE")? != 0;
        }
        if let Some(act_raw) = gcmd.get_opt_str("ACTION") {
            cfg.action = ExtrusionHealthAction::parse(act_raw).map_err(GCodeError::new)?;
        }
        if gcmd.get_opt_str("POLL_INTERVAL").is_some() {
            cfg.poll_interval_s = gcmd.get_f64("POLL_INTERVAL")?.clamp(0.8, 30.0);
        }
        if gcmd.get_opt_str("MIN_FLOW").is_some() {
            cfg.min_eval_flow_mm3_s = gcmd.get_f64("MIN_FLOW")?.clamp(0.5, 40.0);
        }
        if gcmd.get_opt_str("CLOG_RATIO").is_some() {
            cfg.clog_force_ratio = gcmd.get_f64("CLOG_RATIO")?.clamp(1.20, 5.0);
        }
        if gcmd.get_opt_str("SEVERE_CLOG_RATIO").is_some() {
            cfg.severe_clog_force_ratio = gcmd
                .get_f64("SEVERE_CLOG_RATIO")?
                .max(cfg.clog_force_ratio + 0.15);
        }
        if gcmd.get_opt_str("TANGLE_RATIO").is_some() {
            cfg.tangle_iq_ratio = gcmd.get_f64("TANGLE_RATIO")?.clamp(1.25, 6.0);
        }
        if gcmd.get_opt_str("GRIND_RATIO").is_some() {
            cfg.grind_force_ratio = gcmd.get_f64("GRIND_RATIO")?.clamp(0.05, 0.70);
        }
        if gcmd.get_opt_str("CONFIRM_COUNT").is_some() {
            cfg.confirm_count = gcmd.get_int("CONFIRM_COUNT")?.clamp(2, 12) as u32;
        }
        if gcmd.get_int_or("RESET", 0)? != 0 {
            hw.extrusion_health.reset_streaks();
            hw.extrusion_health.derated_this_print = false;
            hw.extrusion_health.tripped_this_print = false;
        }
        if gcmd.get_int_or("RELEARN", 0)? != 0 {
            hw.extrusion_health.force_polarity = -1.0;
            hw.extrusion_health.force_k_counts = 0.0;
            hw.extrusion_health.open_air_force_k_counts = 0.0;
            hw.extrusion_health.iq_k_a = 0.0;
            hw.extrusion_health.layer_squeeze_adapt_remaining = 0;
            hw.extrusion_health.learn_force_samples.clear();
            hw.extrusion_health.learn_iq_samples.clear();
        }
        let summary = hw.extrusion_health.format_status();
        self.slow_telemetry_dirty.store(true, Ordering::Release);
        self.respond_info(&summary);
        Ok(())
    }

    /// `PRINT_MODEL_REPORT`: Summarize in-print rheology power-law fits (`|iq_e|` & `F_nozzle` vs `Q`),
    /// closed-loop extruder encoder velocity tracking (`GET_SPEED`), zero-flow load-cell thermal tare
    /// drift, `10 Hz` hotend feedforward accuracy, CoreXY Z-band FOC torque/temp envelope, and any
    /// post-print down-facing microscope top-surface audit.
    fn exec_print_model_report(&mut self, gcmd: &GCodeCommand) -> Result<(), GCodeError> {
        let do_save = gcmd.get_int_or("SAVE", 0)? != 0;
        let apply_ema = gcmd.get_int_or("APPLY_EMA", 0)? != 0;
        let custom_path = gcmd
            .get_opt_str("PATH")
            .map(PathBuf::from)
            .unwrap_or_else(|| self.default_print_model_log_path());
        let fname = self.print_stats.filename.clone();
        let unix_ts = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_secs())
            .unwrap_or(0);

        let (report, save_err) = {
            let Some(ref mut hw) = self.hw else {
                return Err(GCodeError::new("hardware not initialized"));
            };
            let th_snap = hw
                .heater_mgr
                .heaters
                .get("extruder")
                .map(|h| h.thermal_model_snapshot());
            let sa_snap = hw
                .nozzle_cam
                .as_ref()
                .and_then(|nc| nc.last_surface_audit.clone());
            let rep = if hw.extrusion_health.telemetry_rows.is_empty() {
                if let Some(mut cached) = hw.extrusion_health.last_model_report.clone() {
                    if cached.surface_audit.is_none() && sa_snap.is_some() {
                        cached.surface_audit = sa_snap;
                        hw.extrusion_health.last_model_report = Some(cached.clone());
                    }
                    if cached.hotend_thermal.is_none() && th_snap.is_some() {
                        cached.hotend_thermal = th_snap;
                        hw.extrusion_health.last_model_report = Some(cached.clone());
                    }
                    cached
                } else {
                    hw.extrusion_health
                        .build_model_report(&fname, th_snap, sa_snap)
                }
            } else {
                hw.extrusion_health
                    .build_model_report(&fname, th_snap, sa_snap)
            };
            let serr = if do_save {
                hw.extrusion_health
                    .flush_model_report_jsonl(&rep, &custom_path, unix_ts)
                    .err()
            } else {
                None
            };
            (rep, serr)
        };

        self.slow_telemetry_dirty.store(true, Ordering::Release);
        self.respond_info(&ExtrusionHealthMonitor::format_model_report(&report));
        if let Some(err) = save_err {
            self.respond_info(&format!("PRINT_MODEL_REPORT: JSONL save skipped ({err})"));
        } else if do_save {
            self.respond_info(&format!(
                "PRINT_MODEL_REPORT: saved telemetry record to {}",
                custom_path.display()
            ));
        }

        if apply_ema {
            if let Some(new_n) = report.recommended_pa_exponent_ema {
                if let Some(ref mut hw) = self.hw {
                    hw.extrusion_health.pa_exponent = new_n;
                }
                let _ = self.run_script(&format!("SET_PRESSURE_ADVANCE EXPONENT={new_n:.3}"));
                let active_slot = self.suite.as_ref().and_then(|s| {
                    s.cfs_slots
                        .slots
                        .iter()
                        .find(|(_, rec)| rec.loaded)
                        .map(|(k, _)| k.clone())
                });
                if let Some(slot) = active_slot {
                    let _ = self.run_script(&format!(
                        "CFS_SLOT_SET SLOT={slot} PA_EXP={new_n:.3}"
                    ));
                }
                self.respond_info(&format!(
                    "PRINT_MODEL_REPORT: applied EMA-refined pa_exponent={new_n:.3}"
                ));
            } else {
                self.respond_info(
                    "PRINT_MODEL_REPORT: APPLY_EMA skipped (insufficient steady flow span or R^2 < 0.72)",
                );
            }
        }
        Ok(())
    }

    /// `POST_PRINT_SURFACE_AUDIT`: Non-invasive post-print (`END_PRINT`) down-facing nozzle camera
    /// microscope inspection (`1600x1200`, `~48.5 px/mm` at `Z_cam = top_z + 12.0 mm`) scoring
    /// top-surface inter-track gap fraction, over-extrusion ridge glare, and overall track fusion.
    fn exec_post_print_surface_audit(&mut self, gcmd: &GCodeCommand) -> Result<(), GCodeError> {
        let name = gcmd.get_str_or("NAME", "post_print_audit").to_string();
        let exp = gcmd
            .get_opt_str("EXPOSURE")
            .map(|_| gcmd.get_int("EXPOSURE").map(|v| v as i32))
            .transpose()?;
        let explicit_dev = gcmd.get_opt_str("DEVICE").map(ToString::to_string);

        let (
            all_homed,
            axis_max_z,
            tracked_top_z,
            top_centroid,
            eo_center,
            cam_focal_z,
            cam_off_x,
            cam_off_y,
            bed_bounds,
            by_id_dir,
            gpio_p,
        ) = {
            let Some(ref hw) = self.hw else {
                return Err(GCodeError::new("hardware not initialized"));
            };
            let Some(ref nc) = hw.nozzle_cam else {
                self.respond_info("POST_PRINT_SURFACE_AUDIT: skipped ([k2_nozzle_cam] not configured)");
                return Ok(());
            };
            let (homed, max_z, eo_c) = hw
                .toolhead
                .as_ref()
                .map(|th| {
                    let c = th
                        .exclude_object
                        .objects
                        .iter()
                        .find(|o| !th.exclude_object.excluded_objects.contains(&o.name))
                        .and_then(|o| o.center.map(|[cx, cy]| (cx, cy)));
                    (th.homed_axes == [true, true, true], th.cfg.limits_max[2], c)
                })
                .unwrap_or((false, 350.0, None));
            (
                homed,
                max_z,
                hw.extrusion_health.max_printed_z,
                hw.extrusion_health.top_layer_centroid(),
                eo_c,
                nc.cfg.capture_z.max(10.0),
                nc.cfg.offset_x,
                nc.cfg.offset_y,
                (
                    nc.cfg.bed_min_x,
                    nc.cfg.bed_max_x,
                    nc.cfg.bed_min_y,
                    nc.cfg.bed_max_y,
                ),
                hw.nozzle_cam_by_id_dir.clone(),
                nc.cfg.gpio_value_path.clone(),
            )
        };

        if !all_homed && !self.is_all_mcus_simulated() {
            self.respond_info("POST_PRINT_SURFACE_AUDIT: skipped (XYZ axes not homed)");
            return Ok(());
        }

        let cur_pos = self.live_toolhead_position();
        let arg_top_z = gcmd.get_f64_or("TOP_Z", tracked_top_z.max(0.20))?;
        let top_z = arg_top_z.max(tracked_top_z).max(0.20);
        let capture_z = gcmd.get_f64_or("Z", top_z + cam_focal_z)?;
        if capture_z < top_z + 8.5 || capture_z > axis_max_z - 1.0 {
            self.respond_info(&format!(
                "POST_PRINT_SURFACE_AUDIT: skipped (capture_z={capture_z:.2}mm out of safe range for top_z={top_z:.2}mm, max_z={axis_max_z:.1}mm)"
            ));
            return Ok(());
        }

        let default_xy = top_centroid.or(eo_center).unwrap_or((175.0, 175.0));
        let raw_bx = gcmd.get_f64_or("X", default_xy.0)?;
        let raw_by = gcmd.get_f64_or("Y", default_xy.1)?;
        // Clamp target bed XY so camera nozzle XY stays strictly within `[bed_min+2, bed_max-2]`
        let min_bx = (bed_bounds.0 + 2.0 - cam_off_x).max(bed_bounds.0 + 5.0);
        let max_bx = (bed_bounds.1 - 2.0 - cam_off_x).min(bed_bounds.1 - 5.0);
        let min_by = (bed_bounds.2 + 2.0 - cam_off_y).max(bed_bounds.2 + 5.0);
        let max_by = (bed_bounds.3 - 2.0 - cam_off_y).min(bed_bounds.3 - 5.0);
        let bx = raw_bx.clamp(min_bx.min(max_bx), min_bx.max(max_bx));
        let by = raw_by.clamp(min_by.min(max_by), min_by.max(max_by));

        // Lift Z BEFORE moving XY so the nozzle can never clip any taller part feature!
        let safe_travel_z = cur_pos[2].max(capture_z).min(axis_max_z - 0.5);
        if cur_pos[2] < safe_travel_z - 0.02 {
            let _ = self.run_script(&format!("G90\nG1 Z{safe_travel_z:.3} F1800\nM400"));
        }

        let Some(mut nc) = self.hw.as_mut().and_then(|hw| hw.nozzle_cam.take()) else {
            return Ok(());
        };
        let (cam_x, cam_y) = nc.camera_nozzle_xy(bx, by);
        let _ = self.move_xy_at_safe_z(cam_x, cam_y, safe_travel_z, 180.0);
        if (self.live_toolhead_position()[2] - capture_z).abs() > 0.02 {
            let _ = self.run_script(&format!("G90\nG1 Z{capture_z:.3} F900\nM400"));
        }

        let mut src = V4l2NozzleCamSource {
            gpio_value_path: gpio_p,
            v4l_by_id_dir: by_id_dir,
            explicit_device: explicit_dev,
        };
        let audit_res =
            nc.post_print_surface_audit(&mut src, bx, by, top_z, capture_z, &name, exp);
        let _ = nc.power_off();
        if let Some(ref mut hw) = self.hw {
            hw.nozzle_cam = Some(nc);
        }
        self.slow_telemetry_dirty.store(true, Ordering::Release);

        match audit_res {
            Ok(res) => {
                self.respond_info(&format!(
                    "POST_PRINT_SURFACE_AUDIT: verdict={} fusion={:.3} gap={:.2}% ridge={:.2}% sharp={:.2} fg={:.1}% at ({:.1},{:.1}) Z_top={:.2}->Z_cam={:.2}mm ({})",
                    res.verdict,
                    res.fusion_score,
                    res.dark_gap_fraction * 100.0,
                    res.specular_ridge_fraction * 100.0,
                    res.gradient_sharpness,
                    res.foreground_coverage * 100.0,
                    res.bed_x_mm,
                    res.bed_y_mm,
                    res.top_z_mm,
                    res.capture_z_mm,
                    res.image_path
                ));
            }
            Err(err) => {
                self.respond_info(&format!(
                    "POST_PRINT_SURFACE_AUDIT: camera capture skipped ({err})"
                ));
            }
        }
        Ok(())
    }

    /// `MECHANICAL_HEALTH_CHECK`: Fast Closed-Loop CoreXY Preventive Health Check combining:
    /// 1. Strain-gauge X/Y belt tensions (`0x21`/`0x22`) & A/B differential skew audit,
    /// 2. Pure-Motor-A (`+dX,+dY`) & Pure-Motor-B (`+dX,-dY`) CoreXY diagonal FOC cruise `iq` friction audit,
    /// 3. Focused `[lis2dw_k2]` dual-axis resonance chirp & damped `SET_INPUT_SHAPER` drift auto-trim.
    fn exec_mechanical_health_check(&mut self, gcmd: &GCodeCommand) -> Result<(), GCodeError> {
        let fast = gcmd.get_int_or("FAST", 1)? != 0;
        let apply_shaper = gcmd.get_int_or("APPLY_SHAPER", 1)? != 0;
        let auto_tension = gcmd.get_int_or("AUTO_TENSION", 0)? != 0;
        let skip_friction = gcmd.get_int_or("SKIP_FRICTION", 0)? != 0;
        let skip_resonance = gcmd.get_int_or("SKIP_RESONANCE", 0)? != 0;
        let max_age_hours = gcmd.get_f64_or("MAX_AGE_HOURS", 0.0)?.max(0.0);

        let now_unix = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_secs_f64())
            .unwrap_or(0.0);

        let now_mono = monotonic_sec();
        if max_age_hours > 0.0
            && self.hw.as_ref().is_some_and(|hw| {
                hw.mech_health
                    .is_fresh_with_monotonic(now_unix, Some(now_mono), max_age_hours)
            })
        {
            self.respond_info(&format!(
                "Mechanical health check is fresh (< {:.1}h): skipping",
                max_age_hours
            ));
            return Ok(());
        }

        let homed = self
            .hw
            .as_ref()
            .and_then(|h| h.toolhead.as_ref())
            .map(|th| th.homed_axes == [true, true, true])
            .unwrap_or(false);
        if (!skip_friction || !skip_resonance) && !homed {
            return Err(GCodeError::new(
                "Must home X, Y, and Z before MECHANICAL_HEALTH_CHECK (or pass SKIP_FRICTION=1 SKIP_RESONANCE=1)",
            ));
        }

        // 1. Strain-gauge belt tension check (`0x21` / `0x22`)
        let mut tx_n: Option<f64> = None;
        let mut ty_n: Option<f64> = None;
        let mut belt_target = 140.0;
        let mut belt_tol = 0.15;
        if !self.is_all_mcus_simulated() {
            if let Some(mut bt) = self.hw.as_mut().and_then(|h| h.belt_tension.take()) {
                belt_target = bt.cfg.target_n;
                belt_tol = bt.cfg.tolerance;
                {
                    let mut backend = LiveBeltTensionBackend { host: self };
                    let mut rx = bt.read_axis(&mut backend, BeltAxis::X).ok();
                    let mut ry = bt.read_axis(&mut backend, BeltAxis::Y).ok();
                    if auto_tension
                        && homed
                        && (rx.as_ref().is_some_and(|r| !r.ok)
                            || ry.as_ref().is_some_and(|r| !r.ok))
                    {
                        let _ = bt.auto_tension(
                            &mut backend,
                            &[BeltAxis::X, BeltAxis::Y],
                            None,
                            true,
                        );
                        rx = bt.read_axis(&mut backend, BeltAxis::X).ok();
                        ry = bt.read_axis(&mut backend, BeltAxis::Y).ok();
                    }
                    tx_n = rx.and_then(|r| r.tension);
                    ty_n = ry.and_then(|r| r.tension);
                }
                if let Some(ref mut hw) = self.hw {
                    hw.belt_tension = Some(bt);
                }
            }
        }

        let cur_pos = self.live_toolhead_position();
        let min_xy = self.gcode_move.axis_minimum;
        let max_xy = self.gcode_move.axis_maximum;
        let safe_max_y = self
            .suite
            .as_ref()
            .map(|s| s.cfs.cfg.purge_safe_y.min(max_xy[1]))
            .unwrap_or(max_xy[1]);
        let cx = (0.5 * (min_xy[0].max(0.0) + max_xy[0])).clamp(70.0, max_xy[0] - 70.0);
        let cy = (0.5 * (min_xy[1].max(0.0) + safe_max_y)).clamp(70.0, safe_max_y - 70.0);
        let safe_z = cur_pos[2].clamp(10.0, (max_xy[2] - 10.0).max(15.0));

        // 2. CoreXY Pure-Motor-A (+dX,+dY) & Pure-Motor-B (+dX,-dY) Closed-Loop FOC Friction Audit
        let mut motor_a_iq: Option<f64> = None;
        let mut motor_b_iq: Option<f64> = None;
        if !skip_friction && homed && !self.is_all_mcus_simulated() {
            let mut sample_diag_iq = |dx: f64, dy: f64| -> Result<Option<f64>, GCodeError> {
                let x0 = cx - 0.5 * dx;
                let y0 = cy - 0.5 * dy;
                let x1 = cx + 0.5 * dx;
                let y1 = cy + 0.5 * dy;
                self.run_script(&format!(
                    "G90\nG1 Z{safe_z:.2} F1800\nG1 X{x0:.2} Y{y0:.2} F15000\nM400"
                ))?;
                // Pre-flush diagonal cruise (150 mm/s over 70.7 mm = 0.47 s) onto RT SerialQueue
                // so mid-stroke RS485 `GET_IQ` reads steady constant-velocity friction torque!
                if let Some(ref mut hw) = self.hw {
                    if let Some(ref mut th) = hw.toolhead {
                        let _ = th.dwell(0.060);
                    }
                }
                self.run_script(&format!("G1 X{x1:.2} Y{y1:.2} F9000"))?;
                if let Some(ref mut hw) = self.hw {
                    if let Some(ref mut th) = hw.toolhead {
                        let _ = th.flush_step_generation();
                    }
                }
                std::thread::sleep(Duration::from_millis(220));
                let iq_x = self.read_motor_iq_amps("x").map(f64::abs);
                let iq_y = self.read_motor_iq_amps("y").map(f64::abs);
                self.wait_moves()?;
                Ok(match (iq_x, iq_y) {
                    (Some(a), Some(b)) => Some(a.max(b)),
                    (Some(a), None) => Some(a),
                    (None, Some(b)) => Some(b),
                    (None, None) => None,
                })
            };
            motor_a_iq = sample_diag_iq(50.0, 50.0)?;
            motor_b_iq = sample_diag_iq(50.0, -50.0)?;
            self.run_script(&format!("G90\nG1 X{cx:.2} Y{cy:.2} F15000\nM400"))?;
        }

        // 3. Focused Dual-Axis `[lis2dw_k2]` Resonance Chirp
        let (base_x, base_y) = self
            .hw
            .as_ref()
            .and_then(|h| h.toolhead.as_ref())
            .map(|th| {
                (
                    (
                        th.input_shaper.x.shaper_type.as_str().to_string(),
                        th.input_shaper.x.freq,
                    ),
                    (
                        th.input_shaper.y.shaper_type.as_str().to_string(),
                        th.input_shaper.y.freq,
                    ),
                )
            })
            .unwrap_or((("mzv".into(), 50.8), ("mzv".into(), 23.6)));

        let mut meas_x: Option<(String, f64)> = None;
        let mut meas_y: Option<(String, f64)> = None;

        if !skip_resonance && homed && self.hw.as_ref().is_some_and(|h| h.lis2dw.is_some()) {
            let cfg_f_min = self
                .config
                .get_f64_or("resonance_tester", "min_freq", 15.0)
                .unwrap_or(15.0);
            let cfg_f_max = self
                .config
                .get_f64_or("resonance_tester", "max_freq", 120.0)
                .unwrap_or(120.0);
            let cfg_aph = self
                .config
                .get_f64_or("resonance_tester", "accel_per_hz", 75.0)
                .unwrap_or(75.0);

            self.move_and_wait_resonance_point([cx, cy, safe_z])?;

            for (axis_name, vx, vy, base_f, fast_hps) in [
                ("X", 1.0, 0.0, base_x.1, 24.0),
                ("Y", 0.0, 1.0, base_y.1, 19.0),
            ] {
                let (f0, f1, mut hps): (f64, f64, f64) = if fast && base_f >= 14.0 {
                    (
                        (base_f - 16.0).max(12.0),
                        (base_f + 18.0).min(110.0),
                        fast_hps,
                    )
                } else {
                    (cfg_f_min, cfg_f_max, 4.0)
                };
                if self.is_all_mcus_simulated() {
                    hps = hps.max(30.0);
                }
                let Some(mut lis) = self.hw.as_mut().and_then(|hw| hw.lis2dw.take()) else {
                    break;
                };
                let start_ok = {
                    let mut backend = LiveLis2dwBackend::new(self);
                    lis.start_measurements(&mut backend).is_ok()
                };
                if !start_ok {
                    if let Some(ref mut hw) = self.hw {
                        hw.lis2dw = Some(lis);
                    }
                    break;
                }
                let sweep_res = self.run_resonance_vibration_sweep(
                    [cx, cy, safe_z],
                    vx,
                    vy,
                    f0,
                    f1,
                    cfg_aph,
                    hps,
                );
                let finish_res = {
                    let mut backend = LiveLis2dwBackend::new(self);
                    lis.finish_measurements(&mut backend)
                };
                if let Some(ref mut hw) = self.hw {
                    hw.lis2dw = Some(lis);
                }
                sweep_res?;
                if let Ok(samples) = finish_res {
                    if samples.len() >= 16 {
                        if let Ok((fit, _, _)) = calibrate_shaper_from_samples(
                            axis_name,
                            &samples,
                            self.gcode_move.square_corner_velocity,
                            None,
                            None,
                            Some(0.1),
                        ) {
                            if axis_name == "X" {
                                meas_x = Some((fit.recommended_shaper, fit.recommended_freq_hz));
                            } else {
                                meas_y = Some((fit.recommended_shaper, fit.recommended_freq_hz));
                            }
                        }
                    }
                }
            }
        }

        let rep = {
            let Some(ref mut hw) = self.hw else {
                return Err(GCodeError::new("hardware not initialized"));
            };
            let r = hw.mech_health.evaluate_and_record(
                now_unix,
                tx_n,
                ty_n,
                belt_target,
                belt_tol,
                motor_a_iq,
                motor_b_iq,
                (&base_x.0, base_x.1),
                (&base_y.0, base_y.1),
                meas_x.as_ref().map(|(s, f)| (s.as_str(), *f)),
                meas_y.as_ref().map(|(s, f)| (s.as_str(), *f)),
                apply_shaper,
            );
            hw.mech_health.last_recorded_monotonic = Some(monotonic_sec());
            r
        };

        if apply_shaper {
            if let (Some(ref sty), Some(fx)) = (&rep.shaper_type_x, rep.applied_freq_x_hz) {
                self.apply_calibrated_axis_shaper("X", sty, fx);
            }
            if let (Some(ref sty), Some(fy)) = (&rep.shaper_type_y, rep.applied_freq_y_hz) {
                self.apply_calibrated_axis_shaper("Y", sty, fy);
            }
        }

        let summary = self
            .hw
            .as_ref()
            .map(|hw| hw.mech_health.format_status())
            .unwrap_or_default();
        self.slow_telemetry_dirty.store(true, Ordering::Release);
        self.respond_info(&summary);
        Ok(())
    }

    fn foc_bus_read_param(&mut self, motor: &str, pid: u8) -> Result<f64, String> {
        let (Some(mut suite), Some(mut transport)) = (self.suite.take(), self.bus_transport.take())
        else {
            return Err("[k2_motor_bus] suite is not configured".to_string());
        };
        let res = suite
            .motor_bus
            .read_sys_param(&mut *transport, motor, pid, None, 0.2);
        self.suite = Some(suite);
        self.bus_transport = Some(transport);
        res?.ok_or_else(|| {
            format!(
                "FOC_SERVO_AUTOTUNE: motor {} read param 0x{pid:02x} got no reply",
                motor.to_ascii_uppercase()
            )
        })
    }

    fn foc_bus_write_verify_param(
        &mut self,
        motor: &str,
        pid: u8,
        value: f64,
    ) -> Result<f64, String> {
        let (Some(mut suite), Some(mut transport)) = (self.suite.take(), self.bus_transport.take())
        else {
            return Err("[k2_motor_bus] suite is not configured".to_string());
        };
        let res = suite
            .motor_bus
            .set_sys_param(&mut *transport, motor, pid, value, None, 0.2);
        self.suite = Some(suite);
        self.bus_transport = Some(transport);
        let out = res?;
        if !out.ok {
            return Err(format!(
                "FOC_SERVO_AUTOTUNE: motor {} write/verify param 0x{pid:02x}={value} failed ({})",
                motor.to_ascii_uppercase(),
                out.op
            ));
        }
        Ok(out.value.unwrap_or(value))
    }

    fn foc_bus_check_faults(&mut self, motors: &[String]) -> Result<Option<String>, String> {
        let (Some(mut suite), Some(mut transport)) = (self.suite.take(), self.bus_transport.take())
        else {
            return Err("[k2_motor_bus] suite is not configured".to_string());
        };
        let mut fault_msg = None;
        for m in motors {
            match suite.motor_bus.query_protection(&mut *transport, m, None) {
                Ok(Some(rec)) if rec.detail.has_error => {
                    fault_msg = Some(format!(
                        "{}: {}",
                        m.to_ascii_uppercase(),
                        crate::k2_cfs_hark::describe_protection(&rec.detail)
                    ));
                    break;
                }
                Ok(Some(_)) => {}
                Ok(None) => {
                    fault_msg = Some(format!("{}: no protection reply", m.to_ascii_uppercase()));
                    break;
                }
                Err(e) => {
                    fault_msg = Some(format!("{}: {e}", m.to_ascii_uppercase()));
                    break;
                }
            }
        }
        self.suite = Some(suite);
        self.bus_transport = Some(transport);
        Ok(fault_msg)
    }

    fn foc_bus_bracket_sample(
        &mut self,
        motor: &str,
        mm_per_rev: f64,
    ) -> Option<(f64, f64, Option<f64>, Option<f64>)> {
        let (Some(mut suite), Some(mut transport)) = (self.suite.take(), self.bus_transport.take())
        else {
            return None;
        };
        let (br, iq, vb) = {
            let adapter = LiveHostAdapterMut(self);
            let b = suite
                .motor_bus
                .read_bracketed_tracking_sample(&adapter, &mut *transport, motor, mm_per_rev)
                .ok()
                .flatten();
            let iq = suite
                .motor_bus
                .read_value(&mut *transport, motor, k2busd::proto::GET_IQ_FDB)
                .ok()
                .flatten();
            let vb = suite
                .motor_bus
                .read_value(&mut *transport, motor, k2busd::proto::GET_VBUS)
                .ok()
                .flatten();
            (b, iq, vb)
        };
        self.suite = Some(suite);
        self.bus_transport = Some(transport);
        br.map(|s| (s.err_um.abs(), s.lag_ms, iq.map(f64::abs), vb))
    }

    fn foc_bus_arm_trace(&mut self, motor: &str, decimation: u8, trigger_on_motion: bool) -> bool {
        let (Some(mut suite), Some(mut transport)) = (self.suite.take(), self.bus_transport.take())
        else {
            return false;
        };
        let ok = suite
            .motor_bus
            .arm_foc_trace_ring(&mut *transport, motor, decimation, trigger_on_motion)
            .is_ok();
        self.suite = Some(suite);
        self.bus_transport = Some(transport);
        ok
    }

    fn foc_bus_read_trace(
        &mut self,
        motor: &str,
        max_samples: usize,
        mm_per_rev: f64,
    ) -> Option<k2busd::proto::TraceSummaryReport> {
        let (Some(mut suite), Some(mut transport)) = (self.suite.take(), self.bus_transport.take())
        else {
            return None;
        };
        let rep = suite
            .motor_bus
            .read_foc_trace_ring(&mut *transport, motor, max_samples, mm_per_rev)
            .ok()
            .map(|(_, r)| r);
        self.suite = Some(suite);
        self.bus_transport = Some(transport);
        rep
    }

    fn restore_foc_ram_snapshot(&mut self, snap: &[(String, u8, f64)]) -> Vec<String> {
        let mut errs = Vec::new();
        for (m, pid, val) in snap {
            if let Err(e) = self.foc_bus_write_verify_param(m, *pid, *val) {
                errs.push(e);
            }
        }
        errs
    }

    /// `FOC_SERVO_AUTOTUNE` (Project 5, Phase 1): RAM-Only Closed-Loop FOC Servo System ID,
    /// CoreXY Motor-A / Motor-B Phase & `Kp`/`LESO` Matching, Idle `zazen` Soak Verification,
    /// and `Synced PA` Extruder-to-XY Servo Group-Delay Alignment.
    fn exec_foc_servo_autotune(&mut self, gcmd: &GCodeCommand) -> Result<(), GCodeError> {
        if self.print_stats.state == "printing" || self.print_stats.state == "paused" {
            return Err(GCodeError::new(format!(
                "FOC_SERVO_AUTOTUNE refused while printer state is {}",
                self.print_stats.state
            )));
        }
        let (motors_ready, avail_motors) = match (&self.suite, &self.bus_transport) {
            (Some(s), Some(t)) => (s.motor_bus.motors_ready, s.motor_bus.motor_names(t.has_e_bridge())),
            _ => {
                return Err(GCodeError::new(
                    "FOC_SERVO_AUTOTUNE requires [k2_motor_bus] suite",
                ))
            }
        };
        if !motors_ready {
            return Err(GCodeError::new(
                "FOC_SERVO_AUTOTUNE: closed-loop motors are not ready (run MOTOR_INIT first)",
            ));
        }

        let default_axis = if avail_motors.iter().any(|m| m == "e") {
            "XYE"
        } else {
            "XY"
        };
        let axis_raw = gcmd.get_str_or("AXIS", default_axis);
        let axes = crate::k2_cfs_hark::K2MotorBus::parse_axis_spec(&axis_raw, &avail_motors)
            .map_err(GCodeError::new)?;
        let tune_xy = axes.iter().any(|a| a == "x" || a == "y");
        let tune_e = axes.iter().any(|a| a == "e");
        if tune_xy && !(axes.iter().any(|a| a == "x") && axes.iter().any(|a| a == "y")) {
            return Err(GCodeError::new(
                "FOC_SERVO_AUTOTUNE: CoreXY motors X and Y are mechanically coupled and must be tuned together (use AXIS=XY or AXIS=XYE)",
            ));
        }

        let homed = self
            .hw
            .as_ref()
            .and_then(|h| h.toolhead.as_ref())
            .map(|th| th.homed_axes == [true, true, true])
            .unwrap_or(false);
        if tune_xy && !homed {
            return Err(GCodeError::new(
                "FOC_SERVO_AUTOTUNE: must home X, Y, and Z (`G28`) before tuning XY servos",
            ));
        }

        let apply_ram = gcmd.get_int_or("APPLY", 1)? != 0;
        let save_cfg = gcmd.get_int_or("SAVE", 0)? != 0;
        let write_overrides = gcmd.get_int_or("WRITE_OVERRIDES", 0)? != 0;
        let sync_pa = gcmd.get_int_or("SYNC_PA", 1)? != 0;
        let tune_leso = gcmd.get_int_or("TUNE_LESO", 1)? != 0;
        let force_short_soak = gcmd.get_int_or("FORCE_SHORT_SOAK", 0)? != 0;
        let speed_mm_s = gcmd.get_f64_or("SPEED", 200.0)?.clamp(80.0, 350.0);
        let accel_mm_s2 = gcmd.get_f64_or("ACCEL", 8000.0)?.clamp(2000.0, 15000.0);
        let simulated = self.is_all_mcus_simulated();

        let default_soak = if save_cfg || write_overrides {
            300.0
        } else {
            5.0
        };
        let soak_s = gcmd.get_f64_or("SOAK_S", default_soak)?.max(0.0);
        if (save_cfg || write_overrides) && soak_s < 300.0 && !simulated && !force_short_soak {
            return Err(GCodeError::new(format!(
                "FOC_SERVO_AUTOTUNE: persisting gains (SAVE=1 or WRITE_OVERRIDES=1) requires SOAK_S >= 300 (5-minute idle zazen soak; got {soak_s:.1}s)",
            )));
        }

        let kp_candidates: Vec<f64> = if let Some(raw_kps) = gcmd.get_opt_str("KP_CANDIDATES") {
            let mut v = Vec::new();
            for tok in raw_kps.split(',') {
                let kp = tok
                    .trim()
                    .parse::<f64>()
                    .map_err(|_| GCodeError::new(format!("invalid KP_CANDIDATES entry {tok:?}")))?;
                if !(50.0..=400.0).contains(&kp) {
                    return Err(GCodeError::new(format!(
                        "KP_CANDIDATES entry {kp} must be within 50..=400"
                    )));
                }
                v.push(kp);
            }
            if v.is_empty() {
                return Err(GCodeError::new("KP_CANDIDATES must not be empty"));
            }
            v
        } else {
            vec![150.0, 200.0, 250.0, 300.0]
        };

        // 1. Pre-flight fault check & exact RAM snapshot across all target motors (`0x46`, `0x74`, `0x77`, `0x78`)
        if let Some(fmsg) = self.foc_bus_check_faults(&axes).map_err(GCodeError::new)? {
            return Err(GCodeError::new(format!(
                "FOC_SERVO_AUTOTUNE aborted: pre-existing motor fault ({fmsg}); run MOTOR_CLEAR_FAULTS first"
            )));
        }
        let mut ram_snapshot: Vec<(String, u8, f64)> = Vec::new();
        for m in &axes {
            for &pid in &[0x46_u8, 0x74, 0x77, 0x78] {
                let val = self.foc_bus_read_param(m, pid).map_err(GCodeError::new)?;
                ram_snapshot.push((m.clone(), pid, val));
            }
        }
        let lookup_snap = |m: &str, pid: u8| -> f64 {
            ram_snapshot
                .iter()
                .find(|(am, ap, _)| am == m && *ap == pid)
                .map(|(_, _, v)| *v)
                .unwrap_or(100.0)
        };

        let base_x_kp = if tune_xy { lookup_snap("x", 0x46) } else { 300.0 };
        let base_y_kp = if tune_xy { lookup_snap("y", 0x46) } else { 300.0 };
        let base_e_kp = if tune_e { Some(lookup_snap("e", 0x46)) } else { None };
        let base_wp = if tune_xy {
            lookup_snap("x", 0x77)
        } else {
            lookup_snap("e", 0x77)
        };
        let base_ws = if tune_xy {
            lookup_snap("x", 0x78)
        } else {
            lookup_snap("e", 0x78)
        };
        let base_b0k = if tune_xy {
            lookup_snap("x", 0x74)
        } else {
            lookup_snap("e", 0x74)
        };
        let ffd_xy = if tune_xy {
            self.foc_bus_read_param("x", 0x42).unwrap_or(1.0) >= 0.5
        } else {
            true
        };
        let ffd_e = if tune_e {
            self.foc_bus_read_param("e", 0x42).unwrap_or(1.0) >= 0.5
        } else {
            true
        };

        let (shaper_fx, shaper_fy) = self
            .hw
            .as_ref()
            .and_then(|h| h.toolhead.as_ref())
            .map(|th| (th.input_shaper.x.freq, th.input_shaper.y.freq))
            .unwrap_or((84.8, 40.2));
        let max_safe_ws = max_safe_leso_bandwidth_rad_s(shaper_fx, shaper_fy);

        let mut warnings = Vec::new();
        if (save_cfg || write_overrides) && soak_s < 300.0 && force_short_soak {
            warnings.push(format!(
                "FORCE_SHORT_SOAK=1 bypassed 300s zazen soak requirement (ran {soak_s:.1}s)"
            ));
        }

        let saved_accel = self.gcode_move.max_accel;
        let saved_vel = self.gcode_move.max_velocity;

        let cur_pos = self.live_toolhead_position();
        let min_xy = self.gcode_move.axis_minimum;
        let max_xy = self.gcode_move.axis_maximum;
        let safe_max_y = self
            .suite
            .as_ref()
            .map(|s| s.cfs.cfg.purge_safe_y.min(max_xy[1]))
            .unwrap_or(max_xy[1]);
        let cx = (0.5 * (min_xy[0].max(0.0) + max_xy[0])).clamp(75.0, max_xy[0] - 75.0);
        let cy = (0.5 * (min_xy[1].max(0.0) + safe_max_y)).clamp(75.0, safe_max_y - 75.0);
        let safe_z = cur_pos[2].clamp(12.0, (max_xy[2] - 10.0).max(15.0));

        let mut evaluations: Vec<FocCandidateEvaluation> = Vec::new();
        let mut best_x_kp = base_x_kp;
        let mut best_y_kp = base_y_kp;
        let mut best_wp = base_wp;
        let mut best_ws = base_ws;
        let mut best_lag_xy_ms: Option<f64> = None;

        if tune_xy {
            if let Err(e) = self.run_script(&format!(
                "SET_VELOCITY_LIMIT VELOCITY={:.0} ACCEL={accel_mm_s2:.0}\nG90\nG1 Z{safe_z:.2} F1800\nG1 X{cx:.2} Y{cy:.2} F15000\nM400",
                saved_vel.max(speed_mm_s)
            )) {
                let _ = self.restore_foc_ram_snapshot(&ram_snapshot);
                return Err(e);
            }

            // Build candidate grid: baseline first (to measure baseline servo hum), then symmetric `(Kp, wp/ws)` grid
            let mut grid: Vec<(f64, f64, f64, f64)> =
                vec![(base_x_kp, base_y_kp, base_wp, base_ws)];
            let leso_list: Vec<f64> = if tune_leso {
                let mut ws_cands = vec![3200.0, base_ws.clamp(2800.0, max_safe_ws)];
                let upper = (max_safe_ws / 100.0).floor() * 100.0;
                if upper >= 4200.0 && (upper - base_ws).abs() > 150.0 {
                    ws_cands.push(upper.min(4800.0));
                }
                ws_cands.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
                ws_cands.dedup_by(|a, b| (*a - *b).abs() < 50.0);
                ws_cands
            } else {
                vec![base_ws]
            };
            for &kp in &kp_candidates {
                for &ws in &leso_list {
                    let entry = (kp, kp, ws, ws);
                    if !grid.iter().any(|&(kx, ky, p, s)| {
                        (kx - entry.0).abs() < 1.0
                            && (ky - entry.1).abs() < 1.0
                            && (p - entry.2).abs() < 25.0
                            && (s - entry.3).abs() < 25.0
                    }) {
                        grid.push(entry);
                    }
                }
            }

            let mut baseline_hum: Option<f64> = None;
            let xy_axes = vec!["x".to_string(), "y".to_string()];
            let mut trace_scored_count = 0usize;

            for (idx, &(kpx, kpy, wp, ws)) in grid.iter().enumerate() {
                let apply_res = (|| -> Result<(), String> {
                    self.foc_bus_write_verify_param("x", 0x46, kpx)?;
                    self.foc_bus_write_verify_param("y", 0x46, kpy)?;
                    if (wp - base_wp).abs() > 1.0 || idx > 0 {
                        self.foc_bus_write_verify_param("x", 0x77, wp)?;
                        self.foc_bus_write_verify_param("y", 0x77, wp)?;
                    }
                    if (ws - base_ws).abs() > 1.0 || idx > 0 {
                        self.foc_bus_write_verify_param("x", 0x78, ws)?;
                        self.foc_bus_write_verify_param("y", 0x78, ws)?;
                    }
                    Ok(())
                })();
                if let Err(err_s) = apply_res {
                    let _ = self.restore_foc_ram_snapshot(&ram_snapshot);
                    let _ = self.run_script(&format!(
                        "SET_VELOCITY_LIMIT VELOCITY={saved_vel:.0} ACCEL={saved_accel:.0}"
                    ));
                    return Err(GCodeError::new(err_s));
                }

                // Sweep A: Orthogonal X back-and-forth micro-sweep (`48 mm` span) with optional `1600 Hz` `[lis2dw_k2]`
                // and mid-stroke 10-byte `0x08` symmetric 3-point tracking brackets on X and Y.
                let x_lo = cx - 24.0;
                let x_hi = cx + 24.0;
                let feed = speed_mm_s * 60.0;
                let _ = self.run_script(&format!("G90\nG1 X{x_lo:.2} Y{cy:.2} F15000\nM400"));

                // Arm synchronized on-chip `opcode 0x17` SRAM trace rings on BOTH CoreXY motors
                // (`DECIM=2` -> `3.571 kHz`, `TRIGGER=1` first-microstep sync) so X and Y capture
                // the exact same acceleration + cruise window with zero RS-485 polling skew.
                // Automatically falls back to `0x08` brackets on stock Creality firmware.
                let trace_armed = self.foc_bus_arm_trace("x", 2, true)
                    && self.foc_bus_arm_trace("y", 2, true);

                let mut lis_taken = self.hw.as_mut().and_then(|hw| hw.lis2dw.take());
                let lis_started = if let Some(ref mut lis) = lis_taken {
                    let mut backend = LiveLis2dwBackend::new(self);
                    lis.start_measurements(&mut backend).is_ok()
                } else {
                    false
                };

                let move_res = self.run_script(&format!(
                    "G1 X{x_hi:.2} Y{cy:.2} F{feed:.0}\nG1 X{x_lo:.2} Y{cy:.2} F{feed:.0}\nG1 X{cx:.2} Y{cy:.2} F{feed:.0}"
                ));
                if let Some(ref mut hw) = self.hw {
                    if let Some(ref mut th) = hw.toolhead {
                        let _ = th.flush_step_generation();
                    }
                }

                let mut errs_x = Vec::new();
                let mut errs_y = Vec::new();
                let mut lags_x = Vec::new();
                let mut lags_y = Vec::new();
                let mut peak_iq = 0.0_f64;
                let mut min_vbus = 99.0_f64;

                let poll_iters = if simulated { 2 } else { 3 };
                for _ in 0..poll_iters {
                    if !simulated {
                        std::thread::sleep(Duration::from_millis(35));
                    }
                    if let Some((ex, lx, iqx, vbx)) = self.foc_bus_bracket_sample("x", 40.0) {
                        errs_x.push(ex);
                        lags_x.push(lx);
                        if let Some(iq) = iqx {
                            peak_iq = peak_iq.max(iq);
                        }
                        if let Some(vb) = vbx {
                            if vb > 1.0 {
                                min_vbus = min_vbus.min(vb);
                            }
                        }
                    }
                    if let Some((ey, ly, iqy, vby)) = self.foc_bus_bracket_sample("y", 40.0) {
                        errs_y.push(ey);
                        lags_y.push(ly);
                        if let Some(iq) = iqy {
                            peak_iq = peak_iq.max(iq);
                        }
                        if let Some(vb) = vby {
                            if vb > 1.0 {
                                min_vbus = min_vbus.min(vb);
                            }
                        }
                    }
                }
                let wait_res = self.wait_moves();

                let trace_max_samples = if simulated { 18 } else { 384 };
                let trace_min_samples = if simulated { 12 } else { 64 };
                let trace_pair = if trace_armed && move_res.is_ok() && wait_res.is_ok() {
                    match (
                        self.foc_bus_read_trace("x", trace_max_samples, 40.0),
                        self.foc_bus_read_trace("y", trace_max_samples, 40.0),
                    ) {
                        (Some(tx), Some(ty))
                            if tx.captured >= trace_min_samples
                                && ty.captured >= trace_min_samples =>
                        {
                            match (tx.rms_err_um, ty.rms_err_um) {
                                (Some(rx), Some(ry)) => {
                                    Some((rx, ry, tx.peak_iq_a.max(ty.peak_iq_a)))
                                }
                                _ => None,
                            }
                        }
                        _ => None,
                    }
                } else {
                    None
                };

                let vib_metrics = if let Some(mut lis) = lis_taken.take() {
                    let samples_opt = if lis_started {
                        let mut backend = LiveLis2dwBackend::new(self);
                        lis.finish_measurements(&mut backend).ok()
                    } else {
                        None
                    };
                    if let Some(ref mut hw) = self.hw {
                        hw.lis2dw = Some(lis);
                    }
                    samples_opt.and_then(|s| analyze_lis2dw_servo_sweep(&s, 'x'))
                } else {
                    None
                };

                if move_res.is_err() || wait_res.is_err() {
                    let _ = self.restore_foc_ram_snapshot(&ram_snapshot);
                    let _ = self.run_script(&format!(
                        "SET_VELOCITY_LIMIT VELOCITY={saved_vel:.0} ACCEL={saved_accel:.0}"
                    ));
                    return Err(move_res.err().or(wait_res.err()).unwrap());
                }

                let fault_opt = self.foc_bus_check_faults(&xy_axes).map_err(GCodeError::new)?;
                let faulted = fault_opt.is_some();
                if faulted {
                    if let (Some(mut s), Some(mut t)) = (self.suite.take(), self.bus_transport.take()) {
                        let _ = s.motor_bus.recover_faults(&mut *t, &xy_axes, true);
                        self.suite = Some(s);
                        self.bus_transport = Some(t);
                    }
                }

                if idx == 0 {
                    if let Some(v) = vib_metrics {
                        baseline_hum = Some(v.servo_hum_gt120_rms_mm_s2);
                    }
                }

                let rms_vec = |xs: &[f64]| -> f64 {
                    if xs.is_empty() {
                        0.0
                    } else {
                        (xs.iter().map(|v| v * v).sum::<f64>() / (xs.len() as f64)).sqrt()
                    }
                };
                let mean_vec = |xs: &[f64]| -> f64 {
                    if xs.is_empty() {
                        0.0
                    } else {
                        xs.iter().sum::<f64>() / (xs.len() as f64)
                    }
                };
                let clean_vbus = if min_vbus < 90.0 { min_vbus } else { 24.5 };
                let (eval_err_x, eval_err_y, eval_lag_x, eval_lag_y, eval_peak_iq) =
                    if let Some((rx, ry, trace_iq)) = trace_pair {
                        trace_scored_count += 1;
                        let v_ref = speed_mm_s.max(20.0);
                        (rx, ry, rx / v_ref, ry / v_ref, peak_iq.max(trace_iq))
                    } else {
                        (
                            rms_vec(&errs_x),
                            rms_vec(&errs_y),
                            mean_vec(&lags_x),
                            mean_vec(&lags_y),
                            peak_iq,
                        )
                    };
                let ev = evaluate_corexy_foc_candidate(
                    kpx,
                    kpy,
                    wp,
                    ws,
                    eval_err_x,
                    eval_err_y,
                    eval_lag_x,
                    eval_lag_y,
                    eval_peak_iq,
                    clean_vbus,
                    vib_metrics,
                    baseline_hum,
                    max_safe_ws,
                    faulted,
                );
                evaluations.push(ev);
            }
            if trace_scored_count > 0 {
                self.respond_info(&format!(
                    "FOC_SERVO_AUTOTUNE: scored {trace_scored_count}/{} XY candidates via synchronized 0x17 on-chip traces",
                    evaluations.len()
                ));
            }

            let _ = self.run_script(&format!(
                "SET_VELOCITY_LIMIT VELOCITY={saved_vel:.0} ACCEL={saved_accel:.0}\nG90\nG1 X{cx:.2} Y{cy:.2} F15000\nM400"
            ));

            if let Some(best) = evaluations
                .iter()
                .filter(|e| e.rejected_reason.is_none())
                .min_by(|a, b| {
                    a.cost_score
                        .partial_cmp(&b.cost_score)
                        .unwrap_or(std::cmp::Ordering::Equal)
                })
            {
                best_x_kp = best.pos_kp_x;
                best_y_kp = best.pos_kp_y;
                best_wp = best.leso_wp;
                best_ws = best.leso_ws;
                best_lag_xy_ms = Some(0.0);
            } else {
                let _ = self.restore_foc_ram_snapshot(&ram_snapshot);
                return Err(GCodeError::new(
                    "FOC_SERVO_AUTOTUNE: all XY gain candidates were rejected by safety/hum guards; original RAM parameters restored",
                ));
            }
        }

        // 2. Extruder `E` safe evaluation (never spins cold loaded filament!)
        let mut best_e_kp = base_e_kp;
        let mut meas_lag_e_ms: Option<f64> = None;
        if let Some(e_kp0) = base_e_kp {
            let can_extrude = self
                .hw
                .as_ref()
                .and_then(|h| h.heater_mgr.heaters.get("extruder"))
                .is_some_and(|h| h.can_extrude());
            let fil_detected = self
                .hw
                .as_ref()
                .and_then(|h| h.filament_sensors.get("filament_sensor"))
                .map(|fs| {
                    fs.filament_detected
                        .load(std::sync::atomic::Ordering::Acquire)
                })
                .unwrap_or(true);
            let tune_e_motion = gcmd.get_int_or("TUNE_E_MOTION", 0)? != 0;

            if tune_e_motion && (can_extrude || !fil_detected) {
                let target_e_kp = e_kp0.max(200.0).min(250.0);
                if self
                    .foc_bus_write_verify_param("e", 0x46, target_e_kp)
                    .is_ok()
                {
                    let _ = self.run_script("M83\nG1 E1.2 F480\nG1 E-1.2 F480\nM400");
                    if self
                        .foc_bus_check_faults(&["e".to_string()])
                        .ok()
                        .flatten()
                        .is_none()
                    {
                        best_e_kp = Some(target_e_kp);
                        if let Some((_, le, _, _)) = self.foc_bus_bracket_sample("e", 22.6) {
                            meas_lag_e_ms = Some(le);
                        }
                    } else {
                        let _ = self.foc_bus_write_verify_param("e", 0x46, e_kp0);
                    }
                }
            } else if tune_e_motion && !can_extrude && fil_detected {
                warnings.push(
                    "Skipped active E motion sweep (cold filament detected; read-only E servo delay sync applied)"
                        .to_string(),
                );
            }
        }

        // 3. Apply winning gains into RAM across target axes before mandatory idle `zazen` stability soak
        let apply_winner = (|| -> Result<(), String> {
            if tune_xy {
                self.foc_bus_write_verify_param("x", 0x46, best_x_kp)?;
                self.foc_bus_write_verify_param("y", 0x46, best_y_kp)?;
                self.foc_bus_write_verify_param("x", 0x77, best_wp)?;
                self.foc_bus_write_verify_param("y", 0x77, best_wp)?;
                self.foc_bus_write_verify_param("x", 0x78, best_ws)?;
                self.foc_bus_write_verify_param("y", 0x78, best_ws)?;
            }
            if let Some(ekp) = best_e_kp {
                self.foc_bus_write_verify_param("e", 0x46, ekp)?;
            }
            Ok(())
        })();
        if let Err(err_s) = apply_winner {
            let _ = self.restore_foc_ram_snapshot(&ram_snapshot);
            return Err(GCodeError::new(err_s));
        }

        // 4. Mandatory Idle `zazen` Stability Soak (`0x0c` protection + `0x08` zazen/iq/err/vbus/temp)
        let soak_summary = if soak_s > 0.0 {
            let soak_wall_s = if simulated {
                soak_s.min(0.04)
            } else {
                soak_s
            };
            let poll_step_s = if simulated {
                0.01
            } else {
                (soak_wall_s / 10.0).clamp(0.4, 5.0)
            };
            let t_start = monotonic_sec();
            let mut polls = 0usize;
            let mut zazen_obs: BTreeMap<String, bool> =
                axes.iter().map(|a| (a.clone(), false)).collect();
            let mut max_idle_err_um = 0.0_f64;
            let mut max_idle_iq_a = 0.0_f64;
            let mut min_vbus_v = 99.0_f64;
            let mut max_temp_c = 0.0_f64;
            let mut fail_reason: Option<String> = None;

            loop {
                std::thread::sleep(Duration::from_secs_f64(poll_step_s));
                polls += 1;
                if let Some(fmsg) = self.foc_bus_check_faults(&axes).map_err(GCodeError::new)? {
                    fail_reason = Some(format!("fault latched during idle soak ({fmsg})"));
                    break;
                }
                let (Some(mut suite), Some(mut transport)) =
                    (self.suite.take(), self.bus_transport.take())
                else {
                    break;
                };
                for axis in &axes {
                    let mm_rev = if axis == "e" { 22.6 } else { 40.0 };
                    let sample = {
                        let mut adapter = LiveHostAdapterMut(self);
                        suite
                            .motor_bus
                            .read_motor_telemetry(&mut adapter, &mut *transport, axis, mm_rev)
                            .ok()
                    };
                    if let Some(s) = sample {
                        if s.zazen_active == Some(true) {
                            zazen_obs.insert(axis.clone(), true);
                        }
                        if let Some(eu) = s.pos_err_um {
                            max_idle_err_um = max_idle_err_um.max(eu.abs());
                            if eu.abs() > 65.0 {
                                fail_reason = Some(format!(
                                    "motor {} idle standstill drift {:.1} um exceeds 65 um",
                                    axis.to_ascii_uppercase(),
                                    eu
                                ));
                            }
                        }
                        if let Some(iq) = s.iq_fdb_a {
                            max_idle_iq_a = max_idle_iq_a.max(iq.abs());
                            if iq.abs() > 1.25 {
                                fail_reason = Some(format!(
                                    "motor {} idle holding current {:.3} A exceeds 1.25 A",
                                    axis.to_ascii_uppercase(),
                                    iq
                                ));
                            }
                        }
                        if let Some(vb) = s.vbus_v {
                            if vb > 1.0 {
                                min_vbus_v = min_vbus_v.min(vb);
                            }
                        }
                        if let Some(tc) = s.mcu_temp_c {
                            max_temp_c = max_temp_c.max(tc);
                        }
                    } else {
                        fail_reason = Some(format!(
                            "motor {} telemetry timeout during idle soak",
                            axis.to_ascii_uppercase()
                        ));
                    }
                    if fail_reason.is_some() {
                        break;
                    }
                }
                self.suite = Some(suite);
                self.bus_transport = Some(transport);
                if fail_reason.is_some() || (monotonic_sec() - t_start) >= soak_wall_s {
                    break;
                }
            }

            let summary = ZazenSoakSummary {
                duration_s: (soak_s * 10.0).round() / 10.0,
                polls,
                passed: fail_reason.is_none(),
                zazen_observed: zazen_obs,
                max_idle_err_um: (max_idle_err_um * 100.0).round() / 100.0,
                max_idle_iq_a: (max_idle_iq_a * 1000.0).round() / 1000.0,
                min_vbus_v: if min_vbus_v < 90.0 {
                    (min_vbus_v * 100.0).round() / 100.0
                } else {
                    24.5
                },
                max_temp_c: (max_temp_c * 10.0).round() / 10.0,
                failure_reason: fail_reason.clone(),
            };
            if let Some(reason) = fail_reason {
                let _ = self.restore_foc_ram_snapshot(&ram_snapshot);
                return Err(GCodeError::new(format!(
                    "FOC_SERVO_AUTOTUNE idle zazen soak FAILED ({reason}); restored pre-run RAM gains"
                )));
            }
            Some(summary)
        } else {
            None
        };

        // 5. Compute closed-loop servo group delays & align `Synced PA` `time_offset`
        let xy_kp_eff = 0.5 * (best_x_kp + best_y_kp);
        let tau_xy_s = estimate_servo_group_delay_s(xy_kp_eff, best_ws, ffd_xy, best_lag_xy_ms);
        let e_ws = if tune_e { lookup_snap("e", 0x78) } else { 4000.0 };
        let tau_e_s = best_e_kp.map(|ekp| estimate_servo_group_delay_s(ekp, e_ws, ffd_e, meas_lag_e_ms));
        let mut applied_time_offset_s: Option<f64> = None;

        if !apply_ram {
            let rb_errs = self.restore_foc_ram_snapshot(&ram_snapshot);
            if !rb_errs.is_empty() {
                warnings.push(format!("rollback warnings: {}", rb_errs.join("; ")));
            }
        } else {
            if let Some(ref mut suite) = self.suite {
                if tune_xy {
                    suite.motor_bus.upsert_runtime_param_override("x", 0x46, best_x_kp);
                    suite.motor_bus.upsert_runtime_param_override("y", 0x46, best_y_kp);
                    if (best_wp - base_wp).abs() > 1.0 {
                        suite.motor_bus.upsert_runtime_param_override("x", 0x77, best_wp);
                        suite.motor_bus.upsert_runtime_param_override("y", 0x77, best_wp);
                    }
                    if (best_ws - base_ws).abs() > 1.0 {
                        suite.motor_bus.upsert_runtime_param_override("x", 0x78, best_ws);
                        suite.motor_bus.upsert_runtime_param_override("y", 0x78, best_ws);
                    }
                }
                if let Some(ekp) = best_e_kp {
                    if Some(ekp) != base_e_kp {
                        suite.motor_bus.upsert_runtime_param_override("e", 0x46, ekp);
                    }
                }
            }

            if sync_pa {
                if let Some(te) = tau_e_s {
                    let delta_tau = ((te - tau_xy_s) * 10000.0).round() / 10000.0;
                    let clamped = delta_tau.clamp(-0.015, 0.015);
                    if let Some(ref mut hw) = self.hw {
                        if let Some(ref mut th) = hw.toolhead {
                            let _ = th.set_extruder_time_offset(clamped);
                            applied_time_offset_s = Some(clamped);
                        }
                    }
                }
            }
        }

        // 6. Optional persistence to `SAVE_CONFIG` (`SAVE=1`) and/or `printer-overrides.cfg` (`WRITE_OVERRIDES=1`)
        let mut persisted = false;
        if apply_ram && (save_cfg || write_overrides) {
            let mut kv_triples: Vec<(String, String, String)> = Vec::new();
            if tune_xy {
                kv_triples.push((
                    "k2_motor_bus".into(),
                    "x_controller_pos_loop_pid_param_kp".into(),
                    format!("{best_x_kp:.1}"),
                ));
                kv_triples.push((
                    "k2_motor_bus".into(),
                    "y_controller_pos_loop_pid_param_kp".into(),
                    format!("{best_y_kp:.1}"),
                ));
                if (best_wp - 4000.0).abs() > 1.0 || (best_wp - base_wp).abs() > 1.0 {
                    kv_triples.push((
                        "k2_motor_bus".into(),
                        "x_controller_leso_param_wp".into(),
                        format!("{best_wp:.1}"),
                    ));
                    kv_triples.push((
                        "k2_motor_bus".into(),
                        "y_controller_leso_param_wp".into(),
                        format!("{best_wp:.1}"),
                    ));
                }
                if (best_ws - 4000.0).abs() > 1.0 || (best_ws - base_ws).abs() > 1.0 {
                    kv_triples.push((
                        "k2_motor_bus".into(),
                        "x_controller_leso_param_ws".into(),
                        format!("{best_ws:.1}"),
                    ));
                    kv_triples.push((
                        "k2_motor_bus".into(),
                        "y_controller_leso_param_ws".into(),
                        format!("{best_ws:.1}"),
                    ));
                }
            }
            if let Some(ekp) = best_e_kp {
                if Some(ekp) != base_e_kp {
                    kv_triples.push((
                        "k2_motor_bus".into(),
                        "e_controller_pos_loop_pid_param_kp".into(),
                        format!("{ekp:.1}"),
                    ));
                }
            }
            if let Some(toff) = applied_time_offset_s {
                kv_triples.push(("extruder".into(), "time_offset".into(), format!("{toff:.4}")));
            }

            if save_cfg {
                for (sec, k, v) in &kv_triples {
                    self.config.set_save_config(sec, k, v.clone());
                }
                persisted = true;
            }
            if write_overrides {
                let ov_path = resolve_config_dir(&self.config).join("printer-overrides.cfg");
                let existing = fs::read_to_string(&ov_path).unwrap_or_default();
                let refs: Vec<(&str, &str, &str)> = kv_triples
                    .iter()
                    .map(|(s, k, v)| (s.as_str(), k.as_str(), v.as_str()))
                    .collect();
                let updated = upsert_ini_overrides_text(&existing, &refs);
                let tmp_path = ov_path.with_extension("cfg.foc_tmp");
                fs::write(&tmp_path, updated.as_bytes())
                    .and_then(|_| fs::rename(&tmp_path, &ov_path))
                    .map_err(|e| {
                        GCodeError::new(format!(
                            "FOC_SERVO_AUTOTUNE failed writing {}: {e}",
                            ov_path.display()
                        ))
                    })?;
                // Also mirror into in-memory effective config so `[homing_override]` Jinja2 sees updated `x_kp` immediately
                for (sec, k, v) in &kv_triples {
                    self.config.set_save_config(sec, k, v.clone());
                }
                persisted = true;
            }
        }

        let now_unix = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| (d.as_secs_f64() * 10.0).round() / 10.0)
            .unwrap_or(0.0);

        let report = FocServoAutotuneReport {
            timestamp_unix: now_unix,
            ok: true,
            axes,
            baseline_x_kp: base_x_kp,
            baseline_y_kp: base_y_kp,
            baseline_e_kp: base_e_kp,
            tuned_x_kp: best_x_kp,
            tuned_y_kp: best_y_kp,
            tuned_e_kp: best_e_kp,
            tuned_leso_wp: best_wp,
            tuned_leso_ws: best_ws,
            tuned_leso_b0k: base_b0k,
            tau_servo_xy_ms: ((tau_xy_s * 1000.0) * 100.0).round() / 100.0,
            tau_servo_e_ms: tau_e_s.map(|t| ((t * 1000.0) * 100.0).round() / 100.0),
            synced_pa_time_offset_s: applied_time_offset_s,
            applied_ram: apply_ram,
            persisted_config: persisted,
            soak: soak_summary,
            candidates: evaluations,
            warnings,
        };

        let summary = if let Some(ref mut hw) = self.hw {
            let _ = hw.foc_autotune.record_and_save(report);
            hw.foc_autotune.format_status()
        } else {
            "FOC servo autotune complete".to_string()
        };
        self.refresh_cached_suite_statuses();
        self.slow_telemetry_dirty.store(true, Ordering::Release);
        self.respond_info(&summary);
        Ok(())
    }
}

// ============================================================================
// Live Hardware Backends for `PrtouchDriver`, `K2ZAlignDriver`, `Lis2dwK2Driver`, `K2BeltTensionDriver`
// ============================================================================

struct LivePrtouchBackend<'a> {
    host: &'a mut GCodeHost,
}

impl<'a> PrtouchBackend for LivePrtouchBackend<'a> {
    fn pres_clock_freq(&self) -> f64 {
        self.host
            .hw
            .as_ref()
            .and_then(|h| h.prtouch_pres_mcu.as_ref())
            .map(|m| m.mcu_freq())
            .unwrap_or(120_000_000.0)
    }
    fn step_clock_freq(&self) -> f64 {
        self.host
            .hw
            .as_ref()
            .and_then(|h| h.prtouch_step_mcu.as_ref())
            .map(|m| m.mcu_freq())
            .unwrap_or(120_000_000.0)
    }
    fn start_prtouch_step(&mut self, oid: u8, acq_tick: u32) -> Result<PrtouchAck, String> {
        let Some(mcu) = self
            .host
            .hw
            .as_ref()
            .and_then(|h| h.prtouch_step_mcu.clone())
        else {
            return Ok(PrtouchAck {
                oid,
                err: 0,
                expar0: 0,
                expar1: 0,
            });
        };
        if mcu.is_fileoutput() {
            return Ok(PrtouchAck {
                oid,
                err: 0,
                expar0: 0,
                expar1: 0,
            });
        }
        let cmd = format!("start_prtouch_step oid={} aqc_tick={}", oid, acq_tick);
        let resp = mcu
            .serial
            .send_with_response(&cmd, "ack_prtouch", Some(oid as u32), mcu.command_timeout)
            .map_err(|e| e.to_string())?;
        Ok(PrtouchAck {
            oid,
            err: resp.msg.get_u32("err").unwrap_or(0) as u8,
            expar0: resp.msg.get_u32("expar0").unwrap_or(0),
            expar1: resp.msg.get_u32("expar1").unwrap_or(0),
        })
    }
    fn stop_prtouch_step(&mut self, oid: u8) -> Result<(), String> {
        if let Some(mcu) = self
            .host
            .hw
            .as_ref()
            .and_then(|h| h.prtouch_step_mcu.as_ref())
        {
            if let Ok(b) = mcu
                .serial
                .msgparser
                .read()
                .unwrap()
                .create_command(&format!("stop_prtouch_step oid={}", oid))
            {
                mcu.serial.raw_send(&b, 0, 0, None);
            }
        }
        Ok(())
    }
    fn read_prtouch_step(
        &mut self,
        oid: u8,
        idx: u8,
        len: u8,
    ) -> Result<PrtouchStepPacket, String> {
        let Some(mcu) = self
            .host
            .hw
            .as_ref()
            .and_then(|h| h.prtouch_step_mcu.clone())
        else {
            return Ok(PrtouchStepPacket {
                oid,
                buf_len: 0,
                idx,
                len: 0,
                ticks: Vec::new(),
                datas: Vec::new(),
            });
        };
        if mcu.is_fileoutput() {
            return Ok(PrtouchStepPacket {
                oid,
                buf_len: 0,
                idx,
                len: 0,
                ticks: Vec::new(),
                datas: Vec::new(),
            });
        }
        let cmd = format!("read_prtouch_step oid={} idx={} len={}", oid, idx, len);
        let resp = mcu
            .serial
            .send_with_response(
                &cmd,
                "resault_prtouch_step",
                Some(oid as u32),
                mcu.command_timeout,
            )
            .map_err(|e| e.to_string())?;
        Ok(PrtouchStepPacket {
            oid,
            buf_len: resp.msg.get_u32("buf_len").unwrap_or(0) as u8,
            idx: resp.msg.get_u32("idx").unwrap_or(idx as u32) as u8,
            len: resp.msg.get_u32("len").unwrap_or(0) as u8,
            ticks: resp.msg.get_bytes("ticks").unwrap_or(&[]).to_vec(),
            datas: resp.msg.get_bytes("datas").unwrap_or(&[]).to_vec(),
        })
    }
    fn start_prtouch_pres(&mut self, p: StartPresParams) -> Result<PrtouchAck, String> {
        let Some(mcu) = self
            .host
            .hw
            .as_ref()
            .and_then(|h| h.prtouch_pres_mcu.clone())
        else {
            return Ok(PrtouchAck {
                oid: p.oid,
                err: 0,
                expar0: 0,
                expar1: 0,
            });
        };
        if mcu.is_fileoutput() {
            return Ok(PrtouchAck {
                oid: p.oid,
                err: 0,
                expar0: 0,
                expar1: 0,
            });
        }
        let cmd = format!(
            "start_prtouch_pres oid={} cfg_regs={} acq_tick={} ned_tftr={} ned_hftr={} ned_lftr={} min_hold={} max_hold={} add_hold={} lmt_dead={}",
            p.oid, p.cfg_regs, p.acq_tick, p.ned_tftr, p.ned_hftr, p.ned_lftr, p.min_hold, p.max_hold, p.add_hold, p.lmt_dead
        );
        // Cap HX711 RPC wait during active printing so a dropped packet can never stall `CPU1`
        // long enough to drain the 1.0 s step buffer (`Stepper too far in past`).
        let rpc_timeout = if self.host.print_stats.state == "printing" {
            mcu.command_timeout.min(Duration::from_millis(250))
        } else {
            mcu.command_timeout
        };
        let resp = mcu
            .serial
            .send_with_response(&cmd, "ack_prtouch", Some(p.oid as u32), rpc_timeout)
            .map_err(|e| e.to_string())?;
        Ok(PrtouchAck {
            oid: p.oid,
            err: resp.msg.get_u32("err").unwrap_or(0) as u8,
            expar0: resp.msg.get_u32("expar0").unwrap_or(0),
            expar1: resp.msg.get_u32("expar1").unwrap_or(0),
        })
    }
    fn stop_prtouch_pres(&mut self, oid: u8, sta_swap: u8) -> Result<(), String> {
        if let Some(mcu) = self
            .host
            .hw
            .as_ref()
            .and_then(|h| h.prtouch_pres_mcu.as_ref())
        {
            if let Ok(b) = mcu.serial.msgparser.read().unwrap().create_command(&format!(
                "stop_prtouch_pres oid={} sta_swap={}",
                oid, sta_swap
            )) {
                mcu.serial.raw_send(&b, 0, 0, None);
            }
        }
        Ok(())
    }
    fn read_prtouch_pres(
        &mut self,
        oid: u8,
        is_src: u8,
        ch: u8,
        idx: u8,
        len: u8,
    ) -> Result<PrtouchPresPacket, String> {
        let Some(mcu) = self
            .host
            .hw
            .as_ref()
            .and_then(|h| h.prtouch_pres_mcu.clone())
        else {
            return Ok(PrtouchPresPacket {
                oid,
                tri_chxs: 0,
                buf_len: 0,
                ch,
                idx,
                len: 0,
                ticks: Vec::new(),
                datas: Vec::new(),
            });
        };
        if mcu.is_fileoutput() {
            return Ok(PrtouchPresPacket {
                oid,
                tri_chxs: 0,
                buf_len: 0,
                ch,
                idx,
                len: 0,
                ticks: Vec::new(),
                datas: Vec::new(),
            });
        }
        let cmd = format!(
            "read_prtouch_pres oid={} is_src={} ch={} idx={} len={}",
            oid, is_src, ch, idx, len
        );
        let rpc_timeout = if self.host.print_stats.state == "printing" {
            mcu.command_timeout.min(Duration::from_millis(250))
        } else {
            mcu.command_timeout
        };
        let resp = mcu
            .serial
            .send_with_response(
                &cmd,
                "resault_prtouch_pres",
                Some(oid as u32),
                rpc_timeout,
            )
            .map_err(|e| e.to_string())?;
        Ok(PrtouchPresPacket {
            oid,
            tri_chxs: resp.msg.get_u32("tri_chxs").unwrap_or(0) as u8,
            buf_len: resp.msg.get_u32("buf_len").unwrap_or(0) as u8,
            ch: resp.msg.get_u32("ch").unwrap_or(ch as u32) as u8,
            idx: resp.msg.get_u32("idx").unwrap_or(idx as u32) as u8,
            len: resp.msg.get_u32("len").unwrap_or(0) as u8,
            ticks: resp.msg.get_bytes("ticks").unwrap_or(&[]).to_vec(),
            datas: resp.msg.get_bytes("datas").unwrap_or(&[]).to_vec(),
        })
    }
    fn swap_pin_triggered(&mut self) -> Result<bool, String> {
        let Some(ref hw) = self.host.hw else {
            return Ok(false);
        };
        let Some(es) = hw.endstops.get(&'z') else {
            return Ok(false);
        };
        es.query_state().map_err(|e| e.to_string())
    }
    fn pause_seconds(&mut self, seconds: f64) {
        if seconds > 0.0 && !self.host.is_all_mcus_simulated() {
            std::thread::sleep(Duration::from_secs_f64(seconds));
        }
    }
    fn get_position(&self) -> [f64; 3] {
        let p = self.host.live_toolhead_position();
        [p[0], p[1], p[2]]
    }
    fn set_z_position(&mut self, new_z: f64, mark_homed: bool) {
        let mut p = self.host.live_toolhead_position();
        p[2] = new_z;
        if let Some(ref mut hw) = self.host.hw {
            if let Some(ref mut th) = hw.toolhead {
                let _ = th.set_position(p, if mark_homed { "z" } else { "" });
            }
        }
        self.host.gcode_move.position = p;
        self.host.gcode_move.gcode_position[2] = new_z - self.host.gcode_move.homing_origin[2];
        if mark_homed && !self.host.gcode_move.homed_axes.contains('z') {
            self.host.gcode_move.homed_axes.push('z');
        }
    }
    fn clear_z_homing_state(&mut self) {
        if let Some(ref mut hw) = self.host.hw {
            if let Some(ref mut th) = hw.toolhead {
                th.clear_homing_state("z");
            }
        }
        self.host.gcode_move.homed_axes = self.host.gcode_move.homed_axes.replace('z', "");
    }
    fn manual_move(&mut self, target: [Option<f64>; 3], speed: f64) -> Result<(), String> {
        let mut p = self.host.live_toolhead_position();
        for i in 0..3 {
            if let Some(v) = target[i] {
                p[i] = v;
            }
        }
        if let Some(ref mut hw) = self.host.hw {
            if let Some(ref mut th) = hw.toolhead {
                th.move_to(p, speed.max(0.5)).map_err(|e| e.to_string())?;
            }
        }
        self.host.gcode_move.position = p;
        for i in 0..3 {
            self.host.gcode_move.gcode_position[i] = p[i] - self.host.gcode_move.homing_origin[i];
        }
        self.host.wait_moves().map_err(|e| e.0)
    }
    fn run_trsync_probing_z(&mut self, target_z: f64, speed: f64) -> Result<Option<f64>, String> {
        let z_min = self.host.gcode_move.axis_minimum[2];
        let z_max = self.host.gcode_move.axis_maximum[2];
        let Some(ref mut hw) = self.host.hw else {
            return Ok(None);
        };
        let (Some(ref mut th), Some(es)) = (&mut hw.toolhead, hw.endstops.get(&'z')) else {
            return Ok(None);
        };
        let mut tgt = th.position();
        tgt[2] = target_z.clamp(z_min, z_max);
        let hres = es
            .home_move(th, tgt, speed.max(0.25), 0.000_015, 4, 0.0)
            .map_err(|e| e.to_string())?;
        self.host.gcode_move.position = th.position();
        self.host.gcode_move.gcode_position[2] =
            self.host.gcode_move.position[2] - self.host.gcode_move.homing_origin[2];
        if hres.forced_stop {
            return Err("Probing stopped by force_stop_homing".into());
        }
        if hres.triggered {
            Ok(Some(hres.trigger_pos[2]))
        } else {
            Ok(None)
        }
    }
    fn extruder_temp(&self) -> f64 {
        self.host.read_any_sensor_temp("extruder").unwrap_or(140.0)
    }
    fn homed_axes(&self) -> &str {
        &self.host.gcode_move.homed_axes
    }
}

struct LiveZAlignBackend<'a> {
    host: &'a mut GCodeHost,
}

impl<'a> ZAlignBackend for LiveZAlignBackend<'a> {
    fn clock_freq(&self) -> f64 {
        self.host
            .hw
            .as_ref()
            .and_then(|h| h.z_align_mcu.as_ref())
            .map(|m| m.mcu_freq())
            .unwrap_or(120_000_000.0)
    }
    fn print_state(&self) -> (&str, f64) {
        let (_total_dur, print_dur) = self.host.print_stats.durations(monotonic_sec());
        (self.host.print_stats.state, print_dur)
    }
    fn is_preprint_startup(&self) -> bool {
        self.host.print_stats.state == "printing"
            && self.host.print_stats.current_layer.unwrap_or(0) <= 0
            && self
                .host
                .active_macro_stack
                .iter()
                .any(|m| m == "START_PRINT" || m == "PRINT_START")
    }
    fn homed_axes(&self) -> &str {
        &self.host.gcode_move.homed_axes
    }
    fn get_position(&self) -> [f64; 3] {
        let p = self.host.live_toolhead_position();
        [p[0], p[1], p[2]]
    }
    fn set_z_position(&mut self, z: f64, mark_homed: bool) {
        let mut p = self.host.live_toolhead_position();
        p[2] = z;
        if let Some(ref mut hw) = self.host.hw {
            if let Some(ref mut th) = hw.toolhead {
                let _ = th.set_position(p, if mark_homed { "z" } else { "" });
            }
        }
        self.host.gcode_move.position = p;
        self.host.gcode_move.gcode_position[2] = z - self.host.gcode_move.homing_origin[2];
        if mark_homed && !self.host.gcode_move.homed_axes.contains('z') {
            self.host.gcode_move.homed_axes.push('z');
        }
    }
    fn clear_z_homing_state(&mut self) {
        if let Some(ref mut hw) = self.host.hw {
            if let Some(ref mut th) = hw.toolhead {
                th.clear_homing_state("z");
            }
        }
        self.host.gcode_move.homed_axes = self.host.gcode_move.homed_axes.replace('z', "");
    }
    fn enable_z_stepper(&mut self, stepper_name: &str) -> Result<(), String> {
        if let Some(ref mut hw) = self.host.hw {
            if let Some(ref mut th) = hw.toolhead {
                let pt = th.get_last_move_time().map_err(|e| e.to_string())?;
                th.stepper_enable
                    .set_motors_enable(&[stepper_name.to_string()], pt, true)
                    .map_err(|e| e.to_string())?;
            }
        }
        Ok(())
    }
    fn manual_move_z(&mut self, target_z: f64, speed: f64) -> Result<(), String> {
        let mut p = self.host.live_toolhead_position();
        p[2] = target_z;
        if let Some(ref mut hw) = self.host.hw {
            if let Some(ref mut th) = hw.toolhead {
                th.move_to(p, speed.max(0.5)).map_err(|e| e.to_string())?;
            }
        }
        self.host.gcode_move.position = p;
        self.host.gcode_move.gcode_position[2] = target_z - self.host.gcode_move.homing_origin[2];
        self.host.wait_moves().map_err(|e| e.0)
    }
    fn z_stepper_mcu_positions(&self) -> BTreeMap<String, i64> {
        let mut out = BTreeMap::new();
        if let Some(ref hw) = self.host.hw {
            if let Some(ref th) = hw.toolhead {
                for st in &th.steppers {
                    if st.is_active_axis(b'z') {
                        out.insert(st.name.clone(), st.get_mcu_position());
                    }
                }
            }
        }
        out
    }
    fn read_optical_switches(&mut self) -> Vec<bool> {
        let Some(ref hw) = self.host.hw else {
            return vec![false, false];
        };
        let Some(ref mcu) = hw.z_align_mcu else {
            return vec![false, false];
        };
        if mcu.is_fileoutput() {
            return vec![false, false];
        }
        vec![
            query_mcu_gpio_pin(mcu, 0, "PA15").map(|v| v == 0).unwrap_or(false),
            query_mcu_gpio_pin(mcu, 0, "PA8").map(|v| v == 0).unwrap_or(false),
        ]
    }
    fn run_query_z_align(
        &mut self,
        oid: u8,
        timings: ZAlignTimings,
        filter_cnt: u8,
        timeout_sec: f64,
    ) -> Result<ZAlignQueryOutcome, String> {
        // Ensure prior toolhead moves & `!PA9` stepper-enable `queue_digital_out` have
        // physically executed on the MCU before `query_z_align` drives Z step pins directly.
        self.host.wait_moves().map_err(|e| e.0)?;
        let Some(ref hw) = self.host.hw else {
            return Ok(ZAlignQueryOutcome::Status {
                flag: 1,
                delta_error1: 0,
            });
        };
        let Some(mcu) = hw.z_align_mcu.clone() else {
            return Ok(ZAlignQueryOutcome::Status {
                flag: 1,
                delta_error1: 0,
            });
        };
        if mcu.is_fileoutput() {
            return Ok(ZAlignQueryOutcome::Status {
                flag: 1,
                delta_error1: 0,
            });
        }
        if mcu.is_shutdown() {
            let reason = self
                .host
                .check_and_propagate_mcu_shutdown()
                .unwrap_or_else(|| format!("MCU '{}' is shutdown", mcu.name));
            return Err(reason);
        }
        let rx_arc = Arc::clone(&hw.z_align_status_rx);
        let abort_flag = Arc::clone(&hw.z_align_abort_flag);
        *rx_arc.lock().unwrap() = None;

        // Snapshot all configured Z stepper `(step_pin, dir_pin)` hardware GPIO levels before
        // `query_z_align` mutates `PB6`/`PB5`/`PB15`/`PA1` directly outside `stepper.c`, and
        // restore them (`step_pin` first, then `dir_pin`) right after `query_z_align` finishes
        // so `stepper.c`'s `SF_LAST_DIR` toggle invariant (`ODR ^= bit`) never desyncs across
        // asymmetric `Z_TILT_ADJUST` moves!
        let mut z_pin_pairs: Vec<(String, String)> = Vec::new();
        let mut z_dir_pairs: Vec<(String, String)> = Vec::new();
        for (name, sc) in &hw.stepper_configs {
            if name == "stepper_z" || name.starts_with("stepper_z") {
                let sp = (sc.step_pin.chip_name.clone(), sc.step_pin.pin.clone());
                if hw.wake_pins.contains_key(&sp) && !z_pin_pairs.contains(&sp) {
                    z_pin_pairs.push(sp);
                }
                let dp = (sc.dir_pin.chip_name.clone(), sc.dir_pin.pin.clone());
                if hw.wake_pins.contains_key(&dp) && !z_dir_pairs.contains(&dp) {
                    z_dir_pairs.push(dp);
                }
            }
        }
        z_pin_pairs.extend(z_dir_pairs);
        let mut saved_z_gpios: Vec<(String, String, u8)> = Vec::with_capacity(z_pin_pairs.len());
        for (chip, pin) in z_pin_pairs {
            if let Ok(lvl) = self.host.query_wake_pin_gpio(&chip, &pin) {
                saved_z_gpios.push((chip, pin, lvl));
            }
        }

        let cmd = format!(
            "query_z_align oid={} enable=1 quickSpeed={} slowSpeed={} risingDist={} filterCnt={} safeDist={}",
            oid,
            timings.quick_speed_ticks,
            timings.slow_speed_ticks,
            timings.rising_dist_steps,
            filter_cnt,
            timings.safe_dist_steps
        );
        let bytes = mcu
            .serial
            .msgparser
            .read()
            .unwrap()
            .create_command(&cmd)
            .map_err(|e| e.to_string())?;
        mcu.serial.raw_send(&bytes, 0, 0, None);

        let deadline = monotonic_sec() + timeout_sec.max(0.5);
        let outcome = loop {
            if mcu.is_shutdown() {
                let reason = self
                    .host
                    .check_and_propagate_mcu_shutdown()
                    .unwrap_or_else(|| format!("MCU '{}' is shutdown", mcu.name));
                break Err(reason);
            }
            if abort_flag.swap(false, Ordering::AcqRel) {
                break Ok(ZAlignQueryOutcome::Aborted);
            }
            if let Some((flag, delta)) = rx_arc.lock().unwrap().take() {
                break Ok(ZAlignQueryOutcome::Status {
                    flag,
                    delta_error1: delta,
                });
            }
            if monotonic_sec() >= deadline {
                break Ok(ZAlignQueryOutcome::Timeout);
            }
            std::thread::sleep(Duration::from_millis(10));
        };

        if !mcu.is_shutdown() {
            for (chip, pin, lvl) in &saved_z_gpios {
                let _ = self.host.write_wake_pin_gpio(chip, pin, *lvl);
            }
            if matches!(outcome, Ok(ZAlignQueryOutcome::Status { flag: 1, .. })) {
                if let Some(ref mut hw) = self.host.hw {
                    if let Some(ref mut th) = hw.toolhead {
                        let _ = th.resync_z_steppers_after_z_align();
                    }
                }
            }
        }
        outcome
    }
    fn send_z_align_force_stop(&mut self, oid: u8) -> Result<(), String> {
        if let Some(mcu) = self.host.hw.as_ref().and_then(|h| h.z_align_mcu.as_ref()) {
            if let Ok(b) = mcu
                .serial
                .msgparser
                .read()
                .unwrap()
                .create_command(&format!("z_align_force_stop oid={}", oid))
            {
                mcu.serial.raw_send(&b, 0, 0, None);
            }
        }
        Ok(())
    }
}

struct LiveLis2dwBackend<'a> {
    host: &'a mut GCodeHost,
    sim_regs: [u8; 128],
}

impl<'a> LiveLis2dwBackend<'a> {
    fn new(host: &'a mut GCodeHost) -> Self {
        let mut sim_regs = [0u8; 128];
        sim_regs[0x0f] = 0x44; // WHO_AM_I
        Self { host, sim_regs }
    }
}

impl<'a> Lis2dwBackend for LiveLis2dwBackend<'a> {
    fn spi_read_reg(&mut self, reg: u8) -> Result<u8, String> {
        let idx = (reg & 0x7f) as usize;
        let Some(ref hw) = self.host.hw else {
            return Ok(self.sim_regs[idx]);
        };
        let Some(ref mcu) = hw.lis2dw_mcu else {
            return Ok(self.sim_regs[idx]);
        };
        if mcu.is_fileoutput() {
            return Ok(self.sim_regs[idx]);
        }
        let spi_oid = hw.lis2dw_spi_oid;
        let cmd_bytes = mcu
            .serial
            .msgparser
            .read()
            .unwrap()
            .lookup_command("spi_transfer oid=%c data=%*s")
            .map_err(|e| e.to_string())?
            .encode(&[
                ParamValue::Int(spi_oid as i64),
                ParamValue::Bytes(vec![reg | 0x80, 0x00]),
            ])
            .map_err(|e| e.to_string())?;
        let resp = mcu
            .serial
            .send_bytes_with_response(
                &cmd_bytes,
                "spi_transfer_response",
                Some(spi_oid),
                mcu.command_timeout,
            )
            .map_err(|e| e.to_string())?;
        let bytes = resp.msg.get_bytes("response").unwrap_or(&[]);
        Ok(bytes.get(1).copied().unwrap_or(0))
    }
    fn spi_write_reg(&mut self, reg: u8, val: u8) -> Result<(), String> {
        self.sim_regs[(reg & 0x7f) as usize] = val;
        let Some(ref hw) = self.host.hw else {
            return Ok(());
        };
        let Some(ref mcu) = hw.lis2dw_mcu else {
            return Ok(());
        };
        if mcu.is_fileoutput() {
            return Ok(());
        }
        let spi_oid = hw.lis2dw_spi_oid;
        let cmd_bytes = mcu
            .serial
            .msgparser
            .read()
            .unwrap()
            .lookup_command("spi_send oid=%c data=%*s")
            .map_err(|e| e.to_string())?
            .encode(&[
                ParamValue::Int(spi_oid as i64),
                ParamValue::Bytes(vec![reg & 0x7f, val]),
            ])
            .map_err(|e| e.to_string())?;
        mcu.serial.raw_send(&cmd_bytes, 0, 0, None);
        Ok(())
    }
    fn send_query_lis2dw(&mut self, oid: u8, clock: u32, rest_ticks: u32) -> Result<(), String> {
        if let Some(mcu) = self.host.hw.as_ref().and_then(|h| h.lis2dw_mcu.as_ref()) {
            let cmd = format!(
                "query_lis2dw oid={} clock={} rest_ticks={}",
                oid, clock, rest_ticks
            );
            let b = mcu
                .serial
                .msgparser
                .read()
                .unwrap()
                .create_command(&cmd)
                .map_err(|e| e.to_string())?;
            mcu.serial.raw_send(&b, 0, 0, None);
        }
        Ok(())
    }
    fn query_lis2dw_status(&mut self, oid: u8) -> Result<Lis2dwStatusReply, String> {
        let Some(mcu) = self.host.hw.as_ref().and_then(|h| h.lis2dw_mcu.clone()) else {
            return Ok(Lis2dwStatusReply {
                clock: 0,
                query_ticks: 75_000,
                next_sequence: 1,
                buffered: 0,
                fifo: 0,
                limit_count: 0,
            });
        };
        if mcu.is_fileoutput() {
            return Ok(Lis2dwStatusReply {
                clock: 120_000_000,
                query_ticks: 75_000,
                next_sequence: 1,
                buffered: 0,
                fifo: 0,
                limit_count: 0,
            });
        }
        let cmd = format!("query_lis2dw_status oid={}", oid);
        let resp = mcu
            .serial
            .send_with_response(&cmd, "lis2dw_status", Some(oid as u32), mcu.command_timeout)
            .map_err(|e| e.to_string())?;
        Ok(Lis2dwStatusReply {
            clock: resp.msg.get_u32("clock").unwrap_or(0),
            query_ticks: resp.msg.get_u32("query_ticks").unwrap_or(0),
            next_sequence: resp.msg.get_u32("next_sequence").unwrap_or(0) as u16,
            buffered: resp.msg.get_u32("buffered").unwrap_or(0) as u8,
            fifo: resp.msg.get_u32("fifo").unwrap_or(0) as u8,
            limit_count: resp.msg.get_u32("limit_count").unwrap_or(0) as u16,
        })
    }
    fn drain_lis2dw_blocks(&mut self) -> Vec<Lis2dwRawBlock> {
        let Some(ref hw) = self.host.hw else {
            return Vec::new();
        };
        let mut g = hw.lis2dw_blocks.lock().unwrap();
        if g.is_empty() && self.host.is_all_mcus_simulated() {
            return vec![Lis2dwRawBlock {
                sequence: 0,
                data: vec![0u8; 6],
            }];
        }
        std::mem::take(&mut *g)
    }
    fn clock32_to_print_time(&self, clock32: u32) -> f64 {
        self.host
            .hw
            .as_ref()
            .and_then(|h| h.lis2dw_mcu.as_ref())
            .map(|m| m.clock_to_print_time(m.clock32_to_clock64(clock32)))
            .unwrap_or(0.0)
    }
    fn estimated_print_time(&self) -> f64 {
        let raw_now = k2chelper::get_monotonic();
        self.host
            .hw
            .as_ref()
            .and_then(|h| h.lis2dw_mcu.as_ref())
            .map(|m| m.estimated_print_time(raw_now))
            .unwrap_or(raw_now)
    }
    fn seconds_to_clock(&self, secs: f64) -> u32 {
        self.host
            .hw
            .as_ref()
            .and_then(|h| h.lis2dw_mcu.as_ref())
            .map(|m| m.seconds_to_clock(secs) as u32)
            .unwrap_or((secs * 120_000_000.0) as u32)
    }
    fn print_time_to_clock(&self, print_time: f64) -> u64 {
        self.host
            .hw
            .as_ref()
            .and_then(|h| h.lis2dw_mcu.as_ref())
            .map(|m| m.print_time_to_clock(print_time))
            .unwrap_or_else(|| self.seconds_to_clock(print_time) as u64)
    }
    fn dwell_for_samples(&mut self, duration_sec: f64) {
        if duration_sec > 0.0 && !self.host.is_all_mcus_simulated() {
            std::thread::sleep(Duration::from_secs_f64(duration_sec));
        }
    }
}

struct LiveBeltTensionBackend<'a> {
    host: &'a mut GCodeHost,
}

impl<'a> BeltTensionBusBackend for LiveBeltTensionBackend<'a> {
    fn xfer_frame(&mut self, addr: u8, tx_frame: &[u8], is_read: bool) -> Result<Vec<u8>, String> {
        let Some(ref mut transport) = self.host.bus_transport else {
            return Err("No [k2_motor_bus] transport configured for belt tensioners".into());
        };
        if tx_frame.len() < 5 {
            return Err("belt tension frame too short".into());
        }
        let payload = &tx_frame[3..tx_frame.len() - 1];
        let out = transport.rs485_xfer(
            addr,
            payload,
            64,
            500,
            k2busd::bus::CheckMode::Strict,
            Some(is_read),
        )?;
        Ok(out.resp)
    }
    fn pause_seconds(&mut self, seconds: f64) {
        if seconds > 0.0 && !self.host.is_all_mcus_simulated() {
            std::thread::sleep(Duration::from_secs_f64(seconds));
        }
    }
    fn run_gcode_script(&mut self, script: &str) -> Result<(), String> {
        self.host.run_script(script).map_err(|e| e.0)
    }
    fn homed_axes(&self) -> &str {
        &self.host.gcode_move.homed_axes
    }
    fn toolhead_position(&self) -> [f64; 3] {
        let p = self.host.live_toolhead_position();
        [p[0], p[1], p[2]]
    }
    fn axis_limits(&self) -> ([f64; 3], [f64; 3]) {
        (
            [
                self.host.gcode_move.axis_minimum[0],
                self.host.gcode_move.axis_minimum[1],
                self.host.gcode_move.axis_minimum[2],
            ],
            [
                self.host.gcode_move.axis_maximum[0],
                self.host.gcode_move.axis_maximum[1],
                self.host.gcode_move.axis_maximum[2],
            ],
        )
    }
    fn cfs_purge_safe_y(&self) -> Option<f64> {
        self.host.suite.as_ref().map(|s| s.cfs.cfg.purge_safe_y)
    }
    fn has_hark_maintenance(&self) -> bool {
        self.host.config.has_section("hark_maintenance")
    }
}

impl GCodeHost {
    fn resolve_resonance_probe_point(&self, point_arg: Option<&str>) -> Result<[f64; 3], GCodeError> {
        let raw = if let Some(p) = point_arg {
            p.to_string()
        } else if let Ok(cfg_pts) = self.config.get_multiline("resonance_tester", "probe_points") {
            cfg_pts
                .lines()
                .map(str::trim)
                .find(|l| !l.is_empty())
                .unwrap_or("175, 175, 20")
                .to_string()
        } else {
            let cur = self.live_toolhead_position();
            return Ok([cur[0], cur[1], cur[2]]);
        };
        let vals: Vec<f64> = raw
            .split(',')
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(|s| {
                s.parse::<f64>()
                    .map_err(|_| GCodeError::new(format!("Invalid POINT={:?}", raw)))
            })
            .collect::<Result<Vec<_>, _>>()?;
        if vals.len() != 3 || vals.iter().any(|v| !v.is_finite()) {
            return Err(GCodeError::new(format!(
                "POINT must have 3 finite coordinates, got {:?}",
                raw
            )));
        }
        Ok([vals[0], vals[1], vals[2]])
    }

    /// Flush all queued lookahead / step-generation moves and wait until the primary MCU
    /// wall-clock `estimated_print_time` catches up (`klippy/toolhead.py:wait_moves`).
    ///
    /// On live/SIL MCUs, stream compressed steps incrementally ahead of `estimated_print_time`
    /// (`note_lookahead_step_generation`) instead of calling `flush_step_generation()` upfront,
    /// so long extrudes (e.g. 30 s `LOAD_FILAMENT` purges) never stall CPU1 past `BUFFER_TIME_START`.
    fn wait_moves(&mut self) -> Result<(), GCodeError> {
        let sim = self.is_all_mcus_simulated();
        let mut end_pt = 0.0;
        if let Some(ref mut hw) = self.hw {
            if let Some(ref mut th) = hw.toolhead {
                th.flush_lookahead(false)
                    .map_err(|e| GCodeError::new(e.to_string()))?;
                end_pt = th.print_time().max(th.need_step_gen_time);
                if sim {
                    th.flush_step_generation()
                        .map_err(|e| GCodeError::new(e.to_string()))?;
                } else {
                    th.note_lookahead_step_generation(false)
                        .map_err(|e| GCodeError::new(e.to_string()))?;
                }
                self.gcode_move.position = th.position();
            }
        }
        self.wait_until_print_time_reached(end_pt)?;
        if !sim && self.restart_requested().is_none() && self.state == PrinterState::Ready {
            if let Some(ref mut hw) = self.hw {
                if let Some(ref mut th) = hw.toolhead {
                    th.flush_step_generation()
                        .map_err(|e| GCodeError::new(e.to_string()))?;
                }
            }
        }
        Ok(())
    }

    fn wait_until_print_time_reached(&mut self, target_pt: f64) -> Result<(), GCodeError> {
        if self.is_all_mcus_simulated() || target_pt <= 0.0 {
            return Ok(());
        }
        let Some(mcu) = self.hw.as_ref().and_then(|hw| hw.registry.primary_mcu().cloned()) else {
            return Ok(());
        };
        let deadline = k2chelper::get_monotonic() + 300.0;
        while k2chelper::get_monotonic() < deadline {
            if self.poll_blocking_wait_preemption()? {
                return Ok(());
            }
            if let Some(ref mut hw) = self.hw {
                if let Some(ref mut th) = hw.toolhead {
                    if th.need_step_gen_time > th.last_step_gen_time
                        || th.need_step_gen_time > th.last_flush_time
                    {
                        th.note_lookahead_step_generation(false)
                            .map_err(|e| GCodeError::new(e.to_string()))?;
                    }
                }
            }
            if mcu.estimated_print_time(k2chelper::get_monotonic()) >= target_pt {
                return Ok(());
            }
            std::thread::sleep(Duration::from_millis(15));
        }
        Ok(())
    }

    fn move_and_wait_resonance_point(&mut self, pt_xyz: [f64; 3]) -> Result<(), GCodeError> {
        let mut target = self.live_toolhead_position();
        target[0] = pt_xyz[0];
        target[1] = pt_xyz[1];
        target[2] = pt_xyz[2];
        let mut end_pt = 0.0;
        if let Some(ref mut hw) = self.hw {
            if let Some(ref mut th) = hw.toolhead {
                th.move_to(target, 50.0)
                    .map_err(|e| GCodeError::new(e.to_string()))?;
                th.flush_step_generation()
                    .map_err(|e| GCodeError::new(e.to_string()))?;
                end_pt = th.get_last_move_time().unwrap_or(0.0);
            }
        }
        self.gcode_move.position = target;
        for i in 0..3 {
            self.gcode_move.gcode_position[i] = target[i] - self.gcode_move.homing_origin[i];
        }
        self.wait_until_print_time_reached(end_pt)
    }

    #[allow(clippy::too_many_arguments)]
    fn run_resonance_vibration_sweep(
        &mut self,
        center: [f64; 3],
        vx: f64,
        vy: f64,
        freq_start: f64,
        freq_end: f64,
        accel_per_hz: f64,
        hz_per_sec: f64,
    ) -> Result<(), GCodeError> {
        let cur_e = self.live_toolhead_position()[3];
        let old_max_v = self.gcode_move.max_velocity;
        let old_max_a = self.gcode_move.max_accel;
        let old_mcr = self.gcode_move.minimum_cruise_ratio;

        let is_sim = self.is_all_mcus_simulated();
        let min_x = self.gcode_move.axis_minimum[0];
        let max_x = self.gcode_move.axis_maximum[0];
        let min_y = self.gcode_move.axis_minimum[1];
        let max_y = self.gcode_move.axis_maximum[1];

        let mut old_shaper = None;
        if let Some(ref mut hw) = self.hw {
            if let Some(ref mut th) = hw.toolhead {
                old_shaper = Some(th.input_shaper.clone());
                let _ = th.set_input_shaper(InputShaperConfig::default());
            }
        }

        let mut end_pt = 0.0;
        let sweep_res: Result<(), GCodeError> = (|| {
            if self.hw.as_ref().and_then(|h| h.toolhead.as_ref()).is_none() {
                return Ok(());
            }
            let mut freq = freq_start;
            let mut sign = 1.0f64;
            let mut seg_count = 0usize;
            while freq <= freq_end + 1.0e-6 {
                let mut wait_target: Option<f64> = None;
                if let Some(ref mut hw) = self.hw {
                    if let Some(ref mut th) = hw.toolhead {
                        // Queue a bounded batch (~32 half-cycles) so CPU1 never dumps
                        // 100 s (~1 MB) of moves synchronously and starves `serialqueue`.
                        let batch_end = seg_count + 32;
                        while freq <= freq_end + 1.0e-6 && seg_count < batch_end {
                            let t_seg = 0.25 / freq;
                            let accel = accel_per_hz * freq;
                            let max_v = (accel * t_seg).max(0.5);
                            let half_len = 0.5 * accel * t_seg * t_seg;

                            th.cfg.max_velocity = old_max_v.max(max_v);
                            th.cfg.max_accel = accel;
                            th.cfg.minimum_cruise_ratio = 0.0;
                            th.sync_engine_config();

                            let nx = (center[0] + sign * vx * half_len).clamp(min_x, max_x);
                            let ny = (center[1] + sign * vy * half_len).clamp(min_y, max_y);
                            th.move_to([nx, ny, center[2], cur_e], max_v)
                                .map_err(|e| GCodeError::new(e.to_string()))?;

                            sign = -sign;
                            freq += 2.0 * t_seg * hz_per_sec;
                            seg_count += 1;
                        }
                        th.note_lookahead_step_generation(false)
                            .map_err(|e| GCodeError::new(e.to_string()))?;
                        if !is_sim {
                            let est_pt = th
                                .primary_mcu
                                .estimated_print_time(k2chelper::get_monotonic());
                            let queued_pt = th.print_time();
                            if queued_pt > est_pt + 1.8 {
                                wait_target = Some((queued_pt - 1.0).max(est_pt));
                            }
                        }
                    }
                }
                if let Some(wt) = wait_target {
                    self.wait_until_print_time_reached(wt)?;
                    if self.restart_requested().is_some() {
                        break;
                    }
                } else if !is_sim && self.poll_blocking_wait_preemption()? {
                    break;
                }
            }

            // Return to probe center and flush remaining steps.
            if let Some(ref mut hw) = self.hw {
                if let Some(ref mut th) = hw.toolhead {
                    th.cfg.max_velocity = old_max_v;
                    th.cfg.max_accel = old_max_a;
                    th.cfg.minimum_cruise_ratio = old_mcr;
                    th.sync_engine_config();
                    th.move_to([center[0], center[1], center[2], cur_e], 50.0)
                        .map_err(|e| GCodeError::new(e.to_string()))?;
                    th.flush_step_generation()
                        .map_err(|e| GCodeError::new(e.to_string()))?;
                    end_pt = th.get_last_move_time().unwrap_or(0.0);
                }
            }
            Ok(())
        })();

        // Always restore velocity limits & input shaper even on error.
        if let Some(ref mut hw) = self.hw {
            if let Some(ref mut th) = hw.toolhead {
                th.cfg.max_velocity = old_max_v;
                th.cfg.max_accel = old_max_a;
                th.cfg.minimum_cruise_ratio = old_mcr;
                th.sync_engine_config();
                if let Some(sh) = old_shaper {
                    let _ = th.set_input_shaper(sh);
                }
            }
        }
        let restored_pos = [center[0], center[1], center[2], cur_e];
        self.gcode_move.position = restored_pos;
        for i in 0..3 {
            self.gcode_move.gcode_position[i] = restored_pos[i] - self.gcode_move.homing_origin[i];
        }

        sweep_res?;
        self.wait_until_print_time_reached(end_pt + 0.05)
    }

    fn apply_calibrated_axis_shaper(&mut self, axis: &str, shaper_name: &str, freq_hz: f64) {
        let Ok(st) = ShaperType::parse(shaper_name) else {
            return;
        };
        if let Some(ref mut hw) = self.hw {
            if let Some(ref mut th) = hw.toolhead {
                let mut cfg = th.input_shaper.clone();
                if axis == "X" {
                    cfg.x.shaper_type = st;
                    cfg.x.freq = freq_hz;
                } else if axis == "Y" {
                    cfg.y.shaper_type = st;
                    cfg.y.freq = freq_hz;
                }
                let _ = th.set_input_shaper(cfg);
            }
        }
        let s_lower = shaper_name.to_ascii_lowercase();
        if axis == "X" {
            self.config.set_save_config("input_shaper", "shaper_type_x", s_lower);
            self.config
                .set_save_config("input_shaper", "shaper_freq_x", format!("{:.1}", freq_hz));
        } else if axis == "Y" {
            self.config.set_save_config("input_shaper", "shaper_type_y", s_lower);
            self.config
                .set_save_config("input_shaper", "shaper_freq_y", format!("{:.1}", freq_hz));
        }
    }
}

fn parse_resonance_axis_unit_vec(axis_upper: &str) -> Result<(f64, f64), GCodeError> {
    match axis_upper.trim() {
        "X" => Ok((1.0, 0.0)),
        "Y" => Ok((0.0, 1.0)),
        custom => {
            let parts: Vec<&str> = custom.split(',').map(str::trim).collect();
            if parts.len() != 2 {
                return Err(GCodeError::new(format!(
                    "Invalid resonance AXIS={:?} (expected X, Y, or dx,dy)",
                    axis_upper
                )));
            }
            let dx: f64 = parts[0]
                .parse()
                .map_err(|_| GCodeError::new(format!("Invalid AXIS={:?}", axis_upper)))?;
            let dy: f64 = parts[1]
                .parse()
                .map_err(|_| GCodeError::new(format!("Invalid AXIS={:?}", axis_upper)))?;
            let len = dx.hypot(dy);
            if !len.is_finite() || len <= 1.0e-9 {
                return Err(GCodeError::new(format!("Zero-length AXIS={:?}", axis_upper)));
            }
            Ok((dx / len, dy / len))
        }
    }
}

fn parse_mcu_last_stats_json(mcu: &Mcu) -> JsonValue {
    let mut map = JsonMap::new();
    let raw = mcu.serial.stats_string();
    for tok in raw.split_whitespace() {
        let Some((k, v)) = tok.split_once('=') else {
            continue;
        };
        if k.is_empty() || v.is_empty() {
            continue;
        }
        if let Ok(iv) = v.parse::<i64>() {
            map.insert(k.to_string(), JsonValue::from(iv));
        } else if let Ok(fv) = v.parse::<f64>() {
            if fv.is_finite() {
                map.insert(k.to_string(), JsonValue::from(fv));
            }
        }
    }
    if !map.contains_key("freq") && !mcu.is_fileoutput() {
        let f = mcu.mcu_freq();
        if f.is_finite() && f > 0.0 {
            map.insert("freq".to_string(), JsonValue::from(f));
        }
    }
    JsonValue::Object(map)
}

fn read_live_system_stats() -> JsonValue {
    let sysload = fs::read_to_string("/proc/loadavg")
        .ok()
        .and_then(|s| s.split_whitespace().next()?.parse::<f64>().ok())
        .filter(|v| v.is_finite())
        .unwrap_or(0.0);

    let memavail: u64 = fs::read_to_string("/proc/meminfo")
        .ok()
        .and_then(|s| {
            for line in s.lines() {
                if let Some(rest) = line.strip_prefix("MemAvailable:") {
                    let kb = rest.split_whitespace().next()?.parse::<u64>().ok()?;
                    return Some(kb.saturating_mul(1024));
                }
            }
            None
        })
        .unwrap_or(67_108_864);

    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: Queries POSIX `CLOCK_PROCESS_CPUTIME_ID` into valid stack `timespec`.
    let cputime = unsafe {
        if libc::clock_gettime(libc::CLOCK_PROCESS_CPUTIME_ID, &mut ts) == 0 {
            (ts.tv_sec as f64) + (ts.tv_nsec as f64) * 1e-9
        } else {
            0.0
        }
    };

    json!({
        "sysload": sysload,
        "cputime": cputime,
        "memavail": memavail,
    })
}

// ============================================================================
// Parsing & Formatting Helpers for Wave 2B Hardware Assembly
// ============================================================================

fn parse_stepper_section(
    cfg: &KlipperConfig,
    reg: &mut McuRegistry,
    sec: &str,
    primary_rail: &str,
) -> Result<StepperConfig, String> {
    let step_pin = reg
        .pins
        .lookup_pin(
            cfg.get_str(sec, "step_pin").map_err(|e| e.to_string())?,
            true,
            false,
            None,
        )
        .map_err(|e| e.to_string())?;
    let dir_pin = reg
        .pins
        .lookup_pin(
            cfg.get_str(sec, "dir_pin").map_err(|e| e.to_string())?,
            true,
            false,
            None,
        )
        .map_err(|e| e.to_string())?;
    let rotation_distance = cfg
        .get_f64(sec, "rotation_distance")
        .map_err(|e| e.to_string())?;
    let microsteps = cfg
        .get_int_or(sec, "microsteps", 16)
        .map_err(|e| e.to_string())?
        .max(1) as u32;
    let full_steps_per_rotation = cfg
        .get_int_or(sec, "full_steps_per_rotation", 200)
        .map_err(|e| e.to_string())?
        .max(1) as u32;
    let gear_ratio = if let Ok(gr) = cfg.get_str(sec, "gear_ratio") {
        let first_pair = gr.split(',').next().unwrap_or(gr).trim();
        if let Some((a, b)) = first_pair.split_once(':') {
            match (a.trim().parse::<f64>(), b.trim().parse::<f64>()) {
                (Ok(num), Ok(den)) if num > 0.0 && den > 0.0 => Some((num, den)),
                _ => None,
            }
        } else {
            None
        }
    } else {
        None
    };
    let step_pulse_duration = cfg.get_f64(sec, "step_pulse_duration").ok();

    let position_min = cfg
        .get_f64(sec, "position_min")
        .or_else(|_| cfg.get_f64(primary_rail, "position_min"))
        .unwrap_or(0.0);
    let position_max = cfg
        .get_f64(sec, "position_max")
        .or_else(|_| cfg.get_f64(primary_rail, "position_max"))
        .unwrap_or(350.0);
    let position_endstop = cfg
        .get_f64(sec, "position_endstop")
        .or_else(|_| cfg.get_f64(primary_rail, "position_endstop"))
        .unwrap_or(0.0);
    let homing_speed = cfg
        .get_f64(sec, "homing_speed")
        .or_else(|_| cfg.get_f64(primary_rail, "homing_speed"))
        .unwrap_or(5.0);
    let second_homing_speed = cfg
        .get_f64(sec, "second_homing_speed")
        .or_else(|_| cfg.get_f64(primary_rail, "second_homing_speed"))
        .unwrap_or(homing_speed * 0.5);
    let homing_retract_dist = cfg
        .get_f64(sec, "homing_retract_dist")
        .or_else(|_| cfg.get_f64(primary_rail, "homing_retract_dist"))
        .unwrap_or(5.0);
    let homing_retract_speed = cfg
        .get_f64(sec, "homing_retract_speed")
        .or_else(|_| cfg.get_f64(primary_rail, "homing_retract_speed"))
        .unwrap_or(homing_speed);
    let homing_positive_dir = cfg
        .get_bool(sec, "homing_positive_dir")
        .or_else(|_| cfg.get_bool(primary_rail, "homing_positive_dir"))
        .unwrap_or_else(|_| {
            (position_endstop - position_min).abs() > (position_max - position_endstop).abs()
        });

    let _ = (McuError::Io, BTreeSet::<String>::new);

    Ok(StepperConfig {
        name: sec.to_string(),
        step_pin,
        dir_pin,
        rotation_distance,
        microsteps,
        full_steps_per_rotation,
        gear_ratio,
        step_pulse_duration,
        position_min,
        position_max,
        position_endstop,
        homing_speed,
        second_homing_speed,
        homing_retract_dist,
        homing_retract_speed,
        homing_positive_dir,
        req_step_both_edge: false,
    })
}

fn parse_xy_pair_lines(raw: &str) -> Result<Vec<[f64; 2]>, String> {
    let mut out = Vec::new();
    for line in raw.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let mut it = trimmed.split(',').map(str::trim);
        let Some(xs) = it.next() else {
            continue;
        };
        let Some(ys) = it.next() else {
            return Err(format!("Expected 'x, y' coordinate pair, got {:?}", trimmed));
        };
        let x = xs
            .parse::<f64>()
            .map_err(|_| format!("Invalid X float in {:?}", trimmed))?;
        let y = ys
            .parse::<f64>()
            .map_err(|_| format!("Invalid Y float in {:?}", trimmed))?;
        out.push([x, y]);
    }
    Ok(out)
}

fn parse_saved_bed_mesh_profiles(cfg: &KlipperConfig) -> Vec<BedMeshProfile> {
    let mut out = Vec::new();
    for sec in cfg.sections_with_prefix("bed_mesh ") {
        let pname = sec["bed_mesh ".len()..].trim().to_string();
        if pname.is_empty() {
            continue;
        }
        let Ok(x_count) = cfg.get_int(sec, "x_count").map(|v| v as usize) else {
            continue;
        };
        let Ok(y_count) = cfg.get_int(sec, "y_count").map(|v| v as usize) else {
            continue;
        };
        let Ok(pts_raw) = cfg.get_multiline(sec, "points") else {
            continue;
        };
        let flat: Vec<f64> = pts_raw
            .split([',', '\n'])
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .filter_map(|s| s.parse::<f64>().ok())
            .collect();
        if x_count < 2 || y_count < 2 || flat.len() != x_count * y_count {
            continue;
        }
        let algo = match cfg
            .get_str_or(sec, "algo", "bicubic")
            .to_ascii_lowercase()
            .as_str()
        {
            "lagrange" => MeshAlgorithm::Lagrange,
            _ => MeshAlgorithm::Bicubic,
        };
        out.push(BedMeshProfile {
            name: pname,
            probed_matrix: flat,
            x_count,
            y_count,
            mesh_x_min: cfg.get_f64_or(sec, "min_x", 5.0).unwrap_or(5.0),
            mesh_x_max: cfg.get_f64_or(sec, "max_x", 345.0).unwrap_or(345.0),
            mesh_y_min: cfg.get_f64_or(sec, "min_y", 5.0).unwrap_or(5.0),
            mesh_y_max: cfg.get_f64_or(sec, "max_y", 345.0).unwrap_or(345.0),
            x_pps: cfg.get_int_or(sec, "mesh_x_pps", 2).unwrap_or(2).max(0) as usize,
            y_pps: cfg.get_int_or(sec, "mesh_y_pps", 2).unwrap_or(2).max(0) as usize,
            algo,
            tension: cfg.get_f64_or(sec, "tension", 0.2).unwrap_or(0.2),
        });
    }
    out
}

fn matrix_rows(flat: &[f64], x_cnt: usize, y_cnt: usize) -> Vec<Vec<f64>> {
    if x_cnt == 0 || y_cnt == 0 || flat.len() < x_cnt * y_cnt {
        return Vec::new();
    }
    let mut rows = Vec::with_capacity(y_cnt);
    for r in 0..y_cnt {
        rows.push(flat[r * x_cnt..(r + 1) * x_cnt].to_vec());
    }
    rows
}

fn arc_radius_to_offset(
    start: [f64; 2],
    end: [f64; 2],
    radius: f64,
    clockwise: bool,
) -> Result<[f64; 2], GCodeError> {
    if radius == 0.0 {
        return Err(GCodeError::new("Arc R radius must be non-zero"));
    }
    let dx = end[0] - start[0];
    let dy = end[1] - start[1];
    let d2 = dx * dx + dy * dy;
    if d2 <= 1.0e-12 {
        return Err(GCodeError::new("Full-circle G2/G3 arcs require I/J offsets, not R"));
    }
    let mut h_x2_div_d = 4.0 * radius * radius - d2;
    if h_x2_div_d < 0.0 {
        if h_x2_div_d > -1.0e-6 {
            h_x2_div_d = 0.0;
        } else {
            return Err(GCodeError::new("Arc endpoint further than 2*R"));
        }
    }
    let mut h = h_x2_div_d.sqrt() / d2.sqrt();
    if clockwise ^ (radius < 0.0) {
        h = -h;
    }
    Ok([0.5 * (dx - dy * h), 0.5 * (dy + dx * h)])
}

fn reconstruct_extended_line(canonical_cmd: &str, gcmd: &GCodeCommand) -> String {
    if gcmd.params.is_empty() {
        return canonical_cmd.to_string();
    }
    let mut keys: Vec<&String> = gcmd.params.keys().collect();
    keys.sort();
    let mut out = String::from(canonical_cmd);
    for k in keys {
        if let Some(v) = gcmd.params.get(k) {
            out.push(' ');
            out.push_str(k);
            out.push('=');
            if v.is_empty() {
                out.push_str("\"\"");
            } else if v.contains(char::is_whitespace) || v.contains(';') || v.contains('"') {
                out.push('"');
                for ch in v.chars() {
                    if ch != '"' {
                        out.push(ch);
                    }
                }
                out.push('"');
            } else {
                out.push_str(v);
            }
        }
    }
    out
}

fn template_val_as_i64(v: &TemplateValue) -> Option<i64> {
    match v {
        TemplateValue::Int(i) => Some(*i),
        TemplateValue::Float(f) if f.is_finite() => Some(*f as i64),
        TemplateValue::Bool(b) => Some(i64::from(*b)),
        TemplateValue::Str(s) => s.trim().parse::<i64>().ok(),
        _ => None,
    }
}

fn template_val_as_f64(v: &TemplateValue) -> Option<f64> {
    match v {
        TemplateValue::Float(f) if f.is_finite() => Some(*f),
        TemplateValue::Int(i) => Some(*i as f64),
        TemplateValue::Bool(b) => Some(if *b { 1.0 } else { 0.0 }),
        TemplateValue::Str(s) => s.trim().parse::<f64>().ok().filter(|f| f.is_finite()),
        _ => None,
    }
}

fn format_forwarded_params(gcmd: &GCodeCommand, skip_upper: &[&str]) -> String {
    let mut keys: Vec<&String> = gcmd
        .params
        .keys()
        .filter(|k| !skip_upper.iter().any(|s| k.eq_ignore_ascii_case(s)))
        .collect();
    keys.sort();
    let mut parts = Vec::with_capacity(keys.len());
    for k in keys {
        if let Some(v) = gcmd.params.get(k) {
            if v.contains(char::is_whitespace) || v.contains(';') {
                parts.push(format!("{}=\"{}\"", k, v.replace('"', "")));
            } else {
                parts.push(format!("{}={}", k, v));
            }
        }
    }
    parts.join(" ")
}

fn expand_tilde(raw: &str) -> PathBuf {
    if let Some(rest) = raw.strip_prefix("~/") {
        if let Ok(home) = std::env::var("HOME") {
            return PathBuf::from(home).join(rest);
        }
    }
    PathBuf::from(raw)
}

fn collect_gcode_files(root: &Path, cur: &Path, out: &mut Vec<(String, u64)>) {
    let Ok(entries) = fs::read_dir(cur) else {
        return;
    };
    for entry in entries.flatten() {
        let p = entry.path();
        if p.is_dir() {
            collect_gcode_files(root, &p, out);
        } else if p.is_file() {
            let is_gcode = p
                .extension()
                .and_then(|e| e.to_str())
                .is_some_and(|ext| {
                    matches!(
                        ext.to_ascii_lowercase().as_str(),
                        "gcode" | "g" | "gco" | "ufp"
                    )
                });
            if is_gcode {
                if let (Ok(rel), Ok(meta)) = (p.strip_prefix(root), p.metadata()) {
                    out.push((rel.display().to_string(), meta.len()));
                }
            }
        }
    }
}

/// Cold-boot cross-check across all heater thermistors (`(name, temp_c, target_c)`).
/// When every heater is idle (`target == 0.0`) and cold (`< 42.0 C`), flags a `> 15.0 C`
/// spread so a drifted or mis-seated thermistor is caught before any heater energizes.
pub fn check_cold_boot_thermal_sanity(readings: &[(&str, f64, f64)]) -> Option<String> {
    if readings.len() < 2 {
        return None;
    }
    if readings
        .iter()
        .any(|(_, t, tgt)| !t.is_finite() || *tgt > 0.0 || *t <= -20.0 || *t >= 42.0)
    {
        return None;
    }
    let mut min_s = readings[0];
    let mut max_s = readings[0];
    for &r in &readings[1..] {
        if r.1 < min_s.1 {
            min_s = r;
        }
        if r.1 > max_s.1 {
            max_s = r;
        }
    }
    let delta = max_s.1 - min_s.1;
    if delta > 15.0 {
        Some(format!(
            "!! Cold-boot thermal sanity mismatch: {}={:.1} C vs {}={:.1} C (delta={:.1} C > 15.0 C) — verify thermistor seating before heating",
            max_s.0, max_s.1, min_s.0, min_s.1, delta
        ))
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU64, Ordering};

    static TEST_SEQ: AtomicU64 = AtomicU64::new(1);

    fn temp_dir(label: &str) -> PathBuf {
        let seq = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
        let d = std::env::temp_dir().join(format!(
            "k2klippy_gcode_test_{}_{}_{}",
            label,
            std::process::id(),
            seq
        ));
        fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn parses_traditional_and_extended_gcode_lines() {
        let g1 = parse_gcode_line("N42 G01 X12.5 Y-3.25 E0.45 F6000*78 ; rapid move")
            .unwrap()
            .unwrap();
        assert_eq!(g1.command, "G1");
        assert!(g1.traditional);
        assert_eq!(g1.get_f64("X").unwrap(), 12.5);
        assert_eq!(g1.get_f64("Y").unwrap(), -3.25);
        assert_eq!(g1.get_f64("E").unwrap(), 0.45);
        assert_eq!(g1.get_f64("F").unwrap(), 6000.0);

        let sub = parse_gcode_line("M107.1").unwrap().unwrap();
        assert_eq!(sub.command, "M107.1");

        let ext = parse_gcode_line(
            r#"RESPOND TYPE=command MSG="action:prompt_begin Check; nozzle ready" ; trailing comment"#,
        )
        .unwrap()
        .unwrap();
        assert_eq!(ext.command, "RESPOND");
        assert!(!ext.traditional);
        assert_eq!(ext.get_str("TYPE").unwrap(), "command");
        assert_eq!(
            ext.get_str("MSG").unwrap(),
            "action:prompt_begin Check; nozzle ready"
        );

        assert!(parse_gcode_line("   ; pure comment").unwrap().is_none());
    }

    #[test]
    fn runs_macros_set_gcode_variable_recursion_guard_and_virtual_sdcard_print() {
        let dir = temp_dir("host");
        let gcodes_dir = dir.join("gcodes");
        fs::create_dir_all(&gcodes_dir).unwrap();

        let job_file = gcodes_dir.join("cube.gcode");
        fs::write(
            &job_file,
            "; Test print\n\
             G90\n\
             M83\n\
             G28\n\
             M73 P25\n\
             M117 Printing cube\n\
             SET_PRINT_STATS_INFO TOTAL_LAYER=10 CURRENT_LAYER=1\n\
             G1 X10 Y10 Z0.2 E1.25 F3000\n\
             BUMP_COUNTER STEP=3\n\
             G1 X20 Y20 E2.75 F3000\n\
             M73 P100\n",
        )
        .unwrap();

        let cfg_text = format!(
            r#"[printer]
kinematics: none
max_velocity: 500
max_accel: 10000

[virtual_sdcard]
path: {}

[pause_resume]
[display_status]
[respond]

[gcode_macro BUMP_COUNTER]
variable_count: 10
gcode:
    {{% set step = params.STEP|default(1)|int %}}
    {{% set next = count + step %}}
    SET_GCODE_VARIABLE MACRO=BUMP_COUNTER VARIABLE=count VALUE={{next}}
    RESPOND TYPE=command MSG="count={{next}}"

[gcode_macro SELF_RECURSE]
gcode:
    SELF_RECURSE
"#,
            gcodes_dir.display()
        );

        let cfg = KlipperConfig::parse_str(&cfg_text, None).unwrap();
        let mut host = GCodeHost::new(cfg).unwrap();
        host.set_ready();

        let outputs = Arc::new(Mutex::new(Vec::<String>::new()));
        let outputs_cb = Arc::clone(&outputs);
        host.add_output_listener(Arc::new(move |line| {
            outputs_cb.lock().unwrap().push(line.to_string());
        }));

        // Recursion guard must reject infinite self-recursion cleanly.
        let err = host.run_script("SELF_RECURSE").unwrap_err();
        assert!(err.0.contains("recursively"), "unexpected err: {err}");

        // Stream cube.gcode to completion!
        host.run_script("SDCARD_PRINT_FILE FILENAME=cube.gcode")
            .expect("run sdcard print");

        let now = monotonic_sec();
        let ps = host.query_object_status("print_stats", now).unwrap();
        assert_eq!(ps["state"], "complete");
        assert_eq!(ps["filename"], "cube.gcode");
        assert!((ps["filament_used"].as_f64().unwrap() - 4.0).abs() < 1e-6);
        assert_eq!(ps["info"]["total_layer"], 10);
        assert_eq!(ps["info"]["current_layer"], 1);

        let macro_status = host
            .query_object_status("gcode_macro BUMP_COUNTER", now)
            .unwrap();
        assert_eq!(macro_status["count"], 13);

        let disp = host.query_object_status("display_status", now).unwrap();
        assert_eq!(disp["progress"], 1.0);
        assert_eq!(disp["message"], "Printing cube");

        assert!(outputs
            .lock()
            .unwrap()
            .iter()
            .any(|l| l == "// count=13"));

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn preserves_semicolons_in_m117_m118_late_rename_existing_and_idle_timeout_gcode() {
        // 1. M117 & M118 must preserve unquoted `;` in rawparams!
        let m117 = parse_gcode_line("M117 Layer 2/10; ETA 14m").unwrap().unwrap();
        assert_eq!(m117.command, "M117");
        assert_eq!(m117.rawparams, "Layer 2/10; ETA 14m");

        let m118 = parse_gcode_line("N7 M118 action:prompt_begin Nozzle; check*31")
            .unwrap()
            .unwrap();
        assert_eq!(m118.command, "M118");
        assert_eq!(m118.rawparams, "action:prompt_begin Nozzle; check");

        // 2. Late `register_command` after `GCodeHost::new()` must install under `rename_existing`
        //    without clobbering the `[gcode_macro]` wrapper, and `[idle_timeout] gcode:` must read
        //    `printer.idle_timeout.idle_timeout` and execute on expiry!
        let cfg = KlipperConfig::parse_str(
            r#"[printer]
kinematics: none
max_velocity: 300
max_accel: 3000

[idle_timeout]
timeout: 1800
gcode:
    {% set mins = (printer.idle_timeout.idle_timeout / 60)|round|int %}
    TURN_OFF_HEATERS
    M84
    RESPOND MSG="Idle for {mins} minutes: heaters and motors off"

[gcode_macro SCREWS_TILT_CALCULATE]
rename_existing: _SCREWS_TILT_CALCULATE_BASE
gcode:
    RESPOND TYPE=command MSG="pre_screws_wrapper"
    _SCREWS_TILT_CALCULATE_BASE

[gcode_macro T0]
rename_existing: M8800
gcode:
    M8800
    RESPOND TYPE=command MSG="tool_0_macro_done"
"#,
            None,
        )
        .unwrap();

        let mut host = GCodeHost::new(cfg).unwrap();
        host.set_ready();

        // Simulate Wave 2 driver/motion commands registered AFTER `GCodeHost::new()`!
        host.register_command("SCREWS_TILT_CALCULATE", "Driver screws tilt", |h, _| {
            h.respond_info("driver_screws_base_ran");
            Ok(())
        });
        host.register_command("T0", "Select tool 0", |h, _| {
            h.respond_info("driver_t0_base_ran");
            Ok(())
        });

        let outputs = Arc::new(Mutex::new(Vec::<String>::new()));
        let outputs_cb = Arc::clone(&outputs);
        host.add_output_listener(Arc::new(move |line| {
            outputs_cb.lock().unwrap().push(line.to_string());
        }));

        host.run_script("M117 Step 1; Warming\nM118 prompt; active\nSCREWS_TILT_CALCULATE\nT0\nG28\nM104 S210")
            .unwrap();

        let now = monotonic_sec();
        assert_eq!(
            host.query_object_status("display_status", now).unwrap()["message"],
            "Step 1; Warming"
        );
        let idle_before = host.query_object_status("idle_timeout", now).unwrap();
        assert_eq!(idle_before["idle_timeout"], 1800.0);
        assert_eq!(idle_before["state"], "Ready");

        // Trigger idle expiry at `now + 1805.0`!
        host.check_idle_timeout(now + 1805.0);
        let idle_after = host
            .query_object_status("idle_timeout", now + 1805.0)
            .unwrap();
        assert_eq!(idle_after["state"], "Idle");
        assert_eq!(
            host.query_object_status("extruder", now + 1805.0).unwrap()["target"],
            0.0
        );
        assert_eq!(
            host.query_object_status("toolhead", now + 1805.0).unwrap()["homed_axes"],
            ""
        );

        let captured = outputs.lock().unwrap().clone();
        assert!(captured.contains(&"echo: prompt; active".to_string()));
        assert!(captured.contains(&"// pre_screws_wrapper".to_string()));
        assert!(captured.contains(&"// driver_screws_base_ran".to_string()));
        assert!(captured.contains(&"// driver_t0_base_ran".to_string()));
        assert!(captured.contains(&"// tool_0_macro_done".to_string()));
        assert!(
            captured
                .iter()
                .any(|l| l.contains("Idle for 30 minutes: heaters and motors off")),
            "Expected idle_timeout gcode message, got: {:?}",
            captured
        );
    }

    #[test]
    fn set_velocity_limit_jerk_accel_to_decel_and_m204_parity() {
        // 1. Default `[printer] max_jerk` when omitted must be 0.0 (`0014:60`).
        let default_cfg = KlipperConfig::parse_str(
            r#"[printer]
kinematics: none
max_velocity: 400
max_accel: 5000
"#,
            None,
        )
        .unwrap();
        let mut default_host = GCodeHost::new(default_cfg).unwrap();
        default_host.set_ready();
        let now = monotonic_sec();
        let th0 = default_host.query_object_status("toolhead", now).unwrap();
        assert_eq!(th0["max_jerk"], 0.0);

        let outputs0 = Arc::new(Mutex::new(Vec::<String>::new()));
        let outputs0_cb = Arc::clone(&outputs0);
        default_host.add_output_listener(Arc::new(move |line| {
            outputs0_cb.lock().unwrap().push(line.to_string());
        }));
        default_host.run_script("SET_VELOCITY_LIMIT").unwrap();
        let cap0 = outputs0.lock().unwrap().clone();
        assert!(cap0.contains(&"// max_velocity: 400.000000".to_string()));
        assert!(cap0.contains(&"// max_accel: 5000.000000".to_string()));
        assert!(cap0.contains(&"// minimum_cruise_ratio: 0.500000".to_string()));
        assert!(cap0.contains(&"// square_corner_velocity: 5.000000".to_string()));
        assert!(!cap0.iter().any(|l| l.contains("max_jerk:")));

        // 2. Explicit `[printer] max_jerk: 7500000` + `SET_VELOCITY_LIMIT` (`JERK`, `ACCEL_TO_DECEL`,
        //    atomic validation, no-param query) + `M204` (`S`, `P`+`T`, `SILENT_MODE` `M204.1`).
        let cfg = KlipperConfig::parse_str(
            r#"[printer]
kinematics: corexy
max_velocity: 800
max_accel: 30000
minimum_cruise_ratio: 0.0
square_corner_velocity: 5.0
max_jerk: 7500000

[gcode_macro REPORT_JERK]
gcode:
    RESPOND TYPE=command MSG="jerk={printer.toolhead.max_jerk|int}"

[gcode_macro M204]
rename_existing: M204.1
variable_cap: 0
gcode:
    {% if cap|int > 0 %}
        {% set s = params.S|default(params.P|default(params.T|default(0)))|float %}
        M204.1 S{[s, cap]|min if s > 0 else cap}
    {% else %}
        M204.1 {rawparams}
    {% endif %}
"#,
            None,
        )
        .unwrap();
        let mut host = GCodeHost::new(cfg).unwrap();
        host.set_ready();

        let outputs = Arc::new(Mutex::new(Vec::<String>::new()));
        let outputs_cb = Arc::clone(&outputs);
        host.add_output_listener(Arc::new(move |line| {
            outputs_cb.lock().unwrap().push(line.to_string());
        }));

        let th = host.query_object_status("toolhead", now).unwrap();
        assert_eq!(th["max_jerk"], 7_500_000.0);
        host.run_script("REPORT_JERK").unwrap();
        assert!(outputs.lock().unwrap().contains(&"// jerk=7500000".to_string()));

        // No-param `SET_VELOCITY_LIMIT` includes `max_jerk: 7500000.000000` when `max_jerk > 0`.
        outputs.lock().unwrap().clear();
        host.run_script("SET_VELOCITY_LIMIT").unwrap();
        assert!(outputs
            .lock()
            .unwrap()
            .contains(&"// max_jerk: 7500000.000000".to_string()));

        // `SET_VELOCITY_LIMIT ACCEL=... ACCEL_TO_DECEL=... JERK=...` updates limits and ignores `ACCEL_TO_DECEL` quietly.
        outputs.lock().unwrap().clear();
        host.run_script("SET_VELOCITY_LIMIT ACCEL=1200 ACCEL_TO_DECEL=600 JERK=5000000")
            .unwrap();
        assert!(outputs.lock().unwrap().is_empty());
        let th2 = host.query_object_status("toolhead", now).unwrap();
        assert_eq!(th2["max_accel"], 1200.0);
        assert_eq!(th2["max_jerk"], 5_000_000.0);

        // Standalone `SET_VELOCITY_LIMIT ACCEL_TO_DECEL=600` (OrcaSlicer) validates > 0 without spamming info output.
        host.run_script("SET_VELOCITY_LIMIT ACCEL_TO_DECEL=600").unwrap();
        assert!(outputs.lock().unwrap().is_empty());
        assert!(host.run_script("SET_VELOCITY_LIMIT ACCEL_TO_DECEL=0").is_err());

        // Atomic validation: invalid `JERK=-1` must NOT partially mutate `ACCEL=9999`.
        assert!(host
            .run_script("SET_VELOCITY_LIMIT ACCEL=9999 JERK=-1")
            .is_err());
        let th3 = host.query_object_status("toolhead", now).unwrap();
        assert_eq!(th3["max_accel"], 1200.0);
        assert_eq!(th3["max_jerk"], 5_000_000.0);

        // `M204` (`S`, `P`+`T`, `M204.1` macro cap, and bare `M204`).
        host.run_script("M204 P4000 T2500").unwrap();
        assert_eq!(
            host.query_object_status("toolhead", now).unwrap()["max_accel"],
            2500.0
        );
        host.run_script("SET_GCODE_VARIABLE MACRO=M204 VARIABLE=cap VALUE=1800\nM204 S9000")
            .unwrap();
        assert_eq!(
            host.query_object_status("toolhead", now).unwrap()["max_accel"],
            1800.0
        );
        outputs.lock().unwrap().clear();
        host.run_script("SET_GCODE_VARIABLE MACRO=M204 VARIABLE=cap VALUE=0\nM204")
            .unwrap();
        assert!(outputs
            .lock()
            .unwrap()
            .iter()
            .any(|l| l.contains("Invalid M204 command")));
    }

    #[test]
    fn delayed_gcode_and_set_pin_during_sdcard_print_never_flush_lookahead_to_zero_velocity() {
        let tmp = std::env::temp_dir().join(format!(
            "k2_sdcard_no_flush_test_{}_{}",
            std::process::id(),
            monotonic_sec().to_bits()
        ));
        let _ = fs::create_dir_all(&tmp);
        let gcode_file = tmp.join("hull.gcode");
        // Queue 30 continuous 10mm perimeter moves (~3.0s at 100 mm/s) so `k2fast` enters
        // continuous streaming (`special_queuing_state_active == 0`) with un-flushed moves in `ring`.
        let mut gcode_body = String::from("G90\nM83\n");
        for i in 1..=30 {
            let x = 20.0 + (i as f64) * 5.0;
            gcode_body.push_str(&format!("G1 X{x:.2} Y50.00 F6000\n"));
        }
        fs::write(&gcode_file, gcode_body).unwrap();

        let cfg = KlipperConfig::parse_str(
            &format!(
                r#"[mcu]
serial: /dev/null

[printer]
kinematics: cartesian
max_velocity: 500
max_accel: 5000
square_corner_velocity: 5.0

[stepper_x]
step_pin: PC1
dir_pin: PC2
enable_pin: !PC3
microsteps: 16
rotation_distance: 40
endstop_pin: ^PC4
position_endstop: 0
position_max: 350

[stepper_y]
step_pin: PC5
dir_pin: PC6
enable_pin: !PC7
microsteps: 16
rotation_distance: 40
endstop_pin: ^PC8
position_endstop: 0
position_max: 350

[stepper_z]
step_pin: PB0
dir_pin: PB1
enable_pin: !PB2
microsteps: 16
rotation_distance: 8
endstop_pin: ^PB4
position_endstop: 0
position_max: 350

[extruder]
step_pin: PB5
dir_pin: PB6
enable_pin: !PB7
microsteps: 16
rotation_distance: 6.9
nozzle_diameter: 0.4
filament_diameter: 1.75
heater_pin: PB8
sensor_type: EPCOS 100K B57560G104F
sensor_pin: PA0
control: pid
pid_Kp: 15.0
pid_Ki: 1.0
pid_Kd: 40.0
min_temp: -30
max_temp: 320

[output_pin chamber_led]
pin: PC0
pwm: false
value: 0

[virtual_sdcard]
path: {}

[delayed_gcode _CHAMBER_FAN_LOOP]
gcode:
    UPDATE_DELAYED_GCODE ID=_CHAMBER_FAN_LOOP DURATION=10
"#,
                tmp.display()
            ),
            None,
        )
        .unwrap();

        let mut host = GCodeHost::new(cfg).unwrap();
        host.assemble_hardware().unwrap();
        host.set_ready();
        let host_arc = Arc::new(Mutex::new(host));
        let mut reactor = Reactor::new().unwrap();
        GCodeHost::attach_reactor(&host_arc, &mut reactor);

        let mut host = host_arc.lock().unwrap();
        host.run_script("SET_KINEMATIC_POSITION X=10 Y=50 Z=5").unwrap();
        host.run_script("SDCARD_PRINT_FILE FILENAME=\"hull.gcode\"")
            .unwrap();
        assert!(host.sdcard.is_active);

        // Stream the first batch of moves from `virtual_sdcard` without hitting EOF
        // by feeding 12 moves via `cmd_from_sd = true` while `sdcard.is_active == true`.
        host.sdcard.cmd_from_sd = true;
        for i in 1..=12 {
            let x = 20.0 + (i as f64) * 10.0;
            let gcmd = parse_gcode_line(&format!("G1 X{x:.2} Y50.00 F3000"))
                .unwrap()
                .unwrap();
            host.dispatch_command(&gcmd).unwrap();
        }
        host.sdcard.cmd_from_sd = false;

        let ring_before = host
            .hw
            .as_ref()
            .unwrap()
            .toolhead
            .as_ref()
            .unwrap()
            .pending_ring_time()
            .0;
        assert!(
            ring_before > 0,
            "expected un-flushed moves in lookahead ring before delayed_gcode tick"
        );

        // Firing `_CHAMBER_FAN_LOOP` AND `SET_PIN PIN=chamber_led VALUE=1` via background
        // `run_script` while `sdcard.is_active == true` MUST leave the lookahead ring intact!
        host.fire_delayed_gcode("_CHAMBER_FAN_LOOP");
        host.run_script("SET_PIN PIN=chamber_led VALUE=1").unwrap();

        let ring_after = host
            .hw
            .as_ref()
            .unwrap()
            .toolhead
            .as_ref()
            .unwrap()
            .pending_ring_time()
            .0;
        assert_eq!(
            ring_after, ring_before,
            "background delayed_gcode / SET_PIN must NEVER drain lookahead ring to v=0 during active SD print"
        );

        // And an explicit mid-print `SET_PRESSURE_ADVANCE` (including 2-state viscoelastic + shaper-sync
        // flags) must flush step generation all the way up to `need_step_gen_time` and publish telemetry.
        host.run_script(
            "SET_PRESSURE_ADVANCE ADVANCE=0.020 EXPONENT=0.78 REF_VELOCITY=2.0 SHAPER_SYNC=1 FAST_SMOOTH_TIME=0.016 SLOW_SMOOTH_TIME=0.115 SLOW_WEIGHT=0.26 VE_LEAD=0.007",
        )
        .unwrap();
        let th = host.hw.as_ref().unwrap().toolhead.as_ref().unwrap();
        assert!(
            th.last_step_gen_time + 1.0e-9 >= th.need_step_gen_time,
            "expected SET_PRESSURE_ADVANCE to advance last_step_gen_time ({}) >= need_step_gen_time ({})",
            th.last_step_gen_time,
            th.need_step_gen_time
        );
        let ec = th.extruder_cfg.as_ref().unwrap();
        assert!(ec.pa_shaper_sync);
        assert!((ec.pa_fast_smooth_time - 0.016).abs() < 1.0e-9);
        assert!((ec.pa_slow_smooth_time - 0.115).abs() < 1.0e-9);
        assert!((ec.pa_slow_weight - 0.26).abs() < 1.0e-9);
        assert!((ec.pa_ve_lead - 0.007).abs() < 1.0e-9);
        let status = host
            .query_object_status("extruder", monotonic_sec())
            .unwrap();
        assert_eq!(status["pa_shaper_sync"], json!(true));
        assert_eq!(status["pa_slow_weight"], json!(0.26));
        assert_eq!(status["pa_ve_lead"], json!(0.007));
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn warm_ready_matches_smart_home_z_and_preprint_kz_align_allowed_after_chute_purge() {
        let tmp = std::env::temp_dir().join(format!(
            "k2_warm_ready_test_{}_{}",
            std::process::id(),
            monotonic_sec().to_bits()
        ));
        let _ = fs::create_dir_all(&tmp);
        let cfg_path = tmp.join("printer.cfg");
        fs::write(
            &cfg_path,
            r#"[mcu]
serial: /dev/null

[printer]
kinematics: cartesian
max_velocity: 500
max_accel: 5000
square_corner_velocity: 5.0

[stepper_x]
step_pin: PC1
dir_pin: PC2
enable_pin: !PC3
microsteps: 16
rotation_distance: 40
endstop_pin: ^PC4
position_endstop: 0
position_max: 350

[stepper_y]
step_pin: PC5
dir_pin: PC6
enable_pin: !PC7
microsteps: 16
rotation_distance: 40
endstop_pin: ^PC8
position_endstop: 0
position_max: 350

[stepper_z]
step_pin: PB0
dir_pin: PB1
enable_pin: !PB2
microsteps: 16
rotation_distance: 8
endstop_pin: ^PB4
position_endstop: 0
position_max: 350

[stepper_z1]
step_pin: PB5
dir_pin: PB6
enable_pin: !PB2
microsteps: 16
rotation_distance: 8

[z_tilt]
z_positions:
    -10, 175
    360, 175
points:
    20, 175
    330, 175

[k2_z_align]
endstop_pin: PA15, PA8
allow_motion: true
"#,
        )
        .unwrap();
        let cfg = KlipperConfig::load(&cfg_path).unwrap();

        let mut host = GCodeHost::new(cfg).unwrap();
        host.assemble_hardware().unwrap();
        host.set_ready();

        // 1. Seed a saved z_tilt profile and simulate a completed cold session where
        //    motors stay powered (`z_motors_lost_power = false`), Z is homed, and z_tilt.applied = true.
        host.run_script("SET_KINEMATIC_POSITION X=175 Y=175 Z=5").unwrap();
        {
            let hw = host.hw.as_mut().unwrap();
            hw.z_cold_boot_verified = true;
            hw.z_motors_lost_power = false;
            hw.z_at_bottom_switch_plane = false;
            hw.z_last_known_pos = Some(5.0);
            let zt = hw.z_tilt.as_mut().unwrap();
            zt.applied = true;
            zt.save_adjustments(&[0.10, -0.10]).unwrap();
        }
        let now = monotonic_sec();
        assert_eq!(host.query_object_status("k2_z_align", now).unwrap()["warm_ready"], json!(true));
        assert_eq!(host.query_object_status("z_tilt", now).unwrap()["warm_ready"], json!(true));

        // 2. Simulate idle timeout `M84`: motors lose power while trammed -> still warm_ready!
        host.run_script("M84").unwrap();
        let now = monotonic_sec();
        assert_eq!(host.query_object_status("k2_z_align", now).unwrap()["warm_ready"], json!(true));
        assert_eq!(host.query_object_status("z_tilt", now).unwrap()["warm_ready"], json!(true));

        // 3. Simulate manual `G28` / `PRTOUCH_HOME_Z` re-enabling Z motors without bottom-switch
        //    reference or `z_tilt.applied`: `SMART_HOME_Z` cannot use warm mode here, so BOTH
        //    `k2_z_align.warm_ready` and `z_tilt.warm_ready` MUST report `false` (not `true`)!
        host.run_script("SET_KINEMATIC_POSITION X=175 Y=175 Z=5").unwrap();
        {
            let hw = host.hw.as_mut().unwrap();
            hw.z_motors_lost_power = false;
            hw.z_at_bottom_switch_plane = false;
            hw.z_tilt.as_mut().unwrap().applied = false;
        }
        let now = monotonic_sec();
        assert_eq!(host.query_object_status("k2_z_align", now).unwrap()["warm_ready"], json!(false));
        assert_eq!(host.query_object_status("z_tilt", now).unwrap()["warm_ready"], json!(false));

        // 4. Verify `LiveZAlignBackend::is_preprint_startup()` allows `KZ_ALIGN_BOTTOM` inside
        //    `START_PRINT` even after chute-purge extrusion starts `print_duration`, while
        //    refusing once `START_PRINT` exits or Layer 1 begins.
        let t0 = monotonic_sec();
        host.print_stats.note_start("Body1.gcode", t0 - 10.0);
        host.print_stats.note_extrude(25.0, t0 - 5.0);
        assert!(host.print_stats.durations(t0).1 > 0.0);

        host.active_macro_stack.push("START_PRINT".to_string());
        {
            let backend = LiveZAlignBackend { host: &mut host };
            assert!(backend.is_preprint_startup());
        }
        host.print_stats.current_layer = Some(1);
        {
            let backend = LiveZAlignBackend { host: &mut host };
            assert!(!backend.is_preprint_startup());
        }
        host.print_stats.current_layer = None;
        host.active_macro_stack.clear();
        {
            let backend = LiveZAlignBackend { host: &mut host };
            assert!(!backend.is_preprint_startup());
        }
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn delayed_gcode_does_not_reset_idle_timeout_and_cpu_governor_scales_on_idle() {
        let cfg = KlipperConfig::parse_str(
            r#"[printer]
kinematics: none
max_velocity: 300
max_accel: 3000

[idle_timeout]
timeout: 600
gcode:
    {% if printer.print_stats.state == "paused" %}
        M104 S0
    {% elif printer.print_stats.state != "printing" %}
        TURN_OFF_HEATERS
        M84
        RESPOND MSG="idle_fired"
    {% endif %}

[delayed_gcode _COOLDOWN_TICK]
gcode:
    RESPOND MSG="tick"
"#,
            None,
        )
        .unwrap();

        let mut host = GCodeHost::new(cfg).unwrap();
        host.set_ready();

        // Point cpufreq at a synthetic temp policy directory so we can verify
        // performance <-> schedutil transitions without touching host sysfs.
        let tmp = std::env::temp_dir().join(format!(
            "k2klippy_cpufreq_test_{}_{}",
            std::process::id(),
            monotonic_sec() as u64
        ));
        let _ = fs::remove_dir_all(&tmp);
        fs::create_dir_all(&tmp).unwrap();
        fs::write(
            tmp.join("scaling_available_governors"),
            "performance schedutil\n",
        )
        .unwrap();
        fs::write(tmp.join("scaling_governor"), "performance\n").unwrap();
        fs::write(tmp.join("scaling_cur_freq"), "1200000\n").unwrap();
        fs::write(tmp.join("cpuinfo_min_freq"), "480000\n").unwrap();
        fs::write(tmp.join("cpuinfo_max_freq"), "1200000\n").unwrap();
        fs::write(tmp.join("scaling_max_freq"), "1200000\n").unwrap();
        host.cpufreq_policy_dir = tmp.clone();
        host.cpufreq_supported = None;

        let outputs = Arc::new(Mutex::new(Vec::<String>::new()));
        let outputs_cb = Arc::clone(&outputs);
        host.add_output_listener(Arc::new(move |line| {
            outputs_cb.lock().unwrap().push(line.to_string());
        }));

        // Foreground activity sets last_activity_time and ensures performance governor.
        host.run_script("G28\nM104 S200").unwrap();
        let activity_before = host.last_activity_time;
        assert_eq!(
            fs::read_to_string(tmp.join("scaling_governor"))
                .unwrap()
                .trim(),
            "performance"
        );

        // Background delayed_gcode MUST NOT reset last_activity_time or prevent idle_timeout.
        std::thread::sleep(std::time::Duration::from_millis(20));
        host.fire_delayed_gcode("_COOLDOWN_TICK");
        assert_eq!(
            host.last_activity_time, activity_before,
            "fire_delayed_gcode must not reset last_activity_time"
        );
        assert!(!host.idle_expired);

        // Idle expiry after 600s must fire idle_timeout gcode, switch CPU to schedutil,
        // AND cap scaling_max_freq to cpuinfo_min_freq (480000 kHz) to stop SCHED_FIFO spikes!
        let t_idle = activity_before + 605.0;
        host.check_idle_timeout(t_idle);
        assert!(host.idle_expired);
        assert!(host.cpu_idle_governor_active);
        assert_eq!(
            fs::read_to_string(tmp.join("scaling_governor"))
                .unwrap()
                .trim(),
            "schedutil"
        );
        assert_eq!(
            fs::read_to_string(tmp.join("scaling_max_freq"))
                .unwrap()
                .trim(),
            "480000"
        );

        // A delayed_gcode firing after idle_expired MUST NOT wake idle_timeout or CPU governor!
        host.fire_delayed_gcode("_COOLDOWN_TICK");
        assert!(host.idle_expired);
        assert!(host.cpu_idle_governor_active);
        assert_eq!(
            fs::read_to_string(tmp.join("scaling_governor"))
                .unwrap()
                .trim(),
            "schedutil"
        );

        // Any foreground command restores performance governor + full scaling_max_freq and clears idle_expired.
        host.run_script("M114").unwrap();
        assert!(!host.idle_expired);
        assert!(!host.cpu_idle_governor_active);
        assert_eq!(
            fs::read_to_string(tmp.join("scaling_governor"))
                .unwrap()
                .trim(),
            "performance"
        );
        assert_eq!(
            fs::read_to_string(tmp.join("scaling_max_freq"))
                .unwrap()
                .trim(),
            "1200000"
        );

        // Paused print hitting idle_timeout must NOT drop CPU governor to schedutil.
        host.print_stats.state = "paused";
        let t_paused = host.last_activity_time + 605.0;
        host.check_idle_timeout(t_paused);
        assert!(!host.cpu_idle_governor_active);
        assert_eq!(
            fs::read_to_string(tmp.join("scaling_governor"))
                .unwrap()
                .trim(),
            "performance"
        );
        host.print_stats.state = "standby";

        // Explicit SET_CPU_GOVERNOR command switches modes and rejects invalid values.
        host.run_script("SET_CPU_GOVERNOR MODE=idle").unwrap();
        assert!(host.cpu_idle_governor_active);
        assert_eq!(
            fs::read_to_string(tmp.join("scaling_governor"))
                .unwrap()
                .trim(),
            "schedutil"
        );
        host.run_script("SET_CPU_GOVERNOR").unwrap();
        assert!(outputs
            .lock()
            .unwrap()
            .iter()
            .any(|l| l.contains("CPU governor: schedutil (1200 MHz)")));
        host.run_script("SET_CPU_GOVERNOR MODE=performance")
            .unwrap();
        assert!(!host.cpu_idle_governor_active);
        assert_eq!(
            fs::read_to_string(tmp.join("scaling_governor"))
                .unwrap()
                .trim(),
            "performance"
        );
        assert!(host.run_script("SET_CPU_GOVERNOR MODE=turbo").is_err());

        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn gcode_parser_bug6_and_state_commands_unit_regression() {
        // Bug #6 regressions:
        // 1. Compact N<digits> + trailing *checksum
        let c1 = parse_gcode_line("N10G1 X130 Y115*42").unwrap().unwrap();
        assert_eq!(c1.command, "G1");
        assert_eq!(c1.get_f64("X").unwrap(), 130.0);
        assert_eq!(c1.get_f64("Y").unwrap(), 115.0);

        // 2. Multi-space traditional args (`G1 X  10   Y\t 20`) vs flag-only (`G28 X Y`)
        let c2 = parse_gcode_line("G1 X   10.5   Y\t -2.5").unwrap().unwrap();
        assert_eq!(c2.get_f64("X").unwrap(), 10.5);
        assert_eq!(c2.get_f64("Y").unwrap(), -2.5);
        let c_home = parse_gcode_line("G28 X Y").unwrap().unwrap();
        assert_eq!(c_home.get_opt_str("X"), Some(""));
        assert_eq!(c_home.get_opt_str("Y"), Some(""));

        // 3. Malformed numeric tokens (`G1 X10-5`, `G1 X10,5`) must fail `get_f64` instead of truncating to 10
        let c_bad1 = parse_gcode_line("G1 X10-5").unwrap().unwrap();
        assert!(c_bad1.get_f64("X").is_err(), "X10-5 must not truncate to 10");
        let c_bad2 = parse_gcode_line("G1 X10,5").unwrap().unwrap();
        assert!(c_bad2.get_f64("X").is_err(), "X10,5 must not truncate to 10");

        // 4. `*digits` preserved on M117/M118 and extended commands (unless N<digits> serial prefix)
        let c_m118 = parse_gcode_line("M118 2*3; keep").unwrap().unwrap();
        assert_eq!(c_m118.rawparams, "2*3; keep");
        let c_m118_n = parse_gcode_line("N7 M118 hello; world*99").unwrap().unwrap();
        assert_eq!(c_m118_n.rawparams, "hello; world");
        let c_ext = parse_gcode_line("SET_GCODE_VARIABLE MACRO=test VARIABLE=v VALUE=2*3")
            .unwrap()
            .unwrap();
        assert_eq!(c_ext.get_str("VALUE").unwrap(), "2*3");
        // Extended macro starting with N<digits>_ is NOT stripped as a line number
        let c_nmacro = parse_gcode_line("N10_CUSTOM A=1").unwrap().unwrap();
        assert_eq!(c_nmacro.command, "N10_CUSTOM");

        // Bug #1 & #9 regressions in host-only mode (no MCU hardware):
        let cfg = KlipperConfig::parse_str("[printer]\nkinematics: none\nmax_velocity: 300\nmax_accel: 3000\n", None).unwrap();
        let mut host = GCodeHost::new(cfg).unwrap();
        host.run_script("G90\nM82\nG1 X10 Y20 E30 F6000").unwrap();
        assert!((host.gcode_move.gcode_position[3] - 30.0).abs() < 1e-9);
        // G91 + M82 must treat E as relative!
        host.run_script("G91\nG1 E-2.5 F1800\nG90").unwrap();
        assert!((host.gcode_move.gcode_position[3] - 27.5).abs() < 1e-9);

        // SET_GCODE_OFFSET with MOVE=1 MOVE_SPEED=0 must error WITHOUT mutating homing_origin
        host.run_script("SET_GCODE_OFFSET Z=0.15").unwrap();
        assert!(host.run_script("SET_GCODE_OFFSET Z=0.99 MOVE=1 MOVE_SPEED=0").is_err());
        assert!((host.gcode_move.homing_origin[2] - 0.15).abs() < 1e-9);

        // M220/M221 reject <= 0
        assert!(host.run_script("M220 S0").is_err());
        assert!(host.run_script("M221 S-5").is_err());
        // RESTORE_GCODE_STATE rejects unknown state & MOVE_SPEED <= 0
        assert!(host.run_script("RESTORE_GCODE_STATE NAME=nonexistent").is_err());
        host.run_script("SAVE_GCODE_STATE NAME=s1").unwrap();
        assert!(host.run_script("RESTORE_GCODE_STATE NAME=s1 MOVE=1 MOVE_SPEED=0").is_err());
    }

    #[test]
    fn filament_sensor_swap_and_slot_commands_invalidate_smart_prime_cache() {
        let tmp = std::env::temp_dir().join(format!(
            "k2_swap_cal_inv_test_{}_{}",
            std::process::id(),
            monotonic_sec().to_bits()
        ));
        let _ = fs::create_dir_all(&tmp);
        let cfg_path = tmp.join("printer.cfg");
        fs::write(
            &cfg_path,
            r#"[mcu]
serial: /dev/null

[printer]
kinematics: cartesian
max_velocity: 300
max_accel: 3000

[stepper_x]
step_pin: PC1
dir_pin: PC2
enable_pin: !PC3
microsteps: 16
rotation_distance: 40
endstop_pin: ^PC4
position_endstop: 0
position_max: 350

[stepper_y]
step_pin: PC5
dir_pin: PC6
enable_pin: !PC7
microsteps: 16
rotation_distance: 40
endstop_pin: ^PC8
position_endstop: 0
position_max: 350

[stepper_z]
step_pin: PB0
dir_pin: PB1
enable_pin: !PB2
microsteps: 16
rotation_distance: 8
endstop_pin: ^PB4
position_endstop: 0
position_max: 350

[filament_switch_sensor filament_sensor]
switch_pin: ^PA11
pause_on_runout: True

[k2_motor_bus]
socket: /tmp/nonexistent-k2busd-test.sock

[k2_cfs]
fitted: no

[hark_cfs_slots]
"#,
        )
        .unwrap();

        let cfg = KlipperConfig::load(&cfg_path).unwrap();
        let mut host = GCodeHost::new(cfg).unwrap();
        host.assemble_hardware().unwrap();
        host.set_ready();
        // Keep boot grace window active first so we can verify boot sync does not false-trigger.
        host.hw.as_mut().unwrap().swap_tracking_arm_at_mono = monotonic_sec() + 60.0;

        host.run_script(
            "CFS_SLOT_SET SLOT=E NAME=\"Generic PLA\" TYPE=PLA COLOR=FFFFFF PA=0.0385 FLOW=0.9107 PA_EXP=0.55 PA_VC=2.0 FLOW_DROOP=0.00008 PA_SCALE=1.25 M221=91.4 Z_ADJ=0.035 MAX_FLOW=8.82 CAL_TS=1797737885 CAL_TEMP=220 CAL_NOZZLE=0.8",
        )
        .unwrap();
        {
            let rec_init = &host.suite.as_ref().unwrap().cfs_slots.slots["E"];
            assert!((rec_init.smart_prime_m221_pct - 91.4).abs() < 1e-6);
            assert!((rec_init.smart_prime_z_adj - 0.035).abs() < 1e-6);
            assert!((rec_init.max_clean_flow - 8.82).abs() < 1e-6);
        }
        host.hw
            .as_mut()
            .unwrap()
            .slot_optical_cal_mono
            .insert("E".to_string(), (monotonic_sec(), 220.0, 0.8, "PLA".to_string()));

        // 1. Pre-arm boot transition must NOT invalidate Slot E calibration.
        let fs_arc = Arc::clone(
            host.hw
                .as_ref()
                .unwrap()
                .filament_sensors
                .get("filament_switch_sensor filament_sensor")
                .unwrap(),
        );
        fs_arc.note_filament_present(false);
        fs_arc.note_filament_present(true);
        host.periodic_hardware_tick(10.0);
        assert!(host.hw.as_ref().unwrap().slot_optical_cal_mono.contains_key("E"));
        assert_eq!(
            host.suite.as_ref().unwrap().cfs_slots.slots["E"].smart_prime_ts,
            1797737885.0
        );

        // 2. After arming, physical removal while idle invalidates BOTH persisted and in-memory caches.
        host.arm_filament_swap_tracking();
        fs_arc.note_filament_present(false);
        host.periodic_hardware_tick(11.0);
        assert!(!host.hw.as_ref().unwrap().slot_optical_cal_mono.contains_key("E"));
        let rec_after_swap = &host.suite.as_ref().unwrap().cfs_slots.slots["E"];
        assert_eq!(rec_after_swap.smart_prime_ts, 0.0);
        assert_eq!(rec_after_swap.pressure_advance, 0.0);
        assert_eq!(rec_after_swap.pa_exponent, 0.0);
        assert_eq!(rec_after_swap.flow_droop, 0.0);
        assert_eq!(rec_after_swap.smart_prime_m221_pct, 0.0);
        assert_eq!(rec_after_swap.smart_prime_z_adj, 0.0);
        assert_eq!(rec_after_swap.max_clean_flow, 0.0);

        // 3. CFS_SLOT_INVALIDATE_CAL clears both disk and in-memory optical cache.
        host.run_script(
            "CFS_SLOT_SET SLOT=E NAME=\"Generic PETG\" TYPE=PETG COLOR=FFFFFF PA=0.05 FLOW=0.95 M221=92.5 Z_ADJ=0.025 MAX_FLOW=9.5 CAL_TS=1797739999 CAL_TEMP=250 CAL_NOZZLE=0.8",
        )
        .unwrap();
        host.hw
            .as_mut()
            .unwrap()
            .slot_optical_cal_mono
            .insert("E".to_string(), (monotonic_sec(), 250.0, 0.8, "PETG".to_string()));
        host.run_script("CFS_SLOT_INVALIDATE_CAL SLOT=E RESET_PRIORS=1 REASON=load")
            .unwrap();
        assert!(!host.hw.as_ref().unwrap().slot_optical_cal_mono.contains_key("E"));
        let rec_after_inv = &host.suite.as_ref().unwrap().cfs_slots.slots["E"];
        assert_eq!(rec_after_inv.smart_prime_ts, 0.0);
        assert_eq!(rec_after_inv.smart_prime_m221_pct, 0.0);
        assert_eq!(rec_after_inv.smart_prime_z_adj, 0.0);
        assert_eq!(rec_after_inv.max_clean_flow, 0.0);

        // 4. CFS_SLOT_SET profile/material change also clears in-memory optical cache.
        host.run_script(
            "CFS_SLOT_SET SLOT=E NAME=\"Generic PLA\" TYPE=PLA COLOR=FFFFFF PA=0.04 FLOW=0.98 CAL_TS=1797739999 CAL_TEMP=220 CAL_NOZZLE=0.8",
        )
        .unwrap();
        host.hw
            .as_mut()
            .unwrap()
            .slot_optical_cal_mono
            .insert("E".to_string(), (monotonic_sec(), 220.0, 0.8, "PLA".to_string()));
        host.run_script("CFS_SLOT_SET SLOT=E NAME=\"Generic PETG\" TYPE=PETG COLOR=FFFFFF")
            .unwrap();
        assert!(!host.hw.as_ref().unwrap().slot_optical_cal_mono.contains_key("E"));

        // 5. When a CFS slot owns the toolhead, PA11 edges must NOT invalidate external Slot E.
        host.run_script(
            "CFS_SLOT_SET SLOT=E NAME=\"Generic PETG\" TYPE=PETG COLOR=FFFFFF PA=0.05 FLOW=0.95 CAL_TS=1797739999 CAL_TEMP=250 CAL_NOZZLE=0.8",
        )
        .unwrap();
        host.hw
            .as_mut()
            .unwrap()
            .slot_optical_cal_mono
            .insert("E".to_string(), (monotonic_sec(), 250.0, 0.8, "PETG".to_string()));
        {
            let cfs = &mut host.suite.as_mut().unwrap().cfs;
            cfs.fitted = true;
            cfs.status
                .insert("active_slot".into(), serde_json::json!("A"));
        }
        fs_arc.note_filament_present(true);
        fs_arc.note_filament_present(false);
        host.periodic_hardware_tick(12.0);
        assert!(host.hw.as_ref().unwrap().slot_optical_cal_mono.contains_key("E"));
        assert_eq!(
            host.suite.as_ref().unwrap().cfs_slots.slots["E"].smart_prime_ts,
            1797739999.0
        );

        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn req_rt_001_periodic_suite_tick_gates_refresh_on_cfs_status_revision() {
        struct NoopTransport;
        impl crate::k2_cfs_hark::MotorBusTransport for NoopTransport {
            fn rs485_xfer(
                &mut self,
                _addr: u8,
                _payload: &[u8],
                _read_len: usize,
                _timeout_ms: u64,
                _mode: k2busd::bus::CheckMode,
                _retry: Option<bool>,
            ) -> Result<crate::k2_cfs_hark::BusXferOutcome, String> {
                Err("noop".to_string())
            }
        }

        let tmp = std::env::temp_dir().join(format!(
            "k2klippy_suite_tick_gate_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&tmp);
        fs::create_dir_all(&tmp).unwrap();
        let cfg_text = format!(
            "[virtual_sdcard]\npath: {}\n[k2_cfs]\nfitted: True\nenv_poll_interval: 60\n[hark_cfs_slots]\nstore_path: {}\n[hark_pid_profiles]\npath: {}\n[hark_fans]\npath: {}\n[hark_bed_power]\npath: {}\n[hark_maintenance]\npath: {}\n[hark_plr]\nenable: False\nstate_path: {}\n",
            tmp.display(),
            tmp.join("slots.json").display(),
            tmp.join("pids.json").display(),
            tmp.join("fans.json").display(),
            tmp.join("bed.json").display(),
            tmp.join("maint.json").display(),
            tmp.join("plr.json").display(),
        );
        let cfg = KlipperConfig::parse_str(&cfg_text, Some(&tmp)).unwrap();
        let mut host = GCodeHost::new(cfg).unwrap();
        let mut suite = crate::k2_cfs_hark::K2CfsHarkSuite::from_klipper_config(&host.config).unwrap();
        suite.cfs.set_fitted(true);
        suite.cfs.status.insert("online".into(), json!(true));
        host.suite = Some(Box::new(suite));
        host.bus_transport = Some(Box::new(NoopTransport));
        host.state = PrinterState::Ready;
        host.print_stats.state = "printing";

        // Prime safety.was_printing and last_env_poll_time so subsequent ticks are pure steady-state printing.
        let _ = host.periodic_suite_tick(100.0);
        host.refresh_cached_suite_status_calls = 0;
        let _ = host.slow_telemetry_dirty.swap(false, Ordering::AcqRel);

        // Steady-state printing ticks with cfs_fitted=true and unchanged cfs_status_revision:
        // zero refresh_cached_suite_statuses() calls and slow_telemetry_dirty stays false.
        let _ = host.periodic_suite_tick(101.0);
        let _ = host.periodic_suite_tick(102.0);
        assert_eq!(host.refresh_cached_suite_status_calls, 0);
        assert!(!host.slow_telemetry_dirty.load(Ordering::Acquire));

        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn req_pwr_001_wifi_power_save_and_deep_idle_standby() {
        let tmp = std::env::temp_dir().join(format!(
            "k2klippy_wifi_idle_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&tmp);
        fs::create_dir_all(&tmp).unwrap();

        let cfg = KlipperConfig::parse_str("[printer]\nkinematics: none\n", None).unwrap();
        let mut host = GCodeHost::new(cfg).unwrap();
        host.state = PrinterState::Ready;
        host.wifi_sysfs_dir = tmp.join("net");
        host.wifi_iface = "wlan99test".to_string();

        // Missing interface cleanly no-ops.
        assert!(!host.set_wifi_power_save(true));
        assert!(!host.wifi_power_save_active);

        // Present interface tracks state transitions and avoids redundant toggles.
        fs::create_dir_all(host.wifi_sysfs_dir.join(&host.wifi_iface)).unwrap();
        assert!(host.set_wifi_power_save(true));
        assert!(host.wifi_power_save_active);
        assert!(host.set_wifi_power_save(true));
        assert!(host.set_wifi_power_save(false));
        assert!(!host.wifi_power_save_active);

        // Deep-idle standby gating.
        assert!(!host.is_deep_idle_standby(), "inactive governor must not be deep idle");
        host.cpu_idle_governor_active = true;
        assert!(host.is_deep_idle_standby());

        host.print_stats.state = "printing";
        assert!(!host.is_deep_idle_standby());
        host.print_stats.state = "standby";

        host.sdcard.is_active = true;
        assert!(!host.is_deep_idle_standby());
        host.sdcard.is_active = false;

        host.heaters.insert(
            "extruder".to_string(),
            VirtualHeater {
                temperature: 25.0,
                target: 200.0,
                power: 0.5,
            },
        );
        assert!(!host.is_deep_idle_standby());
        host.heaters.get_mut("extruder").unwrap().target = 0.0;
        assert!(host.is_deep_idle_standby());

        host.state = PrinterState::Shutdown;
        assert!(!host.is_deep_idle_standby());

        // sys-led idle trigger toggles cleanly and no-ops when missing.
        host.sys_led_trigger_path = tmp.join("sys_led_missing");
        assert!(!host.set_sys_led_idle(true));
        let led_file = tmp.join("sys_led_trigger");
        fs::write(&led_file, "heartbeat\n").unwrap();
        host.sys_led_trigger_path = led_file.clone();
        assert!(host.set_sys_led_idle(true));
        assert_eq!(fs::read_to_string(&led_file).unwrap().trim(), "none");
        assert!(host.set_sys_led_idle(true));
        assert!(host.set_sys_led_idle(false));
        assert_eq!(fs::read_to_string(&led_file).unwrap().trim(), "heartbeat");

        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn shaper_calibrate_without_axis_sweeps_both_x_and_y() {
        let cfg_text = "\
[mcu]
serial: /dev/null
[mcu nozzle_mcu]
serial: /dev/null
[printer]
kinematics: corexy
max_velocity: 300
max_accel: 5000
max_z_velocity: 20
max_z_accel: 500
[input_shaper]
shaper_type_x: mzv
shaper_freq_x: 50.0
shaper_type_y: mzv
shaper_freq_y: 40.0
[lis2dw_k2]
cs_pin: nozzle_mcu:PA4
spi_speed: 5000000
axes_map: x,z,y
spi_software_sclk_pin: nozzle_mcu:PA5
spi_software_mosi_pin: nozzle_mcu:PA7
spi_software_miso_pin: nozzle_mcu:PA6
[resonance_tester]
accel_chip: lis2dw_k2
probe_points: 50, 50, 10
min_freq: 20
max_freq: 30
accel_per_hz: 60
hz_per_sec: 25
[stepper_x]
step_pin: PB8
dir_pin: PB7
enable_pin: !PA9
microsteps: 16
rotation_distance: 40
endstop_pin: PA4
position_endstop: 0
position_max: 200
homing_speed: 30
[stepper_y]
step_pin: PB10
dir_pin: PB9
enable_pin: !PA9
microsteps: 16
rotation_distance: 40
endstop_pin: PA5
position_endstop: 0
position_max: 200
homing_speed: 30
[stepper_z]
step_pin: PB6
dir_pin: PB5
enable_pin: !PA9
microsteps: 16
rotation_distance: 8
endstop_pin: PB4
position_endstop: 0
position_max: 200
homing_speed: 10
";
        let cfg = KlipperConfig::parse_str(cfg_text, None).unwrap();
        let mut host = GCodeHost::new(cfg).unwrap();
        let lines = Arc::new(Mutex::new(Vec::<String>::new()));
        let lines_cb = Arc::clone(&lines);
        host.add_output_listener(Arc::new(move |msg| {
            lines_cb.lock().unwrap().push(msg.to_string());
        }));
        host.assemble_hardware().unwrap();
        host.set_ready();
        host.run_script("G28\nG90\nSHAPER_CALIBRATE\n").unwrap();

        let captured = lines.lock().unwrap().clone();
        assert!(
            captured.iter().any(|l| l.contains("SHAPER_CALIBRATE completed on axis X")),
            "SHAPER_CALIBRATE without AXIS must sweep X; got {captured:?}"
        );
        assert!(
            captured.iter().any(|l| l.contains("SHAPER_CALIBRATE completed on axis Y")),
            "SHAPER_CALIBRATE without AXIS must sweep Y; got {captured:?}"
        );

        // Explicit AXIS=Y runs only Y.
        lines.lock().unwrap().clear();
        host.run_script("SHAPER_CALIBRATE AXIS=Y\n").unwrap();
        let only_y = lines.lock().unwrap().clone();
        assert!(
            !only_y.iter().any(|l| l.contains("axis X")),
            "SHAPER_CALIBRATE AXIS=Y must not sweep X; got {only_y:?}"
        );
        assert!(
            only_y.iter().any(|l| l.contains("axis Y")),
            "SHAPER_CALIBRATE AXIS=Y must sweep Y; got {only_y:?}"
        );

        // Ensure applying both axes queues both X and Y keys for SAVE_CONFIG.
        host.apply_calibrated_axis_shaper("X", "mzv", 42.5);
        host.apply_calibrated_axis_shaper("Y", "ei", 38.2);
        let rendered = host.config.render_saved_contents();
        assert!(rendered.contains("shaper_type_x = mzv"), "{rendered}");
        assert!(rendered.contains("shaper_freq_x = 42.5"), "{rendered}");
        assert!(rendered.contains("shaper_type_y = ei"), "{rendered}");
        assert!(rendered.contains("shaper_freq_y = 38.2"), "{rendered}");
    }

    #[test]
    fn cold_boot_thermal_sanity_flags_drift_and_ignores_post_print_cooldown() {
        // 1. Coherent cold ambient sensors -> no warning.
        assert!(
            check_cold_boot_thermal_sanity(&[
                ("extruder", 17.2, 0.0),
                ("heater_bed", 16.5, 0.0),
                ("heater_generic chamber_heater", 16.8, 0.0),
            ])
            .is_none()
        );

        // 2. Cold boot with one thermistor drifted/mis-seated by +21.7 C (> 15 C) -> warning!
        let warn = check_cold_boot_thermal_sanity(&[
            ("extruder", 38.2, 0.0),
            ("heater_bed", 16.5, 0.0),
            ("heater_generic chamber_heater", 16.8, 0.0),
        ])
        .expect("drifted cold thermistor must produce thermal sanity warning");
        assert!(warn.contains("extruder=38.2"), "{warn}");
        assert!(warn.contains("heater_bed=16.5"), "{warn}");

        // 3. Post-print cooldown (hotend still 120 C > 42 C) or active target -> NO false warning!
        assert!(
            check_cold_boot_thermal_sanity(&[
                ("extruder", 120.0, 0.0),
                ("heater_bed", 25.0, 0.0),
            ])
            .is_none()
        );
        assert!(
            check_cold_boot_thermal_sanity(&[
                ("extruder", 38.0, 200.0),
                ("heater_bed", 16.5, 0.0),
            ])
            .is_none()
        );
    }

    #[test]
    fn legacy_pa_commands_report_smart_prime_cal_replacement() {
        let cfg = KlipperConfig::parse_str(
            "[mcu]\nserial: /dev/null\n\n[printer]\nkinematics: none\nmax_velocity: 300\nmax_accel: 3000\n\n[gcode_macro PA_CAL_STATIC]\ngcode:\n    RESPOND MSG=\"MACRO_DELEGATED\"\n",
            None,
        )
        .unwrap();
        let mut host = GCodeHost::new(cfg).unwrap();
        let lines = Arc::new(Mutex::new(Vec::<String>::new()));
        let lines_cb = Arc::clone(&lines);
        host.add_output_listener(Arc::new(move |msg| {
            lines_cb.lock().unwrap().push(msg.to_string());
        }));
        host.assemble_hardware().unwrap();
        host.set_ready();

        for cmd in ["TEST_PRESSURE_ADVANCE", "PA_GAUGE_SETUP", "PA_CALIBRATE"] {
            lines.lock().unwrap().clear();
            host.run_script(cmd).unwrap();
            let out = lines.lock().unwrap().join("\n");
            assert!(
                out.contains(cmd) && out.contains("FILAMENT_CAL_CHUTE / SMART_PRIME_CAL MODE=chute_only"),
                "{cmd} must explain replacement; got: {out:?}"
            );
        }

        // Config [gcode_macro PA_CAL_STATIC] must take precedence over the built-in deprecation fallback.
        lines.lock().unwrap().clear();
        host.run_script("PA_CAL_STATIC").unwrap();
        let out = lines.lock().unwrap().join("\n");
        assert!(out.contains("MACRO_DELEGATED"), "expected macro override; got: {out:?}");
    }
}
