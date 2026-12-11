//! Full `[octoprint_compat]` REST API response builders and command parsers for
//! OrcaSlicer / PrusaSlicer / Cura (`orca/Creality K2 Plus OpenKlipper.json` uses
//! `host_type: "octoprint"`, `printer_agent: "moonraker"`).
//!
//! Note: OctoPrint `/api/*` endpoints return raw top-level JSON objects WITHOUT
//! Moonraker's `{"result": ...}` envelope.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};
use serde_json::{json, Map, Value};

use crate::{RpcError, RpcResult, MOONRAKER_VERSION};

pub const OCTOPRINT_SERVER_VERSION: &str = "1.5.0";
pub const OCTOPRINT_API_VERSION: &str = "0.1";

/// Configuration for `[octoprint_compat]`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct OctoprintSettings {
    pub enable_ufp: bool,
    pub flip_h: bool,
    pub flip_v: bool,
    pub rotate_90: bool,
    pub stream_url: String,
    pub webcam_enabled: bool,
}

impl Default for OctoprintSettings {
    fn default() -> Self {
        Self {
            enable_ufp: true,
            flip_h: false,
            flip_v: false,
            rotate_90: false,
            stream_url: "/webcam/?action=stream".to_string(),
            webcam_enabled: true,
        }
    }
}

/// Parsed action from `POST /api/job`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OctoJobCommand {
    Cancel,
    Pause,
    Resume,
    Start,
    Restart,
    Noop,
}

fn round2(v: f64) -> f64 {
    if !v.is_finite() {
        0.0
    } else {
        (v * 100.0).round() / 100.0
    }
}

/// Stateless/configurable `[octoprint_compat]` helper.
#[derive(Debug, Clone, Default)]
pub struct OctoprintCompat {
    pub settings: OctoprintSettings,
}

impl OctoprintCompat {
    pub fn new(settings: OctoprintSettings) -> Self {
        Self { settings }
    }

    pub fn get_version(&self) -> Value {
        version_response()
    }

    pub fn get_server(&self, klippy_state: &str) -> Value {
        server_response(klippy_state)
    }

    pub fn get_login(&self) -> Value {
        login_response()
    }

    pub fn get_settings(&self) -> Value {
        settings_response(&self.settings)
    }

    pub fn get_job(&self, klippy_state: &str, status: &Map<String, Value>) -> Value {
        job_response(klippy_state, status)
    }

    pub fn parse_job_post(
        &self,
        body: &Value,
        status: &Map<String, Value>,
    ) -> RpcResult<OctoJobCommand> {
        parse_job_command(body, status)
    }

    pub fn get_printer(&self, klippy_state: &str, status: &Map<String, Value>) -> Value {
        printer_response(klippy_state, status)
    }

    pub fn parse_commands(&self, body: &Value) -> RpcResult<Vec<String>> {
        parse_printer_commands(body)
    }

    pub fn get_printerprofiles(&self, status: &Map<String, Value>) -> Value {
        printerprofiles_response(status)
    }
}

/// `GET /api/version` -> `{"server": "1.5.0", "api": "0.1", "text": "OctoPrint (Moonraker v0.9.3-k2-rust)"}`.
pub fn version_response() -> Value {
    json!({
        "server": OCTOPRINT_SERVER_VERSION,
        "api": OCTOPRINT_API_VERSION,
        "text": format!("OctoPrint (Moonraker {MOONRAKER_VERSION})"),
    })
}

/// `GET /api/server` -> `{"version": "1.5.0", "server": "1.5.0", "safemode": null}`.
/// Includes both `"version"` (OctoPrint spec / OrcaSlicer) and `"server"` (Moonraker `octoprint_compat.py`).
pub fn server_response(_klippy_state: &str) -> Value {
    json!({
        "version": OCTOPRINT_SERVER_VERSION,
        "server": OCTOPRINT_SERVER_VERSION,
        "safemode": Value::Null,
    })
}

/// `GET|POST /api/login` and `GET /api/currentuser`.
pub fn login_response() -> Value {
    json!({
        "_is_external_client": false,
        "_login_mechanism": "apikey",
        "name": "_trust",
        "session": "_trust",
        "active": true,
        "user": true,
        "admin": true,
        "apikey": Value::Null,
        "permissions": [],
        "groups": ["admins", "users"],
    })
}

/// `GET /api/settings` matching Moonraker `octoprint_compat.py`.
pub fn settings_response(cfg: &OctoprintSettings) -> Value {
    let plugins = if cfg.enable_ufp {
        json!({
            "UltimakerFormatPackage": {
                "align_inline_thumbnail": false,
                "inline_thumbnail": false,
                "inline_thumbnail_align_value": "left",
                "inline_thumbnail_scale_value": "50",
                "installed": true,
                "installed_version": "0.2.2",
                "scale_inline_thumbnail": false,
                "state_panel_thumbnail": true,
            }
        })
    } else {
        json!({})
    };

    json!({
        "plugins": plugins,
        "feature": {
            "sdSupport": false,
            "temperatureGraph": false,
        },
        "webcam": {
            "flipH": cfg.flip_h,
            "flipV": cfg.flip_v,
            "rotate90": cfg.rotate_90,
            "streamUrl": cfg.stream_url,
            "webcamEnabled": cfg.webcam_enabled,
        },
    })
}

/// Derive OctoPrint state text (`"Operational"`, `"Printing"`, `"Paused"`, `"Error"`, `"Offline"`)
/// from Klippy connection state (`"ready"`, `"startup"`, `"disconnected"`, `"error"`, `"shutdown"`)
/// and cached `print_stats.state`.
pub fn map_octoprint_state(klippy_state: &str, status: &Map<String, Value>) -> &'static str {
    let ks = klippy_state.trim().to_ascii_lowercase();
    if ks == "disconnected" || ks == "startup" || ks.is_empty() {
        return "Offline";
    }
    if ks != "ready" {
        return "Error";
    }

    let pstate = status
        .get("print_stats")
        .and_then(|ps| ps.get("state"))
        .and_then(|v| v.as_str())
        .unwrap_or("standby");

    match pstate {
        "standby" | "complete" | "cancelled" => "Operational",
        "printing" => "Printing",
        "paused" => "Paused",
        _ => "Error",
    }
}

/// `GET /api/job` derived from cached Klippy `print_stats` + `virtual_sdcard`.
pub fn job_response(klippy_state: &str, status: &Map<String, Value>) -> Value {
    let state = map_octoprint_state(klippy_state, status);
    let ps = status.get("print_stats").and_then(|v| v.as_object());
    let vsd = status.get("virtual_sdcard").and_then(|v| v.as_object());

    let filename = ps
        .and_then(|m| m.get("filename"))
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty());

    if let Some(fname) = filename {
        let file_size = vsd.and_then(|m| m.get("file_size")).and_then(|v| v.as_u64());
        let file_pos = vsd
            .and_then(|m| m.get("file_position"))
            .and_then(|v| v.as_u64());
        let progress = vsd.and_then(|m| m.get("progress")).and_then(|v| v.as_f64());
        let print_dur = ps
            .and_then(|m| m.get("print_duration"))
            .and_then(|v| v.as_f64());
        let filament_used = ps
            .and_then(|m| m.get("filament_used"))
            .and_then(|v| v.as_f64());

        let completion = progress.map(|p| round2((p * 100.0).clamp(0.0, 100.0)));
        let print_time = print_dur.map(|d| d.max(0.0).round() as i64);
        let print_time_left = match (progress, print_dur) {
            (Some(p), Some(d))
                if (state == "Printing" || state == "Paused") && p > 0.001 && d > 0.0 =>
            {
                let total_est = d / p;
                Some((total_est - d).max(0.0).round() as i64)
            }
            _ => None,
        };
        let estimated_print_time = match (print_time, print_time_left) {
            (Some(pt), Some(left)) => Some(pt.saturating_add(left)),
            _ => None,
        };

        json!({
            "job": {
                "file": {
                    "name": fname,
                    "origin": "local",
                    "path": fname,
                    "size": file_size,
                },
                "estimatedPrintTime": estimated_print_time,
                "filament": {
                    "length": filament_used.map(round2),
                },
                "user": "_trust",
            },
            "progress": {
                "completion": completion,
                "filepos": file_pos,
                "printTime": print_time,
                "printTimeLeft": print_time_left,
                "printTimeOrigin": if print_time_left.is_some() {
                    json!("linear")
                } else {
                    Value::Null
                },
            },
            "state": state,
        })
    } else {
        json!({
            "job": {
                "file": { "name": Value::Null },
                "estimatedPrintTime": Value::Null,
                "filament": { "length": Value::Null },
                "user": Value::Null,
            },
            "progress": {
                "completion": Value::Null,
                "filepos": Value::Null,
                "printTime": Value::Null,
                "printTimeLeft": Value::Null,
                "printTimeOrigin": Value::Null,
            },
            "state": state,
        })
    }
}

/// Parse `POST /api/job` (`{"command": "cancel"|"pause"|"start"|"restart", "action": "pause"|"resume"|"toggle"}`).
pub fn parse_job_command(
    body: &Value,
    current_status: &Map<String, Value>,
) -> RpcResult<OctoJobCommand> {
    let obj = body
        .as_object()
        .ok_or_else(|| RpcError::bad_request("Expected JSON object for /api/job"))?;
    let cmd = obj
        .get("command")
        .and_then(|v| v.as_str())
        .ok_or_else(|| RpcError::bad_request("Missing 'command' in /api/job"))?
        .trim()
        .to_ascii_lowercase();

    match cmd.as_str() {
        "cancel" => Ok(OctoJobCommand::Cancel),
        "start" => Ok(OctoJobCommand::Start),
        "restart" => Ok(OctoJobCommand::Restart),
        "pause" => {
            let action = obj
                .get("action")
                .and_then(|v| v.as_str())
                .unwrap_or("toggle")
                .trim()
                .to_ascii_lowercase();
            match action.as_str() {
                "pause" => Ok(OctoJobCommand::Pause),
                "resume" => Ok(OctoJobCommand::Resume),
                "toggle" => {
                    let cur = current_status
                        .get("print_stats")
                        .and_then(|ps| ps.get("state"))
                        .and_then(|v| v.as_str())
                        .unwrap_or("standby");
                    match cur {
                        "paused" => Ok(OctoJobCommand::Resume),
                        "printing" => Ok(OctoJobCommand::Pause),
                        _ => Ok(OctoJobCommand::Noop),
                    }
                }
                other => Err(RpcError::bad_request(format!(
                    "Unsupported pause action '{other}' in /api/job"
                ))),
            }
        }
        other => Err(RpcError::bad_request(format!(
            "Unsupported command '{other}' in /api/job"
        ))),
    }
}

/// Build `temperature` map (`bed`, `tool0`, `tool1`, ...) from cached Klippy status objects.
pub fn extract_printer_temps(status: &Map<String, Value>) -> BTreeMap<String, Value> {
    let mut temps = BTreeMap::new();
    for (name, data) in status {
        let octo_key = if name == "heater_bed" {
            "bed".to_string()
        } else if let Some(rest) = name.strip_prefix("extruder") {
            if rest.is_empty() {
                "tool0".to_string()
            } else if let Ok(idx) = rest.parse::<u32>() {
                format!("tool{idx}")
            } else {
                continue;
            }
        } else {
            continue;
        };

        let Some(obj) = data.as_object() else {
            continue;
        };
        let actual = obj
            .get("temperature")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let target = obj.get("target").and_then(|v| v.as_f64()).unwrap_or(0.0);
        temps.insert(
            octo_key,
            json!({
                "actual": round2(actual),
                "offset": 0,
                "target": round2(target),
            }),
        );
    }
    temps
}

/// `GET /api/printer` (bed & tool0 temps/targets + OctoPrint state flags).
pub fn printer_response(klippy_state: &str, status: &Map<String, Value>) -> Value {
    let state = map_octoprint_state(klippy_state, status);
    let operational = state != "Error" && state != "Offline";
    let closed_or_error = !operational;

    json!({
        "temperature": extract_printer_temps(status),
        "state": {
            "text": state,
            "flags": {
                "operational": operational,
                "paused": state == "Paused",
                "printing": state == "Printing",
                "cancelling": state == "Cancelling",
                "pausing": false,
                "error": state == "Error",
                "ready": state == "Operational",
                "closedOrError": closed_or_error,
            },
        },
    })
}

/// Parse `POST /api/printer/command` (`{"commands": [...]}` or `{"command": "..."}`).
pub fn parse_printer_commands(body: &Value) -> RpcResult<Vec<String>> {
    let obj = body
        .as_object()
        .ok_or_else(|| RpcError::bad_request("Expected JSON object for /api/printer/command"))?;

    let mut out = Vec::new();
    if let Some(arr_val) = obj.get("commands") {
        let arr = arr_val
            .as_array()
            .ok_or_else(|| RpcError::bad_request("'commands' must be an array of strings"))?;
        for item in arr {
            let cmd = item
                .as_str()
                .ok_or_else(|| RpcError::bad_request("Each item in 'commands' must be a string"))?
                .trim();
            if !cmd.is_empty() {
                out.push(cmd.to_string());
            }
        }
    } else if let Some(single) = obj.get("command") {
        let cmd = single
            .as_str()
            .ok_or_else(|| RpcError::bad_request("'command' must be a string"))?
            .trim();
        if !cmd.is_empty() {
            out.push(cmd.to_string());
        }
    }
    Ok(out)
}

/// `GET /api/printerprofiles` -> `_default` Creality K2 Plus profile.
pub fn printerprofiles_response(status: &Map<String, Value>) -> Value {
    let heated_bed = status.is_empty() || status.contains_key("heater_bed");
    let heated_chamber = status.contains_key("chamber")
        || status.contains_key("heater_generic chamber_heater")
        || status.contains_key("heater_generic chamber");

    json!({
        "profiles": {
            "_default": {
                "id": "_default",
                "name": "Default",
                "color": "default",
                "model": "Creality K2 Plus",
                "default": true,
                "current": true,
                "heatedBed": heated_bed,
                "heatedChamber": heated_chamber,
                "volume": {
                    "width": 350.0,
                    "depth": 350.0,
                    "height": 350.0,
                    "formFactor": "rectangular",
                    "origin": "lowerleft",
                },
                "axes": {
                    "x": { "speed": 6000.0, "inverted": false },
                    "y": { "speed": 6000.0, "inverted": false },
                    "z": { "speed": 6000.0, "inverted": false },
                    "e": { "speed": 300.0, "inverted": false },
                },
            }
        }
    })
}

/// Parse `POST /api/files/moonraker/<relative_path>` (`{"command": "select", "print": true}`).
/// Returns `Ok(Some(gcode_filename))` when a print should be started, or `Ok(None)` for select-only.
pub fn parse_select_file_request(relative_path: &str, body: &Value) -> RpcResult<Option<String>> {
    let obj = body
        .as_object()
        .ok_or_else(|| RpcError::bad_request("Expected JSON object"))?;
    let cmd = obj
        .get("command")
        .and_then(|v| v.as_str())
        .ok_or_else(|| RpcError::bad_request("Missing 'command'"))?;
    if cmd != "select" {
        return Err(RpcError::bad_request(format!(
            "Unsupported Command: {cmd}"
        )));
    }
    let start_print = obj.get("print").and_then(|v| v.as_bool()).unwrap_or(false);
    if !start_print {
        return Ok(None);
    }
    let trimmed = relative_path.trim_matches('/');
    let (root, filename) = match trimmed.split_once('/') {
        Some((r, f)) => (r, f),
        None => ("gcodes", trimmed),
    };
    if root != "gcodes" {
        return Err(RpcError::bad_request(
            "File must be located in the 'gcodes' root",
        ));
    }
    if filename.is_empty() {
        return Err(RpcError::bad_request("Missing filename"));
    }
    Ok(Some(filename.to_string()))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_printing_status() -> Map<String, Value> {
        json!({
            "heater_bed": { "temperature": 50.049, "target": 50.0, "power": 0.42 },
            "extruder": { "temperature": 219.874, "target": 220.0, "power": 0.55 },
            "heater_generic chamber_heater": { "temperature": 38.2, "target": 40.0 },
            "temperature_sensor mcu_temp": { "temperature": 34.1 },
            "print_stats": {
                "filename": "3dbenchy_PLA_17m11s.gcode",
                "total_duration": 210.0,
                "print_duration": 100.0,
                "filament_used": 25.432,
                "state": "printing",
            },
            "virtual_sdcard": {
                "progress": 0.25,
                "is_active": true,
                "file_position": 488_881u64,
                "file_size": 1_955_527u64,
            }
        })
        .as_object()
        .unwrap()
        .clone()
    }

    #[test]
    fn test_octoprint_version_server_login_settings() {
        let ver = version_response();
        assert_eq!(ver["server"], "1.5.0");
        assert_eq!(ver["api"], "0.1");
        assert_eq!(ver["text"], "OctoPrint (Moonraker v0.9.3-k2-rust)");

        let srv = server_response("ready");
        assert_eq!(srv["version"], "1.5.0");
        assert_eq!(srv["server"], "1.5.0");
        assert!(srv["safemode"].is_null());

        let login = login_response();
        assert_eq!(login["_is_external_client"], false);
        assert_eq!(login["name"], "_trust");
        assert_eq!(login["active"], true);
        assert_eq!(login["user"], true);
        assert_eq!(login["admin"], true);

        let settings = settings_response(&OctoprintSettings::default());
        assert_eq!(
            settings["plugins"]["UltimakerFormatPackage"]["installed"],
            true
        );
        assert_eq!(settings["feature"]["sdSupport"], false);
        assert_eq!(settings["webcam"]["streamUrl"], "/webcam/?action=stream");
        assert_eq!(settings["webcam"]["webcamEnabled"], true);
    }

    #[test]
    fn test_octoprint_printer_and_job_responses() {
        let status = sample_printing_status();
        let pr = printer_response("ready", &status);
        assert_eq!(pr["state"]["text"], "Printing");
        assert_eq!(pr["state"]["flags"]["printing"], true);
        assert_eq!(pr["state"]["flags"]["operational"], true);
        assert_eq!(pr["state"]["flags"]["ready"], false);
        assert_eq!(pr["state"]["flags"]["closedOrError"], false);
        assert_eq!(pr["temperature"]["bed"]["actual"], 50.05);
        assert_eq!(pr["temperature"]["bed"]["target"], 50.0);
        assert_eq!(pr["temperature"]["tool0"]["actual"], 219.87);
        assert_eq!(pr["temperature"]["tool0"]["target"], 220.0);
        // Plain temperature_sensor and chamber_heater must not pollute tool/bed map
        assert!(pr["temperature"].get("mcu_temp").is_none());

        let job = job_response("ready", &status);
        assert_eq!(job["state"], "Printing");
        assert_eq!(job["job"]["file"]["name"], "3dbenchy_PLA_17m11s.gcode");
        assert_eq!(job["progress"]["completion"], 25.0);
        assert_eq!(job["progress"]["filepos"], 488_881);
        assert_eq!(job["progress"]["printTime"], 100);
        assert_eq!(job["progress"]["printTimeLeft"], 300);

        // Offline / empty status
        let empty = Map::new();
        let off_pr = printer_response("startup", &empty);
        assert_eq!(off_pr["state"]["text"], "Offline");
        assert_eq!(off_pr["state"]["flags"]["operational"], false);
        assert_eq!(off_pr["state"]["flags"]["closedOrError"], true);

        let idle_job = job_response("ready", &empty);
        assert_eq!(idle_job["state"], "Operational");
        assert!(idle_job["job"]["file"]["name"].is_null());
        assert!(idle_job["progress"]["completion"].is_null());
    }

    #[test]
    fn test_octoprint_job_commands_gcode_and_profiles() {
        let mut status = sample_printing_status();
        assert_eq!(
            parse_job_command(&json!({"command": "cancel"}), &status).unwrap(),
            OctoJobCommand::Cancel
        );
        assert_eq!(
            parse_job_command(&json!({"command": "pause", "action": "pause"}), &status).unwrap(),
            OctoJobCommand::Pause
        );
        assert_eq!(
            parse_job_command(&json!({"command": "pause", "action": "toggle"}), &status).unwrap(),
            OctoJobCommand::Pause
        );

        status.insert("print_stats".to_string(), json!({"state": "paused"}));
        assert_eq!(
            parse_job_command(&json!({"command": "pause", "action": "toggle"}), &status).unwrap(),
            OctoJobCommand::Resume
        );
        assert_eq!(
            parse_job_command(&json!({"command": "pause", "action": "resume"}), &status).unwrap(),
            OctoJobCommand::Resume
        );

        let cmds =
            parse_printer_commands(&json!({"commands": ["G28", "  M104 S215  ", ""]})).unwrap();
        assert_eq!(cmds, vec!["G28", "M104 S215"]);
        let single = parse_printer_commands(&json!({"command": "M105"})).unwrap();
        assert_eq!(single, vec!["M105"]);

        let prof = printerprofiles_response(&status);
        assert_eq!(prof["profiles"]["_default"]["id"], "_default");
        assert_eq!(prof["profiles"]["_default"]["heatedBed"], true);
        assert_eq!(prof["profiles"]["_default"]["heatedChamber"], true);

        assert_eq!(
            parse_select_file_request(
                "gcodes/folder/part.gcode",
                &json!({"command": "select", "print": true})
            )
            .unwrap(),
            Some("folder/part.gcode".to_string())
        );
        assert_eq!(
            parse_select_file_request(
                "gcodes/part.gcode",
                &json!({"command": "select", "print": false})
            )
            .unwrap(),
            None
        );
    }
}
