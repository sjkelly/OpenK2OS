#![deny(warnings)]
//! End-to-end integration tests for `k2klippy` Core Host (`config`, `template`, `reactor`,
//! `gcode`, `webhooks`, and `cli`).
//!
//! Spins up `k2klippy` over a real Unix domain socket (`0x03` ETX-framed JSON-RPC), executes
//! the full Moonraker UDS handshake (`info` -> `gcode/subscribe_output` -> `objects/list` ->
//! `objects/subscribe` -> `register_remote_method`), runs Jinja2 macros + `SET_GCODE_VARIABLE` +
//! `virtual_sdcard` print job lifecycle (including `pause_resume/pause` and `pause_resume/resume`),
//! and verifies diff-only `notify_status_update` notifications through `print_stats.state == "complete"`.

use std::fs;
use std::io::{Read, Write};
use std::os::unix::net::UnixStream;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};

use k2klippy::cli::{parse_cli_args, spawn_klippy_runtime, CliParseOutcome};
use memchr::memchr;
use serde_json::{json, Value as JsonValue};

static E2E_SEQ: AtomicU64 = AtomicU64::new(1);

fn make_e2e_dir(label: &str) -> PathBuf {
    let seq = E2E_SEQ.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "k2klippy_core_e2e_{}_{}_{}",
        label,
        std::process::id(),
        seq
    ));
    fs::create_dir_all(&dir).expect("create e2e temp dir");
    dir
}

struct UdsTestClient {
    stream: UnixStream,
    rx_buf: Vec<u8>,
}

impl UdsTestClient {
    fn connect(path: &PathBuf) -> Self {
        let stream = UnixStream::connect(path).expect("connect to klippy_uds");
        stream
            .set_read_timeout(Some(Duration::from_secs(5)))
            .expect("set read timeout");
        Self {
            stream,
            rx_buf: Vec::with_capacity(4096),
        }
    }

    fn send(&mut self, msg: &JsonValue) {
        let mut encoded = serde_json::to_vec(msg).expect("encode json request");
        encoded.push(0x03);
        self.stream
            .write_all(&encoded)
            .expect("write ETX request frame");
    }

    fn recv_frame(&mut self) -> JsonValue {
        let mut chunk = [0u8; 4096];
        loop {
            if let Some(pos) = memchr(0x03, &self.rx_buf) {
                let raw: Vec<u8> = self.rx_buf.drain(..pos).collect();
                self.rx_buf.drain(..1);
                return serde_json::from_slice(&raw).expect("decode ETX response frame");
            }
            let n = self
                .stream
                .read(&mut chunk)
                .expect("read from klippy_uds");
            assert!(n > 0, "unexpected EOF from k2klippy UDS");
            self.rx_buf.extend_from_slice(&chunk[..n]);
        }
    }

    /// Send an RPC with integer `id` and collect any interleaved async push notifications
    /// until the matching `"id"` response arrives.
    fn call_collect(
        &mut self,
        id: i64,
        method: &str,
        params: JsonValue,
        pushes: &mut Vec<JsonValue>,
    ) -> JsonValue {
        self.send(&json!({
            "id": id,
            "method": method,
            "params": params,
        }));
        let deadline = Instant::now() + Duration::from_secs(5);
        while Instant::now() < deadline {
            let frame = self.recv_frame();
            if frame.get("id").and_then(|v| v.as_i64()) == Some(id) {
                return frame;
            }
            pushes.push(frame);
        }
        panic!("Timed out waiting for response to id={} method={}", id, method);
    }
}

#[test]
fn full_moonraker_uds_handshake_jinja_macros_and_virtual_sdcard_lifecycle() {
    let dir = make_e2e_dir("moonraker_handshake");
    let uds_path = dir.join("klippy_uds");
    let log_path = dir.join("klippy.log");
    let cfg_path = dir.join("printer.cfg");
    let gcodes_dir = dir.join("gcodes");
    fs::create_dir_all(&gcodes_dir).unwrap();

    // Write an included macro config file to exercise `[include ...]` + Jinja2 macros + `rename_existing`!
    let macros_cfg_path = dir.join("macros.cfg");
    fs::write(
        &macros_cfg_path,
        r#"
# Included macro suite for E2E verification
[gcode_macro PAUSE]
rename_existing: PAUSE_BASE
variable_saved_temp: 0.0
gcode:
    {% set cur_t = printer.extruder.target|float %}
    SET_GCODE_VARIABLE MACRO=PAUSE VARIABLE=saved_temp VALUE={cur_t}
    PAUSE_BASE

[gcode_macro RESUME]
rename_existing: RESUME_BASE
gcode:
    {% set restore_t = printer["gcode_macro PAUSE"].saved_temp|float %}
    {% if restore_t > 0 %}
        M104 S{restore_t}
    {% endif %}
    RESUME_BASE

[gcode_macro M141]
description: Set chamber heater target
variable_last_target: 0
gcode:
    {% set s = params.S|default(0)|int %}
    SET_GCODE_VARIABLE MACRO=M141 VARIABLE=last_target VALUE={s}
    SET_HEATER_TEMPERATURE HEATER=chamber_heater TARGET={s}
    RESPOND TYPE=command MSG="action:prompt_begin Chamber target {s}C"
    { action_call_remote_method("notify_chamber_target", target=s, active=(s > 0)) }
"#,
    )
    .unwrap();

    // Write a multi-layer SD G-code print job.
    let job_path = gcodes_dir.join("test_part.gcode");
    let mut job_lines = String::from(
        "; K2 Plus E2E print job\n\
         G90\n\
         M83\n\
         G28\n\
         M104 S215\n\
         M140 S60\n\
         SET_PRINT_STATS_INFO TOTAL_LAYER=3 CURRENT_LAYER=1\n\
         M73 P10\n\
         M117 Layer 1/3\n",
    );
    for layer in 1..=3 {
        job_lines.push_str(&format!(
            "SET_PRINT_STATS_INFO CURRENT_LAYER={layer}\n\
             G1 X{x} Y{y} Z{z:.2} E1.50 F6000\n\
             M73 P{pct}\n",
            x = 50 + layer * 10,
            y = 50 + layer * 10,
            z = 0.2 * (layer as f64),
            pct = (layer * 100) / 3,
        ));
    }
    job_lines.push_str("M117 Print Finished\n");
    fs::write(&job_path, job_lines).unwrap();

    // Root `printer.cfg` (`kinematics: none` + `serial: /dev/null`)
    fs::write(
        &cfg_path,
        format!(
            "[mcu]\n\
             serial: /dev/null\n\
             \n\
             [printer]\n\
             kinematics: none\n\
             max_velocity: 800\n\
             max_accel: 30000\n\
             \n\
             [heater_bed]\n\
             [heater_generic chamber_heater]\n\
             [pause_resume]\n\
             [display_status]\n\
             [respond]\n\
             [idle_timeout]\n\
             timeout: 600\n\
             \n\
             [virtual_sdcard]\n\
             path: {}\n\
             \n\
             [include macros.cfg]\n",
            gcodes_dir.display()
        ),
    )
    .unwrap();

    // Parse exact Klipper CLI flags (`-a`, `-l`, `<printer.cfg>`) and boot `k2klippy`!
    let cli_args = vec![
        "k2klippy".to_string(),
        "-a".to_string(),
        uds_path.display().to_string(),
        "-l".to_string(),
        log_path.display().to_string(),
        cfg_path.display().to_string(),
    ];
    let CliParseOutcome::Run(opts) = parse_cli_args(&cli_args).expect("parse CLI args") else {
        panic!("expected CliParseOutcome::Run");
    };

    let runtime = spawn_klippy_runtime(opts).expect("boot k2klippy runtime");

    let mut moonraker = UdsTestClient::connect(&uds_path);
    let mut helix = UdsTestClient::connect(&uds_path);
    let mut pushes: Vec<JsonValue> = Vec::new();

    // 1. `info` handshake (both Moonraker and HelixScreen connected concurrently!)
    let info_resp = moonraker.call_collect(
        1,
        "info",
        json!({
            "client_info": {
                "program": "Moonraker",
                "version": "v0.9.3-k2-rust"
            }
        }),
        &mut pushes,
    );
    assert_eq!(info_resp["result"]["state"], "ready");
    assert_eq!(
        info_resp["result"]["config_file"],
        cfg_path.display().to_string()
    );
    assert_eq!(
        info_resp["result"]["log_file"],
        log_path.display().to_string()
    );

    let mut helix_pushes = Vec::new();
    let helix_info = helix.call_collect(
        100,
        "info",
        json!({ "client_info": { "program": "HelixScreen", "version": "1.1.2" } }),
        &mut helix_pushes,
    );
    assert_eq!(helix_info["result"]["state"], "ready");

    // 2. `gcode/subscribe_output` & `register_remote_method`
    let sub_out_resp = moonraker.call_collect(
        2,
        "gcode/subscribe_output",
        json!({
            "response_template": { "method": "process_gcode_response" }
        }),
        &mut pushes,
    );
    assert!(sub_out_resp.get("error").is_none());

    let reg_remote_resp = moonraker.call_collect(
        3,
        "register_remote_method",
        json!({
            "remote_method": "notify_chamber_target",
            "response_template": { "method": "remote_chamber_event" }
        }),
        &mut pushes,
    );
    assert!(reg_remote_resp.get("error").is_none());

    // 3. `objects/list`
    let list_resp = moonraker.call_collect(4, "objects/list", json!({}), &mut pushes);
    let listed: Vec<String> = list_resp["result"]["objects"]
        .as_array()
        .unwrap()
        .iter()
        .filter_map(|v| v.as_str().map(|s| s.to_string()))
        .collect();
    for expected_obj in [
        "webhooks",
        "configfile",
        "toolhead",
        "gcode_move",
        "print_stats",
        "virtual_sdcard",
        "pause_resume",
        "display_status",
        "idle_timeout",
        "gcode_macro M141",
        "gcode_macro PAUSE",
        "gcode_macro RESUME",
    ] {
        assert!(
            listed.contains(&expected_obj.to_string()),
            "missing '{}' in objects/list: {:?}",
            expected_obj,
            listed
        );
    }

    // 4. `objects/subscribe` (omitting `response_template` defaults to `"notify_status_update"`,
    //    and empty array `"print_stats": []` subscribes to ALL fields of `print_stats`!)
    let sub_resp = moonraker.call_collect(
        5,
        "objects/subscribe",
        json!({
            "objects": {
                "webhooks": null,
                "print_stats": [],
                "virtual_sdcard": [],
                "pause_resume": null,
                "display_status": null,
                "heater_generic chamber_heater": ["target", "temperature"],
                "gcode_macro M141": null,
                "gcode_macro PAUSE": null
            }
        }),
        &mut pushes,
    );
    assert_eq!(
        sub_resp["result"]["status"]["print_stats"]["state"],
        "standby"
    );
    assert_eq!(
        sub_resp["result"]["status"]["gcode_macro M141"]["last_target"],
        0
    );

    // 5. Execute Jinja2 macro `M141 S50` (`SET_GCODE_VARIABLE` + `RESPOND` prompt + `action_call_remote_method`)
    let script_resp = moonraker.call_collect(
        6,
        "gcode/script",
        json!({ "script": "M141 S50" }),
        &mut pushes,
    );
    assert!(script_resp.get("error").is_none(), "M141 failed: {script_resp}");

    // Strict causal ordering guarantee: BOTH `process_gcode_response` AND `remote_chamber_event`
    // MUST already be in `pushes` before `call_collect` received the `id=6` `gcode/script` reply!
    assert!(
        pushes.iter().any(|p| {
            p["method"] == "process_gcode_response"
                && p["params"]["response"] == "// action:prompt_begin Chamber target 50C"
        }),
        "process_gcode_response must arrive strictly BEFORE gcode/script reply: {:?}",
        pushes
    );
    assert!(
        pushes.iter().any(|p| {
            p["method"] == "remote_chamber_event"
                && p["params"]["target"] == 50
                && p["params"]["active"] == true
        }),
        "remote_chamber_event must arrive strictly BEFORE gcode/script reply: {:?}",
        pushes
    );

    // Read until we have observed the gcode response, remote method call, and diff-only status update!
    let deadline = Instant::now() + Duration::from_secs(3);
    while Instant::now() < deadline {
        let has_prompt = pushes.iter().any(|p| {
            p["method"] == "process_gcode_response"
                && p["params"]["response"] == "// action:prompt_begin Chamber target 50C"
        });
        let has_remote = pushes.iter().any(|p| {
            p["method"] == "remote_chamber_event"
                && p["params"]["target"] == 50
                && p["params"]["active"] == true
        });
        let has_macro_diff = pushes.iter().any(|p| {
            p["method"] == "notify_status_update"
                && p["params"]["status"]["gcode_macro M141"]["last_target"] == 50
        });
        if has_prompt && has_remote && has_macro_diff {
            break;
        }
        pushes.push(moonraker.recv_frame());
    }

    assert!(
        pushes.iter().any(|p| {
            p["method"] == "process_gcode_response"
                && p["params"]["response"] == "// action:prompt_begin Chamber target 50C"
        }),
        "Missing '// action:prompt_begin' gcode response push: {:?}",
        pushes
    );
    assert!(
        pushes.iter().any(|p| {
            p["method"] == "remote_chamber_event" && p["params"]["target"] == 50
        }),
        "Missing remote_chamber_event push: {:?}",
        pushes
    );
    // Verify diff-only semantics: `pause_resume` did NOT change during `M141 S50`, so it must NOT appear in the diff!
    let m141_diff = pushes
        .iter()
        .find(|p| {
            p["method"] == "notify_status_update"
                && p["params"]["status"]["gcode_macro M141"]["last_target"] == 50
        })
        .expect("Missing notify_status_update diff for gcode_macro M141");
    assert!(
        m141_diff["params"]["status"].get("pause_resume").is_none(),
        "Diff must omit unchanged objects, got: {}",
        m141_diff
    );

    // 6. Test `PAUSE` / `RESUME` macro chain (`rename_existing: PAUSE_BASE` + `SET_GCODE_VARIABLE`)
    moonraker.call_collect(7, "gcode/script", json!({ "script": "M104 S205" }), &mut pushes);
    let pause_resp = moonraker.call_collect(8, "pause_resume/pause", json!({}), &mut pushes);
    assert!(pause_resp.get("error").is_none());

    let query_paused = moonraker.call_collect(
        9,
        "objects/query",
        json!({
            "objects": {
                "pause_resume": null,
                "gcode_macro PAUSE": null
            }
        }),
        &mut pushes,
    );
    assert_eq!(
        query_paused["result"]["status"]["pause_resume"]["is_paused"],
        true
    );
    assert_eq!(
        query_paused["result"]["status"]["gcode_macro PAUSE"]["saved_temp"],
        205.0
    );

    let resume_resp = moonraker.call_collect(10, "pause_resume/resume", json!({}), &mut pushes);
    assert!(resume_resp.get("error").is_none());

    // 7. Virtual SD card print job lifecycle -> wait for `notify_status_update` with `print_stats.state == "complete"`!
    let start_sd = moonraker.call_collect(
        11,
        "gcode/script",
        json!({ "script": "SDCARD_PRINT_FILE FILENAME=test_part.gcode" }),
        &mut pushes,
    );
    assert!(start_sd.get("error").is_none());

    let sd_deadline = Instant::now() + Duration::from_secs(5);
    while Instant::now() < sd_deadline {
        let completed = pushes.iter().any(|p| {
            p["method"] == "notify_status_update"
                && p["params"]["status"]["print_stats"]["state"] == "complete"
        });
        if completed {
            break;
        }
        pushes.push(moonraker.recv_frame());
    }

    assert!(
        pushes.iter().any(|p| {
            p["method"] == "notify_status_update"
                && p["params"]["status"]["print_stats"]["state"] == "complete"
        }),
        "Expected notify_status_update diff transitioning print_stats.state to 'complete', got: {:?}",
        pushes
    );

    // Final `objects/query` verification of completed print metrics.
    let final_q = moonraker.call_collect(
        12,
        "objects/query",
        json!({
            "objects": {
                "print_stats": null,
                "virtual_sdcard": null,
                "display_status": null
            }
        }),
        &mut pushes,
    );
    let final_ps = &final_q["result"]["status"]["print_stats"];
    assert_eq!(final_ps["state"], "complete");
    assert_eq!(final_ps["filename"], "test_part.gcode");
    assert!((final_ps["filament_used"].as_f64().unwrap() - 4.5).abs() < 1e-6);
    assert_eq!(final_ps["info"]["total_layer"], 3);
    assert_eq!(final_ps["info"]["current_layer"], 3);

    let final_sd = &final_q["result"]["status"]["virtual_sdcard"];
    assert_eq!(final_sd["is_active"], false);
    assert!((final_sd["progress"].as_f64().unwrap() - 1.0).abs() < 1e-6);

    assert_eq!(
        final_q["result"]["status"]["display_status"]["message"],
        "Print Finished"
    );

    // 8. Test `emergency_stop` immediate `"shutdown"` transition!
    let estop_resp = moonraker.call_collect(13, "emergency_stop", json!({}), &mut pushes);
    assert!(estop_resp.get("error").is_none());
    let post_estop = moonraker.call_collect(14, "info", json!({}), &mut pushes);
    assert_eq!(post_estop["result"]["state"], "shutdown");

    runtime.shutdown().expect("clean k2klippy shutdown");
    assert!(log_path.is_file(), "expected logfile to be written");
    let _ = fs::remove_dir_all(&dir);
}
