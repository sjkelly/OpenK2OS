//! Host & hardware diagnostic runner (`probe`, `draw-test`, and deterministic `sim` scenarios)
//! for `k2screen`.

use std::fs;
use std::io;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use serde::{Deserialize, Serialize};

use k2raker::ui_ipc::{PrintState, UiCommand, UiIpcServer, DEFAULT_UI_IPC_SOCKET};

use crate::backlight::{
    BacklightControl, BacklightPolicy, BacklightProbeInfo, BacklightState, SimBacklight,
    SysfsBacklight, DEFAULT_BACKLIGHT_DIR, K2_PWM5_FLOOR_PCT,
};
use crate::client::{SimIpcBackend, SimUiClient, UdsUiClient, UiClient};
use crate::fb::{
    Canvas, DirtyTracker, DisplaySink, FbDevice, FbInfo, Rect, Rotation, SimDisplay, TextAlign,
    DEFAULT_FB_PATH,
};
use crate::runtime::{RuntimeSession, SyncWifiRunner};
use crate::settings::ScreenSettings;
use crate::touch::{
    EvdevTouch, GestureDetector, InputSource, SimTouch, TouchDeviceInfo, TouchGesture,
    DEFAULT_TOUCH_PATH,
};
use crate::ui::{Modal, Screen, UiAction, LOGICAL_H, LOGICAL_W};
use crate::wifi::{
    SimWifi, WifiControl, WifiStatus, WpaSupplicantClient, DEFAULT_WPA_CLIENT_DIR,
    DEFAULT_WPA_CTRL_SOCK,
};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ProbeEntry<T> {
    pub ok: bool,
    pub value: Option<T>,
    pub error: Option<String>,
}

impl<T> ProbeEntry<T> {
    fn from_result(res: Result<T, String>) -> Self {
        match res {
            Ok(v) => Self {
                ok: true,
                value: Some(v),
                error: None,
            },
            Err(e) => Self {
                ok: false,
                value: None,
                error: Some(e),
            },
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct UiIpcProbeSummary {
    pub socket_path: String,
    pub klippy_state: String,
    pub hostname: String,
    pub printer_model: String,
    pub extruder_temp: f32,
    pub bed_temp: f32,
    pub chamber_temp: f32,
    pub print_state: PrintState,
    pub active_slot: String,
    pub cfs_connected: bool,
    pub cfs_slots_count: usize,
    pub motor_count: usize,
    pub motors_online: usize,
    pub service_count: usize,
    pub files_count: usize,
    pub sample_thumb: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ProbeReport {
    pub fb: ProbeEntry<FbInfo>,
    pub touch: ProbeEntry<TouchDeviceInfo>,
    pub backlight: ProbeEntry<BacklightProbeInfo>,
    pub wifi: ProbeEntry<WifiStatus>,
    pub ui_ipc: ProbeEntry<UiIpcProbeSummary>,
}

#[derive(Debug, Clone)]
pub struct ProbeConfig {
    pub fb_path: PathBuf,
    pub touch_path: PathBuf,
    pub backlight_dir: PathBuf,
    pub wpa_ctrl_sock: PathBuf,
    pub wpa_client_dir: PathBuf,
    pub ui_ipc_sock: PathBuf,
}

impl Default for ProbeConfig {
    fn default() -> Self {
        Self {
            fb_path: PathBuf::from(DEFAULT_FB_PATH),
            touch_path: PathBuf::from(DEFAULT_TOUCH_PATH),
            backlight_dir: PathBuf::from(DEFAULT_BACKLIGHT_DIR),
            wpa_ctrl_sock: PathBuf::from(DEFAULT_WPA_CTRL_SOCK),
            wpa_client_dir: PathBuf::from(DEFAULT_WPA_CLIENT_DIR),
            ui_ipc_sock: PathBuf::from(DEFAULT_UI_IPC_SOCKET),
        }
    }
}

/// Strictly read-only diagnostic probe across display, touch, backlight, Wi-Fi, and `/run/k2raker-ui.sock`.
pub fn run_probe(cfg: &ProbeConfig) -> ProbeReport {
    let fb = ProbeEntry::from_result(FbDevice::probe(&cfg.fb_path).map_err(|e| e.to_string()));
    let touch = ProbeEntry::from_result(
        EvdevTouch::probe_device(&cfg.touch_path).map_err(|e| e.to_string()),
    );
    let backlight = ProbeEntry::from_result(
        SysfsBacklight::new(&cfg.backlight_dir, K2_PWM5_FLOOR_PCT)
            .probe()
            .map_err(|e| e.to_string()),
    );
    let wifi = ProbeEntry::from_result(
        WpaSupplicantClient::connect(&cfg.wpa_ctrl_sock, &cfg.wpa_client_dir)
            .and_then(|c| c.status())
            .map_err(|e| e.to_string()),
    );
    let ui_ipc = ProbeEntry::from_result(
        UdsUiClient::probe_socket(&cfg.ui_ipc_sock)
            .map(|(snap, files)| {
                let motors_online = snap.motors.iter().filter(|m| m.online).count();
                let sample_thumb = files
                    .iter()
                    .find(|f| !f.thumb_rel_path.is_empty())
                    .map(|f| f.thumb_rel_path.clone())
                    .unwrap_or_default();
                UiIpcProbeSummary {
                    socket_path: cfg.ui_ipc_sock.display().to_string(),
                    klippy_state: snap.klippy_state,
                    hostname: snap.hostname,
                    printer_model: snap.printer_model,
                    extruder_temp: snap.extruder_temp,
                    bed_temp: snap.bed_temp,
                    chamber_temp: snap.chamber_temp,
                    print_state: snap.print_state,
                    active_slot: snap.active_slot,
                    cfs_connected: snap.cfs_connected,
                    cfs_slots_count: snap.cfs_slots.len(),
                    motor_count: snap.motors.len(),
                    motors_online,
                    service_count: snap.services.len(),
                    files_count: files.len(),
                    sample_thumb,
                }
            })
            .map_err(|e| e.to_string()),
    );

    ProbeReport {
        fb,
        touch,
        backlight,
        wifi,
        ui_ipc,
    }
}

/// Render a high-contrast dark-theme Stage 1 visual verification card (`draw-test`).
pub fn render_test_card(width: u32, height: u32) -> Canvas {
    let mut c = Canvas::new_filled(width, height, 0xff0f_1218);

    // Header bar
    c.fill_rect(0, 0, width, 54, 0xff16_1b24);
    c.draw_hline(0, 54, width as i32, 0xff28_3142);
    c.draw_text(
        18,
        19,
        1,
        0xffe5_e7eb,
        "K2SCREEN STAGE 1  |  PURE-RUST 2D ENGINE",
    );
    c.fill_rounded_rect(Rect::new(width as i32 - 126, 9, 110, 36), 8, 0xffdc_2626);
    c.draw_text_clipped(
        Rect::new(width as i32 - 126, 9, 110, 36),
        1,
        0xffff_ffff,
        TextAlign::Center,
        "E-STOP",
    );

    // Corner alignment crosshairs (exact 270 deg pixel verification)
    for (cx, cy) in [
        (12, 66),
        (width as i32 - 13, 66),
        (12, height as i32 - 13),
        (width as i32 - 13, height as i32 - 13),
    ] {
        c.draw_hline(cx - 8, cy, 17, 0xff38_bdf8);
        c.draw_vline(cx, cy - 8, 17, 0xff38_bdf8);
    }

    // Left hero thermal + progress card
    let card_left = Rect::new(24, 72, (width as i32 / 2) - 36, height as i32 - 96);
    c.fill_rounded_rect(card_left, 14, 0xff18_1e29);
    c.stroke_rounded_rect(card_left, 14, 2, 0xff2b_3548);
    c.draw_text(
        card_left.x + 18,
        card_left.y + 16,
        1,
        0xff94_a3b8,
        "THERMALS & TELEMETRY",
    );

    let cx0 = card_left.x + 76;
    let cy0 = card_left.y + 115;
    c.draw_ring_arc(cx0, cy0, 50.0, 39.0, 0.0, 360.0, 0xff25_2e3e);
    c.draw_ring_arc(cx0, cy0, 50.0, 39.0, 0.0, 265.0, 0xfff9_7316);
    c.draw_text_clipped(
        Rect::new(cx0 - 40, cy0 - 12, 80, 24),
        1,
        0xffff_ffff,
        TextAlign::Center,
        "220°C",
    );

    let cx1 = card_left.x + 210;
    c.draw_ring_arc(cx1, cy0, 50.0, 39.0, 0.0, 360.0, 0xff25_2e3e);
    c.draw_ring_arc(cx1, cy0, 50.0, 39.0, 0.0, 210.0, 0xff3b_82f6);
    c.draw_text_clipped(
        Rect::new(cx1 - 40, cy0 - 12, 80, 24),
        1,
        0xffff_ffff,
        TextAlign::Center,
        "60.0°C",
    );

    c.draw_text(
        card_left.x + 18,
        card_left.y + 190,
        2,
        0xff38_bdf8,
        "PRINTING 68%",
    );
    c.draw_progress_bar(
        Rect::new(card_left.x + 18, card_left.y + 235, card_left.w - 36, 22),
        10,
        0.68,
        0xff25_2e3e,
        0xff22_c55e,
    );
    c.fill_rect_alpha(
        card_left.x + 18,
        card_left.y + 275,
        card_left.w - 36,
        38,
        0x663b_82f6,
    );
    c.draw_text_clipped(
        Rect::new(card_left.x + 26, card_left.y + 275, card_left.w - 52, 38),
        1,
        0xffe2_e8f0,
        TextAlign::Left,
        "File: 3DBenchy_PLA_34m.gcode (L142/240)",
    );

    // Right swatches & font scale verification card
    let card_right = Rect::new(
        (width as i32 / 2) + 12,
        72,
        (width as i32 / 2) - 36,
        height as i32 - 96,
    );
    c.fill_rounded_rect(card_right, 14, 0xff18_1e29);
    c.stroke_rounded_rect(card_right, 14, 2, 0xff2b_3548);
    c.draw_text(
        card_right.x + 18,
        card_right.y + 16,
        1,
        0xff94_a3b8,
        "SWATCHES & TYPOGRAPHY",
    );

    let swatches = [0xffef_4444, 0xfff5_9e0b, 0xff22_c55e, 0xff3b_82f6, 0xff06_b6d4, 0xfff4_f4f5];
    for (idx, col) in swatches.iter().enumerate() {
        let sx = card_right.x + 18 + (idx as i32) * 52;
        c.fill_rounded_rect(Rect::new(sx, card_right.y + 52, 42, 42), 8, *col);
    }

    c.draw_text(card_right.x + 18, card_right.y + 114, 1, 0xffe5_e7eb, "1x: X120.5 Y180.0 Z0.24");
    c.draw_text(card_right.x + 18, card_right.y + 148, 2, 0xfff8_fafc, "2x: 215°C");
    c.draw_text(card_right.x + 18, card_right.y + 198, 3, 0xff22_c55e, "3x OK");
    c.draw_circle_filled(card_right.x + 300, card_right.y + 225, 20, 0xffa8_55f7);
    c.draw_line(
        card_right.x + 18,
        card_right.y + 275,
        card_right.x + card_right.w - 18,
        card_right.y + 305,
        3,
        0xfff5_9e0b,
    );

    c
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimScenarioResult {
    pub name: String,
    pub passed: bool,
    pub frame_hash: String,
    pub details: String,
}

fn render_status_snapshot_canvas(
    title: &str,
    snap: &k2raker::ui_ipc::UiSnapshot,
    wifi_ssid: &str,
    backlight_pct: u8,
) -> Canvas {
    let mut c = Canvas::new_filled(800, 480, 0xff0f_1218);
    c.fill_rect(0, 0, 800, 52, 0xff16_1b24);
    c.draw_text(16, 18, 1, 0xff38_bdf8, title);
    c.draw_text(
        480,
        18,
        1,
        0xffcbd5e1,
        &format!("WiFi:{wifi_ssid}  BL:{backlight_pct}%"),
    );

    let state_col = match snap.print_state {
        PrintState::Printing => 0xff22_c55e,
        PrintState::Paused => 0xfff5_9e0b,
        PrintState::Error => 0xffef_4444,
        _ => 0xff3b_82f6,
    };
    c.fill_rounded_rect(Rect::new(24, 72, 752, 92), 12, 0xff18_1e29);
    c.stroke_rounded_rect(Rect::new(24, 72, 752, 92), 12, 2, state_col);
    c.draw_text(
        42,
        92,
        2,
        0xffff_ffff,
        &format!(
            "State: {}  ({:.0}%)",
            snap.print_state.as_str().to_ascii_uppercase(),
            snap.print_progress * 100.0
        ),
    );
    c.draw_progress_bar(Rect::new(42, 134, 716, 16), 8, snap.print_progress, 0xff25_2e3e, state_col);

    c.fill_rounded_rect(Rect::new(24, 184, 368, 140), 12, 0xff18_1e29);
    c.draw_text(42, 202, 1, 0xff94_a3b8, "HEATERS");
    c.draw_text(
        42,
        232,
        1,
        0xfff9_7316,
        &format!("Nozzle: {:.1} / {:.0}°C", snap.extruder_temp, snap.extruder_target),
    );
    c.draw_text(
        42,
        262,
        1,
        0xff3b_82f6,
        &format!("Bed:    {:.1} / {:.0}°C", snap.bed_temp, snap.bed_target),
    );
    c.draw_text(
        42,
        292,
        1,
        0xff22_c55e,
        &format!("Chmbr:  {:.1} / {:.0}°C", snap.chamber_temp, snap.chamber_target),
    );

    c.fill_rounded_rect(Rect::new(408, 184, 368, 140), 12, 0xff18_1e29);
    c.draw_text(426, 202, 1, 0xff94_a3b8, "KLIPPY / SLOT");
    c.draw_text(426, 232, 1, 0xffff_ffff, &format!("Klippy: {}", snap.klippy_state));
    c.draw_text(426, 262, 1, 0xff38_bdf8, &format!("Slot:   {}", snap.active_slot));
    c.draw_text(426, 292, 1, 0xffcbd5e1, &format!("Layer:  {}/{}", snap.current_layer, snap.total_layers));

    c
}

/// Run deterministic Stage 1 simulator scenarios across all hardware and IPC traits.
pub fn run_sim_scenarios(
    scenario: &str,
    out_dir: Option<&Path>,
) -> io::Result<Vec<SimScenarioResult>> {
    let want_all = scenario == "all";
    let mut results = Vec::new();
    let mut dirty = DirtyTracker::default();

    let maybe_write = |name: &str, disp: &SimDisplay| -> io::Result<()> {
        if let Some(dir) = out_dir {
            fs::create_dir_all(dir)?;
            disp.save_png(dir.join(format!("{name}.png")))?;
        }
        Ok(())
    };

    if want_all || scenario == "heating" {
        let mut disp = SimDisplay::new(800, 480, Rotation::Deg270);
        let mut ui = SimUiClient::new();
        ui.send_command(UiCommand::SetHeater {
            heater: "extruder".into(),
            target_c: 220.0,
        })?;
        ui.send_command(UiCommand::SetHeater {
            heater: "heater_bed".into(),
            target_c: 65.0,
        })?;
        for _ in 0..45 {
            ui.advance_time(1.0);
        }
        let canvas = render_status_snapshot_canvas("SCENARIO: HEATING", &ui.snap, "Workshop5G", 80);
        dirty.mark_full(800, 480);
        if let Some(r) = dirty.take() {
            disp.present_rect(&canvas, r)?;
        }
        maybe_write("heating", &disp)?;
        let ok = ui.snap.extruder_temp >= 219.0 && ui.snap.bed_temp >= 64.0;
        results.push(SimScenarioResult {
            name: "heating".to_string(),
            passed: ok,
            frame_hash: format!("{:016x}", disp.frame_hash()),
            details: format!(
                "nozzle={:.1}C bed={:.1}C",
                ui.snap.extruder_temp, ui.snap.bed_temp
            ),
        });
    }

    if want_all || scenario == "printing" {
        let mut disp = SimDisplay::new(800, 480, Rotation::Deg270);
        let mut touch = SimTouch::default_k2_sim();
        let mut det = GestureDetector::default();
        let mut ui = SimUiClient::new();

        touch.push_tap(120, 120);
        let mut evs = Vec::new();
        touch.poll_events(&mut evs)?;
        let tapped = evs.into_iter().filter_map(|e| det.on_event(e, 100)).any(|g| {
            matches!(g, TouchGesture::Tap { x: 120, y: 120 })
        });

        ui.send_command(UiCommand::PrintStart {
            filename: "3DBenchy_PLA_34m.gcode".into(),
        })?;
        ui.advance_time(1020.0);
        let canvas = render_status_snapshot_canvas("SCENARIO: PRINTING", &ui.snap, "Workshop5G", 80);
        disp.present_full(&canvas)?;
        // Also exercise partial dirty-rect redraw of progress strip
        disp.present_rect(&canvas, Rect::new(42, 134, 716, 16))?;
        maybe_write("printing", &disp)?;

        let ok = tapped
            && ui.snap.print_state == PrintState::Printing
            && ui.snap.print_progress >= 0.49
            && disp.present_count == 2;
        results.push(SimScenarioResult {
            name: "printing".to_string(),
            passed: ok,
            frame_hash: format!("{:016x}", disp.frame_hash()),
            details: format!(
                "progress={:.1}% layer={}/{} dirty_blits={}",
                ui.snap.print_progress * 100.0,
                ui.snap.current_layer,
                ui.snap.total_layers,
                disp.present_count
            ),
        });
    }

    if want_all || scenario == "estop" {
        let mut disp = SimDisplay::new(800, 480, Rotation::Deg270);
        let mut ui = SimUiClient::new();
        ui.send_command(UiCommand::PrintStart {
            filename: "3DBenchy_PLA_34m.gcode".into(),
        })?;
        ui.advance_time(120.0);
        ui.send_command(UiCommand::EmergencyStop)?;
        let canvas = render_status_snapshot_canvas("SCENARIO: ESTOP", &ui.snap, "Workshop5G", 80);
        disp.present_full(&canvas)?;
        maybe_write("estop", &disp)?;

        let ok = ui.snap.klippy_state == "shutdown"
            && ui.snap.print_state == PrintState::Error
            && ui.snap.extruder_target == 0.0;
        results.push(SimScenarioResult {
            name: "estop".to_string(),
            passed: ok,
            frame_hash: format!("{:016x}", disp.frame_hash()),
            details: format!("klippy={} print={}", ui.snap.klippy_state, ui.snap.print_state.as_str()),
        });
    }

    if want_all || scenario == "backlight" {
        let mut bl = SimBacklight::default();
        let mut pol = BacklightPolicy::new(0);
        let s1 = pol.tick(125_000, false, &mut bl)?;
        let s2 = pol.tick(305_000, false, &mut bl)?;
        let absorbed = pol.on_touch(306_000, &mut bl)?;
        let ok = s1 == BacklightState::Dimmed
            && s2 == BacklightState::Sleeping
            && absorbed
            && bl.power_on
            && bl.brightness_pct == 80;
        results.push(SimScenarioResult {
            name: "backlight".to_string(),
            passed: ok,
            frame_hash: "0000000000000000".to_string(),
            details: format!("history_steps={} final_pct={}", bl.history.len(), bl.brightness_pct),
        });
    }

    if want_all || scenario == "wifi" {
        let mut wifi = SimWifi::default();
        let bad = wifi.connect("Workshop5G", Some("wrong"));
        wifi.connect("Lab24G", Some("lab-secret"))?;
        let st = wifi.status()?;
        let ok = bad.is_err() && st.ssid == "Lab24G" && st.state == "COMPLETED";
        results.push(SimScenarioResult {
            name: "wifi".to_string(),
            passed: ok,
            frame_hash: "0000000000000000".to_string(),
            details: format!("ssid={} ip={}", st.ssid, st.ip_address),
        });
    }

    if want_all || scenario == "screens" {
        results.push(run_screens_journey(out_dir)?);
    }

    if results.is_empty() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            format!("unknown sim scenario '{scenario}'"),
        ));
    }

    Ok(results)
}

fn make_sample_thumb(accent: u32) -> Canvas {
    let mut c = Canvas::new_filled(96, 96, 0xff16_2032);
    c.fill_rounded_rect(Rect::new(14, 18, 68, 56), 10, accent);
    c.draw_circle_filled(48, 44, 18, 0xfff8_fafc);
    c.fill_rect(26, 62, 44, 10, 0xff0f_172a);
    c
}

fn run_screens_journey(out_dir: Option<&Path>) -> io::Result<SimScenarioResult> {
    let settings = ScreenSettings::default();
    let disp = SimDisplay::new(LOGICAL_W, LOGICAL_H, Rotation::Deg270);
    let touch = SimTouch::default_k2_sim();
    let bl = SimBacklight::new(settings.brightness_pct, K2_PWM5_FLOOR_PCT);
    let mut wifi = SimWifi::default();
    wifi.current = WifiStatus {
        state: "COMPLETED".to_string(),
        ssid: "Workshop5G".to_string(),
        bssid: "9a:41:b2:04:08:8d".to_string(),
        ip_address: "192.168.1.146".to_string(),
        freq_mhz: 5260,
        signal_dbm: Some(-56),
    };
    let mut ui_client = SimUiClient::new();
    ui_client.snap.ip_addresses = vec!["192.168.1.146".to_string()];

    let mut sess = RuntimeSession::new(
        disp,
        touch,
        bl,
        SyncWifiRunner::new(wifi),
        ui_client,
        settings,
        None,
        PathBuf::from("/nonexistent"),
        None,
    );
    sess.thumbs.insert_synthetic(
        ".thumbs/3DBenchy_PLA_34m-300x300.png",
        make_sample_thumb(0xff38_bdf8),
    );
    sess.thumbs.insert_synthetic(
        ".thumbs/CalibrationCube_PETG_18m-300x300.png",
        make_sample_thumb(0xfff5_9e0b),
    );

    let mut now = 100u64;
    let save_frame = |name: &str, s: &SimDisplay| -> io::Result<()> {
        if let Some(dir) = out_dir {
            fs::create_dir_all(dir)?;
            s.save_png(dir.join(format!("{name}.png")))?;
        }
        Ok(())
    };
    let tap = |s: &mut RuntimeSession<
        SimDisplay,
        SimTouch,
        SimBacklight,
        SyncWifiRunner<SimWifi>,
        SimUiClient,
    >,
               pred: &dyn Fn(&UiAction) -> bool,
               now_ref: &mut u64| {
        let rect = s
            .app
            .hit_map
            .find_rect(pred)
            .expect("target action not found in HitMap");
        let (x, y) = rect.center();
        s.input.push_tap(x, y);
        *now_ref += 40;
        s.step(*now_ref);
    };

    // 1. Home Ready (idle)
    sess.step(now);
    save_frame("ui_home_ready", &sess.display)?;

    // 2. Files + Print Confirmation (Clean summary, zero skip toggles) + Mismatch modal
    tap(&mut sess, &|a| matches!(a, UiAction::OpenScreen(Screen::Files)), &mut now);
    save_frame("ui_files", &sess.display)?;

    // Capture combined Material + Nozzle mismatch modal (PETG/0.4mm file vs PLA/0.6mm printer)
    sess.client.snap.nozzle_diameter = 0.6;
    sess.client.mark_snapshot_dirty();
    now += 60;
    sess.step(now);
    tap(&mut sess, &|a| matches!(a, UiAction::SelectFile(1)), &mut now);
    tap(&mut sess, &|a| matches!(a, UiAction::StartPreviewPrint(1)), &mut now);
    assert!(matches!(sess.app.modal, Some(Modal::PrintMismatch { .. })));
    save_frame("ui_mismatch_modal", &sess.display)?;
    tap(&mut sess, &|a| matches!(a, UiAction::CloseModal), &mut now);
    sess.client.snap.nozzle_diameter = 0.4;
    sess.client.mark_snapshot_dirty();
    now += 60;
    sess.step(now);

    tap(&mut sess, &|a| matches!(a, UiAction::OpenScreen(Screen::Files)), &mut now);
    tap(&mut sess, &|a| matches!(a, UiAction::SelectFile(0)), &mut now);
    save_frame("ui_print_preview", &sess.display)?;

    // 3. Start Print -> Preparing state (Bed Mesh / Calibration) -> Printing -> Paused -> Completed
    tap(&mut sess, &|a| matches!(a, UiAction::StartPreviewPrint(0)), &mut now);
    sess.client.snap.current_layer = 0;
    sess.client.snap.display_message = "Measuring & levelling Z (smart nozzle tap)".to_string();
    sess.client.mark_snapshot_dirty();
    now += 60;
    sess.step(now);
    save_frame("ui_home_preparing", &sess.display)?;

    sess.client.snap.display_message.clear();
    sess.client.advance_time(950.0);
    now += 250;
    sess.step(now);
    save_frame("ui_home_printing", &sess.display)?;

    tap(&mut sess, &|a| matches!(a, UiAction::SendCommand(UiCommand::PrintPause)), &mut now);
    save_frame("ui_home_paused", &sess.display)?;

    // 4. CFS Filament screen
    tap(&mut sess, &|a| matches!(a, UiAction::OpenScreen(Screen::Filament)), &mut now);
    save_frame("ui_filament_cfs", &sess.display)?;

    // 5. Settings + Hostname editor + Maintenance + Wifi + Keyboard modal
    tap(&mut sess, &|a| matches!(a, UiAction::OpenScreen(Screen::Settings)), &mut now);
    save_frame("ui_settings", &sess.display)?;

    tap(&mut sess, &|a| matches!(a, UiAction::OpenHostnameEditor), &mut now);
    save_frame("ui_hostname_keyboard", &sess.display)?;
    tap(&mut sess, &|a| matches!(a, UiAction::CloseModal), &mut now);

    tap(&mut sess, &|a| matches!(a, UiAction::OpenScreen(Screen::Maintenance)), &mut now);
    save_frame("ui_maintenance", &sess.display)?;

    tap(&mut sess, &|a| matches!(a, UiAction::OpenScreen(Screen::Settings)), &mut now);
    tap(&mut sess, &|a| matches!(a, UiAction::OpenScreen(Screen::Wifi)), &mut now);
    tap(&mut sess, &|a| matches!(a, UiAction::WifiScan), &mut now);
    tap(&mut sess, &|a| matches!(a, UiAction::WifiTapNetwork(0)), &mut now);
    for ch in ['l', 'a', 'b'] {
        let tgt = UiAction::KbKey(ch);
        tap(&mut sess, &|a| *a == tgt, &mut now);
    }
    save_frame("ui_wifi_keyboard", &sess.display)?;
    tap(&mut sess, &|a| matches!(a, UiAction::CloseModal), &mut now);

    // 6. E-Stop Confirm modal
    tap(&mut sess, &|a| matches!(a, UiAction::RequestEstop), &mut now);
    assert!(matches!(sess.app.modal, Some(Modal::Confirm { .. })));
    save_frame("ui_estop_modal", &sess.display)?;
    tap(&mut sess, &|a| matches!(a, UiAction::CloseModal), &mut now);

    // 7. Completed Home, PLR Home, Fault Home & Light Theme
    sess.client.snap.print_state = PrintState::Complete;
    sess.client.snap.bed_temp = 54.0;
    sess.client.snap.bed_target = 0.0;
    sess.client.snap.extruder_temp = 62.0;
    sess.client.snap.extruder_target = 0.0;
    sess.client.mark_snapshot_dirty();
    now += 100;
    sess.step(now);
    tap(&mut sess, &|a| matches!(a, UiAction::OpenScreen(Screen::Home)), &mut now);
    save_frame("ui_home_completed", &sess.display)?;

    sess.client.snap.print_state = PrintState::Standby;
    sess.client.snap.plr_available = true;
    sess.client.snap.plr_filename = "TallFunctionalBracket_PETG.gcode".to_string();
    sess.client.snap.plr_layer = 87;
    sess.client.mark_snapshot_dirty();
    now += 100;
    sess.step(now);
    save_frame("ui_home_plr", &sess.display)?;

    sess.client.snap.plr_available = false;
    sess.client.snap.klippy_state = "shutdown".to_string();
    sess.client.snap.klippy_state_message =
        "Heater extruder not heating at expected rate. Check thermistor wiring.".to_string();
    sess.client.mark_snapshot_dirty();
    now += 100;
    sess.step(now);
    save_frame("ui_home_fault", &sess.display)?;

    sess.client.snap.klippy_state = "ready".to_string();
    sess.client.snap.klippy_state_message = "Printer is ready".to_string();
    sess.client.snap.bed_temp = 24.0;
    sess.client.snap.extruder_temp = 24.5;
    sess.client.snap.homed_axes.clear();
    sess.client.mark_snapshot_dirty();
    now += 100;
    sess.step(now);
    tap(&mut sess, &|a| matches!(a, UiAction::OpenScreen(Screen::Settings)), &mut now);
    tap(&mut sess, &|a| matches!(a, UiAction::ToggleDarkMode), &mut now);
    tap(&mut sess, &|a| matches!(a, UiAction::OpenScreen(Screen::Home)), &mut now);
    save_frame("ui_light_theme", &sess.display)?;

    // 8. Rear-spool (cfs_fitted: false) Filament + error banner + no-filament preview
    let mut rear_ui = SimUiClient::new_rear_spool();
    rear_ui.snap.ip_addresses = vec!["192.168.1.146".to_string()];
    let mut rear_sess = RuntimeSession::new(
        SimDisplay::new(LOGICAL_W, LOGICAL_H, Rotation::Deg270),
        SimTouch::default_k2_sim(),
        SimBacklight::new(80, K2_PWM5_FLOOR_PCT),
        SyncWifiRunner::new(SimWifi::default()),
        rear_ui,
        ScreenSettings::default(),
        None,
        PathBuf::from("/nonexistent"),
        None,
    );
    rear_sess.thumbs.insert_synthetic(
        ".thumbs/3DBenchy_PLA_34m-300x300.png",
        make_sample_thumb(0xff38_bdf8),
    );
    let mut rnow = 100u64;
    rear_sess.step(rnow);
    tap(&mut rear_sess, &|a| matches!(a, UiAction::OpenScreen(Screen::Filament)), &mut rnow);
    save_frame("ui_filament_rear_spool", &rear_sess.display)?;

    tap(
        &mut rear_sess,
        &|a| matches!(a, UiAction::LoadFilament { slot: Some(s) } if s == "E"),
        &mut rnow,
    );
    save_frame("ui_filament_error_banner", &rear_sess.display)?;
    tap(&mut rear_sess, &|a| matches!(a, UiAction::DismissToast), &mut rnow);

    tap(&mut rear_sess, &|a| matches!(a, UiAction::OpenScreen(Screen::Files)), &mut rnow);
    tap(&mut rear_sess, &|a| matches!(a, UiAction::SelectFile(0)), &mut rnow);
    save_frame("ui_print_preview_nofil", &rear_sess.display)?;

    // 9. Built-in pure-Rust boot splash dark & light renders
    if let Some(dir) = out_dir {
        fs::create_dir_all(dir)?;
        let (dark_splash, _) =
            crate::splash::build_splash_canvas(LOGICAL_W, LOGICAL_H, Path::new("/nonexistent"), true);
        dark_splash.save_png(dir.join("ui_splash_dark.png"))?;
        let (light_splash, _) =
            crate::splash::build_splash_canvas(LOGICAL_W, LOGICAL_H, Path::new("/nonexistent"), false);
        light_splash.save_png(dir.join("ui_splash_light.png"))?;
    }

    Ok(SimScenarioResult {
        name: "screens".to_string(),
        passed: !sess.app.settings.dark_mode && sess.rendered_frames >= 10,
        frame_hash: format!("{:016x}", sess.display.frame_hash()),
        details: format!("rendered_frames={} screens=19", sess.rendered_frames),
    })
}

static MOCK_SRV_STOP: AtomicBool = AtomicBool::new(false);

extern "C" fn on_mock_sig(_sig: libc::c_int) {
    MOCK_SRV_STOP.store(true, Ordering::SeqCst);
}

pub fn serve_mock_ipc(socket_path: &Path) -> io::Result<()> {
    MOCK_SRV_STOP.store(false, Ordering::SeqCst);
    unsafe {
        libc::signal(libc::SIGINT, on_mock_sig as *const () as libc::sighandler_t);
        libc::signal(libc::SIGTERM, on_mock_sig as *const () as libc::sighandler_t);
    }
    let backend = std::sync::Arc::new(SimIpcBackend::new());
    let server = UiIpcServer::start(socket_path.to_path_buf(), backend)?;
    println!("k2screen sim mock server listening on {}", server.socket_path().display());
    while !MOCK_SRV_STOP.load(Ordering::SeqCst) {
        std::thread::sleep(Duration::from_millis(100));
    }
    server.stop();
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::net::UnixDatagram;

    #[test]
    fn draw_test_and_sim_scenarios_produce_valid_pngs_and_pass() {
        let tmp = std::env::temp_dir().join(format!(
            "k2screen-sim-test-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let card = render_test_card(800, 480);
        let card_path = tmp.join("testcard.png");
        card.save_png(&card_path).unwrap();
        let bytes = fs::read(&card_path).unwrap();
        assert_eq!(&bytes[..8], b"\x89PNG\r\n\x1a\n");

        let out_dir = tmp.join("frames");
        let results = run_sim_scenarios("all", Some(&out_dir)).unwrap();
        assert_eq!(results.len(), 6);
        for res in &results {
            assert!(res.passed, "scenario {} failed: {:?}", res.name, res);
        }
        assert!(out_dir.join("heating.png").is_file());
        assert!(out_dir.join("printing.png").is_file());
        assert!(out_dir.join("estop.png").is_file());
        for ui_shot in [
            "ui_home_ready.png",
            "ui_home_preparing.png",
            "ui_home_printing.png",
            "ui_home_paused.png",
            "ui_home_completed.png",
            "ui_home_plr.png",
            "ui_home_fault.png",
            "ui_files.png",
            "ui_print_preview.png",
            "ui_mismatch_modal.png",
            "ui_filament_cfs.png",
            "ui_filament_rear_spool.png",
            "ui_filament_error_banner.png",
            "ui_print_preview_nofil.png",
            "ui_settings.png",
            "ui_hostname_keyboard.png",
            "ui_maintenance.png",
            "ui_wifi_keyboard.png",
            "ui_estop_modal.png",
            "ui_light_theme.png",
            "ui_splash_dark.png",
            "ui_splash_light.png",
        ] {
            let p = out_dir.join(ui_shot);
            assert!(p.is_file(), "missing {ui_shot}");
            assert_eq!(&fs::read(&p).unwrap()[..8], b"\x89PNG\r\n\x1a\n");
        }

        assert!(run_sim_scenarios("nonexistent", None).is_err());
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn probe_works_against_mock_sysfs_wpa_and_ui_ipc_socket() {
        let tmp = std::env::temp_dir().join(format!(
            "k2screen-probe-test-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let bl_dir = tmp.join("backlight");
        let wpa_cli_dir = tmp.join("wpa_client");
        fs::create_dir_all(&bl_dir).unwrap();
        fs::create_dir_all(&wpa_cli_dir).unwrap();
        fs::write(bl_dir.join("max_brightness"), "255\n").unwrap();
        fs::write(bl_dir.join("brightness"), "204\n").unwrap();
        fs::write(bl_dir.join("bl_power"), "0\n").unwrap();

        let wpa_sock = tmp.join("wlan0");
        let srv_wpa = UnixDatagram::bind(&wpa_sock).unwrap();
        let wpa_thread = std::thread::spawn(move || {
            let mut buf = [0u8; 512];
            if let Ok((n, peer)) = srv_wpa.recv_from(&mut buf) {
                if std::str::from_utf8(&buf[..n]).unwrap_or("") == "STATUS" {
                    let _ = srv_wpa.send_to(
                        b"wpa_state=COMPLETED\nssid=SimNet\nip_address=192.168.1.99\nfreq=5180\n",
                        peer.as_pathname().unwrap(),
                    );
                }
            }
            if let Ok((n, peer)) = srv_wpa.recv_from(&mut buf) {
                if std::str::from_utf8(&buf[..n]).unwrap_or("") == "SIGNAL_POLL" {
                    let _ = srv_wpa.send_to(b"RSSI=-45\n", peer.as_pathname().unwrap());
                }
            }
        });

        let ui_sock = tmp.join("ui.sock");
        let ui_srv = UiIpcServer::start(ui_sock.clone(), std::sync::Arc::new(SimIpcBackend::new())).unwrap();

        let report = run_probe(&ProbeConfig {
            fb_path: tmp.join("missing_fb0"),
            touch_path: tmp.join("missing_event0"),
            backlight_dir: bl_dir,
            wpa_ctrl_sock: wpa_sock,
            wpa_client_dir: wpa_cli_dir,
            ui_ipc_sock: ui_sock,
        });

        assert!(!report.fb.ok);
        assert!(!report.touch.ok);
        assert!(report.backlight.ok);
        assert_eq!(report.backlight.value.unwrap().brightness_pct, 80);
        assert!(report.wifi.ok);
        assert_eq!(report.wifi.value.as_ref().unwrap().ssid, "SimNet");
        assert!(report.ui_ipc.ok);
        assert_eq!(report.ui_ipc.value.as_ref().unwrap().files_count, 2);

        ui_srv.stop();
        wpa_thread.join().unwrap();
        let _ = fs::remove_dir_all(&tmp);
    }
}
