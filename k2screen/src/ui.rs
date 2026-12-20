//! Pure, deterministic multi-screen `800×480` touchscreen UI state machine (`UiApp`).
//!
//! Zero direct I/O: emits [`UiEffect`] values consumed by [`crate::runtime::RuntimeSession`]
//! so every screen, gesture, modal, keypad, keyboard, and confirmation flow can be
//! verified deterministically in headless tests and simulators.

use k2raker::ui_ipc::{
    canonical_material_family, materials_compatible, parse_slicer_material_list, CfsSlotInfo,
    PrintState, UiCommand, UiFileEntry, UiReply, UiSnapshot,
};

use crate::fb::{Canvas, FontSize, Rect, TextAlign};
use crate::settings::{spool_material_spec, ScreenSettings, SPOOL_MATERIALS};
use crate::theme::{
    draw_badge, draw_button, draw_card, draw_nav_icon, draw_signal_bars, draw_temp_gauge,
    draw_toggle, format_duration, HitMap, NavIcon, Theme,
};
use crate::thumbs::ThumbCache;
use crate::touch::{SwipeDir, TouchGesture};
use crate::wifi::{WifiNetwork, WifiStatus};

pub const LOGICAL_W: u32 = 800;
pub const LOGICAL_H: u32 = 480;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Screen {
    Home,
    Temps,
    Control,
    Files,
    PrintPreview(usize),
    Tune,
    Hardware,
    Settings,
    Wifi,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FileSort {
    Recent,
    Name,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NumPadTarget {
    NozzleTemp,
    BedTemp,
    ChamberTemp,
}

#[derive(Debug, Clone, PartialEq)]
pub enum UiAction {
    OpenScreen(Screen),
    ToggleLed,
    RequestEstop,
    TriggerEstopNow,
    SendCommand(UiCommand),
    NudgeHeater {
        heater: &'static str,
        delta: f32,
    },
    SetStepMm(f32),
    SetExtrudeMm(f32),
    LoadFilament {
        slot: Option<String>,
    },
    UnloadFilament,
    SetSpoolMaterial(&'static str),
    CycleSpoolMaterial,
    JogAxis {
        axis: char,
        sign: f32,
    },
    ExtrudeMove {
        sign: f32,
    },
    PresetTemps {
        nozzle: f32,
        bed: f32,
        chamber: f32,
    },
    SetFanPct {
        fan: &'static str,
        pct: u8,
    },
    SetLedPct(u8),
    RefreshFiles,
    ToggleFileSort,
    FilesPage(i32),
    SelectFile(usize),
    TogglePreviewFlag(usize),
    StartPreviewPrint(usize),
    RequestDeleteFile(usize),
    ToggleSilentMode,
    SetBrightness(u8),
    SetDimSec(u32),
    SetSleepSec(u32),
    ToggleSleepWhilePrinting,
    ToggleDarkMode,
    ToggleEstopConfirm,
    SleepNow,
    RequestConfirm(PendingConfirm),
    WifiRefresh,
    WifiScan,
    WifiDisconnect,
    WifiTapNetwork(usize),
    OpenNumPad(NumPadTarget),
    NumPadKey(char),
    NumPadApply,
    KbKey(char),
    KbBackspace,
    KbClear,
    KbShift,
    KbToggleSymbols,
    KbToggleShow,
    KbSubmit,
    CloseModal,
    ConfirmYes,
    ConfirmMaterialMismatch { idx: usize, switch_slot: bool },
    DismissToast,
    NoOp,
}

#[derive(Debug, Clone, PartialEq)]
pub enum PendingConfirm {
    EmergencyStop,
    PrintCancel,
    DeleteFile(String),
    HostPower(&'static str),
    FirmwareRestart,
    KlipperRestart,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Modal {
    Confirm {
        title: String,
        body: String,
        danger: bool,
        confirm: PendingConfirm,
    },
    NumPad {
        title: String,
        target: NumPadTarget,
        buffer: String,
        min_val: f32,
        max_val: f32,
    },
    Keyboard {
        title: String,
        ssid: String,
        buffer: String,
        shift: bool,
        symbols: bool,
        show_secret: bool,
    },
    MaterialMismatch {
        idx: usize,
        filename: String,
        slot: String,
        file_material: String,
        slot_material: String,
        extr_temp: f32,
        bed_temp: f32,
    },
}

#[derive(Debug, Clone, PartialEq)]
pub struct ScreenMaterialMismatch {
    pub slot: String,
    pub file_material: String,
    pub slot_material: String,
    pub extr_temp: f32,
    pub bed_temp: f32,
}

#[derive(Debug, Clone, PartialEq)]
pub enum UiEffect {
    SendCommand(UiCommand),
    SetBacklightPct(u8),
    SleepNow,
    SaveSettings(ScreenSettings),
    WifiRefresh,
    WifiScan,
    WifiConnect { ssid: String, psk: Option<String> },
    WifiDisconnect,
}

#[derive(Debug, Clone)]
pub struct Toast {
    pub message: String,
    pub is_error: bool,
    pub expires_ms: u64,
}

#[derive(Debug, Clone, Default)]
pub struct PreviewFlags {
    pub disable_bed_mesh: bool,
    pub disable_qgl: bool,
    pub disable_z_tilt: bool,
    pub disable_nozzle_clean: bool,
    pub disable_purge_line: bool,
    pub disable_timelapse: bool,
}

impl PreviewFlags {
    fn any_set(&self) -> bool {
        self.disable_bed_mesh
            || self.disable_qgl
            || self.disable_z_tilt
            || self.disable_nozzle_clean
            || self.disable_purge_line
            || self.disable_timelapse
    }
}

pub struct UiApp {
    pub screen: Screen,
    pub settings: ScreenSettings,
    pub snap: UiSnapshot,
    pub connected: bool,
    pub files: Vec<UiFileEntry>,
    pub file_sort: FileSort,
    pub file_page: usize,
    pub preview_flags: PreviewFlags,
    pub jog_step_mm: f32,
    pub extrude_mm: f32,
    pub silent_mode: bool,
    pub wifi_status: WifiStatus,
    pub wifi_networks: Vec<WifiNetwork>,
    pub wifi_scanning: bool,
    pub modal: Option<Modal>,
    pub toast: Option<Toast>,
    pub hit_map: HitMap<UiAction>,
    pub dirty: bool,
    rendered_snap: Option<UiSnapshot>,
}

impl UiApp {
    pub fn new(settings: ScreenSettings) -> Self {
        Self {
            screen: Screen::Home,
            settings: settings.clamped(),
            snap: UiSnapshot::default(),
            connected: false,
            files: Vec::new(),
            file_sort: FileSort::Recent,
            file_page: 0,
            preview_flags: PreviewFlags::default(),
            jog_step_mm: 10.0,
            extrude_mm: 25.0,
            silent_mode: false,
            wifi_status: WifiStatus::default(),
            wifi_networks: Vec::new(),
            wifi_scanning: false,
            modal: None,
            toast: None,
            hit_map: HitMap::default(),
            dirty: true,
            rendered_snap: None,
        }
    }

    pub fn theme(&self) -> Theme {
        Theme::for_dark(self.settings.dark_mode)
    }

    pub fn set_connected(&mut self, connected: bool) {
        if self.connected != connected {
            self.connected = connected;
            self.dirty = true;
        }
    }

    pub fn on_snapshot(&mut self, snap: UiSnapshot) {
        let was_connected = self.connected;
        self.connected = true;
        if snap.display_message.contains("Silent mode ON") {
            self.silent_mode = true;
        } else if snap.display_message.contains("Silent mode OFF") {
            self.silent_mode = false;
        }
        // Keep local rear-spool selector in sync with Klipper's authoritative Slot E material
        // whenever hark_cfs_slots reports a loaded external spool.
        if !snap.cfs_connected {
            if let Some(slot_e) = snap
                .cfs_slots
                .iter()
                .find(|s| s.name.eq_ignore_ascii_case("E"))
            {
                if slot_e.loaded && !slot_e.material.trim().is_empty() {
                    let fam = canonical_material_family(&slot_e.material);
                    if SPOOL_MATERIALS.iter().any(|(m, _, _)| *m == fam)
                        && !self.settings.spool_material.eq_ignore_ascii_case(&fam)
                    {
                        self.settings.spool_material = fam;
                    }
                }
            }
        }
        let changed = match self.rendered_snap.as_ref() {
            Some(prev) => !snapshot_visibly_equal(prev, &snap, self.screen),
            None => true,
        };
        if !was_connected || changed {
            self.dirty = true;
        }
        self.snap = snap;
    }

    pub fn on_files(&mut self, mut files: Vec<UiFileEntry>) {
        let prev_selected_path = match self.screen {
            Screen::PrintPreview(idx) => self.files.get(idx).map(|f| f.path.clone()),
            _ => None,
        };
        match self.file_sort {
            FileSort::Recent => files.sort_by(|a, b| {
                b.modified_ts
                    .partial_cmp(&a.modified_ts)
                    .unwrap_or(std::cmp::Ordering::Equal)
            }),
            FileSort::Name => files.sort_by(|a, b| a.path.to_lowercase().cmp(&b.path.to_lowercase())),
        }
        self.files = files;
        if let Some(prev_path) = prev_selected_path {
            if let Some(new_idx) = self.files.iter().position(|f| f.path == prev_path) {
                self.screen = Screen::PrintPreview(new_idx);
            } else {
                self.screen = Screen::Files;
            }
        }
        let max_page = self.files.len().saturating_sub(1) / 6;
        if self.file_page > max_page {
            self.file_page = max_page;
        }
        self.dirty = true;
    }

    pub fn on_reply(&mut self, reply: UiReply, now_ms: u64) {
        match reply {
            UiReply::Files(list) => self.on_files(list),
            UiReply::Snapshot(s) => self.on_snapshot(s),
            UiReply::Ok { message } => {
                let quiet = message.is_empty()
                    || matches!(
                        message.as_str(),
                        "ok"
                            | "printing"
                            | "paused"
                            | "resumed"
                            | "cancelled"
                            | "restarted"
                            | "unsubscribed"
                    )
                    || message.starts_with("subscribed")
                    || message.starts_with("extruder=")
                    || message.starts_with("heater_bed=")
                    || message.starts_with("chamber_heater=");
                if !quiet {
                    self.show_toast(message, false, now_ms);
                }
            }
            UiReply::Err { message, .. } => {
                self.show_toast(message, true, now_ms);
            }
        }
    }

    pub fn on_wifi_status(&mut self, st: WifiStatus) {
        if self.wifi_status != st {
            self.wifi_status = st;
            self.dirty = true;
        }
    }

    pub fn on_wifi_scan(&mut self, mut nets: Vec<WifiNetwork>, now_ms: u64) {
        nets.sort_by(|a, b| b.rssi_dbm.cmp(&a.rssi_dbm));
        self.wifi_networks = nets;
        self.wifi_scanning = false;
        self.show_toast(
            format!("Found {} Wi-Fi networks", self.wifi_networks.len()),
            false,
            now_ms,
        );
    }

    pub fn show_toast(&mut self, message: impl Into<String>, is_error: bool, now_ms: u64) {
        let ttl_ms = if is_error { 8500 } else { 3200 };
        self.toast = Some(Toast {
            message: message.into(),
            is_error,
            expires_ms: now_ms.saturating_add(ttl_ms),
        });
        self.dirty = true;
    }

    #[inline]
    fn is_rear_spool_unload(&self) -> bool {
        !self.snap.cfs_connected
            || self.snap.active_slot.eq_ignore_ascii_case("E")
            || (self.snap.active_slot.is_empty() && self.snap.filament_detected)
    }

    /// Return `(display_material, default_load_temp_c, swatch_rgb)` for the rear external spool,
    /// preferring Klipper's authoritative `hark_cfs_slots.slots["E"]` over local settings.
    fn rear_spool_display(&self) -> (String, u16, u32) {
        if let Some(slot_e) = self
            .snap
            .cfs_slots
            .iter()
            .find(|s| s.name.eq_ignore_ascii_case("E"))
        {
            if slot_e.loaded && !slot_e.material.trim().is_empty() {
                let raw = slot_e.material.trim();
                let fam = canonical_material_family(raw);
                let (_, temp, fallback_col) = spool_material_spec(&fam);
                let col = if slot_e.color_rgb != 0 {
                    0xff00_0000 | slot_e.color_rgb
                } else {
                    fallback_col
                };
                return (raw.to_string(), temp, col);
            }
        }
        let (canon, temp, col) = spool_material_spec(&self.settings.spool_material);
        (canon.to_string(), temp, col)
    }

    /// Return `(slot_name, loaded_material)` for the slot that will print a single-tool file.
    fn target_print_slot_material(&self) -> Option<(String, String)> {
        if !self.snap.cfs_connected {
            let slot_e = self
                .snap
                .cfs_slots
                .iter()
                .find(|s| s.name.eq_ignore_ascii_case("E"))?;
            if slot_e.loaded && !slot_e.material.trim().is_empty() {
                return Some(("E".to_string(), slot_e.material.trim().to_string()));
            }
            return None;
        }
        let wanted = if !self.snap.active_slot.is_empty() {
            self.snap.active_slot.as_str()
        } else {
            "A"
        };
        let slot = self
            .snap
            .cfs_slots
            .iter()
            .find(|s| s.name.eq_ignore_ascii_case(wanted))?;
        if slot.loaded && !slot.material.trim().is_empty() {
            Some((slot.name.clone(), slot.material.trim().to_string()))
        } else {
            None
        }
    }

    /// Detect whether `f`'s sliced material conflicts with the currently loaded slot material.
    pub fn check_file_material_mismatch(&self, f: &UiFileEntry) -> Option<ScreenMaterialMismatch> {
        let (slot_name, slot_mat) = self.target_print_slot_material()?;
        let file_mat_raw = parse_slicer_material_list(&f.filament_type)
            .into_iter()
            .next()
            .unwrap_or_default();
        if !file_mat_raw.is_empty() {
            if !materials_compatible(&file_mat_raw, &slot_mat) {
                return Some(ScreenMaterialMismatch {
                    slot: slot_name,
                    file_material: canonical_material_family(&file_mat_raw),
                    slot_material: slot_mat,
                    extr_temp: f.first_layer_extruder_temp,
                    bed_temp: f.first_layer_bed_temp,
                });
            }
            return None;
        }
        None
    }

    fn emit_start_preview_print(&mut self, idx: usize, effects: &mut Vec<UiEffect>) {
        if let Some(f) = self.files.get(idx) {
            let cmd = if self.preview_flags.any_set() {
                UiCommand::PrintEdited {
                    filename: f.path.clone(),
                    disable_bed_mesh: self.preview_flags.disable_bed_mesh,
                    disable_qgl: self.preview_flags.disable_qgl,
                    disable_z_tilt: self.preview_flags.disable_z_tilt,
                    disable_bed_leveling: self.preview_flags.disable_bed_mesh,
                    disable_nozzle_clean: self.preview_flags.disable_nozzle_clean,
                    disable_purge_line: self.preview_flags.disable_purge_line,
                    disable_timelapse: self.preview_flags.disable_timelapse,
                }
            } else {
                UiCommand::PrintStart {
                    filename: f.path.clone(),
                }
            };
            effects.push(UiEffect::SendCommand(cmd));
            self.screen = Screen::Home;
        }
    }

    pub fn tick(&mut self, now_ms: u64) {
        if let Some(ref t) = self.toast {
            if now_ms >= t.expires_ms {
                self.toast = None;
                self.dirty = true;
            }
        }
    }

    pub fn handle_gesture(&mut self, gesture: TouchGesture, now_ms: u64) -> Vec<UiEffect> {
        match gesture {
            TouchGesture::Tap { x, y } | TouchGesture::LongPress { x, y } => {
                if let Some(action) = self.hit_map.hit_test(x, y).cloned() {
                    self.apply_action(action, now_ms)
                } else {
                    Vec::new()
                }
            }
            TouchGesture::Swipe { dir, .. } => {
                if self.modal.is_some() {
                    return Vec::new();
                }
                if self.screen == Screen::Files {
                    match dir {
                        SwipeDir::Up | SwipeDir::Left => {
                            self.apply_action(UiAction::FilesPage(1), now_ms)
                        }
                        SwipeDir::Down | SwipeDir::Right => {
                            self.apply_action(UiAction::FilesPage(-1), now_ms)
                        }
                    }
                } else {
                    Vec::new()
                }
            }
            _ => Vec::new(),
        }
    }

    pub fn apply_action(&mut self, action: UiAction, now_ms: u64) -> Vec<UiEffect> {
        let mut effects = Vec::new();
        self.dirty = true;

        match action {
            UiAction::OpenScreen(next) => {
                self.modal = None;
                self.screen = next;
                match next {
                    Screen::Files => {
                        effects.push(UiEffect::SendCommand(UiCommand::ListFiles {
                            root: "gcodes".to_string(),
                        }));
                    }
                    Screen::Wifi => {
                        effects.push(UiEffect::WifiRefresh);
                    }
                    _ => {}
                }
            }
            UiAction::ToggleLed => {
                let target = if self.snap.chamber_led > 0.05 { 0.0 } else { 1.0 };
                effects.push(UiEffect::SendCommand(UiCommand::SetLed {
                    name: "chamber_led".to_string(),
                    value: target,
                }));
            }
            UiAction::RequestEstop => {
                if self.settings.estop_confirm {
                    self.modal = Some(Modal::Confirm {
                        title: "Emergency Stop (M112)?".to_string(),
                        body: "Immediately halts steppers and heaters.".to_string(),
                        danger: true,
                        confirm: PendingConfirm::EmergencyStop,
                    });
                } else {
                    effects.push(UiEffect::SendCommand(UiCommand::EmergencyStop));
                }
            }
            UiAction::TriggerEstopNow => {
                self.modal = None;
                effects.push(UiEffect::SendCommand(UiCommand::EmergencyStop));
            }
            UiAction::SendCommand(cmd) => {
                effects.push(UiEffect::SendCommand(cmd));
            }
            UiAction::NudgeHeater { heater, delta } => {
                let cur = match heater {
                    "extruder" => self.snap.extruder_target,
                    "heater_bed" => self.snap.bed_target,
                    _ => self.snap.chamber_target,
                };
                let max_t = match heater {
                    "extruder" => 350.0,
                    "heater_bed" => 120.0,
                    _ => 70.0,
                };
                let next = (cur + delta).clamp(0.0, max_t);
                effects.push(UiEffect::SendCommand(UiCommand::SetHeater {
                    heater: heater.to_string(),
                    target_c: next,
                }));
            }
            UiAction::PresetTemps {
                nozzle,
                bed,
                chamber,
            } => {
                effects.push(UiEffect::SendCommand(UiCommand::SetHeater {
                    heater: "extruder".to_string(),
                    target_c: nozzle,
                }));
                effects.push(UiEffect::SendCommand(UiCommand::SetHeater {
                    heater: "heater_bed".to_string(),
                    target_c: bed,
                }));
                if self.snap.has_chamber_heater {
                    effects.push(UiEffect::SendCommand(UiCommand::SetHeater {
                        heater: "chamber_heater".to_string(),
                        target_c: chamber,
                    }));
                }
            }
            UiAction::SetFanPct { fan, pct } => {
                effects.push(UiEffect::SendCommand(UiCommand::SetFan {
                    fan: fan.to_string(),
                    speed: f32::from(pct.min(100)) / 100.0,
                }));
            }
            UiAction::SetLedPct(pct) => {
                effects.push(UiEffect::SendCommand(UiCommand::SetLed {
                    name: "chamber_led".to_string(),
                    value: f32::from(pct.min(100)) / 100.0,
                }));
            }
            UiAction::SetStepMm(mm) => self.jog_step_mm = mm,
            UiAction::SetExtrudeMm(mm) => self.extrude_mm = mm,
            UiAction::SetSpoolMaterial(mat) => {
                let (canon, temp, _) = spool_material_spec(mat);
                self.settings.spool_material = canon.to_string();
                effects.push(UiEffect::SaveSettings(self.settings.clone()));
                effects.push(UiEffect::SendCommand(UiCommand::RunGcode {
                    script: format!(
                        "CFS_SLOT_SET SLOT=E NAME=\"Generic {canon}\" TYPE={canon} PA=0"
                    ),
                }));
                self.show_toast(format!("Rear spool: {canon} ({temp}°C)"), false, now_ms);
            }
            UiAction::CycleSpoolMaterial => {
                let (cur_raw, _, _) = self.rear_spool_display();
                let cur = spool_material_spec(&canonical_material_family(&cur_raw)).0;
                let idx = SPOOL_MATERIALS
                    .iter()
                    .position(|(m, _, _)| *m == cur)
                    .unwrap_or(0);
                let (next_mat, next_temp, _) =
                    SPOOL_MATERIALS[(idx + 1) % SPOOL_MATERIALS.len()];
                self.settings.spool_material = next_mat.to_string();
                effects.push(UiEffect::SaveSettings(self.settings.clone()));
                effects.push(UiEffect::SendCommand(UiCommand::RunGcode {
                    script: format!(
                        "CFS_SLOT_SET SLOT=E NAME=\"Generic {next_mat}\" TYPE={next_mat} PA=0"
                    ),
                }));
                self.show_toast(
                    format!("Rear spool: {next_mat} ({next_temp}°C)"),
                    false,
                    now_ms,
                );
            }
            UiAction::LoadFilament { slot } => {
                let (mat, mat_temp, _) = spool_material_spec(&self.settings.spool_material);
                if self.snap.print_state == PrintState::Printing {
                    self.show_toast(
                        "Pause the active print before loading filament",
                        true,
                        now_ms,
                    );
                } else if let Some(s) = slot {
                    let s_up = s.to_ascii_uppercase();
                    if s_up == "E" {
                        effects.push(UiEffect::SendCommand(UiCommand::RunGcode {
                            script: format!("LOAD_FILAMENT SLOT=E TEMP={mat_temp} MATERIAL={mat}"),
                        }));
                        self.show_toast(
                            format!("Loading rear spool ({mat} {mat_temp}°C)..."),
                            false,
                            now_ms,
                        );
                    } else if !self.snap.cfs_connected {
                        self.show_toast(
                            "No CFS connected — use Slot E (Rear Spool) to load filament",
                            true,
                            now_ms,
                        );
                    } else {
                        effects.push(UiEffect::SendCommand(UiCommand::RunGcode {
                            script: format!("CFS_LOAD_SLOT SLOT={s_up}"),
                        }));
                        self.show_toast(format!("Loading CFS Slot {s_up}..."), false, now_ms);
                    }
                } else if !self.snap.cfs_connected
                    || self.snap.active_slot.eq_ignore_ascii_case("E")
                {
                    effects.push(UiEffect::SendCommand(UiCommand::RunGcode {
                        script: format!("LOAD_FILAMENT SLOT=E TEMP={mat_temp} MATERIAL={mat}"),
                    }));
                    self.show_toast(
                        format!("Loading rear spool ({mat} {mat_temp}°C)..."),
                        false,
                        now_ms,
                    );
                } else {
                    let act_up = self.snap.active_slot.to_ascii_uppercase();
                    if matches!(act_up.as_str(), "A" | "B" | "C" | "D") {
                        effects.push(UiEffect::SendCommand(UiCommand::RunGcode {
                            script: format!("CFS_LOAD_SLOT SLOT={act_up}"),
                        }));
                        self.show_toast(format!("Loading CFS Slot {act_up}..."), false, now_ms);
                    } else {
                        self.screen = Screen::Hardware;
                        self.show_toast(
                            "Select CFS slot A-D or Slot E to load",
                            false,
                            now_ms,
                        );
                    }
                }
            }
            UiAction::UnloadFilament => {
                if self.snap.print_state == PrintState::Printing {
                    self.show_toast(
                        "Pause the active print before unloading filament",
                        true,
                        now_ms,
                    );
                } else if self.is_rear_spool_unload() {
                    let (mat, mat_temp, _) = spool_material_spec(&self.settings.spool_material);
                    effects.push(UiEffect::SendCommand(UiCommand::RunGcode {
                        script: format!("UNLOAD_FILAMENT SLOT=E TEMP={mat_temp}"),
                    }));
                    self.show_toast(
                        format!("Unloading rear spool ({mat} {mat_temp}°C)..."),
                        false,
                        now_ms,
                    );
                } else {
                    effects.push(UiEffect::SendCommand(UiCommand::RunGcode {
                        script: "CFS_UNLOAD_ACTIVE".to_string(),
                    }));
                    self.show_toast("Unloading CFS...", false, now_ms);
                }
            }
            UiAction::JogAxis { axis, sign } => {
                let d = self.jog_step_mm * sign;
                let feed = if axis == 'Z' { 900 } else { 4800 };
                effects.push(UiEffect::SendCommand(UiCommand::RunGcode {
                    script: format!("G91\nG1 {axis}{d:.2} F{feed}\nG90"),
                }));
            }
            UiAction::ExtrudeMove { sign } => {
                if self.snap.extruder_temp < 170.0 {
                    self.show_toast(
                        format!("Cold extrusion lock ({:.0}C < 170C)", self.snap.extruder_temp),
                        true,
                        now_ms,
                    );
                } else {
                    let e = self.extrude_mm * sign;
                    effects.push(UiEffect::SendCommand(UiCommand::RunGcode {
                        script: format!("M83\nG1 E{e:.1} F300"),
                    }));
                }
            }
            UiAction::RefreshFiles => {
                effects.push(UiEffect::SendCommand(UiCommand::ListFiles {
                    root: "gcodes".to_string(),
                }));
            }
            UiAction::ToggleFileSort => {
                self.file_sort = match self.file_sort {
                    FileSort::Recent => FileSort::Name,
                    FileSort::Name => FileSort::Recent,
                };
                let existing = self.files.clone();
                self.on_files(existing);
            }
            UiAction::FilesPage(delta) => {
                let pages = (self.files.len().saturating_sub(1) / 6) + 1;
                let next = (self.file_page as i32 + delta).clamp(0, pages as i32 - 1) as usize;
                self.file_page = next;
            }
            UiAction::SelectFile(idx) => {
                if idx < self.files.len() {
                    self.preview_flags = PreviewFlags::default();
                    self.screen = Screen::PrintPreview(idx);
                }
            }
            UiAction::TogglePreviewFlag(flag_idx) => match flag_idx {
                0 => self.preview_flags.disable_bed_mesh = !self.preview_flags.disable_bed_mesh,
                1 => self.preview_flags.disable_qgl = !self.preview_flags.disable_qgl,
                2 => self.preview_flags.disable_z_tilt = !self.preview_flags.disable_z_tilt,
                3 => {
                    self.preview_flags.disable_nozzle_clean = !self.preview_flags.disable_nozzle_clean
                }
                4 => self.preview_flags.disable_purge_line = !self.preview_flags.disable_purge_line,
                5 => self.preview_flags.disable_timelapse = !self.preview_flags.disable_timelapse,
                _ => {}
            },
            UiAction::StartPreviewPrint(idx) => {
                if matches!(
                    self.snap.print_state,
                    PrintState::Printing | PrintState::Paused
                ) {
                    self.show_toast(
                        "A print is already active — cancel it before starting another",
                        true,
                        now_ms,
                    );
                } else if let Some(f) = self.files.get(idx).cloned() {
                    if let Some(mm) = self.check_file_material_mismatch(&f) {
                        self.modal = Some(Modal::MaterialMismatch {
                            idx,
                            filename: f.path,
                            slot: mm.slot,
                            file_material: mm.file_material,
                            slot_material: mm.slot_material,
                            extr_temp: mm.extr_temp,
                            bed_temp: mm.bed_temp,
                        });
                    } else {
                        self.emit_start_preview_print(idx, &mut effects);
                    }
                }
            }
            UiAction::ConfirmMaterialMismatch { idx, switch_slot } => {
                let pending = self.modal.take();
                if switch_slot {
                    if let Some(Modal::MaterialMismatch {
                        slot,
                        file_material,
                        ..
                    }) = pending
                    {
                        if !file_material.is_empty() {
                            if slot.eq_ignore_ascii_case("E") {
                                let fam = canonical_material_family(&file_material);
                                if SPOOL_MATERIALS.iter().any(|(m, _, _)| *m == fam) {
                                    self.settings.spool_material = fam;
                                    effects.push(UiEffect::SaveSettings(self.settings.clone()));
                                }
                            }
                            effects.push(UiEffect::SendCommand(UiCommand::RunGcode {
                                script: format!(
                                    "CFS_SLOT_SET SLOT={slot} NAME=\"Generic {file_material}\" TYPE={file_material} PA=0"
                                ),
                            }));
                        }
                    }
                }
                self.emit_start_preview_print(idx, &mut effects);
            }
            UiAction::RequestDeleteFile(idx) => {
                if let Some(f) = self.files.get(idx) {
                    self.modal = Some(Modal::Confirm {
                        title: "Delete G-Code File?".to_string(),
                        body: f.path.clone(),
                        danger: true,
                        confirm: PendingConfirm::DeleteFile(format!("gcodes/{}", f.path)),
                    });
                }
            }
            UiAction::ToggleSilentMode => {
                self.silent_mode = !self.silent_mode;
                effects.push(UiEffect::SendCommand(UiCommand::RunGcode {
                    script: format!("SILENT_MODE ENABLE={}", u8::from(self.silent_mode)),
                }));
            }
            UiAction::SetBrightness(pct) => {
                self.settings.brightness_pct = pct.clamp(20, 100);
                effects.push(UiEffect::SetBacklightPct(self.settings.brightness_pct));
                effects.push(UiEffect::SaveSettings(self.settings.clone()));
            }
            UiAction::SetDimSec(sec) => {
                self.settings.dim_sec = sec;
                effects.push(UiEffect::SaveSettings(self.settings.clone()));
            }
            UiAction::SetSleepSec(sec) => {
                self.settings.sleep_sec = sec;
                effects.push(UiEffect::SaveSettings(self.settings.clone()));
            }
            UiAction::ToggleSleepWhilePrinting => {
                self.settings.sleep_while_printing = !self.settings.sleep_while_printing;
                effects.push(UiEffect::SaveSettings(self.settings.clone()));
            }
            UiAction::ToggleDarkMode => {
                self.settings.dark_mode = !self.settings.dark_mode;
                effects.push(UiEffect::SaveSettings(self.settings.clone()));
            }
            UiAction::ToggleEstopConfirm => {
                self.settings.estop_confirm = !self.settings.estop_confirm;
                effects.push(UiEffect::SaveSettings(self.settings.clone()));
            }
            UiAction::SleepNow => {
                effects.push(UiEffect::SleepNow);
            }
            UiAction::RequestConfirm(confirm) => {
                let (title, body, danger) = match &confirm {
                    PendingConfirm::EmergencyStop => (
                        "Emergency Stop?".to_string(),
                        "Immediately halts steppers & heaters.".to_string(),
                        true,
                    ),
                    PendingConfirm::PrintCancel => (
                        "Cancel Active Print?".to_string(),
                        self.snap.print_filename.clone(),
                        true,
                    ),
                    PendingConfirm::DeleteFile(p) => {
                        ("Delete File?".to_string(), p.clone(), true)
                    }
                    PendingConfirm::HostPower(act) => (
                        format!("Confirm Host {act}?"),
                        "Shuts down K2OS cleanly.".to_string(),
                        true,
                    ),
                    PendingConfirm::FirmwareRestart => (
                        "Firmware Restart?".to_string(),
                        "Resets MCU and reloads Klipper.".to_string(),
                        false,
                    ),
                    PendingConfirm::KlipperRestart => (
                        "Klipper Restart?".to_string(),
                        "Restarts host Klipper engine.".to_string(),
                        false,
                    ),
                };
                self.modal = Some(Modal::Confirm {
                    title,
                    body,
                    danger,
                    confirm,
                });
            }
            UiAction::ConfirmYes => {
                let Some(Modal::Confirm { confirm, .. }) = self.modal.take() else {
                    return effects;
                };
                match confirm {
                    PendingConfirm::EmergencyStop => {
                        effects.push(UiEffect::SendCommand(UiCommand::EmergencyStop));
                    }
                    PendingConfirm::PrintCancel => {
                        effects.push(UiEffect::SendCommand(UiCommand::PrintCancel));
                    }
                    PendingConfirm::DeleteFile(path) => {
                        effects.push(UiEffect::SendCommand(UiCommand::DeleteFile { path }));
                        effects.push(UiEffect::SendCommand(UiCommand::ListFiles {
                            root: "gcodes".to_string(),
                        }));
                        self.screen = Screen::Files;
                    }
                    PendingConfirm::HostPower(act) => {
                        effects.push(UiEffect::SendCommand(UiCommand::HostPower {
                            action: act.to_string(),
                        }));
                    }
                    PendingConfirm::FirmwareRestart => {
                        effects.push(UiEffect::SendCommand(UiCommand::FirmwareRestart));
                    }
                    PendingConfirm::KlipperRestart => {
                        effects.push(UiEffect::SendCommand(UiCommand::KlipperRestart));
                    }
                }
            }
            UiAction::WifiRefresh => {
                effects.push(UiEffect::WifiRefresh);
            }
            UiAction::WifiScan => {
                self.wifi_scanning = true;
                effects.push(UiEffect::WifiScan);
            }
            UiAction::WifiDisconnect => {
                effects.push(UiEffect::WifiDisconnect);
            }
            UiAction::WifiTapNetwork(idx) => {
                if let Some(net) = self.wifi_networks.get(idx).cloned() {
                    if net.is_secured {
                        self.modal = Some(Modal::Keyboard {
                            title: format!("Wi-Fi: {}", net.ssid),
                            ssid: net.ssid,
                            buffer: String::new(),
                            shift: false,
                            symbols: false,
                            show_secret: false,
                        });
                    } else {
                        effects.push(UiEffect::WifiConnect {
                            ssid: net.ssid,
                            psk: None,
                        });
                    }
                }
            }
            UiAction::OpenNumPad(target) => {
                let (title, cur, max_val) = match target {
                    NumPadTarget::NozzleTemp => {
                        ("Set Nozzle Temp (C)", self.snap.extruder_target, 350.0)
                    }
                    NumPadTarget::BedTemp => ("Set Bed Temp (C)", self.snap.bed_target, 120.0),
                    NumPadTarget::ChamberTemp => {
                        ("Set Chamber Temp (C)", self.snap.chamber_target, 70.0)
                    }
                };
                self.modal = Some(Modal::NumPad {
                    title: title.to_string(),
                    target,
                    buffer: if cur > 0.0 {
                        format!("{cur:.0}")
                    } else {
                        String::new()
                    },
                    min_val: 0.0,
                    max_val,
                });
            }
            UiAction::NumPadKey(ch) => {
                if let Some(Modal::NumPad { ref mut buffer, .. }) = self.modal {
                    match ch {
                        'C' => buffer.clear(),
                        '<' => {
                            buffer.pop();
                        }
                        '.' if !buffer.contains('.') && buffer.len() < 5 => buffer.push('.'),
                        c if c.is_ascii_digit() && buffer.len() < 5 => buffer.push(c),
                        _ => {}
                    }
                }
            }
            UiAction::NumPadApply => {
                if let Some(Modal::NumPad {
                    target,
                    buffer,
                    min_val,
                    max_val,
                    ..
                }) = self.modal.take()
                {
                    let v = buffer
                        .parse::<f32>()
                        .unwrap_or(0.0)
                        .clamp(min_val, max_val);
                    let heater = match target {
                        NumPadTarget::NozzleTemp => "extruder",
                        NumPadTarget::BedTemp => "heater_bed",
                        NumPadTarget::ChamberTemp => "chamber_heater",
                    };
                    effects.push(UiEffect::SendCommand(UiCommand::SetHeater {
                        heater: heater.to_string(),
                        target_c: v,
                    }));
                }
            }
            UiAction::KbKey(ch) => {
                if let Some(Modal::Keyboard {
                    ref mut buffer,
                    ref mut shift,
                    ..
                }) = self.modal
                {
                    if buffer.len() < 63 {
                        let out = if *shift && ch.is_ascii_alphabetic() {
                            *shift = false;
                            ch.to_ascii_uppercase()
                        } else {
                            ch
                        };
                        buffer.push(out);
                    }
                }
            }
            UiAction::KbBackspace => {
                if let Some(Modal::Keyboard { ref mut buffer, .. }) = self.modal {
                    buffer.pop();
                }
            }
            UiAction::KbClear => {
                if let Some(Modal::Keyboard { ref mut buffer, .. }) = self.modal {
                    buffer.clear();
                }
            }
            UiAction::KbShift => {
                if let Some(Modal::Keyboard { ref mut shift, .. }) = self.modal {
                    *shift = !*shift;
                }
            }
            UiAction::KbToggleSymbols => {
                if let Some(Modal::Keyboard { ref mut symbols, .. }) = self.modal {
                    *symbols = !*symbols;
                }
            }
            UiAction::KbToggleShow => {
                if let Some(Modal::Keyboard {
                    ref mut show_secret,
                    ..
                }) = self.modal
                {
                    *show_secret = !*show_secret;
                }
            }
            UiAction::KbSubmit => {
                if let Some(Modal::Keyboard { ssid, buffer, .. }) = self.modal.take() {
                    effects.push(UiEffect::WifiConnect {
                        ssid,
                        psk: Some(buffer),
                    });
                }
            }
            UiAction::CloseModal => {
                self.modal = None;
            }
            UiAction::DismissToast => {
                self.toast = None;
            }
            UiAction::NoOp => {}
        }

        effects
    }

    /// Render the full `800×480` UI onto `canvas` and rebuild `self.hit_map`.
    pub fn render(&mut self, canvas: &mut Canvas, thumbs: &mut ThumbCache) {
        let t = self.theme();
        self.hit_map.clear();
        canvas.pixels.fill(t.bg);

        self.render_topbar(canvas, &t);
        self.render_nav_rail(canvas, &t);

        let content = Rect::new(98, 54, 692, 420);
        match self.screen {
            Screen::Home => self.render_home(canvas, content, &t, thumbs),
            Screen::Temps => self.render_temps(canvas, content, &t),
            Screen::Control => self.render_control(canvas, content, &t),
            Screen::Files => self.render_files(canvas, content, &t, thumbs),
            Screen::PrintPreview(idx) => self.render_print_preview(canvas, content, idx, &t, thumbs),
            Screen::Tune => self.render_tune(canvas, content, &t),
            Screen::Hardware => self.render_hardware(canvas, content, &t),
            Screen::Settings => self.render_settings(canvas, content, &t),
            Screen::Wifi => self.render_wifi(canvas, content, &t),
        }

        if let Some(modal) = self.modal.clone() {
            self.render_modal(canvas, &modal, &t);
        }

        if let Some(ref toast) = self.toast {
            if toast.is_error {
                let banner = Rect::new(104, 396, 680, 72);
                draw_card(canvas, banner, 10, t.danger, 0xffff_ffff);
                canvas.draw_text_wrapped(
                    Rect::new(banner.x + 12, banner.y + 6, 574, 60),
                    1,
                    0xffff_ffff,
                    TextAlign::Left,
                    3,
                    &toast.message,
                );
                let dis_r = Rect::new(banner.x + 594, banner.y + 18, 76, 36);
                draw_button(
                    canvas,
                    dis_r,
                    "Dismiss",
                    1,
                    0xff7f_1d1d,
                    0xffff_ffff,
                    Some(0xffff_ffff),
                );
                self.hit_map.push(banner, UiAction::DismissToast);
            } else {
                let toast_rect = Rect::new(288, 6, 370, 36);
                draw_card(canvas, toast_rect, 8, t.card_alt_bg, t.accent);
                canvas.draw_text_ellipsis(
                    toast_rect,
                    1,
                    t.text,
                    TextAlign::Center,
                    &toast.message,
                );
                self.hit_map.push(toast_rect, UiAction::DismissToast);
            }
        }

        self.rendered_snap = Some(self.snap.clone());
        self.dirty = false;
    }

    fn render_topbar(&mut self, c: &mut Canvas, t: &Theme) {
        c.fill_rect(0, 0, LOGICAL_W, 48, t.topbar_bg);
        c.draw_hline(0, 48, LOGICAL_W as i32, t.border);

        // Printer + state badge
        let state_label = if !self.connected {
            "OFFLINE"
        } else if self.snap.klippy_state != "ready" {
            self.snap.klippy_state.as_str()
        } else {
            self.snap.print_state.as_str()
        };
        let state_color = if !self.connected || self.snap.klippy_state == "shutdown" || self.snap.klippy_state == "error" {
            t.danger
        } else if self.snap.print_state == PrintState::Printing {
            t.success
        } else if self.snap.print_state == PrintState::Paused {
            t.warning
        } else {
            t.accent
        };

        let model_short = if self.snap.printer_model.contains("K2 Plus") {
            "K2 Plus"
        } else if self.snap.printer_model.is_empty() {
            "K2-OpenKlipper"
        } else {
            &self.snap.printer_model
        };
        let title_r = Rect::new(10, 8, 170, 32);
        c.draw_text_ellipsis(title_r, 1, t.text, TextAlign::Left, model_short);
        draw_badge(
            c,
            Rect::new(182, 10, 96, 28),
            &state_label.to_ascii_uppercase(),
            state_color,
            if state_color == t.accent { t.accent_text } else { 0xffff_ffff },
        );

        // Wi-Fi / IP pill
        let wifi_r = Rect::new(288, 6, 244, 36);
        draw_card(c, wifi_r, 8, t.card_bg, t.border);
        let bars = if self.wifi_status.state == "COMPLETED" {
            let dbm = self.wifi_status.signal_dbm.unwrap_or(-65);
            if dbm >= -55 { 4 } else if dbm >= -67 { 3 } else if dbm >= -78 { 2 } else { 1 }
        } else {
            0
        };
        draw_signal_bars(c, 298, 32, bars, t.success, t.text_muted);
        let ip_txt = if !self.wifi_status.ip_address.is_empty() {
            self.wifi_status.ip_address.clone()
        } else if let Some(ip) = self.snap.ip_addresses.first() {
            ip.clone()
        } else {
            "Wi-Fi".to_string()
        };
        c.draw_text_ellipsis(
            Rect::new(328, 8, 198, 32),
            1,
            t.text,
            TextAlign::Left,
            &ip_txt,
        );
        self.hit_map.push(wifi_r, UiAction::OpenScreen(Screen::Wifi));

        // Chamber LED button
        let led_on = self.snap.chamber_led > 0.05;
        let led_r = Rect::new(544, 6, 114, 36);
        draw_button(
            c,
            led_r,
            if led_on { "LED: ON" } else { "LED: OFF" },
            1,
            if led_on { t.warning } else { t.btn_bg },
            if led_on { 0xff0f_172a } else { t.text },
            Some(t.border),
        );
        self.hit_map.push(led_r, UiAction::ToggleLed);

        // Emergency Stop
        let estop_r = Rect::new(670, 6, 120, 36);
        draw_button(c, estop_r, "E-STOP", 1, t.danger, 0xffff_ffff, None);
        self.hit_map.push(estop_r, UiAction::RequestEstop);
    }

    fn render_nav_rail(&mut self, c: &mut Canvas, t: &Theme) {
        c.fill_rect(0, 49, 90, LOGICAL_H - 49, t.nav_bg);
        c.draw_vline(90, 49, (LOGICAL_H - 49) as i32, t.border);

        let hw_lbl = if self.snap.cfs_connected { "CFS" } else { "Spool" };
        let items = [
            (
                Screen::Home,
                "Home",
                NavIcon::Home,
                matches!(self.screen, Screen::Home | Screen::Tune),
            ),
            (
                Screen::Temps,
                "Temps",
                NavIcon::Temps,
                self.screen == Screen::Temps,
            ),
            (
                Screen::Control,
                "Ctrl",
                NavIcon::Control,
                self.screen == Screen::Control,
            ),
            (
                Screen::Files,
                "Files",
                NavIcon::Files,
                matches!(self.screen, Screen::Files | Screen::PrintPreview(_)),
            ),
            (
                Screen::Hardware,
                hw_lbl,
                NavIcon::Spool,
                self.screen == Screen::Hardware,
            ),
            (
                Screen::Settings,
                "Setup",
                NavIcon::Setup,
                matches!(self.screen, Screen::Settings | Screen::Wifi),
            ),
        ];

        for (i, (target, label, icon, active)) in items.iter().enumerate() {
            let r = Rect::new(5, 56 + (i as i32) * 70, 80, 62);
            let bg = if *active { t.btn_active } else { t.btn_bg };
            let fg = if *active { 0xffff_ffff } else { t.text };
            draw_card(c, r, 8, bg, t.border);
            if *active {
                c.fill_rect(
                    r.x.max(0) as u32,
                    (r.y + 8).max(0) as u32,
                    4,
                    (r.h - 16).max(0) as u32,
                    t.accent,
                );
            }
            draw_nav_icon(c, r.x + 41, r.y + 21, *icon, fg);
            c.draw_text_ellipsis_sized(
                Rect::new(r.x + 4, r.y + 37, r.w - 8, 20),
                FontSize::Sm,
                fg,
                TextAlign::Center,
                label,
            );
            self.hit_map.push(r, UiAction::OpenScreen(*target));
        }
    }

    fn render_home(&mut self, c: &mut Canvas, area: Rect, t: &Theme, thumbs: &mut ThumbCache) {
        let klippy_bad = self.snap.klippy_state != "ready";
        let show_banner = klippy_bad || self.snap.plr_available;

        if klippy_bad {
            let b = Rect::new(area.x, area.y, area.w, 46);
            draw_card(c, b, 10, t.danger, t.danger);
            let msg = if self.snap.klippy_state_message.is_empty() {
                format!("Klipper: {}", self.snap.klippy_state)
            } else {
                format!(
                    "Klipper {}: {}",
                    self.snap.klippy_state, self.snap.klippy_state_message
                )
            };
            c.draw_text_ellipsis(
                Rect::new(b.x + 10, b.y + 4, 404, 38),
                1,
                0xffff_ffff,
                TextAlign::Left,
                &msg,
            );
            let fw_r = Rect::new(b.x + 422, b.y + 6, 128, 34);
            let kl_r = Rect::new(b.x + 556, b.y + 6, 128, 34);
            draw_button(c, fw_r, "FW Restart", 1, t.topbar_bg, 0xffff_ffff, None);
            draw_button(c, kl_r, "Klip Restart", 1, t.topbar_bg, 0xffff_ffff, None);
            self.hit_map.push(
                fw_r,
                UiAction::RequestConfirm(PendingConfirm::FirmwareRestart),
            );
            self.hit_map.push(
                kl_r,
                UiAction::RequestConfirm(PendingConfirm::KlipperRestart),
            );
        } else if self.snap.plr_available {
            let b = Rect::new(area.x, area.y, area.w, 46);
            draw_card(c, b, 10, t.card_bg, t.warning);
            let msg = format!(
                "Power-loss recovery: {} (L{})",
                self.snap.plr_filename, self.snap.plr_layer
            );
            c.draw_text_ellipsis(
                Rect::new(b.x + 10, b.y + 4, 426, 38),
                1,
                t.warning,
                TextAlign::Left,
                &msg,
            );
            let res_r = Rect::new(b.x + 444, b.y + 6, 118, 34);
            let dis_r = Rect::new(b.x + 568, b.y + 6, 116, 34);
            draw_button(c, res_r, "Resume", 1, t.success, 0xffff_ffff, None);
            draw_button(c, dis_r, "Discard", 1, t.btn_bg, t.text, Some(t.border));
            self.hit_map.push(
                res_r,
                UiAction::SendCommand(UiCommand::RunGcode {
                    script: "PLR_RESUME CONFIRM=1".to_string(),
                }),
            );
            self.hit_map.push(
                dis_r,
                UiAction::SendCommand(UiCommand::RunGcode {
                    script: "PLR_DISCARD".to_string(),
                }),
            );
        }

        let top_y = if show_banner { area.y + 54 } else { area.y };
        let avail_h = (area.y + area.h) - top_y;
        let left_r = Rect::new(area.x, top_y, 414, avail_h);

        let is_active_print = matches!(
            self.snap.print_state,
            PrintState::Printing | PrintState::Paused
        );
        if is_active_print {
            draw_card(c, left_r, 12, t.card_bg, t.border);
            let thumb_r = Rect::new(left_r.x + 14, left_r.y + 14, 116, 116);
            draw_card(c, thumb_r, 8, t.card_alt_bg, t.border);
            let thumb_rel = self
                .files
                .iter()
                .find(|f| f.path == self.snap.print_filename)
                .map(|f| f.thumb_rel_path.as_str())
                .unwrap_or("");
            if !thumb_rel.is_empty() {
                if let Some(img) = thumbs.get_or_load(thumb_rel, 112, 112) {
                    c.blit_fit(img, thumb_r);
                }
            } else {
                c.draw_text_ellipsis(thumb_r, 1, t.text_muted, TextAlign::Center, "PRINTING");
            }

            let info_x = left_r.x + 142;
            let info_w = left_r.w - 154;
            c.draw_text_ellipsis(
                Rect::new(info_x, left_r.y + 16, info_w, 24),
                1,
                t.text,
                TextAlign::Left,
                &self.snap.print_filename,
            );
            let paused = self.snap.print_state == PrintState::Paused;
            draw_badge(
                c,
                Rect::new(info_x, left_r.y + 44, 108, 26),
                if paused { "PAUSED" } else { "PRINTING" },
                if paused { t.warning } else { t.success },
                0xffff_ffff,
            );
            let pct = (self.snap.print_progress.clamp(0.0, 1.0) * 100.0).round() as u32;
            c.draw_text(
                info_x + 120,
                left_r.y + 40,
                2,
                t.accent,
                &format!("{pct}%"),
            );
            c.draw_text_ellipsis_sized(
                Rect::new(info_x, left_r.y + 78, info_w, 20),
                FontSize::Sm,
                t.text_muted,
                TextAlign::Left,
                &format!(
                    "Layer {} / {}",
                    self.snap.current_layer, self.snap.total_layers
                ),
            );
            let elapsed_s = self.snap.print_duration_s.max(0.0) as u32;
            let eta_s = if self.snap.print_progress > 0.02 && self.snap.print_progress < 1.0 {
                let total_est = self.snap.print_duration_s / self.snap.print_progress;
                (total_est - self.snap.print_duration_s).max(0.0) as u32
            } else {
                0
            };
            c.draw_text_ellipsis_sized(
                Rect::new(info_x, left_r.y + 104, info_w, 20),
                FontSize::Sm,
                t.text_muted,
                TextAlign::Left,
                &format!(
                    "Elapsed {}  ETA {}",
                    format_duration(elapsed_s),
                    format_duration(eta_s)
                ),
            );

            let prog_y = left_r.y + 148;
            c.draw_progress_bar(
                Rect::new(left_r.x + 14, prog_y, left_r.w - 28, 22),
                11,
                self.snap.print_progress,
                t.card_alt_bg,
                t.success,
            );

            let msg_txt = if !self.snap.display_message.is_empty() {
                self.snap.display_message.as_str()
            } else {
                &self.snap.print_message
            };
            if !msg_txt.is_empty() {
                c.draw_text_ellipsis(
                    Rect::new(left_r.x + 14, prog_y + 34, left_r.w - 28, 24),
                    1,
                    t.text_muted,
                    TextAlign::Left,
                    msg_txt,
                );
            }

            c.draw_text_ellipsis(
                Rect::new(left_r.x + 14, prog_y + 66, left_r.w - 28, 24),
                1,
                t.text,
                TextAlign::Left,
                &format!(
                    "Speed {:.0}%  Flow {:.0}%  Z {:+.3}",
                    self.snap.speed_factor * 100.0,
                    self.snap.extrude_factor * 100.0,
                    self.snap.z_offset
                ),
            );

            let btn_y = left_r.y + left_r.h - 60;
            let b1 = Rect::new(left_r.x + 14, btn_y, 122, 46);
            let b2 = Rect::new(left_r.x + 146, btn_y, 122, 46);
            let b3 = Rect::new(left_r.x + 278, btn_y, 122, 46);
            if paused {
                draw_button(c, b1, "Resume", 1, t.success, 0xffff_ffff, None);
                self.hit_map.push(b1, UiAction::SendCommand(UiCommand::PrintResume));
            } else {
                draw_button(c, b1, "Pause", 1, t.warning, 0xff0f_172a, None);
                self.hit_map.push(b1, UiAction::SendCommand(UiCommand::PrintPause));
            }
            draw_button(c, b2, "Tune", 1, t.btn_bg, t.text, Some(t.border));
            draw_button(c, b3, "Cancel", 1, t.danger, 0xffff_ffff, None);
            self.hit_map.push(b2, UiAction::OpenScreen(Screen::Tune));
            self.hit_map
                .push(b3, UiAction::RequestConfirm(PendingConfirm::PrintCancel));
        } else {
            let status_h = if show_banner { 150 } else { 188 };
            let status_r = Rect::new(left_r.x, left_r.y, left_r.w, status_h);
            draw_card(c, status_r, 12, t.card_bg, t.border);

            let head = match self.snap.print_state {
                PrintState::Complete => format!("Completed: {}", self.snap.print_filename),
                PrintState::Cancelled => format!("Cancelled: {}", self.snap.print_filename),
                PrintState::Error => format!("Error: {}", self.snap.print_filename),
                _ => "Printer Ready".to_string(),
            };
            c.draw_text_ellipsis(
                Rect::new(
                    status_r.x + 14,
                    status_r.y + if show_banner { 8 } else { 10 },
                    status_r.w - 28,
                    if show_banner { 26 } else { 32 },
                ),
                2,
                t.text,
                TextAlign::Left,
                &head,
            );

            let homed_str = if self.snap.homed_axes.is_empty() {
                "Homed: None".to_string()
            } else {
                format!("Homed: {}", self.snap.homed_axes.to_ascii_uppercase())
            };
            let slot_str = if !self.snap.cfs_connected {
                "Spool: Rear (E)".to_string()
            } else if self.snap.active_slot.is_empty() {
                "CFS: Unloaded".to_string()
            } else {
                format!("CFS: Slot {}", self.snap.active_slot)
            };
            let fil_str = if self.snap.filament_detected {
                "Filament: OK"
            } else {
                "Filament: Empty"
            };
            let z_str = format!("Z-Off: {:+.3}mm", self.snap.z_offset);

            let bw = (status_r.w - 36) / 2;
            let bh = if show_banner { 26 } else { 30 };
            let r1_y = status_r.y + if show_banner { 38 } else { 48 };
            let r2_y = r1_y + bh + if show_banner { 4 } else { 8 };
            draw_badge(
                c,
                Rect::new(status_r.x + 12, r1_y, bw, bh),
                &homed_str,
                if self.snap.homed_axes.len() >= 3 { t.success } else { t.card_alt_bg },
                if self.snap.homed_axes.len() >= 3 { 0xffff_ffff } else { t.text },
            );
            draw_badge(
                c,
                Rect::new(status_r.x + 24 + bw, r1_y, bw, bh),
                &z_str,
                t.card_alt_bg,
                t.text,
            );
            draw_badge(
                c,
                Rect::new(status_r.x + 12, r2_y, bw, bh),
                &slot_str,
                t.card_alt_bg,
                t.text,
            );
            draw_badge(
                c,
                Rect::new(status_r.x + 24 + bw, r2_y, bw, bh),
                fil_str,
                if self.snap.filament_detected { t.card_alt_bg } else { t.warning },
                if self.snap.filament_detected { t.text } else { 0xff0f_172a },
            );

            let st_msg = if !self.snap.display_message.is_empty() {
                self.snap.display_message.as_str()
            } else if self.snap.print_state == PrintState::Error
                && !self.snap.print_message.is_empty()
            {
                self.snap.print_message.as_str()
            } else {
                ""
            };
            let strip_y = r2_y + bh + if show_banner { 5 } else { 10 };
            let strip_h = (status_r.y + status_r.h - strip_y - 8).max(24);
            let strip_r = Rect::new(status_r.x + 12, strip_y, status_r.w - 24, strip_h);
            draw_card(c, strip_r, 8, t.card_alt_bg, t.border);
            c.draw_text_ellipsis(
                Rect::new(strip_r.x + 8, strip_r.y, strip_r.w - 16, strip_r.h),
                1,
                if st_msg.is_empty() {
                    t.text_muted
                } else {
                    t.accent
                },
                TextAlign::Left,
                if st_msg.is_empty() {
                    "Status: Ready for filament / print"
                } else {
                    st_msg
                },
            );

            // 6 Quick Action buttons (3 cols x 2 rows)
            let q_top = status_r.y + status_r.h + 12;
            let q_h = (left_r.y + left_r.h) - q_top;
            let cell_w = (left_r.w - 16) / 3;
            let cell_h = (q_h - 8) / 2;

            let actions = [
                (
                    "Home All",
                    t.btn_bg,
                    t.text,
                    UiAction::SendCommand(UiCommand::RunGcode {
                        script: "G28".to_string(),
                    }),
                ),
                (
                    "PLA 210/60",
                    t.btn_bg,
                    t.text,
                    UiAction::PresetTemps {
                        nozzle: 210.0,
                        bed: 60.0,
                        chamber: 0.0,
                    },
                ),
                (
                    "PETG 240/75",
                    t.btn_bg,
                    t.text,
                    UiAction::PresetTemps {
                        nozzle: 240.0,
                        bed: 75.0,
                        chamber: 0.0,
                    },
                ),
                (
                    "Cooldown",
                    t.card_alt_bg,
                    t.accent,
                    UiAction::PresetTemps {
                        nozzle: 0.0,
                        bed: 0.0,
                        chamber: 0.0,
                    },
                ),
                (
                    "Noz Clean",
                    t.btn_bg,
                    t.text,
                    UiAction::SendCommand(UiCommand::RunGcode {
                        script: "NOZZLE_CLEAR".to_string(),
                    }),
                ),
                (
                    "Bed Mesh",
                    t.btn_bg,
                    t.text,
                    UiAction::SendCommand(UiCommand::RunGcode {
                        script: "BED_MESH_CALIBRATE".to_string(),
                    }),
                ),
            ];

            for (i, (lbl, bg, fg, act)) in actions.into_iter().enumerate() {
                let col = (i % 3) as i32;
                let row = (i / 3) as i32;
                let r = Rect::new(
                    left_r.x + col * (cell_w + 8),
                    q_top + row * (cell_h + 8),
                    cell_w,
                    cell_h,
                );
                draw_button(c, r, lbl, 1, bg, fg, Some(t.border));
                self.hit_map.push(r, act);
            }
        }

        // Right column: Nozzle, Bed, Chamber, Fans
        let rx = area.x + 424;
        let rw = 268;
        let gap = 8;
        let usable = avail_h - gap * 3;
        let h_noz = (usable * 32) / 100;
        let h_bed = (usable * 32) / 100;
        let h_chm = (usable * 20) / 100;
        let h_fan = usable - h_noz - h_bed - h_chm;

        let r_noz = Rect::new(rx, top_y, rw, h_noz);
        let r_bed = Rect::new(rx, r_noz.y + r_noz.h + gap, rw, h_bed);
        let r_chm = Rect::new(rx, r_bed.y + r_bed.h + gap, rw, h_chm);
        let r_fan = Rect::new(rx, r_chm.y + r_chm.h + gap, rw, h_fan);

        draw_home_thermal_card(
            c,
            r_noz,
            "Nozzle",
            self.snap.extruder_temp,
            self.snap.extruder_target,
            self.snap.extruder_power,
            320.0,
            0xfff9_7316,
            t,
        );
        self.hit_map
            .push(r_noz, UiAction::OpenNumPad(NumPadTarget::NozzleTemp));

        draw_home_thermal_card(
            c,
            r_bed,
            "Heated Bed",
            self.snap.bed_temp,
            self.snap.bed_target,
            self.snap.bed_power,
            120.0,
            0xff3b_82f6,
            t,
        );
        self.hit_map
            .push(r_bed, UiAction::OpenNumPad(NumPadTarget::BedTemp));

        draw_card(c, r_chm, 10, t.card_bg, t.border);
        let chm_sub = if self.snap.has_chamber_heater {
            if self.snap.chamber_target > 0.0 {
                format!("Target {:.0}°C", self.snap.chamber_target)
            } else {
                "Heater Off".to_string()
            }
        } else {
            "Passive Sensor".to_string()
        };
        c.draw_text_ellipsis(
            Rect::new(r_chm.x + 12, r_chm.y + 8, 128, 22),
            1,
            t.text_muted,
            TextAlign::Left,
            "Chamber",
        );
        c.draw_text_ellipsis(
            Rect::new(r_chm.x + 12, r_chm.y + 32, 128, 22),
            1,
            t.text_muted,
            TextAlign::Left,
            &chm_sub,
        );
        c.draw_text_ellipsis(
            Rect::new(r_chm.x + 144, r_chm.y + 10, rw - 156, r_chm.h - 20),
            2,
            t.text,
            TextAlign::Right,
            &format!("{:.1}°", self.snap.chamber_temp),
        );
        if self.snap.has_chamber_heater {
            self.hit_map
                .push(r_chm, UiAction::OpenNumPad(NumPadTarget::ChamberTemp));
        }

        draw_card(c, r_fan, 10, t.card_bg, t.border);
        c.draw_text_ellipsis(
            Rect::new(r_fan.x + 10, r_fan.y + 4, rw - 20, r_fan.h - 8),
            1,
            t.text,
            TextAlign::Center,
            &format!(
                "Fans P:{:.0}% A:{:.0}% E:{:.0}%",
                self.snap.part_fan * 100.0,
                self.snap.aux_fan * 100.0,
                self.snap.exhaust_fan * 100.0
            ),
        );
        self.hit_map.push(r_fan, UiAction::OpenScreen(Screen::Temps));
    }

    fn render_temps(&mut self, c: &mut Canvas, area: Rect, t: &Theme) {
        let left_w = 432;
        let heaters = [
            (
                "Nozzle",
                "extruder",
                NumPadTarget::NozzleTemp,
                self.snap.extruder_temp,
                self.snap.extruder_target,
                0xfff9_7316,
                true,
            ),
            (
                "Heated Bed",
                "heater_bed",
                NumPadTarget::BedTemp,
                self.snap.bed_temp,
                self.snap.bed_target,
                0xff3b_82f6,
                true,
            ),
            (
                "Chamber",
                "chamber_heater",
                NumPadTarget::ChamberTemp,
                self.snap.chamber_temp,
                self.snap.chamber_target,
                t.accent,
                self.snap.has_chamber_heater,
            ),
        ];

        for (i, (title, heater_id, np_target, temp, target, accent, editable)) in
            heaters.into_iter().enumerate()
        {
            let card_r = Rect::new(area.x, area.y + (i as i32) * 116, left_w, 108);
            draw_card(c, card_r, 10, t.card_bg, t.border);
            c.draw_text(card_r.x + 12, card_r.y + 12, 1, t.text_muted, title);
            let readout = if editable {
                format!("{temp:.1}° -> {target:.0}°")
            } else {
                format!("{temp:.1}° (Passive)")
            };
            c.draw_text_ellipsis(
                Rect::new(card_r.x + 130, card_r.y + 8, left_w - 142, 34),
                2,
                t.text,
                TextAlign::Right,
                &readout,
            );
            if editable {
                let btns = [
                    ("-10", UiAction::NudgeHeater { heater: heater_id, delta: -10.0 }, t.btn_bg, t.text),
                    ("-5", UiAction::NudgeHeater { heater: heater_id, delta: -5.0 }, t.btn_bg, t.text),
                    ("Set", UiAction::OpenNumPad(np_target), accent, 0xffff_ffff),
                    ("+5", UiAction::NudgeHeater { heater: heater_id, delta: 5.0 }, t.btn_bg, t.text),
                    ("+10", UiAction::NudgeHeater { heater: heater_id, delta: 10.0 }, t.btn_bg, t.text),
                    (
                        "Off",
                        UiAction::SendCommand(UiCommand::SetHeater {
                            heater: heater_id.to_string(),
                            target_c: 0.0,
                        }),
                        t.card_alt_bg,
                        t.text_muted,
                    ),
                ];
                let bw = 64;
                for (bi, (lbl, act, bg, fg)) in btns.into_iter().enumerate() {
                    let br = Rect::new(card_r.x + 12 + (bi as i32) * (bw + 5), card_r.y + 52, bw, 44);
                    draw_button(c, br, lbl, 1, bg, fg, Some(t.border));
                    self.hit_map.push(br, act);
                }
            } else {
                c.draw_text_ellipsis(
                    Rect::new(card_r.x + 12, card_r.y + 58, left_w - 24, 32),
                    1,
                    t.text_muted,
                    TextAlign::Center,
                    "Passive chamber thermistor only",
                );
            }
        }

        // Presets row
        let presets = [
            ("Cooldown", 0.0, 0.0, 0.0, t.card_alt_bg, t.accent),
            ("PLA", 210.0, 60.0, 0.0, t.btn_bg, t.text),
            ("PETG", 240.0, 75.0, 35.0, t.btn_bg, t.text),
            ("ABS", 260.0, 100.0, 50.0, t.btn_bg, t.text),
            ("TPU", 220.0, 50.0, 0.0, t.btn_bg, t.text),
        ];
        let pw = 82;
        for (pi, (lbl, n, b, ch, bg, fg)) in presets.into_iter().enumerate() {
            let pr = Rect::new(area.x + (pi as i32) * (pw + 5), area.y + 352, pw, 62);
            draw_button(c, pr, lbl, 1, bg, fg, Some(t.border));
            self.hit_map.push(
                pr,
                UiAction::PresetTemps {
                    nozzle: n,
                    bed: b,
                    chamber: ch,
                },
            );
        }

        // Right column: Fans & Chamber LED
        let fx = area.x + left_w + 10;
        let fw = area.w - left_w - 10;
        let channels = [
            ("Part Fan", Some("fan"), self.snap.part_fan),
            ("Aux Fan", Some("auxiliary_fan"), self.snap.aux_fan),
            ("Exhaust Fan", Some("exhaust_fan"), self.snap.exhaust_fan),
            ("Chamber LED", None, self.snap.chamber_led),
        ];
        for (ci, (lbl, fan_opt, val)) in channels.into_iter().enumerate() {
            let cr = Rect::new(fx, area.y + (ci as i32) * 106, fw, 98);
            draw_card(c, cr, 10, t.card_bg, t.border);
            let pct_now = (val.clamp(0.0, 1.0) * 100.0).round() as u8;
            c.draw_text(cr.x + 12, cr.y + 12, 1, t.text, lbl);
            draw_badge(
                c,
                Rect::new(cr.x + fw - 66, cr.y + 8, 54, 24),
                &format!("{pct_now}%"),
                t.card_alt_bg,
                t.accent,
            );
            for (si, step_pct) in [0u8, 25, 50, 75, 100].into_iter().enumerate() {
                let sr = Rect::new(cr.x + 10 + (si as i32) * 47, cr.y + 44, 42, 42);
                let active = (pct_now as i32 - i32::from(step_pct)).abs() <= 12
                    && (step_pct > 0 || pct_now == 0);
                draw_button(
                    c,
                    sr,
                    &format!("{step_pct}"),
                    1,
                    if active { t.btn_active } else { t.btn_bg },
                    if active { 0xffff_ffff } else { t.text },
                    Some(t.border),
                );
                let act = match fan_opt {
                    Some(f) => UiAction::SetFanPct {
                        fan: f,
                        pct: step_pct,
                    },
                    None => UiAction::SetLedPct(step_pct),
                };
                self.hit_map.push(sr, act);
            }
        }
    }

    fn render_control(&mut self, c: &mut Canvas, area: Rect, t: &Theme) {
        let strip = Rect::new(area.x, area.y, area.w, 44);
        draw_card(c, strip, 10, t.card_bg, t.border);
        let homed = if self.snap.homed_axes.is_empty() {
            "None"
        } else {
            &self.snap.homed_axes
        };
        let pos_txt = format!(
            "X:{:6.1}   Y:{:6.1}   Z:{:6.2}     Homed: {}",
            self.snap.position[0],
            self.snap.position[1],
            self.snap.position[2],
            homed.to_ascii_uppercase()
        );
        c.draw_text_ellipsis(strip, 1, t.text, TextAlign::Center, &pos_txt);

        // Left Motion Pad
        let left_r = Rect::new(area.x, area.y + 52, 414, area.h - 52);
        draw_card(c, left_r, 12, t.card_bg, t.border);

        let steps = [0.1f32, 1.0, 10.0, 50.0];
        for (si, st) in steps.into_iter().enumerate() {
            let sr = Rect::new(left_r.x + 12 + (si as i32) * 99, left_r.y + 12, 92, 40);
            let active = (self.jog_step_mm - st).abs() < 0.01;
            let lbl = if st < 1.0 {
                format!("{st:.1}mm")
            } else {
                format!("{st:.0}mm")
            };
            draw_button(
                c,
                sr,
                &lbl,
                1,
                if active { t.btn_active } else { t.btn_bg },
                if active { 0xffff_ffff } else { t.text },
                Some(t.border),
            );
            self.hit_map.push(sr, UiAction::SetStepMm(st));
        }

        // XY Cross + Z Column
        let pad_x = left_r.x + 16;
        let pad_y = left_r.y + 66;
        let bw = 82;
        let bh = 62;
        let cells = [
            (1, 0, "+Y", UiAction::JogAxis { axis: 'Y', sign: 1.0 }, t.btn_bg, t.text),
            (0, 1, "-X", UiAction::JogAxis { axis: 'X', sign: -1.0 }, t.btn_bg, t.text),
            (
                1,
                1,
                "Home",
                UiAction::SendCommand(UiCommand::RunGcode {
                    script: "G28".to_string(),
                }),
                t.accent,
                t.accent_text,
            ),
            (2, 1, "+X", UiAction::JogAxis { axis: 'X', sign: 1.0 }, t.btn_bg, t.text),
            (1, 2, "-Y", UiAction::JogAxis { axis: 'Y', sign: -1.0 }, t.btn_bg, t.text),
        ];
        for (cx, cy, lbl, act, bg, fg) in cells {
            let r = Rect::new(pad_x + cx * (bw + 8), pad_y + cy * (bh + 8), bw, bh);
            draw_button(c, r, lbl, 1, bg, fg, Some(t.border));
            self.hit_map.push(r, act);
        }

        let z_x = left_r.x + 306;
        let zp = Rect::new(z_x, pad_y, 92, 94);
        let zm = Rect::new(z_x, pad_y + 106, 92, 94);
        draw_button(c, zp, "Z +", 1, t.btn_bg, t.text, Some(t.border));
        draw_button(c, zm, "Z -", 1, t.btn_bg, t.text, Some(t.border));
        self.hit_map.push(zp, UiAction::JogAxis { axis: 'Z', sign: 1.0 });
        self.hit_map.push(zm, UiAction::JogAxis { axis: 'Z', sign: -1.0 });

        let home_btns = [
            ("Home All", "G28", t.btn_bg, t.text),
            ("Home XY", "G28 X Y", t.btn_bg, t.text),
            ("Home Z", "G28 Z", t.btn_bg, t.text),
            ("Motors Off", "M84", t.card_alt_bg, t.warning),
        ];
        let hb_y = left_r.y + left_r.h - 56;
        for (hi, (lbl, gcode, bg, fg)) in home_btns.into_iter().enumerate() {
            let hr = Rect::new(left_r.x + 12 + (hi as i32) * 99, hb_y, 92, 44);
            draw_button(c, hr, lbl, 1, bg, fg, Some(t.border));
            self.hit_map.push(
                hr,
                UiAction::SendCommand(UiCommand::RunGcode {
                    script: gcode.to_string(),
                }),
            );
        }

        // Right Extruder & Calibration Card
        let right_r = Rect::new(area.x + 424, area.y + 52, 268, area.h - 52);
        draw_card(c, right_r, 12, t.card_bg, t.border);

        let hot_ok = self.snap.extruder_temp >= 170.0;
        draw_badge(
            c,
            Rect::new(right_r.x + 12, right_r.y + 10, right_r.w - 24, 26),
            &if hot_ok {
                format!("Nozzle {:.0}°C (Ready)", self.snap.extruder_temp)
            } else {
                format!("Nozzle {:.0}°C (<170°C Lock)", self.snap.extruder_temp)
            },
            if hot_ok { t.success } else { t.card_alt_bg },
            if hot_ok { 0xffff_ffff } else { t.warning },
        );

        for (ei, mm) in [10.0f32, 25.0, 50.0].into_iter().enumerate() {
            let er = Rect::new(right_r.x + 12 + (ei as i32) * 82, right_r.y + 42, 78, 34);
            let active = (self.extrude_mm - mm).abs() < 0.1;
            draw_button(
                c,
                er,
                &format!("{mm:.0}mm"),
                1,
                if active { t.btn_active } else { t.btn_bg },
                if active { 0xffff_ffff } else { t.text },
                Some(t.border),
            );
            self.hit_map.push(er, UiAction::SetExtrudeMm(mm));
        }

        let ret_r = Rect::new(right_r.x + 12, right_r.y + 82, 118, 40);
        let ext_r = Rect::new(right_r.x + 138, right_r.y + 82, 118, 40);
        draw_button(c, ret_r, "Retract", 1, t.btn_bg, t.text, Some(t.border));
        draw_button(c, ext_r, "Extrude", 1, t.btn_bg, t.text, Some(t.border));
        self.hit_map.push(ret_r, UiAction::ExtrudeMove { sign: -1.0 });
        self.hit_map.push(ext_r, UiAction::ExtrudeMove { sign: 1.0 });

        let ld_r = Rect::new(right_r.x + 12, right_r.y + 128, 118, 40);
        let un_r = Rect::new(right_r.x + 138, right_r.y + 128, 118, 40);
        draw_button(c, ld_r, "Load", 1, t.btn_bg, t.text, Some(t.border));
        draw_button(c, un_r, "Unload", 1, t.btn_bg, t.text, Some(t.border));
        self.hit_map.push(ld_r, UiAction::LoadFilament { slot: None });
        self.hit_map.push(un_r, UiAction::UnloadFilament);

        let cals = [
            ("Noz Clean", "NOZZLE_CLEAR"),
            ("Bed Mesh", "BED_MESH_CALIBRATE"),
            ("Shaper", "INPUTSHAPER"),
            ("Screws Tilt", "SCREWS_TILT_CALCULATE"),
        ];
        for (ci, (lbl, gcode)) in cals.into_iter().enumerate() {
            let col = (ci % 2) as i32;
            let row = (ci / 2) as i32;
            let cr = Rect::new(
                right_r.x + 12 + col * 126,
                right_r.y + 178 + row * 46,
                118,
                40,
            );
            draw_button(c, cr, lbl, 1, t.card_alt_bg, t.text, Some(t.border));
            self.hit_map.push(
                cr,
                UiAction::SendCommand(UiCommand::RunGcode {
                    script: gcode.to_string(),
                }),
            );
        }

        let (cur_mat, cur_temp, _) = self.rear_spool_display();
        let cur_fam = canonical_material_family(&cur_mat);
        if !self.snap.cfs_connected {
            for (mi, &(m_name, _, _)) in SPOOL_MATERIALS.iter().enumerate() {
                let mr = Rect::new(right_r.x + 12 + (mi as i32) * 62, right_r.y + 274, 58, 30);
                let sel = m_name == cur_fam;
                draw_card(
                    c,
                    mr,
                    6,
                    if sel { t.btn_active } else { t.btn_bg },
                    t.border,
                );
                c.draw_text_ellipsis_sized(
                    mr,
                    FontSize::Sm,
                    if sel { 0xffff_ffff } else { t.text },
                    TextAlign::Center,
                    m_name,
                );
                self.hit_map.push(mr, UiAction::SetSpoolMaterial(m_name));
            }
        } else {
            let fil_label = if self.snap.active_slot.is_empty() {
                if self.snap.filament_detected {
                    format!("Rear Spool: {cur_mat} {cur_temp}°C (OK)")
                } else {
                    format!("CFS Unloaded · E: {cur_mat} {cur_temp}°C")
                }
            } else {
                format!(
                    "CFS Slot {}: {}",
                    self.snap.active_slot,
                    if self.snap.filament_detected { "OK" } else { "Empty" }
                )
            };
            let b_r = Rect::new(right_r.x + 12, right_r.y + 274, right_r.w - 24, 30);
            draw_badge(
                c,
                b_r,
                &fil_label,
                if self.snap.filament_detected { t.card_alt_bg } else { t.warning },
                if self.snap.filament_detected { t.text } else { 0xff0f_172a },
            );
            self.hit_map.push(b_r, UiAction::CycleSpoolMaterial);
        }

        let stage_box = Rect::new(right_r.x + 12, right_r.y + 312, right_r.w - 24, 44);
        draw_card(c, stage_box, 8, t.card_alt_bg, t.border);
        let sens = if self.snap.filament_detected {
            "Sensor: OK"
        } else {
            "Sensor: Empty"
        };
        let stage_txt = if self.snap.display_message.is_empty() {
            format!("{sens} · {cur_mat} {cur_temp}°C")
        } else {
            format!("{sens} · {}", self.snap.display_message)
        };
        c.draw_text_ellipsis_sized(
            Rect::new(stage_box.x + 8, stage_box.y, stage_box.w - 16, stage_box.h),
            FontSize::Sm,
            if !self.snap.display_message.is_empty() {
                t.accent
            } else if !self.snap.filament_detected {
                t.warning
            } else {
                t.text_muted
            },
            TextAlign::Left,
            &stage_txt,
        );
    }

    fn render_files(&mut self, c: &mut Canvas, area: Rect, t: &Theme, thumbs: &mut ThumbCache) {
        let bar = Rect::new(area.x, area.y, area.w, 44);
        draw_card(c, bar, 10, t.card_bg, t.border);
        let pages = (self.files.len().saturating_sub(1) / 6) + 1;
        c.draw_text_ellipsis(
            Rect::new(bar.x + 12, bar.y + 4, 210, 36),
            1,
            t.text,
            TextAlign::Left,
            &format!("Files ({}) Pg {}/{}", self.files.len(), self.file_page + 1, pages),
        );

        let sort_r = Rect::new(bar.x + 230, bar.y + 4, 130, 36);
        let ref_r = Rect::new(bar.x + 368, bar.y + 4, 104, 36);
        let prev_r = Rect::new(bar.x + 480, bar.y + 4, 98, 36);
        let next_r = Rect::new(bar.x + 584, bar.y + 4, 98, 36);

        draw_button(
            c,
            sort_r,
            match self.file_sort {
                FileSort::Recent => "Sort: Recent",
                FileSort::Name => "Sort: Name",
            },
            1,
            t.btn_bg,
            t.text,
            Some(t.border),
        );
        draw_button(c, ref_r, "Refresh", 1, t.btn_bg, t.text, Some(t.border));
        draw_button(c, prev_r, "< Prev", 1, t.btn_bg, t.text, Some(t.border));
        draw_button(c, next_r, "Next >", 1, t.btn_bg, t.text, Some(t.border));

        self.hit_map.push(sort_r, UiAction::ToggleFileSort);
        self.hit_map.push(ref_r, UiAction::RefreshFiles);
        self.hit_map.push(prev_r, UiAction::FilesPage(-1));
        self.hit_map.push(next_r, UiAction::FilesPage(1));

        if self.files.is_empty() {
            let empty_r = Rect::new(area.x, area.y + 56, area.w, area.h - 56);
            draw_card(c, empty_r, 12, t.card_bg, t.border);
            c.draw_text_ellipsis(
                empty_r,
                1,
                t.text_muted,
                TextAlign::Center,
                "No G-code files found",
            );
            return;
        }

        let start = self.file_page * 6;
        let cw = 224;
        let ch = 176;
        for slot in 0..6usize {
            let idx = start + slot;
            if idx >= self.files.len() {
                break;
            }
            let col = (slot % 3) as i32;
            let row = (slot / 3) as i32;
            let cr = Rect::new(area.x + col * (cw + 10), area.y + 54 + row * (ch + 10), cw, ch);
            let f = self.files[idx].clone();
            let mismatch = self.check_file_material_mismatch(&f);
            let file_mat = parse_slicer_material_list(&f.filament_type)
                .into_iter()
                .next()
                .unwrap_or_default();
            draw_card(
                c,
                cr,
                10,
                t.card_bg,
                if mismatch.is_some() { t.warning } else { t.border },
            );

            let thumb_r = Rect::new(cr.x + 8, cr.y + 8, cw - 16, 102);
            draw_card(c, thumb_r, 8, t.card_alt_bg, t.border);
            if !f.thumb_rel_path.is_empty() {
                if let Some(img) = thumbs.get_or_load(&f.thumb_rel_path, 200, 96) {
                    c.blit_fit(img, thumb_r);
                } else {
                    c.draw_text_ellipsis(thumb_r, 1, t.text_muted, TextAlign::Center, "GCODE");
                }
            } else {
                c.draw_text_ellipsis(thumb_r, 1, t.text_muted, TextAlign::Center, "GCODE");
            }
            if !file_mat.is_empty() {
                let badge_txt = if mismatch.is_some() {
                    format!("! {file_mat}")
                } else {
                    file_mat.clone()
                };
                draw_badge(
                    c,
                    Rect::new(thumb_r.x + thumb_r.w - 68, thumb_r.y + 4, 64, 22),
                    &badge_txt,
                    if mismatch.is_some() { t.warning } else { t.card_bg },
                    if mismatch.is_some() { 0xff0f_172a } else { t.text },
                );
            }

            c.draw_text_ellipsis(
                Rect::new(cr.x + 8, cr.y + 116, cw - 16, 24),
                1,
                t.text,
                TextAlign::Left,
                &f.path,
            );
            let meta_line = if let Some(ref mm) = mismatch {
                format!(
                    "! {} != {}  {:.0}/{:.0}°",
                    mm.file_material,
                    mm.slot_material,
                    f.first_layer_extruder_temp,
                    f.first_layer_bed_temp
                )
            } else if !file_mat.is_empty() {
                format!(
                    "{} · {}  {:.0}/{:.0}°",
                    file_mat,
                    format_duration(f.estimated_time_s),
                    f.first_layer_extruder_temp,
                    f.first_layer_bed_temp
                )
            } else {
                format!(
                    "{}  {:.0}/{:.0}°",
                    format_duration(f.estimated_time_s),
                    f.first_layer_extruder_temp,
                    f.first_layer_bed_temp
                )
            };
            c.draw_text_ellipsis_sized(
                Rect::new(cr.x + 8, cr.y + 144, cw - 16, 22),
                FontSize::Sm,
                if mismatch.is_some() { t.warning } else { t.text_muted },
                TextAlign::Left,
                &meta_line,
            );
            self.hit_map.push(cr, UiAction::SelectFile(idx));
        }
    }

    fn render_print_preview(
        &mut self,
        c: &mut Canvas,
        area: Rect,
        idx: usize,
        t: &Theme,
        thumbs: &mut ThumbCache,
    ) {
        let Some(f) = self.files.get(idx).cloned() else {
            self.screen = Screen::Files;
            return;
        };

        let left_r = Rect::new(area.x, area.y, 282, area.h);
        draw_card(c, left_r, 12, t.card_bg, t.border);
        let thumb_r = Rect::new(left_r.x + 12, left_r.y + 12, 258, 224);
        draw_card(c, thumb_r, 8, t.card_alt_bg, t.border);
        if !f.thumb_rel_path.is_empty() {
            if let Some(img) = thumbs.get_or_load(&f.thumb_rel_path, 250, 216) {
                c.blit_fit(img, thumb_r);
            }
        }
        c.draw_text_ellipsis(
            Rect::new(left_r.x + 12, left_r.y + 246, 258, 26),
            1,
            t.text,
            TextAlign::Left,
            &f.path,
        );
        let mismatch = self.check_file_material_mismatch(&f);
        let file_mat = parse_slicer_material_list(&f.filament_type)
            .into_iter()
            .next()
            .unwrap_or_default();
        let mat_line = if let Some(ref mm) = mismatch {
            format!("Material: {} (Slot {}: {})", mm.file_material, mm.slot, mm.slot_material)
        } else if !file_mat.is_empty() {
            format!("Material: {file_mat}")
        } else {
            "Material: (not set in file)".to_string()
        };
        let mb = (f.size_bytes as f32) / (1024.0 * 1024.0);
        let lines = [
            (format!("Time: {}", format_duration(f.estimated_time_s)), t.text_muted),
            (format!("Layers: {}   Size: {:.1} MB", f.layer_count, mb), t.text_muted),
            (format!("Filament: {:.2} m", f.filament_total_mm / 1000.0), t.text_muted),
            (
                format!(
                    "1st Layer: {:.0}°C / {:.0}°C",
                    f.first_layer_extruder_temp, f.first_layer_bed_temp
                ),
                t.text_muted,
            ),
            (
                mat_line,
                if mismatch.is_some() { t.warning } else { t.text_muted },
            ),
        ];
        for (li, (line, col)) in lines.iter().enumerate() {
            c.draw_text_ellipsis_sized(
                Rect::new(left_r.x + 12, left_r.y + 276 + (li as i32) * 26, 258, 22),
                FontSize::Sm,
                *col,
                TextAlign::Left,
                line,
            );
        }

        let right_r = Rect::new(area.x + 292, area.y, 400, area.h);
        draw_card(c, right_r, 12, t.card_bg, t.border);
        c.draw_text(
            right_r.x + 14,
            right_r.y + 14,
            1,
            t.text,
            "Pre-Print Options",
        );

        let toggles = [
            (0, "Skip Bed Mesh", self.preview_flags.disable_bed_mesh),
            (1, "Skip QGL", self.preview_flags.disable_qgl),
            (2, "Skip Z-Tilt", self.preview_flags.disable_z_tilt),
            (3, "Skip Noz Clean", self.preview_flags.disable_nozzle_clean),
            (4, "Skip Purge Line", self.preview_flags.disable_purge_line),
            (5, "No Timelapse", self.preview_flags.disable_timelapse),
        ];
        for (ti, lbl, on) in toggles {
            let col = (ti % 2) as i32;
            let row = (ti / 2) as i32;
            let tr = Rect::new(right_r.x + 12 + col * 190, right_r.y + 50 + row * 68, 182, 54);
            draw_button(
                c,
                tr,
                lbl,
                1,
                if on { t.btn_active } else { t.btn_bg },
                if on { 0xffff_ffff } else { t.text },
                Some(t.border),
            );
            self.hit_map.push(tr, UiAction::TogglePreviewFlag(ti));
        }

        let print_busy = matches!(
            self.snap.print_state,
            PrintState::Printing | PrintState::Paused
        );
        if print_busy {
            draw_badge(
                c,
                Rect::new(right_r.x + 12, right_r.y + 278, 376, 36),
                "Active print running — cancel before starting",
                t.warning,
                0xff0f_172a,
            );
        } else if let Some(ref mm) = mismatch {
            draw_badge(
                c,
                Rect::new(right_r.x + 12, right_r.y + 278, 376, 36),
                &format!(
                    "MISMATCH: File {} != Slot {} {}",
                    mm.file_material, mm.slot, mm.slot_material
                ),
                t.warning,
                0xff0f_172a,
            );
        } else if !self.snap.cfs_connected && !self.snap.filament_detected {
            draw_badge(
                c,
                Rect::new(right_r.x + 12, right_r.y + 278, 376, 36),
                "No filament detected at sensor",
                t.warning,
                0xff0f_172a,
            );
        }

        let back_r = Rect::new(right_r.x + 12, right_r.y + 346, 110, 58);
        let del_r = Rect::new(right_r.x + 130, right_r.y + 346, 108, 58);
        let start_r = Rect::new(right_r.x + 246, right_r.y + 346, 142, 58);
        draw_button(c, back_r, "Back", 1, t.btn_bg, t.text, Some(t.border));
        draw_button(c, del_r, "Delete", 1, t.danger, 0xffff_ffff, None);
        let (start_lbl, start_bg, start_fg) = if print_busy {
            ("Print Busy", t.card_alt_bg, t.text_muted)
        } else if mismatch.is_some() {
            ("Start (!)", t.warning, 0xff0f_172a)
        } else {
            ("Start Print", t.success, 0xffff_ffff)
        };
        draw_button(
            c,
            start_r,
            start_lbl,
            1,
            start_bg,
            start_fg,
            if print_busy { Some(t.border) } else { None },
        );
        self.hit_map.push(back_r, UiAction::OpenScreen(Screen::Files));
        self.hit_map.push(del_r, UiAction::RequestDeleteFile(idx));
        self.hit_map.push(start_r, UiAction::StartPreviewPrint(idx));
    }

    fn render_tune(&mut self, c: &mut Canvas, area: Rect, t: &Theme) {
        // Z-Offset card
        let zr = Rect::new(area.x, area.y, area.w, 108);
        draw_card(c, zr, 12, t.card_bg, t.border);
        c.draw_text(zr.x + 14, zr.y + 12, 1, t.text_muted, "Z-Offset Baby Step");
        c.draw_text_ellipsis(
            Rect::new(zr.x + 420, zr.y + 8, 256, 32),
            2,
            t.accent,
            TextAlign::Right,
            &format!("{:+.3} mm", self.snap.z_offset),
        );
        let z_btns = [
            ("-0.05", "SET_GCODE_OFFSET Z_ADJUST=-0.05 MOVE=1", t.btn_bg, t.text),
            ("-0.01", "SET_GCODE_OFFSET Z_ADJUST=-0.01 MOVE=1", t.btn_bg, t.text),
            ("+0.01", "SET_GCODE_OFFSET Z_ADJUST=0.01 MOVE=1", t.btn_bg, t.text),
            ("+0.05", "SET_GCODE_OFFSET Z_ADJUST=0.05 MOVE=1", t.btn_bg, t.text),
            ("Save Z", "SAVE_CONFIG", t.success, 0xffff_ffff),
        ];
        for (zi, (lbl, gcode, bg, fg)) in z_btns.into_iter().enumerate() {
            let br = Rect::new(zr.x + 12 + (zi as i32) * 134, zr.y + 50, 128, 46);
            draw_button(c, br, lbl, 1, bg, fg, Some(t.border));
            self.hit_map.push(
                br,
                UiAction::SendCommand(UiCommand::RunGcode {
                    script: gcode.to_string(),
                }),
            );
        }

        // Speed & Flow side by side
        let sp_r = Rect::new(area.x, area.y + 118, 341, 114);
        let fl_r = Rect::new(area.x + 351, area.y + 118, 341, 114);
        for (card_r, label, cmd_prefix, cur_pct) in [
            (sp_r, "Speed %", "M220", (self.snap.speed_factor * 100.0).round() as i32),
            (fl_r, "Flow %", "M221", (self.snap.extrude_factor * 100.0).round() as i32),
        ] {
            draw_card(c, card_r, 12, t.card_bg, t.border);
            c.draw_text(card_r.x + 12, card_r.y + 12, 1, t.text_muted, label);
            c.draw_text_ellipsis(
                Rect::new(card_r.x + 180, card_r.y + 8, 148, 34),
                2,
                t.text,
                TextAlign::Right,
                &format!("{cur_pct}%"),
            );
            for (bi, (lbl, target_pct)) in [
                ("-10%", (cur_pct - 10).clamp(10, 200)),
                ("-5%", (cur_pct - 5).clamp(10, 200)),
                ("100%", 100),
                ("+5%", (cur_pct + 5).clamp(10, 200)),
                ("+10%", (cur_pct + 10).clamp(10, 200)),
            ]
            .into_iter()
            .enumerate()
            {
                let br = Rect::new(card_r.x + 10 + (bi as i32) * 65, card_r.y + 54, 60, 46);
                draw_button(c, br, lbl, 1, t.btn_bg, t.text, Some(t.border));
                self.hit_map.push(
                    br,
                    UiAction::SendCommand(UiCommand::RunGcode {
                        script: format!("{cmd_prefix} S{target_pct}"),
                    }),
                );
            }
        }

        // Silent mode toggle card
        let sm_r = Rect::new(area.x, area.y + 242, area.w, 60);
        draw_card(c, sm_r, 12, t.card_bg, t.border);
        c.draw_text_ellipsis(
            Rect::new(sm_r.x + 14, sm_r.y + 8, 560, 44),
            1,
            t.text,
            TextAlign::Left,
            "Silent Mode (50% speed, max 2500 accel)",
        );
        draw_toggle(c, Rect::new(sm_r.x + 610, sm_r.y + 12, 68, 36), self.silent_mode, t);
        self.hit_map.push(sm_r, UiAction::ToggleSilentMode);

        // Quick Heater / Fan row + Done
        let qb_r = Rect::new(area.x, area.y + 312, area.w, 108);
        draw_card(c, qb_r, 12, t.card_bg, t.border);
        let items = [
            (
                "Noz -5",
                UiAction::NudgeHeater {
                    heater: "extruder",
                    delta: -5.0,
                },
                t.btn_bg,
                t.text,
            ),
            (
                "Noz +5",
                UiAction::NudgeHeater {
                    heater: "extruder",
                    delta: 5.0,
                },
                t.btn_bg,
                t.text,
            ),
            (
                "Bed -5",
                UiAction::NudgeHeater {
                    heater: "heater_bed",
                    delta: -5.0,
                },
                t.btn_bg,
                t.text,
            ),
            (
                "Bed +5",
                UiAction::NudgeHeater {
                    heater: "heater_bed",
                    delta: 5.0,
                },
                t.btn_bg,
                t.text,
            ),
            (
                "Done",
                UiAction::OpenScreen(Screen::Home),
                t.btn_active,
                0xffff_ffff,
            ),
        ];
        for (ii, (lbl, act, bg, fg)) in items.into_iter().enumerate() {
            let br = Rect::new(qb_r.x + 12 + (ii as i32) * 134, qb_r.y + 32, 128, 56);
            draw_button(c, br, lbl, 1, bg, fg, Some(t.border));
            self.hit_map.push(br, act);
        }
        c.draw_text(
            qb_r.x + 14,
            qb_r.y + 8,
            1,
            t.text_muted,
            &format!(
                "Nozzle {:.0}°/{:.0}°   Bed {:.0}°/{:.0}°   Fan {:.0}%",
                self.snap.extruder_temp,
                self.snap.extruder_target,
                self.snap.bed_temp,
                self.snap.bed_target,
                self.snap.part_fan * 100.0
            ),
        );
    }

    fn render_hardware(&mut self, c: &mut Canvas, area: Rect, t: &Theme) {
        // Top CFS / Rear Spool box
        let cfs_box = Rect::new(area.x, area.y, area.w, 200);
        draw_card(c, cfs_box, 12, t.card_bg, t.border);
        let rear_unload = self.is_rear_spool_unload();
        let (mat_name, mat_temp, mat_color) = self.rear_spool_display();
        let mat_fam = canonical_material_family(&mat_name);
        if self.snap.cfs_connected {
            let cfs_title = format!(
                "CFS Filament (Online)  Active: {}",
                if self.snap.active_slot.is_empty() {
                    "None"
                } else {
                    &self.snap.active_slot
                }
            );
            c.draw_text(cfs_box.x + 12, cfs_box.y + 12, 1, t.text, &cfs_title);
        } else {
            c.draw_text(cfs_box.x + 12, cfs_box.y + 12, 1, t.text, "Rear Spool (No CFS)");
            for (mi, &(m_lbl, _, _)) in SPOOL_MATERIALS.iter().enumerate() {
                let pr = Rect::new(cfs_box.x + 196 + (mi as i32) * 66, cfs_box.y + 7, 60, 30);
                let sel = m_lbl == mat_fam;
                draw_card(
                    c,
                    pr,
                    6,
                    if sel { t.btn_active } else { t.btn_bg },
                    t.border,
                );
                c.draw_text_ellipsis_sized(
                    pr,
                    FontSize::Sm,
                    if sel { 0xffff_ffff } else { t.text },
                    TextAlign::Center,
                    m_lbl,
                );
                self.hit_map.push(pr, UiAction::SetSpoolMaterial(m_lbl));
            }
        }
        let unload_r = Rect::new(cfs_box.x + cfs_box.w - 142, cfs_box.y + 6, 130, 34);
        draw_button(
            c,
            unload_r,
            if rear_unload { "Unload Spool" } else { "Unload CFS" },
            1,
            t.btn_bg,
            t.text,
            Some(t.border),
        );
        self.hit_map.push(unload_r, UiAction::UnloadFilament);

        let default_slots = ["A", "B", "C", "D", "E"];
        for idx in 0..5usize {
            let slot_r = Rect::new(cfs_box.x + 10 + (idx as i32) * 135, cfs_box.y + 46, 129, 144);
            let slot = self.snap.cfs_slots.get(idx).cloned().unwrap_or(CfsSlotInfo {
                name: default_slots[idx].to_string(),
                material: "Empty".to_string(),
                color_rgb: 0x334155,
                loaded: false,
                remaining_pct: 0,
                temp_c: 0.0,
                humidity_pct: 0,
            });
            let active = !self.snap.active_slot.is_empty()
                && self.snap.active_slot.eq_ignore_ascii_case(&slot.name);
            let is_external = slot.name == "E";
            let highlight = if is_external {
                active || (!self.snap.cfs_connected && self.snap.filament_detected)
            } else {
                self.snap.cfs_connected && active
            };
            draw_card(
                c,
                slot_r,
                8,
                t.card_alt_bg,
                if highlight { t.success } else { t.border },
            );
            let swatch = if is_external && slot.color_rgb == 0 {
                mat_color
            } else {
                0xff00_0000 | slot.color_rgb
            };
            c.fill_rounded_rect(
                Rect::new(slot_r.x + 8, slot_r.y + 8, 38, 18),
                4,
                swatch,
            );
            c.draw_text(
                slot_r.x + 54,
                slot_r.y + 8,
                1,
                t.text,
                &format!("Slot {}", slot.name),
            );
            let ext_mat_txt = format!("{mat_name} · {mat_temp}°C");
            let mat_lbl = if is_external {
                ext_mat_txt.as_str()
            } else if slot.material.is_empty() {
                "Empty"
            } else {
                slot.material.as_str()
            };
            c.draw_text_ellipsis_sized(
                Rect::new(slot_r.x + 8, slot_r.y + 34, 113, 20),
                if is_external { FontSize::Sm } else { FontSize::Md },
                if slot.material.is_empty() && !is_external {
                    t.text_muted
                } else {
                    t.text
                },
                TextAlign::Left,
                mat_lbl,
            );
            if is_external {
                self.hit_map.push(
                    Rect::new(slot_r.x + 4, slot_r.y + 30, 121, 52),
                    UiAction::CycleSpoolMaterial,
                );
            }
            let sub_line = if is_external {
                if self.snap.filament_detected {
                    "Sensor: OK".to_string()
                } else {
                    "Sensor: Empty".to_string()
                }
            } else if self.snap.cfs_connected {
                format!("{:.0}°C  {}%", slot.temp_c, slot.humidity_pct)
            } else {
                "No CFS Hub".to_string()
            };
            c.draw_text_ellipsis_sized(
                Rect::new(slot_r.x + 8, slot_r.y + 56, 113, 20),
                FontSize::Sm,
                if is_external {
                    if self.snap.filament_detected { t.success } else { t.warning }
                } else {
                    t.text_muted
                },
                TextAlign::Left,
                &sub_line,
            );
            let l_r = Rect::new(slot_r.x + 8, slot_r.y + 94, 113, 40);
            if !is_external {
                if self.snap.cfs_connected {
                    draw_button(
                        c,
                        l_r,
                        if active { "Active" } else { "Load" },
                        1,
                        if active { t.success } else { t.btn_bg },
                        if active { 0xffff_ffff } else { t.text },
                        Some(t.border),
                    );
                    self.hit_map.push(
                        l_r,
                        UiAction::LoadFilament {
                            slot: Some(slot.name.clone()),
                        },
                    );
                } else {
                    draw_badge(
                        c,
                        Rect::new(slot_r.x + 8, slot_r.y + 98, 113, 30),
                        "No CFS",
                        t.card_bg,
                        t.text_muted,
                    );
                }
            } else {
                let loaded_ext = self.snap.filament_detected && (!self.snap.cfs_connected || active);
                let btn_bg = if loaded_ext {
                    t.success
                } else if !self.snap.cfs_connected {
                    t.btn_active
                } else {
                    t.btn_bg
                };
                let btn_fg = if loaded_ext || !self.snap.cfs_connected {
                    0xffff_ffff
                } else {
                    t.text
                };
                draw_button(
                    c,
                    l_r,
                    "Load Spool",
                    1,
                    btn_bg,
                    btn_fg,
                    Some(t.border),
                );
                self.hit_map.push(
                    l_r,
                    UiAction::LoadFilament {
                        slot: Some("E".to_string()),
                    },
                );
            }
        }

        // Bottom Closed-loop FOC Motor Health
        let mot_box = Rect::new(area.x, area.y + 208, area.w, 212);
        draw_card(c, mot_box, 12, t.card_bg, t.border);
        c.draw_text(
            mot_box.x + 12,
            mot_box.y + 10,
            1,
            t.text,
            "Closed-Loop FOC Motors (k2_motor_bus)",
        );
        for i in 0..5usize {
            let mr = Rect::new(mot_box.x + 10 + (i as i32) * 135, mot_box.y + 36, 129, 134);
            draw_card(c, mr, 8, t.card_alt_bg, t.border);
            if let Some(m) = self.snap.motors.get(i) {
                c.draw_text(
                    mr.x + 10,
                    mr.y + 8,
                    1,
                    t.text,
                    &m.axis.to_ascii_uppercase(),
                );
                draw_badge(
                    c,
                    Rect::new(mr.x + 48, mr.y + 6, 72, 20),
                    if m.online { "ON" } else { "OFF" },
                    if m.online { t.success } else { t.danger },
                    0xffff_ffff,
                );
                c.draw_text_ellipsis_sized(
                    Rect::new(mr.x + 8, mr.y + 34, 113, 20),
                    FontSize::Sm,
                    t.text,
                    TextAlign::Left,
                    &format!("T: {:.1}°C", m.temp_c),
                );
                c.draw_text_ellipsis_sized(
                    Rect::new(mr.x + 8, mr.y + 58, 113, 20),
                    FontSize::Sm,
                    t.text_muted,
                    TextAlign::Left,
                    &format!("Iq: {}mA", m.iq_ma),
                );
                c.draw_text_ellipsis_sized(
                    Rect::new(mr.x + 8, mr.y + 82, 113, 20),
                    FontSize::Sm,
                    t.text_muted,
                    TextAlign::Left,
                    &format!("Id: {}mA", m.id_ma),
                );
                draw_badge(
                    c,
                    Rect::new(mr.x + 8, mr.y + 104, 113, 22),
                    &format!("Fault {}", m.fault_code),
                    if m.fault_code == 0 { t.card_bg } else { t.danger },
                    if m.fault_code == 0 { t.success } else { 0xffff_ffff },
                );
            } else {
                c.draw_text_ellipsis(mr, 1, t.text_muted, TextAlign::Center, "No Data");
            }
        }

        let sys_txt = format!(
            "Host: {}   CPU: {:.1}°C   RAM: {} / {} MB",
            self.snap.hostname,
            self.snap.cpu_temp_c,
            self.snap.mem_used_kb / 1024,
            self.snap.mem_total_kb / 1024
        );
        let mot_sys_r = Rect::new(mot_box.x + 12, mot_box.y + 178, mot_box.w - 24, 24);
        c.draw_text_ellipsis_sized(
            mot_sys_r,
            FontSize::Sm,
            t.text_muted,
            TextAlign::Left,
            &sys_txt,
        );
    }

    fn render_settings(&mut self, c: &mut Canvas, area: Rect, t: &Theme) {
        let left_r = Rect::new(area.x, area.y, 340, area.h);
        draw_card(c, left_r, 12, t.card_bg, t.border);

        c.draw_text(left_r.x + 12, left_r.y + 10, 1, t.text_muted, "Brightness");
        for (bi, pct) in [20u8, 40, 60, 80, 100].into_iter().enumerate() {
            let br = Rect::new(left_r.x + 12 + (bi as i32) * 64, left_r.y + 34, 58, 40);
            let act = self.settings.brightness_pct == pct;
            draw_button(
                c,
                br,
                &format!("{pct}%"),
                1,
                if act { t.btn_active } else { t.btn_bg },
                if act { 0xffff_ffff } else { t.text },
                Some(t.border),
            );
            self.hit_map.push(br, UiAction::SetBrightness(pct));
        }

        c.draw_text(left_r.x + 12, left_r.y + 82, 1, t.text_muted, "Dim After");
        for (di, (lbl, sec)) in [("Off", 0u32), ("60s", 60), ("120s", 120), ("300s", 300)]
            .into_iter()
            .enumerate()
        {
            let dr = Rect::new(left_r.x + 12 + (di as i32) * 80, left_r.y + 104, 74, 40);
            let act = self.settings.dim_sec == sec;
            draw_button(
                c,
                dr,
                lbl,
                1,
                if act { t.btn_active } else { t.btn_bg },
                if act { 0xffff_ffff } else { t.text },
                Some(t.border),
            );
            self.hit_map.push(dr, UiAction::SetDimSec(sec));
        }

        c.draw_text(left_r.x + 12, left_r.y + 152, 1, t.text_muted, "Sleep After");
        for (si, (lbl, sec)) in [("Off", 0u32), ("120s", 120), ("300s", 300), ("600s", 600)]
            .into_iter()
            .enumerate()
        {
            let sr = Rect::new(left_r.x + 12 + (si as i32) * 80, left_r.y + 174, 74, 40);
            let act = self.settings.sleep_sec == sec;
            draw_button(
                c,
                sr,
                lbl,
                1,
                if act { t.btn_active } else { t.btn_bg },
                if act { 0xffff_ffff } else { t.text },
                Some(t.border),
            );
            self.hit_map.push(sr, UiAction::SetSleepSec(sec));
        }

        let toggles = [
            (
                "Sleep While Printing",
                self.settings.sleep_while_printing,
                UiAction::ToggleSleepWhilePrinting,
            ),
            ("Dark Theme", self.settings.dark_mode, UiAction::ToggleDarkMode),
            (
                "Confirm E-Stop",
                self.settings.estop_confirm,
                UiAction::ToggleEstopConfirm,
            ),
        ];
        for (ti, (lbl, on, act)) in toggles.into_iter().enumerate() {
            let tr = Rect::new(left_r.x + 12, left_r.y + 224 + (ti as i32) * 46, 316, 40);
            draw_card(c, tr, 8, t.card_alt_bg, t.border);
            c.draw_text_ellipsis(
                Rect::new(tr.x + 10, tr.y + 4, 236, 32),
                1,
                t.text,
                TextAlign::Left,
                lbl,
            );
            draw_toggle(c, Rect::new(tr.x + 250, tr.y + 4, 58, 32), on, t);
            self.hit_map.push(tr, act);
        }

        let slp_now = Rect::new(left_r.x + 12, left_r.y + 366, 152, 44);
        let wifi_r = Rect::new(left_r.x + 176, left_r.y + 366, 152, 44);
        draw_button(c, slp_now, "Sleep Now", 1, t.btn_bg, t.text, Some(t.border));
        draw_button(c, wifi_r, "Wi-Fi Setup", 1, t.btn_active, 0xffff_ffff, None);
        self.hit_map.push(slp_now, UiAction::SleepNow);
        self.hit_map.push(wifi_r, UiAction::OpenScreen(Screen::Wifi));

        // Right Services & Power
        let right_r = Rect::new(area.x + 350, area.y, 342, area.h);
        draw_card(c, right_r, 12, t.card_bg, t.border);
        c.draw_text(
            right_r.x + 12,
            right_r.y + 12,
            1,
            t.text_muted,
            "System Services",
        );

        for (si, svc) in self.snap.services.iter().take(5).enumerate() {
            let sr = Rect::new(right_r.x + 12, right_r.y + 38 + (si as i32) * 48, 318, 42);
            draw_card(c, sr, 8, t.card_alt_bg, t.border);
            c.draw_text_ellipsis(
                Rect::new(sr.x + 10, sr.y + 4, 154, 34),
                1,
                t.text,
                TextAlign::Left,
                &svc.name,
            );
            draw_badge(
                c,
                Rect::new(sr.x + 168, sr.y + 9, 48, 24),
                if svc.active { "UP" } else { "DOWN" },
                if svc.active { t.success } else { t.danger },
                0xffff_ffff,
            );
            let rb = Rect::new(sr.x + 222, sr.y + 5, 88, 32);
            draw_button(c, rb, "Restart", 1, t.btn_bg, t.text, Some(t.border));
            self.hit_map.push(
                rb,
                UiAction::SendCommand(UiCommand::ServiceAction {
                    service: svc.name.clone(),
                    action: "restart".to_string(),
                }),
            );
        }

        let pw_btns = [
            ("FW Restart", t.btn_bg, t.text, PendingConfirm::FirmwareRestart),
            ("Klip Restart", t.btn_bg, t.text, PendingConfirm::KlipperRestart),
            ("Reboot OS", t.warning, 0xff0f_172a, PendingConfirm::HostPower("reboot")),
            ("Shutdown", t.danger, 0xffff_ffff, PendingConfirm::HostPower("shutdown")),
        ];
        for (pi, (lbl, bg, fg, confirm)) in pw_btns.into_iter().enumerate() {
            let col = (pi % 2) as i32;
            let row = (pi / 2) as i32;
            let pr = Rect::new(
                right_r.x + 12 + col * 163,
                right_r.y + 302 + row * 56,
                155,
                48,
            );
            draw_button(c, pr, lbl, 1, bg, fg, Some(t.border));
            self.hit_map.push(pr, UiAction::RequestConfirm(confirm));
        }
    }

    fn render_wifi(&mut self, c: &mut Canvas, area: Rect, t: &Theme) {
        let top = Rect::new(area.x, area.y, area.w, 84);
        draw_card(c, top, 12, t.card_bg, t.border);
        let st_line = format!(
            "State: {}  SSID: {}",
            if self.wifi_status.state.is_empty() {
                "DISCONNECTED"
            } else {
                &self.wifi_status.state
            },
            if self.wifi_status.ssid.is_empty() {
                "None"
            } else {
                &self.wifi_status.ssid
            }
        );
        let ip_line = format!(
            "{} | {} MHz | {} dBm",
            if self.wifi_status.ip_address.is_empty() {
                "-"
            } else {
                &self.wifi_status.ip_address
            },
            self.wifi_status.freq_mhz,
            self.wifi_status
                .signal_dbm
                .map(|v| v.to_string())
                .unwrap_or_else(|| "-".to_string())
        );
        c.draw_text_ellipsis(
            Rect::new(top.x + 12, top.y + 10, 348, 28),
            1,
            t.text,
            TextAlign::Left,
            &st_line,
        );
        c.draw_text_ellipsis(
            Rect::new(top.x + 12, top.y + 44, 348, 28),
            1,
            t.text_muted,
            TextAlign::Left,
            &ip_line,
        );

        let scan_r = Rect::new(top.x + 362, top.y + 20, 102, 44);
        let disc_r = Rect::new(top.x + 472, top.y + 20, 114, 44);
        let back_r = Rect::new(top.x + 594, top.y + 20, 86, 44);
        draw_button(
            c,
            scan_r,
            if self.wifi_scanning { "Scan..." } else { "Scan" },
            1,
            t.btn_active,
            0xffff_ffff,
            None,
        );
        draw_button(c, disc_r, "Disconnect", 1, t.btn_bg, t.text, Some(t.border));
        draw_button(c, back_r, "Back", 1, t.btn_bg, t.text, Some(t.border));
        self.hit_map.push(scan_r, UiAction::WifiScan);
        self.hit_map.push(disc_r, UiAction::WifiDisconnect);
        self.hit_map.push(back_r, UiAction::OpenScreen(Screen::Settings));

        let list_r = Rect::new(area.x, area.y + 92, area.w, area.h - 92);
        draw_card(c, list_r, 12, t.card_bg, t.border);
        if self.wifi_networks.is_empty() {
            c.draw_text_ellipsis(
                list_r,
                1,
                t.text_muted,
                TextAlign::Center,
                "Tap Scan to list nearby Wi-Fi networks",
            );
            return;
        }

        for (i, net) in self.wifi_networks.iter().take(6).enumerate() {
            let nr = Rect::new(list_r.x + 10, list_r.y + 10 + (i as i32) * 52, area.w - 20, 46);
            draw_card(c, nr, 8, t.card_alt_bg, t.border);
            draw_signal_bars(
                c,
                nr.x + 12,
                nr.y + 34,
                net.signal_bars,
                t.success,
                t.text_muted,
            );
            c.draw_text_ellipsis(
                Rect::new(nr.x + 44, nr.y + 6, 310, 34),
                1,
                t.text,
                TextAlign::Left,
                &net.ssid,
            );
            draw_badge(
                c,
                Rect::new(nr.x + 362, nr.y + 11, 74, 24),
                if net.is_secured { "WPA" } else { "OPEN" },
                t.card_bg,
                t.text_muted,
            );
            c.draw_text_ellipsis(
                Rect::new(nr.x + 444, nr.y + 6, 86, 34),
                1,
                t.text_muted,
                TextAlign::Right,
                &format!("{}dBm", net.rssi_dbm),
            );
            let conn_r = Rect::new(nr.x + nr.w - 122, nr.y + 5, 114, 36);
            draw_button(c, conn_r, "Connect", 1, t.btn_active, 0xffff_ffff, None);
            self.hit_map.push(conn_r, UiAction::WifiTapNetwork(i));
        }
    }

    fn render_modal(&mut self, c: &mut Canvas, modal: &Modal, t: &Theme) {
        c.fill_rect_alpha(0, 0, LOGICAL_W as i32, LOGICAL_H as i32, t.modal_backdrop);
        // Absorb stray backdrop clicks outside modal widgets
        self.hit_map.push(
            Rect::new(0, 0, LOGICAL_W as i32, LOGICAL_H as i32),
            UiAction::CloseModal,
        );

        match modal {
            Modal::Confirm {
                title,
                body,
                danger,
                ..
            } => {
                let mr = Rect::new(170, 125, 460, 220);
                draw_card(c, mr, 14, t.card_bg, if *danger { t.danger } else { t.border });
                self.hit_map.push(mr, UiAction::NoOp); // non-button card area is safe no-op
                c.draw_text_ellipsis(
                    Rect::new(mr.x + 18, mr.y + 20, mr.w - 36, 32),
                    2,
                    t.text,
                    TextAlign::Center,
                    title,
                );
                c.draw_text_ellipsis(
                    Rect::new(mr.x + 18, mr.y + 72, mr.w - 36, 40),
                    1,
                    t.text_muted,
                    TextAlign::Center,
                    body,
                );
                let cancel_r = Rect::new(mr.x + 28, mr.y + 144, 188, 54);
                let ok_r = Rect::new(mr.x + 244, mr.y + 144, 188, 54);
                draw_button(c, cancel_r, "Cancel", 1, t.btn_bg, t.text, Some(t.border));
                draw_button(
                    c,
                    ok_r,
                    "Confirm",
                    1,
                    if *danger { t.danger } else { t.success },
                    0xffff_ffff,
                    None,
                );
                self.hit_map.push(cancel_r, UiAction::CloseModal);
                self.hit_map.push(ok_r, UiAction::ConfirmYes);
            }
            Modal::MaterialMismatch {
                idx,
                filename,
                slot,
                file_material,
                slot_material,
                extr_temp,
                bed_temp,
            } => {
                let mr = Rect::new(90, 92, 620, 286);
                draw_card(c, mr, 14, t.card_bg, t.warning);
                self.hit_map.push(mr, UiAction::NoOp);
                c.draw_text_ellipsis(
                    Rect::new(mr.x + 18, mr.y + 18, mr.w - 36, 32),
                    2,
                    t.warning,
                    TextAlign::Center,
                    "Material Mismatch!",
                );
                c.draw_text_ellipsis_sized(
                    Rect::new(mr.x + 20, mr.y + 62, mr.w - 40, 24),
                    FontSize::Sm,
                    t.text,
                    TextAlign::Center,
                    &format!("File: {filename}"),
                );
                c.draw_text_ellipsis(
                    Rect::new(mr.x + 20, mr.y + 96, mr.w - 40, 28),
                    1,
                    t.warning,
                    TextAlign::Center,
                    &format!(
                        "Sliced for: {} ({:.0}°C / {:.0}°C)",
                        if file_material.is_empty() {
                            "Unknown"
                        } else {
                            file_material.as_str()
                        },
                        extr_temp,
                        bed_temp
                    ),
                );
                c.draw_text_ellipsis(
                    Rect::new(mr.x + 20, mr.y + 130, mr.w - 40, 28),
                    1,
                    t.text_muted,
                    TextAlign::Center,
                    &format!("Loaded in Slot {slot}: {slot_material}"),
                );
                if !file_material.is_empty() {
                    let cancel_r = Rect::new(mr.x + 18, mr.y + 204, 152, 58);
                    let switch_r = Rect::new(mr.x + 182, mr.y + 204, 244, 58);
                    let anyway_r = Rect::new(mr.x + 438, mr.y + 204, 164, 58);
                    draw_button(c, cancel_r, "Cancel", 1, t.btn_bg, t.text, Some(t.border));
                    draw_button(
                        c,
                        switch_r,
                        &format!("Set {slot} -> {file_material} & Print"),
                        1,
                        t.btn_active,
                        0xffff_ffff,
                        None,
                    );
                    draw_button(c, anyway_r, "Print Anyway", 1, t.danger, 0xffff_ffff, None);
                    self.hit_map.push(cancel_r, UiAction::CloseModal);
                    self.hit_map.push(
                        switch_r,
                        UiAction::ConfirmMaterialMismatch {
                            idx: *idx,
                            switch_slot: true,
                        },
                    );
                    self.hit_map.push(
                        anyway_r,
                        UiAction::ConfirmMaterialMismatch {
                            idx: *idx,
                            switch_slot: false,
                        },
                    );
                } else {
                    let cancel_r = Rect::new(mr.x + 28, mr.y + 204, 268, 58);
                    let anyway_r = Rect::new(mr.x + 324, mr.y + 204, 268, 58);
                    draw_button(c, cancel_r, "Cancel", 1, t.btn_bg, t.text, Some(t.border));
                    draw_button(c, anyway_r, "Print Anyway", 1, t.danger, 0xffff_ffff, None);
                    self.hit_map.push(cancel_r, UiAction::CloseModal);
                    self.hit_map.push(
                        anyway_r,
                        UiAction::ConfirmMaterialMismatch {
                            idx: *idx,
                            switch_slot: false,
                        },
                    );
                }
            }
            Modal::NumPad { title, buffer, .. } => {
                let mr = Rect::new(220, 34, 360, 412);
                draw_card(c, mr, 14, t.card_bg, t.accent);
                self.hit_map.push(mr, UiAction::NoOp);
                c.draw_text_ellipsis(
                    Rect::new(mr.x + 14, mr.y + 12, mr.w - 28, 26),
                    1,
                    t.text_muted,
                    TextAlign::Center,
                    title,
                );
                let disp = Rect::new(mr.x + 18, mr.y + 44, mr.w - 36, 52);
                draw_card(c, disp, 8, t.card_alt_bg, t.border);
                let txt = if buffer.is_empty() { "0" } else { buffer.as_str() };
                c.draw_text_ellipsis(disp, 2, t.text, TextAlign::Center, txt);

                let keys = [
                    ['1', '2', '3'],
                    ['4', '5', '6'],
                    ['7', '8', '9'],
                    ['C', '0', '.'],
                ];
                for (row, rkeys) in keys.iter().enumerate() {
                    for (col, ch) in rkeys.iter().enumerate() {
                        let kr = Rect::new(
                            mr.x + 18 + (col as i32) * 110,
                            mr.y + 108 + (row as i32) * 56,
                            104,
                            48,
                        );
                        draw_button(c, kr, &ch.to_string(), 1, t.btn_bg, t.text, Some(t.border));
                        self.hit_map.push(kr, UiAction::NumPadKey(*ch));
                    }
                }
                let cancel_r = Rect::new(mr.x + 18, mr.y + 340, 96, 52);
                let bksp_r = Rect::new(mr.x + 122, mr.y + 340, 100, 52);
                let apply_r = Rect::new(mr.x + 230, mr.y + 340, 112, 52);
                draw_button(c, cancel_r, "Cancel", 1, t.btn_bg, t.text, Some(t.border));
                draw_button(c, bksp_r, "Bksp", 1, t.card_alt_bg, t.text, Some(t.border));
                draw_button(c, apply_r, "Apply", 1, t.success, 0xffff_ffff, None);
                self.hit_map.push(cancel_r, UiAction::CloseModal);
                self.hit_map.push(bksp_r, UiAction::NumPadKey('<'));
                self.hit_map.push(apply_r, UiAction::NumPadApply);
            }
            Modal::Keyboard {
                title,
                buffer,
                shift,
                symbols,
                show_secret,
                ..
            } => {
                let mr = Rect::new(20, 86, 760, 382);
                draw_card(c, mr, 14, t.card_bg, t.accent);
                self.hit_map.push(mr, UiAction::NoOp);
                c.draw_text_ellipsis(
                    Rect::new(mr.x + 16, mr.y + 10, 420, 26),
                    1,
                    t.text_muted,
                    TextAlign::Left,
                    title,
                );
                let show_r = Rect::new(mr.x + mr.w - 118, mr.y + 8, 102, 34);
                draw_button(
                    c,
                    show_r,
                    if *show_secret { "Hide" } else { "Show" },
                    1,
                    t.btn_bg,
                    t.text,
                    Some(t.border),
                );
                self.hit_map.push(show_r, UiAction::KbToggleShow);

                let inp_r = Rect::new(mr.x + 16, mr.y + 46, mr.w - 32, 46);
                draw_card(c, inp_r, 8, t.card_alt_bg, t.border);
                let masked = if *show_secret || buffer.is_empty() {
                    buffer.clone()
                } else {
                    "*".repeat(buffer.chars().count())
                };
                c.draw_text_ellipsis(inp_r, 1, t.text, TextAlign::Left, &masked);

                let rows: [&[char]; 3] = if *symbols {
                    [
                        &['1', '2', '3', '4', '5', '6', '7', '8', '9', '0'],
                        &['-', '/', ':', ';', '(', ')', '$', '&', '@', '"'],
                        &['.', ',', '?', '!', '\'', '_', '#', '%', '*', '+'],
                    ]
                } else {
                    [
                        &['q', 'w', 'e', 'r', 't', 'y', 'u', 'i', 'o', 'p'],
                        &['a', 's', 'd', 'f', 'g', 'h', 'j', 'k', 'l', '-'],
                        &['z', 'x', 'c', 'v', 'b', 'n', 'm', '.', '_', '@'],
                    ]
                };

                for (ri, rkeys) in rows.iter().enumerate() {
                    let kw = 68;
                    let start_x = mr.x + 18;
                    let y = mr.y + 104 + (ri as i32) * 56;
                    for (ci, ch) in rkeys.iter().enumerate() {
                        let kr = Rect::new(start_x + (ci as i32) * (kw + 4), y, kw, 48);
                        let shown = if !*symbols && *shift && ch.is_ascii_alphabetic() {
                            ch.to_ascii_uppercase()
                        } else {
                            *ch
                        };
                        draw_button(
                            c,
                            kr,
                            &shown.to_string(),
                            1,
                            t.btn_bg,
                            t.text,
                            Some(t.border),
                        );
                        self.hit_map.push(kr, UiAction::KbKey(*ch));
                    }
                }

                // Bottom action row
                let by = mr.y + 278;
                let sym_r = Rect::new(mr.x + 16, by, 86, 48);
                let sh_r = Rect::new(mr.x + 108, by, 86, 48);
                let spc_r = Rect::new(mr.x + 200, by, 180, 48);
                let clr_r = Rect::new(mr.x + 386, by, 82, 48);
                let bk_r = Rect::new(mr.x + 474, by, 88, 48);
                let can_r = Rect::new(mr.x + 568, by, 84, 48);
                let ok_r = Rect::new(mr.x + 658, by, 88, 48);

                draw_button(
                    c,
                    sym_r,
                    if *symbols { "ABC" } else { "123" },
                    1,
                    t.btn_bg,
                    t.text,
                    Some(t.border),
                );
                draw_button(
                    c,
                    sh_r,
                    "Shift",
                    1,
                    if *shift { t.btn_active } else { t.btn_bg },
                    if *shift { 0xffff_ffff } else { t.text },
                    Some(t.border),
                );
                draw_button(c, spc_r, "Space", 1, t.btn_bg, t.text, Some(t.border));
                draw_button(c, clr_r, "Clear", 1, t.btn_bg, t.text, Some(t.border));
                draw_button(c, bk_r, "Bksp", 1, t.card_alt_bg, t.text, Some(t.border));
                draw_button(c, can_r, "Cancel", 1, t.danger, 0xffff_ffff, None);
                draw_button(c, ok_r, "Connect", 1, t.success, 0xffff_ffff, None);

                self.hit_map.push(sym_r, UiAction::KbToggleSymbols);
                self.hit_map.push(sh_r, UiAction::KbShift);
                self.hit_map.push(spc_r, UiAction::KbKey(' '));
                self.hit_map.push(clr_r, UiAction::KbClear);
                self.hit_map.push(bk_r, UiAction::KbBackspace);
                self.hit_map.push(can_r, UiAction::CloseModal);
                self.hit_map.push(ok_r, UiAction::KbSubmit);
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_home_thermal_card(
    c: &mut Canvas,
    rect: Rect,
    label: &str,
    temp_c: f32,
    target_c: f32,
    power: f32,
    scale_max_c: f32,
    accent: u32,
    t: &Theme,
) {
    draw_card(c, rect, 10, t.card_bg, t.border);
    let show_gauge = rect.h >= 96;
    if show_gauge {
        draw_temp_gauge(
            c,
            rect.x + 42,
            rect.y + rect.h / 2 - 4,
            30,
            6,
            temp_c,
            target_c,
            scale_max_c,
            accent,
            t,
        );
    }
    let tx = if show_gauge { rect.x + 84 } else { rect.x + 12 };
    let tw = (rect.x + rect.w - 10) - tx;
    c.draw_text_ellipsis_sized(
        Rect::new(tx, rect.y + 8, tw, 22),
        FontSize::Sm,
        t.text_muted,
        TextAlign::Left,
        label,
    );
    c.draw_text_ellipsis_sized(
        Rect::new(tx, rect.y + 32, tw, 34),
        FontSize::Lg,
        t.text,
        TextAlign::Left,
        &format!("{temp_c:.1}°"),
    );
    let tgt_txt = if target_c > 0.5 {
        format!("Target: {target_c:.0}°C")
    } else {
        "Off".to_string()
    };
    c.draw_text_ellipsis_sized(
        Rect::new(tx, rect.y + 68, tw, 20),
        FontSize::Sm,
        if target_c > 0.5 { accent } else { t.text_muted },
        TextAlign::Left,
        &tgt_txt,
    );
    c.draw_progress_bar(
        Rect::new(rect.x + 10, rect.y + rect.h - 12, rect.w - 20, 6),
        3,
        power,
        t.card_alt_bg,
        accent,
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::client::{SimUiClient, UiClient};

    fn tap_action(app: &mut UiApp, canvas: &mut Canvas, thumbs: &mut ThumbCache, pred: impl Fn(&UiAction) -> bool, now_ms: u64) -> Vec<UiEffect> {
        app.render(canvas, thumbs);
        let r = app
            .hit_map
            .find_rect(pred)
            .expect("expected target in HitMap");
        let (cx, cy) = r.center();
        let eff = app.handle_gesture(TouchGesture::Tap { x: cx, y: cy }, now_ms);
        eff
    }

    #[test]
    fn ui_app_navigates_and_drives_every_screen_and_modal() {
        let mut sim = SimUiClient::new();
        let mut app = UiApp::new(ScreenSettings::default());
        let mut canvas = Canvas::new_filled(LOGICAL_W, LOGICAL_H, 0);
        let mut thumbs = ThumbCache::new("/nonexistent", 8);
        thumbs.insert_synthetic(
            ".thumbs/3DBenchy_PLA_34m-300x300.png",
            Canvas::new_filled(32, 32, 0xff22_88ff),
        );

        app.on_snapshot(sim.snap.clone());
        app.on_files(sim.files.clone());
        app.render(&mut canvas, &mut thumbs);

        // 1. Tap Home Nozzle card -> NumPad -> type 215 -> Apply
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::OpenNumPad(NumPadTarget::NozzleTemp)),
            100,
        );
        assert!(matches!(app.modal, Some(Modal::NumPad { .. })));
        for key in ['C', '2', '1', '5'] {
            let tgt = UiAction::NumPadKey(key);
            tap_action(&mut app, &mut canvas, &mut thumbs, |a| *a == tgt, 110);
        }
        let effs = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::NumPadApply),
            120,
        );
        assert_eq!(
            effs,
            vec![UiEffect::SendCommand(UiCommand::SetHeater {
                heater: "extruder".to_string(),
                target_c: 215.0,
            })]
        );

        // 2. Navigate Temps, Control, Files, PrintPreview, Tune, Hardware, Settings, Wifi
        for scr in [
            Screen::Temps,
            Screen::Control,
            Screen::Files,
            Screen::Hardware,
            Screen::Settings,
            Screen::Wifi,
        ] {
            let tgt = UiAction::OpenScreen(scr);
            let effs = tap_action(
                &mut app,
                &mut canvas,
                &mut thumbs,
                |a| *a == tgt,
                200,
            );
            assert_eq!(app.screen, scr);
            if scr == Screen::Wifi {
                assert!(effs.contains(&UiEffect::WifiRefresh));
            }
            app.render(&mut canvas, &mut thumbs);
        }

        // 3. Wifi Scan + Keyboard modal + Submit
        let eff_scan = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::WifiScan),
            300,
        );
        assert_eq!(eff_scan, vec![UiEffect::WifiScan]);
        app.on_wifi_scan(
            vec![WifiNetwork {
                ssid: "Workshop5G".into(),
                bssid: "aa:bb:cc:dd:ee:ff".into(),
                freq_mhz: 5180,
                rssi_dbm: -55,
                signal_bars: 4,
                flags: "[WPA2-PSK]".into(),
                is_secured: true,
            }],
            310,
        );
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::WifiTapNetwork(0)),
            320,
        );
        assert!(matches!(app.modal, Some(Modal::Keyboard { .. })));
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::KbShift),
            330,
        );
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::KbKey('p')),
            340,
        );
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::KbKey('w')),
            350,
        );
        let eff_conn = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::KbSubmit),
            360,
        );
        assert_eq!(
            eff_conn,
            vec![UiEffect::WifiConnect {
                ssid: "Workshop5G".into(),
                psk: Some("Pw".into()),
            }]
        );

        // 4. Select file -> Preview toggle -> Start Print -> Home printing + Tune + E-Stop confirm
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::OpenScreen(Screen::Files)),
            400,
        );
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::SelectFile(0)),
            410,
        );
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::TogglePreviewFlag(0)),
            420,
        );
        let start_effs = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::StartPreviewPrint(0)),
            430,
        );
        assert!(matches!(
            start_effs.as_slice(),
            [UiEffect::SendCommand(UiCommand::PrintEdited {
                disable_bed_mesh: true,
                ..
            })]
        ));
        for e in start_effs {
            if let UiEffect::SendCommand(c) = e {
                let rep = sim.send_command(c).unwrap();
                app.on_reply(rep, 440);
            }
        }
        app.on_snapshot(sim.snap.clone());
        assert_eq!(app.screen, Screen::Home);
        app.render(&mut canvas, &mut thumbs);

        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::OpenScreen(Screen::Tune)),
            450,
        );
        let sm = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::ToggleSilentMode),
            460,
        );
        assert!(matches!(
            sm.as_slice(),
            [UiEffect::SendCommand(UiCommand::RunGcode { .. })]
        ));

        // E-Stop opens Confirm modal when estop_confirm=true, ConfirmYes fires EmergencyStop
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::RequestEstop),
            470,
        );
        assert!(matches!(app.modal, Some(Modal::Confirm { .. })));
        let estop_eff = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::ConfirmYes),
            480,
        );
        assert_eq!(
            estop_eff,
            vec![UiEffect::SendCommand(UiCommand::EmergencyStop)]
        );

        // Toast expiry & remaining actions coverage
        app.tick(5000);
        assert!(app.toast.is_none());

        app.show_toast("notice", false, 5000);
        assert!(!app.apply_action(UiAction::DismissToast, 5010).is_empty() || app.toast.is_none());

        app.apply_action(
            UiAction::PresetTemps {
                nozzle: 210.0,
                bed: 60.0,
                chamber: 35.0,
            },
            5020,
        );
        app.apply_action(
            UiAction::NudgeHeater {
                heater: "extruder",
                delta: 5.0,
            },
            5030,
        );
        app.apply_action(
            UiAction::SetFanPct {
                fan: "fan",
                pct: 50,
            },
            5040,
        );
        app.apply_action(UiAction::SetLedPct(100), 5050);
        app.apply_action(UiAction::SetStepMm(1.0), 5060);
        app.apply_action(UiAction::SetExtrudeMm(10.0), 5070);
        app.apply_action(
            UiAction::JogAxis {
                axis: 'X',
                sign: 1.0,
            },
            5080,
        );
        // Cold vs hot extrusion lock
        app.snap.extruder_temp = 25.0;
        let cold_eff = app.apply_action(UiAction::ExtrudeMove { sign: 1.0 }, 5090);
        assert!(cold_eff.is_empty());
        assert!(app.toast.as_ref().unwrap().is_error);
        app.snap.extruder_temp = 210.0;
        let hot_eff = app.apply_action(UiAction::ExtrudeMove { sign: 1.0 }, 5100);
        assert_eq!(hot_eff.len(), 1);

        // Files sort, pagination swipe, preview flags, delete confirm
        app.apply_action(UiAction::ToggleFileSort, 5110);
        app.apply_action(
            UiAction::OpenScreen(Screen::Files),
            5120,
        );
        app.handle_gesture(
            TouchGesture::Swipe {
                dir: SwipeDir::Left,
                start_x: 500,
                start_y: 250,
                end_x: 200,
                end_y: 250,
            },
            5130,
        );
        app.apply_action(UiAction::SelectFile(0), 5140);
        for f in 0..6 {
            app.apply_action(UiAction::TogglePreviewFlag(f), 5150 + f as u64);
        }
        app.apply_action(UiAction::RequestDeleteFile(0), 5160);
        assert!(matches!(app.modal, Some(Modal::Confirm { .. })));
        let del_eff = app.apply_action(UiAction::ConfirmYes, 5170);
        assert!(del_eff.len() >= 2);

        // Paused Home, PLR banner, Settings toggles, Keyboard symbols/bksp/clear
        app.snap.print_state = PrintState::Paused;
        app.snap.klippy_state = "ready".into();
        app.snap.plr_available = false;
        app.render(&mut canvas, &mut thumbs);
        app.snap.print_state = PrintState::Standby;
        app.snap.plr_available = true;
        app.snap.plr_filename = "part.gcode".into();
        app.snap.plr_layer = 42;
        app.apply_action(UiAction::OpenScreen(Screen::Home), 5180);
        app.render(&mut canvas, &mut thumbs);
        app.snap.klippy_state = "shutdown".into();
        app.render(&mut canvas, &mut thumbs);

        app.apply_action(UiAction::SetBrightness(60), 5190);
        app.apply_action(UiAction::SetDimSec(60), 5200);
        app.apply_action(UiAction::SetSleepSec(120), 5210);
        app.apply_action(UiAction::ToggleSleepWhilePrinting, 5220);
        app.apply_action(UiAction::ToggleEstopConfirm, 5230);
        let imm_estop = app.apply_action(UiAction::RequestEstop, 5240);
        assert_eq!(imm_estop, vec![UiEffect::SendCommand(UiCommand::EmergencyStop)]);
        app.apply_action(UiAction::SleepNow, 5250);
        for pc in [
            PendingConfirm::PrintCancel,
            PendingConfirm::HostPower("reboot"),
            PendingConfirm::FirmwareRestart,
            PendingConfirm::KlipperRestart,
        ] {
            app.apply_action(UiAction::RequestConfirm(pc), 5260);
            let _ = app.apply_action(UiAction::ConfirmYes, 5261);
        }

        // Open Wifi network connects without keyboard; secured keyboard symbols/clear/bksp/show
        app.wifi_networks = vec![
            WifiNetwork {
                ssid: "Open".into(),
                bssid: "aa".into(),
                freq_mhz: 2412,
                rssi_dbm: -50,
                signal_bars: 4,
                flags: "[ESS]".into(),
                is_secured: false,
            },
            WifiNetwork {
                ssid: "Sec".into(),
                bssid: "bb".into(),
                freq_mhz: 5180,
                rssi_dbm: -60,
                signal_bars: 3,
                flags: "[WPA2]".into(),
                is_secured: true,
            },
        ];
        assert_eq!(
            app.apply_action(UiAction::WifiTapNetwork(0), 5270),
            vec![UiEffect::WifiConnect {
                ssid: "Open".into(),
                psk: None,
            }]
        );
        app.apply_action(UiAction::WifiTapNetwork(1), 5280);
        app.apply_action(UiAction::KbToggleSymbols, 5281);
        app.apply_action(UiAction::KbToggleShow, 5282);
        app.apply_action(UiAction::KbKey('1'), 5283);
        app.apply_action(UiAction::KbBackspace, 5284);
        app.apply_action(UiAction::KbClear, 5285);
        app.apply_action(UiAction::WifiDisconnect, 5286);
        app.apply_action(UiAction::OpenNumPad(NumPadTarget::BedTemp), 5290);
        app.apply_action(UiAction::NumPadKey('.'), 5291);
        app.apply_action(UiAction::NumPadKey('<'), 5292);
        app.apply_action(UiAction::CloseModal, 5293);

        // Jitter-suppression check: cold idle ADC noise suppressed across rendered_snap;
        // active/heated targets keep 0.1°C precision with tiny Schmitt anti-flicker.
        app.apply_action(UiAction::OpenScreen(Screen::Home), 5300);
        app.snap.extruder_target = 0.0;
        app.snap.extruder_temp = 18.01;
        app.snap.klippy_state = "ready".into();
        app.snap.plr_available = false;
        app.render(&mut canvas, &mut thumbs);
        assert!(!app.dirty);

        let mut cold_jitter = app.snap.clone();
        cold_jitter.seq += 1;
        cold_jitter.timestamp_s += 1.0;
        cold_jitter.extruder_temp = 18.14; // +0.13°C cold idle stays < 0.3°C deadband
        app.on_snapshot(cold_jitter);
        assert!(!app.dirty);

        let mut cold_drift = app.snap.clone();
        cold_drift.seq += 2;
        cold_drift.extruder_temp = 18.35; // +0.34°C >= 0.3°C deadband triggers render
        app.on_snapshot(cold_drift);
        assert!(app.dirty);

        // Active heating keeps 0.1°C precision while suppressing sub-0.08°C edge chatter
        app.snap.extruder_target = 210.0;
        app.snap.extruder_temp = 180.01;
        app.render(&mut canvas, &mut thumbs);
        assert!(!app.dirty);

        let mut hot_jitter = app.snap.clone();
        hot_jitter.seq += 3;
        hot_jitter.extruder_temp = 180.04;
        app.on_snapshot(hot_jitter);
        assert!(!app.dirty);

        let mut hot_step = app.snap.clone();
        hot_step.seq += 4;
        hot_step.extruder_temp = 180.14;
        app.on_snapshot(hot_step);
        assert!(app.dirty);
    }

    #[test]
    fn rear_spool_filament_load_unload_from_control_and_hardware() {
        let mut sim = SimUiClient::new_rear_spool();
        let mut app = UiApp::new(ScreenSettings::default());
        let mut canvas = Canvas::new_filled(LOGICAL_W, LOGICAL_H, 0);
        let mut thumbs = ThumbCache::new("/nonexistent", 4);

        app.on_snapshot(sim.snap.clone());
        app.on_files(sim.files.clone());
        app.render(&mut canvas, &mut thumbs);

        // Navigate to Hardware (Rear Spool) and check slot A..D do NOT register CFS_LOAD_SLOT
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::OpenScreen(Screen::Hardware)),
            100,
        );
        app.render(&mut canvas, &mut thumbs);
        assert!(
            app.hit_map
                .find_rect(|a| matches!(a, UiAction::LoadFilament { slot: Some(s) } if s != "E"))
                .is_none(),
            "rear-spool Hardware must not expose CFS A-D load buttons"
        );
        // Guard direct invocation of slot A when cfs_connected=false
        let guard_eff = app.apply_action(
            UiAction::LoadFilament {
                slot: Some("A".to_string()),
            },
            105,
        );
        assert!(guard_eff.is_empty());
        assert!(app.toast.as_ref().unwrap().is_error);

        // Tap Load Spool (Slot E) -> sends LOAD_FILAMENT SLOT=E -> fails cleanly with 107-char guidance toast
        let load_e = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::LoadFilament { slot: Some(s) } if s == "E"),
            5000,
        );
        assert_eq!(
            load_e,
            vec![UiEffect::SendCommand(UiCommand::RunGcode {
                script: "LOAD_FILAMENT SLOT=E TEMP=220 MATERIAL=PLA".into(),
            })]
        );
        for eff in load_e {
            if let UiEffect::SendCommand(cmd) = eff {
                let rep = sim.send_command(cmd).unwrap();
                app.on_reply(rep, 5020);
            }
        }
        assert!(app.toast.as_ref().unwrap().is_error);
        assert!(app
            .toast
            .as_ref()
            .unwrap()
            .message
            .contains("Push the filament in from the rear spool holder"));

        // Error toast must remain visible past 3.2s (normal toast TTL) and expire at 8.5s (13520ms)
        app.tick(9000);
        assert!(app.toast.is_some());
        app.render(&mut canvas, &mut thumbs);
        // Tapping the rendered bottom error banner dismisses it cleanly
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::DismissToast),
            9100,
        );
        assert!(app.toast.is_none());

        // Trigger error again and verify expiry at +8500ms
        app.on_reply(
            UiReply::Err {
                code: 400,
                message: "Error persistence check".into(),
            },
            10_000,
        );
        app.tick(18_499);
        assert!(app.toast.is_some());
        app.tick(18_500);
        assert!(app.toast.is_none());

        // Insert rear-spool filament -> Load Spool succeeds & standby display_message triggers redraw
        sim.snap.filament_detected = true;
        app.on_snapshot(sim.snap.clone());
        let load_ok = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::LoadFilament { slot: Some(s) } if s == "E"),
            20_000,
        );
        for eff in load_ok {
            if let UiEffect::SendCommand(cmd) = eff {
                let rep = sim.send_command(cmd).unwrap();
                assert!(matches!(rep, UiReply::Ok { .. }));
                app.on_reply(rep, 20_020);
            }
        }
        app.render(&mut canvas, &mut thumbs);
        assert!(!app.dirty);
        sim.snap.display_message = "Loading the external spool".into();
        app.on_snapshot(sim.snap.clone());
        assert!(app.dirty, "standby display_message change must mark Hardware dirty");

        // Home standby view must also redraw on standby display_message updates
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::OpenScreen(Screen::Home)),
            20_100,
        );
        app.render(&mut canvas, &mut thumbs);
        assert!(!app.dirty);
        let mut next_home = app.snap.clone();
        next_home.display_message = "Unloading the external spool".into();
        app.on_snapshot(next_home);
        assert!(app.dirty, "standby display_message change must mark Home dirty");

        // Hardware Unload Spool button sends UNLOAD_FILAMENT SLOT=E (never CFS_UNLOAD_ACTIVE)
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::OpenScreen(Screen::Hardware)),
            20_200,
        );
        let unload_hw = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::UnloadFilament),
            20_300,
        );
        assert_eq!(
            unload_hw,
            vec![UiEffect::SendCommand(UiCommand::RunGcode {
                script: "UNLOAD_FILAMENT SLOT=E TEMP=220".into(),
            })]
        );
        for eff in unload_hw {
            if let UiEffect::SendCommand(cmd) = eff {
                let rep = sim.send_command(cmd).unwrap();
                assert!(matches!(rep, UiReply::Ok { .. }));
                app.on_reply(rep, 20_320);
            }
        }
        app.on_snapshot(sim.snap.clone());
        assert!(!app.snap.filament_detected);

        // Select PETG preset on Hardware -> emits SaveSettings + updates LOAD/UNLOAD TEMP=240 MATERIAL=PETG
        let petg_hw = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::SetSpoolMaterial("PETG")),
            20_500,
        );
        assert!(petg_hw
            .iter()
            .any(|e| matches!(e, UiEffect::SaveSettings(s) if s.spool_material == "PETG")));

        // Control screen Load & Unload also emit SLOT=E with active preset on rear-spool printer
        sim.snap.filament_detected = true;
        app.on_snapshot(sim.snap.clone());
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::OpenScreen(Screen::Control)),
            21_000,
        );
        let load_ctl = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::LoadFilament { slot: None }),
            21_100,
        );
        assert_eq!(
            load_ctl,
            vec![UiEffect::SendCommand(UiCommand::RunGcode {
                script: "LOAD_FILAMENT SLOT=E TEMP=240 MATERIAL=PETG".into(),
            })]
        );
        let unload_ctl = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::UnloadFilament),
            21_200,
        );
        assert_eq!(
            unload_ctl,
            vec![UiEffect::SendCommand(UiCommand::RunGcode {
                script: "UNLOAD_FILAMENT SLOT=E TEMP=240".into(),
            })]
        );

        // Switch preset on Control to TPU -> emits SaveSettings + LOAD uses TEMP=220 MATERIAL=TPU
        let tpu_ctl = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::SetSpoolMaterial("TPU")),
            21_300,
        );
        assert!(tpu_ctl
            .iter()
            .any(|e| matches!(e, UiEffect::SaveSettings(s) if s.spool_material == "TPU")));
        let load_tpu = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::LoadFilament { slot: None }),
            21_400,
        );
        assert_eq!(
            load_tpu,
            vec![UiEffect::SendCommand(UiCommand::RunGcode {
                script: "LOAD_FILAMENT SLOT=E TEMP=220 MATERIAL=TPU".into(),
            })]
        );

        // Active Printing blocks Load/Unload, whereas Paused allows mid-print filament swap
        app.snap.print_state = PrintState::Printing;
        let blocked_load = app.apply_action(UiAction::LoadFilament { slot: None }, 22_000);
        assert!(blocked_load.is_empty());
        assert!(app.toast.as_ref().unwrap().is_error);
        let blocked_unload = app.apply_action(UiAction::UnloadFilament, 22_050);
        assert!(blocked_unload.is_empty());
        assert!(app.toast.as_ref().unwrap().is_error);

        app.snap.print_state = PrintState::Paused;
        let paused_unload = app.apply_action(UiAction::UnloadFilament, 22_100);
        assert_eq!(
            paused_unload,
            vec![UiEffect::SendCommand(UiCommand::RunGcode {
                script: "UNLOAD_FILAMENT SLOT=E TEMP=220".into(),
            })]
        );
    }

    #[test]
    fn cfs_fitted_filament_load_unload_and_slot_picker() {
        let mut sim = SimUiClient::new();
        let mut app = UiApp::new(ScreenSettings::default());
        let mut canvas = Canvas::new_filled(LOGICAL_W, LOGICAL_H, 0);
        let mut thumbs = ThumbCache::new("/nonexistent", 4);

        // Unloaded CFS (cfs_connected=true, active_slot="") -> Control Load opens Hardware slot picker
        sim.snap.active_slot.clear();
        sim.snap.filament_detected = false;
        app.on_snapshot(sim.snap.clone());
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::OpenScreen(Screen::Control)),
            100,
        );
        let picker_eff = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::LoadFilament { slot: None }),
            120,
        );
        assert!(picker_eff.is_empty());
        assert_eq!(app.screen, Screen::Hardware);
        assert!(!app.toast.as_ref().unwrap().is_error);

        // Tapping Slot B on Hardware sends CFS_LOAD_SLOT SLOT=B
        let load_b = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::LoadFilament { slot: Some(s) } if s == "B"),
            150,
        );
        assert_eq!(
            load_b,
            vec![UiEffect::SendCommand(UiCommand::RunGcode {
                script: "CFS_LOAD_SLOT SLOT=B".into(),
            })]
        );
        for eff in load_b {
            if let UiEffect::SendCommand(c) = eff {
                let rep = sim.send_command(c).unwrap();
                assert!(matches!(rep, UiReply::Ok { .. }));
                app.on_reply(rep, 170);
            }
        }
        app.on_snapshot(sim.snap.clone());
        assert_eq!(app.snap.active_slot, "B");

        // Control Load with active_slot=B reloads CFS Slot B; Hardware/Control Unload calls CFS_UNLOAD_ACTIVE
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::OpenScreen(Screen::Control)),
            200,
        );
        let reload_b = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::LoadFilament { slot: None }),
            220,
        );
        assert_eq!(
            reload_b,
            vec![UiEffect::SendCommand(UiCommand::RunGcode {
                script: "CFS_LOAD_SLOT SLOT=B".into(),
            })]
        );
        let unload_cfs = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::UnloadFilament),
            240,
        );
        assert_eq!(
            unload_cfs,
            vec![UiEffect::SendCommand(UiCommand::RunGcode {
                script: "CFS_UNLOAD_ACTIVE".into(),
            })]
        );
        for eff in unload_cfs {
            if let UiEffect::SendCommand(c) = eff {
                sim.send_command(c).unwrap();
            }
        }

        // Rear spool loaded on a CFS-fitted printer (active_slot="", filament_detected=true):
        // Unload sends UNLOAD_FILAMENT SLOT=E and Hardware Slot E Load Spool sends LOAD_FILAMENT SLOT=E
        sim.snap.filament_detected = true;
        sim.snap.active_slot.clear();
        app.on_snapshot(sim.snap.clone());
        let unload_rear = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::UnloadFilament),
            280,
        );
        assert_eq!(
            unload_rear,
            vec![UiEffect::SendCommand(UiCommand::RunGcode {
                script: "UNLOAD_FILAMENT SLOT=E TEMP=220".into(),
            })]
        );
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::OpenScreen(Screen::Hardware)),
            300,
        );
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::CycleSpoolMaterial),
            310,
        );
        let load_ext_on_cfs = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::LoadFilament { slot: Some(s) } if s == "E"),
            320,
        );
        assert_eq!(
            load_ext_on_cfs,
            vec![UiEffect::SendCommand(UiCommand::RunGcode {
                script: "LOAD_FILAMENT SLOT=E TEMP=240 MATERIAL=PETG".into(),
            })]
        );
    }

    #[test]
    fn print_start_preview_guards_flags_and_lifecycle() {
        let mut sim = SimUiClient::new_rear_spool();
        let mut app = UiApp::new(ScreenSettings::default());
        let mut canvas = Canvas::new_filled(LOGICAL_W, LOGICAL_H, 0);
        let mut thumbs = ThumbCache::new("/nonexistent", 4);

        app.on_snapshot(sim.snap.clone());
        app.on_files(sim.files.clone());

        // Select file 0 -> toggle flag -> Back -> Select file 1 -> preview_flags must be reset
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::OpenScreen(Screen::Files)),
            100,
        );
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::SelectFile(0)),
            120,
        );
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::TogglePreviewFlag(3)),
            140,
        );
        assert!(app.preview_flags.disable_nozzle_clean);
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::OpenScreen(Screen::Files)),
            160,
        );
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::SelectFile(1)),
            180,
        );
        assert!(!app.preview_flags.disable_nozzle_clean);

        // Background file list reorder must preserve selected file path index
        let selected_name = app.files[1].path.clone();
        let reversed = vec![sim.files[1].clone(), sim.files[0].clone()];
        app.on_files(reversed);
        match app.screen {
            Screen::PrintPreview(idx) => assert_eq!(app.files[idx].path, selected_name),
            other => panic!("expected PrintPreview remapped, got {other:?}"),
        }

        // Direct Start Print without flags emits PrintStart & moves to Home Printing
        let start_eff = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::StartPreviewPrint(_)),
            200,
        );
        assert_eq!(
            start_eff,
            vec![UiEffect::SendCommand(UiCommand::PrintStart {
                filename: selected_name.clone(),
            })]
        );
        for eff in start_eff {
            if let UiEffect::SendCommand(c) = eff {
                let rep = sim.send_command(c).unwrap();
                app.on_reply(rep, 210);
            }
        }
        app.on_snapshot(sim.snap.clone());
        assert_eq!(app.screen, Screen::Home);
        assert_eq!(app.snap.print_state, PrintState::Printing);

        // Attempting to start a second print while Printing/Paused must block with error toast
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::OpenScreen(Screen::Files)),
            250,
        );
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::SelectFile(0)),
            260,
        );
        let blocked = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::StartPreviewPrint(0)),
            270,
        );
        assert!(blocked.is_empty());
        assert!(app.toast.as_ref().unwrap().is_error);
        app.apply_action(UiAction::DismissToast, 280);

        // Pause -> Resume -> Cancel confirm lifecycle on Home
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::OpenScreen(Screen::Home)),
            300,
        );
        let pause_eff = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::SendCommand(UiCommand::PrintPause)),
            310,
        );
        assert_eq!(pause_eff, vec![UiEffect::SendCommand(UiCommand::PrintPause)]);
        sim.send_command(UiCommand::PrintPause).unwrap();
        app.on_snapshot(sim.snap.clone());
        assert_eq!(app.snap.print_state, PrintState::Paused);

        let resume_eff = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::SendCommand(UiCommand::PrintResume)),
            330,
        );
        assert_eq!(resume_eff, vec![UiEffect::SendCommand(UiCommand::PrintResume)]);
        sim.send_command(UiCommand::PrintResume).unwrap();
        app.on_snapshot(sim.snap.clone());
        assert_eq!(app.snap.print_state, PrintState::Printing);

        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::RequestConfirm(PendingConfirm::PrintCancel)),
            350,
        );
        let cancel_eff = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::ConfirmYes),
            360,
        );
        assert_eq!(cancel_eff, vec![UiEffect::SendCommand(UiCommand::PrintCancel)]);
        sim.send_command(UiCommand::PrintCancel).unwrap();
        app.on_snapshot(sim.snap.clone());
        assert_eq!(app.snap.print_state, PrintState::Cancelled);
    }

    #[test]
    fn rear_spool_sync_and_material_mismatch_modal_flow() {
        let mut sim = SimUiClient::new_rear_spool();
        sim.snap.filament_detected = true;
        // Klipper hark_cfs_slots reports White PETG loaded in Slot E
        if let Some(e) = sim.snap.cfs_slots.iter_mut().find(|s| s.name == "E") {
            e.loaded = true;
            e.material = "PETG".to_string();
            e.color_rgb = 0xFFFFFF;
        }

        let mut app = UiApp::new(ScreenSettings::default());
        let mut canvas = Canvas::new_filled(LOGICAL_W, LOGICAL_H, 0);
        let mut thumbs = ThumbCache::new("/nonexistent", 4);

        // 1. Snapshot syncs local rear-spool selector from Klipper Slot E ("PETG")
        app.on_snapshot(sim.snap.clone());
        app.on_files(sim.files.clone());
        assert_eq!(app.settings.spool_material, "PETG");
        assert_eq!(app.rear_spool_display().0, "PETG");

        // 2. PLA file mismatches PETG Slot E; PETG file matches cleanly
        let pla_idx = app
            .files
            .iter()
            .position(|f| f.filament_type == "PLA")
            .unwrap();
        let petg_idx = app
            .files
            .iter()
            .position(|f| f.filament_type == "PETG")
            .unwrap();
        let mm = app
            .check_file_material_mismatch(&app.files[pla_idx])
            .expect("PLA file must mismatch PETG Slot E");
        assert_eq!(mm.slot, "E");
        assert_eq!(mm.file_material, "PLA");
        assert_eq!(mm.slot_material, "PETG");
        assert!(app.check_file_material_mismatch(&app.files[petg_idx]).is_none());

        // 3. Tapping Start Print on PLA file opens Modal::MaterialMismatch instead of starting
        app.screen = Screen::PrintPreview(pla_idx);
        let eff = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::StartPreviewPrint(_)),
            1000,
        );
        assert!(eff.is_empty(), "mismatch must hold print for modal confirmation");
        assert!(matches!(app.modal, Some(Modal::MaterialMismatch { .. })));

        // Cancel dismisses modal without starting print
        let cancel_eff = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::CloseModal),
            1050,
        );
        assert!(cancel_eff.is_empty());
        assert!(app.modal.is_none());

        // Re-tap Start Print -> tap "Set E -> PLA & Print" -> emits CFS_SLOT_SET + PrintStart
        tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::StartPreviewPrint(_)),
            1100,
        );
        let switch_eff = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::ConfirmMaterialMismatch { switch_slot: true, .. }),
            1150,
        );
        assert!(switch_eff.iter().any(|e| matches!(
            e,
            UiEffect::SendCommand(UiCommand::RunGcode { script })
                if script.contains("CFS_SLOT_SET SLOT=E") && script.contains("TYPE=PLA")
        )));
        assert!(switch_eff.iter().any(|e| matches!(
            e,
            UiEffect::SendCommand(UiCommand::PrintStart { filename })
                if filename == "3DBenchy_PLA_34m.gcode"
        )));
        assert_eq!(app.screen, Screen::Home);

        // 4. Tapping SetSpoolMaterial("PETG") on Hardware syncs Klipper via CFS_SLOT_SET
        app.screen = Screen::Hardware;
        let set_eff = tap_action(
            &mut app,
            &mut canvas,
            &mut thumbs,
            |a| matches!(a, UiAction::SetSpoolMaterial("PETG")),
            1200,
        );
        assert!(set_eff.iter().any(|e| matches!(
            e,
            UiEffect::SendCommand(UiCommand::RunGcode { script })
                if script == "CFS_SLOT_SET SLOT=E NAME=\"Generic PETG\" TYPE=PETG PA=0"
        )));
    }
}

#[inline]
fn temp_visibly_equal(rendered_c: f32, current_c: f32, target_c: f32) -> bool {
    if target_c <= 0.5 && rendered_c < 50.0 && current_c < 50.0 {
        (current_c - rendered_c).abs() < 0.3
    } else {
        q10(rendered_c) == q10(current_c) || (current_c - rendered_c).abs() < 0.08
    }
}

#[inline]
fn q10(v: f32) -> i32 {
    (v * 10.0).round() as i32
}

#[inline]
fn q100(v: f32) -> i32 {
    (v * 100.0).round() as i32
}

#[inline]
fn q1000(v: f32) -> i32 {
    (v * 1000.0).round() as i32
}

/// Returns `true` when two snapshots render identically on `screen` (ignoring sub-0.1°C jitter).
pub fn snapshot_visibly_equal(a: &UiSnapshot, b: &UiSnapshot, screen: Screen) -> bool {
    let topbar_same = a.klippy_state == b.klippy_state
        && a.print_state == b.print_state
        && a.printer_model == b.printer_model
        && a.ip_addresses == b.ip_addresses
        && q100(a.chamber_led) == q100(b.chamber_led);
    if !topbar_same {
        return false;
    }

    match screen {
        Screen::Home => {
            if a.klippy_state_message != b.klippy_state_message
                || a.plr_available != b.plr_available
                || a.plr_filename != b.plr_filename
                || a.plr_layer != b.plr_layer
                || !temp_visibly_equal(a.extruder_temp, b.extruder_temp, b.extruder_target)
                || q10(a.extruder_target) != q10(b.extruder_target)
                || q100(a.extruder_power) != q100(b.extruder_power)
                || !temp_visibly_equal(a.bed_temp, b.bed_temp, b.bed_target)
                || q10(a.bed_target) != q10(b.bed_target)
                || q100(a.bed_power) != q100(b.bed_power)
                || a.has_chamber_heater != b.has_chamber_heater
                || !temp_visibly_equal(a.chamber_temp, b.chamber_temp, b.chamber_target)
                || q10(a.chamber_target) != q10(b.chamber_target)
                || q100(a.part_fan) != q100(b.part_fan)
                || q100(a.aux_fan) != q100(b.aux_fan)
                || q100(a.exhaust_fan) != q100(b.exhaust_fan)
                || a.print_filename != b.print_filename
            {
                return false;
            }
            if matches!(a.print_state, PrintState::Printing | PrintState::Paused) {
                q100(a.print_progress) == q100(b.print_progress)
                    && a.current_layer == b.current_layer
                    && a.total_layers == b.total_layers
                    && (a.print_duration_s as u32) == (b.print_duration_s as u32)
                    && a.display_message == b.display_message
                    && a.print_message == b.print_message
                    && q100(a.speed_factor) == q100(b.speed_factor)
                    && q100(a.extrude_factor) == q100(b.extrude_factor)
                    && q1000(a.z_offset) == q1000(b.z_offset)
            } else {
                a.homed_axes == b.homed_axes
                    && q1000(a.z_offset) == q1000(b.z_offset)
                    && a.cfs_connected == b.cfs_connected
                    && a.active_slot == b.active_slot
                    && a.filament_detected == b.filament_detected
                    && a.cfs_slots == b.cfs_slots
                    && a.display_message == b.display_message
                    && a.print_message == b.print_message
            }
        }
        Screen::Temps => {
            temp_visibly_equal(a.extruder_temp, b.extruder_temp, b.extruder_target)
                && q10(a.extruder_target) == q10(b.extruder_target)
                && temp_visibly_equal(a.bed_temp, b.bed_temp, b.bed_target)
                && q10(a.bed_target) == q10(b.bed_target)
                && a.has_chamber_heater == b.has_chamber_heater
                && temp_visibly_equal(a.chamber_temp, b.chamber_temp, b.chamber_target)
                && q10(a.chamber_target) == q10(b.chamber_target)
                && q100(a.part_fan) == q100(b.part_fan)
                && q100(a.aux_fan) == q100(b.aux_fan)
                && q100(a.exhaust_fan) == q100(b.exhaust_fan)
        }
        Screen::Control => {
            a.homed_axes == b.homed_axes
                && q10(a.position[0]) == q10(b.position[0])
                && q10(a.position[1]) == q10(b.position[1])
                && q100(a.position[2]) == q100(b.position[2])
                && (a.extruder_temp as i32) == (b.extruder_temp as i32)
                && (a.extruder_temp >= 170.0) == (b.extruder_temp >= 170.0)
                && a.cfs_connected == b.cfs_connected
                && a.active_slot == b.active_slot
                && a.filament_detected == b.filament_detected
                && a.cfs_slots == b.cfs_slots
                && a.display_message == b.display_message
        }
        Screen::Tune => {
            q1000(a.z_offset) == q1000(b.z_offset)
                && q100(a.speed_factor) == q100(b.speed_factor)
                && q100(a.extrude_factor) == q100(b.extrude_factor)
                && a.display_message == b.display_message
                && (a.extruder_temp as i32) == (b.extruder_temp as i32)
                && (a.extruder_target as i32) == (b.extruder_target as i32)
                && (a.bed_temp as i32) == (b.bed_temp as i32)
                && (a.bed_target as i32) == (b.bed_target as i32)
                && q100(a.part_fan) == q100(b.part_fan)
        }
        Screen::Hardware => {
            a.cfs_connected == b.cfs_connected
                && a.active_slot == b.active_slot
                && a.filament_detected == b.filament_detected
                && a.display_message == b.display_message
                && a.cfs_slots == b.cfs_slots
                && a.motors == b.motors
                && a.hostname == b.hostname
                && q10(a.cpu_temp_c) == q10(b.cpu_temp_c)
                && (a.mem_used_kb / 1024) == (b.mem_used_kb / 1024)
                && a.mem_total_kb == b.mem_total_kb
        }
        Screen::PrintPreview(_) => {
            a.print_state == b.print_state
                && a.cfs_connected == b.cfs_connected
                && a.active_slot == b.active_slot
                && a.filament_detected == b.filament_detected
                && a.cfs_slots == b.cfs_slots
        }
        Screen::Files => {
            a.cfs_connected == b.cfs_connected
                && a.active_slot == b.active_slot
                && a.cfs_slots == b.cfs_slots
        }
        Screen::Settings => a.services == b.services,
        Screen::Wifi => true,
    }
}
