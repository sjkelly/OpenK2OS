//! Pure, deterministic multi-screen `800×480` touchscreen UI state machine (`UiApp`).
//!
//! Designed as a calm, state-driven appliance interface:
//! - Explicit [`PrinterUiState`] drives Home so every machine activity is unmistakable.
//! - Zero manual temperature, fan, jog, baby-step, or flow-tweak modalities.
//! - Focused workflows: Print Files (with material & nozzle checks), Filament (Load/Unload/Material),
//!   and clean Settings (Nozzle Size, Brightness, Power Saving, Wi-Fi, Hostname, Maintenance).
//! - Zero direct I/O: emits [`UiEffect`] values consumed by [`crate::runtime::RuntimeSession`].

use k2raker::ui_ipc::{
    canonical_material_family, materials_compatible, parse_slicer_material_list, CfsSlotInfo,
    PrintState, UiCommand, UiFileEntry, UiReply, UiSnapshot,
};

use crate::fb::{Canvas, FontSize, Rect, TextAlign};
use crate::settings::{spool_material_spec, ScreenSettings, NOZZLE_SIZES_MM, SPOOL_MATERIALS};
use crate::theme::{
    draw_badge, draw_badge_outlined, draw_button_sized, draw_card, draw_light_icon, draw_nav_icon,
    draw_signal_bars, draw_swatch_circle, draw_swatch_rounded, draw_toggle, format_duration,
    HitMap, NavIcon, Theme,
};
use crate::thumbs::ThumbCache;
use crate::touch::{SwipeDir, TouchGesture};
use crate::wifi::{WifiNetwork, WifiStatus};

pub const LOGICAL_W: u32 = 800;
pub const LOGICAL_H: u32 = 480;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Screen {
    Home,
    Files,
    PrintPreview(usize),
    Filament,
    Settings,
    Wifi,
    Maintenance,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FileSort {
    Recent,
    Name,
}

/// High-level, unambiguous machine state derived from connection & Klipper telemetry.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PrinterUiState {
    Offline,
    Fault { headline: String, detail: String },
    PowerLossRecovery { filename: String, layer: u32 },
    FilamentBusy { stage: String, unloading: bool },
    Preparing { stage: String },
    Printing,
    Paused,
    Completed,
    Cancelled,
    Cooling,
    PowerSave,
    Ready,
}

impl PrinterUiState {
    pub fn badge_label(&self) -> &'static str {
        match self {
            Self::Offline => "OFFLINE",
            Self::Fault { .. } => "STOPPED",
            Self::PowerLossRecovery { .. } => "RECOVERY",
            Self::FilamentBusy { unloading: true, .. } => "UNLOADING",
            Self::FilamentBusy { unloading: false, .. } => "LOADING",
            Self::Preparing { .. } => "PREPARING",
            Self::Printing => "PRINTING",
            Self::Paused => "PAUSED",
            Self::Completed => "COMPLETE",
            Self::Cancelled => "CANCELLED",
            Self::Cooling => "COOLING",
            Self::PowerSave => "SLEEP",
            Self::Ready => "READY",
        }
    }

    pub fn is_active(&self) -> bool {
        matches!(
            self,
            Self::FilamentBusy { .. }
                | Self::Preparing { .. }
                | Self::Printing
                | Self::Paused
        )
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum PendingConfirm {
    EmergencyStop,
    PrintCancel,
    DeleteFile(String),
    ChangeNozzle(f32),
    MaintenanceGcode {
        title: String,
        body: String,
        script: String,
    },
    HostPower(&'static str),
    FirmwareRestart,
    KlipperRestart,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum KeyboardPurpose {
    WifiPassword { ssid: String },
    Hostname,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Modal {
    Confirm {
        title: String,
        body: String,
        confirm_label: String,
        danger: bool,
        confirm: PendingConfirm,
    },
    Keyboard {
        title: String,
        purpose: KeyboardPurpose,
        buffer: String,
        shift: bool,
        symbols: bool,
        show_secret: bool,
    },
    PrintMismatch {
        idx: usize,
        filename: String,
        material: Option<ScreenMaterialMismatch>,
        nozzle: Option<ScreenNozzleMismatch>,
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
pub struct ScreenNozzleMismatch {
    pub file_nozzle_mm: f32,
    pub installed_nozzle_mm: f32,
}

#[derive(Debug, Clone, PartialEq)]
pub enum UiAction {
    OpenScreen(Screen),
    ToggleLed,
    RequestEstop,
    TriggerEstopNow,
    SendCommand(UiCommand),
    LoadFilament {
        slot: Option<String>,
    },
    UnloadFilament,
    SetSpoolMaterial(&'static str),
    RefreshFiles,
    ToggleFileSort,
    FilesPage(i32),
    SelectFile(usize),
    StartPreviewPrint(usize),
    RequestDeleteFile(usize),
    DismissFinished,
    PrintAgain,
    ToggleSilentMode,
    RequestNozzleSize(f32),
    OpenHostnameEditor,
    SetBrightness(u8),
    SetDimSec(u32),
    SetSleepSec(u32),
    ToggleSleepWhilePrinting,
    ToggleDarkMode,
    ToggleEstopConfirm,
    SleepNow,
    EnterPowerSave,
    RequestConfirm(PendingConfirm),
    WifiRefresh,
    WifiScan,
    WifiDisconnect,
    WifiTapNetwork(usize),
    KbKey(char),
    KbBackspace,
    KbClear,
    KbShift,
    KbToggleSymbols,
    KbToggleShow,
    KbSubmit,
    CloseModal,
    ConfirmYes,
    ConfirmPrintMismatch { idx: usize, switch_slot: bool },
    DismissToast,
    NoOp,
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

#[cfg(test)]
#[derive(Debug, Clone)]
pub struct RenderedLabel {
    pub rect: Rect,
    pub size: FontSize,
    pub text: String,
    pub role: &'static str,
}

pub struct UiApp {
    pub screen: Screen,
    pub settings: ScreenSettings,
    pub snap: UiSnapshot,
    pub connected: bool,
    pub files: Vec<UiFileEntry>,
    pub file_sort: FileSort,
    pub file_page: usize,
    pub silent_mode: bool,
    pub dismissed_finished_seq: Option<(PrintState, String)>,
    pub wifi_status: WifiStatus,
    pub wifi_networks: Vec<WifiNetwork>,
    pub wifi_scanning: bool,
    pub modal: Option<Modal>,
    pub toast: Option<Toast>,
    pub hit_map: HitMap<UiAction>,
    pub pressed_rect: Option<Rect>,
    pub dirty: bool,
    rendered_snap: Option<UiSnapshot>,
    #[cfg(test)]
    pub audit_labels: Vec<RenderedLabel>,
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
            silent_mode: false,
            dismissed_finished_seq: None,
            wifi_status: WifiStatus::default(),
            wifi_networks: Vec::new(),
            wifi_scanning: false,
            modal: None,
            toast: None,
            hit_map: HitMap::default(),
            pressed_rect: None,
            dirty: true,
            rendered_snap: None,
            #[cfg(test)]
            audit_labels: Vec::new(),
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

    /// Derive the single authoritative UI state shown to the user.
    pub fn printer_state(&self) -> PrinterUiState {
        if !self.connected {
            return PrinterUiState::Offline;
        }
        if self.snap.klippy_state != "ready" {
            let headline = match self.snap.klippy_state.as_str() {
                "startup" => "Starting Up…".to_string(),
                "shutdown" => "Printer Stopped".to_string(),
                _ => "Printer Fault".to_string(),
            };
            let detail = if self.snap.klippy_state_message.trim().is_empty() {
                format!("Klipper state: {}", self.snap.klippy_state)
            } else {
                self.snap.klippy_state_message.trim().to_string()
            };
            return PrinterUiState::Fault { headline, detail };
        }
        if self.snap.plr_available
            && !matches!(
                self.snap.print_state,
                PrintState::Printing | PrintState::Paused
            )
        {
            return PrinterUiState::PowerLossRecovery {
                filename: self.snap.plr_filename.clone(),
                layer: self.snap.plr_layer,
            };
        }

        let msg = self.snap.display_message.trim();
        let msg_low = msg.to_ascii_lowercase();

        // Filament loading / unloading / swap / PA measurement stages
        let is_filament_stage = !msg.is_empty()
            && (msg_low.contains("unloading")
                || msg_low.contains("loading slot")
                || msg_low.contains("loading the external")
                || msg_low.contains("changing filament")
                || msg_low.contains("priming the external")
                || msg_low.contains("measuring pressure advance"));
        if is_filament_stage {
            return PrinterUiState::FilamentBusy {
                stage: msg.to_string(),
                unloading: msg_low.contains("unload"),
            };
        }

        // Preparing / calibrating stages during print start or maintenance
        let is_prep_stage = !msg.is_empty()
            && (msg_low.contains("homing")
                || msg_low.contains("heating")
                || msg_low.contains("heat soak")
                || msg_low.contains("bed mesh")
                || msg_low.contains("levelling")
                || msg_low.contains("leveling")
                || msg_low.contains("scrubbing")
                || msg_low.contains("cleaning")
                || msg_low.contains("wiping")
                || msg_low.contains("smart prime")
                || msg_low.contains("calibrat")
                || msg_low.contains("shaper")
                || msg_low.contains("purging")
                || msg_low.contains("prime line")
                || msg_low.contains("cooling nozzle"));
        if is_prep_stage
            && (self.snap.print_state != PrintState::Printing || self.snap.current_layer == 0)
        {
            return PrinterUiState::Preparing {
                stage: msg.to_string(),
            };
        }

        match self.snap.print_state {
            PrintState::Printing => PrinterUiState::Printing,
            PrintState::Paused => PrinterUiState::Paused,
            PrintState::Error => PrinterUiState::Fault {
                headline: "Print Error".to_string(),
                detail: if self.snap.print_message.is_empty() {
                    "The print stopped due to an error.".to_string()
                } else {
                    self.snap.print_message.clone()
                },
            },
            PrintState::Complete => {
                let dismissed = self
                    .dismissed_finished_seq
                    .as_ref()
                    .is_some_and(|(st, fnm)| *st == PrintState::Complete && *fnm == self.snap.print_filename);
                if dismissed {
                    self.idle_substate(&msg_low)
                } else {
                    PrinterUiState::Completed
                }
            }
            PrintState::Cancelled => {
                let dismissed = self
                    .dismissed_finished_seq
                    .as_ref()
                    .is_some_and(|(st, fnm)| *st == PrintState::Cancelled && *fnm == self.snap.print_filename);
                if dismissed {
                    self.idle_substate(&msg_low)
                } else {
                    PrinterUiState::Cancelled
                }
            }
            PrintState::Standby => self.idle_substate(&msg_low),
        }
    }

    fn idle_substate(&self, msg_low: &str) -> PrinterUiState {
        if msg_low.contains("power save")
            && self.snap.extruder_target <= 0.5
            && self.snap.bed_target <= 0.5
        {
            return PrinterUiState::PowerSave;
        }
        if self.snap.extruder_target > 0.5 || self.snap.bed_target > 0.5 {
            return PrinterUiState::Preparing {
                stage: "Heating".to_string(),
            };
        }
        if self.snap.extruder_temp >= 60.0 || self.snap.bed_temp >= 50.0 {
            return PrinterUiState::Cooling;
        }
        PrinterUiState::Ready
    }

    /// Returns `true` when the printer is actively moving, heating, printing, or running a routine.
    pub fn is_busy(&self) -> bool {
        self.printer_state().is_active()
            || self.snap.extruder_target > 0.5
            || self.snap.bed_target > 0.5
            || self.snap.chamber_target > 0.5
    }

    fn estop_prominent(&self) -> bool {
        self.is_busy()
            || !self.snap.homed_axes.is_empty()
            || self.snap.extruder_temp >= 60.0
            || self.snap.bed_temp >= 50.0
    }

    pub fn on_snapshot(&mut self, snap: UiSnapshot) {
        let was_connected = self.connected;
        self.connected = true;
        if snap.display_message.contains("Silent mode ON") {
            self.silent_mode = true;
        } else if snap.display_message.contains("Silent mode OFF") {
            self.silent_mode = false;
        }
        if matches!(snap.print_state, PrintState::Printing | PrintState::Paused) {
            self.dismissed_finished_seq = None;
        }
        // Keep local rear-spool selector in sync with Klipper's authoritative Slot E material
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

    /// Return `(display_material, default_load_temp_c, swatch_argb)` for the rear external spool,
    /// preferring Klipper's authoritative `hark_cfs_slots.slots["E"]` over local settings.
    pub fn rear_spool_display(&self) -> (String, u16, u32) {
        if let Some(slot_e) = self
            .snap
            .cfs_slots
            .iter()
            .find(|s| s.name.eq_ignore_ascii_case("E"))
        {
            if slot_e.loaded && !slot_e.material.trim().is_empty() {
                let raw = slot_e.material.trim();
                let fam = canonical_material_family(raw);
                let (_, fallback_temp, fallback_col) = spool_material_spec(&fam);
                let temp = if slot_e.temp_c.is_finite() && slot_e.temp_c >= 180.0 {
                    slot_e.temp_c.round() as u16
                } else {
                    fallback_temp
                };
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

    /// Installed nozzle diameter in mm (clamped to sane positive fallback).
    pub fn installed_nozzle_mm(&self) -> f32 {
        if self.snap.nozzle_diameter.is_finite() && self.snap.nozzle_diameter > 0.05 {
            self.snap.nozzle_diameter
        } else {
            0.4
        }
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
        if !file_mat_raw.is_empty() && !materials_compatible(&file_mat_raw, &slot_mat) {
            return Some(ScreenMaterialMismatch {
                slot: slot_name,
                file_material: canonical_material_family(&file_mat_raw),
                slot_material: slot_mat,
                extr_temp: f.first_layer_extruder_temp,
                bed_temp: f.first_layer_bed_temp,
            });
        }
        None
    }

    /// Detect whether `f`'s sliced nozzle diameter conflicts with the printer's installed nozzle.
    pub fn check_file_nozzle_mismatch(&self, f: &UiFileEntry) -> Option<ScreenNozzleMismatch> {
        if !f.nozzle_diameter.is_finite() || f.nozzle_diameter <= 0.05 {
            return None;
        }
        let installed = self.installed_nozzle_mm();
        if (f.nozzle_diameter - installed).abs() >= 0.05 {
            Some(ScreenNozzleMismatch {
                file_nozzle_mm: f.nozzle_diameter,
                installed_nozzle_mm: installed,
            })
        } else {
            None
        }
    }

    fn emit_start_preview_print(&mut self, idx: usize, effects: &mut Vec<UiEffect>) {
        if let Some(f) = self.files.get(idx) {
            effects.push(UiEffect::SendCommand(UiCommand::PrintStart {
                filename: f.path.clone(),
            }));
            self.dismissed_finished_seq = None;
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

    /// Update active tactile press highlight from raw touch Down/Up coordinates.
    pub fn set_pressed_point(&mut self, pt: Option<(i32, i32)>) {
        let next = pt.and_then(|(x, y)| {
            self.hit_map
                .targets()
                .iter()
                .rev()
                .find(|t| t.rect.contains(x, y))
                .and_then(|t| {
                    if matches!(t.action, UiAction::NoOp)
                        || (t.rect.w >= LOGICAL_W as i32 && t.rect.h >= LOGICAL_H as i32)
                    {
                        None
                    } else {
                        Some(t.rect)
                    }
                })
        });
        if next != self.pressed_rect {
            self.pressed_rect = next;
            self.dirty = true;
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
        self.pressed_rect = None;
        self.dirty = true;

        match action {
            UiAction::OpenScreen(next) => {
                self.modal = None;
                if self.toast.as_ref().is_some_and(|t| !t.is_error) {
                    self.toast = None;
                }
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
                        title: "Emergency Stop?".to_string(),
                        body: "Immediately halts motors and heaters.".to_string(),
                        confirm_label: "Stop Now".to_string(),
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
            UiAction::SetSpoolMaterial(mat) => {
                let (canon, temp, _) = spool_material_spec(mat);
                self.settings.spool_material = canon.to_string();
                effects.push(UiEffect::SaveSettings(self.settings.clone()));
                effects.push(UiEffect::SendCommand(UiCommand::RunGcode {
                    script: format!(
                        "CFS_SLOT_SET SLOT=E NAME=\"Generic {canon}\" TYPE={canon} PA=0"
                    ),
                }));
                self.show_toast(format!("Material set to {canon} ({temp}°C)"), false, now_ms);
            }
            UiAction::LoadFilament { slot } => {
                let (mat, mat_temp, _) = self.rear_spool_display();
                if matches!(self.printer_state(), PrinterUiState::FilamentBusy { .. }) {
                    self.show_toast(
                        "Filament operation already in progress",
                        true,
                        now_ms,
                    );
                } else if self.snap.print_state == PrintState::Printing {
                    self.show_toast(
                        "Pause the active print before loading filament",
                        true,
                        now_ms,
                    );
                } else if let Some(s) = slot {
                    let s_up = s.to_ascii_uppercase();
                    if s_up == "E" {
                        effects.push(UiEffect::SendCommand(UiCommand::RunGcode {
                            script: format!(
                                "LOAD_FILAMENT SLOT=E TEMP={mat_temp} MATERIAL=\"{mat}\""
                            ),
                        }));
                        self.show_toast(
                            format!("Loading rear spool ({mat})…"),
                            false,
                            now_ms,
                        );
                    } else if !self.snap.cfs_connected {
                        self.show_toast(
                            "No CFS connected — use Rear Spool to load filament",
                            true,
                            now_ms,
                        );
                    } else {
                        effects.push(UiEffect::SendCommand(UiCommand::RunGcode {
                            script: format!("CFS_LOAD_SLOT SLOT={s_up}"),
                        }));
                        self.show_toast(format!("Loading CFS Slot {s_up}…"), false, now_ms);
                    }
                } else if !self.snap.cfs_connected
                    || self.snap.active_slot.eq_ignore_ascii_case("E")
                {
                    effects.push(UiEffect::SendCommand(UiCommand::RunGcode {
                        script: format!(
                            "LOAD_FILAMENT SLOT=E TEMP={mat_temp} MATERIAL=\"{mat}\""
                        ),
                    }));
                    self.show_toast(format!("Loading rear spool ({mat})…"), false, now_ms);
                } else {
                    let act_up = self.snap.active_slot.to_ascii_uppercase();
                    if matches!(act_up.as_str(), "A" | "B" | "C" | "D") {
                        effects.push(UiEffect::SendCommand(UiCommand::RunGcode {
                            script: format!("CFS_LOAD_SLOT SLOT={act_up}"),
                        }));
                        self.show_toast(format!("Loading CFS Slot {act_up}…"), false, now_ms);
                    } else {
                        self.screen = Screen::Filament;
                        self.show_toast("Select a slot to load", false, now_ms);
                    }
                }
            }
            UiAction::UnloadFilament => {
                if matches!(self.printer_state(), PrinterUiState::FilamentBusy { .. }) {
                    self.show_toast(
                        "Filament operation already in progress",
                        true,
                        now_ms,
                    );
                } else if self.snap.print_state == PrintState::Printing {
                    self.show_toast(
                        "Pause the active print before unloading filament",
                        true,
                        now_ms,
                    );
                } else if self.is_rear_spool_unload() {
                    let (mat, mat_temp, _) = self.rear_spool_display();
                    effects.push(UiEffect::SendCommand(UiCommand::RunGcode {
                        script: format!("UNLOAD_FILAMENT SLOT=E TEMP={mat_temp}"),
                    }));
                    self.show_toast(format!("Unloading rear spool ({mat})…"), false, now_ms);
                } else {
                    effects.push(UiEffect::SendCommand(UiCommand::RunGcode {
                        script: "CFS_UNLOAD_ACTIVE".to_string(),
                    }));
                    self.show_toast("Unloading CFS…", false, now_ms);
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
                    self.screen = Screen::PrintPreview(idx);
                }
            }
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
                    let mat_mm = self.check_file_material_mismatch(&f);
                    let noz_mm = self.check_file_nozzle_mismatch(&f);
                    if mat_mm.is_some() || noz_mm.is_some() {
                        self.modal = Some(Modal::PrintMismatch {
                            idx,
                            filename: f.path,
                            material: mat_mm,
                            nozzle: noz_mm,
                        });
                    } else {
                        self.emit_start_preview_print(idx, &mut effects);
                    }
                }
            }
            UiAction::ConfirmPrintMismatch { idx, switch_slot } => {
                let pending = self.modal.take();
                if switch_slot {
                    if let Some(Modal::PrintMismatch {
                        material: Some(mm), ..
                    }) = pending
                    {
                        if !mm.file_material.is_empty() {
                            if mm.slot.eq_ignore_ascii_case("E") {
                                let fam = canonical_material_family(&mm.file_material);
                                if SPOOL_MATERIALS.iter().any(|(m, _, _)| *m == fam) {
                                    self.settings.spool_material = fam;
                                    effects.push(UiEffect::SaveSettings(self.settings.clone()));
                                }
                            }
                            effects.push(UiEffect::SendCommand(UiCommand::RunGcode {
                                script: format!(
                                    "CFS_SLOT_SET SLOT={} NAME=\"Generic {}\" TYPE={} PA=0",
                                    mm.slot, mm.file_material, mm.file_material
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
                        title: "Delete File?".to_string(),
                        body: display_gcode_name(&f.path),
                        confirm_label: "Delete".to_string(),
                        danger: true,
                        confirm: PendingConfirm::DeleteFile(format!("gcodes/{}", f.path)),
                    });
                }
            }
            UiAction::DismissFinished => {
                self.dismissed_finished_seq =
                    Some((self.snap.print_state, self.snap.print_filename.clone()));
            }
            UiAction::PrintAgain => {
                if let Some(idx) = self
                    .files
                    .iter()
                    .position(|f| f.path == self.snap.print_filename)
                {
                    self.screen = Screen::PrintPreview(idx);
                } else {
                    self.screen = Screen::Files;
                    effects.push(UiEffect::SendCommand(UiCommand::ListFiles {
                        root: "gcodes".to_string(),
                    }));
                }
            }
            UiAction::ToggleSilentMode => {
                self.silent_mode = !self.silent_mode;
                effects.push(UiEffect::SendCommand(UiCommand::RunGcode {
                    script: format!("SILENT_MODE ENABLE={}", u8::from(self.silent_mode)),
                }));
            }
            UiAction::RequestNozzleSize(diameter) => {
                if (self.installed_nozzle_mm() - diameter).abs() < 0.02 {
                    return effects;
                }
                if matches!(
                    self.snap.print_state,
                    PrintState::Printing | PrintState::Paused
                ) {
                    self.show_toast(
                        "Finish or cancel the active print before changing nozzle size",
                        true,
                        now_ms,
                    );
                } else {
                    self.modal = Some(Modal::Confirm {
                        title: format!("Set Nozzle to {diameter:.1} mm?"),
                        body: "Saves printer-overrides.cfg and restarts Klipper.".to_string(),
                        confirm_label: "Apply".to_string(),
                        danger: false,
                        confirm: PendingConfirm::ChangeNozzle(diameter),
                    });
                }
            }
            UiAction::OpenHostnameEditor => {
                let current = if self.snap.hostname.is_empty() {
                    "k2plus".to_string()
                } else {
                    self.snap.hostname.clone()
                };
                self.modal = Some(Modal::Keyboard {
                    title: "Printer Hostname (.local)".to_string(),
                    purpose: KeyboardPurpose::Hostname,
                    buffer: current,
                    shift: false,
                    symbols: false,
                    show_secret: true,
                });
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
            UiAction::EnterPowerSave => {
                if matches!(
                    self.snap.print_state,
                    PrintState::Printing | PrintState::Paused
                ) {
                    self.show_toast(
                        "Cannot enter Power Save while a print is active",
                        true,
                        now_ms,
                    );
                } else {
                    effects.push(UiEffect::SendCommand(UiCommand::RunGcode {
                        script: "POWER_SAVE".to_string(),
                    }));
                    effects.push(UiEffect::SleepNow);
                }
            }
            UiAction::RequestConfirm(confirm) => {
                let (title, body, confirm_label, danger) = match &confirm {
                    PendingConfirm::EmergencyStop => (
                        "Emergency Stop?".to_string(),
                        "Immediately halts motors and heaters.".to_string(),
                        "Stop Now".to_string(),
                        true,
                    ),
                    PendingConfirm::PrintCancel => (
                        "Cancel Active Print?".to_string(),
                        display_gcode_name(&self.snap.print_filename),
                        "Cancel Print".to_string(),
                        true,
                    ),
                    PendingConfirm::DeleteFile(p) => (
                        "Delete File?".to_string(),
                        display_gcode_name(p.strip_prefix("gcodes/").unwrap_or(p)),
                        "Delete".to_string(),
                        true,
                    ),
                    PendingConfirm::ChangeNozzle(d) => (
                        format!("Set Nozzle to {d:.1} mm?"),
                        "Saves config and restarts Klipper.".to_string(),
                        "Apply".to_string(),
                        false,
                    ),
                    PendingConfirm::MaintenanceGcode { title, body, .. } => (
                        title.clone(),
                        body.clone(),
                        "Run".to_string(),
                        false,
                    ),
                    PendingConfirm::HostPower(act) => (
                        if *act == "reboot" {
                            "Reboot Printer?".to_string()
                        } else {
                            "Shut Down Printer?".to_string()
                        },
                        "Shuts down K2OS safely.".to_string(),
                        if *act == "reboot" {
                            "Reboot".to_string()
                        } else {
                            "Shut Down".to_string()
                        },
                        true,
                    ),
                    PendingConfirm::FirmwareRestart => (
                        "Restart Firmware?".to_string(),
                        "Resets MCU boards and reconnects Klipper.".to_string(),
                        "Restart".to_string(),
                        false,
                    ),
                    PendingConfirm::KlipperRestart => (
                        "Restart Klipper?".to_string(),
                        "Reloads the Klipper printer service.".to_string(),
                        "Restart".to_string(),
                        false,
                    ),
                };
                self.modal = Some(Modal::Confirm {
                    title,
                    body,
                    confirm_label,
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
                    PendingConfirm::ChangeNozzle(diameter_mm) => {
                        effects.push(UiEffect::SendCommand(UiCommand::SetNozzleDiameter {
                            diameter_mm,
                        }));
                        self.show_toast(
                            format!("Applying {diameter_mm:.1} mm nozzle…"),
                            false,
                            now_ms,
                        );
                    }
                    PendingConfirm::MaintenanceGcode { script, title, .. } => {
                        effects.push(UiEffect::SendCommand(UiCommand::RunGcode { script }));
                        self.screen = Screen::Home;
                        self.show_toast(format!("Started {title}"), false, now_ms);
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
                            title: format!("Wi-Fi Password · {}", net.ssid),
                            purpose: KeyboardPurpose::WifiPassword { ssid: net.ssid },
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
            UiAction::KbKey(ch) => {
                if let Some(Modal::Keyboard {
                    ref purpose,
                    ref mut buffer,
                    ref mut shift,
                    ..
                }) = self.modal
                {
                    if buffer.len() < 63 {
                        match purpose {
                            KeyboardPurpose::Hostname => {
                                let c = ch.to_ascii_lowercase();
                                if c.is_ascii_lowercase() || c.is_ascii_digit() || c == '-' {
                                    buffer.push(c);
                                }
                            }
                            KeyboardPurpose::WifiPassword { .. } => {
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
                let Some(Modal::Keyboard {
                    purpose, buffer, ..
                }) = self.modal.take()
                else {
                    return effects;
                };
                match purpose {
                    KeyboardPurpose::WifiPassword { ssid } => {
                        effects.push(UiEffect::WifiConnect {
                            ssid,
                            psk: Some(buffer),
                        });
                    }
                    KeyboardPurpose::Hostname => match k2raker::machine::validate_hostname(&buffer)
                    {
                        Ok(valid) => {
                            effects.push(UiEffect::SendCommand(UiCommand::SetHostname {
                                hostname: valid,
                            }));
                        }
                        Err(err_msg) => {
                            // Keep keyboard open so the user can correct the hostname
                            self.modal = Some(Modal::Keyboard {
                                title: "Printer Hostname (.local)".to_string(),
                                purpose: KeyboardPurpose::Hostname,
                                buffer,
                                shift: false,
                                symbols: false,
                                show_secret: true,
                            });
                            self.show_toast(err_msg, true, now_ms);
                        }
                    },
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

    #[inline]
    fn record_label(&mut self, rect: Rect, size: FontSize, text: &str, role: &'static str) {
        #[cfg(test)]
        self.audit_labels.push(RenderedLabel {
            rect,
            size,
            text: text.to_string(),
            role,
        });
        #[cfg(not(test))]
        let _ = (rect, size, text, role);
    }

    #[allow(clippy::too_many_arguments)]
    fn btn(
        &mut self,
        c: &mut Canvas,
        rect: Rect,
        label: &str,
        size: FontSize,
        bg: u32,
        fg: u32,
        border: Option<u32>,
        action: UiAction,
    ) {
        draw_button_sized(c, rect, label, size, bg, fg, border);
        self.record_label(rect, size, label, "button");
        self.hit_map.push(rect, action);
    }

    fn badge(&mut self, c: &mut Canvas, rect: Rect, label: &str, bg: u32, fg: u32) {
        draw_badge(c, rect, label, bg, fg);
        let sz = if rect.h <= 22 {
            FontSize::Xs
        } else if rect.h <= 30 {
            FontSize::Sm
        } else {
            FontSize::Md
        };
        self.record_label(rect, sz, label, "badge");
    }

    /// Render the full `800×480` UI onto `canvas` and rebuild `self.hit_map`.
    pub fn render(&mut self, canvas: &mut Canvas, thumbs: &mut ThumbCache) {
        let t = self.theme();
        self.hit_map.clear();
        #[cfg(test)]
        self.audit_labels.clear();
        canvas.pixels.fill(t.bg);

        let state = self.printer_state();
        self.render_topbar(canvas, &t, &state);
        self.render_nav_rail(canvas, &t);

        let content = Rect::new(100, 58, 688, 412);
        match self.screen {
            Screen::Home => self.render_home(canvas, content, &t, &state, thumbs),
            Screen::Files => self.render_files(canvas, content, &t, thumbs),
            Screen::PrintPreview(idx) => {
                self.render_print_preview(canvas, content, idx, &t, thumbs)
            }
            Screen::Filament => self.render_filament(canvas, content, &t, &state),
            Screen::Settings => self.render_settings(canvas, content, &t),
            Screen::Wifi => self.render_wifi(canvas, content, &t),
            Screen::Maintenance => self.render_maintenance(canvas, content, &t),
        }

        if let Some(modal) = self.modal.clone() {
            self.render_modal(canvas, &modal, &t);
        }

        if let Some(pr) = self.pressed_rect {
            let radius = (pr.h / 4).clamp(8, 16) as u32;
            let tint = if self.settings.dark_mode {
                0x28ff_ffff
            } else {
                0x1c00_0000
            };
            canvas.fill_rounded_rect(pr, radius, tint);
            canvas.stroke_rounded_rect(pr, radius, 1, t.accent);
        }

        if let Some(ref toast) = self.toast {
            if toast.is_error {
                let banner = Rect::new(104, 386, 680, 82);
                draw_card(canvas, banner, 12, t.danger, 0xffff_ffff);
                canvas.draw_text_wrapped_sized(
                    Rect::new(banner.x + 14, banner.y + 8, 566, 66),
                    FontSize::Sm,
                    0xffff_ffff,
                    TextAlign::Left,
                    3,
                    &toast.message,
                );
                let dis_r = Rect::new(banner.x + 590, banner.y + 22, 78, 38);
                draw_button_sized(
                    canvas,
                    dis_r,
                    "Dismiss",
                    FontSize::Sm,
                    0xff8b_1a1a,
                    0xffff_ffff,
                    Some(0xffff_ffff),
                );
                self.record_label(dis_r, FontSize::Sm, "Dismiss", "button");
                self.hit_map.push(banner, UiAction::DismissToast);
            } else if self.modal.is_none() {
                // Floating bottom pill inside content area — suppressed while a modal is open
                let toast_rect = Rect::new(224, 424, 440, 38);
                draw_card(canvas, toast_rect, 19, t.card_alt_bg, t.accent);
                canvas.draw_text_ellipsis_sized(
                    Rect::new(toast_rect.x + 12, toast_rect.y, toast_rect.w - 24, toast_rect.h),
                    FontSize::Sm,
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

    fn render_topbar(&mut self, c: &mut Canvas, t: &Theme, state: &PrinterUiState) {
        c.fill_rect(0, 0, LOGICAL_W, 48, t.topbar_bg);
        c.draw_hline(0, 48, LOGICAL_W as i32, t.border);

        let model_short = if self.snap.printer_model.contains("K2 Plus") {
            "K2 Plus"
        } else if self.snap.printer_model.contains("K2 Pro") {
            "K2 Pro"
        } else if self.snap.printer_model.is_empty() {
            "K2"
        } else {
            &self.snap.printer_model
        };
        let title_r = Rect::new(14, 8, 108, 32);
        c.draw_text_ellipsis_sized(title_r, FontSize::Md, t.text, TextAlign::Left, model_short);

        let (badge_bg, badge_fg) = match state {
            PrinterUiState::Offline | PrinterUiState::Fault { .. } => (t.danger, 0xffff_ffff),
            PrinterUiState::Printing => (t.success, 0xffff_ffff),
            PrinterUiState::Paused | PrinterUiState::PowerLossRecovery { .. } => {
                (t.warning, 0xff11_1827)
            }
            PrinterUiState::Preparing { .. } | PrinterUiState::FilamentBusy { .. } => {
                (t.accent, 0xffff_ffff)
            }
            PrinterUiState::Completed => (t.success_soft, t.success),
            PrinterUiState::Cooling => (t.warning_soft, t.warning),
            PrinterUiState::PowerSave | PrinterUiState::Cancelled => (t.card_alt_bg, t.text_muted),
            PrinterUiState::Ready => (t.accent_soft, t.accent),
        };
        self.badge(
            c,
            Rect::new(128, 10, 120, 28),
            state.badge_label(),
            badge_bg,
            badge_fg,
        );

        // Network / IP capsule -> opens Wi-Fi setup
        let wifi_r = Rect::new(260, 7, 270, 34);
        draw_card(c, wifi_r, 17, t.pill_bg, t.border);
        let bars = if self.wifi_status.state == "COMPLETED" {
            let dbm = self.wifi_status.signal_dbm.unwrap_or(-65);
            if dbm >= -55 {
                4
            } else if dbm >= -67 {
                3
            } else if dbm >= -78 {
                2
            } else {
                1
            }
        } else {
            0
        };
        draw_signal_bars(c, wifi_r.x + 12, wifi_r.y + 25, bars, t.success, t.text_muted);
        let ip_txt = if !self.wifi_status.ip_address.is_empty() {
            self.wifi_status.ip_address.clone()
        } else if let Some(ip) = self.snap.ip_addresses.first() {
            ip.clone()
        } else if !self.snap.hostname.is_empty() {
            format!("{}.local", self.snap.hostname)
        } else {
            "Wi-Fi".to_string()
        };
        let ip_r = Rect::new(wifi_r.x + 38, wifi_r.y, wifi_r.w - 48, wifi_r.h);
        c.draw_text_ellipsis_sized(ip_r, FontSize::Sm, t.text, TextAlign::Left, &ip_txt);
        self.hit_map.push(wifi_r, UiAction::OpenScreen(Screen::Wifi));

        // Chamber light toggle
        let led_on = self.snap.chamber_led > 0.05;
        let led_r = Rect::new(542, 7, 116, 34);
        let (led_bg, led_fg, led_border) = if led_on {
            (t.warning_soft, t.warning, t.warning)
        } else {
            (t.pill_bg, t.text_muted, t.border)
        };
        draw_card(c, led_r, 17, led_bg, led_border);
        draw_light_icon(c, led_r.x + 22, led_r.y + 17, led_on, led_fg);
        let led_lbl_r = Rect::new(led_r.x + 34, led_r.y, led_r.w - 40, led_r.h);
        let led_lbl = if led_on { "Light On" } else { "Light" };
        c.draw_text_ellipsis_sized(led_lbl_r, FontSize::Sm, led_fg, TextAlign::Center, led_lbl);
        self.record_label(led_lbl_r, FontSize::Sm, led_lbl, "button");
        self.hit_map.push(led_r, UiAction::ToggleLed);

        // E-STOP: bright & unmistakable when printer is active/hot; calm muted crimson when cold idle
        let estop_r = Rect::new(668, 7, 120, 34);
        if self.estop_prominent() {
            draw_badge(c, estop_r, "E-STOP", t.danger, 0xffff_ffff);
        } else {
            draw_badge_outlined(c, estop_r, "E-STOP", t.danger_soft, t.danger, t.danger);
        }
        self.record_label(estop_r, FontSize::Sm, "E-STOP", "button");
        self.hit_map.push(estop_r, UiAction::RequestEstop);
    }

    fn render_nav_rail(&mut self, c: &mut Canvas, t: &Theme) {
        c.fill_rect(0, 49, 88, LOGICAL_H - 49, t.nav_bg);
        c.draw_vline(88, 49, (LOGICAL_H - 49) as i32, t.border);

        let items = [
            (Screen::Home, "Home", NavIcon::Home, self.screen == Screen::Home),
            (
                Screen::Files,
                "Files",
                NavIcon::Files,
                matches!(self.screen, Screen::Files | Screen::PrintPreview(_)),
            ),
            (
                Screen::Filament,
                "Filament",
                NavIcon::Filament,
                self.screen == Screen::Filament,
            ),
            (
                Screen::Settings,
                "Settings",
                NavIcon::Settings,
                matches!(
                    self.screen,
                    Screen::Settings | Screen::Wifi | Screen::Maintenance
                ),
            ),
        ];

        for (i, (target, label, icon, active)) in items.iter().enumerate() {
            let r = Rect::new(6, 61 + (i as i32) * 104, 76, 92);
            let fg = if *active {
                0xffff_ffff
            } else {
                t.text_muted
            };
            if *active {
                c.fill_rounded_rect(r, 14, t.btn_active);
            }
            draw_nav_icon(c, r.x + 38, r.y + 34, *icon, fg);
            let lbl_r = Rect::new(r.x + 2, r.y + 58, r.w - 4, 22);
            c.draw_text_ellipsis_sized(lbl_r, FontSize::Sm, fg, TextAlign::Center, label);
            self.record_label(lbl_r, FontSize::Sm, label, "nav");
            self.hit_map.push(r, UiAction::OpenScreen(*target));
        }
    }

    fn render_thermal_strip(&self, c: &mut Canvas, rect: Rect, t: &Theme) {
        let gap = 10;
        let cw = (rect.w - gap * 2) / 3;
        let channels = [
            ("Nozzle", self.snap.extruder_temp, self.snap.extruder_target, 0xfff9_7316, 45.0),
            ("Bed", self.snap.bed_temp, self.snap.bed_target, 0xff0a_84ff, 40.0),
            (
                "Chamber",
                self.snap.chamber_temp,
                if self.snap.has_chamber_heater {
                    self.snap.chamber_target
                } else {
                    0.0
                },
                0xff30_d158,
                38.0,
            ),
        ];
        for (i, (name, temp, target, warm_col, warm_thresh)) in channels.into_iter().enumerate() {
            let pr = Rect::new(rect.x + (i as i32) * (cw + gap), rect.y, cw, rect.h);
            draw_card(c, pr, 10, t.pill_bg, t.border);
            let active = target > 0.5 || temp >= warm_thresh;
            let dot_col = if active { warm_col } else { t.text_muted };
            c.draw_circle_filled(pr.x + 14, pr.y + pr.h / 2, 4, dot_col);
            c.draw_text_ellipsis_sized(
                Rect::new(pr.x + 24, pr.y, 74, pr.h),
                FontSize::Sm,
                t.text_muted,
                TextAlign::Left,
                name,
            );
            let val = if target > 0.5 {
                format!("{temp:.0}° / {target:.0}°")
            } else {
                format!("{temp:.0}°")
            };
            c.draw_text_tabular_ellipsis_sized(
                Rect::new(pr.x + 92, pr.y, pr.w - 102, pr.h),
                FontSize::Sm,
                if target > 0.5 { t.text } else { t.text_muted },
                TextAlign::Right,
                &val,
            );
        }
    }

    fn render_home(
        &mut self,
        c: &mut Canvas,
        area: Rect,
        t: &Theme,
        state: &PrinterUiState,
        thumbs: &mut ThumbCache,
    ) {
        match state {
            PrinterUiState::Offline => {
                let card = Rect::new(area.x, area.y, area.w, 336);
                draw_card(c, card, 16, t.card_bg, t.border);
                c.draw_text_ellipsis_sized(
                    Rect::new(card.x + 24, card.y + 92, card.w - 48, 44),
                    FontSize::Xl,
                    t.text,
                    TextAlign::Center,
                    "Connecting…",
                );
                c.draw_text_ellipsis_sized(
                    Rect::new(card.x + 24, card.y + 150, card.w - 48, 28),
                    FontSize::Md,
                    t.text_muted,
                    TextAlign::Center,
                    "Waiting for printer controller on local IPC",
                );
                let btn_r = Rect::new(area.x + 204, area.y + 352, 280, 56);
                self.btn(
                    c,
                    btn_r,
                    "Wi-Fi & Settings",
                    FontSize::Md,
                    t.card_bg,
                    t.text,
                    Some(t.border),
                    UiAction::OpenScreen(Screen::Settings),
                );
            }
            PrinterUiState::Fault { headline, detail } => {
                let card = Rect::new(area.x, area.y, area.w, 336);
                draw_card(c, card, 16, t.card_bg, t.danger);
                self.badge(
                    c,
                    Rect::new(card.x + 24, card.y + 22, 132, 28),
                    "ATTENTION",
                    t.danger_soft,
                    t.danger,
                );
                c.draw_text_ellipsis_sized(
                    Rect::new(card.x + 24, card.y + 62, card.w - 48, 44),
                    FontSize::Xl,
                    t.text,
                    TextAlign::Left,
                    headline,
                );
                let msg_box = Rect::new(card.x + 24, card.y + 122, card.w - 48, 124);
                draw_card(c, msg_box, 12, t.card_alt_bg, t.border);
                c.draw_text_wrapped_sized(
                    Rect::new(msg_box.x + 14, msg_box.y + 10, msg_box.w - 28, msg_box.h - 20),
                    FontSize::Md,
                    t.text_muted,
                    TextAlign::Left,
                    4,
                    detail,
                );
                self.render_thermal_strip(
                    c,
                    Rect::new(card.x + 24, card.y + 266, card.w - 48, 48),
                    t,
                );
                let b1 = Rect::new(area.x, area.y + 350, 337, 60);
                let b2 = Rect::new(area.x + 351, area.y + 350, 337, 60);
                self.btn(
                    c,
                    b1,
                    "Restart Firmware",
                    FontSize::Md,
                    t.btn_active,
                    0xffff_ffff,
                    None,
                    UiAction::RequestConfirm(PendingConfirm::FirmwareRestart),
                );
                self.btn(
                    c,
                    b2,
                    "Restart Klipper",
                    FontSize::Md,
                    t.card_bg,
                    t.text,
                    Some(t.border),
                    UiAction::RequestConfirm(PendingConfirm::KlipperRestart),
                );
            }
            PrinterUiState::PowerLossRecovery { filename, layer } => {
                let card = Rect::new(area.x, area.y, area.w, 336);
                draw_card(c, card, 16, t.card_bg, t.warning);
                self.badge(
                    c,
                    Rect::new(card.x + 24, card.y + 24, 210, 28),
                    "POWER INTERRUPTED",
                    t.warning_soft,
                    t.warning,
                );
                c.draw_text_ellipsis_sized(
                    Rect::new(card.x + 24, card.y + 68, card.w - 48, 44),
                    FontSize::Xl,
                    t.text,
                    TextAlign::Left,
                    "Resume Previous Print?",
                );
                let clean_name = display_gcode_name(filename);
                c.draw_text_ellipsis_sized(
                    Rect::new(card.x + 24, card.y + 128, card.w - 48, 30),
                    FontSize::Lg,
                    t.text_muted,
                    TextAlign::Left,
                    &clean_name,
                );
                c.draw_text_ellipsis_sized(
                    Rect::new(card.x + 24, card.y + 168, card.w - 48, 26),
                    FontSize::Md,
                    t.warning,
                    TextAlign::Left,
                    &format!("Stopped at Layer {layer}"),
                );
                self.render_thermal_strip(
                    c,
                    Rect::new(card.x + 24, card.y + 266, card.w - 48, 48),
                    t,
                );
                let res_r = Rect::new(area.x, area.y + 350, 440, 60);
                let dis_r = Rect::new(area.x + 454, area.y + 350, 234, 60);
                self.btn(
                    c,
                    res_r,
                    "Resume Print",
                    FontSize::Md,
                    t.success,
                    0xffff_ffff,
                    None,
                    UiAction::SendCommand(UiCommand::RunGcode {
                        script: "PLR_RESUME CONFIRM=1".to_string(),
                    }),
                );
                self.btn(
                    c,
                    dis_r,
                    "Discard",
                    FontSize::Md,
                    t.card_bg,
                    t.text,
                    Some(t.border),
                    UiAction::SendCommand(UiCommand::RunGcode {
                        script: "PLR_DISCARD".to_string(),
                    }),
                );
            }
            PrinterUiState::FilamentBusy { stage, unloading } => {
                let card = Rect::new(area.x, area.y, area.w, 336);
                draw_card(c, card, 16, t.card_bg, t.accent);
                self.badge(
                    c,
                    Rect::new(card.x + 24, card.y + 24, 184, 28),
                    if *unloading {
                        "UNLOADING FILAMENT"
                    } else {
                        "LOADING FILAMENT"
                    },
                    t.accent_soft,
                    t.accent,
                );
                c.draw_text_ellipsis_sized(
                    Rect::new(card.x + 24, card.y + 68, card.w - 48, 44),
                    FontSize::Xl,
                    t.text,
                    TextAlign::Left,
                    if *unloading {
                        "Unloading Filament"
                    } else {
                        "Loading Filament"
                    },
                );
                c.draw_text_ellipsis_sized(
                    Rect::new(card.x + 24, card.y + 124, card.w - 48, 28),
                    FontSize::Md,
                    t.text_muted,
                    TextAlign::Left,
                    stage,
                );
                if self.snap.extruder_target > 1.0 {
                    let frac = (self.snap.extruder_temp / self.snap.extruder_target).clamp(0.0, 1.0);
                    c.draw_progress_bar(
                        Rect::new(card.x + 24, card.y + 178, card.w - 48, 14),
                        7,
                        frac,
                        t.card_alt_bg,
                        t.accent,
                    );
                }
                self.render_thermal_strip(
                    c,
                    Rect::new(card.x + 24, card.y + 266, card.w - 48, 48),
                    t,
                );
                let footer = Rect::new(area.x, area.y + 352, area.w, 56);
                draw_card(c, footer, 12, t.card_bg, t.border);
                c.draw_text_ellipsis_sized(
                    footer,
                    FontSize::Md,
                    t.text_muted,
                    TextAlign::Center,
                    "Heating, feeding, and wiping automatically…",
                );
            }
            PrinterUiState::Preparing { stage } => {
                let card = Rect::new(area.x, area.y, area.w, 336);
                draw_card(c, card, 16, t.card_bg, t.accent);
                let is_print = matches!(
                    self.snap.print_state,
                    PrintState::Printing | PrintState::Paused
                );
                self.badge(
                    c,
                    Rect::new(card.x + 24, card.y + 24, 176, 28),
                    if is_print {
                        "PREPARING PRINT"
                    } else {
                        "CALIBRATING"
                    },
                    t.accent_soft,
                    t.accent,
                );
                let headline = friendly_stage_title(stage);
                let head_r = Rect::new(card.x + 24, card.y + 64, card.w - 48, 44);
                c.draw_text_ellipsis_sized(
                    head_r,
                    FontSize::Xl,
                    t.text,
                    TextAlign::Left,
                    headline,
                );
                self.record_label(head_r, FontSize::Xl, headline, "heading");
                if is_print && !self.snap.print_filename.is_empty() {
                    c.draw_text_ellipsis_sized(
                        Rect::new(card.x + 24, card.y + 114, card.w - 48, 26),
                        FontSize::Md,
                        t.text,
                        TextAlign::Left,
                        &display_gcode_name(&self.snap.print_filename),
                    );
                    c.draw_text_wrapped_sized(
                        Rect::new(card.x + 24, card.y + 144, card.w - 48, 42),
                        FontSize::Sm,
                        t.text_muted,
                        TextAlign::Left,
                        2,
                        stage,
                    );
                } else {
                    c.draw_text_wrapped_sized(
                        Rect::new(card.x + 24, card.y + 118, card.w - 48, 56),
                        FontSize::Md,
                        t.text_muted,
                        TextAlign::Left,
                        2,
                        stage,
                    );
                }
                let heat_frac = if self.snap.extruder_target > 1.0 {
                    Some((self.snap.extruder_temp / self.snap.extruder_target).clamp(0.0, 1.0))
                } else if self.snap.bed_target > 1.0 {
                    Some((self.snap.bed_temp / self.snap.bed_target).clamp(0.0, 1.0))
                } else {
                    None
                };
                if is_print {
                    let step_idx = preparing_step_index(stage);
                    let steps = ["Heat", "Clean", "Level", "Prime"];
                    let gap = 10;
                    let total_w = card.w - 48;
                    let seg_w = (total_w - gap * 3) / 4;
                    let bar_y = card.y + 194;
                    for (si, lbl) in steps.iter().enumerate() {
                        let sx = card.x + 24 + (si as i32) * (seg_w + gap);
                        let seg_r = Rect::new(sx, bar_y, seg_w, 10);
                        if si < step_idx {
                            c.fill_rounded_rect(seg_r, 5, t.success);
                        } else if si == step_idx {
                            let fill_frac = if si == 0 {
                                heat_frac.unwrap_or(0.5).max(0.15)
                            } else {
                                0.65
                            };
                            c.draw_progress_bar(seg_r, 5, fill_frac, t.card_alt_bg, t.accent);
                        } else {
                            c.fill_rounded_rect(seg_r, 5, t.card_alt_bg);
                        }
                        let lbl_r = Rect::new(sx, bar_y + 14, seg_w, 20);
                        let lbl_col = if si < step_idx {
                            t.success
                        } else if si == step_idx {
                            t.text
                        } else {
                            t.text_muted
                        };
                        let txt = if si < step_idx {
                            format!("✓ {lbl}")
                        } else {
                            (*lbl).to_string()
                        };
                        c.draw_text_ellipsis_sized(lbl_r, FontSize::Xs, lbl_col, TextAlign::Center, &txt);
                        self.record_label(lbl_r, FontSize::Xs, &txt, "stepper");
                    }
                } else if let Some(frac) = heat_frac {
                    c.draw_progress_bar(
                        Rect::new(card.x + 24, card.y + 202, card.w - 48, 14),
                        7,
                        frac,
                        t.card_alt_bg,
                        t.accent,
                    );
                }
                self.render_thermal_strip(
                    c,
                    Rect::new(card.x + 24, card.y + 266, card.w - 48, 48),
                    t,
                );
                if is_print {
                    let cancel_r = Rect::new(area.x + 454, area.y + 350, 234, 60);
                    let info_r = Rect::new(area.x, area.y + 350, 440, 60);
                    draw_card(c, info_r, 12, t.card_bg, t.border);
                    c.draw_text_ellipsis_sized(
                        info_r,
                        FontSize::Sm,
                        t.text_muted,
                        TextAlign::Center,
                        "Auto-calibration in progress…",
                    );
                    self.btn(
                        c,
                        cancel_r,
                        "Cancel Print",
                        FontSize::Md,
                        t.danger_soft,
                        t.danger,
                        Some(t.danger),
                        UiAction::RequestConfirm(PendingConfirm::PrintCancel),
                    );
                } else {
                    let info_r = Rect::new(area.x, area.y + 352, area.w, 56);
                    draw_card(c, info_r, 12, t.card_bg, t.border);
                    c.draw_text_ellipsis_sized(
                        info_r,
                        FontSize::Md,
                        t.text_muted,
                        TextAlign::Center,
                        "Running automatic calibration…",
                    );
                }
            }
            PrinterUiState::Printing | PrinterUiState::Paused => {
                let paused = *state == PrinterUiState::Paused;
                let card = Rect::new(area.x, area.y, area.w, 336);
                draw_card(
                    c,
                    card,
                    16,
                    t.card_bg,
                    if paused { t.warning } else { t.border },
                );

                // Thumbnail
                let thumb_r = Rect::new(card.x + 18, card.y + 18, 168, 168);
                draw_card(c, thumb_r, 12, t.card_alt_bg, t.border);
                let thumb_rel = self
                    .files
                    .iter()
                    .find(|f| f.path == self.snap.print_filename)
                    .map(|f| f.thumb_rel_path.as_str())
                    .unwrap_or("");
                if !thumb_rel.is_empty() {
                    if let Some(img) = thumbs.get_or_load(thumb_rel, 160, 160) {
                        c.blit_fit(img, thumb_r);
                    }
                } else {
                    c.draw_text_ellipsis_sized(
                        thumb_r,
                        FontSize::Sm,
                        t.text_muted,
                        TextAlign::Center,
                        if paused { "Paused" } else { "Printing" },
                    );
                }

                // Right progress details
                let ix = card.x + 204;
                let iw = card.w - 222;
                let clean_name = display_gcode_name(&self.snap.print_filename);
                c.draw_text_ellipsis_sized(
                    Rect::new(ix, card.y + 20, iw, 30),
                    FontSize::Lg,
                    t.text,
                    TextAlign::Left,
                    &clean_name,
                );

                let pct = (self.snap.print_progress.clamp(0.0, 1.0) * 100.0).round() as u32;
                c.draw_text_tabular_ellipsis_sized(
                    Rect::new(ix, card.y + 56, 150, 44),
                    FontSize::Xl,
                    if paused { t.warning } else { t.accent },
                    TextAlign::Left,
                    &format!("{pct}%"),
                );
                let layer_txt = if self.snap.total_layers > 0 {
                    format!("Layer {} / {}", self.snap.current_layer, self.snap.total_layers)
                } else {
                    format!("Layer {}", self.snap.current_layer)
                };
                c.draw_text_tabular_ellipsis_sized(
                    Rect::new(ix + 160, card.y + 68, iw - 160, 26),
                    FontSize::Md,
                    t.text_muted,
                    TextAlign::Right,
                    &layer_txt,
                );

                c.draw_progress_bar(
                    Rect::new(ix, card.y + 114, iw, 16),
                    8,
                    self.snap.print_progress,
                    t.card_alt_bg,
                    if paused { t.warning } else { t.success },
                );

                let elapsed_s = self.snap.print_duration_s.max(0.0) as u32;
                let eta_s = if self.snap.print_progress > 0.02 && self.snap.print_progress < 1.0 {
                    let total_est = self.snap.print_duration_s / self.snap.print_progress;
                    (total_est - self.snap.print_duration_s).max(0.0) as u32
                } else {
                    0
                };
                c.draw_text_tabular_ellipsis_sized(
                    Rect::new(ix, card.y + 144, iw / 2, 24),
                    FontSize::Sm,
                    t.text_muted,
                    TextAlign::Left,
                    &format!("Elapsed {}", format_duration(elapsed_s)),
                );
                let eta_txt = if eta_s > 0 {
                    format!("{} remaining", format_duration(eta_s))
                } else {
                    "Estimating…".to_string()
                };
                c.draw_text_tabular_ellipsis_sized(
                    Rect::new(ix + iw / 2, card.y + 144, iw / 2, 24),
                    FontSize::Sm,
                    t.text_muted,
                    TextAlign::Right,
                    &eta_txt,
                );

                c.draw_hline(card.x + 18, card.y + 202, card.w - 36, t.border);
                self.render_thermal_strip(
                    c,
                    Rect::new(card.x + 18, card.y + 216, card.w - 36, 48),
                    t,
                );

                // Subtle status caption row (no tweaking metrics)
                let note = if paused {
                    "Print paused — swap filament or resume when ready"
                } else if self.silent_mode {
                    "Quiet Mode active (reduced speed & acceleration)"
                } else if !self.snap.display_message.is_empty()
                    && !self.snap.display_message.contains("Silent mode")
                {
                    self.snap.display_message.as_str()
                } else {
                    "Printing smoothly"
                };
                c.draw_text_ellipsis_sized(
                    Rect::new(card.x + 18, card.y + 280, card.w - 36, 32),
                    FontSize::Sm,
                    if paused { t.warning } else { t.text_muted },
                    TextAlign::Left,
                    note,
                );

                // Bottom action row
                let by = area.y + 350;
                let b1 = Rect::new(area.x, by, 220, 60);
                let b2 = Rect::new(area.x + 234, by, 220, 60);
                let b3 = Rect::new(area.x + 468, by, 220, 60);
                if paused {
                    self.btn(
                        c,
                        b1,
                        "Resume",
                        FontSize::Md,
                        t.success,
                        0xffff_ffff,
                        None,
                        UiAction::SendCommand(UiCommand::PrintResume),
                    );
                    self.btn(
                        c,
                        b2,
                        "Filament",
                        FontSize::Md,
                        t.card_bg,
                        t.text,
                        Some(t.border),
                        UiAction::OpenScreen(Screen::Filament),
                    );
                    self.btn(
                        c,
                        b3,
                        "Cancel",
                        FontSize::Md,
                        t.danger,
                        0xffff_ffff,
                        None,
                        UiAction::RequestConfirm(PendingConfirm::PrintCancel),
                    );
                } else {
                    self.btn(
                        c,
                        b1,
                        "Pause",
                        FontSize::Md,
                        t.warning,
                        0xff11_1827,
                        None,
                        UiAction::SendCommand(UiCommand::PrintPause),
                    );
                    self.btn(
                        c,
                        b2,
                        if self.silent_mode {
                            "Quiet: On"
                        } else {
                            "Quiet Mode"
                        },
                        FontSize::Md,
                        if self.silent_mode {
                            t.accent_soft
                        } else {
                            t.card_bg
                        },
                        if self.silent_mode { t.accent } else { t.text },
                        Some(if self.silent_mode { t.accent } else { t.border }),
                        UiAction::ToggleSilentMode,
                    );
                    self.btn(
                        c,
                        b3,
                        "Cancel",
                        FontSize::Md,
                        t.danger_soft,
                        t.danger,
                        Some(t.danger),
                        UiAction::RequestConfirm(PendingConfirm::PrintCancel),
                    );
                }
            }
            PrinterUiState::Completed | PrinterUiState::Cancelled => {
                let complete = *state == PrinterUiState::Completed;
                let card = Rect::new(area.x, area.y, area.w, 336);
                draw_card(
                    c,
                    card,
                    16,
                    t.card_bg,
                    if complete { t.success } else { t.border },
                );
                self.badge(
                    c,
                    Rect::new(card.x + 24, card.y + 24, 152, 28),
                    if complete {
                        "✓ PRINT COMPLETE"
                    } else {
                        "PRINT CANCELLED"
                    },
                    if complete {
                        t.success_soft
                    } else {
                        t.card_alt_bg
                    },
                    if complete { t.success } else { t.text_muted },
                );
                c.draw_text_ellipsis_sized(
                    Rect::new(card.x + 24, card.y + 68, card.w - 48, 44),
                    FontSize::Xl,
                    t.text,
                    TextAlign::Left,
                    if complete {
                        "Print Finished"
                    } else {
                        "Print Cancelled"
                    },
                );
                let clean = display_gcode_name(&self.snap.print_filename);
                let dur = format_duration(self.snap.print_duration_s.max(0.0) as u32);
                c.draw_text_ellipsis_sized(
                    Rect::new(card.x + 24, card.y + 124, card.w - 48, 28),
                    FontSize::Md,
                    t.text_muted,
                    TextAlign::Left,
                    &format!("{clean} · {dur}"),
                );
                if self.snap.bed_temp >= 45.0 {
                    let cool_r = Rect::new(card.x + 24, card.y + 172, card.w - 48, 36);
                    draw_card(c, cool_r, 10, t.warning_soft, t.warning);
                    c.draw_text_ellipsis_sized(
                        Rect::new(cool_r.x + 12, cool_r.y, cool_r.w - 24, cool_r.h),
                        FontSize::Sm,
                        t.warning,
                        TextAlign::Left,
                        &format!(
                            "Build plate is warm ({:.0}°C) — let it cool before removing",
                            self.snap.bed_temp
                        ),
                    );
                }
                self.render_thermal_strip(
                    c,
                    Rect::new(card.x + 24, card.y + 266, card.w - 48, 48),
                    t,
                );
                let by = area.y + 350;
                let b1 = Rect::new(area.x, by, 220, 60);
                let b2 = Rect::new(area.x + 234, by, 220, 60);
                let b3 = Rect::new(area.x + 468, by, 220, 60);
                self.btn(
                    c,
                    b1,
                    "Print Again",
                    FontSize::Md,
                    t.btn_active,
                    0xffff_ffff,
                    None,
                    UiAction::PrintAgain,
                );
                self.btn(
                    c,
                    b2,
                    "Browse Files",
                    FontSize::Md,
                    t.card_bg,
                    t.text,
                    Some(t.border),
                    UiAction::OpenScreen(Screen::Files),
                );
                self.btn(
                    c,
                    b3,
                    "Done",
                    FontSize::Md,
                    t.card_bg,
                    t.text,
                    Some(t.border),
                    UiAction::DismissFinished,
                );
            }
            PrinterUiState::Ready | PrinterUiState::Cooling | PrinterUiState::PowerSave => {
                let hero = Rect::new(area.x, area.y, area.w, 250);
                draw_card(c, hero, 16, t.card_bg, t.border);

                let (headline, subtitle, dot_col) = match state {
                    PrinterUiState::Cooling => (
                        "Cooling Down",
                        "Heaters are off and cooling safely",
                        t.warning,
                    ),
                    PrinterUiState::PowerSave => (
                        "Power Save",
                        "Heaters, fans, light, and motors are off",
                        t.text_muted,
                    ),
                    _ => (
                        "Ready to Print",
                        "Auto-calibration runs cleanly before each print",
                        t.success,
                    ),
                };

                c.draw_circle_filled(hero.x + 28, hero.y + 36, 6, dot_col);
                c.draw_text_ellipsis_sized(
                    Rect::new(hero.x + 44, hero.y + 14, hero.w - 64, 44),
                    FontSize::Xl,
                    t.text,
                    TextAlign::Left,
                    headline,
                );
                c.draw_text_ellipsis_sized(
                    Rect::new(hero.x + 24, hero.y + 64, hero.w - 48, 24),
                    FontSize::Sm,
                    t.text_muted,
                    TextAlign::Left,
                    subtitle,
                );

                // Two informative status chips: Active Filament & Installed Nozzle
                let chip_y = hero.y + 104;
                let chip_w = 314;
                let fil_chip = Rect::new(hero.x + 22, chip_y, chip_w, 66);
                let noz_chip = Rect::new(hero.x + 22 + chip_w + 16, chip_y, chip_w, 66);

                let (fil_title, fil_sub, fil_col) = self.home_filament_summary(t);
                draw_card(c, fil_chip, 12, t.card_alt_bg, t.border);
                draw_swatch_circle(c, fil_chip.x + 24, fil_chip.y + 33, 10, fil_col, t.border);
                c.draw_text_ellipsis_sized(
                    Rect::new(fil_chip.x + 46, fil_chip.y + 10, fil_chip.w - 72, 24),
                    FontSize::Md,
                    t.text,
                    TextAlign::Left,
                    &fil_title,
                );
                c.draw_text_ellipsis_sized(
                    Rect::new(fil_chip.x + 46, fil_chip.y + 36, fil_chip.w - 72, 20),
                    FontSize::Sm,
                    t.text_muted,
                    TextAlign::Left,
                    &fil_sub,
                );
                c.draw_text_ellipsis_sized(
                    Rect::new(fil_chip.x + fil_chip.w - 26, fil_chip.y, 18, fil_chip.h),
                    FontSize::Lg,
                    t.text_muted,
                    TextAlign::Center,
                    "›",
                );
                self.hit_map
                    .push(fil_chip, UiAction::OpenScreen(Screen::Filament));

                draw_card(c, noz_chip, 12, t.card_alt_bg, t.border);
                c.draw_text_ellipsis_sized(
                    Rect::new(noz_chip.x + 18, noz_chip.y + 10, noz_chip.w - 44, 24),
                    FontSize::Md,
                    t.text,
                    TextAlign::Left,
                    &format!("{:.1} mm Nozzle", self.installed_nozzle_mm()),
                );
                c.draw_text_ellipsis_sized(
                    Rect::new(noz_chip.x + 18, noz_chip.y + 36, noz_chip.w - 44, 20),
                    FontSize::Sm,
                    t.text_muted,
                    TextAlign::Left,
                    "Tap to change in Settings",
                );
                c.draw_text_ellipsis_sized(
                    Rect::new(noz_chip.x + noz_chip.w - 26, noz_chip.y, 18, noz_chip.h),
                    FontSize::Lg,
                    t.text_muted,
                    TextAlign::Center,
                    "›",
                );
                self.hit_map
                    .push(noz_chip, UiAction::OpenScreen(Screen::Settings));

                // Quiet read-only thermal strip
                self.render_thermal_strip(
                    c,
                    Rect::new(hero.x + 22, hero.y + 186, hero.w - 44, 46),
                    t,
                );

                // Bottom 3 spacious Apple-style action cards
                let act_y = area.y + 266;
                let act_h = 146;
                let act_w = 220;
                let a1 = Rect::new(area.x, act_y, act_w, act_h);
                let a2 = Rect::new(area.x + act_w + 14, act_y, act_w, act_h);
                let a3 = Rect::new(area.x + (act_w + 14) * 2, act_y, act_w, act_h);

                // Print Card (Primary Accent)
                c.fill_rounded_rect(a1, 16, t.btn_active);
                let p_title = Rect::new(a1.x + 16, a1.y + 38, a1.w - 32, 32);
                let p_sub = Rect::new(a1.x + 16, a1.y + 78, a1.w - 32, 24);
                c.draw_text_ellipsis_sized(p_title, FontSize::Lg, 0xffff_ffff, TextAlign::Center, "Print");
                let files_sub = if self.files.is_empty() {
                    "Browse G-code".to_string()
                } else {
                    format!("{} files ready", self.files.len())
                };
                c.draw_text_ellipsis_sized(p_sub, FontSize::Sm, 0xddff_ffff, TextAlign::Center, &files_sub);
                self.record_label(p_title, FontSize::Lg, "Print", "button");
                self.record_label(p_sub, FontSize::Sm, &files_sub, "button");
                self.hit_map.push(a1, UiAction::OpenScreen(Screen::Files));

                // Filament Card
                draw_card(c, a2, 16, t.card_bg, t.border);
                let f_title = Rect::new(a2.x + 16, a2.y + 38, a2.w - 32, 32);
                let f_sub = Rect::new(a2.x + 16, a2.y + 78, a2.w - 32, 24);
                c.draw_text_ellipsis_sized(f_title, FontSize::Lg, t.text, TextAlign::Center, "Filament");
                let f_sub_txt = "Load, unload & set";
                c.draw_text_ellipsis_sized(f_sub, FontSize::Sm, t.text_muted, TextAlign::Center, f_sub_txt);
                self.record_label(f_title, FontSize::Lg, "Filament", "button");
                self.record_label(f_sub, FontSize::Sm, f_sub_txt, "button");
                self.hit_map
                    .push(a2, UiAction::OpenScreen(Screen::Filament));

                // Power Save / Sleep Card
                draw_card(c, a3, 16, t.card_bg, t.border);
                let s_title = Rect::new(a3.x + 16, a3.y + 38, a3.w - 32, 32);
                let s_sub = Rect::new(a3.x + 16, a3.y + 78, a3.w - 32, 24);
                c.draw_text_ellipsis_sized(s_title, FontSize::Lg, t.text, TextAlign::Center, "Power Save");
                let s_sub_txt = "Standby & sleep";
                c.draw_text_ellipsis_sized(s_sub, FontSize::Sm, t.text_muted, TextAlign::Center, s_sub_txt);
                self.record_label(s_title, FontSize::Lg, "Power Save", "button");
                self.record_label(s_sub, FontSize::Sm, s_sub_txt, "button");
                self.hit_map.push(a3, UiAction::EnterPowerSave);
            }
        }
    }

    fn home_filament_summary(&self, t: &Theme) -> (String, String, u32) {
        if !self.snap.cfs_connected {
            let (mat, _, col) = self.rear_spool_display();
            let sub = if self.snap.filament_detected {
                "Rear spool · Ready".to_string()
            } else {
                "Rear spool · Empty".to_string()
            };
            (mat, sub, col)
        } else if !self.snap.active_slot.is_empty() {
            if let Some(s) = self
                .snap
                .cfs_slots
                .iter()
                .find(|s| s.name.eq_ignore_ascii_case(&self.snap.active_slot))
            {
                let mat = if s.material.is_empty() {
                    "Loaded".to_string()
                } else {
                    s.material.clone()
                };
                let col = if s.color_rgb != 0 {
                    0xff00_0000 | s.color_rgb
                } else {
                    t.accent
                };
                return (mat, format!("CFS Slot {} · Active", s.name), col);
            }
            (
                format!("Slot {}", self.snap.active_slot),
                "CFS Active".to_string(),
                t.accent,
            )
        } else {
            (
                "No Filament".to_string(),
                "Tap to load a slot".to_string(),
                t.text_muted,
            )
        }
    }

    fn render_files(&mut self, c: &mut Canvas, area: Rect, t: &Theme, thumbs: &mut ThumbCache) {
        let bar = Rect::new(area.x, area.y, area.w, 44);
        draw_card(c, bar, 12, t.card_bg, t.border);
        let pages = (self.files.len().saturating_sub(1) / 6) + 1;
        c.draw_text_ellipsis_sized(
            Rect::new(bar.x + 14, bar.y, 210, bar.h),
            FontSize::Md,
            t.text,
            TextAlign::Left,
            &format!("Files ({}) · {}/{}", self.files.len(), self.file_page + 1, pages),
        );

        let sort_r = Rect::new(bar.x + 240, bar.y + 5, 132, 34);
        let ref_r = Rect::new(bar.x + 380, bar.y + 5, 96, 34);
        let prev_r = Rect::new(bar.x + 484, bar.y + 5, 94, 34);
        let next_r = Rect::new(bar.x + 586, bar.y + 5, 94, 34);

        let sort_lbl = match self.file_sort {
            FileSort::Recent => "Sort: Recent",
            FileSort::Name => "Sort: Name",
        };
        self.btn(
            c,
            sort_r,
            sort_lbl,
            FontSize::Sm,
            t.btn_bg,
            t.text,
            Some(t.border),
            UiAction::ToggleFileSort,
        );
        self.btn(
            c,
            ref_r,
            "Refresh",
            FontSize::Sm,
            t.btn_bg,
            t.text,
            Some(t.border),
            UiAction::RefreshFiles,
        );
        let can_prev = self.file_page > 0;
        let can_next = self.file_page + 1 < pages;
        self.btn(
            c,
            prev_r,
            "← Prev",
            FontSize::Sm,
            t.btn_bg,
            if can_prev { t.text } else { t.text_muted },
            Some(t.border),
            UiAction::FilesPage(-1),
        );
        self.btn(
            c,
            next_r,
            "Next →",
            FontSize::Sm,
            t.btn_bg,
            if can_next { t.text } else { t.text_muted },
            Some(t.border),
            UiAction::FilesPage(1),
        );

        if self.files.is_empty() {
            let empty_r = Rect::new(area.x, area.y + 56, area.w, area.h - 56);
            draw_card(c, empty_r, 16, t.card_bg, t.border);
            c.draw_text_ellipsis_sized(
                empty_r,
                FontSize::Md,
                t.text_muted,
                TextAlign::Center,
                "No G-code files found — send a print from OrcaSlicer",
            );
            return;
        }

        let start = self.file_page * 6;
        let cw = 220;
        let ch = 164;
        for slot in 0..6usize {
            let idx = start + slot;
            if idx >= self.files.len() {
                break;
            }
            let col = (slot % 3) as i32;
            let row = (slot / 3) as i32;
            let cr = Rect::new(
                area.x + col * (cw + 14),
                area.y + 52 + row * (ch + 10),
                cw,
                ch,
            );
            let f = self.files[idx].clone();
            let mat_mm = self.check_file_material_mismatch(&f);
            let noz_mm = self.check_file_nozzle_mismatch(&f);
            let has_warn = mat_mm.is_some() || noz_mm.is_some();
            let file_mat = parse_slicer_material_list(&f.filament_type)
                .into_iter()
                .next()
                .unwrap_or_default();

            draw_card(
                c,
                cr,
                14,
                t.card_bg,
                if has_warn { t.warning } else { t.border },
            );

            let thumb_r = Rect::new(cr.x + 8, cr.y + 8, cw - 16, 92);
            draw_card(c, thumb_r, 10, t.card_alt_bg, t.border);
            if !f.thumb_rel_path.is_empty() {
                if let Some(img) = thumbs.get_or_load(&f.thumb_rel_path, 196, 92) {
                    c.blit_fit(img, thumb_r);
                } else {
                    c.draw_text_ellipsis_sized(
                        thumb_r,
                        FontSize::Sm,
                        t.text_muted,
                        TextAlign::Center,
                        "G-code",
                    );
                }
            } else {
                c.draw_text_ellipsis_sized(
                    thumb_r,
                    FontSize::Sm,
                    t.text_muted,
                    TextAlign::Center,
                    "G-code",
                );
            }

            if let Some(ref nm) = noz_mm {
                self.badge(
                    c,
                    Rect::new(thumb_r.x + 6, thumb_r.y + 6, 68, 22),
                    &format!("! {:.1}mm", nm.file_nozzle_mm),
                    t.warning,
                    0xff11_1827,
                );
            }
            if !file_mat.is_empty() {
                let badge_txt = if mat_mm.is_some() {
                    format!("! {file_mat}")
                } else {
                    file_mat.clone()
                };
                self.badge(
                    c,
                    Rect::new(thumb_r.x + thumb_r.w - 68, thumb_r.y + 6, 62, 22),
                    &badge_txt,
                    if mat_mm.is_some() {
                        t.warning
                    } else {
                        t.card_bg
                    },
                    if mat_mm.is_some() {
                        0xff11_1827
                    } else {
                        t.text
                    },
                );
            }

            let clean_name = display_gcode_name(&f.path);
            c.draw_text_ellipsis_sized(
                Rect::new(cr.x + 10, cr.y + 108, cw - 20, 24),
                FontSize::Md,
                t.text,
                TextAlign::Left,
                &clean_name,
            );
            let meta_line = if let Some(ref mm) = mat_mm {
                format!("Needs {} (loaded {})", mm.file_material, mm.slot_material)
            } else if let Some(ref nm) = noz_mm {
                format!(
                    "Needs {:.1} mm (have {:.1} mm)",
                    nm.file_nozzle_mm, nm.installed_nozzle_mm
                )
            } else if f.nozzle_diameter > 0.05 {
                format!(
                    "{} · {:.1} mm",
                    format_duration(f.estimated_time_s),
                    f.nozzle_diameter
                )
            } else {
                format_duration(f.estimated_time_s)
            };
            c.draw_text_ellipsis_sized(
                Rect::new(cr.x + 10, cr.y + 136, cw - 20, 20),
                FontSize::Sm,
                if has_warn { t.warning } else { t.text_muted },
                TextAlign::Left,
                &meta_line,
            );
            self.hit_map.push(cr, UiAction::SelectFile(idx));
        }

        // Centered iOS-style page indicator dots when multiple pages exist
        if pages > 1 {
            let visible_pages = pages.min(12);
            let active_dot = self.file_page.min(visible_pages - 1);
            let dot_h = 6;
            let dot_gap = 8;
            let total_w: i32 = (0..visible_pages)
                .map(|p| if p == active_dot { 18 } else { 6 })
                .sum::<i32>()
                + ((visible_pages as i32 - 1) * dot_gap);
            let mut dx = area.x + (area.w - total_w) / 2;
            let dy = area.y + area.h - 10;
            for p in 0..visible_pages {
                let is_cur = p == active_dot;
                let dw = if is_cur { 18 } else { 6 };
                c.fill_rounded_rect(
                    Rect::new(dx, dy, dw, dot_h),
                    3,
                    if is_cur { t.accent } else { t.border },
                );
                dx += dw + dot_gap;
            }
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

        let left_r = Rect::new(area.x, area.y, 286, area.h);
        draw_card(c, left_r, 16, t.card_bg, t.border);
        let thumb_r = Rect::new(left_r.x + 14, left_r.y + 14, 258, 258);
        draw_card(c, thumb_r, 12, t.card_alt_bg, t.border);
        if !f.thumb_rel_path.is_empty() {
            if let Some(img) = thumbs.get_or_load(&f.thumb_rel_path, 248, 248) {
                c.blit_fit(img, thumb_r);
            }
        } else {
            c.draw_text_ellipsis_sized(
                thumb_r,
                FontSize::Md,
                t.text_muted,
                TextAlign::Center,
                "No Preview",
            );
        }

        let clean_name = display_gcode_name(&f.path);
        c.draw_text_wrapped_sized(
            Rect::new(left_r.x + 14, left_r.y + 286, 258, 56),
            FontSize::Md,
            t.text,
            TextAlign::Left,
            2,
            &clean_name,
        );
        let mb = (f.size_bytes as f32) / (1024.0 * 1024.0);
        c.draw_text_ellipsis_sized(
            Rect::new(left_r.x + 14, left_r.y + 356, 258, 22),
            FontSize::Sm,
            t.text_muted,
            TextAlign::Left,
            &format!("{} layers · {:.1} MB", f.layer_count, mb),
        );

        let right_r = Rect::new(area.x + 300, area.y, 388, area.h);
        draw_card(c, right_r, 16, t.card_bg, t.border);

        let mat_mm = self.check_file_material_mismatch(&f);
        let noz_mm = self.check_file_nozzle_mismatch(&f);
        let has_warn = mat_mm.is_some() || noz_mm.is_some();

        c.draw_text_ellipsis_sized(
            Rect::new(right_r.x + 18, right_r.y + 16, right_r.w - 36, 30),
            FontSize::Lg,
            t.text,
            TextAlign::Left,
            if has_warn {
                "Review Before Printing"
            } else {
                "Print Summary"
            },
        );

        let file_mat = parse_slicer_material_list(&f.filament_type)
            .into_iter()
            .next()
            .unwrap_or_else(|| "Not set".to_string());
        let (mat_val, mat_col) = if let Some(ref mm) = mat_mm {
            (
                format!("{} (Slot {}: {})", mm.file_material, mm.slot, mm.slot_material),
                t.warning,
            )
        } else if file_mat != "Not set" {
            (format!("{file_mat} ✓"), t.success)
        } else {
            (file_mat, t.text_muted)
        };

        let (noz_val, noz_col) = if let Some(ref nm) = noz_mm {
            (
                format!(
                    "{:.1} mm (have {:.1} mm)",
                    nm.file_nozzle_mm, nm.installed_nozzle_mm
                ),
                t.warning,
            )
        } else if f.nozzle_diameter > 0.05 {
            (format!("{:.1} mm ✓", f.nozzle_diameter), t.success)
        } else {
            (format!("{:.1} mm", self.installed_nozzle_mm()), t.text_muted)
        };

        let rows = [
            ("Time", format_duration(f.estimated_time_s), t.text),
            ("Filament", format!("{:.2} m", f.filament_total_mm / 1000.0), t.text),
            ("Material", mat_val, mat_col),
            ("Nozzle", noz_val, noz_col),
            (
                "First Layer",
                format!(
                    "{:.0}°C / {:.0}°C",
                    f.first_layer_extruder_temp, f.first_layer_bed_temp
                ),
                t.text_muted,
            ),
        ];

        for (ri, (k, v, vc)) in rows.into_iter().enumerate() {
            let ry = right_r.y + 58 + (ri as i32) * 44;
            if ri > 0 {
                c.draw_hline(right_r.x + 18, ry, right_r.w - 36, t.border);
            }
            c.draw_text_ellipsis_sized(
                Rect::new(right_r.x + 18, ry, 118, 44),
                FontSize::Sm,
                t.text_muted,
                TextAlign::Left,
                k,
            );
            c.draw_text_ellipsis_sized(
                Rect::new(right_r.x + 136, ry, right_r.w - 154, 44),
                FontSize::Sm,
                vc,
                TextAlign::Right,
                &v,
            );
        }

        let print_busy = matches!(
            self.snap.print_state,
            PrintState::Printing | PrintState::Paused
        );
        let notice_r = Rect::new(right_r.x + 16, right_r.y + 290, right_r.w - 32, 36);
        if print_busy {
            draw_card(c, notice_r, 10, t.warning_soft, t.warning);
            c.draw_text_ellipsis_sized(
                notice_r,
                FontSize::Sm,
                t.warning,
                TextAlign::Center,
                "Another print is active — cancel it first",
            );
        } else if !self.snap.cfs_connected && !self.snap.filament_detected {
            draw_card(c, notice_r, 10, t.warning_soft, t.warning);
            c.draw_text_ellipsis_sized(
                notice_r,
                FontSize::Sm,
                t.warning,
                TextAlign::Center,
                "No filament detected at toolhead sensor",
            );
        } else if !has_warn {
            c.draw_text_ellipsis_sized(
                notice_r,
                FontSize::Sm,
                t.text_muted,
                TextAlign::Center,
                "Auto bed mesh & prime calibration included",
            );
        }

        let by = right_r.y + right_r.h - 68;
        let back_r = Rect::new(right_r.x + 16, by, 92, 52);
        let del_r = Rect::new(right_r.x + 118, by, 96, 52);
        let start_r = Rect::new(right_r.x + 224, by, 148, 52);

        self.btn(
            c,
            back_r,
            "Back",
            FontSize::Md,
            t.btn_bg,
            t.text,
            Some(t.border),
            UiAction::OpenScreen(Screen::Files),
        );
        self.btn(
            c,
            del_r,
            "Delete",
            FontSize::Md,
            t.danger_soft,
            t.danger,
            Some(t.danger),
            UiAction::RequestDeleteFile(idx),
        );
        let (start_lbl, start_bg, start_fg) = if print_busy {
            ("Busy", t.card_alt_bg, t.text_muted)
        } else if has_warn {
            ("Review & Go", t.warning, 0xff11_1827)
        } else {
            ("Start Print", t.success, 0xffff_ffff)
        };
        self.btn(
            c,
            start_r,
            start_lbl,
            FontSize::Md,
            start_bg,
            start_fg,
            if print_busy { Some(t.border) } else { None },
            UiAction::StartPreviewPrint(idx),
        );
    }

    fn render_filament(
        &mut self,
        c: &mut Canvas,
        area: Rect,
        t: &Theme,
        state: &PrinterUiState,
    ) {
        let (mat_name, mat_temp, mat_color) = self.rear_spool_display();
        let mat_fam = canonical_material_family(&mat_name);

        if !self.snap.cfs_connected {
            // Pure, serene Rear-Spool workflow — zero dead CFS boxes!
            let hero = Rect::new(area.x, area.y, area.w, 118);
            draw_card(c, hero, 16, t.card_bg, t.border);

            draw_swatch_rounded(
                c,
                Rect::new(hero.x + 20, hero.y + 30, 58, 58),
                14,
                mat_color,
                t.border,
            );
            c.draw_text_ellipsis_sized(
                Rect::new(hero.x + 94, hero.y + 20, 320, 20),
                FontSize::Sm,
                t.text_muted,
                TextAlign::Left,
                "Rear Spool",
            );
            c.draw_text_ellipsis_sized(
                Rect::new(hero.x + 94, hero.y + 42, 320, 32),
                FontSize::Lg,
                t.text,
                TextAlign::Left,
                &format!("{mat_name} · {mat_temp}°C"),
            );
            let guide = if let PrinterUiState::FilamentBusy { stage, .. } = state {
                stage.as_str()
            } else if self.snap.filament_detected {
                "Filament detected at extruder sensor"
            } else {
                "Push filament from rear holder until it stops at extruder"
            };
            c.draw_text_ellipsis_sized(
                Rect::new(hero.x + 94, hero.y + 80, hero.w - 114, 22),
                FontSize::Sm,
                if self.snap.filament_detected {
                    t.success
                } else {
                    t.warning
                },
                TextAlign::Left,
                guide,
            );

            self.badge(
                c,
                Rect::new(hero.x + hero.w - 166, hero.y + 24, 146, 28),
                if self.snap.filament_detected {
                    "SENSOR: READY"
                } else {
                    "SENSOR: EMPTY"
                },
                if self.snap.filament_detected {
                    t.success_soft
                } else {
                    t.warning_soft
                },
                if self.snap.filament_detected {
                    t.success
                } else {
                    t.warning
                },
            );

            // Material picker card (7 polymers in one crisp row)
            let picker = Rect::new(area.x, area.y + 130, area.w, 130);
            draw_card(c, picker, 16, t.card_bg, t.border);
            c.draw_text_ellipsis_sized(
                Rect::new(picker.x + 18, picker.y + 14, 240, 24),
                FontSize::Md,
                t.text,
                TextAlign::Left,
                "Select Material",
            );
            c.draw_text_ellipsis_sized(
                Rect::new(picker.x + 280, picker.y + 14, picker.w - 298, 24),
                FontSize::Sm,
                t.text_muted,
                TextAlign::Right,
                "Synced with Klipper & Mainsail",
            );

            let pw = 88;
            let pgap = 8;
            let px0 = picker.x + 12;
            for (mi, &(m_lbl, _, m_col)) in SPOOL_MATERIALS.iter().enumerate() {
                let pr = Rect::new(px0 + (mi as i32) * (pw + pgap), picker.y + 52, pw, 60);
                let sel = m_lbl == mat_fam;
                draw_card(
                    c,
                    pr,
                    12,
                    if sel { t.btn_active } else { t.card_alt_bg },
                    if sel { t.btn_active } else { t.border },
                );
                draw_swatch_circle(
                    c,
                    pr.x + pr.w / 2,
                    pr.y + 18,
                    5,
                    if sel { 0xffff_ffff } else { m_col },
                    if sel { 0x66ff_ffff } else { t.border },
                );
                let lbl_r = Rect::new(pr.x + 4, pr.y + 30, pr.w - 8, 24);
                c.draw_text_ellipsis_sized(
                    lbl_r,
                    FontSize::Md,
                    if sel { 0xffff_ffff } else { t.text },
                    TextAlign::Center,
                    m_lbl,
                );
                self.record_label(lbl_r, FontSize::Md, m_lbl, "button");
                self.hit_map.push(pr, UiAction::SetSpoolMaterial(m_lbl));
            }

            // Big Load & Unload primary action cards
            let ay = area.y + 272;
            let ah = 140;
            let aw = 337;
            let load_r = Rect::new(area.x, ay, aw, ah);
            let unload_r = Rect::new(area.x + aw + 14, ay, aw, ah);

            let load_primary = self.snap.filament_detected;
            draw_card(
                c,
                load_r,
                16,
                if load_primary { t.btn_active } else { t.card_bg },
                if load_primary { t.btn_active } else { t.border },
            );
            let lt_r = Rect::new(load_r.x + 18, load_r.y + 36, load_r.w - 36, 32);
            let ls_r = Rect::new(load_r.x + 18, load_r.y + 76, load_r.w - 36, 24);
            let ls_txt = format!("Heat to {mat_temp}°C, feed & purge");
            c.draw_text_ellipsis_sized(
                lt_r,
                FontSize::Lg,
                if load_primary { 0xffff_ffff } else { t.text },
                TextAlign::Center,
                "Load Filament",
            );
            c.draw_text_ellipsis_sized(
                ls_r,
                FontSize::Sm,
                if load_primary { 0xddff_ffff } else { t.text_muted },
                TextAlign::Center,
                &ls_txt,
            );
            self.record_label(lt_r, FontSize::Lg, "Load Filament", "button");
            self.record_label(ls_r, FontSize::Sm, &ls_txt, "button");
            self.hit_map.push(
                load_r,
                UiAction::LoadFilament {
                    slot: Some("E".to_string()),
                },
            );

            draw_card(c, unload_r, 16, t.card_bg, t.border);
            let ut_r = Rect::new(unload_r.x + 18, unload_r.y + 36, unload_r.w - 36, 32);
            let us_r = Rect::new(unload_r.x + 18, unload_r.y + 76, unload_r.w - 36, 24);
            let us_txt = format!("Heat to {mat_temp}°C, cut & retract");
            c.draw_text_ellipsis_sized(
                ut_r,
                FontSize::Lg,
                t.text,
                TextAlign::Center,
                "Unload Filament",
            );
            c.draw_text_ellipsis_sized(
                us_r,
                FontSize::Sm,
                t.text_muted,
                TextAlign::Center,
                &us_txt,
            );
            self.record_label(ut_r, FontSize::Lg, "Unload Filament", "button");
            self.record_label(us_r, FontSize::Sm, &us_txt, "button");
            self.hit_map.push(unload_r, UiAction::UnloadFilament);
            return;
        }

        // CFS Connected view: clean 4-slot A–D cards + compact Rear Spool (E) card
        let hdr = Rect::new(area.x, area.y, area.w, 44);
        draw_card(c, hdr, 12, t.card_bg, t.border);
        let active_txt = if self.snap.active_slot.is_empty() {
            "CFS Filament · Unloaded".to_string()
        } else {
            format!("CFS Filament · Active Slot {}", self.snap.active_slot)
        };
        c.draw_text_ellipsis_sized(
            Rect::new(hdr.x + 14, hdr.y, 480, hdr.h),
            FontSize::Md,
            t.text,
            TextAlign::Left,
            &active_txt,
        );
        let unl_r = Rect::new(hdr.x + hdr.w - 156, hdr.y + 5, 148, 34);
        self.btn(
            c,
            unl_r,
            if self.is_rear_spool_unload() {
                "Unload Spool"
            } else {
                "Unload CFS"
            },
            FontSize::Sm,
            t.btn_bg,
            t.text,
            Some(t.border),
            UiAction::UnloadFilament,
        );

        let slot_names = ["A", "B", "C", "D"];
        let sw = 163;
        let sgap = 12;
        for (idx, sname) in slot_names.iter().enumerate() {
            let sr = Rect::new(area.x + (idx as i32) * (sw + sgap), area.y + 54, sw, 206);
            let slot = self
                .snap
                .cfs_slots
                .iter()
                .find(|s| s.name.eq_ignore_ascii_case(sname))
                .cloned()
                .unwrap_or(CfsSlotInfo {
                    name: (*sname).to_string(),
                    material: String::new(),
                    color_rgb: 0x334155,
                    loaded: false,
                    remaining_pct: 0,
                    temp_c: 0.0,
                    humidity_pct: 0,
                });
            let active = self.snap.active_slot.eq_ignore_ascii_case(sname);
            draw_card(
                c,
                sr,
                14,
                t.card_bg,
                if active { t.success } else { t.border },
            );
            let swatch = if slot.color_rgb != 0 {
                0xff00_0000 | slot.color_rgb
            } else {
                t.card_alt_bg
            };
            draw_swatch_rounded(
                c,
                Rect::new(sr.x + 12, sr.y + 12, sr.w - 24, 16),
                6,
                swatch,
                t.border,
            );
            c.draw_text_ellipsis_sized(
                Rect::new(sr.x + 12, sr.y + 36, 80, 22),
                FontSize::Sm,
                t.text_muted,
                TextAlign::Left,
                &format!("Slot {sname}"),
            );
            if active {
                self.badge(
                    c,
                    Rect::new(sr.x + sr.w - 70, sr.y + 36, 58, 22),
                    "Active",
                    t.success_soft,
                    t.success,
                );
            }
            let mat_lbl = if slot.material.is_empty() {
                "Empty"
            } else {
                slot.material.as_str()
            };
            c.draw_text_ellipsis_sized(
                Rect::new(sr.x + 12, sr.y + 68, sr.w - 24, 30),
                FontSize::Lg,
                if slot.material.is_empty() {
                    t.text_muted
                } else {
                    t.text
                },
                TextAlign::Left,
                mat_lbl,
            );
            c.draw_text_ellipsis_sized(
                Rect::new(sr.x + 12, sr.y + 106, sr.w - 24, 22),
                FontSize::Sm,
                t.text_muted,
                TextAlign::Left,
                &format!("{:.0}°C · {}% RH", slot.temp_c, slot.humidity_pct),
            );
            let l_r = Rect::new(sr.x + 12, sr.y + 148, sr.w - 24, 44);
            self.btn(
                c,
                l_r,
                if active { "Reload" } else { "Load" },
                FontSize::Md,
                if active { t.success } else { t.btn_bg },
                if active { 0xffff_ffff } else { t.text },
                if active { None } else { Some(t.border) },
                UiAction::LoadFilament {
                    slot: Some((*sname).to_string()),
                },
            );
        }

        // Bottom Rear Spool (Slot E) card
        let rear_box = Rect::new(area.x, area.y + 272, area.w, 140);
        draw_card(c, rear_box, 16, t.card_bg, t.border);
        draw_swatch_circle(c, rear_box.x + 24, rear_box.y + 28, 8, mat_color, t.border);
        c.draw_text_ellipsis_sized(
            Rect::new(rear_box.x + 42, rear_box.y + 12, 260, 32),
            FontSize::Md,
            t.text,
            TextAlign::Left,
            &format!("Rear Spool (E) · {mat_name}"),
        );
        self.badge(
            c,
            Rect::new(rear_box.x + 318, rear_box.y + 16, 134, 26),
            if self.snap.filament_detected {
                "Sensor: Ready"
            } else {
                "Sensor: Empty"
            },
            if self.snap.filament_detected {
                t.success_soft
            } else {
                t.card_alt_bg
            },
            if self.snap.filament_detected {
                t.success
            } else {
                t.text_muted
            },
        );
        let load_e_r = Rect::new(rear_box.x + rear_box.w - 150, rear_box.y + 10, 136, 38);
        self.btn(
            c,
            load_e_r,
            "Load Rear",
            FontSize::Sm,
            t.btn_active,
            0xffff_ffff,
            None,
            UiAction::LoadFilament {
                slot: Some("E".to_string()),
            },
        );

        let pw = 88;
        let pgap = 8;
        for (mi, &(m_lbl, _, _)) in SPOOL_MATERIALS.iter().enumerate() {
            let pr = Rect::new(
                rear_box.x + 12 + (mi as i32) * (pw + pgap),
                rear_box.y + 72,
                pw,
                52,
            );
            let sel = m_lbl == mat_fam;
            self.btn(
                c,
                pr,
                m_lbl,
                FontSize::Sm,
                if sel { t.btn_active } else { t.card_alt_bg },
                if sel { 0xffff_ffff } else { t.text },
                if sel { None } else { Some(t.border) },
                UiAction::SetSpoolMaterial(m_lbl),
            );
        }
    }

    fn render_settings(&mut self, c: &mut Canvas, area: Rect, t: &Theme) {
        let col_w = 337;
        let lx = area.x;
        let rx = area.x + col_w + 14;

        // LEFT COLUMN
        // Card 1: Nozzle Size (h=106)
        let noz_card = Rect::new(lx, area.y, col_w, 106);
        draw_card(c, noz_card, 14, t.card_bg, t.border);
        c.draw_text_ellipsis_sized(
            Rect::new(noz_card.x + 14, noz_card.y + 12, 180, 22),
            FontSize::Md,
            t.text,
            TextAlign::Left,
            "Nozzle Size",
        );
        let cur_noz = self.installed_nozzle_mm();
        self.badge(
            c,
            Rect::new(noz_card.x + col_w - 86, noz_card.y + 11, 72, 24),
            &format!("{cur_noz:.1} mm"),
            t.accent_soft,
            t.accent,
        );
        for (ni, &size_mm) in NOZZLE_SIZES_MM.iter().enumerate() {
            let nr = Rect::new(noz_card.x + 14 + (ni as i32) * 79, noz_card.y + 48, 72, 44);
            let sel = (cur_noz - size_mm).abs() < 0.03;
            self.btn(
                c,
                nr,
                &format!("{size_mm:.1}"),
                FontSize::Md,
                if sel { t.btn_active } else { t.card_alt_bg },
                if sel { 0xffff_ffff } else { t.text },
                if sel { None } else { Some(t.border) },
                UiAction::RequestNozzleSize(size_mm),
            );
        }

        // Card 2: Display (h=142)
        let disp_card = Rect::new(lx, area.y + 116, col_w, 142);
        draw_card(c, disp_card, 14, t.card_bg, t.border);
        c.draw_text_ellipsis_sized(
            Rect::new(disp_card.x + 14, disp_card.y + 12, 180, 22),
            FontSize::Md,
            t.text,
            TextAlign::Left,
            "Brightness",
        );
        c.draw_text_ellipsis_sized(
            Rect::new(disp_card.x + col_w - 74, disp_card.y + 12, 60, 22),
            FontSize::Sm,
            t.text_muted,
            TextAlign::Right,
            &format!("{}%", self.settings.brightness_pct),
        );
        for (bi, pct) in [20u8, 40, 60, 80, 100].into_iter().enumerate() {
            let br = Rect::new(disp_card.x + 14 + (bi as i32) * 63, disp_card.y + 42, 57, 38);
            let act = self.settings.brightness_pct == pct;
            self.btn(
                c,
                br,
                &format!("{pct}%"),
                FontSize::Sm,
                if act { t.btn_active } else { t.card_alt_bg },
                if act { 0xffff_ffff } else { t.text },
                if act { None } else { Some(t.border) },
                UiAction::SetBrightness(pct),
            );
        }
        c.draw_hline(disp_card.x + 14, disp_card.y + 92, col_w - 28, t.border);
        let dark_r = Rect::new(disp_card.x + 14, disp_card.y + 96, col_w - 28, 40);
        c.draw_text_ellipsis_sized(
            Rect::new(dark_r.x, dark_r.y, 220, dark_r.h),
            FontSize::Md,
            t.text,
            TextAlign::Left,
            "Dark Appearance",
        );
        draw_toggle(c, Rect::new(dark_r.x + dark_r.w - 56, dark_r.y, 56, dark_r.h), self.settings.dark_mode, t);
        self.hit_map.push(dark_r, UiAction::ToggleDarkMode);

        // Card 3: Power Saving (h=144)
        let pwr_card = Rect::new(lx, area.y + 268, col_w, 144);
        draw_card(c, pwr_card, 14, t.card_bg, t.border);
        c.draw_text_ellipsis_sized(
            Rect::new(pwr_card.x + 14, pwr_card.y + 10, 66, 36),
            FontSize::Sm,
            t.text_muted,
            TextAlign::Left,
            "Dim",
        );
        for (di, (lbl, sec)) in [("Off", 0u32), ("1m", 60), ("2m", 120), ("5m", 300)]
            .into_iter()
            .enumerate()
        {
            let dr = Rect::new(pwr_card.x + 82 + (di as i32) * 61, pwr_card.y + 10, 55, 36);
            let act = self.settings.dim_sec == sec;
            self.btn(
                c,
                dr,
                lbl,
                FontSize::Sm,
                if act { t.btn_active } else { t.card_alt_bg },
                if act { 0xffff_ffff } else { t.text },
                if act { None } else { Some(t.border) },
                UiAction::SetDimSec(sec),
            );
        }
        c.draw_text_ellipsis_sized(
            Rect::new(pwr_card.x + 14, pwr_card.y + 54, 66, 36),
            FontSize::Sm,
            t.text_muted,
            TextAlign::Left,
            "Sleep",
        );
        for (si, (lbl, sec)) in [("Off", 0u32), ("2m", 120), ("5m", 300), ("10m", 600)]
            .into_iter()
            .enumerate()
        {
            let sr = Rect::new(pwr_card.x + 82 + (si as i32) * 61, pwr_card.y + 54, 55, 36);
            let act = self.settings.sleep_sec == sec;
            self.btn(
                c,
                sr,
                lbl,
                FontSize::Sm,
                if act { t.btn_active } else { t.card_alt_bg },
                if act { 0xffff_ffff } else { t.text },
                if act { None } else { Some(t.border) },
                UiAction::SetSleepSec(sec),
            );
        }
        c.draw_hline(pwr_card.x + 14, pwr_card.y + 98, col_w - 28, t.border);
        let swp_r = Rect::new(pwr_card.x + 14, pwr_card.y + 102, col_w - 28, 38);
        c.draw_text_ellipsis_sized(
            Rect::new(swp_r.x, swp_r.y, 236, swp_r.h),
            FontSize::Sm,
            t.text,
            TextAlign::Left,
            "Sleep While Printing",
        );
        draw_toggle(
            c,
            Rect::new(swp_r.x + swp_r.w - 56, swp_r.y, 56, swp_r.h),
            self.settings.sleep_while_printing,
            t,
        );
        self.hit_map.push(swp_r, UiAction::ToggleSleepWhilePrinting);

        // RIGHT COLUMN
        // Card 4: Network (Wi-Fi + Hostname) (h=136)
        let net_card = Rect::new(rx, area.y, col_w, 136);
        draw_card(c, net_card, 14, t.card_bg, t.border);
        c.draw_text_ellipsis_sized(
            Rect::new(net_card.x + 14, net_card.y + 10, col_w - 28, 22),
            FontSize::Sm,
            t.text_muted,
            TextAlign::Left,
            "Network",
        );

        let wifi_row = Rect::new(net_card.x + 14, net_card.y + 38, col_w - 28, 44);
        c.draw_text_ellipsis_sized(
            Rect::new(wifi_row.x, wifi_row.y, 90, wifi_row.h),
            FontSize::Md,
            t.text,
            TextAlign::Left,
            "Wi-Fi",
        );
        let ssid_txt = if self.wifi_status.state == "COMPLETED" && !self.wifi_status.ssid.is_empty()
        {
            format!("{} ›", self.wifi_status.ssid)
        } else {
            "Not Connected ›".to_string()
        };
        c.draw_text_ellipsis_sized(
            Rect::new(wifi_row.x + 92, wifi_row.y, wifi_row.w - 92, wifi_row.h),
            FontSize::Sm,
            t.accent,
            TextAlign::Right,
            &ssid_txt,
        );
        self.hit_map
            .push(wifi_row, UiAction::OpenScreen(Screen::Wifi));

        c.draw_hline(net_card.x + 14, net_card.y + 84, col_w - 28, t.border);

        let host_row = Rect::new(net_card.x + 14, net_card.y + 88, col_w - 28, 44);
        c.draw_text_ellipsis_sized(
            Rect::new(host_row.x, host_row.y, 100, host_row.h),
            FontSize::Md,
            t.text,
            TextAlign::Left,
            "Hostname",
        );
        let host_val = if self.snap.hostname.is_empty() {
            "k2plus.local ›".to_string()
        } else {
            format!("{}.local ›", self.snap.hostname)
        };
        c.draw_text_ellipsis_sized(
            Rect::new(host_row.x + 104, host_row.y, host_row.w - 104, host_row.h),
            FontSize::Sm,
            t.accent,
            TextAlign::Right,
            &host_val,
        );
        self.hit_map.push(host_row, UiAction::OpenHostnameEditor);

        // Card 5: Safety & Instant Power Save (h=136)
        let safe_card = Rect::new(rx, area.y + 146, col_w, 136);
        draw_card(c, safe_card, 14, t.card_bg, t.border);
        let estop_row = Rect::new(safe_card.x + 14, safe_card.y + 12, col_w - 28, 44);
        c.draw_text_ellipsis_sized(
            Rect::new(estop_row.x, estop_row.y, 226, estop_row.h),
            FontSize::Md,
            t.text,
            TextAlign::Left,
            "Confirm E-Stop",
        );
        draw_toggle(
            c,
            Rect::new(estop_row.x + estop_row.w - 56, estop_row.y, 56, estop_row.h),
            self.settings.estop_confirm,
            t,
        );
        self.hit_map.push(estop_row, UiAction::ToggleEstopConfirm);

        c.draw_hline(safe_card.x + 14, safe_card.y + 64, col_w - 28, t.border);

        let slp_r = Rect::new(safe_card.x + 14, safe_card.y + 76, 148, 46);
        let ps_r = Rect::new(safe_card.x + 174, safe_card.y + 76, 149, 46);
        self.btn(
            c,
            slp_r,
            "Sleep Screen",
            FontSize::Sm,
            t.card_alt_bg,
            t.text,
            Some(t.border),
            UiAction::SleepNow,
        );
        self.btn(
            c,
            ps_r,
            "Power Save",
            FontSize::Sm,
            t.accent_soft,
            t.accent,
            Some(t.accent),
            UiAction::EnterPowerSave,
        );

        // Card 6: Device & Maintenance link (h=120)
        let dev_card = Rect::new(rx, area.y + 292, col_w, 120);
        draw_card(c, dev_card, 14, t.card_bg, t.border);
        let model_lbl = if self.snap.printer_model.is_empty() {
            "Creality K2 OpenKlipper"
        } else {
            &self.snap.printer_model
        };
        c.draw_text_ellipsis_sized(
            Rect::new(dev_card.x + 14, dev_card.y + 12, col_w - 28, 24),
            FontSize::Md,
            t.text,
            TextAlign::Left,
            model_lbl,
        );
        let ip_disp = if !self.wifi_status.ip_address.is_empty() {
            self.wifi_status.ip_address.as_str()
        } else if let Some(ip) = self.snap.ip_addresses.first() {
            ip.as_str()
        } else {
            "Offline"
        };
        c.draw_text_ellipsis_sized(
            Rect::new(dev_card.x + 14, dev_card.y + 38, col_w - 28, 22),
            FontSize::Sm,
            t.text_muted,
            TextAlign::Left,
            &format!("IP {ip_disp} · CPU {:.0}°C", self.snap.cpu_temp_c),
        );
        c.draw_hline(dev_card.x + 14, dev_card.y + 68, col_w - 28, t.border);
        let maint_row = Rect::new(dev_card.x + 14, dev_card.y + 72, col_w - 28, 42);
        c.draw_text_ellipsis_sized(
            Rect::new(maint_row.x, maint_row.y, 260, maint_row.h),
            FontSize::Md,
            t.text,
            TextAlign::Left,
            "Maintenance & Power",
        );
        c.draw_text_ellipsis_sized(
            Rect::new(maint_row.x + maint_row.w - 22, maint_row.y, 22, maint_row.h),
            FontSize::Lg,
            t.text_muted,
            TextAlign::Right,
            "›",
        );
        self.hit_map
            .push(maint_row, UiAction::OpenScreen(Screen::Maintenance));
    }

    fn render_wifi(&mut self, c: &mut Canvas, area: Rect, t: &Theme) {
        let top = Rect::new(area.x, area.y, area.w, 84);
        draw_card(c, top, 14, t.card_bg, t.border);

        let back_r = Rect::new(top.x + 12, top.y + 20, 112, 44);
        self.btn(
            c,
            back_r,
            "← Settings",
            FontSize::Sm,
            t.btn_bg,
            t.text,
            Some(t.border),
            UiAction::OpenScreen(Screen::Settings),
        );

        let st_line = if self.wifi_status.state == "COMPLETED" && !self.wifi_status.ssid.is_empty()
        {
            format!("Connected · {}", self.wifi_status.ssid)
        } else {
            "Wi-Fi Not Connected".to_string()
        };
        let ip_line = if !self.wifi_status.ip_address.is_empty() {
            format!(
                "{} · {} MHz",
                self.wifi_status.ip_address, self.wifi_status.freq_mhz
            )
        } else {
            "Tap Scan to find networks".to_string()
        };
        c.draw_text_ellipsis_sized(
            Rect::new(top.x + 136, top.y + 14, 310, 26),
            FontSize::Md,
            t.text,
            TextAlign::Left,
            &st_line,
        );
        c.draw_text_ellipsis_sized(
            Rect::new(top.x + 136, top.y + 44, 310, 24),
            FontSize::Sm,
            t.text_muted,
            TextAlign::Left,
            &ip_line,
        );

        let scan_r = Rect::new(top.x + 454, top.y + 20, 102, 44);
        let disc_r = Rect::new(top.x + 564, top.y + 20, 112, 44);
        self.btn(
            c,
            scan_r,
            if self.wifi_scanning { "Scanning" } else { "Scan" },
            FontSize::Sm,
            t.btn_active,
            0xffff_ffff,
            None,
            UiAction::WifiScan,
        );
        self.btn(
            c,
            disc_r,
            "Disconnect",
            FontSize::Sm,
            t.btn_bg,
            t.text,
            Some(t.border),
            UiAction::WifiDisconnect,
        );

        let list_r = Rect::new(area.x, area.y + 94, area.w, area.h - 94);
        draw_card(c, list_r, 14, t.card_bg, t.border);
        if self.wifi_networks.is_empty() {
            c.draw_text_ellipsis_sized(
                list_r,
                FontSize::Md,
                t.text_muted,
                TextAlign::Center,
                "Tap Scan to list nearby Wi-Fi networks",
            );
            return;
        }

        let nets: Vec<WifiNetwork> = self.wifi_networks.iter().take(5).cloned().collect();
        for (i, net) in nets.iter().enumerate() {
            let nr = Rect::new(list_r.x + 12, list_r.y + 12 + (i as i32) * 58, area.w - 24, 50);
            draw_card(c, nr, 10, t.card_alt_bg, t.border);
            draw_signal_bars(
                c,
                nr.x + 14,
                nr.y + 34,
                net.signal_bars,
                t.success,
                t.text_muted,
            );
            c.draw_text_ellipsis_sized(
                Rect::new(nr.x + 44, nr.y, 330, nr.h),
                FontSize::Md,
                t.text,
                TextAlign::Left,
                &net.ssid,
            );
            self.badge(
                c,
                Rect::new(nr.x + 390, nr.y + 13, 66, 24),
                if net.is_secured { "WPA" } else { "Open" },
                t.card_bg,
                t.text_muted,
            );
            let conn_r = Rect::new(nr.x + nr.w - 122, nr.y + 7, 112, 36);
            self.btn(
                c,
                conn_r,
                "Connect",
                FontSize::Sm,
                t.btn_active,
                0xffff_ffff,
                None,
                UiAction::WifiTapNetwork(i),
            );
        }
    }

    fn render_maintenance(&mut self, c: &mut Canvas, area: Rect, t: &Theme) {
        let hdr = Rect::new(area.x, area.y, area.w, 44);
        draw_card(c, hdr, 14, t.card_bg, t.border);
        let back_r = Rect::new(hdr.x + 10, hdr.y + 5, 112, 34);
        self.btn(
            c,
            back_r,
            "← Settings",
            FontSize::Sm,
            t.btn_bg,
            t.text,
            Some(t.border),
            UiAction::OpenScreen(Screen::Settings),
        );
        c.draw_text_ellipsis_sized(
            Rect::new(hdr.x + 136, hdr.y, 440, hdr.h),
            FontSize::Lg,
            t.text,
            TextAlign::Left,
            "Maintenance & Swap Care",
        );

        // Card 1: Nozzle & Heater Block Swap (3×3 grid of 9 confirmation-gated macros)
        let care_r = Rect::new(area.x, area.y + 50, area.w, 240);
        draw_card(c, care_r, 14, t.card_bg, t.border);
        c.draw_text_ellipsis_sized(
            Rect::new(care_r.x + 16, care_r.y + 10, care_r.w - 32, 22),
            FontSize::Md,
            t.text,
            TextAlign::Left,
            "Nozzle & Heater Block Swap",
        );
        c.draw_text_ellipsis_sized(
            Rect::new(care_r.x + 16, care_r.y + 34, care_r.w - 32, 18),
            FontSize::Sm,
            t.text_muted,
            TextAlign::Left,
            "Run after replacing a nozzle or heater block.",
        );
        let routines = [
            (
                "Nozzle PID",
                "Calibrate normal extruder PID at 240°C with 40% part fan and save.",
                "NOZZLE_PID TARGET=240 SAVE=1",
            ),
            (
                "High-Temp PID",
                "Calibrate high-temp PID at 290°C (run with empty nozzle) and save.",
                "NOZZLE_PID_HIGH TARGET=290 SAVE=1",
            ),
            (
                "Fan Check",
                "Spin and verify hotend heatsink and part-cooling fan RPMs.",
                "FAN_CHECK FAN=all SPIN=1",
            ),
            (
                "Motor Check",
                "Verify all 5 closed-loop FOC servos report zero faults.",
                "MOTOR_FAULT_CHECK",
            ),
            (
                "Filament Cal",
                "Measure PA, SyncedVe, and max flow over the chute and save.",
                "FILAMENT_CAL_CHUTE",
            ),
            (
                "Deep Clean",
                "Heat, flush, and cool-wipe the nozzle tip over the purge chute.",
                "NOZZLE_DEEP_CLEAN",
            ),
            (
                "Z-Tilt & Mesh",
                "Home, tram Z-tilt, re-home nozzle Z, rebuild bed mesh, and save.",
                "G28\nZ_TILT_ADJUST\nG28 Z\nBED_MESH_CALIBRATE\nSAVE_CONFIG",
            ),
            (
                "Input Shaper",
                "Home, measure post-swap X/Y resonances, and save.",
                "INPUTSHAPER\nSAVE_CONFIG",
            ),
            (
                "Reset Nozzle",
                "Reset the nozzle service wear counter after replacement.",
                "MAINTENANCE_DONE ITEM=nozzle",
            ),
        ];
        for (ri, (title, body, gcode)) in routines.into_iter().enumerate() {
            let col = (ri % 3) as i32;
            let row = (ri / 3) as i32;
            let br = Rect::new(
                care_r.x + 16 + col * (212 + 10),
                care_r.y + 62 + row * (48 + 8),
                212,
                48,
            );
            self.btn(
                c,
                br,
                title,
                FontSize::Sm,
                t.card_alt_bg,
                t.text,
                Some(t.border),
                UiAction::RequestConfirm(PendingConfirm::MaintenanceGcode {
                    title: title.to_string(),
                    body: body.to_string(),
                    script: gcode.to_string(),
                }),
            );
        }

        // Card 2: System Power & Restarts
        let sys_r = Rect::new(area.x, area.y + 298, area.w, 80);
        draw_card(c, sys_r, 14, t.card_bg, t.border);
        c.draw_text_ellipsis_sized(
            Rect::new(sys_r.x + 16, sys_r.y + 8, sys_r.w - 32, 18),
            FontSize::Sm,
            t.text,
            TextAlign::Left,
            "System Power",
        );
        let pw_btns = [
            ("Restart Klipper", t.card_alt_bg, t.text, Some(t.border), PendingConfirm::KlipperRestart),
            ("Restart Firmware", t.card_alt_bg, t.text, Some(t.border), PendingConfirm::FirmwareRestart),
            ("Reboot", t.warning_soft, t.warning, Some(t.warning), PendingConfirm::HostPower("reboot")),
            ("Shut Down", t.danger, 0xffff_ffff, None, PendingConfirm::HostPower("shutdown")),
        ];
        for (pi, (lbl, bg, fg, bdr, confirm)) in pw_btns.into_iter().enumerate() {
            let pr = Rect::new(sys_r.x + 16 + (pi as i32) * 166, sys_r.y + 30, 158, 42);
            self.btn(
                c,
                pr,
                lbl,
                FontSize::Sm,
                bg,
                fg,
                bdr,
                UiAction::RequestConfirm(confirm),
            );
        }

        // Card 3: Compact Hardware Health Footer
        let diag_r = Rect::new(area.x, area.y + 384, area.w, 28);
        draw_card(c, diag_r, 10, t.card_bg, t.border);
        let motor_total = self.snap.motors.len();
        let motor_ok = self
            .snap
            .motors
            .iter()
            .filter(|m| m.online && m.fault_code == 0)
            .count();
        let motor_summary = if motor_total == 0 {
            "Motors: —".to_string()
        } else if motor_ok == motor_total {
            format!("Motors: {motor_ok}/{motor_total} OK")
        } else {
            format!("Motors: {} fault", motor_total - motor_ok)
        };
        let host = if self.snap.hostname.is_empty() {
            "k2plus"
        } else {
            &self.snap.hostname
        };
        c.draw_text_ellipsis_sized(
            Rect::new(diag_r.x + 14, diag_r.y + 4, diag_r.w - 28, 20),
            FontSize::Xs,
            t.text_muted,
            TextAlign::Left,
            &format!(
                "{host}.local · Nozzle {:.1} mm · {motor_summary} · CPU {:.0}°C · RAM {} / {} MB",
                self.installed_nozzle_mm(),
                self.snap.cpu_temp_c,
                self.snap.mem_used_kb / 1024,
                self.snap.mem_total_kb / 1024
            ),
        );
    }

    fn render_modal(&mut self, c: &mut Canvas, modal: &Modal, t: &Theme) {
        c.fill_rect_alpha(0, 0, LOGICAL_W as i32, LOGICAL_H as i32, t.modal_backdrop);
        self.hit_map.push(
            Rect::new(0, 0, LOGICAL_W as i32, LOGICAL_H as i32),
            UiAction::CloseModal,
        );

        match modal {
            Modal::Confirm {
                title,
                body,
                confirm_label,
                danger,
                ..
            } => {
                let mr = Rect::new(165, 120, 470, 230);
                draw_card(
                    c,
                    mr,
                    18,
                    t.card_bg,
                    if *danger { t.danger } else { t.border },
                );
                self.hit_map.push(mr, UiAction::NoOp);
                c.draw_text_ellipsis_sized(
                    Rect::new(mr.x + 20, mr.y + 24, mr.w - 40, 32),
                    FontSize::Lg,
                    t.text,
                    TextAlign::Center,
                    title,
                );
                c.draw_text_wrapped_sized(
                    Rect::new(mr.x + 24, mr.y + 72, mr.w - 48, 56),
                    FontSize::Md,
                    t.text_muted,
                    TextAlign::Center,
                    2,
                    body,
                );
                let cancel_r = Rect::new(mr.x + 28, mr.y + 152, 198, 54);
                let ok_r = Rect::new(mr.x + 244, mr.y + 152, 198, 54);
                self.btn(
                    c,
                    cancel_r,
                    "Cancel",
                    FontSize::Md,
                    t.btn_bg,
                    t.text,
                    Some(t.border),
                    UiAction::CloseModal,
                );
                self.btn(
                    c,
                    ok_r,
                    confirm_label,
                    FontSize::Md,
                    if *danger { t.danger } else { t.btn_active },
                    0xffff_ffff,
                    None,
                    UiAction::ConfirmYes,
                );
            }
            Modal::PrintMismatch {
                idx,
                filename,
                material,
                nozzle,
            } => {
                let mr = Rect::new(84, 86, 632, 304);
                draw_card(c, mr, 18, t.card_bg, t.warning);
                self.hit_map.push(mr, UiAction::NoOp);
                let headline = match (material.is_some(), nozzle.is_some()) {
                    (true, true) => "Material & Nozzle Mismatch",
                    (true, false) => "Material Mismatch",
                    (false, true) => "Nozzle Size Mismatch",
                    (false, false) => "Check Print Settings",
                };
                c.draw_text_ellipsis_sized(
                    Rect::new(mr.x + 20, mr.y + 20, mr.w - 40, 34),
                    FontSize::Lg,
                    t.warning,
                    TextAlign::Center,
                    headline,
                );
                c.draw_text_ellipsis_sized(
                    Rect::new(mr.x + 24, mr.y + 62, mr.w - 48, 24),
                    FontSize::Sm,
                    t.text_muted,
                    TextAlign::Center,
                    &display_gcode_name(filename),
                );

                let mut line_y = mr.y + 102;
                if let Some(ref mm) = material {
                    c.draw_text_ellipsis_sized(
                        Rect::new(mr.x + 24, line_y, mr.w - 48, 26),
                        FontSize::Md,
                        t.text,
                        TextAlign::Center,
                        &format!(
                            "File needs {} · Loaded in Slot {}: {}",
                            mm.file_material, mm.slot, mm.slot_material
                        ),
                    );
                    line_y += 36;
                }
                if let Some(ref nm) = nozzle {
                    c.draw_text_ellipsis_sized(
                        Rect::new(mr.x + 24, line_y, mr.w - 48, 26),
                        FontSize::Md,
                        t.text,
                        TextAlign::Center,
                        &format!(
                            "File sliced for {:.1} mm nozzle · Printer set to {:.1} mm",
                            nm.file_nozzle_mm, nm.installed_nozzle_mm
                        ),
                    );
                }

                let by = mr.y + 224;
                if let Some(ref mm) = material {
                    let cancel_r = Rect::new(mr.x + 20, by, 144, 56);
                    let switch_r = Rect::new(mr.x + 176, by, 264, 56);
                    let anyway_r = Rect::new(mr.x + 452, by, 160, 56);
                    self.btn(
                        c,
                        cancel_r,
                        "Cancel",
                        FontSize::Md,
                        t.btn_bg,
                        t.text,
                        Some(t.border),
                        UiAction::CloseModal,
                    );
                    self.btn(
                        c,
                        switch_r,
                        &format!("Set {} → {} & Print", mm.slot, mm.file_material),
                        FontSize::Md,
                        t.btn_active,
                        0xffff_ffff,
                        None,
                        UiAction::ConfirmPrintMismatch {
                            idx: *idx,
                            switch_slot: true,
                        },
                    );
                    self.btn(
                        c,
                        anyway_r,
                        "Print Anyway",
                        FontSize::Md,
                        t.danger_soft,
                        t.danger,
                        Some(t.danger),
                        UiAction::ConfirmPrintMismatch {
                            idx: *idx,
                            switch_slot: false,
                        },
                    );
                } else {
                    let cancel_r = Rect::new(mr.x + 20, by, 180, 56);
                    let settings_r = Rect::new(mr.x + 216, by, 200, 56);
                    let anyway_r = Rect::new(mr.x + 432, by, 180, 56);
                    self.btn(
                        c,
                        cancel_r,
                        "Cancel",
                        FontSize::Md,
                        t.btn_bg,
                        t.text,
                        Some(t.border),
                        UiAction::CloseModal,
                    );
                    self.btn(
                        c,
                        settings_r,
                        "Nozzle Settings",
                        FontSize::Md,
                        t.btn_active,
                        0xffff_ffff,
                        None,
                        UiAction::OpenScreen(Screen::Settings),
                    );
                    self.btn(
                        c,
                        anyway_r,
                        "Print Anyway",
                        FontSize::Md,
                        t.danger_soft,
                        t.danger,
                        Some(t.danger),
                        UiAction::ConfirmPrintMismatch {
                            idx: *idx,
                            switch_slot: false,
                        },
                    );
                }
            }
            Modal::Keyboard {
                title,
                purpose,
                buffer,
                shift,
                symbols,
                show_secret,
            } => {
                let is_hostname = matches!(purpose, KeyboardPurpose::Hostname);
                let mr = Rect::new(20, 78, 760, 388);
                draw_card(c, mr, 16, t.card_bg, t.accent);
                self.hit_map.push(mr, UiAction::NoOp);
                c.draw_text_ellipsis_sized(
                    Rect::new(mr.x + 18, mr.y + 12, 460, 26),
                    FontSize::Md,
                    t.text_muted,
                    TextAlign::Left,
                    title,
                );
                if !is_hostname {
                    let show_r = Rect::new(mr.x + mr.w - 114, mr.y + 8, 96, 34);
                    self.btn(
                        c,
                        show_r,
                        if *show_secret { "Hide" } else { "Show" },
                        FontSize::Sm,
                        t.btn_bg,
                        t.text,
                        Some(t.border),
                        UiAction::KbToggleShow,
                    );
                }

                let inp_r = Rect::new(mr.x + 18, mr.y + 48, mr.w - 36, 46);
                draw_card(c, inp_r, 10, t.card_alt_bg, t.border);
                let shown_buf = if is_hostname {
                    if buffer.is_empty() {
                        "k2plus.local".to_string()
                    } else {
                        format!("{buffer}.local")
                    }
                } else if *show_secret || buffer.is_empty() {
                    buffer.clone()
                } else {
                    "•".repeat(buffer.chars().count())
                };
                c.draw_text_ellipsis_sized(
                    Rect::new(inp_r.x + 14, inp_r.y, inp_r.w - 28, inp_r.h),
                    FontSize::Md,
                    if is_hostname && buffer.is_empty() {
                        t.text_muted
                    } else {
                        t.text
                    },
                    TextAlign::Left,
                    &shown_buf,
                );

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
                    let start_x = mr.x + 20;
                    let y = mr.y + 106 + (ri as i32) * 56;
                    for (ci, ch) in rkeys.iter().enumerate() {
                        let kr = Rect::new(start_x + (ci as i32) * (kw + 4), y, kw, 48);
                        let allowed = !is_hostname
                            || ch.is_ascii_alphanumeric()
                            || *ch == '-';
                        let shown = if !is_hostname && !*symbols && *shift && ch.is_ascii_alphabetic()
                        {
                            ch.to_ascii_uppercase()
                        } else {
                            *ch
                        };
                        self.btn(
                            c,
                            kr,
                            &shown.to_string(),
                            FontSize::Md,
                            if allowed { t.btn_bg } else { t.pill_bg },
                            if allowed { t.text } else { t.text_muted },
                            Some(t.border),
                            if allowed {
                                UiAction::KbKey(*ch)
                            } else {
                                UiAction::NoOp
                            },
                        );
                    }
                }

                let by = mr.y + 280;
                let sym_r = Rect::new(mr.x + 18, by, 86, 48);
                let sh_r = Rect::new(mr.x + 110, by, 86, 48);
                let spc_r = Rect::new(mr.x + 202, by, 174, 48);
                let clr_r = Rect::new(mr.x + 382, by, 82, 48);
                let bk_r = Rect::new(mr.x + 470, by, 88, 48);
                let can_r = Rect::new(mr.x + 564, by, 86, 48);
                let ok_r = Rect::new(mr.x + 656, by, 86, 48);

                self.btn(
                    c,
                    sym_r,
                    if *symbols { "ABC" } else { "123" },
                    FontSize::Sm,
                    t.btn_bg,
                    t.text,
                    Some(t.border),
                    UiAction::KbToggleSymbols,
                );
                self.btn(
                    c,
                    sh_r,
                    "Shift",
                    FontSize::Sm,
                    if !is_hostname && *shift {
                        t.btn_active
                    } else {
                        t.btn_bg
                    },
                    if is_hostname {
                        t.text_muted
                    } else if *shift {
                        0xffff_ffff
                    } else {
                        t.text
                    },
                    Some(t.border),
                    if is_hostname {
                        UiAction::NoOp
                    } else {
                        UiAction::KbShift
                    },
                );
                self.btn(
                    c,
                    spc_r,
                    if is_hostname { "Hyphen (-)" } else { "Space" },
                    FontSize::Sm,
                    t.btn_bg,
                    t.text,
                    Some(t.border),
                    UiAction::KbKey(if is_hostname { '-' } else { ' ' }),
                );
                self.btn(
                    c,
                    clr_r,
                    "Clear",
                    FontSize::Sm,
                    t.btn_bg,
                    t.text,
                    Some(t.border),
                    UiAction::KbClear,
                );
                self.btn(
                    c,
                    bk_r,
                    "Delete",
                    FontSize::Sm,
                    t.card_alt_bg,
                    t.text,
                    Some(t.border),
                    UiAction::KbBackspace,
                );
                self.btn(
                    c,
                    can_r,
                    "Cancel",
                    FontSize::Sm,
                    t.danger_soft,
                    t.danger,
                    Some(t.danger),
                    UiAction::CloseModal,
                );
                self.btn(
                    c,
                    ok_r,
                    if is_hostname { "Save" } else { "Connect" },
                    FontSize::Sm,
                    t.success,
                    0xffff_ffff,
                    None,
                    UiAction::KbSubmit,
                );
            }
        }
    }
}

/// Map Klipper pre-print `_STAGE` messages into the 4-step calibration stepper:
/// `0 = Heat`, `1 = Clean`, `2 = Level`, `3 = Prime`.
pub fn preparing_step_index(stage: &str) -> usize {
    let low = stage.to_ascii_lowercase();
    if low.contains("prime") || low.contains("purg") {
        3
    } else if low.contains("level")
        || low.contains("z_tilt")
        || low.contains("tilt")
        || low.contains("mesh")
        || low.contains("shaper")
        || low.contains("resonance")
        || low.contains("calibrat")
    {
        2
    } else if low.contains("clean") || low.contains("wip") || low.contains("scrub") {
        1
    } else {
        0
    }
}

/// Strip `.gcode` / `.gco` extension and path prefix for crisp display titles.
pub fn friendly_stage_title(stage: &str) -> &'static str {
    let low = stage.to_ascii_lowercase();
    if low.contains("level") || low.contains("z_tilt") || low.contains("tilt") {
        "Leveling Z Axis"
    } else if low.contains("mesh") {
        "Bed Mesh Calibration"
    } else if low.contains("shaper") || low.contains("resonance") {
        "Input Shaper"
    } else if low.contains("clean") || low.contains("wip") || low.contains("scrub") {
        "Cleaning Nozzle"
    } else if low.contains("prime") || low.contains("purg") {
        "Smart Prime"
    } else if low.contains("home") || low.contains("homing") {
        "Homing Axes"
    } else if low.contains("heat") || low.contains("warm") || low.contains("soak") {
        "Heating"
    } else {
        "Preparing"
    }
}

pub fn display_gcode_name(path: &str) -> String {
    let base = path.rsplit('/').next().unwrap_or(path);
    let trimmed = base
        .strip_suffix(".gcode")
        .or_else(|| base.strip_suffix(".GCODE"))
        .or_else(|| base.strip_suffix(".gco"))
        .unwrap_or(base);
    if trimmed.is_empty() {
        path.to_string()
    } else {
        trimmed.to_string()
    }
}

#[inline]
fn temp_visibly_equal(rendered_c: f32, current_c: f32, target_c: f32) -> bool {
    if rendered_c.round() as i32 == current_c.round() as i32 {
        return true;
    }
    if target_c <= 0.5 && rendered_c < 50.0 && current_c < 50.0 {
        (current_c - rendered_c).abs() < 0.4
    } else {
        false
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

/// Returns `true` when two snapshots render identically on `screen` (ignoring sub-0.1°C jitter).
pub fn snapshot_visibly_equal(a: &UiSnapshot, b: &UiSnapshot, screen: Screen) -> bool {
    let topbar_same = a.klippy_state == b.klippy_state
        && a.print_state == b.print_state
        && a.printer_model == b.printer_model
        && a.hostname == b.hostname
        && a.ip_addresses == b.ip_addresses
        && a.display_message == b.display_message
        && a.plr_available == b.plr_available
        && a.homed_axes.is_empty() == b.homed_axes.is_empty()
        && q100(a.chamber_led) == q100(b.chamber_led)
        && q100(a.nozzle_diameter) == q100(b.nozzle_diameter);
    if !topbar_same {
        return false;
    }

    match screen {
        Screen::Home => {
            if a.klippy_state_message != b.klippy_state_message
                || a.plr_filename != b.plr_filename
                || a.plr_layer != b.plr_layer
                || !temp_visibly_equal(a.extruder_temp, b.extruder_temp, b.extruder_target)
                || q10(a.extruder_target) != q10(b.extruder_target)
                || !temp_visibly_equal(a.bed_temp, b.bed_temp, b.bed_target)
                || q10(a.bed_target) != q10(b.bed_target)
                || a.has_chamber_heater != b.has_chamber_heater
                || !temp_visibly_equal(a.chamber_temp, b.chamber_temp, b.chamber_target)
                || q10(a.chamber_target) != q10(b.chamber_target)
                || a.print_filename != b.print_filename
                || a.print_message != b.print_message
            {
                return false;
            }
            if matches!(a.print_state, PrintState::Printing | PrintState::Paused) {
                q100(a.print_progress) == q100(b.print_progress)
                    && a.current_layer == b.current_layer
                    && a.total_layers == b.total_layers
                    && (a.print_duration_s as u32) == (b.print_duration_s as u32)
            } else {
                a.cfs_connected == b.cfs_connected
                    && a.active_slot == b.active_slot
                    && a.filament_detected == b.filament_detected
                    && a.cfs_slots == b.cfs_slots
            }
        }
        Screen::Filament => {
            a.cfs_connected == b.cfs_connected
                && a.active_slot == b.active_slot
                && a.filament_detected == b.filament_detected
                && a.cfs_slots == b.cfs_slots
        }
        Screen::Files | Screen::PrintPreview(_) => {
            a.cfs_connected == b.cfs_connected
                && a.active_slot == b.active_slot
                && a.filament_detected == b.filament_detected
                && a.cfs_slots == b.cfs_slots
        }
        Screen::Settings => q10(a.cpu_temp_c) == q10(b.cpu_temp_c),
        Screen::Maintenance => {
            a.motors == b.motors
                && q10(a.cpu_temp_c) == q10(b.cpu_temp_c)
                && (a.mem_used_kb / 1024) == (b.mem_used_kb / 1024)
                && a.mem_total_kb == b.mem_total_kb
        }
        Screen::Wifi => true,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::client::SimUiClient;
    use k2raker::ui_ipc::{CfsSlotInfo, MotorHealthInfo};
    use std::path::PathBuf;

    fn make_app_with_sim() -> (UiApp, SimUiClient, Canvas, ThumbCache) {
        let sim = SimUiClient::new();
        let mut app = UiApp::new(ScreenSettings::default());
        app.on_snapshot(sim.snap.clone());
        app.on_files(sim.files.clone());
        let canvas = Canvas::new_filled(LOGICAL_W, LOGICAL_H, 0);
        let thumbs = ThumbCache::new(PathBuf::from("/nonexistent"), 8);
        (app, sim, canvas, thumbs)
    }

    fn assert_layout_invariants(app: &mut UiApp, canvas: &mut Canvas, thumbs: &mut ThumbCache, tag: &str) {
        app.render(canvas, thumbs);

        // 1. Every recorded button, badge, nav label, and heading must fit without truncation
        for lbl in &app.audit_labels {
            assert!(
                !Canvas::would_truncate_sized(lbl.rect, lbl.size, &lbl.text),
                "[{tag}] truncated {} {:?} ({:?}) inside {:?}",
                lbl.role,
                lbl.text,
                lbl.size,
                lbl.rect
            );
        }

        // 2. Every interactive hit target must stay within logical 800x480 and meet touch size floor
        let entries = app.hit_map.targets();
        assert!(!entries.is_empty(), "[{tag}] rendered with zero hit targets");
        for tgt in entries {
            let rect = tgt.rect;
            let action = &tgt.action;
            assert!(
                rect.x >= 0
                    && rect.y >= 0
                    && rect.x + rect.w <= LOGICAL_W as i32
                    && rect.y + rect.h <= LOGICAL_H as i32,
                "[{tag}] hit target {:?} ({:?}) outside 800x480 bounds",
                action,
                rect
            );
            assert!(
                rect.w >= 32 && rect.h >= 30,
                "[{tag}] hit target {:?} ({:?}) smaller than ergonomic touch minimum",
                action,
                rect
            );
        }
    }

    #[test]
    fn all_states_screens_and_modals_pass_zero_truncation_and_hit_target_invariants() {
        for dark_mode in [true, false] {
            let mode_tag = if dark_mode { "dark" } else { "light" };
            let (mut app, sim, mut canvas, mut thumbs) = make_app_with_sim();
            app.settings.dark_mode = dark_mode;

            // 1. Every PrinterUiState on Home
            app.set_connected(false);
            assert_eq!(app.printer_state(), PrinterUiState::Offline);
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/offline"));

            // Fault states: startup, shutdown, error, print error
            app.set_connected(true);
            for (ks, ps, msg) in [
                ("startup", PrintState::Standby, "Waiting for MCU handshake"),
                ("shutdown", PrintState::Error, "Heater extruder not heating at expected rate"),
                ("error", PrintState::Standby, "Config error in printer-overrides.cfg"),
                ("ready", PrintState::Error, "Print aborted by sensor"),
            ] {
                let mut s = sim.snap.clone();
                s.klippy_state = ks.to_string();
                s.print_state = ps;
                s.klippy_state_message = msg.to_string();
                s.print_message = msg.to_string();
                app.on_snapshot(s);
                assert!(matches!(app.printer_state(), PrinterUiState::Fault { .. }));
                assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/fault/{ks}"));
            }

            // Power Loss Recovery
            let mut plr = sim.snap.clone();
            plr.plr_available = true;
            plr.plr_filename = "TallFunctionalBracket_PETG.gcode".to_string();
            plr.plr_layer = 87;
            app.on_snapshot(plr);
            assert!(matches!(app.printer_state(), PrinterUiState::PowerLossRecovery { .. }));
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/plr"));

            // FilamentBusy loading & unloading
            for (msg, unloading) in [
                ("Loading the external spool", false),
                ("Unloading active filament", true),
            ] {
                let mut s = sim.snap.clone();
                s.display_message = msg.to_string();
                s.extruder_target = 220.0;
                s.extruder_temp = 175.0;
                app.on_snapshot(s);
                assert_eq!(
                    app.printer_state(),
                    PrinterUiState::FilamentBusy {
                        stage: msg.to_string(),
                        unloading,
                    }
                );
                assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/fil_busy/{unloading}"));
            }

            // Preparing: all stage headlines (both printing & standalone calibration)
            for (is_print, stage_msg) in [
                (true, "Measuring & levelling Z (smart nozzle tap)"),
                (true, "Probing adaptive bed mesh (7x7)"),
                (true, "Running input shaper resonance test"),
                (true, "Cleaning nozzle on silicone wiper"),
                (true, "Smart prime calibration line"),
                (false, "Homing X Y Z axes"),
                (false, "Heating bed and nozzle to print target"),
                (true, "Calibrating toolhead offset"),
            ] {
                let mut s = sim.snap.clone();
                s.display_message = stage_msg.to_string();
                if is_print {
                    s.print_state = PrintState::Printing;
                    s.print_filename = "3DBenchy_PLA_34m.gcode".to_string();
                    s.current_layer = 0;
                    s.extruder_target = 220.0;
                } else {
                    s.bed_target = 60.0;
                }
                app.on_snapshot(s);
                assert!(matches!(app.printer_state(), PrinterUiState::Preparing { .. }));
                assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/prep/{stage_msg}"));
            }

            // Printing (normal + silent) & Paused
            let mut pr = sim.snap.clone();
            pr.print_state = PrintState::Printing;
            pr.print_filename = "3DBenchy_PLA_34m.gcode".to_string();
            pr.print_progress = 0.47;
            pr.current_layer = 112;
            pr.total_layers = 240;
            pr.print_duration_s = 950.0;
            pr.extruder_temp = 220.0;
            pr.extruder_target = 220.0;
            pr.bed_temp = 60.0;
            pr.bed_target = 60.0;
            app.on_snapshot(pr.clone());
            assert_eq!(app.printer_state(), PrinterUiState::Printing);
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/printing"));
            app.silent_mode = true;
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/printing_quiet"));
            app.silent_mode = false;

            pr.print_state = PrintState::Paused;
            app.on_snapshot(pr.clone());
            assert_eq!(app.printer_state(), PrinterUiState::Paused);
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/paused"));

            // Completed (warm bed & cool bed) + Cancelled
            for bed_temp in [58.0, 28.0] {
                let mut done = sim.snap.clone();
                done.print_state = PrintState::Complete;
                done.print_filename = "3DBenchy_PLA_34m.gcode".to_string();
                done.print_duration_s = 2040.0;
                done.bed_temp = bed_temp;
                app.on_snapshot(done);
                assert_eq!(app.printer_state(), PrinterUiState::Completed);
                assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/done/{bed_temp}"));
            }
            let mut canc = sim.snap.clone();
            canc.print_state = PrintState::Cancelled;
            canc.print_filename = "3DBenchy_PLA_34m.gcode".to_string();
            app.on_snapshot(canc);
            assert_eq!(app.printer_state(), PrinterUiState::Cancelled);
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/cancelled"));

            // Cooling & PowerSave & Ready (CFS + Rear Spool)
            let mut cool = sim.snap.clone();
            cool.extruder_temp = 140.0;
            cool.bed_temp = 62.0;
            app.on_snapshot(cool);
            assert_eq!(app.printer_state(), PrinterUiState::Cooling);
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/cooling"));

            let mut psave = sim.snap.clone();
            psave.display_message = "Power save standby".to_string();
            app.on_snapshot(psave);
            assert_eq!(app.printer_state(), PrinterUiState::PowerSave);
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/powersave"));

            app.on_snapshot(sim.snap.clone());
            assert_eq!(app.printer_state(), PrinterUiState::Ready);
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/ready_cfs"));

            // 2. All screens: Files (populated & empty), PrintPreview, Filament (CFS & Rear Spool),
            // Settings, Wifi (connected/scanning/disconnected), Maintenance (healthy & motor fault)
            app.screen = Screen::Files;
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/files"));
            app.screen = Screen::PrintPreview(0);
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/preview"));
            app.files.clear();
            app.screen = Screen::Files;
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/files_empty"));
            app.on_files(sim.files.clone());

            app.screen = Screen::Filament;
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/filament_cfs"));

            let rear = SimUiClient::new_rear_spool();
            app.on_snapshot(rear.snap.clone());
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/filament_rear_empty"));
            app.screen = Screen::Home;
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/ready_rear_empty"));
            let mut rear_loaded = rear.snap.clone();
            rear_loaded.filament_detected = true;
            app.on_snapshot(rear_loaded);
            app.screen = Screen::Filament;
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/filament_rear_loaded"));
            app.on_snapshot(sim.snap.clone());

            app.screen = Screen::Settings;
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/settings"));

            app.screen = Screen::Wifi;
            app.on_wifi_status(WifiStatus {
                state: "COMPLETED".into(),
                ssid: "Workshop5G".into(),
                bssid: "aa:bb:cc:dd:ee:ff".into(),
                ip_address: "192.168.1.146".into(),
                freq_mhz: 5260,
                signal_dbm: Some(-48),
            });
            app.on_wifi_scan(
                vec![
                    WifiNetwork {
                        ssid: "Workshop5G".into(),
                        bssid: "aa:bb:cc:dd:ee:01".into(),
                        freq_mhz: 5260,
                        rssi_dbm: -48,
                        signal_bars: 4,
                        flags: "[WPA2-PSK]".into(),
                        is_secured: true,
                    },
                    WifiNetwork {
                        ssid: "GuestOpen".into(),
                        bssid: "aa:bb:cc:dd:ee:02".into(),
                        freq_mhz: 2437,
                        rssi_dbm: -70,
                        signal_bars: 2,
                        flags: "[ESS]".into(),
                        is_secured: false,
                    },
                ],
                100,
            );
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/wifi"));

            app.screen = Screen::Maintenance;
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/maintenance_ok"));
            let mut fault_snap = sim.snap.clone();
            fault_snap.motors.push(MotorHealthInfo {
                axis: "x".into(),
                temp_c: 88.0,
                iq_ma: 900,
                id_ma: 20,
                fault_code: 3,
                online: true,
            });
            app.on_snapshot(fault_snap);
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/maintenance_fault"));
            app.on_snapshot(sim.snap.clone());

            // 3. All modals: Confirm, PrintMismatch (material, nozzle, both), Keyboard (Wi-Fi & Hostname)
            app.modal = Some(Modal::Confirm {
                title: "Emergency Stop?".into(),
                body: "Immediately halts motors and heaters.".into(),
                confirm_label: "Stop Now".into(),
                danger: true,
                confirm: PendingConfirm::EmergencyStop,
            });
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/modal_confirm"));

            for (m, n, label) in [
                (
                    Some(ScreenMaterialMismatch {
                        slot: "A".into(),
                        file_material: "PETG".into(),
                        slot_material: "PLA".into(),
                        extr_temp: 245.0,
                        bed_temp: 75.0,
                    }),
                    None,
                    "mat_only",
                ),
                (
                    None,
                    Some(ScreenNozzleMismatch {
                        file_nozzle_mm: 0.6,
                        installed_nozzle_mm: 0.4,
                    }),
                    "nozzle_only",
                ),
                (
                    Some(ScreenMaterialMismatch {
                        slot: "E".into(),
                        file_material: "ABS".into(),
                        slot_material: "PLA".into(),
                        extr_temp: 260.0,
                        bed_temp: 100.0,
                    }),
                    Some(ScreenNozzleMismatch {
                        file_nozzle_mm: 0.6,
                        installed_nozzle_mm: 0.4,
                    }),
                    "both",
                ),
            ] {
                app.modal = Some(Modal::PrintMismatch {
                    idx: 1,
                    filename: "CalibrationCube_PETG_18m.gcode".into(),
                    material: m,
                    nozzle: n,
                });
                assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/mismatch/{label}"));
            }

            app.modal = Some(Modal::Keyboard {
                title: "Wi-Fi Password · Workshop5G".into(),
                purpose: KeyboardPurpose::WifiPassword {
                    ssid: "Workshop5G".into(),
                },
                buffer: "secret".into(),
                shift: false,
                symbols: false,
                show_secret: false,
            });
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/kb_wifi"));
            app.modal = Some(Modal::Keyboard {
                title: "Wi-Fi Password · Workshop5G".into(),
                purpose: KeyboardPurpose::WifiPassword {
                    ssid: "Workshop5G".into(),
                },
                buffer: "secret".into(),
                shift: true,
                symbols: true,
                show_secret: true,
            });
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/kb_wifi_sym"));
            app.modal = Some(Modal::Keyboard {
                title: "Printer Hostname".into(),
                purpose: KeyboardPurpose::Hostname,
                buffer: "k2plus-lab".into(),
                shift: false,
                symbols: false,
                show_secret: true,
            });
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/kb_hostname"));

            // Error toast rendering
            app.modal = None;
            app.show_toast("Push filament in from rear spool holder until it stops at extruder.", true, 1000);
            assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, &format!("{mode_tag}/err_toast"));
        }
    }

    #[test]
    fn printer_state_classification_estop_prominence_and_stage_titles() {
        let (mut app, sim, _, _) = make_app_with_sim();

        // Ready cold & idle -> calm E-Stop (not prominent)
        assert_eq!(app.printer_state(), PrinterUiState::Ready);
        assert_eq!(app.printer_state().badge_label(), "READY");
        assert!(!app.printer_state().is_active());
        assert!(!app.estop_prominent());

        // Homed axes or hot heater makes E-Stop prominent
        let mut s = sim.snap.clone();
        s.homed_axes = "xyz".into();
        app.on_snapshot(s.clone());
        assert!(app.estop_prominent());

        s.homed_axes.clear();
        s.extruder_temp = 65.0;
        app.on_snapshot(s.clone());
        assert_eq!(app.printer_state(), PrinterUiState::Cooling);
        assert_eq!(app.printer_state().badge_label(), "COOLING");
        assert!(app.estop_prominent());

        // Heating with no explicit message enters Preparing
        s.extruder_temp = 24.0;
        s.bed_target = 60.0;
        app.on_snapshot(s.clone());
        assert!(matches!(app.printer_state(), PrinterUiState::Preparing { .. }));
        assert_eq!(app.printer_state().badge_label(), "PREPARING");
        assert!(app.printer_state().is_active());
        assert!(app.is_busy());
        assert!(app.estop_prominent());

        // Friendly stage titles cover all calibration stages
        assert_eq!(friendly_stage_title("Z_TILT_ADJUST"), "Leveling Z Axis");
        assert_eq!(friendly_stage_title("Probing bed mesh"), "Bed Mesh Calibration");
        assert_eq!(friendly_stage_title("Input shaper X"), "Input Shaper");
        assert_eq!(friendly_stage_title("Wiping nozzle"), "Cleaning Nozzle");
        assert_eq!(friendly_stage_title("Smart prime line"), "Smart Prime");
        assert_eq!(friendly_stage_title("Homing G28"), "Homing Axes");
        assert_eq!(friendly_stage_title("Heat soak bed"), "Heating");
        assert_eq!(friendly_stage_title("Other task"), "Preparing");

        // Pre-print 4-step calibration stepper mapping
        assert_eq!(preparing_step_index("Heating bed to 60C"), 0);
        assert_eq!(preparing_step_index("Homing axes"), 0);
        assert_eq!(preparing_step_index("Cleaning nozzle on wiper"), 1);
        assert_eq!(preparing_step_index("Scrubbing tip"), 1);
        assert_eq!(preparing_step_index("Measuring & levelling Z"), 2);
        assert_eq!(preparing_step_index("Probing adaptive bed mesh"), 2);
        assert_eq!(preparing_step_index("Smart prime calibration"), 3);
        assert_eq!(preparing_step_index("Purging nozzle"), 3);
    }

    #[test]
    fn filament_rear_spool_and_cfs_workflows_and_toast_lifetimes() {
        let (mut app, sim, _, _) = make_app_with_sim();

        // CFS load & unload
        let eff = app.apply_action(UiAction::LoadFilament { slot: Some("B".into()) }, 100);
        assert!(eff.contains(&UiEffect::SendCommand(UiCommand::RunGcode {
            script: "CFS_LOAD_SLOT SLOT=B".into(),
        })));
        let eff = app.apply_action(UiAction::UnloadFilament, 200);
        assert!(eff.contains(&UiEffect::SendCommand(UiCommand::RunGcode {
            script: "CFS_UNLOAD_ACTIVE".into(),
        })));

        // CFS-equipped printer using Rear Spool (E)
        let eff = app.apply_action(UiAction::LoadFilament { slot: Some("E".into()) }, 300);
        assert!(eff.iter().any(|e| matches!(
            e,
            UiEffect::SendCommand(UiCommand::RunGcode { script })
                if script.starts_with("LOAD_FILAMENT SLOT=E ")
        )));
        let mut s_e = sim.snap.clone();
        s_e.active_slot = "E".into();
        app.on_snapshot(s_e);
        let eff = app.apply_action(UiAction::UnloadFilament, 400);
        assert!(eff.iter().any(|e| matches!(
            e,
            UiEffect::SendCommand(UiCommand::RunGcode { script })
                if script.starts_with("UNLOAD_FILAMENT SLOT=E ")
        )));

        // Rear-spool printer: select material persists & syncs Klipper Slot E
        let rear = SimUiClient::new_rear_spool();
        app.on_snapshot(rear.snap.clone());
        let eff = app.apply_action(UiAction::SetSpoolMaterial("ASA"), 500);
        assert_eq!(app.settings.spool_material, "ASA");
        assert!(eff.iter().any(|e| matches!(e, UiEffect::SaveSettings(s) if s.spool_material == "ASA")));
        assert!(eff.iter().any(|e| matches!(
            e,
            UiEffect::SendCommand(UiCommand::RunGcode { script })
                if script.contains("CFS_SLOT_SET SLOT=E") && script.contains("TYPE=ASA")
        )));

        // Klipper Slot E snapshot sync updates settings.spool_material
        let mut sync_snap = rear.snap.clone();
        sync_snap.cfs_slots = vec![CfsSlotInfo {
            name: "E".into(),
            material: "PETG".into(),
            color_rgb: 0xffff_9f0a,
            loaded: true,
            remaining_pct: 50,
            temp_c: 24.0,
            humidity_pct: 0,
        }];
        app.on_snapshot(sync_snap);
        assert_eq!(app.settings.spool_material, "PETG");
        assert_eq!(app.rear_spool_display().0, "PETG");

        // Filament changes blocked while Printing, allowed while Paused
        let mut printing = rear.snap.clone();
        printing.print_state = PrintState::Printing;
        app.on_snapshot(printing.clone());
        let eff = app.apply_action(UiAction::LoadFilament { slot: Some("E".into()) }, 1000);
        assert!(eff.is_empty());
        assert!(app.toast.as_ref().is_some_and(|t| t.is_error));

        // Error toast persists beyond 3s (lasts 8.5s), info toast expires at 3s
        app.tick(4500);
        assert!(app.toast.is_some());
        app.tick(10_000);
        assert!(app.toast.is_none());

        app.show_toast("Loaded", false, 10_000);
        // Non-error toast clears immediately on OpenScreen navigation
        let _ = app.apply_action(UiAction::OpenScreen(Screen::Settings), 10_500);
        assert!(app.toast.is_none());

        // Allowed while Paused
        printing.print_state = PrintState::Paused;
        app.on_snapshot(printing);
        let eff = app.apply_action(UiAction::UnloadFilament, 11_000);
        assert!(eff.iter().any(|e| matches!(
            e,
            UiEffect::SendCommand(UiCommand::RunGcode { script })
                if script.starts_with("UNLOAD_FILAMENT SLOT=E ")
        )));
    }

    #[test]
    fn files_preview_mismatches_and_print_lifecycle_actions() {
        let (mut app, sim, _, _) = make_app_with_sim();

        // File sorting & pagination + swipe on Files screen
        let mut many_files = sim.files.clone();
        for i in 0..8 {
            let mut f = sim.files[0].clone();
            f.path = format!("Part_{i:02}.gcode");
            f.modified_ts = 1700000000.0 + f64::from(i);
            f.estimated_time_s = 600 + i * 100;
            many_files.push(f);
        }
        app.on_files(many_files);
        app.screen = Screen::Files;
        let _ = app.apply_action(UiAction::ToggleFileSort, 100);
        assert_eq!(app.file_sort, FileSort::Name);
        let _ = app.apply_action(UiAction::ToggleFileSort, 110);
        assert_eq!(app.file_sort, FileSort::Recent);

        let _ = app.handle_gesture(
            TouchGesture::Swipe { dir: SwipeDir::Left, start_x: 600, start_y: 240, end_x: 200, end_y: 240 },
            130,
        );
        assert_eq!(app.file_page, 1);
        let _ = app.handle_gesture(
            TouchGesture::Swipe { dir: SwipeDir::Right, start_x: 200, start_y: 240, end_x: 600, end_y: 240 },
            140,
        );
        assert_eq!(app.file_page, 0);

        // Material mismatch: slot A is PLA, CalibrationCube is PETG
        app.on_files(sim.files.clone());
        let eff = app.apply_action(UiAction::StartPreviewPrint(1), 200);
        assert!(eff.is_empty());
        assert!(matches!(
            app.modal,
            Some(Modal::PrintMismatch { material: Some(_), nozzle: None, .. })
        ));
        // Switch slot & print sends CFS_SLOT_SET + PrintStart
        let eff = app.apply_action(UiAction::ConfirmPrintMismatch { idx: 1, switch_slot: true }, 210);
        assert!(eff.iter().any(|e| matches!(
            e,
            UiEffect::SendCommand(UiCommand::RunGcode { script })
                if script.contains("CFS_SLOT_SET SLOT=A") && script.contains("TYPE=PETG")
        )));
        assert!(eff.iter().any(|e| matches!(
            e,
            UiEffect::SendCommand(UiCommand::PrintStart { filename }) if filename == "CalibrationCube_PETG_18m.gcode"
        )));
        assert_eq!(app.screen, Screen::Home);

        // Nozzle mismatch: installed 0.6 mm vs 0.4 mm G-code
        let mut s_noz = sim.snap.clone();
        s_noz.nozzle_diameter = 0.6;
        app.on_snapshot(s_noz);
        let eff = app.apply_action(UiAction::StartPreviewPrint(0), 300);
        assert!(eff.is_empty());
        assert!(matches!(
            app.modal,
            Some(Modal::PrintMismatch { material: None, nozzle: Some(_), .. })
        ));
        let eff = app.apply_action(UiAction::ConfirmPrintMismatch { idx: 0, switch_slot: false }, 310);
        assert!(eff.contains(&UiEffect::SendCommand(UiCommand::PrintStart {
            filename: "3DBenchy_PLA_34m.gcode".into(),
        })));

        // Delete confirm flow
        let _ = app.apply_action(UiAction::RequestDeleteFile(1), 350);
        assert!(matches!(app.modal, Some(Modal::Confirm { confirm: PendingConfirm::DeleteFile(_), .. })));
        let eff = app.apply_action(UiAction::ConfirmYes, 360);
        assert!(eff.contains(&UiEffect::SendCommand(UiCommand::DeleteFile {
            path: "gcodes/CalibrationCube_PETG_18m.gcode".into(),
        })));
        assert_eq!(app.screen, Screen::Files);

        // Quiet Mode toggle during print
        let eff = app.apply_action(UiAction::ToggleSilentMode, 400);
        assert!(app.silent_mode);
        assert!(eff.contains(&UiEffect::SendCommand(UiCommand::RunGcode {
            script: "SILENT_MODE ENABLE=1".into(),
        })));
        let eff = app.apply_action(UiAction::ToggleSilentMode, 410);
        assert!(!app.silent_mode);
        assert!(eff.contains(&UiEffect::SendCommand(UiCommand::RunGcode {
            script: "SILENT_MODE ENABLE=0".into(),
        })));

        // Completed -> DismissFinished transitions cleanly to Ready; PrintAgain opens preview
        let mut done = sim.snap.clone();
        done.print_state = PrintState::Complete;
        done.print_filename = "3DBenchy_PLA_34m.gcode".into();
        app.on_snapshot(done);
        assert_eq!(app.printer_state(), PrinterUiState::Completed);
        let _ = app.apply_action(UiAction::PrintAgain, 500);
        assert_eq!(app.screen, Screen::PrintPreview(0));
        let _ = app.apply_action(UiAction::DismissFinished, 510);
        assert_eq!(app.printer_state(), PrinterUiState::Ready);
    }

    #[test]
    fn settings_nozzle_hostname_power_wifi_estop_and_snapshot_diff() {
        let (mut app, sim, _, _) = make_app_with_sim();

        // Nozzle change: same size is no-op; different size opens Confirm -> SetNozzleDiameter
        assert!(app.apply_action(UiAction::RequestNozzleSize(0.4), 100).is_empty());
        assert!(app.modal.is_none());
        let _ = app.apply_action(UiAction::RequestNozzleSize(0.6), 110);
        assert!(matches!(
            app.modal,
            Some(Modal::Confirm { confirm: PendingConfirm::ChangeNozzle(d), .. }) if (d - 0.6).abs() < 0.01
        ));
        let eff = app.apply_action(UiAction::ConfirmYes, 120);
        assert!(eff.contains(&UiEffect::SendCommand(UiCommand::SetNozzleDiameter {
            diameter_mm: 0.6,
        })));

        // Hostname keyboard editor filters invalid characters & submits valid hostname
        let _ = app.apply_action(UiAction::OpenHostnameEditor, 200);
        assert!(matches!(
            app.modal,
            Some(Modal::Keyboard { purpose: KeyboardPurpose::Hostname, .. })
        ));
        let _ = app.apply_action(UiAction::KbClear, 210);
        // Empty hostname rejected with error toast
        assert!(app.apply_action(UiAction::KbSubmit, 220).is_empty());
        assert!(app.toast.as_ref().is_some_and(|t| t.is_error));
        // Uppercase/space/underscore ignored or lowercased; valid chars kept
        for ch in ['M', 'y', '-', 'K', '2', '!', ' ', '1'] {
            let _ = app.apply_action(UiAction::KbKey(ch), 230);
        }
        let eff = app.apply_action(UiAction::KbSubmit, 240);
        assert!(eff.contains(&UiEffect::SendCommand(UiCommand::SetHostname {
            hostname: "my-k21".into(),
        })));
        assert!(app.modal.is_none());

        // Power Save, Brightness, Dim, Sleep, SleepWhilePrinting, DarkMode
        let eff = app.apply_action(UiAction::SetBrightness(60), 300);
        assert!(eff.contains(&UiEffect::SetBacklightPct(60)));
        assert_eq!(app.settings.brightness_pct, 60);
        let _ = app.apply_action(UiAction::SetDimSec(60), 310);
        let _ = app.apply_action(UiAction::SetSleepSec(600), 320);
        let _ = app.apply_action(UiAction::ToggleSleepWhilePrinting, 330);
        let _ = app.apply_action(UiAction::ToggleDarkMode, 340);
        assert!(!app.settings.dark_mode);
        let eff = app.apply_action(UiAction::EnterPowerSave, 350);
        assert!(eff.contains(&UiEffect::SendCommand(UiCommand::RunGcode {
            script: "POWER_SAVE".into(),
        })));
        assert!(eff.contains(&UiEffect::SleepNow));

        // E-Stop confirm toggle: confirmed vs immediate
        app.settings.estop_confirm = true;
        assert!(app.apply_action(UiAction::RequestEstop, 400).is_empty());
        assert!(matches!(
            app.modal,
            Some(Modal::Confirm { confirm: PendingConfirm::EmergencyStop, .. })
        ));
        let eff = app.apply_action(UiAction::ConfirmYes, 410);
        assert!(eff.contains(&UiEffect::SendCommand(UiCommand::EmergencyStop)));
        let _ = app.apply_action(UiAction::ToggleEstopConfirm, 420);
        assert!(!app.settings.estop_confirm);
        let eff = app.apply_action(UiAction::RequestEstop, 430);
        assert!(eff.contains(&UiEffect::SendCommand(UiCommand::EmergencyStop)));

        // Wi-Fi open vs secured network connect + keyboard controls
        app.on_wifi_scan(
            vec![
                WifiNetwork {
                    ssid: "OpenLab".into(),
                    bssid: "00:11:22:33:44:55".into(),
                    freq_mhz: 2437,
                    rssi_dbm: -55,
                    signal_bars: 3,
                    flags: "[ESS]".into(),
                    is_secured: false,
                },
                WifiNetwork {
                    ssid: "SecuredLab".into(),
                    bssid: "00:11:22:33:44:66".into(),
                    freq_mhz: 5180,
                    rssi_dbm: -50,
                    signal_bars: 4,
                    flags: "[WPA2-PSK]".into(),
                    is_secured: true,
                },
            ],
            500,
        );
        let open_idx = app.wifi_networks.iter().position(|n| n.ssid == "OpenLab").unwrap();
        let sec_idx = app.wifi_networks.iter().position(|n| n.ssid == "SecuredLab").unwrap();
        // Strongest signal (-50 dBm) sorts first
        assert_eq!(sec_idx, 0);
        let eff = app.apply_action(UiAction::WifiTapNetwork(open_idx), 510);
        assert!(eff.contains(&UiEffect::WifiConnect {
            ssid: "OpenLab".into(),
            psk: None,
        }));
        let _ = app.apply_action(UiAction::WifiTapNetwork(sec_idx), 520);
        let _ = app.apply_action(UiAction::KbShift, 521);
        let _ = app.apply_action(UiAction::KbKey('a'), 522);
        let _ = app.apply_action(UiAction::KbToggleSymbols, 523);
        let _ = app.apply_action(UiAction::KbKey('!'), 524);
        let _ = app.apply_action(UiAction::KbToggleShow, 525);
        let _ = app.apply_action(UiAction::KbKey('x'), 526);
        let _ = app.apply_action(UiAction::KbBackspace, 527);
        let eff = app.apply_action(UiAction::KbSubmit, 530);
        assert!(eff.contains(&UiEffect::WifiConnect {
            ssid: "SecuredLab".into(),
            psk: Some("A!".into()),
        }));
        let eff = app.apply_action(UiAction::WifiDisconnect, 540);
        assert!(eff.contains(&UiEffect::WifiDisconnect));

        // Maintenance confirms
        for (pending, expected) in [
            (PendingConfirm::KlipperRestart, UiCommand::KlipperRestart),
            (PendingConfirm::FirmwareRestart, UiCommand::FirmwareRestart),
            (
                PendingConfirm::HostPower("reboot"),
                UiCommand::HostPower { action: "reboot".into() },
            ),
            (
                PendingConfirm::MaintenanceGcode {
                    title: "Clean Nozzle".into(),
                    body: "Wipes nozzle".into(),
                    script: "NOZZLE_CLEAR".into(),
                },
                UiCommand::RunGcode { script: "NOZZLE_CLEAR".into() },
            ),
        ] {
            let _ = app.apply_action(UiAction::RequestConfirm(pending), 600);
            let eff = app.apply_action(UiAction::ConfirmYes, 610);
            assert!(eff.contains(&UiEffect::SendCommand(expected)));
        }

        // on_reply branches & display_gcode_name
        app.on_reply(UiReply::Ok { message: "Saved".into() }, 700);
        assert!(app.toast.as_ref().is_some_and(|t| !t.is_error && t.message == "Saved"));
        app.on_reply(UiReply::Err { code: 400, message: "Bad nozzle".into() }, 710);
        assert!(app.toast.as_ref().is_some_and(|t| t.is_error && t.message == "Bad nozzle"));
        assert_eq!(display_gcode_name("dir/MyPart.GCODE"), "MyPart");
        assert_eq!(display_gcode_name(".gcode"), ".gcode");

        // snapshot_visibly_equal checks
        let a = sim.snap.clone();
        let mut b = a.clone();
        b.extruder_temp = a.extruder_temp + 0.1;
        assert!(snapshot_visibly_equal(&a, &b, Screen::Home));
        b.nozzle_diameter = 0.6;
        assert!(!snapshot_visibly_equal(&a, &b, Screen::Home));
        let mut c = a.clone();
        c.hostname = "renamed".into();
        assert!(!snapshot_visibly_equal(&a, &c, Screen::Settings));

        // Tactile press highlight & multi-page Files dots rendering invariants
        let mut canvas = Canvas::new_filled(LOGICAL_W, LOGICAL_H, 0);
        let mut thumbs = ThumbCache::new(PathBuf::from("/nonexistent"), 4);
        let mut many = sim.files.clone();
        for i in 0..14 {
            let mut f = sim.files[0].clone();
            f.path = format!("Bracket_{i:02}.gcode");
            many.push(f);
        }
        app.on_files(many);
        app.screen = Screen::Files;
        app.file_page = 1;
        assert_layout_invariants(&mut app, &mut canvas, &mut thumbs, "files_multipage_dots");

        let sort_r = app
            .hit_map
            .find_rect(|a| matches!(a, UiAction::ToggleFileSort))
            .unwrap();
        let (sx, sy) = sort_r.center();
        app.set_pressed_point(Some((sx, sy)));
        assert_eq!(app.pressed_rect, Some(sort_r));
        app.render(&mut canvas, &mut thumbs);
        app.set_pressed_point(None);
        assert!(app.pressed_rect.is_none());

        // Modal backdrop NoOp target must not highlight
        app.modal = Some(Modal::Confirm {
            title: "Test".into(),
            body: "Body".into(),
            confirm_label: "OK".into(),
            danger: false,
            confirm: PendingConfirm::KlipperRestart,
        });
        app.render(&mut canvas, &mut thumbs);
        app.set_pressed_point(Some((5, 5)));
        assert!(app.pressed_rect.is_none());
    }

    #[test]
    fn filament_actions_sync_slot_e_temp_and_guard_busy_and_maintenance_grid() {
        let (mut app, sim, mut canvas, mut thumbs) = make_app_with_sim();
        app.modal = None;
        app.settings.spool_material = "PLA".into();
        let mut snap = sim.snap.clone();
        snap.cfs_connected = false;
        snap.active_slot = "E".into();
        snap.print_state = PrintState::Standby;
        snap.display_message.clear();
        snap.cfs_slots = vec![CfsSlotInfo {
            name: "E".into(),
            material: "Generic PETG".into(),
            color_rgb: 0xff_ffff,
            loaded: true,
            remaining_pct: 100,
            temp_c: 250.0,
            humidity_pct: 0,
        }];
        app.on_snapshot(snap.clone());

        // Rear spool Load & Unload must use authoritative Slot E temp (250C) & material ("Generic PETG")
        let load_eff = app.apply_action(UiAction::LoadFilament { slot: Some("E".into()) }, 100);
        assert!(load_eff.contains(&UiEffect::SendCommand(UiCommand::RunGcode {
            script: "LOAD_FILAMENT SLOT=E TEMP=250 MATERIAL=\"Generic PETG\"".into(),
        })));
        let unload_eff = app.apply_action(UiAction::UnloadFilament, 110);
        assert!(unload_eff.contains(&UiEffect::SendCommand(UiCommand::RunGcode {
            script: "UNLOAD_FILAMENT SLOT=E TEMP=250".into(),
        })));

        // Re-entry guard while FilamentBusy emits zero RunGcode commands
        let mut busy = snap.clone();
        busy.display_message = "Loading the external spool".into();
        app.on_snapshot(busy);
        assert!(app
            .apply_action(UiAction::LoadFilament { slot: Some("E".into()) }, 200)
            .is_empty());
        assert!(app.toast.as_ref().is_some_and(|t| t.is_error));
        assert!(app.apply_action(UiAction::UnloadFilament, 210).is_empty());
        assert!(app.toast.as_ref().is_some_and(|t| t.is_error));

        // Maintenance swap grid: verify all 9 macros hit-test cleanly & trigger confirm modals
        app.on_snapshot(snap);
        app.screen = Screen::Maintenance;
        app.render(&mut canvas, &mut thumbs);
        let expected_scripts = [
            "NOZZLE_PID TARGET=240 SAVE=1",
            "NOZZLE_PID_HIGH TARGET=290 SAVE=1",
            "FAN_CHECK FAN=all SPIN=1",
            "MOTOR_FAULT_CHECK",
            "FILAMENT_CAL_CHUTE",
            "NOZZLE_DEEP_CLEAN",
            "G28\nZ_TILT_ADJUST\nG28 Z\nBED_MESH_CALIBRATE\nSAVE_CONFIG",
            "INPUTSHAPER\nSAVE_CONFIG",
            "MAINTENANCE_DONE ITEM=nozzle",
        ];
        for script in expected_scripts {
            let rect = app
                .hit_map
                .find_rect(|a| matches!(a, UiAction::RequestConfirm(PendingConfirm::MaintenanceGcode { script: s, .. }) if s == script))
                .unwrap_or_else(|| panic!("missing maintenance button for {script}"));
            let (cx, cy) = rect.center();
            let hit = app
                .hit_map
                .hit_test(cx, cy)
                .cloned()
                .unwrap_or_else(|| panic!("hit_test missed maintenance button for {script}"));
            let eff = app.apply_action(hit, 300);
            assert!(eff.is_empty(), "maintenance button must open confirm modal first");
            assert!(matches!(
                &app.modal,
                Some(Modal::Confirm { confirm: PendingConfirm::MaintenanceGcode { script: s, .. }, .. }) if s == script
            ));
            let confirm_eff = app.apply_action(UiAction::ConfirmYes, 310);
            assert!(confirm_eff.contains(&UiEffect::SendCommand(UiCommand::RunGcode {
                script: script.to_string(),
            })));
            app.screen = Screen::Maintenance;
            app.render(&mut canvas, &mut thumbs);
        }
    }
}
