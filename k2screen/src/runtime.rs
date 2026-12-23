//! Event-driven runtime tying [`DisplaySink`], [`InputSource`], [`BacklightPolicy`],
//! [`WifiControl`], [`UiClient`], and [`UiApp`] together with `libc::poll` (<1% idle CPU),
//! diff-rect blitting, touch wake absorption, and `SIGUSR1` splash handoff.

use std::io;
use std::os::unix::io::RawFd;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::thread;
use std::time::{Duration, Instant};

use k2raker::ui_ipc::{UiCommand, DEFAULT_UI_IPC_SOCKET};

use crate::backlight::{
    BacklightControl, BacklightPolicy, BacklightState, SimBacklight, SysfsBacklight,
    DEFAULT_BACKLIGHT_DIR, DEFAULT_FB_BLANK_PATH, K2_PWM5_FLOOR_PCT,
};
use crate::client::{SimUiClient, UdsUiClient, UiClient};
use crate::fb::{Canvas, DisplaySink, FbDevice, Rotation, SimDisplay, DEFAULT_FB_PATH};
use crate::settings::{ScreenSettings, DEFAULT_HELIX_SETTINGS_PATH, DEFAULT_SETTINGS_PATH};
use crate::thumbs::{ThumbCache, DEFAULT_GCODES_DIR, DEFAULT_THUMB_CACHE_MAX};
use crate::touch::{EvdevTouch, GestureDetector, InputSource, TouchEvent, DEFAULT_TOUCH_PATH};
use crate::ui::{Screen, UiApp, UiEffect, LOGICAL_H, LOGICAL_W};
use crate::wifi::{
    SimWifi, WifiControl, WifiNetwork, WifiStatus, WpaSupplicantClient, DEFAULT_WPA_CLIENT_DIR,
    DEFAULT_WPA_CTRL_SOCK,
};

#[derive(Debug, Clone)]
pub struct RunConfig {
    pub fb_path: PathBuf,
    pub fb_blank_path: Option<PathBuf>,
    pub touch_path: PathBuf,
    pub backlight_dir: PathBuf,
    pub wpa_ctrl_sock: PathBuf,
    pub wpa_client_dir: PathBuf,
    pub ui_ipc_sock: PathBuf,
    pub gcodes_dir: PathBuf,
    pub settings_path: PathBuf,
    pub helix_settings_path: PathBuf,
    pub rotation: Rotation,
    pub splash_pid: Option<u32>,
    pub sim_mode: bool,
    pub max_frames: Option<u32>,
    pub screenshot_path: Option<PathBuf>,
}

impl Default for RunConfig {
    fn default() -> Self {
        Self {
            fb_path: PathBuf::from(DEFAULT_FB_PATH),
            fb_blank_path: Some(PathBuf::from(DEFAULT_FB_BLANK_PATH)),
            touch_path: PathBuf::from(DEFAULT_TOUCH_PATH),
            backlight_dir: PathBuf::from(DEFAULT_BACKLIGHT_DIR),
            wpa_ctrl_sock: PathBuf::from(DEFAULT_WPA_CTRL_SOCK),
            wpa_client_dir: PathBuf::from(DEFAULT_WPA_CLIENT_DIR),
            ui_ipc_sock: PathBuf::from(DEFAULT_UI_IPC_SOCKET),
            gcodes_dir: PathBuf::from(DEFAULT_GCODES_DIR),
            settings_path: PathBuf::from(DEFAULT_SETTINGS_PATH),
            helix_settings_path: PathBuf::from(DEFAULT_HELIX_SETTINGS_PATH),
            rotation: Rotation::Deg270,
            splash_pid: None,
            sim_mode: false,
            max_frames: None,
            screenshot_path: None,
        }
    }
}

#[derive(Debug, Clone)]
pub enum WifiUpdate {
    Status(WifiStatus),
    Scan(Vec<WifiNetwork>),
    Toast { message: String, is_error: bool },
}

pub trait WifiRunner {
    fn raw_fd(&self) -> Option<RawFd> {
        None
    }
    fn request_status(&mut self);
    fn request_scan(&mut self);
    fn request_connect(&mut self, ssid: String, psk: Option<String>);
    fn request_disconnect(&mut self);
    fn poll_updates(&mut self, out: &mut Vec<WifiUpdate>);
}

/// Synchronous [`WifiRunner`] used in deterministic simulators and headless tests.
pub struct SyncWifiRunner<W: WifiControl> {
    pub wifi: W,
    pending: Vec<WifiUpdate>,
}

impl<W: WifiControl> SyncWifiRunner<W> {
    pub fn new(wifi: W) -> Self {
        Self {
            wifi,
            pending: Vec::new(),
        }
    }
}

impl<W: WifiControl> WifiRunner for SyncWifiRunner<W> {
    fn request_status(&mut self) {
        if let Ok(st) = self.wifi.status() {
            self.pending.push(WifiUpdate::Status(st));
        }
    }

    fn request_scan(&mut self) {
        match self.wifi.scan() {
            Ok(nets) => self.pending.push(WifiUpdate::Scan(nets)),
            Err(e) => self.pending.push(WifiUpdate::Toast {
                message: format!("Wi-Fi scan error: {e}"),
                is_error: true,
            }),
        }
    }

    fn request_connect(&mut self, ssid: String, psk: Option<String>) {
        match self.wifi.connect(&ssid, psk.as_deref()) {
            Ok(()) => {
                self.pending.push(WifiUpdate::Toast {
                    message: format!("Connected to {ssid}"),
                    is_error: false,
                });
                if let Ok(st) = self.wifi.status() {
                    self.pending.push(WifiUpdate::Status(st));
                }
            }
            Err(e) => self.pending.push(WifiUpdate::Toast {
                message: format!("Wi-Fi connect failed: {e}"),
                is_error: true,
            }),
        }
    }

    fn request_disconnect(&mut self) {
        match self.wifi.disconnect() {
            Ok(()) => {
                self.pending.push(WifiUpdate::Toast {
                    message: "Wi-Fi disconnected".to_string(),
                    is_error: false,
                });
                if let Ok(st) = self.wifi.status() {
                    self.pending.push(WifiUpdate::Status(st));
                }
            }
            Err(e) => self.pending.push(WifiUpdate::Toast {
                message: format!("Wi-Fi disconnect failed: {e}"),
                is_error: true,
            }),
        }
    }

    fn poll_updates(&mut self, out: &mut Vec<WifiUpdate>) {
        out.append(&mut self.pending);
    }
}

enum WifiTask {
    Status,
    Scan,
    Connect { ssid: String, psk: Option<String> },
    Disconnect,
    Stop,
}

/// Non-blocking background Wi-Fi runner with wakeup pipe for `libc::poll`.
pub struct AsyncWifiRunner {
    req_tx: Sender<WifiTask>,
    resp_rx: Receiver<WifiUpdate>,
    wake_rd: RawFd,
    wake_wr: RawFd,
    worker: Option<thread::JoinHandle<()>>,
}

impl AsyncWifiRunner {
    pub fn start(ctrl_sock: PathBuf, client_dir: PathBuf) -> io::Result<Self> {
        let mut fds = [0 as libc::c_int; 2];
        if unsafe { libc::pipe(fds.as_mut_ptr()) } != 0 {
            return Err(io::Error::last_os_error());
        }
        for fd in fds {
            unsafe {
                let flags = libc::fcntl(fd, libc::F_GETFL);
                libc::fcntl(fd, libc::F_SETFL, flags | libc::O_NONBLOCK);
                let fd_flags = libc::fcntl(fd, libc::F_GETFD);
                libc::fcntl(fd, libc::F_SETFD, fd_flags | libc::FD_CLOEXEC);
            }
        }
        let wake_rd = fds[0];
        let wake_wr = fds[1];
        let (req_tx, req_rx) = mpsc::channel::<WifiTask>();
        let (resp_tx, resp_rx) = mpsc::channel::<WifiUpdate>();

        let worker = thread::Builder::new()
            .name("k2screen-wifi".to_string())
            .spawn(move || {
                while let Ok(task) = req_rx.recv() {
                    if matches!(task, WifiTask::Stop) {
                        break;
                    }
                    let mut runner = match WpaSupplicantClient::connect(&ctrl_sock, &client_dir) {
                        Ok(c) => Some(SyncWifiRunner::new(c)),
                        Err(e) => {
                            let _ = resp_tx.send(WifiUpdate::Toast {
                                message: format!("wpa_supplicant unavailable: {e}"),
                                is_error: true,
                            });
                            None
                        }
                    };
                    if let Some(ref mut r) = runner {
                        match task {
                            WifiTask::Status => r.request_status(),
                            WifiTask::Scan => r.request_scan(),
                            WifiTask::Connect { ssid, psk } => r.request_connect(ssid, psk),
                            WifiTask::Disconnect => r.request_disconnect(),
                            WifiTask::Stop => break,
                        }
                        let mut updates = Vec::new();
                        r.poll_updates(&mut updates);
                        for u in updates {
                            let _ = resp_tx.send(u);
                        }
                    }
                    let b = 1u8;
                    unsafe {
                        libc::write(wake_wr, &b as *const u8 as *const libc::c_void, 1);
                    }
                }
            })?;

        Ok(Self {
            req_tx,
            resp_rx,
            wake_rd,
            wake_wr,
            worker: Some(worker),
        })
    }
}

impl Drop for AsyncWifiRunner {
    fn drop(&mut self) {
        let _ = self.req_tx.send(WifiTask::Stop);
        if let Some(h) = self.worker.take() {
            let _ = h.join();
        }
        unsafe {
            libc::close(self.wake_rd);
            libc::close(self.wake_wr);
        }
    }
}

impl WifiRunner for AsyncWifiRunner {
    fn raw_fd(&self) -> Option<RawFd> {
        Some(self.wake_rd)
    }

    fn request_status(&mut self) {
        let _ = self.req_tx.send(WifiTask::Status);
    }

    fn request_scan(&mut self) {
        let _ = self.req_tx.send(WifiTask::Scan);
    }

    fn request_connect(&mut self, ssid: String, psk: Option<String>) {
        let _ = self.req_tx.send(WifiTask::Connect { ssid, psk });
    }

    fn request_disconnect(&mut self) {
        let _ = self.req_tx.send(WifiTask::Disconnect);
    }

    fn poll_updates(&mut self, out: &mut Vec<WifiUpdate>) {
        let mut buf = [0u8; 32];
        loop {
            let n =
                unsafe { libc::read(self.wake_rd, buf.as_mut_ptr().cast::<libc::c_void>(), 32) };
            if n <= 0 {
                break;
            }
        }
        while let Ok(u) = self.resp_rx.try_recv() {
            out.push(u);
        }
    }
}

struct NullTouch;
impl InputSource for NullTouch {
    fn poll_events(&mut self, _out: &mut Vec<TouchEvent>) -> io::Result<()> {
        Ok(())
    }
}

pub struct RuntimeSession<D, I, B, W, C>
where
    D: DisplaySink,
    I: InputSource,
    B: BacklightControl,
    W: WifiRunner,
    C: UiClient,
{
    pub display: D,
    pub input: I,
    pub backlight: B,
    pub policy: BacklightPolicy,
    pub wifi: W,
    pub client: C,
    pub app: UiApp,
    pub thumbs: ThumbCache,
    pub gesture: GestureDetector,
    pub settings_path: Option<PathBuf>,
    pub splash_pid: Option<u32>,
    pub splash_signaled: bool,
    pub rendered_frames: u64,
    canvas: Canvas,
    prev_canvas: Canvas,
    has_prev_frame: bool,
    absorb_until_up: bool,
    requested_initial_files: bool,
    was_connected: bool,
    current_sub_hz: u8,
    next_wifi_poll_ms: u64,
    last_alert_kind: Option<u8>,
}

impl<D, I, B, W, C> RuntimeSession<D, I, B, W, C>
where
    D: DisplaySink,
    I: InputSource,
    B: BacklightControl,
    W: WifiRunner,
    C: UiClient,
{
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        display: D,
        input: I,
        mut backlight: B,
        wifi: W,
        client: C,
        settings: ScreenSettings,
        settings_path: Option<PathBuf>,
        gcodes_dir: PathBuf,
        splash_pid: Option<u32>,
    ) -> Self {
        let mut policy = BacklightPolicy::new(0);
        settings.apply_to_backlight_policy(&mut policy);
        let _ = backlight.set_power(true);
        let _ = backlight.set_brightness_pct(settings.brightness_pct);

        Self {
            display,
            input,
            backlight,
            policy,
            wifi,
            client,
            app: UiApp::new(settings),
            thumbs: ThumbCache::new(gcodes_dir, DEFAULT_THUMB_CACHE_MAX),
            gesture: GestureDetector::default(),
            settings_path,
            splash_pid,
            splash_signaled: false,
            rendered_frames: 0,
            canvas: Canvas::new_filled(LOGICAL_W, LOGICAL_H, 0),
            prev_canvas: Canvas::new_filled(LOGICAL_W, LOGICAL_H, 0),
            has_prev_frame: false,
            absorb_until_up: false,
            requested_initial_files: false,
            was_connected: false,
            current_sub_hz: 1,
            next_wifi_poll_ms: 0,
            last_alert_kind: None,
        }
    }

    fn alert_wake_kind(state: &crate::ui::PrinterUiState) -> Option<u8> {
        match state {
            crate::ui::PrinterUiState::Fault { .. } => Some(1),
            crate::ui::PrinterUiState::Completed => Some(2),
            crate::ui::PrinterUiState::PowerLossRecovery { .. } => Some(3),
            _ => None,
        }
    }

    pub fn canvas(&self) -> &Canvas {
        &self.canvas
    }

    pub fn desired_sub_hz(&self) -> u8 {
        if self.policy.state() == BacklightState::Sleeping {
            return 0;
        }
        let active_activity = self.app.is_busy() || matches!(self.app.screen, Screen::Filament);
        if self.policy.state() == BacklightState::Awake && active_activity {
            4
        } else {
            1
        }
    }

    pub fn step(&mut self, now_ms: u64) {
        let prev_bl_state = self.policy.state();

        // 1. Poll touch events with wake absorption (ignore entire wake stroke until Up)
        let mut raw_events = Vec::new();
        let _ = self.input.poll_events(&mut raw_events);
        for ev in raw_events {
            match ev {
                TouchEvent::Down { x, y, .. } => {
                    if let Ok(true) = self.policy.on_touch(now_ms, &mut self.backlight) {
                        self.absorb_until_up = true;
                        continue;
                    }
                    if !self.absorb_until_up {
                        self.app.set_pressed_point(Some((x, y)));
                        if let Some(g) = self.gesture.on_event(ev, now_ms) {
                            let eff = self.app.handle_gesture(g, now_ms);
                            self.apply_effects(eff, now_ms);
                        }
                    }
                }
                TouchEvent::Move { .. } => {
                    if self.absorb_until_up {
                        continue;
                    }
                    if let Some(g) = self.gesture.on_event(ev, now_ms) {
                        if matches!(g, crate::touch::TouchGesture::DragStart { .. }) {
                            self.app.set_pressed_point(None);
                        }
                        let eff = self.app.handle_gesture(g, now_ms);
                        self.apply_effects(eff, now_ms);
                    }
                }
                TouchEvent::Up { .. } => {
                    if self.absorb_until_up {
                        self.absorb_until_up = false;
                        continue;
                    }
                    self.app.set_pressed_point(None);
                    if let Some(g) = self.gesture.on_event(ev, now_ms) {
                        let eff = self.app.handle_gesture(g, now_ms);
                        self.apply_effects(eff, now_ms);
                    }
                }
            }
        }
        if !self.absorb_until_up {
            if let Some(g) = self.gesture.tick(now_ms) {
                let eff = self.app.handle_gesture(g, now_ms);
                self.apply_effects(eff, now_ms);
            }
        }

        // 2. Poll UI IPC snapshots & async command replies
        match self.client.poll_snapshot() {
            Ok(Some(snap)) => self.app.on_snapshot(snap),
            Ok(None) => self.app.set_connected(self.client.is_connected()),
            Err(_) => {
                self.app.set_connected(false);
                self.requested_initial_files = false;
            }
        }
        // Automatically wake a dimmed or sleeping panel when a print finishes, faults,
        // or offers Power-Loss Recovery so status is visible immediately across the room.
        let new_alert = Self::alert_wake_kind(&self.app.printer_state());
        if new_alert.is_some() && new_alert != self.last_alert_kind {
            let _ = self.policy.wake(now_ms, &mut self.backlight);
        }
        self.last_alert_kind = new_alert;
        let is_conn = self.client.is_connected();
        if is_conn && !self.was_connected {
            self.current_sub_hz = 1;
        }
        self.was_connected = is_conn;

        if is_conn && !self.requested_initial_files {
            self.requested_initial_files = true;
            let _ = self.client.submit_command(UiCommand::ListFiles {
                root: "gcodes".to_string(),
            });
        }
        for env in self.client.drain_replies() {
            self.app.on_reply(env.reply, now_ms);
        }

        // 3. Poll Wi-Fi runner updates & passive refresh only when not sleeping
        let bl_before_tick = self.policy.state();
        if bl_before_tick != BacklightState::Sleeping && now_ms >= self.next_wifi_poll_ms {
            self.next_wifi_poll_ms = now_ms.saturating_add(15_000);
            self.wifi.request_status();
        }
        let mut wifi_updates = Vec::new();
        self.wifi.poll_updates(&mut wifi_updates);
        for u in wifi_updates {
            match u {
                WifiUpdate::Status(st) => self.app.on_wifi_status(st),
                WifiUpdate::Scan(nets) => self.app.on_wifi_scan(nets, now_ms),
                WifiUpdate::Toast { message, is_error } => {
                    self.app.show_toast(message, is_error, now_ms);
                }
            }
        }

        // 4. Tick toast + backlight idle dim/sleep policy + adaptive IPC rate
        self.app.tick(now_ms);
        let is_printing = matches!(
            self.app.snap.print_state,
            k2raker::ui_ipc::PrintState::Printing | k2raker::ui_ipc::PrintState::Paused
        );
        let _ = self
            .policy
            .tick(now_ms, is_printing, &mut self.backlight);
        let cur_bl_state = self.policy.state();

        if prev_bl_state == BacklightState::Sleeping && cur_bl_state != BacklightState::Sleeping {
            self.app.dirty = true;
            if is_conn {
                let _ = self.client.submit_command(UiCommand::GetSnapshot);
            }
        }

        if is_conn {
            let want_hz = self.desired_sub_hz();
            if want_hz != self.current_sub_hz {
                if self
                    .client
                    .submit_command(UiCommand::Subscribe { active_hz: want_hz })
                    .is_ok()
                {
                    self.current_sub_hz = want_hz;
                }
            }
        }

        // 5. Dirty-rect diff blit when UI needs render and panel is awake/dimmed
        if cur_bl_state != BacklightState::Sleeping && self.app.dirty {
            self.app.render(&mut self.canvas, &mut self.thumbs);
            let dirty_rect = if self.has_prev_frame {
                self.canvas.diff_bounds(&self.prev_canvas)
            } else {
                Some(crate::fb::Rect::new(
                    0,
                    0,
                    LOGICAL_W as i32,
                    LOGICAL_H as i32,
                ))
            };
            if let Some(r) = dirty_rect {
                let _ = self.display.present_rect(&self.canvas, r);
                self.rendered_frames += 1;
                if self.has_prev_frame {
                    if let Some((x, y, w, h)) =
                        r.clamp_u32(self.canvas.width, self.canvas.height)
                    {
                        let lw = self.canvas.width as usize;
                        let x0 = x as usize;
                        let x1 = x0 + (w as usize);
                        for row in (y as usize)..((y + h) as usize) {
                            let off = row * lw;
                            self.prev_canvas.pixels[off + x0..off + x1]
                                .copy_from_slice(&self.canvas.pixels[off + x0..off + x1]);
                        }
                    }
                } else {
                    self.prev_canvas.pixels.copy_from_slice(&self.canvas.pixels);
                    self.has_prev_frame = true;
                }
                if !self.splash_signaled {
                    self.splash_signaled = true;
                    if let Some(pid) = self.splash_pid {
                        signal_splash_handoff(pid);
                    }
                }
            }
        }
    }

    fn apply_effects(&mut self, effects: Vec<UiEffect>, now_ms: u64) {
        for eff in effects {
            match eff {
                UiEffect::SendCommand(cmd) => {
                    if let Err(e) = self.client.submit_command(cmd) {
                        self.app.show_toast(format!("IPC error: {e}"), true, now_ms);
                    }
                }
                UiEffect::SetBacklightPct(pct) => {
                    self.app.settings.apply_to_backlight_policy(&mut self.policy);
                    if self.policy.state() == BacklightState::Awake {
                        let _ = self.backlight.set_brightness_pct(pct);
                    }
                }
                UiEffect::SleepNow => {
                    self.absorb_until_up = false;
                    let _ = self.policy.sleep_now(&mut self.backlight);
                }
                UiEffect::SaveSettings(s) => {
                    s.apply_to_backlight_policy(&mut self.policy);
                    if let Some(ref p) = self.settings_path {
                        let _ = s.save_atomic(p);
                    }
                }
                UiEffect::WifiRefresh => self.wifi.request_status(),
                UiEffect::WifiScan => self.wifi.request_scan(),
                UiEffect::WifiConnect { ssid, psk } => self.wifi.request_connect(ssid, psk),
                UiEffect::WifiDisconnect => self.wifi.request_disconnect(),
            }
        }
    }
}

fn signal_splash_handoff(pid: u32) {
    if pid > 1 {
        unsafe {
            libc::kill(pid as libc::pid_t, libc::SIGUSR1);
        }
    }
}

static STOP_RUNTIME: AtomicBool = AtomicBool::new(false);

extern "C" fn handle_stop_sig(_sig: libc::c_int) {
    STOP_RUNTIME.store(true, Ordering::SeqCst);
}

#[cfg(target_os = "linux")]
fn install_runtime_signals() {
    STOP_RUNTIME.store(false, Ordering::SeqCst);
    unsafe {
        let mut sa: libc::sigaction = std::mem::zeroed();
        sa.sa_sigaction = handle_stop_sig as *const () as usize;
        libc::sigemptyset(&mut sa.sa_mask);
        sa.sa_flags = 0;
        libc::sigaction(libc::SIGTERM, &sa, std::ptr::null_mut());
        libc::sigaction(libc::SIGINT, &sa, std::ptr::null_mut());
    }
}

pub fn run_main(cfg: &RunConfig) -> i32 {
    if cfg.sim_mode {
        return run_sim_session(cfg);
    }
    run_hardware(cfg)
}

fn run_sim_session(cfg: &RunConfig) -> i32 {
    let settings = ScreenSettings::default();
    let display = SimDisplay::new(LOGICAL_W, LOGICAL_H, cfg.rotation);
    let mut sim_client = SimUiClient::new();
    let touch = crate::touch::SimTouch::default_k2_sim();
    let bl = SimBacklight::new(settings.brightness_pct, K2_PWM5_FLOOR_PCT);
    let mut wifi = SimWifi::default();
    wifi.current = WifiStatus {
        state: "COMPLETED".to_string(),
        ssid: "Lab5G".to_string(),
        bssid: "aa:bb:cc:dd:ee:ff".to_string(),
        ip_address: "192.168.1.146".to_string(),
        freq_mhz: 5260,
        signal_dbm: Some(-58),
    };
    sim_client.snap.ip_addresses = vec!["192.168.1.146".to_string()];

    let mut sess = RuntimeSession::new(
        display,
        touch,
        bl,
        SyncWifiRunner::new(wifi),
        sim_client,
        settings,
        None,
        cfg.gcodes_dir.clone(),
        cfg.splash_pid,
    );

    let frames = cfg.max_frames.unwrap_or(2).clamp(1, 120);
    for i in 0..frames {
        sess.step(u64::from(i) * 50);
    }
    if let Some(ref out) = cfg.screenshot_path {
        if let Err(e) = sess.display.save_png(out) {
            eprintln!("k2screen run --sim: failed writing screenshot {}: {e}", out.display());
            return 1;
        }
    }
    0
}

fn run_hardware(cfg: &RunConfig) -> i32 {
    install_runtime_signals();
    let settings = ScreenSettings::load_or_migrate(&cfg.settings_path, &cfg.helix_settings_path);

    let fb = match FbDevice::open_with_rotation(&cfg.fb_path, cfg.rotation.degrees()) {
        Ok(f) => f,
        Err(e) => {
            eprintln!("k2screen: failed opening {}: {e}", cfg.fb_path.display());
            return 1;
        }
    };
    let info = fb.info();
    let touch: Box<dyn InputSource> =
        match EvdevTouch::open(&cfg.touch_path, info.xres, info.yres, cfg.rotation) {
            Ok(t) => Box::new(t),
            Err(e) => {
                eprintln!(
                    "k2screen: warning: touch {} unavailable ({e}); continuing display-only",
                    cfg.touch_path.display()
                );
                Box::new(NullTouch)
            }
        };

    struct BoxInput(Box<dyn InputSource>);
    impl InputSource for BoxInput {
        fn raw_fd(&self) -> Option<RawFd> {
            self.0.raw_fd()
        }
        fn poll_events(&mut self, out: &mut Vec<TouchEvent>) -> io::Result<()> {
            self.0.poll_events(out)
        }
    }

    struct BoxBacklight(Box<dyn BacklightControl>);
    impl BacklightControl for BoxBacklight {
        fn get_brightness_pct(&self) -> io::Result<u8> {
            self.0.get_brightness_pct()
        }
        fn set_brightness_pct(&mut self, pct: u8) -> io::Result<()> {
            self.0.set_brightness_pct(pct)
        }
        fn set_power(&mut self, on: bool) -> io::Result<()> {
            self.0.set_power(on)
        }
        fn probe(&self) -> io::Result<crate::backlight::BacklightProbeInfo> {
            self.0.probe()
        }
    }

    let mut sys_bl = SysfsBacklight::new(&cfg.backlight_dir, K2_PWM5_FLOOR_PCT);
    if let Some(ref blank_path) = cfg.fb_blank_path {
        sys_bl = sys_bl.with_fb_blank_path(blank_path);
    }
    let backlight: Box<dyn BacklightControl> = if sys_bl.probe().is_ok() {
        Box::new(sys_bl)
    } else {
        eprintln!(
            "k2screen: warning: backlight {} unavailable; using virtual backlight",
            cfg.backlight_dir.display()
        );
        Box::new(SimBacklight::new(settings.brightness_pct, K2_PWM5_FLOOR_PCT))
    };

    let wifi = match AsyncWifiRunner::start(cfg.wpa_ctrl_sock.clone(), cfg.wpa_client_dir.clone())
    {
        Ok(w) => w,
        Err(e) => {
            eprintln!("k2screen: failed starting wifi worker: {e}");
            return 1;
        }
    };

    let client = UdsUiClient::new(&cfg.ui_ipc_sock, 1);

    let mut sess = RuntimeSession::new(
        fb,
        BoxInput(touch),
        BoxBacklight(backlight),
        wifi,
        client,
        settings,
        Some(cfg.settings_path.clone()),
        cfg.gcodes_dir.clone(),
        cfg.splash_pid,
    );

    let start = Instant::now();
    while !STOP_RUNTIME.load(Ordering::SeqCst) {
        let now_ms = start.elapsed().as_millis() as u64;
        let prev_f = sess.rendered_frames;
        sess.step(now_ms);
        if let Some(max_f) = cfg.max_frames {
            if sess.rendered_frames >= u64::from(max_f) {
                break;
            }
        }
        if sess.rendered_frames > prev_f {
            if let Some(ref out) = cfg.screenshot_path {
                let _ = sess.canvas().save_png(out);
            }
        }

        let timeout_ms = if sess.gesture.is_active() {
            50
        } else if sess.app.toast.is_some() {
            100
        } else {
            match sess.policy.state() {
                BacklightState::Sleeping => 1000,
                BacklightState::Dimmed => 500,
                BacklightState::Awake => 250,
            }
        };
        let mut fds = Vec::with_capacity(3);
        if let Some(fd) = sess.input.raw_fd() {
            fds.push(libc::pollfd {
                fd,
                events: libc::POLLIN,
                revents: 0,
            });
        }
        if let Some(fd) = sess.client.raw_fd() {
            fds.push(libc::pollfd {
                fd,
                events: libc::POLLIN,
                revents: 0,
            });
        }
        if let Some(fd) = sess.wifi.raw_fd() {
            fds.push(libc::pollfd {
                fd,
                events: libc::POLLIN,
                revents: 0,
            });
        }

        if fds.is_empty() {
            thread::sleep(Duration::from_millis(timeout_ms as u64));
        } else {
            unsafe {
                libc::poll(fds.as_mut_ptr(), fds.len() as libc::nfds_t, timeout_ms);
            }
        }
    }

    0
}

pub fn capture_fb_to_png(fb_path: &Path, rotation: Rotation, out_png: &Path) -> io::Result<(u32, u32)> {
    let canvas = FbDevice::capture_canvas(fb_path, rotation)?;
    canvas.save_png(out_png)?;
    Ok((canvas.width, canvas.height))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::touch::SimTouch;
    use std::time::{SystemTime, UNIX_EPOCH};

    #[test]
    fn runtime_session_handles_wake_absorption_dirty_rects_and_sim_cli() {
        let mut cfg = RunConfig::default();
        cfg.sim_mode = true;
        cfg.max_frames = Some(3);
        let seed = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let tmp = std::env::temp_dir().join(format!("k2screen-rt-{}-{seed}", std::process::id()));
        std::fs::create_dir_all(&tmp).unwrap();
        let shot = tmp.join("sim_shot.png");
        cfg.screenshot_path = Some(shot.clone());
        assert_eq!(run_main(&cfg), 0);
        assert!(shot.is_file());
        assert!(std::fs::read(&shot).unwrap().starts_with(b"\x89PNG"));

        // Exercise RuntimeSession wake-absorption + full sleep + settings atomic save
        let settings = ScreenSettings {
            dim_sec: 1,
            sleep_sec: 2,
            brightness_pct: 80,
            dim_brightness_pct: 20,
            ..ScreenSettings::default()
        };
        let display = SimDisplay::new(LOGICAL_W, LOGICAL_H, Rotation::Deg270);
        let touch = SimTouch::default_k2_sim();
        let bl = SimBacklight::new(80, K2_PWM5_FLOOR_PCT);
        let wifi = SimWifi::default();
        let client = SimUiClient::new();
        let settings_file = tmp.join("settings.json");

        let mut sess = RuntimeSession::new(
            display,
            touch,
            bl,
            SyncWifiRunner::new(wifi),
            client,
            settings,
            Some(settings_file.clone()),
            tmp.clone(),
            None,
        );

        // First step renders full frame & requests file list
        sess.step(0);
        assert_eq!(sess.rendered_frames, 1);
        assert_eq!(sess.app.files.len(), 2);

        // Advance past sleep -> backlight turns off
        sess.step(2500);
        assert_eq!(sess.policy.state(), BacklightState::Sleeping);
        assert!(!sess.backlight.power_on);

        // Tap directly over E-STOP while sleeping -> MUST wake backlight & absorb the entire Down+Up!
        sess.app.render(&mut sess.canvas.clone(), &mut sess.thumbs);
        let estop_r = sess
            .app
            .hit_map
            .find_rect(|a| matches!(a, crate::ui::UiAction::RequestEstop))
            .unwrap();
        let (ex, ey) = estop_r.center();
        sess.input.push_tap(ex, ey);
        sess.step(2600);
        assert_eq!(sess.policy.state(), BacklightState::Awake);
        assert!(sess.backlight.power_on);
        assert!(sess.app.modal.is_none()); // E-stop modal was NOT opened!

        // Second tap after wake opens E-STOP confirm modal!
        sess.input.push_tap(ex, ey);
        sess.step(2700);
        assert!(sess.app.modal.is_some());

        // Missing /dev/fb0 for capture_fb_to_png returns error cleanly
        assert!(capture_fb_to_png(Path::new("/nonexistent/fb0"), Rotation::Deg270, &shot).is_err());

        // Exercise apply_effects (SleepNow, SaveSettings, WifiRefresh/Scan/Connect/Disconnect, SetBacklightPct)
        sess.apply_effects(vec![
            UiEffect::SetBacklightPct(75),
            UiEffect::SaveSettings(ScreenSettings::default()),
            UiEffect::SleepNow,
            UiEffect::WifiRefresh,
            UiEffect::WifiScan,
            UiEffect::WifiConnect {
                ssid: "Workshop5G".into(),
                psk: Some("wrong-pw".into()),
            },
            UiEffect::WifiConnect {
                ssid: "Workshop5G".into(),
                psk: Some("correct-pass".into()),
            },
            UiEffect::WifiDisconnect,
        ], 2750);
        sess.step(2800);
        assert!(settings_file.is_file());

        // Exercise AsyncWifiRunner against a mock UNIX datagram wpa_supplicant socket
        let wpa_sock = tmp.join("wlan0");
        let wpa_cli_dir = tmp.join("wpa_cli");
        std::fs::create_dir_all(&wpa_cli_dir).unwrap();
        let srv_wpa = std::os::unix::net::UnixDatagram::bind(&wpa_sock).unwrap();
        let wpa_th = thread::spawn(move || {
            let mut buf = [0u8; 512];
            for _ in 0..4 {
                let Ok((n, peer)) = srv_wpa.recv_from(&mut buf) else {
                    break;
                };
                let cmd = std::str::from_utf8(&buf[..n]).unwrap_or("");
                let rep = if cmd == "STATUS" {
                    "wpa_state=COMPLETED\nssid=AsyncNet\nip_address=192.168.1.146\nfreq=5260\n"
                } else if cmd == "SIGNAL_POLL" {
                    "RSSI=-60\n"
                } else if cmd == "SCAN_RESULTS" {
                    "bssid / frequency / signal level / flags / ssid\naa:bb:cc:11:22:33\t5260\t-60\t[WPA2-PSK]\tAsyncNet\n"
                } else {
                    "OK\n"
                };
                if let Some(p) = peer.as_pathname() {
                    let _ = srv_wpa.send_to(rep.as_bytes(), p);
                }
            }
        });

        let mut runner = AsyncWifiRunner::start(wpa_sock, wpa_cli_dir).unwrap();
        assert!(runner.raw_fd().is_some());
        runner.request_status();
        runner.request_scan();
        let mut updates = Vec::new();
        let wdl = Instant::now() + Duration::from_secs(3);
        while updates.len() < 2 && Instant::now() < wdl {
            runner.poll_updates(&mut updates);
            thread::sleep(Duration::from_millis(20));
        }
        assert!(updates.len() >= 2);
        drop(runner);
        let _ = wpa_th.join();

        // Verify jitter-suppression + Sleeping unsubscribe (hz=0) + wake re-subscribe (>=1 Hz)
        let mut s2 = RuntimeSession::new(
            SimDisplay::new(LOGICAL_W, LOGICAL_H, Rotation::Deg270),
            SimTouch::default_k2_sim(),
            SimBacklight::new(80, K2_PWM5_FLOOR_PCT),
            SyncWifiRunner::new(SimWifi::default()),
            SimUiClient::new(),
            ScreenSettings {
                dim_sec: 1,
                sleep_sec: 2,
                ..ScreenSettings::default()
            },
            None,
            tmp.clone(),
            None,
        );
        s2.step(0);
        let frames0 = s2.rendered_frames;
        assert_eq!(s2.desired_sub_hz(), 1);
        // Sub-0.1C change (24.50 -> ~24.48C) rounds identically to 24.5° and triggers ZERO renders
        s2.client.advance_time(0.01);
        s2.step(250);
        assert_eq!(s2.rendered_frames, frames0);

        // Sleep transitions sub rate to 0 and skips rendering even when dirty
        s2.step(2500);
        assert_eq!(s2.policy.state(), BacklightState::Sleeping);
        assert_eq!(s2.desired_sub_hz(), 0);
        assert_eq!(s2.current_sub_hz, 0);
        s2.app.dirty = true;
        s2.step(2600);
        assert_eq!(s2.rendered_frames, frames0);

        // Wake touch restores sub_hz >= 1; identical pixels skip redundant fb blit, new pixels blit immediately
        s2.input.push_tap(400, 240);
        s2.step(2700);
        assert_eq!(s2.policy.state(), BacklightState::Awake);
        assert_eq!(s2.current_sub_hz, 1);
        assert_eq!(s2.rendered_frames, frames0);
        let files_r = s2
            .app
            .hit_map
            .find_rect(|a| matches!(a, crate::ui::UiAction::OpenScreen(Screen::Files)))
            .unwrap();
        let (fx, fy) = files_r.center();
        s2.input.push_tap(fx, fy);
        s2.step(2750);
        assert!(s2.rendered_frames > frames0);

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn runtime_session_ipc_error_toast_uses_current_time_and_end_to_end_rear_spool_and_print() {
        use crate::client::UiClient;
        use k2raker::ui_ipc::{UiReply, UiReplyEnvelope, UiSnapshot};

        // 1. Failing UiClient verifies IPC error toast uses current `now_ms` (never hardcoded 0)
        struct FailingClient;
        impl UiClient for FailingClient {
            fn is_connected(&self) -> bool {
                false
            }
            fn poll_snapshot(&mut self) -> std::io::Result<Option<UiSnapshot>> {
                Ok(None)
            }
            fn latest_snapshot(&self) -> Option<&UiSnapshot> {
                None
            }
            fn send_command(&mut self, _cmd: UiCommand) -> std::io::Result<UiReply> {
                Err(std::io::Error::new(std::io::ErrorKind::BrokenPipe, "pipe down"))
            }
            fn submit_command(&mut self, _cmd: UiCommand) -> std::io::Result<u32> {
                Err(std::io::Error::new(std::io::ErrorKind::BrokenPipe, "pipe down"))
            }
            fn drain_replies(&mut self) -> Vec<UiReplyEnvelope> {
                Vec::new()
            }
        }

        let seed = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let tmp = std::env::temp_dir().join(format!("k2screen-e2e-{}-{seed}", std::process::id()));
        std::fs::create_dir_all(tmp.join(".thumbs")).unwrap();
        let mut thumb = Canvas::new_filled(32, 32, 0xff1d_4ed8);
        thumb.fill_rect(8, 8, 16, 16, 0xfff8_fafc);
        thumb
            .save_png(tmp.join(".thumbs/3DBenchy_PLA_34m-300x300.png"))
            .unwrap();

        let mut fail_sess = RuntimeSession::new(
            SimDisplay::new(LOGICAL_W, LOGICAL_H, Rotation::Deg270),
            SimTouch::default_k2_sim(),
            SimBacklight::new(80, K2_PWM5_FLOOR_PCT),
            SyncWifiRunner::new(SimWifi::default()),
            FailingClient,
            ScreenSettings::default(),
            None,
            tmp.clone(),
            None,
        );
        fail_sess.apply_effects(
            vec![UiEffect::SendCommand(UiCommand::RunGcode {
                script: "G28".into(),
            })],
            60_000,
        );
        let t = fail_sess.app.toast.as_ref().expect("IPC error toast set");
        assert!(t.is_error);
        assert!(t.message.contains("pipe down"));
        assert_eq!(t.expires_ms, 68_500);
        fail_sess.step(60_100);
        assert!(fail_sess.app.toast.is_some());
        fail_sess.step(68_500);
        assert!(fail_sess.app.toast.is_none());

        // 2. Full touch-coordinate rear-spool filament & print journey on RuntimeSession
        let mut sess = RuntimeSession::new(
            SimDisplay::new(LOGICAL_W, LOGICAL_H, Rotation::Deg270),
            SimTouch::default_k2_sim(),
            SimBacklight::new(80, K2_PWM5_FLOOR_PCT),
            SyncWifiRunner::new(SimWifi::default()),
            SimUiClient::new_rear_spool(),
            ScreenSettings::default(),
            None,
            tmp.clone(),
            None,
        );
        let mut now = 10_000u64;
        sess.step(now);

        let tap_rt = |s: &mut RuntimeSession<
            SimDisplay,
            SimTouch,
            SimBacklight,
            SyncWifiRunner<SimWifi>,
            SimUiClient,
        >,
                      pred: &dyn Fn(&crate::ui::UiAction) -> bool,
                      clock: &mut u64| {
            let r = s
                .app
                .hit_map
                .find_rect(pred)
                .expect("expected target in HitMap");
            let (cx, cy) = r.center();
            s.input.push_tap(cx, cy);
            *clock += 50;
            s.step(*clock);
        };

        // Filament -> Load Spool with empty sensor -> readable long error banner
        tap_rt(&mut sess, &|a| matches!(a, crate::ui::UiAction::OpenScreen(Screen::Filament)), &mut now);
        tap_rt(
            &mut sess,
            &|a| matches!(a, crate::ui::UiAction::LoadFilament { slot: Some(s) } if s == "E"),
            &mut now,
        );
        assert!(sess.app.toast.as_ref().unwrap().is_error);
        assert!(sess
            .app
            .toast
            .as_ref()
            .unwrap()
            .message
            .contains("rear spool holder"));

        // Tap banner to dismiss, insert filament, Load Spool + Unload Spool succeed
        tap_rt(&mut sess, &|a| matches!(a, crate::ui::UiAction::DismissToast), &mut now);
        assert!(sess.app.toast.is_none());
        sess.client.snap.filament_detected = true;
        now += 50;
        sess.step(now);
        tap_rt(
            &mut sess,
            &|a| matches!(a, crate::ui::UiAction::LoadFilament { slot: Some(s) } if s == "E"),
            &mut now,
        );
        assert_eq!(sess.client.snap.display_message, "Loading the external spool");
        // Re-entry guard blocks UnloadFilament while FilamentBusy is still active.
        tap_rt(&mut sess, &|a| matches!(a, crate::ui::UiAction::UnloadFilament), &mut now);
        assert!(sess.app.toast.as_ref().is_some_and(|t| t.is_error && t.message.contains("already in progress")));
        assert!(sess.client.snap.filament_detected);
        tap_rt(&mut sess, &|a| matches!(a, crate::ui::UiAction::DismissToast), &mut now);
        // Simulate _STAGE CLEAR=1 once LOAD_FILAMENT completes.
        sess.client.snap.display_message.clear();
        sess.client.mark_snapshot_dirty();
        now += 50;
        sess.step(now);
        tap_rt(&mut sess, &|a| matches!(a, crate::ui::UiAction::UnloadFilament), &mut now);
        assert!(!sess.client.snap.filament_detected);

        // Files -> SelectFile -> StartPreviewPrint -> advance to Complete + zero idle redraws
        tap_rt(&mut sess, &|a| matches!(a, crate::ui::UiAction::OpenScreen(Screen::Files)), &mut now);
        tap_rt(&mut sess, &|a| matches!(a, crate::ui::UiAction::SelectFile(0)), &mut now);
        tap_rt(&mut sess, &|a| matches!(a, crate::ui::UiAction::StartPreviewPrint(0)), &mut now);
        assert_eq!(sess.app.screen, Screen::Home);
        assert_eq!(sess.client.snap.print_state, k2raker::ui_ipc::PrintState::Printing);
        sess.client.advance_time(2500.0);
        now += 100;
        sess.step(now);
        assert_eq!(
            sess.app.snap.print_state,
            k2raker::ui_ipc::PrintState::Complete
        );
        // Advance past any active transient toast TTL, then verify 0 redraws while idle
        now += 4000;
        sess.step(now);
        assert!(sess.app.toast.is_none());
        let frames_settled = sess.rendered_frames;
        for step_i in 1..=5 {
            sess.step(now + step_i * 1000);
        }
        assert_eq!(sess.rendered_frames, frames_settled);

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn runtime_session_auto_wakes_on_alert_tracks_press_highlight_and_async_wifi_runner() {
        let mut sess = RuntimeSession::new(
            SimDisplay::new(LOGICAL_W, LOGICAL_H, Rotation::Deg270),
            SimTouch::default_k2_sim(),
            SimBacklight::new(80, K2_PWM5_FLOOR_PCT),
            SyncWifiRunner::new(SimWifi::default()),
            SimUiClient::new(),
            ScreenSettings {
                dim_sec: 1,
                sleep_sec: 2,
                sleep_while_printing: true,
                ..ScreenSettings::default()
            },
            None,
            PathBuf::from("/nonexistent"),
            None,
        );
        sess.step(0);

        // 1. Tactile press highlight tracks TouchEvent::Down -> Up and clears on DragStart
        let files_r = sess
            .app
            .hit_map
            .find_rect(|a| matches!(a, crate::ui::UiAction::OpenScreen(Screen::Files)))
            .unwrap();
        let (fx, fy) = files_r.center();
        sess.input.push_event(TouchEvent::Down { id: 0, x: fx, y: fy });
        sess.step(100);
        assert_eq!(sess.app.pressed_rect, Some(files_r));
        sess.input.push_event(TouchEvent::Move { id: 0, x: fx + 25, y: fy });
        sess.step(120);
        assert!(sess.app.pressed_rect.is_none());
        sess.input.push_event(TouchEvent::Up { id: 0, x: fx + 25, y: fy });
        sess.step(140);
        assert!(sess.app.pressed_rect.is_none());

        // 2. Sleep while idle, then print Completed wakes panel automatically
        sess.step(3000);
        assert_eq!(sess.policy.state(), BacklightState::Sleeping);
        sess.client.snap.print_state = k2raker::ui_ipc::PrintState::Complete;
        sess.client.snap.print_filename = "3DBenchy_PLA_34m.gcode".into();
        sess.client.mark_snapshot_dirty();
        sess.step(3100);
        assert_eq!(sess.policy.state(), BacklightState::Awake);
        assert!(sess.backlight.power_on);
        assert_eq!(sess.backlight.brightness_pct, 80);

        // 3. Sleep again, then Fault wakes panel automatically
        sess.step(6000);
        assert_eq!(sess.policy.state(), BacklightState::Sleeping);
        sess.client.snap.klippy_state = "shutdown".into();
        sess.client.snap.klippy_state_message = "MCU fault".into();
        sess.client.mark_snapshot_dirty();
        sess.step(6100);
        assert_eq!(sess.policy.state(), BacklightState::Awake);

        // 4. AsyncWifiRunner worker handles status/scan/connect/disconnect + error toast via wake pipe
        let tmp = std::env::temp_dir().join(format!(
            "k2screen-async-wifi-{}-{}",
            std::process::id(),
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let cli_dir = tmp.join("client");
        std::fs::create_dir_all(&cli_dir).unwrap();
        let ctrl_sock = tmp.join("wlan0");

        // Missing socket emits error toast cleanly
        let mut missing_runner = AsyncWifiRunner::start(ctrl_sock.clone(), cli_dir.clone()).unwrap();
        assert!(missing_runner.raw_fd().is_some());
        missing_runner.request_status();
        let mut err_updates = Vec::new();
        for _ in 0..40 {
            missing_runner.poll_updates(&mut err_updates);
            if !err_updates.is_empty() {
                break;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        assert!(err_updates.iter().any(|u| matches!(u, WifiUpdate::Toast { is_error: true, .. })));
        drop(missing_runner);

        // Live mock wpa_supplicant datagram server exercises full AsyncWifiRunner worker
        let srv = std::os::unix::net::UnixDatagram::bind(&ctrl_sock).unwrap();
        srv.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
        let srv_stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let srv_stop_c = std::sync::Arc::clone(&srv_stop);
        let srv_handle = std::thread::spawn(move || {
            let mut buf = [0u8; 1024];
            while !srv_stop_c.load(std::sync::atomic::Ordering::Relaxed) {
                let Ok((n, peer)) = srv.recv_from(&mut buf) else {
                    break;
                };
                let cmd = std::str::from_utf8(&buf[..n]).unwrap_or("");
                let Some(peer_path) = peer.as_pathname() else {
                    continue;
                };
                let resp = match cmd {
                    "STATUS" => "wpa_state=COMPLETED\nssid=AsyncNet\nip_address=192.168.1.50\nfreq=5180\n",
                    "SIGNAL_POLL" => "RSSI=-50\n",
                    "SCAN" => "OK\n",
                    "SCAN_RESULTS" => {
                        "bssid / frequency / signal level / flags / ssid\n\
                         11:22:33:44:55:66\t5180\t-50\t[WPA2-PSK][ESS]\tAsyncNet\n"
                    }
                    "LIST_NETWORKS" => "network id / ssid / bssid / flags\n0\tAsyncNet\tany\t[CURRENT]\n",
                    s if s.starts_with("SET_NETWORK") || s.starts_with("SELECT_NETWORK") => "OK\n",
                    "DISCONNECT" | "SAVE_CONFIG" => "OK\n",
                    _ => "OK\n",
                };
                let _ = srv.send_to(resp.as_bytes(), peer_path);
            }
        });

        let mut runner = AsyncWifiRunner::start(ctrl_sock.clone(), cli_dir).unwrap();
        runner.request_status();
        runner.request_scan();
        runner.request_connect("AsyncNet".into(), Some("password123".into()));
        runner.request_disconnect();
        let mut updates = Vec::new();
        for _ in 0..80 {
            runner.poll_updates(&mut updates);
            if updates.len() >= 5 {
                break;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        drop(runner);
        srv_stop.store(true, std::sync::atomic::Ordering::Relaxed);
        let _ = srv_handle.join();
        assert!(updates.iter().any(|u| matches!(u, WifiUpdate::Status(st) if st.ssid == "AsyncNet")));
        assert!(updates.iter().any(|u| matches!(u, WifiUpdate::Scan(n) if n.len() == 1)));
        assert!(updates.iter().any(|u| matches!(u, WifiUpdate::Toast { is_error: false, .. })));
        let _ = std::fs::remove_dir_all(&tmp);
    }
}
