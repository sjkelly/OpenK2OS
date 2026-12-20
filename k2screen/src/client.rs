//! Binary UDS UI IPC client (`/run/k2raker-ui.sock`) with auto-reconnect
//! and [`SimUiClient`] full K2 printer state/thermal/print/CFS simulator.

use std::io::{self, ErrorKind, Read, Write};
use std::os::unix::io::{AsRawFd, RawFd};
use std::os::unix::net::UnixStream;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use k2raker::ui_ipc::{
    wire, CfsSlotInfo, MotorHealthInfo, PrintState, ServiceStatusInfo, UiCommand,
    UiCommandEnvelope, UiFileEntry, UiIpcBackend, UiReply, UiReplyEnvelope, UiSnapshot,
    DEFAULT_UI_IPC_SOCKET,
};

pub trait UiClient {
    fn raw_fd(&self) -> Option<RawFd> {
        None
    }
    fn is_connected(&self) -> bool;
    fn poll_snapshot(&mut self) -> io::Result<Option<UiSnapshot>>;
    fn latest_snapshot(&self) -> Option<&UiSnapshot>;
    fn send_command(&mut self, cmd: UiCommand) -> io::Result<UiReply>;
    fn submit_command(&mut self, cmd: UiCommand) -> io::Result<u32>;
    fn drain_replies(&mut self) -> Vec<UiReplyEnvelope>;
}

/// Non-blocking binary UNIX domain socket client talking to `k2raker` `/run/k2raker-ui.sock`.
pub struct UdsUiClient {
    socket_path: PathBuf,
    active_hz: u8,
    stream: Option<UnixStream>,
    acc: wire::FrameAccumulator,
    latest: Option<UiSnapshot>,
    pending_replies: Vec<UiReplyEnvelope>,
    next_req_id: u32,
    backoff_ms: u64,
    next_connect_at: Instant,
}

impl UdsUiClient {
    pub fn new(socket_path: impl Into<PathBuf>, active_hz: u8) -> Self {
        Self {
            socket_path: socket_path.into(),
            active_hz: active_hz.clamp(1, 10),
            stream: None,
            acc: wire::FrameAccumulator::new(),
            latest: None,
            pending_replies: Vec::new(),
            next_req_id: 1,
            backoff_ms: 100,
            next_connect_at: Instant::now(),
        }
    }

    pub fn default_k2() -> Self {
        Self::new(DEFAULT_UI_IPC_SOCKET, 4)
    }

    /// Connect, fetch one fresh `UiSnapshot` and optional `ListFiles` (used by `k2screen probe`).
    pub fn probe_socket(sock_path: impl AsRef<Path>) -> io::Result<(UiSnapshot, Vec<UiFileEntry>)> {
        let mut cli = Self::new(sock_path.as_ref(), 4);
        cli.ensure_connected()?;
        let snap = match cli.send_command(UiCommand::GetSnapshot)? {
            UiReply::Snapshot(s) => s,
            other => {
                return Err(io::Error::new(
                    ErrorKind::InvalidData,
                    format!("unexpected GetSnapshot reply: {other:?}"),
                ))
            }
        };
        let files = match cli.send_command(UiCommand::ListFiles {
            root: "gcodes".to_string(),
        })? {
            UiReply::Files(f) => f,
            _ => Vec::new(),
        };
        cli.latest = Some(snap.clone());
        Ok((snap, files))
    }

    fn ensure_connected(&mut self) -> io::Result<()> {
        if self.stream.is_some() {
            return Ok(());
        }
        let now = Instant::now();
        if now < self.next_connect_at {
            return Err(io::Error::new(
                ErrorKind::WouldBlock,
                "waiting for UI IPC reconnect backoff",
            ));
        }

        match UnixStream::connect(&self.socket_path) {
            Ok(mut s) => {
                s.set_read_timeout(Some(Duration::from_secs(3)))?;
                let (mt, _) = wire::read_frame(&mut s)?;
                if mt != wire::MSG_SERVER_HELLO {
                    return Err(io::Error::new(
                        ErrorKind::InvalidData,
                        "expected K2UI ServerHello",
                    ));
                }
                s.set_nonblocking(true)?;
                self.stream = Some(s);
                self.acc = wire::FrameAccumulator::new();
                self.backoff_ms = 100;
                // Subscribe for pushed telemetry snapshots cleanly
                let req_id = self.alloc_req_id();
                let sub = UiCommandEnvelope {
                    req_id,
                    cmd: UiCommand::Subscribe {
                        active_hz: self.active_hz,
                    },
                };
                if let Err(e) = self.write_command_frame(&sub) {
                    self.disconnect_with_backoff();
                    return Err(e);
                }
                Ok(())
            }
            Err(e) => {
                self.disconnect_with_backoff();
                Err(e)
            }
        }
    }

    fn disconnect_with_backoff(&mut self) {
        self.stream = None;
        self.acc = wire::FrameAccumulator::new();
        self.pending_replies.clear();
        self.next_connect_at = Instant::now() + Duration::from_millis(self.backoff_ms);
        self.backoff_ms = (self.backoff_ms * 2).min(2000);
    }

    fn alloc_req_id(&mut self) -> u32 {
        let id = self.next_req_id;
        self.next_req_id = self.next_req_id.wrapping_add(1).max(1);
        id
    }

    fn write_command_frame(&mut self, env: &UiCommandEnvelope) -> io::Result<()> {
        let Some(ref mut s) = self.stream else {
            return Err(io::Error::new(ErrorKind::NotConnected, "UI IPC disconnected"));
        };
        let payload = env.to_bytes();
        let hdr = wire::encode_frame_header(wire::MSG_COMMAND, 0, payload.len())?;
        let mut full = Vec::with_capacity(wire::FRAME_HEADER_LEN + payload.len());
        full.extend_from_slice(&hdr);
        full.extend_from_slice(&payload);

        let mut off = 0usize;
        let deadline = Instant::now() + Duration::from_secs(2);
        while off < full.len() {
            match s.write(&full[off..]) {
                Ok(0) => {
                    return Err(io::Error::new(ErrorKind::WriteZero, "UDS write closed"));
                }
                Ok(n) => off += n,
                Err(e) if e.kind() == ErrorKind::WouldBlock => {
                    if Instant::now() >= deadline {
                        return Err(io::Error::new(ErrorKind::TimedOut, "UDS write timeout"));
                    }
                    std::thread::sleep(Duration::from_millis(2));
                }
                Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                Err(e) => return Err(e),
            }
        }
        Ok(())
    }

    fn drain_socket(&mut self) -> io::Result<Option<UiSnapshot>> {
        let Some(ref mut s) = self.stream else {
            return Ok(None);
        };
        let mut buf = [0u8; 8192];
        let mut disconnected = false;
        loop {
            match s.read(&mut buf) {
                Ok(0) => {
                    disconnected = true;
                    break;
                }
                Ok(n) => self.acc.push(&buf[..n]),
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                Err(_) => {
                    disconnected = true;
                    break;
                }
            }
        }

        let mut newest = None;
        loop {
            match self.acc.next_frame() {
                Ok(Some((mt, pl))) => match mt {
                    wire::MSG_SNAPSHOT => {
                        if let Ok(snap) = UiSnapshot::from_bytes(&pl) {
                            self.latest = Some(snap.clone());
                            newest = Some(snap);
                        }
                    }
                    wire::MSG_COMMAND_REPLY => {
                        if let Ok(rep) = UiReplyEnvelope::from_bytes(&pl) {
                            self.pending_replies.push(rep);
                        }
                    }
                    _ => {}
                },
                Ok(None) => break,
                Err(_) => {
                    disconnected = true;
                    break;
                }
            }
        }

        if disconnected {
            self.disconnect_with_backoff();
            return Err(io::Error::new(
                ErrorKind::ConnectionReset,
                "UI IPC server disconnected",
            ));
        }

        Ok(newest)
    }
}

impl UiClient for UdsUiClient {
    fn raw_fd(&self) -> Option<RawFd> {
        self.stream.as_ref().map(|s| s.as_raw_fd())
    }

    fn is_connected(&self) -> bool {
        self.stream.is_some()
    }

    fn poll_snapshot(&mut self) -> io::Result<Option<UiSnapshot>> {
        if let Err(e) = self.ensure_connected() {
            if e.kind() == ErrorKind::WouldBlock {
                return Ok(None);
            }
            return Err(e);
        }
        self.drain_socket()
    }

    fn latest_snapshot(&self) -> Option<&UiSnapshot> {
        self.latest.as_ref()
    }

    fn submit_command(&mut self, cmd: UiCommand) -> io::Result<u32> {
        self.ensure_connected()?;
        let req_id = self.alloc_req_id();
        let env = UiCommandEnvelope { req_id, cmd };
        if let Err(e) = self.write_command_frame(&env) {
            self.disconnect_with_backoff();
            return Err(e);
        }
        Ok(req_id)
    }

    fn drain_replies(&mut self) -> Vec<UiReplyEnvelope> {
        std::mem::take(&mut self.pending_replies)
    }

    fn send_command(&mut self, cmd: UiCommand) -> io::Result<UiReply> {
        let req_id = self.submit_command(cmd)?;

        let deadline = Instant::now() + Duration::from_secs(3);
        loop {
            if let Some(pos) = self.pending_replies.iter().position(|r| r.req_id == req_id) {
                return Ok(self.pending_replies.remove(pos).reply);
            }
            if let Err(e) = self.drain_socket() {
                return Err(e);
            }
            if let Some(pos) = self.pending_replies.iter().position(|r| r.req_id == req_id) {
                return Ok(self.pending_replies.remove(pos).reply);
            }
            if Instant::now() >= deadline {
                return Err(io::Error::new(
                    ErrorKind::TimedOut,
                    "timed out waiting for UI command reply",
                ));
            }
            std::thread::sleep(Duration::from_millis(5));
        }
    }
}

/// Full deterministic printer state, thermal, print progress, CFS, and FOC servo simulator.
#[derive(Debug, Clone)]
pub struct SimUiClient {
    pub snap: UiSnapshot,
    pub files: Vec<UiFileEntry>,
    pub ambient_temp_c: f32,
    pub gcode_log: Vec<String>,
    pending_snapshot: bool,
    relative_mode: bool,
    next_req_id: u32,
    queued_replies: Vec<UiReplyEnvelope>,
}

impl Default for SimUiClient {
    fn default() -> Self {
        Self::new()
    }
}

impl SimUiClient {
    pub fn new() -> Self {
        let snap = UiSnapshot {
            seq: 1,
            timestamp_s: 1700000000.0,
            klippy_state: "ready".to_string(),
            klippy_state_message: "Printer is ready".to_string(),
            hostname: "k2plus-sim".to_string(),
            printer_model: "Creality K2 Plus (Simulated)".to_string(),
            ip_addresses: vec!["192.168.1.146".to_string()],
            extruder_temp: 24.2,
            extruder_target: 0.0,
            bed_temp: 23.0,
            bed_target: 0.0,
            has_chamber_heater: true,
            chamber_temp: 23.2,
            chamber_target: 0.0,
            part_fan: 0.0,
            aux_fan: 0.0,
            exhaust_fan: 0.0,
            chamber_led: 0.5,
            homed_axes: String::new(),
            position: [0.0, 0.0, 0.0, 0.0],
            gcode_position: [0.0, 0.0, 0.0, 0.0],
            speed_factor: 1.0,
            extrude_factor: 1.0,
            print_state: PrintState::Standby,
            filament_detected: true,
            cfs_connected: true,
            active_slot: "A".to_string(),
            cfs_slots: vec![
                CfsSlotInfo {
                    name: "A".to_string(),
                    material: "PLA".to_string(),
                    color_rgb: 0xff3b_82f6,
                    loaded: true,
                    remaining_pct: 85,
                    temp_c: 25.0,
                    humidity_pct: 22,
                },
                CfsSlotInfo {
                    name: "B".to_string(),
                    material: "PETG".to_string(),
                    color_rgb: 0xffef_4444,
                    loaded: true,
                    remaining_pct: 60,
                    temp_c: 25.2,
                    humidity_pct: 21,
                },
                CfsSlotInfo {
                    name: "C".to_string(),
                    material: String::new(),
                    color_rgb: 0,
                    loaded: false,
                    remaining_pct: 0,
                    temp_c: 25.1,
                    humidity_pct: 23,
                },
                CfsSlotInfo {
                    name: "D".to_string(),
                    material: "ABS".to_string(),
                    color_rgb: 0xff18_181b,
                    loaded: true,
                    remaining_pct: 95,
                    temp_c: 25.0,
                    humidity_pct: 20,
                },
                CfsSlotInfo {
                    name: "E".to_string(),
                    material: "PLA".to_string(),
                    color_rgb: 0xffff_ffff,
                    loaded: true,
                    remaining_pct: 70,
                    temp_c: 24.0,
                    humidity_pct: 0,
                },
            ],
            motors: vec![
                MotorHealthInfo {
                    axis: "x".into(),
                    temp_c: 41.0,
                    iq_ma: 280,
                    id_ma: 10,
                    fault_code: 0,
                    online: true,
                },
                MotorHealthInfo {
                    axis: "y".into(),
                    temp_c: 43.5,
                    iq_ma: 310,
                    id_ma: 12,
                    fault_code: 0,
                    online: true,
                },
                MotorHealthInfo {
                    axis: "z".into(),
                    temp_c: 37.2,
                    iq_ma: 190,
                    id_ma: 5,
                    fault_code: 0,
                    online: true,
                },
                MotorHealthInfo {
                    axis: "z1".into(),
                    temp_c: 36.8,
                    iq_ma: 185,
                    id_ma: 4,
                    fault_code: 0,
                    online: true,
                },
                MotorHealthInfo {
                    axis: "e".into(),
                    temp_c: 32.0,
                    iq_ma: 140,
                    id_ma: 0,
                    fault_code: 0,
                    online: true,
                },
            ],
            cpu_temp_c: 46.5,
            mem_used_kb: 112_000,
            mem_total_kb: 494_856,
            services: vec![
                ServiceStatusInfo {
                    name: "klipper".into(),
                    active: true,
                },
                ServiceStatusInfo {
                    name: "moonraker".into(),
                    active: true,
                },
                ServiceStatusInfo {
                    name: "klipper-k2busd".into(),
                    active: true,
                },
                ServiceStatusInfo {
                    name: "webcamd".into(),
                    active: true,
                },
                ServiceStatusInfo {
                    name: "k2screen".into(),
                    active: true,
                },
            ],
            ..UiSnapshot::default()
        };

        let files = vec![
            UiFileEntry {
                path: "3DBenchy_PLA_34m.gcode".to_string(),
                size_bytes: 2_450_112,
                modified_ts: 1700000100.0,
                estimated_time_s: 2040,
                filament_total_mm: 4210.5,
                layer_count: 240,
                first_layer_bed_temp: 60.0,
                first_layer_extruder_temp: 220.0,
                thumb_rel_path: ".thumbs/3DBenchy_PLA_34m-300x300.png".to_string(),
                filament_type: "PLA".to_string(),
                nozzle_diameter: 0.4,
            },
            UiFileEntry {
                path: "CalibrationCube_PETG_18m.gcode".to_string(),
                size_bytes: 612_400,
                modified_ts: 1700000050.0,
                estimated_time_s: 1080,
                filament_total_mm: 1820.0,
                layer_count: 100,
                first_layer_bed_temp: 75.0,
                first_layer_extruder_temp: 245.0,
                thumb_rel_path: ".thumbs/CalibrationCube_PETG_18m-300x300.png".to_string(),
                filament_type: "PETG".to_string(),
                nozzle_diameter: 0.4,
            },
        ];

        Self {
            snap,
            files,
            ambient_temp_c: 23.0,
            gcode_log: Vec::new(),
            pending_snapshot: true,
            relative_mode: false,
            next_req_id: 1,
            queued_replies: Vec::new(),
        }
    }

    /// Rear-spool (no CFS) K2 Plus simulator configuration matching `cfs_fitted: false`.
    pub fn new_rear_spool() -> Self {
        let mut s = Self::new();
        s.snap.cfs_connected = false;
        s.snap.active_slot = "E".to_string();
        s.snap.filament_detected = false;
        for c in &mut s.snap.cfs_slots {
            if c.name == "E" {
                c.material = String::new();
                c.loaded = false;
                c.remaining_pct = 0;
            } else {
                c.material = String::new();
                c.color_rgb = 0;
                c.loaded = false;
                c.remaining_pct = 0;
                c.temp_c = 0.0;
                c.humidity_pct = 0;
            }
        }
        s
    }

    /// Mark `self.snap` as modified so the next `poll_snapshot()` delivers it to `UiApp`.
    pub fn mark_snapshot_dirty(&mut self) {
        self.snap.seq = self.snap.seq.wrapping_add(1);
        self.pending_snapshot = true;
    }

    pub fn advance_time(&mut self, dt_s: f32) {
        if dt_s <= 0.0 {
            return;
        }
        self.snap.seq = self.snap.seq.wrapping_add(1);
        self.snap.timestamp_s += f64::from(dt_s);

        let ramp = |cur: f32, target: f32, ambient: f32, rate_up: f32, rate_down: f32| -> (f32, f32) {
            if target > ambient + 0.1 {
                let next = if cur < target {
                    (cur + rate_up * dt_s).min(target)
                } else {
                    (cur - rate_down * dt_s).max(target)
                };
                let power = if next + 2.0 < target {
                    1.0
                } else {
                    ((target - next).max(0.0) / 5.0 + 0.15).min(1.0)
                };
                (next, power)
            } else {
                let next = (cur - rate_down * dt_s).max(ambient);
                (next, 0.0)
            }
        };

        let (et, ep) = ramp(self.snap.extruder_temp, self.snap.extruder_target, self.ambient_temp_c, 6.5, 1.8);
        self.snap.extruder_temp = et;
        self.snap.extruder_power = ep;

        let (bt, bp) = ramp(self.snap.bed_temp, self.snap.bed_target, self.ambient_temp_c, 1.5, 0.5);
        self.snap.bed_temp = bt;
        self.snap.bed_power = bp;

        if self.snap.has_chamber_heater {
            let (ct, cp) = ramp(
                self.snap.chamber_temp,
                self.snap.chamber_target,
                self.ambient_temp_c,
                0.8,
                0.25,
            );
            self.snap.chamber_temp = ct;
            self.snap.chamber_power = cp;
        }

        if self.snap.print_state == PrintState::Printing {
            self.snap.total_duration_s += dt_s;
            self.snap.print_duration_s += dt_s;
            let est = self
                .files
                .iter()
                .find(|f| f.path == self.snap.print_filename)
                .map(|f| f.estimated_time_s.max(10) as f32)
                .unwrap_or(120.0);
            let next_prog = (self.snap.print_progress + dt_s / est).min(1.0);
            self.snap.print_progress = next_prog;
            let layers = self.snap.total_layers.max(1);
            self.snap.current_layer = ((next_prog * layers as f32).round() as u32).clamp(1, layers);
            self.snap.filament_used_mm += dt_s * 12.0;
            if next_prog >= 1.0 {
                self.snap.print_state = PrintState::Complete;
                self.snap.print_message = "Done".to_string();
            }
        }
        self.pending_snapshot = true;
    }

    pub fn apply_command(&mut self, cmd: UiCommand) -> UiReply {
        self.snap.seq = self.snap.seq.wrapping_add(1);
        self.pending_snapshot = true;
        match cmd {
            UiCommand::Subscribe { .. } => UiReply::Ok {
                message: "subscribed".to_string(),
            },
            UiCommand::GetSnapshot => UiReply::Snapshot(self.snap.clone()),
            UiCommand::EmergencyStop => {
                self.snap.klippy_state = "shutdown".to_string();
                self.snap.klippy_state_message = "Emergency Stop (M112)".to_string();
                self.snap.extruder_target = 0.0;
                self.snap.bed_target = 0.0;
                self.snap.chamber_target = 0.0;
                self.snap.extruder_power = 0.0;
                self.snap.bed_power = 0.0;
                self.snap.chamber_power = 0.0;
                self.snap.part_fan = 0.0;
                if self.snap.print_state == PrintState::Printing
                    || self.snap.print_state == PrintState::Paused
                {
                    self.snap.print_state = PrintState::Error;
                }
                UiReply::Ok {
                    message: "emergency_stop".to_string(),
                }
            }
            UiCommand::SetHeater { heater, target_c } => {
                let t = target_c.max(0.0);
                if heater.contains("extruder") {
                    self.snap.extruder_target = t;
                } else if heater.contains("bed") {
                    self.snap.bed_target = t;
                } else if heater.contains("chamber") {
                    self.snap.chamber_target = t;
                }
                UiReply::Ok {
                    message: format!("{heater}={t:.1}"),
                }
            }
            UiCommand::SetFan { fan, speed } => {
                let s = speed.clamp(0.0, 1.0);
                if fan == "fan" || fan == "part" {
                    self.snap.part_fan = s;
                } else if fan.contains("aux") {
                    self.snap.aux_fan = s;
                } else if fan.contains("exhaust") {
                    self.snap.exhaust_fan = s;
                }
                UiReply::Ok {
                    message: "ok".to_string(),
                }
            }
            UiCommand::SetLed { value, .. } => {
                self.snap.chamber_led = value.clamp(0.0, 1.0);
                UiReply::Ok {
                    message: "ok".to_string(),
                }
            }
            UiCommand::PrintStart { filename }
            | UiCommand::PrintEdited { filename, .. } => {
                let meta = self.files.iter().find(|f| f.path == filename).cloned();
                self.snap.print_state = PrintState::Printing;
                self.snap.print_filename = filename;
                self.snap.print_progress = 0.0;
                self.snap.print_duration_s = 0.0;
                self.snap.total_duration_s = 0.0;
                self.snap.filament_used_mm = 0.0;
                self.snap.current_layer = 1;
                self.snap.total_layers = meta.as_ref().map(|m| m.layer_count).unwrap_or(50);
                if let Some(m) = meta {
                    self.snap.extruder_target = m.first_layer_extruder_temp;
                    self.snap.bed_target = m.first_layer_bed_temp;
                }
                UiReply::Ok {
                    message: "printing".to_string(),
                }
            }
            UiCommand::PrintPause => {
                if self.snap.print_state == PrintState::Printing {
                    self.snap.print_state = PrintState::Paused;
                }
                UiReply::Ok {
                    message: "paused".to_string(),
                }
            }
            UiCommand::PrintResume => {
                if self.snap.print_state == PrintState::Paused {
                    self.snap.print_state = PrintState::Printing;
                }
                UiReply::Ok {
                    message: "resumed".to_string(),
                }
            }
            UiCommand::PrintCancel => {
                self.snap.print_state = PrintState::Cancelled;
                self.snap.extruder_target = 0.0;
                self.snap.bed_target = 0.0;
                UiReply::Ok {
                    message: "cancelled".to_string(),
                }
            }
            UiCommand::ListFiles { .. } => UiReply::Files(self.files.clone()),
            UiCommand::DeleteFile { path } => {
                let name = path.strip_prefix("gcodes/").unwrap_or(&path);
                self.files.retain(|f| f.path != name);
                UiReply::Ok {
                    message: "deleted".to_string(),
                }
            }
            UiCommand::RunGcode { script } => {
                self.gcode_log.push(script.clone());
                for line in script.lines() {
                    let up = line.trim().to_ascii_uppercase();
                    if up.is_empty() {
                        continue;
                    }
                    if up.starts_with("G28") {
                        self.snap.homed_axes = "xyz".to_string();
                    } else if up == "M112" {
                        return self.apply_command(UiCommand::EmergencyStop);
                    } else if up == "M84" {
                        self.snap.homed_axes.clear();
                    } else if up == "G91" {
                        self.relative_mode = true;
                    } else if up == "G90" {
                        self.relative_mode = false;
                    } else if up.starts_with("G0 ") || up.starts_with("G1 ") {
                        for tok in up.split_whitespace().skip(1) {
                            if let Some(v) = tok.strip_prefix('X').and_then(|s| s.parse::<f32>().ok()) {
                                self.snap.position[0] = if self.relative_mode {
                                    (self.snap.position[0] + v).clamp(0.0, 350.0)
                                } else {
                                    v.clamp(0.0, 350.0)
                                };
                                self.snap.gcode_position[0] = self.snap.position[0];
                            } else if let Some(v) = tok.strip_prefix('Y').and_then(|s| s.parse::<f32>().ok()) {
                                self.snap.position[1] = if self.relative_mode {
                                    (self.snap.position[1] + v).clamp(0.0, 350.0)
                                } else {
                                    v.clamp(0.0, 350.0)
                                };
                                self.snap.gcode_position[1] = self.snap.position[1];
                            } else if let Some(v) = tok.strip_prefix('Z').and_then(|s| s.parse::<f32>().ok()) {
                                self.snap.position[2] = if self.relative_mode {
                                    (self.snap.position[2] + v).clamp(0.0, 350.0)
                                } else {
                                    v.clamp(0.0, 350.0)
                                };
                                self.snap.gcode_position[2] = self.snap.position[2];
                            }
                        }
                    } else if up.starts_with("M220 ") {
                        if let Some(s) = up.split_whitespace().find_map(|t| t.strip_prefix('S')) {
                            if let Ok(pct) = s.parse::<f32>() {
                                self.snap.speed_factor = (pct / 100.0).clamp(0.1, 3.0);
                            }
                        }
                    } else if up.starts_with("M221 ") {
                        if let Some(s) = up.split_whitespace().find_map(|t| t.strip_prefix('S')) {
                            if let Ok(pct) = s.parse::<f32>() {
                                self.snap.extrude_factor = (pct / 100.0).clamp(0.1, 3.0);
                            }
                        }
                    } else if up.starts_with("SET_GCODE_OFFSET") && up.contains("Z_ADJUST=") {
                        if let Some(part) = up.split("Z_ADJUST=").nth(1) {
                            if let Some(val_str) = part.split_whitespace().next() {
                                if let Ok(dv) = val_str.parse::<f32>() {
                                    self.snap.z_offset += dv;
                                }
                            }
                        }
                    } else if up.starts_with("CFS_LOAD_SLOT") {
                        if !self.snap.cfs_connected {
                            return UiReply::Err {
                                code: 400,
                                message: "This printer has no CFS: use LOAD_FILAMENT / UNLOAD_FILAMENT".into(),
                            };
                        }
                        if let Some(slot) = parse_gcode_kv(&up, "SLOT") {
                            self.snap.active_slot = slot.clone();
                            self.snap.filament_detected = true;
                            for c in &mut self.snap.cfs_slots {
                                c.loaded = c.name.eq_ignore_ascii_case(&slot);
                            }
                            self.snap.display_message = format!("Loading slot {slot} and purging");
                        }
                    } else if up.starts_with("CFS_SLOT_SET ") {
                        if let Some(slot) = parse_gcode_kv(&up, "SLOT") {
                            let mat = parse_gcode_kv(&up, "TYPE")
                                .or_else(|| parse_gcode_kv(&up, "MATERIAL"))
                                .unwrap_or_default();
                            if let Some(c) = self
                                .snap
                                .cfs_slots
                                .iter_mut()
                                .find(|c| c.name.eq_ignore_ascii_case(&slot))
                            {
                                if !mat.is_empty() {
                                    c.material = mat;
                                }
                                c.loaded = true;
                            }
                        }
                    } else if up.starts_with("CFS_UNLOAD_ACTIVE") {
                        if !self.snap.cfs_connected {
                            return UiReply::Err {
                                code: 400,
                                message: "This printer has no CFS: use LOAD_FILAMENT / UNLOAD_FILAMENT".into(),
                            };
                        }
                        self.snap.active_slot.clear();
                        self.snap.filament_detected = false;
                        for c in &mut self.snap.cfs_slots {
                            c.loaded = false;
                        }
                        self.snap.display_message = "Unloading CFS".to_string();
                    } else if up == "LOAD_FILAMENT" || up.starts_with("LOAD_FILAMENT ") {
                        let slot = parse_gcode_kv(&up, "SLOT");
                        let temp = parse_gcode_kv(&up, "TEMP")
                            .and_then(|v| v.parse::<f32>().ok())
                            .unwrap_or(220.0);
                        let material = parse_gcode_kv(&up, "MATERIAL");
                        if self.snap.cfs_connected && slot.is_none() {
                            return UiReply::Err {
                                code: 400,
                                message: "This printer loads from the CFS: LOAD_FILAMENT SLOT=A-D (SLOT=E for the rear spool), or use the CFS panel".into(),
                            };
                        }
                        let rear = slot.as_deref() == Some("E") || !self.snap.cfs_connected;
                        if rear {
                            if !self.snap.filament_detected {
                                return UiReply::Err {
                                    code: 400,
                                    message: "Push the filament in from the rear spool holder until it stops at the extruder, then run LOAD_FILAMENT again".into(),
                                };
                            }
                            self.snap.extruder_target = temp;
                            self.snap.active_slot = "E".to_string();
                            if let Some(mat) = material {
                                if let Some(c) = self.snap.cfs_slots.iter_mut().find(|c| c.name == "E") {
                                    c.material = mat;
                                    c.loaded = true;
                                }
                            }
                            self.snap.display_message = "Loading the external spool".to_string();
                        } else if let Some(s) = slot {
                            self.snap.active_slot = s.clone();
                            self.snap.filament_detected = true;
                            for c in &mut self.snap.cfs_slots {
                                c.loaded = c.name.eq_ignore_ascii_case(&s);
                            }
                            self.snap.display_message = format!("Loading slot {s} and purging");
                        }
                    } else if up == "UNLOAD_FILAMENT" || up.starts_with("UNLOAD_FILAMENT ") {
                        let slot = parse_gcode_kv(&up, "SLOT");
                        let temp = parse_gcode_kv(&up, "TEMP")
                            .and_then(|v| v.parse::<f32>().ok())
                            .unwrap_or(220.0);
                        let rear = slot.as_deref() == Some("E") || !self.snap.cfs_connected;
                        if rear {
                            self.snap.extruder_target = temp;
                            self.snap.filament_detected = false;
                            if self.snap.cfs_connected {
                                self.snap.active_slot.clear();
                            } else {
                                self.snap.active_slot = "E".to_string();
                            }
                            for c in &mut self.snap.cfs_slots {
                                if c.name == "E" {
                                    c.loaded = false;
                                }
                            }
                            self.snap.display_message = "Unloading the external spool".to_string();
                        } else if self.snap.active_slot.is_empty() && self.snap.filament_detected {
                            return UiReply::Err {
                                code: 400,
                                message: "No CFS slot is active, but filament is in the extruder. Use UNLOAD_FILAMENT SLOT=E for the rear spool.".into(),
                            };
                        } else {
                            self.snap.active_slot.clear();
                            self.snap.filament_detected = false;
                            for c in &mut self.snap.cfs_slots {
                                c.loaded = false;
                            }
                            self.snap.display_message = "Unloading CFS".to_string();
                        }
                    } else if up.starts_with("PLR_RESUME") {
                        let fname = self.snap.plr_filename.clone();
                        let layer = self.snap.plr_layer;
                        self.snap.plr_available = false;
                        if !fname.is_empty() {
                            self.snap.print_filename = fname;
                        }
                        self.snap.print_state = PrintState::Printing;
                        self.snap.current_layer = layer.max(1);
                    } else if up.starts_with("PLR_DISCARD") {
                        self.snap.plr_available = false;
                        self.snap.plr_filename.clear();
                        self.snap.plr_layer = 0;
                    } else if up.starts_with("SILENT_MODE") {
                        let on = up.contains("ENABLE=1");
                        self.snap.speed_factor = if on { 0.5 } else { 1.0 };
                        self.snap.display_message = if on {
                            "Silent mode ON".to_string()
                        } else {
                            "Silent mode OFF".to_string()
                        };
                    } else if up.starts_with("POWER_SAVE") {
                        self.snap.extruder_target = 0.0;
                        self.snap.bed_target = 0.0;
                        self.snap.chamber_target = 0.0;
                        self.snap.part_fan = 0.0;
                        self.snap.aux_fan = 0.0;
                        self.snap.exhaust_fan = 0.0;
                        self.snap.chamber_led = 0.0;
                        self.snap.homed_axes.clear();
                        self.snap.display_message = "Power save active".to_string();
                    } else if up.starts_with("NOZZLE_CLEAR") {
                        self.snap.display_message = "Scrubbing the nozzle on the strip".to_string();
                    } else if up.starts_with("BED_MESH_CALIBRATE") {
                        self.snap.display_message = "Bed mesh".to_string();
                    } else if up.starts_with("INPUTSHAPER") || up.starts_with("SHAPER_CALIBRATE") {
                        self.snap.display_message = "Calibrating input shaper".to_string();
                    } else if up.starts_with("SAVE_CONFIG") {
                        self.snap.display_message = "Configuration saved".to_string();
                    }
                }
                UiReply::Ok {
                    message: "ok".to_string(),
                }
            }
            UiCommand::ServiceAction { service, action } => {
                let active = action != "stop";
                if let Some(s) = self.snap.services.iter_mut().find(|s| s.name == service) {
                    s.active = active;
                }
                UiReply::Ok {
                    message: format!("{action} {service}"),
                }
            }
            UiCommand::HostPower { action } => UiReply::Ok { message: action },
            UiCommand::FirmwareRestart | UiCommand::KlipperRestart => {
                self.snap.klippy_state = "ready".to_string();
                self.snap.klippy_state_message = "Printer is ready".to_string();
                UiReply::Ok {
                    message: "restarted".to_string(),
                }
            }
            UiCommand::SetNozzleDiameter { diameter_mm } => {
                if !diameter_mm.is_finite() || !(0.15..=1.2).contains(&diameter_mm) {
                    return UiReply::Err {
                        code: 400,
                        message: "Nozzle size must be between 0.2 and 1.2 mm".to_string(),
                    };
                }
                if matches!(
                    self.snap.print_state,
                    PrintState::Printing | PrintState::Paused
                ) {
                    return UiReply::Err {
                        code: 409,
                        message: "Finish or cancel the active print before changing nozzle size"
                            .to_string(),
                    };
                }
                let snapped = (diameter_mm * 100.0).round() / 100.0;
                self.snap.nozzle_diameter = snapped;
                UiReply::Ok {
                    message: format!("Nozzle set to {snapped:.1} mm"),
                }
            }
            UiCommand::SetHostname { hostname } => {
                match k2raker::machine::validate_hostname(&hostname) {
                    Ok(h) => {
                        self.snap.hostname = h.clone();
                        UiReply::Ok {
                            message: format!("Hostname set to {h}.local"),
                        }
                    }
                    Err(e) => UiReply::Err {
                        code: 400,
                        message: e,
                    },
                }
            }
        }
    }
}

impl UiClient for SimUiClient {
    fn is_connected(&self) -> bool {
        true
    }

    fn poll_snapshot(&mut self) -> io::Result<Option<UiSnapshot>> {
        if self.pending_snapshot {
            self.pending_snapshot = false;
            Ok(Some(self.snap.clone()))
        } else {
            Ok(None)
        }
    }

    fn latest_snapshot(&self) -> Option<&UiSnapshot> {
        Some(&self.snap)
    }

    fn send_command(&mut self, cmd: UiCommand) -> io::Result<UiReply> {
        Ok(self.apply_command(cmd))
    }

    fn submit_command(&mut self, cmd: UiCommand) -> io::Result<u32> {
        let req_id = self.next_req_id;
        self.next_req_id = self.next_req_id.wrapping_add(1).max(1);
        let reply = self.apply_command(cmd);
        self.queued_replies.push(UiReplyEnvelope { req_id, reply });
        Ok(req_id)
    }

    fn drain_replies(&mut self) -> Vec<UiReplyEnvelope> {
        std::mem::take(&mut self.queued_replies)
    }
}

/// Helper wrapping [`SimUiClient`] behind `UiIpcBackend` for `k2screen sim --mock-server`.
pub struct SimIpcBackend {
    pub sim: std::sync::Mutex<SimUiClient>,
}

impl SimIpcBackend {
    pub fn new() -> Self {
        Self {
            sim: std::sync::Mutex::new(SimUiClient::new()),
        }
    }
}

impl Default for SimIpcBackend {
    fn default() -> Self {
        Self::new()
    }
}

impl UiIpcBackend for SimIpcBackend {
    fn snapshot(&self, seq: u64) -> UiSnapshot {
        let mut g = self.sim.lock().unwrap();
        g.advance_time(0.25);
        let mut s = g.snap.clone();
        s.seq = seq;
        s
    }

    fn handle_command(&self, cmd: UiCommand) -> UiReply {
        self.sim.lock().unwrap().apply_command(cmd)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use k2raker::ui_ipc::UiIpcServer;
    use std::fs;
    use std::sync::Arc;

    #[test]
    fn uds_ui_client_connects_pushes_and_reconnects_after_server_restart() {
        let tmp = std::env::temp_dir().join(format!(
            "k2screen-cli-test-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        fs::create_dir_all(&tmp).unwrap();
        let sock = tmp.join("ui.sock");

        let backend = Arc::new(SimIpcBackend::new());
        let srv = UiIpcServer::start(sock.clone(), backend.clone()).unwrap();

        let (probe_snap, probe_files) = UdsUiClient::probe_socket(&sock).unwrap();
        assert_eq!(probe_snap.printer_model, "Creality K2 Plus (Simulated)");
        assert_eq!(probe_files.len(), 2);

        let mut cli = UdsUiClient::new(&sock, 10);
        let deadline = Instant::now() + Duration::from_secs(2);
        while cli.latest_snapshot().is_none() && Instant::now() < deadline {
            let _ = cli.poll_snapshot();
            std::thread::sleep(Duration::from_millis(10));
        }
        assert!(cli.is_connected());
        assert!(cli.latest_snapshot().is_some());

        // Set heater and confirm state mutated on server
        assert!(matches!(
            cli.send_command(UiCommand::SetHeater {
                heater: "extruder".to_string(),
                target_c: 225.0,
            })
            .unwrap(),
            UiReply::Ok { .. }
        ));
        match cli.send_command(UiCommand::GetSnapshot).unwrap() {
            UiReply::Snapshot(s) => assert!((s.extruder_target - 225.0).abs() < 0.01),
            other => panic!("unexpected reply: {other:?}"),
        }

        // Simulate server restart -> client detects disconnect & reconnects cleanly
        srv.stop();
        std::thread::sleep(Duration::from_millis(30));
        let _ = cli.poll_snapshot();
        assert!(!cli.is_connected());

        let srv2 = UiIpcServer::start(sock.clone(), backend).unwrap();
        cli.next_connect_at = Instant::now();
        let deadline2 = Instant::now() + Duration::from_secs(2);
        while cli.poll_snapshot().ok().flatten().is_none() && Instant::now() < deadline2 {
            std::thread::sleep(Duration::from_millis(15));
        }
        assert!(cli.is_connected());

        srv2.stop();
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn sim_ui_client_covers_heating_printing_and_estop() {
        let mut sim = SimUiClient::new();
        assert!(sim.is_connected());
        assert!(sim.poll_snapshot().unwrap().is_some());

        sim.send_command(UiCommand::SetHeater {
            heater: "extruder".into(),
            target_c: 220.0,
        })
        .unwrap();
        sim.send_command(UiCommand::SetHeater {
            heater: "heater_bed".into(),
            target_c: 60.0,
        })
        .unwrap();
        for _ in 0..50 {
            sim.advance_time(1.0);
        }
        assert!(sim.snap.extruder_temp >= 219.0);
        assert!(sim.snap.bed_temp >= 59.0);

        sim.send_command(UiCommand::PrintStart {
            filename: "3DBenchy_PLA_34m.gcode".into(),
        })
        .unwrap();
        assert_eq!(sim.snap.print_state, PrintState::Printing);
        sim.advance_time(1020.0);
        assert!(sim.snap.print_progress >= 0.45);
        sim.send_command(UiCommand::PrintPause).unwrap();
        assert_eq!(sim.snap.print_state, PrintState::Paused);
        sim.send_command(UiCommand::PrintResume).unwrap();
        assert_eq!(sim.snap.print_state, PrintState::Printing);
        sim.send_command(UiCommand::EmergencyStop).unwrap();
        assert_eq!(sim.snap.klippy_state, "shutdown");
        assert_eq!(sim.snap.print_state, PrintState::Error);

        // Exercise remaining SimUiClient commands & UdsUiClient offline backoff
        sim.send_command(UiCommand::FirmwareRestart).unwrap();
        assert_eq!(sim.snap.klippy_state, "ready");
        sim.send_command(UiCommand::SetHeater {
            heater: "chamber_heater".into(),
            target_c: 45.0,
        })
        .unwrap();
        sim.advance_time(5.0);
        sim.send_command(UiCommand::SetFan {
            fan: "fan".into(),
            speed: 0.9,
        })
        .unwrap();
        sim.send_command(UiCommand::SetFan {
            fan: "auxiliary_fan".into(),
            speed: 0.5,
        })
        .unwrap();
        sim.send_command(UiCommand::SetFan {
            fan: "exhaust_fan".into(),
            speed: 0.25,
        })
        .unwrap();
        sim.send_command(UiCommand::SetLed {
            name: "chamber_led".into(),
            value: 1.0,
        })
        .unwrap();
        sim.send_command(UiCommand::RunGcode {
            script: "G28".into(),
        })
        .unwrap();
        assert_eq!(sim.snap.homed_axes, "xyz");
        sim.send_command(UiCommand::RunGcode {
            script: "SET_GCODE_OFFSET Z_ADJUST=-0.05".into(),
        })
        .unwrap();
        assert!((sim.snap.z_offset + 0.05).abs() < 1e-4);
        sim.send_command(UiCommand::PrintEdited {
            filename: "CalibrationCube_PETG_18m.gcode".into(),
            disable_bed_mesh: true,
            disable_qgl: false,
            disable_z_tilt: false,
            disable_bed_leveling: false,
            disable_nozzle_clean: false,
            disable_purge_line: false,
            disable_timelapse: false,
        })
        .unwrap();
        sim.send_command(UiCommand::PrintCancel).unwrap();
        assert_eq!(sim.snap.print_state, PrintState::Cancelled);
        sim.send_command(UiCommand::ServiceAction {
            service: "webcamd".into(),
            action: "stop".into(),
        })
        .unwrap();
        assert!(
            !sim.snap
                .services
                .iter()
                .find(|s| s.name == "webcamd")
                .unwrap()
                .active
        );
        sim.send_command(UiCommand::HostPower {
            action: "reboot".into(),
        })
        .unwrap();
        assert!(matches!(
            sim.send_command(UiCommand::ListFiles {
                root: "gcodes".into()
            })
            .unwrap(),
            UiReply::Files(f) if f.len() == 2
        ));
        sim.send_command(UiCommand::DeleteFile {
            path: "gcodes/CalibrationCube_PETG_18m.gcode".into(),
        })
        .unwrap();
        assert_eq!(sim.files.len(), 1);
        sim.send_command(UiCommand::KlipperRestart).unwrap();

        let mut disconnected_cli = UdsUiClient::new("/nonexistent/ui_missing.sock", 4);
        assert!(disconnected_cli.raw_fd().is_none());
        assert!(disconnected_cli.poll_snapshot().is_err());
        assert_eq!(disconnected_cli.poll_snapshot().unwrap(), None);
        assert!(!disconnected_cli.is_connected());

        // Exercise non-blocking submit_command/drain_replies + extended SimUiClient G-codes
        assert!(sim.raw_fd().is_none());
        sim.submit_command(UiCommand::RunGcode {
            script: "G91\nG1 X12.5 Y-4.0 Z1.5\nG90\nM220 S125\nM221 S95\nSILENT_MODE ENABLE=1\nSILENT_MODE ENABLE=0\nNOZZLE_CLEAR\nBED_MESH_CALIBRATE\nSAVE_CONFIG".into(),
        }).unwrap();
        sim.submit_command(UiCommand::RunGcode {
            script: "CFS_LOAD_SLOT SLOT=B\nCFS_UNLOAD_ACTIVE\nM84".into(),
        }).unwrap();
        sim.snap.plr_available = true;
        sim.snap.plr_filename = "3DBenchy_PLA_34m.gcode".into();
        sim.snap.plr_layer = 75;
        sim.submit_command(UiCommand::RunGcode {
            script: "PLR_RESUME CONFIRM=1".into(),
        }).unwrap();
        assert_eq!(sim.snap.print_state, PrintState::Printing);
        assert_eq!(sim.snap.current_layer, 75);
        sim.snap.plr_available = true;
        sim.submit_command(UiCommand::RunGcode {
            script: "PLR_DISCARD".into(),
        }).unwrap();
        assert!(!sim.snap.plr_available);
        assert_eq!(sim.drain_replies().len(), 4);
        assert!((sim.snap.extrude_factor - 0.95).abs() < 0.01);
        assert!(sim.snap.homed_axes.is_empty());

        // Verify rear-spool and CFS filament macro errors + successes match K2 Plus config
        let mut rear = SimUiClient::new_rear_spool();
        assert!(!rear.snap.cfs_connected);
        assert_eq!(rear.snap.active_slot, "E");
        assert!(matches!(
            rear.send_command(UiCommand::RunGcode {
                script: "CFS_LOAD_SLOT SLOT=A".into(),
            })
            .unwrap(),
            UiReply::Err { .. }
        ));
        assert!(matches!(
            rear.send_command(UiCommand::RunGcode {
                script: "CFS_UNLOAD_ACTIVE".into(),
            })
            .unwrap(),
            UiReply::Err { .. }
        ));
        assert!(matches!(
            rear.send_command(UiCommand::RunGcode {
                script: "LOAD_FILAMENT SLOT=E".into(),
            })
            .unwrap(),
            UiReply::Err { ref message, .. } if message.contains("rear spool holder")
        ));
        rear.snap.filament_detected = true;
        assert!(matches!(
            rear.send_command(UiCommand::RunGcode {
                script: "LOAD_FILAMENT SLOT=E".into(),
            })
            .unwrap(),
            UiReply::Ok { .. }
        ));
        assert_eq!(rear.snap.display_message, "Loading the external spool");
        assert!(matches!(
            rear.send_command(UiCommand::RunGcode {
                script: "UNLOAD_FILAMENT SLOT=E".into(),
            })
            .unwrap(),
            UiReply::Ok { .. }
        ));
        assert!(!rear.snap.filament_detected);

        let mut cfs = SimUiClient::new();
        assert!(matches!(
            cfs.send_command(UiCommand::RunGcode {
                script: "LOAD_FILAMENT".into(),
            })
            .unwrap(),
            UiReply::Err { ref message, .. } if message.contains("CFS panel")
        ));
        cfs.snap.active_slot.clear();
        cfs.snap.filament_detected = true;
        assert!(matches!(
            cfs.send_command(UiCommand::RunGcode {
                script: "UNLOAD_FILAMENT".into(),
            })
            .unwrap(),
            UiReply::Err { ref message, .. } if message.contains("UNLOAD_FILAMENT SLOT=E")
        ));
    }

    #[test]
    fn sim_ui_client_nozzle_hostname_power_save_and_maintenance_commands() {
        let mut sim = SimUiClient::new();
        assert!((sim.snap.nozzle_diameter - 0.4).abs() < 0.01);

        // Valid nozzle change
        assert!(matches!(
            sim.send_command(UiCommand::SetNozzleDiameter { diameter_mm: 0.6 }).unwrap(),
            UiReply::Ok { .. }
        ));
        assert!((sim.snap.nozzle_diameter - 0.6).abs() < 0.01);

        // Out-of-range nozzle rejected
        assert!(matches!(
            sim.send_command(UiCommand::SetNozzleDiameter { diameter_mm: 2.5 }).unwrap(),
            UiReply::Err { .. }
        ));

        // Valid & invalid hostname
        assert!(matches!(
            sim.send_command(UiCommand::SetHostname {
                hostname: "Studio-K2".into()
            })
            .unwrap(),
            UiReply::Ok { .. }
        ));
        assert_eq!(sim.snap.hostname, "studio-k2");
        assert!(matches!(
            sim.send_command(UiCommand::SetHostname {
                hostname: "-bad_host!".into()
            })
            .unwrap(),
            UiReply::Err { .. }
        ));

        // Power Save cools heaters, disables steppers, turns off chamber LED
        sim.snap.extruder_target = 210.0;
        sim.snap.bed_target = 60.0;
        sim.snap.homed_axes = "xyz".into();
        sim.snap.chamber_led = 1.0;
        assert!(matches!(
            sim.send_command(UiCommand::RunGcode {
                script: "POWER_SAVE".into()
            })
            .unwrap(),
            UiReply::Ok { .. }
        ));
        assert_eq!(sim.snap.extruder_target, 0.0);
        assert_eq!(sim.snap.bed_target, 0.0);
        assert!(sim.snap.homed_axes.is_empty());
        assert_eq!(sim.snap.chamber_led, 0.0);

        // Input Shaper & mark_snapshot_dirty
        assert!(matches!(
            sim.send_command(UiCommand::RunGcode {
                script: "INPUTSHAPER".into()
            })
            .unwrap(),
            UiReply::Ok { .. }
        ));
        let _ = sim.poll_snapshot().unwrap();
        assert!(sim.poll_snapshot().unwrap().is_none());
        sim.mark_snapshot_dirty();
        assert!(sim.poll_snapshot().unwrap().is_some());

        // Nozzle change blocked during active print
        sim.send_command(UiCommand::PrintStart {
            filename: "3DBenchy_PLA_34m.gcode".into(),
        })
        .unwrap();
        assert!(matches!(
            sim.send_command(UiCommand::SetNozzleDiameter { diameter_mm: 0.8 }).unwrap(),
            UiReply::Err { .. }
        ));
    }
}

fn parse_gcode_kv(upper_line: &str, key: &str) -> Option<String> {
    let prefix = format!("{key}=");
    upper_line
        .split_whitespace()
        .find_map(|tok| tok.strip_prefix(&prefix))
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(ToString::to_string)
}
