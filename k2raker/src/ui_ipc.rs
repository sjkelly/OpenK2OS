//! Zero-JSON binary local UNIX domain socket IPC (`/run/k2raker-ui.sock`)
//! between `k2raker` (in `k2host` on `CPU0`) and pure-Rust `k2screen`.
//!
//! Eliminates loopback TCP, HTTP framing, and WebSocket JSON-RPC churn while
//! staying strictly on `CPU0` with zero allocations or locks touching `CPU1`.

use std::collections::BTreeMap;
use std::fs::{self, File};
use std::io::{self, BufRead, BufReader, ErrorKind, Read, Write};
use std::os::fd::AsRawFd;
use std::os::unix::fs::PermissionsExt;
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, Weak};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use serde_json::{json, Map, Value};

use crate::klippy::{KlippyState, SubscriptionMap};
use crate::rpc::AppRouter;
use crate::{unix_now_f64, RpcError, StopPipe};

pub const DEFAULT_UI_IPC_SOCKET: &str = "/run/k2raker-ui.sock";
pub const MAX_UI_CLIENTS: usize = 8;

/// Zero-dependency little-endian binary wire codec (`K2UI` v1 frames).
pub mod wire {
    use super::*;

    pub const FRAME_MAGIC: [u8; 4] = *b"K2UI";
    pub const PROTOCOL_VERSION: u16 = 1;
    pub const FRAME_HEADER_LEN: usize = 12;
    pub const MAX_FRAME_LEN: usize = 4 * 1024 * 1024;
    pub const MAX_VEC_ITEMS: usize = 65_536;

    pub const MSG_SERVER_HELLO: u8 = 1;
    pub const MSG_SNAPSHOT: u8 = 2;
    pub const MSG_COMMAND: u8 = 3;
    pub const MSG_COMMAND_REPLY: u8 = 4;
    pub const MSG_PING: u8 = 5;
    pub const MSG_PONG: u8 = 6;

    /// Sequential little-endian byte writer.
    #[derive(Debug, Default)]
    pub struct BinWriter {
        buf: Vec<u8>,
    }

    impl BinWriter {
        pub fn with_capacity(cap: usize) -> Self {
            Self {
                buf: Vec::with_capacity(cap),
            }
        }

        pub fn into_vec(self) -> Vec<u8> {
            self.buf
        }

        pub fn as_slice(&self) -> &[u8] {
            &self.buf
        }

        pub fn write_u8(&mut self, v: u8) {
            self.buf.push(v);
        }

        pub fn write_bool(&mut self, v: bool) {
            self.buf.push(u8::from(v));
        }

        pub fn write_u16(&mut self, v: u16) {
            self.buf.extend_from_slice(&v.to_le_bytes());
        }

        pub fn write_u32(&mut self, v: u32) {
            self.buf.extend_from_slice(&v.to_le_bytes());
        }

        pub fn write_u64(&mut self, v: u64) {
            self.buf.extend_from_slice(&v.to_le_bytes());
        }

        pub fn write_i16(&mut self, v: i16) {
            self.buf.extend_from_slice(&v.to_le_bytes());
        }

        pub fn write_i32(&mut self, v: i32) {
            self.buf.extend_from_slice(&v.to_le_bytes());
        }

        pub fn write_f32(&mut self, v: f32) {
            self.buf.extend_from_slice(&v.to_le_bytes());
        }

        pub fn write_f64(&mut self, v: f64) {
            self.buf.extend_from_slice(&v.to_le_bytes());
        }

        pub fn write_f32x4(&mut self, vals: [f32; 4]) {
            for v in vals {
                self.write_f32(v);
            }
        }

        pub fn write_str(&mut self, s: &str) {
            let bytes = s.as_bytes();
            let len = bytes.len().min(MAX_FRAME_LEN);
            self.write_u32(len as u32);
            self.buf.extend_from_slice(&bytes[..len]);
        }

        pub fn write_vec<T>(&mut self, items: &[T], mut f: impl FnMut(&mut Self, &T)) {
            let count = items.len().min(MAX_VEC_ITEMS);
            self.write_u32(count as u32);
            for item in &items[..count] {
                f(self, item);
            }
        }
    }

    /// Bounds-checked little-endian byte reader.
    pub struct BinReader<'a> {
        data: &'a [u8],
        pos: usize,
    }

    impl<'a> BinReader<'a> {
        pub fn new(data: &'a [u8]) -> Self {
            Self { data, pos: 0 }
        }

        pub fn remaining(&self) -> usize {
            self.data.len().saturating_sub(self.pos)
        }

        fn take(&mut self, n: usize) -> io::Result<&'a [u8]> {
            let end = self
                .pos
                .checked_add(n)
                .ok_or_else(|| io::Error::new(ErrorKind::InvalidData, "offset overflow"))?;
            if end > self.data.len() {
                return Err(io::Error::new(
                    ErrorKind::InvalidData,
                    format!("truncated frame: need {n} bytes, have {}", self.remaining()),
                ));
            }
            let slice = &self.data[self.pos..end];
            self.pos = end;
            Ok(slice)
        }

        pub fn read_u8(&mut self) -> io::Result<u8> {
            Ok(self.take(1)?[0])
        }

        pub fn read_bool(&mut self) -> io::Result<bool> {
            match self.read_u8()? {
                0 => Ok(false),
                1 => Ok(true),
                other => Err(io::Error::new(
                    ErrorKind::InvalidData,
                    format!("invalid bool tag {other}"),
                )),
            }
        }

        pub fn read_u16(&mut self) -> io::Result<u16> {
            let b = self.take(2)?;
            Ok(u16::from_le_bytes([b[0], b[1]]))
        }

        pub fn read_u32(&mut self) -> io::Result<u32> {
            let b = self.take(4)?;
            Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
        }

        pub fn read_u64(&mut self) -> io::Result<u64> {
            let b = self.take(8)?;
            Ok(u64::from_le_bytes([
                b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
            ]))
        }

        pub fn read_i16(&mut self) -> io::Result<i16> {
            let b = self.take(2)?;
            Ok(i16::from_le_bytes([b[0], b[1]]))
        }

        pub fn read_i32(&mut self) -> io::Result<i32> {
            let b = self.take(4)?;
            Ok(i32::from_le_bytes([b[0], b[1], b[2], b[3]]))
        }

        pub fn read_f32(&mut self) -> io::Result<f32> {
            let b = self.take(4)?;
            Ok(f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
        }

        pub fn read_f64(&mut self) -> io::Result<f64> {
            let b = self.take(8)?;
            Ok(f64::from_le_bytes([
                b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
            ]))
        }

        pub fn read_f32x4(&mut self) -> io::Result<[f32; 4]> {
            Ok([
                self.read_f32()?,
                self.read_f32()?,
                self.read_f32()?,
                self.read_f32()?,
            ])
        }

        pub fn read_str(&mut self) -> io::Result<String> {
            let len = self.read_u32()? as usize;
            if len > MAX_FRAME_LEN || len > self.remaining() {
                return Err(io::Error::new(
                    ErrorKind::InvalidData,
                    format!("invalid string length {len}"),
                ));
            }
            let bytes = self.take(len)?;
            std::str::from_utf8(bytes)
                .map(ToString::to_string)
                .map_err(|_| io::Error::new(ErrorKind::InvalidData, "invalid UTF-8 string"))
        }

        pub fn read_vec<T>(
            &mut self,
            mut f: impl FnMut(&mut Self) -> io::Result<T>,
        ) -> io::Result<Vec<T>> {
            let count = self.read_u32()? as usize;
            if count > MAX_VEC_ITEMS || count > self.remaining() {
                return Err(io::Error::new(
                    ErrorKind::InvalidData,
                    format!("invalid vec count {count}"),
                ));
            }
            let mut out = Vec::with_capacity(count.min(256));
            for _ in 0..count {
                out.push(f(self)?);
            }
            Ok(out)
        }
    }

    pub fn encode_frame_header(
        msg_type: u8,
        flags: u8,
        payload_len: usize,
    ) -> io::Result<[u8; FRAME_HEADER_LEN]> {
        if payload_len > MAX_FRAME_LEN {
            return Err(io::Error::new(
                ErrorKind::InvalidInput,
                format!("frame payload {payload_len} exceeds {MAX_FRAME_LEN}"),
            ));
        }
        let mut hdr = [0u8; FRAME_HEADER_LEN];
        hdr[0..4].copy_from_slice(&FRAME_MAGIC);
        hdr[4..6].copy_from_slice(&PROTOCOL_VERSION.to_le_bytes());
        hdr[6] = msg_type;
        hdr[7] = flags;
        hdr[8..12].copy_from_slice(&(payload_len as u32).to_le_bytes());
        Ok(hdr)
    }

    pub fn decode_frame_header(hdr: &[u8; FRAME_HEADER_LEN]) -> io::Result<(u8, u8, usize)> {
        if hdr[0..4] != FRAME_MAGIC {
            return Err(io::Error::new(
                ErrorKind::InvalidData,
                "invalid K2UI frame magic",
            ));
        }
        let version = u16::from_le_bytes([hdr[4], hdr[5]]);
        if version != PROTOCOL_VERSION {
            return Err(io::Error::new(
                ErrorKind::InvalidData,
                format!("unsupported K2UI version {version}"),
            ));
        }
        let msg_type = hdr[6];
        let flags = hdr[7];
        let len = u32::from_le_bytes([hdr[8], hdr[9], hdr[10], hdr[11]]) as usize;
        if len > MAX_FRAME_LEN {
            return Err(io::Error::new(
                ErrorKind::InvalidData,
                format!("K2UI frame length {len} exceeds {MAX_FRAME_LEN}"),
            ));
        }
        Ok((msg_type, flags, len))
    }

    pub fn write_frame(w: &mut impl Write, msg_type: u8, payload: &[u8]) -> io::Result<()> {
        let hdr = encode_frame_header(msg_type, 0, payload.len())?;
        w.write_all(&hdr)?;
        if !payload.is_empty() {
            w.write_all(payload)?;
        }
        w.flush()
    }

    pub fn read_frame(r: &mut impl Read) -> io::Result<(u8, Vec<u8>)> {
        let mut hdr = [0u8; FRAME_HEADER_LEN];
        r.read_exact(&mut hdr)?;
        let (msg_type, _flags, len) = decode_frame_header(&hdr)?;
        let mut payload = vec![0u8; len];
        if len > 0 {
            r.read_exact(&mut payload)?;
        }
        Ok((msg_type, payload))
    }

    /// Incremental byte buffer for extracting complete frames from non-blocking UDS reads.
    #[derive(Debug, Default)]
    pub struct FrameAccumulator {
        buf: Vec<u8>,
        read_off: usize,
    }

    impl FrameAccumulator {
        pub fn new() -> Self {
            Self {
                buf: Vec::with_capacity(4096),
                read_off: 0,
            }
        }

        pub fn push(&mut self, bytes: &[u8]) {
            if self.read_off > 0 && self.read_off >= self.buf.len() {
                self.buf.clear();
                self.read_off = 0;
            }
            self.buf.extend_from_slice(bytes);
        }

        pub fn next_frame(&mut self) -> io::Result<Option<(u8, Vec<u8>)>> {
            let avail = &self.buf[self.read_off..];
            if avail.len() < FRAME_HEADER_LEN {
                return Ok(None);
            }
            let hdr: [u8; FRAME_HEADER_LEN] = avail[..FRAME_HEADER_LEN].try_into().unwrap();
            let (msg_type, _flags, len) = decode_frame_header(&hdr)?;
            let total = FRAME_HEADER_LEN + len;
            if avail.len() < total {
                return Ok(None);
            }
            let payload = avail[FRAME_HEADER_LEN..total].to_vec();
            self.read_off += total;
            if self.read_off == self.buf.len() {
                self.buf.clear();
                self.read_off = 0;
            } else if self.read_off > 16 * 1024 {
                self.buf.drain(..self.read_off);
                self.read_off = 0;
            }
            Ok(Some((msg_type, payload)))
        }
    }
}

use wire::{BinReader, BinWriter};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PrintState {
    #[default]
    Standby = 0,
    Printing = 1,
    Paused = 2,
    Complete = 3,
    Cancelled = 4,
    Error = 5,
}

impl PrintState {
    pub fn as_str(self) -> &'static str {
        match self {
            PrintState::Standby => "standby",
            PrintState::Printing => "printing",
            PrintState::Paused => "paused",
            PrintState::Complete => "complete",
            PrintState::Cancelled => "cancelled",
            PrintState::Error => "error",
        }
    }

    pub fn from_klippy_str(s: &str) -> Self {
        match s.trim().to_ascii_lowercase().as_str() {
            "printing" => PrintState::Printing,
            "paused" => PrintState::Paused,
            "complete" => PrintState::Complete,
            "cancelled" => PrintState::Cancelled,
            "error" => PrintState::Error,
            _ => PrintState::Standby,
        }
    }

    fn from_tag(tag: u8) -> io::Result<Self> {
        match tag {
            0 => Ok(PrintState::Standby),
            1 => Ok(PrintState::Printing),
            2 => Ok(PrintState::Paused),
            3 => Ok(PrintState::Complete),
            4 => Ok(PrintState::Cancelled),
            5 => Ok(PrintState::Error),
            other => Err(io::Error::new(
                ErrorKind::InvalidData,
                format!("invalid PrintState tag {other}"),
            )),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct CfsSlotInfo {
    pub name: String,
    pub material: String,
    pub color_rgb: u32,
    pub loaded: bool,
    pub remaining_pct: u8,
    pub temp_c: f32,
    pub humidity_pct: u8,
}

impl CfsSlotInfo {
    fn encode(&self, w: &mut BinWriter) {
        w.write_str(&self.name);
        w.write_str(&self.material);
        w.write_u32(self.color_rgb);
        w.write_bool(self.loaded);
        w.write_u8(self.remaining_pct);
        w.write_f32(self.temp_c);
        w.write_u8(self.humidity_pct);
    }

    fn decode(r: &mut BinReader<'_>) -> io::Result<Self> {
        Ok(Self {
            name: r.read_str()?,
            material: r.read_str()?,
            color_rgb: r.read_u32()?,
            loaded: r.read_bool()?,
            remaining_pct: r.read_u8()?,
            temp_c: r.read_f32()?,
            humidity_pct: r.read_u8()?,
        })
    }
}

#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct MotorHealthInfo {
    pub axis: String,
    pub temp_c: f32,
    pub iq_ma: i16,
    pub id_ma: i16,
    pub fault_code: u16,
    pub online: bool,
}

impl MotorHealthInfo {
    fn encode(&self, w: &mut BinWriter) {
        w.write_str(&self.axis);
        w.write_f32(self.temp_c);
        w.write_i16(self.iq_ma);
        w.write_i16(self.id_ma);
        w.write_u16(self.fault_code);
        w.write_bool(self.online);
    }

    fn decode(r: &mut BinReader<'_>) -> io::Result<Self> {
        Ok(Self {
            axis: r.read_str()?,
            temp_c: r.read_f32()?,
            iq_ma: r.read_i16()?,
            id_ma: r.read_i16()?,
            fault_code: r.read_u16()?,
            online: r.read_bool()?,
        })
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct ServiceStatusInfo {
    pub name: String,
    pub active: bool,
}

impl ServiceStatusInfo {
    fn encode(&self, w: &mut BinWriter) {
        w.write_str(&self.name);
        w.write_bool(self.active);
    }

    fn decode(r: &mut BinReader<'_>) -> io::Result<Self> {
        Ok(Self {
            name: r.read_str()?,
            active: r.read_bool()?,
        })
    }
}

/// Complete typed UI snapshot streamed over `/run/k2raker-ui.sock`.
///
/// Fans, chamber LED, and `print_progress` use normalized `0.0..=1.0`;
/// `speed_factor` and `extrude_factor` use Klipper scaling (`1.0` = 100%).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct UiSnapshot {
    pub seq: u64,
    pub timestamp_s: f64,
    pub klippy_state: String,
    pub klippy_state_message: String,
    pub hostname: String,
    pub printer_model: String,
    pub ip_addresses: Vec<String>,
    pub extruder_temp: f32,
    pub extruder_target: f32,
    pub extruder_power: f32,
    pub bed_temp: f32,
    pub bed_target: f32,
    pub bed_power: f32,
    pub has_chamber_heater: bool,
    pub chamber_temp: f32,
    pub chamber_target: f32,
    pub chamber_power: f32,
    pub part_fan: f32,
    pub aux_fan: f32,
    pub exhaust_fan: f32,
    pub chamber_led: f32,
    pub homed_axes: String,
    pub position: [f32; 4],
    pub gcode_position: [f32; 4],
    pub z_offset: f32,
    pub speed_factor: f32,
    pub extrude_factor: f32,
    pub print_state: PrintState,
    pub print_filename: String,
    pub print_message: String,
    pub display_message: String,
    pub print_progress: f32,
    pub print_duration_s: f32,
    pub total_duration_s: f32,
    pub filament_used_mm: f32,
    pub current_layer: u32,
    pub total_layers: u32,
    pub filament_detected: bool,
    pub cfs_connected: bool,
    pub active_slot: String,
    pub cfs_slots: Vec<CfsSlotInfo>,
    pub motors: Vec<MotorHealthInfo>,
    pub plr_available: bool,
    pub plr_filename: String,
    pub plr_layer: u32,
    pub cpu_temp_c: f32,
    pub mem_used_kb: u32,
    pub mem_total_kb: u32,
    pub services: Vec<ServiceStatusInfo>,
    #[serde(default = "default_nozzle_diameter")]
    pub nozzle_diameter: f32,
}

fn default_nozzle_diameter() -> f32 {
    0.4
}

impl Default for UiSnapshot {
    fn default() -> Self {
        Self {
            seq: 0,
            timestamp_s: 0.0,
            klippy_state: "startup".to_string(),
            klippy_state_message: String::new(),
            hostname: String::new(),
            printer_model: String::new(),
            ip_addresses: Vec::new(),
            extruder_temp: 0.0,
            extruder_target: 0.0,
            extruder_power: 0.0,
            bed_temp: 0.0,
            bed_target: 0.0,
            bed_power: 0.0,
            has_chamber_heater: false,
            chamber_temp: 0.0,
            chamber_target: 0.0,
            chamber_power: 0.0,
            part_fan: 0.0,
            aux_fan: 0.0,
            exhaust_fan: 0.0,
            chamber_led: 0.0,
            homed_axes: String::new(),
            position: [0.0; 4],
            gcode_position: [0.0; 4],
            z_offset: 0.0,
            speed_factor: 1.0,
            extrude_factor: 1.0,
            print_state: PrintState::Standby,
            print_filename: String::new(),
            print_message: String::new(),
            display_message: String::new(),
            print_progress: 0.0,
            print_duration_s: 0.0,
            total_duration_s: 0.0,
            filament_used_mm: 0.0,
            current_layer: 0,
            total_layers: 0,
            filament_detected: false,
            cfs_connected: false,
            active_slot: String::new(),
            cfs_slots: Vec::new(),
            motors: Vec::new(),
            plr_available: false,
            plr_filename: String::new(),
            plr_layer: 0,
            cpu_temp_c: 0.0,
            mem_used_kb: 0,
            mem_total_kb: 0,
            services: Vec::new(),
            nozzle_diameter: 0.4,
        }
    }
}

impl UiSnapshot {
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut w = BinWriter::with_capacity(512);
        self.encode(&mut w);
        w.into_vec()
    }

    pub fn from_bytes(bytes: &[u8]) -> io::Result<Self> {
        let mut r = BinReader::new(bytes);
        Self::decode(&mut r)
    }

    fn encode(&self, w: &mut BinWriter) {
        w.write_u64(self.seq);
        w.write_f64(self.timestamp_s);
        w.write_str(&self.klippy_state);
        w.write_str(&self.klippy_state_message);
        w.write_str(&self.hostname);
        w.write_str(&self.printer_model);
        w.write_vec(&self.ip_addresses, |w, ip| w.write_str(ip));
        w.write_f32(self.extruder_temp);
        w.write_f32(self.extruder_target);
        w.write_f32(self.extruder_power);
        w.write_f32(self.bed_temp);
        w.write_f32(self.bed_target);
        w.write_f32(self.bed_power);
        w.write_bool(self.has_chamber_heater);
        w.write_f32(self.chamber_temp);
        w.write_f32(self.chamber_target);
        w.write_f32(self.chamber_power);
        w.write_f32(self.part_fan);
        w.write_f32(self.aux_fan);
        w.write_f32(self.exhaust_fan);
        w.write_f32(self.chamber_led);
        w.write_str(&self.homed_axes);
        w.write_f32x4(self.position);
        w.write_f32x4(self.gcode_position);
        w.write_f32(self.z_offset);
        w.write_f32(self.speed_factor);
        w.write_f32(self.extrude_factor);
        w.write_u8(self.print_state as u8);
        w.write_str(&self.print_filename);
        w.write_str(&self.print_message);
        w.write_str(&self.display_message);
        w.write_f32(self.print_progress);
        w.write_f32(self.print_duration_s);
        w.write_f32(self.total_duration_s);
        w.write_f32(self.filament_used_mm);
        w.write_u32(self.current_layer);
        w.write_u32(self.total_layers);
        w.write_bool(self.filament_detected);
        w.write_bool(self.cfs_connected);
        w.write_str(&self.active_slot);
        w.write_vec(&self.cfs_slots, |w, s| s.encode(w));
        w.write_vec(&self.motors, |w, m| m.encode(w));
        w.write_bool(self.plr_available);
        w.write_str(&self.plr_filename);
        w.write_u32(self.plr_layer);
        w.write_f32(self.cpu_temp_c);
        w.write_u32(self.mem_used_kb);
        w.write_u32(self.mem_total_kb);
        w.write_vec(&self.services, |w, svc| svc.encode(w));
        w.write_f32(self.nozzle_diameter);
    }

    fn decode(r: &mut BinReader<'_>) -> io::Result<Self> {
        Ok(Self {
            seq: r.read_u64()?,
            timestamp_s: r.read_f64()?,
            klippy_state: r.read_str()?,
            klippy_state_message: r.read_str()?,
            hostname: r.read_str()?,
            printer_model: r.read_str()?,
            ip_addresses: r.read_vec(|r| r.read_str())?,
            extruder_temp: r.read_f32()?,
            extruder_target: r.read_f32()?,
            extruder_power: r.read_f32()?,
            bed_temp: r.read_f32()?,
            bed_target: r.read_f32()?,
            bed_power: r.read_f32()?,
            has_chamber_heater: r.read_bool()?,
            chamber_temp: r.read_f32()?,
            chamber_target: r.read_f32()?,
            chamber_power: r.read_f32()?,
            part_fan: r.read_f32()?,
            aux_fan: r.read_f32()?,
            exhaust_fan: r.read_f32()?,
            chamber_led: r.read_f32()?,
            homed_axes: r.read_str()?,
            position: r.read_f32x4()?,
            gcode_position: r.read_f32x4()?,
            z_offset: r.read_f32()?,
            speed_factor: r.read_f32()?,
            extrude_factor: r.read_f32()?,
            print_state: PrintState::from_tag(r.read_u8()?)?,
            print_filename: r.read_str()?,
            print_message: r.read_str()?,
            display_message: r.read_str()?,
            print_progress: r.read_f32()?,
            print_duration_s: r.read_f32()?,
            total_duration_s: r.read_f32()?,
            filament_used_mm: r.read_f32()?,
            current_layer: r.read_u32()?,
            total_layers: r.read_u32()?,
            filament_detected: r.read_bool()?,
            cfs_connected: r.read_bool()?,
            active_slot: r.read_str()?,
            cfs_slots: r.read_vec(CfsSlotInfo::decode)?,
            motors: r.read_vec(MotorHealthInfo::decode)?,
            plr_available: r.read_bool()?,
            plr_filename: r.read_str()?,
            plr_layer: r.read_u32()?,
            cpu_temp_c: r.read_f32()?,
            mem_used_kb: r.read_u32()?,
            mem_total_kb: r.read_u32()?,
            services: r.read_vec(ServiceStatusInfo::decode)?,
            nozzle_diameter: if r.remaining() >= 4 {
                r.read_f32()?
            } else {
                0.4
            },
        })
    }
}

#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct UiFileEntry {
    pub path: String,
    pub size_bytes: u64,
    pub modified_ts: f64,
    pub estimated_time_s: u32,
    pub filament_total_mm: f32,
    pub layer_count: u32,
    pub first_layer_bed_temp: f32,
    pub first_layer_extruder_temp: f32,
    pub thumb_rel_path: String,
    #[serde(default)]
    pub filament_type: String,
    #[serde(default)]
    pub nozzle_diameter: f32,
}

/// Split slicer `filament_type` metadata (e.g. `"PLA"`, `"PLA;PETG"`, `"\"PETG\""`) into
/// per-tool trimmed strings.
pub fn parse_slicer_material_list(raw: &str) -> Vec<String> {
    raw.split([';', ','])
        .map(|s| s.trim().trim_matches(|c| c == '"' || c == '\'').trim())
        .filter(|s| !s.is_empty())
        .map(ToString::to_string)
        .collect()
}

/// Normalize a filament material or profile name (`"Creality Generic PETG"`, `"PLA-CF"`,
/// `"Hyper PLA"`, `"PA6-CF"`, `"TPU 95A"`) into its canonical polymer family so cross-polymer
/// mismatches (`PLA` vs `PETG`, `PETG` vs `ABS`) are caught without false alarms between
/// variants of the same polymer family.
pub fn canonical_material_family(raw: &str) -> String {
    let trimmed = raw
        .trim()
        .trim_matches(|c| c == '"' || c == '\'' || c == ';')
        .trim();
    if trimmed.is_empty() {
        return String::new();
    }
    let up = trimmed.to_ascii_uppercase();
    let tokens: Vec<&str> = up
        .split(|c: char| !c.is_ascii_alphanumeric())
        .filter(|t| !t.is_empty())
        .collect();
    for &t in &tokens {
        match t {
            "PCTG" => return "PCTG".to_string(),
            "PETG" | "PETGCF" | "PETGGF" | "PETGHF" => return "PETG".to_string(),
            "PLA" | "PLACF" | "PLAGF" | "PLASILK" | "PLALW" => return "PLA".to_string(),
            "ASA" | "ASACF" | "ASAGF" => return "ASA".to_string(),
            "ABS" | "ABSGF" | "ABSFR" => return "ABS".to_string(),
            "TPU" | "TPE" => return "TPU".to_string(),
            "NYLON" | "PA" | "PA6" | "PA12" | "PA612" | "PAHT" | "PACF" | "PAGF" => {
                return "PA".to_string()
            }
            "PC" | "PCCF" => return "PC".to_string(),
            "PET" | "PETCF" | "PETGF" => return "PET".to_string(),
            "PVA" | "BVOH" | "HIPS" | "PP" | "POM" | "PPS" | "PEEK" => return t.to_string(),
            _ => {}
        }
    }
    up.split(|c: char| c == '-' || c == '_' || c == ' ')
        .next()
        .unwrap_or(&up)
        .to_string()
}

/// Return `true` when `file_material` and `slot_material` belong to the same polymer family
/// (or either side is empty/unknown).
pub fn materials_compatible(file_material: &str, slot_material: &str) -> bool {
    let f = canonical_material_family(file_material);
    let s = canonical_material_family(slot_material);
    f.is_empty() || s.is_empty() || f == s
}

impl UiFileEntry {
    fn encode(&self, w: &mut BinWriter) {
        w.write_str(&self.path);
        w.write_u64(self.size_bytes);
        w.write_f64(self.modified_ts);
        w.write_u32(self.estimated_time_s);
        w.write_f32(self.filament_total_mm);
        w.write_u32(self.layer_count);
        w.write_f32(self.first_layer_bed_temp);
        w.write_f32(self.first_layer_extruder_temp);
        w.write_str(&self.thumb_rel_path);
        w.write_str(&self.filament_type);
        w.write_f32(self.nozzle_diameter);
    }

    fn decode(r: &mut BinReader<'_>) -> io::Result<Self> {
        Ok(Self {
            path: r.read_str()?,
            size_bytes: r.read_u64()?,
            modified_ts: r.read_f64()?,
            estimated_time_s: r.read_u32()?,
            filament_total_mm: r.read_f32()?,
            layer_count: r.read_u32()?,
            first_layer_bed_temp: r.read_f32()?,
            first_layer_extruder_temp: r.read_f32()?,
            thumb_rel_path: r.read_str()?,
            filament_type: r.read_str()?,
            nozzle_diameter: r.read_f32()?,
        })
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum UiCommand {
    Subscribe {
        active_hz: u8,
    },
    GetSnapshot,
    EmergencyStop,
    RunGcode {
        script: String,
    },
    SetHeater {
        heater: String,
        target_c: f32,
    },
    SetFan {
        fan: String,
        speed: f32,
    },
    SetLed {
        name: String,
        value: f32,
    },
    PrintStart {
        filename: String,
    },
    PrintEdited {
        filename: String,
        disable_bed_mesh: bool,
        disable_qgl: bool,
        disable_z_tilt: bool,
        disable_bed_leveling: bool,
        disable_nozzle_clean: bool,
        disable_purge_line: bool,
        disable_timelapse: bool,
    },
    PrintPause,
    PrintResume,
    PrintCancel,
    ListFiles {
        root: String,
    },
    DeleteFile {
        path: String,
    },
    ServiceAction {
        service: String,
        action: String,
    },
    HostPower {
        action: String,
    },
    FirmwareRestart,
    KlipperRestart,
    SetNozzleDiameter {
        diameter_mm: f32,
    },
    SetHostname {
        hostname: String,
    },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct UiCommandEnvelope {
    pub req_id: u32,
    pub cmd: UiCommand,
}

impl UiCommandEnvelope {
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut w = BinWriter::with_capacity(128);
        w.write_u32(self.req_id);
        match &self.cmd {
            UiCommand::Subscribe { active_hz } => {
                w.write_u8(1);
                w.write_u8(*active_hz);
            }
            UiCommand::GetSnapshot => w.write_u8(2),
            UiCommand::EmergencyStop => w.write_u8(3),
            UiCommand::RunGcode { script } => {
                w.write_u8(4);
                w.write_str(script);
            }
            UiCommand::SetHeater { heater, target_c } => {
                w.write_u8(5);
                w.write_str(heater);
                w.write_f32(*target_c);
            }
            UiCommand::SetFan { fan, speed } => {
                w.write_u8(6);
                w.write_str(fan);
                w.write_f32(*speed);
            }
            UiCommand::SetLed { name, value } => {
                w.write_u8(7);
                w.write_str(name);
                w.write_f32(*value);
            }
            UiCommand::PrintStart { filename } => {
                w.write_u8(8);
                w.write_str(filename);
            }
            UiCommand::PrintEdited {
                filename,
                disable_bed_mesh,
                disable_qgl,
                disable_z_tilt,
                disable_bed_leveling,
                disable_nozzle_clean,
                disable_purge_line,
                disable_timelapse,
            } => {
                w.write_u8(9);
                w.write_str(filename);
                w.write_bool(*disable_bed_mesh);
                w.write_bool(*disable_qgl);
                w.write_bool(*disable_z_tilt);
                w.write_bool(*disable_bed_leveling);
                w.write_bool(*disable_nozzle_clean);
                w.write_bool(*disable_purge_line);
                w.write_bool(*disable_timelapse);
            }
            UiCommand::PrintPause => w.write_u8(10),
            UiCommand::PrintResume => w.write_u8(11),
            UiCommand::PrintCancel => w.write_u8(12),
            UiCommand::ListFiles { root } => {
                w.write_u8(13);
                w.write_str(root);
            }
            UiCommand::DeleteFile { path } => {
                w.write_u8(14);
                w.write_str(path);
            }
            UiCommand::ServiceAction { service, action } => {
                w.write_u8(15);
                w.write_str(service);
                w.write_str(action);
            }
            UiCommand::HostPower { action } => {
                w.write_u8(16);
                w.write_str(action);
            }
            UiCommand::FirmwareRestart => w.write_u8(17),
            UiCommand::KlipperRestart => w.write_u8(18),
            UiCommand::SetNozzleDiameter { diameter_mm } => {
                w.write_u8(19);
                w.write_f32(*diameter_mm);
            }
            UiCommand::SetHostname { hostname } => {
                w.write_u8(20);
                w.write_str(hostname);
            }
        }
        w.into_vec()
    }

    pub fn from_bytes(bytes: &[u8]) -> io::Result<Self> {
        let mut r = BinReader::new(bytes);
        let req_id = r.read_u32()?;
        let cmd = match r.read_u8()? {
            1 => UiCommand::Subscribe {
                active_hz: r.read_u8()?,
            },
            2 => UiCommand::GetSnapshot,
            3 => UiCommand::EmergencyStop,
            4 => UiCommand::RunGcode {
                script: r.read_str()?,
            },
            5 => UiCommand::SetHeater {
                heater: r.read_str()?,
                target_c: r.read_f32()?,
            },
            6 => UiCommand::SetFan {
                fan: r.read_str()?,
                speed: r.read_f32()?,
            },
            7 => UiCommand::SetLed {
                name: r.read_str()?,
                value: r.read_f32()?,
            },
            8 => UiCommand::PrintStart {
                filename: r.read_str()?,
            },
            9 => UiCommand::PrintEdited {
                filename: r.read_str()?,
                disable_bed_mesh: r.read_bool()?,
                disable_qgl: r.read_bool()?,
                disable_z_tilt: r.read_bool()?,
                disable_bed_leveling: r.read_bool()?,
                disable_nozzle_clean: r.read_bool()?,
                disable_purge_line: r.read_bool()?,
                disable_timelapse: r.read_bool()?,
            },
            10 => UiCommand::PrintPause,
            11 => UiCommand::PrintResume,
            12 => UiCommand::PrintCancel,
            13 => UiCommand::ListFiles {
                root: r.read_str()?,
            },
            14 => UiCommand::DeleteFile {
                path: r.read_str()?,
            },
            15 => UiCommand::ServiceAction {
                service: r.read_str()?,
                action: r.read_str()?,
            },
            16 => UiCommand::HostPower {
                action: r.read_str()?,
            },
            17 => UiCommand::FirmwareRestart,
            18 => UiCommand::KlipperRestart,
            19 => UiCommand::SetNozzleDiameter {
                diameter_mm: r.read_f32()?,
            },
            20 => UiCommand::SetHostname {
                hostname: r.read_str()?,
            },
            other => {
                return Err(io::Error::new(
                    ErrorKind::InvalidData,
                    format!("unknown UiCommand tag {other}"),
                ));
            }
        };
        Ok(Self { req_id, cmd })
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum UiReply {
    Ok { message: String },
    Err { code: i32, message: String },
    Snapshot(UiSnapshot),
    Files(Vec<UiFileEntry>),
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct UiReplyEnvelope {
    pub req_id: u32,
    pub reply: UiReply,
}

impl UiReplyEnvelope {
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut w = BinWriter::with_capacity(256);
        w.write_u32(self.req_id);
        match &self.reply {
            UiReply::Ok { message } => {
                w.write_u8(1);
                w.write_str(message);
            }
            UiReply::Err { code, message } => {
                w.write_u8(2);
                w.write_i32(*code);
                w.write_str(message);
            }
            UiReply::Snapshot(snap) => {
                w.write_u8(3);
                snap.encode(&mut w);
            }
            UiReply::Files(files) => {
                w.write_u8(4);
                w.write_vec(files, |w, f| f.encode(w));
            }
        }
        w.into_vec()
    }

    pub fn from_bytes(bytes: &[u8]) -> io::Result<Self> {
        let mut r = BinReader::new(bytes);
        let req_id = r.read_u32()?;
        let reply = match r.read_u8()? {
            1 => UiReply::Ok {
                message: r.read_str()?,
            },
            2 => UiReply::Err {
                code: r.read_i32()?,
                message: r.read_str()?,
            },
            3 => UiReply::Snapshot(UiSnapshot::decode(&mut r)?),
            4 => UiReply::Files(r.read_vec(UiFileEntry::decode)?),
            other => {
                return Err(io::Error::new(
                    ErrorKind::InvalidData,
                    format!("unknown UiReply tag {other}"),
                ));
            }
        };
        Ok(Self { req_id, reply })
    }
}

/// Abstract backend backing [`UiIpcServer`] (implemented by `AppRouterUiBackend` in `k2raker`
/// and by mock/simulator backends in tests and `k2screen sim --mock-server`).
pub trait UiIpcBackend: Send + Sync {
    fn snapshot(&self, seq: u64) -> UiSnapshot;
    fn handle_command(&self, cmd: UiCommand) -> UiReply;
}

/// Local binary UDS server (`/run/k2raker-ui.sock`) serving [`UiIpcBackend`].
pub struct UiIpcServer {
    socket_path: PathBuf,
    stopped: Arc<AtomicBool>,
    stop_pipe: Arc<StopPipe>,
    accept_thread: Mutex<Option<JoinHandle<()>>>,
}

impl UiIpcServer {
    pub fn start(socket_path: PathBuf, backend: Arc<dyn UiIpcBackend>) -> io::Result<Self> {
        if let Some(parent) = socket_path.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent)?;
            }
        }
        match fs::remove_file(&socket_path) {
            Ok(()) => {}
            Err(e) if e.kind() == ErrorKind::NotFound => {}
            Err(e) => return Err(e),
        }

        let listener = UnixListener::bind(&socket_path)?;
        let _ = fs::set_permissions(&socket_path, PermissionsExt::from_mode(0o660));
        listener.set_nonblocking(true)?;

        let stopped = Arc::new(AtomicBool::new(false));
        let stop_pipe = Arc::new(StopPipe::new()?);
        let active_clients = Arc::new(AtomicUsize::new(0));

        let srv_stopped = Arc::clone(&stopped);
        let srv_pipe = Arc::clone(&stop_pipe);
        let accept_thread = thread::Builder::new()
            .name("k2raker-ui-ipc".to_string())
            .stack_size(128 * 1024)
            .spawn(move || {
                accept_loop(listener, backend, srv_stopped, srv_pipe, active_clients);
            })?;

        Ok(Self {
            socket_path,
            stopped,
            stop_pipe,
            accept_thread: Mutex::new(Some(accept_thread)),
        })
    }

    pub fn socket_path(&self) -> &Path {
        &self.socket_path
    }

    pub fn stop(&self) {
        if !self.stopped.swap(true, Ordering::SeqCst) {
            self.stop_pipe.trigger();
        }
        if let Ok(mut guard) = self.accept_thread.lock() {
            if let Some(h) = guard.take() {
                if h.thread().id() != thread::current().id() {
                    let _ = h.join();
                }
            }
        }
        let _ = fs::remove_file(&self.socket_path);
    }
}

impl Drop for UiIpcServer {
    fn drop(&mut self) {
        self.stop();
    }
}

fn accept_loop(
    listener: UnixListener,
    backend: Arc<dyn UiIpcBackend>,
    stopped: Arc<AtomicBool>,
    stop_pipe: Arc<StopPipe>,
    active_clients: Arc<AtomicUsize>,
) {
    let listener_fd = listener.as_raw_fd();
    let stop_fd = stop_pipe.read_fd();
    let mut client_handles: Vec<JoinHandle<()>> = Vec::new();

    while !stopped.load(Ordering::SeqCst) {
        client_handles.retain(|h| !h.is_finished());

        let mut pfds = [
            libc::pollfd {
                fd: stop_fd,
                events: libc::POLLIN,
                revents: 0,
            },
            libc::pollfd {
                fd: listener_fd,
                events: libc::POLLIN,
                revents: 0,
            },
        ];
        let rc = unsafe { libc::poll(pfds.as_mut_ptr(), 2, -1) };
        if rc < 0 {
            if io::Error::last_os_error().raw_os_error() == Some(libc::EINTR) {
                continue;
            }
            break;
        }
        if (pfds[0].revents & (libc::POLLIN | libc::POLLHUP | libc::POLLERR)) != 0
            || stopped.load(Ordering::SeqCst)
        {
            break;
        }
        if (pfds[1].revents & libc::POLLIN) == 0 {
            continue;
        }

        loop {
            match listener.accept() {
                Ok((stream, _)) => {
                    let cur = active_clients.load(Ordering::Relaxed);
                    if cur >= MAX_UI_CLIENTS {
                        drop(stream);
                        continue;
                    }
                    active_clients.fetch_add(1, Ordering::Relaxed);
                    let c_backend = Arc::clone(&backend);
                    let c_stopped = Arc::clone(&stopped);
                    let c_pipe = Arc::clone(&stop_pipe);
                    let c_count = Arc::clone(&active_clients);
                    if let Ok(h) = thread::Builder::new()
                        .name("k2raker-ui-cli".to_string())
                        .stack_size(128 * 1024)
                        .spawn(move || {
                            handle_ui_client(stream, c_backend, c_stopped, c_pipe);
                            c_count.fetch_sub(1, Ordering::Relaxed);
                        })
                    {
                        client_handles.push(h);
                    } else {
                        active_clients.fetch_sub(1, Ordering::Relaxed);
                    }
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(_) => break,
            }
        }
    }

    for h in client_handles {
        let _ = h.join();
    }
}

fn write_frame_nonblocking(
    stream: &mut UnixStream,
    stop_fd: libc::c_int,
    msg_type: u8,
    payload: &[u8],
) -> io::Result<()> {
    let hdr = wire::encode_frame_header(msg_type, 0, payload.len())?;
    let mut full = Vec::with_capacity(wire::FRAME_HEADER_LEN + payload.len());
    full.extend_from_slice(&hdr);
    full.extend_from_slice(payload);

    let sock_fd = stream.as_raw_fd();
    let mut off = 0usize;
    let deadline = Instant::now() + Duration::from_secs(2);
    while off < full.len() {
        match stream.write(&full[off..]) {
            Ok(0) => {
                return Err(io::Error::new(
                    ErrorKind::WriteZero,
                    "UDS peer closed while writing frame",
                ));
            }
            Ok(n) => off += n,
            Err(e) if e.kind() == ErrorKind::WouldBlock => {
                let rem = deadline.saturating_duration_since(Instant::now());
                if rem.is_zero() {
                    return Err(io::Error::new(
                        ErrorKind::TimedOut,
                        "timed out waiting for UDS POLLOUT",
                    ));
                }
                let mut pfds = [
                    libc::pollfd {
                        fd: stop_fd,
                        events: libc::POLLIN,
                        revents: 0,
                    },
                    libc::pollfd {
                        fd: sock_fd,
                        events: libc::POLLOUT,
                        revents: 0,
                    },
                ];
                let ms = rem.as_millis().clamp(1, 2000) as libc::c_int;
                let rc = unsafe { libc::poll(pfds.as_mut_ptr(), 2, ms) };
                if rc < 0 {
                    if io::Error::last_os_error().raw_os_error() == Some(libc::EINTR) {
                        continue;
                    }
                    return Err(io::Error::last_os_error());
                }
                if (pfds[0].revents & (libc::POLLIN | libc::POLLHUP | libc::POLLERR)) != 0 {
                    return Err(io::Error::new(
                        ErrorKind::Interrupted,
                        "UI IPC server stopping",
                    ));
                }
                if (pfds[1].revents & (libc::POLLHUP | libc::POLLERR)) != 0 {
                    return Err(io::Error::new(
                        ErrorKind::BrokenPipe,
                        "UDS peer hung up",
                    ));
                }
            }
            Err(e) if e.kind() == ErrorKind::Interrupted => continue,
            Err(e) => return Err(e),
        }
    }
    Ok(())
}

fn send_snapshot(
    stream: &mut UnixStream,
    stop_fd: libc::c_int,
    backend: &dyn UiIpcBackend,
    seq: &mut u64,
) -> io::Result<()> {
    *seq = seq.wrapping_add(1);
    let snap = backend.snapshot(*seq);
    write_frame_nonblocking(stream, stop_fd, wire::MSG_SNAPSHOT, &snap.to_bytes())
}

fn drain_wake_pipe(fd: libc::c_int) {
    let mut buf = [0u8; 64];
    loop {
        let n = unsafe { libc::read(fd, buf.as_mut_ptr().cast::<libc::c_void>(), buf.len()) };
        if n <= 0 {
            break;
        }
    }
}

fn handle_ui_client(
    mut stream: UnixStream,
    backend: Arc<dyn UiIpcBackend>,
    stopped: Arc<AtomicBool>,
    stop_pipe: Arc<StopPipe>,
) {
    const MAX_IN_FLIGHT: usize = 8;

    let stop_fd = stop_pipe.read_fd();
    let mut hello = BinWriter::with_capacity(16);
    hello.write_u16(wire::PROTOCOL_VERSION);
    if wire::write_frame(&mut stream, wire::MSG_SERVER_HELLO, hello.as_slice()).is_err() {
        return;
    }
    if stream.set_nonblocking(true).is_err() {
        return;
    }
    let Ok(wake_pipe) = StopPipe::new() else {
        return;
    };
    let wake_pipe = Arc::new(wake_pipe);
    let wake_fd = wake_pipe.read_fd();
    let (rep_tx, rep_rx) = std::sync::mpsc::channel::<(u32, UiReply)>();
    let in_flight = Arc::new(AtomicUsize::new(0));

    let sock_fd = stream.as_raw_fd();
    let mut acc = wire::FrameAccumulator::new();
    let mut read_buf = [0u8; 4096];
    let mut sub_interval: Option<Duration> = None;
    let mut next_push_at: Option<Instant> = None;
    let mut snap_seq: u64 = 0;

    while !stopped.load(Ordering::SeqCst) {
        let timeout_ms: libc::c_int = match next_push_at {
            Some(deadline) => {
                let rem = deadline.saturating_duration_since(Instant::now());
                rem.as_millis().min(60_000) as libc::c_int
            }
            None => -1,
        };

        let mut pfds = [
            libc::pollfd {
                fd: stop_fd,
                events: libc::POLLIN,
                revents: 0,
            },
            libc::pollfd {
                fd: sock_fd,
                events: libc::POLLIN,
                revents: 0,
            },
            libc::pollfd {
                fd: wake_fd,
                events: libc::POLLIN,
                revents: 0,
            },
        ];
        let rc = unsafe { libc::poll(pfds.as_mut_ptr(), 3, timeout_ms) };
        if rc < 0 {
            if io::Error::last_os_error().raw_os_error() == Some(libc::EINTR) {
                continue;
            }
            break;
        }
        if (pfds[0].revents & (libc::POLLIN | libc::POLLHUP | libc::POLLERR)) != 0
            || stopped.load(Ordering::SeqCst)
        {
            break;
        }

        if (pfds[2].revents & libc::POLLIN) != 0 {
            drain_wake_pipe(wake_fd);
        }

        if (pfds[1].revents & (libc::POLLIN | libc::POLLHUP | libc::POLLERR)) != 0 {
            let mut closed = false;
            loop {
                match stream.read(&mut read_buf) {
                    Ok(0) => {
                        closed = true;
                        break;
                    }
                    Ok(n) => acc.push(&read_buf[..n]),
                    Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                    Err(_) => {
                        closed = true;
                        break;
                    }
                }
            }

            loop {
                let frame = match acc.next_frame() {
                    Ok(Some(f)) => f,
                    Ok(None) => break,
                    Err(_) => {
                        closed = true;
                        break;
                    }
                };
                match frame.0 {
                    wire::MSG_PING => {
                        if write_frame_nonblocking(&mut stream, stop_fd, wire::MSG_PONG, &frame.1)
                            .is_err()
                        {
                            closed = true;
                            break;
                        }
                    }
                    wire::MSG_COMMAND => {
                        let Ok(env) = UiCommandEnvelope::from_bytes(&frame.1) else {
                            closed = true;
                            break;
                        };
                        match env.cmd {
                            UiCommand::Subscribe { active_hz } => {
                                if active_hz == 0 {
                                    sub_interval = None;
                                    next_push_at = None;
                                    let reply = UiReplyEnvelope {
                                        req_id: env.req_id,
                                        reply: UiReply::Ok {
                                            message: "unsubscribed".to_string(),
                                        },
                                    };
                                    if write_frame_nonblocking(
                                        &mut stream,
                                        stop_fd,
                                        wire::MSG_COMMAND_REPLY,
                                        &reply.to_bytes(),
                                    )
                                    .is_err()
                                    {
                                        closed = true;
                                        break;
                                    }
                                } else {
                                    let hz = active_hz.clamp(1, 10);
                                    let iv = Duration::from_millis(1000 / u64::from(hz));
                                    sub_interval = Some(iv);
                                    let reply = UiReplyEnvelope {
                                        req_id: env.req_id,
                                        reply: UiReply::Ok {
                                            message: format!("subscribed at {hz} Hz"),
                                        },
                                    };
                                    if write_frame_nonblocking(
                                        &mut stream,
                                        stop_fd,
                                        wire::MSG_COMMAND_REPLY,
                                        &reply.to_bytes(),
                                    )
                                    .is_err()
                                    {
                                        closed = true;
                                        break;
                                    }
                                    if send_snapshot(
                                        &mut stream,
                                        stop_fd,
                                        backend.as_ref(),
                                        &mut snap_seq,
                                    )
                                    .is_err()
                                    {
                                        closed = true;
                                        break;
                                    }
                                    next_push_at = Some(Instant::now() + iv);
                                }
                            }
                            UiCommand::GetSnapshot
                            | UiCommand::EmergencyStop
                            | UiCommand::ListFiles { .. }
                            | UiCommand::DeleteFile { .. } => {
                                let reply = UiReplyEnvelope {
                                    req_id: env.req_id,
                                    reply: backend.handle_command(env.cmd),
                                };
                                if write_frame_nonblocking(
                                    &mut stream,
                                    stop_fd,
                                    wire::MSG_COMMAND_REPLY,
                                    &reply.to_bytes(),
                                )
                                .is_err()
                                {
                                    closed = true;
                                    break;
                                }
                            }
                            slow_cmd => {
                                let prev = in_flight.load(Ordering::Acquire);
                                if prev >= MAX_IN_FLIGHT {
                                    let reply = UiReplyEnvelope {
                                        req_id: env.req_id,
                                        reply: UiReply::Err {
                                            code: 429,
                                            message: "too many concurrent UI commands in flight"
                                                .to_string(),
                                        },
                                    };
                                    if write_frame_nonblocking(
                                        &mut stream,
                                        stop_fd,
                                        wire::MSG_COMMAND_REPLY,
                                        &reply.to_bytes(),
                                    )
                                    .is_err()
                                    {
                                        closed = true;
                                        break;
                                    }
                                } else {
                                    in_flight.fetch_add(1, Ordering::AcqRel);
                                    let b = backend.clone();
                                    let tx = rep_tx.clone();
                                    let wp = wake_pipe.clone();
                                    let fl = in_flight.clone();
                                    let req_id = env.req_id;
                                    let spawned = thread::Builder::new()
                                        .name("k2raker-ui-cmd".to_string())
                                        .spawn(move || {
                                            let rep = b.handle_command(slow_cmd);
                                            fl.fetch_sub(1, Ordering::AcqRel);
                                            let _ = tx.send((req_id, rep));
                                            wp.trigger();
                                        });
                                    if spawned.is_err() {
                                        in_flight.fetch_sub(1, Ordering::AcqRel);
                                        let reply = UiReplyEnvelope {
                                            req_id,
                                            reply: UiReply::Err {
                                                code: 503,
                                                message: "failed to spawn UI command worker"
                                                    .to_string(),
                                            },
                                        };
                                        if write_frame_nonblocking(
                                            &mut stream,
                                            stop_fd,
                                            wire::MSG_COMMAND_REPLY,
                                            &reply.to_bytes(),
                                        )
                                        .is_err()
                                        {
                                            closed = true;
                                            break;
                                        }
                                    }
                                }
                            }
                        }
                    }
                    _ => {}
                }
            }

            if closed {
                break;
            }
        }

        let mut write_err = false;
        while let Ok((req_id, rep)) = rep_rx.try_recv() {
            let reply = UiReplyEnvelope { req_id, reply: rep };
            if write_frame_nonblocking(
                &mut stream,
                stop_fd,
                wire::MSG_COMMAND_REPLY,
                &reply.to_bytes(),
            )
            .is_err()
            {
                write_err = true;
                break;
            }
        }
        if write_err {
            break;
        }

        if let (Some(iv), Some(deadline)) = (sub_interval, next_push_at) {
            if Instant::now() >= deadline {
                if send_snapshot(&mut stream, stop_fd, backend.as_ref(), &mut snap_seq).is_err() {
                    break;
                }
                next_push_at = Some(Instant::now() + iv);
            }
        }
    }
}

/// Live `k2raker` backend reading `KlippyBridge`, `MachineManager`, `ProcStatsSampler`,
/// `FileManager`, and `HelixPrintManager` directly on `CPU0`.
pub struct AppRouterUiBackend {
    router: Weak<AppRouter>,
    cached_query_objects: Mutex<Option<(String, SubscriptionMap)>>,
    cached_nozzle_diameter: Mutex<Option<(String, f32)>>,
}

impl AppRouterUiBackend {
    pub fn new(router: Weak<AppRouter>) -> Self {
        Self {
            router,
            cached_query_objects: Mutex::new(None),
            cached_nozzle_diameter: Mutex::new(None),
        }
    }

    fn resolve_nozzle_diameter(&self, router: &AppRouter, klippy_state_str: &str) -> f32 {
        if let Ok(guard) = self.cached_nozzle_diameter.lock() {
            if let Some((ref st, d)) = *guard {
                if st == klippy_state_str && d > 0.05 {
                    return d;
                }
            }
        }
        let mut found: Option<f32> = None;
        if router.klippy.is_connected() && klippy_state_str == "ready" {
            let mut q = SubscriptionMap::default();
            q.insert("configfile".to_string(), Some(vec!["settings".to_string()]));
            if let Ok(resp) = router.klippy.objects_query(q) {
                if let Some(d) = resp
                    .pointer("/status/configfile/settings/extruder/nozzle_diameter")
                    .and_then(Value::as_f64)
                {
                    if d.is_finite() && d > 0.05 {
                        found = Some(d as f32);
                    }
                }
            }
        }
        if found.is_none() {
            let ov_path = router.data_path.join("config").join("printer-overrides.cfg");
            if let Ok(raw) = fs::read_to_string(&ov_path) {
                if let Some(val) = parse_ini_override(&raw, "extruder", "nozzle_diameter") {
                    if let Ok(d) = val.parse::<f32>() {
                        if d.is_finite() && d > 0.05 {
                            found = Some(d);
                        }
                    }
                }
            }
        }
        let result = found.unwrap_or(0.4);
        if klippy_state_str == "ready" || found.is_some() {
            if let Ok(mut guard) = self.cached_nozzle_diameter.lock() {
                *guard = Some((klippy_state_str.to_string(), result));
            }
        }
        result
    }

    fn build_query_map(&self, router: &AppRouter, klippy_state_str: &str) -> SubscriptionMap {
        let candidate_fields: &[(&str, Option<&[&str]>)] = &[
            ("extruder", None),
            ("heater_bed", None),
            ("heater_generic chamber_heater", None),
            ("temperature_sensor chamber_temperature", None),
            ("fan", None),
            ("fan_generic auxiliary_fan", None),
            ("fan_generic exhaust_fan", None),
            ("output_pin chamber_led", None),
            ("toolhead", None),
            ("gcode_move", None),
            ("print_stats", None),
            ("virtual_sdcard", None),
            ("display_status", None),
            ("filament_switch_sensor filament_sensor", None),
            (
                "hark_cfs_slots",
                Some(&["slots", "lanes", "tool_map", "tool_map_external"]),
            ),
            ("k2_cfs", None),
            ("k2_motor_bus", None),
            ("temperature_sensor motor_x_mcu", None),
            ("temperature_sensor motor_y_mcu", None),
            ("temperature_sensor motor_z_mcu", None),
            ("temperature_sensor motor_z1_mcu", None),
            ("temperature_sensor motor_e_mcu", None),
            ("hark_plr", None),
        ];

        {
            let guard = self.cached_query_objects.lock().unwrap();
            if let Some((ref cached_state, ref map)) = *guard {
                if cached_state == klippy_state_str && !map.is_empty() {
                    return map.clone();
                }
            }
        }

        let mut map = SubscriptionMap::default();
        if let Ok(list_val) = router.klippy.objects_list() {
            if let Some(arr) = list_val.get("objects").and_then(Value::as_array) {
                for &(name, fields_opt) in candidate_fields {
                    if arr.iter().any(|v| v.as_str() == Some(name)) {
                        map.insert(
                            name.to_string(),
                            fields_opt.map(|fs| fs.iter().map(|s| (*s).to_string()).collect()),
                        );
                    }
                }
            }
        }
        if !map.is_empty() && klippy_state_str == "ready" {
            *self.cached_query_objects.lock().unwrap() =
                Some((klippy_state_str.to_string(), map.clone()));
        }
        map
    }
}

impl UiIpcBackend for AppRouterUiBackend {
    fn snapshot(&self, seq: u64) -> UiSnapshot {
        let Some(router) = self.router.upgrade() else {
            return UiSnapshot {
                seq,
                klippy_state: "disconnected".to_string(),
                ..UiSnapshot::default()
            };
        };

        let kstate = router.klippy.klippy_state();
        let kstate_str = kstate.as_str().to_string();
        let kmsg = router.klippy.state_message();

        let (ip_addresses, raw_services) = router.machine.ui_network_and_services();
        let (cpu_temp_c, mem_used_kb, mem_total_kb) = router.proc_stats.ui_health_snapshot();

        let status: Map<String, Value> = if router.klippy.is_connected() && kstate == KlippyState::Ready
        {
            let qmap = self.build_query_map(&router, &kstate_str);
            if qmap.is_empty() {
                router.klippy.cached_status_snapshot()
            } else {
                router
                    .klippy
                    .objects_query(qmap)
                    .ok()
                    .and_then(|v| v.get("status").and_then(Value::as_object).cloned())
                    .unwrap_or_else(|| router.klippy.cached_status_snapshot())
            }
        } else {
            router.klippy.cached_status_snapshot()
        };

        let nozzle_diameter = self.resolve_nozzle_diameter(&router, &kstate_str);
        let mut snap = UiSnapshot {
            seq,
            timestamp_s: unix_now_f64(),
            klippy_state: kstate_str,
            klippy_state_message: kmsg,
            hostname: router.machine.hostname(),
            printer_model: router.machine.printer_model().to_string(),
            ip_addresses,
            cpu_temp_c,
            mem_used_kb,
            mem_total_kb,
            services: raw_services
                .into_iter()
                .map(|(name, active)| ServiceStatusInfo { name, active })
                .collect(),
            nozzle_diameter,
            ..UiSnapshot::default()
        };

        if let Some(ext) = status.get("extruder").and_then(Value::as_object) {
            snap.extruder_temp = val_f32(ext.get("temperature"));
            snap.extruder_target = val_f32(ext.get("target"));
            snap.extruder_power = val_f32(ext.get("power"));
        }
        if let Some(bed) = status.get("heater_bed").and_then(Value::as_object) {
            snap.bed_temp = val_f32(bed.get("temperature"));
            snap.bed_target = val_f32(bed.get("target"));
            snap.bed_power = val_f32(bed.get("power"));
        }
        if let Some(ch) = status
            .get("heater_generic chamber_heater")
            .and_then(Value::as_object)
        {
            snap.has_chamber_heater = true;
            snap.chamber_temp = val_f32(ch.get("temperature"));
            snap.chamber_target = val_f32(ch.get("target"));
            snap.chamber_power = val_f32(ch.get("power"));
        } else if let Some(cs) = status
            .get("temperature_sensor chamber_temperature")
            .and_then(Value::as_object)
        {
            snap.has_chamber_heater = false;
            snap.chamber_temp = val_f32(cs.get("temperature"));
        }

        if let Some(fan) = status.get("fan").and_then(Value::as_object) {
            snap.part_fan = val_f32(fan.get("speed"));
        }
        if let Some(fan) = status
            .get("fan_generic auxiliary_fan")
            .and_then(Value::as_object)
        {
            snap.aux_fan = val_f32(fan.get("speed"));
        }
        if let Some(fan) = status
            .get("fan_generic exhaust_fan")
            .and_then(Value::as_object)
        {
            snap.exhaust_fan = val_f32(fan.get("speed"));
        }
        if let Some(led) = status
            .get("output_pin chamber_led")
            .and_then(Value::as_object)
        {
            snap.chamber_led = val_f32(led.get("value"));
        }

        if let Some(th) = status.get("toolhead").and_then(Value::as_object) {
            snap.homed_axes = th
                .get("homed_axes")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            snap.position = val_f32x4(th.get("position"));
        }
        if let Some(gm) = status.get("gcode_move").and_then(Value::as_object) {
            snap.gcode_position = val_f32x4(gm.get("gcode_position"));
            snap.z_offset = gm
                .get("homing_origin")
                .and_then(Value::as_array)
                .and_then(|arr| arr.get(2))
                .and_then(Value::as_f64)
                .unwrap_or(0.0) as f32;
            snap.speed_factor = gm
                .get("speed_factor")
                .and_then(Value::as_f64)
                .unwrap_or(1.0) as f32;
            snap.extrude_factor = gm
                .get("extrude_factor")
                .and_then(Value::as_f64)
                .unwrap_or(1.0) as f32;
        }

        if let Some(ps) = status.get("print_stats").and_then(Value::as_object) {
            let st_str = ps
                .get("state")
                .and_then(Value::as_str)
                .unwrap_or("standby");
            snap.print_state = PrintState::from_klippy_str(st_str);
            let raw_fn = ps.get("filename").and_then(Value::as_str).unwrap_or("");
            snap.print_filename = router.history.resolve_filename_alias(raw_fn);
            snap.print_message = ps
                .get("message")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            snap.print_duration_s = val_f32(ps.get("print_duration"));
            snap.total_duration_s = val_f32(ps.get("total_duration"));
            snap.filament_used_mm = val_f32(ps.get("filament_used"));
            if let Some(info) = ps.get("info").and_then(Value::as_object) {
                snap.current_layer = val_u32(info.get("current_layer"));
                snap.total_layers = val_u32(info.get("total_layer"));
            }
        }
        if let Some(ds) = status.get("display_status").and_then(Value::as_object) {
            snap.display_message = ds
                .get("message")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            snap.print_progress = val_f32(ds.get("progress"));
        }
        if let Some(vs) = status.get("virtual_sdcard").and_then(Value::as_object) {
            let p = val_f32(vs.get("progress"));
            if p > 0.0 {
                snap.print_progress = p;
            }
        }

        if let Some(fs_obj) = status
            .get("filament_switch_sensor filament_sensor")
            .and_then(Value::as_object)
        {
            snap.filament_detected = fs_obj
                .get("filament_detected")
                .and_then(Value::as_bool)
                .unwrap_or(false);
        }

        populate_cfs_fields(&status, &mut snap);
        populate_motor_fields(&status, &mut snap);

        if let Some(plr) = status.get("hark_plr").and_then(Value::as_object) {
            snap.plr_available = plr
                .get("available")
                .and_then(Value::as_bool)
                .unwrap_or(false);
            snap.plr_filename = plr
                .get("filename")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            snap.plr_layer = plr
                .get("layer")
                .or_else(|| plr.get("checkpoints"))
                .and_then(Value::as_u64)
                .unwrap_or(0) as u32;
        }

        snap
    }

    fn handle_command(&self, cmd: UiCommand) -> UiReply {
        let Some(router) = self.router.upgrade() else {
            return UiReply::Err {
                code: 503,
                message: "k2raker router stopped".to_string(),
            };
        };

        let map_err = |e: RpcError| UiReply::Err {
            code: e.code,
            message: e.message,
        };

        match cmd {
            UiCommand::Subscribe { .. } => UiReply::Ok {
                message: "ok".to_string(),
            },
            UiCommand::GetSnapshot => UiReply::Snapshot(self.snapshot(0)),
            UiCommand::EmergencyStop => match router.klippy.emergency_stop() {
                Ok(_) => UiReply::Ok {
                    message: "emergency_stop sent".to_string(),
                },
                Err(e) => map_err(e),
            },
            UiCommand::RunGcode { script } => match router.klippy.gcode_script(&script) {
                Ok(_) => UiReply::Ok {
                    message: "ok".to_string(),
                },
                Err(e) => map_err(e),
            },
            UiCommand::SetHeater { heater, target_c } => {
                if !is_safe_ident(&heater) || !target_c.is_finite() || target_c < 0.0 {
                    return UiReply::Err {
                        code: 400,
                        message: "Invalid heater or target temperature".to_string(),
                    };
                }
                let script = format!("SET_HEATER_TEMPERATURE HEATER={heater} TARGET={target_c:.1}");
                match router.klippy.gcode_script(&script) {
                    Ok(_) => UiReply::Ok {
                        message: "ok".to_string(),
                    },
                    Err(e) => map_err(e),
                }
            }
            UiCommand::SetFan { fan, speed } => {
                let s = if speed.is_finite() {
                    speed.clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let script = if fan == "fan" || fan == "part" || fan == "M106" {
                    format!("M106 S{}", (s * 255.0).round() as u16)
                } else if is_safe_ident(&fan) {
                    format!("SET_FAN_SPEED FAN={fan} SPEED={s:.3}")
                } else {
                    return UiReply::Err {
                        code: 400,
                        message: "Invalid fan identifier".to_string(),
                    };
                };
                match router.klippy.gcode_script(&script) {
                    Ok(_) => UiReply::Ok {
                        message: "ok".to_string(),
                    },
                    Err(e) => map_err(e),
                }
            }
            UiCommand::SetLed { name, value } => {
                let pin = if name.trim().is_empty() {
                    "chamber_led"
                } else {
                    name.trim()
                };
                if !is_safe_ident(pin) {
                    return UiReply::Err {
                        code: 400,
                        message: "Invalid LED pin name".to_string(),
                    };
                }
                let v = if value.is_finite() {
                    value.clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let script = format!("SET_PIN PIN={pin} VALUE={v:.3}");
                match router.klippy.gcode_script(&script) {
                    Ok(_) => UiReply::Ok {
                        message: "ok".to_string(),
                    },
                    Err(e) => map_err(e),
                }
            }
            UiCommand::PrintStart { filename } => {
                router.history.set_next_job_user("_TRUSTED_USER_");
                match router.klippy.print_start(&filename) {
                    Ok(_) => UiReply::Ok {
                        message: format!("started {filename}"),
                    },
                    Err(e) => map_err(e),
                }
            }
            UiCommand::PrintEdited {
                filename,
                disable_bed_mesh,
                disable_qgl,
                disable_z_tilt,
                disable_bed_leveling,
                disable_nozzle_clean,
                disable_purge_line,
                disable_timelapse,
            } => handle_print_edited(
                &router,
                &filename,
                PrintEditFlags {
                    bed_mesh: disable_bed_mesh,
                    qgl: disable_qgl,
                    z_tilt: disable_z_tilt,
                    bed_leveling: disable_bed_leveling,
                    nozzle_clean: disable_nozzle_clean,
                    purge_line: disable_purge_line,
                    timelapse: disable_timelapse,
                },
            ),
            UiCommand::PrintPause => match router.klippy.print_pause() {
                Ok(_) => UiReply::Ok {
                    message: "paused".to_string(),
                },
                Err(e) => map_err(e),
            },
            UiCommand::PrintResume => match router.klippy.print_resume() {
                Ok(_) => UiReply::Ok {
                    message: "resumed".to_string(),
                },
                Err(e) => map_err(e),
            },
            UiCommand::PrintCancel => match router.klippy.print_cancel() {
                Ok(_) => UiReply::Ok {
                    message: "cancelled".to_string(),
                },
                Err(e) => map_err(e),
            },
            UiCommand::ListFiles { root } => build_ui_file_list(&router, &root),
            UiCommand::DeleteFile { path } => match router.files.delete_file_by_path(&path) {
                Ok(_) => UiReply::Ok {
                    message: format!("deleted {path}"),
                },
                Err(e) => map_err(e),
            },
            UiCommand::ServiceAction { service, action } => {
                match router.machine.service_action(&service, &action) {
                    Ok(_) => UiReply::Ok {
                        message: format!("{action} {service}"),
                    },
                    Err(e) => map_err(e),
                }
            }
            UiCommand::HostPower { action } => match router.machine.host_power(&action) {
                Ok(_) => UiReply::Ok {
                    message: action,
                },
                Err(e) => map_err(e),
            },
            UiCommand::FirmwareRestart => match router.klippy.firmware_restart() {
                Ok(_) => UiReply::Ok {
                    message: "firmware_restart sent".to_string(),
                },
                Err(e) => map_err(e),
            },
            UiCommand::KlipperRestart => match router.klippy.restart() {
                Ok(_) => UiReply::Ok {
                    message: "restart sent".to_string(),
                },
                Err(e) => map_err(e),
            },
            UiCommand::SetNozzleDiameter { diameter_mm } => {
                if !diameter_mm.is_finite() || !(0.15..=1.2).contains(&diameter_mm) {
                    return UiReply::Err {
                        code: 400,
                        message: "Nozzle size must be between 0.2 and 1.2 mm".to_string(),
                    };
                }
                let snap_now = self.snapshot(0);
                if matches!(
                    snap_now.print_state,
                    PrintState::Printing | PrintState::Paused
                ) {
                    return UiReply::Err {
                        code: 409,
                        message: "Finish or cancel the active print before changing nozzle size"
                            .to_string(),
                    };
                }
                let snapped = (diameter_mm * 100.0).round() / 100.0;
                let cfg_dir = router.data_path.join("config");
                if let Err(e) = fs::create_dir_all(&cfg_dir) {
                    return UiReply::Err {
                        code: 500,
                        message: format!("Failed preparing config dir: {e}"),
                    };
                }
                let ov_path = cfg_dir.join("printer-overrides.cfg");
                let existing = fs::read_to_string(&ov_path).unwrap_or_default();
                let updated = upsert_ini_override(
                    &existing,
                    "extruder",
                    "nozzle_diameter",
                    &format!("{snapped:.3}"),
                );
                let tmp_path = cfg_dir.join("printer-overrides.cfg.tmp");
                let write_res = fs::write(&tmp_path, updated.as_bytes())
                    .and_then(|()| fs::rename(&tmp_path, &ov_path));
                if let Err(e) = write_res {
                    return UiReply::Err {
                        code: 500,
                        message: format!("Failed saving printer-overrides.cfg: {e}"),
                    };
                }
                if let Ok(mut guard) = self.cached_nozzle_diameter.lock() {
                    *guard = Some((snap_now.klippy_state, snapped));
                }
                if router.klippy.is_connected() {
                    let _ = router.klippy.restart();
                }
                UiReply::Ok {
                    message: format!("Nozzle set to {snapped:.1} mm"),
                }
            }
            UiCommand::SetHostname { hostname } => match router.set_hostname(&hostname) {
                Ok(h) => UiReply::Ok {
                    message: format!("Hostname set to {h}.local"),
                },
                Err(e) => map_err(e),
            },
        }
    }
}

struct PrintEditFlags {
    bed_mesh: bool,
    qgl: bool,
    z_tilt: bool,
    bed_leveling: bool,
    nozzle_clean: bool,
    purge_line: bool,
    timelapse: bool,
}

impl PrintEditFlags {
    fn any(&self) -> bool {
        self.bed_mesh
            || self.qgl
            || self.z_tilt
            || self.bed_leveling
            || self.nozzle_clean
            || self.purge_line
            || self.timelapse
    }
}

fn handle_print_edited(router: &AppRouter, filename: &str, flags: PrintEditFlags) -> UiReply {
    if !flags.any() {
        router.history.set_next_job_user("_TRUSTED_USER_");
        return match router.klippy.print_start(filename) {
            Ok(_) => UiReply::Ok {
                message: format!("started {filename}"),
            },
            Err(e) => UiReply::Err {
                code: e.code,
                message: e.message,
            },
        };
    }

    let resolved = match router.files.resolve_download_path("gcodes", filename) {
        Ok(r) => r,
        Err(e) => {
            return UiReply::Err {
                code: e.code,
                message: e.message,
            }
        }
    };

    let mut edits = Vec::new();
    if let Ok(file) = File::open(&resolved.full_path) {
        let mut reader = BufReader::new(file);
        let mut line = String::new();
        for line_number in 1..=2500usize {
            line.clear();
            let Ok(n) = reader.read_line(&mut line) else {
                break;
            };
            if n == 0 {
                break;
            }
            let trimmed = line.trim();
            if trimmed.is_empty() || trimmed.starts_with(';') {
                continue;
            }
            let upper = trimmed.to_ascii_uppercase();
            let reason = if flags.bed_mesh && upper.starts_with("BED_MESH_CALIBRATE") {
                Some("disabled_bed_mesh")
            } else if flags.qgl && upper.starts_with("QUAD_GANTRY_LEVEL") {
                Some("disabled_qgl")
            } else if flags.z_tilt && upper.starts_with("Z_TILT_ADJUST") {
                Some("disabled_z_tilt")
            } else if flags.bed_leveling
                && (upper == "G29" || upper.starts_with("G29 "))
            {
                Some("disabled_bed_leveling")
            } else if flags.nozzle_clean
                && (upper.starts_with("NOZZLE_CLEAR")
                    || upper.starts_with("NOZZLE_DEEP_CLEAN")
                    || upper.starts_with("CLEAN_NOZZLE"))
            {
                Some("disabled_nozzle_clean")
            } else if flags.purge_line
                && (upper.starts_with("LINE_PURGE")
                    || upper.starts_with("_CREALITY_PRIME_LINE")
                    || upper.starts_with("_HARK_LINE_PURGE"))
            {
                Some("disabled_purge_line")
            } else if flags.timelapse && upper.starts_with("TIMELAPSE_TAKE_FRAME") {
                Some("disabled_timelapse")
            } else {
                None
            };
            if let Some(comment) = reason {
                edits.push(json!({
                    "line_number": line_number,
                    "expect_raw_line": trimmed,
                    "action": "comment_out",
                    "args": { "comment": comment },
                }));
            }
        }
    }

    if edits.is_empty() {
        router.history.set_next_job_user("_TRUSTED_USER_");
        return match router.klippy.print_start(filename) {
            Ok(_) => UiReply::Ok {
                message: format!("started {filename}"),
            },
            Err(e) => UiReply::Err {
                code: e.code,
                message: e.message,
            },
        };
    }

    match router.helix.print_edited(&json!({
        "original_filename": filename,
        "edits": edits,
    })) {
        Ok(_) => UiReply::Ok {
            message: format!("started edited {filename}"),
        },
        Err(e) => UiReply::Err {
            code: e.code,
            message: e.message,
        },
    }
}

fn build_ui_file_list(router: &AppRouter, root: &str) -> UiReply {
    let target_root = if root.trim().is_empty() { "gcodes" } else { root.trim() };
    let val = match router.files.list_files(&json!({ "root": target_root })) {
        Ok(v) => v,
        Err(e) => {
            return UiReply::Err {
                code: e.code,
                message: e.message,
            }
        }
    };
    let Some(arr) = val.as_array() else {
        return UiReply::Files(Vec::new());
    };

    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        let Some(obj) = item.as_object() else {
            continue;
        };
        let path = obj
            .get("path")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        if path.is_empty() || path.split('/').any(|seg| seg.starts_with('.')) {
            continue;
        }
        let mut entry = UiFileEntry {
            path: path.clone(),
            size_bytes: obj.get("size").and_then(Value::as_u64).unwrap_or(0),
            modified_ts: obj.get("modified").and_then(Value::as_f64).unwrap_or(0.0),
            ..UiFileEntry::default()
        };

        if target_root == "gcodes" {
            if let Ok(meta_val) = router.files.get_metadata(&json!({ "filename": path })) {
                if let Some(m) = meta_val.as_object() {
                    entry.estimated_time_s = m
                        .get("estimated_time")
                        .and_then(Value::as_f64)
                        .unwrap_or(0.0)
                        .max(0.0) as u32;
                    entry.filament_total_mm = val_f32(m.get("filament_total"));
                    entry.layer_count = m
                        .get("layer_count")
                        .and_then(Value::as_u64)
                        .unwrap_or(0) as u32;
                    entry.first_layer_bed_temp = val_f32(m.get("first_layer_bed_temp"));
                    entry.first_layer_extruder_temp = m
                        .get("first_layer_extr_temp")
                        .or_else(|| m.get("first_layer_extruder_temp"))
                        .and_then(Value::as_f64)
                        .unwrap_or(0.0) as f32;
                    entry.thumb_rel_path = pick_best_thumbnail_rel(m.get("thumbnails"), &entry.path);
                    entry.filament_type = m
                        .get("filament_type")
                        .and_then(Value::as_str)
                        .unwrap_or("")
                        .trim()
                        .to_string();
                    entry.nozzle_diameter = val_f32(m.get("nozzle_diameter"));
                }
            }
            if entry.thumb_rel_path.is_empty() {
                if let Some(gc_root) = router.files.root_canonical("gcodes") {
                    entry.thumb_rel_path = find_disk_thumbnail_fallback(&gc_root, &entry.path);
                }
            }
        }
        out.push(entry);
    }
    UiReply::Files(out)
}

/// Read a single `(section, key)` value from an INI/Klipper `.cfg` file (ignoring comments).
pub fn parse_ini_override(text: &str, want_sec: &str, want_key: &str) -> Option<String> {
    let mut cur_sec = String::new();
    let mut found = None;
    for line in text.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') || trimmed.starts_with(';') {
            continue;
        }
        if trimmed.starts_with('[') && trimmed.ends_with(']') && trimmed.len() >= 3 {
            cur_sec = trimmed[1..trimmed.len() - 1].trim().to_string();
            continue;
        }
        if cur_sec.eq_ignore_ascii_case(want_sec) {
            if let Some((k, v)) = trimmed.split_once(':').or_else(|| trimmed.split_once('=')) {
                if k.trim().eq_ignore_ascii_case(want_key) {
                    let clean = v.split('#').next().unwrap_or(v).trim();
                    found = Some(clean.to_string());
                }
            }
        }
    }
    found
}

/// Update or insert `(section, key, value)` inside a `printer-overrides.cfg` file while
/// preserving all user comments, blank lines, and unrelated sections verbatim.
pub fn upsert_ini_override(existing: &str, want_sec: &str, want_key: &str, want_val: &str) -> String {
    let mut lines: Vec<String> = existing.lines().map(String::from).collect();
    let mut cur_sec = String::new();
    let mut sec_last_content: Option<usize> = None;
    let mut replaced = false;

    for (idx, line) in lines.iter_mut().enumerate() {
        let trimmed = line.trim();
        if trimmed.starts_with('[') && trimmed.ends_with(']') && trimmed.len() >= 3 {
            cur_sec = trimmed[1..trimmed.len() - 1].trim().to_string();
            if cur_sec.eq_ignore_ascii_case(want_sec) {
                sec_last_content = Some(idx);
            }
            continue;
        }
        if cur_sec.eq_ignore_ascii_case(want_sec) {
            if !trimmed.is_empty() {
                sec_last_content = Some(idx);
            }
            if !trimmed.starts_with('#') && !trimmed.starts_with(';') {
                if let Some((k, _)) = trimmed.split_once(':').or_else(|| trimmed.split_once('=')) {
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
        if let Some(after) = sec_last_content {
            lines.insert(after + 1, entry);
        } else {
            if !lines.is_empty() && !lines.last().unwrap().trim().is_empty() {
                lines.push(String::new());
            }
            lines.push(format!("[{want_sec}]"));
            lines.push(entry);
        }
    }
    let mut out = lines.join("\n");
    if !out.ends_with('\n') {
        out.push('\n');
    }
    out
}

fn find_disk_thumbnail_fallback(gc_root: &Path, file_rel_path: &str) -> String {
    let rel = Path::new(file_rel_path);
    let Some(stem) = rel.file_stem().and_then(|s| s.to_str()) else {
        return String::new();
    };
    let parent_rel = rel.parent().and_then(|p| p.to_str()).unwrap_or("");
    let thumbs_dir = if parent_rel.is_empty() {
        gc_root.join(".thumbs")
    } else {
        gc_root.join(parent_rel).join(".thumbs")
    };
    for suffix in ["-300x300.png", "-96x96.png", "-32x32.png"] {
        let name = format!("{stem}{suffix}");
        if thumbs_dir.join(&name).is_file() {
            return if parent_rel.is_empty() {
                format!(".thumbs/{name}")
            } else {
                format!("{parent_rel}/.thumbs/{name}")
            };
        }
    }
    String::new()
}

fn pick_best_thumbnail_rel(thumbs_val: Option<&Value>, file_rel_path: &str) -> String {
    let Some(arr) = thumbs_val.and_then(Value::as_array) else {
        return String::new();
    };
    let best = arr
        .iter()
        .filter_map(|t| {
            let obj = t.as_object()?;
            let rel = obj.get("relative_path").and_then(Value::as_str)?;
            let w = obj.get("width").and_then(Value::as_u64).unwrap_or(0);
            let h = obj.get("height").and_then(Value::as_u64).unwrap_or(0);
            let area = w.saturating_mul(h);
            // Prefer medium-to-large (~300x300) PNG thumbnails.
            let png_bonus = if rel.to_ascii_lowercase().ends_with(".png") {
                1_000_000
            } else {
                0
            };
            Some((png_bonus + area.min(500_000), rel))
        })
        .max_by_key(|(score, _)| *score)
        .map(|(_, rel)| rel);

    let Some(rel) = best else {
        return String::new();
    };
    match file_rel_path.rsplit_once('/') {
        Some((dir, _)) if !dir.is_empty() && !rel.starts_with(dir) => {
            format!("{dir}/{}", rel.trim_start_matches('/'))
        }
        _ => rel.to_string(),
    }
}

fn populate_cfs_fields(status: &Map<String, Value>, snap: &mut UiSnapshot) {
    let k2_cfs = status.get("k2_cfs").and_then(Value::as_object);
    let has_k2_cfs = k2_cfs.is_some();
    if let Some(k2_cfs) = k2_cfs {
        let fitted = k2_cfs
            .get("fitted")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let online = k2_cfs
            .get("online")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        snap.cfs_connected = fitted || online;
        if let Some(slot) = ["active_slot", "feed_slot", "last_loaded_slot"]
            .into_iter()
            .find_map(|k| {
                k2_cfs
                    .get(k)
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
            })
        {
            snap.active_slot = slot.to_string();
        }
    }

    if let Some(hark) = status.get("hark_cfs_slots").and_then(Value::as_object) {
        if let Some(slots) = hark.get("slots").and_then(Value::as_object) {
            let mut ordered_keys: Vec<String> = ["A", "B", "C", "D", "E"]
                .iter()
                .filter(|k| slots.contains_key(**k))
                .map(|k| (*k).to_string())
                .collect();
            for k in slots.keys() {
                if !ordered_keys.iter().any(|x| x == k) {
                    ordered_keys.push(k.clone());
                }
            }
            for key in ordered_keys {
                let Some(s) = slots.get(&key).and_then(Value::as_object) else {
                    continue;
                };
                let material = s
                    .get("type")
                    .or_else(|| s.get("material"))
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string();
                let color_rgb = s
                    .get("color")
                    .and_then(Value::as_str)
                    .map(parse_hex_rgb)
                    .unwrap_or(0);
                let loaded = s.get("loaded").and_then(Value::as_bool).unwrap_or(false);
                let remaining_pct = s
                    .get("remaining_pct")
                    .and_then(Value::as_u64)
                    .unwrap_or(if loaded { 100 } else { 0 })
                    .min(100) as u8;
                let temp_c = val_f32(s.get("temp_c").or_else(|| {
                    if key.eq_ignore_ascii_case("E") {
                        s.get("nozzle_temp")
                    } else {
                        None
                    }
                }));
                let humidity_pct = s
                    .get("humidity_pct")
                    .and_then(Value::as_u64)
                    .unwrap_or(0)
                    .min(100) as u8;
                snap.cfs_slots.push(CfsSlotInfo {
                    name: key,
                    material,
                    color_rgb,
                    loaded,
                    remaining_pct,
                    temp_c,
                    humidity_pct,
                });
            }
        }
        if snap.active_slot.is_empty() && (!has_k2_cfs || !snap.cfs_connected) {
            if let Some(t0) = hark
                .get("tool_map")
                .and_then(Value::as_object)
                .and_then(|tm| tm.get("T0"))
                .and_then(Value::as_str)
            {
                snap.active_slot = t0.to_string();
            }
        }
    }
}

fn populate_motor_fields(status: &Map<String, Value>, snap: &mut UiSnapshot) {
    let mut axes: BTreeMap<String, MotorHealthInfo> = BTreeMap::new();
    if let Some(bus) = status.get("k2_motor_bus").and_then(Value::as_object) {
        if let Some(motors) = bus.get("motors").and_then(Value::as_object) {
            for (ax, online_val) in motors {
                let entry = axes.entry(ax.clone()).or_insert_with(|| MotorHealthInfo {
                    axis: ax.clone(),
                    ..MotorHealthInfo::default()
                });
                entry.online = online_val.as_bool().unwrap_or(false);
            }
        }
        if let Some(temps) = bus.get("temps").and_then(Value::as_object) {
            for (ax, t_val) in temps {
                let entry = axes.entry(ax.clone()).or_insert_with(|| MotorHealthInfo {
                    axis: ax.clone(),
                    ..MotorHealthInfo::default()
                });
                entry.temp_c = val_f32(Some(t_val));
            }
        }
        if let Some(faults) = bus.get("faults").and_then(Value::as_object) {
            for (ax, f_val) in faults {
                let entry = axes.entry(ax.clone()).or_insert_with(|| MotorHealthInfo {
                    axis: ax.clone(),
                    ..MotorHealthInfo::default()
                });
                entry.fault_code = f_val.as_u64().unwrap_or(if f_val.is_null() { 0 } else { 1 }) as u16;
            }
        }
        if let Some(telem) = bus.get("telemetry").and_then(Value::as_object) {
            for (ax, t_val) in telem {
                if let Some(tobj) = t_val.as_object() {
                    let entry = axes.entry(ax.clone()).or_insert_with(|| MotorHealthInfo {
                        axis: ax.clone(),
                        ..MotorHealthInfo::default()
                    });
                    entry.iq_ma = tobj
                        .get("iq_ma")
                        .or_else(|| tobj.get("iq"))
                        .and_then(Value::as_i64)
                        .unwrap_or(0) as i16;
                    entry.id_ma = tobj
                        .get("id_ma")
                        .or_else(|| tobj.get("id"))
                        .and_then(Value::as_i64)
                        .unwrap_or(0) as i16;
                }
            }
        }
    }

    for ax in ["x", "y", "z", "z1", "e"] {
        let key = format!("temperature_sensor motor_{ax}_mcu");
        if let Some(sensor) = status.get(&key).and_then(Value::as_object) {
            let entry = axes.entry(ax.to_string()).or_insert_with(|| MotorHealthInfo {
                axis: ax.to_string(),
                online: true,
                ..MotorHealthInfo::default()
            });
            if entry.temp_c == 0.0 {
                entry.temp_c = val_f32(sensor.get("temperature"));
            }
        }
    }

    for ax in ["x", "y", "z", "z1", "e"] {
        if let Some(info) = axes.remove(ax) {
            snap.motors.push(info);
        }
    }
    for (_, info) in axes {
        snap.motors.push(info);
    }
}

fn parse_hex_rgb(raw: &str) -> u32 {
    let trimmed = raw.trim().trim_start_matches('#');
    if trimmed.len() >= 6 {
        u32::from_str_radix(&trimmed[..6], 16).unwrap_or(0)
    } else {
        0
    }
}

fn is_safe_ident(raw: &str) -> bool {
    !raw.is_empty()
        && raw.len() <= 64
        && raw
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-' || c == ' ')
        && !raw.contains('\n')
        && !raw.contains('\r')
}

fn val_f32(v: Option<&Value>) -> f32 {
    v.and_then(Value::as_f64).unwrap_or(0.0) as f32
}

fn val_u32(v: Option<&Value>) -> u32 {
    v.and_then(Value::as_u64).unwrap_or(0) as u32
}

fn val_f32x4(v: Option<&Value>) -> [f32; 4] {
    let mut out = [0.0f32; 4];
    if let Some(arr) = v.and_then(Value::as_array) {
        for (i, slot) in out.iter_mut().enumerate() {
            *slot = arr.get(i).and_then(Value::as_f64).unwrap_or(0.0) as f32;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::MoonrakerConfig;
    use crate::klippy::{DirectBackendEvent, DirectKlippyBackend, SubscriptionMap};
    use crate::rpc::AppOptions;
    use crate::RpcResult;
    use std::collections::VecDeque as StdDeque;

    #[test]
    fn wire_primitives_and_error_guards() {
        let mut w = BinWriter::with_capacity(64);
        w.write_u8(0xab);
        w.write_bool(true);
        w.write_bool(false);
        w.write_u16(0x1234);
        w.write_u32(0xdead_beef);
        w.write_u64(0x0102_0304_0506_0708);
        w.write_i16(-1234);
        w.write_i32(-987654);
        w.write_f32(215.5);
        w.write_f64(1234.5678);
        w.write_f32x4([1.0, 2.0, 3.0, 4.0]);
        w.write_str("k2plus");
        w.write_vec(&["a", "b"], |w, s| w.write_str(s));

        let bytes = w.into_vec();
        let mut r = BinReader::new(&bytes);
        assert_eq!(r.read_u8().unwrap(), 0xab);
        assert!(r.read_bool().unwrap());
        assert!(!r.read_bool().unwrap());
        assert_eq!(r.read_u16().unwrap(), 0x1234);
        assert_eq!(r.read_u32().unwrap(), 0xdead_beef);
        assert_eq!(r.read_u64().unwrap(), 0x0102_0304_0506_0708);
        assert_eq!(r.read_i16().unwrap(), -1234);
        assert_eq!(r.read_i32().unwrap(), -987654);
        assert!((r.read_f32().unwrap() - 215.5).abs() < 1e-6);
        assert!((r.read_f64().unwrap() - 1234.5678).abs() < 1e-9);
        assert_eq!(r.read_f32x4().unwrap(), [1.0, 2.0, 3.0, 4.0]);
        assert_eq!(r.read_str().unwrap(), "k2plus");
        assert_eq!(
            r.read_vec(|r| r.read_str()).unwrap(),
            vec!["a".to_string(), "b".to_string()]
        );
        assert_eq!(r.remaining(), 0);

        // Corrupt frame rejections
        assert!(wire::decode_frame_header(b"BAD!12345678").is_err());
        let bad_ver = [b'K', b'2', b'U', b'I', 99, 0, 2, 0, 0, 0, 0, 0];
        assert!(wire::decode_frame_header(&bad_ver).is_err());
        let bad_len = [b'K', b'2', b'U', b'I', 1, 0, 2, 0, 0xff, 0xff, 0xff, 0x01];
        assert!(wire::decode_frame_header(&bad_len).is_err());
        assert!(wire::encode_frame_header(2, 0, wire::MAX_FRAME_LEN + 1).is_err());
        assert!(BinReader::new(&[9]).read_bool().is_err());
        assert!(BinReader::new(&[4, 0, 0, 0, 0xff, 0xff, 0xff, 0xff]).read_str().is_err());
        assert!(UiSnapshot::from_bytes(&[0, 1, 2]).is_err());
    }

    #[test]
    fn snapshot_command_and_reply_roundtrip() {
        let snap = UiSnapshot {
            seq: 42,
            timestamp_s: 1700000001.25,
            klippy_state: "ready".to_string(),
            klippy_state_message: "Printer is ready".to_string(),
            hostname: "k2plus".to_string(),
            printer_model: "Creality K2 Plus".to_string(),
            ip_addresses: vec!["192.168.1.146".to_string()],
            extruder_temp: 220.2,
            extruder_target: 220.0,
            extruder_power: 0.45,
            bed_temp: 60.1,
            bed_target: 60.0,
            bed_power: 0.25,
            has_chamber_heater: true,
            chamber_temp: 42.5,
            chamber_target: 45.0,
            chamber_power: 0.6,
            part_fan: 0.8,
            aux_fan: 0.3,
            exhaust_fan: 0.1,
            chamber_led: 1.0,
            homed_axes: "xyz".to_string(),
            position: [120.0, 140.0, 12.4, 55.0],
            gcode_position: [120.0, 140.0, 12.2, 55.0],
            z_offset: -0.05,
            speed_factor: 1.1,
            extrude_factor: 0.98,
            print_state: PrintState::Printing,
            print_filename: "benchy.gcode".to_string(),
            print_message: "Heating".to_string(),
            display_message: "Layer 14/120".to_string(),
            print_progress: 0.37,
            print_duration_s: 312.0,
            total_duration_s: 400.0,
            filament_used_mm: 1450.5,
            current_layer: 14,
            total_layers: 120,
            filament_detected: true,
            cfs_connected: true,
            active_slot: "E".to_string(),
            cfs_slots: vec![CfsSlotInfo {
                name: "E".to_string(),
                material: "PLA".to_string(),
                color_rgb: 0xffaa00,
                loaded: true,
                remaining_pct: 80,
                temp_c: 24.0,
                humidity_pct: 22,
            }],
            motors: vec![MotorHealthInfo {
                axis: "x".to_string(),
                temp_c: 41.4,
                iq_ma: 420,
                id_ma: 15,
                fault_code: 0,
                online: true,
            }],
            plr_available: false,
            plr_filename: String::new(),
            plr_layer: 0,
            cpu_temp_c: 48.2,
            mem_used_kb: 120_000,
            mem_total_kb: 500_000,
            services: vec![ServiceStatusInfo {
                name: "klipper".to_string(),
                active: true,
            }],
            nozzle_diameter: 0.4,
        };

        let decoded = UiSnapshot::from_bytes(&snap.to_bytes()).unwrap();
        assert_eq!(decoded, snap);

        let commands = [
            UiCommand::Subscribe { active_hz: 4 },
            UiCommand::GetSnapshot,
            UiCommand::EmergencyStop,
            UiCommand::RunGcode {
                script: "G28".to_string(),
            },
            UiCommand::SetHeater {
                heater: "extruder".to_string(),
                target_c: 220.0,
            },
            UiCommand::SetFan {
                fan: "fan".to_string(),
                speed: 0.75,
            },
            UiCommand::SetLed {
                name: "chamber_led".to_string(),
                value: 1.0,
            },
            UiCommand::PrintStart {
                filename: "benchy.gcode".to_string(),
            },
            UiCommand::PrintEdited {
                filename: "benchy.gcode".to_string(),
                disable_bed_mesh: true,
                disable_qgl: false,
                disable_z_tilt: true,
                disable_bed_leveling: false,
                disable_nozzle_clean: true,
                disable_purge_line: false,
                disable_timelapse: true,
            },
            UiCommand::PrintPause,
            UiCommand::PrintResume,
            UiCommand::PrintCancel,
            UiCommand::ListFiles {
                root: "gcodes".to_string(),
            },
            UiCommand::DeleteFile {
                path: "gcodes/old.gcode".to_string(),
            },
            UiCommand::ServiceAction {
                service: "k2cam".to_string(),
                action: "restart".to_string(),
            },
            UiCommand::HostPower {
                action: "reboot".to_string(),
            },
            UiCommand::FirmwareRestart,
            UiCommand::KlipperRestart,
        ];
        for (idx, cmd) in commands.into_iter().enumerate() {
            let env = UiCommandEnvelope {
                req_id: (idx as u32) + 10,
                cmd,
            };
            assert_eq!(
                UiCommandEnvelope::from_bytes(&env.to_bytes()).unwrap(),
                env
            );
        }

        let replies = [
            UiReply::Ok {
                message: "done".to_string(),
            },
            UiReply::Err {
                code: -1,
                message: "boom".to_string(),
            },
            UiReply::Snapshot(snap),
            UiReply::Files(vec![UiFileEntry {
                path: "benchy.gcode".to_string(),
                size_bytes: 12345,
                modified_ts: 1700000000.0,
                estimated_time_s: 1200,
                filament_total_mm: 5500.0,
                layer_count: 150,
                first_layer_bed_temp: 60.0,
                first_layer_extruder_temp: 220.0,
                thumb_rel_path: ".thumbs/benchy-300x300.png".to_string(),
                filament_type: "PLA".to_string(),
                nozzle_diameter: 0.4,
            }]),
        ];
        for (idx, reply) in replies.into_iter().enumerate() {
            let env = UiReplyEnvelope {
                req_id: idx as u32,
                reply,
            };
            assert_eq!(
                UiReplyEnvelope::from_bytes(&env.to_bytes()).unwrap(),
                env
            );
        }
    }

    struct FakeDirectKlippy {
        scripts: Mutex<StdDeque<String>>,
        estop_calls: AtomicUsize,
    }

    impl FakeDirectKlippy {
        fn new() -> Self {
            Self {
                scripts: Mutex::new(StdDeque::new()),
                estop_calls: AtomicUsize::new(0),
            }
        }
    }

    impl DirectKlippyBackend for FakeDirectKlippy {
        fn is_connected(&self) -> bool {
            true
        }
        fn telemetry_seq(&self) -> Option<(u64, u64, f64)> {
            Some((1, 1, 100.0))
        }
        fn register_wakeup(&self) -> std::sync::mpsc::Receiver<()> {
            let (_tx, rx) = std::sync::mpsc::channel();
            rx
        }
        fn drain_events(&self) -> Vec<DirectBackendEvent> {
            Vec::new()
        }
        fn host_info(&self) -> RpcResult<Value> {
            Ok(json!({
                "state": "ready",
                "state_message": "Printer is ready",
                "hostname": "k2plus",
            }))
        }
        fn list_objects(&self) -> RpcResult<Vec<String>> {
            Ok(vec![
                "extruder".into(),
                "heater_bed".into(),
                "heater_generic chamber_heater".into(),
                "fan".into(),
                "fan_generic auxiliary_fan".into(),
                "output_pin chamber_led".into(),
                "toolhead".into(),
                "gcode_move".into(),
                "print_stats".into(),
                "virtual_sdcard".into(),
                "display_status".into(),
                "filament_switch_sensor filament_sensor".into(),
                "hark_cfs_slots".into(),
                "k2_cfs".into(),
                "k2_motor_bus".into(),
                "hark_plr".into(),
            ])
        }
        fn gcode_help(&self) -> RpcResult<Value> {
            Ok(json!({}))
        }
        fn list_endpoints(&self) -> RpcResult<Vec<String>> {
            Ok(vec![])
        }
        fn query_objects(&self, _req: &SubscriptionMap) -> RpcResult<(f64, Map<String, Value>)> {
            let val = json!({
                "extruder": { "temperature": 215.5, "target": 220.0, "power": 0.5 },
                "heater_bed": { "temperature": 60.0, "target": 60.0, "power": 0.1 },
                "heater_generic chamber_heater": { "temperature": 40.0, "target": 45.0, "power": 0.4 },
                "fan": { "speed": 0.75 },
                "fan_generic auxiliary_fan": { "speed": 0.25 },
                "output_pin chamber_led": { "value": 1.0 },
                "toolhead": { "homed_axes": "xyz", "position": [10.0, 20.0, 0.4, 0.0] },
                "gcode_move": { "gcode_position": [10.0, 20.0, 0.4, 0.0], "homing_origin": [0.0, 0.0, -0.04, 0.0], "speed_factor": 1.0, "extrude_factor": 1.0 },
                "print_stats": { "state": "standby", "filename": "", "message": "", "print_duration": 0.0, "total_duration": 0.0, "filament_used": 0.0 },
                "virtual_sdcard": { "progress": 0.0 },
                "display_status": { "message": "Ready", "progress": 0.0 },
                "filament_switch_sensor filament_sensor": { "filament_detected": true },
                "hark_cfs_slots": {
                    "slots": {
                        "A": { "loaded": false, "type": "", "color": "" },
                        "E": { "loaded": true, "type": "PLA", "color": "FFFFFF" }
                    },
                    "tool_map": { "T0": "E" }
                },
                "k2_cfs": { "fitted": false, "online": false, "feed_slot": null, "last_loaded_slot": null },
                "k2_motor_bus": { "motors": { "x": true, "y": true, "z": true, "z1": true, "e": true }, "temps": { "x": 41.2, "y": 44.0, "z": 38.0, "z1": 35.0, "e": 31.0 }, "faults": {}, "telemetry": { "x": { "iq_ma": 300, "id_ma": 10 } } },
                "hark_plr": { "available": false, "checkpoints": 0, "filename": "" }
            });
            Ok((100.0, val.as_object().unwrap().clone()))
        }
        fn emergency_stop(&self) -> RpcResult<Value> {
            self.estop_calls.fetch_add(1, Ordering::SeqCst);
            Ok(json!("ok"))
        }
        fn restart(&self) -> RpcResult<Value> {
            Ok(json!("ok"))
        }
        fn firmware_restart(&self) -> RpcResult<Value> {
            Ok(json!("ok"))
        }
        fn gcode_script(&self, script: &str) -> RpcResult<Value> {
            self.scripts.lock().unwrap().push_back(script.to_string());
            Ok(json!("ok"))
        }
        fn pause(&self) -> RpcResult<Value> {
            Ok(json!("ok"))
        }
        fn resume(&self) -> RpcResult<Value> {
            Ok(json!("ok"))
        }
        fn cancel(&self) -> RpcResult<Value> {
            Ok(json!("ok"))
        }
        fn call_endpoint(&self, _method: &str, _params: Value) -> RpcResult<Value> {
            Ok(json!({}))
        }
    }

    #[test]
    fn ui_ipc_server_live_router_roundtrip_and_subscribe_push() {
        let tmp = std::env::temp_dir().join(format!(
            "k2raker-ui-ipc-test-{}-{}",
            std::process::id(),
            fastrand::u64(..)
        ));
        let shim_dir = tmp.join("shim");
        let gcodes_dir = tmp.join("gcodes");
        fs::create_dir_all(&shim_dir).unwrap();
        fs::create_dir_all(gcodes_dir.join(".thumbs")).unwrap();
        fs::write(shim_dir.join("klipper.running"), b"").unwrap();
        fs::write(shim_dir.join("moonraker.running"), b"").unwrap();
        let png_1x1 = "iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR42mNk+M9QDwADhgGAWjR9awAAAABJRU5ErkJggg==";
        fs::write(
            gcodes_dir.join("cube.gcode"),
            format!(
                "; generated by OrcaSlicer 2.2.0 on 2026-12-10 at 10:00:00\n\
                 ; thumbnail begin 32x32 {len}\n\
                 ; {png_1x1}\n\
                 ; thumbnail end\n\
                 ; estimated printing time (normal mode) = 2m 5s\n\
                 ; filament used [mm] = 1234.5\n\
                 ; total layer number: 12\n\
                 BED_MESH_CALIBRATE\n\
                 LINE_PURGE\n\
                 G1 X10 Y10 E0.5\n",
                len = png_1x1.len(),
            ),
        )
        .unwrap();
        fs::write(gcodes_dir.join(".thumbs/cube-300x300.png"), b"\x89PNG\r\n\x1a\n").unwrap();

        let fake_klippy = Arc::new(FakeDirectKlippy::new());
        let sock_path = tmp.join("k2raker-ui.sock");

        let mut cfg = MoonrakerConfig::default();
        cfg.server.klippy_uds_address = tmp.join("unused.sock");
        let mut opts = AppOptions::for_test(tmp.clone(), cfg);
        opts.shim_state_dir = Some(shim_dir);
        opts.direct_klippy = Some(fake_klippy.clone());
        opts.ui_ipc_socket = Some(sock_path.clone());

        let router = AppRouter::new(opts).unwrap();
        let ready_deadline = Instant::now() + Duration::from_secs(3);
        while router.klippy.klippy_state() != KlippyState::Ready && Instant::now() < ready_deadline
        {
            thread::sleep(Duration::from_millis(10));
        }
        assert_eq!(router.klippy.klippy_state(), KlippyState::Ready);

        // Connect binary UI client over UDS
        let mut cli = UnixStream::connect(&sock_path).unwrap();
        cli.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
        let (msg_type, hello) = wire::read_frame(&mut cli).unwrap();
        assert_eq!(msg_type, wire::MSG_SERVER_HELLO);
        assert_eq!(u16::from_le_bytes([hello[0], hello[1]]), wire::PROTOCOL_VERSION);

        // Ping / Pong
        wire::write_frame(&mut cli, wire::MSG_PING, b"ping1").unwrap();
        let (pt, pp) = wire::read_frame(&mut cli).unwrap();
        assert_eq!(pt, wire::MSG_PONG);
        assert_eq!(pp, b"ping1");

        // Subscribe at 5 Hz -> expects Reply + immediate Snapshot
        let sub = UiCommandEnvelope {
            req_id: 1,
            cmd: UiCommand::Subscribe { active_hz: 5 },
        };
        wire::write_frame(&mut cli, wire::MSG_COMMAND, &sub.to_bytes()).unwrap();
        let (rt, rp) = wire::read_frame(&mut cli).unwrap();
        assert_eq!(rt, wire::MSG_COMMAND_REPLY);
        assert_eq!(UiReplyEnvelope::from_bytes(&rp).unwrap().req_id, 1);

        let (st, sp) = wire::read_frame(&mut cli).unwrap();
        assert_eq!(st, wire::MSG_SNAPSHOT);
        let snap = UiSnapshot::from_bytes(&sp).unwrap();
        assert_eq!(snap.klippy_state, "ready");
        assert!((snap.extruder_temp - 215.5).abs() < 0.01);
        assert_eq!(snap.active_slot, "E");
        assert_eq!(snap.motors.len(), 5);
        assert_eq!(snap.motors[0].iq_ma, 300);

        // Helper closure to send command & skip any async snapshot frames before CommandReply
        let send_cmd = |cli: &mut UnixStream, req_id: u32, cmd: UiCommand| -> UiReply {
            let env = UiCommandEnvelope { req_id, cmd };
            wire::write_frame(cli, wire::MSG_COMMAND, &env.to_bytes()).unwrap();
            loop {
                let (mt, pl) = wire::read_frame(cli).unwrap();
                if mt == wire::MSG_COMMAND_REPLY {
                    let rep = UiReplyEnvelope::from_bytes(&pl).unwrap();
                    assert_eq!(rep.req_id, req_id);
                    return rep.reply;
                }
            }
        };

        // ListFiles + metadata + thumbnail discovery (both embedded and on-disk fallback)
        fs::write(
            gcodes_dir.join("diskthumb.gcode"),
            "; minimal gcode without embedded thumb\nG28\n",
        )
        .unwrap();
        fs::write(
            gcodes_dir.join(".thumbs/diskthumb-300x300.png"),
            b"\x89PNG\r\n\x1a\n",
        )
        .unwrap();

        match send_cmd(
            &mut cli,
            2,
            UiCommand::ListFiles {
                root: "gcodes".to_string(),
            },
        ) {
            UiReply::Files(files) => {
                assert_eq!(files.len(), 2);
                let cube = files.iter().find(|f| f.path == "cube.gcode").unwrap();
                assert_eq!(cube.estimated_time_s, 125);
                assert_eq!(cube.layer_count, 12);
                assert_eq!(cube.thumb_rel_path, ".thumbs/cube-32x32.png");

                let dt = files.iter().find(|f| f.path == "diskthumb.gcode").unwrap();
                assert_eq!(dt.thumb_rel_path, ".thumbs/diskthumb-300x300.png");
            }
            other => panic!("expected Files, got {other:?}"),
        }

        // SetHeater, SetFan, SetLed, PrintEdited, EmergencyStop, ServiceAction
        assert!(matches!(
            send_cmd(
                &mut cli,
                3,
                UiCommand::SetHeater {
                    heater: "extruder".to_string(),
                    target_c: 210.0,
                },
            ),
            UiReply::Ok { .. }
        ));
        assert!(matches!(
            send_cmd(
                &mut cli,
                4,
                UiCommand::SetFan {
                    fan: "fan".to_string(),
                    speed: 0.5,
                },
            ),
            UiReply::Ok { .. }
        ));
        assert!(matches!(
            send_cmd(
                &mut cli,
                5,
                UiCommand::SetLed {
                    name: "chamber_led".to_string(),
                    value: 0.8,
                },
            ),
            UiReply::Ok { .. }
        ));
        assert!(matches!(
            send_cmd(
                &mut cli,
                6,
                UiCommand::PrintEdited {
                    filename: "cube.gcode".to_string(),
                    disable_bed_mesh: true,
                    disable_qgl: false,
                    disable_z_tilt: false,
                    disable_bed_leveling: false,
                    disable_nozzle_clean: false,
                    disable_purge_line: true,
                    disable_timelapse: false,
                },
            ),
            UiReply::Ok { .. }
        ));
        assert!(matches!(
            send_cmd(&mut cli, 7, UiCommand::EmergencyStop),
            UiReply::Ok { .. }
        ));
        assert_eq!(fake_klippy.estop_calls.load(Ordering::SeqCst), 1);

        let scripts: Vec<String> = fake_klippy.scripts.lock().unwrap().iter().cloned().collect();
        assert!(scripts
            .iter()
            .any(|s| s.contains("SET_HEATER_TEMPERATURE HEATER=extruder TARGET=210.0")));
        assert!(scripts.iter().any(|s| s == "M106 S128"));
        assert!(scripts
            .iter()
            .any(|s| s == "SET_PIN PIN=chamber_led VALUE=0.800"));
        assert!(scripts
            .iter()
            .any(|s| s.contains("SDCARD_PRINT_FILE FILENAME=\".helix_print/full/cube.gcode\"")));

        drop(cli);
        router.shutdown();
        assert!(!sock_path.exists());
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn frame_accumulator_and_ui_backend_remaining_commands_and_guards() {
        // Chunked FrameAccumulator test across partial headers & payloads
        let mut acc = wire::FrameAccumulator::new();
        let snap = UiSnapshot::default();
        let snap_bytes = snap.to_bytes();
        let hdr = wire::encode_frame_header(wire::MSG_SNAPSHOT, 0, snap_bytes.len()).unwrap();
        let mut stream_bytes = Vec::new();
        stream_bytes.extend_from_slice(&hdr);
        stream_bytes.extend_from_slice(&snap_bytes);
        for chunk in stream_bytes.chunks(7) {
            acc.push(chunk);
        }
        let (mt, pl) = acc.next_frame().unwrap().unwrap();
        assert_eq!(mt, wire::MSG_SNAPSHOT);
        assert_eq!(UiSnapshot::from_bytes(&pl).unwrap(), snap);
        assert!(acc.next_frame().unwrap().is_none());

        // Sensor fallbacks (`temperature_sensor chamber_temperature` + `motor_x_mcu`)
        let mut status_map = Map::new();
        status_map.insert(
            "temperature_sensor chamber_temperature".into(),
            json!({ "temperature": 38.4 }),
        );
        status_map.insert(
            "temperature_sensor motor_x_mcu".into(),
            json!({ "temperature": 42.1 }),
        );
        let mut snap2 = UiSnapshot::default();
        populate_cfs_fields(&status_map, &mut snap2);
        populate_motor_fields(&status_map, &mut snap2);
        assert_eq!(snap2.motors.len(), 1);
        assert!((snap2.motors[0].temp_c - 42.1).abs() < 0.01);

        // Exercise remaining UiBackend commands and error validation
        let tmp = std::env::temp_dir().join(format!(
            "k2raker-ui-extra-{}-{}",
            std::process::id(),
            fastrand::u64(..)
        ));
        let shim_dir = tmp.join("shim");
        let gcodes_dir = tmp.join("gcodes");
        fs::create_dir_all(&shim_dir).unwrap();
        fs::create_dir_all(&gcodes_dir).unwrap();
        fs::write(shim_dir.join("klipper.running"), b"").unwrap();
        fs::write(shim_dir.join("moonraker.running"), b"").unwrap();
        fs::write(shim_dir.join("k2cam.running"), b"").unwrap();
        fs::write(gcodes_dir.join("todelete.gcode"), b"G28\n").unwrap();

        let fake_klippy = Arc::new(FakeDirectKlippy::new());
        let mut cfg = MoonrakerConfig::default();
        cfg.server.klippy_uds_address = tmp.join("unused.sock");
        let mut opts = AppOptions::for_test(tmp.clone(), cfg);
        opts.shim_state_dir = Some(shim_dir);
        opts.direct_klippy = Some(fake_klippy.clone());

        let router = AppRouter::new(opts).unwrap();
        let ready_deadline = Instant::now() + Duration::from_secs(3);
        while router.klippy.klippy_state() != KlippyState::Ready && Instant::now() < ready_deadline
        {
            thread::sleep(Duration::from_millis(10));
        }

        let backend = AppRouterUiBackend::new(Arc::downgrade(&router));
        assert!(matches!(backend.handle_command(UiCommand::GetSnapshot), UiReply::Snapshot(_)));
        assert!(matches!(
            backend.handle_command(UiCommand::SetHeater {
                heater: "bad\nheater".into(),
                target_c: 100.0
            }),
            UiReply::Err { code: 400, .. }
        ));
        assert!(matches!(
            backend.handle_command(UiCommand::SetFan {
                fan: "bad\nfan".into(),
                speed: 0.5
            }),
            UiReply::Err { code: 400, .. }
        ));
        assert!(matches!(
            backend.handle_command(UiCommand::SetLed {
                name: "bad\nled".into(),
                value: 1.0
            }),
            UiReply::Err { code: 400, .. }
        ));
        assert!(matches!(
            backend.handle_command(UiCommand::RunGcode {
                script: "G28".into()
            }),
            UiReply::Ok { .. }
        ));
        assert!(matches!(
            backend.handle_command(UiCommand::PrintStart {
                filename: "todelete.gcode".into()
            }),
            UiReply::Ok { .. }
        ));
        assert!(matches!(
            backend.handle_command(UiCommand::PrintEdited {
                filename: "todelete.gcode".into(),
                disable_bed_mesh: false,
                disable_qgl: false,
                disable_z_tilt: false,
                disable_bed_leveling: false,
                disable_nozzle_clean: false,
                disable_purge_line: false,
                disable_timelapse: false,
            }),
            UiReply::Ok { .. }
        ));
        assert!(matches!(backend.handle_command(UiCommand::PrintPause), UiReply::Ok { .. }));
        assert!(matches!(backend.handle_command(UiCommand::PrintResume), UiReply::Ok { .. }));
        assert!(matches!(backend.handle_command(UiCommand::PrintCancel), UiReply::Ok { .. }));
        assert!(matches!(
            backend.handle_command(UiCommand::ServiceAction {
                service: "k2cam".into(),
                action: "restart".into()
            }),
            UiReply::Ok { .. }
        ));
        assert!(matches!(
            backend.handle_command(UiCommand::HostPower {
                action: "reboot".into()
            }),
            UiReply::Ok { .. }
        ));
        assert!(matches!(
            backend.handle_command(UiCommand::DeleteFile {
                path: "gcodes/todelete.gcode".into()
            }),
            UiReply::Ok { .. }
        ));
        assert!(matches!(backend.handle_command(UiCommand::KlipperRestart), UiReply::Ok { .. }));
        assert!(matches!(backend.handle_command(UiCommand::FirmwareRestart), UiReply::Ok { .. }));

        router.shutdown();
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn slow_command_does_not_block_snapshots_or_emergency_stop() {
        struct SlowGcodeBackend {
            release_gcode: Arc<AtomicBool>,
            gcode_entered: Arc<AtomicBool>,
            estop_called: Arc<AtomicBool>,
        }
        impl UiIpcBackend for SlowGcodeBackend {
            fn snapshot(&self, seq: u64) -> UiSnapshot {
                UiSnapshot {
                    seq,
                    klippy_state: if self.estop_called.load(Ordering::SeqCst) {
                        "shutdown".to_string()
                    } else {
                        "ready".to_string()
                    },
                    ..UiSnapshot::default()
                }
            }

            fn handle_command(&self, cmd: UiCommand) -> UiReply {
                match cmd {
                    UiCommand::EmergencyStop => {
                        self.estop_called.store(true, Ordering::SeqCst);
                        UiReply::Ok {
                            message: "estop".to_string(),
                        }
                    }
                    UiCommand::RunGcode { script } => {
                        self.gcode_entered.store(true, Ordering::SeqCst);
                        let deadline = Instant::now() + Duration::from_secs(3);
                        while !self.release_gcode.load(Ordering::SeqCst)
                            && Instant::now() < deadline
                        {
                            thread::sleep(Duration::from_millis(5));
                        }
                        UiReply::Ok { message: script }
                    }
                    _ => UiReply::Ok {
                        message: "ok".to_string(),
                    },
                }
            }
        }

        let tmp = std::env::temp_dir().join(format!(
            "k2raker-ui-async-{}-{}",
            std::process::id(),
            fastrand::u64(..)
        ));
        fs::create_dir_all(&tmp).unwrap();
        let sock = tmp.join("ui.sock");
        let release = Arc::new(AtomicBool::new(false));
        let entered = Arc::new(AtomicBool::new(false));
        let estop_called = Arc::new(AtomicBool::new(false));
        let backend: Arc<dyn UiIpcBackend> = Arc::new(SlowGcodeBackend {
            release_gcode: release.clone(),
            gcode_entered: entered.clone(),
            estop_called: estop_called.clone(),
        });

        let srv = UiIpcServer::start(sock.clone(), backend).unwrap();
        let mut cli = UnixStream::connect(&sock).unwrap();
        cli.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
        assert_eq!(wire::read_frame(&mut cli).unwrap().0, wire::MSG_SERVER_HELLO);

        // Subscribe at 10 Hz -> snapshots must keep flowing while RunGcode blocks
        let sub = UiCommandEnvelope {
            req_id: 1,
            cmd: UiCommand::Subscribe { active_hz: 10 },
        };
        wire::write_frame(&mut cli, wire::MSG_COMMAND, &sub.to_bytes()).unwrap();
        assert_eq!(wire::read_frame(&mut cli).unwrap().0, wire::MSG_COMMAND_REPLY);
        assert_eq!(wire::read_frame(&mut cli).unwrap().0, wire::MSG_SNAPSHOT);

        // Start a blocked RunGcode (req_id = 10)
        let slow = UiCommandEnvelope {
            req_id: 10,
            cmd: UiCommand::RunGcode {
                script: "BED_MESH_CALIBRATE".to_string(),
            },
        };
        wire::write_frame(&mut cli, wire::MSG_COMMAND, &slow.to_bytes()).unwrap();
        let wait_enter = Instant::now() + Duration::from_secs(2);
        while !entered.load(Ordering::SeqCst) && Instant::now() < wait_enter {
            thread::sleep(Duration::from_millis(5));
        }
        assert!(entered.load(Ordering::SeqCst));

        // Confirm >=2 snapshots arrive while RunGcode is still blocked
        let mut snaps_during_gcode = 0usize;
        let snap_deadline = Instant::now() + Duration::from_millis(450);
        while snaps_during_gcode < 2 && Instant::now() < snap_deadline {
            let (mt, _) = wire::read_frame(&mut cli).unwrap();
            if mt == wire::MSG_SNAPSHOT {
                snaps_during_gcode += 1;
            } else if mt == wire::MSG_COMMAND_REPLY {
                panic!("slow RunGcode returned early before gate opened");
            }
        }
        assert!(snaps_during_gcode >= 2);

        // Fire EmergencyStop (req_id = 20) while RunGcode is STILL blocked -> arrives immediately!
        let estop = UiCommandEnvelope {
            req_id: 20,
            cmd: UiCommand::EmergencyStop,
        };
        wire::write_frame(&mut cli, wire::MSG_COMMAND, &estop.to_bytes()).unwrap();
        loop {
            let (mt, pl) = wire::read_frame(&mut cli).unwrap();
            if mt == wire::MSG_COMMAND_REPLY {
                let rep = UiReplyEnvelope::from_bytes(&pl).unwrap();
                assert_eq!(rep.req_id, 20);
                break;
            }
        }
        assert!(estop_called.load(Ordering::SeqCst));

        // Saturate MAX_IN_FLIGHT = 8 (req_id 10 is already in flight -> 7 more slow, 9th returns 429)
        for id in 30..37 {
            let env = UiCommandEnvelope {
                req_id: id,
                cmd: UiCommand::RunGcode {
                    script: format!("SLOW_{id}"),
                },
            };
            wire::write_frame(&mut cli, wire::MSG_COMMAND, &env.to_bytes()).unwrap();
        }
        thread::sleep(Duration::from_millis(30));
        let over = UiCommandEnvelope {
            req_id: 99,
            cmd: UiCommand::RunGcode {
                script: "OVER_LIMIT".to_string(),
            },
        };
        wire::write_frame(&mut cli, wire::MSG_COMMAND, &over.to_bytes()).unwrap();
        let mut saw_429 = false;
        while !saw_429 {
            let (mt, pl) = wire::read_frame(&mut cli).unwrap();
            if mt == wire::MSG_COMMAND_REPLY {
                let rep = UiReplyEnvelope::from_bytes(&pl).unwrap();
                if rep.req_id == 99 {
                    assert!(matches!(rep.reply, UiReply::Err { code: 429, .. }));
                    saw_429 = true;
                }
            }
        }

        // Release blocked RunGcode workers & drain all 8 in-flight worker replies
        // (req_id 10 + 30..=36) before unsubscribing so none remain in the socket buffer.
        release.store(true, Ordering::SeqCst);
        let mut remaining: std::collections::HashSet<u32> =
            [10, 30, 31, 32, 33, 34, 35, 36].into_iter().collect();
        let finish_deadline = Instant::now() + Duration::from_secs(2);
        while !remaining.is_empty() && Instant::now() < finish_deadline {
            let (mt, pl) = wire::read_frame(&mut cli).unwrap();
            if mt == wire::MSG_COMMAND_REPLY {
                let rep = UiReplyEnvelope::from_bytes(&pl).unwrap();
                remaining.remove(&rep.req_id);
            }
        }
        assert!(
            remaining.is_empty(),
            "undrained worker replies: {:?}",
            remaining
        );

        // Unsubscribing with active_hz=0 halts snapshot pushes cleanly
        let unsub = UiCommandEnvelope {
            req_id: 100,
            cmd: UiCommand::Subscribe { active_hz: 0 },
        };
        wire::write_frame(&mut cli, wire::MSG_COMMAND, &unsub.to_bytes()).unwrap();
        loop {
            let (mt, pl) = wire::read_frame(&mut cli).unwrap();
            if mt == wire::MSG_COMMAND_REPLY {
                let rep = UiReplyEnvelope::from_bytes(&pl).unwrap();
                if rep.req_id == 100 {
                    assert!(matches!(rep.reply, UiReply::Ok { ref message } if message == "unsubscribed"));
                    break;
                }
            }
        }
        cli.set_read_timeout(Some(Duration::from_millis(180))).unwrap();
        match wire::read_frame(&mut cli) {
            Err(err) => assert!(matches!(
                err.kind(),
                ErrorKind::WouldBlock | ErrorKind::TimedOut
            )),
            Ok((mt, pl)) => panic!(
                "unexpected frame after unsubscribe: msg_type={mt} len={}",
                pl.len()
            ),
        }

        drop(cli);
        srv.stop();
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn populate_cfs_fields_handles_rear_spool_and_cfs_active_slot() {
        // (a) Rear spool (cfs_fitted: false, online: false, active_slot: "") + tool_map.T0 = "E"
        let mut status = Map::new();
        status.insert(
            "k2_cfs".into(),
            json!({ "fitted": false, "online": false, "active_slot": "" }),
        );
        status.insert(
            "hark_cfs_slots".into(),
            json!({
                "slots": {
                    "A": { "loaded": false },
                    "E": { "loaded": true, "type": "PLA", "color": "FFFFFF" }
                },
                "tool_map": { "T0": "E" }
            }),
        );
        let mut snap = UiSnapshot::default();
        populate_cfs_fields(&status, &mut snap);
        assert!(!snap.cfs_connected);
        assert_eq!(snap.active_slot, "E");

        // (b) CFS-fitted with active_slot = "B"
        let mut status = Map::new();
        status.insert(
            "k2_cfs".into(),
            json!({ "fitted": true, "online": true, "active_slot": "B" }),
        );
        status.insert(
            "hark_cfs_slots".into(),
            json!({ "slots": {}, "tool_map": { "T0": "A" } }),
        );
        let mut snap = UiSnapshot::default();
        populate_cfs_fields(&status, &mut snap);
        assert!(snap.cfs_connected);
        assert_eq!(snap.active_slot, "B");

        // (c) CFS-fitted with unloaded CFS (active_slot == "", feed_slot == "") must stay ""
        // instead of falsely claiming tool_map.T0 = "A"
        let mut status = Map::new();
        status.insert(
            "k2_cfs".into(),
            json!({ "fitted": true, "online": true, "active_slot": "", "feed_slot": "" }),
        );
        status.insert(
            "hark_cfs_slots".into(),
            json!({ "slots": {}, "tool_map": { "T0": "A" } }),
        );
        let mut snap = UiSnapshot::default();
        populate_cfs_fields(&status, &mut snap);
        assert!(snap.cfs_connected);
        assert_eq!(snap.active_slot, "");

        // (d) feed_slot / last_loaded_slot fallback when active_slot is empty or absent
        let mut status_feed = Map::new();
        status_feed.insert(
            "k2_cfs".into(),
            json!({ "fitted": true, "online": false, "active_slot": "", "feed_slot": "C", "last_loaded_slot": "D" }),
        );
        let mut snap_feed = UiSnapshot::default();
        populate_cfs_fields(&status_feed, &mut snap_feed);
        assert!(snap_feed.cfs_connected);
        assert_eq!(snap_feed.active_slot, "C");

        let mut status_last = Map::new();
        status_last.insert(
            "k2_cfs".into(),
            json!({ "fitted": true, "online": true, "active_slot": "", "feed_slot": "", "last_loaded_slot": "D" }),
        );
        let mut snap_last = UiSnapshot::default();
        populate_cfs_fields(&status_last, &mut snap_last);
        assert_eq!(snap_last.active_slot, "D");

        // (e) hark_cfs_slots only (no k2_cfs) uses tool_map.T0
        let mut status_only_hark = Map::new();
        status_only_hark.insert(
            "hark_cfs_slots".into(),
            json!({ "slots": {}, "tool_map": { "T0": "E" } }),
        );
        let mut snap_hark = UiSnapshot::default();
        populate_cfs_fields(&status_only_hark, &mut snap_hark);
        assert_eq!(snap_hark.active_slot, "E");
    }

    #[test]
    fn ui_backend_filament_error_and_print_lifecycle() {
        struct ErroringDirectKlippy {
            inner: FakeDirectKlippy,
            paused: AtomicBool,
            cancelled: AtomicBool,
        }
        impl DirectKlippyBackend for ErroringDirectKlippy {
            fn is_connected(&self) -> bool {
                self.inner.is_connected()
            }
            fn telemetry_seq(&self) -> Option<(u64, u64, f64)> {
                self.inner.telemetry_seq()
            }
            fn register_wakeup(&self) -> std::sync::mpsc::Receiver<()> {
                self.inner.register_wakeup()
            }
            fn drain_events(&self) -> Vec<DirectBackendEvent> {
                self.inner.drain_events()
            }
            fn host_info(&self) -> RpcResult<Value> {
                self.inner.host_info()
            }
            fn list_objects(&self) -> RpcResult<Vec<String>> {
                self.inner.list_objects()
            }
            fn gcode_help(&self) -> RpcResult<Value> {
                self.inner.gcode_help()
            }
            fn list_endpoints(&self) -> RpcResult<Vec<String>> {
                self.inner.list_endpoints()
            }
            fn query_objects(&self, req: &SubscriptionMap) -> RpcResult<(f64, Map<String, Value>)> {
                self.inner.query_objects(req)
            }
            fn emergency_stop(&self) -> RpcResult<Value> {
                self.inner.emergency_stop()
            }
            fn restart(&self) -> RpcResult<Value> {
                self.inner.restart()
            }
            fn firmware_restart(&self) -> RpcResult<Value> {
                self.inner.firmware_restart()
            }
            fn gcode_script(&self, script: &str) -> RpcResult<Value> {
                if script == "LOAD_FILAMENT SLOT=E" {
                    return Err(RpcError::new(
                        400,
                        400,
                        "Push the filament in from the rear spool holder until it stops at the extruder, then run LOAD_FILAMENT again",
                    ));
                }
                self.inner.gcode_script(script)
            }
            fn pause(&self) -> RpcResult<Value> {
                self.paused.store(true, Ordering::SeqCst);
                Ok(json!("ok"))
            }
            fn resume(&self) -> RpcResult<Value> {
                self.paused.store(false, Ordering::SeqCst);
                Ok(json!("ok"))
            }
            fn cancel(&self) -> RpcResult<Value> {
                self.cancelled.store(true, Ordering::SeqCst);
                Ok(json!("ok"))
            }
            fn call_endpoint(&self, method: &str, params: Value) -> RpcResult<Value> {
                self.inner.call_endpoint(method, params)
            }
        }

        let tmp = std::env::temp_dir().join(format!(
            "k2raker-ui-lifecycle-{}-{}",
            std::process::id(),
            fastrand::u64(..)
        ));
        let shim_dir = tmp.join("shim");
        let gcodes_dir = tmp.join("gcodes");
        fs::create_dir_all(&shim_dir).unwrap();
        fs::create_dir_all(&gcodes_dir).unwrap();
        fs::write(shim_dir.join("klipper.running"), b"").unwrap();
        fs::write(shim_dir.join("moonraker.running"), b"").unwrap();
        fs::write(gcodes_dir.join("Bench Test 1.gcode"), b"G28\n").unwrap();

        let klippy = Arc::new(ErroringDirectKlippy {
            inner: FakeDirectKlippy::new(),
            paused: AtomicBool::new(false),
            cancelled: AtomicBool::new(false),
        });
        let sock_path = tmp.join("k2raker-ui.sock");
        let mut cfg = MoonrakerConfig::default();
        cfg.server.klippy_uds_address = tmp.join("unused.sock");
        let mut opts = AppOptions::for_test(tmp.clone(), cfg);
        opts.shim_state_dir = Some(shim_dir);
        opts.direct_klippy = Some(klippy.clone());
        opts.ui_ipc_socket = Some(sock_path.clone());

        let router = AppRouter::new(opts).unwrap();
        let ready_deadline = Instant::now() + Duration::from_secs(3);
        while router.klippy.klippy_state() != KlippyState::Ready && Instant::now() < ready_deadline
        {
            thread::sleep(Duration::from_millis(10));
        }

        let mut cli = UnixStream::connect(&sock_path).unwrap();
        cli.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
        assert_eq!(wire::read_frame(&mut cli).unwrap().0, wire::MSG_SERVER_HELLO);

        let send_cmd = |cli: &mut UnixStream, req_id: u32, cmd: UiCommand| -> UiReply {
            let env = UiCommandEnvelope { req_id, cmd };
            wire::write_frame(cli, wire::MSG_COMMAND, &env.to_bytes()).unwrap();
            loop {
                let (mt, pl) = wire::read_frame(cli).unwrap();
                if mt == wire::MSG_COMMAND_REPLY {
                    let rep = UiReplyEnvelope::from_bytes(&pl).unwrap();
                    assert_eq!(rep.req_id, req_id);
                    return rep.reply;
                }
            }
        };

        // Long Klipper error guidance message arrives verbatim over binary UDS
        match send_cmd(
            &mut cli,
            1,
            UiCommand::RunGcode {
                script: "LOAD_FILAMENT SLOT=E".into(),
            },
        ) {
            UiReply::Err { message, .. } => {
                assert!(message.contains("Push the filament in from the rear spool holder"));
                assert!(message.contains("run LOAD_FILAMENT again"));
            }
            other => panic!("expected Err, got {other:?}"),
        }

        // PrintStart with spaces, Pause, Resume, Cancel, DeleteFile
        assert!(matches!(
            send_cmd(
                &mut cli,
                2,
                UiCommand::PrintStart {
                    filename: "Bench Test 1.gcode".into(),
                }
            ),
            UiReply::Ok { .. }
        ));
        assert!(matches!(send_cmd(&mut cli, 3, UiCommand::PrintPause), UiReply::Ok { .. }));
        assert!(klippy.paused.load(Ordering::SeqCst));
        assert!(matches!(send_cmd(&mut cli, 4, UiCommand::PrintResume), UiReply::Ok { .. }));
        assert!(!klippy.paused.load(Ordering::SeqCst));
        assert!(matches!(send_cmd(&mut cli, 5, UiCommand::PrintCancel), UiReply::Ok { .. }));
        assert!(klippy.cancelled.load(Ordering::SeqCst));
        assert!(matches!(
            send_cmd(
                &mut cli,
                6,
                UiCommand::DeleteFile {
                    path: "gcodes/Bench Test 1.gcode".into(),
                }
            ),
            UiReply::Ok { .. }
        ));
        assert!(!gcodes_dir.join("Bench Test 1.gcode").exists());

        let scripts: Vec<String> = klippy.inner.scripts.lock().unwrap().iter().cloned().collect();
        assert!(scripts
            .iter()
            .any(|s| s == "SDCARD_PRINT_FILE FILENAME=\"Bench Test 1.gcode\""));

        drop(cli);
        router.shutdown();
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn material_mismatch_detection_mainsail_prompt_and_orca_upload_guard() {
        // 1. Polymer-family normalization & compatibility rules
        assert_eq!(canonical_material_family("Creality Generic PLA @K2-all"), "PLA");
        assert_eq!(canonical_material_family("Hyper PLA"), "PLA");
        assert_eq!(canonical_material_family("PLA-CF"), "PLA");
        assert_eq!(canonical_material_family("Generic PETG-HF"), "PETG");
        assert_eq!(canonical_material_family("PET-CF"), "PET");
        assert_eq!(canonical_material_family("PA6-CF"), "PA");
        assert_eq!(canonical_material_family("Nylon"), "PA");
        assert_eq!(canonical_material_family("PLATE"), "PLATE");
        assert!(materials_compatible("PLA-CF", "Generic PLA"));
        assert!(materials_compatible("PETG-HF", "PETG"));
        assert!(!materials_compatible("PLA", "PETG"));
        assert!(!materials_compatible("PETG", "ABS"));
        assert!(!materials_compatible("PET-CF", "PETG"));
        assert_eq!(parse_slicer_material_list("PLA;PETG"), vec!["PLA", "PETG"]);

        // 2. Live AppRouter pre-print mismatch check: Slot E has PLA in FakeDirectKlippy!
        let tmp = std::env::temp_dir().join(format!("k2raker-mm-test-{}", fastrand::u64(..)));
        let gcodes_dir = tmp.join("gcodes");
        fs::create_dir_all(&gcodes_dir).unwrap();
        let petg_gcode = concat!(
            "; generated by OrcaSlicer 2.3.2 on 2026-12-20 at 10:00:00\n",
            "; filament_type = PETG\n",
            "; first_layer_temperature = 250\n",
            "; first_layer_bed_temperature = 70\n",
            "; nozzle_diameter = 0.8\n",
            "START_PRINT EXTRUDER_TEMP=250 BED_TEMP=70 TOOL=0 MATERIAL=PETG\n",
            "G1 X10 Y10 E1.0 F1200\n",
        );
        let pla_gcode = concat!(
            "; generated by OrcaSlicer 2.3.2 on 2026-12-20 at 10:00:00\n",
            "; filament_type = PLA\n",
            "; first_layer_temperature = 220\n",
            "; first_layer_bed_temperature = 50\n",
            "; nozzle_diameter = 0.8\n",
            "START_PRINT EXTRUDER_TEMP=220 BED_TEMP=50 TOOL=0 MATERIAL=PLA\n",
            "G1 X10 Y10 E1.0 F1200\n",
        );
        fs::write(gcodes_dir.join("part_PETG.gcode"), petg_gcode).unwrap();
        fs::write(gcodes_dir.join("part_PLA.gcode"), pla_gcode).unwrap();

        let klippy = Arc::new(FakeDirectKlippy::new());
        let mut opts = AppOptions::for_test(tmp.clone(), MoonrakerConfig::default());
        opts.direct_klippy = Some(klippy.clone());
        let router = AppRouter::new(opts).unwrap();
        let lo: std::net::IpAddr = "127.0.0.1".parse().unwrap();

        // Populate KlippyBridge subscription cache once via printer.objects.query
        let _ = router
            .dispatch_method(
                "printer.objects.query",
                &json!({"objects": {"hark_cfs_slots": null, "k2_cfs": null}}),
                None,
                None,
                lo,
                true,
            )
            .unwrap();

        // ListFiles over ui_ipc must include filament_type and nozzle_diameter metadata!
        let ui_files = match build_ui_file_list(&router, "gcodes") {
            UiReply::Files(v) => v,
            other => panic!("expected Files, got {other:?}"),
        };
        let petg_entry = ui_files.iter().find(|f| f.path == "part_PETG.gcode").unwrap();
        assert_eq!(petg_entry.filament_type, "PETG");
        assert!((petg_entry.nozzle_diameter - 0.8).abs() < 0.01);

        // Mainsail printer.print.start on PETG file when Slot E has PLA -> REJECTED + prompt emitted!
        let err = router
            .dispatch_method(
                "printer.print.start",
                &json!({"filename": "part_PETG.gcode"}),
                None,
                None,
                lo,
                true,
            )
            .unwrap_err();
        assert!(
            err.message.contains("Material mismatch") && err.message.contains("PETG"),
            "unexpected err: {}",
            err.message
        );
        {
            let scripts = klippy.scripts.lock().unwrap();
            assert!(
                scripts
                    .iter()
                    .any(|s| s.starts_with("PRINT_MATERIAL_MISMATCH_PROMPT") && s.contains("part_PETG.gcode")),
                "expected Mainsail prompt gcode, got: {:?}",
                *scripts
            );
            assert!(
                !scripts.iter().any(|s| s.starts_with("SDCARD_PRINT_FILE")),
                "mismatched print must NOT start SDCARD_PRINT_FILE"
            );
        }

        // Matching PLA file starts cleanly!
        router
            .dispatch_method(
                "printer.print.start",
                &json!({"filename": "part_PLA.gcode"}),
                None,
                None,
                lo,
                true,
            )
            .unwrap();
        assert!(klippy
            .scripts
            .lock()
            .unwrap()
            .iter()
            .any(|s| s == "SDCARD_PRINT_FILE FILENAME=\"part_PLA.gcode\""));

        // Explicit force=true bypasses mismatch check when requested
        klippy.scripts.lock().unwrap().clear();
        router
            .dispatch_method(
                "printer.print.start",
                &json!({"filename": "part_PETG.gcode", "force": true}),
                None,
                None,
                lo,
                true,
            )
            .unwrap();
        assert!(klippy
            .scripts
            .lock()
            .unwrap()
            .iter()
            .any(|s| s == "SDCARD_PRINT_FILE FILENAME=\"part_PETG.gcode\""));

        // OrcaSlicer Upload & Print (start_print=true) saves file on disk AND rejects with mismatch error
        klippy.scripts.lock().unwrap().clear();
        let tmp_up = tmp.join("upload_petg.tmp");
        fs::write(&tmp_up, petg_gcode).unwrap();
        let up_err = <AppRouter as crate::http::HttpApp>::finalize_upload(
            router.as_ref(),
            crate::http::UploadRequest {
                root: "gcodes".into(),
                path: None,
                filename: "orca_upload_PETG.gcode".into(),
                tmp_file_path: tmp_up,
                size_bytes: petg_gcode.len() as u64,
                sha256_hex: String::new(),
                start_print: true,
                select: false,
                is_octoprint: false,
            },
        )
        .unwrap_err();
        assert!(up_err.message.contains("Material mismatch"));
        assert!(up_err.message.contains("File was uploaded"));
        assert!(gcodes_dir.join("orca_upload_PETG.gcode").exists());
        assert!(!klippy
            .scripts
            .lock()
            .unwrap()
            .iter()
            .any(|s| s.starts_with("SDCARD_PRINT_FILE")));

        // Upload-only (start_print=false) succeeds even when material mismatches (with console notice)
        let tmp_up2 = tmp.join("upload_petg_only.tmp");
        fs::write(&tmp_up2, petg_gcode).unwrap();
        let up_ok = <AppRouter as crate::http::HttpApp>::finalize_upload(
            router.as_ref(),
            crate::http::UploadRequest {
                root: "gcodes".into(),
                path: None,
                filename: "orca_upload_only_PETG.gcode".into(),
                tmp_file_path: tmp_up2,
                size_bytes: petg_gcode.len() as u64,
                sha256_hex: String::new(),
                start_print: false,
                select: false,
                is_octoprint: false,
            },
        )
        .unwrap();
        assert_eq!(up_ok["print_started"], false);
        assert!(router
            .data_store
            .get_gcode_store(Some(10))
            .get("gcode_store")
            .and_then(Value::as_array)
            .unwrap()
            .iter()
            .any(|e| e["message"].as_str().unwrap_or("").contains("Material mismatch notice")));

        router.shutdown();
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn ui_ipc_set_nozzle_diameter_and_set_hostname_roundtrip() {
        // Wire codec roundtrip for new commands & UiSnapshot.nozzle_diameter
        for cmd in [
            UiCommand::SetNozzleDiameter { diameter_mm: 0.6 },
            UiCommand::SetHostname {
                hostname: "k2-studio".to_string(),
            },
        ] {
            let env = UiCommandEnvelope {
                req_id: 77,
                cmd: cmd.clone(),
            };
            let dec = UiCommandEnvelope::from_bytes(&env.to_bytes()).unwrap();
            assert_eq!(dec, env);
        }

        let mut snap = UiSnapshot::default();
        snap.nozzle_diameter = 0.8;
        let dec_snap = UiSnapshot::from_bytes(&snap.to_bytes()).unwrap();
        assert!((dec_snap.nozzle_diameter - 0.8).abs() < 1e-4);

        // INI upsert preserves comments and updates existing section cleanly
        let initial = "# User config\n[k2_cfs]\ncfs_fitted: False\n";
        let added = upsert_ini_override(initial, "extruder", "nozzle_diameter", "0.600");
        assert!(added.contains("# User config"));
        assert!(added.contains("cfs_fitted: False"));
        assert_eq!(
            parse_ini_override(&added, "extruder", "nozzle_diameter").as_deref(),
            Some("0.600")
        );
        let replaced = upsert_ini_override(&added, "extruder", "nozzle_diameter", "0.800");
        assert_eq!(
            parse_ini_override(&replaced, "extruder", "nozzle_diameter").as_deref(),
            Some("0.800")
        );
        assert_eq!(replaced.matches("nozzle_diameter:").count(), 1);

        // End-to-end AppRouterUiBackend SetNozzleDiameter + SetHostname
        let tmp = std::env::temp_dir().join(format!(
            "k2raker-ui-cfg-test-{}-{}",
            std::process::id(),
            unix_now_f64().to_bits()
        ));
        let cfg_dir = tmp.join("config");
        let shim_dir = tmp.join("shim");
        fs::create_dir_all(&cfg_dir).unwrap();
        fs::create_dir_all(&shim_dir).unwrap();
        fs::write(cfg_dir.join("printer-overrides.cfg"), initial).unwrap();

        let mut opts = crate::rpc::AppOptions::for_test(
            tmp.clone(),
            crate::config::MoonrakerConfig::default(),
        );
        opts.shim_state_dir = Some(shim_dir.clone());
        let router = AppRouter::new(opts).unwrap();
        let backend = AppRouterUiBackend::new(Arc::downgrade(&router));

        // Initial snapshot defaults to 0.4mm
        assert!((backend.snapshot(1).nozzle_diameter - 0.4).abs() < 1e-4);

        // Invalid nozzle diameter rejected
        assert!(matches!(
            backend.handle_command(UiCommand::SetNozzleDiameter { diameter_mm: 5.0 }),
            UiReply::Err { code: 400, .. }
        ));

        // Valid nozzle diameter persists atomically into printer-overrides.cfg and updates snapshot
        let ok_noz = backend.handle_command(UiCommand::SetNozzleDiameter { diameter_mm: 0.6 });
        assert!(matches!(ok_noz, UiReply::Ok { ref message } if message.contains("0.6 mm")));
        let disk = fs::read_to_string(cfg_dir.join("printer-overrides.cfg")).unwrap();
        assert_eq!(
            parse_ini_override(&disk, "extruder", "nozzle_diameter").as_deref(),
            Some("0.600")
        );
        assert!((backend.snapshot(2).nozzle_diameter - 0.6).abs() < 1e-4);

        // SetHostname updates MachineManager + shim hostname + snapshot
        assert!(matches!(
            backend.handle_command(UiCommand::SetHostname {
                hostname: "-invalid".to_string(),
            }),
            UiReply::Err { .. }
        ));
        let ok_host = backend.handle_command(UiCommand::SetHostname {
            hostname: "K2-Workbench.local".to_string(),
        });
        assert!(
            matches!(ok_host, UiReply::Ok { ref message } if message.contains("k2-workbench.local"))
        );
        assert_eq!(backend.snapshot(3).hostname, "k2-workbench");

        router.shutdown();
        let _ = fs::remove_dir_all(&tmp);
    }
}
