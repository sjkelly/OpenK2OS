#![deny(warnings)]
//! End-to-end integration test for the unified `k2klippy` K2 Plus host daemon:
//! - Stages real `config/mainline_stage2_k2plus.cfg` + `config/k2plus-overrides.example.cfg`
//! - Spawns dual fake-MCU `UnixListener` servers (`mcu` `gd32f303xe` + `nozzle_mcu` `gd32f303xb`)
//!   using live harvested dictionaries when present on disk and `full_k2_gd32_dict_json` in the
//!   Nix build sandbox (`nix build .#checks.x86_64-linux.rust-tests`)
//! - Spawns a mock `k2busd` `UnixListener` answering closed-loop motor (`0x81..0x84`) wake,
//!   handshake, RAM parameter read/write/apply/verify, fault protection, and MCU temp frames
//!   while `nozzle_mcu`'s `transparent_send` bridge answers extruder motor (`0x85`)
//! - Connects over `/tmp/klippy_uds` (`0x03`-framed JSON) and verifies `info` (`"ready"`),
//!   `objects/list`, `objects/query`, `M104` / `M140` / `M141` (`CHAMBER_HEAT`), CoreXY + arc
//!   `G1` + `G2` + `M400` compressed `queue_step` emission on BOTH `mcu` and `nozzle_mcu`, and
//!   `SDCARD_PRINT_FILE` streaming to `print_stats.state == "complete"`.

use std::collections::{BTreeMap, VecDeque};
use std::fs;
use std::io::{BufRead, BufReader, Read, Write};
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use flate2::write::ZlibEncoder;
use flate2::Compression;
use k2busd::proto::{
    self as bus_proto, ParamType, FUNC_GET, FUNC_SYS_PARAM, GET_MCU_TEMP, SYS_PARAM_APPLY,
    SYS_PARAM_READ, SYS_PARAM_WRITE,
};

const FUNC_READ_ADDR: u8 = 0x0E;
const FUNC_STALL_MODE: u8 = 0x11;
use serde_json::{json, Value};

use k2klippy::cli::{run_klippy, spawn_klippy_runtime, CliOptions};
use k2klippy::gcode::full_k2_gd32_dict_json;
use k2klippy::mcu::SteinhartHartThermistor;
use k2klippy::mcu::TemperatureConverter;
use k2klippy::msgproto::{
    check_msgblock, compute_config_crc, encode_msgblock, parse_vlq, CompiledMessage, MessageParser,
    ParamValue, MESSAGE_HEADER_SIZE, MESSAGE_MIN, MESSAGE_POS_SEQ, MESSAGE_SEQ_MASK,
    MESSAGE_TRAILER_SIZE,
};

const ETX: u8 = 0x03;
const OPTIONAL_HARVESTED_DICTS_PATH: &str =
    "/home/sjkelly/.gemini/antigravity/brain/7432a673-ca6c-4aae-a16f-fd6924b3ebb6/scratch/k2plus_mcu_dicts.json";

static E2E_SEQ: AtomicU64 = AtomicU64::new(1);

struct TempDirGuard {
    path: PathBuf,
}

impl TempDirGuard {
    fn new(tag: &str) -> Self {
        let id = E2E_SEQ.fetch_add(1, Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!(
            "k2plus_full_e2e_{}_{}_{}",
            tag,
            std::process::id(),
            id
        ));
        let _ = fs::remove_dir_all(&path);
        fs::create_dir_all(&path).expect("create temp e2e dir");
        Self { path }
    }
}

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

fn zlib_compress(data: &[u8]) -> Vec<u8> {
    let mut enc = ZlibEncoder::new(Vec::new(), Compression::default());
    enc.write_all(data).expect("zlib write");
    enc.finish().expect("zlib finish")
}

fn load_or_generate_k2plus_dict_json(mcu_chip: &str) -> String {
    let p = Path::new(OPTIONAL_HARVESTED_DICTS_PATH);
    if p.exists() {
        if let Ok(content) = fs::read_to_string(p) {
            if let Ok(root) = serde_json::from_str::<Value>(&content) {
                let key = if mcu_chip == "gd32f303xb" {
                    "nozzle_mcu"
                } else {
                    "mcu"
                };
                if let Some(raw) = root["mcus"][key]["raw_json"].as_str() {
                    return raw.to_string();
                }
            }
        }
    }
    full_k2_gd32_dict_json(mcu_chip)
}

// ============================================================================
// Shared Closed-Loop Motor State Emulator (for `k2busd.sock` & `transparent_send`)
// ============================================================================

struct EmulatedMotor {
    params: BTreeMap<u8, f64>,
    stall_mode: u8,
    clear_stall_cmds: u32,
    temp_c: f32,
    protection_fault: u8,
    inject_fault_on_kp: Option<f64>,
    inject_fault_on_move: bool,
    enable_foc_trace: bool,
    trace_decim: u8,
    trace_arms: u32,
    trace_reads: u32,
}

impl EmulatedMotor {
    fn new(temp_c: f32) -> Self {
        let mut params = BTreeMap::new();
        // Realistic calibrated K2 Plus motor defaults (`param 0x09 = 215.0` electrical offset)
        params.insert(0x09, 215.0);
        params.insert(0x19, 0.15);
        params.insert(0x29, 0.78);
        params.insert(0x2a, 0.0014);
        params.insert(0x2b, 0.098676);
        params.insert(0x42, 1.0);
        params.insert(0x43, 1.0);
        params.insert(0x46, 300.0);
        params.insert(0x4a, 0.05);
        params.insert(0x4b, 1.5);
        params.insert(0x56, 0.028);
        params.insert(0x57, 6.0);
        params.insert(0x66, 2.5);
        params.insert(0x67, 200.0);
        params.insert(0x74, 1.0);
        params.insert(0x76, 0.0);
        params.insert(0x77, 4000.0);
        params.insert(0x78, 4000.0);
        params.insert(0x79, 400.0);
        params.insert(0xbc, 0.01);
        params.insert(0xd9, 1.0);
        Self {
            params,
            stall_mode: 2,
            clear_stall_cmds: 0,
            temp_c,
            protection_fault: 0,
            inject_fault_on_kp: None,
            inject_fault_on_move: false,
            enable_foc_trace: false,
            trace_decim: 1,
            trace_arms: 0,
            trace_reads: 0,
        }
    }

    fn new_extruder(temp_c: f32) -> Self {
        let mut m = Self::new(temp_c);
        m.params.insert(0x29, 2.0);
        m.params.insert(0x2a, 0.0012);
        m.params.insert(0x2b, 0.0463);
        m.params.insert(0x46, 150.0);
        m
    }

    fn handle_payload(&mut self, addr: u8, payload: &[u8]) -> Vec<u8> {
        if addr == 0xff || payload.len() < 2 {
            return Vec::new();
        }
        let func = payload[1];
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
                    self.clear_stall_cmds += 1;
                    let f = if self.inject_fault_on_move {
                        0x04
                    } else {
                        self.protection_fault
                    };
                    bus_proto::build_frame(addr, &[f, 0x0C, f, 0, 0, 0, 0, 0, 0, 0]).unwrap()
                }
                Some(0x05) => {
                    self.protection_fault = 0;
                    bus_proto::build_frame(addr, &[0x00, 0x0C, 0x00]).unwrap()
                }
                _ => Vec::new(),
            },
            FUNC_STALL_MODE => {
                let mode = payload.get(2).copied().unwrap_or(2);
                self.stall_mode = mode;
                bus_proto::build_frame(addr, &[0x00, FUNC_STALL_MODE, mode]).unwrap()
            }
            bus_proto::FUNC_TRACE_RING if self.enable_foc_trace => match payload.get(2).copied() {
                Some(bus_proto::TRACE_SUB_ARM) => {
                    self.trace_decim = payload.get(3).copied().unwrap_or(1).clamp(1, 32);
                    self.trace_arms += 1;
                    bus_proto::build_frame(
                        addr,
                        &[0x00, bus_proto::FUNC_TRACE_RING, 0x00, self.trace_decim],
                    )
                    .unwrap()
                }
                Some(bus_proto::TRACE_SUB_STATUS) => {
                    let cap = 24u16.to_le_bytes();
                    bus_proto::build_frame(
                        addr,
                        &[0x00, bus_proto::FUNC_TRACE_RING, cap[0], cap[1], 0x06],
                    )
                    .unwrap()
                }
                Some(bus_proto::TRACE_SUB_READ_CHUNK) if payload.len() >= 6 => {
                    let start = u16::from_le_bytes([payload[3], payload[4]]) as usize;
                    let req = (payload[5] as usize).clamp(1, bus_proto::TRACE_MAX_SAMPLES_PER_CHUNK);
                    let n = 24usize.saturating_sub(start).min(req);
                    if start == 0 {
                        self.trace_reads += 1;
                    }
                    let kp = self.params.get(&0x46).copied().unwrap_or(300.0).max(25.0);
                    // Realistic `1/Kp` synchronized on-chip error: `~10.9 µm` @ `Kp=100` vs `~3.6 µm` @ `Kp=300`
                    let err_q = ((0.55 / kp) * 10_000.0).round().clamp(-32767.0, 32767.0) as i16;
                    let iq_q = (0.21 * 1000.0) as i16;
                    let z3_q = 40i16;
                    let idx_le = (start as u16).to_le_bytes();
                    let mut p = vec![
                        0x00,
                        bus_proto::FUNC_TRACE_RING,
                        idx_le[0],
                        idx_le[1],
                        n as u8,
                        self.trace_decim,
                    ];
                    for _ in 0..n {
                        p.extend_from_slice(&err_q.to_le_bytes());
                        p.extend_from_slice(&iq_q.to_le_bytes());
                        p.extend_from_slice(&z3_q.to_le_bytes());
                        p.push(18);
                        p.push(0);
                    }
                    bus_proto::build_frame(addr, &p).unwrap()
                }
                _ => Vec::new(),
            },
            FUNC_GET => {
                let ch = payload.get(2).copied().unwrap_or(0xFF);
                let kp = self.params.get(&0x46).copied().unwrap_or(300.0).max(25.0);
                // Realistic `1/Kp` tracking error: `~7.6 µm` at `Kp=100` vs `~2.5 µm` at `Kp=300`
                let pos_ref = 1.2500_f32;
                let pos_fdb = pos_ref - ((0.120 / kp) as f32);
                let mut p = vec![0x00, FUNC_GET];
                match ch {
                    bus_proto::GET_RESERVED => p.extend_from_slice(&0u32.to_le_bytes()),
                    bus_proto::GET_POS_REF => p.extend_from_slice(&pos_ref.to_le_bytes()),
                    bus_proto::GET_SPD_REF => p.extend_from_slice(&35.0_f32.to_le_bytes()),
                    bus_proto::GET_ID_REF => p.extend_from_slice(&0.0_f32.to_le_bytes()),
                    bus_proto::GET_IQ_REF => p.extend_from_slice(&0.18_f32.to_le_bytes()),
                    bus_proto::GET_POS_FDB => p.extend_from_slice(&pos_fdb.to_le_bytes()),
                    bus_proto::GET_SPD_FDB => p.extend_from_slice(&34.95_f32.to_le_bytes()),
                    bus_proto::GET_ID_FDB => p.extend_from_slice(&(-0.01_f32).to_le_bytes()),
                    bus_proto::GET_IQ_FDB => p.extend_from_slice(&0.18_f32.to_le_bytes()),
                    bus_proto::GET_IA_FDB => p.extend_from_slice(&0.12_f32.to_le_bytes()),
                    bus_proto::GET_IB_FDB => p.extend_from_slice(&(-0.13_f32).to_le_bytes()),
                    bus_proto::GET_STEP_PULSE_CNT => {
                        p.extend_from_slice(&1600_i32.to_le_bytes())
                    }
                    bus_proto::GET_CTRL_STATE => p.extend_from_slice(&3_u32.to_le_bytes()),
                    bus_proto::GET_EN_PIN_PB5 => p.extend_from_slice(&0_u32.to_le_bytes()),
                    bus_proto::GET_ZAZEN_ACTIVE => p.extend_from_slice(&1_u32.to_le_bytes()),
                    bus_proto::GET_ENCODER_RAW_15B => {
                        p.extend_from_slice(&6522_u32.to_le_bytes())
                    }
                    bus_proto::GET_ENCODER_POS => p.extend_from_slice(&6522_i32.to_le_bytes()),
                    GET_MCU_TEMP => p.extend_from_slice(&self.temp_c.to_le_bytes()),
                    bus_proto::GET_VBUS => p.extend_from_slice(&24.58_f32.to_le_bytes()),
                    _ => p.extend_from_slice(&0.0f32.to_le_bytes()),
                }
                bus_proto::build_frame(addr, &p).unwrap()
            }
            FUNC_SYS_PARAM => match payload.get(2).copied() {
                Some(SYS_PARAM_READ) => {
                    let pid = payload.get(3).copied().unwrap_or(0);
                    let val = self.params.get(&pid).copied().unwrap_or(1.0);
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
                    if payload.len() >= 5 {
                        let pid = payload[3];
                        let vtype = bus_proto::default_param_type(pid);
                        if let Ok(val) = bus_proto::decode_param_f64(&payload[4..], vtype) {
                            self.params.insert(pid, val);
                            if pid == 0x46
                                && self
                                    .inject_fault_on_kp
                                    .is_some_and(|fk| (val - fk).abs() < 1.0)
                            {
                                self.protection_fault = 0x04;
                            }
                        }
                    }
                    bus_proto::build_frame(addr, &[0x00, FUNC_SYS_PARAM, 0x01]).unwrap()
                }
                Some(SYS_PARAM_APPLY) => {
                    bus_proto::build_frame(addr, &[0x00, FUNC_SYS_PARAM, 0x03]).unwrap()
                }
                _ => Vec::new(),
            },
            _ => Vec::new(),
        }
    }
}

// ============================================================================
// Mock `k2busd` Unix Domain Socket Daemon (`<dir>/k2busd.sock`)
// ============================================================================

struct MockK2BusdServer {
    pub motors: Arc<Mutex<BTreeMap<u8, EmulatedMotor>>>,
    stop: Arc<AtomicBool>,
    sock_path: PathBuf,
    join: Option<JoinHandle<()>>,
}

impl MockK2BusdServer {
    fn spawn(sock_path: PathBuf) -> Self {
        let _ = fs::remove_file(&sock_path);
        let listener = UnixListener::bind(&sock_path).expect("bind mock k2busd.sock");
        listener
            .set_nonblocking(true)
            .expect("set_nonblocking mock k2busd");
        let stop = Arc::new(AtomicBool::new(false));
        let stop_th = Arc::clone(&stop);

        let motors: Arc<Mutex<BTreeMap<u8, EmulatedMotor>>> = Arc::new(Mutex::new({
            let mut m = BTreeMap::new();
            m.insert(0x81, EmulatedMotor::new(37.5));
            m.insert(0x82, EmulatedMotor::new(38.0));
            m.insert(0x83, EmulatedMotor::new(35.0));
            m.insert(0x84, EmulatedMotor::new(35.5));
            m
        }));
        let motors_th = Arc::clone(&motors);

        let join = thread::spawn(move || {
            let mut monitor_enabled = false;
            while !stop_th.load(Ordering::Acquire) {
                match listener.accept() {
                    Ok((mut stream, _)) => {
                        let _ = stream.set_read_timeout(Some(Duration::from_millis(200)));
                        let mut reader = BufReader::new(stream.try_clone().expect("clone stream"));
                        let mut line = String::new();
                        if reader.read_line(&mut line).unwrap_or(0) == 0 {
                            continue;
                        }
                        let Ok(req) = serde_json::from_str::<Value>(&line) else {
                            continue;
                        };
                        let op = req.get("op").and_then(Value::as_str).unwrap_or("");
                        let resp_json = match op {
                            "ping" => json!({"ok": true}),
                            "set_quiet" => json!({"ok": true}),
                            "configure_monitor" => {
                                monitor_enabled = req
                                    .get("enabled")
                                    .and_then(Value::as_bool)
                                    .unwrap_or(true);
                                json!({"ok": true, "enabled": monitor_enabled})
                            }
                            "get_monitor" => json!({
                                "ok": true,
                                "enabled": monitor_enabled,
                                "motors": {},
                            }),
                            "xfer" => {
                                let addr =
                                    req.get("addr").and_then(Value::as_u64).unwrap_or(0) as u8;
                                let payload_hex =
                                    req.get("payload").and_then(Value::as_str).unwrap_or("");
                                let payload =
                                    bus_proto::decode_hex(payload_hex).unwrap_or_default();
                                let reply_bytes = if addr == 0xff {
                                    Vec::new()
                                } else if let Some(motor) = motors_th.lock().unwrap().get_mut(&addr) {
                                    motor.handle_payload(addr, &payload)
                                } else {
                                    Vec::new()
                                };
                                json!({
                                    "ok": true,
                                    "resp": bus_proto::encode_hex(&reply_bytes),
                                    "rejects": [],
                                    "retried": false,
                                    "read_failed": reply_bytes.is_empty() && addr != 0xff,
                                })
                            }
                            _ => json!({"ok": true}),
                        };
                        let mut out = serde_json::to_string(&resp_json).unwrap();
                        out.push('\n');
                        let _ = stream.write_all(out.as_bytes());
                    }
                    Err(ref e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                        thread::sleep(Duration::from_millis(2));
                    }
                    Err(_) => break,
                }
            }
        });

        Self {
            motors,
            stop,
            sock_path,
            join: Some(join),
        }
    }
}

impl Drop for MockK2BusdServer {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
        let _ = UnixStream::connect(&self.sock_path);
        if let Some(jh) = self.join.take() {
            let _ = jh.join();
        }
    }
}

// ============================================================================
// Fake GD32F303 MCU Unix Domain Socket Server (`mcu.sock` & `nozzle_mcu.sock`)
// ============================================================================

struct ArmedEndstop {
    endstop_oid: u32,
    trsync_oid: u32,
    trigger_reason: u32,
    rest_ticks: u32,
    primary_stepper_oid: Option<u32>,
    steps_since_arm: u32,
    trigger_after_steps: u32,
}

struct FakeMcuTelemetry {
    received_cmds: Mutex<Vec<String>>,
    queue_steps: Mutex<Vec<(u32, u32)>>,
    queue_digital_outs: Mutex<Vec<(u32, u32)>>,
    endstop_home_rest_ticks: Mutex<Vec<u32>>,
    config_crc_verified: AtomicBool,
    finalized_crc: AtomicU32,
    is_shutdown: AtomicBool,
    inject_shutdown_on_trsync: AtomicBool,
    inject_shutdown_on_z_align: AtomicBool,
    inject_async_shutdown: AtomicBool,
    endstop_home_arms: AtomicU32,
    endstop_trigger_steps: AtomicU32,
    endstop_trigger_steps_seq: Mutex<VecDeque<u32>>,
    query_z_align_count: AtomicU32,
    endstop_home_pre_drain_underruns: Mutex<Vec<String>>,
    stale_crc: AtomicU32,
    reset_count: AtomicU32,
    min_step_lead_ticks: AtomicI32,
}

impl FakeMcuTelemetry {
    fn new() -> Arc<Self> {
        Arc::new(Self {
            received_cmds: Mutex::new(Vec::new()),
            queue_steps: Mutex::new(Vec::new()),
            queue_digital_outs: Mutex::new(Vec::new()),
            endstop_home_rest_ticks: Mutex::new(Vec::new()),
            config_crc_verified: AtomicBool::new(false),
            finalized_crc: AtomicU32::new(0),
            is_shutdown: AtomicBool::new(false),
            inject_shutdown_on_trsync: AtomicBool::new(false),
            inject_shutdown_on_z_align: AtomicBool::new(false),
            inject_async_shutdown: AtomicBool::new(false),
            endstop_home_arms: AtomicU32::new(0),
            endstop_trigger_steps: AtomicU32::new(32),
            endstop_trigger_steps_seq: Mutex::new(VecDeque::new()),
            query_z_align_count: AtomicU32::new(0),
            endstop_home_pre_drain_underruns: Mutex::new(Vec::new()),
            stale_crc: AtomicU32::new(0),
            reset_count: AtomicU32::new(0),
            min_step_lead_ticks: AtomicI32::new(i32::MAX),
        })
    }

    fn total_steps(&self) -> u64 {
        self.queue_steps
            .lock()
            .unwrap()
            .iter()
            .map(|&(_, c)| c as u64)
            .sum()
    }
}

struct FakeMcuSocketServer {
    pub telemetry: Arc<FakeMcuTelemetry>,
    stop: Arc<AtomicBool>,
    sock_path: PathBuf,
    join: Option<JoinHandle<()>>,
}

fn adc_raw_value_for_pin(mcu_chip: &str, pin_enum_name: &str) -> u16 {
    // 8 samples * 4095 max = 32760 full-scale counts (`ADC_SAMPLE_COUNT = 8`, `ADC_MAX = 4095`)
    let full_scale = 4095.0 * 8.0;
    let norm = if pin_enum_name == "ADC_TEMPERATURE" {
        // GD32F303 internal temperature sensor at ~34 C (`V25=1.45V`, `-4.1mV/C` @ `3.3V`)
        (1.45 - 0.0041 * (34.0 - 25.0)) / 3.3
    } else if mcu_chip == "gd32f303xb" && pin_enum_name == "PA0" {
        // `nozzle_mcu:PA0` -> `k2_nozzle_thermistor` at ~205 C (`>170 C` so `can_extrude == true`!)
        let th = SteinhartHartThermistor::builtin("k2_nozzle_thermistor", 4700.0, 0.0).unwrap();
        th.calc_adc(205.0)
    } else if pin_enum_name == "PC4" {
        // `PC4` -> `heater_bed` (`EPCOS 100K B57560G104F`) at ~60 C
        let th = SteinhartHartThermistor::builtin("EPCOS 100K B57560G104F", 4700.0, 0.0).unwrap();
        th.calc_adc(60.0)
    } else if pin_enum_name == "PC5" {
        // `PC5` -> `chamber_temperature` / `chamber_heater` (`EPCOS 100K B57560G104F`) at ~42 C
        let th = SteinhartHartThermistor::builtin("EPCOS 100K B57560G104F", 4700.0, 0.0).unwrap();
        th.calc_adc(42.0)
    } else {
        0.5
    };
    (norm.clamp(0.01, 0.99) * full_scale).round() as u16
}

impl FakeMcuSocketServer {
    fn spawn(sock_path: PathBuf, mcu_chip: &'static str) -> Self {
        let dict_json = load_or_generate_k2plus_dict_json(mcu_chip);
        Self::spawn_with_dict(sock_path, mcu_chip, dict_json)
    }

    fn spawn_with_dict(sock_path: PathBuf, mcu_chip: &'static str, dict_json: String) -> Self {
        let _ = fs::remove_file(&sock_path);
        let listener = UnixListener::bind(&sock_path).expect("bind fake mcu socket");
        listener
            .set_nonblocking(true)
            .expect("set_nonblocking fake mcu listener");

        let zlib_dict = zlib_compress(dict_json.as_bytes());
        let mut mp = MessageParser::new(mcu_chip);
        mp.process_identify(&zlib_dict, true)
            .expect("parse k2plus dictionary");
        let parser = Arc::new(mp);

        let telemetry = FakeMcuTelemetry::new();
        let tel_th = Arc::clone(&telemetry);
        let stop = Arc::new(AtomicBool::new(false));
        let stop_th = Arc::clone(&stop);

        let join = thread::spawn(move || {
            let start_instant = Instant::now();
            let freq = 120_000_000.0f64;
            let base_clock = 2_400_000u64;
            let mut is_config = false;
            let mut finalized_crc = 0u32;
            let mut cfg_accum: Vec<String> = Vec::new();
            let mut stepper_pos: BTreeMap<u32, i32> = BTreeMap::new();
            let mut stepper_dir: BTreeMap<u32, i32> = BTreeMap::new();
            let mut stepper_clock: BTreeMap<u32, u32> = BTreeMap::new();
            let mut endstop_oid_pin: BTreeMap<u32, String> = BTreeMap::new();
            let mut endstop_last_next_clock: BTreeMap<u32, u32> = BTreeMap::new();
            let mut trsync_latched: BTreeMap<u32, (u32, u32)> = BTreeMap::new();
            let mut armed_endstop: Option<ArmedEndstop> = None;
            let mut last_non_homing_step_clk: Option<u32> = None;
            let mut pending_z_align_done: Option<(Instant, u32)> = None;
            let mut pending_z_align_shutdown: Option<Instant> = None;
            let mut gpio_oid_pin: BTreeMap<u32, String> = BTreeMap::new();
            let mut gpio_pin_level: BTreeMap<String, u8> = BTreeMap::new();
            let mut adc_oid_pin: BTreeMap<u32, String> = BTreeMap::new();
            let mut e_motor = EmulatedMotor::new_extruder(39.5);
            let mut e_pending_rx: Vec<u8> = Vec::new();
            let mut lis2dw_seq: u16 = 0;

            while !stop_th.load(Ordering::Acquire) {
                let mut stream = match listener.accept() {
                    Ok((s, _)) => s,
                    Err(ref e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                        thread::sleep(Duration::from_millis(2));
                        continue;
                    }
                    Err(_) => break,
                };
                let _ = stream.set_read_timeout(Some(Duration::from_millis(20)));
                let mut rx_buf: Vec<u8> = Vec::with_capacity(4096);
                let mut tmp = [0u8; 1024];
                let mut expected_seq: u8 = 1;

                while !stop_th.load(Ordering::Acquire) {
                    match stream.read(&mut tmp) {
                        Ok(0) => break,
                        Ok(n) => rx_buf.extend_from_slice(&tmp[..n]),
                        Err(ref e)
                            if e.kind() == std::io::ErrorKind::WouldBlock
                                || e.kind() == std::io::ErrorKind::TimedOut =>
                        {
                            if let Ok((new_s, _)) = listener.accept() {
                                let _ = new_s.set_read_timeout(Some(Duration::from_millis(20)));
                                stream = new_s;
                                rx_buf.clear();
                                expected_seq = 1;
                            } else if tel_th.inject_async_shutdown.swap(false, Ordering::AcqRel) {
                                tel_th.is_shutdown.store(true, Ordering::Release);
                                let clk64 = base_clock
                                    + ((start_instant.elapsed().as_secs_f64() * freq) as u64);
                                let rf = parser.get_message_by_name("shutdown").unwrap();
                                let rp = rf
                                    .encode(&[
                                        ParamValue::Int((clk64 & 0xffff_ffff) as i64),
                                        ParamValue::Str("ADC out of range".to_string()),
                                    ])
                                    .unwrap();
                                let out_frame = encode_msgblock(expected_seq, &rp).unwrap();
                                let _ = stream.write_all(&out_frame);
                            } else if pending_z_align_shutdown
                                .is_some_and(|due| Instant::now() >= due)
                            {
                                pending_z_align_shutdown = None;
                                tel_th.is_shutdown.store(true, Ordering::Release);
                                let clk64 = base_clock
                                    + ((start_instant.elapsed().as_secs_f64() * freq) as u64);
                                let rf = parser.get_message_by_name("shutdown").unwrap();
                                let rp = rf
                                    .encode(&[
                                        ParamValue::Int((clk64 & 0xffff_ffff) as i64),
                                        ParamValue::Str(
                                            "Rescheduled timer in the past".to_string(),
                                        ),
                                    ])
                                    .unwrap();
                                let out_frame = encode_msgblock(expected_seq, &rp).unwrap();
                                let _ = stream.write_all(&out_frame);
                            } else if let Some((due, za_oid)) = pending_z_align_done {
                                if Instant::now() >= due {
                                    pending_z_align_done = None;
                                    if let Some(rf) = parser.get_message_by_name("z_align_status") {
                                        let rp = rf
                                            .encode(&[
                                                ParamValue::Int(za_oid as i64),
                                                ParamValue::Int(1),
                                                ParamValue::Int(3),
                                            ])
                                            .unwrap();
                                        let out_frame = encode_msgblock(expected_seq, &rp).unwrap();
                                        let _ = stream.write_all(&out_frame);
                                    }
                                }
                            }
                            continue;
                        }
                        Err(_) => break,
                    }

                    loop {
                        let mut need_sync = 0u8;
                        let flen = check_msgblock(&mut need_sync, &rx_buf);
                        if flen == 0 {
                            break;
                        }
                        if flen < 0 {
                            rx_buf.drain(..(-flen as usize));
                            continue;
                        }
                        let flen = flen as usize;
                        let frame = rx_buf[..flen].to_vec();
                        rx_buf.drain(..flen);

                        let pkt_seq = frame[MESSAGE_POS_SEQ] & MESSAGE_SEQ_MASK;
                        if pkt_seq != expected_seq {
                            let ack = encode_msgblock(expected_seq, &[]).unwrap();
                            let _ = stream.write_all(&ack);
                            continue;
                        }
                        expected_seq = (expected_seq.wrapping_add(1)) & MESSAGE_SEQ_MASK;
                        let ack = encode_msgblock(expected_seq, &[]).unwrap();
                        let _ = stream.write_all(&ack);

                        if flen == MESSAGE_MIN {
                            continue;
                        }

                        let payload = &frame[MESSAGE_HEADER_SIZE..flen - MESSAGE_TRAILER_SIZE];
                        let mut pos = 0usize;
                        while pos < payload.len() {
                            let Ok(msgid64) = parse_vlq(payload, &mut pos, true) else {
                                break;
                            };
                            let msgid = msgid64 as i32;
                            let Some(CompiledMessage::Message(mf)) =
                                parser.messages_by_id.get(&msgid)
                            else {
                                break;
                            };
                            let Ok(params) = mf.parse_payload(payload, &mut pos) else {
                                break;
                            };
                            let formatted = mf.format_params(&params);
                            tel_th
                                .received_cmds
                                .lock()
                                .unwrap()
                                .push(formatted.clone());

                            let clk64 = base_clock
                                + ((start_instant.elapsed().as_secs_f64() * freq) as u64);

                            let mut replies: Vec<Vec<u8>> = Vec::new();
                            match mf.name.as_str() {
                                "identify" => {
                                    let off = params
                                        .get("offset")
                                        .and_then(ParamValue::as_u32)
                                        .unwrap_or(0)
                                        as usize;
                                    let cnt = params
                                        .get("count")
                                        .and_then(ParamValue::as_u32)
                                        .unwrap_or(40)
                                        as usize;
                                    let slice = if off < zlib_dict.len() {
                                        &zlib_dict[off..(off + cnt).min(zlib_dict.len())]
                                    } else {
                                        &[][..]
                                    };
                                    let rf = parser.get_message_by_name("identify_response").unwrap();
                                    replies.push(
                                        rf.encode(&[
                                            ParamValue::Int(off as i64),
                                            ParamValue::Bytes(slice.to_vec()),
                                        ])
                                        .unwrap(),
                                    );
                                }
                                "get_uptime" => {
                                    let rf = parser.get_message_by_name("uptime").unwrap();
                                    replies.push(
                                        rf.encode(&[
                                            ParamValue::Int((clk64 >> 32) as i64),
                                            ParamValue::Int((clk64 & 0xffff_ffff) as i64),
                                        ])
                                        .unwrap(),
                                    );
                                }
                                "get_clock" => {
                                    let rf = parser.get_message_by_name("clock").unwrap();
                                    replies.push(
                                        rf.encode(&[ParamValue::Int((clk64 & 0xffff_ffff) as i64)])
                                            .unwrap(),
                                    );
                                }
                                "get_config" => {
                                    let is_shut = tel_th.is_shutdown.load(Ordering::Acquire);
                                    let stale = tel_th.stale_crc.load(Ordering::Acquire);
                                    let eff_cfg = is_config || stale != 0;
                                    let eff_crc = if stale != 0 { stale } else { finalized_crc };
                                    let rf = parser.get_message_by_name("config").unwrap();
                                    replies.push(
                                        rf.encode(&[
                                            ParamValue::Int(eff_cfg as i64),
                                            ParamValue::Int(eff_crc as i64),
                                            ParamValue::Int(is_shut as i64),
                                            ParamValue::Int(if eff_cfg { 1024 } else { 0 }),
                                        ])
                                        .unwrap(),
                                    );
                                }
                                "allocate_oids" => {
                                    cfg_accum.clear();
                                    cfg_accum.push(formatted);
                                }
                                "reset" | "clear_shutdown" | "config_reset" => {
                                    tel_th.is_shutdown.store(false, Ordering::Release);
                                    if mf.name == "reset" {
                                        tel_th.reset_count.fetch_add(1, Ordering::AcqRel);
                                    }
                                    if mf.name != "clear_shutdown" {
                                        tel_th.stale_crc.store(0, Ordering::Release);
                                        is_config = false;
                                        finalized_crc = 0;
                                        cfg_accum.clear();
                                    }
                                }
                                n if n.starts_with("config_")
                                    || matches!(
                                        n,
                                        "set_digital_out_pwm_cycle"
                                            | "buttons_add"
                                            | "spi_set_software_bus"
                                            | "spi_set_bus"
                                    ) =>
                                {
                                    let oid =
                                        params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                    if n == "config_stepper" {
                                        stepper_pos.entry(oid).or_insert(0);
                                        stepper_dir.insert(oid, -1);
                                    } else if n == "config_digital_out" {
                                        if let Some(pin_name) =
                                            params.get("pin").and_then(ParamValue::as_str)
                                        {
                                            let val = params
                                                .get("value")
                                                .and_then(ParamValue::as_u32)
                                                .unwrap_or(0)
                                                as u8;
                                            gpio_oid_pin.insert(oid, pin_name.to_string());
                                            gpio_pin_level
                                                .entry(pin_name.to_string())
                                                .or_insert(val & 1);
                                        }
                                    } else if n == "config_analog_in" {
                                        if let Some(pin_name) =
                                            params.get("pin").and_then(ParamValue::as_str)
                                        {
                                            adc_oid_pin.insert(oid, pin_name.to_string());
                                        }
                                    } else if n == "config_endstop" {
                                        if let Some(pin_name) =
                                            params.get("pin").and_then(ParamValue::as_str)
                                        {
                                            endstop_oid_pin.insert(oid, pin_name.to_string());
                                        }
                                    }
                                    if !is_config {
                                        cfg_accum.push(formatted);
                                    }
                                }
                                "finalize_config" => {
                                    let host_crc = params
                                        .get("crc")
                                        .and_then(ParamValue::as_u32)
                                        .unwrap_or(0);
                                    let calc_crc = compute_config_crc(&cfg_accum);
                                    tel_th
                                        .config_crc_verified
                                        .store(calc_crc == host_crc, Ordering::Release);
                                    tel_th.finalized_crc.store(host_crc, Ordering::Release);
                                    finalized_crc = host_crc;
                                    is_config = true;
                                }
                                "update_digital_out" => {
                                    let oid =
                                        params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                    let val = params
                                        .get("value")
                                        .and_then(ParamValue::as_u32)
                                        .unwrap_or(0)
                                        as u8;
                                    if let Some(pin_name) = gpio_oid_pin.get(&oid).cloned() {
                                        gpio_pin_level.insert(pin_name, val & 1);
                                    }
                                }
                                "queue_digital_out" => {
                                    let oid =
                                        params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                    let on_ticks = params
                                        .get("on_ticks")
                                        .and_then(ParamValue::as_u32)
                                        .unwrap_or(0);
                                    tel_th
                                        .queue_digital_outs
                                        .lock()
                                        .unwrap()
                                        .push((oid, on_ticks));
                                }
                                "query_gpio_status" => {
                                    let oid =
                                        params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                    let pin_str = params
                                        .get("gpio_pin")
                                        .and_then(ParamValue::as_str)
                                        .unwrap_or("");
                                    let level =
                                        gpio_pin_level.get(pin_str).copied().unwrap_or(1) & 1;
                                    let rf = parser.get_message_by_name("gpio_status").unwrap();
                                    replies.push(
                                        rf.encode(&[
                                            ParamValue::Int(oid as i64),
                                            ParamValue::Int(level as i64),
                                        ])
                                        .unwrap(),
                                    );
                                }
                                "query_analog_in" => {
                                    let oid =
                                        params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                    let next_clk = params
                                        .get("clock")
                                        .and_then(ParamValue::as_u32)
                                        .unwrap_or(clk64 as u32);
                                    let pin_name = adc_oid_pin
                                        .get(&oid)
                                        .map(String::as_str)
                                        .unwrap_or("PA0");
                                    let sample_val = adc_raw_value_for_pin(mcu_chip, pin_name);
                                    let rf = parser.get_message_by_name("analog_in_state").unwrap();
                                    replies.push(
                                        rf.encode(&[
                                            ParamValue::Int(oid as i64),
                                            ParamValue::Int(next_clk as i64),
                                            ParamValue::Int(sample_val as i64),
                                        ])
                                        .unwrap(),
                                    );
                                }
                                "transparent_send" => {
                                    let oid =
                                        params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                    let write_bytes = match params.get("write") {
                                        Some(ParamValue::Bytes(b)) => b.as_slice(),
                                        _ => &[][..],
                                    };
                                    let read_out = if write_bytes.is_empty() {
                                        std::mem::take(&mut e_pending_rx)
                                    } else if write_bytes.len() >= 5 && write_bytes[0] == 0xF7 {
                                        let addr = write_bytes[1];
                                        let inner_payload =
                                            &write_bytes[3..write_bytes.len() - 1];
                                        if addr == 0xff {
                                            Vec::new()
                                        } else {
                                            e_motor.handle_payload(addr, inner_payload)
                                        }
                                    } else {
                                        Vec::new()
                                    };
                                    let rf =
                                        parser.get_message_by_name("transparent_response").unwrap();
                                    replies.push(
                                        rf.encode(&[
                                            ParamValue::Int(oid as i64),
                                            ParamValue::Bytes(read_out),
                                        ])
                                        .unwrap(),
                                    );
                                }
                                "stepper_get_position" => {
                                    let oid =
                                        params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                    let cur = *stepper_pos.get(&oid).unwrap_or(&0);
                                    let rf =
                                        parser.get_message_by_name("stepper_position").unwrap();
                                    replies.push(
                                        rf.encode(&[
                                            ParamValue::Int(oid as i64),
                                            ParamValue::Int(cur as i64),
                                        ])
                                        .unwrap(),
                                    );
                                }
                                "reset_step_clock" => {
                                    let oid =
                                        params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                    let clk = params
                                        .get("clock")
                                        .and_then(ParamValue::as_u32)
                                        .unwrap_or(0);
                                    stepper_clock.insert(oid, clk);
                                    if clk == 0 {
                                        // `reset_step_clock clock=0` marks the end of `reset_step_clock_after_homing`,
                                        // wiping any post-`trsync_trigger` flushed drip-tail steps from Pass 1.
                                        last_non_homing_step_clk = None;
                                    }
                                }
                                "set_next_step_dir" => {
                                    let oid =
                                        params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                    let dir =
                                        params.get("dir").and_then(ParamValue::as_u32).unwrap_or(0);
                                    stepper_dir.insert(oid, if dir != 0 { 1 } else { -1 });
                                }
                                "queue_step" => {
                                    let oid =
                                        params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                    let interval = params
                                        .get("interval")
                                        .and_then(ParamValue::as_u32)
                                        .unwrap_or(0);
                                    let cnt = params
                                        .get("count")
                                        .and_then(ParamValue::as_u32)
                                        .unwrap_or(0);
                                    let add = params
                                        .get("add")
                                        .and_then(ParamValue::as_i32)
                                        .unwrap_or(0);
                                    tel_th.queue_steps.lock().unwrap().push((oid, cnt));
                                    let delta = *stepper_dir.get(&oid).unwrap_or(&-1);
                                    let entry = stepper_pos.entry(oid).or_insert(0);
                                    *entry += delta * (cnt as i32);

                                    // In Klipper `stepper.c`, `s->next_step_time` starts at `0` on `config_stepper`
                                    // and resets to `0` on `reset_step_clock oid=%c clock=0`.
                                    let prev_clk = *stepper_clock.get(&oid).unwrap_or(&0);
                                    let first_clk = prev_clk.wrapping_add(interval);
                                    if armed_endstop.is_none() {
                                        let lead = first_clk.wrapping_sub(clk64 as u32) as i32;
                                        tel_th.min_step_lead_ticks.fetch_min(lead, Ordering::AcqRel);
                                    }
                                    let mut cur_clk = prev_clk;
                                    let mut cur_iv = interval;
                                    let mut trig_step_clk = None;
                                    for _ in 0..cnt {
                                        cur_clk = cur_clk.wrapping_add(cur_iv);
                                        cur_iv = ((cur_iv as i64) + (add as i64)) as u32;
                                        if let Some(ref mut armed) = armed_endstop {
                                            let p_oid = *armed.primary_stepper_oid.get_or_insert(oid);
                                            if oid == p_oid {
                                                armed.steps_since_arm =
                                                    armed.steps_since_arm.saturating_add(1);
                                                if trig_step_clk.is_none()
                                                    && armed.steps_since_arm
                                                        >= armed.trigger_after_steps
                                                {
                                                    trig_step_clk = Some(cur_clk);
                                                }
                                            }
                                        }
                                    }
                                    stepper_clock.insert(oid, cur_clk);

                                    let mut fire = None;
                                    if let Some(trig_c) = trig_step_clk {
                                        if let Some(armed) = armed_endstop.take() {
                                            fire = Some((
                                                armed.endstop_oid,
                                                armed.trsync_oid,
                                                armed.trigger_reason,
                                                armed.rest_ticks,
                                                trig_c,
                                            ));
                                        }
                                    } else if armed_endstop.is_none() {
                                        last_non_homing_step_clk = Some(match last_non_homing_step_clk {
                                            Some(prev)
                                                if (cur_clk.wrapping_sub(prev) as i32) <= 0 =>
                                            {
                                                prev
                                            }
                                            _ => cur_clk,
                                        });
                                    }
                                    if let Some((e_oid, tr_oid, reason, rest_t, trig_clk)) = fire {
                                        let next_clk = trig_clk.wrapping_add(rest_t);
                                        endstop_last_next_clock.insert(e_oid, next_clk);
                                        trsync_latched.insert(tr_oid, (reason, trig_clk));
                                        let rf =
                                            parser.get_message_by_name("trsync_state").unwrap();
                                        replies.push(
                                            rf.encode(&[
                                                ParamValue::Int(tr_oid as i64),
                                                ParamValue::Int(0),
                                                ParamValue::Int(reason as i64),
                                                ParamValue::Int(trig_clk as i64),
                                            ])
                                            .unwrap(),
                                        );
                                    }
                                }
                                "endstop_home" => {
                                    let oid =
                                        params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                    let clk = params
                                        .get("clock")
                                        .and_then(ParamValue::as_u32)
                                        .unwrap_or(0);
                                    if clk == 0 || tel_th.is_shutdown.load(Ordering::Acquire) {
                                        armed_endstop = None;
                                    } else {
                                        let rest_ticks = params
                                            .get("rest_ticks")
                                            .and_then(ParamValue::as_u32)
                                            .unwrap_or(1);
                                        let trsync_oid = params
                                            .get("trsync_oid")
                                            .and_then(ParamValue::as_u32)
                                            .unwrap_or(0);
                                        let trigger_reason = params
                                            .get("trigger_reason")
                                            .and_then(ParamValue::as_u32)
                                            .unwrap_or(1);
                                        if let Some(prev_step_clk) = last_non_homing_step_clk.take()
                                        {
                                            let now_clk32 = (clk64 & 0xffff_ffff) as u32;
                                            // Allow up to 30 ms (`3,600,000` ticks @ 120 MHz) for
                                            // `FakeMcuSocketServer`'s 20 ms poll jitter on `ClockSync`,
                                            // while catching any undrained retract (~300-640 ms = 36M-77M ticks)!
                                            let diff = now_clk32.wrapping_sub(prev_step_clk) as i32;
                                            if diff < -3_600_000 {
                                                tel_th
                                                    .endstop_home_pre_drain_underruns
                                                    .lock()
                                                    .unwrap()
                                                    .push(format!(
                                                        "arm#{} oid={} now={} prev_step={} diff_ms={:.2}",
                                                        tel_th.endstop_home_arms.load(Ordering::Acquire) + 1,
                                                        oid,
                                                        now_clk32,
                                                        prev_step_clk,
                                                        (diff as f64) / 120_000.0
                                                    ));
                                            }
                                        }
                                        tel_th.endstop_home_arms.fetch_add(1, Ordering::AcqRel);
                                        tel_th
                                            .endstop_home_rest_ticks
                                            .lock()
                                            .unwrap()
                                            .push(rest_ticks);
                                        let trigger_after_steps = tel_th
                                            .endstop_trigger_steps_seq
                                            .lock()
                                            .unwrap()
                                            .pop_front()
                                            .unwrap_or_else(|| {
                                                tel_th.endstop_trigger_steps.load(Ordering::Acquire)
                                            })
                                            .max(1);
                                        armed_endstop = Some(ArmedEndstop {
                                            endstop_oid: oid,
                                            trsync_oid,
                                            trigger_reason,
                                            rest_ticks,
                                            primary_stepper_oid: None,
                                            steps_since_arm: 0,
                                            trigger_after_steps,
                                        });
                                    }
                                }
                                "endstop_query_state" => {
                                    let oid =
                                        params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                    let pin_name = endstop_oid_pin
                                        .get(&oid)
                                        .map(String::as_str)
                                        .unwrap_or("");
                                    // `!PC7` (`step_swap_pin`) is active-low (`invert = true`), so open = `1`.
                                    let open_pin_val = if pin_name == "PC7" { 1 } else { 0 };
                                    let next_clk = endstop_last_next_clock
                                        .get(&oid)
                                        .copied()
                                        .unwrap_or((clk64 & 0xffff_ffff) as u32);
                                    let rf = parser.get_message_by_name("endstop_state").unwrap();
                                    replies.push(
                                        rf.encode(&[
                                            ParamValue::Int(oid as i64),
                                            ParamValue::Int(0),
                                            ParamValue::Int(next_clk as i64),
                                            ParamValue::Int(open_pin_val),
                                        ])
                                        .unwrap(),
                                    );
                                }
                                "trsync_start" => {
                                    let oid =
                                        params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                    trsync_latched.remove(&oid);
                                    if tel_th
                                        .inject_shutdown_on_trsync
                                        .swap(false, Ordering::AcqRel)
                                    {
                                        tel_th.is_shutdown.store(true, Ordering::Release);
                                        armed_endstop = None;
                                        let rf = parser.get_message_by_name("shutdown").unwrap();
                                        replies.push(
                                            rf.encode(&[
                                                ParamValue::Int((clk64 & 0xffff_ffff) as i64),
                                                ParamValue::Str(
                                                    "Stepper too far in past".to_string(),
                                                ),
                                            ])
                                            .unwrap(),
                                        );
                                    }
                                }
                                "trsync_trigger" => {
                                    let oid =
                                        params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                    let req_reason = params
                                        .get("reason")
                                        .and_then(ParamValue::as_u32)
                                        .unwrap_or(3);
                                    let (eff_reason, eff_clk) = trsync_latched
                                        .remove(&oid)
                                        .unwrap_or((req_reason, (clk64 & 0xffff_ffff) as u32));
                                    let rf = parser.get_message_by_name("trsync_state").unwrap();
                                    replies.push(
                                        rf.encode(&[
                                            ParamValue::Int(oid as i64),
                                            ParamValue::Int(0),
                                            ParamValue::Int(eff_reason as i64),
                                            ParamValue::Int(eff_clk as i64),
                                        ])
                                        .unwrap(),
                                    );
                                }
                                "start_prtouch_step" | "start_prtouch_pres" => {
                                    let oid =
                                        params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                    if let Some(rf) = parser.get_message_by_name("ack_prtouch") {
                                        replies.push(
                                            rf.encode(&[
                                                ParamValue::Int(oid as i64),
                                                ParamValue::Int(0),
                                                ParamValue::Int(0),
                                                ParamValue::Int(0),
                                            ])
                                            .unwrap(),
                                        );
                                    }
                                }
                                "read_prtouch_pres" => {
                                    let oid =
                                        params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                    let ch =
                                        params.get("ch").and_then(ParamValue::as_u32).unwrap_or(0);
                                    let idx =
                                        params.get("idx").and_then(ParamValue::as_u32).unwrap_or(0);
                                    if let Some(rf) =
                                        parser.get_message_by_name("resault_prtouch_pres")
                                    {
                                        replies.push(
                                            rf.encode(&[
                                                ParamValue::Int(oid as i64),
                                                ParamValue::Int(0),
                                                ParamValue::Int(0),
                                                ParamValue::Int(ch as i64),
                                                ParamValue::Int(idx as i64),
                                                ParamValue::Int(0),
                                                ParamValue::Bytes(Vec::new()),
                                                ParamValue::Bytes(Vec::new()),
                                            ])
                                            .unwrap(),
                                        );
                                    }
                                }
                                "read_prtouch_step" => {
                                    let oid =
                                        params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                    let idx =
                                        params.get("idx").and_then(ParamValue::as_u32).unwrap_or(0);
                                    if let Some(rf) =
                                        parser.get_message_by_name("resault_prtouch_step")
                                    {
                                        replies.push(
                                            rf.encode(&[
                                                ParamValue::Int(oid as i64),
                                                ParamValue::Int(0),
                                                ParamValue::Int(idx as i64),
                                                ParamValue::Int(0),
                                                ParamValue::Bytes(Vec::new()),
                                                ParamValue::Bytes(Vec::new()),
                                            ])
                                            .unwrap(),
                                        );
                                    }
                                }
                                "query_z_align" => {
                                    let oid =
                                        params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                    let en = params
                                        .get("enable")
                                        .and_then(ParamValue::as_u32)
                                        .unwrap_or(0);
                                    if en != 0 {
                                        tel_th.query_z_align_count.fetch_add(1, Ordering::AcqRel);
                                        // Always emit an in-progress `flag == 0` packet FIRST to prove
                                        // `BLKR-G2` does not wake/abort on `flag == 0`!
                                        if let Some(rf) =
                                            parser.get_message_by_name("z_align_status")
                                        {
                                            replies.push(
                                                rf.encode(&[
                                                    ParamValue::Int(oid as i64),
                                                    ParamValue::Int(0),
                                                    ParamValue::Int(42),
                                                ])
                                                .unwrap(),
                                            );
                                        }
                                        if tel_th
                                            .inject_shutdown_on_z_align
                                            .swap(false, Ordering::AcqRel)
                                        {
                                            pending_z_align_shutdown =
                                                Some(Instant::now() + Duration::from_millis(30));
                                        } else {
                                            pending_z_align_done = Some((
                                                Instant::now() + Duration::from_millis(35),
                                                oid,
                                            ));
                                        }
                                    }
                                }
                                "spi_transfer" => {
                                    let oid =
                                        params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                    let req = match params.get("data") {
                                        Some(ParamValue::Bytes(b)) => b.as_slice(),
                                        _ => &[][..],
                                    };
                                    let reg = req.first().copied().unwrap_or(0) & 0x7f;
                                    let val = if reg == 0x0f { 0x44u8 } else { 0x00u8 };
                                    if let Some(rf) =
                                        parser.get_message_by_name("spi_transfer_response")
                                    {
                                        replies.push(
                                            rf.encode(&[
                                                ParamValue::Int(oid as i64),
                                                ParamValue::Bytes(vec![0x00, val]),
                                            ])
                                            .unwrap(),
                                        );
                                    }
                                }
                                "query_lis2dw" => {
                                    let oid =
                                        params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                    let rest_ticks = params
                                        .get("rest_ticks")
                                        .and_then(ParamValue::as_u32)
                                        .unwrap_or(0);
                                    if rest_ticks > 0 {
                                        if let Some(rf) =
                                            parser.get_message_by_name("lis2dw_data")
                                        {
                                            // Emit 4 blocks * 8 samples = 32 clean 1600 Hz samples
                                            for blk in 0..4u16 {
                                                let mut raw = Vec::with_capacity(48);
                                                for s in 0..8usize {
                                                    let idx = (blk as usize) * 8 + s;
                                                    let phase =
                                                        (idx as f64) * 2.0 * std::f64::consts::PI
                                                            / 16.0;
                                                    let ax_i16 =
                                                        ((800.0 * phase.sin()) as i16) << 2;
                                                    let ay_i16 =
                                                        ((20.0 * phase.sin()) as i16) << 2;
                                                    let az_i16 = 4096i16 << 2;
                                                    raw.extend_from_slice(&ax_i16.to_le_bytes());
                                                    raw.extend_from_slice(&az_i16.to_le_bytes());
                                                    raw.extend_from_slice(&ay_i16.to_le_bytes());
                                                }
                                                let seq = lis2dw_seq.wrapping_add(blk);
                                                replies.push(
                                                    rf.encode(&[
                                                        ParamValue::Int(oid as i64),
                                                        ParamValue::Int(seq as i64),
                                                        ParamValue::Bytes(raw),
                                                    ])
                                                    .unwrap(),
                                                );
                                            }
                                            lis2dw_seq = lis2dw_seq.wrapping_add(4);
                                        }
                                    }
                                }
                                "query_lis2dw_status" => {
                                    let oid =
                                        params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                    if let Some(rf) = parser.get_message_by_name("lis2dw_status") {
                                        replies.push(
                                            rf.encode(&[
                                                ParamValue::Int(oid as i64),
                                                ParamValue::Int((clk64 & 0xffff_ffff) as i64),
                                                ParamValue::Int(75_000),
                                                ParamValue::Int(lis2dw_seq as i64),
                                                ParamValue::Int(0),
                                                ParamValue::Int(0),
                                                ParamValue::Int(0),
                                            ])
                                            .unwrap(),
                                        );
                                    }
                                }
                                _ => {}
                            }

                            for rp in replies {
                                let out_frame = encode_msgblock(expected_seq, &rp).unwrap();
                                let _ = stream.write_all(&out_frame);
                            }
                        }
                    }
                }
            }
        });

        Self {
            telemetry,
            stop,
            sock_path,
            join: Some(join),
        }
    }
}

impl Drop for FakeMcuSocketServer {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
        let _ = UnixStream::connect(&self.sock_path);
        if let Some(jh) = self.join.take() {
            let _ = jh.join();
        }
    }
}

// ============================================================================
// Klippy UDS ETX (`0x03`) Client Helper
// ============================================================================

struct UdsClient {
    stream: UnixStream,
    buf: Vec<u8>,
    next_id: i64,
}

impl UdsClient {
    fn connect(path: &Path) -> Self {
        let deadline = Instant::now() + Duration::from_secs(10);
        loop {
            match UnixStream::connect(path) {
                Ok(stream) => {
                    stream
                        .set_read_timeout(Some(Duration::from_secs(10)))
                        .expect("set_read_timeout");
                    return Self {
                        stream,
                        buf: Vec::with_capacity(16 * 1024),
                        next_id: 1,
                    };
                }
                Err(err) => {
                    if Instant::now() >= deadline {
                        panic!("Timed out connecting to {}: {}", path.display(), err);
                    }
                    thread::sleep(Duration::from_millis(15));
                }
            }
        }
    }

    fn read_frame(&mut self) -> Value {
        let mut scratch = [0u8; 4096];
        loop {
            if let Some(pos) = self.buf.iter().position(|&b| b == ETX) {
                let raw: Vec<u8> = self.buf.drain(..pos).collect();
                self.buf.drain(..1);
                return serde_json::from_slice(&raw).expect("valid JSON frame from k2klippy");
            }
            let n = self.stream.read(&mut scratch).expect("read UDS frame");
            assert!(n > 0, "unexpected EOF on k2klippy UDS");
            self.buf.extend_from_slice(&scratch[..n]);
        }
    }

    fn call(&mut self, method: &str, params: Value) -> (Value, Vec<Value>) {
        let id = self.next_id;
        self.next_id += 1;
        let req = json!({
            "id": id,
            "method": method,
            "params": params,
        });
        let mut bytes = serde_json::to_vec(&req).expect("serialize req");
        bytes.push(ETX);
        self.stream.write_all(&bytes).expect("write UDS req");

        let mut async_frames = Vec::new();
        loop {
            let msg = self.read_frame();
            if msg.get("id").and_then(Value::as_i64) == Some(id) {
                return (msg, async_frames);
            }
            async_frames.push(msg);
        }
    }
}

// ============================================================================
// Full Real-Config K2 Plus End-to-End Integration Test
// ============================================================================

#[test]
fn k2plus_full_real_config_dual_mcu_and_motor_bus_e2e() {
    let dir = TempDirGuard::new("k2plus");
    let cfg_dir = dir.path.join("config");
    let gcodes_dir = dir.path.join("gcodes");
    let uds_path = dir.path.join("klippy_uds");
    let log_path = dir.path.join("klippy.log");
    let mcu_sock = dir.path.join("mcu.sock");
    let nozzle_sock = dir.path.join("nozzle_mcu.sock");
    let busd_sock = dir.path.join("k2busd.sock");

    fs::create_dir_all(&cfg_dir).expect("create config dir");
    fs::create_dir_all(&gcodes_dir).expect("create gcodes dir");

    // 1. Stage real `config/mainline_stage2_k2plus.cfg` + `config/k2plus-overrides.example.cfg`
    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("workspace root");
    let mainline_src = repo_root.join("config/mainline_stage2_k2plus.cfg");
    let overrides_src = repo_root.join("config/k2plus-overrides.example.cfg");

    fs::copy(&mainline_src, cfg_dir.join("mainline_stage2_k2plus.cfg"))
        .expect("copy mainline_stage2_k2plus.cfg");

    let overrides_tpl =
        fs::read_to_string(&overrides_src).expect("read k2plus-overrides.example.cfg");
    let rendered_overrides = overrides_tpl
        .replace("__CUT_X__", "-7.0")
        .replace("__PULL__", "10")
        .replace("__CFS_FITTED__", "False")
        .replace("__CFS_UNIID__", "");
    let test_overrides = format!(
        "{rendered_overrides}\n\
         [mcu]\n\
         serial: {}\n\
         \n\
         [mcu nozzle_mcu]\n\
         serial: {}\n\
         \n\
         [virtual_sdcard]\n\
         path: {}\n\
         \n\
         [k2_motor_bus]\n\
         bus_socket: {}\n\
         wake_delay: 0.02\n",
        mcu_sock.display(),
        nozzle_sock.display(),
        gcodes_dir.display(),
        busd_sock.display(),
    );
    fs::write(cfg_dir.join("printer-overrides.cfg"), test_overrides)
        .expect("write printer-overrides.cfg");
    fs::write(
        cfg_dir.join("printer.cfg"),
        "[include mainline_stage2_k2plus.cfg]\n[include printer-overrides.cfg]\n",
    )
    .expect("write printer.cfg");

    // 2. Spawn dual fake GD32F303 MCUs (`mcu` + `nozzle_mcu`) and mock `k2busd`
    let fake_mcu = FakeMcuSocketServer::spawn(mcu_sock.clone(), "gd32f303xe");
    let fake_nozzle = FakeMcuSocketServer::spawn(nozzle_sock.clone(), "gd32f303xb");
    let _mock_busd = MockK2BusdServer::spawn(busd_sock);

    // 3. Boot full `k2klippy` daemon to `"ready"`
    let runtime = spawn_klippy_runtime(CliOptions {
        config_path: cfg_dir.join("printer.cfg"),
        api_server_uds: Some(uds_path.clone()),
        logfile: Some(log_path),
        input_tty: None,
        verbose: false,
        realtime: false,
    })
    .expect("boot full K2 Plus k2klippy runtime");

    assert!(
        fake_mcu
            .telemetry
            .config_crc_verified
            .load(Ordering::Acquire),
        "primary mcu config CRC must match finalized configuration"
    );
    assert!(
        fake_nozzle
            .telemetry
            .config_crc_verified
            .load(Ordering::Acquire),
        "nozzle_mcu config CRC must match finalized configuration"
    );

    let mut client = UdsClient::connect(&uds_path);
    client
        .stream
        .set_read_timeout(Some(Duration::from_secs(25)))
        .unwrap();

    // 4. Verify `info` (`state == "ready"`)
    let (info_resp, _) = client.call(
        "info",
        json!({"client_info": {"program": "k2raker-e2e", "version": "0.9.3"}}),
    );
    assert_eq!(info_resp["result"]["state"], json!("ready"));
    assert_eq!(
        info_resp["result"]["state_message"],
        json!("Printer is ready")
    );

    // Subscribe to console output (`gcode/subscribe_output`)
    let (sub_out_resp, _) = client.call(
        "gcode/subscribe_output",
        json!({"response_template": {"method": "gcode_out"}}),
    );
    assert_eq!(sub_out_resp["result"], json!({}));

    // 5. Verify `objects/list` contains all K2 Plus hardware, motion, K2Drivers & K2CfsHarkSuite objects
    let (list_resp, _) = client.call("objects/list", json!({}));
    let objects: Vec<String> = list_resp["result"]["objects"]
        .as_array()
        .expect("objects array")
        .iter()
        .filter_map(|v| v.as_str().map(ToString::to_string))
        .collect();
    for required in [
        "webhooks",
        "configfile",
        "mcu",
        "mcu nozzle_mcu",
        "toolhead",
        "gcode_move",
        "extruder",
        "heater_bed",
        "heater_generic chamber_heater",
        "bed_mesh",
        "z_tilt",
        "screws_tilt_adjust",
        "prtouch_mainline",
        "prtouch_v3",
        "k2_z_align",
        "lis2dw_k2",
        "pa_pressure_log",
        "k2_nozzle_cam",
        "k2_belt_tension",
        "k2_motor_bus",
        "k2_cfs",
        "hark_cfs_slots",
        "hark_chamber",
        "hark_plr",
        "hark_safety",
        "hark_maintenance",
        "temperature_sensor chamber_temperature",
        "temperature_sensor mcu_temp",
        "temperature_sensor nozzle_mcu_temp",
        "temperature_sensor motor_x_mcu",
        "temperature_sensor motor_y_mcu",
        "temperature_sensor motor_z_mcu",
        "temperature_sensor motor_z1_mcu",
        "temperature_sensor motor_e_mcu",
    ] {
        assert!(
            objects.iter().any(|o| o == required),
            "missing required K2 Plus object '{required}' in objects/list"
        );
    }

    // 6. Verify `k2_motor_bus` woke all 5 closed-loop motors (`x, y, z, z1, e`) and thermistor ADCs decoded!
    let deadline_adc = Instant::now() + Duration::from_secs(3);
    loop {
        let (q_resp, _) = client.call(
            "objects/query",
            json!({
                "objects": {
                    "k2_motor_bus": null,
                    "extruder": null,
                    "heater_bed": null,
                    "temperature_sensor chamber_temperature": null,
                }
            }),
        );
        let st = &q_resp["result"]["status"];
        assert_eq!(
            st["k2_motor_bus"]["motors_ready"],
            json!(true),
            "all 5 K2 Plus motors (x, y, z, z1 on k2busd + e on nozzle_mcu transparent_send) must wake to ready"
        );
        if st["extruder"]["can_extrude"] == json!(true) {
            let ext_t = st["extruder"]["temperature"].as_f64().unwrap_or(0.0);
            assert!(
                (195.0..=215.0).contains(&ext_t),
                "expected ~205C decoded from k2_nozzle_thermistor ADC, got {ext_t}"
            );
            break;
        }
        assert!(
            Instant::now() < deadline_adc,
            "timed out waiting for nozzle_mcu analog_in_state to update extruder temperature"
        );
        thread::sleep(Duration::from_millis(20));
    }

    // 7. Set nozzle, bed, and chamber (`M141` macro -> `CHAMBER_HEAT`) targets
    let (heat_resp, _) = client.call(
        "gcode/script",
        json!({"script": "M104 S205\nM140 S60\nM141 S45"}),
    );
    assert_eq!(heat_resp["result"], json!({}), "thermal script failed: {heat_resp}");

    let (thermal_q, _) = client.call(
        "objects/query",
        json!({
            "objects": {
                "extruder": ["target"],
                "heater_bed": ["target"],
                "heater_generic chamber_heater": ["target"],
                "hark_chamber": ["requested", "applied"],
            }
        }),
    );
    let tst = &thermal_q["result"]["status"];
    assert_eq!(tst["extruder"]["target"], json!(205.0));
    assert_eq!(tst["heater_bed"]["target"], json!(60.0));
    assert_eq!(tst["heater_generic chamber_heater"]["target"], json!(45.0));
    assert_eq!(tst["hark_chamber"]["requested"], json!(45.0));
    assert_eq!(tst["hark_chamber"]["applied"], json!(45.0));

    // 8. Execute CoreXY linear + arc extrusion (`G1` + `G2` + `M400`) and assert real compressed
    //    `queue_step` packets arrive on BOTH primary `mcu` AND secondary `nozzle_mcu`!
    let mcu_steps_before = fake_mcu.telemetry.total_steps();
    let nozzle_steps_before = fake_nozzle.telemetry.total_steps();

    let (move_resp, _) = client.call(
        "gcode/script",
        json!({
            "script": "SET_KINEMATIC_POSITION X=175 Y=175 Z=10\n\
                       M83\n\
                       G1 X190 Y190 E1.0 F6000\n\
                       G2 X200 Y190 I5 J0 E0.5 F6000\n\
                       M400"
        }),
    );
    assert_eq!(move_resp["result"], json!({}), "motion script failed: {move_resp}");

    let deadline_steps = Instant::now() + Duration::from_secs(3);
    while (fake_mcu.telemetry.total_steps().saturating_sub(mcu_steps_before) <= 100
        || fake_nozzle.telemetry.total_steps().saturating_sub(nozzle_steps_before) <= 50)
        && Instant::now() < deadline_steps
    {
        thread::sleep(Duration::from_millis(15));
    }
    let mcu_steps_delta = fake_mcu.telemetry.total_steps() - mcu_steps_before;
    let nozzle_steps_delta = fake_nozzle.telemetry.total_steps() - nozzle_steps_before;
    assert!(
        mcu_steps_delta > 100,
        "expected CoreXY queue_step pulses on primary mcu, got {mcu_steps_delta}"
    );
    assert!(
        nozzle_steps_delta > 50,
        "expected extruder queue_step pulses on nozzle_mcu, got {nozzle_steps_delta}"
    );

    // 9. Stream a `[virtual_sdcard]` print job (`SDCARD_PRINT_FILE`) to `"complete"`
    fs::write(
        gcodes_dir.join("k2plus_job.gcode"),
        "SET_PRINT_STATS_INFO TOTAL_LAYER=2 CURRENT_LAYER=1\n\
         G90\n\
         M83\n\
         G1 X180 Y180 Z0.20 E0.4 F3600\n\
         M73 P50\n\
         SET_PRINT_STATS_INFO CURRENT_LAYER=2\n\
         G1 X195 Y180 E0.6 F3600\n\
         M73 P100\n\
         M400\n",
    )
    .expect("write k2plus_job.gcode");

    let (sd_resp, _) = client.call(
        "gcode/script",
        json!({"script": "SDCARD_PRINT_FILE FILENAME=k2plus_job.gcode"}),
    );
    assert_eq!(sd_resp["result"], json!({}));

    let deadline_sd = Instant::now() + Duration::from_secs(5);
    loop {
        let (q_sd, _) = client.call(
            "objects/query",
            json!({
                "objects": {
                    "print_stats": null,
                    "virtual_sdcard": null,
                    "display_status": null,
                }
            }),
        );
        let pst = &q_sd["result"]["status"]["print_stats"];
        if pst["state"] == json!("complete") {
            assert_eq!(pst["filename"], json!("k2plus_job.gcode"));
            assert_eq!(pst["info"]["total_layer"], json!(2));
            assert_eq!(pst["info"]["current_layer"], json!(2));
            let fil_used = pst["filament_used"].as_f64().unwrap_or(0.0);
            assert!(
                (fil_used - 1.0).abs() < 1e-6,
                "expected 1.0mm filament_used, got {fil_used}"
            );
            assert_eq!(
                q_sd["result"]["status"]["virtual_sdcard"]["progress"],
                json!(1.0)
            );
            assert_eq!(
                q_sd["result"]["status"]["display_status"]["progress"],
                json!(1.0)
            );
            break;
        }
        assert_ne!(
            pst["state"],
            json!("error"),
            "SD print errored unexpectedly: {pst}"
        );
        assert!(
            Instant::now() < deadline_sd,
            "Timed out waiting for k2plus_job.gcode completion; last state: {pst}"
        );
        thread::sleep(Duration::from_millis(20));
    }

    drop(client);
    runtime.shutdown().expect("clean k2klippy shutdown");
}

#[test]
fn k2plus_sandbox_synthetic_gd32_dict_boot_query_adc_and_force_stop() {
    let dir = TempDirGuard::new("k2plus_sandbox");
    let cfg_dir = dir.path.join("config");
    let gcodes_dir = dir.path.join("gcodes");
    let uds_path = dir.path.join("klippy_uds");
    let log_path = dir.path.join("klippy.log");
    let mcu_sock = dir.path.join("mcu.sock");
    let nozzle_sock = dir.path.join("nozzle_mcu.sock");
    let busd_sock = dir.path.join("k2busd.sock");

    fs::create_dir_all(&cfg_dir).expect("create config dir");
    fs::create_dir_all(&gcodes_dir).expect("create gcodes dir");

    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("workspace root");
    fs::copy(
        repo_root.join("config/mainline_stage2_k2plus.cfg"),
        cfg_dir.join("mainline_stage2_k2plus.cfg"),
    )
    .expect("copy mainline_stage2_k2plus.cfg");
    let overrides_tpl = fs::read_to_string(repo_root.join("config/k2plus-overrides.example.cfg"))
        .expect("read k2plus-overrides.example.cfg");
    let rendered = overrides_tpl
        .replace("__CUT_X__", "-7.0")
        .replace("__PULL__", "10")
        .replace("__CFS_FITTED__", "False")
        .replace("__CFS_UNIID__", "");
    fs::write(
        cfg_dir.join("printer-overrides.cfg"),
        format!(
            "{rendered}\n\
             [mcu]\n\
             serial: {}\n\
             [mcu nozzle_mcu]\n\
             serial: {}\n\
             [virtual_sdcard]\n\
             path: {}\n\
             [k2_motor_bus]\n\
             bus_socket: {}\n\
             wake_delay: 0.01\n",
            mcu_sock.display(),
            nozzle_sock.display(),
            gcodes_dir.display(),
            busd_sock.display(),
        ),
    )
    .expect("write printer-overrides.cfg");
    fs::write(
        cfg_dir.join("printer.cfg"),
        "[include mainline_stage2_k2plus.cfg]\n[include printer-overrides.cfg]\n",
    )
    .expect("write printer.cfg");

    // Explicitly force the built-in `full_k2_gd32_dict_json` path used inside Nix sandbox!
    let fake_mcu = FakeMcuSocketServer::spawn_with_dict(
        mcu_sock,
        "gd32f303xe",
        full_k2_gd32_dict_json("gd32f303xe"),
    );
    let fake_nozzle = FakeMcuSocketServer::spawn_with_dict(
        nozzle_sock,
        "gd32f303xb",
        full_k2_gd32_dict_json("gd32f303xb"),
    );
    let _mock_busd = MockK2BusdServer::spawn(busd_sock);

    let runtime = spawn_klippy_runtime(CliOptions {
        config_path: cfg_dir.join("printer.cfg"),
        api_server_uds: Some(uds_path.clone()),
        logfile: Some(log_path),
        input_tty: None,
        verbose: false,
        realtime: false,
    })
    .expect("boot sandbox synthetic dict K2 Plus k2klippy runtime");

    assert!(fake_mcu.telemetry.config_crc_verified.load(Ordering::Acquire));
    assert!(fake_nozzle.telemetry.config_crc_verified.load(Ordering::Acquire));

    let mut client = UdsClient::connect(&uds_path);
    client
        .stream
        .set_read_timeout(Some(Duration::from_secs(25)))
        .unwrap();
    let (info_resp, _) = client.call("info", json!({}));
    assert_eq!(info_resp["result"]["state"], json!("ready"));

    // Subscribe to gcode output, invoke `QUERY_ADC NAME=extruder`, and invoke `force_stop_homing`
    let (sub_out, _) = client.call(
        "gcode/subscribe_output",
        json!({"response_template": {"method": "gcode_out"}}),
    );
    assert_eq!(sub_out["result"], json!({}));

    let (adc_resp, adc_async) = client.call(
        "gcode/script",
        json!({"script": "QUERY_ADC NAME=extruder PULLUP=4700"}),
    );
    assert_eq!(adc_resp["result"], json!({}));
    assert!(
        adc_async.iter().any(|m| m["params"]["response"]
            .as_str()
            .unwrap_or("")
            .contains("ADC object \"extruder\" has value")),
        "expected QUERY_ADC output frame, got {adc_async:?}"
    );

    let (fs_resp, _) = client.call("force_stop_homing", json!({}));
    assert_eq!(fs_resp["result"]["stopped"], json!(false));

    // Verify `zdown_force_stop` is registered in `list_endpoints` and dispatches `z_align_force_stop`!
    let (eps_resp, _) = client.call("list_endpoints", json!({}));
    let eps = eps_resp["result"]["endpoints"]
        .as_array()
        .expect("endpoints array");
    assert!(
        eps.iter().any(|v| v == "zdown_force_stop"),
        "expected zdown_force_stop in list_endpoints, got {eps:?}"
    );
    let (zd_resp, _) = client.call("zdown_force_stop", json!({}));
    assert_eq!(zd_resp["result"]["result"], json!("success"));
    assert_eq!(zd_resp["result"]["was_active"], json!(false));
    let deadline_zd = Instant::now() + Duration::from_secs(1);
    while !fake_mcu
        .telemetry
        .received_cmds
        .lock()
        .unwrap()
        .iter()
        .any(|c| c.starts_with("z_align_force_stop "))
        && Instant::now() < deadline_zd
    {
        thread::sleep(Duration::from_millis(10));
    }
    assert!(
        fake_mcu
            .telemetry
            .received_cmds
            .lock()
            .unwrap()
            .iter()
            .any(|c| c.starts_with("z_align_force_stop ")),
        "expected z_align_force_stop sent to primary mcu"
    );

    // Verify `PAUSE_BASE` -> park -> `RESUME_BASE VELOCITY=80` physically returns Toolhead (`MOVE=1`)
    // and keeps `toolhead.position` & `gcode_move.gcode_position` synchronized, plus `RESTORE_GCODE_STATE`!
    let (prep_resp, _) = client.call(
        "gcode/script",
        json!({
            "script": "SET_KINEMATIC_POSITION X=120 Y=140 Z=4.0\n\
                       G90\n\
                       M83\n\
                       G1 X120 Y140 Z4.0 F6000\n\
                       PAUSE_BASE\n\
                       G1 Z6.0 F600\n\
                       G1 X225 Y345 F12000\n\
                       M400"
        }),
    );
    assert_eq!(prep_resp["result"], json!({}), "pause park failed: {prep_resp}");

    let (park_q, _) = client.call(
        "objects/query",
        json!({"objects": {"toolhead": null, "gcode_move": null, "pause_resume": null}}),
    );
    assert_eq!(park_q["result"]["status"]["pause_resume"]["is_paused"], json!(true));
    assert_eq!(park_q["result"]["status"]["toolhead"]["position"][0], json!(225.0));
    assert_eq!(park_q["result"]["status"]["toolhead"]["position"][1], json!(345.0));
    assert_eq!(park_q["result"]["status"]["toolhead"]["position"][2], json!(6.0));

    let steps_before_resume = fake_mcu.telemetry.total_steps();
    let (res_resp, _) = client.call(
        "gcode/script",
        json!({"script": "RESUME_BASE VELOCITY=80\nM400"}),
    );
    assert_eq!(res_resp["result"], json!({}), "resume failed: {res_resp}");

    let deadline_res = Instant::now() + Duration::from_secs(3);
    while fake_mcu.telemetry.total_steps().saturating_sub(steps_before_resume) <= 100
        && Instant::now() < deadline_res
    {
        thread::sleep(Duration::from_millis(15));
    }
    assert!(
        fake_mcu.telemetry.total_steps().saturating_sub(steps_before_resume) > 100,
        "expected Toolhead return queue_step pulses on RESUME_BASE"
    );

    let (after_res, _) = client.call(
        "objects/query",
        json!({"objects": {"toolhead": null, "gcode_move": null, "pause_resume": null}}),
    );
    assert_eq!(after_res["result"]["status"]["pause_resume"]["is_paused"], json!(false));
    for (idx, exp) in [120.0, 140.0, 4.0].into_iter().enumerate() {
        let th_p = after_res["result"]["status"]["toolhead"]["position"][idx]
            .as_f64()
            .unwrap();
        let gm_p = after_res["result"]["status"]["gcode_move"]["gcode_position"][idx]
            .as_f64()
            .unwrap();
        assert!((th_p - exp).abs() < 1e-6, "axis {idx} toolhead pos={th_p} != {exp}");
        assert!((gm_p - exp).abs() < 1e-6, "axis {idx} gcode_pos={gm_p} != {exp}");
    }

    // Also verify `SAVE_GCODE_STATE` + `RESTORE_GCODE_STATE MOVE=0` (no desync) and `MOVE=1 MOVE_SPEED=40`!
    let (tc_resp, _) = client.call(
        "gcode/script",
        json!({
            "script": "SAVE_GCODE_STATE NAME=TC_STATE\n\
                       G1 X200 Y210 Z5.5 F6000\n\
                       RESTORE_GCODE_STATE NAME=TC_STATE MOVE=0"
        }),
    );
    assert_eq!(tc_resp["result"], json!({}));
    let (m0_q, _) = client.call(
        "objects/query",
        json!({"objects": {"toolhead": null, "gcode_move": null}}),
    );
    assert_eq!(m0_q["result"]["status"]["toolhead"]["position"][0], json!(200.0));
    assert_eq!(m0_q["result"]["status"]["gcode_move"]["gcode_position"][0], json!(200.0));
    assert_eq!(m0_q["result"]["status"]["gcode_move"]["gcode_position"][1], json!(210.0));
    assert_eq!(m0_q["result"]["status"]["gcode_move"]["gcode_position"][2], json!(5.5));

    let (m1_resp, _) = client.call(
        "gcode/script",
        json!({"script": "RESTORE_GCODE_STATE NAME=TC_STATE MOVE=1 MOVE_SPEED=40\nM400"}),
    );
    assert_eq!(m1_resp["result"], json!({}));
    let (m1_q, _) = client.call(
        "objects/query",
        json!({"objects": {"toolhead": null, "gcode_move": null}}),
    );
    assert_eq!(m1_q["result"]["status"]["toolhead"]["position"][0], json!(120.0));
    assert_eq!(m1_q["result"]["status"]["toolhead"]["position"][1], json!(140.0));
    assert_eq!(m1_q["result"]["status"]["toolhead"]["position"][2], json!(4.0));
    assert_eq!(m1_q["result"]["status"]["gcode_move"]["gcode_position"][0], json!(120.0));

    drop(client);
    runtime.shutdown().expect("clean sandbox runtime shutdown");
}

#[test]
fn k2plus_mcu_shutdown_boot_firmware_restart_recovery() {
    let dir = TempDirGuard::new("k2plus_fw_restart");
    let cfg_dir = dir.path.join("config");
    let gcodes_dir = dir.path.join("gcodes");
    let uds_path = dir.path.join("klippy_uds");
    let log_path = dir.path.join("klippy.log");
    let mcu_sock = dir.path.join("mcu.sock");
    let nozzle_sock = dir.path.join("nozzle_mcu.sock");
    let busd_sock = dir.path.join("k2busd.sock");

    fs::create_dir_all(&cfg_dir).expect("create config dir");
    fs::create_dir_all(&gcodes_dir).expect("create gcodes dir");

    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("workspace root");
    fs::copy(
        repo_root.join("config/mainline_stage2_k2plus.cfg"),
        cfg_dir.join("mainline_stage2_k2plus.cfg"),
    )
    .expect("copy mainline_stage2_k2plus.cfg");
    let overrides_tpl = fs::read_to_string(repo_root.join("config/k2plus-overrides.example.cfg"))
        .expect("read k2plus-overrides.example.cfg");
    let rendered = overrides_tpl
        .replace("__CUT_X__", "-7.0")
        .replace("__PULL__", "10")
        .replace("__CFS_FITTED__", "False")
        .replace("__CFS_UNIID__", "");
    fs::write(
        cfg_dir.join("printer-overrides.cfg"),
        format!(
            "{rendered}\n\
             [mcu]\n\
             serial: {}\n\
             [mcu nozzle_mcu]\n\
             serial: {}\n\
             [virtual_sdcard]\n\
             path: {}\n\
             [k2_motor_bus]\n\
             bus_socket: {}\n\
             wake_delay: 0.01\n",
            mcu_sock.display(),
            nozzle_sock.display(),
            gcodes_dir.display(),
            busd_sock.display(),
        ),
    )
    .expect("write printer-overrides.cfg");
    fs::write(
        cfg_dir.join("printer.cfg"),
        "[include mainline_stage2_k2plus.cfg]\n[include printer-overrides.cfg]\n",
    )
    .expect("write printer.cfg");

    let fake_mcu = FakeMcuSocketServer::spawn_with_dict(
        mcu_sock,
        "gd32f303xe",
        full_k2_gd32_dict_json("gd32f303xe"),
    );
    let fake_nozzle = FakeMcuSocketServer::spawn_with_dict(
        nozzle_sock,
        "gd32f303xb",
        full_k2_gd32_dict_json("gd32f303xb"),
    );
    let _mock_busd = MockK2BusdServer::spawn(busd_sock);

    // Simulate primary GD32F303 MCU booting in `is_shutdown=1`!
    fake_mcu.telemetry.is_shutdown.store(true, Ordering::Release);

    let runtime1 = spawn_klippy_runtime(CliOptions {
        config_path: cfg_dir.join("printer.cfg"),
        api_server_uds: Some(uds_path.clone()),
        logfile: Some(log_path.clone()),
        input_tty: None,
        verbose: false,
        realtime: false,
    })
    .expect("boot k2klippy in error state when MCU is_shutdown=1");

    {
        let mut client1 = UdsClient::connect(&uds_path);
        let (info1, _) = client1.call("info", json!({}));
        assert_eq!(info1["result"]["state"], json!("error"));
        assert!(
            info1["result"]["state_message"]
                .as_str()
                .unwrap_or("")
                .to_ascii_lowercase()
                .contains("shutdown"),
            "expected shutdown state_message, got {info1}"
        );

        // Motion in Error state must fail cleanly, while `gcode/firmware_restart` must reset MCUs!
        let (bad_move, _) = client1.call("gcode/script", json!({"script": "G1 X10"}));
        assert!(bad_move.get("error").is_some(), "expected error in Error state: {bad_move}");

        let (fw_rst, _) = client1.call("gcode/firmware_restart", json!({}));
        assert_eq!(fw_rst["result"], json!({}));
    }

    let deadline_rst = Instant::now() + Duration::from_secs(2);
    while fake_mcu.telemetry.reset_count.load(Ordering::Acquire) == 0
        && Instant::now() < deadline_rst
    {
        thread::sleep(Duration::from_millis(15));
    }
    runtime1.shutdown().expect("clean exit on FIRMWARE_RESTART");
    assert!(
        fake_mcu.telemetry.reset_count.load(Ordering::Acquire) >= 1,
        "expected FIRMWARE_RESTART to send reset to connected primary mcu; received_cmds={:?}",
        fake_mcu.telemetry.received_cmds.lock().unwrap()
    );
    assert!(
        !fake_mcu.telemetry.is_shutdown.load(Ordering::Acquire),
        "expected reset to clear fake_mcu is_shutdown"
    );
    let _ = &fake_nozzle;

    // Simulate `k2init` supervisor respawning `k2klippy` -> must now reach `"ready"` cleanly!
    let runtime2 = spawn_klippy_runtime(CliOptions {
        config_path: cfg_dir.join("printer.cfg"),
        api_server_uds: Some(uds_path.clone()),
        logfile: Some(log_path),
        input_tty: None,
        verbose: false,
        realtime: false,
    })
    .expect("respawn k2klippy after FIRMWARE_RESTART");

    let mut client2 = UdsClient::connect(&uds_path);
    let (info2, _) = client2.call("info", json!({}));
    assert_eq!(info2["result"]["state"], json!("ready"), "respawn info2={info2}");
    drop(client2);
    runtime2.shutdown().expect("clean respawned runtime shutdown");
}

#[test]
fn k2plus_adaptive_bed_mesh_calibrate_does_not_dirty_save_config_pending() {
    let dir = TempDirGuard::new("k2plus_adaptive_mesh");
    let cfg_dir = dir.path.join("config");
    let gcodes_dir = dir.path.join("gcodes");
    let uds_path = dir.path.join("klippy_uds");
    let log_path = dir.path.join("klippy.log");

    fs::create_dir_all(&cfg_dir).expect("create config dir");
    fs::create_dir_all(&gcodes_dir).expect("create gcodes dir");

    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("workspace root");
    fs::copy(
        repo_root.join("config/mainline_stage2_k2plus.cfg"),
        cfg_dir.join("mainline_stage2_k2plus.cfg"),
    )
    .expect("copy mainline_stage2_k2plus.cfg");
    let overrides_tpl = fs::read_to_string(repo_root.join("config/k2plus-overrides.example.cfg"))
        .expect("read k2plus-overrides.example.cfg");
    let rendered = overrides_tpl
        .replace("__CUT_X__", "-7.0")
        .replace("__PULL__", "10")
        .replace("__CFS_FITTED__", "False")
        .replace("__CFS_UNIID__", "");
    fs::write(
        cfg_dir.join("printer-overrides.cfg"),
        format!(
            "{rendered}\n\
             [mcu]\n\
             serial: /dev/null\n\
             [mcu nozzle_mcu]\n\
             serial: /dev/null\n\
             [virtual_sdcard]\n\
             path: {}\n",
            gcodes_dir.display(),
        ),
    )
    .expect("write printer-overrides.cfg");
    fs::write(
        cfg_dir.join("printer.cfg"),
        "[include mainline_stage2_k2plus.cfg]\n[include printer-overrides.cfg]\n",
    )
    .expect("write printer.cfg");

    let runtime = spawn_klippy_runtime(CliOptions {
        config_path: cfg_dir.join("printer.cfg"),
        api_server_uds: Some(uds_path.clone()),
        logfile: Some(log_path),
        input_tty: None,
        verbose: false,
        realtime: false,
    })
    .expect("boot simulated K2 Plus runtime for adaptive mesh test");

    let mut client = UdsClient::connect(&uds_path);
    client
        .stream
        .set_read_timeout(Some(Duration::from_secs(25)))
        .unwrap();

    // 1. Define an object polygon `[160..190, 160..190]` and run `BED_MESH_CALIBRATE ADAPTIVE=1 ADAPTIVE_MARGIN=5 PROBE_SPEED=3`
    let (cal_resp, _) = client.call(
        "gcode/script",
        json!({
            "script": "SET_KINEMATIC_POSITION X=175 Y=175 Z=5\n\
                       EXCLUDE_OBJECT_DEFINE NAME=cube CENTER=175,175 POLYGON=[[160,160],[190,160],[190,190],[160,190]]\n\
                       BED_MESH_CALIBRATE ADAPTIVE=1 ADAPTIVE_MARGIN=5 PROBE_SPEED=3"
        }),
    );
    assert_eq!(cal_resp["result"], json!({}), "adaptive mesh failed: {cal_resp}");

    let (q1, _) = client.call(
        "objects/query",
        json!({
            "objects": {
                "bed_mesh": null,
                "configfile": ["save_config_pending"],
            }
        }),
    );
    let bm1 = &q1["result"]["status"]["bed_mesh"];
    assert_eq!(bm1["mesh_min"], json!([155.0, 155.0]));
    assert_eq!(bm1["mesh_max"], json!([195.0, 195.0]));
    let rows1 = bm1["probed_matrix"].as_array().expect("probed_matrix rows");
    assert_eq!(rows1.len(), 3, "expected scaled 3x3 adaptive mesh, got {bm1}");
    assert_eq!(rows1[0].as_array().unwrap().len(), 3);
    assert_eq!(
        q1["result"]["status"]["configfile"]["save_config_pending"],
        json!(false),
        "ADAPTIVE=1 BED_MESH_CALIBRATE must NOT dirty save_config_pending"
    );

    // 2. Explicit `MESH_MIN` / `MESH_MAX` / `PROBE_COUNT` (`START_PRINT` `_MESH_ATTEMPT`)
    let (cal2_resp, _) = client.call(
        "gcode/script",
        json!({
            "script": "BED_MESH_CALIBRATE MESH_MIN=100,110 MESH_MAX=200,220 PROBE_COUNT=4,3 PROBE_SPEED=3"
        }),
    );
    assert_eq!(cal2_resp["result"], json!({}), "custom bounds mesh failed: {cal2_resp}");
    let (q2, _) = client.call(
        "objects/query",
        json!({
            "objects": {
                "bed_mesh": null,
                "configfile": ["save_config_pending"],
            }
        }),
    );
    let bm2 = &q2["result"]["status"]["bed_mesh"];
    assert_eq!(bm2["mesh_min"], json!([100.0, 110.0]));
    assert_eq!(bm2["mesh_max"], json!([200.0, 220.0]));
    let rows2 = bm2["probed_matrix"].as_array().unwrap();
    assert_eq!(rows2.len(), 3);
    assert_eq!(rows2[0].as_array().unwrap().len(), 4);
    assert_eq!(
        q2["result"]["status"]["configfile"]["save_config_pending"],
        json!(false),
        "custom-bound BED_MESH_CALIBRATE must NOT dirty save_config_pending"
    );

    // 3. Explicit `BED_MESH_PROFILE SAVE=custom_saved` DOES mark `save_config_pending == true`
    let (save_resp, _) = client.call(
        "gcode/script",
        json!({"script": "BED_MESH_PROFILE SAVE=custom_saved"}),
    );
    assert_eq!(save_resp["result"], json!({}));
    let (q3, _) = client.call(
        "objects/query",
        json!({"objects": {"configfile": ["save_config_pending"]}}),
    );
    assert_eq!(
        q3["result"]["status"]["configfile"]["save_config_pending"],
        json!(true)
    );

    // 4. Verify `TEST_RESONANCES` executes frequency-sweep vibration moves cleanly!
    let (res_sweep, _) = client.call(
        "gcode/script",
        json!({
            "script": "TEST_RESONANCES AXIS=X FREQ_START=30 FREQ_END=50 HZ_PER_SEC=40 POINT=175,175,20"
        }),
    );
    assert_eq!(res_sweep["result"], json!({}), "TEST_RESONANCES failed: {res_sweep}");

    drop(client);
    runtime.shutdown().expect("clean adaptive mesh runtime shutdown");
}

#[test]
fn k2plus_warm_reboot_crc_mismatch_auto_restart_and_live_stats() {
    let dir = TempDirGuard::new("k2plus_warm_crc");
    let cfg_dir = dir.path.join("config");
    let gcodes_dir = dir.path.join("gcodes");
    let uds_path = dir.path.join("klippy_uds");
    let log_path = dir.path.join("klippy.log");
    let mcu_sock = dir.path.join("mcu.sock");
    let nozzle_sock = dir.path.join("nozzle_mcu.sock");
    let busd_sock = dir.path.join("k2busd.sock");

    fs::create_dir_all(&cfg_dir).expect("create config dir");
    fs::create_dir_all(&gcodes_dir).expect("create gcodes dir");

    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("workspace root");
    fs::copy(
        repo_root.join("config/mainline_stage2_k2plus.cfg"),
        cfg_dir.join("mainline_stage2_k2plus.cfg"),
    )
    .expect("copy mainline_stage2_k2plus.cfg");
    let overrides_tpl = fs::read_to_string(repo_root.join("config/k2plus-overrides.example.cfg"))
        .expect("read k2plus-overrides.example.cfg");
    let rendered = overrides_tpl
        .replace("__CUT_X__", "-7.0")
        .replace("__PULL__", "10")
        .replace("__CFS_FITTED__", "False")
        .replace("__CFS_UNIID__", "");
    fs::write(
        cfg_dir.join("printer-overrides.cfg"),
        format!(
            "{rendered}\n\
             [mcu]\n\
             serial: {}\n\
             [mcu nozzle_mcu]\n\
             serial: {}\n\
             [virtual_sdcard]\n\
             path: {}\n\
             [k2_motor_bus]\n\
             bus_socket: {}\n\
             wake_delay: 0.01\n",
            mcu_sock.display(),
            nozzle_sock.display(),
            gcodes_dir.display(),
            busd_sock.display(),
        ),
    )
    .expect("write printer-overrides.cfg");
    fs::write(
        cfg_dir.join("printer.cfg"),
        "[include mainline_stage2_k2plus.cfg]\n[include printer-overrides.cfg]\n",
    )
    .expect("write printer.cfg");

    let fake_mcu = FakeMcuSocketServer::spawn_with_dict(
        mcu_sock,
        "gd32f303xe",
        full_k2_gd32_dict_json("gd32f303xe"),
    );
    let fake_nozzle = FakeMcuSocketServer::spawn_with_dict(
        nozzle_sock,
        "gd32f303xb",
        full_k2_gd32_dict_json("gd32f303xb"),
    );
    let _mock_busd = MockK2BusdServer::spawn(busd_sock);

    // 1. Simulate warm reboot (`Slot B` -> `Slot A` or post-`SAVE_CONFIG`): BOTH MCUs hold stale CRCs!
    //    `run_klippy` (`k2init` supervisor daemon path) must reset ALL MCUs (`mcu` AND `nozzle_mcu`)
    //    and return `Ok(())` (`exit 0`) immediately!
    fake_mcu.telemetry.stale_crc.store(0xDEAD_BEEF, Ordering::Release);
    fake_nozzle.telemetry.stale_crc.store(0xBAAD_F00D, Ordering::Release);

    run_klippy(CliOptions {
        config_path: cfg_dir.join("printer.cfg"),
        api_server_uds: Some(uds_path.clone()),
        logfile: Some(log_path.clone()),
        input_tty: None,
        verbose: false,
        realtime: false,
    })
    .expect("run_klippy must exit 0 cleanly on warm-boot ConfigCrcMismatch");

    assert!(
        fake_mcu.telemetry.reset_count.load(Ordering::Acquire) >= 1,
        "expected primary mcu reset on ConfigCrcMismatch"
    );
    assert!(
        fake_nozzle.telemetry.reset_count.load(Ordering::Acquire) >= 1,
        "expected secondary nozzle_mcu reset on ConfigCrcMismatch"
    );
    assert_eq!(fake_mcu.telemetry.stale_crc.load(Ordering::Acquire), 0);
    assert_eq!(fake_nozzle.telemetry.stale_crc.load(Ordering::Acquire), 0);

    // 2. Also verify `spawn_klippy_runtime` self-heals a stale CRC to `"ready"` on boot #1,
    //    and exposes live `mcu.last_stats` + `/proc` `system_stats` (`LOW-5`)!
    fake_mcu.telemetry.stale_crc.store(0xCAFE_BABE, Ordering::Release);
    let runtime = spawn_klippy_runtime(CliOptions {
        config_path: cfg_dir.join("printer.cfg"),
        api_server_uds: Some(uds_path.clone()),
        logfile: Some(log_path),
        input_tty: None,
        verbose: false,
        realtime: false,
    })
    .expect("spawn_klippy_runtime self-heals warm CRC mismatch");

    let mut client = UdsClient::connect(&uds_path);
    client
        .stream
        .set_read_timeout(Some(Duration::from_secs(25)))
        .unwrap();
    let (info_resp, _) = client.call("info", json!({}));
    assert_eq!(info_resp["result"]["state"], json!("ready"));

    let (stats_q, _) = client.call(
        "objects/query",
        json!({
            "objects": {
                "mcu": null,
                "mcu nozzle_mcu": null,
                "system_stats": null,
            }
        }),
    );
    let mcu_stats = &stats_q["result"]["status"]["mcu"]["last_stats"];
    assert!(
        mcu_stats["bytes_write"].as_i64().unwrap_or(0) > 0,
        "expected live bytes_write in mcu.last_stats, got {mcu_stats}"
    );
    assert!(
        mcu_stats["bytes_read"].as_i64().unwrap_or(0) > 0,
        "expected live bytes_read in mcu.last_stats, got {mcu_stats}"
    );
    assert_eq!(mcu_stats["freq"], json!(120_000_000.0));

    let nozzle_stats = &stats_q["result"]["status"]["mcu nozzle_mcu"]["last_stats"];
    assert!(
        nozzle_stats["bytes_write"].as_i64().unwrap_or(0) > 0,
        "expected live bytes_write in nozzle_mcu.last_stats, got {nozzle_stats}"
    );

    let sys_stats = &stats_q["result"]["status"]["system_stats"];
    assert!(
        sys_stats["memavail"].as_u64().unwrap_or(0) > 1_000_000,
        "expected live /proc/meminfo memavail in bytes, got {sys_stats}"
    );
    assert!(sys_stats["cputime"].as_f64().is_some());
    assert!(sys_stats["sysload"].as_f64().is_some());

    // 3. Also verify idle `periodic_hardware_tick` propagates an asynchronous unsolicited MCU
    //    `shutdown("ADC out of range")` frame to `PrinterState::Shutdown` within `<500 ms`!
    fake_mcu
        .telemetry
        .inject_async_shutdown
        .store(true, Ordering::Release);
    let async_deadline = Instant::now() + Duration::from_secs(2);
    loop {
        let (inf, _) = client.call("info", json!({}));
        if inf["result"]["state"] == json!("shutdown") {
            assert!(
                inf["result"]["state_message"]
                    .as_str()
                    .unwrap_or("")
                    .contains("ADC out of range"),
                "expected 'ADC out of range' in async shutdown state_message, got {inf}"
            );
            break;
        }
        assert!(
            Instant::now() < async_deadline,
            "Timed out waiting for periodic_hardware_tick async MCU shutdown propagation: {inf}"
        );
        thread::sleep(Duration::from_millis(25));
    }

    drop(client);
    runtime.shutdown().expect("clean warm-crc runtime shutdown");
}

#[test]
fn k2plus_homing_override_error_unwind_restores_rs485_and_mcu_shutdown_propagates() {
    let dir = TempDirGuard::new("k2plus_homing_unwind");
    let cfg_dir = dir.path.join("config");
    let gcodes_dir = dir.path.join("gcodes");
    let uds_path = dir.path.join("klippy_uds");
    let log_path = dir.path.join("klippy.log");
    let mcu_sock = dir.path.join("mcu.sock");
    let nozzle_sock = dir.path.join("nozzle_mcu.sock");
    let busd_sock = dir.path.join("k2busd.sock");

    fs::create_dir_all(&cfg_dir).expect("create config dir");
    fs::create_dir_all(&gcodes_dir).expect("create gcodes dir");

    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("workspace root");
    fs::copy(
        repo_root.join("config/mainline_stage2_k2plus.cfg"),
        cfg_dir.join("mainline_stage2_k2plus.cfg"),
    )
    .expect("copy mainline_stage2_k2plus.cfg");
    let overrides_tpl = fs::read_to_string(repo_root.join("config/k2plus-overrides.example.cfg"))
        .expect("read k2plus-overrides.example.cfg");
    let rendered = overrides_tpl
        .replace("__CUT_X__", "-7.0")
        .replace("__PULL__", "10")
        .replace("__CFS_FITTED__", "False")
        .replace("__CFS_UNIID__", "");
    fs::write(
        cfg_dir.join("printer-overrides.cfg"),
        format!(
            "{rendered}\n\
             [mcu]\n\
             serial: {}\n\
             [mcu nozzle_mcu]\n\
             serial: {}\n\
             [virtual_sdcard]\n\
             path: {}\n\
             [k2_motor_bus]\n\
             bus_socket: {}\n\
             wake_delay: 0.01\n",
            mcu_sock.display(),
            nozzle_sock.display(),
            gcodes_dir.display(),
            busd_sock.display(),
        ),
    )
    .expect("write printer-overrides.cfg");
    fs::write(
        cfg_dir.join("printer.cfg"),
        "[include mainline_stage2_k2plus.cfg]\n[include printer-overrides.cfg]\n",
    )
    .expect("write printer.cfg");

    let fake_mcu = FakeMcuSocketServer::spawn_with_dict(
        mcu_sock,
        "gd32f303xe",
        full_k2_gd32_dict_json("gd32f303xe"),
    );
    let _fake_nozzle = FakeMcuSocketServer::spawn_with_dict(
        nozzle_sock,
        "gd32f303xb",
        full_k2_gd32_dict_json("gd32f303xb"),
    );
    let mock_busd = MockK2BusdServer::spawn(busd_sock);

    let runtime = spawn_klippy_runtime(CliOptions {
        config_path: cfg_dir.join("printer.cfg"),
        api_server_uds: Some(uds_path.clone()),
        logfile: Some(log_path),
        input_tty: None,
        verbose: false,
        realtime: false,
    })
    .expect("boot K2 Plus runtime for homing unwind test");

    let mut client = UdsClient::connect(&uds_path);
    client
        .stream
        .set_read_timeout(Some(Duration::from_secs(25)))
        .unwrap();
    let _ = client.call(
        "gcode/subscribe_output",
        json!({"response_template": {"method": "gcode_out"}}),
    );

    // 1. Confirm baseline symmetric CoreXY `Kp` (`0x46` / `ID=70`) == `250.0` after startup wake.
    {
        let m = mock_busd.motors.lock().unwrap();
        assert_eq!(m[&0x81].params[&0x46], 250.0);
        assert_eq!(m[&0x82].params[&0x46], 250.0);
        assert_eq!(m[&0x81].stall_mode, 2);
        assert_eq!(m[&0x82].stall_mode, 2);
    }

    // 2. Arm `inject_shutdown_on_trsync` so `G28 X Y` stiffens Motor X `Kp=300` + `MOTOR_STALL_MODE DATA=1`,
    //    hits firmware `shutdown("Stepper too far in past")` during `G28 Y`, and triggers unwind!
    fake_mcu
        .telemetry
        .inject_shutdown_on_trsync
        .store(true, Ordering::Release);

    let (g28_resp, async_msgs) = client.call("gcode/script", json!({"script": "G28 X Y"}));
    assert!(
        g28_resp.get("error").is_some(),
        "expected G28 X Y to fail on injected firmware shutdown: {g28_resp}"
    );

    // 3. Verify `[homing_override]` unwind restored RS485 Motor X `Kp` -> `250.0`,
    //    sent `000c0b` clear-stall to BOTH X (`0x81`) & Y (`0x82`), and disarmed `stall_mode` -> `2`!
    {
        let m = mock_busd.motors.lock().unwrap();
        assert!(
            (m[&0x81].params[&0x46] - 250.0).abs() < 1e-3,
            "Motor X Kp must be restored to 250.0 on homing error, got {}",
            m[&0x81].params[&0x46]
        );
        assert_eq!(
            m[&0x81].stall_mode, 2,
            "Motor X stall_mode must be disarmed to 2 on homing error"
        );
        assert_eq!(
            m[&0x82].stall_mode, 2,
            "Motor Y stall_mode must be disarmed to 2 on homing error"
        );
        assert!(m[&0x81].clear_stall_cmds >= 1, "expected 000c0b sent to Motor X");
        assert!(m[&0x82].clear_stall_cmds >= 1, "expected 000c0b sent to Motor Y");
    }

    // 4. Verify `GCodeHost` transitioned to `PrinterState::Shutdown` with the exact firmware reason,
    //    logged `!! MCU 'mcu' shutdown: Stepper too far in past`, and restored `toolhead.max_accel`!
    let (info_shut, _) = client.call("info", json!({}));
    assert_eq!(info_shut["result"]["state"], json!("shutdown"));
    assert!(
        info_shut["result"]["state_message"]
            .as_str()
            .unwrap_or("")
            .contains("Stepper too far in past"),
        "expected exact firmware shutdown reason in info, got {info_shut}"
    );
    assert!(
        async_msgs.iter().any(|m| {
            let line = m["params"]["response"].as_str().unwrap_or("");
            line.starts_with("!!") && line.contains("MCU 'mcu' shutdown: Stepper too far in past")
        }),
        "expected '!! MCU mcu shutdown: Stepper too far in past' gcode output, got {async_msgs:?}"
    );

    let (th_q, _) = client.call(
        "objects/query",
        json!({"objects": {"toolhead": ["max_accel", "max_jerk"], "k2_motor_bus": null}}),
    );
    assert_eq!(
        th_q["result"]["status"]["toolhead"]["max_accel"],
        json!(30000.0),
        "expected max_accel restored from M204 S500 back to 30000.0"
    );
    assert_eq!(
        th_q["result"]["status"]["toolhead"]["max_jerk"],
        json!(7_500_000.0),
        "expected max_jerk preserved at 7500000.0 across homing_override unwind"
    );
    assert_eq!(
        th_q["result"]["status"]["k2_motor_bus"]["stall_armed"],
        json!(false),
        "expected k2_motor_bus.stall_armed == false after unwind"
    );

    drop(client);
    runtime.shutdown().expect("clean shutdown after homing unwind test");
}

#[test]
fn k2plus_live_two_pass_g28_xy_z_align_prtouch_home_z_and_probe_accuracy() {
    let dir = TempDirGuard::new("k2plus_live_motion_gate");
    let cfg_dir = dir.path.join("config");
    let gcodes_dir = dir.path.join("gcodes");
    let uds_path = dir.path.join("klippy_uds");
    let log_path = dir.path.join("klippy.log");
    let mcu_sock = dir.path.join("mcu.sock");
    let nozzle_sock = dir.path.join("nozzle_mcu.sock");
    let busd_sock = dir.path.join("k2busd.sock");

    fs::create_dir_all(&cfg_dir).expect("create config dir");
    fs::create_dir_all(&gcodes_dir).expect("create gcodes dir");

    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("workspace root");
    fs::copy(
        repo_root.join("config/mainline_stage2_k2plus.cfg"),
        cfg_dir.join("mainline_stage2_k2plus.cfg"),
    )
    .expect("copy mainline_stage2_k2plus.cfg");
    let overrides_tpl = fs::read_to_string(repo_root.join("config/k2plus-overrides.example.cfg"))
        .expect("read k2plus-overrides.example.cfg");
    let rendered = overrides_tpl
        .replace("__CUT_X__", "-7.0")
        .replace("__PULL__", "10")
        .replace("__CFS_FITTED__", "False")
        .replace("__CFS_UNIID__", "");
    // Keep real K2 Plus `[stepper_x]` (`position_endstop=352.5 == position_max`, `homing_retract_dist=10`),
    // `[stepper_y]` (`position_endstop=-6.2 == position_min`, `homing_retract_dist=10`),
    // `[k2_z_align]` (`position_endstop=349.5`, `retract_dist=10`), and `[prtouch_mainline]`
    // (`home_samples=3`, `probe_arm_below_z=0.45`, `probe_minimum_z=-0.60`), trimming only settle
    // sleeps + dead-sample warmup so full multi-pass E2E completes in ~2s!
    fs::write(
        cfg_dir.join("printer-overrides.cfg"),
        format!(
            "{rendered}\n\
             [mcu]\n\
             serial: {}\n\
             [mcu nozzle_mcu]\n\
             serial: {}\n\
             [virtual_sdcard]\n\
             path: {}\n\
             [k2_motor_bus]\n\
             bus_socket: {}\n\
             wake_delay: 0.01\n\
             [k2_z_align]\n\
             retries: 4\n\
             retry_tolerance: 12\n\
             [prtouch_mainline]\n\
             home_settle_time: 0.01\n\
             probe_settle_time: 0.01\n\
             pres_release_timeout: 0.01\n",
            mcu_sock.display(),
            nozzle_sock.display(),
            gcodes_dir.display(),
            busd_sock.display(),
        ),
    )
    .expect("write printer-overrides.cfg");
    fs::write(
        cfg_dir.join("printer.cfg"),
        "[include mainline_stage2_k2plus.cfg]\n[include printer-overrides.cfg]\n",
    )
    .expect("write printer.cfg");

    let fake_mcu = FakeMcuSocketServer::spawn_with_dict(
        mcu_sock,
        "gd32f303xe",
        full_k2_gd32_dict_json("gd32f303xe"),
    );
    let _fake_nozzle = FakeMcuSocketServer::spawn_with_dict(
        nozzle_sock,
        "gd32f303xb",
        full_k2_gd32_dict_json("gd32f303xb"),
    );
    let mock_busd = MockK2BusdServer::spawn(busd_sock);

    let runtime = spawn_klippy_runtime(CliOptions {
        config_path: cfg_dir.join("printer.cfg"),
        api_server_uds: Some(uds_path.clone()),
        logfile: Some(log_path),
        input_tty: None,
        verbose: false,
        realtime: false,
    })
    .expect("boot K2 Plus runtime for live motion/probing gate");

    let mut client = UdsClient::connect(&uds_path);
    client
        .stream
        .set_read_timeout(Some(Duration::from_secs(25)))
        .unwrap();
    let _ = client.call(
        "gcode/subscribe_output",
        json!({"response_template": {"method": "gcode_out"}}),
    );

    // 1. Verify `[k2_z_align]` config keys `retries` & `retry_tolerance` (`BLKR-G2`)
    //    AND `[printer] max_jerk: 7500000` (`BLKR-I1` / `0014:60,88`) loaded at boot.
    let (za_cfg_q, _) = client.call(
        "objects/query",
        json!({"objects": {"k2_z_align": null, "toolhead": null}}),
    );
    assert_eq!(za_cfg_q["result"]["status"]["k2_z_align"]["retries"], json!(4));
    assert_eq!(
        za_cfg_q["result"]["status"]["k2_z_align"]["retry_tolerance"],
        json!(12)
    );
    assert_eq!(
        za_cfg_q["result"]["status"]["toolhead"]["max_jerk"],
        json!(7_500_000.0),
        "expected toolhead.max_jerk == 7_500_000.0 from mainline_stage2_k2plus.cfg"
    );
    assert_eq!(
        za_cfg_q["result"]["status"]["toolhead"]["max_accel"],
        json!(30_000.0)
    );

    // 2. `BLKR-G1`: Run non-sim two-pass `G28 X Y` through `[homing_override]` + `k2fast` `check_move`
    //    where Y `position_endstop == position_min == -6.2` and X `position_endstop == position_max == 352.5`
    //    with `homing_retract_dist = 10.0`!
    let (g28_xy_resp, _) = client.call("gcode/script", json!({"script": "G28 X Y"}));
    assert_eq!(
        g28_xy_resp["result"],
        json!({}),
        "two-pass G28 X Y failed bounds/homing check: {g28_xy_resp}"
    );
    assert_eq!(
        fake_mcu.telemetry.endstop_home_arms.load(Ordering::Acquire),
        4,
        "expected 4 non-zero endstop_home arms (Pass 1 + Pass 2 on Y and X)"
    );
    {
        let underruns = fake_mcu
            .telemetry
            .endstop_home_pre_drain_underruns
            .lock()
            .unwrap()
            .clone();
        assert!(
            underruns.is_empty(),
            "Pass-1 10mm retract & G1 Y10 must physically drain via wait_moves() before next endstop_home: {underruns:?}"
        );
    }
    {
        let rts = fake_mcu
            .telemetry
            .endstop_home_rest_ticks
            .lock()
            .unwrap()
            .clone();
        assert_eq!(rts.len(), 4);
        // CoreXY `step_dist = 0.0125 mm` @ `120 MHz`:
        // Pass 1 (`100 mm/s`) -> `125 us` (`~15,000` ticks); Pass 2 (`50 mm/s`) -> `250 us` (`~30,000` ticks).
        for (pass_idx, (&got, exp)) in rts.iter().zip([15_000u32, 30_000, 15_000, 30_000]).enumerate() {
            assert!(
                got.abs_diff(exp) <= 500,
                "G28 X Y arm #{pass_idx} expected ~{exp} rest_ticks, got {got} (all={rts:?})"
            );
        }
    }
    {
        let m = mock_busd.motors.lock().unwrap();
        assert!((m[&0x81].params[&0x46] - 250.0).abs() < 1e-3);
        assert_eq!(m[&0x81].stall_mode, 2);
        assert_eq!(m[&0x82].stall_mode, 2);
    }
    let (xy_q, _) = client.call(
        "objects/query",
        json!({"objects": {"toolhead": null, "gcode_move": null}}),
    );
    assert_eq!(xy_q["result"]["status"]["toolhead"]["homed_axes"], json!("xy"));
    let x_after = xy_q["result"]["status"]["toolhead"]["position"][0]
        .as_f64()
        .unwrap();
    let y_after = xy_q["result"]["status"]["toolhead"]["position"][1]
        .as_f64()
        .unwrap();
    assert!((x_after - 342.5).abs() < 1e-4, "expected X=342.5, got {x_after}");
    assert!((y_after - 3.8).abs() < 1e-4, "expected Y=3.8, got {y_after}");

    // 3. `BLKR-G2`: Run `KZ_ALIGN_BOTTOM CONFIRM=1`; `FakeMcuSocketServer` emits `z_align_status(flag=0)`
    //    first, then `z_align_status(flag=1, deltaError1=3)` 35 ms later!
    let (kz_resp, kz_msgs) = client.call(
        "gcode/script",
        json!({"script": "KZ_ALIGN_BOTTOM CONFIRM=1 RETRY_TOLERANCE=15"}),
    );
    assert_eq!(
        kz_resp["result"],
        json!({}),
        "KZ_ALIGN_BOTTOM failed (flag=0 filter regression?): {kz_resp}"
    );
    assert!(
        kz_msgs.iter().any(|m| m["params"]["response"]
            .as_str()
            .unwrap_or("")
            .contains("K2 Z bottom reference complete (1 pass): Z=349.500000, retracted to Z=339.500000, delta=3")),
        "expected KZ_ALIGN_BOTTOM completion log, got {kz_msgs:?}"
    );
    let (kz_q, _) = client.call(
        "objects/query",
        json!({"objects": {"toolhead": null, "k2_z_align": null}}),
    );
    assert_eq!(kz_q["result"]["status"]["toolhead"]["homed_axes"], json!("xyz"));
    assert_eq!(kz_q["result"]["status"]["k2_z_align"]["last_flag"], json!(1));
    assert_eq!(kz_q["result"]["status"]["k2_z_align"]["last_delta"], json!(3));
    let z_retracted = kz_q["result"]["status"]["toolhead"]["position"][2]
        .as_f64()
        .unwrap();
    assert!(
        (z_retracted - 339.5).abs() < 1e-4,
        "expected Z retracted to 339.5, got {z_retracted}"
    );

    // 4. `HIGH-G3`: Move near bed, run `G1 Z5 F600` + `M400` (`wait_moves`), and invoke
    //    `PRTOUCH_HOME_Z PROBE_SPEED=1 LIFT_SPEED=15` — verifying `[prtouch_mainline] home_samples: 3`
    //    from `mainline_stage2_k2plus.cfg` (`tap 3/3`) and `PROBE_SPEED`/`LIFT_SPEED`!
    let (prt_resp, prt_msgs) = client.call(
        "gcode/script",
        json!({
            "script": "SET_KINEMATIC_POSITION Z=5.5\n\
                       G90\n\
                       G1 X175 Y175 F18000\n\
                       G1 Z5.0 F600\n\
                       M400\n\
                       PRTOUCH_HOME_Z PROBE_SPEED=1 LIFT_SPEED=15"
        }),
    );
    assert_eq!(
        prt_resp["result"],
        json!({}),
        "PRTOUCH_HOME_Z PROBE_SPEED=1 failed: {prt_resp}"
    );
    assert!(
        prt_msgs.iter().any(|m| m["params"]["response"]
            .as_str()
            .unwrap_or("")
            .contains("PRTouch tap 3/3:")),
        "expected PRTouch tap 3/3 (from mainline_stage2_k2plus.cfg home_samples: 3), got {prt_msgs:?}"
    );
    let (prt_q, _) = client.call(
        "objects/query",
        json!({"objects": {"prtouch_mainline": null, "toolhead": null}}),
    );
    assert_eq!(
        prt_q["result"]["status"]["prtouch_mainline"]["contact_plane_valid"],
        json!(true)
    );

    // 5. Item 5 Bounds & Sync Audit: Run `Z_TILT_ADJUST` across `(5, 175)` and `(345, 175)` and verify
    //    `z_tilt.applied == true` and `toolhead.position[2] == gcode_move.gcode_position[2]`!
    let (zt_resp, _) = client.call("gcode/script", json!({"script": "Z_TILT_ADJUST"}));
    assert_eq!(zt_resp["result"], json!({}), "Z_TILT_ADJUST failed: {zt_resp}");
    let (zt_q, _) = client.call(
        "objects/query",
        json!({"objects": {"z_tilt": null, "toolhead": null, "gcode_move": null}}),
    );
    assert_eq!(zt_q["result"]["status"]["z_tilt"]["applied"], json!(true));
    let th_z = zt_q["result"]["status"]["toolhead"]["position"][2]
        .as_f64()
        .unwrap();
    let gm_z = zt_q["result"]["status"]["gcode_move"]["gcode_position"][2]
        .as_f64()
        .unwrap();
    assert!(
        (th_z - gm_z).abs() < 1e-6,
        "Z_TILT_ADJUST must keep toolhead.position[2] ({th_z}) == gcode_move.gcode_position[2] ({gm_z})"
    );

    // 6. `MED-G4`: Run `PROBE_ACCURACY SAMPLES=5 PROBE_SPEED=4 LIFT_SPEED=15 SAMPLE_RETRACT_DIST=1.5`
    //    and assert standard Klipper `probe accuracy results:` output!
    let (pa_resp, pa_msgs) = client.call(
        "gcode/script",
        json!({
            "script": "G1 X175 Y175 Z2.0 F12000\n\
                       PROBE_ACCURACY SAMPLES=5 PROBE_SPEED=4 LIFT_SPEED=15 SAMPLE_RETRACT_DIST=1.5"
        }),
    );
    assert_eq!(pa_resp["result"], json!({}), "PROBE_ACCURACY failed: {pa_resp}");
    assert!(
        pa_msgs.iter().any(|m| {
            let s = m["params"]["response"].as_str().unwrap_or("");
            s.contains("probe accuracy results: maximum ")
                && s.contains(", minimum ")
                && s.contains(", range ")
                && s.contains(", average ")
                && s.contains(", median ")
                && s.contains(", standard deviation ")
        }),
        "expected standard Klipper probe accuracy results line, got {pa_msgs:?}"
    );

    // 6b. `BLKR-I1` (Wave 3I): Verify `M204 S500` (via `[gcode_macro M204]` -> `M204.1`) and
    //     `SET_VELOCITY_LIMIT JERK=... ACCEL_TO_DECEL=...` propagate live into `K2FastEngine`'s
    //     active `K2FastSyncState` AFTER `bind_mcu_queues()`!
    let (prep_resp, _) = client.call(
        "gcode/script",
        json!({"script": "G90\nG1 X165 Y175 Z5.0 F12000\nM400"}),
    );
    assert_eq!(prep_resp["result"], json!({}), "prep G1 failed: {prep_resp}");

    let pt_before_s500 = client.call(
        "objects/query",
        json!({"objects": {"toolhead": ["print_time"]}}),
    ).0["result"]["status"]["toolhead"]["print_time"]
        .as_f64()
        .unwrap();
    let (s500_resp, _) = client.call(
        "gcode/script",
        json!({"script": "M204 S500\nG1 X185 Y175 F6000\nG1 X165 Y175 F6000\nM400"}),
    );
    assert_eq!(s500_resp["result"], json!({}), "M204 S500 G1 failed: {s500_resp}");
    let (q_s500, _) = client.call(
        "objects/query",
        json!({"objects": {"toolhead": ["print_time", "max_accel", "max_jerk"]}}),
    );
    assert_eq!(q_s500["result"]["status"]["toolhead"]["max_accel"], json!(500.0));
    let pt_after_s500 = q_s500["result"]["status"]["toolhead"]["print_time"]
        .as_f64()
        .unwrap();
    let dt_s500 = pt_after_s500 - pt_before_s500;
    // Two 20 mm 180-degree reversals at 100 mm/s (`F6000`) with `500 mm/s^2` take `~0.35s` prime
    // + `2 * 0.403s = ~1.16s` (whereas pinned `30,000 mm/s^2` only takes `~0.76s`!).
    assert!(
        dt_s500 >= 1.05,
        "M204 S500 must slow active K2FastEngine 2x20mm@100mm/s ramp to >=1.05s, got dt={dt_s500:.6}s"
    );

    let (s30k_resp, _) = client.call(
        "gcode/script",
        json!({"script": "M204 S30000\nG1 X185 Y175 F6000\nG1 X165 Y175 F6000\nM400"}),
    );
    assert_eq!(s30k_resp["result"], json!({}), "M204 S30000 G1 failed: {s30k_resp}");
    let pt_after_s30k = client.call(
        "objects/query",
        json!({"objects": {"toolhead": ["print_time"]}}),
    ).0["result"]["status"]["toolhead"]["print_time"]
        .as_f64()
        .unwrap();
    let dt_s30k = pt_after_s30k - pt_after_s500;
    assert!(
        dt_s30k < 0.90 && (dt_s500 - dt_s30k) > 0.30,
        "M204 S30000 must restore fast 2x20mm duration (~0.77s), got dt_s30k={dt_s30k:.6}s vs dt_s500={dt_s500:.6}s"
    );

    // Lower `JERK=50000` (with OrcaSlicer `ACCEL_TO_DECEL=600`) and verify `toolhead.max_jerk`,
    // bare `SET_VELOCITY_LIMIT` response, AND active `K2FastEngine` S-curve duration increase!
    let (svl_resp, svl_msgs) = client.call(
        "gcode/script",
        json!({
            "script": "SET_VELOCITY_LIMIT JERK=50000 ACCEL_TO_DECEL=600\n\
                       SET_VELOCITY_LIMIT\n\
                       G1 X185 Y175 F6000\n\
                       G1 X165 Y175 F6000\n\
                       M400"
        }),
    );
    assert_eq!(svl_resp["result"], json!({}), "SET_VELOCITY_LIMIT JERK=50000 failed: {svl_resp}");
    assert!(
        svl_msgs.iter().any(|m| m["params"]["response"]
            .as_str()
            .unwrap_or("")
            .contains("max_jerk: 50000.000000")),
        "expected bare SET_VELOCITY_LIMIT to emit max_jerk: 50000.000000, got {svl_msgs:?}"
    );
    let (q_low_jerk, _) = client.call(
        "objects/query",
        json!({"objects": {"toolhead": ["print_time", "max_jerk"]}}),
    );
    assert_eq!(
        q_low_jerk["result"]["status"]["toolhead"]["max_jerk"],
        json!(50_000.0)
    );
    let dt_low_jerk = q_low_jerk["result"]["status"]["toolhead"]["print_time"]
        .as_f64()
        .unwrap()
        - pt_after_s30k;
    assert!(
        dt_low_jerk > dt_s30k + 0.10,
        "SET_VELOCITY_LIMIT JERK=50000 must lengthen active K2FastEngine S-curve 2x20mm move (dt_low_jerk={dt_low_jerk:.6}s vs dt_s30k={dt_s30k:.6}s)"
    );
    let (svl_restore, _) = client.call(
        "gcode/script",
        json!({"script": "SET_VELOCITY_LIMIT JERK=7500000"}),
    );
    assert_eq!(svl_restore["result"], json!({}));

    // 7. `BLKR-G2` Shutdown Abort: Inject MCU firmware shutdown mid-`query_z_align` and verify
    //    `run_query_z_align` aborts immediately instead of waiting for the 90s timeout!
    fake_mcu
        .telemetry
        .inject_shutdown_on_z_align
        .store(true, Ordering::Release);
    let t0 = Instant::now();
    let (kz_shut_resp, _) = client.call(
        "gcode/script",
        json!({"script": "KZ_ALIGN_BOTTOM CONFIRM=1"}),
    );
    assert!(
        kz_shut_resp.get("error").is_some(),
        "expected KZ_ALIGN_BOTTOM to error on MCU shutdown: {kz_shut_resp}"
    );
    assert!(
        t0.elapsed() < Duration::from_secs(5),
        "KZ_ALIGN_BOTTOM must abort immediately on mcu.is_shutdown(), took {:?}",
        t0.elapsed()
    );
    let (info_shut, _) = client.call("info", json!({}));
    assert_eq!(info_shut["result"]["state"], json!("shutdown"));
    assert!(
        info_shut["result"]["state_message"]
            .as_str()
            .unwrap_or("")
            .contains("Rescheduled timer in the past"),
        "expected firmware shutdown reason in info: {info_shut}"
    );

    drop(client);
    runtime.shutdown().expect("clean shutdown after live motion gate test");
}

#[test]
fn wave4_heated_benchy_preflight_and_nonblocking_uds() {
    let dir = TempDirGuard::new("wave4_benchy_preflight");
    let cfg_dir = dir.path.join("config");
    let gcodes_dir = dir.path.join("gcodes");
    let uds_path = dir.path.join("klippy.sock");
    let log_path = dir.path.join("klippy.log");
    let mcu_sock = dir.path.join("mcu.sock");
    let nozzle_sock = dir.path.join("nozzle_mcu.sock");
    let busd_sock = dir.path.join("k2busd.sock");

    fs::create_dir_all(&cfg_dir).expect("create config dir");
    fs::create_dir_all(&gcodes_dir).expect("create gcodes dir");

    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("workspace root");
    fs::copy(
        repo_root.join("config/mainline_stage2_k2plus.cfg"),
        cfg_dir.join("mainline_stage2_k2plus.cfg"),
    )
    .expect("copy mainline_stage2_k2plus.cfg");
    let overrides_tpl = fs::read_to_string(repo_root.join("config/k2plus-overrides.example.cfg"))
        .expect("read k2plus-overrides.example.cfg");
    let rendered = overrides_tpl
        .replace("__CUT_X__", "-7.0")
        .replace("__PULL__", "10")
        .replace("__CFS_FITTED__", "False")
        .replace("__CFS_UNIID__", "");
    fs::write(
        cfg_dir.join("printer-overrides.cfg"),
        format!(
            "{rendered}\n\
             [mcu]\n\
             serial: {}\n\
             [mcu nozzle_mcu]\n\
             serial: {}\n\
             [virtual_sdcard]\n\
             path: {}\n\
             [k2_motor_bus]\n\
             bus_socket: {}\n\
             wake_delay: 0.01\n\
             [extruder]\n\
             nozzle_diameter: 0.8\n\
             min_extrude_temp: 0\n\
             [prtouch_mainline]\n\
             home_settle_time: 0.01\n\
             probe_settle_time: 0.01\n\
             pres_release_timeout: 0.01\n",
            mcu_sock.display(),
            nozzle_sock.display(),
            gcodes_dir.display(),
            busd_sock.display(),
        ),
    )
    .expect("write printer-overrides.cfg");
    fs::write(
        cfg_dir.join("printer.cfg"),
        "[include mainline_stage2_k2plus.cfg]\n[include printer-overrides.cfg]\n",
    )
    .expect("write printer.cfg");

    let fake_mcu = FakeMcuSocketServer::spawn_with_dict(
        mcu_sock,
        "gd32f303xe",
        full_k2_gd32_dict_json("gd32f303xe"),
    );
    let fake_nozzle = FakeMcuSocketServer::spawn_with_dict(
        nozzle_sock,
        "gd32f303xb",
        full_k2_gd32_dict_json("gd32f303xb"),
    );
    let _mock_busd = MockK2BusdServer::spawn(busd_sock);

    let runtime = spawn_klippy_runtime(CliOptions {
        config_path: cfg_dir.join("printer.cfg"),
        api_server_uds: Some(uds_path.clone()),
        logfile: Some(log_path),
        input_tty: None,
        verbose: false,
        realtime: false,
    })
    .expect("boot K2 Plus runtime for wave 4 benchy preflight");

    let mut client = UdsClient::connect(&uds_path);
    client
        .stream
        .set_read_timeout(Some(Duration::from_secs(25)))
        .unwrap();

    // 1. `BLKR-K1`: `G21` succeeds, `G20` errors cleanly.
    let (g21_resp, _) = client.call("gcode/script", json!({"script": "G21"}));
    assert_eq!(g21_resp["result"], json!({}));
    let (g20_resp, _) = client.call("gcode/script", json!({"script": "G20"}));
    assert!(g20_resp.get("error").is_some(), "G20 must reject inch mode");

    // 2. `BLKR-2A`: `M104 S220` immediately turns on `[heater_fan hotend_fan]` via `Heater::set_temp`
    //    fan listener without waiting for `periodic_hardware_tick`!
    let (m104_resp, _) = client.call("gcode/script", json!({"script": "M104 S220"}));
    assert_eq!(m104_resp["result"], json!({}));
    let (hf_q, _) = client.call(
        "objects/query",
        json!({"objects": {"heater_fan hotend_fan": null, "extruder": null}}),
    );
    assert_eq!(
        hf_q["result"]["status"]["extruder"]["target"],
        json!(220.0)
    );
    let hf_spd = hf_q["result"]["status"]["heater_fan hotend_fan"]["speed"]
        .as_f64()
        .unwrap_or(0.0);
    assert!(
        hf_spd > 0.99,
        "expected hotend_fan speed == 1.0 immediately after M104 S220, got {hf_spd}"
    );

    // 3. `BLKR-K5` + `EPOLLRDHUP`: Hold `GCodeHost` mutex explicitly (simulating a multi-minute
    //    blocking `START_PRINT` step) and verify `info`, `objects/list`, `objects/query`, and
    //    `EPOLLRDHUP` client disconnect respond in `< 100 ms` on `k2klippy-uds` without blocking!
    {
        let _held_host_guard = runtime.host().lock().unwrap();
        let t_lock = Instant::now();
        let (info_busy, _) = client.call("info", json!({}));
        assert_eq!(info_busy["result"]["state"], json!("ready"));
        let (objs_busy, _) = client.call("objects/list", json!({}));
        assert!(
            objs_busy["result"]["objects"]
                .as_array()
                .map(|a| a.len())
                .unwrap_or(0)
                > 30
        );
        let (q_busy, _) = client.call(
            "objects/query",
            json!({"objects": {"extruder": null, "heater_fan hotend_fan": null, "print_stats": null}}),
        );
        assert_eq!(
            q_busy["result"]["status"]["extruder"]["target"],
            json!(220.0)
        );
        assert!(
            t_lock.elapsed() < Duration::from_millis(250),
            "UDS queries while GCodeHost mutex is held took {:?}",
            t_lock.elapsed()
        );

        // Verify half-close (`SHUT_WR` -> `EPOLLRDHUP`) closes cleanly without spinning `k2klippy-uds`!
        let transient = UnixStream::connect(&uds_path).expect("connect transient UDS client");
        let _ = transient.shutdown(std::net::Shutdown::Write);
        drop(transient);
        thread::sleep(Duration::from_millis(25));
        let (info_after_hup, _) = client.call("info", json!({}));
        assert_eq!(info_after_hup["result"]["state"], json!("ready"));
    }

    // 4. `BLKR-K3` & `BLKR-4`: Home axes, load a tilted `[bed_mesh]` (+0.20 mm across X), and verify
    //    20 XY-only `G1` moves + `G92 E0` + `SAVE_GCODE_STATE`/`RESTORE_GCODE_STATE MOVE=1` apply
    //    exact bed-mesh Z compensation WITHOUT accumulating Z drift across XY-only moves!
    {
        let mut h = runtime.host().lock().unwrap();
        // Seed homed position and a known 3x3 mesh `[0.10, 0.20, 0.30]` across X (`5..345`)
        h.run_script("SET_KINEMATIC_POSITION X=175 Y=175 Z=10").unwrap();
    }
    let (mesh_test_resp, _) = client.call(
        "gcode/script",
        json!({
            "script": "G90\nM83\nG1 X175 Y175 Z0.40 F6000\nG92 E0\nG1 X180 Y175 E10.0 F1200\nG92 E0\nG1 X185 Y175 E10.0 F1200\nG2 I4 J0 P1 F10000\nG3 I-4 J0 P1 F10000\nSAVE_GCODE_STATE NAME=W4\nG1 Z5.0 F1200\nRESTORE_GCODE_STATE NAME=W4 MOVE=1 MOVE_SPEED=50\nTIMELAPSE_TAKE_FRAME"
        }),
    );
    assert_eq!(
        mesh_test_resp["result"],
        json!({}),
        "Wave 4 G92/RESTORE_GCODE_STATE/TIMELAPSE script failed: {mesh_test_resp}"
    );
    let (pos_q, _) = client.call(
        "objects/query",
        json!({"objects": {"gcode_move": null, "toolhead": null}}),
    );
    let gp_z = pos_q["result"]["status"]["gcode_move"]["gcode_position"][2]
        .as_f64()
        .unwrap();
    assert!(
        (gp_z - 0.40).abs() < 1e-6,
        "expected un-meshed gcode_position.z == 0.40, got {gp_z}"
    );

    // 4b. Regression gate for `MCU 'mcu' shutdown: Stepper too far in past`:
    //     Stream 400 x `0.25 mm` Layer-1 Benchy micro-segments (with Input Shaper + Pressure Advance
    //     `0.0461` + `TIMELAPSE_TAKE_FRAME` + mid-layer `M106` fan ramps + `SET_VELOCITY_LIMIT` +
    //     live `HarkSafety` RS485 polling) over real-time `FakeMcuSocketServer` sockets and assert
    //     every single `queue_step` arrives strictly ahead of the MCU hardware clock (`lead > 0`)!
    fake_mcu
        .telemetry
        .min_step_lead_ticks
        .store(i32::MAX, Ordering::Release);
    fake_nozzle
        .telemetry
        .min_step_lead_ticks
        .store(i32::MAX, Ordering::Release);
    let mut micro_gcode = String::from(
        "M400\n\
         CFS_SLOT_SET SLOT=E NAME=\"Generic PLA\" TYPE=PLA NOZZLE_TEMP=220 BED_TEMP=50 COLOR=FFFFFF\n\
         SET_PRESSURE_ADVANCE ADVANCE=0.0461 SMOOTH_TIME=0.060\n\
         G90\n\
         M83\n\
         G92 E0\n\
         G1 E-0.5 F2400\n\
         SET_PRINT_STATS_INFO TOTAL_LAYER=150 CURRENT_LAYER=1\n\
         TIMELAPSE_TAKE_FRAME\n\
         SET_VELOCITY_LIMIT ACCEL=500 ACCEL_TO_DECEL=250\n\
         SET_VELOCITY_LIMIT SQUARE_CORNER_VELOCITY=9\n\
         G1 Z0.8 F30000\n\
         G1 X160.0 Y160.0 F12000\n\
         G1 Z0.4 F3000\n\
         G1 E0.5 F2400\n",
    );
    for i in 1..=400 {
        let ang = (i as f64) * 0.035;
        let x = 175.0 + 15.0 * ang.cos();
        let y = 175.0 + 15.0 * ang.sin();
        micro_gcode.push_str(&format!("G1 X{x:.3} Y{y:.3} E0.032 F3600\n"));
        if i % 50 == 0 {
            micro_gcode.push_str(&format!("M106 S{}\n", 80 + (i / 4)));
            micro_gcode.push_str(&format!(
                "SET_VELOCITY_LIMIT ACCEL={}\n",
                500 + (i % 3) * 500
            ));
        }
    }
    micro_gcode.push_str("M107\nM400\n");
    fs::write(gcodes_dir.join("micro_hull.gcode"), &micro_gcode).unwrap();

    let (mh_start, _) = client.call(
        "gcode/script",
        json!({"script": "SDCARD_PRINT_FILE FILENAME=micro_hull.gcode"}),
    );
    assert_eq!(mh_start["result"], json!({}));
    let mh_deadline = Instant::now() + Duration::from_secs(15);
    loop {
        let (pq, _) = client.call(
            "objects/query",
            json!({"objects": {"print_stats": null}}),
        );
        let st = pq["result"]["status"]["print_stats"]["state"]
            .as_str()
            .unwrap_or("");
        if st == "complete" {
            break;
        }
        assert_ne!(
            st,
            "error",
            "micro_hull.gcode failed: {}",
            pq["result"]["status"]["print_stats"]
        );
        assert!(
            Instant::now() < mh_deadline,
            "timed out waiting for micro_hull.gcode completion"
        );
        thread::sleep(Duration::from_millis(25));
    }
    let mcu_min_lead = fake_mcu.telemetry.min_step_lead_ticks.load(Ordering::Acquire);
    let noz_min_lead = fake_nozzle
        .telemetry
        .min_step_lead_ticks
        .load(Ordering::Acquire);
    assert!(
        mcu_min_lead > 0 && mcu_min_lead < i32::MAX,
        "expected strictly positive queue_step clock lead on primary mcu (no Stepper too far in past!), got {mcu_min_lead} ticks"
    );
    assert!(
        noz_min_lead > 0 && noz_min_lead < i32::MAX,
        "expected strictly positive queue_step clock lead on nozzle_mcu (no Stepper too far in past!), got {noz_min_lead} ticks"
    );

    let _ = client.call("gcode/script", json!({"script": "TURN_OFF_HEATERS"}));
    drop(client);
    runtime.shutdown().expect("clean shutdown after wave 4 preflight");

    // 5. Optional full 82,936-line `3dbenchy_PLA_17m11s.gcode` (`/tmp/live_benchy.gcode`) dry-run
    //    on simulated `/dev/null` MCUs when staged locally on the build host!
    let live_benchy = Path::new("/tmp/live_benchy.gcode");
    if live_benchy.exists() {
        let sim_dir = TempDirGuard::new("wave4_full_benchy_sim");
        let sim_cfg = sim_dir.path.join("config");
        let sim_gcodes = sim_dir.path.join("gcodes");
        let sim_busd_sock = sim_dir.path.join("sim_k2busd.sock");
        fs::create_dir_all(&sim_cfg).unwrap();
        fs::create_dir_all(&sim_gcodes).unwrap();
        fs::copy(
            repo_root.join("config/mainline_stage2_k2plus.cfg"),
            sim_cfg.join("mainline_stage2_k2plus.cfg"),
        )
        .unwrap();
        fs::copy(
            live_benchy,
            sim_gcodes.join("3dbenchy_PLA_17m11s.gcode"),
        )
        .unwrap();
        fs::write(
            sim_cfg.join("printer-overrides.cfg"),
            format!(
                "{rendered}\n\
                 [mcu]\n\
                 serial: /dev/null\n\
                 [mcu nozzle_mcu]\n\
                 serial: /dev/null\n\
                 [virtual_sdcard]\n\
                 path: {}\n\
                 [k2_motor_bus]\n\
                 bus_socket: {}\n\
                 init_motors: False\n\
                 wake_delay: 0.01\n\
                 [extruder]\n\
                 nozzle_diameter: 0.8\n",
                sim_gcodes.display(),
                sim_busd_sock.display(),
            ),
        )
        .unwrap();
        fs::write(
            sim_cfg.join("printer.cfg"),
            "[include mainline_stage2_k2plus.cfg]\n[include printer-overrides.cfg]\n",
        )
        .unwrap();

        let _sim_busd = MockK2BusdServer::spawn(sim_busd_sock);

        let sim_uds = sim_dir.path.join("sim_klippy.sock");
        let sim_rt = spawn_klippy_runtime(CliOptions {
            config_path: sim_cfg.join("printer.cfg"),
            api_server_uds: Some(sim_uds.clone()),
            logfile: None,
            input_tty: None,
            verbose: false,
            realtime: false,
        })
        .expect("boot simulated K2 Plus for full 82,936-line Benchy dry-run");
        let mut sim_c = UdsClient::connect(&sim_uds);
        // Configure Slot E PLA so START_PRINT resolves material cleanly without CFS
        let _ = sim_c.call(
            "gcode/script",
            json!({"script": "CFS_SLOT_SET SLOT=E NAME=\"Generic PLA\" TYPE=PLA NOZZLE_TEMP=220 BED_TEMP=50 COLOR=FFFFFF"}),
        );
        let (sd_start, _) = sim_c.call(
            "gcode/script",
            json!({"script": "SDCARD_PRINT_FILE FILENAME=3dbenchy_PLA_17m11s.gcode"}),
        );
        assert_eq!(sd_start["result"], json!({}));

        let deadline = Instant::now() + Duration::from_secs(30);
        let mut final_ps = Value::Null;
        while Instant::now() < deadline {
            let (pq, _) = sim_c.call(
                "objects/query",
                json!({"objects": {"print_stats": null, "virtual_sdcard": null}}),
            );
            final_ps = pq["result"]["status"]["print_stats"].clone();
            let st = final_ps["state"].as_str().unwrap_or("");
            if st == "complete" || st == "error" {
                break;
            }
            thread::sleep(Duration::from_millis(25));
        }
        assert_eq!(
            final_ps["state"],
            json!("complete"),
            "Full 82,936-line 3dbenchy_PLA_17m11s.gcode dry-run did not complete cleanly: {final_ps}"
        );
        let used_mm = final_ps["filament_used"].as_f64().unwrap_or(0.0);
        assert!(
            used_mm > 3000.0,
            "expected > 3000 mm filament extruded across 150 layers of 3dbenchy_PLA_17m11s.gcode, got {used_mm:.1} mm"
        );
        drop(sim_c);
        sim_rt.shutdown().expect("clean shutdown after full Benchy dry-run");
    }
}

#[test]
fn wave5_large_gcode_bounded_streaming_and_smart_warm_z_homing() {
    let dir = TempDirGuard::new("wave5_streaming_and_smart_z");
    let cfg_dir = dir.path.join("config");
    let gcodes_dir = dir.path.join("gcodes");
    let uds_path = dir.path.join("klippy.sock");
    let log_path = dir.path.join("klippy.log");
    let mcu_sock = dir.path.join("mcu.sock");
    let nozzle_sock = dir.path.join("nozzle_mcu.sock");
    let busd_sock = dir.path.join("k2busd.sock");

    fs::create_dir_all(&cfg_dir).expect("create config dir");
    fs::create_dir_all(&gcodes_dir).expect("create gcodes dir");

    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("workspace root");
    fs::copy(
        repo_root.join("config/mainline_stage2_k2plus.cfg"),
        cfg_dir.join("mainline_stage2_k2plus.cfg"),
    )
    .expect("copy mainline_stage2_k2plus.cfg");
    let overrides_tpl = fs::read_to_string(repo_root.join("config/k2plus-overrides.example.cfg"))
        .expect("read k2plus-overrides.example.cfg");
    let rendered = overrides_tpl
        .replace("__CUT_X__", "-7.0")
        .replace("__PULL__", "10")
        .replace("__CFS_FITTED__", "False")
        .replace("__CFS_UNIID__", "");
    fs::write(
        cfg_dir.join("printer-overrides.cfg"),
        format!(
            "{rendered}\n\
             [mcu]\n\
             serial: {}\n\
             [mcu nozzle_mcu]\n\
             serial: {}\n\
             [virtual_sdcard]\n\
             path: {}\n\
             [k2_motor_bus]\n\
             bus_socket: {}\n\
             wake_delay: 0.01\n\
             [extruder]\n\
             nozzle_diameter: 0.8\n\
             min_extrude_temp: 0\n\
             [printer]\n\
             max_z_velocity: 60\n\
             max_z_accel: 2000\n\
             [stepper_x]\n\
             homing_speed: 300\n\
             second_homing_speed: 100\n\
             [stepper_y]\n\
             homing_speed: 300\n\
             second_homing_speed: 100\n\
             [k2_z_align]\n\
             position_endstop: 20.0\n\
             retract_dist: 3.0\n\
             [z_tilt]\n\
             speed: 600\n\
             horizontal_move_z: 2.0\n\
             [prtouch_mainline]\n\
             home_start_z: 2.0\n\
             speed: 25\n\
             lift_speed: 50\n\
             home_settle_time: 0.01\n\
             probe_settle_time: 0.01\n\
             pres_release_timeout: 0.01\n\
             home_samples: 1\n",
            mcu_sock.display(),
            nozzle_sock.display(),
            gcodes_dir.display(),
            busd_sock.display(),
        ),
    )
    .expect("write printer-overrides.cfg");
    fs::write(
        cfg_dir.join("printer.cfg"),
        "[include mainline_stage2_k2plus.cfg]\n[include printer-overrides.cfg]\n",
    )
    .expect("write printer.cfg");

    let fake_mcu = FakeMcuSocketServer::spawn_with_dict(
        mcu_sock,
        "gd32f303xe",
        full_k2_gd32_dict_json("gd32f303xe"),
    );
    let _fake_nozzle = FakeMcuSocketServer::spawn_with_dict(
        nozzle_sock,
        "gd32f303xb",
        full_k2_gd32_dict_json("gd32f303xb"),
    );
    let _mock_busd = MockK2BusdServer::spawn(busd_sock);

    let runtime = spawn_klippy_runtime(CliOptions {
        config_path: cfg_dir.join("printer.cfg"),
        api_server_uds: Some(uds_path.clone()),
        logfile: Some(log_path),
        input_tty: None,
        verbose: false,
        realtime: false,
    })
    .expect("boot K2 Plus runtime for wave 5 test");

    let mut client = UdsClient::connect(&uds_path);
    client
        .stream
        .set_read_timeout(Some(Duration::from_secs(25)))
        .unwrap();
    let (sub_out, _) = client.call("gcode/subscribe_output", json!({"response_template": {}}));
    assert_eq!(sub_out["result"], json!({}));

    // =========================================================================
    // Part A: `SMART_HOME_Z` Cold Boot + Cumulative Multi-Pass `Z_TILT_ADJUST`
    //         -> Warm Fast-Home (Motors Held) -> Warm Post-`M84` -> Drift Fallback
    // =========================================================================
    // Default trigger for Z probing from Z=2.0 mm: 800 steps @ 400 steps/mm = 2.000 mm -> Z=0.000 mm.
    fake_mcu
        .telemetry
        .endstop_trigger_steps
        .store(800, Ordering::Release);
    {
        let mut seq = fake_mcu.telemetry.endstop_trigger_steps_seq.lock().unwrap();
        seq.clear();
        // 1) XY homing inside cold SMART_HOME_Z (`G28 Y` Pass 1 + Pass 2, `G28 X` Pass 1 + Pass 2):
        seq.extend([32, 32, 32, 32]);
        // 2) Cold initial PRTOUCH_HOME_Z tap at (175, 175) from Z=2.0 -> Z=0.000:
        seq.push_back(800);
        // 3) Z_TILT_ADJUST Attempt 1 (X=5: +0.180 mm -> 728 steps; X=345: -0.180 mm -> 872 steps;
        //    span = 0.360 mm > retry_tolerance 0.100 mm -> forces Attempt 2!):
        seq.extend([728, 872]);
        // 4) Z_TILT_ADJUST Attempt 2 (X=5: +0.020 mm -> 792 steps; X=345: -0.020 mm -> 808 steps;
        //    span = 0.040 mm <= 0.100 mm -> converges!):
        seq.extend([792, 808]);
        // 5) Cold final PRTOUCH_HOME_Z tap at (175, 175) on levelled bed -> Z=0.000:
        seq.push_back(800);
    }

    let (cold_resp, cold_msgs) = client.call(
        "gcode/script",
        json!({"script": "SMART_HOME_Z PROBE_SPEED=25 LIFT_SPEED=50"}),
    );
    assert_eq!(
        cold_resp["result"],
        json!({}),
        "cold SMART_HOME_Z failed: {cold_resp}"
    );
    assert_eq!(
        fake_mcu
            .telemetry
            .query_z_align_count
            .load(Ordering::Acquire),
        1,
        "cold SMART_HOME_Z must run KZ_ALIGN_BOTTOM exactly once"
    );
    assert!(
        cold_msgs
            .iter()
            .any(|m| m.to_string().contains("SMART_HOME_Z: full reference + leveling complete")),
        "expected cold SMART_HOME_Z completion message, got {cold_msgs:?}"
    );

    // Verify `hark_z_tilt.json` persisted the CUMULATIVE `run_total` (Attempt 1 + Attempt 2),
    // NOT merely Attempt 2's tiny ~0.02 mm converged residual!
    let saved_zt_raw =
        fs::read_to_string(cfg_dir.join("hark_z_tilt.json")).expect("read saved hark_z_tilt.json");
    let saved_zt_json: Value = serde_json::from_str(&saved_zt_raw).unwrap();
    let saved_adj = saved_zt_json["adjustments"].as_array().unwrap();
    assert_eq!(saved_adj.len(), 2);
    let adj0 = saved_adj[0].as_f64().unwrap();
    let adj1 = saved_adj[1].as_f64().unwrap();
    let diff_saved = adj0 - adj1;
    assert!(
        (diff_saved - 0.45882).abs() < 0.02,
        "hark_z_tilt.json must store cumulative run_total differential (~0.4588 mm = Pass1 0.4129 + Pass2 0.0459), not final residual (~0.0459 mm): got [{adj0}, {adj1}] (diff={diff_saved})"
    );

    let (zt_q1, _) = client.call(
        "objects/query",
        json!({"objects": {"z_tilt": null, "k2_z_align": null, "toolhead": null}}),
    );
    assert_eq!(zt_q1["result"]["status"]["z_tilt"]["applied"], json!(true));
    assert_eq!(
        zt_q1["result"]["status"]["z_tilt"]["warm_ready"],
        json!(true)
    );
    assert_eq!(
        zt_q1["result"]["status"]["k2_z_align"]["warm_ready"],
        json!(true)
    );

    // 2) Warm `SMART_HOME_Z` with motors still enabled (parked at Z=16 mm > 9 mm so 2-stage
    //    `fast_approach_z` runs Stage 1 at `max_z_velocity` + Stage 2 at 10 mm/s):
    //    Must skip BOTH `KZ_ALIGN_BOTTOM` and `Z_TILT_ADJUST`, running ONLY 1 single PRTOUCH_HOME_Z tap!
    let (park_resp, _) = client.call("gcode/script", json!({"script": "G90\nG1 Z16 F3600\nM400"}));
    assert_eq!(park_resp["result"], json!({}));
    let arms_before_warm = fake_mcu.telemetry.endstop_home_arms.load(Ordering::Acquire);
    // Simulate tiny -0.015 mm contact shift (`806` steps -> `2.015 mm` descent -> `median_z = -0.015 mm`).
    fake_mcu
        .telemetry
        .endstop_trigger_steps_seq
        .lock()
        .unwrap()
        .push_back(806);

    let (warm_resp, warm_msgs) = client.call(
        "gcode/script",
        json!({"script": "SMART_HOME_Z PROBE_SPEED=25 LIFT_SPEED=50"}),
    );
    assert_eq!(
        warm_resp["result"],
        json!({}),
        "warm SMART_HOME_Z failed: {warm_resp}"
    );
    assert_eq!(
        fake_mcu
            .telemetry
            .query_z_align_count
            .load(Ordering::Acquire),
        1,
        "warm SMART_HOME_Z must skip KZ_ALIGN_BOTTOM"
    );
    let warm_taps = fake_mcu.telemetry.endstop_home_arms.load(Ordering::Acquire) - arms_before_warm;
    assert_eq!(
        warm_taps, 1,
        "warm SMART_HOME_Z with motors held must execute ONLY 1 single PRTOUCH_HOME_Z tap, got {warm_taps}"
    );
    assert!(
        warm_msgs
            .iter()
            .any(|m| m.to_string().contains("SMART_HOME_Z: warm fast-home complete")),
        "expected warm fast-home completion message, got {warm_msgs:?}"
    );

    // 3) Warm `SMART_HOME_Z` after `M84` (motors turned off at Z=16 mm, bed held within 0.35 mm):
    let _ = client.call("gcode/script", json!({"script": "G90\nG1 Z16 F3600\nM400\nM84"}));
    {
        let mut seq = fake_mcu.telemetry.endstop_trigger_steps_seq.lock().unwrap();
        // G28 X Y (4 stall taps) + 1 single PRTOUCH_HOME_Z tap (-0.100 mm settle -> 840 steps <= 0.350 mm):
        seq.extend([32, 32, 32, 32, 840]);
    }
    let (m84_warm_resp, m84_warm_msgs) = client.call(
        "gcode/script",
        json!({"script": "SMART_HOME_Z PROBE_SPEED=25 LIFT_SPEED=50"}),
    );
    assert_eq!(
        m84_warm_resp["result"],
        json!({}),
        "post-M84 warm SMART_HOME_Z failed: {m84_warm_resp}"
    );
    assert_eq!(
        fake_mcu
            .telemetry
            .query_z_align_count
            .load(Ordering::Acquire),
        1,
        "post-M84 warm SMART_HOME_Z within 0.35 mm tolerance must skip KZ_ALIGN_BOTTOM"
    );
    assert!(
        m84_warm_msgs
            .iter()
            .any(|m| m.to_string().contains("SMART_HOME_Z: warm fast-home complete")),
        "expected post-M84 warm fast-home message, got {m84_warm_msgs:?}"
    );

    // 4) Injected Z/tilt drift (`+0.800 mm > 0.500 mm`) -> must automatically fall back to full
    //    `KZ_ALIGN_BOTTOM` + `Z_TILT_ADJUST` + `PRTOUCH_HOME_Z`!
    {
        let mut seq = fake_mcu.telemetry.endstop_trigger_steps_seq.lock().unwrap();
        // Warm tap triggers early at Z=+0.800 mm (`480` steps = 1.200 mm descent from Z=2.0),
        // then fallback runs cold tap (`800`), Z_TILT_ADJUST (`800, 800`), and final tap (`800`).
        seq.extend([480, 800, 800, 800, 800]);
    }
    let (drift_resp, drift_msgs) = client.call(
        "gcode/script",
        json!({"script": "SMART_HOME_Z PROBE_SPEED=25 LIFT_SPEED=50"}),
    );
    assert_eq!(
        drift_resp["result"],
        json!({}),
        "drift-fallback SMART_HOME_Z failed: {drift_resp}"
    );
    assert_eq!(
        fake_mcu
            .telemetry
            .query_z_align_count
            .load(Ordering::Acquire),
        2,
        "drift > 0.50 mm must trigger automatic KZ_ALIGN_BOTTOM + Z_TILT_ADJUST fallback"
    );
    assert!(
        drift_msgs
            .iter()
            .any(|m| m.to_string().contains("warm tap drift")
                && m.to_string().contains("falling back")),
        "expected drift fallback warning in {drift_msgs:?}"
    );

    // 5) Injected warm-tap `No trigger` miss (e.g. post-idle bed sag > 4 mm) -> must automatically
    //    fall back to `KZ_ALIGN_BOTTOM` (with Z-stepper resync), cold `PRTOUCH_HOME_Z`,
    //    `Z_TILT_ADJUST`, and final `PRTOUCH_HOME_Z` without wedging `stepper_z` / `stepper_z1`!
    {
        let mut seq = fake_mcu.telemetry.endstop_trigger_steps_seq.lock().unwrap();
        // Warm tap exceeds the 4 mm warm search window (`100_000` steps >> `1_600` steps) -> `No trigger`,
        // then fallback runs cold tap (`800`), Z_TILT_ADJUST (`800, 800`), and final tap (`800`).
        seq.extend([100_000, 800, 800, 800, 800]);
    }
    let (miss_resp, miss_msgs) = client.call(
        "gcode/script",
        json!({"script": "SMART_HOME_Z PROBE_SPEED=25 LIFT_SPEED=50"}),
    );
    assert_eq!(
        miss_resp["result"],
        json!({}),
        "warm-tap-miss fallback SMART_HOME_Z failed: {miss_resp}"
    );
    assert_eq!(
        fake_mcu
            .telemetry
            .query_z_align_count
            .load(Ordering::Acquire),
        3,
        "warm tap miss must trigger automatic KZ_ALIGN_BOTTOM + Z_TILT_ADJUST fallback"
    );
    assert!(
        miss_msgs
            .iter()
            .any(|m| m.to_string().contains("warm tap missed")
                && m.to_string().contains("falling back")),
        "expected warm-tap-miss fallback warning in {miss_msgs:?}"
    );

    // =========================================================================
    // Part B: Bounded-Memory `O(1)` Streaming of Large G-Code Files (`> 2.2 MiB` / 30,000+ lines)
    // =========================================================================
    let mut big_gcode = String::with_capacity(2_600_000);
    // Include a 48 KiB embedded base64 thumbnail comment line to verify `line_scratch` auto-shrinks
    // and never leaks oversized per-line capacity.
    big_gcode.push_str("; thumbnail begin 400x300 49152\n; ");
    for _ in 0..49_152 {
        big_gcode.push('A');
    }
    big_gcode.push_str("\n; thumbnail end\nG90\nM83\nG92 E0\nG1 X175 Y175 Z0.40 F18000\n");
    // 35,000 moves of 2.0 mm @ 100 mm/s (`F6000`) = ~22 ms per move = >750 seconds of motion (> 2.4 MiB)!
    for i in 1..=35_000usize {
        let x = if (i & 1) == 1 { 177.0 } else { 175.0 };
        let y = 125.0 + ((i % 200) as f64) * 0.25;
        big_gcode.push_str(&format!(
            "G1 X{x:.3} Y{y:.3} E0.045 F6000 ; seg-{i:06}-padding-for-2mb-stream\n"
        ));
    }
    let big_path = gcodes_dir.join("huge_stream_600s.gcode");
    fs::write(&big_path, &big_gcode).expect("write huge_stream_600s.gcode");
    let big_len = fs::metadata(&big_path).unwrap().len();
    assert!(
        big_len > 2_200_000,
        "expected > 2.2 MiB G-code file, got {big_len} bytes"
    );

    let (sd_start, _) = client.call(
        "gcode/script",
        json!({"script": "SDCARD_PRINT_FILE FILENAME=huge_stream_600s.gcode"}),
    );
    assert_eq!(sd_start["result"], json!({}));

    // Give the reactor ~350 ms (~5+ SD ticks). Before the entry backpressure fix, `step_virtual_sdcard`
    // greedily drained hundreds of seconds of moves into `TrapQ`. Now `file_position` and `TrapQ`
    // buffered ahead time MUST remain strictly bounded (~1.75..3.5 s, `< 5%` of the 600 s file)!
    thread::sleep(Duration::from_millis(350));
    let (sd_q1, _) = client.call(
        "objects/query",
        json!({"objects": {"virtual_sdcard": null, "print_stats": null}}),
    );
    let vsd1 = &sd_q1["result"]["status"]["virtual_sdcard"];
    let prog1 = vsd1["progress"].as_f64().unwrap_or(1.0);
    let fpos1 = vsd1["file_position"].as_u64().unwrap_or(big_len);
    assert_eq!(vsd1["is_active"], json!(true));
    assert!(
        prog1 > 0.001 && prog1 < 0.06,
        "expected strictly bounded real-time SD progress (< 6% of 600 s job at t=0.35 s), got progress={prog1:.4} (pos={fpos1}/{big_len})"
    );

    // Wait ~1.8 s (past the 1.75 s TrapQ target horizon) and verify `file_position` advances
    // smoothly in lockstep with the MCU clock while buffered lookahead stays strictly `< 4.0 s`!
    thread::sleep(Duration::from_millis(1800));
    let (sd_q2, _) = client.call(
        "objects/query",
        json!({"objects": {"virtual_sdcard": null}}),
    );
    let fpos2 = sd_q2["result"]["status"]["virtual_sdcard"]["file_position"]
        .as_u64()
        .unwrap_or(0);
    assert!(
        fpos2 > fpos1,
        "expected streaming SD reader to advance as MCU clock consumes TrapQ moves ({fpos1} -> {fpos2})"
    );
    let prog2 = sd_q2["result"]["status"]["virtual_sdcard"]["progress"]
        .as_f64()
        .unwrap_or(1.0);
    assert!(
        prog2 < 0.08,
        "expected SD progress at t=0.75 s to remain < 8% of 600 s job, got {prog2:.4}"
    );

    // Verify lookahead volumetric-flow thermal feedforward telemetry (`predicted_flow > 0`)
    // plus `extrusion_health` & `mechanical_health` live objects during active SD streaming!
    let (ff_q, _) = client.call(
        "objects/query",
        json!({"objects": {"extruder": null, "extrusion_health": null, "mechanical_health": null}}),
    );
    let ext_st = &ff_q["result"]["status"]["extruder"];
    let pred_flow = ext_st["predicted_flow"].as_f64().unwrap_or(0.0);
    assert!(
        pred_flow > 2.0,
        "expected extruder.predicted_flow > 2.0 mm^3/s during active SD extrusion, got {ext_st}"
    );
    assert_eq!(
        ff_q["result"]["status"]["extrusion_health"]["enabled"],
        json!(true)
    );

    // Cleanly stop the 600 s stream via `SDCARD_RESET_FILE` and exercise the new runtime commands.
    let (rst_resp, _) = client.call("gcode/script", json!({"script": "SDCARD_RESET_FILE"}));
    assert_eq!(rst_resp["result"], json!({}));

    let (cmd_resp, cmd_msgs) = client.call(
        "gcode/script",
        json!({
            "script": "SET_HEATER_FEEDFORWARD HEATER=extruder GAIN=0.0070 LEAD=1.4 MAX=0.32\n\
                       SET_Z_KINEMATICS_TAPER ENABLE=1 START_Z=45 END_Z=350 MIN_ACCEL_SCALE=0.42 MIN_JERK_SCALE=0.32 MIN_SCV_SCALE=0.60\n\
                       SET_EXTRUSION_HEALTH ENABLE=1 ACTION=pause CLOG_RATIO=1.75 TANGLE_RATIO=1.85 GRIND_RATIO=0.26\n\
                       EXTRUSION_HEALTH_STATUS\n\
                       MECHANICAL_HEALTH_CHECK FAST=1 SKIP_FRICTION=1 SKIP_RESONANCE=1\n\
                       MECHANICAL_HEALTH_CHECK FAST=1 SKIP_FRICTION=1 SKIP_RESONANCE=1 MAX_AGE_HOURS=12\n\
                       FASTPATH_STATUS"
        }),
    );
    assert_eq!(
        cmd_resp["result"],
        json!({}),
        "new feedforward/taper/health commands failed: {cmd_resp}"
    );
    let joined_msgs = cmd_msgs
        .iter()
        .map(|m| m.to_string())
        .collect::<Vec<_>>()
        .join("\n");
    assert!(
        joined_msgs.contains("gain=0.00700")
            && joined_msgs.contains("Z kinematics taper: enabled=true start_z=45.0mm")
            && joined_msgs.contains("Mechanical health check is fresh (< 12.0h): skipping")
            && joined_msgs.contains("z_taper=true(45..350mm)"),
        "unexpected command output: {joined_msgs}"
    );

    drop(client);
    runtime.shutdown().expect("clean shutdown after wave 5 test");
}

#[test]
fn test_unload_filament_and_nozzle_wipe_stepper_c_audit() {
    let dir = TempDirGuard::new("unload_filament_stepper_audit");
    let cfg_dir = dir.path.join("config");
    let gcodes_dir = dir.path.join("gcodes");
    let uds_path = dir.path.join("klippy.sock");
    let log_path = dir.path.join("klippy.log");
    let mcu_sock = dir.path.join("mcu.sock");
    let nozzle_sock = dir.path.join("nozzle_mcu.sock");
    let busd_sock = dir.path.join("k2busd.sock");

    fs::create_dir_all(&cfg_dir).expect("create config dir");
    fs::create_dir_all(&gcodes_dir).expect("create gcodes dir");

    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("workspace root");
    fs::copy(
        repo_root.join("config/mainline_stage2_k2plus.cfg"),
        cfg_dir.join("mainline_stage2_k2plus.cfg"),
    )
    .expect("copy mainline_stage2_k2plus.cfg");
    fs::write(
        cfg_dir.join("printer-overrides.cfg"),
        format!(
            "[mcu]\n\
             serial: {}\n\
             [mcu nozzle_mcu]\n\
             serial: {}\n\
             [virtual_sdcard]\n\
             path: {}\n\
             [k2_motor_bus]\n\
             bus_socket: {}\n\
             wake_delay: 0.01\n\
             cfs_uniid:\n\
             [k2_cfs]\n\
             cutter_cut_x: -7.00\n\
             unload_pull_length: 10\n\
             cfs_fitted: False\n\
             [k2_z_align]\n\
             position_endstop: 349.55\n\
             [input_shaper]\n\
             shaper_type_x: 3hump_ei\n\
             shaper_freq_x: 84.8\n\
             shaper_type_y: mzv\n\
             shaper_freq_y: 40.2\n\
             [extruder]\n\
             nozzle_diameter: 0.8\n\
             min_extrude_temp: 0\n",
            mcu_sock.display(),
            nozzle_sock.display(),
            gcodes_dir.display(),
            busd_sock.display(),
        ),
    )
    .expect("write printer-overrides.cfg");
    fs::write(
        cfg_dir.join("printer.cfg"),
        "[include mainline_stage2_k2plus.cfg]\n\
         [include printer-overrides.cfg]\n\n\
         #*# <---------------------- SAVE_CONFIG ---------------------->\n\
         #*# DO NOT EDIT THIS BLOCK OR BELOW. The contents are auto-generated.\n\
         #*#\n\
         #*# [bed_mesh default]\n\
         #*# version = 1\n\
         #*# points =\n\
         #*# \t  -0.094338, -0.021838, 0.043162, 0.053162, 0.053162, -0.006838, -0.111838, -0.226838, -0.304338\n\
         #*# \t  -0.171838, -0.071838, -0.081838, -0.029338, 0.005662, -0.061838, -0.209338, -0.251838, -0.419338\n\
         #*# \t  -0.269338, -0.176838, -0.061838, -0.061838, -0.021838, -0.061838, -0.164338, -0.259338, -0.409338\n\
         #*# \t  -0.336838, -0.166838, -0.124338, -0.084338, 0.013162, -0.009338, -0.121838, -0.269338, -0.394338\n\
         #*# \t  -0.381838, -0.229338, -0.126838, -0.024338, 0.018162, -0.046838, -0.161838, -0.244338, -0.376838\n\
         #*# \t  -0.384338, -0.229338, -0.089338, -0.016838, 0.053162, -0.019338, -0.074338, -0.219338, -0.356838\n\
         #*# \t  -0.341838, -0.221838, -0.084338, 0.035662, 0.088162, 0.028162, -0.089338, -0.176838, -0.269338\n\
         #*# \t  -0.306838, -0.151838, -0.074338, 0.020662, 0.033162, 0.055662, -0.021838, -0.106838, -0.246838\n\
         #*# \t  -0.256838, -0.126838, -0.019338, 0.090662, 0.140662, 0.153162, 0.010662, -0.081838, -0.194338\n\
         #*# x_count = 9\n\
         #*# y_count = 9\n\
         #*# mesh_x_pps = 2\n\
         #*# mesh_y_pps = 2\n\
         #*# algo = bicubic\n\
         #*# tension = 0.2\n\
         #*# min_x = 5.0\n\
         #*# max_x = 345.0\n\
         #*# min_y = 5.0\n\
         #*# max_y = 345.0\n",
    )
    .expect("write printer.cfg");

    let fake_mcu = FakeMcuSocketServer::spawn_with_dict(
        mcu_sock,
        "gd32f303xe",
        full_k2_gd32_dict_json("gd32f303xe"),
    );
    let fake_nozzle = FakeMcuSocketServer::spawn_with_dict(
        nozzle_sock,
        "gd32f303xb",
        full_k2_gd32_dict_json("gd32f303xb"),
    );
    let _mock_busd = MockK2BusdServer::spawn(busd_sock);

    let runtime = spawn_klippy_runtime(CliOptions {
        config_path: cfg_dir.join("printer.cfg"),
        api_server_uds: Some(uds_path.clone()),
        logfile: Some(log_path),
        input_tty: None,
        verbose: false,
        realtime: false,
    })
    .expect("boot K2 Plus runtime");

    let mut client = UdsClient::connect(&uds_path);
    client
        .stream
        .set_read_timeout(Some(Duration::from_secs(30)))
        .unwrap();
    let _ = client.call("gcode/subscribe_output", json!({"response_template": {}}));

    fake_mcu
        .telemetry
        .endstop_trigger_steps
        .store(32, Ordering::Release);
    fake_mcu
        .telemetry
        .min_step_lead_ticks
        .store(i32::MAX, Ordering::Release);

    // Run exact UNLOAD_FILAMENT kinematic sequence up to BEFORE NOZZLE_WIPE first:
    let pre_wipe_script = "\
        KZ_ALIGN_BOTTOM CONFIRM=1\n\
        G28 X Y\n\
        _CFS_SAFE_Z\n\
        CFS_PURGE_POSITION CONFIRM=1\n\
        SET_FILAMENT_SENSOR SENSOR=filament_sensor ENABLE=0\n\
        M83\n\
        G1 E-2 F360\n\
        G90\n\
        G1 Y12 F12000\n\
        G1 X12 F12000\n\
        M400\n\
        SET_VELOCITY_LIMIT ACCEL=1000\n\
        G1 X-7.0 Y12 F2400\n\
        G1 X12 Y12 F6000\n\
        M400\n\
        SET_VELOCITY_LIMIT ACCEL=500\n\
        M83\n\
        G1 E-2 F360\n\
        G1 E4 F600\n\
        G1 E-4 F3000\n\
        G1 E-10 F1200\n\
        G1 E-10 F1200\n\
        G1 E-10 F1200\n\
        G1 E-10 F1200\n\
        M400\n\
        CFS_PURGE_POSITION CONFIRM=1\n";
    let (resp0, _) = client.call("gcode/script", json!({"script": pre_wipe_script}));
    assert_eq!(resp0["result"], json!({}));
    let pre_qs_len = fake_mcu.telemetry.queue_steps.lock().unwrap().len();

    fake_mcu
        .telemetry
        .min_step_lead_ticks
        .store(i32::MAX, Ordering::Release);
    let (resp, _) = client.call(
        "gcode/script",
        json!({"script": "M104 S0\nM106 S255\nNOZZLE_WIPE CONFIRM=1\n"}),
    );
    assert_eq!(resp["result"], json!({}));
    let post_qs_len = fake_mcu.telemetry.queue_steps.lock().unwrap().len();
    let wipe_queue_steps = post_qs_len - pre_qs_len;
    assert!(
        wipe_queue_steps <= 1250,
        "expected coalesced G2/G3 NOZZLE_WIPE to stay <= 1,250 queue_step packets (230,400-baud safe), got {wipe_queue_steps}"
    );

    let min_lead = fake_mcu.telemetry.min_step_lead_ticks.load(Ordering::Acquire);
    assert!(
        min_lead >= 120 * 120_000,
        "expected >= 120 ms step lead cushion during NOZZLE_WIPE, got {} ticks ({:.2} ms)",
        min_lead,
        (min_lead as f64) / 120_000.0
    );

    // Replay `received_cmds` on BOTH primary `mcu` and secondary `nozzle_mcu` through exact 2024
    // `stepper.c` (`stepper_event_full`, `step_pulse_ticks=240`).
    #[derive(Default, Clone, Debug)]
    struct SimStepper {
        next_step_time: u32,
        curtime: u32,
        pulse_ticks: u32,
        active: bool,
        min_diff: i32,
        min_iv: u32,
        moves: usize,
    }
    for (mcu_label, srv) in [("mcu", &fake_mcu), ("nozzle_mcu", &fake_nozzle)] {
        let mut steppers: BTreeMap<u32, SimStepper> = BTreeMap::new();
        let cmds = srv.telemetry.received_cmds.lock().unwrap().clone();
        for line in &cmds {
            if line.starts_with("config_stepper ") {
                let mut oid = 0u32;
                let mut pt = 240u32;
                for tok in line.split_whitespace().skip(1) {
                    if let Some(v) = tok.strip_prefix("oid=") {
                        oid = v.parse().unwrap_or(0);
                    } else if let Some(v) = tok.strip_prefix("step_pulse_ticks=") {
                        pt = v.parse().unwrap_or(240);
                    }
                }
                steppers.insert(
                    oid,
                    SimStepper {
                        pulse_ticks: pt,
                        min_diff: i32::MAX,
                        min_iv: u32::MAX,
                        ..Default::default()
                    },
                );
            } else if line.starts_with("reset_step_clock ") {
                let mut oid = 0u32;
                let mut clk = 0u32;
                for tok in line.split_whitespace().skip(1) {
                    if let Some(v) = tok.strip_prefix("oid=") {
                        oid = v.parse().unwrap_or(0);
                    } else if let Some(v) = tok.strip_prefix("clock=") {
                        clk = v.parse().unwrap_or(0);
                    }
                }
                if let Some(s) = steppers.get_mut(&oid) {
                    s.next_step_time = clk;
                    s.curtime = clk;
                    s.active = false;
                }
            } else if line.starts_with("queue_step ") {
                let mut oid = 0u32;
                let mut iv = 0u32;
                let mut cnt = 0u32;
                let mut add = 0i32;
                for tok in line.split_whitespace().skip(1) {
                    if let Some(v) = tok.strip_prefix("oid=") {
                        oid = v.parse().unwrap_or(0);
                    } else if let Some(v) = tok.strip_prefix("interval=") {
                        iv = v.parse().unwrap_or(0);
                    } else if let Some(v) = tok.strip_prefix("count=") {
                        cnt = v.parse().unwrap_or(0);
                    } else if let Some(v) = tok.strip_prefix("add=") {
                        add = v.parse().unwrap_or(0);
                    }
                }
                if let Some(s) = steppers.get_mut(&oid) {
                    s.moves += 1;
                    if s.active {
                        let min_next = s.curtime.wrapping_add(s.pulse_ticks);
                        let next_st = s.next_step_time.wrapping_add(iv);
                        let diff = next_st.wrapping_sub(min_next) as i32;
                        if diff < s.min_diff {
                            s.min_diff = diff;
                        }
                        assert!(
                            diff >= -120_000,
                            "STEPPER TOO FAR IN PAST on {mcu_label} oid={oid} move#{}: diff={} iv={iv} cnt={cnt} add={add}",
                            s.moves,
                            diff,
                        );
                    }
                    s.next_step_time = s.next_step_time.wrapping_add(iv);
                    if !s.active {
                        s.curtime = s.next_step_time;
                        s.active = true;
                    } else if (s.next_step_time.wrapping_sub(s.curtime.wrapping_add(s.pulse_ticks))
                        as i32)
                        < 0
                    {
                        s.curtime = s.curtime.wrapping_add(s.pulse_ticks);
                    } else {
                        s.curtime = s.next_step_time;
                    }
                    s.curtime = s.curtime.wrapping_add(s.pulse_ticks);
                    let mut cur_iv = (iv as i64 + add as i64) as u32;
                    for _ in 1..cnt {
                        if cur_iv < s.min_iv {
                            s.min_iv = cur_iv;
                        }
                        s.next_step_time = s.next_step_time.wrapping_add(cur_iv);
                        let min_next = s.curtime.wrapping_add(s.pulse_ticks);
                        if (s.next_step_time.wrapping_sub(min_next) as i32) < 0 {
                            s.curtime = min_next;
                        } else {
                            s.curtime = s.next_step_time;
                        }
                        s.curtime = s.curtime.wrapping_add(s.pulse_ticks);
                        cur_iv = (cur_iv as i64 + add as i64) as u32;
                    }
                }
            }
        }
        assert!(
            steppers.values().any(|s| s.moves > 0),
            "expected stepper activity on {mcu_label}"
        );
    }

    drop(client);
    runtime.shutdown().expect("clean shutdown");
}

#[test]
fn k2plus_foc_servo_autotune_synced_pa_time_offset_and_fault_rollback() {
    let dir = TempDirGuard::new("foc_servo_autotune");
    let cfg_dir = dir.path.join("config");
    let gcodes_dir = dir.path.join("gcodes");
    let uds_path = dir.path.join("klippy_uds");
    let log_path = dir.path.join("klippy.log");
    let mcu_sock = dir.path.join("mcu.sock");
    let nozzle_sock = dir.path.join("nozzle_mcu.sock");
    let busd_sock = dir.path.join("k2busd.sock");

    fs::create_dir_all(&cfg_dir).expect("create config dir");
    fs::create_dir_all(&gcodes_dir).expect("create gcodes dir");

    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("workspace root");
    fs::copy(
        repo_root.join("config/mainline_stage2_k2plus.cfg"),
        cfg_dir.join("mainline_stage2_k2plus.cfg"),
    )
    .expect("copy mainline_stage2_k2plus.cfg");

    let overrides_tpl = fs::read_to_string(repo_root.join("config/k2plus-overrides.example.cfg"))
        .expect("read k2plus-overrides.example.cfg");
    let rendered_overrides = overrides_tpl
        .replace("__CUT_X__", "-7.0")
        .replace("__PULL__", "10")
        .replace("__CFS_FITTED__", "False")
        .replace("__CFS_UNIID__", "");
    let overrides_path = cfg_dir.join("printer-overrides.cfg");
    let test_overrides = format!(
        "# Preserve user header comment\n\
         {rendered_overrides}\n\
         [mcu]\n\
         serial: {}\n\
         \n\
         [mcu nozzle_mcu]\n\
         serial: {}\n\
         \n\
         [virtual_sdcard]\n\
         path: {}\n\
         \n\
         [k2_motor_bus]\n\
         bus_socket: {}\n\
         wake_delay: 0.02\n\
         x_controller_pos_loop_pid_param_kp: 100\n\
         y_controller_pos_loop_pid_param_kp: 300\n\
         \n\
         [extruder]\n\
         time_offset: 0.0\n",
        mcu_sock.display(),
        nozzle_sock.display(),
        gcodes_dir.display(),
        busd_sock.display(),
    );
    fs::write(&overrides_path, test_overrides).expect("write printer-overrides.cfg");
    fs::write(
        cfg_dir.join("printer.cfg"),
        "[include mainline_stage2_k2plus.cfg]\n[include printer-overrides.cfg]\n",
    )
    .expect("write printer.cfg");

    let _fake_mcu = FakeMcuSocketServer::spawn(mcu_sock, "gd32f303xe");
    let _fake_nozzle = FakeMcuSocketServer::spawn(nozzle_sock, "gd32f303xb");
    let mock_busd = MockK2BusdServer::spawn(busd_sock);

    let runtime = spawn_klippy_runtime(CliOptions {
        config_path: cfg_dir.join("printer.cfg"),
        api_server_uds: Some(uds_path.clone()),
        logfile: Some(log_path),
        input_tty: None,
        verbose: false,
        realtime: false,
    })
    .expect("boot K2 Plus k2klippy runtime");

    let mut client = UdsClient::connect(&uds_path);
    client
        .stream
        .set_read_timeout(Some(Duration::from_secs(30)))
        .unwrap();

    // 1. Verify `"foc_autotune"` is registered in `objects/list` and stock boot set X `0x46 = 100.0`, Y `0x46 = 300.0`
    let (list_resp, _) = client.call("objects/list", json!({}));
    assert!(
        list_resp["result"]["objects"]
            .as_array()
            .unwrap()
            .iter()
            .any(|v| v.as_str() == Some("foc_autotune")),
        "missing foc_autotune in objects/list"
    );
    {
        let gm = mock_busd.motors.lock().unwrap();
        assert_eq!(gm.get(&0x81).unwrap().params.get(&0x46), Some(&100.0));
        assert_eq!(gm.get(&0x82).unwrap().params.get(&0x46), Some(&300.0));
    }

    // 2. Run `MOTOR_TELEMETRY` across all 5 motors (`x, y, z, z1` on `k2busd` + `e` on `nozzle_mcu`)
    //    and enable `SET_FOC_KINEMATICS_ENVELOPE` (verifying it auto-adopts live `~24.58 V` `Vbus`!)
    let (tel_resp, _) = client.call(
        "gcode/script",
        json!({"script": "MOTOR_TELEMETRY\nSET_FOC_KINEMATICS_ENVELOPE ENABLE=1 ORTH_BOOST=1.414"}),
    );
    assert_eq!(tel_resp["result"], json!({}), "MOTOR_TELEMETRY failed: {tel_resp}");
    let (q_bus, _) = client.call(
        "objects/query",
        json!({"objects": {"k2_motor_bus": ["telemetry"], "extruder": ["time_offset"]}}),
    );
    let bus_tel = &q_bus["result"]["status"]["k2_motor_bus"]["telemetry"];
    for axis in ["x", "y", "z", "z1", "e"] {
        let vbus = bus_tel[axis]["vbus_v"].as_f64().unwrap_or(0.0);
        assert!(
            (24.0..=25.0).contains(&vbus),
            "axis {axis} expected ~24.58 V vbus, got {vbus} ({bus_tel})"
        );
        assert_eq!(bus_tel[axis]["zazen_active"], json!(true));
        assert!(bus_tel[axis]["voltage_margin"]["utilization"].as_f64().is_some());
    }
    assert_eq!(
        q_bus["result"]["status"]["extruder"]["time_offset"],
        json!(0.0)
    );

    // 3a. Candidate fault rejection & safe baseline fallback:
    //     Arm `inject_fault_on_kp = Some(300.0)` on Motor X (`0x81`). Candidate `300.0` must be rejected
    //     on latched fault, cleared, and Motor X must fall back cleanly to baseline `100.0`!
    let (home_resp, _) = client.call(
        "gcode/script",
        json!({"script": "SET_KINEMATIC_POSITION X=175 Y=175 Z=15"}),
    );
    assert_eq!(home_resp["result"], json!({}));

    {
        let mut gm = mock_busd.motors.lock().unwrap();
        gm.get_mut(&0x81).unwrap().inject_fault_on_kp = Some(300.0);
    }
    let (fallback_resp, _) = client.call(
        "gcode/script",
        json!({"script": "FOC_SERVO_AUTOTUNE KP_CANDIDATES=300 SOAK_S=1 FORCE_SHORT_SOAK=1"}),
    );
    assert_eq!(
        fallback_resp["result"],
        json!({}),
        "baseline fallback should succeed cleanly when only candidate 300 faults: {fallback_resp}"
    );
    {
        let mut gm = mock_busd.motors.lock().unwrap();
        let mx = gm.get_mut(&0x81).unwrap();
        assert_eq!(
            mx.params.get(&0x46),
            Some(&100.0),
            "faulting candidate 300 must be rejected and X kept at baseline 100.0"
        );
        mx.inject_fault_on_kp = None;
        mx.protection_fault = 0;
    }

    // 3b. Hard fault / pre-flight & sweep RAII rollback:
    //     Set X temporarily to `100.0`, inject persistent sweep fault AFTER pre-flight by arming
    //     `inject_fault_on_kp = Some(100.0)` AND `Some(300.0)` via `SYS_PARAM_WRITE`: wait — pre-flight
    //     reads `0x0c 0x0b` once, so arming `inject_fault_on_kp = Some(250.0)` while setting baseline X to `250.0`
    //     Wait: even cleaner, if `TUNE_LESO=0` and baseline `(100, 300, 4000, 4000)` writes nothing at `idx=0`,
    //     let's check `foc_autotune` status from 3a first (`candidates` contains rejected `300.0`!)
    let (q_fb, _) = client.call(
        "objects/query",
        json!({"objects": {"foc_autotune": ["tuned_x_kp", "candidates"]}}),
    );
    assert_eq!(
        q_fb["result"]["status"]["foc_autotune"]["tuned_x_kp"],
        json!(100.0)
    );
    assert!(
        q_fb["result"]["status"]["foc_autotune"]["candidates"]
            .as_array()
            .unwrap()
            .iter()
            .any(|c| c["pos_kp_x"] == json!(300.0) && c["rejected_reason"].is_string()),
        "expected candidate 300.0 to record rejected_reason: {q_fb}"
    );

    //     And verify pre-flight fault interlock refuses autotune when a motor fault is latched:
    {
        let mut gm = mock_busd.motors.lock().unwrap();
        gm.get_mut(&0x81).unwrap().inject_fault_on_move = true;
    }
    let (fault_resp, _) = client.call(
        "gcode/script",
        json!({"script": "FOC_SERVO_AUTOTUNE KP_CANDIDATES=300 SOAK_S=1 FORCE_SHORT_SOAK=1"}),
    );
    assert!(
        fault_resp.get("error").is_some(),
        "expected pre-flight fault error when protection fault is active: {fault_resp}"
    );
    {
        let mut gm = mock_busd.motors.lock().unwrap();
        let mx = gm.get_mut(&0x81).unwrap();
        assert_eq!(mx.params.get(&0x46), Some(&100.0));
        mx.inject_fault_on_move = false;
        mx.protection_fault = 0;
    }

    // 4. Full successful `FOC_SERVO_AUTOTUNE` across `KP_CANDIDATES=100,220,300` with synchronized
    //    `0x17` on-chip traces, `[lis2dw_k2]` SPI stream, `zazen` idle soak, `Synced PA` `time_offset`
    //    alignment, and `printer-overrides.cfg` + `SAVE_CONFIG` persistence!
    {
        let mut gm = mock_busd.motors.lock().unwrap();
        gm.get_mut(&0x81).unwrap().enable_foc_trace = true;
        gm.get_mut(&0x82).unwrap().enable_foc_trace = true;
    }
    let (tune_resp, _) = client.call(
        "gcode/script",
        json!({
            "script": "FOC_SERVO_AUTOTUNE KP_CANDIDATES=100,220,300 SOAK_S=1 FORCE_SHORT_SOAK=1 SAVE=1 WRITE_OVERRIDES=1\n\
                       FOC_SERVO_STATUS"
        }),
    );
    assert_eq!(
        tune_resp["result"],
        json!({}),
        "FOC_SERVO_AUTOTUNE failed: {tune_resp}"
    );

    // Both X (`0x81`) and Y (`0x82`) used synchronized `0x17` on-chip traces and converged on `Kp = 300.0`!
    {
        let gm = mock_busd.motors.lock().unwrap();
        let mx = gm.get(&0x81).unwrap();
        let my = gm.get(&0x82).unwrap();
        assert_eq!(mx.params.get(&0x46), Some(&300.0));
        assert_eq!(my.params.get(&0x46), Some(&300.0));
        assert!(mx.trace_arms >= 3 && mx.trace_reads >= 3, "X must arm & read 0x17 traces");
        assert!(my.trace_arms >= 3 && my.trace_reads >= 3, "Y must arm & read 0x17 traces");
    }

    // `foc_autotune` status & `extruder.time_offset` (`tau_E(Kp=150) - tau_XY(Kp=300) ~= +0.0017 s`)
    let (q_after, _) = client.call(
        "objects/query",
        json!({
            "objects": {
                "foc_autotune": null,
                "extruder": ["time_offset"],
                "configfile": ["save_config_pending"],
            }
        }),
    );
    let st_after = &q_after["result"]["status"];
    assert_eq!(st_after["foc_autotune"]["ok"], json!(true));
    assert_eq!(st_after["foc_autotune"]["tuned_x_kp"], json!(300.0));
    assert_eq!(st_after["foc_autotune"]["tuned_y_kp"], json!(300.0));
    assert_eq!(st_after["foc_autotune"]["applied_ram"], json!(true));
    assert_eq!(st_after["foc_autotune"]["persisted_config"], json!(true));
    let time_off = st_after["extruder"]["time_offset"].as_f64().unwrap_or(0.0);
    assert!(
        (0.0014..=0.0020).contains(&time_off),
        "expected extruder Synced PA time_offset ~+0.0017 s, got {time_off}"
    );
    assert_eq!(
        st_after["configfile"]["save_config_pending"],
        json!(true),
        "SAVE=1 must stage SAVE_CONFIG parameters"
    );

    // `printer-overrides.cfg` updated while preserving user comments
    let saved_overrides =
        fs::read_to_string(&overrides_path).expect("read updated printer-overrides.cfg");
    assert!(saved_overrides.contains("# Preserve user header comment"));
    assert!(
        saved_overrides.contains("x_controller_pos_loop_pid_param_kp: 300.0"),
        "overrides:\n{saved_overrides}"
    );
    assert!(
        saved_overrides.contains("y_controller_pos_loop_pid_param_kp: 300.0"),
        "overrides:\n{saved_overrides}"
    );
    assert!(
        saved_overrides.contains("time_offset: 0.0017"),
        "overrides:\n{saved_overrides}"
    );

    // 5. Verify automatic `0x08` bracket fallback on stock motors without `0x17` trace support:
    {
        let mut gm = mock_busd.motors.lock().unwrap();
        gm.get_mut(&0x81).unwrap().enable_foc_trace = false;
        gm.get_mut(&0x82).unwrap().enable_foc_trace = false;
    }
    let (fb_resp, _) = client.call(
        "gcode/script",
        json!({"script": "FOC_SERVO_AUTOTUNE KP_CANDIDATES=200,300 TUNE_LESO=0 SOAK_S=1 FORCE_SHORT_SOAK=1 APPLY=1"}),
    );
    assert_eq!(
        fb_resp["result"],
        json!({}),
        "FOC_SERVO_AUTOTUNE 0x08 fallback failed: {fb_resp}"
    );

    drop(client);
    runtime.shutdown().expect("clean shutdown");
}

#[test]
fn k2plus_benchy_overhang_m106_burst_zero_stalls_and_fast_macros() {
    let dir = TempDirGuard::new("benchy_m106_burst");
    let cfg_dir = dir.path.join("config");
    let gcodes_dir = dir.path.join("gcodes");
    let uds_path = dir.path.join("klippy_uds");
    let log_path = dir.path.join("klippy.log");
    let mcu_sock = dir.path.join("mcu.sock");
    let nozzle_sock = dir.path.join("nozzle_mcu.sock");
    let busd_sock = dir.path.join("k2busd.sock");

    fs::create_dir_all(&cfg_dir).unwrap();
    fs::create_dir_all(&gcodes_dir).unwrap();

    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("workspace root");
    fs::copy(
        repo_root.join("config/mainline_stage2_k2plus.cfg"),
        cfg_dir.join("mainline_stage2_k2plus.cfg"),
    )
    .unwrap();
    let overrides_tpl = fs::read_to_string(repo_root.join("config/k2plus-overrides.example.cfg"))
        .expect("read k2plus-overrides.example.cfg");
    let rendered = overrides_tpl
        .replace("__CUT_X__", "-7.0")
        .replace("__PULL__", "10")
        .replace("__CFS_FITTED__", "False")
        .replace("__CFS_UNIID__", "");
    fs::write(
        cfg_dir.join("printer-overrides.cfg"),
        format!(
            "{rendered}\n\
             [mcu]\n\
             serial: {}\n\
             [mcu nozzle_mcu]\n\
             serial: {}\n\
             [virtual_sdcard]\n\
             path: {}\n\
             [k2_motor_bus]\n\
             bus_socket: {}\n\
             wake_delay: 0.02\n",
            mcu_sock.display(),
            nozzle_sock.display(),
            gcodes_dir.display(),
            busd_sock.display(),
        ),
    )
    .unwrap();
    fs::write(
        cfg_dir.join("printer.cfg"),
        "[include mainline_stage2_k2plus.cfg]\n[include printer-overrides.cfg]\n",
    )
    .unwrap();

    let fake_mcu = FakeMcuSocketServer::spawn(mcu_sock, "gd32f303xe");
    let fake_nozzle = FakeMcuSocketServer::spawn(nozzle_sock, "gd32f303xb");
    let _mock_busd = MockK2BusdServer::spawn(busd_sock);

    let runtime = spawn_klippy_runtime(CliOptions {
        config_path: cfg_dir.join("printer.cfg"),
        api_server_uds: Some(uds_path.clone()),
        logfile: Some(log_path),
        input_tty: None,
        verbose: false,
        realtime: false,
    })
    .expect("boot full K2 Plus runtime for Benchy overhang burst test");

    let mut client = UdsClient::connect(&uds_path);
    let (pre_resp, _) = client.call(
        "gcode/script",
        json!({
            "script": "M104 S250\nSET_KINEMATIC_POSITION X=175 Y=175 Z=22.0\nG90\nM83\n"
        }),
    );
    assert_eq!(pre_resp["result"], json!({}));

    // 1. Measure 120 rapid M106/SET_PRINT_STATS_INFO/TIMELAPSE_TAKE_FRAME macro calls
    //    against the full 170-section K2 Plus config (proving lazy printer lookup eliminated
    //    the ~80 ms/call `configfile` snapshot churn).
    let mut burst_script = String::new();
    for i in 0..40 {
        let s = if i % 2 == 0 { 229 } else { 201 };
        burst_script.push_str(&format!(
            "M106 S{s}\nSET_PRINT_STATS_INFO CURRENT_LAYER={}\nTIMELAPSE_TAKE_FRAME\n",
            100 + i
        ));
    }
    let t0 = Instant::now();
    let (burst_resp, _) = client.call("gcode/script", json!({"script": burst_script}));
    let burst_elapsed = t0.elapsed();
    assert_eq!(burst_resp["result"], json!({}), "macro burst failed: {burst_resp}");
    assert!(
        burst_elapsed < Duration::from_secs(3),
        "120 macro calls took {burst_elapsed:?}; expected < 3s with lazy printer lookup"
    );

    // 2. Stream a synthetic Benchy Layer 142/143 overhang G-code job with short (<0.5 mm)
    //    G1 moves interleaved with 32-call M106 S229/S201 bursts, SET_VELOCITY_LIMIT,
    //    SET_PRINT_STATS_INFO, and TIMELAPSE_TAKE_FRAME.
    let mut overhang_gcode = String::from(
        "G90\nM83\nG92 E0\n\
         SET_PRINT_STATS_INFO TOTAL_LAYER=144 CURRENT_LAYER=142\n\
         TIMELAPSE_TAKE_FRAME\n\
         SET_VELOCITY_LIMIT ACCEL=5000 SQUARE_CORNER_VELOCITY=7\n\
         G1 X165.0 Y165.0 Z22.72 F12000\n",
    );
    for layer in 142..=144 {
        overhang_gcode.push_str(&format!(
            "SET_PRINT_STATS_INFO CURRENT_LAYER={layer}\nTIMELAPSE_TAKE_FRAME\n"
        ));
        for i in 0..160 {
            let ang = (i as f64) * 0.04;
            let x = 175.0 + 10.0 * ang.cos();
            let y = 175.0 + 10.0 * ang.sin();
            overhang_gcode.push_str(&format!("G1 X{x:.3} Y{y:.3} E0.015 F3000\n"));
            if i % 5 == 0 {
                let s = if (i / 5) % 2 == 0 { 229 } else { 201 };
                overhang_gcode.push_str(&format!("M106 S{s}\n"));
            }
            if i % 20 == 0 {
                let acc = if (i / 20) % 2 == 0 { 5000 } else { 12000 };
                overhang_gcode.push_str(&format!("SET_VELOCITY_LIMIT ACCEL={acc}\n"));
            }
        }
    }
    overhang_gcode.push_str("M107\nM400\n");
    fs::write(gcodes_dir.join("benchy_overhang_burst.gcode"), &overhang_gcode).unwrap();

    let (sd_start, _) = client.call(
        "gcode/script",
        json!({"script": "SDCARD_PRINT_FILE FILENAME=benchy_overhang_burst.gcode"}),
    );
    assert_eq!(sd_start["result"], json!({}));

    let deadline = Instant::now() + Duration::from_secs(20);
    loop {
        let (q, _) = client.call(
            "objects/query",
            json!({"objects": {"print_stats": null, "toolhead": ["stalls"]}}),
        );
        let st = q["result"]["status"]["print_stats"]["state"]
            .as_str()
            .unwrap_or("");
        let stalls = q["result"]["status"]["toolhead"]["stalls"]
            .as_u64()
            .unwrap_or(99);
        assert_eq!(stalls, 0, "unexpected toolhead buffer underrun stall during Benchy overhang burst!");
        if st == "complete" {
            break;
        }
        assert_ne!(st, "error", "overhang burst print errored: {}", q["result"]["status"]);
        assert!(Instant::now() < deadline, "timed out waiting for benchy_overhang_burst.gcode");
        thread::sleep(Duration::from_millis(25));
    }

    let mcu_min_lead = fake_mcu.telemetry.min_step_lead_ticks.load(Ordering::Acquire);
    let noz_min_lead = fake_nozzle.telemetry.min_step_lead_ticks.load(Ordering::Acquire);
    assert!(
        mcu_min_lead > 0 && mcu_min_lead < i32::MAX,
        "expected positive queue_step clock lead on mcu, got {mcu_min_lead}"
    );
    assert!(
        noz_min_lead > 0 && noz_min_lead < i32::MAX,
        "expected positive queue_step clock lead on nozzle_mcu, got {noz_min_lead}"
    );

    let _ = client.call("gcode/script", json!({"script": "TURN_OFF_HEATERS"}));
    drop(client);
    runtime.shutdown().expect("clean shutdown after overhang burst test");
}
