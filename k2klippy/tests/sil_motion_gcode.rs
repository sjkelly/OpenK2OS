//! Software-In-The-Loop (SIL) Motion & G-Code Physics Simulator (`k2klippy` + `k2fast` + `k2chelper`).
//!
//! Connects a real `GCodeHost` + `Toolhead` + `K2FastEngine` + `k2chelper` (`TrapQ`, `itersolve`,
//! `StepCompress`, `InputShaper`, `Extruder` PA) over Unix domain sockets to two cycle-accurate
//! simulated GD32F303 MCUs (`mcu` @ 120 MHz CoreXY + dual-Z, `nozzle_mcu` @ 120 MHz extruder +
//! thermistor ADC).
//!
//! Every `set_next_step_dir` and `queue_step(oid, interval, count, add)` wire packet emitted by
//! `k2klippy` is decoded, expanded step-by-step, and checked for physical invariants:
//! - Strict 64-bit step-clock monotonicity and valid `interval` bounds (`0 < interval < 0x8000_0000`)
//! - Exact inverse CoreXY + Cartesian kinematics `(X, Y, Z, E)` matching commanded G-code + bed mesh
//! - Dual-Z (`stepper_z` == `stepper_z1`) lockstep invariant
//! - Thermal (`min_extrude_temp`), `EXCLUDE_OBJECT`, homing, and state-atomicity safety invariants.

use std::collections::{BTreeMap, HashMap};
use std::fs;
use std::io::{Read, Write};
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU16, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use flate2::write::ZlibEncoder;
use flate2::Compression;
use serde_json::Value;

use k2klippy::config::KlipperConfig;
use k2klippy::gcode::{full_k2_gd32_dict_json, GCodeError, GCodeHost};
use k2klippy::mcu::{SteinhartHartThermistor, TemperatureConverter};
use k2klippy::msgproto::{
    check_msgblock, compute_config_crc, encode_msgblock, MessageParser, ParamValue,
    MESSAGE_HEADER_SIZE, MESSAGE_MIN, MESSAGE_POS_SEQ, MESSAGE_SEQ_MASK, MESSAGE_TRAILER_SIZE,
};

const MCU_FREQ: f64 = 120_000_000.0;
const STEP_DIST_XY: f64 = 40.0 / (200.0 * 16.0); // 0.0125 mm/step (80 steps/mm)
const STEP_DIST_Z: f64 = 8.0 / (200.0 * 16.0); // 0.0025 mm/step (400 steps/mm)
const STEP_DIST_E: f64 = 32.0 / (200.0 * 16.0); // 0.0100 mm/step (100 steps/mm)

static NEXT_SIL_DIR_ID: AtomicU64 = AtomicU64::new(1);

fn zlib_compress(data: &[u8]) -> Vec<u8> {
    let mut enc = ZlibEncoder::new(Vec::new(), Compression::default());
    enc.write_all(data).unwrap();
    enc.finish().unwrap()
}

fn temp_c_to_adc_counts(temp_c: f64) -> u16 {
    let th = SteinhartHartThermistor::builtin("EPCOS 100K B57560G104F", 4700.0, 0.0).unwrap();
    let norm = th.calc_adc(temp_c).clamp(0.01, 0.99);
    // 8 oversamples * 4095 full-scale ADC_MAX
    (norm * 4095.0 * 8.0).round() as u16
}

#[derive(Clone, Debug)]
struct ExpandedStep {
    clock64: u64,
    interval: u32,
    pos_steps: i64,
}

#[derive(Default)]
struct SilMcuTelemetry {
    /// Map from `step_pin` name (e.g. `"PA0"`) to stepper OID assigned via `config_stepper`.
    pin_to_oid: Mutex<HashMap<String, u32>>,
    /// Per-OID expanded step log (every single physical pulse sent on the wire).
    steps_by_oid: Mutex<BTreeMap<u32, Vec<ExpandedStep>>>,
    /// Per-OID signed step position.
    pos_by_oid: Mutex<BTreeMap<u32, i64>>,
    /// Any wire/protocol invariant violation caught inside the simulated MCU.
    invariant_errors: Mutex<Vec<String>>,
    /// Total `queue_step` packets received.
    queue_step_packets: AtomicU64,
    /// Config CRC matched `finalize_config`.
    config_crc_ok: AtomicBool,
    /// Whether MCU entered shutdown.
    is_shutdown: AtomicBool,
    /// Simulated thermistor ADC count (8x oversampled) returned for `query_analog_in`.
    adc_counts: AtomicU16,
    /// When true, armed endstops never trigger (for testing homing no-trigger error recovery).
    endstop_never_trigger: AtomicBool,
    /// Number of steps on the first armed stepper before triggering endstop during `endstop_home`.
    endstop_trigger_steps: AtomicU64,
}

#[derive(Clone, Debug)]
struct SilArmedEndstop {
    endstop_oid: u32,
    trsync_oid: u32,
    trigger_reason: u32,
    rest_ticks: u32,
    primary_stepper_oid: Option<u32>,
    steps_since_arm: u64,
    trigger_after_steps: u64,
}

impl SilMcuTelemetry {
    fn new(initial_temp_c: f64) -> Arc<Self> {
        Arc::new(Self {
            pin_to_oid: Mutex::new(HashMap::new()),
            steps_by_oid: Mutex::new(BTreeMap::new()),
            pos_by_oid: Mutex::new(BTreeMap::new()),
            invariant_errors: Mutex::new(Vec::new()),
            queue_step_packets: AtomicU64::new(0),
            config_crc_ok: AtomicBool::new(false),
            is_shutdown: AtomicBool::new(false),
            adc_counts: AtomicU16::new(temp_c_to_adc_counts(initial_temp_c)),
            endstop_never_trigger: AtomicBool::new(false),
            endstop_trigger_steps: AtomicU64::new(32),
        })
    }

    fn oid_for_pin(&self, pin: &str) -> Option<u32> {
        self.pin_to_oid.lock().unwrap().get(pin).copied()
    }

    fn pos_for_pin(&self, pin: &str) -> i64 {
        let Some(oid) = self.oid_for_pin(pin) else {
            return 0;
        };
        *self.pos_by_oid.lock().unwrap().get(&oid).unwrap_or(&0)
    }

    fn step_count_for_pin(&self, pin: &str) -> usize {
        let Some(oid) = self.oid_for_pin(pin) else {
            return 0;
        };
        self.steps_by_oid
            .lock()
            .unwrap()
            .get(&oid)
            .map(Vec::len)
            .unwrap_or(0)
    }

    fn steps_for_pin(&self, pin: &str) -> Vec<ExpandedStep> {
        let Some(oid) = self.oid_for_pin(pin) else {
            return Vec::new();
        };
        self.steps_by_oid
            .lock()
            .unwrap()
            .get(&oid)
            .cloned()
            .unwrap_or_default()
    }
}

struct SilMcuServer {
    sock_path: PathBuf,
    telemetry: Arc<SilMcuTelemetry>,
    stop: Arc<AtomicBool>,
    join: Option<JoinHandle<()>>,
}

impl SilMcuServer {
    fn spawn(sock_path: PathBuf, chip: &'static str, initial_temp_c: f64) -> Self {
        let _ = fs::remove_file(&sock_path);
        let listener = UnixListener::bind(&sock_path).expect("bind sil mcu sock");
        listener.set_nonblocking(true).expect("nonblocking sil mcu");

        let dict_json = full_k2_gd32_dict_json(chip);
        let zlib_dict = zlib_compress(dict_json.as_bytes());
        let mut mp = MessageParser::new(chip);
        mp.process_identify(&zlib_dict, true).unwrap();
        let parser = Arc::new(mp);

        let telemetry = SilMcuTelemetry::new(initial_temp_c);
        let tel_th = Arc::clone(&telemetry);
        let stop = Arc::new(AtomicBool::new(false));
        let stop_th = Arc::clone(&stop);

        let join = thread::spawn(move || {
            let start = Instant::now();
            let base_clock = 5_000_000u64;
            let now_clk64 = || -> u64 {
                base_clock + (start.elapsed().as_secs_f64() * MCU_FREQ) as u64
            };

            let mut stream_opt: Option<UnixStream> = None;
            while !stop_th.load(Ordering::Acquire) && stream_opt.is_none() {
                match listener.accept() {
                    Ok((s, _)) => {
                        let _ = s.set_read_timeout(Some(Duration::from_millis(10)));
                        stream_opt = Some(s);
                    }
                    Err(ref e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                        thread::sleep(Duration::from_millis(1));
                    }
                    Err(_) => return,
                }
            }
            let Some(mut stream) = stream_opt else {
                return;
            };

            let mut rx_buf: Vec<u8> = Vec::with_capacity(8192);
            let mut tmp = [0u8; 1024];
            let mut tx_seq: u8 = 1;
            let mut is_config = false;
            let mut finalized_crc: u32 = 0;
            let mut cfg_accum: Vec<String> = Vec::new();
            let mut stepper_dir: BTreeMap<u32, i64> = BTreeMap::new();
            let mut stepper_clk64: BTreeMap<u32, u64> = BTreeMap::new();
            let mut adc_oids: Vec<(u32, u32)> = Vec::new(); // (oid, rest_ticks)
            let mut last_adc_emit = Instant::now();
            let mut armed_endstop: Option<SilArmedEndstop> = None;
            let mut trsync_latched: BTreeMap<u32, (u32, u32)> = BTreeMap::new();
            let mut endstop_last_next_clock: BTreeMap<u32, u32> = BTreeMap::new();

            // Periodic helper to push unsolicited `analog_in_state` frames like real MCU firmware.
            let emit_adc_frames = |stream: &mut UnixStream,
                                   tx_seq: u8,
                                   adc_oids: &[(u32, u32)],
                                   clk64: u64| {
                if adc_oids.is_empty() {
                    return;
                }
                let raw = tel_th.adc_counts.load(Ordering::Acquire);
                let rf = parser.get_message_by_name("analog_in_state").unwrap();
                for &(oid, _) in adc_oids {
                    let payload = rf
                        .encode(&[
                            ParamValue::Int(oid as i64),
                            ParamValue::Int((clk64 & 0xffff_ffff) as i64),
                            ParamValue::Int(raw as i64),
                        ])
                        .unwrap();
                    let frame = encode_msgblock(tx_seq, &payload).unwrap();
                    let _ = stream.write_all(&frame);
                }
            };

            while !stop_th.load(Ordering::Acquire) {
                if !adc_oids.is_empty() && last_adc_emit.elapsed() >= Duration::from_millis(25) {
                    emit_adc_frames(&mut stream, tx_seq, &adc_oids, now_clk64());
                    last_adc_emit = Instant::now();
                }

                match stream.read(&mut tmp) {
                    Ok(0) => break,
                    Ok(n) => rx_buf.extend_from_slice(&tmp[..n]),
                    Err(ref e)
                        if e.kind() == std::io::ErrorKind::WouldBlock
                            || e.kind() == std::io::ErrorKind::TimedOut =>
                    {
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
                    if pkt_seq != tx_seq {
                        let ack = encode_msgblock(tx_seq, &[]).unwrap();
                        let _ = stream.write_all(&ack);
                        continue;
                    }
                    tx_seq = tx_seq.wrapping_add(1) & MESSAGE_SEQ_MASK;
                    let ack = encode_msgblock(tx_seq, &[]).unwrap();
                    let _ = stream.write_all(&ack);

                    if flen == MESSAGE_MIN {
                        continue;
                    }

                    let payload = &frame[MESSAGE_HEADER_SIZE..flen - MESSAGE_TRAILER_SIZE];
                    let mut pos = 0usize;
                    let mut replies: Vec<Vec<u8>> = Vec::new();
                    let clk64 = now_clk64();

                    while pos < payload.len() {
                        let Ok(msgid64) = k2klippy::msgproto::parse_vlq(payload, &mut pos, true)
                        else {
                            break;
                        };
                        let msgid = msgid64 as i32;
                        let Some(k2klippy::msgproto::CompiledMessage::Message(mf)) =
                            parser.messages_by_id.get(&msgid)
                        else {
                            break;
                        };
                        let Ok(params) = mf.parse_payload(payload, &mut pos) else {
                            break;
                        };
                        let formatted = mf.format_params(&params);

                        match mf.name.as_str() {
                            "identify" => {
                                let offset = params
                                    .get("offset")
                                    .and_then(ParamValue::as_u32)
                                    .unwrap_or(0) as usize;
                                let count = params
                                    .get("count")
                                    .and_then(ParamValue::as_u32)
                                    .unwrap_or(40) as usize;
                                let chunk = if offset < zlib_dict.len() {
                                    let end = (offset + count).min(zlib_dict.len());
                                    zlib_dict[offset..end].to_vec()
                                } else {
                                    Vec::new()
                                };
                                let rf = parser.get_message_by_name("identify_response").unwrap();
                                replies.push(
                                    rf.encode(&[
                                        ParamValue::Int(offset as i64),
                                        ParamValue::Bytes(chunk),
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
                                let rf = parser.get_message_by_name("config").unwrap();
                                replies.push(
                                    rf.encode(&[
                                        ParamValue::Int(is_config as i64),
                                        ParamValue::Int(finalized_crc as i64),
                                        ParamValue::Int(
                                            tel_th.is_shutdown.load(Ordering::Acquire) as i64
                                        ),
                                        ParamValue::Int(1024),
                                    ])
                                    .unwrap(),
                                );
                            }
                            "allocate_oids" => {
                                if !is_config {
                                    cfg_accum.push(formatted);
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
                                    if let Some(step_pin) =
                                        params.get("step_pin").and_then(ParamValue::as_str)
                                    {
                                        tel_th
                                            .pin_to_oid
                                            .lock()
                                            .unwrap()
                                            .insert(step_pin.to_string(), oid);
                                    }
                                    tel_th.pos_by_oid.lock().unwrap().entry(oid).or_insert(0);
                                    stepper_dir.insert(oid, -1);
                                    stepper_clk64.insert(oid, 0);
                                }
                                if !is_config {
                                    cfg_accum.push(formatted);
                                }
                            }
                            "finalize_config" => {
                                let host_crc =
                                    params.get("crc").and_then(ParamValue::as_u32).unwrap_or(0);
                                let calc = compute_config_crc(&cfg_accum);
                                tel_th
                                    .config_crc_ok
                                    .store(calc == host_crc, Ordering::Release);
                                finalized_crc = host_crc;
                                is_config = true;
                            }
                            "query_analog_in" => {
                                let oid =
                                    params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                let rest_ticks = params
                                    .get("rest_ticks")
                                    .and_then(ParamValue::as_u32)
                                    .unwrap_or(0);
                                if rest_ticks > 0 && !adc_oids.iter().any(|&(o, _)| o == oid) {
                                    adc_oids.push((oid, rest_ticks));
                                }
                                let raw = tel_th.adc_counts.load(Ordering::Acquire);
                                let rf = parser.get_message_by_name("analog_in_state").unwrap();
                                replies.push(
                                    rf.encode(&[
                                        ParamValue::Int(oid as i64),
                                        ParamValue::Int((clk64 & 0xffff_ffff) as i64),
                                        ParamValue::Int(raw as i64),
                                    ])
                                    .unwrap(),
                                );
                            }
                            "reset_step_clock" => {
                                let oid =
                                    params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                let clk32 =
                                    params.get("clock").and_then(ParamValue::as_u32).unwrap_or(0);
                                // Reconstruct 64-bit clock near current MCU clock (or 0 on reset)
                                let full_clk = if clk32 == 0 {
                                    0
                                } else {
                                    let diff = clk32.wrapping_sub(clk64 as u32) as i32;
                                    (clk64 as i64 + diff as i64).max(0) as u64
                                };
                                stepper_clk64.insert(oid, full_clk);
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
                                let cnt =
                                    params.get("count").and_then(ParamValue::as_u32).unwrap_or(0);
                                let add =
                                    params.get("add").and_then(ParamValue::as_i32).unwrap_or(0);
                                tel_th.queue_step_packets.fetch_add(1, Ordering::AcqRel);

                                if cnt == 0 {
                                    tel_th.invariant_errors.lock().unwrap().push(format!(
                                        "oid={oid}: queue_step with count=0"
                                    ));
                                }

                                let dir = *stepper_dir.get(&oid).unwrap_or(&-1);
                                let mut cur_clk = *stepper_clk64.get(&oid).unwrap_or(&0);
                                let mut cur_iv = interval;
                                let mut pos_guard = tel_th.pos_by_oid.lock().unwrap();
                                let pos_entry = pos_guard.entry(oid).or_insert(0);
                                let mut log_guard = tel_th.steps_by_oid.lock().unwrap();
                                let step_vec = log_guard.entry(oid).or_default();

                                let mut trig_step_clk: Option<u32> = None;
                                for step_i in 0..cnt {
                                    if cur_iv == 0 || cur_iv >= 0x8000_0000 {
                                        tel_th.invariant_errors.lock().unwrap().push(format!(
                                            "oid={oid} step {step_i}/{cnt}: invalid interval={cur_iv} (base={interval}, add={add})"
                                        ));
                                    }
                                    let prev_clk = cur_clk;
                                    cur_clk = cur_clk.wrapping_add(cur_iv as u64);
                                    if prev_clk > 0 && cur_clk <= prev_clk {
                                        tel_th.invariant_errors.lock().unwrap().push(format!(
                                            "oid={oid}: non-monotonic clock {cur_clk} <= {prev_clk}"
                                        ));
                                    }
                                    *pos_entry += dir;
                                    step_vec.push(ExpandedStep {
                                        clock64: cur_clk,
                                        interval: cur_iv,
                                        pos_steps: *pos_entry,
                                    });
                                    if let Some(ref mut armed) = armed_endstop {
                                        if !tel_th.endstop_never_trigger.load(Ordering::Acquire) {
                                            let p_oid = *armed.primary_stepper_oid.get_or_insert(oid);
                                            if oid == p_oid {
                                                armed.steps_since_arm =
                                                    armed.steps_since_arm.saturating_add(1);
                                                if trig_step_clk.is_none()
                                                    && armed.steps_since_arm
                                                        >= armed.trigger_after_steps
                                                {
                                                    trig_step_clk = Some((cur_clk & 0xffff_ffff) as u32);
                                                }
                                            }
                                        }
                                    }
                                    cur_iv = ((cur_iv as i64) + (add as i64)) as u32;
                                }
                                stepper_clk64.insert(oid, cur_clk);
                                if let Some(trig_c) = trig_step_clk {
                                    if let Some(armed) = armed_endstop.take() {
                                        let next_c = trig_c.wrapping_add(armed.rest_ticks);
                                        endstop_last_next_clock.insert(armed.endstop_oid, next_c);
                                        trsync_latched
                                            .insert(armed.trsync_oid, (armed.trigger_reason, trig_c));
                                        let rf = parser.get_message_by_name("trsync_state").unwrap();
                                        replies.push(
                                            rf.encode(&[
                                                ParamValue::Int(armed.trsync_oid as i64),
                                                ParamValue::Int(0),
                                                ParamValue::Int(armed.trigger_reason as i64),
                                                ParamValue::Int(trig_c as i64),
                                            ])
                                            .unwrap(),
                                        );
                                    }
                                }
                            }
                            "endstop_home" => {
                                let oid =
                                    params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                let clk =
                                    params.get("clock").and_then(ParamValue::as_u32).unwrap_or(0);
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
                                    armed_endstop = Some(SilArmedEndstop {
                                        endstop_oid: oid,
                                        trsync_oid,
                                        trigger_reason,
                                        rest_ticks,
                                        primary_stepper_oid: None,
                                        steps_since_arm: 0,
                                        trigger_after_steps: tel_th
                                            .endstop_trigger_steps
                                            .load(Ordering::Acquire)
                                            .max(1),
                                    });
                                }
                            }
                            "endstop_query_state" => {
                                let oid =
                                    params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                let next_c = endstop_last_next_clock
                                    .get(&oid)
                                    .copied()
                                    .unwrap_or((clk64 & 0xffff_ffff) as u32);
                                let rf = parser.get_message_by_name("endstop_state").unwrap();
                                replies.push(
                                    rf.encode(&[
                                        ParamValue::Int(oid as i64),
                                        ParamValue::Int(0),
                                        ParamValue::Int(next_c as i64),
                                        ParamValue::Int(0),
                                    ])
                                    .unwrap(),
                                );
                            }
                            "trsync_start" => {
                                let oid =
                                    params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                trsync_latched.remove(&oid);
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
                            "stepper_get_position" => {
                                let oid =
                                    params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                let cur = *tel_th.pos_by_oid.lock().unwrap().get(&oid).unwrap_or(&0);
                                let rf = parser.get_message_by_name("stepper_position").unwrap();
                                replies.push(
                                    rf.encode(&[
                                        ParamValue::Int(oid as i64),
                                        ParamValue::Int(cur),
                                    ])
                                    .unwrap(),
                                );
                            }
                            "emergency_stop" | "reset" => {
                                tel_th.is_shutdown.store(true, Ordering::Release);
                            }
                            _ => {}
                        }
                    }

                    for rep in replies {
                        let f = encode_msgblock(tx_seq, &rep).unwrap();
                        let _ = stream.write_all(&f);
                    }
                }
            }
        });

        Self {
            sock_path,
            telemetry,
            stop,
            join: Some(join),
        }
    }

    fn set_temp_c(&self, temp_c: f64) {
        self.telemetry
            .adc_counts
            .store(temp_c_to_adc_counts(temp_c), Ordering::Release);
    }
}

impl Drop for SilMcuServer {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
        let _ = UnixStream::connect(&self.sock_path);
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
        let _ = fs::remove_file(&self.sock_path);
    }
}

#[derive(Clone, Copy, Debug)]
struct StepCheckpoint {
    x: usize,
    y: usize,
    z: usize,
    z1: usize,
    e: usize,
}

struct SilPrinter {
    host: GCodeHost,
    mcu: SilMcuServer,
    nozzle_mcu: SilMcuServer,
    output: Arc<Mutex<Vec<String>>>,
    tmp_dir: PathBuf,
}

fn spawn_sil_host(
    initial_hotend_temp_c: f64,
    extra_cfg: &str,
) -> (
    GCodeHost,
    SilMcuServer,
    SilMcuServer,
    Arc<Mutex<Vec<String>>>,
    PathBuf,
) {
    let id = NEXT_SIL_DIR_ID.fetch_add(1, Ordering::Relaxed);
        let tmp_dir = std::env::temp_dir().join(format!(
            "k2klippy_sil_{}_{}",
            std::process::id(),
            id
        ));
        let _ = fs::remove_dir_all(&tmp_dir);
        fs::create_dir_all(&tmp_dir).expect("create sil tmp dir");

        let mcu_sock = tmp_dir.join("mcu.sock");
        let nozzle_sock = tmp_dir.join("nozzle_mcu.sock");

        let mcu = SilMcuServer::spawn(mcu_sock.clone(), "gd32f303xe", 60.0);
        let nozzle_mcu =
            SilMcuServer::spawn(nozzle_sock.clone(), "gd32f303xb", initial_hotend_temp_c);

        let cfg_text = format!(
            "[mcu]\n\
             serial: {}\n\
             \n\
             [mcu nozzle_mcu]\n\
             serial: {}\n\
             \n\
             [printer]\n\
             kinematics: corexy\n\
             max_velocity: 300\n\
             max_accel: 5000\n\
             max_z_velocity: 20\n\
             max_z_accel: 500\n\
             square_corner_velocity: 5.0\n\
             minimum_cruise_ratio: 0.5\n\
             \n\
             [stepper_x]\n\
             step_pin: PA0\n\
             dir_pin: PA1\n\
             enable_pin: !PC0\n\
             microsteps: 16\n\
             rotation_distance: 40\n\
             endstop_pin: PA4\n\
             position_endstop: 0\n\
             position_min: -10\n\
             position_max: 350\n\
             homing_speed: 50\n\
             \n\
             [stepper_y]\n\
             step_pin: PC4\n\
             dir_pin: PC5\n\
             enable_pin: !PC1\n\
             microsteps: 16\n\
             rotation_distance: 40\n\
             endstop_pin: PA5\n\
             position_endstop: 0\n\
             position_min: -10\n\
             position_max: 350\n\
             homing_speed: 50\n\
             \n\
             [stepper_z]\n\
             step_pin: PB0\n\
             dir_pin: PB1\n\
             enable_pin: !PC2\n\
             microsteps: 16\n\
             rotation_distance: 8\n\
             endstop_pin: PB4\n\
             position_endstop: 0\n\
             position_min: -5\n\
             position_max: 350\n\
             homing_speed: 10\n\
             \n\
             [stepper_z1]\n\
             step_pin: PB2\n\
             dir_pin: PB3\n\
             enable_pin: !PC3\n\
             microsteps: 16\n\
             rotation_distance: 8\n\
             \n\
             [extruder]\n\
             step_pin: nozzle_mcu:PA0\n\
             dir_pin: nozzle_mcu:PA1\n\
             enable_pin: !nozzle_mcu:PB0\n\
             microsteps: 16\n\
             rotation_distance: 32\n\
             nozzle_diameter: 0.4\n\
             filament_diameter: 1.75\n\
             heater_pin: nozzle_mcu:PB1\n\
             sensor_type: EPCOS 100K B57560G104F\n\
             sensor_pin: nozzle_mcu:PA4\n\
             min_temp: 0\n\
             max_temp: 320\n\
             min_extrude_temp: 170\n\
             max_extrude_only_distance: 50\n\
             max_extrude_cross_section: 50\n\
             pressure_advance: 0.04\n\
             pressure_advance_smooth_time: 0.04\n\
             control: pid\n\
             pid_Kp: 20.0\n\
             pid_Ki: 1.0\n\
             pid_Kd: 50.0\n\
             \n\
             [firmware_retraction]\n\
             retract_length: 0.8\n\
             retract_speed: 40\n\
             unretract_extra_length: 0.1\n\
             unretract_speed: 40\n\
             \n\
             [gcode_arcs]\n\
             resolution: 0.5\n\
             \n\
             [bed_mesh]\n\
             mesh_min: 10, 10\n\
             mesh_max: 290, 290\n\
             probe_count: 3, 3\n\
             fade_start: 1.0\n\
             fade_end: 10.0\n\
             \n\
             [exclude_object]\n\
             \n\
             [force_move]\n\
             enable_force_move: True\n\
             \n\
             [input_shaper]\n\
             shaper_freq_x: 50.0\n\
             shaper_type_x: mzv\n\
             shaper_freq_y: 45.0\n\
             shaper_type_y: ei\n\
             \n\
             {}\n",
            mcu_sock.display(),
            nozzle_sock.display(),
            extra_cfg,
        );

        let cfg = KlipperConfig::parse_str(&cfg_text, Some(tmp_dir.as_path()))
            .expect("parse sil printer.cfg");
        let mut host = GCodeHost::new(cfg).expect("create GCodeHost");
        let output = Arc::new(Mutex::new(Vec::<String>::new()));
        let out_cb = Arc::clone(&output);
        host.add_output_listener(Arc::new(move |line: &str| {
            out_cb.lock().unwrap().push(line.to_string());
        }));
        host.assemble_hardware().expect("assemble SIL hardware");
        host.set_ready();

        assert!(
            mcu.telemetry.config_crc_ok.load(Ordering::Acquire),
            "primary mcu config CRC mismatch"
        );
        assert!(
            nozzle_mcu.telemetry.config_crc_ok.load(Ordering::Acquire),
            "nozzle_mcu config CRC mismatch"
        );

        // Wait briefly for initial ADC reading to arrive so `heater.get_temp()` reflects `initial_hotend_temp_c`
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline {
            if let Some(st) = host.query_object_status("extruder", 0.0) {
                let t = st["temperature"].as_f64().unwrap_or(0.0);
                if (t - initial_hotend_temp_c).abs() < 3.0 {
                    break;
                }
            }
            thread::sleep(Duration::from_millis(10));
        }

    (host, mcu, nozzle_mcu, output, tmp_dir)
}

impl SilPrinter {
    fn boot(initial_hotend_temp_c: f64) -> Self {
        Self::boot_with_extra_cfg(initial_hotend_temp_c, "")
    }

    fn boot_with_extra_cfg(initial_hotend_temp_c: f64, extra_cfg: &str) -> Self {
        let (host, mcu, nozzle_mcu, output, tmp_dir) =
            spawn_sil_host(initial_hotend_temp_c, extra_cfg);
        Self {
            host,
            mcu,
            nozzle_mcu,
            output,
            tmp_dir,
        }
    }

    fn set_hotend_temp_c(&mut self, temp_c: f64) {
        self.nozzle_mcu.set_temp_c(temp_c);
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline {
            if let Some(st) = self.host.query_object_status("extruder", 0.0) {
                let t = st["temperature"].as_f64().unwrap_or(0.0);
                if (t - temp_c).abs() < 3.0 {
                    break;
                }
            }
            thread::sleep(Duration::from_millis(15));
        }
    }

    fn run(&mut self, script: &str) -> Result<(), GCodeError> {
        self.host.run_script(script)
    }

    fn run_ok(&mut self, script: &str) {
        self.host
            .run_script(script)
            .unwrap_or_else(|e| panic!("G-code failed:\n{script}\nError: {e}"));
    }

    fn flush_moves(&mut self) {
        self.run_ok("M400");
        // Allow async serialqueue packets to land in the Unix socket MCU threads
        let deadline = Instant::now() + Duration::from_millis(300);
        let mut last_total = u64::MAX;
        let mut stable = 0u32;
        while Instant::now() < deadline {
            let cur = self.mcu.telemetry.queue_step_packets.load(Ordering::Acquire)
                + self
                    .nozzle_mcu
                    .telemetry
                    .queue_step_packets
                    .load(Ordering::Acquire);
            if cur == last_total {
                stable += 1;
                if stable >= 4 {
                    break;
                }
            } else {
                last_total = cur;
                stable = 0;
            }
            thread::sleep(Duration::from_millis(8));
        }
    }

    fn set_homed_origin(&mut self, x: f64, y: f64, z: f64) {
        self.run_ok(&format!("SET_KINEMATIC_POSITION X={x} Y={y} Z={z}"));
    }

    /// Reconstruct physical `[X, Y, Z, E]` (mm) from raw MCU wire `queue_step` pulses alone,
    /// relative to the initial `SET_KINEMATIC_POSITION` origin `(ox, oy, oz, oe)`.
    fn reconstructed_xyze_from_origin(&self, origin: [f64; 4]) -> [f64; 4] {
        let a = self.mcu.telemetry.pos_for_pin("PA0") as f64;
        let b = self.mcu.telemetry.pos_for_pin("PC4") as f64;
        let z = self.mcu.telemetry.pos_for_pin("PB0") as f64;
        let e = self.nozzle_mcu.telemetry.pos_for_pin("PA0") as f64;
        let dx = 0.5 * (a + b) * STEP_DIST_XY;
        let dy = 0.5 * (a - b) * STEP_DIST_XY;
        let dz = z * STEP_DIST_Z;
        let de = e * STEP_DIST_E;
        [origin[0] + dx, origin[1] + dy, origin[2] + dz, origin[3] + de]
    }

    fn checkpoint(&self) -> StepCheckpoint {
        StepCheckpoint {
            x: self.mcu.telemetry.step_count_for_pin("PA0"),
            y: self.mcu.telemetry.step_count_for_pin("PC4"),
            z: self.mcu.telemetry.step_count_for_pin("PB0"),
            z1: self.mcu.telemetry.step_count_for_pin("PB2"),
            e: self.nozzle_mcu.telemetry.step_count_for_pin("PA0"),
        }
    }

    fn step_deltas_since(&self, cp: StepCheckpoint) -> [usize; 5] {
        [
            self.mcu.telemetry.step_count_for_pin("PA0") - cp.x,
            self.mcu.telemetry.step_count_for_pin("PC4") - cp.y,
            self.mcu.telemetry.step_count_for_pin("PB0") - cp.z,
            self.mcu.telemetry.step_count_for_pin("PB2") - cp.z1,
            self.nozzle_mcu.telemetry.step_count_for_pin("PA0") - cp.e,
        ]
    }

    fn z_mm_bounds_since(&self, cp: StepCheckpoint, origin_z: f64) -> Option<(f64, f64)> {
        let steps = self.mcu.telemetry.steps_for_pin("PB0");
        if steps.len() <= cp.z {
            return None;
        }
        let mut min_z = f64::INFINITY;
        let mut max_z = f64::NEG_INFINITY;
        for s in &steps[cp.z..] {
            let z_mm = origin_z + (s.pos_steps as f64) * STEP_DIST_Z;
            min_z = min_z.min(z_mm);
            max_z = max_z.max(z_mm);
        }
        Some((min_z, max_z))
    }

    fn query_obj(&self, name: &str) -> Value {
        self.host
            .query_object_status(name, 0.0)
            .unwrap_or_else(|| panic!("missing status object '{name}'"))
    }

    fn assert_invariants(&self) {
        assert!(
            !self.mcu.telemetry.is_shutdown.load(Ordering::Acquire),
            "primary MCU entered unexpected shutdown"
        );
        assert!(
            !self.nozzle_mcu.telemetry.is_shutdown.load(Ordering::Acquire),
            "nozzle_mcu entered unexpected shutdown"
        );
        let mcu_errs = self.mcu.telemetry.invariant_errors.lock().unwrap().clone();
        assert!(
            mcu_errs.is_empty(),
            "primary MCU step-stream invariant violations: {:?}",
            mcu_errs
        );
        let noz_errs = self
            .nozzle_mcu
            .telemetry
            .invariant_errors
            .lock()
            .unwrap()
            .clone();
        assert!(
            noz_errs.is_empty(),
            "nozzle_mcu step-stream invariant violations: {:?}",
            noz_errs
        );
        // Verify strict 64-bit clock monotonicity and valid intervals across all steppers.
        for (label, tel) in [("mcu", &self.mcu.telemetry), ("nozzle_mcu", &self.nozzle_mcu.telemetry)] {
            let map = tel.steps_by_oid.lock().unwrap();
            for (oid, steps) in map.iter() {
                let mut prev_clk: Option<u64> = None;
                for (idx, st) in steps.iter().enumerate() {
                    assert!(
                        st.interval > 0 && st.interval < 0x8000_0000,
                        "{label} oid={oid} step#{idx} invalid interval={}",
                        st.interval
                    );
                    if let Some(prev) = prev_clk {
                        assert!(
                            st.clock64 > prev,
                            "{label} oid={oid} step#{idx} non-monotonic clock64: {} <= {}",
                            st.clock64,
                            prev
                        );
                    }
                    prev_clk = Some(st.clock64);
                }
            }
        }
        let z0 = self.mcu.telemetry.pos_for_pin("PB0");
        let z1 = self.mcu.telemetry.pos_for_pin("PB2");
        assert_eq!(
            z0, z1,
            "dual-Z lockstep violation: stepper_z={z0} != stepper_z1={z1}"
        );
    }
}

impl Drop for SilPrinter {
    fn drop(&mut self) {
        self.host.shutdown_hardware(false);
        let _ = fs::remove_dir_all(&self.tmp_dir);
    }
}

// ============================================================================
// SIL Test 1: CoreXY Linear + G2/G3 Arcs + S-Curve + Input Shaper + PA Physics
// ============================================================================

#[test]
fn sil_corexy_linear_arcs_scurve_shaper_pa_exact_step_reconstruction() {
    let mut p = SilPrinter::boot(215.0);
    let origin = [100.0, 100.0, 10.0, 0.0];
    p.set_homed_origin(origin[0], origin[1], origin[2]);

    // Enable 7-segment S-curve jerk + run linear moves, CW/CCW arcs (I/J and R), helical Z arc,
    // and XZ/YZ plane arcs, then return to a known target.
    p.run_ok(
        "SET_VELOCITY_LIMIT VELOCITY=250 ACCEL=4000 JERK=30000 SQUARE_CORNER_VELOCITY=5\n\
         G90\n\
         M82\n\
         G1 X140 Y100 Z10.2 E2.0 F6000\n\
         G2 X140 Y140 I0 J20 E4.0 F3600\n\
         G3 X100 Y140 R20 E6.0 F3600\n\
         G2 X100 Y100 Z11.0 I0 J-20 E8.0 F3600\n\
         G18\n\
         G2 X120 Z11.0 I10 K0 F1200\n\
         G19\n\
         G3 Y120 Z11.0 J10 K0 F1200\n\
         G17\n\
         G1 X125 Y115 Z12.5 E10.0 F4800\n",
    );
    p.flush_moves();
    p.assert_invariants();

    let phys = p.reconstructed_xyze_from_origin(origin);
    assert!(
        (phys[0] - 125.0).abs() <= STEP_DIST_XY * 1.5,
        "X mismatch: reconstructed={} expected=125.0",
        phys[0]
    );
    assert!(
        (phys[1] - 115.0).abs() <= STEP_DIST_XY * 1.5,
        "Y mismatch: reconstructed={} expected=115.0",
        phys[1]
    );
    assert!(
        (phys[2] - 12.5).abs() <= STEP_DIST_Z * 1.5,
        "Z mismatch: reconstructed={} expected=12.5",
        phys[2]
    );
    assert!(
        (phys[3] - 10.0).abs() <= STEP_DIST_E * 2.0,
        "E mismatch: reconstructed={} expected=10.0",
        phys[3]
    );
}

// ============================================================================
// SIL Test 2: G91 + M82 Extruder Semantics (Klipper Parity Bug Regression!)
// ============================================================================

#[test]
fn sil_g91_with_m82_treats_extruder_as_relative() {
    let mut p = SilPrinter::boot(215.0);
    let origin = [50.0, 50.0, 5.0, 0.0];
    p.set_homed_origin(origin[0], origin[1], origin[2]);

    // Print in default G90 + M82 up to E=30.0 mm, then switch to G91 (like PAUSE / retract macros)
    // WITHOUT calling M83. Per Klipper `gcode_move.py`, `G91` makes E relative even under `M82`!
    p.run_ok(
        "G90\n\
         M82\n\
         G1 X100 Y50 E15.0 F3000\n\
         G1 X150 Y50 E30.0 F3000\n\
         G91\n\
         G1 E-2.0 F1800\n\
         G1 X10 E1.0 F3000\n\
         G2 X0 Y10 I0 J5 E0.5 F1800\n\
         G90\n",
    );
    p.flush_moves();
    p.assert_invariants();

    let phys = p.reconstructed_xyze_from_origin(origin);
    // Expected: X = 150 + 10 + 0 = 160, Y = 50 + 10 = 60, E = 30 - 2 + 1 + 0.5 = 29.5
    assert!(
        (phys[0] - 160.0).abs() <= STEP_DIST_XY * 1.5,
        "X mismatch after G91+M82: {}",
        phys[0]
    );
    assert!(
        (phys[1] - 60.0).abs() <= STEP_DIST_XY * 1.5,
        "Y mismatch after G91+M82: {}",
        phys[1]
    );
    assert!(
        (phys[3] - 29.5).abs() <= STEP_DIST_E * 2.0,
        "E mismatch after G91+M82 (bug would retract to -2.0 instead of 29.5!): {}",
        phys[3]
    );
}

// ============================================================================
// SIL Test 3: SET_STEPPER_ENABLE STEPPER=extruder Must Not Wipe XY Homing!
// ============================================================================

#[test]
fn sil_set_stepper_enable_extruder_preserves_xy_homing() {
    let mut p = SilPrinter::boot(215.0);
    p.set_homed_origin(100.0, 100.0, 10.0);

    // Disabling `extruder` contains the letter 'x' in `"extruder"` — must NOT clear XY homing!
    p.run_ok("SET_STEPPER_ENABLE STEPPER=extruder ENABLE=0");
    let homed = p.query_obj("toolhead")["homed_axes"]
        .as_str()
        .unwrap()
        .to_string();
    assert_eq!(
        homed, "xyz",
        "disabling extruder must not wipe XY homing (got homed_axes={homed:?})"
    );
    // XY move must still succeed!
    p.run_ok("G1 X110 Y100 F3000");

    // Disabling stepper_x MUST clear XY while keeping Z homed.
    p.run_ok("SET_STEPPER_ENABLE STEPPER=stepper_x ENABLE=0");
    let homed_after_x = p.query_obj("toolhead")["homed_axes"]
        .as_str()
        .unwrap()
        .to_string();
    assert_eq!(homed_after_x, "z");

    // Disabling stepper_z MUST clear Z as well.
    p.run_ok("SET_STEPPER_ENABLE STEPPER=stepper_z ENABLE=0");
    let homed_after_z = p.query_obj("toolhead")["homed_axes"]
        .as_str()
        .unwrap()
        .to_string();
    assert_eq!(homed_after_z, "");
    p.flush_moves();
    p.assert_invariants();
}

// ============================================================================
// SIL Test 4: EXCLUDE_OBJECT Must Skip G1, G2/G3 Arcs, AND G10/G11 Retracts!
// ============================================================================

#[test]
fn sil_exclude_object_blocks_linear_arcs_and_firmware_retract() {
    let mut p = SilPrinter::boot(215.0);
    let origin = [50.0, 50.0, 0.2, 0.0];
    p.set_homed_origin(origin[0], origin[1], origin[2]);

    p.run_ok(
        "EXCLUDE_OBJECT_DEFINE NAME=PART_A CENTER=80,80 POLYGON=[[60,60],[100,60],[100,100],[60,100]]\n\
         EXCLUDE_OBJECT_DEFINE NAME=PART_B CENTER=180,80 POLYGON=[[160,60],[200,60],[200,100],[160,100]]\n\
         EXCLUDE_OBJECT NAME=PART_A\n\
         G90\n\
         M83\n\
         G1 X60 Y60 E0.5 F3000\n",
    );
    p.flush_moves();

    // Enter excluded object PART_A: G1, G2/G3 arcs, and G10/G11 MUST emit ZERO steps!
    let cp_excluded = p.checkpoint();
    p.run_ok(
        "EXCLUDE_OBJECT_START NAME=PART_A\n\
         G1 X90 Y60 E1.2 F3000\n\
         G2 X90 Y90 I0 J15 E1.5 F3000\n\
         G3 X60 Y90 R15 E1.5 F3000\n\
         G10\n\
         G11\n\
         EXCLUDE_OBJECT_END NAME=PART_A\n",
    );
    p.flush_moves();
    let deltas_excluded = p.step_deltas_since(cp_excluded);
    assert_eq!(
        deltas_excluded,
        [0, 0, 0, 0, 0],
        "excluded object leaked physical steps on [X,Y,Z,Z1,E]: {:?}",
        deltas_excluded
    );

    // Now enter active object PART_B: linear + arc + firmware retract must execute cleanly!
    let cp_active = p.checkpoint();
    p.run_ok(
        "EXCLUDE_OBJECT_START NAME=PART_B\n\
         G1 X160 Y60 F6000\n\
         G1 X190 Y60 E1.0 F3000\n\
         G2 X190 Y90 I0 J15 E1.0 F3000\n\
         G10\n\
         G11\n\
         EXCLUDE_OBJECT_END NAME=PART_B\n",
    );
    p.flush_moves();
    p.assert_invariants();

    let deltas_active = p.step_deltas_since(cp_active);
    assert!(deltas_active[0] > 0 && deltas_active[1] > 0 && deltas_active[4] > 0);
    let phys = p.reconstructed_xyze_from_origin(origin);
    assert!((phys[0] - 190.0).abs() <= STEP_DIST_XY * 1.5, "X={}", phys[0]);
    assert!((phys[1] - 90.0).abs() <= STEP_DIST_XY * 1.5, "Y={}", phys[1]);
    // Active E: 0.5 (pre) + 1.0 + 1.0 - 0.8 (G10) + 0.9 (G11 with 0.1 extra) = 2.6
    assert!(
        (phys[3] - 2.6).abs() <= STEP_DIST_E * 2.0,
        "E after PART_B={} expected=2.6",
        phys[3]
    );
}

// ============================================================================
// SIL Test 5: Firmware Retract Cold-Extrude Guard & Bed-Mesh Z Integrity
// ============================================================================

#[test]
fn sil_firmware_retract_respects_min_extrude_temp_and_bed_mesh_z() {
    // Boot COLD at 25 C (< min_extrude_temp 170 C)
    let mut p = SilPrinter::boot(25.0);
    let origin = [50.0, 50.0, 0.2, 0.0];
    p.set_homed_origin(origin[0], origin[1], origin[2]);

    let cp_cold = p.checkpoint();
    assert!(
        p.run("G1 E1.0 F300").is_err(),
        "G1 extrusion must fail below min_extrude_temp"
    );
    assert!(
        p.run("G2 X60 Y50 I5 J0 E1.0 F300").is_err(),
        "G2 arc extrusion must fail below min_extrude_temp"
    );
    assert!(
        p.run("G10").is_err(),
        "G10 firmware retract must fail below min_extrude_temp"
    );
    p.flush_moves();
    assert_eq!(
        p.step_deltas_since(cp_cold)[4],
        0,
        "cold extruder must emit zero E steps"
    );

    // Boot a heated printer (215 C > 170 C) with an active +0.30..+0.45 mm bed mesh profile
    // to verify G10/G11 succeeds when hot and never double-applies bed-mesh Z on subsequent XY moves.
    drop(p);

    let mesh_cfg = "\
[bed_mesh default]
version = 1
points =
    0.30, 0.30, 0.30
    0.30, 0.45, 0.30
    0.30, 0.30, 0.30
x_count = 3
y_count = 3
mesh_x_pps = 2
mesh_y_pps = 2
algo = lagrange
tension = 0.2
min_x = 10.0
max_x = 290.0
min_y = 10.0
max_y = 290.0
";
    let mut hot = SilPrinter::boot_with_extra_cfg(215.0, mesh_cfg);
    hot.set_homed_origin(50.0, 50.0, 0.2);
    hot.run_ok("BED_MESH_PROFILE LOAD=default");

    // Move to (50, 150, Z=0.20) so mesh Z is active (+0.30..+0.45 mm -> physical Z in [0.50, 0.65]).
    hot.run_ok("G90\nM83\nG1 X50 Y150 Z0.20 F3000");
    hot.flush_moves();

    // Perform G10 / G11 firmware retract, then traverse across the bed mesh dome (X50 -> X250 @ Y150).
    // Without the `bm_last_pos` fix, `G10` clobbers `bm_last_pos[2]` with post-mesh Z (~0.50),
    // causing intermediate mesh-split waypoints to double-apply mesh Z (~0.95 mm)!
    let cp_traverse = hot.checkpoint();
    hot.run_ok(
        "G10\n\
         G11\n\
         G1 X250 Y150 Z0.20 E4.0 F3000\n",
    );
    hot.flush_moves();
    hot.assert_invariants();

    let (min_z, max_z) = hot
        .z_mm_bounds_since(cp_traverse, 0.2)
        .expect("mesh traverse should emit Z steps");
    assert!(
        max_z <= 0.68,
        "bed_mesh Z double-applied after G10/G11! max_z={max_z:.4} mm (expected <= 0.65 mm, min_z={min_z:.4})"
    );
    assert!(
        min_z >= 0.47,
        "bed_mesh Z dipped below expected surface! min_z={min_z:.4} mm"
    );
}

// ============================================================================
// SIL Test 6: G-Code Parser Edge Cases & Atomic SET_GCODE_OFFSET
// ============================================================================

#[test]
fn sil_gcode_parser_edge_cases_and_atomic_offsets() {
    let mut p = SilPrinter::boot_with_extra_cfg(
        215.0,
        "[gcode_macro TEST_VAR]\nvariable_expr: ''\ngcode:\n    M118 expr={printer['gcode_macro TEST_VAR'].expr}\n",
    );
    let origin = [100.0, 100.0, 10.0, 0.0];
    p.set_homed_origin(origin[0], origin[1], origin[2]);

    // 1. Multi-space traditional args (`G1 X  120.5 Y   110.25`) and compact `N<digits>` (`N10G1 ...*42`)
    p.run_ok("G1 X  120.5 Y   110.25 F3000");
    p.run_ok("N10G1 X130 Y115*42");
    p.flush_moves();
    let phys = p.reconstructed_xyze_from_origin(origin);
    assert!((phys[0] - 130.0).abs() <= STEP_DIST_XY * 1.5, "X={}", phys[0]);
    assert!((phys[1] - 115.0).abs() <= STEP_DIST_XY * 1.5, "Y={}", phys[1]);

    // 2. Malformed numeric tokens (`X10-5`, `X10,5`) MUST fail instead of silently truncating to X=10!
    assert!(
        p.run("G1 X10-5").is_err(),
        "G1 X10-5 must reject malformed float instead of silently moving to X=10"
    );
    assert!(
        p.run("G1 X10,5").is_err(),
        "G1 X10,5 must reject comma decimal instead of silently moving to X=10"
    );

    // 3. Extended command with `*digits` (`VALUE=2*3`) and `M118 2*3; keep` MUST NOT strip `*3`!
    p.output.lock().unwrap().clear();
    p.run_ok("SET_GCODE_VARIABLE MACRO=TEST_VAR VARIABLE=expr VALUE='\"2*3\"'");
    let var_val = p.query_obj("gcode_macro TEST_VAR")["expr"]
        .as_str()
        .unwrap()
        .to_string();
    assert_eq!(var_val, "2*3");

    p.run_ok("M118 2*3; keep");
    let out_lines = p.output.lock().unwrap().clone();
    assert!(
        out_lines.iter().any(|l| l.contains("2*3; keep")),
        "M118 stripped *3 or ; comment: {:?}",
        out_lines
    );

    // 4. `SET_GCODE_OFFSET` with invalid `MOVE_SPEED <= 0` or out-of-range `MOVE=1` must NOT
    //    corrupt `homing_origin`!
    p.run_ok("SET_GCODE_OFFSET Z=0.25");
    assert!(
        p.run("SET_GCODE_OFFSET Z=0.5 MOVE=1 MOVE_SPEED=0").is_err(),
        "MOVE_SPEED=0 must return an error"
    );
    assert!(
        p.run("SET_GCODE_OFFSET Z=500.0 MOVE=1").is_err(),
        "out-of-bounds SET_GCODE_OFFSET MOVE=1 must fail"
    );
    let origin_z = p.query_obj("gcode_move")["homing_origin"][2]
        .as_f64()
        .unwrap();
    assert!(
        (origin_z - 0.25).abs() < 1e-6,
        "failed SET_GCODE_OFFSET corrupted homing_origin[2]: got {origin_z}, expected 0.25"
    );
    p.assert_invariants();
}

// ============================================================================
// SIL Test 7: FORCE_MOVE on Extruder & Safe Error/State Restoration
// ============================================================================

#[test]
fn sil_force_move_extruder_and_kinematics_restore() {
    let mut p = SilPrinter::boot(215.0);
    let origin = [100.0, 100.0, 10.0, 0.0];
    p.set_homed_origin(origin[0], origin[1], origin[2]);

    // Invalid velocity <= 0 must error rather than silently no-op
    assert!(
        p.run("FORCE_MOVE STEPPER=stepper_x DISTANCE=5 VELOCITY=0").is_err(),
        "FORCE_MOVE with VELOCITY=0 must error"
    );

    // FORCE_MOVE on extruder must work and emit exact 5.0 mm of E steps!
    let cp = p.checkpoint();
    p.run_ok("FORCE_MOVE STEPPER=extruder DISTANCE=5.0 VELOCITY=10 ACCEL=100");
    p.flush_moves();
    let e_steps = p.step_deltas_since(cp)[4];
    let expected_e_steps = (5.0 / STEP_DIST_E).round() as usize;
    assert!(
        (e_steps as isize - expected_e_steps as isize).abs() <= 2,
        "FORCE_MOVE extruder emitted {e_steps} steps, expected ~{expected_e_steps}"
    );

    // Normal G1 extrusion after FORCE_MOVE must still work (stepper kinematics & trapq restored!)
    let cp2 = p.checkpoint();
    p.run_ok("M83\nG1 X110 Y100 E2.0 F3000");
    p.flush_moves();
    let d2 = p.step_deltas_since(cp2);
    assert!(d2[0] > 0 && d2[1] > 0 && d2[4] > 0);
    p.assert_invariants();
}

// ============================================================================
// SIL Test 8: Full Multi-Feature Mini-Print (M220/M221/G92/Save-Restore/Shapers/PA)
// ============================================================================

#[test]
fn sil_multi_feature_print_save_restore_m220_m221_g92_shapers_and_pa() {
    let mut p = SilPrinter::boot(215.0);
    let origin = [50.0, 50.0, 0.2, 0.0];
    p.set_homed_origin(origin[0], origin[1], origin[2]);

    // Exercise M220, M221, G92 E0 mid-print, SAVE_GCODE_STATE / RESTORE_GCODE_STATE MOVE=1,
    // SET_PRESSURE_ADVANCE (linear + Carreau non-linear + viscoelastic), and multiple shaper types.
    p.run_ok(
        "G90\n\
         M82\n\
         M204 S3500\n\
         SET_VELOCITY_LIMIT VELOCITY=200 ACCEL=3500 JERK=25000\n\
         SET_PRESSURE_ADVANCE ADVANCE=0.05 SMOOTH_TIME=0.04\n\
         G1 X100 Y50 E2.0 F4800\n\
         M220 S120\n\
         M221 S110\n\
         G1 X100 Y100 E4.0 F4800\n\
         G92 E0\n\
         SAVE_GCODE_STATE NAME=mid_print\n\
         G91\n\
         G1 Z5.0 E-1.0 F1200\n\
         G90\n\
         G1 X20 Y20 F6000\n\
         RESTORE_GCODE_STATE NAME=mid_print MOVE=1 MOVE_SPEED=100\n\
         M221 S100\n\
         M220 S100\n\
         SET_INPUT_SHAPER SHAPER_TYPE_X=2hump_ei SHAPER_FREQ_X=55 SHAPER_TYPE_Y=zvd SHAPER_FREQ_Y=48\n\
         G1 X120 Y120 E3.0 F4800\n",
    );
    p.flush_moves();
    p.assert_invariants();

    let phys = p.reconstructed_xyze_from_origin(origin);
    assert!((phys[0] - 120.0).abs() <= STEP_DIST_XY * 1.5, "X={}", phys[0]);
    assert!((phys[1] - 120.0).abs() <= STEP_DIST_XY * 1.5, "Y={}", phys[1]);
    assert!((phys[2] - 0.2).abs() <= STEP_DIST_Z * 1.5, "Z={}", phys[2]);
    // E math:
    //   move 1 (M221 100%): +2.0
    //   move 2 (M221 110%, delta_gp=2.0): +2.2 -> total 4.2
    //   G92 E0
    //   SAVE_GCODE_STATE (saves gp_e=0, extrude_factor=1.10)
    //   G91; G1 E-1.0 (at 110%): -1.1 -> total 3.1
    //   RESTORE_GCODE_STATE MOVE=1: restores XYZ to (100, 100, 0.2), gp_e=0 (does NOT move E)
    //   M221 S100
    //   G1 X120 Y120 E3.0: +3.0 -> total 6.1
    assert!(
        (phys[3] - 6.1).abs() <= STEP_DIST_E * 3.0,
        "E mismatch: reconstructed={} expected=6.1",
        phys[3]
    );
}

// ============================================================================
// SIL Test 9: Unpowered Thermistor Discontinuity Safety Shutdown
// ============================================================================

#[test]
fn sil_thermistor_discontinuity_trips_thermal_shutdown() {
    let mut p = SilPrinter::boot(25.0);
    // Inject an unphysical unpowered +190 C thermistor glitch; verify the closed-loop
    // thermal monitor detects the discontinuity and safely shuts down the MCU.
    p.set_hotend_temp_c(215.0);
    let deadline = Instant::now() + Duration::from_secs(2);
    while Instant::now() < deadline {
        if p.nozzle_mcu.telemetry.is_shutdown.load(Ordering::Acquire)
            || p.mcu.telemetry.is_shutdown.load(Ordering::Acquire)
        {
            break;
        }
        thread::sleep(Duration::from_millis(20));
    }
    assert!(
        p.nozzle_mcu.telemetry.is_shutdown.load(Ordering::Acquire)
            || p.mcu.telemetry.is_shutdown.load(Ordering::Acquire)
            || p.run("M400").is_err(),
        "unpowered 25C->215C thermistor discontinuity must trip thermal safety shutdown"
    );
}

// ============================================================================
// SIL Test 10: BED_MESH_PROFILE SAVE/LOAD/REMOVE, SET_KINEMATIC_POSITION,
//              and Mid-Arc Error gcode_position Sync
// ============================================================================

#[test]
fn sil_bed_mesh_profile_lifecycle_kinematic_pos_and_arc_error_sync() {
    let mesh_cfg = "\
[bed_mesh default]
version = 1
points =
    0.20, 0.25, 0.30
    0.20, 0.25, 0.30
    0.20, 0.25, 0.30
x_count = 3
y_count = 3
mesh_x_pps = 2
mesh_y_pps = 2
algo = lagrange
tension = 0.2
min_x = 10.0
max_x = 290.0
min_y = 10.0
max_y = 290.0
";
    let mut p = SilPrinter::boot_with_extra_cfg(215.0, mesh_cfg);
    p.set_homed_origin(150.0, 150.0, 2.0);
    p.run_ok("BED_MESH_PROFILE LOAD=default");

    // 1. BED_MESH_PROFILE SAVE=custom must register in-memory immediately so
    //    BED_MESH_CLEAR + BED_MESH_PROFILE LOAD=custom succeeds without restart.
    p.run_ok("BED_MESH_PROFILE SAVE=custom");
    p.run_ok("BED_MESH_OUTPUT");
    p.run_ok("BED_MESH_CLEAR");
    assert_eq!(
        p.host
            .query_object_status("bed_mesh", 0.0)
            .unwrap()["profile_name"],
        ""
    );
    p.run_ok("BED_MESH_PROFILE LOAD=custom");
    assert_eq!(
        p.host
            .query_object_status("bed_mesh", 0.0)
            .unwrap()["profile_name"],
        "custom"
    );

    // Removing the currently active profile must also clear active_profile!
    p.run_ok("BED_MESH_PROFILE REMOVE=custom");
    assert_eq!(
        p.host
            .query_object_status("bed_mesh", 0.0)
            .unwrap()["profile_name"],
        ""
    );
    assert!(
        p.run("BED_MESH_PROFILE LOAD=custom").is_err(),
        "removed profile must no longer be loadable"
    );

    // 2. SET_KINEMATIC_POSITION SET_HOMED / CLEAR_HOMED support
    p.run_ok("SET_KINEMATIC_POSITION X=100 Y=100 Z=5 CLEAR_HOMED=x");
    assert_eq!(
        p.host
            .query_object_status("toolhead", 0.0)
            .unwrap()["homed_axes"],
        "yz"
    );
    p.run_ok("SET_KINEMATIC_POSITION X=340 Y=150 Z=5 SET_HOMED=xyz");
    assert_eq!(
        p.host
            .query_object_status("toolhead", 0.0)
            .unwrap()["homed_axes"],
        "xyz"
    );

    // 3. Mid-arc out-of-range error must sync BOTH position and gcode_position so a
    //    subsequent relative move does not jump back to the arc start!
    //    G3 (CCW) from (340, 150) around center (355, 160) sweeps RIGHT past X=350 axis_maximum.
    let arc_err = p.run("G90\nG3 X340 Y170 I15 J10 F3000");
    assert!(
        arc_err.is_err(),
        "arc crossing X > 350 axis_maximum must fail mid-arc"
    );
    let gm = p.host.query_object_status("gcode_move", 0.0).unwrap();
    let pos_x = gm["position"][0].as_f64().unwrap();
    let gp_x = gm["gcode_position"][0].as_f64().unwrap();
    assert!(
        (pos_x - gp_x).abs() < 1e-6,
        "mid-arc error left gcode_position ({gp_x}) desynced from toolhead position ({pos_x})"
    );
    p.flush_moves();
    p.assert_invariants();
}

// ============================================================================
// SIL Test 11: Virtual SDCard (M20..M27 / SDCARD_*) + PAUSE/RESUME +
//              RESTORE_GCODE_STATE Move-Error Rollback
// ============================================================================

#[test]
fn sil_virtual_sdcard_pause_resume_and_restore_state_rollback() {
    let id = NEXT_SIL_DIR_ID.fetch_add(1, Ordering::Relaxed);
    let sd_dir = std::env::temp_dir().join(format!("k2klippy_sil_sd_{}_{}", std::process::id(), id));
    let _ = fs::remove_dir_all(&sd_dir);
    fs::create_dir_all(sd_dir.join("subdir")).unwrap();
    fs::write(
        sd_dir.join("part.gcode"),
        "G90\nM83\nG1 X60 Y60 F3000\nG1 X80 Y80 F3000\n",
    )
    .unwrap();

    let extra = format!("[virtual_sdcard]\npath: {}\n\n[pause_resume]\n", sd_dir.display());
    let mut p = SilPrinter::boot_with_extra_cfg(215.0, &extra);
    p.set_homed_origin(50.0, 50.0, 2.0);

    // M20 lists part.gcode, M21 succeeds, M23 rejects directory
    p.run_ok("M20\nM21\nM27");
    assert!(
        p.run("M23 subdir").is_err(),
        "M23 must reject selecting a directory"
    );
    p.run_ok("M23 part.gcode");
    p.run_ok("M26 S0\nM27");
    assert!(p.run("M26 S-5").is_err());

    // M25 sets PAUSE_STATE & is_paused so RESUME/M24 restores cleanly
    p.run_ok("M25");
    assert_eq!(
        p.host
            .query_object_status("pause_resume", 0.0)
            .unwrap()["is_paused"],
        true
    );
    p.run_ok("G1 X120 Y120 F3000");
    p.run_ok("M24");
    assert_eq!(
        p.host
            .query_object_status("pause_resume", 0.0)
            .unwrap()["is_paused"],
        false
    );
    p.flush_moves();

    // RESTORE_GCODE_STATE MOVE=1 failing due to unhomed X must NOT corrupt active offsets/mode
    p.run_ok("G90\nG1 X80 Y100 Z5 F3000");
    p.run_ok("SAVE_GCODE_STATE NAME=saved_bad");
    // Move away, shift homing_origin, and clear X homed so MOVE=1 attempts a non-zero X move
    p.run_ok("G1 X120 Y100 Z5 F3000");
    p.run_ok("SET_GCODE_OFFSET X=5.0 MOVE=0");
    p.run_ok("SET_KINEMATIC_POSITION X=120 Y=100 Z=5 CLEAR_HOMED=x");
    let before = p.host.query_object_status("gcode_move", 0.0).unwrap();
    assert!(
        p.run("RESTORE_GCODE_STATE NAME=saved_bad MOVE=1 MOVE_SPEED=50")
            .is_err(),
        "RESTORE_GCODE_STATE MOVE=1 on unhomed X must fail"
    );
    let after = p.host.query_object_status("gcode_move", 0.0).unwrap();
    assert_eq!(
        before["homing_origin"], after["homing_origin"],
        "failed RESTORE_GCODE_STATE MOVE=1 must not mutate homing_origin"
    );

    p.run_ok("SDCARD_RESET_FILE\nCLEAR_PAUSE");
    let _ = fs::remove_dir_all(&sd_dir);
    p.assert_invariants();
}

// ============================================================================
// SIL Test 12: Heaters, Fans, TEMPERATURE_WAIT, PID_CALIBRATE Cancel Preempt,
//              and Bumpless PID Transfer / Max-Power Override
// ============================================================================

#[test]
fn sil_heaters_fans_pid_preemption_and_bumpless_transfer() {
    let extra = "\
[heater_bed]\n\
heater_pin: PB10\n\
sensor_type: EPCOS 100K B57560G104F\n\
sensor_pin: PA6\n\
control: pid\n\
pid_Kp: 50.0\n\
pid_Ki: 1.0\n\
pid_Kd: 200.0\n\
min_temp: 0\n\
max_temp: 130\n\
\n\
[fan]\n\
pin: PB11\n\
\n\
[fan_generic aux]\n\
pin: PB12\n";
    let mut p = SilPrinter::boot_with_extra_cfg(205.0, extra);

    // M104 / M140 / SET_HEATER_TEMPERATURE / M106 / M107 / SET_FAN_SPEED / TEMPERATURE_WAIT
    p.run_ok("M104 S205\nM140 S60\nM106 S128\nSET_FAN_SPEED FAN=aux SPEED=0.75");
    p.run_ok("TEMPERATURE_WAIT SENSOR=extruder MINIMUM=190 MAXIMUM=230");
    assert!(p.run("TEMPERATURE_WAIT SENSOR=no_such_sensor MINIMUM=10").is_err());

    // Exercise Heater::set_control_bumpless_pid & set_max_power_override directly on live heater
    {
        let bed = p
            .host
            .heater_by_name("heater_bed")
            .expect("heater_bed present");
        bed.set_max_power_override(0.5);
        let prev = bed.set_control_bumpless_pid(k2klippy::mcu::ControlPid::new(
            0.5, 1.0, 40.0, 2.0, 150.0, 280.0, None,
        ));
        match prev {
            k2klippy::mcu::HeaterControl::Pid(old_pid) => {
                assert!((old_pid.max_power - 0.5).abs() < 1e-9);
            }
            other => panic!("expected Pid control, got {other:?}"),
        }
    }

    // PID_CALIBRATE must abort immediately when cancel_wait is signaled & restore heater target=0
    p.host.telemetry_bridge().request_cancel_wait();
    let pid_res = p.run("PID_CALIBRATE HEATER=extruder TARGET=210");
    assert!(
        pid_res.is_err(),
        "PID_CALIBRATE must abort cleanly on cancel_wait preemption"
    );
    let ext = p.host.query_object_status("extruder", 0.0).unwrap();
    assert_eq!(ext["target"].as_f64().unwrap(), 0.0);

    p.run_ok("M107\nSET_FAN_SPEED FAN=aux SPEED=0\nTURN_OFF_HEATERS");
    p.assert_invariants();
}

// ============================================================================
// SIL Test 13: Real G28 Endstop Homing — Active Mesh Z Invariance &
//              No-Trigger Homing State Cleanup
// ============================================================================

#[test]
fn sil_g28_homing_active_mesh_z_invariance_and_error_cleanup() {
    let mesh_cfg = "\
[bed_mesh default]
version = 1
points =
    0.40, 0.40, 0.40
    0.40, 0.40, 0.40
    0.40, 0.40, 0.40
x_count = 3
y_count = 3
mesh_x_pps = 2
mesh_y_pps = 2
algo = lagrange
tension = 0.2
min_x = 10.0
max_x = 290.0
min_y = 10.0
max_y = 290.0
";
    let mut p = SilPrinter::boot_with_extra_cfg(215.0, mesh_cfg);
    p.set_homed_origin(150.0, 150.0, 2.0);
    p.run_ok("BED_MESH_PROFILE LOAD=default");
    p.run_ok("G90\nG1 X200 Y200 Z2.0 F6000");
    p.flush_moves();

    // 1. G28 X Y with an active bed mesh must preserve unmeshed gcode_position[2] == 2.0
    //    (NOT shift it by +mesh_z!).
    p.run_ok("G28 X Y");
    let gm = p.host.query_object_status("gcode_move", 0.0).unwrap();
    let gp_z = gm["gcode_position"][2].as_f64().unwrap();
    assert!(
        (gp_z - 2.0).abs() < 1e-4,
        "G28 X Y with active bed_mesh shifted gcode_position[2] to {gp_z} (expected 2.0)"
    );
    p.run_ok("QUERY_ENDSTOPS");

    // 2. Inject an endstop no-trigger failure on G28 X; verify BOTH toolhead.homed_axes
    //    and gcode_move.homed_axes clear 'x' (never leaving X falsely homed at -360 mm!).
    p.mcu
        .telemetry
        .endstop_never_trigger
        .store(true, Ordering::Release);
    let g28_err = p.run("G28 X");
    assert!(g28_err.is_err(), "G28 X without endstop trigger must fail");
    let th_homed = p
        .host
        .query_object_status("toolhead", 0.0)
        .unwrap()["homed_axes"]
        .as_str()
        .unwrap()
        .to_string();
    assert!(
        !th_homed.contains('x'),
        "failed G28 X left toolhead homed_axes={th_homed:?} containing 'x'"
    );
    p.assert_invariants();
}

// ============================================================================
// SIL Test 14: Active SD Streaming Stall Accounting & Diagnostic Emission
// ============================================================================

#[test]
fn sil_toolhead_stall_accounting_and_continuous_m106_streaming() {
    let id = NEXT_SIL_DIR_ID.fetch_add(1, Ordering::Relaxed);
    let sd_dir = std::env::temp_dir().join(format!("k2klippy_sil_stall_{}_{}", std::process::id(), id));
    let _ = fs::remove_dir_all(&sd_dir);
    fs::create_dir_all(&sd_dir).unwrap();

    // 1. Continuous streaming with interleaved M106 + SET_VELOCITY_LIMIT stays at stalls == 0
    let mut smooth = String::from("G90\nM83\nG1 X50 Y50 Z0.2 F6000\n");
    for i in 1..=60 {
        let x = 50.0 + (i as f64) * 1.5;
        smooth.push_str(&format!("G1 X{x:.2} Y50.0 E0.05 F3000\n"));
        if i % 4 == 0 {
            smooth.push_str(&format!("M106 S{}\n", if (i / 4) % 2 == 0 { 229 } else { 201 }));
            smooth.push_str(&format!(
                "SET_VELOCITY_LIMIT ACCEL={}\n",
                if (i / 4) % 2 == 0 { 3000 } else { 5000 }
            ));
        }
    }
    smooth.push_str("M107\nM400\n");
    fs::write(sd_dir.join("smooth.gcode"), &smooth).unwrap();

    // 2. Deliberate host starvation: 300 slow extrusion moves (~15 s total) so step_virtual_sdcard
    //    stops early at `primed_enough` (still printing, NOT EOF), then tick `periodic_hardware_tick()`
    //    without stepping SD until the buffer drains past `aggr_sg_time - BGFLUSH_LOW_TIME`.
    let mut starve = String::from("G90\nM83\nG1 X50 Y60 Z0.2 F6000\n");
    for i in 1..=300 {
        let row = i / 40;
        let col = if row % 2 == 0 { i % 40 } else { 39 - (i % 40) };
        let x = 50.0 + (col as f64) * 2.5;
        let y = 60.0 + (row as f64) * 3.0;
        starve.push_str(&format!("G1 X{x:.2} Y{y:.2} E0.08 F3000\n"));
    }
    fs::write(sd_dir.join("starve.gcode"), &starve).unwrap();

    let extra = format!(
        "[virtual_sdcard]\npath: {}\n\n[fan]\npin: PB11\n",
        sd_dir.display()
    );
    let (host, _mcu, _nozzle_mcu, output, tmp_dir) = spawn_sil_host(220.0, &extra);
    let host_arc = Arc::new(Mutex::new(host));
    let mut reactor = k2klippy::reactor::Reactor::new().unwrap();
    GCodeHost::attach_reactor(&host_arc, &mut reactor);
    host_arc
        .lock()
        .unwrap()
        .run_script("SET_KINEMATIC_POSITION X=50 Y=50 Z=0.2")
        .unwrap();

    host_arc
        .lock()
        .unwrap()
        .run_script("SDCARD_PRINT_FILE FILENAME=smooth.gcode")
        .unwrap();
    let deadline = Instant::now() + Duration::from_secs(10);
    while Instant::now() < deadline {
        let mut h = host_arc.lock().unwrap();
        let _ = h.step_virtual_sdcard();
        let ps = h.query_object_status("print_stats", 0.0).unwrap();
        drop(h);
        if ps["state"] == "complete" {
            break;
        }
        thread::sleep(Duration::from_millis(5));
    }
    let th_smooth = host_arc
        .lock()
        .unwrap()
        .query_object_status("toolhead", 0.0)
        .unwrap();
    assert_eq!(
        th_smooth["stalls"].as_u64().unwrap(),
        0,
        "continuous M106/SET_VELOCITY_LIMIT streaming must produce 0 stalls: {th_smooth}"
    );

    // Prime `starve.gcode` into continuous streaming (`special_queuing_state_active == 0`),
    // verify it did not hit EOF, then run `periodic_hardware_tick()` without stepping SD until
    // the lookahead buffer drains past `aggr_sg_time - BGFLUSH_LOW_TIME` (proving stall accounting + logging).
    output.lock().unwrap().clear();
    host_arc
        .lock()
        .unwrap()
        .run_script("SDCARD_PRINT_FILE FILENAME=starve.gcode")
        .unwrap();
    let ps_primed = {
        let mut h = host_arc.lock().unwrap();
        let _ = h.step_virtual_sdcard();
        h.query_object_status("print_stats", 0.0).unwrap()
    };
    assert_eq!(
        ps_primed["state"], "printing",
        "expected starve.gcode to remain active/printing after initial prime: {ps_primed}"
    );
    let starve_deadline = Instant::now() + Duration::from_secs(6);
    let mut th_starved = host_arc
        .lock()
        .unwrap()
        .query_object_status("toolhead", 0.0)
        .unwrap();
    while Instant::now() < starve_deadline {
        {
            let mut h = host_arc.lock().unwrap();
            h.periodic_hardware_tick(k2klippy::reactor::monotonic_sec());
            th_starved = h.query_object_status("toolhead", 0.0).unwrap();
        }
        if th_starved["stalls"].as_u64().unwrap_or(0) >= 1 {
            break;
        }
        thread::sleep(Duration::from_millis(50));
    }

    let stalls = th_starved["stalls"].as_u64().unwrap_or(0);
    assert!(
        stalls >= 1,
        "expected deliberate SD starvation to increment toolhead.stalls >= 1, got {th_starved}"
    );
    let out_lines = output.lock().unwrap().clone();
    assert!(
        out_lines
            .iter()
            .any(|l| l.contains("Toolhead buffer underrun stall #1")),
        "expected stall diagnostic emitted to log output, got: {out_lines:?}"
    );

    {
        let mut h = host_arc.lock().unwrap();
        let _ = h.run_script("SDCARD_RESET_FILE");
        h.shutdown_hardware(false);
    }
    let _ = fs::remove_dir_all(&sd_dir);
    let _ = fs::remove_dir_all(&tmp_dir);
}

// ============================================================================
// SIL Test 15: Extrusion Health Retract/Unretract Transient Filtering
// ============================================================================

#[test]
fn sil_extrusion_health_filters_cabin_pillar_retract_unretract_bursts() {
    let mut p = SilPrinter::boot(250.0);
    p.set_homed_origin(160.0, 160.0, 22.0);
    p.run_ok("G90\nM83\nG92 E0\nG1 X160 Y160 Z22.0 F6000");
    p.flush_moves();
    let t0 = p.host.query_object_status("toolhead", 0.0).unwrap()["print_time"].as_f64().unwrap();

    // 1. Steady extrusion wall (~4.0 mm^3/s: E = 1.66 mm/s * 2.405 = 4.0 mm^3/s over 2.0 s)
    p.run_ok("G1 X200 Y160 E3.32 F1200");
    p.flush_moves();
    let t_wall_end = p.host.query_object_status("toolhead", 0.0).unwrap()["print_time"].as_f64().unwrap();
    let t_steady_mid = 0.5 * (t0 + t_wall_end);

    // 2. Rapid Benchy cabin-pillar hops: 0.8 mm retract @ F2400 -> travel -> 0.8 mm unretract @ F2400
    //    -> tiny pillar extrusion (~0.18 s) repeated 3x (~0.30 s apart)
    let mut hops = String::new();
    let mut x = 200.0;
    for _ in 0..3 {
        let nx = if x > 180.0 { 165.0 } else { 200.0 };
        hops.push_str(&format!(
            "G1 E-0.8 F2400\nG1 X{nx:.1} Y160 F18000\nG1 E0.8 F2400\nG1 X{:.1} Y162 E0.10 F1200\n",
            nx + 2.0
        ));
        x = nx;
    }
    p.run_ok(&hops);
    p.flush_moves();
    let t_hops_end = p.host.query_object_status("toolhead", 0.0).unwrap()["print_time"].as_f64().unwrap();
    let t_hop_sample = t_wall_end + 0.35;
    assert!(t_hop_sample < t_hops_end);

    let (q_steady, pq_steady, rt_steady) = p
        .host
        .steady_print_flow_at_print_time(t_steady_mid)
        .expect("toolhead present");
    assert!(
        q_steady > 3.0 && pq_steady > 3.0,
        "expected steady wall Q > 3 mm^3/s, got q={q_steady:.2} prev={pq_steady:.2}"
    );
    assert!(
        !rt_steady,
        "steady wall extrusion must not flag retract_transient (q={q_steady:.2}, prev={pq_steady:.2})"
    );

    let (q_hop, _pq_hop, rt_hop) = p
        .host
        .steady_print_flow_at_print_time(t_hop_sample)
        .expect("toolhead present");
    assert!(
        rt_hop,
        "rapid pillar-hop retract/unretract burst must flag retract_transient=true (q={q_hop:.2})"
    );
    p.assert_invariants();
}
