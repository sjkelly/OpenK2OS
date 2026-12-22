//! Comprehensive integration tests for `k2klippy::{msgproto, clocksync, mcu, motion}`:
//! - Real harvested K2 Plus `mcu` (`gd32f303xe`) & `nozzle_mcu` (`gd32f303xb`) zlib dictionaries
//! - Full dual-MCU (`mcu` + `nozzle_mcu`) fake-MCU Unix `socketpair` wire handshake
//! - End-to-end zero-CFFI `G1` + `G2` CoreXY + 7-segment S-curve + `BedMesh` + `InputShaper`
//!   + `ExcludeObject` + `Extruder` (`pressure_advance`) -> real compressed `queue_step` packets
//! - Multi-MCU `HomingEndstop` (`trdispatch`) + `force_stop_homing`
//! - `/dev/null` simulated MCU mode, `GD32F303` `temperature_mcu`, K2 `>280 °C` high-temp PID,
//!   `PID_CALIBRATE` relay autotune, `HeaterFan` + tachometer RPM, and `VerifyHeater` watchdog.

use std::collections::BTreeMap;
use std::fs;
use std::io::{Read, Write};
use std::os::unix::io::IntoRawFd;
use std::os::unix::net::UnixStream;
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use flate2::write::ZlibEncoder;
use flate2::Compression;
use k2chelper::SQT_UART;
use serde_json::Value;

use k2klippy::clocksync::McuClockSync;
use k2klippy::mcu::{
    default_simulated_dict_json, ControlAutoTune, ControlBangBang, ControlPid, CoolingFan, Heater,
    HeaterControl, HeaterFan, HeaterManager, Mcu, McuAdc, McuAdcPool, McuButtons, McuDigitalOut,
    McuError, McuInternalTempConverter, McuPulseCounter, McuPwm, McuRegistry, McuTransport,
    PassiveTempSensor, PinParams, PinRegistry, RestartMethod, SteinhartHartThermistor,
    TemperatureConverter, VerifyHeater, PID_PARAM_BASE,
};
use k2klippy::motion::{
    AxisShaperParams, BedMeshProfile, ExcludeObjectDefinition, ExtruderKinConfig,
    FocKinematicsEnvelopeConfig, HomingEndstop, InputShaperConfig, MeshAlgorithm, ShaperType,
    StepperConfig, StepperKinSpec, Toolhead, ToolheadConfig, ZTilt, ENDSTOP_SAMPLE_COUNT,
    ENDSTOP_SAMPLE_TIME, TRSYNC_REASON_ENDSTOP_HIT, TRSYNC_REASON_HOST_REQUEST,
};
use k2klippy::msgproto::{
    check_msgblock, compute_config_crc, encode_msgblock, MessageParser, ParamValue,
    MESSAGE_HEADER_SIZE, MESSAGE_MIN, MESSAGE_POS_SEQ, MESSAGE_SEQ_MASK, MESSAGE_TRAILER_SIZE,
};

const HARVESTED_K2PLUS_DICTS_PATH: &str =
    "/home/sjkelly/.gemini/antigravity/brain/7432a673-ca6c-4aae-a16f-fd6924b3ebb6/scratch/k2plus_mcu_dicts.json";

fn decode_base64(input: &str) -> Vec<u8> {
    fn val(b: u8) -> Option<u8> {
        match b {
            b'A'..=b'Z' => Some(b - b'A'),
            b'a'..=b'z' => Some(b - b'a' + 26),
            b'0'..=b'9' => Some(b - b'0' + 52),
            b'+' => Some(62),
            b'/' => Some(63),
            _ => None,
        }
    }
    let clean: Vec<u8> = input
        .bytes()
        .filter(|&b| !b.is_ascii_whitespace() && b != b'=')
        .collect();
    let mut out = Vec::with_capacity(clean.len() * 3 / 4);
    for chunk in clean.chunks(4) {
        if chunk.len() < 2 {
            break;
        }
        let b0 = val(chunk[0]).unwrap();
        let b1 = val(chunk[1]).unwrap();
        out.push((b0 << 2) | (b1 >> 4));
        if chunk.len() >= 3 {
            let b2 = val(chunk[2]).unwrap();
            out.push((b1 << 4) | (b2 >> 2));
            if chunk.len() == 4 {
                let b3 = val(chunk[3]).unwrap();
                out.push((b2 << 6) | b3);
            }
        }
    }
    out
}

fn synthetic_k2_gd32_dict_json(mcu_chip: &str) -> String {
    let mut v: Value = serde_json::from_str(&default_simulated_dict_json()).unwrap();
    v["config"]["MCU"] = Value::String(mcu_chip.to_string());
    v["config"]["RESERVE_PINS_serial"] = Value::String("PA2,PA3".to_string());
    // Include custom Creality K2 commands & negative-msgid responses matching real hardware
    v["commands"]["config_fancheck oid=%c fan_num=%c fan0_pin=%c pull_up0=%c fan1_pin=%c pull_up1=%c fan2_pin=%c pull_up2=%c fan3_pin=%c pull_up3=%c fan4_pin=%c pull_up4=%c"] = Value::from(19);
    v["commands"]["query_z_align oid=%c enable=%c quickSpeed=%u slowSpeed=%u risingDist=%u filterCnt=%c safeDist=%u"] = Value::from(14);
    v["commands"]["start_prtouch_pres oid=%c cfg_regs=%c acq_tick=%u ned_tftr=%c ned_hftr=%c ned_lftr=%u min_hold=%i max_hold=%i add_hold=%i lmt_dead=%u"] = Value::from(48);
    v["commands"]["config_lis2dw oid=%c spi_oid=%c"] = Value::from(63);
    v["responses"]["lis2dw_data oid=%c sequence=%hu data=%*s"] = Value::from(-25);
    v["responses"]["resault_prtouch_pres oid=%c tri_chxs=%c buf_len=%c ch=%c idx=%c len=%c ticks=%.*s datas=%.*s"] = Value::from(-30);
    v["responses"]["resault_prtouch_step_cnt oid=%c cnt_x=%i cnt_y=%i cnt_z=%i"] = Value::from(-32);
    v["output"]["Timer too close"] = Value::from(80);
    v["output"]["allocMax=%u usedMax=%u"] = Value::from(85);
    serde_json::to_string(&v).unwrap()
}

fn zlib_compress(data: &[u8]) -> Vec<u8> {
    let mut enc = ZlibEncoder::new(Vec::new(), Compression::default());
    enc.write_all(data).unwrap();
    enc.finish().unwrap()
}

#[test]
fn test_real_k2plus_harvested_mcu_dictionaries_and_vlq_quirks() {
    // 1. Always test synthetic K2 GD32F303 dictionary with negative msgids (-32..95) + Creality cmds
    for chip in ["gd32f303xe", "gd32f303xb"] {
        let raw_json = synthetic_k2_gd32_dict_json(chip);
        let compressed = zlib_compress(raw_json.as_bytes());
        let mut mp = MessageParser::new(chip);
        mp.process_identify(&compressed, true).unwrap();
        assert_eq!(mp.get_constant_str("MCU").as_deref(), Some(chip));
        assert_eq!(mp.get_constant_i64("CLOCK_FREQ"), Some(120_000_000));
        assert_eq!(mp.get_constant_i64("ADC_MAX"), Some(4095));
        assert_eq!(mp.lookup_enum_value("pin", "PA0"), Some(0));
        assert_eq!(mp.lookup_enum_value("pin", "PB8"), Some(24));
        assert_eq!(mp.lookup_enum_value("pin", "PC15"), Some(47));
        assert_eq!(mp.lookup_enum_value("pin", "PD15"), Some(63));
        assert_eq!(mp.lookup_enum_value("pin", "ADC_TEMPERATURE"), Some(254));

        // Verify negative msgid -32 (`resault_prtouch_step_cnt`) roundtrips in 1-byte signed VLQ!
        let prt_fmt = mp
            .lookup_command("resault_prtouch_step_cnt oid=%c cnt_x=%i cnt_y=%i cnt_z=%i")
            .unwrap();
        assert_eq!(prt_fmt.msgid, -32);
        assert_eq!(prt_fmt.msgid_bytes, vec![0x60]); // -32 & 0x7f == 0x60!
        let payload = prt_fmt
            .encode(&[
                ParamValue::Int(3),
                ParamValue::Int(-1250),
                ParamValue::Int(1250),
                ParamValue::Int(-42),
            ])
            .unwrap();
        let frame = encode_msgblock(7, &payload).unwrap();
        let parsed = mp.parse(&frame).unwrap();
        assert_eq!(parsed.name, "resault_prtouch_step_cnt");
        assert_eq!(parsed.get_i32("cnt_x"), Some(-1250));
        assert_eq!(parsed.get_i32("cnt_y"), Some(1250));
        assert_eq!(parsed.get_i32("cnt_z"), Some(-42));
    }

    // 2. When `@probe`'s live-harvested `k2plus_mcu_dicts.json` is present on disk,
    // verify BOTH real `mcu` (`gd32f303xe`) and `nozzle_mcu` (`gd32f303xb`) raw zlib blobs!
    let p = Path::new(HARVESTED_K2PLUS_DICTS_PATH);
    if p.exists() {
        let content = fs::read_to_string(p).unwrap();
        let root: Value = serde_json::from_str(&content).unwrap();
        for (mcu_name, expected_chip, has_pd) in [
            ("mcu", "gd32f303xe", true),
            ("nozzle_mcu", "gd32f303xb", false),
        ] {
            let entry = &root["mcus"][mcu_name];
            let b64 = entry["raw_zlib_b64"].as_str().unwrap();
            let raw_zlib = decode_base64(b64);
            assert_eq!(
                raw_zlib.len(),
                entry["raw_zlib_len"].as_u64().unwrap() as usize
            );

            let mut mp = MessageParser::new(mcu_name);
            mp.process_identify(&raw_zlib, true).unwrap();
            assert_eq!(mp.get_constant_str("MCU").as_deref(), Some(expected_chip));
            assert_eq!(mp.get_constant_i64("CLOCK_FREQ"), Some(120_000_000));
            assert_eq!(mp.get_constant_i64("ADC_MAX"), Some(4095));
            assert_eq!(mp.get_constant_i64("RECEIVE_WINDOW"), Some(192));
            // 2 default identify messages + 75 commands + 32 responses + 2 outputs == 111
            // (Wait: identify and identify_response overlap ids 1 and 0 in `messages_by_id`,
            // while `messages` vec appends 2 defaults + 109 dict entries == 111!)
            assert_eq!(mp.messages.len(), 111);
            assert_eq!(mp.lookup_enum_value("pin", "PA0"), Some(0));
            assert_eq!(mp.lookup_enum_value("pin", "PB15"), Some(31));
            assert_eq!(mp.lookup_enum_value("pin", "PC13"), Some(45));
            assert_eq!(mp.lookup_enum_value("pin", "ADC_TEMPERATURE"), Some(254));
            assert_eq!(mp.lookup_enum_value("pin", "PD15").is_some(), has_pd);

            // Check custom Creality commands & negative responses in real firmware dictionary
            assert!(mp.get_message_by_name("start_prtouch_pres").is_some());
            assert!(mp.get_message_by_name("query_z_align").is_some());
            assert!(mp.get_message_by_name("config_fancheck").is_some());
            assert_eq!(
                mp.get_message_by_name("analog_in_state").unwrap().msgid,
                -29
            );
            assert_eq!(mp.get_message_by_name("lis2dw_data").unwrap().msgid, -25);
            assert_eq!(
                mp.get_message_by_name("resault_prtouch_step_cnt")
                    .unwrap()
                    .msgid,
                -32
            );

            // Compile real K2 command with multiple `*_pin` enum suffixes
            let fan_cmd = mp
                .create_command(
                    "config_fancheck oid=1 fan_num=2 fan0_pin=PA0 pull_up0=1 fan1_pin=PB1 pull_up1=1 fan2_pin=PC2 pull_up2=0 fan3_pin=PA3 pull_up3=0 fan4_pin=PA4 pull_up4=0",
                )
                .unwrap();
            let fan_frame = encode_msgblock(2, &fan_cmd).unwrap();
            let fan_parsed = mp.parse(&fan_frame).unwrap();
            assert_eq!(fan_parsed.get_str("fan1_pin"), Some("PB1"));
            assert_eq!(fan_parsed.get_str("fan2_pin"), Some("PC2"));
        }
    }
}

// ============================================================================
// Full Fake-MCU Wire Emulator over Unix `socketpair`
// ============================================================================

#[derive(Debug, Clone, Default)]
struct FakeButtonsOid {
    pub last_pressed: u8,
    pub ack_count: u8,
    pub retransmit_count: u8,
    pub reports: Vec<u8>,
}

struct FakeMcuState {
    pub received_cmds: Mutex<Vec<String>>,
    pub queue_step_count_by_oid: Mutex<Vec<(u32, u32)>>, // `(oid, count)`
    /// `(oid, first_step_clk32, arrival_now32)` for verifying 32-bit `timer_is_before` safety
    pub first_step_clocks_by_oid: Mutex<Vec<(u32, u32, u32)>>,
    pub set_dir_by_oid: Mutex<Vec<(u32, u32)>>,
    pub digital_pwm_by_oid: Mutex<Vec<(u32, u32)>>,
    /// `(oid, req_clk32, on_ticks, arrival_now32)` for every `queue_digital_out`
    pub digital_out_clocks_by_oid: Mutex<Vec<(u32, u32, u32, u32)>>,
    pub stepper_pos_by_oid: Mutex<BTreeMap<u32, i32>>,
    pub buttons_fw: Mutex<BTreeMap<u32, FakeButtonsOid>>,
    pub is_config: AtomicBool,
    pub is_shutdown: AtomicBool,
    pub shutdown_reason: Mutex<String>,
    pub finalized_crc: AtomicU32,
    pub computed_crc: AtomicU32,
    pub auto_trigger_endstop_after_steps: AtomicU32,
    pub extra_halt_oversteps: AtomicU32,
    pub base_clock_ticks: AtomicU64,
    /// Simulated UART bootloader silence window (ms since `start_instant`) during which incoming
    /// host `identify` frames are ignored without ACKing or advancing `tx_seq`.
    pub bootloader_blackout_until_ms: AtomicU32,
    pub bootloader_dropped_reads: AtomicU32,
}

impl FakeMcuState {
    fn new(base_clock_ticks: u64) -> Arc<Self> {
        Arc::new(Self {
            received_cmds: Mutex::new(Vec::new()),
            queue_step_count_by_oid: Mutex::new(Vec::new()),
            first_step_clocks_by_oid: Mutex::new(Vec::new()),
            set_dir_by_oid: Mutex::new(Vec::new()),
            digital_pwm_by_oid: Mutex::new(Vec::new()),
            digital_out_clocks_by_oid: Mutex::new(Vec::new()),
            stepper_pos_by_oid: Mutex::new(BTreeMap::new()),
            buttons_fw: Mutex::new(BTreeMap::new()),
            is_config: AtomicBool::new(false),
            is_shutdown: AtomicBool::new(false),
            shutdown_reason: Mutex::new("Command request".to_string()),
            finalized_crc: AtomicU32::new(0),
            computed_crc: AtomicU32::new(0),
            auto_trigger_endstop_after_steps: AtomicU32::new(0),
            extra_halt_oversteps: AtomicU32::new(0),
            base_clock_ticks: AtomicU64::new(base_clock_ticks),
            bootloader_blackout_until_ms: AtomicU32::new(0),
            bootloader_dropped_reads: AtomicU32::new(0),
        })
    }
}

struct RunningFakeMcu {
    pub host_fd: i32,
    pub state: Arc<FakeMcuState>,
    stop: Arc<AtomicBool>,
    tx_lock: Arc<Mutex<UnixStream>>,
    tx_seq: Arc<AtomicU32>,
    parser: Arc<MessageParser>,
    start_instant: Instant,
    freq: f64,
    handle: Option<thread::JoinHandle<()>>,
}

impl RunningFakeMcu {
    fn spawn(mcu_chip: &str, freq: f64) -> Self {
        Self::spawn_at_uptime(mcu_chip, freq, 1_000_000)
    }

    fn spawn_at_uptime(mcu_chip: &str, freq: f64, base_clock_ticks: u64) -> Self {
        let (host_stream, mut mcu_stream) = UnixStream::pair().unwrap();
        host_stream.set_nonblocking(true).unwrap();
        mcu_stream
            .set_read_timeout(Some(Duration::from_millis(20)))
            .unwrap();
        let mcu_tx = mcu_stream.try_clone().unwrap();
        let tx_lock = Arc::new(Mutex::new(mcu_tx));

        let dict_json = if Path::new(HARVESTED_K2PLUS_DICTS_PATH).exists() {
            let content = fs::read_to_string(HARVESTED_K2PLUS_DICTS_PATH).unwrap();
            let root: Value = serde_json::from_str(&content).unwrap();
            let key = if mcu_chip == "gd32f303xb" {
                "nozzle_mcu"
            } else {
                "mcu"
            };
            root["mcus"][key]["raw_json"].as_str().unwrap().to_string()
        } else {
            synthetic_k2_gd32_dict_json(mcu_chip)
        };
        let zlib_dict = zlib_compress(dict_json.as_bytes());
        let mut mp = MessageParser::new(mcu_chip);
        mp.process_identify(&zlib_dict, true).unwrap();
        let parser = Arc::new(mp);

        let state = FakeMcuState::new(base_clock_ticks);
        let state_th = Arc::clone(&state);
        let stop = Arc::new(AtomicBool::new(false));
        let stop_th = Arc::clone(&stop);
        let tx_th = Arc::clone(&tx_lock);
        let tx_seq = Arc::new(AtomicU32::new(1));
        let seq_th = Arc::clone(&tx_seq);
        let mp_th = Arc::clone(&parser);
        let start_instant = Instant::now();

        let handle = thread::spawn(move || {
            let mut rx_buf: Vec<u8> = Vec::with_capacity(4096);
            let mut tmp = [0u8; 512];
            let mut cfg_accum: Vec<String> = Vec::new();

            // Cycle-accurate firmware state matching `src/stepper.c`, `src/trsync.c`, `src/endstop.c`
            let mut stepper_dir: BTreeMap<u32, i32> = BTreeMap::new();
            let mut stepper_clk32: BTreeMap<u32, u32> = BTreeMap::new();
            let mut stepper_trsync_bind: BTreeMap<u32, u32> = BTreeMap::new();
            let mut stepper_homing_steps: BTreeMap<u32, u32> = BTreeMap::new();
            let mut trsync_armed: BTreeMap<u32, bool> = BTreeMap::new();
            // `trsync_oid -> (latched_reason, trig_clk32, halt_clk32)`
            let mut trsync_latched: BTreeMap<u32, (u32, u32, u32)> = BTreeMap::new();
            let mut endstop_trsync_oid: Option<u32> = None;
            let mut endstop_rest_ticks: u32 = 1;
            let mut endstop_latched_next_clk32: Option<u32> = None;

            let current_clock64 = || -> u64 {
                let elapsed = start_instant.elapsed().as_secs_f64();
                state_th.base_clock_ticks.load(Ordering::Acquire) + ((elapsed * freq) as u64)
            };

            while !stop_th.load(Ordering::Acquire) {
                match mcu_stream.read(&mut tmp) {
                    Ok(0) => break,
                    Ok(n) => {
                        let blackout_ms =
                            state_th.bootloader_blackout_until_ms.load(Ordering::Acquire);
                        if blackout_ms > 0
                            && start_instant.elapsed() < Duration::from_millis(blackout_ms as u64)
                        {
                            // Inside GD32F303XB UART bootloader: drop Klipper frames silently
                            // without ACKing or advancing `seq_th`, and emit bootloader chatter!
                            let prev = state_th
                                .bootloader_dropped_reads
                                .fetch_add(1, Ordering::AcqRel);
                            if prev == 0 {
                                let _ = tx_th.lock().unwrap().write_all(b"GD32BOOT\r\n");
                            }
                            rx_buf.clear();
                            continue;
                        }
                        rx_buf.extend_from_slice(&tmp[..n]);
                    }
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
                    let cur_seq = (seq_th.load(Ordering::Acquire) as u8) & MESSAGE_SEQ_MASK;
                    if pkt_seq != cur_seq {
                        let ack = encode_msgblock(cur_seq, &[]).unwrap();
                        let _ = tx_th.lock().unwrap().write_all(&ack);
                        continue;
                    }
                    let next_seq = (cur_seq.wrapping_add(1)) & MESSAGE_SEQ_MASK;
                    seq_th.store(next_seq as u32, Ordering::Release);

                    // Immediate ACK frame
                    let ack = encode_msgblock(next_seq, &[]).unwrap();
                    let _ = tx_th.lock().unwrap().write_all(&ack);

                    if flen == MESSAGE_MIN {
                        continue;
                    }

                    // A single wire msgblock from `steppersync` may pack MULTIPLE commands.
                    let payload = &frame[MESSAGE_HEADER_SIZE..flen - MESSAGE_TRAILER_SIZE];
                    let mut pos = 0usize;
                    while pos < payload.len() {
                        let Ok(msgid64) = k2klippy::msgproto::parse_vlq(payload, &mut pos, true)
                        else {
                            break;
                        };
                        let msgid = msgid64 as i32;
                        let Some(k2klippy::msgproto::CompiledMessage::Message(mf)) =
                            mp_th.messages_by_id.get(&msgid)
                        else {
                            break;
                        };
                        let Ok(params) = mf.parse_payload(payload, &mut pos) else {
                            break;
                        };
                        let formatted = mf.format_params(&params);
                        state_th.received_cmds.lock().unwrap().push(formatted.clone());

                        // Exact `src/command.c:346` `HF_IN_SHUTDOWN` gate (note `debug_nop` HAS
                        // `HF_IN_SHUTDOWN` in `src/debugcmds.c:59`, whereas `allocate_oids` does NOT!).
                        let hf_in_shutdown = matches!(
                            mf.name.as_str(),
                            "identify"
                                | "get_uptime"
                                | "get_clock"
                                | "get_config"
                                | "emergency_stop"
                                | "clear_shutdown"
                                | "debug_nop"
                                | "debug_ping"
                                | "debug_read"
                                | "debug_write"
                                | "reset"
                        );
                        if state_th.is_shutdown.load(Ordering::Acquire) && !hf_in_shutdown {
                            let reason_str = state_th.shutdown_reason.lock().unwrap().clone();
                            let sid = mp_th
                                .lookup_enum_value("static_string_id", &reason_str)
                                .unwrap_or(28);
                            let is_fmt = mp_th.get_message_by_name("is_shutdown").unwrap();
                            let rp = is_fmt.encode(&[ParamValue::Int(sid)]).unwrap();
                            let s_now = (seq_th.load(Ordering::Acquire) as u8) & MESSAGE_SEQ_MASK;
                            let resp_frame = encode_msgblock(s_now, &rp).unwrap();
                            let _ = tx_th.lock().unwrap().write_all(&resp_frame);
                            continue;
                        }

                        let mut reply_payload: Option<Vec<u8>> = None;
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
                                let resp_fmt =
                                    mp_th.get_message_by_name("identify_response").unwrap();
                                reply_payload = Some(
                                    resp_fmt
                                        .encode(&[
                                            ParamValue::Int(off as i64),
                                            ParamValue::Bytes(slice.to_vec()),
                                        ])
                                        .unwrap(),
                                );
                            }
                            "get_uptime" => {
                                let clk = current_clock64();
                                let resp_fmt = mp_th.get_message_by_name("uptime").unwrap();
                                reply_payload = Some(
                                    resp_fmt
                                        .encode(&[
                                            ParamValue::Int((clk >> 32) as i64),
                                            ParamValue::Int((clk & 0xffff_ffff) as i64),
                                        ])
                                        .unwrap(),
                                );
                            }
                            "get_clock" => {
                                let clk = current_clock64();
                                let resp_fmt = mp_th.get_message_by_name("clock").unwrap();
                                reply_payload = Some(
                                    resp_fmt
                                        .encode(&[ParamValue::Int((clk & 0xffff_ffff) as i64)])
                                        .unwrap(),
                                );
                            }
                            "get_config" => {
                                let is_c = state_th.is_config.load(Ordering::Acquire) as i64;
                                let is_sh = state_th.is_shutdown.load(Ordering::Acquire) as i64;
                                let crc = state_th.finalized_crc.load(Ordering::Acquire) as i64;
                                let mc = if is_c != 0 { 1024 } else { 0 };
                                let resp_fmt = mp_th.get_message_by_name("config").unwrap();
                                reply_payload = Some(
                                    resp_fmt
                                        .encode(&[
                                            ParamValue::Int(is_c),
                                            ParamValue::Int(crc),
                                            ParamValue::Int(is_sh),
                                            ParamValue::Int(mc),
                                        ])
                                        .unwrap(),
                                );
                            }
                            "clear_shutdown" => {
                                state_th.is_shutdown.store(false, Ordering::Release);
                            }
                            "allocate_oids" => {
                                cfg_accum.clear();
                                cfg_accum.push(formatted);
                            }
                            "reset" | "config_reset" => {
                                cfg_accum.clear();
                                state_th.is_config.store(false, Ordering::Release);
                                state_th.is_shutdown.store(false, Ordering::Release);
                                state_th.finalized_crc.store(0, Ordering::Release);
                            }
                            n if n.starts_with("config_")
                                || n == "set_digital_out_pwm_cycle"
                                || n == "buttons_add" =>
                            {
                                if n == "config_stepper" {
                                    let oid =
                                        params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                    state_th
                                        .stepper_pos_by_oid
                                        .lock()
                                        .unwrap()
                                        .entry(oid)
                                        .or_insert(0);
                                    stepper_dir.insert(oid, -1);
                                    stepper_clk32.insert(oid, 0);
                                }
                                if !state_th.is_config.load(Ordering::Acquire) {
                                    cfg_accum.push(formatted);
                                }
                            }
                            "finalize_config" => {
                                let host_crc = params
                                    .get("crc")
                                    .and_then(ParamValue::as_u32)
                                    .unwrap_or(0);
                                let calc_crc = compute_config_crc(&cfg_accum);
                                state_th.computed_crc.store(calc_crc, Ordering::Release);
                                state_th.finalized_crc.store(host_crc, Ordering::Release);
                                state_th.is_config.store(true, Ordering::Release);
                            }
                            "reset_step_clock" => {
                                let oid =
                                    params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                let clk =
                                    params.get("clock").and_then(ParamValue::as_u32).unwrap_or(0);
                                stepper_clk32.insert(oid, clk);
                                stepper_trsync_bind.remove(&oid);
                                stepper_homing_steps.remove(&oid);
                            }
                            "set_next_step_dir" => {
                                let oid =
                                    params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                let dir =
                                    params.get("dir").and_then(ParamValue::as_u32).unwrap_or(0);
                                state_th.set_dir_by_oid.lock().unwrap().push((oid, dir));
                                // `src/stepper.c`: `dir == 1` increments position, `dir == 0` decrements
                                stepper_dir.insert(oid, if dir != 0 { 1 } else { -1 });
                            }
                            "stepper_stop_on_trigger" => {
                                let oid =
                                    params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                let tr_oid = params
                                    .get("trsync_oid")
                                    .and_then(ParamValue::as_u32)
                                    .unwrap_or(0);
                                stepper_trsync_bind.insert(oid, tr_oid);
                                stepper_homing_steps.insert(oid, 0);
                            }
                            "queue_step" => {
                                let oid =
                                    params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                let mut interval = params
                                    .get("interval")
                                    .and_then(ParamValue::as_u32)
                                    .unwrap_or(0);
                                let cnt =
                                    params.get("count").and_then(ParamValue::as_u32).unwrap_or(0);
                                let add = params
                                    .get("add")
                                    .and_then(ParamValue::as_i32)
                                    .unwrap_or(0);
                                state_th
                                    .queue_step_count_by_oid
                                    .lock()
                                    .unwrap()
                                    .push((oid, cnt));

                                let step_delta = *stepper_dir.get(&oid).unwrap_or(&-1);
                                let mut clk = *stepper_clk32.get(&oid).unwrap_or(&0);
                                let bound_tr = stepper_trsync_bind.get(&oid).copied();
                                let first_clk32 = clk.wrapping_add(interval);
                                let past_latched_halt = bound_tr
                                    .and_then(|tr_oid| trsync_latched.get(&tr_oid))
                                    .is_some_and(|&(_, _, halt_clk)| {
                                        (first_clk32.wrapping_sub(halt_clk) as i32) > 0
                                    });
                                if cnt > 0 && !past_latched_halt {
                                    let arrival_now32 = (current_clock64() & 0xffff_ffff) as u32;
                                    state_th
                                        .first_step_clocks_by_oid
                                        .lock()
                                        .unwrap()
                                        .push((oid, first_clk32, arrival_now32));
                                }
                                let trig_thresh = state_th
                                    .auto_trigger_endstop_after_steps
                                    .load(Ordering::Acquire);
                                let oversteps =
                                    state_th.extra_halt_oversteps.load(Ordering::Acquire);

                                let mut emit_trsync: Option<(u32, u32, u32, u32)> = None;
                                {
                                    let mut pos_map = state_th.stepper_pos_by_oid.lock().unwrap();
                                    let p_entry = pos_map.entry(oid).or_insert(0);

                                    for _ in 0..cnt {
                                        clk = clk.wrapping_add(interval);
                                        let cur_interval = interval;
                                        interval = interval.wrapping_add(add as u32);

                                        if let Some(tr_oid) = bound_tr {
                                            if let Some(&(_, _, halt_clk)) =
                                                trsync_latched.get(&tr_oid)
                                            {
                                                // Execute steps only up to `halt_clk` (`timer_is_before` in 32-bit modular arithmetic)
                                                if (clk.wrapping_sub(halt_clk) as i32) > 0 {
                                                    break;
                                                }
                                            }
                                            *p_entry += step_delta;
                                            let seen = stepper_homing_steps.entry(oid).or_insert(0);
                                            *seen = seen.saturating_add(1);
                                            if trig_thresh > 0
                                                && *seen == trig_thresh
                                                && !trsync_latched.contains_key(&tr_oid)
                                                && trsync_armed.get(&tr_oid).copied().unwrap_or(false)
                                            {
                                                let halt_clk = clk.wrapping_add(
                                                    cur_interval.saturating_mul(oversteps),
                                                );
                                                trsync_latched.insert(
                                                    tr_oid,
                                                    (TRSYNC_REASON_ENDSTOP_HIT, clk, halt_clk),
                                                );
                                                trsync_armed.insert(tr_oid, false);
                                                if endstop_trsync_oid == Some(tr_oid) {
                                                    endstop_latched_next_clk32 = Some(
                                                        clk.wrapping_add(endstop_rest_ticks),
                                                    );
                                                }
                                                emit_trsync = Some((
                                                    tr_oid,
                                                    TRSYNC_REASON_ENDSTOP_HIT,
                                                    clk,
                                                    halt_clk,
                                                ));
                                            }
                                        } else {
                                            *p_entry += step_delta;
                                        }
                                    }
                                }
                                stepper_clk32.insert(oid, clk);

                                if let Some((tr_oid, reason, trig_clk, halt_clk)) = emit_trsync {
                                    // Deliver `trsync_state` once the simulated hardware clock
                                    // physically reaches `halt_clk`, WITHOUT blocking the wire ACK loop!
                                    let tr_fmt =
                                        mp_th.get_message_by_name("trsync_state").unwrap();
                                    let tr_payload = tr_fmt
                                        .encode(&[
                                            ParamValue::Int(tr_oid as i64),
                                            ParamValue::Int(0), // can_trigger = 0
                                            ParamValue::Int(reason as i64),
                                            ParamValue::Int(trig_clk as i64),
                                        ])
                                        .unwrap();
                                    let tx_d = Arc::clone(&tx_th);
                                    let seq_d = Arc::clone(&seq_th);
                                    let stop_d = Arc::clone(&stop_th);
                                    let st_d = Arc::clone(&state_th);
                                    let deliver_clk =
                                        halt_clk.wrapping_add((freq * 0.040) as u32);
                                    thread::spawn(move || {
                                        let wait_deadline = Instant::now() + Duration::from_secs(1);
                                        while !stop_d.load(Ordering::Acquire)
                                            && Instant::now() < wait_deadline
                                        {
                                            let elapsed = start_instant.elapsed().as_secs_f64();
                                            let clk64 = st_d.base_clock_ticks.load(Ordering::Acquire)
                                                + ((elapsed * freq) as u64);
                                            let now32 = (clk64 & 0xffff_ffff) as u32;
                                            let rem_ticks = deliver_clk.wrapping_sub(now32) as i32;
                                            if rem_ticks <= 0 {
                                                break;
                                            }
                                            let rem_s = ((rem_ticks as f64) / freq).min(0.010);
                                            thread::sleep(Duration::from_secs_f64(rem_s));
                                        }
                                        let s_now =
                                            (seq_d.load(Ordering::Acquire) as u8) & MESSAGE_SEQ_MASK;
                                        let resp_frame = encode_msgblock(s_now, &tr_payload).unwrap();
                                        let _ = tx_d.lock().unwrap().write_all(&resp_frame);
                                    });
                                }
                            }
                            "queue_digital_out" => {
                                let oid =
                                    params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                let req_clk =
                                    params.get("clock").and_then(ParamValue::as_u32).unwrap_or(0);
                                let on_t = params
                                    .get("on_ticks")
                                    .and_then(ParamValue::as_u32)
                                    .unwrap_or(0);
                                let arrival_now32 = (current_clock64() & 0xffff_ffff) as u32;
                                state_th.digital_pwm_by_oid.lock().unwrap().push((oid, on_t));
                                state_th
                                    .digital_out_clocks_by_oid
                                    .lock()
                                    .unwrap()
                                    .push((oid, req_clk, on_t, arrival_now32));
                            }
                            "trsync_start" => {
                                let oid =
                                    params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                let report_ticks = params
                                    .get("report_ticks")
                                    .and_then(ParamValue::as_u32)
                                    .unwrap_or(0);
                                trsync_latched.remove(&oid);
                                trsync_armed.insert(oid, report_ticks != 0);
                            }
                            "trsync_trigger" => {
                                // `src/trsync.c:command_trsync_trigger`: latch if still armed, and
                                // ALWAYS emit `trsync_state` (`can_trigger = 0`).
                                let oid =
                                    params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                let req_reason = params
                                    .get("reason")
                                    .and_then(ParamValue::as_u32)
                                    .unwrap_or(TRSYNC_REASON_HOST_REQUEST);
                                let now32 = (current_clock64() & 0xffff_ffff) as u32;
                                let (latched_reason, latched_clk, _) = *trsync_latched
                                    .entry(oid)
                                    .or_insert((req_reason, now32, now32));
                                trsync_armed.insert(oid, false);
                                let tr_fmt = mp_th.get_message_by_name("trsync_state").unwrap();
                                reply_payload = Some(
                                    tr_fmt
                                        .encode(&[
                                            ParamValue::Int(oid as i64),
                                            ParamValue::Int(0),
                                            ParamValue::Int(latched_reason as i64),
                                            ParamValue::Int(latched_clk as i64),
                                        ])
                                        .unwrap(),
                                );
                            }
                            "endstop_home" => {
                                let clk =
                                    params.get("clock").and_then(ParamValue::as_u32).unwrap_or(0);
                                if clk == 0 {
                                    endstop_trsync_oid = None;
                                } else {
                                    let tr_oid = params
                                        .get("trsync_oid")
                                        .and_then(ParamValue::as_u32)
                                        .unwrap_or(0);
                                    let rt = params
                                        .get("rest_ticks")
                                        .and_then(ParamValue::as_u32)
                                        .unwrap_or(1);
                                    endstop_trsync_oid = Some(tr_oid);
                                    endstop_rest_ticks = rt.max(1);
                                    endstop_latched_next_clk32 = None;
                                }
                            }
                            "endstop_query_state" => {
                                let oid =
                                    params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                let next_clk = endstop_latched_next_clk32
                                    .unwrap_or_else(|| (current_clock64() & 0xffff_ffff) as u32);
                                let es_fmt = mp_th.get_message_by_name("endstop_state").unwrap();
                                reply_payload = Some(
                                    es_fmt
                                        .encode(&[
                                            ParamValue::Int(oid as i64),
                                            ParamValue::Int(0),
                                            ParamValue::Int(next_clk as i64),
                                            ParamValue::Int(0),
                                        ])
                                        .unwrap(),
                                );
                            }
                            "stepper_get_position" => {
                                let oid =
                                    params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                let pos_val = *state_th
                                    .stepper_pos_by_oid
                                    .lock()
                                    .unwrap()
                                    .get(&oid)
                                    .unwrap_or(&0);
                                let sp_fmt = mp_th.get_message_by_name("stepper_position").unwrap();
                                reply_payload = Some(
                                    sp_fmt
                                        .encode(&[
                                            ParamValue::Int(oid as i64),
                                            ParamValue::Int(pos_val as i64),
                                        ])
                                        .unwrap(),
                                );
                            }
                            "buttons_query" => {
                                // `src/buttons.c:command_buttons_query`:
                                // `b->pressed = b->last_pressed = args[4]; b->ack_count = b->report_count = 0;`
                                let oid =
                                    params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                let rt = params
                                    .get("retransmit_count")
                                    .and_then(ParamValue::as_u32)
                                    .unwrap_or(0) as u8;
                                let inv = params
                                    .get("invert")
                                    .and_then(ParamValue::as_u32)
                                    .unwrap_or(0) as u8;
                                let mut bm = state_th.buttons_fw.lock().unwrap();
                                bm.insert(
                                    oid,
                                    FakeButtonsOid {
                                        last_pressed: inv,
                                        ack_count: 0,
                                        retransmit_count: rt,
                                        reports: Vec::new(),
                                    },
                                );
                            }
                            "buttons_ack" => {
                                // `src/buttons.c:123-135`: `b->ack_count += count;` (DELTA!)
                                let oid =
                                    params.get("oid").and_then(ParamValue::as_u32).unwrap_or(0);
                                let count =
                                    params.get("count").and_then(ParamValue::as_u32).unwrap_or(0)
                                        as u8;
                                let mut bm = state_th.buttons_fw.lock().unwrap();
                                if let Some(b) = bm.get_mut(&oid) {
                                    b.ack_count = b.ack_count.wrapping_add(count);
                                    let drain_n = (count as usize).min(b.reports.len());
                                    b.reports.drain(..drain_n);
                                }
                            }
                            _ => {}
                        }

                        if let Some(rp) = reply_payload {
                            let s_now = (seq_th.load(Ordering::Acquire) as u8) & MESSAGE_SEQ_MASK;
                            let resp_frame = encode_msgblock(s_now, &rp).unwrap();
                            let _ = tx_th.lock().unwrap().write_all(&resp_frame);
                        }
                    }
                }
            }
        });

        Self {
            host_fd: host_stream.into_raw_fd(),
            state,
            stop,
            tx_lock,
            tx_seq,
            parser,
            start_instant,
            freq,
            handle: Some(handle),
        }
    }

    fn current_clock32(&self) -> u32 {
        let elapsed = self.start_instant.elapsed().as_secs_f64();
        let clk64 =
            self.state.base_clock_ticks.load(Ordering::Acquire) + ((elapsed * self.freq) as u64);
        (clk64 & 0xffff_ffff) as u32
    }

    /// Latch firmware shutdown (`src/sched.c:run_shutdown`) and immediately emit
    /// `shutdown clock=%u static_string_id=%hu` on the wire!
    fn trigger_firmware_shutdown(&self, reason: &str) {
        *self.state.shutdown_reason.lock().unwrap() = reason.to_string();
        self.state.is_shutdown.store(true, Ordering::Release);
        let clk = self.current_clock32();
        let sid = self
            .parser
            .lookup_enum_value("static_string_id", reason)
            .unwrap_or(28);
        let fmt = self.parser.get_message_by_name("shutdown").unwrap();
        let payload = fmt
            .encode(&[ParamValue::Int(clk as i64), ParamValue::Int(sid)])
            .unwrap();
        let seq = (self.tx_seq.load(Ordering::Acquire) as u8) & MESSAGE_SEQ_MASK;
        let frame = encode_msgblock(seq, &payload).unwrap();
        let _ = self.tx_lock.lock().unwrap().write_all(&frame);
    }

    /// Inject an asynchronous `analog_in_state` (`msgid = -29`) frame from the fake MCU.
    fn send_analog_in_state(&self, oid: u32, raw_summed_adc: u32) {
        let clk = self.current_clock32();
        let fmt = self.parser.get_message_by_name("analog_in_state").unwrap();
        let payload = fmt
            .encode(&[
                ParamValue::Int(oid as i64),
                ParamValue::Int(clk as i64),
                ParamValue::Int(raw_summed_adc as i64),
            ])
            .unwrap();
        let seq = (self.tx_seq.load(Ordering::Acquire) as u8) & MESSAGE_SEQ_MASK;
        let frame = encode_msgblock(seq, &payload).unwrap();
        let _ = self.tx_lock.lock().unwrap().write_all(&frame);
    }

    /// Inject a raw concatenated multi-message payload packed into a single `< 64B` wire msgblock!
    fn send_raw_packed_payload(&self, concatenated_payload: &[u8]) {
        let seq = (self.tx_seq.load(Ordering::Acquire) as u8) & MESSAGE_SEQ_MASK;
        let frame = encode_msgblock(seq, concatenated_payload).unwrap();
        let _ = self.tx_lock.lock().unwrap().write_all(&frame);
    }

    /// Emulate `src/buttons.c:buttons_event` + `buttons_task`: sample raw physical GPIO bitmask
    /// `raw_gpio_mask` on `oid`; if `raw_gpio_mask != b.last_pressed`, append to `b.reports` and
    /// emit `buttons_state oid=%c ack_count=%c state=%*s` when `emit_now` is true.
    fn sample_buttons_gpio(&self, oid: u32, raw_gpio_mask: u8, emit_now: bool) {
        let maybe_pkt = {
            let mut bm = self.state.buttons_fw.lock().unwrap();
            let b = bm.entry(oid).or_default();
            if raw_gpio_mask != b.last_pressed {
                b.last_pressed = raw_gpio_mask;
                b.reports.push(raw_gpio_mask);
            }
            if emit_now && !b.reports.is_empty() {
                Some((b.ack_count, b.reports.clone()))
            } else {
                None
            }
        };
        if let Some((ack_c, rep)) = maybe_pkt {
            let fmt = self.parser.get_message_by_name("buttons_state").unwrap();
            let payload = fmt
                .encode(&[
                    ParamValue::Int(oid as i64),
                    ParamValue::Int(ack_c as i64),
                    ParamValue::Bytes(rep),
                ])
                .unwrap();
            let seq = (self.tx_seq.load(Ordering::Acquire) as u8) & MESSAGE_SEQ_MASK;
            let frame = encode_msgblock(seq, &payload).unwrap();
            let _ = self.tx_lock.lock().unwrap().write_all(&frame);
        }
    }
}

impl Drop for RunningFakeMcu {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

fn make_stepper_cfg(
    name: &str,
    step_spec: &str,
    dir_spec: &str,
    rot_dist: f64,
    pos_min: f64,
    pos_max: f64,
    pos_endstop: f64,
) -> StepperConfig {
    StepperConfig {
        name: name.to_string(),
        step_pin: PinParams::parse(step_spec, true, false).unwrap(),
        dir_pin: PinParams::parse(dir_spec, true, false).unwrap(),
        rotation_distance: rot_dist,
        microsteps: 16,
        full_steps_per_rotation: 200,
        gear_ratio: None,
        step_pulse_duration: Some(0.000_002),
        position_min: pos_min,
        position_max: pos_max,
        position_endstop: pos_endstop,
        homing_speed: 50.0,
        second_homing_speed: 10.0,
        homing_retract_dist: 5.0,
        homing_retract_speed: 25.0,
        homing_positive_dir: pos_endstop > 0.0,
        req_step_both_edge: false,
    }
}

#[test]
fn test_full_dual_fake_mcu_socketpair_handshake_scurve_corexy_bedmesh_shaper_queue_step() {
    let fake_main = RunningFakeMcu::spawn("gd32f303xe", 120_000_000.0);
    let fake_nozzle = RunningFakeMcu::spawn("gd32f303xb", 120_000_000.0);

    let mut registry = McuRegistry::new();
    let main_cs = McuClockSync::Primary(Arc::clone(registry.primary_clocksync()));
    let noz_cs = McuClockSync::new_secondary(Arc::clone(registry.primary_clocksync()));

    let mcu_main = Mcu::with_fast_timeouts(
        "mcu",
        McuTransport::RawFd {
            fd: fake_main.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        main_cs,
        Duration::from_millis(2),
        Duration::from_secs(2),
    )
    .unwrap();
    let mcu_nozzle = Mcu::with_fast_timeouts(
        "nozzle_mcu",
        McuTransport::RawFd {
            fd: fake_nozzle.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        noz_cs,
        Duration::from_millis(2),
        Duration::from_secs(2),
    )
    .unwrap();

    registry.insert_mcu(Arc::clone(&mcu_main));
    registry.insert_mcu(Arc::clone(&mcu_nozzle));

    // Phase 1: Chunked `identify` + zlib dictionary compile + `ClockSync` & `SecondarySync` bootstrap
    registry.connect_all_identify().unwrap();
    assert!((mcu_main.mcu_freq() - 120_000_000.0).abs() < 1.0);
    assert!((mcu_nozzle.mcu_freq() - 120_000_000.0).abs() < 1.0);
    assert!(mcu_main.clocksync.is_active());
    assert!(mcu_nozzle.clocksync.is_active());

    // Build full K2 Plus CoreXY + dual-Z + `nozzle_mcu` Extruder + Heaters + ADCs
    let mut toolhead = Toolhead::new(Arc::clone(&mcu_main), ToolheadConfig::default()).unwrap();
    let shared_en = PinParams::parse("!PA9", true, false).unwrap();

    let sx = make_stepper_cfg("stepper_x", "PB8", "!PB7", 40.0, -10.0, 352.5, 352.5);
    let sy = make_stepper_cfg("stepper_y", "PB10", "PB9", 40.0, -6.2, 400.0, -6.2);
    let sz = make_stepper_cfg("stepper_z", "PB6", "PB5", 8.0, -10.0, 360.0, 0.0);
    let sz1 = make_stepper_cfg("stepper_z1", "PB15", "PA1", 8.0, -10.0, 360.0, 0.0);
    let se = make_stepper_cfg(
        "extruder",
        "nozzle_mcu:PB5",
        "!nozzle_mcu:PB4",
        6.9,
        -1000.0,
        1000.0,
        0.0,
    );
    let noz_en = PinParams::parse("!nozzle_mcu:PB2", true, false).unwrap();

    toolhead
        .add_kinematic_stepper(
            &sx,
            Arc::clone(&mcu_main),
            Some((Arc::clone(&mcu_main), shared_en.clone())),
            StepperKinSpec::CoreXY(b'+'),
        )
        .unwrap();
    toolhead
        .add_kinematic_stepper(
            &sy,
            Arc::clone(&mcu_main),
            Some((Arc::clone(&mcu_main), shared_en.clone())),
            StepperKinSpec::CoreXY(b'-'),
        )
        .unwrap();
    toolhead
        .add_kinematic_stepper(
            &sz,
            Arc::clone(&mcu_main),
            Some((Arc::clone(&mcu_main), shared_en.clone())),
            StepperKinSpec::Cartesian(b'z'),
        )
        .unwrap();
    toolhead
        .add_kinematic_stepper(
            &sz1,
            Arc::clone(&mcu_main),
            Some((Arc::clone(&mcu_main), shared_en)),
            StepperKinSpec::Cartesian(b'z'),
        )
        .unwrap();
    toolhead
        .setup_extruder(
            &se,
            ExtruderKinConfig::default(),
            Arc::clone(&mcu_nozzle),
            Some((Arc::clone(&mcu_nozzle), noz_en)),
        )
        .unwrap();

    // Configure nozzle heater PWM + thermistor ADC on `nozzle_mcu`
    let noz_pwm_pin = PinParams::parse("nozzle_mcu:PB8", true, false).unwrap();
    let noz_pwm = McuPwm::new(
        Arc::clone(&mcu_nozzle),
        &noz_pwm_pin,
        0.100,
        5.0,
        false,
        0.0,
        0.0,
    );
    let noz_therm =
        SteinhartHartThermistor::builtin("k2_nozzle_thermistor", 4700.0, 0.0).unwrap();
    let adc_at_25c = noz_therm.calc_adc(25.0);
    let noz_pid = ControlPid::new(
        1.0,
        1.0,
        14.296,
        1.271,
        40.206,
        280.0,
        Some((16.443, 1.370, 49.329)),
    );
    let noz_heater = Heater::new(
        "extruder",
        "T0",
        -30.0,
        390.0,
        170.0,
        1.0,
        1.0,
        0.100,
        Some(Arc::clone(&noz_pwm)),
        Box::new(noz_therm),
        HeaterControl::Pid(noz_pid),
        Some(VerifyHeater::new("extruder", 120.0, 60.0, 5.0, 1.0)),
    );
    let (min_adc, max_adc) = noz_heater.adc_range();
    let noz_adc = McuAdc::new(Arc::clone(&mcu_nozzle), "PA0", min_adc, max_adc);
    noz_heater.attach_adc(&noz_adc);

    // Phase 2: Finalize configuration on BOTH MCUs and verify exact CRC32 match!
    registry.finalize_all(false).unwrap();
    assert!(fake_main.state.is_config.load(Ordering::Acquire));
    assert!(fake_nozzle.state.is_config.load(Ordering::Acquire));
    assert_eq!(
        fake_main.state.finalized_crc.load(Ordering::Acquire),
        fake_main.state.computed_crc.load(Ordering::Acquire),
        "primary MCU config_crc must match exact zlib.crc32 of config_cmds"
    );
    assert_eq!(
        fake_nozzle.state.finalized_crc.load(Ordering::Acquire),
        fake_nozzle.state.computed_crc.load(Ordering::Acquire),
        "nozzle_mcu config_crc must match exact zlib.crc32 of config_cmds"
    );

    // Bind `StepperSync` queues, configure InputShaper + BedMesh + ExcludeObject, and set homed position
    toolhead.bind_mcu_queues().unwrap();
    toolhead
        .set_position([100.0, 100.0, 0.20, 0.0], "xyz")
        .unwrap();
    toolhead
        .set_input_shaper(InputShaperConfig {
            x: AxisShaperParams {
                shaper_type: ShaperType::Mzv,
                freq: 50.8,
                damping_ratio: 0.1,
            },
            y: AxisShaperParams {
                shaper_type: ShaperType::Mzv,
                freq: 23.6,
                damping_ratio: 0.1,
            },
        })
        .unwrap();
    toolhead
        .load_bed_mesh_profile(BedMeshProfile {
            name: "default".into(),
            // Sloped 3x3 bed mesh (0.00 -> +0.24 mm across X/Y) so flat XY moves generate real Z compensation steps!
            probed_matrix: vec![
                0.00, 0.06, 0.12, //
                0.06, 0.12, 0.18, //
                0.12, 0.18, 0.24,
            ],
            x_count: 3,
            y_count: 3,
            mesh_x_min: 10.0,
            mesh_x_max: 340.0,
            mesh_y_min: 10.0,
            mesh_y_max: 340.0,
            x_pps: 2,
            y_pps: 2,
            algo: MeshAlgorithm::Lagrange,
            tension: 0.2,
        })
        .unwrap();

    toolhead.exclude_object.define_object(ExcludeObjectDefinition {
        name: "bad_part".into(),
        center: Some([120.0, 120.0]),
        polygon: Vec::new(),
    });
    toolhead.exclude_object.define_object(ExcludeObjectDefinition {
        name: "good_part".into(),
        center: Some([200.0, 200.0]),
        polygon: Vec::new(),
    });
    toolhead.exclude_object.exclude("bad_part");
    toolhead.sync_engine_config();

    // Test negative-msgid (-29) ADC packet from `nozzle_mcu` driving PID heater PWM output!
    noz_heater.set_temp(220.0).unwrap();
    let raw_adc_25c = (adc_at_25c * 4095.0 * 8.0) as u32;
    fake_nozzle.send_analog_in_state(noz_adc.oid, raw_adc_25c);

    // Stream G-code block with excluded object + active CoreXY linear & G2 CW arc moves!
    let gcode = b"\
G90
M83
G1 F12000
EXCLUDE_OBJECT_START NAME=bad_part
G1 X130.0 Y130.0 E1.200
G1 X140.0 Y120.0 E1.200
EXCLUDE_OBJECT_END NAME=bad_part
EXCLUDE_OBJECT_START NAME=good_part
G1 X150.0 Y120.0 E1.500
G1 X180.0 Y160.0 E2.000
G2 X200.0 Y160.0 I10.0 J0.0 E1.100
EXCLUDE_OBJECT_END NAME=good_part
";
    let blk_res = toolhead.process_gcode_block(gcode, true).unwrap();
    assert_eq!(blk_res.excluded_moves, 2, "2 moves inside bad_part must be excluded");
    assert!(blk_res.arc_segments > 5, "G2 arc must expand into chords");
    assert!(blk_res.mesh_splits > 0, "bed_mesh must Z-split moves across sloped mesh");

    toolhead.flush_step_generation().unwrap();

    let sum_for_oid = |entries: &[(u32, u32)], oid: u32| -> u32 {
        entries
            .iter()
            .filter(|&&(o, _)| o == oid)
            .map(|&(_, c)| c)
            .sum()
    };
    let x_oid = toolhead.steppers[0].oid;
    let y_oid = toolhead.steppers[1].oid;
    let z0_oid = toolhead.steppers[2].oid;
    let z1_oid = toolhead.steppers[3].oid;
    let e_oid = toolhead.extruder_stepper.as_ref().unwrap().oid;

    // Wait up to 1.5s for `serialqueue` background threads to deliver all compressed `queue_step`
    // blocks to both `fake_main` and `fake_nozzle`!
    let deadline = Instant::now() + Duration::from_millis(1500);
    loop {
        let main_s = fake_main.state.queue_step_count_by_oid.lock().unwrap().clone();
        let noz_s = fake_nozzle
            .state
            .queue_step_count_by_oid
            .lock()
            .unwrap()
            .clone();
        let noz_pwm_cnt = fake_nozzle.state.digital_pwm_by_oid.lock().unwrap().len();
        if sum_for_oid(&main_s, x_oid) > 1000
            && sum_for_oid(&main_s, y_oid) > 500
            && sum_for_oid(&main_s, z0_oid) > 0
            && sum_for_oid(&main_s, z0_oid) == sum_for_oid(&main_s, z1_oid)
            && sum_for_oid(&noz_s, e_oid) > 500
            && noz_pwm_cnt >= 1
        {
            break;
        }
        if Instant::now() >= deadline {
            break;
        }
        thread::sleep(Duration::from_millis(5));
    }

    // Verify compressed `queue_step` totals on `mcu` (CoreXY X, CoreXY Y, BedMesh Z0, BedMesh Z1)
    let main_steps = fake_main.state.queue_step_count_by_oid.lock().unwrap().clone();
    let noz_steps = fake_nozzle
        .state
        .queue_step_count_by_oid
        .lock()
        .unwrap()
        .clone();

    let x_total = sum_for_oid(&main_steps, x_oid);
    let y_total = sum_for_oid(&main_steps, y_oid);
    let z0_total = sum_for_oid(&main_steps, z0_oid);
    let z1_total = sum_for_oid(&main_steps, z1_oid);
    let e_total = sum_for_oid(&noz_steps, e_oid);

    assert!(x_total > 1000, "expected CoreXY+ steps on mcu, got {x_total}");
    assert!(y_total > 500, "expected CoreXY- steps on mcu, got {y_total}");
    assert!(
        z0_total > 0 && z0_total == z1_total,
        "expected equal BedMesh Z compensation steps on z0 ({z0_total}) & z1 ({z1_total})"
    );
    assert!(
        e_total > 500,
        "expected Extruder PA steps on nozzle_mcu, got {e_total}"
    );

    // Also verify shared `!PA9` enable pin on `mcu` was enabled ONCE (not 4 duplicate OIDs!)
    let main_cmds = fake_main.state.received_cmds.lock().unwrap().clone();
    let pa9_configs = main_cmds
        .iter()
        .filter(|c| c.starts_with("config_digital_out ") && c.contains("pin=PA9 "))
        .count();
    assert_eq!(pa9_configs, 1, "shared !PA9 enable_pin must allocate a single OID");

    // Verify nozzle heater closed-loop PID responded to the 25 C ADC reading with full power PWM!
    let (cur_t, tgt_t) = noz_heater.get_temp();
    assert!((cur_t - 25.0).abs() < 1.0 && tgt_t == 220.0);
    assert!(noz_heater.last_pwm() > 0.9);
    assert!(
        !fake_nozzle.state.digital_pwm_by_oid.lock().unwrap().is_empty(),
        "expected queue_digital_out heater PWM on nozzle_mcu"
    );

    // Test Z_TILT independent dual-Z stepper adjustment + Z_TILT_APPLY_SAVED
    let zt_file = std::env::temp_dir().join(format!(
        "k2klippy_e2e_ztilt_{}.json",
        std::process::id()
    ));
    let mut ztilt = ZTilt::new(
        vec![[-15.0, 175.0], [375.0, 175.0]],
        vec![[5.0, 175.0], [345.0, 175.0]],
        50.0,
        5.0,
        5,
        0.05,
        &zt_file,
    )
    .unwrap();
    let z_adj = ztilt
        .solve_adjustments(&[[5.0, 175.0, 0.0], [345.0, 175.0, 0.17]])
        .unwrap();
    ztilt
        .adjust_steppers(&mut toolhead, &z_adj, 15.0, true)
        .unwrap();
    assert!(ztilt.applied);
    let reapplied = ztilt.apply_saved(&mut toolhead, 2.0, 15.0).unwrap();
    assert_eq!(reapplied.len(), 2);
    let _ = fs::remove_file(&zt_file);
}

#[test]
fn test_multi_mcu_homing_endstop_trigger_and_force_stop_homing() {
    let fake_main = RunningFakeMcu::spawn("gd32f303xe", 120_000_000.0);
    let cs = McuClockSync::new_primary();
    let mcu_main = Mcu::with_fast_timeouts(
        "mcu",
        McuTransport::RawFd {
            fd: fake_main.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        cs,
        Duration::from_millis(1),
        Duration::from_secs(2),
    )
    .unwrap();
    mcu_main.connect_identify_and_clocksync().unwrap();

    let mut toolhead = Toolhead::new(Arc::clone(&mcu_main), ToolheadConfig::default()).unwrap();
    let sx = make_stepper_cfg("stepper_x", "PB8", "!PB7", 40.0, -10.0, 352.5, 352.5);
    let sy = make_stepper_cfg("stepper_y", "PB10", "PB9", 40.0, -6.2, 400.0, -6.2);
    toolhead
        .add_kinematic_stepper(&sx, Arc::clone(&mcu_main), None, StepperKinSpec::CoreXY(b'+'))
        .unwrap();
    toolhead
        .add_kinematic_stepper(&sy, Arc::clone(&mcu_main), None, StepperKinSpec::CoreXY(b'-'))
        .unwrap();

    let x_endstop_pin = PinParams::parse("PB11", true, true).unwrap();
    let x_endstop = HomingEndstop::new("stepper_x", Arc::clone(&mcu_main), &x_endstop_pin, &[]).unwrap();

    mcu_main.finalize_configuration(false).unwrap();
    toolhead.bind_mcu_queues().unwrap();
    toolhead.set_position([0.0, 0.0, 0.0, 0.0], "xyz").unwrap();

    // 1. Query endstop state (`QUERY_ENDSTOPS`)
    assert!(!x_endstop.query_state().unwrap());

    // 2. Endstop hit mid-move (`auto_trigger_endstop_after_steps = 100`, `step_dist = 40.0 / 3200 = 0.0125 mm` -> X = 1.25 mm!)
    fake_main
        .state
        .auto_trigger_endstop_after_steps
        .store(100, Ordering::Release);

    let hit_res = x_endstop
        .home_move(
            &mut toolhead,
            [50.0, 0.0, 0.0, 0.0],
            100.0,
            0.000_015,
            4,
            0.001,
        )
        .unwrap();
    assert!(hit_res.triggered);
    assert!(!hit_res.forced_stop);
    assert_eq!(hit_res.trigger_reason, TRSYNC_REASON_ENDSTOP_HIT);
    assert!(
        (hit_res.trigger_pos[0] - 1.25).abs() < 0.02,
        "expected X trigger_pos ~= 1.25 mm (not overshoot 50.0!), got {:?}",
        hit_res.trigger_pos
    );
    assert!(
        (hit_res.halt_pos[0] - 1.25).abs() < 0.02,
        "expected X halt_pos ~= 1.25 mm, got {:?}",
        hit_res.halt_pos
    );
    assert!(hit_res.halt_pos[1].abs() < 1.0e-6);
    assert_eq!(toolhead.position(), hit_res.halt_pos);

    // 3. Non-destructive `force_stop_homing` (`0009-webhooks-force-stop-homing.patch`)
    // Disable auto-trigger and command a slow 4-second homing move; abort after 30ms via `HomingAbortController`!
    fake_main
        .state
        .auto_trigger_endstop_after_steps
        .store(0, Ordering::Release);
    assert!(!toolhead.force_stop_homing());

    let aborter = toolhead.homing_abort_controller();
    let abort_thread = thread::spawn(move || {
        let deadline = Instant::now() + Duration::from_secs(1);
        while !aborter.is_homing_active() && Instant::now() < deadline {
            thread::sleep(Duration::from_millis(2));
        }
        thread::sleep(Duration::from_millis(20));
        aborter.force_stop_homing()
    });

    let aborted_res = x_endstop
        .home_move(
            &mut toolhead,
            [250.0, 0.0, 0.0, 0.0],
            40.0, // 200 mm @ 40 mm/s = 5.0 seconds if not aborted!
            0.000_015,
            4,
            0.001,
        )
        .unwrap();
    assert!(abort_thread.join().unwrap(), "aborter must have stopped active drip");
    assert!(aborted_res.forced_stop);
    assert!(!aborted_res.triggered);
    assert_eq!(aborted_res.trigger_reason, TRSYNC_REASON_HOST_REQUEST);
    assert!(!mcu_main.is_shutdown());
}

#[test]
fn test_simulated_dev_null_pid_calibrate_autotune_gd32_fan_tach_and_watchdog() {
    // 1. `/dev/null` simulated MCU mode end-to-end
    let mut reg = McuRegistry::new();
    let sim_mcu = reg
        .register_mcu(
            "mcu",
            McuTransport::Uart {
                path: "/dev/null".into(),
                baud: 230400,
            },
            RestartMethod::Command,
        )
        .unwrap();
    assert!(sim_mcu.is_fileoutput());
    reg.connect_all_identify().unwrap();

    let mut th = Toolhead::new(Arc::clone(&sim_mcu), ToolheadConfig::default()).unwrap();
    let sx = make_stepper_cfg("stepper_x", "PB8", "!PB7", 40.0, -10.0, 352.5, 352.5);
    let sy = make_stepper_cfg("stepper_y", "PB10", "PB9", 40.0, -6.2, 400.0, -6.2);
    th.add_kinematic_stepper(&sx, Arc::clone(&sim_mcu), None, StepperKinSpec::CoreXY(b'+'))
        .unwrap();
    th.add_kinematic_stepper(&sy, Arc::clone(&sim_mcu), None, StepperKinSpec::CoreXY(b'-'))
        .unwrap();

    let fan_pin = PinParams::parse("!PB15", true, false).unwrap();
    let fan_pwm = McuPwm::new(Arc::clone(&sim_mcu), &fan_pin, 0.010, 0.0, false, 0.0, 0.0);
    let tach_pin = PinParams::parse("PC13", false, true).unwrap();
    let tach = McuPulseCounter::new(Arc::clone(&sim_mcu), &tach_pin, 1.0, 0.001, 2);
    let fan = CoolingFan::new("part_fan", vec![fan_pwm], Vec::new(), Some(Arc::clone(&tach)), 1.0, 0.1, 0.0);

    reg.finalize_all(false).unwrap();
    th.bind_mcu_queues().unwrap();
    th.set_position([10.0, 10.0, 1.0, 0.0], "xyz").unwrap();
    th.move_to([50.0, 50.0, 1.0, 0.0], 200.0).unwrap();
    th.flush_step_generation().unwrap();

    // 2. Simulate 250 Hz tachometer pulses (500 edges/s, both rising+falling) on 2-PPR K2 fan -> 500 * 30 / 2 == 7500 RPM!
    let mp = sim_mcu.serial.msgparser.read().unwrap().clone();
    let ctr_fmt = mp.get_message_by_name("counter_state").unwrap();
    let poll_ticks = (0.001 * 120_000_000.0) as u32;
    for (sample_idx, (clk_s, count)) in [(1.0f64, 100u32), (2.0f64, 600u32)].into_iter().enumerate() {
        let clk_ticks = (clk_s * 120_000_000.0) as u32;
        let next_ticks = clk_ticks.wrapping_add(poll_ticks);
        let payload = ctr_fmt
            .encode(&[
                ParamValue::Int(tach.oid as i64),
                ParamValue::Int(next_ticks as i64),
                ParamValue::Int(count as i64),
                ParamValue::Int(clk_ticks as i64),
            ])
            .unwrap();
        let frame = encode_msgblock((sample_idx + 1) as u8, &payload).unwrap();
        let parsed = mp.parse(&frame).unwrap();
        tach.handle_counter_state(k2klippy::mcu::WireResponse {
            msg: parsed,
            sent_time: clk_s,
            receive_time: clk_s,
        });
    }
    assert!(
        (fan.rpm().unwrap() - 7500.0).abs() < 1.0,
        "expected 7500 RPM, got {:?}",
        fan.rpm()
    );

    // 3. `PID_CALIBRATE` (`ControlAutoTune`) full 14-peak thermal plant simulation @ 300 C (high_temp!)
    let mut autotune = ControlAutoTune::new(1.0, 300.0);
    let mut plant_temp = 260.0;
    let mut heater_power = 0.0;
    let mut t = 0.0;
    while autotune.is_busy() && t < 600.0 {
        // Simple 1st-order thermal plant with lag so temperature overshoots/undershoots relay band
        let dtemp = (heater_power * 18.0 - (plant_temp - 25.0) * 0.035) * 0.25;
        plant_temp += dtemp;
        let (pwm_out, _eff_tgt) = autotune.temperature_update(t, plant_temp, 0.3);
        // Apply 1-sample thermal inertia lag
        heater_power = 0.7 * heater_power + 0.3 * pwm_out;
        t += 0.25;
    }
    assert!(!autotune.is_busy(), "PID_CALIBRATE must converge within 600s");
    let (kp, ki, kd) = autotune.calc_final_pid().unwrap();
    assert!(kp > 1.0 && ki > 0.01 && kd > 1.0, "got Kp={kp} Ki={ki} Kd={kd}");
    assert!(ControlAutoTune::should_save_as_high_temp(
        "extruder",
        300.0,
        Some(280.0),
        false
    ));
    let _ = PID_PARAM_BASE;

    // 4. Watermark bang-bang + HeaterFan 50 C auto-activation + M105 formatting
    let bed_conv = SteinhartHartThermistor::builtin("EPCOS 100K B57560G104F", 4700.0, 0.0).unwrap();
    let bed_heater = Heater::new(
        "heater_bed",
        "B",
        -30.0,
        135.0,
        0.0,
        1.0,
        1.0,
        0.100,
        None,
        Box::new(bed_conv),
        HeaterControl::Watermark(ControlBangBang::new(1.0, 2.0)),
        Some(VerifyHeater::for_bed_default()),
    );
    bed_heater.set_temp(60.0).unwrap();
    bed_heater.handle_temperature_sample(1.0, 55.0).unwrap();
    assert_eq!(bed_heater.last_pwm(), 1.0);
    bed_heater.handle_temperature_sample(3.0, 62.5).unwrap();
    assert_eq!(bed_heater.last_pwm(), 0.0);

    let hfan = HeaterFan::new(Arc::clone(&fan), vec![Arc::clone(&bed_heater)], 50.0, 1.0);
    assert_eq!(hfan.update(3.5).unwrap(), 1.0);
    bed_heater.set_temp(0.0).unwrap();
    bed_heater.handle_temperature_sample(5.0, 40.0).unwrap();
    assert_eq!(hfan.update(5.5).unwrap(), 0.0);

    let mut hmgr = HeaterManager::new();
    hmgr.register_heater(Arc::clone(&bed_heater));
    assert!(hmgr.format_m105().starts_with("B:"));

    // 5. GD32F303 internal temperature sensor out-of-range fault check
    let gd = McuInternalTempConverter::for_mcu_type("gd32f303xb").unwrap();
    assert!((gd.calc_temp(gd.calc_adc(38.5)) - 38.5).abs() < 1.0e-6);
    let err = bed_heater.handle_temperature_sample(6.0, 180.0);
    assert!(matches!(err, Err(McuError::ThermalFault { .. })));
}

// ============================================================================
// Wave 1 Audit Regression Tests (#120 / #121)
// ============================================================================

#[test]
fn test_regression_1_packed_multi_message_wire_msgblock_dispatch() {
    let fake = RunningFakeMcu::spawn("gd32f303xe", 120_000_000.0);
    let cs = McuClockSync::new_primary();
    let mcu = Mcu::with_fast_timeouts(
        "mcu",
        McuTransport::RawFd {
            fd: fake.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        cs,
        Duration::from_millis(1),
        Duration::from_secs(2),
    )
    .unwrap();
    mcu.connect_identify_and_clocksync().unwrap();

    let adc_a = McuAdc::new(Arc::clone(&mcu), "PC5", 0.0, 1.0);
    let adc_b = McuAdc::new(Arc::clone(&mcu), "PC4", 0.0, 1.0);
    let hits_a = Arc::new(AtomicU32::new(0));
    let hits_b = Arc::new(AtomicU32::new(0));
    let ha = Arc::clone(&hits_a);
    let hb = Arc::clone(&hits_b);
    adc_a.add_callback(move |_, _| {
        ha.fetch_add(1, Ordering::AcqRel);
    });
    adc_b.add_callback(move |_, _| {
        hb.fetch_add(1, Ordering::AcqRel);
    });

    let custom_seen = Arc::new(AtomicU32::new(0));
    let cs_seen = Arc::clone(&custom_seen);
    mcu.serial
        .register_response("stepper_position", Some(77), move |resp| {
            let p = resp.msg.get_i32("pos").unwrap_or(0);
            cs_seen.store(p as u32, Ordering::Release);
        });

    mcu.finalize_configuration(false).unwrap();

    // Pack THREE distinct responses (`clock` + `analog_in_state` oid_a + `analog_in_state` oid_b
    // + `stepper_position` oid=77) into ONE `< 64B` wire msgblock!
    let clk32 = fake.current_clock32() as i64;
    let clk_bytes = fake
        .parser
        .get_message_by_name("clock")
        .unwrap()
        .encode(&[ParamValue::Int(clk32)])
        .unwrap();
    let adc_fmt = fake.parser.get_message_by_name("analog_in_state").unwrap();
    let adc_a_bytes = adc_fmt
        .encode(&[
            ParamValue::Int(adc_a.oid as i64),
            ParamValue::Int(clk32),
            ParamValue::Int(16_000),
        ])
        .unwrap();
    let adc_b_bytes = adc_fmt
        .encode(&[
            ParamValue::Int(adc_b.oid as i64),
            ParamValue::Int(clk32),
            ParamValue::Int(20_000),
        ])
        .unwrap();
    let sp_bytes = fake
        .parser
        .get_message_by_name("stepper_position")
        .unwrap()
        .encode(&[ParamValue::Int(77), ParamValue::Int(12345)])
        .unwrap();

    let mut packed = Vec::new();
    packed.extend_from_slice(&clk_bytes);
    packed.extend_from_slice(&adc_a_bytes);
    packed.extend_from_slice(&adc_b_bytes);
    packed.extend_from_slice(&sp_bytes);
    assert!(packed.len() <= 59, "packed payload must fit in single <64B msgblock");

    // 1. Unit check on `MessageParser::parse_messages`
    let wire_frame = encode_msgblock(1, &packed).unwrap();
    let decoded = fake.parser.parse_messages(&wire_frame).unwrap();
    assert_eq!(decoded.len(), 4);
    assert_eq!(decoded[0].name, "clock");
    assert_eq!(decoded[1].name, "analog_in_state");
    assert_eq!(decoded[2].name, "analog_in_state");
    assert_eq!(decoded[3].name, "stepper_position");

    // 2. End-to-end check through `McuSerial` C `serialqueue_pull` thread!
    fake.send_raw_packed_payload(&packed);
    let deadline = Instant::now() + Duration::from_millis(300);
    while Instant::now() < deadline {
        if hits_a.load(Ordering::Acquire) >= 1
            && hits_b.load(Ordering::Acquire) >= 1
            && custom_seen.load(Ordering::Acquire) == 12345
        {
            break;
        }
        thread::sleep(Duration::from_millis(3));
    }
    assert_eq!(hits_a.load(Ordering::Acquire), 1, "first packed ADC msg must dispatch");
    assert_eq!(hits_b.load(Ordering::Acquire), 1, "second packed ADC msg must NOT be dropped");
    assert_eq!(
        custom_seen.load(Ordering::Acquire),
        12345,
        "fourth packed message in msgblock must NOT be dropped"
    );
}

#[test]
fn test_regression_2_high_uptime_3600s_query_slots_pwm_init_move_reservation_and_warm_restart() {
    // 1 hour of 120 MHz GD32F303 uptime (`432_000_000_000` ticks => `high = 100` > 0!)
    let uptime_1h_ticks: u64 = 3600 * 120_000_000;
    let fake = RunningFakeMcu::spawn_at_uptime("gd32f303xe", 120_000_000.0, uptime_1h_ticks);

    // Helper closure to build identical host peripheral topology on cold boot AND warm RESTART
    let build_host = |fd: i32| {
        let cs = McuClockSync::new_primary();
        let mcu = Mcu::with_fast_timeouts(
            "mcu",
            McuTransport::RawFd {
                fd,
                fd_type: SQT_UART,
                client_id: 0,
                own_fd: false,
            },
            cs,
            Duration::from_millis(1),
            Duration::from_secs(2),
        )
        .unwrap();
        mcu.connect_identify_and_clocksync().unwrap();

        let mut th = Toolhead::new(Arc::clone(&mcu), ToolheadConfig::default()).unwrap();
        let mut sx = make_stepper_cfg("stepper_x", "PB8", "!PB7", 40.0, -10.0, 352.5, 352.5);
        sx.req_step_both_edge = true; // explicit opt-in
        let sy = make_stepper_cfg("stepper_y", "PB10", "PB9", 40.0, -6.2, 400.0, -6.2); // default false
        th.add_kinematic_stepper(&sx, Arc::clone(&mcu), None, StepperKinSpec::CoreXY(b'+'))
            .unwrap();
        th.add_kinematic_stepper(&sy, Arc::clone(&mcu), None, StepperKinSpec::CoreXY(b'-'))
            .unwrap();

        let es_pin = PinParams::parse("PB11", true, true).unwrap();
        let endstop = HomingEndstop::new("stepper_x", Arc::clone(&mcu), &es_pin, &[]).unwrap();

        let en_pin = PinParams::parse("!PA9", true, false).unwrap();
        let dig_out = McuDigitalOut::new(Arc::clone(&mcu), &en_pin, false, false, false, 0.0);

        let pwm0_pin = PinParams::parse("PA0", true, false).unwrap();
        let pwm0 = McuPwm::new(Arc::clone(&mcu), &pwm0_pin, 0.100, 5.0, false, 0.0, 0.0);
        let pwm1_pin = PinParams::parse("PA1", true, false).unwrap();
        let pwm1 = McuPwm::new(Arc::clone(&mcu), &pwm1_pin, 0.010, 0.0, false, 0.25, 0.0);

        let adc = McuAdc::new(Arc::clone(&mcu), "PC5", 0.0, 1.0);
        let tach_pin = PinParams::parse("PC13", false, true).unwrap();
        let tach = McuPulseCounter::new(Arc::clone(&mcu), &tach_pin, 1.0, 0.001, 2);

        (mcu, th, endstop, dig_out, pwm0, pwm1, adc, tach)
    };

    let host_fd_dup1 = unsafe { libc::dup(fake.host_fd) };
    assert!(host_fd_dup1 >= 0);

    {
        let (mcu, mut th, _es, _dig, pwm0, pwm1, _adc, _tach) = build_host(host_fd_dup1);
        // 1 non-static digital_out + 2 PWMs == 3 reserved move-queue slots!
        assert_eq!(mcu.reserved_move_slots(), 3);

        mcu.finalize_configuration(false).unwrap();
        assert!(!mcu.attached_existing_config());
        assert_eq!(mcu.move_count(), 1024);
        assert_eq!(mcu.stepper_move_count(), 1021);
        th.bind_mcu_queues().unwrap();

        // Verify ALL `query_analog_in`, `query_counter`, and `McuPwm` `queue_digital_out` clocks
        // (including `pwm0` with `start_value == 0.0`!) are anchored past `uptime_1h_ticks`!
        let cmds = fake.state.received_cmds.lock().unwrap().clone();
        let extract_clk = |cmd: &str| -> u32 {
            cmd.split_whitespace()
                .find_map(|tok| tok.strip_prefix("clock="))
                .unwrap()
                .parse::<u64>()
                .unwrap() as u32
        };

        let q_adc = cmds
            .iter()
            .find(|c| c.starts_with("query_analog_in "))
            .expect("query_analog_in must be emitted");
        let q_adc_clk64 = mcu.clock32_to_clock64(extract_clk(q_adc));
        assert!(
            q_adc_clk64 > uptime_1h_ticks + 120_000_000,
            "query_analog_in clock64 ({q_adc_clk64}) must be anchored >= 1s past 1h uptime ({uptime_1h_ticks})"
        );

        let q_ctr = cmds
            .iter()
            .find(|c| c.starts_with("query_counter "))
            .expect("query_counter must be emitted");
        let q_ctr_clk64 = mcu.clock32_to_clock64(extract_clk(q_ctr));
        assert!(q_ctr_clk64 > uptime_1h_ticks + 120_000_000);

        // Both `pwm0` (start_value = 0.0!) and `pwm1` (start_value = 0.25) MUST emit `queue_digital_out`!
        for (pwm_oid, expect_zero) in [(pwm0.oid, true), (pwm1.oid, false)] {
            let q_pwm = cmds
                .iter()
                .find(|c| c.starts_with(&format!("queue_digital_out oid={pwm_oid} ")))
                .unwrap_or_else(|| panic!("McuPwm oid={pwm_oid} must emit init queue_digital_out"));
            let pwm_clk64 = mcu.clock32_to_clock64(extract_clk(q_pwm));
            assert!(
                pwm_clk64 > uptime_1h_ticks + 10_000_000,
                "McuPwm init clock64 ({pwm_clk64}) must be in the future past 1h uptime ({uptime_1h_ticks})"
            );
            if expect_zero {
                assert!(q_pwm.ends_with("on_ticks=0"));
            } else {
                assert!(!q_pwm.ends_with("on_ticks=0"));
            }
        }

        mcu.serial.disconnect();
        unsafe {
            libc::close(host_fd_dup1);
        }
    }

    // Now simulate a warm `RESTART`: MCU stays configured (`is_config == true` with matching CRC)
    // and holds non-zero stepper counts (`sx` wire = `-800`, `sy` wire = `+800` => +10.0 mm X!).
    {
        let mut pmap = fake.state.stepper_pos_by_oid.lock().unwrap();
        // `sx` is oid 0 (`invert_dir = true` -> wire `-800` => `+800`), `sy` is oid 1 (`wire +800` => `+800`)
        pmap.insert(0, -800);
        pmap.insert(1, 800);
    }
    fake.state.received_cmds.lock().unwrap().clear();

    let host_fd_dup2 = unsafe { libc::dup(fake.host_fd) };
    assert!(host_fd_dup2 >= 0);
    {
        let (mcu2, mut th2, _es2, _dig2, pwm0_2, _pwm1_2, _adc2, _tach2) = build_host(host_fd_dup2);
        mcu2.finalize_configuration(false).unwrap();
        assert!(
            mcu2.attached_existing_config(),
            "warm RESTART must attach existing MCU config without reset"
        );
        th2.bind_mcu_queues().unwrap();

        let restart_wire_cmds = fake.state.received_cmds.lock().unwrap().clone();
        assert!(
            !restart_wire_cmds
                .iter()
                .any(|c| c.starts_with("allocate_oids ") || c.starts_with("finalize_config ")),
            "warm RESTART must not re-send allocate_oids/finalize_config"
        );
        // Verify `on_restart=true` commands were replayed!
        assert!(restart_wire_cmds
            .iter()
            .any(|c| c.starts_with("reset_step_clock ")));
        assert!(restart_wire_cmds
            .iter()
            .any(|c| c.starts_with("endstop_home ") && c.contains("clock=0 ")));
        assert!(restart_wire_cmds
            .iter()
            .any(|c| c.starts_with("trsync_start ") && c.contains("report_ticks=0 ")));
        assert!(restart_wire_cmds
            .iter()
            .any(|c| c.starts_with("update_digital_out ")));
        // And `pwm0` (`start_value = 0.0`) re-sent `queue_digital_out ... on_ticks=0`!
        assert!(restart_wire_cmds
            .iter()
            .any(|c| c.starts_with(&format!("queue_digital_out oid={} ", pwm0_2.oid))
                && c.ends_with("on_ticks=0")));

        // Verify `bind_mcu_queues` queried `stepper_get_position` and synced `mcu_position_offset`!
        assert_eq!(th2.steppers[0].get_mcu_position(), 800);
        assert_eq!(th2.steppers[1].get_mcu_position(), 800);

        mcu2.serial.disconnect();
        unsafe {
            libc::close(host_fd_dup2);
        }
    }
    unsafe {
        libc::close(fake.host_fd);
    }
}

#[test]
fn test_regression_3_heater_pwm_rate_limiter_pid_swing_and_immediate_shutoff() {
    let fake = RunningFakeMcu::spawn_at_uptime("gd32f303xb", 120_000_000.0, 10 * 120_000_000);
    let cs = McuClockSync::new_primary();
    let mcu = Mcu::with_fast_timeouts(
        "nozzle_mcu",
        McuTransport::RawFd {
            fd: fake.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        cs,
        Duration::from_millis(1),
        Duration::from_secs(2),
    )
    .unwrap();
    mcu.connect_identify_and_clocksync().unwrap();

    let pwm_pin = PinParams::parse("PB8", true, false).unwrap();
    let pwm = McuPwm::new(Arc::clone(&mcu), &pwm_pin, 0.100, 5.0, false, 0.0, 0.0);
    let therm = SteinhartHartThermistor::builtin("k2_nozzle_thermistor", 4700.0, 0.0).unwrap();
    let pid = ControlPid::new(1.0, 1.0, 14.296, 1.271, 40.206, 280.0, None);
    let heater = Heater::new(
        "extruder",
        "T0",
        -30.0,
        390.0,
        170.0,
        1.0,
        0.01,
        0.100,
        Some(Arc::clone(&pwm)),
        Box::new(therm),
        HeaterControl::Pid(pid),
        None,
    );

    mcu.finalize_configuration(false).unwrap();

    // Wait 220ms so `ack_clock` passes `init_clk` (`est_pt + 200ms`) and clear init packet
    thread::sleep(Duration::from_millis(220));
    fake.state.digital_pwm_by_oid.lock().unwrap().clear();

    let wait_for_pwm_len = |expected: usize| -> Vec<(u32, u32)> {
        let dl = Instant::now() + Duration::from_millis(200);
        while Instant::now() < dl {
            let cur = fake.state.digital_pwm_by_oid.lock().unwrap().clone();
            if cur.len() >= expected {
                return cur;
            }
            thread::sleep(Duration::from_millis(3));
        }
        fake.state.digital_pwm_by_oid.lock().unwrap().clone()
    };

    // Sample timestamps ending just before `now_est` (`PWM_DELAY = 0.600s`) so each `minclock` is <= `ack_clock`
    let base_pt = mcu.estimated_print_time(k2chelper::get_monotonic()) - 1.600;
    // Prime sensor history at `218.5 C` while target is 0 (so D-term doesn't see a 25->218.5 jump)
    heater.handle_temperature_sample(base_pt, 218.5).unwrap();

    // 1. `t = base_pt + 0.300`: `M104 S220` at steady `218.5 C` -> moderate PID output (~0.09), emitted immediately!
    heater.set_temp(220.0).unwrap();
    heater
        .handle_temperature_sample(base_pt + 0.300, 218.5)
        .unwrap();
    let p1 = heater.last_pwm();
    assert!(p1 > 0.05 && p1 < 0.80, "expected partial PID duty, got {p1}");
    let ev1 = wait_for_pwm_len(1);
    assert_eq!(ev1.len(), 1);
    assert!(ev1[0].1 > 0);

    // 2. `t = base_pt + 0.600`: steady temperature (`< 5%` PWM change inside `MAX_HEAT_TIME = 3.0s`)
    //    -> MUST be suppressed by the rate-limiter (zero new `queue_digital_out` wire traffic!).
    heater
        .handle_temperature_sample(base_pt + 0.600, 218.5)
        .unwrap();
    thread::sleep(Duration::from_millis(25));
    assert_eq!(
        fake.state.digital_pwm_by_oid.lock().unwrap().len(),
        1,
        "<5% steady-state PID delta within MAX_HEAT_TIME must be suppressed"
    );

    // 3. `t = base_pt + 0.900`: sudden drop to `195.0 C` (`>= 5%` PID jump to 1.0 inside `MAX_HEAT_TIME`)
    //    -> MUST bypass `next_pwm_time` and emit `queue_digital_out` IMMEDIATELY!
    heater
        .handle_temperature_sample(base_pt + 0.900, 195.0)
        .unwrap();
    assert!((heater.last_pwm() - 1.0).abs() < 1.0e-6);
    let ev3 = wait_for_pwm_len(2);
    assert_eq!(
        ev3.len(),
        2,
        ">=5% PID swing must apply immediately without waiting 2.7s"
    );

    // 4. `t = base_pt + 1.200`: `M104 S0` / `TURN_OFF_HEATERS` (`set_temp(0.0)`) while `last_pwm == 1.0`
    //    -> MUST emit `on_ticks = 0` on the VERY NEXT 300ms ADC tick (NEVER staying at 100% for 2.7s!).
    heater.set_temp(0.0).unwrap();
    heater
        .handle_temperature_sample(base_pt + 1.200, 195.0)
        .unwrap();
    assert_eq!(heater.last_pwm(), 0.0);
    let ev4 = wait_for_pwm_len(3);
    assert_eq!(
        ev4.len(),
        3,
        "M104 S0 shutoff must emit queue_digital_out on_ticks=0 immediately"
    );
    assert_eq!(ev4[2].1, 0, "shutoff packet must set on_ticks=0");
}

#[test]
fn test_regression_4_mid_travel_z_probe_exact_trigger_and_halt_coords_and_axis_filtering() {
    let fake_main = RunningFakeMcu::spawn("gd32f303xe", 120_000_000.0);
    let fake_nozzle = RunningFakeMcu::spawn("gd32f303xb", 120_000_000.0);

    let mut registry = McuRegistry::new();
    let main_cs = McuClockSync::Primary(Arc::clone(registry.primary_clocksync()));
    let noz_cs = McuClockSync::new_secondary(Arc::clone(registry.primary_clocksync()));

    let mcu_main = Mcu::with_fast_timeouts(
        "mcu",
        McuTransport::RawFd {
            fd: fake_main.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        main_cs,
        Duration::from_millis(1),
        Duration::from_secs(2),
    )
    .unwrap();
    let mcu_nozzle = Mcu::with_fast_timeouts(
        "nozzle_mcu",
        McuTransport::RawFd {
            fd: fake_nozzle.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        noz_cs,
        Duration::from_millis(1),
        Duration::from_secs(2),
    )
    .unwrap();
    registry.insert_mcu(Arc::clone(&mcu_main));
    registry.insert_mcu(Arc::clone(&mcu_nozzle));
    registry.connect_all_identify().unwrap();

    let mut toolhead = Toolhead::new(Arc::clone(&mcu_main), ToolheadConfig::default()).unwrap();
    let sx = make_stepper_cfg("stepper_x", "PB8", "!PB7", 40.0, -10.0, 352.5, 352.5);
    let sy = make_stepper_cfg("stepper_y", "PB10", "PB9", 40.0, -6.2, 400.0, -6.2);
    // `rotation_distance = 8.0, 16 * 200 = 3200 steps/rev` => `step_dist = 0.0025 mm/step` (`400 steps/mm`)
    let sz = make_stepper_cfg("stepper_z", "PB6", "PB5", 8.0, -10.0, 360.0, 0.0);
    let sz1 = make_stepper_cfg("stepper_z1", "PB15", "PA1", 8.0, -10.0, 360.0, 0.0);

    toolhead
        .add_kinematic_stepper(&sx, Arc::clone(&mcu_main), None, StepperKinSpec::CoreXY(b'+'))
        .unwrap();
    toolhead
        .add_kinematic_stepper(&sy, Arc::clone(&mcu_main), None, StepperKinSpec::CoreXY(b'-'))
        .unwrap();
    toolhead
        .add_kinematic_stepper(
            &sz,
            Arc::clone(&mcu_main),
            None,
            StepperKinSpec::Cartesian(b'z'),
        )
        .unwrap();
    toolhead
        .add_kinematic_stepper(
            &sz1,
            Arc::clone(&mcu_main),
            None,
            StepperKinSpec::Cartesian(b'z'),
        )
        .unwrap();

    let z_probe_pin = PinParams::parse("PB12", true, true).unwrap();
    let z_probe = HomingEndstop::new(
        "probe",
        Arc::clone(&mcu_main),
        &z_probe_pin,
        &[Arc::clone(&mcu_nozzle)],
    )
    .unwrap();

    registry.finalize_all(false).unwrap();
    toolhead.bind_mcu_queues().unwrap();
    toolhead
        .set_position([175.0, 175.0, 5.0, 0.0], "xyz")
        .unwrap();

    let x_oid = toolhead.steppers[0].oid;
    let y_oid = toolhead.steppers[1].oid;
    let z0_oid = toolhead.steppers[2].oid;
    let z1_oid = toolhead.steppers[3].oid;

    fake_main.state.received_cmds.lock().unwrap().clear();

    // Probe downward from `Z = +5.0 mm` toward `Z = -2.0 mm` (`2800` steps total):
    // Trigger mid-travel after `1500` steps (`-3.75 mm` -> `Z_trigger = +1.25 mm`!),
    // with `20` extra halt oversteps (`-0.05 mm` -> `Z_halt = +1.20 mm`!).
    fake_main
        .state
        .auto_trigger_endstop_after_steps
        .store(1500, Ordering::Release);
    fake_main
        .state
        .extra_halt_oversteps
        .store(20, Ordering::Release);

    let res = z_probe
        .home_move(
            &mut toolhead,
            [175.0, 175.0, -2.0, 0.0],
            15.0,
            0.000_015,
            4,
            0.000_5,
        )
        .unwrap();

    assert!(res.triggered);
    assert!(!res.forced_stop);
    assert_eq!(res.trigger_reason, TRSYNC_REASON_ENDSTOP_HIT);
    assert!(
        (res.trigger_pos[2] - 1.25).abs() < 0.015,
        "expected Z trigger_pos ~= +1.25 mm (NEVER -2.0 mm overshoot!), got {:?}",
        res.trigger_pos
    );
    assert!(
        (res.halt_pos[2] - 1.20).abs() < 0.01,
        "expected Z halt_pos ~= +1.20 mm (20 oversteps past +1.25 mm), got {:?}",
        res.halt_pos
    );
    assert!(
        (res.trigger_pos[2] - res.halt_pos[2]).abs() > 0.03,
        "trigger_pos ({:.4}) and halt_pos ({:.4}) must distinguish trigger clock vs halt step count",
        res.trigger_pos[2],
        res.halt_pos[2]
    );
    assert!((res.halt_pos[0] - 175.0).abs() < 1.0e-6);
    assert!((res.halt_pos[1] - 175.0).abs() < 1.0e-6);
    assert_eq!(toolhead.position(), res.halt_pos);

    // Verify axis filtering & CQ ordering on the wire:
    // 1) `stepper_stop_on_trigger` ONLY bound `z0_oid` & `z1_oid` (NEVER `x_oid` or `y_oid`!).
    // 2) `trsync_set_timeout` was emitted at arming.
    // 3) `trsync_trigger` completed BEFORE `reset_step_clock`!
    // Wait up to 50ms for `serialqueue` TX thread to deliver the flushed `reset_step_clock` frame
    let r_dl = Instant::now() + Duration::from_millis(50);
    while Instant::now() < r_dl {
        if fake_main
            .state
            .received_cmds
            .lock()
            .unwrap()
            .iter()
            .any(|c| c.starts_with(&format!("reset_step_clock oid={z0_oid} ")))
        {
            break;
        }
        thread::sleep(Duration::from_millis(2));
    }
    let cmds = fake_main.state.received_cmds.lock().unwrap().clone();
    assert!(cmds
        .iter()
        .any(|c| c.starts_with(&format!("stepper_stop_on_trigger oid={z0_oid} "))));
    assert!(cmds
        .iter()
        .any(|c| c.starts_with(&format!("stepper_stop_on_trigger oid={z1_oid} "))));
    assert!(
        !cmds
            .iter()
            .any(|c| c.starts_with(&format!("stepper_stop_on_trigger oid={x_oid} "))
                || c.starts_with(&format!("stepper_stop_on_trigger oid={y_oid} "))),
        "non-moving X/Y CoreXY steppers must NOT be bound to stepper_stop_on_trigger during Z probe"
    );
    assert!(cmds.iter().any(|c| c.starts_with("trsync_set_timeout ")));

    let trig_idx = cmds
        .iter()
        .position(|c| c.starts_with("trsync_trigger "))
        .expect("trsync_trigger must be sent on stop");
    let reset_idx = cmds
        .iter()
        .position(|c| c.starts_with(&format!("reset_step_clock oid={z0_oid} ")))
        .expect("reset_step_clock must be sent in note_homing_end");
    assert!(
        trig_idx < reset_idx,
        "trsync_trigger (#{trig_idx}) MUST precede reset_step_clock (#{reset_idx}) on wire"
    );
}

#[test]
fn test_regression_5_k2plus_duplicate_pin_override_pc5_shared_adc_pool() {
    // 1. `PinRegistry` duplicate protection & `[duplicate_pin_override] pins: PC5`
    let mut pins = PinRegistry::new();
    let _ = pins.lookup_pin("PC5", false, false, None).unwrap();
    assert!(
        pins.lookup_pin("PC5", false, false, None).is_err(),
        "claiming PC5 twice without [duplicate_pin_override] must fail"
    );

    let mut pins_ok = PinRegistry::new();
    pins_ok.apply_duplicate_pin_override("PC5, PA9\n").unwrap();
    let p1 = pins_ok.lookup_pin("PC5", true, false, None).unwrap();
    let p2 = pins_ok.lookup_pin("PC5", true, false, None).unwrap();
    assert_eq!(p1.pin, "PC5");
    assert_eq!(p2.pin, "PC5");
    assert!(
        pins_ok.lookup_pin("!PC5", true, false, None).is_err(),
        "shared pin with mismatched invert polarity must still be rejected"
    );

    // 2. End-to-end `McuAdcPool` sharing `PC5` across `PassiveTempSensor` (`chamber_temperature`)
    //    and `Heater` (`chamber_heater`) with a single `config_analog_in` OID!
    let fake = RunningFakeMcu::spawn("gd32f303xe", 120_000_000.0);
    let cs = McuClockSync::new_primary();
    let mcu = Mcu::with_fast_timeouts(
        "mcu",
        McuTransport::RawFd {
            fd: fake.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        cs,
        Duration::from_millis(1),
        Duration::from_secs(2),
    )
    .unwrap();
    mcu.connect_identify_and_clocksync().unwrap();

    let conv_sensor =
        SteinhartHartThermistor::builtin("EPCOS 100K B57560G104F", 4700.0, 0.0).unwrap();
    let adc_at_42c = conv_sensor.calc_adc(42.0);
    let conv_heater = conv_sensor.clone();

    let chamber_sensor = PassiveTempSensor::new(
        "chamber_temperature",
        Some("C".into()),
        -20.0,
        100.0,
        Box::new(conv_sensor),
    );
    let chamber_heater = Heater::new(
        "chamber_heater",
        "CH",
        0.0,
        70.0,
        0.0,
        1.0,
        1.0,
        0.100,
        None,
        Box::new(conv_heater),
        HeaterControl::Watermark(ControlBangBang::new(1.0, 1.0)),
        None,
    );

    let mut adc_pool = McuAdcPool::new();
    let (h_min_adc, h_max_adc) = chamber_heater.adc_range();
    // Sensor has wider [-20..100C] window; heater has [0..70C] window -> pool widens range!
    let s_min_adc = adc_at_42c.min(h_min_adc) * 0.5;
    let s_max_adc = (adc_at_42c.max(h_max_adc) * 1.05).min(1.0);

    let adc1 = adc_pool.get_or_create(&mcu, "PC5", h_min_adc, h_max_adc);
    let adc2 = adc_pool.get_or_create(&mcu, "PC5", s_min_adc, s_max_adc);
    assert_eq!(adc1.oid, adc2.oid, "McuAdcPool must share one OID for PC5");
    assert_eq!(adc_pool.len(), 1);
    let (r_min, r_max) = adc1.adc_range();
    assert!((r_min - s_min_adc).abs() < 1.0e-9 && (r_max - s_max_adc).abs() < 1.0e-9);

    chamber_sensor.attach_adc(&adc1);
    chamber_heater.attach_adc(&adc2);
    assert_eq!(adc1.callback_count(), 2);

    mcu.finalize_configuration(false).unwrap();
    let cmds = fake.state.received_cmds.lock().unwrap().clone();
    let pc5_adc_cfgs = cmds
        .iter()
        .filter(|c| c.starts_with("config_analog_in ") && c.contains("pin=PC5"))
        .count();
    assert_eq!(
        pc5_adc_cfgs, 1,
        "shared PC5 must emit exactly ONE config_analog_in command"
    );

    chamber_heater.set_temp(55.0).unwrap();
    let raw_42c = (adc_at_42c * 4095.0 * 8.0) as u32;
    fake.send_analog_in_state(adc1.oid, raw_42c);

    let dl = Instant::now() + Duration::from_millis(250);
    while Instant::now() < dl {
        if (chamber_sensor.temperature() - 42.0).abs() < 0.5 && chamber_heater.last_pwm() == 1.0 {
            break;
        }
        thread::sleep(Duration::from_millis(3));
    }
    assert!(
        (chamber_sensor.temperature() - 42.0).abs() < 0.5,
        "chamber_temperature must update from shared PC5 ADC, got {}",
        chamber_sensor.temperature()
    );
    assert_eq!(
        chamber_heater.last_pwm(),
        1.0,
        "chamber_heater must simultaneously update from shared PC5 ADC"
    );
}

#[test]
fn test_regression_6_multi_tap_homing_endstop_preserves_trsync_state_handler() {
    let fake_main = RunningFakeMcu::spawn("gd32f303xe", 120_000_000.0);
    let cs = McuClockSync::new_primary();
    let mcu_main = Mcu::with_fast_timeouts(
        "mcu",
        McuTransport::RawFd {
            fd: fake_main.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        cs,
        Duration::from_millis(1),
        Duration::from_secs(2),
    )
    .unwrap();
    mcu_main.connect_identify_and_clocksync().unwrap();

    let mut toolhead = Toolhead::new(Arc::clone(&mcu_main), ToolheadConfig::default()).unwrap();
    let sx = make_stepper_cfg("stepper_x", "PB8", "!PB7", 40.0, -10.0, 352.5, 352.5);
    let sy = make_stepper_cfg("stepper_y", "PB10", "PB9", 40.0, -6.2, 400.0, -6.2);
    // `step_dist = 8.0 / 3200 = 0.0025 mm/step` (`400 steps/mm`)
    let sz = make_stepper_cfg("stepper_z", "PB6", "PB5", 8.0, -10.0, 360.0, 0.0);

    toolhead
        .add_kinematic_stepper(&sx, Arc::clone(&mcu_main), None, StepperKinSpec::CoreXY(b'+'))
        .unwrap();
    toolhead
        .add_kinematic_stepper(&sy, Arc::clone(&mcu_main), None, StepperKinSpec::CoreXY(b'-'))
        .unwrap();
    toolhead
        .add_kinematic_stepper(
            &sz,
            Arc::clone(&mcu_main),
            None,
            StepperKinSpec::Cartesian(b'z'),
        )
        .unwrap();

    let z_probe_pin = PinParams::parse("PB12", true, true).unwrap();
    let z_probe =
        HomingEndstop::new("probe", Arc::clone(&mcu_main), &z_probe_pin, &[]).unwrap();

    mcu_main.finalize_configuration(false).unwrap();
    toolhead.bind_mcu_queues().unwrap();
    toolhead
        .set_position([175.0, 175.0, 5.0, 0.0], "xyz")
        .unwrap();

    // --- Tap #1: fast probe from Z = +5.0 -> -2.0, triggering after 1500 steps (-3.75 mm => Z = +1.25 mm)
    fake_main
        .state
        .auto_trigger_endstop_after_steps
        .store(1500, Ordering::Release);
    fake_main
        .state
        .extra_halt_oversteps
        .store(16, Ordering::Release); // -0.04 mm => Z_halt = +1.21 mm

    let tap1 = z_probe
        .home_move(
            &mut toolhead,
            [175.0, 175.0, -2.0, 0.0],
            20.0,
            0.000_015,
            4,
            0.000_5,
        )
        .unwrap();
    assert!(tap1.triggered, "Tap #1 must trigger");
    assert!(
        (tap1.trigger_pos[2] - 1.25).abs() < 0.015,
        "Tap #1 expected Z_trig ~= 1.25 mm, got {:?}",
        tap1.trigger_pos
    );
    assert!((tap1.halt_pos[2] - 1.21).abs() < 0.01);

    // Retract up to Z = +2.50 mm between Tap #1 and Tap #2 (just like `homing_retract_dist` / `BED_MESH_CALIBRATE`)
    toolhead
        .move_to([175.0, 175.0, 2.50, 0.0], 25.0)
        .unwrap();
    toolhead.flush_step_generation().unwrap();

    // --- Tap #2 on the EXACT SAME `HomingEndstop` & `trsync` OID:
    // From Z = +2.50 -> -2.0, triggering after 500 steps (-1.25 mm => Z_trig = +1.25 mm, 8 oversteps => Z_halt = +1.23 mm)!
    // Before fixing `#144` Item 1, `send_bytes_with_response_cq` at the end of Tap #1 deleted
    // `("trsync_state", Some(tr_oid))`, causing Tap #2 to miss the async trigger and run to -2.0 mm!
    fake_main
        .state
        .auto_trigger_endstop_after_steps
        .store(500, Ordering::Release);
    fake_main
        .state
        .extra_halt_oversteps
        .store(8, Ordering::Release);

    let tap2_start = Instant::now();
    let tap2 = z_probe
        .home_move(
            &mut toolhead,
            [175.0, 175.0, -2.0, 0.0],
            10.0,
            0.000_015,
            4,
            0.000_5,
        )
        .unwrap();
    assert!(
        tap2.triggered,
        "Tap #2 on same trsync OID MUST still receive async trsync_state trigger!"
    );
    assert!(
        tap2_start.elapsed() < Duration::from_millis(1200),
        "Tap #2 must stop mid-drip on trigger without stalling to move_end_pt / 2s timeout"
    );
    assert!(
        (tap2.trigger_pos[2] - 1.25).abs() < 0.015,
        "Tap #2 expected Z_trig ~= +1.25 mm (NEVER -2.0 mm overshoot!), got {:?}",
        tap2.trigger_pos
    );
    assert!(
        (tap2.halt_pos[2] - 1.23).abs() < 0.01,
        "Tap #2 expected Z_halt ~= +1.23 mm, got {:?}",
        tap2.halt_pos
    );

    // --- Tap #3 (mesh point #3): retract to Z = +2.00 mm, trigger after 300 steps (-0.75 mm => Z_trig = +1.25 mm)
    toolhead
        .move_to([175.0, 175.0, 2.00, 0.0], 25.0)
        .unwrap();
    toolhead.flush_step_generation().unwrap();
    fake_main
        .state
        .auto_trigger_endstop_after_steps
        .store(300, Ordering::Release);
    fake_main
        .state
        .extra_halt_oversteps
        .store(4, Ordering::Release);
    let tap3 = z_probe
        .home_move(
            &mut toolhead,
            [175.0, 175.0, -2.0, 0.0],
            10.0,
            0.000_015,
            4,
            0.000_5,
        )
        .unwrap();
    assert!(tap3.triggered, "Tap #3 must also trigger cleanly");
    assert!((tap3.trigger_pos[2] - 1.25).abs() < 0.015);
}

#[test]
fn test_regression_7_mcu_buttons_active_low_boot_invert_and_delta_buttons_ack_no_wrap() {
    let fake = RunningFakeMcu::spawn("gd32f303xb", 120_000_000.0);
    let mut reg = McuRegistry::new();
    let cs = McuClockSync::Primary(Arc::clone(reg.primary_clocksync()));
    let mcu = Mcu::with_fast_timeouts(
        "mcu",
        McuTransport::RawFd {
            fd: fake.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        cs,
        Duration::from_millis(1),
        Duration::from_secs(2),
    )
    .unwrap();
    reg.insert_mcu(Arc::clone(&mcu));
    reg.connect_all_identify().unwrap();

    // Configure two K2 Plus active-low switches:
    // - bit 0: `!^PB9` (cutter switch, `invert = true` -> bit 0 of `invert_mask`)
    // - bit 1: `!^PA11` (filament sensor, `invert = true` -> bit 1 of `invert_mask`)
    // => `invert_mask == 0x03`!
    let cutter_events: Arc<Mutex<Vec<bool>>> = Arc::new(Mutex::new(Vec::new()));
    let fil_events: Arc<Mutex<Vec<bool>>> = Arc::new(Mutex::new(Vec::new()));
    let ce = Arc::clone(&cutter_events);
    let fe = Arc::clone(&fil_events);

    let p_cutter = PinParams::parse("!^PB9", true, true).unwrap();
    let p_fil = PinParams::parse("!^PA11", true, true).unwrap();
    let btn = McuButtons::new(
        Arc::clone(&mcu),
        vec![
            (
                p_cutter,
                Arc::new(move |_pt, state| {
                    ce.lock().unwrap().push(state);
                }),
            ),
            (
                p_fil,
                Arc::new(move |_pt, state| {
                    fe.lock().unwrap().push(state);
                }),
            ),
        ],
    );

    reg.finalize_all(false).unwrap();
    assert_eq!(
        fake.state.finalized_crc.load(Ordering::Acquire),
        fake.state.computed_crc.load(Ordering::Acquire),
        "buttons_add config_crc must match firmware CRC32"
    );

    // Verify `buttons_query` sent `retransmit_count=50 invert=3` AND `on_restart` disarm is registered!
    let init_cmds = mcu.init_cmds();
    assert!(
        init_cmds.iter().any(|c| c.starts_with(&format!("buttons_query oid={} ", btn.oid))
            && c.contains("retransmit_count=50 invert=3")),
        "expected buttons_query with retransmit_count=50 invert=3, got {init_cmds:?}"
    );
    let restart_cmds = mcu.restart_cmds();
    assert!(
        restart_cmds.iter().any(|c| c
            == &format!(
                "buttons_query oid={} clock=0 rest_ticks=0 retransmit_count=0 invert=0",
                btn.oid
            )),
        "expected on_restart buttons_query disarm in restart_cmds, got {restart_cmds:?}"
    );

    // 1. BOOT STATE TEST: `!PB9` is physically held LOW (`0` = cutter returned = logical `true`)
    //    while `!PA11` is physically HIGH (`1` = no filament = logical `false`) -> `raw_gpio = 0x02`.
    //    Because `b->last_pressed` initialized from `invert = 0x03`, `0x02 != 0x03` immediately
    //    triggers `buttons_state` at boot and fires `cutter_events = [true]` (while `fil_events` stays `[]`)!
    fake.sample_buttons_gpio(btn.oid, 0x02, true);
    let dl = Instant::now() + Duration::from_millis(200);
    while Instant::now() < dl {
        if !cutter_events.lock().unwrap().is_empty()
            && fake
                .state
                .buttons_fw
                .lock()
                .unwrap()
                .get(&btn.oid)
                .map(|b| b.reports.is_empty() && b.ack_count == 1)
                .unwrap_or(false)
        {
            break;
        }
        thread::sleep(Duration::from_millis(2));
    }
    assert_eq!(
        *cutter_events.lock().unwrap(),
        vec![true],
        "active-low cutter switch held 0 at boot MUST immediately report true!"
    );
    assert!(
        fil_events.lock().unwrap().is_empty(),
        "unpressed active-low filament switch (held 1 at boot) must not spuriously fire"
    );

    // 2. 270+ TRANSITIONS & BATCHED RETRANSMIT TEST (wrapping 8-bit `ack_count` past 255 -> 0 -> 15!):
    //    Toggle `!PA11` (`bit 1`) 270 times (including batched 2-transition packets before ACK!)
    //    and verify EVERY transition fires in order and `buttons_ack` sends DELTA `count` (1 or 2),
    //    never cumulative `next_ack`!
    let mut expected_fil = Vec::with_capacity(270);
    let mut cur_fil_pressed = false;
    let mut i = 0usize;
    while i < 270 {
        if i % 17 == 5 && i + 1 < 270 {
            // Queue TWO transitions back-to-back into `b.reports` before emitting `buttons_state`
            // (simulating rapid bounce / unacked multi-byte `state` report on wire)!
            cur_fil_pressed = !cur_fil_pressed;
            expected_fil.push(cur_fil_pressed);
            let raw1 = if cur_fil_pressed { 0x00 } else { 0x02 }; // bit0 stays 0 (pressed), bit1 toggles
            fake.sample_buttons_gpio(btn.oid, raw1, false);

            cur_fil_pressed = !cur_fil_pressed;
            expected_fil.push(cur_fil_pressed);
            let raw2 = if cur_fil_pressed { 0x00 } else { 0x02 };
            fake.sample_buttons_gpio(btn.oid, raw2, true);
            i += 2;
        } else {
            cur_fil_pressed = !cur_fil_pressed;
            expected_fil.push(cur_fil_pressed);
            let raw = if cur_fil_pressed { 0x00 } else { 0x02 };
            fake.sample_buttons_gpio(btn.oid, raw, true);
            i += 1;
        }

        // Wait for fake MCU `buttons_ack` to drain `b.reports` before next sample
        let ack_dl = Instant::now() + Duration::from_millis(100);
        while Instant::now() < ack_dl {
            let drained = fake
                .state
                .buttons_fw
                .lock()
                .unwrap()
                .get(&btn.oid)
                .map(|b| b.reports.is_empty())
                .unwrap_or(false);
            if drained && fil_events.lock().unwrap().len() == i {
                break;
            }
            thread::sleep(Duration::from_millis(1));
        }
    }

    assert_eq!(
        *fil_events.lock().unwrap(),
        expected_fil,
        "all 270 transitions across 8-bit ack_count wraparound must fire accurately without wedging"
    );
    // Total transitions = 1 (boot cutter) + 270 (fil) = 271 => `271 & 0xff == 15` on MCU!
    let final_fw = fake
        .state
        .buttons_fw
        .lock()
        .unwrap()
        .get(&btn.oid)
        .unwrap()
        .clone();
    assert_eq!(final_fw.retransmit_count, 50);
    let final_fw_ack = final_fw.ack_count;
    assert_eq!(
        final_fw_ack,
        (271u16 & 0xff) as u8,
        "firmware b->ack_count += count must equal 271 mod 256 (15)"
    );

    // Every `buttons_ack` sent on the wire must have had delta `count=1` or `count=2` (NEVER `count > 2`!)
    let ack_cmds: Vec<String> = fake
        .state
        .received_cmds
        .lock()
        .unwrap()
        .iter()
        .filter(|c| c.starts_with("buttons_ack "))
        .cloned()
        .collect();
    assert!(!ack_cmds.is_empty());
    for ac in &ack_cmds {
        assert!(
            ac.ends_with(" count=1") || ac.ends_with(" count=2"),
            "buttons_ack must send delta count (1 or 2), got '{ac}'"
        );
    }

    // 3. Verify `McuRegistry::force_reset_all()` flushes `"reset"` onto the wire!
    fake.state.received_cmds.lock().unwrap().clear();
    reg.force_reset_all();
    assert!(
        fake.state
            .received_cmds
            .lock()
            .unwrap()
            .iter()
            .any(|c| c == "reset"),
        "McuRegistry::force_reset_all must transmit reset to connected MCUs"
    );
}

#[test]
fn test_regression_8_bootloader_delay_identify_retry_dual_crc_mismatch_reset_and_last_stats_json() {
    let fake_main = RunningFakeMcu::spawn("gd32f303xe", 120_000_000.0);
    let fake_nozzle = RunningFakeMcu::spawn("gd32f303xb", 120_000_000.0);

    // Simulate `nozzle_mcu` sitting inside its GD32F303XB UART bootloader for 360 ms while
    // `command_timeout` is 120 ms — forcing at least 2 `identify` timeouts and `SerialQueue::reset_session`
    // reallocations (plus surviving `GD32BOOT\r\n` UART chatter!) before `identify` succeeds!
    fake_nozzle
        .state
        .bootloader_blackout_until_ms
        .store(360, Ordering::Release);

    // Pre-advance `fake_nozzle`'s pre-reset sequence state NOT needed because bootloader stays at seq=1,
    // AND pre-seed BOTH MCUs with a stale prior-boot config CRC (`is_config = true`, `crc = 0x7788_99aa`)
    // to test `BLKR-1` (`finalize_all(true)` resetting BOTH `mcu` AND `nozzle_mcu` on `ConfigCrcMismatch`)!
    fake_main.state.is_config.store(true, Ordering::Release);
    fake_main
        .state
        .finalized_crc
        .store(0x7788_99aa, Ordering::Release);
    fake_nozzle.state.is_config.store(true, Ordering::Release);
    fake_nozzle
        .state
        .finalized_crc
        .store(0x1122_3344, Ordering::Release);

    let mut registry = McuRegistry::new();
    let main_cs = McuClockSync::Primary(Arc::clone(registry.primary_clocksync()));
    let noz_cs = McuClockSync::new_secondary(Arc::clone(registry.primary_clocksync()));

    let mcu_main = Mcu::with_fast_timeouts(
        "mcu",
        McuTransport::RawFd {
            fd: fake_main.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        main_cs,
        Duration::from_millis(1),
        Duration::from_millis(150),
    )
    .unwrap();
    let mcu_nozzle = Mcu::with_fast_timeouts(
        "nozzle_mcu",
        McuTransport::RawFd {
            fd: fake_nozzle.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        noz_cs,
        Duration::from_millis(1),
        Duration::from_millis(120),
    )
    .unwrap();
    mcu_nozzle.set_identify_retry_budget(Duration::from_secs(3));
    assert_eq!(mcu_nozzle.identify_retry_budget(), Duration::from_secs(3));

    registry.insert_mcu(Arc::clone(&mcu_main));
    registry.insert_mcu(Arc::clone(&mcu_nozzle));

    // 1. `BLKR-2`: `connect_all_identify` must survive `nozzle_mcu`'s 360 ms bootloader blackout
    //    by resetting the `SerialQueue` session and retrying `identify offset=0 count=40`!
    registry.connect_all_identify().unwrap();
    assert!(
        fake_nozzle
            .state
            .bootloader_dropped_reads
            .load(Ordering::Acquire)
            >= 2,
        "expected >=2 dropped identify frames during bootloader blackout"
    );
    assert!(mcu_main.clocksync.is_active());
    assert!(mcu_nozzle.clocksync.is_active());

    // 2. `LOW-5`: Verify `last_stats_json()` on BOTH primary `mcu` and secondary `nozzle_mcu`!
    for (label, m) in [("mcu", &mcu_main), ("nozzle_mcu", &mcu_nozzle)] {
        let st = m.last_stats_json();
        assert!(
            st["bytes_write"].as_i64().unwrap() > 100,
            "{label} last_stats bytes_write must be > 100: {st}"
        );
        assert!(
            st["bytes_read"].as_i64().unwrap() > 500,
            "{label} last_stats bytes_read must be > 500: {st}"
        );
        assert!(st["bytes_retransmit"].is_i64());
        assert_eq!(st["bytes_invalid"].as_i64(), Some(0));
        assert!(st["send_seq"].as_i64().unwrap() > 5);
        assert!(st["receive_seq"].as_i64().unwrap() > 5);
        assert!(st["retransmit_seq"].is_i64());
        assert!(st["ready_bytes"].is_i64());
        assert!(st["upcoming_bytes"].is_i64());
        assert!(st["srtt"].is_f64());
        assert!(st["rttvar"].is_f64());
        assert!(st["rto"].as_f64().unwrap() > 0.0);
        let freq = st["freq"].as_i64().unwrap();
        let adj = st["adj"].as_i64().unwrap();
        assert!(
            (freq - 120_000_000).abs() < 15_000_000,
            "{label} freq out of expected range: {freq}"
        );
        assert!(
            (adj - 120_000_000).abs() < 15_000_000,
            "{label} adj out of expected range: {adj}"
        );
    }

    // 3. `BLKR-1`: `finalize_all(true)` hits `ConfigCrcMismatch` on `mcu` (the first MCU) and MUST
    //    call `force_reset_all()` so BOTH `mcu` AND `nozzle_mcu` receive `"reset"` together!
    fake_main.state.received_cmds.lock().unwrap().clear();
    fake_nozzle.state.received_cmds.lock().unwrap().clear();

    let err = registry
        .finalize_all(true)
        .expect_err("stale prior-boot CRC must return ConfigCrcMismatch");
    assert!(matches!(err, McuError::ConfigCrcMismatch { .. }));

    assert!(
        fake_main
            .state
            .received_cmds
            .lock()
            .unwrap()
            .iter()
            .any(|c| c == "reset"),
        "primary mcu must receive reset on ConfigCrcMismatch"
    );
    assert!(
        fake_nozzle
            .state
            .received_cmds
            .lock()
            .unwrap()
            .iter()
            .any(|c| c == "reset"),
        "secondary nozzle_mcu MUST ALSO receive reset when primary mcu mismatches!"
    );
    assert!(!fake_main.state.is_config.load(Ordering::Acquire));
    assert!(!fake_nozzle.state.is_config.load(Ordering::Acquire));

    // 4. `#178` Double-`force_reset_all()` Idempotence Check:
    //    When `cli.rs` subsequently invokes `shutdown_hardware(true)` -> `registry.force_reset_all()`
    //    (and even a third `force_reset_all()` + `send_reset_command()`), ZERO additional `"reset"`
    //    frames may ever be transmitted into the GD32F303 UART bootloaders!
    registry.force_reset_all();
    registry.force_reset_all();
    mcu_main.send_reset_command().unwrap();
    mcu_nozzle.send_reset_command().unwrap();
    thread::sleep(Duration::from_millis(25));

    let main_reset_cnt = fake_main
        .state
        .received_cmds
        .lock()
        .unwrap()
        .iter()
        .filter(|c| c.as_str() == "reset")
        .count();
    let noz_reset_cnt = fake_nozzle
        .state
        .received_cmds
        .lock()
        .unwrap()
        .iter()
        .filter(|c| c.as_str() == "reset")
        .count();
    assert_eq!(
        main_reset_cnt, 1,
        "primary mcu must receive 'reset' AT MOST ONCE across finalize_all(true) + force_reset_all()"
    );
    assert_eq!(
        noz_reset_cnt, 1,
        "nozzle_mcu must receive 'reset' AT MOST ONCE across finalize_all(true) + force_reset_all()"
    );
    assert!(mcu_main.serial.is_closed());
    assert!(mcu_nozzle.serial.is_closed());
}

#[test]
fn test_wave3f_a_background_poll_clock_fires_across_idle_and_calibrates_secondary() {
    let fake_main = RunningFakeMcu::spawn_at_uptime("gd32f303xe", 120_000_000.0, 4_200_000_000);
    let fake_nozzle = RunningFakeMcu::spawn_at_uptime("gd32f303xb", 120_000_000.0, 4_190_000_000);

    let mut registry = McuRegistry::new();
    let main_cs = McuClockSync::Primary(Arc::clone(registry.primary_clocksync()));
    let noz_cs = McuClockSync::new_secondary(Arc::clone(registry.primary_clocksync()));

    let mcu_main = Mcu::with_fast_timeouts(
        "mcu",
        McuTransport::RawFd {
            fd: fake_main.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        main_cs,
        Duration::from_millis(2),
        Duration::from_secs(2),
    )
    .unwrap();
    let mcu_nozzle = Mcu::with_fast_timeouts(
        "nozzle_mcu",
        McuTransport::RawFd {
            fd: fake_nozzle.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        noz_cs,
        Duration::from_millis(2),
        Duration::from_secs(2),
    )
    .unwrap();

    // Verify exact `CLOCK_POLL_INTERVAL = 0.9839s` default out of the box!
    assert_eq!(
        mcu_main.clock_poll_interval(),
        Duration::from_secs_f64(k2klippy::clocksync::CLOCK_POLL_INTERVAL)
    );
    assert_eq!(
        mcu_nozzle.clock_poll_interval(),
        Duration::from_secs_f64(k2klippy::clocksync::CLOCK_POLL_INTERVAL)
    );

    registry.insert_mcu(Arc::clone(&mcu_main));
    registry.insert_mcu(Arc::clone(&mcu_nozzle));
    registry.connect_all_identify().unwrap();

    let boot_main_last_clock = match &mcu_main.clocksync {
        McuClockSync::Primary(p) => p.read().unwrap().last_clock,
        _ => unreachable!(),
    };
    let boot_noz_sync_time = match &mcu_nozzle.clocksync {
        McuClockSync::Secondary(s) => s.read().unwrap().last_sync_time,
        _ => unreachable!(),
    };

    fake_main.state.received_cmds.lock().unwrap().clear();
    fake_nozzle.state.received_cmds.lock().unwrap().clear();

    // Sit 100% idle for 1.15s with ZERO host calls: the untouched default `0.9839s` background
    // threads on BOTH `mcu` and `nozzle_mcu` must fire automatically across the 32-bit `2^32`
    // (`4_294_967_296`) wrap boundary (`4.20e9 + 1.15 * 1.20e8 > 4.33e9 > 2^32`)!
    thread::sleep(Duration::from_millis(1150));

    assert!(
        mcu_main.clock_poll_ticks() >= 1,
        "primary mcu background 0.9839s poll_clock must fire without host calls"
    );
    assert!(
        mcu_nozzle.clock_poll_ticks() >= 1,
        "secondary nozzle_mcu background 0.9839s poll_clock must fire without host calls"
    );
    assert!(
        fake_main
            .state
            .received_cmds
            .lock()
            .unwrap()
            .iter()
            .any(|c| c == "get_clock"),
        "primary mcu must transmit get_clock during idle"
    );
    assert!(
        fake_nozzle
            .state
            .received_cmds
            .lock()
            .unwrap()
            .iter()
            .any(|c| c == "get_clock"),
        "secondary nozzle_mcu must transmit get_clock during idle"
    );

    let post_main_last_clock = match &mcu_main.clocksync {
        McuClockSync::Primary(p) => p.read().unwrap().last_clock,
        _ => unreachable!(),
    };
    let (post_noz_last_clock, post_noz_sync_time) = match &mcu_nozzle.clocksync {
        McuClockSync::Secondary(s) => {
            let g = s.read().unwrap();
            (g.inner.last_clock, g.last_sync_time)
        }
        _ => unreachable!(),
    };

    assert!(
        post_main_last_clock > (1u64 << 32) && post_main_last_clock > boot_main_last_clock,
        "primary ClockSync.last_clock must extend smoothly past 32-bit wrap ({boot_main_last_clock} -> {post_main_last_clock})"
    );
    assert!(
        post_noz_last_clock > (1u64 << 32),
        "secondary ClockSync.last_clock must extend smoothly past 32-bit wrap ({post_noz_last_clock})"
    );
    assert!(
        post_noz_sync_time > boot_noz_sync_time,
        "secondary SecondarySync::calibrate_clock must advance last_sync_time on idle ticks ({boot_noz_sync_time} -> {post_noz_sync_time})"
    );
}

#[test]
fn test_wave3f_b_home_move_disables_input_shaper_emits_zero_pre_start_steps_and_restores_on_ok_and_err()
{
    let fake_main = RunningFakeMcu::spawn("gd32f303xe", 120_000_000.0);
    let mut registry = McuRegistry::new();
    let main_cs = McuClockSync::Primary(Arc::clone(registry.primary_clocksync()));
    let mcu_main = Mcu::with_fast_timeouts(
        "mcu",
        McuTransport::RawFd {
            fd: fake_main.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        main_cs,
        Duration::from_millis(2),
        Duration::from_secs(2),
    )
    .unwrap();
    registry.insert_mcu(Arc::clone(&mcu_main));
    registry.connect_all_identify().unwrap();

    let mut toolhead = Toolhead::new(Arc::clone(&mcu_main), ToolheadConfig::default()).unwrap();
    let shared_en = PinParams::parse("!PA9", true, false).unwrap();
    let sx = make_stepper_cfg("stepper_x", "PB8", "!PB7", 40.0, -10.0, 352.5, 0.0);
    let sy = make_stepper_cfg("stepper_y", "PB10", "PB9", 40.0, -6.2, 400.0, 0.0);
    toolhead
        .add_kinematic_stepper(
            &sx,
            Arc::clone(&mcu_main),
            Some((Arc::clone(&mcu_main), shared_en.clone())),
            StepperKinSpec::CoreXY(b'+'),
        )
        .unwrap();
    toolhead
        .add_kinematic_stepper(
            &sy,
            Arc::clone(&mcu_main),
            Some((Arc::clone(&mcu_main), shared_en)),
            StepperKinSpec::CoreXY(b'-'),
        )
        .unwrap();

    let endstop_pin = PinParams::parse("PA5", true, true).unwrap();
    let endstop_x =
        HomingEndstop::new("endstop_x", Arc::clone(&mcu_main), &endstop_pin, &[]).unwrap();

    registry.finalize_all(false).unwrap();
    toolhead.bind_mcu_queues().unwrap();
    toolhead
        .set_position([100.0, 100.0, 0.0, 0.0], "xyz")
        .unwrap();

    // Configure exact live K2 Plus `printer-overrides.cfg` `[input_shaper]`:
    // `3hump_ei @ 84.8 Hz` on X, `mzv @ 40.2 Hz` on Y (`kin_flush_delay ≈ 13.44 ms`)!
    let k2_shaper = InputShaperConfig {
        x: AxisShaperParams {
            shaper_type: ShaperType::ThreeHumpEi,
            freq: 84.8,
            damping_ratio: 0.10,
        },
        y: AxisShaperParams {
            shaper_type: ShaperType::Mzv,
            freq: 40.2,
            damping_ratio: 0.10,
        },
    };
    toolhead.set_input_shaper(k2_shaper).unwrap();
    let configured_flush_delay = toolhead.kin_flush_delay;
    assert!(
        configured_flush_delay > 0.013,
        "expected K2 Plus [input_shaper] kin_flush_delay > 13 ms, got {configured_flush_delay}"
    );
    let (pre_w, post_w) = toolhead.steppers[0].gen_steps_window();
    assert!(
        pre_w > 0.005 && post_w > 0.005 && pre_w.max(post_w) > 0.012,
        "expected active shaper window > 12 ms, got ({pre_w}, {post_w})"
    );

    // Run a shaped G1 move first so `TrapQ` and `stepcompress` have real shaped move history,
    // and wait for `serialqueue` pacing (`MIN_REQTIME_DELTA`) to finish transmitting its steps
    // onto the wire before clearing `first_step_clocks_by_oid` for `home_move`!
    toolhead
        .process_gcode_block(b"G1 X120 Y100 F6000\n", true)
        .unwrap();
    toolhead.flush_step_generation().unwrap();
    let pre_move_done_pt = toolhead.print_time();
    let pre_wait_deadline = Instant::now() + Duration::from_secs(2);
    while mcu_main.estimated_print_time(k2chelper::get_monotonic()) < pre_move_done_pt
        && Instant::now() < pre_wait_deadline
    {
        thread::sleep(Duration::from_millis(10));
    }

    // Clear recorded step clocks & commands, arm endstop trigger after 320 steps, and run `home_move`
    fake_main.state.received_cmds.lock().unwrap().clear();
    fake_main
        .state
        .first_step_clocks_by_oid
        .lock()
        .unwrap()
        .clear();
    fake_main
        .state
        .auto_trigger_endstop_after_steps
        .store(320, Ordering::Release);

    let h_res = endstop_x
        .home_move(
            &mut toolhead,
            [0.0, 100.0, 0.0, 0.0],
            80.0,
            0.000_015,
            4,
            0.000_100,
        )
        .unwrap();
    assert!(h_res.triggered);

    // Parse `endstop_home ... clock=<home_clock32>` (when `clock != 0`)
    let home_clock32: u32 = {
        let cmds = fake_main.state.received_cmds.lock().unwrap();
        let arm_line = cmds
            .iter()
            .find(|c| c.starts_with("endstop_home ") && !c.contains(" clock=0 "))
            .expect("must send armed endstop_home command");
        arm_line
            .split_whitespace()
            .find_map(|tok| tok.strip_prefix("clock="))
            .unwrap()
            .parse()
            .unwrap()
    };

    let step_clocks = fake_main
        .state
        .first_step_clocks_by_oid
        .lock()
        .unwrap()
        .clone();
    assert!(
        !step_clocks.is_empty(),
        "home_move must emit queue_step packets"
    );
    for (oid, first_clk32, arrival_now32) in &step_clocks {
        let after_home_arm = first_clk32.wrapping_sub(home_clock32) as i32;
        assert!(
            after_home_arm > 0,
            "stepper oid={oid} emitted step BEFORE endstop_home start_clock! delta={after_home_arm} ticks"
        );
        let ahead_of_wire_now = first_clk32.wrapping_sub(*arrival_now32) as i32;
        assert!(
            ahead_of_wire_now >= 0,
            "stepper oid={oid} emitted step in the past! delta={ahead_of_wire_now} ticks"
        );
    }

    // Verify `[input_shaper]` was restored after `Ok` return!
    assert_eq!(toolhead.input_shaper.x.shaper_type, ShaperType::ThreeHumpEi);
    assert!((toolhead.input_shaper.x.freq - 84.8).abs() < 1e-9);
    assert_eq!(toolhead.input_shaper.y.shaper_type, ShaperType::Mzv);
    assert!((toolhead.input_shaper.y.freq - 40.2).abs() < 1e-9);
    assert!((toolhead.kin_flush_delay - configured_flush_delay).abs() < 1e-9);
    let (pre_after, post_after) = toolhead.steppers[0].gen_steps_window();
    assert!(pre_after > 0.005 && post_after > 0.005 && pre_after.max(post_after) > 0.012);

    // Also verify `[input_shaper]` is restored via RAII `Drop` when `home_move` errors mid-move!
    fake_main
        .state
        .auto_trigger_endstop_after_steps
        .store(0, Ordering::Release);
    thread::scope(|s| {
        s.spawn(|| {
            thread::sleep(Duration::from_millis(30));
            fake_main.trigger_firmware_shutdown("Stepper too far in past");
        });
        let err = endstop_x
            .home_move(
                &mut toolhead,
                [300.0, 100.0, 0.0, 0.0],
                40.0,
                0.000_015,
                4,
                0.000_100,
            )
            .expect_err("mid-homing shutdown must return Err");
        assert!(
            matches!(err, McuError::FirmwareShutdown { .. }),
            "expected FirmwareShutdown, got {err:?}"
        );
    });

    assert_eq!(
        toolhead.input_shaper.x.shaper_type,
        ShaperType::ThreeHumpEi,
        "[input_shaper] X must be restored even after home_move returns Err"
    );
    assert_eq!(
        toolhead.input_shaper.y.shaper_type,
        ShaperType::Mzv,
        "[input_shaper] Y must be restored even after home_move returns Err"
    );
    assert!((toolhead.kin_flush_delay - configured_flush_delay).abs() < 1e-9);
}

#[test]
fn test_wave3f_c_post_m84_long_idle_across_32bit_wrap_enable_and_step_clocks_in_future() {
    // Spawn fake `gd32f303xe` at `1812.0s` uptime (30-min `idle_timeout` `M84` baseline), run a
    // move + `M84`, and then advance MCU + `ClockSync` forward by `+2950.6s` (`82.439` × `35.79s`
    // 32-bit wraps to `4763.0s`, matching `#195` where `(1812.4 - 4763.0) mod 35.791394s = -15.7s`
    // in 32-bit signed `timer_is_before`!) while `Toolhead` / `StepCompress` / `!PA9` sit idle!
    let uptime_ticks_1812s: u64 = 1812 * 120_000_000;
    let fake_main =
        RunningFakeMcu::spawn_at_uptime("gd32f303xe", 120_000_000.0, uptime_ticks_1812s);

    let mut registry = McuRegistry::new();
    let main_cs = McuClockSync::Primary(Arc::clone(registry.primary_clocksync()));
    let mcu_main = Mcu::with_fast_timeouts(
        "mcu",
        McuTransport::RawFd {
            fd: fake_main.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        main_cs,
        Duration::from_millis(2),
        Duration::from_secs(2),
    )
    .unwrap();
    registry.insert_mcu(Arc::clone(&mcu_main));
    registry.connect_all_identify().unwrap();

    let mut toolhead = Toolhead::new(Arc::clone(&mcu_main), ToolheadConfig::default()).unwrap();
    let shared_en = PinParams::parse("!PA9", true, false).unwrap();
    let sx = make_stepper_cfg("stepper_x", "PB8", "!PB7", 40.0, -10.0, 352.5, 0.0);
    let sy = make_stepper_cfg("stepper_y", "PB10", "PB9", 40.0, -6.2, 400.0, 0.0);
    toolhead
        .add_kinematic_stepper(
            &sx,
            Arc::clone(&mcu_main),
            Some((Arc::clone(&mcu_main), shared_en.clone())),
            StepperKinSpec::CoreXY(b'+'),
        )
        .unwrap();
    toolhead
        .add_kinematic_stepper(
            &sy,
            Arc::clone(&mcu_main),
            Some((Arc::clone(&mcu_main), shared_en)),
            StepperKinSpec::CoreXY(b'-'),
        )
        .unwrap();

    let endstop_pin = PinParams::parse("PA5", true, true).unwrap();
    let endstop_x =
        HomingEndstop::new("endstop_x", Arc::clone(&mcu_main), &endstop_pin, &[]).unwrap();

    registry.finalize_all(false).unwrap();
    toolhead.bind_mcu_queues().unwrap();
    toolhead
        .set_position([50.0, 50.0, 0.0, 0.0], "xyz")
        .unwrap();

    let advance_idle_clock = |delta_secs: f64| {
        let delta_ticks = (delta_secs * 120_000_000.0) as u64;
        fake_main
            .state
            .base_clock_ticks
            .fetch_add(delta_ticks, Ordering::AcqRel);
        let now_mono = k2chelper::get_monotonic();
        let cur_clk64 = fake_main.state.base_clock_ticks.load(Ordering::Acquire)
            + ((fake_main.start_instant.elapsed().as_secs_f64() * 120_000_000.0) as u64);
        let upd = match &mcu_main.clocksync {
            McuClockSync::Primary(p) => p.write().unwrap().initialize_from_uptime(
                120_000_000.0,
                (cur_clk64 >> 32) as u32,
                (cur_clk64 & 0xffff_ffff) as u32,
                now_mono,
            ),
            _ => unreachable!(),
        };
        mcu_main
            .serial
            .set_clock_est(upd.est_freq, upd.conv_time, upd.conv_clock);
    };

    // Enable motors once via a short move at `~1812.3s`, wait for `serialqueue` to transmit it,
    // then run `M84` (`motor_off`) and advance MCU + `ClockSync` across `49 minutes`
    // (`+2950.6s`, `82.439` 32-bit wraps -> `4763.0s`) without touching `Toolhead` at all!
    let wait_until_pt = |target_pt: f64| {
        let dl = Instant::now() + Duration::from_secs(2);
        while mcu_main.estimated_print_time(k2chelper::get_monotonic()) < target_pt
            && Instant::now() < dl
        {
            thread::sleep(Duration::from_millis(10));
        }
    };

    toolhead
        .process_gcode_block(b"G1 X55 Y50 F6000\n", true)
        .unwrap();
    toolhead.flush_step_generation().unwrap();
    let off_pt = toolhead.get_last_move_time().unwrap();
    toolhead.stepper_enable.motor_off(off_pt).unwrap();
    wait_until_pt(off_pt + 0.020);
    assert!(!toolhead.stepper_enable.is_enabled("stepper_x"));

    let stale_pt = toolhead.print_time();
    advance_idle_clock(2950.6);
    assert!(
        ((mcu_main.print_time_to_clock(stale_pt) as u32)
            .wrapping_sub(fake_main.current_clock32()) as i32)
            < 0,
        "stale pre-idle print_time must wrap into the 32-bit signed past"
    );

    // 1. Post-`M84` long-idle `G1`: `!PA9` `queue_digital_out` AND `queue_step` must BOTH have
    //    32-bit clocks strictly `>= current_clock`!
    fake_main
        .state
        .digital_out_clocks_by_oid
        .lock()
        .unwrap()
        .clear();
    fake_main
        .state
        .first_step_clocks_by_oid
        .lock()
        .unwrap()
        .clear();

    toolhead
        .process_gcode_block(b"G1 X65 Y50 F6000\n", true)
        .unwrap();
    toolhead.flush_step_generation().unwrap();
    wait_until_pt(toolhead.print_time() + 0.020);

    let dout_g1 = fake_main
        .state
        .digital_out_clocks_by_oid
        .lock()
        .unwrap()
        .clone();
    assert_eq!(
        dout_g1.len(),
        1,
        "expected exactly one shared !PA9 queue_digital_out enable on post-M84 G1"
    );
    let (_, en_clk_g1, en_val_g1, en_now_g1) = dout_g1[0];
    assert_eq!(en_val_g1, 0, "!PA9 active-low enable must drive on_ticks=0");
    assert!(
        (en_clk_g1.wrapping_sub(en_now_g1) as i32) > 0,
        "post-M84 G1 !PA9 queue_digital_out clock must be >= current_clock, delta={}",
        en_clk_g1.wrapping_sub(en_now_g1) as i32
    );
    let steps_g1 = fake_main
        .state
        .first_step_clocks_by_oid
        .lock()
        .unwrap()
        .clone();
    assert!(!steps_g1.is_empty());
    for (oid, step_clk, step_now) in &steps_g1 {
        assert!(
            (step_clk.wrapping_sub(*step_now) as i32) >= 0,
            "post-M84 G1 stepper oid={oid} clock in past: delta={}",
            step_clk.wrapping_sub(*step_now) as i32
        );
        assert!(
            (step_clk.wrapping_sub(en_clk_g1) as i32) >= 0,
            "post-M84 G1 stepper oid={oid} stepped before !PA9 enable!"
        );
    }

    // 2. Post-`M84` long-idle `home_move`: disable motors again, advance another `+2950.6s`
    //    (`82.439` wraps), and verify `home_move` ALSO enables `!PA9` & steps strictly `>= current_clock`!
    let off_pt2 = toolhead.get_last_move_time().unwrap();
    toolhead.stepper_enable.motor_off(off_pt2).unwrap();
    wait_until_pt(off_pt2 + 0.020);
    advance_idle_clock(2950.6);
    fake_main
        .state
        .digital_out_clocks_by_oid
        .lock()
        .unwrap()
        .clear();
    fake_main
        .state
        .first_step_clocks_by_oid
        .lock()
        .unwrap()
        .clear();
    fake_main
        .state
        .auto_trigger_endstop_after_steps
        .store(200, Ordering::Release);

    let h_res = endstop_x
        .home_move(
            &mut toolhead,
            [0.0, 50.0, 0.0, 0.0],
            80.0,
            0.000_015,
            4,
            0.000_100,
        )
        .unwrap();
    assert!(h_res.triggered);

    let dout_home = fake_main
        .state
        .digital_out_clocks_by_oid
        .lock()
        .unwrap()
        .clone();
    assert_eq!(
        dout_home.len(),
        1,
        "expected shared !PA9 queue_digital_out enable on post-M84 home_move"
    );
    let (_, en_clk_h, en_val_h, en_now_h) = dout_home[0];
    assert_eq!(en_val_h, 0);
    assert!(
        (en_clk_h.wrapping_sub(en_now_h) as i32) > 0,
        "post-M84 home_move !PA9 queue_digital_out clock must be >= current_clock, delta={}",
        en_clk_h.wrapping_sub(en_now_h) as i32
    );
    let steps_home = fake_main
        .state
        .first_step_clocks_by_oid
        .lock()
        .unwrap()
        .clone();
    assert!(!steps_home.is_empty());
    for (oid, step_clk, step_now) in &steps_home {
        assert!(
            (step_clk.wrapping_sub(*step_now) as i32) >= 0,
            "post-M84 home_move stepper oid={oid} clock in past!"
        );
        assert!(
            (step_clk.wrapping_sub(en_clk_h) as i32) > 0,
            "post-M84 home_move stepper oid={oid} must step after !PA9 enable!"
        );
    }
}

#[test]
fn test_wave3f_d_firmware_shutdown_aborts_home_move_under_200ms_and_finalize_elicits_exact_reason()
{
    // Part 1: Mid-`home_move` async `shutdown` frame (`"Stepper too far in past"`) must abort
    // in `< 200 ms` with `McuError::FirmwareShutdown` (NOT a multi-second `trsync_state` timeout!).
    let fake_main = RunningFakeMcu::spawn("gd32f303xe", 120_000_000.0);
    let mut registry = McuRegistry::new();
    let main_cs = McuClockSync::Primary(Arc::clone(registry.primary_clocksync()));
    let mcu_main = Mcu::with_fast_timeouts(
        "mcu",
        McuTransport::RawFd {
            fd: fake_main.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        main_cs,
        Duration::from_millis(2),
        Duration::from_secs(3),
    )
    .unwrap();
    registry.insert_mcu(Arc::clone(&mcu_main));
    registry.connect_all_identify().unwrap();

    let mut toolhead = Toolhead::new(Arc::clone(&mcu_main), ToolheadConfig::default()).unwrap();
    let sx = make_stepper_cfg("stepper_x", "PB8", "!PB7", 40.0, -10.0, 352.5, 0.0);
    toolhead
        .add_kinematic_stepper(
            &sx,
            Arc::clone(&mcu_main),
            None,
            StepperKinSpec::Cartesian(b'x'),
        )
        .unwrap();
    let endstop_pin = PinParams::parse("PA5", true, true).unwrap();
    let endstop_x =
        HomingEndstop::new("endstop_x", Arc::clone(&mcu_main), &endstop_pin, &[]).unwrap();

    registry.finalize_all(false).unwrap();
    toolhead.bind_mcu_queues().unwrap();
    toolhead
        .set_position([350.0, 0.0, 0.0, 0.0], "xyz")
        .unwrap();

    // Do NOT auto-trigger the endstop: without shutdown abort, this 350 mm @ 50 mm/s move + 3s
    // `command_timeout` would take > 7.0 seconds!
    fake_main
        .state
        .auto_trigger_endstop_after_steps
        .store(0, Ordering::Release);

    let shutdown_injected_at: Mutex<Option<Instant>> = Mutex::new(None);
    thread::scope(|s| {
        s.spawn(|| {
            thread::sleep(Duration::from_millis(45));
            *shutdown_injected_at.lock().unwrap() = Some(Instant::now());
            fake_main.trigger_firmware_shutdown("Stepper too far in past");
        });

        let err = endstop_x
            .home_move(
                &mut toolhead,
                [0.0, 0.0, 0.0, 0.0],
                50.0,
                0.000_015,
                4,
                0.000_100,
            )
            .expect_err("firmware shutdown during home_move must abort immediately");
        let abort_latency = shutdown_injected_at
            .lock()
            .unwrap()
            .expect("shutdown must have been injected")
            .elapsed();

        match err {
            McuError::FirmwareShutdown { mcu, reason } => {
                assert_eq!(mcu, "mcu");
                assert_eq!(reason, "Stepper too far in past");
            }
            other => panic!("expected McuError::FirmwareShutdown, got {other:?}"),
        }
        assert!(
            abort_latency < Duration::from_millis(200),
            "home_move must abort in < 200 ms on firmware shutdown, took {abort_latency:?}"
        );
    });

    // Part 2: Connecting a fresh `Mcu` to an ALREADY-`is_shutdown=1` MCU (`get_config` reports
    // `is_shutdown=1` without having sent an async `shutdown` frame on the new session) must
    // elicit `is_shutdown static_string_id=28` (`"Stepper too far in past"`) during `finalize_configuration`!
    let fake_already_shut = RunningFakeMcu::spawn("gd32f303xe", 120_000_000.0);
    fake_already_shut
        .state
        .is_config
        .store(true, Ordering::Release);
    fake_already_shut
        .state
        .is_shutdown
        .store(true, Ordering::Release);
    *fake_already_shut.state.shutdown_reason.lock().unwrap() =
        "Stepper too far in past".to_string();

    let mut reg2 = McuRegistry::new();
    let cs2 = McuClockSync::Primary(Arc::clone(reg2.primary_clocksync()));
    let mcu2 = Mcu::with_fast_timeouts(
        "mcu",
        McuTransport::RawFd {
            fd: fake_already_shut.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        cs2,
        Duration::from_millis(2),
        Duration::from_millis(500),
    )
    .unwrap();
    reg2.insert_mcu(Arc::clone(&mcu2));
    reg2.connect_all_identify().unwrap();
    assert!(
        mcu2.shutdown_reason().is_none(),
        "HF_IN_SHUTDOWN bootstrap commands (identify/get_uptime/get_clock) do not emit is_shutdown"
    );

    let fin_err = mcu2
        .finalize_configuration(false)
        .expect_err("already-shutdown MCU must fail finalize_configuration");
    match fin_err {
        McuError::FirmwareShutdown { mcu, reason } => {
            assert_eq!(mcu, "mcu");
            assert_eq!(
                reason, "Stepper too far in past",
                "finalize_configuration must elicit exact static_string_id instead of generic fallback"
            );
        }
        other => panic!("expected FirmwareShutdown with exact reason, got {other:?}"),
    }
    assert_eq!(
        mcu2.shutdown_reason().as_deref(),
        Some("Stepper too far in past")
    );
}

#[test]
fn test_wave3h_dynamic_endstop_rest_ticks_trapezoidal_drip_jerk_zero_and_restore() {
    let fake_main = RunningFakeMcu::spawn("gd32f303xe", 120_000_000.0);
    let mut registry = McuRegistry::new();
    let main_cs = McuClockSync::Primary(Arc::clone(registry.primary_clocksync()));
    let mcu_main = Mcu::with_fast_timeouts(
        "mcu",
        McuTransport::RawFd {
            fd: fake_main.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        main_cs,
        Duration::from_millis(2),
        Duration::from_secs(2),
    )
    .unwrap();
    registry.insert_mcu(Arc::clone(&mcu_main));
    registry.connect_all_identify().unwrap();

    let mut th_cfg = ToolheadConfig::default();
    th_cfg.max_accel = 30_000.0;
    th_cfg.max_jerk = 7_500_000.0;
    let mut toolhead = Toolhead::new(Arc::clone(&mcu_main), th_cfg).unwrap();
    let shared_en = PinParams::parse("!PA9", true, false).unwrap();

    // Exact K2 Plus CoreXY steppers (`rotation_distance = 40.0`, `16 * 200 = 3200` => `step_dist = 0.0125 mm`)
    // plus Z stepper (`rotation_distance = 8.0`, `3200` => `step_dist = 0.0025 mm`)
    let sx = make_stepper_cfg("stepper_x", "PB8", "!PB7", 40.0, -10.0, 352.5, 352.5);
    let sy = make_stepper_cfg("stepper_y", "PB10", "PB9", 40.0, -6.2, 400.0, -6.2);
    let sz = make_stepper_cfg("stepper_z", "PB6", "PB5", 8.0, -10.0, 360.0, 0.0);
    toolhead
        .add_kinematic_stepper(
            &sx,
            Arc::clone(&mcu_main),
            Some((Arc::clone(&mcu_main), shared_en.clone())),
            StepperKinSpec::CoreXY(b'+'),
        )
        .unwrap();
    toolhead
        .add_kinematic_stepper(
            &sy,
            Arc::clone(&mcu_main),
            Some((Arc::clone(&mcu_main), shared_en.clone())),
            StepperKinSpec::CoreXY(b'-'),
        )
        .unwrap();
    toolhead
        .add_kinematic_stepper(
            &sz,
            Arc::clone(&mcu_main),
            Some((Arc::clone(&mcu_main), shared_en)),
            StepperKinSpec::Cartesian(b'z'),
        )
        .unwrap();

    let endstop_pin = PinParams::parse("PB12", true, false).unwrap();
    let endstop_y =
        HomingEndstop::new("endstop_y", Arc::clone(&mcu_main), &endstop_pin, &[]).unwrap();

    registry.finalize_all(false).unwrap();
    toolhead.bind_mcu_queues().unwrap();
    toolhead
        .set_position([0.0, 50.0, 10.0, 0.0], "xyz")
        .unwrap();

    // Mirror `[homing_override]`'s `M204 S500` (`SET_VELOCITY_LIMIT ACCEL=500 JERK=7500000`) so
    // `K2FastSyncState` has active `th_max_velocity`, `th_max_accel`, AND `th_max_jerk = 7_500_000.0`!
    toolhead
        .process_gcode_block(b"M204 S500\nSET_VELOCITY_LIMIT JERK=7500000\n", true)
        .unwrap();
    assert!((toolhead.cfg.max_jerk - 7_500_000.0).abs() < 1e-6);
    assert!((toolhead.get_engine_state().th_max_jerk - 7_500_000.0).abs() < 1e-6);

    // Verify `calc_endstop_rate` directly against `homing.py:55-66`
    let rate_100 = endstop_y.calc_endstop_rate(&toolhead, [0.0, -6.2, 10.0, 0.0], 100.0);
    let rate_50 = endstop_y.calc_endstop_rate(&toolhead, [0.0, -6.2, 10.0, 0.0], 50.0);
    let rate_zero_move = endstop_y.calc_endstop_rate(&toolhead, [0.0, 50.0, 10.0, 0.0], 100.0);
    assert!(
        (rate_100 - 0.000_125).abs() < 1e-12,
        "100 mm/s on 0.0125 mm step_dist must yield 125 us, got {rate_100}"
    );
    assert!(
        (rate_50 - 0.000_250).abs() < 1e-12,
        "50 mm/s on 0.0125 mm step_dist must yield 250 us, got {rate_50}"
    );
    assert!((rate_zero_move - 0.001).abs() < 1e-12);

    let extract_rest_ticks = |cmds: &[String]| -> (u32, u32, u32) {
        let arm_line = cmds
            .iter()
            .rfind(|c| c.starts_with("endstop_home ") && !c.contains(" clock=0 "))
            .expect("must emit armed endstop_home command");
        let st: u32 = arm_line
            .split_whitespace()
            .find_map(|t| t.strip_prefix("sample_ticks="))
            .unwrap()
            .parse()
            .unwrap();
        let sc: u32 = arm_line
            .split_whitespace()
            .find_map(|t| t.strip_prefix("sample_count="))
            .unwrap()
            .parse()
            .unwrap();
        let rt: u32 = arm_line
            .split_whitespace()
            .find_map(|t| t.strip_prefix("rest_ticks="))
            .unwrap()
            .parse()
            .unwrap();
        (st, sc, rt)
    };

    // 1. Pass 1 (`100 mm/s`): `endstop_home` MUST receive `rest_ticks = 15000` (`125 us` @ 120 MHz),
    //    `max_jerk` MUST be `0.0` during `home_move`, and `7_500_000.0` MUST be restored afterward!
    fake_main.state.received_cmds.lock().unwrap().clear();
    fake_main
        .state
        .auto_trigger_endstop_after_steps
        .store(400, Ordering::Release);
    let p1 = endstop_y
        .home_move(
            &mut toolhead,
            [0.0, -6.2, 10.0, 0.0],
            100.0,
            ENDSTOP_SAMPLE_TIME,
            ENDSTOP_SAMPLE_COUNT,
            0.0,
        )
        .unwrap();
    assert!(p1.triggered);
    let (st1, sc1, rt1) = extract_rest_ticks(&fake_main.state.received_cmds.lock().unwrap());
    assert_eq!(st1, 1800, "ENDSTOP_SAMPLE_TIME 15 us @ 120 MHz == 1800 ticks");
    assert_eq!(sc1, 4, "ENDSTOP_SAMPLE_COUNT == 4");
    assert_eq!(
        rt1, 15_000,
        "Pass 1 @ 100 mm/s on CoreXY step_dist=0.0125 must emit rest_ticks=15000"
    );
    assert_eq!(
        toolhead.last_drip_max_jerk, 0.0,
        "drip move must force max_jerk == 0.0 during home_move"
    );
    assert!((toolhead.cfg.max_jerk - 7_500_000.0).abs() < 1e-6);
    assert!((toolhead.get_engine_state().th_max_jerk - 7_500_000.0).abs() < 1e-6);

    // 2. Pass 2 (`+13.8 -> -6.2` = `20 mm` @ `50 mm/s`): `endstop_home` MUST receive
    //    `rest_ticks = 30000` (`250 us` @ 120 MHz), even if a caller passes `0.0005`!
    toolhead
        .set_position([0.0, 13.8, 10.0, 0.0], "xyz")
        .unwrap();
    fake_main.state.received_cmds.lock().unwrap().clear();
    fake_main
        .state
        .auto_trigger_endstop_after_steps
        .store(300, Ordering::Release);
    let p2 = endstop_y
        .home_move(
            &mut toolhead,
            [0.0, -6.2, 10.0, 0.0],
            50.0,
            ENDSTOP_SAMPLE_TIME,
            ENDSTOP_SAMPLE_COUNT,
            0.0005,
        )
        .unwrap();
    assert!(p2.triggered);
    let (_, _, rt2) = extract_rest_ticks(&fake_main.state.received_cmds.lock().unwrap());
    assert_eq!(
        rt2, 30_000,
        "Pass 2 @ 50 mm/s on CoreXY step_dist=0.0125 must emit rest_ticks=30000"
    );
    assert_eq!(toolhead.last_drip_max_jerk, 0.0);
    assert!((toolhead.cfg.max_jerk - 7_500_000.0).abs() < 1e-6);
    assert!((toolhead.get_engine_state().th_max_jerk - 7_500_000.0).abs() < 1e-6);

    // 3. Also verify `max_jerk` is restored via RAII `Drop` when `home_move` errors mid-move!
    toolhead
        .set_position([0.0, 200.0, 10.0, 0.0], "xyz")
        .unwrap();
    fake_main
        .state
        .auto_trigger_endstop_after_steps
        .store(0, Ordering::Release);
    thread::scope(|s| {
        s.spawn(|| {
            thread::sleep(Duration::from_millis(30));
            fake_main.trigger_firmware_shutdown("Stepper too far in past");
        });
        let err = endstop_y
            .home_move(
                &mut toolhead,
                [0.0, 0.0, 10.0, 0.0],
                50.0,
                ENDSTOP_SAMPLE_TIME,
                ENDSTOP_SAMPLE_COUNT,
                0.0,
            )
            .expect_err("mid-homing shutdown must return Err");
        assert!(matches!(err, McuError::FirmwareShutdown { .. }));
    });
    assert_eq!(toolhead.last_drip_max_jerk, 0.0);
    assert!(
        (toolhead.cfg.max_jerk - 7_500_000.0).abs() < 1e-6,
        "cfg.max_jerk must be restored on Err"
    );
    assert!(
        (toolhead.get_engine_state().th_max_jerk - 7_500_000.0).abs() < 1e-6,
        "state.th_max_jerk must be restored on Err"
    );
}

#[test]
fn test_wave3h_slow_1mm_s_probe_travel_exceeding_2s_succeeds_without_timeout() {
    let fake_main = RunningFakeMcu::spawn("gd32f303xe", 120_000_000.0);
    let mut registry = McuRegistry::new();
    let main_cs = McuClockSync::Primary(Arc::clone(registry.primary_clocksync()));
    let mcu_main = Mcu::with_fast_timeouts(
        "mcu",
        McuTransport::RawFd {
            fd: fake_main.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        main_cs,
        Duration::from_millis(2),
        Duration::from_secs(2),
    )
    .unwrap();
    registry.insert_mcu(Arc::clone(&mcu_main));
    registry.connect_all_identify().unwrap();

    let mut toolhead = Toolhead::new(Arc::clone(&mcu_main), ToolheadConfig::default()).unwrap();
    // `rotation_distance = 8.0`, `3200` microsteps/rot => `step_dist = 0.0025 mm` (`400` steps/mm)
    let sz = make_stepper_cfg("stepper_z", "PB6", "PB5", 8.0, -10.0, 360.0, 0.0);
    toolhead
        .add_kinematic_stepper(
            &sz,
            Arc::clone(&mcu_main),
            None,
            StepperKinSpec::Cartesian(b'z'),
        )
        .unwrap();
    let probe_pin = PinParams::parse("PA5", true, true).unwrap();
    let endstop_z =
        HomingEndstop::new("probe_z", Arc::clone(&mcu_main), &probe_pin, &[]).unwrap();

    registry.finalize_all(false).unwrap();
    toolhead.bind_mcu_queues().unwrap();
    toolhead
        .set_position([0.0, 0.0, 2.30, 0.0], "xyz")
        .unwrap();

    // Travel `2.20 mm` (`880` steps @ `0.0025 mm/step`) at `PROBE_SPEED = 1.0 mm/s` => `2.20s`
    // physical travel (> 2.0s!), plus full target `[0, 0, 0]` (`2.30s` `move_end_pt`).
    fake_main.state.received_cmds.lock().unwrap().clear();
    fake_main
        .state
        .auto_trigger_endstop_after_steps
        .store(880, Ordering::Release);

    let started = Instant::now();
    let res = endstop_z
        .home_move(
            &mut toolhead,
            [0.0, 0.0, 0.0, 0.0],
            1.0,
            ENDSTOP_SAMPLE_TIME,
            ENDSTOP_SAMPLE_COUNT,
            0.0,
        )
        .expect("slow 1 mm/s probe travel > 2s must succeed without hitting a 2s timeout");
    assert!(res.triggered);
    assert!(
        started.elapsed() >= Duration::from_millis(2100),
        "physical 2.20 mm @ 1.0 mm/s probe must run > 2.1s, elapsed={:?}",
        started.elapsed()
    );
    assert!(
        (res.trigger_pos[2] - 0.10).abs() < 0.01,
        "expected trigger_pos Z ~= 0.10 mm after 880 steps (2.20 mm), got {:?}",
        res.trigger_pos
    );

    // Also verify untriggered full-travel probe > 2.1s completes `wait_end` cleanly without timeout!
    toolhead
        .set_position([0.0, 0.0, 2.15, 0.0], "xyz")
        .unwrap();
    fake_main
        .state
        .auto_trigger_endstop_after_steps
        .store(0, Ordering::Release);
    let untrig = endstop_z
        .home_move(
            &mut toolhead,
            [0.0, 0.0, 0.0, 0.0],
            1.0,
            ENDSTOP_SAMPLE_TIME,
            ENDSTOP_SAMPLE_COUNT,
            0.0,
        )
        .expect("untriggered 2.15s wait_end probe must complete cleanly without timeout");
    assert!(!untrig.triggered);
}

#[test]
fn test_wave3i_m204_s500_sync_engine_config_200ms_ramp_and_m204_s30000_7seg_cubic_scurve() {
    let fake_main = RunningFakeMcu::spawn("gd32f303xe", 120_000_000.0);
    let mut registry = McuRegistry::new();
    let main_cs = McuClockSync::Primary(Arc::clone(registry.primary_clocksync()));
    let mcu_main = Mcu::with_fast_timeouts(
        "mcu",
        McuTransport::RawFd {
            fd: fake_main.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        main_cs,
        Duration::from_millis(2),
        Duration::from_secs(2),
    )
    .unwrap();
    registry.insert_mcu(Arc::clone(&mcu_main));
    registry.connect_all_identify().unwrap();

    let mut th_cfg = ToolheadConfig::default();
    th_cfg.max_velocity = 800.0;
    th_cfg.max_accel = 30_000.0;
    th_cfg.max_jerk = 7_500_000.0;
    let mut toolhead = Toolhead::new(Arc::clone(&mcu_main), th_cfg).unwrap();
    let shared_en = PinParams::parse("!PA9", true, false).unwrap();
    let sx = make_stepper_cfg("stepper_x", "PB8", "!PB7", 40.0, -10.0, 352.5, 352.5);
    let sy = make_stepper_cfg("stepper_y", "PB10", "PB9", 40.0, -6.2, 400.0, -6.2);
    let sz = make_stepper_cfg("stepper_z", "PB6", "PB5", 8.0, -10.0, 360.0, 0.0);
    toolhead
        .add_kinematic_stepper(
            &sx,
            Arc::clone(&mcu_main),
            Some((Arc::clone(&mcu_main), shared_en.clone())),
            StepperKinSpec::CoreXY(b'+'),
        )
        .unwrap();
    toolhead
        .add_kinematic_stepper(
            &sy,
            Arc::clone(&mcu_main),
            Some((Arc::clone(&mcu_main), shared_en.clone())),
            StepperKinSpec::CoreXY(b'-'),
        )
        .unwrap();
    toolhead
        .add_kinematic_stepper(
            &sz,
            Arc::clone(&mcu_main),
            Some((Arc::clone(&mcu_main), shared_en)),
            StepperKinSpec::Cartesian(b'z'),
        )
        .unwrap();

    let endstop_pin = PinParams::parse("PB12", true, false).unwrap();
    let endstop_y =
        HomingEndstop::new("endstop_y", Arc::clone(&mcu_main), &endstop_pin, &[]).unwrap();

    registry.finalize_all(false).unwrap();
    toolhead.bind_mcu_queues().unwrap();
    toolhead
        .set_position([175.0, 200.0, 10.0, 0.0], "xyz")
        .unwrap();

    // 1. Immediately after `bind_mcu_queues()`, BOTH `ToolheadConfig` and `K2FastSyncState` MUST
    //    have `max_accel == 30_000.0` AND `max_jerk == 7_500_000.0`!
    let boot_st = toolhead.get_engine_state();
    assert!((boot_st.th_max_velocity - 800.0).abs() < 1e-6);
    assert!((boot_st.th_max_accel - 30_000.0).abs() < 1e-6);
    assert!(
        (boot_st.th_max_jerk - 7_500_000.0).abs() < 1e-6,
        "bind_mcu_queues must seed th_max_jerk = 7_500_000.0, got {}",
        boot_st.th_max_jerk
    );

    // 2. Emulate `[homing_override]`'s `M204 S500` (`th.cfg.max_accel = 500.0; th.sync_engine_config();`)
    //    and run a `100 mm/s` `home_move`: the emitted `TrapQ` ramp MUST be `accel_t == 0.200s`
    //    (`500 mm/s^2`, `c2 == 250.0`, `c3 == 0.0`), NEVER `0.00333s` (`30,000 mm/s^2`)!
    toolhead.cfg.max_accel = 500.0;
    toolhead.sync_engine_config();
    assert!((toolhead.get_engine_state().th_max_accel - 500.0).abs() < 1e-6);

    fake_main
        .state
        .auto_trigger_endstop_after_steps
        .store(400, Ordering::Release);
    toolhead.start_recording_xyz_trapq_segs();
    let h_res = endstop_y
        .home_move(
            &mut toolhead,
            [175.0, -6.2, 10.0, 0.0],
            100.0,
            ENDSTOP_SAMPLE_TIME,
            ENDSTOP_SAMPLE_COUNT,
            0.0,
        )
        .unwrap();
    let home_segs = toolhead.take_recorded_xyz_trapq_segs();
    assert!(h_res.triggered);
    assert_eq!(
        home_segs.len(),
        3,
        "trapezoidal drip move (max_jerk=0) must emit exactly 3 TrapQ segments [accel, cruise, decel], got {}",
        home_segs.len()
    );
    assert!(
        (home_segs[0].move_t - 0.200).abs() < 1e-9,
        "M204 S500 @ 100 mm/s accel ramp move_t must be 0.200s (not 0.00333s @ 30,000 mm/s^2!), got {}",
        home_segs[0].move_t
    );
    assert!(
        (home_segs[0].c2 - 250.0).abs() < 1e-9,
        "c2 (0.5 * accel) must be 250.0 (500 mm/s^2), got {}",
        home_segs[0].c2
    );
    assert_eq!(home_segs[0].c3, 0.0);
    assert!((home_segs[1].c1 - 100.0).abs() < 1e-9);
    assert_eq!(home_segs[1].c2, 0.0);
    assert_eq!(home_segs[1].c3, 0.0);
    assert!((home_segs[2].move_t - 0.200).abs() < 1e-9);
    assert!((home_segs[2].c2 - (-250.0)).abs() < 1e-9);
    assert_eq!(home_segs[2].c3, 0.0);

    // 3. Restore `M204 S30000` (`th.cfg.max_accel = 30_000.0; th.sync_engine_config();`) and verify
    //    a `G1` CoreXY travel move emits 7-segment cubic S-curve `MoveSeg`s (`c3 != 0.0`,
    //    `max_jerk == 7_500_000.0` => `|c3| == 1_250_000.0`)!
    toolhead.cfg.max_accel = 30_000.0;
    toolhead.sync_engine_config();
    let restored_st = toolhead.get_engine_state();
    assert!((restored_st.th_max_accel - 30_000.0).abs() < 1e-6);
    assert!((restored_st.th_max_jerk - 7_500_000.0).abs() < 1e-6);

    toolhead
        .set_position([50.0, 50.0, 10.0, 0.0], "xyz")
        .unwrap();
    toolhead.start_recording_xyz_trapq_segs();
    toolhead
        .process_gcode_block(b"G1 X250 Y250 F30000\n", true)
        .unwrap();
    toolhead.flush_step_generation().unwrap();
    let travel_segs = toolhead.take_recorded_xyz_trapq_segs();
    assert_eq!(
        travel_segs.len(),
        7,
        "500 mm/s CoreXY travel @ 30,000 mm/s^2 & max_jerk=7,500,000 must emit 7-segment S-curve, got {}",
        travel_segs.len()
    );
    let cubic_segs: Vec<_> = travel_segs.iter().filter(|s| s.c3.abs() > 1.0).collect();
    assert_eq!(
        cubic_segs.len(),
        4,
        "7-segment S-curve must have 4 cubic jerk segments (+J, -J, -J, +J), got {travel_segs:?}"
    );
    assert!(
        (travel_segs[0].c3 - (7_500_000.0 / 6.0)).abs() < 1.0,
        "expected c3 = J/6 = 1,250,000.0, got {}",
        travel_segs[0].c3
    );

    // 4. Also verify inline `M204 S1200` inside `process_gcode_block` mirrors back to `toolhead.cfg`
    //    so a subsequent `set_position` (`G92`) never reverts `th_max_accel` back to `30,000`!
    toolhead
        .process_gcode_block(b"M204 S1200\n", true)
        .unwrap();
    assert!((toolhead.cfg.max_accel - 1200.0).abs() < 1e-6);
    toolhead
        .set_position([250.0, 250.0, 10.0, 0.0], "xyz")
        .unwrap();
    assert!((toolhead.get_engine_state().th_max_accel - 1200.0).abs() < 1e-6);
}

#[test]
fn test_layer1_low_accel_bed_mesh_scurve_with_input_shaper_no_stepcompress_invalid_sequence() {
    // Regression test for live K2 Plus Layer-1 crash (`Body1_PLA_2m59s.gcode`):
    // `ACCEL=500`, `SCV=9`, `max_jerk=7_500_000`, `3hump_ei @ 84.8 Hz` (X) + `mzv @ 40.2 Hz` (Y),
    // and 9x9 bicubic `bed_mesh` splitting `(160, -1) -> (117.537, 185.493)` into 7 sub-moves.
    // Previously `solve_tau_at_dist` stalled on a sub-ULP `1e-15` tolerance at the 25 mm split,
    // leaving a 0.178 mm seam discontinuity that caused `stepcompress o=.. i=0 c=4 a=0: Invalid sequence`.
    let fake_main = RunningFakeMcu::spawn("gd32f303xe", 120_000_000.0);
    let fake_nozzle = RunningFakeMcu::spawn("gd32f303xb", 120_000_000.0);
    let mut registry = McuRegistry::new();
    let main_cs = McuClockSync::Primary(Arc::clone(registry.primary_clocksync()));
    let noz_cs = McuClockSync::new_secondary(Arc::clone(registry.primary_clocksync()));
    let mcu_main = Mcu::with_fast_timeouts(
        "mcu",
        McuTransport::RawFd {
            fd: fake_main.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        main_cs,
        Duration::from_millis(2),
        Duration::from_secs(2),
    )
    .unwrap();
    let mcu_nozzle = Mcu::with_fast_timeouts(
        "nozzle_mcu",
        McuTransport::RawFd {
            fd: fake_nozzle.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        noz_cs,
        Duration::from_millis(2),
        Duration::from_secs(2),
    )
    .unwrap();
    registry.insert_mcu(Arc::clone(&mcu_main));
    registry.insert_mcu(Arc::clone(&mcu_nozzle));
    registry.connect_all_identify().unwrap();

    let mut th_cfg = ToolheadConfig::default();
    th_cfg.max_velocity = 800.0;
    th_cfg.max_accel = 30_000.0;
    th_cfg.minimum_cruise_ratio = 0.0;
    th_cfg.square_corner_velocity = 10.0;
    th_cfg.max_z_velocity = 30.0;
    th_cfg.max_z_accel = 1000.0;
    th_cfg.max_jerk = 7_500_000.0;
    let mut th = Toolhead::new(Arc::clone(&mcu_main), th_cfg).unwrap();
    let shared_en = PinParams::parse("!PA9", true, false).unwrap();
    let sx = make_stepper_cfg("stepper_x", "PB8", "!PB7", 40.0, -10.0, 352.5, 352.5);
    let sy = make_stepper_cfg("stepper_y", "PB10", "PB9", 40.0, -6.2, 400.0, -6.2);
    let sz = make_stepper_cfg("stepper_z", "PB6", "PB5", 8.0, -10.0, 360.0, 0.0);
    let sz1 = make_stepper_cfg("stepper_z1", "PB15", "PA1", 8.0, -10.0, 360.0, 0.0);
    let se = make_stepper_cfg("extruder", "nozzle_mcu:PB5", "!nozzle_mcu:PB4", 6.9, -1000.0, 1000.0, 0.0);
    let noz_en = PinParams::parse("!nozzle_mcu:PB2", true, false).unwrap();
    th.add_kinematic_stepper(&sx, Arc::clone(&mcu_main), Some((Arc::clone(&mcu_main), shared_en.clone())), StepperKinSpec::CoreXY(b'+')).unwrap();
    th.add_kinematic_stepper(&sy, Arc::clone(&mcu_main), Some((Arc::clone(&mcu_main), shared_en.clone())), StepperKinSpec::CoreXY(b'-')).unwrap();
    th.add_kinematic_stepper(&sz, Arc::clone(&mcu_main), Some((Arc::clone(&mcu_main), shared_en.clone())), StepperKinSpec::Cartesian(b'z')).unwrap();
    th.add_kinematic_stepper(&sz1, Arc::clone(&mcu_main), Some((Arc::clone(&mcu_main), shared_en)), StepperKinSpec::Cartesian(b'z')).unwrap();
    let mut ec = ExtruderKinConfig::default();
    ec.nozzle_diameter = 0.8;
    ec.max_extrude_cross_section = 100.0;
    ec.max_extrude_only_distance = 1000.0;
    ec.max_flow = 29.6;
    th.setup_extruder(&se, ec, Arc::clone(&mcu_nozzle), Some((Arc::clone(&mcu_nozzle), noz_en))).unwrap();

    registry.finalize_all(false).unwrap();
    th.bind_mcu_queues().unwrap();
    th.set_position([160.0, -1.0, 1.0, 0.0], "xyz").unwrap();
    th.set_input_shaper(InputShaperConfig {
        x: AxisShaperParams { shaper_type: ShaperType::ThreeHumpEi, freq: 84.8, damping_ratio: 0.1 },
        y: AxisShaperParams { shaper_type: ShaperType::Mzv, freq: 40.2, damping_ratio: 0.1 },
    })
    .unwrap();
    th.load_bed_mesh_profile(BedMeshProfile {
        name: "default".into(),
        probed_matrix: vec![
            -0.094338, -0.021838, 0.043162, 0.053162, 0.053162, -0.006838, -0.111838, -0.226838, -0.304338,
            -0.171838, -0.071838, -0.081838, -0.029338, 0.005662, -0.061838, -0.209338, -0.251838, -0.419338,
            -0.269338, -0.176838, -0.061838, -0.061838, -0.021838, -0.061838, -0.164338, -0.259338, -0.409338,
            -0.336838, -0.166838, -0.124338, -0.084338, 0.013162, -0.009338, -0.121838, -0.269338, -0.394338,
            -0.381838, -0.229338, -0.126838, -0.024338, 0.018162, -0.046838, -0.161838, -0.244338, -0.376838,
            -0.384338, -0.229338, -0.089338, -0.016838, 0.053162, -0.019338, -0.074338, -0.219338, -0.356838,
            -0.341838, -0.221838, -0.084338, 0.035662, 0.088162, 0.028162, -0.089338, -0.176838, -0.269338,
            -0.306838, -0.151838, -0.074338, 0.020662, 0.033162, 0.055662, -0.021838, -0.106838, -0.246838,
            -0.256838, -0.126838, -0.019338, 0.090662, 0.140662, 0.153162, 0.010662, -0.081838, -0.194338,
        ],
        x_count: 9,
        y_count: 9,
        mesh_x_min: 5.0,
        mesh_x_max: 345.0,
        mesh_y_min: 5.0,
        mesh_y_max: 345.0,
        x_pps: 2,
        y_pps: 2,
        algo: MeshAlgorithm::Bicubic,
        tension: 0.2,
    })
    .unwrap();
    th.set_pressure_advance_nl(0.0202, 0.060, 0.894, 1.996).unwrap();
    th.set_flow_droop(0.0001600).unwrap();

    // Exact Layer-1 move sequence right after prime line + M400 + T0:
    th.cfg.max_accel = 2000.0;
    th.sync_engine_config();
    let mut e = -0.5;
    th.move_gcode_to([160.0, -1.0, 1.0, e], 40.0).unwrap();

    th.cfg.max_accel = 500.0;
    th.cfg.square_corner_velocity = 9.0;
    th.sync_engine_config();

    let moves: &[([f64; 3], f64, f64)] = &[
        ([160.0, -1.0, 0.8], 0.0, 500.0),
        ([117.537, 185.493, 0.8], 0.0, 500.0),
        ([117.537, 185.493, 0.4], 0.0, 500.0),
        ([117.537, 185.493, 0.4], 0.5, 40.0),
        ([117.537, 164.507, 0.4], 2.43415, 40.0),
        ([160.423, 167.326, 0.4], 4.98497, 40.0),
        ([162.19, 167.774, 0.4], 0.21139, 40.0),
    ];
    for &(xyz, de, spd) in moves {
        e += de;
        th.move_gcode_to([xyz[0], xyz[1], xyz[2], e], spd)
            .expect("mesh-split S-curve travel with Input Shaper must not trigger stepcompress error");
    }
    th.note_lookahead_step_generation(false)
        .expect("streaming step generation must succeed");
    th.flush_step_generation()
        .expect("final step generation flush must succeed");
}

#[test]
fn test_shaper_synced_and_2state_viscoelastic_extruder_pa_g92_nonzero_and_step_conservation() {
    let fake_main = RunningFakeMcu::spawn("gd32f303xe", 120_000_000.0);
    let fake_nozzle = RunningFakeMcu::spawn("gd32f303xb", 120_000_000.0);
    let mut registry = McuRegistry::new();
    let main_cs = McuClockSync::Primary(Arc::clone(registry.primary_clocksync()));
    let noz_cs = McuClockSync::new_secondary(Arc::clone(registry.primary_clocksync()));
    let mcu_main = Mcu::with_fast_timeouts(
        "mcu",
        McuTransport::RawFd {
            fd: fake_main.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        main_cs,
        Duration::from_millis(2),
        Duration::from_secs(2),
    )
    .unwrap();
    let mcu_nozzle = Mcu::with_fast_timeouts(
        "nozzle_mcu",
        McuTransport::RawFd {
            fd: fake_nozzle.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        noz_cs,
        Duration::from_millis(2),
        Duration::from_secs(2),
    )
    .unwrap();
    registry.insert_mcu(Arc::clone(&mcu_main));
    registry.insert_mcu(Arc::clone(&mcu_nozzle));
    registry.connect_all_identify().unwrap();

    let mut th_cfg = ToolheadConfig::default();
    th_cfg.max_velocity = 600.0;
    th_cfg.max_accel = 12_000.0;
    th_cfg.minimum_cruise_ratio = 0.0;
    th_cfg.square_corner_velocity = 8.0;
    th_cfg.max_jerk = 5_000_000.0;
    let mut th = Toolhead::new(Arc::clone(&mcu_main), th_cfg).unwrap();
    let shared_en = PinParams::parse("!PA9", true, false).unwrap();
    let sx = make_stepper_cfg("stepper_x", "PB8", "!PB7", 40.0, -10.0, 352.5, 352.5);
    let sy = make_stepper_cfg("stepper_y", "PB10", "PB9", 40.0, -6.2, 400.0, -6.2);
    let sz = make_stepper_cfg("stepper_z", "PB6", "PB5", 8.0, -10.0, 360.0, 0.0);
    let se = make_stepper_cfg("extruder", "nozzle_mcu:PB5", "!nozzle_mcu:PB4", 6.9, -1000.0, 1000.0, 0.0);
    let noz_en = PinParams::parse("!nozzle_mcu:PB2", true, false).unwrap();
    th.add_kinematic_stepper(&sx, Arc::clone(&mcu_main), Some((Arc::clone(&mcu_main), shared_en.clone())), StepperKinSpec::CoreXY(b'+')).unwrap();
    th.add_kinematic_stepper(&sy, Arc::clone(&mcu_main), Some((Arc::clone(&mcu_main), shared_en.clone())), StepperKinSpec::CoreXY(b'-')).unwrap();
    th.add_kinematic_stepper(&sz, Arc::clone(&mcu_main), Some((Arc::clone(&mcu_main), shared_en)), StepperKinSpec::Cartesian(b'z')).unwrap();
    let mut ec = ExtruderKinConfig::default();
    ec.nozzle_diameter = 0.8;
    th.setup_extruder(&se, ec, Arc::clone(&mcu_nozzle), Some((Arc::clone(&mcu_nozzle), noz_en))).unwrap();

    registry.finalize_all(false).unwrap();
    th.bind_mcu_queues().unwrap();
    th.set_position([100.0, 100.0, 0.4, 0.0], "xyz").unwrap();
    th.set_input_shaper(InputShaperConfig {
        x: AxisShaperParams { shaper_type: ShaperType::ThreeHumpEi, freq: 84.8, damping_ratio: 0.1 },
        y: AxisShaperParams { shaper_type: ShaperType::Mzv, freq: 40.2, damping_ratio: 0.1 },
    })
    .unwrap();
    th.set_pressure_advance_nl(0.028, 0.040, 0.72, 2.0).unwrap();
    th.set_pressure_advance_viscoelastic(true, 0.016, 0.115, 0.28, 0.008)
        .unwrap();

    let step_dist = th.extruder_stepper.as_ref().unwrap().step_dist;
    let start_steps = th.extruder_stepper.as_ref().unwrap().get_mcu_position();

    // Leg 1: +X (`4.0 mm` E) -> +Y (`4.0 mm` E) -> 45-deg diagonal (`4.0 mm` E) = `+12.0 mm` filament
    th.move_gcode_to([160.0, 100.0, 0.4, 4.0], 180.0).unwrap();
    th.move_gcode_to([160.0, 160.0, 0.4, 8.0], 180.0).unwrap();
    th.move_gcode_to([200.0, 200.0, 0.4, 12.0], 180.0).unwrap();
    th.flush_step_generation().unwrap();

    // Non-zero `G92 E50.0` coordinate reset must preserve exact `(E_X, E_Y)` split without any step jump!
    let mid_steps = th.extruder_stepper.as_ref().unwrap().get_mcu_position();
    th.set_position([200.0, 200.0, 0.4, 50.0], "").unwrap();
    assert_eq!(
        th.extruder_stepper.as_ref().unwrap().get_mcu_position(),
        mid_steps,
        "non-zero G92 E50.0 must not shift extruder MCU step position"
    );

    // Leg 2: -X (`+3.0 mm` E) -> -Y (`+3.0 mm` E) -> pure-E retract (`-1.5 mm` E) = `+4.5 mm` filament
    th.move_gcode_to([140.0, 200.0, 0.4, 53.0], 180.0).unwrap();
    th.move_gcode_to([140.0, 140.0, 0.4, 56.0], 180.0).unwrap();
    th.move_gcode_to([140.0, 140.0, 0.4, 54.5], 40.0).unwrap();
    th.flush_step_generation().unwrap();

    let end_steps = th.extruder_stepper.as_ref().unwrap().get_mcu_position();
    let expected_net_steps = (16.5_f64 / step_dist).round() as i64;
    assert_eq!(
        end_steps - start_steps,
        expected_net_steps,
        "expected exact 0-step filament mass conservation across asymmetric Synced PA + 2-state VE + G92 E50.0"
    );
}

fn decode_step_edges_from_mcu_cmds(
    cmds: &[String],
    target_oid: u32,
    invert_dir: bool,
    mcu_hz: f64,
) -> (Option<u64>, Vec<(u64, i64)>) {
    let mut cur_clk64: u64 = 0;
    let mut last_clk32: u32 = 0;
    let mut has_clk = false;
    let mut dir_step: i64 = if invert_dir { 1 } else { -1 };
    let mut first_clk: Option<u64> = None;
    let mut edges: Vec<(u64, i64)> = Vec::new();
    let _ = mcu_hz;

    let unwrap32 = |prev64: u64, prev32: u32, next32: u32| -> (u64, u32) {
        let diff = next32.wrapping_sub(prev32) as i32;
        let next64 = (prev64 as i64 + diff as i64).max(0) as u64;
        (next64, next32)
    };

    for line in cmds {
        if line.starts_with("reset_step_clock ") {
            let mut oid = u32::MAX;
            let mut clk = 0u32;
            for tok in line.split_whitespace().skip(1) {
                if let Some(v) = tok.strip_prefix("oid=") {
                    oid = v.parse().unwrap_or(u32::MAX);
                } else if let Some(v) = tok.strip_prefix("clock=") {
                    clk = v.parse().unwrap_or(0);
                }
            }
            if oid == target_oid {
                if !has_clk {
                    cur_clk64 = clk as u64;
                    last_clk32 = clk;
                    has_clk = true;
                } else {
                    let (c64, c32) = unwrap32(cur_clk64, last_clk32, clk);
                    cur_clk64 = c64;
                    last_clk32 = c32;
                }
            }
        } else if line.starts_with("set_next_step_dir ") {
            let mut oid = u32::MAX;
            let mut d = 0u32;
            for tok in line.split_whitespace().skip(1) {
                if let Some(v) = tok.strip_prefix("oid=") {
                    oid = v.parse().unwrap_or(u32::MAX);
                } else if let Some(v) = tok.strip_prefix("dir=") {
                    d = v.parse().unwrap_or(0);
                }
            }
            if oid == target_oid {
                let raw = if d != 0 { 1 } else { -1 };
                dir_step = if invert_dir { -raw } else { raw };
            }
        } else if line.starts_with("queue_step ") {
            let mut oid = u32::MAX;
            let mut iv = 0u32;
            let mut cnt = 0u32;
            let mut add = 0i32;
            for tok in line.split_whitespace().skip(1) {
                if let Some(v) = tok.strip_prefix("oid=") {
                    oid = v.parse().unwrap_or(u32::MAX);
                } else if let Some(v) = tok.strip_prefix("interval=") {
                    iv = v.parse().unwrap_or(0);
                } else if let Some(v) = tok.strip_prefix("count=") {
                    cnt = v.parse().unwrap_or(0);
                } else if let Some(v) = tok.strip_prefix("add=") {
                    add = v.parse().unwrap_or(0);
                }
            }
            if oid == target_oid && cnt > 0 {
                let mut cur_iv = iv;
                for _ in 0..cnt {
                    let next32 = last_clk32.wrapping_add(cur_iv);
                    if !has_clk {
                        cur_clk64 = next32 as u64;
                        last_clk32 = next32;
                        has_clk = true;
                    } else {
                        let (c64, c32) = unwrap32(cur_clk64, last_clk32, next32);
                        cur_clk64 = c64;
                        last_clk32 = c32;
                    }
                    if first_clk.is_none() {
                        first_clk = Some(cur_clk64);
                    }
                    edges.push((cur_clk64, dir_step));
                    cur_iv = ((cur_iv as i64) + (add as i64)) as u32;
                }
            }
        }
    }
    (first_clk, edges)
}

#[test]
fn test_e2e_k2fast_k2chelper_queue_step_into_28k57_3axis_k2foc_core_sil_twins() {
    use k2foc_core::{BoardSpec, SilServoAxis, INNER_LOOP_DT_S, MCU_SYSCLK_HZ};

    let fake_main = RunningFakeMcu::spawn("gd32f303xe", 120_000_000.0);
    let fake_nozzle = RunningFakeMcu::spawn("gd32f303xb", 120_000_000.0);
    let mut registry = McuRegistry::new();
    let main_cs = McuClockSync::Primary(Arc::clone(registry.primary_clocksync()));
    let noz_cs = McuClockSync::new_secondary(Arc::clone(registry.primary_clocksync()));
    let mcu_main = Mcu::with_fast_timeouts(
        "mcu",
        McuTransport::RawFd {
            fd: fake_main.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        main_cs,
        Duration::from_millis(2),
        Duration::from_secs(2),
    )
    .unwrap();
    let mcu_nozzle = Mcu::with_fast_timeouts(
        "nozzle_mcu",
        McuTransport::RawFd {
            fd: fake_nozzle.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        noz_cs,
        Duration::from_millis(2),
        Duration::from_secs(2),
    )
    .unwrap();
    registry.insert_mcu(Arc::clone(&mcu_main));
    registry.insert_mcu(Arc::clone(&mcu_nozzle));
    registry.connect_all_identify().unwrap();

    let mut th_cfg = ToolheadConfig::default();
    th_cfg.max_velocity = 950.0;
    th_cfg.max_accel = 16_000.0;
    th_cfg.square_corner_velocity = 9.0;
    th_cfg.max_jerk = 5_000_000.0;
    th_cfg.foc_envelope = FocKinematicsEnvelopeConfig {
        enabled: true,
        vbus_v: 24.55,
        eff_mass_kg: 0.85,
        orth_boost_max: 1.4142,
        headroom_ratio: 0.76,
    };
    let mut th = Toolhead::new(Arc::clone(&mcu_main), th_cfg).unwrap();
    let shared_en = PinParams::parse("!PA9", true, false).unwrap();
    let sx = make_stepper_cfg("stepper_x", "PB8", "!PB7", 40.0, -10.0, 352.5, 352.5);
    let sy = make_stepper_cfg("stepper_y", "PB10", "PB9", 40.0, -6.2, 400.0, -6.2);
    let sz = make_stepper_cfg("stepper_z", "PB6", "PB5", 8.0, -10.0, 360.0, 0.0);
    // Note: configure extruder at `3,200` steps/rev (`6.9 mm / rev`) matching `k2foc-core` `16x` `TIM3` hardware input!
    let mut se = make_stepper_cfg("extruder", "nozzle_mcu:PB5", "!nozzle_mcu:PB4", 6.9, -1000.0, 1000.0, 0.0);
    se.microsteps = 16;
    se.full_steps_per_rotation = 200;
    let noz_en = PinParams::parse("!nozzle_mcu:PB2", true, false).unwrap();
    th.add_kinematic_stepper(
        &sx,
        Arc::clone(&mcu_main),
        Some((Arc::clone(&mcu_main), shared_en.clone())),
        StepperKinSpec::CoreXY(b'+'),
    )
    .unwrap();
    th.add_kinematic_stepper(
        &sy,
        Arc::clone(&mcu_main),
        Some((Arc::clone(&mcu_main), shared_en.clone())),
        StepperKinSpec::CoreXY(b'-'),
    )
    .unwrap();
    th.add_kinematic_stepper(
        &sz,
        Arc::clone(&mcu_main),
        Some((Arc::clone(&mcu_main), shared_en)),
        StepperKinSpec::Cartesian(b'z'),
    )
    .unwrap();
    let mut ec = ExtruderKinConfig::default();
    ec.nozzle_diameter = 0.4;
    ec.time_offset = 0.0017; // Phase 1 Synced PA servo group-delay advance!
    th.setup_extruder(
        &se,
        ec,
        Arc::clone(&mcu_nozzle),
        Some((Arc::clone(&mcu_nozzle), noz_en)),
    )
    .unwrap();

    registry.finalize_all(false).unwrap();
    th.bind_mcu_queues().unwrap();
    th.set_position([100.0, 100.0, 0.4, 0.0], "xyz").unwrap();
    th.set_input_shaper(InputShaperConfig {
        x: AxisShaperParams {
            shaper_type: ShaperType::Mzv,
            freq: 84.8,
            damping_ratio: 0.1,
        },
        y: AxisShaperParams {
            shaper_type: ShaperType::Mzv,
            freq: 40.2,
            damping_ratio: 0.1,
        },
    })
    .unwrap();
    th.set_pressure_advance_nl(0.026, 0.036, 0.78, 2.0).unwrap();
    th.set_pressure_advance_viscoelastic(true, 0.016, 0.110, 0.24, 0.006)
        .unwrap();
    th.set_extruder_time_offset(0.0017).unwrap();

    let oid_x = th.steppers[0].oid;
    let oid_y = th.steppers[1].oid;
    let oid_e = th.extruder_stepper.as_ref().unwrap().oid;

    // Stream shaped CoreXY L-corner extrusion (`+25 mm X`, `+20 mm Y`, `+2.5 mm E` @ `220 mm/s`)
    // followed by a `920 mm/s` high-speed `45°` diagonal travel to exercise `k2fast` voltage-ellipse tapering!
    th.move_gcode_to([125.0, 100.0, 0.4, 1.4], 220.0).unwrap();
    th.move_gcode_to([125.0, 120.0, 0.4, 2.5], 220.0).unwrap();
    th.move_gcode_to([185.0, 180.0, 0.4, 2.5], 920.0).unwrap();
    th.flush_step_generation().unwrap();
    thread::sleep(Duration::from_millis(80));

    let (foc_en, tapered_moves, foc_vbus) = th.foc_envelope_stats();
    assert!(foc_en && (foc_vbus - 24.55).abs() < 0.01);
    assert!(
        tapered_moves >= 1,
        "expected 920mm/s 45-deg diagonal travel to trigger 24V voltage-ellipse taper"
    );

    let main_cmds = fake_main.state.received_cmds.lock().unwrap().clone();
    let noz_cmds = fake_nozzle.state.received_cmds.lock().unwrap().clone();
    let (t0_x, edges_x) = decode_step_edges_from_mcu_cmds(&main_cmds, oid_x, true, 120_000_000.0);
    let (t0_y, edges_y) = decode_step_edges_from_mcu_cmds(&main_cmds, oid_y, false, 120_000_000.0);
    let (t0_e, edges_e) = decode_step_edges_from_mcu_cmds(&noz_cmds, oid_e, true, 120_000_000.0);
    assert!(!edges_x.is_empty() && !edges_y.is_empty() && !edges_e.is_empty());

    // Replay the exact compressed `GD32F303` (`120 MHz`) `STEP`/`DIR` pulse streams into
    // 3 independent `28.571 kHz` (`144 MHz` `CH32V303`) `k2foc-core` `SilServoAxis` digital twins!
    fn replay_into_foc_twin(
        spec: BoardSpec,
        elec_offset: f32,
        phase_inv: bool,
        load_j: f32,
        t0_120m: u64,
        edges_120m: &[(u64, i64)],
    ) -> (SilServoAxis, f32) {
        let mut servo = SilServoAxis::new(spec, elec_offset, phase_inv, load_j);
        for _ in 0..150 {
            servo.tick_28k57_at_speed(true, 0.0);
        }
        let last_120m = edges_120m.last().unwrap().0;
        // Allow `400 ms` post-move settle after the `920 mm/s` (`~1,200+ mm/s` belt) diagonal and
        // linear Stage-4 `022` (`spd_ki=2.0`) loaded extrusion move before checking final error.
        let span_s = ((last_120m.saturating_sub(t0_120m)) as f64) / 120_000_000.0 + 0.400;
        let total_ticks = ((span_s / (INNER_LOOP_DT_S as f64)).ceil() as usize).min(60_000);
        let base_cyc_144m = servo.mcu_cycles_32;
        let cyc_per_tick = (MCU_SYSCLK_HZ as f32 * INNER_LOOP_DT_S) as u32; // 5040 @ 144 MHz

        let mut cursor = 0usize;
        let mut sq_err_sum = 0.0_f64;
        for k in 0..total_ticks {
            let t_end_s = ((k + 1) as f64) * (INNER_LOOP_DT_S as f64);
            let clk120_end = t0_120m + ((t_end_s * 120_000_000.0) as u64);
            while cursor < edges_120m.len() && edges_120m[cursor].0 <= clk120_end {
                let (e_clk120, delta) = edges_120m[cursor];
                servo.step_total += delta;
                // Exact `120 MHz` -> `144 MHz` (`6/5`) hardware edge timestamp!
                let dt_144m = (((e_clk120.saturating_sub(t0_120m)) * 6) / 5) as u32;
                servo.latest_edge_cycles = Some(base_cyc_144m.wrapping_add(dt_144m));
                cursor += 1;
            }
            servo.tick_28k57_explicit_steps(true);
            servo.mcu_cycles_32 = servo.mcu_cycles_32.wrapping_add(cyc_per_tick);
            let err_um = servo.tracking_error_um() as f64;
            sq_err_sum += err_um * err_um;
        }
        let rms_um = (sq_err_sum / (total_ticks as f64)).sqrt() as f32;
        (servo, rms_um)
    }

    let t0_xy = t0_x.unwrap().min(t0_y.unwrap());
    let (servo_x, rms_x_um) =
        replay_into_foc_twin(BoardSpec::NEMA17_AXIS_023, 0.48, false, 1.2e-5, t0_xy, &edges_x);
    let (servo_y, rms_y_um) =
        replay_into_foc_twin(BoardSpec::NEMA17_AXIS_023, 1.05, false, 1.2e-5, t0_xy, &edges_y);
    let (servo_e, rms_e_um) = replay_into_foc_twin(
        BoardSpec::EXTRUDER_PANCAKE_022,
        0.62,
        true,
        0.6e-5,
        t0_e.unwrap(),
        &edges_e,
    );

    assert_eq!(servo_x.ctrl.error_bits, 0);
    assert_eq!(servo_y.ctrl.error_bits, 0);
    assert_eq!(servo_e.ctrl.error_bits, 0);
    // `servo_y` tracks the `220 mm/s` shaped printing L-corner (`< 55 µm` RMS under the silicon-safe
    // `1,500 rad/s` LESO ceiling), `servo_e` tracks `SyncedVe` + `time_offset = +1.7 ms` extrusion
    // (`< 15 µm` RMS), and `servo_x` carries the full `920 mm/s` (`~1,200+ mm/s` single-belt!) `45°`
    // diagonal travel along the `24.55 V` FWC voltage-ellipse boundary (`< 115 µm` RMS, `>16x` inside
    // `1,910 µm` trip, matching live hardware `117-141 µm` @ `800 mm/s` / `1,131 mm/s` belt)!
    assert!(
        rms_x_um < 115.0 && rms_y_um < 55.0 && rms_e_um < 15.0,
        "expected tight 28.57kHz closed-loop tracking on real stepcompress streams: rms_x={rms_x_um:.2}um rms_y={rms_y_um:.2}um rms_e={rms_e_um:.2}um"
    );
    assert!(
        servo_x.tracking_error_um().abs() < 4.0
            && servo_y.tracking_error_um().abs() < 4.0
            && servo_e.tracking_error_um().abs() < 3.0,
        "final settled rotor errors must be <4um: x={:.2}um y={:.2}um e={:.2}um",
        servo_x.tracking_error_um(),
        servo_y.tracking_error_um(),
        servo_e.tracking_error_um()
    );
}

#[test]
fn test_e2e_k2klippy_motor_bus_and_stepcompress_into_5x_k2foc_fw_nodes() {
    use k2busd::bus::CheckMode;
    use k2busd::proto::{build_frame, find_reply, ParamType};
    use k2foc_core::{
        wrap_angle_pi_f32, BoardSpec, BoardVariant, ELEC_RAD_PER_ENCODER_COUNT, INNER_LOOP_DT_S,
        STEP_PULSES_PER_REV,
    };
    use k2foc_fw::sim_rig::SimFocHardwareRig;
    use k2klippy::k2_cfs_hark::{
        BusXferOutcome, FanReading, GcodeParams, HostAdapter, K2MotorBus, K2MotorBusConfig,
        MotorBusTransport, ParamOverrideSpec, PrintStateSnapshot, ToolheadSnapshot, WakePinSpec,
    };

    struct Sim5MotorHost {
        now: f64,
        raws: Vec<String>,
        infos: Vec<String>,
    }

    impl HostAdapter for Sim5MotorHost {
        fn monotonic(&self) -> f64 {
            self.now
        }
        fn pause(&mut self, seconds: f64) {
            self.now += seconds.max(0.0);
        }
        fn respond_info(&mut self, msg: &str) {
            self.infos.push(msg.to_string());
        }
        fn respond_raw(&mut self, line: &str) {
            self.raws.push(line.to_string());
        }
        fn run_gcode(&mut self, _script: &str) -> Result<(), String> {
            Ok(())
        }
        fn print_state(&self) -> PrintStateSnapshot {
            PrintStateSnapshot::default()
        }
        fn toolhead_state(&self) -> ToolheadSnapshot {
            ToolheadSnapshot::default()
        }
        fn fan_state(&self, _name: &str) -> Option<FanReading> {
            None
        }
        fn set_chamber_heater(&mut self, _target: f64, _max_power: f64) {}
        fn set_toolhead_z_position(&mut self, _new_z: f64) {}
    }

    struct Sim5MotorBusTransport {
        axes: Vec<SimFocHardwareRig>, // [x, y, z, z1]
        e: SimFocHardwareRig,
        pins: BTreeMap<(String, String), u8>,
    }

    impl Sim5MotorBusTransport {
        fn sync_axis_strap_pins(&mut self) {
            let strap_specs = [
                ("PB8", "PB7"),
                ("PB10", "PB9"),
                ("PB6", "PB5"),
                ("PB15", "PA1"),
            ];
            for (rig, (step_p, dir_p)) in self.axes.iter_mut().zip(strap_specs.iter()) {
                let s = self
                    .pins
                    .get(&("mcu".to_string(), (*step_p).to_string()))
                    .copied()
                    .unwrap_or(1)
                    != 0;
                let d = self
                    .pins
                    .get(&("mcu".to_string(), (*dir_p).to_string()))
                    .copied()
                    .unwrap_or(1)
                    != 0;
                rig.node.io.set_step_dir_pins(s, d);
            }
        }
    }

    impl MotorBusTransport for Sim5MotorBusTransport {
        fn rs485_xfer(
            &mut self,
            addr: u8,
            payload: &[u8],
            read_len: usize,
            _timeout_ms: u64,
            mode: CheckMode,
            _retry: Option<bool>,
        ) -> Result<BusXferOutcome, String> {
            let wire = build_frame(addr, payload)?;
            let mut combined_rx = Vec::new();
            for rig in &mut self.axes {
                if rig.node.isr_ticks < 260 {
                    for _ in 0..(260 - rig.node.isr_ticks) {
                        rig.step_35us_no_speed_gen();
                    }
                }
                rig.node.io.push_rs485_rx_bytes(&wire);
                rig.node.poll_background_rs485();
                let (tx, tn) = rig.node.io.take_tx_bytes();
                if tn > 0 {
                    combined_rx.extend_from_slice(&tx[..tn]);
                }
            }
            if read_len == 0 {
                return Ok(BusXferOutcome {
                    resp: Vec::new(),
                    rejects: Vec::new(),
                    retried: false,
                    read_failed: false,
                    suppressed: false,
                });
            }
            if mode == CheckMode::Strict {
                let expect_func = payload.get(1).copied();
                let (found, _rem, rejects) =
                    find_reply(&combined_rx, addr, expect_func, Some(read_len.max(128)));
                Ok(BusXferOutcome {
                    resp: found.unwrap_or_default(),
                    rejects,
                    retried: false,
                    read_failed: false,
                    suppressed: false,
                })
            } else {
                Ok(BusXferOutcome {
                    resp: combined_rx,
                    rejects: Vec::new(),
                    retried: false,
                    read_failed: false,
                    suppressed: false,
                })
            }
        }

        fn has_e_bridge(&self) -> bool {
            true
        }

        fn e_transparent_send(&mut self, write: &[u8], _timeout_ms: u32) -> Result<Vec<u8>, String> {
            assert!(write.len() <= 64, "nozzle_mcu bridge TX {} > 64 B", write.len());
            if self.e.node.isr_ticks < 260 {
                for _ in 0..(260 - self.e.node.isr_ticks) {
                    self.e.step_35us_no_speed_gen();
                }
            }
            self.e.node.io.push_rs485_rx_bytes(write);
            self.e.node.poll_background_rs485();
            let (tx, tn) = self.e.node.io.take_tx_bytes();
            assert!(tn <= 64, "nozzle_mcu bridge RX {tn} > 64 B");
            Ok(tx[..tn].to_vec())
        }

        fn read_wake_pin(&mut self, chip: &str, pin: &str) -> Result<u8, String> {
            Ok(self
                .pins
                .get(&(chip.to_string(), pin.to_string()))
                .copied()
                .unwrap_or(1))
        }

        fn set_wake_pin(&mut self, chip: &str, pin: &str, level: u8) -> Result<(), String> {
            self.pins.insert((chip.to_string(), pin.to_string()), level);
            self.sync_axis_strap_pins();
            Ok(())
        }
    }

    // 1. Instantiate 5 live `k2foc-fw` firmware rigs (`X, Y, Z, Z1` on 023 + `E` on 022)
    let axis_offsets = [296.36_f32, 482.09_f32, -74.39_f32, 458.28_f32];
    let mut axes: Vec<SimFocHardwareRig> = axis_offsets
        .iter()
        .enumerate()
        .map(|(i, &off)| {
            SimFocHardwareRig::new_from_k2plus_cal(
                BoardVariant::Nema17Axis023,
                *b"k2foc_03_023",
                off,
                false,
                0.05,
                1.0,
                [0xCD, 0xAB, 0x00, 0x00, 0x00, 0x00, 0x00, (i as u8) + 1],
                BoardSpec::NEMA17_AXIS_023,
                off,
                false,
                1.2e-5,
                false,
            )
        })
        .collect();
    let e_rig = SimFocHardwareRig::new_from_k2plus_cal(
        BoardVariant::ExtruderPancake022,
        *b"k2foc_03_022",
        223.6904,
        true,
        0.02,
        1.0,
        [0x5A, 0x5A, 0xE0, 0x22, 0x11, 0x22, 0x33, 0x44],
        BoardSpec::EXTRUDER_PANCAKE_022,
        223.6904,
        true,
        0.6e-5,
        true,
    );
    for rig in &mut axes {
        rig.sync_analog_and_encoder_mmio();
    }

    let mut cfg = K2MotorBusConfig::default();
    cfg.cfs_detect = false;
    cfg.wake_delay_s = 0.01;
    cfg.extruder_addrs = vec![0x81];
    cfg.wake_pins = vec![
        WakePinSpec::parse("PB8=0").unwrap(),
        WakePinSpec::parse("PB7=0").unwrap(),
        WakePinSpec::parse("PB10=0").unwrap(),
        WakePinSpec::parse("PB9=1").unwrap(),
        WakePinSpec::parse("PB6=1").unwrap(),
        WakePinSpec::parse("PB5=0").unwrap(),
        WakePinSpec::parse("PB15=1").unwrap(),
        WakePinSpec::parse("PA1=1").unwrap(),
        WakePinSpec::parse("nozzle_mcu:PB4=0").unwrap(),
        WakePinSpec::parse("nozzle_mcu:PB5=0").unwrap(),
    ];
    cfg.param_overrides.insert(
        "x".to_string(),
        vec![ParamOverrideSpec {
            pid: 0x46,
            name: "controller_pos_loop_pid_param_kp".to_string(),
            vtype: ParamType::Float,
            target: 300.0,
        }],
    );

    let mut bus = K2MotorBus::new(cfg);
    let mut host = Sim5MotorHost {
        now: 1.0,
        raws: Vec::new(),
        infos: Vec::new(),
    };
    let mut transport = Sim5MotorBusTransport {
        axes,
        e: e_rig,
        pins: BTreeMap::new(),
    };

    // 2. Wake & initialize all 5 motors via real `K2MotorBus::wake_motors`
    assert!(bus.wake_motors(&mut host, &mut transport).unwrap());
    assert!(bus.motors_ready);
    assert_eq!(bus.motors.len(), 5);
    assert!(bus.motors.values().all(|&ok| ok));
    assert!(bus.calibration_warnings.is_empty(), "{:?}", bus.calibration_warnings);
    assert!(bus.param_override_warnings.is_empty(), "{:?}", bus.param_override_warnings);
    assert!((transport.axes[0].node.foc.pos_kp - 300.0).abs() < 1.0e-3);
    for rig in &transport.axes {
        assert!(rig.node.boot_confirmed);
    }
    assert!(transport.e.node.boot_confirmed);

    // Arm `0x17` SRAM trace rings on X & E via `K2MotorBus`
    bus.arm_foc_trace_ring(&mut transport, "x", 1, true).unwrap();
    bus.arm_foc_trace_ring(&mut transport, "e", 1, true).unwrap();

    // 3. Drive synchronized CoreXY + Dual-Z + Extruder move through real `Toolhead` + `k2fast` + `stepcompress`
    let fake_main = RunningFakeMcu::spawn("gd32f303xe", 120_000_000.0);
    let fake_nozzle = RunningFakeMcu::spawn("gd32f303xb", 120_000_000.0);
    let mut registry = McuRegistry::new();
    let main_cs = McuClockSync::Primary(Arc::clone(registry.primary_clocksync()));
    let noz_cs = McuClockSync::new_secondary(Arc::clone(registry.primary_clocksync()));
    let mcu_main = Mcu::with_fast_timeouts(
        "mcu",
        McuTransport::RawFd {
            fd: fake_main.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        main_cs,
        Duration::from_millis(2),
        Duration::from_secs(2),
    )
    .unwrap();
    let mcu_nozzle = Mcu::with_fast_timeouts(
        "nozzle_mcu",
        McuTransport::RawFd {
            fd: fake_nozzle.host_fd,
            fd_type: SQT_UART,
            client_id: 0,
            own_fd: true,
        },
        noz_cs,
        Duration::from_millis(2),
        Duration::from_secs(2),
    )
    .unwrap();
    registry.insert_mcu(Arc::clone(&mcu_main));
    registry.insert_mcu(Arc::clone(&mcu_nozzle));
    registry.connect_all_identify().unwrap();

    let mut th_cfg = ToolheadConfig::default();
    th_cfg.max_velocity = 400.0;
    th_cfg.max_accel = 8_000.0;
    th_cfg.square_corner_velocity = 9.0;
    let mut th = Toolhead::new(Arc::clone(&mcu_main), th_cfg).unwrap();
    let shared_en = PinParams::parse("!PA9", true, false).unwrap();
    let sx = make_stepper_cfg("stepper_x", "PB8", "!PB7", 40.0, -10.0, 352.5, 352.5);
    let sy = make_stepper_cfg("stepper_y", "PB10", "PB9", 40.0, -6.2, 400.0, -6.2);
    let sz = make_stepper_cfg("stepper_z", "PB6", "PB5", 8.0, -10.0, 360.0, 0.0);
    let sz1 = make_stepper_cfg("stepper_z1", "PB15", "PA1", 8.0, -10.0, 360.0, 0.0);
    let mut se = make_stepper_cfg("extruder", "nozzle_mcu:PB5", "!nozzle_mcu:PB4", 6.9, -1000.0, 1000.0, 0.0);
    se.microsteps = 16;
    se.full_steps_per_rotation = 200;

    th.add_kinematic_stepper(&sx, Arc::clone(&mcu_main), Some((Arc::clone(&mcu_main), shared_en.clone())), StepperKinSpec::CoreXY(b'+')).unwrap();
    th.add_kinematic_stepper(&sy, Arc::clone(&mcu_main), Some((Arc::clone(&mcu_main), shared_en.clone())), StepperKinSpec::CoreXY(b'-')).unwrap();
    th.add_kinematic_stepper(&sz, Arc::clone(&mcu_main), Some((Arc::clone(&mcu_main), shared_en.clone())), StepperKinSpec::Cartesian(b'z')).unwrap();
    th.add_kinematic_stepper(&sz1, Arc::clone(&mcu_main), Some((Arc::clone(&mcu_main), shared_en)), StepperKinSpec::Cartesian(b'z')).unwrap();
    th.setup_extruder(&se, ExtruderKinConfig::default(), Arc::clone(&mcu_nozzle), Some((Arc::clone(&mcu_nozzle), PinParams::parse("!nozzle_mcu:PB2", true, false).unwrap()))).unwrap();

    registry.finalize_all(false).unwrap();
    th.bind_mcu_queues().unwrap();
    th.set_position([100.0, 100.0, 0.4, 0.0], "xyz").unwrap();
    th.move_gcode_to([120.0, 115.0, 4.4, 2.0], 180.0).unwrap();
    th.flush_step_generation().unwrap();
    thread::sleep(Duration::from_millis(80));

    let oid_x = th.steppers[0].oid;
    let oid_y = th.steppers[1].oid;
    let oid_z = th.steppers[2].oid;
    let oid_z1 = th.steppers[3].oid;
    let oid_e = th.extruder_stepper.as_ref().unwrap().oid;
    let main_cmds = fake_main.state.received_cmds.lock().unwrap().clone();
    let noz_cmds = fake_nozzle.state.received_cmds.lock().unwrap().clone();

    let (t0_x, edges_x) = decode_step_edges_from_mcu_cmds(&main_cmds, oid_x, true, 120_000_000.0);
    let (t0_y, edges_y) = decode_step_edges_from_mcu_cmds(&main_cmds, oid_y, false, 120_000_000.0);
    let (t0_z, edges_z) = decode_step_edges_from_mcu_cmds(&main_cmds, oid_z, false, 120_000_000.0);
    let (t0_z1, edges_z1) = decode_step_edges_from_mcu_cmds(&main_cmds, oid_z1, false, 120_000_000.0);
    let (t0_e, edges_e) = decode_step_edges_from_mcu_cmds(&noz_cmds, oid_e, true, 120_000_000.0);

    // Clear strap DIR/STEP idle state and enable all 5 `PB5 = LOW` bridges through `13.44 ms` two-point shunt probe
    let all_rigs: [&mut SimFocHardwareRig; 5] = {
        let [rx, ry, rz, rz1] = transport.axes.as_mut_slice() else { unreachable!() };
        [rx, ry, rz, rz1, &mut transport.e]
    };
    for rig in all_rigs {
        rig.last_dir_pb8_high = true;
        rig.node.io.set_step_dir_pins(false, true);
        rig.node.on_dir_exti8_irq();
        rig.node.io.set_pb5_enable_active_low(true);
        for _ in 0..410 {
            rig.step_35us_no_speed_gen();
        }
        assert!(rig.node.foc.pb9_bridge_enabled);
    }

    let t0_main = [t0_x, t0_y, t0_z, t0_z1].into_iter().flatten().min().unwrap();
    let stream_sets = [
        (t0_main, &edges_x),
        (t0_main, &edges_y),
        (t0_main, &edges_z),
        (t0_main, &edges_z1),
        (t0_e.unwrap(), &edges_e),
    ];
    let max_last_rel_s = stream_sets
        .iter()
        .map(|(t0, ed)| ((ed.last().unwrap().0.saturating_sub(*t0)) as f64) / 120_000_000.0)
        .fold(0.0_f64, f64::max)
        + 0.600;
    let total_ticks = ((max_last_rel_s / (INNER_LOOP_DT_S as f64)).ceil() as usize).min(45_000);
    let mut cursors = [0usize; 5];

    for k in 0..total_ticks {
        let t_end_s = ((k + 1) as f64) * (INNER_LOOP_DT_S as f64);
        for idx in 0..5 {
            let rig = if idx < 4 {
                &mut transport.axes[idx]
            } else {
                &mut transport.e
            };
            let (t0_120m, edges) = stream_sets[idx];
            let clk120_end = t0_120m + ((t_end_s * 120_000_000.0) as u64);
            while cursors[idx] < edges.len() && edges[cursors[idx]].0 <= clk120_end {
                let delta = edges[cursors[idx]].1;
                rig.inject_explicit_step_pulse(delta >= 0);
                cursors[idx] += 1;
            }
            rig.step_35us_no_speed_gen();
        }
    }

    // 4. Verify zero faults, exact step delivery, and tight tracking on all 5 firmware nodes!
    let labels = ["x", "y", "z", "z1", "e"];
    let mm_per_rev = [40.0_f32, 40.0, 8.0, 8.0, 6.9];
    for idx in 0..5 {
        let rig = if idx < 4 {
            &transport.axes[idx]
        } else {
            &transport.e
        };
        assert_eq!(rig.node.foc.error_bits, 0, "motor {} faulted", labels[idx]);
        assert!(!rig.node.foc.probation_active, "motor {} failed probation", labels[idx]);
        let start_theta = stream_sets[idx].1.iter().map(|e| e.1).sum::<i64>() as f32
            * (std::f32::consts::TAU / (STEP_PULSES_PER_REV as f32))
            + (axis_offsets.get(idx).copied().unwrap_or(223.6904) * ELEC_RAD_PER_ENCODER_COUNT);
        let err_rad = wrap_angle_pi_f32(
            rig.node.foc.pos_ref_rad - rig.node.foc.pos_fdb_unwrapped_rad,
        );
        let err_um = (err_rad / std::f32::consts::TAU) * mm_per_rev[idx] * 1000.0;
        let _ = start_theta;
        assert!(
            err_um.abs() < 20.0,
            "motor {} settled error {:.2} um too large",
            labels[idx],
            err_um
        );
    }

    // 5. Read back `0x17` trace rings from X & E through `K2MotorBus::read_foc_trace_ring`
    let (st_x, rep_x) = bus.read_foc_trace_ring(&mut transport, "x", 64, 40.0).unwrap();
    let (st_e, rep_e) = bus.read_foc_trace_ring(&mut transport, "e", 64, 6.9).unwrap();
    assert!(st_x.captured > 10 && !rep_x.samples.is_empty());
    assert!(st_e.captured > 10 && !rep_e.samples.is_empty());

    // 6. Query extended `0x13` diagnostic (`MOTOR_ERR_DETAIL`) across all 5 real `k2foc-fw` nodes
    host.infos.clear();
    bus.cmd_motor_err_detail(
        &mut host,
        &mut transport,
        &GcodeParams::parse_line("MOTOR_ERR_DETAIL"),
    )
    .unwrap();
    let detail_msg = host.infos.last().expect("MOTOR_ERR_DETAIL output");
    for label in labels {
        let (_, dec_opt) = bus
            .query_err_detail(&mut transport, label)
            .unwrap()
            .unwrap_or_else(|| panic!("missing 0x13 reply from {label}"));
        let det = dec_opt.unwrap_or_else(|| panic!("failed decoding 24 B 0x13 on {label}"));
        assert!(det.flash_key_ok && det.flash_csum_ok);
        assert_eq!(det.shunt_probe, "passed");
        assert!(det.boot_confirmed);
        assert!(det.vbus_v > 23.0);
        assert!(det.measured_loop_r_ohm > 0.5);
        assert!(
            detail_msg.contains(&format!("{}: status=0x00 err=0x00000000", label.to_ascii_uppercase())),
            "missing line for {label} in {detail_msg}"
        );
    }
}
