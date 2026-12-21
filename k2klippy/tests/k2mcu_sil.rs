//! Multi-MCU Software-In-The-Loop (SIL) integration tests connecting the real `k2klippy::GCodeHost`
//! stack (`Toolhead`, `K2FastEngine`, `k2chelper`, `Mcu`, `Heater`, `Endstop`, `Trsync`) directly
//! to two live `k2mcu_core::McuEngine` instances (`mcu` `MainGd32f303xe` + `nozzle_mcu`
//! `NozzleGd32f303xb`) over Unix domain sockets with real 120 MHz wall-clock pacing.

use std::collections::VecDeque;
use std::fs;
use std::io::{ErrorKind, Read, Write};
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use k2klippy::config::KlipperConfig;
use k2klippy::gcode::GCodeHost;
use k2klippy::mcu::{SteinhartHartThermistor, TemperatureConverter};
use k2klippy::msgproto::MessageParser;
use k2mcu_core::board::{
    BoardProfile, MAIN_IDENTIFY_ZLIB, NOZZLE_IDENTIFY_ZLIB, PA12, PA9, PB0, PB1, PB10, PB11, PB2,
    PB3, PB6, PB8, PC12, PC8,
};
use k2mcu_core::hal::{time_is_after_or_eq, McuHardware};
use k2mcu_core::McuEngine;

static NEXT_SIL_ID: AtomicU64 = AtomicU64::new(1);

fn temp_c_to_single_12bit_adc(temp_c: f64) -> u16 {
    let th = SteinhartHartThermistor::builtin("EPCOS 100K B57560G104F", 4700.0, 0.0).unwrap();
    let norm = th.calc_adc(temp_c).clamp(0.01, 0.99);
    (norm * 4095.0).round() as u16
}

/// Real physical CoreXY + Z mechanical position model for `G28` endstop simulation:
/// - `x2 = a + b` (`PA4` X endstop triggers when `x2 <= 0`, releases when `x2 > 0`)
/// - `y2 = a - b` (`PA5` Y endstop triggers when `y2 <= 0`, releases when `y2 > 0`)
/// - `z`          (`PB4` Z endstop triggers when `z <= 0`, releases when `z > 0`)
struct CoreXyEndstopPlant {
    enabled: bool,
    a_steps: i32,
    b_steps: i32,
    z_steps: i32,
}

impl Default for CoreXyEndstopPlant {
    fn default() -> Self {
        Self {
            enabled: false,
            a_steps: 60,
            b_steps: 0,
            z_steps: 60,
        }
    }
}

struct SharedPinTelemetry {
    adc_12bit: AtomicU16,
    octl: [AtomicBool; 64],
    edge_counts: [AtomicU32; 64],
    plant: Mutex<CoreXyEndstopPlant>,
    is_shutdown: AtomicBool,
    shutdown_reason: AtomicU32,
}

impl SharedPinTelemetry {
    fn new(initial_temp_c: f64) -> Arc<Self> {
        Arc::new(Self {
            adc_12bit: AtomicU16::new(temp_c_to_single_12bit_adc(initial_temp_c)),
            octl: std::array::from_fn(|_| AtomicBool::new(false)),
            edge_counts: std::array::from_fn(|_| AtomicU32::new(0)),
            plant: Mutex::new(CoreXyEndstopPlant::default()),
            is_shutdown: AtomicBool::new(false),
            shutdown_reason: AtomicU32::new(0),
        })
    }

    fn octl_bit(&self, pin: u8) -> bool {
        self.octl[pin as usize].load(Ordering::Acquire)
    }

    fn edges(&self, pin: u8) -> u32 {
        self.edge_counts[pin as usize].load(Ordering::Acquire)
    }
}

struct SocketMcuHal {
    sim_clock: u32,
    next_timer: u32,
    timer_armed: bool,
    rx_queue: VecDeque<u8>,
    tx_queue: VecDeque<u8>,
    gpio_out: [bool; 64],
    adc_ready: bool,
    // Virtual LIS2DW software-SPI responder on nozzle_mcu (PA4=CS, PA5=SCLK, PA7=MOSI, PA6=MISO)
    lis_enabled: bool,
    lis_regs: [u8; 64],
    lis_rx_byte: u8,
    lis_tx_byte: u8,
    lis_bit: u8,
    lis_byte_idx: usize,
    lis_cmd: u8,
    lis_miso: bool,
    lis_seq: u16,
    tel: Arc<SharedPinTelemetry>,
}

impl SocketMcuHal {
    fn new(tel: Arc<SharedPinTelemetry>, lis_enabled: bool) -> Self {
        let mut lis_regs = [0u8; 64];
        lis_regs[0x0F] = 0x44; // WHO_AM_I = LIS2DW12
        Self {
            sim_clock: 0,
            next_timer: 0,
            timer_armed: false,
            rx_queue: VecDeque::new(),
            tx_queue: VecDeque::new(),
            gpio_out: [false; 64],
            adc_ready: false,
            lis_enabled,
            lis_regs,
            lis_rx_byte: 0,
            lis_tx_byte: 0,
            lis_bit: 0,
            lis_byte_idx: 0,
            lis_cmd: 0,
            lis_miso: false,
            lis_seq: 0,
            tel,
        }
    }

    fn lis_next_tx_byte(&mut self) -> u8 {
        if (self.lis_cmd & 0x80) == 0 {
            return 0x00;
        }
        let reg = (self.lis_cmd & 0x3F) as usize;
        match reg {
            0x0F => 0x44, // WHO_AM_I = 0x44 (LIS2DW12)
            0x2F => 0x04, // FIFO_SAMPLES = 4 entries ready
            0x28..=0x2D => {
                // Synthetic 6-byte XYZ sample (little-endian i16 x3)
                let phase = ((self.lis_seq as i16).wrapping_mul(17)) & 0x03FF;
                let bytes = [
                    (phase & 0xFF) as u8,
                    (phase >> 8) as u8,
                    ((-phase) & 0xFF) as u8,
                    ((-phase) >> 8) as u8,
                    0x00,
                    0x40, // +1g on Z
                ];
                let idx = (self.lis_byte_idx.saturating_sub(1)) % 6;
                if idx == 5 {
                    self.lis_seq = self.lis_seq.wrapping_add(1);
                }
                bytes[idx]
            }
            _ => self.lis_regs[reg],
        }
    }
}

impl McuHardware for SocketMcuHal {
    fn clock_ticks(&self) -> u32 {
        self.sim_clock
    }

    fn delay_ticks(&mut self, ticks: u32) {
        self.sim_clock = self.sim_clock.wrapping_add(ticks);
    }

    fn set_next_timer(&mut self, waketime: u32) {
        self.next_timer = waketime;
        self.timer_armed = true;
    }

    fn disable_irqs(&mut self) -> u32 {
        0
    }

    fn restore_irqs(&mut self, _primask: u32) {}

    fn watchdog_feed(&mut self) {}

    fn system_reset(&mut self) -> ! {
        unreachable!("system_reset not invoked during normal SIL run")
    }

    fn gpio_config_output(&mut self, pin: u8, high: bool) {
        self.gpio_write(pin, high);
    }

    fn gpio_config_input(&mut self, _pin: u8, _pull_up: i8) {}

    fn gpio_write(&mut self, pin: u8, high: bool) {
        let i = (pin as usize) & 63;
        let prev = self.gpio_out[i];
        if prev != high {
            self.gpio_out[i] = high;
            self.tel.edge_counts[i].fetch_add(1, Ordering::AcqRel);
        }
        self.tel.octl[i].store(high, Ordering::Release);
        if self.lis_enabled {
            let pa4 = k2mcu_core::board::PA4;
            let pa5 = k2mcu_core::board::PA5;
            let pa7 = k2mcu_core::board::PA7;
            if pin == pa4 {
                if !high && prev {
                    self.lis_bit = 0;
                    self.lis_byte_idx = 0;
                    self.lis_rx_byte = 0;
                    self.lis_tx_byte = 0;
                    self.lis_cmd = 0;
                    self.lis_miso = false;
                }
            } else if pin == pa5 && !self.gpio_out[pa4 as usize] {
                if !high && prev {
                    // SPI Mode 3 falling edge: drive MISO bit
                    self.lis_miso = ((self.lis_tx_byte >> (7 - self.lis_bit)) & 1) != 0;
                } else if high && !prev {
                    // SPI Mode 3 rising edge: sample MOSI bit
                    let mosi = self.gpio_out[pa7 as usize] as u8;
                    self.lis_rx_byte = (self.lis_rx_byte << 1) | mosi;
                    self.lis_bit += 1;
                    if self.lis_bit == 8 {
                        if self.lis_byte_idx == 0 {
                            self.lis_cmd = self.lis_rx_byte;
                        } else if (self.lis_cmd & 0x80) == 0 {
                            let reg = ((self.lis_cmd & 0x3F) as usize + self.lis_byte_idx - 1) & 0x3F;
                            self.lis_regs[reg] = self.lis_rx_byte;
                        }
                        self.lis_byte_idx += 1;
                        self.lis_bit = 0;
                        self.lis_rx_byte = 0;
                        self.lis_tx_byte = self.lis_next_tx_byte();
                    }
                }
            }
        }
    }

    fn gpio_toggle(&mut self, pin: u8) {
        let i = (pin as usize) & 63;
        let next = !self.gpio_out[i];
        self.gpio_out[i] = next;
        self.tel.octl[i].store(next, Ordering::Release);
        self.tel.edge_counts[i].fetch_add(1, Ordering::AcqRel);
        // On 2-edge mode, count rising edges (`next == true`) for physical step position!
        if next {
            let mut p = self.tel.plant.lock().unwrap();
            if p.enabled {
                if pin == PB8 {
                    let dir = self.gpio_out[k2mcu_core::board::PB7 as usize];
                    p.a_steps += if dir { 1 } else { -1 };
                } else if pin == PB10 {
                    let dir = self.gpio_out[k2mcu_core::board::PB9 as usize];
                    p.b_steps += if dir { 1 } else { -1 };
                } else if pin == PB6 {
                    let dir = self.gpio_out[k2mcu_core::board::PB5 as usize];
                    p.z_steps += if dir { 1 } else { -1 };
                }
            }
        }
    }

    fn gpio_read_input(&self, pin: u8) -> bool {
        if self.lis_enabled && pin == k2mcu_core::board::PA6 {
            return self.lis_miso;
        }
        let p = self.tel.plant.lock().unwrap();
        if !p.enabled {
            return false;
        }
        if pin == k2mcu_core::board::PA4 {
            (p.a_steps + p.b_steps) <= 0
        } else if pin == k2mcu_core::board::PA5 {
            (p.a_steps - p.b_steps) <= 0
        } else if pin == k2mcu_core::board::PB4 {
            p.z_steps <= 0
        } else {
            false
        }
    }

    fn gpio_read_output(&self, pin: u8) -> bool {
        self.gpio_out[(pin as usize) & 63]
    }

    fn adc_setup(&mut self, _pin: u8) -> bool {
        true
    }

    fn adc_start_sample(&mut self, _pin: u8) -> bool {
        self.adc_ready = true;
        true
    }

    fn adc_poll_sample(&mut self) -> Option<u16> {
        if self.adc_ready {
            self.adc_ready = false;
            Some(self.tel.adc_12bit.load(Ordering::Acquire))
        } else {
            None
        }
    }

    fn serial_tx_push(&mut self, bytes: &[u8]) -> bool {
        self.tx_queue.extend(bytes);
        true
    }

    fn serial_rx_pop(&mut self) -> Option<u8> {
        self.rx_queue.pop_front()
    }

    fn aux_uart_enable(&mut self, _baud: u32) {}
    fn aux_uart_tx_ready(&self) -> bool {
        true
    }
    fn aux_uart_tx_complete(&self) -> bool {
        true
    }
    fn aux_uart_write_byte(&mut self, _byte: u8) {}
    fn aux_uart_read_byte(&mut self) -> Option<u8> {
        None
    }
}

struct LiveK2McuServer {
    sock_path: PathBuf,
    tel: Arc<SharedPinTelemetry>,
    stop: Arc<AtomicBool>,
    join: Option<JoinHandle<()>>,
}

impl LiveK2McuServer {
    fn spawn<const MOVE_CAP: usize>(
        sock_path: PathBuf,
        profile: BoardProfile,
        initial_temp_c: f64,
        enable_corexy_plant: bool,
    ) -> Self {
        Self::spawn_with_skew::<MOVE_CAP>(
            sock_path,
            profile,
            initial_temp_c,
            enable_corexy_plant,
            0.0,
        )
    }

    fn spawn_with_skew<const MOVE_CAP: usize>(
        sock_path: PathBuf,
        profile: BoardProfile,
        initial_temp_c: f64,
        enable_corexy_plant: bool,
        clock_ppm: f64,
    ) -> Self {
        let _ = fs::remove_file(&sock_path);
        let listener = UnixListener::bind(&sock_path).expect("bind k2mcu SIL socket");
        listener.set_nonblocking(true).expect("nonblocking accept");

        let tel = SharedPinTelemetry::new(initial_temp_c);
        tel.plant.lock().unwrap().enabled = enable_corexy_plant;
        let stop = Arc::new(AtomicBool::new(false));

        let tel_th = Arc::clone(&tel);
        let stop_th = Arc::clone(&stop);
        let join = thread::spawn(move || {
            let lis_enabled = profile == BoardProfile::NozzleGd32f303xb;
            let mut engine = McuEngine::<SocketMcuHal, MOVE_CAP>::new_const(
                SocketMcuHal::new(Arc::clone(&tel_th), lis_enabled),
                profile,
            );
            engine.boot_init();

            let start = Instant::now();
            let mut stream_opt: Option<UnixStream> = None;
            let mut buf = [0u8; 256];
            while !stop_th.load(Ordering::Acquire) {
                if stream_opt.is_none() {
                    if let Ok((s, _)) = listener.accept() {
                        let _ = s.set_nonblocking(true);
                        stream_opt = Some(s);
                    }
                }
                if let Some(ref mut s) = stream_opt {
                    loop {
                        match s.read(&mut buf) {
                            Ok(0) => {
                                stream_opt = None;
                                break;
                            }
                            Ok(n) => {
                                engine.hw.rx_queue.extend(&buf[..n]);
                            }
                            Err(ref e) if e.kind() == ErrorKind::WouldBlock => break,
                            Err(_) => {
                                stream_opt = None;
                                break;
                            }
                        }
                    }
                }

                // Deliver hardware SysTick ISRs at their exact scheduled 120 MHz cycle up to wall_now
                // (modeling real zero-CFS-jitter Cortex-M4 hardware timers while preserving wall-time
                // checks for late host packets!).
                let wall_now = if clock_ppm == 0.0 {
                    ((start.elapsed().as_nanos() * 120) / 1000) as u32
                } else {
                    let scale = 120.0 * (1.0 + clock_ppm * 1.0e-6);
                    (((start.elapsed().as_nanos() as f64) * scale) / 1000.0) as u64 as u32
                };
                while engine.hw.timer_armed && time_is_after_or_eq(wall_now, engine.hw.next_timer) {
                    if time_is_after_or_eq(engine.hw.next_timer, engine.hw.sim_clock) {
                        engine.hw.sim_clock = engine.hw.next_timer;
                    }
                    engine.hw.timer_armed = false;
                    engine.on_timer_isr();
                }
                if time_is_after_or_eq(wall_now, engine.hw.sim_clock) {
                    engine.hw.sim_clock = wall_now;
                }
                engine.poll_background();

                tel_th
                    .is_shutdown
                    .store(engine.is_shutdown(), Ordering::Release);
                tel_th
                    .shutdown_reason
                    .store(engine.shutdown_reason() as u32, Ordering::Release);

                if let Some(ref mut s) = stream_opt {
                    if !engine.hw.tx_queue.is_empty() {
                        let tx: Vec<u8> = engine.hw.tx_queue.drain(..).collect();
                        if s.write_all(&tx).is_err() {
                            stream_opt = None;
                        }
                    }
                } else {
                    engine.hw.tx_queue.clear();
                }

                thread::sleep(Duration::from_micros(500));
            }
        });

        Self {
            sock_path,
            tel,
            stop,
            join: Some(join),
        }
    }
}

impl Drop for LiveK2McuServer {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
        let _ = UnixStream::connect(&self.sock_path);
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
        let _ = fs::remove_file(&self.sock_path);
    }
}

#[test]
fn k2klippy_parses_both_k2mcu_core_identify_dictionaries_with_full_command_parity() {
    let required_cmds = [
        "identify",
        "clear_shutdown",
        "emergency_stop",
        "get_uptime",
        "get_clock",
        "finalize_config",
        "get_config",
        "allocate_oids",
        "config_stepper",
        "queue_step",
        "set_next_step_dir",
        "reset_step_clock",
        "stepper_get_position",
        "stepper_stop_on_trigger",
        "config_digital_out",
        "set_digital_out",
        "update_digital_out",
        "queue_digital_out",
        "set_digital_out_pwm_cycle",
        "config_analog_in",
        "query_analog_in",
        "config_endstop",
        "endstop_home",
        "endstop_query_state",
        "config_trsync",
        "trsync_start",
        "trsync_set_timeout",
        "trsync_trigger",
        "config_spi",
        "spi_set_software_bus",
        "spi_transfer",
        "spi_send",
        "config_lis2dw",
        "query_lis2dw",
        "query_lis2dw_status",
        "config_tmcuart",
        "tmcuart_send",
        "config_z_align",
        "config_z_align_add",
        "query_z_align",
        "z_align_force_stop",
        "query_finetuning",
        "config_fancheck",
        "query_fancheck",
        "config_transparent",
        "transparent_send",
        "config_prtouch_pres",
        "start_prtouch_pres",
        "stop_prtouch_pres",
        "read_prtouch_pres",
        "config_prtouch_step",
        "start_prtouch_step",
        "stop_prtouch_step",
        "read_prtouch_step",
        "cont_prtouch_step",
        "config_prtouch_apax",
        "start_prtouch_apax",
        "stop_prtouch_apax",
        "query_gpio_status",
        "reset",
    ];
    let required_resps = [
        "identify_response",
        "starting",
        "shutdown",
        "is_shutdown",
        "clock",
        "uptime",
        "config",
        "stats",
        "stepper_position",
        "endstop_state",
        "trsync_state",
        "analog_in_state",
        "spi_transfer_response",
        "lis2dw_data",
        "lis2dw_status",
        "tmcuart_response",
        "z_align_status",
        "finetuning_status",
        "fan_status",
        "transparent_response",
        "ack_prtouch",
        "resault_prtouch_pres",
        "resault_prtouch_step",
        "resault_prtouch_step_cnt",
        "resault_prtouch_apax",
        "gpio_status",
    ];

    for (name, zlib, expected_mcu) in [
        ("mcu", MAIN_IDENTIFY_ZLIB, "gd32f303xe"),
        ("nozzle_mcu", NOZZLE_IDENTIFY_ZLIB, "gd32f303xb"),
    ] {
        let mut parser = MessageParser::new(name);
        parser
            .process_identify(zlib, true)
            .unwrap_or_else(|e| panic!("k2klippy failed to parse {name} identify zlib: {e}"));
        assert_eq!(
            parser.get_constant_str("MCU").as_deref(),
            Some(expected_mcu)
        );
        assert_eq!(parser.get_constant_i64("CLOCK_FREQ"), Some(120_000_000));
        assert_eq!(parser.get_constant_i64("ADC_MAX"), Some(4095));
        for cmd_name in required_cmds {
            assert!(
                parser.get_message_by_name(cmd_name).is_some(),
                "{name} dictionary missing command {cmd_name}"
            );
        }
        for resp_name in required_resps {
            assert!(
                parser.get_message_by_name(resp_name).is_some(),
                "{name} dictionary missing response {resp_name}"
            );
        }
    }
}

#[test]
fn k2klippy_boots_homes_prints_and_shuts_down_real_k2mcu_core_dual_mcus() {
    let id = NEXT_SIL_ID.fetch_add(1, Ordering::Relaxed);
    let tmp_dir = std::env::temp_dir().join(format!("k2mcu_sil_{}_{}", std::process::id(), id));
    let _ = fs::remove_dir_all(&tmp_dir);
    fs::create_dir_all(&tmp_dir).expect("create SIL tmpdir");

    let mcu_sock = tmp_dir.join("mcu.sock");
    let noz_sock = tmp_dir.join("nozzle_mcu.sock");

    let mcu = LiveK2McuServer::spawn::<3360>(
        mcu_sock.clone(),
        BoardProfile::MainGd32f303xe,
        60.0,
        true,
    );
    let noz = LiveK2McuServer::spawn::<1408>(
        noz_sock.clone(),
        BoardProfile::NozzleGd32f303xb,
        215.0,
        false,
    );

    // Wait briefly so `boot_init()` INITIAL_PINS are visible before host connects.
    thread::sleep(Duration::from_millis(20));
    assert!(mcu.tel.octl_bit(PA12));
    assert!(mcu.tel.octl_bit(PB0));
    assert!(!mcu.tel.octl_bit(PC8));
    assert!(!mcu.tel.octl_bit(PC12));
    assert!(!noz.tel.octl_bit(PB8));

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
         \n\
         [stepper_x]\n\
         step_pin: PB8\n\
         dir_pin: PB7\n\
         enable_pin: !PA9\n\
         microsteps: 16\n\
         rotation_distance: 40\n\
         endstop_pin: PA4\n\
         position_endstop: 0\n\
         position_min: -5\n\
         position_max: 350\n\
         homing_speed: 40\n\
         \n\
         [stepper_y]\n\
         step_pin: PB10\n\
         dir_pin: PB9\n\
         enable_pin: !PA9\n\
         microsteps: 16\n\
         rotation_distance: 40\n\
         endstop_pin: PA5\n\
         position_endstop: 0\n\
         position_min: -5\n\
         position_max: 350\n\
         homing_speed: 40\n\
         \n\
         [stepper_z]\n\
         step_pin: PB6\n\
         dir_pin: PB5\n\
         enable_pin: !PA9\n\
         microsteps: 16\n\
         rotation_distance: 8\n\
         endstop_pin: PB4\n\
         position_endstop: 0\n\
         position_min: -5\n\
         position_max: 350\n\
         homing_speed: 10\n\
         \n\
         [stepper_z1]\n\
         step_pin: PB12\n\
         dir_pin: PB13\n\
         enable_pin: !PA9\n\
         microsteps: 16\n\
         rotation_distance: 8\n\
         \n\
         [heater_bed]\n\
         heater_pin: PC8\n\
         sensor_type: EPCOS 100K B57560G104F\n\
         sensor_pin: PC4\n\
         min_temp: 0\n\
         max_temp: 130\n\
         control: pid\n\
         pid_Kp: 40.0\n\
         pid_Ki: 1.0\n\
         pid_Kd: 100.0\n\
         \n\
         [extruder]\n\
         step_pin: nozzle_mcu:PB14\n\
         dir_pin: nozzle_mcu:PB13\n\
         enable_pin: !nozzle_mcu:PB2\n\
         microsteps: 16\n\
         rotation_distance: 32\n\
         nozzle_diameter: 0.4\n\
         filament_diameter: 1.75\n\
         heater_pin: nozzle_mcu:PB8\n\
         sensor_type: EPCOS 100K B57560G104F\n\
         sensor_pin: nozzle_mcu:PA0\n\
         min_temp: 0\n\
         max_temp: 320\n\
         min_extrude_temp: 170\n\
         max_extrude_only_distance: 50\n\
         max_extrude_cross_section: 50\n\
         control: pid\n\
         pid_Kp: 20.0\n\
         pid_Ki: 1.0\n\
         pid_Kd: 50.0\n",
        mcu_sock.display(),
        noz_sock.display(),
    );

    let cfg = KlipperConfig::parse_str(&cfg_text, Some(tmp_dir.as_path()))
        .expect("parse dual-MCU K2 printer.cfg");
    let mut host = GCodeHost::new(cfg).expect("create GCodeHost");
    host.assemble_hardware()
        .expect("assemble real k2klippy <-> k2mcu-core dual-MCU hardware");
    host.set_ready();

    // Wait for oversampled ADC readings (`AnalogIn`) from BOTH `k2mcu-core` MCUs!
    let deadline = Instant::now() + Duration::from_secs(3);
    let mut hotend_ok = false;
    let mut bed_ok = false;
    while Instant::now() < deadline {
        if let Some(st) = host.query_object_status("extruder", 0.0) {
            if let Some(t) = st["temperature"].as_f64() {
                if (t - 215.0).abs() < 4.0 {
                    hotend_ok = true;
                }
            }
        }
        if let Some(st) = host.query_object_status("heater_bed", 0.0) {
            if let Some(t) = st["temperature"].as_f64() {
                if (t - 60.0).abs() < 4.0 {
                    bed_ok = true;
                }
            }
        }
        if hotend_ok && bed_ok {
            break;
        }
        thread::sleep(Duration::from_millis(20));
    }
    assert!(hotend_ok, "nozzle_mcu AnalogIn must report ~215 C to k2klippy");
    assert!(bed_ok, "mcu AnalogIn must report ~60 C to k2klippy");

    // 1. Run `G28` homing + `G1 X25 Y15 Z4 E4 F3000` + `M400` across BOTH live `k2mcu-core` MCUs!
    host.run_script("G28\nG90\nG1 X25 Y15 Z4 E4 F3000\nM400\n")
        .expect("G28 + G1 CoreXY+dualZ+E move over real k2mcu-core MCUs");

    // Wait briefly for final queued steps to physically toggle virtual GPIO pins on BOTH MCUs.
    thread::sleep(Duration::from_millis(120));
    assert!(!mcu.tel.is_shutdown.load(Ordering::Acquire), "mcu must stay healthy");
    assert!(!noz.tel.is_shutdown.load(Ordering::Acquire), "nozzle_mcu must stay healthy");

    // Exact single-step physical CoreXY + Z kinematic check:
    //   X=25mm, Y=15mm @ 80 steps/mm -> A=(25+15)*80=3200, B=(25-15)*80=800; Z=4mm @ 400=1600!
    {
        let p = mcu.tel.plant.lock().unwrap();
        assert_eq!(p.a_steps, 3200, "CoreXY A stepper exact physical step count");
        assert_eq!(p.b_steps, 800, "CoreXY B stepper exact physical step count");
        assert_eq!(p.z_steps, 1600, "Z stepper exact physical step count");
    }

    let x_edges = mcu.tel.edges(PB8);
    let y_edges = mcu.tel.edges(PB10);
    let z_edges = mcu.tel.edges(PB6);
    let z1_edges = mcu.tel.edges(k2mcu_core::board::PB12);
    let e_edges = noz.tel.edges(k2mcu_core::board::PB14);
    assert!(x_edges > 100, "stepper_x PB8 must toggle real step pulses (got {x_edges})");
    assert!(y_edges > 100, "stepper_y PB10 must toggle real step pulses (got {y_edges})");
    assert!(z_edges > 100, "stepper_z PB6 must toggle real step pulses (got {z_edges})");
    assert!(
        z1_edges > 100 && z_edges.abs_diff(z1_edges) <= 40,
        "dual-Z lockstep: z={z_edges}, z1={z1_edges}"
    );
    assert!(e_edges > 50, "extruder nozzle_mcu:PB14 must toggle real step pulses (got {e_edges})");

    // 2. Trigger thermistor open-circuit fault (`adc_12bit = 4095` -> above `max_value`!) on `nozzle_mcu`
    //    and verify `k2mcu-core`'s HARD `ShutdownReason::AdcOutOfRange` cuts hotend `PB8` LOW & `PB2` HIGH!
    noz.tel.adc_12bit.store(4095, Ordering::Release);
    let sd_deadline = Instant::now() + Duration::from_secs(3);
    while Instant::now() < sd_deadline {
        if noz.tel.is_shutdown.load(Ordering::Acquire) {
            break;
        }
        thread::sleep(Duration::from_millis(20));
    }
    assert!(
        noz.tel.is_shutdown.load(Ordering::Acquire),
        "thermistor open-circuit on nozzle_mcu must trigger hard k2mcu-core shutdown"
    );
    assert!(
        !noz.tel.octl_bit(PB8),
        "nozzle_mcu hard ADC shutdown MUST force hotend heater PB8 LOW"
    );
    assert!(
        noz.tel.octl_bit(PB2),
        "nozzle_mcu hard ADC shutdown MUST force extruder ~EN PB2 HIGH"
    );

    // Silence unused imports for safety-checked pin constants.
    let _ = (PA9, PB1, PB3, PB11);
    drop(host);
    drop(mcu);
    drop(noz);
    let _ = fs::remove_dir_all(&tmp_dir);
}

#[test]
fn k2klippy_m109_and_temperature_wait_flush_lookahead_without_stepper_too_far_in_past() {
    let run_id = NEXT_SIL_ID.fetch_add(1, Ordering::Relaxed);
    let tmp_dir = std::env::temp_dir().join(format!("k2mcu_sil_m109_{}_{}", std::process::id(), run_id));
    fs::create_dir_all(&tmp_dir).unwrap();
    let mcu_sock = tmp_dir.join("mcu.sock");
    let noz_sock = tmp_dir.join("noz.sock");

    let mcu = LiveK2McuServer::spawn::<3072>(mcu_sock.clone(), BoardProfile::MainGd32f303xe, 40.0, true);
    let noz = LiveK2McuServer::spawn::<1024>(noz_sock.clone(), BoardProfile::NozzleGd32f303xb, 88.0, false);

    let cfg_text = format!(
        "[mcu]\n\
         serial: {}\n\
         baud: 230400\n\
         [mcu nozzle_mcu]\n\
         serial: {}\n\
         baud: 230400\n\
         [printer]\n\
         kinematics: corexy\n\
         max_velocity: 300\n\
         max_accel: 5000\n\
         max_z_velocity: 20\n\
         max_z_accel: 500\n\
         [stepper_x]\n\
         step_pin: PB8\n\
         dir_pin: PB7\n\
         enable_pin: !PA9\n\
         microsteps: 16\n\
         rotation_distance: 40\n\
         endstop_pin: PA4\n\
         position_endstop: 0\n\
         position_max: 200\n\
         homing_speed: 30\n\
         [stepper_y]\n\
         step_pin: PB10\n\
         dir_pin: PB9\n\
         enable_pin: !PA9\n\
         microsteps: 16\n\
         rotation_distance: 40\n\
         endstop_pin: PA5\n\
         position_endstop: 0\n\
         position_max: 200\n\
         homing_speed: 30\n\
         [stepper_z]\n\
         step_pin: PB6\n\
         dir_pin: PB5\n\
         enable_pin: !PA9\n\
         microsteps: 16\n\
         rotation_distance: 8\n\
         endstop_pin: PB4\n\
         position_endstop: 0\n\
         position_max: 200\n\
         homing_speed: 10\n\
         [heater_bed]\n\
         heater_pin: PC8\n\
         sensor_type: EPCOS 100K B57560G104F\n\
         sensor_pin: PC4\n\
         min_temp: 0\n\
         max_temp: 120\n\
         control: pid\n\
         pid_Kp: 50.0\n\
         pid_Ki: 1.0\n\
         pid_Kd: 200.0\n\
         [extruder]\n\
         step_pin: nozzle_mcu:PB14\n\
         dir_pin: nozzle_mcu:PB13\n\
         enable_pin: !nozzle_mcu:PB2\n\
         microsteps: 16\n\
         rotation_distance: 33.5\n\
         nozzle_diameter: 0.8\n\
         filament_diameter: 1.75\n\
         heater_pin: nozzle_mcu:PB8\n\
         sensor_type: EPCOS 100K B57560G104F\n\
         sensor_pin: nozzle_mcu:PA0\n\
         min_temp: 0\n\
         max_temp: 320\n\
         min_extrude_temp: 170\n\
         control: pid\n\
         pid_Kp: 20.0\n\
         pid_Ki: 1.0\n\
         pid_Kd: 50.0\n",
        mcu_sock.display(),
        noz_sock.display(),
    );

    let cfg = KlipperConfig::parse_str(&cfg_text, Some(tmp_dir.as_path())).unwrap();
    let mut host = GCodeHost::new(cfg).unwrap();
    host.assemble_hardware().unwrap();
    host.set_ready();
    host.run_script("G28\nG90\n").unwrap();

    // Phase 1: ramp nozzle_mcu ADC smoothly 88 C -> 100 C over ~2.2 s while G1 -> M109 S100 (NO M400!) blocks.
    // Phase 2: once M109 completes, ramp 100 C -> 107 C over ~1.6 s while G1 -> TEMPERATURE_WAIT (NO M400!) blocks.
    let noz_tel = Arc::clone(&noz.tel);
    let phase2_go = Arc::new(AtomicBool::new(false));
    let phase2_go_th = Arc::clone(&phase2_go);
    let ramp = thread::spawn(move || {
        thread::sleep(Duration::from_millis(250));
        for step in 0..=24 {
            let t = (88.0 + (step as f64) * 0.5).min(100.0);
            noz_tel
                .adc_12bit
                .store(temp_c_to_single_12bit_adc(t), Ordering::Release);
            thread::sleep(Duration::from_millis(90));
        }
        // Hold exactly at 100.0 C until M109 finishes, then ramp to 107 C for TEMPERATURE_WAIT!
        let wait_dl = Instant::now() + Duration::from_secs(15);
        while !phase2_go_th.load(Ordering::Acquire) && Instant::now() < wait_dl {
            thread::sleep(Duration::from_millis(30));
        }
        for step in 1..=14 {
            let t = 100.0 + (step as f64) * 0.5;
            noz_tel
                .adc_12bit
                .store(temp_c_to_single_12bit_adc(t), Ordering::Release);
            thread::sleep(Duration::from_millis(110));
        }
    });

    // Regression: bare G1 immediately before M109 and TEMPERATURE_WAIT (zero M400 in between!)
    // must flush lookahead into NeedPrime so subsequent G1 moves never hit `Stepper too far in past`.
    host.run_script("G1 X30 Y20 F6000\nM109 S100\n")
        .expect("G1 -> M109 (no M400) must flush lookahead cleanly");
    phase2_go.store(true, Ordering::Release);
    host.run_script(
        "G1 X45 Y35 F6000\n\
         TEMPERATURE_WAIT SENSOR=extruder MINIMUM=105\n\
         G1 X20 Y15 F6000\n\
         M400\n",
    )
    .expect("G1 -> TEMPERATURE_WAIT -> G1 (no M400) must never hit Stepper too far in past");

    ramp.join().unwrap();
    thread::sleep(Duration::from_millis(100));
    assert!(!mcu.tel.is_shutdown.load(Ordering::Acquire), "mcu must stay healthy after M109/TEMPERATURE_WAIT");
    assert!(!noz.tel.is_shutdown.load(Ordering::Acquire), "nozzle_mcu must stay healthy");
    {
        let p = mcu.tel.plant.lock().unwrap();
        // Final pos (20, 15) @ 80 steps/mm -> A=(20+15)*80=2800, B=(20-15)*80=400!
        assert_eq!(p.a_steps, 2800, "exact CoreXY A step count after M109/TEMPERATURE_WAIT");
        assert_eq!(p.b_steps, 400, "exact CoreXY B step count after M109/TEMPERATURE_WAIT");
    }

    drop(host);
    drop(mcu);
    drop(noz);
    let _ = fs::remove_dir_all(&tmp_dir);
}

#[test]
fn k2klippy_resonance_vibration_sweep_paces_real_k2mcu_without_starvation() {
    let run_id = NEXT_SIL_ID.fetch_add(1, Ordering::Relaxed);
    let tmp_dir = std::env::temp_dir().join(format!("k2mcu_sil_res_{}_{}", std::process::id(), run_id));
    fs::create_dir_all(&tmp_dir).unwrap();
    let mcu_sock = tmp_dir.join("mcu.sock");
    let noz_sock = tmp_dir.join("noz.sock");

    let mcu = LiveK2McuServer::spawn::<3072>(mcu_sock.clone(), BoardProfile::MainGd32f303xe, 30.0, true);
    let noz = LiveK2McuServer::spawn::<1024>(noz_sock.clone(), BoardProfile::NozzleGd32f303xb, 30.0, false);

    let cfg_text = format!(
        "[mcu]\n\
         serial: {}\n\
         baud: 230400\n\
         [mcu nozzle_mcu]\n\
         serial: {}\n\
         baud: 230400\n\
         [printer]\n\
         kinematics: corexy\n\
         max_velocity: 300\n\
         max_accel: 5000\n\
         max_z_velocity: 20\n\
         max_z_accel: 500\n\
         [input_shaper]\n\
         shaper_type_x: mzv\n\
         shaper_freq_x: 52.0\n\
         shaper_type_y: zv\n\
         shaper_freq_y: 44.0\n\
         [lis2dw_k2]\n\
         cs_pin: nozzle_mcu:PA4\n\
         spi_speed: 5000000\n\
         axes_map: x,z,y\n\
         spi_software_sclk_pin: nozzle_mcu:PA5\n\
         spi_software_mosi_pin: nozzle_mcu:PA7\n\
         spi_software_miso_pin: nozzle_mcu:PA6\n\
         [resonance_tester]\n\
         accel_chip: lis2dw_k2\n\
         probe_points: 50, 50, 10\n\
         min_freq: 20\n\
         max_freq: 60\n\
         accel_per_hz: 60\n\
         hz_per_sec: 15\n\
         [stepper_x]\n\
         step_pin: PB8\n\
         dir_pin: PB7\n\
         enable_pin: !PA9\n\
         microsteps: 16\n\
         rotation_distance: 40\n\
         endstop_pin: PA4\n\
         position_endstop: 0\n\
         position_max: 200\n\
         homing_speed: 30\n\
         [stepper_y]\n\
         step_pin: PB10\n\
         dir_pin: PB9\n\
         enable_pin: !PA9\n\
         microsteps: 16\n\
         rotation_distance: 40\n\
         endstop_pin: PA5\n\
         position_endstop: 0\n\
         position_max: 200\n\
         homing_speed: 30\n\
         [stepper_z]\n\
         step_pin: PB6\n\
         dir_pin: PB5\n\
         enable_pin: !PA9\n\
         microsteps: 16\n\
         rotation_distance: 8\n\
         endstop_pin: PB4\n\
         position_endstop: 0\n\
         position_max: 200\n\
         homing_speed: 10\n",
        mcu_sock.display(),
        noz_sock.display(),
    );

    let cfg = KlipperConfig::parse_str(&cfg_text, Some(tmp_dir.as_path())).unwrap();
    let mut host = GCodeHost::new(cfg).unwrap();
    host.assemble_hardware().unwrap();
    host.set_ready();
    host.run_script("G28\nG90\nG1 X50 Y50 Z10 F6000\nM400\n").unwrap();

    let pre_x_edges = mcu.tel.edges(PB8);
    let pre_y_edges = mcu.tel.edges(PB10);
    // 20..60 Hz @ 15 Hz/s = ~2.7 s of real paced CoreXY Y vibration sweep (> 1.8 s lookahead cap!)
    host.run_script("TEST_RESONANCES AXIS=Y FREQ_START=20 FREQ_END=60 HZ_PER_SEC=15\n")
        .expect("paced TEST_RESONANCES AXIS=Y sweep must complete cleanly");

    assert!(
        !mcu.tel.is_shutdown.load(Ordering::Acquire),
        "mcu must not shutdown during paced resonance sweep (reason={})",
        mcu.tel.shutdown_reason.load(Ordering::Acquire)
    );
    assert!(mcu.tel.edges(PB8) > pre_x_edges + 200, "CoreXY A stepper must oscillate during Y sweep");
    assert!(mcu.tel.edges(PB10) > pre_y_edges + 200, "CoreXY B stepper must oscillate during Y sweep");

    // Verify velocity limits & input shaper were restored cleanly after sweep.
    let th_st = host.query_object_status("toolhead", 0.0).unwrap();
    assert!((th_st["max_velocity"].as_f64().unwrap() - 300.0).abs() < 1e-6);
    assert!((th_st["max_accel"].as_f64().unwrap() - 5000.0).abs() < 1e-6);

    drop(host);
    drop(mcu);
    drop(noz);
    let _ = fs::remove_dir_all(&tmp_dir);
}

#[test]
fn k2klippy_mcu_version_exposure_pause_resume_and_dense_arcs_sil() {
    let run_id = NEXT_SIL_ID.fetch_add(1, Ordering::Relaxed);
    let tmp_dir = std::env::temp_dir().join(format!("k2mcu_sil_arc_{}_{}", std::process::id(), run_id));
    fs::create_dir_all(&tmp_dir).unwrap();
    let mcu_sock = tmp_dir.join("mcu.sock");
    let noz_sock = tmp_dir.join("noz.sock");

    let mcu = LiveK2McuServer::spawn::<3072>(mcu_sock.clone(), BoardProfile::MainGd32f303xe, 25.0, true);
    let noz = LiveK2McuServer::spawn::<1024>(noz_sock.clone(), BoardProfile::NozzleGd32f303xb, 210.0, false);

    let cfg_text = format!(
        "[mcu]\n\
         serial: {}\n\
         baud: 230400\n\
         [mcu nozzle_mcu]\n\
         serial: {}\n\
         baud: 230400\n\
         [printer]\n\
         kinematics: corexy\n\
         max_velocity: 300\n\
         max_accel: 6000\n\
         max_z_velocity: 20\n\
         max_z_accel: 500\n\
         [gcode_arcs]\n\
         resolution: 0.25\n\
         [pause_resume]\n\
         [stepper_x]\n\
         step_pin: PB8\n\
         dir_pin: PB7\n\
         enable_pin: !PA9\n\
         microsteps: 16\n\
         rotation_distance: 40\n\
         endstop_pin: PA4\n\
         position_endstop: 0\n\
         position_max: 200\n\
         homing_speed: 30\n\
         [stepper_y]\n\
         step_pin: PB10\n\
         dir_pin: PB9\n\
         enable_pin: !PA9\n\
         microsteps: 16\n\
         rotation_distance: 40\n\
         endstop_pin: PA5\n\
         position_endstop: 0\n\
         position_max: 200\n\
         homing_speed: 30\n\
         [stepper_z]\n\
         step_pin: PB6\n\
         dir_pin: PB5\n\
         enable_pin: !PA9\n\
         microsteps: 16\n\
         rotation_distance: 8\n\
         endstop_pin: PB4\n\
         position_endstop: 0\n\
         position_max: 200\n\
         homing_speed: 10\n\
         [extruder]\n\
         step_pin: nozzle_mcu:PB5\n\
         dir_pin: nozzle_mcu:PB4\n\
         enable_pin: !nozzle_mcu:PB2\n\
         microsteps: 16\n\
         rotation_distance: 8\n\
         nozzle_diameter: 0.8\n\
         filament_diameter: 1.75\n\
         heater_pin: nozzle_mcu:PB8\n\
         sensor_type: EPCOS 100K B57560G104F\n\
         sensor_pin: nozzle_mcu:PA0\n\
         control: pid\n\
         pid_Kp: 22.2\n\
         pid_Ki: 1.08\n\
         pid_Kd: 114.0\n\
         min_temp: 0\n\
         max_temp: 300\n\
         min_extrude_temp: 170\n",
        mcu_sock.display(),
        noz_sock.display(),
    );

    let cfg = KlipperConfig::parse_str(&cfg_text, Some(tmp_dir.as_path())).unwrap();
    let mut host = GCodeHost::new(cfg).unwrap();
    host.assemble_hardware().unwrap();
    host.set_ready();

    // 1. Verify Moonraker `mcu` / `mcu nozzle_mcu` status exposes real top-level `identify` version & build_versions!
    let mcu_st = host.query_object_status("mcu", 0.0).unwrap();
    let noz_st = host.query_object_status("mcu nozzle_mcu", 0.0).unwrap();
    assert_eq!(mcu_st["mcu_version"], "k2mcu-fw-0.1.0-mcu0-gd32f303xe");
    assert_eq!(noz_st["mcu_version"], "k2mcu-fw-0.1.0-noz0-gd32f303xb");
    assert_eq!(mcu_st["mcu_build_versions"], "rustc k2mcu-fw thumbv7em-none-eabi");
    assert_eq!(noz_st["mcu_build_versions"], "rustc k2mcu-fw thumbv7em-none-eabi");

    // 2. Dense G2/G3 arc extrusion + PAUSE + wait + RESUME + follow-up G1 across both real k2mcu-core engines!
    host.run_script(
        "G28\n\
         G90\n\
         M83\n\
         G1 X40 Y40 Z0.32 F9000\n\
         G2 X60 Y40 I10 J0 E2.0 F4800\n\
         G3 X40 Y40 I-10 J0 E2.0 F4800\n\
         G2 X60 Y40 I10 J0 E2.0 F4800\n\
         PAUSE\n",
    )
    .expect("dense G2/G3 arcs + PAUSE must succeed without Stepper too far in past");

    thread::sleep(Duration::from_millis(600));
    host.run_script(
        "RESUME\n\
         G1 X50 Y50 E1.5 F4800\n\
         M400\n",
    )
    .expect("RESUME + post-pause extrusion must succeed cleanly");

    assert!(!mcu.tel.is_shutdown.load(Ordering::Acquire), "mcu must stay healthy across arcs & PAUSE/RESUME");
    assert!(!noz.tel.is_shutdown.load(Ordering::Acquire), "nozzle_mcu must stay healthy across arcs & PAUSE/RESUME");
    {
        let p = mcu.tel.plant.lock().unwrap();
        // Final pos (50, 50) @ 80 steps/mm -> A=(50+50)*80=8000, B=(50-50)*80=0!
        assert_eq!(p.a_steps, 8000, "exact CoreXY A step count after G2/G3 + PAUSE/RESUME");
        assert_eq!(p.b_steps, 0, "exact CoreXY B step count after G2/G3 + PAUSE/RESUME");
    }
    assert!(noz.tel.edges(k2mcu_core::board::PB5) > 200, "extruder must emit real steps on nozzle_mcu across arcs + resume");

    drop(host);
    drop(mcu);
    drop(noz);
    let _ = fs::remove_dir_all(&tmp_dir);
}

#[test]
fn k2klippy_load_filament_m109_long_wait_and_purge_never_hits_stepper_too_far_in_past() {
    let run_id = NEXT_SIL_ID.fetch_add(1, Ordering::Relaxed);
    let tmp_dir = std::env::temp_dir().join(format!("k2mcu_sil_load_{}_{}", std::process::id(), run_id));
    fs::create_dir_all(&tmp_dir).unwrap();
    let mcu_sock = tmp_dir.join("mcu.sock");
    let noz_sock = tmp_dir.join("noz.sock");

    let mcu = LiveK2McuServer::spawn_with_skew::<3072>(
        mcu_sock.clone(),
        BoardProfile::MainGd32f303xe,
        30.0,
        true,
        0.0,
    );
    // Inject +400 ppm oscillator skew on nozzle_mcu so stale SecondarySync would drift visibly.
    let noz = LiveK2McuServer::spawn_with_skew::<1408>(
        noz_sock.clone(),
        BoardProfile::NozzleGd32f303xb,
        88.0,
        false,
        400.0,
    );

    let cfg_text = format!(
        "[mcu]\n\
         serial: {}\n\
         baud: 230400\n\
         [mcu nozzle_mcu]\n\
         serial: {}\n\
         baud: 230400\n\
         [printer]\n\
         kinematics: corexy\n\
         max_velocity: 300\n\
         max_accel: 5000\n\
         max_z_velocity: 20\n\
         max_z_accel: 500\n\
         [stepper_x]\n\
         step_pin: PB8\n\
         dir_pin: PB7\n\
         enable_pin: !PA9\n\
         microsteps: 16\n\
         rotation_distance: 40\n\
         endstop_pin: PA4\n\
         position_endstop: 0\n\
         position_max: 200\n\
         homing_speed: 30\n\
         [stepper_y]\n\
         step_pin: PB10\n\
         dir_pin: PB9\n\
         enable_pin: !PA9\n\
         microsteps: 16\n\
         rotation_distance: 40\n\
         endstop_pin: PA5\n\
         position_endstop: 0\n\
         position_max: 200\n\
         homing_speed: 30\n\
         [stepper_z]\n\
         step_pin: PB6\n\
         dir_pin: PB5\n\
         enable_pin: !PA9\n\
         microsteps: 16\n\
         rotation_distance: 8\n\
         endstop_pin: PB4\n\
         position_endstop: 0\n\
         position_max: 200\n\
         homing_speed: 10\n\
         [extruder]\n\
         step_pin: nozzle_mcu:PB5\n\
         dir_pin: !nozzle_mcu:PB4\n\
         enable_pin: !nozzle_mcu:PB2\n\
         microsteps: 16\n\
         rotation_distance: 6.9\n\
         nozzle_diameter: 0.4\n\
         filament_diameter: 1.75\n\
         max_extrude_only_distance: 1000\n\
         heater_pin: nozzle_mcu:PB8\n\
         sensor_type: EPCOS 100K B57560G104F\n\
         sensor_pin: nozzle_mcu:PA0\n\
         min_temp: 0\n\
         max_temp: 320\n\
         min_extrude_temp: 90\n\
         control: pid\n\
         pid_Kp: 20.0\n\
         pid_Ki: 1.0\n\
         pid_Kd: 50.0\n",
        mcu_sock.display(),
        noz_sock.display(),
    );

    let cfg = KlipperConfig::parse_str(&cfg_text, Some(tmp_dir.as_path())).unwrap();
    let mut host = GCodeHost::new(cfg).unwrap();
    host.assemble_hardware().unwrap();
    host.set_ready();
    host.run_script("G28\nG90\n").unwrap();

    let last_sync_before = host.mcu_last_sync_time("nozzle_mcu").unwrap();

    // Hold M109 S100 for ~2.6 s (spanning >2 CLOCK_POLL_INTERVAL ticks) before long purge.
    let noz_tel = Arc::clone(&noz.tel);
    let ramp = thread::spawn(move || {
        thread::sleep(Duration::from_millis(200));
        for step in 0..=24 {
            let t = (88.0 + (step as f64) * 0.5).min(100.0);
            noz_tel
                .adc_12bit
                .store(temp_c_to_single_12bit_adc(t), Ordering::Release);
            thread::sleep(Duration::from_millis(100));
        }
    });

    host.run_script("M109 S100\n").unwrap();
    ramp.join().unwrap();

    let last_sync_after = host.mcu_last_sync_time("nozzle_mcu").unwrap();
    assert!(
        last_sync_after > last_sync_before + 1.5,
        "SecondarySync must keep calibrating during M109 (before={last_sync_before:.3}, after={last_sync_after:.3})"
    );

    // Execute real K2 Plus LOAD_FILAMENT-shaped purge sequence (rotation_distance=6.9 -> 463.77 steps/mm):
    // G1 E10 F120 (5 s) + G1 E15 F300 (3 s) + G1 E-2 F1800 (0.067 s) + M400 (~12,522 steps, ~25,044 edges).
    host.run_script(
        "M83\n\
         G1 E0.010 F60\n\
         G1 E10 F120\n\
         G1 E15 F300\n\
         G1 E-2 F1800\n\
         M400\n",
    )
    .expect("long M109 + multi-second purge with skewed nozzle_mcu must never hit Stepper too far in past");

    assert!(!mcu.tel.is_shutdown.load(Ordering::Acquire), "mcu must stay healthy after load purge");
    assert!(!noz.tel.is_shutdown.load(Ordering::Acquire), "nozzle_mcu must stay healthy after load purge");
    let edges = noz.tel.edges(k2mcu_core::board::PB5);
    assert!(
        edges >= 20_000,
        "expected >= 20000 PB5 step toggle edges for 27 mm @ 463.77 steps/mm, got {edges}"
    );

    drop(host);
    drop(mcu);
    drop(noz);
    let _ = fs::remove_dir_all(&tmp_dir);
}
