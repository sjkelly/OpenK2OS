//! Multi-MCU Host Manager, Serial/Socket/Null Transport, Pin Resolver, GPIO/PWM,
//! ADC/Thermistors (including GD32F303 `temperature_mcu`), PID Heaters (including
//! K2 `>280 °C` `high_temp` gain switching & `PID_CALIBRATE` autotune), Thermal
//! Runaway Watchdog (`VerifyHeater`), Buttons/Filament Sensor, and Fans/Tachometers.

use std::collections::BTreeMap;
use std::ffi::{c_char, CStr, CString};
use std::fmt;
use std::fs;
use std::os::unix::io::IntoRawFd;
use std::os::unix::net::UnixStream;
use std::ptr;
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex, RwLock};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use k2chelper::{
    get_monotonic, serialqueue_alloc, serialqueue_alloc_commandqueue, serialqueue_exit,
    serialqueue_free, serialqueue_free_commandqueue, serialqueue_get_stats, serialqueue_pull,
    serialqueue_send, serialqueue_set_clock_est, serialqueue_set_receive_window,
    serialqueue_set_wire_frequency, CommandQueue, PullQueueMessage, SerialQueue, SQT_DEBUGFILE,
    SQT_UART,
};
use rustc_hash::FxHashMap;

use crate::clocksync::{ClockSync, McuClockSync, INITIAL_CLOCK_SAMPLES};
use crate::msgproto::{compute_config_crc, MessageParser, MsgProtoError, ParsedMessage};

pub const KELVIN_TO_CELSIUS: f64 = -273.15;
pub const AMBIENT_TEMP: f64 = 25.0;
pub const PID_PARAM_BASE: f64 = 255.0;
pub const PID_SETTLE_DELTA: f64 = 1.0;
pub const PID_SETTLE_SLOPE: f64 = 0.1;
pub const TUNE_PID_DELTA: f64 = 2.5;
/// Heater PWM `max_duration` watchdog and refresh horizon (`MAX_HEAT_TIME` in `heaters.py`).
pub const MAX_HEAT_TIME: f64 = 3.0;
/// Minimum heater PWM delta (as a fraction of `max_power`) worth sending early (`heaters.py`).
pub const MIN_PWM_CHANGE_RATIO: f64 = 0.05;

pub const ADC_SAMPLE_TIME: f64 = 0.001;
pub const ADC_SAMPLE_COUNT: u32 = 8;
pub const ADC_REPORT_TIME: f64 = 0.300;
pub const ADC_RANGE_CHECK_COUNT: u32 = 4;

// ============================================================================
// Errors
// ============================================================================

#[derive(Debug, Clone, PartialEq)]
pub enum McuError {
    Io(String),
    Protocol(MsgProtoError),
    Timeout(String),
    PinError(String),
    ConfigError(String),
    ConfigCrcMismatch {
        mcu: String,
        expected: u32,
        actual: u32,
    },
    FirmwareShutdown {
        mcu: String,
        reason: String,
    },
    ThermalFault {
        heater: String,
        reason: String,
    },
}

impl fmt::Display for McuError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "MCU I/O error: {e}"),
            Self::Protocol(e) => write!(f, "MCU protocol error: {e}"),
            Self::Timeout(e) => write!(f, "MCU timeout: {e}"),
            Self::PinError(e) => write!(f, "Pin error: {e}"),
            Self::ConfigError(e) => write!(f, "Config error: {e}"),
            Self::ConfigCrcMismatch {
                mcu,
                expected,
                actual,
            } => write!(
                f,
                "MCU '{mcu}' config CRC mismatch: expected {expected}, firmware reported {actual}"
            ),
            Self::FirmwareShutdown { mcu, reason } => {
                write!(f, "MCU '{mcu}' is shutdown: {reason}")
            }
            Self::ThermalFault { heater, reason } => {
                write!(f, "Heater '{heater}' thermal fault: {reason}")
            }
        }
    }
}

impl std::error::Error for McuError {}

impl From<MsgProtoError> for McuError {
    fn from(value: MsgProtoError) -> Self {
        Self::Protocol(value)
    }
}

// ============================================================================
// Pin Expression Parser & PinResolver (`klippy/pins.py`)
// ============================================================================

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PinParams {
    pub chip_name: String,
    pub pin: String,
    pub invert: bool,
    /// `1` for `^` (pullup), `-1` for `~` (pulldown), `0` for none
    pub pullup: i32,
}

impl PinParams {
    /// Parse a Klipper pin specification: `[!][^][~][<chip_name>:]<pin_name>`
    /// (prefixes `!`, `^`, `~` may appear in any order before `<chip>:` or before `<pin>`).
    pub fn parse(spec: &str, can_invert: bool, can_pullup: bool) -> Result<Self, McuError> {
        let mut s = spec.trim();
        let mut invert = false;
        let mut pullup: i32 = 0;

        let strip_prefixes = |cur: &mut &str, inv: &mut bool, pu: &mut i32| -> Result<(), McuError> {
            loop {
                if let Some(rest) = cur.strip_prefix('!') {
                    if !can_invert {
                        return Err(McuError::PinError(format!(
                            "Pin '{spec}' does not support '!' inversion"
                        )));
                    }
                    *inv = !*inv;
                    *cur = rest.trim_start();
                } else if let Some(rest) = cur.strip_prefix('^') {
                    if !can_pullup || *pu != 0 {
                        return Err(McuError::PinError(format!(
                            "Pin '{spec}' invalid '^' pullup modifier"
                        )));
                    }
                    *pu = 1;
                    *cur = rest.trim_start();
                } else if let Some(rest) = cur.strip_prefix('~') {
                    if !can_pullup || *pu != 0 {
                        return Err(McuError::PinError(format!(
                            "Pin '{spec}' invalid '~' pulldown modifier"
                        )));
                    }
                    *pu = -1;
                    *cur = rest.trim_start();
                } else {
                    break;
                }
            }
            Ok(())
        };

        strip_prefixes(&mut s, &mut invert, &mut pullup)?;
        let (chip_name, mut pin_part) = if let Some((chip, rest)) = s.split_once(':') {
            (chip.trim().to_string(), rest.trim())
        } else {
            ("mcu".to_string(), s)
        };
        strip_prefixes(&mut pin_part, &mut invert, &mut pullup)?;

        if chip_name.is_empty() || pin_part.is_empty() || pin_part.contains([':', '!', '^', '~', ' ']) {
            return Err(McuError::PinError(format!("Invalid pin specification '{spec}'")));
        }

        Ok(Self {
            chip_name,
            pin: pin_part.to_string(),
            invert,
            pullup,
        })
    }
}

#[derive(Debug, Clone, Default)]
pub struct PinResolver {
    pub validate_aliases: bool,
    pub reserved_pins: FxHashMap<String, String>,
    pub aliases: FxHashMap<String, String>,
    pub active_pins: FxHashMap<String, String>,
}

impl PinResolver {
    pub fn new(validate_aliases: bool) -> Self {
        Self {
            validate_aliases,
            reserved_pins: FxHashMap::default(),
            aliases: FxHashMap::default(),
            active_pins: FxHashMap::default(),
        }
    }

    pub fn reserve_pin(&mut self, pin: &str, reserve_name: &str) -> Result<(), McuError> {
        if let Some(prev) = self.reserved_pins.get(pin) {
            if prev != reserve_name {
                return Err(McuError::PinError(format!(
                    "Pin {pin} reserved for {reserve_name} - can't reserve for {prev}"
                )));
            }
        }
        self.reserved_pins
            .insert(pin.to_string(), reserve_name.to_string());
        Ok(())
    }

    pub fn alias_pin(&mut self, alias: &str, real_pin: &str) -> Result<(), McuError> {
        if real_pin.contains([':', '!', '^', '~', ' ']) {
            return Err(McuError::PinError(format!("Invalid pin alias '{real_pin}'")));
        }
        let resolved = self
            .aliases
            .get(real_pin)
            .cloned()
            .unwrap_or_else(|| real_pin.to_string());
        self.aliases.insert(alias.to_string(), resolved.clone());
        for v in self.aliases.values_mut() {
            if v == alias {
                *v = resolved.clone();
            }
        }
        Ok(())
    }

    /// Rewrite any `*pin=<alias>` tokens in an MCU config command and verify no reserved pins
    /// are used (`pins.py:PinResolver.update_command`).
    pub fn update_command(&mut self, cmd: &str) -> Result<String, McuError> {
        let mut parts = cmd.split_whitespace();
        let Some(cmd_name) = parts.next() else {
            return Ok(String::new());
        };
        let mut out = cmd_name.to_string();
        for tok in parts {
            out.push(' ');
            if let Some((k, v)) = tok.split_once('=') {
                if k == "pin" || k.ends_with("_pin") {
                    let resolved = self
                        .aliases
                        .get(v)
                        .cloned()
                        .unwrap_or_else(|| v.to_string());
                    if let Some(res_by) = self.reserved_pins.get(&resolved) {
                        return Err(McuError::PinError(format!(
                            "pin {v} is reserved for {res_by}"
                        )));
                    }
                    if let Some(prev_cmd) = self.active_pins.get(&resolved) {
                        if prev_cmd != cmd && self.validate_aliases && prev_cmd != "shared" {
                            // Note: shared enable pins explicitly mark `"shared"` or use a single OID
                        }
                    } else {
                        self.active_pins.insert(resolved.clone(), cmd.to_string());
                    }
                    out.push_str(k);
                    out.push('=');
                    out.push_str(&resolved);
                    continue;
                }
            }
            out.push_str(tok);
        }
        Ok(out)
    }
}

/// A pin claimed through [`PinRegistry::lookup_pin`], with the share class it was claimed under.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ActivePin {
    pub params: PinParams,
    pub share_type: Option<String>,
}

/// Top-level pin registry supporting `[multi_pin <name>]`, shared enable pins, and
/// `[duplicate_pin_override] pins:` (`allow_multi_use_pin`, e.g. K2 Plus `PC5` shared by
/// `[temperature_sensor chamber_temperature]` and the chamber heater).
#[derive(Debug, Clone, Default)]
pub struct PinRegistry {
    pub multi_pins: FxHashMap<String, Vec<String>>,
    pub active_pins: FxHashMap<(String, String), ActivePin>,
    pub allow_multi_use_pins: rustc_hash::FxHashSet<(String, String)>,
}

impl PinRegistry {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn register_multi_pin(&mut self, name: &str, pins: Vec<String>) -> Result<(), McuError> {
        if pins.is_empty() {
            return Err(McuError::PinError(format!(
                "multi_pin '{name}' must specify at least one pin"
            )));
        }
        self.multi_pins.insert(name.to_string(), pins);
        Ok(())
    }

    /// Permit `spec` (e.g. `"PC5"` or `"nozzle_mcu:PA0"`) to be claimed by several config
    /// sections (`PrinterPins.allow_multi_use_pin` / `[duplicate_pin_override]`).
    pub fn allow_multi_use_pin(&mut self, spec: &str) -> Result<(), McuError> {
        let p = PinParams::parse(spec, true, true)?;
        self.allow_multi_use_pins.insert((p.chip_name, p.pin));
        Ok(())
    }

    /// Parse a `[duplicate_pin_override] pins:` value (comma / newline separated).
    pub fn apply_duplicate_pin_override(&mut self, pins_value: &str) -> Result<(), McuError> {
        for spec in pins_value
            .split([',', '\n'])
            .map(str::trim)
            .filter(|p| !p.is_empty())
        {
            self.allow_multi_use_pin(spec)?;
        }
        Ok(())
    }

    /// Expand a pin specification into 1 or more physical `PinParams` (expanding `multi_pin:<name>`).
    pub fn expand_pins(
        &self,
        spec: &str,
        can_invert: bool,
        can_pullup: bool,
    ) -> Result<Vec<PinParams>, McuError> {
        let parsed = PinParams::parse(spec, can_invert, can_pullup)?;
        if parsed.chip_name == "multi_pin" {
            if parsed.pullup != 0 {
                return Err(McuError::PinError(format!(
                    "pullup not supported on multi_pin '{spec}'"
                )));
            }
            let members = self.multi_pins.get(&parsed.pin).ok_or_else(|| {
                McuError::PinError(format!("Unknown multi_pin '{}'", parsed.pin))
            })?;
            let mut out = Vec::with_capacity(members.len());
            for m in members {
                let mut mp = PinParams::parse(m, can_invert, false)?;
                if parsed.invert {
                    mp.invert = !mp.invert;
                }
                out.push(mp);
            }
            Ok(out)
        } else {
            Ok(vec![parsed])
        }
    }

    /// Claim a pin (`PrinterPins.lookup_pin`). A second claim succeeds only when the pin was
    /// whitelisted via [`PinRegistry::allow_multi_use_pin`] or both claims share the same
    /// `share_type`; either way both claims must agree on `!` / `^` / `~` polarity, and the
    /// FIRST claim's params are returned so all users drive the identical physical pin.
    pub fn lookup_pin(
        &mut self,
        spec: &str,
        can_invert: bool,
        can_pullup: bool,
        share_type: Option<&str>,
    ) -> Result<PinParams, McuError> {
        let params = PinParams::parse(spec, can_invert, can_pullup)?;
        if params.chip_name == "probe" && params.pin == "z_virtual_endstop" {
            return Ok(params);
        }
        let key = (params.chip_name.clone(), params.pin.clone());
        if let Some(existing) = self.active_pins.get(&key) {
            let allowed = self.allow_multi_use_pins.contains(&key)
                || matches!(
                    (existing.share_type.as_deref(), share_type),
                    (Some(a), Some(b)) if a == b
                );
            if !allowed {
                return Err(McuError::PinError(format!(
                    "pin {}:{} used multiple times in config",
                    params.chip_name, params.pin
                )));
            }
            if existing.params.invert != params.invert || existing.params.pullup != params.pullup
            {
                return Err(McuError::PinError(format!(
                    "Shared pin {}:{} must have same polarity",
                    params.chip_name, params.pin
                )));
            }
            return Ok(existing.params.clone());
        }
        self.active_pins.insert(
            key,
            ActivePin {
                params: params.clone(),
                share_type: share_type.map(ToString::to_string),
            },
        );
        Ok(params)
    }

    /// `true` once `spec`'s physical pin has been claimed at least once.
    pub fn is_claimed(&self, spec: &str) -> bool {
        PinParams::parse(spec, true, true)
            .map(|p| self.active_pins.contains_key(&(p.chip_name, p.pin)))
            .unwrap_or(false)
    }
}

// ============================================================================
// Serial / Socket / Null Transport & `k2chelper::SerialQueue` Wrapper
// ============================================================================

#[derive(Debug, Clone)]
pub enum McuTransport {
    Uart {
        path: String,
        baud: u32,
    },
    UnixSocket {
        path: String,
    },
    RawFd {
        fd: i32,
        fd_type: u8,
        client_id: i32,
        own_fd: bool,
    },
    SimulatedNull {
        dict_json: Option<String>,
        mcu_freq: f64,
    },
}

/// Received MCU message along with wire send/receive monotonic timestamps.
#[derive(Debug, Clone)]
pub struct WireResponse {
    pub msg: ParsedMessage,
    pub sent_time: f64,
    pub receive_time: f64,
}

type ResponseCallback = Arc<dyn Fn(WireResponse) + Send + Sync>;

struct AckWaitTable {
    completed: Mutex<FxHashMap<u64, (f64, f64)>>,
    cv: Condvar,
}

/// Configure a raw Linux UART file descriptor (`CS8 | CLOCAL | CREAD`, non-blocking, `O_CLOEXEC`)
/// supporting standard bauds (`9600`..`1000000`, incl. `230400`) and custom Linux `termios2`
/// `BOTHER` bauds (such as `250000`).
/// Extract an integer counter (e.g. `bytes_invalid`) from Klipper's `serialqueue_get_stats` line.
pub(crate) fn parse_serial_stat_u64(stats: &str, key: &str) -> u64 {
    stats
        .split_whitespace()
        .find_map(|tok| tok.strip_prefix(key)?.strip_prefix('=')?.parse().ok())
        .unwrap_or(0)
}

/// Choose the UART baud rate for an `identify` retry attempt.
///
/// Creality GD32F303 (`mcu0_140_G32` / `noz0_130_G30`) UART bootloaders stay silent for up to
/// ~16 s after `reset` (`SCB_AIRCR`), during which `identify` probes time out with `0` RX bytes.
/// Dropping to legacy `230,400` on attempt 1 causes `mcu0` to exit its bootloader straight into a
/// `230,400` probe and permanently lock auto-baud down to `230,400`.
///
/// Therefore, keep the configured high-speed baud across the entire bootloader window
/// (`min(18 s, budget - 7 s)`) whenever the link is silent (`bytes_invalid < 64`), and only step
/// through lower fallback tiers (`[625k, 230.4k]` then back to `configured_baud`) either:
/// - immediately when a continuous wrong-baud RX stream (`bytes_invalid >= 64`) proves an
///   already-running warm/legacy MCU is actively transmitting, or
/// - once the bootloader hold window expires with still no high-speed response.
pub(crate) fn select_identify_retry_baud(
    configured_baud: u32,
    fallback_step: usize,
    elapsed: Duration,
    budget: Duration,
    saw_warm_rx_stream: bool,
) -> (u32, bool) {
    if configured_baud == 230_400 {
        return (230_400, false);
    }
    let fallback_after = budget
        .saturating_sub(Duration::from_secs(7))
        .min(Duration::from_secs(18));
    if !saw_warm_rx_stream && elapsed < fallback_after {
        return (configured_baud, false);
    }
    let mut fallback_cycle = Vec::with_capacity(3);
    if configured_baud > 625_000 {
        fallback_cycle.push(625_000);
    }
    fallback_cycle.push(230_400);
    fallback_cycle.push(configured_baud);
    let next = fallback_cycle[fallback_step % fallback_cycle.len()];
    (next, true)
}

pub fn open_raw_uart(path: &str, baud: u32) -> Result<i32, McuError> {
    let c_path =
        CString::new(path).map_err(|_| McuError::Io(format!("invalid UART path '{path}'")))?;
    let fd = unsafe {
        libc::open(
            c_path.as_ptr(),
            libc::O_RDWR | libc::O_NOCTTY | libc::O_NONBLOCK | libc::O_CLOEXEC,
        )
    };
    if fd < 0 {
        return Err(McuError::Io(format!(
            "open('{path}') failed: {}",
            std::io::Error::last_os_error()
        )));
    }
    if let Err(e) = configure_raw_termios(fd, baud) {
        unsafe {
            libc::close(fd);
        }
        return Err(e);
    }
    Ok(fd)
}

pub fn configure_raw_termios(fd: i32, baud: u32) -> Result<(), McuError> {
    unsafe {
        let mut tio: libc::termios = std::mem::zeroed();
        if libc::tcgetattr(fd, &mut tio) != 0 {
            return Err(McuError::Io(format!(
                "tcgetattr failed: {}",
                std::io::Error::last_os_error()
            )));
        }
        libc::cfmakeraw(&mut tio);
        tio.c_cflag &= !(libc::PARENB | libc::CSTOPB | libc::CSIZE | libc::CRTSCTS);
        tio.c_cflag |= libc::CS8 | libc::CLOCAL | libc::CREAD;
        tio.c_cc[libc::VMIN] = 0;
        tio.c_cc[libc::VTIME] = 0;

        let std_speed = match baud {
            9600 => Some(libc::B9600),
            19200 => Some(libc::B19200),
            38400 => Some(libc::B38400),
            57600 => Some(libc::B57600),
            115200 => Some(libc::B115200),
            230400 => Some(libc::B230400),
            460800 => Some(libc::B460800),
            500000 => Some(libc::B500000),
            921600 => Some(libc::B921600),
            1000000 => Some(libc::B1000000),
            _ => None,
        };

        if let Some(spd) = std_speed {
            libc::cfsetispeed(&mut tio, spd);
            libc::cfsetospeed(&mut tio, spd);
            if libc::tcsetattr(fd, libc::TCSANOW, &tio) != 0 {
                return Err(McuError::Io(format!(
                    "tcsetattr({baud}) failed: {}",
                    std::io::Error::last_os_error()
                )));
            }
            libc::tcflush(fd, libc::TCIOFLUSH);
            return Ok(());
        }

        // Non-POSIX baud rate (e.g. 250000): configure base raw flags then set `BOTHER` via `TCGETS2`/`TCSETS2`.
        if libc::tcsetattr(fd, libc::TCSANOW, &tio) != 0 {
            return Err(McuError::Io(format!(
                "tcsetattr base failed: {}",
                std::io::Error::last_os_error()
            )));
        }

        #[repr(C)]
        struct Termios2 {
            c_iflag: u32,
            c_oflag: u32,
            c_cflag: u32,
            c_lflag: u32,
            c_line: u8,
            c_cc: [u8; 19],
            c_ispeed: u32,
            c_ospeed: u32,
        }
        const CBAUD_MASK: u32 = 0o010017;
        const BOTHER_FLAG: u32 = 0o010000;
        const TCGETS2_REQ: libc::c_ulong = 0x802c_542a;
        const TCSETS2_REQ: libc::c_ulong = 0x402c_542b;

        let mut tio2: Termios2 = std::mem::zeroed();
        if libc::ioctl(fd, TCGETS2_REQ as _, &mut tio2) != 0 {
            return Err(McuError::Io(format!(
                "TCGETS2({baud}) failed: {}",
                std::io::Error::last_os_error()
            )));
        }
        tio2.c_cflag &= !CBAUD_MASK;
        tio2.c_cflag |= BOTHER_FLAG;
        tio2.c_ispeed = baud;
        tio2.c_ospeed = baud;
        if libc::ioctl(fd, TCSETS2_REQ as _, &tio2) != 0 {
            return Err(McuError::Io(format!(
                "TCSETS2({baud}) failed: {}",
                std::io::Error::last_os_error()
            )));
        }
        libc::tcflush(fd, libc::TCIOFLUSH);
        Ok(())
    }
}

struct ShutdownState {
    flag: AtomicBool,
    reason: Mutex<Option<String>>,
    cv: Condvar,
}

impl ShutdownState {
    fn new() -> Self {
        Self {
            flag: AtomicBool::new(false),
            reason: Mutex::new(None),
            cv: Condvar::new(),
        }
    }

    fn reset(&self) {
        self.flag.store(false, Ordering::Release);
        *self.reason.lock().unwrap() = None;
    }
}

/// Thread-safe wrapper around `k2chelper::SerialQueue` + background `serialqueue_pull` dispatcher.
pub struct McuSerial {
    pub name: String,
    fd: AtomicI32,
    own_fd: bool,
    pub is_fileoutput: bool,
    /// Guarded `SerialQueue` pointer: senders take a brief `.read()`, while `disconnect()` /
    /// `reset_session()` takes `.write()` only for `serialqueue_free` / swap.
    sq: RwLock<*mut SerialQueue>,
    default_cq: *mut CommandQueue,
    extra_cqs: Mutex<Vec<usize>>,
    next_notify_id: AtomicU64,
    acks: Arc<AckWaitTable>,
    handlers: Arc<RwLock<FxHashMap<(String, Option<u32>), ResponseCallback>>>,
    output_log: Arc<Mutex<Vec<String>>>,
    pub msgparser: Arc<RwLock<MessageParser>>,
    shutdown: Arc<ShutdownState>,
    closed: AtomicBool,
    pull_thread: Mutex<Option<JoinHandle<()>>>,
    clock_poll_stop: Arc<(Mutex<bool>, Condvar)>,
    clock_poll_thread: Mutex<Option<JoinHandle<()>>>,
}

// SAFETY: `SerialQueue` and `CommandQueue` in `k2chelper` are internally synchronized
// via `PthreadMutex` and designed for multi-threaded send/pull across threads.
unsafe impl Send for McuSerial {}
unsafe impl Sync for McuSerial {}

impl McuSerial {
    fn open_transport_fd(
        transport: &McuTransport,
    ) -> Result<(i32, u8, i32, bool, bool, Option<String>), McuError> {
        match transport {
            McuTransport::Uart { path, baud } => {
                if path == "/dev/null" {
                    let null_fd = open_dev_null()?;
                    Ok((
                        null_fd,
                        SQT_DEBUGFILE,
                        0,
                        true,
                        true,
                        Some(default_simulated_dict_json()),
                    ))
                } else {
                    let fd = open_raw_uart(path, *baud)?;
                    Ok((fd, SQT_UART, 0, true, false, None))
                }
            }
            McuTransport::UnixSocket { path } => {
                let stream = UnixStream::connect(path).map_err(|e| {
                    McuError::Io(format!("connect unix socket '{path}' failed: {e}"))
                })?;
                stream
                    .set_nonblocking(true)
                    .map_err(|e| McuError::Io(format!("set_nonblocking failed: {e}")))?;
                Ok((stream.into_raw_fd(), SQT_UART, 0, true, false, None))
            }
            McuTransport::RawFd {
                fd,
                fd_type,
                client_id,
                own_fd,
            } => Ok((
                *fd,
                *fd_type,
                *client_id,
                *own_fd,
                *fd_type == SQT_DEBUGFILE,
                None,
            )),
            McuTransport::SimulatedNull { dict_json, .. } => {
                let null_fd = open_dev_null()?;
                let dict = dict_json
                    .clone()
                    .unwrap_or_else(default_simulated_dict_json);
                Ok((null_fd, SQT_DEBUGFILE, 0, true, true, Some(dict)))
            }
        }
    }

    fn spawn_pull_thread(
        name: &str,
        sq: *mut SerialQueue,
        msgparser: &Arc<RwLock<MessageParser>>,
        acks: &Arc<AckWaitTable>,
        handlers: &Arc<RwLock<FxHashMap<(String, Option<u32>), ResponseCallback>>>,
        output_log: &Arc<Mutex<Vec<String>>>,
    ) -> Result<JoinHandle<()>, McuError> {
        let sq_addr = sq as usize;
        let mp_clone = Arc::clone(msgparser);
        let acks_clone = Arc::clone(acks);
        let handlers_clone = Arc::clone(handlers);
        let out_clone = Arc::clone(output_log);
        let th_name = format!("sqp_{name}");
        thread::Builder::new()
            .name(th_name)
            .spawn(move || {
                // Keep MCU RX (`clock`, `analog_in_state` thermistors, `shutdown`) above
                // `GCodeHost` (`SCHED_FIFO 50`) and below `serialqueue` (`SCHED_FIFO 80`).
                let _ = crate::reactor::enable_realtime(Some(60), false);
                loop {
                    let mut pqm = PullQueueMessage::default();
                    unsafe {
                        serialqueue_pull(sq_addr as *mut SerialQueue, &mut pqm);
                    }
                    if pqm.len < 0 {
                        let mut guard = acks_clone.completed.lock().unwrap();
                        guard.insert(u64::MAX, (0.0, 0.0));
                        acks_clone.cv.notify_all();
                        break;
                    }
                    if pqm.notify_id != 0 {
                        let mut guard = acks_clone.completed.lock().unwrap();
                        guard.insert(pqm.notify_id, (pqm.sent_time, pqm.receive_time));
                        acks_clone.cv.notify_all();
                        continue;
                    }
                    if (pqm.len as usize) < crate::msgproto::MESSAGE_MIN {
                        continue;
                    }
                    let raw = &pqm.msg[..(pqm.len as usize).min(pqm.msg.len())];
                    // A single wire msgblock may pack several responses: dispatch ALL of them.
                    let parsed = {
                        let mp = mp_clone.read().unwrap();
                        mp.parse_messages(raw)
                    };
                    let Ok(msgs) = parsed else {
                        continue;
                    };
                    for msg in msgs {
                        if msg.name == "#output" {
                            if let Some(ref txt) = msg.output_msg {
                                out_clone.lock().unwrap().push(txt.clone());
                            }
                        }
                        let oid = msg.get_u32("oid");
                        let cb_opt = {
                            let h = handlers_clone.read().unwrap();
                            oid.and_then(|o| h.get(&(msg.name.clone(), Some(o))).cloned())
                                .or_else(|| h.get(&(msg.name.clone(), None)).cloned())
                        };
                        if let Some(cb) = cb_opt {
                            cb(WireResponse {
                                msg,
                                sent_time: pqm.sent_time,
                                receive_time: pqm.receive_time,
                            });
                        }
                    }
                }
            })
            .map_err(|e| McuError::Io(format!("spawn serialqueue_pull thread failed: {e}")))
    }

    pub fn connect(name: &str, transport: &McuTransport) -> Result<Self, McuError> {
        let (fd, fd_type, client_id, own_fd, is_fileoutput, sim_dict) =
            Self::open_transport_fd(transport)?;

        let c_name = CString::new(name).unwrap_or_else(|_| CString::new("mcu").unwrap());
        let sq = unsafe {
            serialqueue_alloc(
                fd,
                fd_type as c_char,
                client_id,
                c_name.as_ptr(),
            )
        };
        if sq.is_null() {
            if own_fd {
                unsafe {
                    libc::close(fd);
                }
            }
            return Err(McuError::Io(format!(
                "serialqueue_alloc failed for MCU '{name}'"
            )));
        }
        let default_cq = unsafe { serialqueue_alloc_commandqueue() };

        let mut parser = MessageParser::new(&format!("{name}: "));
        if let Some(json_str) = sim_dict {
            parser.process_identify(json_str.as_bytes(), false)?;
        }
        let msgparser = Arc::new(RwLock::new(parser));
        let acks = Arc::new(AckWaitTable {
            completed: Mutex::new(FxHashMap::default()),
            cv: Condvar::new(),
        });
        let handlers: Arc<RwLock<FxHashMap<(String, Option<u32>), ResponseCallback>>> =
            Arc::new(RwLock::new(FxHashMap::default()));
        let output_log = Arc::new(Mutex::new(Vec::new()));

        let pull_thread = if !is_fileoutput {
            Some(Self::spawn_pull_thread(
                name,
                sq,
                &msgparser,
                &acks,
                &handlers,
                &output_log,
            )?)
        } else {
            None
        };

        Ok(Self {
            name: name.to_string(),
            fd: AtomicI32::new(fd),
            own_fd,
            is_fileoutput,
            sq: RwLock::new(sq),
            default_cq,
            extra_cqs: Mutex::new(Vec::new()),
            next_notify_id: AtomicU64::new(1),
            acks,
            handlers,
            output_log,
            msgparser,
            shutdown: Arc::new(ShutdownState::new()),
            closed: AtomicBool::new(false),
            pull_thread: Mutex::new(pull_thread),
            clock_poll_stop: Arc::new((Mutex::new(false), Condvar::new())),
            clock_poll_thread: Mutex::new(None),
        })
    }

    /// Tear down the current `SerialQueue` session, reopen/flush the transport fd, and allocate a
    /// fresh `SerialQueue` (`send_seq=1, receive_seq=1`) + `sqp_<name>` pull thread
    /// (`klippy/serialhdl.py:_start_session` / `connect_uart` retry after MCU bootloader delay).
    pub fn reset_session(&self, transport: &McuTransport) -> Result<(), McuError> {
        if self.is_fileoutput {
            return Ok(());
        }
        self.disconnect();

        let (new_fd, fd_type, client_id) = match transport {
            McuTransport::Uart { .. } | McuTransport::UnixSocket { .. } => {
                if self.own_fd {
                    let old_fd = self.fd.swap(-1, Ordering::AcqRel);
                    if old_fd >= 0 {
                        unsafe {
                            libc::close(old_fd);
                        }
                    }
                }
                let (fd, fdt, cid, _, _, _) = Self::open_transport_fd(transport)?;
                self.fd.store(fd, Ordering::Release);
                (fd, fdt, cid)
            }
            McuTransport::RawFd {
                fd,
                fd_type,
                client_id,
                ..
            } => {
                // Drain any unread bootloader/pre-reset chatter on the shared raw fd.
                if *fd >= 0 {
                    let mut drain = [0u8; 256];
                    while unsafe { libc::read(*fd, drain.as_mut_ptr() as *mut _, drain.len()) } > 0
                    {}
                }
                self.fd.store(*fd, Ordering::Release);
                (*fd, *fd_type, *client_id)
            }
            McuTransport::SimulatedNull { .. } => return Ok(()),
        };

        self.acks.completed.lock().unwrap().clear();
        self.shutdown.reset();
        *self.clock_poll_stop.0.lock().unwrap() = false;
        *self.msgparser.write().unwrap() = MessageParser::new(&format!("{}: ", self.name));

        let c_name = CString::new(self.name.as_str()).unwrap_or_else(|_| CString::new("mcu").unwrap());
        let new_sq = unsafe {
            serialqueue_alloc(
                new_fd,
                fd_type as c_char,
                client_id,
                c_name.as_ptr(),
            )
        };
        if new_sq.is_null() {
            return Err(McuError::Io(format!(
                "serialqueue_alloc failed on session reset for MCU '{}'",
                self.name
            )));
        }

        let new_pull = match Self::spawn_pull_thread(
            &self.name,
            new_sq,
            &self.msgparser,
            &self.acks,
            &self.handlers,
            &self.output_log,
        ) {
            Ok(h) => h,
            Err(e) => {
                unsafe {
                    serialqueue_free(new_sq);
                }
                return Err(e);
            }
        };

        *self.sq.write().unwrap() = new_sq;
        *self.pull_thread.lock().unwrap() = Some(new_pull);
        self.closed.store(false, Ordering::Release);
        Ok(())
    }

    /// Current `SerialQueue` pointer (null after [`McuSerial::disconnect`]).
    ///
    /// Callers that retain the pointer (`steppersync_setup_movequeue`, `trdispatch_mcu_alloc`)
    /// must stop using it before the owning `McuSerial` is disconnected.
    #[inline]
    pub fn serialqueue_ptr(&self) -> *mut SerialQueue {
        *self.sq.read().unwrap()
    }

    #[inline]
    pub fn default_command_queue_ptr(&self) -> *mut CommandQueue {
        self.default_cq
    }

    pub fn alloc_command_queue(&self) -> *mut CommandQueue {
        let cq = unsafe { serialqueue_alloc_commandqueue() };
        if !cq.is_null() {
            self.extra_cqs.lock().unwrap().push(cq as usize);
        }
        cq
    }

    pub fn set_wire_frequency(&self, freq: f64) {
        let guard = self.sq.read().unwrap();
        if !guard.is_null() {
            unsafe {
                serialqueue_set_wire_frequency(*guard, freq);
            }
        }
    }

    pub fn set_receive_window(&self, window: i32) {
        let guard = self.sq.read().unwrap();
        if !guard.is_null() {
            unsafe {
                serialqueue_set_receive_window(*guard, window);
            }
        }
    }

    pub fn set_clock_est(&self, est_freq: f64, conv_time: f64, conv_clock: u64) {
        let guard = self.sq.read().unwrap();
        if !guard.is_null() {
            unsafe {
                serialqueue_set_clock_est(*guard, est_freq, conv_time, conv_clock);
            }
        }
    }

    pub fn stats_string(&self) -> String {
        let guard = self.sq.read().unwrap();
        if guard.is_null() {
            return String::new();
        }
        let mut buf = [0u8; 512];
        unsafe {
            serialqueue_get_stats(*guard, buf.as_mut_ptr() as *mut c_char, 512);
            CStr::from_ptr(buf.as_ptr() as *const c_char)
                .to_string_lossy()
                .into_owned()
        }
    }

    pub fn output_messages(&self) -> Vec<String> {
        self.output_log.lock().unwrap().clone()
    }

    pub fn register_response<F>(&self, response_name: &str, oid: Option<u32>, callback: F)
    where
        F: Fn(WireResponse) + Send + Sync + 'static,
    {
        self.handlers
            .write()
            .unwrap()
            .insert((response_name.to_string(), oid), Arc::new(callback));
    }

    pub fn unregister_response(&self, response_name: &str, oid: Option<u32>) {
        self.handlers
            .write()
            .unwrap()
            .remove(&(response_name.to_string(), oid));
    }

    /// Enqueue raw command bytes (holding the `SerialQueue` read lock only for the enqueue).
    /// Returns `false` when the serial queue has already been disconnected.
    fn enqueue(
        &self,
        cmd_bytes: &[u8],
        minclock: u64,
        reqclock: u64,
        cq: Option<*mut CommandQueue>,
        notify_id: u64,
    ) -> bool {
        if cmd_bytes.is_empty() {
            return true;
        }
        let guard = self.sq.read().unwrap();
        if guard.is_null() || self.closed.load(Ordering::Acquire) {
            return false;
        }
        let target_cq = cq.unwrap_or(self.default_cq);
        unsafe {
            serialqueue_send(
                *guard,
                target_cq,
                cmd_bytes.as_ptr(),
                cmd_bytes.len() as i32,
                minclock,
                reqclock,
                notify_id,
            );
        }
        true
    }

    pub fn raw_send(&self, cmd_bytes: &[u8], minclock: u64, reqclock: u64, cq: Option<*mut CommandQueue>) {
        let _ = self.enqueue(cmd_bytes, minclock, reqclock, cq, 0);
    }

    pub fn raw_send_wait_ack(
        &self,
        cmd_bytes: &[u8],
        minclock: u64,
        reqclock: u64,
        cq: Option<*mut CommandQueue>,
        timeout: Duration,
    ) -> Result<(f64, f64), McuError> {
        if self.is_fileoutput {
            if !self.enqueue(cmd_bytes, minclock, reqclock, cq, 0) {
                return Err(McuError::Io(format!("MCU '{}' serialqueue closed", self.name)));
            }
            let now = get_monotonic();
            return Ok((now, now));
        }
        let nid = self.next_notify_id.fetch_add(1, Ordering::Relaxed);
        if !self.enqueue(cmd_bytes, minclock, reqclock, cq, nid) {
            return Err(McuError::Io(format!("MCU '{}' serialqueue closed", self.name)));
        }
        let mut guard = self.acks.completed.lock().unwrap();
        let deadline = std::time::Instant::now() + timeout;
        loop {
            if let Some(times) = guard.remove(&nid) {
                return Ok(times);
            }
            if guard.contains_key(&u64::MAX) {
                return Err(McuError::Io(format!("MCU '{}' serialqueue exited", self.name)));
            }
            let now = std::time::Instant::now();
            if now >= deadline {
                return Err(McuError::Timeout(format!(
                    "Timed out waiting for ACK on MCU '{}'",
                    self.name
                )));
            }
            let (g, _) = self.acks.cv.wait_timeout(guard, deadline - now).unwrap();
            guard = g;
        }
    }

    pub fn send_command_str(&self, cmd: &str) -> Result<(), McuError> {
        self.send_command_str_cq(cmd, 0, 0, None)
    }

    /// Compile and enqueue `cmd` on a specific command queue with `minclock` / `reqclock`.
    pub fn send_command_str_cq(
        &self,
        cmd: &str,
        minclock: u64,
        reqclock: u64,
        cq: Option<*mut CommandQueue>,
    ) -> Result<(), McuError> {
        let bytes = self.msgparser.read().unwrap().create_command(cmd)?;
        if !self.enqueue(&bytes, minclock, reqclock, cq, 0) {
            return Err(McuError::Io(format!("MCU '{}' serialqueue closed", self.name)));
        }
        Ok(())
    }

    pub fn send_command_wait_ack(&self, cmd: &str, timeout: Duration) -> Result<(f64, f64), McuError> {
        let bytes = self.msgparser.read().unwrap().create_command(cmd)?;
        self.raw_send_wait_ack(&bytes, 0, 0, None, timeout)
    }

    /// Send a query command string and wait for the matching response (`SerialRetryCommand`).
    pub fn send_with_response(
        &self,
        cmd: &str,
        response_name: &str,
        oid: Option<u32>,
        timeout: Duration,
    ) -> Result<WireResponse, McuError> {
        let cmd_bytes = self.msgparser.read().unwrap().create_command(cmd)?;
        self.send_bytes_with_response_cq(&cmd_bytes, response_name, oid, None, timeout)
    }

    /// Query variant of [`McuSerial::send_with_response`] on a specific command queue
    /// (`lookup_query_command(..., cq=...)` in `klippy/mcu.py`).
    pub fn send_with_response_cq(
        &self,
        cmd: &str,
        response_name: &str,
        oid: Option<u32>,
        cq: Option<*mut CommandQueue>,
        timeout: Duration,
    ) -> Result<WireResponse, McuError> {
        let cmd_bytes = self.msgparser.read().unwrap().create_command(cmd)?;
        self.send_bytes_with_response_cq(&cmd_bytes, response_name, oid, cq, timeout)
    }

    pub fn send_bytes_with_response(
        &self,
        cmd_bytes: &[u8],
        response_name: &str,
        oid: Option<u32>,
        timeout: Duration,
    ) -> Result<WireResponse, McuError> {
        self.send_bytes_with_response_cq(cmd_bytes, response_name, oid, None, timeout)
    }

    #[inline]
    pub fn is_shutdown(&self) -> bool {
        self.shutdown.flag.load(Ordering::Acquire)
    }

    pub fn shutdown_reason(&self) -> Option<String> {
        self.shutdown.reason.lock().unwrap().clone()
    }

    pub(crate) fn note_firmware_shutdown(&self, reason: impl Into<String>) {
        let reason = reason.into();
        {
            let mut g = self.shutdown.reason.lock().unwrap();
            if g.is_none() {
                *g = Some(reason);
            }
        }
        self.shutdown.flag.store(true, Ordering::Release);
        self.shutdown.cv.notify_all();
        self.acks.cv.notify_all();
        self.clock_poll_stop.1.notify_all();
    }

    pub(crate) fn mark_shutdown_without_reason(&self) {
        self.shutdown.flag.store(true, Ordering::Release);
        self.shutdown.cv.notify_all();
        self.acks.cv.notify_all();
        self.clock_poll_stop.1.notify_all();
    }

    pub(crate) fn firmware_shutdown_error(&self) -> McuError {
        let reason = self
            .shutdown_reason()
            .unwrap_or_else(|| "firmware reported is_shutdown=1".to_string());
        McuError::FirmwareShutdown {
            mcu: self.name.clone(),
            reason,
        }
    }

    /// Elicit `is_shutdown static_string_id=%hu` from an already-shutdown MCU (`src/command.c:346`).
    ///
    /// Because `get_config` carries `HF_IN_SHUTDOWN`, firmware replies with `config is_shutdown=1`
    /// without reporting `SchedStatus.shutdown_reason`. Sending a universal non-`HF_IN_SHUTDOWN`
    /// command (`allocate_oids count=0`) causes `command_dispatch` to short-circuit into
    /// `sched_report_shutdown()` without executing `command_allocate_oids`.
    pub(crate) fn elicit_shutdown_reason(&self, timeout: Duration) {
        if self.shutdown_reason().is_some() || self.is_fileoutput || self.is_closed() {
            return;
        }
        let cmd_bytes = {
            let mp = self.msgparser.read().unwrap();
            match mp.create_command("allocate_oids count=0") {
                Ok(b) => b,
                Err(_) => return,
            }
        };
        if !self.enqueue(&cmd_bytes, 0, 0, None, 0) {
            return;
        }
        let deadline = Instant::now() + timeout;
        let mut g = self.shutdown.reason.lock().unwrap();
        while g.is_none() {
            let now = Instant::now();
            if now >= deadline {
                break;
            }
            let (ng, _) = self.shutdown.cv.wait_timeout(g, deadline - now).unwrap();
            g = ng;
        }
    }

    pub(crate) fn stop_clock_poll_thread(&self) {
        {
            let (lock, cv) = &*self.clock_poll_stop;
            let mut stopped = lock.lock().unwrap();
            *stopped = true;
            cv.notify_all();
        }
        if let Some(handle) = self.clock_poll_thread.lock().unwrap().take() {
            if handle.thread().id() != thread::current().id() {
                let _ = handle.join();
            }
        }
    }

    pub fn send_bytes_with_response_cq(
        &self,
        cmd_bytes: &[u8],
        response_name: &str,
        oid: Option<u32>,
        cq: Option<*mut CommandQueue>,
        timeout: Duration,
    ) -> Result<WireResponse, McuError> {
        let allow_in_shutdown = matches!(
            response_name,
            "identify_response" | "uptime" | "clock" | "config" | "debug_result"
        );
        if !allow_in_shutdown && self.is_shutdown() {
            return Err(self.firmware_shutdown_error());
        }

        struct ResponseRestoreGuard<'a> {
            handlers: &'a RwLock<FxHashMap<(String, Option<u32>), ResponseCallback>>,
            key: (String, Option<u32>),
            prev: Option<ResponseCallback>,
        }

        impl Drop for ResponseRestoreGuard<'_> {
            fn drop(&mut self) {
                let mut h = self.handlers.write().unwrap();
                if let Some(prev) = self.prev.take() {
                    h.insert(self.key.clone(), prev);
                } else {
                    h.remove(&self.key);
                }
            }
        }

        let key = (response_name.to_string(), oid);
        let slot: Arc<(Mutex<Option<WireResponse>>, Condvar)> =
            Arc::new((Mutex::new(None), Condvar::new()));
        let prev_handler = {
            let mut h = self.handlers.write().unwrap();
            let prev = h.remove(&key);
            let prev_for_cb = prev.clone();
            let slot_cb = Arc::clone(&slot);
            let wrapper: ResponseCallback = Arc::new(move |resp: WireResponse| {
                if let Some(ref p) = prev_for_cb {
                    p(resp.clone());
                }
                let (lock, cv) = &*slot_cb;
                let mut g = lock.lock().unwrap();
                if g.is_none() {
                    *g = Some(resp);
                }
                cv.notify_all();
            });
            h.insert(key.clone(), wrapper);
            prev
        };
        let _restore_guard = ResponseRestoreGuard {
            handlers: &self.handlers,
            key,
            prev: prev_handler,
        };

        let max_attempts = 5u32;
        let per_attempt = (timeout / max_attempts).max(Duration::from_millis(20));
        let mut result = Err(McuError::Timeout(format!(
            "Timeout waiting for '{response_name}' on MCU '{}'",
            self.name
        )));

        'attempts: for _ in 0..max_attempts {
            if !allow_in_shutdown && self.is_shutdown() {
                result = Err(self.firmware_shutdown_error());
                break 'attempts;
            }
            if !self.enqueue(cmd_bytes, 0, 0, cq, 0) {
                result = Err(McuError::Io(format!("MCU '{}' serialqueue closed", self.name)));
                break;
            }
            let (lock, cv) = &*slot;
            let deadline = std::time::Instant::now() + per_attempt;
            let mut g = lock.lock().unwrap();
            loop {
                if let Some(resp) = g.take() {
                    result = Ok(resp);
                    break 'attempts;
                }
                if !allow_in_shutdown && self.is_shutdown() {
                    result = Err(self.firmware_shutdown_error());
                    break 'attempts;
                }
                let now = std::time::Instant::now();
                if now >= deadline {
                    break;
                }
                let wait_dur = if allow_in_shutdown {
                    deadline - now
                } else {
                    (deadline - now).min(Duration::from_millis(10))
                };
                let (ng, _) = cv.wait_timeout(g, wait_dur).unwrap();
                g = ng;
            }
        }
        result
    }

    #[inline]
    pub fn is_closed(&self) -> bool {
        self.closed.load(Ordering::Acquire)
    }

    /// Stop the background clock-poll & reader threads and free the `SerialQueue`.
    ///
    /// `serialqueue_exit` runs under the read lock (concurrent senders stay valid), the lock is
    /// released while joining the pull thread (its callbacks may still send), and the write lock
    /// is taken only for the final `serialqueue_free` + null-out.
    pub fn disconnect(&self) {
        self.stop_clock_poll_thread();
        if self.closed.swap(true, Ordering::AcqRel) {
            return;
        }
        {
            let guard = self.sq.read().unwrap();
            if guard.is_null() {
                return;
            }
            unsafe {
                serialqueue_exit(*guard);
            }
        }
        if let Some(handle) = self.pull_thread.lock().unwrap().take() {
            let _ = handle.join();
        }
        let mut guard = self.sq.write().unwrap();
        if !guard.is_null() {
            unsafe {
                serialqueue_free(*guard);
            }
            *guard = ptr::null_mut();
        }
    }
}

impl Drop for McuSerial {
    fn drop(&mut self) {
        self.disconnect();
        unsafe {
            for &cq_addr in self.extra_cqs.lock().unwrap().iter() {
                serialqueue_free_commandqueue(cq_addr as *mut CommandQueue);
            }
            if !self.default_cq.is_null() {
                serialqueue_free_commandqueue(self.default_cq);
                self.default_cq = ptr::null_mut();
            }
            if self.own_fd {
                let old_fd = self.fd.swap(-1, Ordering::AcqRel);
                if old_fd >= 0 {
                    libc::close(old_fd);
                }
            }
        }
    }
}

fn open_dev_null() -> Result<i32, McuError> {
    let c_null = CString::new("/dev/null").unwrap();
    let fd = unsafe { libc::open(c_null.as_ptr(), libc::O_WRONLY | libc::O_CLOEXEC) };
    if fd < 0 {
        return Err(McuError::Io(format!(
            "open('/dev/null') failed: {}",
            std::io::Error::last_os_error()
        )));
    }
    Ok(fd)
}

pub fn default_simulated_dict_json() -> String {
    r#"{
        "version": "k2klippy-sim-1.0",
        "build_versions": "rustc-k2klippy",
        "config": {
            "ADC_MAX": 4095,
            "CLOCK_FREQ": 120000000,
            "MCU": "gd32f303xe",
            "RECEIVE_WINDOW": 192,
            "SERIAL_BAUD": 230400,
            "STATS_SUMSQ_BASE": 256,
            "STEPPER_BOTH_EDGE": 1
        },
        "enumerations": {
            "pin": {
                "ADC_TEMPERATURE": 254,
                "PA0": [0, 16],
                "PB0": [16, 16],
                "PC0": [32, 16],
                "PD0": [48, 16]
            },
            "static_string_id": {
                "Command request": 7,
                "Stepper too far in past": 28,
                "Rescheduled timer in the past": 43
            }
        },
        "commands": {
            "identify offset=%u count=%c": 1,
            "clear_shutdown": 2,
            "emergency_stop": 3,
            "get_uptime": 4,
            "get_clock": 5,
            "finalize_config crc=%u": 6,
            "get_config": 7,
            "allocate_oids count=%c": 8,
            "debug_nop": 9,
            "set_digital_out pin=%u value=%c": 20,
            "update_digital_out oid=%c value=%c": 21,
            "queue_digital_out oid=%c clock=%u on_ticks=%u": 22,
            "set_digital_out_pwm_cycle oid=%c cycle_ticks=%u": 23,
            "config_digital_out oid=%c pin=%u value=%c default_value=%c max_duration=%u": 24,
            "stepper_stop_on_trigger oid=%c trsync_oid=%c": 25,
            "stepper_get_position oid=%c": 26,
            "reset_step_clock oid=%c clock=%u": 27,
            "set_next_step_dir oid=%c dir=%c": 28,
            "queue_step oid=%c interval=%u count=%hu add=%hi": 29,
            "config_stepper oid=%c step_pin=%c dir_pin=%c invert_step=%c step_pulse_ticks=%u": 30,
            "endstop_query_state oid=%c": 31,
            "endstop_home oid=%c clock=%u sample_ticks=%u sample_count=%c rest_ticks=%u pin_value=%c trsync_oid=%c trigger_reason=%c": 32,
            "config_endstop oid=%c pin=%c pull_up=%c": 33,
            "trsync_trigger oid=%c reason=%c": 34,
            "trsync_set_timeout oid=%c clock=%u": 35,
            "trsync_start oid=%c report_clock=%u report_ticks=%u expire_reason=%c": 36,
            "config_trsync oid=%c": 37,
            "query_analog_in oid=%c clock=%u sample_ticks=%u sample_count=%c rest_ticks=%u min_value=%hu max_value=%hu range_check_count=%c": 50,
            "config_analog_in oid=%c pin=%u": 51,
            "query_counter oid=%c clock=%u poll_ticks=%u sample_ticks=%u": 66,
            "config_counter oid=%c pin=%u pull_up=%c": 67,
            "buttons_ack oid=%c count=%c": 68,
            "buttons_query oid=%c clock=%u rest_ticks=%u retransmit_count=%c invert=%c": 69,
            "buttons_add oid=%c pos=%c pin=%u pull_up=%c": 70,
            "config_buttons oid=%c button_count=%c": 71,
            "reset": 72
        },
        "responses": {
            "identify_response offset=%u data=%.*s": 0,
            "analog_in_state oid=%c next_clock=%u value=%hu": -29,
            "counter_state oid=%c next_clock=%u count=%u count_clock=%u": -23,
            "buttons_state oid=%c ack_count=%c state=%*s": -22,
            "is_shutdown static_string_id=%hu": 78,
            "shutdown clock=%u static_string_id=%hu": 79,
            "uptime high=%u clock=%u": 82,
            "clock clock=%u": 83,
            "config is_config=%c crc=%u is_shutdown=%c move_count=%hu": 84,
            "stepper_position oid=%c pos=%i": 91,
            "endstop_state oid=%c homing=%c next_clock=%u pin_value=%c": 92,
            "trsync_state oid=%c can_trigger=%c trigger_reason=%c clock=%u": 93
        },
        "output": {}
    }"#
    .to_string()
}

// ============================================================================
// `Mcu` & `McuRegistry` (`klippy/mcu.py`)
// ============================================================================

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RestartMethod {
    Command,
    Cheetah,
    Arduino,
    RpiUsb,
    None,
}

type ConfigCallback = Box<dyn Fn(&Mcu) -> Result<(), McuError> + Send + Sync>;

pub struct Mcu {
    pub name: String,
    pub transport: McuTransport,
    pub restart_method: RestartMethod,
    pub serial: McuSerial,
    pub clocksync: McuClockSync,
    pub pin_resolver: Mutex<PinResolver>,
    oid_count: AtomicU32,
    config_callbacks: Mutex<Vec<ConfigCallback>>,
    config_cmds: Mutex<Vec<String>>,
    restart_cmds: Mutex<Vec<String>>,
    init_cmds: Mutex<Vec<String>>,
    move_count: AtomicU32,
    reserved_move_slots: AtomicU32,
    config_crc: AtomicU32,
    /// `true` when the last `finalize_configuration` attached to an already-configured MCU
    /// (`get_config` reported `is_config=1` with a matching CRC, i.e. a warm `RESTART`).
    attached_existing_config: AtomicBool,
    /// Ensures `"reset"` is transmitted at most once per `Mcu` connection so back-to-back
    /// `finalize_all(true)` + `shutdown_hardware(true)` calls never inject a second binary frame
    /// into a freshly reset GD32F303 UART bootloader.
    reset_sent: AtomicBool,
    pub bootstrap_clock_delay: Duration,
    pub command_timeout: Duration,
    /// Total retry budget (in ms) for initial `identify` session retries across MCU UART
    /// bootloader delays (`25_000 ms` on real `McuTransport::Uart`, `0 ms` on fast/dead-socket tests).
    identify_retry_budget_ms: AtomicU32,
    /// Interval (in nanoseconds) for the background `0.9839s` (`CLOCK_POLL_INTERVAL`) clock sync
    /// thread that keeps 32-bit 120 MHz `ClockSync` + `serialqueue_set_clock_est` + secondary
    /// `clock_adj` locked across 35.79s wraps independently of `GCodeHost`'s mutex.
    clock_poll_interval_ns: AtomicU64,
    clock_poll_ticks: AtomicU64,
    /// When `true`, `Toolhead` owns `SecondarySync::calibrate_clock` + `steppersync_set_time`
    /// atomically at `self.last_step_gen_time` so background clock polling never mutates
    /// `clock_adj` out from under queued `StepCompress` pulses (`stepcompress: Invalid sequence`).
    steppersync_clock_owned: AtomicBool,
}

impl Mcu {
    pub fn new(
        name: &str,
        transport: McuTransport,
        clocksync: McuClockSync,
        restart_method: RestartMethod,
    ) -> Result<Arc<Self>, McuError> {
        let default_retry_ms = match &transport {
            McuTransport::Uart { path, .. } if path != "/dev/null" => 25_000,
            _ => 0,
        };
        Self::build(
            name,
            transport,
            clocksync,
            restart_method,
            Duration::from_millis(50),
            Duration::from_secs(2),
            default_retry_ms,
        )
    }

    pub fn with_fast_timeouts(
        name: &str,
        transport: McuTransport,
        clocksync: McuClockSync,
        bootstrap_delay: Duration,
        command_timeout: Duration,
    ) -> Result<Arc<Self>, McuError> {
        Self::build(
            name,
            transport,
            clocksync,
            RestartMethod::Command,
            bootstrap_delay,
            command_timeout,
            0,
        )
    }

    fn build(
        name: &str,
        transport: McuTransport,
        clocksync: McuClockSync,
        restart_method: RestartMethod,
        bootstrap_clock_delay: Duration,
        command_timeout: Duration,
        identify_retry_budget_ms: u32,
    ) -> Result<Arc<Self>, McuError> {
        let serial = McuSerial::connect(name, &transport)?;
        Ok(Arc::new(Self {
            name: name.to_string(),
            transport,
            restart_method,
            serial,
            clocksync,
            pin_resolver: Mutex::new(PinResolver::new(true)),
            oid_count: AtomicU32::new(0),
            config_callbacks: Mutex::new(Vec::new()),
            config_cmds: Mutex::new(Vec::new()),
            restart_cmds: Mutex::new(Vec::new()),
            init_cmds: Mutex::new(Vec::new()),
            move_count: AtomicU32::new(1024),
            reserved_move_slots: AtomicU32::new(0),
            config_crc: AtomicU32::new(0),
            attached_existing_config: AtomicBool::new(false),
            reset_sent: AtomicBool::new(false),
            bootstrap_clock_delay,
            command_timeout,
            identify_retry_budget_ms: AtomicU32::new(identify_retry_budget_ms),
            clock_poll_interval_ns: AtomicU64::new(
                Duration::from_secs_f64(crate::clocksync::CLOCK_POLL_INTERVAL).as_nanos() as u64,
            ),
            clock_poll_ticks: AtomicU64::new(0),
            steppersync_clock_owned: AtomicBool::new(false),
        }))
    }

    #[inline]
    pub fn clock_poll_interval(&self) -> Duration {
        Duration::from_nanos(self.clock_poll_interval_ns.load(Ordering::Acquire))
    }

    pub fn set_clock_poll_interval(&self, interval: Duration) {
        let ns = (interval.as_nanos().min(u64::MAX as u128) as u64).max(1_000_000);
        self.clock_poll_interval_ns.store(ns, Ordering::Release);
        self.serial.clock_poll_stop.1.notify_all();
    }

    #[inline]
    pub fn clock_poll_ticks(&self) -> u64 {
        self.clock_poll_ticks.load(Ordering::Acquire)
    }

    #[inline]
    pub fn set_steppersync_clock_owned(&self, owned: bool) {
        self.steppersync_clock_owned.store(owned, Ordering::Release);
    }

    #[inline]
    pub fn is_steppersync_clock_owned(&self) -> bool {
        self.steppersync_clock_owned.load(Ordering::Acquire)
    }

    /// Configure the total retry budget for `connect_identify_and_clocksync` to re-open /
    /// reallocate `SerialQueue` sessions while an MCU exits its UART bootloader after `reset`.
    pub fn set_identify_retry_budget(&self, budget: Duration) {
        let ms = budget.as_millis().min(u32::MAX as u128) as u32;
        self.identify_retry_budget_ms.store(ms, Ordering::Release);
    }

    #[inline]
    pub fn identify_retry_budget(&self) -> Duration {
        Duration::from_millis(self.identify_retry_budget_ms.load(Ordering::Acquire) as u64)
    }

    #[inline]
    pub fn is_fileoutput(&self) -> bool {
        self.serial.is_fileoutput
    }

    #[inline]
    pub fn create_oid(&self) -> u32 {
        self.oid_count.fetch_add(1, Ordering::Relaxed)
    }

    #[inline]
    pub fn oid_count(&self) -> u32 {
        self.oid_count.load(Ordering::Relaxed)
    }

    #[inline]
    pub fn move_count(&self) -> u32 {
        self.move_count.load(Ordering::Relaxed)
    }

    /// Reserve one MCU move-queue slot for a scheduled (non-static) digital/PWM output
    /// (`MCU.request_move_queue_slot` in `klippy/mcu.py`).
    #[inline]
    pub fn request_move_queue_slot(&self) {
        self.reserved_move_slots.fetch_add(1, Ordering::Relaxed);
    }

    #[inline]
    pub fn reserved_move_slots(&self) -> u32 {
        self.reserved_move_slots.load(Ordering::Relaxed)
    }

    /// Move-queue entries available to `steppersync` after reserving output slots
    /// (`move_count - reserved_move_slots`).
    #[inline]
    pub fn stepper_move_count(&self) -> u32 {
        self.move_count().saturating_sub(self.reserved_move_slots())
    }

    /// `true` if the last configuration pass attached to an already-configured MCU (warm restart).
    #[inline]
    pub fn attached_existing_config(&self) -> bool {
        self.attached_existing_config.load(Ordering::Relaxed)
    }

    #[inline]
    pub fn config_crc(&self) -> u32 {
        self.config_crc.load(Ordering::Relaxed)
    }

    #[inline]
    pub fn mcu_freq(&self) -> f64 {
        self.clocksync.mcu_freq()
    }

    #[inline]
    pub fn seconds_to_clock(&self, secs: f64) -> u64 {
        self.clocksync.seconds_to_clock(secs)
    }

    #[inline]
    pub fn print_time_to_clock(&self, print_time: f64) -> u64 {
        self.clocksync.print_time_to_clock(print_time)
    }

    #[inline]
    pub fn clock_to_print_time(&self, clock: u64) -> f64 {
        self.clocksync.clock_to_print_time(clock)
    }

    #[inline]
    pub fn clock32_to_clock64(&self, c32: u32) -> u64 {
        self.clocksync.clock32_to_clock64(c32)
    }

    #[inline]
    pub fn estimated_print_time(&self, eventtime: f64) -> f64 {
        self.clocksync.estimated_print_time(eventtime)
    }

    #[inline]
    /// First query clock for a periodic MCU timer (`MCU.get_query_slot` in `klippy/mcu.py`):
    /// anchored to the current MCU uptime (`int(estimated_print_time(now) + 1.5)`) plus a
    /// `10 ms`-per-oid stagger, so firmware never sees a timer scheduled in the past
    /// (`static_string_id=43` "Rescheduled timer in the past") after long uptimes.
    pub fn get_query_slot(&self, oid: u32) -> u64 {
        let slot = self.seconds_to_clock((oid as f64) * 0.01);
        let base_pt = (self.estimated_print_time(get_monotonic()) + 1.5).max(0.0).floor();
        self.print_time_to_clock(base_pt).wrapping_add(slot)
    }

    pub fn register_config_callback<F>(&self, cb: F)
    where
        F: Fn(&Mcu) -> Result<(), McuError> + Send + Sync + 'static,
    {
        self.config_callbacks.lock().unwrap().push(Box::new(cb));
    }

    pub fn add_config_cmd(&self, cmd: impl Into<String>, is_init: bool, on_restart: bool) {
        let s = cmd.into();
        if is_init {
            self.init_cmds.lock().unwrap().push(s);
        } else if on_restart {
            self.restart_cmds.lock().unwrap().push(s);
        } else {
            self.config_cmds.lock().unwrap().push(s);
        }
    }

    pub fn get_version_info(&self) -> (String, String) {
        let mp = self.serial.msgparser.read().unwrap();
        let (ver, build) = mp.get_version_info();
        (ver.to_string(), build.to_string())
    }

    pub fn get_constant_str(&self, name: &str) -> Option<String> {
        self.serial.msgparser.read().unwrap().get_constant_str(name)
    }

    pub fn get_constant_f64(&self, name: &str) -> Option<f64> {
        self.serial.msgparser.read().unwrap().get_constant_f64(name)
    }

    pub fn get_constant_i64(&self, name: &str) -> Option<i64> {
        self.serial.msgparser.read().unwrap().get_constant_i64(name)
    }

    pub fn lookup_command_tag(&self, msgformat: &str) -> Result<i32, McuError> {
        let mp = self.serial.msgparser.read().unwrap();
        Ok(mp.lookup_command(msgformat)?.command_tag())
    }

    /// Phase 1 of connection: run chunked `identify offset=<N> count=40` loop,
    /// decompress zlib data dictionary, configure wire baud/receive window,
    /// reserve dictionary `RESERVE_PINS_*`, and bootstrap `ClockSync`.
    pub fn connect_identify_and_clocksync(self: &Arc<Self>) -> Result<(), McuError> {
        if self.is_fileoutput() {
            let freq = match self.transport {
                McuTransport::SimulatedNull { mcu_freq, .. } if mcu_freq > 0.0 => mcu_freq,
                _ => self.get_constant_f64("CLOCK_FREQ").unwrap_or(120_000_000.0),
            };
            let now = get_monotonic();
            let upd = match &self.clocksync {
                McuClockSync::Primary(p) => p.write().unwrap().initialize_file(freq, now, false),
                McuClockSync::Secondary(s) => s.write().unwrap().initialize_file(freq, now, false),
            };
            self.serial
                .set_clock_est(upd.est_freq, upd.conv_time, upd.conv_clock);
            self.reserve_dictionary_pins()?;
            return Ok(());
        }

        // Chunked 40-byte `identify` download loop (`serialhdl.py:connect_uart` / `_start_session`),
        // retrying with a fresh `SerialQueue` session on `identify` timeout when `identify_retry_budget > 0`
        // so `nozzle_mcu` GD32F303XB survives its ~2.5-3.5s UART bootloader window after `reset`.
        let budget = self.identify_retry_budget();
        let session_start = Instant::now();
        let session_deadline = session_start + budget;
        let per_session_timeout = if budget.is_zero() {
            self.command_timeout
        } else {
            self.command_timeout.min(Duration::from_millis(1500))
        };
        let configured_uart_baud = match &self.transport {
            McuTransport::Uart { path, baud } if path != "/dev/null" => Some(*baud),
            _ => None,
        };
        let mut active_uart_baud = configured_uart_baud;
        let mut fallback_step: usize = 0;

        let zlib_data: Vec<u8> = loop {
            let mut buf: Vec<u8> = Vec::with_capacity(4096);
            let mut session_err: Option<McuError> = None;
            loop {
                let offset = buf.len();
                let cmd = format!("identify offset={offset} count=40");
                match self.serial.send_with_response(
                    &cmd,
                    "identify_response",
                    None,
                    per_session_timeout,
                ) {
                    Ok(resp) => {
                        let resp_off = resp.msg.get_u32("offset").unwrap_or(u32::MAX) as usize;
                        if resp_off != offset {
                            continue;
                        }
                        let chunk = resp.msg.get_bytes("data").unwrap_or(&[]);
                        if chunk.is_empty() {
                            break;
                        }
                        buf.extend_from_slice(chunk);
                    }
                    Err(e) => {
                        session_err = Some(e);
                        break;
                    }
                }
            }
            match session_err {
                None => break buf,
                Some(err) => {
                    if budget.is_zero() || Instant::now() >= session_deadline {
                        return Err(err);
                    }
                    // Inspect RX invalid-byte stream BEFORE disconnecting `SerialQueue`:
                    // a silent bootloader sends 0 bytes (`< 64`), whereas a warm MCU still
                    // streaming telemetry at a legacy baud produces hundreds of `bytes_invalid`.
                    let saw_warm_rx_stream =
                        parse_serial_stat_u64(&self.serial.stats_string(), "bytes_invalid") >= 64;
                    // Stop `serialqueue` retransmits immediately and give real GD32F303 UART
                    // bootloaders 500 ms of complete TX silence before reopening the session.
                    self.serial.disconnect();
                    let retry_transport = match &self.transport {
                        McuTransport::Uart { path, baud } if path != "/dev/null" => {
                            thread::sleep(Duration::from_millis(500));
                            let (next_baud, used_fallback) = select_identify_retry_baud(
                                *baud,
                                fallback_step,
                                session_start.elapsed(),
                                budget,
                                saw_warm_rx_stream,
                            );
                            if used_fallback {
                                fallback_step += 1;
                            }
                            active_uart_baud = Some(next_baud);
                            McuTransport::Uart {
                                path: path.clone(),
                                baud: next_baud,
                            }
                        }
                        other => other.clone(),
                    };
                    if let Err(re_err) = self.serial.reset_session(&retry_transport) {
                        if Instant::now() >= session_deadline {
                            return Err(re_err);
                        }
                        thread::sleep(Duration::from_millis(250));
                    }
                }
            }
        };

        self.serial
            .msgparser
            .write()
            .unwrap()
            .process_identify(&zlib_data, true)?;

        // Configure `serialqueue` wire frequency & receive window from active link or MCU dictionary
        let wire_freq = active_uart_baud
            .map(|b| b as f64)
            .or_else(|| self.get_constant_f64("CANBUS_FREQUENCY"))
            .or_else(|| self.get_constant_f64("SERIAL_BAUD"))
            .or_else(|| match &self.transport {
                McuTransport::Uart { baud, .. } => Some(*baud as f64),
                _ => None,
            });
        if let Some(wf) = wire_freq {
            self.serial.set_wire_frequency(wf);
        }
        if let Some(rw) = self.get_constant_i64("RECEIVE_WINDOW") {
            self.serial.set_receive_window(rw as i32);
        }

        self.reserve_dictionary_pins()?;
        self.register_shutdown_handlers();

        // Bootstrap `ClockSync`: `get_uptime` + 8x `get_clock`
        let mcu_freq = self
            .get_constant_f64("CLOCK_FREQ")
            .ok_or_else(|| McuError::ConfigError(format!("MCU '{}' missing CLOCK_FREQ", self.name)))?;
        let uptime = self
            .serial
            .send_with_response("get_uptime", "uptime", None, self.command_timeout)?;
        let high = uptime.msg.get_u32("high").unwrap_or(0);
        let clk = uptime.msg.get_u32("clock").unwrap_or(0);
        let init_upd = match &self.clocksync {
            McuClockSync::Primary(p) => {
                p.write()
                    .unwrap()
                    .initialize_from_uptime(mcu_freq, high, clk, uptime.sent_time)
            }
            McuClockSync::Secondary(s) => s
                .write()
                .unwrap()
                .inner
                .initialize_from_uptime(mcu_freq, high, clk, uptime.sent_time),
        };
        self.serial
            .set_clock_est(init_upd.est_freq, init_upd.conv_time, init_upd.conv_clock);

        for _ in 0..INITIAL_CLOCK_SAMPLES {
            if !self.bootstrap_clock_delay.is_zero() {
                thread::sleep(self.bootstrap_clock_delay);
            }
            match &self.clocksync {
                McuClockSync::Primary(p) => p.write().unwrap().prepare_bootstrap_sample(),
                McuClockSync::Secondary(s) => s.write().unwrap().inner.prepare_bootstrap_sample(),
            }
            let c_resp = self.serial.send_with_response(
                "get_clock",
                "clock",
                None,
                self.command_timeout,
            )?;
            let c32 = c_resp.msg.get_u32("clock").unwrap_or(0);
            if let Some(upd) = self
                .clocksync
                .handle_clock(c32, c_resp.sent_time, c_resp.receive_time)
            {
                self.serial
                    .set_clock_est(upd.est_freq, upd.conv_time, upd.conv_clock);
            }
        }

        if let McuClockSync::Secondary(sec) = &self.clocksync {
            sec.write().unwrap().finish_connect(get_monotonic());
        }

        // Register permanent async `"clock"` handler for ongoing `poll_clock()` updates
        let weak_self = Arc::downgrade(self);
        self.serial.register_response("clock", None, move |resp| {
            if let Some(mcu) = weak_self.upgrade() {
                let c32 = resp.msg.get_u32("clock").unwrap_or(0);
                if let Some(upd) = mcu
                    .clocksync
                    .handle_clock(c32, resp.sent_time, resp.receive_time)
                {
                    mcu.serial
                        .set_clock_est(upd.est_freq, upd.conv_time, upd.conv_clock);
                }
                if !mcu.is_steppersync_clock_owned() {
                    if let McuClockSync::Secondary(ref sec) = mcu.clocksync {
                        sec.write().unwrap().calibrate_clock(0.0, get_monotonic());
                    }
                }
            }
        });

        // Spawn independent `0.9839s` (`CLOCK_POLL_INTERVAL`) background `poll_clock()` thread
        // holding `Weak<Mcu>` so 32-bit 120 MHz `ClockSync` + `serialqueue_set_clock_est` +
        // secondary `clock_adj` stay locked across 35.79s wraps even during long idles or
        // multi-second blocking G-code moves holding `GCodeHost`'s mutex.
        self.spawn_clock_poll_thread()?;

        Ok(())
    }

    fn spawn_clock_poll_thread(self: &Arc<Self>) -> Result<(), McuError> {
        if self.is_fileoutput() {
            return Ok(());
        }
        self.serial.stop_clock_poll_thread();
        *self.serial.clock_poll_stop.0.lock().unwrap() = false;

        let weak_mcu = Arc::downgrade(self);
        let stop_pair = Arc::clone(&self.serial.clock_poll_stop);
        let th_name = format!("clk_{}", self.name);
        let handle = thread::Builder::new()
            .name(th_name)
            .spawn(move || {
                // Keep 0.9839s 32-bit `ClockSync` polling above `GCodeHost` (`SCHED_FIFO 50`)
                // so heavy G-code / macro execution on `CPU1` can never starve wrap tracking.
                let _ = crate::reactor::enable_realtime(Some(60), false);
                let mut next_deadline = Instant::now();
                loop {
                    let interval = match weak_mcu.upgrade() {
                        Some(mcu) => {
                            if mcu.serial.is_closed() || mcu.is_shutdown() {
                                break;
                            }
                            mcu.clock_poll_interval()
                        }
                        None => break,
                    };
                    next_deadline += interval;
                    {
                        let (lock, cv) = &*stop_pair;
                        let mut stopped = lock.lock().unwrap();
                        loop {
                            if *stopped {
                                return;
                            }
                            let cur_interval = match weak_mcu.upgrade() {
                                Some(mcu) => {
                                    if mcu.serial.is_closed() || mcu.is_shutdown() {
                                        return;
                                    }
                                    mcu.clock_poll_interval()
                                }
                                None => return,
                            };
                            let now = Instant::now();
                            if next_deadline > now + cur_interval {
                                next_deadline = now + cur_interval;
                            }
                            if now >= next_deadline {
                                break;
                            }
                            let (g, _) = cv.wait_timeout(stopped, next_deadline - now).unwrap();
                            stopped = g;
                        }
                    }

                    let Some(mcu) = weak_mcu.upgrade() else {
                        break;
                    };
                    if mcu.serial.is_closed() || mcu.is_shutdown() {
                        break;
                    }
                    if mcu.poll_clock().is_err() {
                        break;
                    }
                    if !mcu.is_steppersync_clock_owned() {
                        if let McuClockSync::Secondary(ref sec) = mcu.clocksync {
                            sec.write().unwrap().calibrate_clock(0.0, get_monotonic());
                        }
                    }
                    mcu.clock_poll_ticks.fetch_add(1, Ordering::Release);
                    let now = Instant::now();
                    if next_deadline + mcu.clock_poll_interval() < now {
                        next_deadline = now;
                    }
                }
            })
            .map_err(|e| McuError::Io(format!("spawn clock_poll thread failed: {e}")))?;

        *self.serial.clock_poll_thread.lock().unwrap() = Some(handle);
        Ok(())
    }

    fn reserve_dictionary_pins(&self) -> Result<(), McuError> {
        let constants = self.serial.msgparser.read().unwrap().get_constants().clone();
        let mut resolver = self.pin_resolver.lock().unwrap();
        for (k, v) in constants {
            if let Some(reserve_reason) = k.strip_prefix("RESERVE_PINS_") {
                if let Some(s) = v.as_str() {
                    for pin in s.split(',').map(str::trim).filter(|p| !p.is_empty()) {
                        resolver.reserve_pin(pin, reserve_reason)?;
                    }
                }
            }
        }
        Ok(())
    }

    fn register_shutdown_handlers(self: &Arc<Self>) {
        for msg_name in ["shutdown", "is_shutdown"] {
            let weak_self = Arc::downgrade(self);
            self.serial.register_response(msg_name, None, move |resp| {
                if let Some(mcu) = weak_self.upgrade() {
                    let reason = resp
                        .msg
                        .get_str("static_string_id")
                        .unwrap_or("unknown shutdown")
                        .to_string();
                    mcu.serial.note_firmware_shutdown(reason);
                }
            });
        }
    }

    /// Periodic clock query (`CLOCK_POLL_INTERVAL = 0.9839s`).
    pub fn poll_clock(&self) -> Result<(), McuError> {
        if self.is_fileoutput() {
            return Ok(());
        }
        self.clocksync.note_query_sent();
        self.serial.send_command_str("get_clock")
    }

    pub fn is_shutdown(&self) -> bool {
        self.serial.is_shutdown()
    }

    pub fn shutdown_reason(&self) -> Option<String> {
        self.serial.shutdown_reason()
    }

    /// Phase 2 of connection: run all peripheral `build_config` callbacks, query `get_config`,
    /// compute `config_crc`, and either attach an already-configured MCU or send
    /// `allocate_oids` + `config_*` + `finalize_config crc=<u32>` + `init_cmds`!
    pub fn finalize_configuration(&self, auto_reset_on_mismatch: bool) -> Result<(), McuError> {
        // Execute registered config builders once
        let cbs = {
            let mut guard = self.config_callbacks.lock().unwrap();
            std::mem::take(&mut *guard)
        };
        for cb in cbs {
            cb(self)?;
        }

        // Build resolved config, restart, and init command lists
        let mut resolved_cfg = Vec::new();
        resolved_cfg.push(format!("allocate_oids count={}", self.oid_count()));
        {
            let mut resolver = self.pin_resolver.lock().unwrap();
            for cmd in self.config_cmds.lock().unwrap().iter() {
                resolved_cfg.push(resolver.update_command(cmd)?);
            }
            let mut restart = self.restart_cmds.lock().unwrap();
            for cmd in restart.iter_mut() {
                *cmd = resolver.update_command(cmd)?;
            }
            let mut init = self.init_cmds.lock().unwrap();
            for cmd in init.iter_mut() {
                *cmd = resolver.update_command(cmd)?;
            }
        }

        let crc = compute_config_crc(&resolved_cfg);
        self.config_crc.store(crc, Ordering::Relaxed);

        if self.is_fileoutput() {
            for cmd in &resolved_cfg {
                self.serial.send_command_str(cmd)?;
            }
            self.serial
                .send_command_str(&format!("finalize_config crc={crc}"))?;
            for cmd in self.init_cmds.lock().unwrap().iter() {
                self.serial.send_command_str(cmd)?;
            }
            return Ok(());
        }

        let cfg_resp = self.serial.send_with_response(
            "get_config",
            "config",
            None,
            self.command_timeout,
        )?;
        let is_shutdown = cfg_resp.msg.get_u32("is_shutdown").unwrap_or(0) != 0;
        if is_shutdown || self.is_shutdown() {
            if is_shutdown && self.shutdown_reason().is_none() {
                let probe_timeout = self.command_timeout.min(Duration::from_millis(150));
                self.serial.elicit_shutdown_reason(probe_timeout);
            }
            self.serial.mark_shutdown_without_reason();
            let reason = self
                .shutdown_reason()
                .unwrap_or_else(|| "firmware reported is_shutdown=1".to_string());
            return Err(McuError::FirmwareShutdown {
                mcu: self.name.clone(),
                reason,
            });
        }

        let is_config = cfg_resp.msg.get_u32("is_config").unwrap_or(0) != 0;
        let server_crc = cfg_resp.msg.get_u32("crc").unwrap_or(0);

        if !is_config {
            for cmd in &resolved_cfg {
                self.serial.send_command_wait_ack(cmd, self.command_timeout)?;
            }
            self.serial.send_command_wait_ack(
                &format!("finalize_config crc={crc}"),
                self.command_timeout,
            )?;
            let verify_resp = self.serial.send_with_response(
                "get_config",
                "config",
                None,
                self.command_timeout,
            )?;
            if verify_resp.msg.get_u32("is_config").unwrap_or(0) == 0
                || verify_resp.msg.get_u32("crc").unwrap_or(0) != crc
            {
                return Err(McuError::ConfigError(format!(
                    "MCU '{}' did not accept finalize_config (crc={crc})",
                    self.name
                )));
            }
            let mc = verify_resp.msg.get_u32("move_count").unwrap_or(1024);
            self.store_move_count(mc)?;
            self.attached_existing_config.store(false, Ordering::Relaxed);
            for cmd in self.init_cmds.lock().unwrap().iter() {
                self.serial.send_command_wait_ack(cmd, self.command_timeout)?;
            }
        } else if server_crc == crc {
            // Warm `RESTART`: the MCU kept its configuration, so replay `on_restart` resets
            // (`reset_step_clock`, `update_digital_out`, `endstop_home ... clock=0`,
            // `trsync_start ... report_clock=0`, `queue_pwm_out`) before `init_cmds`.
            let mc = cfg_resp.msg.get_u32("move_count").unwrap_or(1024);
            self.store_move_count(mc)?;
            self.attached_existing_config.store(true, Ordering::Relaxed);
            for cmd in self.restart_cmds.lock().unwrap().iter() {
                self.serial.send_command_wait_ack(cmd, self.command_timeout)?;
            }
            for cmd in self.init_cmds.lock().unwrap().iter() {
                self.serial.send_command_wait_ack(cmd, self.command_timeout)?;
            }
        } else {
            if auto_reset_on_mismatch {
                let _ = self.send_reset_command();
            }
            return Err(McuError::ConfigCrcMismatch {
                mcu: self.name.clone(),
                expected: crc,
                actual: server_crc,
            });
        }

        Ok(())
    }

    fn store_move_count(&self, move_count: u32) -> Result<(), McuError> {
        let reserved = self.reserved_move_slots();
        if move_count < reserved {
            return Err(McuError::ConfigError(format!(
                "Too few moves available on MCU '{}' ({move_count} < {reserved} reserved)",
                self.name
            )));
        }
        self.move_count.store(move_count, Ordering::Relaxed);
        Ok(())
    }

    /// Restart-time (`on_restart=true`) command list after pin resolution.
    pub fn restart_cmds(&self) -> Vec<String> {
        self.restart_cmds.lock().unwrap().clone()
    }

    /// Init-time (`is_init=true`) command list after pin resolution.
    pub fn init_cmds(&self) -> Vec<String> {
        self.init_cmds.lock().unwrap().clone()
    }

    pub fn send_reset_command(&self) -> Result<(), McuError> {
        if self.serial.is_closed() || self.reset_sent.swap(true, Ordering::AcqRel) {
            return Ok(());
        }
        let (has_reset, has_clear_shutdown, has_config_reset) = {
            let mp = self.serial.msgparser.read().unwrap();
            (
                mp.get_message_by_name("reset").is_some(),
                mp.get_message_by_name("clear_shutdown").is_some(),
                mp.get_message_by_name("config_reset").is_some(),
            )
        };
        let res = if has_reset {
            self.serial.send_command_str("reset")
        } else {
            let _ = self.serial.send_command_str("emergency_stop");
            if has_clear_shutdown {
                let _ = self.serial.send_command_str("clear_shutdown");
            }
            if has_config_reset {
                self.serial.send_command_str("config_reset")
            } else if has_clear_shutdown {
                Ok(())
            } else {
                Err(McuError::ConfigError(format!(
                    "MCU '{}' dictionary lacks reset/config_reset commands",
                    self.name
                )))
            }
        };
        if res.is_err() {
            self.reset_sent.store(false, Ordering::Release);
        }
        res
    }

    pub fn send_emergency_stop(&self) {
        let _ = self.serial.send_command_str("emergency_stop");
    }

    /// Parse `k2chelper::serialqueue_get_stats` + `McuClockSync::stats` into Klipper's
    /// `mcu.last_stats` JSON object (`klippy/mcu.py:968-976`: `bytes_write`, `bytes_read`,
    /// `bytes_retransmit`, `bytes_invalid`, `send_seq`, `receive_seq`, `retransmit_seq`,
    /// `srtt`, `rttvar`, `rto`, `ready_bytes`, `upcoming_bytes`, `freq`, `adj`,
    /// `mcu_awake`, `mcu_task_avg`, `mcu_task_stddev`).
    pub fn last_stats_json(&self) -> serde_json::Value {
        let default_freq = self.mcu_freq() as i64;
        let mut map = serde_json::Map::with_capacity(18);
        for k in [
            "bytes_write",
            "bytes_read",
            "bytes_retransmit",
            "bytes_invalid",
            "send_seq",
            "receive_seq",
            "retransmit_seq",
            "ready_bytes",
            "upcoming_bytes",
        ] {
            map.insert(k.to_string(), serde_json::Value::from(0i64));
        }
        for k in [
            "srtt",
            "rttvar",
            "rto",
            "mcu_awake",
            "mcu_task_avg",
            "mcu_task_stddev",
        ] {
            map.insert(k.to_string(), serde_json::Value::from(0.0f64));
        }
        map.insert("freq".to_string(), serde_json::Value::from(default_freq));

        let sq_stats = self.serial.stats_string();
        let cs_stats = self.clocksync.stats(get_monotonic());
        let mut saw_adj = false;
        for token in sq_stats.split_whitespace().chain(cs_stats.split_whitespace()) {
            let Some((k, v)) = token.split_once('=') else {
                continue;
            };
            if k == "adj" {
                saw_adj = true;
            }
            if v.contains('.') {
                if let Ok(fv) = v.parse::<f64>() {
                    map.insert(k.to_string(), serde_json::Value::from(fv));
                }
            } else if let Ok(iv) = v.parse::<i64>() {
                map.insert(k.to_string(), serde_json::Value::from(iv));
            }
        }
        if !saw_adj {
            let freq_val = map
                .get("freq")
                .and_then(serde_json::Value::as_i64)
                .unwrap_or(default_freq);
            map.insert("adj".to_string(), serde_json::Value::from(freq_val));
        }
        serde_json::Value::Object(map)
    }
}

/// Registry managing primary `mcu` and secondary MCUs (`nozzle_mcu`, `leveling_mcu`, etc.).
pub struct McuRegistry {
    primary_sync: Arc<RwLock<ClockSync>>,
    mcus: BTreeMap<String, Arc<Mcu>>,
    pub pins: PinRegistry,
}

impl Default for McuRegistry {
    fn default() -> Self {
        Self::new()
    }
}

impl McuRegistry {
    pub fn new() -> Self {
        Self {
            primary_sync: Arc::new(RwLock::new(ClockSync::new())),
            mcus: BTreeMap::new(),
            pins: PinRegistry::new(),
        }
    }

    pub fn register_mcu(
        &mut self,
        name: &str,
        transport: McuTransport,
        restart_method: RestartMethod,
    ) -> Result<Arc<Mcu>, McuError> {
        let cs = if name == "mcu" || self.mcus.is_empty() && !self.mcus.contains_key("mcu") {
            McuClockSync::Primary(Arc::clone(&self.primary_sync))
        } else {
            McuClockSync::new_secondary(Arc::clone(&self.primary_sync))
        };
        let mcu = Mcu::new(name, transport, cs, restart_method)?;
        self.mcus.insert(name.to_string(), Arc::clone(&mcu));
        Ok(mcu)
    }

    pub fn insert_mcu(&mut self, mcu: Arc<Mcu>) {
        self.mcus.insert(mcu.name.clone(), mcu);
    }

    pub fn get(&self, name: &str) -> Option<&Arc<Mcu>> {
        self.mcus.get(name)
    }

    pub fn primary_mcu(&self) -> Option<&Arc<Mcu>> {
        self.mcus
            .get("mcu")
            .or_else(|| self.mcus.values().next())
    }

    pub fn primary_clocksync(&self) -> &Arc<RwLock<ClockSync>> {
        &self.primary_sync
    }

    pub fn iter(&self) -> impl Iterator<Item = (&String, &Arc<Mcu>)> {
        self.mcus.iter()
    }

    /// Connect & identify all MCUs (`mcu` primary first so `SecondarySync` has `main_sync` ready).
    pub fn connect_all_identify(&self) -> Result<(), McuError> {
        if let Some(primary) = self.mcus.get("mcu") {
            primary.connect_identify_and_clocksync()?;
        }
        for (name, mcu) in &self.mcus {
            if name != "mcu" {
                mcu.connect_identify_and_clocksync()?;
            }
        }
        Ok(())
    }

    pub fn finalize_all(&self, auto_reset_on_mismatch: bool) -> Result<(), McuError> {
        for mcu in self.mcus.values() {
            if let Err(err) = mcu.finalize_configuration(false) {
                if matches!(err, McuError::ConfigCrcMismatch { .. }) {
                    // Always reset ALL connected MCUs (`mcu` + `nozzle_mcu`) together on
                    // `ConfigCrcMismatch` so no secondary MCU retains a stale CRC across restart!
                    if auto_reset_on_mismatch {
                        self.force_reset_all();
                    }
                }
                return Err(err);
            }
        }
        Ok(())
    }

    pub fn emergency_stop_all(&self) {
        for mcu in self.mcus.values() {
            mcu.send_emergency_stop();
        }
    }

    /// Issue firmware `"reset"` (with `"clear_shutdown"` / `"config_reset"` fallback) at most ONCE
    /// across all connected MCUs, flush `20 ms`, immediately disconnect all reset `SerialQueue`s
    /// (preventing any second `"reset"` or retransmit frame from hitting the UART bootloader), and
    /// hold `2,200 ms` of complete UART TX silence on real hardware `McuTransport::Uart` links so
    /// Creality GD32F303XE / GD32F303XB bootloaders exit cleanly into Klipper firmware.
    pub fn force_reset_all(&self) {
        let mut reset_mcus: Vec<&Arc<Mcu>> = Vec::new();
        let mut any_real_uart = false;
        for mcu in self.mcus.values() {
            if !mcu.is_fileoutput()
                && !mcu.serial.is_closed()
                && !mcu.reset_sent.load(Ordering::Acquire)
            {
                if mcu.send_reset_command().is_ok() {
                    if matches!(
                        mcu.transport,
                        McuTransport::Uart { ref path, .. } if path != "/dev/null"
                    ) {
                        any_real_uart = true;
                    }
                    reset_mcus.push(mcu);
                }
            }
        }
        if !reset_mcus.is_empty() {
            thread::sleep(Duration::from_millis(20));
            for mcu in reset_mcus {
                mcu.serial.disconnect();
            }
            if any_real_uart {
                thread::sleep(Duration::from_millis(2200));
            }
        }
    }
}

// ============================================================================
// Digital Out, Software/Hardware PWM, `output_pin`, `multi_pin`
// ============================================================================

pub struct McuDigitalOut {
    pub mcu: Arc<Mcu>,
    pub oid: u32,
    pub pin: String,
    pub invert: bool,
    pub start_value: bool,
    pub shutdown_value: bool,
    pub max_duration: f64,
    last_clock: AtomicU64,
    cq: *mut CommandQueue,
}

unsafe impl Send for McuDigitalOut {}
unsafe impl Sync for McuDigitalOut {}

impl McuDigitalOut {
    pub fn new(
        mcu: Arc<Mcu>,
        pin_params: &PinParams,
        start_value: bool,
        shutdown_value: bool,
        is_static: bool,
        max_duration: f64,
    ) -> Arc<Self> {
        let oid = if is_static { 0 } else { mcu.create_oid() };
        if !is_static {
            mcu.request_move_queue_slot();
        }
        let cq = mcu.serial.alloc_command_queue();
        let out = Arc::new(Self {
            mcu: Arc::clone(&mcu),
            oid,
            pin: pin_params.pin.clone(),
            invert: pin_params.invert,
            start_value,
            shutdown_value,
            max_duration,
            last_clock: AtomicU64::new(0),
            cq,
        });
        let out_cfg = Arc::clone(&out);
        mcu.register_config_callback(move |m| {
            let v_start = (out_cfg.start_value ^ out_cfg.invert) as u8;
            let v_shut = (out_cfg.shutdown_value ^ out_cfg.invert) as u8;
            if is_static {
                if v_start != v_shut {
                    return Err(McuError::ConfigError(
                        "Static digital out cannot differ between start and shutdown".into(),
                    ));
                }
                m.add_config_cmd(
                    format!("set_digital_out pin={} value={v_start}", out_cfg.pin),
                    false,
                    false,
                );
            } else {
                if out_cfg.max_duration > 0.0 && v_start != v_shut {
                    return Err(McuError::ConfigError(format!(
                        "Pin {} with max duration must have start value equal to shutdown value",
                        out_cfg.pin
                    )));
                }
                let mut md_ticks = m.seconds_to_clock(out_cfg.max_duration);
                if md_ticks >= (1u64 << 31) {
                    return Err(McuError::ConfigError(
                        "digital_out max_duration too large".into(),
                    ));
                }
                if md_ticks == 0 && out_cfg.max_duration > 0.0 {
                    md_ticks = 1;
                }
                m.add_config_cmd(
                    format!(
                        "config_digital_out oid={} pin={} value={v_start} default_value={v_shut} max_duration={md_ticks}",
                        out_cfg.oid, out_cfg.pin
                    ),
                    false,
                    false,
                );
                // Warm `RESTART` must drive the pin back to its start value.
                m.add_config_cmd(
                    format!("update_digital_out oid={} value={v_start}", out_cfg.oid),
                    false,
                    true,
                );
            }
            Ok(())
        });
        out
    }

    pub fn set_digital(&self, print_time: f64, value: bool) -> Result<(), McuError> {
        let raw_clock = self.mcu.print_time_to_clock(print_time);
        let mut prev = self.last_clock.load(Ordering::Acquire);
        let (minclock, clock) = loop {
            let next = raw_clock.max(prev);
            match self.last_clock.compare_exchange_weak(
                prev,
                next,
                Ordering::AcqRel,
                Ordering::Acquire,
            ) {
                Ok(_) => break (prev, next),
                Err(actual) => prev = actual,
            }
        };
        let on_val = (value ^ self.invert) as u32;
        let cmd = format!(
            "queue_digital_out oid={} clock={} on_ticks={}",
            self.oid, clock as u32, on_val
        );
        let bytes = self.mcu.serial.msgparser.read().unwrap().create_command(&cmd)?;
        self.mcu
            .serial
            .raw_send(&bytes, minclock, clock, Some(self.cq));
        Ok(())
    }

    pub fn update_digital_unscheduled(&self, value: bool) -> Result<(), McuError> {
        let v = (value ^ self.invert) as u32;
        let cmd = format!("update_digital_out oid={} value={v}", self.oid);
        let bytes = self.mcu.serial.msgparser.read().unwrap().create_command(&cmd)?;
        self.mcu.serial.raw_send(&bytes, 0, 0, Some(self.cq));
        Ok(())
    }
}

pub struct McuPwm {
    pub mcu: Arc<Mcu>,
    pub oid: u32,
    pub pin: String,
    pub invert: bool,
    pub hardware_pwm: bool,
    pub cycle_time: f64,
    pub max_duration: f64,
    pub start_value: f64,
    pub shutdown_value: f64,
    cycle_ticks: AtomicU64,
    pwm_max: Mutex<f64>,
    use_hw_cmd: AtomicBool,
    last_clock: AtomicU64,
    cq: *mut CommandQueue,
}

unsafe impl Send for McuPwm {}
unsafe impl Sync for McuPwm {}

impl McuPwm {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        mcu: Arc<Mcu>,
        pin_params: &PinParams,
        cycle_time: f64,
        max_duration: f64,
        hardware_pwm: bool,
        start_value: f64,
        shutdown_value: f64,
    ) -> Arc<Self> {
        let oid = mcu.create_oid();
        mcu.request_move_queue_slot();
        let cq = mcu.serial.alloc_command_queue();
        let pwm = Arc::new(Self {
            mcu: Arc::clone(&mcu),
            oid,
            pin: pin_params.pin.clone(),
            invert: pin_params.invert,
            hardware_pwm,
            cycle_time: cycle_time.max(0.000_001),
            max_duration,
            start_value: start_value.clamp(0.0, 1.0),
            shutdown_value: shutdown_value.clamp(0.0, 1.0),
            cycle_ticks: AtomicU64::new(1),
            pwm_max: Mutex::new(255.0),
            use_hw_cmd: AtomicBool::new(false),
            last_clock: AtomicU64::new(0),
            cq,
        });
        let pwm_cfg = Arc::clone(&pwm);
        mcu.register_config_callback(move |m| {
            let mut sv = pwm_cfg.start_value;
            let mut dv = pwm_cfg.shutdown_value;
            if pwm_cfg.invert {
                sv = 1.0 - sv;
                dv = 1.0 - dv;
            }
            if pwm_cfg.max_duration > 0.0 && (sv - dv).abs() > 1.0e-12 {
                return Err(McuError::ConfigError(format!(
                    "Pin {} with max duration must have start value equal to shutdown value",
                    pwm_cfg.pin
                )));
            }
            let md_ticks = m.seconds_to_clock(pwm_cfg.max_duration);
            if md_ticks >= (1u64 << 31) {
                return Err(McuError::ConfigError(format!(
                    "PWM pin {} max duration too large",
                    pwm_cfg.pin
                )));
            }
            let ct = m.seconds_to_clock(pwm_cfg.cycle_time).max(1);
            if ct >= (1u64 << 31) {
                return Err(McuError::ConfigError(format!(
                    "PWM pin {} cycle time too large",
                    pwm_cfg.pin
                )));
            }
            pwm_cfg.cycle_ticks.store(ct, Ordering::Relaxed);

            // Anchor the initial scheduled update 200 ms past the current MCU uptime
            // (`klippy/mcu.py:MCU_pwm._build_config`) and seed `last_clock` so every later
            // `set_pwm` keeps a monotonic `minclock`.
            let init_clk = m.print_time_to_clock(m.estimated_print_time(get_monotonic()) + 0.200);
            pwm_cfg.last_clock.store(init_clk, Ordering::Release);

            let supports_hw = pwm_cfg.hardware_pwm
                && m.serial
                    .msgparser
                    .read()
                    .unwrap()
                    .get_message_by_name("config_pwm_out")
                    .is_some();

            if supports_hw {
                let pmax = m.get_constant_f64("PWM_MAX").unwrap_or(255.0);
                *pwm_cfg.pwm_max.lock().unwrap() = pmax;
                pwm_cfg.use_hw_cmd.store(true, Ordering::Relaxed);
                m.add_config_cmd(
                    format!(
                        "config_pwm_out oid={} pin={} cycle_ticks={ct} value={} default_value={} max_duration={md_ticks}",
                        pwm_cfg.oid,
                        pwm_cfg.pin,
                        (sv * pmax + 0.5) as u32,
                        (dv * pmax + 0.5) as u32
                    ),
                    false,
                    false,
                );
                m.add_config_cmd(
                    format!(
                        "queue_pwm_out oid={} clock={} value={}",
                        pwm_cfg.oid,
                        init_clk as u32,
                        (sv * pmax + 0.5) as u32
                    ),
                    false,
                    true,
                );
            } else {
                // Software PWM (`config_digital_out` + `set_digital_out_pwm_cycle`),
                // exact protocol used on K2 Plus GD32F303 (`mcu` & `nozzle_mcu`).
                if dv != 0.0 && dv != 1.0 {
                    return Err(McuError::ConfigError(format!(
                        "PWM pin {} shutdown value must be 0.0 or 1.0 on soft pwm",
                        pwm_cfg.pin
                    )));
                }
                *pwm_cfg.pwm_max.lock().unwrap() = ct as f64;
                pwm_cfg.use_hw_cmd.store(false, Ordering::Relaxed);
                let b_start = (sv >= 1.0) as u8;
                let b_shut = (dv >= 0.5) as u8;
                m.add_config_cmd(
                    format!(
                        "config_digital_out oid={} pin={} value={b_start} default_value={b_shut} max_duration={md_ticks}",
                        pwm_cfg.oid, pwm_cfg.pin
                    ),
                    false,
                    false,
                );
                m.add_config_cmd(
                    format!("set_digital_out_pwm_cycle oid={} cycle_ticks={ct}", pwm_cfg.oid),
                    false,
                    false,
                );
                // Unconditional (incl. 0.0 / 1.0) so a warm `RESTART` also resets heaters/fans
                // that were left running.
                let init_on = (sv * (ct as f64) + 0.5) as u32;
                m.add_config_cmd(
                    format!(
                        "queue_digital_out oid={} clock={} on_ticks={init_on}",
                        pwm_cfg.oid, init_clk as u32
                    ),
                    true,
                    false,
                );
            }
            Ok(())
        });
        pwm
    }

    pub fn set_pwm(&self, print_time: f64, value: f64) -> Result<(), McuError> {
        let mut v = value.clamp(0.0, 1.0);
        if self.invert {
            v = 1.0 - v;
        }
        let raw_clock = self.mcu.print_time_to_clock(print_time);
        let mut prev = self.last_clock.load(Ordering::Acquire);
        let (minclock, clock) = loop {
            let next = raw_clock.max(prev);
            match self.last_clock.compare_exchange_weak(
                prev,
                next,
                Ordering::AcqRel,
                Ordering::Acquire,
            ) {
                Ok(_) => break (prev, next),
                Err(actual) => prev = actual,
            }
        };
        let scale = *self.pwm_max.lock().unwrap();
        let ticks = (v * scale + 0.5) as u32;
        let cmd = if self.use_hw_cmd.load(Ordering::Relaxed) {
            format!(
                "queue_pwm_out oid={} clock={} value={ticks}",
                self.oid, clock as u32
            )
        } else {
            format!(
                "queue_digital_out oid={} clock={} on_ticks={ticks}",
                self.oid, clock as u32
            )
        };
        let bytes = self.mcu.serial.msgparser.read().unwrap().create_command(&cmd)?;
        self.mcu
            .serial
            .raw_send(&bytes, minclock, clock, Some(self.cq));
        Ok(())
    }
}

/// Multi-pin PWM / Digital Output (`[output_pin ...]` and `[multi_pin ...]`).
pub struct OutputPin {
    pub name: String,
    pub is_pwm: bool,
    pub scale: f64,
    pub last_value: Mutex<f64>,
    pub shutdown_value: f64,
    pwms: Vec<Arc<McuPwm>>,
    digitals: Vec<Arc<McuDigitalOut>>,
}

impl OutputPin {
    pub fn new_pwm(
        name: &str,
        pwms: Vec<Arc<McuPwm>>,
        scale: f64,
        initial_value: f64,
        shutdown_value: f64,
    ) -> Self {
        Self {
            name: name.to_string(),
            is_pwm: true,
            scale: if scale > 0.0 { scale } else { 1.0 },
            last_value: Mutex::new(initial_value / scale.max(1.0e-9)),
            shutdown_value: shutdown_value / scale.max(1.0e-9),
            pwms,
            digitals: Vec::new(),
        }
    }

    pub fn new_digital(
        name: &str,
        digitals: Vec<Arc<McuDigitalOut>>,
        initial_value: bool,
        shutdown_value: bool,
    ) -> Self {
        Self {
            name: name.to_string(),
            is_pwm: false,
            scale: 1.0,
            last_value: Mutex::new(if initial_value { 1.0 } else { 0.0 }),
            shutdown_value: if shutdown_value { 1.0 } else { 0.0 },
            pwms: Vec::new(),
            digitals,
        }
    }

    pub fn set_value(&self, print_time: f64, raw_val: f64) -> Result<(), McuError> {
        let norm = (raw_val / self.scale).clamp(0.0, 1.0);
        if self.is_pwm {
            for p in &self.pwms {
                p.set_pwm(print_time, norm)?;
            }
            *self.last_value.lock().unwrap() = norm;
        } else {
            let b = norm >= 0.5;
            for d in &self.digitals {
                d.set_digital(print_time, b)?;
            }
            *self.last_value.lock().unwrap() = if b { 1.0 } else { 0.0 };
        }
        Ok(())
    }

    pub fn value(&self) -> f64 {
        *self.last_value.lock().unwrap()
    }
}

// ============================================================================
// Buttons & Filament Switch Sensor (`extras/buttons.py`, `filament_switch_sensor.py`)
// ============================================================================

type ButtonCallback = Arc<dyn Fn(f64, bool) + Send + Sync>;

pub struct McuButtons {
    pub mcu: Arc<Mcu>,
    pub oid: u32,
    pins: Vec<(String, i32, bool, ButtonCallback)>,
    invert_mask: u8,
    /// `(cumulative_ack_count, last_logical_button_mask)` (`klippy/extras/buttons.py:MCU_buttons`).
    state: Mutex<(i64, u8)>,
    cq: *mut CommandQueue,
}

unsafe impl Send for McuButtons {}
unsafe impl Sync for McuButtons {}

impl McuButtons {
    pub fn new(
        mcu: Arc<Mcu>,
        pins: Vec<(PinParams, ButtonCallback)>,
    ) -> Arc<Self> {
        let oid = mcu.create_oid();
        let cq = mcu.serial.alloc_command_queue();
        let entries: Vec<_> = pins
            .into_iter()
            .map(|(pp, cb)| (pp.pin, pp.pullup, pp.invert, cb))
            .collect();
        let mut invert_mask: u8 = 0;
        for (idx, (_, _, invert, _)) in entries.iter().enumerate() {
            if idx < 8 && *invert {
                invert_mask |= 1u8 << idx;
            }
        }
        let btn = Arc::new(Self {
            mcu: Arc::clone(&mcu),
            oid,
            pins: entries,
            invert_mask,
            state: Mutex::new((0, 0)),
            cq,
        });
        let btn_cfg = Arc::clone(&btn);
        mcu.register_config_callback(move |m| {
            *btn_cfg.state.lock().unwrap() = (0, 0);
            m.add_config_cmd(
                format!(
                    "config_buttons oid={} button_count={}",
                    btn_cfg.oid,
                    btn_cfg.pins.len()
                ),
                false,
                false,
            );
            for (idx, (pin, pullup, _, _)) in btn_cfg.pins.iter().enumerate() {
                m.add_config_cmd(
                    format!(
                        "buttons_add oid={} pos={idx} pin={pin} pull_up={pullup}",
                        btn_cfg.oid
                    ),
                    false,
                    false,
                );
            }
            m.add_config_cmd(
                format!(
                    "buttons_query oid={} clock=0 rest_ticks=0 retransmit_count=0 invert=0",
                    btn_cfg.oid
                ),
                false,
                true,
            );
            let clock = m.get_query_slot(btn_cfg.oid);
            let rest_ticks = m.seconds_to_clock(0.002);
            let inv = btn_cfg.invert_mask;
            m.add_config_cmd(
                format!(
                    "buttons_query oid={} clock={clock} rest_ticks={rest_ticks} retransmit_count=50 invert={inv}",
                    btn_cfg.oid
                ),
                true,
                false,
            );
            let weak_btn = Arc::downgrade(&btn_cfg);
            m.serial
                .register_response("buttons_state", Some(btn_cfg.oid), move |resp| {
                    if let Some(b) = weak_btn.upgrade() {
                        b.handle_state(resp);
                    }
                });
            Ok(())
        });
        btn
    }

    fn handle_state(&self, resp: WireResponse) {
        let params_ack = (resp.msg.get_u32("ack_count").unwrap_or(0) & 0xff) as i64;
        let state_bytes = resp.msg.get_bytes("state").unwrap_or(&[]);
        if state_bytes.is_empty() {
            return;
        }

        let (new_count, transitions) = {
            let mut st = self.state.lock().unwrap();
            let ack_count = st.0;
            // Signed 8-bit modular expansion (`klippy/extras/buttons.py:61-63`):
            let mut ack_diff = (params_ack - ack_count) & 0xff;
            if (ack_diff & 0x80) != 0 {
                ack_diff -= 0x100;
            }
            let msg_ack_count = ack_count + ack_diff;
            let raw_new_count = msg_ack_count + (state_bytes.len() as i64) - ack_count;
            if raw_new_count <= 0 {
                return;
            }
            let take_n = (raw_new_count as usize).min(state_bytes.len());
            let new_buttons = &state_bytes[state_bytes.len() - take_n..];
            st.0 = ack_count + (take_n as i64);

            let mut fired: Vec<(usize, bool)> = Vec::new();
            for &raw_byte in new_buttons {
                // `button ^= self.invert` (`buttons.py:76`): logical pressed bitmask (`0` = unpressed).
                let logical_btn = raw_byte ^ self.invert_mask;
                let changed = logical_btn ^ st.1;
                st.1 = logical_btn;
                for (idx, _) in self.pins.iter().enumerate() {
                    if idx < 8 && (changed & (1u8 << idx)) != 0 {
                        let pressed = ((logical_btn >> idx) & 1) != 0;
                        fired.push((idx, pressed));
                    }
                }
            }
            (take_n as u32, fired)
        };

        // Send DELTA `count={new_count}` (`src/buttons.c:124`: `b->ack_count += count;`)
        if let Ok(ack_cmd) = self
            .mcu
            .serial
            .msgparser
            .read()
            .unwrap()
            .create_command(&format!("buttons_ack oid={} count={new_count}", self.oid))
        {
            self.mcu.serial.raw_send(&ack_cmd, 0, 0, Some(self.cq));
        }

        let event_pt = self.mcu.estimated_print_time(resp.receive_time);
        for (idx, pressed) in transitions {
            (self.pins[idx].3)(event_pt, pressed);
        }
    }
}

pub struct FilamentSwitchSensor {
    pub name: String,
    pub pause_on_runout: bool,
    pub runout_gcode: Option<String>,
    pub insert_gcode: Option<String>,
    pub enabled: AtomicBool,
    pub filament_detected: AtomicBool,
    pub runout_triggered: AtomicBool,
    /// Armed once initial boot-time `buttons_state` sync has settled so startup presence
    /// never triggers a false filament-swap calibration invalidation.
    pub swap_tracking_armed: AtomicBool,
    /// Latched on any physical `present <-> absent` edge after `swap_tracking_armed` is set
    /// (including when `enabled == false` during `UNLOAD_FILAMENT`).
    pub swap_detected: AtomicBool,
}

impl FilamentSwitchSensor {
    pub fn new(
        name: &str,
        pause_on_runout: bool,
        runout_gcode: Option<String>,
        insert_gcode: Option<String>,
        initial_detected: bool,
    ) -> Arc<Self> {
        Arc::new(Self {
            name: name.to_string(),
            pause_on_runout,
            runout_gcode,
            insert_gcode,
            enabled: AtomicBool::new(true),
            filament_detected: AtomicBool::new(initial_detected),
            runout_triggered: AtomicBool::new(false),
            swap_tracking_armed: AtomicBool::new(false),
            swap_detected: AtomicBool::new(false),
        })
    }

    /// Arm physical swap detection after initial boot `buttons_state` packets have settled.
    pub fn arm_swap_tracking(&self) {
        self.swap_detected.store(false, Ordering::Release);
        self.swap_tracking_armed.store(true, Ordering::Release);
    }

    pub fn note_filament_present(&self, is_present: bool) {
        let was_present = self.filament_detected.swap(is_present, Ordering::AcqRel);
        if was_present != is_present && self.swap_tracking_armed.load(Ordering::Acquire) {
            self.swap_detected.store(true, Ordering::Release);
        }
        if !self.enabled.load(Ordering::Acquire) {
            return;
        }
        if was_present && !is_present {
            self.runout_triggered.store(true, Ordering::Release);
        }
    }
}

// ============================================================================
// Pulse Counter & Fan Tachometer (`extras/pulse_counter.py`, `fan_feedback`)
// ============================================================================

#[derive(Debug, Default)]
struct TachState {
    last_count: u64,
    last_time: Option<f64>,
    freq_hz: f64,
}

pub struct McuPulseCounter {
    pub mcu: Arc<Mcu>,
    pub oid: u32,
    pub pin: String,
    pub pullup: i32,
    pub sample_time: f64,
    pub poll_time: f64,
    pub ppr: u32,
    poll_ticks: AtomicU64,
    state: Mutex<TachState>,
}

impl McuPulseCounter {
    pub fn new(
        mcu: Arc<Mcu>,
        pin_params: &PinParams,
        sample_time: f64,
        poll_time: f64,
        ppr: u32,
    ) -> Arc<Self> {
        let oid = mcu.create_oid();
        let ctr = Arc::new(Self {
            mcu: Arc::clone(&mcu),
            oid,
            pin: pin_params.pin.clone(),
            pullup: pin_params.pullup,
            sample_time: sample_time.max(0.01),
            poll_time: poll_time.max(0.0001),
            ppr: ppr.max(1),
            poll_ticks: AtomicU64::new(0),
            state: Mutex::new(TachState::default()),
        });
        let ctr_cfg = Arc::clone(&ctr);
        mcu.register_config_callback(move |m| {
            m.add_config_cmd(
                format!(
                    "config_counter oid={} pin={} pull_up={}",
                    ctr_cfg.oid, ctr_cfg.pin, ctr_cfg.pullup
                ),
                false,
                false,
            );
            let clock = m.get_query_slot(ctr_cfg.oid);
            let pticks = m.seconds_to_clock(ctr_cfg.poll_time);
            let sticks = m.seconds_to_clock(ctr_cfg.sample_time);
            ctr_cfg.poll_ticks.store(pticks, Ordering::Relaxed);
            m.add_config_cmd(
                format!(
                    "query_counter oid={} clock={clock} poll_ticks={pticks} sample_ticks={sticks}",
                    ctr_cfg.oid
                ),
                true,
                false,
            );
            let weak_ctr = Arc::downgrade(&ctr_cfg);
            m.serial
                .register_response("counter_state", Some(ctr_cfg.oid), move |resp| {
                    if let Some(c) = weak_ctr.upgrade() {
                        c.handle_counter_state(resp);
                    }
                });
            Ok(())
        });
        ctr
    }

    pub fn handle_counter_state(&self, resp: WireResponse) {
        let next_c32 = resp.msg.get_u32("next_clock").unwrap_or(0);
        let count32 = resp.msg.get_u32("count").unwrap_or(0);
        let count_c32 = resp.msg.get_u32("count_clock").unwrap_or(0);

        let next_clock = self.mcu.clocksync.clock32_to_clock64(next_c32);
        let pticks = self.poll_ticks.load(Ordering::Relaxed);
        let time = self
            .mcu
            .clock_to_print_time(next_clock.saturating_sub(pticks));
        let count_clock = self.mcu.clocksync.clock32_to_clock64(count_c32);
        let count_time = self.mcu.clock_to_print_time(count_clock);

        let mut st = self.state.lock().unwrap();
        let delta_count = (count32.wrapping_sub(st.last_count as u32)) as u64;
        let new_count = st.last_count + delta_count;
        if let Some(prev_time) = st.last_time {
            let dt = count_time - prev_time;
            if dt > 0.0 && delta_count > 0 {
                st.last_time = Some(count_time);
                st.freq_hz = (delta_count as f64) / dt;
            } else {
                st.last_time = Some(time);
                st.freq_hz = 0.0;
            }
        } else {
            st.last_time = Some(time);
        }
        st.last_count = new_count;
    }

    pub fn frequency_hz(&self) -> f64 {
        self.state.lock().unwrap().freq_hz
    }

    pub fn rpm(&self) -> f64 {
        // `pulse_counter` counts BOTH rising and falling edges (2 edges per pulse),
        // matching upstream Klipper `klippy/extras/fan.py:FanTachometer` (`freq * 30.0 / ppr`).
        self.frequency_hz() * 30.0 / (self.ppr as f64)
    }
}

// ============================================================================
// ADC & Temperature Sensors (`thermistor.py`, `adc_temperature.py`,
// `temperature_mcu.py` + `0010-temperature-mcu-gd32f303.patch`, `temperature_host`)
// ============================================================================

type AdcCallback = Arc<dyn Fn(f64, f64) + Send + Sync>;

pub struct McuAdc {
    pub mcu: Arc<Mcu>,
    pub oid: u32,
    pub pin: String,
    pub sample_time: f64,
    pub sample_count: u32,
    pub report_time: f64,
    pub range_check_count: u32,
    /// `(min_adc, max_adc)` firmware range check; widened when a shared pin gains listeners.
    range: Mutex<(f64, f64)>,
    inv_max_adc: Mutex<f64>,
    report_clock: AtomicU64,
    last_state: Mutex<(f64, f64)>,
    /// Multiple listeners (e.g. `chamber_temperature` sensor + chamber heater on shared `PC5`).
    callbacks: Mutex<Vec<AdcCallback>>,
}

impl McuAdc {
    pub fn new(
        mcu: Arc<Mcu>,
        pin_name: &str,
        min_adc: f64,
        max_adc: f64,
    ) -> Arc<Self> {
        let oid = mcu.create_oid();
        let adc = Arc::new(Self {
            mcu: Arc::clone(&mcu),
            oid,
            pin: pin_name.to_string(),
            sample_time: ADC_SAMPLE_TIME,
            sample_count: ADC_SAMPLE_COUNT,
            report_time: ADC_REPORT_TIME,
            range_check_count: ADC_RANGE_CHECK_COUNT,
            range: Mutex::new((min_adc.clamp(0.0, 1.0), max_adc.clamp(0.0, 1.0))),
            inv_max_adc: Mutex::new(1.0 / (4095.0 * ADC_SAMPLE_COUNT as f64)),
            report_clock: AtomicU64::new(0),
            last_state: Mutex::new((0.0, 0.0)),
            callbacks: Mutex::new(Vec::new()),
        });
        let adc_cfg = Arc::clone(&adc);
        mcu.register_config_callback(move |m| {
            m.add_config_cmd(
                format!("config_analog_in oid={} pin={}", adc_cfg.oid, adc_cfg.pin),
                false,
                false,
            );
            let adc_max = m.get_constant_f64("ADC_MAX").unwrap_or(4095.0);
            let max_sample_val = adc_max * (adc_cfg.sample_count as f64);
            *adc_cfg.inv_max_adc.lock().unwrap() = 1.0 / max_sample_val;

            let clock = m.get_query_slot(adc_cfg.oid);
            let sample_ticks = m.seconds_to_clock(adc_cfg.sample_time);
            let report_ticks = m.seconds_to_clock(adc_cfg.report_time);
            adc_cfg.report_clock.store(report_ticks, Ordering::Relaxed);
            let (min_adc, max_adc) = adc_cfg.adc_range();
            let min_raw = ((min_adc * max_sample_val) as u32).min(0xffff);
            let max_raw = ((max_adc * max_sample_val).ceil() as u32).min(0xffff);

            m.add_config_cmd(
                format!(
                    "query_analog_in oid={} clock={clock} sample_ticks={sample_ticks} sample_count={} rest_ticks={report_ticks} min_value={min_raw} max_value={max_raw} range_check_count={}",
                    adc_cfg.oid, adc_cfg.sample_count, adc_cfg.range_check_count
                ),
                true,
                false,
            );
            let weak_adc = Arc::downgrade(&adc_cfg);
            m.serial
                .register_response("analog_in_state", Some(adc_cfg.oid), move |resp| {
                    if let Some(a) = weak_adc.upgrade() {
                        a.handle_analog_in_state(resp);
                    }
                });
            Ok(())
        });
        adc
    }

    /// Register an additional `(read_time, adc_value)` listener (all listeners receive every sample).
    pub fn add_callback<F>(&self, cb: F)
    where
        F: Fn(f64, f64) + Send + Sync + 'static,
    {
        self.callbacks.lock().unwrap().push(Arc::new(cb));
    }

    pub fn callback_count(&self) -> usize {
        self.callbacks.lock().unwrap().len()
    }

    /// Current firmware range-check window `(min_adc, max_adc)`.
    pub fn adc_range(&self) -> (f64, f64) {
        *self.range.lock().unwrap()
    }

    /// Widen the range-check window to also cover `(min_adc, max_adc)` (shared-pin listeners).
    /// Must be called before `finalize_configuration`.
    pub fn widen_range(&self, min_adc: f64, max_adc: f64) {
        let mut r = self.range.lock().unwrap();
        r.0 = r.0.min(min_adc.clamp(0.0, 1.0));
        r.1 = r.1.max(max_adc.clamp(0.0, 1.0));
    }

    pub fn last_value(&self) -> (f64, f64) {
        *self.last_state.lock().unwrap()
    }

    /// Handle both K2/legacy single-sample `analog_in_state ... value=%hu` AND
    /// modern Klipper batched `analog_in_state ... values=%*s` (`<H` little-endian `u16` array).
    pub fn handle_analog_in_state(&self, resp: WireResponse) {
        let next_c32 = resp.msg.get_u32("next_clock").unwrap_or(0);
        let next_clock = self.mcu.clocksync.clock32_to_clock64(next_c32);
        let rticks = self.report_clock.load(Ordering::Relaxed);
        let inv = *self.inv_max_adc.lock().unwrap();
        let cbs: Vec<AdcCallback> = self.callbacks.lock().unwrap().clone();

        if let Some(bytes) = resp.msg.get_bytes("values") {
            let count = bytes.len() / 2;
            if count == 0 {
                return;
            }
            for i in 0..count {
                let raw = u16::from_le_bytes([bytes[i * 2], bytes[i * 2 + 1]]) as f64;
                let val = (raw * inv).clamp(0.0, 1.0);
                let back = ((count - i) as u64).saturating_mul(rticks);
                let sample_pt = self.mcu.clock_to_print_time(next_clock.saturating_sub(back));
                *self.last_state.lock().unwrap() = (val, sample_pt);
                for cb in &cbs {
                    cb(sample_pt, val);
                }
            }
        } else if let Some(raw_val) = resp.msg.get_u32("value") {
            let val = ((raw_val as f64) * inv).clamp(0.0, 1.0);
            let sample_pt = self.mcu.clock_to_print_time(next_clock.saturating_sub(rticks));
            *self.last_state.lock().unwrap() = (val, sample_pt);
            for cb in &cbs {
                cb(sample_pt, val);
            }
        }
    }
}

/// Shares one [`McuAdc`] (one `config_analog_in` OID) per physical `(mcu, pin)`, so
/// `[duplicate_pin_override]` pins such as K2 Plus `PC5` feed every listener from a single
/// `analog_in_state` stream instead of double-allocating the ADC channel.
#[derive(Default)]
pub struct McuAdcPool {
    adcs: FxHashMap<(String, String), Arc<McuAdc>>,
}

impl McuAdcPool {
    pub fn new() -> Self {
        Self::default()
    }

    /// Return the existing ADC for `(mcu.name, pin)` (widening its range check), or create one.
    pub fn get_or_create(
        &mut self,
        mcu: &Arc<Mcu>,
        pin_name: &str,
        min_adc: f64,
        max_adc: f64,
    ) -> Arc<McuAdc> {
        let key = (mcu.name.clone(), pin_name.to_string());
        if let Some(existing) = self.adcs.get(&key) {
            existing.widen_range(min_adc, max_adc);
            return Arc::clone(existing);
        }
        let adc = McuAdc::new(Arc::clone(mcu), pin_name, min_adc, max_adc);
        self.adcs.insert(key, Arc::clone(&adc));
        adc
    }

    pub fn len(&self) -> usize {
        self.adcs.len()
    }

    pub fn is_empty(&self) -> bool {
        self.adcs.is_empty()
    }
}

pub trait TemperatureConverter: Send + Sync {
    fn calc_temp(&self, adc: f64) -> f64;
    fn calc_adc(&self, temp: f64) -> f64;
}

/// Steinhart-Hart 3-point or Beta NTC thermistor (`klippy/extras/thermistor.py`).
#[derive(Debug, Clone)]
pub struct SteinhartHartThermistor {
    pub pullup: f64,
    pub inline_resistor: f64,
    pub c1: f64,
    pub c2: f64,
    pub c3: f64,
}

impl SteinhartHartThermistor {
    pub fn from_three_points(
        pullup: f64,
        inline_resistor: f64,
        t1_c: f64,
        r1: f64,
        t2_c: f64,
        r2: f64,
        t3_c: f64,
        r3: f64,
    ) -> Result<Self, McuError> {
        if r1 <= 0.0 || r2 <= 0.0 || r3 <= 0.0 {
            return Err(McuError::ConfigError("thermistor resistances must be > 0".into()));
        }
        let inv_t1 = 1.0 / (t1_c - KELVIN_TO_CELSIUS);
        let inv_t2 = 1.0 / (t2_c - KELVIN_TO_CELSIUS);
        let inv_t3 = 1.0 / (t3_c - KELVIN_TO_CELSIUS);
        let l1 = r1.ln();
        let l2 = r2.ln();
        let l3 = r3.ln();
        let l13 = l1 * l1 * l1;
        let l23 = l2 * l2 * l2;
        let l33 = l3 * l3 * l3;

        let y2 = (inv_t2 - inv_t1) / (l2 - l1);
        let y3 = (inv_t3 - inv_t1) / (l3 - l1);
        let c3 = ((y3 - y2) / (l3 - l2)) / (l1 + l2 + l3);
        let c2 = y2 - c3 * (l1 * l1 + l1 * l2 + l2 * l2);
        let c1 = inv_t1 - (c2 + l1 * l1 * c3) * l1;
        let _ = (l13, l23, l33);
        Ok(Self {
            pullup,
            inline_resistor,
            c1,
            c2,
            c3,
        })
    }

    pub fn from_beta(
        pullup: f64,
        inline_resistor: f64,
        t1_c: f64,
        r1: f64,
        beta: f64,
    ) -> Result<Self, McuError> {
        if r1 <= 0.0 || beta <= 0.0 {
            return Err(McuError::ConfigError("thermistor r1 and beta must be > 0".into()));
        }
        let inv_t1 = 1.0 / (t1_c - KELVIN_TO_CELSIUS);
        let c2 = 1.0 / beta;
        let c1 = inv_t1 - c2 * r1.ln();
        Ok(Self {
            pullup,
            inline_resistor,
            c1,
            c2,
            c3: 0.0,
        })
    }

    /// Look up any of Klipper's 8 standard built-in thermistors from `temperature_sensors.cfg`.
    pub fn builtin(name: &str, pullup: f64, inline_resistor: f64) -> Option<Self> {
        match name {
            "ATC Semitec 104GT-2" => {
                Self::from_three_points(pullup, inline_resistor, 20.0, 126_800.0, 150.0, 1360.0, 300.0, 80.65).ok()
            }
            "ATC Semitec 104NT-4-R025H42G" => {
                Self::from_three_points(pullup, inline_resistor, 25.0, 100_000.0, 160.0, 1074.0, 300.0, 82.78).ok()
            }
            "EPCOS 100K B57560G104F" => {
                Self::from_three_points(pullup, inline_resistor, 25.0, 100_000.0, 150.0, 1641.9, 250.0, 226.15).ok()
            }
            "Generic 3950" => {
                Self::from_three_points(pullup, inline_resistor, 25.0, 100_000.0, 150.0, 1770.0, 250.0, 230.0).ok()
            }
            "SliceEngineering 450" => {
                Self::from_three_points(pullup, inline_resistor, 25.0, 500_000.0, 200.0, 3734.0, 400.0, 240.0).ok()
            }
            "TDK NTCG104LH104JT1" => {
                Self::from_three_points(pullup, inline_resistor, 25.0, 100_000.0, 50.0, 31_230.0, 125.0, 2066.0).ok()
            }
            "Honeywell 100K 135-104LAG-J01" => {
                Self::from_beta(pullup, inline_resistor, 25.0, 100_000.0, 3974.0).ok()
            }
            "NTC 100K MGB18-104F39050L32" => {
                Self::from_beta(pullup, inline_resistor, 25.0, 100_000.0, 4100.0).ok()
            }
            // K2 / K2 Plus custom thermistors from `config/mainline_stage2_k2plus.cfg`
            "k2_nozzle_thermistor" => {
                Self::from_three_points(pullup, inline_resistor, 25.0, 260_000.0, 220.0, 738.0, 350.0, 98.0).ok()
            }
            "k2_bed_thermistor" => {
                Self::from_three_points(pullup, inline_resistor, 25.0, 100_000.0, 50.0, 27_586.0, 100.0, 6610.0).ok()
            }
            _ => None,
        }
    }
}

impl TemperatureConverter for SteinhartHartThermistor {
    fn calc_temp(&self, adc: f64) -> f64 {
        let adc = adc.clamp(0.000_01, 0.999_99);
        let r = (self.pullup * adc / (1.0 - adc) - self.inline_resistor).max(1.0);
        let ln_r = r.ln();
        let inv_t = self.c1 + self.c2 * ln_r + self.c3 * ln_r * ln_r * ln_r;
        (1.0 / inv_t) + KELVIN_TO_CELSIUS
    }

    fn calc_adc(&self, temp: f64) -> f64 {
        if temp <= KELVIN_TO_CELSIUS {
            return 1.0;
        }
        let inv_t = 1.0 / (temp - KELVIN_TO_CELSIUS);
        let ln_r = if self.c3 != 0.0 {
            let y = (self.c1 - inv_t) / (2.0 * self.c3);
            let x = ((self.c2 / (3.0 * self.c3)).powi(3) + y * y).max(0.0).sqrt();
            (x - y).cbrt() - (x + y).cbrt()
        } else {
            (inv_t - self.c1) / self.c2
        };
        let r = ln_r.exp() + self.inline_resistor;
        (r / (self.pullup + r)).clamp(0.0, 1.0)
    }
}

/// Piecewise linear voltage or resistance temperature table (`klippy/extras/adc_temperature.py`),
/// covering `PT1000`, `PT100 INA826`, `AD595`..`AD8497`, and custom `[adc_temperature ...]`.
#[derive(Debug, Clone)]
pub struct LinearAdcTemperature {
    /// Sorted by `adc` ascending: `(adc, slope, base_temp_at_zero_adc)`
    slopes: Vec<(f64, f64, f64)>,
    points: Vec<(f64, f64)>, // `(adc, temp)`
}

impl LinearAdcTemperature {
    /// Build from `(temp_c, adc_normalized)` pairs (`adc` in `[0.0, 1.0]`).
    pub fn from_adc_points(mut pts: Vec<(f64, f64)>) -> Result<Self, McuError> {
        if pts.len() < 2 {
            return Err(McuError::ConfigError(
                "adc_temperature requires at least 2 points".into(),
            ));
        }
        // Convert `(temp_c, adc)` -> `(adc, temp_c)` sorted by `adc`
        let mut by_adc: Vec<(f64, f64)> = pts.drain(..).map(|(t, a)| (a, t)).collect();
        by_adc.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));

        let mut slopes = Vec::with_capacity(by_adc.len() - 1);
        for w in by_adc.windows(2) {
            let (a0, t0) = w[0];
            let (a1, t1) = w[1];
            if (a1 - a0).abs() <= 1.0e-12 {
                return Err(McuError::ConfigError(
                    "duplicate ADC values in adc_temperature table".into(),
                ));
            }
            let gain = (t1 - t0) / (a1 - a0);
            let offset = t0 - a0 * gain;
            slopes.push((a1, gain, offset));
        }
        Ok(Self {
            slopes,
            points: by_adc,
        })
    }

    pub fn from_voltage_table(adc_voltage: f64, voltage_offset: f64, table: &[(f64, f64)]) -> Result<Self, McuError> {
        let mut pts = Vec::with_capacity(table.len());
        for &(temp, v) in table {
            let adc = (v - voltage_offset) / adc_voltage;
            pts.push((temp, adc));
        }
        Self::from_adc_points(pts)
    }

    pub fn from_resistance_table(pullup: f64, inline_resistor: f64, table: &[(f64, f64)]) -> Result<Self, McuError> {
        let mut pts = Vec::with_capacity(table.len());
        for &(temp, r_raw) in table {
            let r = (r_raw + inline_resistor).max(0.0);
            let adc = r / (pullup + r);
            pts.push((temp, adc));
        }
        Self::from_adc_points(pts)
    }

    pub fn builtin(name: &str, pullup: f64, inline_resistor: f64, adc_voltage: f64, voltage_offset: f64) -> Option<Self> {
        match name {
            "PT1000" => {
                // IEC 60751 Callendar-Van Dusen table (-200..800 C in 10 C steps)
                let mut tbl = Vec::with_capacity(101);
                let (r0, a, b) = (1000.0, 3.9083e-3, -5.775e-7);
                for step in -20..=80 {
                    let t = (step * 10) as f64;
                    let r = r0 * (1.0 + a * t + b * t * t);
                    tbl.push((t, r));
                }
                Self::from_resistance_table(pullup, inline_resistor, &tbl).ok()
            }
            "PT100 INA826" => Self::from_voltage_table(
                adc_voltage,
                voltage_offset,
                &[(0.0, 0.0), (100.0, 1.031), (200.0, 2.025), (300.0, 2.981), (400.0, 3.900)],
            )
            .ok(),
            "AD595" => Self::from_voltage_table(
                adc_voltage,
                voltage_offset,
                &[(0.0, 0.0027), (50.0, 0.505), (100.0, 1.015), (200.0, 2.046), (300.0, 3.099), (400.0, 4.149), (500.0, 5.197)],
            )
            .ok(),
            "AD597" => Self::from_voltage_table(
                adc_voltage,
                voltage_offset,
                &[(10.0, 0.098), (100.0, 1.001), (200.0, 2.011), (300.0, 3.005), (400.0, 3.997), (500.0, 4.996)],
            )
            .ok(),
            "AD8494" => Self::from_voltage_table(adc_voltage, voltage_offset, &[(0.0, 0.0), (500.0, 2.5)]).ok(),
            "AD8495" => Self::from_voltage_table(adc_voltage, voltage_offset, &[(0.0, 0.0), (500.0, 2.5)]).ok(),
            "AD8496" => Self::from_voltage_table(adc_voltage, voltage_offset, &[(0.0, 0.0), (500.0, 2.5)]).ok(),
            "AD8497" => Self::from_voltage_table(adc_voltage, voltage_offset, &[(0.0, 0.0), (500.0, 2.5)]).ok(),
            _ => None,
        }
    }
}

impl TemperatureConverter for LinearAdcTemperature {
    fn calc_temp(&self, adc: f64) -> f64 {
        for &(upper_adc, gain, offset) in &self.slopes {
            if adc <= upper_adc {
                return adc * gain + offset;
            }
        }
        let &(_, gain, offset) = self.slopes.last().unwrap();
        adc * gain + offset
    }

    fn calc_adc(&self, temp: f64) -> f64 {
        let mut best_a0 = self.points[0].0;
        for w in self.points.windows(2) {
            let (a0, t0) = w[0];
            let (a1, t1) = w[1];
            let lo = t0.min(t1);
            let hi = t0.max(t1);
            if temp >= lo && temp <= hi {
                if (t1 - t0).abs() <= 1.0e-12 {
                    return a0;
                }
                return (a0 + (temp - t0) * (a1 - a0) / (t1 - t0)).clamp(0.0, 1.0);
            }
            best_a0 = a1;
        }
        if (self.points.first().unwrap().1 - temp).abs()
            < (self.points.last().unwrap().1 - temp).abs()
        {
            self.points.first().unwrap().0.clamp(0.0, 1.0)
        } else {
            best_a0.clamp(0.0, 1.0)
        }
    }
}

/// On-die MCU internal temperature sensor (`temperature_mcu.py` + `0010-temperature-mcu-gd32f303.patch`).
#[derive(Debug, Clone)]
pub struct McuInternalTempConverter {
    pub mcu_type: String,
    pub base_temperature: f64,
    pub slope: f64,
}

impl McuInternalTempConverter {
    pub fn for_mcu_type(mcu_type: &str) -> Result<Self, McuError> {
        let calc_base = |temp_c: f64, adc: f64, slope: f64| -> f64 { temp_c - adc * slope };
        let (slope, base_temperature) = if mcu_type.starts_with("gd32f303") {
            // K2 / K2 Plus GD32F303 (`0010-temperature-mcu-gd32f303.patch`):
            // V25 = 1.45 V, Avg_Slope = -4.1 mV/C @ Vref = 3.3 V
            let s = 3.3 / -0.004_100;
            (s, calc_base(25.0, 1.45 / 3.3, s))
        } else if mcu_type.starts_with("stm32f1") {
            let s = 3.3 / -0.004_300;
            (s, calc_base(25.0, 1.43 / 3.3, s))
        } else if mcu_type.starts_with("stm32f2") {
            let s = 3.3 / 0.002_500;
            (s, calc_base(25.0, 0.76 / 3.3, s))
        } else if mcu_type.starts_with("stm32f401") || mcu_type.starts_with("stm32f4") {
            let s = 3.3 / 0.002_500;
            (s, calc_base(25.0, 0.76 / 3.3, s))
        } else if mcu_type.starts_with("stm32f0") {
            let s = 3.3 / -0.004_300;
            (s, calc_base(30.0, 1.43 / 3.3, s))
        } else if mcu_type.starts_with("stm32g0")
            || mcu_type.starts_with("stm32g4")
            || mcu_type.starts_with("stm32l4")
        {
            let s = 3.3 / 0.002_500;
            (s, calc_base(30.0, 0.76 / 3.3, s))
        } else if mcu_type.starts_with("rp2040") || mcu_type.starts_with("rp235") {
            let s = 3.3 / -0.001_721;
            (s, calc_base(27.0, 0.706 / 3.3, s))
        } else if mcu_type.starts_with("at91sam") {
            let s = 3.3 / 0.002_650;
            (s, calc_base(27.0, 0.8 / 3.3, s))
        } else {
            return Err(McuError::ConfigError(format!(
                "Unsupported temperature_mcu chip '{mcu_type}'"
            )));
        };
        Ok(Self {
            mcu_type: mcu_type.to_string(),
            base_temperature,
            slope,
        })
    }
}

impl TemperatureConverter for McuInternalTempConverter {
    fn calc_temp(&self, adc: f64) -> f64 {
        self.base_temperature + adc * self.slope
    }

    fn calc_adc(&self, temp: f64) -> f64 {
        ((temp - self.base_temperature) / self.slope).clamp(0.0, 1.0)
    }
}

/// Host Linux SoC thermal zone reader (`temperature_host`, default `/sys/class/thermal/thermal_zone0/temp`).
#[derive(Debug, Clone)]
pub struct HostThermalSensor {
    pub name: String,
    pub path: String,
    pub min_temp: f64,
    pub max_temp: f64,
    last_temp: Arc<Mutex<f64>>,
}

impl HostThermalSensor {
    pub fn new(name: &str, path: Option<&str>, min_temp: f64, max_temp: f64) -> Self {
        Self {
            name: name.to_string(),
            path: path
                .unwrap_or("/sys/class/thermal/thermal_zone0/temp")
                .to_string(),
            min_temp,
            max_temp,
            last_temp: Arc::new(Mutex::new(AMBIENT_TEMP)),
        }
    }

    pub fn sample(&self) -> Result<f64, McuError> {
        let txt = fs::read_to_string(&self.path).map_err(|e| {
            McuError::Io(format!("failed reading host thermal '{}': {e}", self.path))
        })?;
        let millideg: f64 = txt.trim().parse().map_err(|e| {
            McuError::Io(format!("invalid host thermal value in '{}': {e}", self.path))
        })?;
        let temp_c = millideg / 1000.0;
        *self.last_temp.lock().unwrap() = temp_c;
        if temp_c < self.min_temp || temp_c > self.max_temp {
            return Err(McuError::ThermalFault {
                heater: self.name.clone(),
                reason: format!(
                    "Host temperature {temp_c:.1}C outside [{:.1}, {:.1}]",
                    self.min_temp, self.max_temp
                ),
            });
        }
        Ok(temp_c)
    }

    pub fn temperature(&self) -> f64 {
        *self.last_temp.lock().unwrap()
    }
}

/// Resolve any standard or custom sensor definition into a boxed `TemperatureConverter`.
pub fn resolve_temperature_converter(
    sensor_type: &str,
    pullup: f64,
    inline_resistor: f64,
    adc_voltage: f64,
    voltage_offset: f64,
    mcu_type: Option<&str>,
    custom_thermistors: &FxHashMap<String, SteinhartHartThermistor>,
    custom_adc_tables: &FxHashMap<String, LinearAdcTemperature>,
) -> Result<Box<dyn TemperatureConverter>, McuError> {
    if sensor_type == "temperature_mcu" {
        let chip = mcu_type.unwrap_or("gd32f303xe");
        return Ok(Box::new(McuInternalTempConverter::for_mcu_type(chip)?));
    }
    if let Some(custom) = custom_thermistors.get(sensor_type) {
        let mut c = custom.clone();
        c.pullup = pullup;
        c.inline_resistor = inline_resistor;
        return Ok(Box::new(c));
    }
    if let Some(custom_lin) = custom_adc_tables.get(sensor_type) {
        return Ok(Box::new(custom_lin.clone()));
    }
    if let Some(th) = SteinhartHartThermistor::builtin(sensor_type, pullup, inline_resistor) {
        return Ok(Box::new(th));
    }
    if let Some(lin) = LinearAdcTemperature::builtin(
        sensor_type,
        pullup,
        inline_resistor,
        adc_voltage,
        voltage_offset,
    ) {
        return Ok(Box::new(lin));
    }
    Err(McuError::ConfigError(format!(
        "Unknown temperature sensor '{sensor_type}'"
    )))
}

// ============================================================================
// Heaters: PID (+ K2 `>280 °C` High-Temp Gains), Bang-Bang, Autotune & VerifyHeater
// ============================================================================

#[derive(Debug, Clone)]
pub struct ControlPid {
    pub max_power: f64,
    /// Scaled by `1.0 / PID_PARAM_BASE`
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    pub temp_integ_max: f64,
    /// K2 high-temperature PID gain threshold (`0004-heaters-high-temp-pid.patch`, default `280.0`)
    pub high_temp_value: f64,
    pub high_gains: Option<(f64, f64, f64)>,
    pub temp_integ_max_high: f64,
    pub min_deriv_time: f64,
    pub prev_temp: f64,
    pub prev_temp_time: f64,
    pub prev_temp_deriv: f64,
    pub prev_temp_integ: f64,
}

impl ControlPid {
    pub fn new(
        max_power: f64,
        smooth_time: f64,
        raw_kp: f64,
        raw_ki: f64,
        raw_kd: f64,
        high_temp_value: f64,
        raw_high_pid: Option<(f64, f64, f64)>,
    ) -> Self {
        let kp = raw_kp / PID_PARAM_BASE;
        let ki = raw_ki / PID_PARAM_BASE;
        let kd = raw_kd / PID_PARAM_BASE;
        let temp_integ_max = if ki > 0.0 { max_power / ki } else { 0.0 };

        let (high_gains, temp_integ_max_high) = if let Some((hkp, hki, hkd)) = raw_high_pid {
            let skp = hkp / PID_PARAM_BASE;
            let ski = hki / PID_PARAM_BASE;
            let skd = hkd / PID_PARAM_BASE;
            let himax = if ski > 0.0 { max_power / ski } else { 0.0 };
            (Some((skp, ski, skd)), himax)
        } else {
            (None, 0.0)
        };

        Self {
            max_power,
            kp,
            ki,
            kd,
            temp_integ_max,
            high_temp_value,
            high_gains,
            temp_integ_max_high,
            min_deriv_time: smooth_time.max(0.001),
            prev_temp: AMBIENT_TEMP,
            prev_temp_time: 0.0,
            prev_temp_deriv: 0.0,
            prev_temp_integ: 0.0,
        }
    }

    pub fn active_gains(&self, target_temp: f64) -> (f64, f64, f64, f64) {
        if let Some((hkp, hki, hkd)) = self.high_gains {
            if target_temp > self.high_temp_value {
                return (hkp, hki, hkd, self.temp_integ_max_high);
            }
        }
        (self.kp, self.ki, self.kd, self.temp_integ_max)
    }

    pub fn temperature_update(&mut self, read_time: f64, temp: f64, target_temp: f64) -> f64 {
        self.temperature_update_with_feedforward(read_time, temp, target_temp, 0.0)
    }

    pub fn temperature_update_with_feedforward(
        &mut self,
        read_time: f64,
        temp: f64,
        target_temp: f64,
        feedforward_pwm: f64,
    ) -> f64 {
        let time_diff = (read_time - self.prev_temp_time).max(0.0);
        let temp_diff = temp - self.prev_temp;
        let temp_deriv = if time_diff >= self.min_deriv_time {
            temp_diff / time_diff
        } else {
            (self.prev_temp_deriv * (self.min_deriv_time - time_diff) + temp_diff)
                / self.min_deriv_time
        };

        let (kp, ki, kd, integ_max) = self.active_gains(target_temp);
        let temp_err = target_temp - temp;
        let temp_integ = (self.prev_temp_integ + temp_err * time_diff).clamp(0.0, integ_max);
        let ff = if feedforward_pwm.is_finite() {
            feedforward_pwm.max(0.0)
        } else {
            0.0
        };
        let pid_co = kp * temp_err + ki * temp_integ - kd * temp_deriv;
        let co = pid_co + ff;
        let bounded_co = co.clamp(0.0, self.max_power);

        self.prev_temp = temp;
        self.prev_temp_time = read_time;
        self.prev_temp_deriv = temp_deriv;
        // Anti-windup: freeze positive integration when PID + feedforward saturates max_power,
        // while always allowing negative error (`temp_err < 0`) to unwind the integrator.
        if (co - bounded_co).abs() <= 1.0e-12 || temp_err < 0.0 {
            self.prev_temp_integ = temp_integ;
        }
        bounded_co
    }

    pub fn check_busy(&self, smoothed_temp: f64, target_temp: f64) -> bool {
        (target_temp - smoothed_temp).abs() > PID_SETTLE_DELTA
            || self.prev_temp_deriv.abs() > PID_SETTLE_SLOPE
    }
}

#[derive(Debug, Clone)]
pub struct ControlBangBang {
    pub max_power: f64,
    pub max_delta: f64,
    pub heating: bool,
}

impl ControlBangBang {
    pub fn new(max_power: f64, max_delta: f64) -> Self {
        Self {
            max_power,
            max_delta: max_delta.max(0.1),
            heating: false,
        }
    }

    pub fn temperature_update(&mut self, temp: f64, target_temp: f64) -> f64 {
        if self.heating && temp >= target_temp + self.max_delta {
            self.heating = false;
        } else if !self.heating && temp <= target_temp - self.max_delta {
            self.heating = true;
        }
        if self.heating {
            self.max_power
        } else {
            0.0
        }
    }

    pub fn check_busy(&self, smoothed_temp: f64, target_temp: f64) -> bool {
        smoothed_temp < target_temp - self.max_delta
    }
}

/// Relay autotune (`PID_CALIBRATE` / `ControlAutoTune` in `pid_calibrate.py` + `0004-heaters-high-temp-pid.patch`).
#[derive(Debug, Clone)]
pub struct ControlAutoTune {
    pub heater_max_power: f64,
    pub calibrate_temp: f64,
    pub active_target: f64,
    pub heating: bool,
    pub peak: f64,
    pub peak_time: f64,
    pub peaks: Vec<(f64, f64)>,
    pub temp_samples: Vec<(f64, f64)>,
    pub pwm_samples: Vec<(f64, f64)>,
    last_pwm: f64,
}

impl ControlAutoTune {
    pub fn new(heater_max_power: f64, target: f64) -> Self {
        Self {
            heater_max_power,
            calibrate_temp: target,
            active_target: target,
            heating: false,
            peak: 0.0,
            peak_time: 0.0,
            peaks: Vec::new(),
            temp_samples: Vec::new(),
            pwm_samples: Vec::new(),
            last_pwm: 0.0,
        }
    }

    /// Feed a temperature sample; returns `(pwm_output, updated_effective_target)`.
    pub fn temperature_update(&mut self, read_time: f64, temp: f64, pwm_delay: f64) -> (f64, f64) {
        self.temp_samples.push((read_time, temp));
        if self.heating && temp >= self.active_target {
            self.heating = false;
            self.check_peaks();
            self.active_target = self.calibrate_temp - TUNE_PID_DELTA;
        } else if !self.heating && temp <= self.active_target {
            self.heating = true;
            self.check_peaks();
            self.active_target = self.calibrate_temp;
        }

        let pwm = if self.heating {
            if temp < self.peak {
                self.peak = temp;
                self.peak_time = read_time;
            }
            self.heater_max_power
        } else {
            if temp > self.peak {
                self.peak = temp;
                self.peak_time = read_time;
            }
            0.0
        };
        if (pwm - self.last_pwm).abs() > 1.0e-12 {
            self.pwm_samples.push((read_time + pwm_delay, pwm));
            self.last_pwm = pwm;
        }
        (pwm, self.active_target)
    }

    fn check_peaks(&mut self) {
        self.peaks.push((self.peak, self.peak_time));
        if self.heating {
            self.peak = 9_999_999.0;
        } else {
            self.peak = -9_999_999.0;
        }
    }

    pub fn is_busy(&self) -> bool {
        self.heating || self.peaks.len() < 12
    }

    pub fn calc_pid_at(&self, pos: usize) -> Option<(f64, f64, f64)> {
        if pos < 2 || pos >= self.peaks.len() {
            return None;
        }
        let temp_diff = self.peaks[pos].0 - self.peaks[pos - 1].0;
        let time_diff = self.peaks[pos].1 - self.peaks[pos - 2].1;
        if temp_diff.abs() <= 1.0e-9 || time_diff <= 1.0e-9 {
            return None;
        }
        let amplitude = 0.5 * temp_diff.abs();
        let ku = 4.0 * self.heater_max_power / (std::f64::consts::PI * amplitude);
        let tu = time_diff;
        let ti = 0.5 * tu;
        let td = 0.125 * tu;
        let kp = 0.6 * ku * PID_PARAM_BASE;
        let ki = kp / ti;
        let kd = kp * td;
        Some((kp, ki, kd))
    }

    pub fn calc_final_pid(&self) -> Result<(f64, f64, f64), McuError> {
        if self.peaks.len() <= 4 {
            return Err(McuError::ConfigError("pid_calibrate interrupted".into()));
        }
        let mut cycle_times: Vec<(f64, usize)> = (4..self.peaks.len())
            .map(|pos| (self.peaks[pos].1 - self.peaks[pos - 2].1, pos))
            .collect();
        cycle_times.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        let midpoint_pos = cycle_times[cycle_times.len() / 2].1;
        self.calc_pid_at(midpoint_pos)
            .ok_or_else(|| McuError::ConfigError("pid_calibrate invalid peaks".into()))
    }

    /// Determine whether `PID_CALIBRATE` result saves into `pid_*_high_temp` or standard `pid_*`
    /// (`0004-heaters-high-temp-pid.patch:61-66`).
    pub fn should_save_as_high_temp(
        heater_name: &str,
        target: f64,
        high_temp_value: Option<f64>,
        high_configured: bool,
    ) -> bool {
        if let Some(thresh) = high_temp_value {
            target > thresh && (high_configured || heater_name == "extruder")
        } else {
            false
        }
    }
}

#[derive(Debug, Clone)]
pub enum HeaterControl {
    Pid(ControlPid),
    Watermark(ControlBangBang),
    AutoTune(ControlAutoTune),
}

/// Thermal-runaway watchdog (`klippy/extras/verify_heater.py`) plus thermistor
/// step-discontinuity guard against intermittent wiring / connector series-resistance faults.
#[derive(Debug, Clone)]
pub struct VerifyHeater {
    pub heater_name: String,
    pub max_error: f64,
    pub check_gain_time: f64,
    pub hysteresis: f64,
    pub heating_gain: f64,
    approaching_target: bool,
    starting_approach: bool,
    last_target: f64,
    goal_temp: f64,
    goal_systime: f64,
    err: f64,
    last_check_time: Option<f64>,
    /// Rolling short-window `(read_time, raw_temp_c, active_pwm)` history (`<= 1.25 s`) for
    /// detecting physically impossible thermistor step discontinuities.
    recent_samples: Vec<(f64, f64, f64)>,
    /// Latched fault reason from `check_sample_jump` so periodic `check_event` ticks also
    /// surface the exact shutdown message to `GCodeHost`.
    latched_fault: Option<String>,
}

impl VerifyHeater {
    /// Maximum rolling window (seconds) evaluated for thermistor step discontinuities.
    const JUMP_WINDOW_S: f64 = 1.25;
    /// Minimum sample delta-t (seconds) to avoid dividing by zero on duplicate timestamps.
    const JUMP_MIN_DT_S: f64 = 0.05;
    /// Minimum temperature (C) at which an idle (`target == 0`) heater still checks for jumps.
    const JUMP_HOT_IDLE_MIN_C: f64 = 80.0;
    /// Sudden drop thresholds (real hotend max cooling with 100% fans is ~ -2.5 C/s).
    const JUMP_DROP_MIN_DELTA_C: f64 = -12.0;
    const JUMP_DROP_MAX_RATE_C_S: f64 = -15.0;
    /// Unpowered spike thresholds (heater off cannot physically heat rapidly).
    const JUMP_UNPOWERED_MAX_PWM: f64 = 0.01;
    const JUMP_UNPOWERED_MIN_DELTA_C: f64 = 12.0;
    const JUMP_UNPOWERED_MIN_RATE_C_S: f64 = 15.0;
    /// Powered spike thresholds (100 W K2 hotend cold-start peak is ~ +8.5 C/s).
    const JUMP_POWERED_MIN_DELTA_C: f64 = 18.0;
    const JUMP_POWERED_MIN_RATE_C_S: f64 = 25.0;

    pub fn new(
        heater_name: &str,
        max_error: f64,
        check_gain_time: f64,
        hysteresis: f64,
        heating_gain: f64,
    ) -> Self {
        Self {
            heater_name: heater_name.to_string(),
            max_error,
            check_gain_time,
            hysteresis,
            heating_gain,
            approaching_target: false,
            starting_approach: false,
            last_target: 0.0,
            goal_temp: 0.0,
            goal_systime: f64::INFINITY,
            err: 0.0,
            last_check_time: None,
            recent_samples: Vec::with_capacity(8),
            latched_fault: None,
        }
    }

    pub fn for_extruder_default(name: &str) -> Self {
        Self::new(name, 120.0, 20.0, 5.0, 2.0)
    }

    pub fn for_bed_default() -> Self {
        Self::new("heater_bed", 120.0, 60.0, 5.0, 2.0)
    }

    /// Inspect each raw ADC temperature sample for physically impossible step discontinuities
    /// (e.g. an intermittent nozzle thermistor connector adding/removing hundreds of ohms of
    /// series resistance, causing sudden `-15 C` drops or `+30..100 C` unpowered spikes).
    ///
    /// `active_pwm` is the heater duty cycle (`[0.0, 1.0]`) that was active during the interval
    /// leading up to `read_time`.
    pub fn check_sample_jump(
        &mut self,
        read_time: f64,
        temp: f64,
        target: f64,
        active_pwm: f64,
    ) -> Result<(), McuError> {
        if let Some(ref reason) = self.latched_fault {
            return Err(McuError::ThermalFault {
                heater: self.heater_name.clone(),
                reason: reason.clone(),
            });
        }
        if !read_time.is_finite() || !temp.is_finite() {
            return Ok(());
        }
        let pwm = if active_pwm.is_finite() {
            active_pwm.clamp(0.0, 1.0)
        } else {
            0.0
        };

        // Prune stale samples (or reset if clock stepped backwards).
        if self
            .recent_samples
            .last()
            .is_some_and(|(last_t, _, _)| read_time < *last_t)
        {
            self.recent_samples.clear();
        } else {
            self.recent_samples
                .retain(|(prev_t, _, _)| (read_time - *prev_t) <= Self::JUMP_WINDOW_S);
        }

        for (idx, &(prev_t, prev_temp, _)) in self.recent_samples.iter().enumerate() {
            if target <= 0.0 && temp.max(prev_temp) < Self::JUMP_HOT_IDLE_MIN_C {
                continue;
            }
            let dt = read_time - prev_t;
            if !(Self::JUMP_MIN_DT_S..=Self::JUMP_WINDOW_S).contains(&dt) {
                continue;
            }
            let delta = temp - prev_temp;
            let rate = delta / dt;
            // Maximum PWM applied over the sub-window `(prev_t, read_time]`.
            let max_pwm = self.recent_samples[idx + 1..]
                .iter()
                .map(|(_, _, p)| *p)
                .fold(pwm, f64::max);

            let fault_kind = if delta <= Self::JUMP_DROP_MIN_DELTA_C
                && rate <= Self::JUMP_DROP_MAX_RATE_C_S
            {
                Some("sudden temperature drop")
            } else if max_pwm <= Self::JUMP_UNPOWERED_MAX_PWM
                && delta >= Self::JUMP_UNPOWERED_MIN_DELTA_C
                && rate >= Self::JUMP_UNPOWERED_MIN_RATE_C_S
            {
                Some("unpowered temperature spike")
            } else if delta >= Self::JUMP_POWERED_MIN_DELTA_C
                && rate >= Self::JUMP_POWERED_MIN_RATE_C_S
            {
                Some("physically impossible heating spike")
            } else {
                None
            };

            if let Some(kind) = fault_kind {
                let reason = format!(
                    "Thermistor discontinuity on heater '{}' ({kind}: {prev_temp:.1}C -> {temp:.1}C, delta={delta:+.1}C in {dt:.2}s = {rate:+.1}C/s, max_pwm={max_pwm:.2}) — inspect thermistor wiring/connector",
                    self.heater_name
                );
                self.latched_fault = Some(reason.clone());
                return Err(McuError::ThermalFault {
                    heater: self.heater_name.clone(),
                    reason,
                });
            }
        }

        if self.recent_samples.len() >= 16 {
            self.recent_samples.remove(0);
        }
        self.recent_samples.push((read_time, temp, pwm));
        Ok(())
    }

    /// Run periodic 1-second thermal check (`verify_heater.py:check_event`).
    /// Rate-gated to `>= 0.95s` intervals (unless `target` changed) so `max_error` stays in true
    /// `°C · seconds` even when polled from `0.3s` ADC callbacks and `0.1s` supervisor ticks.
    pub fn check_event(
        &mut self,
        eventtime: f64,
        temp: f64,
        target: f64,
    ) -> Result<(), McuError> {
        if let Some(ref reason) = self.latched_fault {
            return Err(McuError::ThermalFault {
                heater: self.heater_name.clone(),
                reason: reason.clone(),
            });
        }
        let target_changed = (target - self.last_target).abs() > 1.0e-9;
        if !target_changed {
            if let Some(prev_t) = self.last_check_time {
                if eventtime >= prev_t && (eventtime - prev_t) < 0.95 {
                    return Ok(());
                }
            }
        }
        self.last_check_time = Some(eventtime);
        if temp >= target - self.hysteresis || target <= 0.0 {
            self.approaching_target = false;
            self.starting_approach = false;
            if target <= 0.0 {
                self.err = 0.0;
            } else if temp >= target - self.hysteresis {
                self.err = (self.err - 1.0).max(0.0);
            }
            self.last_target = target;
            return Ok(());
        }

        self.err += (target - self.hysteresis) - temp;
        if !self.approaching_target {
            if (target - self.last_target).abs() > 1.0e-9 {
                self.approaching_target = true;
                self.starting_approach = true;
                self.goal_temp = temp + self.heating_gain;
                self.goal_systime = eventtime + self.check_gain_time;
            } else if self.err >= self.max_error {
                return Err(self.thermal_fault());
            }
        } else if temp >= self.goal_temp {
            self.starting_approach = false;
            self.err = 0.0;
            self.goal_temp = temp + self.heating_gain;
            self.goal_systime = eventtime + self.check_gain_time;
        } else if eventtime >= self.goal_systime {
            self.approaching_target = false;
            return Err(self.thermal_fault());
        } else if self.starting_approach {
            self.goal_temp = self.goal_temp.min(temp + self.heating_gain);
        }
        self.last_target = target;
        Ok(())
    }

    fn thermal_fault(&self) -> McuError {
        McuError::ThermalFault {
            heater: self.heater_name.clone(),
            reason: format!(
                "Heater {} not heating at expected rate (verify_heater)",
                self.heater_name
            ),
        }
    }
}

/// Predictive volumetric-flow + part-fan convective thermal feedforward configuration for hotend heaters (`[extruder]`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeaterFlowFeedforwardConfig {
    /// PWM duty fraction added per `1.0 mm^3/s` of scheduled volumetric flow at `ref_delta_temp_c`
    /// (`195 K` = `220 C - 25 C`). For a ~65 W ceramic hotend melting polymer (`~0.0022 J/(mm^3*K)`),
    /// `0.0065` supplies `~10.6 W` (`16.25%` PWM) immediately ahead of a `25 mm^3/s` burst.
    /// `0.0` disables flow feedforward.
    pub gain_pwm_per_mm3_s: f64,
    /// PWM duty fraction added at `100%` part-cooling fan (`s_fan = 1.0`) at `ref_delta_temp_c`
    /// (`195 K` = `220 C - 25 C`). Compensates convective heat loss (`~2.9 W` = `0.045` PWM) across
    /// the nozzle tip and silicone sock when `M106` ramps up.
    pub fan_gain_pwm: f64,
    /// Lookahead prediction horizon ahead of `estimated_print_time` (seconds, default `1.2`).
    pub lead_time_s: f64,
    /// Integration window width around `t + lead_time_s` (seconds, default `0.8`).
    pub window_s: f64,
    /// Maximum PWM fraction added by feedforward alone (default `0.35`).
    pub max_pwm_boost: f64,
    /// Online adaptation of `(gain_pwm_per_mm3_s, fan_gain_pwm)` within `[0.5x .. 1.8x]` base bounds.
    pub adaptive: bool,
}

impl Default for HeaterFlowFeedforwardConfig {
    fn default() -> Self {
        Self {
            gain_pwm_per_mm3_s: 0.0,
            fan_gain_pwm: 0.0,
            lead_time_s: 1.2,
            window_s: 0.8,
            max_pwm_boost: 0.35,
            adaptive: false,
        }
    }
}

impl HeaterFlowFeedforwardConfig {
    pub fn for_k2_extruder_default() -> Self {
        Self {
            gain_pwm_per_mm3_s: 0.0065,
            fan_gain_pwm: 0.045,
            lead_time_s: 1.2,
            window_s: 0.8,
            max_pwm_boost: 0.35,
            adaptive: true,
        }
    }

    /// Compute temperature-scaled & overshoot-tapered flow-only feedforward PWM boost in `[0, max_power]`.
    pub fn compute_pwm_boost(
        &self,
        predicted_flow_mm3_s: f64,
        current_temp: f64,
        target_temp: f64,
        max_power: f64,
    ) -> f64 {
        self.compute_pwm_boost_with_fan(
            predicted_flow_mm3_s,
            0.0,
            current_temp,
            target_temp,
            max_power,
        )
    }

    /// Compute temperature-scaled & overshoot-tapered combined volumetric-flow + part-fan
    /// convective feedforward PWM boost in `[0, max_power]`.
    pub fn compute_pwm_boost_with_fan(
        &self,
        predicted_flow_mm3_s: f64,
        part_fan_speed: f64,
        current_temp: f64,
        target_temp: f64,
        max_power: f64,
    ) -> f64 {
        if target_temp <= AMBIENT_TEMP + 10.0 {
            return 0.0;
        }
        let q = if self.gain_pwm_per_mm3_s > 0.0
            && predicted_flow_mm3_s.is_finite()
            && predicted_flow_mm3_s > 0.05
        {
            predicted_flow_mm3_s
        } else {
            0.0
        };
        let fan = if self.fan_gain_pwm > 0.0 && part_fan_speed.is_finite() && part_fan_speed > 0.02
        {
            part_fan_speed.clamp(0.0, 1.0)
        } else {
            0.0
        };
        if q <= 0.0 && fan <= 0.0 {
            return 0.0;
        }
        // Separate flow-burst taper from steady-state part-fan convective feedforward so
        // `d(ff_fan)/dT == 0` throughout the operating band (`target +- 3.5 C`), preventing
        // a steep negative gain cliff right above setpoint from driving a limit cycle.
        let overshoot_c = current_temp - target_temp;
        let flow_taper = if overshoot_c <= 1.0 {
            1.0
        } else if overshoot_c >= 4.0 {
            0.0
        } else {
            ((4.0 - overshoot_c) / 3.0).clamp(0.0, 1.0)
        };
        let fan_taper = if overshoot_c <= 3.5 {
            1.0
        } else if overshoot_c >= 6.5 {
            0.0
        } else {
            ((6.5 - overshoot_c) / 3.0).clamp(0.0, 1.0)
        };
        let dt_scale = ((target_temp - AMBIENT_TEMP) / 195.0).clamp(0.35, 1.85);
        let raw =
            (self.gain_pwm_per_mm3_s * q * flow_taper + self.fan_gain_pwm * fan * fan_taper)
                * dt_scale;
        raw.clamp(0.0, self.max_pwm_boost.min(max_power).max(0.0))
    }
}

/// Read-only snapshot of `10 Hz` in-print hotend energy-balance & feedforward performance.
#[derive(Debug, Clone, Copy, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct HeaterThermalModelSnapshot {
    pub sample_count: u64,
    pub base_flow_gain: f64,
    pub active_flow_gain: f64,
    pub base_fan_gain: f64,
    pub active_fan_gain: f64,
    pub adaptive: bool,
    pub mean_err_c: f64,
    pub rms_err_c: f64,
    pub max_droop_c: f64,
    pub max_overshoot_c: f64,
    pub low_fan_mean_err_c: Option<f64>,
    pub high_fan_mean_err_c: Option<f64>,
    pub high_flow_mean_err_c: Option<f64>,
}

#[derive(Debug, Clone, Default)]
struct HeaterThermalModelTracker {
    base_flow_gain: f64,
    base_fan_gain: f64,
    tracked_target_c: f64,
    settled_at_target: bool,
    sample_count: u64,
    sum_err_c: f64,
    sum_sq_err_c2: f64,
    max_droop_c: f64,
    max_overshoot_c: f64,
    low_fan_err_sum: f64,
    low_fan_count: u64,
    high_fan_err_sum: f64,
    high_fan_count: u64,
    high_flow_err_sum: f64,
    high_flow_count: u64,
}

impl HeaterThermalModelTracker {
    fn reset_counters(&mut self) {
        self.settled_at_target = false;
        self.sample_count = 0;
        self.sum_err_c = 0.0;
        self.sum_sq_err_c2 = 0.0;
        self.max_droop_c = 0.0;
        self.max_overshoot_c = 0.0;
        self.low_fan_err_sum = 0.0;
        self.low_fan_count = 0;
        self.high_fan_err_sum = 0.0;
        self.high_fan_count = 0;
        self.high_flow_err_sum = 0.0;
        self.high_flow_count = 0;
    }

    fn snapshot(&self, ff: &HeaterFlowFeedforwardConfig) -> HeaterThermalModelSnapshot {
        let n = self.sample_count;
        let (mean_err, rms_err) = if n > 0 {
            let nf = n as f64;
            (self.sum_err_c / nf, (self.sum_sq_err_c2 / nf).sqrt())
        } else {
            (0.0, 0.0)
        };
        HeaterThermalModelSnapshot {
            sample_count: n,
            base_flow_gain: self.base_flow_gain,
            active_flow_gain: ff.gain_pwm_per_mm3_s,
            base_fan_gain: self.base_fan_gain,
            active_fan_gain: ff.fan_gain_pwm,
            adaptive: ff.adaptive,
            mean_err_c: (mean_err * 1000.0).round() / 1000.0,
            rms_err_c: (rms_err * 1000.0).round() / 1000.0,
            max_droop_c: (self.max_droop_c * 1000.0).round() / 1000.0,
            max_overshoot_c: (self.max_overshoot_c * 1000.0).round() / 1000.0,
            low_fan_mean_err_c: (self.low_fan_count >= 5).then(|| {
                ((self.low_fan_err_sum / (self.low_fan_count as f64)) * 1000.0).round() / 1000.0
            }),
            high_fan_mean_err_c: (self.high_fan_count >= 5).then(|| {
                ((self.high_fan_err_sum / (self.high_fan_count as f64)) * 1000.0).round() / 1000.0
            }),
            high_flow_mean_err_c: (self.high_flow_count >= 5).then(|| {
                ((self.high_flow_err_sum / (self.high_flow_count as f64)) * 1000.0).round() / 1000.0
            }),
        }
    }
}

struct HeaterState {
    last_temp: f64,
    smoothed_temp: f64,
    target_temp: f64,
    last_temp_time: f64,
    next_pwm_time: f64,
    last_pwm_value: f64,
    can_extrude: bool,
    control: HeaterControl,
    verify: Option<VerifyHeater>,
    flow_ff: HeaterFlowFeedforwardConfig,
    thermal_tracker: HeaterThermalModelTracker,
}

/// Complete closed-loop heater (`extruder`, `heater_bed`, `heater_generic` chamber PTC).
pub struct Heater {
    pub name: String,
    pub gcode_id: String,
    pub min_temp: f64,
    pub max_temp: f64,
    pub min_extrude_temp: f64,
    pub max_power: f64,
    pub smooth_time: f64,
    pub inv_smooth_time: f64,
    pub pwm_delay: f64,
    pub pwm: Option<Arc<McuPwm>>,
    converter: Box<dyn TemperatureConverter>,
    state: Mutex<HeaterState>,
    fan_listeners: Mutex<Vec<Arc<dyn Fn() + Send + Sync>>>,
    predicted_flow_bits: AtomicU64,
    current_flow_bits: AtomicU64,
    part_fan_speed_bits: AtomicU64,
    last_telemetry_mono_bits: AtomicU64,
    last_ff_pwm_bits: AtomicU64,
}

impl Heater {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        name: &str,
        gcode_id: &str,
        min_temp: f64,
        max_temp: f64,
        min_extrude_temp: f64,
        max_power: f64,
        smooth_time: f64,
        pwm_cycle_time: f64,
        pwm: Option<Arc<McuPwm>>,
        converter: Box<dyn TemperatureConverter>,
        control: HeaterControl,
        verify: Option<VerifyHeater>,
    ) -> Arc<Self> {
        let smooth = smooth_time.max(0.001);
        Arc::new(Self {
            name: name.to_string(),
            gcode_id: gcode_id.to_string(),
            min_temp,
            max_temp,
            min_extrude_temp,
            max_power: max_power.clamp(0.0, 1.0),
            smooth_time: smooth,
            inv_smooth_time: 1.0 / smooth,
            pwm_delay: pwm_cycle_time.max(ADC_REPORT_TIME),
            pwm,
            converter,
            state: Mutex::new(HeaterState {
                last_temp: AMBIENT_TEMP,
                smoothed_temp: AMBIENT_TEMP,
                target_temp: 0.0,
                last_temp_time: 0.0,
                next_pwm_time: 0.0,
                last_pwm_value: 0.0,
                can_extrude: min_extrude_temp <= AMBIENT_TEMP,
                control,
                verify,
                flow_ff: HeaterFlowFeedforwardConfig::default(),
                thermal_tracker: HeaterThermalModelTracker::default(),
            }),
            fan_listeners: Mutex::new(Vec::new()),
            predicted_flow_bits: AtomicU64::new(0.0_f64.to_bits()),
            current_flow_bits: AtomicU64::new(0.0_f64.to_bits()),
            part_fan_speed_bits: AtomicU64::new(0.0_f64.to_bits()),
            last_telemetry_mono_bits: AtomicU64::new(0.0_f64.to_bits()),
            last_ff_pwm_bits: AtomicU64::new(0.0_f64.to_bits()),
        })
    }

    pub fn set_flow_feedforward_config(&self, cfg: HeaterFlowFeedforwardConfig) {
        let mut st = self.state.lock().unwrap();
        let flow_g = if cfg.gain_pwm_per_mm3_s.is_finite() {
            cfg.gain_pwm_per_mm3_s.clamp(0.0, 0.10)
        } else {
            0.0
        };
        let fan_g = if cfg.fan_gain_pwm.is_finite() {
            cfg.fan_gain_pwm.clamp(0.0, 0.25)
        } else {
            0.0
        };
        st.flow_ff = HeaterFlowFeedforwardConfig {
            gain_pwm_per_mm3_s: flow_g,
            fan_gain_pwm: fan_g,
            lead_time_s: if cfg.lead_time_s.is_finite() {
                cfg.lead_time_s.clamp(0.0, 5.0)
            } else {
                1.2
            },
            window_s: if cfg.window_s.is_finite() {
                cfg.window_s.clamp(0.10, 3.0)
            } else {
                0.8
            },
            max_pwm_boost: if cfg.max_pwm_boost.is_finite() {
                cfg.max_pwm_boost.clamp(0.0, self.max_power)
            } else {
                0.35
            },
            adaptive: cfg.adaptive,
        };
        st.thermal_tracker.base_flow_gain = flow_g;
        st.thermal_tracker.base_fan_gain = fan_g;
        if st.flow_ff.gain_pwm_per_mm3_s <= 0.0 && st.flow_ff.fan_gain_pwm <= 0.0 {
            self.last_ff_pwm_bits.store(0.0_f64.to_bits(), Ordering::Relaxed);
        }
    }

    pub fn flow_feedforward_config(&self) -> HeaterFlowFeedforwardConfig {
        self.state.lock().unwrap().flow_ff
    }

    pub fn reset_thermal_model_stats(&self) {
        let mut st = self.state.lock().unwrap();
        st.thermal_tracker.reset_counters();
    }

    pub fn thermal_model_snapshot(&self) -> HeaterThermalModelSnapshot {
        let st = self.state.lock().unwrap();
        st.thermal_tracker.snapshot(&st.flow_ff)
    }

    /// Lock-free update of lookahead-predicted and instantaneous volumetric flow (`mm^3/s`)
    /// from the main motion thread (`CPU1`).
    #[inline]
    pub fn set_volumetric_flow_telemetry(&self, current_q_mm3_s: f64, predicted_q_mm3_s: f64) {
        let cq = if current_q_mm3_s.is_finite() {
            current_q_mm3_s.max(0.0)
        } else {
            0.0
        };
        let pq = if predicted_q_mm3_s.is_finite() {
            predicted_q_mm3_s.max(0.0)
        } else {
            0.0
        };
        self.current_flow_bits.store(cq.to_bits(), Ordering::Relaxed);
        self.predicted_flow_bits.store(pq.to_bits(), Ordering::Relaxed);
        self.last_telemetry_mono_bits
            .store(crate::reactor::monotonic_sec().to_bits(), Ordering::Relaxed);
    }

    /// Lock-free update of instantaneous/predicted volumetric flow (`mm^3/s`) AND active
    /// part-cooling fan duty (`[0.0, 1.0]`) from the main motion thread (`CPU1`).
    #[inline]
    pub fn set_thermal_load_telemetry(
        &self,
        current_q_mm3_s: f64,
        predicted_q_mm3_s: f64,
        part_fan_speed: f64,
    ) {
        self.set_volumetric_flow_telemetry(current_q_mm3_s, predicted_q_mm3_s);
        let fs = if part_fan_speed.is_finite() {
            part_fan_speed.clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.part_fan_speed_bits.store(fs.to_bits(), Ordering::Relaxed);
    }

    /// Return `(current_flow_mm3_s, predicted_flow_mm3_s, last_feedforward_pwm)`.
    #[inline]
    pub fn volumetric_flow_telemetry(&self) -> (f64, f64, f64) {
        (
            f64::from_bits(self.current_flow_bits.load(Ordering::Relaxed)),
            f64::from_bits(self.predicted_flow_bits.load(Ordering::Relaxed)),
            f64::from_bits(self.last_ff_pwm_bits.load(Ordering::Relaxed)),
        )
    }

    #[inline]
    pub fn part_fan_speed_telemetry(&self) -> f64 {
        f64::from_bits(self.part_fan_speed_bits.load(Ordering::Relaxed))
    }

    pub fn add_fan_listener(&self, cb: Arc<dyn Fn() + Send + Sync>) {
        self.fan_listeners.lock().unwrap().push(cb);
    }

    fn notify_fan_listeners(&self) {
        let listeners = self.fan_listeners.lock().unwrap().clone();
        for cb in &listeners {
            cb();
        }
    }

    pub fn attach_adc(self: &Arc<Self>, adc: &Arc<McuAdc>) {
        let weak_self = Arc::downgrade(self);
        let adc_mcu = Arc::clone(&adc.mcu);
        adc.add_callback(move |read_time, adc_val| {
            let Some(h) = weak_self.upgrade() else {
                return;
            };
            let prev_pwm = h.last_pwm();
            let res = h.handle_adc_sample(read_time, adc_val).and_then(|raw_temp| {
                if !adc_mcu.is_fileoutput() {
                    h.check_verify_heater_sample(
                        read_time,
                        raw_temp,
                        prev_pwm,
                        crate::reactor::monotonic_sec(),
                    )
                } else {
                    Ok(())
                }
            });
            if let Err(err) = res {
                let reason = err.to_string();
                let _ = h.set_temp(0.0);
                if let Some(ref p) = h.pwm {
                    let _ = p.set_pwm(read_time + h.pwm_delay, 0.0);
                    if !p.mcu.is_fileoutput() {
                        p.mcu.serial.note_firmware_shutdown(reason.clone());
                        p.mcu.send_emergency_stop();
                    }
                }
                if !adc_mcu.is_fileoutput() {
                    adc_mcu.serial.note_firmware_shutdown(reason);
                    adc_mcu.send_emergency_stop();
                }
            }
        });
    }

    pub fn adc_range(&self) -> (f64, f64) {
        let a1 = self.converter.calc_adc(self.min_temp);
        let a2 = self.converter.calc_adc(self.max_temp);
        (a1.min(a2), a1.max(a2))
    }

    pub fn set_temp(&self, degrees: f64) -> Result<(), McuError> {
        if degrees != 0.0 && (degrees < self.min_temp || degrees > self.max_temp) {
            return Err(McuError::ConfigError(format!(
                "Requested temperature ({degrees:.1}) out of range ({:.1}:{:.1})",
                self.min_temp, self.max_temp
            )));
        }
        self.state.lock().unwrap().target_temp = degrees;
        self.notify_fan_listeners();
        Ok(())
    }

    pub fn set_control(&self, new_control: HeaterControl) -> HeaterControl {
        let mut st = self.state.lock().unwrap();
        std::mem::replace(&mut st.control, new_control)
    }

    /// Replace active controller with `new_pid`, transferring PID integral state
    /// bumplessly (`old_ki * old_integ / new_ki`) when replacing another PID controller.
    pub fn set_control_bumpless_pid(&self, mut new_pid: ControlPid) -> HeaterControl {
        let mut st = self.state.lock().unwrap();
        if let HeaterControl::Pid(ref old) = st.control {
            if new_pid.ki > 0.0 && old.ki > 0.0 {
                new_pid.prev_temp_integ =
                    ((old.prev_temp_integ * old.ki) / new_pid.ki).clamp(0.0, new_pid.temp_integ_max);
            }
            new_pid.prev_temp = old.prev_temp;
            new_pid.prev_temp_time = old.prev_temp_time;
            new_pid.prev_temp_deriv = old.prev_temp_deriv;
        }
        std::mem::replace(&mut st.control, HeaterControl::Pid(new_pid))
    }

    /// Update the active controller's `max_power` clamp in place without resetting
    /// watermark hysteresis or PID integral state.
    pub fn set_max_power_override(&self, max_power: f64) {
        let clamped = max_power.clamp(0.0, 1.0);
        let mut st = self.state.lock().unwrap();
        match &mut st.control {
            HeaterControl::Pid(pid) => {
                pid.max_power = clamped;
                pid.temp_integ_max = if pid.ki > 0.0 { clamped / pid.ki } else { 0.0 };
                if let Some((_, hki, _)) = pid.high_gains {
                    pid.temp_integ_max_high = if hki > 0.0 { clamped / hki } else { 0.0 };
                }
                pid.prev_temp_integ = pid.prev_temp_integ.clamp(0.0, pid.temp_integ_max);
            }
            HeaterControl::Watermark(bb) => {
                bb.max_power = clamped;
            }
            HeaterControl::AutoTune(at) => {
                at.heater_max_power = clamped;
            }
        }
    }

    pub fn handle_adc_sample(&self, read_time: f64, adc_val: f64) -> Result<f64, McuError> {
        let temp = self.converter.calc_temp(adc_val);
        self.handle_temperature_sample(read_time, temp)
    }

    pub fn handle_temperature_sample(&self, read_time: f64, temp: f64) -> Result<f64, McuError> {
        if temp < self.min_temp || temp > self.max_temp {
            return Err(McuError::ThermalFault {
                heater: self.name.clone(),
                reason: format!(
                    "ADC temperature {temp:.1}C out of range [{:.1}, {:.1}]",
                    self.min_temp, self.max_temp
                ),
            });
        }

        let pwm_to_apply = {
            let mut st = self.state.lock().unwrap();
            let time_diff = (read_time - st.last_temp_time).clamp(0.0, self.smooth_time);
            st.last_temp = temp;
            st.last_temp_time = read_time;
            let smooth_diff = time_diff * (temp - st.smoothed_temp) * self.inv_smooth_time;
            st.smoothed_temp += smooth_diff;
            st.can_extrude = st.smoothed_temp >= self.min_extrude_temp;

            let target = st.target_temp;
            let cur_q = f64::from_bits(self.current_flow_bits.load(Ordering::Relaxed));
            let last_telem_mono =
                f64::from_bits(self.last_telemetry_mono_bits.load(Ordering::Relaxed));
            let flow_stale = last_telem_mono > 0.0
                && (crate::reactor::monotonic_sec() - last_telem_mono) > 0.6;
            let pred_q = if flow_stale {
                0.0
            } else {
                f64::from_bits(self.predicted_flow_bits.load(Ordering::Relaxed))
            };
            let fan_spd = f64::from_bits(self.part_fan_speed_bits.load(Ordering::Relaxed));
            let ff_pwm = if target > 0.0 && matches!(st.control, HeaterControl::Pid(_)) {
                st.flow_ff.compute_pwm_boost_with_fan(
                    pred_q,
                    fan_spd,
                    temp,
                    target,
                    self.max_power,
                )
            } else {
                0.0
            };
            self.last_ff_pwm_bits
                .store(ff_pwm.to_bits(), Ordering::Relaxed);
            let desired_pwm = match &mut st.control {
                HeaterControl::Pid(pid) => {
                    if target <= 0.0 {
                        pid.prev_temp = temp;
                        pid.prev_temp_time = read_time;
                        pid.prev_temp_deriv = 0.0;
                        pid.prev_temp_integ = 0.0;
                        0.0
                    } else {
                        pid.temperature_update_with_feedforward(read_time, temp, target, ff_pwm)
                    }
                }
                HeaterControl::Watermark(bb) => {
                    if target <= 0.0 {
                        bb.heating = false;
                        0.0
                    } else {
                        bb.temperature_update(temp, target)
                    }
                }
                HeaterControl::AutoTune(at) => {
                    let (p, eff_tgt) = at.temperature_update(read_time, temp, self.pwm_delay);
                    st.target_temp = eff_tgt;
                    p
                }
            };

            // Track `10 Hz` in-print hotend energy-balance accuracy & gently adapt `(K_flow, K_fan)`
            // within `[0.5x .. 1.8x]` configured base bounds once settled at printing temperature.
            if target >= 150.0 && matches!(st.control, HeaterControl::Pid(_)) {
                if (target - st.thermal_tracker.tracked_target_c).abs() > 1.5 {
                    st.thermal_tracker.reset_counters();
                    st.thermal_tracker.tracked_target_c = target;
                }
                let err_c = temp - target;
                if err_c.abs() <= 2.0 {
                    st.thermal_tracker.settled_at_target = true;
                }
                if st.thermal_tracker.settled_at_target && err_c.abs() <= 8.0 {
                    st.thermal_tracker.sample_count += 1;
                    st.thermal_tracker.sum_err_c += err_c;
                    st.thermal_tracker.sum_sq_err_c2 += err_c * err_c;
                    if err_c < 0.0 {
                        st.thermal_tracker.max_droop_c =
                            st.thermal_tracker.max_droop_c.max(-err_c);
                    } else {
                        st.thermal_tracker.max_overshoot_c =
                            st.thermal_tracker.max_overshoot_c.max(err_c);
                    }
                    if fan_spd < 0.20 {
                        st.thermal_tracker.low_fan_err_sum += err_c;
                        st.thermal_tracker.low_fan_count += 1;
                    } else if fan_spd >= 0.70 {
                        st.thermal_tracker.high_fan_err_sum += err_c;
                        st.thermal_tracker.high_fan_count += 1;
                    }
                    if cur_q >= 8.0 {
                        st.thermal_tracker.high_flow_err_sum += err_c;
                        st.thermal_tracker.high_flow_count += 1;
                    }

                    // Direction-aware online gain adaptation:
                    // - Freeze during large transients (`|err_c| > 2.5 C`).
                    // - Only adapt UPWARD when below upper PWM saturation.
                    // - Always allow DOWNWARD adaptation on overshoot (even at `desired_pwm <= 0.02`)
                    //   so overshoot cycles unwind the gains instead of ratcheting upward.
                    let under_temp = -err_c;
                    let can_adapt = if under_temp > 0.0 {
                        desired_pwm < (self.max_power - 0.02).max(0.10)
                    } else {
                        true
                    };
                    if st.flow_ff.adaptive && can_adapt && time_diff > 0.0 && err_c.abs() <= 2.5 {
                        let base_fg = st.thermal_tracker.base_flow_gain;
                        if base_fg > 0.0 && cur_q >= 4.0 {
                            let dq_weight = (cur_q / 25.0).clamp(0.15, 1.0);
                            let next_fg = st.flow_ff.gain_pwm_per_mm3_s
                                + 0.000018 * time_diff * under_temp * dq_weight;
                            st.flow_ff.gain_pwm_per_mm3_s =
                                next_fg.clamp(0.50 * base_fg, 1.80 * base_fg);
                        }
                        let base_fan = st.thermal_tracker.base_fan_gain;
                        if base_fan > 0.0 && fan_spd >= 0.35 {
                            let next_fan = st.flow_ff.fan_gain_pwm
                                + 0.00015 * time_diff * under_temp * fan_spd;
                            st.flow_ff.fan_gain_pwm =
                                next_fan.clamp(0.50 * base_fan, 1.40 * base_fan);
                        }
                    }
                }
            } else {
                st.thermal_tracker.settled_at_target = false;
            }

            // `Heater.set_pwm` (`klippy/extras/heaters.py:72-83`): only suppress an update when it
            // is both "not yet due" (or the heater is already off) AND smaller than
            // `max_power * MIN_PWM_CHANGE_RATIO`, so >=5% PID swings and `M104 S0` /
            // `TURN_OFF_HEATERS` shutoffs apply on the very next ADC report.
            let desired_pwm = if st.target_temp <= 0.0 { 0.0 } else { desired_pwm };
            let min_pwm_change = self.max_power * MIN_PWM_CHANGE_RATIO;
            if (read_time < st.next_pwm_time || st.last_pwm_value == 0.0)
                && (desired_pwm - st.last_pwm_value).abs() < min_pwm_change
            {
                None
            } else {
                let pwm_time = read_time + self.pwm_delay;
                st.next_pwm_time = pwm_time + MAX_HEAT_TIME - (3.0 * self.pwm_delay + 0.001);
                st.last_pwm_value = desired_pwm;
                Some((pwm_time, desired_pwm))
            }
        };

        if let Some((pt, val)) = pwm_to_apply {
            if let Some(ref p) = self.pwm {
                p.set_pwm(pt, val)?;
            }
        }
        self.notify_fan_listeners();
        Ok(temp)
    }

    pub fn check_verify_heater_sample(
        &self,
        read_time: f64,
        raw_temp: f64,
        active_pwm: f64,
        eventtime: f64,
    ) -> Result<(), McuError> {
        let mut st = self.state.lock().unwrap();
        let smoothed_temp = st.smoothed_temp;
        let target = st.target_temp;
        if let Some(ref mut vh) = st.verify {
            vh.check_sample_jump(read_time, raw_temp, target, active_pwm)?;
            vh.check_event(eventtime, smoothed_temp, target)?;
        }
        Ok(())
    }

    pub fn check_verify_heater(&self, eventtime: f64) -> Result<(), McuError> {
        let mut st = self.state.lock().unwrap();
        let temp = st.smoothed_temp;
        let target = st.target_temp;
        if let Some(ref mut vh) = st.verify {
            vh.check_event(eventtime, temp, target)?;
        }
        Ok(())
    }

    pub fn get_temp(&self) -> (f64, f64) {
        let st = self.state.lock().unwrap();
        (st.smoothed_temp, st.target_temp)
    }

    pub fn last_pwm(&self) -> f64 {
        self.state.lock().unwrap().last_pwm_value
    }

    pub fn can_extrude(&self) -> bool {
        self.state.lock().unwrap().can_extrude
    }

    pub fn is_busy(&self) -> bool {
        let st = self.state.lock().unwrap();
        if st.target_temp <= 0.0 && !matches!(st.control, HeaterControl::AutoTune(_)) {
            return false;
        }
        match &st.control {
            HeaterControl::Pid(pid) => pid.check_busy(st.smoothed_temp, st.target_temp),
            HeaterControl::Watermark(bb) => bb.check_busy(st.smoothed_temp, st.target_temp),
            HeaterControl::AutoTune(at) => at.is_busy(),
        }
    }
}

/// Passive ADC temperature sensor (`[temperature_sensor ...]`, e.g. `chamber_temperature`, `mcu_temp`).
pub struct PassiveTempSensor {
    pub name: String,
    pub gcode_id: Option<String>,
    pub min_temp: f64,
    pub max_temp: f64,
    converter: Box<dyn TemperatureConverter>,
    last_temp: Mutex<f64>,
}

impl PassiveTempSensor {
    pub fn new(
        name: &str,
        gcode_id: Option<String>,
        min_temp: f64,
        max_temp: f64,
        converter: Box<dyn TemperatureConverter>,
    ) -> Arc<Self> {
        Arc::new(Self {
            name: name.to_string(),
            gcode_id,
            min_temp,
            max_temp,
            converter,
            last_temp: Mutex::new(AMBIENT_TEMP),
        })
    }

    pub fn attach_adc(self: &Arc<Self>, adc: &Arc<McuAdc>) {
        let weak_self = Arc::downgrade(self);
        let adc_mcu = Arc::clone(&adc.mcu);
        adc.add_callback(move |_rt, val| {
            if let Some(s) = weak_self.upgrade() {
                if let Err(err) = s.update_from_adc(val) {
                    if !adc_mcu.is_fileoutput() {
                        adc_mcu.serial.note_firmware_shutdown(err.to_string());
                        adc_mcu.send_emergency_stop();
                    }
                }
            }
        });
    }

    pub fn update_from_adc(&self, adc_val: f64) -> Result<f64, McuError> {
        let t = self.converter.calc_temp(adc_val);
        *self.last_temp.lock().unwrap() = t;
        if t < self.min_temp || t > self.max_temp {
            return Err(McuError::ThermalFault {
                heater: self.name.clone(),
                reason: format!(
                    "Sensor '{}' temperature {t:.1}C out of [{:.1}, {:.1}]",
                    self.name, self.min_temp, self.max_temp
                ),
            });
        }
        Ok(t)
    }

    pub fn temperature(&self) -> f64 {
        *self.last_temp.lock().unwrap()
    }
}

/// Central heater & temperature manager (`PrinterHeaters`).
#[derive(Default)]
pub struct HeaterManager {
    pub heaters: BTreeMap<String, Arc<Heater>>,
    pub passive_sensors: BTreeMap<String, Arc<PassiveTempSensor>>,
    pub host_sensors: BTreeMap<String, HostThermalSensor>,
    pub custom_thermistors: FxHashMap<String, SteinhartHartThermistor>,
    pub custom_adc_tables: FxHashMap<String, LinearAdcTemperature>,
}

impl HeaterManager {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn register_heater(&mut self, heater: Arc<Heater>) {
        self.heaters.insert(heater.name.clone(), heater);
    }

    pub fn register_passive_sensor(&mut self, sensor: Arc<PassiveTempSensor>) {
        self.passive_sensors.insert(sensor.name.clone(), sensor);
    }

    pub fn turn_off_all_heaters(&self) {
        for h in self.heaters.values() {
            let _ = h.set_temp(0.0);
        }
    }

    pub fn check_all_verify_heaters(&self, eventtime: f64) -> Result<(), McuError> {
        for h in self.heaters.values() {
            h.check_verify_heater(eventtime)?;
        }
        Ok(())
    }

    /// Format `M105` temperature response (`T:25.4 /0.0 B:26.1 /0.0`).
    pub fn format_m105(&self) -> String {
        let mut parts = Vec::new();
        for h in self.heaters.values() {
            if !h.gcode_id.is_empty() {
                let (cur, tgt) = h.get_temp();
                parts.push(format!("{}:{cur:.1} /{tgt:.1}", h.gcode_id));
            }
        }
        parts.sort();
        if parts.is_empty() {
            "T:0".to_string()
        } else {
            parts.join(" ")
        }
    }
}

// ============================================================================
// Fans: `[fan]`, `[heater_fan]`, `[fan_generic]` + Tachometer RPM
// ============================================================================

const FAN_PIN_MIN_TIME: f64 = 0.100;

#[derive(Debug, Clone, Copy)]
pub struct FanRpmControlConfig {
    pub max_rpm: f64,
    pub kp: f64,
    pub ki: f64,
    pub min_duty: f64,
    pub stall_timeout_s: f64,
    /// When `true`, slicer `M106`/`SET_FAN_SPEED` commands map `0.0..=1.0` linearly onto
    /// closed-loop `0..=max_rpm` regulation instead of open-loop duty.
    pub rpm_mode: bool,
}

impl Default for FanRpmControlConfig {
    fn default() -> Self {
        Self {
            // Matched to K2 Plus 4-wire blowers (~12,300 RPM @ 25 kHz, tau ~1.4 s, 1.0 s EXTI tach).
            // Loop gains keep K_p*K ≈ 0.15 and T_i ≈ 1.5 s (pole-zero cancellation -> critically damped).
            max_rpm: 12_500.0,
            kp: 0.000_012,
            ki: 0.000_008,
            min_duty: 0.15,
            stall_timeout_s: 3.5,
            rpm_mode: false,
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct FanRpmControlState {
    rpm_mode: bool,
    max_rpm_override: Option<f64>,
    target_rpm: Option<f64>,
    integral: f64,
    last_step_time: f64,
    settle_remaining_s: f64,
    zero_rpm_since: Option<f64>,
    stalled: bool,
    stall_warned: bool,
}

pub struct CoolingFan {
    pub name: String,
    pub max_power: f64,
    pub kick_start_time: f64,
    pub off_below: f64,
    pub rpm_cfg: FanRpmControlConfig,
    pwms: Vec<Arc<McuPwm>>,
    enable_pins: Vec<Arc<McuDigitalOut>>,
    pub tachometer: Option<Arc<McuPulseCounter>>,
    last_speed: Mutex<f64>,
    last_fan_time: Mutex<f64>,
    rpm_ctl: Mutex<FanRpmControlState>,
}

impl CoolingFan {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        name: &str,
        pwms: Vec<Arc<McuPwm>>,
        enable_pins: Vec<Arc<McuDigitalOut>>,
        tachometer: Option<Arc<McuPulseCounter>>,
        max_power: f64,
        kick_start_time: f64,
        off_below: f64,
    ) -> Arc<Self> {
        Self::new_with_rpm_cfg(
            name,
            pwms,
            enable_pins,
            tachometer,
            max_power,
            kick_start_time,
            off_below,
            FanRpmControlConfig::default(),
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn new_with_rpm_cfg(
        name: &str,
        pwms: Vec<Arc<McuPwm>>,
        enable_pins: Vec<Arc<McuDigitalOut>>,
        tachometer: Option<Arc<McuPulseCounter>>,
        max_power: f64,
        kick_start_time: f64,
        off_below: f64,
        rpm_cfg: FanRpmControlConfig,
    ) -> Arc<Self> {
        let has_tach = tachometer.is_some();
        Arc::new(Self {
            name: name.to_string(),
            max_power: max_power.clamp(0.0, 1.0),
            kick_start_time: kick_start_time.max(0.0),
            off_below: off_below.clamp(0.0, 1.0),
            rpm_cfg,
            pwms,
            enable_pins,
            tachometer,
            last_speed: Mutex::new(0.0),
            last_fan_time: Mutex::new(0.0),
            rpm_ctl: Mutex::new(FanRpmControlState {
                rpm_mode: rpm_cfg.rpm_mode && has_tach,
                ..FanRpmControlState::default()
            }),
        })
    }

    pub fn fan_mcu(&self) -> Option<&Arc<Mcu>> {
        self.pwms
            .first()
            .map(|p| &p.mcu)
            .or_else(|| self.enable_pins.first().map(|d| &d.mcu))
    }

    /// Open-loop duty setter (`0.0..=1.0`): cancels any active closed-loop `target_rpm` so
    /// standard `M106`/`SET_FAN_SPEED` remains 100% deterministic.
    pub fn set_speed(&self, print_time: f64, value: f64) -> Result<(), McuError> {
        {
            let mut ctl = self.rpm_ctl.lock().unwrap();
            ctl.target_rpm = None;
            ctl.integral = 0.0;
            ctl.zero_rpm_since = None;
            ctl.stalled = false;
            ctl.stall_warned = false;
        }
        self.set_speed_raw(print_time, value)
    }

    fn set_speed_raw(&self, mut print_time: f64, value: f64) -> Result<(), McuError> {
        let mut speed = value.clamp(0.0, 1.0) * self.max_power;
        if speed < self.off_below {
            speed = 0.0;
        }
        let mut lft = self.last_fan_time.lock().unwrap();
        let prev = {
            let mut g = self.last_speed.lock().unwrap();
            let old = *g;
            if (speed - old).abs() <= 1.0e-9 {
                return Ok(());
            }
            *g = speed;
            old
        };

        if *lft > 0.0 {
            print_time = print_time.max(*lft + FAN_PIN_MIN_TIME);
        }

        let enable = speed > 0.0;
        if (prev == 0.0) != (speed == 0.0) {
            for en in &self.enable_pins {
                en.set_digital(print_time, enable)?;
            }
        }
        if speed > 0.0
            && (prev == 0.0 || speed - prev > 0.5)
            && self.kick_start_time > 0.0
            && speed < self.max_power
        {
            for p in &self.pwms {
                p.set_pwm(print_time, self.max_power)?;
            }
            print_time += self.kick_start_time;
        }
        for p in &self.pwms {
            p.set_pwm(print_time, speed)?;
        }
        *lft = print_time;
        Ok(())
    }

    /// Engage closed-loop PI target-RPM regulation atop the fan's hardware `EXTI` tachometer.
    /// `target_rpm <= 0.0` exits closed-loop mode and stops the fan.
    pub fn set_target_rpm(&self, print_time: f64, target_rpm: f64) -> Result<Option<f64>, String> {
        if self.tachometer.is_none() {
            return Err(format!(
                "fan '{}' has no tachometer_pin for closed-loop RPM control",
                self.name
            ));
        }
        if !target_rpm.is_finite() || target_rpm < 0.0 {
            return Err(format!("invalid target RPM {target_rpm}"));
        }
        if target_rpm <= 0.0 {
            self.set_speed(print_time, 0.0)
                .map_err(|e| format!("fan '{}' stop failed: {e}", self.name))?;
            return Ok(None);
        }
        let eff_max_rpm = {
            let ctl = self.rpm_ctl.lock().unwrap();
            ctl.max_rpm_override.unwrap_or(self.rpm_cfg.max_rpm).max(1000.0)
        };
        let clamped_rpm = target_rpm.clamp(500.0, eff_max_rpm);
        let ff_duty = (clamped_rpm / eff_max_rpm)
            .clamp(self.rpm_cfg.min_duty, self.max_power.max(self.rpm_cfg.min_duty));
        let seed_duty = {
            let mut ctl = self.rpm_ctl.lock().unwrap();
            let prev_target = ctl.target_rpm;
            let cur_duty = *self.last_speed.lock().unwrap();
            let seed = match prev_target {
                Some(prev) if cur_duty > 0.0 => {
                    let delta = (clamped_rpm - prev) / eff_max_rpm;
                    (cur_duty + delta).clamp(
                        self.rpm_cfg.min_duty,
                        self.max_power.max(self.rpm_cfg.min_duty),
                    )
                }
                _ => ff_duty,
            };
            let large_step = prev_target
                .map(|p| (clamped_rpm - p).abs() >= 1000.0)
                .unwrap_or(true);
            ctl.target_rpm = Some(clamped_rpm);
            ctl.integral = seed;
            ctl.last_step_time = 0.0;
            ctl.settle_remaining_s = if large_step { 1.5 } else { 0.0 };
            ctl.zero_rpm_since = None;
            ctl.stalled = false;
            ctl.stall_warned = false;
            seed
        };
        let norm = if self.max_power > 0.0 {
            (seed_duty / self.max_power).clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.set_speed_raw(print_time, norm)
            .map_err(|e| format!("fan '{}' PWM update failed: {e}", self.name))?;
        Ok(Some(clamped_rpm))
    }

    /// Step the closed-loop PI RPM controller using an explicit measured `actual_rpm`.
    /// Returns an optional stall warning message if the fan reports `0 RPM` past `stall_timeout_s`.
    pub fn step_rpm_control_with_measured(
        &self,
        now: f64,
        print_time: f64,
        actual_rpm: f64,
    ) -> Option<String> {
        let (next_duty, warn_msg) = {
            let mut ctl = self.rpm_ctl.lock().unwrap();
            let Some(target) = ctl.target_rpm else {
                return None;
            };
            // Synchronize to the 1.0 s EXTI tachometer report window so stale RPM readings
            // are never double-integrated.
            if ctl.last_step_time > 0.0 && (now - ctl.last_step_time) < 0.95 {
                return None;
            }
            let dt = if ctl.last_step_time > 0.0 {
                (now - ctl.last_step_time).clamp(0.5, 2.0)
            } else {
                ctl.last_step_time = now;
                if ctl.settle_remaining_s > 0.0 {
                    // Hold initial feedforward seed until the first post-spin-up tach window arrives.
                    return None;
                }
                1.0
            };
            ctl.last_step_time = now;

            let cur_duty = *self.last_speed.lock().unwrap();
            let mut warn_msg = None;
            if actual_rpm <= 1.0 && cur_duty >= 0.35 {
                let since = *ctl.zero_rpm_since.get_or_insert(now);
                if (now - since) >= self.rpm_cfg.stall_timeout_s {
                    ctl.stalled = true;
                    if !ctl.stall_warned {
                        ctl.stall_warned = true;
                        warn_msg = Some(format!(
                            "!! Closed-loop fan '{}' stalled (0 RPM at {:.0}% duty, target {:.0} RPM)",
                            self.name,
                            cur_duty * 100.0,
                            target
                        ));
                    }
                }
            } else if actual_rpm > 1.0 {
                ctl.zero_rpm_since = None;
                ctl.stalled = false;
                ctl.stall_warned = false;
            }

            if ctl.settle_remaining_s > 0.0 {
                ctl.settle_remaining_s = (ctl.settle_remaining_s - dt).max(0.0);
                return warn_msg;
            }

            let err = target - actual_rpm;
            let lo = self.rpm_cfg.min_duty.clamp(0.05, self.max_power.max(0.05));
            let hi = self.max_power.max(lo);
            let p_term = self.rpm_cfg.kp * err;
            // +/-35 RPM deadband prevents tach-pulse quantization limit cycling.
            let next_i = if err.abs() < 35.0 {
                ctl.integral
            } else {
                (ctl.integral + self.rpm_cfg.ki * err * dt).clamp(lo, hi)
            };
            let raw_duty = (p_term + next_i).clamp(lo, hi);
            // Smooth slew limit (<= 6%/s) prevents exciting the blower's ~1.4 s rotor lag.
            let max_step = 0.06 * dt;
            let duty = raw_duty.clamp(
                (cur_duty - max_step).max(lo),
                (cur_duty + max_step).min(hi),
            );
            let slew_clamped = (duty - raw_duty).abs() > 1e-9;
            // Anti-windup: commit integrator only when neither rail- nor slew-saturated.
            if !slew_clamped
                && ((duty > lo && duty < hi)
                    || (duty <= lo && err > 0.0)
                    || (duty >= hi && err < 0.0))
            {
                ctl.integral = next_i;
            }
            (duty, warn_msg)
        };
        let norm = if self.max_power > 0.0 {
            (next_duty / self.max_power).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let _ = self.set_speed_raw(print_time, norm);
        warn_msg
    }

    pub fn step_rpm_control(&self, now: f64, print_time: f64) -> Option<String> {
        let rpm = self.rpm()?;
        self.step_rpm_control_with_measured(now, print_time, rpm)
    }

    pub fn target_rpm(&self) -> Option<f64> {
        self.rpm_ctl.lock().unwrap().target_rpm
    }

    pub fn rpm_stalled(&self) -> bool {
        self.rpm_ctl.lock().unwrap().stalled
    }

    pub fn rpm_mode(&self) -> bool {
        self.rpm_ctl.lock().unwrap().rpm_mode
    }

    pub fn effective_max_rpm(&self) -> f64 {
        self.rpm_ctl
            .lock()
            .unwrap()
            .max_rpm_override
            .unwrap_or(self.rpm_cfg.max_rpm)
            .max(1000.0)
    }

    /// Enable or disable slicer-transparent `M106`/`SET_FAN_SPEED` -> closed-loop RPM mapping.
    pub fn set_rpm_mode(&self, enabled: bool, max_rpm: Option<f64>) -> Result<f64, String> {
        if enabled && self.tachometer.is_none() {
            return Err(format!(
                "fan '{}' has no tachometer_pin for closed-loop RPM mode",
                self.name
            ));
        }
        if let Some(m) = max_rpm {
            if !m.is_finite() || m < 1000.0 {
                return Err(format!("invalid MAX_RPM {m} (expected >= 1000)"));
            }
        }
        let mut ctl = self.rpm_ctl.lock().unwrap();
        ctl.rpm_mode = enabled;
        if let Some(m) = max_rpm {
            ctl.max_rpm_override = Some(m);
        }
        if !enabled {
            ctl.target_rpm = None;
            ctl.integral = 0.0;
            ctl.zero_rpm_since = None;
            ctl.stalled = false;
            ctl.stall_warned = false;
        }
        Ok(ctl.max_rpm_override.unwrap_or(self.rpm_cfg.max_rpm).max(1000.0))
    }

    /// Slicer-transparent setter: uses closed-loop RPM mapping when `rpm_mode` is enabled,
    /// otherwise standard deterministic open-loop duty (`set_speed`).
    pub fn set_speed_or_rpm(&self, print_time: f64, value: f64) -> Result<(), String> {
        let clamped = value.clamp(0.0, 1.0);
        if self.rpm_mode() && self.tachometer.is_some() {
            if clamped <= 0.0 {
                self.set_target_rpm(print_time, 0.0)?;
            } else {
                let target = (clamped * self.effective_max_rpm()).max(500.0);
                self.set_target_rpm(print_time, target)?;
            }
            Ok(())
        } else {
            self.set_speed(print_time, clamped).map_err(|e| e.to_string())
        }
    }

    pub fn speed(&self) -> f64 {
        let s = *self.last_speed.lock().unwrap();
        if self.max_power > 0.0 {
            s / self.max_power
        } else {
            0.0
        }
    }

    pub fn rpm(&self) -> Option<f64> {
        self.tachometer.as_ref().map(|t| t.rpm())
    }
}

/// Temperature-triggered `[heater_fan ...]` (e.g. `hotend_fan` at `heater_temp: 50.0`).
pub struct HeaterFan {
    pub fan: Arc<CoolingFan>,
    pub heaters: Vec<Arc<Heater>>,
    pub heater_temp: f64,
    pub fan_speed: f64,
}

impl HeaterFan {
    pub fn new(
        fan: Arc<CoolingFan>,
        heaters: Vec<Arc<Heater>>,
        heater_temp: f64,
        fan_speed: f64,
    ) -> Self {
        let clamped_spd = fan_speed.clamp(0.0, 1.0);
        // Auto-attach host-lock-independent supervision directly onto watched heaters so
        // `hotend_fan` / `ptc_fan` turn ON immediately on `M104`/`M109` and stay supervised
        // on `sqp_<name>` even while `GCodeHost` mutex is held for multi-minute `START_PRINT`.
        let weak_heaters: Vec<std::sync::Weak<Heater>> =
            heaters.iter().map(Arc::downgrade).collect();
        let fan_for_cb = Arc::clone(&fan);
        let listener: Arc<dyn Fn() + Send + Sync> = Arc::new(move || {
            let should_run = weak_heaters.iter().any(|wh| {
                wh.upgrade().is_some_and(|h| {
                    let (cur, tgt) = h.get_temp();
                    tgt > 0.0 || cur > heater_temp
                })
            });
            let target_spd = if should_run { clamped_spd } else { 0.0 };
            let pt = fan_for_cb
                .fan_mcu()
                .map(|m| m.estimated_print_time(get_monotonic()) + FAN_PIN_MIN_TIME)
                .unwrap_or_else(|| get_monotonic() + FAN_PIN_MIN_TIME);
            let _ = fan_for_cb.set_speed(pt, target_spd);
        });
        for h in &heaters {
            h.add_fan_listener(Arc::clone(&listener));
        }

        Self {
            fan,
            heaters,
            heater_temp,
            fan_speed: clamped_spd,
        }
    }

    pub fn update(&self, print_time: f64) -> Result<f64, McuError> {
        let should_run = self.heaters.iter().any(|h| {
            let (cur, tgt) = h.get_temp();
            tgt > 0.0 || cur > self.heater_temp
        });
        let target_spd = if should_run { self.fan_speed } else { 0.0 };
        self.fan.set_speed(print_time, target_spd)?;
        Ok(target_spd)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_pin_parser_and_multi_pin_expansion() {
        let p1 = PinParams::parse("^!nozzle_mcu:PA11", true, true).unwrap();
        assert_eq!(p1.chip_name, "nozzle_mcu");
        assert_eq!(p1.pin, "PA11");
        assert!(p1.invert);
        assert_eq!(p1.pullup, 1);

        let p2 = PinParams::parse("!PA9", true, false).unwrap();
        assert_eq!(p2.chip_name, "mcu");
        assert_eq!(p2.pin, "PA9");
        assert!(p2.invert);
        assert_eq!(p2.pullup, 0);

        let mut reg = PinRegistry::new();
        reg.register_multi_pin(
            "hotend_fan_pins",
            vec!["nozzle_mcu:PB7".into(), "!PB1".into()],
        )
        .unwrap();
        let expanded = reg
            .expand_pins("!multi_pin:hotend_fan_pins", true, false)
            .unwrap();
        assert_eq!(expanded.len(), 2);
        assert_eq!(expanded[0].chip_name, "nozzle_mcu");
        assert!(expanded[0].invert);
        assert_eq!(expanded[1].chip_name, "mcu");
        assert!(!expanded[1].invert); // double invert cancels!
    }

    #[test]
    fn test_thermistors_gd32f303_high_temp_pid_and_verify_heater() {
        // 1. K2 nozzle thermistor (25C=260k, 220C=738, 350C=98)
        let k2_noz = SteinhartHartThermistor::builtin("k2_nozzle_thermistor", 4700.0, 0.0).unwrap();
        for &target_c in &[25.0, 100.0, 220.0, 295.0, 350.0] {
            let adc = k2_noz.calc_adc(target_c);
            let roundtrip = k2_noz.calc_temp(adc);
            assert!(
                (roundtrip - target_c).abs() < 0.05,
                "k2_nozzle_thermistor mismatch at {target_c}: got {roundtrip}"
            );
        }

        // 2. GD32F303 internal MCU temperature sensor (`0010-temperature-mcu-gd32f303.patch`):
        // At V = 1.45 V -> adc = 1.45 / 3.3 -> must equal 25.0 C!
        // At V = 1.45 - 0.0041 * 20 = 1.368 V -> must equal 45.0 C!
        let gd32 = McuInternalTempConverter::for_mcu_type("gd32f303xe").unwrap();
        assert!((gd32.calc_temp(1.45 / 3.3) - 25.0).abs() < 1.0e-9);
        assert!((gd32.calc_temp((1.45 - 0.0041 * 20.0) / 3.3) - 45.0).abs() < 1.0e-9);

        // 3. PT1000 linear ADC table
        let pt1000 = LinearAdcTemperature::builtin("PT1000", 4700.0, 0.0, 3.3, 0.0).unwrap();
        let adc_100c = pt1000.calc_adc(100.0);
        assert!((pt1000.calc_temp(adc_100c) - 100.0).abs() < 0.1);

        // 4. K2 High-temp PID gain switching above 280 C (`0004-heaters-high-temp-pid.patch`)
        let mut pid = ControlPid::new(
            1.0,
            1.0,
            14.296,
            1.271,
            40.206,
            280.0,
            Some((16.443, 1.370, 49.329)),
        );
        assert_eq!(pid.active_gains(280.0).0, 14.296 / PID_PARAM_BASE);
        assert_eq!(pid.active_gains(285.0).0, 16.443 / PID_PARAM_BASE);
        let _ = pid.temperature_update(1.0, 248.0, 250.0);
        let out_250 = pid.temperature_update(2.0, 248.0, 250.0);
        assert!(out_250 > 0.0 && out_250 <= 1.0);
        assert!(!ControlAutoTune::should_save_as_high_temp(
            "extruder",
            260.0,
            Some(280.0),
            true
        ));
        assert!(ControlAutoTune::should_save_as_high_temp(
            "extruder",
            300.0,
            Some(280.0),
            false
        ));

        // 5. VerifyHeater thermal-runaway fault when heater fails to gain temperature
        let mut vh = VerifyHeater::new("extruder", 120.0, 20.0, 5.0, 2.0);
        assert!(vh.check_event(10.0, 25.0, 220.0).is_ok()); // starts 20s window
        assert!(vh.check_event(20.0, 25.2, 220.0).is_ok()); // still within 20s
        let err = vh.check_event(30.5, 25.3, 220.0); // > 20s without +2.0C gain!
        assert!(matches!(err, Err(McuError::ThermalFault { .. })));

        // 6. Volumetric-flow thermal feedforward pre-boosts PWM ahead of burst & tapers above target
        let ff_cfg = HeaterFlowFeedforwardConfig::for_k2_extruder_default();
        // At 220 C (dt = 195 K) and Q = 25 mm^3/s -> 0.0065 * 25 = 0.1625 PWM boost!
        let boost_220 = ff_cfg.compute_pwm_boost(25.0, 220.0, 220.0, 1.0);
        assert!((boost_220 - 0.1625).abs() < 1.0e-6, "boost_220={boost_220}");
        // At 280 C (dt = 255 K) -> scaled by 255/195 = 1.3077x -> ~0.2125 PWM boost
        let boost_280 = ff_cfg.compute_pwm_boost(25.0, 280.0, 280.0, 1.0);
        assert!(boost_280 > boost_220 * 1.25);
        // Overshoot guard: flow boost tapers 1.0 -> 0.0 across +1.0..+4.0 C above target.
        let boost_mid = ff_cfg.compute_pwm_boost(25.0, 222.5, 220.0, 1.0);
        assert!(boost_mid > 0.0 && boost_mid < boost_220, "boost_mid={boost_mid}");
        assert_eq!(ff_cfg.compute_pwm_boost(25.0, 224.1, 220.0, 1.0), 0.0);
        // Steady-state part-fan FF remains flat across +2.5 C (no limit-cycle cliff), tapers by +6.5 C.
        let fan_flat = ff_cfg.compute_pwm_boost_with_fan(0.0, 1.0, 222.5, 220.0, 1.0);
        assert!((fan_flat - 0.045).abs() < 1.0e-6, "fan_flat={fan_flat}");
        assert_eq!(ff_cfg.compute_pwm_boost_with_fan(0.0, 1.0, 226.6, 220.0, 1.0), 0.0);

        let mut pid_ff = ControlPid::new(1.0, 1.0, 14.296, 1.271, 40.206, 280.0, None);
        // Exact setpoint (error = 0, deriv = 0 after smooth_time=1.0s): pure PID outputs 0.0, with feedforward outputs 0.1625!
        let _ = pid_ff.temperature_update_with_feedforward(1.0, 220.0, 220.0, 0.0);
        let pwm_with_ff = pid_ff.temperature_update_with_feedforward(2.5, 220.0, 220.0, boost_220);
        assert!((pwm_with_ff - boost_220).abs() < 1.0e-6);

        // 7. Part-fan convective feedforward + online `(K_flow, K_fan)` adaptation & snapshot preservation
        let boost_with_fan = ff_cfg.compute_pwm_boost_with_fan(25.0, 1.0, 220.0, 220.0, 1.0);
        assert!(
            (boost_with_fan - (0.1625 + 0.045)).abs() < 1.0e-6,
            "boost_with_fan={boost_with_fan}"
        );
        let h_test = Heater::new(
            "extruder",
            "T0",
            0.0,
            320.0,
            170.0,
            1.0,
            1.0,
            0.1,
            None,
            Box::new(
                LinearAdcTemperature::from_adc_points(vec![(0.0, 0.0), (1.0, 320.0)]).unwrap(),
            ),
            HeaterControl::Pid(ControlPid::new(1.0, 1.0, 14.296, 1.271, 40.206, 280.0, None)),
            None,
        );
        h_test.set_flow_feedforward_config(ff_cfg);
        h_test.set_temp(220.0).unwrap();
        h_test.set_thermal_load_telemetry(16.0, 16.0, 1.0);
        // Settle at 220.0 C, then simulate sustained -1.5 C droop under high flow + 100% fan
        let _ = h_test.handle_temperature_sample(1.0, 220.0).unwrap();
        for i in 1..=50 {
            let _ = h_test
                .handle_temperature_sample(1.0 + (i as f64) * 0.1, 218.5)
                .unwrap();
        }
        let snap = h_test.thermal_model_snapshot();
        assert!(snap.sample_count >= 50);
        assert!(snap.active_flow_gain > snap.base_flow_gain);
        assert!(snap.active_fan_gain > snap.base_fan_gain);
        assert!((snap.max_droop_c - 1.5).abs() < 1.0e-3);
        // Turning heater off (`TURN_OFF_HEATERS`) preserves the completed print's thermal stats!
        h_test.set_temp(0.0).unwrap();
        let _ = h_test.handle_temperature_sample(7.0, 215.0).unwrap();
        assert_eq!(h_test.thermal_model_snapshot().sample_count, snap.sample_count);
    }

    #[test]
    fn test_verify_heater_thermistor_discontinuity_guard() {
        // 1. Warm boot (first sample at 220 C) + normal K2 Plus cold-start (+8.5 C/s at 100% PWM)
        //    + steady printing + rapid cooling (-2.5 C/s at 0% PWM) must never false-trip.
        let mut vh_ok = VerifyHeater::for_extruder_default("extruder");
        assert!(vh_ok.check_sample_jump(1.0, 220.0, 220.0, 0.0).is_ok());

        let mut vh_ramp = VerifyHeater::for_extruder_default("extruder");
        let mut t = 10.0;
        let mut temp = 25.0;
        while temp < 245.0 {
            assert!(
                vh_ramp.check_sample_jump(t, temp, 245.0, 1.0).is_ok(),
                "false positive during +8.5 C/s heat-up at t={t:.2} temp={temp:.1}"
            );
            t += 0.3;
            temp = (temp + 8.5 * 0.3).min(245.0);
        }
        // Steady print with +/- 1.5 C flow perturbations
        for i in 0..20 {
            let osc = if i % 2 == 0 { 244.2 } else { 245.8 };
            assert!(vh_ramp.check_sample_jump(t, osc, 245.0, 0.45).is_ok());
            t += 0.3;
        }
        // Hot cooling at -2.5 C/s with heater off
        temp = 350.0;
        let mut vh_cool = VerifyHeater::for_extruder_default("extruder");
        let mut tc = 100.0;
        while temp > 245.0 {
            assert!(
                vh_cool.check_sample_jump(tc, temp, 0.0, 0.0).is_ok(),
                "false positive during -2.5 C/s cooling at t={tc:.2} temp={temp:.1}"
            );
            tc += 0.3;
            temp -= 2.5 * 0.3;
        }
        // Cold idle sensor below 80 C ignores ambient drafts/touch
        let mut vh_cold = VerifyHeater::for_extruder_default("extruder");
        assert!(vh_cold.check_sample_jump(1.0, 22.0, 0.0, 0.0).is_ok());
        assert!(vh_cold.check_sample_jump(1.3, 40.0, 0.0, 0.0).is_ok());

        // 2. Reproduced Body1 Layer-4 fault: intermittent +250 ohm series resistance drops
        //    reported temperature by -16.5 C in 0.6 s while actively printing at 220 C.
        let mut vh_drop = VerifyHeater::for_extruder_default("extruder");
        assert!(vh_drop.check_sample_jump(10.0, 220.0, 220.0, 0.35).is_ok());
        assert!(vh_drop.check_sample_jump(10.3, 211.0, 220.0, 0.70).is_ok());
        let drop_err = vh_drop
            .check_sample_jump(10.6, 203.5, 220.0, 1.0)
            .expect_err("sudden -16.5 C drop in 0.6 s must trip discontinuity fault");
        let drop_msg = drop_err.to_string();
        assert!(
            drop_msg.contains("Thermistor discontinuity") && drop_msg.contains("sudden temperature drop"),
            "unexpected drop fault message: {drop_msg}"
        );
        // Must remain latched on subsequent periodic verify_heater ticks.
        assert!(vh_drop.check_event(11.0, 220.0, 220.0).is_err());

        // 3. Reproduced UNLOAD_FILAMENT unpowered spike: contact clears with PWM=0.00 and
        //    reported temperature jumps +19.7 C in 0.3 s.
        let mut vh_unpow = VerifyHeater::for_extruder_default("extruder");
        assert!(vh_unpow.check_sample_jump(408.0, 265.3, 245.0, 0.0).is_ok());
        let unpow_err = vh_unpow
            .check_sample_jump(408.3, 285.0, 245.0, 0.0)
            .expect_err("unpowered +19.7 C jump in 0.3 s must trip discontinuity fault");
        assert!(
            unpow_err.to_string().contains("unpowered temperature spike"),
            "unexpected unpowered spike message: {unpow_err}"
        );
        assert!(vh_unpow.check_event(409.0, 245.0, 245.0).is_err());

        // 4. Reproduced UNLOAD_FILAMENT powered spike: contact clears while PWM=1.00 and
        //    reported temperature leaps +32.4 C in 0.9 s (+36 C/s, >4x physical 100 W rate).
        let mut vh_pow = VerifyHeater::for_extruder_default("extruder");
        assert!(vh_pow.check_sample_jump(407.0, 232.9, 245.0, 1.0).is_ok());
        assert!(vh_pow.check_sample_jump(407.3, 242.0, 245.0, 1.0).is_ok());
        assert!(vh_pow.check_sample_jump(407.6, 250.5, 245.0, 1.0).is_ok());
        let pow_err = vh_pow
            .check_sample_jump(407.9, 265.3, 245.0, 1.0)
            .expect_err("powered +32.4 C jump in 0.9 s must trip discontinuity fault");
        assert!(
            pow_err.to_string().contains("physically impossible heating spike"),
            "unexpected powered spike message: {pow_err}"
        );

        // 5. Tightened extruder verify_heater (20 s / +2.0 C) catches stalled 231 -> 232.4 C
        //    heating in <= 21 s instead of allowing 60-89 s at 100% PWM.
        let mut vh_stall = VerifyHeater::for_extruder_default("extruder");
        let mut tripped_at = None;
        for sec in 0..=25 {
            let now = 320.0 + sec as f64;
            let stalled_temp = 231.0 + (sec as f64) * 0.06; // only +1.2 C over 20 s
            if vh_stall.check_event(now, stalled_temp, 245.0).is_err() {
                tripped_at = Some(sec);
                break;
            }
        }
        assert!(
            matches!(tripped_at, Some(s) if s <= 21),
            "expected tightened verify_heater stall trip <= 21s, got {tripped_at:?}"
        );

        // 6. End-to-end Heater::check_verify_heater_sample latches discontinuity into check_verify_heater.
        let h_guard = Heater::new(
            "extruder",
            "T0",
            -30.0,
            390.0,
            170.0,
            1.0,
            1.0,
            0.1,
            None,
            Box::new(
                LinearAdcTemperature::from_adc_points(vec![(0.0, -30.0), (1.0, 390.0)]).unwrap(),
            ),
            HeaterControl::Pid(ControlPid::new(1.0, 1.0, 14.296, 1.271, 40.206, 280.0, None)),
            Some(VerifyHeater::for_extruder_default("extruder")),
        );
        h_guard.set_temp(220.0).unwrap();
        let raw0 = h_guard.handle_temperature_sample(1.0, 220.0).unwrap();
        assert!(h_guard.check_verify_heater_sample(1.0, raw0, 0.35, 1.0).is_ok());
        let raw1 = h_guard.handle_temperature_sample(1.3, 203.0).unwrap();
        assert!(h_guard.check_verify_heater_sample(1.3, raw1, 0.35, 1.3).is_err());
        assert!(h_guard.check_verify_heater(2.0).is_err());
    }

    #[test]
    fn filament_switch_sensor_swap_tracking_ignores_boot_sync_and_catches_disabled_unload() {
        let fs = FilamentSwitchSensor::new("filament_sensor", true, None, None, false);

        // Initial boot sync before arming must NOT flag a physical swap.
        fs.note_filament_present(true);
        assert!(fs.filament_detected.load(Ordering::Acquire));
        assert!(!fs.swap_detected.load(Ordering::Acquire));
        assert!(!fs.runout_triggered.load(Ordering::Acquire));

        // Arm swap tracking after boot sync settles.
        fs.arm_swap_tracking();

        // UNLOAD_FILAMENT disables runout pause before cutting/retracting:
        // swap_detected MUST still latch without firing runout_triggered.
        fs.enabled.store(false, Ordering::Release);
        fs.note_filament_present(false);
        assert!(!fs.filament_detected.load(Ordering::Acquire));
        assert!(fs.swap_detected.swap(false, Ordering::AcqRel));
        assert!(!fs.runout_triggered.load(Ordering::Acquire));

        // Pushing a new spool in also latches swap_detected.
        fs.note_filament_present(true);
        assert!(fs.filament_detected.load(Ordering::Acquire));
        assert!(fs.swap_detected.swap(false, Ordering::AcqRel));

        // Re-enabled sensor: removal triggers both runout_triggered and swap_detected.
        fs.enabled.store(true, Ordering::Release);
        fs.note_filament_present(false);
        assert!(fs.runout_triggered.load(Ordering::Acquire));
        assert!(fs.swap_detected.load(Ordering::Acquire));
    }

    #[test]
    fn closed_loop_hotend_ff_no_limit_cycle_no_ratchet_and_stale_flow_expiry() {
        // 1. Stale volumetric-flow telemetry expires after 0.6 s while fan speed stays latched.
        let ff_cfg = HeaterFlowFeedforwardConfig::for_k2_extruder_default();
        let h_stale = Heater::new(
            "extruder",
            "T0",
            0.0,
            350.0,
            170.0,
            1.0,
            1.0,
            0.1,
            None,
            Box::new(
                LinearAdcTemperature::from_adc_points(vec![(0.0, 0.0), (1.0, 350.0)]).unwrap(),
            ),
            HeaterControl::Pid(ControlPid::new(1.0, 1.0, 21.547, 1.866, 62.217, 280.0, None)),
            None,
        );
        h_stale.set_flow_feedforward_config(ff_cfg);
        h_stale.set_temp(250.0).unwrap();
        h_stale.set_thermal_load_telemetry(14.0, 14.0, 0.80);
        let _ = h_stale.handle_temperature_sample(1.0, 250.0).unwrap();
        let (_, _, ff_fresh) = h_stale.volumetric_flow_telemetry();
        let dt_scale = (250.0 - AMBIENT_TEMP) / 195.0;
        let expected_fresh = (0.0065 * 14.0 + 0.045 * 0.80) * dt_scale;
        assert!(
            (ff_fresh - expected_fresh).abs() < 1.0e-5,
            "fresh ff={ff_fresh:.5} vs {expected_fresh:.5}"
        );
        std::thread::sleep(std::time::Duration::from_millis(650));
        let _ = h_stale.handle_temperature_sample(1.65, 250.0).unwrap();
        let (_, _, ff_expired) = h_stale.volumetric_flow_telemetry();
        let expected_fan_only = (0.045 * 0.80) * dt_scale;
        assert!(
            (ff_expired - expected_fan_only).abs() < 1.0e-5,
            "stale pred_q should expire to fan-only ff={expected_fan_only:.5}, got {ff_expired:.5}"
        );

        // 2. Overshoot at desired_pwm == 0.0 unwinds adapted gains instead of ratcheting upward.
        let h_ratchet = Heater::new(
            "extruder",
            "T0",
            0.0,
            350.0,
            170.0,
            1.0,
            1.0,
            0.1,
            None,
            Box::new(
                LinearAdcTemperature::from_adc_points(vec![(0.0, 0.0), (1.0, 350.0)]).unwrap(),
            ),
            HeaterControl::Pid(ControlPid::new(1.0, 1.0, 21.547, 1.866, 62.217, 280.0, None)),
            None,
        );
        h_ratchet.set_flow_feedforward_config(ff_cfg);
        h_ratchet.set_temp(250.0).unwrap();
        h_ratchet.set_thermal_load_telemetry(10.0, 10.0, 0.80);
        let _ = h_ratchet.handle_temperature_sample(1.0, 250.0).unwrap();
        for i in 1..=30 {
            let _ = h_ratchet
                .handle_temperature_sample(1.0 + i as f64 * 0.1, 248.5)
                .unwrap();
        }
        let after_under = h_ratchet.thermal_model_snapshot().active_fan_gain;
        assert!(after_under > ff_cfg.fan_gain_pwm);
        for i in 31..=70 {
            let _ = h_ratchet
                .handle_temperature_sample(1.0 + i as f64 * 0.1, 252.0)
                .unwrap();
        }
        let after_over = h_ratchet.thermal_model_snapshot().active_fan_gain;
        assert!(
            after_over < after_under,
            "overshoot (desired_pwm ~ 0) must unwind K_fan: before={after_under:.5} after={after_over:.5}"
        );

        // 3. Closed-loop 2nd-order hotend thermal plant at 250 C with K2 Plus PID gains,
        //    80% part fan, and 0 <-> 14 mm^3/s flow steps: no sustained limit cycle, K_fan bounded.
        let h_sim = Heater::new(
            "extruder",
            "T0",
            0.0,
            350.0,
            170.0,
            1.0,
            1.0,
            0.1,
            None,
            Box::new(
                LinearAdcTemperature::from_adc_points(vec![(0.0, 0.0), (1.0, 350.0)]).unwrap(),
            ),
            HeaterControl::Pid(ControlPid::new(1.0, 1.0, 21.547, 1.866, 62.217, 280.0, None)),
            None,
        );
        h_sim.set_flow_feedforward_config(ff_cfg);
        h_sim.set_temp(250.0).unwrap();
        // 2-state plant: heater core temperature `t_core` -> nozzle sensor `t_noz` (thermal lag).
        let mut t_core = 250.0_f64;
        let mut t_noz = 250.0_f64;
        let dt = 0.1_f64;
        let mut t = 1.0_f64;
        let mut pwm = 0.30_f64;
        for step in 0..1600 {
            let flow = if (200..400).contains(&step) || (600..800).contains(&step) {
                14.0
            } else {
                0.0
            };
            let fan = 0.80_f64;
            h_sim.set_thermal_load_telemetry(flow, flow, fan);
            // Heat loss: ambient conduction + fan convection + polymer melt load
            let p_heat = pwm * 65.0; // W
            let p_loss = 0.068 * (t_core - AMBIENT_TEMP)
                + 2.8 * fan * ((t_core - AMBIENT_TEMP) / 195.0)
                + 0.48 * flow * ((t_core - AMBIENT_TEMP) / 195.0);
            t_core += ((p_heat - p_loss) / 14.0) * dt;
            // First-order thermistor lag (tau = 2.0 s)
            t_noz += ((t_core - t_noz) / 2.0) * dt;
            let _ = h_sim.handle_temperature_sample(t, t_noz).unwrap();
            pwm = h_sim.last_pwm();
            t += dt;
        }
        let sim_snap = h_sim.thermal_model_snapshot();
        assert!(
            sim_snap.active_fan_gain <= ff_cfg.fan_gain_pwm * 1.40 + 1.0e-9,
            "K_fan exceeded 1.40x bound: {}",
            sim_snap.active_fan_gain
        );
        assert!(
            (t_noz - 250.0).abs() <= 0.5,
            "expected hotend to settle within +-0.5 C of 250.0 C, ended at {t_noz:.3} C (snap={sim_snap:?})"
        );
    }

    #[test]
    fn identify_retry_baud_stays_high_speed_through_bootloader_and_falls_back_on_warm_or_legacy_mcu() {
        let budget = Duration::from_secs(25);

        // 1. Silent GD32F303 bootloader window (0..18 s): MUST stay on configured 625k / 1.25M
        //    so `mcu0` never exits its ~15.8 s bootloader straight into a legacy 230.4k probe.
        for secs in [1u64, 3, 6, 10, 14, 17] {
            assert_eq!(
                select_identify_retry_baud(625_000, 0, Duration::from_secs(secs), budget, false),
                (625_000, false),
                "625k must stay sticky during silent bootloader at t={secs}s"
            );
            assert_eq!(
                select_identify_retry_baud(1_250_000, 0, Duration::from_secs(secs), budget, false),
                (1_250_000, false),
                "1.25M must stay sticky during silent bootloader at t={secs}s"
            );
        }

        // 2. After the 18 s bootloader window expires on a silent stock/legacy 230.4k MCU:
        //    immediately step into fallback tiers (`230.4k` first for `625k`; `625k -> 230.4k` for `1.25M`).
        assert_eq!(
            select_identify_retry_baud(625_000, 0, Duration::from_secs(18), budget, false),
            (230_400, true)
        );
        assert_eq!(
            select_identify_retry_baud(625_000, 1, Duration::from_secs(20), budget, false),
            (625_000, true)
        );
        assert_eq!(
            select_identify_retry_baud(1_250_000, 0, Duration::from_secs(18), budget, false),
            (625_000, true)
        );
        assert_eq!(
            select_identify_retry_baud(1_250_000, 1, Duration::from_secs(20), budget, false),
            (230_400, true)
        );
        assert_eq!(
            select_identify_retry_baud(1_250_000, 2, Duration::from_secs(22), budget, false),
            (1_250_000, true)
        );

        // 3. Warm already-configured legacy MCU streaming telemetry (`bytes_invalid >= 64`):
        //    immediately step down on retry #0 (t = 1.5 s) so warm-boot reset happens fast.
        assert_eq!(
            select_identify_retry_baud(625_000, 0, Duration::from_millis(1500), budget, true),
            (230_400, true)
        );
        assert_eq!(
            select_identify_retry_baud(1_250_000, 0, Duration::from_millis(1500), budget, true),
            (625_000, true)
        );
        assert_eq!(
            select_identify_retry_baud(1_250_000, 1, Duration::from_millis(3500), budget, true),
            (230_400, true)
        );

        // 4. Legacy 230.4k config never changes baud, and stats parser extracts `bytes_invalid`.
        assert_eq!(
            select_identify_retry_baud(230_400, 0, Duration::from_secs(20), budget, true),
            (230_400, false)
        );
        assert_eq!(
            parse_serial_stat_u64("bytes_write=100 bytes_read=0 bytes_invalid=248 rto=0.025", "bytes_invalid"),
            248
        );
        assert_eq!(
            parse_serial_stat_u64("bytes_write=100 bytes_read=0 bytes_invalid=3", "bytes_invalid"),
            3
        );
    }

    #[test]
    fn closed_loop_fan_rpm_pi_converges_anti_windup_stall_and_open_loop_cancel() {
        let mut reg = McuRegistry::new();
        let mcu = reg
            .register_mcu(
                "mcu",
                McuTransport::SimulatedNull {
                    dict_json: None,
                    mcu_freq: 120_000_000.0,
                },
                RestartMethod::Command,
            )
            .unwrap();
        let pp = PinParams {
            chip_name: "mcu".into(),
            pin: "PB15".into(),
            invert: true,
            pullup: 0,
        };
        let tpp = PinParams {
            chip_name: "mcu".into(),
            pin: "PC13".into(),
            invert: false,
            pullup: 1,
        };
        let pwm = McuPwm::new(Arc::clone(&mcu), &pp, 0.00004, 0.0, false, 0.0, 0.0);
        let tach = McuPulseCounter::new(Arc::clone(&mcu), &tpp, 1.0, 0.0015, 2);
        mcu.connect_identify_and_clocksync().unwrap();
        mcu.finalize_configuration(false).unwrap();

        // Fan without tachometer refuses closed-loop RPM control.
        let no_tach = CoolingFan::new("aux", vec![Arc::clone(&pwm)], vec![], None, 1.0, 0.0, 0.0);
        assert!(no_tach.set_target_rpm(1.0, 8000.0).is_err());

        let fan = CoolingFan::new("fan", vec![pwm], vec![], Some(tach), 1.0, 0.0, 0.0);
        assert_eq!(fan.set_target_rpm(1.0, 6000.0).unwrap(), Some(6000.0));
        assert_eq!(fan.target_rpm(), Some(6000.0));

        // Simulate realistic K2 Plus 4-wire blower plant:
        //   - steady-state curve ~12,300 RPM @ 100% duty (with slight backpressure/gain offset)
        //   - first-order rotor inertia tau = 1.4 s
        //   - 1.0 s sample-and-hold EXTI tachometer measurement lag
        let mut now = 1.0;
        let mut true_rpm = 0.0;
        let mut tach_rpm = 0.0;
        let mut peak_6k = 0.0f64;
        for step in 0..16 {
            // Advance rotor physics in 0.1 s substeps over 1.0 s tach window (average = tach reading).
            let mut acc = 0.0;
            let target_ss = fan.speed() * 12_300.0 + 350.0;
            for _ in 0..10 {
                true_rpm += (target_ss - true_rpm) * (0.1 / 1.4);
                acc += true_rpm;
            }
            tach_rpm = acc / 10.0;
            peak_6k = peak_6k.max(tach_rpm);
            assert!(fan.step_rpm_control_with_measured(now, now + 0.1, tach_rpm).is_none());
            now += 1.0;
            let _ = step;
        }
        assert!(
            peak_6k < 6500.0,
            "cold-start to 6000 RPM must not heavily overshoot (peak={peak_6k:.1})"
        );
        assert!(
            (tach_rpm - 6000.0).abs() < 120.0,
            "closed-loop PI must settle cleanly at 6000 RPM (got {tach_rpm:.1})"
        );

        // Step change 6000 -> 9000 RPM under realistic inertia + tach lag: no ringing!
        assert_eq!(fan.set_target_rpm(now, 9000.0).unwrap(), Some(9000.0));
        let mut peak_9k = 0.0f64;
        for _ in 0..14 {
            let mut acc = 0.0;
            let target_ss = fan.speed() * 12_300.0 + 350.0;
            for _ in 0..10 {
                true_rpm += (target_ss - true_rpm) * (0.1 / 1.4);
                acc += true_rpm;
            }
            tach_rpm = acc / 10.0;
            peak_9k = peak_9k.max(tach_rpm);
            assert!(fan.step_rpm_control_with_measured(now, now + 0.1, tach_rpm).is_none());
            now += 1.0;
        }
        assert!(
            peak_9k < 9500.0,
            "step to 9000 RPM must stay critically damped (peak={peak_9k:.1})"
        );
        assert!(
            (tach_rpm - 9000.0).abs() < 120.0,
            "closed-loop PI must converge cleanly at 9000 RPM (got {tach_rpm:.1})"
        );
        assert!(!fan.rpm_stalled());

        // Inject a physical fan stall (0 RPM while duty >= 35%) -> stall alarm after 3.5 s!
        let mut warned = false;
        for _ in 0..8 {
            if let Some(msg) = fan.step_rpm_control_with_measured(now, now + 0.1, 0.0) {
                assert!(msg.contains("stalled"));
                warned = true;
                break;
            }
            now += 1.0;
        }
        assert!(warned && fan.rpm_stalled());

        // Standard open-loop M106 (`set_speed`) cancels closed-loop mode cleanly.
        fan.set_speed(now + 0.1, 0.5).unwrap();
        assert_eq!(fan.target_rpm(), None);
        assert!(!fan.rpm_stalled());
        assert!((fan.speed() - 0.5).abs() < 1e-6);

        // Slicer-transparent RPM mode (`SET_FAN_RPM_MODE ENABLE=1`): M106 S128 (~50.2%) maps
        // linearly to ~6,174 RPM @ max_rpm=12,300, M107 stops cleanly while preserving rpm_mode!
        assert_eq!(fan.set_rpm_mode(true, Some(12_300.0)).unwrap(), 12_300.0);
        assert!(fan.rpm_mode());
        fan.set_speed_or_rpm(now + 0.2, 128.0 / 255.0).unwrap();
        let trpm = fan.target_rpm().expect("M106 in rpm_mode must set target_rpm");
        assert!((trpm - 6174.1).abs() < 10.0, "got {trpm}");
        fan.set_speed_or_rpm(now + 0.4, 0.0).unwrap();
        assert_eq!(fan.target_rpm(), None);
        assert!(fan.rpm_mode(), "M107 must keep rpm_mode enabled for next M106");
        fan.set_rpm_mode(false, None).unwrap();
        assert!(!fan.rpm_mode());
    }
}
