//! Core RS485 bus state machine: serialized half-duplex `xfer`, strict/log/off
//! validation, retry logic, error statistics, and homing quiet-mode guard.

use std::os::fd::RawFd;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicUsize, Ordering};
use std::sync::Mutex;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

use crate::monitor::{
    ConfigureMonitorAck, MonitorConfigPatch, MonitorController, MonitorSnapshot,
};
use crate::proto::{self, RejectReason};
use crate::serial::{BusTransport, LazySerial, PollRead};

pub const VERSION: &str = env!("CARGO_PKG_VERSION");
pub const MAX_READ_LEN: usize = 4096;
pub const MAX_TIMEOUT_MS: u64 = 300_000;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum CheckMode {
    Strict,
    Log,
    Off,
}

impl Default for CheckMode {
    fn default() -> Self {
        CheckMode::Strict
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq, Eq)]
pub struct BusErrors {
    pub crc: u64,
    pub len: u64,
    pub addr: u64,
    pub func: u64,
    pub retries: u64,
    pub read_failures: u64,
}

impl BusErrors {
    pub fn record_reject(&mut self, why: RejectReason) {
        match why {
            RejectReason::Crc => self.crc += 1,
            RejectReason::Len => self.len += 1,
            RejectReason::Addr => self.addr += 1,
            RejectReason::Func => self.func += 1,
        }
    }
}

#[derive(Debug, Clone, Default)]
struct BusStatsInner {
    bus_errors: BusErrors,
    tx_frames: u64,
    rx_frames: u64,
    quiet_suppressed: u64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BusStatsSnapshot {
    pub version: String,
    pub serial: String,
    pub baud: u32,
    pub fast_open_source_bus: bool,
    pub serial_open: bool,
    pub quiet: bool,
    pub quiet_remaining_ms: u64,
    pub tx_frames: u64,
    pub rx_frames: u64,
    pub quiet_suppressed: u64,
    pub bus_errors: BusErrors,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SetBaudOutcome {
    pub ok: bool,
    pub baud: u32,
    pub previous_baud: u32,
    pub fast_open_source_bus: bool,
    pub verified_addrs: Vec<String>,
    pub detail: String,
}

#[derive(Debug, Clone, Default)]
struct QuietState {
    active: bool,
    deadline: Option<Instant>,
}

impl QuietState {
    fn check(&mut self, now: Instant) -> (bool, Option<u64>) {
        if !self.active {
            return (false, None);
        }
        if let Some(dl) = self.deadline {
            if now >= dl {
                self.active = false;
                self.deadline = None;
                return (false, None);
            }
            let rem = dl.saturating_duration_since(now).as_millis() as u64;
            return (true, Some(rem));
        }
        (true, None)
    }

    fn set(&mut self, quiet: bool, ttl_ms: Option<u64>, now: Instant) -> (bool, Option<u64>) {
        if !quiet {
            self.active = false;
            self.deadline = None;
            return (false, None);
        }
        self.active = true;
        match ttl_ms {
            Some(ms) if ms > 0 => {
                self.deadline = Some(now + Duration::from_millis(ms));
                (true, Some(ms))
            }
            _ => {
                self.deadline = None;
                (true, None)
            }
        }
    }
}

#[derive(Debug, Clone)]
pub struct XferParams {
    pub addr: u8,
    pub payload: Vec<u8>,
    pub read_len: usize,
    pub timeout_ms: u64,
    pub mode: CheckMode,
    pub retry: Option<bool>,
    pub force: bool,
    pub background: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct XferOutcome {
    pub frame: Vec<u8>,
    pub resp: Vec<u8>,
    pub rejects: Vec<RejectReason>,
    pub retried: bool,
    pub read_failed: bool,
    pub suppressed: bool,
}

#[derive(Debug, Clone, Copy)]
struct LastBusIo {
    addr: u8,
    rx_len: usize,
    ts: Instant,
}

/// Thread-safe shared RS485 bus controller.
///
/// `stats`, `quiet`, and `serial_open` use independent fast locks/atomics so
/// `ping`, `stats`, and `set_quiet` answer immediately even while a long CFS
/// transfer holds the serial transport mutex.
pub struct BusController<T: BusTransport = LazySerial> {
    serial_path: String,
    baud: AtomicU32,
    fast_open_source_bus: AtomicBool,
    transport: Mutex<T>,
    last_bus_io: Mutex<Option<LastBusIo>>,
    stats: Mutex<BusStatsInner>,
    quiet: Mutex<QuietState>,
    quiet_epoch: Instant,
    quiet_deadline_ns: AtomicU64,
    monitor: MonitorController,
    foreground_active: AtomicUsize,
    serial_open: AtomicBool,
    stop_fd: Option<RawFd>,
}

impl BusController<LazySerial> {
    pub fn new(serial_path: impl Into<String>, baud: u32, stop_fd: Option<RawFd>) -> Self {
        let path_str = serial_path.into();
        let transport = LazySerial::new(path_str.clone(), baud);
        Self::with_transport(path_str, baud, transport, stop_fd)
    }
}

impl<T: BusTransport> BusController<T> {
    pub fn with_transport(
        serial_path: impl Into<String>,
        baud: u32,
        transport: T,
        stop_fd: Option<RawFd>,
    ) -> Self {
        let open = transport.is_open();
        Self {
            serial_path: serial_path.into(),
            baud: AtomicU32::new(baud),
            fast_open_source_bus: AtomicBool::new(baud != 230_400),
            transport: Mutex::new(transport),
            last_bus_io: Mutex::new(None),
            stats: Mutex::new(BusStatsInner::default()),
            quiet: Mutex::new(QuietState::default()),
            quiet_epoch: Instant::now(),
            quiet_deadline_ns: AtomicU64::new(0),
            monitor: MonitorController::new(),
            foreground_active: AtomicUsize::new(0),
            serial_open: AtomicBool::new(open),
            stop_fd,
        }
    }

    pub fn monitor(&self) -> &MonitorController {
        &self.monitor
    }

    pub fn notify_monitor(&self) {
        self.monitor.notify();
    }

    pub fn foreground_active(&self) -> usize {
        self.foreground_active.load(Ordering::Acquire)
    }

    pub fn configure_monitor(
        &self,
        patch: MonitorConfigPatch,
    ) -> Result<ConfigureMonitorAck, String> {
        self.monitor.configure(patch)
    }

    pub fn get_monitor(&self) -> MonitorSnapshot {
        self.monitor.snapshot(self.is_quiet_lockfree())
    }

    /// Wait-free `MonitorSnapshot` reader backed by `ArcSwap` + atomic quiet deadline.
    #[inline]
    pub fn get_monitor_lockfree(&self) -> MonitorSnapshot {
        self.monitor.snapshot(self.is_quiet_lockfree())
    }

    #[inline]
    pub fn is_quiet_lockfree(&self) -> bool {
        let dl = self.quiet_deadline_ns.load(Ordering::Acquire);
        if dl == 0 {
            return false;
        }
        if dl == u64::MAX {
            return true;
        }
        let now_ns = Instant::now()
            .saturating_duration_since(self.quiet_epoch)
            .as_nanos()
            .min((u64::MAX - 1) as u128) as u64;
        if now_ns >= dl {
            let _ = self.quiet_deadline_ns.compare_exchange(
                dl,
                0,
                Ordering::Release,
                Ordering::Relaxed,
            );
            false
        } else {
            true
        }
    }

    pub fn is_quiet(&self) -> (bool, Option<u64>) {
        let now = Instant::now();
        let mut q = self.quiet.lock().unwrap();
        let res = q.check(now);
        if !res.0 {
            self.quiet_deadline_ns.store(0, Ordering::Release);
        }
        res
    }

    pub fn set_quiet(&self, quiet: bool, ttl_ms: Option<u64>) -> (bool, Option<u64>) {
        let now = Instant::now();
        let res = {
            let mut q = self.quiet.lock().unwrap();
            let out = q.set(quiet, ttl_ms, now);
            let encoded_dl = if !out.0 {
                0
            } else if let Some(ms) = ttl_ms.filter(|&m| m > 0) {
                let target = now + Duration::from_millis(ms);
                let ns = target
                    .saturating_duration_since(self.quiet_epoch)
                    .as_nanos()
                    .clamp(1, (u64::MAX - 1) as u128) as u64;
                ns
            } else {
                u64::MAX
            };
            self.quiet_deadline_ns.store(encoded_dl, Ordering::Release);
            out
        };
        self.monitor.notify();
        res
    }

    pub fn close_serial(&self) {
        let mut tr = self.transport.lock().unwrap();
        let active_baud = self.baud.load(Ordering::Acquire);
        if active_baud != 230_400 && tr.is_open() {
            // Demote all open-source nodes cleanly back to 230,400 bps before releasing /dev/ttyS5
            // so DFU tools or host restarts always find the bus immediately at 230,400!
            if let Some(payload) = proto::build_set_baud_payload(230_400) {
                if let Ok(frame) = proto::build_frame(0xFF, &payload) {
                    let _ = tr.write_all_and_drain(&frame, self.stop_fd);
                    std::thread::sleep(Duration::from_millis(3));
                }
            }
            let _ = tr.set_baud(230_400);
            self.baud.store(230_400, Ordering::Release);
            self.fast_open_source_bus.store(false, Ordering::Release);
        }
        tr.close();
        self.serial_open.store(false, Ordering::Release);
    }

    pub fn active_baud(&self) -> u32 {
        self.baud.load(Ordering::Acquire)
    }

    pub fn is_fast_open_source_bus(&self) -> bool {
        self.fast_open_source_bus.load(Ordering::Acquire)
    }

    pub fn set_fast_open_source_bus(&self, enabled: bool) {
        self.fast_open_source_bus.store(enabled, Ordering::Release);
    }

    fn probe_node_tag_locked(
        tr: &mut T,
        stop_fd: Option<RawFd>,
        addr: u8,
        timeout_ms: u64,
    ) -> Option<String> {
        let frame = proto::build_frame(addr, &[0x00, proto::FUNC_VERSION]).ok()?;
        tr.reset_input_buffer().ok()?;
        tr.write_all_fast(&frame, stop_fd).ok()?;
        let deadline = Instant::now() + Duration::from_millis(timeout_ms);
        let mut buf: Vec<u8> = Vec::new();
        let mut tmp = [0u8; 128];
        loop {
            match tr.poll_read(&mut tmp, deadline, stop_fd) {
                Ok(PollRead::Data(n)) => {
                    buf.extend_from_slice(&tmp[..n]);
                    let (found, rest, _) =
                        proto::find_reply(&buf, addr, Some(proto::FUNC_VERSION), Some(64));
                    buf = rest;
                    if let Some(f) = found {
                        if let Ok(parsed) = proto::parse_frame(&f) {
                            let tag_bytes = &parsed.payload[..parsed.payload.len().min(12)];
                            let trimmed = tag_bytes
                                .iter()
                                .take_while(|&&b| b != 0 && b.is_ascii_graphic())
                                .copied()
                                .collect::<Vec<u8>>();
                            return Some(String::from_utf8_lossy(&trimmed).into_owned());
                        }
                        return Some(String::new());
                    }
                }
                _ => return None,
            }
        }
    }

    fn is_open_source_tag(tag: &str) -> bool {
        tag.starts_with("k2foc") || tag.starts_with("k2b0") || tag.starts_with("k2r0")
    }

    /// Dynamically promote or demote `/dev/ttyS5` across `{230400, 625000, 1250000}` bps using
    /// broadcast `0xFF [0x00, 0x0D, baud_code, 0xA5, 0x5A]` with full node verification and
    /// automatic rollback to `230,400 bps` on any verification failure!
    pub fn set_bus_baud(
        &self,
        target_baud: u32,
        verify_addrs: &[u8],
        force: bool,
    ) -> Result<SetBaudOutcome, String> {
        let Some(set_payload) = proto::build_set_baud_payload(target_baud) else {
            return Err(format!(
                "unsupported RS-485 bus baud {target_baud} (expected 230400, 625000, or 1250000)"
            ));
        };
        let bcast_frame = proto::build_frame(0xFF, &set_payload)?;

        if target_baud != 230_400 && !force {
            let snap = self.monitor.snapshot(false);
            if snap.cfs.age_ms.is_some() {
                return Err(
                    "stock CFS hub detected on bus (locked to 230400 bps); pass --force to override"
                        .to_string(),
                );
            }
        }

        let mut tr = self.transport.lock().unwrap();
        if let Err(e) = tr.ensure_open() {
            self.serial_open.store(tr.is_open(), Ordering::Release);
            return Err(format!("cannot open {}: {}", self.serial_path, e));
        }
        self.serial_open.store(tr.is_open(), Ordering::Release);

        let prev_baud = self.baud.load(Ordering::Acquire);
        let probe_list: &[u8] = if verify_addrs.is_empty() {
            &[0x81, 0x82, 0x83, 0x84, 0x21, 0x22, 0x11]
        } else {
            verify_addrs
        };

        // 1. Discover currently responsive nodes at current baud & verify open-source tags.
        let mut live_addrs: Vec<u8> = Vec::new();
        let mut all_open_source = true;
        for &addr in probe_list {
            if let Some(tag) = Self::probe_node_tag_locked(&mut *tr, self.stop_fd, addr, 60) {
                let is_oss = Self::is_open_source_tag(&tag);
                if !is_oss {
                    all_open_source = false;
                    if target_baud != 230_400 && !force {
                        return Err(format!(
                            "refusing baud promotion: node 0x{addr:02x} reported non-open-source tag {tag:?}"
                        ));
                    }
                }
                live_addrs.push(addr);
            }
        }
        if target_baud != 230_400 && live_addrs.is_empty() && !force {
            return Err(
                "no responsive open-source RS-485 nodes found at current baud; refusing promotion"
                    .to_string(),
            );
        }

        // 2. Broadcast dynamic baud change and switch host serial port.
        let _ = tr.reset_input_buffer();
        tr.write_all_and_drain(&bcast_frame, self.stop_fd)
            .map_err(|e| format!("broadcast SET_BAUD failed: {e}"))?;
        std::thread::sleep(Duration::from_millis(3));
        tr.set_baud(target_baud)
            .map_err(|e| format!("host set_baud({target_baud}) failed: {e}"))?;
        let _ = tr.reset_input_buffer();

        // 3. Verify EVERY previously-responsive node answers cleanly at `target_baud`.
        let mut verified = Vec::with_capacity(live_addrs.len());
        let mut failed_addr: Option<u8> = None;
        for &addr in &live_addrs {
            let mut got_tag = None;
            for _ in 0..2 {
                if let Some(tag) = Self::probe_node_tag_locked(&mut *tr, self.stop_fd, addr, 80) {
                    got_tag = Some(tag);
                    break;
                }
            }
            if let Some(tag) = got_tag {
                verified.push(format!("0x{addr:02x}:{tag}"));
            } else {
                failed_addr = Some(addr);
                break;
            }
        }

        if let Some(bad) = failed_addr {
            // Roll back immediately to 230,400 bps!
            if let Some(revert_payload) = proto::build_set_baud_payload(230_400) {
                if let Ok(revert_frame) = proto::build_frame(0xFF, &revert_payload) {
                    let _ = tr.write_all_and_drain(&revert_frame, self.stop_fd);
                    std::thread::sleep(Duration::from_millis(3));
                }
            }
            let _ = tr.set_baud(230_400);
            let _ = tr.reset_input_buffer();
            self.baud.store(230_400, Ordering::Release);
            self.fast_open_source_bus.store(false, Ordering::Release);
            return Err(format!(
                "node 0x{bad:02x} did not respond at {target_baud} bps; rolled back to 230400 bps"
            ));
        }

        let fast = target_baud != 230_400 || (!live_addrs.is_empty() && all_open_source);
        self.baud.store(target_baud, Ordering::Release);
        self.fast_open_source_bus.store(fast, Ordering::Release);
        *self.last_bus_io.lock().unwrap() = Some(LastBusIo {
            addr: 0xFF,
            rx_len: 0,
            ts: Instant::now(),
        });

        Ok(SetBaudOutcome {
            ok: true,
            baud: target_baud,
            previous_baud: prev_baud,
            fast_open_source_bus: fast,
            detail: format!(
                "switched RS-485 bus {prev_baud} -> {target_baud} bps (verified {} node(s), fast_oss={fast})",
                verified.len()
            ),
            verified_addrs: verified,
        })
    }

    pub fn stats(&self) -> BusStatsSnapshot {
        let (quiet, rem) = self.is_quiet();
        let st = self.stats.lock().unwrap().clone();
        BusStatsSnapshot {
            version: VERSION.to_string(),
            serial: self.serial_path.clone(),
            baud: self.baud.load(Ordering::Acquire),
            fast_open_source_bus: self.fast_open_source_bus.load(Ordering::Acquire),
            serial_open: self.serial_open.load(Ordering::Acquire),
            quiet,
            quiet_remaining_ms: rem.unwrap_or(0),
            tx_frames: st.tx_frames,
            rx_frames: st.rx_frames,
            quiet_suppressed: st.quiet_suppressed,
            bus_errors: st.bus_errors,
        }
    }

    fn should_suppress(&self, params: &XferParams) -> bool {
        let (quiet, _) = self.is_quiet();
        quiet && (params.background || !params.force)
    }

    pub fn xfer(&self, params: XferParams) -> Result<XferOutcome, String> {
        if params.read_len == 0 || params.read_len > MAX_READ_LEN {
            return Err(format!(
                "read_len {} out of range (1..={})",
                params.read_len, MAX_READ_LEN
            ));
        }
        if params.timeout_ms > MAX_TIMEOUT_MS {
            return Err(format!(
                "timeout_ms {} out of range (0..={})",
                params.timeout_ms, MAX_TIMEOUT_MS
            ));
        }
        proto::validate_motor_tx_safety(params.addr, &params.payload)?;

        let frame = proto::build_frame(params.addr, &params.payload)?;

        // Fast-path quiet check before waiting on the serial mutex.
        if self.should_suppress(&params) {
            self.stats.lock().unwrap().quiet_suppressed += 1;
            return Ok(XferOutcome {
                frame,
                resp: Vec::new(),
                rejects: Vec::new(),
                retried: false,
                read_failed: false,
                suppressed: true,
            });
        }

        let func = proto::request_func(params.addr, &params.payload);
        let retry = params
            .retry
            .unwrap_or_else(|| params.mode == CheckMode::Strict && proto::is_read_request(params.addr, &params.payload));
        let attempts = if retry { 2 } else { 1 };
        let timeout = Duration::from_millis(params.timeout_ms);

        let is_cfs_act = !params.background
            && self
                .monitor
                .is_foreground_cfs_actuation(params.addr, &params.payload);
        let is_motor_clear = !params.background
            && (proto::is_motor_addr(params.addr) || params.addr == 0xFF)
            && params.payload.as_slice() == [0x00, proto::FUNC_PROTECTION, 0x05];

        struct ForegroundGuard<'a, T: BusTransport> {
            bus: &'a BusController<T>,
            is_cfs_act: bool,
        }
        impl<T: BusTransport> Drop for ForegroundGuard<'_, T> {
            fn drop(&mut self) {
                if self.is_cfs_act {
                    self.bus.monitor.note_cfs_actuation();
                }
                self.bus.foreground_active.fetch_sub(1, Ordering::AcqRel);
                self.bus.monitor.notify();
            }
        }

        let _fg_guard = if !params.background {
            self.foreground_active.fetch_add(1, Ordering::AcqRel);
            if is_cfs_act {
                self.monitor.note_cfs_actuation();
            }
            Some(ForegroundGuard {
                bus: self,
                is_cfs_act,
            })
        } else {
            None
        };

        let mut tr = self.transport.lock().unwrap();

        // Re-check quiet mode now that we hold the serial mutex, preventing a
        // queued background request from transmitting right after homing armed quiet.
        if self.should_suppress(&params) {
            self.stats.lock().unwrap().quiet_suppressed += 1;
            return Ok(XferOutcome {
                frame,
                resp: Vec::new(),
                rejects: Vec::new(),
                retried: false,
                read_failed: false,
                suppressed: true,
            });
        }

        if let Err(e) = tr.ensure_open() {
            self.serial_open.store(tr.is_open(), Ordering::Release);
            return Err(format!("cannot open {}: {}", self.serial_path, e));
        }
        self.serial_open.store(tr.is_open(), Ordering::Release);

        // If running at a promoted baud (`625k`/`1.25M`) and the bus has been silent near/past the
        // MCUs' 10.0 s auto-revert deadman, wait out any remaining ambiguity window and cleanly
        // re-promote from `230,400 bps` so transfers never fail after deep idle standby!
        let active_baud = self.baud.load(Ordering::Acquire);
        if active_baud != 230_400 {
            let silent_elapsed = {
                let last = self.last_bus_io.lock().unwrap();
                last.map(|prev| prev.ts.elapsed())
            };
            let need_repromote = match silent_elapsed {
                None => true,
                Some(el) => el >= Duration::from_millis(9_000),
            };
            if need_repromote {
                if let Some(el) = silent_elapsed {
                    if let Some(rem) = Duration::from_millis(10_500).checked_sub(el) {
                        if !rem.is_zero() {
                            std::thread::sleep(rem);
                        }
                    }
                }
                if let Some(payload) = proto::build_set_baud_payload(active_baud) {
                    if let Ok(re_frame) = proto::build_frame(0xFF, &payload) {
                        let _ = tr.set_baud(230_400);
                        let _ = tr.write_all_and_drain(&re_frame, self.stop_fd);
                        std::thread::sleep(Duration::from_millis(3));
                        let _ = tr.set_baud(active_baud);
                        let _ = tr.reset_input_buffer();
                    }
                }
            }
        }

        // Enforce legacy stock-firmware RS485 bus-idle turnaround windows ONLY when NOT running
        // a verified 100% open-source circular-DMA bus (`fast_open_source_bus == false`):
        // 1. After any `>= 100`-byte motor reply (`0x15`/`0x16` 166-byte snapshots),
        //    stock `mot2_002_081`'s 100-byte non-circular `DMA1_Channel3` needs >=6 ms idle.
        // 2. Stock `bet0_000_001` belt tensioners (`0x21`/`0x22`) need >=8 ms idle gap.
        let turnaround_wait = if self.fast_open_source_bus.load(Ordering::Acquire) {
            None
        } else {
            let last = self.last_bus_io.lock().unwrap();
            match *last {
                Some(prev) => {
                    let mut req_ms = 0u64;
                    if prev.rx_len >= proto::MOTOR_RX_DMA_BUF_BYTES {
                        req_ms = req_ms.max(proto::MOTOR_LARGE_REPLY_SETTLE_MS);
                    }
                    if proto::is_tensioner_addr(params.addr) && prev.addr != params.addr {
                        req_ms = req_ms.max(proto::TENSIONER_TURNAROUND_MS);
                    }
                    if req_ms > 0 {
                        Duration::from_millis(req_ms).checked_sub(prev.ts.elapsed())
                    } else {
                        None
                    }
                }
                None => None,
            }
        };
        if let Some(d) = turnaround_wait {
            if !d.is_zero() {
                std::thread::sleep(d);
            }
        }

        let mut all_rejects = Vec::new();
        let mut retried = false;
        let mut read_failed = false;
        let mut resp = Vec::new();

        for attempt in 0..attempts {
            if attempt > 0 {
                retried = true;
                self.stats.lock().unwrap().bus_errors.retries += 1;
            }

            if let Err(e) = tr.reset_input_buffer() {
                self.serial_open.store(tr.is_open(), Ordering::Release);
                return Err(format!("serial flush failed on {}: {}", self.serial_path, e));
            }
            let expects_reply = params.addr != 0xFF && params.addr != 0xFE && params.read_len > 0;
            let write_res = if expects_reply {
                tr.write_all_fast(&frame, self.stop_fd)
            } else {
                tr.write_all_and_drain(&frame, self.stop_fd)
            };
            if let Err(e) = write_res {
                self.serial_open.store(tr.is_open(), Ordering::Release);
                return Err(format!("serial write failed on {}: {}", self.serial_path, e));
            }
            self.stats.lock().unwrap().tx_frames += 1;

            let deadline = Instant::now() + timeout;
            let mut buf: Vec<u8> = Vec::new();
            let mut tmp = [0u8; 256];
            let mut got = Vec::new();

            loop {
                match tr.poll_read(&mut tmp, deadline, self.stop_fd) {
                    Ok(PollRead::Data(n)) => {
                        buf.extend_from_slice(&tmp[..n]);
                        if params.mode == CheckMode::Strict {
                            let (found, rest, rejects) = proto::find_reply(
                                &buf,
                                params.addr,
                                func,
                                Some(params.read_len),
                            );
                            if !rejects.is_empty() {
                                let mut st = self.stats.lock().unwrap();
                                for &why in &rejects {
                                    st.bus_errors.record_reject(why);
                                }
                                all_rejects.extend(rejects);
                            }
                            buf = rest;
                            if let Some(f) = found {
                                got = f;
                                break;
                            }
                        } else {
                            let (found, rest) = proto::find_raw_frame(&buf, params.read_len);
                            buf = rest;
                            if let Some(f) = found {
                                got = f;
                                break;
                            }
                        }
                    }
                    Ok(PollRead::Timeout) => {
                        if params.mode != CheckMode::Strict {
                            got = buf;
                        }
                        break;
                    }
                    Ok(PollRead::Shutdown) => {
                        return Err("daemon shutting down".to_string());
                    }
                    Err(e) => {
                        tr.close();
                        self.serial_open.store(false, Ordering::Release);
                        return Err(format!("serial read failed on {}: {}", self.serial_path, e));
                    }
                }
            }

            resp = got;
            *self.last_bus_io.lock().unwrap() = Some(LastBusIo {
                addr: params.addr,
                rx_len: resp.len(),
                ts: Instant::now(),
            });
            if !resp.is_empty() || !retry {
                break;
            }
            if attempt + 1 == attempts {
                read_failed = true;
                self.stats.lock().unwrap().bus_errors.read_failures += 1;
            }
        }

        if !resp.is_empty() {
            let mut st = self.stats.lock().unwrap();
            st.rx_frames += 1;
            if params.mode == CheckMode::Log {
                let why = if resp.len() >= 6 {
                    proto::reply_problem(&resp, params.addr, func)
                } else {
                    Some(RejectReason::Len)
                };
                if let Some(w) = why {
                    st.bus_errors.record_reject(w);
                    all_rejects.push(w);
                }
            }
        }

        if is_motor_clear {
            self.monitor.invalidate_motor_protection(params.addr);
        }

        Ok(XferOutcome {
            frame,
            resp,
            rejects: all_rejects,
            retried,
            read_failed,
            suppressed: false,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;
    use std::io;

    struct MockTransport {
        open: bool,
        baud: u32,
        baud_history: Vec<u32>,
        per_write: VecDeque<VecDeque<Vec<u8>>>,
        pending: VecDeque<Vec<u8>>,
        writes: Vec<Vec<u8>>,
        fail_open: bool,
    }

    impl MockTransport {
        fn new(per_write: Vec<Vec<Vec<u8>>>) -> Self {
            Self {
                open: false,
                baud: 230_400,
                baud_history: Vec::new(),
                per_write: per_write.into_iter().map(VecDeque::from).collect(),
                pending: VecDeque::new(),
                writes: Vec::new(),
                fail_open: false,
            }
        }
    }

    impl BusTransport for MockTransport {
        fn ensure_open(&mut self) -> io::Result<()> {
            if self.fail_open {
                return Err(io::Error::new(io::ErrorKind::PermissionDenied, "busy"));
            }
            self.open = true;
            Ok(())
        }
        fn is_open(&self) -> bool {
            self.open
        }
        fn set_baud(&mut self, baud: u32) -> io::Result<()> {
            self.baud = baud;
            self.baud_history.push(baud);
            Ok(())
        }
        fn close(&mut self) {
            self.open = false;
        }
        fn reset_input_buffer(&mut self) -> io::Result<()> {
            self.pending.clear();
            Ok(())
        }
        fn write_all_and_drain(&mut self, data: &[u8], _stop: Option<RawFd>) -> io::Result<()> {
            self.writes.push(data.to_vec());
            self.pending = self.per_write.pop_front().unwrap_or_default();
            Ok(())
        }
        fn poll_read(
            &mut self,
            dst: &mut [u8],
            _deadline: Instant,
            _stop: Option<RawFd>,
        ) -> io::Result<PollRead> {
            if let Some(chunk) = self.pending.pop_front() {
                let n = chunk.len().min(dst.len());
                dst[..n].copy_from_slice(&chunk[..n]);
                Ok(PollRead::Data(n))
            } else {
                Ok(PollRead::Timeout)
            }
        }
    }

    fn healthy() -> Vec<u8> {
        proto::decode_hex("f7 81 0b 00 0c 00 00 00 00 00 00 00 00 fb").unwrap()
    }

    fn cfs_err8() -> Vec<u8> {
        proto::decode_hex("f7 01 07 0c 10 c4 a7 18 42 50").unwrap()
    }

    #[test]
    fn strict_skips_late_cfs_reply_and_counts_addr() {
        let tr = MockTransport::new(vec![vec![cfs_err8(), healthy()]]);
        let bus = BusController::with_transport("/dev/mock", 230400, tr, None);
        let out = bus
            .xfer(XferParams {
                addr: 0x81,
                payload: vec![0x00, 0x0c, 0x0b],
                read_len: 64,
                timeout_ms: 200,
                mode: CheckMode::Strict,
                retry: None,
                force: false,
                background: false,
            })
            .unwrap();
        assert_eq!(out.resp, healthy());
        assert_eq!(out.rejects, vec![RejectReason::Addr]);
        assert!(!out.retried);
        assert!(!out.read_failed);
        let st = bus.stats();
        assert_eq!(st.bus_errors.addr, 1);
        assert_eq!(st.tx_frames, 1);
        assert_eq!(st.rx_frames, 1);
        assert!(st.serial_open);
    }

    #[test]
    fn read_request_retried_once_and_bad_crc_counts_read_failure() {
        // Empty then healthy -> retry succeeds
        let tr = MockTransport::new(vec![vec![], vec![healthy()]]);
        let bus = BusController::with_transport("/dev/mock", 230400, tr, None);
        let out = bus
            .xfer(XferParams {
                addr: 0x81,
                payload: vec![0x00, 0x0c, 0x0b],
                read_len: 64,
                timeout_ms: 200,
                mode: CheckMode::Strict,
                retry: None,
                force: false,
                background: false,
            })
            .unwrap();
        assert_eq!(out.resp, healthy());
        assert!(out.retried);
        assert!(!out.read_failed);
        assert_eq!(bus.stats().bus_errors.retries, 1);
        assert_eq!(bus.stats().bus_errors.read_failures, 0);

        // Bad CRC on both attempts -> crc=2, retries=1, read_failures=1
        let mut bad = healthy();
        *bad.last_mut().unwrap() ^= 1;
        let tr2 = MockTransport::new(vec![vec![bad.clone()], vec![bad]]);
        let bus2 = BusController::with_transport("/dev/mock", 230400, tr2, None);
        let out2 = bus2
            .xfer(XferParams {
                addr: 0x81,
                payload: vec![0x00, 0x0c, 0x0b],
                read_len: 64,
                timeout_ms: 200,
                mode: CheckMode::Strict,
                retry: None,
                force: false,
                background: false,
            })
            .unwrap();
        assert!(out2.resp.is_empty());
        assert!(out2.retried);
        assert!(out2.read_failed);
        let st2 = bus2.stats();
        assert_eq!(st2.bus_errors.crc, 2);
        assert_eq!(st2.bus_errors.retries, 1);
        assert_eq!(st2.bus_errors.read_failures, 1);
    }

    #[test]
    fn clear_request_is_not_retried() {
        let tr = MockTransport::new(vec![vec![], vec![healthy()]]);
        let bus = BusController::with_transport("/dev/mock", 230400, tr, None);
        let out = bus
            .xfer(XferParams {
                addr: 0x81,
                payload: vec![0x00, 0x0c, 0x05],
                read_len: 64,
                timeout_ms: 50,
                mode: CheckMode::Strict,
                retry: None,
                force: false,
                background: false,
            })
            .unwrap();
        assert!(out.resp.is_empty());
        assert!(!out.retried);
        assert!(!out.read_failed);
        assert_eq!(bus.stats().tx_frames, 1);
        assert_eq!(bus.stats().bus_errors.read_failures, 0);
    }

    #[test]
    fn log_and_off_modes_match_python_semantics() {
        // Off mode takes CFS frame without counting errors
        let tr_off = MockTransport::new(vec![vec![cfs_err8(), healthy()]]);
        let bus_off = BusController::with_transport("/dev/mock", 230400, tr_off, None);
        let out_off = bus_off
            .xfer(XferParams {
                addr: 0x81,
                payload: vec![0x00, 0x0c, 0x0b],
                read_len: 64,
                timeout_ms: 200,
                mode: CheckMode::Off,
                retry: None,
                force: false,
                background: false,
            })
            .unwrap();
        assert_eq!(out_off.resp, cfs_err8());
        assert!(out_off.rejects.is_empty());
        assert_eq!(bus_off.stats().bus_errors.addr, 0);

        // Log mode takes CFS frame AND records addr error
        let tr_log = MockTransport::new(vec![vec![cfs_err8(), healthy()]]);
        let bus_log = BusController::with_transport("/dev/mock", 230400, tr_log, None);
        let out_log = bus_log
            .xfer(XferParams {
                addr: 0x81,
                payload: vec![0x00, 0x0c, 0x0b],
                read_len: 64,
                timeout_ms: 200,
                mode: CheckMode::Log,
                retry: None,
                force: false,
                background: false,
            })
            .unwrap();
        assert_eq!(out_log.resp, cfs_err8());
        assert_eq!(out_log.rejects, vec![RejectReason::Addr]);
        assert_eq!(bus_log.stats().bus_errors.addr, 1);
    }

    #[test]
    fn quiet_mode_suppresses_non_force_and_expires_by_ttl() {
        let tr = MockTransport::new(vec![vec![healthy()], vec![healthy()]]);
        let bus = BusController::with_transport("/dev/mock", 230400, tr, None);
        bus.set_quiet(true, Some(50));

        // Normal (non-force) request is suppressed without touching serial
        let suppressed = bus
            .xfer(XferParams {
                addr: 0x81,
                payload: vec![0x00, 0x0c, 0x0b],
                read_len: 64,
                timeout_ms: 200,
                mode: CheckMode::Strict,
                retry: None,
                force: false,
                background: false,
            })
            .unwrap();
        assert!(suppressed.suppressed);
        assert!(suppressed.resp.is_empty());
        assert_eq!(bus.stats().tx_frames, 0);
        assert_eq!(bus.stats().quiet_suppressed, 1);

        // Foreground force request still passes through during homing
        let forced = bus
            .xfer(XferParams {
                addr: 0x81,
                payload: vec![0x00, 0x0c, 0x0b],
                read_len: 64,
                timeout_ms: 200,
                mode: CheckMode::Strict,
                retry: None,
                force: true,
                background: false,
            })
            .unwrap();
        assert!(!forced.suppressed);
        assert_eq!(forced.resp, healthy());

        // Wait past 50ms TTL -> quiet auto-clears
        std::thread::sleep(Duration::from_millis(70));
        assert!(!bus.is_quiet().0);
        let after = bus
            .xfer(XferParams {
                addr: 0x81,
                payload: vec![0x00, 0x0c, 0x0b],
                read_len: 64,
                timeout_ms: 200,
                mode: CheckMode::Strict,
                retry: None,
                force: false,
                background: false,
            })
            .unwrap();
        assert!(!after.suppressed);
        assert_eq!(after.resp, healthy());
    }

    #[test]
    fn tensioner_address_switch_waits_turnaround_and_retries_only_reads() {
        let ver_x = proto::build_frame(0x21, &[0x00, 0x00, 0x01, 0x02, 0x03, 0x04]).unwrap();
        let ver_y = proto::build_frame(0x22, &[0x00, 0x00, 0x01, 0x02, 0x03, 0x04]).unwrap();
        let move_y = proto::build_frame(0x22, &[0x00, 0x08, 0x01, 0, 0, 0, 5]).unwrap();
        // First query to 0x21 succeeds; switch to 0x22 waits >=8ms turnaround and
        // also exercises strict read retry on an empty first response; move (0x08)
        // must never auto-retry.
        let tr = MockTransport::new(vec![
            vec![ver_x.clone()],
            vec![],
            vec![ver_y.clone()],
            vec![],
            vec![move_y],
        ]);
        let bus = BusController::with_transport("/dev/mock", 230400, tr, None);

        let out_x = bus
            .xfer(XferParams {
                addr: 0x21,
                payload: vec![0x00, 0x00],
                read_len: 64,
                timeout_ms: 50,
                mode: CheckMode::Strict,
                retry: None,
                force: false,
                background: false,
            })
            .unwrap();
        assert_eq!(out_x.resp, ver_x);

        let t0 = Instant::now();
        let out_y = bus
            .xfer(XferParams {
                addr: 0x22,
                payload: vec![0x00, 0x00],
                read_len: 64,
                timeout_ms: 50,
                mode: CheckMode::Strict,
                retry: None,
                force: false,
                background: false,
            })
            .unwrap();
        assert!(
            t0.elapsed() >= Duration::from_millis(proto::TENSIONER_TURNAROUND_MS - 1),
            "expected >= {}ms turnaround gap on 0x21->0x22 switch, got {:?}",
            proto::TENSIONER_TURNAROUND_MS,
            t0.elapsed()
        );
        assert!(out_y.retried);
        assert_eq!(out_y.resp, ver_y);

        // FUNC_MOVE (0x08) is non-idempotent and must NOT auto-retry
        let out_move = bus
            .xfer(XferParams {
                addr: 0x22,
                payload: vec![0x00, 0x08, 0x01, 0, 0, 0, 5],
                read_len: 64,
                timeout_ms: 50,
                mode: CheckMode::Strict,
                retry: None,
                force: false,
                background: false,
            })
            .unwrap();
        assert!(!out_move.retried);
        assert!(out_move.resp.is_empty());
    }

    #[test]
    fn large_167b_motor_snapshot_enforces_dma_idle_settle_before_next_tx() {
        let mut snap_payload = vec![0x00, proto::FUNC_POS_DATA, 10];
        snap_payload.extend_from_slice(&[0u8; 160]);
        let snap_81 = proto::build_frame(0x81, &snap_payload).unwrap();
        assert_eq!(snap_81.len(), 167);
        let vbus_82 = proto::build_frame(0x82, &[0x00, proto::FUNC_GET, 0, 0, 0xc4, 0x41]).unwrap();

        let tr = MockTransport::new(vec![vec![snap_81.clone()], vec![vbus_82.clone()]]);
        let bus = BusController::with_transport("/dev/mock", 230400, tr, None);

        let out1 = bus
            .xfer(XferParams {
                addr: 0x81,
                payload: vec![0x00, proto::FUNC_POS_DATA],
                read_len: 400,
                timeout_ms: 50,
                mode: CheckMode::Strict,
                retry: None,
                force: false,
                background: false,
            })
            .unwrap();
        assert_eq!(out1.resp.len(), 167);

        let t0 = Instant::now();
        let out2 = bus
            .xfer(XferParams {
                addr: 0x82,
                payload: vec![0x00, proto::FUNC_GET, proto::GET_VBUS],
                read_len: 64,
                timeout_ms: 50,
                mode: CheckMode::Strict,
                retry: None,
                force: false,
                background: false,
            })
            .unwrap();
        assert!(
            t0.elapsed() >= Duration::from_millis(proto::MOTOR_LARGE_REPLY_SETTLE_MS - 1),
            "expected >= {}ms DMA settle gap after 166B reply, got {:?}",
            proto::MOTOR_LARGE_REPLY_SETTLE_MS,
            t0.elapsed()
        );
        assert_eq!(out2.resp, vbus_82);
    }

    #[test]
    fn set_bus_baud_promotes_verifies_skips_legacy_sleeps_and_demotes_on_close() {
        let tag_81 = proto::build_frame(0x81, &[0x00, proto::FUNC_VERSION, b'k', b'2', b'f', b'o', b'c', b'_', b'0', b'3']).unwrap();
        let tag_21 = proto::build_frame(0x21, &[0x00, proto::FUNC_VERSION, b'k', b'2', b'b', b'0', b'_', b'0', b'2', b'3']).unwrap();
        let ver_x = proto::build_frame(0x21, &[0x00, 0x00, 0x01, 0x02, 0x4B, 0x02]).unwrap();
        let ver_y = proto::build_frame(0x22, &[0x00, 0x00, 0x01, 0x02, 0x4B, 0x02]).unwrap();

        // Sequence:
        // 1) discovery probe 0x81, 0x21
        // 2) broadcast 0xFF 0x0D (no reply)
        // 3) verify probe 0x81, 0x21 at 625k
        // 4) rapid 0x21 -> 0x22 xfer (must skip legacy 8 ms turnaround when fast_open_source_bus=true!)
        let tr = MockTransport::new(vec![
            vec![tag_81.clone()],
            vec![tag_21.clone()],
            vec![],
            vec![tag_81],
            vec![tag_21],
            vec![ver_x.clone()],
            vec![ver_y.clone()],
            vec![], // close_serial demote broadcast
        ]);
        let bus = BusController::with_transport("/dev/mock", 230_400, tr, None);
        let out = bus.set_bus_baud(625_000, &[0x81, 0x21], false).unwrap();
        assert!(out.ok);
        assert_eq!(out.baud, 625_000);
        assert_eq!(out.previous_baud, 230_400);
        assert!(out.fast_open_source_bus);
        assert_eq!(out.verified_addrs, vec!["0x81:k2foc_03", "0x21:k2b0_023"]);
        assert_eq!(bus.active_baud(), 625_000);
        assert!(bus.is_fast_open_source_bus());

        let _ = bus
            .xfer(XferParams {
                addr: 0x21,
                payload: vec![0x00, 0x00],
                read_len: 64,
                timeout_ms: 50,
                mode: CheckMode::Strict,
                retry: None,
                force: false,
                background: false,
            })
            .unwrap();
        let t0 = Instant::now();
        let out_y = bus
            .xfer(XferParams {
                addr: 0x22,
                payload: vec![0x00, 0x00],
                read_len: 64,
                timeout_ms: 50,
                mode: CheckMode::Strict,
                retry: None,
                force: false,
                background: false,
            })
            .unwrap();
        assert_eq!(out_y.resp, ver_y);
        assert!(
            t0.elapsed() < Duration::from_millis(proto::TENSIONER_TURNAROUND_MS),
            "fast_open_source_bus must retire legacy 8 ms belt turnaround wait, took {:?}",
            t0.elapsed()
        );

        bus.close_serial();
        assert_eq!(bus.active_baud(), 230_400);
        assert!(!bus.is_fast_open_source_bus());
    }

    #[test]
    fn set_bus_baud_refuses_stock_firmware_and_rolls_back_on_verify_failure() {
        // 1. Refuse stock firmware node (`mot2_002_081`) unless force=true
        let stock_81 = proto::build_frame(
            0x81,
            &[0x00, proto::FUNC_VERSION, b'm', b'o', b't', b'2', b'_', b'0', b'0', b'2'],
        )
        .unwrap();
        let tr_stock = MockTransport::new(vec![vec![stock_81]]);
        let bus_stock = BusController::with_transport("/dev/mock", 230_400, tr_stock, None);
        let err = bus_stock.set_bus_baud(625_000, &[0x81], false).unwrap_err();
        assert!(err.contains("non-open-source"), "unexpected err: {err}");
        assert_eq!(bus_stock.active_baud(), 230_400);

        // 2. Roll back automatically to 230,400 if a node stops replying after baud switch!
        let oss_81 = proto::build_frame(
            0x81,
            &[0x00, proto::FUNC_VERSION, b'k', b'2', b'f', b'o', b'c', b'_', b'0', b'3'],
        )
        .unwrap();
        let tr_fail = MockTransport::new(vec![
            vec![oss_81], // discovery OK at 230.4k
            vec![],       // broadcast 1.25M
            vec![],       // verify at 1.25M FAILS!
            vec![],       // rollback broadcast 230.4k
        ]);
        let bus_fail = BusController::with_transport("/dev/mock", 230_400, tr_fail, None);
        let err_fail = bus_fail.set_bus_baud(1_250_000, &[0x81], false).unwrap_err();
        assert_eq!(bus_fail.active_baud(), 230_400);
        assert!(err_fail.contains("rolled back"), "unexpected err: {err_fail}");
    }
}
