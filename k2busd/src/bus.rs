//! Core RS485 bus state machine: serialized half-duplex `xfer`, strict/log/off
//! validation, retry logic, error statistics, and homing quiet-mode guard.

use std::os::fd::RawFd;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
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
    pub serial_open: bool,
    pub quiet: bool,
    pub quiet_remaining_ms: u64,
    pub tx_frames: u64,
    pub rx_frames: u64,
    pub quiet_suppressed: u64,
    pub bus_errors: BusErrors,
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
    baud: u32,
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
            baud,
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
        tr.close();
        self.serial_open.store(false, Ordering::Release);
    }

    pub fn stats(&self) -> BusStatsSnapshot {
        let (quiet, rem) = self.is_quiet();
        let st = self.stats.lock().unwrap().clone();
        BusStatsSnapshot {
            version: VERSION.to_string(),
            serial: self.serial_path.clone(),
            baud: self.baud,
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

        // Enforce RS485 bus-idle turnaround windows while holding the transport mutex:
        // 1. After any `>= 100`-byte motor reply (`0x15`/`0x16` 166-byte snapshots),
        //    every listening motor's 100-byte non-circular `DMA1_Channel3` has hit
        //    `CNTR == 0` / `USART_FLAG_ORE` and needs >=6 ms of bus idle so its main
        //    loop (`0xbe64`) observes `USART_FLAG_IDLE` and reloads `DMA1_Channel3`.
        // 2. K2 Plus belt tensioners (`0x21`/`0x22`) require >=8 ms of bus idle after
        //    hearing another address before resetting their UART RX frame parser.
        let turnaround_wait = {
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
            if let Err(e) = tr.write_all_and_drain(&frame, self.stop_fd) {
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
        per_write: VecDeque<VecDeque<Vec<u8>>>,
        pending: VecDeque<Vec<u8>>,
        writes: Vec<Vec<u8>>,
        fail_open: bool,
    }

    impl MockTransport {
        fn new(per_write: Vec<Vec<Vec<u8>>>) -> Self {
            Self {
                open: false,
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
}
