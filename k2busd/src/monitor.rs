//! Background RS485 monitor & RAM cache (`CPU0`) for motor protection status,
//! motor MCU temperatures, and recurring CFS measuring queries.
//!
//! Design invariants:
//! - Disabled (`enabled: false`) on daemon startup until configured over the
//!   Unix socket (`{"op": "configure_monitor", ...}`), so diagnostic sessions
//!   and unit tests never see unexpected bus traffic.
//! - Never transmits while `BusController::is_quiet().0` is active (stall
//!   homing) or within the configurable post-CFS-actuation grace window.
//! - Acquires the serial `transport` mutex for at most **one single RS485
//!   frame** at a time (`background: true`), yielding immediately whenever a
//!   foreground Klipper `xfer` is active or waiting.
//! - `get_monitor` reads an in-memory `Mutex` snapshot that is never held
//!   across serial I/O, answering in `< 0.1 ms` with zero bus wait.

use std::collections::{BTreeMap, HashSet, VecDeque};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

use crate::arc_swap::ArcSwap;
use crate::bus::{BusController, CheckMode, XferParams, MAX_TIMEOUT_MS};
use crate::proto;
use crate::serial::BusTransport;

pub const DEFAULT_CFS_ADDR: u8 = 1;
pub const DEFAULT_CFS_GRACE_MS: u64 = 5_000;
pub const DEFAULT_FAULT_TIMEOUT_MS: u64 = 200;
pub const DEFAULT_TEMP_TIMEOUT_MS: u64 = 100;
pub const DEFAULT_CFS_TIMEOUT_MS: u64 = 200;

const MAX_MONITOR_MOTORS: usize = 16;
const MAX_MONITOR_CFS_CMDS: usize = 16;
const MAX_CFS_SLOT_EVENTS: usize = 16;
const CFS_EVENT_DRAIN_LIMIT: usize = 4;
const CFS_STATUS_SLOT_EVENT: u8 = 0x30;
const IDLE_WAIT_CAP: Duration = Duration::from_millis(500);
const FOREGROUND_YIELD_WAIT: Duration = Duration::from_millis(5);

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct MonitorMotorSpec {
    pub name: String,
    pub addr: u8,
}

#[derive(Debug, Clone, Default, Deserialize)]
pub struct MonitorConfigPatch {
    #[serde(default)]
    pub enabled: Option<bool>,
    #[serde(default)]
    pub motors: Option<Vec<MonitorMotorSpec>>,
    #[serde(default)]
    pub fault_interval_ms: Option<u64>,
    #[serde(default)]
    pub temp_interval_ms: Option<u64>,
    #[serde(default)]
    pub cfs_addr: Option<u8>,
    #[serde(default)]
    pub cfs_interval_ms: Option<u64>,
    #[serde(default)]
    pub cfs_cmds: Option<Vec<String>>,
    #[serde(default)]
    pub cfs_grace_ms: Option<u64>,
    #[serde(default)]
    pub cfs_suppress_ms: Option<u64>,
    #[serde(default)]
    pub poll_timeout_ms: Option<u64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ConfigureMonitorAck {
    pub ok: bool,
    pub enabled: bool,
    pub seq: u64,
    pub motors: Vec<MonitorMotorSpec>,
    pub fault_interval_ms: u64,
    pub temp_interval_ms: u64,
    pub cfs_addr: u8,
    pub cfs_interval_ms: u64,
    pub cfs_cmds: Vec<String>,
    pub cfs_grace_ms: u64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MotorProtectionSnapshot {
    pub seq: u64,
    pub raw: String,
    pub age_ms: u64,
    pub status: u8,
    pub stalled: bool,
    pub faulted: bool,
    pub warned: bool,
    pub unknown: u8,
    pub error_code: u32,
    pub warning_code: u32,
    pub errors: Vec<String>,
    pub warnings: Vec<String>,
    pub has_error: bool,
    pub active: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MotorTempSnapshot {
    pub seq: u64,
    pub temp_c: f32,
    pub raw: String,
    pub age_ms: u64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MotorMonitorSnapshot {
    pub addr: u8,
    pub protection: Option<MotorProtectionSnapshot>,
    pub protection_failures: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub protection_attempt_age_ms: Option<u64>,
    pub temp: Option<MotorTempSnapshot>,
    pub temp_failures: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub temp_attempt_age_ms: Option<u64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CfsCmdSnapshot {
    pub seq: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub raw: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub age_ms: Option<u64>,
    pub consecutive_failures: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub attempt_age_ms: Option<u64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CfsSlotEventSnapshot {
    pub seq: u64,
    pub raw: String,
    pub age_ms: u64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CfsMonitorSnapshot {
    pub addr: u8,
    pub cmds_configured: Vec<String>,
    pub replies: BTreeMap<String, String>,
    pub cmds: BTreeMap<String, CfsCmdSnapshot>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub age_ms: Option<u64>,
    pub consecutive_failures: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub attempt_age_ms: Option<u64>,
    pub slot_events: Vec<CfsSlotEventSnapshot>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MonitorSnapshot {
    pub ok: bool,
    pub enabled: bool,
    pub seq: u64,
    pub quiet: bool,
    pub cfs_grace_active: bool,
    pub fault_interval_ms: u64,
    pub temp_interval_ms: u64,
    pub cfs_interval_ms: u64,
    pub motors: BTreeMap<String, MotorMonitorSnapshot>,
    pub cfs: CfsMonitorSnapshot,
}

#[derive(Debug, Clone)]
struct CfsCmdSpec {
    hex: String,
    payload: Vec<u8>,
}

#[derive(Debug, Clone)]
struct MonitorConfig {
    enabled: bool,
    motors: Vec<MonitorMotorSpec>,
    fault_interval_ms: u64,
    temp_interval_ms: u64,
    cfs_addr: u8,
    cfs_interval_ms: u64,
    cfs_cmds: Vec<CfsCmdSpec>,
    cfs_grace_ms: u64,
    poll_timeout_ms: Option<u64>,
}

impl Default for MonitorConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            motors: Vec::new(),
            fault_interval_ms: 0,
            temp_interval_ms: 0,
            cfs_addr: DEFAULT_CFS_ADDR,
            cfs_interval_ms: 0,
            cfs_cmds: Vec::new(),
            cfs_grace_ms: DEFAULT_CFS_GRACE_MS,
            poll_timeout_ms: None,
        }
    }
}

#[derive(Debug, Clone)]
struct StoredProtection {
    seq: u64,
    raw: String,
    captured_at: Instant,
    detail: proto::ProtectionDetail,
}

#[derive(Debug, Clone)]
struct StoredTemp {
    seq: u64,
    temp_c: f32,
    raw: String,
    captured_at: Instant,
}

#[derive(Debug, Clone)]
struct MotorRuntimeState {
    addr: u8,
    last_fault_poll: Option<Instant>,
    last_fault_attempt: Option<Instant>,
    protection: Option<StoredProtection>,
    protection_failures: u64,
    last_temp_poll: Option<Instant>,
    last_temp_attempt: Option<Instant>,
    temp: Option<StoredTemp>,
    temp_failures: u64,
}

impl MotorRuntimeState {
    fn new(addr: u8) -> Self {
        Self {
            addr,
            last_fault_poll: None,
            last_fault_attempt: None,
            protection: None,
            protection_failures: 0,
            last_temp_poll: None,
            last_temp_attempt: None,
            temp: None,
            temp_failures: 0,
        }
    }
}

#[derive(Debug, Clone)]
struct StoredCfsReply {
    seq: u64,
    raw: String,
    captured_at: Instant,
}

#[derive(Debug, Clone, Default)]
struct CfsCmdRuntimeState {
    last_poll: Option<Instant>,
    last_attempt: Option<Instant>,
    reply: Option<StoredCfsReply>,
    consecutive_failures: u64,
    drain_remaining: usize,
}

#[derive(Debug, Clone)]
struct StoredCfsSlotEvent {
    seq: u64,
    raw: String,
    captured_at: Instant,
}

#[derive(Debug, Clone, Default)]
struct MonitorInner {
    cfg: MonitorConfig,
    seq: u64,
    motors: BTreeMap<String, MotorRuntimeState>,
    cfs_cmds: BTreeMap<String, CfsCmdRuntimeState>,
    cfs_last_reply_at: Option<Instant>,
    cfs_last_attempt_at: Option<Instant>,
    cfs_consecutive_failures: u64,
    cfs_slot_events: VecDeque<StoredCfsSlotEvent>,
    last_cfs_actuation: Option<Instant>,
    cfs_suppress_until: Option<Instant>,
}

impl MonitorInner {
    fn cfs_grace_deadline(&self) -> Option<Instant> {
        let auto_dl = if self.cfg.cfs_grace_ms > 0 {
            self.last_cfs_actuation
                .map(|t| t + Duration::from_millis(self.cfg.cfs_grace_ms))
        } else {
            None
        };
        match (auto_dl, self.cfs_suppress_until) {
            (Some(a), Some(b)) => Some(a.max(b)),
            (Some(a), None) => Some(a),
            (None, Some(b)) => Some(b),
            (None, None) => None,
        }
    }

    fn cfs_grace_remaining(&self, now: Instant) -> Option<Duration> {
        self.cfs_grace_deadline()
            .and_then(|dl| if dl > now { Some(dl - now) } else { None })
    }
}

#[derive(Debug, Clone)]
enum PollTask {
    MotorFault {
        name: String,
        addr: u8,
        timeout_ms: u64,
    },
    MotorTemp {
        name: String,
        addr: u8,
        timeout_ms: u64,
    },
    CfsCmd {
        addr: u8,
        cmd_hex: String,
        payload: Vec<u8>,
        timeout_ms: u64,
    },
}

enum NextStep {
    WaitIndefinite,
    WaitFor(Duration),
    Run(PollTask),
}

pub struct MonitorController {
    inner: Mutex<MonitorInner>,
    published: ArcSwap<MonitorInner>,
    wake: Condvar,
}

impl Default for MonitorController {
    fn default() -> Self {
        Self::new()
    }
}

impl MonitorController {
    pub fn new() -> Self {
        let init = MonitorInner::default();
        Self {
            published: ArcSwap::from_pointee(init.clone()),
            inner: Mutex::new(init),
            wake: Condvar::new(),
        }
    }

    #[inline]
    fn publish_locked(&self, inner: &MonitorInner) {
        self.published.store(Arc::new(inner.clone()));
    }

    pub fn notify(&self) {
        self.wake.notify_all();
    }

    pub fn configure(&self, patch: MonitorConfigPatch) -> Result<ConfigureMonitorAck, String> {
        let now = Instant::now();
        let mut guard = self.inner.lock().unwrap();

        let next_motors = if let Some(raw_motors) = patch.motors {
            if raw_motors.len() > MAX_MONITOR_MOTORS {
                return Err(format!(
                    "too many monitor motors ({}, max {})",
                    raw_motors.len(),
                    MAX_MONITOR_MOTORS
                ));
            }
            let mut seen = HashSet::with_capacity(raw_motors.len());
            let mut cleaned = Vec::with_capacity(raw_motors.len());
            for m in raw_motors {
                let name = m.name.trim().to_ascii_lowercase();
                if name.is_empty() {
                    return Err("monitor motor name must not be empty".to_string());
                }
                if !proto::is_motor_addr(m.addr) {
                    return Err(format!(
                        "monitor motor {name:?} address 0x{:02x} is outside 0x81..=0x8f",
                        m.addr
                    ));
                }
                if !seen.insert(name.clone()) {
                    return Err(format!("duplicate monitor motor name {name:?}"));
                }
                cleaned.push(MonitorMotorSpec { name, addr: m.addr });
            }
            Some(cleaned)
        } else {
            None
        };

        if let Some(ms) = patch.fault_interval_ms {
            if ms > MAX_TIMEOUT_MS {
                return Err(format!(
                    "fault_interval_ms {} out of range (0..={})",
                    ms, MAX_TIMEOUT_MS
                ));
            }
        }
        if let Some(ms) = patch.temp_interval_ms {
            if ms > MAX_TIMEOUT_MS {
                return Err(format!(
                    "temp_interval_ms {} out of range (0..={})",
                    ms, MAX_TIMEOUT_MS
                ));
            }
        }
        if let Some(ms) = patch.cfs_interval_ms {
            if ms > MAX_TIMEOUT_MS {
                return Err(format!(
                    "cfs_interval_ms {} out of range (0..={})",
                    ms, MAX_TIMEOUT_MS
                ));
            }
        }
        if let Some(ms) = patch.cfs_grace_ms {
            if ms > MAX_TIMEOUT_MS {
                return Err(format!(
                    "cfs_grace_ms {} out of range (0..={})",
                    ms, MAX_TIMEOUT_MS
                ));
            }
        }
        if let Some(ms) = patch.poll_timeout_ms {
            if ms == 0 || ms > MAX_TIMEOUT_MS {
                return Err(format!(
                    "poll_timeout_ms {} out of range (1..={})",
                    ms, MAX_TIMEOUT_MS
                ));
            }
        }

        let effective_cfs_addr = match patch.cfs_addr {
            Some(addr) => {
                if addr > 0x7F {
                    return Err(format!(
                        "cfs_addr 0x{addr:02x} out of range (expected 0 or 1..=127)"
                    ));
                }
                addr
            }
            None => guard.cfg.cfs_addr,
        };

        let next_cfs_cmds = if let Some(raw_cmds) = patch.cfs_cmds {
            if raw_cmds.len() > MAX_MONITOR_CFS_CMDS {
                return Err(format!(
                    "too many cfs_cmds ({}, max {})",
                    raw_cmds.len(),
                    MAX_MONITOR_CFS_CMDS
                ));
            }
            let mut seen = HashSet::with_capacity(raw_cmds.len());
            let mut cleaned = Vec::with_capacity(raw_cmds.len());
            for raw in raw_cmds {
                let bytes = proto::decode_hex(&raw)
                    .map_err(|e| format!("invalid cfs_cmds hex {raw:?}: {e}"))?;
                if bytes.is_empty() || bytes.len() > 254 {
                    return Err(format!(
                        "cfs_cmds payload {raw:?} invalid length ({} bytes)",
                        bytes.len()
                    ));
                }
                proto::validate_motor_tx_safety(effective_cfs_addr, &bytes)?;
                let hex = proto::encode_hex(&bytes);
                if seen.insert(hex.clone()) {
                    cleaned.push(CfsCmdSpec {
                        hex,
                        payload: bytes,
                    });
                }
            }
            Some(cleaned)
        } else {
            None
        };

        // Validation passed; commit updates atomically.
        if let Some(en) = patch.enabled {
            guard.cfg.enabled = en;
        }
        if let Some(motors) = next_motors {
            let keep: HashSet<String> = motors.iter().map(|m| m.name.clone()).collect();
            guard.motors.retain(|k, _| keep.contains(k));
            for m in &motors {
                match guard.motors.get_mut(&m.name) {
                    Some(st) if st.addr == m.addr => {}
                    _ => {
                        guard
                            .motors
                            .insert(m.name.clone(), MotorRuntimeState::new(m.addr));
                    }
                }
            }
            guard.cfg.motors = motors;
        }
        if let Some(ms) = patch.fault_interval_ms {
            guard.cfg.fault_interval_ms = ms;
        }
        if let Some(ms) = patch.temp_interval_ms {
            guard.cfg.temp_interval_ms = ms;
        }
        if patch.cfs_addr.is_some() && guard.cfg.cfs_addr != effective_cfs_addr {
            guard.cfg.cfs_addr = effective_cfs_addr;
            guard.cfs_cmds.clear();
            guard.cfs_last_reply_at = None;
            guard.cfs_last_attempt_at = None;
            guard.cfs_consecutive_failures = 0;
        }
        if let Some(ms) = patch.cfs_interval_ms {
            guard.cfg.cfs_interval_ms = ms;
        }
        if let Some(cmds) = next_cfs_cmds {
            let keep: HashSet<String> = cmds.iter().map(|c| c.hex.clone()).collect();
            guard.cfs_cmds.retain(|k, _| keep.contains(k));
            for c in &cmds {
                guard.cfs_cmds.entry(c.hex.clone()).or_default();
            }
            guard.cfg.cfs_cmds = cmds;
        }
        if let Some(ms) = patch.cfs_grace_ms {
            guard.cfg.cfs_grace_ms = ms;
        }
        if let Some(ms) = patch.cfs_suppress_ms {
            if ms == 0 {
                guard.cfs_suppress_until = None;
                guard.last_cfs_actuation = None;
            } else {
                let dl = now + Duration::from_millis(ms.min(MAX_TIMEOUT_MS));
                guard.cfs_suppress_until =
                    Some(guard.cfs_suppress_until.map_or(dl, |cur| cur.max(dl)));
            }
        }
        if let Some(ms) = patch.poll_timeout_ms {
            guard.cfg.poll_timeout_ms = Some(ms);
        }

        let ack = ConfigureMonitorAck {
            ok: true,
            enabled: guard.cfg.enabled,
            seq: guard.seq,
            motors: guard.cfg.motors.clone(),
            fault_interval_ms: guard.cfg.fault_interval_ms,
            temp_interval_ms: guard.cfg.temp_interval_ms,
            cfs_addr: guard.cfg.cfs_addr,
            cfs_interval_ms: guard.cfg.cfs_interval_ms,
            cfs_cmds: guard.cfg.cfs_cmds.iter().map(|c| c.hex.clone()).collect(),
            cfs_grace_ms: guard.cfg.cfs_grace_ms,
        };
        self.publish_locked(&guard);
        drop(guard);
        self.wake.notify_all();
        Ok(ack)
    }

    /// Build a fresh `MonitorSnapshot` with exact `Instant::now()` ages from the wait-free
    /// `ArcSwap<MonitorInner>` snapshot (never acquires `self.inner` mutex).
    pub fn snapshot(&self, quiet: bool) -> MonitorSnapshot {
        let now = Instant::now();
        let guard = self.published.load();
        let cfs_grace_active = guard.cfs_grace_remaining(now).is_some();

        let mut motors = BTreeMap::new();
        for spec in &guard.cfg.motors {
            if let Some(st) = guard.motors.get(&spec.name) {
                let protection = st.protection.as_ref().map(|p| {
                    let unknown = p.detail.status & !0x07;
                    let active = p.detail.error_code != 0 || p.detail.warning_code != 0;
                    MotorProtectionSnapshot {
                        seq: p.seq,
                        raw: p.raw.clone(),
                        age_ms: age_ms(now, p.captured_at),
                        status: p.detail.status,
                        stalled: p.detail.stalled,
                        faulted: p.detail.faulted,
                        warned: p.detail.warned,
                        unknown,
                        error_code: p.detail.error_code,
                        warning_code: p.detail.warning_code,
                        errors: p.detail.errors.clone(),
                        warnings: p.detail.warnings.clone(),
                        has_error: p.detail.has_error,
                        active,
                    }
                });
                let temp = st.temp.as_ref().map(|t| MotorTempSnapshot {
                    seq: t.seq,
                    temp_c: t.temp_c,
                    raw: t.raw.clone(),
                    age_ms: age_ms(now, t.captured_at),
                });
                motors.insert(
                    spec.name.clone(),
                    MotorMonitorSnapshot {
                        addr: st.addr,
                        protection,
                        protection_failures: st.protection_failures,
                        protection_attempt_age_ms: st.last_fault_attempt.map(|t| age_ms(now, t)),
                        temp,
                        temp_failures: st.temp_failures,
                        temp_attempt_age_ms: st.last_temp_attempt.map(|t| age_ms(now, t)),
                    },
                );
            }
        }

        let mut replies = BTreeMap::new();
        let mut cmds = BTreeMap::new();
        for spec in &guard.cfg.cfs_cmds {
            let st = guard.cfs_cmds.get(&spec.hex);
            if let Some(st) = st {
                if let Some(rep) = &st.reply {
                    replies.insert(spec.hex.clone(), rep.raw.clone());
                }
                cmds.insert(
                    spec.hex.clone(),
                    CfsCmdSnapshot {
                        seq: st.reply.as_ref().map_or(0, |r| r.seq),
                        raw: st.reply.as_ref().map(|r| r.raw.clone()),
                        age_ms: st.reply.as_ref().map(|r| age_ms(now, r.captured_at)),
                        consecutive_failures: st.consecutive_failures,
                        attempt_age_ms: st.last_attempt.map(|t| age_ms(now, t)),
                    },
                );
            }
        }

        let slot_events = guard
            .cfs_slot_events
            .iter()
            .map(|ev| CfsSlotEventSnapshot {
                seq: ev.seq,
                raw: ev.raw.clone(),
                age_ms: age_ms(now, ev.captured_at),
            })
            .collect();

        MonitorSnapshot {
            ok: true,
            enabled: guard.cfg.enabled,
            seq: guard.seq,
            quiet,
            cfs_grace_active,
            fault_interval_ms: guard.cfg.fault_interval_ms,
            temp_interval_ms: guard.cfg.temp_interval_ms,
            cfs_interval_ms: guard.cfg.cfs_interval_ms,
            motors,
            cfs: CfsMonitorSnapshot {
                addr: guard.cfg.cfs_addr,
                cmds_configured: guard.cfg.cfs_cmds.iter().map(|c| c.hex.clone()).collect(),
                replies,
                cmds,
                age_ms: guard.cfs_last_reply_at.map(|t| age_ms(now, t)),
                consecutive_failures: guard.cfs_consecutive_failures,
                attempt_age_ms: guard.cfs_last_attempt_at.map(|t| age_ms(now, t)),
                slot_events,
            },
        }
    }

    /// Stamp a CFS actuation so background polling backs off for `cfs_grace_ms`.
    pub fn note_cfs_actuation(&self) {
        let mut guard = self.inner.lock().unwrap();
        guard.last_cfs_actuation = Some(Instant::now());
        self.publish_locked(&guard);
    }

    /// Whether a foreground `xfer` should trigger the post-CFS-actuation grace window.
    pub fn is_foreground_cfs_actuation(&self, addr: u8, payload: &[u8]) -> bool {
        if payload.len() < 2 {
            return false;
        }
        // Broadcast CFS auto-address / loader start commands
        if addr == 0xFE && payload[0] == 0x00 && (payload[1] == 0xA0 || payload[1] == 0xA1) {
            return true;
        }
        if addr == 0xFF && payload == [0x00, 0x0B, 0x01] {
            return true;
        }
        let guard = self.published.load();
        let cfs_addr = guard.cfg.cfs_addr;
        if cfs_addr == 0 || addr != cfs_addr {
            return false;
        }
        if guard.cfg.cfs_cmds.iter().any(|c| c.payload == payload) {
            return false;
        }
        !is_known_readonly_cfs_query(payload)
    }

    /// Invalidate cached protection status after a foreground `CLEAR_ERRORS` (`00 0c 05`)
    /// so Klipper never reads a stale pre-clear fault from the cache.
    pub fn invalidate_motor_protection(&self, addr: u8) {
        let mut guard = self.inner.lock().unwrap();
        let mut touched = false;
        for st in guard.motors.values_mut() {
            if addr == 0xFF || st.addr == addr {
                st.protection = None;
                st.last_fault_poll = None;
                st.last_fault_attempt = None;
                st.protection_failures = 0;
                touched = true;
            }
        }
        if touched {
            guard.seq += 1;
            self.publish_locked(&guard);
            drop(guard);
            self.wake.notify_all();
        }
    }

    fn select_next_step(&self, now: Instant) -> NextStep {
        let guard = self.inner.lock().unwrap();
        if !guard.cfg.enabled {
            return NextStep::WaitIndefinite;
        }
        if let Some(rem) = guard.cfs_grace_remaining(now) {
            return NextStep::WaitFor(rem.min(IDLE_WAIT_CAP));
        }

        // Priority 0: any in-progress CFS slot-event drain on ff0a
        if guard.cfg.cfs_interval_ms > 0 && guard.cfg.cfs_addr > 0 {
            for spec in &guard.cfg.cfs_cmds {
                if let Some(st) = guard.cfs_cmds.get(&spec.hex) {
                    if st.drain_remaining > 0 {
                        let timeout_ms = guard
                            .cfg
                            .poll_timeout_ms
                            .unwrap_or(DEFAULT_CFS_TIMEOUT_MS);
                        return NextStep::Run(PollTask::CfsCmd {
                            addr: guard.cfg.cfs_addr,
                            cmd_hex: spec.hex.clone(),
                            payload: spec.payload.clone(),
                            timeout_ms,
                        });
                    }
                }
            }
        }

        let mut best: Option<(Instant, u8, PollTask)> = None;
        let mut consider = |due: Instant, prio: u8, task: PollTask| {
            let replace = match &best {
                None => true,
                Some((best_due, best_prio, _)) => {
                    if due <= now && *best_due <= now {
                        prio < *best_prio || (prio == *best_prio && due < *best_due)
                    } else {
                        due < *best_due || (due == *best_due && prio < *best_prio)
                    }
                }
            };
            if replace {
                best = Some((due, prio, task));
            }
        };

        if guard.cfg.fault_interval_ms > 0 {
            let iv = Duration::from_millis(guard.cfg.fault_interval_ms);
            let timeout_ms = guard
                .cfg
                .poll_timeout_ms
                .unwrap_or(DEFAULT_FAULT_TIMEOUT_MS);
            for spec in &guard.cfg.motors {
                if let Some(st) = guard.motors.get(&spec.name) {
                    let due = st.last_fault_poll.map_or(now, |t| t + iv);
                    consider(
                        due,
                        0,
                        PollTask::MotorFault {
                            name: spec.name.clone(),
                            addr: st.addr,
                            timeout_ms,
                        },
                    );
                }
            }
        }

        if guard.cfg.cfs_interval_ms > 0 && guard.cfg.cfs_addr > 0 {
            let iv = Duration::from_millis(guard.cfg.cfs_interval_ms);
            let timeout_ms = guard
                .cfg
                .poll_timeout_ms
                .unwrap_or(DEFAULT_CFS_TIMEOUT_MS);
            for spec in &guard.cfg.cfs_cmds {
                let last = guard
                    .cfs_cmds
                    .get(&spec.hex)
                    .and_then(|st| st.last_poll);
                let due = last.map_or(now, |t| t + iv);
                consider(
                    due,
                    1,
                    PollTask::CfsCmd {
                        addr: guard.cfg.cfs_addr,
                        cmd_hex: spec.hex.clone(),
                        payload: spec.payload.clone(),
                        timeout_ms,
                    },
                );
            }
        }

        if guard.cfg.temp_interval_ms > 0 {
            let iv = Duration::from_millis(guard.cfg.temp_interval_ms);
            let timeout_ms = guard
                .cfg
                .poll_timeout_ms
                .unwrap_or(DEFAULT_TEMP_TIMEOUT_MS);
            for spec in &guard.cfg.motors {
                if let Some(st) = guard.motors.get(&spec.name) {
                    let due = st.last_temp_poll.map_or(now, |t| t + iv);
                    consider(
                        due,
                        2,
                        PollTask::MotorTemp {
                            name: spec.name.clone(),
                            addr: st.addr,
                            timeout_ms,
                        },
                    );
                }
            }
        }

        match best {
            None => NextStep::WaitIndefinite,
            Some((due, _, task)) if due <= now => NextStep::Run(task),
            Some((due, _, _)) => NextStep::WaitFor((due - now).min(IDLE_WAIT_CAP)),
        }
    }

    /// Execute at most **one single due RS485 poll frame** if not quiet, not in
    /// CFS grace, and no foreground request is active. Returns `true` if a frame
    /// was attempted on the bus.
    pub fn poll_one<T: BusTransport>(&self, bus: &BusController<T>) -> bool {
        if bus.is_quiet().0 || bus.foreground_active() > 0 {
            return false;
        }
        let now = Instant::now();
        let NextStep::Run(task) = self.select_next_step(now) else {
            return false;
        };
        self.execute_single_task(bus, task)
    }

    fn execute_single_task<T: BusTransport>(
        &self,
        bus: &BusController<T>,
        task: PollTask,
    ) -> bool {
        match task {
            PollTask::MotorFault {
                name,
                addr,
                timeout_ms,
            } => {
                let res = bus.xfer(XferParams {
                    addr,
                    payload: vec![0x00, proto::FUNC_PROTECTION, 0x0B],
                    read_len: 64,
                    timeout_ms,
                    mode: CheckMode::Strict,
                    retry: None,
                    force: false,
                    background: true,
                });
                let done_at = Instant::now();
                let mut guard = self.inner.lock().unwrap();
                let inner = &mut *guard;
                let Some(st) = inner.motors.get_mut(&name) else {
                    return true;
                };
                if st.addr != addr {
                    return true;
                }
                match res {
                    Ok(out) if out.suppressed => {
                        return false;
                    }
                    Ok(out) if !out.resp.is_empty() => {
                        st.last_fault_poll = Some(done_at);
                        st.last_fault_attempt = Some(done_at);
                        if let Ok(parsed) = proto::parse_frame(&out.resp) {
                            if parsed.func == proto::FUNC_PROTECTION {
                                inner.seq += 1;
                                let seq = inner.seq;
                                let detail = proto::decode_protection(&parsed);
                                st.protection = Some(StoredProtection {
                                    seq,
                                    raw: proto::encode_hex(&out.resp),
                                    captured_at: done_at,
                                    detail,
                                });
                                st.protection_failures = 0;
                                self.publish_locked(&guard);
                                return true;
                            }
                        }
                        st.protection_failures += 1;
                    }
                    _ => {
                        st.last_fault_poll = Some(done_at);
                        st.last_fault_attempt = Some(done_at);
                        st.protection_failures += 1;
                    }
                }
                self.publish_locked(&guard);
                true
            }
            PollTask::MotorTemp {
                name,
                addr,
                timeout_ms,
            } => {
                let res = bus.xfer(XferParams {
                    addr,
                    payload: vec![0x00, proto::FUNC_GET, proto::GET_MCU_TEMP],
                    read_len: 64,
                    timeout_ms,
                    mode: CheckMode::Strict,
                    retry: None,
                    force: false,
                    background: true,
                });
                let done_at = Instant::now();
                let mut guard = self.inner.lock().unwrap();
                let inner = &mut *guard;
                let Some(st) = inner.motors.get_mut(&name) else {
                    return true;
                };
                if st.addr != addr {
                    return true;
                }
                match res {
                    Ok(out) if out.suppressed => {
                        return false;
                    }
                    Ok(out) if !out.resp.is_empty() => {
                        st.last_temp_poll = Some(done_at);
                        st.last_temp_attempt = Some(done_at);
                        if let Ok(parsed) = proto::parse_frame(&out.resp) {
                            if parsed.func == proto::FUNC_GET && parsed.payload.len() == 4 {
                                let val =
                                    f32::from_le_bytes(parsed.payload.as_slice().try_into().unwrap());
                                if val.is_finite() {
                                    inner.seq += 1;
                                    let seq = inner.seq;
                                    st.temp = Some(StoredTemp {
                                        seq,
                                        temp_c: val,
                                        raw: proto::encode_hex(&out.resp),
                                        captured_at: done_at,
                                    });
                                    st.temp_failures = 0;
                                    self.publish_locked(&guard);
                                    return true;
                                }
                            }
                        }
                        st.temp_failures += 1;
                    }
                    _ => {
                        st.last_temp_poll = Some(done_at);
                        st.last_temp_attempt = Some(done_at);
                        st.temp_failures += 1;
                    }
                }
                self.publish_locked(&guard);
                true
            }
            PollTask::CfsCmd {
                addr,
                cmd_hex,
                payload,
                timeout_ms,
            } => {
                let res = bus.xfer(XferParams {
                    addr,
                    payload: payload.clone(),
                    read_len: 128,
                    timeout_ms,
                    mode: CheckMode::Strict,
                    retry: Some(false),
                    force: false,
                    background: true,
                });
                let done_at = Instant::now();
                let mut guard = self.inner.lock().unwrap();
                if guard.cfg.cfs_addr != addr {
                    return true;
                }
                if !guard.cfs_cmds.contains_key(&cmd_hex) {
                    return true;
                }
                match res {
                    Ok(out) if out.suppressed => {
                        if let Some(st) = guard.cfs_cmds.get_mut(&cmd_hex) {
                            st.drain_remaining = 0;
                        }
                        return false;
                    }
                    Ok(out) if out.resp.len() >= 5 && proto::check_crc(&out.resp) => {
                        guard.seq += 1;
                        let seq = guard.seq;
                        let raw_hex = proto::encode_hex(&out.resp);
                        let is_slot_event = payload == [0xFF, 0x0A]
                            && out.resp.len() >= 6
                            && out.resp[3] == CFS_STATUS_SLOT_EVENT;

                        if is_slot_event {
                            if guard.cfs_slot_events.len() >= MAX_CFS_SLOT_EVENTS {
                                guard.cfs_slot_events.pop_front();
                            }
                            guard.cfs_slot_events.push_back(StoredCfsSlotEvent {
                                seq,
                                raw: raw_hex.clone(),
                                captured_at: done_at,
                            });
                        }

                        guard.cfs_last_attempt_at = Some(done_at);
                        guard.cfs_consecutive_failures = 0;

                        let st = guard.cfs_cmds.get_mut(&cmd_hex).unwrap();
                        st.last_attempt = Some(done_at);
                        st.consecutive_failures = 0;

                        if is_slot_event {
                            let next_drain = if st.drain_remaining == 0 {
                                CFS_EVENT_DRAIN_LIMIT - 1
                            } else {
                                st.drain_remaining - 1
                            };
                            st.drain_remaining = next_drain;
                            if next_drain == 0 {
                                // Cap reached: record latest frame and wait next interval
                                st.last_poll = Some(done_at);
                                st.reply = Some(StoredCfsReply {
                                    seq,
                                    raw: raw_hex,
                                    captured_at: done_at,
                                });
                                guard.cfs_last_reply_at = Some(done_at);
                            }
                        } else {
                            st.drain_remaining = 0;
                            st.last_poll = Some(done_at);
                            st.reply = Some(StoredCfsReply {
                                seq,
                                raw: raw_hex,
                                captured_at: done_at,
                            });
                            guard.cfs_last_reply_at = Some(done_at);
                        }
                    }
                    _ => {
                        guard.cfs_last_attempt_at = Some(done_at);
                        guard.cfs_consecutive_failures += 1;
                        let st = guard.cfs_cmds.get_mut(&cmd_hex).unwrap();
                        st.drain_remaining = 0;
                        st.last_poll = Some(done_at);
                        st.last_attempt = Some(done_at);
                        st.consecutive_failures += 1;
                    }
                }
                self.publish_locked(&guard);
                true
            }
        }
    }

    fn wait_indefinite_unless_stopped(&self, stop_flag: &AtomicBool) {
        let guard = self.inner.lock().unwrap();
        if stop_flag.load(Ordering::Acquire) || guard.cfg.enabled {
            return;
        }
        drop(self.wake.wait(guard).unwrap());
    }

    fn wait_for_duration(&self, dur: Duration, stop_flag: &AtomicBool) {
        let guard = self.inner.lock().unwrap();
        if stop_flag.load(Ordering::Acquire) {
            return;
        }
        drop(self.wake.wait_timeout(guard, dur).unwrap());
    }

    fn wait_while_quiet<T: BusTransport>(
        &self,
        bus: &BusController<T>,
        rem_ms: Option<u64>,
        stop_flag: &AtomicBool,
    ) {
        let guard = self.inner.lock().unwrap();
        if stop_flag.load(Ordering::Acquire) || !bus.is_quiet().0 {
            return;
        }
        match rem_ms {
            Some(ms) => {
                let dur = Duration::from_millis(ms.max(1)).min(IDLE_WAIT_CAP);
                drop(self.wake.wait_timeout(guard, dur).unwrap());
            }
            None => {
                drop(self.wake.wait(guard).unwrap());
            }
        }
    }
}

/// Background monitor thread entry point spawned by `server::serve`.
pub fn run_monitor_loop<T: BusTransport>(
    bus: Arc<BusController<T>>,
    stop_flag: Arc<AtomicBool>,
    verbose: bool,
) {
    if verbose {
        eprintln!("k2busd: monitor thread started (enabled=false)");
    }
    let mon = bus.monitor();
    while !stop_flag.load(Ordering::Acquire) {
        let (quiet, rem_ms) = bus.is_quiet();
        if quiet {
            mon.wait_while_quiet(&bus, rem_ms, &stop_flag);
            continue;
        }
        if bus.foreground_active() > 0 {
            mon.wait_for_duration(FOREGROUND_YIELD_WAIT, &stop_flag);
            continue;
        }
        match mon.select_next_step(Instant::now()) {
            NextStep::WaitIndefinite => {
                mon.wait_indefinite_unless_stopped(&stop_flag);
            }
            NextStep::WaitFor(dur) => {
                mon.wait_for_duration(dur, &stop_flag);
            }
            NextStep::Run(task) => {
                let _ = mon.execute_single_task(&bus, task);
            }
        }
    }
    if verbose {
        eprintln!("k2busd: monitor thread stopped");
    }
}

fn age_ms(now: Instant, then: Instant) -> u64 {
    now.saturating_duration_since(then).as_millis() as u64
}

fn is_known_readonly_cfs_query(payload: &[u8]) -> bool {
    match payload {
        [0x00, 0xA2] => true,             // BOX_STATE
        [0xFF, 0x02, ..] => true,         // RFID_READ
        [0xFF, 0x03, ..] => true,         // REMAIN_LEN
        [0xFF, 0x05] => true,             // BUFFER_STATE
        [0xFF, 0x08, 0x00] => true,       // FILAMENT_SENSOR
        [0xFF, 0x0A] => true,             // MEASURING
        [0xFF, 0x0C] => true,             // BOX_MODE
        [0xFF, 0x0E, 0x01] => true,       // MEASURING_WHEEL
        [0xFF, 0x14] => true,             // VERSION_SN
        [0xFF, 0x15] => true,             // HARDWARE_STATUS
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;
    use std::io;
    use std::os::fd::RawFd;

    struct ScriptedTransport {
        open: bool,
        replies: VecDeque<Vec<u8>>,
        writes: Vec<Vec<u8>>,
    }

    impl ScriptedTransport {
        fn new(replies: Vec<Vec<u8>>) -> Self {
            Self {
                open: false,
                replies: replies.into_iter().collect(),
                writes: Vec::new(),
            }
        }
    }

    impl BusTransport for ScriptedTransport {
        fn ensure_open(&mut self) -> io::Result<()> {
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
            Ok(())
        }
        fn write_all_and_drain(&mut self, data: &[u8], _stop: Option<RawFd>) -> io::Result<()> {
            self.writes.push(data.to_vec());
            Ok(())
        }
        fn poll_read(
            &mut self,
            dst: &mut [u8],
            _deadline: Instant,
            _stop: Option<RawFd>,
        ) -> io::Result<crate::serial::PollRead> {
            if let Some(frame) = self.replies.pop_front() {
                if frame.is_empty() {
                    return Ok(crate::serial::PollRead::Timeout);
                }
                let n = frame.len().min(dst.len());
                dst[..n].copy_from_slice(&frame[..n]);
                Ok(crate::serial::PollRead::Data(n))
            } else {
                Ok(crate::serial::PollRead::Timeout)
            }
        }
    }

    fn prot_frame(addr: u8, status: u8, err: u32, warn: u32) -> Vec<u8> {
        let mut p = vec![status, 0x0C];
        p.extend_from_slice(&err.to_le_bytes());
        p.extend_from_slice(&warn.to_le_bytes());
        proto::build_frame(addr, &p).unwrap()
    }

    fn temp_frame(addr: u8, temp_c: f32) -> Vec<u8> {
        let mut p = vec![0x00, 0x08];
        p.extend_from_slice(&temp_c.to_le_bytes());
        proto::build_frame(addr, &p).unwrap()
    }

    fn cfs_measuring_frame(temp: i8, hum: u8, state: u8, mask: u8) -> Vec<u8> {
        proto::build_frame(
            0x01,
            &[0x00, 0x0A, temp as u8, hum, 0x00, state, mask, mask],
        )
        .unwrap()
    }

    #[test]
    fn default_disabled_produces_zero_bus_frames() {
        let tr = ScriptedTransport::new(vec![]);
        let bus = BusController::with_transport("/dev/mock", 230400, tr, None);
        assert!(!bus.monitor().poll_one(&bus));
        let snap = bus.get_monitor();
        assert!(!snap.enabled);
        assert_eq!(snap.seq, 0);
        assert_eq!(bus.stats().tx_frames, 0);
        assert!(!bus.stats().serial_open);
    }

    #[test]
    fn single_frame_step_populates_faults_cfs_and_temps_in_priority_order() {
        let replies = vec![
            prot_frame(0x81, 0x00, 0, 0),
            prot_frame(0x82, 0x02, 1 << 8, 0),
            cfs_measuring_frame(26, 38, 2, 0x01),
            temp_frame(0x81, 47.5),
            temp_frame(0x82, 51.25),
        ];
        let bus = BusController::with_transport(
            "/dev/mock",
            230400,
            ScriptedTransport::new(replies),
            None,
        );

        let ack = bus
            .configure_monitor(MonitorConfigPatch {
                enabled: Some(true),
                motors: Some(vec![
                    MonitorMotorSpec {
                        name: "x".into(),
                        addr: 0x81,
                    },
                    MonitorMotorSpec {
                        name: "y".into(),
                        addr: 0x82,
                    },
                ]),
                fault_interval_ms: Some(3000),
                temp_interval_ms: Some(15000),
                cfs_addr: Some(1),
                cfs_interval_ms: Some(2000),
                cfs_cmds: Some(vec!["ff0a".into()]),
                ..Default::default()
            })
            .unwrap();
        assert!(ack.enabled);

        // Each poll_one sends at most ONE single frame on the RS485 bus!
        for expected_tx in 1..=5 {
            assert!(bus.monitor().poll_one(&bus));
            assert_eq!(bus.stats().tx_frames, expected_tx);
        }
        // Now all intervals are satisfied; next poll_one sends nothing.
        assert!(!bus.monitor().poll_one(&bus));
        assert_eq!(bus.stats().tx_frames, 5);

        let snap = bus.get_monitor();
        assert_eq!(snap.seq, 5);
        assert!(!snap.motors["x"].protection.as_ref().unwrap().has_error);
        let y_prot = snap.motors["y"].protection.as_ref().unwrap();
        assert!(y_prot.has_error);
        assert!(y_prot.faulted);
        assert_eq!(y_prot.errors, vec!["excessive position tracking error"]);
        assert_eq!(snap.motors["x"].temp.as_ref().unwrap().temp_c, 47.5);
        assert_eq!(snap.motors["y"].temp.as_ref().unwrap().temp_c, 51.25);
        assert!(snap.cfs.replies.contains_key("ff0a"));
        assert_eq!(snap.cfs.consecutive_failures, 0);
    }

    #[test]
    fn quiet_mode_cfs_grace_and_clear_errors_invalidation() {
        let replies = vec![
            prot_frame(0x81, 0x02, 1 << 8, 0), // initial latched fault
            vec![],                             // foreground CLEAR_ERRORS (00 0c 05) has no reply
            prot_frame(0x81, 0x00, 0, 0),       // post-clear healthy reply
            proto::build_frame(0x01, &[0x00, 0x04]).unwrap(), // foreground SET_BOX_MODE reply
        ];
        let bus = BusController::with_transport(
            "/dev/mock",
            230400,
            ScriptedTransport::new(replies),
            None,
        );
        bus.configure_monitor(MonitorConfigPatch {
            enabled: Some(true),
            motors: Some(vec![MonitorMotorSpec {
                name: "x".into(),
                addr: 0x81,
            }]),
            fault_interval_ms: Some(10),
            cfs_addr: Some(1),
            cfs_grace_ms: Some(80),
            ..Default::default()
        })
        .unwrap();

        // 1. Quiet mode prevents any background TX
        bus.set_quiet(true, None);
        assert!(!bus.monitor().poll_one(&bus));
        assert_eq!(bus.stats().tx_frames, 0);

        bus.set_quiet(false, None);
        assert!(bus.monitor().poll_one(&bus));
        assert!(
            bus.get_monitor().motors["x"]
                .protection
                .as_ref()
                .unwrap()
                .has_error
        );

        // 2. Foreground CLEAR_ERRORS (00 0c 05) invalidates pre-clear cached fault immediately
        bus.xfer(XferParams {
            addr: 0x81,
            payload: vec![0x00, 0x0C, 0x05],
            read_len: 64,
            timeout_ms: 20,
            mode: CheckMode::Strict,
            retry: Some(false),
            force: true,
            background: false,
        })
        .unwrap();
        assert!(bus.get_monitor().motors["x"].protection.is_none());

        // Next background poll captures clean post-clear status
        assert!(bus.monitor().poll_one(&bus));
        assert!(
            !bus.get_monitor().motors["x"]
                .protection
                .as_ref()
                .unwrap()
                .has_error
        );

        // 3. Foreground CFS actuation arms post-actuation grace window
        std::thread::sleep(Duration::from_millis(15));
        bus.xfer(XferParams {
            addr: 0x01,
            payload: vec![0xFF, 0x04, 0x01, 0x00],
            read_len: 64,
            timeout_ms: 50,
            mode: CheckMode::Strict,
            retry: Some(false),
            force: true,
            background: false,
        })
        .unwrap();
        assert!(bus.get_monitor().cfs_grace_active);
        assert!(!bus.monitor().poll_one(&bus));
    }

    #[test]
    fn cfs_slot_event_is_recorded_and_drained() {
        let slot_ev = proto::build_frame(0x01, &[0x30, 0x0A, 1, 0, 0, 0]).unwrap();
        let steady = cfs_measuring_frame(24, 41, 0, 0x02);
        let bus = BusController::with_transport(
            "/dev/mock",
            230400,
            ScriptedTransport::new(vec![slot_ev.clone(), steady.clone()]),
            None,
        );
        bus.configure_monitor(MonitorConfigPatch {
            enabled: Some(true),
            cfs_addr: Some(1),
            cfs_interval_ms: Some(2000),
            cfs_cmds: Some(vec!["ff0a".into()]),
            ..Default::default()
        })
        .unwrap();

        // First poll receives 0x30 slot event (1 frame, yields lock!)
        assert!(bus.monitor().poll_one(&bus));
        assert_eq!(bus.stats().tx_frames, 1);

        // Second poll drains to steady measuring frame
        assert!(bus.monitor().poll_one(&bus));
        assert_eq!(bus.stats().tx_frames, 2);

        let snap = bus.get_monitor();
        assert_eq!(snap.cfs.slot_events.len(), 1);
        assert_eq!(snap.cfs.slot_events[0].raw, proto::encode_hex(&slot_ev));
        assert_eq!(snap.cfs.replies["ff0a"], proto::encode_hex(&steady));
    }

    #[test]
    fn validation_rejects_bad_addrs_and_bad_hex() {
        let bus = BusController::with_transport(
            "/dev/mock",
            230400,
            ScriptedTransport::new(vec![]),
            None,
        );
        assert!(bus
            .configure_monitor(MonitorConfigPatch {
                motors: Some(vec![MonitorMotorSpec {
                    name: "bad".into(),
                    addr: 0x01,
                }]),
                ..Default::default()
            })
            .is_err());
        assert!(bus
            .configure_monitor(MonitorConfigPatch {
                cfs_cmds: Some(vec!["zz".into()]),
                ..Default::default()
            })
            .is_err());
        assert!(bus
            .configure_monitor(MonitorConfigPatch {
                cfs_addr: Some(0x81),
                ..Default::default()
            })
            .is_err());
    }
}
