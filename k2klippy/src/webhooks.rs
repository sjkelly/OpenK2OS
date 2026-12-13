#![deny(warnings)]
//! Klipper `/tmp/klippy_uds` `0x03` ETX-framed Unix Domain Socket JSON-RPC server.
//!
//! Supports multiple concurrent non-blocking clients (`k2raker`, HelixScreen, CLI tools)
//! multiplexed on [`Reactor`]:
//! - `info`, `list_endpoints`
//! - `objects/list`, `objects/query`, `objects/subscribe` (per-client field diffing at 250 ms
//!   intervals + immediate state-transition push)
//! - `gcode/help`, `gcode/script`, `gcode/restart`, `gcode/firmware_restart`,
//!   `gcode/subscribe_output`
//! - `emergency_stop`, `force_stop_homing`
//! - `pause_resume/pause`, `pause_resume/resume`, `pause_resume/cancel`
//! - `register_remote_method` (wired directly to `action_call_remote_method` in templates!)

use std::cell::RefCell;
use std::collections::VecDeque;
use std::fs;
use std::io::{self, Read, Write};
use std::os::unix::io::{AsRawFd, RawFd};
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::{Path, PathBuf};
use std::rc::Rc;
use std::sync::{mpsc, Arc, Mutex, RwLock};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use bytes::{Buf, Bytes};
use memchr::memchr;
use rustc_hash::FxHashMap;
use serde_json::{json, Map as JsonMap, Value as JsonValue};
use slab::Slab;

use crate::gcode::{GCodeHost, HostTelemetryBridge};
use crate::reactor::{
    enable_realtime, monotonic_sec, pin_current_thread_to_cpu, pin_thread_sched_other_on_cpu,
    FdHandle, Reactor, ReactorWaker, TimerId, EVENT_READ, EVENT_WRITE,
};

const SUBSCRIPTION_REFRESH_SEC: f64 = 0.250;
const MAX_CLIENT_RX_BYTES: usize = 4 * 1024 * 1024;
const MAX_CLIENT_TX_BYTES: usize = 8 * 1024 * 1024;

/// Host metadata returned by the `info` endpoint.
#[derive(Debug, Clone)]
pub struct HostStartInfo {
    pub hostname: String,
    pub klipper_path: String,
    pub python_path: String,
    pub log_file: String,
    pub config_file: String,
    pub software_version: String,
    pub cpu_info: String,
}

impl Default for HostStartInfo {
    fn default() -> Self {
        Self {
            hostname: read_system_hostname(),
            klipper_path: "/opt/k2-openklipper".to_string(),
            python_path: std::env::current_exe()
                .ok()
                .map(|p| p.display().to_string())
                .unwrap_or_else(|| "/opt/k2-openklipper/k2bin/k2klippy".to_string()),
            log_file: String::new(),
            config_file: String::new(),
            software_version: "v0.12.0-k2klippy-rust".to_string(),
            cpu_info: read_system_cpu_info(),
        }
    }
}

pub type CustomEndpointHandler =
    Arc<dyn Fn(&Arc<Mutex<GCodeHost>>, &JsonMap<String, JsonValue>) -> Result<JsonValue, String> + Send + Sync>;
pub type ForceStopHomingHandler = Arc<dyn Fn() -> bool + Send + Sync>;

struct ClientSubscription {
    requested: FxHashMap<String, Option<Vec<String>>>,
    last_sent: FxHashMap<String, JsonMap<String, JsonValue>>,
    response_template: JsonMap<String, JsonValue>,
}

struct ClientConn {
    stream: UnixStream,
    fd_handle: Option<FdHandle>,
    rx_buf: Vec<u8>,
    tx_queue: VecDeque<Bytes>,
    tx_queued_bytes: usize,
    watching_write: bool,
    client_info: Option<JsonValue>,
    gcode_output_template: Option<JsonMap<String, JsonValue>>,
    object_sub: Option<ClientSubscription>,
}

impl ClientConn {
    fn enqueue_json(&mut self, msg: &JsonValue) -> bool {
        let Ok(mut encoded) = serde_json::to_vec(msg) else {
            return false;
        };
        encoded.push(0x03);
        if self.tx_queued_bytes + encoded.len() > MAX_CLIENT_TX_BYTES {
            return false;
        }
        self.tx_queued_bytes += encoded.len();
        self.tx_queue.push_back(Bytes::from(encoded));
        true
    }

    /// Attempt to flush pending frames to the non-blocking UnixStream.
    /// Returns `Err(())` if the peer disconnected or encountered a fatal socket error.
    fn flush_writes(&mut self) -> Result<(), ()> {
        while let Some(front) = self.tx_queue.front_mut() {
            match self.stream.write(front) {
                Ok(0) => return Err(()),
                Ok(n) => {
                    self.tx_queued_bytes = self.tx_queued_bytes.saturating_sub(n);
                    if n == front.len() {
                        self.tx_queue.pop_front();
                    } else {
                        front.advance(n);
                        break;
                    }
                }
                Err(ref e) if e.kind() == io::ErrorKind::WouldBlock => break,
                Err(ref e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(_) => return Err(()),
            }
        }
        Ok(())
    }
}

/// Typed command operations dispatched to the shared `k2klippy-rpc` worker on `CPU0`.
pub enum DispatcherOp {
    Script(String),
    Pause,
    Resume,
    Cancel,
    QueryEndstops,
    Custom {
        handler: CustomEndpointHandler,
        params: JsonMap<String, JsonValue>,
    },
}

enum DispatcherJob {
    Run {
        op: DispatcherOp,
        on_done: Box<dyn FnOnce(Result<JsonValue, String>) + Send>,
    },
    EmergencyStopCleanup {
        reason: String,
    },
    DelayedScript {
        delay: Duration,
        script: String,
        post_output: Option<String>,
    },
    ExecDelayed {
        script: String,
        post_output: Option<String>,
    },
    Shutdown,
}

/// Shared FIFO command dispatcher + wait-free telemetry reader used simultaneously by
/// in-process `k2raker` (`DirectKlippyHandle`) and `/tmp/klippy_uds` (`WebhooksServer`).
///
/// When `realtime_cpu1` is enabled on hardware (`k2host`), `k2klippy-rpc` executes on
/// isolated `CPU1` at `SCHED_FIFO 45` (strictly below `serialqueue` `80`, `mcu` `60`, and
/// `k2klippy` reactor `50`) so interactive macros (`UNLOAD_FILAMENT`, `LOAD_FILAMENT`,
/// `NOZZLE_WIPE`, `G28`) never suffer `CPU0` `SCHED_OTHER` preemption or priority inversion
/// on `Mutex<GCodeHost>` while generating real-time `stepcompress` packets.
pub struct KlippyRpcDispatcher {
    host: Arc<Mutex<GCodeHost>>,
    telemetry_bridge: Arc<HostTelemetryBridge>,
    start_info: HostStartInfo,
    custom_endpoints: RwLock<FxHashMap<String, CustomEndpointHandler>>,
    force_stop_handler: RwLock<Option<ForceStopHomingHandler>>,
    zdown_force_stop_handler: RwLock<Option<ForceStopHomingHandler>>,
    tx: Arc<Mutex<Option<mpsc::Sender<DispatcherJob>>>>,
    join: Mutex<Option<JoinHandle<()>>>,
}

impl KlippyRpcDispatcher {
    pub fn new(
        host: Arc<Mutex<GCodeHost>>,
        start_info: HostStartInfo,
        force_stop_handler: Option<ForceStopHomingHandler>,
        zdown_force_stop_handler: Option<ForceStopHomingHandler>,
    ) -> io::Result<Arc<Self>> {
        Self::new_with_affinity(
            host,
            start_info,
            force_stop_handler,
            zdown_force_stop_handler,
            false,
        )
    }

    pub fn new_with_affinity(
        host: Arc<Mutex<GCodeHost>>,
        start_info: HostStartInfo,
        force_stop_handler: Option<ForceStopHomingHandler>,
        zdown_force_stop_handler: Option<ForceStopHomingHandler>,
        realtime_cpu1: bool,
    ) -> io::Result<Arc<Self>> {
        let telemetry_bridge = host.lock().unwrap().telemetry_bridge();
        let (tx, rx) = mpsc::channel::<DispatcherJob>();
        let tx_slot = Arc::new(Mutex::new(Some(tx)));
        let tx_weak = Arc::downgrade(&tx_slot);
        let rpc_host = Arc::clone(&host);
        let join = thread::Builder::new()
            .name("k2klippy-rpc".to_string())
            .spawn(move || {
                if realtime_cpu1 {
                    pin_current_thread_to_cpu(1);
                    let _ = enable_realtime(Some(45), false);
                } else {
                    pin_thread_sched_other_on_cpu(0);
                }
                while let Ok(job) = rx.recv() {
                    match job {
                        DispatcherJob::Shutdown => break,
                        DispatcherJob::EmergencyStopCleanup { reason } => {
                            let mut h = rpc_host.lock().unwrap();
                            if h.state() != crate::gcode::PrinterState::Shutdown {
                                h.trigger_emergency_stop(&reason);
                            }
                        }
                        DispatcherJob::DelayedScript {
                            delay,
                            script,
                            post_output,
                        } => {
                            let delay_weak = tx_weak.clone();
                            let _ = thread::Builder::new()
                                .name("k2klippy-delay".to_string())
                                .spawn(move || {
                                    pin_thread_sched_other_on_cpu(0);
                                    thread::sleep(delay);
                                    if let Some(slot) = delay_weak.upgrade() {
                                        if let Some(ref sender) = *slot.lock().unwrap() {
                                            let _ = sender.send(DispatcherJob::ExecDelayed {
                                                script,
                                                post_output,
                                            });
                                        }
                                    }
                                });
                        }
                        DispatcherJob::ExecDelayed {
                            script,
                            post_output,
                        } => {
                            let mut h = rpc_host.lock().unwrap();
                            let _ = h.run_script(&script);
                            if let Some(msg) = post_output {
                                h.emit_output(&msg);
                            }
                            h.refresh_telemetry_snapshot(monotonic_sec(), true);
                        }
                        DispatcherJob::Run { op, on_done } => {
                            let outcome = match op {
                                DispatcherOp::Script(script) => {
                                    let mut h = rpc_host.lock().unwrap();
                                    let r = h.run_script(&script);
                                    h.refresh_telemetry_snapshot(monotonic_sec(), true);
                                    r.map(|()| json!({})).map_err(|e| e.0)
                                }
                                DispatcherOp::Pause => {
                                    let mut h = rpc_host.lock().unwrap();
                                    let r = h.execute_pause();
                                    h.refresh_telemetry_snapshot(monotonic_sec(), true);
                                    r.map(|()| json!({})).map_err(|e| e.0)
                                }
                                DispatcherOp::Resume => {
                                    let mut h = rpc_host.lock().unwrap();
                                    let r = h.execute_resume();
                                    h.refresh_telemetry_snapshot(monotonic_sec(), true);
                                    r.map(|()| json!({})).map_err(|e| e.0)
                                }
                                DispatcherOp::Cancel => {
                                    let mut h = rpc_host.lock().unwrap();
                                    let r = h.execute_cancel();
                                    h.refresh_telemetry_snapshot(monotonic_sec(), true);
                                    r.map(|()| json!({})).map_err(|e| e.0)
                                }
                                DispatcherOp::QueryEndstops => {
                                    let mut h = rpc_host.lock().unwrap();
                                    match h.run_script("QUERY_ENDSTOPS") {
                                        Ok(()) => {
                                            let q = h.query_object_status(
                                                "query_endstops",
                                                monotonic_sec(),
                                            );
                                            h.refresh_telemetry_snapshot(monotonic_sec(), true);
                                            let mut out = JsonMap::new();
                                            if let Some(last) = q
                                                .as_ref()
                                                .and_then(|v| v.get("last_query"))
                                                .and_then(|v| v.as_object())
                                            {
                                                for (k, v) in last {
                                                    let trig = v.as_bool().unwrap_or(false);
                                                    out.insert(
                                                        k.clone(),
                                                        JsonValue::String(
                                                            if trig { "TRIGGERED" } else { "open" }
                                                                .to_string(),
                                                        ),
                                                    );
                                                }
                                            }
                                            Ok(JsonValue::Object(out))
                                        }
                                        Err(e) => Err(e.0),
                                    }
                                }
                                DispatcherOp::Custom { handler, params } => {
                                    let res = handler(&rpc_host, &params);
                                    if let Ok(h) = rpc_host.try_lock() {
                                        h.refresh_telemetry_snapshot(monotonic_sec(), true);
                                    }
                                    res
                                }
                            };
                            on_done(outcome);
                        }
                    }
                }
            })
            .map_err(|e| io::Error::other(format!("spawn k2klippy-rpc failed: {e}")))?;

        Ok(Arc::new(Self {
            host,
            telemetry_bridge,
            start_info,
            custom_endpoints: RwLock::new(FxHashMap::default()),
            force_stop_handler: RwLock::new(force_stop_handler),
            zdown_force_stop_handler: RwLock::new(zdown_force_stop_handler),
            tx: tx_slot,
            join: Mutex::new(Some(join)),
        }))
    }

    pub fn host(&self) -> &Arc<Mutex<GCodeHost>> {
        &self.host
    }

    pub fn telemetry_bridge(&self) -> &Arc<HostTelemetryBridge> {
        &self.telemetry_bridge
    }

    pub fn start_info(&self) -> &HostStartInfo {
        &self.start_info
    }

    pub fn register_endpoint(&self, path: impl Into<String>, handler: CustomEndpointHandler) {
        self.custom_endpoints
            .write()
            .unwrap()
            .insert(path.into(), handler);
    }

    pub fn lookup_endpoint(&self, path: &str) -> Option<CustomEndpointHandler> {
        self.custom_endpoints.read().unwrap().get(path).cloned()
    }

    pub fn set_force_stop_handler(&self, handler: ForceStopHomingHandler) {
        *self.force_stop_handler.write().unwrap() = Some(handler);
    }

    pub fn set_zdown_force_stop_handler(&self, handler: ForceStopHomingHandler) {
        *self.zdown_force_stop_handler.write().unwrap() = Some(handler);
    }

    pub fn list_endpoints(&self) -> Vec<String> {
        let mut eps = vec![
            "list_endpoints".to_string(),
            "info".to_string(),
            "emergency_stop".to_string(),
            "force_stop_homing".to_string(),
            "zdown_force_stop".to_string(),
            "shakehands".to_string(),
            "query_endstops/status".to_string(),
            "register_remote_method".to_string(),
            "objects/list".to_string(),
            "objects/query".to_string(),
            "objects/subscribe".to_string(),
            "gcode/help".to_string(),
            "gcode/script".to_string(),
            "gcode/restart".to_string(),
            "gcode/firmware_restart".to_string(),
            "gcode/subscribe_output".to_string(),
            "pause_resume/pause".to_string(),
            "pause_resume/resume".to_string(),
            "pause_resume/cancel".to_string(),
        ];
        for extra in self.custom_endpoints.read().unwrap().keys() {
            if !eps.contains(extra) {
                eps.push(extra.clone());
            }
        }
        eps
    }

    pub fn host_info_json(&self) -> JsonValue {
        let (st, st_msg) = self.telemetry_bridge.state_snapshot();
        let si = &self.start_info;
        // SAFETY: Standard POSIX process/user/group ID queries.
        let (pid, uid, gid) = unsafe { (libc::getpid(), libc::geteuid(), libc::getegid()) };
        json!({
            "state": st.as_str(),
            "state_message": st_msg,
            "hostname": si.hostname,
            "klipper_path": si.klipper_path,
            "python_path": si.python_path,
            "process_id": pid,
            "user_id": uid,
            "group_id": gid,
            "log_file": si.log_file,
            "config_file": si.config_file,
            "software_version": si.software_version,
            "cpu_info": si.cpu_info,
        })
    }

    pub fn shakehands_json(&self) -> JsonValue {
        let (st, st_msg) = self.telemetry_bridge.state_snapshot();
        json!({
            "state": st.as_str(),
            "state_message": st_msg,
        })
    }

    pub fn preempt_active_waits_and_homing(&self) {
        self.telemetry_bridge.request_cancel_wait();
        if let Some(cb) = self.force_stop_handler.read().unwrap().clone() {
            let _ = cb();
        }
        if let Some(cb) = self.zdown_force_stop_handler.read().unwrap().clone() {
            let _ = cb();
        }
    }

    /// Trigger lock-free MCU + heater emergency stop immediately; returns `false` if `host` lock
    /// was busy and cleanup was queued asynchronously to `k2klippy-rpc`.
    pub fn trigger_instant_estop(&self, reason: &str) -> bool {
        self.telemetry_bridge.trigger_lockfree_emergency_stop(reason);
        if let Some(cb) = self.force_stop_handler.read().unwrap().clone() {
            let _ = cb();
        }
        if let Some(cb) = self.zdown_force_stop_handler.read().unwrap().clone() {
            let _ = cb();
        }
        if let Ok(mut h) = self.host.try_lock() {
            h.trigger_emergency_stop(reason);
            true
        } else {
            if let Some(ref tx) = *self.tx.lock().unwrap() {
                let _ = tx.send(DispatcherJob::EmergencyStopCleanup {
                    reason: reason.to_string(),
                });
            }
            false
        }
    }

    pub fn request_instant_restart(&self, kind: &'static str) {
        self.preempt_active_waits_and_homing();
        self.telemetry_bridge.request_restart_lockfree(kind);
        if let Ok(mut h) = self.host.try_lock() {
            h.request_restart(kind);
        }
    }

    pub fn force_stop_homing(&self) -> (bool, JsonValue) {
        let cb_opt = self.force_stop_handler.read().unwrap().clone();
        let stopped = cb_opt.as_ref().is_some_and(|cb| cb());
        if stopped {
            if let Some(ref tx) = *self.tx.lock().unwrap() {
                let _ = tx.send(DispatcherJob::DelayedScript {
                    delay: Duration::from_millis(500),
                    script: "M84".to_string(),
                    post_output: Some("!! Motors disabled after homing stop".to_string()),
                });
            }
            (
                true,
                json!({
                    "stopped": true,
                    "message": "Homing stopped",
                }),
            )
        } else {
            (
                false,
                json!({
                    "stopped": false,
                    "message": "Not currently homing",
                }),
            )
        }
    }

    pub fn zdown_force_stop(&self) -> (bool, JsonValue) {
        let cb_opt = self.zdown_force_stop_handler.read().unwrap().clone();
        let was_active = cb_opt.as_ref().is_some_and(|cb| cb());
        let _ = self.submit_async(
            DispatcherOp::Script("KZ_ALIGN_ABORT".to_string()),
            |_| {},
        );
        (
            was_active,
            json!({
                "result": "success",
                "was_active": was_active,
            }),
        )
    }

    pub fn submit_async<F>(&self, op: DispatcherOp, on_done: F) -> Result<(), String>
    where
        F: FnOnce(Result<JsonValue, String>) + Send + 'static,
    {
        if let DispatcherOp::Script(ref s) = op {
            let trimmed = s.trim();
            let upper = trimmed.to_ascii_uppercase();
            if upper == "CANCEL_PRINT" || upper.starts_with("CANCEL_PRINT ") {
                self.preempt_active_waits_and_homing();
            }
        } else if matches!(op, DispatcherOp::Cancel) {
            self.preempt_active_waits_and_homing();
        }
        let guard = self.tx.lock().unwrap();
        let Some(ref tx) = *guard else {
            return Err("Klippy Disconnected".to_string());
        };
        tx.send(DispatcherJob::Run {
            op,
            on_done: Box::new(on_done),
        })
        .map_err(|_| "Klippy Disconnected".to_string())
    }

    pub fn call_blocking(&self, op: DispatcherOp) -> Result<JsonValue, String> {
        if let DispatcherOp::Script(ref s) = op {
            if s.trim().eq_ignore_ascii_case("M112") {
                self.trigger_instant_estop("Shutdown due to M112 command");
                return Ok(json!({}));
            }
        }
        let (tx, rx) = mpsc::sync_channel(1);
        self.submit_async(op, move |res| {
            let _ = tx.send(res);
        })?;
        rx.recv().map_err(|_| "Klippy Disconnected".to_string())?
    }

    pub fn shutdown(&self) {
        if let Some(tx) = self.tx.lock().unwrap().take() {
            let _ = tx.send(DispatcherJob::Shutdown);
        }
        if let Some(jh) = self.join.lock().unwrap().take() {
            if jh.thread().id() != thread::current().id() {
                let _ = jh.join();
            }
        }
    }
}

impl Drop for KlippyRpcDispatcher {
    fn drop(&mut self) {
        self.shutdown();
    }
}

struct PendingRpcReply {
    client_id: usize,
    req_id: Option<JsonValue>,
    outcome: Result<JsonValue, String>,
    mutated: bool,
}

struct ServerInner {
    uds_path: PathBuf,
    listener: UnixListener,
    listener_handle: Option<FdHandle>,
    sub_timer: Option<TimerId>,
    notify_fds: Option<(RawFd, RawFd)>,
    notify_waker: ReactorWaker,
    out_queue: Arc<Mutex<Vec<String>>>,
    remote_queue: Arc<Mutex<Vec<(String, JsonValue)>>>,
    reply_queue: Arc<Mutex<Vec<PendingRpcReply>>>,
    dispatcher: Arc<KlippyRpcDispatcher>,
    owns_dispatcher: bool,
    telemetry_bridge: Arc<HostTelemetryBridge>,
    clients: Slab<ClientConn>,
    remote_methods: FxHashMap<String, FxHashMap<usize, JsonMap<String, JsonValue>>>,
}

/// Multi-client `/tmp/klippy_uds` server attached to a [`Reactor`].
pub struct WebhooksServer {
    inner: Rc<RefCell<ServerInner>>,
    uds_path: PathBuf,
}

impl WebhooksServer {
    /// Bind the Unix domain socket at `uds_path` (`CLOEXEC | NONBLOCK`), attach FD & 250 ms
    /// subscription timers to `reactor`, and wire `GCodeHost` output & remote-method callbacks.
    pub fn bind_and_attach(
        uds_path: impl AsRef<Path>,
        host: Arc<Mutex<GCodeHost>>,
        start_info: HostStartInfo,
        reactor: &mut Reactor,
    ) -> io::Result<Self> {
        let dispatcher = KlippyRpcDispatcher::new(host, start_info, None, None)?;
        Self::bind_and_attach_internal(uds_path, dispatcher, true, reactor)
    }

    /// Bind `/tmp/klippy_uds` sharing an existing [`KlippyRpcDispatcher`] with in-process `k2raker`.
    pub fn bind_and_attach_with_dispatcher(
        uds_path: impl AsRef<Path>,
        dispatcher: Arc<KlippyRpcDispatcher>,
        reactor: &mut Reactor,
    ) -> io::Result<Self> {
        Self::bind_and_attach_internal(uds_path, dispatcher, false, reactor)
    }

    fn bind_and_attach_internal(
        uds_path: impl AsRef<Path>,
        dispatcher: Arc<KlippyRpcDispatcher>,
        owns_dispatcher: bool,
        reactor: &mut Reactor,
    ) -> io::Result<Self> {
        let path = uds_path.as_ref().to_path_buf();
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent)?;
            }
        }
        if path.exists() || fs::symlink_metadata(&path).is_ok() {
            let _ = fs::remove_file(&path);
        }

        let listener = UnixListener::bind(&path)?;
        listener.set_nonblocking(true)?;
        set_cloexec(listener.as_raw_fd());
        let listener_fd = listener.as_raw_fd();

        let telemetry_bridge = Arc::clone(dispatcher.telemetry_bridge());
        let host = Arc::clone(dispatcher.host());
        let out_queue: Arc<Mutex<Vec<String>>> = Arc::new(Mutex::new(Vec::new()));
        let remote_queue: Arc<Mutex<Vec<(String, JsonValue)>>> = Arc::new(Mutex::new(Vec::new()));
        let reply_queue: Arc<Mutex<Vec<PendingRpcReply>>> = Arc::new(Mutex::new(Vec::new()));

        let (notify_r, notify_w) = create_nonblock_cloexec_pipe()?;
        let waker_out: ReactorWaker = reactor.waker();

        let inner = Rc::new(RefCell::new(ServerInner {
            uds_path: path.clone(),
            listener,
            listener_handle: None,
            sub_timer: None,
            notify_fds: Some((notify_r, notify_w)),
            notify_waker: waker_out.clone(),
            out_queue: Arc::clone(&out_queue),
            remote_queue: Arc::clone(&remote_queue),
            reply_queue: Arc::clone(&reply_queue),
            dispatcher,
            owns_dispatcher,
            telemetry_bridge,
            clients: Slab::new(),
            remote_methods: FxHashMap::default(),
        }));

        // 1. Register listener accept callback on `reactor`.
        let inner_accept = Rc::clone(&inner);
        let inner_for_clients = Rc::clone(&inner);
        let lh = reactor.register_fd(listener_fd, EVENT_READ, move |r, _, _| {
            accept_ready_clients(&inner_accept, &inner_for_clients, r);
        })?;
        inner.borrow_mut().listener_handle = Some(lh);

        // 2. Register 250 ms subscription diff broadcast timer on `reactor`.
        let inner_timer = Rc::clone(&inner);
        let now = reactor.monotonic();
        let tid = reactor.register_timer(now + SUBSCRIPTION_REFRESH_SEC, move |r, eventtime| {
            broadcast_subscription_diffs(&inner_timer, r, eventtime);
            eventtime + SUBSCRIPTION_REFRESH_SEC
        });
        inner.borrow_mut().sub_timer = Some(tid);

        // 3. Wire GCodeHost console output & `action_call_remote_method` to cross-thread waker
        //    queue so output lines, remote methods, and async RPC completions stream in order!
        let out_q_push = Arc::clone(&out_queue);
        let inner_notify = Rc::clone(&inner);
        reactor.register_fd(notify_r, EVENT_READ, move |r, _, _| {
            drain_fd_bytes(notify_r);
            drain_pending_host_events(&inner_notify, r);
        })?;

        let notify_w_out = notify_w;
        let waker_for_out = waker_out.clone();
        {
            let mut h = host.lock().unwrap();
            h.add_output_listener(Arc::new(move |line| {
                out_q_push.lock().unwrap().push(line.to_string());
                signal_pipe_byte(notify_w_out);
                waker_for_out.wake();
            }));

            let remote_q_push = Arc::clone(&remote_queue);
            let notify_w_rem = notify_w;
            let waker_for_rem = waker_out;
            h.set_remote_method_hook(Arc::new(move |method, kwargs| {
                remote_q_push
                    .lock()
                    .unwrap()
                    .push((method.to_string(), kwargs.clone()));
                signal_pipe_byte(notify_w_rem);
                waker_for_rem.wake();
            }));
        }

        Ok(Self {
            inner,
            uds_path: path,
        })
    }

    pub fn uds_path(&self) -> &Path {
        &self.uds_path
    }

    /// Register an additional custom JSON-RPC endpoint (e.g. `query_endstops/status`, `shakehands`).
    pub fn register_endpoint<F>(&self, path: impl Into<String>, handler: F)
    where
        F: Fn(&Arc<Mutex<GCodeHost>>, &JsonMap<String, JsonValue>) -> Result<JsonValue, String>
            + Send
            + Sync
            + 'static,
    {
        self.inner
            .borrow()
            .dispatcher
            .register_endpoint(path, Arc::new(handler));
    }

    /// Install a lock-free `force_stop_homing` abort callback (`HomingAbortController`).
    pub fn set_force_stop_handler<F>(&self, handler: F)
    where
        F: Fn() -> bool + Send + Sync + 'static,
    {
        self.inner
            .borrow()
            .dispatcher
            .set_force_stop_handler(Arc::new(handler));
    }

    /// Install a lock-free `zdown_force_stop` abort callback (`[k2_z_align]` webhook).
    pub fn set_zdown_force_stop_handler<F>(&self, handler: F)
    where
        F: Fn() -> bool + Send + Sync + 'static,
    {
        self.inner
            .borrow()
            .dispatcher
            .set_zdown_force_stop_handler(Arc::new(handler));
    }
}

impl Drop for ServerInner {
    fn drop(&mut self) {
        if self.owns_dispatcher {
            self.dispatcher.shutdown();
        }
        if let Some((rfd, wfd)) = self.notify_fds.take() {
            // SAFETY: Closes owned notify pipe descriptors on server teardown after worker exits.
            unsafe {
                libc::close(rfd);
                libc::close(wfd);
            }
        }
        let _ = fs::remove_file(&self.uds_path);
    }
}

fn set_cloexec(fd: RawFd) {
    // SAFETY: Sets `FD_CLOEXEC` on a valid open file descriptor.
    unsafe {
        let flags = libc::fcntl(fd, libc::F_GETFD);
        if flags >= 0 {
            let _ = libc::fcntl(fd, libc::F_SETFD, flags | libc::FD_CLOEXEC);
        }
    }
}

fn create_nonblock_cloexec_pipe() -> io::Result<(RawFd, RawFd)> {
    let mut fds = [0 as libc::c_int; 2];
    // SAFETY: `fds` is a valid 2-int buffer for `pipe2`.
    let rc = unsafe { libc::pipe2(fds.as_mut_ptr(), libc::O_NONBLOCK | libc::O_CLOEXEC) };
    if rc != 0 {
        return Err(io::Error::last_os_error());
    }
    Ok((fds[0], fds[1]))
}

fn signal_pipe_byte(write_fd: RawFd) {
    let b = [1u8; 1];
    // SAFETY: Non-blocking 1-byte write to notify pipe.
    unsafe {
        let _ = libc::write(write_fd, b.as_ptr().cast(), 1);
    }
}

fn drain_fd_bytes(read_fd: RawFd) {
    let mut buf = [0u8; 64];
    loop {
        // SAFETY: Non-blocking drain on `read_fd`.
        let n = unsafe { libc::read(read_fd, buf.as_mut_ptr().cast(), buf.len()) };
        if n <= 0 {
            break;
        }
    }
}

fn accept_ready_clients(
    inner_rc: &Rc<RefCell<ServerInner>>,
    inner_for_cb: &Rc<RefCell<ServerInner>>,
    reactor: &mut Reactor,
) {
    loop {
        let accepted = inner_rc.borrow().listener.accept();
        match accepted {
            Ok((stream, _addr)) => {
                let _ = stream.set_nonblocking(true);
                let fd = stream.as_raw_fd();
                set_cloexec(fd);

                let client_id = inner_rc.borrow_mut().clients.insert(ClientConn {
                    stream,
                    fd_handle: None,
                    rx_buf: Vec::with_capacity(1024),
                    tx_queue: VecDeque::new(),
                    tx_queued_bytes: 0,
                    watching_write: false,
                    client_info: None,
                    gcode_output_template: None,
                    object_sub: None,
                });

                let cb_inner = Rc::clone(inner_for_cb);
                match reactor.register_fd(fd, EVENT_READ, move |r, eventtime, events| {
                    handle_client_io(&cb_inner, r, client_id, eventtime, events);
                }) {
                    Ok(handle) => {
                        if let Some(c) = inner_rc.borrow_mut().clients.get_mut(client_id) {
                            c.fd_handle = Some(handle);
                        }
                    }
                    Err(_) => {
                        inner_rc.borrow_mut().clients.remove(client_id);
                    }
                }
            }
            Err(ref e) if e.kind() == io::ErrorKind::WouldBlock => break,
            Err(ref e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(_) => break,
        }
    }
}

fn close_client(inner_rc: &Rc<RefCell<ServerInner>>, reactor: &mut Reactor, client_id: usize) {
    let mut inner = inner_rc.borrow_mut();
    if !inner.clients.contains(client_id) {
        return;
    }
    let conn = inner.clients.remove(client_id);
    if let Some(h) = conn.fd_handle {
        reactor.unregister_fd(h);
    }
    for conns in inner.remote_methods.values_mut() {
        conns.remove(&client_id);
    }
    inner.remote_methods.retain(|_, m| !m.is_empty());
}

fn sync_client_write_interest(
    conn: &mut ClientConn,
    reactor: &mut Reactor,
) -> Result<(), ()> {
    if conn.flush_writes().is_err() {
        return Err(());
    }
    let need_write = !conn.tx_queue.is_empty();
    if need_write != conn.watching_write {
        if let Some(h) = conn.fd_handle {
            let ev = if need_write {
                EVENT_READ | EVENT_WRITE
            } else {
                EVENT_READ
            };
            if reactor.modify_fd(h, ev).is_ok() {
                conn.watching_write = need_write;
            }
        }
    }
    Ok(())
}

fn handle_client_io(
    inner_rc: &Rc<RefCell<ServerInner>>,
    reactor: &mut Reactor,
    client_id: usize,
    eventtime: f64,
    events: u32,
) {
    if (events & (libc::EPOLLERR as u32 | libc::EPOLLHUP as u32)) != 0
        && (events & (libc::EPOLLIN as u32 | libc::EPOLLRDHUP as u32)) == 0
    {
        close_client(inner_rc, reactor, client_id);
        return;
    }

    let mut extracted_frames: Vec<Vec<u8>> = Vec::new();
    let mut should_close = (events
        & (libc::EPOLLERR as u32 | libc::EPOLLHUP as u32 | libc::EPOLLRDHUP as u32))
        != 0;

    {
        let mut inner = inner_rc.borrow_mut();
        let Some(conn) = inner.clients.get_mut(client_id) else {
            return;
        };

        if (events & (libc::EPOLLIN as u32 | libc::EPOLLRDHUP as u32)) != 0 {
            let mut chunk = [0u8; 8192];
            loop {
                match conn.stream.read(&mut chunk) {
                    Ok(0) => {
                        should_close = true;
                        break;
                    }
                    Ok(n) => {
                        if conn.rx_buf.len() + n > MAX_CLIENT_RX_BYTES {
                            should_close = true;
                            break;
                        }
                        conn.rx_buf.extend_from_slice(&chunk[..n]);
                    }
                    Err(ref e) if e.kind() == io::ErrorKind::WouldBlock => break,
                    Err(ref e) if e.kind() == io::ErrorKind::Interrupted => continue,
                    Err(_) => {
                        should_close = true;
                        break;
                    }
                }
            }

            let mut cursor = 0usize;
            while let Some(rel_etx) = memchr(0x03, &conn.rx_buf[cursor..]) {
                let end = cursor + rel_etx;
                extracted_frames.push(conn.rx_buf[cursor..end].to_vec());
                cursor = end + 1;
            }
            if cursor > 0 {
                conn.rx_buf.drain(..cursor);
            }
        }
    }

    let mut state_potentially_changed = false;
    for raw_frame in extracted_frames {
        if raw_frame.iter().all(|b| b.is_ascii_whitespace()) {
            continue;
        }
        if process_single_frame(inner_rc, reactor, client_id, eventtime, &raw_frame) {
            state_potentially_changed = true;
        }
    }

    if should_close {
        close_client(inner_rc, reactor, client_id);
        return;
    }

    // Flush outgoing responses for this client.
    let flush_failed = {
        let mut inner = inner_rc.borrow_mut();
        if let Some(conn) = inner.clients.get_mut(client_id) {
            sync_client_write_interest(conn, reactor).is_err()
        } else {
            false
        }
    };
    if flush_failed {
        close_client(inner_rc, reactor, client_id);
        return;
    }

    if state_potentially_changed {
        broadcast_subscription_diffs(inner_rc, reactor, monotonic_sec());
    }
}

/// Process one `0x03`-delimited JSON request frame. Returns `true` if printer status may have changed.
fn process_single_frame(
    inner_rc: &Rc<RefCell<ServerInner>>,
    reactor: &mut Reactor,
    client_id: usize,
    eventtime: f64,
    raw_frame: &[u8],
) -> bool {
    let parsed: JsonValue = match serde_json::from_slice(raw_frame) {
        Ok(v) => v,
        Err(err) => {
            enqueue_reply(
                inner_rc,
                client_id,
                None,
                Err(format!("Invalid JSON frame: {}", err)),
            );
            return false;
        }
    };

    let Some(obj) = parsed.as_object() else {
        enqueue_reply(
            inner_rc,
            client_id,
            None,
            Err("WebRequest must be a JSON object".to_string()),
        );
        return false;
    };

    let req_id = obj.get("id").cloned().filter(|v| !v.is_null());
    let Some(method) = obj.get("method").and_then(|m| m.as_str()) else {
        enqueue_reply(
            inner_rc,
            client_id,
            req_id,
            Err("Missing string 'method' in WebRequest".to_string()),
        );
        return false;
    };

    let empty_params = JsonMap::new();
    let params = match obj.get("params") {
        None | Some(JsonValue::Null) => &empty_params,
        Some(JsonValue::Object(m)) => m,
        Some(_) => {
            enqueue_reply(
                inner_rc,
                client_id,
                req_id,
                Err("'params' must be a JSON object".to_string()),
            );
            return false;
        }
    };

    let mut mutated = false;
    let outcome: Result<JsonValue, String> = match method {
        "list_endpoints" => {
            let eps = inner_rc.borrow().dispatcher.list_endpoints();
            Ok(json!({ "endpoints": eps }))
        }
        "info" => {
            if let Some(ci) = params.get("client_info") {
                if let Some(conn) = inner_rc.borrow_mut().clients.get_mut(client_id) {
                    conn.client_info = Some(ci.clone());
                }
            }
            Ok(inner_rc.borrow().dispatcher.host_info_json())
        }
        "shakehands" => Ok(inner_rc.borrow().dispatcher.shakehands_json()),
        "emergency_stop" => {
            mutated = true;
            trigger_instant_estop(inner_rc, reactor, "Shutdown due to webhooks request");
            Ok(json!({}))
        }
        "force_stop_homing" => {
            let (stopped, resp) = inner_rc.borrow().dispatcher.force_stop_homing();
            if stopped {
                mutated = true;
                broadcast_gcode_output(
                    inner_rc,
                    reactor,
                    "!! Force stop homing triggered - move stopped",
                );
            }
            Ok(resp)
        }
        "zdown_force_stop" => {
            let (was_active, resp) = inner_rc.borrow().dispatcher.zdown_force_stop();
            if was_active {
                mutated = true;
            }
            Ok(resp)
        }
        "register_remote_method" => {
            let Some(remote_method) = params.get("remote_method").and_then(|v| v.as_str()) else {
                enqueue_reply(
                    inner_rc,
                    client_id,
                    req_id,
                    Err("Missing 'remote_method' string parameter".to_string()),
                );
                return false;
            };
            let template = params
                .get("response_template")
                .and_then(|v| v.as_object())
                .cloned()
                .unwrap_or_default();
            inner_rc
                .borrow_mut()
                .remote_methods
                .entry(remote_method.to_string())
                .or_default()
                .insert(client_id, template);
            Ok(json!({}))
        }
        "objects/list" => {
            let objs = inner_rc.borrow().telemetry_bridge.list_objects_cached();
            Ok(json!({ "objects": objs }))
        }
        "objects/query" | "objects/subscribe" => {
            let is_sub = method == "objects/subscribe";
            match parse_objects_filter_param(params) {
                Ok(requested) => {
                    let (fast, bridge) = {
                        let inner = inner_rc.borrow();
                        let b = Arc::clone(&inner.telemetry_bridge);
                        (b.load_fast_snapshot(), b)
                    };
                    let now = monotonic_sec().max(eventtime).max(fast.eventtime);
                    let status =
                        bridge.query_objects_filtered_from_snapshot(&fast, &requested, now);
                    if is_sub {
                        let mut tmpl = params
                            .get("response_template")
                            .and_then(|v| v.as_object())
                            .cloned()
                            .unwrap_or_default();
                        if tmpl.is_empty() {
                            tmpl.insert(
                                "method".to_string(),
                                JsonValue::String("notify_status_update".to_string()),
                            );
                        }
                        let mut last_sent = FxHashMap::default();
                        for (obj_k, obj_v) in &status {
                            if let Some(m) = obj_v.as_object() {
                                last_sent.insert(obj_k.clone(), m.clone());
                            }
                        }
                        if let Some(conn) = inner_rc.borrow_mut().clients.get_mut(client_id) {
                            conn.object_sub = Some(ClientSubscription {
                                requested,
                                last_sent,
                                response_template: tmpl,
                            });
                        }
                    }
                    Ok(json!({
                        "eventtime": now,
                        "status": JsonValue::Object(status),
                    }))
                }
                Err(e) => Err(e),
            }
        }
        "gcode/help" => Ok(inner_rc.borrow().telemetry_bridge.help_map_cached()),
        "gcode/script" => {
            let Some(script) = params.get("script").and_then(|v| v.as_str()) else {
                enqueue_reply(
                    inner_rc,
                    client_id,
                    req_id,
                    Err("Missing 'script' string parameter".to_string()),
                );
                return false;
            };
            let trimmed = script.trim();
            if trimmed.eq_ignore_ascii_case("M112") {
                mutated = true;
                trigger_instant_estop(inner_rc, reactor, "Shutdown due to M112 command");
                Ok(json!({}))
            } else {
                return submit_async_client_op(
                    inner_rc,
                    client_id,
                    req_id,
                    DispatcherOp::Script(script.to_string()),
                );
            }
        }
        "gcode/restart" => {
            mutated = true;
            inner_rc.borrow().dispatcher.request_instant_restart("restart");
            Ok(json!({}))
        }
        "gcode/firmware_restart" => {
            mutated = true;
            inner_rc
                .borrow()
                .dispatcher
                .request_instant_restart("firmware_restart");
            Ok(json!({}))
        }
        "gcode/subscribe_output" => {
            let mut tmpl = params
                .get("response_template")
                .and_then(|v| v.as_object())
                .cloned()
                .unwrap_or_default();
            if tmpl.is_empty() {
                tmpl.insert(
                    "method".to_string(),
                    JsonValue::String("notify_gcode_response".to_string()),
                );
            }
            if let Some(conn) = inner_rc.borrow_mut().clients.get_mut(client_id) {
                conn.gcode_output_template = Some(tmpl);
            }
            Ok(json!({}))
        }
        "pause_resume/pause" => {
            return submit_async_client_op(inner_rc, client_id, req_id, DispatcherOp::Pause);
        }
        "pause_resume/resume" => {
            return submit_async_client_op(inner_rc, client_id, req_id, DispatcherOp::Resume);
        }
        "pause_resume/cancel" => {
            return submit_async_client_op(inner_rc, client_id, req_id, DispatcherOp::Cancel);
        }
        "query_endstops/status" => {
            return submit_async_client_op(
                inner_rc,
                client_id,
                req_id,
                DispatcherOp::QueryEndstops,
            );
        }
        other => {
            let custom = inner_rc.borrow().dispatcher.lookup_endpoint(other);
            if let Some(handler) = custom {
                return submit_async_client_op(
                    inner_rc,
                    client_id,
                    req_id,
                    DispatcherOp::Custom {
                        handler,
                        params: params.clone(),
                    },
                );
            }
            Err(format!(
                "webhooks: No registered callback for path '{}'",
                other
            ))
        }
    };

    // Drain any console outputs (`// ...`) and `action_call_remote_method` events generated
    // during command execution strictly BEFORE enqueuing the RPC completion response!
    drain_pending_host_events(inner_rc, reactor);
    enqueue_reply(inner_rc, client_id, req_id, outcome);
    mutated
}

fn submit_async_client_op(
    inner_rc: &Rc<RefCell<ServerInner>>,
    client_id: usize,
    req_id: Option<JsonValue>,
    op: DispatcherOp,
) -> bool {
    let (dispatcher, replies, waker, notify_w_opt) = {
        let inner = inner_rc.borrow();
        (
            Arc::clone(&inner.dispatcher),
            Arc::clone(&inner.reply_queue),
            inner.notify_waker.clone(),
            inner.notify_fds.map(|(_, w)| w),
        )
    };
    let req_id_for_cb = req_id.clone();
    let send_res = dispatcher.submit_async(op, move |outcome| {
        replies.lock().unwrap().push(PendingRpcReply {
            client_id,
            req_id: req_id_for_cb,
            outcome,
            mutated: true,
        });
        if let Some(wfd) = notify_w_opt {
            signal_pipe_byte(wfd);
        }
        waker.wake();
    });
    if let Err(err) = send_res {
        enqueue_reply(inner_rc, client_id, req_id, Err(err));
    }
    false
}

fn trigger_instant_estop(
    inner_rc: &Rc<RefCell<ServerInner>>,
    reactor: &mut Reactor,
    reason: &str,
) {
    let handled_inline = inner_rc.borrow().dispatcher.trigger_instant_estop(reason);
    if !handled_inline {
        broadcast_gcode_output(inner_rc, reactor, &format!("!! {reason}"));
    }
}

fn drain_console_and_remote_queues(inner_rc: &Rc<RefCell<ServerInner>>, reactor: &mut Reactor) {
    let (lines, calls) = {
        let inner = inner_rc.borrow();
        let l: Vec<String> = {
            let mut g = inner.out_queue.lock().unwrap();
            std::mem::take(&mut *g)
        };
        let c: Vec<(String, JsonValue)> = {
            let mut g = inner.remote_queue.lock().unwrap();
            std::mem::take(&mut *g)
        };
        (l, c)
    };
    for line in lines {
        broadcast_gcode_output(inner_rc, reactor, &line);
    }
    for (method, kwargs) in calls {
        dispatch_remote_method(inner_rc, reactor, &method, &kwargs);
    }
}

fn drain_pending_host_events(inner_rc: &Rc<RefCell<ServerInner>>, reactor: &mut Reactor) {
    // 1. Always flush queued console lines and remote calls BEFORE RPC completion replies!
    drain_console_and_remote_queues(inner_rc, reactor);

    // 2. Drain any completed async `k2klippy-rpc` replies and flush their client sockets.
    let replies: Vec<PendingRpcReply> = {
        let inner = inner_rc.borrow();
        let mut g = inner.reply_queue.lock().unwrap();
        std::mem::take(&mut *g)
    };
    if replies.is_empty() {
        return;
    }
    drain_console_and_remote_queues(inner_rc, reactor);

    let mut any_mutated = false;
    let mut to_close = Vec::new();
    for rep in replies {
        any_mutated |= rep.mutated;
        let cid = rep.client_id;
        enqueue_reply(inner_rc, cid, rep.req_id, rep.outcome);
        let flush_failed = {
            let mut inner = inner_rc.borrow_mut();
            if let Some(conn) = inner.clients.get_mut(cid) {
                sync_client_write_interest(conn, reactor).is_err()
            } else {
                false
            }
        };
        if flush_failed {
            to_close.push(cid);
        }
    }
    for cid in to_close {
        close_client(inner_rc, reactor, cid);
    }
    if any_mutated {
        broadcast_subscription_diffs(inner_rc, reactor, monotonic_sec());
    }
}

fn enqueue_reply(
    inner_rc: &Rc<RefCell<ServerInner>>,
    client_id: usize,
    req_id: Option<JsonValue>,
    outcome: Result<JsonValue, String>,
) {
    let Some(id_val) = req_id else {
        return;
    };
    let payload = match outcome {
        Ok(res) => json!({
            "id": id_val,
            "result": res,
        }),
        Err(msg) => json!({
            "id": id_val,
            "error": {
                "error": "WebRequestError",
                "message": msg,
            }
        }),
    };
    if let Some(conn) = inner_rc.borrow_mut().clients.get_mut(client_id) {
        let _ = conn.enqueue_json(&payload);
    }
}

fn parse_objects_filter_param(
    params: &JsonMap<String, JsonValue>,
) -> Result<FxHashMap<String, Option<Vec<String>>>, String> {
    let Some(objs_obj) = params.get("objects").and_then(|v| v.as_object()) else {
        return Err("Missing or invalid 'objects' dictionary parameter".to_string());
    };
    let mut out = FxHashMap::default();
    for (obj_name, val) in objs_obj {
        match val {
            JsonValue::Null => {
                out.insert(obj_name.clone(), None);
            }
            JsonValue::Array(arr) => {
                // Klipper `webhooks.py` and Moonraker/`k2raker` treat an empty array `[]`
                // identically to `null` (all fields of the object).
                if arr.is_empty() {
                    out.insert(obj_name.clone(), None);
                } else {
                    let mut fields = Vec::with_capacity(arr.len());
                    for item in arr {
                        let Some(s) = item.as_str() else {
                            return Err(format!(
                                "Field filter on '{}' must contain strings",
                                obj_name
                            ));
                        };
                        fields.push(s.to_string());
                    }
                    out.insert(obj_name.clone(), Some(fields));
                }
            }
            _ => {
                return Err(format!(
                    "Invalid field filter for '{}' (expected null or array of strings)",
                    obj_name
                ));
            }
        }
    }
    Ok(out)
}

fn broadcast_subscription_diffs(
    inner_rc: &Rc<RefCell<ServerInner>>,
    reactor: &mut Reactor,
    eventtime: f64,
) {
    // Collect union of all subscribed object names first so we lock `GCodeHost` once.
    let union_names: Vec<String> = {
        let inner = inner_rc.borrow();
        let mut names: Vec<String> = Vec::new();
        for (_, conn) in &inner.clients {
            if let Some(ref sub) = conn.object_sub {
                for k in sub.requested.keys() {
                    if !names.contains(k) {
                        names.push(k.clone());
                    }
                }
            }
        }
        names
    };

    if union_names.is_empty() {
        return;
    }

    let full_snapshots: FxHashMap<String, JsonMap<String, JsonValue>> = {
        let (fast, bridge) = {
            let inner = inner_rc.borrow();
            let b = Arc::clone(&inner.telemetry_bridge);
            (b.load_fast_snapshot(), b)
        };
        let now = eventtime.max(fast.eventtime);
        let mut map = FxHashMap::default();
        for name in union_names {
            if let Some(JsonValue::Object(obj_map)) =
                bridge.query_object_from_snapshot(&fast, &name, now)
            {
                map.insert(name, obj_map);
            }
        }
        map
    };

    let mut to_close = Vec::new();
    {
        let mut inner = inner_rc.borrow_mut();
        for (cid, conn) in &mut inner.clients {
            let Some(ref mut sub) = conn.object_sub else {
                continue;
            };
            let mut client_diff = JsonMap::new();
            for (obj_name, fields_opt) in &sub.requested {
                let Some(cur_obj) = full_snapshots.get(obj_name) else {
                    continue;
                };
                let prev_entry = sub.last_sent.entry(obj_name.clone()).or_default();
                let mut obj_diff = JsonMap::new();

                match fields_opt {
                    None => {
                        for (field_k, field_v) in cur_obj {
                            // `estimated_print_time` ticks constantly with monotonic time; avoid
                            // spamming 4 Hz idle notifications when nothing else on toolhead changed.
                            if obj_name == "toolhead" && field_k == "estimated_print_time" {
                                continue;
                            }
                            if prev_entry.get(field_k) != Some(field_v) {
                                prev_entry.insert(field_k.clone(), field_v.clone());
                                obj_diff.insert(field_k.clone(), field_v.clone());
                            }
                        }
                    }
                    Some(fields) => {
                        for field_k in fields {
                            if let Some(field_v) = cur_obj.get(field_k) {
                                if prev_entry.get(field_k) != Some(field_v) {
                                    prev_entry.insert(field_k.clone(), field_v.clone());
                                    obj_diff.insert(field_k.clone(), field_v.clone());
                                }
                            }
                        }
                    }
                }

                if !obj_diff.is_empty() {
                    client_diff.insert(obj_name.clone(), JsonValue::Object(obj_diff));
                }
            }

            if !client_diff.is_empty() {
                let mut out_msg = sub.response_template.clone();
                out_msg.insert(
                    "params".to_string(),
                    json!({
                        "eventtime": eventtime,
                        "status": JsonValue::Object(client_diff),
                    }),
                );
                if !conn.enqueue_json(&JsonValue::Object(out_msg))
                    || sync_client_write_interest(conn, reactor).is_err()
                {
                    to_close.push(cid);
                }
            }
        }
    }

    for cid in to_close {
        close_client(inner_rc, reactor, cid);
    }
}

fn broadcast_gcode_output(
    inner_rc: &Rc<RefCell<ServerInner>>,
    reactor: &mut Reactor,
    line: &str,
) {
    let mut to_close = Vec::new();
    {
        let mut inner = inner_rc.borrow_mut();
        for (cid, conn) in &mut inner.clients {
            let Some(ref tmpl) = conn.gcode_output_template else {
                continue;
            };
            let mut out_msg = tmpl.clone();
            out_msg.insert("params".to_string(), json!({ "response": line }));
            if !conn.enqueue_json(&JsonValue::Object(out_msg))
                || sync_client_write_interest(conn, reactor).is_err()
            {
                to_close.push(cid);
            }
        }
    }
    for cid in to_close {
        close_client(inner_rc, reactor, cid);
    }
}

fn dispatch_remote_method(
    inner_rc: &Rc<RefCell<ServerInner>>,
    reactor: &mut Reactor,
    method: &str,
    kwargs: &JsonValue,
) {
    let targets: Vec<(usize, JsonMap<String, JsonValue>)> = {
        let inner = inner_rc.borrow();
        let Some(conn_map) = inner.remote_methods.get(method) else {
            broadcast_gcode_output(
                inner_rc,
                reactor,
                &format!("!! Remote method '{}' not registered", method),
            );
            return;
        };
        conn_map
            .iter()
            .map(|(&cid, tmpl)| (cid, tmpl.clone()))
            .collect()
    };

    let mut to_close = Vec::new();
    {
        let mut inner = inner_rc.borrow_mut();
        for (cid, mut tmpl) in targets {
            if let Some(conn) = inner.clients.get_mut(cid) {
                tmpl.insert("params".to_string(), kwargs.clone());
                if !conn.enqueue_json(&JsonValue::Object(tmpl))
                    || sync_client_write_interest(conn, reactor).is_err()
                {
                    to_close.push(cid);
                }
            }
        }
    }
    for cid in to_close {
        close_client(inner_rc, reactor, cid);
    }
}

fn read_system_hostname() -> String {
    if let Ok(s) = fs::read_to_string("/proc/sys/kernel/hostname") {
        let t = s.trim();
        if !t.is_empty() {
            return t.to_string();
        }
    }
    "k2plus".to_string()
}

fn read_system_cpu_info() -> String {
    if let Ok(cpuinfo) = fs::read_to_string("/proc/cpuinfo") {
        let mut cores = 0usize;
        let mut model = String::new();
        for line in cpuinfo.lines() {
            if line.starts_with("processor") {
                cores += 1;
            } else if model.is_empty()
                && (line.starts_with("model name") || line.starts_with("Hardware"))
            {
                if let Some((_, val)) = line.split_once(':') {
                    model = val.trim().to_string();
                }
            }
        }
        if !model.is_empty() {
            return format!("{} core {}", cores.max(1), model);
        }
    }
    "ARMv7 Processor".to_string()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::KlipperConfig;
    use std::sync::atomic::{AtomicU64, Ordering};
    use std::thread;
    use std::time::Duration;

    static UDS_SEQ: AtomicU64 = AtomicU64::new(1);

    fn send_etx_req(stream: &mut UnixStream, req: &JsonValue) {
        let mut bytes = serde_json::to_vec(req).unwrap();
        bytes.push(0x03);
        stream.write_all(&bytes).unwrap();
    }

    fn read_etx_frame(stream: &mut UnixStream, buf: &mut Vec<u8>) -> JsonValue {
        let mut tmp = [0u8; 4096];
        loop {
            if let Some(pos) = memchr(0x03, buf) {
                let frame: Vec<u8> = buf.drain(..pos).collect();
                buf.drain(..1);
                return serde_json::from_slice(&frame).unwrap();
            }
            let n = stream.read(&mut tmp).unwrap();
            assert!(n > 0, "unexpected EOF on UDS test client");
            buf.extend_from_slice(&tmp[..n]);
        }
    }

    #[test]
    fn serves_multiple_concurrent_uds_clients_and_remote_methods() {
        let seq = UDS_SEQ.fetch_add(1, Ordering::Relaxed);
        let uds_path = std::env::temp_dir().join(format!(
            "k2klippy_wh_test_{}_{}.sock",
            std::process::id(),
            seq
        ));

        let cfg = KlipperConfig::parse_str(
            r#"[printer]
kinematics: none
max_velocity: 300
max_accel: 3000

[gcode_macro FIRE_REMOTE]
gcode:
    { action_call_remote_method('set_lane_color', lane=1, color='FF00AA') }
"#,
            None,
        )
        .unwrap();

        let mut host = GCodeHost::new(cfg).unwrap();
        host.set_ready();
        let host_arc = Arc::new(Mutex::new(host));

        let mut reactor = Reactor::new().unwrap();
        GCodeHost::attach_reactor(&host_arc, &mut reactor);
        let waker = reactor.waker();
        let _server = WebhooksServer::bind_and_attach(
            &uds_path,
            Arc::clone(&host_arc),
            HostStartInfo::default(),
            &mut reactor,
        )
        .unwrap();

        struct StopGuard(ReactorWaker);
        impl Drop for StopGuard {
            fn drop(&mut self) {
                self.0.request_stop();
            }
        }

        let uds_for_client = uds_path.clone();
        let client_thread = thread::spawn(move || {
            let _stop_on_exit = StopGuard(waker);
            let mut c1 = UnixStream::connect(&uds_for_client).unwrap();
            let mut c2 = UnixStream::connect(&uds_for_client).unwrap();
            c1.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
            c2.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
            let mut b1 = Vec::new();
            let mut b2 = Vec::new();

            // Client 1 queries `info` & registers a remote method.
            send_etx_req(
                &mut c1,
                &json!({
                    "id": 1,
                    "method": "info",
                    "params": { "client_info": { "program": "k2raker", "version": "0.9.3" } }
                }),
            );
            let r1 = read_etx_frame(&mut c1, &mut b1);
            assert_eq!(r1["id"], 1);
            assert_eq!(r1["result"]["state"], "ready");

            send_etx_req(
                &mut c1,
                &json!({
                    "id": 2,
                    "method": "register_remote_method",
                    "params": {
                        "remote_method": "set_lane_color",
                        "response_template": { "method": "notify_remote_call" }
                    }
                }),
            );
            let r2 = read_etx_frame(&mut c1, &mut b1);
            assert_eq!(r2["id"], 2);

            // Client 2 subscribes to gcode output & queries `"print_stats": []` (empty array == all fields!)
            send_etx_req(
                &mut c2,
                &json!({
                    "id": 8,
                    "method": "gcode/subscribe_output",
                    "params": { "response_template": { "method": "out_line" } }
                }),
            );
            assert_eq!(read_etx_frame(&mut c2, &mut b2)["id"], 8);

            send_etx_req(
                &mut c2,
                &json!({
                    "id": 9,
                    "method": "objects/query",
                    "params": { "objects": { "print_stats": [] } }
                }),
            );
            let r_empty_arr = read_etx_frame(&mut c2, &mut b2);
            assert_eq!(r_empty_arr["id"], 9);
            assert_eq!(
                r_empty_arr["result"]["status"]["print_stats"]["state"],
                "standby"
            );

            // Client 2 runs `M115\nFIRE_REMOTE` via `gcode/script`: console output frame MUST
            // arrive strictly BEFORE the `{"id": 10, "result": {}}` completion reply!
            send_etx_req(
                &mut c2,
                &json!({
                    "id": 10,
                    "method": "gcode/script",
                    "params": { "script": "M115\nFIRE_REMOTE" }
                }),
            );
            let first_on_c2 = read_etx_frame(&mut c2, &mut b2);
            assert_eq!(
                first_on_c2["method"], "out_line",
                "gcode output must arrive strictly before gcode/script reply, got: {first_on_c2}"
            );
            assert!(first_on_c2["params"]["response"]
                .as_str()
                .unwrap()
                .contains("FIRMWARE_NAME:Klipper"));
            let second_on_c2 = read_etx_frame(&mut c2, &mut b2);
            assert_eq!(second_on_c2["id"], 10);

            // Client 1 receives the pushed `notify_remote_call` frame!
            let remote_push = read_etx_frame(&mut c1, &mut b1);
            assert_eq!(remote_push["method"], "notify_remote_call");
            assert_eq!(remote_push["params"]["lane"], 1);
            assert_eq!(remote_push["params"]["color"], "FF00AA");
        });

        reactor.run().unwrap();
        client_thread.join().unwrap();
    }
}
