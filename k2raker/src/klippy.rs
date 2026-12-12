//! `/tmp/klippy_uds` Unix Domain Socket (`0x03` ETX-framed JSON) bridge,
//! per-WebSocket-client status subscription multiplexer, priority `emergency_stop`
//! lane, and `/printer/*` endpoint helpers.

use std::fmt;
use std::io::{self, Read, Write};
use std::net::Shutdown;
use std::os::fd::{AsRawFd, RawFd};
use std::os::unix::net::UnixStream;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{mpsc, Arc, Condvar, Mutex, RwLock};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use memchr::memchr;
use rustc_hash::{FxHashMap, FxHashSet};
use serde::{Deserialize, Serialize};
use serde_json::{json, Map, Value};

use crate::data_store::{is_heater_or_temp_sensor_object, is_temperature_object, DataStore};
use crate::{
    ClientNotifyFn, NotifyFn, PrintStatsHook, RpcError, RpcResult, StopPipe, MOONRAKER_VERSION,
};

/// Klippy frame delimiter (`ETX`, `0x03`).
pub const KLIPPY_ETX: u8 = 0x03;

/// Maximum incoming frame buffer size (16 MiB) to bound memory on 512 MB ARMv7.
const MAX_FRAME_BUFFER_BYTES: usize = 16 * 1024 * 1024;

/// Default RPC timeout for normal Klippy queries (60s; long G-code scripts use 1 hour).
const DEFAULT_RPC_TIMEOUT: Duration = Duration::from_secs(60);
const GCODE_SCRIPT_TIMEOUT: Duration = Duration::from_secs(3600);
const HANDSHAKE_RPC_TIMEOUT: Duration = Duration::from_secs(10);
const ESTOP_RPC_TIMEOUT: Duration = Duration::from_secs(5);

/// Reconnect interval when `/tmp/klippy_uds` is absent or offline.
const RECONNECT_RETRY_INTERVAL: Duration = Duration::from_millis(600);

/// Startup `info` polling interval while Klippy reports `"state": "startup"`.
const STARTUP_POLL_INTERVAL: Duration = Duration::from_millis(1000);

/// Core Klipper status objects always subscribed by Moonraker when present.
const CORE_HOST_OBJECTS: &[&str] = &[
    "webhooks",
    "print_stats",
    "virtual_sdcard",
    "display_status",
    "toolhead",
    "gcode_move",
    "exclude_object",
    "pause_resume",
    "hark_cfs_slots",
];

/// Required Klipper objects checked for `/server/info` `missing_klippy_requirements`.
const REQUIRED_KLIPPY_OBJECTS: &[&str] = &["virtual_sdcard", "display_status", "pause_resume"];

/// Connection & firmware lifecycle state of Klippy.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum KlippyState {
    Disconnected,
    Startup,
    Ready,
    Error,
    Shutdown,
}

impl KlippyState {
    pub fn as_str(self) -> &'static str {
        match self {
            KlippyState::Disconnected => "disconnected",
            KlippyState::Startup => "startup",
            KlippyState::Ready => "ready",
            KlippyState::Error => "error",
            KlippyState::Shutdown => "shutdown",
        }
    }

    pub fn from_klippy_str(s: &str) -> Self {
        match s.trim().to_ascii_lowercase().as_str() {
            "ready" => KlippyState::Ready,
            "startup" => KlippyState::Startup,
            "shutdown" => KlippyState::Shutdown,
            "error" => KlippyState::Error,
            "disconnected" => KlippyState::Disconnected,
            _ => KlippyState::Startup,
        }
    }
}

impl fmt::Display for KlippyState {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// Per-object field filter (`None` = subscribe/query all fields; `Some(vec)` = specific fields).
pub type SubscriptionMap = FxHashMap<String, Option<Vec<String>>>;

struct BridgeState {
    connected: bool,
    handshake_complete: bool,
    state: KlippyState,
    state_message: String,
    klippy_info: Map<String, Value>,
    available_objects: Vec<String>,
    missing_reqs: Vec<String>,
    host_subscriptions: SubscriptionMap,
    client_subscriptions: FxHashMap<u64, SubscriptionMap>,
    subscription_cache: Map<String, Value>,
}

impl Default for BridgeState {
    fn default() -> Self {
        Self {
            connected: false,
            handshake_complete: false,
            state: KlippyState::Disconnected,
            state_message: "Klippy Disconnected".to_string(),
            klippy_info: Map::new(),
            available_objects: Vec::new(),
            missing_reqs: Vec::new(),
            host_subscriptions: FxHashMap::default(),
            client_subscriptions: FxHashMap::default(),
            subscription_cache: Map::new(),
        }
    }
}

/// Hook invoked whenever `hark_cfs_slots.lanes` updates over `/tmp/klippy_uds` or `ArcSwap`.
pub type LanesSyncHook = Arc<dyn Fn(&Map<String, Value>) + Send + Sync>;

/// Lifecycle or console event pushed directly from in-process `k2klippy` without UDS serialization.
#[derive(Debug, Clone)]
pub enum DirectBackendEvent {
    GcodeOutput(String),
    LifecycleChanged { epoch: u64, connected: bool },
}

/// Zero-IPC in-process Klippy backend trait (implemented in `k2bin` over `k2klippy::DirectKlippyHandle`).
pub trait DirectKlippyBackend: Send + Sync + 'static {
    fn is_connected(&self) -> bool;
    /// Wait-free `(generation_epoch, fast_seq, eventtime)` probe (`None` when stopped/restarting).
    fn telemetry_seq(&self) -> Option<(u64, u64, f64)>;
    fn register_wakeup(&self) -> mpsc::Receiver<()>;
    fn drain_events(&self) -> Vec<DirectBackendEvent>;
    fn host_info(&self) -> RpcResult<Value>;
    fn list_objects(&self) -> RpcResult<Vec<String>>;
    fn gcode_help(&self) -> RpcResult<Value>;
    fn list_endpoints(&self) -> RpcResult<Vec<String>>;
    fn query_objects(&self, req: &SubscriptionMap) -> RpcResult<(f64, Map<String, Value>)>;
    fn emergency_stop(&self) -> RpcResult<Value>;
    fn restart(&self) -> RpcResult<Value>;
    fn firmware_restart(&self) -> RpcResult<Value>;
    fn gcode_script(&self, script: &str) -> RpcResult<Value>;
    fn pause(&self) -> RpcResult<Value>;
    fn resume(&self) -> RpcResult<Value>;
    fn cancel(&self) -> RpcResult<Value>;
    fn call_endpoint(&self, method: &str, params: Value) -> RpcResult<Value>;
}

/// Multiplexed, non-blocking Klippy bridge (supports both `/tmp/klippy_uds` and zero-IPC in-process `ArcSwap`).
pub struct KlippyBridge {
    uds_path: PathBuf,
    direct: Option<Arc<dyn DirectKlippyBackend>>,
    direct_last_seq: Mutex<(u64, u64)>,
    data_store: Arc<DataStore>,
    notify: NotifyFn,
    client_notify: ClientNotifyFn,
    print_stats_hook: RwLock<Option<PrintStatsHook>>,
    lanes_sync_hook: RwLock<Option<LanesSyncHook>>,

    state: RwLock<BridgeState>,
    /// Protects multi-step `objects/subscribe` union recomputation + cache snapshot pruning.
    subscribe_op_lock: Mutex<()>,
    /// Active UDS writer stream; held ONLY for microsecond frame writes so `emergency_stop()`
    /// never waits behind long-running `gcode/script` RPCs.
    active_writer: Mutex<Option<Arc<Mutex<UnixStream>>>>,
    pending_requests: Mutex<FxHashMap<u64, mpsc::SyncSender<RpcResult<Value>>>>,
    next_request_id: AtomicU64,

    stopped: AtomicBool,
    stop_pipe: StopPipe,
    wake_mu: Mutex<bool>,
    wake_cv: Condvar,
    sup_handle: Mutex<Option<JoinHandle<()>>>,
}

impl KlippyBridge {
    /// Create and immediately start the background Klippy UDS supervisor thread.
    /// Never blocks startup even if `/tmp/klippy_uds` does not exist yet.
    pub fn new(
        uds_path: PathBuf,
        data_store: Arc<DataStore>,
        notify: NotifyFn,
        client_notify: ClientNotifyFn,
        print_stats_hook: Option<PrintStatsHook>,
    ) -> Arc<Self> {
        Self::new_with_hooks(uds_path, data_store, notify, client_notify, print_stats_hook, None)
    }

    /// Create and start `KlippyBridge` with optional `print_stats` and `hark_cfs_slots.lanes` hooks.
    pub fn new_with_hooks(
        uds_path: PathBuf,
        data_store: Arc<DataStore>,
        notify: NotifyFn,
        client_notify: ClientNotifyFn,
        print_stats_hook: Option<PrintStatsHook>,
        lanes_sync_hook: Option<LanesSyncHook>,
    ) -> Arc<Self> {
        let stop_pipe = StopPipe::new().expect("failed to create KlippyBridge StopPipe");
        let bridge = Arc::new(Self {
            uds_path,
            direct: None,
            direct_last_seq: Mutex::new((0, 0)),
            data_store,
            notify,
            client_notify,
            print_stats_hook: RwLock::new(print_stats_hook),
            lanes_sync_hook: RwLock::new(lanes_sync_hook),
            state: RwLock::new(BridgeState::default()),
            subscribe_op_lock: Mutex::new(()),
            active_writer: Mutex::new(None),
            pending_requests: Mutex::new(FxHashMap::default()),
            next_request_id: AtomicU64::new(1),
            stopped: AtomicBool::new(false),
            stop_pipe,
            wake_mu: Mutex::new(false),
            wake_cv: Condvar::new(),
            sup_handle: Mutex::new(None),
        });

        let weak = Arc::downgrade(&bridge);
        let handle = thread::Builder::new()
            .name("k2raker-klippy".to_string())
            .stack_size(256 * 1024)
            .spawn(move || supervisor_loop(weak))
            .expect("failed to spawn k2raker-klippy thread");

        *bridge.sup_handle.lock().unwrap_or_else(|e| e.into_inner()) = Some(handle);
        bridge
    }

    /// Create and start `KlippyBridge` in zero-IPC in-process mode backed directly by
    /// `DirectKlippyBackend` (`ArcSwap` telemetry snapshots + typed Rust channels, zero UDS sockets).
    pub fn new_direct_with_hooks(
        direct_backend: Arc<dyn DirectKlippyBackend>,
        data_store: Arc<DataStore>,
        notify: NotifyFn,
        client_notify: ClientNotifyFn,
        print_stats_hook: Option<PrintStatsHook>,
        lanes_sync_hook: Option<LanesSyncHook>,
    ) -> Arc<Self> {
        let stop_pipe = StopPipe::new().expect("failed to create KlippyBridge StopPipe");
        let bridge = Arc::new(Self {
            uds_path: PathBuf::new(),
            direct: Some(direct_backend),
            direct_last_seq: Mutex::new((0, 0)),
            data_store,
            notify,
            client_notify,
            print_stats_hook: RwLock::new(print_stats_hook),
            lanes_sync_hook: RwLock::new(lanes_sync_hook),
            state: RwLock::new(BridgeState::default()),
            subscribe_op_lock: Mutex::new(()),
            active_writer: Mutex::new(None),
            pending_requests: Mutex::new(FxHashMap::default()),
            next_request_id: AtomicU64::new(1),
            stopped: AtomicBool::new(false),
            stop_pipe,
            wake_mu: Mutex::new(false),
            wake_cv: Condvar::new(),
            sup_handle: Mutex::new(None),
        });

        let weak = Arc::downgrade(&bridge);
        let handle = thread::Builder::new()
            .name("k2raker-klippy".to_string())
            .stack_size(256 * 1024)
            .spawn(move || direct_supervisor_loop(weak))
            .expect("failed to spawn direct k2raker-klippy thread");

        *bridge.sup_handle.lock().unwrap_or_else(|e| e.into_inner()) = Some(handle);
        bridge
    }

    /// Install or replace the `print_stats` change hook (for `HistoryManager`).
    pub fn set_print_stats_hook(&self, hook: PrintStatsHook) {
        let mut guard = self
            .print_stats_hook
            .write()
            .unwrap_or_else(|e| e.into_inner());
        *guard = Some(hook);
    }

    /// Install or replace the `hark_cfs_slots.lanes` sync hook (for `Database` `"lane_data"`).
    pub fn set_lanes_sync_hook(&self, hook: LanesSyncHook) {
        {
            let mut guard = self
                .lanes_sync_hook
                .write()
                .unwrap_or_else(|e| e.into_inner());
            *guard = Some(Arc::clone(&hook));
        }
        let cached_lanes = {
            let st = self.state.read().unwrap_or_else(|e| e.into_inner());
            st.subscription_cache
                .get("hark_cfs_slots")
                .and_then(Value::as_object)
                .and_then(|m| m.get("lanes"))
                .and_then(Value::as_object)
                .cloned()
        };
        if let Some(lanes) = cached_lanes {
            hook(&lanes);
        }
    }

    /// Stop background UDS threads and close any open socket cleanly.
    pub fn stop(&self) {
        if self.stopped.swap(true, Ordering::SeqCst) {
            // Already stopping; still join if needed below.
        } else {
            self.stop_pipe.trigger();
            if let Some(writer_arc) = self
                .active_writer
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .as_ref()
                .cloned()
            {
                if let Ok(stream) = writer_arc.lock() {
                    let _ = stream.shutdown(Shutdown::Both);
                }
            }
            {
                let mut g = self.wake_mu.lock().unwrap_or_else(|e| e.into_inner());
                *g = true;
                self.wake_cv.notify_all();
            }
            self.fail_all_pending("Klippy bridge shutting down");
        }

        let handle_opt = self
            .sup_handle
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .take();
        if let Some(h) = handle_opt {
            if h.thread().id() != thread::current().id() {
                let _ = h.join();
            }
        }
    }

    /// Returns `true` if the Unix Domain Socket to Klippy is currently connected.
    pub fn is_connected(&self) -> bool {
        self.state
            .read()
            .unwrap_or_else(|e| e.into_inner())
            .connected
    }

    /// Current Klippy state (`"disconnected"`, `"startup"`, `"ready"`, `"error"`, `"shutdown"`).
    /// Reports `"startup"` while connected and still completing initial subscription handshake.
    pub fn klippy_state(&self) -> KlippyState {
        let st = self.state.read().unwrap_or_else(|e| e.into_inner());
        if st.connected && !st.handshake_complete {
            KlippyState::Startup
        } else {
            st.state
        }
    }

    /// Current human-readable Klippy state message.
    pub fn state_message(&self) -> String {
        self.state
            .read()
            .unwrap_or_else(|e| e.into_inner())
            .state_message
            .clone()
    }

    /// Missing Klipper config sections required for full Moonraker functionality.
    pub fn missing_klippy_requirements(&self) -> Vec<String> {
        self.state
            .read()
            .unwrap_or_else(|e| e.into_inner())
            .missing_reqs
            .clone()
    }

    /// Fetch a cached status object (e.g. `"print_stats"`, `"virtual_sdcard"`, `"extruder"`, `"heater_bed"`).
    pub fn cached_object(&self, name: &str) -> Option<Value> {
        self.state
            .read()
            .unwrap_or_else(|e| e.into_inner())
            .subscription_cache
            .get(name)
            .cloned()
    }

    /// Return a clone of the entire cached status map across subscribed Klippy objects.
    pub fn cached_status_snapshot(&self) -> Map<String, Value> {
        self.state
            .read()
            .unwrap_or_else(|e| e.into_inner())
            .subscription_cache
            .clone()
    }

    /// Register or replace a WebSocket client's `printer.objects.subscribe` filter,
    /// recompute the union subscription with Klippy, and return `{"eventtime": ..., "status": ...}`.
    pub fn subscribe_client<M>(&self, conn_id: u64, objects: M) -> RpcResult<Value>
    where
        M: IntoIterator<Item = (String, Option<Vec<String>>)>,
    {
        if !self.is_connected() {
            return Err(RpcError::klippy_not_ready("Klippy Host not connected"));
        }

        let requested: SubscriptionMap = objects.into_iter().collect();
        let _op_guard = self
            .subscribe_op_lock
            .lock()
            .unwrap_or_else(|e| e.into_inner());

        let union_map = {
            let st = self.state.read().unwrap_or_else(|e| e.into_inner());
            let mut union_sub = st.host_subscriptions.clone();
            for (&cid, csub) in &st.client_subscriptions {
                if cid != conn_id {
                    merge_subscription_maps(&mut union_sub, csub);
                }
            }
            merge_subscription_maps(&mut union_sub, &requested);
            union_sub
        };

        let (eventtime, all_status_owned);
        let all_status: &Map<String, Value> = if let Some(ref direct) = self.direct {
            let (et, map) = direct.query_objects(&union_map)?;
            eventtime = et;
            all_status_owned = map;
            &all_status_owned
        } else {
            let params = json!({
                "objects": subscription_map_to_json(&union_map),
                "response_template": { "method": "process_status_update" }
            });
            let raw = self.send_rpc_raw("objects/subscribe", params, DEFAULT_RPC_TIMEOUT)?;
            let res_obj = raw.as_object().ok_or_else(|| {
                RpcError::internal("Invalid objects/subscribe response from Klippy")
            })?;
            eventtime = res_obj
                .get("eventtime")
                .and_then(Value::as_f64)
                .unwrap_or(0.0);
            all_status_owned = res_obj
                .get("status")
                .and_then(Value::as_object)
                .cloned()
                .ok_or_else(|| {
                    RpcError::internal("Missing status in Klippy subscribe response")
                })?;
            &all_status_owned
        };

        // Diff against current cache, update cache, store client subscription, and prune snapshot.
        let mut status_diff = Map::new();
        let mut other_notifications: Vec<(u64, Value)> = Vec::new();
        let mut print_stats_for_hook: Option<Value> = None;

        {
            let mut st = self.state.write().unwrap_or_else(|e| e.into_inner());
            for (obj_name, fields_val) in all_status {
                let Some(fields_map) = fields_val.as_object() else {
                    continue;
                };
                if let Some(cached_obj) = st
                    .subscription_cache
                    .get(obj_name)
                    .and_then(Value::as_object)
                {
                    let mut obj_diff = Map::new();
                    for (k, v) in fields_map {
                        if let Some(prev) = cached_obj.get(k) {
                            if prev != v {
                                obj_diff.insert(k.clone(), v.clone());
                            }
                        }
                    }
                    if !obj_diff.is_empty() {
                        status_diff.insert(obj_name.clone(), Value::Object(obj_diff));
                    }
                }
                let cached_fields = filter_cache_exclusions(obj_name, fields_map);
                st.subscription_cache
                    .insert(obj_name.clone(), Value::Object(cached_fields));
            }

            if status_diff.contains_key("print_stats") {
                print_stats_for_hook = st.subscription_cache.get("print_stats").cloned();
            }

            if !status_diff.is_empty() {
                for (&other_id, other_sub) in &st.client_subscriptions {
                    if other_id == conn_id {
                        continue;
                    }
                    let filtered = filter_status_for_subscription(&status_diff, other_sub);
                    if !filtered.is_empty() {
                        other_notifications.push((other_id, Value::Object(filtered)));
                    }
                }
            }

            st.client_subscriptions.insert(conn_id, requested.clone());
        }

        self.data_store.update_from_status(all_status);

        if let Some(ps) = print_stats_for_hook {
            self.invoke_print_stats_hook(&ps);
        }
        for (cid, diff_val) in other_notifications {
            (self.client_notify)(cid, "notify_status_update", json!([diff_val, eventtime]));
        }

        let pruned = filter_status_for_subscription(all_status, &requested);
        Ok(json!({
            "eventtime": eventtime,
            "status": Value::Object(pruned),
        }))
    }

    /// Convenience JSON wrapper for `printer.objects.subscribe` taking `params.objects` directly.
    pub fn subscribe_client_json(
        &self,
        conn_id: u64,
        objects: &Map<String, Value>,
    ) -> RpcResult<Value> {
        let parsed = parse_objects_param_map(objects)?;
        self.subscribe_client(conn_id, parsed)
    }

    /// Remove a WebSocket client's subscriptions on disconnect.
    pub fn remove_client(&self, conn_id: u64) {
        let mut st = self.state.write().unwrap_or_else(|e| e.into_inner());
        st.client_subscriptions.remove(&conn_id);
    }

    /// `GET /printer/info` (`printer.info`)
    pub fn printer_info(&self) -> RpcResult<Value> {
        let raw = if let Some(ref direct) = self.direct {
            direct.host_info()?
        } else {
            self.send_rpc_raw("info", json!({}), DEFAULT_RPC_TIMEOUT)?
        };
        if let Some(obj) = raw.as_object() {
            let mut st = self.state.write().unwrap_or_else(|e| e.into_inner());
            st.klippy_info = obj.clone();
            if let Some(msg) = obj.get("state_message").and_then(Value::as_str) {
                st.state_message = msg.to_string();
            }
            if let Some(s) = obj.get("state").and_then(Value::as_str) {
                let parsed = KlippyState::from_klippy_str(s);
                if st.handshake_complete || parsed != KlippyState::Ready {
                    st.state = parsed;
                }
            }
        }
        Ok(raw)
    }

    /// High-priority `POST /printer/emergency_stop` (`printer.emergency_stop` / `M112`):
    /// in direct mode, triggers lock-free MCU & heater cutoff directly in memory; in UDS mode,
    /// writes `{"id": ..., "method": "emergency_stop", "params": {}}\x03` IMMEDIATELY to the
    /// UDS writer without queueing behind any long-running `gcode/script` RPC!
    pub fn emergency_stop(&self) -> RpcResult<Value> {
        if let Some(ref direct) = self.direct {
            let res = direct.emergency_stop()?;
            self.drain_direct_events(direct.as_ref());
            self.poll_direct_telemetry(direct.as_ref());
            return Ok(empty_obj_to_ok(res));
        }
        let writer_arc = self
            .active_writer
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone()
            .ok_or_else(|| RpcError::klippy_not_ready("Klippy Host not connected"))?;

        let req_id = self.next_request_id.fetch_add(1, Ordering::Relaxed);
        let (tx, rx) = mpsc::sync_channel(1);
        self.pending_requests
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .insert(req_id, tx);

        let payload = format!(
            "{{\"id\":{req_id},\"method\":\"emergency_stop\",\"params\":{{}}}}\x03"
        );
        let write_res = {
            let mut stream = writer_arc.lock().unwrap_or_else(|e| e.into_inner());
            stream
                .write_all(payload.as_bytes())
                .and_then(|_| stream.flush())
        };

        if let Err(e) = write_res {
            self.pending_requests
                .lock()
                .unwrap_or_else(|p| p.into_inner())
                .remove(&req_id);
            return Err(RpcError::klippy_not_ready(format!(
                "Klippy emergency_stop write failed: {e}"
            )));
        }

        match rx.recv_timeout(ESTOP_RPC_TIMEOUT) {
            Ok(Ok(val)) => Ok(empty_obj_to_ok(val)),
            Ok(Err(err)) => {
                if err.http_status == 503 {
                    // Klippy disconnected as part of shutdown; treat as success per Moonraker.
                    Ok(json!("ok"))
                } else {
                    Err(err)
                }
            }
            Err(_) => {
                self.pending_requests
                    .lock()
                    .unwrap_or_else(|p| p.into_inner())
                    .remove(&req_id);
                // Frame was already flushed to Klippy's socket buffer.
                Ok(json!("ok"))
            }
        }
    }

    /// `POST /printer/restart` (`printer.restart`)
    pub fn restart(&self) -> RpcResult<Value> {
        self.do_restart_command("gcode/restart", "RESTART")
    }

    /// `POST /printer/firmware_restart` (`printer.firmware_restart`)
    pub fn firmware_restart(&self) -> RpcResult<Value> {
        self.do_restart_command("gcode/firmware_restart", "FIRMWARE_RESTART")
    }

    fn do_restart_command(&self, endpoint: &str, fallback_gcode: &str) -> RpcResult<Value> {
        if !self.is_connected() {
            return Err(RpcError::klippy_not_ready("Klippy Host not connected"));
        }
        if let Some(ref direct) = self.direct {
            let res = if endpoint == "gcode/firmware_restart" {
                direct.firmware_restart()
            } else {
                direct.restart()
            };
            return match res {
                Ok(val) => Ok(empty_obj_to_ok(val)),
                Err(err) if err.http_status == 503 => Ok(json!("ok")),
                Err(err) => Err(err),
            };
        }
        match self.send_rpc_raw(endpoint, json!({}), DEFAULT_RPC_TIMEOUT) {
            Ok(val) => Ok(empty_obj_to_ok(val)),
            Err(err) if err.http_status == 503 => {
                // Klippy closed the UDS while restarting -> Moonraker returns `"ok"`.
                Ok(json!("ok"))
            }
            Err(err) if err.message.contains("No registered callback") => {
                match self.send_rpc_raw(
                    "gcode/script",
                    json!({ "script": fallback_gcode }),
                    DEFAULT_RPC_TIMEOUT,
                ) {
                    Ok(val) => Ok(empty_obj_to_ok(val)),
                    Err(e) if e.http_status == 503 => Ok(json!("ok")),
                    Err(e) => Err(e),
                }
            }
            Err(err) => Err(err),
        }
    }

    /// `GET /printer/objects/list` (`printer.objects.list`) -> `{"objects": [...]}`
    pub fn objects_list(&self) -> RpcResult<Value> {
        if let Some(ref direct) = self.direct {
            let objs = direct.list_objects()?;
            return Ok(json!({ "objects": objs }));
        }
        let raw = self.send_rpc_raw("objects/list", json!({}), DEFAULT_RPC_TIMEOUT)?;
        if raw.get("objects").is_some() {
            Ok(raw)
        } else {
            Err(RpcError::internal(
                "Invalid objects/list response received from Klippy",
            ))
        }
    }

    /// `GET /printer/objects/query` (`printer.objects.query`) -> `{"eventtime": ..., "status": {...}}`
    pub fn objects_query<M>(&self, query_map: M) -> RpcResult<Value>
    where
        M: IntoIterator<Item = (String, Option<Vec<String>>)>,
    {
        let map: SubscriptionMap = query_map.into_iter().collect();
        let raw = if let Some(ref direct) = self.direct {
            let (eventtime, status) = direct.query_objects(&map)?;
            json!({
                "eventtime": eventtime,
                "status": Value::Object(status),
            })
        } else {
            let params = json!({
                "objects": subscription_map_to_json(&map),
            });
            self.send_rpc_raw("objects/query", params, DEFAULT_RPC_TIMEOUT)?
        };
        if let Some(status_obj) = raw.get("status").and_then(Value::as_object) {
            // Preserve read-after-query causality when a client polls `printer.objects.query`
            // between Klippy's 250 ms subscription ticks (e.g. seeing `print_stats.state == "complete"`
            // and immediately issuing `DELETE /server/files/gcodes/<file>`).
            if let Some(ps_delta) = status_obj.get("print_stats").and_then(Value::as_object) {
                let filtered_delta = filter_cache_exclusions("print_stats", ps_delta);
                let ps_snapshot = {
                    let mut st = self.state.write().unwrap_or_else(|e| e.into_inner());
                    match st.subscription_cache.get_mut("print_stats") {
                        Some(Value::Object(existing)) => {
                            for (k, v) in filtered_delta {
                                existing.insert(k, v);
                            }
                        }
                        _ => {
                            st.subscription_cache
                                .insert("print_stats".to_string(), Value::Object(filtered_delta));
                        }
                    }
                    st.subscription_cache.get("print_stats").cloned()
                };
                if let Some(ps) = ps_snapshot {
                    self.invoke_print_stats_hook(&ps);
                }
            }
            Ok(raw)
        } else {
            Err(RpcError::internal(
                "Invalid objects/query response received from Klippy",
            ))
        }
    }

    /// Convenience JSON wrapper for `printer.objects.query` taking `params.objects` directly.
    pub fn objects_query_json(&self, objects: &Map<String, Value>) -> RpcResult<Value> {
        let parsed = parse_objects_param_map(objects)?;
        self.objects_query(parsed)
    }

    /// `POST /printer/gcode/script` (`printer.gcode.script`):
    /// records the command in `DataStore` and intercepts bare `M112` via priority `emergency_stop()`!
    pub fn gcode_script(&self, script: &str) -> RpcResult<Value> {
        if !self.is_connected() {
            return Err(RpcError::klippy_not_ready("Klippy Host not connected"));
        }
        if script.trim().is_empty() {
            return Ok(json!("ok"));
        }
        self.data_store.record_command(script);

        if script_contains_bare_m112(script) {
            return self.emergency_stop();
        }

        if let Some(ref direct) = self.direct {
            let raw = direct.gcode_script(script)?;
            self.drain_direct_events(direct.as_ref());
            self.poll_direct_telemetry(direct.as_ref());
            return Ok(empty_obj_to_ok(raw));
        }

        let raw = self.send_rpc_raw(
            "gcode/script",
            json!({ "script": script }),
            GCODE_SCRIPT_TIMEOUT,
        )?;
        Ok(empty_obj_to_ok(raw))
    }

    /// `GET /printer/gcode/help` (`printer.gcode.help`) -> `{ "<CMD>": "<desc>", ... }`
    pub fn gcode_help(&self) -> RpcResult<Value> {
        if let Some(ref direct) = self.direct {
            return direct.gcode_help();
        }
        self.send_rpc_raw("gcode/help", json!({}), DEFAULT_RPC_TIMEOUT)
    }

    /// `POST /printer/print/start` (`printer.print.start`):
    /// safely escapes `filename` for `SDCARD_PRINT_FILE FILENAME="..."`.
    pub fn print_start(&self, filename: &str) -> RpcResult<Value> {
        let trimmed = filename.trim().trim_start_matches('/');
        if trimmed.is_empty() {
            return Err(RpcError::bad_request("Missing required parameter 'filename'"));
        }
        if trimmed.contains('\n') || trimmed.contains('\r') || trimmed.contains('\0') {
            return Err(RpcError::bad_request(
                "Invalid control characters in 'filename'",
            ));
        }
        let escaped = trimmed.replace('\\', "\\\\").replace('"', "\\\"");
        let script = format!("SDCARD_PRINT_FILE FILENAME=\"{escaped}\"");
        self.gcode_script(&script)
    }

    /// `POST /printer/print/pause` (`printer.print.pause`) -> Klippy `pause_resume/pause`
    pub fn print_pause(&self) -> RpcResult<Value> {
        if let Some(ref direct) = self.direct {
            let raw = direct.pause()?;
            self.drain_direct_events(direct.as_ref());
            self.poll_direct_telemetry(direct.as_ref());
            return Ok(empty_obj_to_ok(raw));
        }
        let raw = self.send_rpc_raw("pause_resume/pause", json!({}), DEFAULT_RPC_TIMEOUT)?;
        Ok(empty_obj_to_ok(raw))
    }

    /// `POST /printer/print/resume` (`printer.print.resume`) -> Klippy `pause_resume/resume`
    pub fn print_resume(&self) -> RpcResult<Value> {
        if let Some(ref direct) = self.direct {
            let raw = direct.resume()?;
            self.drain_direct_events(direct.as_ref());
            self.poll_direct_telemetry(direct.as_ref());
            return Ok(empty_obj_to_ok(raw));
        }
        let raw = self.send_rpc_raw("pause_resume/resume", json!({}), DEFAULT_RPC_TIMEOUT)?;
        Ok(empty_obj_to_ok(raw))
    }

    /// `POST /printer/print/cancel` (`printer.print.cancel`) -> Klippy `pause_resume/cancel`
    pub fn print_cancel(&self) -> RpcResult<Value> {
        if let Some(ref direct) = self.direct {
            let raw = direct.cancel()?;
            self.drain_direct_events(direct.as_ref());
            self.poll_direct_telemetry(direct.as_ref());
            return Ok(empty_obj_to_ok(raw));
        }
        let raw = self.send_rpc_raw("pause_resume/cancel", json!({}), DEFAULT_RPC_TIMEOUT)?;
        Ok(empty_obj_to_ok(raw))
    }

    /// `GET /printer/query_endstops/status` (`printer.query_endstops.status`)
    pub fn query_endstops(&self) -> RpcResult<Value> {
        if let Some(ref direct) = self.direct {
            return direct.call_endpoint("query_endstops/status", json!({}));
        }
        self.send_rpc_raw("query_endstops/status", json!({}), DEFAULT_RPC_TIMEOUT)
    }

    /// Query registered Klippy webhook endpoints (`list_endpoints`).
    pub fn list_endpoints(&self) -> RpcResult<Value> {
        if let Some(ref direct) = self.direct {
            let eps = direct.list_endpoints()?;
            return Ok(json!({ "endpoints": eps }));
        }
        self.send_rpc_raw("list_endpoints", json!({}), DEFAULT_RPC_TIMEOUT)
    }

    /// Forward arbitrary Klippy webhook requests so K2 custom webhooks
    /// (`force_stop_homing`, `zdown_force_stop`, `shakehands`, `get_cx_fan_status`,
    /// `bed_mesh/dump_mesh`, etc.) work transparently.
    pub fn call_raw_klippy(&self, method: &str, params: Value) -> RpcResult<Value> {
        let clean = method.trim().trim_start_matches('/');
        if clean.is_empty() {
            return Err(RpcError::bad_request("Empty Klippy webhook method"));
        }
        if clean == "gcode/subscribe_output" || clean == "register_remote_method" {
            return Err(RpcError::forbidden(format!(
                "Endpoint '{clean}' is reserved for internal Moonraker-Klippy transport"
            )));
        }
        if clean == "emergency_stop" {
            return self.emergency_stop();
        }
        if clean == "gcode/script" {
            if let Some(script) = params.get("script").and_then(Value::as_str) {
                return self.gcode_script(script);
            }
        }
        let normalized_params = match params {
            Value::Null => json!({}),
            Value::Object(_) => params,
            _ => {
                return Err(RpcError::invalid_params(
                    "Klippy webhook params must be a JSON object",
                ));
            }
        };
        if let Some(ref direct) = self.direct {
            let raw = direct.call_endpoint(clean, normalized_params)?;
            self.drain_direct_events(direct.as_ref());
            self.poll_direct_telemetry(direct.as_ref());
            return Ok(empty_obj_to_ok(raw));
        }
        let raw = self.send_rpc_raw(clean, normalized_params, DEFAULT_RPC_TIMEOUT)?;
        Ok(empty_obj_to_ok(raw))
    }

    fn send_rpc_raw(&self, method: &str, params: Value, timeout: Duration) -> RpcResult<Value> {
        let writer_arc = self
            .active_writer
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone()
            .ok_or_else(|| RpcError::klippy_not_ready("Klippy Host not connected"))?;

        let req_id = self.next_request_id.fetch_add(1, Ordering::Relaxed);
        let (tx, rx) = mpsc::sync_channel(1);
        self.pending_requests
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .insert(req_id, tx);

        let req_json = json!({
            "id": req_id,
            "method": method,
            "params": params,
        });
        let mut encoded = serde_json::to_vec(&req_json)
            .map_err(|e| RpcError::internal(format!("Failed to serialize Klippy RPC: {e}")))?;
        encoded.push(KLIPPY_ETX);

        let write_res = {
            let mut stream = writer_arc.lock().unwrap_or_else(|e| e.into_inner());
            stream.write_all(&encoded).and_then(|_| stream.flush())
        };
        if let Err(e) = write_res {
            self.pending_requests
                .lock()
                .unwrap_or_else(|p| p.into_inner())
                .remove(&req_id);
            return Err(RpcError::klippy_not_ready(format!(
                "Klippy UDS write error: {e}"
            )));
        }

        match rx.recv_timeout(timeout) {
            Ok(res) => res,
            Err(mpsc::RecvTimeoutError::Timeout) => {
                self.pending_requests
                    .lock()
                    .unwrap_or_else(|p| p.into_inner())
                    .remove(&req_id);
                Err(RpcError::new(
                    504,
                    504,
                    format!("Timed out waiting for Klippy '{method}' response"),
                ))
            }
            Err(mpsc::RecvTimeoutError::Disconnected) => {
                self.pending_requests
                    .lock()
                    .unwrap_or_else(|p| p.into_inner())
                    .remove(&req_id);
                Err(RpcError::klippy_not_ready("Klippy Disconnected"))
            }
        }
    }

    fn handle_incoming_frame(&self, frame: &[u8]) {
        if frame.is_empty() {
            return;
        }
        let Ok(msg) = serde_json::from_slice::<Value>(frame) else {
            return;
        };
        let Some(obj) = msg.as_object() else {
            return;
        };

        if let Some(method) = obj.get("method").and_then(Value::as_str) {
            let params = obj.get("params").and_then(Value::as_object);
            match method {
                "process_gcode_response" => {
                    if let Some(line) = params
                        .and_then(|p| p.get("response"))
                        .and_then(Value::as_str)
                    {
                        self.data_store.record_response(line);
                        (self.notify)("notify_gcode_response", json!([line]));
                    }
                }
                "process_status_update" => {
                    if let Some(p) = params {
                        let eventtime = p
                            .get("eventtime")
                            .and_then(Value::as_f64)
                            .unwrap_or(0.0);
                        if let Some(status_obj) = p.get("status").and_then(Value::as_object) {
                            self.handle_status_update(eventtime, status_obj);
                        }
                    }
                }
                _ => {}
            }
            return;
        }

        // Response to an in-flight RPC (`id`)
        let Some(req_id) = obj.get("id").and_then(Value::as_u64) else {
            return;
        };
        let tx_opt = self
            .pending_requests
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .remove(&req_id);
        let Some(tx) = tx_opt else {
            return;
        };

        if let Some(result_val) = obj.get("result") {
            let _ = tx.send(Ok(result_val.clone()));
        } else {
            let err_msg = match obj.get("error") {
                Some(Value::String(s)) => s.clone(),
                Some(Value::Object(eobj)) => eobj
                    .get("message")
                    .and_then(Value::as_str)
                    .unwrap_or("Klippy WebRequestError")
                    .to_string(),
                _ => "Malformed Klippy Response".to_string(),
            };
            let _ = tx.send(Err(RpcError::bad_request(err_msg)));
        }
    }

    fn handle_status_update(&self, eventtime: f64, status_diff: &Map<String, Value>) {
        if status_diff.is_empty() {
            return;
        }

        let mut emit_shutdown = false;
        let mut print_stats_snapshot: Option<Value> = None;
        let mut per_client_pushes: Vec<(u64, Value)> = Vec::new();

        {
            let mut st = self.state.write().unwrap_or_else(|e| e.into_inner());
            for (obj_name, delta_val) in status_diff {
                let Some(delta_map) = delta_val.as_object() else {
                    continue;
                };
                let filtered_delta = filter_cache_exclusions(obj_name, delta_map);
                match st.subscription_cache.get_mut(obj_name) {
                    Some(Value::Object(existing)) => {
                        for (k, v) in filtered_delta {
                            existing.insert(k, v);
                        }
                    }
                    _ => {
                        st.subscription_cache
                            .insert(obj_name.clone(), Value::Object(filtered_delta));
                    }
                }
            }

            if let Some(wh) = status_diff.get("webhooks").and_then(Value::as_object) {
                if let Some(msg) = wh.get("state_message").and_then(Value::as_str) {
                    st.state_message = msg.to_string();
                }
                if let Some(s) = wh.get("state").and_then(Value::as_str) {
                    let new_state = KlippyState::from_klippy_str(s);
                    if new_state == KlippyState::Shutdown && st.state != KlippyState::Shutdown {
                        emit_shutdown = true;
                    }
                    if st.handshake_complete || new_state != KlippyState::Ready {
                        st.state = new_state;
                    }
                }
            }

            if status_diff.contains_key("print_stats") {
                print_stats_snapshot = st.subscription_cache.get("print_stats").cloned();
            }

            for (&conn_id, sub_map) in &st.client_subscriptions {
                let filtered = filter_status_for_subscription(status_diff, sub_map);
                if !filtered.is_empty() {
                    per_client_pushes.push((conn_id, Value::Object(filtered)));
                }
            }
        }

        self.data_store.update_from_status(status_diff);

        if let Some(lanes) = status_diff
            .get("hark_cfs_slots")
            .and_then(Value::as_object)
            .and_then(|m| m.get("lanes"))
            .and_then(Value::as_object)
        {
            self.invoke_lanes_sync_hook(lanes);
        }

        if let Some(ps) = print_stats_snapshot {
            self.invoke_print_stats_hook(&ps);
        }

        if emit_shutdown {
            (self.notify)("notify_klippy_shutdown", Value::Null);
        }

        for (conn_id, filtered_diff) in per_client_pushes {
            (self.client_notify)(
                conn_id,
                "notify_status_update",
                json!([filtered_diff, eventtime]),
            );
        }
    }

    fn invoke_print_stats_hook(&self, print_stats: &Value) {
        let hook_opt = self
            .print_stats_hook
            .read()
            .unwrap_or_else(|e| e.into_inner())
            .clone();
        if let Some(hook) = hook_opt {
            hook(print_stats);
        }
    }

    fn invoke_lanes_sync_hook(&self, lanes: &Map<String, Value>) {
        let hook_opt = self
            .lanes_sync_hook
            .read()
            .unwrap_or_else(|e| e.into_inner())
            .clone();
        if let Some(hook) = hook_opt {
            hook(lanes);
        }
    }

    fn fail_all_pending(&self, reason: &str) {
        let mut pending = self
            .pending_requests
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        for (_, tx) in pending.drain() {
            let _ = tx.send(Err(RpcError::klippy_not_ready(reason)));
        }
    }

    fn sleep_interruptible(&self, duration: Duration) -> bool {
        if self.stopped.load(Ordering::SeqCst) {
            return false;
        }
        let guard = self.wake_mu.lock().unwrap_or_else(|e| e.into_inner());
        if self.stopped.load(Ordering::SeqCst) {
            return false;
        }
        let _ = self
            .wake_cv
            .wait_timeout_while(guard, duration, |_| !self.stopped.load(Ordering::SeqCst));
        !self.stopped.load(Ordering::SeqCst)
    }

    fn note_direct_disconnected(&self) {
        let was_connected = {
            let mut st = self.state.write().unwrap_or_else(|e| e.into_inner());
            let prev = st.connected;
            st.connected = false;
            st.handshake_complete = false;
            st.state = KlippyState::Disconnected;
            st.state_message = "Klippy Disconnected".to_string();
            st.host_subscriptions.clear();
            st.subscription_cache.clear();
            prev
        };
        *self
            .direct_last_seq
            .lock()
            .unwrap_or_else(|e| e.into_inner()) = (0, 0);
        if was_connected && !self.stopped.load(Ordering::SeqCst) {
            (self.notify)("notify_klippy_disconnected", Value::Null);
        }
    }

    fn drain_direct_events(&self, backend: &dyn DirectKlippyBackend) {
        for ev in backend.drain_events() {
            match ev {
                DirectBackendEvent::GcodeOutput(line) => {
                    self.data_store.record_response(&line);
                    (self.notify)("notify_gcode_response", json!([line]));
                }
                DirectBackendEvent::LifecycleChanged { epoch, connected } => {
                    if !connected {
                        let cur_epoch = self
                            .direct_last_seq
                            .lock()
                            .unwrap_or_else(|e| e.into_inner())
                            .0;
                        if cur_epoch == 0 || cur_epoch == epoch {
                            self.note_direct_disconnected();
                        }
                    }
                }
            }
        }
    }

    fn poll_direct_telemetry(&self, backend: &dyn DirectKlippyBackend) {
        let Some((epoch, seq, _)) = backend.telemetry_seq() else {
            return;
        };
        let _op_guard = self
            .subscribe_op_lock
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        {
            let last = *self
                .direct_last_seq
                .lock()
                .unwrap_or_else(|e| e.into_inner());
            if last.0 != epoch || last.1 == seq {
                return;
            }
        }

        let union_sub = {
            let st = self.state.read().unwrap_or_else(|e| e.into_inner());
            if !st.connected || !st.handshake_complete {
                return;
            }
            let mut u = st.host_subscriptions.clone();
            for csub in st.client_subscriptions.values() {
                merge_subscription_maps(&mut u, csub);
            }
            u
        };
        if union_sub.is_empty() {
            return;
        }

        let Ok((eventtime, full_status)) = backend.query_objects(&union_sub) else {
            return;
        };

        let status_diff = {
            let st = self.state.read().unwrap_or_else(|e| e.into_inner());
            let mut diff = Map::new();
            for (obj_name, obj_val) in &full_status {
                let Some(fields_map) = obj_val.as_object() else {
                    continue;
                };
                let comparable = filter_cache_exclusions(obj_name, fields_map);
                match st
                    .subscription_cache
                    .get(obj_name)
                    .and_then(Value::as_object)
                {
                    None => {
                        if !comparable.is_empty() {
                            diff.insert(obj_name.clone(), Value::Object(comparable));
                        }
                    }
                    Some(cached_obj) => {
                        let mut obj_diff = Map::new();
                        for (field_k, field_v) in &comparable {
                            if obj_name == "toolhead" && field_k == "estimated_print_time" {
                                continue;
                            }
                            if cached_obj.get(field_k) != Some(field_v) {
                                obj_diff.insert(field_k.clone(), field_v.clone());
                            }
                        }
                        if !obj_diff.is_empty() {
                            diff.insert(obj_name.clone(), Value::Object(obj_diff));
                        }
                    }
                }
            }
            diff
        };

        *self
            .direct_last_seq
            .lock()
            .unwrap_or_else(|e| e.into_inner()) = (epoch, seq);
        drop(_op_guard);

        if !status_diff.is_empty() {
            self.handle_status_update(eventtime, &status_diff);
        }
    }
}

impl Drop for KlippyBridge {
    fn drop(&mut self) {
        self.stop();
    }
}

fn direct_supervisor_loop(weak: std::sync::Weak<KlippyBridge>) {
    let Some(init_bridge) = weak.upgrade() else {
        return;
    };
    let Some(backend) = init_bridge.direct.clone() else {
        return;
    };
    let wake_rx = backend.register_wakeup();
    drop(init_bridge);

    let mut active_epoch: Option<u64> = None;
    let mut last_poll_at = Instant::now() - Duration::from_secs(1);
    let mut next_1hz_tick = Instant::now() + Duration::from_secs(1);

    loop {
        let Some(bridge) = weak.upgrade() else {
            return;
        };
        if bridge.stopped.load(Ordering::SeqCst) {
            return;
        }

        bridge.drain_direct_events(backend.as_ref());

        match backend.telemetry_seq() {
            None => {
                if active_epoch.take().is_some() {
                    bridge.note_direct_disconnected();
                }
            }
            Some((epoch, seq, _)) => {
                if active_epoch != Some(epoch) {
                    if active_epoch.take().is_some() {
                        bridge.note_direct_disconnected();
                    }
                    if run_direct_handshake(&bridge, backend.as_ref(), epoch, seq) {
                        active_epoch = Some(epoch);
                        last_poll_at = Instant::now();
                        next_1hz_tick = Instant::now() + Duration::from_secs(1);
                    }
                } else {
                    let now = Instant::now();
                    if now.duration_since(last_poll_at) >= Duration::from_millis(100) {
                        bridge.poll_direct_telemetry(backend.as_ref());
                        last_poll_at = now;
                    }
                }
            }
        }

        let now = Instant::now();
        if now >= next_1hz_tick {
            if bridge.klippy_state() == KlippyState::Ready {
                bridge.data_store.tick_1hz();
            }
            next_1hz_tick = now + Duration::from_secs(1);
        }

        drop(bridge);
        let _ = wake_rx.recv_timeout(Duration::from_millis(50));
    }
}

fn run_direct_handshake(
    bridge: &KlippyBridge,
    backend: &dyn DirectKlippyBackend,
    epoch: u64,
    initial_seq: u64,
) -> bool {
    let Ok(info_val) = backend.host_info() else {
        return false;
    };
    let Some(info_obj) = info_val.as_object() else {
        return false;
    };
    let klippy_state = info_obj
        .get("state")
        .and_then(Value::as_str)
        .map(KlippyState::from_klippy_str)
        .unwrap_or(KlippyState::Startup);
    let state_msg = info_obj
        .get("state_message")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string();

    if klippy_state == KlippyState::Startup {
        let mut st = bridge.state.write().unwrap_or_else(|e| e.into_inner());
        st.connected = true;
        st.handshake_complete = false;
        st.klippy_info = info_obj.clone();
        st.state = KlippyState::Startup;
        if !state_msg.is_empty() {
            st.state_message = state_msg;
        }
        return false;
    }

    {
        let mut st = bridge.state.write().unwrap_or_else(|e| e.into_inner());
        st.connected = true;
        st.handshake_complete = false;
        st.klippy_info = info_obj.clone();
        if !state_msg.is_empty() {
            st.state_message = state_msg;
        }
        if klippy_state != KlippyState::Ready {
            st.state = klippy_state;
        } else {
            st.state = KlippyState::Startup;
        }
        st.host_subscriptions.clear();
        st.subscription_cache.clear();
    }

    if klippy_state != KlippyState::Ready {
        let mut host_sub = FxHashMap::default();
        host_sub.insert("webhooks".to_string(), None);
        if let Ok((_, init_status)) = backend.query_objects(&host_sub) {
            let mut st = bridge.state.write().unwrap_or_else(|e| e.into_inner());
            st.host_subscriptions = host_sub;
            for (k, v) in &init_status {
                if let Some(m) = v.as_object() {
                    st.subscription_cache
                        .insert(k.clone(), Value::Object(filter_cache_exclusions(k, m)));
                }
            }
            st.handshake_complete = true;
        }
        *bridge
            .direct_last_seq
            .lock()
            .unwrap_or_else(|e| e.into_inner()) = (epoch, initial_seq);
        if klippy_state == KlippyState::Shutdown {
            (bridge.notify)("notify_klippy_shutdown", Value::Null);
        }
        return true;
    }

    let Ok(available_objects) = backend.list_objects() else {
        return false;
    };
    let avail_set: FxHashSet<&str> = available_objects.iter().map(String::as_str).collect();
    let missing_reqs: Vec<String> = REQUIRED_KLIPPY_OBJECTS
        .iter()
        .filter(|&&req| !avail_set.contains(req))
        .map(|&s| s.to_string())
        .collect();

    let mut temp_sensors: Vec<String> = Vec::new();
    let mut temp_monitors: Vec<String> = Vec::new();
    if avail_set.contains("heaters") {
        let mut hreq = FxHashMap::default();
        hreq.insert("heaters".to_string(), None);
        if let Ok((_, qmap)) = backend.query_objects(&hreq) {
            if let Some(heaters_obj) = qmap.get("heaters").and_then(Value::as_object) {
                if let Some(arr) = heaters_obj.get("available_sensors").and_then(Value::as_array) {
                    temp_sensors = arr
                        .iter()
                        .filter_map(|v| v.as_str().map(ToString::to_string))
                        .collect();
                }
                if let Some(arr) = heaters_obj
                    .get("available_monitors")
                    .and_then(Value::as_array)
                {
                    temp_monitors = arr
                        .iter()
                        .filter_map(|v| v.as_str().map(ToString::to_string))
                        .collect();
                }
            }
        }
    }
    if temp_sensors.is_empty() && temp_monitors.is_empty() {
        for obj in &available_objects {
            if is_heater_or_temp_sensor_object(obj) {
                temp_sensors.push(obj.clone());
            }
        }
    }

    let mut host_sub: SubscriptionMap = FxHashMap::default();
    host_sub.insert("webhooks".to_string(), None);
    for &core in CORE_HOST_OBJECTS {
        if avail_set.contains(core) {
            host_sub.insert(core.to_string(), None);
        }
    }
    for s in &temp_sensors {
        host_sub.insert(s.clone(), None);
    }
    for m in &temp_monitors {
        host_sub.insert(m.clone(), None);
    }
    for obj in &available_objects {
        if is_temperature_object(obj) || obj.starts_with("heater_fan ") {
            host_sub.insert(obj.clone(), None);
        }
    }

    let _op_guard = bridge
        .subscribe_op_lock
        .lock()
        .unwrap_or_else(|e| e.into_inner());
    let union_sub = {
        let mut st = bridge.state.write().unwrap_or_else(|e| e.into_inner());
        st.available_objects = available_objects;
        st.missing_reqs = missing_reqs;
        st.host_subscriptions = host_sub.clone();
        let mut u = host_sub;
        for csub in st.client_subscriptions.values() {
            merge_subscription_maps(&mut u, csub);
        }
        u
    };

    let Ok((_, initial_status)) = backend.query_objects(&union_sub) else {
        return false;
    };

    let (initial_ps, initial_lanes) = {
        let mut st = bridge.state.write().unwrap_or_else(|e| e.into_inner());
        for (obj_name, fields_val) in &initial_status {
            if let Some(fields_map) = fields_val.as_object() {
                st.subscription_cache.insert(
                    obj_name.clone(),
                    Value::Object(filter_cache_exclusions(obj_name, fields_map)),
                );
            }
        }
        let ps = st.subscription_cache.get("print_stats").cloned();
        let lanes = st
            .subscription_cache
            .get("hark_cfs_slots")
            .and_then(Value::as_object)
            .and_then(|m| m.get("lanes"))
            .and_then(Value::as_object)
            .cloned();
        (ps, lanes)
    };
    bridge
        .data_store
        .configure_sensors(&temp_sensors, &temp_monitors, &initial_status);
    *bridge
        .direct_last_seq
        .lock()
        .unwrap_or_else(|e| e.into_inner()) = (epoch, initial_seq);
    drop(_op_guard);

    if let Some(ref lanes) = initial_lanes {
        bridge.invoke_lanes_sync_hook(lanes);
    }
    if let Some(ps) = initial_ps {
        bridge.invoke_print_stats_hook(&ps);
    }

    (bridge.notify)("notify_klippy_ready", Value::Null);
    {
        let mut st = bridge.state.write().unwrap_or_else(|e| e.into_inner());
        if st.connected {
            if st.state == KlippyState::Startup {
                st.state = KlippyState::Ready;
            }
            st.handshake_complete = true;
        }
    }
    true
}

fn supervisor_loop(weak: std::sync::Weak<KlippyBridge>) {
    loop {
        let Some(bridge) = weak.upgrade() else {
            return;
        };
        if bridge.stopped.load(Ordering::SeqCst) {
            return;
        }

        let stream = match UnixStream::connect(&bridge.uds_path) {
            Ok(s) => s,
            Err(_) => {
                let keep_going = bridge.sleep_interruptible(RECONNECT_RETRY_INTERVAL);
                drop(bridge);
                if !keep_going {
                    return;
                }
                continue;
            }
        };

        set_cloexec(stream.as_raw_fd());
        let reader_stream = match stream.try_clone() {
            Ok(rs) => rs,
            Err(_) => {
                let keep_going = bridge.sleep_interruptible(RECONNECT_RETRY_INTERVAL);
                drop(bridge);
                if !keep_going {
                    return;
                }
                continue;
            }
        };
        set_cloexec(reader_stream.as_raw_fd());

        // Connection established! Install active writer and spawn dedicated frame reader.
        let writer_arc = Arc::new(Mutex::new(stream));
        *bridge
            .active_writer
            .lock()
            .unwrap_or_else(|e| e.into_inner()) = Some(Arc::clone(&writer_arc));

        {
            let mut st = bridge.state.write().unwrap_or_else(|e| e.into_inner());
            st.connected = true;
            st.handshake_complete = false;
            st.state = KlippyState::Startup;
            st.state_message = "Printer is initializing".to_string();
            st.host_subscriptions.clear();
            st.subscription_cache.clear();
        }

        let (eof_tx, eof_rx) = mpsc::sync_channel::<()>(1);
        let rx_weak = Arc::downgrade(&bridge);
        let stop_fd = bridge.stop_pipe.read_fd();
        let rx_handle = thread::Builder::new()
            .name("k2raker-klippy-rx".to_string())
            .stack_size(256 * 1024)
            .spawn(move || {
                reader_loop(reader_stream, stop_fd, rx_weak);
                let _ = eof_tx.send(());
            })
            .ok();

        // Run Klippy handshake (`info` -> `gcode/subscribe_output` -> `objects/list` -> `objects/subscribe`).
        let handshake_ok = run_connection_handshake(&bridge, &eof_rx);

        if handshake_ok && !bridge.stopped.load(Ordering::SeqCst) {
            // Connection steady-state loop: drive 1 Hz DataStore temperature ring shift
            // until the reader thread signals UDS EOF or `bridge.stop()` is called.
            let mut next_tick = Instant::now() + Duration::from_secs(1);
            while !bridge.stopped.load(Ordering::SeqCst) {
                let now = Instant::now();
                let wait_dur = next_tick.saturating_duration_since(now);
                match eof_rx.recv_timeout(wait_dur) {
                    Ok(()) | Err(mpsc::RecvTimeoutError::Disconnected) => break,
                    Err(mpsc::RecvTimeoutError::Timeout) => {
                        if bridge.klippy_state() == KlippyState::Ready {
                            bridge.data_store.tick_1hz();
                        }
                        next_tick = Instant::now() + Duration::from_secs(1);
                    }
                }
            }
        } else if !bridge.stopped.load(Ordering::SeqCst) {
            // Ensure socket is closed if handshake aborted early.
            if let Ok(s) = writer_arc.lock() {
                let _ = s.shutdown(Shutdown::Both);
            }
        }

        if let Some(h) = rx_handle {
            let _ = h.join();
        }

        // Clean up disconnected session.
        *bridge
            .active_writer
            .lock()
            .unwrap_or_else(|e| e.into_inner()) = None;
        bridge.fail_all_pending("Klippy Disconnected");

        let was_stopping = bridge.stopped.load(Ordering::SeqCst);
        {
            let mut st = bridge.state.write().unwrap_or_else(|e| e.into_inner());
            st.connected = false;
            st.handshake_complete = false;
            st.state = KlippyState::Disconnected;
            st.state_message = "Klippy Disconnected".to_string();
            st.host_subscriptions.clear();
            st.subscription_cache.clear();
        }

        if !was_stopping {
            (bridge.notify)("notify_klippy_disconnected", Value::Null);
            let keep_going = bridge.sleep_interruptible(RECONNECT_RETRY_INTERVAL);
            drop(bridge);
            if !keep_going {
                return;
            }
        } else {
            return;
        }
    }
}

fn run_connection_handshake(bridge: &KlippyBridge, eof_rx: &mpsc::Receiver<()>) -> bool {
    // 1. Identify with `info` and poll while `state == "startup"`.
    let mut identified = false;
    let klippy_state = loop {
        if bridge.stopped.load(Ordering::SeqCst) {
            return false;
        }
        let params = if !identified {
            json!({
                "client_info": {
                    "program": "Moonraker",
                    "version": MOONRAKER_VERSION,
                }
            })
        } else {
            json!({})
        };

        let info_val = match bridge.send_rpc_raw("info", params, HANDSHAKE_RPC_TIMEOUT) {
            Ok(v) => v,
            Err(_) => return false,
        };
        identified = true;

        let Some(info_obj) = info_val.as_object() else {
            return false;
        };
        let parsed_state = info_obj
            .get("state")
            .and_then(Value::as_str)
            .map(KlippyState::from_klippy_str)
            .unwrap_or(KlippyState::Startup);
        let state_msg = info_obj
            .get("state_message")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();

        {
            let mut st = bridge.state.write().unwrap_or_else(|e| e.into_inner());
            st.klippy_info = info_obj.clone();
            if !state_msg.is_empty() {
                st.state_message = state_msg;
            }
            if parsed_state != KlippyState::Ready {
                st.state = parsed_state;
            }
        }

        if parsed_state != KlippyState::Startup {
            break parsed_state;
        }

        match eof_rx.recv_timeout(STARTUP_POLL_INTERVAL) {
            Ok(()) | Err(mpsc::RecvTimeoutError::Disconnected) => return false,
            Err(mpsc::RecvTimeoutError::Timeout) => continue,
        }
    };

    // 2. Subscribe to G-code console output (`process_gcode_response`).
    let _ = bridge.send_rpc_raw(
        "gcode/subscribe_output",
        json!({ "response_template": { "method": "process_gcode_response" } }),
        HANDSHAKE_RPC_TIMEOUT,
    );

    if klippy_state != KlippyState::Ready {
        // Subscribe to `webhooks` even in error/shutdown state so we track transitions.
        let mut host_sub = FxHashMap::default();
        host_sub.insert("webhooks".to_string(), None);
        {
            let mut st = bridge.state.write().unwrap_or_else(|e| e.into_inner());
            st.host_subscriptions = host_sub.clone();
        }
        let _ = bridge.send_rpc_raw(
            "objects/subscribe",
            json!({
                "objects": subscription_map_to_json(&host_sub),
                "response_template": { "method": "process_status_update" }
            }),
            HANDSHAKE_RPC_TIMEOUT,
        );
        if klippy_state == KlippyState::Shutdown {
            (bridge.notify)("notify_klippy_shutdown", Value::Null);
        }
        {
            let mut st = bridge.state.write().unwrap_or_else(|e| e.into_inner());
            if st.connected {
                st.handshake_complete = true;
            }
        }
        return true;
    }

    // 3. `state == "ready"`: fetch `objects/list`, discover heaters/sensors/fans, and subscribe!
    let available_objects: Vec<String> = match bridge.send_rpc_raw(
        "objects/list",
        json!({}),
        HANDSHAKE_RPC_TIMEOUT,
    ) {
        Ok(val) => val
            .get("objects")
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(|v| v.as_str().map(ToString::to_string))
                    .collect()
            })
            .unwrap_or_default(),
        Err(_) => return false,
    };

    let avail_set: FxHashSet<&str> = available_objects.iter().map(String::as_str).collect();
    let missing_reqs: Vec<String> = REQUIRED_KLIPPY_OBJECTS
        .iter()
        .filter(|&&req| !avail_set.contains(req))
        .map(|&s| s.to_string())
        .collect();

    // Discover `available_sensors` & `available_monitors` from `heaters` object if present,
    // falling back to object-name discovery when `heaters` is absent.
    let mut temp_sensors: Vec<String> = Vec::new();
    let mut temp_monitors: Vec<String> = Vec::new();
    if avail_set.contains("heaters") {
        if let Ok(qres) = bridge.send_rpc_raw(
            "objects/query",
            json!({ "objects": { "heaters": Value::Null } }),
            HANDSHAKE_RPC_TIMEOUT,
        ) {
            if let Some(heaters_obj) = qres
                .get("status")
                .and_then(|s| s.get("heaters"))
                .and_then(Value::as_object)
            {
                if let Some(arr) = heaters_obj.get("available_sensors").and_then(Value::as_array) {
                    temp_sensors = arr
                        .iter()
                        .filter_map(|v| v.as_str().map(ToString::to_string))
                        .collect();
                }
                if let Some(arr) = heaters_obj
                    .get("available_monitors")
                    .and_then(Value::as_array)
                {
                    temp_monitors = arr
                        .iter()
                        .filter_map(|v| v.as_str().map(ToString::to_string))
                        .collect();
                }
            }
        }
    }
    if temp_sensors.is_empty() && temp_monitors.is_empty() {
        for obj in &available_objects {
            if is_heater_or_temp_sensor_object(obj) {
                temp_sensors.push(obj.clone());
            }
        }
    }

    // Build host subscriptions: core objects + discovered sensors/monitors + fans.
    let mut host_sub: SubscriptionMap = FxHashMap::default();
    host_sub.insert("webhooks".to_string(), None);
    for &core in CORE_HOST_OBJECTS {
        if avail_set.contains(core) {
            host_sub.insert(core.to_string(), None);
        }
    }
    for s in &temp_sensors {
        host_sub.insert(s.clone(), None);
    }
    for m in &temp_monitors {
        host_sub.insert(m.clone(), None);
    }
    for obj in &available_objects {
        if is_temperature_object(obj) || obj.starts_with("heater_fan ") {
            host_sub.insert(obj.clone(), None);
        }
    }

    let _op_guard = bridge
        .subscribe_op_lock
        .lock()
        .unwrap_or_else(|e| e.into_inner());

    let union_sub = {
        let mut st = bridge.state.write().unwrap_or_else(|e| e.into_inner());
        st.available_objects = available_objects;
        st.missing_reqs = missing_reqs;
        st.host_subscriptions = host_sub.clone();

        let mut u = host_sub;
        for csub in st.client_subscriptions.values() {
            merge_subscription_maps(&mut u, csub);
        }
        u
    };

    let sub_res = match bridge.send_rpc_raw(
        "objects/subscribe",
        json!({
            "objects": subscription_map_to_json(&union_sub),
            "response_template": { "method": "process_status_update" }
        }),
        HANDSHAKE_RPC_TIMEOUT,
    ) {
        Ok(v) => v,
        Err(_) => return false,
    };

    let initial_status_opt = sub_res.get("status").and_then(Value::as_object);
    let mut initial_ps: Option<Value> = None;
    let mut initial_lanes: Option<Map<String, Value>> = None;

    if let Some(initial_status) = initial_status_opt {
        {
            let mut st = bridge.state.write().unwrap_or_else(|e| e.into_inner());
            for (obj_name, fields_val) in initial_status {
                if let Some(fields_map) = fields_val.as_object() {
                    st.subscription_cache.insert(
                        obj_name.clone(),
                        Value::Object(filter_cache_exclusions(obj_name, fields_map)),
                    );
                }
            }
            initial_ps = st.subscription_cache.get("print_stats").cloned();
            initial_lanes = st
                .subscription_cache
                .get("hark_cfs_slots")
                .and_then(Value::as_object)
                .and_then(|m| m.get("lanes"))
                .and_then(Value::as_object)
                .cloned();
        }
        bridge
            .data_store
            .configure_sensors(&temp_sensors, &temp_monitors, initial_status);
    }

    drop(_op_guard);

    if let Some(ref lanes) = initial_lanes {
        bridge.invoke_lanes_sync_hook(lanes);
    }

    if let Some(ps) = initial_ps {
        bridge.invoke_print_stats_hook(&ps);
    }

    (bridge.notify)("notify_klippy_ready", Value::Null);
    {
        let mut st = bridge.state.write().unwrap_or_else(|e| e.into_inner());
        if st.connected {
            if st.state == KlippyState::Startup {
                st.state = KlippyState::Ready;
            }
            st.handshake_complete = true;
        }
    }
    true
}

fn reader_loop(
    mut stream: UnixStream,
    stop_fd: RawFd,
    weak: std::sync::Weak<KlippyBridge>,
) {
    let uds_fd = stream.as_raw_fd();
    unsafe {
        let flags = libc::fcntl(uds_fd, libc::F_GETFL);
        if flags >= 0 {
            libc::fcntl(uds_fd, libc::F_SETFL, flags | libc::O_NONBLOCK);
        }
    }

    let mut buf: Vec<u8> = Vec::with_capacity(16 * 1024);
    let mut chunk = [0u8; 16 * 1024];

    loop {
        let mut pfds = [
            libc::pollfd {
                fd: uds_fd,
                events: libc::POLLIN | libc::POLLERR | libc::POLLHUP,
                revents: 0,
            },
            libc::pollfd {
                fd: stop_fd,
                events: libc::POLLIN,
                revents: 0,
            },
        ];

        let rc = unsafe { libc::poll(pfds.as_mut_ptr(), 2, 1000) };
        if rc < 0 {
            let err = io::Error::last_os_error();
            if err.kind() == io::ErrorKind::Interrupted {
                continue;
            }
            break;
        }
        if pfds[1].revents & libc::POLLIN != 0 {
            break;
        }
        if rc == 0 {
            if weak.upgrade().is_none() {
                break;
            }
            continue;
        }

        if pfds[0].revents & (libc::POLLIN | libc::POLLHUP | libc::POLLERR) != 0 {
            let mut hit_eof = false;
            loop {
                match stream.read(&mut chunk) {
                    Ok(0) => {
                        hit_eof = true;
                        break;
                    }
                    Ok(n) => {
                        if buf.len() + n > MAX_FRAME_BUFFER_BYTES {
                            // Corrupted / oversized frame exceeding 16 MiB cap; drop connection safely.
                            return;
                        }
                        buf.extend_from_slice(&chunk[..n]);
                    }
                    Err(ref e) if e.kind() == io::ErrorKind::WouldBlock => break,
                    Err(ref e) if e.kind() == io::ErrorKind::Interrupted => continue,
                    Err(_) => {
                        hit_eof = true;
                        break;
                    }
                }
            }

            if !buf.is_empty() {
                let Some(bridge) = weak.upgrade() else {
                    break;
                };
                let mut start = 0usize;
                while let Some(rel_pos) = memchr(KLIPPY_ETX, &buf[start..]) {
                    let end = start + rel_pos;
                    bridge.handle_incoming_frame(&buf[start..end]);
                    start = end + 1;
                }
                if start > 0 {
                    buf.drain(..start);
                }
            }

            if hit_eof {
                break;
            }
        }
    }
}

fn set_cloexec(fd: RawFd) {
    unsafe {
        let flags = libc::fcntl(fd, libc::F_GETFD);
        if flags >= 0 {
            libc::fcntl(fd, libc::F_SETFD, flags | libc::FD_CLOEXEC);
        }
    }
}

fn empty_obj_to_ok(val: Value) -> Value {
    match &val {
        Value::Null => Value::String("ok".to_string()),
        Value::Object(map) if map.is_empty() => Value::String("ok".to_string()),
        Value::String(s) if s.is_empty() => Value::String("ok".to_string()),
        _ => val,
    }
}

fn script_contains_bare_m112(script: &str) -> bool {
    for raw_line in script.lines() {
        let without_comment = match raw_line.find(';') {
            Some(idx) => &raw_line[..idx],
            None => raw_line,
        };
        if without_comment.trim().eq_ignore_ascii_case("M112") {
            return true;
        }
    }
    false
}

fn merge_subscription_maps(dst: &mut SubscriptionMap, src: &SubscriptionMap) {
    for (obj, fields_opt) in src {
        match dst.get_mut(obj) {
            Some(existing_opt) => match (existing_opt.as_mut(), fields_opt) {
                (None, _) => {}
                (_, None) => {
                    *existing_opt = None;
                }
                (Some(existing_vec), Some(new_vec)) => {
                    for f in new_vec {
                        if !existing_vec.iter().any(|e| e == f) {
                            existing_vec.push(f.clone());
                        }
                    }
                }
            },
            None => {
                dst.insert(obj.clone(), fields_opt.clone());
            }
        }
    }
}

fn subscription_map_to_json(map: &SubscriptionMap) -> Value {
    let mut out = Map::with_capacity(map.len());
    for (obj, fields_opt) in map {
        match fields_opt {
            None => {
                out.insert(obj.clone(), Value::Null);
            }
            Some(fields) => {
                let arr: Vec<Value> = fields.iter().map(|s| Value::String(s.clone())).collect();
                out.insert(obj.clone(), Value::Array(arr));
            }
        }
    }
    Value::Object(out)
}

fn filter_cache_exclusions(obj_name: &str, fields: &Map<String, Value>) -> Map<String, Value> {
    if obj_name == "configfile" {
        let mut copy = fields.clone();
        copy.remove("config");
        copy.remove("settings");
        copy
    } else {
        fields.clone()
    }
}

fn filter_status_for_subscription(
    status: &Map<String, Value>,
    sub: &SubscriptionMap,
) -> Map<String, Value> {
    let mut out = Map::new();
    for (obj_name, req_fields_opt) in sub {
        let Some(obj_val) = status.get(obj_name) else {
            continue;
        };
        let Some(obj_map) = obj_val.as_object() else {
            continue;
        };
        match req_fields_opt {
            None => {
                if !obj_map.is_empty() {
                    out.insert(obj_name.clone(), Value::Object(obj_map.clone()));
                }
            }
            Some(allowed_fields) => {
                let mut filtered_obj = Map::new();
                for f in allowed_fields {
                    if let Some(v) = obj_map.get(f) {
                        filtered_obj.insert(f.clone(), v.clone());
                    }
                }
                if !filtered_obj.is_empty() {
                    out.insert(obj_name.clone(), Value::Object(filtered_obj));
                }
            }
        }
    }
    out
}

/// Parse Moonraker's URL query-string object filter syntax
/// (e.g. `"print_stats&extruder=temperature,target&temperature_sensor%20motor_x_mcu=temperature"`).
pub fn parse_objects_query_string(qs: &str) -> SubscriptionMap {
    let trimmed = qs.trim().trim_start_matches('?');
    let mut map = SubscriptionMap::default();
    if trimmed.is_empty() {
        return map;
    }

    for part in trimmed.split('&') {
        if part.is_empty() {
            continue;
        }
        let (raw_key, raw_val_opt) = match part.split_once('=') {
            Some((k, v)) => (k, Some(v)),
            None => (part, None),
        };
        let obj_name = percent_decode(raw_key).trim().to_string();
        if obj_name.is_empty() {
            continue;
        }
        let fields_opt = match raw_val_opt {
            None | Some("") => None,
            Some(val_str) => {
                let fields: Vec<String> = val_str
                    .split(',')
                    .map(|f| percent_decode(f).trim().to_string())
                    .filter(|f| !f.is_empty())
                    .collect();
                if fields.is_empty() {
                    None
                } else {
                    Some(fields)
                }
            }
        };
        match map.get_mut(&obj_name) {
            Some(existing) => match (existing.as_mut(), fields_opt) {
                (None, _) => {}
                (_, None) => *existing = None,
                (Some(ev), Some(nv)) => {
                    for f in nv {
                        if !ev.contains(&f) {
                            ev.push(f);
                        }
                    }
                }
            },
            None => {
                map.insert(obj_name, fields_opt);
            }
        }
    }
    map
}

/// Validate and convert JSON-RPC `params.objects` (`{"print_stats": null, "extruder": ["temperature"]}`)
/// into a [`SubscriptionMap`].
pub fn parse_objects_param_map(map: &Map<String, Value>) -> RpcResult<SubscriptionMap> {
    let mut out = SubscriptionMap::default();
    for (obj_name, val) in map {
        match val {
            Value::Null => {
                out.insert(obj_name.clone(), None);
            }
            Value::Array(arr) => {
                if arr.is_empty() {
                    out.insert(obj_name.clone(), None);
                } else {
                    let mut fields = Vec::with_capacity(arr.len());
                    for item in arr {
                        let Some(s) = item.as_str() else {
                            return Err(RpcError::invalid_params(format!(
                                "Invalid field selector in object '{obj_name}'"
                            )));
                        };
                        fields.push(s.to_string());
                    }
                    out.insert(obj_name.clone(), Some(fields));
                }
            }
            _ => {
                return Err(RpcError::invalid_params(format!(
                    "Object '{obj_name}' selector must be null or an array of field names"
                )));
            }
        }
    }
    Ok(out)
}

fn percent_decode(input: &str) -> String {
    let bytes = input.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0usize;
    while i < bytes.len() {
        match bytes[i] {
            b'+' => {
                out.push(b' ');
                i += 1;
            }
            b'%' if i + 2 < bytes.len() => {
                if let (Some(hi), Some(lo)) = (hex_val(bytes[i + 1]), hex_val(bytes[i + 2])) {
                    out.push((hi << 4) | lo);
                    i += 3;
                } else {
                    out.push(b'%');
                    i += 1;
                }
            }
            b => {
                out.push(b);
                i += 1;
            }
        }
    }
    String::from_utf8_lossy(&out).into_owned()
}

fn hex_val(b: u8) -> Option<u8> {
    match b {
        b'0'..=b'9' => Some(b - b'0'),
        b'a'..=b'f' => Some(b - b'a' + 10),
        b'A'..=b'F' => Some(b - b'A' + 10),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;
    use std::os::unix::net::UnixListener;

    fn send_etx_json(stream: &Arc<Mutex<UnixStream>>, val: &Value) {
        let mut bytes = serde_json::to_vec(val).unwrap();
        bytes.push(KLIPPY_ETX);
        let mut g = stream.lock().unwrap();
        let _ = g.write_all(&bytes);
        let _ = g.flush();
    }

    #[test]
    fn parses_objects_query_string_with_bare_flags_and_percent_encoding() {
        let parsed = parse_objects_query_string(
            "?print_stats&extruder=temperature,target&temperature_sensor%20motor_x_mcu=temperature",
        );
        assert_eq!(parsed.get("print_stats"), Some(&None));
        assert_eq!(
            parsed.get("extruder"),
            Some(&Some(vec![
                "temperature".to_string(),
                "target".to_string()
            ]))
        );
        assert_eq!(
            parsed.get("temperature_sensor motor_x_mcu"),
            Some(&Some(vec!["temperature".to_string()]))
        );
    }

    #[test]
    fn end_to_end_mock_klippy_uds_multiplexer_estop_priority_and_webhooks() {
        let sock_dir = std::env::temp_dir().join(format!(
            "k2raker_klippy_test_{}_{}",
            std::process::id(),
            fastrand::u64(..)
        ));
        fs::create_dir_all(&sock_dir).unwrap();
        let uds_path = sock_dir.join("klippy_uds");

        let data_store = Arc::new(DataStore::new(60, 100));
        let broadcasts: Arc<Mutex<Vec<(String, Value)>>> = Arc::new(Mutex::new(Vec::new()));
        let client_msgs: Arc<Mutex<Vec<(u64, String, Value)>>> = Arc::new(Mutex::new(Vec::new()));
        let ps_updates: Arc<Mutex<Vec<Value>>> = Arc::new(Mutex::new(Vec::new()));

        let b_clone = Arc::clone(&broadcasts);
        let notify: NotifyFn = Arc::new(move |m, p| {
            b_clone.lock().unwrap().push((m.to_string(), p));
        });

        let c_clone = Arc::clone(&client_msgs);
        let client_notify: ClientNotifyFn = Arc::new(move |cid, m, p| {
            c_clone.lock().unwrap().push((cid, m.to_string(), p));
        });

        let ps_clone = Arc::clone(&ps_updates);
        let ps_hook: PrintStatsHook = Arc::new(move |ps| {
            ps_clone.lock().unwrap().push(ps.clone());
        });

        // 1. Start bridge BEFORE `/tmp/klippy_uds` exists -> must NOT block and start Disconnected!
        let bridge = KlippyBridge::new(
            uds_path.clone(),
            Arc::clone(&data_store),
            notify,
            client_notify,
            Some(ps_hook),
        );
        assert!(!bridge.is_connected());
        assert_eq!(bridge.klippy_state(), KlippyState::Disconnected);

        // 2. Spawn in-process mock Klippy speaking 0x03-framed JSON!
        let slow_gcode_started = Arc::new(AtomicBool::new(false));
        let estop_received_while_gcode_blocked = Arc::new(AtomicBool::new(false));
        let release_slow_gcode = Arc::new(AtomicBool::new(false));

        let slow_started_srv = Arc::clone(&slow_gcode_started);
        let estop_while_blocked_srv = Arc::clone(&estop_received_while_gcode_blocked);
        let release_slow_srv = Arc::clone(&release_slow_gcode);

        let listener = UnixListener::bind(&uds_path).unwrap();
        let mock_thread = thread::spawn(move || {
            let (mut raw_stream, _) = listener.accept().unwrap();
            let writer = Arc::new(Mutex::new(raw_stream.try_clone().unwrap()));
            let mut buf = Vec::new();
            let mut tmp = [0u8; 4096];
            let mut info_calls = 0u32;
            let slow_in_flight = Arc::new(AtomicBool::new(false));

            loop {
                let n = match raw_stream.read(&mut tmp) {
                    Ok(0) | Err(_) => break,
                    Ok(n) => n,
                };
                buf.extend_from_slice(&tmp[..n]);

                while let Some(pos) = memchr(KLIPPY_ETX, &buf) {
                    let frame: Vec<u8> = buf.drain(..=pos).collect();
                    let req: Value = serde_json::from_slice(&frame[..frame.len() - 1]).unwrap();
                    let id = req["id"].as_u64().unwrap();
                    let method = req["method"].as_str().unwrap();

                    match method {
                        "info" => {
                            info_calls += 1;
                            let state = if info_calls == 1 { "startup" } else { "ready" };
                            send_etx_json(
                                &writer,
                                &json!({
                                    "id": id,
                                    "result": {
                                        "state": state,
                                        "state_message": if state == "ready" { "Printer is ready" } else { "Starting..." },
                                        "hostname": "k2plus",
                                        "klipper_path": "/opt/k2-openklipper",
                                        "python_path": "/usr/bin/python3",
                                        "process_id": 184,
                                        "user_id": 0,
                                        "group_id": 0,
                                        "software_version": "v0.12.0-k2",
                                        "cpu_info": "2 core ARMv7"
                                    }
                                }),
                            );
                        }
                        "gcode/subscribe_output" => {
                            send_etx_json(&writer, &json!({ "id": id, "result": {} }));
                        }
                        "objects/list" => {
                            send_etx_json(
                                &writer,
                                &json!({
                                    "id": id,
                                    "result": {
                                        "objects": [
                                            "webhooks",
                                            "heaters",
                                            "extruder",
                                            "heater_bed",
                                            "temperature_sensor motor_x_mcu",
                                            "print_stats",
                                            "virtual_sdcard",
                                            "display_status",
                                            "pause_resume",
                                            "toolhead"
                                        ]
                                    }
                                }),
                            );
                        }
                        "objects/query" => {
                            send_etx_json(
                                &writer,
                                &json!({
                                    "id": id,
                                    "result": {
                                        "eventtime": 10.0,
                                        "status": {
                                            "heaters": {
                                                "available_heaters": ["extruder", "heater_bed"],
                                                "available_sensors": ["extruder", "heater_bed", "temperature_sensor motor_x_mcu"],
                                                "available_monitors": []
                                            }
                                        }
                                    }
                                }),
                            );
                        }
                        "objects/subscribe" => {
                            send_etx_json(
                                &writer,
                                &json!({
                                    "id": id,
                                    "result": {
                                        "eventtime": 11.0,
                                        "status": {
                                            "webhooks": {"state": "ready", "state_message": "Printer is ready", "can_force_stop_homing": true},
                                            "extruder": {"temperature": 210.0, "target": 210.0, "power": 0.5},
                                            "heater_bed": {"temperature": 60.0, "target": 60.0, "power": 0.3},
                                            "temperature_sensor motor_x_mcu": {"temperature": 37.5},
                                            "print_stats": {"state": "standby", "filename": ""},
                                            "toolhead": {"homed_axes": "xyz"}
                                        }
                                    }
                                }),
                            );
                        }
                        "gcode/script" => {
                            let script = req["params"]["script"].as_str().unwrap_or("").to_string();
                            if script == "G28_SLOW" {
                                slow_in_flight.store(true, Ordering::SeqCst);
                                slow_started_srv.store(true, Ordering::SeqCst);
                                let w_bg = Arc::clone(&writer);
                                let rel = Arc::clone(&release_slow_srv);
                                let sif = Arc::clone(&slow_in_flight);
                                thread::spawn(move || {
                                    while !rel.load(Ordering::SeqCst) {
                                        thread::sleep(Duration::from_millis(10));
                                    }
                                    sif.store(false, Ordering::SeqCst);
                                    send_etx_json(&w_bg, &json!({ "id": id, "result": {} }));
                                });
                            } else {
                                // Emit an action:prompt response line before replying!
                                send_etx_json(
                                    &writer,
                                    &json!({
                                        "method": "process_gcode_response",
                                        "params": { "response": format!("// action:prompt_begin Executed {script}") }
                                    }),
                                );
                                send_etx_json(&writer, &json!({ "id": id, "result": {} }));
                            }
                        }
                        "emergency_stop" => {
                            if slow_in_flight.load(Ordering::SeqCst) {
                                estop_while_blocked_srv.store(true, Ordering::SeqCst);
                            }
                            send_etx_json(&writer, &json!({ "id": id, "result": {} }));
                            // Push a status update transitioning webhooks to "shutdown"
                            send_etx_json(
                                &writer,
                                &json!({
                                    "method": "process_status_update",
                                    "params": {
                                        "eventtime": 25.0,
                                        "status": {
                                            "webhooks": {
                                                "state": "shutdown",
                                                "state_message": "Shutdown due to webhooks request"
                                            }
                                        }
                                    }
                                }),
                            );
                        }
                        "force_stop_homing" => {
                            send_etx_json(
                                &writer,
                                &json!({
                                    "id": id,
                                    "result": { "stopped": true, "message": "Homing stopped" }
                                }),
                            );
                        }
                        "shakehands" => {
                            send_etx_json(
                                &writer,
                                &json!({
                                    "id": id,
                                    "result": { "state": "ready", "shakehands_id": id }
                                }),
                            );
                        }
                        "pause_resume/pause" | "pause_resume/resume" | "pause_resume/cancel" => {
                            send_etx_json(&writer, &json!({ "id": id, "result": {} }));
                        }
                        "query_endstops/status" => {
                            send_etx_json(
                                &writer,
                                &json!({
                                    "id": id,
                                    "result": { "x": "open", "y": "open", "z": "TRIGGERED" }
                                }),
                            );
                        }
                        "push_test_diff" => {
                            send_etx_json(
                                &writer,
                                &json!({
                                    "method": "process_status_update",
                                    "params": {
                                        "eventtime": 15.5,
                                        "status": {
                                            "extruder": { "temperature": 215.25 },
                                            "print_stats": { "state": "printing", "filename": "benchy.gcode" }
                                        }
                                    }
                                }),
                            );
                            send_etx_json(&writer, &json!({ "id": id, "result": {} }));
                        }
                        "close_socket" => {
                            let _ = raw_stream.shutdown(Shutdown::Both);
                            if let Ok(w) = writer.lock() {
                                let _ = w.shutdown(Shutdown::Both);
                            }
                            return;
                        }
                        _ => {
                            send_etx_json(&writer, &json!({ "id": id, "result": {} }));
                        }
                    }
                }
            }
        });

        // Wait for bridge to automatically connect, poll past "startup", and reach "ready"!
        let deadline = Instant::now() + Duration::from_secs(5);
        while bridge.klippy_state() != KlippyState::Ready {
            assert!(Instant::now() < deadline, "bridge did not reach Ready");
            thread::sleep(Duration::from_millis(25));
        }
        // The very instant `klippy_state()` transitions to `Ready`, cache, temperature_store,
        // and `notify_klippy_ready` MUST already be populated (zero race window!).
        assert!(bridge.is_connected());
        assert_eq!(
            bridge.cached_object("extruder").unwrap()["temperature"],
            json!(210.0)
        );
        assert_eq!(
            data_store.get_temperature_store(false)["extruder"]["temperatures"],
            json!([210.0])
        );
        assert!(broadcasts
            .lock()
            .unwrap()
            .iter()
            .any(|(m, _)| m == "notify_klippy_ready"));

        // Verify per-client filtered subscription multiplexer:
        // Client 1 subscribes ONLY to `extruder.temperature`
        // Client 2 subscribes ONLY to `toolhead` (which won't change in `push_test_diff`)
        let mut sub1 = FxHashMap::default();
        sub1.insert(
            "extruder".to_string(),
            Some(vec!["temperature".to_string()]),
        );
        let snap1 = bridge.subscribe_client(101, sub1).unwrap();
        assert_eq!(snap1["status"]["extruder"]["temperature"], json!(210.0));
        assert!(snap1["status"]["extruder"].get("target").is_none());

        let mut sub2 = FxHashMap::default();
        sub2.insert("toolhead".to_string(), None);
        let snap2 = bridge.subscribe_client(202, sub2).unwrap();
        assert_eq!(snap2["status"]["toolhead"]["homed_axes"], json!("xyz"));

        // Trigger a status diff affecting `extruder.temperature` and `print_stats` (NOT `toolhead`)
        let _ = bridge.call_raw_klippy("push_test_diff", json!({})).unwrap();
        thread::sleep(Duration::from_millis(40));

        {
            let cmsgs = client_msgs.lock().unwrap();
            // Client 101 MUST receive `notify_status_update` with ONLY `extruder.temperature`!
            let c101: Vec<_> = cmsgs.iter().filter(|(id, _, _)| *id == 101).collect();
            assert_eq!(c101.len(), 1);
            assert_eq!(c101[0].1, "notify_status_update");
            assert_eq!(
                c101[0].2,
                json!([{"extruder": {"temperature": 215.25}}, 15.5])
            );
            // Client 202 MUST NOT be spammed because `toolhead` did not change!
            assert!(cmsgs.iter().all(|(id, _, _)| *id != 202));
        }
        // PrintStatsHook MUST have seen `"state": "printing"`!
        assert!(ps_updates
            .lock()
            .unwrap()
            .iter()
            .any(|ps| ps["state"] == "printing"));

        // Test `print_start` escaping & `// action:prompt_*` preservation
        assert_eq!(bridge.print_start("/my \"test\".gcode").unwrap(), json!("ok"));
        let gc_hist = data_store.get_gcode_store(None);
        let gc_arr = gc_hist["gcode_store"].as_array().unwrap();
        assert!(gc_arr.iter().any(|e| e["type"] == "command"
            && e["message"] == "SDCARD_PRINT_FILE FILENAME=\"my \\\"test\\\".gcode\""));
        assert!(gc_arr.iter().any(|e| e["type"] == "response"
            && e["message"]
                .as_str()
                .unwrap()
                .starts_with("// action:prompt_begin")));

        // Test K2 custom webhooks (`force_stop_homing`, `shakehands`) + `query_endstops`
        let fsh = bridge
            .call_raw_klippy("force_stop_homing", json!({}))
            .unwrap();
        assert_eq!(fsh["stopped"], json!(true));
        let sh = bridge.call_raw_klippy("shakehands", json!({})).unwrap();
        assert_eq!(sh["state"], json!("ready"));
        let es = bridge.query_endstops().unwrap();
        assert_eq!(es["z"], json!("TRIGGERED"));

        // Test high-priority `M112` / `emergency_stop` bypassing a blocked `gcode/script`!
        let b_bg = Arc::clone(&bridge);
        let slow_handle = thread::spawn(move || b_bg.gcode_script("G28_SLOW"));
        let wait_slow = Instant::now() + Duration::from_secs(2);
        while !slow_gcode_started.load(Ordering::SeqCst) {
            assert!(Instant::now() < wait_slow);
            thread::sleep(Duration::from_millis(5));
        }

        // Send bare `M112 ; panic` via `gcode_script` while `G28_SLOW` is blocked!
        let estop_res = bridge.gcode_script("  m112 ; emergency  ").unwrap();
        assert_eq!(estop_res, json!("ok"));
        assert!(estop_received_while_gcode_blocked.load(Ordering::SeqCst));

        release_slow_gcode.store(true, Ordering::SeqCst);
        assert_eq!(slow_handle.join().unwrap().unwrap(), json!("ok"));

        // Verify `notify_klippy_shutdown` was broadcast on webhooks shutdown transition!
        let wait_sd = Instant::now() + Duration::from_secs(2);
        while bridge.klippy_state() != KlippyState::Shutdown {
            assert!(Instant::now() < wait_sd);
            thread::sleep(Duration::from_millis(10));
        }
        assert!(broadcasts
            .lock()
            .unwrap()
            .iter()
            .any(|(m, _)| m == "notify_klippy_shutdown"));

        // Close mock Klippy socket and verify transition to Disconnected + `notify_klippy_disconnected`
        let _ = bridge.call_raw_klippy("close_socket", json!({}));
        mock_thread.join().unwrap();
        let _ = fs::remove_file(&uds_path);

        let wait_disc = Instant::now() + Duration::from_secs(2);
        while bridge.is_connected() {
            assert!(Instant::now() < wait_disc);
            thread::sleep(Duration::from_millis(15));
        }
        assert_eq!(bridge.klippy_state(), KlippyState::Disconnected);
        assert!(broadcasts
            .lock()
            .unwrap()
            .iter()
            .any(|(m, _)| m == "notify_klippy_disconnected"));

        bridge.stop();
        let _ = fs::remove_dir_all(&sock_dir);
    }

    #[test]
    fn objects_query_syncs_print_stats_cache_and_hook_before_returning() {
        use crate::database::Database;
        use crate::files::{FileManager, FileManagerOptions};
        use crate::history::HistoryManager;

        let tmp_dir = std::env::temp_dir().join(format!(
            "k2raker_klippy_causality_{}_{}",
            std::process::id(),
            fastrand::u64(..)
        ));
        fs::create_dir_all(tmp_dir.join("gcodes")).unwrap();
        let gcode_path = tmp_dir.join("gcodes").join("qemu_multi.gcode");
        fs::write(&gcode_path, b"G28\nM117 PRINT_FINISHED_OK\n").unwrap();
        let uds_path = tmp_dir.join("klippy_uds");

        let broadcasts: Arc<Mutex<Vec<(String, Value)>>> = Arc::new(Mutex::new(Vec::new()));
        let b_clone = Arc::clone(&broadcasts);
        let notify: NotifyFn = Arc::new(move |m, p| {
            b_clone.lock().unwrap().push((m.to_string(), p));
        });
        let client_notify: ClientNotifyFn = Arc::new(|_, _, _| {});

        let db = Database::open(&tmp_dir).unwrap();
        let history = HistoryManager::new(&tmp_dir, db.clone(), Arc::clone(&notify));
        let files = FileManager::new(
            &tmp_dir,
            db,
            Arc::clone(&notify),
            FileManagerOptions {
                enable_object_processing: false,
                queue_gcode_uploads: false,
                enable_config_write_access: true,
                enable_inotify: false,
            },
        )
        .unwrap();
        files.attach_history(&history);

        let listener = UnixListener::bind(&uds_path).unwrap();
        let mock_thread = thread::spawn(move || {
            let (mut raw_stream, _) = listener.accept().unwrap();
            let writer = Arc::new(Mutex::new(raw_stream.try_clone().unwrap()));
            let mut buf = Vec::new();
            let mut tmp = [0u8; 4096];

            loop {
                let n = match raw_stream.read(&mut tmp) {
                    Ok(0) | Err(_) => break,
                    Ok(n) => n,
                };
                buf.extend_from_slice(&tmp[..n]);

                while let Some(pos) = memchr(KLIPPY_ETX, &buf) {
                    let frame: Vec<u8> = buf.drain(..=pos).collect();
                    let req: Value = serde_json::from_slice(&frame[..frame.len() - 1]).unwrap();
                    let id = req["id"].as_u64().unwrap();
                    let method = req["method"].as_str().unwrap();

                    match method {
                        "info" => {
                            send_etx_json(
                                &writer,
                                &json!({
                                    "id": id,
                                    "result": {
                                        "state": "ready",
                                        "state_message": "Printer is ready",
                                        "hostname": "k2plus"
                                    }
                                }),
                            );
                        }
                        "gcode/subscribe_output" => {
                            send_etx_json(&writer, &json!({ "id": id, "result": {} }));
                        }
                        "objects/list" => {
                            send_etx_json(
                                &writer,
                                &json!({
                                    "id": id,
                                    "result": {
                                        "objects": ["webhooks", "print_stats", "virtual_sdcard"]
                                    }
                                }),
                            );
                        }
                        "objects/subscribe" => {
                            send_etx_json(
                                &writer,
                                &json!({
                                    "id": id,
                                    "result": {
                                        "eventtime": 1.0,
                                        "status": {
                                            "webhooks": { "state": "ready", "state_message": "Printer is ready" },
                                            "print_stats": {
                                                "state": "printing",
                                                "filename": "qemu_multi.gcode",
                                                "total_duration": 0.1,
                                                "print_duration": 0.1,
                                                "filament_used": 1.5
                                            },
                                            "virtual_sdcard": { "is_active": true, "progress": 0.5 }
                                        }
                                    }
                                }),
                            );
                        }
                        "objects/query" => {
                            // Simulates `virtual_sdcard` completing inside `<5 ms` BEFORE the 250 ms
                            // `process_status_update` UDS timer fires!
                            send_etx_json(
                                &writer,
                                &json!({
                                    "id": id,
                                    "result": {
                                        "eventtime": 1.05,
                                        "status": {
                                            "print_stats": {
                                                "state": "complete",
                                                "total_duration": 0.15,
                                                "print_duration": 0.14,
                                                "filament_used": 2.0
                                            },
                                            "virtual_sdcard": { "is_active": false, "progress": 1.0 }
                                        }
                                    }
                                }),
                            );
                        }
                        "push_delayed_complete_diff" => {
                            // Subsequent 250 ms subscription refresh arriving after `objects/query`.
                            send_etx_json(
                                &writer,
                                &json!({
                                    "method": "process_status_update",
                                    "params": {
                                        "eventtime": 1.25,
                                        "status": {
                                            "print_stats": {
                                                "state": "complete",
                                                "filename": "qemu_multi.gcode",
                                                "total_duration": 0.15,
                                                "print_duration": 0.14,
                                                "filament_used": 2.0
                                            }
                                        }
                                    }
                                }),
                            );
                            send_etx_json(&writer, &json!({ "id": id, "result": {} }));
                        }
                        "close_socket" => {
                            let _ = raw_stream.shutdown(Shutdown::Both);
                            return;
                        }
                        _ => {
                            send_etx_json(&writer, &json!({ "id": id, "result": {} }));
                        }
                    }
                }
            }
        });

        let data_store = Arc::new(DataStore::new(60, 100));
        let bridge = KlippyBridge::new(
            uds_path,
            data_store,
            notify,
            client_notify,
            Some(history.make_print_stats_hook()),
        );

        let deadline = Instant::now() + Duration::from_secs(5);
        while bridge.klippy_state() != KlippyState::Ready {
            assert!(Instant::now() < deadline, "bridge did not reach Ready");
            thread::sleep(Duration::from_millis(15));
        }

        // While `state == "printing"`, `DELETE /server/files/gcodes/qemu_multi.gcode` MUST return 403!
        assert_eq!(
            history.active_printing_filename().as_deref(),
            Some("qemu_multi.gcode")
        );
        let err = files
            .delete_file_by_path("gcodes/qemu_multi.gcode")
            .expect_err("active print delete must be rejected");
        assert_eq!(err.http_status, 403);

        // Client polls `GET /printer/objects/query?print_stats&virtual_sdcard` and observes `"complete"`
        // BEFORE any `process_status_update` frame arrives on the UDS!
        let qres = bridge
            .objects_query(parse_objects_query_string("?print_stats&virtual_sdcard"))
            .unwrap();
        assert_eq!(qres["status"]["print_stats"]["state"], json!("complete"));

        // Read-after-query causality: cache and HistoryManager MUST already be updated synchronously!
        let cached_ps = bridge.cached_object("print_stats").unwrap();
        assert_eq!(cached_ps["state"], json!("complete"));
        assert_eq!(cached_ps["filename"], json!("qemu_multi.gcode"));
        assert_eq!(history.active_printing_filename(), None);

        // Immediate `DELETE /server/files/gcodes/qemu_multi.gcode` MUST succeed (no stale 403)!
        let del_res = files
            .delete_file_by_path("gcodes/qemu_multi.gcode")
            .expect("delete immediately after objects_query complete must succeed");
        assert_eq!(del_res["action"], json!("delete_file"));
        assert!(!gcode_path.exists());

        // When the 250 ms `process_status_update` tick later arrives with `state == "complete"`,
        // `HistoryManager` MUST remain idempotent (exactly 1 completed job, 1 finished broadcast).
        let _ = bridge
            .call_raw_klippy("push_delayed_complete_diff", json!({}))
            .unwrap();
        thread::sleep(Duration::from_millis(30));

        let finished_notifications = broadcasts
            .lock()
            .unwrap()
            .iter()
            .filter(|(m, p)| m == "notify_history_changed" && p["action"] == "finished")
            .count();
        assert_eq!(finished_notifications, 1);

        let _ = bridge.call_raw_klippy("close_socket", json!({}));
        mock_thread.join().unwrap();
        bridge.stop();
        let _ = fs::remove_dir_all(&tmp_dir);
    }
}
