//! Unified JSON-RPC 2.0 (single & batch) and HTTP REST router for `k2raker`.

use std::fs::{self, File, OpenOptions};
use std::io::{self, Read};
use std::net::IpAddr;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use serde_json::{json, Map, Value};

use crate::config::MoonrakerConfig;
use crate::data_store::DataStore;
use crate::database::Database;
use crate::files::{FileManager, FileManagerOptions};
use crate::helix::HelixPrintManager;
use crate::history::{HistoryManager, JobQueueManager};
use crate::http::{
    parse_query_pairs, percent_decode, HttpApp, HttpRestResponse, RequestAuth, UploadRequest,
};
use crate::klippy::{
    parse_objects_query_string, DirectKlippyBackend, KlippyBridge, KlippyState, LanesSyncHook,
};
use crate::machine::{InProcessServiceHook, MachineManager, MachineOptions, ProcStatsSampler};
use crate::mdns::MdnsResponder;
use crate::octoprint::{parse_select_file_request, OctoJobCommand, OctoprintCompat, OctoprintSettings};
use crate::stubs::{
    AccessManager, AnnouncementsStub, DevicePowerStub, PersistApiKeyFn, UpdateManagerStub,
    DB_API_KEY_PATH,
};
use crate::ui_ipc::{AppRouterUiBackend, UiIpcServer, DEFAULT_UI_IPC_SOCKET};
use crate::webcams::WebcamManager;
use crate::ws::{WsDispatcher, WsHub};

pub use crate::{
    noop_client_notify, noop_notify, normalize_notify_params, ClientNotifyFn, NotifyFn,
    PrintStatsHook, RpcError, RpcResult, API_VERSION, API_VERSION_STRING, MOONRAKER_VERSION,
};

/// Server component list reported in `server.info` (`/server/info`).
/// Includes both `"webcams"` and `"webcam"` so both Moonraker 0.9.3 clients
/// (`moonrakerComponents.includes("webcam")`) and API 1.4.0 checks match.
pub const SERVER_COMPONENTS: &[&str] = &[
    "server",
    "file_manager",
    "machine",
    "database",
    "data_store",
    "proc_stats",
    "history",
    "octoprint_compat",
    "zeroconf",
    "authorization",
    "announcements",
    "update_manager",
    "webcam",
    "webcams",
    "job_queue",
    "helix_print",
];

/// Detailed material / temperature mismatch detected before starting a print job.
#[derive(Debug, Clone, PartialEq)]
pub struct PrintMaterialMismatch {
    pub filename: String,
    pub slot: String,
    pub file_material: String,
    pub slot_material: String,
    pub slot_name: String,
    pub file_extr_temp: f64,
    pub file_bed_temp: f64,
}

impl PrintMaterialMismatch {
    pub fn file_summary(&self) -> String {
        match (!self.file_material.is_empty(), self.file_extr_temp > 0.0 || self.file_bed_temp > 0.0) {
            (true, true) => format!("{} ({:.0}C/{:.0}C)", self.file_material, self.file_extr_temp, self.file_bed_temp),
            (true, false) => self.file_material.clone(),
            (false, true) => format!("{:.0}C/{:.0}C", self.file_extr_temp, self.file_bed_temp),
            (false, false) => "unknown material".to_string(),
        }
    }

    pub fn slot_summary(&self) -> String {
        if !self.slot_name.is_empty() && !self.slot_material.is_empty() {
            format!("{} ({})", self.slot_name, self.slot_material)
        } else if !self.slot_material.is_empty() {
            self.slot_material.clone()
        } else {
            "loaded filament".to_string()
        }
    }
}

/// Runtime construction options for [`AppRouter`].
#[derive(Clone)]
pub struct AppOptions {
    pub data_path: PathBuf,
    pub config: MoonrakerConfig,
    pub enable_inotify: bool,
    pub enable_mdns: bool,
    pub spawn_s6_watcher: bool,
    pub spawn_proc_stats: bool,
    pub shim_state_dir: Option<PathBuf>,
    pub s6_service_dir: Option<PathBuf>,
    pub board_identity_path: Option<PathBuf>,
    /// Optional zero-IPC in-process Klippy backend (`ArcSwap` + typed channels, zero `/tmp/klippy_uds`).
    pub direct_klippy: Option<Arc<dyn DirectKlippyBackend>>,
    /// Optional in-process service lifecycle hook for `"klipper"` and embedded `"k2busd"`.
    pub inprocess_service_hook: Option<Arc<dyn InProcessServiceHook>>,
    /// Optional binary local UI IPC socket path (`/run/k2raker-ui.sock`).
    pub ui_ipc_socket: Option<PathBuf>,
}

impl std::fmt::Debug for AppOptions {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("AppOptions")
            .field("data_path", &self.data_path)
            .field("config", &self.config)
            .field("enable_inotify", &self.enable_inotify)
            .field("enable_mdns", &self.enable_mdns)
            .field("spawn_s6_watcher", &self.spawn_s6_watcher)
            .field("spawn_proc_stats", &self.spawn_proc_stats)
            .field("shim_state_dir", &self.shim_state_dir)
            .field("s6_service_dir", &self.s6_service_dir)
            .field("board_identity_path", &self.board_identity_path)
            .field("has_direct_klippy", &self.direct_klippy.is_some())
            .field(
                "has_inprocess_service_hook",
                &self.inprocess_service_hook.is_some(),
            )
            .field("ui_ipc_socket", &self.ui_ipc_socket)
            .finish()
    }
}

impl AppOptions {
    pub fn for_daemon(data_path: PathBuf, config: MoonrakerConfig) -> Self {
        let enable_mdns = config.zeroconf_enabled;
        Self {
            data_path,
            config,
            enable_inotify: true,
            enable_mdns,
            spawn_s6_watcher: true,
            spawn_proc_stats: true,
            shim_state_dir: None,
            s6_service_dir: None,
            board_identity_path: None,
            direct_klippy: None,
            inprocess_service_hook: None,
            ui_ipc_socket: Some(PathBuf::from(DEFAULT_UI_IPC_SOCKET)),
        }
    }

    pub fn for_test(data_path: PathBuf, config: MoonrakerConfig) -> Self {
        Self {
            data_path,
            config,
            enable_inotify: true,
            enable_mdns: false,
            spawn_s6_watcher: false,
            spawn_proc_stats: false,
            shim_state_dir: None,
            s6_service_dir: None,
            board_identity_path: None,
            direct_klippy: None,
            inprocess_service_hook: None,
            ui_ipc_socket: None,
        }
    }
}

/// Integrated application state and unified JSON-RPC 2.0 + HTTP REST router.
pub struct AppRouter {
    pub data_path: PathBuf,
    pub ui_root: Option<PathBuf>,
    pub config: Arc<MoonrakerConfig>,
    pub ws_hub: Arc<WsHub>,
    pub db: Database,
    pub data_store: Arc<DataStore>,
    pub history: HistoryManager,
    pub job_queue: JobQueueManager,
    pub files: FileManager,
    pub helix: Arc<HelixPrintManager>,
    pub webcams: WebcamManager,
    pub klippy: Arc<KlippyBridge>,
    pub machine: Arc<MachineManager>,
    pub proc_stats: Arc<ProcStatsSampler>,
    pub octoprint: OctoprintCompat,
    pub update_mgr: UpdateManagerStub,
    pub announcements: Arc<AnnouncementsStub>,
    pub access: Arc<AccessManager>,
    pub mdns: std::sync::Mutex<Option<MdnsResponder>>,
    pub ui_ipc: std::sync::Mutex<Option<UiIpcServer>>,
}

impl AppRouter {
    pub fn new(opts: AppOptions) -> io::Result<Arc<Self>> {
        fs::create_dir_all(&opts.data_path)?;
        let _ = fs::create_dir_all(opts.data_path.join("config"));
        let _ = fs::create_dir_all(opts.data_path.join("database"));
        let _ = fs::create_dir_all(opts.data_path.join("comms"));

        let ws_hub = WsHub::new();
        let notify = ws_hub.notify_fn();
        let client_notify = ws_hub.client_notify_fn();

        let db = Database::open(&opts.data_path)?;

        // Load or generate persistent API key inside protected `"moonraker"` DB namespace
        let initial_api_key = db
            .get_raw("moonraker", DB_API_KEY_PATH)
            .and_then(|v| v.as_str().map(ToString::to_string));
        let db_for_key = db.clone();
        let persist_key_fn: PersistApiKeyFn = Arc::new(move |new_key: &str| {
            let _ = db_for_key.set_raw(
                "moonraker",
                DB_API_KEY_PATH,
                Value::String(new_key.to_string()),
            );
        });
        let access = Arc::new(AccessManager::new(
            opts.config.authorization.force_logins,
            initial_api_key,
            Some(persist_key_fn),
        ));

        let webcams = WebcamManager::new(&opts.data_path, db.clone(), Arc::clone(&notify))?;
        let data_store = Arc::new(DataStore::from_config(&opts.config.data_store));

        let history = HistoryManager::new(&opts.data_path, db.clone(), Arc::clone(&notify));
        let job_queue = JobQueueManager::new(&opts.data_path, Arc::clone(&notify), false);
        history.attach_job_queue(job_queue.clone());

        let fm_opts = FileManagerOptions {
            enable_object_processing: opts.config.file_manager.enable_object_processing,
            queue_gcode_uploads: opts.config.file_manager.queue_gcode_uploads,
            enable_config_write_access: opts.config.file_manager.enable_config_write_access,
            enable_inotify: opts.enable_inotify,
        };
        let files = FileManager::new(&opts.data_path, db.clone(), Arc::clone(&notify), fm_opts)?;
        files.attach_history(&history);
        job_queue.set_file_exists_checker(files.make_file_exists_fn());

        // Tee Klippy shutdown/disconnect events into `HistoryManager` & `HelixPrintManager` before WS broadcast
        let helix_slot: Arc<std::sync::RwLock<Option<Arc<HelixPrintManager>>>> =
            Arc::new(std::sync::RwLock::new(None));
        let ws_notify_for_klippy = Arc::clone(&notify);
        let hist_for_klippy = history.clone();
        let helix_for_klippy = Arc::clone(&helix_slot);
        let klippy_notify: NotifyFn = Arc::new(move |method: &str, params: Value| {
            if method == "notify_klippy_shutdown" {
                hist_for_klippy.on_klippy_shutdown();
            } else if method == "notify_klippy_disconnected" {
                hist_for_klippy.on_klippy_disconnect();
            }
            if let Some(ref hx) = *helix_for_klippy.read().unwrap() {
                hx.on_klippy_lifecycle(method);
            }
            ws_notify_for_klippy(method, params);
        });

        let hist_ps_hook = history.make_print_stats_hook();
        let helix_for_ps = Arc::clone(&helix_slot);
        let combined_ps_hook: PrintStatsHook = Arc::new(move |ps: &Value| {
            hist_ps_hook(ps);
            if let Some(ref hx) = *helix_for_ps.read().unwrap() {
                hx.on_print_stats_update(ps);
            }
        });

        let db_for_lanes = db.clone();
        let notify_for_lanes = Arc::clone(&notify);
        let lanes_hook: LanesSyncHook = Arc::new(move |lanes: &Map<String, Value>| {
            for (lane_key, lane_val) in lanes {
                let is_lane = lane_key.starts_with("lane")
                    && lane_key.len() > 4
                    && lane_key[4..].bytes().all(|b| b.is_ascii_digit());
                if !is_lane {
                    continue;
                }
                if db_for_lanes.get_raw("lane_data", lane_key).as_ref() != Some(lane_val)
                    && db_for_lanes
                        .set_raw("lane_data", lane_key, lane_val.clone())
                        .is_ok()
                {
                    notify_for_lanes(
                        "notify_database_changed",
                        json!({
                            "namespace": "lane_data",
                            "key": lane_key,
                            "value": lane_val,
                            "action": "post",
                        }),
                    );
                }
            }
        });

        let klippy = if let Some(direct_backend) = opts.direct_klippy {
            KlippyBridge::new_direct_with_hooks(
                direct_backend,
                Arc::clone(&data_store),
                klippy_notify,
                client_notify,
                Some(combined_ps_hook),
                Some(lanes_hook),
            )
        } else {
            KlippyBridge::new_with_hooks(
                opts.config.server.klippy_uds_address.clone(),
                Arc::clone(&data_store),
                klippy_notify,
                client_notify,
                Some(combined_ps_hook),
                Some(lanes_hook),
            )
        };

        let helix = HelixPrintManager::new(
            &opts.data_path,
            files.clone(),
            history.clone(),
            Arc::clone(&klippy),
            db.clone(),
        );
        *helix_slot.write().unwrap() = Some(Arc::clone(&helix));

        // Remove per-client Klippy status subscriptions automatically on WS disconnect
        let klippy_for_disc = Arc::clone(&klippy);
        ws_hub.set_disconnect_hook(Arc::new(move |conn_id| {
            klippy_for_disc.remove_client(conn_id);
        }));

        // Wire `JobQueueManager` print starter to `KlippyBridge`
        let klippy_for_q_start = Arc::clone(&klippy);
        let hist_for_q_start = history.clone();
        let klippy_for_q_can = Arc::clone(&klippy);
        let hist_for_q_can = history.clone();
        job_queue.set_print_starter(
            Arc::new(move |fname: &str| {
                hist_for_q_start.set_next_job_user("_TRUSTED_USER_");
                klippy_for_q_start.print_start(fname).map(|_| ())
            }),
            Arc::new(move || {
                klippy_for_q_can.klippy_state() == KlippyState::Ready
                    && hist_for_q_can.active_printing_filename().is_none()
            }),
        );

        let mach_opts = MachineOptions {
            data_path: opts.data_path.clone(),
            provider: opts.config.machine.provider.clone(),
            shutdown_action: opts.config.machine.shutdown_action.clone(),
            shim_state_dir: opts.shim_state_dir,
            s6_service_dir: opts.s6_service_dir,
            board_identity_path: opts.board_identity_path,
            spawn_watcher: opts.spawn_s6_watcher,
            inprocess_hook: opts.inprocess_service_hook,
        };
        let machine = MachineManager::with_options(mach_opts, Arc::clone(&notify));

        let ws_for_proc = Arc::clone(&ws_hub);
        let ws_count_fn: Arc<dyn Fn() -> usize + Send + Sync> =
            Arc::new(move || ws_for_proc.count());
        let proc_stats = if opts.spawn_proc_stats {
            ProcStatsSampler::new(Arc::clone(&notify), ws_count_fn)
        } else {
            let s = Arc::new(ProcStatsSampler::new_unstarted(
                Arc::clone(&notify),
                ws_count_fn,
            ));
            s.sample_once(false);
            s
        };

        let octoprint = OctoprintCompat::new(OctoprintSettings::default());
        let update_mgr = UpdateManagerStub::new(opts.config.update_manager.channel.clone());
        let announcements = Arc::new(AnnouncementsStub::new(
            opts.config.announcements_subscriptions.clone(),
        ));

        let mdns = if opts.enable_mdns && opts.config.zeroconf_enabled {
            Some(MdnsResponder::start(
                opts.config.mdns_hostname.as_deref(),
                opts.config.server.port,
                None,
            ))
        } else {
            None
        };

        let ui_root = opts
            .config
            .server
            .effective_ui_root()
            .map(|p| fs::canonicalize(&p).unwrap_or(p));

        let router = Arc::new(Self {
            data_path: opts.data_path,
            ui_root,
            config: Arc::new(opts.config),
            ws_hub,
            db,
            data_store,
            history,
            job_queue,
            files,
            helix,
            webcams,
            klippy,
            machine,
            proc_stats,
            octoprint,
            update_mgr,
            announcements,
            access,
            mdns: std::sync::Mutex::new(mdns),
            ui_ipc: std::sync::Mutex::new(None),
        });

        if let Some(ui_sock) = opts.ui_ipc_socket {
            let is_default_run_sock = ui_sock == PathBuf::from(DEFAULT_UI_IPC_SOCKET);
            let backend = Arc::new(AppRouterUiBackend::new(Arc::downgrade(&router)));
            match UiIpcServer::start(ui_sock.clone(), backend) {
                Ok(server) => {
                    *router.ui_ipc.lock().unwrap() = Some(server);
                }
                Err(e) if is_default_run_sock && e.kind() == io::ErrorKind::PermissionDenied => {
                    eprintln!(
                        "k2raker: warning: cannot bind {} ({e}); binary UI IPC disabled",
                        ui_sock.display()
                    );
                }
                Err(e) => return Err(e),
            }
        }

        Ok(router)
    }

    /// Cleanly stop all background threads and persist any active job shutdown state.
    pub fn shutdown(&self) {
        if let Some(srv) = self.ui_ipc.lock().unwrap().take() {
            srv.stop();
        }
        if let Some(m) = self.mdns.lock().unwrap().take() {
            m.stop();
        }
        self.proc_stats.stop();
        self.machine.stop();
        self.files.stop();
        self.klippy.stop();
        self.history.on_server_exit();
    }

    /// Update the printer's hostname (persisting `/etc/hostname` + live kernel hostname)
    /// and restart mDNS advertisement under `<hostname>.local` if active.
    pub fn set_hostname(&self, raw: &str) -> RpcResult<String> {
        let host = self.machine.set_hostname(raw)?;
        let mut guard = self.mdns.lock().unwrap();
        if let Some(prev) = guard.take() {
            prev.stop();
            *guard = Some(MdnsResponder::start(
                Some(host.as_str()),
                self.config.server.port,
                None,
            ));
        }
        Ok(host)
    }

    pub fn is_ip_trusted(&self, ip: IpAddr) -> bool {
        !self.config.authorization.force_logins && self.config.authorization.is_trusted_ip(ip)
    }

    pub fn build_server_info(&self) -> Value {
        json!({
            "klippy_connected": self.klippy.is_connected(),
            "klippy_state": self.klippy.klippy_state().as_str(),
            "components": SERVER_COMPONENTS,
            "failed_components": [],
            "registered_directories": self.files.registered_directories(),
            "warnings": [],
            "websocket_count": self.ws_hub.count(),
            "moonraker_version": MOONRAKER_VERSION,
            "missing_klippy_requirements": self.klippy.missing_klippy_requirements(),
            "api_version": API_VERSION,
            "api_version_string": API_VERSION_STRING,
        })
    }

    /// Execute a single Moonraker JSON-RPC 2.0 method (`conn_id = Some(id)` on WebSocket,
    /// `None` on HTTP).
    pub fn dispatch_method(
        &self,
        method: &str,
        params: &Value,
        raw_query: Option<&str>,
        conn_id: Option<u64>,
        client_ip: IpAddr,
        is_trusted: bool,
    ) -> RpcResult<Value> {
        match method {
            // --- Core Server ---
            "server.info" => Ok(self.build_server_info()),
            "server.config" => Ok(self.config.to_server_config_json()),
            "server.restart" => self.machine.restart_moonraker(),
            "server.websocket.id" => {
                let id = conn_id.ok_or_else(|| {
                    RpcError::bad_request("server.websocket.id requires a WebSocket connection")
                })?;
                Ok(json!({ "websocket_id": id }))
            }
            "server.connection.identify" => {
                let id = conn_id.ok_or_else(|| {
                    RpcError::bad_request(
                        "server.connection.identify requires a WebSocket connection",
                    )
                })?;
                let client_name = get_str(params, "client_name").unwrap_or_default();
                let version = get_str(params, "version").unwrap_or_default();
                let client_type = get_str(params, "type").unwrap_or_default();
                let url = get_str(params, "url").unwrap_or_default();
                self.ws_hub
                    .identify_client(id, client_name, version, client_type, url);
                Ok(json!({ "connection_id": id }))
            }
            "server.temperature_store" => {
                let incl = get_bool(params, "include_monitors", false)?;
                Ok(self.data_store.get_temperature_store(incl))
            }
            "server.gcode_store" => {
                let count = get_opt_usize(params, "count")?;
                Ok(self.data_store.get_gcode_store(count))
            }
            "server.logs.rollover" | "server.files.rollover_logs" => {
                self.files.rollover_logs(params)
            }

            // --- HelixPrint (`server.helix.*`) ---
            "server.helix.status" => Ok(self.helix.status()),
            "server.helix.3mf_conversions" => Ok(self.helix.conversions_3mf()),
            "server.helix.analysis" => self.helix.analysis(params),
            "server.helix.print_modified" => self.helix.print_modified(params),
            "server.helix.print_edited" => self.helix.print_edited(params),
            "server.helix.storage" => self.helix.storage(),
            "server.helix.storage_cleanup" => self.helix.storage_cleanup(params),
            "server.helix.journal" => Ok(self.helix.journal(params)),

            // --- Klippy / Printer ---
            "printer.info" => self.klippy.printer_info(),
            "printer.emergency_stop" => self.klippy.emergency_stop(),
            "printer.restart" => self.klippy.restart(),
            "printer.firmware_restart" => self.klippy.firmware_restart(),
            "printer.objects.list" => self.klippy.objects_list(),
            "printer.objects.query" => {
                if let Some(objs) = params.get("objects").and_then(Value::as_object) {
                    self.klippy.objects_query_json(objs)
                } else if let Some(qs) = raw_query.filter(|s| !s.is_empty()) {
                    let mut qmap = parse_objects_query_string(qs);
                    strip_meta_query_keys(&mut qmap);
                    self.klippy.objects_query(qmap)
                } else {
                    self.klippy.objects_query(std::iter::empty())
                }
            }
            "printer.objects.subscribe" => {
                let target_conn = match conn_id {
                    Some(id) => id,
                    None => get_opt_u64(params, "connection_id")?.ok_or_else(|| {
                        RpcError::bad_request("Missing 'connection_id' for objects.subscribe")
                    })?,
                };
                if let Some(objs) = params.get("objects").and_then(Value::as_object) {
                    self.klippy.subscribe_client_json(target_conn, objs)
                } else if let Some(qs) = raw_query.filter(|s| !s.is_empty()) {
                    let mut qmap = parse_objects_query_string(qs);
                    strip_meta_query_keys(&mut qmap);
                    self.klippy.subscribe_client(target_conn, qmap)
                } else {
                    self.klippy
                        .subscribe_client(target_conn, std::iter::empty())
                }
            }
            "printer.query_endstops.status" => self.klippy.query_endstops(),
            "printer.gcode.script" => {
                let script = get_req_str(params, "script")?;
                self.klippy.gcode_script(script)
            }
            "printer.gcode.help" => self.klippy.gcode_help(),
            "printer.print.start" => {
                let filename = get_req_str(params, "filename")?;
                let force = params
                    .get("force")
                    .and_then(Value::as_bool)
                    .unwrap_or(false);
                if !force {
                    if let Some(mm) = self.check_print_material_mismatch(filename) {
                        return Err(self.notify_and_reject_material_mismatch(&mm, false));
                    }
                }
                self.history.set_next_job_user("_TRUSTED_USER_");
                self.klippy.print_start(filename)
            }
            "printer.print.pause" => self.klippy.print_pause(),
            "printer.print.resume" => self.klippy.print_resume(),
            "printer.print.cancel" => self.klippy.print_cancel(),
            "printer.list_endpoints" => self.klippy.list_endpoints(),

            // --- Database ---
            "server.database.list" => Ok(self.db.list_namespaces()),
            "server.database.get_item" => self.db.rpc_get_item(params),
            "server.database.post_item" => {
                let res = self.db.rpc_post_item(params)?;
                self.ws_hub.broadcast_notification(
                    "notify_database_changed",
                    json!({
                        "namespace": res.get("namespace").cloned().unwrap_or(Value::Null),
                        "key": res.get("key").cloned().unwrap_or(Value::Null),
                        "value": res.get("value").cloned().unwrap_or(Value::Null),
                        "action": "post",
                    }),
                );
                Ok(res)
            }
            "server.database.delete_item" => {
                let res = self.db.rpc_delete_item(params)?;
                self.ws_hub.broadcast_notification(
                    "notify_database_changed",
                    json!({
                        "namespace": res.get("namespace").cloned().unwrap_or(Value::Null),
                        "key": res.get("key").cloned().unwrap_or(Value::Null),
                        "value": res.get("value").cloned().unwrap_or(Value::Null),
                        "action": "delete",
                    }),
                );
                Ok(res)
            }
            "server.database.compact" => Ok(json!("ok")),

            // --- Webcams ---
            "server.webcams.list" => Ok(self.webcams.list()),
            "server.webcams.get_item" => self.webcams.get_item(params),
            "server.webcams.post_item" => self.webcams.post_item(params),
            "server.webcams.delete_item" => self.webcams.delete_item(params),
            "server.webcams.test" => self.webcams.test(params),

            // --- File Manager ---
            "server.files.roots" => Ok(self.files.list_roots()),
            "server.files.list" => self.files.list_files(params),
            "server.files.get_directory" => self.files.get_directory(params),
            "server.files.post_directory" => self.files.post_directory(params),
            "server.files.delete_directory" => self.files.delete_directory(params),
            "server.files.move" => self.files.move_item(params),
            "server.files.copy" => self.files.copy_item(params),
            "server.files.delete_file" => self.files.delete_file(params),
            "server.files.metadata" => self.files.get_metadata(params),
            "server.files.metascan" => self.files.metascan(params),
            "server.files.thumbnails" => self.files.get_thumbnails(params),

            // --- History & Job Queue ---
            "server.history.list" => self.history.list(params),
            "server.history.get_job" => self.history.get_job(params),
            "server.history.delete_job" => self.history.delete_job(params),
            "server.history.totals" => Ok(self.history.totals()),
            "server.history.reset_totals" => self.history.reset_totals(),

            "server.job_queue.status" => Ok(self.job_queue.status()),
            "server.job_queue.post_job" => self.job_queue.post_job(params),
            "server.job_queue.delete_job" => self.job_queue.delete_job(params),
            "server.job_queue.pause" => Ok(self.job_queue.pause()),
            "server.job_queue.start" => self.job_queue.start(),
            "server.job_queue.jump" => self.job_queue.jump(params),

            // --- Announcements ---
            "server.announcements.list" => {
                let incl = get_bool(params, "include_dismissed", false)?;
                Ok(self.announcements.list(incl))
            }
            "server.announcements.update" => Ok(self.announcements.update()),
            "server.announcements.dismiss" => {
                let entry_id = get_req_str(params, "entry_id")?;
                let wake_time = get_opt_u64(params, "wake_time")?;
                self.announcements.dismiss(entry_id, wake_time)
            }
            "server.announcements.feeds" => Ok(self.announcements.feeds()),
            "server.announcements.post_feed" => {
                let name = get_req_str(params, "name")?;
                self.announcements.post_feed(name)
            }
            "server.announcements.delete_feed" => {
                let name = get_req_str(params, "name")?;
                self.announcements.delete_feed(name)
            }

            // --- Machine & System ---
            "machine.system_info" => Ok(self.machine.system_info()),
            "machine.proc_stats" => Ok(self.proc_stats.get_proc_stats()),
            "machine.reboot" => self.machine.host_power("reboot"),
            "machine.shutdown" => self.machine.host_power("shutdown"),
            "machine.services.start" => {
                let svc = get_req_str(params, "service")?;
                self.machine.service_action(svc, "start")
            }
            "machine.services.stop" => {
                let svc = get_req_str(params, "service")?;
                self.machine.service_action(svc, "stop")
            }
            "machine.services.restart" => {
                let svc = get_req_str(params, "service")?;
                self.machine.service_action(svc, "restart")
            }
            "machine.sudo.info" => {
                let check = get_bool(params, "check_access", false)?;
                Ok(self.machine.sudo_info(check))
            }
            "machine.peripherals.serial" => Ok(self.machine.peripherals_serial()),
            "machine.peripherals.usb" => Ok(self.machine.peripherals_usb()),
            "machine.peripherals.video" => Ok(self.machine.peripherals_video()),
            "machine.peripherals.canbus" => Ok(self.machine.peripherals_canbus()),

            // --- Update Manager & Device Power Stubs ---
            "machine.update.status" => Ok(self.update_mgr.status()),
            "machine.update.refresh" => Ok(self.update_mgr.refresh()),
            "machine.update.full"
            | "machine.update.moonraker"
            | "machine.update.klipper"
            | "machine.update.client"
            | "machine.update.system"
            | "machine.update.upgrade" => {
                let name = get_str(params, "name").unwrap_or(method);
                self.update_mgr.reject_update(name)
            }

            "machine.device_power.devices" => Ok(DevicePowerStub::list_devices()),
            "machine.device_power.status" => Ok(DevicePowerStub::get_status()),
            "machine.device_power.on"
            | "machine.device_power.off"
            | "machine.device_power.get_device"
            | "machine.device_power.post_device" => {
                let dev = get_str(params, "device").unwrap_or("unknown");
                DevicePowerStub::device_action(dev)
            }

            // --- Access / Auth ---
            "access.info" => Ok(self.access.info(is_trusted || self.is_ip_trusted(client_ip))),
            "access.oneshot_token" => Ok(Value::String(self.access.issue_oneshot_token())),
            "access.get_api_key" | "access.api_key" => {
                Ok(Value::String(self.access.get_api_key()))
            }
            "access.post_api_key" => Ok(Value::String(self.access.reset_api_key())),
            "access.get_user" => Ok(self.access.current_user(get_str(params, "username"))),
            "access.post_user" => {
                let u = get_req_str(params, "username")?;
                self.access.create_user_stub(u)
            }
            "access.delete_user" => {
                let u = get_req_str(params, "username")?;
                self.access.delete_user_stub(u)
            }
            "access.users.list" => Ok(self.access.list_users()),
            "access.login" => Ok(self.access.login_stub(get_str(params, "username"))),
            "access.logout" => Ok(self.access.logout_stub(get_str(params, "username"))),
            "access.refresh_jwt" => {
                Ok(self.access.refresh_jwt_stub(get_str(params, "username")))
            }

            // --- Dynamic Klippy Webhooks (`printer.<webhook>`) ---
            other if other.starts_with("printer.") => {
                let tail = &other["printer.".len()..];
                if tail.is_empty() {
                    return Err(RpcError::method_not_found(format!(
                        "Method not found: {other}"
                    )));
                }
                let klippy_endpoint = tail.replace('.', "/");
                let fwd_params = if params.is_object() {
                    params.clone()
                } else {
                    json!({})
                };
                self.klippy.call_raw_klippy(&klippy_endpoint, fwd_params)
            }

            other => Err(RpcError::method_not_found(format!(
                "Method not found: {other}"
            ))),
        }
    }

    /// Evaluate a raw JSON-RPC 2.0 payload (single object OR batch array `[...]`).
    /// Returns `Some(Value)` when a response must be sent, or `None` for pure notifications.
    pub fn evaluate_jsonrpc_payload(
        &self,
        conn_id: Option<u64>,
        client_ip: IpAddr,
        is_trusted: bool,
        raw_json: &[u8],
    ) -> Option<Value> {
        let parsed: Value = match serde_json::from_slice(raw_json) {
            Ok(v) => v,
            Err(_) => {
                return Some(jsonrpc_error_obj(Value::Null, -32700, "Parse error"));
            }
        };

        match parsed {
            Value::Object(map) => self.eval_single_jsonrpc_obj(map, conn_id, client_ip, is_trusted),
            Value::Array(items) => {
                if items.is_empty() {
                    return Some(jsonrpc_error_obj(
                        Value::Null,
                        -32600,
                        "Invalid Request: empty batch",
                    ));
                }
                let mut responses = Vec::with_capacity(items.len());
                for item in items {
                    match item {
                        Value::Object(map) => {
                            if let Some(resp) = self.eval_single_jsonrpc_obj(
                                map,
                                conn_id,
                                client_ip,
                                is_trusted,
                            ) {
                                responses.push(resp);
                            }
                        }
                        _ => {
                            responses.push(jsonrpc_error_obj(
                                Value::Null,
                                -32600,
                                "Invalid Request",
                            ));
                        }
                    }
                }
                if responses.is_empty() {
                    None
                } else {
                    Some(Value::Array(responses))
                }
            }
            _ => Some(jsonrpc_error_obj(Value::Null, -32600, "Invalid Request")),
        }
    }

    fn eval_single_jsonrpc_obj(
        &self,
        mut map: Map<String, Value>,
        conn_id: Option<u64>,
        client_ip: IpAddr,
        is_trusted: bool,
    ) -> Option<Value> {
        let has_id = map.contains_key("id");
        let id_val = map.remove("id").unwrap_or(Value::Null);

        let valid_ver = map
            .get("jsonrpc")
            .and_then(Value::as_str)
            .map(|v| v == "2.0")
            .unwrap_or(false);
        let Some(method) = map
            .get("method")
            .and_then(Value::as_str)
            .map(ToString::to_string)
        else {
            return Some(jsonrpc_error_obj(id_val, -32600, "Invalid Request"));
        };
        if !valid_ver {
            return Some(jsonrpc_error_obj(id_val, -32600, "Invalid JSON-RPC version"));
        }
        if has_id && !matches!(id_val, Value::Null | Value::Number(_) | Value::String(_)) {
            return Some(jsonrpc_error_obj(
                Value::Null,
                -32600,
                "Invalid JSON-RPC id type",
            ));
        }

        let params = match map.remove("params") {
            None | Some(Value::Null) => Value::Object(Map::new()),
            Some(v @ Value::Object(_)) => v,
            Some(Value::Array(_)) => {
                if !has_id {
                    return None;
                }
                return Some(jsonrpc_error_obj(
                    id_val,
                    -32602,
                    "Positional array params are not supported; use named object params",
                ));
            }
            Some(_) => {
                if !has_id {
                    return None;
                }
                return Some(jsonrpc_error_obj(id_val, -32602, "Invalid params"));
            }
        };

        let result =
            self.dispatch_method(&method, &params, None, conn_id, client_ip, is_trusted);
        if !has_id {
            return None;
        }
        match result {
            Ok(val) => Some(json!({
                "jsonrpc": "2.0",
                "result": val,
                "id": id_val,
            })),
            Err(err) => Some(jsonrpc_error_obj(id_val, err.code, &err.message)),
        }
    }

    fn handle_octoprint_api(
        &self,
        http_method: &str,
        path: &str,
        params: &Value,
    ) -> Result<HttpRestResponse, RpcError> {
        let kstate = self.klippy.klippy_state().as_str();
        match (http_method, path) {
            ("GET", "/api/version") => Ok(HttpRestResponse::json_raw(
                200,
                self.octoprint.get_version(),
            )),
            ("GET", "/api/server") => Ok(HttpRestResponse::json_raw(
                200,
                self.octoprint.get_server(kstate),
            )),
            ("GET", "/api/login") | ("POST", "/api/login") | ("GET", "/api/currentuser") => {
                Ok(HttpRestResponse::json_raw(200, self.octoprint.get_login()))
            }
            ("GET", "/api/settings") => Ok(HttpRestResponse::json_raw(
                200,
                self.octoprint.get_settings(),
            )),
            ("GET", "/api/job") => {
                let snap = self.klippy.cached_status_snapshot();
                Ok(HttpRestResponse::json_raw(
                    200,
                    self.octoprint.get_job(kstate, &snap),
                ))
            }
            ("POST", "/api/job") => {
                let snap = self.klippy.cached_status_snapshot();
                match self.octoprint.parse_job_post(params, &snap)? {
                    OctoJobCommand::Cancel => {
                        self.klippy.print_cancel()?;
                    }
                    OctoJobCommand::Pause => {
                        self.klippy.print_pause()?;
                    }
                    OctoJobCommand::Resume => {
                        self.klippy.print_resume()?;
                    }
                    OctoJobCommand::Start | OctoJobCommand::Restart => {
                        if let Some(fname) = snap
                            .get("print_stats")
                            .and_then(|ps| ps.get("filename"))
                            .and_then(Value::as_str)
                            .filter(|s| !s.is_empty())
                        {
                            if let Some(mm) = self.check_print_material_mismatch(fname) {
                                return Err(self.notify_and_reject_material_mismatch(&mm, false));
                            }
                            self.history.set_next_job_user("_TRUSTED_USER_");
                            self.klippy.print_start(fname)?;
                        }
                    }
                    OctoJobCommand::Noop => {}
                }
                Ok(HttpRestResponse::no_content())
            }
            ("GET", "/api/printer") => {
                let snap = self.klippy.cached_status_snapshot();
                if self.klippy.klippy_state() != KlippyState::Ready {
                    return Err(RpcError::conflict("Printer is not operational"));
                }
                Ok(HttpRestResponse::json_raw(
                    200,
                    self.octoprint.get_printer(kstate, &snap),
                ))
            }
            ("POST", "/api/printer/command") => {
                let cmds = self.octoprint.parse_commands(params)?;
                if !cmds.is_empty() {
                    let joined = cmds.join("\n");
                    self.klippy.gcode_script(&joined)?;
                }
                Ok(HttpRestResponse::no_content())
            }
            ("GET", "/api/printerprofiles") => {
                let snap = self.klippy.cached_status_snapshot();
                Ok(HttpRestResponse::json_raw(
                    200,
                    self.octoprint.get_printerprofiles(&snap),
                ))
            }
            ("POST", p)
                if p.starts_with("/api/files/moonraker/")
                    || p.starts_with("/api/files/local/") =>
            {
                let rel_raw = p
                    .strip_prefix("/api/files/moonraker/")
                    .or_else(|| p.strip_prefix("/api/files/local/"))
                    .unwrap_or("");
                let decoded_rel = rel_raw
                    .split('/')
                    .filter(|s| !s.is_empty())
                    .map(|s| percent_decode(s, false))
                    .collect::<Vec<_>>()
                    .join("/");
                if let Some(filename) = parse_select_file_request(&decoded_rel, params)? {
                    if !self.files.check_file_exists("gcodes", &filename, None) {
                        return Err(RpcError::not_found("File does not exist"));
                    }
                    let can_start = self.klippy.klippy_state() == KlippyState::Ready
                        && self.history.active_printing_filename().is_none();
                    if can_start {
                        if let Some(mm) = self.check_print_material_mismatch(&filename) {
                            return Err(self.notify_and_reject_material_mismatch(&mm, false));
                        }
                        self.history.set_next_job_user("_TRUSTED_USER_");
                        self.klippy.print_start(&filename)?;
                    } else if self.config.file_manager.queue_gcode_uploads {
                        self.job_queue
                            .enqueue_filenames(&[filename], false, false)?;
                    } else {
                        return Err(RpcError::conflict("Conflict: printer busy or not ready"));
                    }
                }
                Ok(HttpRestResponse::no_content())
            }
            _ => Err(RpcError::not_found(format!(
                "Unknown OctoPrint endpoint: {http_method} {path}"
            ))),
        }
    }
    /// Check whether `filename` (under `gcodes`) has a material or print-temperature conflict
    /// against the filament currently loaded in its target slot (`hark_cfs_slots`).
    pub fn check_print_material_mismatch(&self, filename: &str) -> Option<PrintMaterialMismatch> {
        let trimmed = filename.trim().trim_start_matches('/');
        if trimmed.is_empty() {
            return None;
        }
        let meta_val = self.files.get_metadata(&json!({ "filename": trimmed })).ok()?;
        let meta = meta_val.as_object()?;
        let raw_fil_type = meta
            .get("filament_type")
            .and_then(Value::as_str)
            .unwrap_or("");
        let file_materials = crate::ui_ipc::parse_slicer_material_list(raw_fil_type);
        let file_extr_temp = meta
            .get("first_layer_extr_temp")
            .or_else(|| meta.get("first_layer_extruder_temp"))
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        let file_bed_temp = meta
            .get("first_layer_bed_temp")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);

        let st = self.klippy.cached_status_snapshot();
        let hark = st.get("hark_cfs_slots").and_then(Value::as_object)?;
        let slots = hark.get("slots").and_then(Value::as_object)?;
        let cfs_fitted = st
            .get("k2_cfs")
            .and_then(Value::as_object)
            .and_then(|c| c.get("fitted"))
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let tool_map_external = hark
            .get("tool_map_external")
            .and_then(Value::as_bool)
            .unwrap_or(!cfs_fitted);

        let check_slot =
            |slot_key: &str, file_mat: &str, check_temps: bool| -> Option<PrintMaterialMismatch> {
                let rec = slots.get(slot_key).and_then(Value::as_object)?;
                if rec.get("loaded").and_then(Value::as_bool) != Some(true) {
                    return None;
                }
                let slot_mat = rec
                    .get("type")
                    .or_else(|| rec.get("material"))
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .trim();
                let slot_name = rec
                    .get("name")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .trim();
                if !file_mat.is_empty() && !slot_mat.is_empty() {
                    if !crate::ui_ipc::materials_compatible(file_mat, slot_mat) {
                        return Some(PrintMaterialMismatch {
                            filename: trimmed.to_string(),
                            slot: slot_key.to_string(),
                            file_material: crate::ui_ipc::canonical_material_family(file_mat),
                            slot_material: slot_mat.to_string(),
                            slot_name: slot_name.to_string(),
                            file_extr_temp,
                            file_bed_temp,
                        });
                    }
                    return None;
                }
                if check_temps && file_mat.is_empty() && file_extr_temp > 0.0 {
                    let min_t = rec.get("min_temp").and_then(Value::as_f64).unwrap_or(0.0);
                    let max_t = rec.get("max_temp").and_then(Value::as_f64).unwrap_or(0.0);
                    let noz_t = rec.get("nozzle_temp").and_then(Value::as_f64).unwrap_or(0.0);
                    let bed_t = rec.get("bed_temp").and_then(Value::as_f64).unwrap_or(0.0);
                    let out_of_range = min_t > 0.0
                        && max_t > 0.0
                        && (file_extr_temp < min_t - 5.0 || file_extr_temp > max_t + 5.0);
                    let big_dual_gap = noz_t > 0.0
                        && bed_t > 0.0
                        && file_bed_temp > 0.0
                        && (file_extr_temp - noz_t).abs() >= 25.0
                        && (file_bed_temp - bed_t).abs() >= 15.0;
                    if out_of_range || big_dual_gap {
                        return Some(PrintMaterialMismatch {
                            filename: trimmed.to_string(),
                            slot: slot_key.to_string(),
                            file_material: String::new(),
                            slot_material: slot_mat.to_string(),
                            slot_name: slot_name.to_string(),
                            file_extr_temp,
                            file_bed_temp,
                        });
                    }
                }
                None
            };

        if !cfs_fitted || tool_map_external {
            let fmat = file_materials.first().map(String::as_str).unwrap_or("");
            return check_slot("E", fmat, true);
        }

        const DEFAULT_SLOTS: [&str; 4] = ["A", "B", "C", "D"];
        let tool_map = hark.get("tool_map").and_then(Value::as_object);
        let check_count = file_materials.len().clamp(1, 4);
        for idx in 0..check_count {
            let fmat = file_materials.get(idx).map(String::as_str).unwrap_or("");
            let tkey = format!("T{idx}");
            let mapped_slot = tool_map
                .and_then(|tm| tm.get(&tkey))
                .and_then(Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .unwrap_or(DEFAULT_SLOTS[idx]);
            if let Some(mm) = check_slot(mapped_slot, fmat, idx == 0) {
                return Some(mm);
            }
        }
        None
    }

    fn notify_and_reject_material_mismatch(
        &self,
        mm: &PrintMaterialMismatch,
        after_upload: bool,
    ) -> RpcError {
        let q = |s: &str| format!("\"{}\"", s.replace('\\', "\\\\").replace('"', ""));
        let prompt_script = format!(
            "PRINT_MATERIAL_MISMATCH_PROMPT FILENAME={} SLOT={} FILE_MATERIAL={} SLOT_MATERIAL={} SLOT_NAME={} EXTR_TEMP={:.0} BED_TEMP={:.0}",
            q(&mm.filename),
            mm.slot,
            q(&mm.file_material),
            q(&mm.slot_material),
            q(&mm.slot_name),
            mm.file_extr_temp,
            mm.file_bed_temp,
        );
        let _ = self.klippy.gcode_script(&prompt_script);
        let suffix = if after_upload {
            "File was uploaded; re-slice for the loaded filament or confirm in Mainsail / touchscreen."
        } else {
            "Re-slice for the loaded filament, or use the Mainsail / touchscreen dialog to switch slot or print anyway."
        };
        RpcError::bad_request(format!(
            "Material mismatch: '{}' is sliced for {}, but Slot {} has {} loaded. {}",
            mm.filename,
            mm.file_summary(),
            mm.slot,
            mm.slot_summary(),
            suffix
        ))
    }
}

impl WsDispatcher for AppRouter {
    fn is_fast_inline(&self, raw_json: &[u8]) -> bool {
        let Ok(txt) = std::str::from_utf8(raw_json) else {
            return true;
        };
        let trimmed = txt.trim_start();
        if trimmed.starts_with('[') {
            // Batch requests may contain `objects.subscribe` or `gcode.script`
            return false;
        }
        // Emergency stop and pure in-memory queries execute inline in microseconds!
        for fast in [
            "\"printer.emergency_stop\"",
            "\"server.info\"",
            "\"server.config\"",
            "\"server.websocket.id\"",
            "\"server.connection.identify\"",
            "\"server.temperature_store\"",
            "\"server.gcode_store\"",
            "\"server.database.",
            "\"server.webcams.list\"",
            "\"server.history.totals\"",
            "\"server.job_queue.status\"",
            "\"server.announcements.",
            "\"server.helix.status\"",
            "\"server.helix.journal\"",
            "\"machine.proc_stats\"",
            "\"machine.update.status\"",
            "\"machine.device_power.",
            "\"access.",
        ] {
            if trimmed.contains(fast) {
                return true;
            }
        }
        false
    }

    fn dispatch_ws_json(
        &self,
        conn_id: u64,
        client_ip: IpAddr,
        raw_json: &[u8],
    ) -> Option<Vec<u8>> {
        let is_trusted = self.is_ip_trusted(client_ip);
        let resp_val =
            self.evaluate_jsonrpc_payload(Some(conn_id), client_ip, is_trusted, raw_json)?;
        serde_json::to_vec(&resp_val).ok()
    }
}

impl HttpApp for AppRouter {
    fn max_upload_bytes(&self) -> u64 {
        self.config.server.max_upload_bytes()
    }

    fn ui_root(&self) -> Option<&Path> {
        self.ui_root.as_deref()
    }

    fn k2cam_upstream(&self) -> &str {
        &self.config.server.k2cam_upstream
    }

    fn is_authorized(&self, req_auth: &RequestAuth<'_>) -> bool {
        if let Some(tok) = req_auth.oneshot_token {
            if self.access.consume_oneshot_token(tok) {
                return true;
            }
        }
        if let Some(key) = req_auth.api_key {
            if self.access.verify_api_key(key) || self.access.consume_oneshot_token(key) {
                return true;
            }
        }
        if let Some(bearer) = req_auth.bearer_token {
            if self.access.verify_api_key(bearer) || self.access.peek_oneshot_token(bearer) {
                return true;
            }
        }
        self.is_ip_trusted(req_auth.client_ip)
    }

    fn allow_cors_origin(&self, origin: &str, client_ip: IpAddr) -> bool {
        self.config.authorization.matches_cors_origin(origin)
            || self.config.authorization.is_trusted_ip(client_ip)
    }

    fn ws_upgrade_target(self: &Self) -> (&Arc<WsHub>, Arc<dyn WsDispatcher>) {
        // Build a lightweight Clone wrapper delegating `WsDispatcher` to our shared handles
        let proxy = WsRouterProxy {
            data_path: self.data_path.clone(),
            ui_root: self.ui_root.clone(),
            config: Arc::clone(&self.config),
            ws_hub: Arc::clone(&self.ws_hub),
            db: self.db.clone(),
            data_store: Arc::clone(&self.data_store),
            history: self.history.clone(),
            job_queue: self.job_queue.clone(),
            files: self.files.clone(),
            helix: Arc::clone(&self.helix),
            webcams: self.webcams.clone(),
            klippy: Arc::clone(&self.klippy),
            machine: Arc::clone(&self.machine),
            proc_stats: Arc::clone(&self.proc_stats),
            octoprint: self.octoprint.clone(),
            update_mgr: self.update_mgr.clone(),
            announcements: Arc::clone(&self.announcements),
            access: Arc::clone(&self.access),
        };
        (&self.ws_hub, Arc::new(proxy))
    }

    fn create_upload_temp(&self) -> RpcResult<(File, PathBuf)> {
        let stage_dir = self.data_path.join("gcodes");
        let base_dir = if stage_dir.is_dir() {
            fs::canonicalize(&stage_dir).unwrap_or(stage_dir)
        } else {
            self.data_path.clone()
        };
        let pid = std::process::id();
        let nonce = fastrand::u64(..);
        let tmp_path = base_dir.join(format!(".stage.k2upload.tmp.{pid}.{nonce:016x}"));
        let file = OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&tmp_path)?;
        Ok((file, tmp_path))
    }

    fn finalize_upload(&self, req: UploadRequest) -> RpcResult<Value> {
        let mut session =
            self.files
                .begin_upload(&req.root, req.path.as_deref(), &req.filename)?;
        {
            let mut src = File::open(&req.tmp_file_path)?;
            let mut buf = vec![0u8; 64 * 1024];
            loop {
                let n = src.read(&mut buf)?;
                if n == 0 {
                    break;
                }
                if let Err(e) = session.write_chunk(&buf[..n]) {
                    session.abort();
                    return Err(RpcError::from(e));
                }
            }
        }
        let _ = fs::remove_file(&req.tmp_file_path);

        let outcome =
            self.files
                .finish_upload(session, Some(&req.sha256_hex), req.start_print)?;

        let mut print_started = false;
        let mut print_queued = false;
        if outcome.root == "gcodes" && outcome.is_gcode {
            let mismatch = self.check_print_material_mismatch(&outcome.relative_path);
            if req.start_print {
                let klippy_ready = self.klippy.klippy_state() == KlippyState::Ready;
                if let Some(mm) = mismatch {
                    if klippy_ready {
                        return Err(self.notify_and_reject_material_mismatch(&mm, true));
                    }
                }
                if outcome.can_start_print && klippy_ready {
                    self.history.set_next_job_user("_TRUSTED_USER_");
                    match self.klippy.print_start(&outcome.relative_path) {
                        Ok(_) => print_started = true,
                        Err(_) if outcome.queue_gcode_uploads => {
                            let _ = self.job_queue.enqueue_filenames(
                                std::slice::from_ref(&outcome.relative_path),
                                false,
                                false,
                            );
                            print_queued = true;
                        }
                        Err(_) => {}
                    }
                } else if outcome.queue_gcode_uploads {
                    let _ = self.job_queue.enqueue_filenames(
                        std::slice::from_ref(&outcome.relative_path),
                        false,
                        false,
                    );
                    print_queued = true;
                }
            } else if let Some(mm) = mismatch {
                let notice = format!(
                    "// Material mismatch notice: uploaded '{}' ({}) while Slot {} has {} loaded.",
                    mm.filename,
                    mm.file_summary(),
                    mm.slot,
                    mm.slot_summary()
                );
                self.data_store.record_response(&notice);
                self.ws_hub
                    .broadcast_notification("notify_gcode_response", json!([notice]));
            }
        }

        Ok(outcome.into_response_json(print_started, print_queued))
    }

    fn resolve_download_file(&self, root: &str, rel_path: &str) -> RpcResult<PathBuf> {
        let resolved = self.files.resolve_download_path(root, rel_path)?;
        Ok(resolved.full_path)
    }

    fn delete_file_path(&self, root: &str, rel_path: &str) -> RpcResult<Value> {
        let combined = format!("{}/{}", root.trim_matches('/'), rel_path.trim_start_matches('/'));
        self.files.delete_file_by_path(&combined)
    }

    fn handle_rest(
        &self,
        http_method: &str,
        raw_path: &str,
        raw_query: &str,
        content_type: &str,
        body: &[u8],
        client_ip: IpAddr,
        is_trusted: bool,
    ) -> Result<HttpRestResponse, RpcError> {
        let path = if raw_path.len() > 1 {
            raw_path.trim_end_matches('/')
        } else {
            raw_path
        };

        // 1. Direct HTTP JSON-RPC 2.0 endpoint (`POST /server/jsonrpc`)
        if http_method == "POST" && path == "/server/jsonrpc" {
            return match self.evaluate_jsonrpc_payload(None, client_ip, is_trusted, body) {
                Some(resp_val) => Ok(HttpRestResponse::json_raw(200, resp_val)),
                None => Ok(HttpRestResponse::no_content()),
            };
        }

        let params = merge_http_params(raw_query, content_type, body)?;

        // 2. OctoPrint `/api/*` endpoints (raw unwrapped JSON!)
        if path == "/api" || path.starts_with("/api/") {
            return self.handle_octoprint_api(http_method, path, &params);
        }

        // 3. Map REST `(http_method, path)` -> canonical Moonraker RPC method name
        let rpc_method = map_rest_route_to_rpc(http_method, path)?;
        let res = self.dispatch_method(
            &rpc_method,
            &params,
            Some(raw_query),
            None,
            client_ip,
            is_trusted,
        )?;
        Ok(HttpRestResponse::json_wrapped(res))
    }
}

/// Lightweight handle allowing `AppRouter::ws_upgrade_target(&self)` to hand an
/// `Arc<dyn WsDispatcher>` to `WsHub` without requiring `Arc<Self>` receiver in `HttpApp`.
struct WsRouterProxy {
    data_path: PathBuf,
    ui_root: Option<PathBuf>,
    config: Arc<MoonrakerConfig>,
    ws_hub: Arc<WsHub>,
    db: Database,
    data_store: Arc<DataStore>,
    history: HistoryManager,
    job_queue: JobQueueManager,
    files: FileManager,
    helix: Arc<HelixPrintManager>,
    webcams: WebcamManager,
    klippy: Arc<KlippyBridge>,
    machine: Arc<MachineManager>,
    proc_stats: Arc<ProcStatsSampler>,
    octoprint: OctoprintCompat,
    update_mgr: UpdateManagerStub,
    announcements: Arc<AnnouncementsStub>,
    access: Arc<AccessManager>,
}

impl WsRouterProxy {
    fn as_temp_router(&self) -> AppRouter {
        AppRouter {
            data_path: self.data_path.clone(),
            ui_root: self.ui_root.clone(),
            config: Arc::clone(&self.config),
            ws_hub: Arc::clone(&self.ws_hub),
            db: self.db.clone(),
            data_store: Arc::clone(&self.data_store),
            history: self.history.clone(),
            job_queue: self.job_queue.clone(),
            files: self.files.clone(),
            helix: Arc::clone(&self.helix),
            webcams: self.webcams.clone(),
            klippy: Arc::clone(&self.klippy),
            machine: Arc::clone(&self.machine),
            proc_stats: Arc::clone(&self.proc_stats),
            octoprint: self.octoprint.clone(),
            update_mgr: self.update_mgr.clone(),
            announcements: Arc::clone(&self.announcements),
            access: Arc::clone(&self.access),
            mdns: std::sync::Mutex::new(None),
            ui_ipc: std::sync::Mutex::new(None),
        }
    }
}

impl WsDispatcher for WsRouterProxy {
    fn is_fast_inline(&self, raw_json: &[u8]) -> bool {
        self.as_temp_router().is_fast_inline(raw_json)
    }

    fn dispatch_ws_json(
        &self,
        conn_id: u64,
        client_ip: IpAddr,
        raw_json: &[u8],
    ) -> Option<Vec<u8>> {
        self.as_temp_router()
            .dispatch_ws_json(conn_id, client_ip, raw_json)
    }
}

/// Map an HTTP REST `(method, path)` pair to its Moonraker JSON-RPC 2.0 method name.
pub fn map_rest_route_to_rpc(http_method: &str, path: &str) -> RpcResult<String> {
    let mapped = match (http_method, path) {
        // Server
        ("GET", "/server/info") => "server.info",
        ("GET", "/server/config") => "server.config",
        ("POST", "/server/restart") => "server.restart",
        ("GET", "/server/temperature_store") => "server.temperature_store",
        ("GET", "/server/gcode_store") => "server.gcode_store",
        ("POST", "/server/logs/rollover") | ("POST", "/server/files/rollover_logs") => {
            "server.logs.rollover"
        }
        ("GET", "/server/websocket/id") => "server.websocket.id",

        // Printer / Klippy
        ("GET", "/printer/info") => "printer.info",
        ("POST", "/printer/emergency_stop") => "printer.emergency_stop",
        ("POST", "/printer/restart") => "printer.restart",
        ("POST", "/printer/firmware_restart") => "printer.firmware_restart",
        ("GET", "/printer/objects/list") => "printer.objects.list",
        ("GET", "/printer/objects/query") | ("POST", "/printer/objects/query") => {
            "printer.objects.query"
        }
        ("GET", "/printer/objects/subscribe") | ("POST", "/printer/objects/subscribe") => {
            "printer.objects.subscribe"
        }
        ("GET", "/printer/query_endstops/status") => "printer.query_endstops.status",
        ("GET", "/printer/gcode/script") | ("POST", "/printer/gcode/script") => {
            "printer.gcode.script"
        }
        ("GET", "/printer/gcode/help") => "printer.gcode.help",
        ("POST", "/printer/print/start") => "printer.print.start",
        ("POST", "/printer/print/pause") => "printer.print.pause",
        ("POST", "/printer/print/resume") => "printer.print.resume",
        ("POST", "/printer/print/cancel") => "printer.print.cancel",
        ("GET", "/printer/Available_Endpoints") => "printer.list_endpoints",

        // Database
        ("GET", "/server/database/list") => "server.database.list",
        ("GET", "/server/database/item") => "server.database.get_item",
        ("POST", "/server/database/item") => "server.database.post_item",
        ("DELETE", "/server/database/item") => "server.database.delete_item",
        ("POST", "/server/database/compact") => "server.database.compact",

        // Webcams
        ("GET", "/server/webcams/list") => "server.webcams.list",
        ("GET", "/server/webcams/item") => "server.webcams.get_item",
        ("POST", "/server/webcams/item") => "server.webcams.post_item",
        ("DELETE", "/server/webcams/item") => "server.webcams.delete_item",
        ("POST", "/server/webcams/test") => "server.webcams.test",

        // File Manager
        ("GET", "/server/files/roots") => "server.files.roots",
        ("GET", "/server/files/list") => "server.files.list",
        ("GET", "/server/files/directory") => "server.files.get_directory",
        ("POST", "/server/files/directory") => "server.files.post_directory",
        ("DELETE", "/server/files/directory") => "server.files.delete_directory",
        ("POST", "/server/files/move") => "server.files.move",
        ("POST", "/server/files/copy") => "server.files.copy",
        ("DELETE", "/server/files/delete_file") => "server.files.delete_file",
        ("GET", "/server/files/metadata") => "server.files.metadata",
        ("POST", "/server/files/metascan") => "server.files.metascan",
        ("GET", "/server/files/thumbnails") => "server.files.thumbnails",

        // History & Job Queue
        ("GET", "/server/history/list") => "server.history.list",
        ("GET", "/server/history/job") => "server.history.get_job",
        ("DELETE", "/server/history/job") => "server.history.delete_job",
        ("GET", "/server/history/totals") => "server.history.totals",
        ("POST", "/server/history/reset_totals") => "server.history.reset_totals",

        ("GET", "/server/job_queue/status") => "server.job_queue.status",
        ("POST", "/server/job_queue/job") => "server.job_queue.post_job",
        ("DELETE", "/server/job_queue/job") => "server.job_queue.delete_job",
        ("POST", "/server/job_queue/pause") => "server.job_queue.pause",
        ("POST", "/server/job_queue/start") => "server.job_queue.start",
        ("POST", "/server/job_queue/jump") => "server.job_queue.jump",

        // Announcements
        ("GET", "/server/announcements/list") => "server.announcements.list",
        ("POST", "/server/announcements/update") => "server.announcements.update",
        ("POST", "/server/announcements/dismiss") => "server.announcements.dismiss",
        ("GET", "/server/announcements/feeds") => "server.announcements.feeds",
        ("POST", "/server/announcements/feed") => "server.announcements.post_feed",
        ("DELETE", "/server/announcements/feed") => "server.announcements.delete_feed",

        // HelixPrint
        ("GET", "/server/helix/status") => "server.helix.status",
        ("GET", "/server/helix/3mf_conversions") => "server.helix.3mf_conversions",
        ("GET", "/server/helix/analysis") => "server.helix.analysis",
        ("POST", "/server/helix/print_modified") => "server.helix.print_modified",
        ("POST", "/server/helix/print_edited") => "server.helix.print_edited",
        ("GET", "/server/helix/storage") => "server.helix.storage",
        ("POST", "/server/helix/storage_cleanup") => "server.helix.storage_cleanup",
        ("GET", "/server/helix/journal") => "server.helix.journal",

        // Machine
        ("GET", "/machine/system_info") => "machine.system_info",
        ("GET", "/machine/proc_stats") => "machine.proc_stats",
        ("POST", "/machine/reboot") => "machine.reboot",
        ("POST", "/machine/shutdown") => "machine.shutdown",
        ("POST", "/machine/services/start") => "machine.services.start",
        ("POST", "/machine/services/stop") => "machine.services.stop",
        ("POST", "/machine/services/restart") => "machine.services.restart",
        ("GET", "/machine/sudo/info") => "machine.sudo.info",
        ("GET", "/machine/peripherals/serial") => "machine.peripherals.serial",
        ("GET", "/machine/peripherals/usb") => "machine.peripherals.usb",
        ("GET", "/machine/peripherals/video") => "machine.peripherals.video",
        ("GET", "/machine/peripherals/canbus") => "machine.peripherals.canbus",

        // Update Manager & Device Power
        ("GET", "/machine/update/status") => "machine.update.status",
        ("POST", "/machine/update/status") | ("POST", "/machine/update/refresh") => {
            "machine.update.refresh"
        }
        ("POST", "/machine/update/full") => "machine.update.full",
        ("POST", "/machine/update/moonraker") => "machine.update.moonraker",
        ("POST", "/machine/update/klipper") => "machine.update.klipper",
        ("POST", "/machine/update/client") => "machine.update.client",
        ("POST", "/machine/update/system") => "machine.update.system",
        ("POST", "/machine/update/upgrade") => "machine.update.upgrade",

        ("GET", "/machine/device_power/devices") => "machine.device_power.devices",
        ("GET", "/machine/device_power/status") | ("POST", "/machine/device_power/status") => {
            "machine.device_power.status"
        }
        ("POST", "/machine/device_power/on") => "machine.device_power.on",
        ("POST", "/machine/device_power/off") => "machine.device_power.off",
        ("GET", "/machine/device_power/device") => "machine.device_power.get_device",
        ("POST", "/machine/device_power/device") => "machine.device_power.post_device",

        // Access
        ("GET", "/access/info") => "access.info",
        ("GET", "/access/oneshot_token") => "access.oneshot_token",
        ("GET", "/access/api_key") => "access.get_api_key",
        ("POST", "/access/api_key") => "access.post_api_key",
        ("GET", "/access/user") => "access.get_user",
        ("POST", "/access/user") => "access.post_user",
        ("DELETE", "/access/user") => "access.delete_user",
        ("GET", "/access/users/list") => "access.users.list",
        ("POST", "/access/login") => "access.login",
        ("POST", "/access/logout") => "access.logout",
        ("POST", "/access/refresh_jwt") => "access.refresh_jwt",

        // Dynamic Klippy webhooks (`GET` / `POST` `/printer/<webhook..>`)
        ("GET", p) | ("POST", p) if p.starts_with("/printer/") => {
            let tail = p.trim_start_matches("/printer/");
            if tail.is_empty() {
                return Err(RpcError::not_found("Not Found"));
            }
            return Ok(format!("printer.{}", tail.replace('/', ".")));
        }

        _ => {
            return Err(RpcError::not_found(format!(
                "No endpoint registered for {http_method} {path}"
            )));
        }
    };
    Ok(mapped.to_string())
}

/// Merge URL query parameters, `application/x-www-form-urlencoded` body fields, and
/// `application/json` body fields into a single JSON `Value::Object`.
pub fn merge_http_params(raw_query: &str, content_type: &str, body: &[u8]) -> RpcResult<Value> {
    let mut map = Map::new();

    if !raw_query.is_empty() {
        insert_kv_pairs(&mut map, parse_query_pairs(raw_query));
    }

    let trimmed_body = trim_ascii_bytes(body);
    if !trimmed_body.is_empty() {
        let ct_mime = content_type
            .split(';')
            .next()
            .unwrap_or("")
            .trim()
            .to_ascii_lowercase();

        if ct_mime == "application/x-www-form-urlencoded" {
            let body_str = std::str::from_utf8(trimmed_body)
                .map_err(|_| RpcError::bad_request("Invalid UTF-8 in form body"))?;
            insert_kv_pairs(&mut map, parse_query_pairs(body_str));
        } else if ct_mime == "application/json"
            || trimmed_body.starts_with(b"{")
            || trimmed_body.starts_with(b"[")
        {
            let json_val: Value = serde_json::from_slice(trimmed_body)
                .map_err(|e| RpcError::bad_request(format!("Invalid JSON body: {e}")))?;
            if let Value::Object(obj) = json_val {
                for (k, v) in obj {
                    map.insert(k, v);
                }
            } else {
                return Err(RpcError::bad_request(
                    "Expected top-level JSON object in request body",
                ));
            }
        }
    }

    Ok(Value::Object(map))
}

fn insert_kv_pairs(map: &mut Map<String, Value>, pairs: Vec<(String, Option<String>)>) {
    for (k, v_opt) in pairs {
        if matches!(k.as_str(), "oneshot" | "token" | "access_token" | "_") {
            continue;
        }
        let val = match v_opt {
            None => Value::Null,
            Some(s) => {
                let st = s.trim();
                if (st.starts_with('[') && st.ends_with(']'))
                    || (st.starts_with('{') && st.ends_with('}'))
                {
                    serde_json::from_str::<Value>(st).unwrap_or(Value::String(s))
                } else {
                    Value::String(s)
                }
            }
        };
        match map.get_mut(&k) {
            Some(Value::Array(arr)) => arr.push(val),
            Some(existing) => {
                let first = existing.take();
                *existing = Value::Array(vec![first, val]);
            }
            None => {
                map.insert(k, val);
            }
        }
    }
}

fn trim_ascii_bytes(mut s: &[u8]) -> &[u8] {
    while let Some(&b) = s.first() {
        if b.is_ascii_whitespace() {
            s = &s[1..];
        } else {
            break;
        }
    }
    while let Some(&b) = s.last() {
        if b.is_ascii_whitespace() {
            s = &s[..s.len() - 1];
        } else {
            break;
        }
    }
    s
}

fn strip_meta_query_keys<V>(map: &mut rustc_hash::FxHashMap<String, V>) {
    map.remove("connection_id");
    map.remove("oneshot");
    map.remove("token");
    map.remove("access_token");
    map.remove("_");
}

fn jsonrpc_error_obj(id: Value, code: i32, message: &str) -> Value {
    json!({
        "jsonrpc": "2.0",
        "error": {
            "code": code,
            "message": message,
        },
        "id": id,
    })
}

fn get_str<'a>(params: &'a Value, key: &str) -> Option<&'a str> {
    params.get(key).and_then(Value::as_str)
}

fn get_req_str<'a>(params: &'a Value, key: &str) -> RpcResult<&'a str> {
    get_str(params, key)
        .filter(|s| !s.is_empty())
        .ok_or_else(|| RpcError::bad_request(format!("Missing required parameter '{key}'")))
}

fn get_bool(params: &Value, key: &str, default: bool) -> RpcResult<bool> {
    let Some(v) = params.get(key) else {
        return Ok(default);
    };
    match v {
        Value::Null => Ok(default),
        Value::Bool(b) => Ok(*b),
        Value::String(s) => match s.trim().to_ascii_lowercase().as_str() {
            "true" | "1" | "yes" => Ok(true),
            "false" | "0" | "no" => Ok(false),
            _ => Err(RpcError::bad_request(format!(
                "Invalid boolean for '{key}': {s}"
            ))),
        },
        _ => Err(RpcError::bad_request(format!("Invalid boolean for '{key}'"))),
    }
}

fn get_opt_u64(params: &Value, key: &str) -> RpcResult<Option<u64>> {
    let Some(v) = params.get(key) else {
        return Ok(None);
    };
    match v {
        Value::Null => Ok(None),
        Value::Number(n) => n
            .as_u64()
            .map(Some)
            .ok_or_else(|| RpcError::bad_request(format!("Invalid integer for '{key}'"))),
        Value::String(s) => s
            .trim()
            .parse::<u64>()
            .map(Some)
            .map_err(|_| RpcError::bad_request(format!("Invalid integer for '{key}': {s}"))),
        _ => Err(RpcError::bad_request(format!("Invalid integer for '{key}'"))),
    }
}

fn get_opt_usize(params: &Value, key: &str) -> RpcResult<Option<usize>> {
    match get_opt_u64(params, key)? {
        None => Ok(None),
        Some(n) => usize::try_from(n)
            .map(Some)
            .map_err(|_| RpcError::bad_request(format!("Integer out of range for '{key}'"))),
    }
}

/// Convenience helper to load `MoonrakerConfig` from `config_path` (or defaults if missing).
pub fn load_config_for_startup(config_path: &Path) -> MoonrakerConfig {
    MoonrakerConfig::load_or_default(config_path)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn merge_http_params_preserves_leading_zeros_arrays_and_form_urlencoded() {
        let merged = merge_http_params(
            "uid=000009&key=[\"view\",\"tempchart\"]&flag_only&tag=a&tag=b&_=1700000000&access_token=abc&oneshot=def&token=ghi",
            "application/x-www-form-urlencoded",
            b"script=G28+X+Y&extra=1",
        )
        .unwrap();
        assert_eq!(merged["uid"], Value::String("000009".to_string()));
        assert_eq!(merged["key"], json!(["view", "tempchart"]));
        assert_eq!(merged["flag_only"], Value::Null);
        assert_eq!(merged["tag"], json!(["a", "b"]));
        assert_eq!(merged["script"], json!("G28 X Y"));
        assert!(merged.get("_").is_none());
        assert!(merged.get("access_token").is_none());
        assert!(merged.get("oneshot").is_none());
        assert!(merged.get("token").is_none());

        let mut qmap = parse_objects_query_string("print_stats&_=1700000000&access_token=tok&token=t2&oneshot=t3&connection_id=9");
        strip_meta_query_keys(&mut qmap);
        assert_eq!(qmap.len(), 1);
        assert!(qmap.contains_key("print_stats"));
    }

    #[test]
    fn ws_proxy_shares_live_access_manager_and_announcements_state() {
        let tmp = std::env::temp_dir().join(format!("k2raker-ws-share-{}", fastrand::u64(..)));
        let mut cfg = MoonrakerConfig::default();
        cfg.server.klippy_uds_address = tmp.join("nonexistent_klippy.sock");
        cfg.authorization.force_logins = true;
        let router = AppRouter::new(AppOptions::for_test(tmp.clone(), cfg)).unwrap();
        let lo: IpAddr = "127.0.0.1".parse().unwrap();
        let ext_ip: IpAddr = "8.8.8.8".parse().unwrap();

        let (_hub, ws_disp) = router.ws_upgrade_target();

        // 1. Mint oneshot_token over WebSocket -> must authorize subsequent HTTP request!
        let req_tok = br#"{"jsonrpc":"2.0","method":"access.oneshot_token","id":1}"#;
        let resp_tok: Value =
            serde_json::from_slice(&ws_disp.dispatch_ws_json(1, lo, req_tok).unwrap()).unwrap();
        let tok = resp_tok["result"].as_str().unwrap().to_string();
        assert!(router.is_authorized(&RequestAuth {
            client_ip: ext_ip,
            api_key: None,
            oneshot_token: Some(&tok),
            bearer_token: None,
        }));
        // Consumed after single use
        assert!(!router.is_authorized(&RequestAuth {
            client_ip: ext_ip,
            api_key: None,
            oneshot_token: Some(&tok),
            bearer_token: None,
        }));

        // 2. Rotate API key over WebSocket -> updates router.access AND persists to DB!
        let req_key = br#"{"jsonrpc":"2.0","method":"access.post_api_key","id":2}"#;
        let resp_key: Value =
            serde_json::from_slice(&ws_disp.dispatch_ws_json(1, lo, req_key).unwrap()).unwrap();
        let new_key = resp_key["result"].as_str().unwrap().to_string();
        assert_eq!(router.access.get_api_key(), new_key);
        assert_eq!(
            router.db.get_raw("moonraker", DB_API_KEY_PATH),
            Some(Value::String(new_key))
        );

        // 3. Mutate announcements subscriptions over WebSocket -> persists in router.announcements!
        let req_ann =
            br#"{"jsonrpc":"2.0","method":"server.announcements.post_feed","params":{"name":"mainsail"},"id":3}"#;
        let _ = ws_disp.dispatch_ws_json(1, lo, req_ann).unwrap();
        let feeds = router.announcements.feeds();
        assert!(feeds["feeds"]
            .as_array()
            .unwrap()
            .iter()
            .any(|v| v.as_str() == Some("mainsail")));

        router.shutdown();
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn jsonrpc_single_batch_notification_and_error_dispatch() {
        let tmp = std::env::temp_dir().join(format!("k2raker-rpc-unit-{}", fastrand::u64(..)));
        let mut cfg = MoonrakerConfig::default();
        cfg.server.klippy_uds_address = tmp.join("nonexistent_klippy.sock");
        let router = AppRouter::new(AppOptions::for_test(tmp.clone(), cfg)).unwrap();
        let lo: IpAddr = "127.0.0.1".parse().unwrap();

        // Batch containing: server.info (id: 1), notification without id, database post (id: 2),
        // database get with array key (id: 3), unknown method (id: 4).
        let batch = json!([
            { "jsonrpc": "2.0", "method": "server.info", "id": 1 },
            { "jsonrpc": "2.0", "method": "server.info" },
            {
                "jsonrpc": "2.0",
                "method": "server.database.post_item",
                "params": { "namespace": "lane_data", "key": "lane1.material", "value": "PLA" },
                "id": 2
            },
            {
                "jsonrpc": "2.0",
                "method": "server.database.get_item",
                "params": { "namespace": "lane_data", "key": ["lane1", "material"] },
                "id": 3
            },
            { "jsonrpc": "2.0", "method": "no.such.method", "id": 4 }
        ]);
        let raw = serde_json::to_vec(&batch).unwrap();
        let out = router
            .evaluate_jsonrpc_payload(Some(7), lo, true, &raw)
            .unwrap();
        let arr = out.as_array().unwrap();
        // Notification item must NOT emit a response entry -> 4 items in batch response!
        assert_eq!(arr.len(), 4);
        assert_eq!(arr[0]["id"], 1);
        assert_eq!(arr[0]["result"]["api_version"], json!([1, 4, 0]));
        assert_eq!(arr[0]["result"]["moonraker_version"], "v0.9.3-k2-rust");
        assert_eq!(arr[1]["id"], 2);
        assert_eq!(arr[2]["id"], 3);
        assert_eq!(arr[2]["result"]["value"], "PLA");
        assert_eq!(arr[3]["id"], 4);
        assert_eq!(arr[3]["error"]["code"], -32601);

        router.shutdown();
        let _ = fs::remove_dir_all(&tmp);
    }
}
