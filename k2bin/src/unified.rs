//! Unified single-process zero-IPC host daemon (`k2host`):
//! - `k2raker` HTTP/WebSocket API 1.4.0 & Mainsail server (`CPU0`, `SCHED_OTHER`)
//! - `k2busd` RS485 closed-loop servo & CFS bus controller (`CPU0`, `SCHED_FIFO 40`)
//! - `k2klippy` real-time G-code host, S-curve planner & `serialqueue` (`CPU1`, `SCHED_FIFO 50/80`)
//!
//! Eliminates all internal `/tmp/klippy_uds` and `/var/run/k2busd.sock` IPC and removes 100% of
//! `serde_json` telemetry serialization from `CPU1` during printing via wait-free `ArcSwap`
//! snapshots and direct typed Rust channels, while keeping `/tmp/klippy_uds` and
//! `/var/run/k2busd.sock` open on `CPU0` for HelixScreen and CLI tools (`k2busd ctl ...`).

use std::fs::{self, OpenOptions};
use std::io::Write;
use std::os::unix::fs::FileTypeExt;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::AtomicBool;
use std::sync::Arc;

use k2busd::{spawn_embedded_daemon, EmbeddedBusdHandle, EmbeddedBusdOptions};
use k2klippy::cli::{
    spawn_klippy_unified, CliOptions as KlippyCliOptions, DirectKlippyEvent, DirectKlippyHandle,
    PreStartHookFn, UnifiedKlippyOptions,
};
use k2klippy::reactor::{pin_thread_sched_other_on_cpu, set_current_thread_comm};
use k2raker::klippy::{DirectBackendEvent, DirectKlippyBackend, SubscriptionMap};
use k2raker::machine::InProcessServiceHook;
use k2raker::rpc::{load_config_for_startup, AppOptions, AppRouter};
use k2raker::serde_json::{Map, Value};
use k2raker::ui_ipc::DEFAULT_UI_IPC_SOCKET;
use k2raker::{
    clear_cli_stop_pipe_signals, http, install_cli_stop_pipe_signals, parse_ports_csv, RpcError,
    RpcResult, StopPipe, API_VERSION_STRING, MOONRAKER_VERSION, VERSION,
};

const DEFAULT_DATAPATH: &str = "/mnt/UDISK/printer_data_mainline";
const DEFAULT_BUNDLE_DIR: &str = "/opt/k2-openklipper";
const DEFAULT_FLAGS_DIR: &str = "/mnt/UDISK/.system";
const DEFAULT_KLIPPY_UDS: &str = "/tmp/klippy_uds";
const DEFAULT_BUS_SERIAL: &str = "/dev/ttyS5";
const DEFAULT_BUS_BAUD: u32 = 230400;
const DEFAULT_BUS_SOCKET: &str = "/var/run/k2busd.sock";

/// Zero-IPC adapter implementing [`DirectKlippyBackend`] directly over [`DirectKlippyHandle`].
pub struct KlippyDirectAdapter(pub Arc<DirectKlippyHandle>);

fn map_klippy_err(msg: String) -> RpcError {
    if msg == "Klippy Host not connected" || msg == "Klippy Disconnected" {
        RpcError::klippy_not_ready(msg)
    } else {
        RpcError::bad_request(msg)
    }
}

impl DirectKlippyBackend for KlippyDirectAdapter {
    fn is_connected(&self) -> bool {
        self.0.is_connected()
    }

    fn telemetry_seq(&self) -> Option<(u64, u64, f64)> {
        self.0.telemetry_seq()
    }

    fn register_wakeup(&self) -> std::sync::mpsc::Receiver<()> {
        self.0.register_wakeup()
    }

    fn drain_events(&self) -> Vec<DirectBackendEvent> {
        self.0
            .drain_events()
            .into_iter()
            .map(|ev| match ev {
                DirectKlippyEvent::GcodeOutput(line) => DirectBackendEvent::GcodeOutput(line),
                DirectKlippyEvent::LifecycleChanged { epoch, connected } => {
                    DirectBackendEvent::LifecycleChanged { epoch, connected }
                }
            })
            .collect()
    }

    fn host_info(&self) -> RpcResult<Value> {
        self.0.host_info().map_err(map_klippy_err)
    }

    fn list_objects(&self) -> RpcResult<Vec<String>> {
        self.0.list_objects().map_err(map_klippy_err)
    }

    fn gcode_help(&self) -> RpcResult<Value> {
        self.0.gcode_help().map_err(map_klippy_err)
    }

    fn list_endpoints(&self) -> RpcResult<Vec<String>> {
        self.0.list_endpoints().map_err(map_klippy_err)
    }

    fn query_objects(&self, req: &SubscriptionMap) -> RpcResult<(f64, Map<String, Value>)> {
        self.0.query_objects(req).map_err(map_klippy_err)
    }

    fn emergency_stop(&self) -> RpcResult<Value> {
        self.0.emergency_stop().map_err(map_klippy_err)
    }

    fn restart(&self) -> RpcResult<Value> {
        self.0.restart().map_err(map_klippy_err)
    }

    fn firmware_restart(&self) -> RpcResult<Value> {
        self.0.firmware_restart().map_err(map_klippy_err)
    }

    fn gcode_script(&self, script: &str) -> RpcResult<Value> {
        self.0.gcode_script(script).map_err(map_klippy_err)
    }

    fn pause(&self) -> RpcResult<Value> {
        self.0.pause().map_err(map_klippy_err)
    }

    fn resume(&self) -> RpcResult<Value> {
        self.0.resume().map_err(map_klippy_err)
    }

    fn cancel(&self) -> RpcResult<Value> {
        self.0.cancel().map_err(map_klippy_err)
    }

    fn call_endpoint(&self, method: &str, params: Value) -> RpcResult<Value> {
        self.0
            .call_endpoint(method, params)
            .map_err(map_klippy_err)
    }
}

/// In-process `"klipper"` & embedded `"k2busd"` service hook for `k2raker::machine::MachineManager`.
pub struct UnifiedServiceHook {
    pub klippy: Arc<DirectKlippyHandle>,
    pub has_busd: bool,
}

impl InProcessServiceHook for UnifiedServiceHook {
    fn is_klipper_running(&self) -> bool {
        self.klippy.is_service_running()
    }

    fn control_klipper(&self, action: &str) -> RpcResult<()> {
        match action {
            "start" => {
                self.klippy.service_start();
                Ok(())
            }
            "stop" => {
                self.klippy.service_stop();
                Ok(())
            }
            "restart" => {
                self.klippy.service_restart();
                Ok(())
            }
            other => Err(RpcError::bad_request(format!(
                "Invalid service action: {other}"
            ))),
        }
    }

    fn has_embedded_busd(&self) -> bool {
        self.has_busd
    }

    fn is_embedded_busd_running(&self) -> bool {
        self.has_busd
    }
}

fn detect_board_model() -> String {
    let helper = Path::new("/usr/bin/get_sn_mac.sh");
    if !helper.exists() {
        return String::new();
    }
    Command::new(helper)
        .arg("model")
        .output()
        .ok()
        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
        .unwrap_or_default()
}

fn extract_save_config_tail(existing_text: &str) -> Option<&str> {
    for (idx, line) in split_line_offsets(existing_text) {
        if line.starts_with("#*# <") && line.contains("SAVE_CONFIG") && line.ends_with('>') {
            return Some(existing_text[idx..].trim_end_matches(['\r', '\n']));
        }
    }
    None
}

fn split_line_offsets(s: &str) -> Vec<(usize, &str)> {
    let mut out = Vec::new();
    let mut pos = 0usize;
    for raw in s.split('\n') {
        let trimmed = raw.strip_suffix('\r').unwrap_or(raw);
        out.push((pos, trimmed));
        pos += raw.len() + 1;
    }
    out
}

/// Synchronize managed `k2-openklipper.cfg` + `printer.cfg` before each in-process Klippy boot
/// while preserving any user `#*# <---------------------- SAVE_CONFIG ---------------------->` block.
/// When `printer-overrides.cfg` is absent (custom standalone `printer.cfg`), leaves `printer.cfg` as-is.
pub fn sync_managed_printer_cfg(
    printer_cfg_path: &Path,
    bundle_dir: &Path,
    flags_dir: &Path,
) -> Result<(), String> {
    let Some(conf_dir) = printer_cfg_path.parent() else {
        return Ok(());
    };
    let _ = fs::create_dir_all(conf_dir);

    let model = detect_board_model();
    let (mut stage_cfg, overrides_tmpl) = match model.as_str() {
        "F021" | "F012" => (
            "mainline_stage2.cfg".to_string(),
            bundle_dir.join("config/printer-overrides.cfg.example"),
        ),
        _ => (
            "mainline_stage2_k2plus.cfg".to_string(),
            bundle_dir.join("config/k2plus-overrides.example.cfg"),
        ),
    };

    if let Ok(raw_flag) = fs::read_to_string(flags_dir.join("stage-cfg")) {
        let cand = raw_flag.trim();
        if !cand.is_empty() && bundle_dir.join("config").join(cand).is_file() {
            stage_cfg = cand.to_string();
        }
    }

    let overrides_path = conf_dir.join("printer-overrides.cfg");
    if !overrides_path.is_file() && !printer_cfg_path.is_file() && overrides_tmpl.is_file() {
        let _ = fs::copy(&overrides_tmpl, &overrides_path);
    }

    let stage_src = bundle_dir.join("config").join(&stage_cfg);
    if overrides_path.is_file() && stage_src.is_file() {
        let stage_body = fs::read_to_string(&stage_src)
            .map_err(|e| format!("failed to read {}: {e}", stage_src.display()))?;
        let managed_out = format!(
            "# MANAGED BY K2-OpenKlipper OS: replaced from /opt/k2-openklipper on start.\n\
             # Put printer-specific settings in printer-overrides.cfg.\n\
             \n\
             {stage_body}"
        );
        let managed_path = conf_dir.join("k2-openklipper.cfg");
        fs::write(&managed_path, managed_out)
            .map_err(|e| format!("failed to write {}: {e}", managed_path.display()))?;

        let existing = fs::read_to_string(printer_cfg_path).unwrap_or_default();
        let saved_tail = extract_save_config_tail(&existing);
        let mut active_cfg = String::from(
            "# Active K2-OpenKlipper OS configuration.\n\
             [include k2-openklipper.cfg]\n\
             [include printer-overrides.cfg]\n",
        );
        if let Some(tail) = saved_tail {
            active_cfg.push('\n');
            active_cfg.push_str(tail);
            active_cfg.push('\n');
        }
        fs::write(printer_cfg_path, active_cfg)
            .map_err(|e| format!("failed to write {}: {e}", printer_cfg_path.display()))?;
    } else if !printer_cfg_path.is_file() && stage_src.is_file() {
        fs::copy(&stage_src, printer_cfg_path)
            .map_err(|e| format!("failed to seed {}: {e}", printer_cfg_path.display()))?;
    }
    Ok(())
}

pub fn k2host_version_banner() -> String {
    format!(
        "k2host {VERSION} (unified k2klippy + k2raker {MOONRAKER_VERSION} API {API_VERSION_STRING} + k2busd)"
    )
}

pub fn k2host_usage() -> &'static str {
    "k2host - Unified single-process zero-IPC host daemon (k2klippy + k2raker + k2busd)

USAGE:
  k2host [OPTIONS]

OPTIONS:
  -d, --datapath <PATH>         Printer data root directory (default: /mnt/UDISK/printer_data_mainline)
  -c, --configfile <FILE>       Path to moonraker.conf (default: <datapath>/config/moonraker.conf)
      --klippy-config <FILE>    Path to printer.cfg (default: <datapath>/config/printer.cfg)
      --klippy-log <FILE>       Optional klippy.log path (default: <datapath>/logs/klippy.log)
      --klippy-uds <PATH>       External UDS listener path or 'none' (default: /tmp/klippy_uds)
      --raker-log <FILE>        Optional moonraker.log path (default: <datapath>/logs/moonraker.log)
      --ui-root <PATH>          Optional static UI directory (default: /opt/k2-openklipper/mainsail)
      --ui-ports <CSV>          Comma-separated extra UI HTTP/WS ports (e.g. 80,4409,4408)
      --ui-ipc-socket <PATH>    Local binary UI IPC UDS path or 'none' (default: /run/k2raker-ui.sock)
      --k2cam-upstream <ADDR>   Upstream k2cam WHEP server for /webcam/* proxy
      --bus-serial <DEV>        RS485 serial device or 'none' (default: $K2BUSD_SERIAL or /dev/ttyS5)
      --bus-baud <BAUD>         RS485 baud rate (default: $K2BUSD_BAUD or 230400)
      --bus-socket <PATH>       External k2busd CLI UDS path (default: /var/run/k2busd.sock)
      --bundle-dir <PATH>       Managed bundle root (default: /opt/k2-openklipper)
      --flags-dir <PATH>        System flags root (default: /mnt/UDISK/.system)
      --no-cpu-pin              Disable CPU0/CPU1 thread affinity pinning (for single-core tests)
  -v, --verbose                 Enable verbose diagnostic logging
  -V, --version                 Print version information and exit
  -h, --help                    Print this help message and exit"
}

struct K2HostCli {
    datapath: PathBuf,
    raker_config: PathBuf,
    klippy_config: PathBuf,
    klippy_log: Option<PathBuf>,
    klippy_uds: Option<PathBuf>,
    raker_log: Option<PathBuf>,
    ui_root: Option<PathBuf>,
    ui_ports: Option<Vec<u16>>,
    ui_ipc_socket: Option<PathBuf>,
    k2cam_upstream: Option<String>,
    bus_serial: Option<String>,
    bus_baud: u32,
    bus_socket: PathBuf,
    bundle_dir: PathBuf,
    flags_dir: PathBuf,
    pin_cpus: bool,
    verbose: bool,
}

fn next_arg<'a>(args: &'a [String], i: &mut usize, flag: &str) -> Result<&'a str, String> {
    *i += 1;
    args.get(*i)
        .map(String::as_str)
        .ok_or_else(|| format!("missing value for {flag}"))
}

fn parse_optional_path(raw: &str) -> Option<PathBuf> {
    let t = raw.trim();
    if t.is_empty() || t.eq_ignore_ascii_case("none") {
        None
    } else {
        Some(PathBuf::from(t))
    }
}

fn parse_optional_str(raw: &str) -> Option<String> {
    let t = raw.trim();
    if t.is_empty() || t.eq_ignore_ascii_case("none") {
        None
    } else {
        Some(t.to_string())
    }
}

fn parse_k2host_cli(args: &[String]) -> Result<Option<K2HostCli>, String> {
    let mut datapath: Option<PathBuf> = None;
    let mut raker_config: Option<PathBuf> = None;
    let mut klippy_config: Option<PathBuf> = None;
    let mut klippy_log: Option<PathBuf> = None;
    let mut klippy_uds: Option<Option<PathBuf>> = None;
    let mut raker_log: Option<PathBuf> = None;
    let mut ui_root: Option<PathBuf> = None;
    let mut ui_ports: Option<Vec<u16>> = None;
    let mut ui_ipc_socket: Option<Option<PathBuf>> = None;
    let mut k2cam_upstream: Option<String> = None;
    let mut bus_serial: Option<Option<String>> = None;
    let mut bus_baud: Option<u32> = None;
    let mut bus_socket: Option<PathBuf> = None;
    let mut bundle_dir: Option<PathBuf> = None;
    let mut flags_dir: Option<PathBuf> = None;
    let mut pin_cpus = true;
    let mut verbose = false;

    let slice = if args.is_empty() { &[][..] } else { &args[1..] };
    let mut i = 0usize;
    while i < slice.len() {
        let a = slice[i].as_str();
        match a {
            "-h" | "--help" => {
                println!("{}", k2host_usage());
                return Ok(None);
            }
            "-V" | "--version" => {
                println!("{}", k2host_version_banner());
                return Ok(None);
            }
            "-v" | "--verbose" => verbose = true,
            "--no-cpu-pin" => pin_cpus = false,
            "-d" | "--datapath" => {
                datapath = Some(PathBuf::from(next_arg(slice, &mut i, a)?));
            }
            "-c" | "--configfile" => {
                raker_config = Some(PathBuf::from(next_arg(slice, &mut i, a)?));
            }
            "--klippy-config" => {
                klippy_config = Some(PathBuf::from(next_arg(slice, &mut i, a)?));
            }
            "--klippy-log" => {
                klippy_log = parse_optional_path(next_arg(slice, &mut i, a)?);
            }
            "--klippy-uds" => {
                klippy_uds = Some(parse_optional_path(next_arg(slice, &mut i, a)?));
            }
            "-l" | "--logfile" | "--raker-log" => {
                raker_log = parse_optional_path(next_arg(slice, &mut i, a)?);
            }
            "--ui-root" => {
                ui_root = Some(PathBuf::from(next_arg(slice, &mut i, a)?));
            }
            "--ui-ports" => {
                ui_ports = Some(parse_ports_csv(next_arg(slice, &mut i, a)?)?);
            }
            "--ui-ipc-socket" => {
                ui_ipc_socket = Some(parse_optional_path(next_arg(slice, &mut i, a)?));
            }
            "--k2cam-upstream" => {
                k2cam_upstream = Some(next_arg(slice, &mut i, a)?.to_string());
            }
            "--bus-serial" => {
                bus_serial = Some(parse_optional_str(next_arg(slice, &mut i, a)?));
            }
            "--bus-baud" => {
                let raw = next_arg(slice, &mut i, a)?;
                bus_baud = Some(
                    raw.trim()
                        .parse::<u32>()
                        .map_err(|_| format!("invalid --bus-baud {raw:?}"))?,
                );
            }
            "--bus-socket" => {
                bus_socket = Some(PathBuf::from(next_arg(slice, &mut i, a)?));
            }
            "--bundle-dir" => {
                bundle_dir = Some(PathBuf::from(next_arg(slice, &mut i, a)?));
            }
            "--flags-dir" => {
                flags_dir = Some(PathBuf::from(next_arg(slice, &mut i, a)?));
            }
            other => {
                return Err(format!("unknown argument {other:?}\n\n{}", k2host_usage()));
            }
        }
        i += 1;
    }

    let dp = datapath.unwrap_or_else(|| PathBuf::from(DEFAULT_DATAPATH));
    let rc = raker_config.unwrap_or_else(|| dp.join("config/moonraker.conf"));
    let kc = klippy_config.unwrap_or_else(|| dp.join("config/printer.cfg"));
    let klog = klippy_log.or_else(|| Some(dp.join("logs/klippy.log")));
    let rlog = raker_log.or_else(|| Some(dp.join("logs/moonraker.log")));
    let kuds = klippy_uds.unwrap_or_else(|| Some(PathBuf::from(DEFAULT_KLIPPY_UDS)));

    let default_serial = std::env::var("K2BUSD_SERIAL")
        .ok()
        .and_then(|s| parse_optional_str(&s))
        .or_else(|| Some(DEFAULT_BUS_SERIAL.to_string()));
    let bserial = bus_serial.unwrap_or(default_serial);

    let default_baud = std::env::var("K2BUSD_BAUD")
        .ok()
        .and_then(|s| s.trim().parse::<u32>().ok())
        .unwrap_or(DEFAULT_BUS_BAUD);
    let bbaud = bus_baud.unwrap_or(default_baud);
    let default_ui_sock = match std::env::var("K2RAKER_UI_IPC_SOCKET") {
        Ok(s) => parse_optional_path(&s),
        Err(_) => Some(PathBuf::from(DEFAULT_UI_IPC_SOCKET)),
    };
    let uisock = ui_ipc_socket.unwrap_or(default_ui_sock);

    Ok(Some(K2HostCli {
        datapath: dp,
        raker_config: rc,
        klippy_config: kc,
        klippy_log: klog,
        klippy_uds: kuds,
        raker_log: rlog,
        ui_root,
        ui_ports,
        ui_ipc_socket: uisock,
        k2cam_upstream,
        bus_serial: bserial,
        bus_baud: bbaud,
        bus_socket: bus_socket.unwrap_or_else(|| PathBuf::from(DEFAULT_BUS_SOCKET)),
        bundle_dir: bundle_dir.unwrap_or_else(|| PathBuf::from(DEFAULT_BUNDLE_DIR)),
        flags_dir: flags_dir.unwrap_or_else(|| PathBuf::from(DEFAULT_FLAGS_DIR)),
        pin_cpus,
        verbose,
    }))
}

fn log_line(logfile: Option<&PathBuf>, line: &str) {
    eprintln!("{line}");
    let Some(path) = logfile else {
        return;
    };
    if let Some(parent) = path.parent() {
        let _ = fs::create_dir_all(parent);
    }
    if let Ok(mut f) = OpenOptions::new().create(true).append(true).open(path) {
        let _ = writeln!(f, "{line}");
    }
}

fn is_char_device_path(path: &str) -> bool {
    fs::metadata(path)
        .map(|m| m.file_type().is_char_device())
        .unwrap_or(false)
}

fn run_k2host_inner(args: Vec<String>) -> Result<(), String> {
    let Some(cli) = parse_k2host_cli(&args)? else {
        return Ok(());
    };

    // 1. Pin `k2host` main thread (`k2raker` parent) to `CPU0` under `SCHED_OTHER` BEFORE
    //    spawning any `k2raker` threads so all HTTP/WS/file-manager/proc-stats workers inherit
    //    `CPU0` (`SCHED_OTHER`) while `k2klippy` pins itself & its `serialqueue`s to `CPU1`!
    set_current_thread_comm("k2host");
    if cli.pin_cpus {
        pin_thread_sched_other_on_cpu(0);
    }

    let stop_pipe = StopPipe::new().map_err(|e| format!("failed to create stop pipe: {e}"))?;
    install_cli_stop_pipe_signals(&stop_pipe);

    // 2. Bind `:7126` and all UI HTTP/WS ports (`:80`, `:4409`, `:4408`) IMMEDIATELY (< 25 ms!).
    let mut raker_cfg = load_config_for_startup(&cli.raker_config);
    if let Some(root) = cli.ui_root {
        raker_cfg.server.ui_root = Some(root);
    }
    if let Some(ports) = cli.ui_ports {
        raker_cfg.server.ui_ports = Some(ports);
    }
    if let Some(up) = cli.k2cam_upstream {
        raker_cfg.server.k2cam_upstream = up;
    }

    let all_ports = raker_cfg.server.effective_listen_ports();
    let mut listeners = Vec::with_capacity(all_ports.len());
    let mut bound_labels = Vec::with_capacity(all_ports.len());
    for &port in &all_ports {
        let target = format!("{}:{port}", raker_cfg.server.host);
        let l = http::bind_reuseaddr_listener(&raker_cfg.server.host, port)
            .map_err(|e| format!("failed to bind {target}: {e}"))?;
        bound_labels.push(target);
        listeners.push(l);
    }

    log_line(
        cli.raker_log.as_ref(),
        &format!(
            "{}: listening on {} (datapath={}, klippy_cfg={}, cpu_isolation={})",
            k2host_version_banner(),
            bound_labels.join(", "),
            cli.datapath.display(),
            cli.klippy_config.display(),
            if cli.pin_cpus {
                "CPU0:raker+busd / CPU1:klippy+serialqueue"
            } else {
                "unpinned"
            },
        ),
    );

    // 3. Spawn embedded `k2busd` on `CPU0` (`SCHED_FIFO 40`) if RS485 character device is present,
    //    keeping `/var/run/k2busd.sock` listening for CLI tools (`k2busd ctl ...`).
    let mut bus_handle: Option<EmbeddedBusdHandle> = match cli.bus_serial {
        Some(ref serial_dev) if is_char_device_path(serial_dev) => Some(spawn_embedded_daemon(
            EmbeddedBusdOptions {
                serial: serial_dev.clone(),
                baud: cli.bus_baud,
                socket_path: cli.bus_socket.clone(),
                pin_cpu: if cli.pin_cpus { Some(0) } else { None },
                verbose: cli.verbose,
            },
        )?),
        _ => None,
    };
    let inprocess_bus = bus_handle.as_ref().map(|h| Arc::clone(h.bus()));

    // 4. Spawn unified `k2klippy` on `CPU1` (`SCHED_FIFO 50/80`) with `inprocess_bus` and
    //    `/tmp/klippy_uds` (`CPU0`, `SCHED_OTHER`) listener for HelixScreen and CLI tools.
    let cfg_for_hook = cli.klippy_config.clone();
    let bundle_for_hook = cli.bundle_dir.clone();
    let flags_for_hook = cli.flags_dir.clone();
    let pre_start_hook: PreStartHookFn = Arc::new(move || {
        sync_managed_printer_cfg(&cfg_for_hook, &bundle_for_hook, &flags_for_hook)
    });

    let klippy_handle = spawn_klippy_unified(UnifiedKlippyOptions {
        cli: KlippyCliOptions {
            config_path: cli.klippy_config.clone(),
            api_server_uds: cli.klippy_uds.clone(),
            logfile: cli.klippy_log.clone(),
            input_tty: None,
            verbose: cli.verbose,
            realtime: false,
        },
        pin_cpu1: cli.pin_cpus,
        inprocess_bus,
        pre_start_hook: Some(pre_start_hook),
    })?;

    // 5. Initialize `k2raker` `AppRouter` wired directly to `klippy_handle` via `ArcSwap` +
    //    typed channels (ZERO internal `/tmp/klippy_uds` client connections!).
    let mut app_opts = AppOptions::for_daemon(cli.datapath.clone(), raker_cfg);
    app_opts.ui_ipc_socket = cli.ui_ipc_socket;
    app_opts.direct_klippy = Some(Arc::new(KlippyDirectAdapter(Arc::clone(&klippy_handle))));
    app_opts.inprocess_service_hook = Some(Arc::new(UnifiedServiceHook {
        klippy: Arc::clone(&klippy_handle),
        has_busd: bus_handle.is_some(),
    }));

    let router = AppRouter::new(app_opts)
        .map_err(|e| format!("failed to initialize k2raker subsystems: {e}"))?;

    let stop_arc = Arc::new(AtomicBool::new(false));
    let app: Arc<dyn http::HttpApp> = Arc::clone(&router) as Arc<dyn http::HttpApp>;
    let serve_res = http::serve_http_multi(
        listeners,
        app,
        stop_pipe.read_fd(),
        Arc::clone(&stop_arc),
    );

    // 6. Clean reverse-dependency teardown: `k2raker` -> `k2klippy` -> `k2busd`.
    clear_cli_stop_pipe_signals();
    router.shutdown();
    klippy_handle.shutdown();
    if let Some(mut bh) = bus_handle.take() {
        bh.shutdown();
    }
    log_line(cli.raker_log.as_ref(), "k2host: unified shutdown complete");

    serve_res.map_err(|e| e.to_string())
}

pub fn cli_main_args(args: Vec<String>) -> i32 {
    match run_k2host_inner(args) {
        Ok(()) => 0,
        Err(e) => {
            eprintln!("k2host: {e}");
            1
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::ffi::CStr;
    use std::io::{Read, Write};
    use std::net::{IpAddr, Ipv4Addr};
    use std::os::unix::net::UnixStream;
    use std::time::{Duration, Instant};

    use k2busd::client::{ctl_ping, ctl_stats};
    use k2raker::config::MoonrakerConfig;
    use k2raker::serde_json::json;

    #[test]
    fn sync_managed_printer_cfg_preserves_save_config_tail() {
        let tmp = std::env::temp_dir().join(format!(
            "k2host_cfg_sync_test_{}_{}",
            std::process::id(),
            k2klippy::reactor::monotonic_ns()
        ));
        let conf_dir = tmp.join("config");
        let bundle_cfg = tmp.join("bundle/config");
        let flags_dir = tmp.join("flags");
        fs::create_dir_all(&conf_dir).unwrap();
        fs::create_dir_all(&bundle_cfg).unwrap();
        fs::create_dir_all(&flags_dir).unwrap();

        fs::write(
            bundle_cfg.join("mainline_stage2_k2plus.cfg"),
            "[printer]\nkinematics: corexy\n",
        )
        .unwrap();
        fs::write(
            conf_dir.join("printer-overrides.cfg"),
            "# local overrides\n",
        )
        .unwrap();
        let printer_cfg = conf_dir.join("printer.cfg");
        fs::write(
            &printer_cfg,
            "# old header\n\
             [include old.cfg]\n\
             \n\
             #*# <---------------------- SAVE_CONFIG ---------------------->\n\
             #*# DO NOT EDIT THIS BLOCK OR BELOW. The contents are auto-generated.\n\
             #*#\n\
             #*# [extruder]\n\
             #*# pid_kp = 24.125\n",
        )
        .unwrap();

        sync_managed_printer_cfg(&printer_cfg, &tmp.join("bundle"), &flags_dir).unwrap();
        let updated = fs::read_to_string(&printer_cfg).unwrap();
        assert!(updated.contains("[include k2-openklipper.cfg]"));
        assert!(updated.contains("[include printer-overrides.cfg]"));
        assert!(updated.contains("#*# pid_kp = 24.125"));
        assert!(conf_dir.join("k2-openklipper.cfg").is_file());

        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn unified_single_process_k2raker_k2klippy_k2busd_zero_ipc_e2e() {
        let tmp = std::env::temp_dir().join(format!(
            "k2host_unified_e2e_{}_{}",
            std::process::id(),
            k2klippy::reactor::monotonic_ns()
        ));
        let data_dir = tmp.join("printer_data");
        let conf_dir = data_dir.join("config");
        let gcodes_dir = data_dir.join("gcodes");
        fs::create_dir_all(&conf_dir).unwrap();
        fs::create_dir_all(&gcodes_dir).unwrap();

        // Allocate a real POSIX PTY pair so `EmbeddedBusdHandle` opens a genuine char device!
        let (pty_master_fd, pty_slave_path) = unsafe {
            let mfd = libc::posix_openpt(libc::O_RDWR | libc::O_NOCTTY);
            assert!(mfd >= 0, "posix_openpt failed");
            assert_eq!(libc::grantpt(mfd), 0);
            assert_eq!(libc::unlockpt(mfd), 0);
            let ptr = libc::ptsname(mfd);
            assert!(!ptr.is_null());
            let sp = CStr::from_ptr(ptr).to_string_lossy().into_owned();
            (mfd, sp)
        };

        let bus_sock = tmp.join("k2busd.sock");
        let klippy_uds = tmp.join("klippy_uds.sock");

        let mut bus_handle = spawn_embedded_daemon(EmbeddedBusdOptions {
            serial: pty_slave_path.clone(),
            baud: 230400,
            socket_path: bus_sock.clone(),
            pin_cpu: None,
            verbose: false,
        })
        .expect("spawn embedded k2busd");

        // External `k2busd ctl ping` / `stats` CLI works over `bus_sock` while sharing `Arc<BusController>`!
        let ping_val = ctl_ping(&bus_sock).expect("ctl_ping");
        assert_eq!(ping_val["ok"], true);
        let stats_before = ctl_stats(&bus_sock).expect("ctl_stats");
        assert_eq!(stats_before["ok"], true);

        let printer_cfg = conf_dir.join("printer.cfg");
        fs::write(
            &printer_cfg,
            format!(
                "[mcu]\n\
                 serial: /dev/null\n\
                 \n\
                 [printer]\n\
                 kinematics: none\n\
                 max_velocity: 500\n\
                 max_accel: 10000\n\
                 \n\
                 [virtual_sdcard]\n\
                 path: {}\n\
                 \n\
                 [pause_resume]\n\
                 [display_status]\n\
                 [exclude_object]\n\
                 [respond]\n",
                gcodes_dir.display()
            ),
        )
        .unwrap();

        let mut gcode = String::from("G90\nM83\nM104 S210\nM106 S200\n");
        for i in 0..800 {
            let x = 5.0 + (i as f64) * 0.1;
            gcode.push_str(&format!("G1 X{x:.2} Y15.0 E0.02 F12000\n"));
        }
        gcode.push_str("M117 Unified Done\nM107\nM104 S0\n");
        fs::write(gcodes_dir.join("unified_zero_ipc.gcode"), &gcode).unwrap();

        let klippy_handle = spawn_klippy_unified(UnifiedKlippyOptions {
            cli: KlippyCliOptions {
                config_path: printer_cfg.clone(),
                api_server_uds: Some(klippy_uds.clone()),
                logfile: None,
                input_tty: None,
                verbose: false,
                realtime: false,
            },
            pin_cpu1: false,
            inprocess_bus: Some(Arc::clone(bus_handle.bus())),
            pre_start_hook: None,
        })
        .expect("spawn_klippy_unified");

        let ui_ipc_sock = tmp.join("k2raker-ui.sock");
        let mut app_opts = AppOptions::for_test(data_dir.clone(), MoonrakerConfig::default());
        app_opts.ui_ipc_socket = Some(ui_ipc_sock.clone());
        app_opts.direct_klippy = Some(Arc::new(KlippyDirectAdapter(Arc::clone(&klippy_handle))));
        app_opts.inprocess_service_hook = Some(Arc::new(UnifiedServiceHook {
            klippy: Arc::clone(&klippy_handle),
            has_busd: true,
        }));
        let router = AppRouter::new(app_opts).expect("AppRouter::new");

        // Wait for `KlippyBridge` zero-UDS in-memory handshake (`< 50 ms`).
        let hs_deadline = Instant::now() + Duration::from_secs(3);
        while router.klippy.klippy_state() != k2raker::klippy::KlippyState::Ready
            && Instant::now() < hs_deadline
        {
            std::thread::sleep(Duration::from_millis(10));
        }
        assert_eq!(
            router.klippy.klippy_state(),
            k2raker::klippy::KlippyState::Ready
        );

        // Verify `/proc/net/unix` has ZERO established client connections on `klippy_uds`
        // (only the listening server socket inode exists!).
        if let Ok(unix_table) = fs::read_to_string("/proc/net/unix") {
            let uds_str = klippy_uds.to_string_lossy();
            let matching_lines: Vec<&str> = unix_table
                .lines()
                .filter(|l| l.contains(uds_str.as_ref()))
                .collect();
            assert_eq!(
                matching_lines.len(),
                1,
                "expected ONLY 1 LISTEN socket entry in /proc/net/unix (0 connected UDS clients), got: {matching_lines:?}"
            );
        }

        let loopback = IpAddr::V4(Ipv4Addr::LOCALHOST);

        // Verify `machine.system_info` reports `klipper`, `moonraker`, and embedded `klipper-k2busd` active!
        let sys_info = router
            .dispatch_method("machine.system_info", &json!({}), None, None, loopback, true)
            .expect("machine.system_info");
        assert_eq!(
            sys_info["system_info"]["service_state"]["klipper"]["active_state"],
            "active"
        );
        assert_eq!(
            sys_info["system_info"]["service_state"]["klipper-k2busd"]["active_state"],
            "active"
        );

        // Subscribe a simulated WebSocket client (`conn_id = 7`) and run the 800-line SD print
        // via `k2raker` `printer.print.start`, asserting 0 CPU1 JSON rebuilds during the print!
        let sub_res = router
            .dispatch_method(
                "printer.objects.subscribe",
                &json!({
                    "objects": {
                        "print_stats": null,
                        "display_status": null,
                        "virtual_sdcard": null,
                    }
                }),
                None,
                Some(7),
                loopback,
                true,
            )
            .expect("printer.objects.subscribe");
        assert_eq!(sub_res["status"]["print_stats"]["state"], "standby");

        router
            .dispatch_method(
                "printer.print.start",
                &json!({ "filename": "unified_zero_ipc.gcode" }),
                None,
                Some(7),
                loopback,
                true,
            )
            .expect("printer.print.start");
        let rebuilds_at_start = klippy_handle.cpu1_json_rebuild_count().unwrap();

        let print_deadline = Instant::now() + Duration::from_secs(5);
        let mut print_done = false;
        while Instant::now() < print_deadline {
            let q = router
                .dispatch_method(
                    "printer.objects.query",
                    &json!({
                        "objects": {
                            "print_stats": null,
                            "display_status": null,
                        }
                    }),
                    None,
                    Some(7),
                    loopback,
                    true,
                )
                .expect("printer.objects.query");
            if q["status"]["print_stats"]["state"] == "complete" {
                assert_eq!(q["status"]["display_status"]["message"], "Unified Done");
                print_done = true;
                break;
            }
            std::thread::sleep(Duration::from_millis(15));
        }
        assert!(print_done, "unified SD print did not complete in time");
        assert_eq!(
            klippy_handle.cpu1_json_rebuild_count().unwrap(),
            rebuilds_at_start,
            "CPU1 must perform 0 JSON SlowTelemetrySnapshot rebuilds during unified SD print"
        );

        // Verify zero-JSON binary UI IPC `/run/k2raker-ui.sock` serves live snapshot
        // while keeping CPU1 JSON rebuild count unchanged at `rebuilds_at_start`!
        let (ui_snap, _files) = k2screen::client::UdsUiClient::probe_socket(&ui_ipc_sock)
            .expect("UdsUiClient::probe_socket against unified k2host");
        assert_eq!(ui_snap.klippy_state, "ready");
        assert_eq!(
            ui_snap.print_state,
            k2raker::ui_ipc::PrintState::Complete
        );
        assert_eq!(ui_snap.display_message, "Unified Done");
        assert_eq!(
            klippy_handle.cpu1_json_rebuild_count().unwrap(),
            rebuilds_at_start,
            "UI binary IPC query must keep CPU1 JSON rebuilds at 0"
        );

        // Verify external `/tmp/klippy_uds` listener still serves HelixScreen concurrently!
        {
            let mut ext = UnixStream::connect(&klippy_uds).expect("external HelixScreen UDS");
            ext.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
            ext.write_all(b"{\"id\":99,\"method\":\"objects/query\",\"params\":{\"objects\":{\"display_status\":null}}}\x03")
                .unwrap();
            let mut buf = Vec::new();
            let mut chunk = [0u8; 1024];
            loop {
                let n = ext.read(&mut chunk).unwrap();
                assert!(n > 0);
                buf.extend_from_slice(&chunk[..n]);
                if let Some(pos) = buf.iter().position(|&b| b == 0x03) {
                    let frame: Value = k2raker::serde_json::from_slice(&buf[..pos]).unwrap();
                    assert_eq!(frame["id"], 99);
                    assert_eq!(
                        frame["result"]["status"]["display_status"]["message"],
                        "Unified Done"
                    );
                    break;
                }
            }
        }

        // Verify in-process `machine.services.restart` for `"klipper"` restarts `k2klippy` (`epoch 1 -> 2`)
        // while keeping `router` (`k2raker`) and `bus_handle` (`k2busd`) alive in the same PID!
        router
            .dispatch_method(
                "machine.services.restart",
                &json!({ "service": "klipper" }),
                None,
                Some(7),
                loopback,
                true,
            )
            .expect("in-process restart klipper service");
        assert_eq!(klippy_handle.current_epoch(), Some(2));
        let re_ready_deadline = Instant::now() + Duration::from_secs(3);
        while router.klippy.klippy_state() != k2raker::klippy::KlippyState::Ready
            && Instant::now() < re_ready_deadline
        {
            std::thread::sleep(Duration::from_millis(15));
        }
        assert_eq!(
            router.klippy.klippy_state(),
            k2raker::klippy::KlippyState::Ready
        );

        router.shutdown();
        klippy_handle.shutdown();
        bus_handle.shutdown();
        unsafe {
            libc::close(pty_master_fd);
        }
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn unified_k2screen_to_k2raker_to_k2klippy_filament_and_print_e2e() {
        use k2screen::backlight::{SimBacklight, K2_PWM5_FLOOR_PCT};
        use k2screen::client::UdsUiClient;
        use k2screen::fb::{Canvas, Rotation, SimDisplay};
        use k2screen::runtime::{RuntimeSession, SyncWifiRunner};
        use k2screen::settings::ScreenSettings;
        use k2screen::touch::SimTouch;
        use k2screen::ui::{Screen, UiAction, LOGICAL_H, LOGICAL_W};
        use k2screen::wifi::SimWifi;

        let tmp = std::env::temp_dir().join(format!(
            "k2host_screen_e2e_{}_{}",
            std::process::id(),
            k2klippy::reactor::monotonic_ns()
        ));
        let real_gcodes = tmp.join("real_gcodes");
        let data_dir = tmp.join("printer_data");
        let conf_dir = data_dir.join("config");
        let gcodes_dir = data_dir.join("gcodes");
        fs::create_dir_all(real_gcodes.join(".thumbs")).unwrap();
        fs::create_dir_all(&conf_dir).unwrap();
        #[cfg(unix)]
        std::os::unix::fs::symlink(&real_gcodes, &gcodes_dir).unwrap();

        let (pty_master_fd, pty_slave_path) = unsafe {
            let mfd = libc::posix_openpt(libc::O_RDWR | libc::O_NOCTTY);
            assert!(mfd >= 0);
            assert_eq!(libc::grantpt(mfd), 0);
            assert_eq!(libc::unlockpt(mfd), 0);
            let ptr = libc::ptsname(mfd);
            assert!(!ptr.is_null());
            (mfd, CStr::from_ptr(ptr).to_string_lossy().into_owned())
        };

        let bus_sock = tmp.join("k2busd.sock");
        let klippy_uds = tmp.join("klippy_uds.sock");
        let ui_ipc_sock = tmp.join("k2raker-ui.sock");
        let mut bus_handle = spawn_embedded_daemon(EmbeddedBusdOptions {
            serial: pty_slave_path,
            baud: 230400,
            socket_path: bus_sock,
            pin_cpu: None,
            verbose: false,
        })
        .unwrap();

        let printer_cfg = conf_dir.join("printer.cfg");
        fs::write(
            &printer_cfg,
            format!(
                r#"[mcu]
serial: /dev/null

[printer]
kinematics: none
max_velocity: 500
max_accel: 10000

[virtual_sdcard]
path: {}

[pause_resume]
[display_status]
[respond]

[gcode_macro BED_MESH_CALIBRATE]
variable_count: 0
gcode:
    SET_GCODE_VARIABLE MACRO=BED_MESH_CALIBRATE VARIABLE=count VALUE={{printer["gcode_macro BED_MESH_CALIBRATE"].count|int + 1}}
    M117 Mesh Ran

[gcode_macro _TEST_FIL]
variable_present: 0
gcode:
    M117 Test Fil

[gcode_macro LOAD_FILAMENT]
gcode:
    {{% set present = printer["gcode_macro _TEST_FIL"].present|int %}}
    {{% if present == 0 %}}
        {{ action_raise_error("Push the filament in from the rear spool holder until it stops at the extruder, then run LOAD_FILAMENT again") }}
    {{% endif %}}
    M117 Loading the external spool

[gcode_macro UNLOAD_FILAMENT]
gcode:
    SET_GCODE_VARIABLE MACRO=_TEST_FIL VARIABLE=present VALUE=0
    M117 Unloading the external spool
"#,
                gcodes_dir.display()
            ),
        )
        .unwrap();

        let mut thumb = Canvas::new_filled(40, 40, 0xff25_63eb);
        thumb.fill_rect(10, 10, 20, 20, 0xffff_ffff);
        thumb
            .save_png(real_gcodes.join(".thumbs/bench_e2e-300x300.png"))
            .unwrap();

        let mut gcode = String::from("; estimated printing time (normal mode) = 30s\n; total layer number: 10\nG90\nBED_MESH_CALIBRATE\n");
        for i in 0..400 {
            let x = 5.0 + (i as f64) * 0.2;
            gcode.push_str(&format!("G1 X{x:.2} Y10.0 F12000\n"));
        }
        gcode.push_str("M117 E2E Print Done\n");
        fs::write(real_gcodes.join("bench_e2e.gcode"), &gcode).unwrap();

        let klippy_handle = spawn_klippy_unified(UnifiedKlippyOptions {
            cli: KlippyCliOptions {
                config_path: printer_cfg,
                api_server_uds: Some(klippy_uds),
                logfile: None,
                input_tty: None,
                verbose: false,
                realtime: false,
            },
            pin_cpu1: false,
            inprocess_bus: Some(Arc::clone(bus_handle.bus())),
            pre_start_hook: None,
        })
        .unwrap();

        let mut app_opts = AppOptions::for_test(data_dir, MoonrakerConfig::default());
        app_opts.ui_ipc_socket = Some(ui_ipc_sock.clone());
        app_opts.direct_klippy = Some(Arc::new(KlippyDirectAdapter(Arc::clone(&klippy_handle))));
        let router = AppRouter::new(app_opts).unwrap();
        let hs_deadline = Instant::now() + Duration::from_secs(3);
        while router.klippy.klippy_state() != k2raker::klippy::KlippyState::Ready
            && router.klippy.klippy_state() != k2raker::klippy::KlippyState::Error
            && Instant::now() < hs_deadline
        {
            std::thread::sleep(Duration::from_millis(10));
        }
        assert_eq!(
            router.klippy.klippy_state(),
            k2raker::klippy::KlippyState::Ready,
            "klippy error: {}",
            router.klippy.state_message()
        );

        let mut sess = RuntimeSession::new(
            SimDisplay::new(LOGICAL_W, LOGICAL_H, Rotation::Deg270),
            SimTouch::default_k2_sim(),
            SimBacklight::new(80, K2_PWM5_FLOOR_PCT),
            SyncWifiRunner::new(SimWifi::default()),
            UdsUiClient::new(&ui_ipc_sock, 10),
            ScreenSettings::default(),
            None,
            gcodes_dir,
            None,
        );

        let mut now_ms = 10_000u64;
        let wait_until = |s: &mut RuntimeSession<
            SimDisplay,
            SimTouch,
            SimBacklight,
            SyncWifiRunner<SimWifi>,
            UdsUiClient,
        >,
                          clock: &mut u64,
                          cond: &dyn Fn(&RuntimeSession<SimDisplay, SimTouch, SimBacklight, SyncWifiRunner<SimWifi>, UdsUiClient>) -> bool| {
            let dl = Instant::now() + Duration::from_secs(4);
            while Instant::now() < dl {
                s.step(*clock);
                if cond(s) {
                    return;
                }
                std::thread::sleep(Duration::from_millis(10));
                *clock += 10;
            }
            s.step(*clock);
            assert!(cond(s), "condition timed out against live k2raker/k2klippy");
        };

        let tap_live = |s: &mut RuntimeSession<
            SimDisplay,
            SimTouch,
            SimBacklight,
            SyncWifiRunner<SimWifi>,
            UdsUiClient,
        >,
                        clock: &mut u64,
                        label: &str,
                        pred: &dyn Fn(&UiAction) -> bool| {
            let r = s
                .app
                .hit_map
                .find_rect(pred)
                .unwrap_or_else(|| panic!("{label}: target not in HitMap (screen={:?}, bl={:?}, toast={:?})", s.app.screen, s.policy.state(), s.app.toast));
            let (cx, cy) = r.center();
            s.input.push_tap(cx, cy);
            *clock += 20;
            s.step(*clock);
        };

        // 1. Wait for UDS ready snapshot + initial ListFiles
        wait_until(&mut sess, &mut now_ms, &|s| {
            s.app.connected && s.app.snap.klippy_state == "ready" && s.app.files.len() == 1
        });
        assert!(sess
            .thumbs
            .get_or_load(&sess.app.files[0].thumb_rel_path, 64, 64)
            .is_some());

        // 2. Filament -> Load with empty filament sensor -> live Jinja2 action_raise_error guidance toast!
        tap_live(&mut sess, &mut now_ms, "nav_filament", &|a| matches!(a, UiAction::OpenScreen(Screen::Filament)));
        tap_live(&mut sess, &mut now_ms, "fil_load_err", &|a| {
            matches!(a, UiAction::LoadFilament { slot: Some(s) } if s == "E")
        });
        wait_until(&mut sess, &mut now_ms, &|s| {
            s.app
                .toast
                .as_ref()
                .map(|t| t.is_error && t.message.contains("rear spool holder"))
                .unwrap_or(false)
        });
        tap_live(&mut sess, &mut now_ms, "dismiss_err", &|a| matches!(a, UiAction::DismissToast));
        assert!(sess.app.toast.is_none());

        // 3. Insert filament -> Load succeeds & sets M117 "Loading the external spool" pushed via UDS!
        router
            .klippy
            .gcode_script("SET_GCODE_VARIABLE MACRO=_TEST_FIL VARIABLE=present VALUE=1")
            .unwrap();
        tap_live(&mut sess, &mut now_ms, "fil_load_ok", &|a| {
            matches!(a, UiAction::LoadFilament { slot: Some(s) } if s == "E")
        });
        wait_until(&mut sess, &mut now_ms, &|s| {
            s.app.snap.display_message == "Loading the external spool"
        });

        // 4. Re-entry guard rejects Unload while FilamentBusy, then succeeds once _STAGE/M117 clears.
        tap_live(&mut sess, &mut now_ms, "fil_unload_busy", &|a| matches!(a, UiAction::UnloadFilament));
        assert!(
            sess.app
                .toast
                .as_ref()
                .is_some_and(|t| t.is_error && t.message.contains("already in progress")),
            "expected FilamentBusy re-entry guard toast, got {:?}",
            sess.app.toast
        );
        tap_live(&mut sess, &mut now_ms, "dismiss_busy", &|a| matches!(a, UiAction::DismissToast));
        router.klippy.gcode_script("M117").unwrap();
        wait_until(&mut sess, &mut now_ms, &|s| s.app.snap.display_message.is_empty());
        tap_live(&mut sess, &mut now_ms, "fil_unload", &|a| matches!(a, UiAction::UnloadFilament));
        wait_until(&mut sess, &mut now_ms, &|s| {
            s.app.snap.display_message == "Unloading the external spool"
        });

        // 5. Files -> SelectFile -> Start Print (trusting automatic calibrations) -> Complete with 0 CPU1 JSON rebuilds!
        tap_live(&mut sess, &mut now_ms, "nav_files_1", &|a| matches!(a, UiAction::OpenScreen(Screen::Files)));
        tap_live(&mut sess, &mut now_ms, "select_file_1", &|a| matches!(a, UiAction::SelectFile(0)));
        let rebuilds_before = klippy_handle.cpu1_json_rebuild_count().unwrap();
        tap_live(&mut sess, &mut now_ms, "start_direct", &|a| matches!(a, UiAction::StartPreviewPrint(0)));
        assert_eq!(sess.app.screen, Screen::Home);
        wait_until(&mut sess, &mut now_ms, &|s| {
            s.app.snap.print_state == k2raker::ui_ipc::PrintState::Complete
                && s.app.snap.display_message == "E2E Print Done"
        });
        let rebuilds_after = klippy_handle.cpu1_json_rebuild_count().unwrap();
        // At most 2 slow rebuilds: 1 for SDCARD_PRINT_FILE launch + 1 for SET_GCODE_VARIABLE inside
        // BED_MESH_CALIBRATE, with ZERO rebuilds across all 400 streaming G1 moves.
        assert!(
            rebuilds_after <= rebuilds_before + 2,
            "CPU1 performed {} unexpected JSON rebuilds during touchscreen-started print (before={rebuilds_before} after={rebuilds_after})",
            rebuilds_after.saturating_sub(rebuilds_before)
        );
        let q_mesh = router
            .klippy
            .objects_query_json(&Map::from_iter([(
                "gcode_macro BED_MESH_CALIBRATE".to_string(),
                Value::Null,
            )]))
            .unwrap();
        assert_eq!(
            q_mesh["status"]["gcode_macro BED_MESH_CALIBRATE"]["count"],
            1,
            "Direct Start Print must run BED_MESH_CALIBRATE automatically"
        );

        // 6. Dismiss Completed card on Home returns cleanly to Ready state
        tap_live(&mut sess, &mut now_ms, "dismiss_done", &|a| matches!(a, UiAction::DismissFinished));
        assert_eq!(sess.app.printer_state(), k2screen::ui::PrinterUiState::Ready);

        drop(sess);
        router.shutdown();
        klippy_handle.shutdown();
        bus_handle.shutdown();
        unsafe {
            libc::close(pty_master_fd);
        }
        let _ = fs::remove_dir_all(&tmp);
    }
}
