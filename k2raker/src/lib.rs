//! `k2raker` — static pure-Rust Moonraker v0.9.3 (API 1.4.0) daemon for Creality K2.

use std::fmt;
use std::io;
use std::os::fd::RawFd;
use std::sync::Arc;
use std::time::{SystemTime, UNIX_EPOCH};

use bytes as _;
use k2busd as _;
use serde::{Deserialize, Serialize};
pub use serde_json;
use serde_json::Value;
use slab as _;

pub mod config;
pub mod data_store;
pub mod database;
pub mod files;
pub mod helix;
pub mod history;
pub mod http;
pub mod klippy;
pub mod machine;
pub mod mdns;
pub mod octoprint;
pub mod rpc;
pub mod stubs;
pub mod ui_ipc;
pub mod webcams;
pub mod ws;

pub const VERSION: &str = env!("CARGO_PKG_VERSION");
pub const MOONRAKER_VERSION: &str = "v0.9.3-k2-rust";
pub const API_VERSION: [u32; 3] = [1, 4, 0];
pub const API_VERSION_STRING: &str = "1.4.0";

/// Broadcast a JSON-RPC 2.0 notification `(method, params)` to all connected WebSocket clients.
///
/// `params` normalization in `ws`:
/// - `Value::Null` (or empty `Value::Array`) -> omits `"params"` (`{"jsonrpc":"2.0","method":...}`)
/// - non-empty `Value::Array(v)` -> sent as `"params": v`
/// - any `Value::Object` / `Value::String` / scalar -> wrapped in a 1-element array `[params]`
pub type NotifyFn = Arc<dyn Fn(&str, Value) + Send + Sync>;

/// Send a JSON-RPC 2.0 notification `(conn_id, method, params)` to a single WebSocket client.
/// Uses the same `params` normalization rules as [`NotifyFn`].
pub type ClientNotifyFn = Arc<dyn Fn(u64, &str, Value) + Send + Sync>;

/// Hook invoked with the merged `print_stats` object whenever Klippy `print_stats` updates.
pub type PrintStatsHook = Arc<dyn Fn(&Value) + Send + Sync>;

/// No-op broadcast callback for unit tests.
pub fn noop_notify() -> NotifyFn {
    Arc::new(|_, _| {})
}

/// No-op per-client callback for unit tests.
pub fn noop_client_notify() -> ClientNotifyFn {
    Arc::new(|_, _, _| {})
}

/// Normalize notification `params` into Moonraker's JSON-RPC 2.0 array convention.
/// Returns `None` when `"params"` should be omitted (e.g. `notify_klippy_ready`).
pub fn normalize_notify_params(params: Value) -> Option<Value> {
    match params {
        Value::Null => None,
        Value::Array(arr) if arr.is_empty() => None,
        Value::Array(arr) => Some(Value::Array(arr)),
        other => Some(Value::Array(vec![other])),
    }
}

/// Current Unix wall-clock timestamp in seconds (`f64`), matching Python `time.time()`.
pub fn unix_now_f64() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

/// Unified error type across JSON-RPC 2.0 methods and HTTP REST endpoints.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct RpcError {
    pub code: i32,
    pub http_status: u16,
    pub message: String,
}

pub type RpcResult<T = Value> = Result<T, RpcError>;

impl RpcError {
    pub fn new(code: i32, http_status: u16, message: impl Into<String>) -> Self {
        Self {
            code,
            http_status,
            message: message.into(),
        }
    }

    pub fn bad_request(message: impl Into<String>) -> Self {
        Self::new(400, 400, message)
    }

    pub fn unauthorized(message: impl Into<String>) -> Self {
        Self::new(401, 401, message)
    }

    pub fn forbidden(message: impl Into<String>) -> Self {
        Self::new(403, 403, message)
    }

    pub fn not_found(message: impl Into<String>) -> Self {
        Self::new(404, 404, message)
    }

    pub fn method_not_allowed(message: impl Into<String>) -> Self {
        Self::new(405, 405, message)
    }

    pub fn conflict(message: impl Into<String>) -> Self {
        Self::new(409, 409, message)
    }

    pub fn payload_too_large(message: impl Into<String>) -> Self {
        Self::new(413, 413, message)
    }

    pub fn internal(message: impl Into<String>) -> Self {
        Self::new(500, 500, message)
    }

    pub fn klippy_not_ready(message: impl Into<String>) -> Self {
        Self::new(503, 503, message)
    }

    pub fn invalid_request(message: impl Into<String>) -> Self {
        Self::new(-32600, 400, message)
    }

    pub fn method_not_found(message: impl Into<String>) -> Self {
        Self::new(-32601, 404, message)
    }

    pub fn invalid_params(message: impl Into<String>) -> Self {
        Self::new(-32602, 400, message)
    }
}

impl fmt::Display for RpcError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.message)
    }
}

impl std::error::Error for RpcError {}

impl From<io::Error> for RpcError {
    fn from(err: io::Error) -> Self {
        let status = match err.kind() {
            io::ErrorKind::NotFound => 404,
            io::ErrorKind::PermissionDenied => 403,
            io::ErrorKind::AlreadyExists => 409,
            io::ErrorKind::InvalidInput | io::ErrorKind::InvalidData => 400,
            _ => 500,
        };
        Self::new(status as i32, status, err.to_string())
    }
}

/// Non-blocking `O_CLOEXEC` self-pipe for instant `poll()` shutdown wakeup.
pub struct StopPipe {
    read_fd: RawFd,
    write_fd: RawFd,
}

impl StopPipe {
    pub fn new() -> io::Result<Self> {
        let mut fds = [0 as libc::c_int; 2];
        if unsafe { libc::pipe(fds.as_mut_ptr()) } != 0 {
            return Err(io::Error::last_os_error());
        }
        for fd in fds {
            unsafe {
                let flags = libc::fcntl(fd, libc::F_GETFL);
                libc::fcntl(fd, libc::F_SETFL, flags | libc::O_NONBLOCK);
                let fd_flags = libc::fcntl(fd, libc::F_GETFD);
                libc::fcntl(fd, libc::F_SETFD, fd_flags | libc::FD_CLOEXEC);
            }
        }
        Ok(Self {
            read_fd: fds[0],
            write_fd: fds[1],
        })
    }

    pub fn read_fd(&self) -> RawFd {
        self.read_fd
    }

    pub fn write_fd(&self) -> RawFd {
        self.write_fd
    }

    pub fn trigger(&self) {
        let b = 1u8;
        unsafe {
            libc::write(self.write_fd, &b as *const u8 as *const libc::c_void, 1);
        }
    }
}

impl Drop for StopPipe {
    fn drop(&mut self) {
        unsafe {
            libc::close(self.read_fd);
            libc::close(self.write_fd);
        }
    }
}

const DEFAULT_DATAPATH: &str = "/mnt/UDISK/printer_data_mainline";

static CLI_STOP_FLAG: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
static CLI_STOP_PIPE_WR: std::sync::atomic::AtomicI32 = std::sync::atomic::AtomicI32::new(-1);

extern "C" fn handle_cli_signal(_sig: libc::c_int) {
    CLI_STOP_FLAG.store(true, std::sync::atomic::Ordering::SeqCst);
    let fd = CLI_STOP_PIPE_WR.load(std::sync::atomic::Ordering::SeqCst);
    if fd >= 0 {
        let b = 1u8;
        unsafe {
            libc::write(fd, &b as *const u8 as *const libc::c_void, 1);
        }
    }
}

pub fn version_banner() -> String {
    format!("k2raker {VERSION} (Moonraker {MOONRAKER_VERSION} API {API_VERSION_STRING})")
}

pub fn cli_usage() -> &'static str {
    "k2raker - Static pure-Rust Moonraker API 1.4.0 & Mainsail UI server for Creality K2 OpenKlipper

USAGE:
  k2raker [OPTIONS]

OPTIONS:
  -d, --datapath <PATH>         Printer data root directory (default: /mnt/UDISK/printer_data_mainline)
  -c, --configfile <FILE>       Path to moonraker.conf (default: <datapath>/config/moonraker.conf)
  -l, --logfile <FILE>          Optional log file path (default: <datapath>/logs/moonraker.log)
      --ui-root <PATH>          Optional static UI directory (default: /opt/k2-openklipper/mainsail if present)
      --ui-ports <CSV>          Comma-separated extra UI HTTP/WS ports (default: 4409,4408 when port == 7126)
      --ui-ipc-socket <PATH>    Local binary UI IPC UDS path or 'none' (default: /run/k2raker-ui.sock)
      --k2cam-upstream <ADDR>   Upstream k2cam WHEP server for /webcam/* proxy (default: 127.0.0.1:8080)
  -v, --verbose                 Enable verbose diagnostic logging
  -V, --version                 Print version information and exit
  -h, --help                    Print this help message and exit"
}

struct CliArgs {
    datapath: std::path::PathBuf,
    configfile: std::path::PathBuf,
    logfile: Option<std::path::PathBuf>,
    ui_root: Option<std::path::PathBuf>,
    ui_ports: Option<Vec<u16>>,
    ui_ipc_socket: Option<Option<std::path::PathBuf>>,
    k2cam_upstream: Option<String>,
    verbose: bool,
}

fn next_cli_arg<'a>(args: &'a [String], i: &mut usize, flag: &str) -> Result<&'a str, String> {
    *i += 1;
    args.get(*i)
        .map(String::as_str)
        .ok_or_else(|| format!("missing value for {flag}"))
}

pub fn parse_ports_csv(raw: &str) -> Result<Vec<u16>, String> {
    let trimmed = raw.trim();
    if trimmed.is_empty() || trimmed.eq_ignore_ascii_case("none") {
        return Ok(Vec::new());
    }
    let mut out = Vec::new();
    for part in trimmed.split(',') {
        let p = part.trim();
        if p.is_empty() {
            continue;
        }
        let port = p
            .parse::<u16>()
            .map_err(|_| format!("invalid UI port in --ui-ports: {p:?}"))?;
        if !out.contains(&port) {
            out.push(port);
        }
    }
    Ok(out)
}

fn parse_cli(args: &[String]) -> Result<Option<CliArgs>, String> {
    let mut datapath: Option<std::path::PathBuf> = None;
    let mut configfile: Option<std::path::PathBuf> = None;
    let mut logfile: Option<std::path::PathBuf> = None;
    let mut ui_root: Option<std::path::PathBuf> = None;
    let mut ui_ports: Option<Vec<u16>> = None;
    let mut ui_ipc_socket: Option<Option<std::path::PathBuf>> = None;
    let mut k2cam_upstream: Option<String> = None;
    let mut verbose = false;

    let mut i = 0;
    while i < args.len() {
        let a = args[i].as_str();
        match a {
            "-h" | "--help" => {
                println!("{}", cli_usage());
                return Ok(None);
            }
            "-V" | "--version" => {
                println!("{}", version_banner());
                return Ok(None);
            }
            "-v" | "--verbose" => verbose = true,
            "-d" | "--datapath" => {
                datapath = Some(std::path::PathBuf::from(next_cli_arg(args, &mut i, a)?));
            }
            "-c" | "--configfile" => {
                configfile = Some(std::path::PathBuf::from(next_cli_arg(args, &mut i, a)?));
            }
            "-l" | "--logfile" => {
                logfile = Some(std::path::PathBuf::from(next_cli_arg(args, &mut i, a)?));
            }
            "--ui-root" => {
                ui_root = Some(std::path::PathBuf::from(next_cli_arg(args, &mut i, a)?));
            }
            "--ui-ports" => {
                ui_ports = Some(parse_ports_csv(next_cli_arg(args, &mut i, a)?)?);
            }
            "--ui-ipc-socket" => {
                ui_ipc_socket = Some(parse_opt_path_cli(next_cli_arg(args, &mut i, a)?));
            }
            "--k2cam-upstream" => {
                k2cam_upstream = Some(next_cli_arg(args, &mut i, a)?.to_string());
            }
            other if other.starts_with("--datapath=") => {
                datapath = Some(std::path::PathBuf::from(&other["--datapath=".len()..]));
            }
            other if other.starts_with("--configfile=") => {
                configfile = Some(std::path::PathBuf::from(&other["--configfile=".len()..]));
            }
            other if other.starts_with("--logfile=") => {
                logfile = Some(std::path::PathBuf::from(&other["--logfile=".len()..]));
            }
            other if other.starts_with("--ui-root=") => {
                ui_root = Some(std::path::PathBuf::from(&other["--ui-root=".len()..]));
            }
            other if other.starts_with("--ui-ports=") => {
                ui_ports = Some(parse_ports_csv(&other["--ui-ports=".len()..])?);
            }
            other if other.starts_with("--ui-ipc-socket=") => {
                ui_ipc_socket = Some(parse_opt_path_cli(&other["--ui-ipc-socket=".len()..]));
            }
            other if other.starts_with("--k2cam-upstream=") => {
                k2cam_upstream = Some(other["--k2cam-upstream=".len()..].to_string());
            }
            other => {
                return Err(format!("unknown argument {other:?}\n\n{}", cli_usage()));
            }
        }
        i += 1;
    }

    let dp = datapath.unwrap_or_else(|| std::path::PathBuf::from(DEFAULT_DATAPATH));
    let cf = configfile.unwrap_or_else(|| dp.join("config").join("moonraker.conf"));
    Ok(Some(CliArgs {
        datapath: dp,
        configfile: cf,
        logfile,
        ui_root,
        ui_ports,
        ui_ipc_socket,
        k2cam_upstream,
        verbose,
    }))
}

fn parse_opt_path_cli(raw: &str) -> Option<std::path::PathBuf> {
    let t = raw.trim();
    if t.is_empty() || t.eq_ignore_ascii_case("none") {
        None
    } else {
        Some(std::path::PathBuf::from(t))
    }
}

fn log_startup_line(logfile: Option<&std::path::PathBuf>, line: &str) {
    use std::io::Write as _;
    eprintln!("{line}");
    let Some(path) = logfile else {
        return;
    };
    if let Some(parent) = path.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    if let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(path) {
        let _ = writeln!(f, "{line}");
    }
}

fn run_cli_with_args(args: Vec<String>) -> Result<(), String> {
    unsafe {
        libc::signal(libc::SIGPIPE, libc::SIG_IGN);
    }

    let flag_slice = if args.is_empty() { &[][..] } else { &args[1..] };
    let Some(cli) = parse_cli(flag_slice)? else {
        return Ok(());
    };

    CLI_STOP_FLAG.store(false, std::sync::atomic::Ordering::SeqCst);
    let stop_pipe = StopPipe::new().map_err(|e| format!("failed to create stop pipe: {e}"))?;
    CLI_STOP_PIPE_WR.store(stop_pipe.write_fd(), std::sync::atomic::Ordering::SeqCst);
    unsafe {
        libc::signal(
            libc::SIGTERM,
            handle_cli_signal as *const () as libc::sighandler_t,
        );
        libc::signal(
            libc::SIGINT,
            handle_cli_signal as *const () as libc::sighandler_t,
        );
    }

    let mut cfg = rpc::load_config_for_startup(&cli.configfile);
    if let Some(root) = cli.ui_root {
        cfg.server.ui_root = Some(root);
    }
    if let Some(ports) = cli.ui_ports {
        cfg.server.ui_ports = Some(ports);
    }
    if let Some(up) = cli.k2cam_upstream {
        cfg.server.k2cam_upstream = up;
    }

    let all_ports = cfg.server.effective_listen_ports();
    let mut listeners = Vec::with_capacity(all_ports.len());
    let mut bound_labels = Vec::with_capacity(all_ports.len());

    // CRITICAL COLD-BOOT FAST PATH:
    // Bind `:7126` and all UI ports (`:4409`, `:4408`) IMMEDIATELY (< 25 ms from exec!)
    // BEFORE opening SQLite/JSON DB, scanning metadata, or connecting `/tmp/klippy_uds`!
    for &port in &all_ports {
        let target = format!("{}:{port}", cfg.server.host);
        let l = http::bind_reuseaddr_listener(&cfg.server.host, port)
            .map_err(|e| format!("failed to bind {target}: {e}"))?;
        bound_labels.push(target);
        listeners.push(l);
    }

    let effective_log = cli
        .logfile
        .clone()
        .or_else(|| Some(cli.datapath.join("logs").join("moonraker.log")));
    log_startup_line(
        effective_log.as_ref(),
        &format!(
            "{}: listening on {} (datapath={}, config={})",
            version_banner(),
            bound_labels.join(", "),
            cli.datapath.display(),
            cli.configfile.display(),
        ),
    );

    let mut app_opts = rpc::AppOptions::for_daemon(cli.datapath.clone(), cfg);
    if let Some(explicit) = cli.ui_ipc_socket {
        app_opts.ui_ipc_socket = explicit;
    } else if let Ok(env_val) = std::env::var("K2RAKER_UI_IPC_SOCKET") {
        app_opts.ui_ipc_socket = parse_opt_path_cli(&env_val);
    }
    let router = rpc::AppRouter::new(app_opts)
        .map_err(|e| format!("failed to initialize k2raker subsystems: {e}"))?;

    if cli.verbose {
        log_startup_line(
            effective_log.as_ref(),
            &format!(
                "k2raker: initialized roots={:?}",
                router.files.registered_directories()
            ),
        );
    }

    let stop_arc = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let app: Arc<dyn http::HttpApp> = Arc::clone(&router) as Arc<dyn http::HttpApp>;
    let serve_res = http::serve_http_multi(
        listeners,
        app,
        stop_pipe.read_fd(),
        Arc::clone(&stop_arc),
    );

    CLI_STOP_PIPE_WR.store(-1, std::sync::atomic::Ordering::SeqCst);
    router.shutdown();
    log_startup_line(effective_log.as_ref(), "k2raker: shutdown complete");

    serve_res.map_err(|e| e.to_string())
}

/// Install `SIGPIPE=IGN` and `SIGINT`/`SIGTERM` handlers wired to `stop_pipe` so
/// unified `k2host` and standalone `k2raker` wake `serve_http_multi` cleanly on exit.
pub fn install_cli_stop_pipe_signals(stop_pipe: &StopPipe) {
    unsafe {
        libc::signal(libc::SIGPIPE, libc::SIG_IGN);
    }
    CLI_STOP_FLAG.store(false, std::sync::atomic::Ordering::SeqCst);
    CLI_STOP_PIPE_WR.store(stop_pipe.write_fd(), std::sync::atomic::Ordering::SeqCst);
    unsafe {
        libc::signal(
            libc::SIGTERM,
            handle_cli_signal as *const () as libc::sighandler_t,
        );
        libc::signal(
            libc::SIGINT,
            handle_cli_signal as *const () as libc::sighandler_t,
        );
    }
}

pub fn clear_cli_stop_pipe_signals() {
    CLI_STOP_PIPE_WR.store(-1, std::sync::atomic::Ordering::SeqCst);
}

/// Multi-call library CLI entrypoint (`args[0]` is the invoked program/applet name).
pub fn cli_main_args(args: Vec<String>) -> i32 {
    match run_cli_with_args(args) {
        Ok(()) => 0,
        Err(e) => {
            eprintln!("k2raker: {e}");
            1
        }
    }
}

/// Standard CLI entrypoint forwarding `std::env::args().collect()` to [`cli_main_args`].
pub fn cli_main() -> i32 {
    cli_main_args(std::env::args().collect())
}
