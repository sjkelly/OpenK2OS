//! `k2raker` daemon entrypoint — instant `< 25 ms` `:7126` TCP bind, self-pipe
//! `SIGTERM`/`SIGINT` handling, and static ARMv7 Moonraker API 1.4.0 service loop.

use std::env;
use std::fs::{self, OpenOptions};
use std::io::Write;
use std::net::TcpListener;
use std::path::PathBuf;
use std::process;
use std::sync::atomic::{AtomicBool, AtomicI32, Ordering};
use std::sync::Arc;

use k2raker::http::{serve_http, HttpApp};
use k2raker::rpc::{load_config_for_startup, AppOptions, AppRouter};
use k2raker::{StopPipe, API_VERSION_STRING, MOONRAKER_VERSION, VERSION};

const DEFAULT_DATAPATH: &str = "/mnt/UDISK/printer_data_mainline";

static STOP_FLAG: AtomicBool = AtomicBool::new(false);
static STOP_PIPE_WR: AtomicI32 = AtomicI32::new(-1);

extern "C" fn handle_signal(_sig: libc::c_int) {
    STOP_FLAG.store(true, Ordering::SeqCst);
    let fd = STOP_PIPE_WR.load(Ordering::SeqCst);
    if fd >= 0 {
        let b = 1u8;
        unsafe {
            libc::write(fd, &b as *const u8 as *const libc::c_void, 1);
        }
    }
}

fn version_banner() -> String {
    format!("k2raker {VERSION} (Moonraker {MOONRAKER_VERSION} API {API_VERSION_STRING})")
}

fn usage() -> &'static str {
    "k2raker - Static pure-Rust Moonraker API 1.4.0 server for Creality K2 OpenKlipper

USAGE:
  k2raker [OPTIONS]

OPTIONS:
  -d, --datapath <PATH>     Printer data root directory (default: /mnt/UDISK/printer_data_mainline)
  -c, --configfile <FILE>   Path to moonraker.conf (default: <datapath>/config/moonraker.conf)
  -l, --logfile <FILE>      Optional log file path (default: <datapath>/logs/moonraker.log)
  -v, --verbose             Enable verbose diagnostic logging
  -V, --version             Print version information and exit
  -h, --help                Print this help message and exit"
}

struct CliArgs {
    datapath: PathBuf,
    configfile: PathBuf,
    logfile: Option<PathBuf>,
    verbose: bool,
}

fn next_arg<'a>(args: &'a [String], i: &mut usize, flag: &str) -> Result<&'a str, String> {
    *i += 1;
    args.get(*i)
        .map(String::as_str)
        .ok_or_else(|| format!("missing value for {flag}"))
}

fn parse_cli(args: &[String]) -> Result<Option<CliArgs>, String> {
    let mut datapath: Option<PathBuf> = None;
    let mut configfile: Option<PathBuf> = None;
    let mut logfile: Option<PathBuf> = None;
    let mut verbose = false;

    let mut i = 0;
    while i < args.len() {
        let a = args[i].as_str();
        match a {
            "-h" | "--help" => {
                println!("{}", usage());
                return Ok(None);
            }
            "-V" | "--version" => {
                println!("{}", version_banner());
                return Ok(None);
            }
            "-v" | "--verbose" => verbose = true,
            "-d" | "--datapath" => {
                datapath = Some(PathBuf::from(next_arg(args, &mut i, a)?));
            }
            "-c" | "--configfile" => {
                configfile = Some(PathBuf::from(next_arg(args, &mut i, a)?));
            }
            "-l" | "--logfile" => {
                logfile = Some(PathBuf::from(next_arg(args, &mut i, a)?));
            }
            other if other.starts_with("--datapath=") => {
                datapath = Some(PathBuf::from(&other["--datapath=".len()..]));
            }
            other if other.starts_with("--configfile=") => {
                configfile = Some(PathBuf::from(&other["--configfile=".len()..]));
            }
            other if other.starts_with("--logfile=") => {
                logfile = Some(PathBuf::from(&other["--logfile=".len()..]));
            }
            other => {
                return Err(format!("unknown argument {other:?}\n\n{}", usage()));
            }
        }
        i += 1;
    }

    let dp = datapath.unwrap_or_else(|| PathBuf::from(DEFAULT_DATAPATH));
    let cf = configfile.unwrap_or_else(|| dp.join("config").join("moonraker.conf"));
    Ok(Some(CliArgs {
        datapath: dp,
        configfile: cf,
        logfile,
        verbose,
    }))
}

fn log_startup_line(logfile: Option<&PathBuf>, line: &str) {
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

fn run() -> Result<(), String> {
    unsafe {
        libc::signal(libc::SIGPIPE, libc::SIG_IGN);
    }

    let raw_args: Vec<String> = env::args().skip(1).collect();
    let Some(cli) = parse_cli(&raw_args)? else {
        return Ok(());
    };

    let stop_pipe = StopPipe::new().map_err(|e| format!("failed to create stop pipe: {e}"))?;
    STOP_PIPE_WR.store(stop_pipe.write_fd(), Ordering::SeqCst);
    unsafe {
        libc::signal(
            libc::SIGTERM,
            handle_signal as *const () as libc::sighandler_t,
        );
        libc::signal(
            libc::SIGINT,
            handle_signal as *const () as libc::sighandler_t,
        );
    }

    let cfg = load_config_for_startup(&cli.configfile);
    let bind_target = format!("{}:{}", cfg.server.host, cfg.server.port);

    // CRITICAL COLD-BOOT FAST PATH:
    // Bind TcpListener (`0.0.0.0:7126`) IMMEDIATELY (< 25 ms from exec!) BEFORE opening
    // SQLite/JSON DB, scanning metadata, or connecting `/tmp/klippy_uds` so HelixScreen
    // (`nc -z 127.0.0.1 7126`) and `nginx` connect with zero cold-boot retry delay!
    let listener = TcpListener::bind((cfg.server.host.as_str(), cfg.server.port))
        .map_err(|e| format!("failed to bind {bind_target}: {e}"))?;

    let effective_log = cli
        .logfile
        .clone()
        .or_else(|| Some(cli.datapath.join("logs").join("moonraker.log")));
    log_startup_line(
        effective_log.as_ref(),
        &format!(
            "{}: listening on {} (datapath={}, config={})",
            version_banner(),
            bind_target,
            cli.datapath.display(),
            cli.configfile.display(),
        ),
    );

    let router = AppRouter::new(AppOptions::for_daemon(cli.datapath.clone(), cfg))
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

    let stop_arc = Arc::new(AtomicBool::new(false));
    let app: Arc<dyn HttpApp> = Arc::clone(&router) as Arc<dyn HttpApp>;
    let serve_res = serve_http(listener, app, stop_pipe.read_fd(), Arc::clone(&stop_arc));

    STOP_PIPE_WR.store(-1, Ordering::SeqCst);
    router.shutdown();
    log_startup_line(effective_log.as_ref(), "k2raker: shutdown complete");

    serve_res.map_err(|e| e.to_string())
}

fn main() {
    if let Err(e) = run() {
        eprintln!("k2raker: {e}");
        process::exit(1);
    }
}
