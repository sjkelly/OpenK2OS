#![deny(warnings)]
//! Klipper-compatible CLI entrypoint and runtime supervisor for `k2klippy`.
//!
//! Supports standard Klipper flags:
//! - `-a <uds_path>` / `--api-server <uds_path>` (`/tmp/klippy_uds` Unix domain socket)
//! - `-l <logfile>` / `--logfile <logfile>` (append-mode host log file)
//! - `-I <input_tty>` / `--input-tty <input_tty>` (optional pseudo-TTY symlink for legacy serial G-code)
//! - `-v` / `--verbose`, `-V` / `--version`, `-h` / `--help`
//! - `<printer.cfg>` positional configuration file path.

use std::ffi::CStr;
use std::fs::{self, OpenOptions};
use std::io::Write;
use std::os::unix::fs::symlink;
use std::os::unix::io::{AsRawFd, RawFd};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::thread::{self, JoinHandle};

use crate::config::KlipperConfig;
use crate::gcode::{parse_gcode_line, GCodeHost};
use crate::reactor::{
    enable_realtime, pin_thread_sched_other_on_cpu, Reactor, ReactorWaker, EVENT_READ,
};
use crate::webhooks::{HostStartInfo, WebhooksServer};

pub const K2KLIPPY_VERSION: &str = "v0.12.0-k2klippy-rust";

static SIGINT_OR_SIGTERM: AtomicBool = AtomicBool::new(false);
static ACTIVE_SIGNAL_WAKER: Mutex<Option<ReactorWaker>> = Mutex::new(None);

extern "C" fn handle_termination_signal(_sig: libc::c_int) {
    SIGINT_OR_SIGTERM.store(true, Ordering::Release);
    if let Ok(guard) = ACTIVE_SIGNAL_WAKER.try_lock() {
        if let Some(ref waker) = *guard {
            waker.request_stop();
        }
    }
}

fn install_signal_handlers(waker: ReactorWaker) {
    SIGINT_OR_SIGTERM.store(false, Ordering::Release);
    if let Ok(mut guard) = ACTIVE_SIGNAL_WAKER.lock() {
        *guard = Some(waker);
    }
    // SAFETY: Installs async-signal-safe termination handler for SIGINT/SIGTERM and ignores SIGPIPE.
    unsafe {
        libc::signal(libc::SIGPIPE, libc::SIG_IGN);
        libc::signal(
            libc::SIGINT,
            handle_termination_signal as *const () as libc::sighandler_t,
        );
        libc::signal(
            libc::SIGTERM,
            handle_termination_signal as *const () as libc::sighandler_t,
        );
    }
}

/// Parsed command-line options for `k2klippy`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CliOptions {
    pub config_path: PathBuf,
    pub api_server_uds: Option<PathBuf>,
    pub logfile: Option<PathBuf>,
    pub input_tty: Option<PathBuf>,
    pub verbose: bool,
    pub realtime: bool,
}

/// Outcome of parsing CLI arguments before booting the host.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CliParseOutcome {
    Run(CliOptions),
    Help(String),
    Version(String),
}

/// Usage banner returned by `-h` / `--help`.
pub fn usage_text(program: &str) -> String {
    format!(
        "Usage: {program} [options] <printer.cfg>\n\
         \n\
         Options:\n\
           -a, --api-server <path>   Unix domain socket path for Klipper webhooks API\n\
           -l, --logfile <path>      Write host log messages to <path>\n\
           -I, --input-tty <path>    Create G-code pseudo-terminal symlink at <path>\n\
           -r, --realtime            Attempt mlockall + SCHED_FIFO real-time scheduling\n\
           -v, --verbose             Enable verbose startup logging\n\
           -V, --version             Print version and exit\n\
           -h, --help                Show this help message and exit\n"
    )
}

/// Parse `std::env::args()`-style CLI arguments (where `args[0]` is the binary name).
pub fn parse_cli_args(args: &[String]) -> Result<CliParseOutcome, String> {
    let program = args
        .first()
        .map(|s| s.as_str())
        .unwrap_or("k2klippy");

    let mut config_path: Option<PathBuf> = None;
    let mut api_server_uds: Option<PathBuf> = None;
    let mut logfile: Option<PathBuf> = None;
    let mut input_tty: Option<PathBuf> = None;
    let mut verbose = false;
    let mut realtime = false;

    let mut i = 1usize;
    while i < args.len() {
        let arg = args[i].as_str();
        match arg {
            "-h" | "--help" => return Ok(CliParseOutcome::Help(usage_text(program))),
            "-V" | "--version" => {
                return Ok(CliParseOutcome::Version(format!(
                    "k2klippy {}",
                    K2KLIPPY_VERSION
                )));
            }
            "-v" | "--verbose" => {
                verbose = true;
                i += 1;
            }
            "-r" | "--realtime" => {
                realtime = true;
                i += 1;
            }
            "-a" | "--api-server" => {
                let val = args
                    .get(i + 1)
                    .ok_or_else(|| format!("Option '{}' requires a socket path", arg))?;
                api_server_uds = Some(PathBuf::from(val));
                i += 2;
            }
            "-l" | "--logfile" => {
                let val = args
                    .get(i + 1)
                    .ok_or_else(|| format!("Option '{}' requires a log file path", arg))?;
                logfile = Some(PathBuf::from(val));
                i += 2;
            }
            "-I" | "--input-tty" => {
                let val = args
                    .get(i + 1)
                    .ok_or_else(|| format!("Option '{}' requires a TTY path", arg))?;
                input_tty = Some(PathBuf::from(val));
                i += 2;
            }
            // Compat flags accepted by upstream `klippy.py` (`-d`, `-i`, `-o`, `-w`):
            "-d" | "--dictionary" | "-i" | "--debuginput" | "-o" | "--debugoutput" => {
                if i + 1 >= args.len() {
                    return Err(format!("Option '{}' requires an argument", arg));
                }
                i += 2;
            }
            "-w" => {
                i += 1;
            }
            _ if arg.starts_with("--api-server=") => {
                api_server_uds = Some(PathBuf::from(&arg["--api-server=".len()..]));
                i += 1;
            }
            _ if arg.starts_with("--logfile=") => {
                logfile = Some(PathBuf::from(&arg["--logfile=".len()..]));
                i += 1;
            }
            _ if arg.starts_with("--input-tty=") => {
                input_tty = Some(PathBuf::from(&arg["--input-tty=".len()..]));
                i += 1;
            }
            _ if arg.starts_with('-') => {
                return Err(format!("Unknown CLI option '{}'", arg));
            }
            positional => {
                if config_path.is_some() {
                    return Err(format!(
                        "Unexpected extra positional argument '{}'",
                        positional
                    ));
                }
                config_path = Some(PathBuf::from(positional));
                i += 1;
            }
        }
    }

    let Some(cfg_path) = config_path else {
        return Err(format!(
            "Missing <printer.cfg> argument.\n\n{}",
            usage_text(program)
        ));
    };

    Ok(CliParseOutcome::Run(CliOptions {
        config_path: cfg_path,
        api_server_uds,
        logfile,
        input_tty,
        verbose,
        realtime,
    }))
}

struct PtyGuard {
    master_fd: RawFd,
    symlink_path: PathBuf,
}

impl Drop for PtyGuard {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.symlink_path);
        // SAFETY: Closes owned PTY master descriptor on shutdown.
        unsafe {
            libc::close(self.master_fd);
        }
    }
}

fn setup_input_pty(
    symlink_path: &Path,
    host: &Arc<Mutex<GCodeHost>>,
    reactor: &mut Reactor,
) -> Option<PtyGuard> {
    // SAFETY: Standard POSIX pseudo-terminal allocation (`O_RDWR | O_NOCTTY`).
    let master_fd = unsafe { libc::posix_openpt(libc::O_RDWR | libc::O_NOCTTY) };
    if master_fd < 0 {
        return None;
    }
    unsafe {
        let fd_flags = libc::fcntl(master_fd, libc::F_GETFD);
        if fd_flags >= 0 {
            let _ = libc::fcntl(master_fd, libc::F_SETFD, fd_flags | libc::FD_CLOEXEC);
        }
        let fl_flags = libc::fcntl(master_fd, libc::F_GETFL);
        if fl_flags >= 0 {
            let _ = libc::fcntl(master_fd, libc::F_SETFL, fl_flags | libc::O_NONBLOCK);
        }
        if libc::grantpt(master_fd) != 0 || libc::unlockpt(master_fd) != 0 {
            libc::close(master_fd);
            return None;
        }
    }

    // SAFETY: `ptsname` on unlocked PTY master FD returns static NUL-terminated slave path.
    let slave_path = unsafe {
        let ptr = libc::ptsname(master_fd);
        if ptr.is_null() {
            libc::close(master_fd);
            return None;
        }
        CStr::from_ptr(ptr).to_string_lossy().into_owned()
    };

    if let Some(parent) = symlink_path.parent() {
        if !parent.as_os_str().is_empty() {
            let _ = fs::create_dir_all(parent);
        }
    }
    let _ = fs::remove_file(symlink_path);
    if symlink(&slave_path, symlink_path).is_err() {
        unsafe {
            libc::close(master_fd);
        }
        return None;
    }

    let host_cb = Arc::clone(host);
    let mut line_buf = Vec::<u8>::new();
    let _ = reactor.register_fd(master_fd, EVENT_READ, move |_, _, _| {
        let mut tmp = [0u8; 1024];
        loop {
            // SAFETY: Non-blocking read from PTY master FD.
            let n = unsafe { libc::read(master_fd, tmp.as_mut_ptr().cast(), tmp.len()) };
            if n <= 0 {
                break;
            }
            line_buf.extend_from_slice(&tmp[..(n as usize)]);
        }
        while let Some(nl) = line_buf.iter().position(|&b| b == b'\n') {
            let raw: Vec<u8> = line_buf.drain(..=nl).collect();
            if let Ok(text) = std::str::from_utf8(&raw) {
                if let Ok(Some(_)) = parse_gcode_line(text) {
                    let mut h = host_cb.lock().unwrap();
                    let ok = h.run_script(text).is_ok();
                    let reply: &[u8] = if ok { b"ok\n" } else { b"!!\n" };
                    unsafe {
                        let _ = libc::write(master_fd, reply.as_ptr().cast(), reply.len());
                    }
                }
            }
        }
    });

    Some(PtyGuard {
        master_fd,
        symlink_path: symlink_path.to_path_buf(),
    })
}

fn open_append_log(path: &Path) -> Result<Arc<Mutex<fs::File>>, String> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("Unable to create log directory '{}': {}", parent.display(), e))?;
        }
    }
    let f = OpenOptions::new()
        .create(true)
        .append(true)
        .open(path)
        .map_err(|e| format!("Unable to open logfile '{}': {}", path.display(), e))?;
    // SAFETY: Mark logfile `FD_CLOEXEC`.
    unsafe {
        let flags = libc::fcntl(f.as_raw_fd(), libc::F_GETFD);
        if flags >= 0 {
            let _ = libc::fcntl(f.as_raw_fd(), libc::F_SETFD, flags | libc::FD_CLOEXEC);
        }
    }
    Ok(Arc::new(Mutex::new(f)))
}

fn write_log_line(log: &Option<Arc<Mutex<fs::File>>>, verbose: bool, msg: &str) {
    if let Some(ref f) = log {
        if let Ok(mut guard) = f.lock() {
            let _ = writeln!(guard, "{}", msg);
        }
    }
    if verbose {
        eprintln!("[k2klippy] {}", msg);
    }
}

/// Handle to a running background `k2klippy` instance (used for clean lifecycle control & E2E tests).
pub struct KlippyRuntimeHandle {
    waker: ReactorWaker,
    host: Arc<Mutex<GCodeHost>>,
    join: Option<JoinHandle<Result<(), String>>>,
}

impl KlippyRuntimeHandle {
    pub fn host(&self) -> &Arc<Mutex<GCodeHost>> {
        &self.host
    }

    pub fn waker(&self) -> &ReactorWaker {
        &self.waker
    }

    /// Signal the `k2klippy` reactor to exit cleanly and join its thread.
    pub fn shutdown(mut self) -> Result<(), String> {
        self.waker.request_stop();
        if let Some(jh) = self.join.take() {
            jh.join()
                .map_err(|_| "k2klippy runtime thread panicked".to_string())??;
        }
        Ok(())
    }
}

impl Drop for KlippyRuntimeHandle {
    fn drop(&mut self) {
        self.waker.request_stop();
        if let Some(jh) = self.join.take() {
            let _ = jh.join();
        }
    }
}

/// Spawn `k2klippy` on a dedicated thread and return once its UDS server and host are `"ready"`.
pub fn spawn_klippy_runtime(opts: CliOptions) -> Result<KlippyRuntimeHandle, String> {
    let (ready_tx, ready_rx) =
        mpsc::sync_channel::<Result<(ReactorWaker, Arc<Mutex<GCodeHost>>), String>>(1);

    let join = thread::Builder::new()
        .name("k2klippy-main".to_string())
        .spawn(move || run_klippy_internal(opts, false, Some(ready_tx)))
        .map_err(|e| format!("Failed to spawn k2klippy thread: {}", e))?;

    match ready_rx.recv() {
        Ok(Ok((waker, host))) => Ok(KlippyRuntimeHandle {
            waker,
            host,
            join: Some(join),
        }),
        Ok(Err(err)) => {
            let _ = join.join();
            Err(err)
        }
        Err(_) => {
            let _ = join.join();
            Err("k2klippy thread exited before signaling startup status".to_string())
        }
    }
}

/// Run `k2klippy` synchronously on the current thread until stopped or signalled.
pub fn run_klippy(opts: CliOptions) -> Result<(), String> {
    run_klippy_internal(opts, true, None)
}

fn is_config_crc_mismatch_error(err: &str) -> bool {
    err.to_ascii_lowercase().contains("config crc mismatch")
}

struct UdsThreadGuard {
    waker: ReactorWaker,
    join: Option<JoinHandle<()>>,
}

impl Drop for UdsThreadGuard {
    fn drop(&mut self) {
        self.waker.request_stop();
        if let Some(jh) = self.join.take() {
            let _ = jh.join();
        }
    }
}

enum InitOutcome {
    Running(
        (
            Option<Arc<Mutex<fs::File>>>,
            Reactor,
            Arc<Mutex<GCodeHost>>,
            Option<UdsThreadGuard>,
            Option<PtyGuard>,
        ),
    ),
    ExitForFirmwareRestart(Option<Arc<Mutex<fs::File>>>),
}

fn run_klippy_internal(
    opts: CliOptions,
    hook_signals: bool,
    ready_tx: Option<mpsc::SyncSender<Result<(ReactorWaker, Arc<Mutex<GCodeHost>>), String>>>,
) -> Result<(), String> {
    let is_supervisor_daemon = ready_tx.is_none();
    let init_res = (|| -> Result<InitOutcome, String> {
        let log_file = match opts.logfile {
            Some(ref p) => Some(open_append_log(p)?),
            None => None,
        };
        write_log_line(
            &log_file,
            opts.verbose,
            &format!(
                "Starting k2klippy {} with config '{}'",
                K2KLIPPY_VERSION,
                opts.config_path.display()
            ),
        );

        if opts.realtime {
            if let Err(rt_err) = enable_realtime(Some(10), true) {
                write_log_line(
                    &log_file,
                    opts.verbose,
                    &format!("Real-time scheduling warning (continuing): {}", rt_err),
                );
            }
        }

        let cfg = KlipperConfig::load(&opts.config_path).map_err(|e| e.to_string())?;
        let mut host = GCodeHost::new(cfg).map_err(|e| e.to_string())?;
        if let Some(ref lf) = log_file {
            let lf_cb = Arc::clone(lf);
            host.add_output_listener(Arc::new(move |line| {
                if let Ok(mut g) = lf_cb.lock() {
                    let _ = writeln!(g, "gcode: {}", line);
                }
            }));
        }

        // Assemble full hardware, motion engine, K2Drivers & K2CfsHarkSuite when `[mcu]` is present!
        // On warm-reboot `ConfigCrcMismatch` (`check_restart_on_crc_mismatch`), reset ALL connected
        // MCUs via `shutdown_hardware(true)` (`force_reset_all()`) and either exit `0` for `k2init`
        // supervisor respawn (`is_supervisor_daemon`) or retry once in-process (`spawn_klippy_runtime`).
        let mut hw_result = host.assemble_hardware();
        if let Err(ref hw_err) = hw_result {
            if is_config_crc_mismatch_error(hw_err) {
                write_log_line(
                    &log_file,
                    opts.verbose,
                    &format!(
                        "Config CRC mismatch on warm boot ({}); resetting all MCUs for FIRMWARE_RESTART",
                        hw_err
                    ),
                );
                host.shutdown_hardware(true);
                if is_supervisor_daemon {
                    return Ok(InitOutcome::ExitForFirmwareRestart(log_file));
                }
                thread::sleep(std::time::Duration::from_millis(30));
                hw_result = host.assemble_hardware();
            }
        }

        match hw_result {
            Ok(()) => {
                host.set_ready();
                if !opts.realtime && !host.is_all_mcus_simulated() {
                    if let Err(rt_err) = enable_realtime(Some(50), true) {
                        write_log_line(
                            &log_file,
                            opts.verbose,
                            &format!("Best-effort SCHED_FIFO/mlockall skipped: {}", rt_err),
                        );
                    }
                }
                host.on_ready_suite();
            }
            Err(hw_err) => {
                write_log_line(
                    &log_file,
                    opts.verbose,
                    &format!("Hardware initialization error: {}", hw_err),
                );
                // Keep webhooks server alive in `"error"` state so Moonraker can inspect `state_message`
                // and issue `FIRMWARE_RESTART` / `RESTART`.
                host.set_error(hw_err);
            }
        }

        let homing_abort = host.homing_abort_controller();
        let z_align_abort = host.z_align_abort_handler();
        let host_arc = Arc::new(Mutex::new(host));
        let mut reactor = Reactor::new().map_err(|e| format!("Reactor init failed: {}", e))?;
        GCodeHost::attach_reactor(&host_arc, &mut reactor);

        // 100 ms hardware supervisor & fast `<50 ms` `RESTART` / `FIRMWARE_RESTART` exit timer
        let now_boot = reactor.monotonic();
        let hw_tick_host = Arc::clone(&host_arc);
        reactor.register_timer(now_boot + 0.100, move |r, eventtime| {
            let mut h = hw_tick_host.lock().unwrap();
            if let Some(kind) = h.restart_requested() {
                h.shutdown_hardware(kind == "firmware_restart");
                r.request_stop();
                return crate::reactor::NEVER;
            }
            h.periodic_hardware_tick(eventtime);
            eventtime + 0.100
        });

        // Dynamic `0.5s`–`1.0s` `K2CfsHarkSuite` supervisor timer
        let suite_tick_host = Arc::clone(&host_arc);
        reactor.register_timer(now_boot + 1.0, move |_, eventtime| {
            let mut h = suite_tick_host.lock().unwrap();
            let delay = h.periodic_suite_tick(eventtime);
            eventtime + delay
        });

        if hook_signals {
            install_signal_handlers(reactor.waker());
        }

        let start_info = HostStartInfo {
            config_file: opts.config_path.display().to_string(),
            log_file: opts
                .logfile
                .as_ref()
                .map(|p| p.display().to_string())
                .unwrap_or_default(),
            software_version: K2KLIPPY_VERSION.to_string(),
            ..HostStartInfo::default()
        };

        let webhooks = match opts.api_server_uds {
            Some(ref uds) => {
                let uds_path = uds.clone();
                let uds_host = Arc::clone(&host_arc);
                let (uds_tx, uds_rx) = mpsc::sync_channel::<Result<ReactorWaker, String>>(1);
                let uds_join = thread::Builder::new()
                    .name("k2klippy-uds".to_string())
                    .spawn(move || {
                        // Run `/tmp/klippy_uds` on `CPU0` under `SCHED_OTHER` so Mainsail,
                        // HelixScreen, and `k2raker` stay 100% reachable even under maximum
                        // real-time `CPU1` `SCHED_FIFO` load!
                        pin_thread_sched_other_on_cpu(0);
                        let mut uds_reactor = match Reactor::new() {
                            Ok(r) => r,
                            Err(e) => {
                                let _ = uds_tx.send(Err(format!(
                                    "Failed to create webhooks UDS reactor: {e}"
                                )));
                                return;
                            }
                        };
                        let wh = match WebhooksServer::bind_and_attach(
                            &uds_path,
                            uds_host,
                            start_info,
                            &mut uds_reactor,
                        ) {
                            Ok(s) => s,
                            Err(e) => {
                                let _ = uds_tx.send(Err(format!(
                                    "Failed to bind webhooks UDS '{}': {}",
                                    uds_path.display(),
                                    e
                                )));
                                return;
                            }
                        };
                        if let Some(abort_ctrl) = homing_abort {
                            wh.set_force_stop_handler(move || abort_ctrl.force_stop_homing());
                        }
                        if let Some(za_ctrl) = z_align_abort {
                            wh.set_zdown_force_stop_handler(move || za_ctrl());
                        }
                        let _ = uds_tx.send(Ok(uds_reactor.waker()));
                        let _ = uds_reactor.run();
                        drop(wh);
                    })
                    .map_err(|e| format!("Failed to spawn k2klippy-uds thread: {e}"))?;
                let uds_waker = uds_rx
                    .recv()
                    .map_err(|_| "k2klippy-uds thread exited during startup".to_string())??;
                Some(UdsThreadGuard {
                    waker: uds_waker,
                    join: Some(uds_join),
                })
            }
            None => None,
        };

        let pty_guard = match opts.input_tty {
            Some(ref tty_path) => setup_input_pty(tty_path, &host_arc, &mut reactor),
            None => None,
        };

        write_log_line(
            &log_file,
            opts.verbose,
            &format!(
                "k2klippy startup complete: state={}",
                host_arc.lock().unwrap().state().as_str()
            ),
        );

        Ok(InitOutcome::Running((
            log_file,
            reactor,
            host_arc,
            webhooks,
            pty_guard,
        )))
    })();

    let (log_file, mut reactor, host_arc, _webhooks, _pty_guard) = match init_res {
        Ok(InitOutcome::Running(bundle)) => {
            if let Some(ref tx) = ready_tx {
                let _ = tx.send(Ok((bundle.1.waker(), Arc::clone(&bundle.2))));
            }
            bundle
        }
        Ok(InitOutcome::ExitForFirmwareRestart(lf)) => {
            write_log_line(
                &lf,
                opts.verbose,
                "k2klippy exiting cleanly (status 0) after ConfigCrcMismatch FIRMWARE_RESTART",
            );
            return Ok(());
        }
        Err(err) => {
            if let Some(ref tx) = ready_tx {
                let _ = tx.send(Err(err.clone()));
            }
            return Err(err);
        }
    };

    reactor
        .run()
        .map_err(|e| format!("k2klippy reactor error: {}", e))?;

    {
        let mut h = host_arc.lock().unwrap();
        if h.restart_requested().is_none() {
            h.shutdown_hardware(false);
        }
    }

    write_log_line(&log_file, opts.verbose, "k2klippy shutting down cleanly");
    Ok(())
}

/// Entrypoint invoked by `k2klippy::cli_main()` and unified `k2bin` multi-call dispatch.
pub fn cli_main_args(args: Vec<String>) -> i32 {
    match parse_cli_args(&args) {
        Ok(CliParseOutcome::Help(text)) => {
            print!("{}", text);
            0
        }
        Ok(CliParseOutcome::Version(ver)) => {
            println!("{}", ver);
            0
        }
        Ok(CliParseOutcome::Run(opts)) => match run_klippy(opts) {
            Ok(()) => 0,
            Err(err) => {
                eprintln!("k2klippy error: {}", err);
                1
            }
        },
        Err(err) => {
            eprintln!("k2klippy CLI error: {}", err);
            2
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_klipper_compatible_cli_flags() {
        let args = vec![
            "k2klippy".to_string(),
            "-a".to_string(),
            "/tmp/klippy_uds".to_string(),
            "-l".to_string(),
            "/tmp/klippy.log".to_string(),
            "-I".to_string(),
            "/tmp/printer".to_string(),
            "-v".to_string(),
            "/etc/klipper/printer.cfg".to_string(),
        ];

        let parsed = parse_cli_args(&args).expect("parse cli args");
        assert_eq!(
            parsed,
            CliParseOutcome::Run(CliOptions {
                config_path: PathBuf::from("/etc/klipper/printer.cfg"),
                api_server_uds: Some(PathBuf::from("/tmp/klippy_uds")),
                logfile: Some(PathBuf::from("/tmp/klippy.log")),
                input_tty: Some(PathBuf::from("/tmp/printer")),
                verbose: true,
                realtime: false,
            })
        );

        assert!(matches!(
            parse_cli_args(&["k2klippy".to_string(), "--help".to_string()]),
            Ok(CliParseOutcome::Help(_))
        ));
        assert!(matches!(
            parse_cli_args(&["k2klippy".to_string(), "--version".to_string()]),
            Ok(CliParseOutcome::Version(_))
        ));
        assert!(parse_cli_args(&["k2klippy".to_string()]).is_err());
    }
}
