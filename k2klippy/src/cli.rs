#![deny(warnings)]
//! Klipper-compatible CLI entrypoint and runtime supervisor for `k2klippy`.
//!
//! Supports standard Klipper flags:
//! - `-a <uds_path>` / `--api-server <uds_path>` (`/tmp/klippy_uds` Unix domain socket)
//! - `-l <logfile>` / `--logfile <logfile>` (append-mode host log file)
//! - `-I <input_tty>` / `--input-tty <input_tty>` (optional pseudo-TTY symlink for legacy serial G-code)
//! - `-v` / `--verbose`, `-V` / `--version`, `-h` / `--help`
//! - `<printer.cfg>` positional configuration file path.

use std::collections::VecDeque;
use std::ffi::CStr;
use std::fs::{self, OpenOptions};
use std::io::Write;
use std::os::unix::fs::symlink;
use std::os::unix::io::{AsRawFd, RawFd};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use k2busd::arc_swap::ArcSwap;
use k2busd::bus::BusController;
use k2busd::serial::LazySerial;
use rustc_hash::FxHashMap;
use serde_json::{json, Map as JsonMap, Value as JsonValue};

use crate::config::KlipperConfig;
use crate::gcode::{parse_gcode_line, GCodeHost};
use crate::reactor::{
    enable_realtime, monotonic_sec, pin_current_thread_to_cpu, pin_thread_sched_other_on_cpu,
    set_current_thread_comm, Reactor, ReactorWaker, EVENT_READ,
};
use crate::webhooks::{DispatcherOp, HostStartInfo, KlippyRpcDispatcher, WebhooksServer};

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

/// True when an MCU remained powered across a warm Linux OS reboot and its host-heartbeat
/// digital-out / timer scheduling watchdog expired while U-Boot and the kernel were booting
/// (excluding physical safety faults such as `ADC out of range`).
fn is_warm_boot_watchdog_shutdown_error(err: &str) -> bool {
    let lower = err.to_ascii_lowercase();
    lower.contains("is shutdown:")
        && (lower.contains("missed scheduling of next ")
            || lower.contains("rescheduled timer in the past")
            || lower.contains("stepper too far in past"))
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
        static COLD_WATCHDOG_CLEARED: AtomicBool = AtomicBool::new(false);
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
                thread::sleep(std::time::Duration::from_millis(120));
                hw_result = host.assemble_hardware();
            } else if host.failed_registry_has_real_uart()
                && is_warm_boot_watchdog_shutdown_error(hw_err)
                && !COLD_WATCHDOG_CLEARED.swap(true, Ordering::AcqRel)
            {
                write_log_line(
                    &log_file,
                    opts.verbose,
                    &format!(
                        "Warm-boot MCU watchdog shutdown on cold start ({}); resetting all MCUs in-process",
                        hw_err
                    ),
                );
                host.shutdown_hardware(true);
                thread::sleep(std::time::Duration::from_millis(150));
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
            eventtime + if h.is_deep_idle_standby() { 0.500 } else { 0.100 }
        });

        // Dynamic `0.5s`–`1.0s` `K2CfsHarkSuite` supervisor timer
        let suite_tick_host = Arc::clone(&host_arc);
        reactor.register_timer(now_boot + 1.0, move |_, eventtime| {
            let mut h = suite_tick_host.lock().unwrap();
            let delay = h.periodic_suite_tick(eventtime);
            let delay = if h.is_deep_idle_standby() {
                delay.max(5.0)
            } else {
                delay
            };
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
    if args.get(1).map(String::as_str) == Some("enter-022-boot") {
        return run_enter_022_boot_cli(&args[2..]);
    }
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

/// Pre-boot hook invoked before each `k2klippy` generation loads `printer.cfg`
/// (e.g. syncing managed config headers while preserving `SAVE_CONFIG`).
pub type PreStartHookFn = Arc<dyn Fn() -> Result<(), String> + Send + Sync>;

/// Options for spawning `k2klippy` inside the unified single-process `k2host` daemon.
#[derive(Clone)]
pub struct UnifiedKlippyOptions {
    pub cli: CliOptions,
    /// Pin `k2klippy` reactor and all spawned `serialqueue` real-time threads to `CPU1`.
    pub pin_cpu1: bool,
    /// Shared in-process `k2busd` controller (eliminates `/var/run/k2busd.sock` IPC).
    pub inprocess_bus: Option<Arc<BusController<LazySerial>>>,
    /// Optional hook run before each initial boot and in-process `RESTART` / `FIRMWARE_RESTART`.
    pub pre_start_hook: Option<PreStartHookFn>,
}

/// Asynchronous lifecycle and console events emitted by [`DirectKlippyHandle`] to in-process `k2raker`.
#[derive(Debug, Clone)]
pub enum DirectKlippyEvent {
    GcodeOutput(String),
    LifecycleChanged { epoch: u64, connected: bool },
}

struct ActiveKlippyGen {
    epoch: u64,
    waker: ReactorWaker,
    dispatcher: Arc<KlippyRpcDispatcher>,
}

struct SupervisorControl {
    desired_running: bool,
    shutdown: bool,
    force_restart_ticket: u64,
}

struct DirectSharedState {
    active: ArcSwap<Option<Arc<ActiveKlippyGen>>>,
    events_queue: Mutex<VecDeque<DirectKlippyEvent>>,
    wake_senders: Mutex<Vec<mpsc::SyncSender<()>>>,
    ctl: (Mutex<SupervisorControl>, Condvar),
}

impl DirectSharedState {
    fn notify_wakers(&self) {
        if let Ok(mut guard) = self.wake_senders.try_lock() {
            guard.retain(|tx| match tx.try_send(()) {
                Ok(()) | Err(mpsc::TrySendError::Full(())) => true,
                Err(mpsc::TrySendError::Disconnected(())) => false,
            });
        }
    }

    fn push_event(&self, ev: DirectKlippyEvent) {
        {
            let mut q = self.events_queue.lock().unwrap();
            if q.len() >= 8192 {
                q.pop_front();
            }
            q.push_back(ev);
        }
        self.notify_wakers();
    }
}

/// Zero-IPC in-process handle to `k2klippy` (`CPU1`), providing wait-free `ArcSwap` telemetry
/// reads, direct typed command channels, and in-process `RESTART` / `FIRMWARE_RESTART` / service
/// `start`/`stop`/`restart` lifecycle control without dropping `k2raker` or `k2busd`.
pub struct DirectKlippyHandle {
    shared: Arc<DirectSharedState>,
    join: Mutex<Option<JoinHandle<()>>>,
}

impl DirectKlippyHandle {
    pub fn is_connected(&self) -> bool {
        self.shared.active.load().is_some()
    }

    pub fn current_epoch(&self) -> Option<u64> {
        let active_arc = self.shared.active.load();
        (*active_arc).as_ref().map(|g| g.epoch)
    }

    /// Wait-free `(generation_epoch, fast_seq, eventtime)` probe (`O(1)`, zero heap allocation).
    pub fn telemetry_seq(&self) -> Option<(u64, u64, f64)> {
        let active_arc = self.shared.active.load();
        let gen = (*active_arc).as_ref()?;
        let fast = gen.dispatcher.telemetry_bridge().load_fast_snapshot();
        Some((gen.epoch, fast.seq, fast.eventtime))
    }

    /// Diagnostic counter: number of `SlowTelemetrySnapshot` JSON rebuilds performed on `CPU1`.
    pub fn cpu1_json_rebuild_count(&self) -> Option<u64> {
        let active_arc = self.shared.active.load();
        let gen = (*active_arc).as_ref()?;
        Some(gen.dispatcher.telemetry_bridge().cpu1_json_rebuild_count())
    }

    /// Register a coalesced `SyncSender<()>` wakeup receiver notified on telemetry `ArcSwap` stores,
    /// G-code console output lines, and generation lifecycle transitions.
    pub fn register_wakeup(&self) -> mpsc::Receiver<()> {
        let (tx, rx) = mpsc::sync_channel(1);
        self.shared.wake_senders.lock().unwrap().push(tx.clone());
        if let Some(ref gen) = *self.shared.active.load() {
            gen.dispatcher
                .telemetry_bridge()
                .register_telemetry_waker(tx);
        }
        rx
    }

    /// Drain pending console output lines and lifecycle transitions in `O(1)`.
    pub fn drain_events(&self) -> Vec<DirectKlippyEvent> {
        let mut q = self.shared.events_queue.lock().unwrap();
        q.drain(..).collect()
    }

    fn require_gen(&self) -> Result<Arc<ActiveKlippyGen>, String> {
        let active_arc = self.shared.active.load();
        (*active_arc)
            .as_ref()
            .cloned()
            .ok_or_else(|| "Klippy Host not connected".to_string())
    }

    pub fn host_info(&self) -> Result<JsonValue, String> {
        Ok(self.require_gen()?.dispatcher.host_info_json())
    }

    pub fn list_objects(&self) -> Result<Vec<String>, String> {
        Ok(self
            .require_gen()?
            .dispatcher
            .telemetry_bridge()
            .list_objects_cached())
    }

    pub fn gcode_help(&self) -> Result<JsonValue, String> {
        Ok(self
            .require_gen()?
            .dispatcher
            .telemetry_bridge()
            .help_map_cached())
    }

    pub fn list_endpoints(&self) -> Result<Vec<String>, String> {
        Ok(self.require_gen()?.dispatcher.list_endpoints())
    }

    /// Materialize requested status objects strictly on `CPU0` from the wait-free
    /// `ArcSwap<FastTelemetrySnapshot>` + atomic `LiveTelemetryHandles` (`0` `CPU1` locks).
    pub fn query_objects(
        &self,
        requested: &FxHashMap<String, Option<Vec<String>>>,
    ) -> Result<(f64, JsonMap<String, JsonValue>), String> {
        let gen = self.require_gen()?;
        let bridge = gen.dispatcher.telemetry_bridge();
        let fast = bridge.load_fast_snapshot();
        let now = monotonic_sec().max(fast.eventtime);
        let status = bridge.query_objects_filtered_from_snapshot(&fast, requested, now);
        Ok((now, status))
    }

    pub fn emergency_stop(&self) -> Result<JsonValue, String> {
        let gen = self.require_gen()?;
        let reason = "Shutdown due to webhooks request";
        let handled_inline = gen.dispatcher.trigger_instant_estop(reason);
        if !handled_inline {
            self.shared
                .push_event(DirectKlippyEvent::GcodeOutput(format!("!! {reason}")));
        }
        Ok(json!({}))
    }

    pub fn restart(&self) -> Result<JsonValue, String> {
        let gen = self.require_gen()?;
        gen.dispatcher.request_instant_restart("restart");
        Ok(json!({}))
    }

    pub fn firmware_restart(&self) -> Result<JsonValue, String> {
        let gen = self.require_gen()?;
        gen.dispatcher.request_instant_restart("firmware_restart");
        Ok(json!({}))
    }

    pub fn gcode_script(&self, script: &str) -> Result<JsonValue, String> {
        let gen = self.require_gen()?;
        gen.dispatcher
            .call_blocking(DispatcherOp::Script(script.to_string()))
    }

    pub fn pause(&self) -> Result<JsonValue, String> {
        let gen = self.require_gen()?;
        gen.dispatcher.call_blocking(DispatcherOp::Pause)
    }

    pub fn resume(&self) -> Result<JsonValue, String> {
        let gen = self.require_gen()?;
        gen.dispatcher.call_blocking(DispatcherOp::Resume)
    }

    pub fn cancel(&self) -> Result<JsonValue, String> {
        let gen = self.require_gen()?;
        gen.dispatcher.call_blocking(DispatcherOp::Cancel)
    }

    pub fn call_endpoint(&self, method: &str, params: JsonValue) -> Result<JsonValue, String> {
        let gen = self.require_gen()?;
        match method {
            "list_endpoints" => Ok(json!({ "endpoints": gen.dispatcher.list_endpoints() })),
            "info" => Ok(gen.dispatcher.host_info_json()),
            "shakehands" => Ok(gen.dispatcher.shakehands_json()),
            "emergency_stop" => self.emergency_stop(),
            "force_stop_homing" => {
                let (stopped, resp) = gen.dispatcher.force_stop_homing();
                if stopped {
                    self.shared.push_event(DirectKlippyEvent::GcodeOutput(
                        "!! Force stop homing triggered - move stopped".to_string(),
                    ));
                }
                Ok(resp)
            }
            "zdown_force_stop" => Ok(gen.dispatcher.zdown_force_stop().1),
            "objects/list" => Ok(json!({ "objects": self.list_objects()? })),
            "gcode/help" => self.gcode_help(),
            "gcode/restart" => self.restart(),
            "gcode/firmware_restart" => self.firmware_restart(),
            "gcode/script" => {
                let Some(s) = params.get("script").and_then(JsonValue::as_str) else {
                    return Err("Missing 'script' string parameter".to_string());
                };
                self.gcode_script(s)
            }
            "pause_resume/pause" => self.pause(),
            "pause_resume/resume" => self.resume(),
            "pause_resume/cancel" => self.cancel(),
            "query_endstops/status" => gen.dispatcher.call_blocking(DispatcherOp::QueryEndstops),
            other => {
                let Some(handler) = gen.dispatcher.lookup_endpoint(other) else {
                    return Err(format!(
                        "webhooks: No registered callback for path '{}'",
                        other
                    ));
                };
                let obj = match params {
                    JsonValue::Null => JsonMap::new(),
                    JsonValue::Object(m) => m,
                    _ => return Err("'params' must be a JSON object".to_string()),
                };
                gen.dispatcher
                    .call_blocking(DispatcherOp::Custom { handler, params: obj })
            }
        }
    }

    pub fn is_service_running(&self) -> bool {
        let (lock, _) = &self.shared.ctl;
        let ctl = lock.lock().unwrap();
        ctl.desired_running && !ctl.shutdown
    }

    pub fn service_stop(&self) {
        let (lock, cv) = &self.shared.ctl;
        {
            let mut ctl = lock.lock().unwrap();
            ctl.desired_running = false;
            cv.notify_all();
        }
        if let Some(ref gen) = *self.shared.active.load() {
            gen.dispatcher.preempt_active_waits_and_homing();
            gen.waker.request_stop();
        }
        let deadline = Instant::now() + Duration::from_secs(5);
        while self.shared.active.load().is_some() && Instant::now() < deadline {
            thread::sleep(Duration::from_millis(10));
        }
    }

    pub fn service_start(&self) {
        let (lock, cv) = &self.shared.ctl;
        let already_active = self.shared.active.load().is_some();
        {
            let mut ctl = lock.lock().unwrap();
            ctl.desired_running = true;
            cv.notify_all();
        }
        if !already_active {
            let deadline = Instant::now() + Duration::from_secs(5);
            while self.shared.active.load().is_none() && Instant::now() < deadline {
                thread::sleep(Duration::from_millis(10));
            }
        }
    }

    pub fn service_restart(&self) {
        let prev_epoch = self.current_epoch().unwrap_or(0);
        let (lock, cv) = &self.shared.ctl;
        {
            let mut ctl = lock.lock().unwrap();
            ctl.desired_running = true;
            ctl.force_restart_ticket = ctl.force_restart_ticket.wrapping_add(1);
            cv.notify_all();
        }
        if let Some(ref gen) = *self.shared.active.load() {
            gen.dispatcher.preempt_active_waits_and_homing();
            gen.waker.request_stop();
        }
        let deadline = Instant::now() + Duration::from_secs(8);
        while Instant::now() < deadline {
            if let Some(cur_epoch) = self.current_epoch() {
                if cur_epoch > prev_epoch {
                    break;
                }
            }
            thread::sleep(Duration::from_millis(10));
        }
    }

    pub fn shutdown(&self) {
        let (lock, cv) = &self.shared.ctl;
        {
            let mut ctl = lock.lock().unwrap();
            ctl.shutdown = true;
            ctl.desired_running = false;
            cv.notify_all();
        }
        if let Some(ref gen) = *self.shared.active.load() {
            gen.dispatcher.preempt_active_waits_and_homing();
            gen.waker.request_stop();
        }
        if let Some(jh) = self.join.lock().unwrap().take() {
            if jh.thread().id() != thread::current().id() {
                let _ = jh.join();
            }
        }
    }
}

impl Drop for DirectKlippyHandle {
    fn drop(&mut self) {
        self.shutdown();
    }
}

/// Spawn `k2klippy` inside the unified `k2host` process (`CPU1`, `SCHED_FIFO 50/80`) with
/// in-process `RESTART` / `FIRMWARE_RESTART` / `SAVE_CONFIG` lifecycle supervision and
/// optional `/tmp/klippy_uds` listener (`CPU0`, `SCHED_OTHER`) for HelixScreen and CLI tools.
pub fn spawn_klippy_unified(opts: UnifiedKlippyOptions) -> Result<Arc<DirectKlippyHandle>, String> {
    let shared = Arc::new(DirectSharedState {
        active: ArcSwap::from_pointee(None),
        events_queue: Mutex::new(VecDeque::with_capacity(256)),
        wake_senders: Mutex::new(Vec::new()),
        ctl: (
            Mutex::new(SupervisorControl {
                desired_running: true,
                shutdown: false,
                force_restart_ticket: 0,
            }),
            Condvar::new(),
        ),
    });

    let (boot_tx, boot_rx) = mpsc::sync_channel::<Result<(), String>>(1);
    let sup_shared = Arc::clone(&shared);
    let join = thread::Builder::new()
        .name("k2klippy".to_string())
        .spawn(move || run_unified_supervisor(opts, sup_shared, boot_tx))
        .map_err(|e| format!("Failed to spawn unified k2klippy thread: {e}"))?;

    match boot_rx.recv() {
        Ok(Ok(())) => Ok(Arc::new(DirectKlippyHandle {
            shared,
            join: Mutex::new(Some(join)),
        })),
        Ok(Err(err)) => {
            let _ = join.join();
            Err(err)
        }
        Err(_) => {
            let _ = join.join();
            Err("Unified k2klippy thread exited before signaling initial boot".to_string())
        }
    }
}

fn run_unified_supervisor(
    opts: UnifiedKlippyOptions,
    shared: Arc<DirectSharedState>,
    boot_tx: mpsc::SyncSender<Result<(), String>>,
) {
    // Pin `k2klippy` to `CPU1` BEFORE `assemble_hardware()` spawns `serialqueue` `SCHED_FIFO 80`
    // threads so every real-time motion/MCU thread inherits `CPU1` affinity!
    set_current_thread_comm("k2klippy");
    if opts.pin_cpu1 {
        let _ = pin_current_thread_to_cpu(1);
    }

    let log_file = match opts.cli.logfile {
        Some(ref p) => match open_append_log(p) {
            Ok(lf) => Some(lf),
            Err(e) => {
                let _ = boot_tx.send(Err(e));
                return;
            }
        },
        None => None,
    };

    let mut boot_signaled = false;
    let mut next_epoch: u64 = 1;

    loop {
        let seen_restart_ticket = {
            let (lock, cv) = &shared.ctl;
            let mut ctl = lock.lock().unwrap();
            while !ctl.desired_running && !ctl.shutdown {
                ctl = cv.wait(ctl).unwrap();
            }
            if ctl.shutdown {
                if !boot_signaled {
                    let _ = boot_tx.send(Err("k2klippy shut down during boot".to_string()));
                }
                return;
            }
            ctl.force_restart_ticket
        };

        if let Some(ref hook) = opts.pre_start_hook {
            if let Err(hook_err) = hook() {
                write_log_line(
                    &log_file,
                    opts.cli.verbose,
                    &format!("pre_start_hook warning: {hook_err}"),
                );
            }
        }

        write_log_line(
            &log_file,
            opts.cli.verbose,
            &format!(
                "Starting unified k2klippy {} (epoch {}) with config '{}'",
                K2KLIPPY_VERSION,
                next_epoch,
                opts.cli.config_path.display()
            ),
        );

        if opts.cli.realtime {
            if let Err(rt_err) = enable_realtime(Some(50), true) {
                write_log_line(
                    &log_file,
                    opts.cli.verbose,
                    &format!("Real-time scheduling warning (continuing): {rt_err}"),
                );
            }
        }

        let (mut host, cfg_ok) = match KlipperConfig::load(&opts.cli.config_path)
            .map_err(|e| e.to_string())
            .and_then(|cfg| GCodeHost::new(cfg).map_err(|e| e.to_string()))
        {
            Ok(h) => (h, true),
            Err(cfg_err) => {
                write_log_line(
                    &log_file,
                    opts.cli.verbose,
                    &format!("Config initialization error: {cfg_err}"),
                );
                let fallback_cfg =
                    KlipperConfig::parse_str("", None).expect("empty KlipperConfig is valid");
                let mut h = GCodeHost::new(fallback_cfg).expect("empty GCodeHost is valid");
                h.set_error(cfg_err);
                (h, false)
            }
        };

        host.set_inprocess_bus(opts.inprocess_bus.clone());

        if let Some(ref lf) = log_file {
            let lf_cb = Arc::clone(lf);
            host.add_output_listener(Arc::new(move |line| {
                if let Ok(mut g) = lf_cb.lock() {
                    let _ = writeln!(g, "gcode: {}", line);
                }
            }));
        }
        {
            let shared_out = Arc::clone(&shared);
            host.add_output_listener(Arc::new(move |line| {
                shared_out.push_event(DirectKlippyEvent::GcodeOutput(line.to_string()));
            }));
        }

        if cfg_ok {
            let mut hw_result = host.assemble_hardware();
            for _ in 0..2 {
                let retry_reason = match hw_result {
                    Err(ref hw_err) if is_config_crc_mismatch_error(hw_err) => Some(format!(
                        "Config CRC mismatch on warm boot ({hw_err}); resetting MCUs in-process"
                    )),
                    Err(ref hw_err)
                        if next_epoch == 1
                            && host.failed_registry_has_real_uart()
                            && is_warm_boot_watchdog_shutdown_error(hw_err) =>
                    {
                        Some(format!(
                            "Warm-boot MCU watchdog shutdown on epoch-1 ({hw_err}); resetting MCUs in-process"
                        ))
                    }
                    Ok(()) if next_epoch == 1 && host.has_real_uart_attached_existing_config() => {
                        Some("Warm MCU state detected on epoch-1 cold process boot; resetting MCUs for clean hardware sync".to_string())
                    }
                    _ => None,
                };
                let Some(msg) = retry_reason else {
                    break;
                };
                write_log_line(&log_file, opts.cli.verbose, &msg);
                host.shutdown_hardware(true);
                thread::sleep(Duration::from_millis(200));
                hw_result = host.assemble_hardware();
            }
            match hw_result {
                Ok(()) => {
                    host.set_ready();
                    if !opts.cli.realtime && !host.is_all_mcus_simulated() {
                        if let Err(rt_err) = enable_realtime(Some(50), true) {
                            write_log_line(
                                &log_file,
                                opts.cli.verbose,
                                &format!("Best-effort SCHED_FIFO/mlockall skipped: {rt_err}"),
                            );
                        }
                    }
                    host.on_ready_suite();
                }
                Err(hw_err) => {
                    write_log_line(
                        &log_file,
                        opts.cli.verbose,
                        &format!("Hardware initialization error: {hw_err}"),
                    );
                    host.set_error(hw_err);
                }
            }
        }

        let homing_abort = host
            .homing_abort_controller()
            .map(|ctrl| -> crate::webhooks::ForceStopHomingHandler {
                Arc::new(move || ctrl.force_stop_homing())
            });
        let z_align_abort = host
            .z_align_abort_handler()
            .map(|cb| -> crate::webhooks::ForceStopHomingHandler { Arc::new(move || cb()) });

        let realtime_rpc_cpu1 = opts.pin_cpu1 && !host.is_all_mcus_simulated();
        let host_arc = Arc::new(Mutex::new(host));
        let mut reactor = match Reactor::new() {
            Ok(r) => r,
            Err(e) => {
                let msg = format!("Reactor init failed: {e}");
                if !boot_signaled {
                    let _ = boot_tx.send(Err(msg));
                }
                return;
            }
        };
        GCodeHost::attach_reactor(&host_arc, &mut reactor);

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
            eventtime + if h.is_deep_idle_standby() { 0.500 } else { 0.100 }
        });

        let suite_tick_host = Arc::clone(&host_arc);
        reactor.register_timer(now_boot + 1.0, move |_, eventtime| {
            let mut h = suite_tick_host.lock().unwrap();
            let delay = h.periodic_suite_tick(eventtime);
            let delay = if h.is_deep_idle_standby() {
                delay.max(5.0)
            } else {
                delay
            };
            eventtime + delay
        });

        let start_info = HostStartInfo {
            config_file: opts.cli.config_path.display().to_string(),
            log_file: opts
                .cli
                .logfile
                .as_ref()
                .map(|p| p.display().to_string())
                .unwrap_or_default(),
            software_version: K2KLIPPY_VERSION.to_string(),
            ..HostStartInfo::default()
        };

        let dispatcher = match KlippyRpcDispatcher::new_with_affinity(
            Arc::clone(&host_arc),
            start_info,
            homing_abort,
            z_align_abort,
            realtime_rpc_cpu1,
        ) {
            Ok(d) => d,
            Err(e) => {
                let msg = format!("Failed to spawn KlippyRpcDispatcher: {e}");
                if !boot_signaled {
                    let _ = boot_tx.send(Err(msg));
                }
                return;
            }
        };

        // Re-attach all registered in-process telemetry wakers to this generation's bridge.
        {
            let senders = shared.wake_senders.lock().unwrap();
            for tx in senders.iter() {
                dispatcher
                    .telemetry_bridge()
                    .register_telemetry_waker(tx.clone());
            }
        }

        let uds_guard = match opts.cli.api_server_uds {
            Some(ref uds) => {
                let uds_path = uds.clone();
                let uds_disp = Arc::clone(&dispatcher);
                let (uds_tx, uds_rx) = mpsc::sync_channel::<Result<ReactorWaker, String>>(1);
                let uds_join = match thread::Builder::new()
                    .name("k2klippy-uds".to_string())
                    .spawn(move || {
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
                        let wh = match WebhooksServer::bind_and_attach_with_dispatcher(
                            &uds_path,
                            uds_disp,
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
                        let _ = uds_tx.send(Ok(uds_reactor.waker()));
                        let _ = uds_reactor.run();
                        drop(wh);
                    }) {
                    Ok(jh) => jh,
                    Err(e) => {
                        let msg = format!("Failed to spawn k2klippy-uds thread: {e}");
                        if !boot_signaled {
                            let _ = boot_tx.send(Err(msg));
                        }
                        return;
                    }
                };
                match uds_rx.recv() {
                    Ok(Ok(uds_waker)) => Some(UdsThreadGuard {
                        waker: uds_waker,
                        join: Some(uds_join),
                    }),
                    Ok(Err(err)) => {
                        let _ = uds_join.join();
                        if !boot_signaled {
                            let _ = boot_tx.send(Err(err));
                        }
                        return;
                    }
                    Err(_) => {
                        let _ = uds_join.join();
                        if !boot_signaled {
                            let _ = boot_tx
                                .send(Err("k2klippy-uds exited during startup".to_string()));
                        }
                        return;
                    }
                }
            }
            None => None,
        };

        let pty_guard = match opts.cli.input_tty {
            Some(ref tty_path) => setup_input_pty(tty_path, &host_arc, &mut reactor),
            None => None,
        };

        let epoch = next_epoch;
        next_epoch = next_epoch.wrapping_add(1);
        let gen_waker = reactor.waker();
        shared.active.store(Arc::new(Some(Arc::new(ActiveKlippyGen {
            epoch,
            waker: gen_waker.clone(),
            dispatcher: Arc::clone(&dispatcher),
        }))));
        shared.push_event(DirectKlippyEvent::LifecycleChanged {
            epoch,
            connected: true,
        });

        // Handle rare race where `service_stop`, `service_restart`, or `shutdown` arrived while booting.
        {
            let (lock, _) = &shared.ctl;
            let ctl = lock.lock().unwrap();
            if ctl.shutdown
                || !ctl.desired_running
                || ctl.force_restart_ticket != seen_restart_ticket
            {
                gen_waker.request_stop();
            }
        }

        write_log_line(
            &log_file,
            opts.cli.verbose,
            &format!(
                "Unified k2klippy epoch {} ready: state={}",
                epoch,
                dispatcher.telemetry_bridge().state_snapshot().0.as_str()
            ),
        );

        if !boot_signaled {
            boot_signaled = true;
            let _ = boot_tx.send(Ok(()));
        }

        let _ = reactor.run();

        // Tear down this generation cleanly before restarting or parking!
        shared.active.store(Arc::new(None));
        shared.push_event(DirectKlippyEvent::LifecycleChanged {
            epoch,
            connected: false,
        });
        drop(pty_guard);
        drop(uds_guard);
        dispatcher.shutdown();
        {
            let mut h = host_arc.lock().unwrap();
            if h.restart_requested().is_none() {
                h.shutdown_hardware(false);
            }
        }

        let should_exit = {
            let (lock, _) = &shared.ctl;
            lock.lock().unwrap().shutdown
        };
        if should_exit {
            write_log_line(&log_file, opts.cli.verbose, "Unified k2klippy shut down cleanly");
            return;
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct Enter022BootOpts {
    serial: String,
    baud: u32,
    addr: u8,
    probe_230400: bool,
    no_reset_nozzle: bool,
}

impl Default for Enter022BootOpts {
    fn default() -> Self {
        Self {
            serial: "/dev/ttyS3".to_string(),
            baud: 230_400,
            addr: 0x81,
            probe_230400: false,
            no_reset_nozzle: false,
        }
    }
}

fn parse_u8_radix_cli(raw: &str) -> Result<u8, String> {
    if let Some(hex) = raw.strip_prefix("0x").or_else(|| raw.strip_prefix("0X")) {
        u8::from_str_radix(hex, 16).map_err(|_| format!("invalid hex byte {raw:?}"))
    } else {
        raw.parse::<u8>()
            .map_err(|_| format!("invalid byte {raw:?}"))
    }
}

fn parse_enter_022_boot_args(args: &[String]) -> Result<Option<Enter022BootOpts>, String> {
    let mut opts = Enter022BootOpts::default();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-h" | "--help" => return Ok(None),
            "--serial" => {
                i += 1;
                opts.serial = args
                    .get(i)
                    .cloned()
                    .ok_or_else(|| "missing value for --serial".to_string())?;
            }
            "--baud" => {
                i += 1;
                let s = args
                    .get(i)
                    .ok_or_else(|| "missing value for --baud".to_string())?;
                opts.baud = s
                    .parse::<u32>()
                    .map_err(|_| format!("invalid --baud {s:?}"))?;
            }
            "--addr" => {
                i += 1;
                let s = args
                    .get(i)
                    .ok_or_else(|| "missing value for --addr".to_string())?;
                opts.addr = parse_u8_radix_cli(s)?;
            }
            "--probe-230400" => opts.probe_230400 = true,
            "--no-reset-nozzle" => opts.no_reset_nozzle = true,
            other => return Err(format!("unknown enter-022-boot option {other:?}")),
        }
        i += 1;
    }
    Ok(Some(opts))
}

fn to_hex_lower(bytes: &[u8]) -> String {
    let mut out = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        use std::fmt::Write as _;
        let _ = write!(&mut out, "{b:02x}");
    }
    out
}

fn connect_nozzle_transparent(
    serial: &str,
    baud: u32,
) -> Result<(crate::mcu::McuRegistry, Arc<crate::mcu::Mcu>, u32, usize), String> {
    use crate::mcu::{McuError, McuRegistry, McuTransport, RestartMethod};

    for attempt in 0..2 {
        let mut reg = McuRegistry::new();
        let noz = reg
            .register_mcu(
                "nozzle_mcu",
                McuTransport::Uart {
                    path: serial.to_string(),
                    baud,
                },
                RestartMethod::Command,
            )
            .map_err(|e| format!("register nozzle_mcu failed: {e}"))?;
        reg.connect_all_identify()
            .map_err(|e| format!("nozzle_mcu identify failed: {e}"))?;
        let oid = noz.create_oid();
        noz.add_config_cmd(format!("config_transparent oid={oid}"), false, false);
        match noz.finalize_configuration(attempt == 0) {
            Ok(()) => {
                let cq = noz.serial.alloc_command_queue() as usize;
                return Ok((reg, noz, oid, cq));
            }
            Err(McuError::ConfigCrcMismatch { .. }) if attempt == 0 => {
                thread::sleep(Duration::from_millis(25));
                noz.serial.disconnect();
                thread::sleep(Duration::from_millis(200));
            }
            Err(e) => return Err(format!("nozzle_mcu finalize_configuration failed: {e}")),
        }
    }
    Err("nozzle_mcu did not accept config_transparent after reset".to_string())
}

fn raw_transparent_send(
    noz: &crate::mcu::Mcu,
    oid: u32,
    cq_addr: usize,
    write: &[u8],
    timeout_ms: u32,
) -> Result<Vec<u8>, String> {
    use crate::msgproto::ParamValue;

    let cmd_bytes = noz
        .serial
        .msgparser
        .read()
        .unwrap()
        .lookup_command("transparent_send oid=%c write=%*s timeout_ms=%u")
        .map_err(|e| e.to_string())?
        .encode(&[
            ParamValue::Int(oid as i64),
            ParamValue::Bytes(write.to_vec()),
            ParamValue::Int(timeout_ms as i64),
        ])
        .map_err(|e| e.to_string())?;
    let wait = Duration::from_millis((timeout_ms as u64).saturating_add(500)).max(noz.command_timeout);
    let resp = noz
        .serial
        .send_bytes_with_response_cq(
            &cmd_bytes,
            "transparent_response",
            Some(oid),
            Some(cq_addr as *mut k2chelper::CommandQueue),
            wait,
        )
        .map_err(|e| e.to_string())?;
    Ok(resp.msg.get_bytes("read").unwrap_or(&[]).to_vec())
}

fn e_trans_xfer(
    noz: &crate::mcu::Mcu,
    oid: u32,
    cq_addr: usize,
    frame: &[u8],
    timeout_ms: u32,
    expect_reply: Option<(u8, Option<u8>)>,
) -> Result<Vec<u8>, String> {
    let _ = raw_transparent_send(noz, oid, cq_addr, &[], 2);
    let mut data = raw_transparent_send(noz, oid, cq_addr, frame, timeout_ms)?;
    if !data.is_empty() {
        let incomplete = expect_reply.is_some_and(|(addr, func)| {
            k2busd::proto::find_reply(&data, addr, func, Some(128))
                .0
                .is_none()
        });
        if incomplete {
            if let Ok(more) = raw_transparent_send(noz, oid, cq_addr, &[], 50) {
                data.extend_from_slice(&more);
            }
        }
    }
    Ok(data)
}

fn run_enter_022_boot(opts: &Enter022BootOpts) -> Result<JsonValue, String> {
    use k2busd::proto::{build_frame, find_reply, is_motor_addr, parse_frame};

    let (_reg, noz, oid, cq) = connect_nozzle_transparent(&opts.serial, opts.baud)?;
    let mut e_addr = opts.addr;

    let ver_req = build_frame(e_addr, &[0x00, 0x0F])?;
    let mut ver_rx = e_trans_xfer(&noz, oid, cq, &ver_req, 200, Some((e_addr, Some(0x0F))))?;
    if find_reply(&ver_rx, e_addr, Some(0x0F), Some(64)).0.is_none() {
        let addr_req = build_frame(0xFF, &[0x00, 0x0E, 0x02])?;
        let mut addr_rx = e_trans_xfer(&noz, oid, cq, &addr_req, 200, Some((0xFF, Some(0x0E))))?;
        let mut found = find_reply(&addr_rx, 0xFF, Some(0x0E), Some(64)).0;
        if found.is_none() {
            let wake_req = build_frame(0xFE, &[0x00, 0x0E, 0x01])?;
            let _ = e_trans_xfer(&noz, oid, cq, &wake_req, 40, None);
            thread::sleep(Duration::from_millis(50));
            addr_rx = e_trans_xfer(&noz, oid, cq, &addr_req, 200, Some((0xFF, Some(0x0E))))?;
            found = find_reply(&addr_rx, 0xFF, Some(0x0E), Some(64)).0;
        }
        if let Some(frame) = found {
            if frame.len() >= 2 && is_motor_addr(frame[1]) {
                e_addr = frame[1];
                let retry_ver = build_frame(e_addr, &[0x00, 0x0F])?;
                ver_rx =
                    e_trans_xfer(&noz, oid, cq, &retry_ver, 200, Some((e_addr, Some(0x0F))))?;
            }
        }
    }
    if find_reply(&ver_rx, e_addr, Some(0x0F), Some(64)).0.is_none() {
        return Err(format!(
            "022 extruder did not reply to 0x0F (addr=0x{e_addr:02x}, rx={})",
            to_hex_lower(&ver_rx)
        ));
    }
    let pre_version_hex = to_hex_lower(&ver_rx);

    let enter_boot_req = build_frame(e_addr, &[0x00, 0x0B, 0x00])?;
    let enter_boot_timeout_ms = if opts.probe_230400 { 200 } else { 20 };
    let _ = e_trans_xfer(&noz, oid, cq, &enter_boot_req, enter_boot_timeout_ms, None);

    let mut post_0b_app_hex = String::new();
    let mut probe_230400_a1_hex = String::new();
    let mut probe_230400_a0_hex = String::new();
    let mut probe_230400_ver_hex = String::new();
    let mut probe_230400_sec_hex = String::new();
    let mut probe_230400_start_hex = String::new();
    let mut got_230400_boot = false;

    if opts.probe_230400 {
        thread::sleep(Duration::from_millis(700));
        let post_ver_req = build_frame(e_addr, &[0x00, 0x0F])?;
        let post_0b_rx =
            e_trans_xfer(&noz, oid, cq, &post_ver_req, 200, Some((e_addr, Some(0x0F))))?;
        post_0b_app_hex = to_hex_lower(&post_0b_rx);

        let a1_req = build_frame(0xFD, &[0x00, 0xA1, 0xFD, 0xFD])?;
        let mut a1_frame = None;
        for attempt in 0..3 {
            let rx = e_trans_xfer(&noz, oid, cq, &a1_req, 600, Some((0xFD, Some(0xA1))))?;
            probe_230400_a1_hex = to_hex_lower(&rx);
            if let Some(f) = find_reply(&rx, 0xFD, Some(0xA1), Some(64)).0 {
                a1_frame = Some(f);
                break;
            }
            if attempt + 1 < 3 {
                thread::sleep(Duration::from_millis(100));
            }
        }
        if let Some(frame) = a1_frame {
            if let Ok(parsed) = parse_frame(&frame) {
                if parsed.payload.len() >= 12 {
                    let uid_slice = if parsed.payload.len() >= 14 {
                        &parsed.payload[2..14]
                    } else {
                        &parsed.payload[0..12]
                    };
                    got_230400_boot = true;
                    let mut a0_payload = Vec::with_capacity(15);
                    a0_payload.extend_from_slice(&[0x00, 0xA0, 0x85]);
                    a0_payload.extend_from_slice(uid_slice);
                    let a0_req = build_frame(0xFD, &a0_payload)?;
                    let a0_rx =
                        e_trans_xfer(&noz, oid, cq, &a0_req, 500, Some((0x85, Some(0xA0))))?;
                    probe_230400_a0_hex = to_hex_lower(&a0_rx);

                    let bver_req = build_frame(0x85, &[0x00, 0xF0, 0x00])?;
                    let bver_rx =
                        e_trans_xfer(&noz, oid, cq, &bver_req, 500, Some((0x85, Some(0xF0))))?;
                    probe_230400_ver_hex = to_hex_lower(&bver_rx);

                    let sec_req = build_frame(0x85, &[0x00, 0xF0, 0x03])?;
                    let sec_rx =
                        e_trans_xfer(&noz, oid, cq, &sec_req, 500, Some((0x85, Some(0xF0))))?;
                    probe_230400_sec_hex = to_hex_lower(&sec_rx);

                    let start_req = build_frame(0x85, &[0x00, 0xF0, 0x02])?;
                    let start_rx =
                        e_trans_xfer(&noz, oid, cq, &start_req, 600, Some((0x85, Some(0xF0))))?;
                    probe_230400_start_hex = to_hex_lower(&start_rx);
                }
            }
        }
    }

    let mut nozzle_reset_sent = false;
    if !got_230400_boot && !opts.no_reset_nozzle {
        let _ = noz.send_reset_command();
        thread::sleep(Duration::from_millis(if opts.probe_230400 { 25 } else { 20 }));
        noz.serial.disconnect();
        nozzle_reset_sent = true;
    }

    Ok(json!({
        "ok": true,
        "e_addr": format!("0x{e_addr:02x}"),
        "pre_version_hex": pre_version_hex,
        "post_0b_app_hex": post_0b_app_hex,
        "probe_230400_a1_hex": probe_230400_a1_hex,
        "probe_230400_a0_hex": probe_230400_a0_hex,
        "probe_230400_ver_hex": probe_230400_ver_hex,
        "probe_230400_sec_hex": probe_230400_sec_hex,
        "probe_230400_start_hex": probe_230400_start_hex,
        "nozzle_reset_sent": nozzle_reset_sent,
    }))
}

fn run_enter_022_boot_cli(args: &[String]) -> i32 {
    match parse_enter_022_boot_args(args) {
        Ok(None) => {
            println!("Usage: k2klippy enter-022-boot [--serial /dev/ttyS3] [--baud 230400] [--addr 0x81] [--probe-230400] [--no-reset-nozzle]");
            0
        }
        Ok(Some(opts)) => match run_enter_022_boot(&opts) {
            Ok(val) => {
                println!("{val}");
                0
            }
            Err(err) => {
                eprintln!("k2klippy enter-022-boot: {err}");
                1
            }
        },
        Err(err) => {
            eprintln!("k2klippy enter-022-boot: {err}");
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

    #[test]
    fn unified_klippy_streams_sd_print_with_zero_cpu1_json_and_restarts_in_process() {
        use std::io::Read;
        use std::os::unix::net::UnixStream;

        let tmp = std::env::temp_dir().join(format!(
            "k2klippy_unified_test_{}_{}",
            std::process::id(),
            crate::reactor::monotonic_ns()
        ));
        fs::create_dir_all(&tmp).unwrap();
        let gcodes_dir = tmp.join("gcodes");
        fs::create_dir_all(&gcodes_dir).unwrap();

        let cfg_path = tmp.join("printer.cfg");
        fs::write(
            &cfg_path,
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

        // Build a 1,200-line print file exercising G0/G1, M104, M106, M73, M117,
        // SET_PRINT_STATS_INFO, and EXCLUDE_OBJECT_START / EXCLUDE_OBJECT_END.
        let mut gcode_body = String::with_capacity(64 * 1024);
        gcode_body.push_str("G90\nM83\nM104 S215\nM106 S128\n");
        gcode_body.push_str("SET_PRINT_STATS_INFO TOTAL_LAYER=12\n");
        for i in 0..1200 {
            if i % 100 == 0 {
                let layer = (i / 100) + 1;
                let pct = ((layer * 100) / 12).min(100);
                gcode_body.push_str(&format!(
                    "SET_PRINT_STATS_INFO CURRENT_LAYER={layer}\nM73 P{pct}\nM117 Layer {layer}\n\
                     EXCLUDE_OBJECT_START NAME=part1\n"
                ));
            }
            let x = 10.0 + (i as f64) * 0.05;
            let y = 20.0 + ((i % 40) as f64) * 0.25;
            gcode_body.push_str(&format!("G1 X{x:.3} Y{y:.3} E0.025 F9000\n"));
            if i % 100 == 99 {
                gcode_body.push_str("EXCLUDE_OBJECT_END NAME=part1\n");
            }
        }
        gcode_body.push_str("M107\nM104 S0\n");
        fs::write(gcodes_dir.join("zero_json_bench.gcode"), &gcode_body).unwrap();

        let uds_path = tmp.join("klippy_uds.sock");
        let hook_calls = Arc::new( std::sync::atomic::AtomicUsize::new(0) );
        let hook_counter = Arc::clone(&hook_calls);

        let handle = spawn_klippy_unified(UnifiedKlippyOptions {
            cli: CliOptions {
                config_path: cfg_path.clone(),
                api_server_uds: Some(uds_path.clone()),
                logfile: None,
                input_tty: None,
                verbose: false,
                realtime: false,
            },
            pin_cpu1: false,
            inprocess_bus: None,
            pre_start_hook: Some(Arc::new(move || {
                hook_counter.fetch_add(1, Ordering::AcqRel);
                Ok(())
            })),
        })
        .expect("spawn_klippy_unified");

        assert_eq!(handle.current_epoch(), Some(1));
        assert_eq!(hook_calls.load(Ordering::Acquire), 1);
        let info = handle.host_info().expect("host_info");
        assert_eq!(info["state"], "ready");

        // Define an object once before steady-state printing (mirrors slicer header).
        handle
            .gcode_script("EXCLUDE_OBJECT_DEFINE NAME=part1 CENTER=50,50")
            .expect("define exclude_object");

        let rebuilds_before = handle
            .cpu1_json_rebuild_count()
            .expect("cpu1_json_rebuild_count before");
        let (_, seq_before, _) = handle.telemetry_seq().expect("telemetry_seq before");

        // Start SD print (`SDCARD_PRINT_FILE` is a non-fast start command = at most 1 slow rebuild
        // at print launch, followed by 1,200 streaming print lines with ZERO slow JSON rebuilds!).
        handle
            .gcode_script("SDCARD_PRINT_FILE FILENAME=\"zero_json_bench.gcode\"")
            .expect("start sd print");
        let rebuilds_at_launch = handle.cpu1_json_rebuild_count().unwrap();
        assert!(
            rebuilds_at_launch <= rebuilds_before + 1,
            "unexpected rebuilds at launch: before={rebuilds_before} launch={rebuilds_at_launch}"
        );

        // Wait for print completion strictly via wait-free `ArcSwap` queries.
        let mut req = FxHashMap::default();
        req.insert("print_stats".to_string(), None);
        req.insert("virtual_sdcard".to_string(), None);
        req.insert("display_status".to_string(), None);
        req.insert("gcode_move".to_string(), None);

        let deadline = Instant::now() + Duration::from_secs(5);
        let mut completed = false;
        while Instant::now() < deadline {
            let (_, status) = handle.query_objects(&req).expect("query_objects");
            if status["print_stats"]["state"] == "complete" {
                assert_eq!(status["print_stats"]["info"]["current_layer"], 12);
                assert_eq!(status["display_status"]["message"], "Layer 12");
                assert!((status["virtual_sdcard"]["progress"].as_f64().unwrap() - 1.0).abs() < 1e-6);
                completed = true;
                break;
            }
            thread::sleep(Duration::from_millis(10));
        }
        assert!(completed, "SD print did not reach 'complete' state in time");

        let rebuilds_after = handle.cpu1_json_rebuild_count().unwrap();
        assert_eq!(
            rebuilds_after, rebuilds_at_launch,
            "CPU1 performed {} unexpected JSON SlowTelemetrySnapshot rebuilds during 1,200-line print!",
            rebuilds_after - rebuilds_at_launch
        );
        let (_, seq_after, _) = handle.telemetry_seq().unwrap();
        assert!(seq_after > seq_before);

        // Verify external `/tmp/klippy_uds` listener (for HelixScreen/CLI) works concurrently!
        {
            let mut stream = UnixStream::connect(&uds_path).expect("connect klippy_uds");
            stream
                .set_read_timeout(Some(Duration::from_secs(2)))
                .unwrap();
            stream
                .write_all(b"{\"id\":42,\"method\":\"info\",\"params\":{}}\x03")
                .unwrap();
            let mut buf = Vec::new();
            let mut chunk = [0u8; 1024];
            loop {
                let n = stream.read(&mut chunk).unwrap();
                assert!(n > 0);
                buf.extend_from_slice(&chunk[..n]);
                if let Some(pos) = buf.iter().position(|&b| b == 0x03) {
                    let reply: JsonValue = serde_json::from_slice(&buf[..pos]).unwrap();
                    assert_eq!(reply["id"], 42);
                    assert_eq!(reply["result"]["state"], "ready");
                    break;
                }
            }
        }

        // Verify in-process `FIRMWARE_RESTART` transitions epoch `1 -> 2` without exiting!
        handle.firmware_restart().expect("firmware_restart");
        let restart_deadline = Instant::now() + Duration::from_secs(5);
        while handle.current_epoch() != Some(2) && Instant::now() < restart_deadline {
            thread::sleep(Duration::from_millis(15));
        }
        assert_eq!(handle.current_epoch(), Some(2));
        assert_eq!(hook_calls.load(Ordering::Acquire), 2);
        assert_eq!(handle.host_info().unwrap()["state"], "ready");

        // Verify in-process service stop -> start transitions epoch `2 -> 3` cleanly!
        handle.service_stop();
        assert!(!handle.is_connected());
        assert!(!handle.is_service_running());
        handle.service_start();
        assert!(handle.is_connected());
        assert_eq!(handle.current_epoch(), Some(3));

        handle.shutdown();
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn enter_022_boot_cli_arg_parsing() {
        let parsed = parse_enter_022_boot_args(&[
            "--serial".to_string(),
            "/dev/ttyS3".to_string(),
            "--baud".to_string(),
            "230400".to_string(),
            "--addr".to_string(),
            "0x82".to_string(),
            "--probe-230400".to_string(),
            "--no-reset-nozzle".to_string(),
        ])
        .unwrap()
        .unwrap();
        assert_eq!(
            parsed,
            Enter022BootOpts {
                serial: "/dev/ttyS3".to_string(),
                baud: 230_400,
                addr: 0x82,
                probe_230400: true,
                no_reset_nozzle: true,
            }
        );
        assert!(parse_enter_022_boot_args(&["--help".to_string()])
            .unwrap()
            .is_none());
        assert!(parse_enter_022_boot_args(&["--bogus".to_string()]).is_err());
        assert!(parse_enter_022_boot_args(&["--baud".to_string(), "nope".to_string()]).is_err());
        assert!(parse_enter_022_boot_args(&["--addr".to_string()]).is_err());
        assert_eq!(to_hex_lower(&[0xF7, 0x0A]), "f70a");
    }

    #[test]
    fn warm_boot_watchdog_shutdown_classifier_accepts_digital_out_watchdog_and_rejects_adc_fault() {
        assert!(is_warm_boot_watchdog_shutdown_error(
            "MCU 'mcu' is shutdown: Missed scheduling of next digital out event"
        ));
        assert!(is_warm_boot_watchdog_shutdown_error(
            "MCU 'nozzle_mcu' is shutdown: Rescheduled timer in the past"
        ));
        assert!(!is_warm_boot_watchdog_shutdown_error(
            "MCU 'nozzle_mcu' is shutdown: ADC out of range"
        ));
        assert!(!is_warm_boot_watchdog_shutdown_error(
            "MCU 'mcu' is shutdown: Command request"
        ));
    }
}
