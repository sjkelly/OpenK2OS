pub mod arc_swap;
pub mod bus;
pub mod client;
pub mod dfu;
pub mod monitor;
pub mod proto;
pub mod serial;
pub mod server;

#[cfg(test)]
mod integration_tests;

use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicI32, Ordering};
use std::sync::Arc;

use crate::bus::{BusController, CheckMode, VERSION};
use crate::client::{
    ctl_close, ctl_configure_monitor, ctl_err_detail, ctl_faults, ctl_monitor, ctl_param_read,
    ctl_param_write, ctl_ping, ctl_quiet, ctl_set_baud, ctl_stats, ctl_temps, ctl_xfer,
    parse_addr, parse_bool_word, parse_mode, parse_u8_id, CtlXferArgs,
};
use crate::proto::{default_param_type, parse_param_type, ParamType};
use crate::serial::LazySerial;
use crate::server::{
    bind_unix_socket, serve_with_cpu_pin, StopPipe, DEFAULT_SOCKET_PATH,
};

/// Options for running `k2busd` in-process inside unified `k2host` (`CPU0`, `SCHED_FIFO 40`)
/// while keeping `/var/run/k2busd.sock` listening for CLI diagnostics (`k2busd ctl ...`).
#[derive(Debug, Clone)]
pub struct EmbeddedBusdOptions {
    pub serial: String,
    pub baud: u32,
    pub socket_path: PathBuf,
    pub pin_cpu: Option<usize>,
    pub verbose: bool,
}

impl Default for EmbeddedBusdOptions {
    fn default() -> Self {
        Self {
            serial: DEFAULT_SERIAL.to_string(),
            baud: DEFAULT_BAUD,
            socket_path: PathBuf::from(DEFAULT_SOCKET_PATH),
            pin_cpu: Some(0),
            verbose: false,
        }
    }
}

/// Handle to an in-process `k2busd` instance sharing its `Arc<BusController>` directly in RAM.
pub struct EmbeddedBusdHandle {
    bus: Arc<BusController<LazySerial>>,
    stop_flag: Arc<AtomicBool>,
    stop_pipe: StopPipe,
    uds_join: Option<std::thread::JoinHandle<()>>,
}

impl EmbeddedBusdHandle {
    pub fn bus(&self) -> &Arc<BusController<LazySerial>> {
        &self.bus
    }

    pub fn shutdown(&mut self) {
        self.stop_flag.store(true, Ordering::SeqCst);
        self.stop_pipe.trigger();
        self.bus.notify_monitor();
        if let Some(jh) = self.uds_join.take() {
            let _ = jh.join();
        }
    }
}

impl Drop for EmbeddedBusdHandle {
    fn drop(&mut self) {
        self.shutdown();
    }
}

/// Spawn `k2busd` (`k2busd-mon` + `k2busd-uds` listener) as affinity-pinned threads inside
/// the current process and return its shared `Arc<BusController<LazySerial>>` handle.
pub fn spawn_embedded_daemon(opts: EmbeddedBusdOptions) -> Result<EmbeddedBusdHandle, String> {
    crate::serial::validate_baud(opts.baud).map_err(|e| e.to_string())?;
    let stop_pipe = StopPipe::new().map_err(|e| format!("failed to create stop pipe: {e}"))?;
    let listener = bind_unix_socket(&opts.socket_path)
        .map_err(|e| format!("failed to bind {}: {}", opts.socket_path.display(), e))?;

    if crate::serial::is_tty_s5_path(&opts.serial) {
        let _ = crate::serial::try_steer_uart5_irq_cpu0();
    }

    let stop_flag = Arc::new(AtomicBool::new(false));
    let stop_fd = stop_pipe.read_fd();
    let bus = Arc::new(BusController::new(
        opts.serial.clone(),
        opts.baud,
        Some(stop_fd),
    ));

    eprintln!(
        "k2busd {VERSION}: embedded in-process on {} (serial {} @ {}, CPU={:?})",
        opts.socket_path.display(),
        opts.serial,
        opts.baud,
        opts.pin_cpu
    );

    let bus_srv = Arc::clone(&bus);
    let sock_srv = opts.socket_path.clone();
    let stop_srv = Arc::clone(&stop_flag);
    let pin_cpu = opts.pin_cpu;
    let verbose = opts.verbose;
    let uds_join = std::thread::Builder::new()
        .name("k2busd-uds".to_string())
        .stack_size(256 * 1024)
        .spawn(move || {
            if let Some(cpu) = pin_cpu {
                let _ = crate::serial::try_pin_current_thread_to_cpu(cpu);
            }
            let _ = crate::serial::try_set_current_thread_fifo(crate::serial::RS485_FIFO_PRIORITY);
            let _ = serve_with_cpu_pin(
                listener,
                sock_srv,
                bus_srv,
                stop_fd,
                stop_srv,
                verbose,
                pin_cpu,
            );
        })
        .map_err(|e| format!("failed to spawn k2busd-uds thread: {e}"))?;

    Ok(EmbeddedBusdHandle {
        bus,
        stop_flag,
        stop_pipe,
        uds_join: Some(uds_join),
    })
}

const DEFAULT_SERIAL: &str = "/dev/ttyS5";
const DEFAULT_BAUD: u32 = 230400;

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

fn usage() -> &'static str {
    "k2busd - RS485 bus daemon and CLI for Creality K2

USAGE:
  k2busd [serve] [--serial /dev/ttyS5] [--baud 230400] [--socket /var/run/k2busd.sock] [--verbose]
  k2busd ctl [--socket /var/run/k2busd.sock] ping
  k2busd ctl [--socket /var/run/k2busd.sock] stats
  k2busd ctl [--socket /var/run/k2busd.sock] monitor [on|off]
  k2busd ctl [--socket /var/run/k2busd.sock] close
  k2busd ctl [--socket /var/run/k2busd.sock] quiet <on|off> [--ttl-ms MS]
  k2busd ctl [--socket /var/run/k2busd.sock] set-baud <230400|625000|1250000> [addr...] [--force]
  k2busd ctl [--socket /var/run/k2busd.sock] xfer <addr> <hex> [OPTIONS]
  k2busd ctl [--socket /var/run/k2busd.sock] faults [x|y|z|z1|addr...]
  k2busd ctl [--socket /var/run/k2busd.sock] err-detail [x|y|z|z1|addr...]
  k2busd ctl [--socket /var/run/k2busd.sock] temps [x|y|z|z1|addr...]
  k2busd ctl [--socket /var/run/k2busd.sock] param read <motor|addr> <id> [--type TYPE]
  k2busd ctl [--socket /var/run/k2busd.sock] param write <motor|addr> <id> <val> [--type TYPE]
  k2busd dfu inspect <bin> [--expected-variant 023|022] [--allow-stock-rollback]
  k2busd dfu probe-023 [--serial /dev/ttyS5] [--baud 230400] [--addr 0x81] [--dfu-addr 0x85] [--enter-boot] [--exit-to-app]
  k2busd dfu start-app-023 [--serial /dev/ttyS5] [--baud 230400] [--dfu-addr 0x85]
  k2busd dfu flash-023 <bin> [--serial /dev/ttyS5] [--addr 0x81] [--dfu-addr 0x85] [--chunk-size 48] [--enter-boot] [--allow-stock-rollback] [--verify-wake] [--dry-run | --execute]
  k2busd dfu probe-022 [--serial /dev/ttyS3] [--baud 115200] [--no-enter-transparent] [--wait-boot-ms 3000] [--exit-to-app]
  k2busd dfu start-app-022 [--serial /dev/ttyS3] [--baud 115200] [--no-exit-transparent]
  k2busd dfu flash-022 <bin> [--serial /dev/ttyS3] [--baud 115200] [--no-enter-transparent] [--wait-boot-ms 3000] [--allow-stock-rollback] [--dry-run | --execute]
  k2busd dfu inspect-belt <bin> [--allow-stock-rollback]
  k2busd dfu probe-belt [--serial /dev/ttyS5] [--enter-boot | --addr 0x21|0x22] [--dfu-addr 0x23] [--exit-to-app]
  k2busd dfu flash-belt <bin> [--serial /dev/ttyS5] [--enter-boot | --addr 0x21|0x22] [--target-uid HEX] [--allow-stock-rollback] [--verify-wake] [--dry-run | --execute]
  k2busd dfu inspect-rfid <bin> [--allow-stock-rollback]
  k2busd dfu probe-rfid [--serial /dev/ttyS5] [--enter-boot] [--dfu-addr 0x11] [--exit-to-app]
  k2busd dfu flash-rfid <bin> [--serial /dev/ttyS5] [--enter-boot] [--allow-stock-rollback] [--verify-wake] [--dry-run | --execute]

XFER OPTIONS:
  --read-len N       Maximum reply frame length (default: 64)
  --timeout-ms MS    Reply timeout in milliseconds (default: 200)
  --mode MODE        strict | log | off (default: strict)
  --retry            Force one retry on empty reply
  --no-retry         Disable automatic read retry
  --force            Allow xfer while quiet mode is active
  --type TYPE        Param wire type: float|int16_t|uint16_t|int32_t|uint32_t"
}

pub fn cli_main() -> i32 {
    cli_main_args(std::env::args().collect())
}

pub fn cli_main_args(raw_args: Vec<String>) -> i32 {
    unsafe {
        libc::signal(libc::SIGPIPE, libc::SIG_IGN);
    }

    let args: &[String] = if raw_args.len() > 1 {
        &raw_args[1..]
    } else {
        &[]
    };
    if args.iter().any(|a| a == "-h" || a == "--help") {
        println!("{}", usage());
        return 0;
    }
    if args.len() == 1 && (args[0] == "-V" || args[0] == "--version") {
        println!("k2busd {VERSION}");
        return 0;
    }

    // Detect `ctl` mode regardless of whether `--socket` precedes or follows `ctl`.
    if let Some(ctl_idx) = args.iter().position(|a| a == "ctl") {
        let mut pre = args[..ctl_idx].to_vec();
        let post = args[ctl_idx + 1..].to_vec();
        pre.extend(post);
        if let Err(e) = run_ctl(&pre) {
            eprintln!("k2busd ctl: {e}");
            return 1;
        }
        return 0;
    }

    if args.first().map(|s| s.as_str()) == Some("dfu") {
        match dfu::run_dfu_cli(&args[1..]) {
            Ok(resp) => {
                match serde_json::to_string(&resp) {
                    Ok(s) => println!("{s}"),
                    Err(e) => {
                        eprintln!("k2busd dfu: {e}");
                        return 1;
                    }
                }
                return 0;
            }
            Err(e) => {
                eprintln!("k2busd dfu: {e}");
                return 1;
            }
        }
    }

    let daemon_args = if args.first().map(|s| s.as_str()) == Some("serve") {
        &args[1..]
    } else {
        args
    };

    if let Err(e) = run_daemon(daemon_args) {
        eprintln!("k2busd: {e}");
        return 1;
    }
    0
}

fn next_arg<'a>(args: &'a [String], i: &mut usize, flag: &str) -> Result<&'a str, String> {
    *i += 1;
    args.get(*i)
        .map(|s| s.as_str())
        .ok_or_else(|| format!("missing value for {flag}"))
}

fn run_daemon(args: &[String]) -> Result<(), String> {
    let mut serial = DEFAULT_SERIAL.to_string();
    let mut baud = DEFAULT_BAUD;
    let mut socket = PathBuf::from(DEFAULT_SOCKET_PATH);
    let mut verbose = false;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--serial" => serial = next_arg(args, &mut i, "--serial")?.to_string(),
            "--baud" => {
                let s = next_arg(args, &mut i, "--baud")?;
                baud = s
                    .parse::<u32>()
                    .map_err(|_| format!("invalid --baud {s:?}"))?;
            }
            "--socket" => socket = PathBuf::from(next_arg(args, &mut i, "--socket")?),
            "--verbose" | "-v" => verbose = true,
            other => return Err(format!("unknown argument {other:?}\n\n{}", usage())),
        }
        i += 1;
    }

    // Validate baud rate early so misconfiguration fails fast, while still
    // keeping serial port open lazy/resilient.
    crate::serial::validate_baud(baud).map_err(|e| e.to_string())?;

    STOP_FLAG.store(false, Ordering::SeqCst);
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

    let listener = bind_unix_socket(&socket)
        .map_err(|e| format!("failed to bind {}: {}", socket.display(), e))?;

    // Best-effort real-time isolation on CPU0: lock daemon pages into RAM,
    // steer uart5/ttyS5 IRQ to CPU0 if already registered (SerialPort::open
    // also steers it right after lazy open()), and elevate to SCHED_FIFO 40.
    let _ = crate::serial::try_mlockall();
    if crate::serial::is_tty_s5_path(&serial) {
        let _ = crate::serial::try_steer_uart5_irq_cpu0();
    }
    let _ = crate::serial::try_set_current_thread_fifo(crate::serial::RS485_FIFO_PRIORITY);

    let stop_arc = Arc::new(AtomicBool::new(false));
    // SIGTERM/SIGINT write to the stop pipe: serve(), every client thread
    // and any in-flight serial poll() wake on it at once.
    let bus = Arc::new(BusController::new(
        serial.clone(),
        baud,
        Some(stop_pipe.read_fd()),
    ));

    eprintln!(
        "k2busd {VERSION}: listening on {} (serial {} @ {}, lazy open)",
        socket.display(),
        serial,
        baud
    );

    let res = serve_with_cpu_pin(
        listener,
        socket,
        bus,
        stop_pipe.read_fd(),
        stop_arc,
        verbose,
        Some(0),
    );

    STOP_PIPE_WR.store(-1, Ordering::SeqCst);
    eprintln!("k2busd: shutting down");
    res.map_err(|e| e.to_string())
}

fn run_ctl(args: &[String]) -> Result<(), String> {
    let mut socket = PathBuf::from(DEFAULT_SOCKET_PATH);
    let mut positional: Vec<String> = Vec::new();
    let mut read_len: usize = 64;
    let mut timeout_ms: u64 = 200;
    let mut mode = CheckMode::Strict;
    let mut retry: Option<bool> = None;
    let mut force = false;
    let mut ttl_ms: Option<u64> = None;
    let mut param_type: Option<ParamType> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--socket" => socket = PathBuf::from(next_arg(args, &mut i, "--socket")?),
            "--read-len" => {
                let s = next_arg(args, &mut i, "--read-len")?;
                read_len = s
                    .parse::<usize>()
                    .map_err(|_| format!("invalid --read-len {s:?}"))?;
            }
            "--timeout-ms" => {
                let s = next_arg(args, &mut i, "--timeout-ms")?;
                timeout_ms = s
                    .parse::<u64>()
                    .map_err(|_| format!("invalid --timeout-ms {s:?}"))?;
            }
            "--mode" => mode = parse_mode(next_arg(args, &mut i, "--mode")?)?,
            "--retry" => retry = Some(true),
            "--no-retry" => retry = Some(false),
            "--force" => force = true,
            "--ttl-ms" => {
                let s = next_arg(args, &mut i, "--ttl-ms")?;
                ttl_ms = Some(
                    s.parse::<u64>()
                        .map_err(|_| format!("invalid --ttl-ms {s:?}"))?,
                );
            }
            "--type" => {
                let s = next_arg(args, &mut i, "--type")?;
                param_type = Some(parse_param_type(s)?);
            }
            other if other.starts_with('-') => {
                return Err(format!("unknown ctl option {other:?}"));
            }
            other => positional.push(other.to_string()),
        }
        i += 1;
    }

    let sub = positional
        .first()
        .map(|s| s.as_str())
        .ok_or_else(|| {
            format!(
                "missing ctl subcommand (ping|stats|monitor|xfer|quiet|close|faults|temps|param)\n\n{}",
                usage()
            )
        })?;

    let resp = match sub {
        "ping" => ctl_ping(&socket)?,
        "stats" => ctl_stats(&socket)?,
        "monitor" => match positional.get(1) {
            None => ctl_monitor(&socket)?,
            Some(word) => {
                let enabled = parse_bool_word(word)?;
                ctl_configure_monitor(&socket, &serde_json::json!({"enabled": enabled}))?
            }
        },
        "close" => ctl_close(&socket)?,
        "quiet" => {
            let val = positional
                .get(1)
                .ok_or_else(|| "usage: k2busd ctl quiet <on|off> [--ttl-ms MS]".to_string())?;
            ctl_quiet(&socket, parse_bool_word(val)?, ttl_ms)?
        }
        "set-baud" => {
            let val = positional.get(1).ok_or_else(|| {
                "usage: k2busd ctl set-baud <230400|625000|1250000> [addr...] [--force]".to_string()
            })?;
            let baud = val
                .parse::<u32>()
                .map_err(|_| format!("invalid baud {val:?}"))?;
            let addrs: Vec<u8> = positional[2..]
                .iter()
                .map(|a| parse_addr(a))
                .collect::<Result<Vec<_>, _>>()?;
            ctl_set_baud(&socket, baud, force, &addrs)?
        }
        "faults" => {
            let addrs: Vec<u8> = if positional.len() > 1 {
                positional[1..]
                    .iter()
                    .map(|a| parse_addr(a))
                    .collect::<Result<Vec<_>, _>>()?
            } else {
                vec![0x81, 0x82, 0x83, 0x84]
            };
            ctl_faults(&socket, &addrs, timeout_ms, force)?
        }
        "err-detail" => {
            let addrs: Vec<u8> = if positional.len() > 1 {
                positional[1..]
                    .iter()
                    .map(|a| parse_addr(a))
                    .collect::<Result<Vec<_>, _>>()?
            } else {
                vec![0x81, 0x82, 0x83, 0x84]
            };
            ctl_err_detail(&socket, &addrs, timeout_ms, force)?
        }
        "temps" => {
            let addrs: Vec<u8> = if positional.len() > 1 {
                positional[1..]
                    .iter()
                    .map(|a| parse_addr(a))
                    .collect::<Result<Vec<_>, _>>()?
            } else {
                vec![0x81, 0x82, 0x83, 0x84]
            };
            ctl_temps(&socket, &addrs, timeout_ms, force)?
        }
        "param" => {
            let action = positional
                .get(1)
                .map(|s| s.as_str())
                .ok_or_else(|| {
                    "usage: k2busd ctl param <read|write> <motor|addr> <id> [value] [--type TYPE]"
                        .to_string()
                })?;
            let addr_str = positional
                .get(2)
                .ok_or_else(|| "missing motor address (e.g. x, y, z, z1, 0x81)".to_string())?;
            let id_str = positional
                .get(3)
                .ok_or_else(|| "missing parameter id (e.g. 70 or 0x46)".to_string())?;
            let addr = parse_addr(addr_str)?;
            let pid = parse_u8_id(id_str)?;
            let vtype = param_type.unwrap_or_else(|| default_param_type(pid));
            match action {
                "read" => ctl_param_read(&socket, addr, pid, vtype, timeout_ms, force)?,
                "write" => {
                    let val_str = positional.get(4).ok_or_else(|| {
                        "usage: k2busd ctl param write <motor|addr> <id> <val>".to_string()
                    })?;
                    ctl_param_write(&socket, addr, pid, val_str, vtype, timeout_ms, force)?
                }
                other => {
                    return Err(format!(
                        "unknown param action {other:?} (expected read or write)"
                    ))
                }
            }
        }
        "xfer" => {
            let addr_str = positional
                .get(1)
                .ok_or_else(|| "usage: k2busd ctl xfer <addr> <hex>".to_string())?;
            let hex_str = positional
                .get(2)
                .ok_or_else(|| "usage: k2busd ctl xfer <addr> <hex>".to_string())?;
            let addr = parse_addr(addr_str)?;
            ctl_xfer(
                &socket,
                &CtlXferArgs {
                    addr,
                    payload_hex: hex_str.clone(),
                    read_len,
                    timeout_ms,
                    mode,
                    retry,
                    force,
                },
            )?
        }
        other => return Err(format!("unknown ctl subcommand {other:?}")),
    };

    println!(
        "{}",
        serde_json::to_string(&resp).map_err(|e| e.to_string())?
    );

    if resp.get("ok").and_then(|v| v.as_bool()) == Some(true) {
        Ok(())
    } else {
        let msg = resp
            .get("error")
            .and_then(|v| v.as_str())
            .unwrap_or("request failed");
        Err(msg.to_string())
    }
}
