//! Newline-delimited JSON Unix stream socket server with self-pipe SIGTERM
//! wakeup and concurrent client handling.

use std::fs;
use std::io;
use std::os::fd::{AsRawFd, RawFd};
use std::os::unix::fs::{FileTypeExt, PermissionsExt};
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

use crate::bus::{BusController, BusErrors, CheckMode, SetBaudOutcome, XferParams, VERSION};
use crate::monitor::{
    run_monitor_loop, ConfigureMonitorAck, MonitorConfigPatch, MonitorSnapshot,
};
use crate::proto::{self, RejectReason};
use crate::serial::BusTransport;

pub const DEFAULT_SOCKET_PATH: &str = "/var/run/k2busd.sock";
const MAX_CLIENTS: usize = 32;
const MAX_LINE_BYTES: usize = 16 * 1024;
const CLIENT_STACK_BYTES: usize = 256 * 1024;

#[derive(Debug, Deserialize)]
#[serde(tag = "op", rename_all = "snake_case")]
pub enum Request {
    Ping,
    Stats,
    Close,
    SetQuiet {
        quiet: bool,
        #[serde(default)]
        ttl_ms: Option<u64>,
    },
    SetBaud {
        baud: u32,
        #[serde(default)]
        force: bool,
        #[serde(default)]
        verify_addrs: Vec<u8>,
    },
    ConfigureMonitor(MonitorConfigPatch),
    GetMonitor,
    Xfer {
        addr: u8,
        payload: String,
        #[serde(default = "default_read_len")]
        read_len: usize,
        #[serde(default = "default_timeout_ms")]
        timeout_ms: u64,
        #[serde(default)]
        mode: CheckMode,
        #[serde(default)]
        retry: Option<bool>,
        #[serde(default)]
        force: bool,
        #[serde(default)]
        background: bool,
    },
}

fn default_read_len() -> usize {
    64
}

fn default_timeout_ms() -> u64 {
    200
}

#[derive(Debug, Serialize, Deserialize)]
#[serde(untagged)]
pub enum Response {
    Monitor(MonitorSnapshot),
    ConfigureMonitor(ConfigureMonitorAck),
    SetBaud(SetBaudOutcome),
    Ping {
        ok: bool,
        version: String,
    },
    Close {
        ok: bool,
        serial_open: bool,
    },
    SetQuiet {
        ok: bool,
        quiet: bool,
        #[serde(skip_serializing_if = "Option::is_none")]
        remaining_ms: Option<u64>,
    },
    Stats {
        ok: bool,
        version: String,
        serial: String,
        baud: u32,
        fast_open_source_bus: bool,
        serial_open: bool,
        quiet: bool,
        quiet_remaining_ms: u64,
        tx_frames: u64,
        rx_frames: u64,
        quiet_suppressed: u64,
        bus_errors: BusErrors,
    },
    Xfer {
        ok: bool,
        frame: String,
        resp: String,
        rejects: Vec<RejectReason>,
        retried: bool,
        read_failed: bool,
    },
    Suppressed {
        ok: bool,
        error: String,
        quiet: bool,
        suppressed: bool,
        frame: String,
        resp: String,
        rejects: Vec<RejectReason>,
        retried: bool,
        read_failed: bool,
    },
    Error {
        ok: bool,
        error: String,
    },
}

impl Response {
    fn error(msg: impl Into<String>) -> Self {
        Response::Error {
            ok: false,
            error: msg.into(),
        }
    }
}

/// Non-blocking self-pipe for instant signal/shutdown wakeup inside `poll()`.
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

/// Bind a Unix stream socket, removing a stale socket file if no daemon is listening.
///
/// The parent directory is never created: on the K2 `/var/run` is tmpfs and
/// always exists, while a created `/run` would land on the persistent flash
/// overlay where a socket left by a crash would survive a reboot.
pub fn bind_unix_socket(path: &Path) -> io::Result<UnixListener> {
    match fs::symlink_metadata(path) {
        Ok(meta) => {
            if !meta.file_type().is_socket() {
                return Err(io::Error::new(
                    io::ErrorKind::AlreadyExists,
                    format!(
                        "{} exists and is not a Unix socket; refusing to overwrite",
                        path.display()
                    ),
                ));
            }
            if UnixStream::connect(path).is_ok() {
                return Err(io::Error::new(
                    io::ErrorKind::AddrInUse,
                    format!("another k2busd is already listening on {}", path.display()),
                ));
            }
            fs::remove_file(path)?;
        }
        Err(e) if e.kind() == io::ErrorKind::NotFound => {}
        Err(e) => return Err(e),
    }

    let listener = UnixListener::bind(path)?;
    listener.set_nonblocking(true)?;
    let _ = fs::set_permissions(path, fs::Permissions::from_mode(0o660));
    Ok(listener)
}

struct SocketGuard {
    path: PathBuf,
}

impl Drop for SocketGuard {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.path);
    }
}

struct ClientCounterGuard {
    counter: Arc<AtomicUsize>,
}

impl Drop for ClientCounterGuard {
    fn drop(&mut self) {
        self.counter.fetch_sub(1, Ordering::AcqRel);
    }
}

/// Serve incoming connections on `listener` until `stop_flag` or `stop_fd` triggers.
pub fn serve<T: BusTransport + Send + 'static>(
    listener: UnixListener,
    socket_path: PathBuf,
    bus: Arc<BusController<T>>,
    stop_fd: RawFd,
    stop_flag: Arc<AtomicBool>,
    verbose: bool,
) -> io::Result<()> {
    serve_with_cpu_pin(
        listener,
        socket_path,
        bus,
        stop_fd,
        stop_flag,
        verbose,
        None,
    )
}

/// Serve incoming connections on `listener` with optional explicit CPU affinity (`Some(0)` on K2OS)
/// and `SCHED_FIFO 40` real-time priority for `k2busd-mon` and client workers.
pub fn serve_with_cpu_pin<T: BusTransport + Send + 'static>(
    listener: UnixListener,
    socket_path: PathBuf,
    bus: Arc<BusController<T>>,
    stop_fd: RawFd,
    stop_flag: Arc<AtomicBool>,
    verbose: bool,
    pin_cpu: Option<usize>,
) -> io::Result<()> {
    if let Some(cpu) = pin_cpu {
        let _ = crate::serial::try_pin_current_thread_to_cpu(cpu);
    }
    let _sock_guard = SocketGuard { path: socket_path };
    let active_clients = Arc::new(AtomicUsize::new(0));
    let mut handles: Vec<thread::JoinHandle<()>> = Vec::new();
    let listen_fd = listener.as_raw_fd();

    let mon_bus = Arc::clone(&bus);
    let mon_stop = Arc::clone(&stop_flag);
    let monitor_handle = thread::Builder::new()
        .name("k2busd-mon".to_string())
        .stack_size(CLIENT_STACK_BYTES)
        .spawn(move || {
            if let Some(cpu) = pin_cpu {
                let _ = crate::serial::try_pin_current_thread_to_cpu(cpu);
            }
            let _ = crate::serial::try_set_current_thread_fifo(crate::serial::RS485_FIFO_PRIORITY);
            run_monitor_loop(mon_bus, mon_stop, verbose);
        })?;

    while !stop_flag.load(Ordering::Acquire) {
        let mut fds = [
            libc::pollfd {
                fd: listen_fd,
                events: libc::POLLIN,
                revents: 0,
            },
            libc::pollfd {
                fd: stop_fd,
                events: libc::POLLIN,
                revents: 0,
            },
        ];
        let rc = unsafe { libc::poll(fds.as_mut_ptr(), 2, -1) };
        if rc < 0 {
            let err = io::Error::last_os_error();
            if err.raw_os_error() == Some(libc::EINTR) {
                continue;
            }
            return Err(err);
        }
        if (fds[1].revents & libc::POLLIN) != 0 || stop_flag.load(Ordering::Acquire) {
            stop_flag.store(true, Ordering::SeqCst);
            break;
        }
        if (fds[0].revents & libc::POLLIN) != 0 {
            loop {
                match listener.accept() {
                    Ok((stream, _)) => {
                        // Reap completed handles opportunistically
                        handles.retain(|h| !h.is_finished());

                        let cur = active_clients.fetch_add(1, Ordering::AcqRel) + 1;
                        if cur > MAX_CLIENTS {
                            active_clients.fetch_sub(1, Ordering::AcqRel);
                            let _ = write_all_nb(
                                stream.as_raw_fd(),
                                b"{\"ok\":false,\"error\":\"too many clients\"}\n",
                                stop_fd,
                            );
                            continue;
                        }
                        let guard = ClientCounterGuard {
                            counter: Arc::clone(&active_clients),
                        };
                        let bus_cl = Arc::clone(&bus);
                        let stop_cl = Arc::clone(&stop_flag);
                        let spawn = thread::Builder::new()
                            .name("k2busd-cli".to_string())
                            .stack_size(CLIENT_STACK_BYTES)
                            .spawn(move || {
                                let _g = guard;
                                if let Some(cpu) = pin_cpu {
                                    let _ = crate::serial::try_pin_current_thread_to_cpu(cpu);
                                }
                                let _ = crate::serial::try_set_current_thread_fifo(
                                    crate::serial::RS485_FIFO_PRIORITY,
                                );
                                handle_client(stream, bus_cl, stop_fd, stop_cl, verbose);
                            });
                        match spawn {
                            Ok(h) => handles.push(h),
                            Err(e) => {
                                if verbose {
                                    eprintln!("k2busd: failed to spawn client thread: {e}");
                                }
                            }
                        }
                    }
                    Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                    Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                    Err(e) => {
                        if verbose {
                            eprintln!("k2busd: accept error: {e}");
                        }
                        break;
                    }
                }
            }
        }
    }

    stop_flag.store(true, Ordering::SeqCst);
    bus.notify_monitor();
    drop(listener);
    let _ = monitor_handle.join();
    for h in handles {
        let _ = h.join();
    }
    bus.close_serial();
    Ok(())
}

fn handle_client<T: BusTransport>(
    stream: UnixStream,
    bus: Arc<BusController<T>>,
    stop_fd: RawFd,
    stop_flag: Arc<AtomicBool>,
    verbose: bool,
) {
    if stream.set_nonblocking(true).is_err() {
        return;
    }
    let fd = stream.as_raw_fd();
    let mut rx = Vec::with_capacity(512);
    let mut tmp = [0u8; 1024];

    while !stop_flag.load(Ordering::Acquire) {
        let mut fds = [
            libc::pollfd {
                fd,
                events: libc::POLLIN,
                revents: 0,
            },
            libc::pollfd {
                fd: stop_fd,
                events: libc::POLLIN,
                revents: 0,
            },
        ];
        let rc = unsafe { libc::poll(fds.as_mut_ptr(), 2, -1) };
        if rc < 0 {
            if io::Error::last_os_error().raw_os_error() == Some(libc::EINTR) {
                continue;
            }
            break;
        }
        if (fds[1].revents & libc::POLLIN) != 0 || stop_flag.load(Ordering::Acquire) {
            stop_flag.store(true, Ordering::SeqCst);
            break;
        }
        if (fds[0].revents & libc::POLLIN) != 0 {
            let n = unsafe {
                libc::read(fd, tmp.as_mut_ptr() as *mut libc::c_void, tmp.len())
            };
            if n == 0 {
                break;
            }
            if n < 0 {
                let err = io::Error::last_os_error();
                let raw = err.raw_os_error().unwrap_or(0);
                if raw == libc::EINTR || raw == libc::EAGAIN || raw == libc::EWOULDBLOCK {
                    continue;
                }
                break;
            }
            rx.extend_from_slice(&tmp[..n as usize]);
            if rx.len() > MAX_LINE_BYTES && !rx.contains(&b'\n') {
                let resp = Response::error("request line exceeds limit");
                let _ = send_response(fd, &resp, stop_fd);
                break;
            }
            while let Some(pos) = rx.iter().position(|&b| b == b'\n') {
                let line: Vec<u8> = rx.drain(..=pos).collect();
                let trimmed = trim_ascii(&line);
                if trimmed.is_empty() {
                    continue;
                }
                let resp = dispatch_line(trimmed, &bus, verbose);
                if send_response(fd, &resp, stop_fd).is_err() {
                    return;
                }
            }
            continue;
        }
        if (fds[0].revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL)) != 0 {
            break;
        }
    }
}

fn trim_ascii(mut s: &[u8]) -> &[u8] {
    while let Some(&first) = s.first() {
        if first.is_ascii_whitespace() {
            s = &s[1..];
        } else {
            break;
        }
    }
    while let Some(&last) = s.last() {
        if last.is_ascii_whitespace() {
            s = &s[..s.len() - 1];
        } else {
            break;
        }
    }
    s
}

fn dispatch_line<T: BusTransport>(
    line: &[u8],
    bus: &BusController<T>,
    verbose: bool,
) -> Response {
    let req: Request = match serde_json::from_slice(line) {
        Ok(r) => r,
        Err(e) => return Response::error(format!("invalid request JSON: {e}")),
    };
    match req {
        Request::Ping => Response::Ping {
            ok: true,
            version: VERSION.to_string(),
        },
        Request::Close => {
            bus.close_serial();
            Response::Close {
                ok: true,
                serial_open: false,
            }
        }
        Request::SetQuiet { quiet, ttl_ms } => {
            let (active, remaining_ms) = bus.set_quiet(quiet, ttl_ms);
            if verbose {
                eprintln!(
                    "k2busd: set_quiet active={} remaining_ms={:?}",
                    active, remaining_ms
                );
            }
            Response::SetQuiet {
                ok: true,
                quiet: active,
                remaining_ms,
            }
        }
        Request::SetBaud {
            baud,
            force,
            verify_addrs,
        } => match bus.set_bus_baud(baud, &verify_addrs, force) {
            Ok(out) => {
                if verbose {
                    eprintln!("k2busd: {}", out.detail);
                }
                Response::SetBaud(out)
            }
            Err(e) => Response::error(e),
        },
        Request::ConfigureMonitor(patch) => match bus.configure_monitor(patch) {
            Ok(ack) => {
                if verbose {
                    eprintln!(
                        "k2busd: configure_monitor enabled={} motors={} fault_ms={} temp_ms={} cfs_ms={}",
                        ack.enabled,
                        ack.motors.len(),
                        ack.fault_interval_ms,
                        ack.temp_interval_ms,
                        ack.cfs_interval_ms
                    );
                }
                Response::ConfigureMonitor(ack)
            }
            Err(e) => Response::error(e),
        },
        Request::GetMonitor => Response::Monitor(bus.get_monitor()),
        Request::Stats => {
            let s = bus.stats();
            Response::Stats {
                ok: true,
                version: s.version,
                serial: s.serial,
                baud: s.baud,
                fast_open_source_bus: s.fast_open_source_bus,
                serial_open: s.serial_open,
                quiet: s.quiet,
                quiet_remaining_ms: s.quiet_remaining_ms,
                tx_frames: s.tx_frames,
                rx_frames: s.rx_frames,
                quiet_suppressed: s.quiet_suppressed,
                bus_errors: s.bus_errors,
            }
        }
        Request::Xfer {
            addr,
            payload,
            read_len,
            timeout_ms,
            mode,
            retry,
            force,
            background,
        } => {
            let payload_bytes = match proto::decode_hex(&payload) {
                Ok(b) => b,
                Err(e) => return Response::error(format!("invalid payload hex: {e}")),
            };
            let params = XferParams {
                addr,
                payload: payload_bytes,
                read_len,
                timeout_ms,
                mode,
                retry,
                force,
                background,
            };
            match bus.xfer(params) {
                Ok(out) if out.suppressed => Response::Suppressed {
                    ok: false,
                    error: "bus quiet".to_string(),
                    quiet: true,
                    suppressed: true,
                    frame: proto::encode_hex(&out.frame),
                    resp: String::new(),
                    rejects: Vec::new(),
                    retried: false,
                    read_failed: false,
                },
                Ok(out) => Response::Xfer {
                    ok: true,
                    frame: proto::encode_hex(&out.frame),
                    resp: proto::encode_hex(&out.resp),
                    rejects: out.rejects,
                    retried: out.retried,
                    read_failed: out.read_failed,
                },
                Err(e) => Response::error(e),
            }
        }
    }
}

fn send_response(fd: RawFd, resp: &Response, stop_fd: RawFd) -> io::Result<()> {
    let mut data = serde_json::to_vec(resp)
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
    data.push(b'\n');
    write_all_nb(fd, &data, stop_fd)
}

fn write_all_nb(fd: RawFd, data: &[u8], stop_fd: RawFd) -> io::Result<()> {
    let mut offset = 0usize;
    let deadline = Instant::now() + Duration::from_secs(5);
    while offset < data.len() {
        let n = unsafe {
            libc::write(
                fd,
                data[offset..].as_ptr() as *const libc::c_void,
                data.len() - offset,
            )
        };
        if n > 0 {
            offset += n as usize;
            continue;
        }
        if n == 0 {
            return Err(io::Error::new(io::ErrorKind::WriteZero, "socket write 0"));
        }
        let err = io::Error::last_os_error();
        let raw = err.raw_os_error().unwrap_or(0);
        if raw == libc::EINTR {
            continue;
        }
        if raw == libc::EAGAIN || raw == libc::EWOULDBLOCK {
            let now = Instant::now();
            if now >= deadline {
                return Err(io::Error::new(io::ErrorKind::TimedOut, "socket write timeout"));
            }
            let rem_ms = deadline
                .saturating_duration_since(now)
                .as_millis()
                .clamp(1, i32::MAX as u128) as libc::c_int;
            let mut fds = [
                libc::pollfd {
                    fd,
                    events: libc::POLLOUT,
                    revents: 0,
                },
                libc::pollfd {
                    fd: stop_fd,
                    events: libc::POLLIN,
                    revents: 0,
                },
            ];
            let rc = unsafe { libc::poll(fds.as_mut_ptr(), 2, rem_ms) };
            if rc < 0 {
                if io::Error::last_os_error().raw_os_error() == Some(libc::EINTR) {
                    continue;
                }
                return Err(io::Error::last_os_error());
            }
            if (fds[1].revents & libc::POLLIN) != 0 {
                return Err(io::Error::new(io::ErrorKind::Interrupted, "shutting down"));
            }
            if (fds[0].revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL)) != 0 {
                return Err(io::Error::new(io::ErrorKind::BrokenPipe, "client closed"));
            }
            continue;
        }
        return Err(err);
    }
    Ok(())
}
