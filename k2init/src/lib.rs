//! Pure-Rust static PID-1 service supervisor and control CLI (`k2init`).
//!
//! Provides 4 multi-call applets dispatched via `k2bin` (`argv[0]`):
//! - `k2init` / `s6-svscan`: PID-1 (and non-PID-1) service directory supervisor
//!   implementing the exact 35-byte `supervise/status` binary format and
//!   `supervise/control` FIFO protocol consumed by `k2raker` (`inotify` + zero-fork
//!   status reader), `s6-svc`, `s6-svstat`, and `systemctl`.
//! - `s6-svc`: sends supervision control bytes (`-u`, `-d`, `-r`, `-t`, `-k`, `-h`,
//!   `-a`, `-p`, `-c`, `-o`, `-x`) to `<service_dir>/supervise/control`.
//! - `s6-svstat`: zero-fork status query (`-o pid`, `-o up`, and human summary).
//! - `systemctl`: zero-fork `systemd_cli` compatibility shim (`--version`,
//!   `list-units`, `show`, `status`, `start`, `stop`, `restart`, `is-active`,
//!   `reboot`, `poweroff`, plus `$OKL_SHIM_STATE_DIR` and `$OKL_S6_SERVICE_DIR`).

use std::collections::BTreeMap;
use std::ffi::{CStr, CString, OsStr};
use std::fs::{self, File, OpenOptions};
use std::io::{Read, Write};
use std::os::fd::RawFd;
use std::os::unix::ffi::OsStrExt;
use std::os::unix::process::CommandExt;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

/// Size in bytes of `s6`'s binary `supervise/status` structure (`s6_svstatus_unpack`).
pub const S6_SVSTATUS_SIZE: usize = 35;

/// TAI64 epoch offset for Unix time `0` (`2^62 + 10` TAI leap seconds).
pub const TAI64_UNIX_OFFSET: u64 = 0x4000_0000_0000_000a;

const VERSION: &str = env!("CARGO_PKG_VERSION");

const DEFAULT_SHIM_SERVICES: &[&str] = &[
    "klipper",
    "moonraker",
    "klipper-k2busd",
    "webcamd",
    "KlipperScreen",
];

/// Default Linux cgroups v2 hierarchy root mounted by `/init`.
const DEFAULT_CGROUP_ROOT: &str = "/sys/fs/cgroup";
/// Default Linux hardware watchdog device (`CONFIG_SUNXI_WATCHDOG=y` on K2 Plus).
const DEFAULT_WATCHDOG_PATH: &str = "/dev/watchdog";
/// Linux `WDIOC_KEEPALIVE` (`_IOR('W', 5, int)`).
const WDIOC_KEEPALIVE: libc::c_ulong = 0x8004_5705;
/// Linux `WDIOC_SETTIMEOUT` (`_IOWR('W', 6, int)`).
const WDIOC_SETTIMEOUT: libc::c_ulong = 0xC004_5706;
/// Hardware watchdog timeout in seconds (`sunxi_wdt` max timeout is 16 s).
const WATCHDOG_TIMEOUT_SECS: libc::c_int = 16;
/// Pet the hardware watchdog at least every 4 s inside the PID-1 supervisor loop.
const WATCHDOG_PET_INTERVAL_MS: u64 = 4_000;
/// `pids.max` guardrail for auxiliary services (prevents fork leaks from starving `k2host`).
const AUX_SERVICE_PIDS_MAX: &str = "64";

/// Per-service cgroup v2 handle enabling leak-proof `cgroup.kill` teardown and `pids.max` caps.
struct ServiceCgroup {
    procs_cpath: CString,
    kill_path: PathBuf,
}

impl ServiceCgroup {
    fn create(root: &Path, service_name: &str) -> Option<Self> {
        if !root.join("cgroup.controllers").exists() {
            return None;
        }
        let sanitized: String = service_name
            .chars()
            .map(|c| {
                if c.is_ascii_alphanumeric() || matches!(c, '.' | '_' | '-') {
                    c
                } else {
                    '_'
                }
            })
            .collect();
        if sanitized.is_empty() {
            return None;
        }
        let dir = root.join(format!("k2-{sanitized}"));
        fs::create_dir_all(&dir).ok()?;

        // Cap auxiliary services at `AUX_SERVICE_PIDS_MAX` tasks while keeping `k2host` uncapped.
        if !matches!(service_name, "k2host" | "klipper" | "moonraker") {
            let _ = fs::write(dir.join("pids.max"), format!("{AUX_SERVICE_PIDS_MAX}\n"));
        }

        let procs_cpath = path_to_cstring(&dir.join("cgroup.procs"))?;
        let kill_path = dir.join("cgroup.kill");
        Some(Self {
            procs_cpath,
            kill_path,
        })
    }

    fn kill_tree(&self) -> bool {
        fs::write(&self.kill_path, b"1\n").is_ok()
    }
}

fn enable_cgroup_pids_controller(root: &Path) {
    if root.join("cgroup.controllers").exists() {
        let _ = fs::write(root.join("cgroup.subtree_control"), b"+pids\n");
    }
}

/// Optional Linux hardware watchdog (`/dev/watchdog`) keepalive handle for PID 1.
struct HardwareWatchdog {
    fd: RawFd,
    last_pet_ms: u64,
}

impl HardwareWatchdog {
    fn open(path: &Path, now_ms: u64) -> Option<Self> {
        let c_path = path_to_cstring(path)?;
        let fd = unsafe { libc::open(c_path.as_ptr(), libc::O_WRONLY | libc::O_CLOEXEC) };
        if fd < 0 {
            return None;
        }
        let mut timeout = WATCHDOG_TIMEOUT_SECS;
        unsafe {
            let _ = libc::ioctl(fd, WDIOC_SETTIMEOUT as _, &mut timeout as *mut libc::c_int);
        }
        let mut wdt = Self { fd, last_pet_ms: 0 };
        wdt.pet(now_ms);
        Some(wdt)
    }

    fn pet(&mut self, now_ms: u64) {
        let ok = unsafe { libc::ioctl(self.fd, WDIOC_KEEPALIVE as _, 0 as libc::c_int) == 0 };
        if !ok {
            let byte = b"1";
            unsafe {
                let _ = libc::write(self.fd, byte.as_ptr().cast::<libc::c_void>(), 1);
            }
        }
        self.last_pet_ms = now_ms;
    }

    fn maybe_pet(&mut self, now_ms: u64) {
        if now_ms.saturating_sub(self.last_pet_ms) >= WATCHDOG_PET_INTERVAL_MS {
            self.pet(now_ms);
        }
    }

    fn disarm_and_close(self) {
        let magic = b"V";
        unsafe {
            let _ = libc::write(self.fd, magic.as_ptr().cast::<libc::c_void>(), 1);
            libc::close(self.fd);
        }
    }
}

/// Linux `signalfd(2)` receiver replacing the legacy global self-pipe signal handler.
struct SignalFd {
    fd: RawFd,
    prev_mask: libc::sigset_t,
}

impl SignalFd {
    fn install() -> Option<Self> {
        unsafe {
            let mut mask: libc::sigset_t = std::mem::zeroed();
            let mut prev_mask: libc::sigset_t = std::mem::zeroed();
            libc::sigemptyset(&mut mask);
            for &sig in &[libc::SIGCHLD, libc::SIGTERM, libc::SIGINT, libc::SIGHUP] {
                libc::sigaddset(&mut mask, sig);
            }
            if libc::sigprocmask(libc::SIG_BLOCK, &mask, &mut prev_mask) != 0 {
                return None;
            }
            let fd = libc::signalfd(-1, &mask, libc::SFD_NONBLOCK | libc::SFD_CLOEXEC);
            if fd < 0 {
                let _ = libc::sigprocmask(libc::SIG_SETMASK, &prev_mask, std::ptr::null_mut());
                return None;
            }
            let _ = libc::signal(libc::SIGPIPE, libc::SIG_IGN);
            Some(Self { fd, prev_mask })
        }
    }

    /// Drain queued signals; returns `(got_hup, got_term_or_int)`.
    fn drain(&self) -> (bool, bool) {
        let mut got_hup = false;
        let mut got_term = false;
        let mut info: libc::signalfd_siginfo = unsafe { std::mem::zeroed() };
        let sz = std::mem::size_of::<libc::signalfd_siginfo>();
        loop {
            let n = unsafe {
                libc::read(
                    self.fd,
                    (&mut info as *mut libc::signalfd_siginfo).cast::<libc::c_void>(),
                    sz,
                )
            };
            if n != sz as isize {
                break;
            }
            match info.ssi_signo as libc::c_int {
                libc::SIGHUP => got_hup = true,
                libc::SIGTERM | libc::SIGINT => got_term = true,
                _ => {}
            }
        }
        (got_hup, got_term)
    }
}

impl Drop for SignalFd {
    fn drop(&mut self) {
        unsafe {
            libc::close(self.fd);
            let _ = libc::sigprocmask(libc::SIG_SETMASK, &self.prev_mask, std::ptr::null_mut());
        }
    }
}

/// 12-byte TAI64N timestamp (`8`-byte big-endian TAI64 seconds + `4`-byte big-endian nanoseconds).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tai64N {
    pub secs: u64,
    pub nanos: u32,
}

impl Tai64N {
    pub fn now() -> Self {
        match SystemTime::now().duration_since(UNIX_EPOCH) {
            Ok(d) => Self {
                secs: TAI64_UNIX_OFFSET.wrapping_add(d.as_secs()),
                nanos: d.subsec_nanos(),
            },
            Err(_) => Self {
                secs: TAI64_UNIX_OFFSET,
                nanos: 0,
            },
        }
    }

    pub fn to_unix_secs(self) -> u64 {
        self.secs.saturating_sub(TAI64_UNIX_OFFSET)
    }

    pub fn encode_into(self, dst: &mut [u8]) {
        dst[0..8].copy_from_slice(&self.secs.to_be_bytes());
        dst[8..12].copy_from_slice(&self.nanos.to_be_bytes());
    }

    pub fn decode(src: &[u8]) -> Self {
        let secs = u64::from_be_bytes([
            src[0], src[1], src[2], src[3], src[4], src[5], src[6], src[7],
        ]);
        let nanos = u32::from_be_bytes([src[8], src[9], src[10], src[11]]);
        Self { secs, nanos }
    }
}

/// Unpacked representation of `s6`'s 35-byte `supervise/status` record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SvStatus {
    pub stamp: Tai64N,
    pub readystamp: Tai64N,
    pub pid: u64,
    pub wstat: u16,
    pub paused: bool,
    pub finishing: bool,
    pub want_up: bool,
    pub ready: bool,
}

impl SvStatus {
    pub fn is_up(&self) -> bool {
        self.pid != 0 && !self.finishing
    }

    pub fn pack(&self) -> [u8; S6_SVSTATUS_SIZE] {
        let mut buf = [0u8; S6_SVSTATUS_SIZE];
        self.stamp.encode_into(&mut buf[0..12]);
        self.readystamp.encode_into(&mut buf[12..24]);
        buf[24..32].copy_from_slice(&self.pid.to_be_bytes());
        buf[32..34].copy_from_slice(&self.wstat.to_be_bytes());
        let mut flags = 0u8;
        if self.paused {
            flags |= 0x01;
        }
        if self.finishing {
            flags |= 0x02;
        }
        if self.want_up {
            flags |= 0x04;
        }
        if self.ready {
            flags |= 0x08;
        }
        buf[34] = flags;
        buf
    }

    pub fn unpack(buf: &[u8]) -> Option<Self> {
        if buf.len() < S6_SVSTATUS_SIZE {
            return None;
        }
        let stamp = Tai64N::decode(&buf[0..12]);
        let readystamp = Tai64N::decode(&buf[12..24]);
        let pid = u64::from_be_bytes([
            buf[24], buf[25], buf[26], buf[27], buf[28], buf[29], buf[30], buf[31],
        ]);
        let wstat = u16::from_be_bytes([buf[32], buf[33]]);
        let flags = buf[34];
        Some(Self {
            stamp,
            readystamp,
            pid,
            wstat,
            paused: (flags & 0x01) != 0,
            finishing: (flags & 0x02) != 0,
            want_up: (flags & 0x04) != 0,
            ready: (flags & 0x08) != 0,
        })
    }
}

fn monotonic_ms() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    let rc = unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) };
    if rc != 0 || ts.tv_sec < 0 {
        return 0;
    }
    (ts.tv_sec as u64)
        .saturating_mul(1000)
        .saturating_add((ts.tv_nsec as u64) / 1_000_000)
}

fn now_unix_secs() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0)
}

fn path_to_cstring(path: &Path) -> Option<CString> {
    CString::new(path.as_os_str().as_bytes()).ok()
}

fn is_executable_file(path: &Path) -> bool {
    let Some(c_path) = path_to_cstring(path) else {
        return false;
    };
    let mut st: libc::stat = unsafe { std::mem::zeroed() };
    if unsafe { libc::stat(c_path.as_ptr(), &mut st) } != 0 {
        return false;
    }
    if (st.st_mode & libc::S_IFMT) != libc::S_IFREG {
        return false;
    }
    unsafe { libc::access(c_path.as_ptr(), libc::X_OK) == 0 }
}

fn ensure_fifo(path: &Path, mode: libc::mode_t) -> Result<(), String> {
    let c_path = path_to_cstring(path).ok_or_else(|| format!("invalid path: {}", path.display()))?;
    let mut st: libc::stat = unsafe { std::mem::zeroed() };
    if unsafe { libc::lstat(c_path.as_ptr(), &mut st) } == 0 {
        if (st.st_mode & libc::S_IFMT) == libc::S_IFIFO {
            return Ok(());
        }
        let _ = fs::remove_file(path);
    }
    if unsafe { libc::mkfifo(c_path.as_ptr(), mode) } != 0 {
        let err = std::io::Error::last_os_error();
        if err.kind() != std::io::ErrorKind::AlreadyExists {
            return Err(format!("mkfifo({}): {err}", path.display()));
        }
    }
    Ok(())
}

/// Atomically write the 35-byte `supervise/status` file via `status.new` + `rename`,
/// immediately waking any Linux `inotify` watchers (`IN_CLOSE_WRITE | IN_MOVED_TO`).
pub fn write_svstatus_atomic(svc_dir: &Path, status: &SvStatus) -> Result<(), String> {
    let sup_dir = svc_dir.join("supervise");
    fs::create_dir_all(&sup_dir)
        .map_err(|e| format!("mkdir {}: {e}", sup_dir.display()))?;
    let tmp_path = sup_dir.join("status.new");
    let dst_path = sup_dir.join("status");
    let c_tmp = path_to_cstring(&tmp_path).ok_or_else(|| "invalid status.new path".to_string())?;
    let c_dst = path_to_cstring(&dst_path).ok_or_else(|| "invalid status path".to_string())?;

    let fd = unsafe {
        libc::open(
            c_tmp.as_ptr(),
            libc::O_WRONLY | libc::O_CREAT | libc::O_TRUNC | libc::O_CLOEXEC,
            0o644,
        )
    };
    if fd < 0 {
        return Err(format!(
            "open({}): {}",
            tmp_path.display(),
            std::io::Error::last_os_error()
        ));
    }
    let packed = status.pack();
    let mut written = 0usize;
    while written < S6_SVSTATUS_SIZE {
        let rc = unsafe {
            libc::write(
                fd,
                packed[written..].as_ptr().cast::<libc::c_void>(),
                S6_SVSTATUS_SIZE - written,
            )
        };
        if rc < 0 {
            let err = std::io::Error::last_os_error();
            if err.kind() == std::io::ErrorKind::Interrupted {
                continue;
            }
            unsafe {
                libc::close(fd);
            }
            return Err(format!("write({}): {err}", tmp_path.display()));
        }
        written += rc as usize;
    }
    unsafe {
        libc::close(fd);
    }
    if unsafe { libc::rename(c_tmp.as_ptr(), c_dst.as_ptr()) } != 0 {
        return Err(format!(
            "rename({} -> {}): {}",
            tmp_path.display(),
            dst_path.display(),
            std::io::Error::last_os_error()
        ));
    }
    Ok(())
}

/// Read `<svc_dir>/supervise/status` ONLY if a live supervisor holds the read end of
/// `<svc_dir>/supervise/control` (`O_WRONLY | O_NONBLOCK` succeeds without `ENXIO`).
pub fn read_live_svstatus(svc_dir: &Path) -> Option<SvStatus> {
    let ctl_path = svc_dir.join("supervise/control");
    let c_ctl = path_to_cstring(&ctl_path)?;
    let ctl_fd = unsafe {
        libc::open(
            c_ctl.as_ptr(),
            libc::O_WRONLY | libc::O_NONBLOCK | libc::O_CLOEXEC,
        )
    };
    if ctl_fd < 0 {
        return None;
    }
    unsafe {
        libc::close(ctl_fd);
    }

    let status_path = svc_dir.join("supervise/status");
    let c_status = path_to_cstring(&status_path)?;
    let fd = unsafe { libc::open(c_status.as_ptr(), libc::O_RDONLY | libc::O_CLOEXEC) };
    if fd < 0 {
        return None;
    }
    let mut buf = [0u8; S6_SVSTATUS_SIZE];
    let mut got = 0usize;
    while got < S6_SVSTATUS_SIZE {
        let r = unsafe {
            libc::read(
                fd,
                buf[got..].as_mut_ptr().cast::<libc::c_void>(),
                S6_SVSTATUS_SIZE - got,
            )
        };
        if r < 0 {
            let err = std::io::Error::last_os_error();
            if err.kind() == std::io::ErrorKind::Interrupted {
                continue;
            }
            unsafe {
                libc::close(fd);
            }
            return None;
        }
        if r == 0 {
            break;
        }
        got += r as usize;
    }
    unsafe {
        libc::close(fd);
    }
    if got < S6_SVSTATUS_SIZE {
        return None;
    }
    SvStatus::unpack(&buf)
}

/// Send one or more `s6-svc` command bytes (`u`, `d`, `r`, `t`, `k`, `h`, `a`, `p`, `c`, `o`, `x`)
/// to `<svc_dir>/supervise/control`.
pub fn s6_svc_send(svc_dir: &Path, cmds: &[u8]) -> Result<(), String> {
    if cmds.is_empty() {
        return Ok(());
    }
    let ctl_path = svc_dir.join("supervise/control");
    let c_ctl = path_to_cstring(&ctl_path)
        .ok_or_else(|| format!("invalid control path: {}", ctl_path.display()))?;
    let fd = unsafe {
        libc::open(
            c_ctl.as_ptr(),
            libc::O_WRONLY | libc::O_NONBLOCK | libc::O_CLOEXEC,
        )
    };
    if fd < 0 {
        return Err(format!(
            "unable to control {}: {}",
            svc_dir.display(),
            std::io::Error::last_os_error()
        ));
    }
    let mut off = 0usize;
    while off < cmds.len() {
        let rc = unsafe {
            libc::write(
                fd,
                cmds[off..].as_ptr().cast::<libc::c_void>(),
                cmds.len() - off,
            )
        };
        if rc < 0 {
            let err = std::io::Error::last_os_error();
            if err.kind() == std::io::ErrorKind::Interrupted {
                continue;
            }
            unsafe {
                libc::close(fd);
            }
            return Err(format!("write({}): {err}", ctl_path.display()));
        }
        off += rc as usize;
    }
    unsafe {
        libc::close(fd);
    }
    Ok(())
}

struct ManagedService {
    dir: PathBuf,
    ctl_rfd: RawFd,
    ctl_wfd: RawFd,
    status: SvStatus,
    next_start_ms: Option<u64>,
    kill_deadline_ms: Option<u64>,
    restart_pending: bool,
    once_mode: bool,
    exit_when_down: bool,
    cgroup: Option<ServiceCgroup>,
}

impl ManagedService {
    #[allow(dead_code)]
    fn open(dir: PathBuf, now_ms: u64) -> Result<Self, String> {
        Self::open_with_cgroup(dir, now_ms, None)
    }

    fn open_with_cgroup(
        dir: PathBuf,
        now_ms: u64,
        cgroup_root: Option<&Path>,
    ) -> Result<Self, String> {
        let sup_dir = dir.join("supervise");
        fs::create_dir_all(&sup_dir)
            .map_err(|e| format!("mkdir {}: {e}", sup_dir.display()))?;
        let ctl_path = sup_dir.join("control");
        ensure_fifo(&ctl_path, 0o600)?;
        let c_ctl = path_to_cstring(&ctl_path)
            .ok_or_else(|| format!("invalid path: {}", ctl_path.display()))?;

        // Open non-blocking reader first, then keep a dummy non-blocking writer fd open
        // so `poll(POLLIN)` never sees sticky `POLLHUP` after an `s6-svc` writer closes,
        // while closing `ctl_rfd` + `ctl_wfd` on supervisor exit immediately causes
        // external `open(O_WRONLY | O_NONBLOCK)` to fail with `ENXIO`.
        let ctl_rfd = unsafe {
            libc::open(
                c_ctl.as_ptr(),
                libc::O_RDONLY | libc::O_NONBLOCK | libc::O_CLOEXEC,
            )
        };
        if ctl_rfd < 0 {
            return Err(format!(
                "open({} O_RDONLY): {}",
                ctl_path.display(),
                std::io::Error::last_os_error()
            ));
        }
        let ctl_wfd = unsafe {
            libc::open(
                c_ctl.as_ptr(),
                libc::O_WRONLY | libc::O_NONBLOCK | libc::O_CLOEXEC,
            )
        };
        if ctl_wfd < 0 {
            let err = std::io::Error::last_os_error();
            unsafe {
                libc::close(ctl_rfd);
            }
            return Err(format!("open({} O_WRONLY): {err}", ctl_path.display()));
        }

        let cgroup = cgroup_root.and_then(|cg_root| {
            let svc_name = dir.file_name().and_then(|n| n.to_str())?;
            ServiceCgroup::create(cg_root, svc_name)
        });

        let want_up = !dir.join("down").exists();
        let now_tai = Tai64N::now();
        let status = SvStatus {
            stamp: now_tai,
            readystamp: now_tai,
            pid: 0,
            wstat: 0,
            paused: false,
            finishing: false,
            want_up,
            ready: false,
        };
        write_svstatus_atomic(&dir, &status)?;
        Ok(Self {
            dir,
            ctl_rfd,
            ctl_wfd,
            status,
            next_start_ms: if want_up { Some(now_ms) } else { None },
            kill_deadline_ms: None,
            restart_pending: false,
            once_mode: false,
            exit_when_down: false,
            cgroup,
        })
    }

    fn signal_service(&self, sig: libc::c_int) {
        let pid = self.status.pid as libc::pid_t;
        if pid > 0 {
            unsafe {
                // Signal the service's session/process-group first, then the leader PID.
                if libc::kill(-pid, sig) != 0 {
                    let _ = libc::kill(pid, sig);
                }
            }
        }
    }

    fn kill_service_hard(&self) {
        if let Some(ref cg) = self.cgroup {
            let _ = cg.kill_tree();
        }
        self.signal_service(libc::SIGKILL);
    }

    fn spawn_if_due(&mut self, now_ms: u64) {
        if self.status.pid != 0 || !self.status.want_up {
            return;
        }
        let Some(due_ms) = self.next_start_ms else {
            return;
        };
        if now_ms < due_ms {
            return;
        }
        let run_path = self.dir.join("run");
        if !is_executable_file(&run_path) {
            self.next_start_ms = Some(now_ms.saturating_add(2000));
            return;
        }

        let cg_procs = self.cgroup.as_ref().map(|cg| cg.procs_cpath.clone());
        let mut cmd = Command::new(&run_path);
        cmd.current_dir(&self.dir)
            .stdin(Stdio::null())
            .stdout(Stdio::inherit())
            .stderr(Stdio::inherit());
        unsafe {
            cmd.pre_exec(move || {
                let mut empty: libc::sigset_t = std::mem::zeroed();
                libc::sigemptyset(&mut empty);
                libc::sigprocmask(libc::SIG_SETMASK, &empty, std::ptr::null_mut());
                for &sig in &[
                    libc::SIGTERM,
                    libc::SIGINT,
                    libc::SIGHUP,
                    libc::SIGCHLD,
                    libc::SIGPIPE,
                    libc::SIGALRM,
                    libc::SIGQUIT,
                    libc::SIGUSR1,
                    libc::SIGUSR2,
                ] {
                    libc::signal(sig, libc::SIG_DFL);
                }
                let _ = libc::setsid();
                // Enroll child atomically into its cgroup v2 directory before `execve`
                // (async-signal-safe `open`/`write`/`close` on pre-built `CString`).
                if let Some(ref c_procs) = cg_procs {
                    let fd = libc::open(c_procs.as_ptr(), libc::O_WRONLY | libc::O_CLOEXEC);
                    if fd >= 0 {
                        let self_pid = b"0";
                        let _ = libc::write(fd, self_pid.as_ptr().cast::<libc::c_void>(), 1);
                        libc::close(fd);
                    }
                }
                Ok(())
            });
        }

        match cmd.spawn() {
            Ok(child) => {
                let pid = child.id() as u64;
                std::mem::forget(child);
                let now_tai = Tai64N::now();
                self.status.pid = pid;
                self.status.stamp = now_tai;
                self.status.readystamp = now_tai;
                self.status.paused = false;
                self.status.finishing = false;
                self.status.ready = true;
                if self.once_mode {
                    self.once_mode = false;
                    self.status.want_up = false;
                }
                self.next_start_ms = None;
                self.kill_deadline_ms = None;
                let _ = write_svstatus_atomic(&self.dir, &self.status);
            }
            Err(e) => {
                eprintln!("k2init: failed to spawn {}: {e}", run_path.display());
                self.next_start_ms = Some(now_ms.saturating_add(1000));
            }
        }
    }

    fn handle_control_byte(&mut self, cmd: u8, now_ms: u64) {
        match cmd {
            b'u' => {
                self.once_mode = false;
                self.status.want_up = true;
                if self.status.pid == 0 {
                    self.next_start_ms = Some(now_ms);
                }
                let _ = write_svstatus_atomic(&self.dir, &self.status);
            }
            b'o' => {
                if self.status.pid == 0 {
                    self.once_mode = true;
                    self.status.want_up = true;
                    self.next_start_ms = Some(now_ms);
                } else {
                    self.status.want_up = false;
                }
                let _ = write_svstatus_atomic(&self.dir, &self.status);
            }
            b'd' => {
                self.once_mode = false;
                self.restart_pending = false;
                self.status.want_up = false;
                self.next_start_ms = None;
                if self.status.pid != 0 {
                    self.status.paused = false;
                    self.signal_service(libc::SIGTERM);
                    self.signal_service(libc::SIGCONT);
                    self.kill_deadline_ms = Some(now_ms.saturating_add(3000));
                }
                let _ = write_svstatus_atomic(&self.dir, &self.status);
            }
            b'r' => {
                self.once_mode = false;
                self.status.want_up = true;
                if self.status.pid != 0 {
                    self.restart_pending = true;
                    self.status.paused = false;
                    self.signal_service(libc::SIGTERM);
                    self.signal_service(libc::SIGCONT);
                    self.kill_deadline_ms = Some(now_ms.saturating_add(3000));
                } else {
                    self.next_start_ms = Some(now_ms);
                }
                let _ = write_svstatus_atomic(&self.dir, &self.status);
            }
            b't' => self.signal_service(libc::SIGTERM),
            b'k' => {
                self.kill_service_hard();
                self.kill_deadline_ms = None;
            }
            b'h' => self.signal_service(libc::SIGHUP),
            b'a' => self.signal_service(libc::SIGALRM),
            b'p' => {
                if self.status.pid != 0 {
                    self.signal_service(libc::SIGSTOP);
                    self.status.paused = true;
                    let _ = write_svstatus_atomic(&self.dir, &self.status);
                }
            }
            b'c' => {
                if self.status.pid != 0 {
                    self.signal_service(libc::SIGCONT);
                    self.status.paused = false;
                    let _ = write_svstatus_atomic(&self.dir, &self.status);
                }
            }
            b'x' => {
                self.exit_when_down = true;
            }
            _ => {}
        }
    }

    fn drain_control(&mut self, now_ms: u64) {
        let mut buf = [0u8; 64];
        loop {
            let n = unsafe {
                libc::read(
                    self.ctl_rfd,
                    buf.as_mut_ptr().cast::<libc::c_void>(),
                    buf.len(),
                )
            };
            if n <= 0 {
                break;
            }
            for &b in &buf[..(n as usize)] {
                self.handle_control_byte(b, now_ms);
            }
        }
    }

    fn on_reaped(&mut self, wstat: libc::c_int, now_ms: u64) {
        let now_tai = Tai64N::now();
        self.status.pid = 0;
        self.status.wstat = (wstat & 0xffff) as u16;
        self.status.stamp = now_tai;
        self.status.readystamp = now_tai;
        self.status.paused = false;
        self.status.finishing = false;
        self.status.ready = false;
        self.kill_deadline_ms = None;
        if self.restart_pending {
            self.restart_pending = false;
            if self.status.want_up {
                self.next_start_ms = Some(now_ms);
            }
        } else if self.status.want_up {
            self.next_start_ms = Some(now_ms.saturating_add(1000));
        } else {
            self.next_start_ms = None;
            // Sweep any lingering grandchildren (e.g. detached helpers) when stopped.
            if let Some(ref cg) = self.cgroup {
                let _ = cg.kill_tree();
            }
        }
        let _ = write_svstatus_atomic(&self.dir, &self.status);
    }

    fn check_kill_timeout(&mut self, now_ms: u64) {
        if self.status.pid != 0 {
            if let Some(dl) = self.kill_deadline_ms {
                if now_ms >= dl {
                    self.kill_service_hard();
                    self.kill_deadline_ms = None;
                }
            }
        }
    }
}

impl Drop for ManagedService {
    fn drop(&mut self) {
        unsafe {
            if self.ctl_wfd >= 0 {
                libc::close(self.ctl_wfd);
            }
            if self.ctl_rfd >= 0 {
                libc::close(self.ctl_rfd);
            }
        }
    }
}

fn scan_service_dir(
    root: &Path,
    services: &mut BTreeMap<String, ManagedService>,
    now_ms: u64,
    cgroup_root: Option<&Path>,
) {
    let Ok(entries) = fs::read_dir(root) else {
        return;
    };
    for entry in entries.flatten() {
        let name_os = entry.file_name();
        let Some(name) = name_os.to_str() else {
            continue;
        };
        if name.is_empty() || name.starts_with('.') {
            continue;
        }
        if services.contains_key(name) {
            continue;
        }
        // Skip symlinked service aliases (`klipper -> k2host`, `moonraker -> k2host`) via `lstat`
        // so `s6-svscan` supervises only the canonical service directory once while `s6-svstat`
        // and `s6-svc` work transparently through the alias symlinks.
        if !entry.file_type().map(|ft| ft.is_dir()).unwrap_or(false) {
            continue;
        }
        let path = entry.path();
        if !path.is_dir() || !is_executable_file(&path.join("run")) {
            continue;
        }
        match ManagedService::open_with_cgroup(path, now_ms, cgroup_root) {
            Ok(svc) => {
                services.insert(name.to_string(), svc);
            }
            Err(e) => {
                eprintln!("k2init: failed to supervise {name}: {e}");
            }
        }
    }
}

/// Core supervisor loop (`s6-svscan` / `k2init`).
/// When `install_signals` is `true` (production daemon / PID 1), uses Linux `signalfd(2)`,
/// optional `/sys/fs/cgroup` service isolation (`cgroup.kill` + `pids.max`), optional
/// `/dev/watchdog` hardware keepalive, and `waitpid(-1, ..., WNOHANG)` to reap all
/// supervised children AND orphaned grandchildren reparented to PID 1.
/// When `install_signals` is `false` (in-process multi-threaded unit tests), polls
/// tracked child PIDs directly without modifying process-wide signal masks.
pub fn run_svscan_loop(
    service_root: &Path,
    stop_flag: &AtomicBool,
    install_signals: bool,
) -> i32 {
    if let Err(e) = fs::create_dir_all(service_root) {
        eprintln!("k2init: cannot create {}: {e}", service_root.display());
        return 1;
    }

    let is_pid1 = unsafe { libc::getpid() == 1 };
    let sig_fd = if install_signals {
        SignalFd::install()
    } else {
        None
    };

    let cgroup_root = if is_pid1 {
        let root = Path::new(DEFAULT_CGROUP_ROOT);
        enable_cgroup_pids_controller(root);
        Some(root)
    } else {
        None
    };

    let mut watchdog = if is_pid1 {
        HardwareWatchdog::open(Path::new(DEFAULT_WATCHDOG_PATH), monotonic_ms())
    } else {
        None
    };

    // Optional `.s6-svscan/control` FIFO for `s6-svscanctl` compatibility (`a`=rescan, `t`=term).
    let svscan_dir = service_root.join(".s6-svscan");
    let _ = fs::create_dir_all(&svscan_dir);
    let svscan_ctl_path = svscan_dir.join("control");
    let mut svscan_rfd: RawFd = -1;
    let mut svscan_wfd: RawFd = -1;
    if ensure_fifo(&svscan_ctl_path, 0o600).is_ok() {
        if let Some(c_ctl) = path_to_cstring(&svscan_ctl_path) {
            svscan_rfd = unsafe {
                libc::open(
                    c_ctl.as_ptr(),
                    libc::O_RDONLY | libc::O_NONBLOCK | libc::O_CLOEXEC,
                )
            };
            if svscan_rfd >= 0 {
                svscan_wfd = unsafe {
                    libc::open(
                        c_ctl.as_ptr(),
                        libc::O_WRONLY | libc::O_NONBLOCK | libc::O_CLOEXEC,
                    )
                };
            }
        }
    }

    let mut services: BTreeMap<String, ManagedService> = BTreeMap::new();
    let mut last_scan_ms = monotonic_ms();
    scan_service_dir(service_root, &mut services, last_scan_ms, cgroup_root);

    let mut pollfds: Vec<libc::pollfd> = Vec::with_capacity(32);

    loop {
        let now_ms = monotonic_ms();
        if let Some(ref mut wdt) = watchdog {
            wdt.maybe_pet(now_ms);
        }

        // 1. Drain all control FIFOs BEFORE reaping children so `s6-svc -d . && exit 0`
        //    inside a one-shot service script never schedules a spurious 1s respawn!
        for svc in services.values_mut() {
            svc.drain_control(now_ms);
        }

        if svscan_rfd >= 0 {
            let mut sbuf = [0u8; 32];
            loop {
                let n = unsafe {
                    libc::read(
                        svscan_rfd,
                        sbuf.as_mut_ptr().cast::<libc::c_void>(),
                        sbuf.len(),
                    )
                };
                if n <= 0 {
                    break;
                }
                for &b in &sbuf[..(n as usize)] {
                    match b {
                        b'a' | b'n' => {
                            scan_service_dir(service_root, &mut services, now_ms, cgroup_root);
                            last_scan_ms = now_ms;
                        }
                        b't' | b'q' if !is_pid1 => {
                            stop_flag.store(true, Ordering::Relaxed);
                        }
                        _ => {}
                    }
                }
            }
        }

        if let Some(ref sfd) = sig_fd {
            let (got_hup, got_term) = sfd.drain();
            if got_hup {
                scan_service_dir(service_root, &mut services, now_ms, cgroup_root);
                last_scan_ms = now_ms;
            }
            if got_term && !is_pid1 {
                stop_flag.store(true, Ordering::Relaxed);
            }
        }

        // 2. Reap exited children (and all reparented zombies when `install_signals` / PID 1).
        if install_signals {
            loop {
                let mut wstat: libc::c_int = 0;
                let pid = unsafe { libc::waitpid(-1, &mut wstat, libc::WNOHANG) };
                if pid <= 0 {
                    break;
                }
                let pid_u64 = pid as u64;
                for svc in services.values_mut() {
                    if svc.status.pid == pid_u64 {
                        svc.on_reaped(wstat, now_ms);
                        break;
                    }
                }
            }
        } else {
            for svc in services.values_mut() {
                if svc.status.pid != 0 {
                    let mut wstat: libc::c_int = 0;
                    let pid = unsafe {
                        libc::waitpid(svc.status.pid as libc::pid_t, &mut wstat, libc::WNOHANG)
                    };
                    if pid > 0 {
                        svc.on_reaped(wstat, now_ms);
                    }
                }
            }
        }

        // Re-drain control FIFOs in case a child wrote `d` right before exiting.
        for svc in services.values_mut() {
            svc.drain_control(now_ms);
        }

        if stop_flag.load(Ordering::Relaxed) && !is_pid1 {
            break;
        }

        // 3. Drop services flagged with `-x` once down, periodic 2s directory rescan,
        //    enforce 3s SIGKILL deadlines, and spawn any due services.
        services.retain(|_, svc| !(svc.exit_when_down && svc.status.pid == 0));

        if now_ms.saturating_sub(last_scan_ms) >= 2000 {
            scan_service_dir(service_root, &mut services, now_ms, cgroup_root);
            last_scan_ms = now_ms;
        }

        for svc in services.values_mut() {
            svc.check_kill_timeout(now_ms);
            svc.spawn_if_due(now_ms);
        }

        // 4. Compute exact sleep timeout until next due event (respawn, kill deadline, or 2s rescan).
        let after_ms = monotonic_ms();
        let mut timeout_ms: u64 = if install_signals { 2000 } else { 40 };
        let next_scan_wait = 2000u64.saturating_sub(after_ms.saturating_sub(last_scan_ms));
        timeout_ms = timeout_ms.min(next_scan_wait.max(10));

        for svc in services.values() {
            if svc.status.pid == 0 && svc.status.want_up {
                if let Some(due) = svc.next_start_ms {
                    let wait = due.saturating_sub(after_ms);
                    timeout_ms = timeout_ms.min(wait);
                }
            }
            if svc.status.pid != 0 {
                if let Some(dl) = svc.kill_deadline_ms {
                    let wait = dl.saturating_sub(after_ms);
                    timeout_ms = timeout_ms.min(wait);
                }
            }
        }

        pollfds.clear();
        if let Some(ref sfd) = sig_fd {
            pollfds.push(libc::pollfd {
                fd: sfd.fd,
                events: libc::POLLIN,
                revents: 0,
            });
        }
        if svscan_rfd >= 0 {
            pollfds.push(libc::pollfd {
                fd: svscan_rfd,
                events: libc::POLLIN,
                revents: 0,
            });
        }
        for svc in services.values() {
            pollfds.push(libc::pollfd {
                fd: svc.ctl_rfd,
                events: libc::POLLIN,
                revents: 0,
            });
        }

        let poll_ms = (timeout_ms.min(2000)) as libc::c_int;
        unsafe {
            let _ = libc::poll(pollfds.as_mut_ptr(), pollfds.len() as libc::nfds_t, poll_ms);
        }
    }

    // Graceful non-PID-1 shutdown: send SIGTERM + SIGCONT to all running children and reap.
    for svc in services.values_mut() {
        svc.status.want_up = false;
        if svc.status.pid != 0 {
            svc.signal_service(libc::SIGTERM);
            svc.signal_service(libc::SIGCONT);
        }
    }
    let shut_deadline = monotonic_ms().saturating_add(1500);
    while services.values().any(|s| s.status.pid != 0) && monotonic_ms() < shut_deadline {
        for svc in services.values_mut() {
            if svc.status.pid != 0 {
                let mut wstat: libc::c_int = 0;
                let pid = unsafe {
                    libc::waitpid(svc.status.pid as libc::pid_t, &mut wstat, libc::WNOHANG)
                };
                if pid > 0 {
                    svc.on_reaped(wstat, monotonic_ms());
                }
            }
        }
        if services.values().any(|s| s.status.pid != 0) {
            std::thread::sleep(Duration::from_millis(15));
        }
    }
    for svc in services.values_mut() {
        if svc.status.pid != 0 {
            svc.kill_service_hard();
            let mut wstat: libc::c_int = 0;
            unsafe {
                let _ = libc::waitpid(svc.status.pid as libc::pid_t, &mut wstat, 0);
            }
            svc.on_reaped(wstat, monotonic_ms());
        }
    }

    if let Some(wdt) = watchdog {
        wdt.disarm_and_close();
    }
    drop(sig_fd);
    unsafe {
        if svscan_wfd >= 0 {
            libc::close(svscan_wfd);
        }
        if svscan_rfd >= 0 {
            libc::close(svscan_rfd);
        }
    }
    0
}

fn cmd_svscan(args: &[String]) -> i32 {
    let mut service_dir = PathBuf::from("/run/service");
    let mut i = 1usize;
    while i < args.len() {
        let a = args[i].as_str();
        match a {
            "-V" | "--version" => {
                println!("k2init {VERSION} (s6-svscan)");
                return 0;
            }
            "-h" | "--help" => {
                println!("usage: s6-svscan [options] [service_dir]");
                return 0;
            }
            "-t" | "-S" | "-s" | "-c" | "-C" => {
                // Ignore optional s6-svscan numeric/flag arguments that take a parameter if `-t` / `-c`.
                if (a == "-t" || a == "-c") && i + 1 < args.len() {
                    i += 1;
                }
            }
            opt if opt.starts_with('-') => {}
            dir => {
                service_dir = PathBuf::from(dir);
            }
        }
        i += 1;
    }
    let stop = AtomicBool::new(false);
    run_svscan_loop(&service_dir, &stop, true)
}

fn cmd_s6_svc(args: &[String]) -> i32 {
    let mut cmds: Vec<u8> = Vec::new();
    let mut target_dir: Option<&str> = None;
    let mut i = 1usize;
    while i < args.len() {
        let a = args[i].as_str();
        if a == "-V" || a == "--version" {
            println!("k2init {VERSION} (s6-svc)");
            return 0;
        }
        if a == "-h" || a == "--help" {
            println!("usage: s6-svc [-udrtkhapcox] <service_dir>");
            return 0;
        }
        if a == "--" {
            if i + 1 < args.len() {
                target_dir = Some(args[i + 1].as_str());
            }
            break;
        }
        if let Some(flags) = a.strip_prefix('-') {
            if flags.is_empty() {
                eprintln!("s6-svc: invalid empty option");
                return 100;
            }
            let mut chars = flags.chars();
            while let Some(ch) = chars.next() {
                match ch {
                    'u' | 'd' | 'r' | 't' | 'k' | 'h' | 'a' | 'p' | 'c' | 'o' | 'x' => {
                        cmds.push(ch as u8);
                    }
                    'T' => {
                        // `-T <timeout_ms>` optional s6-svc timeout flag: skip rest of token or next arg
                        let rest: String = chars.collect();
                        if rest.is_empty() && i + 1 < args.len() {
                            i += 1;
                        }
                        break;
                    }
                    'w' => {
                        // `-wu` / `-wd` / `-wr` / `-wU` / `-wD` optional wait specifier in s6-svc
                        let _ = chars.next();
                    }
                    other => {
                        eprintln!("s6-svc: unsupported option -{other}");
                        return 100;
                    }
                }
            }
        } else {
            target_dir = Some(a);
        }
        i += 1;
    }

    let Some(dir) = target_dir else {
        eprintln!("usage: s6-svc [-udrtkhapcox] <service_dir>");
        return 100;
    };
    match s6_svc_send(Path::new(dir), &cmds) {
        Ok(()) => 0,
        Err(e) => {
            eprintln!("s6-svc: {e}");
            111
        }
    }
}

fn cmd_s6_svstat(args: &[String]) -> i32 {
    let mut fields: Option<String> = None;
    let mut target_dir: Option<&str> = None;
    let mut i = 1usize;
    while i < args.len() {
        let a = args[i].as_str();
        match a {
            "-V" | "--version" => {
                println!("k2init {VERSION} (s6-svstat)");
                return 0;
            }
            "-h" | "--help" => {
                println!("usage: s6-svstat [-o pid|up] <service_dir>");
                return 0;
            }
            "-o" => {
                if i + 1 >= args.len() {
                    eprintln!("s6-svstat: -o requires field list");
                    return 100;
                }
                fields = Some(args[i + 1].clone());
                i += 1;
            }
            opt if opt.starts_with("-o") => {
                fields = Some(opt[2..].to_string());
            }
            opt if opt.starts_with('-') => {}
            dir => {
                target_dir = Some(dir);
            }
        }
        i += 1;
    }

    let Some(dir_str) = target_dir else {
        eprintln!("usage: s6-svstat [-o pid|up] <service_dir>");
        return 100;
    };
    let dir = Path::new(dir_str);
    let Some(st) = read_live_svstatus(dir) else {
        eprintln!(
            "s6-svstat: fatal: unable to read {}/supervise/status: supervisor not running",
            dir.display()
        );
        return 1;
    };

    if let Some(flist) = fields {
        let mut parts: Vec<String> = Vec::new();
        for f in flist.split(',') {
            match f.trim() {
                "up" => parts.push(if st.is_up() { "true" } else { "false" }.to_string()),
                "wantedup" => parts.push(if st.want_up { "true" } else { "false" }.to_string()),
                "normallyup" => {
                    parts.push(if !dir.join("down").exists() { "true" } else { "false" }.to_string())
                }
                "ready" => parts.push(if st.ready { "true" } else { "false" }.to_string()),
                "paused" => parts.push(if st.paused { "true" } else { "false" }.to_string()),
                "pid" => {
                    if st.is_up() {
                        parts.push(st.pid.to_string());
                    } else {
                        parts.push("-1".to_string());
                    }
                }
                "exitcode" => {
                    if !st.is_up() && (st.wstat & 0x7f) == 0 {
                        parts.push(((st.wstat >> 8) & 0xff).to_string());
                    } else {
                        parts.push("-1".to_string());
                    }
                }
                "signal" => {
                    if !st.is_up() && (st.wstat & 0x7f) != 0 {
                        parts.push((st.wstat & 0x7f).to_string());
                    } else {
                        parts.push("NA".to_string());
                    }
                }
                _ => parts.push(String::new()),
            }
        }
        println!("{}", parts.join(" "));
        return 0;
    }

    let elapsed = now_unix_secs().saturating_sub(st.stamp.to_unix_secs());
    if st.is_up() {
        let mut line = format!("up (pid {}) {} seconds", st.pid, elapsed);
        if st.paused {
            line.push_str(", paused");
        }
        if !st.want_up {
            line.push_str(", want down");
        }
        println!("{line}");
    } else if (st.wstat & 0x7f) == 0 {
        let code = (st.wstat >> 8) & 0xff;
        let mut line = format!("down (exitcode {code}) {elapsed} seconds");
        if st.want_up {
            line.push_str(", want up");
        }
        println!("{line}");
    } else {
        let sig = st.wstat & 0x7f;
        let mut line = format!("down (signal {sig}) {elapsed} seconds");
        if st.want_up {
            line.push_str(", want up");
        }
        println!("{line}");
    }
    0
}

// ============================================================================
// `systemctl` compatibility applet (replaces `os/src/systemctl.c` 1:1)
// ============================================================================

fn get_svc_root() -> PathBuf {
    std::env::var_os("OKL_S6_SERVICE_DIR")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/run/service"))
}

fn get_shim_state_dir() -> Option<PathBuf> {
    std::env::var_os("OKL_SHIM_STATE_DIR")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
}

pub fn strip_service_suffix(raw: &str) -> &str {
    let trimmed = raw.trim();
    if trimmed.len() > ".service".len() {
        if let Some(stem) = trimmed.strip_suffix(".service") {
            return stem;
        }
    }
    trimmed
}

pub fn map_s6_service_name(raw_svc: &str) -> Option<&'static str> {
    match strip_service_suffix(raw_svc) {
        "k2host" => Some("k2host"),
        "klipper" => Some("klipper"),
        "moonraker" => Some("moonraker"),
        "klipper-k2busd" | "k2busd" => Some("k2busd"),
        "webcamd" | "k2cam" => Some("k2cam"),
        "KlipperScreen" | "k2screen" => Some("k2screen"),
        "dropbear" => Some("dropbear"),
        "net-eth0" => Some("net-eth0"),
        "net-wlan0" => Some("net-wlan0"),
        "ntpd" => Some("ntpd"),
        "getty" => Some("getty"),
        _ => None,
    }
}

fn is_service_running(raw_svc: &str) -> bool {
    let svc = strip_service_suffix(raw_svc);
    if let Some(sdir) = get_shim_state_dir() {
        return sdir.join(format!("{svc}.running")).exists();
    }
    let Some(s6_name) = map_s6_service_name(svc) else {
        return false;
    };
    let root = get_svc_root();
    let dir = root.join(s6_name);
    if dir.is_dir() {
        return read_live_svstatus(&dir).map(|st| st.is_up()).unwrap_or(false);
    }
    if (s6_name == "k2busd" && Path::new("/var/run/k2busd.sock").exists())
        || s6_name == "klipper"
        || s6_name == "moonraker"
    {
        let host_dir = root.join("k2host");
        if host_dir.is_dir() {
            return read_live_svstatus(&host_dir)
                .map(|st| st.is_up())
                .unwrap_or(false);
        }
    }
    false
}

fn print_unit_line(svc: &str) {
    if is_service_running(svc) {
        println!("{svc}.service loaded active running K2-OpenKlipper {svc}");
    } else {
        println!("{svc}.service loaded inactive dead K2-OpenKlipper {svc}");
    }
}

fn systemctl_list_units() -> i32 {
    if let Some(sdir) = get_shim_state_dir() {
        let list_path = sdir.join("services.list");
        if let Ok(content) = fs::read_to_string(&list_path) {
            for line in content.lines() {
                let s = line.trim();
                if !s.is_empty() {
                    print_unit_line(s);
                }
            }
            return 0;
        }
        for &svc in DEFAULT_SHIM_SERVICES {
            print_unit_line(svc);
        }
        return 0;
    }

    let root = get_svc_root();
    print_unit_line("klipper");
    print_unit_line("moonraker");
    if root.join("k2busd").is_dir()
        || (root.join("k2host").is_dir() && Path::new("/var/run/k2busd.sock").exists())
    {
        print_unit_line("klipper-k2busd");
    }
    if root.join("k2cam").is_dir() {
        print_unit_line("webcamd");
    }
    if root.join("k2screen").is_dir() {
        print_unit_line("k2screen");
    }
    0
}

fn print_prop(prop: &str, value_only: bool, svc: &str, astate: &str, sstate: &str) {
    match prop {
        "ActiveState" => {
            if value_only {
                println!("{astate}");
            } else {
                println!("ActiveState={astate}");
            }
        }
        "SubState" => {
            if value_only {
                println!("{sstate}");
            } else {
                println!("SubState={sstate}");
            }
        }
        "Description" => {
            if value_only {
                println!("K2-OpenKlipper {svc}");
            } else {
                println!("Description=K2-OpenKlipper {svc}");
            }
        }
        "User" => {
            if value_only {
                println!("root");
            } else {
                println!("User=root");
            }
        }
        "FragmentPath" => {
            if value_only {
                println!("/etc/s6/services/{svc}/run");
            } else {
                println!("FragmentPath=/etc/s6/services/{svc}/run");
            }
        }
        other => {
            if value_only {
                println!();
            } else {
                println!("{other}=");
            }
        }
    }
}

fn systemctl_show(args: &[String]) -> i32 {
    let mut value_only = false;
    let mut props = "ActiveState,SubState".to_string();
    let mut idx = 0usize;

    while idx < args.len() {
        let a = args[idx].as_str();
        if a == "-p" {
            idx += 1;
            if idx < args.len() {
                props = args[idx].clone();
                idx += 1;
            }
        } else if let Some(rest) = a.strip_prefix("--property=") {
            props = rest.to_string();
            idx += 1;
        } else if a == "--value" {
            value_only = true;
            idx += 1;
        } else if a.starts_with('-') {
            idx += 1;
        } else {
            break;
        }
    }

    let mut first = true;
    for raw in &args[idx..] {
        if !first {
            println!();
        }
        first = false;
        let svc = strip_service_suffix(raw);
        let up = is_service_running(svc);
        let astate = if up { "active" } else { "inactive" };
        let sstate = if up { "running" } else { "dead" };
        for prop in props.split(',') {
            if !prop.is_empty() {
                print_prop(prop, value_only, svc, astate, sstate);
            }
        }
    }
    0
}

pub fn map_cmdline_to_unit(cmdline: &str) -> Option<&'static str> {
    if let Some(argv0) = cmdline.split_whitespace().next() {
        let exe = Path::new(argv0)
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or(argv0);
        match exe {
            "k2screen" => return Some("k2screen.service"),
            "k2klippy" | "k2host" => return Some("klipper.service"),
            "k2raker" | "moonraker" => return Some("moonraker.service"),
            "k2busd" => return Some("klipper-k2busd.service"),
            "k2cam" => return Some("webcamd.service"),
            _ => {}
        }
    }
    if cmdline.contains("k2klippy") || cmdline.contains("k2host") {
        Some("klipper.service")
    } else if cmdline.contains("k2screen") {
        Some("k2screen.service")
    } else if cmdline.contains("k2raker") || cmdline.contains("moonraker") {
        Some("moonraker.service")
    } else if cmdline.contains("k2busd") {
        Some("klipper-k2busd.service")
    } else if cmdline.contains("k2cam") {
        Some("webcamd.service")
    } else {
        None
    }
}

fn systemctl_status(args: &[String]) -> i32 {
    let Some(target) = args.first().map(String::as_str).filter(|s| !s.is_empty()) else {
        return 2;
    };
    let mut unit = String::new();

    if let Some(sdir) = get_shim_state_dir() {
        let pid_path = sdir.join(format!("pid.{target}"));
        if let Ok(content) = fs::read_to_string(&pid_path) {
            if let Some(first_line) = content.lines().next() {
                unit = first_line.trim().to_string();
            }
        }
    }

    if unit.is_empty() && target.bytes().all(|b| b.is_ascii_digit()) {
        let cmd_path = format!("/proc/{target}/cmdline");
        if let Ok(mut f) = File::open(&cmd_path) {
            let mut buf = Vec::new();
            let _ = f.read_to_end(&mut buf);
            for b in &mut buf {
                if *b == 0 {
                    *b = b' ';
                }
            }
            let cmdline = String::from_utf8_lossy(&buf);
            if let Some(mapped) = map_cmdline_to_unit(&cmdline) {
                unit = mapped.to_string();
            }
        }
    }

    let svc: String;
    if unit.is_empty() {
        svc = strip_service_suffix(target).to_string();
        unit = format!("{svc}.service");
    } else {
        svc = strip_service_suffix(&unit).to_string();
    }

    if is_service_running(&svc) {
        println!("* {unit} - K2-OpenKlipper {svc}");
        println!("   Active: active (running)");
        0
    } else {
        println!("* {unit} - K2-OpenKlipper {svc}");
        println!("   Active: inactive (dead)");
        3
    }
}

fn append_shim_action_log(sdir: &Path, line: &str) {
    let log_path = sdir.join("actions.log");
    if let Ok(mut f) = OpenOptions::new().create(true).append(true).open(log_path) {
        let _ = writeln!(f, "{line}");
    }
}

fn systemctl_action(action: &str, args: &[String]) -> i32 {
    let Some(raw) = args.first().map(String::as_str).filter(|s| !s.is_empty()) else {
        eprintln!("systemctl {action} requires a service name");
        return 2;
    };
    let svc = strip_service_suffix(raw);

    if let Some(sdir) = get_shim_state_dir() {
        append_shim_action_log(&sdir, &format!("{action} {svc}"));
        let run_path = sdir.join(format!("{svc}.running"));
        match action {
            "start" | "restart" => {
                let _ = File::create(run_path);
            }
            "stop" => {
                let _ = fs::remove_file(run_path);
            }
            _ => {}
        }
        return 0;
    }

    let Some(s6_name) = map_s6_service_name(svc) else {
        eprintln!("Unknown service: {svc}");
        return 1;
    };
    let root = get_svc_root();
    let mut dir = root.join(s6_name);
    if !dir.is_dir()
        && (s6_name == "k2busd" || s6_name == "klipper" || s6_name == "moonraker")
        && root.join("k2host").is_dir()
    {
        dir = root.join("k2host");
    }
    if !dir.is_dir() {
        eprintln!("Service directory missing: {}", dir.display());
        return 1;
    }

    let cmd_byte = match action {
        "start" => b'u',
        "stop" => b'd',
        "restart" => b'r',
        _ => {
            eprintln!("Unsupported action: {action}");
            return 1;
        }
    };

    if action == "restart" && svc == "moonraker" {
        let pid = unsafe { libc::fork() };
        if pid < 0 {
            eprintln!("fork failed: {}", std::io::Error::last_os_error());
            return 1;
        }
        if pid > 0 {
            return 0;
        }
        unsafe {
            let _ = libc::setsid();
            let dn = libc::open(c"/dev/null".as_ptr(), libc::O_RDWR);
            if dn >= 0 {
                let _ = libc::dup2(dn, libc::STDIN_FILENO);
                let _ = libc::dup2(dn, libc::STDOUT_FILENO);
                let _ = libc::dup2(dn, libc::STDERR_FILENO);
                if dn > 2 {
                    let _ = libc::close(dn);
                }
            }
            libc::sleep(1);
        }
        let code = if s6_svc_send(&dir, &[b'r']).is_ok() { 0 } else { 111 };
        unsafe {
            libc::_exit(code);
        }
    }

    match s6_svc_send(&dir, &[cmd_byte]) {
        Ok(()) => 0,
        Err(e) => {
            eprintln!("systemctl: {e}");
            1
        }
    }
}

fn exec_power_binary(bin: &CStr, arg0: &CStr) -> i32 {
    unsafe {
        libc::execl(bin.as_ptr(), arg0.as_ptr(), std::ptr::null::<libc::c_char>());
    }
    eprintln!(
        "{}: {}",
        arg0.to_string_lossy(),
        std::io::Error::last_os_error()
    );
    127
}

fn cmd_systemctl(args: &[String]) -> i32 {
    if args.len() < 2 {
        eprintln!("usage: systemctl <list-units|show|status|start|stop|restart|is-active|reboot|poweroff|--version> ...");
        return 2;
    }
    let sub = args[1].as_str();
    match sub {
        "--version" | "-V" => {
            println!("systemd 255 (K2-OpenKlipper s6)\n+S6 -SYSTEMD");
            0
        }
        "list-units" => systemctl_list_units(),
        "show" => systemctl_show(&args[2..]),
        "status" => systemctl_status(&args[2..]),
        "start" | "stop" | "restart" => systemctl_action(sub, &args[2..]),
        "is-active" => {
            if args.len() < 3 {
                return 3;
            }
            if is_service_running(&args[2]) {
                println!("active");
                0
            } else {
                println!("inactive");
                3
            }
        }
        "reboot" | "poweroff" => {
            if let Some(sdir) = get_shim_state_dir() {
                append_shim_action_log(&sdir, sub);
                return 0;
            }
            if sub == "reboot" {
                exec_power_binary(c"/sbin/reboot", c"reboot")
            } else {
                exec_power_binary(c"/sbin/poweroff", c"poweroff")
            }
        }
        other => {
            eprintln!("Unsupported systemctl command: {other}");
            1
        }
    }
}

fn applet_basename(arg0: &str) -> &str {
    Path::new(arg0)
        .file_name()
        .and_then(OsStr::to_str)
        .filter(|s| !s.is_empty())
        .unwrap_or(arg0)
}

pub fn cli_main_args(args: Vec<String>) -> i32 {
    if args.is_empty() {
        return cmd_svscan(&["k2init".to_string()]);
    }
    match applet_basename(&args[0]) {
        "s6-svc" => cmd_s6_svc(&args),
        "s6-svstat" => cmd_s6_svstat(&args),
        "systemctl" => cmd_systemctl(&args),
        "k2init" => {
            // Allow `k2init systemctl ...` / `k2init s6-svc ...` / `k2init s6-svstat ...`
            // as well as direct `k2init [service_dir]`.
            if let Some(sub) = args.get(1).map(String::as_str) {
                match sub {
                    "s6-svc" | "s6-svstat" | "systemctl" | "s6-svscan" => {
                        return cli_main_args(args[1..].to_vec());
                    }
                    _ => {}
                }
            }
            cmd_svscan(&args)
        }
        _ => cmd_svscan(&args),
    }
}

pub fn cli_main() -> i32 {
    cli_main_args(std::env::args().collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::fs::PermissionsExt;
    use std::sync::Arc;
    use std::thread;

    struct TempDir(PathBuf);

    impl TempDir {
        fn new(tag: &str) -> Self {
            let p = std::env::temp_dir().join(format!(
                "k2init_{tag}_{}_{}",
                std::process::id(),
                monotonic_ms()
            ));
            let _ = fs::remove_dir_all(&p);
            fs::create_dir_all(&p).unwrap();
            Self(p)
        }
    }

    impl Drop for TempDir {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    fn s(items: &[&str]) -> Vec<String> {
        items.iter().map(|v| (*v).to_string()).collect()
    }

    #[test]
    fn svstatus_pack_and_unpack_35_byte_layout() {
        let st = SvStatus {
            stamp: Tai64N {
                secs: TAI64_UNIX_OFFSET + 1_700_000_123,
                nanos: 456_789_012,
            },
            readystamp: Tai64N {
                secs: TAI64_UNIX_OFFSET + 1_700_000_125,
                nanos: 111_222_333,
            },
            pid: 0x0000_0000_0000_1092,
            wstat: 0x0200,
            paused: false,
            finishing: false,
            want_up: true,
            ready: true,
        };
        let raw = st.pack();
        assert_eq!(raw.len(), S6_SVSTATUS_SIZE);
        assert_eq!(&raw[24..32], &0x1092u64.to_be_bytes());
        assert_eq!(&raw[32..34], &0x0200u16.to_be_bytes());
        assert_eq!(raw[34], 0x04 | 0x08);

        let parsed = SvStatus::unpack(&raw).unwrap();
        assert_eq!(parsed, st);
        assert!(parsed.is_up());
        assert_eq!(parsed.stamp.to_unix_secs(), 1_700_000_123);

        let mut finishing = parsed;
        finishing.finishing = true;
        assert!(!SvStatus::unpack(&finishing.pack()).unwrap().is_up());
    }

    #[test]
    fn svscan_s6_svc_and_s6_svstat_full_lifecycle() {
        let td = TempDir::new("lifecycle");
        let svc_root = td.0.join("service");
        let demo_dir = svc_root.join("demo");
        let oneshot_dir = svc_root.join("oneshot");
        fs::create_dir_all(&demo_dir).unwrap();
        fs::create_dir_all(&oneshot_dir).unwrap();

        let demo_run = demo_dir.join("run");
        fs::write(&demo_run, "#!/bin/sh\ntrap 'exit 0' TERM INT\nwhile :; do sleep 1; done\n").unwrap();
        fs::set_permissions(&demo_run, fs::Permissions::from_mode(0o755)).unwrap();

        // One-shot service with `down` marker starts down until `s6-svc -u` is sent.
        let oneshot_run = oneshot_dir.join("run");
        let marker = td.0.join("oneshot.count");
        fs::write(
            &oneshot_run,
            format!(
                "#!/bin/sh\necho x >> {}\nexit 0\n",
                marker.display()
            ),
        )
        .unwrap();
        fs::set_permissions(&oneshot_run, fs::Permissions::from_mode(0o755)).unwrap();
        fs::write(oneshot_dir.join("down"), "").unwrap();

        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);
        let root_bg = svc_root.clone();
        let sup_thread = thread::spawn(move || run_svscan_loop(&root_bg, &stop_bg, false));

        // Wait for `demo` to come up
        let mut pid1 = 0u64;
        for _ in 0..80 {
            if let Some(st) = read_live_svstatus(&demo_dir) {
                if st.is_up() {
                    pid1 = st.pid;
                    break;
                }
            }
            thread::sleep(Duration::from_millis(25));
        }
        assert!(pid1 > 0, "demo service did not come up");

        // `oneshot` has `down` file -> stays down
        let st_one = read_live_svstatus(&oneshot_dir).expect("oneshot supervised");
        assert!(!st_one.is_up());
        assert!(!st_one.want_up);

        // `s6-svstat` CLI returns 0 when up
        assert_eq!(
            cli_main_args(s(&["s6-svstat", demo_dir.to_str().unwrap()])),
            0
        );
        assert_eq!(
            cli_main_args(s(&["s6-svstat", "-o", "pid", demo_dir.to_str().unwrap()])),
            0
        );

        // `s6-svc -r` restarts `demo` immediately with a new PID
        assert_eq!(
            cli_main_args(s(&["s6-svc", "-r", demo_dir.to_str().unwrap()])),
            0
        );
        let mut pid2 = 0u64;
        for _ in 0..80 {
            if let Some(st) = read_live_svstatus(&demo_dir) {
                if st.is_up() && st.pid != pid1 {
                    pid2 = st.pid;
                    break;
                }
            }
            thread::sleep(Duration::from_millis(25));
        }
        assert!(pid2 > 0 && pid2 != pid1, "expected new PID after -r");

        // `s6-svc -d` stops `demo` and keeps it down
        assert_eq!(
            cli_main_args(s(&["s6-svc", "-d", demo_dir.to_str().unwrap()])),
            0
        );
        let mut went_down = false;
        for _ in 0..80 {
            if let Some(st) = read_live_svstatus(&demo_dir) {
                if !st.is_up() && !st.want_up {
                    went_down = true;
                    break;
                }
            }
            thread::sleep(Duration::from_millis(25));
        }
        assert!(went_down, "demo service did not stop after -d");

        // `s6-svc -o` runs `oneshot` once without infinite respawning
        assert_eq!(
            cli_main_args(s(&["s6-svc", "-o", oneshot_dir.to_str().unwrap()])),
            0
        );
        for _ in 0..60 {
            if marker.exists() {
                break;
            }
            thread::sleep(Duration::from_millis(25));
        }
        assert!(marker.exists());

        // `s6-svc -u` brings `demo` back up
        assert_eq!(
            cli_main_args(s(&["s6-svc", "-u", demo_dir.to_str().unwrap()])),
            0
        );
        let mut pid3 = 0u64;
        for _ in 0..80 {
            if let Some(st) = read_live_svstatus(&demo_dir) {
                if st.is_up() {
                    pid3 = st.pid;
                    break;
                }
            }
            thread::sleep(Duration::from_millis(25));
        }
        assert!(pid3 > 0, "demo did not restart after -u");

        stop.store(true, Ordering::Relaxed);
        assert_eq!(sup_thread.join().unwrap(), 0);

        // Once supervisor exits, `read_live_svstatus` sees no FIFO reader (`ENXIO`) -> None
        assert!(read_live_svstatus(&demo_dir).is_none());
    }

    #[test]
    fn systemctl_version_mapping_and_shim_contract() {
        assert_eq!(cli_main_args(s(&["systemctl", "--version"])), 0);
        assert_eq!(map_s6_service_name("klipper.service"), Some("klipper"));
        assert_eq!(map_s6_service_name("klipper-k2busd"), Some("k2busd"));
        assert_eq!(map_s6_service_name("webcamd.service"), Some("k2cam"));
        assert_eq!(map_s6_service_name("k2screen"), Some("k2screen"));
        assert_eq!(map_s6_service_name("KlipperScreen"), Some("k2screen"));
        assert_eq!(map_s6_service_name("helixscreen"), None);
        assert_eq!(map_s6_service_name("nginx"), None);
        assert_eq!(map_s6_service_name("tune-irq"), None);
        assert_eq!(
            map_cmdline_to_unit("/usr/bin/k2screen run --ui-sock /run/k2raker-ui.sock"),
            Some("k2screen.service")
        );
        assert_eq!(
            map_cmdline_to_unit("/opt/k2-openklipper/k2host/k2host --raker-log /tmp/m.log"),
            Some("klipper.service")
        );
        assert_eq!(
            map_cmdline_to_unit("python3 -c loop /opt/k2-openklipper/k2raker/k2raker"),
            Some("moonraker.service")
        );
    }

    #[test]
    fn svscan_auto_respawns_crash_and_parks_self_disabling_service() {
        let td = TempDir::new("respawn_and_self_down");
        let svc_root = td.0.join("service");
        let crash_dir = svc_root.join("crasher");
        let self_down_dir = svc_root.join("selfdown");
        fs::create_dir_all(&crash_dir).unwrap();
        fs::create_dir_all(&self_down_dir).unwrap();

        let crash_count = td.0.join("crash.count");
        let crash_run = crash_dir.join("run");
        fs::write(
            &crash_run,
            format!(
                "#!/bin/sh\necho 1 >> {}\nif [ \"$(wc -l < {})\" -ge 2 ]; then trap 'exit 0' TERM INT; while :; do sleep 1; done; fi\nexit 1\n",
                crash_count.display(),
                crash_count.display()
            ),
        )
        .unwrap();
        fs::set_permissions(&crash_run, fs::Permissions::from_mode(0o755)).unwrap();

        // Simulate services like `getty` / `k2busd` without hardware writing `d` to `./supervise/control` and exiting 0
        let sd_count = td.0.join("selfdown.count");
        let sd_run = self_down_dir.join("run");
        fs::write(
            &sd_run,
            format!(
                "#!/bin/sh\necho 1 >> {}\nprintf 'd' > ./supervise/control\nexit 0\n",
                sd_count.display()
            ),
        )
        .unwrap();
        fs::set_permissions(&sd_run, fs::Permissions::from_mode(0o755)).unwrap();

        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);
        let root_bg = svc_root.clone();
        let sup_thread = thread::spawn(move || run_svscan_loop(&root_bg, &stop_bg, false));

        // Wait up to 3s for crasher to crash once and respawn after ~1s backoff
        let mut respawned_up = false;
        for _ in 0..120 {
            if let Some(st) = read_live_svstatus(&crash_dir) {
                let lines = fs::read_to_string(&crash_count)
                    .map(|c| c.lines().count())
                    .unwrap_or(0);
                if lines >= 2 && st.is_up() {
                    respawned_up = true;
                    break;
                }
            }
            thread::sleep(Duration::from_millis(25));
        }
        assert!(respawned_up, "crasher did not auto-respawn after 1s backoff");

        // Confirm `selfdown` ran once and stayed down (`want_up == false`)
        thread::sleep(Duration::from_millis(200));
        let sd_lines = fs::read_to_string(&sd_count)
            .map(|c| c.lines().count())
            .unwrap_or(0);
        assert_eq!(sd_lines, 1, "self-disabling service should only run once");
        let sd_st = read_live_svstatus(&self_down_dir).unwrap();
        assert!(!sd_st.is_up() && !sd_st.want_up);

        stop.store(true, Ordering::Relaxed);
        assert_eq!(sup_thread.join().unwrap(), 0);
    }

    #[test]
    fn systemctl_drives_live_supervisor_via_service_dir() {
        let td = TempDir::new("systemctl_live");
        let svc_root = td.0.join("service");
        let cam_dir = svc_root.join("k2cam");
        fs::create_dir_all(&cam_dir).unwrap();
        let cam_run = cam_dir.join("run");
        fs::write(&cam_run, "#!/bin/sh\ntrap 'exit 0' TERM INT\nwhile :; do sleep 1; done\n").unwrap();
        fs::set_permissions(&cam_run, fs::Permissions::from_mode(0o755)).unwrap();

        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);
        let root_bg = svc_root.clone();
        let sup_thread = thread::spawn(move || run_svscan_loop(&root_bg, &stop_bg, false));

        let mut pid1 = 0u64;
        for _ in 0..80 {
            if let Some(st) = read_live_svstatus(&cam_dir) {
                if st.is_up() {
                    pid1 = st.pid;
                    break;
                }
            }
            thread::sleep(Duration::from_millis(25));
        }
        assert!(pid1 > 0);

        // Drive `s6_svc_send` via `webcamd` mapped directory (`k2cam`)
        let mapped = svc_root.join(map_s6_service_name("webcamd.service").unwrap());
        s6_svc_send(&mapped, &[b'r']).unwrap();
        let mut pid2 = 0u64;
        for _ in 0..80 {
            if let Some(st) = read_live_svstatus(&cam_dir) {
                if st.is_up() && st.pid != pid1 {
                    pid2 = st.pid;
                    break;
                }
            }
            thread::sleep(Duration::from_millis(25));
        }
        assert!(pid2 > 0 && pid2 != pid1);

        stop.store(true, Ordering::Relaxed);
        assert_eq!(sup_thread.join().unwrap(), 0);
    }

    static ENV_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

    struct EnvGuard {
        _lock: std::sync::MutexGuard<'static, ()>,
        prev_svc: Option<std::ffi::OsString>,
        prev_shim: Option<std::ffi::OsString>,
    }

    impl EnvGuard {
        fn new(svc_dir: Option<&Path>, shim_dir: Option<&Path>) -> Self {
            let lock = ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
            let prev_svc = std::env::var_os("OKL_S6_SERVICE_DIR");
            let prev_shim = std::env::var_os("OKL_SHIM_STATE_DIR");
            match svc_dir {
                Some(p) => std::env::set_var("OKL_S6_SERVICE_DIR", p),
                None => std::env::remove_var("OKL_S6_SERVICE_DIR"),
            }
            match shim_dir {
                Some(p) => std::env::set_var("OKL_SHIM_STATE_DIR", p),
                None => std::env::remove_var("OKL_SHIM_STATE_DIR"),
            }
            Self {
                _lock: lock,
                prev_svc,
                prev_shim,
            }
        }
    }

    impl Drop for EnvGuard {
        fn drop(&mut self) {
            match &self.prev_svc {
                Some(v) => std::env::set_var("OKL_S6_SERVICE_DIR", v),
                None => std::env::remove_var("OKL_S6_SERVICE_DIR"),
            }
            match &self.prev_shim {
                Some(v) => std::env::set_var("OKL_SHIM_STATE_DIR", v),
                None => std::env::remove_var("OKL_SHIM_STATE_DIR"),
            }
        }
    }

    fn make_exec(path: &Path, body: &str) {
        fs::write(path, body).unwrap();
        fs::set_permissions(path, fs::Permissions::from_mode(0o755)).unwrap();
    }

    #[test]
    fn tai64n_svstatus_and_file_helpers_edge_cases() {
        assert_eq!(Tai64N { secs: 0, nanos: 0 }.to_unix_secs(), 0);
        assert!(SvStatus::unpack(&[0u8; S6_SVSTATUS_SIZE - 1]).is_none());
        let st = SvStatus {
            stamp: Tai64N::now(),
            readystamp: Tai64N::now(),
            pid: 0,
            wstat: 0x0100,
            paused: true,
            finishing: true,
            want_up: false,
            ready: false,
        };
        let unpacked = SvStatus::unpack(&st.pack()).unwrap();
        assert_eq!(unpacked, st);
        assert!(!unpacked.is_up());
        assert_eq!(unpacked.paused, true);
        assert_eq!(unpacked.finishing, true);

        let td = TempDir::new("helpers");
        assert!(!is_executable_file(&td.0));
        assert!(!is_executable_file(&td.0.join("missing")));
        assert!(!is_executable_file(Path::new("/tmp/bad\0path")));
        let plain = td.0.join("plain");
        fs::write(&plain, "hi").unwrap();
        assert!(!is_executable_file(&plain));
        let exec = td.0.join("exec");
        make_exec(&exec, "#!/bin/sh\nexit 0\n");
        assert!(is_executable_file(&exec));

        // ensure_fifo replaces regular file and is idempotent on existing FIFO
        let fifo = td.0.join("ctl");
        fs::write(&fifo, "not-a-fifo").unwrap();
        ensure_fifo(&fifo, 0o600).unwrap();
        ensure_fifo(&fifo, 0o600).unwrap();
        assert!(ensure_fifo(Path::new("/tmp/bad\0fifo"), 0o600).is_err());

        // s6_svc_send empty cmds succeeds; missing control fails
        assert!(s6_svc_send(&td.0, &[]).is_ok());
        assert!(s6_svc_send(&td.0.join("nope"), b"u").is_err());
        assert!(read_live_svstatus(&td.0.join("nope")).is_none());

        // Live control FIFO with missing / truncated status file returns None
        let svc_dir = td.0.join("svc_trunc");
        let svc = ManagedService::open(svc_dir.clone(), 100).unwrap();
        fs::remove_file(svc_dir.join("supervise/status")).unwrap();
        assert!(read_live_svstatus(&svc_dir).is_none());
        fs::write(svc_dir.join("supervise/status"), [1u8; 5]).unwrap();
        assert!(read_live_svstatus(&svc_dir).is_none());
        drop(svc);
    }

    #[test]
    fn managed_service_control_bytes_backoff_and_scan_filters() {
        let td = TempDir::new("managed_svc");
        let root = td.0.join("service");
        fs::create_dir_all(&root).unwrap();

        // Ignored entries: hidden dir, symlink, dir without run, non-exec run
        fs::create_dir_all(root.join(".hidden")).unwrap();
        let target = td.0.join("target_svc");
        fs::create_dir_all(&target).unwrap();
        make_exec(&target.join("run"), "#!/bin/sh\nexit 0\n");
        let _ = std::os::unix::fs::symlink(&target, root.join("alias"));
        fs::create_dir_all(root.join("norun")).unwrap();
        fs::create_dir_all(root.join("noexec")).unwrap();
        fs::write(root.join("noexec/run"), "#!/bin/sh\nexit 0\n").unwrap();

        // Valid service starting down
        let svc_dir = root.join("app");
        fs::create_dir_all(&svc_dir).unwrap();
        fs::write(svc_dir.join("down"), "").unwrap();
        make_exec(&svc_dir.join("run"), "#!/bin/sh\ntrap 'exit 0' TERM\nwhile :; do sleep 1; done\n");

        let mut services = BTreeMap::new();
        scan_service_dir(&td.0.join("missing"), &mut services, 0, None);
        scan_service_dir(&root, &mut services, 100, None);
        assert_eq!(services.len(), 1);
        // Re-scan ignores already-present service
        scan_service_dir(&root, &mut services, 200, None);
        assert_eq!(services.len(), 1);

        let svc = services.get_mut("app").unwrap();
        assert!(!svc.status.want_up);
        assert_eq!(svc.next_start_ms, None);

        // spawn_if_due no-ops when want_up is false
        svc.spawn_if_due(100);
        assert_eq!(svc.status.pid, 0);

        // `r` while down marks want_up and schedules immediate start
        svc.handle_control_byte(b'r', 100);
        assert!(svc.status.want_up);
        assert_eq!(svc.next_start_ms, Some(100));

        // `spawn_if_due` before due time is a no-op
        svc.spawn_if_due(50);
        assert_eq!(svc.status.pid, 0);

        // `o` while down sets once_mode, spawns, then clears once_mode & want_up
        svc.handle_control_byte(b'o', 100);
        assert!(svc.once_mode);
        svc.spawn_if_due(100);
        assert!(svc.status.pid > 0);
        assert!(!svc.once_mode);
        assert!(!svc.status.want_up);

        // Control signals while running: p, c, h, a, t, o, x, unknown
        svc.handle_control_byte(b'p', 120);
        assert!(svc.status.paused);
        svc.handle_control_byte(b'c', 125);
        assert!(!svc.status.paused);
        svc.handle_control_byte(b'h', 130);
        svc.handle_control_byte(b'a', 131);
        svc.handle_control_byte(b'o', 132);
        assert!(!svc.status.want_up);
        svc.handle_control_byte(b'u', 133);
        assert!(svc.status.want_up);
        svc.handle_control_byte(b'?', 134);
        svc.handle_control_byte(b'x', 135);
        assert!(svc.exit_when_down);

        // check_kill_timeout before and at deadline
        svc.kill_deadline_ms = Some(500);
        svc.check_kill_timeout(400);
        assert_eq!(svc.kill_deadline_ms, Some(500));
        svc.handle_control_byte(b't', 450);
        svc.check_kill_timeout(500);
        assert_eq!(svc.kill_deadline_ms, None);
        let pid = svc.status.pid as libc::pid_t;
        let mut wstat = 0;
        unsafe {
            libc::waitpid(pid, &mut wstat, 0);
        }

        // on_reaped branches: restart_pending, crash backoff, want_down
        svc.status.want_up = true;
        svc.restart_pending = true;
        svc.on_reaped(wstat, 1000);
        assert_eq!(svc.next_start_ms, Some(1000));
        assert!(!svc.restart_pending);

        svc.on_reaped(0x0100, 2000);
        assert_eq!(svc.next_start_ms, Some(3000));

        svc.status.want_up = false;
        svc.on_reaped(0, 4000);
        assert_eq!(svc.next_start_ms, None);

        // `k` while down clears kill_deadline_ms; missing run script defers start by 2000ms
        svc.kill_deadline_ms = Some(9999);
        svc.handle_control_byte(b'k', 4001);
        assert_eq!(svc.kill_deadline_ms, None);
        fs::remove_file(svc_dir.join("run")).unwrap();
        svc.status.want_up = true;
        svc.next_start_ms = Some(4002);
        svc.spawn_if_due(4002);
        assert_eq!(svc.next_start_ms, Some(6002));
    }

    #[test]
    fn svscan_control_fifo_rescan_and_stop_and_error_root() {
        let td = TempDir::new("svscan_ctl");
        let blocker = td.0.join("not_a_dir");
        fs::write(&blocker, "x").unwrap();
        let stop = AtomicBool::new(false);
        assert_eq!(run_svscan_loop(&blocker, &stop, false), 1);

        let root = td.0.join("service");
        fs::create_dir_all(&root).unwrap();
        let stop_bg_flag = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop_bg_flag);
        let root_bg = root.clone();
        let handle = thread::spawn(move || run_svscan_loop(&root_bg, &stop_bg, false));

        // Wait for .s6-svscan/control FIFO
        let ctl = root.join(".s6-svscan/control");
        for _ in 0..40 {
            if ctl.exists() {
                break;
            }
            thread::sleep(Duration::from_millis(20));
        }
        // Add a service after startup and send 'a' (rescan) then 't' (terminate loop)
        let late = root.join("late");
        fs::create_dir_all(&late).unwrap();
        fs::write(late.join("down"), "").unwrap();
        make_exec(&late.join("run"), "#!/bin/sh\nexit 0\n");

        let mut sent = false;
        for _ in 0..40 {
            if let Ok(mut f) = OpenOptions::new().write(true).open(&ctl) {
                let _ = f.write_all(b"an");
                sent = true;
                break;
            }
            thread::sleep(Duration::from_millis(20));
        }
        assert!(sent);

        for _ in 0..40 {
            if read_live_svstatus(&late).is_some() {
                break;
            }
            thread::sleep(Duration::from_millis(20));
        }
        assert!(read_live_svstatus(&late).is_some());

        // Write 'x' to late so it gets removed from services map
        s6_svc_send(&late, b"x").unwrap();
        thread::sleep(Duration::from_millis(80));

        // Stop svscan via control FIFO 't'
        let mut f = OpenOptions::new().write(true).open(&ctl).unwrap();
        f.write_all(b"t").unwrap();
        assert_eq!(handle.join().unwrap(), 0);
    }

    #[test]
    fn cli_dispatch_s6_svc_and_s6_svstat_variants() {
        assert_eq!(cli_main_args(s(&["k2init", "--version"])), 0);
        assert_eq!(cli_main_args(s(&["k2init", "--help"])), 0);
        assert_eq!(cli_main_args(s(&["k2init", "s6-svscan", "-V"])), 0);
        assert_eq!(cli_main_args(s(&["s6-svscan", "-t", "500", "-h"])), 0);
        assert_eq!(cli_main_args(s(&["k2init", "s6-svc", "--version"])), 0);
        assert_eq!(cli_main_args(s(&["s6-svc", "-h"])), 0);
        assert_eq!(cli_main_args(s(&["s6-svc"])), 100);
        assert_eq!(cli_main_args(s(&["s6-svc", "-"])), 100);
        assert_eq!(cli_main_args(s(&["s6-svc", "-z"])), 100);
        assert_eq!(cli_main_args(s(&["s6-svc", "-u", "-T", "100", "-wu", "--", "/nonexistent_k2init"])), 111);

        assert_eq!(cli_main_args(s(&["k2init", "s6-svstat", "-V"])), 0);
        assert_eq!(cli_main_args(s(&["s6-svstat", "-h"])), 0);
        assert_eq!(cli_main_args(s(&["s6-svstat", "-o"])), 100);
        assert_eq!(cli_main_args(s(&["s6-svstat"])), 100);
        assert_eq!(cli_main_args(s(&["s6-svstat", "/nonexistent_k2init"])), 1);

        let td = TempDir::new("svstat_formats");
        let svc_dir = td.0.join("svc");
        let mut svc = ManagedService::open(svc_dir.clone(), 0).unwrap();
        let d = svc_dir.to_str().unwrap();

        // 1. up + paused + want_down
        svc.status.pid = 4242;
        svc.status.paused = true;
        svc.status.want_up = false;
        svc.status.ready = true;
        write_svstatus_atomic(&svc_dir, &svc.status).unwrap();
        assert_eq!(cli_main_args(s(&["s6-svstat", d])), 0);
        assert_eq!(
            cli_main_args(s(&["s6-svstat", "-oup,wantedup,normallyup,ready,paused,pid,exitcode,signal,other", d])),
            0
        );

        // 2. down with exitcode + want_up
        svc.status.pid = 0;
        svc.status.paused = false;
        svc.status.want_up = true;
        svc.status.wstat = 0x0500;
        write_svstatus_atomic(&svc_dir, &svc.status).unwrap();
        assert_eq!(cli_main_args(s(&["s6-svstat", d])), 0);
        assert_eq!(cli_main_args(s(&["s6-svstat", "-o", "pid,exitcode,signal", d])), 0);

        // 3. down with signal + want_up
        svc.status.wstat = 9;
        write_svstatus_atomic(&svc_dir, &svc.status).unwrap();
        assert_eq!(cli_main_args(s(&["s6-svstat", d])), 0);
        assert_eq!(cli_main_args(s(&["s6-svstat", "-o", "signal,exitcode", d])), 0);
        drop(svc);

        assert_eq!(applet_basename(""), "");
        assert_eq!(applet_basename("/usr/bin/systemctl"), "systemctl");
    }

    #[test]
    fn systemctl_shim_and_live_s6_modes() {
        let td = TempDir::new("systemctl_modes");
        let shim = td.0.join("shim");
        let svc_root = td.0.join("service");
        fs::create_dir_all(&shim).unwrap();
        fs::create_dir_all(&svc_root).unwrap();

        // Phase 1: Shim mode
        {
            let _env = EnvGuard::new(None, Some(&shim));
            assert_eq!(cli_main_args(s(&["k2init", "systemctl"])), 2);
            assert_eq!(cli_main_args(s(&["systemctl", "-V"])), 0);
            assert_eq!(cli_main_args(s(&["systemctl", "bogus"])), 1);
            assert_eq!(cli_main_args(s(&["systemctl", "list-units"])), 0);

            fs::write(shim.join("services.list"), "klipper\n\nwebcamd\n").unwrap();
            assert_eq!(cli_main_args(s(&["systemctl", "list-units"])), 0);

            assert_eq!(cli_main_args(s(&["systemctl", "start"])), 2);
            assert_eq!(cli_main_args(s(&["systemctl", "start", "klipper.service"])), 0);
            assert_eq!(cli_main_args(s(&["systemctl", "is-active"])), 3);
            assert_eq!(cli_main_args(s(&["systemctl", "is-active", "klipper"])), 0);
            assert_eq!(cli_main_args(s(&["systemctl", "is-active", "webcamd"])), 3);

            assert_eq!(
                cli_main_args(s(&[
                    "systemctl",
                    "show",
                    "-p",
                    "ActiveState,SubState,Description,User,FragmentPath,Extra",
                    "klipper",
                    "webcamd",
                ])),
                0
            );
            assert_eq!(
                cli_main_args(s(&[
                    "systemctl",
                    "show",
                    "--property=ActiveState,SubState,Description,User,FragmentPath,Extra",
                    "--value",
                    "-x",
                    "klipper",
                ])),
                0
            );

            assert_eq!(cli_main_args(s(&["systemctl", "status"])), 2);
            fs::write(shim.join("pid.1234"), "klipper.service\n").unwrap();
            assert_eq!(cli_main_args(s(&["systemctl", "status", "1234"])), 0);
            assert_eq!(cli_main_args(s(&["systemctl", "status", "webcamd"])), 3);

            assert_eq!(cli_main_args(s(&["systemctl", "restart", "klipper"])), 0);
            assert_eq!(cli_main_args(s(&["systemctl", "stop", "klipper"])), 0);
            assert_eq!(cli_main_args(s(&["systemctl", "status", "klipper"])), 3);
            assert_eq!(cli_main_args(s(&["systemctl", "reboot"])), 0);
            assert_eq!(cli_main_args(s(&["systemctl", "poweroff"])), 0);

            let log = fs::read_to_string(shim.join("actions.log")).unwrap();
            assert!(log.contains("start klipper"));
            assert!(log.contains("restart klipper"));
            assert!(log.contains("stop klipper"));
            assert!(log.contains("reboot"));
            assert!(log.contains("poweroff"));
        }

        // Phase 2: Live s6 mode (OKL_SHIM_STATE_DIR unset, OKL_S6_SERVICE_DIR set)
        {
            let _env = EnvGuard::new(Some(&svc_root), None);
            let host_dir = svc_root.join("k2host");
            let cam_dir = svc_root.join("k2cam");
            let screen_dir = svc_root.join("k2screen");
            fs::create_dir_all(&host_dir).unwrap();
            fs::create_dir_all(&cam_dir).unwrap();
            fs::create_dir_all(&screen_dir).unwrap();
            let host_svc = ManagedService::open(host_dir.clone(), 0).unwrap();
            let mut st = host_svc.status;
            st.pid = 777;
            write_svstatus_atomic(&host_dir, &st).unwrap();

            assert_eq!(cli_main_args(s(&["systemctl", "list-units"])), 0);
            assert_eq!(cli_main_args(s(&["systemctl", "is-active", "klipper.service"])), 0);
            assert_eq!(cli_main_args(s(&["systemctl", "is-active", "unknown"])), 3);
            assert_eq!(cli_main_args(s(&["systemctl", "is-active", "k2cam"])), 3);
            assert_eq!(cli_main_args(s(&["systemctl", "start", "unknown"])), 1);
            assert_eq!(cli_main_args(s(&["systemctl", "start", "dropbear"])), 1);
            assert_eq!(cli_main_args(s(&["systemctl", "start", "klipper"])), 0);
            assert_eq!(cli_main_args(s(&["systemctl", "stop", "k2cam"])), 1);
            let self_pid = std::process::id().to_string();
            assert_eq!(cli_main_args(s(&["systemctl", "status", &self_pid])), 3);
            drop(host_svc);
        }

        // Extra mappings
        assert_eq!(strip_service_suffix(".service"), ".service");
        assert_eq!(map_s6_service_name("k2host"), Some("k2host"));
        assert_eq!(map_s6_service_name("k2busd"), Some("k2busd"));
        assert_eq!(map_s6_service_name("dropbear"), Some("dropbear"));
        assert_eq!(map_s6_service_name("net-eth0"), Some("net-eth0"));
        assert_eq!(map_s6_service_name("net-wlan0"), Some("net-wlan0"));
        assert_eq!(map_s6_service_name("ntpd"), Some("ntpd"));
        assert_eq!(map_s6_service_name("getty"), Some("getty"));
        assert_eq!(map_cmdline_to_unit("/usr/bin/k2busd --foo"), Some("klipper-k2busd.service"));
        assert_eq!(map_cmdline_to_unit("/usr/bin/k2cam"), Some("webcamd.service"));
        assert_eq!(map_cmdline_to_unit("/usr/bin/k2klippy"), Some("klipper.service"));
        assert_eq!(map_cmdline_to_unit("/usr/bin/k2raker"), Some("moonraker.service"));
        assert_eq!(map_cmdline_to_unit("sh -c k2klippy"), Some("klipper.service"));
        assert_eq!(map_cmdline_to_unit("sh -c k2screen"), Some("k2screen.service"));
        assert_eq!(map_cmdline_to_unit("sh -c k2busd"), Some("klipper-k2busd.service"));
        assert_eq!(map_cmdline_to_unit("sh -c k2cam"), Some("webcamd.service"));
        assert_eq!(map_cmdline_to_unit("/usr/bin/unrelated"), None);
    }

    #[test]
    fn cgroup_v2_helper_sets_pids_max_and_writes_cgroup_kill() {
        let root = TempDir::new("cgroup");
        fs::write(root.0.join("cgroup.controllers"), "pids\n").unwrap();
        fs::write(root.0.join("cgroup.subtree_control"), "").unwrap();

        enable_cgroup_pids_controller(&root.0);
        assert_eq!(
            fs::read_to_string(root.0.join("cgroup.subtree_control")).unwrap(),
            "+pids\n"
        );

        let cg_cam = ServiceCgroup::create(&root.0, "k2cam").expect("k2cam cgroup");
        assert_eq!(
            fs::read_to_string(root.0.join("k2-k2cam/pids.max")).unwrap(),
            "64\n"
        );
        assert!(cg_cam.kill_tree());
        assert_eq!(
            fs::read_to_string(root.0.join("k2-k2cam/cgroup.kill")).unwrap(),
            "1\n"
        );

        // `k2host` stays uncapped (`pids.max` not written).
        let _cg_host = ServiceCgroup::create(&root.0, "k2host").expect("k2host cgroup");
        assert!(!root.0.join("k2-k2host/pids.max").exists());
    }

    #[test]
    fn hardware_watchdog_helper_pets_and_writes_magic_close() {
        let dir = TempDir::new("watchdog");
        let dev = dir.0.join("watchdog");
        fs::write(&dev, "").unwrap();

        let mut wdt = HardwareWatchdog::open(&dev, 1000).expect("open mock watchdog");
        // Within 4s interval -> no duplicate write; after 4s -> pets again; close writes 'V'.
        wdt.maybe_pet(2000);
        wdt.maybe_pet(6000);
        wdt.disarm_and_close();
        let data = fs::read_to_string(&dev).unwrap();
        assert_eq!(data, "11V");
    }
}
