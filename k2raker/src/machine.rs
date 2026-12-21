//! Native `s6` `[machine]` supervision, host system discovery, and 1 Hz `/proc`
//! telemetry (`ProcStatsSampler`) for `k2raker`.
//!
//! Eliminates Moonraker's `systemctl` and `ip -json -det address` polling
//! subprocesses (0.0 forks/sec idle and active) by reading `s6`'s 35-byte
//! `supervise/status` struct + `supervise/control` FIFO directly in-process,
//! watching `/run/service/*/supervise` via Linux `inotify`, and discovering
//! network interfaces via `libc::getifaddrs`.

use std::collections::{BTreeMap, VecDeque};
use std::ffi::{CStr, CString};
use std::fs::{self, OpenOptions};
use std::io::Write;
use std::net::{Ipv4Addr, Ipv6Addr};
use std::os::fd::RawFd;
use std::os::unix::ffi::OsStrExt;
use std::os::unix::process::CommandExt;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use rustc_hash::FxHashMap;
use serde::{Deserialize, Serialize};
use serde_json::{json, Map, Value};

use crate::{noop_notify, unix_now_f64, NotifyFn, RpcError, RpcResult, StopPipe};

/// Size in bytes of `s6`'s binary `supervise/status` structure (`s6_svstatus_unpack`).
pub const S6_SVSTATUS_SIZE: usize = 35;

/// Maximum number of 1 Hz samples retained in `ProcStatsSampler` rolling history.
pub const PROC_STATS_HISTORY_CAP: usize = 30;

/// Default allowed Moonraker service names in `$OKL_SHIM_STATE_DIR` test mode
/// (matching `os/src/systemctl.c` 100%).
pub const DEFAULT_SHIM_SERVICES: &[&str] = &[
    "klipper",
    "moonraker",
    "klipper-k2busd",
    "webcamd",
    "KlipperScreen",
];

/// All service names recognized and mapped to `s6` service directories.
pub const ALLOWED_S6_SERVICES: &[&str] = &[
    "k2host",
    "klipper",
    "moonraker",
    "klipper-k2busd",
    "k2busd",
    "webcamd",
    "k2cam",
    "KlipperScreen",
    "k2screen",
    "nginx",
    "dropbear",
    "net-eth0",
    "net-wlan0",
    "ntpd",
    "getty",
    "tune-irq",
];

/// Strip an optional `.service` suffix from a systemd/Moonraker unit name.
pub fn strip_service_suffix(raw: &str) -> &str {
    let trimmed = raw.trim();
    if trimmed.len() > ".service".len() {
        if let Some(stem) = trimmed.strip_suffix(".service") {
            return stem;
        }
    }
    trimmed
}

/// Map a Moonraker service name to its `s6` directory name under `/run/service`
/// (matching `os/src/systemctl.c` `map_s6_dir`).
pub fn map_s6_service_name(raw_svc: &str) -> Option<&'static str> {
    match strip_service_suffix(raw_svc) {
        "k2host" => Some("k2host"),
        "klipper" => Some("klipper"),
        "moonraker" => Some("moonraker"),
        "klipper-k2busd" | "k2busd" => Some("k2busd"),
        "webcamd" | "k2cam" => Some("k2cam"),
        "KlipperScreen" | "k2screen" => Some("k2screen"),
        "nginx" => Some("nginx"),
        "dropbear" => Some("dropbear"),
        "net-eth0" => Some("net-eth0"),
        "net-wlan0" => Some("net-wlan0"),
        "ntpd" => Some("ntpd"),
        "getty" => Some("getty"),
        "tune-irq" => Some("tune-irq"),
        _ => None,
    }
}

/// Unpacked representation of `s6`'s 35-byte `supervise/status` record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct S6SvStatus {
    pub pid: u64,
    pub wstat: u16,
    pub paused: bool,
    pub finishing: bool,
    pub want_up: bool,
    pub ready: bool,
}

impl S6SvStatus {
    /// Matches `s6-svstat -o up` and `os/src/systemctl.c`: active iff `pid != 0 && !finishing`.
    pub fn is_up(&self) -> bool {
        self.pid != 0 && !self.finishing
    }
}

/// Parse `s6`'s 35-byte `supervise/status` binary buffer:
/// - bytes `0..12`: TAI64N stamp
/// - bytes `12..24`: TAI64N readystamp
/// - bytes `24..32`: big-endian `u64` pid
/// - bytes `32..34`: big-endian `u16` wstat
/// - byte `34`: flags (`bit 0 = paused`, `bit 1 = finishing`, `bit 2 = wantup`, `bit 3 = ready`)
pub fn parse_s6_svstatus(buf: &[u8]) -> Option<S6SvStatus> {
    if buf.len() < S6_SVSTATUS_SIZE {
        return None;
    }
    let pid = u64::from_be_bytes([
        buf[24], buf[25], buf[26], buf[27], buf[28], buf[29], buf[30], buf[31],
    ]);
    let wstat = u16::from_be_bytes([buf[32], buf[33]]);
    let flags = buf[34];
    Some(S6SvStatus {
        pid,
        wstat,
        paused: (flags & 0x01) != 0,
        finishing: (flags & 0x02) != 0,
        want_up: (flags & 0x04) != 0,
        ready: (flags & 0x08) != 0,
    })
}

fn path_to_cstring(path: &Path) -> Option<CString> {
    CString::new(path.as_os_str().as_bytes()).ok()
}

/// Zero-fork `s6` service health check on `<service_dir>`:
/// 1. Opens `<service_dir>/supervise/control` with `O_WRONLY | O_NONBLOCK | O_CLOEXEC`
///    to verify `s6-supervise` is alive and holding the read end of the control FIFO (`ENXIO` if dead).
/// 2. Reads `<service_dir>/supervise/status` (35 bytes) and checks `pid != 0 && !finishing`.
pub fn check_s6_dir_up(service_dir: &Path) -> bool {
    let ctl_path = service_dir.join("supervise/control");
    let Some(c_ctl) = path_to_cstring(&ctl_path) else {
        return false;
    };
    let ctl_fd = unsafe {
        libc::open(
            c_ctl.as_ptr(),
            libc::O_WRONLY | libc::O_NONBLOCK | libc::O_CLOEXEC,
        )
    };
    if ctl_fd < 0 {
        return false;
    }
    unsafe {
        libc::close(ctl_fd);
    }

    let status_path = service_dir.join("supervise/status");
    let Some(c_status) = path_to_cstring(&status_path) else {
        return false;
    };
    let fd = unsafe { libc::open(c_status.as_ptr(), libc::O_RDONLY | libc::O_CLOEXEC) };
    if fd < 0 {
        return false;
    }

    let mut buf = [0u8; S6_SVSTATUS_SIZE];
    let mut got = 0usize;
    while got < S6_SVSTATUS_SIZE {
        let r = unsafe {
            libc::read(
                fd,
                buf.as_mut_ptr().add(got) as *mut libc::c_void,
                S6_SVSTATUS_SIZE - got,
            )
        };
        if r < 0 {
            let err = std::io::Error::last_os_error();
            if err.raw_os_error() == Some(libc::EINTR) {
                continue;
            }
            unsafe {
                libc::close(fd);
            }
            return false;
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
        return false;
    }
    parse_s6_svstatus(&buf).map(|s| s.is_up()).unwrap_or(false)
}

/// Moonraker service state entry (`{"active_state": "active"|"inactive", "sub_state": "running"|"dead"}`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ServiceState {
    pub active_state: String,
    pub sub_state: String,
}

impl ServiceState {
    pub fn from_up(up: bool) -> Self {
        if up {
            Self {
                active_state: "active".to_string(),
                sub_state: "running".to_string(),
            }
        } else {
            Self {
                active_state: "inactive".to_string(),
                sub_state: "dead".to_string(),
            }
        }
    }
}

/// Discovered IP address entry inside `/machine/system_info` `network.<iface>.ip_addresses`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct NetworkIpAddress {
    pub family: String,
    pub address: String,
    pub is_link_local: bool,
}

/// Discovered network interface inside `/machine/system_info` `network.<iface>`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct NetworkInterfaceInfo {
    pub mac_address: String,
    pub ip_addresses: Vec<NetworkIpAddress>,
}

/// Discover active non-loopback network interfaces and their IPv4/IPv6 addresses via
/// `libc::getifaddrs` + `/sys/class/net/<iface>/address` (zero `ip` subprocess forks!).
pub fn discover_network_interfaces() -> BTreeMap<String, NetworkInterfaceInfo> {
    let mut raw_ips: BTreeMap<String, Vec<NetworkIpAddress>> = BTreeMap::new();
    unsafe {
        let mut addrs: *mut libc::ifaddrs = std::ptr::null_mut();
        if libc::getifaddrs(&mut addrs) != 0 || addrs.is_null() {
            return BTreeMap::new();
        }
        let mut cur = addrs;
        while !cur.is_null() {
            let ifa = &*cur;
            if !ifa.ifa_name.is_null() && !ifa.ifa_addr.is_null() {
                let flags = ifa.ifa_flags as libc::c_int;
                if (flags & libc::IFF_UP) != 0 && (flags & libc::IFF_LOOPBACK) == 0 {
                    let name = CStr::from_ptr(ifa.ifa_name as *const libc::c_char)
                        .to_string_lossy()
                        .into_owned();
                    let family = (*ifa.ifa_addr).sa_family as i32;
                    if family == libc::AF_INET {
                        let sin = &*(ifa.ifa_addr as *const libc::sockaddr_in);
                        let ipv4 = Ipv4Addr::from(sin.sin_addr.s_addr.to_ne_bytes());
                        if !ipv4.is_unspecified() && !ipv4.is_loopback() {
                            let oct = ipv4.octets();
                            let is_link_local = oct[0] == 169 && oct[1] == 254;
                            raw_ips.entry(name).or_default().push(NetworkIpAddress {
                                family: "ipv4".to_string(),
                                address: ipv4.to_string(),
                                is_link_local,
                            });
                        }
                    } else if family == libc::AF_INET6 {
                        let sin6 = &*(ifa.ifa_addr as *const libc::sockaddr_in6);
                        let ipv6 = Ipv6Addr::from(sin6.sin6_addr.s6_addr);
                        if !ipv6.is_unspecified() && !ipv6.is_loopback() {
                            let is_link_local = (ipv6.segments()[0] & 0xffc0) == 0xfe80;
                            raw_ips.entry(name).or_default().push(NetworkIpAddress {
                                family: "ipv6".to_string(),
                                address: ipv6.to_string(),
                                is_link_local,
                            });
                        }
                    }
                }
            }
            cur = ifa.ifa_next;
        }
        libc::freeifaddrs(addrs);
    }

    let mut out = BTreeMap::new();
    for (ifname, ips) in raw_ips {
        if ips.is_empty() {
            continue;
        }
        let mac_path = Path::new("/sys/class/net").join(&ifname).join("address");
        let mac_address = fs::read_to_string(mac_path)
            .map(|s| s.trim().to_string())
            .unwrap_or_default();
        out.insert(
            ifname,
            NetworkInterfaceInfo {
                mac_address,
                ip_addresses: ips,
            },
        );
    }
    out
}

fn unquote_os_release_val(raw: &str) -> String {
    let s = raw.trim();
    if s.len() >= 2
        && ((s.starts_with('"') && s.ends_with('"')) || (s.starts_with('\'') && s.ends_with('\'')))
    {
        s[1..s.len() - 1]
            .replace("\\\"", "\"")
            .replace("\\\\", "\\")
    } else {
        s.to_string()
    }
}

/// Parse `/etc/os-release` content + kernel release into Moonraker's `distribution` object.
pub fn parse_os_release(os_release_text: &str, kernel_version: &str) -> Value {
    let mut kv: FxHashMap<String, String> = FxHashMap::default();
    for line in os_release_text.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        if let Some((k, v)) = trimmed.split_once('=') {
            kv.insert(k.trim().to_string(), unquote_os_release_val(v));
        }
    }

    let name = kv
        .get("PRETTY_NAME")
        .or_else(|| kv.get("NAME"))
        .cloned()
        .unwrap_or_else(|| "K2-OpenKlipper OS".to_string());
    let id = kv
        .get("ID")
        .cloned()
        .unwrap_or_else(|| "k2os".to_string());
    let version = kv
        .get("VERSION_ID")
        .or_else(|| kv.get("VERSION"))
        .cloned()
        .unwrap_or_default();
    let like = kv.get("ID_LIKE").cloned().unwrap_or_default();
    let codename = kv.get("VERSION_CODENAME").cloned().unwrap_or_default();

    let mut segs = version.split('.');
    let take_digits = |opt: Option<&str>| -> String {
        let s = opt.unwrap_or("");
        s.chars().take_while(|c| c.is_ascii_digit()).collect()
    };
    let major = take_digits(segs.next());
    let minor = take_digits(segs.next());
    let build_number = take_digits(segs.next());

    let mut release_info = Map::new();
    for (k, v) in &kv {
        release_info.insert(k.to_ascii_lowercase(), Value::String(v.clone()));
    }

    json!({
        "name": name,
        "id": id,
        "version": version,
        "version_parts": {
            "major": major,
            "minor": minor,
            "build_number": build_number,
        },
        "like": like,
        "codename": codename,
        "release_info": release_info,
        "kernel_version": kernel_version,
    })
}

fn uname_info() -> (String, String) {
    unsafe {
        let mut uts: libc::utsname = std::mem::zeroed();
        if libc::uname(&mut uts) == 0 {
            let release = CStr::from_ptr(uts.release.as_ptr() as *const libc::c_char)
                .to_string_lossy()
                .into_owned();
            let machine = CStr::from_ptr(uts.machine.as_ptr() as *const libc::c_char)
                .to_string_lossy()
                .into_owned();
            return (release, machine);
        }
    }
    ("unknown".to_string(), std::env::consts::ARCH.to_string())
}

fn parse_board_identity(text: &str) -> FxHashMap<String, String> {
    let mut map = FxHashMap::default();
    for line in text.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        if let Some((k, v)) = trimmed.split_once('=') {
            map.insert(k.trim().to_string(), v.trim().to_string());
        }
    }
    map
}

/// Parse `/proc/cpuinfo`, optional `/mnt/UDISK/.system/board-identity`, and `/proc/meminfo`
/// into Moonraker's `cpu_info` object (`u64` memory total for 32-bit ARMv7 safety).
pub fn parse_cpu_info(
    cpuinfo_text: &str,
    board_identity_text: Option<&str>,
    meminfo_text: &str,
    machine_arch: &str,
) -> Value {
    let mut processor_count: u64 = 0;
    let mut cpu_desc = String::new();
    let mut hardware_desc = String::new();
    let mut serial_number = String::new();
    let mut model = String::new();

    for line in cpuinfo_text.lines() {
        let Some((raw_k, raw_v)) = line.split_once(':') else {
            continue;
        };
        let key = raw_k.trim();
        let val = raw_v.trim();
        match key {
            "processor" => {
                processor_count = processor_count.saturating_add(1);
            }
            "model name" | "Processor" if cpu_desc.is_empty() && !val.is_empty() => {
                cpu_desc = val.to_string();
            }
            "Hardware" if !val.is_empty() => {
                hardware_desc = val.to_string();
            }
            "Serial" if !val.is_empty() => {
                let stripped = val.trim_start_matches('0');
                serial_number = if stripped.is_empty() {
                    "0".to_string()
                } else {
                    stripped.to_string()
                };
            }
            "Model" if !val.is_empty() => {
                model = val.to_string();
            }
            _ => {}
        }
    }

    if processor_count == 0 {
        processor_count = thread::available_parallelism()
            .map(|n| n.get() as u64)
            .unwrap_or(2);
    }
    if cpu_desc.is_empty() {
        cpu_desc = "ARMv7 Processor rev 5 (v7l)".to_string();
    }
    if hardware_desc.is_empty() {
        hardware_desc = "Allwinner T113-i".to_string();
    }

    if let Some(bid) = board_identity_text {
        let bmap = parse_board_identity(bid);
        if model.is_empty() {
            if let Some(m) = bmap.get("model") {
                model = match m.as_str() {
                    "F008" => "Creality K2 Plus (Allwinner T113-i)".to_string(),
                    "F012" => "Creality K2 Pro (Allwinner T113-i)".to_string(),
                    "F021" => "Creality K2 (Allwinner T113-i)".to_string(),
                    other => format!("{other} (Allwinner T113-i)"),
                };
            } else if let Some(b) = bmap.get("board") {
                model = format!("{b} (Allwinner T113-i)");
            }
        }
        if (serial_number.is_empty() || serial_number == "0") && bmap.contains_key("sn") {
            if let Some(sn) = bmap.get("sn") {
                if !sn.is_empty() {
                    serial_number = sn.clone();
                }
            }
        }
    }
    if serial_number.is_empty() {
        serial_number = "0".to_string();
    }

    let total_memory = parse_proc_meminfo(meminfo_text).map(|m| m.total);
    let memory_units = if total_memory.is_some() { "kB" } else { "" };
    let bits = if cfg!(target_pointer_width = "32") {
        "32bit"
    } else {
        "64bit"
    };

    json!({
        "cpu_count": processor_count,
        "bits": bits,
        "processor": machine_arch,
        "cpu_desc": cpu_desc,
        "serial_number": serial_number,
        "hardware_desc": hardware_desc,
        "model": model,
        "total_memory": total_memory,
        "memory_units": memory_units,
    })
}

fn read_sd_info() -> Value {
    let cid_path = Path::new("/sys/block/mmcblk0/device/cid");
    let Ok(cid_raw) = fs::read_to_string(cid_path) else {
        return json!({});
    };
    let cid = cid_raw.trim().to_ascii_lowercase();
    if cid.len() < 30 {
        return json!({});
    }
    let mid = &cid[0..2];
    let manufacturer = match mid {
        "1b" => "Samsung",
        "03" => "Sandisk",
        "74" => "PNY",
        _ => "Unknown",
    };
    let oem_id = &cid[2..6];
    let mut prod_bytes = Vec::with_capacity(5);
    for i in (6..16).step_by(2) {
        if let Ok(b) = u8::from_str_radix(&cid[i..i + 2], 16) {
            if b.is_ascii_graphic() || b == b' ' {
                prod_bytes.push(b);
            }
        }
    }
    let product_name = String::from_utf8_lossy(&prod_bytes).into_owned();
    let rev_maj = u8::from_str_radix(&cid[16..17], 16).unwrap_or(0);
    let rev_min = u8::from_str_radix(&cid[17..18], 16).unwrap_or(0);
    let product_revision = format!("{rev_maj}.{rev_min}");
    let serial_number = &cid[18..26];
    let mfg_year = u32::from_str_radix(&cid[27..29], 16).unwrap_or(0) + 2000;
    let mfg_month = u32::from_str_radix(&cid[29..30], 16).unwrap_or(0);
    let manufacturer_date = format!("{mfg_month}/{mfg_year}");

    let mut capacity = "Unknown".to_string();
    let mut total_bytes: u64 = 0;
    if let Ok(csd_raw) = fs::read_to_string("/sys/block/mmcblk0/device/csd") {
        let csd_hex = csd_raw.trim();
        if csd_hex.len() >= 32 {
            let mut csd = [0u8; 16];
            let mut ok = true;
            for (idx, slot) in csd.iter_mut().enumerate() {
                if let Ok(b) = u8::from_str_radix(&csd_hex[idx * 2..idx * 2 + 2], 16) {
                    *slot = b;
                } else {
                    ok = false;
                    break;
                }
            }
            if ok {
                let csd_type = (csd[0] >> 6) & 0x3;
                if csd_type == 0 {
                    let max_block_len = 1u64 << (csd[5] & 0x0F);
                    let c_size = (((csd[6] & 0x03) as u64) << 10)
                        | ((csd[7] as u64) << 2)
                        | (((csd[8] >> 6) & 0x03) as u64);
                    let c_mult_reg = (((csd[9] & 0x03) as u32) << 1) | ((csd[10] >> 7) as u32);
                    let c_mult = 1u64 << (c_mult_reg + 2);
                    total_bytes = (c_size + 1)
                        .saturating_mul(c_mult)
                        .saturating_mul(max_block_len);
                    capacity = format!("{:.1} MiB", (total_bytes as f64) / (1024.0 * 1024.0));
                } else if csd_type == 1 {
                    let c_size = (((csd[7] & 0x3F) as u64) << 16)
                        | ((csd[8] as u64) << 8)
                        | (csd[9] as u64);
                    total_bytes = (c_size + 1).saturating_mul(512 * 1024);
                    capacity = format!(
                        "{:.1} GiB",
                        (total_bytes as f64) / (1024.0 * 1024.0 * 1024.0)
                    );
                } else if csd_type == 2 {
                    let c_size = (((csd[6] & 0x0F) as u64) << 24)
                        | ((csd[7] as u64) << 16)
                        | ((csd[8] as u64) << 8)
                        | (csd[9] as u64);
                    total_bytes = (c_size + 1).saturating_mul(512 * 1024);
                    capacity = format!(
                        "{:.1} TiB",
                        (total_bytes as f64) / (1024.0 * 1024.0 * 1024.0 * 1024.0)
                    );
                }
            }
        }
    }

    json!({
        "manufacturer_id": mid,
        "manufacturer": manufacturer,
        "oem_id": oem_id,
        "product_name": product_name,
        "product_revision": product_revision,
        "serial_number": serial_number,
        "manufacturer_date": manufacturer_date,
        "capacity": capacity,
        "total_bytes": total_bytes,
    })
}

/// Optional in-process service lifecycle hook used by unified single-process `k2host`
/// so `"klipper"` service `start`/`stop`/`restart` controls `k2klippy` (`CPU1`) directly
/// in memory without dropping `k2raker`'s HTTP/WebSocket server or embedded `k2busd`.
pub trait InProcessServiceHook: Send + Sync + 'static {
    fn is_klipper_running(&self) -> bool;
    fn control_klipper(&self, action: &str) -> RpcResult<()>;
    fn has_embedded_busd(&self) -> bool;
    fn is_embedded_busd_running(&self) -> bool;
}

/// Configuration options for [`MachineManager`].
#[derive(Clone)]
pub struct MachineOptions {
    pub data_path: PathBuf,
    pub provider: String,
    pub shutdown_action: String,
    /// Optional explicit shim state dir (overrides `$OKL_SHIM_STATE_DIR` for thread-safe tests).
    pub shim_state_dir: Option<PathBuf>,
    /// Optional explicit s6 service dir (overrides `$OKL_S6_SERVICE_DIR` for thread-safe tests).
    pub s6_service_dir: Option<PathBuf>,
    /// Optional explicit board-identity file path (overrides `$OKL_BOARD_IDENTITY`).
    pub board_identity_path: Option<PathBuf>,
    /// Spawn background `inotify` + 2s service watcher thread.
    pub spawn_watcher: bool,
    /// Optional unified single-process lifecycle hook for `"klipper"` and embedded `"k2busd"`.
    pub inprocess_hook: Option<Arc<dyn InProcessServiceHook>>,
}

impl std::fmt::Debug for MachineOptions {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MachineOptions")
            .field("data_path", &self.data_path)
            .field("provider", &self.provider)
            .field("shutdown_action", &self.shutdown_action)
            .field("shim_state_dir", &self.shim_state_dir)
            .field("s6_service_dir", &self.s6_service_dir)
            .field("board_identity_path", &self.board_identity_path)
            .field("spawn_watcher", &self.spawn_watcher)
            .field("has_inprocess_hook", &self.inprocess_hook.is_some())
            .finish()
    }
}

impl Default for MachineOptions {
    fn default() -> Self {
        Self {
            data_path: PathBuf::from("/mnt/UDISK/printer_data_mainline"),
            provider: "systemd_cli".to_string(),
            shutdown_action: "poweroff".to_string(),
            shim_state_dir: None,
            s6_service_dir: None,
            board_identity_path: None,
            spawn_watcher: true,
            inprocess_hook: None,
        }
    }
}

struct MachineInner {
    available_services: Vec<String>,
    service_state: BTreeMap<String, ServiceState>,
    network: BTreeMap<String, NetworkInterfaceInfo>,
}

/// Native `s6` `[machine]` service manager & host discovery provider.
pub struct MachineManager {
    opts: MachineOptions,
    notify: NotifyFn,
    static_cpu_info: Value,
    static_distribution: Value,
    static_sd_info: Value,
    hostname_str: Mutex<String>,
    printer_model_str: String,
    extra_allowed_services: Vec<String>,
    inner: Mutex<MachineInner>,
    stopped: AtomicBool,
    stop_pipe: StopPipe,
    watcher_thread: Mutex<Option<JoinHandle<()>>>,
}

impl MachineManager {
    pub fn new(data_path: PathBuf, provider: String, notify: NotifyFn) -> Arc<Self> {
        let opts = MachineOptions {
            data_path,
            provider: if provider.is_empty() {
                "systemd_cli".to_string()
            } else {
                provider
            },
            ..MachineOptions::default()
        };
        Self::with_options(opts, notify)
    }

    pub fn with_options(opts: MachineOptions, notify: NotifyFn) -> Arc<Self> {
        let (kernel_ver, machine_arch) = uname_info();
        let os_rel_txt = fs::read_to_string("/etc/os-release").unwrap_or_default();
        let static_distribution = parse_os_release(&os_rel_txt, &kernel_ver);

        let cpuinfo_txt = fs::read_to_string("/proc/cpuinfo").unwrap_or_default();
        let meminfo_txt = fs::read_to_string("/proc/meminfo").unwrap_or_default();
        let bid_path = opts
            .board_identity_path
            .clone()
            .or_else(|| {
                std::env::var_os("OKL_BOARD_IDENTITY")
                    .filter(|v| !v.is_empty())
                    .map(PathBuf::from)
            })
            .unwrap_or_else(|| PathBuf::from("/mnt/UDISK/.system/board-identity"));
        let bid_txt = fs::read_to_string(&bid_path).ok();
        let static_cpu_info =
            parse_cpu_info(&cpuinfo_txt, bid_txt.as_deref(), &meminfo_txt, &machine_arch);
        let static_sd_info = read_sd_info();
        let hostname_str = read_local_hostname();
        let printer_model_str = static_cpu_info
            .get("model")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();

        let extra_allowed_services = read_asvc_file(&opts.data_path);
        let stop_pipe = StopPipe::new().expect("MachineManager StopPipe::new failed");

        let mgr = Arc::new(Self {
            opts: opts.clone(),
            notify,
            static_cpu_info,
            static_distribution,
            static_sd_info,
            hostname_str: Mutex::new(hostname_str),
            printer_model_str,
            extra_allowed_services,
            inner: Mutex::new(MachineInner {
                available_services: Vec::new(),
                service_state: BTreeMap::new(),
                network: discover_network_interfaces(),
            }),
            stopped: AtomicBool::new(false),
            stop_pipe,
            watcher_thread: Mutex::new(None),
        });

        mgr.refresh_service_states(false);

        if opts.spawn_watcher {
            let weak = Arc::downgrade(&mgr);
            let read_fd = mgr.stop_pipe.read_fd();
            if let Ok(handle) = thread::Builder::new()
                .name("k2raker-s6-watch".to_string())
                .spawn(move || run_s6_inotify_loop(weak, read_fd))
            {
                if let Ok(mut slot) = mgr.watcher_thread.lock() {
                    *slot = Some(handle);
                }
            }
        }

        mgr
    }

    pub fn stop(&self) {
        if !self.stopped.swap(true, Ordering::SeqCst) {
            self.stop_pipe.trigger();
        }
        if let Ok(mut slot) = self.watcher_thread.lock() {
            if let Some(handle) = slot.take() {
                if handle.thread().id() != thread::current().id() {
                    let _ = handle.join();
                }
            }
        }
    }

    pub fn shutdown(&self) {
        self.stop();
    }

    fn effective_shim_dir(&self) -> Option<PathBuf> {
        if let Some(ref p) = self.opts.shim_state_dir {
            return Some(p.clone());
        }
        std::env::var_os("OKL_SHIM_STATE_DIR")
            .filter(|v| !v.is_empty())
            .map(PathBuf::from)
    }

    fn effective_s6_root(&self) -> PathBuf {
        if let Some(ref p) = self.opts.s6_service_dir {
            return p.clone();
        }
        std::env::var_os("OKL_S6_SERVICE_DIR")
            .filter(|v| !v.is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from("/run/service"))
    }

    /// Check whether a single service is currently active (zero forks).
    pub fn is_service_running(&self, raw_svc: &str) -> bool {
        let svc = strip_service_suffix(raw_svc);
        if let Some(sdir) = self.effective_shim_dir() {
            return sdir.join(format!("{svc}.running")).exists();
        }
        if let Some(ref hook) = self.opts.inprocess_hook {
            if svc == "klipper" {
                return hook.is_klipper_running();
            }
            if (svc == "klipper-k2busd" || svc == "k2busd") && hook.has_embedded_busd() {
                return hook.is_embedded_busd_running();
            }
            if svc == "moonraker" {
                return true;
            }
        }
        let Some(s6_name) = map_s6_service_name(svc) else {
            return false;
        };
        let root = self.effective_s6_root();
        let dir = root.join(s6_name);
        if dir.is_dir() {
            return check_s6_dir_up(&dir);
        }
        if (s6_name == "k2busd" && Path::new("/var/run/k2busd.sock").exists())
            || s6_name == "klipper"
            || s6_name == "moonraker"
        {
            let host_dir = root.join("k2host");
            if host_dir.is_dir() {
                return check_s6_dir_up(&host_dir);
            }
        }
        false
    }

    fn discover_service_list(&self) -> Vec<String> {
        if let Some(sdir) = self.effective_shim_dir() {
            let list_file = sdir.join("services.list");
            if let Ok(txt) = fs::read_to_string(&list_file) {
                let mut svcs = Vec::new();
                for line in txt.lines() {
                    let s = strip_service_suffix(line);
                    if !s.is_empty() && !svcs.iter().any(|x| x == s) {
                        svcs.push(s.to_string());
                    }
                }
                if !svcs.is_empty() {
                    return svcs;
                }
            }
            return DEFAULT_SHIM_SERVICES
                .iter()
                .map(|s| (*s).to_string())
                .collect();
        }

        let root = self.effective_s6_root();
        let mut svcs = vec!["klipper".to_string(), "moonraker".to_string()];
        let has_busd = root.join("k2busd").is_dir()
            || self
                .opts
                .inprocess_hook
                .as_ref()
                .is_some_and(|h| h.has_embedded_busd())
            || (root.join("k2host").is_dir() && Path::new("/var/run/k2busd.sock").exists());
        if has_busd {
            svcs.push("klipper-k2busd".to_string());
        }
        if root.join("k2cam").is_dir() {
            svcs.push("webcamd".to_string());
        }
        if root.join("k2screen").is_dir() {
            svcs.push("k2screen".to_string());
        }
        for extra in &self.extra_allowed_services {
            if let Some(s6_name) = map_s6_service_name(extra) {
                if root.join(s6_name).is_dir() && !svcs.iter().any(|x| x == extra) {
                    svcs.push(extra.clone());
                }
            }
        }
        svcs
    }

    /// Re-evaluate all supervised service states in-process (0 forks) and emit
    /// `notify_service_state_changed` for any service whose state transitioned.
    pub fn refresh_service_states(&self, emit_notify: bool) {
        let svcs = self.discover_service_list();
        let mut next_states = BTreeMap::new();
        for svc in &svcs {
            let up = self.is_service_running(svc);
            next_states.insert(svc.clone(), ServiceState::from_up(up));
        }

        let mut changed: Vec<(String, ServiceState)> = Vec::new();
        if let Ok(mut guard) = self.inner.lock() {
            for (svc, new_st) in &next_states {
                let is_diff = match guard.service_state.get(svc) {
                    Some(old_st) => old_st != new_st,
                    None => true,
                };
                if is_diff {
                    changed.push((svc.clone(), new_st.clone()));
                }
            }
            guard.available_services = svcs;
            guard.service_state = next_states;
        }

        if emit_notify {
            for (svc, st) in changed {
                let mut payload = Map::new();
                payload.insert(svc, serde_json::to_value(st).unwrap_or(Value::Null));
                (self.notify)(
                    "notify_service_state_changed",
                    Value::Array(vec![Value::Object(payload)]),
                );
            }
        }
    }

    /// Refresh cached network interface map via `getifaddrs` (zero forks).
    pub fn refresh_network_interfaces(&self) {
        let net = discover_network_interfaces();
        if let Ok(mut guard) = self.inner.lock() {
            guard.network = net;
        }
    }

    pub fn available_services(&self) -> Vec<String> {
        self.inner
            .lock()
            .map(|g| g.available_services.clone())
            .unwrap_or_default()
    }

    pub fn service_states(&self) -> BTreeMap<String, ServiceState> {
        self.inner
            .lock()
            .map(|g| g.service_state.clone())
            .unwrap_or_default()
    }

    pub fn hostname(&self) -> String {
        self.hostname_str
            .lock()
            .map(|g| g.clone())
            .unwrap_or_else(|_| "k2plus".to_string())
    }

    /// Validate and persist a new RFC 1123 host label (without `.local`), updating
    /// `/etc/hostname` (persisted via K2OS `/overlay/k2os/upper/hostname`) and kernel hostname.
    pub fn set_hostname(&self, raw: &str) -> RpcResult<String> {
        let host = validate_hostname(raw).map_err(RpcError::bad_request)?;
        if let Some(sdir) = self.effective_shim_dir() {
            let _ = fs::create_dir_all(&sdir);
            let _ = fs::write(sdir.join("hostname"), format!("{host}\n"));
            let log_path = sdir.join("actions.log");
            if let Ok(mut f) = OpenOptions::new().create(true).append(true).open(&log_path) {
                let _ = writeln!(f, "set_hostname {host}");
            }
            if let Ok(mut g) = self.hostname_str.lock() {
                *g = host.clone();
            }
            return Ok(host);
        }

        let payload = format!("{host}\n");
        let tmp = Path::new("/etc/.hostname.tmp");
        let write_res = fs::write(tmp, payload.as_bytes())
            .and_then(|()| fs::rename(tmp, "/etc/hostname"))
            .or_else(|_| fs::write("/etc/hostname", payload.as_bytes()));
        if let Err(e) = write_res {
            return Err(RpcError::internal(format!(
                "Failed to write /etc/hostname: {e}"
            )));
        }
        unsafe {
            let _ = libc::sethostname(host.as_ptr() as *const libc::c_char, host.len());
        }
        // Prompt udhcpc on wlan0/eth0 to respawn with the updated Option 12 hostname
        // without dropping wpa_supplicant or releasing the current IPv4 lease.
        signal_udhcpc_hostname_reload(&[
            Path::new("/run/udhcpc-wlan0.pid"),
            Path::new("/run/udhcpc-eth0.pid"),
        ]);
        if let Ok(mut g) = self.hostname_str.lock() {
            *g = host.clone();
        }
        Ok(host)
    }

    pub fn printer_model(&self) -> &str {
        &self.printer_model_str
    }

    /// Zero-JSON typed network IP + service state summary for local UI snapshots.
    pub fn ui_network_and_services(&self) -> (Vec<String>, Vec<(String, bool)>) {
        let Ok(guard) = self.inner.lock() else {
            return (Vec::new(), Vec::new());
        };
        let mut ips = Vec::new();
        for info in guard.network.values() {
            for ip in &info.ip_addresses {
                if ip.family == "ipv4" && !ip.is_link_local {
                    ips.push(ip.address.clone());
                }
            }
        }
        let svcs = guard
            .service_state
            .iter()
            .map(|(name, st)| (name.clone(), st.active_state == "active"))
            .collect();
        (ips, svcs)
    }

    fn is_service_allowed(&self, svc: &str) -> bool {
        if svc.is_empty()
            || svc.contains('/')
            || svc.contains('\\')
            || svc.contains("..")
            || svc.contains('\0')
        {
            return false;
        }
        if ALLOWED_S6_SERVICES.contains(&svc) {
            return true;
        }
        if self.extra_allowed_services.iter().any(|s| s == svc) {
            return true;
        }
        if let Some(sdir) = self.effective_shim_dir() {
            let list_file = sdir.join("services.list");
            if let Ok(txt) = fs::read_to_string(list_file) {
                if txt.lines().any(|l| strip_service_suffix(l) == svc) {
                    return true;
                }
            }
        }
        false
    }

    /// Perform `"start"`, `"stop"`, or `"restart"` on an allowed supervised service.
    pub fn service_action(&self, raw_service: &str, raw_action: &str) -> RpcResult<Value> {
        let svc = strip_service_suffix(raw_service);
        let action = raw_action.trim().to_ascii_lowercase();
        let flag = match action.as_str() {
            "start" => "-u",
            "stop" => "-d",
            "restart" => "-r",
            _ => {
                return Err(RpcError::bad_request(format!(
                    "Invalid service action: {raw_action}"
                )));
            }
        };

        if !self.is_service_allowed(svc) {
            return Err(RpcError::bad_request(format!(
                "Service '{svc}' not allowed"
            )));
        }

        if svc == "moonraker" && action != "restart" {
            return Err(RpcError::bad_request(format!(
                "Service action '{action}' not available for moonraker"
            )));
        }

        if let Some(sdir) = self.effective_shim_dir() {
            let _ = fs::create_dir_all(&sdir);
            let log_path = sdir.join("actions.log");
            if let Ok(mut f) = OpenOptions::new().create(true).append(true).open(&log_path) {
                let _ = writeln!(f, "{action} {svc}");
            }
            let run_path = sdir.join(format!("{svc}.running"));
            if action == "start" || action == "restart" {
                let _ = fs::write(&run_path, b"");
            } else if action == "stop" {
                let _ = fs::remove_file(&run_path);
            }
            self.refresh_service_states(true);
            return Ok(json!("ok"));
        }

        if let Some(ref hook) = self.opts.inprocess_hook {
            if svc == "klipper" {
                hook.control_klipper(&action)?;
                self.refresh_service_states(true);
                return Ok(json!("ok"));
            }
        }

        let Some(s6_name) = map_s6_service_name(svc) else {
            return Err(RpcError::bad_request(format!(
                "Service '{svc}' not allowed"
            )));
        };
        let s6_root = self.effective_s6_root();
        let svc_dir = if (svc == "moonraker" || svc == "klipper") && s6_root.join("k2host").is_dir()
        {
            s6_root.join("k2host")
        } else {
            s6_root.join(s6_name)
        };

        if svc == "moonraker" {
            // Detached delayed restart so HTTP/WS response flushes cleanly first.
            let _ = thread::Builder::new()
                .name("k2raker-self-restart".to_string())
                .spawn(move || {
                    thread::sleep(Duration::from_millis(300));
                    if svc_dir.is_dir() {
                        let res = Command::new("s6-svc")
                            .arg("-r")
                            .arg(&svc_dir)
                            .process_group(0)
                            .stdin(Stdio::null())
                            .stdout(Stdio::null())
                            .stderr(Stdio::null())
                            .status();
                        if let Ok(st) = res {
                            if st.success() {
                                return;
                            }
                        }
                    }
                    std::process::exit(0);
                });
            return Ok(json!("ok"));
        }

        if !svc_dir.is_dir() {
            return Err(RpcError::bad_request(format!(
                "Service '{svc}' not installed"
            )));
        }

        let status = Command::new("s6-svc")
            .arg(flag)
            .arg(&svc_dir)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status()
            .map_err(|e| RpcError::internal(format!("Failed to execute s6-svc: {e}")))?;

        if !status.success() {
            return Err(RpcError::internal(format!(
                "s6-svc {flag} {} exited with {status}",
                svc_dir.display()
            )));
        }

        self.refresh_service_states(true);
        Ok(json!("ok"))
    }

    /// Trigger Moonraker self-restart (`POST /server/restart` / `server.restart`).
    pub fn restart_moonraker(&self) -> RpcResult<Value> {
        self.service_action("moonraker", "restart")
    }

    /// Trigger host `"reboot"` or `"shutdown"` (`POST /machine/reboot`, `POST /machine/shutdown`).
    pub fn host_power(&self, raw_action: &str) -> RpcResult<Value> {
        let action = raw_action.trim().to_ascii_lowercase();
        let (shim_word, bin_path) = match action.as_str() {
            "reboot" => ("reboot", "/sbin/reboot"),
            "shutdown" | "poweroff" => ("poweroff", "/sbin/poweroff"),
            "halt" => ("poweroff", "/sbin/halt"),
            _ => {
                return Err(RpcError::bad_request(format!(
                    "Unsupported machine power action: {raw_action}"
                )));
            }
        };

        if let Some(sdir) = self.effective_shim_dir() {
            let _ = fs::create_dir_all(&sdir);
            let log_path = sdir.join("actions.log");
            if let Ok(mut f) = OpenOptions::new().create(true).append(true).open(&log_path) {
                let _ = writeln!(f, "{shim_word}");
            }
            return Ok(json!("ok"));
        }

        let target_bin = bin_path.to_string();
        let _ = thread::Builder::new()
            .name(format!("k2raker-{shim_word}"))
            .spawn(move || {
                thread::sleep(Duration::from_millis(500));
                let _ = Command::new(&target_bin)
                    .process_group(0)
                    .stdin(Stdio::null())
                    .stdout(Stdio::null())
                    .stderr(Stdio::null())
                    .status();
            });
        Ok(json!("ok"))
    }

    /// Build the inner `system_info` JSON object.
    pub fn raw_system_info(&self) -> Value {
        self.refresh_service_states(false);
        let network = discover_network_interfaces();
        let (avail, svc_state) = match self.inner.lock() {
            Ok(mut g) => {
                g.network = network.clone();
                (g.available_services.clone(), g.service_state.clone())
            }
            Err(_) => (Vec::new(), BTreeMap::new()),
        };

        json!({
            "python": {
                "version": [3, 12, 0],
                "version_string": "k2raker-rust",
            },
            "cpu_info": self.static_cpu_info,
            "sd_info": self.static_sd_info,
            "distribution": self.static_distribution,
            "virtualization": {
                "virt_type": "none",
                "virt_identifier": "none",
            },
            "network": network,
            "canbus": {},
            "provider": self.opts.provider,
            "available_services": avail,
            "service_state": svc_state,
            "instance_ids": {
                "moonraker": "moonraker",
                "klipper": "klipper",
            },
        })
    }

    /// Build the full `GET /machine/system_info` (`machine.system_info`) response object
    /// `{"system_info": {...}}`.
    pub fn system_info(&self) -> Value {
        json!({
            "system_info": self.raw_system_info(),
        })
    }

    /// Build `GET /machine/sudo/info` response.
    pub fn sudo_info(&self, check_access: bool) -> Value {
        json!({
            "sudo_access": if check_access { Value::Bool(true) } else { Value::Null },
            "linux_user": "root",
            "sudo_requested": false,
            "request_messages": [],
        })
    }

    /// Build `GET /machine/peripherals/serial` response (zero forks).
    pub fn peripherals_serial(&self) -> Value {
        let mut devices = Vec::new();
        for dir_path in ["/dev/serial/by-id", "/dev/serial/by-path"] {
            if let Ok(entries) = fs::read_dir(dir_path) {
                for ent in entries.flatten() {
                    let p = ent.path();
                    let real = fs::canonicalize(&p).unwrap_or_else(|_| p.clone());
                    devices.push(json!({
                        "device_type": "hardware_uart",
                        "device_path": real.to_string_lossy(),
                        "device_name": ent.file_name().to_string_lossy(),
                        "driver_name": "serial",
                        "path_by_id": p.to_string_lossy(),
                    }));
                }
            }
        }
        json!({ "serial_devices": devices })
    }

    /// Build `GET /machine/peripherals/usb` response (zero forks).
    pub fn peripherals_usb(&self) -> Value {
        let mut devices = Vec::new();
        if let Ok(entries) = fs::read_dir("/sys/bus/usb/devices") {
            for ent in entries.flatten() {
                let p = ent.path();
                let Ok(vid) = fs::read_to_string(p.join("idVendor")) else {
                    continue;
                };
                let Ok(pid) = fs::read_to_string(p.join("idProduct")) else {
                    continue;
                };
                let busnum = fs::read_to_string(p.join("busnum"))
                    .ok()
                    .and_then(|s| s.trim().parse::<u64>().ok())
                    .unwrap_or(0);
                let devnum = fs::read_to_string(p.join("devnum"))
                    .ok()
                    .and_then(|s| s.trim().parse::<u64>().ok())
                    .unwrap_or(0);
                let manufacturer = fs::read_to_string(p.join("manufacturer"))
                    .ok()
                    .map(|s| s.trim().to_string());
                let product = fs::read_to_string(p.join("product"))
                    .ok()
                    .map(|s| s.trim().to_string());
                devices.push(json!({
                    "bus_num": busnum,
                    "device_num": devnum,
                    "usb_location": ent.file_name().to_string_lossy(),
                    "vendor_id": vid.trim(),
                    "product_id": pid.trim(),
                    "manufacturer": manufacturer,
                    "product": product,
                }));
            }
        }
        json!({ "usb_devices": devices })
    }

    /// Build `GET /machine/peripherals/video` response (zero forks).
    pub fn peripherals_video(&self) -> Value {
        let mut v4l2 = Vec::new();
        if let Ok(entries) = fs::read_dir("/sys/class/video4linux") {
            for ent in entries.flatten() {
                let dev_name = ent.file_name().to_string_lossy().into_owned();
                let cam_name = fs::read_to_string(ent.path().join("name"))
                    .map(|s| s.trim().to_string())
                    .unwrap_or_else(|_| dev_name.clone());
                v4l2.push(json!({
                    "camera_name": cam_name,
                    "hardware_bus": "usb",
                    "capabilities": ["VIDEO_CAPTURE"],
                    "version": "6.18",
                    "device_path": format!("/dev/{dev_name}"),
                    "path_by_id": Value::Null,
                    "path_by_path": Value::Null,
                    "usb_location": Value::Null,
                    "modes": [],
                }));
            }
        }
        json!({
            "v4l2_devices": v4l2,
            "libcamera_devices": [],
        })
    }

    /// Build `GET /machine/peripherals/canbus` response.
    pub fn peripherals_canbus(&self) -> Value {
        json!({ "can_uuids": [] })
    }
}

/// Validate and normalize an RFC 1123 host label (stripping optional `.local` suffix).
pub fn validate_hostname(raw: &str) -> Result<String, String> {
    let mut s = raw.trim().to_ascii_lowercase();
    if let Some(stripped) = s.strip_suffix(".local") {
        s = stripped.trim_end_matches('.').to_string();
    }
    if s.is_empty() || s.len() > 63 {
        return Err("Hostname must be 1–63 characters".to_string());
    }
    if s.starts_with('-') || s.ends_with('-') {
        return Err("Hostname cannot start or end with '-'".to_string());
    }
    if !s
        .bytes()
        .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'-')
    {
        return Err("Hostname may only contain a–z, 0–9, and '-'".to_string());
    }
    Ok(s)
}

/// Signal running `udhcpc` daemons (verified via `/proc/<pid>/comm`) to respawn with
/// the newly written `/etc/hostname` Option 12 without disturbing `wpa_supplicant`.
pub fn signal_udhcpc_hostname_reload(pidfiles: &[&Path]) -> usize {
    let mut signaled = 0usize;
    for path in pidfiles {
        let Ok(raw) = fs::read_to_string(path) else {
            continue;
        };
        let Ok(pid) = raw.trim().parse::<libc::pid_t>() else {
            continue;
        };
        if pid <= 1 {
            continue;
        }
        let comm_path = format!("/proc/{pid}/comm");
        let is_udhcpc = fs::read_to_string(comm_path)
            .map(|c| c.trim() == "udhcpc")
            .unwrap_or(false);
        if is_udhcpc {
            unsafe {
                if libc::kill(pid, libc::SIGTERM) == 0 {
                    signaled += 1;
                }
            }
        }
    }
    signaled
}

fn read_local_hostname() -> String {
    let mut buf = [0u8; 256];
    let rc = unsafe { libc::gethostname(buf.as_mut_ptr() as *mut libc::c_char, buf.len()) };
    if rc == 0 {
        let nul = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
        if let Ok(s) = std::str::from_utf8(&buf[..nul]) {
            let t = s.trim();
            if !t.is_empty() {
                return t.to_string();
            }
        }
    }
    fs::read_to_string("/etc/hostname")
        .ok()
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "k2plus".to_string())
}

impl Drop for MachineManager {
    fn drop(&mut self) {
        self.stop();
    }
}

fn read_asvc_file(data_path: &Path) -> Vec<String> {
    let asvc_path = data_path.join("moonraker.asvc");
    let Ok(txt) = fs::read_to_string(asvc_path) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for line in txt.lines() {
        let s = strip_service_suffix(line);
        if !s.is_empty() && !s.starts_with('#') && !out.iter().any(|x| x == s) {
            out.push(s.to_string());
        }
    }
    out
}

fn register_s6_inotify_watches(ifd: RawFd, mgr: &MachineManager) {
    if ifd < 0 {
        return;
    }

    if let Some(sdir) = mgr.effective_shim_dir() {
        let shim_mask = libc::IN_CLOSE_WRITE
            | libc::IN_MOVED_TO
            | libc::IN_ATTRIB
            | libc::IN_CREATE
            | libc::IN_DELETE;
        if let Some(c_dir) = path_to_cstring(&sdir) {
            unsafe {
                libc::inotify_add_watch(ifd, c_dir.as_ptr(), shim_mask);
            }
        }
        return;
    }

    // Do NOT watch `IN_CLOSE_WRITE` on `<svc>/supervise`: `check_s6_dir_up` probes
    // `supervise/control` with `open(O_WRONLY | O_NONBLOCK)` + `close()`, which emits
    // `IN_CLOSE_WRITE` on `supervise/` and would self-retrigger `inotify` in a tight loop!
    // `k2init` / `s6-supervise` updates `supervise/status` atomically via `rename()` (`IN_MOVED_TO`).
    let s6_mask = libc::IN_MOVED_TO | libc::IN_CREATE | libc::IN_DELETE;
    let root = mgr.effective_s6_root();
    if let Some(c_root) = path_to_cstring(&root) {
        unsafe {
            libc::inotify_add_watch(ifd, c_root.as_ptr(), s6_mask);
        }
    }
    if let Ok(entries) = fs::read_dir(&root) {
        for ent in entries.flatten() {
            let sup = ent.path().join("supervise");
            if sup.is_dir() {
                if let Some(c_sup) = path_to_cstring(&sup) {
                    unsafe {
                        libc::inotify_add_watch(ifd, c_sup.as_ptr(), s6_mask);
                    }
                }
            }
        }
    }
}

fn drain_inotify_fd(ifd: RawFd) -> bool {
    if ifd < 0 {
        return false;
    }
    let mut saw_create = false;
    let mut buf = [0u8; 2048];
    loop {
        let n = unsafe { libc::read(ifd, buf.as_mut_ptr() as *mut libc::c_void, buf.len()) };
        if n <= 0 {
            break;
        }
        let total = n as usize;
        let mut off = 0usize;
        while off + 16 <= total {
            let mask = u32::from_ne_bytes([
                buf[off + 4],
                buf[off + 5],
                buf[off + 6],
                buf[off + 7],
            ]);
            let name_len = u32::from_ne_bytes([
                buf[off + 12],
                buf[off + 13],
                buf[off + 14],
                buf[off + 15],
            ]) as usize;
            if (mask & (libc::IN_CREATE | libc::IN_MOVED_TO)) != 0 {
                saw_create = true;
            }
            off = off.saturating_add(16).saturating_add(name_len);
        }
    }
    saw_create
}

fn run_s6_inotify_loop(weak: std::sync::Weak<MachineManager>, stop_read_fd: RawFd) {
    let ifd = unsafe { libc::inotify_init1(libc::IN_NONBLOCK | libc::IN_CLOEXEC) };
    if let Some(mgr) = weak.upgrade() {
        register_s6_inotify_watches(ifd, &mgr);
    }

    let mut tick: u64 = 0;
    loop {
        let mut pfds = [
            libc::pollfd {
                fd: stop_read_fd,
                events: libc::POLLIN,
                revents: 0,
            },
            libc::pollfd {
                fd: ifd,
                events: libc::POLLIN,
                revents: 0,
            },
        ];
        let nfds: libc::nfds_t = if ifd >= 0 { 2 } else { 1 };
        let rc = unsafe { libc::poll(pfds.as_mut_ptr(), nfds, 2000) };
        if rc < 0 {
            let err = std::io::Error::last_os_error();
            if err.raw_os_error() == Some(libc::EINTR) {
                continue;
            }
            break;
        }
        if (pfds[0].revents & (libc::POLLIN | libc::POLLHUP | libc::POLLERR)) != 0 {
            break;
        }
        let Some(mgr) = weak.upgrade() else {
            break;
        };
        if mgr.stopped.load(Ordering::Relaxed) {
            break;
        }
        if ifd >= 0 && (pfds[1].revents & libc::POLLIN) != 0 {
            let saw_create = drain_inotify_fd(ifd);
            if saw_create {
                register_s6_inotify_watches(ifd, &mgr);
            }
        }
        mgr.refresh_service_states(true);
        tick = tick.wrapping_add(1);
        if tick % 5 == 0 {
            mgr.refresh_network_interfaces();
        }
    }

    if ifd >= 0 {
        unsafe {
            libc::close(ifd);
        }
    }
}

// ============================================================================
// 1 Hz Host & Self Telemetry (`ProcStatsSampler`)
// ============================================================================

fn round2(val: f64) -> f64 {
    if !val.is_finite() {
        0.0
    } else {
        (val * 100.0).round() / 100.0
    }
}

/// System memory statistics in KiB (`u64`), matching Moonraker `system_memory`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct SystemMemory {
    pub total: u64,
    pub available: u64,
    pub used: u64,
}

/// Network device counters from `/proc/net/dev` (`u64` counters for 32-bit ARMv7 safety!).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct NetDevStats {
    pub rx_bytes: u64,
    pub tx_bytes: u64,
    pub rx_packets: u64,
    pub tx_packets: u64,
    pub rx_errs: u64,
    pub tx_errs: u64,
    pub rx_drop: u64,
    pub tx_drop: u64,
    pub bandwidth: f64,
}

/// Single 1 Hz Moonraker process stat sample (`moonraker_stats`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MoonrakerStatSample {
    pub time: f64,
    pub cpu_usage: f64,
    pub memory: u64,
    pub mem_units: String,
}

/// Parse `/sys/class/thermal/thermal_zone0/temp` millidegree integer into Celsius.
pub fn parse_cpu_temp(text: &str) -> Option<f64> {
    let raw = text.trim().parse::<i64>().ok()?;
    Some((raw as f64) / 1000.0)
}

/// Parse `/proc/meminfo` into [`SystemMemory`] (in KiB, using `u64`).
pub fn parse_proc_meminfo(text: &str) -> Option<SystemMemory> {
    let mut total: Option<u64> = None;
    let mut available: Option<u64> = None;
    let mut free: u64 = 0;
    let mut buffers: u64 = 0;
    let mut cached: u64 = 0;

    for line in text.lines() {
        let mut parts = line.split_whitespace();
        let Some(key) = parts.next() else {
            continue;
        };
        let Some(val_str) = parts.next() else {
            continue;
        };
        let Ok(val) = val_str.parse::<u64>() else {
            continue;
        };
        match key {
            "MemTotal:" => total = Some(val),
            "MemAvailable:" => available = Some(val),
            "MemFree:" => free = val,
            "Buffers:" => buffers = val,
            "Cached:" => cached = val,
            _ => {}
        }
    }

    let tot = total?;
    let avail = available.unwrap_or_else(|| free.saturating_add(buffers).saturating_add(cached));
    let clamped_avail = avail.min(tot);
    Some(SystemMemory {
        total: tot,
        available: clamped_avail,
        used: tot.saturating_sub(clamped_avail),
    })
}

/// Parse `/proc/stat` `cpu*` lines into `(cpu_name, total_jiffies, idle_jiffies)` using `u64`.
pub fn parse_proc_stat_jiffies(text: &str) -> Vec<(String, u64, u64)> {
    let mut out = Vec::new();
    for line in text.lines() {
        let trimmed = line.trim_start();
        if !trimmed.starts_with("cpu") {
            continue;
        }
        let mut parts = trimmed.split_whitespace();
        let Some(name) = parts.next() else {
            continue;
        };
        if name != "cpu" && !name[3..].chars().all(|c| c.is_ascii_digit()) {
            continue;
        }
        let cols: Vec<u64> = parts.filter_map(|p| p.parse::<u64>().ok()).collect();
        if cols.len() < 4 {
            continue;
        }
        let sum = cols.iter().fold(0u64, |acc, &x| acc.saturating_add(x));
        let idle = cols[3];
        out.push((name.to_string(), sum, idle));
    }
    out
}

/// Parse `/proc/net/dev` into per-interface [`NetDevStats`] (`u64` byte/packet counters).
pub fn parse_proc_net_dev(
    text: &str,
    prev: Option<(&BTreeMap<String, NetDevStats>, f64)>,
) -> BTreeMap<String, NetDevStats> {
    let mut out = BTreeMap::new();
    for line in text.lines() {
        let Some((raw_dev, raw_cols)) = line.split_once(':') else {
            continue;
        };
        let dev = raw_dev.trim();
        if dev.is_empty() {
            continue;
        }
        let cols: Vec<&str> = raw_cols.split_whitespace().collect();
        if cols.len() < 12 {
            continue;
        }
        let parse_col = |idx: usize| -> u64 { cols[idx].parse::<u64>().unwrap_or(0) };
        let rx_bytes = parse_col(0);
        let rx_packets = parse_col(1);
        let rx_errs = parse_col(2);
        let rx_drop = parse_col(3);
        let tx_bytes = parse_col(8);
        let tx_packets = parse_col(9);
        let tx_errs = parse_col(10);
        let tx_drop = parse_col(11);

        let mut bandwidth = 0.0;
        if let Some((prev_map, dt_sec)) = prev {
            if dt_sec > 0.0 {
                if let Some(last) = prev_map.get(dev) {
                    let cur_total = rx_bytes.saturating_add(tx_bytes);
                    let last_total = last.rx_bytes.saturating_add(last.tx_bytes);
                    let delta = cur_total.saturating_sub(last_total);
                    bandwidth = round2((delta as f64) / dt_sec);
                }
            }
        }

        out.insert(
            dev.to_string(),
            NetDevStats {
                rx_bytes,
                tx_bytes,
                rx_packets,
                tx_packets,
                rx_errs,
                tx_errs,
                rx_drop,
                tx_drop,
                bandwidth,
            },
        );
    }
    out
}

/// Parse `/proc/self/stat` user+kernel CPU time in seconds (`(utime + stime) / clk_tck`).
/// Safely splits after the last `')'` in `(comm)` so thread names with spaces never shift columns.
pub fn parse_proc_self_stat_cpu_secs(text: &str, clk_tck: u64) -> Option<f64> {
    let rparen = text.rfind(')')?;
    let after = text.get(rparen + 1..)?.trim_start();
    let fields: Vec<&str> = after.split_whitespace().collect();
    // After `(comm)`, index 0 is field 3 (`state`), index 11 is field 14 (`utime`),
    // index 12 is field 15 (`stime`).
    let utime = fields.get(11)?.parse::<u64>().ok()?;
    let stime = fields.get(12)?.parse::<u64>().ok()?;
    let ticks = clk_tck.max(1) as f64;
    Some((utime.saturating_add(stime) as f64) / ticks)
}

/// Parse `/proc/self/statm` resident set size (`resident` pages -> KiB using `u64`).
pub fn parse_proc_self_statm_kb(text: &str, page_size_bytes: u64) -> Option<u64> {
    let mut parts = text.split_whitespace();
    let _total_pages = parts.next()?;
    let resident_pages = parts.next()?.parse::<u64>().ok()?;
    Some(resident_pages.saturating_mul(page_size_bytes) / 1024)
}

fn host_clk_tck() -> u64 {
    let v = unsafe { libc::sysconf(libc::_SC_CLK_TCK) };
    if v > 0 {
        v as u64
    } else {
        100
    }
}

fn host_page_size() -> u64 {
    let v = unsafe { libc::sysconf(libc::_SC_PAGESIZE) };
    if v > 0 {
        v as u64
    } else {
        4096
    }
}

fn read_system_uptime_secs() -> f64 {
    unsafe {
        let mut ts: libc::timespec = std::mem::zeroed();
        if libc::clock_gettime(libc::CLOCK_BOOTTIME, &mut ts) == 0 {
            return (ts.tv_sec as f64) + ((ts.tv_nsec as f64) / 1_000_000_000.0);
        }
    }
    if let Ok(txt) = fs::read_to_string("/proc/uptime") {
        if let Some(first) = txt.split_whitespace().next() {
            if let Ok(v) = first.parse::<f64>() {
                return v;
            }
        }
    }
    0.0
}

struct ProcStatsState {
    history: VecDeque<MoonrakerStatSample>,
    cpu_temp: Option<f64>,
    network: BTreeMap<String, NetDevStats>,
    last_cpu_jiffies: FxHashMap<String, (u64, u64)>,
    system_cpu_usage: BTreeMap<String, f64>,
    system_memory: SystemMemory,
    last_sample_instant: Option<Instant>,
    last_proc_cpu_secs: f64,
}

/// 1 Hz `/proc` & `/sys` telemetry sampler with 30-sample rolling history.
pub struct ProcStatsSampler {
    notify: NotifyFn,
    ws_count_fn: Arc<dyn Fn() -> usize + Send + Sync>,
    clk_tck: u64,
    page_size: u64,
    state: Mutex<ProcStatsState>,
    stopped: AtomicBool,
    stop_pipe: StopPipe,
    worker: Mutex<Option<JoinHandle<()>>>,
}

impl ProcStatsSampler {
    /// Create a sampler, record an initial baseline snapshot immediately, and spawn the 1 Hz thread.
    pub fn new(
        notify: NotifyFn,
        ws_count_fn: Arc<dyn Fn() -> usize + Send + Sync>,
    ) -> Arc<Self> {
        let sampler = Arc::new(Self::new_unstarted(notify, ws_count_fn));
        sampler.sample_once(false);

        let weak = Arc::downgrade(&sampler);
        let read_fd = sampler.stop_pipe.read_fd();
        if let Ok(handle) = thread::Builder::new()
            .name("k2raker-proc-stats".to_string())
            .spawn(move || run_proc_stats_loop(weak, read_fd))
        {
            if let Ok(mut slot) = sampler.worker.lock() {
                *slot = Some(handle);
            }
        }
        sampler
    }

    /// Create an unstarted sampler (for deterministic unit tests).
    pub fn new_unstarted(
        notify: NotifyFn,
        ws_count_fn: Arc<dyn Fn() -> usize + Send + Sync>,
    ) -> Self {
        let clk_tck = host_clk_tck();
        let page_size = host_page_size();
        let init_proc_cpu = fs::read_to_string("/proc/self/stat")
            .ok()
            .and_then(|s| parse_proc_self_stat_cpu_secs(&s, clk_tck))
            .unwrap_or(0.0);

        Self {
            notify,
            ws_count_fn,
            clk_tck,
            page_size,
            state: Mutex::new(ProcStatsState {
                history: VecDeque::with_capacity(PROC_STATS_HISTORY_CAP),
                cpu_temp: None,
                network: BTreeMap::new(),
                last_cpu_jiffies: FxHashMap::default(),
                system_cpu_usage: BTreeMap::new(),
                system_memory: SystemMemory::default(),
                last_sample_instant: None,
                last_proc_cpu_secs: init_proc_cpu,
            }),
            stopped: AtomicBool::new(false),
            stop_pipe: StopPipe::new().expect("ProcStatsSampler StopPipe::new failed"),
            worker: Mutex::new(None),
        }
    }

    pub fn for_testing() -> Self {
        Self::new_unstarted(noop_notify(), Arc::new(|| 0))
    }

    pub fn stop(&self) {
        if !self.stopped.swap(true, Ordering::SeqCst) {
            self.stop_pipe.trigger();
        }
        if let Ok(mut slot) = self.worker.lock() {
            if let Some(handle) = slot.take() {
                if handle.thread().id() != thread::current().id() {
                    let _ = handle.join();
                }
            }
        }
    }

    /// Perform one `/proc` + `/sys` sample (0 forks), append to rolling 30-sample queue,
    /// and optionally emit `notify_proc_stat_update`.
    pub fn sample_once(&self, emit_notify: bool) {
        let now_inst = Instant::now();
        let wall_now = unix_now_f64();

        let cpu_temp = fs::read_to_string("/sys/class/thermal/thermal_zone0/temp")
            .ok()
            .and_then(|s| parse_cpu_temp(&s));
        let proc_stat_txt = fs::read_to_string("/proc/stat").unwrap_or_default();
        let meminfo_txt = fs::read_to_string("/proc/meminfo").unwrap_or_default();
        let netdev_txt = fs::read_to_string("/proc/net/dev").unwrap_or_default();
        let self_stat_txt = fs::read_to_string("/proc/self/stat").unwrap_or_default();
        let self_statm_txt = fs::read_to_string("/proc/self/statm").unwrap_or_default();

        let proc_cpu_secs =
            parse_proc_self_stat_cpu_secs(&self_stat_txt, self.clk_tck).unwrap_or(0.0);
        let rss_kb = parse_proc_self_statm_kb(&self_statm_txt, self.page_size).unwrap_or(0);
        let parsed_jiffies = parse_proc_stat_jiffies(&proc_stat_txt);
        let parsed_mem = parse_proc_meminfo(&meminfo_txt);
        let ws_count = (self.ws_count_fn)();

        let notify_payload = {
            let Ok(mut st) = self.state.lock() else {
                return;
            };

            let dt_sec = st
                .last_sample_instant
                .map(|prev| now_inst.saturating_duration_since(prev).as_secs_f64())
                .unwrap_or(0.0);

            let cpu_usage_pct = if dt_sec > 0.001 {
                let cpu_delta = (proc_cpu_secs - st.last_proc_cpu_secs).max(0.0);
                round2((cpu_delta / dt_sec) * 100.0)
            } else {
                0.0
            };

            let prev_net_opt = if dt_sec > 0.001 && !st.network.is_empty() {
                Some((&st.network, dt_sec))
            } else {
                None
            };
            let next_net = parse_proc_net_dev(&netdev_txt, prev_net_opt);

            let mut next_cpu_usage = st.system_cpu_usage.clone();
            for (name, sum, idle) in parsed_jiffies {
                if let Some(&(last_sum, last_idle)) = st.last_cpu_jiffies.get(&name) {
                    let sum_delta = sum.saturating_sub(last_sum);
                    let idle_delta = idle.saturating_sub(last_idle);
                    if sum_delta > 0 {
                        let used = sum_delta.saturating_sub(idle_delta);
                        let pct = round2(100.0 * (used as f64) / (sum_delta as f64));
                        next_cpu_usage.insert(name.clone(), pct);
                    }
                } else {
                    next_cpu_usage.entry(name.clone()).or_insert(0.0);
                }
                st.last_cpu_jiffies.insert(name, (sum, idle));
            }

            if let Some(mem) = parsed_mem {
                st.system_memory = mem;
            }
            st.cpu_temp = cpu_temp;
            st.network = next_net;
            st.system_cpu_usage = next_cpu_usage;
            st.last_sample_instant = Some(now_inst);
            st.last_proc_cpu_secs = proc_cpu_secs;

            let sample = MoonrakerStatSample {
                time: wall_now,
                cpu_usage: cpu_usage_pct,
                memory: rss_kb,
                mem_units: "kB".to_string(),
            };
            if st.history.len() >= PROC_STATS_HISTORY_CAP {
                st.history.pop_front();
            }
            st.history.push_back(sample.clone());

            json!({
                "moonraker_stats": sample,
                "cpu_temp": st.cpu_temp,
                "network": st.network,
                "system_cpu_usage": st.system_cpu_usage,
                "system_memory": st.system_memory,
                "websocket_connections": ws_count,
            })
        };

        if emit_notify {
            (self.notify)(
                "notify_proc_stat_update",
                Value::Array(vec![notify_payload]),
            );
        }
    }

    /// Build the `GET /machine/proc_stats` (`machine.proc_stats`) response object.
    ///
    /// Note: `GET /machine/proc_stats` returns `"moonraker_stats"` as a rolling `Vec`
    /// of up to 30 samples, whereas `notify_proc_stat_update` sends the latest single sample.
    pub fn get_proc_stats(&self) -> Value {
        let ws_count = (self.ws_count_fn)();
        let uptime = read_system_uptime_secs();
        let Ok(st) = self.state.lock() else {
            return json!({
                "moonraker_stats": [],
                "throttled_state": { "bits": 0, "flags": [] },
                "cpu_temp": Value::Null,
                "network": {},
                "system_cpu_usage": {},
                "system_uptime": uptime,
                "system_memory": SystemMemory::default(),
                "websocket_connections": ws_count,
            });
        };

        let history_vec: Vec<&MoonrakerStatSample> = st.history.iter().collect();
        json!({
            "moonraker_stats": history_vec,
            "throttled_state": {
                "bits": 0,
                "flags": [],
            },
            "cpu_temp": st.cpu_temp,
            "network": st.network,
            "system_cpu_usage": st.system_cpu_usage,
            "system_uptime": uptime,
            "system_memory": st.system_memory,
            "websocket_connections": ws_count,
        })
    }

    /// Zero-JSON CPU temperature (°C) and memory usage summary for local UI snapshots.
    pub fn ui_health_snapshot(&self) -> (f32, u32, u32) {
        let Ok(st) = self.state.lock() else {
            return (0.0, 0, 0);
        };
        let cpu = st.cpu_temp.unwrap_or(0.0) as f32;
        let used = st.system_memory.used.min(u32::MAX as u64) as u32;
        let total = st.system_memory.total.min(u32::MAX as u64) as u32;
        (cpu, used, total)
    }
}

impl Drop for ProcStatsSampler {
    fn drop(&mut self) {
        self.stop();
    }
}

fn run_proc_stats_loop(weak: std::sync::Weak<ProcStatsSampler>, stop_read_fd: RawFd) {
    loop {
        let mut pfd = libc::pollfd {
            fd: stop_read_fd,
            events: libc::POLLIN,
            revents: 0,
        };
        let rc = unsafe { libc::poll(&mut pfd, 1, 1000) };
        if rc < 0 {
            let err = std::io::Error::last_os_error();
            if err.raw_os_error() == Some(libc::EINTR) {
                continue;
            }
            break;
        }
        if (pfd.revents & (libc::POLLIN | libc::POLLHUP | libc::POLLERR)) != 0 {
            break;
        }
        let Some(sampler) = weak.upgrade() else {
            break;
        };
        if sampler.stopped.load(Ordering::Relaxed) {
            break;
        }
        sampler.sample_once(true);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::AtomicU64;

    static TEST_COUNTER: AtomicU64 = AtomicU64::new(1);

    struct TempDir {
        path: PathBuf,
    }

    impl TempDir {
        fn new(prefix: &str) -> Self {
            let seq = TEST_COUNTER.fetch_add(1, Ordering::Relaxed);
            let pid = std::process::id();
            let path =
                std::env::temp_dir().join(format!("k2raker_machine_{prefix}_{pid}_{seq}"));
            let _ = fs::remove_dir_all(&path);
            fs::create_dir_all(&path).unwrap();
            Self { path }
        }
    }

    impl Drop for TempDir {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.path);
        }
    }

    #[test]
    fn test_s6_binary_svstatus_parsing_and_fifo_check() {
        let td = TempDir::new("s6bin");
        let svc_root = td.path.join("service");
        fs::create_dir_all(&svc_root).unwrap();

        let make_s6_svc = |name: &str, pid: u64, flags: u8, hold_reader: bool| -> Option<RawFd> {
            let sup = svc_root.join(name).join("supervise");
            fs::create_dir_all(&sup).unwrap();
            let ctl = sup.join("control");
            let c_ctl = path_to_cstring(&ctl).unwrap();
            assert_eq!(unsafe { libc::mkfifo(c_ctl.as_ptr(), 0o600) }, 0);
            let rfd = if hold_reader {
                let fd = unsafe {
                    libc::open(
                        c_ctl.as_ptr(),
                        libc::O_RDONLY | libc::O_NONBLOCK | libc::O_CLOEXEC,
                    )
                };
                assert!(fd >= 0);
                Some(fd)
            } else {
                None
            };
            let mut pack = [0u8; S6_SVSTATUS_SIZE];
            pack[24..32].copy_from_slice(&pid.to_be_bytes());
            pack[34] = flags;
            fs::write(sup.join("status"), pack).unwrap();
            rfd
        };

        let fd1 = make_s6_svc("klipper", 4242, 0x04, true).unwrap(); // UP
        let fd2 = make_s6_svc("moonraker", 0, 0x00, true).unwrap(); // DOWN (pid == 0)
        let fd3 = make_s6_svc("k2busd", 99, 0x02, true).unwrap(); // DOWN (finishing bit)
        let _ = make_s6_svc("k2cam", 777, 0x04, false); // DOWN (no FIFO reader -> ENXIO)

        let opts = MachineOptions {
            data_path: td.path.clone(),
            s6_service_dir: Some(svc_root),
            spawn_watcher: false,
            ..MachineOptions::default()
        };
        let mgr = MachineManager::with_options(opts, noop_notify());
        let states = mgr.service_states();

        assert_eq!(
            states.get("klipper"),
            Some(&ServiceState::from_up(true))
        );
        assert_eq!(
            states.get("moonraker"),
            Some(&ServiceState::from_up(false))
        );
        assert_eq!(
            states.get("klipper-k2busd"),
            Some(&ServiceState::from_up(false))
        );
        assert_eq!(
            states.get("webcamd"),
            Some(&ServiceState::from_up(false))
        );

        unsafe {
            libc::close(fd1);
            libc::close(fd2);
            libc::close(fd3);
        }
    }

    #[test]
    fn test_shim_state_dir_contract_and_notifications() {
        let td = TempDir::new("shim");
        let shim = td.path.join("shim");
        fs::create_dir_all(&shim).unwrap();

        let events: Arc<Mutex<Vec<(String, Value)>>> = Arc::new(Mutex::new(Vec::new()));
        let events_cb = Arc::clone(&events);
        let notify: NotifyFn = Arc::new(move |method, params| {
            events_cb
                .lock()
                .unwrap()
                .push((method.to_string(), params));
        });

        let opts = MachineOptions {
            data_path: td.path.clone(),
            shim_state_dir: Some(shim.clone()),
            spawn_watcher: false,
            ..MachineOptions::default()
        };
        let mgr = MachineManager::with_options(opts, notify);

        assert!(!mgr.is_service_running("klipper"));
        assert_eq!(
            mgr.service_action("klipper.service", "start").unwrap(),
            json!("ok")
        );
        assert!(mgr.is_service_running("klipper"));
        assert!(shim.join("klipper.running").exists());

        assert_eq!(
            mgr.service_action("webcamd", "restart").unwrap(),
            json!("ok")
        );
        assert!(mgr.is_service_running("webcamd"));

        assert_eq!(mgr.service_action("klipper", "stop").unwrap(), json!("ok"));
        assert!(!mgr.is_service_running("klipper"));

        // Moonraker rejects stop/start, allows restart
        assert!(mgr.service_action("moonraker", "stop").is_err());
        assert_eq!(
            mgr.service_action("moonraker", "restart").unwrap(),
            json!("ok")
        );

        // Disallowed/path-traversal service names rejected
        assert!(mgr.service_action("../evil", "start").is_err());
        assert!(mgr.service_action("unknown_daemon", "start").is_err());

        // Host power actions log exact words matching os/bin/shutdown & test_k2plus_fixes.py
        assert_eq!(mgr.host_power("reboot").unwrap(), json!("ok"));
        assert_eq!(mgr.host_power("shutdown").unwrap(), json!("ok"));

        let log_lines: Vec<String> = fs::read_to_string(shim.join("actions.log"))
            .unwrap()
            .lines()
            .map(|s| s.to_string())
            .collect();
        assert_eq!(
            log_lines,
            vec![
                "start klipper",
                "restart webcamd",
                "stop klipper",
                "restart moonraker",
                "reboot",
                "poweroff",
            ]
        );

        let captured = events.lock().unwrap();
        assert!(
            captured
                .iter()
                .any(|(m, _)| m == "notify_service_state_changed"),
            "expected notify_service_state_changed events"
        );
    }

    #[test]
    fn test_proc_stat_meminfo_netdev_and_self_parsers_u64_safe() {
        // Test > 4 GiB counters (exceeding u32::MAX on 32-bit ARMv7!)
        let net1 = "\
Inter-|   Receive                                                |  Transmit
 face |bytes    packets errs drop fifo frame compressed multicast|bytes    packets errs drop fifo colls carrier compressed
    lo: 7766816   17462    0    0    0     0          0         0  7766816   17462    0    0    0     0       0          0
 wlan0: 5000000000 10702   1    2    0     0          0         0 6000000000 43685    3    4    0     0       0          0
";
        let net2 = "\
Inter-|   Receive                                                |  Transmit
 face |bytes    packets errs drop fifo frame compressed multicast|bytes    packets errs drop fifo colls carrier compressed
    lo: 7766816   17462    0    0    0     0          0         0  7766816   17462    0    0    0     0       0          0
 wlan0: 5000100000 10750   1    2    0     0          0         0 6000200000 43700    3    4    0     0       0          0
";
        let p1 = parse_proc_net_dev(net1, None);
        assert_eq!(p1["wlan0"].rx_bytes, 5_000_000_000u64);
        assert_eq!(p1["wlan0"].tx_bytes, 6_000_000_000u64);

        let p2 = parse_proc_net_dev(net2, Some((&p1, 2.0)));
        assert_eq!(p2["wlan0"].bandwidth, 150_000.0);
        assert_eq!(p2["wlan0"].rx_errs, 1);
        assert_eq!(p2["wlan0"].tx_drop, 4);

        let mem_txt = "\
MemTotal:         494864 kB
MemFree:          120000 kB
MemAvailable:     384328 kB
Buffers:           10000 kB
Cached:           250000 kB
";
        let mem = parse_proc_meminfo(mem_txt).unwrap();
        assert_eq!(mem.total, 494_864);
        assert_eq!(mem.available, 384_328);
        assert_eq!(mem.used, 110_536);

        let stat_txt = "\
cpu  1000 20 300 8680 0 0 0 0 0 0
cpu0 600 10 200 4190 0 0 0 0 0 0
cpu1 400 10 100 4490 0 0 0 0 0 0
intr 12345
";
        let jif = parse_proc_stat_jiffies(stat_txt);
        assert_eq!(jif.len(), 3);
        assert_eq!(jif[0], ("cpu".to_string(), 10_000, 8_680));
        assert_eq!(jif[1], ("cpu0".to_string(), 5_000, 4_190));
        assert_eq!(jif[2], ("cpu1".to_string(), 5_000, 4_490));

        // Thread name with spaces & parentheses inside `/proc/self/stat`
        let self_stat = "1234 (k2raker (work)) S 1 1234 1234 0 -1 4194304 100 0 0 0 250 150 0 0 20 0 4 0 999 12345678 1024 4294967295";
        let cpu_s = parse_proc_self_stat_cpu_secs(self_stat, 100).unwrap();
        assert!((cpu_s - 4.0).abs() < 1e-9);

        let statm = "4096 1025 512 200 0 800 0\n";
        assert_eq!(parse_proc_self_statm_kb(statm, 4096), Some(4100));
        assert_eq!(parse_cpu_temp("26292\n"), Some(26.292));
    }

    #[test]
    fn test_os_release_cpuinfo_and_proc_stats_rolling_window() {
        let os_rel = "\
NAME=\"K2-OpenKlipper OS\"
ID=k2os
VERSION_ID=\"0.4.25-alpha.1\"
PRETTY_NAME=\"K2-OpenKlipper OS 0.4.25-alpha.1 (Nix/BusyBox/s6)\"
";
        let dist = parse_os_release(os_rel, "6.18.64-k2plus");
        assert_eq!(dist["id"], "k2os");
        assert_eq!(dist["kernel_version"], "6.18.64-k2plus");
        assert_eq!(dist["version_parts"]["major"], "0");
        assert_eq!(dist["version_parts"]["minor"], "4");
        assert_eq!(dist["version_parts"]["build_number"], "25");

        let cpuinfo = "\
processor\t: 0
model name\t: ARMv7 Processor rev 5 (v7l)

processor\t: 1
model name\t: ARMv7 Processor rev 5 (v7l)

Hardware\t: Allwinner T113-i
Serial\t\t: 0000000000000000
";
        let bid = "model=F008\nsn=TESTSN\n";
        let mem = "MemTotal: 494864 kB\nMemAvailable: 384328 kB\n";
        let ci = parse_cpu_info(cpuinfo, Some(bid), mem, "armv7l");
        assert_eq!(ci["cpu_count"], 2);
        assert_eq!(ci["hardware_desc"], "Allwinner T113-i");
        assert_eq!(ci["model"], "Creality K2 Plus (Allwinner T113-i)");
        assert_eq!(ci["serial_number"], "TESTSN");
        assert_eq!(ci["total_memory"], 494_864);

        let sampler = ProcStatsSampler::for_testing();
        for _ in 0..35 {
            sampler.sample_once(false);
        }
        let stats = sampler.get_proc_stats();
        let arr = stats["moonraker_stats"].as_array().unwrap();
        assert_eq!(arr.len(), PROC_STATS_HISTORY_CAP);
    }

    #[test]
    fn test_validate_and_set_hostname_in_shim_mode() {
        assert_eq!(validate_hostname("K2Plus-Lab.local").unwrap(), "k2plus-lab");
        assert_eq!(validate_hostname("  printer01 ").unwrap(), "printer01");
        assert!(validate_hostname("").is_err());
        assert!(validate_hostname("-bad").is_err());
        assert!(validate_hostname("bad-").is_err());
        assert!(validate_hostname("bad_name").is_err());
        assert!(validate_hostname(&"a".repeat(64)).is_err());

        let tmp = std::env::temp_dir().join(format!(
            "k2raker-host-test-{}-{}",
            std::process::id(),
            crate::unix_now_f64().to_bits()
        ));
        let shim_dir = tmp.join("shim");
        fs::create_dir_all(&shim_dir).unwrap();
        let opts = MachineOptions {
            data_path: tmp.clone(),
            shim_state_dir: Some(shim_dir.clone()),
            spawn_watcher: false,
            ..MachineOptions::default()
        };
        let mgr = MachineManager::with_options(opts, Arc::new(|_, _| {}));
        assert_eq!(mgr.set_hostname("Workshop-K2.local").unwrap(), "workshop-k2");
        assert_eq!(mgr.hostname(), "workshop-k2");
        assert_eq!(
            fs::read_to_string(shim_dir.join("hostname")).unwrap().trim(),
            "workshop-k2"
        );
        // Stale or non-udhcpc PID files must never be signaled
        let fake_pid = tmp.join("udhcpc-wlan0.pid");
        fs::write(&fake_pid, format!("{}\n", std::process::id())).unwrap();
        let bad_pid = tmp.join("udhcpc-eth0.pid");
        fs::write(&bad_pid, "not-a-pid\n").unwrap();
        assert_eq!(
            signal_udhcpc_hostname_reload(&[
                fake_pid.as_path(),
                bad_pid.as_path(),
                tmp.join("missing.pid").as_path(),
            ]),
            0
        );
        assert!(mgr.set_hostname("bad host!").is_err());
        let _ = fs::remove_dir_all(&tmp);
    }
}
