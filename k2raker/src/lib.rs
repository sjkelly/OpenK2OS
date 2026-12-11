//! `k2raker` — static pure-Rust Moonraker v0.9.3 (API 1.4.0) daemon for Creality K2.

use std::fmt;
use std::io;
use std::os::fd::RawFd;
use std::sync::Arc;
use std::time::{SystemTime, UNIX_EPOCH};

use bytes as _;
use k2busd as _;
use serde::{Deserialize, Serialize};
use serde_json::Value;
use slab as _;

pub mod config;
pub mod data_store;
pub mod database;
pub mod files;
pub mod history;
pub mod http;
pub mod klippy;
pub mod machine;
pub mod mdns;
pub mod octoprint;
pub mod rpc;
pub mod stubs;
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
