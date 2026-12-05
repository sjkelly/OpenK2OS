//! Unix socket CLI client (`k2busd ctl ...`) for live bus inspection over SSH
//! without stopping Klipper.

use std::io::{BufRead, BufReader, Write};
use std::os::unix::net::UnixStream;
use std::path::Path;
use std::time::Duration;

use serde_json::{json, Value};

use crate::bus::CheckMode;

pub fn rpc(socket_path: &Path, req: &Value, timeout: Duration) -> Result<Value, String> {
    let mut stream = UnixStream::connect(socket_path)
        .map_err(|e| format!("cannot connect to {}: {}", socket_path.display(), e))?;
    stream
        .set_read_timeout(Some(timeout))
        .map_err(|e| format!("set_read_timeout: {e}"))?;
    stream
        .set_write_timeout(Some(Duration::from_secs(5)))
        .map_err(|e| format!("set_write_timeout: {e}"))?;

    let mut line = serde_json::to_string(req).map_err(|e| format!("encode request: {e}"))?;
    line.push('\n');
    stream
        .write_all(line.as_bytes())
        .map_err(|e| format!("write request: {e}"))?;

    let mut reader = BufReader::new(stream);
    let mut resp_line = String::new();
    let n = reader
        .read_line(&mut resp_line)
        .map_err(|e| format!("read response: {e}"))?;
    if n == 0 {
        return Err("k2busd closed connection without replying".to_string());
    }
    serde_json::from_str(&resp_line).map_err(|e| format!("invalid response JSON: {e}"))
}

pub fn ctl_ping(socket_path: &Path) -> Result<Value, String> {
    rpc(socket_path, &json!({"op": "ping"}), Duration::from_secs(5))
}

pub fn ctl_stats(socket_path: &Path) -> Result<Value, String> {
    rpc(socket_path, &json!({"op": "stats"}), Duration::from_secs(5))
}

pub fn ctl_close(socket_path: &Path) -> Result<Value, String> {
    rpc(socket_path, &json!({"op": "close"}), Duration::from_secs(5))
}

pub fn ctl_quiet(
    socket_path: &Path,
    quiet: bool,
    ttl_ms: Option<u64>,
) -> Result<Value, String> {
    let req = match ttl_ms {
        Some(ms) => json!({"op": "set_quiet", "quiet": quiet, "ttl_ms": ms}),
        None => json!({"op": "set_quiet", "quiet": quiet}),
    };
    rpc(socket_path, &req, Duration::from_secs(5))
}

pub struct CtlXferArgs {
    pub addr: u8,
    pub payload_hex: String,
    pub read_len: usize,
    pub timeout_ms: u64,
    pub mode: CheckMode,
    pub retry: Option<bool>,
    pub force: bool,
}

pub fn ctl_xfer(socket_path: &Path, args: &CtlXferArgs) -> Result<Value, String> {
    let mut obj = serde_json::Map::new();
    obj.insert("op".into(), json!("xfer"));
    obj.insert("addr".into(), json!(args.addr));
    obj.insert("payload".into(), json!(args.payload_hex));
    obj.insert("read_len".into(), json!(args.read_len));
    obj.insert("timeout_ms".into(), json!(args.timeout_ms));
    obj.insert("mode".into(), json!(args.mode));
    if let Some(r) = args.retry {
        obj.insert("retry".into(), json!(r));
    }
    if args.force {
        obj.insert("force".into(), json!(true));
    }
    let wait_ms = args.timeout_ms.saturating_mul(2).saturating_add(5000);
    rpc(socket_path, &Value::Object(obj), Duration::from_millis(wait_ms))
}

pub fn parse_addr(s: &str) -> Result<u8, String> {
    let trimmed = s.trim();
    let val = if let Some(hex) = trimmed
        .strip_prefix("0x")
        .or_else(|| trimmed.strip_prefix("0X"))
    {
        u32::from_str_radix(hex, 16)
    } else {
        trimmed.parse::<u32>()
    }
    .map_err(|_| format!("invalid address {s:?} (expected 0-255 or 0x00-0xff)"))?;
    u8::try_from(val).map_err(|_| format!("address {val} out of range 0..=255"))
}

pub fn parse_mode(s: &str) -> Result<CheckMode, String> {
    match s.to_ascii_lowercase().as_str() {
        "strict" => Ok(CheckMode::Strict),
        "log" => Ok(CheckMode::Log),
        "off" => Ok(CheckMode::Off),
        _ => Err(format!("invalid mode {s:?} (expected strict, log, or off)")),
    }
}

pub fn parse_bool_word(s: &str) -> Result<bool, String> {
    match s.to_ascii_lowercase().as_str() {
        "1" | "true" | "on" | "yes" => Ok(true),
        "0" | "false" | "off" | "no" => Ok(false),
        _ => Err(format!("invalid boolean {s:?} (expected on/off or true/false)")),
    }
}
