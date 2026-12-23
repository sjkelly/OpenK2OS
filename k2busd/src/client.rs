//! Unix socket CLI client (`k2busd ctl ...`) for live bus inspection over SSH
//! without stopping Klipper.

use std::io::{BufRead, BufReader, Write};
use std::os::unix::net::UnixStream;
use std::path::Path;
use std::time::Duration;

use serde_json::{json, Value};

use crate::bus::CheckMode;
use crate::proto::{self, ParamType};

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

pub fn ctl_monitor(socket_path: &Path) -> Result<Value, String> {
    rpc(
        socket_path,
        &json!({"op": "get_monitor"}),
        Duration::from_secs(5),
    )
}

pub fn ctl_configure_monitor(socket_path: &Path, req: &Value) -> Result<Value, String> {
    let mut obj = req
        .as_object()
        .cloned()
        .ok_or_else(|| "configure_monitor payload must be a JSON object".to_string())?;
    obj.insert("op".into(), json!("configure_monitor"));
    rpc(socket_path, &Value::Object(obj), Duration::from_secs(5))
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

pub fn ctl_set_baud(
    socket_path: &Path,
    baud: u32,
    force: bool,
    verify_addrs: &[u8],
) -> Result<Value, String> {
    rpc(
        socket_path,
        &json!({
            "op": "set_baud",
            "baud": baud,
            "force": force,
            "verify_addrs": verify_addrs,
        }),
        Duration::from_secs(10),
    )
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
    match trimmed.to_ascii_lowercase().as_str() {
        "x" => return Ok(0x81),
        "y" => return Ok(0x82),
        "z" => return Ok(0x83),
        "z1" => return Ok(0x84),
        _ => {}
    }
    let val = if let Some(hex) = trimmed
        .strip_prefix("0x")
        .or_else(|| trimmed.strip_prefix("0X"))
    {
        u32::from_str_radix(hex, 16)
    } else {
        trimmed.parse::<u32>()
    }
    .map_err(|_| format!("invalid address {s:?} (expected x|y|z|z1, 0-255, or 0x00-0xff)"))?;
    u8::try_from(val).map_err(|_| format!("address {val} out of range 0..=255"))
}

pub fn parse_u8_id(s: &str) -> Result<u8, String> {
    let trimmed = s.trim();
    let val = if let Some(hex) = trimmed
        .strip_prefix("0x")
        .or_else(|| trimmed.strip_prefix("0X"))
    {
        u32::from_str_radix(hex, 16)
    } else {
        trimmed.parse::<u32>()
    }
    .map_err(|_| format!("invalid param id {s:?} (expected 0-255 or 0x00-0xff)"))?;
    u8::try_from(val).map_err(|_| format!("param id {val} out of range 0..=255"))
}

fn motor_label(addr: u8) -> String {
    match addr {
        0x81 => "x".to_string(),
        0x82 => "y".to_string(),
        0x83 => "z".to_string(),
        0x84 => "z1".to_string(),
        other => format!("0x{other:02x}"),
    }
}

fn xfer_checked(
    socket_path: &Path,
    addr: u8,
    payload: &[u8],
    timeout_ms: u64,
    force: bool,
) -> Result<proto::ParsedFrame, String> {
    let resp = ctl_xfer(
        socket_path,
        &CtlXferArgs {
            addr,
            payload_hex: proto::encode_hex(payload),
            read_len: 64,
            timeout_ms,
            mode: CheckMode::Strict,
            retry: None,
            force,
        },
    )?;
    if resp.get("ok").and_then(|v| v.as_bool()) != Some(true) {
        let msg = resp
            .get("error")
            .and_then(|v| v.as_str())
            .unwrap_or("xfer failed");
        return Err(msg.to_string());
    }
    let hex = resp.get("resp").and_then(|v| v.as_str()).unwrap_or("");
    if hex.is_empty() {
        return Err(format!("no reply from 0x{addr:02x}"));
    }
    let raw = proto::decode_hex(hex)?;
    proto::parse_frame(&raw)
}

pub fn ctl_faults(
    socket_path: &Path,
    addrs: &[u8],
    timeout_ms: u64,
    force: bool,
) -> Result<Value, String> {
    let mut motors = serde_json::Map::new();
    for &addr in addrs {
        let label = motor_label(addr);
        match xfer_checked(
            socket_path,
            addr,
            &[0x00, proto::FUNC_PROTECTION, 0x0B],
            timeout_ms,
            force,
        ) {
            Ok(frame) => {
                let det = proto::decode_protection(&frame);
                motors.insert(
                    label,
                    json!({
                        "addr": format!("0x{addr:02x}"),
                        "ok": true,
                        "status": det.status,
                        "stalled": det.stalled,
                        "faulted": det.faulted,
                        "warned": det.warned,
                        "error_code": det.error_code,
                        "warning_code": det.warning_code,
                        "errors": det.errors,
                        "warnings": det.warnings,
                        "has_error": det.has_error,
                    }),
                );
            }
            Err(e) => {
                motors.insert(
                    label,
                    json!({
                        "addr": format!("0x{addr:02x}"),
                        "ok": false,
                        "error": e,
                    }),
                );
            }
        }
    }
    Ok(json!({"ok": true, "motors": motors}))
}

pub fn ctl_err_detail(
    socket_path: &Path,
    addrs: &[u8],
    timeout_ms: u64,
    force: bool,
) -> Result<Value, String> {
    let mut motors = serde_json::Map::new();
    for &addr in addrs {
        let label = motor_label(addr);
        match xfer_checked(
            socket_path,
            addr,
            &[0x00, proto::FUNC_ERR_DETAIL],
            timeout_ms,
            force,
        ) {
            Ok(frame) => match proto::decode_k2foc_err_detail(&frame) {
                Ok(det) => {
                    motors.insert(
                        label,
                        json!({
                            "addr": format!("0x{addr:02x}"),
                            "ok": true,
                            "k2foc": true,
                            "detail": det,
                        }),
                    );
                }
                Err(_) => {
                    motors.insert(
                        label,
                        json!({
                            "addr": format!("0x{addr:02x}"),
                            "ok": true,
                            "k2foc": false,
                            "raw_payload_hex": proto::encode_hex(&frame.payload),
                        }),
                    );
                }
            },
            Err(e) => {
                motors.insert(
                    label,
                    json!({
                        "addr": format!("0x{addr:02x}"),
                        "ok": false,
                        "error": e,
                    }),
                );
            }
        }
    }
    Ok(json!({"ok": true, "motors": motors}))
}

pub fn ctl_temps(
    socket_path: &Path,
    addrs: &[u8],
    timeout_ms: u64,
    force: bool,
) -> Result<Value, String> {
    let mut motors = serde_json::Map::new();
    for &addr in addrs {
        let label = motor_label(addr);
        match xfer_checked(
            socket_path,
            addr,
            &[0x00, proto::FUNC_GET, proto::GET_MCU_TEMP],
            timeout_ms,
            force,
        )
        .and_then(|f| proto::decode_param_f64(&f.payload, ParamType::Float))
        {
            Ok(temp) => {
                let rounded = (temp * 10.0).round() / 10.0;
                motors.insert(
                    label,
                    json!({
                        "addr": format!("0x{addr:02x}"),
                        "ok": true,
                        "temp_c": rounded,
                    }),
                );
            }
            Err(e) => {
                motors.insert(
                    label,
                    json!({
                        "addr": format!("0x{addr:02x}"),
                        "ok": false,
                        "error": e,
                    }),
                );
            }
        }
    }
    Ok(json!({"ok": true, "motors": motors}))
}

pub fn ctl_param_read(
    socket_path: &Path,
    addr: u8,
    pid: u8,
    vtype: ParamType,
    timeout_ms: u64,
    force: bool,
) -> Result<Value, String> {
    let frame = xfer_checked(
        socket_path,
        addr,
        &[0x00, proto::FUNC_SYS_PARAM, proto::SYS_PARAM_READ, pid],
        timeout_ms,
        force,
    )?;
    let val = proto::decode_param_f64(&frame.payload, vtype)?;
    Ok(json!({
        "ok": true,
        "addr": format!("0x{addr:02x}"),
        "motor": motor_label(addr),
        "id": pid,
        "id_hex": format!("0x{pid:02x}"),
        "type": vtype.as_str(),
        "value": val,
    }))
}

pub fn ctl_param_write(
    socket_path: &Path,
    addr: u8,
    pid: u8,
    raw_value: &str,
    vtype: ParamType,
    timeout_ms: u64,
    force: bool,
) -> Result<Value, String> {
    let encoded = proto::encode_param_str(raw_value, vtype)?;
    let target = proto::decode_param_f64(&encoded, vtype)?;
    let mut write_payload = vec![0x00, proto::FUNC_SYS_PARAM, proto::SYS_PARAM_WRITE, pid];
    write_payload.extend_from_slice(&encoded);
    proto::validate_motor_tx_safety(addr, &write_payload)?;

    let wframe = xfer_checked(socket_path, addr, &write_payload, timeout_ms, force)?;
    if wframe.payload == [proto::SYS_PARAM_UNREADABLE] {
        return Err(format!("motor 0x{addr:02x} rejected write to 0x{pid:02x} (0xaf)"));
    }

    let _aframe = xfer_checked(
        socket_path,
        addr,
        &[0x00, proto::FUNC_SYS_PARAM, proto::SYS_PARAM_APPLY],
        timeout_ms,
        force,
    )?;

    let rframe = xfer_checked(
        socket_path,
        addr,
        &[0x00, proto::FUNC_SYS_PARAM, proto::SYS_PARAM_READ, pid],
        timeout_ms,
        force,
    )?;
    let live = proto::decode_param_f64(&rframe.payload, vtype)?;
    if !proto::param_values_match(live, target, vtype) {
        return Err(format!(
            "read-back mismatch on 0x{addr:02x} param 0x{pid:02x}: expected {target}, got {live}"
        ));
    }

    Ok(json!({
        "ok": true,
        "addr": format!("0x{addr:02x}"),
        "motor": motor_label(addr),
        "id": pid,
        "id_hex": format!("0x{pid:02x}"),
        "type": vtype.as_str(),
        "value": live,
        "verified": true,
    }))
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
