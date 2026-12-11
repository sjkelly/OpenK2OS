//! Centralized webcam manager (`server.webcams.*`) backed by `Database` (`"webcams"` namespace)
//! with built-in first-boot `"K2 Chamber"` (`k2cam` `/webcam/`) auto-seeding.

use std::fs;
use std::io;
use std::net::{SocketAddr, TcpStream};
use std::path::{Path, PathBuf};
use std::sync::{Arc, RwLock};
use std::time::Duration;

use serde::{Deserialize, Serialize};
use serde_json::{json, Map, Value};

use crate::database::{write_bytes_atomic, Database};
use crate::{NotifyFn, RpcError, RpcResult};

/// Moonraker API 1.4.0 webcam record returned by `server.webcams.{list,get_item,post_item,delete_item}`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WebcamEntry {
    pub name: String,
    pub location: String,
    pub service: String,
    pub enabled: bool,
    pub icon: String,
    pub target_fps: u32,
    pub target_fps_idle: u32,
    pub stream_url: String,
    pub snapshot_url: String,
    pub flip_horizontal: bool,
    pub flip_vertical: bool,
    pub rotation: u32,
    pub aspect_ratio: String,
    pub extra_data: Value,
    pub source: String,
    pub uid: String,
}

impl WebcamEntry {
    /// Default first-boot `"K2 Chamber"` WebRTC camera matching `os/bin/seed-k2cam-webcam`.
    pub fn default_k2_chamber(uid: String) -> Self {
        Self {
            name: "K2 Chamber".to_string(),
            location: "printer".to_string(),
            service: "webrtc-mediamtx".to_string(),
            enabled: true,
            icon: "mdiWebcam".to_string(),
            target_fps: 15,
            target_fps_idle: 5,
            stream_url: "/webcam/".to_string(),
            snapshot_url: String::new(),
            flip_horizontal: false,
            flip_vertical: false,
            rotation: 0,
            aspect_ratio: "16:9".to_string(),
            extra_data: json!({}),
            source: "database".to_string(),
            uid,
        }
    }

    pub fn validate(&self) -> RpcResult<()> {
        if self.name.trim().is_empty() {
            return Err(RpcError::bad_request("Webcam 'name' must not be empty"));
        }
        if !matches!(self.rotation, 0 | 90 | 180 | 270) {
            return Err(RpcError::bad_request(format!(
                "Invalid value for 'rotation': {}",
                self.rotation
            )));
        }
        if !is_valid_aspect_ratio(&self.aspect_ratio) {
            return Err(RpcError::bad_request(format!(
                "Invalid value for 'aspect_ratio': {}",
                self.aspect_ratio
            )));
        }
        Ok(())
    }

    /// Serialize into Moonraker's `webcams` database namespace format (`CAM_FIELDS` camelCase keys).
    pub fn to_database_json(&self) -> Value {
        json!({
            "name": self.name,
            "location": self.location,
            "service": self.service,
            "enabled": self.enabled,
            "icon": self.icon,
            "targetFps": self.target_fps,
            "targetFpsIdle": self.target_fps_idle,
            "urlStream": self.stream_url,
            "urlSnapshot": self.snapshot_url,
            "flipX": self.flip_horizontal,
            "flipY": self.flip_vertical,
            "rotation": self.rotation,
            "aspectRatio": self.aspect_ratio,
            "extra_data": if self.extra_data.is_object() { self.extra_data.clone() } else { json!({}) },
        })
    }

    /// Parse a webcam record from `webcams` namespace JSON (accepting both Moonraker's camelCase
    /// `CAM_FIELDS` keys from legacy `moonraker-sql.db` and snake_case keys).
    pub fn from_database_json(uid: &str, obj: &Map<String, Value>) -> Option<Self> {
        let name = obj.get("name").and_then(Value::as_str)?.to_string();
        if name.is_empty() {
            return None;
        }
        let enabled = get_bool_multi(obj, &["enabled"]).unwrap_or(true);
        let icon = get_str_multi(obj, &["icon"]).unwrap_or_else(|| "mdiWebcam".to_string());
        let aspect_ratio = get_str_multi(obj, &["aspectRatio", "aspect_ratio"])
            .filter(|s| is_valid_aspect_ratio(s))
            .unwrap_or_else(|| "4:3".to_string());
        let target_fps = get_u32_multi(obj, &["targetFps", "target_fps"]).unwrap_or(15);
        let target_fps_idle =
            get_u32_multi(obj, &["targetFpsIdle", "target_fps_idle"]).unwrap_or(5);
        let location =
            get_str_multi(obj, &["location"]).unwrap_or_else(|| "printer".to_string());
        let service =
            get_str_multi(obj, &["service"]).unwrap_or_else(|| "mjpegstreamer".to_string());
        let stream_url = get_str_multi(obj, &["urlStream", "stream_url"]).unwrap_or_default();
        let snapshot_url =
            get_str_multi(obj, &["urlSnapshot", "snapshot_url"]).unwrap_or_default();
        let flip_horizontal =
            get_bool_multi(obj, &["flipX", "flip_horizontal"]).unwrap_or(false);
        let flip_vertical = get_bool_multi(obj, &["flipY", "flip_vertical"]).unwrap_or(false);
        let raw_rot = get_u32_multi(obj, &["rotation", "rotate"]).unwrap_or(0);
        let rotation = if matches!(raw_rot, 0 | 90 | 180 | 270) {
            raw_rot
        } else {
            0
        };
        let extra_data = obj
            .get("extra_data")
            .filter(|v| v.is_object())
            .cloned()
            .unwrap_or_else(|| json!({}));

        Some(Self {
            name,
            location,
            service,
            enabled,
            icon,
            target_fps,
            target_fps_idle,
            stream_url,
            snapshot_url,
            flip_horizontal,
            flip_vertical,
            rotation,
            aspect_ratio,
            extra_data,
            source: "database".to_string(),
            uid: uid.to_string(),
        })
    }

    pub fn to_api_json(&self) -> Value {
        serde_json::to_value(self).unwrap_or_else(|_| json!({}))
    }
}

fn is_valid_aspect_ratio(s: &str) -> bool {
    let Some((lhs, rhs)) = s.split_once(':') else {
        return false;
    };
    !lhs.is_empty()
        && !rhs.is_empty()
        && lhs.bytes().all(|b| b.is_ascii_digit())
        && rhs.bytes().all(|b| b.is_ascii_digit())
}

fn generate_uuid_v4(existing_uids: &[String]) -> String {
    loop {
        let mut b = [0u8; 16];
        for slot in &mut b {
            *slot = fastrand::u8(..);
        }
        // RFC 4122 version 4, variant 1
        b[6] = (b[6] & 0x0f) | 0x40;
        b[8] = (b[8] & 0x3f) | 0x80;
        let uid = format!(
            "{:02x}{:02x}{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}",
            b[0], b[1], b[2], b[3],
            b[4], b[5],
            b[6], b[7],
            b[8], b[9],
            b[10], b[11], b[12], b[13], b[14], b[15]
        );
        if !existing_uids.contains(&uid) {
            return uid;
        }
    }
}

/// Thread-safe webcam registry for `server.webcams.*`.
#[derive(Clone)]
pub struct WebcamManager {
    data_path: PathBuf,
    db: Database,
    notify: NotifyFn,
    webcams: Arc<RwLock<Vec<WebcamEntry>>>,
}

impl WebcamManager {
    pub fn new(
        data_path: impl AsRef<Path>,
        db: Database,
        notify: NotifyFn,
    ) -> io::Result<Self> {
        Self::with_config_webcams(data_path, db, notify, Vec::new())
    }

    pub fn with_config_webcams(
        data_path: impl AsRef<Path>,
        db: Database,
        notify: NotifyFn,
        config_cams: Vec<WebcamEntry>,
    ) -> io::Result<Self> {
        let data_path = data_path.as_ref().to_path_buf();
        let mut cams: Vec<WebcamEntry> = Vec::new();
        let mut uids: Vec<String> = Vec::new();

        for mut cfg_cam in config_cams {
            cfg_cam.source = "config".to_string();
            if cfg_cam.uid.is_empty() || uids.contains(&cfg_cam.uid) {
                cfg_cam.uid = generate_uuid_v4(&uids);
            }
            if !cams.iter().any(|c| c.name == cfg_cam.name) {
                uids.push(cfg_cam.uid.clone());
                cams.push(cfg_cam);
            }
        }

        let db_map = db.get_protected_namespace("webcams");
        let mut sorted_keys: Vec<String> = db_map.keys().cloned().collect();
        sorted_keys.sort();
        for uid in sorted_keys {
            let Some(obj) = db_map.get(&uid).and_then(Value::as_object) else {
                continue;
            };
            let Some(mut cam) = WebcamEntry::from_database_json(&uid, obj) else {
                continue;
            };
            if cams.iter().any(|c| c.name == cam.name) {
                continue;
            }
            if uids.contains(&cam.uid) {
                let _ = db.delete_raw("webcams", &uid);
                cam.uid = generate_uuid_v4(&uids);
                let _ = db.set_raw("webcams", &cam.uid, cam.to_database_json());
            }
            uids.push(cam.uid.clone());
            cams.push(cam);
        }

        let stamp_path = data_path.join("config").join(".webcam-seeded");
        if cams.is_empty() {
            // Built-in first-boot k2cam seeding ("K2 Chamber" -> `/webcam/`).
            let uid = generate_uuid_v4(&uids);
            let default_cam = WebcamEntry::default_k2_chamber(uid);
            db.set_raw("webcams", &default_cam.uid, default_cam.to_database_json())
                .map_err(|e| io::Error::other(e.message))?;
            cams.push(default_cam);
            if !stamp_path.exists() {
                write_bytes_atomic(&stamp_path, b"")?;
            }
        } else if !stamp_path.exists() {
            let _ = write_bytes_atomic(&stamp_path, b"");
        }

        Ok(Self {
            data_path,
            db,
            notify,
            webcams: Arc::new(RwLock::new(cams)),
        })
    }

    pub fn data_path(&self) -> &Path {
        &self.data_path
    }

    pub fn entries(&self) -> Vec<WebcamEntry> {
        self.webcams.read().unwrap().clone()
    }

    /// `server.webcams.list` / `GET /server/webcams/list`
    pub fn list(&self) -> Value {
        let guard = self.webcams.read().unwrap();
        let arr: Vec<Value> = guard.iter().map(WebcamEntry::to_api_json).collect();
        json!({ "webcams": arr })
    }

    /// `server.webcams.get_item` / `GET /server/webcams/item`
    pub fn get_item(&self, params: &Value) -> RpcResult<Value> {
        let guard = self.webcams.read().unwrap();
        let idx = find_webcam_index(&guard, params, true)?
            .ok_or_else(|| RpcError::not_found("Webcam not found"))?;
        Ok(json!({ "webcam": guard[idx].to_api_json() }))
    }

    /// `server.webcams.post_item` / `POST /server/webcams/item`
    pub fn post_item(&self, params: &Value) -> RpcResult<Value> {
        let obj = params
            .as_object()
            .ok_or_else(|| RpcError::bad_request("Expected JSON object parameters"))?;

        let (saved_json, all_json) = {
            let mut guard = self.webcams.write().unwrap();
            let existing_idx = find_webcam_index(&guard, params, false)?;

            let saved = if let Some(idx) = existing_idx {
                if guard[idx].source == "config" {
                    return Err(RpcError::bad_request(format!(
                        "Cannot overwrite webcam '{}' sourced from Moonraker configuration",
                        guard[idx].name
                    )));
                }
                let mut updated = guard[idx].clone();
                if let Some(new_name) = get_str_multi(obj, &["name"]) {
                    if new_name != updated.name
                        && guard
                            .iter()
                            .enumerate()
                            .any(|(i, c)| i != idx && c.name == new_name)
                    {
                        return Err(RpcError::bad_request(format!(
                            "Cannot rename webcam from '{}' to '{}'. Webcam with requested name already exists.",
                            updated.name, new_name
                        )));
                    }
                    updated.name = new_name;
                }
                apply_webcam_updates(&mut updated, obj)?;
                updated.validate()?;
                self.db
                    .set_raw("webcams", &updated.uid, updated.to_database_json())?;
                guard[idx] = updated.clone();
                updated.to_api_json()
            } else {
                let name = get_str_multi(obj, &["name"]).ok_or_else(|| {
                    RpcError::bad_request("Missing required argument 'name'")
                })?;
                let stream_url = get_str_multi(obj, &["stream_url", "urlStream"]).ok_or_else(|| {
                    RpcError::bad_request("Missing required argument 'stream_url'")
                })?;
                let existing_uids: Vec<String> = guard.iter().map(|c| c.uid.clone()).collect();
                let uid = generate_uuid_v4(&existing_uids);

                let mut cam = WebcamEntry {
                    name,
                    location: "printer".to_string(),
                    service: "mjpegstreamer".to_string(),
                    enabled: true,
                    icon: "mdiWebcam".to_string(),
                    target_fps: 15,
                    target_fps_idle: 5,
                    stream_url,
                    snapshot_url: String::new(),
                    flip_horizontal: false,
                    flip_vertical: false,
                    rotation: 0,
                    aspect_ratio: "4:3".to_string(),
                    extra_data: json!({}),
                    source: "database".to_string(),
                    uid,
                };
                apply_webcam_updates(&mut cam, obj)?;
                cam.validate()?;
                self.db
                    .set_raw("webcams", &cam.uid, cam.to_database_json())?;
                let api = cam.to_api_json();
                guard.push(cam);
                api
            };

            let list: Vec<Value> = guard.iter().map(WebcamEntry::to_api_json).collect();
            (saved, list)
        };

        (self.notify)("notify_webcams_changed", json!({ "webcams": all_json }));
        Ok(json!({ "webcam": saved_json }))
    }

    /// `server.webcams.delete_item` / `DELETE /server/webcams/item`
    pub fn delete_item(&self, params: &Value) -> RpcResult<Value> {
        let (deleted_json, all_json) = {
            let mut guard = self.webcams.write().unwrap();
            let idx = find_webcam_index(&guard, params, true)?
                .ok_or_else(|| RpcError::not_found("Webcam not found"))?;
            if guard[idx].source == "config" {
                return Err(RpcError::bad_request(format!(
                    "Cannot delete webcam '{}' sourced from Moonraker configuration",
                    guard[idx].name
                )));
            }
            let removed = guard.remove(idx);
            let _ = self.db.delete_raw("webcams", &removed.uid);
            let list: Vec<Value> = guard.iter().map(WebcamEntry::to_api_json).collect();
            (removed.to_api_json(), list)
        };

        // Leave `.webcam-seeded` intact even if user intentionally deletes all webcams,
        // while keeping DB consistent.
        let _ = fs::create_dir_all(self.data_path.join("config"));
        (self.notify)("notify_webcams_changed", json!({ "webcams": all_json }));
        Ok(json!({ "webcam": deleted_json }))
    }

    /// `server.webcams.test` / `POST /server/webcams/test`
    pub fn test(&self, params: &Value) -> RpcResult<Value> {
        let cam = {
            let guard = self.webcams.read().unwrap();
            let idx = find_webcam_index(&guard, params, true)?
                .ok_or_else(|| RpcError::not_found("Webcam not found"))?;
            guard[idx].clone()
        };

        let stream_url = resolve_cam_url(&cam.stream_url);
        let snapshot_url = resolve_cam_url(&cam.snapshot_url);
        let snapshot_reachable = probe_http_url_reachable(&snapshot_url);

        Ok(json!({
            "name": cam.name,
            "snapshot_reachable": snapshot_reachable,
            "snapshot_url": snapshot_url,
            "stream_url": stream_url,
        }))
    }
}

fn find_webcam_index(
    cams: &[WebcamEntry],
    params: &Value,
    required: bool,
) -> RpcResult<Option<usize>> {
    let Some(obj) = params.as_object() else {
        return Err(RpcError::bad_request("Expected JSON object parameters"));
    };
    if let Some(uid) = obj.get("uid").and_then(Value::as_str) {
        if !uid.is_empty() {
            return match cams.iter().position(|c| c.uid == uid) {
                Some(idx) => Ok(Some(idx)),
                None => Err(RpcError::not_found(format!(
                    "Webcam with UID {uid} not found"
                ))),
            };
        }
    }
    if let Some(name) = obj.get("name").and_then(Value::as_str) {
        if let Some(idx) = cams.iter().position(|c| c.name == name) {
            return Ok(Some(idx));
        }
        if required {
            return Err(RpcError::not_found(format!("Webcam {name} not found")));
        }
        return Ok(None);
    }
    if required {
        Err(RpcError::bad_request(
            "Missing required argument 'uid' or 'name'",
        ))
    } else {
        Ok(None)
    }
}

fn apply_webcam_updates(cam: &mut WebcamEntry, obj: &Map<String, Value>) -> RpcResult<()> {
    if let Some(v) = get_bool_strict(obj, "enabled")? {
        cam.enabled = v;
    }
    if let Some(v) = get_str_multi(obj, &["icon"]) {
        cam.icon = v;
    }
    if let Some(v) = get_str_multi(obj, &["aspect_ratio", "aspectRatio"]) {
        cam.aspect_ratio = v;
    }
    if let Some(v) = get_u32_strict(obj, "target_fps")? {
        cam.target_fps = v;
    }
    if let Some(v) = get_u32_strict(obj, "target_fps_idle")? {
        cam.target_fps_idle = v;
    }
    if let Some(v) = get_str_multi(obj, &["location"]) {
        cam.location = v;
    }
    if let Some(v) = get_str_multi(obj, &["service"]) {
        cam.service = v;
    }
    if let Some(v) = get_str_multi(obj, &["stream_url", "urlStream"]) {
        cam.stream_url = v;
    }
    if let Some(v) = get_str_multi(obj, &["snapshot_url", "urlSnapshot"]) {
        cam.snapshot_url = v;
    }
    if let Some(v) = get_bool_strict(obj, "flip_horizontal")? {
        cam.flip_horizontal = v;
    }
    if let Some(v) = get_bool_strict(obj, "flip_vertical")? {
        cam.flip_vertical = v;
    }
    if let Some(v) = get_u32_strict(obj, "rotation")? {
        cam.rotation = v;
    }
    if let Some(extra) = obj.get("extra_data") {
        if extra.is_object() {
            cam.extra_data = extra.clone();
        }
    }
    Ok(())
}

fn get_str_multi(obj: &Map<String, Value>, keys: &[&str]) -> Option<String> {
    for &k in keys {
        if let Some(s) = obj.get(k).and_then(Value::as_str) {
            return Some(s.to_string());
        }
    }
    None
}

fn get_bool_multi(obj: &Map<String, Value>, keys: &[&str]) -> Option<bool> {
    for &k in keys {
        if let Some(v) = obj.get(k) {
            match v {
                Value::Bool(b) => return Some(*b),
                Value::String(s) => match s.trim().to_ascii_lowercase().as_str() {
                    "true" | "1" | "yes" => return Some(true),
                    "false" | "0" | "no" => return Some(false),
                    _ => {}
                },
                Value::Number(n) => {
                    if let Some(i) = n.as_i64() {
                        return Some(i != 0);
                    }
                }
                _ => {}
            }
        }
    }
    None
}

fn get_u32_multi(obj: &Map<String, Value>, keys: &[&str]) -> Option<u32> {
    for &k in keys {
        if let Some(v) = obj.get(k) {
            match v {
                Value::Number(n) => {
                    if let Some(u) = n.as_u64().and_then(|x| u32::try_from(x).ok()) {
                        return Some(u);
                    }
                }
                Value::String(s) => {
                    if let Ok(u) = s.trim().parse::<u32>() {
                        return Some(u);
                    }
                }
                _ => {}
            }
        }
    }
    None
}

fn get_bool_strict(obj: &Map<String, Value>, key: &str) -> RpcResult<Option<bool>> {
    let Some(v) = obj.get(key) else {
        return Ok(None);
    };
    match v {
        Value::Bool(b) => Ok(Some(*b)),
        Value::String(s) => match s.trim().to_ascii_lowercase().as_str() {
            "true" | "1" => Ok(Some(true)),
            "false" | "0" => Ok(Some(false)),
            _ => Err(RpcError::bad_request(format!(
                "Invalid boolean for '{key}': {s}"
            ))),
        },
        _ => Err(RpcError::bad_request(format!("Invalid boolean for '{key}'"))),
    }
}

fn get_u32_strict(obj: &Map<String, Value>, key: &str) -> RpcResult<Option<u32>> {
    let Some(v) = obj.get(key) else {
        return Ok(None);
    };
    match v {
        Value::Number(n) => n
            .as_u64()
            .and_then(|x| u32::try_from(x).ok())
            .map(Some)
            .ok_or_else(|| RpcError::bad_request(format!("Invalid integer for '{key}'"))),
        Value::String(s) => s
            .trim()
            .parse::<u32>()
            .map(Some)
            .map_err(|_| RpcError::bad_request(format!("Invalid integer for '{key}': {s}"))),
        _ => Err(RpcError::bad_request(format!("Invalid integer for '{key}'"))),
    }
}

fn resolve_cam_url(url: &str) -> String {
    if url.is_empty() {
        return String::new();
    }
    if url.contains("://") {
        url.to_string()
    } else {
        format!("http://127.0.0.1/{}", url.trim_start_matches('/'))
    }
}

fn probe_http_url_reachable(url: &str) -> bool {
    let Some(rest) = url.strip_prefix("http://") else {
        return false;
    };
    let host_port = rest.split('/').next().unwrap_or("");
    if host_port.is_empty() {
        return false;
    }
    let addr_str = if host_port.contains(':') {
        host_port.to_string()
    } else {
        format!("{host_port}:80")
    };
    let Ok(addr) = addr_str.parse::<SocketAddr>() else {
        return false;
    };
    TcpStream::connect_timeout(&addr, Duration::from_millis(500)).is_ok()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Mutex;

    fn temp_dir(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "k2raker-webcam-test-{tag}-{}-{:016x}",
            std::process::id(),
            fastrand::u64(..)
        ));
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn first_boot_seeds_k2_chamber_and_crud_emits_notifications() {
        let dir = temp_dir("seed");
        let db = Database::open(&dir).unwrap();
        let events: Arc<Mutex<Vec<(String, Value)>>> = Arc::new(Mutex::new(Vec::new()));
        let ev_clone = Arc::clone(&events);
        let notify: NotifyFn = Arc::new(move |method, payload| {
            ev_clone.lock().unwrap().push((method.to_string(), payload));
        });

        let mgr = WebcamManager::new(&dir, db.clone(), notify.clone()).unwrap();
        assert!(dir.join("config/.webcam-seeded").is_file());

        let list = mgr.list();
        let cams = list["webcams"].as_array().unwrap();
        assert_eq!(cams.len(), 1);
        assert_eq!(cams[0]["name"], "K2 Chamber");
        assert_eq!(cams[0]["service"], "webrtc-mediamtx");
        assert_eq!(cams[0]["stream_url"], "/webcam/");
        assert_eq!(cams[0]["snapshot_url"], "");
        assert_eq!(cams[0]["aspect_ratio"], "16:9");
        assert_eq!(cams[0]["icon"], "mdiWebcam");
        assert_eq!(cams[0]["target_fps"], 15);
        assert_eq!(cams[0]["target_fps_idle"], 5);
        assert_eq!(cams[0]["rotation"], 0);
        assert_eq!(cams[0]["source"], "database");
        let uid = cams[0]["uid"].as_str().unwrap().to_string();

        // `get_item` by uid and by name
        assert_eq!(
            mgr.get_item(&json!({"uid": uid})).unwrap()["webcam"]["name"],
            "K2 Chamber"
        );
        assert_eq!(
            mgr.get_item(&json!({"name": "K2 Chamber"})).unwrap()["webcam"]["uid"],
            uid
        );

        // Add second camera (`Nozzle Cam`)
        let added = mgr
            .post_item(&json!({
                "name": "Nozzle Cam",
                "stream_url": "/nozzle/",
                "snapshot_url": "http://127.0.0.1:8081/snapshot",
                "rotation": 180,
                "aspect_ratio": "4:3",
            }))
            .unwrap();
        let uid2 = added["webcam"]["uid"].as_str().unwrap().to_string();
        assert_eq!(added["webcam"]["rotation"], 180);
        assert_eq!(mgr.list()["webcams"].as_array().unwrap().len(), 2);

        // Invalid rotation rejected with 400
        assert!(mgr
            .post_item(&json!({"uid": uid2, "rotation": 45}))
            .is_err());

        // Delete second camera
        let deleted = mgr.delete_item(&json!({"uid": uid2})).unwrap();
        assert_eq!(deleted["webcam"]["name"], "Nozzle Cam");
        assert_eq!(mgr.list()["webcams"].as_array().unwrap().len(), 1);

        let recorded = events.lock().unwrap();
        assert_eq!(recorded.len(), 2);
        assert_eq!(recorded[0].0, "notify_webcams_changed");
        assert_eq!(recorded[1].0, "notify_webcams_changed");

        // Reopen from DB: preserves existing `uid` without duplicating `"K2 Chamber"`.
        let mgr2 = WebcamManager::new(&dir, db, crate::noop_notify()).unwrap();
        let cams2 = mgr2.list();
        let arr2 = cams2["webcams"].as_array().unwrap();
        assert_eq!(arr2.len(), 1);
        assert_eq!(arr2[0]["uid"], uid);

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn legacy_camelcase_moonraker_webcam_record_loads_cleanly() {
        let dir = temp_dir("legacy");
        let db = Database::open(&dir).unwrap();
        db.set_raw(
            "webcams",
            "06924e29-00e8-4e19-b7e3-1d6ed1d1a9e9",
            json!({
                "name": "K2 Chamber",
                "enabled": true,
                "icon": "mdi-webcam",
                "aspectRatio": "4:3",
                "targetFps": 15,
                "targetFpsIdle": 5,
                "location": "printer",
                "service": "webrtc-mediamtx",
                "urlStream": "/webcam/",
                "urlSnapshot": "",
                "flipX": false,
                "flipY": false,
                "rotation": 0,
                "extra_data": {},
            }),
        )
        .unwrap();

        let mgr = WebcamManager::new(&dir, db, crate::noop_notify()).unwrap();
        let list = mgr.list();
        let cam = &list["webcams"][0];
        assert_eq!(cam["uid"], "06924e29-00e8-4e19-b7e3-1d6ed1d1a9e9");
        assert_eq!(cam["stream_url"], "/webcam/");
        assert_eq!(cam["aspect_ratio"], "4:3");

        let test_res = mgr.test(&json!({"name": "K2 Chamber"})).unwrap();
        assert_eq!(test_res["stream_url"], "http://127.0.0.1/webcam/");
        assert_eq!(test_res["snapshot_reachable"], false);

        let _ = fs::remove_dir_all(&dir);
    }
}
