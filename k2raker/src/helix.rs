//! Native pure-Rust HelixPrint (`server.helix.*`) implementation for `k2raker`.
//!
//! Replaces the Python `moonraker-plugin/helix_*.py` suite with zero Python,
//! zero eMMC journal wear (RAM-backed ring), and direct `k2gcode` integration:
//! - `server.helix.status` / `GET /server/helix/status`
//! - `server.helix.3mf_conversions` / `GET /server/helix/3mf_conversions`
//! - `server.helix.analysis` / `GET /server/helix/analysis`
//! - `server.helix.print_modified` / `POST /server/helix/print_modified`
//! - `server.helix.print_edited` / `POST /server/helix/print_edited`
//! - `server.helix.storage` / `GET /server/helix/storage`
//! - `server.helix.storage_cleanup` / `POST /server/helix/storage_cleanup`
//! - `server.helix.journal` / `GET /server/helix/journal`

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::fs::{self, File, OpenOptions};
use std::io::{self, BufRead, BufReader, BufWriter, Write};
use std::os::unix::fs::symlink;
use std::path::{Component, Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::UNIX_EPOCH;

use rustc_hash::FxHashMap;
use serde_json::{json, Map, Value};

use crate::database::Database;
use crate::files::FileManager;
use crate::history::HistoryManager;
use crate::klippy::KlippyBridge;
use crate::{unix_now_f64, RpcError, RpcResult};

pub const HELIX_PLUGIN_VERSION: &str = "1.1.2";
pub const HELIX_STATUS_API: u32 = 2;
pub const DEFAULT_TEMP_DIR: &str = ".helix_temp";
pub const DEFAULT_SYMLINK_DIR: &str = ".helix_print";
pub const DEFAULT_CLEANUP_DELAY_S: u64 = 86_400;
pub const FREE_SPACE_FLOOR_BYTES: u64 = 100 * 1024 * 1024;
pub const ANALYSIS_SCHEMA: u32 = 1;
pub const JOURNAL_MAX_ENTRIES: usize = 200;
pub const JOURNAL_REPEAT_WINDOW_S: f64 = 60.0;
pub const JOURNAL_REPEAT_LOOKBACK: usize = 16;

const HELIX_SCREEN_NAMESPACE: &str = "helix-screen";
const PLUGIN_FEATURES_KEY: &str = "plugin_features";

#[derive(Clone, Debug)]
struct CachedAnalysis {
    file_size: u64,
    mtime_ns: i128,
    record: Value,
}

#[derive(Clone, Debug)]
struct JournalEntry {
    id: u64,
    time: f64,
    kind: String,
    text: String,
    cls: String,
    detail: String,
    job_id: String,
    filename: String,
    recovered: bool,
    count: u32,
    last_time: f64,
}

impl JournalEntry {
    fn to_json(&self) -> Value {
        let job = if !self.job_id.is_empty() || !self.filename.is_empty() {
            json!({
                "job_id": self.job_id,
                "filename": self.filename,
            })
        } else {
            Value::Null
        };
        let mut map = Map::new();
        map.insert("id".to_string(), json!(self.id));
        map.insert("time".to_string(), json!(self.time));
        map.insert("kind".to_string(), json!(self.kind));
        map.insert("text".to_string(), json!(self.text));
        map.insert("class".to_string(), json!(self.cls));
        map.insert("detail".to_string(), json!(self.detail));
        map.insert("job".to_string(), job);
        map.insert("recovered".to_string(), json!(self.recovered));
        if self.count > 1 {
            map.insert("count".to_string(), json!(self.count));
            map.insert("last_time".to_string(), json!(self.last_time.max(self.time)));
        }
        Value::Object(map)
    }
}

struct HelixInner {
    analysis_cache: FxHashMap<String, CachedAnalysis>,
    active_links: FxHashMap<String, String>,
    journal: VecDeque<JournalEntry>,
    next_journal_id: u64,
    last_print_state: String,
    last_print_filename: String,
}

/// Native `server.helix.*` coordinator.
#[derive(Clone)]
pub struct HelixPrintManager {
    data_path: PathBuf,
    files: FileManager,
    history: HistoryManager,
    klippy: Arc<KlippyBridge>,
    db: Database,
    inner: Arc<Mutex<HelixInner>>,
}

impl HelixPrintManager {
    pub fn new(
        data_path: impl AsRef<Path>,
        files: FileManager,
        history: HistoryManager,
        klippy: Arc<KlippyBridge>,
        db: Database,
    ) -> Arc<Self> {
        Arc::new(Self {
            data_path: data_path.as_ref().to_path_buf(),
            files,
            history,
            klippy,
            db,
            inner: Arc::new(Mutex::new(HelixInner {
                analysis_cache: FxHashMap::default(),
                active_links: FxHashMap::default(),
                journal: VecDeque::with_capacity(JOURNAL_MAX_ENTRIES),
                next_journal_id: 1,
                last_print_state: "standby".to_string(),
                last_print_filename: String::new(),
            })),
        })
    }

    fn gcodes_root(&self) -> RpcResult<PathBuf> {
        if let Some(root) = self.files.root_canonical("gcodes") {
            return Ok(root);
        }
        let fallback = self.data_path.join("gcodes");
        if fallback.is_dir() {
            Ok(fs::canonicalize(&fallback).unwrap_or(fallback))
        } else {
            Err(RpcError::internal("gcodes root directory is unavailable"))
        }
    }

    fn logs_root(&self) -> Option<PathBuf> {
        self.files.root_canonical("logs").or_else(|| {
            let p = self.data_path.join("logs");
            p.is_dir().then(|| fs::canonicalize(&p).unwrap_or(p))
        })
    }

    fn opt_ins(&self) -> Map<String, Value> {
        self.db
            .get_raw(HELIX_SCREEN_NAMESPACE, PLUGIN_FEATURES_KEY)
            .and_then(|v| v.as_object().cloned())
            .unwrap_or_default()
    }

    fn feature_enabled(&self, name: &str, acts: bool) -> bool {
        let opt_ins = self.opt_ins();
        match opt_ins.get(name).and_then(Value::as_bool) {
            Some(v) => v,
            None => !acts,
        }
    }

    /// `server.helix.status` / `GET /server/helix/status`
    pub fn status(&self) -> Value {
        let opt_ins = self.opt_ins();
        let active_prints = self.inner.lock().unwrap().active_links.len();
        let feat = |name: &str, ver: u32, acts: bool, available: bool, reason: Option<&str>| {
            let enabled = if !available {
                false
            } else {
                match opt_ins.get(name).and_then(Value::as_bool) {
                    Some(v) => v,
                    None => !acts,
                }
            };
            json!({
                "version": ver,
                "available": available,
                "enabled": enabled,
                "reason": reason,
            })
        };

        json!({
            "enabled": true,
            "temp_dir": DEFAULT_TEMP_DIR,
            "symlink_dir": DEFAULT_SYMLINK_DIR,
            "cleanup_delay": DEFAULT_CLEANUP_DELAY_S,
            "active_prints": active_prints,
            "version": HELIX_PLUGIN_VERSION,
            "convert_3mf": false,
            "start_3mf_on_upload": false,
            "api": HELIX_STATUS_API,
            "features": {
                "file_analysis": feat("file_analysis", 1, false, true, None),
                "server_edits": feat("server_edits", 2, false, true, None),
                "storage": feat("storage", 1, false, true, None),
                "storage_auto_cleanup": feat("storage_auto_cleanup", 1, true, true, None),
                "event_journal": feat("event_journal", 1, false, true, None),
                // Power-loss recovery is owned natively by k2klippy (`hark_plr`).
                "plr": feat("plr", 3, true, false, Some("managed_by_hark_plr")),
            }
        })
    }

    /// `server.helix.3mf_conversions` / `GET /server/helix/3mf_conversions`
    pub fn conversions_3mf(&self) -> Value {
        json!({ "conversions": [] })
    }

    /// `server.helix.analysis` / `GET /server/helix/analysis`
    pub fn analysis(&self, params: &Value) -> RpcResult<Value> {
        let raw_filename = params
            .get("filename")
            .and_then(Value::as_str)
            .unwrap_or("");
        let rel = normalize_and_validate_rel_path(raw_filename)?;
        if !is_analyzable_gcode(&rel) {
            return Err(RpcError::bad_request(format!(
                "not an analyzable G-code file: {rel}"
            )));
        }
        if !self.feature_enabled("file_analysis", false) {
            return Ok(json!({ "filename": rel, "status": "disabled" }));
        }

        let gc_root = self.gcodes_root()?;
        let full = resolve_within_root(&gc_root, &rel, true)?;
        let meta = match fs::metadata(&full) {
            Ok(m) if m.is_file() => m,
            Ok(_) => return Err(RpcError::not_found(format!("file not found: {rel}"))),
            Err(e) if e.kind() == io::ErrorKind::NotFound => {
                return Err(RpcError::not_found(format!("file not found: {rel}")));
            }
            Err(e) => return Err(RpcError::from(e)),
        };

        let file_size = meta.len();
        let (file_mtime, mtime_ns) = file_mtime_secs_and_ns(&meta);

        if let Some(cached) = self.inner.lock().unwrap().analysis_cache.get(&rel).cloned() {
            if cached.file_size == file_size && cached.mtime_ns == mtime_ns {
                return Ok(json!({
                    "filename": rel,
                    "status": "ready",
                    "analysis": cached.record,
                }));
            }
        }

        let record = build_file_analysis_record(&rel, &full, &gc_root, file_size, file_mtime)
            .map_err(|e| RpcError::internal(format!("analysis failed for {rel}: {e}")))?;

        self.inner.lock().unwrap().analysis_cache.insert(
            rel.clone(),
            CachedAnalysis {
                file_size,
                mtime_ns,
                record: record.clone(),
            },
        );

        Ok(json!({
            "filename": rel,
            "status": "ready",
            "analysis": record,
        }))
    }

    /// `server.helix.print_modified` / `POST /server/helix/print_modified`
    pub fn print_modified(&self, params: &Value) -> RpcResult<Value> {
        let orig = params
            .get("original_filename")
            .and_then(Value::as_str)
            .ok_or_else(|| RpcError::bad_request("Missing required parameter 'original_filename'"))?;
        let temp = params
            .get("temp_file_path")
            .and_then(Value::as_str)
            .ok_or_else(|| RpcError::bad_request("Missing required parameter 'temp_file_path'"))?;
        let copy_metadata = params
            .get("copy_metadata")
            .and_then(Value::as_bool)
            .unwrap_or(true);

        self.start_linked_print(orig, temp, copy_metadata)
    }

    /// `server.helix.print_edited` / `POST /server/helix/print_edited`
    pub fn print_edited(&self, params: &Value) -> RpcResult<Value> {
        if !self.feature_enabled("server_edits", false) {
            return Err(RpcError::new(503, 503, "Server-side edits are unavailable"));
        }
        let orig_raw = params
            .get("original_filename")
            .and_then(Value::as_str)
            .ok_or_else(|| RpcError::bad_request("Missing required parameter 'original_filename'"))?;
        let orig = normalize_and_validate_rel_path(orig_raw)?;

        let edits_val = params
            .get("edits")
            .and_then(Value::as_array)
            .ok_or_else(|| RpcError::bad_request("Invalid edit list: 'edits' must be an array"))?;
        let parsed_edits = parse_edit_list(edits_val)?;

        let gc_root = self.gcodes_root()?;
        let original_path = resolve_within_root(&gc_root, &orig, true)?;
        let orig_meta = fs::metadata(&original_path).map_err(|e| {
            if e.kind() == io::ErrorKind::NotFound {
                RpcError::not_found(format!("Original file not found: {orig}"))
            } else {
                RpcError::from(e)
            }
        })?;
        if !orig_meta.is_file() {
            return Err(RpcError::not_found(format!("Original file not found: {orig}")));
        }

        let temp_rel = match params.get("temp_file_path").and_then(Value::as_str) {
            Some(s) if !s.trim().is_empty() => normalize_and_validate_rel_path(s)?,
            _ => default_edited_temp_path(&orig),
        };
        let output_path = resolve_within_root(&gc_root, &temp_rel, false)?;
        if output_path.exists() {
            return Err(RpcError::conflict(format!("{temp_rel} already exists")));
        }

        self.check_free_space(&gc_root, orig_meta.len())?;

        if let Some(parent) = output_path.parent() {
            fs::create_dir_all(parent)?;
        }

        let lines_changed = stream_rewrite_gcode(&original_path, &output_path, &parsed_edits)?;

        match self.start_linked_print(&orig, &temp_rel, true) {
            Ok(mut res) => {
                if let Some(obj) = res.as_object_mut() {
                    obj.insert("lines_changed".to_string(), json!(lines_changed));
                }
                Ok(res)
            }
            Err(e) => {
                let _ = fs::remove_file(&output_path);
                Err(e)
            }
        }
    }

    fn start_linked_print(
        &self,
        original_raw: &str,
        temp_raw: &str,
        copy_metadata: bool,
    ) -> RpcResult<Value> {
        let orig = normalize_and_validate_rel_path(original_raw)?;
        let temp = normalize_and_validate_rel_path(temp_raw)?;

        let gc_root = self.gcodes_root()?;
        let orig_resolved = resolve_within_root(&gc_root, &orig, true)?;
        let temp_resolved = resolve_within_root(&gc_root, &temp, true)?;

        if !temp_resolved.is_file() {
            return Err(RpcError::bad_request(format!(
                "Temp file not found: {temp}. Upload the modified file first via /server/files/upload"
            )));
        }

        if let Err(e) = self.check_free_space(&gc_root, 0) {
            let _ = fs::remove_file(&temp_resolved);
            return Err(e);
        }

        if copy_metadata && orig_resolved.is_file() {
            copy_thumbs_best_effort(&gc_root, &orig_resolved, &temp_resolved);
        }

        let mut link_name = orig.clone();
        if link_name.to_ascii_lowercase().ends_with(".3mf") {
            link_name.truncate(link_name.len() - 4);
            if !link_name.to_ascii_lowercase().ends_with(".gcode") {
                link_name.push_str(".gcode");
            }
        }
        let print_rel = format!("{DEFAULT_SYMLINK_DIR}/full/{link_name}");
        let link_path = gc_root.join(&print_rel);
        if let Some(parent) = link_path.parent() {
            fs::create_dir_all(parent)?;
        }

        create_symlink_atomic(&temp_resolved, &link_path)?;

        // Attribute history & print_stats to the original filename while keeping
        // the symlink path active for Klipper virtual_sdcard.
        self.history
            .register_filename_alias(print_rel.clone(), orig.clone());
        self.inner
            .lock()
            .unwrap()
            .active_links
            .insert(print_rel.clone(), orig.clone());

        self.history.set_next_job_user("_TRUSTED_USER_");
        if let Err(e) = self.klippy.print_start(&print_rel) {
            let _ = fs::remove_file(&link_path);
            self.history.unregister_filename_alias(&print_rel);
            self.inner.lock().unwrap().active_links.remove(&print_rel);
            return Err(e);
        }

        Ok(json!({
            "original_filename": orig,
            "print_filename": print_rel,
            "temp_filename": temp,
            "status": "printing",
        }))
    }

    fn check_free_space(&self, gc_root: &Path, incoming_bytes: u64) -> RpcResult<()> {
        let Some(du) = statvfs_usage(gc_root) else {
            return Ok(());
        };
        let remaining = du.free.saturating_sub(incoming_bytes);
        if remaining < FREE_SPACE_FLOOR_BYTES {
            return Err(RpcError::new(
                507,
                507,
                format!(
                    "Insufficient disk space on gcodes volume: {} MiB free after write (< 100 MiB floor)",
                    remaining / (1024 * 1024)
                ),
            ));
        }
        Ok(())
    }

    /// `server.helix.storage` / `GET /server/helix/storage`
    pub fn storage(&self) -> RpcResult<Value> {
        let gc_root = self.gcodes_root()?;
        let logs_root = self.logs_root();
        let volume = statvfs_usage(&gc_root).map(|u| {
            json!({
                "total": u.total,
                "used": u.used,
                "free": u.free,
            })
        });

        let mut counts: BTreeMap<&'static str, (u64, u64)> = BTreeMap::new();
        for name in CONSUMER_NAMES {
            counts.insert(*name, (0, 0));
        }

        walk_gcodes_usage(&gc_root, &gc_root, &mut counts);
        if let Some(ref lr) = logs_root {
            walk_dir_usage(lr, "logs", true, &mut counts);
        }

        let consumers: Vec<Value> = CONSUMER_SPECS
            .iter()
            .map(|spec| {
                let (bytes, files) = counts.get(spec.name).copied().unwrap_or((0, 0));
                let available = match spec.root {
                    "gcodes" => true,
                    "logs" => logs_root.is_some(),
                    _ => false,
                };
                json!({
                    "name": spec.name,
                    "root": spec.root,
                    "bytes": bytes,
                    "files": files,
                    "available": available,
                    "cleanable": available && spec.cleanable,
                })
            })
            .collect();

        Ok(json!({
            "volume": volume,
            "floor": FREE_SPACE_FLOOR_BYTES,
            "consumers": consumers,
            "auto_cleanup": {
                "enabled": self.feature_enabled("storage_auto_cleanup", true),
                "last_run": Value::Null,
            }
        }))
    }

    /// `server.helix.storage_cleanup` / `POST /server/helix/storage_cleanup`
    pub fn storage_cleanup(&self, params: &Value) -> RpcResult<Value> {
        let consumer_name = params
            .get("consumer")
            .and_then(Value::as_str)
            .ok_or_else(|| RpcError::bad_request("Missing required parameter 'consumer'"))?;
        let older_than_s = params
            .get("older_than")
            .and_then(Value::as_f64)
            .unwrap_or(0.0)
            .max(0.0);

        let spec = CONSUMER_SPECS
            .iter()
            .find(|s| s.name == consumer_name)
            .ok_or_else(|| RpcError::bad_request(format!("Unknown consumer: {consumer_name}")))?;

        if !spec.cleanable {
            return Err(RpcError::conflict(format!(
                "{consumer_name} cannot be cleaned up here"
            )));
        }

        let gc_root = self.gcodes_root()?;
        let logs_root = self.logs_root();
        let active_rel = self.history.active_printing_filename();
        let mut protected: Vec<PathBuf> = Vec::new();
        if let Some(ref rel) = active_rel {
            let p = gc_root.join(rel);
            protected.push(p.clone());
            if let Ok(c) = fs::canonicalize(&p) {
                protected.push(c);
            }
        }

        let min_age = older_than_s.max(spec.min_age_s);
        let now = unix_now_f64();
        let mut removed = 0u64;
        let mut freed = 0u64;
        let mut errors = 0u64;

        let target_dirs: Vec<PathBuf> = match consumer_name {
            "helix_temp" => vec![
                gc_root.join(DEFAULT_TEMP_DIR),
                gc_root.join(DEFAULT_SYMLINK_DIR),
            ],
            "analysis_sidecars" => vec![gc_root.join(".helix_index")],
            "logs" => logs_root.into_iter().collect(),
            _ => Vec::new(),
        };

        for dir in target_dirs {
            if !dir.is_dir() {
                continue;
            }
            cleanup_dir_recursive(
                &dir,
                consumer_name == "logs",
                now,
                min_age,
                &protected,
                &mut removed,
                &mut freed,
                &mut errors,
            );
        }

        Ok(json!({
            "consumer": consumer_name,
            "removed": removed,
            "freed": freed,
            "errors": errors,
        }))
    }

    /// `server.helix.journal` / `GET /server/helix/journal`
    pub fn journal(&self, params: &Value) -> Value {
        let since = params
            .get("since")
            .and_then(Value::as_u64)
            .unwrap_or(0);
        let limit = params
            .get("limit")
            .and_then(Value::as_u64)
            .unwrap_or(100)
            .clamp(1, JOURNAL_MAX_ENTRIES as u64) as usize;

        let guard = self.inner.lock().unwrap();
        let newer: Vec<Value> = guard
            .journal
            .iter()
            .filter(|e| e.id > since)
            .map(JournalEntry::to_json)
            .collect();
        let truncated = newer.len() > limit;
        let start = newer.len().saturating_sub(limit);
        let latest_id = guard.next_journal_id.saturating_sub(1);

        json!({
            "entries": newer[start..].to_vec(),
            "truncated": truncated,
            "latest_id": latest_id,
            "enabled": self.feature_enabled("event_journal", false),
        })
    }

    /// Record Klipper `print_stats` lifecycle transitions into the RAM event journal
    /// and clean up finished `.helix_print` symlinks.
    pub fn on_print_stats_update(&self, ps_val: &Value) {
        let Some(map) = ps_val.as_object() else {
            return;
        };
        let new_state = map
            .get("state")
            .and_then(Value::as_str)
            .map(str::to_string);
        let new_file = map
            .get("filename")
            .and_then(Value::as_str)
            .map(str::to_string);

        let (prev_state, prev_file, cur_state, cur_file) = {
            let mut guard = self.inner.lock().unwrap();
            let ps = guard.last_print_state.clone();
            let pf = guard.last_print_filename.clone();
            if let Some(s) = new_state {
                guard.last_print_state = s;
            }
            if let Some(f) = new_file {
                guard.last_print_filename = f;
            }
            (
                ps,
                pf,
                guard.last_print_state.clone(),
                guard.last_print_filename.clone(),
            )
        };

        if cur_state != prev_state {
            match cur_state.as_str() {
                "paused" => {
                    self.push_journal_entry("pause", "", "", "command", "", &cur_file);
                }
                "complete" | "completed" | "error" | "cancelled" => {
                    let detail = if cur_state == "complete" {
                        "completed"
                    } else {
                        cur_state.as_str()
                    };
                    let fname = if cur_file.is_empty() { &prev_file } else { &cur_file };
                    self.push_journal_entry("job_end", "", "", detail, "", fname);
                    self.cleanup_finished_link(fname);
                }
                "standby" if prev_state == "printing" || prev_state == "paused" => {
                    self.cleanup_finished_link(&prev_file);
                }
                _ => {}
            }
        }
    }

    /// Record Klippy connection lifecycle transitions into the RAM event journal.
    pub fn on_klippy_lifecycle(&self, notify_method: &str) {
        let kind = match notify_method {
            "notify_klippy_ready" => "klippy_ready",
            "notify_klippy_shutdown" => "klippy_shutdown",
            "notify_klippy_disconnected" => "klippy_disconnect",
            _ => return,
        };
        self.push_journal_entry(kind, "", "", "", "", "");
    }

    fn cleanup_finished_link(&self, raw_print_name: &str) {
        let key = raw_print_name.trim_start_matches('/');
        if !key.starts_with(DEFAULT_SYMLINK_DIR) {
            return;
        }
        self.inner.lock().unwrap().active_links.remove(key);
        self.history.unregister_filename_alias(key);
        if let Ok(gc_root) = self.gcodes_root() {
            let p = gc_root.join(key);
            if p.symlink_metadata().is_ok() {
                let _ = fs::remove_file(&p);
            }
        }
    }

    fn push_journal_entry(
        &self,
        kind: &str,
        text: &str,
        cls: &str,
        detail: &str,
        job_id: &str,
        filename: &str,
    ) {
        let now = unix_now_f64();
        let mut guard = self.inner.lock().unwrap();

        if kind == "gcode_error" {
            let start = guard.journal.len().saturating_sub(JOURNAL_REPEAT_LOOKBACK);
            if let Some(existing) = guard.journal.iter_mut().skip(start).rev().find(|e| {
                e.kind == kind
                    && e.text == text
                    && e.cls == cls
                    && e.detail == detail
                    && e.job_id == job_id
                    && (now - e.last_time.max(e.time)).abs() <= JOURNAL_REPEAT_WINDOW_S
            }) {
                existing.count = existing.count.saturating_add(1);
                existing.last_time = now;
                return;
            }
        }

        let id = guard.next_journal_id;
        guard.next_journal_id = guard.next_journal_id.saturating_add(1);
        if guard.journal.len() >= JOURNAL_MAX_ENTRIES {
            guard.journal.pop_front();
        }
        guard.journal.push_back(JournalEntry {
            id,
            time: now,
            kind: kind.to_string(),
            text: text.to_string(),
            cls: cls.to_string(),
            detail: detail.to_string(),
            job_id: job_id.to_string(),
            filename: filename.to_string(),
            recovered: false,
            count: 1,
            last_time: 0.0,
        });
    }
}

// ============================================================================
// Path validation & disk utilities
// ============================================================================

fn normalize_and_validate_rel_path(raw: &str) -> RpcResult<String> {
    if raw.is_empty() {
        return Err(RpcError::bad_request("Filename cannot be empty"));
    }
    if raw.bytes().any(|b| b < 32 || b == b'\\') {
        return Err(RpcError::bad_request(
            "Filename contains invalid characters",
        ));
    }
    if raw.starts_with('/') {
        return Err(RpcError::bad_request(
            "Filename cannot be absolute path",
        ));
    }
    let clean = raw.trim_matches('/');
    if clean.is_empty() {
        return Err(RpcError::bad_request("Filename cannot be empty"));
    }
    for comp in Path::new(clean).components() {
        match comp {
            Component::Normal(_) => {}
            _ => {
                return Err(RpcError::bad_request(
                    "Filename cannot contain '..' or non-normal components",
                ));
            }
        }
    }
    Ok(clean.to_string())
}

fn resolve_within_root(root: &Path, rel: &str, must_exist: bool) -> RpcResult<PathBuf> {
    let candidate = root.join(rel);
    if must_exist {
        let resolved = fs::canonicalize(&candidate).map_err(|e| {
            if e.kind() == io::ErrorKind::NotFound {
                RpcError::not_found(format!("File not found: {rel}"))
            } else {
                RpcError::bad_request(format!("Invalid path '{rel}': {e}"))
            }
        })?;
        if !resolved.starts_with(root) {
            return Err(RpcError::bad_request(
                "Path traversal detected: path escapes gcodes directory",
            ));
        }
        return Ok(resolved);
    }

    // For new output files, canonicalize the deepest existing ancestor.
    let mut probe = candidate.parent();
    while let Some(p) = probe {
        if p.exists() {
            let canon_anc = fs::canonicalize(p)
                .map_err(|e| RpcError::bad_request(format!("Invalid path '{rel}': {e}")))?;
            if !canon_anc.starts_with(root) {
                return Err(RpcError::bad_request(
                    "Path traversal detected: path escapes gcodes directory",
                ));
            }
            let tail = candidate
                .strip_prefix(p)
                .map_err(|_| RpcError::bad_request("Invalid path"))?;
            return Ok(canon_anc.join(tail));
        }
        probe = p.parent();
    }
    Err(RpcError::bad_request("Path escapes gcodes directory"))
}

fn is_analyzable_gcode(rel: &str) -> bool {
    let lower = rel.to_ascii_lowercase();
    lower.ends_with(".gcode") || lower.ends_with(".g") || lower.ends_with(".gco")
}

fn file_mtime_secs_and_ns(meta: &fs::Metadata) -> (f64, i128) {
    match meta.modified() {
        Ok(t) => match t.duration_since(UNIX_EPOCH) {
            Ok(d) => (d.as_secs_f64(), d.as_nanos() as i128),
            Err(_) => (0.0, 0),
        },
        Err(_) => (0.0, 0),
    }
}

struct DiskUsage {
    total: u64,
    used: u64,
    free: u64,
}

fn statvfs_usage(path: &Path) -> Option<DiskUsage> {
    use std::ffi::CString;
    let c_path = CString::new(path.to_string_lossy().as_bytes()).ok()?;
    let mut st: libc::statvfs = unsafe { std::mem::zeroed() };
    let rc = unsafe { libc::statvfs(c_path.as_ptr(), &mut st) };
    if rc != 0 {
        return None;
    }
    let bsize = if st.f_frsize > 0 {
        st.f_frsize as u64
    } else {
        st.f_bsize as u64
    };
    let total = (st.f_blocks as u64).saturating_mul(bsize);
    let avail = (st.f_bavail as u64).saturating_mul(bsize);
    let free_raw = (st.f_bfree as u64).saturating_mul(bsize);
    let used = total.saturating_sub(free_raw);
    Some(DiskUsage {
        total,
        used,
        free: avail,
    })
}

fn copy_thumbs_best_effort(gc_root: &Path, orig: &Path, temp: &Path) {
    let (Some(orig_dir), Some(temp_dir)) = (orig.parent(), temp.parent()) else {
        return;
    };
    let (Some(orig_stem), Some(temp_stem)) = (orig.file_stem(), temp.file_stem()) else {
        return;
    };
    let orig_thumbs = orig_dir.join(".thumbs");
    if !orig_thumbs.is_dir() || !orig_thumbs.starts_with(gc_root) {
        return;
    }
    let Ok(entries) = fs::read_dir(&orig_thumbs) else {
        return;
    };
    let orig_prefix = orig_stem.to_string_lossy();
    let temp_prefix = temp_stem.to_string_lossy();
    let dest_thumbs = temp_dir.join(".thumbs");

    for entry in entries.flatten() {
        let name = entry.file_name();
        let name_str = name.to_string_lossy();
        if let Some(suffix) = name_str.strip_prefix(orig_prefix.as_ref()) {
            if suffix.starts_with('-') || suffix.starts_with('.') {
                let _ = fs::create_dir_all(&dest_thumbs);
                let dst = dest_thumbs.join(format!("{temp_prefix}{suffix}"));
                if !dst.exists() {
                    let _ = fs::copy(entry.path(), dst);
                }
            }
        }
    }
}

fn create_symlink_atomic(target: &Path, link_path: &Path) -> io::Result<()> {
    let parent = link_path
        .parent()
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "link has no parent"))?;
    let name = link_path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("link");
    let nonce = fastrand::u64(..);
    let tmp_link = parent.join(format!(".{name}.{nonce:016x}.tmp"));
    symlink(target, &tmp_link)?;
    if let Err(e) = fs::rename(&tmp_link, link_path) {
        let _ = fs::remove_file(&tmp_link);
        return Err(e);
    }
    Ok(())
}

// ============================================================================
// G-code analysis (`server.helix.analysis`) using `k2gcode`
// ============================================================================

fn build_file_analysis_record(
    rel: &str,
    full_path: &Path,
    gc_root: &Path,
    file_size: u64,
    file_mtime: f64,
) -> io::Result<Value> {
    let k2meta = k2gcode::extract_metadata(full_path, Some(gc_root), false)?;
    let scan = scan_gcode_analysis(full_path)?;

    let mut tool_indices: BTreeSet<usize> = BTreeSet::new();
    for &t in &scan.commanded_tools {
        tool_indices.insert(t);
    }
    let meta_count = scan
        .filament_colors
        .len()
        .max(scan.filament_types.len())
        .max(scan.filament_mm.len())
        .max(scan.filament_grams.len());
    for i in 0..meta_count {
        tool_indices.insert(i);
    }
    if tool_indices.is_empty() && k2meta.filament_total.is_some() {
        tool_indices.insert(0);
    }

    let tools: Vec<Value> = tool_indices
        .iter()
        .map(|&idx| {
            let mm = scan
                .filament_mm
                .get(idx)
                .copied()
                .flatten()
                .or_else(|| if idx == 0 { k2meta.filament_total } else { None });
            let grams = scan
                .filament_grams
                .get(idx)
                .copied()
                .flatten()
                .or_else(|| {
                    k2meta
                        .filament_weights
                        .as_ref()
                        .and_then(|w| w.get(idx).copied())
                })
                .or_else(|| {
                    if idx == 0 {
                        k2meta.filament_weight_total
                    } else {
                        None
                    }
                });
            let color = scan
                .filament_colors
                .get(idx)
                .cloned()
                .unwrap_or_default();
            let material = scan
                .filament_types
                .get(idx)
                .cloned()
                .unwrap_or_else(|| {
                    if idx == 0 {
                        k2meta.filament_type.clone().unwrap_or_default()
                    } else {
                        String::new()
                    }
                });

            let mut obj = Map::new();
            obj.insert("tool".to_string(), json!(idx));
            if let Some(v) = mm {
                obj.insert("mm".to_string(), json!(v));
            }
            if let Some(v) = grams {
                obj.insert("grams".to_string(), json!(v));
            }
            if !color.is_empty() {
                obj.insert("color".to_string(), json!(color));
            }
            if !material.is_empty() {
                obj.insert("material".to_string(), json!(material));
            }
            Value::Object(obj)
        })
        .collect();

    let (objects_source, objects_list) = match k2meta.objects {
        Some(objs) if !objs.is_empty() => {
            let list: Vec<Value> = objs
                .into_iter()
                .map(|o| {
                    let mut m = Map::new();
                    m.insert("name".to_string(), json!(o.name));
                    if let Some(c) = o.center {
                        m.insert("center".to_string(), json!([c[0], c[1]]));
                    }
                    if let Some(poly) = o.polygon {
                        let pts: Vec<Value> = poly.into_iter().map(|p| json!([p[0], p[1]])).collect();
                        m.insert("polygon".to_string(), json!(pts));
                    }
                    Value::Object(m)
                })
                .collect();
            ("define", list)
        }
        _ => ("none", Vec::new()),
    };

    let layer_count = k2meta
        .layer_count
        .unwrap_or(scan.layer_changes)
        .min(i32::MAX as u64);

    let mut bounds_obj = Map::new();
    if let Some(b) = scan.print_bounds {
        bounds_obj.insert(
            "print".to_string(),
            json!({
                "min": [b.min[0], b.min[1], b.min[2]],
                "max": [b.max[0], b.max[1], b.max[2]],
            }),
        );
    }
    if let Some(b) = scan.travel_bounds {
        bounds_obj.insert(
            "travel".to_string(),
            json!({
                "min": [b.min[0], b.min[1], b.min[2]],
                "max": [b.max[0], b.max[1], b.max[2]],
            }),
        );
    }
    if let Some(t) = scan.max_hotend_temp {
        bounds_obj.insert("max_hotend_temp".to_string(), json!(t));
    }
    if let Some(t) = scan.max_bed_temp {
        bounds_obj.insert("max_bed_temp".to_string(), json!(t));
    }

    let mut header = Map::new();
    if let Some(s) = k2meta.slicer {
        header.insert("slicer".to_string(), json!(s));
    }
    if let Some(v) = k2meta.slicer_version {
        header.insert("slicer_version".to_string(), json!(v));
    }
    if let Some(t) = k2meta.estimated_time {
        header.insert("estimated_time".to_string(), json!(t));
    }
    if let Some(d) = k2meta.nozzle_diameter {
        header.insert("nozzle_diameters".to_string(), json!([d]));
    }
    if let Some(model) = scan.printer_model {
        header.insert("printer_model".to_string(), json!(model));
    }

    let commanded: Vec<usize> = scan.commanded_tools.into_iter().collect();

    Ok(json!({
        "schema": ANALYSIS_SCHEMA,
        "filename": rel,
        "file_size": file_size,
        "file_mtime": file_mtime,
        "tools": tools,
        "objects": {
            "source": objects_source,
            "list": objects_list,
        },
        "layers": {
            "count": layer_count,
            "index": "",
        },
        "pauses": scan.pauses,
        "commanded_tools": commanded,
        "manual_change_tools": [],
        "tool_select_macros": false,
        "bounds": bounds_obj,
        "header": header,
    }))
}

#[derive(Clone, Copy)]
struct Box3 {
    min: [f64; 3],
    max: [f64; 3],
}

impl Box3 {
    fn include(&mut self, p: [f64; 3]) {
        for i in 0..3 {
            if p[i] < self.min[i] {
                self.min[i] = p[i];
            }
            if p[i] > self.max[i] {
                self.max[i] = p[i];
            }
        }
    }

    fn from_point(p: [f64; 3]) -> Self {
        Self { min: p, max: p }
    }
}

#[derive(Default)]
struct GcodeScan {
    commanded_tools: BTreeSet<usize>,
    pauses: u64,
    layer_changes: u64,
    print_bounds: Option<Box3>,
    travel_bounds: Option<Box3>,
    max_hotend_temp: Option<f64>,
    max_bed_temp: Option<f64>,
    filament_colors: Vec<String>,
    filament_types: Vec<String>,
    filament_mm: Vec<Option<f64>>,
    filament_grams: Vec<Option<f64>>,
    printer_model: Option<String>,
}

fn scan_gcode_analysis(path: &Path) -> io::Result<GcodeScan> {
    let f = File::open(path)?;
    let mut reader = BufReader::with_capacity(64 * 1024, f);
    let mut line_buf = Vec::with_capacity(256);
    let mut scan = GcodeScan::default();
    let mut abs_xyz = true;
    let mut pos = [0.0f64; 3];
    let mut has_xy = false;

    loop {
        line_buf.clear();
        let n = reader.read_until(b'\n', &mut line_buf)?;
        if n == 0 {
            break;
        }
        let Ok(raw) = std::str::from_utf8(&line_buf) else {
            continue;
        };
        let trimmed = raw.trim();
        if trimmed.is_empty() {
            continue;
        }
        if let Some(comment) = trimmed.strip_prefix(';') {
            let c = comment.trim();
            if c.starts_with("LAYER_CHANGE") {
                scan.layer_changes += 1;
            } else if let Some((k, v)) = c.split_once('=') {
                let key = k.trim();
                let val = v.trim();
                match key {
                    "filament_colour" | "filament_color" => {
                        scan.filament_colors = parse_slicer_list(val);
                    }
                    "filament_type" => {
                        scan.filament_types = parse_slicer_list(val);
                    }
                    "filament used [mm]" => {
                        scan.filament_mm = parse_slicer_nums(val);
                    }
                    "filament used [g]" => {
                        scan.filament_grams = parse_slicer_nums(val);
                    }
                    "printer_model" => {
                        if !val.is_empty() {
                            scan.printer_model = Some(val.to_string());
                        }
                    }
                    _ => {}
                }
            }
            continue;
        }

        let code_part = trimmed.split(';').next().unwrap_or("").trim();
        if code_part.is_empty() {
            continue;
        }

        // Bare toolchange T0, T1, ...
        if let Some((t_idx, _, _)) = parse_bare_tool_index(code_part.as_bytes()) {
            if t_idx < 256 {
                scan.commanded_tools.insert(t_idx);
            }
            continue;
        }

        let mut tokens = code_part.split_whitespace();
        let Some(cmd_raw) = tokens.next() else {
            continue;
        };
        let cmd = cmd_raw.to_ascii_uppercase();
        match cmd.as_str() {
            "G90" => abs_xyz = true,
            "G91" => abs_xyz = false,
            "G92" => {
                for tok in tokens {
                    if let Some(v) = parse_axis_val(tok, b'X') {
                        pos[0] = v;
                    } else if let Some(v) = parse_axis_val(tok, b'Y') {
                        pos[1] = v;
                    } else if let Some(v) = parse_axis_val(tok, b'Z') {
                        pos[2] = v;
                    }
                }
            }
            "G0" | "G1" => {
                let mut next = pos;
                let mut moved_xy = false;
                let mut moved_z = false;
                let mut has_pos_e = false;
                for tok in tokens {
                    if let Some(v) = parse_axis_val(tok, b'X') {
                        next[0] = if abs_xyz { v } else { pos[0] + v };
                        moved_xy = true;
                        has_xy = true;
                    } else if let Some(v) = parse_axis_val(tok, b'Y') {
                        next[1] = if abs_xyz { v } else { pos[1] + v };
                        moved_xy = true;
                        has_xy = true;
                    } else if let Some(v) = parse_axis_val(tok, b'Z') {
                        next[2] = if abs_xyz { v } else { pos[2] + v };
                        moved_z = true;
                    } else if let Some(e) = parse_axis_val(tok, b'E') {
                        if e > 0.0 {
                            has_pos_e = true;
                        }
                    }
                }
                if has_xy && (moved_xy || moved_z) {
                    if has_pos_e && cmd == "G1" {
                        match scan.print_bounds {
                            Some(ref mut b) => {
                                b.include(pos);
                                b.include(next);
                            }
                            None => {
                                let mut b = Box3::from_point(pos);
                                b.include(next);
                                scan.print_bounds = Some(b);
                            }
                        }
                    }
                    match scan.travel_bounds {
                        Some(ref mut b) => {
                            b.include(pos);
                            b.include(next);
                        }
                        None => {
                            let mut b = Box3::from_point(pos);
                            b.include(next);
                            scan.travel_bounds = Some(b);
                        }
                    }
                }
                pos = next;
            }
            "M104" | "M109" => {
                for tok in tokens {
                    if let Some(s) = parse_axis_val(tok, b'S') {
                        if s > 0.0 {
                            scan.max_hotend_temp = Some(
                                scan.max_hotend_temp.map_or(s, |cur| cur.max(s)),
                            );
                        }
                    } else if let Some(t) = parse_axis_uint(tok, b'T') {
                        if t < 256 {
                            scan.commanded_tools.insert(t);
                        }
                    }
                }
            }
            "M140" | "M190" => {
                for tok in tokens {
                    if let Some(s) = parse_axis_val(tok, b'S') {
                        if s > 0.0 {
                            scan.max_bed_temp = Some(scan.max_bed_temp.map_or(s, |cur| cur.max(s)));
                        }
                    }
                }
            }
            "M0" | "M1" | "M600" | "PAUSE" => {
                scan.pauses += 1;
            }
            _ => {}
        }
    }

    Ok(scan)
}

fn parse_slicer_list(val: &str) -> Vec<String> {
    let sep = if val.contains(';') { ';' } else { ',' };
    val.split(sep)
        .map(|s| s.trim().trim_matches('"').to_string())
        .collect()
}

fn parse_slicer_nums(val: &str) -> Vec<Option<f64>> {
    let sep = if val.contains(';') { ';' } else { ',' };
    val.split(sep)
        .map(|s| s.trim().parse::<f64>().ok().filter(|v| v.is_finite()))
        .collect()
}

fn parse_axis_val(tok: &str, axis: u8) -> Option<f64> {
    let b = tok.as_bytes();
    if b.len() >= 2 && b[0].to_ascii_uppercase() == axis {
        tok[1..].parse::<f64>().ok().filter(|v| v.is_finite())
    } else {
        None
    }
}

fn parse_axis_uint(tok: &str, axis: u8) -> Option<usize> {
    let b = tok.as_bytes();
    if b.len() >= 2 && b[0].to_ascii_uppercase() == axis {
        tok[1..].parse::<usize>().ok()
    } else {
        None
    }
}

// ============================================================================
// Server-side G-code edits (`server.helix.print_edited`)
// ============================================================================

#[derive(Clone, Debug)]
enum ParsedEditAction {
    CommentOut {
        end_line: Option<usize>,
        comment: String,
    },
    Delete {
        end_line: Option<usize>,
    },
    InjectBefore {
        gcode: String,
    },
    InjectAfter {
        gcode: String,
    },
    Replace {
        gcode: String,
        comment: String,
    },
}

#[derive(Clone, Debug)]
struct LineEdit {
    line_number: usize,
    expect_raw_line: String,
    action: ParsedEditAction,
}

#[derive(Clone, Debug)]
enum EditPlan {
    ToolRemap(BTreeMap<usize, usize>),
    Positional(Vec<LineEdit>),
}

fn parse_edit_list(edits: &[Value]) -> RpcResult<EditPlan> {
    if edits.is_empty() {
        return Err(RpcError::bad_request("Invalid edit list: edits array is empty"));
    }

    if edits.len() == 1 {
        if let Some(obj) = edits[0].as_object() {
            if obj.get("action").and_then(Value::as_str) == Some("tool_remap") {
                let map_obj = obj
                    .get("args")
                    .and_then(|a| a.get("map"))
                    .and_then(Value::as_object)
                    .ok_or_else(|| {
                        RpcError::bad_request("Invalid edit list: tool_remap missing args.map")
                    })?;
                if map_obj.is_empty() {
                    return Err(RpcError::bad_request(
                        "Invalid edit list: tool_remap map is empty",
                    ));
                }
                let mut remap = BTreeMap::new();
                for (k, v) in map_obj {
                    let logical = k.parse::<usize>().map_err(|_| {
                        RpcError::bad_request(format!("Invalid logical tool key: {k}"))
                    })?;
                    let physical = v
                        .as_u64()
                        .and_then(|u| usize::try_from(u).ok())
                        .ok_or_else(|| {
                            RpcError::bad_request(format!("Invalid physical tool target for {k}"))
                        })?;
                    remap.insert(logical, physical);
                }
                return Ok(EditPlan::ToolRemap(remap));
            }
        }
    }

    let mut out = Vec::with_capacity(edits.len());
    for item in edits {
        let obj = item
            .as_object()
            .ok_or_else(|| RpcError::bad_request("Invalid edit item: must be object"))?;
        let line_number = obj
            .get("line_number")
            .and_then(Value::as_u64)
            .and_then(|n| usize::try_from(n).ok())
            .filter(|&n| n > 0)
            .ok_or_else(|| RpcError::bad_request("Invalid edit: line_number must be >= 1"))?;
        let expect_raw_line = obj
            .get("expect_raw_line")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        let action_name = obj
            .get("action")
            .and_then(Value::as_str)
            .ok_or_else(|| RpcError::bad_request("Invalid edit: missing action"))?;
        let args = obj
            .get("args")
            .and_then(Value::as_object)
            .cloned()
            .unwrap_or_default();

        let action = match action_name {
            "comment_out" => {
                let end_line = parse_opt_end_line(&args, line_number)?;
                let comment = args
                    .get("comment")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string();
                ParsedEditAction::CommentOut { end_line, comment }
            }
            "delete" => {
                let end_line = parse_opt_end_line(&args, line_number)?;
                ParsedEditAction::Delete { end_line }
            }
            "inject_before" => {
                let gcode = args
                    .get("gcode")
                    .and_then(Value::as_str)
                    .ok_or_else(|| RpcError::bad_request("inject_before missing args.gcode"))?
                    .to_string();
                ParsedEditAction::InjectBefore { gcode }
            }
            "inject_after" => {
                let gcode = args
                    .get("gcode")
                    .and_then(Value::as_str)
                    .ok_or_else(|| RpcError::bad_request("inject_after missing args.gcode"))?
                    .to_string();
                ParsedEditAction::InjectAfter { gcode }
            }
            "replace" => {
                let gcode = args
                    .get("gcode")
                    .and_then(Value::as_str)
                    .ok_or_else(|| RpcError::bad_request("replace missing args.gcode"))?
                    .to_string();
                let comment = args
                    .get("comment")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string();
                ParsedEditAction::Replace { gcode, comment }
            }
            other => {
                return Err(RpcError::bad_request(format!(
                    "Unsupported edit action: {other}"
                )));
            }
        };

        out.push(LineEdit {
            line_number,
            expect_raw_line,
            action,
        });
    }

    out.sort_by_key(|e| e.line_number);
    Ok(EditPlan::Positional(out))
}

fn parse_opt_end_line(args: &Map<String, Value>, start_line: usize) -> RpcResult<Option<usize>> {
    let Some(v) = args.get("end_line") else {
        return Ok(None);
    };
    let end = v
        .as_u64()
        .and_then(|n| usize::try_from(n).ok())
        .filter(|&n| n >= start_line)
        .ok_or_else(|| RpcError::bad_request("Invalid edit: end_line < line_number"))?;
    Ok(Some(end))
}

fn default_edited_temp_path(original_rel: &str) -> String {
    let stem = Path::new(original_rel)
        .file_stem()
        .and_then(|s| s.to_str())
        .filter(|s| !s.is_empty())
        .unwrap_or("print");
    let ts = unix_now_f64().round() as u64;
    let nonce = fastrand::u16(..);
    format!("{DEFAULT_TEMP_DIR}/{stem}_{ts}_{nonce:04x}.gcode")
}

fn stream_rewrite_gcode(
    original_path: &Path,
    output_path: &Path,
    plan: &EditPlan,
) -> RpcResult<usize> {
    let parent = output_path
        .parent()
        .ok_or_else(|| RpcError::internal("output path missing parent"))?;
    let name = output_path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("edited.gcode");
    let nonce = fastrand::u64(..);
    let part_path = parent.join(format!(".{name}.{nonce:016x}.part"));

    let res = (|| -> RpcResult<usize> {
        let in_file = File::open(original_path)?;
        let out_file = OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&part_path)?;
        let mut reader = BufReader::with_capacity(64 * 1024, in_file);
        let mut writer = BufWriter::with_capacity(64 * 1024, out_file);
        let mut line_buf = Vec::with_capacity(256);
        let mut line_no = 0usize;
        let mut changed = 0usize;

        let mut next_edit_idx = 0usize;
        let mut active_range_delete_until: Option<usize> = None;
        let mut active_range_comment_until: Option<(usize, String)> = None;

        loop {
            line_buf.clear();
            let n = reader.read_until(b'\n', &mut line_buf)?;
            if n == 0 {
                break;
            }
            line_no += 1;

            let has_nl = line_buf.ends_with(b"\n");
            let line_no_nl = if has_nl {
                &line_buf[..line_buf.len() - 1]
            } else {
                &line_buf[..]
            };
            let has_cr = line_no_nl.ends_with(b"\r");
            let core = if has_cr {
                &line_no_nl[..line_no_nl.len() - 1]
            } else {
                line_no_nl
            };
            let nl: &[u8] = if has_cr && has_nl {
                b"\r\n"
            } else if has_nl {
                b"\n"
            } else {
                b""
            };

            match plan {
                EditPlan::ToolRemap(remap) => {
                    if let Some(rewritten) = remap_gcode_line(core, remap) {
                        writer.write_all(&rewritten)?;
                        writer.write_all(nl)?;
                        changed += 1;
                    } else {
                        writer.write_all(&line_buf)?;
                    }
                }
                EditPlan::Positional(edits) => {
                    if let Some(until) = active_range_delete_until {
                        if line_no <= until {
                            changed += 1;
                            if line_no == until {
                                active_range_delete_until = None;
                            }
                            continue;
                        }
                        active_range_delete_until = None;
                    }
                    if let Some((until, ref cmt)) = active_range_comment_until.clone() {
                        if line_no <= until {
                            write_commented_line(&mut writer, core, cmt, nl)?;
                            changed += 1;
                            if line_no == until {
                                active_range_comment_until = None;
                            }
                            continue;
                        }
                        active_range_comment_until = None;
                    }

                    let mut deleted = false;
                    let mut replaced = false;
                    let mut inject_after: Vec<String> = Vec::new();

                    while next_edit_idx < edits.len() && edits[next_edit_idx].line_number == line_no
                    {
                        let ed = &edits[next_edit_idx];
                        next_edit_idx += 1;
                        if !ed.expect_raw_line.is_empty() {
                            let actual_trim = String::from_utf8_lossy(core).trim().to_string();
                            if actual_trim != ed.expect_raw_line.trim() {
                                return Err(RpcError::conflict(format!(
                                    "File changed at line {line_no}: expected {:?}, found {:?}",
                                    ed.expect_raw_line.trim(),
                                    actual_trim
                                )));
                            }
                        }

                        match &ed.action {
                            ParsedEditAction::InjectBefore { gcode } => {
                                write_injected_block(&mut writer, gcode)?;
                                changed += 1;
                            }
                            ParsedEditAction::InjectAfter { gcode } => {
                                inject_after.push(gcode.clone());
                                changed += 1;
                            }
                            ParsedEditAction::Delete { end_line } => {
                                deleted = true;
                                changed += 1;
                                if let Some(end) = end_line {
                                    if *end > line_no {
                                        active_range_delete_until = Some(*end);
                                    }
                                }
                            }
                            ParsedEditAction::CommentOut { end_line, comment } => {
                                write_commented_line(&mut writer, core, comment, nl)?;
                                replaced = true;
                                changed += 1;
                                if let Some(end) = end_line {
                                    if *end > line_no {
                                        active_range_comment_until = Some((*end, comment.clone()));
                                    }
                                }
                            }
                            ParsedEditAction::Replace { gcode, comment } => {
                                if !comment.is_empty() {
                                    writeln!(writer, "{gcode}  ; [HelixScreen: {comment}]")?;
                                } else {
                                    writeln!(writer, "{gcode}")?;
                                }
                                replaced = true;
                                changed += 1;
                            }
                        }
                    }

                    if !deleted && !replaced {
                        writer.write_all(&line_buf)?;
                    }
                    for gcode in inject_after {
                        write_injected_block(&mut writer, &gcode)?;
                    }
                }
            }
        }

        if let EditPlan::Positional(edits) = plan {
            if next_edit_idx < edits.len() {
                return Err(RpcError::conflict(format!(
                    "Edit line {} exceeds file length ({line_no} lines)",
                    edits[next_edit_idx].line_number
                )));
            }
        }

        writer.flush()?;
        Ok(changed)
    })();

    match res {
        Ok(changed) => {
            if let Err(e) = fs::rename(&part_path, output_path) {
                let _ = fs::remove_file(&part_path);
                return Err(RpcError::from(e));
            }
            Ok(changed)
        }
        Err(e) => {
            let _ = fs::remove_file(&part_path);
            Err(e)
        }
    }
}

fn write_commented_line(
    writer: &mut BufWriter<File>,
    core: &[u8],
    reason: &str,
    nl: &[u8],
) -> io::Result<()> {
    writer.write_all(b"; ")?;
    writer.write_all(core)?;
    if !reason.is_empty() {
        writer.write_all(b"  ; [HelixScreen: ")?;
        writer.write_all(reason.as_bytes())?;
        writer.write_all(b"]")?;
    }
    if nl.is_empty() {
        writer.write_all(b"\n")
    } else {
        writer.write_all(nl)
    }
}

fn write_injected_block(writer: &mut BufWriter<File>, gcode: &str) -> io::Result<()> {
    if gcode.is_empty() {
        return Ok(());
    }
    writer.write_all(gcode.as_bytes())?;
    if !gcode.ends_with('\n') {
        writer.write_all(b"\n")?;
    }
    Ok(())
}

fn parse_bare_tool_index(line: &[u8]) -> Option<(usize, usize, usize)> {
    let trimmed = trim_ascii_start_idx(line);
    if trimmed >= line.len() || line[trimmed] != b'T' {
        return None;
    }
    let begin = trimmed + 1;
    let mut end = begin;
    while end < line.len() && line[end].is_ascii_digit() {
        end += 1;
    }
    if end == begin {
        return None;
    }
    // Rest before optional `;` comment must be whitespace only.
    let mut rest = end;
    while rest < line.len() {
        if line[rest] == b';' {
            break;
        }
        if !line[rest].is_ascii_whitespace() {
            return None;
        }
        rest += 1;
    }
    let idx = std::str::from_utf8(&line[begin..end]).ok()?.parse::<usize>().ok()?;
    Some((idx, begin, end))
}

fn trim_ascii_start_idx(line: &[u8]) -> usize {
    let mut i = 0;
    while i < line.len() && line[i].is_ascii_whitespace() {
        i += 1;
    }
    i
}

fn remap_gcode_line(line: &[u8], remap: &BTreeMap<usize, usize>) -> Option<Vec<u8>> {
    if line.is_empty() {
        return None;
    }
    if let Some((idx, begin, end)) = parse_bare_tool_index(line) {
        let mapped = remap.get(&idx).copied().unwrap_or(idx);
        if mapped == idx {
            return None;
        }
        let mut out = Vec::with_capacity(line.len() + 4);
        out.extend_from_slice(&line[..begin]);
        out.extend_from_slice(mapped.to_string().as_bytes());
        out.extend_from_slice(&line[end..]);
        return Some(out);
    }

    // M104 / M109 ... T<n>
    if line.starts_with(b"M104") || line.starts_with(b"M109") {
        let scan_end = line.iter().position(|&b| b == b';').unwrap_or(line.len());
        let mut i = 1usize;
        while i + 1 < scan_end {
            if line[i] == b'T' && line[i - 1].is_ascii_whitespace() && line[i + 1].is_ascii_digit() {
                let begin = i + 1;
                let mut end = begin;
                while end < scan_end && line[end].is_ascii_digit() {
                    end += 1;
                }
                if let Ok(idx) = std::str::from_utf8(&line[begin..end]).unwrap_or("").parse::<usize>() {
                    let mapped = remap.get(&idx).copied().unwrap_or(idx);
                    if mapped != idx {
                        let mut out = Vec::with_capacity(line.len() + 4);
                        out.extend_from_slice(&line[..begin]);
                        out.extend_from_slice(mapped.to_string().as_bytes());
                        out.extend_from_slice(&line[end..]);
                        return Some(out);
                    }
                }
                return None;
            }
            i += 1;
        }
        return None;
    }

    // Macro parameters INITIAL_TOOL=<n> / TOOL=<n> / EXTRUDER=<n>
    if line[0] == b';' {
        return None;
    }
    let first_space = line.iter().position(|b| b.is_ascii_whitespace())?;
    let scan_end = line[first_space..]
        .iter()
        .position(|&b| b == b';')
        .map_or(line.len(), |off| first_space + off);

    let mut out = Vec::with_capacity(line.len() + 8);
    let mut copied = 0usize;
    let mut i = first_space;
    while i < scan_end {
        while i < scan_end && line[i].is_ascii_whitespace() {
            i += 1;
        }
        let tok_begin = i;
        while i < scan_end && !line[i].is_ascii_whitespace() {
            i += 1;
        }
        let tok = &line[tok_begin..i];
        if let Some(eq) = tok.iter().position(|&b| b == b'=') {
            if eq > 0 {
                let key = &tok[..eq];
                let val = &tok[eq + 1..];
                let is_tool_key = key.eq_ignore_ascii_case(b"INITIAL_TOOL")
                    || key.eq_ignore_ascii_case(b"TOOL")
                    || (line.starts_with(b"SM_PRINT_") && key.eq_ignore_ascii_case(b"EXTRUDER"));
                if is_tool_key && !val.is_empty() && val.iter().all(|b| b.is_ascii_digit()) {
                    if let Ok(idx) = std::str::from_utf8(val).unwrap_or("").parse::<usize>() {
                        let mapped = remap.get(&idx).copied().unwrap_or(idx);
                        if mapped != idx {
                            let val_begin = tok_begin + eq + 1;
                            out.extend_from_slice(&line[copied..val_begin]);
                            out.extend_from_slice(mapped.to_string().as_bytes());
                            copied = i;
                        }
                    }
                }
            }
        }
    }
    if copied == 0 {
        None
    } else {
        out.extend_from_slice(&line[copied..]);
        Some(out)
    }
}

// ============================================================================
// Storage accounting & cleanup (`server.helix.storage`, `storage_cleanup`)
// ============================================================================

struct ConsumerSpec {
    name: &'static str,
    root: &'static str,
    cleanable: bool,
    min_age_s: f64,
}

const CONSUMER_NAMES: &[&str] = &[
    "helix_temp",
    "3mf_outputs",
    "analysis_sidecars",
    "photos",
    "timelapse",
    "logs",
    "thumbnails",
    "user_gcode",
    "plr",
];

const CONSUMER_SPECS: &[ConsumerSpec] = &[
    ConsumerSpec { name: "helix_temp", root: "gcodes", cleanable: true, min_age_s: 600.0 },
    ConsumerSpec { name: "3mf_outputs", root: "gcodes", cleanable: false, min_age_s: 0.0 },
    ConsumerSpec { name: "analysis_sidecars", root: "gcodes", cleanable: true, min_age_s: 0.0 },
    ConsumerSpec { name: "photos", root: "gcodes", cleanable: false, min_age_s: 0.0 },
    ConsumerSpec { name: "timelapse", root: "timelapse", cleanable: false, min_age_s: 300.0 },
    ConsumerSpec { name: "logs", root: "logs", cleanable: true, min_age_s: 300.0 },
    ConsumerSpec { name: "thumbnails", root: "gcodes", cleanable: false, min_age_s: 0.0 },
    ConsumerSpec { name: "user_gcode", root: "gcodes", cleanable: false, min_age_s: 0.0 },
    ConsumerSpec { name: "plr", root: "data", cleanable: false, min_age_s: 0.0 },
];

fn classify_gcodes_rel(rel: &str) -> &'static str {
    let mut parts = rel.split('/');
    let Some(top) = parts.next() else {
        return "user_gcode";
    };
    if rel.contains('/') {
        if top == DEFAULT_TEMP_DIR || top == DEFAULT_SYMLINK_DIR {
            return "helix_temp";
        }
        if top == ".helix_index" {
            return "analysis_sidecars";
        }
        if top == ".helix_photos" {
            return "photos";
        }
    }
    let segs: Vec<&str> = rel.split('/').collect();
    if segs.len() >= 2 && segs[..segs.len() - 1].contains(&".thumbs") {
        return "thumbnails";
    }
    "user_gcode"
}

fn walk_gcodes_usage(root: &Path, dir: &Path, counts: &mut BTreeMap<&'static str, (u64, u64)>) {
    let Ok(entries) = fs::read_dir(dir) else {
        return;
    };
    for entry in entries.flatten() {
        let p = entry.path();
        let Ok(meta) = fs::symlink_metadata(&p) else {
            continue;
        };
        if meta.file_type().is_symlink() {
            if let Ok(rel) = p.strip_prefix(root) {
                let rel_str = rel.to_string_lossy();
                let key = classify_gcodes_rel(&rel_str);
                let e = counts.entry(key).or_insert((0, 0));
                e.1 += 1;
            }
            continue;
        }
        if meta.is_dir() {
            walk_gcodes_usage(root, &p, counts);
        } else if meta.is_file() {
            if let Ok(rel) = p.strip_prefix(root) {
                let rel_str = rel.to_string_lossy();
                let key = classify_gcodes_rel(&rel_str);
                let e = counts.entry(key).or_insert((0, 0));
                e.0 = e.0.saturating_add(meta.len());
                e.1 += 1;
            }
        }
    }
}

fn is_allowed_log_name(name: &str) -> bool {
    name.ends_with(".log") || name.contains(".log.")
}

fn walk_dir_usage(
    dir: &Path,
    consumer: &'static str,
    logs_filter: bool,
    counts: &mut BTreeMap<&'static str, (u64, u64)>,
) {
    let Ok(entries) = fs::read_dir(dir) else {
        return;
    };
    for entry in entries.flatten() {
        let p = entry.path();
        let Ok(meta) = fs::symlink_metadata(&p) else {
            continue;
        };
        if meta.is_dir() {
            walk_dir_usage(&p, consumer, logs_filter, counts);
        } else if meta.is_file() {
            if logs_filter {
                let fname = entry.file_name();
                if !is_allowed_log_name(&fname.to_string_lossy()) {
                    continue;
                }
            }
            let e = counts.entry(consumer).or_insert((0, 0));
            e.0 = e.0.saturating_add(meta.len());
            e.1 += 1;
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn cleanup_dir_recursive(
    dir: &Path,
    logs_filter: bool,
    now: f64,
    min_age_s: f64,
    protected: &[PathBuf],
    removed: &mut u64,
    freed: &mut u64,
    errors: &mut u64,
) {
    let Ok(entries) = fs::read_dir(dir) else {
        return;
    };
    for entry in entries.flatten() {
        let p = entry.path();
        let Ok(meta) = fs::symlink_metadata(&p) else {
            continue;
        };
        if meta.is_dir() {
            cleanup_dir_recursive(
                &p,
                logs_filter,
                now,
                min_age_s,
                protected,
                removed,
                freed,
                errors,
            );
            let _ = fs::remove_dir(&p);
            continue;
        }
        if logs_filter {
            let fname = entry.file_name();
            if !is_allowed_log_name(&fname.to_string_lossy()) {
                continue;
            }
        }
        if protected.iter().any(|prot| prot == &p) {
            continue;
        }
        if let Ok(canon) = fs::canonicalize(&p) {
            if protected.iter().any(|prot| prot == &canon) {
                continue;
            }
        }
        let (mtime, _) = file_mtime_secs_and_ns(&meta);
        if (now - mtime) < min_age_s {
            continue;
        }
        let len = if meta.is_file() { meta.len() } else { 0 };
        match fs::remove_file(&p) {
            Ok(()) => {
                *removed += 1;
                *freed = freed.saturating_add(len);
            }
            Err(_) => {
                *errors += 1;
            }
        }
    }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::DataStoreConfig;
    use crate::data_store::DataStore;
    use crate::files::FileManagerOptions;
    use crate::noop_client_notify;
    use crate::noop_notify;

    struct TempDirGuard(PathBuf);
    impl TempDirGuard {
        fn new(name: &str) -> Self {
            let p = std::env::temp_dir().join(format!(
                "k2raker_helix_{name}_{}_{}",
                std::process::id(),
                fastrand::u64(..)
            ));
            let _ = fs::remove_dir_all(&p);
            fs::create_dir_all(p.join("gcodes")).unwrap();
            fs::create_dir_all(p.join("logs")).unwrap();
            fs::create_dir_all(p.join("database")).unwrap();
            Self(p)
        }
    }
    impl Drop for TempDirGuard {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    fn make_mgr(root: &Path) -> Arc<HelixPrintManager> {
        let db = Database::open(root).unwrap();
        let notify = noop_notify();
        let ds = Arc::new(DataStore::from_config(&DataStoreConfig::default()));
        let history = HistoryManager::new(root, db.clone(), notify.clone());
        let files = FileManager::new(
            root,
            db.clone(),
            notify.clone(),
            FileManagerOptions {
                enable_object_processing: true,
                queue_gcode_uploads: false,
                enable_config_write_access: true,
                enable_inotify: false,
            },
        )
        .unwrap();
        files.attach_history(&history);
        let klippy = KlippyBridge::new(
            root.join("missing_klippy.sock"),
            ds,
            notify,
            noop_client_notify(),
            None,
        );
        HelixPrintManager::new(root, files, history, klippy, db)
    }

    #[test]
    fn helix_status_and_3mf_conversions_match_v2_schema() {
        let td = TempDirGuard::new("status");
        let mgr = make_mgr(&td.0);
        let st = mgr.status();
        assert_eq!(st["enabled"], true);
        assert_eq!(st["api"], 2);
        assert_eq!(st["version"], "1.1.2");
        assert_eq!(st["symlink_dir"], ".helix_print");
        assert_eq!(st["features"]["file_analysis"]["available"], true);
        assert_eq!(st["features"]["server_edits"]["version"], 2);
        assert_eq!(st["features"]["storage"]["available"], true);
        assert_eq!(st["features"]["event_journal"]["available"], true);
        assert_eq!(st["features"]["plr"]["available"], false);
        assert_eq!(mgr.conversions_3mf(), json!({"conversions": []}));
    }

    #[test]
    fn helix_analysis_extracts_k2gcode_and_bounds() {
        let td = TempDirGuard::new("analysis");
        let mgr = make_mgr(&td.0);
        let gcode = td.0.join("gcodes/benchy.gcode");
        fs::write(
            &gcode,
            "; generated by OrcaSlicer 2.3.0 on 2026-03-10 at 10:00:00\n\
             ; filament_type = PLA;PETG\n\
             ; filament_colour = #FFFFFF;#FF0000\n\
             ; filament used [mm] = 1234.5;100.0\n\
             ; filament used [g] = 3.7;0.3\n\
             ; estimated printing time (normal mode) = 12m 30s\n\
             EXCLUDE_OBJECT_DEFINE NAME=Cube CENTER=25,25 POLYGON=[[20,20],[30,20],[30,30],[20,30]]\n\
             G90\n\
             M104 S220 T0\n\
             M140 S60\n\
             T0\n\
             G0 X10 Y10 Z0.2\n\
             G1 X30 Y40 E1.5\n\
             T1\n\
             M600\n",
        )
        .unwrap();

        let res = mgr.analysis(&json!({"filename": "benchy.gcode"})).unwrap();
        assert_eq!(res["status"], "ready");
        let a = &res["analysis"];
        assert_eq!(a["schema"], 1);
        assert_eq!(a["pauses"], 1);
        assert_eq!(a["commanded_tools"], json!([0, 1]));
        assert_eq!(a["tools"][0]["material"], "PLA");
        assert_eq!(a["tools"][0]["color"], "#FFFFFF");
        assert_eq!(a["tools"][1]["material"], "PETG");
        assert_eq!(a["bounds"]["print"]["min"], json!([10.0, 10.0, 0.2]));
        assert_eq!(a["bounds"]["print"]["max"], json!([30.0, 40.0, 0.2]));
        assert_eq!(a["bounds"]["max_hotend_temp"], 220.0);
        assert_eq!(a["bounds"]["max_bed_temp"], 60.0);
        assert_eq!(a["objects"]["source"], "define");
        assert_eq!(a["objects"]["list"][0]["name"], "Cube");
    }

    #[test]
    fn helix_analysis_rejects_traversal_and_missing() {
        let td = TempDirGuard::new("analysis_sec");
        let mgr = make_mgr(&td.0);
        let err = mgr.analysis(&json!({"filename": "../etc/passwd"})).unwrap_err();
        assert_eq!(err.http_status, 400);
        let err404 = mgr.analysis(&json!({"filename": "missing.gcode"})).unwrap_err();
        assert_eq!(err404.http_status, 404);
    }

    #[test]
    fn stream_rewrite_handles_positional_edits_and_tool_remap() {
        let td = TempDirGuard::new("edits");
        let orig = td.0.join("gcodes/test.gcode");
        let out = td.0.join("gcodes/.helix_temp/test_out.gcode");
        fs::create_dir_all(out.parent().unwrap()).unwrap();
        fs::write(
            &orig,
            "G28\nG29\nM104 S210 T0\nT0\nSTART_PRINT INITIAL_TOOL=0\n",
        )
        .unwrap();

        let plan = parse_edit_list(&[
            json!({
                "line_number": 2,
                "expect_raw_line": "G29",
                "action": "comment_out",
                "args": {"comment": "skip mesh"}
            }),
            json!({
                "line_number": 4,
                "expect_raw_line": "T0",
                "action": "replace",
                "args": {"gcode": "T2", "comment": "remap"}
            }),
        ])
        .unwrap();
        let changed = stream_rewrite_gcode(&orig, &out, &plan).unwrap();
        assert_eq!(changed, 2);
        let text = fs::read_to_string(&out).unwrap();
        assert!(text.contains("; G29  ; [HelixScreen: skip mesh]\n"));
        assert!(text.contains("T2  ; [HelixScreen: remap]\n"));

        // Mismatched expect_raw_line must return 409 Conflict
        let bad_plan = parse_edit_list(&[json!({
            "line_number": 1,
            "expect_raw_line": "G29",
            "action": "delete",
            "args": {}
        })])
        .unwrap();
        let err = stream_rewrite_gcode(&orig, &out, &bad_plan).unwrap_err();
        assert_eq!(err.http_status, 409);

        // Tool remap
        let out2 = td.0.join("gcodes/.helix_temp/test_remap.gcode");
        let remap_plan = parse_edit_list(&[json!({
            "line_number": 0,
            "expect_raw_line": "",
            "action": "tool_remap",
            "args": {"map": {"0": 2}}
        })])
        .unwrap();
        let changed2 = stream_rewrite_gcode(&orig, &out2, &remap_plan).unwrap();
        assert_eq!(changed2, 3);
        let text2 = fs::read_to_string(&out2).unwrap();
        assert!(text2.contains("M104 S210 T2\n"));
        assert!(text2.contains("T2\n"));
        assert!(text2.contains("START_PRINT INITIAL_TOOL=2\n"));
    }

    #[test]
    fn helix_storage_and_cleanup_work() {
        let td = TempDirGuard::new("storage");
        let mgr = make_mgr(&td.0);
        fs::create_dir_all(td.0.join("gcodes/.helix_temp")).unwrap();
        fs::write(td.0.join("gcodes/part.gcode"), vec![b'A'; 100]).unwrap();
        fs::write(td.0.join("gcodes/.helix_temp/old.gcode"), vec![b'B'; 50]).unwrap();

        let rep = mgr.storage().unwrap();
        let consumers = rep["consumers"].as_array().unwrap();
        let temp_entry = consumers.iter().find(|c| c["name"] == "helix_temp").unwrap();
        assert_eq!(temp_entry["bytes"], 50);
        assert_eq!(temp_entry["cleanable"], true);

        // Non-cleanable consumer returns 409
        let err = mgr
            .storage_cleanup(&json!({"consumer": "user_gcode", "older_than": 0}))
            .unwrap_err();
        assert_eq!(err.http_status, 409);

        // Fresh file (< 600s min_age) is protected
        let cl = mgr
            .storage_cleanup(&json!({"consumer": "helix_temp", "older_than": 0}))
            .unwrap();
        assert_eq!(cl["removed"], 0);
    }

    #[test]
    fn helix_journal_records_and_queries() {
        let td = TempDirGuard::new("journal");
        let mgr = make_mgr(&td.0);
        mgr.on_klippy_lifecycle("notify_klippy_ready");
        mgr.on_print_stats_update(&json!({"state": "printing", "filename": "cube.gcode"}));
        mgr.on_print_stats_update(&json!({"state": "paused", "filename": "cube.gcode"}));
        mgr.on_print_stats_update(&json!({"state": "complete", "filename": "cube.gcode"}));

        let j = mgr.journal(&json!({"since": 0, "limit": 10}));
        assert_eq!(j["latest_id"], 3);
        let entries = j["entries"].as_array().unwrap();
        assert_eq!(entries.len(), 3);
        assert_eq!(entries[0]["kind"], "klippy_ready");
        assert_eq!(entries[1]["kind"], "pause");
        assert_eq!(entries[2]["kind"], "job_end");
        assert_eq!(entries[2]["detail"], "completed");
        assert_eq!(entries[2]["job"]["filename"], "cube.gcode");
    }
}
