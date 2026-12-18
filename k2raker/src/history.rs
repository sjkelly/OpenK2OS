//! Print job history tracker (`server.history.*`) and print job queue (`server.job_queue.*`)
//! matching Moonraker v0.9.3 (API 1.4.0) with zero mid-print eMMC writes.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, RwLock};

use serde::{Deserialize, Serialize};
use rustc_hash::FxHashMap;
use serde_json::{json, Map, Value};

use crate::database::Database;
use crate::{unix_now_f64, NotifyFn, PrintStatsHook, RpcError, RpcResult};

/// Callback `(filename, expected_modified)` checking whether `<gcodes>/<filename>` still exists.
pub type FileExistsFn = Arc<dyn Fn(&str, Option<f64>) -> bool + Send + Sync>;

/// Callback `(filename)` invoked by `JobQueueManager` to start printing a queued G-code file.
pub type StartPrintFn = Arc<dyn Fn(&str) -> RpcResult<()> + Send + Sync>;

/// Callback returning whether Klippy is ready & idle (able to start a new print from the queue).
pub type CanPrintFn = Arc<dyn Fn() -> bool + Send + Sync>;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct JobTotals {
    pub total_jobs: u64,
    pub total_time: f64,
    pub total_print_time: f64,
    pub total_filament_used: f64,
    pub longest_job: f64,
    pub longest_print: f64,
}

impl Default for JobTotals {
    fn default() -> Self {
        Self {
            total_jobs: 0,
            total_time: 0.0,
            total_print_time: 0.0,
            total_filament_used: 0.0,
            longest_job: 0.0,
            longest_print: 0.0,
        }
    }
}

impl JobTotals {
    fn from_value(v: &Value) -> Self {
        let Some(obj) = v.as_object() else {
            return Self::default();
        };
        Self {
            total_jobs: obj
                .get("total_jobs")
                .and_then(Value::as_u64)
                .unwrap_or(0),
            total_time: obj
                .get("total_time")
                .and_then(Value::as_f64)
                .unwrap_or(0.0),
            total_print_time: obj
                .get("total_print_time")
                .and_then(Value::as_f64)
                .unwrap_or(0.0),
            total_filament_used: obj
                .get("total_filament_used")
                .and_then(Value::as_f64)
                .unwrap_or(0.0),
            longest_job: obj
                .get("longest_job")
                .and_then(Value::as_f64)
                .unwrap_or(0.0),
            longest_print: obj
                .get("longest_print")
                .and_then(Value::as_f64)
                .unwrap_or(0.0),
        }
    }

    fn record_job(&mut self, job: &HistoryJob) {
        self.total_jobs = self.total_jobs.saturating_add(1);
        self.total_time += job.total_duration.max(0.0);
        self.total_print_time += job.print_duration.max(0.0);
        self.total_filament_used += job.filament_used.max(0.0);
        if job.total_duration > self.longest_job {
            self.longest_job = job.total_duration;
        }
        if job.print_duration > self.longest_print {
            self.longest_print = job.print_duration;
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HistoryJob {
    pub job_id: String,
    pub user: String,
    pub filename: String,
    pub status: String,
    pub start_time: f64,
    pub end_time: Option<f64>,
    pub print_duration: f64,
    pub total_duration: f64,
    pub filament_used: f64,
    pub metadata: Value,
    pub auxiliary_data: Value,
}

impl HistoryJob {
    fn from_numeric_and_value(num_id: u64, v: &Value) -> Option<Self> {
        let obj = v.as_object()?;
        let job_id = format!("{num_id:06X}");
        Some(Self {
            job_id,
            user: obj
                .get("user")
                .and_then(Value::as_str)
                .unwrap_or("No User")
                .to_string(),
            filename: obj
                .get("filename")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string(),
            status: obj
                .get("status")
                .and_then(Value::as_str)
                .unwrap_or("completed")
                .to_string(),
            start_time: obj.get("start_time").and_then(Value::as_f64).unwrap_or(0.0),
            end_time: obj.get("end_time").and_then(Value::as_f64),
            print_duration: obj
                .get("print_duration")
                .and_then(Value::as_f64)
                .unwrap_or(0.0),
            total_duration: obj
                .get("total_duration")
                .and_then(Value::as_f64)
                .unwrap_or(0.0),
            filament_used: obj
                .get("filament_used")
                .and_then(Value::as_f64)
                .unwrap_or(0.0),
            metadata: obj
                .get("metadata")
                .filter(|m| m.is_object())
                .cloned()
                .unwrap_or_else(|| json!({})),
            auxiliary_data: obj
                .get("auxiliary_data")
                .filter(|a| a.is_array())
                .cloned()
                .unwrap_or_else(|| json!([])),
        })
    }

    fn to_stored_json(&self) -> Value {
        json!({
            "job_id": self.job_id,
            "user": self.user,
            "filename": self.filename,
            "status": self.status,
            "start_time": self.start_time,
            "end_time": self.end_time,
            "print_duration": self.print_duration,
            "total_duration": self.total_duration,
            "filament_used": self.filament_used,
            "metadata": self.metadata,
            "auxiliary_data": self.auxiliary_data,
        })
    }

    fn to_api_json(&self, exists: bool) -> Value {
        json!({
            "job_id": self.job_id,
            "exists": exists,
            "end_time": self.end_time,
            "filament_used": self.filament_used,
            "filename": self.filename,
            "metadata": self.metadata,
            "print_duration": self.print_duration,
            "status": self.status,
            "start_time": self.start_time,
            "total_duration": self.total_duration,
            "user": self.user,
            "auxiliary_data": self.auxiliary_data,
        })
    }

    fn metadata_modified(&self) -> Option<f64> {
        self.metadata.get("modified").and_then(Value::as_f64)
    }
}

#[derive(Debug, Clone, Default)]
struct PrintStatsSnapshot {
    state: String,
    filename: String,
    total_duration: f64,
    print_duration: f64,
    filament_used: f64,
}

impl PrintStatsSnapshot {
    fn merge_from(&mut self, ps: &Map<String, Value>) {
        if let Some(s) = ps.get("state").and_then(Value::as_str) {
            self.state = s.to_string();
        }
        if let Some(f) = ps.get("filename").and_then(Value::as_str) {
            self.filename = f.trim_start_matches('/').to_string();
        }
        if let Some(td) = ps.get("total_duration").and_then(Value::as_f64) {
            self.total_duration = td;
        }
        if let Some(pd) = ps.get("print_duration").and_then(Value::as_f64) {
            self.print_duration = pd;
        }
        if let Some(fu) = ps.get("filament_used").and_then(Value::as_f64) {
            self.filament_used = fu;
        }
    }
}

struct HistoryInner {
    next_job_id: u64,
    totals: JobTotals,
    jobs: BTreeMap<u64, HistoryJob>,
    current_job_id: Option<u64>,
    last_stats: PrintStatsSnapshot,
    job_user: String,
    filename_aliases: FxHashMap<String, String>,
}

/// Thread-safe `server.history.*` manager.
#[derive(Clone)]
pub struct HistoryManager {
    data_path: PathBuf,
    db: Database,
    notify: NotifyFn,
    inner: Arc<Mutex<HistoryInner>>,
    file_exists_fn: Arc<RwLock<Option<FileExistsFn>>>,
    job_queue: Arc<RwLock<Option<JobQueueManager>>>,
}

impl HistoryManager {
    pub fn new(data_path: impl AsRef<Path>, db: Database, notify: NotifyFn) -> Self {
        let data_path = data_path.as_ref().to_path_buf();
        let raw_ns = db.get_protected_namespace("history");

        let totals = raw_ns
            .get("job_totals")
            .map(JobTotals::from_value)
            .unwrap_or_default();

        let mut jobs: BTreeMap<u64, HistoryJob> = BTreeMap::new();
        let mut max_seen_id = 0u64;
        let mut had_in_progress = false;

        if let Some(jobs_obj) = raw_ns.get("jobs").and_then(Value::as_object) {
            for (hex_id, job_val) in jobs_obj {
                let Ok(num_id) = u64::from_str_radix(hex_id.trim(), 16) else {
                    continue;
                };
                if num_id == 0 {
                    continue;
                }
                if let Some(mut job) = HistoryJob::from_numeric_and_value(num_id, job_val) {
                    if job.status == "in_progress" {
                        job.status = "interrupted".to_string();
                        had_in_progress = true;
                    }
                    if num_id > max_seen_id {
                        max_seen_id = num_id;
                    }
                    jobs.insert(num_id, job);
                }
            }
        }

        let stored_next = raw_ns
            .get("next_job_id")
            .and_then(Value::as_u64)
            .unwrap_or(1);
        let next_job_id = stored_next.max(max_seen_id.saturating_add(1)).max(1);

        let inner = HistoryInner {
            next_job_id,
            totals,
            jobs,
            current_job_id: None,
            last_stats: PrintStatsSnapshot {
                state: "standby".to_string(),
                ..Default::default()
            },
            job_user: "No User".to_string(),
            filename_aliases: FxHashMap::default(),
        };

        let mgr = Self {
            data_path,
            db,
            notify,
            inner: Arc::new(Mutex::new(inner)),
            file_exists_fn: Arc::new(RwLock::new(None)),
            job_queue: Arc::new(RwLock::new(None)),
        };

        if had_in_progress {
            let guard = mgr.inner.lock().unwrap();
            let _ = mgr.persist_locked(&guard);
        }

        mgr
    }

    pub fn set_file_exists_checker(&self, checker: FileExistsFn) {
        *self.file_exists_fn.write().unwrap() = Some(checker);
    }

    pub fn attach_job_queue(&self, queue: JobQueueManager) {
        *self.job_queue.write().unwrap() = Some(queue);
    }

    pub fn set_next_job_user(&self, user: impl Into<String>) {
        let mut guard = self.inner.lock().unwrap();
        let u = user.into();
        guard.job_user = if u.is_empty() {
            "No User".to_string()
        } else {
            u
        };
        if let Some(cur_id) = guard.current_job_id {
            let user_copy = guard.job_user.clone();
            if let Some(job) = guard.jobs.get_mut(&cur_id) {
                job.user = user_copy;
            }
        }
    }

    pub fn register_filename_alias(&self, print_path: String, original_name: String) {
        let key = print_path.trim_start_matches('/').to_string();
        self.inner
            .lock()
            .unwrap()
            .filename_aliases
            .insert(key, original_name);
    }

    pub fn unregister_filename_alias(&self, print_path: &str) {
        let key = print_path.trim_start_matches('/');
        self.inner.lock().unwrap().filename_aliases.remove(key);
    }

    pub fn resolve_filename_alias(&self, raw_filename: &str) -> String {
        let guard = self.inner.lock().unwrap();
        Self::resolve_alias_locked(&guard, raw_filename)
    }

    fn resolve_alias_locked(guard: &HistoryInner, raw_filename: &str) -> String {
        let key = raw_filename.trim_start_matches('/');
        guard
            .filename_aliases
            .get(key)
            .cloned()
            .unwrap_or_else(|| raw_filename.to_string())
    }

    /// Build a `PrintStatsHook` closure suitable for `KlippyBridge::new` / `set_print_stats_hook`.
    pub fn make_print_stats_hook(&self) -> PrintStatsHook {
        let this = self.clone();
        Arc::new(move |ps: &Value| {
            this.on_print_stats_update(ps);
        })
    }

    /// Return the currently printing or paused G-code filename (relative to `gcodes/`), if any.
    pub fn active_printing_filename(&self) -> Option<String> {
        let guard = self.inner.lock().unwrap();
        if matches!(guard.last_stats.state.as_str(), "printing" | "paused")
            && !guard.last_stats.filename.is_empty()
        {
            Some(guard.last_stats.filename.clone())
        } else {
            None
        }
    }

    /// Process a Klippy `print_stats` status update (full object or partial diff).
    pub fn on_print_stats_update(&self, ps_val: &Value) {
        let Some(ps_map) = ps_val.as_object() else {
            return;
        };

        let mut events_to_emit: Vec<(&'static str, HistoryJob)> = Vec::new();
        let mut queue_outcome: Option<bool> = None;

        {
            let mut guard = self.inner.lock().unwrap();
            let prev = guard.last_stats.clone();
            guard.last_stats.merge_from(ps_map);
            let cur = guard.last_stats.clone();

            // Keep in-memory progress counters fresh during an active job (ZERO disk I/O).
            let cur_display_name = Self::resolve_alias_locked(&guard, &cur.filename);
            if let Some(cur_id) = guard.current_job_id {
                if let Some(job) = guard.jobs.get_mut(&cur_id) {
                    if cur_display_name == job.filename && cur.total_duration >= job.total_duration
                    {
                        job.total_duration = cur.total_duration;
                        job.print_duration = cur.print_duration;
                        job.filament_used = cur.filament_used;
                    }
                }
            }

            let state_changed = cur.state != prev.state;
            let file_switched_mid_print = cur.state == "printing"
                && !cur.filename.is_empty()
                && guard
                    .current_job_id
                    .and_then(|id| guard.jobs.get(&id))
                    .is_some_and(|j| j.filename != cur_display_name);

            if state_changed || file_switched_mid_print {
                match cur.state.as_str() {
                    "printing" => {
                        let is_resumed = prev.state == "paused"
                            && guard.current_job_id.is_some()
                            && prev.filename == cur.filename
                            && cur.total_duration >= prev.total_duration;

                        if !is_resumed {
                            if guard.current_job_id.is_some() {
                                if let Some(fin) =
                                    self.finish_current_locked(&mut guard, "cancelled", &prev)
                                {
                                    events_to_emit.push(("finished", fin));
                                }
                            }
                            if !cur.filename.is_empty() {
                                let added = self.start_job_locked(&mut guard, &cur);
                                events_to_emit.push(("added", added));
                            }
                        }
                    }
                    "paused" => {}
                    "complete" | "completed" => {
                        if let Some(fin) =
                            self.finish_current_locked(&mut guard, "completed", &cur)
                        {
                            events_to_emit.push(("finished", fin));
                            queue_outcome = Some(true);
                        }
                    }
                    "error" => {
                        if let Some(fin) = self.finish_current_locked(&mut guard, "error", &cur) {
                            events_to_emit.push(("finished", fin));
                            queue_outcome = Some(false);
                        }
                    }
                    "cancelled" => {
                        let stats_ref = if cur.filename.is_empty() { &prev } else { &cur };
                        if let Some(fin) =
                            self.finish_current_locked(&mut guard, "cancelled", stats_ref)
                        {
                            events_to_emit.push(("finished", fin));
                            queue_outcome = Some(false);
                        }
                    }
                    "standby" => {
                        if guard.current_job_id.is_some() {
                            if let Some(fin) =
                                self.finish_current_locked(&mut guard, "cancelled", &prev)
                            {
                                events_to_emit.push(("finished", fin));
                                queue_outcome = Some(false);
                            }
                        }
                    }
                    _ => {}
                }
            }
        }

        for (action, job) in events_to_emit {
            let exists = self.check_job_file_exists(&job.filename, job.metadata_modified());
            (self.notify)(
                "notify_history_changed",
                json!({
                    "action": action,
                    "job": job.to_api_json(exists),
                }),
            );
        }

        if let Some(completed_ok) = queue_outcome {
            let maybe_q = self.job_queue.read().unwrap().clone();
            if let Some(q) = maybe_q {
                q.on_print_finished(completed_ok);
            }
        }
    }

    pub fn on_klippy_shutdown(&self) {
        self.finalize_on_event("klippy_shutdown", true);
    }

    pub fn on_klippy_disconnect(&self) {
        self.finalize_on_event("klippy_disconnect", false);
    }

    pub fn on_server_exit(&self) {
        self.finalize_on_event("server_exit", false);
    }

    fn finalize_on_event(&self, status: &str, pause_queue: bool) {
        let finished = {
            let mut guard = self.inner.lock().unwrap();
            let snap = guard.last_stats.clone();
            let res = self.finish_current_locked(&mut guard, status, &snap);
            if matches!(guard.last_stats.state.as_str(), "printing" | "paused") {
                guard.last_stats.state = "error".to_string();
            }
            res
        };
        if let Some(job) = finished {
            let exists = self.check_job_file_exists(&job.filename, job.metadata_modified());
            (self.notify)(
                "notify_history_changed",
                json!({
                    "action": "finished",
                    "job": job.to_api_json(exists),
                }),
            );
        }
        if pause_queue {
            let maybe_q = self.job_queue.read().unwrap().clone();
            if let Some(q) = maybe_q {
                let _ = q.pause();
            }
        }
    }

    fn start_job_locked(
        &self,
        guard: &mut HistoryInner,
        stats: &PrintStatsSnapshot,
    ) -> HistoryJob {
        let num_id = guard.next_job_id;
        guard.next_job_id = guard.next_job_id.saturating_add(1);
        let job_id = format!("{num_id:06X}");
        let now = unix_now_f64();

        let display_name = Self::resolve_alias_locked(guard, &stats.filename);
        let metadata = self.grab_cleaned_metadata(&display_name);
        self.stamp_metadata_job(&display_name, now, &job_id);

        let job = HistoryJob {
            job_id,
            user: guard.job_user.clone(),
            filename: display_name,
            status: "in_progress".to_string(),
            start_time: now,
            end_time: None,
            print_duration: stats.print_duration,
            total_duration: stats.total_duration,
            filament_used: stats.filament_used,
            metadata,
            auxiliary_data: json!([]),
        };

        guard.jobs.insert(num_id, job.clone());
        guard.current_job_id = Some(num_id);
        let _ = self.persist_locked(guard);
        job
    }

    fn finish_current_locked(
        &self,
        guard: &mut HistoryInner,
        status: &str,
        stats: &PrintStatsSnapshot,
    ) -> Option<HistoryJob> {
        let cur_id = guard.current_job_id.take()?;
        let now = unix_now_f64();
        let fresh_meta = {
            let existing_fname = guard.jobs.get(&cur_id)?.filename.clone();
            self.grab_cleaned_metadata(&existing_fname)
        };

        let stats_display_name = Self::resolve_alias_locked(guard, &stats.filename);
        let finished_job = {
            let job = guard.jobs.get_mut(&cur_id)?;
            if stats_display_name == job.filename && stats.total_duration >= job.total_duration {
                job.total_duration = stats.total_duration;
                job.print_duration = stats.print_duration;
                job.filament_used = stats.filament_used;
            }
            job.end_time = Some(now);
            job.status = status.to_string();
            if !fresh_meta.as_object().is_none_or(Map::is_empty) {
                job.metadata = fresh_meta;
            }
            job.clone()
        };

        self.stamp_metadata_job(
            &finished_job.filename,
            finished_job.start_time,
            &finished_job.job_id,
        );
        guard.totals.record_job(&finished_job);
        guard.job_user = "No User".to_string();
        let _ = self.persist_locked(guard);
        Some(finished_job)
    }

    fn grab_cleaned_metadata(&self, filename: &str) -> Value {
        let Some(mut meta) = self.db.get_raw("gcode_metadata", filename) else {
            return json!({});
        };
        let Some(obj) = meta.as_object_mut() else {
            return json!({});
        };
        obj.remove("print_start_time");
        obj.remove("job_id");
        obj.remove("filename");
        if let Some(thumbs) = obj.get_mut("thumbnails").and_then(Value::as_array_mut) {
            for t in thumbs {
                if let Some(t_obj) = t.as_object_mut() {
                    t_obj.remove("data");
                }
            }
        }
        meta
    }

    fn stamp_metadata_job(&self, filename: &str, start_time: f64, job_id: &str) {
        if let Some(mut meta) = self.db.get_raw("gcode_metadata", filename) {
            if let Some(obj) = meta.as_object_mut() {
                obj.insert("print_start_time".to_string(), json!(start_time));
                obj.insert("job_id".to_string(), json!(job_id));
                let _ = self.db.set_raw("gcode_metadata", filename, meta);
            }
        }
    }

    fn persist_locked(&self, guard: &HistoryInner) -> RpcResult<()> {
        let mut jobs_map = Map::with_capacity(guard.jobs.len());
        for job in guard.jobs.values() {
            jobs_map.insert(job.job_id.clone(), job.to_stored_json());
        }
        let mut ns = Map::new();
        ns.insert("next_job_id".to_string(), json!(guard.next_job_id));
        ns.insert(
            "job_totals".to_string(),
            serde_json::to_value(&guard.totals).unwrap_or_else(|_| json!({})),
        );
        ns.insert("jobs".to_string(), Value::Object(jobs_map));
        self.db.replace_namespace_raw("history", ns)
    }

    fn check_job_file_exists(&self, filename: &str, modified: Option<f64>) -> bool {
        if filename.is_empty() {
            return false;
        }
        if let Some(checker) = self.file_exists_fn.read().unwrap().as_ref() {
            return checker(filename, modified);
        }
        let path = self.data_path.join("gcodes").join(filename);
        let Ok(meta) = std::fs::metadata(&path) else {
            return false;
        };
        if !meta.is_file() {
            return false;
        }
        if let Some(expected_mtime) = modified {
            if let Ok(mtime) = meta.modified() {
                if let Ok(dur) = mtime.duration_since(std::time::UNIX_EPOCH) {
                    return (dur.as_secs_f64() - expected_mtime).abs() < 1e-3;
                }
            }
        }
        true
    }

    // --- RPC / HTTP Endpoints (`server.history.*`) ---

    /// `server.history.list` / `GET /server/history/list`
    pub fn list(&self, params: &Value) -> RpcResult<Value> {
        let limit = param_usize(params, "limit", 50)?;
        let start = param_usize(params, "start", 0)?;
        let before = param_opt_f64(params, "before")?;
        let since = param_opt_f64(params, "since")?;
        let order = params
            .get("order")
            .and_then(Value::as_str)
            .unwrap_or("desc")
            .to_ascii_uppercase();
        if order != "ASC" && order != "DESC" {
            return Err(RpcError::bad_request(format!(
                "Invalid `order` value: {order}"
            )));
        }

        let matched: Vec<HistoryJob> = {
            let guard = self.inner.lock().unwrap();
            let iter: Box<dyn Iterator<Item = &HistoryJob>> = if order == "ASC" {
                Box::new(guard.jobs.values())
            } else {
                Box::new(guard.jobs.values().rev())
            };

            let filtered = iter.filter(|job| {
                if let Some(b) = before {
                    if b >= 0.0 {
                        match job.end_time {
                            Some(et) if et < b => {}
                            _ => return false,
                        }
                    }
                }
                if let Some(s) = since {
                    if s >= 0.0 && job.start_time <= s {
                        return false;
                    }
                }
                true
            });

            if limit > 0 {
                filtered.skip(start).take(limit).cloned().collect()
            } else {
                filtered.skip(start).cloned().collect()
            }
        };

        let jobs_json: Vec<Value> = matched
            .into_iter()
            .map(|job| {
                let exists = self.check_job_file_exists(&job.filename, job.metadata_modified());
                job.to_api_json(exists)
            })
            .collect();

        Ok(json!({
            "count": jobs_json.len(),
            "jobs": jobs_json,
        }))
    }

    /// `server.history.get_job` / `GET /server/history/job`
    pub fn get_job(&self, params: &Value) -> RpcResult<Value> {
        let uid = params
            .get("uid")
            .and_then(Value::as_str)
            .ok_or_else(|| RpcError::bad_request("Missing required argument 'uid'"))?;
        let num_id = parse_hex_job_id(uid)?;
        let job = {
            let guard = self.inner.lock().unwrap();
            guard
                .jobs
                .get(&num_id)
                .cloned()
                .ok_or_else(|| RpcError::not_found(format!("Invalid job uid: {uid}")))?
        };
        let exists = self.check_job_file_exists(&job.filename, job.metadata_modified());
        Ok(json!({ "job": job.to_api_json(exists) }))
    }

    /// `server.history.delete_job` / `DELETE /server/history/job`
    pub fn delete_job(&self, params: &Value) -> RpcResult<Value> {
        let delete_all = param_bool(params, "all", false)?;
        let mut guard = self.inner.lock().unwrap();
        if delete_all {
            let active_id = guard.current_job_id;
            let to_delete: Vec<u64> = guard
                .jobs
                .keys()
                .copied()
                .filter(|id| Some(*id) != active_id)
                .collect();
            let mut deleted_hex = Vec::with_capacity(to_delete.len());
            for id in to_delete {
                if let Some(j) = guard.jobs.remove(&id) {
                    deleted_hex.push(j.job_id);
                }
            }
            self.persist_locked(&guard)?;
            return Ok(json!({ "deleted_jobs": deleted_hex }));
        }

        let uid = params
            .get("uid")
            .and_then(Value::as_str)
            .ok_or_else(|| RpcError::bad_request("Missing required argument 'uid'"))?;
        let num_id = parse_hex_job_id(uid)?;
        if Some(num_id) == guard.current_job_id {
            return Err(RpcError::bad_request("Cannot delete an in-progress job"));
        }
        let removed = guard
            .jobs
            .remove(&num_id)
            .ok_or_else(|| RpcError::not_found(format!("Invalid job uid: {uid}")))?;
        self.persist_locked(&guard)?;
        Ok(json!({ "deleted_jobs": [removed.job_id] }))
    }

    /// `server.history.totals` / `GET /server/history/totals`
    pub fn totals(&self) -> Value {
        let guard = self.inner.lock().unwrap();
        json!({
            "job_totals": guard.totals,
            "auxiliary_totals": [],
        })
    }

    /// `server.history.reset_totals` / `POST /server/history/reset_totals`
    pub fn reset_totals(&self) -> RpcResult<Value> {
        let mut guard = self.inner.lock().unwrap();
        if guard.current_job_id.is_some() {
            return Err(RpcError::bad_request(
                "Job in progress, cannot reset totals",
            ));
        }
        let last_totals = std::mem::take(&mut guard.totals);
        self.persist_locked(&guard)?;
        Ok(json!({
            "last_totals": last_totals,
            "last_auxiliary_totals": [],
        }))
    }
}

fn parse_hex_job_id(uid: &str) -> RpcResult<u64> {
    u64::from_str_radix(uid.trim(), 16)
        .map_err(|_| RpcError::not_found(format!("Invalid job uid: {uid}")))
}

// ============================================================================
// Print Job Queue (`server.job_queue.*`)
// ============================================================================

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct QueuedJob {
    pub filename: String,
    pub job_id: String,
    pub time_added: f64,
}

impl QueuedJob {
    fn to_api_json(&self, now: f64) -> Value {
        json!({
            "filename": self.filename,
            "job_id": self.job_id,
            "time_added": self.time_added,
            "time_in_queue": (now - self.time_added).max(0.0),
        })
    }
}

struct JobQueueInner {
    queued_jobs: Vec<QueuedJob>,
    queue_state: String,
    pause_requested: bool,
    automatic_transition: bool,
    next_seq: u64,
}

/// Thread-safe `server.job_queue.*` manager.
#[derive(Clone)]
pub struct JobQueueManager {
    data_path: PathBuf,
    notify: NotifyFn,
    inner: Arc<Mutex<JobQueueInner>>,
    file_exists_fn: Arc<RwLock<Option<FileExistsFn>>>,
    start_print_fn: Arc<RwLock<Option<StartPrintFn>>>,
    can_print_fn: Arc<RwLock<Option<CanPrintFn>>>,
}

impl JobQueueManager {
    pub fn new(
        data_path: impl AsRef<Path>,
        notify: NotifyFn,
        automatic_transition: bool,
    ) -> Self {
        Self {
            data_path: data_path.as_ref().to_path_buf(),
            notify,
            inner: Arc::new(Mutex::new(JobQueueInner {
                queued_jobs: Vec::new(),
                queue_state: "paused".to_string(),
                pause_requested: false,
                automatic_transition,
                next_seq: 1,
            })),
            file_exists_fn: Arc::new(RwLock::new(None)),
            start_print_fn: Arc::new(RwLock::new(None)),
            can_print_fn: Arc::new(RwLock::new(None)),
        }
    }

    pub fn set_file_exists_checker(&self, checker: FileExistsFn) {
        *self.file_exists_fn.write().unwrap() = Some(checker);
    }

    pub fn set_print_starter(&self, starter: StartPrintFn, can_print: CanPrintFn) {
        *self.start_print_fn.write().unwrap() = Some(starter);
        *self.can_print_fn.write().unwrap() = Some(can_print);
    }

    fn check_gcode_exists(&self, filename: &str) -> bool {
        if let Some(checker) = self.file_exists_fn.read().unwrap().as_ref() {
            return checker(filename, None);
        }
        self.data_path.join("gcodes").join(filename).is_file()
    }

    fn can_print_now(&self) -> bool {
        if let Some(f) = self.can_print_fn.read().unwrap().as_ref() {
            return f();
        }
        false
    }

    /// `server.job_queue.status` / `GET /server/job_queue/status`
    pub fn status(&self) -> Value {
        let guard = self.inner.lock().unwrap();
        status_payload(&guard)
    }

    /// `server.job_queue.post_job` / `POST /server/job_queue/job`
    pub fn post_job(&self, params: &Value) -> RpcResult<Value> {
        let filenames = extract_string_list(params, "filenames")?;
        if filenames.is_empty() {
            return Err(RpcError::bad_request(
                "Missing or empty argument 'filenames'",
            ));
        }
        let reset = param_bool(params, "reset", false)?;
        self.enqueue_filenames(&filenames, true, reset)
    }

    pub fn enqueue_filenames(
        &self,
        filenames: &[String],
        check_exists: bool,
        reset: bool,
    ) -> RpcResult<Value> {
        if check_exists {
            for fname in filenames {
                let clean = fname.trim_start_matches('/');
                if clean.is_empty() || !self.check_gcode_exists(clean) {
                    return Err(RpcError::not_found(format!(
                        "G-Code File {fname} does not exist"
                    )));
                }
            }
        }

        let (resp, evt) = {
            let mut guard = self.inner.lock().unwrap();
            if reset {
                guard.queued_jobs.clear();
            }
            let now = unix_now_f64();
            for fname in filenames {
                let seq = guard.next_seq;
                guard.next_seq = guard.next_seq.saturating_add(1);
                let rnd = fastrand::u32(..);
                let job_id = format!("{:08X}{:08X}", (seq & 0xffff_ffff) as u32, rnd);
                guard.queued_jobs.push(QueuedJob {
                    filename: fname.trim_start_matches('/').to_string(),
                    job_id,
                    time_added: now,
                });
            }
            if guard.automatic_transition && !guard.pause_requested && !self.can_print_now() {
                guard.queue_state = "ready".to_string();
            }
            let list = jobs_list_json(&guard, now);
            let st = guard.queue_state.clone();
            (
                json!({ "queued_jobs": list, "queue_state": st }),
                json!({
                    "action": "jobs_added",
                    "updated_queue": list,
                    "queue_state": guard.queue_state,
                }),
            )
        };

        (self.notify)("notify_job_queue_changed", evt);
        Ok(resp)
    }

    /// `server.job_queue.delete_job` / `DELETE /server/job_queue/job`
    pub fn delete_job(&self, params: &Value) -> RpcResult<Value> {
        let all = param_bool(params, "all", false)?;
        let ids = if all {
            Vec::new()
        } else {
            extract_string_list(params, "job_ids")?
        };

        let (resp, maybe_evt) = {
            let mut guard = self.inner.lock().unwrap();
            if guard.queued_jobs.is_empty() || (!all && ids.is_empty()) {
                (status_payload(&guard), None)
            } else {
                let before_len = guard.queued_jobs.len();
                if all {
                    guard.queued_jobs.clear();
                } else {
                    guard.queued_jobs.retain(|j| !ids.contains(&j.job_id));
                }
                let changed = guard.queued_jobs.len() != before_len;
                let now = unix_now_f64();
                let list = jobs_list_json(&guard, now);
                let evt = if changed {
                    Some(json!({
                        "action": "jobs_removed",
                        "updated_queue": list,
                        "queue_state": guard.queue_state,
                    }))
                } else {
                    None
                };
                (
                    json!({ "queued_jobs": list, "queue_state": guard.queue_state }),
                    evt,
                )
            }
        };

        if let Some(evt) = maybe_evt {
            (self.notify)("notify_job_queue_changed", evt);
        }
        Ok(resp)
    }

    /// `server.job_queue.pause` / `POST /server/job_queue/pause`
    pub fn pause(&self) -> Value {
        let (resp, state_changed) = {
            let mut guard = self.inner.lock().unwrap();
            guard.pause_requested = true;
            let changed = guard.queue_state != "paused";
            guard.queue_state = "paused".to_string();
            (status_payload(&guard), changed)
        };
        if state_changed {
            (self.notify)(
                "notify_job_queue_changed",
                json!({
                    "action": "state_changed",
                    "updated_queue": Value::Null,
                    "queue_state": "paused",
                }),
            );
        }
        resp
    }

    /// `server.job_queue.start` / `POST /server/job_queue/start`
    pub fn start(&self) -> RpcResult<Value> {
        let job_to_launch = {
            let mut guard = self.inner.lock().unwrap();
            guard.pause_requested = false;
            if guard.queued_jobs.is_empty() {
                guard.queue_state = "paused".to_string();
                return Ok(status_payload(&guard));
            }
            if self.can_print_now() {
                guard.queue_state = "loading".to_string();
                Some(guard.queued_jobs[0].clone())
            } else {
                let next_state = if guard.automatic_transition {
                    "ready"
                } else {
                    "paused"
                };
                let changed = guard.queue_state != next_state;
                guard.queue_state = next_state.to_string();
                let resp = status_payload(&guard);
                drop(guard);
                if changed {
                    (self.notify)(
                        "notify_job_queue_changed",
                        json!({
                            "action": "state_changed",
                            "updated_queue": Value::Null,
                            "queue_state": next_state,
                        }),
                    );
                }
                return Ok(resp);
            }
        };

        if let Some(job) = job_to_launch {
            self.pop_and_start_job(&job.job_id, &job.filename);
        }
        Ok(self.status())
    }

    /// `server.job_queue.jump` / `POST /server/job_queue/jump`
    pub fn jump(&self, params: &Value) -> RpcResult<Value> {
        let job_id = params
            .get("job_id")
            .and_then(Value::as_str)
            .ok_or_else(|| RpcError::bad_request("Missing required argument 'job_id'"))?;
        let mut guard = self.inner.lock().unwrap();
        let pos = guard
            .queued_jobs
            .iter()
            .position(|j| j.job_id == job_id)
            .ok_or_else(|| RpcError::not_found(format!("Invalid job id: {job_id}")))?;
        if pos > 0 {
            let item = guard.queued_jobs.remove(pos);
            guard.queued_jobs.insert(0, item);
        }
        Ok(status_payload(&guard))
    }

    fn on_print_finished(&self, completed_ok: bool) {
        if !completed_ok {
            let changed = {
                let mut guard = self.inner.lock().unwrap();
                if !guard.queued_jobs.is_empty() && guard.queue_state != "paused" {
                    guard.queue_state = "paused".to_string();
                    true
                } else {
                    false
                }
            };
            if changed {
                (self.notify)(
                    "notify_job_queue_changed",
                    json!({
                        "action": "state_changed",
                        "updated_queue": Value::Null,
                        "queue_state": "paused",
                    }),
                );
            }
            return;
        }

        let next_job = {
            let mut guard = self.inner.lock().unwrap();
            if guard.automatic_transition
                && guard.queue_state == "ready"
                && !guard.queued_jobs.is_empty()
            {
                guard.queue_state = "loading".to_string();
                Some(guard.queued_jobs[0].clone())
            } else {
                None
            }
        };
        if let Some(job) = next_job {
            self.pop_and_start_job(&job.job_id, &job.filename);
        }
    }

    fn pop_and_start_job(&self, job_id: &str, filename: &str) {
        let starter = self.start_print_fn.read().unwrap().clone();
        let started_ok = match starter {
            Some(f) => f(filename).is_ok(),
            None => false,
        };

        let evt = {
            let mut guard = self.inner.lock().unwrap();
            if started_ok {
                guard.queued_jobs.retain(|j| j.job_id != job_id);
                let keep_ready = !guard.queued_jobs.is_empty() && guard.automatic_transition;
                guard.queue_state = if keep_ready { "ready" } else { "paused" }.to_string();
                let list = jobs_list_json(&guard, unix_now_f64());
                json!({
                    "action": "job_loaded",
                    "updated_queue": list,
                    "queue_state": guard.queue_state,
                })
            } else {
                guard.queue_state = "paused".to_string();
                json!({
                    "action": "state_changed",
                    "updated_queue": Value::Null,
                    "queue_state": "paused",
                })
            }
        };
        (self.notify)("notify_job_queue_changed", evt);
    }
}

fn jobs_list_json(guard: &JobQueueInner, now: f64) -> Vec<Value> {
    guard
        .queued_jobs
        .iter()
        .map(|j| j.to_api_json(now))
        .collect()
}

fn status_payload(guard: &JobQueueInner) -> Value {
    let now = unix_now_f64();
    json!({
        "queued_jobs": jobs_list_json(guard, now),
        "queue_state": guard.queue_state,
    })
}

fn param_usize(params: &Value, key: &str, default: usize) -> RpcResult<usize> {
    let Some(v) = params.get(key) else {
        return Ok(default);
    };
    match v {
        Value::Null => Ok(default),
        Value::Number(n) => n
            .as_u64()
            .and_then(|u| usize::try_from(u).ok())
            .ok_or_else(|| RpcError::bad_request(format!("Invalid integer for '{key}'"))),
        Value::String(s) => s
            .trim()
            .parse::<usize>()
            .map_err(|_| RpcError::bad_request(format!("Invalid integer for '{key}': {s}"))),
        _ => Err(RpcError::bad_request(format!("Invalid type for '{key}'"))),
    }
}

fn param_opt_f64(params: &Value, key: &str) -> RpcResult<Option<f64>> {
    let Some(v) = params.get(key) else {
        return Ok(None);
    };
    match v {
        Value::Null => Ok(None),
        Value::Number(n) => n
            .as_f64()
            .map(Some)
            .ok_or_else(|| RpcError::bad_request(format!("Invalid float for '{key}'"))),
        Value::String(s) => s
            .trim()
            .parse::<f64>()
            .map(Some)
            .map_err(|_| RpcError::bad_request(format!("Invalid float for '{key}': {s}"))),
        _ => Err(RpcError::bad_request(format!("Invalid type for '{key}'"))),
    }
}

fn param_bool(params: &Value, key: &str, default: bool) -> RpcResult<bool> {
    let Some(v) = params.get(key) else {
        return Ok(default);
    };
    match v {
        Value::Null => Ok(default),
        Value::Bool(b) => Ok(*b),
        Value::String(s) => match s.trim().to_ascii_lowercase().as_str() {
            "true" | "1" | "yes" => Ok(true),
            "false" | "0" | "no" => Ok(false),
            _ => Err(RpcError::bad_request(format!(
                "Invalid boolean for '{key}': {s}"
            ))),
        },
        _ => Err(RpcError::bad_request(format!("Invalid boolean for '{key}'"))),
    }
}

fn extract_string_list(params: &Value, key: &str) -> RpcResult<Vec<String>> {
    let Some(v) = params.get(key) else {
        return Ok(Vec::new());
    };
    match v {
        Value::Null => Ok(Vec::new()),
        Value::String(s) => Ok(s
            .split(',')
            .map(str::trim)
            .filter(|p| !p.is_empty())
            .map(ToString::to_string)
            .collect()),
        Value::Array(arr) => {
            let mut out = Vec::with_capacity(arr.len());
            for item in arr {
                let s = item.as_str().ok_or_else(|| {
                    RpcError::bad_request(format!("'{key}' array must contain strings"))
                })?;
                if !s.trim().is_empty() {
                    out.push(s.trim().to_string());
                }
            }
            Ok(out)
        }
        _ => Err(RpcError::bad_request(format!("Invalid list for '{key}'"))),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    fn temp_dir(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "k2raker-hist-test-{tag}-{}-{:016x}",
            std::process::id(),
            fastrand::u64(..)
        ));
        fs::create_dir_all(dir.join("gcodes")).unwrap();
        dir
    }

    #[test]
    fn history_lifecycle_pause_resume_totals_and_restart_interrupted() {
        let dir = temp_dir("lifecycle");
        fs::write(dir.join("gcodes/cube.gcode"), b"G28\nG1 X10\n").unwrap();
        fs::write(dir.join("gcodes/part2.gcode"), b"G28\n").unwrap();

        let db = Database::open(&dir).unwrap();
        db.set_raw(
            "gcode_metadata",
            "cube.gcode",
            json!({
                "size": 11,
                "slicer": "OrcaSlicer",
                "estimated_time": 600.0,
            }),
        )
        .unwrap();

        let events: Arc<Mutex<Vec<(String, Value)>>> = Arc::new(Mutex::new(Vec::new()));
        let ev_clone = Arc::clone(&events);
        let notify: NotifyFn = Arc::new(move |method, payload| {
            ev_clone.lock().unwrap().push((method.to_string(), payload));
        });

        let hist = HistoryManager::new(&dir, db.clone(), notify);

        // Start printing `cube.gcode` -> job `000001` added
        hist.set_next_job_user("_TRUSTED_USER_");
        hist.on_print_stats_update(&json!({
            "state": "printing",
            "filename": "cube.gcode",
            "total_duration": 1.0,
            "print_duration": 0.5,
            "filament_used": 2.0,
        }));
        assert_eq!(
            hist.active_printing_filename().as_deref(),
            Some("cube.gcode")
        );

        // Metadata stamped with `job_id: "000001"`
        let stamped = db.get_raw("gcode_metadata", "cube.gcode").unwrap();
        assert_eq!(stamped["job_id"], "000001");
        assert!(stamped["print_start_time"].as_f64().is_some());

        // Pause -> Resume MUST NOT allocate a second job ID!
        hist.on_print_stats_update(&json!({
            "state": "paused",
            "total_duration": 50.0,
            "print_duration": 45.0,
            "filament_used": 120.0,
        }));
        hist.on_print_stats_update(&json!({
            "state": "printing",
            "total_duration": 55.0,
            "print_duration": 46.0,
            "filament_used": 125.0,
        }));

        // Finish print (`"complete"` -> `"completed"`)
        hist.on_print_stats_update(&json!({
            "state": "complete",
            "total_duration": 300.0,
            "print_duration": 280.0,
            "filament_used": 1500.0,
        }));
        assert!(hist.active_printing_filename().is_none());

        let totals = hist.totals();
        assert_eq!(totals["job_totals"]["total_jobs"], 1);
        assert_eq!(totals["job_totals"]["total_time"], 300.0);
        assert_eq!(totals["job_totals"]["total_print_time"], 280.0);
        assert_eq!(totals["job_totals"]["total_filament_used"], 1500.0);
        assert_eq!(totals["job_totals"]["longest_job"], 300.0);
        assert_eq!(totals["job_totals"]["longest_print"], 280.0);

        let job1 = hist.get_job(&json!({"uid": "000001"})).unwrap();
        assert_eq!(job1["job"]["status"], "completed");
        assert_eq!(job1["job"]["exists"], true);
        assert_eq!(job1["job"]["metadata"]["slicer"], "OrcaSlicer");

        // Start a second print (`000002`) and simulate server restart while `in_progress`!
        hist.on_print_stats_update(&json!({
            "state": "printing",
            "filename": "part2.gcode",
            "total_duration": 10.0,
            "print_duration": 8.0,
            "filament_used": 25.0,
        }));

        // Reopen HistoryManager from persisted DB -> `000002` must become `"interrupted"`!
        let hist_restarted = HistoryManager::new(&dir, db.clone(), crate::noop_notify());
        let job2 = hist_restarted.get_job(&json!({"uid": "000002"})).unwrap();
        assert_eq!(job2["job"]["status"], "interrupted");

        let listing = hist_restarted.list(&json!({"limit": 10, "order": "desc"})).unwrap();
        assert_eq!(listing["count"], 2);
        assert_eq!(listing["jobs"][0]["job_id"], "000002");
        assert_eq!(listing["jobs"][1]["job_id"], "000001");

        // Reset totals & delete job
        let reset_res = hist_restarted.reset_totals().unwrap();
        assert_eq!(reset_res["last_totals"]["total_jobs"], 1);
        assert_eq!(hist_restarted.totals()["job_totals"]["total_jobs"], 0);

        let del_res = hist_restarted.delete_job(&json!({"uid": "000001"})).unwrap();
        assert_eq!(del_res["deleted_jobs"], json!(["000001"]));
        assert!(hist_restarted.get_job(&json!({"uid": "000001"})).is_err());

        let evs = events.lock().unwrap();
        assert_eq!(evs[0].0, "notify_history_changed");
        assert_eq!(evs[0].1["action"], "added");
        assert_eq!(evs[1].1["action"], "finished");
        assert_eq!(evs[2].1["action"], "added");

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn job_queue_post_jump_start_pause_delete() {
        let dir = temp_dir("queue");
        fs::write(dir.join("gcodes/a.gcode"), b"G28\n").unwrap();
        fs::write(dir.join("gcodes/b.gcode"), b"G28\n").unwrap();

        let q = JobQueueManager::new(&dir, crate::noop_notify(), true);
        let started: Arc<Mutex<Vec<String>>> = Arc::new(Mutex::new(Vec::new()));
        let s_clone = Arc::clone(&started);
        q.set_print_starter(
            Arc::new(move |fname| {
                s_clone.lock().unwrap().push(fname.to_string());
                Ok(())
            }),
            Arc::new(|| true),
        );

        assert!(q
            .post_job(&json!({"filenames": ["missing.gcode"]}))
            .is_err());

        let res = q
            .post_job(&json!({"filenames": ["a.gcode", "b.gcode"]}))
            .unwrap();
        let jobs = res["queued_jobs"].as_array().unwrap();
        assert_eq!(jobs.len(), 2);
        let id_b = jobs[1]["job_id"].as_str().unwrap().to_string();

        // Jump `b.gcode` to front
        let jumped = q.jump(&json!({"job_id": id_b})).unwrap();
        assert_eq!(jumped["queued_jobs"][0]["filename"], "b.gcode");

        // Start queue -> pops and launches `b.gcode`!
        let after_start = q.start().unwrap();
        assert_eq!(started.lock().unwrap().as_slice(), &["b.gcode"]);
        assert_eq!(after_start["queued_jobs"].as_array().unwrap().len(), 1);
        assert_eq!(after_start["queued_jobs"][0]["filename"], "a.gcode");

        let paused = q.pause();
        assert_eq!(paused["queue_state"], "paused");

        let cleared = q.delete_job(&json!({"all": true})).unwrap();
        assert_eq!(cleared["queued_jobs"].as_array().unwrap().len(), 0);

        let _ = fs::remove_dir_all(&dir);
    }
}
