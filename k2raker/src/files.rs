//! Rooted `file_manager` (`server.files.*`, `/server/logs/rollover`, streaming upload sink,
//! `Range` download resolver, `k2gcode::metadata` cache, and Linux `inotify` directory watcher).

use std::collections::BTreeMap;
use std::ffi::CString;
use std::fs::{self, File, Metadata, OpenOptions};
use std::io::{self, BufWriter, Write};
use std::os::fd::{AsRawFd, RawFd};
use std::os::unix::ffi::OsStrExt;
use std::os::unix::fs::MetadataExt;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, RwLock};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, UNIX_EPOCH};

use rustc_hash::{FxHashMap, FxHashSet};
use serde_json::{json, Map, Value};

use crate::database::Database;
use crate::history::{FileExistsFn, HistoryManager};
use crate::{NotifyFn, RpcError, RpcResult, StopPipe};

pub const VALID_GCODE_EXTS: &[&str] = &["gcode", "g", "gco", "ufp", "nc"];
const PREPROCESSABLE_GCODE_EXTS: &[&str] = &["gcode", "g", "gco"];
const SUPPRESS_INOTIFY_WINDOW: Duration = Duration::from_millis(1500);

/// Returns the relative G-code path currently printing or paused (if any).
pub type ActivePrintFn = Arc<dyn Fn() -> Option<String> + Send + Sync>;

#[derive(Debug, Clone, Copy)]
pub struct FileManagerOptions {
    pub enable_object_processing: bool,
    pub queue_gcode_uploads: bool,
    pub enable_config_write_access: bool,
    pub enable_inotify: bool,
}

impl Default for FileManagerOptions {
    fn default() -> Self {
        Self {
            enable_object_processing: true,
            queue_gcode_uploads: false,
            enable_config_write_access: true,
            enable_inotify: true,
        }
    }
}

#[derive(Debug, Clone)]
struct RootEntry {
    name: String,
    link_path: PathBuf,
    fallback_canonical: PathBuf,
    writable: bool,
}

impl RootEntry {
    fn current_canonical(&self) -> PathBuf {
        fs::canonicalize(&self.link_path).unwrap_or_else(|_| self.fallback_canonical.clone())
    }

    fn perms_str(&self) -> &'static str {
        if self.writable {
            "rw"
        } else {
            "r"
        }
    }
}

/// Verified on-disk file information returned to `@http`'s streaming `Range` download handler.
#[derive(Debug, Clone)]
pub struct ResolvedDownload {
    pub root: String,
    pub relative_path: String,
    pub full_path: PathBuf,
    pub size: u64,
    pub modified: f64,
    pub content_type: &'static str,
    pub etag: String,
}

/// Result of `FileManager::finish_upload`, allowing `@http` to trigger `klippy.print_start`
/// or `job_queue.enqueue_filenames` when `print=true` was requested.
#[derive(Debug, Clone)]
pub struct UploadOutcome {
    pub root: String,
    pub relative_path: String,
    pub full_path: PathBuf,
    pub is_gcode: bool,
    pub item: Value,
    pub can_start_print: bool,
    pub queue_gcode_uploads: bool,
}

impl UploadOutcome {
    /// Build Moonraker's upload response JSON (`POST /server/files/upload` & `POST /api/files/local`).
    pub fn into_response_json(self, print_started: bool, print_queued: bool) -> Value {
        if self.root == "gcodes" && self.is_gcode {
            json!({
                "item": self.item,
                "print_started": print_started,
                "print_queued": print_queued,
                "action": "create_file",
            })
        } else {
            json!({
                "item": self.item,
                "action": "create_file",
            })
        }
    }
}

/// Constant-memory streaming upload sink writing chunks directly to a `.k2upload.tmp` file
/// in the target directory while computing a rolling FIPS 180-4 SHA-256 digest.
pub struct UploadSession {
    root: String,
    relative_path: String,
    dest_path: PathBuf,
    tmp_path: PathBuf,
    writer: Option<BufWriter<File>>,
    hasher: Sha256Hasher,
    bytes_written: u64,
    committed: bool,
}

impl UploadSession {
    pub fn write_chunk(&mut self, chunk: &[u8]) -> io::Result<()> {
        let w = self
            .writer
            .as_mut()
            .ok_or_else(|| io::Error::other("upload session already closed"))?;
        w.write_all(chunk)?;
        self.hasher.update(chunk);
        self.bytes_written = self.bytes_written.saturating_add(chunk.len() as u64);
        Ok(())
    }

    pub fn bytes_written(&self) -> u64 {
        self.bytes_written
    }

    pub fn root(&self) -> &str {
        &self.root
    }

    pub fn relative_path(&self) -> &str {
        &self.relative_path
    }

    pub fn abort(mut self) {
        self.writer.take();
        let _ = fs::remove_file(&self.tmp_path);
        self.committed = true;
    }
}

impl Drop for UploadSession {
    fn drop(&mut self) {
        self.writer.take();
        if !self.committed {
            let _ = fs::remove_file(&self.tmp_path);
        }
    }
}

struct InotifyWatcherHandle {
    stop_pipe: Arc<StopPipe>,
    join_handle: Mutex<Option<JoinHandle<()>>>,
}

impl Drop for InotifyWatcherHandle {
    fn drop(&mut self) {
        self.stop_pipe.trigger();
        if let Some(jh) = self.join_handle.lock().unwrap().take() {
            let _ = jh.join();
        }
    }
}

struct FileManagerCore {
    data_path: PathBuf,
    db: Database,
    notify: NotifyFn,
    opts: FileManagerOptions,
    /// Ordered list of registered roots matching Moonraker's registration order.
    roots: RwLock<Vec<RootEntry>>,
    reserved_dirs: Vec<PathBuf>,
    active_print_fn: RwLock<Option<ActivePrintFn>>,
    /// Short-lived suppression map `canonical_or_dest_path -> expiry` to prevent duplicate
    /// `notify_filelist_changed` events when `FileManager` itself mutates a watched directory.
    suppressed_paths: Mutex<FxHashMap<PathBuf, Instant>>,
}

/// Thread-safe `FileManager` owning rooted file operations, `k2gcode` metadata caching,
/// streaming uploads, and Linux `inotify` watching.
#[derive(Clone)]
pub struct FileManager {
    core: Arc<FileManagerCore>,
    watcher: Arc<Mutex<Option<Arc<InotifyWatcherHandle>>>>,
}

impl FileManager {
    pub fn new_default(
        data_path: impl AsRef<Path>,
        db: Database,
        notify: NotifyFn,
    ) -> io::Result<Self> {
        Self::new(data_path, db, notify, FileManagerOptions::default())
    }

    pub fn new(
        data_path: impl AsRef<Path>,
        db: Database,
        notify: NotifyFn,
        opts: FileManagerOptions,
    ) -> io::Result<Self> {
        let data_path = data_path.as_ref().to_path_buf();
        fs::create_dir_all(&data_path)?;

        let mut reserved_dirs = Vec::new();
        for sub in ["database", "certs", "systemd", "backup"] {
            let p = data_path.join(sub);
            reserved_dirs.push(fs::canonicalize(&p).unwrap_or(p));
        }

        let core = Arc::new(FileManagerCore {
            data_path: data_path.clone(),
            db,
            notify,
            opts,
            roots: RwLock::new(Vec::new()),
            reserved_dirs,
            active_print_fn: RwLock::new(None),
            suppressed_paths: Mutex::new(FxHashMap::default()),
        });

        let fm = Self {
            core,
            watcher: Arc::new(Mutex::new(None)),
        };

        // Register Moonraker data roots (`config`, `logs`, `gcodes`, plus optional K2OS `config_examples` & `docs`).
        fm.ensure_and_register_data_root("config", opts.enable_config_write_access)?;
        fm.ensure_and_register_data_root("logs", false)?;
        fm.ensure_and_register_data_root("gcodes", true)?;

        let opt_cfg_examples = Path::new("/opt/k2-openklipper/config");
        if opt_cfg_examples.is_dir() {
            let _ = fm.register_root("config_examples", opt_cfg_examples, false);
        }
        let opt_docs = Path::new("/opt/k2-openklipper/docs");
        if opt_docs.is_dir() {
            let _ = fm.register_root("docs", opt_docs, false);
        }

        fm.prune_stale_metadata();

        if opts.enable_inotify {
            fm.start_inotify_watcher();
        }

        Ok(fm)
    }

    fn ensure_and_register_data_root(&self, name: &str, writable: bool) -> io::Result<()> {
        let link_path = self.core.data_path.join(name);
        // Check `fs::metadata` (follows symlinks): if broken symlink or absent, create target/dir safely.
        if fs::metadata(&link_path).is_err() {
            if let Ok(target) = fs::read_link(&link_path) {
                let resolved_target = if target.is_absolute() {
                    target
                } else {
                    self.core.data_path.join(target)
                };
                let _ = fs::create_dir_all(&resolved_target);
            } else {
                fs::create_dir_all(&link_path)?;
            }
        }
        self.register_root(name, &link_path, writable)?;
        Ok(())
    }

    pub fn register_root(&self, name: &str, path: &Path, writable: bool) -> io::Result<bool> {
        if !path.is_dir() {
            return Ok(false);
        }
        let canonical = fs::canonicalize(path)?;
        if canonical == Path::new("/") {
            return Ok(false);
        }
        let mut guard = self.core.roots.write().unwrap();
        let entry = RootEntry {
            name: name.to_string(),
            link_path: path.to_path_buf(),
            fallback_canonical: canonical,
            writable,
        };
        if let Some(existing) = guard.iter_mut().find(|r| r.name == name) {
            *existing = entry;
        } else {
            guard.push(entry);
        }
        Ok(true)
    }

    pub fn stop(&self) {
        if let Some(w) = self.watcher.lock().unwrap().take() {
            w.stop_pipe.trigger();
            if let Some(jh) = w.join_handle.lock().unwrap().take() {
                let _ = jh.join();
            }
        }
    }

    pub fn set_active_print_provider(&self, provider: ActivePrintFn) {
        *self.core.active_print_fn.write().unwrap() = Some(provider);
    }

    /// Bi-directionally wire `FileManager` and `HistoryManager` (active-print delete/overwrite block
    /// + history `exists` check).
    pub fn attach_history(&self, history: &HistoryManager) {
        let h = history.clone();
        self.set_active_print_provider(Arc::new(move || h.active_printing_filename()));
        history.set_file_exists_checker(self.make_file_exists_fn());
    }

    pub fn make_file_exists_fn(&self) -> FileExistsFn {
        let fm = self.clone();
        Arc::new(move |filename: &str, modified: Option<f64>| {
            fm.check_file_exists("gcodes", filename, modified)
        })
    }

    pub fn registered_directories(&self) -> Vec<String> {
        self.core
            .roots
            .read()
            .unwrap()
            .iter()
            .map(|r| r.name.clone())
            .collect()
    }

    pub fn root_canonical(&self, name: &str) -> Option<PathBuf> {
        self.core.find_root(name).map(|r| r.current_canonical())
    }

    pub fn check_file_exists(&self, root: &str, filename: &str, modified: Option<f64>) -> bool {
        let Ok((_, full_path, _)) = self.core.resolve_path(root, filename, false) else {
            return false;
        };
        let Ok(meta) = fs::metadata(&full_path) else {
            return false;
        };
        if !meta.is_file() {
            return false;
        }
        if let Some(exp_mod) = modified {
            let actual_mod = metadata_mtime_f64(&meta);
            return (actual_mod - exp_mod).abs() < 1e-2;
        }
        true
    }

    fn prune_stale_metadata(&self) {
        let Some(gcodes_entry) = self.core.find_root("gcodes") else {
            return;
        };
        let gcodes_base = gcodes_entry.current_canonical();
        // Match Moonraker `file_manager.py:162`: avoid wiping metadata cache if gcodes dir is empty
        // (e.g. USB drive temporarily unmounted).
        let has_any_entry = fs::read_dir(&gcodes_base)
            .ok()
            .and_then(|mut rd| rd.next())
            .is_some();
        if !has_any_entry {
            return;
        }

        let current_meta = self.core.db.get_protected_namespace("gcode_metadata");
        if current_meta.is_empty() {
            return;
        }
        let mut pruned = current_meta.clone();
        pruned.retain(|rel_key, _| {
            self.core
                .resolve_path("gcodes", rel_key, false)
                .is_ok_and(|(_, p, _)| p.is_file())
        });
        if pruned.len() != current_meta.len() {
            let _ = self.core.db.replace_namespace_raw("gcode_metadata", pruned);
        }
    }

    // --- Moonraker API 1.4.0 File Endpoints ---

    /// `server.files.roots` / `GET /server/files/roots` -> bare JSON array.
    pub fn list_roots(&self) -> Value {
        let guard = self.core.roots.read().unwrap();
        let arr: Vec<Value> = guard
            .iter()
            .map(|r| {
                json!({
                    "name": r.name,
                    "path": r.current_canonical().to_string_lossy(),
                    "permissions": r.perms_str(),
                })
            })
            .collect();
        Value::Array(arr)
    }

    /// `server.files.list` / `GET /server/files/list` -> bare JSON array.
    pub fn list_files(&self, params: &Value) -> RpcResult<Value> {
        let root_name = params
            .get("root")
            .and_then(Value::as_str)
            .unwrap_or("gcodes");
        let entry = self
            .core
            .find_root(root_name)
            .ok_or_else(|| RpcError::bad_request(format!("Invalid root path ({root_name})")))?;
        let root_base = entry.current_canonical();
        if !root_base.is_dir() {
            return Err(RpcError::not_found(format!(
                "Failed to build file list, invalid path: {root_name}"
            )));
        }

        let mut visited_dirs: FxHashSet<(u64, u64)> = FxHashSet::default();
        if let Ok(st) = fs::metadata(&root_base) {
            visited_dirs.insert((st.dev(), st.ino()));
        }

        let mut collected: Vec<(String, String, Value)> = Vec::new();
        self.core.walk_files_recursive(
            &entry,
            &root_base,
            "",
            &mut visited_dirs,
            &mut collected,
        );

        collected.sort_by(|a, b| a.0.cmp(&b.0));
        let out: Vec<Value> = collected.into_iter().map(|(_, _, v)| v).collect();
        Ok(Value::Array(out))
    }

    /// `server.files.get_directory` / `GET /server/files/directory`
    pub fn get_directory(&self, params: &Value) -> RpcResult<Value> {
        let req_path = params
            .get("path")
            .and_then(Value::as_str)
            .unwrap_or("gcodes");
        let extended = param_bool(params, "extended", false)?;
        let (root_entry, dir_path, rel_dir) = self.core.parse_and_resolve_request_path(req_path, false)?;
        if !dir_path.is_dir() {
            return Err(RpcError::not_found(format!(
                "Directory does not exist ({req_path})"
            )));
        }
        self.core.check_not_reserved(&dir_path, false)?;

        let mut dirs_vec: Vec<Value> = Vec::new();
        let mut files_vec: Vec<Value> = Vec::new();

        let rd = fs::read_dir(&dir_path)?;
        let mut entries: Vec<(String, PathBuf)> = Vec::new();
        for item in rd.flatten() {
            if let Some(name) = item.file_name().to_str() {
                if is_internal_temp_filename(name) {
                    continue;
                }
                entries.push((name.to_string(), item.path()));
            }
        }
        entries.sort_by(|a, b| a.0.to_ascii_lowercase().cmp(&b.0.to_ascii_lowercase()));

        for (fname, full_path) in entries {
            let Ok(meta) = fs::metadata(&full_path) else {
                continue;
            };
            let perms = self.core.item_permissions(&root_entry, &full_path);
            let modified = metadata_mtime_f64(&meta);
            let size = meta.len();

            if meta.is_dir() {
                dirs_vec.push(json!({
                    "modified": modified,
                    "size": size,
                    "permissions": perms,
                    "dirname": fname,
                }));
            } else if meta.is_file() {
                let mut fobj = Map::new();
                fobj.insert("modified".into(), json!(modified));
                fobj.insert("size".into(), json!(size));
                fobj.insert("permissions".into(), json!(perms));
                fobj.insert("filename".into(), json!(fname));

                if extended && root_entry.name == "gcodes" && has_valid_gcode_ext(&fname) {
                    let rel_file = if rel_dir.is_empty() {
                        fname.clone()
                    } else {
                        format!("{rel_dir}/{fname}")
                    };
                    if let Some(meta_val) =
                        self.core.get_or_extract_cached_metadata(&rel_file, &full_path, &meta, false)
                    {
                        if let Some(meta_map) = meta_val.as_object() {
                            for (mk, mv) in meta_map {
                                if mk != "filename" && mk != "permissions" {
                                    fobj.insert(mk.clone(), mv.clone());
                                }
                            }
                        }
                    }
                }
                files_vec.push(Value::Object(fobj));
            }
        }

        let disk_usage = statvfs_disk_usage(&dir_path);
        Ok(json!({
            "dirs": dirs_vec,
            "files": files_vec,
            "disk_usage": disk_usage,
            "root_info": {
                "name": root_entry.name,
                "permissions": root_entry.perms_str(),
            }
        }))
    }

    /// `server.files.post_directory` / `POST /server/files/directory`
    pub fn post_directory(&self, params: &Value) -> RpcResult<Value> {
        let req_path = params
            .get("path")
            .and_then(Value::as_str)
            .ok_or_else(|| RpcError::bad_request("Missing required argument 'path'"))?;
        let (root_entry, dir_path, rel_path) =
            self.core.parse_and_resolve_request_path(req_path, true)?;
        if !root_entry.writable {
            return Err(RpcError::method_not_allowed(format!(
                "Root '{}' is read-only",
                root_entry.name
            )));
        }
        if rel_path.is_empty() {
            return Err(RpcError::bad_request("Directory path already exists"));
        }
        self.core.check_not_reserved(&dir_path, true)?;
        self.core.suppress_inotify(&dir_path);
        fs::create_dir(&dir_path)?;

        let payload = self
            .core
            .build_changed_payload("create_dir", &root_entry, &rel_path, &dir_path, None);
        (self.core.notify)("notify_filelist_changed", payload.clone());
        Ok(payload)
    }

    /// `server.files.delete_directory` / `DELETE /server/files/directory`
    pub fn delete_directory(&self, params: &Value) -> RpcResult<Value> {
        let req_path = params
            .get("path")
            .and_then(Value::as_str)
            .ok_or_else(|| RpcError::bad_request("Missing required argument 'path'"))?;
        let force = param_bool(params, "force", false)?;
        let (root_entry, dir_path, rel_path) =
            self.core.parse_and_resolve_request_path(req_path, true)?;
        if !root_entry.writable {
            return Err(RpcError::method_not_allowed(format!(
                "Root '{}' is read-only",
                root_entry.name
            )));
        }
        if rel_path.is_empty() {
            return Err(RpcError::bad_request("Cannot delete root directory"));
        }
        if !dir_path.is_dir() {
            return Err(RpcError::not_found(format!(
                "Directory does not exist ({req_path})"
            )));
        }
        self.core.check_not_reserved(&dir_path, true)?;
        if root_entry.name == "gcodes" {
            self.core.check_not_actively_printing(&rel_path, true)?;
        }

        self.core.suppress_inotify(&dir_path);
        if force {
            fs::remove_dir_all(&dir_path)?;
        } else {
            fs::remove_dir(&dir_path)?;
        }

        if root_entry.name == "gcodes" {
            self.core.remove_directory_metadata(&rel_path);
        }

        let payload = json!({
            "action": "delete_dir",
            "item": {
                "path": rel_path,
                "root": root_entry.name,
                "modified": 0.0,
                "size": 0u64,
                "permissions": "",
            }
        });
        (self.core.notify)("notify_filelist_changed", payload.clone());
        Ok(payload)
    }

    /// `server.files.move` / `POST /server/files/move`
    pub fn move_item(&self, params: &Value) -> RpcResult<Value> {
        self.move_or_copy_impl(params, true)
    }

    /// `server.files.copy` / `POST /server/files/copy`
    pub fn copy_item(&self, params: &Value) -> RpcResult<Value> {
        self.move_or_copy_impl(params, false)
    }

    fn move_or_copy_impl(&self, params: &Value, is_move: bool) -> RpcResult<Value> {
        let source = params
            .get("source")
            .and_then(Value::as_str)
            .ok_or_else(|| RpcError::bad_request("Missing required argument 'source'"))?;
        let dest = params
            .get("dest")
            .and_then(Value::as_str)
            .ok_or_else(|| RpcError::bad_request("Missing required argument 'dest'"))?;

        let (src_root, src_path, src_rel) =
            self.core.parse_and_resolve_request_path(source, false)?;
        let (dst_root, mut dst_path, mut dst_rel) =
            self.core.parse_and_resolve_request_path(dest, true)?;

        if !dst_root.writable {
            return Err(RpcError::bad_request(format!(
                "Destination path is read-only: {}",
                dst_root.name
            )));
        }
        if is_move && !src_root.writable {
            return Err(RpcError::bad_request(format!(
                "Source path is read-only, cannot move: {}",
                src_root.name
            )));
        }
        if src_rel.is_empty() {
            return Err(RpcError::bad_request("Cannot move or copy root directory"));
        }
        if !src_path.exists() {
            return Err(RpcError::not_found(format!(
                "File {} does not exist",
                source
            )));
        }
        self.core.check_not_reserved(&src_path, false)?;

        let src_is_dir = src_path.is_dir();
        // Match Python `shutil.move` / `shutil.copy2`: if destination is an existing directory
        // (and for copy, source is a file; for move, always), place inside `dest/<src_basename>`.
        if dst_path.is_dir() && (is_move || !src_is_dir) {
            if let Some(base_name) = src_path.file_name().and_then(|n| n.to_str()) {
                dst_path = dst_path.join(base_name);
                dst_rel = if dst_rel.is_empty() {
                    base_name.to_string()
                } else {
                    format!("{dst_rel}/{base_name}")
                };
            }
        }
        self.core.check_not_reserved(&dst_path, true)?;

        if is_move && src_root.name == "gcodes" {
            self.core.check_not_actively_printing(&src_rel, src_is_dir)?;
        }
        if dst_root.name == "gcodes" && dst_path.exists() {
            self.core
                .check_not_actively_printing(&dst_rel, dst_path.is_dir())?;
        }

        let dst_existed_as_file = dst_path.is_file();
        self.core.suppress_inotify(&src_path);
        self.core.suppress_inotify(&dst_path);

        if let Some(parent) = dst_path.parent() {
            fs::create_dir_all(parent)?;
        }

        let action = if is_move {
            move_fs_entry(&src_path, &dst_path)?;
            if src_is_dir {
                "move_dir"
            } else {
                "move_file"
            }
        } else if src_is_dir {
            copy_dir_recursive(&src_path, &dst_path)?;
            "create_dir"
        } else {
            fs::copy(&src_path, &dst_path)?;
            if dst_existed_as_file {
                "modify_file"
            } else {
                "create_file"
            }
        };

        // Maintain `gcode_metadata` cache across moves and copies.
        if is_move {
            if src_root.name == "gcodes" && dst_root.name == "gcodes" {
                if src_is_dir {
                    self.core.move_directory_metadata(&src_rel, &dst_rel);
                } else {
                    self.core.move_file_metadata(&src_rel, &dst_rel, &dst_path);
                }
            } else {
                if src_root.name == "gcodes" {
                    if src_is_dir {
                        self.core.remove_directory_metadata(&src_rel);
                    } else {
                        let _ = self.core.db.delete_raw("gcode_metadata", &src_rel);
                    }
                }
                if dst_root.name == "gcodes" && !src_is_dir && has_processable_gcode_ext(&dst_rel) {
                    if let Ok(meta) = fs::metadata(&dst_path) {
                        let _ = self.core.get_or_extract_cached_metadata(
                            &dst_rel,
                            &dst_path,
                            &meta,
                            true,
                        );
                    }
                }
            }
        } else if dst_root.name == "gcodes" && !src_is_dir && has_processable_gcode_ext(&dst_rel) {
            if let Ok(meta) = fs::metadata(&dst_path) {
                let _ =
                    self.core
                        .get_or_extract_cached_metadata(&dst_rel, &dst_path, &meta, true);
            }
        }

        let src_item = if is_move {
            Some((src_root.name.as_str(), src_rel.as_str()))
        } else {
            None
        };
        let payload = self.core.build_changed_payload(
            action,
            &dst_root,
            &dst_rel,
            &dst_path,
            src_item,
        );
        (self.core.notify)("notify_filelist_changed", payload.clone());
        Ok(payload)
    }

    /// `server.files.delete_file` / `DELETE /server/files/<root>/<path..>`
    pub fn delete_file(&self, params: &Value) -> RpcResult<Value> {
        let req_path = params
            .get("path")
            .and_then(Value::as_str)
            .ok_or_else(|| RpcError::bad_request("Missing required argument 'path'"))?;
        self.delete_file_by_path(req_path)
    }

    pub fn delete_file_by_path(&self, req_path: &str) -> RpcResult<Value> {
        let (root_entry, full_path, rel_path) =
            self.core.parse_and_resolve_request_path(req_path, true)?;
        if !root_entry.writable {
            return Err(RpcError::method_not_allowed(format!(
                "Path not available for DELETE: {req_path}"
            )));
        }
        if !full_path.is_file() {
            return Err(RpcError::not_found(format!(
                "Invalid file path: {req_path}"
            )));
        }
        self.core.check_not_reserved(&full_path, true)?;
        if root_entry.name == "gcodes" {
            self.core.check_not_actively_printing(&rel_path, false)?;
        }

        self.core.suppress_inotify(&full_path);
        fs::remove_file(&full_path)?;

        if root_entry.name == "gcodes" {
            self.core.remove_file_metadata_and_thumbs(&rel_path, &full_path);
        }

        let payload = json!({
            "action": "delete_file",
            "item": {
                "path": rel_path,
                "root": root_entry.name,
                "modified": 0.0,
                "size": 0u64,
                "permissions": "",
            }
        });
        (self.core.notify)("notify_filelist_changed", payload.clone());
        Ok(payload)
    }

    /// `server.files.metadata` / `GET /server/files/metadata?filename=...`
    pub fn get_metadata(&self, params: &Value) -> RpcResult<Value> {
        let raw_fname = params
            .get("filename")
            .and_then(Value::as_str)
            .ok_or_else(|| RpcError::bad_request("Missing required argument 'filename'"))?;
        let rel_file = normalize_gcode_filename_param(raw_fname);
        if rel_file.is_empty() {
            return Err(RpcError::bad_request("Invalid empty 'filename'"));
        }

        let (_, full_path, clean_rel) = self.core.resolve_path("gcodes", &rel_file, false)?;
        let maybe_meta = if let Ok(st) = fs::metadata(&full_path) {
            if st.is_file() {
                self.core
                    .get_or_extract_cached_metadata(&clean_rel, &full_path, &st, false)
            } else {
                None
            }
        } else {
            self.core.db.get_raw("gcode_metadata", &clean_rel)
        };

        let mut meta_val = maybe_meta.ok_or_else(|| {
            RpcError::not_found(format!("Metadata not available for <{clean_rel}>"))
        })?;
        if let Some(obj) = meta_val.as_object_mut() {
            obj.insert("filename".to_string(), json!(clean_rel));
        }
        Ok(meta_val)
    }

    /// `server.files.metascan` / `POST /server/files/metascan`
    pub fn metascan(&self, params: &Value) -> RpcResult<Value> {
        let raw_fname = params
            .get("filename")
            .and_then(Value::as_str)
            .ok_or_else(|| RpcError::bad_request("Missing required argument 'filename'"))?;
        let rel_file = normalize_gcode_filename_param(raw_fname);
        let (_, full_path, clean_rel) = self.core.resolve_path("gcodes", &rel_file, false)?;
        if !full_path.is_file() {
            return Err(RpcError::not_found(format!(
                "File '{clean_rel}' does not exist"
            )));
        }
        if !has_valid_gcode_ext(&clean_rel) {
            return Err(RpcError::bad_request(format!(
                "File '{clean_rel}' is not a valid gcode file"
            )));
        }

        let st = fs::metadata(&full_path)?;
        let mut meta_val = self
            .core
            .get_or_extract_cached_metadata(&clean_rel, &full_path, &st, true)
            .ok_or_else(|| {
                RpcError::internal(format!("Failed to parse metadata for file '{clean_rel}'"))
            })?;
        if let Some(obj) = meta_val.as_object_mut() {
            obj.insert("filename".to_string(), json!(clean_rel));
        }
        Ok(meta_val)
    }

    /// `server.files.thumbnails` / `GET /server/files/thumbnails?filename=...` -> bare JSON array.
    pub fn get_thumbnails(&self, params: &Value) -> RpcResult<Value> {
        let raw_fname = params
            .get("filename")
            .and_then(Value::as_str)
            .ok_or_else(|| RpcError::bad_request("Missing required argument 'filename'"))?;
        let rel_file = normalize_gcode_filename_param(raw_fname);
        if rel_file.is_empty() {
            return Ok(json!([]));
        }

        let Ok((_, full_path, clean_rel)) = self.core.resolve_path("gcodes", &rel_file, false)
        else {
            return Ok(json!([]));
        };

        let maybe_meta = if let Ok(st) = fs::metadata(&full_path) {
            if st.is_file() {
                self.core
                    .get_or_extract_cached_metadata(&clean_rel, &full_path, &st, false)
            } else {
                None
            }
        } else {
            self.core.db.get_raw("gcode_metadata", &clean_rel)
        };

        let Some(meta_val) = maybe_meta else {
            return Ok(json!([]));
        };
        let Some(thumbs) = meta_val.get("thumbnails").and_then(Value::as_array) else {
            return Ok(json!([]));
        };

        let parent_prefix = match clean_rel.rsplit_once('/') {
            Some((dir, _)) if !dir.is_empty() => Some(dir),
            _ => None,
        };

        let mut out = Vec::with_capacity(thumbs.len());
        for t in thumbs {
            let Some(mut tobj) = t.as_object().cloned() else {
                continue;
            };
            if let Some(rel_thumb) = tobj
                .remove("relative_path")
                .and_then(|v| v.as_str().map(ToString::to_string))
            {
                let thumb_path = match parent_prefix {
                    Some(dir) => format!("{dir}/{}", rel_thumb.trim_start_matches('/')),
                    None => rel_thumb,
                };
                tobj.insert("thumbnail_path".to_string(), Value::String(thumb_path));
            }
            out.push(Value::Object(tobj));
        }
        Ok(Value::Array(out))
    }

    /// `server.logs.rollover` / `POST /server/logs/rollover`
    pub fn rollover_logs(&self, params: &Value) -> RpcResult<Value> {
        let app = params.get("application").and_then(Value::as_str);
        let targets: Vec<&str> = match app {
            None => vec!["moonraker", "klipper"],
            Some("moonraker") => vec!["moonraker"],
            Some("klipper") => vec!["klipper"],
            Some(other) => {
                return Err(RpcError::bad_request(format!(
                    "Unknown application {other}"
                )));
            }
        };

        let Some(logs_root) = self.core.find_root("logs") else {
            return Ok(json!({
                "rolled_over": [],
                "failed": { "moonraker": "Logs directory not registered" },
            }));
        };
        let logs_dir = logs_root.current_canonical();
        let is_printing = self
            .core
            .active_print_fn
            .read()
            .unwrap()
            .as_ref()
            .and_then(|f| f())
            .is_some();

        let mut rolled_over: Vec<&str> = Vec::new();
        let mut failed = Map::new();

        for target in targets {
            if target == "klipper" && is_printing {
                failed.insert(
                    "klipper".to_string(),
                    json!("Cannot rollover log while printing"),
                );
                continue;
            }
            let log_name = if target == "moonraker" {
                "moonraker.log"
            } else {
                "klippy.log"
            };
            let log_path = logs_dir.join(log_name);
            if !log_path.is_file() {
                if target == "moonraker" {
                    // Create empty moonraker.log if not yet written.
                    match OpenOptions::new()
                        .create(true)
                        .write(true)
                        .truncate(true)
                        .open(&log_path)
                    {
                        Ok(_) => rolled_over.push(target),
                        Err(e) => {
                            failed.insert(target.to_string(), json!(e.to_string()));
                        }
                    }
                } else {
                    failed.insert(
                        target.to_string(),
                        json!(format!(
                            "No file at {} exists, cannot perform rollover",
                            log_path.display()
                        )),
                    );
                }
                continue;
            }

            let rotated_path = logs_dir.join(format!("{log_name}.1"));
            match fs::copy(&log_path, &rotated_path)
                .and_then(|_| OpenOptions::new().write(true).truncate(true).open(&log_path))
            {
                Ok(_) => rolled_over.push(target),
                Err(e) => {
                    failed.insert(target.to_string(), json!(e.to_string()));
                }
            }
        }

        Ok(json!({
            "rolled_over": rolled_over,
            "failed": failed,
        }))
    }

    /// Safe path resolver for `@http`'s `GET` / `HEAD` `/server/files/<root>/<rel_path>`
    /// streaming `Range` file sender (including top-level `klippy.log` / `moonraker.log` aliases).
    pub fn resolve_download_path(&self, root: &str, rel_path: &str) -> RpcResult<ResolvedDownload> {
        let (eff_root, eff_rel) = if rel_path.is_empty()
            && matches!(root, "klippy.log" | "moonraker.log")
        {
            ("logs", root)
        } else {
            (root, rel_path)
        };

        let (root_entry, full_path, clean_rel) =
            self.core.resolve_path(eff_root, eff_rel, false)?;
        if clean_rel.is_empty() {
            return Err(RpcError::not_found("Cannot download root directory"));
        }
        self.core.check_not_reserved(&full_path, false)?;
        let meta = fs::metadata(&full_path).map_err(|_| {
            RpcError::not_found(format!("File not found: {eff_root}/{clean_rel}"))
        })?;
        if !meta.is_file() {
            return Err(RpcError::not_found(format!(
                "Not a regular file: {eff_root}/{clean_rel}"
            )));
        }
        let size = meta.len();
        let modified = metadata_mtime_f64(&meta);
        let mtime_ns = (modified * 1_000_000.0) as u64;
        let etag = format!("\"{size:x}-{mtime_ns:x}\"");
        let content_type = guess_content_type(&clean_rel);

        Ok(ResolvedDownload {
            root: root_entry.name,
            relative_path: clean_rel,
            full_path,
            size,
            modified,
            content_type,
            etag,
        })
    }

    // --- Constant-Memory Streaming Upload Sink ---

    pub fn begin_upload(
        &self,
        root: &str,
        dir_path: Option<&str>,
        filename: &str,
    ) -> RpcResult<UploadSession> {
        let eff_root = if root.trim().is_empty() {
            "gcodes"
        } else {
            root.trim()
        };
        let clean_fname = filename.trim().trim_start_matches('/');
        if clean_fname.is_empty() {
            return Err(RpcError::bad_request("No file name specified in upload form"));
        }
        let combined_rel = match dir_path.map(|d| d.trim().trim_matches('/')) {
            Some(d) if !d.is_empty() => format!("{d}/{clean_fname}"),
            _ => clean_fname.to_string(),
        };

        let (root_entry, dest_path, clean_rel) =
            self.core.resolve_path(eff_root, &combined_rel, true)?;
        if !root_entry.writable {
            return Err(RpcError::bad_request(format!(
                "Invalid root request: {eff_root}"
            )));
        }
        if clean_rel.is_empty() {
            return Err(RpcError::bad_request("Invalid upload destination"));
        }
        self.core.check_not_reserved(&dest_path, true)?;

        if root_entry.name == "gcodes" {
            self.core
                .check_not_actively_printing(&clean_rel, false)
                .map_err(|e| {
                    if e.http_status == 403 {
                        RpcError::forbidden("File is loaded, upload not permitted")
                    } else {
                        e
                    }
                })?;
        }

        let parent = dest_path
            .parent()
            .ok_or_else(|| RpcError::bad_request("Upload path has no parent directory"))?;
        fs::create_dir_all(parent)?;

        let pid = std::process::id();
        let nonce = fastrand::u64(..);
        let base_fname = dest_path
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("upload");
        let tmp_path = parent.join(format!(".{base_fname}.k2upload.tmp.{pid}.{nonce:016x}"));
        let file = OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&tmp_path)?;

        Ok(UploadSession {
            root: root_entry.name,
            relative_path: clean_rel,
            dest_path,
            tmp_path,
            writer: Some(BufWriter::with_capacity(64 * 1024, file)),
            hasher: Sha256Hasher::new(),
            bytes_written: 0,
            committed: false,
        })
    }

    pub fn finish_upload(
        &self,
        mut session: UploadSession,
        expected_sha256: Option<&str>,
        _start_print: bool,
    ) -> RpcResult<UploadOutcome> {
        let mut writer = session
            .writer
            .take()
            .ok_or_else(|| RpcError::internal("Upload session already closed"))?;
        writer.flush()?;
        let file = writer
            .into_inner()
            .map_err(|e| RpcError::internal(e.to_string()))?;
        file.sync_all()?;
        unsafe {
            let _ = libc::posix_fadvise(file.as_raw_fd(), 0, 0, libc::POSIX_FADV_DONTNEED);
        }
        drop(file);

        if let Some(exp) = expected_sha256.map(str::trim).filter(|s| !s.is_empty()) {
            let actual_hex = session.hasher.clone().finalize_hex();
            if !actual_hex.eq_ignore_ascii_case(exp) {
                let _ = fs::remove_file(&session.tmp_path);
                session.committed = true;
                return Err(RpcError::new(
                    422,
                    422,
                    format!("File checksum mismatch: expected {exp}, got {actual_hex}"),
                ));
            }
        }

        let can_start_print = if session.root == "gcodes" {
            self.core
                .check_not_actively_printing(&session.relative_path, false)
                .map_err(|e| {
                    if e.http_status == 403 {
                        RpcError::forbidden("File is loaded, upload not permitted")
                    } else {
                        e
                    }
                })?;
            self.core.is_printer_idle_for_start()
        } else {
            false
        };

        // If `dest_path` is an existing symlink to a file, write through to its realpath target
        // (matching Moonraker `file_manager.py:961-962`).
        let rename_target = if fs::symlink_metadata(&session.dest_path)
            .is_ok_and(|m| m.file_type().is_symlink())
        {
            fs::canonicalize(&session.dest_path).unwrap_or_else(|_| session.dest_path.clone())
        } else {
            session.dest_path.clone()
        };

        self.core.suppress_inotify(&session.dest_path);
        self.core.suppress_inotify(&rename_target);
        move_fs_entry(&session.tmp_path, &rename_target)?;
        session.committed = true;

        let is_gcode =
            session.root == "gcodes" && has_valid_gcode_ext(&session.relative_path);

        // Run `k2gcode::metadata::extract_metadata(..., enable_object_processing)` on a worker thread
        // so object preprocessing & `.thumbs/` extraction finish cleanly and cache into `gcode_metadata`.
        if session.root == "gcodes" && has_processable_gcode_ext(&session.relative_path) {
            let core_clone = Arc::clone(&self.core);
            let rel_clone = session.relative_path.clone();
            let path_clone = session.dest_path.clone();
            let enable_obj = self.core.opts.enable_object_processing;
            let gcodes_root = self
                .core
                .find_root("gcodes")
                .map(|r| r.current_canonical());

            let jh = thread::spawn(move || {
                core_clone.suppress_inotify(&path_clone);
                if let Ok(meta) = k2gcode::metadata::extract_metadata(
                    &path_clone,
                    gcodes_root.as_deref(),
                    enable_obj,
                ) {
                    if let Ok(val) = serde_json::to_value(&meta) {
                        core_clone.store_extracted_metadata(&rel_clone, val);
                    }
                }
            });
            let _ = jh.join();
        }

        // Release uploaded/preprocessed G-code pages from kernel page cache so large print
        // uploads never evict resident `k2bin` / `helix-screen` pages or push into `zram0`.
        if let Ok(f) = File::open(&session.dest_path) {
            let _ = f.sync_all();
            unsafe {
                let _ = libc::posix_fadvise(f.as_raw_fd(), 0, 0, libc::POSIX_FADV_DONTNEED);
            }
        }

        let root_entry = self
            .core
            .find_root(&session.root)
            .ok_or_else(|| RpcError::internal("Upload root disappeared"))?;
        let final_meta = fs::metadata(&session.dest_path)?;
        let item = json!({
            "path": session.relative_path,
            "root": session.root,
            "modified": metadata_mtime_f64(&final_meta),
            "size": final_meta.len(),
            "permissions": self.core.item_permissions(&root_entry, &session.dest_path),
        });

        let notify_payload = json!({
            "action": "create_file",
            "item": item,
        });
        (self.core.notify)("notify_filelist_changed", notify_payload);

        Ok(UploadOutcome {
            root: session.root.clone(),
            relative_path: session.relative_path.clone(),
            full_path: session.dest_path.clone(),
            is_gcode,
            item,
            can_start_print,
            queue_gcode_uploads: self.core.opts.queue_gcode_uploads,
        })
    }

    // --- Linux `inotify` Background Watcher ---

    fn start_inotify_watcher(&self) {
        let ifd = unsafe { libc::inotify_init1(libc::IN_NONBLOCK | libc::IN_CLOEXEC) };
        if ifd < 0 {
            return;
        }
        let Ok(stop_pipe) = StopPipe::new() else {
            unsafe {
                libc::close(ifd);
            }
            return;
        };
        let stop_arc = Arc::new(stop_pipe);
        let stop_for_thread = Arc::clone(&stop_arc);
        let core_for_thread = Arc::clone(&self.core);
        let (ready_tx, ready_rx) = std::sync::mpsc::sync_channel::<()>(1);

        let jh = thread::Builder::new()
            .name("k2raker-inotify".to_string())
            .spawn(move || {
                run_inotify_loop(ifd, stop_for_thread, core_for_thread, ready_tx);
            })
            .ok();

        if let Some(handle) = jh {
            let _ = ready_rx.recv_timeout(Duration::from_secs(2));
            *self.watcher.lock().unwrap() = Some(Arc::new(InotifyWatcherHandle {
                stop_pipe: stop_arc,
                join_handle: Mutex::new(Some(handle)),
            }));
        } else {
            unsafe {
                libc::close(ifd);
            }
        }
    }
}

impl FileManagerCore {
    fn find_root(&self, name: &str) -> Option<RootEntry> {
        self.roots
            .read()
            .unwrap()
            .iter()
            .find(|r| r.name == name)
            .cloned()
    }

    fn parse_and_resolve_request_path(
        &self,
        req_path: &str,
        for_write: bool,
    ) -> RpcResult<(RootEntry, PathBuf, String)> {
        if req_path.contains('\\') || req_path.contains('\0') {
            return Err(RpcError::bad_request(format!("Invalid path: {req_path}")));
        }
        let trimmed = req_path.trim().trim_matches('/');
        if trimmed.is_empty() {
            return Err(RpcError::bad_request(format!("Invalid path: {req_path}")));
        }
        let (root, rel) = match trimmed.split_once('/') {
            Some((r, rest)) => (r, rest),
            None => (trimmed, ""),
        };
        if root == ".." || root == "." {
            return Err(RpcError::forbidden("Path traversal outside root is forbidden"));
        }
        self.resolve_path(root, rel, for_write)
    }

    /// Resolve `(root, rel_path)` safely:
    /// 1. Resolves registered root's canonical base directory first (`<pdata>/gcodes` -> `/mnt/UDISK/...`).
    /// 2. Rejects any `..` traversal escaping above root and any `.git` component.
    /// 3. Permits legitimate symlinks inside `gcodes` (e.g. USB `/mnt/exUDISK`) while blocking
    ///    reserved/system directories and blocking symlink escape out of non-`gcodes` roots.
    fn resolve_path(
        &self,
        root_name: &str,
        rel_path: &str,
        _for_write: bool,
    ) -> RpcResult<(RootEntry, PathBuf, String)> {
        if rel_path.contains('\\') || rel_path.contains('\0') {
            return Err(RpcError::bad_request(format!(
                "Invalid path in root '{root_name}': {rel_path}"
            )));
        }
        let entry = self
            .find_root(root_name)
            .ok_or_else(|| RpcError::bad_request(format!("Invalid root path ({root_name})")))?;
        let base = entry.current_canonical();

        let mut clean_parts: Vec<&str> = Vec::new();
        for seg in rel_path.split('/') {
            match seg {
                "" | "." => {}
                ".." => {
                    if clean_parts.pop().is_none() {
                        return Err(RpcError::forbidden(format!(
                            "Invalid path request, '{rel_path}' escapes root '{root_name}'"
                        )));
                    }
                }
                ".git" => {
                    return Err(RpcError::forbidden("Access to .git folders is forbidden"));
                }
                normal => clean_parts.push(normal),
            }
        }

        let clean_rel = clean_parts.join("/");
        let joined = if clean_rel.is_empty() {
            base.clone()
        } else {
            base.join(&clean_rel)
        };

        // Verify resolved realpath of the deepest existing ancestor.
        if let Some(real_ancestor) = deepest_canonical_ancestor(&joined) {
            if real_ancestor.components().any(|c| c.as_os_str() == ".git") {
                return Err(RpcError::forbidden("Access to .git folders is forbidden"));
            }
            if root_name != "gcodes" {
                // Non-`gcodes` roots (`config`, `logs`, `docs`, `config_examples`) must stay
                // strictly within their canonical root directory.
                if !real_ancestor.starts_with(&base) {
                    return Err(RpcError::forbidden(format!(
                        "Symlink escape outside root '{root_name}' is forbidden"
                    )));
                }
            } else {
                // Inside `gcodes`, legitimate symlinks (e.g. `usb -> /mnt/exUDISK`) are permitted,
                // while system/OS roots (`/etc`, `/proc`, `/sys`, `/dev`, `/root`, `/run`, `/var`,
                // `/bin`, `/sbin`, `/usr`, `/lib`) and reserved `<data_path>` dirs are forbidden!
                if is_forbidden_system_target(&real_ancestor, &base) {
                    return Err(RpcError::forbidden(
                        "Access to system directory via symlink is forbidden",
                    ));
                }
            }
        }

        Ok((entry, joined, clean_rel))
    }

    fn check_not_reserved(&self, target: &Path, _need_write: bool) -> RpcResult<()> {
        if target.components().any(|c| c.as_os_str() == ".git") {
            return Err(RpcError::forbidden("Access to .git folders is forbidden"));
        }
        if let Some(real) = deepest_canonical_ancestor(target) {
            if real.components().any(|c| c.as_os_str() == ".git") {
                return Err(RpcError::forbidden("Access to .git folders is forbidden"));
            }
            for res in &self.reserved_dirs {
                if real == *res || real.starts_with(res) {
                    return Err(RpcError::forbidden(
                        "Access forbidden by reserved Moonraker directory",
                    ));
                }
            }
        }
        Ok(())
    }

    fn check_not_actively_printing(&self, rel_gcode_path: &str, is_dir: bool) -> RpcResult<()> {
        let active = self
            .active_print_fn
            .read()
            .unwrap()
            .as_ref()
            .and_then(|f| f());
        let Some(active_rel) = active else {
            return Ok(());
        };
        let clean_active = active_rel.trim_matches('/');
        let clean_req = rel_gcode_path.trim_matches('/');
        if clean_active.is_empty() {
            return Ok(());
        }
        if is_dir {
            let prefix = format!("{clean_req}/");
            if clean_req.is_empty() || clean_active == clean_req || clean_active.starts_with(&prefix)
            {
                return Err(RpcError::forbidden("File currently in use"));
            }
        } else if clean_active == clean_req {
            return Err(RpcError::forbidden("File currently in use"));
        }
        Ok(())
    }

    fn is_printer_idle_for_start(&self) -> bool {
        self.active_print_fn
            .read()
            .unwrap()
            .as_ref()
            .and_then(|f| f())
            .is_none()
    }

    fn item_permissions(&self, root: &RootEntry, full_path: &Path) -> &'static str {
        if !root.writable {
            return "r";
        }
        if let Ok(sm) = fs::symlink_metadata(full_path) {
            if sm.file_type().is_symlink() && full_path.is_file() {
                return "r";
            }
        }
        "rw"
    }

    fn walk_files_recursive(
        &self,
        root: &RootEntry,
        dir: &Path,
        rel_prefix: &str,
        visited_dirs: &mut FxHashSet<(u64, u64)>,
        out: &mut Vec<(String, String, Value)>,
    ) {
        let Ok(rd) = fs::read_dir(dir) else {
            return;
        };
        for item in rd.flatten() {
            let Some(name) = item.file_name().to_str().map(ToString::to_string) else {
                continue;
            };
            if name == ".git" || is_internal_temp_filename(&name) {
                continue;
            }
            let full_path = item.path();
            if self.check_not_reserved(&full_path, false).is_err() {
                continue;
            }
            let Ok(meta) = fs::metadata(&full_path) else {
                continue;
            };
            let rel_path = if rel_prefix.is_empty() {
                name.clone()
            } else {
                format!("{rel_prefix}/{name}")
            };

            if meta.is_dir() {
                let key = (meta.dev(), meta.ino());
                if visited_dirs.insert(key) {
                    if root.name == "gcodes" {
                        let base = root.current_canonical();
                        if is_forbidden_system_target(&full_path, &base) {
                            continue;
                        }
                    }
                    self.walk_files_recursive(root, &full_path, &rel_path, visited_dirs, out);
                }
            } else if meta.is_file() {
                if root.name == "gcodes" && !has_valid_gcode_ext(&name) {
                    continue;
                }
                let perms = self.item_permissions(root, &full_path);
                let val = json!({
                    "path": rel_path,
                    "modified": metadata_mtime_f64(&meta),
                    "size": meta.len(),
                    "permissions": perms,
                });
                out.push((rel_path.to_ascii_lowercase(), rel_path, val));
            }
        }
    }

    fn get_or_extract_cached_metadata(
        &self,
        rel_file: &str,
        full_path: &Path,
        st: &Metadata,
        force_rescan: bool,
    ) -> Option<Value> {
        let cur_size = st.len();
        let cur_mod = metadata_mtime_f64(st);

        if !force_rescan {
            if let Some(cached) = self.db.get_raw("gcode_metadata", rel_file) {
                let c_size = cached.get("size").and_then(Value::as_u64);
                let c_mod = cached.get("modified").and_then(Value::as_f64);
                if c_size == Some(cur_size)
                    && c_mod.is_some_and(|m| (m - cur_mod).abs() < 1e-2)
                {
                    return Some(cached);
                }
            }
        }

        if !has_processable_gcode_ext(rel_file) {
            return self.db.get_raw("gcode_metadata", rel_file);
        }

        let gcodes_root = self.find_root("gcodes").map(|r| r.current_canonical());
        self.suppress_inotify(full_path);
        let extracted = k2gcode::metadata::extract_metadata(
            full_path,
            gcodes_root.as_deref(),
            self.opts.enable_object_processing,
        )
        .ok()?;
        let val = serde_json::to_value(&extracted).ok()?;
        Some(self.store_extracted_metadata(rel_file, val))
    }

    fn store_extracted_metadata(&self, rel_file: &str, mut val: Value) -> Value {
        // Preserve `print_start_time` / `job_id` stamps from previous print history if present.
        if let Some(prev) = self.db.get_raw("gcode_metadata", rel_file) {
            if let (Some(prev_obj), Some(new_obj)) = (prev.as_object(), val.as_object_mut()) {
                for preserve_key in ["print_start_time", "job_id"] {
                    if let Some(pv) = prev_obj.get(preserve_key) {
                        new_obj
                            .entry(preserve_key.to_string())
                            .or_insert_with(|| pv.clone());
                    }
                }
            }
        }
        let _ = self.db.set_raw("gcode_metadata", rel_file, val.clone());
        val
    }

    fn remove_file_metadata_and_thumbs(&self, rel_file: &str, full_path: &Path) {
        if let Some(removed) = self.db.delete_raw("gcode_metadata", rel_file) {
            if let Some(thumbs) = removed.get("thumbnails").and_then(Value::as_array) {
                if let Some(parent) = full_path.parent() {
                    for t in thumbs {
                        if let Some(rp) = t.get("relative_path").and_then(Value::as_str) {
                            if !rp.contains("..") {
                                let tp = parent.join(rp);
                                let _ = fs::remove_file(&tp);
                            }
                        }
                    }
                }
            }
        }
    }

    fn remove_directory_metadata(&self, rel_dir: &str) {
        let prefix = format!("{}/", rel_dir.trim_matches('/'));
        let mut ns = self.db.get_protected_namespace("gcode_metadata");
        let before = ns.len();
        ns.retain(|k, _| k != rel_dir && !k.starts_with(&prefix));
        if ns.len() != before {
            let _ = self.db.replace_namespace_raw("gcode_metadata", ns);
        }
    }

    fn move_file_metadata(&self, old_rel: &str, new_rel: &str, new_full_path: &Path) {
        if let Some(mut meta) = self.db.delete_raw("gcode_metadata", old_rel) {
            if let Ok(st) = fs::metadata(new_full_path) {
                if let Some(obj) = meta.as_object_mut() {
                    obj.insert("size".into(), json!(st.len()));
                    obj.insert("modified".into(), json!(metadata_mtime_f64(&st)));
                }
            }
            let _ = self.db.set_raw("gcode_metadata", new_rel, meta);
        }
    }

    fn move_directory_metadata(&self, old_dir: &str, new_dir: &str) {
        let old_prefix = format!("{}/", old_dir.trim_matches('/'));
        let new_trimmed = new_dir.trim_matches('/');
        let current = self.db.get_protected_namespace("gcode_metadata");
        let mut updated = Map::with_capacity(current.len());
        let mut changed = false;
        for (k, v) in current {
            if let Some(suffix) = k.strip_prefix(&old_prefix) {
                updated.insert(format!("{new_trimmed}/{suffix}"), v);
                changed = true;
            } else {
                updated.insert(k, v);
            }
        }
        if changed {
            let _ = self.db.replace_namespace_raw("gcode_metadata", updated);
        }
    }

    fn build_changed_payload(
        &self,
        action: &str,
        root: &RootEntry,
        rel_path: &str,
        full_path: &Path,
        source_item: Option<(&str, &str)>,
    ) -> Value {
        let (size, modified, perms) = match fs::metadata(full_path) {
            Ok(m) => (
                m.len(),
                metadata_mtime_f64(&m),
                self.item_permissions(root, full_path),
            ),
            Err(_) => (0, 0.0, ""),
        };
        let mut payload = Map::new();
        payload.insert("action".into(), json!(action));
        payload.insert(
            "item".into(),
            json!({
                "path": rel_path,
                "root": root.name,
                "modified": modified,
                "size": size,
                "permissions": perms,
            }),
        );
        if let Some((src_root, src_rel)) = source_item {
            payload.insert(
                "source_item".into(),
                json!({
                    "path": src_rel,
                    "root": src_root,
                }),
            );
        }
        Value::Object(payload)
    }

    fn suppress_inotify(&self, path: &Path) {
        let now = Instant::now();
        let expiry = now + SUPPRESS_INOTIFY_WINDOW;
        let mut guard = self.suppressed_paths.lock().unwrap();
        guard.retain(|_, exp| *exp > now);
        guard.insert(path.to_path_buf(), expiry);
        if let Ok(canon) = fs::canonicalize(path) {
            guard.insert(canon, expiry);
        }
    }

    fn is_inotify_suppressed(&self, path: &Path) -> bool {
        let now = Instant::now();
        let mut guard = self.suppressed_paths.lock().unwrap();
        guard.retain(|_, exp| *exp > now);
        if guard.contains_key(path) {
            return true;
        }
        if let Ok(canon) = fs::canonicalize(path) {
            if guard.contains_key(&canon) {
                return true;
            }
        }
        false
    }
}

// ============================================================================
// Linux `inotify` Event Loop (`gcodes` realpath + `config`)
// ============================================================================

#[derive(Clone)]
struct WatchedDir {
    root_name: String,
    rel_dir: String,
    dir_path: PathBuf,
}

fn run_inotify_loop(
    ifd: RawFd,
    stop_pipe: Arc<StopPipe>,
    core: Arc<FileManagerCore>,
    ready_tx: std::sync::mpsc::SyncSender<()>,
) {
    let mut watches: BTreeMap<i32, WatchedDir> = BTreeMap::new();
    let mut watched_paths: FxHashMap<PathBuf, i32> = FxHashMap::default();
    let mut move_cookies: FxHashMap<u32, (String, String, PathBuf, bool, Instant)> =
        FxHashMap::default();

    register_all_watches(ifd, &core, &mut watches, &mut watched_paths);
    let _ = ready_tx.send(());

    let mut poll_fds = [
        libc::pollfd {
            fd: ifd,
            events: libc::POLLIN,
            revents: 0,
        },
        libc::pollfd {
            fd: stop_pipe.read_fd(),
            events: libc::POLLIN,
            revents: 0,
        },
    ];

    let mut read_buf = [0u8; 8192];

    loop {
        poll_fds[0].revents = 0;
        poll_fds[1].revents = 0;
        let timeout_ms = if move_cookies.is_empty() { 2000 } else { 100 };
        let rc = unsafe { libc::poll(poll_fds.as_mut_ptr(), 2, timeout_ms) };
        if rc < 0 {
            let err = io::Error::last_os_error();
            if err.kind() == io::ErrorKind::Interrupted {
                continue;
            }
            break;
        }

        // Shutdown signalled via StopPipe.
        if (poll_fds[1].revents & (libc::POLLIN | libc::POLLHUP | libc::POLLERR)) != 0 {
            break;
        }

        // Expire unmatched `IN_MOVED_FROM` cookies (item moved outside watched tree -> delete).
        let now = Instant::now();
        let expired: Vec<u32> = move_cookies
            .iter()
            .filter_map(|(ck, (_, _, _, _, ts))| {
                if now.duration_since(*ts) >= Duration::from_millis(150) {
                    Some(*ck)
                } else {
                    None
                }
            })
            .collect();
        for ck in expired {
            if let Some((root_name, rel_path, full_path, is_dir, _)) = move_cookies.remove(&ck) {
                if core.is_inotify_suppressed(&full_path) {
                    continue;
                }
                if root_name == "gcodes" {
                    if is_dir {
                        core.remove_directory_metadata(&rel_path);
                    } else {
                        let _ = core.db.delete_raw("gcode_metadata", &rel_path);
                    }
                }
                let action = if is_dir { "delete_dir" } else { "delete_file" };
                (core.notify)(
                    "notify_filelist_changed",
                    json!({
                        "action": action,
                        "item": {
                            "path": rel_path,
                            "root": root_name,
                            "modified": 0.0,
                            "size": 0u64,
                            "permissions": "",
                        }
                    }),
                );
            }
        }

        // Periodically refresh root watches in case `<pdata>/gcodes` symlink was retargeted.
        if rc == 0 {
            register_all_watches(ifd, &core, &mut watches, &mut watched_paths);
            continue;
        }

        if (poll_fds[0].revents & libc::POLLIN) == 0 {
            continue;
        }

        loop {
            let n = unsafe {
                libc::read(
                    ifd,
                    read_buf.as_mut_ptr() as *mut libc::c_void,
                    read_buf.len(),
                )
            };
            if n <= 0 {
                break;
            }
            let valid_len = n as usize;
            let mut pos = 0usize;
            while pos + 16 <= valid_len {
                let wd = i32::from_ne_bytes([
                    read_buf[pos],
                    read_buf[pos + 1],
                    read_buf[pos + 2],
                    read_buf[pos + 3],
                ]);
                let mask = u32::from_ne_bytes([
                    read_buf[pos + 4],
                    read_buf[pos + 5],
                    read_buf[pos + 6],
                    read_buf[pos + 7],
                ]);
                let cookie = u32::from_ne_bytes([
                    read_buf[pos + 8],
                    read_buf[pos + 9],
                    read_buf[pos + 10],
                    read_buf[pos + 11],
                ]);
                let name_len = u32::from_ne_bytes([
                    read_buf[pos + 12],
                    read_buf[pos + 13],
                    read_buf[pos + 14],
                    read_buf[pos + 15],
                ]) as usize;
                let event_end = match (pos + 16).checked_add(name_len) {
                    Some(e) if e <= valid_len => e,
                    _ => break,
                };
                let raw_name = &read_buf[pos + 16..event_end];
                pos = event_end;

                if (mask & libc::IN_IGNORED) != 0 {
                    if let Some(removed) = watches.remove(&wd) {
                        watched_paths.remove(&removed.dir_path);
                    }
                    continue;
                }

                let nul_end = raw_name
                    .iter()
                    .position(|&b| b == 0)
                    .unwrap_or(raw_name.len());
                let Ok(fname) = std::str::from_utf8(&raw_name[..nul_end]) else {
                    continue;
                };
                if fname.is_empty()
                    || fname == "."
                    || fname == ".."
                    || fname == ".thumbs"
                    || fname == ".git"
                    || is_internal_temp_filename(fname)
                {
                    continue;
                }

                let Some(wdir) = watches.get(&wd).cloned() else {
                    continue;
                };
                let full_path = wdir.dir_path.join(fname);
                let rel_path = if wdir.rel_dir.is_empty() {
                    fname.to_string()
                } else {
                    format!("{}/{fname}", wdir.rel_dir)
                };

                let is_dir = (mask & libc::IN_ISDIR) != 0;

                if is_dir && (mask & (libc::IN_CREATE | libc::IN_MOVED_TO)) != 0 {
                    add_dir_watch_recursive(
                        ifd,
                        &wdir.root_name,
                        &rel_path,
                        &full_path,
                        &mut watches,
                        &mut watched_paths,
                        0,
                    );
                }

                if core.is_inotify_suppressed(&full_path) {
                    continue;
                }

                if (mask & libc::IN_MOVED_FROM) != 0 && cookie != 0 {
                    move_cookies.insert(
                        cookie,
                        (
                            wdir.root_name.clone(),
                            rel_path,
                            full_path,
                            is_dir,
                            Instant::now(),
                        ),
                    );
                    continue;
                }

                if (mask & libc::IN_MOVED_TO) != 0 {
                    let prev = if cookie != 0 {
                        move_cookies.remove(&cookie)
                    } else {
                        None
                    };
                    let Some(root_entry) = core.find_root(&wdir.root_name) else {
                        continue;
                    };
                    if let Some((src_root, src_rel, _, _, _)) = prev {
                        if src_root == "gcodes" && wdir.root_name == "gcodes" {
                            if is_dir {
                                core.move_directory_metadata(&src_rel, &rel_path);
                            } else {
                                core.move_file_metadata(&src_rel, &rel_path, &full_path);
                            }
                        }
                        let action = if is_dir { "move_dir" } else { "move_file" };
                        let payload = core.build_changed_payload(
                            action,
                            &root_entry,
                            &rel_path,
                            &full_path,
                            Some((&src_root, &src_rel)),
                        );
                        (core.notify)("notify_filelist_changed", payload);
                    } else {
                        if !is_dir
                            && wdir.root_name == "gcodes"
                            && has_processable_gcode_ext(&rel_path)
                        {
                            if let Ok(st) = fs::metadata(&full_path) {
                                let _ = core.get_or_extract_cached_metadata(
                                    &rel_path, &full_path, &st, true,
                                );
                            }
                        }
                        let action = if is_dir { "create_dir" } else { "create_file" };
                        let payload = core.build_changed_payload(
                            action,
                            &root_entry,
                            &rel_path,
                            &full_path,
                            None,
                        );
                        (core.notify)("notify_filelist_changed", payload);
                    }
                    continue;
                }

                if (mask & libc::IN_DELETE) != 0 {
                    if wdir.root_name == "gcodes" {
                        if is_dir {
                            core.remove_directory_metadata(&rel_path);
                        } else {
                            let _ = core.db.delete_raw("gcode_metadata", &rel_path);
                        }
                    }
                    let action = if is_dir { "delete_dir" } else { "delete_file" };
                    (core.notify)(
                        "notify_filelist_changed",
                        json!({
                            "action": action,
                            "item": {
                                "path": rel_path,
                                "root": wdir.root_name,
                                "modified": 0.0,
                                "size": 0u64,
                                "permissions": "",
                            }
                        }),
                    );
                    continue;
                }

                if is_dir && (mask & libc::IN_CREATE) != 0 {
                    if let Some(root_entry) = core.find_root(&wdir.root_name) {
                        let payload = core.build_changed_payload(
                            "create_dir",
                            &root_entry,
                            &rel_path,
                            &full_path,
                            None,
                        );
                        (core.notify)("notify_filelist_changed", payload);
                    }
                    continue;
                }

                if !is_dir && (mask & libc::IN_CLOSE_WRITE) != 0 {
                    let Some(root_entry) = core.find_root(&wdir.root_name) else {
                        continue;
                    };
                    let had_meta = wdir.root_name == "gcodes"
                        && core.db.get_raw("gcode_metadata", &rel_path).is_some();
                    if wdir.root_name == "gcodes" && has_processable_gcode_ext(&rel_path) {
                        if let Ok(st) = fs::metadata(&full_path) {
                            let _ = core.get_or_extract_cached_metadata(
                                &rel_path, &full_path, &st, true,
                            );
                        }
                    }
                    let action = if had_meta {
                        "modify_file"
                    } else {
                        "create_file"
                    };
                    let payload = core.build_changed_payload(
                        action,
                        &root_entry,
                        &rel_path,
                        &full_path,
                        None,
                    );
                    (core.notify)("notify_filelist_changed", payload);
                }
            }
        }
    }

    for (&wd, _) in &watches {
        unsafe {
            libc::inotify_rm_watch(ifd, wd);
        }
    }
    unsafe {
        libc::close(ifd);
    }
}

fn register_all_watches(
    ifd: RawFd,
    core: &FileManagerCore,
    watches: &mut BTreeMap<i32, WatchedDir>,
    watched_paths: &mut FxHashMap<PathBuf, i32>,
) {
    for root_name in ["gcodes", "config"] {
        if let Some(entry) = core.find_root(root_name) {
            if entry.writable {
                let real_base = entry.current_canonical();
                add_dir_watch_recursive(
                    ifd,
                    root_name,
                    "",
                    &real_base,
                    watches,
                    watched_paths,
                    0,
                );
            }
        }
    }
}

fn add_dir_watch_recursive(
    ifd: RawFd,
    root_name: &str,
    rel_dir: &str,
    dir_path: &Path,
    watches: &mut BTreeMap<i32, WatchedDir>,
    watched_paths: &mut FxHashMap<PathBuf, i32>,
    depth: usize,
) {
    if depth > 8 || !dir_path.is_dir() {
        return;
    }
    let canon = fs::canonicalize(dir_path).unwrap_or_else(|_| dir_path.to_path_buf());
    if !watched_paths.contains_key(&canon) {
        let Ok(cpath) = CString::new(canon.as_os_str().as_bytes()) else {
            return;
        };
        let mask: u32 = libc::IN_CREATE
            | libc::IN_DELETE
            | libc::IN_MOVED_FROM
            | libc::IN_MOVED_TO
            | libc::IN_CLOSE_WRITE
            | libc::IN_ONLYDIR;
        let wd = unsafe { libc::inotify_add_watch(ifd, cpath.as_ptr(), mask) };
        if wd >= 0 {
            watched_paths.insert(canon.clone(), wd);
            watches.insert(
                wd,
                WatchedDir {
                    root_name: root_name.to_string(),
                    rel_dir: rel_dir.to_string(),
                    dir_path: canon.clone(),
                },
            );
        }
    }

    let Ok(rd) = fs::read_dir(&canon) else {
        return;
    };
    for item in rd.flatten() {
        let Some(name) = item.file_name().to_str().map(ToString::to_string) else {
            continue;
        };
        if name.starts_with('.') {
            continue;
        }
        let child = item.path();
        if child.is_dir() {
            let child_rel = if rel_dir.is_empty() {
                name
            } else {
                format!("{rel_dir}/{name}")
            };
            add_dir_watch_recursive(
                ifd,
                root_name,
                &child_rel,
                &child,
                watches,
                watched_paths,
                depth + 1,
            );
        }
    }
}

// ============================================================================
// Filesystem, `statvfs` (64-bit ARMv7 safe), & FIPS 180-4 SHA-256 Helpers
// ============================================================================

#[allow(clippy::unnecessary_cast)]
fn statvfs_disk_usage(path: &Path) -> Value {
    let Ok(cpath) = CString::new(path.as_os_str().as_bytes()) else {
        return json!({ "total": 0u64, "used": 0u64, "free": 0u64 });
    };
    let mut st: libc::statvfs = unsafe { std::mem::zeroed() };
    let rc = unsafe { libc::statvfs(cpath.as_ptr(), &mut st) };
    if rc != 0 {
        return json!({ "total": 0u64, "used": 0u64, "free": 0u64 });
    }
    let frsize: u64 = if (st.f_frsize as u64) > 0 {
        st.f_frsize as u64
    } else {
        st.f_bsize as u64
    };
    let blocks = st.f_blocks as u64;
    let bfree = st.f_bfree as u64;
    let bavail = st.f_bavail as u64;

    let total = blocks.saturating_mul(frsize);
    let free = bavail.saturating_mul(frsize);
    let used = blocks.saturating_sub(bfree).saturating_mul(frsize);

    json!({
        "total": total,
        "used": used,
        "free": free,
    })
}

fn metadata_mtime_f64(meta: &Metadata) -> f64 {
    meta.modified()
        .ok()
        .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

fn deepest_canonical_ancestor(path: &Path) -> Option<PathBuf> {
    let mut cur = Some(path);
    while let Some(p) = cur {
        if let Ok(c) = fs::canonicalize(p) {
            return Some(c);
        }
        cur = p.parent();
    }
    None
}

fn is_forbidden_system_target(real_target: &Path, allowed_root: &Path) -> bool {
    if real_target.starts_with(allowed_root) {
        return false;
    }
    for sys in [
        "/etc", "/proc", "/sys", "/dev", "/root", "/boot", "/sbin", "/bin", "/usr", "/lib",
        "/var", "/run", "/overlay",
    ] {
        let sp = Path::new(sys);
        if real_target == sp || real_target.starts_with(sp) {
            return true;
        }
    }
    false
}

fn is_internal_temp_filename(name: &str) -> bool {
    name.contains(".k2upload.tmp.")
        || (name.starts_with('.') && name.contains(".tmp."))
        || name == ".webcam-seeded"
}

fn has_valid_gcode_ext(path: &str) -> bool {
    Path::new(path)
        .extension()
        .and_then(|e| e.to_str())
        .is_some_and(|ext| {
            VALID_GCODE_EXTS
                .iter()
                .any(|v| v.eq_ignore_ascii_case(ext))
        })
}

fn has_processable_gcode_ext(path: &str) -> bool {
    Path::new(path)
        .extension()
        .and_then(|e| e.to_str())
        .is_some_and(|ext| {
            PREPROCESSABLE_GCODE_EXTS
                .iter()
                .any(|v| v.eq_ignore_ascii_case(ext))
        })
}

fn normalize_gcode_filename_param(raw: &str) -> String {
    let s = raw.trim().trim_start_matches('/');
    let s = s.strip_prefix("gcodes/").unwrap_or(s);
    s.trim_start_matches('/').to_string()
}

fn move_fs_entry(src: &Path, dst: &Path) -> io::Result<()> {
    match fs::rename(src, dst) {
        Ok(()) => Ok(()),
        Err(_) => {
            // Cross-device (`EXDEV`, e.g. `/mnt/UDISK` <-> `/mnt/exUDISK`) fallback.
            if src.is_dir() {
                copy_dir_recursive(src, dst)?;
                fs::remove_dir_all(src)
            } else {
                fs::copy(src, dst)?;
                fs::remove_file(src)
            }
        }
    }
}

fn copy_dir_recursive(src: &Path, dst: &Path) -> io::Result<()> {
    fs::create_dir_all(dst)?;
    for entry in fs::read_dir(src)? {
        let entry = entry?;
        let sp = entry.path();
        let dp = dst.join(entry.file_name());
        let ft = entry.file_type()?;
        if ft.is_dir() {
            copy_dir_recursive(&sp, &dp)?;
        } else if ft.is_file() {
            fs::copy(&sp, &dp)?;
        }
    }
    Ok(())
}

fn guess_content_type(path: &str) -> &'static str {
    let ext = Path::new(path)
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    match ext.as_str() {
        "png" => "image/png",
        "jpg" | "jpeg" => "image/jpeg",
        "webp" => "image/webp",
        "svg" => "image/svg+xml",
        "json" => "application/json",
        "cfg" | "conf" | "log" | "txt" | "md" | "gcode" | "gco" | "g" => {
            "text/plain; charset=utf-8"
        }
        "zip" => "application/zip",
        _ => "application/octet-stream",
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

/// Pure-Rust streaming FIPS 180-4 SHA-256 implementation for zero-dependency upload checksum verification.
#[derive(Clone)]
pub struct Sha256Hasher {
    state: [u32; 8],
    buf: [u8; 64],
    buf_len: usize,
    total_bytes: u64,
}

const SHA256_K: [u32; 64] = [
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
];

impl Default for Sha256Hasher {
    fn default() -> Self {
        Self::new()
    }
}

impl Sha256Hasher {
    pub fn new() -> Self {
        Self {
            state: [
                0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
                0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19,
            ],
            buf: [0u8; 64],
            buf_len: 0,
            total_bytes: 0,
        }
    }

    pub fn update(&mut self, mut data: &[u8]) {
        self.total_bytes = self.total_bytes.wrapping_add(data.len() as u64);
        if self.buf_len > 0 {
            let take = (64 - self.buf_len).min(data.len());
            self.buf[self.buf_len..self.buf_len + take].copy_from_slice(&data[..take]);
            self.buf_len += take;
            data = &data[take..];
            if self.buf_len == 64 {
                let blk = self.buf;
                Self::compress(&mut self.state, &blk);
                self.buf_len = 0;
            }
        }
        while data.len() >= 64 {
            let mut blk = [0u8; 64];
            blk.copy_from_slice(&data[..64]);
            Self::compress(&mut self.state, &blk);
            data = &data[64..];
        }
        if !data.is_empty() {
            self.buf[..data.len()].copy_from_slice(data);
            self.buf_len = data.len();
        }
    }

    pub fn finalize(mut self) -> [u8; 32] {
        let bit_len = self.total_bytes.wrapping_mul(8);
        self.buf[self.buf_len] = 0x80;
        self.buf_len += 1;
        if self.buf_len > 56 {
            for b in &mut self.buf[self.buf_len..64] {
                *b = 0;
            }
            let blk = self.buf;
            Self::compress(&mut self.state, &blk);
            self.buf_len = 0;
        }
        for b in &mut self.buf[self.buf_len..56] {
            *b = 0;
        }
        self.buf[56..64].copy_from_slice(&bit_len.to_be_bytes());
        let blk = self.buf;
        Self::compress(&mut self.state, &blk);

        let mut out = [0u8; 32];
        for (i, word) in self.state.iter().enumerate() {
            out[i * 4..(i + 1) * 4].copy_from_slice(&word.to_be_bytes());
        }
        out
    }

    pub fn finalize_hex(self) -> String {
        let digest = self.finalize();
        let mut s = String::with_capacity(64);
        for b in digest {
            use std::fmt::Write as _;
            let _ = write!(&mut s, "{b:02x}");
        }
        s
    }

    fn compress(state: &mut [u32; 8], block: &[u8; 64]) {
        let mut w = [0u32; 64];
        for (i, slot) in w.iter_mut().take(16).enumerate() {
            let j = i * 4;
            *slot = u32::from_be_bytes([block[j], block[j + 1], block[j + 2], block[j + 3]]);
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16]
                .wrapping_add(s0)
                .wrapping_add(w[i - 7])
                .wrapping_add(s1);
        }

        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut h] = *state;
        for i in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ ((!e) & g);
            let temp1 = h
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(SHA256_K[i])
                .wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let temp2 = s0.wrapping_add(maj);

            h = g;
            g = f;
            f = e;
            e = d.wrapping_add(temp1);
            d = c;
            c = b;
            b = a;
            a = temp1.wrapping_add(temp2);
        }

        state[0] = state[0].wrapping_add(a);
        state[1] = state[1].wrapping_add(b);
        state[2] = state[2].wrapping_add(c);
        state[3] = state[3].wrapping_add(d);
        state[4] = state[4].wrapping_add(e);
        state[5] = state[5].wrapping_add(f);
        state[6] = state[6].wrapping_add(g);
        state[7] = state[7].wrapping_add(h);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::fs::symlink;

    fn temp_dir(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "k2raker-files-test-{tag}-{}-{:016x}",
            std::process::id(),
            fastrand::u64(..)
        ));
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn sha256_nist_vectors() {
        let mut h = Sha256Hasher::new();
        h.update(b"abc");
        assert_eq!(
            h.finalize_hex(),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
        assert_eq!(
            Sha256Hasher::new().finalize_hex(),
            "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"
        );
    }

    #[test]
    fn symlink_rooted_gcodes_usb_traversal_blocking_upload_and_active_print_guard() {
        let base = temp_dir("symlinks");
        let pdata = base.join("printer_data_mainline");
        let real_gcodes = base.join("printer_data/gcodes");
        let real_logs = base.join("okl-logs");
        let fake_usb = base.join("exUDISK");
        fs::create_dir_all(&pdata).unwrap();
        fs::create_dir_all(&real_gcodes).unwrap();
        fs::create_dir_all(&real_logs).unwrap();
        fs::create_dir_all(&fake_usb).unwrap();

        // Simulate K2OS `storage-links.sh`: `<pdata>/gcodes` -> `../printer_data/gcodes`,
        // `<pdata>/logs` -> `../okl-logs`, plus `<gcodes>/usb` -> `../../exUDISK`.
        symlink(&real_gcodes, pdata.join("gcodes")).unwrap();
        symlink(&real_logs, pdata.join("logs")).unwrap();
        symlink(&fake_usb, real_gcodes.join("usb")).unwrap();
        fs::write(fake_usb.join("usb_part.gcode"), b"; generated by OrcaSlicer 2.3.0\nG28\n").unwrap();
        fs::write(real_logs.join("klippy.log"), b"Klipper ready\n").unwrap();

        let db = Database::open(&pdata).unwrap();
        let events: Arc<Mutex<Vec<(String, Value)>>> = Arc::new(Mutex::new(Vec::new()));
        let ev_clone = Arc::clone(&events);
        let notify: NotifyFn = Arc::new(move |m, v| {
            ev_clone.lock().unwrap().push((m.to_string(), v));
        });

        let fm = FileManager::new(
            &pdata,
            db.clone(),
            notify,
            FileManagerOptions {
                enable_inotify: false,
                ..Default::default()
            },
        )
        .unwrap();

        // `list_roots` returns bare array with resolved canonical paths
        let roots = fm.list_roots();
        assert!(roots.is_array());
        assert!(roots
            .as_array()
            .unwrap()
            .iter()
            .any(|r| r["name"] == "gcodes" && r["permissions"] == "rw"));

        // `list_files` follows `usb` symlink inside `gcodes` without infinite recursion
        let files = fm.list_files(&json!({"root": "gcodes"})).unwrap();
        assert!(files
            .as_array()
            .unwrap()
            .iter()
            .any(|f| f["path"] == "usb/usb_part.gcode"));

        // Path traversal `..` escaping above root is strictly blocked!
        assert!(fm.resolve_download_path("gcodes", "../../etc/passwd").is_err());
        assert!(fm
            .resolve_download_path("gcodes", "usb/../../etc/passwd")
            .is_err());
        assert!(fm.resolve_download_path("config", "../database/k2raker").is_err());

        // Top-level `klippy.log` download alias works
        let log_dl = fm.resolve_download_path("klippy.log", "").unwrap();
        assert_eq!(log_dl.size, 14);

        // Streaming upload with SHA-256 checksum + OrcaSlicer object preprocessing
        let gcode_body = b"; generated by OrcaSlicer 2.2.0 on 2026-12-10\n\
; estimated printing time (normal mode) = 12m 30s\n\
G90\nM83\n\
; printing object cube_a id:0 copy 0\n\
G1 X10 Y10 E0.5 F6000\nG1 X30 Y10 E0.5\nG1 X30 Y30 E0.5\nG1 X10 Y30 E0.5\n\
; stop printing object cube_a id:0 copy 0\n";
        let mut h = Sha256Hasher::new();
        h.update(gcode_body);
        let good_sha = h.finalize_hex();

        let mut sess = fm.begin_upload("gcodes", Some("plates"), "plate1.gcode").unwrap();
        sess.write_chunk(&gcode_body[..64]).unwrap();
        sess.write_chunk(&gcode_body[64..]).unwrap();
        let outcome = fm.finish_upload(sess, Some(&good_sha), false).unwrap();
        assert_eq!(outcome.relative_path, "plates/plate1.gcode");

        // Verify `k2gcode` preprocessed objects and metadata was cached in `gcode_metadata`!
        let meta = fm
            .get_metadata(&json!({"filename": "plates/plate1.gcode"}))
            .unwrap();
        assert_eq!(meta["filename"], "plates/plate1.gcode");
        assert_eq!(meta["slicer"], "OrcaSlicer");
        assert_eq!(meta["objects"][0]["name"], "cube_a_id_0_copy_0");

        // Extended `get_directory` flattens metadata + `statvfs` 64-bit disk_usage
        let dir_info = fm
            .get_directory(&json!({"path": "gcodes/plates", "extended": true}))
            .unwrap();
        assert!(dir_info["disk_usage"]["total"].as_u64().unwrap() > 0);
        assert_eq!(dir_info["files"][0]["filename"], "plate1.gcode");
        assert_eq!(dir_info["files"][0]["slicer"], "OrcaSlicer");

        // Active print guard blocks deleting AND overwriting `plates/plate1.gcode` with 403!
        fm.set_active_print_provider(Arc::new(|| Some("plates/plate1.gcode".to_string())));
        let del_err = fm
            .delete_file(&json!({"path": "gcodes/plates/plate1.gcode"}))
            .unwrap_err();
        assert_eq!(del_err.http_status, 403);
        let up_err = fm
            .begin_upload("gcodes", Some("plates"), "plate1.gcode")
            .err()
            .expect("upload over active print should fail with 403");
        assert_eq!(up_err.http_status, 403);

        // Clear active print -> delete succeeds
        fm.set_active_print_provider(Arc::new(|| None));
        fm.delete_file(&json!({"path": "gcodes/plates/plate1.gcode"}))
            .unwrap();
        assert!(!real_gcodes.join("plates/plate1.gcode").exists());

        let _ = fs::remove_dir_all(&base);
    }

    #[test]
    fn inotify_detects_direct_klipper_hark_calib_gcode_creation() {
        let base = temp_dir("inotify");
        let pdata = base.join("pdata");
        let real_gcodes = base.join("real_gcodes");
        fs::create_dir_all(&pdata).unwrap();
        fs::create_dir_all(&real_gcodes).unwrap();
        symlink(&real_gcodes, pdata.join("gcodes")).unwrap();

        let db = Database::open(&pdata).unwrap();
        let events: Arc<Mutex<Vec<(String, Value)>>> = Arc::new(Mutex::new(Vec::new()));
        let ev_clone = Arc::clone(&events);
        let notify: NotifyFn = Arc::new(move |m, v| {
            ev_clone.lock().unwrap().push((m.to_string(), v));
        });

        let fm = FileManager::new_default(&pdata, db.clone(), notify).unwrap();

        // Simulate `k2-extras/hark_calib.py` writing a calibration G-code directly to disk
        let calib_file = real_gcodes.join("calib_flow_A.gcode");
        fs::write(
            &calib_file,
            b"EXCLUDE_OBJECT_DEFINE NAME=fr_095 CENTER=130.0,130.0 POLYGON=[[115.0,115.0],[145.0,115.0],[145.0,145.0],[115.0,145.0]]\nG28\n",
        )
        .unwrap();

        let deadline = Instant::now() + Duration::from_secs(3);
        let mut saw_create = false;
        while Instant::now() < deadline {
            if events.lock().unwrap().iter().any(|(m, v)| {
                m == "notify_filelist_changed"
                    && v["item"]["path"] == "calib_flow_A.gcode"
                    && v["item"]["root"] == "gcodes"
            }) {
                saw_create = true;
                break;
            }
            thread::sleep(Duration::from_millis(25));
        }
        fm.stop();

        assert!(saw_create, "inotify did not emit notify_filelist_changed");
        let cached = db.get_raw("gcode_metadata", "calib_flow_A.gcode").unwrap();
        assert_eq!(cached["objects"][0]["name"], "fr_095");

        let _ = fs::remove_dir_all(&base);
    }
}
