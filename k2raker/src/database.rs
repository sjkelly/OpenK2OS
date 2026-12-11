//! Thread-safe JSON namespace database with Moonraker API 1.4.0 nested key semantics
//! and a pure-Rust read-only SQLite 3 B-tree importer for legacy `moonraker-sql.db`.

use std::collections::BTreeSet;
use std::fs::{self, File, OpenOptions};
use std::io::{self, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::sync::{Arc, RwLock};

use rustc_hash::{FxHashMap, FxHashSet};
use serde::{Deserialize, Serialize};
use serde_json::{json, Map, Value};

use crate::{RpcError, RpcResult};

/// Namespaces readable by external clients via `get_item` / `list`,
/// but writable/deletable only via internal Rust methods.
pub const PROTECTED_NAMESPACES: &[&str] = &["moonraker", "gcode_metadata", "history", "webcams"];

/// Namespaces completely hidden from external client read/write/list requests.
pub const FORBIDDEN_NAMESPACES: &[&str] = &["database"];

const SQLITE_HEADER_MAGIC: &[u8; 16] = b"SQLite format 3\0";
const MAX_SQLITE_RECORD_BYTES: u64 = 16 * 1024 * 1024; // 16 MiB cap per record on 512 MiB ARMv7
const MAX_BTREE_DEPTH: usize = 32;
const MAX_OVERFLOW_CHAIN: usize = 16384;

/// Moonraker namespace key specification: either a dot-separated string path
/// (`"view.tempchart.datasetSettings"`) or an explicit array of path segments
/// (`["view", "tempchart", "datasetSettings"]`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum KeySpec {
    Path(String),
    Segments(Vec<String>),
}

impl KeySpec {
    pub fn from_path(path: impl Into<String>) -> Self {
        Self::Path(path.into())
    }

    pub fn from_segments(segments: Vec<String>) -> Self {
        Self::Segments(segments)
    }

    /// Construct a single literal key segment that will NOT be split on `.`
    /// (used for `gcode_metadata` filenames such as `"3dbenchy.gcode"`).
    pub fn raw_key(key: impl Into<String>) -> Self {
        Self::Segments(vec![key.into()])
    }

    /// Parse an optional `key` field from JSON-RPC / HTTP query parameters.
    pub fn parse_optional_param(val: Option<&Value>) -> RpcResult<Option<Self>> {
        match val {
            None | Some(Value::Null) => Ok(None),
            Some(Value::String(s)) => Ok(Some(Self::Path(s.clone()))),
            Some(Value::Array(arr)) => {
                let mut segs = Vec::with_capacity(arr.len());
                for item in arr {
                    match item.as_str() {
                        Some(s) => segs.push(s.to_string()),
                        None => {
                            return Err(RpcError::bad_request(
                                "Value for argument 'key' array must contain only strings",
                            ));
                        }
                    }
                }
                Ok(Some(Self::Segments(segs)))
            }
            Some(other) => Err(RpcError::bad_request(format!(
                "Value for argument 'key' is an invalid type: {}",
                json_type_name(other)
            ))),
        }
    }

    /// Parse a required `key` field from JSON-RPC / HTTP parameters.
    pub fn parse_required_param(val: Option<&Value>) -> RpcResult<Self> {
        match Self::parse_optional_param(val)? {
            Some(spec) => Ok(spec),
            None => Err(RpcError::bad_request("Missing required argument 'key'")),
        }
    }

    /// Resolve into non-empty traversal segments matching Moonraker's `parse_namespace_key`.
    pub fn to_segments(&self) -> RpcResult<Vec<&str>> {
        match self {
            Self::Path(s) => {
                if s.is_empty() {
                    return Err(RpcError::bad_request(format!("Invalid Key Format: '{s}'")));
                }
                let parts: Vec<&str> = s.split('.').collect();
                if parts.is_empty() || parts.iter().any(|p| p.is_empty()) {
                    return Err(RpcError::bad_request(format!("Invalid Key Format: '{s}'")));
                }
                Ok(parts)
            }
            Self::Segments(v) => {
                if v.is_empty() || v.iter().any(|p| p.is_empty()) {
                    return Err(RpcError::bad_request(
                        "Invalid Key Format: empty key segment",
                    ));
                }
                Ok(v.iter().map(String::as_str).collect())
            }
        }
    }

    pub fn to_json_value(&self) -> Value {
        match self {
            Self::Path(s) => Value::String(s.clone()),
            Self::Segments(v) => Value::Array(v.iter().cloned().map(Value::String).collect()),
        }
    }
}

impl From<&str> for KeySpec {
    fn from(s: &str) -> Self {
        Self::Path(s.to_string())
    }
}

impl From<String> for KeySpec {
    fn from(s: String) -> Self {
        Self::Path(s)
    }
}

impl From<Vec<String>> for KeySpec {
    fn from(v: Vec<String>) -> Self {
        Self::Segments(v)
    }
}

fn json_type_name(v: &Value) -> &'static str {
    match v {
        Value::Null => "NoneType",
        Value::Bool(_) => "bool",
        Value::Number(_) => "number",
        Value::String(_) => "str",
        Value::Array(_) => "list",
        Value::Object(_) => "dict",
    }
}

pub fn is_protected_namespace(ns: &str) -> bool {
    PROTECTED_NAMESPACES.contains(&ns)
}

pub fn is_forbidden_namespace(ns: &str) -> bool {
    FORBIDDEN_NAMESPACES.contains(&ns)
}

fn validate_namespace_name(ns: &str) -> RpcResult<()> {
    if ns.is_empty()
        || ns.starts_with('.')
        || ns.contains('/')
        || ns.contains('\\')
        || ns.contains('\0')
        || ns.contains("..")
    {
        return Err(RpcError::bad_request(format!(
            "Invalid namespace name: '{ns}'"
        )));
    }
    Ok(())
}

struct DatabaseState {
    namespaces: FxHashMap<String, Map<String, Value>>,
}

/// Thread-safe persistent JSON namespace store under `<data_path>/database/k2raker/<ns>.json`.
#[derive(Clone)]
pub struct Database {
    data_path: PathBuf,
    db_root: PathBuf,
    k2_dir: PathBuf,
    state: Arc<RwLock<DatabaseState>>,
}

impl Database {
    /// Open (or initialize) the `k2raker` database under `<data_path>/database/k2raker`.
    /// Automatically runs one-time read-only migration from `<data_path>/database/moonraker-sql.db`
    /// if `.imported` does not yet exist.
    pub fn open(data_path: impl AsRef<Path>) -> io::Result<Self> {
        let data_path = data_path.as_ref().to_path_buf();
        let db_root = data_path.join("database");
        let k2_dir = db_root.join("k2raker");
        fs::create_dir_all(&k2_dir)?;

        let mut namespaces: FxHashMap<String, Map<String, Value>> = FxHashMap::default();
        // Pre-register protected namespaces in memory (zero disk writes until mutated).
        for &ns in PROTECTED_NAMESPACES {
            namespaces.insert(ns.to_string(), Map::new());
        }

        // Load existing `<ns>.json` files from `<data_path>/database/k2raker/`.
        for entry_res in fs::read_dir(&k2_dir)? {
            let entry = match entry_res {
                Ok(e) => e,
                Err(_) => continue,
            };
            let path = entry.path();
            if !path.is_file() {
                continue;
            }
            let fname = match path.file_name().and_then(|n| n.to_str()) {
                Some(n) => n,
                None => continue,
            };
            if fname.starts_with('.') || !fname.ends_with(".json") || fname.contains(".tmp.") {
                continue;
            }
            let ns = &fname[..fname.len() - 5];
            if validate_namespace_name(ns).is_err() || is_forbidden_namespace(ns) {
                continue;
            }
            if let Ok(bytes) = fs::read(&path) {
                if let Ok(Value::Object(map)) = serde_json::from_slice::<Value>(&bytes) {
                    namespaces.insert(ns.to_string(), map);
                }
            }
        }

        let db = Self {
            data_path,
            db_root,
            k2_dir,
            state: Arc::new(RwLock::new(DatabaseState { namespaces })),
        };
        let _ = db.import_legacy_sqlite_if_needed()?;
        Ok(db)
    }

    pub fn data_path(&self) -> &Path {
        &self.data_path
    }

    pub fn storage_dir(&self) -> &Path {
        &self.k2_dir
    }

    fn namespace_file_path(&self, namespace: &str) -> PathBuf {
        self.k2_dir.join(format!("{namespace}.json"))
    }

    /// Import legacy `<data_path>/database/moonraker-sql.db` in pure read-only mode
    /// when `<data_path>/database/k2raker/.imported` is absent.
    /// Never modifies `moonraker-sql.db` and never panics on corrupt pages.
    pub fn import_legacy_sqlite_if_needed(&self) -> io::Result<usize> {
        let marker_path = self.k2_dir.join(".imported");
        if marker_path.exists() {
            return Ok(0);
        }
        let sql_path = self.db_root.join("moonraker-sql.db");
        if !sql_path.is_file() {
            return Ok(0);
        }

        // Open strictly read-only.
        let mut file = match OpenOptions::new().read(true).open(&sql_path) {
            Ok(f) => f,
            Err(_) => return Ok(0),
        };

        let imported = parse_sqlite_from_reader(&mut file);
        let mut total_records = 0usize;

        {
            let mut guard = self.state.write().unwrap();
            for (ns, imported_map) in imported.namespaces {
                if validate_namespace_name(&ns).is_err() || is_forbidden_namespace(&ns) {
                    continue;
                }
                total_records = total_records.saturating_add(imported_map.len());
                let target = guard.namespaces.entry(ns.clone()).or_default();
                // Existing k2raker JSON keys win if any already existed; otherwise populate imported keys.
                for (k, v) in imported_map {
                    target.entry(k).or_insert(v);
                }
                if !target.is_empty() {
                    let path = self.namespace_file_path(&ns);
                    write_json_map_atomic(&path, target)?;
                }
            }

            if let Some(history_obj) = imported.history_namespace {
                let target = guard
                    .namespaces
                    .entry("history".to_string())
                    .or_default();
                if target.is_empty() && !history_obj.is_empty() {
                    total_records = total_records.saturating_add(1);
                    *target = history_obj;
                    let path = self.namespace_file_path("history");
                    write_json_map_atomic(&path, target)?;
                }
            }
        }

        write_bytes_atomic(&marker_path, b"imported=1\n")?;
        Ok(total_records)
    }

    /// `server.database.list` / `GET /server/database/list`
    pub fn list_namespaces(&self) -> Value {
        let namespaces: Vec<String> = {
            let guard = self.state.read().unwrap();
            let mut set = BTreeSet::new();
            for (ns, map) in &guard.namespaces {
                if is_forbidden_namespace(ns) {
                    continue;
                }
                if !map.is_empty() || is_protected_namespace(ns) {
                    set.insert(ns.clone());
                }
            }
            set.into_iter().collect()
        };

        let backup_dir = self.data_path.join("backup").join("database");
        let mut backups = Vec::new();
        if let Ok(rd) = fs::read_dir(&backup_dir) {
            for entry in rd.flatten() {
                if entry.path().is_file() {
                    if let Some(name) = entry.file_name().to_str() {
                        backups.push(name.to_string());
                    }
                }
            }
            backups.sort();
        }

        json!({
            "namespaces": namespaces,
            "backups": backups,
        })
    }

    /// `server.database.get_item` / `GET /server/database/item`
    pub fn get_item(&self, namespace: &str, key: Option<KeySpec>) -> RpcResult<Value> {
        validate_namespace_name(namespace)?;
        if is_forbidden_namespace(namespace) {
            return Err(RpcError::forbidden(format!(
                "Read/Write access to namespace '{namespace}' is forbidden"
            )));
        }

        let guard = self.state.read().unwrap();
        let ns_map = guard.namespaces.get(namespace).ok_or_else(|| {
            RpcError::not_found(format!("Namespace '{namespace}' not found"))
        })?;

        match key {
            None => Ok(json!({
                "namespace": namespace,
                "key": Value::Null,
                "value": Value::Object(ns_map.clone()),
            })),
            Some(spec) => {
                let segs = spec.to_segments()?;
                let val = lookup_segments(ns_map, &segs).ok_or_else(|| {
                    RpcError::not_found(format!(
                        "Key '{:?}' in namespace '{namespace}' not found",
                        spec
                    ))
                })?;
                Ok(json!({
                    "namespace": namespace,
                    "key": spec.to_json_value(),
                    "value": val,
                }))
            }
        }
    }

    /// `server.database.post_item` / `POST /server/database/item` (external client API).
    pub fn post_item(&self, namespace: &str, key: KeySpec, value: Value) -> RpcResult<Value> {
        validate_namespace_name(namespace)?;
        if is_forbidden_namespace(namespace) {
            return Err(RpcError::forbidden(format!(
                "Read/Write access to namespace '{namespace}' is forbidden"
            )));
        }
        if is_protected_namespace(namespace) {
            return Err(RpcError::forbidden(format!(
                "Write access to namespace '{namespace}' is forbidden"
            )));
        }
        self.insert_internal(namespace, &key, value)
    }

    /// `server.database.delete_item` / `DELETE /server/database/item` (external client API).
    pub fn delete_item(&self, namespace: &str, key: KeySpec) -> RpcResult<Value> {
        validate_namespace_name(namespace)?;
        if is_forbidden_namespace(namespace) {
            return Err(RpcError::forbidden(format!(
                "Read/Write access to namespace '{namespace}' is forbidden"
            )));
        }
        if is_protected_namespace(namespace) {
            return Err(RpcError::forbidden(format!(
                "Write access to namespace '{namespace}' is forbidden"
            )));
        }
        self.delete_internal(namespace, &key)
    }

    /// JSON-param convenience wrapper for `server.database.get_item`.
    pub fn rpc_get_item(&self, params: &Value) -> RpcResult<Value> {
        let namespace = params
            .get("namespace")
            .and_then(Value::as_str)
            .ok_or_else(|| RpcError::bad_request("Missing required argument 'namespace'"))?;
        let key = KeySpec::parse_optional_param(params.get("key"))?;
        self.get_item(namespace, key)
    }

    /// JSON-param convenience wrapper for `server.database.post_item`.
    pub fn rpc_post_item(&self, params: &Value) -> RpcResult<Value> {
        let namespace = params
            .get("namespace")
            .and_then(Value::as_str)
            .ok_or_else(|| RpcError::bad_request("Missing required argument 'namespace'"))?;
        let key = KeySpec::parse_required_param(params.get("key"))?;
        let value = params
            .get("value")
            .cloned()
            .ok_or_else(|| RpcError::bad_request("Missing required argument 'value'"))?;
        self.post_item(namespace, key, value)
    }

    /// JSON-param convenience wrapper for `server.database.delete_item`.
    pub fn rpc_delete_item(&self, params: &Value) -> RpcResult<Value> {
        let namespace = params
            .get("namespace")
            .and_then(Value::as_str)
            .ok_or_else(|| RpcError::bad_request("Missing required argument 'namespace'"))?;
        let key = KeySpec::parse_required_param(params.get("key"))?;
        self.delete_item(namespace, key)
    }

    // --- Internal Rust methods (can read/write protected namespaces) ---

    pub fn get_protected(&self, namespace: &str, key: Option<KeySpec>) -> Option<Value> {
        let guard = self.state.read().unwrap();
        let ns_map = guard.namespaces.get(namespace)?;
        match key {
            None => Some(Value::Object(ns_map.clone())),
            Some(spec) => {
                let segs = spec.to_segments().ok()?;
                lookup_segments(ns_map, &segs).cloned()
            }
        }
    }

    pub fn get_protected_namespace(&self, namespace: &str) -> Map<String, Value> {
        let guard = self.state.read().unwrap();
        guard.namespaces.get(namespace).cloned().unwrap_or_default()
    }

    pub fn set_protected(&self, namespace: &str, key: KeySpec, value: Value) -> RpcResult<Value> {
        validate_namespace_name(namespace)?;
        self.insert_internal(namespace, &key, value)
    }

    pub fn delete_protected(&self, namespace: &str, key: KeySpec) -> RpcResult<Value> {
        validate_namespace_name(namespace)?;
        self.delete_internal(namespace, &key)
    }

    /// Direct single-key lookup without splitting `raw_key` on `.` (for `gcode_metadata`, `webcams`, etc.).
    pub fn get_raw(&self, namespace: &str, raw_key: &str) -> Option<Value> {
        let guard = self.state.read().unwrap();
        guard.namespaces.get(namespace)?.get(raw_key).cloned()
    }

    /// Direct single-key upsert without splitting `raw_key` on `.`.
    /// Skips disk I/O completely when the stored value is unchanged.
    pub fn set_raw(&self, namespace: &str, raw_key: &str, value: Value) -> RpcResult<()> {
        validate_namespace_name(namespace)?;
        if raw_key.is_empty() {
            return Err(RpcError::bad_request("Invalid empty raw key"));
        }
        let mut guard = self.state.write().unwrap();
        let ns_map = guard.namespaces.entry(namespace.to_string()).or_default();
        if ns_map.get(raw_key) == Some(&value) {
            return Ok(());
        }
        ns_map.insert(raw_key.to_string(), value);
        let path = self.namespace_file_path(namespace);
        write_json_map_atomic(&path, ns_map)?;
        Ok(())
    }

    /// Direct single-key removal without splitting `raw_key` on `.`.
    pub fn delete_raw(&self, namespace: &str, raw_key: &str) -> Option<Value> {
        let mut guard = self.state.write().unwrap();
        let ns_map = guard.namespaces.get_mut(namespace)?;
        let removed = ns_map.remove(raw_key)?;
        let path = self.namespace_file_path(namespace);
        if ns_map.is_empty() {
            let _ = fs::remove_file(&path);
            if !is_protected_namespace(namespace) {
                guard.namespaces.remove(namespace);
            }
        } else {
            let _ = write_json_map_atomic(&path, ns_map);
        }
        Some(removed)
    }

    /// Atomically replace an entire namespace map (used by `HistoryManager` / `MetadataStorage` pruning).
    /// Performs zero disk writes if the map is identical to current state.
    pub fn replace_namespace_raw(&self, namespace: &str, new_map: Map<String, Value>) -> RpcResult<()> {
        validate_namespace_name(namespace)?;
        let mut guard = self.state.write().unwrap();
        if guard.namespaces.get(namespace) == Some(&new_map) {
            return Ok(());
        }
        let path = self.namespace_file_path(namespace);
        if new_map.is_empty() {
            let _ = fs::remove_file(&path);
            if is_protected_namespace(namespace) {
                guard.namespaces.insert(namespace.to_string(), Map::new());
            } else {
                guard.namespaces.remove(namespace);
            }
        } else {
            write_json_map_atomic(&path, &new_map)?;
            guard.namespaces.insert(namespace.to_string(), new_map);
        }
        Ok(())
    }

    fn insert_internal(&self, namespace: &str, key: &KeySpec, value: Value) -> RpcResult<Value> {
        let segs = key.to_segments()?;
        let mut guard = self.state.write().unwrap();

        // Check if value is already identical before mutating to avoid unnecessary eMMC writes.
        if let Some(existing_ns) = guard.namespaces.get(namespace) {
            if lookup_segments(existing_ns, &segs) == Some(&value) {
                return Ok(json!({
                    "namespace": namespace,
                    "key": key.to_json_value(),
                    "value": value,
                }));
            }
        }

        let ns_map = guard.namespaces.entry(namespace.to_string()).or_default();
        insert_segments(ns_map, namespace, &segs, value.clone())?;
        let path = self.namespace_file_path(namespace);
        write_json_map_atomic(&path, ns_map)?;

        Ok(json!({
            "namespace": namespace,
            "key": key.to_json_value(),
            "value": value,
        }))
    }

    fn delete_internal(&self, namespace: &str, key: &KeySpec) -> RpcResult<Value> {
        let segs = key.to_segments()?;
        let mut guard = self.state.write().unwrap();
        let ns_map = guard.namespaces.get_mut(namespace).ok_or_else(|| {
            RpcError::not_found(format!("Namespace '{namespace}' not found"))
        })?;

        let deleted = remove_segments(ns_map, &segs).ok_or_else(|| {
            RpcError::not_found(format!(
                "Key '{:?}' in namespace '{namespace}' not found",
                key
            ))
        })?;

        let path = self.namespace_file_path(namespace);
        if ns_map.is_empty() {
            let _ = fs::remove_file(&path);
            if !is_protected_namespace(namespace) {
                guard.namespaces.remove(namespace);
            }
        } else {
            write_json_map_atomic(&path, ns_map)?;
        }

        Ok(json!({
            "namespace": namespace,
            "key": key.to_json_value(),
            "value": deleted,
        }))
    }
}

fn lookup_segments<'a>(ns_map: &'a Map<String, Value>, segs: &[&str]) -> Option<&'a Value> {
    let (first, rest) = segs.split_first()?;
    let mut cur = ns_map.get(*first)?;
    for seg in rest {
        cur = cur.as_object()?.get(*seg)?;
    }
    Some(cur)
}

fn insert_segments(
    ns_map: &mut Map<String, Value>,
    namespace: &str,
    segs: &[&str],
    value: Value,
) -> RpcResult<()> {
    if segs.len() == 1 {
        ns_map.insert(segs[0].to_string(), value);
        return Ok(());
    }

    // Moonraker `database.py:1068-1075`: top-level record `segs[0]` is created or overwritten
    // with `{}` if missing or non-object, while deeper non-object intermediates error with 400.
    let root_entry = ns_map
        .entry(segs[0].to_string())
        .or_insert_with(|| Value::Object(Map::new()));
    if !root_entry.is_object() {
        *root_entry = Value::Object(Map::new());
    }

    // Validate deeper intermediate segments before mutating so partial mutations don't persist on error.
    {
        let mut check: &Value = root_entry;
        for (idx, seg) in segs[1..segs.len() - 1].iter().enumerate() {
            if let Some(obj) = check.as_object() {
                if let Some(next) = obj.get(*seg) {
                    if !next.is_object() {
                        let rpt_key = segs[..=idx + 1].join(".");
                        return Err(RpcError::bad_request(format!(
                            "Item at key '{rpt_key}' in namespace '{namespace}' is not a dictionary object, cannot insert"
                        )));
                    }
                    check = next;
                } else {
                    break;
                }
            }
        }
    }

    let mut cur_map = root_entry.as_object_mut().unwrap();
    for seg in &segs[1..segs.len() - 1] {
        let next = cur_map
            .entry((*seg).to_string())
            .or_insert_with(|| Value::Object(Map::new()));
        cur_map = next.as_object_mut().unwrap();
    }
    cur_map.insert(segs[segs.len() - 1].to_string(), value);
    Ok(())
}

fn remove_segments(ns_map: &mut Map<String, Value>, segs: &[&str]) -> Option<Value> {
    if segs.len() == 1 {
        return ns_map.remove(segs[0]);
    }

    let deleted = {
        let mut cur = ns_map.get_mut(segs[0])?.as_object_mut()?;
        for seg in &segs[1..segs.len() - 1] {
            cur = cur.get_mut(*seg)?.as_object_mut()?;
        }
        cur.remove(segs[segs.len() - 1])?
    };

    // Moonraker `database.py:1142`: if top-level record became empty `{}`, delete the record too.
    if ns_map
        .get(segs[0])
        .and_then(Value::as_object)
        .is_some_and(Map::is_empty)
    {
        ns_map.remove(segs[0]);
    }
    Some(deleted)
}

/// Atomic temp-file + `sync_all()` + `fs::rename` writer so eMMC power loss never leaves truncated JSON.
pub(crate) fn write_json_map_atomic(path: &Path, map: &Map<String, Value>) -> io::Result<()> {
    let bytes = serde_json::to_vec(&Value::Object(map.clone()))
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
    write_bytes_atomic(path, &bytes)
}

pub(crate) fn write_bytes_atomic(path: &Path, bytes: &[u8]) -> io::Result<()> {
    let parent = path.parent().ok_or_else(|| {
        io::Error::new(io::ErrorKind::InvalidInput, "target path has no parent")
    })?;
    fs::create_dir_all(parent)?;
    let fname = path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("data");

    let pid = std::process::id();
    let mut attempt = 0u32;
    let (mut file, tmp_path) = loop {
        let nonce = fastrand::u64(..);
        let candidate = parent.join(format!(".{fname}.tmp.{pid}.{nonce:016x}"));
        match OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&candidate)
        {
            Ok(f) => break (f, candidate),
            Err(e) if e.kind() == io::ErrorKind::AlreadyExists && attempt < 16 => {
                attempt += 1;
            }
            Err(e) => return Err(e),
        }
    };

    if let Err(e) = (|| -> io::Result<()> {
        file.write_all(bytes)?;
        file.sync_all()?;
        Ok(())
    })() {
        drop(file);
        let _ = fs::remove_file(&tmp_path);
        return Err(e);
    }
    drop(file);

    if let Err(e) = fs::rename(&tmp_path, path) {
        let _ = fs::remove_file(&tmp_path);
        return Err(e);
    }
    if let Ok(dir_file) = File::open(parent) {
        let _ = dir_file.sync_all();
    }
    Ok(())
}

// ============================================================================
// Pure-Rust Read-Only SQLite 3 B-tree Importer (`moonraker-sql.db`)
// ============================================================================

#[derive(Debug, Default)]
pub struct SqliteImportResult {
    pub namespaces: FxHashMap<String, Map<String, Value>>,
    pub history_namespace: Option<Map<String, Value>>,
}

#[derive(Debug, Clone)]
enum SqlVal {
    Null,
    Int(i64),
    Float(f64),
    Text(String),
    Blob(Vec<u8>),
}

impl SqlVal {
    fn as_str(&self) -> Option<&str> {
        match self {
            Self::Text(s) => Some(s.as_str()),
            Self::Blob(b) => std::str::from_utf8(b).ok(),
            _ => None,
        }
    }

    fn as_i64(&self) -> Option<i64> {
        match self {
            Self::Int(v) => Some(*v),
            Self::Float(f) => Some(*f as i64),
            _ => None,
        }
    }

    fn as_f64(&self) -> Option<f64> {
        match self {
            Self::Float(f) => Some(*f),
            Self::Int(i) => Some(*i as f64),
            _ => None,
        }
    }

    fn is_null(&self) -> bool {
        matches!(self, Self::Null)
    }
}

trait PageSource {
    fn read_at(&mut self, offset: u64, buf: &mut [u8]) -> bool;
}

impl PageSource for &[u8] {
    fn read_at(&mut self, offset: u64, buf: &mut [u8]) -> bool {
        let start = match usize::try_from(offset) {
            Ok(s) => s,
            Err(_) => return false,
        };
        let end = match start.checked_add(buf.len()) {
            Some(e) => e,
            None => return false,
        };
        if end > self.len() {
            return false;
        }
        buf.copy_from_slice(&self[start..end]);
        true
    }
}

impl PageSource for File {
    fn read_at(&mut self, offset: u64, buf: &mut [u8]) -> bool {
        if self.seek(SeekFrom::Start(offset)).is_err() {
            return false;
        }
        self.read_exact(buf).is_ok()
    }
}

#[derive(Clone, Copy)]
struct SqliteHeader {
    page_size: u32,
    usable_size: u32,
    text_encoding: u32,
}

/// Parse an in-memory SQLite 3 database image (used by unit tests and small fixtures).
pub fn parse_sqlite_bytes(mut bytes: &[u8]) -> SqliteImportResult {
    parse_sqlite_source(&mut bytes)
}

fn parse_sqlite_from_reader(file: &mut File) -> SqliteImportResult {
    parse_sqlite_source(file)
}

fn parse_sqlite_source<S: PageSource>(src: &mut S) -> SqliteImportResult {
    let mut out = SqliteImportResult::default();
    let mut hdr_buf = [0u8; 100];
    if !src.read_at(0, &mut hdr_buf) {
        return out;
    }
    let hdr = match parse_sqlite_header(&hdr_buf) {
        Some(h) => h,
        None => return out,
    };

    // Page 1 is `sqlite_schema` (`type, name, tbl_name, rootpage, sql`).
    let mut schema_rows = Vec::new();
    let mut visited = FxHashSet::default();
    collect_table_rows(src, &hdr, 1, 0, &mut visited, &mut schema_rows);

    let mut table_roots: FxHashMap<String, u32> = FxHashMap::default();
    for (_rowid, cols) in schema_rows {
        let kind = match cols.first().and_then(SqlVal::as_str) {
            Some(k) => k,
            None => continue,
        };
        if !kind.eq_ignore_ascii_case("table") {
            continue;
        }
        let name = match cols.get(1).and_then(SqlVal::as_str) {
            Some(n) => n,
            None => continue,
        };
        let root_page = match cols.get(3).and_then(SqlVal::as_i64) {
            Some(p) if p > 0 && p <= u32::MAX as i64 => p as u32,
            _ => continue,
        };
        table_roots.insert(name.to_string(), root_page);
    }

    if let Some(&ns_root) = table_roots.get("namespace_store") {
        let mut rows = Vec::new();
        let mut vis = FxHashSet::default();
        collect_table_rows(src, &hdr, ns_root, 0, &mut vis, &mut rows);
        for (_rowid, cols) in rows {
            let ns = match cols.first().and_then(SqlVal::as_str) {
                Some(s) if !s.is_empty() => s,
                _ => continue,
            };
            let key = match cols.get(1).and_then(SqlVal::as_str) {
                Some(k) if !k.is_empty() => k,
                _ => continue,
            };
            let raw_val = match cols.get(2) {
                Some(v) => v,
                None => continue,
            };
            let json_val = decode_moonraker_record_val(raw_val);
            out.namespaces
                .entry(ns.to_string())
                .or_default()
                .insert(key.to_string(), json_val);
        }
    }

    // Also import legacy `job_history` + `job_totals` tables if present in `moonraker-sql.db`.
    let has_hist_tbl = table_roots.contains_key("job_history");
    let has_totals_tbl = table_roots.contains_key("job_totals");
    if has_hist_tbl || has_totals_tbl {
        let mut totals_map = Map::new();
        totals_map.insert("total_jobs".into(), json!(0u64));
        totals_map.insert("total_time".into(), json!(0.0));
        totals_map.insert("total_print_time".into(), json!(0.0));
        totals_map.insert("total_filament_used".into(), json!(0.0));
        totals_map.insert("longest_job".into(), json!(0.0));
        totals_map.insert("longest_print".into(), json!(0.0));

        if let Some(&tot_root) = table_roots.get("job_totals") {
            let mut rows = Vec::new();
            let mut vis = FxHashSet::default();
            collect_table_rows(src, &hdr, tot_root, 0, &mut vis, &mut rows);
            for (_rowid, cols) in rows {
                if cols.first().and_then(SqlVal::as_str) != Some("history") {
                    continue;
                }
                let field = match cols.get(1).and_then(SqlVal::as_str) {
                    Some(f) => f,
                    None => continue,
                };
                let max_v = cols.get(2);
                let tot_v = cols.get(3);
                let chosen = match max_v {
                    Some(v) if !v.is_null() => Some(v),
                    _ => tot_v,
                };
                if let Some(v) = chosen {
                    if field == "total_jobs" {
                        if let Some(n) = v.as_i64() {
                            totals_map.insert(field.into(), json!(n.max(0) as u64));
                        }
                    } else if let Some(f) = v.as_f64() {
                        if f.is_finite() {
                            totals_map.insert(field.into(), json!(f));
                        }
                    }
                }
            }
        }

        let mut jobs_map = Map::new();
        let mut max_job_id = 0u64;
        if let Some(&hist_root) = table_roots.get("job_history") {
            let mut rows = Vec::new();
            let mut vis = FxHashSet::default();
            collect_table_rows(src, &hdr, hist_root, 0, &mut vis, &mut rows);
            for (rowid, cols) in rows {
                // `job_id` is `INTEGER PRIMARY KEY ASC` (alias for `rowid`, so col[0] is NULL).
                let raw_id = cols
                    .first()
                    .and_then(SqlVal::as_i64)
                    .unwrap_or(rowid);
                if raw_id <= 0 {
                    continue;
                }
                let id_u64 = raw_id as u64;
                if id_u64 > max_job_id {
                    max_job_id = id_u64;
                }
                let job_id_hex = format!("{id_u64:06X}");
                let user = cols
                    .get(1)
                    .and_then(SqlVal::as_str)
                    .unwrap_or("No User")
                    .to_string();
                let filename = cols
                    .get(2)
                    .and_then(SqlVal::as_str)
                    .unwrap_or("")
                    .to_string();
                let raw_status = cols
                    .get(3)
                    .and_then(SqlVal::as_str)
                    .unwrap_or("completed");
                let status = if raw_status == "in_progress" {
                    "interrupted"
                } else {
                    raw_status
                };
                let start_time = cols.get(4).and_then(SqlVal::as_f64).unwrap_or(0.0);
                let end_time = cols.get(5).and_then(SqlVal::as_f64);
                let print_duration = cols.get(6).and_then(SqlVal::as_f64).unwrap_or(0.0);
                let total_duration = cols.get(7).and_then(SqlVal::as_f64).unwrap_or(0.0);
                let filament_used = cols.get(8).and_then(SqlVal::as_f64).unwrap_or(0.0);
                let metadata = cols
                    .get(9)
                    .map(decode_pyjson_val)
                    .filter(Value::is_object)
                    .unwrap_or_else(|| json!({}));
                let auxiliary_data = cols
                    .get(10)
                    .map(decode_pyjson_val)
                    .filter(Value::is_array)
                    .unwrap_or_else(|| json!([]));

                jobs_map.insert(
                    job_id_hex.clone(),
                    json!({
                        "job_id": job_id_hex,
                        "user": user,
                        "filename": filename,
                        "status": status,
                        "start_time": start_time,
                        "end_time": end_time,
                        "print_duration": print_duration,
                        "total_duration": total_duration,
                        "filament_used": filament_used,
                        "metadata": metadata,
                        "auxiliary_data": auxiliary_data,
                    }),
                );
            }
        }

        if !jobs_map.is_empty() || max_job_id > 0 || totals_nonzero(&totals_map) {
            let mut hist_ns = Map::new();
            hist_ns.insert("next_job_id".into(), json!(max_job_id.saturating_add(1)));
            hist_ns.insert("job_totals".into(), Value::Object(totals_map));
            hist_ns.insert("jobs".into(), Value::Object(jobs_map));
            out.history_namespace = Some(hist_ns);
        }
    }

    out
}

fn totals_nonzero(m: &Map<String, Value>) -> bool {
    m.values().any(|v| v.as_f64().unwrap_or(0.0) > 0.0)
}

fn parse_sqlite_header(hdr: &[u8; 100]) -> Option<SqliteHeader> {
    if &hdr[0..16] != SQLITE_HEADER_MAGIC {
        return None;
    }
    let raw_ps = u16::from_be_bytes([hdr[16], hdr[17]]);
    let page_size: u32 = if raw_ps == 1 { 65536 } else { raw_ps as u32 };
    if !(512..=65536).contains(&page_size) || !page_size.is_power_of_two() {
        return None;
    }
    let reserved = hdr[20] as u32;
    if reserved >= page_size || page_size - reserved < 480 {
        return None;
    }
    let usable_size = page_size - reserved;
    let enc = u32::from_be_bytes([hdr[56], hdr[57], hdr[58], hdr[59]]);
    let text_encoding = if (1..=3).contains(&enc) { enc } else { 1 };
    Some(SqliteHeader {
        page_size,
        usable_size,
        text_encoding,
    })
}

/// Decode a SQLite 3 big-endian 1..=9 byte varint using 64-bit arithmetic (ARMv7 safe).
pub fn read_sqlite_varint(buf: &[u8]) -> Option<(u64, usize)> {
    let mut val = 0u64;
    for i in 0..8 {
        let b = *buf.get(i)?;
        val = (val << 7) | ((b & 0x7f) as u64);
        if (b & 0x80) == 0 {
            return Some((val, i + 1));
        }
    }
    let b9 = *buf.get(8)?;
    val = (val << 8) | (b9 as u64);
    Some((val, 9))
}

fn collect_table_rows<S: PageSource>(
    src: &mut S,
    hdr: &SqliteHeader,
    page_num: u32,
    depth: usize,
    visited: &mut FxHashSet<u32>,
    rows_out: &mut Vec<(i64, Vec<SqlVal>)>,
) {
    if page_num == 0 || depth > MAX_BTREE_DEPTH || !visited.insert(page_num) {
        return;
    }
    let page_offset = match (page_num as u64 - 1).checked_mul(hdr.page_size as u64) {
        Some(off) => off,
        None => return,
    };
    let mut page = vec![0u8; hdr.page_size as usize];
    if !src.read_at(page_offset, &mut page) {
        return;
    }

    let bhdr_off: usize = if page_num == 1 { 100 } else { 0 };
    let usable = hdr.usable_size as usize;
    if bhdr_off + 8 > usable || usable > page.len() {
        return;
    }

    let page_type = page[bhdr_off];
    let cell_count = u16::from_be_bytes([page[bhdr_off + 3], page[bhdr_off + 4]]) as usize;

    match page_type {
        // Interior Table B-tree page (`0x05`)
        0x05 => {
            if bhdr_off + 12 > usable {
                return;
            }
            let right_child = u32::from_be_bytes([
                page[bhdr_off + 8],
                page[bhdr_off + 9],
                page[bhdr_off + 10],
                page[bhdr_off + 11],
            ]);
            let ptr_base = bhdr_off + 12;
            let mut children = Vec::with_capacity(cell_count.min(4096) + 1);
            for i in 0..cell_count {
                let ptr_pos = match ptr_base.checked_add(i.saturating_mul(2)) {
                    Some(p) if p + 2 <= usable => p,
                    _ => break,
                };
                let cell_off = u16::from_be_bytes([page[ptr_pos], page[ptr_pos + 1]]) as usize;
                if cell_off + 4 > usable {
                    continue;
                }
                let left_child = u32::from_be_bytes([
                    page[cell_off],
                    page[cell_off + 1],
                    page[cell_off + 2],
                    page[cell_off + 3],
                ]);
                children.push(left_child);
            }
            children.push(right_child);
            // Drop `page` buffer before recursing to keep stack/heap footprint minimal on ARMv7.
            drop(page);
            for child in children {
                collect_table_rows(src, hdr, child, depth + 1, visited, rows_out);
            }
        }
        // Leaf Table B-tree page (`0x0d`)
        0x0d => {
            let ptr_base = bhdr_off + 8;
            let u = hdr.usable_size as u64;
            let max_local = u - 35;
            let min_local = ((u - 12) * 32 / 255) - 23;

            for i in 0..cell_count {
                let ptr_pos = match ptr_base.checked_add(i.saturating_mul(2)) {
                    Some(p) if p + 2 <= usable => p,
                    _ => break,
                };
                let cell_off = u16::from_be_bytes([page[ptr_pos], page[ptr_pos + 1]]) as usize;
                if cell_off >= usable {
                    continue;
                }
                let (payload_len, n1) = match read_sqlite_varint(&page[cell_off..usable]) {
                    Some(v) => v,
                    None => continue,
                };
                if payload_len > MAX_SQLITE_RECORD_BYTES {
                    continue;
                }
                let after_p = cell_off + n1;
                let (rowid_u64, n2) = match read_sqlite_varint(&page[after_p..usable]) {
                    Some(v) => v,
                    None => continue,
                };
                let rowid = rowid_u64 as i64;
                let data_start = after_p + n2;

                let payload_total = match usize::try_from(payload_len) {
                    Ok(sz) => sz,
                    Err(_) => continue,
                };

                if payload_len <= max_local {
                    let data_end = match data_start.checked_add(payload_total) {
                        Some(e) if e <= usable => e,
                        _ => continue,
                    };
                    if let Some(cols) =
                        parse_sqlite_record(&page[data_start..data_end], hdr.text_encoding)
                    {
                        rows_out.push((rowid, cols));
                    }
                } else {
                    // SQLite Table B-tree Leaf Overflow calculation (`K = M + ((P - M) % (U - 4))`).
                    let k = min_local + ((payload_len - min_local) % (u - 4));
                    let local_u64 = if k <= max_local { k } else { min_local };
                    let local_len = local_u64 as usize;
                    let ovf_ptr_off = match data_start.checked_add(local_len) {
                        Some(off) if off + 4 <= usable => off,
                        _ => continue,
                    };
                    let mut next_ovf = u32::from_be_bytes([
                        page[ovf_ptr_off],
                        page[ovf_ptr_off + 1],
                        page[ovf_ptr_off + 2],
                        page[ovf_ptr_off + 3],
                    ]);

                    let mut full_payload = Vec::with_capacity(payload_total);
                    full_payload.extend_from_slice(&page[data_start..ovf_ptr_off]);

                    let mut ovf_page_buf = vec![0u8; usable];
                    let mut chain_steps = 0usize;
                    let mut seen_ovf = FxHashSet::default();
                    let mut ok = true;

                    while full_payload.len() < payload_total {
                        if next_ovf == 0
                            || chain_steps >= MAX_OVERFLOW_CHAIN
                            || !seen_ovf.insert(next_ovf)
                        {
                            ok = false;
                            break;
                        }
                        chain_steps += 1;
                        let ovf_off = match (next_ovf as u64 - 1).checked_mul(hdr.page_size as u64)
                        {
                            Some(o) => o,
                            None => {
                                ok = false;
                                break;
                            }
                        };
                        if !src.read_at(ovf_off, &mut ovf_page_buf) || usable < 4 {
                            ok = false;
                            break;
                        }
                        next_ovf = u32::from_be_bytes([
                            ovf_page_buf[0],
                            ovf_page_buf[1],
                            ovf_page_buf[2],
                            ovf_page_buf[3],
                        ]);
                        let avail = usable - 4;
                        let need = payload_total - full_payload.len();
                        let take = avail.min(need);
                        full_payload.extend_from_slice(&ovf_page_buf[4..4 + take]);
                    }

                    if ok {
                        if let Some(cols) = parse_sqlite_record(&full_payload, hdr.text_encoding) {
                            rows_out.push((rowid, cols));
                        }
                    }
                }
            }
        }
        _ => {}
    }
}

fn parse_sqlite_record(payload: &[u8], text_encoding: u32) -> Option<Vec<SqlVal>> {
    let (hdr_len_u64, mut hdr_pos) = read_sqlite_varint(payload)?;
    let hdr_len = usize::try_from(hdr_len_u64).ok()?;
    if hdr_len > payload.len() || hdr_pos > hdr_len {
        return None;
    }

    let mut serial_types = Vec::new();
    while hdr_pos < hdr_len {
        let (st, n) = read_sqlite_varint(&payload[hdr_pos..hdr_len])?;
        serial_types.push(st);
        hdr_pos += n;
    }

    let mut body_pos = hdr_len;
    let mut cols = Vec::with_capacity(serial_types.len());
    for st in serial_types {
        let val = match st {
            0 | 10 | 11 => SqlVal::Null,
            1 => {
                let b = *payload.get(body_pos)?;
                body_pos += 1;
                SqlVal::Int((b as i8) as i64)
            }
            2 => {
                let s = payload.get(body_pos..body_pos + 2)?;
                body_pos += 2;
                SqlVal::Int(i16::from_be_bytes([s[0], s[1]]) as i64)
            }
            3 => {
                let s = payload.get(body_pos..body_pos + 3)?;
                body_pos += 3;
                let raw = ((s[0] as u32) << 16) | ((s[1] as u32) << 8) | (s[2] as u32);
                let signed = ((raw << 8) as i32) >> 8;
                SqlVal::Int(signed as i64)
            }
            4 => {
                let s = payload.get(body_pos..body_pos + 4)?;
                body_pos += 4;
                SqlVal::Int(i32::from_be_bytes([s[0], s[1], s[2], s[3]]) as i64)
            }
            5 => {
                let s = payload.get(body_pos..body_pos + 6)?;
                body_pos += 6;
                let raw = ((s[0] as u64) << 40)
                    | ((s[1] as u64) << 32)
                    | ((s[2] as u64) << 24)
                    | ((s[3] as u64) << 16)
                    | ((s[4] as u64) << 8)
                    | (s[5] as u64);
                let signed = ((raw << 16) as i64) >> 16;
                SqlVal::Int(signed)
            }
            6 => {
                let s = payload.get(body_pos..body_pos + 8)?;
                body_pos += 8;
                SqlVal::Int(i64::from_be_bytes([
                    s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7],
                ]))
            }
            7 => {
                let s = payload.get(body_pos..body_pos + 8)?;
                body_pos += 8;
                SqlVal::Float(f64::from_be_bytes([
                    s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7],
                ]))
            }
            8 => SqlVal::Int(0),
            9 => SqlVal::Int(1),
            n if n >= 12 && (n & 1) == 0 => {
                let len = usize::try_from((n - 12) / 2).ok()?;
                let end = body_pos.checked_add(len)?;
                let slice = payload.get(body_pos..end)?;
                body_pos = end;
                SqlVal::Blob(slice.to_vec())
            }
            n if n >= 13 => {
                let len = usize::try_from((n - 13) / 2).ok()?;
                let end = body_pos.checked_add(len)?;
                let slice = payload.get(body_pos..end)?;
                body_pos = end;
                SqlVal::Text(decode_sqlite_text(slice, text_encoding))
            }
            _ => return None,
        };
        cols.push(val);
    }

    Some(cols)
}

fn decode_sqlite_text(bytes: &[u8], encoding: u32) -> String {
    match encoding {
        2 => {
            let units: Vec<u16> = bytes
                .chunks_exact(2)
                .map(|c| u16::from_le_bytes([c[0], c[1]]))
                .collect();
            String::from_utf16_lossy(&units)
        }
        3 => {
            let units: Vec<u16> = bytes
                .chunks_exact(2)
                .map(|c| u16::from_be_bytes([c[0], c[1]]))
                .collect();
            String::from_utf16_lossy(&units)
        }
        _ => String::from_utf8_lossy(bytes).into_owned(),
    }
}

/// Decode a Moonraker `namespace_store.value` cell:
/// Handles Moonraker v0.9.3 `RECORD_ENCODE_FUNCS` binary `record` format (`database.py:60-78`)
/// as well as plain UTF-8 JSON text and SQLite scalar types.
fn decode_moonraker_record_val(val: &SqlVal) -> Value {
    match val {
        SqlVal::Null => Value::Null,
        SqlVal::Int(i) => json!(*i),
        SqlVal::Float(f) => serde_json::Number::from_f64(*f)
            .map(Value::Number)
            .unwrap_or(Value::Null),
        SqlVal::Text(s) => serde_json::from_str::<Value>(s)
            .unwrap_or_else(|_| Value::String(s.clone())),
        SqlVal::Blob(b) => decode_moonraker_record_bytes(b),
    }
}

fn decode_pyjson_val(val: &SqlVal) -> Value {
    match val {
        SqlVal::Text(s) => serde_json::from_str::<Value>(s).unwrap_or(Value::Null),
        SqlVal::Blob(b) => serde_json::from_slice::<Value>(b).unwrap_or(Value::Null),
        _ => Value::Null,
    }
}

pub fn decode_moonraker_record_bytes(bytes: &[u8]) -> Value {
    if bytes.is_empty() || bytes == [0x00] {
        return Value::Null;
    }
    match bytes[0] {
        b'q' if bytes.len() == 9 => {
            let v = i64::from_le_bytes([
                bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6], bytes[7], bytes[8],
            ]);
            json!(v)
        }
        b'd' if bytes.len() == 9 => {
            let f = f64::from_le_bytes([
                bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6], bytes[7], bytes[8],
            ]);
            serde_json::Number::from_f64(f)
                .map(Value::Number)
                .unwrap_or(Value::Null)
        }
        b'?' if bytes.len() == 2 => Value::Bool(bytes[1] != 0),
        b'[' | b'{' => serde_json::from_slice::<Value>(bytes)
            .unwrap_or_else(|_| Value::String(String::from_utf8_lossy(bytes).into_owned())),
        b's' => match std::str::from_utf8(&bytes[1..]) {
            Ok(s) => Value::String(s.to_string()),
            Err(_) => Value::String(String::from_utf8_lossy(&bytes[1..]).into_owned()),
        },
        _ => {
            if let Ok(v) = serde_json::from_slice::<Value>(bytes) {
                v
            } else if let Ok(s) = std::str::from_utf8(bytes) {
                Value::String(s.to_string())
            } else {
                // Basic msgpack/binary fallback without panicking
                decode_basic_msgpack(bytes)
                    .unwrap_or_else(|| Value::String(String::from_utf8_lossy(bytes).into_owned()))
            }
        }
    }
}

/// Minimal fallback decoder for legacy msgpack maps/strings/primitives if encountered.
fn decode_basic_msgpack(bytes: &[u8]) -> Option<Value> {
    fn parse_one(buf: &[u8]) -> Option<(Value, usize)> {
        let b0 = *buf.first()?;
        match b0 {
            0x00..=0x7f => Some((json!(b0 as u64), 1)),
            0xe0..=0xff => Some((json!((b0 as i8) as i64), 1)),
            0xc0 => Some((Value::Null, 1)),
            0xc2 => Some((Value::Bool(false), 1)),
            0xc3 => Some((Value::Bool(true), 1)),
            0xcc => Some((json!(*buf.get(1)? as u64), 2)),
            0xcd => {
                let s = buf.get(1..3)?;
                Some((json!(u16::from_be_bytes([s[0], s[1]])), 3))
            }
            0xce => {
                let s = buf.get(1..5)?;
                Some((json!(u32::from_be_bytes([s[0], s[1], s[2], s[3]])), 5))
            }
            0xd0 => Some((json!((*buf.get(1)? as i8) as i64), 2)),
            0xd1 => {
                let s = buf.get(1..3)?;
                Some((json!(i16::from_be_bytes([s[0], s[1]])), 3))
            }
            0xd2 => {
                let s = buf.get(1..5)?;
                Some((json!(i32::from_be_bytes([s[0], s[1], s[2], s[3]])), 5))
            }
            0xcb => {
                let s = buf.get(1..9)?;
                let f = f64::from_be_bytes([s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7]]);
                let num = serde_json::Number::from_f64(f)?;
                Some((Value::Number(num), 9))
            }
            0xa0..=0xbf => {
                let len = (b0 & 0x1f) as usize;
                let s = std::str::from_utf8(buf.get(1..1 + len)?).ok()?;
                Some((Value::String(s.to_string()), 1 + len))
            }
            0xd9 => {
                let len = *buf.get(1)? as usize;
                let s = std::str::from_utf8(buf.get(2..2 + len)?).ok()?;
                Some((Value::String(s.to_string()), 2 + len))
            }
            0xda => {
                let l = buf.get(1..3)?;
                let len = u16::from_be_bytes([l[0], l[1]]) as usize;
                let s = std::str::from_utf8(buf.get(3..3 + len)?).ok()?;
                Some((Value::String(s.to_string()), 3 + len))
            }
            0x90..=0x9f => {
                let count = (b0 & 0x0f) as usize;
                let mut pos = 1;
                let mut arr = Vec::with_capacity(count);
                for _ in 0..count {
                    let (v, used) = parse_one(buf.get(pos..)?)?;
                    arr.push(v);
                    pos += used;
                }
                Some((Value::Array(arr), pos))
            }
            0x80..=0x8f => {
                let count = (b0 & 0x0f) as usize;
                let mut pos = 1;
                let mut map = Map::new();
                for _ in 0..count {
                    let (k, u1) = parse_one(buf.get(pos..)?)?;
                    pos += u1;
                    let (v, u2) = parse_one(buf.get(pos..)?)?;
                    pos += u2;
                    map.insert(k.as_str()?.to_string(), v);
                }
                Some((Value::Object(map), pos))
            }
            _ => None,
        }
    }
    let (v, used) = parse_one(bytes)?;
    if used == bytes.len() {
        Some(v)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn temp_data_dir(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "k2raker-db-test-{tag}-{}-{:016x}",
            std::process::id(),
            fastrand::u64(..)
        ));
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn encode_varint(mut v: u64) -> Vec<u8> {
        if (v >> 56) != 0 {
            let mut out = [0u8; 9];
            out[8] = (v & 0xff) as u8;
            v >>= 8;
            for i in (0..8).rev() {
                out[i] = ((v & 0x7f) as u8) | 0x80;
                v >>= 7;
            }
            return out.to_vec();
        }
        let mut rev = Vec::new();
        rev.push((v & 0x7f) as u8);
        v >>= 7;
        while v > 0 {
            rev.push(((v & 0x7f) as u8) | 0x80);
            v >>= 7;
        }
        rev.reverse();
        rev
    }

    enum TestCol<'a> {
        Null,
        Int(i64),
        Float(f64),
        Text(&'a str),
        Blob(&'a [u8]),
    }

    fn build_sqlite_record(cols: &[TestCol<'_>]) -> Vec<u8> {
        let mut st_bytes = Vec::new();
        let mut body = Vec::new();
        for c in cols {
            match c {
                TestCol::Null => st_bytes.extend_from_slice(&encode_varint(0)),
                TestCol::Int(i) => {
                    st_bytes.extend_from_slice(&encode_varint(6));
                    body.extend_from_slice(&i.to_be_bytes());
                }
                TestCol::Float(f) => {
                    st_bytes.extend_from_slice(&encode_varint(7));
                    body.extend_from_slice(&f.to_be_bytes());
                }
                TestCol::Text(s) => {
                    let st = 13 + (s.len() as u64) * 2;
                    st_bytes.extend_from_slice(&encode_varint(st));
                    body.extend_from_slice(s.as_bytes());
                }
                TestCol::Blob(b) => {
                    let st = 12 + (b.len() as u64) * 2;
                    st_bytes.extend_from_slice(&encode_varint(st));
                    body.extend_from_slice(b);
                }
            }
        }
        // Compute header length including its own varint length.
        let mut hdr_len = st_bytes.len() + 1;
        while encode_varint(hdr_len as u64).len() + st_bytes.len() != hdr_len {
            hdr_len += 1;
        }
        let mut rec = encode_varint(hdr_len as u64);
        rec.extend_from_slice(&st_bytes);
        rec.extend_from_slice(&body);
        rec
    }

    fn write_leaf_page(
        page_buf: &mut [u8],
        bhdr_off: usize,
        cells: &[(u64, Vec<u8>)],
    ) {
        page_buf[bhdr_off] = 0x0d;
        let count = cells.len() as u16;
        page_buf[bhdr_off + 3..bhdr_off + 5].copy_from_slice(&count.to_be_bytes());
        let mut write_cursor = page_buf.len();
        for (idx, (rowid, cell_body)) in cells.iter().enumerate() {
            let _ = rowid;
            write_cursor -= cell_body.len();
            page_buf[write_cursor..write_cursor + cell_body.len()].copy_from_slice(cell_body);
            let ptr_off = bhdr_off + 8 + idx * 2;
            page_buf[ptr_off..ptr_off + 2].copy_from_slice(&(write_cursor as u16).to_be_bytes());
        }
        page_buf[bhdr_off + 5..bhdr_off + 7].copy_from_slice(&(write_cursor as u16).to_be_bytes());
    }

    fn make_local_leaf_cell(rowid: u64, record: &[u8]) -> (u64, Vec<u8>) {
        let mut cell = encode_varint(record.len() as u64);
        cell.extend_from_slice(&encode_varint(rowid));
        cell.extend_from_slice(record);
        (rowid, cell)
    }

    #[test]
    fn nested_dot_and_array_keys_and_protection() {
        let dir = temp_data_dir("nested");
        let db = Database::open(&dir).unwrap();

        // Dot-path insert creates nested objects automatically.
        let res = db
            .post_item(
                "mainsail",
                KeySpec::from_path("view.tempchart.datasetSettings"),
                json!({"extruder": {"color": "#FF5500"}}),
            )
            .unwrap();
        assert_eq!(res["namespace"], "mainsail");
        assert_eq!(res["key"], "view.tempchart.datasetSettings");

        // Array-path lookup traverses the exact same nested objects.
        let got = db
            .get_item(
                "mainsail",
                Some(KeySpec::from_segments(vec![
                    "view".into(),
                    "tempchart".into(),
                    "datasetSettings".into(),
                    "extruder".into(),
                ])),
            )
            .unwrap();
        assert_eq!(got["value"], json!({"color": "#FF5500"}));

        // Omitting key returns full namespace object with `"key": null`.
        let whole = db.get_item("mainsail", None).unwrap();
        assert!(whole["key"].is_null());
        assert_eq!(
            whole["value"]["view"]["tempchart"]["datasetSettings"]["extruder"]["color"],
            "#FF5500"
        );

        // `lane_data` + hyphenated `helix-screen` writable by clients.
        db.post_item("lane_data", KeySpec::from_path("lane1"), json!({"material": "PLA"}))
            .unwrap();
        db.post_item("helix-screen", KeySpec::from_path("theme"), json!("dark"))
            .unwrap();
        let list = db.list_namespaces();
        let ns_arr = list["namespaces"].as_array().unwrap();
        assert!(ns_arr.contains(&json!("mainsail")));
        assert!(ns_arr.contains(&json!("lane_data")));
        assert!(ns_arr.contains(&json!("helix-screen")));

        // Delete returns the deleted value and drops empty namespaces.
        let del = db
            .delete_item("helix-screen", KeySpec::from_path("theme"))
            .unwrap();
        assert_eq!(del["value"], json!("dark"));
        assert!(db.get_item("helix-screen", None).is_err());

        // Protected namespaces reject external writes/deletes with 403, but allow internal mutation & external read.
        for &prot in PROTECTED_NAMESPACES {
            let err = db
                .post_item(prot, KeySpec::from_path("foo"), json!(1))
                .unwrap_err();
            assert_eq!(err.http_status, 403);
        }
        db.set_raw("gcode_metadata", "3dbenchy.v2.gcode", json!({"size": 12345}))
            .unwrap();
        let meta_all = db.get_item("gcode_metadata", None).unwrap();
        assert_eq!(meta_all["value"]["3dbenchy.v2.gcode"]["size"], 12345);
        assert_eq!(
            db.get_item(
                "gcode_metadata",
                Some(KeySpec::raw_key("3dbenchy.v2.gcode"))
            )
            .unwrap()["value"]["size"],
            12345
        );

        // Reopen from disk and confirm persistence.
        let db2 = Database::open(&dir).unwrap();
        assert_eq!(
            db2.get_item("lane_data", Some(KeySpec::from_path("lane1")))
                .unwrap()["value"]["material"],
            "PLA"
        );
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn sqlite_multi_page_interior_and_overflow_btree_import() {
        let dir = temp_data_dir("sqlite");
        let db_folder = dir.join("database");
        fs::create_dir_all(&db_folder).unwrap();

        // Build a real 6-page 4096-byte/page SQLite 3 database:
        // Page 1: sqlite_schema (points `namespace_store` -> root page 2, `job_history` -> page 6)
        // Page 2: Interior Table B-tree (`0x05`) splitting left child = page 3, right child = page 4
        // Page 3: Leaf Table B-tree (`0x0d`) with Moonraker `record` BLOBs (`s`, `q`, `d`, `?`, `{`)
        // Page 4: Leaf Table B-tree (`0x0d`) with a 7000-byte `mainsail` JSON record spilling onto Overflow Page 5!
        // Page 5: Overflow page (`next = 0` + remainder of 7000-byte JSON)
        // Page 6: Leaf Table B-tree (`0x0d`) for `job_history` (`in_progress` -> `interrupted` migration)
        let page_size = 4096usize;
        let mut image = vec![0u8; page_size * 6];

        // SQLite 100-byte header on Page 1
        image[0..16].copy_from_slice(SQLITE_HEADER_MAGIC);
        image[16..18].copy_from_slice(&(page_size as u16).to_be_bytes());
        image[18] = 1;
        image[19] = 1;
        image[20] = 0; // reserved = 0
        image[56..60].copy_from_slice(&1u32.to_be_bytes()); // UTF-8

        // Page 1: sqlite_schema leaf cells
        let schema1 = build_sqlite_record(&[
            TestCol::Text("table"),
            TestCol::Text("namespace_store"),
            TestCol::Text("namespace_store"),
            TestCol::Int(2),
            TestCol::Text("CREATE TABLE namespace_store (namespace TEXT, key TEXT, value record)"),
        ]);
        let schema2 = build_sqlite_record(&[
            TestCol::Text("table"),
            TestCol::Text("job_history"),
            TestCol::Text("job_history"),
            TestCol::Int(6),
            TestCol::Text("CREATE TABLE job_history (...)"),
        ]);
        write_leaf_page(
            &mut image[0..page_size],
            100,
            &[
                make_local_leaf_cell(1, &schema1),
                make_local_leaf_cell(2, &schema2),
            ],
        );

        // Page 2: Interior Table B-tree (`0x05`) -> left child page 3 (max rowid 10), right child page 4
        {
            let p2 = &mut image[page_size..page_size * 2];
            p2[0] = 0x05;
            p2[3..5].copy_from_slice(&1u16.to_be_bytes()); // 1 interior cell
            p2[8..12].copy_from_slice(&4u32.to_be_bytes()); // right_child = page 4
            let mut icell = Vec::new();
            icell.extend_from_slice(&3u32.to_be_bytes()); // left_child = page 3
            icell.extend_from_slice(&encode_varint(10)); // key rowid = 10
            let cell_off = page_size - icell.len();
            p2[cell_off..].copy_from_slice(&icell);
            p2[5..7].copy_from_slice(&(cell_off as u16).to_be_bytes());
            p2[12..14].copy_from_slice(&(cell_off as u16).to_be_bytes());
        }

        // Page 3: Leaf Table B-tree with Moonraker binary `record` encodings
        {
            let mut str_rec = vec![b's'];
            str_rec.extend_from_slice(b"test-instance-uuid");
            let mut int_rec = vec![b'q'];
            int_rec.extend_from_slice(&42i64.to_le_bytes());
            let mut float_rec = vec![b'd'];
            float_rec.extend_from_slice(&3.5f64.to_le_bytes());
            let bool_rec = [b'?', 1u8];
            let lane_json = br#"{"lane":"0","name":"Hyper PLA","material":"PLA","nozzle_temp":220}"#;

            let c1 = make_local_leaf_cell(
                1,
                &build_sqlite_record(&[
                    TestCol::Text("moonraker"),
                    TestCol::Text("instance_id"),
                    TestCol::Blob(&str_rec),
                ]),
            );
            let c2 = make_local_leaf_cell(
                2,
                &build_sqlite_record(&[
                    TestCol::Text("maintenance"),
                    TestCol::Text("count"),
                    TestCol::Blob(&int_rec),
                ]),
            );
            let c3 = make_local_leaf_cell(
                3,
                &build_sqlite_record(&[
                    TestCol::Text("maintenance"),
                    TestCol::Text("hours"),
                    TestCol::Blob(&float_rec),
                ]),
            );
            let c4 = make_local_leaf_cell(
                4,
                &build_sqlite_record(&[
                    TestCol::Text("maintenance"),
                    TestCol::Text("armed"),
                    TestCol::Blob(&bool_rec),
                ]),
            );
            let c5 = make_local_leaf_cell(
                5,
                &build_sqlite_record(&[
                    TestCol::Text("lane_data"),
                    TestCol::Text("lane1"),
                    TestCol::Blob(lane_json),
                ]),
            );
            write_leaf_page(&mut image[page_size * 2..page_size * 3], 0, &[c1, c2, c3, c4, c5]);
        }

        // Page 4 + Overflow Page 5: Large >4KiB `mainsail` JSON record
        {
            let big_pad = "x".repeat(6500);
            let big_json = serde_json::to_vec(&json!({
                "tempchart": {"datasetSettings": {"extruder": {"color": "#123456"}}},
                "large_notes": big_pad,
            }))
            .unwrap();
            let full_rec = build_sqlite_record(&[
                TestCol::Text("mainsail"),
                TestCol::Text("view"),
                TestCol::Blob(&big_json),
            ]);
            let p = full_rec.len() as u64;
            let u = page_size as u64;
            let x = u - 35;
            let m = ((u - 12) * 32 / 255) - 23;
            let k = m + ((p - m) % (u - 4));
            let local_len = (if k <= x { k } else { m }) as usize;
            assert!(p > x);

            let mut leaf_cell = encode_varint(p);
            leaf_cell.extend_from_slice(&encode_varint(20)); // rowid 20
            leaf_cell.extend_from_slice(&full_rec[..local_len]);
            leaf_cell.extend_from_slice(&5u32.to_be_bytes()); // overflow page = 5

            write_leaf_page(
                &mut image[page_size * 3..page_size * 4],
                0,
                &[(20, leaf_cell)],
            );

            // Page 5: overflow page `[0u32 next_page] + remaining bytes`
            let rem = &full_rec[local_len..];
            assert!(rem.len() <= page_size - 4);
            let p5 = &mut image[page_size * 4..page_size * 5];
            p5[0..4].copy_from_slice(&0u32.to_be_bytes());
            p5[4..4 + rem.len()].copy_from_slice(rem);
        }

        // Page 6: `job_history` leaf page with rowid = 9 (`000009`)
        {
            let hist_rec = build_sqlite_record(&[
                TestCol::Null, // INTEGER PRIMARY KEY aliases rowid 9!
                TestCol::Text("_TRUSTED_USER_"),
                TestCol::Text("benchy.gcode"),
                TestCol::Text("in_progress"),
                TestCol::Float(1700000000.0),
                TestCol::Null,
                TestCol::Float(120.5),
                TestCol::Float(140.0),
                TestCol::Float(450.25),
                TestCol::Text(r#"{"slicer":"OrcaSlicer"}"#),
                TestCol::Text("[]"),
                TestCol::Text("default"),
            ]);
            write_leaf_page(
                &mut image[page_size * 5..page_size * 6],
                0,
                &[make_local_leaf_cell(9, &hist_rec)],
            );
        }

        let sql_path = db_folder.join("moonraker-sql.db");
        fs::write(&sql_path, &image).unwrap();

        let db = Database::open(&dir).unwrap();
        // Verify moonraker-sql.db was NOT modified byte-for-byte!
        assert_eq!(fs::read(&sql_path).unwrap(), image);
        assert!(dir.join("database/k2raker/.imported").is_file());

        assert_eq!(
            db.get_item("moonraker", Some(KeySpec::from_path("instance_id")))
                .unwrap()["value"],
            json!("test-instance-uuid")
        );
        assert_eq!(
            db.get_item("maintenance", Some(KeySpec::from_path("count")))
                .unwrap()["value"],
            json!(42)
        );
        assert_eq!(
            db.get_item("maintenance", Some(KeySpec::from_path("hours")))
                .unwrap()["value"],
            json!(3.5)
        );
        assert_eq!(
            db.get_item("maintenance", Some(KeySpec::from_path("armed")))
                .unwrap()["value"],
            json!(true)
        );
        assert_eq!(
            db.get_item("lane_data", Some(KeySpec::from_path("lane1.name")))
                .unwrap()["value"],
            json!("Hyper PLA")
        );
        // Overflow record (>4 KiB) decoded cleanly!
        assert_eq!(
            db.get_item(
                "mainsail",
                Some(KeySpec::from_path(
                    "view.tempchart.datasetSettings.extruder.color"
                ))
            )
            .unwrap()["value"],
            json!("#123456")
        );
        assert_eq!(
            db.get_item("mainsail", Some(KeySpec::from_path("view.large_notes")))
                .unwrap()["value"]
                .as_str()
                .unwrap()
                .len(),
            6500
        );

        // History table imported with rowid 9 -> "000009" and `in_progress` -> `interrupted`!
        let hist = db.get_protected_namespace("history");
        assert_eq!(hist["next_job_id"], json!(10));
        assert_eq!(hist["jobs"]["000009"]["status"], json!("interrupted"));
        assert_eq!(hist["jobs"]["000009"]["filename"], json!("benchy.gcode"));

        // Corrupt bytes never panic.
        let _ = parse_sqlite_bytes(b"SQLite format 3\0corrupt_short_bytes");
        let _ = fs::remove_dir_all(&dir);
    }
}
