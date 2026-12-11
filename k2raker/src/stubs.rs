//! Offline-clean `[update_manager]`, `[announcements]`, `machine.device_power`,
//! and `/access/*` (`AccessManager`) implementations for `k2raker`.
//!
//! Performs zero outbound network requests (no GitHub API or RSS polling).

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use data_encoding::{BASE64URL_NOPAD, HEXLOWER};
use rustc_hash::FxHashMap;
use serde::Deserialize;
use serde_json::{json, Map, Value};

use crate::{RpcError, RpcResult, MOONRAKER_VERSION};

/// Key inside the protected `"moonraker"` database namespace used to persist the API key.
pub const DB_API_KEY_PATH: &str = "api_key";

/// Expiry duration for `/access/oneshot_token` tokens (20 seconds).
pub const ONESHOT_TOKEN_TTL: Duration = Duration::from_secs(20);

/// Maximum number of unexpired oneshot tokens stored in memory simultaneously.
const MAX_ACTIVE_ONESHOT_TOKENS: usize = 256;

// ============================================================================
// Offline `[update_manager]`
// ============================================================================

#[derive(Debug, Deserialize)]
struct ReleaseInfoJson {
    project_name: Option<String>,
    project_owner: Option<String>,
    version: Option<String>,
}

/// Offline-clean `[update_manager]` reading installed bundle & UI versions from disk
/// with zero network calls.
#[derive(Debug, Clone)]
pub struct UpdateManagerStub {
    pub bundle_root: PathBuf,
    pub helix_root: PathBuf,
    pub channel: String,
}

impl Default for UpdateManagerStub {
    fn default() -> Self {
        Self {
            bundle_root: PathBuf::from("/opt/k2-openklipper"),
            helix_root: PathBuf::from("/opt/helixscreen"),
            channel: "dev".to_string(),
        }
    }
}

impl UpdateManagerStub {
    pub fn new(channel: impl Into<String>) -> Self {
        let ch = channel.into();
        Self {
            channel: if ch.is_empty() {
                "dev".to_string()
            } else {
                ch
            },
            ..Self::default()
        }
    }

    pub fn with_roots(
        bundle_root: PathBuf,
        helix_root: PathBuf,
        channel: impl Into<String>,
    ) -> Self {
        let ch = channel.into();
        Self {
            bundle_root,
            helix_root,
            channel: if ch.is_empty() {
                "dev".to_string()
            } else {
                ch
            },
        }
    }

    fn build_app_entry(
        &self,
        name: &str,
        owner: &str,
        repo_name: &str,
        version: &str,
        configured_type: &str,
    ) -> Value {
        json!({
            "channel": self.channel,
            "debug_enabled": false,
            "channel_invalid": false,
            "is_valid": true,
            "configured_type": configured_type,
            "info_tags": [],
            "name": name,
            "repo_name": repo_name,
            "owner": owner,
            "version": version,
            "remote_version": version,
            "rollback_version": version,
            "last_error": "",
            "warnings": [],
            "anomalies": [],
        })
    }

    fn read_trimmed(path: &Path) -> Option<String> {
        fs::read_to_string(path)
            .ok()
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty())
    }

    fn read_release_info(path: &Path) -> Option<(String, String, String)> {
        let raw = fs::read_to_string(path).ok()?;
        let parsed: ReleaseInfoJson = serde_json::from_str(&raw).ok()?;
        let ver = parsed.version?.trim().to_string();
        if ver.is_empty() {
            return None;
        }
        let name = parsed
            .project_name
            .unwrap_or_else(|| "unknown".to_string());
        let owner = parsed
            .project_owner
            .unwrap_or_else(|| "grant0013".to_string());
        Some((owner, name, ver))
    }

    /// `GET /machine/update/status` & `POST /machine/update/refresh` (`machine.update.status`).
    pub fn status(&self) -> Value {
        let mut vinfo = Map::new();

        let okl_ver = Self::read_trimmed(&self.bundle_root.join("VERSION"));
        if let Some(ref ver) = okl_ver {
            vinfo.insert(
                "k2-openklipper".to_string(),
                self.build_app_entry(
                    "k2-openklipper",
                    "grant0013",
                    "K2-OpenKlipper",
                    ver,
                    "zip",
                ),
            );
        }

        let klipper_ver = Self::read_trimmed(&self.bundle_root.join("klippy/.version"))
            .or_else(|| okl_ver.clone())
            .unwrap_or_else(|| "d7cea5b".to_string());
        vinfo.insert(
            "klipper".to_string(),
            self.build_app_entry("klipper", "Klipper3d", "klipper", &klipper_ver, "zip"),
        );

        vinfo.insert(
            "moonraker".to_string(),
            self.build_app_entry(
                "moonraker",
                "grant0013",
                "K2-OpenKlipper",
                MOONRAKER_VERSION,
                "zip",
            ),
        );

        let mainsail_rinfo = self.bundle_root.join("mainsail/release_info.json");
        if let Some((owner, repo, ver)) = Self::read_release_info(&mainsail_rinfo) {
            vinfo.insert(
                "mainsail".to_string(),
                self.build_app_entry("mainsail", &owner, &repo, &ver, "web"),
            );
        } else if let Some(ver) = Self::read_trimmed(&self.bundle_root.join("mainsail/.version")) {
            vinfo.insert(
                "mainsail".to_string(),
                self.build_app_entry("mainsail", "grant0013", "mainsail", &ver, "web"),
            );
        }

        let helix_rinfo = self.helix_root.join("release_info.json");
        if let Some((owner, repo, ver)) = Self::read_release_info(&helix_rinfo) {
            vinfo.insert(
                "helixscreen".to_string(),
                self.build_app_entry("helixscreen", &owner, &repo, &ver, "zip"),
            );
        }

        json!({
            "busy": false,
            "github_rate_limit": Value::Null,
            "github_requests_remaining": Value::Null,
            "github_limit_reset_time": Value::Null,
            "version_info": Value::Object(vinfo),
        })
    }

    pub fn refresh(&self) -> Value {
        self.status()
    }

    pub fn reject_update(&self, target: &str) -> RpcResult<Value> {
        Err(RpcError::bad_request(format!(
            "Offline declarative OS: update '{target}' via K2-OpenKlipper A/B OTA image"
        )))
    }
}

// ============================================================================
// Offline `[announcements]`
// ============================================================================

/// Offline-clean `[announcements]` component returning empty entries with zero RSS requests.
pub struct AnnouncementsStub {
    configured_feeds: Vec<String>,
    feeds: Mutex<Vec<String>>,
}

impl Default for AnnouncementsStub {
    fn default() -> Self {
        Self::new(vec!["mainsail".to_string()])
    }
}

impl AnnouncementsStub {
    pub fn new(subscriptions: Vec<String>) -> Self {
        let mut list = Vec::new();
        for s in subscriptions {
            let clean = s.trim().to_ascii_lowercase();
            if !clean.is_empty() && !list.contains(&clean) {
                list.push(clean);
            }
        }
        if list.is_empty() {
            list.push("mainsail".to_string());
        }
        Self {
            configured_feeds: list.clone(),
            feeds: Mutex::new(list),
        }
    }

    fn current_feeds(&self) -> Vec<String> {
        self.feeds
            .lock()
            .map(|g| g.clone())
            .unwrap_or_else(|_| vec!["mainsail".to_string()])
    }

    /// `GET /server/announcements/list` (`server.announcements.list`).
    pub fn list(&self, _include_dismissed: bool) -> Value {
        json!({
            "entries": [],
            "feeds": self.current_feeds(),
        })
    }

    /// `POST /server/announcements/update` (`server.announcements.update`).
    pub fn update(&self) -> Value {
        json!({
            "entries": [],
            "modified": false,
        })
    }

    /// `POST /server/announcements/dismiss` (`server.announcements.dismiss`).
    pub fn dismiss(&self, entry_id: &str, _wake_time: Option<u64>) -> RpcResult<Value> {
        if entry_id.trim().is_empty() {
            return Err(RpcError::bad_request("Missing 'entry_id'"));
        }
        Ok(json!({
            "entry_id": entry_id,
        }))
    }

    /// `GET /server/announcements/feeds` (`server.announcements.feeds`).
    pub fn feeds(&self) -> Value {
        json!({
            "feeds": self.current_feeds(),
        })
    }

    /// `POST /server/announcements/feed` (`server.announcements.post_feed`).
    pub fn post_feed(&self, raw_name: &str) -> RpcResult<Value> {
        let name = raw_name.trim().to_ascii_lowercase();
        if name.is_empty() {
            return Err(RpcError::bad_request("Missing feed 'name'"));
        }
        let mut guard = self
            .feeds
            .lock()
            .map_err(|_| RpcError::internal("Announcements lock poisoned"))?;
        let action = if guard.contains(&name) {
            "skipped"
        } else {
            guard.push(name.clone());
            "added"
        };
        Ok(json!({
            "feed": name,
            "action": action,
        }))
    }

    /// `DELETE /server/announcements/feed` (`server.announcements.delete_feed`).
    pub fn delete_feed(&self, raw_name: &str) -> RpcResult<Value> {
        let name = raw_name.trim().to_ascii_lowercase();
        if name.is_empty() {
            return Err(RpcError::bad_request("Missing feed 'name'"));
        }
        if self.configured_feeds.contains(&name) {
            return Err(RpcError::bad_request(format!(
                "Feed '{name}' exists in the configuration, cannot remove"
            )));
        }
        let mut guard = self
            .feeds
            .lock()
            .map_err(|_| RpcError::internal("Announcements lock poisoned"))?;
        if let Some(idx) = guard.iter().position(|x| x == &name) {
            guard.remove(idx);
            Ok(json!({
                "feed": name,
                "action": "removed",
            }))
        } else {
            Err(RpcError::bad_request(format!("Feed '{name}' not stored")))
        }
    }
}

// ============================================================================
// `machine.device_power` stub
// ============================================================================

/// Minimal `[power]` stub returning `{"devices": []}` so Mainsail `server/power/init`
/// completes cleanly with zero 404 console errors.
#[derive(Debug, Clone, Copy, Default)]
pub struct DevicePowerStub;

impl DevicePowerStub {
    pub fn devices(&self) -> Value {
        Self::list_devices()
    }

    pub fn status(&self) -> Value {
        Self::get_status()
    }

    pub fn list_devices() -> Value {
        json!({ "devices": [] })
    }

    pub fn get_status() -> Value {
        json!({ "devices": [] })
    }

    pub fn device_action(device: &str) -> RpcResult<Value> {
        Err(RpcError::not_found(format!(
            "No valid device named {device}"
        )))
    }
}

// ============================================================================
// `/access/*` (`AccessManager`)
// ============================================================================

fn generate_random_hex_16bytes() -> String {
    let mut bytes = [0u8; 16];
    for b in &mut bytes {
        *b = fastrand::u8(..);
    }
    HEXLOWER.encode(&bytes)
}

fn generate_oneshot_token_str() -> String {
    let mut bytes = [0u8; 24];
    for b in &mut bytes {
        *b = fastrand::u8(..);
    }
    BASE64URL_NOPAD.encode(&bytes)
}

fn constant_time_eq_ignore_ascii_case(a: &[u8], b: &[u8]) -> bool {
    if a.len() != b.len() || a.is_empty() {
        return false;
    }
    let mut diff = 0u8;
    for (&x, &y) in a.iter().zip(b.iter()) {
        diff |= x.to_ascii_lowercase() ^ y.to_ascii_lowercase();
    }
    diff == 0
}

fn constant_time_eq(a: &[u8], b: &[u8]) -> bool {
    if a.len() != b.len() || a.is_empty() {
        return false;
    }
    let mut diff = 0u8;
    for (&x, &y) in a.iter().zip(b.iter()) {
        diff |= x ^ y;
    }
    diff == 0
}

/// Callback invoked whenever `AccessManager` generates or rotates the API key,
/// allowing persistence into the protected `"moonraker"` database namespace.
pub type PersistApiKeyFn = Arc<dyn Fn(&str) + Send + Sync>;

/// `/access/*` authorization & token manager.
pub struct AccessManager {
    force_logins: bool,
    ttl: Duration,
    api_key: Mutex<String>,
    oneshot_tokens: Mutex<FxHashMap<String, Instant>>,
    persist_api_key: Option<PersistApiKeyFn>,
}

impl AccessManager {
    /// Construct an `AccessManager`.
    ///
    /// If `initial_api_key` (loaded from the `"moonraker"` protected DB namespace) is `None`
    /// or empty, generates a fresh 32-hex API key and immediately calls `persist_api_key`.
    pub fn new(
        force_logins: bool,
        initial_api_key: Option<String>,
        persist_api_key: Option<PersistApiKeyFn>,
    ) -> Self {
        Self::with_ttl(
            force_logins,
            ONESHOT_TOKEN_TTL,
            initial_api_key,
            persist_api_key,
        )
    }

    pub fn with_ttl(
        force_logins: bool,
        ttl: Duration,
        initial_api_key: Option<String>,
        persist_api_key: Option<PersistApiKeyFn>,
    ) -> Self {
        let existing = initial_api_key
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty());
        let key = match existing {
            Some(k) => k,
            None => {
                let generated = generate_random_hex_16bytes();
                if let Some(ref save) = persist_api_key {
                    save(&generated);
                }
                generated
            }
        };

        Self {
            force_logins,
            ttl,
            api_key: Mutex::new(key),
            oneshot_tokens: Mutex::new(FxHashMap::default()),
            persist_api_key,
        }
    }

    pub fn default_unpersisted(force_logins: bool) -> Self {
        Self::new(force_logins, None, None)
    }

    pub fn force_logins(&self) -> bool {
        self.force_logins
    }

    /// `GET /access/info` (`access.info`).
    pub fn info(&self, is_trusted: bool) -> Value {
        json!({
            "default_source": "moonraker",
            "available_sources": ["moonraker"],
            "login_required": self.force_logins,
            "trusted": is_trusted,
        })
    }

    /// `GET /access/api_key` (`access.api_key`).
    pub fn get_api_key(&self) -> String {
        self.api_key
            .lock()
            .map(|g| g.clone())
            .unwrap_or_default()
    }

    /// `POST /access/api_key` (`access.post_api_key`): rotates and persists a new 32-hex API key.
    pub fn reset_api_key(&self) -> String {
        let next = generate_random_hex_16bytes();
        if let Ok(mut guard) = self.api_key.lock() {
            *guard = next.clone();
        }
        if let Some(ref save) = self.persist_api_key {
            save(&next);
        }
        next
    }

    /// Constant-time verification of an `X-Api-Key` header or `api_key` param.
    pub fn verify_api_key(&self, candidate: &str) -> bool {
        let cand = candidate.trim();
        if cand.is_empty() {
            return false;
        }
        let Ok(guard) = self.api_key.lock() else {
            return false;
        };
        constant_time_eq_ignore_ascii_case(guard.as_bytes(), cand.as_bytes())
    }

    /// `GET /access/oneshot_token` (`access.oneshot_token`): issues a 20s-expiry oneshot token.
    pub fn issue_oneshot_token(&self) -> String {
        let now = Instant::now();
        let token = generate_oneshot_token_str();
        if let Ok(mut map) = self.oneshot_tokens.lock() {
            let ttl = self.ttl;
            map.retain(|_, &mut issued_at| now.saturating_duration_since(issued_at) < ttl);
            if map.len() >= MAX_ACTIVE_ONESHOT_TOKENS {
                if let Some(oldest_key) = map
                    .iter()
                    .min_by_key(|(_, &ts)| ts)
                    .map(|(k, _)| k.clone())
                {
                    map.remove(&oldest_key);
                }
            }
            map.insert(token.clone(), now);
        }
        token
    }

    /// Validate and consume a oneshot token (`?token=` / `?oneshot=`).
    /// Returns `true` iff the token existed and has not passed its 20s expiry.
    pub fn consume_oneshot_token(&self, candidate: &str) -> bool {
        self.check_oneshot_token(candidate, true)
    }

    /// Validate a oneshot token without consuming it.
    pub fn peek_oneshot_token(&self, candidate: &str) -> bool {
        self.check_oneshot_token(candidate, false)
    }

    fn check_oneshot_token(&self, candidate: &str, consume: bool) -> bool {
        let cand = candidate.trim();
        if cand.is_empty() {
            return false;
        }
        let now = Instant::now();
        let Ok(mut map) = self.oneshot_tokens.lock() else {
            return false;
        };
        let ttl = self.ttl;
        map.retain(|_, &mut issued_at| now.saturating_duration_since(issued_at) < ttl);

        let matched_key = map
            .keys()
            .find(|k| constant_time_eq(k.as_bytes(), cand.as_bytes()))
            .cloned();

        match matched_key {
            Some(k) => {
                if consume {
                    map.remove(&k);
                }
                true
            }
            None => false,
        }
    }

    /// `GET /access/user` (`access.get_user`).
    pub fn current_user(&self, username: Option<&str>) -> Value {
        json!({
            "username": username.unwrap_or("_TRUSTED_USER_"),
            "source": "moonraker",
            "created_on": 0.0,
        })
    }

    /// `GET /access/users/list` (`access.users.list`).
    pub fn list_users(&self) -> Value {
        json!({
            "users": [],
        })
    }

    /// `POST /access/user` stub.
    pub fn create_user_stub(&self, username: &str) -> RpcResult<Value> {
        let u = username.trim();
        if u.is_empty() {
            return Err(RpcError::bad_request("Missing 'username'"));
        }
        let tok = self.issue_oneshot_token();
        Ok(json!({
            "username": u,
            "token": tok,
            "refresh_token": tok,
            "action": "user_created",
            "source": "moonraker",
        }))
    }

    /// `DELETE /access/user` stub.
    pub fn delete_user_stub(&self, username: &str) -> RpcResult<Value> {
        let u = username.trim();
        if u.is_empty() {
            return Err(RpcError::bad_request("Missing 'username'"));
        }
        Ok(json!({
            "username": u,
            "action": "user_deleted",
        }))
    }

    /// `POST /access/login` stub.
    pub fn login_stub(&self, username: Option<&str>) -> Value {
        let u = username.unwrap_or("_TRUSTED_USER_");
        let tok = self.issue_oneshot_token();
        json!({
            "username": u,
            "token": tok,
            "refresh_token": tok,
            "action": "user_logged_in",
            "source": "moonraker",
        })
    }

    /// `POST /access/logout` stub.
    pub fn logout_stub(&self, username: Option<&str>) -> Value {
        json!({
            "username": username.unwrap_or("_TRUSTED_USER_"),
            "action": "user_logged_out",
        })
    }

    /// `POST /access/refresh_jwt` stub.
    pub fn refresh_jwt_stub(&self, username: Option<&str>) -> Value {
        let tok = self.issue_oneshot_token();
        json!({
            "username": username.unwrap_or("_TRUSTED_USER_"),
            "token": tok,
            "source": "moonraker",
            "action": "user_jwt_refresh",
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU64, Ordering};
    use std::thread;

    static STUB_TEST_SEQ: AtomicU64 = AtomicU64::new(1);

    struct TempDir {
        path: PathBuf,
    }

    impl TempDir {
        fn new(tag: &str) -> Self {
            let n = STUB_TEST_SEQ.fetch_add(1, Ordering::Relaxed);
            let p = std::env::temp_dir().join(format!(
                "k2raker_stubs_{tag}_{}_{n}",
                std::process::id()
            ));
            let _ = fs::remove_dir_all(&p);
            fs::create_dir_all(&p).unwrap();
            Self { path: p }
        }
    }

    impl Drop for TempDir {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.path);
        }
    }

    #[test]
    fn test_offline_update_manager_reads_bundle_and_helix_versions() {
        let td = TempDir::new("upd");
        let bundle = td.path.join("k2-openklipper");
        let helix = td.path.join("helixscreen");
        fs::create_dir_all(bundle.join("klippy")).unwrap();
        fs::create_dir_all(bundle.join("mainsail")).unwrap();
        fs::create_dir_all(&helix).unwrap();

        fs::write(bundle.join("VERSION"), "0.4.25-alpha.1\n").unwrap();
        fs::write(bundle.join("klippy/.version"), "d7cea5b\n").unwrap();
        fs::write(
            bundle.join("mainsail/release_info.json"),
            r#"{"project_name":"mainsail","project_owner":"grant0013","version":"v2.18.2-hark.3"}"#,
        )
        .unwrap();
        fs::write(
            helix.join("release_info.json"),
            r#"{"project_name":"helixscreen","project_owner":"prestonbrown","version":"v1.1.2"}"#,
        )
        .unwrap();

        let um = UpdateManagerStub::with_roots(bundle, helix, "dev");
        let st = um.status();
        assert_eq!(st["busy"], false);
        assert!(st["github_rate_limit"].is_null());
        assert!(st["github_requests_remaining"].is_null());
        assert!(st["github_limit_reset_time"].is_null());
        assert_eq!(st["version_info"]["k2-openklipper"]["version"], "0.4.25-alpha.1");
        assert_eq!(st["version_info"]["klipper"]["version"], "d7cea5b");
        assert_eq!(st["version_info"]["moonraker"]["version"], MOONRAKER_VERSION);
        assert_eq!(st["version_info"]["mainsail"]["version"], "v2.18.2-hark.3");
        assert_eq!(
            st["version_info"]["mainsail"]["remote_version"],
            "v2.18.2-hark.3"
        );
        assert_eq!(st["version_info"]["helixscreen"]["version"], "v1.1.2");
        assert!(um.reject_update("klipper").is_err());
    }

    #[test]
    fn test_announcements_and_device_power_stubs() {
        let ann = AnnouncementsStub::default();
        let list = ann.list(true);
        assert_eq!(list["entries"], json!([]));
        assert_eq!(list["feeds"], json!(["mainsail"]));

        assert_eq!(
            ann.post_feed("Helix").unwrap(),
            json!({"feed": "helix", "action": "added"})
        );
        assert_eq!(
            ann.post_feed("helix").unwrap(),
            json!({"feed": "helix", "action": "skipped"})
        );
        assert_eq!(ann.feeds()["feeds"], json!(["mainsail", "helix"]));

        // Configured feed cannot be deleted; dynamic feed can
        assert!(ann.delete_feed("mainsail").is_err());
        assert_eq!(
            ann.delete_feed("helix").unwrap(),
            json!({"feed": "helix", "action": "removed"})
        );
        assert_eq!(
            ann.dismiss("mainsail/1", None).unwrap(),
            json!({"entry_id": "mainsail/1"})
        );

        let pwr = DevicePowerStub;
        assert_eq!(pwr.devices(), json!({"devices": []}));
        assert_eq!(pwr.status(), json!({"devices": []}));
    }

    #[test]
    fn test_access_manager_api_key_persistence_and_oneshot_expiry() {
        let saved: Arc<Mutex<Vec<String>>> = Arc::new(Mutex::new(Vec::new()));
        let saved_cb = Arc::clone(&saved);
        let persist: PersistApiKeyFn = Arc::new(move |k| {
            saved_cb.lock().unwrap().push(k.to_string());
        });

        let access = AccessManager::with_ttl(
            false,
            Duration::from_millis(40),
            None,
            Some(persist.clone()),
        );
        let k1 = access.get_api_key();
        assert_eq!(k1.len(), 32);
        assert!(access.verify_api_key(&k1));
        assert!(access.verify_api_key(&k1.to_ascii_uppercase()));
        assert!(!access.verify_api_key("00000000000000000000000000000000"));
        assert_eq!(saved.lock().unwrap().as_slice(), &[k1.clone()]);

        let k2 = access.reset_api_key();
        assert_ne!(k1, k2);
        assert!(access.verify_api_key(&k2));
        assert!(!access.verify_api_key(&k1));
        assert_eq!(saved.lock().unwrap().len(), 2);

        // Restoring existing key from DB does not overwrite it
        let restored = AccessManager::new(true, Some(k2.clone()), Some(persist));
        assert_eq!(restored.get_api_key(), k2);
        assert_eq!(restored.info(true)["login_required"], true);
        assert_eq!(restored.info(true)["trusted"], true);

        // Oneshot token consumes once and expires after TTL
        let tok1 = access.issue_oneshot_token();
        assert!(access.peek_oneshot_token(&tok1));
        assert!(access.consume_oneshot_token(&tok1));
        assert!(!access.consume_oneshot_token(&tok1));

        let tok2 = access.issue_oneshot_token();
        thread::sleep(Duration::from_millis(55));
        assert!(!access.consume_oneshot_token(&tok2));
    }
}
