//! `moonraker.conf` INI/Klipper-style configuration parser, CIDR `IpNet` matcher,
//! wildcard CORS origin matcher, and `/server/config` JSON serializer.

use std::fmt;
use std::fs;
use std::net::{IpAddr, Ipv4Addr, Ipv6Addr};
use std::path::{Path, PathBuf};
use std::str::FromStr;

use rustc_hash::FxHashSet;
use serde::{Deserialize, Deserializer, Serialize, Serializer};
use serde_json::{json, Map, Value};

/// Default CORS domain patterns matching `os/etc/moonraker.conf`.
pub fn default_cors_domains() -> Vec<String> {
    vec![
        "*.local".to_string(),
        "*.lan".to_string(),
        "*://app.mainsail.xyz".to_string(),
        "*://my.mainsail.xyz".to_string(),
    ]
}

/// Default trusted client CIDR ranges matching `os/etc/moonraker.conf`.
pub fn default_trusted_clients() -> Vec<IpNet> {
    [
        "10.0.0.0/8",
        "127.0.0.0/8",
        "169.254.0.0/16",
        "172.16.0.0/12",
        "192.168.0.0/16",
        "198.19.0.0/16",
        "FE80::/10",
        "::1/128",
    ]
    .iter()
    .filter_map(|s| IpNet::parse(s).ok())
    .collect()
}

/// IPv4 or IPv6 CIDR network with full IPv4-mapped IPv6 (`::ffff:a.b.c.d`) support.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IpNet {
    pub addr: IpAddr,
    pub prefix_len: u8,
}

impl IpNet {
    /// Parse an IPv4/IPv6 CIDR string (e.g. `"192.168.0.0/16"`, `"FE80::/10"`)
    /// or single IP address (e.g. `"127.0.0.1"` -> `/32`, `"::1"` -> `/128`).
    pub fn parse(input: &str) -> Result<Self, String> {
        let trimmed = input.trim();
        if trimmed.is_empty() {
            return Err("empty IP/CIDR".to_string());
        }
        let (addr_str, prefix_opt) = match trimmed.split_once('/') {
            Some((a, p)) => (a.trim(), Some(p.trim())),
            None => (trimmed, None),
        };
        let parsed_ip: IpAddr = addr_str
            .parse()
            .map_err(|_| format!("invalid IP address in CIDR: {trimmed:?}"))?;

        match parsed_ip {
            IpAddr::V4(v4) => {
                let prefix_len = match prefix_opt {
                    Some(p) => p
                        .parse::<u8>()
                        .map_err(|_| format!("invalid IPv4 prefix length in {trimmed:?}"))?,
                    None => 32,
                };
                if prefix_len > 32 {
                    return Err(format!("IPv4 prefix length {prefix_len} > 32"));
                }
                let mask = ipv4_mask(prefix_len);
                let net_v4 = Ipv4Addr::from(u32::from(v4) & mask);
                Ok(Self {
                    addr: IpAddr::V4(net_v4),
                    prefix_len,
                })
            }
            IpAddr::V6(v6) => {
                let prefix_len = match prefix_opt {
                    Some(p) => p
                        .parse::<u8>()
                        .map_err(|_| format!("invalid IPv6 prefix length in {trimmed:?}"))?,
                    None => 128,
                };
                if prefix_len > 128 {
                    return Err(format!("IPv6 prefix length {prefix_len} > 128"));
                }
                let mask = ipv6_mask(prefix_len);
                let net_v6 = Ipv6Addr::from(u128::from(v6) & mask);
                Ok(Self {
                    addr: IpAddr::V6(net_v6),
                    prefix_len,
                })
            }
        }
    }

    /// Check whether `ip` belongs to this CIDR subnet, transparently handling
    /// IPv4-mapped IPv6 addresses (`::ffff:a.b.c.d`) on dual-stack sockets.
    pub fn contains(&self, ip: IpAddr) -> bool {
        match (self.addr, ip) {
            (IpAddr::V4(net_v4), IpAddr::V4(cand_v4)) => {
                let mask = ipv4_mask(self.prefix_len);
                (u32::from(net_v4) & mask) == (u32::from(cand_v4) & mask)
            }
            (IpAddr::V4(net_v4), IpAddr::V6(cand_v6)) => {
                if let Some(mapped_v4) = ipv6_to_ipv4_mapped(cand_v6) {
                    let mask = ipv4_mask(self.prefix_len);
                    (u32::from(net_v4) & mask) == (u32::from(mapped_v4) & mask)
                } else {
                    false
                }
            }
            (IpAddr::V6(net_v6), IpAddr::V6(cand_v6)) => {
                let mask = ipv6_mask(self.prefix_len);
                (u128::from(net_v6) & mask) == (u128::from(cand_v6) & mask)
            }
            (IpAddr::V6(net_v6), IpAddr::V4(cand_v4)) => {
                let mapped_v6 = cand_v4.to_ipv6_mapped();
                let mask = ipv6_mask(self.prefix_len);
                (u128::from(net_v6) & mask) == (u128::from(mapped_v6) & mask)
            }
        }
    }
}

#[inline]
fn ipv4_mask(prefix_len: u8) -> u32 {
    if prefix_len == 0 {
        0
    } else if prefix_len >= 32 {
        u32::MAX
    } else {
        u32::MAX << (32 - prefix_len)
    }
}

#[inline]
fn ipv6_mask(prefix_len: u8) -> u128 {
    if prefix_len == 0 {
        0
    } else if prefix_len >= 128 {
        u128::MAX
    } else {
        u128::MAX << (128 - prefix_len)
    }
}

/// Strictly extract IPv4 from `::ffff:a.b.c.d` ONLY (never `::1`!).
#[inline]
fn ipv6_to_ipv4_mapped(v6: Ipv6Addr) -> Option<Ipv4Addr> {
    let segs = v6.segments();
    if segs[0] == 0
        && segs[1] == 0
        && segs[2] == 0
        && segs[3] == 0
        && segs[4] == 0
        && segs[5] == 0xffff
    {
        let hi = segs[6].to_be_bytes();
        let lo = segs[7].to_be_bytes();
        Some(Ipv4Addr::new(hi[0], hi[1], lo[0], lo[1]))
    } else {
        None
    }
}

impl FromStr for IpNet {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Self::parse(s)
    }
}

impl fmt::Display for IpNet {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}/{}", self.addr, self.prefix_len)
    }
}

impl Serialize for IpNet {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str(&self.to_string())
    }
}

impl<'de> Deserialize<'de> for IpNet {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let s = String::deserialize(deserializer)?;
        Self::parse(&s).map_err(serde::de::Error::custom)
    }
}

fn default_k2cam_upstream() -> String {
    "127.0.0.1:8080".to_string()
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ServerConfig {
    pub host: String,
    pub port: u16,
    pub ssl_port: u16,
    pub klippy_uds_address: PathBuf,
    pub max_upload_size_mb: u64,
    pub max_websocket_connections: usize,
    pub enable_debug_logging: bool,
    #[serde(default)]
    pub ui_ports: Option<Vec<u16>>,
    #[serde(default)]
    pub ui_root: Option<PathBuf>,
    #[serde(default = "default_k2cam_upstream")]
    pub k2cam_upstream: String,
}

impl Default for ServerConfig {
    fn default() -> Self {
        Self {
            host: "0.0.0.0".to_string(),
            port: 7126,
            ssl_port: 7130,
            klippy_uds_address: PathBuf::from("/tmp/klippy_uds"),
            max_upload_size_mb: 1024,
            max_websocket_connections: 50,
            enable_debug_logging: false,
            ui_ports: None,
            ui_root: None,
            k2cam_upstream: default_k2cam_upstream(),
        }
    }
}

impl ServerConfig {
    /// Maximum upload size in bytes as a 64-bit integer (32-bit `usize`-safe on ARMv7).
    pub fn max_upload_bytes(&self) -> u64 {
        self.max_upload_size_mb.saturating_mul(1024 * 1024)
    }

    /// Extra UI HTTP/WS ports: defaults to `[4409, 4408]` ONLY when `ui_ports` is `None`
    /// and `port == 7126` (production daemon default), and `[]` when `port != 7126` so
    /// tests on ephemeral ports never collide on `4409`/`4408` unless explicitly configured.
    pub fn effective_ui_ports(&self) -> Vec<u16> {
        match &self.ui_ports {
            Some(ports) => ports.clone(),
            None if self.port == 7126 => vec![4409, 4408],
            None => Vec::new(),
        }
    }

    /// Primary port followed by any deduplicated `effective_ui_ports()`.
    pub fn effective_listen_ports(&self) -> Vec<u16> {
        let mut out = vec![self.port];
        for p in self.effective_ui_ports() {
            if !out.contains(&p) {
                out.push(p);
            }
        }
        out
    }

    /// Effective static UI root directory: explicit `ui_root` when present on disk,
    /// otherwise `/opt/k2-openklipper/mainsail` if that directory exists.
    pub fn effective_ui_root(&self) -> Option<PathBuf> {
        if let Some(ref p) = self.ui_root {
            if p.is_dir() {
                return Some(p.clone());
            }
            return None;
        }
        let default_dir = Path::new("/opt/k2-openklipper/mainsail");
        if default_dir.is_dir() {
            Some(default_dir.to_path_buf())
        } else {
            None
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FileManagerConfig {
    pub queue_gcode_uploads: bool,
    pub enable_object_processing: bool,
    pub enable_config_write_access: bool,
}

impl Default for FileManagerConfig {
    fn default() -> Self {
        Self {
            queue_gcode_uploads: false,
            enable_object_processing: true,
            enable_config_write_access: true,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DataStoreConfig {
    pub temperature_store_size: usize,
    pub gcode_store_size: usize,
}

impl Default for DataStoreConfig {
    fn default() -> Self {
        Self {
            temperature_store_size: 600,
            gcode_store_size: 1000,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MachineConfig {
    pub provider: String,
    pub validate_service: bool,
    pub validate_config: bool,
    pub shutdown_action: String,
}

impl Default for MachineConfig {
    fn default() -> Self {
        Self {
            provider: "systemd_cli".to_string(),
            validate_service: false,
            validate_config: false,
            shutdown_action: "poweroff".to_string(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AuthorizationConfig {
    pub force_logins: bool,
    pub login_timeout: u64,
    pub default_source: String,
    pub enable_api_key: bool,
    pub cors_domains: Vec<String>,
    pub trusted_clients: Vec<IpNet>,
    /// Preserves exact textual representations from `moonraker.conf` (e.g. `"FE80::/10"`).
    #[serde(skip)]
    pub trusted_clients_raw: Vec<String>,
}

impl Default for AuthorizationConfig {
    fn default() -> Self {
        Self {
            force_logins: false,
            login_timeout: 90,
            default_source: "moonraker".to_string(),
            enable_api_key: true,
            cors_domains: default_cors_domains(),
            trusted_clients: default_trusted_clients(),
            trusted_clients_raw: vec![
                "10.0.0.0/8".to_string(),
                "127.0.0.0/8".to_string(),
                "169.254.0.0/16".to_string(),
                "172.16.0.0/12".to_string(),
                "192.168.0.0/16".to_string(),
                "198.19.0.0/16".to_string(),
                "FE80::/10".to_string(),
                "::1/128".to_string(),
            ],
        }
    }
}

impl AuthorizationConfig {
    /// Returns `true` if `ip` matches any CIDR entry in `trusted_clients`.
    pub fn is_trusted_ip(&self, ip: IpAddr) -> bool {
        self.trusted_clients.iter().any(|net| net.contains(ip))
    }

    /// Returns `true` if `origin` matches any configured wildcard in `cors_domains`
    /// OR if `origin` is an `http(s)://<ip>[:port]` origin whose `<ip>` is trusted.
    pub fn matches_cors_origin(&self, origin: &str) -> bool {
        let trimmed = origin.trim();
        if trimmed.is_empty() {
            return false;
        }
        if self
            .cors_domains
            .iter()
            .any(|pat| cors_pattern_matches(pat, trimmed))
        {
            return true;
        }
        if let Some((_, host_raw, _)) = parse_http_origin(trimmed) {
            let host_unbracketed = host_raw
                .strip_prefix('[')
                .and_then(|s| s.strip_suffix(']'))
                .unwrap_or(host_raw);
            if let Ok(ip) = host_unbracketed.parse::<IpAddr>() {
                if self.is_trusted_ip(ip) {
                    return true;
                }
            }
        }
        false
    }
}

/// Parse an HTTP/HTTPS `Origin` header into `(scheme_lower, host_lower, optional_port)`.
/// Rejects non-HTTP(S) schemes and origins containing path/query/fragment components.
fn parse_http_origin(origin: &str) -> Option<(String, &str, Option<&str>)> {
    let (scheme, rest) = origin.split_once("://")?;
    let scheme_lc = scheme.to_ascii_lowercase();
    if scheme_lc != "http" && scheme_lc != "https" {
        return None;
    }
    if rest.is_empty() || rest.contains('/') || rest.contains('?') || rest.contains('#') {
        return None;
    }
    if let Some(after_bracket) = rest.strip_prefix('[') {
        let close_idx = after_bracket.find(']')?;
        let host = &rest[..=close_idx + 1];
        let remainder = &after_bracket[close_idx + 1..];
        if remainder.is_empty() {
            Some((scheme_lc, host, None))
        } else if let Some(port) = remainder.strip_prefix(':') {
            if !port.is_empty() && port.bytes().all(|b| b.is_ascii_digit()) {
                Some((scheme_lc, host, Some(port)))
            } else {
                None
            }
        } else {
            None
        }
    } else if let Some((host, port)) = rest.rsplit_once(':') {
        if host.is_empty() || port.is_empty() || !port.bytes().all(|b| b.is_ascii_digit()) {
            return None;
        }
        Some((scheme_lc, host, Some(port)))
    } else {
        Some((scheme_lc, rest, None))
    }
}

/// Match a Moonraker `cors_domains` wildcard pattern (such as `*.local`, `*.lan`,
/// `*://app.mainsail.xyz`, `*://my.mainsail.xyz`, `http://localhost:*`) against an
/// HTTP/HTTPS `Origin` header value.
pub fn cors_pattern_matches(pattern: &str, origin: &str) -> bool {
    let pat = pattern.trim().to_ascii_lowercase();
    if pat.is_empty() || pat.ends_with('/') {
        return false;
    }

    // Follow Moonraker's TLD safety rule: wildcards are not permitted in the TLD
    // (e.g. `http://foo.*` is rejected, while `*.local` and `*.local:*` are valid).
    let pat_after_scheme = match pat.split_once("://") {
        Some((_, rest)) => rest,
        None => pat.as_str(),
    };
    let pat_host_only = match pat_after_scheme.rsplit_once(':') {
        Some((h, _)) => h,
        None => pat_after_scheme,
    };
    if let Some((_, tld)) = pat_host_only.rsplit_once('.') {
        if tld.contains('*') {
            return false;
        }
    }

    let Some((scheme, host, port_opt)) = parse_http_origin(origin.trim()) else {
        return false;
    };
    let host_lc = host.to_ascii_lowercase();
    let origin_no_port = format!("{scheme}://{host_lc}");
    let origin_full = match port_opt {
        Some(p) => format!("{scheme}://{host_lc}:{p}"),
        None => origin_no_port.clone(),
    };

    if wildcard_match(pat.as_bytes(), origin_full.as_bytes()) {
        return true;
    }

    // If the pattern does not constrain a `:port`, allow origins with an explicit port
    // (e.g. `http://k2plus.local:4409` matching `*.local`).
    let pattern_has_port = pat_after_scheme.contains(':');
    if !pattern_has_port && port_opt.is_some() {
        return wildcard_match(pat.as_bytes(), origin_no_port.as_bytes());
    }

    false
}

/// Iterative `*` wildcard byte matcher (zero recursion, O(N*M) worst-case).
fn wildcard_match(pat: &[u8], text: &[u8]) -> bool {
    let mut p = 0usize;
    let mut t = 0usize;
    let mut star_idx: Option<usize> = None;
    let mut match_idx = 0usize;

    while t < text.len() {
        if p < pat.len() && pat[p] == text[t] {
            p += 1;
            t += 1;
        } else if p < pat.len() && pat[p] == b'*' {
            star_idx = Some(p);
            match_idx = t;
            p += 1;
        } else if let Some(si) = star_idx {
            p = si + 1;
            match_idx += 1;
            t = match_idx;
        } else {
            return false;
        }
    }
    while p < pat.len() && pat[p] == b'*' {
        p += 1;
    }
    p == pat.len()
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct UpdateManagerConfig {
    pub channel: String,
    pub enable_auto_refresh: bool,
    pub enable_system_updates: bool,
    pub refresh_interval: u64,
}

impl Default for UpdateManagerConfig {
    fn default() -> Self {
        Self {
            channel: "dev".to_string(),
            enable_auto_refresh: false,
            enable_system_updates: false,
            refresh_interval: 168,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ConfigFileSections {
    pub filename: String,
    pub sections: Vec<String>,
}

/// Typed representation of `moonraker.conf` with full preservation of raw `orig`
/// sections and included file lists for `/server/config`.
#[derive(Debug, Clone)]
pub struct MoonrakerConfig {
    pub server: ServerConfig,
    pub file_manager: FileManagerConfig,
    pub data_store: DataStoreConfig,
    pub machine: MachineConfig,
    pub authorization: AuthorizationConfig,
    pub zeroconf_enabled: bool,
    pub mdns_hostname: Option<String>,
    pub octoprint_compat_enabled: bool,
    pub history_enabled: bool,
    pub announcements_subscriptions: Vec<String>,
    pub update_manager: UpdateManagerConfig,
    pub config_files: Vec<ConfigFileSections>,
    pub orig_sections: Vec<(String, Vec<(String, String)>)>,
}

impl Default for MoonrakerConfig {
    fn default() -> Self {
        Self {
            server: ServerConfig::default(),
            file_manager: FileManagerConfig::default(),
            data_store: DataStoreConfig::default(),
            machine: MachineConfig::default(),
            authorization: AuthorizationConfig::default(),
            zeroconf_enabled: true,
            mdns_hostname: None,
            octoprint_compat_enabled: true,
            history_enabled: true,
            announcements_subscriptions: vec!["mainsail".to_string()],
            update_manager: UpdateManagerConfig::default(),
            config_files: Vec::new(),
            orig_sections: Vec::new(),
        }
    }
}

#[derive(Default)]
struct RawConfigAccum {
    sections: Vec<(String, Vec<(String, String)>)>,
    files: Vec<ConfigFileSections>,
}

impl RawConfigAccum {
    fn ensure_section(&mut self, name: &str) -> usize {
        if let Some(idx) = self.sections.iter().position(|(s, _)| s == name) {
            idx
        } else {
            self.sections.push((name.to_string(), Vec::new()));
            self.sections.len() - 1
        }
    }

    fn set_option(&mut self, sec_idx: usize, key: &str, val: String) {
        let opts = &mut self.sections[sec_idx].1;
        if let Some((_, existing)) = opts.iter_mut().find(|(k, _)| k == key) {
            *existing = val;
        } else {
            opts.push((key.to_string(), val));
        }
    }

    fn append_continuation(&mut self, sec_idx: usize, key: &str, line: &str) {
        let opts = &mut self.sections[sec_idx].1;
        if let Some((_, existing)) = opts.iter_mut().find(|(k, _)| k == key) {
            if existing.is_empty() {
                *existing = line.to_string();
            } else {
                existing.push('\n');
                existing.push_str(line);
            }
        }
    }

    fn get(&self, section: &str, key: &str) -> Option<&str> {
        let (_, opts) = self.sections.iter().find(|(s, _)| s == section)?;
        let (_, val) = opts.iter().find(|(k, _)| k == key)?;
        Some(val.as_str())
    }

    fn has_section(&self, section: &str) -> bool {
        self.sections.iter().any(|(s, _)| s == section)
    }
}

impl MoonrakerConfig {
    /// Load and parse `moonraker.conf` from disk, expanding any `[include ...]` globs.
    pub fn load(path: &Path) -> Result<Self, String> {
        let content = fs::read_to_string(path)
            .map_err(|e| format!("failed to read config {}: {e}", path.display()))?;
        let root_parent = path
            .parent()
            .map(Path::to_path_buf)
            .unwrap_or_else(|| PathBuf::from("."));
        let mut accum = RawConfigAccum::default();
        let mut visited = FxHashSet::default();
        if let Ok(canon) = fs::canonicalize(path) {
            visited.insert(canon);
        }
        parse_ini_into(
            &content,
            Some(path),
            Some(&root_parent),
            &mut visited,
            &mut accum,
        )?;
        Self::from_accum(accum)
    }

    /// Load `moonraker.conf` from `path`, falling back to `MoonrakerConfig::default()` if missing.
    pub fn load_or_default(path: &Path) -> Self {
        Self::load(path).unwrap_or_default()
    }

    /// Parse an in-memory `moonraker.conf` string.
    pub fn parse_str(content: &str) -> Result<Self, String> {
        Self::parse_str_with_filename(content, "moonraker.conf")
    }

    /// Parse an in-memory `moonraker.conf` string using `filename` in `/server/config` `files`.
    pub fn parse_str_with_filename(content: &str, filename: &str) -> Result<Self, String> {
        let mut accum = RawConfigAccum::default();
        let mut visited = FxHashSet::default();
        let fake_path = PathBuf::from(filename);
        parse_ini_into(content, Some(&fake_path), None, &mut visited, &mut accum)?;
        Self::from_accum(accum)
    }

    fn from_accum(accum: RawConfigAccum) -> Result<Self, String> {
        let mut cfg = Self {
            zeroconf_enabled: accum.has_section("zeroconf"),
            octoprint_compat_enabled: accum.has_section("octoprint_compat"),
            history_enabled: accum.has_section("history"),
            announcements_subscriptions: Vec::new(),
            ..Self::default()
        };

        // [server]
        if let Some(v) = accum.get("server", "host") {
            if !v.is_empty() {
                cfg.server.host = v.to_string();
            }
        }
        if let Some(v) = accum.get("server", "port") {
            cfg.server.port = v
                .parse::<u16>()
                .map_err(|_| format!("[server] invalid port: {v:?}"))?;
        }
        if let Some(v) = accum.get("server", "ssl_port") {
            cfg.server.ssl_port = v
                .parse::<u16>()
                .map_err(|_| format!("[server] invalid ssl_port: {v:?}"))?;
        }
        if let Some(v) = accum.get("server", "klippy_uds_address") {
            if !v.is_empty() {
                cfg.server.klippy_uds_address = PathBuf::from(v);
            }
        }
        if let Some(v) = accum
            .get("server", "max_upload_size")
            .or_else(|| accum.get("server", "max_upload_size_mb"))
        {
            cfg.server.max_upload_size_mb = v
                .parse::<u64>()
                .map_err(|_| format!("[server] invalid max_upload_size: {v:?}"))?;
        }
        if let Some(v) = accum.get("server", "max_websocket_connections") {
            cfg.server.max_websocket_connections = v
                .parse::<usize>()
                .map_err(|_| format!("[server] invalid max_websocket_connections: {v:?}"))?;
        }
        if let Some(v) = accum.get("server", "enable_debug_logging") {
            cfg.server.enable_debug_logging = parse_bool(v)
                .ok_or_else(|| format!("[server] invalid boolean enable_debug_logging: {v:?}"))?;
        }
        if let Some(v) = accum.get("server", "ui_root") {
            let trimmed = v.trim();
            if !trimmed.is_empty() {
                cfg.server.ui_root = Some(PathBuf::from(trimmed));
            }
        }
        if let Some(v) = accum.get("server", "ui_ports") {
            let trimmed = v.trim();
            if trimmed.is_empty() || trimmed.eq_ignore_ascii_case("none") {
                cfg.server.ui_ports = Some(Vec::new());
            } else {
                let mut ports = Vec::new();
                for tok in trimmed.split([',', ' ', '\n', '\t']) {
                    let t = tok.trim();
                    if t.is_empty() {
                        continue;
                    }
                    let p = t
                        .parse::<u16>()
                        .map_err(|_| format!("[server] invalid ui_ports entry: {t:?}"))?;
                    if !ports.contains(&p) {
                        ports.push(p);
                    }
                }
                cfg.server.ui_ports = Some(ports);
            }
        }
        if let Some(v) = accum.get("server", "k2cam_upstream") {
            let trimmed = v.trim();
            if !trimmed.is_empty() {
                cfg.server.k2cam_upstream = trimmed.to_string();
            }
        }

        // [file_manager]
        if let Some(v) = accum.get("file_manager", "queue_gcode_uploads") {
            cfg.file_manager.queue_gcode_uploads = parse_bool(v).ok_or_else(|| {
                format!("[file_manager] invalid boolean queue_gcode_uploads: {v:?}")
            })?;
        }
        if let Some(v) = accum.get("file_manager", "enable_object_processing") {
            cfg.file_manager.enable_object_processing = parse_bool(v).ok_or_else(|| {
                format!("[file_manager] invalid boolean enable_object_processing: {v:?}")
            })?;
        }
        if let Some(v) = accum.get("file_manager", "enable_config_write_access") {
            cfg.file_manager.enable_config_write_access = parse_bool(v).ok_or_else(|| {
                format!("[file_manager] invalid boolean enable_config_write_access: {v:?}")
            })?;
        }

        // [data_store]
        if let Some(v) = accum.get("data_store", "temperature_store_size") {
            cfg.data_store.temperature_store_size = v
                .parse::<usize>()
                .map_err(|_| format!("[data_store] invalid temperature_store_size: {v:?}"))?;
        }
        if let Some(v) = accum.get("data_store", "gcode_store_size") {
            cfg.data_store.gcode_store_size = v
                .parse::<usize>()
                .map_err(|_| format!("[data_store] invalid gcode_store_size: {v:?}"))?;
        }

        // [machine]
        if let Some(v) = accum.get("machine", "provider") {
            if !v.is_empty() {
                cfg.machine.provider = v.to_string();
            }
        }
        if let Some(v) = accum.get("machine", "validate_service") {
            cfg.machine.validate_service = parse_bool(v)
                .ok_or_else(|| format!("[machine] invalid boolean validate_service: {v:?}"))?;
        }
        if let Some(v) = accum.get("machine", "validate_config") {
            cfg.machine.validate_config = parse_bool(v)
                .ok_or_else(|| format!("[machine] invalid boolean validate_config: {v:?}"))?;
        }
        if let Some(v) = accum.get("machine", "shutdown_action") {
            if !v.is_empty() {
                cfg.machine.shutdown_action = v.to_string();
            }
        }

        // [authorization]
        if accum.has_section("authorization") {
            if let Some(v) = accum.get("authorization", "force_logins") {
                cfg.authorization.force_logins = parse_bool(v).ok_or_else(|| {
                    format!("[authorization] invalid boolean force_logins: {v:?}")
                })?;
            }
            if let Some(v) = accum.get("authorization", "login_timeout") {
                cfg.authorization.login_timeout = v
                    .parse::<u64>()
                    .map_err(|_| format!("[authorization] invalid login_timeout: {v:?}"))?;
            }
            if let Some(v) = accum.get("authorization", "default_source") {
                if !v.is_empty() {
                    cfg.authorization.default_source = v.to_ascii_lowercase();
                }
            }
            if let Some(v) = accum.get("authorization", "enable_api_key") {
                cfg.authorization.enable_api_key = parse_bool(v).ok_or_else(|| {
                    format!("[authorization] invalid boolean enable_api_key: {v:?}")
                })?;
            }
            if let Some(v) = accum.get("authorization", "cors_domains") {
                cfg.authorization.cors_domains = parse_list_value(v);
            } else {
                cfg.authorization.cors_domains = Vec::new();
            }
            if let Some(v) = accum.get("authorization", "trusted_clients") {
                let items = parse_list_value(v);
                let mut nets = Vec::with_capacity(items.len());
                let mut raws = Vec::with_capacity(items.len());
                for item in items {
                    if let Ok(net) = IpNet::parse(&item) {
                        nets.push(net);
                        raws.push(item);
                    }
                }
                cfg.authorization.trusted_clients = nets;
                cfg.authorization.trusted_clients_raw = raws;
            } else {
                cfg.authorization.trusted_clients = Vec::new();
                cfg.authorization.trusted_clients_raw = Vec::new();
            }
        }

        // [zeroconf]
        if let Some(v) = accum.get("zeroconf", "mdns_hostname") {
            if !v.is_empty() {
                cfg.mdns_hostname = Some(v.to_string());
            }
        }

        // [announcements]
        if let Some(v) = accum.get("announcements", "subscriptions") {
            cfg.announcements_subscriptions = parse_list_value(v);
        }

        // [update_manager]
        if let Some(v) = accum.get("update_manager", "channel") {
            if !v.is_empty() {
                cfg.update_manager.channel = v.to_string();
            }
        }
        if let Some(v) = accum.get("update_manager", "enable_auto_refresh") {
            cfg.update_manager.enable_auto_refresh = parse_bool(v).ok_or_else(|| {
                format!("[update_manager] invalid boolean enable_auto_refresh: {v:?}")
            })?;
        }
        if let Some(v) = accum.get("update_manager", "enable_system_updates") {
            cfg.update_manager.enable_system_updates = parse_bool(v).ok_or_else(|| {
                format!("[update_manager] invalid boolean enable_system_updates: {v:?}")
            })?;
        }
        if let Some(v) = accum.get("update_manager", "refresh_interval") {
            cfg.update_manager.refresh_interval = v
                .parse::<u64>()
                .map_err(|_| format!("[update_manager] invalid refresh_interval: {v:?}"))?;
        }

        cfg.orig_sections = accum.sections;
        cfg.config_files = accum.files;
        Ok(cfg)
    }

    /// Serialize to Moonraker API 1.4.0 `/server/config` result payload:
    /// `{"config": {...}, "orig": {...}, "files": [{"filename": ..., "sections": [...]}]}`.
    pub fn to_server_config_json(&self) -> Value {
        let trusted_strs: Vec<String> = if !self.authorization.trusted_clients_raw.is_empty()
            && self.authorization.trusted_clients_raw.len()
                == self.authorization.trusted_clients.len()
        {
            self.authorization.trusted_clients_raw.clone()
        } else {
            self.authorization
                .trusted_clients
                .iter()
                .map(ToString::to_string)
                .collect()
        };

        let mut config_obj = Map::new();
        config_obj.insert(
            "server".to_string(),
            json!({
                "host": self.server.host,
                "port": self.server.port,
                "ssl_port": self.server.ssl_port,
                "enable_debug_logging": self.server.enable_debug_logging,
                "klippy_uds_address": self.server.klippy_uds_address.to_string_lossy(),
                "max_upload_size": self.server.max_upload_size_mb,
                "ssl_certificate_path": Value::Null,
                "ssl_key_path": Value::Null,
                "route_prefix": Value::Null,
                "max_websocket_connections": self.server.max_websocket_connections,
            }),
        );
        config_obj.insert(
            "file_manager".to_string(),
            json!({
                "enable_object_processing": self.file_manager.enable_object_processing,
                "default_metadata_parser_timeout": 20.0,
                "file_system_observer": "inotify",
                "enable_observer_warnings": true,
                "enable_inotify_warnings": true,
                "queue_gcode_uploads": self.file_manager.queue_gcode_uploads,
                "check_klipper_config_path": true,
                "config_path": Value::Null,
                "enable_config_write_access": self.file_manager.enable_config_write_access,
                "log_path": Value::Null,
            }),
        );
        config_obj.insert(
            "authorization".to_string(),
            json!({
                "login_timeout": self.authorization.login_timeout,
                "force_logins": self.authorization.force_logins,
                "default_source": self.authorization.default_source,
                "enable_api_key": self.authorization.enable_api_key,
                "max_login_attempts": Value::Null,
                "cors_domains": self.authorization.cors_domains,
                "trusted_clients": trusted_strs,
            }),
        );
        config_obj.insert(
            "machine".to_string(),
            json!({
                "sudo_password": Value::Null,
                "provider": self.machine.provider,
                "shutdown_action": self.machine.shutdown_action,
                "force_validation": false,
                "validate_service": self.machine.validate_service,
                "validate_config": self.machine.validate_config,
            }),
        );
        config_obj.insert(
            "data_store".to_string(),
            json!({
                "temperature_store_size": self.data_store.temperature_store_size,
                "gcode_store_size": self.data_store.gcode_store_size,
            }),
        );
        config_obj.insert(
            "job_queue".to_string(),
            json!({
                "load_on_startup": false,
                "automatic_transition": false,
                "job_transition_delay": 0.01,
                "job_transition_gcode": "",
            }),
        );
        config_obj.insert(
            "announcements".to_string(),
            json!({
                "dev_mode": false,
                "subscriptions": self.announcements_subscriptions,
            }),
        );
        if self.zeroconf_enabled {
            let hostname = self
                .mdns_hostname
                .clone()
                .unwrap_or_else(system_hostname_fallback);
            config_obj.insert(
                "zeroconf".to_string(),
                json!({
                    "mdns_hostname": hostname,
                    "enable_ssdp": false,
                }),
            );
        }
        if self.octoprint_compat_enabled {
            config_obj.insert(
                "octoprint_compat".to_string(),
                json!({
                    "enable_ufp": true,
                    "flip_h": false,
                    "flip_v": false,
                    "rotate_90": false,
                    "stream_url": "/webcam/?action=stream",
                    "webcam_enabled": true,
                }),
            );
        }
        config_obj.insert(
            "update_manager".to_string(),
            json!({
                "channel": self.update_manager.channel,
                "enable_auto_refresh": self.update_manager.enable_auto_refresh,
                "refresh_window": [0, 5],
                "enable_repo_debug": false,
                "refresh_interval": self.update_manager.refresh_interval,
                "enable_system_updates": self.update_manager.enable_system_updates,
                "client_repo": Value::Null,
                "client_path": Value::Null,
            }),
        );

        let mut orig_obj = Map::new();
        orig_obj.insert("DEFAULT".to_string(), json!({}));
        for (sec, opts) in &self.orig_sections {
            let mut sec_map = Map::new();
            for (k, v) in opts {
                sec_map.insert(k.clone(), Value::String(v.clone()));
            }
            orig_obj.insert(sec.clone(), Value::Object(sec_map));
        }

        let files_json: Vec<Value> = if self.config_files.is_empty() {
            let secs: Vec<String> = self.orig_sections.iter().map(|(s, _)| s.clone()).collect();
            vec![json!({
                "filename": "moonraker.conf",
                "sections": secs,
            })]
        } else {
            self.config_files
                .iter()
                .map(|f| {
                    json!({
                        "filename": f.filename,
                        "sections": f.sections,
                    })
                })
                .collect()
        };

        json!({
            "config": Value::Object(config_obj),
            "orig": Value::Object(orig_obj),
            "files": files_json,
        })
    }
}

fn system_hostname_fallback() -> String {
    if let Ok(s) = fs::read_to_string("/proc/sys/kernel/hostname") {
        let h = s.trim();
        if !h.is_empty() {
            return h.to_string();
        }
    }
    "k2plus".to_string()
}

fn parse_bool(raw: &str) -> Option<bool> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "true" | "1" | "yes" | "on" => Some(true),
        "false" | "0" | "no" | "off" => Some(false),
        _ => None,
    }
}

fn parse_list_value(raw: &str) -> Vec<String> {
    let mut out = Vec::new();
    for line in raw.lines() {
        for part in line.split(',') {
            let item = part.trim();
            if !item.is_empty() {
                out.push(item.to_string());
            }
        }
    }
    out
}

/// Strip inline `#` or `;` comment when preceded by whitespace.
fn strip_inline_comment(s: &str) -> &str {
    let bytes = s.as_bytes();
    for i in 1..bytes.len() {
        if (bytes[i] == b'#' || bytes[i] == b';')
            && (bytes[i - 1] == b' ' || bytes[i - 1] == b'\t')
        {
            return &s[..i - 1];
        }
    }
    s
}

fn parse_ini_into(
    content: &str,
    current_file: Option<&Path>,
    root_parent: Option<&Path>,
    visited: &mut FxHashSet<PathBuf>,
    accum: &mut RawConfigAccum,
) -> Result<(), String> {
    let content = content.strip_prefix('\u{feff}').unwrap_or(content);
    let mut current_sec: Option<usize> = None;
    let mut current_opt: Option<String> = None;
    let mut file_sections: Vec<String> = Vec::new();
    let mut pending_includes: Vec<String> = Vec::new();

    for (lineno, raw_line) in content.lines().enumerate() {
        let line_no_cr = raw_line.strip_suffix('\r').unwrap_or(raw_line);
        let trimmed_start = line_no_cr.trim_start_matches([' ', '\t']);
        if trimmed_start.is_empty()
            || trimmed_start.starts_with('#')
            || trimmed_start.starts_with(';')
        {
            continue;
        }

        let is_indented = line_no_cr.starts_with(' ') || line_no_cr.starts_with('\t');
        if is_indented {
            let (Some(sec_idx), Some(opt_key)) = (current_sec, current_opt.as_deref()) else {
                return Err(format!(
                    "unexpected indented line {} outside option block",
                    lineno + 1
                ));
            };
            let val = strip_inline_comment(trimmed_start).trim();
            if !val.is_empty() {
                accum.append_continuation(sec_idx, opt_key, val);
            }
            continue;
        }

        if let Some(after_open) = trimmed_start.strip_prefix('[') {
            let Some(close_pos) = after_open.find(']') else {
                return Err(format!(
                    "unclosed section header on line {}",
                    lineno + 1
                ));
            };
            let sec_name = after_open[..close_pos].trim();
            let trailing = after_open[close_pos + 1..].trim();
            if !trailing.is_empty() && !trailing.starts_with('#') && !trailing.starts_with(';') {
                return Err(format!(
                    "unexpected trailing characters after [{}] on line {}",
                    sec_name,
                    lineno + 1
                ));
            }
            current_opt = None;

            if sec_name.len() > 8 && sec_name[..8].eq_ignore_ascii_case("include ") {
                let pattern = sec_name[8..].trim();
                if !pattern.is_empty() {
                    pending_includes.push(pattern.to_string());
                }
                current_sec = None;
                continue;
            }

            let idx = accum.ensure_section(sec_name);
            current_sec = Some(idx);
            if !file_sections.iter().any(|s| s == sec_name) {
                file_sections.push(sec_name.to_string());
            }
            continue;
        }

        // Key-value option (`key: val` or `key = val`)
        let Some(sec_idx) = current_sec else {
            return Err(format!(
                "option outside of any [section] on line {}",
                lineno + 1
            ));
        };
        let sep_pos = match (trimmed_start.find(':'), trimmed_start.find('=')) {
            (Some(a), Some(b)) => a.min(b),
            (Some(a), None) => a,
            (None, Some(b)) => b,
            (None, None) => {
                return Err(format!(
                    "expected ':' or '=' in option on line {}",
                    lineno + 1
                ));
            }
        };
        let key = trimmed_start[..sep_pos].trim().to_ascii_lowercase();
        if key.is_empty() {
            return Err(format!("empty option name on line {}", lineno + 1));
        }
        let raw_val = strip_inline_comment(&trimmed_start[sep_pos + 1..]).trim();
        accum.set_option(sec_idx, &key, raw_val.to_string());
        current_opt = Some(key);
    }

    if let Some(fpath) = current_file {
        let rel_name = if let Some(rp) = root_parent {
            fpath
                .strip_prefix(rp)
                .map(|p| p.to_string_lossy().into_owned())
                .unwrap_or_else(|_| fpath.to_string_lossy().into_owned())
        } else {
            fpath.to_string_lossy().into_owned()
        };
        accum.files.push(ConfigFileSections {
            filename: rel_name,
            sections: file_sections,
        });
    }

    // Expand `[include ...]` directives relative to current file's parent directory.
    if !pending_includes.is_empty() {
        if let (Some(fpath), Some(rp)) = (current_file, root_parent) {
            let base_dir = fpath.parent().unwrap_or(rp);
            for pat in pending_includes {
                let matched_paths = resolve_include_glob(base_dir, &pat);
                for inc_path in matched_paths {
                    if let Ok(canon) = fs::canonicalize(&inc_path) {
                        if !visited.insert(canon) {
                            continue;
                        }
                    }
                    let inc_content = fs::read_to_string(&inc_path).map_err(|e| {
                        format!("failed to read included config {}: {e}", inc_path.display())
                    })?;
                    parse_ini_into(&inc_content, Some(&inc_path), Some(rp), visited, accum)?;
                }
            }
        }
    }

    Ok(())
}

/// Expand a relative or absolute `[include ...]` path or glob (`*`, `?`).
fn resolve_include_glob(base_dir: &Path, pattern: &str) -> Vec<PathBuf> {
    let pat_path = Path::new(pattern);
    let full_pat = if pat_path.is_absolute() {
        pat_path.to_path_buf()
    } else {
        base_dir.join(pat_path)
    };

    let pat_str = full_pat.to_string_lossy();
    if !pat_str.contains('*') && !pat_str.contains('?') {
        return if full_pat.is_file() {
            vec![full_pat]
        } else {
            Vec::new()
        };
    }

    let mut current_dirs = Vec::new();
    let mut components = full_pat.components().peekable();
    let mut prefix = PathBuf::new();
    while let Some(comp) = components.peek() {
        let s = comp.as_os_str().to_string_lossy();
        if s.contains('*') || s.contains('?') {
            break;
        }
        prefix.push(comp.as_os_str());
        components.next();
    }
    if prefix.as_os_str().is_empty() {
        prefix.push(".");
    }
    current_dirs.push(prefix);

    let remaining: Vec<String> = components
        .map(|c| c.as_os_str().to_string_lossy().into_owned())
        .collect();

    for (idx, seg_pat) in remaining.iter().enumerate() {
        let is_last = idx + 1 == remaining.len();
        let mut next_paths = Vec::new();
        for dir in &current_dirs {
            let Ok(entries) = fs::read_dir(dir) else {
                continue;
            };
            let mut matched_in_dir = Vec::new();
            for entry in entries.flatten() {
                let name = entry.file_name().to_string_lossy().into_owned();
                if glob_segment_match(seg_pat.as_bytes(), name.as_bytes()) {
                    let candidate = entry.path();
                    if is_last {
                        if candidate.is_file() {
                            matched_in_dir.push(candidate);
                        }
                    } else if candidate.is_dir() {
                        matched_in_dir.push(candidate);
                    }
                }
            }
            matched_in_dir.sort();
            next_paths.extend(matched_in_dir);
        }
        current_dirs = next_paths;
    }

    current_dirs
}

fn glob_segment_match(pat: &[u8], text: &[u8]) -> bool {
    let mut p = 0usize;
    let mut t = 0usize;
    let mut star_idx: Option<usize> = None;
    let mut match_idx = 0usize;

    while t < text.len() {
        if p < pat.len() && (pat[p] == text[t] || pat[p] == b'?') {
            p += 1;
            t += 1;
        } else if p < pat.len() && pat[p] == b'*' {
            star_idx = Some(p);
            match_idx = t;
            p += 1;
        } else if let Some(si) = star_idx {
            p = si + 1;
            match_idx += 1;
            t = match_idx;
        } else {
            return false;
        }
    }
    while p < pat.len() && pat[p] == b'*' {
        p += 1;
    }
    p == pat.len()
}

#[cfg(test)]
mod tests {
    use super::*;

    const K2_OS_MOONRAKER_CONF: &str = r#"
[server]
host: 0.0.0.0
port: 7126
klippy_uds_address: /tmp/klippy_uds
max_upload_size: 1024

[file_manager]
queue_gcode_uploads: False
enable_object_processing: True

[database]

[data_store]
temperature_store_size: 600
gcode_store_size: 1000

[machine]
provider: systemd_cli
validate_service: False
validate_config: False

[authorization]
force_logins: False
cors_domains:
  *.local
  *.lan
  *://app.mainsail.xyz
  *://my.mainsail.xyz
trusted_clients:
  10.0.0.0/8
  127.0.0.0/8
  169.254.0.0/16
  172.16.0.0/12
  192.168.0.0/16
  198.19.0.0/16
  FE80::/10
  ::1/128

[octoprint_compat]

# Announces the printer on the local network (mDNS _moonraker._tcp)
[zeroconf]

[history]

[announcements]
subscriptions:
  mainsail

[update_manager]
channel: dev
enable_auto_refresh: False
enable_system_updates: False
"#;

    #[test]
    fn parses_k2_moonraker_conf_and_serializes_server_config() {
        let cfg = MoonrakerConfig::parse_str(K2_OS_MOONRAKER_CONF).expect("parse moonraker.conf");
        assert_eq!(cfg.server.host, "0.0.0.0");
        assert_eq!(cfg.server.port, 7126);
        assert_eq!(
            cfg.server.klippy_uds_address,
            PathBuf::from("/tmp/klippy_uds")
        );
        assert_eq!(cfg.server.max_upload_size_mb, 1024);
        assert_eq!(cfg.server.max_upload_bytes(), 1024 * 1024 * 1024);
        assert!(!cfg.file_manager.queue_gcode_uploads);
        assert!(cfg.file_manager.enable_object_processing);
        assert_eq!(cfg.data_store.temperature_store_size, 600);
        assert_eq!(cfg.data_store.gcode_store_size, 1000);
        assert_eq!(cfg.machine.provider, "systemd_cli");
        assert!(!cfg.machine.validate_service);
        assert!(!cfg.machine.validate_config);
        assert!(!cfg.authorization.force_logins);
        assert_eq!(
            cfg.authorization.cors_domains,
            vec![
                "*.local",
                "*.lan",
                "*://app.mainsail.xyz",
                "*://my.mainsail.xyz"
            ]
        );
        assert_eq!(cfg.authorization.trusted_clients.len(), 8);
        assert!(cfg.octoprint_compat_enabled);
        assert!(cfg.zeroconf_enabled);
        assert!(cfg.history_enabled);
        assert_eq!(cfg.announcements_subscriptions, vec!["mainsail"]);
        assert_eq!(cfg.update_manager.channel, "dev");
        assert!(!cfg.update_manager.enable_auto_refresh);
        assert!(!cfg.update_manager.enable_system_updates);

        let json_val = cfg.to_server_config_json();
        assert_eq!(json_val["config"]["server"]["port"], json!(7126));
        assert_eq!(
            json_val["config"]["server"]["max_upload_size"],
            json!(1024)
        );
        assert_eq!(
            json_val["config"]["data_store"]["temperature_store_size"],
            json!(600)
        );
        assert_eq!(
            json_val["orig"]["server"]["port"],
            Value::String("7126".to_string())
        );
        assert_eq!(json_val["files"][0]["filename"], json!("moonraker.conf"));
        assert!(json_val["files"][0]["sections"]
            .as_array()
            .unwrap()
            .contains(&json!("authorization")));
    }

    #[test]
    fn supports_equals_syntax_semicolon_comments_and_includes() {
        let tmp = std::env::temp_dir().join(format!(
            "k2raker_cfg_test_{}_{}",
            std::process::id(),
            fastrand::u64(..)
        ));
        let sub = tmp.join("conf.d");
        fs::create_dir_all(&sub).unwrap();
        fs::write(
            tmp.join("moonraker.conf"),
            "[server]\nport = 7125 ; inline comment\n[include conf.d/*.conf]\n",
        )
        .unwrap();
        fs::write(
            sub.join("10-extra.conf"),
            "[data_store]\ntemperature_store_size = 900 # override\n",
        )
        .unwrap();

        let cfg = MoonrakerConfig::load(&tmp.join("moonraker.conf")).unwrap();
        assert_eq!(cfg.server.port, 7125);
        assert_eq!(cfg.data_store.temperature_store_size, 900);
        assert_eq!(cfg.config_files.len(), 2);
        assert_eq!(cfg.config_files[0].filename, "moonraker.conf");
        assert_eq!(cfg.config_files[1].filename, "conf.d/10-extra.conf");

        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn ipnet_cidr_ipv4_ipv6_and_ipv4_mapped_ipv6() {
        let cfg = MoonrakerConfig::parse_str(K2_OS_MOONRAKER_CONF).unwrap();
        let auth = &cfg.authorization;

        // IPv4 subnets
        assert!(auth.is_trusted_ip("10.42.0.1".parse().unwrap()));
        assert!(auth.is_trusted_ip("127.0.0.1".parse().unwrap()));
        assert!(auth.is_trusted_ip("169.254.12.34".parse().unwrap()));
        assert!(auth.is_trusted_ip("172.16.0.1".parse().unwrap()));
        assert!(auth.is_trusted_ip("172.31.255.254".parse().unwrap()));
        assert!(!auth.is_trusted_ip("172.32.0.1".parse().unwrap()));
        assert!(auth.is_trusted_ip("192.168.1.146".parse().unwrap()));
        assert!(auth.is_trusted_ip("198.19.255.1".parse().unwrap()));
        assert!(!auth.is_trusted_ip("8.8.8.8".parse().unwrap()));

        // IPv6 link-local & loopback
        assert!(auth.is_trusted_ip("::1".parse().unwrap()));
        assert!(!auth.is_trusted_ip("::2".parse().unwrap()));
        assert!(auth.is_trusted_ip("fe80::1234:abcd".parse().unwrap()));
        assert!(auth.is_trusted_ip("febf::1".parse().unwrap()));
        assert!(!auth.is_trusted_ip("fec0::1".parse().unwrap()));
        assert!(!auth.is_trusted_ip("2001:4860:4860::8888".parse().unwrap()));

        // IPv4-mapped IPv6 `::ffff:a.b.c.d`
        assert!(auth.is_trusted_ip("::ffff:192.168.1.55".parse().unwrap()));
        assert!(auth.is_trusted_ip("::ffff:127.0.0.1".parse().unwrap()));
        assert!(!auth.is_trusted_ip("::ffff:8.8.8.8".parse().unwrap()));
    }

    #[test]
    fn cors_wildcard_and_trusted_ip_matching() {
        let cfg = MoonrakerConfig::parse_str(K2_OS_MOONRAKER_CONF).unwrap();
        let auth = &cfg.authorization;

        assert!(auth.matches_cors_origin("http://k2plus.local"));
        assert!(auth.matches_cors_origin("http://k2plus.local:4409"));
        assert!(auth.matches_cors_origin("https://printer.lan"));
        assert!(auth.matches_cors_origin("https://app.mainsail.xyz"));
        assert!(auth.matches_cors_origin("http://my.mainsail.xyz"));
        assert!(auth.matches_cors_origin("http://192.168.1.146:4409"));
        assert!(auth.matches_cors_origin("http://127.0.0.1:7126"));
        assert!(auth.matches_cors_origin("http://[::1]:4409"));

        assert!(!auth.matches_cors_origin("http://k2plus.local.evil.com"));
        assert!(!auth.matches_cors_origin("https://evilmainsail.xyz"));
        assert!(!auth.matches_cors_origin("http://8.8.8.8:4409"));
        assert!(!auth.matches_cors_origin("ftp://app.mainsail.xyz"));
        assert!(!cors_pattern_matches("http://foo.*", "http://foo.com"));
    }
}
