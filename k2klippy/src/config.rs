#![deny(warnings)]
//! Full Klipper `.cfg` configuration parser and `SAVE_CONFIG` atomic rewriter.
//!
//! Matches Klipper's `configfile.py` semantics:
//! - `#` strips to end-of-line on regular lines.
//! - `;` strips full-line comments and whitespace-preceded inline comments.
//! - Indented multiline continuation values preserve `gcode:` template bodies.
//! - `[include <relative_glob>]` expands linearly in lexicographically sorted glob order
//!   with include-cycle detection.
//! - `#*# <---------------------- SAVE_CONFIG ---------------------->` footer block
//!   applies saved overrides and supports atomic `save_config()` rewriting that comments
//!   out superseded main-body options while preserving all user comments above the footer.

use std::fmt;
use std::fs;
use std::io::Write;
use std::path::{Component, Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use rustc_hash::{FxHashMap, FxHashSet};
use serde_json::{json, Map as JsonMap, Value};

/// Exact header lines written by Klipper before the auto-generated `SAVE_CONFIG` block.
pub const AUTOSAVE_MARKER: &str = "#*# <---------------------- SAVE_CONFIG ---------------------->";
pub const AUTOSAVE_HEADER: &str = "\n#*# <---------------------- SAVE_CONFIG ---------------------->\n#*# DO NOT EDIT THIS BLOCK OR BELOW. The contents are auto-generated.\n#*#\n";

static TMP_SEQ: AtomicU64 = AtomicU64::new(1);

/// Diagnostic error produced while loading, querying, or saving a Klipper `.cfg` file.
#[derive(Debug, Clone, PartialEq)]
pub enum ConfigError {
    Io {
        path: PathBuf,
        message: String,
    },
    Syntax {
        path: PathBuf,
        line: usize,
        message: String,
    },
    MissingInclude {
        from: PathBuf,
        spec: String,
    },
    IncludeCycle {
        chain: Vec<PathBuf>,
    },
    MissingSection {
        section: String,
    },
    MissingOption {
        section: String,
        option: String,
    },
    InvalidValue {
        section: String,
        option: String,
        raw: String,
        expected: &'static str,
    },
    NoBackingFile,
}

impl fmt::Display for ConfigError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ConfigError::Io { path, message } => {
                write!(f, "Unable to open/write config '{}': {}", path.display(), message)
            }
            ConfigError::Syntax {
                path,
                line,
                message,
            } => write!(
                f,
                "Config syntax error in '{}' at line {}: {}",
                path.display(),
                line,
                message
            ),
            ConfigError::MissingInclude { from, spec } => write!(
                f,
                "Include file '{}' referenced from '{}' does not exist",
                spec,
                from.display()
            ),
            ConfigError::IncludeCycle { chain } => {
                let joined: Vec<String> = chain.iter().map(|p| p.display().to_string()).collect();
                write!(f, "Recursive include cycle detected: {}", joined.join(" -> "))
            }
            ConfigError::MissingSection { section } => {
                write!(f, "Section '[{}]' is missing from config", section)
            }
            ConfigError::MissingOption { section, option } => {
                write!(
                    f,
                    "Option '{}' in section '[{}]' must be specified",
                    option, section
                )
            }
            ConfigError::InvalidValue {
                section,
                option,
                raw,
                expected,
            } => write!(
                f,
                "Option '{}' in section '[{}]' has invalid {} value: {:?}",
                option, section, expected, raw
            ),
            ConfigError::NoBackingFile => {
                write!(f, "Cannot run SAVE_CONFIG on an in-memory configuration without a file path")
            }
        }
    }
}

impl std::error::Error for ConfigError {}

#[derive(Debug, Clone, Default)]
struct OrderedSection {
    order: Vec<String>,
    values: FxHashMap<String, String>,
}

impl OrderedSection {
    fn insert(&mut self, key: String, value: String) {
        if !self.values.contains_key(&key) {
            self.order.push(key.clone());
        }
        self.values.insert(key, value);
    }

    fn remove(&mut self, key: &str) -> bool {
        if self.values.remove(key).is_some() {
            self.order.retain(|k| k != key);
            true
        } else {
            false
        }
    }
}

#[derive(Debug, Clone, Default)]
struct OrderedConfigMap {
    order: Vec<String>,
    sections: FxHashMap<String, OrderedSection>,
}

impl OrderedConfigMap {
    fn ensure_section(&mut self, section: &str) -> &mut OrderedSection {
        if !self.sections.contains_key(section) {
            self.order.push(section.to_string());
            self.sections
                .insert(section.to_string(), OrderedSection::default());
        }
        self.sections.get_mut(section).expect("just inserted")
    }

    fn insert(&mut self, section: &str, option: &str, value: String) {
        let opt_lower = option.to_ascii_lowercase();
        self.ensure_section(section).insert(opt_lower, value);
    }

    fn remove_section(&mut self, section: &str) -> bool {
        if self.sections.remove(section).is_some() {
            self.order.retain(|s| s != section);
            true
        } else {
            false
        }
    }

    fn get(&self, section: &str, option: &str) -> Option<&str> {
        let opt_lower = option.to_ascii_lowercase();
        self.sections
            .get(section)
            .and_then(|sec| sec.values.get(&opt_lower))
            .map(|s| s.as_str())
    }

    fn merge_from(&mut self, other: &OrderedConfigMap) {
        for sec_name in &other.order {
            if let Some(sec) = other.sections.get(sec_name) {
                self.ensure_section(sec_name);
                for opt_name in &sec.order {
                    if let Some(val) = sec.values.get(opt_name) {
                        self.insert(sec_name, opt_name, val.clone());
                    }
                }
            }
        }
    }
}

/// Borrowed view of a single `[section]` in [`KlipperConfig`].
#[derive(Debug, Clone, Copy)]
pub struct SectionView<'a> {
    config: &'a KlipperConfig,
    name: &'a str,
}

impl<'a> SectionView<'a> {
    pub fn name(&self) -> &'a str {
        self.name
    }

    pub fn has_option(&self, option: &str) -> bool {
        self.config.has_option(self.name, option)
    }

    pub fn options(&self) -> Vec<&'a str> {
        self.config.options(self.name).unwrap_or_default()
    }

    pub fn options_with_prefix(&self, prefix: &str) -> Vec<(&'a str, &'a str)> {
        self.config.options_with_prefix(self.name, prefix)
    }

    pub fn get_raw(&self, option: &str) -> Option<&'a str> {
        self.config.get_raw(self.name, option)
    }

    pub fn get_str(&self, option: &str) -> Result<&'a str, ConfigError> {
        self.config.get_str(self.name, option)
    }

    pub fn get_str_or(&self, option: &str, default: &'a str) -> &'a str {
        self.config.get_str_or(self.name, option, default)
    }

    pub fn get_int(&self, option: &str) -> Result<i64, ConfigError> {
        self.config.get_int(self.name, option)
    }

    pub fn get_int_or(&self, option: &str, default: i64) -> Result<i64, ConfigError> {
        self.config.get_int_or(self.name, option, default)
    }

    pub fn get_f64(&self, option: &str) -> Result<f64, ConfigError> {
        self.config.get_f64(self.name, option)
    }

    pub fn get_f64_or(&self, option: &str, default: f64) -> Result<f64, ConfigError> {
        self.config.get_f64_or(self.name, option, default)
    }

    pub fn get_bool(&self, option: &str) -> Result<bool, ConfigError> {
        self.config.get_bool(self.name, option)
    }

    pub fn get_bool_or(&self, option: &str, default: bool) -> Result<bool, ConfigError> {
        self.config.get_bool_or(self.name, option, default)
    }

    pub fn get_f64_list(&self, option: &str) -> Result<Vec<f64>, ConfigError> {
        self.config.get_f64_list(self.name, option)
    }

    pub fn get_int_list(&self, option: &str) -> Result<Vec<i64>, ConfigError> {
        self.config.get_int_list(self.name, option)
    }

    pub fn get_str_list(&self, option: &str) -> Result<Vec<String>, ConfigError> {
        self.config.get_str_list(self.name, option)
    }
}

/// Parsed Klipper configuration with `SAVE_CONFIG` state and atomic rewrite support.
#[derive(Debug, Clone)]
pub struct KlipperConfig {
    root_path: Option<PathBuf>,
    included_files: Vec<PathBuf>,
    regular_raw: String,
    regular_map: OrderedConfigMap,
    autosave_map: OrderedConfigMap,
    effective_map: OrderedConfigMap,
    pending_saves: OrderedConfigMap,
    pending_removed_sections: FxHashSet<String>,
}

impl KlipperConfig {
    /// Load a Klipper `.cfg` file from disk, expanding all `[include ...]` directives
    /// and applying any `#*# SAVE_CONFIG` block at the bottom of the root file.
    pub fn load<P: AsRef<Path>>(path: P) -> Result<Self, ConfigError> {
        let root_path = path.as_ref().to_path_buf();
        let raw_bytes = fs::read_to_string(&root_path).map_err(|e| ConfigError::Io {
            path: root_path.clone(),
            message: e.to_string(),
        })?;
        let normalized = normalize_newlines(&raw_bytes);
        let (regular_raw, autosave_raw) = split_autosave(&normalized);

        let mut regular_map = OrderedConfigMap::default();
        let mut included_files = Vec::new();
        let mut include_stack = vec![canonical_or_clean(&root_path)];

        parse_regular_buffer(
            &regular_raw,
            &root_path,
            true,
            &mut regular_map,
            &mut included_files,
            &mut include_stack,
        )?;

        let mut autosave_map = OrderedConfigMap::default();
        if !autosave_raw.is_empty() {
            let mut dummy_files = Vec::new();
            let mut dummy_stack = Vec::new();
            parse_regular_buffer(
                &autosave_raw,
                &root_path,
                false,
                &mut autosave_map,
                &mut dummy_files,
                &mut dummy_stack,
            )?;
        }

        let mut effective_map = regular_map.clone();
        effective_map.merge_from(&autosave_map);

        Ok(Self {
            root_path: Some(root_path),
            included_files,
            regular_raw,
            regular_map,
            autosave_map,
            effective_map,
            pending_saves: OrderedConfigMap::default(),
            pending_removed_sections: FxHashSet::default(),
        })
    }

    /// Parse an in-memory Klipper `.cfg` string (with optional base directory for `[include ...]`).
    pub fn parse_str(contents: &str, base_dir: Option<&Path>) -> Result<Self, ConfigError> {
        let synthetic_path = match base_dir {
            Some(dir) => dir.join("<memory>.cfg"),
            None => PathBuf::from("<memory>.cfg"),
        };
        let normalized = normalize_newlines(contents);
        let (regular_raw, autosave_raw) = split_autosave(&normalized);

        let mut regular_map = OrderedConfigMap::default();
        let mut included_files = Vec::new();
        let mut include_stack = vec![canonical_or_clean(&synthetic_path)];

        parse_regular_buffer(
            &regular_raw,
            &synthetic_path,
            base_dir.is_some(),
            &mut regular_map,
            &mut included_files,
            &mut include_stack,
        )?;

        let mut autosave_map = OrderedConfigMap::default();
        if !autosave_raw.is_empty() {
            let mut dummy_files = Vec::new();
            let mut dummy_stack = Vec::new();
            parse_regular_buffer(
                &autosave_raw,
                &synthetic_path,
                false,
                &mut autosave_map,
                &mut dummy_files,
                &mut dummy_stack,
            )?;
        }

        let mut effective_map = regular_map.clone();
        effective_map.merge_from(&autosave_map);

        Ok(Self {
            root_path: None,
            included_files,
            regular_raw,
            regular_map,
            autosave_map,
            effective_map,
            pending_saves: OrderedConfigMap::default(),
            pending_removed_sections: FxHashSet::default(),
        })
    }

    /// Root configuration file path if loaded from disk.
    pub fn root_path(&self) -> Option<&Path> {
        self.root_path.as_deref()
    }

    /// List of all files included during config loading, in load order.
    pub fn included_files(&self) -> &[PathBuf] {
        &self.included_files
    }

    /// All effective section names in definition order.
    pub fn sections(&self) -> &[String] {
        &self.effective_map.order
    }

    /// Iterate section names starting with `prefix` (e.g. `"gcode_macro "`).
    pub fn sections_with_prefix<'a>(&'a self, prefix: &str) -> Vec<&'a str> {
        self.effective_map
            .order
            .iter()
            .filter(|s| s.starts_with(prefix))
            .map(|s| s.as_str())
            .collect()
    }

    pub fn has_section(&self, section: &str) -> bool {
        self.effective_map.sections.contains_key(section)
    }

    pub fn has_option(&self, section: &str, option: &str) -> bool {
        self.effective_map.get(section, option).is_some()
    }

    pub fn section<'a>(&'a self, section: &'a str) -> Result<SectionView<'a>, ConfigError> {
        if !self.has_section(section) {
            return Err(ConfigError::MissingSection {
                section: section.to_string(),
            });
        }
        Ok(SectionView {
            config: self,
            name: section,
        })
    }

    pub fn options(&self, section: &str) -> Result<Vec<&str>, ConfigError> {
        let sec = self
            .effective_map
            .sections
            .get(section)
            .ok_or_else(|| ConfigError::MissingSection {
                section: section.to_string(),
            })?;
        Ok(sec.order.iter().map(|s| s.as_str()).collect())
    }

    pub fn options_with_prefix<'a>(&'a self, section: &str, prefix: &str) -> Vec<(&'a str, &'a str)> {
        let prefix_lower = prefix.to_ascii_lowercase();
        let Some(sec) = self.effective_map.sections.get(section) else {
            return Vec::new();
        };
        let mut out = Vec::new();
        for key in &sec.order {
            if key.starts_with(&prefix_lower) {
                if let Some(val) = sec.values.get(key) {
                    out.push((key.as_str(), val.as_str()));
                }
            }
        }
        out
    }

    pub fn get_raw(&self, section: &str, option: &str) -> Option<&str> {
        self.effective_map.get(section, option)
    }

    pub fn get_str(&self, section: &str, option: &str) -> Result<&str, ConfigError> {
        if !self.has_section(section) {
            return Err(ConfigError::MissingSection {
                section: section.to_string(),
            });
        }
        self.get_raw(section, option)
            .map(|s| s.trim())
            .ok_or_else(|| ConfigError::MissingOption {
                section: section.to_string(),
                option: option.to_ascii_lowercase(),
            })
    }

    pub fn get_str_or<'a>(&'a self, section: &str, option: &str, default: &'a str) -> &'a str {
        self.get_raw(section, option)
            .map(|s| s.trim())
            .unwrap_or(default)
    }

    /// Return the raw option value without stripping leading/trailing newlines (useful for `gcode:`).
    pub fn get_multiline(&self, section: &str, option: &str) -> Result<&str, ConfigError> {
        if !self.has_section(section) {
            return Err(ConfigError::MissingSection {
                section: section.to_string(),
            });
        }
        self.get_raw(section, option)
            .ok_or_else(|| ConfigError::MissingOption {
                section: section.to_string(),
                option: option.to_ascii_lowercase(),
            })
    }

    pub fn get_int(&self, section: &str, option: &str) -> Result<i64, ConfigError> {
        let raw = self.get_str(section, option)?;
        parse_i64_value(section, option, raw)
    }

    pub fn get_int_or(&self, section: &str, option: &str, default: i64) -> Result<i64, ConfigError> {
        match self.get_raw(section, option) {
            Some(raw) => parse_i64_value(section, option, raw.trim()),
            None => Ok(default),
        }
    }

    pub fn get_f64(&self, section: &str, option: &str) -> Result<f64, ConfigError> {
        let raw = self.get_str(section, option)?;
        parse_f64_value(section, option, raw)
    }

    pub fn get_f64_or(&self, section: &str, option: &str, default: f64) -> Result<f64, ConfigError> {
        match self.get_raw(section, option) {
            Some(raw) => parse_f64_value(section, option, raw.trim()),
            None => Ok(default),
        }
    }

    pub fn get_bool(&self, section: &str, option: &str) -> Result<bool, ConfigError> {
        let raw = self.get_str(section, option)?;
        parse_bool_value(section, option, raw)
    }

    pub fn get_bool_or(
        &self,
        section: &str,
        option: &str,
        default: bool,
    ) -> Result<bool, ConfigError> {
        match self.get_raw(section, option) {
            Some(raw) => parse_bool_value(section, option, raw.trim()),
            None => Ok(default),
        }
    }

    pub fn get_f64_list(&self, section: &str, option: &str) -> Result<Vec<f64>, ConfigError> {
        let raw = self.get_str(section, option)?;
        let mut out = Vec::new();
        for part in raw.split(|c| c == ',' || c == '\n') {
            let trimmed = part.trim();
            if trimmed.is_empty() {
                continue;
            }
            out.push(parse_f64_value(section, option, trimmed)?);
        }
        Ok(out)
    }

    pub fn get_int_list(&self, section: &str, option: &str) -> Result<Vec<i64>, ConfigError> {
        let raw = self.get_str(section, option)?;
        let mut out = Vec::new();
        for part in raw.split(|c| c == ',' || c == '\n') {
            let trimmed = part.trim();
            if trimmed.is_empty() {
                continue;
            }
            out.push(parse_i64_value(section, option, trimmed)?);
        }
        Ok(out)
    }

    pub fn get_str_list(&self, section: &str, option: &str) -> Result<Vec<String>, ConfigError> {
        let raw = self.get_str(section, option)?;
        let mut out = Vec::new();
        for part in raw.split(|c| c == ',' || c == '\n') {
            let trimmed = part.trim();
            if !trimmed.is_empty() {
                out.push(trimmed.to_string());
            }
        }
        Ok(out)
    }

    /// Stage an option value to be persisted on the next `SAVE_CONFIG`.
    pub fn set_save_config(&mut self, section: &str, option: &str, value: impl Into<String>) {
        let val = value.into();
        self.pending_removed_sections.remove(section);
        self.pending_saves.insert(section, option, val.clone());
        self.effective_map.insert(section, option, val);
    }

    /// Stage removal of an entire auto-saved section (e.g. `BED_MESH_PROFILE REMOVE=...`).
    pub fn remove_save_section(&mut self, section: &str) {
        self.pending_saves.remove_section(section);
        self.pending_removed_sections.insert(section.to_string());
        if !self.regular_map.sections.contains_key(section) {
            self.effective_map.remove_section(section);
        }
    }

    /// Whether there are staged `SAVE_CONFIG` items waiting to be written.
    pub fn save_config_pending(&self) -> bool {
        !self.pending_saves.order.is_empty() || !self.pending_removed_sections.is_empty()
    }

    /// Render the updated file contents (preserving user comments above `AUTOSAVE_HEADER`
    /// and commenting out regular-body options superseded by `SAVE_CONFIG`).
    pub fn render_saved_contents(&mut self) -> String {
        for removed in self.pending_removed_sections.drain() {
            self.autosave_map.remove_section(&removed);
        }
        self.autosave_map.merge_from(&self.pending_saves);
        self.pending_saves = OrderedConfigMap::default();

        // Comment out any regular-body (section, option) that now lives in autosave_map.
        self.regular_raw = comment_out_overridden_options(&self.regular_raw, &self.autosave_map);

        // Rebuild effective_map so in-memory queries immediately reflect saved state.
        let mut rebuilt_effective = self.regular_map.clone();
        for sec_name in &self.autosave_map.order {
            if let Some(sec) = self.autosave_map.sections.get(sec_name) {
                if let Some(reg_sec) = self.regular_map.sections.get_mut(sec_name) {
                    for opt in &sec.order {
                        reg_sec.remove(opt);
                    }
                }
            }
        }
        rebuilt_effective.merge_from(&self.autosave_map);
        self.effective_map = rebuilt_effective;

        let mut output = self.regular_raw.trim_end_matches('\n').to_string();
        if self.autosave_map.order.is_empty() {
            output.push('\n');
            return output;
        }

        output.push_str(AUTOSAVE_HEADER);
        for (idx, sec_name) in self.autosave_map.order.iter().enumerate() {
            let Some(sec) = self.autosave_map.sections.get(sec_name) else {
                continue;
            };
            if sec.order.is_empty() {
                continue;
            }
            if idx > 0 {
                output.push_str("#*#\n");
            }
            output.push_str("#*# [");
            output.push_str(sec_name);
            output.push_str("]\n");
            for opt_name in &sec.order {
                if let Some(val) = sec.values.get(opt_name) {
                    if val.contains('\n') {
                        output.push_str("#*# ");
                        output.push_str(opt_name);
                        output.push_str(" =");
                        for (line_idx, line) in val.split('\n').enumerate() {
                            if line_idx == 0 && line.trim().is_empty() {
                                continue;
                            }
                            output.push_str("\n#*# \t");
                            output.push_str(line.trim());
                        }
                        output.push('\n');
                    } else {
                        output.push_str("#*# ");
                        output.push_str(opt_name);
                        output.push_str(" = ");
                        output.push_str(val.trim());
                        output.push('\n');
                    }
                }
            }
        }
        output
    }

    /// Atomically write pending `SAVE_CONFIG` changes to the root config file on disk.
    pub fn save_config(&mut self) -> Result<(), ConfigError> {
        let raw_root = self
            .root_path
            .clone()
            .ok_or(ConfigError::NoBackingFile)?;
        let root_path = fs::canonicalize(&raw_root).unwrap_or(raw_root);
        let rendered = self.render_saved_contents();

        let parent = root_path.parent().unwrap_or_else(|| Path::new("."));
        let file_name = root_path
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("printer.cfg");
        let seq = TMP_SEQ.fetch_add(1, Ordering::Relaxed);
        let tmp_name = format!(".{}.k2klippy_tmp_{}_{}", file_name, std::process::id(), seq);
        let tmp_path = parent.join(tmp_name);

        let write_res = (|| -> std::io::Result<()> {
            let mut f = fs::File::create(&tmp_path)?;
            f.write_all(rendered.as_bytes())?;
            f.sync_all()?;
            drop(f);
            fs::rename(&tmp_path, &root_path)?;
            Ok(())
        })();

        if let Err(err) = write_res {
            let _ = fs::remove_file(&tmp_path);
            return Err(ConfigError::Io {
                path: root_path,
                message: err.to_string(),
            });
        }
        Ok(())
    }

    /// Build Klipper's `configfile` status object (`printer.configfile`).
    ///
    /// Keeps `config` values as raw strings while converting `settings` values into typed
    /// JSON (`bool`, `i64`, `f64`, or numeric arrays for comma/newline number lists like `5, 5`).
    pub fn get_status(&self) -> Value {
        let mut config_obj = JsonMap::new();
        let mut settings_obj = JsonMap::new();
        for sec_name in &self.effective_map.order {
            if let Some(sec) = self.effective_map.sections.get(sec_name) {
                let mut sec_raw = JsonMap::new();
                let mut sec_lower = JsonMap::new();
                for opt in &sec.order {
                    if let Some(val) = sec.values.get(opt) {
                        sec_raw.insert(opt.clone(), Value::String(val.clone()));
                        sec_lower.insert(opt.clone(), infer_setting_json_value(opt, val));
                    }
                }
                config_obj.insert(sec_name.clone(), Value::Object(sec_raw));
                settings_obj.insert(sec_name.to_ascii_lowercase(), Value::Object(sec_lower));
            }
        }

        let mut pending_obj = JsonMap::new();
        for sec_name in &self.pending_saves.order {
            if let Some(sec) = self.pending_saves.sections.get(sec_name) {
                let mut sec_json = JsonMap::new();
                for opt in &sec.order {
                    if let Some(val) = sec.values.get(opt) {
                        sec_json.insert(opt.clone(), Value::String(val.clone()));
                    }
                }
                pending_obj.insert(sec_name.clone(), Value::Object(sec_json));
            }
        }

        json!({
            "config": Value::Object(config_obj),
            "settings": Value::Object(settings_obj),
            "warnings": [],
            "save_config_pending": self.save_config_pending(),
            "save_config_pending_items": Value::Object(pending_obj),
        })
    }
}

fn parse_scalar_number_json(token: &str) -> Option<Value> {
    if let Ok(i) = token.parse::<i64>() {
        return Some(Value::Number(serde_json::Number::from(i)));
    }
    if let Ok(f) = token.parse::<f64>() {
        if f.is_finite() {
            return serde_json::Number::from_f64(f).map(Value::Number);
        }
    }
    None
}

fn infer_setting_json_value(option: &str, raw: &str) -> Value {
    if option == "gcode" || option.ends_with("_gcode") {
        return Value::String(raw.to_string());
    }
    let trimmed = raw.trim();
    if trimmed.eq_ignore_ascii_case("true") {
        return Value::Bool(true);
    }
    if trimmed.eq_ignore_ascii_case("false") {
        return Value::Bool(false);
    }
    if let Some(num) = parse_scalar_number_json(trimmed) {
        return num;
    }
    if trimmed.contains(',') || trimmed.contains('\n') {
        let mut nums = Vec::new();
        let mut all_numeric = true;
        for part in trimmed.split(|c| c == ',' || c == '\n') {
            let p = part.trim();
            if p.is_empty() {
                continue;
            }
            if let Some(n) = parse_scalar_number_json(p) {
                nums.push(n);
            } else {
                all_numeric = false;
                break;
            }
        }
        if all_numeric && nums.len() >= 2 {
            return Value::Array(nums);
        }
    }
    Value::String(trimmed.to_string())
}

fn parse_i64_value(section: &str, option: &str, raw: &str) -> Result<i64, ConfigError> {
    let parsed = if let Some(hex) = raw.strip_prefix("0x").or_else(|| raw.strip_prefix("0X")) {
        i64::from_str_radix(hex, 16)
    } else {
        raw.parse::<i64>()
    };
    parsed.map_err(|_| ConfigError::InvalidValue {
        section: section.to_string(),
        option: option.to_ascii_lowercase(),
        raw: raw.to_string(),
        expected: "integer",
    })
}

fn parse_f64_value(section: &str, option: &str, raw: &str) -> Result<f64, ConfigError> {
    let val = raw
        .parse::<f64>()
        .map_err(|_| ConfigError::InvalidValue {
            section: section.to_string(),
            option: option.to_ascii_lowercase(),
            raw: raw.to_string(),
            expected: "float",
        })?;
    if !val.is_finite() {
        return Err(ConfigError::InvalidValue {
            section: section.to_string(),
            option: option.to_ascii_lowercase(),
            raw: raw.to_string(),
            expected: "finite float",
        });
    }
    Ok(val)
}

fn parse_bool_value(section: &str, option: &str, raw: &str) -> Result<bool, ConfigError> {
    match raw.to_ascii_lowercase().as_str() {
        "true" | "1" | "yes" | "on" => Ok(true),
        "false" | "0" | "no" | "off" => Ok(false),
        _ => Err(ConfigError::InvalidValue {
            section: section.to_string(),
            option: option.to_ascii_lowercase(),
            raw: raw.to_string(),
            expected: "boolean",
        }),
    }
}

fn normalize_newlines(input: &str) -> String {
    if input.contains('\r') {
        input.replace("\r\n", "\n").replace('\r', "\n")
    } else {
        input.to_string()
    }
}

fn split_autosave(data: &str) -> (String, String) {
    let (regular, rest) = if let Some(stripped) = data.strip_prefix(AUTOSAVE_MARKER) {
        ("", stripped)
    } else if let Some(pos) = data.find(&format!("\n{}", AUTOSAVE_MARKER)) {
        (&data[..pos], &data[pos + 1 + AUTOSAVE_MARKER.len()..])
    } else {
        return (data.to_string(), String::new());
    };

    let mut autosave_lines = Vec::new();
    for (idx, line) in rest.lines().enumerate() {
        // Skip remainder of the 3-line AUTOSAVE_HEADER banner.
        if idx <= 2
            && (line.is_empty()
                || line.contains("DO NOT EDIT THIS BLOCK OR BELOW")
                || line.trim() == "#*#")
        {
            continue;
        }
        let trimmed = line.trim_start();
        if let Some(after) = trimmed.strip_prefix("#*# ") {
            autosave_lines.push(after);
        } else if let Some(after) = trimmed.strip_prefix("#*#") {
            autosave_lines.push(after);
        }
    }

    (regular.to_string(), autosave_lines.join("\n"))
}

/// Strip `#` comments (matching `configfile.py` `line.find('#')`).
fn strip_hash_comment(line: &str) -> &str {
    match line.find('#') {
        Some(pos) => &line[..pos],
        None => line,
    }
}

/// Strip `;` inline comments matching Python `RawConfigParser(inline_comment_prefixes=(';', '#'))`:
/// `;` starts a comment only when at index 0 or immediately preceded by whitespace (outside quotes).
fn strip_inline_semicolon(s: &str) -> &str {
    let bytes = s.as_bytes();
    let mut in_single = false;
    let mut in_double = false;
    let mut escaped = false;
    for (i, &b) in bytes.iter().enumerate() {
        if escaped {
            escaped = false;
            continue;
        }
        if b == b'\\' && (in_single || in_double) {
            escaped = true;
            continue;
        }
        if b == b'\'' && !in_double {
            in_single = !in_single;
            continue;
        }
        if b == b'"' && !in_single {
            in_double = !in_double;
            continue;
        }
        if !in_single && !in_double && b == b';' {
            if i == 0 || bytes[i - 1].is_ascii_whitespace() {
                return s[..i].trim_end();
            }
        }
    }
    s
}

fn parse_section_header(line: &str) -> Option<&str> {
    let trimmed_start = line.trim_start();
    if !trimmed_start.starts_with('[') {
        return None;
    }
    let close_idx = trimmed_start.find(']')?;
    let header = &trimmed_start[1..close_idx];
    if header.is_empty() {
        return None;
    }
    let after = strip_inline_semicolon(trimmed_start[close_idx + 1..].trim());
    if !after.is_empty() {
        return None;
    }
    Some(header)
}

fn split_option_line(line: &str) -> Option<(&str, &str)> {
    let eq_pos = line.find('=');
    let colon_pos = line.find(':');
    let sep_pos = match (eq_pos, colon_pos) {
        (Some(e), Some(c)) => e.min(c),
        (Some(e), None) => e,
        (None, Some(c)) => c,
        (None, None) => return None,
    };
    let key = line[..sep_pos].trim();
    if key.is_empty() {
        return None;
    }
    let val = strip_inline_semicolon(line[sep_pos + 1..].trim());
    Some((key, val))
}

fn flush_active_option(
    map: &mut OrderedConfigMap,
    cur_section: &Option<String>,
    cur_option: &mut Option<(String, Vec<String>)>,
) {
    if let (Some(sec), Some((opt, mut lines))) = (cur_section.as_ref(), cur_option.take()) {
        while lines.len() > 1 && lines.last().is_some_and(|l| l.is_empty()) {
            lines.pop();
        }
        map.insert(sec, &opt, lines.join("\n"));
    }
}

fn parse_regular_buffer(
    data: &str,
    source_path: &Path,
    allow_includes: bool,
    out_map: &mut OrderedConfigMap,
    included_files: &mut Vec<PathBuf>,
    include_stack: &mut Vec<PathBuf>,
) -> Result<(), ConfigError> {
    let mut cur_section: Option<String> = None;
    let mut cur_option: Option<(String, Vec<String>)> = None;

    for (idx, raw_line) in data.split('\n').enumerate() {
        let line_no = idx + 1;
        let no_hash = strip_hash_comment(raw_line);

        if no_hash.trim().is_empty() {
            // In Python RawConfigParser(empty_lines_in_values=True), blank lines inside
            // an active multiline value append an empty string (trimmed if trailing).
            if let Some((_, ref mut lines)) = cur_option {
                lines.push(String::new());
            }
            continue;
        }

        let is_indented = no_hash.starts_with(' ') || no_hash.starts_with('\t');
        let trimmed = no_hash.trim();
        if trimmed.starts_with(';') {
            continue;
        }

        if is_indented && cur_option.is_some() && parse_section_header(no_hash).is_none() {
            let cleaned = strip_inline_semicolon(trimmed);
            if let Some((_, ref mut lines)) = cur_option {
                lines.push(cleaned.to_string());
            }
            continue;
        }

        if let Some(header) = parse_section_header(no_hash) {
            flush_active_option(out_map, &cur_section, &mut cur_option);
            if allow_includes && header.starts_with("include ") {
                let spec = header["include ".len()..].trim();
                if spec.is_empty() {
                    return Err(ConfigError::Syntax {
                        path: source_path.to_path_buf(),
                        line: line_no,
                        message: "Empty [include] directive".to_string(),
                    });
                }
                cur_section = None;
                let base_dir = source_path.parent().unwrap_or_else(|| Path::new("."));
                let matched = resolve_include_glob(base_dir, spec);
                if matched.is_empty() && !glob_has_magic(spec) {
                    return Err(ConfigError::MissingInclude {
                        from: source_path.to_path_buf(),
                        spec: spec.to_string(),
                    });
                }
                for inc_path in matched {
                    let canon = canonical_or_clean(&inc_path);
                    if include_stack.contains(&canon) {
                        let mut chain = include_stack.clone();
                        chain.push(canon);
                        return Err(ConfigError::IncludeCycle { chain });
                    }
                    let inc_raw = fs::read_to_string(&inc_path).map_err(|e| ConfigError::Io {
                        path: inc_path.clone(),
                        message: e.to_string(),
                    })?;
                    let inc_norm = normalize_newlines(&inc_raw);
                    included_files.push(inc_path.clone());
                    include_stack.push(canon);
                    let res = parse_regular_buffer(
                        &inc_norm,
                        &inc_path,
                        true,
                        out_map,
                        included_files,
                        include_stack,
                    );
                    include_stack.pop();
                    res?;
                }
            } else {
                let sec_name = header.trim().to_string();
                out_map.ensure_section(&sec_name);
                cur_section = Some(sec_name);
            }
            continue;
        }

        if cur_section.is_none() {
            return Err(ConfigError::Syntax {
                path: source_path.to_path_buf(),
                line: line_no,
                message: format!("Option line outside of any [section]: {:?}", trimmed),
            });
        }

        if let Some((opt_key, opt_val)) = split_option_line(no_hash) {
            flush_active_option(out_map, &cur_section, &mut cur_option);
            cur_option = Some((opt_key.to_ascii_lowercase(), vec![opt_val.to_string()]));
        } else {
            return Err(ConfigError::Syntax {
                path: source_path.to_path_buf(),
                line: line_no,
                message: format!("Unable to parse config line: {:?}", trimmed),
            });
        }
    }

    flush_active_option(out_map, &cur_section, &mut cur_option);
    Ok(())
}

/// Comment out any option (and its continuation lines) in `regular_raw` that is now
/// overridden in `autosave_map`, preserving all existing user comments verbatim.
fn comment_out_overridden_options(regular_raw: &str, autosave_map: &OrderedConfigMap) -> String {
    let mut out_lines = Vec::new();
    let mut cur_section: Option<String> = None;
    let mut commenting_continuation = false;

    for raw_line in regular_raw.split('\n') {
        let no_hash = strip_hash_comment(raw_line);
        let trimmed = no_hash.trim();

        if trimmed.is_empty() || trimmed.starts_with(';') {
            out_lines.push(raw_line.to_string());
            continue;
        }

        let is_indented = no_hash.starts_with(' ') || no_hash.starts_with('\t');
        if is_indented && parse_section_header(no_hash).is_none() {
            if commenting_continuation {
                out_lines.push(format!("#{}", raw_line));
            } else {
                out_lines.push(raw_line.to_string());
            }
            continue;
        }

        commenting_continuation = false;

        if let Some(header) = parse_section_header(no_hash) {
            if header.starts_with("include ") {
                cur_section = None;
            } else {
                cur_section = Some(header.trim().to_string());
            }
            out_lines.push(raw_line.to_string());
            continue;
        }

        if let (Some(sec), Some((opt_key, _))) = (cur_section.as_deref(), split_option_line(no_hash))
        {
            if autosave_map.get(sec, opt_key).is_some() {
                commenting_continuation = true;
                out_lines.push(format!("#{}", raw_line));
                continue;
            }
        }

        out_lines.push(raw_line.to_string());
    }

    out_lines.join("\n")
}

fn canonical_or_clean(path: &Path) -> PathBuf {
    if let Ok(canon) = fs::canonicalize(path) {
        return canon;
    }
    let mut out = PathBuf::new();
    for comp in path.components() {
        match comp {
            Component::CurDir => {}
            Component::ParentDir => {
                out.pop();
            }
            other => out.push(other.as_os_str()),
        }
    }
    out
}

fn glob_has_magic(spec: &str) -> bool {
    spec.contains('*') || spec.contains('?') || spec.contains('[')
}

fn resolve_include_glob(base_dir: &Path, spec: &str) -> Vec<PathBuf> {
    let spec_path = Path::new(spec);
    if !glob_has_magic(spec) {
        let full = if spec_path.is_absolute() {
            spec_path.to_path_buf()
        } else {
            base_dir.join(spec_path)
        };
        return if full.is_file() {
            vec![full]
        } else {
            Vec::new()
        };
    }

    let (start_dir, rel_spec) = if spec_path.is_absolute() {
        (
            PathBuf::from("/"),
            spec.trim_start_matches('/').to_string(),
        )
    } else {
        (base_dir.to_path_buf(), spec.to_string())
    };

    let segments: Vec<&str> = rel_spec.split('/').filter(|s| !s.is_empty()).collect();
    let mut results = Vec::new();
    glob_walk(&start_dir, &segments, 0, &mut results);
    results.sort();
    results.dedup();
    results
}

fn glob_walk(dir: &Path, segments: &[&str], idx: usize, results: &mut Vec<PathBuf>) {
    if idx >= segments.len() {
        if dir.is_file() {
            results.push(dir.to_path_buf());
        }
        return;
    }

    let seg = segments[idx];
    if seg == "." {
        glob_walk(dir, segments, idx + 1, results);
        return;
    }
    if seg == ".." {
        if let Some(parent) = dir.parent() {
            glob_walk(parent, segments, idx + 1, results);
        }
        return;
    }
    if seg == "**" {
        // Match zero directories or recurse into subdirectories.
        glob_walk(dir, segments, idx + 1, results);
        if let Ok(entries) = fs::read_dir(dir) {
            let mut subdirs: Vec<PathBuf> = entries
                .flatten()
                .map(|e| e.path())
                .filter(|p| p.is_dir())
                .collect();
            subdirs.sort();
            for sub in subdirs {
                glob_walk(&sub, segments, idx, results);
            }
        }
        return;
    }

    if !glob_has_magic(seg) {
        let next = dir.join(seg);
        if idx + 1 == segments.len() {
            if next.is_file() {
                results.push(next);
            }
        } else if next.is_dir() {
            glob_walk(&next, segments, idx + 1, results);
        }
        return;
    }

    let Ok(entries) = fs::read_dir(dir) else {
        return;
    };
    let mut candidates: Vec<(String, PathBuf)> = entries
        .flatten()
        .filter_map(|e| {
            let name = e.file_name().to_str()?.to_string();
            Some((name, e.path()))
        })
        .collect();
    candidates.sort_by(|a, b| a.0.cmp(&b.0));

    for (name, path) in candidates {
        // Like Python's `glob`, leading-dot hidden entries only match an explicit leading `.`.
        if name.starts_with('.') && !seg.starts_with('.') {
            continue;
        }
        if wildcard_match(seg.as_bytes(), name.as_bytes()) {
            if idx + 1 == segments.len() {
                if path.is_file() {
                    results.push(path);
                }
            } else if path.is_dir() {
                glob_walk(&path, segments, idx + 1, results);
            }
        }
    }
}

fn wildcard_match(pattern: &[u8], text: &[u8]) -> bool {
    let mut p = 0usize;
    let mut t = 0usize;
    let mut star_p: Option<usize> = None;
    let mut star_t = 0usize;

    while t < text.len() {
        if p < pattern.len() && (pattern[p] == b'?' || (pattern[p] != b'*' && pattern[p] != b'[' && pattern[p] == text[t])) {
            p += 1;
            t += 1;
        } else if p < pattern.len() && pattern[p] == b'[' {
            if let Some((matched, next_p)) = match_char_class(&pattern[p..], text[t]) {
                if matched {
                    p += next_p;
                    t += 1;
                    continue;
                }
            }
            if let Some(sp) = star_p {
                p = sp + 1;
                star_t += 1;
                t = star_t;
            } else {
                return false;
            }
        } else if p < pattern.len() && pattern[p] == b'*' {
            star_p = Some(p);
            star_t = t;
            p += 1;
        } else if let Some(sp) = star_p {
            p = sp + 1;
            star_t += 1;
            t = star_t;
        } else {
            return false;
        }
    }

    while p < pattern.len() && pattern[p] == b'*' {
        p += 1;
    }
    p == pattern.len()
}

fn match_char_class(pattern: &[u8], ch: u8) -> Option<(bool, usize)> {
    // pattern[0] == b'['
    if pattern.len() < 2 {
        return None;
    }
    let mut idx = 1usize;
    let negate = if pattern[idx] == b'!' || pattern[idx] == b'^' {
        idx += 1;
        true
    } else {
        false
    };
    let mut matched = false;
    let mut first = true;
    while idx < pattern.len() {
        let c = pattern[idx];
        if c == b']' && !first {
            return Some((if negate { !matched } else { matched }, idx + 1));
        }
        first = false;
        if idx + 2 < pattern.len() && pattern[idx + 1] == b'-' && pattern[idx + 2] != b']' {
            let end = pattern[idx + 2];
            if ch >= c && ch <= end {
                matched = true;
            }
            idx += 3;
        } else {
            if ch == c {
                matched = true;
            }
            idx += 1;
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    fn repo_root() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .expect("workspace root")
            .to_path_buf()
    }

    fn make_temp_dir(label: &str) -> PathBuf {
        let seq = TMP_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "k2klippy_cfg_test_{}_{}_{}",
            label,
            std::process::id(),
            seq
        ));
        fs::create_dir_all(&dir).expect("create temp dir");
        dir
    }

    #[test]
    fn loads_real_repo_k2_and_k2plus_configs() {
        let root = repo_root();

        let stage2 = KlipperConfig::load(root.join("config/mainline_stage2.cfg"))
            .expect("load mainline_stage2.cfg");
        assert_eq!(stage2.get_str("printer", "kinematics").unwrap(), "corexy");
        assert_eq!(stage2.get_f64("printer", "max_velocity").unwrap(), 800.0);
        assert_eq!(stage2.get_int("mcu", "baud").unwrap(), 230_400);
        assert_eq!(
            stage2.get_int_list("bed_mesh", "probe_count").unwrap(),
            vec![7, 7]
        );
        let stage2_macros = stage2.sections_with_prefix("gcode_macro ");
        assert!(
            stage2_macros.len() >= 60,
            "expected >= 60 macros in mainline_stage2.cfg, got {}",
            stage2_macros.len()
        );
        // Verify semicolon inside double-quoted string in RESPOND / action_raise_error was preserved!
        let check_gcode = stage2
            .get_multiline("gcode_macro _NOZZLE_CLEAN_CHECK", "gcode")
            .unwrap();
        assert!(
            check_gcode.contains("; check the nozzle"),
            "semicolon after ')' inside macro string must not be stripped: {check_gcode}"
        );

        let k2plus = KlipperConfig::load(root.join("config/mainline_stage2_k2plus.cfg"))
            .expect("load mainline_stage2_k2plus.cfg");
        assert_eq!(k2plus.get_str("printer", "kinematics").unwrap(), "corexy");
        assert_eq!(k2plus.get_f64("printer", "max_accel").unwrap(), 30_000.0);
        assert_eq!(k2plus.get_f64("printer", "max_z_velocity").unwrap(), 30.0);
        assert!(k2plus.sections_with_prefix("gcode_macro ").len() >= 60);

        let overrides = KlipperConfig::load(root.join("config/k2plus-overrides.example.cfg"))
            .expect("load k2plus-overrides.example.cfg");
        assert_eq!(
            overrides
                .get_bool("gcode_macro START_PRINT", "variable_scrub_strip")
                .unwrap(),
            false
        );
        assert_eq!(overrides.get_bool("hark_update", "notify").unwrap(), false);
        assert_eq!(
            overrides.get_int("hark_update", "check_interval").unwrap(),
            0
        );

        let stage1 = KlipperConfig::load(root.join("config/mainline_printer.cfg"))
            .expect("load mainline_printer.cfg");
        assert_eq!(stage1.get_str("printer", "kinematics").unwrap(), "none");
        assert_eq!(
            stage1
                .get_str_list("multi_pin chamber_led_pins", "pins")
                .unwrap(),
            vec!["PB0".to_string(), "PA12".to_string()]
        );
    }

    #[test]
    fn resolves_includes_in_sorted_glob_order_and_detects_cycles() {
        let dir = make_temp_dir("includes");
        let conf_d = dir.join("conf.d");
        fs::create_dir_all(&conf_d).unwrap();

        fs::write(
            conf_d.join("10-first.cfg"),
            "[printer]\nmax_velocity: 300\nmax_accel: 5000\n",
        )
        .unwrap();
        fs::write(
            conf_d.join("20-second.cfg"),
            "[printer]\nmax_velocity: 500 ; inline semicolon comment\n",
        )
        .unwrap();
        fs::write(
            dir.join("printer.cfg"),
            "# Top comment\n[printer]\nkinematics = corexy\nmax_velocity = 100\n\n[include conf.d/*.cfg]\n[include optional_*.cfg]\n",
        )
        .unwrap();

        let cfg = KlipperConfig::load(dir.join("printer.cfg")).expect("load with includes");
        assert_eq!(cfg.included_files().len(), 2);
        assert_eq!(cfg.get_str("printer", "kinematics").unwrap(), "corexy");
        assert_eq!(cfg.get_int("printer", "max_velocity").unwrap(), 500);
        assert_eq!(cfg.get_int("printer", "max_accel").unwrap(), 5000);

        // Missing non-glob include must return MissingInclude error.
        fs::write(dir.join("missing.cfg"), "[include does_not_exist.cfg]\n").unwrap();
        assert!(matches!(
            KlipperConfig::load(dir.join("missing.cfg")),
            Err(ConfigError::MissingInclude { .. })
        ));

        // Recursive include cycle must return IncludeCycle error.
        fs::write(dir.join("a.cfg"), "[include b.cfg]\n").unwrap();
        fs::write(dir.join("b.cfg"), "[include a.cfg]\n").unwrap();
        assert!(matches!(
            KlipperConfig::load(dir.join("a.cfg")),
            Err(ConfigError::IncludeCycle { .. })
        ));

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn save_config_round_trip_preserves_user_comments_and_overrides_values() {
        let dir = make_temp_dir("save_cfg");
        let cfg_path = dir.join("printer.cfg");
        let initial = "\
# User top-level header comment — MUST BE PRESERVED!
[printer]
kinematics: none
max_velocity: 200

# User extruder PID tuning note
[extruder]
control: watermark
pid_Kp: 10.0
pid_Ki: 0.5
pid_Kd: 80.0
nozzle_diameter: 0.400
";
        fs::write(&cfg_path, initial).unwrap();

        let mut cfg = KlipperConfig::load(&cfg_path).unwrap();
        assert_eq!(cfg.get_str("extruder", "control").unwrap(), "watermark");
        assert!(!cfg.save_config_pending());

        cfg.set_save_config("extruder", "control", "pid");
        cfg.set_save_config("extruder", "pid_kp", "24.125");
        cfg.set_save_config("extruder", "pid_ki", "1.875");
        cfg.set_save_config("extruder", "pid_kd", "78.500");
        cfg.set_save_config(
            "bed_mesh default",
            "points",
            "\n0.010, -0.020\n0.005, 0.015",
        );
        assert!(cfg.save_config_pending());

        cfg.save_config().expect("atomic save_config");
        assert!(!cfg.save_config_pending());

        let disk_text = fs::read_to_string(&cfg_path).unwrap();
        assert!(disk_text.contains("# User top-level header comment — MUST BE PRESERVED!"));
        assert!(disk_text.contains("# User extruder PID tuning note"));
        assert!(disk_text.contains("#control: watermark"));
        assert!(disk_text.contains("#pid_Kp: 10.0"));
        assert!(disk_text.contains("nozzle_diameter: 0.400"));
        assert!(disk_text.contains(AUTOSAVE_MARKER));

        // Reload from disk and verify saved overrides apply cleanly!
        let reloaded = KlipperConfig::load(&cfg_path).expect("reload saved config");
        assert_eq!(reloaded.get_str("extruder", "control").unwrap(), "pid");
        assert_eq!(reloaded.get_f64("extruder", "pid_kp").unwrap(), 24.125);
        assert_eq!(reloaded.get_f64("extruder", "nozzle_diameter").unwrap(), 0.4);
        assert_eq!(
            reloaded
                .get_f64_list("bed_mesh default", "points")
                .unwrap(),
            vec![0.010, -0.020, 0.005, 0.015]
        );

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn emits_typed_settings_json_and_preserves_symlinks_on_save_config() {
        let root = repo_root();
        let k2plus = KlipperConfig::load(root.join("config/mainline_stage2_k2plus.cfg")).unwrap();
        let status = k2plus.get_status();

        // Raw `config` stays strings, while `settings` holds typed numbers/bools/arrays!
        assert_eq!(status["config"]["bed_mesh"]["mesh_min"], json!("5, 5"));
        assert_eq!(status["settings"]["bed_mesh"]["mesh_min"], json!([5, 5]));
        assert_eq!(status["settings"]["bed_mesh"]["mesh_max"], json!([345, 345]));
        assert_eq!(status["settings"]["bed_mesh"]["probe_count"], json!([9, 9]));
        assert_eq!(status["settings"]["bed_mesh"]["adaptive_margin"], json!(5));
        assert_eq!(status["settings"]["k2_cfs"]["cutter_retract_speed"], json!(6));
        assert_eq!(status["settings"]["k2_cfs"]["allow_actuation"], json!(true));
        assert_eq!(status["settings"]["printer"]["kinematics"], json!("corexy"));
        assert_eq!(
            status["settings"]["gcode_macro pause"]["rename_existing"],
            json!("PAUSE_BASE")
        );

        // Verify symlinked `printer.cfg` remains a symlink and updates its target file on `save_config()`.
        let dir = make_temp_dir("symlink_save");
        let target_dir = dir.join("real");
        fs::create_dir_all(&target_dir).unwrap();
        let real_cfg = target_dir.join("real_printer.cfg");
        let link_cfg = dir.join("printer.cfg");
        fs::write(&real_cfg, "[printer]\nkinematics: none\nmax_velocity: 100\n").unwrap();
        std::os::unix::fs::symlink(&real_cfg, &link_cfg).unwrap();

        let mut cfg = KlipperConfig::load(&link_cfg).unwrap();
        cfg.set_save_config("printer", "max_velocity", "250");
        cfg.save_config().unwrap();

        assert!(
            fs::symlink_metadata(&link_cfg)
                .unwrap()
                .file_type()
                .is_symlink(),
            "save_config() must preserve symlink at printer.cfg"
        );
        let reloaded = KlipperConfig::load(&real_cfg).unwrap();
        assert_eq!(reloaded.get_int("printer", "max_velocity").unwrap(), 250);

        let _ = fs::remove_dir_all(&dir);
    }
}
