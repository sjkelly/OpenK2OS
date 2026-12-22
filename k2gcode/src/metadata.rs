use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;
use std::fs::File;
use std::io::{self, BufRead, BufReader, Read, Seek, SeekFrom};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};

use crate::gcode::{is_m486_command_line, split_line_ending, trim_ascii_ws};
use crate::preprocess::{
    preprocess_file_with_objects, Mode, PreprocessOptions, IO_BUFFER_BYTES,
};
use crate::thumbnails::{
    parse_thumbnails_from_bytes, write_thumbnails_atomic, ExtractedThumbnail,
    ThumbnailStreamCollector,
};

pub use crate::preprocess::ObjectDefinition;
pub use crate::thumbnails::ThumbnailInfo;

/// Non-thumbnail header bytes retained for slicer identity, defines, and startup G-code (1 MiB).
const HEADER_TEXT_CAP_BYTES: usize = 1024 * 1024;
/// Hard ceiling on total header scan including large embedded base64 thumbnails (16 MiB).
const HEADER_TOTAL_SCAN_CAP_BYTES: u64 = 16 * 1024 * 1024;
/// Tail window read for footer slicer metadata and `gcode_end_byte` (1 MiB).
const FOOTER_WINDOW_BYTES: u64 = 1024 * 1024;

static UUID_FALLBACK_COUNTER: AtomicU64 = AtomicU64::new(1);

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GcodeMetadata {
    pub size: u64,
    pub modified: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub uuid: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub slicer: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub slicer_version: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gcode_start_byte: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gcode_end_byte: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub layer_count: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub object_height: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub first_layer_height: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub layer_height: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub first_layer_bed_temp: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub first_layer_extr_temp: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chamber_temp: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub filament_name: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub filament_type: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub filament_total: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub filament_weight_total: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub filament_weights: Option<Vec<f64>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nozzle_diameter: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub estimated_time: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thumbnails: Option<Vec<ThumbnailInfo>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub objects: Option<Vec<ObjectDefinition>>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SlicerKind {
    PrusaFamily,
    Slic3rPe,
    Slic3r,
    CrealityCura,
    Cura,
    Simplify3D { is_v5: bool },
    Kisslicer,
    IdeaMaker,
    IceSl,
    KiriMoto,
    Unknown,
}

impl SlicerKind {
    fn supports_object_processing(self) -> bool {
        matches!(
            self,
            SlicerKind::PrusaFamily
                | SlicerKind::Slic3rPe
                | SlicerKind::Slic3r
                | SlicerKind::CrealityCura
                | SlicerKind::Cura
                | SlicerKind::IdeaMaker
        )
    }

    fn preprocess_mode(self) -> Mode {
        match self {
            SlicerKind::PrusaFamily | SlicerKind::Slic3rPe | SlicerKind::Slic3r => Mode::Slicer,
            SlicerKind::CrealityCura | SlicerKind::Cura => Mode::Cura,
            SlicerKind::IdeaMaker => Mode::IdeaMaker,
            _ => Mode::Auto,
        }
    }
}

struct GcodeWindows {
    size: u64,
    modified: f64,
    header_text: String,
    footer_text: Option<String>,
    scanned_whole_file: bool,
    gcode_start_byte: Option<u64>,
    gcode_end_byte: Option<u64>,
    has_existing_defines: bool,
    has_m486: bool,
    extracted_thumbs: Vec<ExtractedThumbnail>,
}

impl GcodeWindows {
    fn footer_str(&self) -> &str {
        self.footer_text.as_deref().unwrap_or(&self.header_text)
    }
}

/// High-level metadata, object-preprocessing, and thumbnail extraction entry point for `k2raker`
/// and `k2gcode metadata`, matching Moonraker `v0.9.3` (`components/file_manager/metadata.py`).
pub fn extract_metadata(
    gcode_path: &Path,
    gcodes_root: Option<&Path>,
    check_objects: bool,
) -> io::Result<GcodeMetadata> {
    let target_path = resolve_gcode_path(gcode_path, gcodes_root);

    let mut windows = read_gcode_windows(&target_path, !check_objects)?;
    let (mut kind, mut slicer_name, mut slicer_version) = identify_slicer(&windows.header_text);

    if check_objects {
        let should_preprocess = !windows.has_existing_defines
            && (windows.has_m486 || kind.supports_object_processing());
        if should_preprocess {
            let mode = if windows.has_m486 {
                Mode::M486
            } else {
                kind.preprocess_mode()
            };
            let opts = PreprocessOptions { mode, output: None };
            let mut did_rewrite = false;
            if let Ok((summary, _objs)) = preprocess_file_with_objects(&target_path, &opts) {
                if !summary.already_processed && summary.objects_defined > 0 {
                    did_rewrite = true;
                }
            }
            // Re-read updated size, mtime, byte offsets, objects, and extract thumbnails once.
            if did_rewrite || windows.extracted_thumbs.is_empty() {
                windows = read_gcode_windows(&target_path, true)?;
                let ident = identify_slicer(&windows.header_text);
                kind = ident.0;
                slicer_name = ident.1;
                slicer_version = ident.2;
            }
        } else {
            // Collect thumbnails without rewriting the G-code file.
            windows = read_gcode_windows(&target_path, true)?;
        }
    }

    let thumbnails = write_thumbnails_atomic(&target_path, &windows.extracted_thumbs);
    let objects = parse_objects_from_header(&windows.header_text);

    let mut meta = GcodeMetadata {
        size: windows.size,
        modified: windows.modified,
        uuid: Some(generate_uuid_v4()),
        slicer: Some(slicer_name),
        slicer_version,
        gcode_start_byte: windows.gcode_start_byte,
        gcode_end_byte: windows.gcode_end_byte,
        layer_count: None,
        object_height: None,
        first_layer_height: None,
        layer_height: None,
        first_layer_bed_temp: None,
        first_layer_extr_temp: None,
        chamber_temp: None,
        filament_name: None,
        filament_type: None,
        filament_total: None,
        filament_weight_total: None,
        filament_weights: None,
        nozzle_diameter: None,
        estimated_time: None,
        thumbnails,
        objects,
    };

    populate_slicer_fields(kind, &windows, &mut meta);

    Ok(meta)
}

/// Read only the header of `gcode_path` (constant memory) and parse `EXCLUDE_OBJECT_DEFINE` entries.
pub fn parse_objects_from_file_header(gcode_path: &Path) -> io::Result<Vec<ObjectDefinition>> {
    let file = File::open(gcode_path)?;
    let mut reader = BufReader::with_capacity(IO_BUFFER_BYTES, file);
    let mut raw_line = Vec::with_capacity(512);
    let mut thumb_skip = ThumbnailStreamCollector::new();
    let mut header_buf: Vec<u8> = Vec::with_capacity(64 * 1024);
    let mut total_scanned: u64 = 0;

    loop {
        raw_line.clear();
        let n = reader.read_until(b'\n', &mut raw_line)?;
        if n == 0 {
            break;
        }
        total_scanned += n as u64;
        if !thumb_skip.feed_line(&raw_line) {
            header_buf.extend_from_slice(&raw_line);
        }
        if !thumb_skip.is_in_block()
            && (header_buf.len() >= HEADER_TEXT_CAP_BYTES
                || total_scanned >= HEADER_TOTAL_SCAN_CAP_BYTES)
        {
            break;
        }
    }

    let text = String::from_utf8_lossy(&header_buf);
    Ok(parse_objects_from_header(&text).unwrap_or_default())
}

/// Parse `EXCLUDE_OBJECT_DEFINE` lines from G-code header text, matching
/// `nix/patch-moonraker-k2gcode.py` (`BaseSlicer.parse_objects`) 1:1.
pub fn parse_objects_from_header(header_text: &str) -> Option<Vec<ObjectDefinition>> {
    let mut objects: Vec<ObjectDefinition> = Vec::new();
    let mut seen: HashSet<String> = HashSet::new();

    for raw_line in header_text.lines() {
        let line = raw_line.trim();
        let Some(after_cmd) = line.strip_prefix("EXCLUDE_OBJECT_DEFINE") else {
            continue;
        };
        if !after_cmd.is_empty() && !after_cmd.starts_with([' ', '\t']) {
            continue;
        }
        let rest = after_cmd.trim();
        if rest.is_empty() {
            continue;
        }

        let Ok(tokens) = shlex_split_gcode_params(rest) else {
            continue;
        };

        let mut params: HashMap<String, String> = HashMap::new();
        for tok in tokens {
            if let Some((k, v)) = tok.split_once('=') {
                params.insert(k.to_ascii_uppercase(), v.to_string());
            } else if tok.eq_ignore_ascii_case("RESET") {
                params.insert("RESET".to_string(), String::new());
            }
        }

        if params.contains_key("RESET") {
            objects.clear();
            seen.clear();
            continue;
        }

        let Some(obj_name) = params.get("NAME").cloned() else {
            continue;
        };
        if obj_name.is_empty() || seen.contains(&obj_name) {
            continue;
        }
        seen.insert(obj_name.clone());

        let center = params.get("CENTER").and_then(|center_raw| {
            let wrapped = format!("[{}]", center_raw);
            let vals: Vec<f64> = serde_json::from_str(&wrapped).ok()?;
            if vals.len() >= 2 && vals[0].is_finite() && vals[1].is_finite() {
                Some([vals[0], vals[1]])
            } else {
                None
            }
        });

        let polygon = params.get("POLYGON").and_then(|poly_raw| {
            let raw_items: Vec<serde_json::Value> = serde_json::from_str(poly_raw).ok()?;
            let mut pts = Vec::with_capacity(raw_items.len());
            for item in raw_items {
                if let serde_json::Value::Array(arr) = item {
                    if arr.len() >= 2 {
                        if let (Some(x), Some(y)) = (arr[0].as_f64(), arr[1].as_f64()) {
                            if x.is_finite() && y.is_finite() {
                                pts.push([x, y]);
                            }
                        }
                    }
                }
            }
            Some(pts)
        });

        objects.push(ObjectDefinition {
            name: obj_name,
            center,
            polygon,
        });
    }

    if objects.is_empty() {
        None
    } else {
        Some(objects)
    }
}

/// POSIX `shlex` (`whitespace_split=True`, `commenters="#;"`) tokenizer for Klipper macro lines.
fn shlex_split_gcode_params(input: &str) -> Result<Vec<String>, ()> {
    let mut tokens: Vec<String> = Vec::new();
    let mut cur = String::new();
    let mut in_token = false;
    let mut chars = input.chars().peekable();

    #[derive(Clone, Copy, PartialEq, Eq)]
    enum Quote {
        None,
        Single,
        Double,
    }
    let mut quote = Quote::None;

    while let Some(c) = chars.next() {
        match quote {
            Quote::None => match c {
                ' ' | '\t' | '\r' | '\n' => {
                    if in_token {
                        tokens.push(std::mem::take(&mut cur));
                        in_token = false;
                    }
                }
                '#' | ';' => {
                    // Comment runs to end of line
                    break;
                }
                '\'' => {
                    in_token = true;
                    quote = Quote::Single;
                }
                '"' => {
                    in_token = true;
                    quote = Quote::Double;
                }
                '\\' => {
                    in_token = true;
                    if let Some(escaped) = chars.next() {
                        cur.push(escaped);
                    }
                }
                other => {
                    in_token = true;
                    cur.push(other);
                }
            },
            Quote::Single => {
                if c == '\'' {
                    quote = Quote::None;
                } else {
                    cur.push(c);
                }
            }
            Quote::Double => match c {
                '"' => {
                    quote = Quote::None;
                }
                '\\' => {
                    if let Some(&next_c) = chars.peek() {
                        if matches!(next_c, '"' | '\\' | '$' | '`') {
                            cur.push(chars.next().unwrap());
                        } else {
                            cur.push('\\');
                        }
                    } else {
                        return Err(());
                    }
                }
                other => cur.push(other),
            },
        }
    }

    if quote != Quote::None {
        return Err(());
    }
    if in_token {
        tokens.push(cur);
    }
    Ok(tokens)
}

fn resolve_gcode_path(gcode_path: &Path, gcodes_root: Option<&Path>) -> PathBuf {
    if gcode_path.exists() {
        return gcode_path.to_path_buf();
    }
    if gcode_path.is_relative() {
        if let Some(root) = gcodes_root {
            let joined = root.join(gcode_path);
            if joined.exists() {
                return joined;
            }
        }
    }
    gcode_path.to_path_buf()
}

fn system_time_to_f64(st: io::Result<SystemTime>) -> f64 {
    match st {
        Ok(t) => match t.duration_since(UNIX_EPOCH) {
            Ok(d) => d.as_secs_f64(),
            Err(_) => 0.0,
        },
        Err(_) => 0.0,
    }
}

#[inline]
fn is_gm_command_line(raw_no_nl: &[u8]) -> bool {
    let s = trim_ascii_ws(raw_no_nl);
    if s.len() < 2 {
        return false;
    }
    let first = s[0];
    if !matches!(first, b'G' | b'g' | b'M' | b'm') {
        return false;
    }
    let mut idx = 1usize;
    while idx < s.len() && s[idx].is_ascii_digit() {
        idx += 1;
    }
    if idx == 1 {
        return false;
    }
    if idx == s.len() {
        return true;
    }
    matches!(s[idx], b' ' | b'\t' | b';')
}

#[inline]
fn is_define_line(raw_no_nl: &[u8]) -> bool {
    let s = trim_ascii_ws(raw_no_nl);
    if s.is_empty() || s[0] == b';' {
        return false;
    }
    let end = s
        .iter()
        .position(|&b| b == b' ' || b == b'\t')
        .unwrap_or(s.len());
    let cmd = &s[..end];
    cmd.eq_ignore_ascii_case(b"EXCLUDE_OBJECT_DEFINE")
        || cmd.eq_ignore_ascii_case(b"DEFINE_OBJECT")
}

fn read_gcode_windows(path: &Path, decode_thumbnails: bool) -> io::Result<GcodeWindows> {
    let file = File::open(path)?;
    let fs_meta = file.metadata()?;
    let size: u64 = fs_meta.len();
    let modified = system_time_to_f64(fs_meta.modified());

    let mut reader = BufReader::with_capacity(IO_BUFFER_BYTES, file);
    let mut raw_line: Vec<u8> = Vec::with_capacity(512);
    let mut header_buf: Vec<u8> = Vec::with_capacity((size.min(64 * 1024)) as usize);
    let mut thumb_collector = ThumbnailStreamCollector::new();

    let mut offset: u64 = 0;
    let mut gcode_start_byte: Option<u64> = None;
    let mut header_last_gm_end: Option<u64> = None;
    let mut has_existing_defines = false;
    let mut has_m486 = false;
    let mut in_skip_thumb = false;

    loop {
        raw_line.clear();
        let n = reader.read_until(b'\n', &mut raw_line)?;
        if n == 0 {
            break;
        }
        let line_start = offset;
        let line_end = offset + (n as u64);
        offset = line_end;

        let is_thumb_line = if decode_thumbnails {
            thumb_collector.feed_line(&raw_line)
        } else {
            track_thumb_skip_only(&raw_line, &mut in_skip_thumb)
        };
        let still_in_thumb = if decode_thumbnails {
            thumb_collector.is_in_block()
        } else {
            in_skip_thumb
        };

        if !is_thumb_line {
            let (raw_no_nl, _) = split_line_ending(&raw_line);
            if is_gm_command_line(raw_no_nl) {
                if gcode_start_byte.is_none() {
                    gcode_start_byte = Some(line_start);
                }
                header_last_gm_end = Some(line_end);
            }
            if !has_existing_defines && is_define_line(raw_no_nl) {
                has_existing_defines = true;
            }
            if !has_m486 && is_m486_command_line(raw_no_nl).is_some() {
                has_m486 = true;
            }
            if header_buf.len() < HEADER_TEXT_CAP_BYTES {
                let rem = HEADER_TEXT_CAP_BYTES - header_buf.len();
                if raw_line.len() <= rem {
                    header_buf.extend_from_slice(&raw_line);
                } else {
                    header_buf.extend_from_slice(&raw_line[..rem]);
                }
            }
        }

        if !still_in_thumb
            && (header_buf.len() >= HEADER_TEXT_CAP_BYTES || offset >= HEADER_TOTAL_SCAN_CAP_BYTES)
        {
            break;
        }
    }

    let scanned_whole_file = offset >= size && header_buf.len() < HEADER_TEXT_CAP_BYTES;
    let mut extracted_thumbs = if decode_thumbnails {
        thumb_collector.into_thumbnails()
    } else {
        Vec::new()
    };

    let header_text = String::from_utf8_lossy(&header_buf).into_owned();

    if scanned_whole_file {
        return Ok(GcodeWindows {
            size,
            modified,
            header_text,
            footer_text: None,
            scanned_whole_file: true,
            gcode_start_byte,
            gcode_end_byte: header_last_gm_end,
            has_existing_defines,
            has_m486,
            extracted_thumbs,
        });
    }

    // Seek to last 1 MiB for footer metadata & gcode_end_byte (strictly u64 arithmetic)
    let mut inner_file = reader.into_inner();
    let footer_start: u64 = size.saturating_sub(FOOTER_WINDOW_BYTES);
    inner_file.seek(SeekFrom::Start(footer_start))?;
    let mut footer_reader = BufReader::with_capacity(IO_BUFFER_BYTES, inner_file);

    let mut f_offset: u64 = footer_start;
    if footer_start > 0 {
        raw_line.clear();
        let skipped = footer_reader.read_until(b'\n', &mut raw_line)?;
        f_offset += skipped as u64;
    }

    let mut footer_buf: Vec<u8> = Vec::with_capacity((size - f_offset).min(FOOTER_WINDOW_BYTES) as usize);
    let mut footer_last_gm_end: Option<u64> = None;

    loop {
        raw_line.clear();
        let n = footer_reader.read_until(b'\n', &mut raw_line)?;
        if n == 0 {
            break;
        }
        let line_end = f_offset + (n as u64);
        f_offset = line_end;

        let (raw_no_nl, _) = split_line_ending(&raw_line);
        if is_gm_command_line(raw_no_nl) {
            footer_last_gm_end = Some(line_end);
        }
        footer_buf.extend_from_slice(&raw_line);
    }

    if decode_thumbnails && extracted_thumbs.is_empty() && !footer_buf.is_empty() {
        extracted_thumbs = parse_thumbnails_from_bytes(&footer_buf);
    }

    let footer_text = Some(String::from_utf8_lossy(&footer_buf).into_owned());

    Ok(GcodeWindows {
        size,
        modified,
        header_text,
        footer_text,
        scanned_whole_file: false,
        gcode_start_byte,
        gcode_end_byte: footer_last_gm_end.or(header_last_gm_end),
        has_existing_defines,
        has_m486,
        extracted_thumbs,
    })
}

/// Fast zero-decode thumbnail block skipper used during pre-check before `preprocess_file`.
fn track_thumb_skip_only(raw_line: &[u8], in_block: &mut bool) -> bool {
    let (no_nl, _) = split_line_ending(raw_line);
    let trimmed = trim_ascii_ws(no_nl);
    if trimmed.is_empty() {
        return *in_block;
    }
    if trimmed[0] != b';' {
        *in_block = false;
        return false;
    }
    let after = trim_ascii_ws(&trimmed[1..]);
    let end1 = after
        .iter()
        .position(|&b| b == b' ' || b == b'\t')
        .unwrap_or(after.len());
    let tag = &after[..end1];
    let is_thumb_tag = tag.eq_ignore_ascii_case(b"thumbnail")
        || tag.eq_ignore_ascii_case(b"thumbnail_JPG")
        || tag.eq_ignore_ascii_case(b"jpg")
        || tag.eq_ignore_ascii_case(b"jpeg")
        || tag.eq_ignore_ascii_case(b"png");
    if is_thumb_tag {
        let rest = trim_ascii_ws(&after[end1..]);
        if rest.len() >= 5 && rest[..5].eq_ignore_ascii_case(b"begin") {
            *in_block = true;
            return true;
        }
        if rest.len() >= 3 && rest[..3].eq_ignore_ascii_case(b"end") {
            *in_block = false;
            return true;
        }
    }
    *in_block
}

fn identify_slicer(header: &str) -> (SlicerKind, String, Option<String>) {
    let mut saw_cura_flavor = false;

    for raw_line in header.lines().take(500) {
        let line = raw_line.trim();
        if line.is_empty() {
            continue;
        }
        if line.starts_with(";FLAVOR:") || line.starts_with("; FLAVOR:") {
            saw_cura_flavor = true;
        }

        // 1. PrusaSlicer / SuperSlicer / OrcaSlicer / BambuStudio / Creality Print / Slic3r family
        for &(name, prefix) in &[
            ("PrusaSlicer", "PrusaSlicer "),
            ("SuperSlicer", "SuperSlicer "),
            ("OrcaSlicer", "OrcaSlicer "),
            ("MomentSlicer", "MomentSlicer "),
            ("SliCR-3D", "SliCR-3D "),
            ("A3dp-Slicer", "A3dp-Slicer "),
            ("QIDISlicer", "QIDISlicer "),
        ] {
            if let Some(ver) = extract_between_on(line, prefix) {
                return (SlicerKind::PrusaFamily, name.to_string(), Some(ver));
            }
        }

        if let Some(pos) = line.find("Creality_Print ").or_else(|| line.find("Creality Print ")) {
            let after = if line[pos..].starts_with("Creality_Print ") {
                &line[pos + "Creality_Print ".len()..]
            } else {
                &line[pos + "Creality Print ".len()..]
            };
            let ver = strip_trailing_on_clause(after).trim();
            let ver_opt = if ver.is_empty() {
                None
            } else {
                Some(ver.to_string())
            };
            let kind = if saw_cura_flavor || header.contains(";FLAVOR:") {
                SlicerKind::CrealityCura
            } else {
                SlicerKind::PrusaFamily
            };
            return (kind, "Creality Print".to_string(), ver_opt);
        }

        if let Some(pos) = line.find("BambuStudio") {
            let sub = &line[pos..];
            if let Some(sp) = sub.find(' ') {
                let ver = strip_trailing_on_clause(&sub[sp + 1..]).trim();
                if !ver.is_empty() {
                    return (
                        SlicerKind::PrusaFamily,
                        "BambuStudio".to_string(),
                        Some(ver.to_string()),
                    );
                }
            }
        }

        if let Some(ver) = extract_between_on(line, "Slic3r Prusa Edition ") {
            return (SlicerKind::Slic3rPe, "Slic3r PE".to_string(), Some(ver));
        }
        if let Some(ver) = extract_between_on(line, "Slic3r ") {
            if ver.as_bytes().first().is_some_and(u8::is_ascii_digit) {
                return (SlicerKind::Slic3r, "Slic3r".to_string(), Some(ver));
            }
        }

        // 2. Cura
        if let Some(pos) = line.find("Cura_SteamEngine ") {
            let ver = line[pos + "Cura_SteamEngine ".len()..].trim();
            if !ver.is_empty() {
                return (SlicerKind::Cura, "Cura".to_string(), Some(ver.to_string()));
            }
        }

        // 3. Simplify3D
        if let Some(pos) = line.find("Simplify3D(R) Version ") {
            let ver = line[pos + "Simplify3D(R) Version ".len()..].trim();
            if !ver.is_empty() {
                let is_v5 = ver.starts_with('5');
                return (
                    SlicerKind::Simplify3D { is_v5 },
                    "Simplify3D".to_string(),
                    Some(ver.to_string()),
                );
            }
        }

        // 4. KISSlicer
        if line.starts_with("; KISSlicer") {
            let mut ver_opt = None;
            for vline in header.lines().take(100) {
                let vt = vline.trim();
                if let Some(rest) = vt.strip_prefix("; version ") {
                    let v = rest.trim().replace(' ', "-");
                    if !v.is_empty() {
                        ver_opt = Some(v);
                        break;
                    }
                }
            }
            return (SlicerKind::Kisslicer, "KISSlicer".to_string(), ver_opt);
        }

        // 5. IdeaMaker
        if let Some(pos) = line.find(" ideaMaker ") {
            let after = &line[pos + " ideaMaker ".len()..];
            let ver = after
                .split_once(',')
                .map(|(v, _)| v.trim())
                .unwrap_or_else(|| after.trim());
            if !ver.is_empty() {
                return (
                    SlicerKind::IdeaMaker,
                    "IdeaMaker".to_string(),
                    Some(ver.to_string()),
                );
            }
        }

        // 6. IceSL
        if let Some(pos) = line.find("<IceSL ") {
            let after = &line[pos + "<IceSL ".len()..];
            if let Some((ver_raw, _)) = after.split_once('>') {
                let v = ver_raw.trim();
                let ver = if v.as_bytes().first().is_some_and(u8::is_ascii_digit) {
                    v.to_string()
                } else {
                    "-".to_string()
                };
                return (SlicerKind::IceSl, "IceSL".to_string(), Some(ver));
            }
        }

        // 7. Kiri:Moto / SimplyPrint
        if let Some(rest) = line.strip_prefix("; Generated by Kiri:Moto (SimplyPrint) ") {
            let ver = rest.trim();
            if !ver.is_empty() {
                return (
                    SlicerKind::KiriMoto,
                    "SimplyPrint".to_string(),
                    Some(ver.to_string()),
                );
            }
        }
        if let Some(rest) = line.strip_prefix("; Generated by Kiri:Moto ") {
            let ver = rest.trim();
            if ver.as_bytes().first().is_some_and(u8::is_ascii_digit) {
                return (
                    SlicerKind::KiriMoto,
                    "Kiri:Moto".to_string(),
                    Some(ver.to_string()),
                );
            }
        }
    }

    if saw_cura_flavor {
        return (SlicerKind::Cura, "Cura".to_string(), None);
    }

    (SlicerKind::Unknown, "Unknown".to_string(), None)
}

fn extract_between_on(line: &str, prefix: &str) -> Option<String> {
    let pos = line.find(prefix)?;
    let after = &line[pos + prefix.len()..];
    let on_pos = after.rfind(" on ")?;
    let ver = after[..on_pos].trim();
    if ver.is_empty() {
        None
    } else {
        Some(ver.to_string())
    }
}

fn strip_trailing_on_clause(s: &str) -> &str {
    if let Some(idx) = s.find(" on ") {
        &s[..idx]
    } else {
        s
    }
}

fn populate_slicer_fields(kind: SlicerKind, win: &GcodeWindows, meta: &mut GcodeMetadata) {
    let header = &win.header_text;
    let footer = win.footer_str();

    match kind {
        SlicerKind::PrusaFamily | SlicerKind::Slic3rPe | SlicerKind::Slic3r => {
            populate_prusa_family(kind, header, footer, win.scanned_whole_file, meta);
        }
        SlicerKind::CrealityCura => {
            populate_cura(header, footer, meta);
            // Fallback to Prusa/Orca footer keys if Creality Print emitted hybrid tags
            populate_prusa_family_missing_only(header, footer, win.scanned_whole_file, meta);
        }
        SlicerKind::Cura => {
            populate_cura(header, footer, meta);
        }
        SlicerKind::IdeaMaker => {
            populate_ideamaker(header, footer, meta);
        }
        SlicerKind::Simplify3D { is_v5 } => {
            populate_simplify3d(is_v5, header, footer, meta);
        }
        SlicerKind::Kisslicer => {
            populate_kisslicer(header, footer, meta);
        }
        SlicerKind::IceSl => {
            populate_icesl(header, meta);
        }
        SlicerKind::KiriMoto => {
            populate_kirimoto(header, footer, meta);
        }
        SlicerKind::Unknown => {
            meta.first_layer_height = find_min_g1_z(header);
            meta.object_height = find_max_g1_z(footer, false);
            meta.first_layer_extr_temp = find_m_code_s_param(header, "M109", None);
            meta.first_layer_bed_temp = find_m_code_s_param(header, "M190", None);
            meta.chamber_temp = find_m_code_s_param(header, "M191", None);
        }
    }
}

fn populate_prusa_family(
    kind: SlicerKind,
    header: &str,
    footer: &str,
    scanned_whole_file: bool,
    meta: &mut GcodeMetadata,
) {
    let footer_kv = collect_semicolon_kv(footer);
    let header_kv = collect_semicolon_kv(header);

    let get_kv = |key: &str| -> Option<&str> {
        footer_kv
            .get(key)
            .or_else(|| header_kv.get(key))
            .map(String::as_str)
    };

    meta.layer_height = get_kv("layer_height").and_then(parse_first_float);

    if let Some(flh_raw) =
        get_kv("first_layer_height").or_else(|| get_kv("initial_layer_print_height"))
    {
        let trimmed = flh_raw.trim();
        if let Some(pct_part) = trimmed.strip_suffix('%') {
            if let (Some(pct), Some(lh)) = (parse_first_float(pct_part), meta.layer_height) {
                meta.first_layer_height = Some(round6((pct / 100.0) * lh));
            }
        } else {
            meta.first_layer_height = parse_first_float(trimmed);
        }
    }

    meta.layer_count = get_kv("total layers count")
        .or_else(|| get_kv("total layer number"))
        .and_then(parse_first_u64)
        .or_else(|| find_set_print_stats_total_layer(header))
        .or_else(|| {
            if scanned_whole_file {
                let c = count_layer_change_comments(header);
                if c > 0 {
                    Some(c)
                } else {
                    None
                }
            } else {
                None
            }
        });

    meta.object_height = find_prusa_object_height(header, footer, &header_kv);

    match kind {
        SlicerKind::Slic3r => {
            meta.filament_total = get_kv("filament_length_m")
                .and_then(parse_first_float)
                .map(|m| round6(m * 1000.0));
            meta.filament_weight_total = get_kv("filament mass_g").and_then(parse_first_float);
        }
        SlicerKind::Slic3rPe => {
            meta.filament_total = get_kv("filament used")
                .and_then(|v| v.trim().strip_suffix("mm").or(Some(v)))
                .and_then(parse_first_float)
                .or_else(|| {
                    get_kv("filament used [mm]").and_then(|v| sum_floats_nonempty(v))
                });
            meta.filament_weight_total =
                get_kv("total filament used [g]").and_then(parse_first_float);
        }
        _ => {
            meta.filament_total =
                get_kv("filament used [mm]").and_then(|v| sum_floats_nonempty(v));

            if let Some(weights_raw) = get_kv("filament used [g]") {
                let ws = parse_all_floats(weights_raw);
                if !ws.is_empty() {
                    meta.filament_weights = Some(ws);
                }
            }
            meta.filament_weight_total = get_kv("total filament used [g]")
                .and_then(parse_first_float)
                .or_else(|| {
                    meta.filament_weights
                        .as_ref()
                        .map(|ws| round6(ws.iter().sum::<f64>()))
                });
        }
    }

    meta.filament_type = get_kv("filament_type").and_then(clean_quoted_string);
    meta.filament_name = get_kv("filament_settings_id").and_then(clean_quoted_string);
    meta.nozzle_diameter = get_kv("nozzle_diameter").and_then(parse_first_float);

    meta.first_layer_extr_temp = get_kv("first_layer_temperature")
        .or_else(|| get_kv("nozzle_temperature_initial_layer"))
        .or_else(|| get_kv("nozzle_temperature_initial_layer_single"))
        .and_then(parse_first_float);

    meta.first_layer_bed_temp = get_kv("first_layer_bed_temperature")
        .or_else(|| get_kv("hot_plate_temp_initial_layer"))
        .or_else(|| get_kv("bed_temperature_initial_layer_single"))
        .or_else(|| get_kv("bed_temperature_initial_layer"))
        .or_else(|| get_kv("textured_plate_temp_initial_layer"))
        .and_then(parse_first_float);

    meta.chamber_temp = get_kv("chamber_temperature")
        .or_else(|| get_kv("chamber_temperatures"))
        .or_else(|| get_kv("overall_chamber_temperature"))
        .and_then(parse_first_float);

    if kind != SlicerKind::Slic3r {
        meta.estimated_time = find_prusa_estimated_time(footer).or_else(|| find_prusa_estimated_time(header));
    }
}

fn populate_prusa_family_missing_only(
    header: &str,
    footer: &str,
    scanned_whole_file: bool,
    meta: &mut GcodeMetadata,
) {
    let mut fallback = meta.clone();
    populate_prusa_family(
        SlicerKind::PrusaFamily,
        header,
        footer,
        scanned_whole_file,
        &mut fallback,
    );
    if meta.layer_height.is_none() {
        meta.layer_height = fallback.layer_height;
    }
    if meta.first_layer_height.is_none() {
        meta.first_layer_height = fallback.first_layer_height;
    }
    if meta.layer_count.is_none() {
        meta.layer_count = fallback.layer_count;
    }
    if meta.object_height.is_none() {
        meta.object_height = fallback.object_height;
    }
    if meta.filament_total.is_none() {
        meta.filament_total = fallback.filament_total;
    }
    if meta.filament_weight_total.is_none() {
        meta.filament_weight_total = fallback.filament_weight_total;
    }
    if meta.filament_weights.is_none() {
        meta.filament_weights = fallback.filament_weights;
    }
    if meta.filament_type.is_none() {
        meta.filament_type = fallback.filament_type;
    }
    if meta.filament_name.is_none() {
        meta.filament_name = fallback.filament_name;
    }
    if meta.nozzle_diameter.is_none() {
        meta.nozzle_diameter = fallback.nozzle_diameter;
    }
    if meta.first_layer_extr_temp.is_none() {
        meta.first_layer_extr_temp = fallback.first_layer_extr_temp;
    }
    if meta.first_layer_bed_temp.is_none() {
        meta.first_layer_bed_temp = fallback.first_layer_bed_temp;
    }
    if meta.chamber_temp.is_none() {
        meta.chamber_temp = fallback.chamber_temp;
    }
    if meta.estimated_time.is_none() {
        meta.estimated_time = fallback.estimated_time;
    }
}

fn populate_cura(header: &str, footer: &str, meta: &mut GcodeMetadata) {
    let mut max_time: Option<f64> = None;

    for text in [header, footer] {
        for raw_line in text.lines() {
            let line = raw_line.trim();
            if !line.starts_with(';') {
                continue;
            }
            let body = line[1..].trim();
            if let Some(v) = strip_prefix_ci(body, "MINZ:") {
                if meta.first_layer_height.is_none() {
                    meta.first_layer_height = parse_first_float(v);
                }
            } else if let Some(v) = strip_prefix_ci(body, "MAXZ:") {
                if meta.object_height.is_none() {
                    meta.object_height = parse_first_float(v);
                }
            } else if let Some(v) = strip_prefix_ci(body, "Layer height:") {
                if meta.layer_height.is_none() {
                    meta.layer_height = parse_first_float(v);
                }
            } else if let Some(v) = strip_prefix_ci(body, "LAYER_COUNT:") {
                if meta.layer_count.is_none() {
                    meta.layer_count = parse_first_u64(v);
                }
            } else if let Some(v) = strip_prefix_ci(body, "TIME:") {
                if let Some(t) = parse_first_float(v) {
                    if t > 0.0 || max_time.is_none() {
                        max_time = Some(max_time.map_or(t, |cur| cur.max(t)));
                    }
                }
            } else if let Some(v) = strip_prefix_ci(body, "Filament used:") {
                if meta.filament_total.is_none() {
                    // `;Filament used: 2.50m` or `;Filament used: 1.5m, 0.5m`
                    let mut sum_m = 0.0;
                    let mut any = false;
                    for part in v.split(',') {
                        let p = part.trim().trim_end_matches('m').trim();
                        if let Some(val_m) = parse_first_float(p) {
                            sum_m += val_m;
                            any = true;
                        }
                    }
                    if any {
                        meta.filament_total = Some(round6(sum_m * 1000.0));
                    }
                }
            } else if let Some(v) = strip_prefix_ci(body, "Filament weight =") {
                if meta.filament_weight_total.is_none() {
                    let ws = parse_all_floats(v);
                    if !ws.is_empty() {
                        meta.filament_weight_total = Some(round6(ws.iter().sum::<f64>()));
                        if ws.len() > 1 {
                            meta.filament_weights = Some(ws);
                        }
                    }
                }
            } else if let Some(v) = strip_prefix_ci(body, "Filament type =") {
                if meta.filament_type.is_none() {
                    meta.filament_type = clean_quoted_string(v);
                }
            } else if let Some(v) = strip_prefix_ci(body, "Filament name =") {
                if meta.filament_name.is_none() {
                    meta.filament_name = clean_quoted_string(v);
                }
            } else if let Some(v) = strip_prefix_ci(body, "Nozzle diameter =") {
                if meta.nozzle_diameter.is_none() {
                    meta.nozzle_diameter = parse_first_float(v);
                }
            }
        }
    }

    meta.estimated_time = max_time;
    meta.first_layer_extr_temp = find_m_code_s_param(header, "M109", None);
    meta.first_layer_bed_temp = find_m_code_s_param(header, "M190", None);
    meta.chamber_temp = find_m_code_s_param(header, "M191", None);
}

fn populate_ideamaker(header: &str, footer: &str, meta: &mut GcodeMetadata) {
    let mut saw_layer0 = false;
    let mut saw_layer1 = false;
    let mut diameters: Vec<f64> = Vec::new();
    let mut densities: Vec<f64> = Vec::new();

    for raw_line in header.lines() {
        let line = raw_line.trim();
        if !line.starts_with(';') {
            continue;
        }
        let body = line[1..].trim();
        if body.starts_with("LAYER:0") && !body[7..].starts_with(|c: char| c.is_ascii_digit()) {
            saw_layer0 = true;
            saw_layer1 = false;
            continue;
        }
        if body.starts_with("LAYER:1") && !body[7..].starts_with(|c: char| c.is_ascii_digit()) {
            saw_layer1 = true;
            saw_layer0 = false;
            continue;
        }
        if let Some(h_raw) = body.strip_prefix("HEIGHT:") {
            if saw_layer0 && meta.first_layer_height.is_none() {
                meta.first_layer_height = parse_first_float(h_raw);
                saw_layer0 = false;
            } else if saw_layer1 && meta.layer_height.is_none() {
                meta.layer_height = parse_first_float(h_raw);
                saw_layer1 = false;
            }
            continue;
        }
        saw_layer0 = false;
        saw_layer1 = false;

        if let Some(bb) = body.strip_prefix("Bounding Box:") {
            let nums = parse_all_floats(bb);
            if let Some(&last) = nums.last() {
                meta.object_height = Some(last);
            }
        } else if let Some(dim) = body.strip_prefix("Dimension:") {
            let nums = parse_all_floats(dim);
            if nums.len() >= 4 {
                meta.nozzle_diameter = Some(nums[3]);
            }
        } else if let Some(rest) = body.strip_prefix("Filament Type ") {
            if meta.filament_type.is_none() {
                if let Some((_, v)) = rest.split_once(':') {
                    meta.filament_type = clean_quoted_string(v);
                }
            }
        } else if let Some(v) = strip_prefix_ci(body, "Filament type =") {
            if meta.filament_type.is_none() {
                meta.filament_type = clean_quoted_string(v);
            }
        } else if let Some(rest) = body.strip_prefix("Filament Name ") {
            if meta.filament_name.is_none() {
                if let Some((_, v)) = rest.split_once(':') {
                    meta.filament_name = clean_quoted_string(v);
                }
            }
        } else if let Some(v) = strip_prefix_ci(body, "Filament name =") {
            if meta.filament_name.is_none() {
                meta.filament_name = clean_quoted_string(v);
            }
        } else if let Some(rest) = body.strip_prefix("Filament Diameter ") {
            if let Some((_, v)) = rest.split_once(':') {
                if let Some(f) = parse_first_float(v) {
                    diameters.push(f);
                }
            }
        } else if let Some(rest) = body.strip_prefix("Filament Density ") {
            if let Some((_, v)) = rest.split_once(':') {
                if let Some(f) = parse_first_float(v) {
                    densities.push(f);
                }
            }
        } else if let Some(v) = strip_prefix_ci(body, "TOTAL_LAYERS:") {
            if meta.layer_count.is_none() {
                meta.layer_count = parse_first_u64(v);
            }
        }
    }

    let mut lengths: Vec<f64> = Vec::new();
    let mut max_layer_idx: Option<u64> = None;
    for raw_line in footer.lines() {
        let line = raw_line.trim();
        if !line.starts_with(';') {
            continue;
        }
        let body = line[1..].trim();
        if let Some(rest) = body.strip_prefix("Material") {
            if let Some((_, used_val)) = rest.split_once("Used:") {
                if let Some(f) = parse_first_float(used_val) {
                    lengths.push(f);
                }
            }
        } else if let Some(v) = strip_prefix_ci(body, "Print Time:") {
            if meta.estimated_time.is_none() {
                meta.estimated_time = parse_first_float(v);
            }
        } else if let Some(v) = body.strip_prefix("LAYER:") {
            if let Some(idx) = parse_first_u64(v) {
                max_layer_idx = Some(max_layer_idx.map_or(idx, |c| c.max(idx)));
            }
        }
    }

    if !lengths.is_empty() {
        meta.filament_total = Some(round6(lengths.iter().sum::<f64>()));
        if lengths.len() == diameters.len() && lengths.len() == densities.len() {
            let weights: Vec<f64> = lengths
                .iter()
                .enumerate()
                .map(|(i, &l)| {
                    let d = diameters[i];
                    let rho = densities[i];
                    round6((PI / 4.0) * d * d * l * rho / 1_000_000.0)
                })
                .collect();
            meta.filament_weight_total = Some(round6(weights.iter().sum::<f64>()));
            if weights.len() > 1 {
                meta.filament_weights = Some(weights);
            }
        }
    }

    if meta.layer_count.is_none() {
        if let Some(max_idx) = max_layer_idx {
            meta.layer_count = Some(max_idx + 1);
        }
    }

    meta.first_layer_extr_temp =
        find_m_code_s_param(header, "M109", Some(0)).or_else(|| find_m_code_s_param(header, "M109", None));
    meta.first_layer_bed_temp = find_m_code_s_param(header, "M190", None);
    meta.chamber_temp = find_m_code_s_param(header, "M191", None);
}

fn populate_simplify3d(is_v5: bool, header: &str, footer: &str, meta: &mut GcodeMetadata) {
    let mut temp_names: Vec<String> = Vec::new();
    let mut temp_vals: Vec<String> = Vec::new();
    let mut v5_cur_type: Option<String> = None;

    for raw_line in header.lines() {
        let line = raw_line.trim();
        if !line.starts_with(';') {
            continue;
        }
        let body = line[1..].trim();
        if let Some(v) = body.strip_prefix("layerHeight,") {
            meta.layer_height = parse_first_float(v);
        } else if let Some(v) = body.strip_prefix("printMaterial,") {
            meta.filament_name = clean_quoted_string(v);
        } else if let Some(v) = body
            .strip_prefix("extruderDiameter,")
            .or_else(|| body.strip_prefix("nozzleDiameter,"))
        {
            if meta.nozzle_diameter.is_none() {
                meta.nozzle_diameter = parse_first_float(v);
            }
        } else if let Some(v) = body.strip_prefix("temperatureName,") {
            temp_names = v.split(',').map(|s| s.trim().to_string()).collect();
        } else if let Some(v) = body.strip_prefix("temperatureSetpointTemperatures,") {
            temp_vals = v.split(',').map(|s| s.trim().to_string()).collect();
        } else if body.starts_with("temperatureController,") {
            v5_cur_type = None;
        } else if let Some(v) = body.strip_prefix("temperatureType,") {
            v5_cur_type = Some(v.trim().to_string());
        } else if let Some(v) = body.strip_prefix("temperatureSetpoints,") {
            if is_v5 {
                if let Some(ref htype) = v5_cur_type {
                    if let Some((_, temp_part)) = v.split_once('|') {
                        if let Some(t) = parse_first_float(temp_part) {
                            if htype == "extruder" && meta.first_layer_extr_temp.is_none() {
                                meta.first_layer_extr_temp = Some(t);
                            } else if htype == "platform" && meta.first_layer_bed_temp.is_none() {
                                meta.first_layer_bed_temp = Some(t);
                            }
                        }
                    }
                }
            }
        }
    }

    if !is_v5 {
        for (h, t) in temp_names.iter().zip(temp_vals.iter()) {
            if h == "Extruder 1" && meta.first_layer_extr_temp.is_none() {
                meta.first_layer_extr_temp = parse_first_float(t);
            } else if h == "Heated Bed" && meta.first_layer_bed_temp.is_none() {
                meta.first_layer_bed_temp = parse_first_float(t);
            }
        }
    }

    meta.first_layer_height = find_min_g1_z(header);
    meta.object_height = find_max_g1_z(footer, false);

    for raw_line in footer.lines() {
        let line = raw_line.trim();
        if !line.starts_with(';') {
            continue;
        }
        let body = line[1..].trim();
        if let Some(v) = body
            .strip_prefix("Filament length:")
            .or_else(|| body.strip_prefix("Material Length:"))
        {
            if meta.filament_total.is_none() {
                meta.filament_total = parse_first_float(v);
            }
        } else if let Some(v) = body
            .strip_prefix("Plastic weight:")
            .or_else(|| body.strip_prefix("Material Weight:"))
        {
            if meta.filament_weight_total.is_none() {
                meta.filament_weight_total = parse_first_float(v);
            }
        } else if let Some(v) = body.strip_prefix("makerBotModelMaterial,") {
            if meta.filament_type.is_none() {
                meta.filament_type = clean_quoted_string(v);
            }
        } else if let Some(v) = strip_prefix_ci(body, "Build time:") {
            if meta.estimated_time.is_none() {
                meta.estimated_time = parse_s3d_build_time(v);
            }
        }
    }
}

fn populate_kisslicer(header: &str, footer: &str, meta: &mut GcodeMetadata) {
    let h_kv = collect_semicolon_kv(header);
    meta.first_layer_height = h_kv
        .get("first_layer_thickness_mm")
        .and_then(|s| parse_first_float(s));
    meta.layer_height = h_kv
        .get("max_layer_thickness_mm")
        .and_then(|s| parse_first_float(s));
    meta.first_layer_extr_temp = h_kv
        .get("first_layer_C")
        .and_then(|s| parse_first_float(s));
    meta.first_layer_bed_temp = h_kv.get("bed_C").and_then(|s| parse_first_float(s));
    meta.chamber_temp = h_kv.get("chamber_C").and_then(|s| parse_first_float(s));

    let mut max_z: Option<f64> = None;
    let mut ext_mm_sum = 0.0;
    let mut has_ext = false;

    for raw_line in footer.lines() {
        let line = raw_line.trim();
        if !line.starts_with(';') {
            continue;
        }
        let body = line[1..].trim();
        if let Some(rest) = body.strip_prefix("END_LAYER_OBJECT z=") {
            if let Some(z) = parse_first_float(rest) {
                max_z = Some(max_z.map_or(z, |c| c.max(z)));
            }
        } else if body.starts_with("Ext #") {
            if let Some((_, val)) = body.split_once('=') {
                if let Some(mm) = parse_first_float(val) {
                    ext_mm_sum += mm;
                    has_ext = true;
                }
            }
        } else if body.starts_with("Calculated") {
            if let Some((_, after_bt)) = body.split_once("Build Time:") {
                if let Some(mins) = parse_first_float(after_bt) {
                    meta.estimated_time = Some((mins * 60.0 * 100.0).round() / 100.0);
                }
            }
        }
    }

    meta.object_height = max_z;
    if has_ext {
        meta.filament_total = Some(round6(ext_mm_sum));
    }
}

fn populate_icesl(header: &str, meta: &mut GcodeMetadata) {
    for raw_line in header.lines() {
        let line = raw_line.trim();
        if !line.starts_with(';') {
            continue;
        }
        let Some((k, v)) = line[1..].split_once(':') else {
            continue;
        };
        let key = k.trim();
        let val = v.trim();
        match key {
            "z_layer_height_first_layer_mm" => meta.first_layer_height = parse_first_float(val),
            "z_layer_height_mm" => meta.layer_height = parse_first_float(val),
            "print_height_mm" => meta.object_height = parse_first_float(val),
            "extruder_temp_degree_c_0" => meta.first_layer_extr_temp = parse_first_float(val),
            "bed_temp_degree_c" => meta.first_layer_bed_temp = parse_first_float(val),
            "chamber_temp_degree_c" => meta.chamber_temp = parse_first_float(val),
            "filament_used_mm" => meta.filament_total = parse_first_float(val),
            "filament_used_g" => meta.filament_weight_total = parse_first_float(val),
            "filament_name" => meta.filament_name = clean_quoted_string(val),
            "filament_type" => meta.filament_type = clean_quoted_string(val),
            "estimated_print_time_s" => meta.estimated_time = parse_first_float(val),
            "layer_count" => meta.layer_count = parse_first_u64(val),
            "nozzle_diameter_mm_0" => meta.nozzle_diameter = parse_first_float(val),
            _ => {}
        }
    }
}

fn populate_kirimoto(header: &str, footer: &str, meta: &mut GcodeMetadata) {
    let h_kv = collect_semicolon_kv(header);
    meta.first_layer_height = h_kv
        .get("firstSliceHeight")
        .and_then(|s| parse_first_float(s));
    meta.layer_height = h_kv.get("sliceHeight").and_then(|s| parse_first_float(s));
    meta.first_layer_extr_temp = h_kv
        .get("firstLayerNozzleTemp")
        .and_then(|s| parse_first_float(s));
    meta.first_layer_bed_temp = h_kv
        .get("firstLayerBedTemp")
        .and_then(|s| parse_first_float(s));

    let mut last_layer: Option<u64> = None;
    for raw_line in footer.lines() {
        let line = raw_line.trim();
        if let Some(rest) = line.strip_prefix(";; --- layer ") {
            if let Some(idx) = parse_first_u64(rest) {
                last_layer = Some(idx);
            }
        } else if let Some(rest) = line.strip_prefix("; --- print time:") {
            meta.estimated_time = parse_first_u64(rest).map(|s| s as f64);
        } else if let Some(rest) = line.strip_prefix("; --- filament used:") {
            meta.filament_total = parse_first_float(rest);
        }
    }
    meta.layer_count = last_layer.map(|l| l + 1);
    meta.object_height = find_max_g1_z(footer, false);
}

fn collect_semicolon_kv(text: &str) -> HashMap<String, String> {
    let mut map = HashMap::new();
    for raw_line in text.lines() {
        let line = raw_line.trim();
        if !line.starts_with(';') {
            continue;
        }
        let body = line[1..].trim();
        if let Some((k, v)) = body.split_once('=') {
            let key = k.trim();
            if !key.is_empty() {
                map.insert(key.to_string(), v.trim().to_string());
            }
        } else if let Some((k, v)) = body.split_once(':') {
            let key = k.trim();
            if !key.is_empty() && !map.contains_key(key) {
                map.insert(key.to_string(), v.trim().to_string());
            }
        }
    }
    map
}

fn find_prusa_object_height(
    _header: &str,
    footer: &str,
    header_kv: &HashMap<String, String>,
) -> Option<f64> {
    let mut max_height: Option<f64> = None;
    let mut after_before_layer_countdown: u8 = 0;

    for raw_line in footer.lines() {
        let line = raw_line.trim();
        if line == ";BEFORE_LAYER_CHANGE" {
            after_before_layer_countdown = 2;
            continue;
        }
        if after_before_layer_countdown > 0 {
            after_before_layer_countdown -= 1;
            if let Some(rest) = line.strip_prefix(';') {
                let candidate = rest.trim();
                if candidate
                    .as_bytes()
                    .first()
                    .is_some_and(u8::is_ascii_digit)
                {
                    if let Ok(z) = candidate.parse::<f64>() {
                        if z.is_finite() {
                            max_height = Some(max_height.map_or(z, |c| c.max(z)));
                            after_before_layer_countdown = 0;
                        }
                    }
                }
            }
        }
        if let Some(rest) = line
            .strip_prefix("; Z_HEIGHT:")
            .or_else(|| line.strip_prefix(";Z_HEIGHT:"))
        {
            if let Some(z) = parse_first_float(rest) {
                max_height = Some(max_height.map_or(z, |c| c.max(z)));
            }
        }
    }

    if max_height.is_some() {
        return max_height;
    }

    if let Some(z_hdr) = header_kv
        .get("max_z_height")
        .and_then(|s| parse_first_float(s))
    {
        if z_hdr > 0.0 {
            return Some(z_hdr);
        }
    }

    find_max_g1_z(footer, true).or_else(|| find_max_g1_z(footer, false))
}

fn find_prusa_estimated_time(text: &str) -> Option<f64> {
    for raw_line in text.lines() {
        let line = raw_line.trim();
        if !line.starts_with(';') {
            continue;
        }
        let body = line[1..].trim();
        if body.starts_with("estimated printing time") {
            let rhs = body.split_once('=').map(|(_, v)| v).unwrap_or(body);
            if let Some(secs) = parse_dhms_duration(rhs) {
                return Some(secs);
            }
        }
        if let Some(pos) = body.find("total estimated time:") {
            let rhs = &body[pos + "total estimated time:".len()..];
            if let Some(secs) = parse_dhms_duration(rhs) {
                return Some(secs);
            }
        }
    }
    None
}

fn parse_dhms_duration(s: &str) -> Option<f64> {
    let bytes = s.as_bytes();
    let mut i = 0usize;
    let mut total_secs: u64 = 0;
    let mut matched_any = false;

    while i < bytes.len() {
        if !bytes[i].is_ascii_digit() {
            i += 1;
            continue;
        }
        let start = i;
        let mut val: u64 = 0;
        while i < bytes.len() && bytes[i].is_ascii_digit() {
            val = val.saturating_mul(10).saturating_add((bytes[i] - b'0') as u64);
            i += 1;
        }
        if i > start && i < bytes.len() {
            let unit = bytes[i];
            let next_is_alpha = i + 1 < bytes.len() && bytes[i + 1].is_ascii_alphabetic();
            if !next_is_alpha {
                match unit {
                    b'd' | b'D' => {
                        total_secs = total_secs.saturating_add(val.saturating_mul(86_400));
                        matched_any = true;
                        i += 1;
                    }
                    b'h' | b'H' => {
                        total_secs = total_secs.saturating_add(val.saturating_mul(3_600));
                        matched_any = true;
                        i += 1;
                    }
                    b'm' | b'M' => {
                        total_secs = total_secs.saturating_add(val.saturating_mul(60));
                        matched_any = true;
                        i += 1;
                    }
                    b's' | b'S' => {
                        total_secs = total_secs.saturating_add(val);
                        matched_any = true;
                        i += 1;
                    }
                    _ => {}
                }
            }
        }
    }

    if matched_any {
        Some(total_secs as f64)
    } else {
        None
    }
}

fn parse_s3d_build_time(s: &str) -> Option<f64> {
    let mut total_secs: u64 = 0;
    let mut matched = false;
    let tokens: Vec<&str> = s.split_whitespace().collect();
    for pair in tokens.windows(2) {
        if let Ok(num) = pair[0].parse::<u64>() {
            let unit = pair[1].to_ascii_lowercase();
            if unit.starts_with("hour") {
                total_secs += num * 3600;
                matched = true;
            } else if unit.starts_with("min") {
                total_secs += num * 60;
                matched = true;
            } else if unit.starts_with("sec") {
                total_secs += num;
                matched = true;
            }
        }
    }
    if matched {
        Some(total_secs as f64)
    } else {
        None
    }
}

fn find_set_print_stats_total_layer(header: &str) -> Option<u64> {
    for raw_line in header.lines() {
        let line = raw_line.trim();
        if line.starts_with("SET_PRINT_STATS_INFO") {
            if let Some(pos) = line.find("TOTAL_LAYER=") {
                if let Some(n) = parse_first_u64(&line[pos + "TOTAL_LAYER=".len()..]) {
                    if n > 0 {
                        return Some(n);
                    }
                }
            }
        }
    }
    None
}

fn count_layer_change_comments(text: &str) -> u64 {
    let mut count: u64 = 0;
    for raw_line in text.lines() {
        let line = raw_line.trim();
        if line == "; CHANGE_LAYER" || line == ";CHANGE_LAYER" || line == ";LAYER_CHANGE" {
            count += 1;
        }
    }
    count
}

fn find_min_g1_z(text: &str) -> Option<f64> {
    let mut min_z: Option<f64> = None;
    for raw_line in text.lines() {
        if let Some(z) = extract_g1_z(raw_line, false) {
            min_z = Some(min_z.map_or(z, |c| c.min(z)));
        }
    }
    min_z
}

fn find_max_g1_z(text: &str, require_f: bool) -> Option<f64> {
    let mut max_z: Option<f64> = None;
    let mut abs_mode = true;
    for raw_line in text.lines() {
        let code_part = raw_line.split(';').next().unwrap_or("").trim();
        if code_part == "G90" || code_part.starts_with("G90 ") {
            abs_mode = true;
            continue;
        }
        if code_part == "G91" || code_part.starts_with("G91 ") {
            abs_mode = false;
            continue;
        }
        if !abs_mode {
            continue;
        }
        if let Some(z) = extract_g1_z(raw_line, require_f) {
            max_z = Some(max_z.map_or(z, |c| c.max(z)));
        }
    }
    max_z
}

fn extract_g1_z(raw_line: &str, require_f: bool) -> Option<f64> {
    let line = raw_line.split(';').next()?.trim();
    let rest = line
        .strip_prefix("G1 ")
        .or_else(|| line.strip_prefix("G0 "))?;
    let mut z_val: Option<f64> = None;
    let mut has_f = false;
    for tok in rest.split_whitespace() {
        if let Some(num) = tok.strip_prefix('Z').or_else(|| tok.strip_prefix('z')) {
            if let Ok(v) = num.parse::<f64>() {
                if v.is_finite() {
                    z_val = Some(v);
                }
            }
        } else if tok.starts_with('F') || tok.starts_with('f') {
            has_f = true;
        }
    }
    if require_f && !has_f {
        None
    } else {
        z_val
    }
}

fn find_m_code_s_param(text: &str, mcode: &str, require_tool: Option<u32>) -> Option<f64> {
    for raw_line in text.lines() {
        let line = raw_line.split(';').next().unwrap_or("").trim();
        let Some(rest) = line.strip_prefix(mcode) else {
            continue;
        };
        if !rest.starts_with([' ', '\t']) {
            continue;
        }
        let mut s_val: Option<f64> = None;
        let mut t_val: Option<u32> = None;
        for tok in rest.split_whitespace() {
            if let Some(num) = tok.strip_prefix('S').or_else(|| tok.strip_prefix('s')) {
                if let Ok(v) = num.parse::<f64>() {
                    if v.is_finite() {
                        s_val = Some(v);
                    }
                }
            } else if let Some(num) = tok.strip_prefix('T').or_else(|| tok.strip_prefix('t')) {
                if let Ok(t) = num.parse::<u32>() {
                    t_val = Some(t);
                }
            }
        }
        if let Some(req_t) = require_tool {
            if t_val != Some(req_t) {
                continue;
            }
        }
        if let Some(s) = s_val {
            return Some(s);
        }
    }
    None
}

#[inline]
fn round6(v: f64) -> f64 {
    let r = (v * 1_000_000.0).round() / 1_000_000.0;
    if r == 0.0 {
        0.0
    } else {
        r
    }
}

fn clean_quoted_string(s: &str) -> Option<String> {
    let trimmed = s.trim().trim_matches('"').trim();
    if trimmed.is_empty() {
        None
    } else {
        Some(trimmed.to_string())
    }
}

fn strip_prefix_ci<'a>(s: &'a str, prefix: &str) -> Option<&'a str> {
    if s.len() >= prefix.len() && s.as_bytes()[..prefix.len()].eq_ignore_ascii_case(prefix.as_bytes()) {
        Some(s[prefix.len()..].trim())
    } else {
        None
    }
}

fn parse_first_float(s: &str) -> Option<f64> {
    parse_all_floats(s).into_iter().next()
}

fn sum_floats_nonempty(s: &str) -> Option<f64> {
    let vals = parse_all_floats(s);
    if vals.is_empty() {
        None
    } else {
        Some(round6(vals.iter().sum::<f64>()))
    }
}

fn parse_all_floats(s: &str) -> Vec<f64> {
    let bytes = s.as_bytes();
    let mut out = Vec::new();
    let mut i = 0usize;

    while i < bytes.len() {
        let b = bytes[i];
        let is_start = b.is_ascii_digit()
            || ((b == b'+' || b == b'-')
                && i + 1 < bytes.len()
                && (bytes[i + 1].is_ascii_digit() || bytes[i + 1] == b'.'))
            || (b == b'.' && i + 1 < bytes.len() && bytes[i + 1].is_ascii_digit());
        if !is_start {
            i += 1;
            continue;
        }
        let start = i;
        if bytes[i] == b'+' || bytes[i] == b'-' {
            i += 1;
        }
        while i < bytes.len() && bytes[i].is_ascii_digit() {
            i += 1;
        }
        if i < bytes.len() && bytes[i] == b'.' {
            i += 1;
            while i < bytes.len() && bytes[i].is_ascii_digit() {
                i += 1;
            }
        }
        if i < bytes.len() && (bytes[i] == b'e' || bytes[i] == b'E') {
            let mut exp_i = i + 1;
            if exp_i < bytes.len() && (bytes[exp_i] == b'+' || bytes[exp_i] == b'-') {
                exp_i += 1;
            }
            let exp_digits = exp_i;
            while exp_i < bytes.len() && bytes[exp_i].is_ascii_digit() {
                exp_i += 1;
            }
            if exp_i > exp_digits {
                i = exp_i;
            }
        }
        if let Ok(sub) = std::str::from_utf8(&bytes[start..i]) {
            if let Ok(val) = sub.parse::<f64>() {
                if val.is_finite() {
                    out.push(val);
                }
            }
        }
    }
    out
}

fn parse_first_u64(s: &str) -> Option<u64> {
    let bytes = s.as_bytes();
    let mut i = 0usize;
    while i < bytes.len() && !bytes[i].is_ascii_digit() {
        i += 1;
    }
    if i >= bytes.len() {
        return None;
    }
    let start = i;
    while i < bytes.len() && bytes[i].is_ascii_digit() {
        i += 1;
    }
    std::str::from_utf8(&bytes[start..i]).ok()?.parse::<u64>().ok()
}

fn generate_uuid_v4() -> String {
    let mut bytes = [0u8; 16];
    let mut filled = false;
    // Prefer direct `getrandom(2)` syscall (zero FD open/close, backed by sun8i-ce-trng / virtio-rng).
    let mut got = 0usize;
    while got < bytes.len() {
        let rc = unsafe {
            libc::getrandom(
                bytes[got..].as_mut_ptr().cast::<libc::c_void>(),
                bytes.len() - got,
                0,
            )
        };
        if rc > 0 {
            got += rc as usize;
        } else if rc < 0 {
            if std::io::Error::last_os_error().raw_os_error() == Some(libc::EINTR) {
                continue;
            }
            break;
        } else {
            break;
        }
    }
    if got == bytes.len() {
        filled = true;
    } else if let Ok(mut f) = File::open("/dev/urandom") {
        if f.read_exact(&mut bytes).is_ok() {
            filled = true;
        }
    }
    if !filled {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos() as u64;
        let seq = UUID_FALLBACK_COUNTER.fetch_add(1, Ordering::Relaxed);
        let mut s0 = nanos ^ ((std::process::id() as u64) << 32) ^ 0x9E37_79B9_7F4A_7C15;
        let mut s1 = seq.wrapping_mul(0xBF58_476D_1CE4_E5B9) ^ nanos.rotate_left(29);
        s0 ^= s0 >> 12;
        s0 ^= s0 << 25;
        s0 ^= s0 >> 27;
        s1 ^= s1 >> 12;
        s1 ^= s1 << 25;
        s1 ^= s1 >> 27;
        bytes[..8].copy_from_slice(&s0.to_le_bytes());
        bytes[8..].copy_from_slice(&s1.to_le_bytes());
    }

    // RFC 4122 version 4 & variant 1
    bytes[6] = (bytes[6] & 0x0f) | 0x40;
    bytes[8] = (bytes[8] & 0x3f) | 0x80;

    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut out = String::with_capacity(36);
    for (idx, &b) in bytes.iter().enumerate() {
        if matches!(idx, 4 | 6 | 8 | 10) {
            out.push('-');
        }
        out.push(HEX[(b >> 4) as usize] as char);
        out.push(HEX[(b & 0x0f) as usize] as char);
    }
    out
}
