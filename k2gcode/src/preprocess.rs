use std::collections::{HashMap, HashSet};
use std::fs::{self, File, OpenOptions};
use std::io::{self, BufRead, BufReader, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::str::FromStr;

use serde::{Deserialize, Serialize};

use crate::gcode::{
    clean_id, is_m486_command_line, parse_non_comment_gcode, split_line_ending, trim_ascii_ws,
    M486Params, MoveKind, MoveParams, ParsedCommand,
};
use crate::geometry::{format_coord_fixed3, format_coord_json, FinalGeometry, GeometryTracker};

pub const IO_BUFFER_BYTES: usize = 64 * 1024;
const MAX_HEADER_SCAN_BEFORE_INJECT: u64 = 64 * 1024;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Mode {
    #[default]
    Auto,
    Slicer,
    M486,
    Cura,
    IdeaMaker,
}

impl Mode {
    pub fn as_str(self) -> &'static str {
        match self {
            Mode::Auto => "auto",
            Mode::Slicer => "slicer",
            Mode::M486 => "m486",
            Mode::Cura => "cura",
            Mode::IdeaMaker => "ideamaker",
        }
    }
}

impl FromStr for Mode {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s.trim().to_ascii_lowercase().as_str() {
            "auto" => Ok(Mode::Auto),
            "slicer"
            | "prusaslicer"
            | "orcaslicer"
            | "superslicer"
            | "bambustudio"
            | "crealityprint"
            | "creality_print"
            | "slic3r" => Ok(Mode::Slicer),
            "m486" => Ok(Mode::M486),
            "cura" => Ok(Mode::Cura),
            "ideamaker" => Ok(Mode::IdeaMaker),
            other => Err(format!(
                "unsupported mode '{}' (expected auto|slicer|m486|cura|ideamaker)",
                other
            )),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Dialect {
    Slicer,
    M486,
    Cura,
    IdeaMaker,
}

impl Dialect {
    pub fn as_str(self) -> &'static str {
        match self {
            Dialect::Slicer => "slicer",
            Dialect::M486 => "m486",
            Dialect::Cura => "cura",
            Dialect::IdeaMaker => "ideamaker",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ObjectDefinition {
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub center: Option<[f64; 2]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub polygon: Option<Vec<[f64; 2]>>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PreprocessSummary {
    pub objects_defined: usize,
    pub bytes_in: u64,
    pub bytes_out: u64,
    pub already_processed: bool,
}

#[derive(Debug, Clone, Default)]
pub struct PreprocessOptions {
    pub mode: Mode,
    pub output: Option<PathBuf>,
}

struct TempFileGuard {
    path: PathBuf,
    armed: bool,
}

impl TempFileGuard {
    fn new(path: PathBuf) -> Self {
        Self { path, armed: true }
    }

    fn disarm(&mut self) {
        self.armed = false;
    }
}

impl Drop for TempFileGuard {
    fn drop(&mut self) {
        if self.armed {
            let _ = fs::remove_file(&self.path);
        }
    }
}

struct CountingWriter<W: Write> {
    inner: W,
    bytes_written: u64,
}

impl<W: Write> CountingWriter<W> {
    fn new(inner: W) -> Self {
        Self {
            inner,
            bytes_written: 0,
        }
    }
}

impl<W: Write> Write for CountingWriter<W> {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        let n = self.inner.write(buf)?;
        self.bytes_written += n as u64;
        Ok(n)
    }

    fn flush(&mut self) -> io::Result<()> {
        self.inner.flush()
    }
}

#[derive(Debug)]
struct NamedObjTracker {
    name: String,
    geom: GeometryTracker,
}

#[derive(Debug)]
struct M486ObjTracker {
    s_index: i32,
    custom_name: Option<String>,
    geom: GeometryTracker,
}

#[derive(Debug)]
struct MotionState {
    abs_xy: bool,
    abs_e: bool,
    cur_x: f64,
    cur_y: f64,
    cur_e: f64,
    has_x: bool,
    has_y: bool,
}

impl Default for MotionState {
    fn default() -> Self {
        Self {
            abs_xy: true,
            abs_e: true,
            cur_x: 0.0,
            cur_y: 0.0,
            cur_e: 0.0,
            has_x: false,
            has_y: false,
        }
    }
}

impl MotionState {
    fn apply_g92(&mut self, has_any: bool, x: Option<f64>, y: Option<f64>, e: Option<f64>) {
        if !has_any {
            self.cur_x = 0.0;
            self.cur_y = 0.0;
            self.cur_e = 0.0;
            self.has_x = true;
            self.has_y = true;
            return;
        }
        if let Some(vx) = x {
            self.cur_x = vx;
            self.has_x = true;
        }
        if let Some(vy) = y {
            self.cur_y = vy;
            self.has_y = true;
        }
        if let Some(ve) = e {
            self.cur_e = ve;
        }
    }

    /// Update motion state for a `G0`/`G1`/`G2`/`G3` command and record extrusion geometry
    /// if `active_geom` is `Some` and this move extrudes positive filament with XY motion.
    fn apply_move(
        &mut self,
        kind: MoveKind,
        params: MoveParams,
        active_geom: Option<&mut GeometryTracker>,
    ) {
        let start_x = self.cur_x;
        let start_y = self.cur_y;
        let had_start_xy = self.has_x && self.has_y;

        let new_x = match params.x {
            Some(vx) => {
                self.has_x = true;
                if self.abs_xy {
                    vx
                } else {
                    self.cur_x + vx
                }
            }
            None => self.cur_x,
        };
        let new_y = match params.y {
            Some(vy) => {
                self.has_y = true;
                if self.abs_xy {
                    vy
                } else {
                    self.cur_y + vy
                }
            }
            None => self.cur_y,
        };

        // Match Klipper `gcode_move.py`: E is absolute iff both `abs_xy` (`G90`) and `abs_e` (`M82`) are true.
        let e_is_abs = self.abs_xy && self.abs_e;
        let delta_e = match params.e {
            Some(ve) => {
                if e_is_abs {
                    let d = ve - self.cur_e;
                    self.cur_e = ve;
                    d
                } else {
                    self.cur_e += ve;
                    ve
                }
            }
            None => 0.0,
        };

        self.cur_x = new_x;
        self.cur_y = new_y;

        if delta_e > 1e-9 && params.has_xy_motion_param() && self.has_x && self.has_y {
            if let Some(geom) = active_geom {
                match kind {
                    MoveKind::Linear => {
                        if had_start_xy {
                            geom.add_segment(start_x, start_y, new_x, new_y);
                        } else {
                            geom.add_point(new_x, new_y);
                        }
                    }
                    MoveKind::ArcCw | MoveKind::ArcCcw => {
                        let clockwise = kind == MoveKind::ArcCw;
                        if had_start_xy {
                            geom.add_arc(
                                start_x, start_y, new_x, new_y, clockwise, params.i, params.j,
                                params.r,
                            );
                        } else {
                            geom.add_point(new_x, new_y);
                        }
                    }
                }
            }
        }
    }
}

struct Pass1Result {
    already_processed: bool,
    dialect: Option<Dialect>,
    use_crlf: bool,
    ideamaker_has_total_num_header: bool,
    objects: Vec<(String, Option<FinalGeometry>)>,
    m486_names: HashMap<i32, String>,
    ideamaker_id_names: HashMap<String, String>,
}

#[inline]
fn contains_ascii_subslice(haystack: &[u8], needle: &[u8]) -> bool {
    if needle.is_empty() || haystack.len() < needle.len() {
        return false;
    }
    haystack.windows(needle.len()).any(|w| w == needle)
}

fn detect_slicer_from_comment(comment: &[u8]) -> Option<Dialect> {
    if contains_ascii_subslice(comment, b"OrcaSlicer")
        || contains_ascii_subslice(comment, b"PrusaSlicer")
        || contains_ascii_subslice(comment, b"SuperSlicer")
        || contains_ascii_subslice(comment, b"BambuStudio")
        || contains_ascii_subslice(comment, b"Creality_Print")
        || contains_ascii_subslice(comment, b"Creality Print")
        || contains_ascii_subslice(comment, b"QIDISlicer")
        || contains_ascii_subslice(comment, b"MomentSlicer")
        || contains_ascii_subslice(comment, b"SliCR-3D")
        || contains_ascii_subslice(comment, b"A3dp-Slicer")
        || contains_ascii_subslice(comment, b"Slic3r")
    {
        Some(Dialect::Slicer)
    } else if contains_ascii_subslice(comment, b"Cura_SteamEngine")
        || trimmed_starts_with_flavor(comment)
    {
        Some(Dialect::Cura)
    } else if contains_ascii_subslice(comment, b"ideaMaker") {
        Some(Dialect::IdeaMaker)
    } else {
        None
    }
}

#[inline]
fn trimmed_starts_with_flavor(comment: &[u8]) -> bool {
    comment.starts_with(b";FLAVOR:") || comment.starts_with(b"; FLAVOR:")
}

#[inline]
fn is_thumbnail_begin_comment(trimmed_comment: &[u8]) -> bool {
    trimmed_comment.starts_with(b"; thumbnail begin")
        || trimmed_comment.starts_with(b"; thumbnail_JPG begin")
        || trimmed_comment.starts_with(b"; thumbnail_QOI begin")
        || trimmed_comment.starts_with(b";thumbnail begin")
        || trimmed_comment.starts_with(b";thumbnail_JPG begin")
        || trimmed_comment.starts_with(b"; jpg begin")
        || trimmed_comment.starts_with(b";jpg begin")
        || trimmed_comment.starts_with(b"; png begin")
        || trimmed_comment.starts_with(b";png begin")
}

fn get_or_insert_named_obj(
    objects: &mut Vec<NamedObjTracker>,
    by_name: &mut HashMap<String, usize>,
    raw_name: &str,
) -> usize {
    let cleaned = clean_id(raw_name);
    if let Some(&idx) = by_name.get(&cleaned) {
        idx
    } else {
        let idx = objects.len();
        objects.push(NamedObjTracker {
            name: cleaned.clone(),
            geom: GeometryTracker::new(),
        });
        by_name.insert(cleaned, idx);
        idx
    }
}

fn get_or_insert_m486_obj(
    entries: &mut Vec<M486ObjTracker>,
    by_s: &mut HashMap<i32, usize>,
    s_index: i32,
) -> usize {
    if let Some(&pos) = by_s.get(&s_index) {
        pos
    } else {
        let pos = entries.len();
        entries.push(M486ObjTracker {
            s_index,
            custom_name: None,
            geom: GeometryTracker::new(),
        });
        by_s.insert(s_index, pos);
        pos
    }
}

fn apply_m486_pass1(
    params: M486Params,
    entries: &mut Vec<M486ObjTracker>,
    by_s: &mut HashMap<i32, usize>,
    active_m486_pos: &mut Option<usize>,
    active_m486_s: &mut Option<i32>,
    next_unnamed_a_s: &mut i32,
) {
    if let Some(t_count) = params.t_count {
        if (0..=4096).contains(&t_count) {
            for idx in 0..t_count {
                get_or_insert_m486_obj(entries, by_s, idx);
            }
        }
    }

    let mut line_s_nonneg: Option<i32> = None;
    if let Some(s_idx) = params.s_index {
        if s_idx >= 0 {
            let pos = get_or_insert_m486_obj(entries, by_s, s_idx);
            *active_m486_pos = Some(pos);
            *active_m486_s = Some(s_idx);
            line_s_nonneg = Some(s_idx);
        } else {
            *active_m486_pos = None;
            *active_m486_s = None;
        }
    }

    if let Some(raw_a) = params.a_name {
        let target_s = if let Some(s_idx) = line_s_nonneg {
            s_idx
        } else if let Some(cur_s) = *active_m486_s {
            cur_s
        } else {
            let s_idx = *next_unnamed_a_s;
            *next_unnamed_a_s += 1;
            s_idx
        };
        if target_s >= 0 {
            let pos = get_or_insert_m486_obj(entries, by_s, target_s);
            entries[pos].custom_name = Some(clean_id(&raw_a));
        }
    }
}

fn scan_pass1(path: &Path, mode: Mode) -> io::Result<Pass1Result> {
    let file = File::open(path)?;
    let mut reader = BufReader::with_capacity(IO_BUFFER_BYTES, file);
    let mut line = Vec::with_capacity(512);

    let mut dialect: Option<Dialect> = match mode {
        Mode::Auto => None,
        Mode::Slicer => Some(Dialect::Slicer),
        Mode::M486 => Some(Dialect::M486),
        Mode::Cura => Some(Dialect::Cura),
        Mode::IdeaMaker => Some(Dialect::IdeaMaker),
    };
    let mut locked_by_marker = mode != Mode::Auto;
    let mut detected_newline = false;
    let mut use_crlf = false;

    let mut seen_first_gcode = false;
    let mut ideamaker_has_total_num_header = false;
    let mut last_ideamaker_named_obj: Option<usize> = None;

    let mut named_objects: Vec<NamedObjTracker> = Vec::new();
    let mut named_by_clean: HashMap<String, usize> = HashMap::new();
    let mut ideamaker_by_id: HashMap<String, usize> = HashMap::new();
    let mut active_named_idx: Option<usize> = None;

    let mut m486_entries: Vec<M486ObjTracker> = Vec::new();
    let mut m486_by_s: HashMap<i32, usize> = HashMap::new();
    let mut active_m486_pos: Option<usize> = None;
    let mut active_m486_s: Option<i32> = None;
    let mut next_unnamed_a_s: i32 = 0;

    let mut motion = MotionState::default();

    loop {
        line.clear();
        let n = reader.read_until(b'\n', &mut line)?;
        if n == 0 {
            break;
        }

        let (raw_no_nl, nl) = split_line_ending(&line);
        if !detected_newline && !nl.is_empty() {
            detected_newline = true;
            use_crlf = nl == b"\r\n";
        }

        let trimmed = trim_ascii_ws(raw_no_nl);
        if trimmed.is_empty() {
            continue;
        }

        if trimmed[0] == b';' {
            if mode == Mode::Auto && dialect.is_none() {
                if let Some(d) = detect_slicer_from_comment(trimmed) {
                    dialect = Some(d);
                }
            }

            // Auto-lock on explicit object comment markers
            if mode == Mode::Auto && !locked_by_marker {
                if trimmed.starts_with(b"; printing object ") {
                    dialect = Some(Dialect::Slicer);
                    locked_by_marker = true;
                } else if trimmed.starts_with(b";MESH:") {
                    dialect = Some(Dialect::Cura);
                    locked_by_marker = true;
                } else if trimmed.starts_with(b";PRINTING:")
                    || trimmed.starts_with(b";TOTAL_NUM:")
                {
                    dialect = Some(Dialect::IdeaMaker);
                    locked_by_marker = true;
                }
            }

            match dialect {
                Some(Dialect::Slicer) => {
                    if let Some(rest) = trimmed.strip_prefix(b"; printing object ") {
                        let raw_id = String::from_utf8_lossy(trim_ascii_ws(rest));
                        if !raw_id.is_empty() {
                            let idx = get_or_insert_named_obj(
                                &mut named_objects,
                                &mut named_by_clean,
                                &raw_id,
                            );
                            active_named_idx = Some(idx);
                        }
                    } else if trimmed.starts_with(b"; stop printing object") {
                        active_named_idx = None;
                    }
                }
                Some(Dialect::Cura) => {
                    if let Some(rest) = trimmed.strip_prefix(b";MESH:") {
                        let mesh_bytes = trim_ascii_ws(rest);
                        if mesh_bytes.eq_ignore_ascii_case(b"NONMESH") || mesh_bytes.is_empty() {
                            active_named_idx = None;
                        } else {
                            let raw_mesh = String::from_utf8_lossy(mesh_bytes);
                            let idx = get_or_insert_named_obj(
                                &mut named_objects,
                                &mut named_by_clean,
                                &raw_mesh,
                            );
                            active_named_idx = Some(idx);
                        }
                    } else if trimmed.starts_with(b";TIME_ELAPSED:")
                        || trimmed.starts_with(b";LAYER:")
                    {
                        active_named_idx = None;
                    }
                }
                Some(Dialect::IdeaMaker) => {
                    if !seen_first_gcode && trimmed.starts_with(b";TOTAL_NUM:") {
                        ideamaker_has_total_num_header = true;
                    } else if let Some(rest) = trimmed.strip_prefix(b";PRINTING:") {
                        let name_bytes = trim_ascii_ws(rest);
                        if name_bytes.eq_ignore_ascii_case(b"NON-OBJECT")
                            || name_bytes.eq_ignore_ascii_case(b"NON_OBJECT")
                            || name_bytes.is_empty()
                        {
                            active_named_idx = None;
                            last_ideamaker_named_obj = None;
                        } else {
                            let raw_name = String::from_utf8_lossy(name_bytes);
                            let idx = get_or_insert_named_obj(
                                &mut named_objects,
                                &mut named_by_clean,
                                &raw_name,
                            );
                            last_ideamaker_named_obj = Some(idx);
                            if !ideamaker_has_total_num_header || seen_first_gcode {
                                active_named_idx = Some(idx);
                            }
                        }
                    } else if let Some(rest) = trimmed.strip_prefix(b";PRINTING_ID:") {
                        let id_bytes = trim_ascii_ws(rest);
                        if id_bytes == b"-1" || id_bytes.is_empty() {
                            active_named_idx = None;
                            last_ideamaker_named_obj = None;
                        } else {
                            let id_str = String::from_utf8_lossy(id_bytes).into_owned();
                            let idx = if let Some(prev_idx) = last_ideamaker_named_obj.take() {
                                ideamaker_by_id.insert(id_str, prev_idx);
                                prev_idx
                            } else if let Some(&known_idx) = ideamaker_by_id.get(&id_str) {
                                known_idx
                            } else {
                                let fallback_idx = get_or_insert_named_obj(
                                    &mut named_objects,
                                    &mut named_by_clean,
                                    &id_str,
                                );
                                ideamaker_by_id.insert(id_str, fallback_idx);
                                fallback_idx
                            };
                            if !ideamaker_has_total_num_header || seen_first_gcode {
                                active_named_idx = Some(idx);
                            }
                        }
                    } else if trimmed == b";REMAINING_TIME: 0" || trimmed == b";REMAINING_TIME:0" {
                        active_named_idx = None;
                    }
                }
                _ => {}
            }
            continue;
        }

        // Non-comment G-code line
        if !seen_first_gcode {
            seen_first_gcode = true;
            if ideamaker_has_total_num_header {
                active_named_idx = None;
                last_ideamaker_named_obj = None;
            }
        }

        match parse_non_comment_gcode(raw_no_nl) {
            ParsedCommand::AlreadyProcessedDefine => {
                return Ok(Pass1Result {
                    already_processed: true,
                    dialect,
                    use_crlf,
                    ideamaker_has_total_num_header,
                    objects: Vec::new(),
                    m486_names: HashMap::new(),
                    ideamaker_id_names: HashMap::new(),
                });
            }
            ParsedCommand::G90 => {
                motion.abs_xy = true;
            }
            ParsedCommand::G91 => {
                motion.abs_xy = false;
            }
            ParsedCommand::M82 => {
                motion.abs_e = true;
            }
            ParsedCommand::M83 => {
                motion.abs_e = false;
            }
            ParsedCommand::G92 { has_any, x, y, e } => {
                motion.apply_g92(has_any, x, y, e);
            }
            ParsedCommand::M486(params) => {
                if mode == Mode::Auto && !locked_by_marker {
                    dialect = Some(Dialect::M486);
                    locked_by_marker = true;
                }
                if dialect == Some(Dialect::M486) {
                    apply_m486_pass1(
                        params,
                        &mut m486_entries,
                        &mut m486_by_s,
                        &mut active_m486_pos,
                        &mut active_m486_s,
                        &mut next_unnamed_a_s,
                    );
                }
            }
            ParsedCommand::Move(kind, params) => match dialect {
                Some(Dialect::M486) => {
                    let active_geom = active_m486_pos.map(|pos| &mut m486_entries[pos].geom);
                    motion.apply_move(kind, params, active_geom);
                }
                Some(Dialect::Slicer | Dialect::Cura | Dialect::IdeaMaker) => {
                    let active_geom = active_named_idx.map(|idx| &mut named_objects[idx].geom);
                    motion.apply_move(kind, params, active_geom);
                }
                None => {
                    motion.apply_move(kind, params, None);
                }
            },
            ParsedCommand::Other => {}
        }
    }

    let mut final_objects: Vec<(String, Option<FinalGeometry>)> = Vec::new();
    let mut m486_names: HashMap<i32, String> = HashMap::new();
    let mut ideamaker_id_names: HashMap<String, String> = HashMap::new();

    match dialect {
        Some(Dialect::M486) => {
            let mut used_names: HashSet<String> = HashSet::with_capacity(m486_entries.len());
            for mut entry in m486_entries {
                let base = entry
                    .custom_name
                    .unwrap_or_else(|| entry.s_index.to_string());
                let final_name = if used_names.contains(&base) {
                    format!("{}_{}", base, entry.s_index)
                } else {
                    base
                };
                used_names.insert(final_name.clone());
                m486_names.insert(entry.s_index, final_name.clone());
                final_objects.push((final_name, entry.geom.finalize()));
            }
        }
        Some(Dialect::Slicer | Dialect::Cura | Dialect::IdeaMaker) => {
            for (id_str, &idx) in &ideamaker_by_id {
                if let Some(obj) = named_objects.get(idx) {
                    ideamaker_id_names.insert(id_str.clone(), obj.name.clone());
                }
            }
            for mut obj in named_objects {
                final_objects.push((obj.name, obj.geom.finalize()));
            }
        }
        None => {}
    }

    Ok(Pass1Result {
        already_processed: false,
        dialect,
        use_crlf,
        ideamaker_has_total_num_header,
        objects: final_objects,
        m486_names,
        ideamaker_id_names,
    })
}

fn write_define_block<W: Write>(
    writer: &mut W,
    objects: &[(String, Option<FinalGeometry>)],
    nl: &[u8],
) -> io::Result<()> {
    // Always begin with a comment line so every `EXCLUDE_OBJECT_DEFINE NAME=` line is preceded
    // by `\n` (matching Moonraker `metadata.py` `r"\n((DEFINE_OBJECT)|(EXCLUDE_OBJECT_DEFINE)) NAME="`).
    writer.write_all(b"; Pre-Processed for Cancel-Object support by k2gcode v")?;
    writer.write_all(env!("CARGO_PKG_VERSION").as_bytes())?;
    writer.write_all(nl)?;

    let mut header_count = String::with_capacity(32);
    header_count.push_str("; ");
    header_count.push_str(&objects.len().to_string());
    header_count.push_str(" known objects");
    writer.write_all(header_count.as_bytes())?;
    writer.write_all(nl)?;

    let mut line_buf = String::with_capacity(256);
    for (name, geom_opt) in objects {
        line_buf.clear();
        line_buf.push_str("EXCLUDE_OBJECT_DEFINE NAME=");
        line_buf.push_str(name);
        if let Some(geom) = geom_opt {
            line_buf.push_str(" CENTER=");
            format_coord_fixed3(geom.center[0], &mut line_buf);
            line_buf.push(',');
            format_coord_fixed3(geom.center[1], &mut line_buf);

            line_buf.push_str(" POLYGON=[");
            for (i, pt) in geom.polygon.iter().enumerate() {
                if i > 0 {
                    line_buf.push(',');
                }
                line_buf.push('[');
                format_coord_json(pt[0], &mut line_buf);
                line_buf.push(',');
                format_coord_json(pt[1], &mut line_buf);
                line_buf.push(']');
            }
            line_buf.push(']');
        }
        writer.write_all(line_buf.as_bytes())?;
        writer.write_all(nl)?;
    }

    Ok(())
}

#[inline]
fn write_object_start<W: Write>(writer: &mut W, name: &str, nl: &[u8]) -> io::Result<()> {
    writer.write_all(b"EXCLUDE_OBJECT_START NAME=")?;
    writer.write_all(name.as_bytes())?;
    writer.write_all(nl)
}

#[inline]
fn write_object_end<W: Write>(writer: &mut W, name: &str, nl: &[u8]) -> io::Result<()> {
    writer.write_all(b"EXCLUDE_OBJECT_END NAME=")?;
    writer.write_all(name.as_bytes())?;
    writer.write_all(nl)
}

fn should_inject_defines_before_line(
    trimmed: &[u8],
    dialect: Dialect,
    ideamaker_in_header_table: bool,
    bytes_read_so_far: u64,
) -> bool {
    if bytes_read_so_far >= MAX_HEADER_SCAN_BEFORE_INJECT {
        return true;
    }
    if trimmed.is_empty() {
        return false;
    }
    if trimmed[0] != b';' {
        // First non-comment G-code line (including M486!)
        return true;
    }
    // Inject before base64 thumbnail blocks so defines stay in the first few KiB
    // well inside Moonraker's 1 MiB `READ_SIZE` header scan, while keeping thumbnails untouched!
    if is_thumbnail_begin_comment(trimmed) {
        return true;
    }
    // Also inject if an object start marker appears before any G-code command
    match dialect {
        Dialect::Slicer => trimmed.starts_with(b"; printing object "),
        Dialect::Cura => {
            if let Some(rest) = trimmed.strip_prefix(b";MESH:") {
                let mesh = trim_ascii_ws(rest);
                !mesh.is_empty() && !mesh.eq_ignore_ascii_case(b"NONMESH")
            } else {
                false
            }
        }
        Dialect::IdeaMaker => {
            if ideamaker_in_header_table {
                false
            } else if let Some(rest) = trimmed.strip_prefix(b";PRINTING:") {
                let name = trim_ascii_ws(rest);
                !name.is_empty()
                    && !name.eq_ignore_ascii_case(b"NON-OBJECT")
                    && !name.eq_ignore_ascii_case(b"NON_OBJECT")
            } else {
                false
            }
        }
        Dialect::M486 => false,
    }
}

fn copy_file_atomic(src: &Path, dest_target: &Path) -> io::Result<u64> {
    let (tmp_path, mut guard) = make_sibling_temp_path(dest_target);
    let mut reader = BufReader::with_capacity(IO_BUFFER_BYTES, File::open(src)?);
    let out_file = OpenOptions::new()
        .write(true)
        .create(true)
        .truncate(true)
        .open(&tmp_path)?;
    if let Ok(meta) = fs::metadata(src) {
        let _ = fs::set_permissions(&tmp_path, meta.permissions());
    }
    let mut writer = CountingWriter::new(BufWriter::with_capacity(IO_BUFFER_BYTES, out_file));
    io::copy(&mut reader, &mut writer)?;
    writer.flush()?;
    let bytes_out = writer.bytes_written;
    drop(writer);
    fs::rename(&tmp_path, dest_target)?;
    guard.disarm();
    Ok(bytes_out)
}

fn make_sibling_temp_path(dest_target: &Path) -> (PathBuf, TempFileGuard) {
    let parent = dest_target
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    let fname = dest_target
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("gcode");
    let pid = std::process::id();
    let tmp_path = parent.join(format!(".{}.k2gcode.{}.tmp", fname, pid));
    let guard = TempFileGuard::new(tmp_path.clone());
    (tmp_path, guard)
}

fn resolve_destination(input_path: &Path, output_opt: Option<&Path>) -> io::Result<(PathBuf, bool)> {
    let input_canon = fs::canonicalize(input_path)?;
    match output_opt {
        None => Ok((input_canon, false)),
        Some(out) => {
            if let Ok(meta) = fs::symlink_metadata(out) {
                let target = if meta.file_type().is_symlink() {
                    fs::canonicalize(out)?
                } else {
                    out.to_path_buf()
                };
                let target_canon = fs::canonicalize(&target).unwrap_or_else(|_| target.clone());
                let is_separate = target_canon != input_canon;
                Ok((target, is_separate))
            } else {
                Ok((out.to_path_buf(), true))
            }
        }
    }
}

/// Stream-preprocess a G-code file in two constant-memory passes (`64 KiB` buffers).
pub fn preprocess_file(input_path: &Path, opts: &PreprocessOptions) -> io::Result<PreprocessSummary> {
    let (summary, _objects) = preprocess_file_with_objects(input_path, opts)?;
    Ok(summary)
}

/// Stream-preprocess a G-code file and also return all defined `ObjectDefinition` entries
/// (including parsing existing `EXCLUDE_OBJECT_DEFINE` header lines when `already_processed` is true).
pub fn preprocess_file_with_objects(
    input_path: &Path,
    opts: &PreprocessOptions,
) -> io::Result<(PreprocessSummary, Vec<ObjectDefinition>)> {
    let input_meta = fs::metadata(input_path)?;
    let bytes_in = input_meta.len();

    let (dest_target, is_separate_output) =
        resolve_destination(input_path, opts.output.as_deref())?;

    let pass1 = scan_pass1(input_path, opts.mode)?;
    if pass1.already_processed {
        let bytes_out = if is_separate_output {
            copy_file_atomic(input_path, &dest_target)?
        } else {
            bytes_in
        };
        let existing_objects =
            crate::metadata::parse_objects_from_file_header(input_path).unwrap_or_default();
        return Ok((
            PreprocessSummary {
                objects_defined: 0,
                bytes_in,
                bytes_out,
                already_processed: true,
            },
            existing_objects,
        ));
    }

    let Some(dialect) = pass1.dialect else {
        let bytes_out = if is_separate_output {
            copy_file_atomic(input_path, &dest_target)?
        } else {
            bytes_in
        };
        return Ok((
            PreprocessSummary {
                objects_defined: 0,
                bytes_in,
                bytes_out,
                already_processed: false,
            },
            Vec::new(),
        ));
    };

    if pass1.objects.is_empty() {
        let bytes_out = if is_separate_output {
            copy_file_atomic(input_path, &dest_target)?
        } else {
            bytes_in
        };
        return Ok((
            PreprocessSummary {
                objects_defined: 0,
                bytes_in,
                bytes_out,
                already_processed: false,
            },
            Vec::new(),
        ));
    }

    let nl: &[u8] = if pass1.use_crlf { b"\r\n" } else { b"\n" };
    let (tmp_path, mut guard) = make_sibling_temp_path(&dest_target);

    let out_file = OpenOptions::new()
        .write(true)
        .create(true)
        .truncate(true)
        .open(&tmp_path)?;

    // Preserve target permissions if destination exists, else copy input permissions
    if let Ok(dest_meta) = fs::metadata(&dest_target) {
        let _ = fs::set_permissions(&tmp_path, dest_meta.permissions());
    } else {
        let _ = fs::set_permissions(&tmp_path, input_meta.permissions());
    }

    let mut reader = BufReader::with_capacity(IO_BUFFER_BYTES, File::open(input_path)?);
    let mut writer = CountingWriter::new(BufWriter::with_capacity(IO_BUFFER_BYTES, out_file));
    let mut line = Vec::with_capacity(512);

    let mut defines_injected = false;
    let mut seen_first_gcode = false;
    let mut bytes_read_so_far: u64 = 0;
    let mut last_line_had_nl = true;
    let mut current_object: Option<String> = None;

    loop {
        line.clear();
        let n = reader.read_until(b'\n', &mut line)?;
        if n == 0 {
            break;
        }
        bytes_read_so_far += n as u64;

        let (raw_no_nl, line_nl) = split_line_ending(&line);
        last_line_had_nl = !line_nl.is_empty();
        let trimmed = trim_ascii_ws(raw_no_nl);

        if !trimmed.is_empty() && trimmed[0] != b';' {
            seen_first_gcode = true;
        }
        let ideamaker_in_header_table =
            dialect == Dialect::IdeaMaker && pass1.ideamaker_has_total_num_header && !seen_first_gcode;

        if !defines_injected
            && should_inject_defines_before_line(
                trimmed,
                dialect,
                ideamaker_in_header_table,
                bytes_read_so_far,
            )
        {
            write_define_block(&mut writer, &pass1.objects, nl)?;
            defines_injected = true;
        }

        match dialect {
            Dialect::M486 => {
                if let Some(m486) = is_m486_command_line(raw_no_nl) {
                    if let Some(s_idx) = m486.s_index {
                        if s_idx < 0 {
                            if let Some(prev) = current_object.take() {
                                write_object_end(&mut writer, &prev, nl)?;
                            }
                        } else if let Some(target_name) = pass1.m486_names.get(&s_idx) {
                            if current_object.as_deref() != Some(target_name.as_str()) {
                                if let Some(prev) = current_object.take() {
                                    write_object_end(&mut writer, &prev, nl)?;
                                }
                                write_object_start(&mut writer, target_name, nl)?;
                                current_object = Some(target_name.clone());
                            }
                        }
                    }
                    // Comment out M486 line cleanly so Klipper doesn't log unknown command M486
                    writer.write_all(b"; ")?;
                    writer.write_all(&line)?;
                    if line_nl.is_empty() {
                        writer.write_all(nl)?;
                        last_line_had_nl = true;
                    }
                    continue;
                }

                writer.write_all(&line)?;
            }
            Dialect::Slicer => {
                writer.write_all(&line)?;
                if trimmed.first() == Some(&b';') {
                    if let Some(rest) = trimmed.strip_prefix(b"; printing object ") {
                        let raw_id = String::from_utf8_lossy(trim_ascii_ws(rest));
                        if !raw_id.is_empty() {
                            if !last_line_had_nl {
                                writer.write_all(nl)?;
                                last_line_had_nl = true;
                            }
                            let cleaned = clean_id(&raw_id);
                            if let Some(prev) = current_object.take() {
                                if prev != cleaned {
                                    write_object_end(&mut writer, &prev, nl)?;
                                    write_object_start(&mut writer, &cleaned, nl)?;
                                } else {
                                    // Already active
                                }
                            } else {
                                write_object_start(&mut writer, &cleaned, nl)?;
                            }
                            current_object = Some(cleaned);
                        }
                    } else if let Some(rest) = trimmed.strip_prefix(b"; stop printing object") {
                        let raw_id = String::from_utf8_lossy(trim_ascii_ws(rest));
                        if !last_line_had_nl {
                            writer.write_all(nl)?;
                            last_line_had_nl = true;
                        }
                        if let Some(prev) = current_object.take() {
                            let end_name = if raw_id.is_empty() {
                                prev
                            } else {
                                clean_id(&raw_id)
                            };
                            write_object_end(&mut writer, &end_name, nl)?;
                        } else if !raw_id.is_empty() {
                            let end_name = clean_id(&raw_id);
                            write_object_end(&mut writer, &end_name, nl)?;
                        }
                    }
                }
            }
            Dialect::Cura => {
                writer.write_all(&line)?;
                if trimmed.first() == Some(&b';') {
                    if let Some(rest) = trimmed.strip_prefix(b";MESH:") {
                        let mesh_bytes = trim_ascii_ws(rest);
                        if !last_line_had_nl {
                            writer.write_all(nl)?;
                            last_line_had_nl = true;
                        }
                        if mesh_bytes.eq_ignore_ascii_case(b"NONMESH") || mesh_bytes.is_empty() {
                            if let Some(prev) = current_object.take() {
                                write_object_end(&mut writer, &prev, nl)?;
                            }
                        } else {
                            let cleaned = clean_id(&String::from_utf8_lossy(mesh_bytes));
                            if let Some(prev) = current_object.take() {
                                write_object_end(&mut writer, &prev, nl)?;
                            }
                            write_object_start(&mut writer, &cleaned, nl)?;
                            current_object = Some(cleaned);
                        }
                    } else if (trimmed.starts_with(b";TIME_ELAPSED:")
                        || trimmed.starts_with(b";LAYER:"))
                        && current_object.is_some()
                    {
                        if !last_line_had_nl {
                            writer.write_all(nl)?;
                            last_line_had_nl = true;
                        }
                        if let Some(prev) = current_object.take() {
                            write_object_end(&mut writer, &prev, nl)?;
                        }
                    }
                }
            }
            Dialect::IdeaMaker => {
                writer.write_all(&line)?;
                if defines_injected && !ideamaker_in_header_table && trimmed.first() == Some(&b';')
                {
                    if let Some(rest) = trimmed.strip_prefix(b";PRINTING:") {
                        let name_bytes = trim_ascii_ws(rest);
                        if !last_line_had_nl {
                            writer.write_all(nl)?;
                            last_line_had_nl = true;
                        }
                        if name_bytes.eq_ignore_ascii_case(b"NON-OBJECT")
                            || name_bytes.eq_ignore_ascii_case(b"NON_OBJECT")
                            || name_bytes.is_empty()
                        {
                            if let Some(prev) = current_object.take() {
                                write_object_end(&mut writer, &prev, nl)?;
                            }
                        } else {
                            let cleaned = clean_id(&String::from_utf8_lossy(name_bytes));
                            if current_object.as_deref() != Some(cleaned.as_str()) {
                                if let Some(prev) = current_object.take() {
                                    write_object_end(&mut writer, &prev, nl)?;
                                }
                                write_object_start(&mut writer, &cleaned, nl)?;
                                current_object = Some(cleaned);
                            }
                        }
                    } else if let Some(rest) = trimmed.strip_prefix(b";PRINTING_ID:") {
                        let id_bytes = trim_ascii_ws(rest);
                        if !last_line_had_nl {
                            writer.write_all(nl)?;
                            last_line_had_nl = true;
                        }
                        if id_bytes == b"-1" || id_bytes.is_empty() {
                            if let Some(prev) = current_object.take() {
                                write_object_end(&mut writer, &prev, nl)?;
                            }
                        } else {
                            let id_str = String::from_utf8_lossy(id_bytes);
                            if let Some(target_name) = pass1.ideamaker_id_names.get(id_str.as_ref())
                            {
                                if current_object.as_deref() != Some(target_name.as_str()) {
                                    if let Some(prev) = current_object.take() {
                                        write_object_end(&mut writer, &prev, nl)?;
                                    }
                                    write_object_start(&mut writer, target_name, nl)?;
                                    current_object = Some(target_name.clone());
                                }
                            }
                        }
                    } else if (trimmed == b";REMAINING_TIME: 0"
                        || trimmed == b";REMAINING_TIME:0")
                        && current_object.is_some()
                    {
                        if !last_line_had_nl {
                            writer.write_all(nl)?;
                            last_line_had_nl = true;
                        }
                        if let Some(prev) = current_object.take() {
                            write_object_end(&mut writer, &prev, nl)?;
                        }
                    }
                }
            }
        }
    }

    if !defines_injected {
        if !last_line_had_nl {
            writer.write_all(nl)?;
            last_line_had_nl = true;
        }
        write_define_block(&mut writer, &pass1.objects, nl)?;
    }

    if let Some(prev) = current_object.take() {
        if !last_line_had_nl {
            writer.write_all(nl)?;
        }
        write_object_end(&mut writer, &prev, nl)?;
    }

    writer.flush()?;
    let bytes_out = writer.bytes_written;
    drop(writer);

    fs::rename(&tmp_path, &dest_target)?;
    guard.disarm();

    let objects_defined = pass1.objects.len();
    let object_defs: Vec<ObjectDefinition> = pass1
        .objects
        .into_iter()
        .map(|(name, geom_opt)| ObjectDefinition {
            name,
            center: geom_opt.as_ref().map(|g| g.center),
            polygon: geom_opt.map(|g| g.polygon),
        })
        .collect();

    Ok((
        PreprocessSummary {
            objects_defined,
            bytes_in,
            bytes_out,
            already_processed: false,
        },
        object_defs,
    ))
}
