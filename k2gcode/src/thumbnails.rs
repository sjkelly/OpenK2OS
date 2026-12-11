use std::fs::{self, OpenOptions};
use std::io::{Cursor, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use serde::{Deserialize, Serialize};
use zune_jpeg::JpegDecoder;

/// Maximum base64 payload buffered for a single thumbnail block (8 MiB).
const MAX_SINGLE_THUMB_B64_BYTES: usize = 8 * 1024 * 1024;

static TEMP_SEQ: AtomicU64 = AtomicU64::new(1);

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ThumbnailInfo {
    pub width: u32,
    pub height: u32,
    pub size: u64,
    pub relative_path: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ThumbnailFormat {
    Png,
    Jpeg,
}

impl ThumbnailFormat {
    pub fn extension(self) -> &'static str {
        match self {
            ThumbnailFormat::Png => "png",
            ThumbnailFormat::Jpeg => "jpg",
        }
    }
}

#[derive(Debug, Clone)]
pub struct ExtractedThumbnail {
    pub format: ThumbnailFormat,
    pub width: u32,
    pub height: u32,
    pub bytes: Vec<u8>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BlockKind {
    /// `; thumbnail begin WxH B64_LEN` .. `; thumbnail end`
    ThumbnailPng,
    /// `; thumbnail_JPG begin WxH B64_LEN` .. `; thumbnail_JPG end`
    ThumbnailJpeg,
    /// `; png begin W*H LEN ...` .. `; png end` (Creality Print)
    CrealityPng,
    /// `; jpg begin W*H LEN ...` .. `; jpg end` (Creality Print)
    CrealityJpeg,
}

impl BlockKind {
    fn expected_format(self) -> ThumbnailFormat {
        match self {
            BlockKind::ThumbnailPng | BlockKind::CrealityPng => ThumbnailFormat::Png,
            BlockKind::ThumbnailJpeg | BlockKind::CrealityJpeg => ThumbnailFormat::Jpeg,
        }
    }

    fn allows_decoded_byte_len(self) -> bool {
        matches!(self, BlockKind::CrealityPng | BlockKind::CrealityJpeg)
    }
}

struct ActiveBlock {
    kind: BlockKind,
    decl_width: u32,
    decl_height: u32,
    expected_len: u64,
    b64_buf: Vec<u8>,
    overflowed: bool,
}

/// Constant-memory streaming collector for G-code thumbnail comment blocks.
#[derive(Default)]
pub struct ThumbnailStreamCollector {
    active: Option<ActiveBlock>,
    completed: Vec<ExtractedThumbnail>,
}

impl ThumbnailStreamCollector {
    pub fn new() -> Self {
        Self::default()
    }

    #[inline]
    pub fn is_in_block(&self) -> bool {
        self.active.is_some()
    }

    #[inline]
    pub fn has_thumbnails(&self) -> bool {
        !self.completed.is_empty()
    }

    /// Feed a single raw G-code line (with or without trailing `\r\n` / `\n`).
    /// Returns `true` if the line belonged to a thumbnail comment block (`begin`, payload, or `end`).
    pub fn feed_line(&mut self, raw_line: &[u8]) -> bool {
        let trimmed = trim_ws_crlf(raw_line);
        if trimmed.is_empty() {
            return self.active.is_some();
        }

        if trimmed[0] != b';' {
            // Non-comment G-code line terminates any unterminated/corrupt thumbnail block.
            self.active = None;
            return false;
        }

        let after_semi = trim_leading_ws(&trimmed[1..]);

        if let Some((kind, is_begin, rest)) = parse_block_directive(after_semi) {
            if is_begin {
                if let Some((w, h, exp_len)) = parse_begin_params(rest) {
                    let cap = (exp_len as usize).min(MAX_SINGLE_THUMB_B64_BYTES);
                    self.active = Some(ActiveBlock {
                        kind,
                        decl_width: w,
                        decl_height: h,
                        expected_len: exp_len,
                        b64_buf: Vec::with_capacity(cap.min(64 * 1024)),
                        overflowed: false,
                    });
                } else {
                    self.active = None;
                }
                return true;
            } else {
                // `end` directive
                if let Some(block) = self.active.take() {
                    if block.kind == kind && !block.overflowed {
                        if let Some(thumb) = finalize_block(block) {
                            // Replace prior duplicate (width, height, format) if any
                            if let Some(existing) = self.completed.iter_mut().find(|t| {
                                t.width == thumb.width
                                    && t.height == thumb.height
                                    && t.format == thumb.format
                            }) {
                                *existing = thumb;
                            } else {
                                self.completed.push(thumb);
                            }
                        }
                    }
                }
                return true;
            }
        }

        if let Some(ref mut block) = self.active {
            if !block.overflowed {
                for &b in after_semi {
                    if b == b' ' || b == b'\t' || b == b'\r' || b == b'\n' {
                        continue;
                    }
                    if block.b64_buf.len() >= MAX_SINGLE_THUMB_B64_BYTES {
                        block.overflowed = true;
                        block.b64_buf.clear();
                        break;
                    }
                    block.b64_buf.push(b);
                }
            }
            return true;
        }

        false
    }

    pub fn into_thumbnails(self) -> Vec<ExtractedThumbnail> {
        self.completed
    }
}

/// Extract all valid thumbnail blocks from an in-memory G-code byte slice.
pub fn parse_thumbnails_from_bytes(data: &[u8]) -> Vec<ExtractedThumbnail> {
    let mut collector = ThumbnailStreamCollector::new();
    for line in data.split_inclusive(|&b| b == b'\n') {
        collector.feed_line(line);
    }
    collector.into_thumbnails()
}

/// Extract and atomically write thumbnails from a G-code text/byte slice next to `gcode_path`.
pub fn extract_thumbnails_from_text(
    gcode_path: &Path,
    data: &[u8],
) -> Option<Vec<ThumbnailInfo>> {
    let extracted = parse_thumbnails_from_bytes(data);
    write_thumbnails_atomic(gcode_path, &extracted)
}

struct TempThumbGuard {
    path: PathBuf,
    armed: bool,
}

impl Drop for TempThumbGuard {
    fn drop(&mut self) {
        if self.armed {
            let _ = fs::remove_file(&self.path);
        }
    }
}

/// Atomically write verified thumbnails into `<gcode_parent>/.thumbs/<gcode_stem>-<WxH>.<png|jpg>`
/// and return Moonraker-compatible `ThumbnailInfo` records (`relative_path: ".thumbs/<name>"`).
pub fn write_thumbnails_atomic(
    gcode_path: &Path,
    extracted: &[ExtractedThumbnail],
) -> Option<Vec<ThumbnailInfo>> {
    if extracted.is_empty() {
        return None;
    }

    let parent = gcode_path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    let thumbs_dir = parent.join(".thumbs");
    if fs::create_dir_all(&thumbs_dir).is_err() {
        return None;
    }

    let stem = gcode_path
        .file_stem()
        .and_then(|s| s.to_str())
        .filter(|s| !s.is_empty())
        .unwrap_or("gcode");

    let pid = std::process::id();
    let mut out = Vec::with_capacity(extracted.len());

    for thumb in extracted {
        let ext = thumb.format.extension();
        let file_name = format!("{}-{}x{}.{}", stem, thumb.width, thumb.height, ext);
        let dest_path = thumbs_dir.join(&file_name);
        let seq = TEMP_SEQ.fetch_add(1, Ordering::Relaxed);
        let tmp_path = thumbs_dir.join(format!(".{}.k2thumb.{}.{}.tmp", file_name, pid, seq));
        let mut guard = TempThumbGuard {
            path: tmp_path.clone(),
            armed: true,
        };

        let write_res = (|| -> std::io::Result<()> {
            let mut f = OpenOptions::new()
                .write(true)
                .create(true)
                .truncate(true)
                .open(&tmp_path)?;
            f.write_all(&thumb.bytes)?;
            f.flush()?;
            drop(f);
            fs::rename(&tmp_path, &dest_path)?;
            Ok(())
        })();

        if write_res.is_ok() {
            guard.armed = false;
            out.push(ThumbnailInfo {
                width: thumb.width,
                height: thumb.height,
                size: thumb.bytes.len() as u64,
                relative_path: format!(".thumbs/{}", file_name),
            });
        }
    }

    if out.is_empty() {
        None
    } else {
        Some(out)
    }
}

fn finalize_block(block: ActiveBlock) -> Option<ExtractedThumbnail> {
    let b64_len = block.b64_buf.len() as u64;
    if !block.kind.allows_decoded_byte_len() && b64_len != block.expected_len {
        return None;
    }

    let decoded = decode_base64(&block.b64_buf)?;
    if block.kind.allows_decoded_byte_len()
        && b64_len != block.expected_len
        && (decoded.len() as u64) != block.expected_len
    {
        return None;
    }

    let (verified_fmt, actual_w, actual_h) =
        verify_image_dimensions(&decoded, block.kind.expected_format())?;

    let (width, height) = if block.decl_width > 0 && block.decl_height > 0 {
        (block.decl_width, block.decl_height)
    } else {
        (actual_w, actual_h)
    };

    Some(ExtractedThumbnail {
        format: verified_fmt,
        width,
        height,
        bytes: decoded,
    })
}

/// Verify PNG or JPEG header and dimensions using `png` (`0.17`) or `zune-jpeg` (`0.4`).
pub fn verify_image_dimensions(
    bytes: &[u8],
    _expected: ThumbnailFormat,
) -> Option<(ThumbnailFormat, u32, u32)> {
    if bytes.len() >= 20
        && &bytes[..8] == b"\x89PNG\r\n\x1a\n"
        && bytes.ends_with(b"IEND\xaeB`\x82")
    {
        let dec = png::Decoder::new(Cursor::new(bytes));
        let reader = dec.read_info().ok()?;
        let info = reader.info();
        if info.width > 0 && info.height > 0 {
            return Some((ThumbnailFormat::Png, info.width, info.height));
        }
        return None;
    }

    if bytes.len() >= 4 && bytes[0] == 0xFF && bytes[1] == 0xD8 {
        let mut dec = JpegDecoder::new(bytes);
        dec.decode_headers().ok()?;
        let info = dec.info()?;
        if info.width > 0 && info.height > 0 {
            return Some((ThumbnailFormat::Jpeg, info.width as u32, info.height as u32));
        }
        return None;
    }

    None
}

/// Fast RFC 4648 Base64 decoder ignoring ASCII whitespace.
pub fn decode_base64(input: &[u8]) -> Option<Vec<u8>> {
    const INVALID: u8 = 0xFF;
    const PAD: u8 = 0xFE;
    const WS: u8 = 0xFD;

    const LUT: [u8; 256] = {
        let mut t = [INVALID; 256];
        let mut i = 0usize;
        while i < 26 {
            t[b'A' as usize + i] = i as u8;
            t[b'a' as usize + i] = (26 + i) as u8;
            i += 1;
        }
        let mut d = 0usize;
        while d < 10 {
            t[b'0' as usize + d] = (52 + d) as u8;
            d += 1;
        }
        t[b'+' as usize] = 62;
        t[b'/' as usize] = 63;
        t[b'=' as usize] = PAD;
        t[b' ' as usize] = WS;
        t[b'\t' as usize] = WS;
        t[b'\r' as usize] = WS;
        t[b'\n' as usize] = WS;
        t
    };

    let mut out = Vec::with_capacity((input.len() / 4) * 3);
    let mut quad = [0u8; 4];
    let mut qlen = 0usize;
    let mut seen_pad = false;

    for &b in input {
        let v = LUT[b as usize];
        if v == WS {
            continue;
        }
        if v == INVALID {
            return None;
        }
        if seen_pad && v != PAD {
            return None;
        }
        if v == PAD {
            seen_pad = true;
        }
        quad[qlen] = v;
        qlen += 1;
        if qlen == 4 {
            if quad[0] == PAD || quad[1] == PAD {
                return None;
            }
            let b0 = (quad[0] << 2) | (quad[1] >> 4);
            out.push(b0);
            if quad[2] != PAD {
                let b1 = (quad[1] << 4) | (quad[2] >> 2);
                out.push(b1);
                if quad[3] != PAD {
                    let b2 = (quad[2] << 6) | quad[3];
                    out.push(b2);
                }
            } else if quad[3] != PAD {
                return None;
            }
            qlen = 0;
        }
    }

    match qlen {
        0 => {}
        1 => return None,
        2 => {
            if quad[0] == PAD || quad[1] == PAD {
                return None;
            }
            out.push((quad[0] << 2) | (quad[1] >> 4));
        }
        3 => {
            if quad[0] == PAD || quad[1] == PAD || quad[2] == PAD {
                return None;
            }
            out.push((quad[0] << 2) | (quad[1] >> 4));
            out.push((quad[1] << 4) | (quad[2] >> 2));
        }
        _ => unreachable!(),
    }

    if out.is_empty() {
        None
    } else {
        Some(out)
    }
}

#[inline]
fn trim_leading_ws(mut s: &[u8]) -> &[u8] {
    while let Some(&b) = s.first() {
        if b == b' ' || b == b'\t' {
            s = &s[1..];
        } else {
            break;
        }
    }
    s
}

#[inline]
fn trim_ws_crlf(mut s: &[u8]) -> &[u8] {
    while let Some(&b) = s.first() {
        if b == b' ' || b == b'\t' || b == b'\r' || b == b'\n' {
            s = &s[1..];
        } else {
            break;
        }
    }
    while let Some(&b) = s.last() {
        if b == b' ' || b == b'\t' || b == b'\r' || b == b'\n' {
            s = &s[..s.len() - 1];
        } else {
            break;
        }
    }
    s
}

#[inline]
fn next_ws_token(s: &[u8]) -> Option<(&[u8], &[u8])> {
    let s = trim_leading_ws(s);
    if s.is_empty() {
        return None;
    }
    let end = s
        .iter()
        .position(|&b| b == b' ' || b == b'\t')
        .unwrap_or(s.len());
    Some((&s[..end], trim_leading_ws(&s[end..])))
}

fn parse_block_directive(after_semi: &[u8]) -> Option<(BlockKind, bool, &[u8])> {
    let (tag, rest1) = next_ws_token(after_semi)?;
    let kind = if tag.eq_ignore_ascii_case(b"thumbnail") {
        BlockKind::ThumbnailPng
    } else if tag.eq_ignore_ascii_case(b"thumbnail_JPG") {
        BlockKind::ThumbnailJpeg
    } else if tag.eq_ignore_ascii_case(b"jpg") || tag.eq_ignore_ascii_case(b"jpeg") {
        BlockKind::CrealityJpeg
    } else if tag.eq_ignore_ascii_case(b"png") {
        BlockKind::CrealityPng
    } else {
        return None;
    };

    let (action, rest2) = next_ws_token(rest1)?;
    if action.eq_ignore_ascii_case(b"begin") {
        Some((kind, true, rest2))
    } else if action.eq_ignore_ascii_case(b"end") && rest2.is_empty() {
        Some((kind, false, rest2))
    } else {
        None
    }
}

fn parse_begin_params(rest: &[u8]) -> Option<(u32, u32, u64)> {
    let (dims_tok, rest1) = next_ws_token(rest)?;
    let sep_pos = dims_tok
        .iter()
        .position(|&b| b == b'x' || b == b'X' || b == b'*')?;
    let w_str = std::str::from_utf8(&dims_tok[..sep_pos]).ok()?;
    let h_str = std::str::from_utf8(&dims_tok[sep_pos + 1..]).ok()?;
    let w: u32 = w_str.parse().ok()?;
    let h: u32 = h_str.parse().ok()?;
    if w == 0 || h == 0 {
        return None;
    }

    let (len_tok, _rest2) = next_ws_token(rest1)?;
    let len_str = std::str::from_utf8(len_tok).ok()?;
    let exp_len: u64 = len_str.parse().ok()?;
    if exp_len == 0 {
        return None;
    }

    Some((w, h, exp_len))
}
