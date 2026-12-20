#!/usr/bin/env python3
"""Offline generator for `k2screen/src/font_atlas.rs` (4-bit anti-aliased Inter 4.1 atlas).

Generates proportional glyphs with Q12.4 (1/16 px) subpixel advances, optical cap-height
metrics, pairwise GPOS/kern tables extracted via Pillow/HarfBuzz (raqm), and dedicated
OpenType `tnum` tabular digit glyphs for jitter-free live numeric telemetry.

Usage (from repo root):
  nix develop '.?submodules=1' --command python3 tools/gen_font_atlas.py
"""

from __future__ import annotations

import argparse
import glob
import sys
from pathlib import Path
from typing import Dict, Iterable, List, Tuple

from PIL import ImageFont, features as pil_features

CODEPOINTS: List[int] = (
    list(range(0x20, 0x7F))
    + [
        0x00B0,  # °
        0x00B1,  # ±
        0x00B7,  # ·
        0x00D7,  # ×
        0x2013,  # –
        0x2014,  # —
        0x2022,  # •
        0x2026,  # …
        0x203A,  # ›
        0x2190,  # ←
        0x2192,  # →
        0x2713,  # ✓
    ]
)

FACES = [
    ("FACE_XS", 12, [14, 500]),
    ("FACE_SM", 14, [14, 500]),
    ("FACE_MD", 17, [17, 550]),
    ("FACE_LG", 24, [24, 620]),
    ("FACE_XL", 36, [32, 700]),
]

DEFAULT_INTER = (
    "/nix/store/xmmyk82fsrmk689nbcr7rhkgb1mwc99p-inter-4.1/"
    "share/fonts/truetype/InterVariable.ttf"
)

# Minimum |kerning delta| in 1/16 px units (2 = 0.125 px) to include in the lookup table.
KERN_MIN_Q4 = 2


def find_font(explicit: str | None) -> str:
    if explicit:
        if Path(explicit).is_file():
            return explicit
        raise FileNotFoundError(f"Font not found: {explicit}")
    if Path(DEFAULT_INTER).is_file():
        return DEFAULT_INTER
    for pat in (
        "/nix/store/*inter*/share/fonts/truetype/InterVariable.ttf",
        "/nix/store/*inter*/share/fonts/truetype/Inter*.ttf",
        "/usr/share/fonts/**/Inter*.ttf",
        "/usr/share/fonts/**/DejaVuSans.ttf",
    ):
        hits = sorted(glob.glob(pat, recursive=True))
        if hits:
            return hits[0]
    raise FileNotFoundError("Could not locate InterVariable.ttf (pass --font)")


def pack_nibbles(pixels: Iterable[int]) -> bytes:
    """Pack 8-bit alpha coverage into 4-bit nibbles (2 pixels/byte, hi then lo)."""
    nibbles = [min(15, (p * 15 + 127) // 255) for p in pixels]
    out = bytearray((len(nibbles) + 1) // 2)
    for i in range(0, len(nibbles), 2):
        hi = nibbles[i]
        lo = nibbles[i + 1] if i + 1 < len(nibbles) else 0
        out[i // 2] = (hi << 4) | lo
    return bytes(out)


def trim_and_pack_mask(
    mask, x_off: int, y_off: int, atlas: bytearray
) -> Tuple[int, int, int, int, int]:
    """Trim zero-alpha borders from a Pillow mask while preserving exact FreeType bearings."""
    w, h = mask.size
    if w == 0 or h == 0:
        return 0, 0, 0, 0, 0

    raw = list(mask)
    min_x, max_x = w, -1
    min_y, max_y = h, -1
    for py in range(h):
        row_off = py * w
        for px in range(w):
            # Treat pixels that round to 0 in 4-bit alpha as empty.
            if (raw[row_off + px] * 15 + 127) // 255 > 0:
                if px < min_x:
                    min_x = px
                if px > max_x:
                    max_x = px
                if py < min_y:
                    min_y = py
                if py > max_y:
                    max_y = py

    if max_x < min_x or max_y < min_y:
        return 0, 0, 0, 0, 0

    tw = max_x - min_x + 1
    th = max_y - min_y + 1
    cropped = []
    for py in range(min_y, max_y + 1):
        row_off = py * w
        cropped.extend(raw[row_off + min_x : row_off + max_x + 1])

    offset = len(atlas)
    atlas.extend(pack_nibbles(cropped))
    return offset, tw, th, x_off + min_x, y_off + min_y


def render_glyph(
    font: ImageFont.FreeTypeFont,
    cp: int,
    atlas: bytearray,
    ot_features: List[str] | None = None,
) -> Tuple[int, int, int, int, int, int, int]:
    ch = chr(cp)
    kwargs = {"features": ot_features} if ot_features else {}
    adv_px = font.getlength(ch, **kwargs)
    adv_q4 = max(16, round(adv_px * 16.0))

    if ch == " ":
        return (cp, 0, 0, 0, 0, 0, adv_q4)

    mask, (x_off, y_off) = font.getmask2(ch, mode="L", anchor="ls", **kwargs)
    offset, tw, th, tx_off, ty_off = trim_and_pack_mask(mask, x_off, y_off, atlas)
    return (cp, offset, tw, th, tx_off, ty_off, adv_q4)


def build_face(
    font_path: str, px: int, axes: List[int], atlas: bytearray
) -> Tuple[
    int,
    int,
    int,
    List[Tuple[int, int, int, int, int, int, int]],
    List[Tuple[int, int, int, int, int, int, int]],
    List[Tuple[int, int]],
]:
    font = ImageFont.truetype(font_path, px)
    try:
        font.set_variation_by_axes(axes)
    except OSError:
        pass

    ascent, descent = font.getmetrics()
    line_height = max(px, ascent + descent)

    # Measure optical cap height from 'H'
    h_mask, (_, h_yoff) = font.getmask2("H", mode="L", anchor="ls")
    cap_height = max(1, -h_yoff if h_yoff < 0 else h_mask.size[1])

    glyphs = [render_glyph(font, cp, atlas) for cp in CODEPOINTS]

    # Authentic OpenType `tnum` digits (0..9) for jitter-free live counters
    has_raqm = pil_features.check("raqm")
    tnum_features = ["tnum"] if has_raqm else None
    tnum_digits = [render_glyph(font, cp, atlas, tnum_features) for cp in range(ord("0"), ord("9") + 1)]
    # Guarantee identical tabular advance across all 10 digits
    max_tnum_adv = max(g[6] for g in tnum_digits)
    tnum_digits = [
        (cp, off, w, h, xo, yo, max_tnum_adv)
        for (cp, off, w, h, xo, yo, _) in tnum_digits
    ]

    # Extract pairwise kerning deltas from FreeType/HarfBuzz shaping
    singles: Dict[int, float] = {cp: font.getlength(chr(cp)) for cp in CODEPOINTS}
    kern_pairs: List[Tuple[int, int]] = []
    for a in CODEPOINTS:
        ca = chr(a)
        la = singles[a]
        for b in CODEPOINTS:
            delta_px = font.getlength(ca + chr(b)) - la - singles[b]
            delta_q4 = round(delta_px * 16.0)
            if abs(delta_q4) >= KERN_MIN_Q4:
                delta_clamped = max(-32768, min(32767, delta_q4))
                pair_key = (a << 16) | b
                kern_pairs.append((pair_key, delta_clamped))
    kern_pairs.sort(key=lambda kv: kv[0])

    return line_height, ascent, cap_height, glyphs, tnum_digits, kern_pairs


def render_rust(font_path: str) -> str:
    atlas = bytearray()
    face_defs = []
    for name, px, axes in FACES:
        lh, asc, cap, glyphs, tnum_digits, kerns = build_face(font_path, px, axes, atlas)
        face_defs.append((name, lh, asc, cap, glyphs, tnum_digits, kerns))

    lines: List[str] = [
        "// @generated by tools/gen_font_atlas.py from Inter 4.1 (SIL Open Font License 1.1).",
        "// 4-bit anti-aliased proportional font atlas with Q12.4 advances, pairwise kerning,",
        "// optical cap-height metrics, and authentic OpenType `tnum` tabular numerals.",
        "",
        "#[derive(Debug, Clone, Copy, PartialEq, Eq)]",
        "pub struct GlyphMetrics {",
        "    pub codepoint: u16,",
        "    pub offset: u32,",
        "    pub width: u8,",
        "    pub height: u8,",
        "    pub x_off: i8,",
        "    pub y_off: i8,",
        "    /// Horizontal pen advance in 1/16 px (Q12.4 fixed-point).",
        "    pub adv_q4: u16,",
        "}",
        "",
        "#[derive(Debug, Clone, Copy, PartialEq, Eq)]",
        "pub struct KernPair {",
        "    /// Packed `(left_codepoint << 16) | right_codepoint`, sorted ascending.",
        "    pub pair: u32,",
        "    /// Kerning adjustment in 1/16 px (Q12.4 fixed-point).",
        "    pub delta_q4: i16,",
        "}",
        "",
        "#[derive(Debug, Clone, Copy)]",
        "pub struct FontFace {",
        "    pub line_height: u8,",
        "    pub ascent: u8,",
        "    pub cap_height: u8,",
        "    pub glyphs: &'static [GlyphMetrics],",
        "    pub tnum_digits: &'static [GlyphMetrics; 10],",
        "    pub kerns: &'static [KernPair],",
        "}",
        "",
        "impl FontFace {",
        "    #[inline]",
        "    pub fn glyph(&self, ch: char) -> Option<&'static GlyphMetrics> {",
        "        self.glyph_mode(ch, false)",
        "    }",
        "",
        "    #[inline]",
        "    pub fn glyph_mode(&self, ch: char, tabular_digits: bool) -> Option<&'static GlyphMetrics> {",
        "        if tabular_digits && ch.is_ascii_digit() {",
        "            return Some(&self.tnum_digits[(ch as u8 - b'0') as usize]);",
        "        }",
        "        let cp = ch as u32;",
        "        if cp > u32::from(u16::MAX) {",
        "            return None;",
        "        }",
        "        let key = cp as u16;",
        "        self.glyphs",
        "            .binary_search_by_key(&key, |g| g.codepoint)",
        "            .ok()",
        "            .map(|idx| &self.glyphs[idx])",
        "    }",
        "",
        "    #[inline]",
        "    pub fn kern_q4(&self, left: u16, right: u16) -> i16 {",
        "        let key = (u32::from(left) << 16) | u32::from(right);",
        "        self.kerns",
        "            .binary_search_by_key(&key, |k| k.pair)",
        "            .map(|idx| self.kerns[idx].delta_q4)",
        "            .unwrap_or(0)",
        "    }",
        "}",
        "",
    ]

    for name, lh, asc, cap, glyphs, tnum_digits, kerns in face_defs:
        glyphs_sym = f"{name}_GLYPHS"
        tnum_sym = f"{name}_TNUM"
        kern_sym = f"{name}_KERNS"
        lines.append(f"static {glyphs_sym}: &[GlyphMetrics] = &[")
        for cp, offset, w, h, x_off, y_off, adv_q4 in glyphs:
            lines.append(
                f"    GlyphMetrics {{ codepoint: 0x{cp:04x}, offset: {offset}, "
                f"width: {w}, height: {h}, x_off: {x_off}, y_off: {y_off}, adv_q4: {adv_q4} }},"
            )
        lines.append("];")
        lines.append(f"static {tnum_sym}: &[GlyphMetrics; 10] = &[")
        for cp, offset, w, h, x_off, y_off, adv_q4 in tnum_digits:
            lines.append(
                f"    GlyphMetrics {{ codepoint: 0x{cp:04x}, offset: {offset}, "
                f"width: {w}, height: {h}, x_off: {x_off}, y_off: {y_off}, adv_q4: {adv_q4} }},"
            )
        lines.append("];")
        lines.append(f"static {kern_sym}: &[KernPair] = &[")
        for i in range(0, len(kerns), 4):
            chunk = ", ".join(
                f"KernPair {{ pair: 0x{pk:08x}, delta_q4: {dq} }}"
                for pk, dq in kerns[i : i + 4]
            )
            lines.append(f"    {chunk},")
        lines.append("];")
        lines.append(
            f"pub static {name}: FontFace = FontFace {{ "
            f"line_height: {lh}, ascent: {asc}, cap_height: {cap}, "
            f"glyphs: {glyphs_sym}, tnum_digits: {tnum_sym}, kerns: {kern_sym} }};"
        )
        lines.append("")

    lines.append("pub static ATLAS_DATA: &[u8] = &[")
    for i in range(0, len(atlas), 16):
        chunk = ", ".join(f"0x{b:02x}" for b in atlas[i : i + 16])
        lines.append(f"    {chunk},")
    lines.append("];")
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--font", help="Path to InterVariable.ttf")
    ap.add_argument(
        "--out",
        default="k2screen/src/font_atlas.rs",
        help="Output Rust module path",
    )
    args = ap.parse_args()
    font_path = find_font(args.font)
    rust_src = render_rust(font_path)
    out_path = Path(args.out)
    out_path.write_text(rust_src, encoding="utf-8")
    print(
        f"Wrote {out_path} ({len(rust_src)} chars source) from {font_path}",
        file=sys.stderr,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
