//! Zero-allocation G-code fast-path parser for traditional `G0`/`G1`/`G2`/`G3` lines.
//!
//! Matches Klipper's `gcode.py` (`args_r = re.compile('([A-Z_]+|[A-Z*])')` on
//! `line.upper()`) semantics exactly, falling back with status code `0` for
//! macros, non-`G0..G3` commands, unknown parameter letters, or malformed floats.

use core::slice;
use core::str;

pub const K2FAST_CMD_G0: u32 = 0;
pub const K2FAST_CMD_G1: u32 = 1;
pub const K2FAST_CMD_G2: u32 = 2;
pub const K2FAST_CMD_G3: u32 = 3;

pub const K2FAST_MASK_X: u32 = 1 << 0;
pub const K2FAST_MASK_Y: u32 = 1 << 1;
pub const K2FAST_MASK_Z: u32 = 1 << 2;
pub const K2FAST_MASK_E: u32 = 1 << 3;
pub const K2FAST_MASK_F: u32 = 1 << 4;
pub const K2FAST_MASK_I: u32 = 1 << 5;
pub const K2FAST_MASK_J: u32 = 1 << 6;
pub const K2FAST_MASK_K: u32 = 1 << 7;
pub const K2FAST_MASK_R: u32 = 1 << 8;
pub const K2FAST_MASK_P: u32 = 1 << 9;

/// `#[repr(C)]` parsed G0..G3 line (88 bytes on both 32-bit ARMv7 and 64-bit x86_64).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct K2FastGcodeLine {
    pub cmd: u32,
    pub mask: u32,
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub e: f64,
    pub f: f64,
    pub i: f64,
    pub j: f64,
    pub k: f64,
    pub r: f64,
    pub p: f64,
}

/// Exact IEEE-754 powers of 10 from 10^0 through 10^22.
const POW10: [f64; 23] = [
    1e0, 1e1, 1e2, 1e3, 1e4, 1e5, 1e6, 1e7, 1e8, 1e9, 1e10, 1e11, 1e12, 1e13, 1e14, 1e15, 1e16,
    1e17, 1e18, 1e19, 1e20, 1e21, 1e22,
];

#[inline(always)]
pub(crate) fn is_ascii_ws(b: u8) -> bool {
    b == b' ' || (b >= b'\t' && b <= b'\r')
}

#[inline(always)]
pub(crate) fn is_ascii_alpha(b: u8) -> bool {
    (b >= b'A' && b <= b'Z') || (b >= b'a' && b <= b'z')
}

#[inline(always)]
pub(crate) fn to_ascii_upper(b: u8) -> u8 {
    if b >= b'a' && b <= b'z' {
        b - 32
    } else {
        b
    }
}

#[inline(always)]
fn param_index(upper: u8) -> Option<usize> {
    match upper {
        b'X' => Some(0),
        b'Y' => Some(1),
        b'Z' => Some(2),
        b'E' => Some(3),
        b'F' => Some(4),
        b'I' => Some(5),
        b'J' => Some(6),
        b'K' => Some(7),
        b'R' => Some(8),
        b'P' => Some(9),
        _ => None,
    }
}

/// Parse a Klipper traditional G-code decimal float starting at `bytes[*pos]`.
///
/// Note: In Klipper `gcode.py`, `args_r.split(line.upper())` splits on every
/// letter `A-Z` (including `E`), so `G1 X10E5` is `X=10, E=5` and parameter
/// values NEVER include scientific-notation `e`/`E`, `inf`, or `nan`.
#[inline(always)]
pub(crate) fn parse_gcode_decimal(bytes: &[u8], pos: &mut usize) -> Option<f64> {
    let len = bytes.len();
    let mut i = *pos;
    if i >= len {
        return None;
    }

    let start = i;
    let mut neg = false;
    if bytes[i] == b'-' {
        neg = true;
        i += 1;
    } else if bytes[i] == b'+' {
        i += 1;
    }

    let mut mantissa: u64 = 0;
    let mut sig_digits: usize = 0;
    let mut int_digits: usize = 0;
    let mut frac_digits: usize = 0;
    let mut overflow_fast = false;

    while i < len {
        let b = bytes[i];
        if b >= b'0' && b <= b'9' {
            int_digits += 1;
            let d = (b - b'0') as u64;
            if d != 0 || sig_digits > 0 {
                sig_digits += 1;
                if sig_digits <= 15 {
                    mantissa = mantissa * 10 + d;
                } else {
                    overflow_fast = true;
                }
            }
            i += 1;
        } else {
            break;
        }
    }

    if i < len && bytes[i] == b'.' {
        i += 1;
        while i < len {
            let b = bytes[i];
            if b >= b'0' && b <= b'9' {
                frac_digits += 1;
                let d = (b - b'0') as u64;
                if d != 0 || sig_digits > 0 {
                    sig_digits += 1;
                    if sig_digits <= 15 {
                        mantissa = mantissa * 10 + d;
                    } else {
                        overflow_fast = true;
                    }
                }
                i += 1;
            } else {
                break;
            }
        }
    }

    if int_digits + frac_digits == 0 {
        return None;
    }

    // Next character (if any) must be whitespace or the next parameter letter;
    // otherwise tokens like `X1.2.3` or `X1-2` must fall back to Klipper error handling.
    if i < len && !is_ascii_ws(bytes[i]) && !is_ascii_alpha(bytes[i]) {
        return None;
    }

    *pos = i;

    if sig_digits == 0 {
        return Some(if neg { -0.0 } else { 0.0 });
    }

    if !overflow_fast && frac_digits <= 22 {
        let mut val = (mantissa as f64) / POW10[frac_digits];
        if neg {
            val = -val;
        }
        return Some(val);
    }

    // Long decimal (>15 significant digits or >22 fractional digits): use core::num::dec2flt
    // for 0-ULP IEEE-754 rounding.
    let s = unsafe { str::from_utf8_unchecked(&bytes[start..i]) };
    let val = s.parse::<f64>().ok()?;
    if !val.is_finite() {
        return None;
    }
    Some(val)
}

/// Fast-path G-code line parser.
///
/// Returns `1` if `line_ptr[..line_len]` is a clean traditional `G0`, `G1`, `G2`, or `G3`
/// command (populating `*out`), or `0` to fall back to Klipper's Python `gcode.py` parser.
#[no_mangle]
pub extern "C" fn k2fast_parse_gcode_line(
    line_ptr: *const u8,
    line_len: usize,
    out: *mut K2FastGcodeLine,
) -> i32 {
    if line_ptr.is_null() || out.is_null() {
        return 0;
    }
    let raw = unsafe { slice::from_raw_parts(line_ptr, line_len) };

    // Strip `;` comment first (comments may contain arbitrary UTF-8).
    let mut end = raw.len();
    for (idx, &b) in raw.iter().enumerate() {
        if b == b';' {
            end = idx;
            break;
        }
    }

    // Trim leading & trailing ASCII whitespace, and reject non-ASCII before `;`.
    let mut start = 0usize;
    while start < end && is_ascii_ws(raw[start]) {
        start += 1;
    }
    while end > start && is_ascii_ws(raw[end - 1]) {
        end -= 1;
    }
    if start >= end {
        return 0;
    }

    let bytes = &raw[start..end];
    for &b in bytes {
        if b >= 0x80 {
            return 0;
        }
    }

    // Strip optional trailing `*<digits>` checksum if present.
    let mut clean_len = bytes.len();
    if let Some(star_rel) = bytes.iter().rposition(|&b| b == b'*') {
        let tail = &bytes[star_rel + 1..];
        if tail.is_empty() || !tail.iter().all(|&b| b >= b'0' && b <= b'9') {
            return 0;
        }
        clean_len = star_rel;
        while clean_len > 0 && is_ascii_ws(bytes[clean_len - 1]) {
            clean_len -= 1;
        }
        if clean_len == 0 {
            return 0;
        }
    }
    let bytes = &bytes[..clean_len];

    let mut pos = 0usize;
    let len = bytes.len();

    // Optional `N<digits>` line-number prefix (`''.join(parts[:2]) == 'N'` in gcode.py).
    if to_ascii_upper(bytes[pos]) == b'N' {
        pos += 1;
        while pos < len && is_ascii_ws(bytes[pos]) {
            pos += 1;
        }
        if pos < len && (bytes[pos] == b'+' || bytes[pos] == b'-') {
            pos += 1;
        }
        let n_start = pos;
        while pos < len && bytes[pos] >= b'0' && bytes[pos] <= b'9' {
            pos += 1;
        }
        if pos == n_start {
            return 0;
        }
        while pos < len && is_ascii_ws(bytes[pos]) {
            pos += 1;
        }
        if pos >= len {
            return 0;
        }
    }

    // Must start with `G0`, `G1`, `G2`, or `G3` (exact single digit: `G01` / `G10` / `G1.1` fall back!).
    if pos + 1 >= len || to_ascii_upper(bytes[pos]) != b'G' {
        return 0;
    }
    let cmd_digit = bytes[pos + 1];
    if cmd_digit < b'0' || cmd_digit > b'3' {
        return 0;
    }
    let cmd = (cmd_digit - b'0') as u32;
    pos += 2;

    if pos < len && !is_ascii_ws(bytes[pos]) && !is_ascii_alpha(bytes[pos]) {
        return 0;
    }

    let mut vals = [0.0f64; 10];
    let mut mask = 0u32;

    while pos < len {
        while pos < len && is_ascii_ws(bytes[pos]) {
            pos += 1;
        }
        if pos >= len {
            break;
        }
        let letter = to_ascii_upper(bytes[pos]);
        let Some(pidx) = param_index(letter) else {
            return 0;
        };
        pos += 1;
        while pos < len && is_ascii_ws(bytes[pos]) {
            pos += 1;
        }
        let Some(v) = parse_gcode_decimal(bytes, &mut pos) else {
            return 0;
        };
        vals[pidx] = v;
        mask |= 1u32 << pidx;
    }

    unsafe {
        *out = K2FastGcodeLine {
            cmd,
            mask,
            x: vals[0],
            y: vals[1],
            z: vals[2],
            e: vals[3],
            f: vals[4],
            i: vals[5],
            j: vals[6],
            k: vals[7],
            r: vals[8],
            p: vals[9],
        };
    }
    1
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse(s: &str) -> Option<K2FastGcodeLine> {
        let mut out = K2FastGcodeLine::default();
        let rc = k2fast_parse_gcode_line(s.as_ptr(), s.len(), &mut out);
        if rc == 1 {
            Some(out)
        } else {
            None
        }
    }

    #[test]
    fn test_standard_and_compact_g1_lines() {
        let p = parse("  G1 X123.456 Y-78.9 Z.2 E0.04512 F18000 ; perimeter °C\r\n").unwrap();
        assert_eq!(p.cmd, K2FAST_CMD_G1);
        assert_eq!(
            p.mask,
            K2FAST_MASK_X | K2FAST_MASK_Y | K2FAST_MASK_Z | K2FAST_MASK_E | K2FAST_MASK_F
        );
        assert_eq!(p.x, 123.456);
        assert_eq!(p.y, -78.9);
        assert_eq!(p.z, 0.2);
        assert_eq!(p.e, 0.04512);
        assert_eq!(p.f, 18000.0);

        // No-space compact G-code including `X10E5` which MUST split E as extruder axis!
        let p2 = parse("N42 g0x10e-1.25f9000*71").unwrap();
        assert_eq!(p2.cmd, K2FAST_CMD_G0);
        assert_eq!(p2.mask, K2FAST_MASK_X | K2FAST_MASK_E | K2FAST_MASK_F);
        assert_eq!(p2.x, 10.0);
        assert_eq!(p2.e, -1.25);
        assert_eq!(p2.f, 9000.0);
    }

    #[test]
    fn test_arc_and_fallbacks() {
        let arc = parse("G2 X10.5 Y20.25 I-5.0 J0.0 E0.4 P2").unwrap();
        assert_eq!(arc.cmd, K2FAST_CMD_G2);
        assert_eq!(
            arc.mask,
            K2FAST_MASK_X | K2FAST_MASK_Y | K2FAST_MASK_I | K2FAST_MASK_J | K2FAST_MASK_E | K2FAST_MASK_P
        );
        assert_eq!(arc.i, -5.0);
        assert_eq!(arc.p, 2.0);

        // Must cleanly fall back (return 0) on macros, non-G0..3, G01, G1.1, bad floats, comments
        for s in [
            "",
            "   ; comment only",
            "G28 X Y",
            "G01 X10",
            "G10 P1",
            "G1.1 X10",
            "START_PRINT BED_TEMP=60",
            "NOZZLE_CLEAN",
            "G1 Xabc",
            "G1 X1.2.3",
            "G1 X Y10",
            "G1 XY10",
            "G1 X10 S255",
            "G1 X10 G91",
        ] {
            assert!(parse(s).is_none(), "expected fallback for {s:?}");
        }
    }

    #[test]
    fn test_long_precision_floats_match_std() {
        let p = parse("G1 X0.1234567890123456789 Y-9876543210.123456789").unwrap();
        assert_eq!(p.x, "0.1234567890123456789".parse::<f64>().unwrap());
        assert_eq!(p.y, "-9876543210.123456789".parse::<f64>().unwrap());
    }
}
