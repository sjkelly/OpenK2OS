/// Zero-allocation byte-slice G-code lexer & command parser.

const POW10: [f64; 16] = [
    1.0,
    1e1,
    1e2,
    1e3,
    1e4,
    1e5,
    1e6,
    1e7,
    1e8,
    1e9,
    1e10,
    1e11,
    1e12,
    1e13,
    1e14,
    1e15,
];

/// Sanitize an object identifier identically to `preprocess_cancellation._clean_id`:
/// `re.sub(r"\W+", "_", id).strip("_")`.
pub fn clean_id(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    let mut in_nonword_run = false;
    for c in raw.chars() {
        if c.is_alphanumeric() || c == '_' {
            if in_nonword_run {
                out.push('_');
                in_nonword_run = false;
            }
            out.push(c);
        } else {
            in_nonword_run = true;
        }
    }
    let trimmed = out.trim_matches('_');
    if trimmed.is_empty() {
        "object".to_string()
    } else if trimmed.len() == out.len() {
        out
    } else {
        trimmed.to_string()
    }
}

#[inline]
pub fn split_line_ending(line: &[u8]) -> (&[u8], &[u8]) {
    let len = line.len();
    if len >= 2 && line[len - 2] == b'\r' && line[len - 1] == b'\n' {
        (&line[..len - 2], b"\r\n")
    } else if len >= 1 && line[len - 1] == b'\n' {
        (&line[..len - 1], b"\n")
    } else if len >= 1 && line[len - 1] == b'\r' {
        (&line[..len - 1], b"\r")
    } else {
        (line, b"")
    }
}

#[inline]
pub fn trim_ascii_ws(mut s: &[u8]) -> &[u8] {
    while let Some(&b) = s.first() {
        if b == b' ' || b == b'\t' {
            s = &s[1..];
        } else {
            break;
        }
    }
    while let Some(&b) = s.last() {
        if b == b' ' || b == b'\t' {
            s = &s[..s.len() - 1];
        } else {
            break;
        }
    }
    s
}

/// Strip trailing `;` comment while respecting `"..."` double-quoted strings.
#[inline]
pub fn strip_inline_comment(s: &[u8]) -> &[u8] {
    let mut in_quotes = false;
    for (i, &b) in s.iter().enumerate() {
        if b == b'"' {
            in_quotes = !in_quotes;
        } else if b == b';' && !in_quotes {
            return &s[..i];
        }
    }
    s
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MoveKind {
    Linear,
    ArcCw,
    ArcCcw,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct MoveParams {
    pub x: Option<f64>,
    pub y: Option<f64>,
    pub e: Option<f64>,
    pub i: Option<f64>,
    pub j: Option<f64>,
    pub r: Option<f64>,
}

impl MoveParams {
    #[inline]
    pub fn has_xy_motion_param(&self) -> bool {
        self.x.is_some()
            || self.y.is_some()
            || self.i.is_some()
            || self.j.is_some()
            || self.r.is_some()
    }
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct M486Params {
    pub t_count: Option<i32>,
    pub s_index: Option<i32>,
    pub a_name: Option<String>,
}

#[derive(Debug, Clone, PartialEq)]
pub enum ParsedCommand {
    AlreadyProcessedDefine,
    Move(MoveKind, MoveParams),
    G90,
    G91,
    G92 {
        has_any: bool,
        x: Option<f64>,
        y: Option<f64>,
        e: Option<f64>,
    },
    M82,
    M83,
    M486(M486Params),
    Other,
}

/// Parse an ASCII float token at the start of `s`, returning `(value, bytes_consumed)`.
#[inline]
pub fn parse_float_prefix(s: &[u8]) -> Option<(f64, usize)> {
    if s.is_empty() {
        return None;
    }
    let mut idx = 0usize;
    let mut neg = false;
    if s[idx] == b'-' {
        neg = true;
        idx += 1;
    } else if s[idx] == b'+' {
        idx += 1;
    }

    let start_digits = idx;
    let mut mantissa: u64 = 0;
    let mut digits: usize = 0;
    let mut frac_digits: usize = 0;
    let mut overflow_or_exp = false;

    while idx < s.len() && s[idx].is_ascii_digit() {
        let d = (s[idx] - b'0') as u64;
        if digits < 15 {
            mantissa = mantissa * 10 + d;
        } else {
            overflow_or_exp = true;
        }
        digits += 1;
        idx += 1;
    }

    if idx < s.len() && s[idx] == b'.' {
        idx += 1;
        while idx < s.len() && s[idx].is_ascii_digit() {
            let d = (s[idx] - b'0') as u64;
            if digits < 15 {
                mantissa = mantissa * 10 + d;
                frac_digits += 1;
            } else {
                overflow_or_exp = true;
            }
            digits += 1;
            idx += 1;
        }
    }

    if digits == 0 && idx <= start_digits + 1 {
        return None;
    }

    // Check optional scientific notation `e` (or `E` with an integer exponent NOT followed
    // by `.`, since compact G-code retractions like `G1X10E-0.5` use uppercase `E` as the
    // extruder axis!). Even for `G1X10E-5`, uppercase `E` in G-code is the extruder axis
    // unless preceded by a decimal point (e.g. `1.0E-5`), so require lowercase `e` OR
    // `saw_dot` + integer exponent (not followed by `.`).
    let saw_dot = frac_digits > 0 || (idx > start_digits && s[start_digits..idx].contains(&b'.'));
    if idx < s.len()
        && (s[idx] == b'e'
            || (s[idx] == b'E'
                && saw_dot
                && idx + 1 < s.len()
                && (s[idx + 1] == b'+' || s[idx + 1] == b'-')))
    {
        let mut exp_idx = idx + 1;
        if exp_idx < s.len() && (s[exp_idx] == b'+' || s[exp_idx] == b'-') {
            exp_idx += 1;
        }
        let exp_digits_start = exp_idx;
        while exp_idx < s.len() && s[exp_idx].is_ascii_digit() {
            exp_idx += 1;
        }
        if exp_idx > exp_digits_start && !(exp_idx < s.len() && s[exp_idx] == b'.') {
            idx = exp_idx;
            overflow_or_exp = true;
        }
    }

    if overflow_or_exp || frac_digits >= POW10.len() {
        let text = std::str::from_utf8(&s[..idx]).ok()?;
        let val = text.parse::<f64>().ok()?;
        return Some((val, idx));
    }

    let mut val = (mantissa as f64) / POW10[frac_digits];
    if neg {
        val = -val;
    }
    Some((val, idx))
}

#[inline]
fn parse_i32_prefix(s: &[u8]) -> Option<(i32, usize)> {
    if s.is_empty() {
        return None;
    }
    let mut idx = 0;
    let mut neg = false;
    if s[idx] == b'-' {
        neg = true;
        idx += 1;
    } else if s[idx] == b'+' {
        idx += 1;
    }
    let start = idx;
    let mut acc: i64 = 0;
    while idx < s.len() && s[idx].is_ascii_digit() {
        acc = acc.saturating_mul(10).saturating_add((s[idx] - b'0') as i64);
        idx += 1;
    }
    if idx == start {
        return None;
    }
    let signed = if neg { -acc } else { acc };
    let clamped = signed.clamp(i32::MIN as i64, i32::MAX as i64) as i32;
    Some((clamped, idx))
}

#[inline]
fn parse_u32_prefix(s: &[u8]) -> Option<(u32, usize)> {
    let mut idx = 0;
    let mut acc: u32 = 0;
    while idx < s.len() && s[idx].is_ascii_digit() {
        acc = acc.saturating_mul(10).saturating_add((s[idx] - b'0') as u32);
        idx += 1;
    }
    if idx == 0 {
        None
    } else {
        Some((acc, idx))
    }
}

fn parse_move_params(mut rest: &[u8]) -> MoveParams {
    let mut p = MoveParams::default();
    while !rest.is_empty() {
        while let Some(&b) = rest.first() {
            if b == b' ' || b == b'\t' {
                rest = &rest[1..];
            } else {
                break;
            }
        }
        if rest.is_empty() || rest[0] == b'*' {
            break;
        }
        let axis = rest[0].to_ascii_uppercase();
        rest = &rest[1..];
        while let Some(&b) = rest.first() {
            if b == b' ' || b == b'\t' || b == b'=' {
                rest = &rest[1..];
            } else {
                break;
            }
        }
        if let Some((val, used)) = parse_float_prefix(rest) {
            rest = &rest[used..];
            match axis {
                b'X' => p.x = Some(val),
                b'Y' => p.y = Some(val),
                b'E' => p.e = Some(val),
                b'I' => p.i = Some(val),
                b'J' => p.j = Some(val),
                b'R' => p.r = Some(val),
                _ => {}
            }
        } else {
            while let Some(&b) = rest.first() {
                if b == b' ' || b == b'\t' {
                    break;
                }
                rest = &rest[1..];
            }
        }
    }
    p
}

fn parse_m486_params(mut rest: &[u8]) -> M486Params {
    let mut out = M486Params::default();
    while !rest.is_empty() {
        while let Some(&b) = rest.first() {
            if b == b' ' || b == b'\t' {
                rest = &rest[1..];
            } else {
                break;
            }
        }
        if rest.is_empty() || rest[0] == b'*' {
            break;
        }
        let key = rest[0].to_ascii_uppercase();
        rest = &rest[1..];
        match key {
            b'T' => {
                if rest.first() == Some(&b'=') {
                    rest = &rest[1..];
                }
                if let Some((v, used)) = parse_i32_prefix(rest) {
                    out.t_count = Some(v);
                    rest = &rest[used..];
                }
            }
            b'S' => {
                if rest.first() == Some(&b'=') {
                    rest = &rest[1..];
                }
                if let Some((v, used)) = parse_i32_prefix(rest) {
                    out.s_index = Some(v);
                    rest = &rest[used..];
                }
            }
            b'A' => {
                while let Some(&b) = rest.first() {
                    if b == b' ' || b == b'\t' || b == b'=' {
                        rest = &rest[1..];
                    } else {
                        break;
                    }
                }
                if rest.first() == Some(&b'"') {
                    rest = &rest[1..];
                    if let Some(end_q) = rest.iter().position(|&b| b == b'"') {
                        let raw = String::from_utf8_lossy(&rest[..end_q]).trim().to_string();
                        if !raw.is_empty() {
                            out.a_name = Some(raw);
                        }
                        rest = &rest[end_q + 1..];
                    } else {
                        let raw = String::from_utf8_lossy(rest).trim().to_string();
                        if !raw.is_empty() {
                            out.a_name = Some(raw);
                        }
                        break;
                    }
                } else {
                    let mut raw_bytes = trim_ascii_ws(rest);
                    if let Some(star) = raw_bytes.iter().rposition(|&b| b == b'*') {
                        let after = trim_ascii_ws(&raw_bytes[star + 1..]);
                        if !after.is_empty() && after.iter().all(|b| b.is_ascii_digit()) {
                            raw_bytes = trim_ascii_ws(&raw_bytes[..star]);
                        }
                    }
                    if !raw_bytes.is_empty() {
                        out.a_name = Some(String::from_utf8_lossy(raw_bytes).into_owned());
                    }
                    break;
                }
            }
            _ => {
                while let Some(&b) = rest.first() {
                    if b == b' ' || b == b'\t' {
                        break;
                    }
                    rest = &rest[1..];
                }
            }
        }
    }
    out
}

/// Parse a non-empty, non-comment G-code line (without trailing `\r`/`\n`).
pub fn parse_non_comment_gcode(raw_no_nl: &[u8]) -> ParsedCommand {
    let mut s = trim_ascii_ws(strip_inline_comment(raw_no_nl));
    if s.is_empty() {
        return ParsedCommand::Other;
    }

    // Optional `N<line_no>` prefix
    if (s[0] == b'N' || s[0] == b'n') && s.len() > 1 && s[1].is_ascii_digit() {
        if let Some((_, used)) = parse_u32_prefix(&s[1..]) {
            s = trim_ascii_ws(&s[1 + used..]);
            if s.is_empty() {
                return ParsedCommand::Other;
            }
        }
    }

    match s[0].to_ascii_uppercase() {
        b'E' | b'D' => {
            let cmd_end = s
                .iter()
                .position(|&b| b == b' ' || b == b'\t')
                .unwrap_or(s.len());
            let cmd = &s[..cmd_end];
            if cmd.eq_ignore_ascii_case(b"EXCLUDE_OBJECT_DEFINE")
                || cmd.eq_ignore_ascii_case(b"DEFINE_OBJECT")
            {
                return ParsedCommand::AlreadyProcessedDefine;
            }
            ParsedCommand::Other
        }
        b'G' => {
            let Some((code, used)) = parse_u32_prefix(&s[1..]) else {
                return ParsedCommand::Other;
            };
            let rest = &s[1 + used..];
            // Ensure `G1` is not e.g. `G1_MACRO`
            if let Some(&next_b) = rest.first() {
                if next_b == b'_' || next_b.is_ascii_digit() {
                    return ParsedCommand::Other;
                }
            }
            match code {
                0 | 1 => ParsedCommand::Move(MoveKind::Linear, parse_move_params(rest)),
                2 => ParsedCommand::Move(MoveKind::ArcCw, parse_move_params(rest)),
                3 => ParsedCommand::Move(MoveKind::ArcCcw, parse_move_params(rest)),
                90 if rest.is_empty() || matches!(rest[0], b' ' | b'\t' | b'*') => {
                    ParsedCommand::G90
                }
                91 if rest.is_empty() || matches!(rest[0], b' ' | b'\t' | b'*') => {
                    ParsedCommand::G91
                }
                92 => {
                    let mp = parse_move_params(rest);
                    let trimmed_rest = trim_ascii_ws(rest);
                    let has_any = !trimmed_rest.is_empty() && trimmed_rest[0] != b'*';
                    ParsedCommand::G92 {
                        has_any,
                        x: mp.x,
                        y: mp.y,
                        e: mp.e,
                    }
                }
                _ => ParsedCommand::Other,
            }
        }
        b'M' => {
            let Some((code, used)) = parse_u32_prefix(&s[1..]) else {
                return ParsedCommand::Other;
            };
            let rest = &s[1 + used..];
            if let Some(&next_b) = rest.first() {
                if next_b == b'_' || next_b.is_ascii_digit() {
                    return ParsedCommand::Other;
                }
            }
            match code {
                82 if rest.is_empty() || matches!(rest[0], b' ' | b'\t' | b'*') => {
                    ParsedCommand::M82
                }
                83 if rest.is_empty() || matches!(rest[0], b' ' | b'\t' | b'*') => {
                    ParsedCommand::M83
                }
                486 if rest.is_empty() || matches!(rest[0], b' ' | b'\t' | b'*') => {
                    ParsedCommand::M486(parse_m486_params(rest))
                }
                _ => ParsedCommand::Other,
            }
        }
        _ => ParsedCommand::Other,
    }
}

/// Fast check whether a line (without trailing `\r`/`\n`) is an `M486` command line.
#[inline]
pub fn is_m486_command_line(raw_no_nl: &[u8]) -> Option<M486Params> {
    let mut s = trim_ascii_ws(strip_inline_comment(raw_no_nl));
    if s.is_empty() || s[0] == b';' {
        return None;
    }
    if (s[0] == b'N' || s[0] == b'n') && s.len() > 1 && s[1].is_ascii_digit() {
        if let Some((_, used)) = parse_u32_prefix(&s[1..]) {
            s = trim_ascii_ws(&s[1 + used..]);
        }
    }
    if s.len() >= 4 && s[..4].eq_ignore_ascii_case(b"M486") {
        if s.len() == 4 || s[4] == b' ' || s[4] == b'\t' {
            return Some(parse_m486_params(&s[4..]));
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_compact_retraction_and_scientific_notation_parsing() {
        // Bug #12 regression: compact `G1X10E-0.5` and `G1X10E-5` must NOT consume `E-` as exponent on X!
        match parse_non_comment_gcode(b"G1X10E-0.5") {
            ParsedCommand::Move(MoveKind::Linear, mp) => {
                assert_eq!(mp.x, Some(10.0));
                assert_eq!(mp.e, Some(-0.5));
            }
            other => panic!("unexpected parse for G1X10E-0.5: {:?}", other),
        }
        match parse_non_comment_gcode(b"G1X10E-5") {
            ParsedCommand::Move(MoveKind::Linear, mp) => {
                assert_eq!(mp.x, Some(10.0));
                assert_eq!(mp.e, Some(-5.0));
            }
            other => panic!("unexpected parse for G1X10E-5: {:?}", other),
        }
        // True scientific notation (`1e-3` and `1.5E-3`) still parses cleanly
        match parse_non_comment_gcode(b"G1 X1e-3 Y1.5E-3 E2.5e-2") {
            ParsedCommand::Move(MoveKind::Linear, mp) => {
                assert!((mp.x.unwrap() - 0.001).abs() < 1e-12);
                assert!((mp.y.unwrap() - 0.0015).abs() < 1e-12);
                assert!((mp.e.unwrap() - 0.025).abs() < 1e-12);
            }
            other => panic!("unexpected parse for sci notation: {:?}", other),
        }
    }

    #[test]
    fn test_parameterless_commands_reject_trailing_letters_and_m486_checksum() {
        // Bug #12 regression: G90FOO / M82BAR must NOT match G90 / M82
        assert_eq!(parse_non_comment_gcode(b"G90FOO"), ParsedCommand::Other);
        assert_eq!(parse_non_comment_gcode(b"G91_CUSTOM"), ParsedCommand::Other);
        assert_eq!(parse_non_comment_gcode(b"M82BAR"), ParsedCommand::Other);
        assert_eq!(parse_non_comment_gcode(b"M83X"), ParsedCommand::Other);
        assert_eq!(parse_non_comment_gcode(b"G90"), ParsedCommand::G90);
        assert_eq!(parse_non_comment_gcode(b"G90 *12"), ParsedCommand::G90);
        assert_eq!(parse_non_comment_gcode(b"N42 G91*99"), ParsedCommand::G91);
        assert_eq!(parse_non_comment_gcode(b"M82 *7"), ParsedCommand::M82);
        assert_eq!(parse_non_comment_gcode(b"M83 ; rel"), ParsedCommand::M83);

        // Bug #12 regression: M486 unquoted A name strips trailing *checksum
        match parse_non_comment_gcode(b"N10 M486 APart_1 *42") {
            ParsedCommand::M486(p) => {
                assert_eq!(p.a_name.as_deref(), Some("Part_1"));
            }
            other => panic!("unexpected M486 parse: {:?}", other),
        }
        let m = is_m486_command_line(b"M486 A\"Part Two\" S1").unwrap();
        assert_eq!(m.a_name.as_deref(), Some("Part Two"));
        assert_eq!(m.s_index, Some(1));

        // G92 with and without axes
        assert_eq!(
            parse_non_comment_gcode(b"G92 E0"),
            ParsedCommand::G92 {
                has_any: true,
                x: None,
                y: None,
                e: Some(0.0),
            }
        );
        assert_eq!(
            parse_non_comment_gcode(b"G92 *15"),
            ParsedCommand::G92 {
                has_any: false,
                x: None,
                y: None,
                e: None,
            }
        );
        assert_eq!(
            parse_non_comment_gcode(b"EXCLUDE_OBJECT_DEFINE NAME=box"),
            ParsedCommand::AlreadyProcessedDefine
        );
    }
}
