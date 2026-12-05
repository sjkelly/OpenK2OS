//! Python-compatible number formatting and a tiny JSON writer whose output
//! matches CPython's `json.dumps(obj)` (default separators, `ensure_ascii`,
//! `NaN`/`Infinity` tokens), so k2pa is a byte-for-byte drop-in for the
//! Python scripts it replaces.

/// Python `round(x, ndigits)` for floats: correctly rounded (half-even on the
/// exact binary value), via Rust's exact decimal formatting which uses the
/// same rule.
pub fn py_round(x: f64, ndigits: usize) -> f64 {
    if !x.is_finite() {
        return x;
    }
    let s = format!("{:.*}", ndigits, x);
    s.parse::<f64>().unwrap_or(x)
}

/// Python `"%.Nf" % x`.
pub fn py_fmt_f(x: f64, prec: usize) -> String {
    if x.is_nan() {
        return "nan".to_string();
    }
    if x.is_infinite() {
        return if x > 0.0 { "inf".into() } else { "-inf".into() };
    }
    format!("{:.*}", prec, x)
}

/// Python `"%.Ne" % x`.
pub fn py_fmt_e(x: f64, prec: usize) -> String {
    if !x.is_finite() {
        return py_fmt_f(x, prec);
    }
    let s = format!("{:.*e}", prec, x);
    let (mant, exp) = s.split_once('e').unwrap_or((&s, "0"));
    let exp: i32 = exp.parse().unwrap_or(0);
    let sign = if exp < 0 { '-' } else { '+' };
    format!("{}e{}{:02}", mant, sign, exp.abs())
}

/// CPython `repr(float)` (shortest round-trip digits, 'r' format rules).
pub fn py_repr(x: f64) -> String {
    if x.is_nan() {
        return "nan".into();
    }
    if x.is_infinite() {
        return if x > 0.0 { "inf".into() } else { "-inf".into() };
    }
    if x == 0.0 {
        return if x.is_sign_negative() { "-0.0".into() } else { "0.0".into() };
    }
    // Shortest round-trip digits from Rust's `{:e}` (e.g. "-1.2345e-5")
    let s = format!("{:e}", x);
    let (neg, body) = match s.strip_prefix('-') {
        Some(rest) => (true, rest),
        None => (false, s.as_str()),
    };
    let (mant, exp) = body.split_once('e').unwrap();
    let exp: i32 = exp.parse().unwrap();
    let digits: String = mant.chars().filter(|c| *c != '.').collect();
    let ndig = digits.len() as i32;
    let decpt = exp + 1; // value = 0.DIGITS * 10^decpt
    let mut out = String::new();
    if neg {
        out.push('-');
    }
    if decpt <= -4 || decpt > 16 {
        out.push_str(&digits[..1]);
        if ndig > 1 {
            out.push('.');
            out.push_str(&digits[1..]);
        }
        let e = decpt - 1;
        out.push('e');
        out.push(if e < 0 { '-' } else { '+' });
        out.push_str(&format!("{:02}", e.abs()));
    } else if decpt <= 0 {
        out.push_str("0.");
        for _ in 0..(-decpt) {
            out.push('0');
        }
        out.push_str(&digits);
    } else if decpt >= ndig {
        out.push_str(&digits);
        for _ in 0..(decpt - ndig) {
            out.push('0');
        }
        out.push_str(".0");
    } else {
        out.push_str(&digits[..decpt as usize]);
        out.push('.');
        out.push_str(&digits[decpt as usize..]);
    }
    out
}

/// A JSON value with insertion-ordered objects.
#[derive(Debug, Clone)]
pub enum Json {
    Null,
    Bool(bool),
    Int(i64),
    Float(f64),
    Str(String),
    List(Vec<Json>),
    Obj(Vec<(String, Json)>),
}

impl Json {
    pub fn opt_f(x: Option<f64>) -> Json {
        x.map(Json::Float).unwrap_or(Json::Null)
    }
    pub fn floats(xs: &[f64]) -> Json {
        Json::List(xs.iter().map(|&x| Json::Float(x)).collect())
    }
    pub fn obj(pairs: Vec<(&str, Json)>) -> Json {
        Json::Obj(pairs.into_iter().map(|(k, v)| (k.to_string(), v)).collect())
    }
}

fn write_str(out: &mut String, s: &str) {
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            '\u{08}' => out.push_str("\\b"),
            '\u{0c}' => out.push_str("\\f"),
            c if (c as u32) < 0x20 || (c as u32) > 0x7e => {
                let mut buf = [0u16; 2];
                for unit in c.encode_utf16(&mut buf) {
                    out.push_str(&format!("\\u{:04x}", unit));
                }
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

fn write_json(out: &mut String, v: &Json) {
    match v {
        Json::Null => out.push_str("null"),
        Json::Bool(b) => out.push_str(if *b { "true" } else { "false" }),
        Json::Int(i) => out.push_str(&i.to_string()),
        Json::Float(x) => {
            if x.is_nan() {
                out.push_str("NaN");
            } else if x.is_infinite() {
                out.push_str(if *x > 0.0 { "Infinity" } else { "-Infinity" });
            } else {
                out.push_str(&py_repr(*x));
            }
        }
        Json::Str(s) => write_str(out, s),
        Json::List(items) => {
            out.push('[');
            for (i, item) in items.iter().enumerate() {
                if i > 0 {
                    out.push_str(", ");
                }
                write_json(out, item);
            }
            out.push(']');
        }
        Json::Obj(pairs) => {
            out.push('{');
            for (i, (k, item)) in pairs.iter().enumerate() {
                if i > 0 {
                    out.push_str(", ");
                }
                write_str(out, k);
                out.push_str(": ");
                write_json(out, item);
            }
            out.push('}');
        }
    }
}

/// `json.dumps(value)` as CPython prints it.
pub fn dumps(v: &Json) -> String {
    let mut out = String::new();
    write_json(&mut out, v);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn repr_matches_cpython() {
        let cases: &[(f64, &str)] = &[
            (0.04, "0.04"),
            (1e-5, "1e-05"),
            (0.0001, "0.0001"),
            (1e16, "1e+16"),
            (1234567890123456.0, "1234567890123456.0"),
            (100.0, "100.0"),
            (-2.5, "-2.5"),
            (0.1 + 0.2, "0.30000000000000004"),
            (-0.0, "-0.0"),
            (123456.789, "123456.789"),
            (1.5e-7, "1.5e-07"),
            (2.0e22, "2e+22"),
        ];
        for &(x, want) in cases {
            assert_eq!(py_repr(x), want, "repr({:?})", x);
        }
    }

    #[test]
    fn round_and_format_match_cpython() {
        assert_eq!(py_round(0.125, 2), 0.12);
        assert_eq!(py_round(2.675, 2), 2.67);
        assert_eq!(py_round(0.375, 2), 0.38);
        assert!(py_round(-0.00001, 4).is_sign_negative());
        assert_eq!(py_fmt_f(f64::NAN, 1), "nan");
        assert_eq!(py_fmt_f(0.25, 1), "0.2");
        assert_eq!(py_fmt_e(0.00012345, 1), "1.2e-04");
        assert_eq!(py_fmt_e(0.0, 1), "0.0e+00");
        assert_eq!(py_fmt_e(12345.0, 1), "1.2e+04");
    }

    #[test]
    fn dumps_matches_cpython_layout() {
        let v = Json::obj(vec![
            ("reliable", Json::Bool(false)),
            ("problems", Json::List(vec![Json::Str("a \"b\" é".into())])),
            ("x", Json::Float(f64::NAN)),
            ("n", Json::Int(-3)),
            ("z", Json::Null),
            ("l", Json::floats(&[1.0, 0.5])),
        ]);
        assert_eq!(
            dumps(&v),
            "{\"reliable\": false, \"problems\": [\"a \\\"b\\\" \\u00e9\"], \"x\": NaN, \"n\": -3, \"z\": null, \"l\": [1.0, 0.5]}"
        );
    }
}
