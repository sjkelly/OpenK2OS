//! Klipper MCU wire protocol, VLQ integer/buffer codec, JSON data dictionary
//! compiler, enumeration expander, msgblock framing, and configuration CRC32
//! (`klippy/msgproto.py` pure-Rust port).

use std::collections::BTreeMap;
use std::fmt;
use std::io::Read;

use flate2::read::ZlibDecoder;
use flate2::Crc;
use rustc_hash::FxHashMap;
use serde_json::Value;

pub const MESSAGE_MIN: usize = k2chelper::MESSAGE_MIN;
pub const MESSAGE_MAX: usize = k2chelper::MESSAGE_MAX;
pub const MESSAGE_PAYLOAD_MAX: usize = k2chelper::MESSAGE_PAYLOAD_MAX;
pub const MESSAGE_HEADER_SIZE: usize = k2chelper::MESSAGE_HEADER_SIZE;
pub const MESSAGE_TRAILER_SIZE: usize = k2chelper::MESSAGE_TRAILER_SIZE;
pub const MESSAGE_POS_LEN: usize = k2chelper::MESSAGE_POS_LEN;
pub const MESSAGE_POS_SEQ: usize = k2chelper::MESSAGE_POS_SEQ;
pub const MESSAGE_TRAILER_CRC: usize = k2chelper::MESSAGE_TRAILER_CRC;
pub const MESSAGE_TRAILER_SYNC: usize = k2chelper::MESSAGE_TRAILER_SYNC;
pub const MESSAGE_SEQ_MASK: u8 = k2chelper::MESSAGE_SEQ_MASK;
pub const MESSAGE_DEST: u8 = k2chelper::MESSAGE_DEST;
pub const MESSAGE_SYNC: u8 = k2chelper::MESSAGE_SYNC;

pub const DEFAULT_IDENTIFY_RESPONSE_FORMAT: &str = "identify_response offset=%u data=%.*s";
pub const DEFAULT_IDENTIFY_FORMAT: &str = "identify offset=%u count=%c";

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MsgProtoError {
    ZlibDecompress(String),
    JsonParse(String),
    InvalidDictionary(String),
    InvalidFormat(String),
    UnknownCommand(String),
    FormatMismatch { expected: String, actual: String },
    MissingParam { command: String, param: String },
    InvalidParam { command: String, param: String, detail: String },
    UnknownEnumeration { enum_name: String, value: String },
    TruncatedMessage,
    PayloadTooLarge(usize),
}

impl fmt::Display for MsgProtoError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ZlibDecompress(e) => write!(f, "zlib decompress error: {e}"),
            Self::JsonParse(e) => write!(f, "JSON dictionary parse error: {e}"),
            Self::InvalidDictionary(e) => write!(f, "invalid MCU dictionary: {e}"),
            Self::InvalidFormat(e) => write!(f, "invalid message format: {e}"),
            Self::UnknownCommand(c) => write!(f, "Unknown command: {c}"),
            Self::FormatMismatch { expected, actual } => {
                write!(f, "Command format mismatch: {actual} vs {expected}")
            }
            Self::MissingParam { command, param } => {
                write!(f, "Missing parameter '{param}' for command '{command}'")
            }
            Self::InvalidParam {
                command,
                param,
                detail,
            } => write!(
                f,
                "Unable to parse parameter '{param}' in '{command}': {detail}"
            ),
            Self::UnknownEnumeration { enum_name, value } => {
                write!(f, "Unknown value '{value}' in enumeration '{enum_name}'")
            }
            Self::TruncatedMessage => write!(f, "Truncated wire message"),
            Self::PayloadTooLarge(n) => {
                write!(
                    f,
                    "Encoded command payload length {n} exceeds max {MESSAGE_PAYLOAD_MAX}"
                )
            }
        }
    }
}

impl std::error::Error for MsgProtoError {}

/// Compute Klipper's CRC16-CCITT checksum over `buf`.
#[inline]
pub fn crc16_ccitt(buf: &[u8]) -> u16 {
    k2chelper::msgblock_crc16_ccitt_slice(buf)
}

/// Frame a raw command payload into a Klipper wire msgblock:
/// `[len, MESSAGE_DEST | (seq & 0x0f), payload..., crc_hi, crc_lo, 0x7e]`.
pub fn encode_msgblock(seq: u8, payload: &[u8]) -> Result<Vec<u8>, MsgProtoError> {
    if payload.len() > MESSAGE_PAYLOAD_MAX {
        return Err(MsgProtoError::PayloadTooLarge(payload.len()));
    }
    let msglen = MESSAGE_MIN + payload.len();
    let mut out = Vec::with_capacity(msglen);
    out.push(msglen as u8);
    out.push((seq & MESSAGE_SEQ_MASK) | MESSAGE_DEST);
    out.extend_from_slice(payload);
    let crc = crc16_ccitt(&out);
    out.push((crc >> 8) as u8);
    out.push((crc & 0xff) as u8);
    out.push(MESSAGE_SYNC);
    Ok(out)
}

/// Validate leading msgblock framing in `buf`.
/// Returns `> 0` (frame length), `0` (need more bytes), or `< 0` (negated skip count).
#[inline]
pub fn check_msgblock(need_sync: &mut u8, buf: &[u8]) -> i32 {
    k2chelper::msgblock_check_slice(need_sync, buf)
}

/// Compute exact Klipper `finalize_config` CRC32 (`zlib.crc32('\n'.join(cmds).encode()) & 0xffffffff`).
///
/// Note: `config_cmds` starts with `"allocate_oids count=<N>"` followed by all
/// pin-resolved configuration commands, and MUST NOT include `"finalize_config crc=..."`.
pub fn compute_config_crc<S: AsRef<str>>(config_cmds: &[S]) -> u32 {
    let mut crc = Crc::new();
    for (idx, cmd) in config_cmds.iter().enumerate() {
        if idx > 0 {
            crc.update(b"\n");
        }
        crc.update(cmd.as_ref().as_bytes());
    }
    crc.sum()
}

/// Encode a 32-bit signed or unsigned integer using Klipper's signed VLQ format
/// (`msgproto.py:PT_uint32.encode`).
#[inline]
pub fn encode_vlq(out: &mut Vec<u8>, v: i64) {
    if !(-0x400_0000..0xc00_0000).contains(&v) {
        out.push((((v >> 28) & 0x7f) as u8) | 0x80);
    }
    if !(-0x8_0000..0x18_0000).contains(&v) {
        out.push((((v >> 21) & 0x7f) as u8) | 0x80);
    }
    if !(-0x1000..0x3000).contains(&v) {
        out.push((((v >> 14) & 0x7f) as u8) | 0x80);
    }
    if !(-0x20..0x60).contains(&v) {
        out.push((((v >> 7) & 0x7f) as u8) | 0x80);
    }
    out.push((v & 0x7f) as u8);
}

/// Decode a Klipper signed VLQ integer from `s` starting at `*pos`
/// (`msgproto.py:PT_uint32.parse`).
#[inline]
pub fn parse_vlq(s: &[u8], pos: &mut usize, signed: bool) -> Result<i64, MsgProtoError> {
    if *pos >= s.len() {
        return Err(MsgProtoError::TruncatedMessage);
    }
    let mut c = s[*pos];
    *pos += 1;
    let mut v: i64 = (c & 0x7f) as i64;
    if (c & 0x60) == 0x60 {
        v |= -0x20;
    }
    while (c & 0x80) != 0 {
        if *pos >= s.len() {
            return Err(MsgProtoError::TruncatedMessage);
        }
        c = s[*pos];
        *pos += 1;
        v = (v << 7) | ((c & 0x7f) as i64);
    }
    if signed {
        Ok((v as i32) as i64)
    } else {
        Ok((v as u32) as i64)
    }
}

/// Encode a length-prefixed byte buffer (`%s`, `%.*s`, `%*s`).
#[inline]
pub fn encode_buffer(out: &mut Vec<u8>, data: &[u8]) -> Result<(), MsgProtoError> {
    if data.len() > 255 {
        return Err(MsgProtoError::PayloadTooLarge(data.len()));
    }
    out.push(data.len() as u8);
    out.extend_from_slice(data);
    Ok(())
}

/// Decode a length-prefixed byte buffer (`%s`, `%.*s`, `%*s`).
#[inline]
pub fn parse_buffer(s: &[u8], pos: &mut usize) -> Result<Vec<u8>, MsgProtoError> {
    if *pos >= s.len() {
        return Err(MsgProtoError::TruncatedMessage);
    }
    let len = s[*pos] as usize;
    *pos += 1;
    if *pos + len > s.len() {
        return Err(MsgProtoError::TruncatedMessage);
    }
    let out = s[*pos..*pos + len].to_vec();
    *pos += len;
    Ok(out)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BaseParamType {
    Uint32,        // %u
    Int32,         // %i
    Uint16,        // %hu
    Int16,         // %hi
    Byte,          // %c
    String,        // %s
    ProgmemBuffer, // %.*s
    Buffer,        // %*s
}

impl BaseParamType {
    pub fn from_spec(spec: &str) -> Option<Self> {
        match spec {
            "%u" => Some(Self::Uint32),
            "%i" => Some(Self::Int32),
            "%hu" => Some(Self::Uint16),
            "%hi" => Some(Self::Int16),
            "%c" => Some(Self::Byte),
            "%s" => Some(Self::String),
            "%.*s" => Some(Self::ProgmemBuffer),
            "%*s" => Some(Self::Buffer),
            _ => None,
        }
    }

    #[inline]
    pub fn is_int(self) -> bool {
        matches!(
            self,
            Self::Uint32 | Self::Int32 | Self::Uint16 | Self::Int16 | Self::Byte
        )
    }

    #[inline]
    pub fn is_signed(self) -> bool {
        // Klipper `%c` (`PT_byte`) carries both `0..=255` (encoded positive in VLQ) and
        // signed negative values such as `pull_up=-1` (`~pin` pulldown).
        matches!(self, Self::Int32 | Self::Int16 | Self::Byte)
    }

    #[inline]
    pub fn is_dynamic_string(self) -> bool {
        !self.is_int()
    }

    #[inline]
    pub fn max_length(self) -> usize {
        match self {
            Self::Uint32 | Self::Int32 => 5,
            Self::Uint16 | Self::Int16 => 3,
            Self::Byte => 2,
            Self::String | Self::ProgmemBuffer | Self::Buffer => 64,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EnumerationType {
    pub base: BaseParamType,
    pub enum_name: String,
    pub sym_to_val: FxHashMap<String, i64>,
    pub val_to_sym: FxHashMap<i64, String>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ParamType {
    Base(BaseParamType),
    Enum(EnumerationType),
}

impl ParamType {
    #[inline]
    pub fn is_int(&self) -> bool {
        match self {
            Self::Base(b) => b.is_int(),
            Self::Enum(_) => false,
        }
    }

    #[inline]
    pub fn is_dynamic_string(&self) -> bool {
        match self {
            Self::Base(b) => b.is_dynamic_string(),
            Self::Enum(_) => false,
        }
    }

    #[inline]
    pub fn max_length(&self) -> usize {
        match self {
            Self::Base(b) => b.max_length(),
            Self::Enum(e) => e.base.max_length(),
        }
    }

    pub fn encode(&self, out: &mut Vec<u8>, val: &ParamValue) -> Result<(), MsgProtoError> {
        match self {
            Self::Base(b) if b.is_int() => match val {
                ParamValue::Int(v) => {
                    encode_vlq(out, *v);
                    Ok(())
                }
                ParamValue::Str(s) => {
                    let parsed = parse_int_literal(s).ok_or_else(|| MsgProtoError::InvalidParam {
                        command: String::new(),
                        param: String::new(),
                        detail: format!("expected integer, got '{s}'"),
                    })?;
                    encode_vlq(out, parsed);
                    Ok(())
                }
                ParamValue::Bytes(_) => Err(MsgProtoError::InvalidParam {
                    command: String::new(),
                    param: String::new(),
                    detail: "expected integer, got bytes".to_string(),
                }),
            },
            Self::Base(_) => match val {
                ParamValue::Bytes(b) => encode_buffer(out, b),
                ParamValue::Str(s) => encode_buffer(out, s.as_bytes()),
                ParamValue::Int(_) => Err(MsgProtoError::InvalidParam {
                    command: String::new(),
                    param: String::new(),
                    detail: "expected byte buffer, got integer".to_string(),
                }),
            },
            Self::Enum(e) => match val {
                ParamValue::Str(sym) => {
                    let tv = e.sym_to_val.get(sym).copied().ok_or_else(|| {
                        MsgProtoError::UnknownEnumeration {
                            enum_name: e.enum_name.clone(),
                            value: sym.clone(),
                        }
                    })?;
                    encode_vlq(out, tv);
                    Ok(())
                }
                ParamValue::Int(v) => {
                    encode_vlq(out, *v);
                    Ok(())
                }
                ParamValue::Bytes(_) => Err(MsgProtoError::UnknownEnumeration {
                    enum_name: e.enum_name.clone(),
                    value: "<bytes>".to_string(),
                }),
            },
        }
    }

    pub fn parse(&self, s: &[u8], pos: &mut usize) -> Result<ParamValue, MsgProtoError> {
        match self {
            Self::Base(b) if b.is_int() => Ok(ParamValue::Int(parse_vlq(s, pos, b.is_signed())?)),
            Self::Base(_) => Ok(ParamValue::Bytes(parse_buffer(s, pos)?)),
            Self::Enum(e) => {
                let raw = parse_vlq(s, pos, e.base.is_signed())?;
                if let Some(sym) = e.val_to_sym.get(&raw) {
                    Ok(ParamValue::Str(sym.clone()))
                } else {
                    Ok(ParamValue::Str(format!("?{raw}")))
                }
            }
        }
    }
}

/// Decoded or to-be-encoded wire parameter value.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ParamValue {
    Int(i64),
    Str(String),
    Bytes(Vec<u8>),
}

impl ParamValue {
    #[inline]
    pub fn as_i64(&self) -> Option<i64> {
        match self {
            Self::Int(v) => Some(*v),
            Self::Str(s) => parse_int_literal(s),
            Self::Bytes(_) => None,
        }
    }

    #[inline]
    pub fn as_u32(&self) -> Option<u32> {
        self.as_i64().map(|v| v as u32)
    }

    #[inline]
    pub fn as_i32(&self) -> Option<i32> {
        self.as_i64().map(|v| v as i32)
    }

    #[inline]
    pub fn as_str(&self) -> Option<&str> {
        match self {
            Self::Str(s) => Some(s.as_str()),
            _ => None,
        }
    }

    #[inline]
    pub fn as_bytes(&self) -> Option<&[u8]> {
        match self {
            Self::Bytes(b) => Some(b.as_slice()),
            Self::Str(s) => Some(s.as_bytes()),
            Self::Int(_) => None,
        }
    }
}

impl From<i64> for ParamValue {
    fn from(v: i64) -> Self {
        Self::Int(v)
    }
}

impl From<u32> for ParamValue {
    fn from(v: u32) -> Self {
        Self::Int(v as i64)
    }
}

impl From<i32> for ParamValue {
    fn from(v: i32) -> Self {
        Self::Int(v as i64)
    }
}

impl From<usize> for ParamValue {
    fn from(v: usize) -> Self {
        Self::Int(v as i64)
    }
}

impl From<&str> for ParamValue {
    fn from(s: &str) -> Self {
        Self::Str(s.to_string())
    }
}

impl From<String> for ParamValue {
    fn from(s: String) -> Self {
        Self::Str(s)
    }
}

impl From<Vec<u8>> for ParamValue {
    fn from(b: Vec<u8>) -> Self {
        Self::Bytes(b)
    }
}

impl From<&[u8]> for ParamValue {
    fn from(b: &[u8]) -> Self {
        Self::Bytes(b.to_vec())
    }
}

/// Parsed wire message returned by `MessageParser::parse`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ParsedMessage {
    pub name: String,
    pub msgid: i32,
    pub params: FxHashMap<String, ParamValue>,
    pub output_msg: Option<String>,
}

impl ParsedMessage {
    #[inline]
    pub fn get_i64(&self, key: &str) -> Option<i64> {
        self.params.get(key).and_then(ParamValue::as_i64)
    }

    #[inline]
    pub fn get_u32(&self, key: &str) -> Option<u32> {
        self.params.get(key).and_then(ParamValue::as_u32)
    }

    #[inline]
    pub fn get_i32(&self, key: &str) -> Option<i32> {
        self.params.get(key).and_then(ParamValue::as_i32)
    }

    #[inline]
    pub fn get_str(&self, key: &str) -> Option<&str> {
        self.params.get(key).and_then(ParamValue::as_str)
    }

    #[inline]
    pub fn get_bytes(&self, key: &str) -> Option<&[u8]> {
        self.params.get(key).and_then(ParamValue::as_bytes)
    }
}

/// Compiled Klipper command or structured response format (`MessageFormat`).
#[derive(Debug, Clone)]
pub struct MessageFormat {
    pub msgid: i32,
    pub msgid_bytes: Vec<u8>,
    pub msgformat: String,
    pub name: String,
    pub params: Vec<(String, ParamType)>,
    pub param_index: FxHashMap<String, usize>,
}

impl MessageFormat {
    pub fn compile(
        msgid: i32,
        msgformat: &str,
        enumerations: &BTreeMap<String, FxHashMap<String, i64>>,
    ) -> Result<Self, MsgProtoError> {
        let mut msgid_bytes = Vec::with_capacity(5);
        encode_vlq(&mut msgid_bytes, msgid as i64);

        let mut parts = msgformat.split_whitespace();
        let name = parts
            .next()
            .ok_or_else(|| MsgProtoError::InvalidFormat(msgformat.to_string()))?
            .to_string();

        let mut params = Vec::new();
        let mut param_index = FxHashMap::default();
        for tok in parts {
            let (pname, pspec) = tok
                .split_once('=')
                .ok_or_else(|| MsgProtoError::InvalidFormat(msgformat.to_string()))?;
            let base = BaseParamType::from_spec(pspec)
                .ok_or_else(|| MsgProtoError::InvalidFormat(msgformat.to_string()))?;

            let mut ptype = ParamType::Base(base);
            for (enum_name, enum_map) in enumerations {
                if pname == enum_name
                    || (pname.len() > enum_name.len() + 1
                        && pname.ends_with(enum_name.as_str())
                        && pname.as_bytes()[pname.len() - enum_name.len() - 1] == b'_')
                {
                    let mut val_to_sym =
                        FxHashMap::with_capacity_and_hasher(enum_map.len(), Default::default());
                    for (k, &v) in enum_map {
                        val_to_sym.insert(v, k.clone());
                    }
                    ptype = ParamType::Enum(EnumerationType {
                        base,
                        enum_name: enum_name.clone(),
                        sym_to_val: enum_map.clone(),
                        val_to_sym,
                    });
                    break;
                }
            }
            param_index.insert(pname.to_string(), params.len());
            params.push((pname.to_string(), ptype));
        }

        Ok(Self {
            msgid,
            msgid_bytes,
            msgformat: msgformat.to_string(),
            name,
            params,
            param_index,
        })
    }

    #[inline]
    pub fn command_tag(&self) -> i32 {
        self.msgid
    }

    #[inline]
    pub fn command_tag_u32(&self) -> u32 {
        self.msgid as u32
    }

    pub fn encode(&self, positional: &[ParamValue]) -> Result<Vec<u8>, MsgProtoError> {
        if positional.len() != self.params.len() {
            return Err(MsgProtoError::InvalidParam {
                command: self.name.clone(),
                param: "<positional>".to_string(),
                detail: format!(
                    "expected {} args, got {}",
                    self.params.len(),
                    positional.len()
                ),
            });
        }
        let mut out = Vec::with_capacity(self.msgid_bytes.len() + positional.len() * 4);
        out.extend_from_slice(&self.msgid_bytes);
        for ((pname, ptype), val) in self.params.iter().zip(positional.iter()) {
            ptype.encode(&mut out, val).map_err(|e| match e {
                MsgProtoError::InvalidParam { detail, .. } => MsgProtoError::InvalidParam {
                    command: self.name.clone(),
                    param: pname.clone(),
                    detail,
                },
                other => other,
            })?;
        }
        Ok(out)
    }

    pub fn encode_by_name(
        &self,
        named: &FxHashMap<String, ParamValue>,
    ) -> Result<Vec<u8>, MsgProtoError> {
        let mut out = Vec::with_capacity(self.msgid_bytes.len() + self.params.len() * 4);
        out.extend_from_slice(&self.msgid_bytes);
        for (pname, ptype) in &self.params {
            let val = named
                .get(pname)
                .ok_or_else(|| MsgProtoError::MissingParam {
                    command: self.name.clone(),
                    param: pname.clone(),
                })?;
            ptype.encode(&mut out, val).map_err(|e| match e {
                MsgProtoError::InvalidParam { detail, .. } => MsgProtoError::InvalidParam {
                    command: self.name.clone(),
                    param: pname.clone(),
                    detail,
                },
                other => other,
            })?;
        }
        Ok(out)
    }

    pub fn parse_payload(
        &self,
        payload: &[u8],
        pos: &mut usize,
    ) -> Result<FxHashMap<String, ParamValue>, MsgProtoError> {
        let mut out =
            FxHashMap::with_capacity_and_hasher(self.params.len(), Default::default());
        for (pname, ptype) in &self.params {
            let v = ptype.parse(payload, pos)?;
            out.insert(pname.clone(), v);
        }
        Ok(out)
    }

    pub fn format_params(&self, params: &FxHashMap<String, ParamValue>) -> String {
        let mut out = self.name.clone();
        for (pname, _) in &self.params {
            out.push(' ');
            out.push_str(pname);
            out.push('=');
            if let Some(v) = params.get(pname) {
                out.push_str(&format_param_value(v));
            } else {
                out.push('?');
            }
        }
        out
    }
}

/// Compiled `output()` debug format (`OutputFormat`, e.g. `"Timer too close"`, `"allocMax=%u usedMax=%u"`).
#[derive(Debug, Clone)]
pub struct OutputFormat {
    pub msgid: i32,
    pub msgid_bytes: Vec<u8>,
    pub msgformat: String,
    pub segments: Vec<String>,
    pub param_types: Vec<BaseParamType>,
}

impl OutputFormat {
    pub fn compile(msgid: i32, msgformat: &str) -> Result<Self, MsgProtoError> {
        let mut msgid_bytes = Vec::with_capacity(5);
        encode_vlq(&mut msgid_bytes, msgid as i64);

        let mut segments = Vec::new();
        let mut param_types = Vec::new();
        let mut cur_lit = String::new();
        let bytes = msgformat.as_bytes();
        let mut i = 0usize;
        while i < bytes.len() {
            if bytes[i] != b'%' {
                let ch = msgformat[i..].chars().next().unwrap();
                cur_lit.push(ch);
                i += ch.len_utf8();
                continue;
            }
            if i + 1 < bytes.len() && bytes[i + 1] == b'%' {
                cur_lit.push('%');
                i += 2;
                continue;
            }
            let mut matched: Option<(BaseParamType, usize)> = None;
            for spec_len in [4usize, 3, 2] {
                if i + spec_len <= bytes.len() {
                    if let Some(pt) = BaseParamType::from_spec(&msgformat[i..i + spec_len]) {
                        matched = Some((pt, spec_len));
                        break;
                    }
                }
            }
            let (pt, spec_len) =
                matched.ok_or_else(|| MsgProtoError::InvalidFormat(msgformat.to_string()))?;
            segments.push(std::mem::take(&mut cur_lit));
            param_types.push(pt);
            i += spec_len;
        }
        segments.push(cur_lit);

        Ok(Self {
            msgid,
            msgid_bytes,
            msgformat: msgformat.to_string(),
            segments,
            param_types,
        })
    }

    pub fn parse_payload(
        &self,
        payload: &[u8],
        pos: &mut usize,
    ) -> Result<String, MsgProtoError> {
        let mut rendered = String::with_capacity(self.msgformat.len() + 16);
        for (idx, pt) in self.param_types.iter().enumerate() {
            rendered.push_str(&self.segments[idx]);
            if pt.is_int() {
                let v = parse_vlq(payload, pos, pt.is_signed())?;
                rendered.push_str(&v.to_string());
            } else {
                let b = parse_buffer(payload, pos)?;
                rendered.push_str(&format_bytes_repr(&b));
            }
        }
        if let Some(last) = self.segments.last() {
            rendered.push_str(last);
        }
        Ok(rendered)
    }
}

/// Fallback format for unrecognized message IDs (`UnknownFormat`).
#[derive(Debug, Clone, Default)]
pub struct UnknownFormat;

impl UnknownFormat {
    pub fn parse_raw(msgid: i32, raw: &[u8]) -> ParsedMessage {
        let mut params = FxHashMap::default();
        params.insert("#msgid".to_string(), ParamValue::Int(msgid as i64));
        params.insert("#msg".to_string(), ParamValue::Bytes(raw.to_vec()));
        ParsedMessage {
            name: "#unknown".to_string(),
            msgid,
            params,
            output_msg: None,
        }
    }
}

#[derive(Debug, Clone)]
pub enum CompiledMessage {
    Message(MessageFormat),
    Output(OutputFormat),
}

impl CompiledMessage {
    pub fn msgid(&self) -> i32 {
        match self {
            Self::Message(m) => m.msgid,
            Self::Output(o) => o.msgid,
        }
    }

    pub fn msgformat(&self) -> &str {
        match self {
            Self::Message(m) => &m.msgformat,
            Self::Output(o) => &o.msgformat,
        }
    }
}

/// Complete Klipper MCU data dictionary parser and wire codec (`MessageParser`).
#[derive(Debug, Clone)]
pub struct MessageParser {
    pub warn_prefix: String,
    pub version: String,
    pub build_versions: String,
    pub raw_identify_data: Vec<u8>,
    pub raw_json: String,
    pub config: BTreeMap<String, Value>,
    pub enumerations: BTreeMap<String, FxHashMap<String, i64>>,
    pub messages: Vec<CompiledMessage>,
    pub messages_by_id: FxHashMap<i32, CompiledMessage>,
    pub messages_by_name: FxHashMap<String, MessageFormat>,
    pub msgid_by_format: FxHashMap<String, i32>,
}

impl Default for MessageParser {
    fn default() -> Self {
        Self::new("")
    }
}

impl MessageParser {
    pub fn new(warn_prefix: &str) -> Self {
        let mut parser = Self {
            warn_prefix: warn_prefix.to_string(),
            version: String::new(),
            build_versions: String::new(),
            raw_identify_data: Vec::new(),
            raw_json: String::new(),
            config: BTreeMap::new(),
            enumerations: BTreeMap::new(),
            messages: Vec::new(),
            messages_by_id: FxHashMap::default(),
            messages_by_name: FxHashMap::default(),
            msgid_by_format: FxHashMap::default(),
        };
        let mut defaults = BTreeMap::new();
        defaults.insert(DEFAULT_IDENTIFY_RESPONSE_FORMAT.to_string(), 0i32);
        defaults.insert(DEFAULT_IDENTIFY_FORMAT.to_string(), 1i32);
        parser
            .init_messages(&defaults, &[], &[])
            .expect("default identify messages must compile");
        parser
    }

    fn init_messages(
        &mut self,
        all_formats: &BTreeMap<String, i32>,
        command_tags: &[i32],
        output_tags: &[i32],
    ) -> Result<(), MsgProtoError> {
        for (msgformat, &msgid) in all_formats {
            self.msgid_by_format.insert(msgformat.clone(), msgid);
            if !command_tags.contains(&msgid) && output_tags.contains(&msgid) {
                let out_fmt = OutputFormat::compile(msgid, msgformat)?;
                let compiled = CompiledMessage::Output(out_fmt);
                self.messages.push(compiled.clone());
                self.messages_by_id.insert(msgid, compiled);
            } else {
                let msg = MessageFormat::compile(msgid, msgformat, &self.enumerations)?;
                let compiled = CompiledMessage::Message(msg.clone());
                self.messages.push(compiled.clone());
                self.messages_by_id.insert(msgid, compiled);
                self.messages_by_name.insert(msg.name.clone(), msg);
            }
        }
        Ok(())
    }

    /// Process an MCU `identify` dictionary (either zlib-compressed bytes when `decompress == true`
    /// or raw UTF-8 JSON bytes when `decompress == false`).
    pub fn process_identify(&mut self, data: &[u8], decompress: bool) -> Result<(), MsgProtoError> {
        let json_bytes = if decompress {
            self.raw_identify_data = data.to_vec();
            let mut dec = ZlibDecoder::new(data);
            let mut out = Vec::with_capacity(data.len().saturating_mul(3));
            dec.read_to_end(&mut out)
                .map_err(|e| MsgProtoError::ZlibDecompress(e.to_string()))?;
            out
        } else {
            self.raw_identify_data = data.to_vec();
            data.to_vec()
        };

        let raw_json = String::from_utf8(json_bytes)
            .map_err(|e| MsgProtoError::JsonParse(format!("invalid UTF-8: {e}")))?;
        let root: Value =
            serde_json::from_str(&raw_json).map_err(|e| MsgProtoError::JsonParse(e.to_string()))?;
        let obj = root
            .as_object()
            .ok_or_else(|| MsgProtoError::InvalidDictionary("root must be JSON object".into()))?;

        self.raw_json = raw_json;
        self.version = obj
            .get("version")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        self.build_versions = obj
            .get("build_versions")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();

        self.config.clear();
        if let Some(cfg_obj) = obj.get("config").and_then(Value::as_object) {
            for (k, v) in cfg_obj {
                self.config.insert(k.clone(), v.clone());
            }
        }

        // Expand scalar + range `[start_val, count]` enumerations (`msgproto.py:377-395`)
        self.enumerations.clear();
        if let Some(enums_obj) = obj.get("enumerations").and_then(Value::as_object) {
            for (enum_name, enum_dict_val) in enums_obj {
                let Some(enum_dict) = enum_dict_val.as_object() else {
                    continue;
                };
                let mut expanded = FxHashMap::default();
                for (key, val) in enum_dict {
                    if let Some(iv) = val.as_i64() {
                        expanded.insert(key.clone(), iv);
                    } else if let Some(arr) = val.as_array() {
                        if arr.len() != 2 {
                            return Err(MsgProtoError::InvalidDictionary(format!(
                                "enumeration range {enum_name}.{key} must have 2 elements"
                            )));
                        }
                        let tv_start = arr[0].as_i64().ok_or_else(|| {
                            MsgProtoError::InvalidDictionary(format!(
                                "enumeration range {enum_name}.{key}[0] must be int"
                            ))
                        })?;
                        let count = arr[1].as_i64().ok_or_else(|| {
                            MsgProtoError::InvalidDictionary(format!(
                                "enumeration range {enum_name}.{key}[1] must be int"
                            ))
                        })?;
                        let (enum_root, start_idx) = split_enum_root(key)?;
                        for offset in 0..count.max(0) {
                            expanded.insert(
                                format!("{enum_root}{}", start_idx + offset),
                                tv_start + offset,
                            );
                        }
                    }
                }
                self.enumerations.insert(enum_name.clone(), expanded);
            }
        }

        let commands = extract_msg_table(obj.get("commands"), "commands")?;
        let responses = extract_msg_table(obj.get("responses"), "responses")?;
        let output = extract_msg_table(obj.get("output"), "output")?;

        let mut all_messages = BTreeMap::new();
        let mut command_tags = Vec::with_capacity(commands.len());
        let mut output_tags = Vec::with_capacity(output.len());
        for (k, v) in commands {
            command_tags.push(v);
            all_messages.insert(k, v);
        }
        for (k, v) in responses {
            all_messages.insert(k, v);
        }
        for (k, v) in output {
            output_tags.push(v);
            all_messages.insert(k, v);
        }

        self.init_messages(&all_messages, &command_tags, &output_tags)
    }

    pub fn get_raw_data_dictionary(&self) -> &[u8] {
        &self.raw_identify_data
    }

    pub fn get_version_info(&self) -> (&str, &str) {
        (&self.version, &self.build_versions)
    }

    pub fn get_constants(&self) -> &BTreeMap<String, Value> {
        &self.config
    }

    pub fn get_constant_str(&self, name: &str) -> Option<String> {
        self.config.get(name).map(|v| match v {
            Value::String(s) => s.clone(),
            Value::Number(n) => n.to_string(),
            Value::Bool(b) => b.to_string(),
            other => other.to_string(),
        })
    }

    pub fn get_constant_f64(&self, name: &str) -> Option<f64> {
        self.config.get(name).and_then(|v| match v {
            Value::Number(n) => n.as_f64(),
            Value::String(s) => s.parse::<f64>().ok(),
            _ => None,
        })
    }

    pub fn get_constant_i64(&self, name: &str) -> Option<i64> {
        self.config.get(name).and_then(|v| match v {
            Value::Number(n) => n.as_i64(),
            Value::String(s) => parse_int_literal(s),
            _ => None,
        })
    }

    pub fn get_enumerations(&self) -> &BTreeMap<String, FxHashMap<String, i64>> {
        &self.enumerations
    }

    pub fn lookup_enum_value(&self, enum_name: &str, symbol: &str) -> Option<i64> {
        self.enumerations
            .get(enum_name)
            .and_then(|m| m.get(symbol).copied())
    }

    /// Look up a command/response `MessageFormat` and verify its exact format string.
    pub fn lookup_command(&self, msgformat: &str) -> Result<&MessageFormat, MsgProtoError> {
        let trimmed = msgformat.trim();
        let msgname = trimmed
            .split_whitespace()
            .next()
            .ok_or_else(|| MsgProtoError::InvalidFormat(msgformat.to_string()))?;
        let mp = self
            .messages_by_name
            .get(msgname)
            .ok_or_else(|| MsgProtoError::UnknownCommand(msgname.to_string()))?;
        if trimmed != mp.msgformat {
            return Err(MsgProtoError::FormatMismatch {
                expected: mp.msgformat.clone(),
                actual: trimmed.to_string(),
            });
        }
        Ok(mp)
    }

    /// Look up a `MessageFormat` by its message name without enforcing full format match.
    pub fn get_message_by_name(&self, msgname: &str) -> Option<&MessageFormat> {
        self.messages_by_name.get(msgname)
    }

    /// Look up the signed wire `msgid` (`i32`) for an exact message format string.
    pub fn lookup_msgid(&self, msgformat: &str) -> Result<i32, MsgProtoError> {
        self.msgid_by_format
            .get(msgformat.trim())
            .copied()
            .ok_or_else(|| MsgProtoError::UnknownCommand(msgformat.to_string()))
    }

    /// Compile a human-readable command string (e.g. `"config_stepper oid=0 step_pin=PB8 ..."`)
    /// into its raw VLQ wire payload bytes (without msgblock header/CRC trailer).
    pub fn create_command(&self, msg: &str) -> Result<Vec<u8>, MsgProtoError> {
        let mut parts = msg.split_whitespace();
        let Some(msgname) = parts.next() else {
            return Ok(Vec::new());
        };
        let mp = self
            .messages_by_name
            .get(msgname)
            .ok_or_else(|| MsgProtoError::UnknownCommand(msgname.to_string()))?;

        let mut argparts: FxHashMap<String, ParamValue> =
            FxHashMap::with_capacity_and_hasher(mp.params.len(), Default::default());
        for tok in parts {
            let (name, val_str) =
                tok.split_once('=')
                    .ok_or_else(|| MsgProtoError::InvalidParam {
                        command: msgname.to_string(),
                        param: tok.to_string(),
                        detail: "expected key=value".to_string(),
                    })?;
            let &pidx = mp.param_index.get(name).ok_or_else(|| MsgProtoError::InvalidParam {
                command: msgname.to_string(),
                param: name.to_string(),
                detail: "unknown parameter".to_string(),
            })?;
            let (_, ref ptype) = mp.params[pidx];
            let pv = if ptype.is_dynamic_string() {
                ParamValue::Bytes(parse_hex_buffer(val_str).map_err(|detail| {
                    MsgProtoError::InvalidParam {
                        command: msgname.to_string(),
                        param: name.to_string(),
                        detail,
                    }
                })?)
            } else if ptype.is_int() {
                let iv = parse_int_literal(val_str).ok_or_else(|| MsgProtoError::InvalidParam {
                    command: msgname.to_string(),
                    param: name.to_string(),
                    detail: format!("invalid integer '{val_str}'"),
                })?;
                ParamValue::Int(iv)
            } else {
                ParamValue::Str(val_str.to_string())
            };
            argparts.insert(name.to_string(), pv);
        }

        mp.encode_by_name(&argparts)
    }

    /// Validate packet framing (`check_packet` in `msgproto.py`).
    /// Returns `> 0` (packet length), `0` (need more bytes), or `-1` (corrupt).
    pub fn check_packet(&self, s: &[u8]) -> i32 {
        if s.len() < MESSAGE_MIN {
            return 0;
        }
        let msglen = s[MESSAGE_POS_LEN] as usize;
        if !(MESSAGE_MIN..=MESSAGE_MAX).contains(&msglen) {
            return -1;
        }
        let msgseq = s[MESSAGE_POS_SEQ];
        if (msgseq & !MESSAGE_SEQ_MASK) != MESSAGE_DEST {
            return -1;
        }
        if s.len() < msglen {
            return 0;
        }
        if s[msglen - MESSAGE_TRAILER_SYNC] != MESSAGE_SYNC {
            return -1;
        }
        let msgcrc = ((s[msglen - MESSAGE_TRAILER_CRC] as u16) << 8)
            | (s[msglen - MESSAGE_TRAILER_CRC + 1] as u16);
        let crc = crc16_ccitt(&s[..msglen - MESSAGE_TRAILER_SIZE]);
        if crc != msgcrc {
            return -1;
        }
        msglen as i32
    }

    /// Parse a full wire msgblock (`[len, seq, payload..., crc_hi, crc_lo, 0x7e]`), returning the
    /// FIRST message only. If `s.len() == MESSAGE_MIN` (an empty ACK block), returns `#ack`.
    ///
    /// Use [`MessageParser::parse_messages`] when a block may pack several messages.
    pub fn parse(&self, s: &[u8]) -> Result<ParsedMessage, MsgProtoError> {
        if s.len() < MESSAGE_MIN {
            return Err(MsgProtoError::TruncatedMessage);
        }
        if s.len() == MESSAGE_MIN {
            return Ok(Self::ack_message());
        }
        let payload = &s[MESSAGE_HEADER_SIZE..s.len() - MESSAGE_TRAILER_SIZE];
        self.parse_payload(payload)
    }

    /// Parse EVERY message packed into a full wire msgblock (looping `while pos < payload.len()`),
    /// so concatenated responses (`clock`, `analog_in_state`, `trsync_state`, `stepper_position`,
    /// `buttons_state`, ...) are never dropped. An empty ACK block yields an empty `Vec`.
    ///
    /// An unknown `msgid` consumes the remainder of the block (its length cannot be known) and is
    /// returned as a trailing `#unknown` entry. A truncated trailing message returns an error only
    /// if no message could be decoded; otherwise the successfully decoded prefix is returned.
    pub fn parse_messages(&self, s: &[u8]) -> Result<Vec<ParsedMessage>, MsgProtoError> {
        if s.len() < MESSAGE_MIN {
            return Err(MsgProtoError::TruncatedMessage);
        }
        let payload = &s[MESSAGE_HEADER_SIZE..s.len() - MESSAGE_TRAILER_SIZE];
        self.parse_payload_messages(payload)
    }

    /// Unframed variant of [`MessageParser::parse_messages`].
    pub fn parse_payload_messages(
        &self,
        payload: &[u8],
    ) -> Result<Vec<ParsedMessage>, MsgProtoError> {
        let mut out = Vec::with_capacity(2);
        let mut pos = 0usize;
        while pos < payload.len() {
            match self.parse_payload_at(payload, &mut pos) {
                Ok(msg) => out.push(msg),
                Err(e) => {
                    if out.is_empty() {
                        return Err(e);
                    }
                    break;
                }
            }
        }
        Ok(out)
    }

    fn ack_message() -> ParsedMessage {
        ParsedMessage {
            name: "#ack".to_string(),
            msgid: 0,
            params: FxHashMap::default(),
            output_msg: None,
        }
    }

    /// Parse an unframed message payload (`[msgid_vlq, params...]`), returning its first message.
    pub fn parse_payload(&self, payload: &[u8]) -> Result<ParsedMessage, MsgProtoError> {
        let mut pos = 0usize;
        self.parse_payload_at(payload, &mut pos)
    }

    /// Decode one message starting at `*pos`, advancing `*pos` past it.
    fn parse_payload_at(
        &self,
        payload: &[u8],
        pos: &mut usize,
    ) -> Result<ParsedMessage, MsgProtoError> {
        let start = *pos;
        let msgid = parse_vlq(payload, pos, true)? as i32;
        match self.messages_by_id.get(&msgid) {
            Some(CompiledMessage::Message(mf)) => {
                let params = mf.parse_payload(payload, pos)?;
                Ok(ParsedMessage {
                    name: mf.name.clone(),
                    msgid,
                    params,
                    output_msg: None,
                })
            }
            Some(CompiledMessage::Output(of)) => {
                let msg = of.parse_payload(payload, pos)?;
                let mut params = FxHashMap::default();
                params.insert("#msg".to_string(), ParamValue::Str(msg.clone()));
                Ok(ParsedMessage {
                    name: "#output".to_string(),
                    msgid,
                    params,
                    output_msg: Some(msg),
                })
            }
            None => {
                *pos = payload.len();
                Ok(UnknownFormat::parse_raw(msgid, &payload[start..]))
            }
        }
    }

    /// Decode all concatenated messages inside a full wire msgblock (for diagnostics/logging).
    pub fn dump(&self, s: &[u8]) -> Vec<String> {
        if s.len() < MESSAGE_MIN {
            return vec![format!("garbage: {s:02x?}")];
        }
        let seq = s[MESSAGE_POS_SEQ] & MESSAGE_SEQ_MASK;
        let mut out = vec![format!("seq: {seq:02x}")];
        let payload = &s[MESSAGE_HEADER_SIZE..s.len() - MESSAGE_TRAILER_SIZE];
        let mut pos = 0usize;
        while pos < payload.len() {
            let start = pos;
            let Ok(msgid64) = parse_vlq(payload, &mut pos, true) else {
                out.push(format!("#truncated {:02x?}", &payload[start..]));
                break;
            };
            let msgid = msgid64 as i32;
            match self.messages_by_id.get(&msgid) {
                Some(CompiledMessage::Message(mf)) => match mf.parse_payload(payload, &mut pos) {
                    Ok(params) => out.push(mf.format_params(&params)),
                    Err(_) => {
                        out.push(format!("#corrupt({}): {:02x?}", mf.name, &payload[start..]));
                        break;
                    }
                },
                Some(CompiledMessage::Output(of)) => match of.parse_payload(payload, &mut pos) {
                    Ok(msg) => out.push(format!("#output {msg}")),
                    Err(_) => {
                        out.push(format!("#corrupt_output: {:02x?}", &payload[start..]));
                        break;
                    }
                },
                None => {
                    out.push(format!("#unknown({msgid}): {:02x?}", &payload[start..]));
                    break;
                }
            }
        }
        out
    }
}

fn extract_msg_table(
    val: Option<&Value>,
    section_name: &str,
) -> Result<BTreeMap<String, i32>, MsgProtoError> {
    let mut out = BTreeMap::new();
    let Some(v) = val else {
        return Ok(out);
    };
    let obj = v.as_object().ok_or_else(|| {
        MsgProtoError::InvalidDictionary(format!("'{section_name}' must be JSON object"))
    })?;
    for (fmt_str, id_val) in obj {
        let id = id_val.as_i64().ok_or_else(|| {
            MsgProtoError::InvalidDictionary(format!(
                "msgid for '{fmt_str}' in '{section_name}' must be integer"
            ))
        })?;
        let id32 = i32::try_from(id).map_err(|_| {
            MsgProtoError::InvalidDictionary(format!(
                "msgid {id} out of i32 range for '{fmt_str}'"
            ))
        })?;
        out.insert(fmt_str.clone(), id32);
    }
    Ok(out)
}

fn split_enum_root(key: &str) -> Result<(&str, i64), MsgProtoError> {
    let bytes = key.as_bytes();
    let mut idx = bytes.len();
    while idx > 0 && bytes[idx - 1].is_ascii_digit() {
        idx -= 1;
    }
    if idx == bytes.len() {
        return Ok((key, 0));
    }
    let start_enum = key[idx..].parse::<i64>().map_err(|e| {
        MsgProtoError::InvalidDictionary(format!("invalid enum root '{key}': {e}"))
    })?;
    Ok((&key[..idx], start_enum))
}

pub fn parse_int_literal(s: &str) -> Option<i64> {
    let s = s.trim();
    if s.is_empty() {
        return None;
    }
    let (neg, rest) = if let Some(r) = s.strip_prefix('-') {
        (true, r)
    } else if let Some(r) = s.strip_prefix('+') {
        (false, r)
    } else {
        (false, s)
    };
    let abs = if let Some(hex) = rest.strip_prefix("0x").or_else(|| rest.strip_prefix("0X")) {
        i64::from_str_radix(hex, 16).ok()?
    } else if let Some(bin) = rest.strip_prefix("0b").or_else(|| rest.strip_prefix("0B")) {
        i64::from_str_radix(bin, 2).ok()?
    } else {
        rest.parse::<i64>().ok()?
    };
    Some(if neg { -abs } else { abs })
}

fn parse_hex_buffer(s: &str) -> Result<Vec<u8>, String> {
    if s.is_empty() {
        return Ok(Vec::new());
    }
    let s = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")).unwrap_or(s);
    let mut padded = String::new();
    let hex_str = if s.len() % 2 == 1 {
        padded.push('0');
        padded.push_str(s);
        padded.as_str()
    } else {
        s
    };
    let mut out = Vec::with_capacity(hex_str.len() / 2);
    let bytes = hex_str.as_bytes();
    let mut i = 0usize;
    while i < bytes.len() {
        let hi = hex_nibble(bytes[i]).ok_or_else(|| format!("invalid hex byte in '{s}'"))?;
        let lo = hex_nibble(bytes[i + 1]).ok_or_else(|| format!("invalid hex byte in '{s}'"))?;
        out.push((hi << 4) | lo);
        i += 2;
    }
    Ok(out)
}

#[inline]
fn hex_nibble(b: u8) -> Option<u8> {
    match b {
        b'0'..=b'9' => Some(b - b'0'),
        b'a'..=b'f' => Some(b - b'a' + 10),
        b'A'..=b'F' => Some(b - b'A' + 10),
        _ => None,
    }
}

fn format_param_value(v: &ParamValue) -> String {
    match v {
        ParamValue::Int(i) => i.to_string(),
        ParamValue::Str(s) => s.clone(),
        ParamValue::Bytes(b) => format_bytes_repr(b),
    }
}

fn format_bytes_repr(b: &[u8]) -> String {
    let mut out = String::with_capacity(b.len() * 2 + 3);
    out.push_str("b'");
    for &byte in b {
        if (0x20..=0x7e).contains(&byte) && byte != b'\'' && byte != b'\\' {
            out.push(byte as char);
        } else {
            out.push_str(&format!("\\x{byte:02x}"));
        }
    }
    out.push('\'');
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use flate2::write::ZlibEncoder;
    use flate2::Compression;
    use std::io::Write;

    #[test]
    fn test_vlq_signed_and_unsigned_roundtrip() {
        let signed_cases: &[i32] = &[
            0,
            1,
            -1,
            -32,
            -33,
            95,
            96,
            -4096,
            -4097,
            12287,
            12288,
            -0x8_0000,
            0x18_0000,
            -0x400_0000,
            0xc00_0000,
            i32::MIN,
            i32::MAX,
        ];
        for &v in signed_cases {
            let mut buf = Vec::new();
            encode_vlq(&mut buf, v as i64);
            if (-32..96).contains(&v) {
                assert_eq!(buf.len(), 1, "expected 1-byte VLQ for {v}");
            }
            let mut pos = 0usize;
            let got = parse_vlq(&buf, &mut pos, true).unwrap();
            assert_eq!(pos, buf.len());
            assert_eq!(got, v as i64, "signed mismatch for {v}");
        }

        let unsigned_cases: &[u32] = &[
            0,
            95,
            96,
            4095,
            65535,
            120_000_000,
            2_071_914_123,
            0x8000_0000,
            3_500_000_000,
            u32::MAX,
        ];
        for &v in unsigned_cases {
            let mut buf = Vec::new();
            encode_vlq(&mut buf, v as i64);
            let mut pos = 0usize;
            let got = parse_vlq(&buf, &mut pos, false).unwrap();
            assert_eq!(pos, buf.len());
            assert_eq!(got, v as i64, "unsigned mismatch for {v}");
        }
    }

    #[test]
    fn test_zlib_dictionary_range_enums_negative_msgid_and_crc32() {
        let dict_json = r#"{
            "version": "1.1.0.48-k2-test",
            "build_versions": "gcc-arm-none-eabi",
            "config": {
                "CLOCK_FREQ": 120000000,
                "ADC_MAX": 4095,
                "MCU": "gd32f303xe",
                "RECEIVE_WINDOW": 192
            },
            "enumerations": {
                "pin": {
                    "ADC_TEMPERATURE": 254,
                    "PA0": [0, 16],
                    "PB0": [16, 16],
                    "PC0": [32, 16]
                }
            },
            "commands": {
                "allocate_oids count=%c": 8,
                "config_stepper oid=%c step_pin=%c dir_pin=%c invert_step=%c step_pulse_ticks=%u": 30,
                "finalize_config crc=%u": 6
            },
            "responses": {
                "analog_in_state oid=%c next_clock=%u value=%hu": -29,
                "clock clock=%u": 83
            },
            "output": {
                "Timer too close": 80,
                "allocMax=%u usedMax=%u": 85
            }
        }"#;

        let mut enc = ZlibEncoder::new(Vec::new(), Compression::default());
        enc.write_all(dict_json.as_bytes()).unwrap();
        let compressed = enc.finish().unwrap();

        let mut mp = MessageParser::new("mcu");
        mp.process_identify(&compressed, true).unwrap();
        assert_eq!(mp.get_constant_i64("CLOCK_FREQ"), Some(120_000_000));
        assert_eq!(mp.lookup_enum_value("pin", "PA0"), Some(0));
        assert_eq!(mp.lookup_enum_value("pin", "PA15"), Some(15));
        assert_eq!(mp.lookup_enum_value("pin", "PB8"), Some(24));
        assert_eq!(mp.lookup_enum_value("pin", "PC15"), Some(47));
        assert_eq!(mp.lookup_enum_value("pin", "ADC_TEMPERATURE"), Some(254));

        // Encode command with `_pin` suffix enumeration expansion
        let cmd = mp
            .create_command(
                "config_stepper oid=0 step_pin=PB8 dir_pin=PB7 invert_step=0 step_pulse_ticks=240",
            )
            .unwrap();
        let block = encode_msgblock(3, &cmd).unwrap();
        assert_eq!(mp.check_packet(&block), block.len() as i32);
        let parsed = mp.parse(&block).unwrap();
        assert_eq!(parsed.name, "config_stepper");
        assert_eq!(parsed.get_str("step_pin"), Some("PB8"));
        assert_eq!(parsed.get_str("dir_pin"), Some("PB7"));
        assert_eq!(parsed.get_u32("step_pulse_ticks"), Some(240));

        // Encode & parse negative-msgid response (-29)
        let adc_fmt = mp
            .lookup_command("analog_in_state oid=%c next_clock=%u value=%hu")
            .unwrap();
        assert_eq!(adc_fmt.msgid, -29);
        assert_eq!(adc_fmt.msgid_bytes.len(), 1);
        let adc_payload = adc_fmt
            .encode(&[2i32.into(), 123_456_789u32.into(), 2048u32.into()])
            .unwrap();
        let adc_block = encode_msgblock(5, &adc_payload).unwrap();
        let adc_parsed = mp.parse(&adc_block).unwrap();
        assert_eq!(adc_parsed.name, "analog_in_state");
        assert_eq!(adc_parsed.msgid, -29);
        assert_eq!(adc_parsed.get_u32("oid"), Some(2));
        assert_eq!(adc_parsed.get_u32("next_clock"), Some(123_456_789));
        assert_eq!(adc_parsed.get_u32("value"), Some(2048));

        // OutputFormat parsing
        let mut out_payload = Vec::new();
        encode_vlq(&mut out_payload, 85);
        encode_vlq(&mut out_payload, 1024);
        encode_vlq(&mut out_payload, 512);
        let out_block = encode_msgblock(1, &out_payload).unwrap();
        let out_parsed = mp.parse(&out_block).unwrap();
        assert_eq!(out_parsed.name, "#output");
        assert_eq!(
            out_parsed.output_msg.as_deref(),
            Some("allocMax=1024 usedMax=512")
        );

        // Exact Python `zlib.crc32(b"allocate_oids count=1\nconfig_stepper oid=0")` check:
        // zlib.crc32(b"123456789") == 0xcbf43926
        assert_eq!(compute_config_crc(&["123456789"]), 0xcbf4_3926);
        let cmds = [
            "allocate_oids count=1",
            "config_stepper oid=0 step_pin=PB8 dir_pin=PB7 invert_step=0 step_pulse_ticks=240",
        ];
        let mut manual_crc = Crc::new();
        manual_crc.update(cmds.join("\n").as_bytes());
        assert_eq!(compute_config_crc(&cmds), manual_crc.sum());
    }
}
