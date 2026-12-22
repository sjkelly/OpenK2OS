#![deny(warnings)]
//! Pure-Rust Klipper-Jinja2 template compiler, AST evaluator, and Python literal parser.
//!
//! Matches Klipper's `jinja2.Environment('{%', '%}', '{', '}')` environment:
//! - Single-brace `{ expr }` variable expressions AND standard double-brace `{{ expr }}`
//!   with optional whitespace trim (`{%-`, `-%}`, `{{-`, `-}}`).
//! - `{# ... #}` comments (with optional `{#-` / `-#}` whitespace trim).
//! - Statements: `if`/`elif`/`else`/`endif`, `for v1[, v2, ...] in expr`/`endfor`
//!   (`loop.index`, `loop.index0`, `loop.first`, `loop.last`, `loop.length`),
//!   `set var = expr`, `set a, b = expr`, `set ns.attr = expr`.
//! - Full expression grammar: literals, lists, tuples, dicts, attribute/Coord `.x/.y/.z/.e`,
//!   index & slice `[a:b:c]`, calls with `*args` & `**kwargs`, chained filters `|name(...)`,
//!   `**`, unary `+/-`, `* / // %` (including Python `%`-printf formatting), `+ -`, `~` concat,
//!   chained comparisons `== != < <= > >=`, `in`/`not in`, `is [not] <test>`, `not`, `and`, `or`,
//!   and ternary `A if COND [else B]`.

use std::cmp::Ordering;
use std::fmt;
use std::sync::{Arc, Mutex};

use rustc_hash::FxHashMap;
use serde_json::{Map as JsonMap, Number as JsonNumber, Value as JsonValue};

/// Error produced during template compilation or runtime evaluation.
#[derive(Debug, Clone, PartialEq)]
pub enum TemplateError {
    Syntax { pos: usize, message: String },
    Runtime { message: String },
    ActionRaiseError(String),
}

impl fmt::Display for TemplateError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            TemplateError::Syntax { pos, message } => {
                write!(f, "Template syntax error at byte {}: {}", pos, message)
            }
            TemplateError::Runtime { message } => write!(f, "Template runtime error: {}", message),
            TemplateError::ActionRaiseError(msg) => write!(f, "{}", msg),
        }
    }
}

impl std::error::Error for TemplateError {}

/// Dynamic runtime value for Klipper Jinja2 templates and macro variables.
#[derive(Clone)]
pub enum TemplateValue {
    Undefined,
    None,
    Bool(bool),
    Int(i64),
    Float(f64),
    Str(String),
    List(Arc<Mutex<Vec<TemplateValue>>>),
    Tuple(Vec<TemplateValue>),
    Dict(Arc<Mutex<Vec<(String, TemplateValue)>>>),
    Namespace(Arc<Mutex<Vec<(String, TemplateValue)>>>),
    /// Zero-allocation handle to the live printer object namespace; resolved lazily
    /// per-object via [`PrinterObjectResolver`] inside [`EvalContext`].
    LazyPrinter,
}

impl fmt::Debug for TemplateValue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            TemplateValue::Undefined => write!(f, "Undefined"),
            TemplateValue::None => write!(f, "None"),
            TemplateValue::Bool(b) => write!(f, "Bool({b})"),
            TemplateValue::Int(i) => write!(f, "Int({i})"),
            TemplateValue::Float(fl) => write!(f, "Float({fl})"),
            TemplateValue::Str(s) => write!(f, "Str({s:?})"),
            TemplateValue::List(l) => write!(f, "List({:?})", l.lock().unwrap()),
            TemplateValue::Tuple(t) => write!(f, "Tuple({t:?})"),
            TemplateValue::Dict(d) => write!(f, "Dict({:?})", d.lock().unwrap()),
            TemplateValue::Namespace(n) => write!(f, "Namespace({:?})", n.lock().unwrap()),
            TemplateValue::LazyPrinter => write!(f, "LazyPrinter"),
        }
    }
}

impl PartialEq for TemplateValue {
    fn eq(&self, other: &Self) -> bool {
        self.values_equal(other)
    }
}

impl TemplateValue {
    pub fn list(items: Vec<TemplateValue>) -> Self {
        TemplateValue::List(Arc::new(Mutex::new(items)))
    }

    pub fn dict(entries: Vec<(String, TemplateValue)>) -> Self {
        TemplateValue::Dict(Arc::new(Mutex::new(entries)))
    }

    pub fn namespace(entries: Vec<(String, TemplateValue)>) -> Self {
        TemplateValue::Namespace(Arc::new(Mutex::new(entries)))
    }

    pub fn is_defined(&self) -> bool {
        !matches!(self, TemplateValue::Undefined)
    }

    pub fn is_none(&self) -> bool {
        matches!(self, TemplateValue::None)
    }

    pub fn is_truthy(&self) -> bool {
        match self {
            TemplateValue::Undefined | TemplateValue::None => false,
            TemplateValue::Bool(b) => *b,
            TemplateValue::Int(i) => *i != 0,
            TemplateValue::Float(f) => *f != 0.0 && !f.is_nan(),
            TemplateValue::Str(s) => !s.is_empty(),
            TemplateValue::List(l) => !l.lock().unwrap().is_empty(),
            TemplateValue::Tuple(t) => !t.is_empty(),
            TemplateValue::Dict(d) => !d.lock().unwrap().is_empty(),
            TemplateValue::Namespace(_) | TemplateValue::LazyPrinter => true,
        }
    }

    pub fn values_equal(&self, other: &Self) -> bool {
        match (self, other) {
            (TemplateValue::Undefined, TemplateValue::Undefined) => true,
            (TemplateValue::None, TemplateValue::None) => true,
            (TemplateValue::Bool(a), TemplateValue::Bool(b)) => a == b,
            (TemplateValue::Bool(a), TemplateValue::Int(b)) => (*a as i64) == *b,
            (TemplateValue::Int(a), TemplateValue::Bool(b)) => *a == (*b as i64),
            (TemplateValue::Int(a), TemplateValue::Int(b)) => a == b,
            (TemplateValue::Int(a), TemplateValue::Float(b)) => (*a as f64) == *b,
            (TemplateValue::Float(a), TemplateValue::Int(b)) => *a == (*b as f64),
            (TemplateValue::Float(a), TemplateValue::Float(b)) => a == b,
            (TemplateValue::Str(a), TemplateValue::Str(b)) => a == b,
            (TemplateValue::Tuple(a), TemplateValue::Tuple(b)) => a == b,
            (TemplateValue::List(a), TemplateValue::List(b)) => {
                if Arc::ptr_eq(a, b) {
                    return true;
                }
                let ga = a.lock().unwrap().clone();
                let gb = b.lock().unwrap().clone();
                ga == gb
            }
            (TemplateValue::List(a), TemplateValue::Tuple(b))
            | (TemplateValue::Tuple(b), TemplateValue::List(a)) => {
                let ga = a.lock().unwrap().clone();
                ga == *b
            }
            (TemplateValue::Dict(a), TemplateValue::Dict(b)) => {
                if Arc::ptr_eq(a, b) {
                    return true;
                }
                let ga = a.lock().unwrap().clone();
                let gb = b.lock().unwrap().clone();
                if ga.len() != gb.len() {
                    return false;
                }
                ga.iter().all(|(k, v)| {
                    gb.iter()
                        .find(|(kb, _)| kb == k)
                        .is_some_and(|(_, vb)| v.values_equal(vb))
                })
            }
            (TemplateValue::LazyPrinter, TemplateValue::LazyPrinter) => true,
            _ => false,
        }
    }

    pub fn compare_ord(&self, other: &Self) -> Result<Ordering, TemplateError> {
        match (self, other) {
            (TemplateValue::Int(a), TemplateValue::Int(b)) => Ok(a.cmp(b)),
            (TemplateValue::Bool(a), TemplateValue::Int(b)) => Ok((*a as i64).cmp(b)),
            (TemplateValue::Int(a), TemplateValue::Bool(b)) => Ok(a.cmp(&(*b as i64))),
            (TemplateValue::Bool(a), TemplateValue::Bool(b)) => Ok(a.cmp(b)),
            (TemplateValue::Int(a), TemplateValue::Float(b)) => (*a as f64)
                .partial_cmp(b)
                .ok_or_else(|| TemplateError::Runtime {
                    message: "NaN comparison".to_string(),
                }),
            (TemplateValue::Float(a), TemplateValue::Int(b)) => a
                .partial_cmp(&(*b as f64))
                .ok_or_else(|| TemplateError::Runtime {
                    message: "NaN comparison".to_string(),
                }),
            (TemplateValue::Float(a), TemplateValue::Float(b)) => {
                a.partial_cmp(b).ok_or_else(|| TemplateError::Runtime {
                    message: "NaN comparison".to_string(),
                })
            }
            (TemplateValue::Str(a), TemplateValue::Str(b)) => Ok(a.cmp(b)),
            _ => Err(TemplateError::Runtime {
                message: format!(
                    "Cannot order-compare {} and {}",
                    self.type_name(),
                    other.type_name()
                ),
            }),
        }
    }

    pub fn type_name(&self) -> &'static str {
        match self {
            TemplateValue::Undefined => "undefined",
            TemplateValue::None => "NoneType",
            TemplateValue::Bool(_) => "bool",
            TemplateValue::Int(_) => "int",
            TemplateValue::Float(_) => "float",
            TemplateValue::Str(_) => "str",
            TemplateValue::List(_) => "list",
            TemplateValue::Tuple(_) => "tuple",
            TemplateValue::Dict(_) | TemplateValue::LazyPrinter => "dict",
            TemplateValue::Namespace(_) => "namespace",
        }
    }

    pub fn to_render_string(&self) -> String {
        match self {
            TemplateValue::Undefined => String::new(),
            TemplateValue::None => "None".to_string(),
            TemplateValue::Bool(true) => "True".to_string(),
            TemplateValue::Bool(false) => "False".to_string(),
            TemplateValue::Int(i) => i.to_string(),
            TemplateValue::Float(f) => format_python_float(*f),
            TemplateValue::Str(s) => s.clone(),
            TemplateValue::List(l) => {
                let items = l.lock().unwrap();
                let inner: Vec<String> = items.iter().map(|v| v.to_repr_string()).collect();
                format!("[{}]", inner.join(", "))
            }
            TemplateValue::Tuple(items) => {
                let inner: Vec<String> = items.iter().map(|v| v.to_repr_string()).collect();
                if items.len() == 1 {
                    format!("({},)", inner[0])
                } else {
                    format!("({})", inner.join(", "))
                }
            }
            TemplateValue::Dict(d) => {
                let entries = d.lock().unwrap();
                let inner: Vec<String> = entries
                    .iter()
                    .map(|(k, v)| {
                        format!(
                            "{}: {}",
                            TemplateValue::Str(k.clone()).to_repr_string(),
                            v.to_repr_string()
                        )
                    })
                    .collect();
                format!("{{{}}}", inner.join(", "))
            }
            TemplateValue::Namespace(n) => {
                let entries = n.lock().unwrap();
                let inner: Vec<String> = entries
                    .iter()
                    .map(|(k, v)| format!("{}={}", k, v.to_repr_string()))
                    .collect();
                format!("namespace({})", inner.join(", "))
            }
            TemplateValue::LazyPrinter => "{...}".to_string(),
        }
    }

    pub fn to_repr_string(&self) -> String {
        match self {
            TemplateValue::Str(s) => format!("'{}'", s.replace('\\', "\\\\").replace('\'', "\\'")),
            other => other.to_render_string(),
        }
    }

    pub fn to_f64(&self) -> Option<f64> {
        match self {
            TemplateValue::Bool(b) => Some(if *b { 1.0 } else { 0.0 }),
            TemplateValue::Int(i) => Some(*i as f64),
            TemplateValue::Float(f) => Some(*f),
            TemplateValue::Str(s) => s.trim().parse::<f64>().ok(),
            _ => None,
        }
    }

    pub fn to_i64(&self) -> Option<i64> {
        match self {
            TemplateValue::Bool(b) => Some(if *b { 1 } else { 0 }),
            TemplateValue::Int(i) => Some(*i),
            TemplateValue::Float(f) => Some(*f as i64),
            TemplateValue::Str(s) => {
                let t = s.trim();
                if let Some(hex) = t.strip_prefix("0x").or_else(|| t.strip_prefix("0X")) {
                    i64::from_str_radix(hex, 16).ok()
                } else if let Ok(i) = t.parse::<i64>() {
                    Some(i)
                } else {
                    // Notice Python `int("3.0")` raises ValueError, while Jinja2 `int("3.0")` filter
                    // falls back to float-then-int or default! Keep strict parse here and handle
                    // float fallback inside the `int` filter.
                    None
                }
            }
            _ => None,
        }
    }

    pub fn from_json(val: &JsonValue) -> Self {
        match val {
            JsonValue::Null => TemplateValue::None,
            JsonValue::Bool(b) => TemplateValue::Bool(*b),
            JsonValue::Number(n) => {
                if let Some(i) = n.as_i64() {
                    TemplateValue::Int(i)
                } else if let Some(u) = n.as_u64() {
                    if u <= i64::MAX as u64 {
                        TemplateValue::Int(u as i64)
                    } else {
                        TemplateValue::Float(u as f64)
                    }
                } else {
                    TemplateValue::Float(n.as_f64().unwrap_or(0.0))
                }
            }
            JsonValue::String(s) => TemplateValue::Str(s.clone()),
            JsonValue::Array(arr) => {
                TemplateValue::list(arr.iter().map(TemplateValue::from_json).collect())
            }
            JsonValue::Object(map) => TemplateValue::dict(
                map.iter()
                    .map(|(k, v)| (k.clone(), TemplateValue::from_json(v)))
                    .collect(),
            ),
        }
    }

    pub fn to_json(&self) -> JsonValue {
        match self {
            TemplateValue::Undefined | TemplateValue::None => JsonValue::Null,
            TemplateValue::Bool(b) => JsonValue::Bool(*b),
            TemplateValue::Int(i) => JsonValue::Number(JsonNumber::from(*i)),
            TemplateValue::Float(f) => JsonNumber::from_f64(*f)
                .map(JsonValue::Number)
                .unwrap_or(JsonValue::Null),
            TemplateValue::Str(s) => JsonValue::String(s.clone()),
            TemplateValue::List(l) => {
                let items = l.lock().unwrap();
                JsonValue::Array(items.iter().map(|v| v.to_json()).collect())
            }
            TemplateValue::Tuple(items) => {
                JsonValue::Array(items.iter().map(|v| v.to_json()).collect())
            }
            TemplateValue::Dict(d) | TemplateValue::Namespace(d) => {
                let entries = d.lock().unwrap();
                let mut map = JsonMap::new();
                for (k, v) in entries.iter() {
                    map.insert(k.clone(), v.to_json());
                }
                JsonValue::Object(map)
            }
            TemplateValue::LazyPrinter => JsonValue::Object(JsonMap::new()),
        }
    }
}

fn format_python_float(f: f64) -> String {
    if f.is_nan() {
        return "nan".to_string();
    }
    if f.is_infinite() {
        return if f.is_sign_positive() {
            "inf".to_string()
        } else {
            "-inf".to_string()
        };
    }
    if f.fract() == 0.0 && f.abs() < 1e16 {
        format!("{:.1}", f)
    } else {
        f.to_string()
    }
}

/// Callback interface for Klipper macro actions (`action_respond_info`,
/// `action_call_remote_method`, `action_emergency_stop`).
pub trait TemplateActions {
    fn respond_info(&mut self, msg: &str);
    fn call_remote_method(&mut self, method: &str, kwargs: &[(String, TemplateValue)]);
    fn emergency_stop(&mut self, msg: &str);
}

/// Default in-memory collector implementing [`TemplateActions`].
#[derive(Debug, Default, Clone)]
pub struct CollectedActions {
    pub info_messages: Vec<String>,
    pub remote_calls: Vec<(String, Vec<(String, TemplateValue)>)>,
    pub emergency_stops: Vec<String>,
}

impl TemplateActions for CollectedActions {
    fn respond_info(&mut self, msg: &str) {
        self.info_messages.push(msg.to_string());
    }

    fn call_remote_method(&mut self, method: &str, kwargs: &[(String, TemplateValue)]) {
        self.remote_calls.push((method.to_string(), kwargs.to_vec()));
    }

    fn emergency_stop(&mut self, msg: &str) {
        self.emergency_stops.push(msg.to_string());
    }
}

/// Lazy resolver backing `printer.<obj>` / `printer['<obj>']` inside macros so
/// fast macros (e.g. `M106`, `SET_PRINT_STATS_INFO`, `TIMELAPSE_TAKE_FRAME`) only
/// materialize the exact objects they touch instead of cloning `configfile` on every call.
pub trait PrinterObjectResolver {
    fn get_object(&self, name: &str) -> Option<TemplateValue>;
    fn list_object_names(&self) -> Vec<String>;
}

struct LazyPrinterState<'a> {
    resolver: &'a dyn PrinterObjectResolver,
    cache: FxHashMap<String, Option<TemplateValue>>,
    all_keys: Option<Vec<String>>,
}

/// Evaluation context supplied when rendering a [`CompiledTemplate`].
pub struct EvalContext<'a> {
    scopes: Vec<FxHashMap<String, TemplateValue>>,
    lazy_printer: Option<LazyPrinterState<'a>>,
    pub actions: &'a mut dyn TemplateActions,
}

impl<'a> EvalContext<'a> {
    pub fn new(
        printer: TemplateValue,
        params: TemplateValue,
        rawparams: impl Into<String>,
        actions: &'a mut dyn TemplateActions,
    ) -> Self {
        let mut root = FxHashMap::default();
        root.insert("printer".to_string(), printer);
        root.insert("params".to_string(), params);
        root.insert("rawparams".to_string(), TemplateValue::Str(rawparams.into()));
        Self {
            scopes: vec![root],
            lazy_printer: None,
            actions,
        }
    }

    pub fn new_lazy(
        resolver: &'a dyn PrinterObjectResolver,
        params: TemplateValue,
        rawparams: impl Into<String>,
        actions: &'a mut dyn TemplateActions,
    ) -> Self {
        let mut root = FxHashMap::default();
        root.insert("printer".to_string(), TemplateValue::LazyPrinter);
        root.insert("params".to_string(), params);
        root.insert("rawparams".to_string(), TemplateValue::Str(rawparams.into()));
        Self {
            scopes: vec![root],
            lazy_printer: Some(LazyPrinterState {
                resolver,
                cache: FxHashMap::default(),
                all_keys: None,
            }),
            actions,
        }
    }

    pub fn empty(actions: &'a mut dyn TemplateActions) -> Self {
        Self {
            scopes: vec![FxHashMap::default()],
            lazy_printer: None,
            actions,
        }
    }

    fn lookup_printer_object(&mut self, name: &str) -> TemplateValue {
        let Some(ref mut lp) = self.lazy_printer else {
            return TemplateValue::Undefined;
        };
        if let Some(cached) = lp.cache.get(name) {
            return cached.clone().unwrap_or(TemplateValue::Undefined);
        }
        let resolved = lp.resolver.get_object(name);
        let out = resolved.clone().unwrap_or(TemplateValue::Undefined);
        lp.cache.insert(name.to_string(), resolved);
        out
    }

    fn list_printer_keys(&mut self) -> Vec<String> {
        let Some(ref mut lp) = self.lazy_printer else {
            return Vec::new();
        };
        if let Some(ref keys) = lp.all_keys {
            return keys.clone();
        }
        let keys = lp.resolver.list_object_names();
        lp.all_keys = Some(keys.clone());
        keys
    }

    fn materialize_printer_entries(&mut self) -> Vec<(String, TemplateValue)> {
        let keys = self.list_printer_keys();
        let mut entries = Vec::with_capacity(keys.len());
        for k in keys {
            let v = self.lookup_printer_object(&k);
            if v.is_defined() {
                entries.push((k, v));
            }
        }
        entries
    }

    pub fn set_global(&mut self, key: impl Into<String>, value: TemplateValue) {
        self.scopes[0].insert(key.into(), value);
    }

    fn get_var(&self, name: &str) -> TemplateValue {
        for scope in self.scopes.iter().rev() {
            if let Some(val) = scope.get(name) {
                return val.clone();
            }
        }
        TemplateValue::Undefined
    }

    fn set_var(&mut self, name: String, val: TemplateValue) {
        if let Some(top) = self.scopes.last_mut() {
            top.insert(name, val);
        }
    }

    fn push_scope(&mut self) {
        self.scopes.push(FxHashMap::default());
    }

    fn pop_scope(&mut self) {
        if self.scopes.len() > 1 {
            self.scopes.pop();
        }
    }
}

/// Parse a Python literal (`variable_*` option or `SET_GCODE_VARIABLE VALUE=...`),
/// matching `ast.literal_eval`.
pub fn parse_python_literal(src: &str) -> Result<TemplateValue, TemplateError> {
    let trimmed = src.trim();
    if trimmed.is_empty() {
        return Ok(TemplateValue::Str(String::new()));
    }
    let tokens = tokenize_expr(trimmed, 0)?;
    let mut parser = ExprParser::new(&tokens, 0);
    let expr = parser.parse_tuple_or_expr()?;
    if parser.peek().is_some() {
        return Err(TemplateError::Syntax {
            pos: parser.current_pos(),
            message: "Unexpected trailing tokens in literal".to_string(),
        });
    }
    eval_literal_expr(&expr)
}

fn eval_literal_expr(expr: &Expr) -> Result<TemplateValue, TemplateError> {
    match expr {
        Expr::Const(v) => Ok(v.clone()),
        Expr::UnaryOp { op: UnaryOp::Neg, operand } => match eval_literal_expr(operand)? {
            TemplateValue::Int(i) => Ok(TemplateValue::Int(i.wrapping_neg())),
            TemplateValue::Float(f) => Ok(TemplateValue::Float(-f)),
            other => Err(TemplateError::Runtime {
                message: format!("Invalid unary '-' on literal {}", other.type_name()),
            }),
        },
        Expr::UnaryOp { op: UnaryOp::Pos, operand } => match eval_literal_expr(operand)? {
            TemplateValue::Int(i) => Ok(TemplateValue::Int(i)),
            TemplateValue::Float(f) => Ok(TemplateValue::Float(f)),
            other => Err(TemplateError::Runtime {
                message: format!("Invalid unary '+' on literal {}", other.type_name()),
            }),
        },
        Expr::List(items) => {
            let mut out = Vec::with_capacity(items.len());
            for item in items {
                out.push(eval_literal_expr(item)?);
            }
            Ok(TemplateValue::list(out))
        }
        Expr::Tuple(items) => {
            let mut out = Vec::with_capacity(items.len());
            for item in items {
                out.push(eval_literal_expr(item)?);
            }
            Ok(TemplateValue::Tuple(out))
        }
        Expr::Dict(pairs) => {
            let mut out = Vec::with_capacity(pairs.len());
            for (k_expr, v_expr) in pairs {
                let k_val = eval_literal_expr(k_expr)?;
                let key = match k_val {
                    TemplateValue::Str(s) => s,
                    other => other.to_render_string(),
                };
                out.push((key, eval_literal_expr(v_expr)?));
            }
            Ok(TemplateValue::dict(out))
        }
        _ => Err(TemplateError::Runtime {
            message: "Expression is not a constant Python literal".to_string(),
        }),
    }
}

// ============================================================================
// Template Lexer & AST
// ============================================================================

#[derive(Debug, Clone)]
enum RawChunk {
    Text(String),
    Expr { src: String, pos: usize },
    Stmt { src: String, pos: usize },
}

#[derive(Debug, Clone)]
enum Stmt {
    Text(String),
    Output(Expr),
    If {
        branches: Vec<(Expr, Vec<Stmt>)>,
        else_body: Vec<Stmt>,
    },
    For {
        targets: Vec<String>,
        iter: Expr,
        filter: Option<Expr>,
        body: Vec<Stmt>,
        else_body: Vec<Stmt>,
    },
    SetVars {
        targets: Vec<String>,
        value: Expr,
    },
    SetAttr {
        target_obj: String,
        target_attr: String,
        value: Expr,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum UnaryOp {
    Neg,
    Pos,
    Not,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BinOp {
    Add,
    Sub,
    Mul,
    Div,
    FloorDiv,
    Mod,
    Pow,
    Concat,
    And,
    Or,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CmpOp {
    Eq,
    Ne,
    Lt,
    Le,
    Gt,
    Ge,
    In,
    NotIn,
}

#[derive(Debug, Clone)]
enum Subscript {
    Index(Expr),
    Slice {
        start: Option<Box<Expr>>,
        stop: Option<Box<Expr>>,
        step: Option<Box<Expr>>,
    },
}

#[derive(Debug, Clone)]
struct CallArgs {
    positional: Vec<Expr>,
    keywords: Vec<(String, Expr)>,
}

#[derive(Debug, Clone)]
enum Expr {
    Const(TemplateValue),
    Name(String),
    List(Vec<Expr>),
    Tuple(Vec<Expr>),
    Dict(Vec<(Expr, Expr)>),
    UnaryOp {
        op: UnaryOp,
        operand: Box<Expr>,
    },
    BinOp {
        op: BinOp,
        lhs: Box<Expr>,
        rhs: Box<Expr>,
    },
    Compare {
        first: Box<Expr>,
        rest: Vec<(CmpOp, Expr)>,
    },
    Test {
        value: Box<Expr>,
        negated: bool,
        name: String,
        args: Vec<Expr>,
    },
    Cond {
        if_true: Box<Expr>,
        cond: Box<Expr>,
        if_false: Box<Expr>,
    },
    GetAttr {
        target: Box<Expr>,
        attr: String,
    },
    GetItem {
        target: Box<Expr>,
        sub: Box<Subscript>,
    },
    Call {
        callee: Box<Expr>,
        args: CallArgs,
    },
    Filter {
        value: Box<Expr>,
        name: String,
        args: CallArgs,
    },
}

/// Compiled Klipper Jinja2 template ready for repeated fast evaluation.
#[derive(Debug, Clone)]
pub struct CompiledTemplate {
    body: Vec<Stmt>,
}

impl CompiledTemplate {
    /// Lex and compile a Klipper Jinja2 template string into an executable AST.
    pub fn compile(source: &str) -> Result<Self, TemplateError> {
        let chunks = lex_template_chunks(source)?;
        let mut idx = 0usize;
        let (body, stop) = parse_stmt_block(&chunks, &mut idx, &[])?;
        if let Some((kw, pos)) = stop {
            return Err(TemplateError::Syntax {
                pos,
                message: format!("Unexpected '{{% {} %}}' without matching opener", kw),
            });
        }
        Ok(Self { body })
    }

    /// Evaluate the compiled template into a rendered string.
    pub fn render(&self, ctx: &mut EvalContext<'_>) -> Result<String, TemplateError> {
        let mut out = String::new();
        exec_stmts(&self.body, ctx, &mut out)?;
        Ok(out)
    }

    /// Evaluate the compiled template and split into trimmed non-empty G-code command lines.
    pub fn render_gcode_lines(&self, ctx: &mut EvalContext<'_>) -> Result<Vec<String>, TemplateError> {
        let rendered = self.render(ctx)?;
        Ok(rendered
            .lines()
            .map(|l| l.trim())
            .filter(|l| !l.is_empty())
            .map(|l| l.to_string())
            .collect())
    }
}

fn trim_trailing_ws(chunks: &mut [RawChunk]) {
    if let Some(RawChunk::Text(ref mut s)) = chunks.last_mut() {
        let trimmed_len = s.trim_end_matches(|c: char| c.is_ascii_whitespace()).len();
        s.truncate(trimmed_len);
    }
}

fn lex_template_chunks(src: &str) -> Result<Vec<RawChunk>, TemplateError> {
    let bytes = src.as_bytes();
    let len = bytes.len();
    let mut chunks: Vec<RawChunk> = Vec::new();
    let mut i = 0usize;
    let mut text_start = 0usize;
    let mut trim_next_leading = false;

    let push_text = |chunks: &mut Vec<RawChunk>, slice: &str, trim_lead: &mut bool| {
        if slice.is_empty() {
            return;
        }
        let s = if *trim_lead {
            *trim_lead = false;
            slice.trim_start_matches(|c: char| c.is_ascii_whitespace())
        } else {
            slice
        };
        if !s.is_empty() {
            chunks.push(RawChunk::Text(s.to_string()));
        }
    };

    while i < len {
        if bytes[i] != b'{' {
            i += 1;
            continue;
        }

        // Flush preceding literal text.
        push_text(&mut chunks, &src[text_start..i], &mut trim_next_leading);
        let tag_start = i;

        if i + 1 < len && bytes[i + 1] == b'#' {
            // Comment `{# ... #}`
            let trim_left = i + 2 < len && bytes[i + 2] == b'-';
            if trim_left {
                trim_trailing_ws(&mut chunks);
            }
            let mut j = i + 2;
            let mut closed = None;
            while j + 1 < len {
                if bytes[j] == b'#' && bytes[j + 1] == b'}' {
                    closed = Some(j);
                    break;
                }
                j += 1;
            }
            let close_pos = closed.ok_or_else(|| TemplateError::Syntax {
                pos: tag_start,
                message: "Unclosed '{#' comment tag".to_string(),
            })?;
            if close_pos > i + 2 && bytes[close_pos - 1] == b'-' {
                trim_next_leading = true;
            }
            i = close_pos + 2;
            text_start = i;
            continue;
        }

        if i + 1 < len && bytes[i + 1] == b'%' {
            // Statement `{% ... %}`
            let mut body_start = i + 2;
            if body_start < len && bytes[body_start] == b'-' {
                trim_trailing_ws(&mut chunks);
                body_start += 1;
            }
            let close_pos = scan_until_percent_brace(bytes, body_start).ok_or_else(|| {
                TemplateError::Syntax {
                    pos: tag_start,
                    message: "Unclosed '{%' statement tag".to_string(),
                }
            })?;
            let mut body_end = close_pos;
            if body_end > body_start && bytes[body_end - 1] == b'-' {
                trim_next_leading = true;
                body_end -= 1;
            }
            let stmt_src = src[body_start..body_end].trim().to_string();
            chunks.push(RawChunk::Stmt {
                src: stmt_src,
                pos: tag_start,
            });
            i = close_pos + 2;
            text_start = i;
            continue;
        }

        // Variable output `{ expr }` or `{{ expr }}` (with balanced nested braces & strings).
        let close_pos = scan_balanced_expr_brace(bytes, i + 1).ok_or_else(|| {
            TemplateError::Syntax {
                pos: tag_start,
                message: "Unclosed '{' expression tag".to_string(),
            }
        })?;
        let raw_inner = &src[i + 1..close_pos];
        let (expr_str, trim_l, trim_r) = unwrap_expr_delimiters(raw_inner);
        if trim_l {
            trim_trailing_ws(&mut chunks);
        }
        if trim_r {
            trim_next_leading = true;
        }
        chunks.push(RawChunk::Expr {
            src: expr_str.to_string(),
            pos: tag_start,
        });
        i = close_pos + 1;
        text_start = i;
    }

    push_text(&mut chunks, &src[text_start..len], &mut trim_next_leading);
    Ok(chunks)
}

fn scan_until_percent_brace(bytes: &[u8], start: usize) -> Option<usize> {
    let mut j = start;
    let mut in_single = false;
    let mut in_double = false;
    let mut escaped = false;
    while j + 1 < bytes.len() {
        let b = bytes[j];
        if escaped {
            escaped = false;
            j += 1;
            continue;
        }
        if b == b'\\' && (in_single || in_double) {
            escaped = true;
            j += 1;
            continue;
        }
        if b == b'\'' && !in_double {
            in_single = !in_single;
            j += 1;
            continue;
        }
        if b == b'"' && !in_single {
            in_double = !in_double;
            j += 1;
            continue;
        }
        if !in_single && !in_double && b == b'%' && bytes[j + 1] == b'}' {
            return Some(j);
        }
        j += 1;
    }
    None
}

fn scan_balanced_expr_brace(bytes: &[u8], start: usize) -> Option<usize> {
    let mut j = start;
    let mut depth = 1usize;
    let mut in_single = false;
    let mut in_double = false;
    let mut escaped = false;
    while j < bytes.len() {
        let b = bytes[j];
        if escaped {
            escaped = false;
            j += 1;
            continue;
        }
        if b == b'\\' && (in_single || in_double) {
            escaped = true;
            j += 1;
            continue;
        }
        if b == b'\'' && !in_double {
            in_single = !in_single;
            j += 1;
            continue;
        }
        if b == b'"' && !in_single {
            in_double = !in_double;
            j += 1;
            continue;
        }
        if !in_single && !in_double {
            if b == b'{' {
                depth += 1;
            } else if b == b'}' {
                depth -= 1;
                if depth == 0 {
                    return Some(j);
                }
            }
        }
        j += 1;
    }
    None
}

/// Distinguish double-brace `{{ expr }}` / `{{- expr -}}` from single-brace `{ expr }`
/// (including single-brace dict literals like `{ {'a': 1} }` or `{ {'a': 1}['a'] }`).
fn unwrap_expr_delimiters(raw_inner: &str) -> (&str, bool, bool) {
    let trimmed = raw_inner.trim();
    if trimmed.starts_with('{') && trimmed.ends_with('}') && trimmed.len() >= 2 {
        let bytes = trimmed.as_bytes();
        if scan_balanced_expr_brace(bytes, 1) == Some(bytes.len() - 1) {
            let candidate = &trimmed[1..trimmed.len() - 1];
            if !looks_like_dict_body(candidate) {
                let mut s = candidate;
                let mut trim_l = false;
                let mut trim_r = false;
                if let Some(rest) = s.strip_prefix('-') {
                    if rest.starts_with(|c: char| c.is_ascii_whitespace()) {
                        trim_l = true;
                        s = rest;
                    }
                }
                if let Some(rest) = s.strip_suffix('-') {
                    if rest.ends_with(|c: char| c.is_ascii_whitespace()) {
                        trim_r = true;
                        s = rest;
                    }
                }
                return (s.trim(), trim_l, trim_r);
            }
        }
    }
    (trimmed, false, false)
}

fn looks_like_dict_body(s: &str) -> bool {
    let t = s.trim();
    if t.is_empty() {
        return true;
    }
    let bytes = t.as_bytes();
    let mut depth = 0usize;
    let mut in_single = false;
    let mut in_double = false;
    let mut escaped = false;
    for &b in bytes {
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
        if !in_single && !in_double {
            match b {
                b'(' | b'[' | b'{' => depth += 1,
                b')' | b']' | b'}' => depth = depth.saturating_sub(1),
                b':' if depth == 0 => return true,
                _ => {}
            }
        }
    }
    false
}

fn parse_stmt_block<'a>(
    chunks: &'a [RawChunk],
    idx: &mut usize,
    stop_keywords: &[&str],
) -> Result<(Vec<Stmt>, Option<(String, usize)>), TemplateError> {
    let mut stmts = Vec::new();
    while *idx < chunks.len() {
        match &chunks[*idx] {
            RawChunk::Text(t) => {
                stmts.push(Stmt::Text(t.clone()));
                *idx += 1;
            }
            RawChunk::Expr { src, pos } => {
                let expr = compile_expr(src, *pos)?;
                stmts.push(Stmt::Output(expr));
                *idx += 1;
            }
            RawChunk::Stmt { src, pos } => {
                let (kw, rest) = split_first_keyword(src);
                if stop_keywords.contains(&kw) {
                    return Ok((stmts, Some((kw.to_string(), *pos))));
                }
                match kw {
                    "if" => {
                        let cond = compile_expr(rest, *pos)?;
                        *idx += 1;
                        let mut branches = Vec::new();
                        let (first_body, mut next_stop) =
                            parse_stmt_block(chunks, idx, &["elif", "else", "endif"])?;
                        branches.push((cond, first_body));

                        while let Some((ref skw, spos)) = next_stop {
                            if skw == "elif" {
                                let RawChunk::Stmt { src: elif_src, .. } = &chunks[*idx] else {
                                    unreachable!()
                                };
                                let (_, elif_rest) = split_first_keyword(elif_src);
                                let elif_cond = compile_expr(elif_rest, spos)?;
                                *idx += 1;
                                let (b_body, nstop) =
                                    parse_stmt_block(chunks, idx, &["elif", "else", "endif"])?;
                                branches.push((elif_cond, b_body));
                                next_stop = nstop;
                            } else {
                                break;
                            }
                        }

                        let mut else_body = Vec::new();
                        if let Some((ref skw, _)) = next_stop {
                            if skw == "else" {
                                *idx += 1;
                                let (eb, nstop) = parse_stmt_block(chunks, idx, &["endif"])?;
                                else_body = eb;
                                next_stop = nstop;
                            }
                        }

                        match next_stop {
                            Some((ref skw, _)) if skw == "endif" => {
                                *idx += 1;
                                stmts.push(Stmt::If {
                                    branches,
                                    else_body,
                                });
                            }
                            _ => {
                                return Err(TemplateError::Syntax {
                                    pos: *pos,
                                    message: "Unclosed '{% if %}' block (missing '{% endif %}')"
                                        .to_string(),
                                });
                            }
                        }
                    }
                    "for" => {
                        let (targets, iter, filter) = parse_for_header(rest, *pos)?;
                        *idx += 1;
                        let (body, next_stop) =
                            parse_stmt_block(chunks, idx, &["else", "endfor"])?;
                        let (else_body, final_stop) = match next_stop {
                            Some((ref skw, _)) if skw == "else" => {
                                *idx += 1;
                                parse_stmt_block(chunks, idx, &["endfor"])?
                            }
                            other => (Vec::new(), other),
                        };
                        match final_stop {
                            Some((ref skw, _)) if skw == "endfor" => {
                                *idx += 1;
                                stmts.push(Stmt::For {
                                    targets,
                                    iter,
                                    filter,
                                    body,
                                    else_body,
                                });
                            }
                            _ => {
                                return Err(TemplateError::Syntax {
                                    pos: *pos,
                                    message: "Unclosed '{% for %}' block (missing '{% endfor %}')"
                                        .to_string(),
                                });
                            }
                        }
                    }
                    "set" => {
                        let set_stmt = parse_set_stmt(rest, *pos)?;
                        *idx += 1;
                        stmts.push(set_stmt);
                    }
                    other => {
                        return Err(TemplateError::Syntax {
                            pos: *pos,
                            message: format!("Unsupported statement tag '{{% {} ... %}}'", other),
                        });
                    }
                }
            }
        }
    }
    Ok((stmts, None))
}

fn split_first_keyword(s: &str) -> (&str, &str) {
    let trimmed = s.trim();
    let end = trimmed
        .find(|c: char| !c.is_ascii_alphanumeric() && c != '_')
        .unwrap_or(trimmed.len());
    (&trimmed[..end], trimmed[end..].trim())
}

fn parse_for_header(
    rest: &str,
    pos: usize,
) -> Result<(Vec<String>, Expr, Option<Expr>), TemplateError> {
    let tokens = tokenize_expr(rest, pos)?;
    let mut p = ExprParser::new(&tokens, pos);
    let mut targets = Vec::new();
    targets.push(p.expect_ident("loop variable")?);
    while p.eat_punct(",") {
        targets.push(p.expect_ident("loop tuple variable")?);
    }
    if !p.eat_keyword("in") {
        return Err(TemplateError::Syntax {
            pos: p.current_pos(),
            message: "Expected 'in' inside '{% for %}' tag".to_string(),
        });
    }
    // Note: Inside `{% for x in SEQ if COND %}`, `if` is an optional loop filter rather than ternary!
    let iter = p.parse_or()?;
    let filter = if p.eat_keyword("if") {
        Some(p.parse_expr()?)
    } else {
        None
    };
    if p.peek().is_some() {
        return Err(TemplateError::Syntax {
            pos: p.current_pos(),
            message: "Unexpected trailing tokens in '{% for %}' tag".to_string(),
        });
    }
    Ok((targets, iter, filter))
}

fn parse_set_stmt(rest: &str, pos: usize) -> Result<Stmt, TemplateError> {
    let tokens = tokenize_expr(rest, pos)?;
    let mut p = ExprParser::new(&tokens, pos);
    let first = p.expect_ident("target variable in '{% set %}'")?;
    if p.eat_punct(".") {
        let attr = p.expect_ident("namespace attribute in '{% set %}'")?;
        if !p.eat_punct("=") {
            return Err(TemplateError::Syntax {
                pos: p.current_pos(),
                message: "Expected '=' in '{% set ns.attr = ... %}'".to_string(),
            });
        }
        let value = p.parse_tuple_or_expr()?;
        if p.peek().is_some() {
            return Err(TemplateError::Syntax {
                pos: p.current_pos(),
                message: "Unexpected trailing tokens in '{% set %}'".to_string(),
            });
        }
        return Ok(Stmt::SetAttr {
            target_obj: first,
            target_attr: attr,
            value,
        });
    }

    let mut targets = vec![first];
    while p.eat_punct(",") {
        targets.push(p.expect_ident("tuple variable in '{% set %}'")?);
    }
    if !p.eat_punct("=") {
        return Err(TemplateError::Syntax {
            pos: p.current_pos(),
            message: "Expected '=' in '{% set %}'".to_string(),
        });
    }
    let value = p.parse_tuple_or_expr()?;
    if p.peek().is_some() {
        return Err(TemplateError::Syntax {
            pos: p.current_pos(),
            message: "Unexpected trailing tokens in '{% set %}'".to_string(),
        });
    }
    Ok(Stmt::SetVars { targets, value })
}

fn compile_expr(src: &str, pos: usize) -> Result<Expr, TemplateError> {
    let tokens = tokenize_expr(src, pos)?;
    if tokens.is_empty() {
        return Err(TemplateError::Syntax {
            pos,
            message: "Empty expression tag".to_string(),
        });
    }
    let mut parser = ExprParser::new(&tokens, pos);
    let expr = parser.parse_tuple_or_expr()?;
    if parser.peek().is_some() {
        return Err(TemplateError::Syntax {
            pos: parser.current_pos(),
            message: format!("Unexpected token {:?} in expression", parser.peek()),
        });
    }
    Ok(expr)
}

// ============================================================================
// Expression Tokenizer & Recursive-Descent Parser
// ============================================================================

#[derive(Debug, Clone, PartialEq)]
enum TokKind {
    Int(i64),
    Float(f64),
    Str(String),
    Ident(String),
    Punct(&'static str),
}

#[derive(Debug, Clone)]
struct Tok {
    kind: TokKind,
    pos: usize,
}

fn tokenize_expr(src: &str, base_pos: usize) -> Result<Vec<Tok>, TemplateError> {
    let bytes = src.as_bytes();
    let len = bytes.len();
    let mut out = Vec::new();
    let mut i = 0usize;

    while i < len {
        let b = bytes[i];
        if b.is_ascii_whitespace() {
            i += 1;
            continue;
        }
        let tok_pos = base_pos + i;

        // String literal
        if b == b'\'' || b == b'"' {
            let quote = b;
            i += 1;
            let mut s = String::new();
            let mut closed = false;
            while i < len {
                let c = bytes[i];
                if c == quote {
                    i += 1;
                    closed = true;
                    break;
                }
                if c == b'\\' {
                    i += 1;
                    if i >= len {
                        break;
                    }
                    let esc = bytes[i];
                    match esc {
                        b'n' => s.push('\n'),
                        b'r' => s.push('\r'),
                        b't' => s.push('\t'),
                        b'\\' => s.push('\\'),
                        b'\'' => s.push('\''),
                        b'"' => s.push('"'),
                        b'x' if i + 2 < len => {
                            if let Ok(hex_str) = std::str::from_utf8(&bytes[i + 1..i + 3]) {
                                if let Ok(code) = u8::from_str_radix(hex_str, 16) {
                                    s.push(code as char);
                                    i += 3;
                                    continue;
                                }
                            }
                            s.push('x');
                        }
                        other => {
                            s.push('\\');
                            s.push(other as char);
                        }
                    }
                    i += 1;
                } else {
                    let ch = src[i..].chars().next().unwrap();
                    s.push(ch);
                    i += ch.len_utf8();
                }
            }
            if !closed {
                return Err(TemplateError::Syntax {
                    pos: tok_pos,
                    message: "Unterminated string literal".to_string(),
                });
            }
            out.push(Tok {
                kind: TokKind::Str(s),
                pos: tok_pos,
            });
            continue;
        }

        // Number literal (`123`, `0x1f`, `1.5`, `5.1e-6`, or leading `.5` when not postfix)
        let prev_is_value = out.last().is_some_and(|t| {
            matches!(
                t.kind,
                TokKind::Ident(_)
                    | TokKind::Int(_)
                    | TokKind::Float(_)
                    | TokKind::Str(_)
                    | TokKind::Punct(")")
                    | TokKind::Punct("]")
                    | TokKind::Punct("}")
            )
        });
        if b.is_ascii_digit()
            || (b == b'.' && !prev_is_value && i + 1 < len && bytes[i + 1].is_ascii_digit())
        {
            if b == b'0' && i + 1 < len && (bytes[i + 1] == b'x' || bytes[i + 1] == b'X') {
                let start = i + 2;
                i = start;
                while i < len && bytes[i].is_ascii_hexdigit() {
                    i += 1;
                }
                let val = i64::from_str_radix(&src[start..i], 16).map_err(|_| {
                    TemplateError::Syntax {
                        pos: tok_pos,
                        message: "Invalid hex integer literal".to_string(),
                    }
                })?;
                out.push(Tok {
                    kind: TokKind::Int(val),
                    pos: tok_pos,
                });
                continue;
            }

            let start = i;
            let mut is_float = false;
            if bytes[i] == b'.' {
                is_float = true;
                i += 1;
            }
            while i < len && (bytes[i].is_ascii_digit() || bytes[i] == b'_') {
                i += 1;
            }
            if !is_float && i < len && bytes[i] == b'.' {
                // Only treat `.` as decimal point if not followed by an identifier start (unless `e`/`E` exponent).
                let next_after_dot = bytes.get(i + 1).copied();
                if !next_after_dot.is_some_and(|c| c.is_ascii_alphabetic() || c == b'_')
                    || matches!(next_after_dot, Some(b'e' | b'E'))
                {
                    is_float = true;
                    i += 1;
                    while i < len && (bytes[i].is_ascii_digit() || bytes[i] == b'_') {
                        i += 1;
                    }
                }
            }
            if i < len && (bytes[i] == b'e' || bytes[i] == b'E') {
                is_float = true;
                i += 1;
                if i < len && (bytes[i] == b'+' || bytes[i] == b'-') {
                    i += 1;
                }
                while i < len && bytes[i].is_ascii_digit() {
                    i += 1;
                }
            }

            let num_text = src[start..i].replace('_', "");
            if is_float {
                let fv = num_text.parse::<f64>().map_err(|_| TemplateError::Syntax {
                    pos: tok_pos,
                    message: format!("Invalid float literal {:?}", num_text),
                })?;
                out.push(Tok {
                    kind: TokKind::Float(fv),
                    pos: tok_pos,
                });
            } else {
                let iv = num_text.parse::<i64>().map_err(|_| TemplateError::Syntax {
                    pos: tok_pos,
                    message: format!("Invalid integer literal {:?}", num_text),
                })?;
                out.push(Tok {
                    kind: TokKind::Int(iv),
                    pos: tok_pos,
                });
            }
            continue;
        }

        // Identifier
        if b.is_ascii_alphabetic() || b == b'_' {
            let start = i;
            i += 1;
            while i < len && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'_') {
                i += 1;
            }
            out.push(Tok {
                kind: TokKind::Ident(src[start..i].to_string()),
                pos: tok_pos,
            });
            continue;
        }

        // Multi-char operators first
        if i + 1 < len {
            let two = &bytes[i..i + 2];
            let matched = match two {
                b"==" => Some("=="),
                b"!=" => Some("!="),
                b"<=" => Some("<="),
                b">=" => Some(">="),
                b"//" => Some("//"),
                b"**" => Some("**"),
                _ => None,
            };
            if let Some(p) = matched {
                out.push(Tok {
                    kind: TokKind::Punct(p),
                    pos: tok_pos,
                });
                i += 2;
                continue;
            }
        }

        let single = match b {
            b'(' => Some("("),
            b')' => Some(")"),
            b'[' => Some("["),
            b']' => Some("]"),
            b'{' => Some("{"),
            b'}' => Some("}"),
            b',' => Some(","),
            b':' => Some(":"),
            b'.' => Some("."),
            b'|' => Some("|"),
            b'~' => Some("~"),
            b'+' => Some("+"),
            b'-' => Some("-"),
            b'*' => Some("*"),
            b'/' => Some("/"),
            b'%' => Some("%"),
            b'<' => Some("<"),
            b'>' => Some(">"),
            b'=' => Some("="),
            _ => None,
        };
        if let Some(p) = single {
            out.push(Tok {
                kind: TokKind::Punct(p),
                pos: tok_pos,
            });
            i += 1;
            continue;
        }

        return Err(TemplateError::Syntax {
            pos: tok_pos,
            message: format!("Unexpected character {:?}", b as char),
        });
    }

    Ok(out)
}

struct ExprParser<'a> {
    tokens: &'a [Tok],
    idx: usize,
    base_pos: usize,
}

impl<'a> ExprParser<'a> {
    fn new(tokens: &'a [Tok], base_pos: usize) -> Self {
        Self {
            tokens,
            idx: 0,
            base_pos,
        }
    }

    fn peek(&self) -> Option<&'a Tok> {
        self.tokens.get(self.idx)
    }

    fn peek_n(&self, offset: usize) -> Option<&'a Tok> {
        self.tokens.get(self.idx + offset)
    }

    fn current_pos(&self) -> usize {
        self.peek()
            .map(|t| t.pos)
            .or_else(|| self.tokens.last().map(|t| t.pos))
            .unwrap_or(self.base_pos)
    }

    fn bump(&mut self) -> Option<&'a Tok> {
        let tok = self.tokens.get(self.idx);
        if tok.is_some() {
            self.idx += 1;
        }
        tok
    }

    fn eat_punct(&mut self, p: &str) -> bool {
        if matches!(self.peek(), Some(Tok { kind: TokKind::Punct(k), .. }) if *k == p) {
            self.idx += 1;
            true
        } else {
            false
        }
    }

    fn expect_punct(&mut self, p: &str) -> Result<(), TemplateError> {
        if self.eat_punct(p) {
            Ok(())
        } else {
            Err(TemplateError::Syntax {
                pos: self.current_pos(),
                message: format!("Expected '{}'", p),
            })
        }
    }

    fn eat_keyword(&mut self, kw: &str) -> bool {
        if matches!(self.peek(), Some(Tok { kind: TokKind::Ident(s), .. }) if s == kw) {
            self.idx += 1;
            true
        } else {
            false
        }
    }

    fn expect_ident(&mut self, context: &str) -> Result<String, TemplateError> {
        match self.bump() {
            Some(Tok {
                kind: TokKind::Ident(s),
                ..
            }) => Ok(s.clone()),
            _ => Err(TemplateError::Syntax {
                pos: self.current_pos(),
                message: format!("Expected identifier for {}", context),
            }),
        }
    }

    fn parse_tuple_or_expr(&mut self) -> Result<Expr, TemplateError> {
        let first = self.parse_expr()?;
        if self.eat_punct(",") {
            let mut items = vec![first];
            while self.peek().is_some()
                && !matches!(
                    self.peek(),
                    Some(Tok {
                        kind: TokKind::Punct(")" | "]" | "}"),
                        ..
                    })
                )
            {
                items.push(self.parse_expr()?);
                if !self.eat_punct(",") {
                    break;
                }
            }
            Ok(Expr::Tuple(items))
        } else {
            Ok(first)
        }
    }

    fn parse_expr(&mut self) -> Result<Expr, TemplateError> {
        let expr = self.parse_or()?;
        if self.eat_keyword("if") {
            let cond = self.parse_or()?;
            let if_false = if self.eat_keyword("else") {
                self.parse_expr()?
            } else {
                Expr::Const(TemplateValue::Undefined)
            };
            Ok(Expr::Cond {
                if_true: Box::new(expr),
                cond: Box::new(cond),
                if_false: Box::new(if_false),
            })
        } else {
            Ok(expr)
        }
    }

    fn parse_or(&mut self) -> Result<Expr, TemplateError> {
        let mut lhs = self.parse_and()?;
        while self.eat_keyword("or") {
            let rhs = self.parse_and()?;
            lhs = Expr::BinOp {
                op: BinOp::Or,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
            };
        }
        Ok(lhs)
    }

    fn parse_and(&mut self) -> Result<Expr, TemplateError> {
        let mut lhs = self.parse_not()?;
        while self.eat_keyword("and") {
            let rhs = self.parse_not()?;
            lhs = Expr::BinOp {
                op: BinOp::And,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
            };
        }
        Ok(lhs)
    }

    fn parse_not(&mut self) -> Result<Expr, TemplateError> {
        if self.eat_keyword("not") {
            let operand = self.parse_not()?;
            Ok(Expr::UnaryOp {
                op: UnaryOp::Not,
                operand: Box::new(operand),
            })
        } else {
            self.parse_compare()
        }
    }

    fn parse_compare(&mut self) -> Result<Expr, TemplateError> {
        let mut lhs = self.parse_concat()?;
        let mut cmps = Vec::new();

        loop {
            let cmp_op = if self.eat_punct("==") {
                Some(CmpOp::Eq)
            } else if self.eat_punct("!=") {
                Some(CmpOp::Ne)
            } else if self.eat_punct("<=") {
                Some(CmpOp::Le)
            } else if self.eat_punct("<") {
                Some(CmpOp::Lt)
            } else if self.eat_punct(">=") {
                Some(CmpOp::Ge)
            } else if self.eat_punct(">") {
                Some(CmpOp::Gt)
            } else if self.eat_keyword("in") {
                Some(CmpOp::In)
            } else if matches!(self.peek(), Some(Tok { kind: TokKind::Ident(s), .. }) if s == "not")
                && matches!(self.peek_n(1), Some(Tok { kind: TokKind::Ident(s2), .. }) if s2 == "in")
            {
                self.idx += 2;
                Some(CmpOp::NotIn)
            } else {
                None
            };

            if let Some(op) = cmp_op {
                let rhs = self.parse_concat()?;
                cmps.push((op, rhs));
            } else {
                break;
            }
        }

        if !cmps.is_empty() {
            lhs = Expr::Compare {
                first: Box::new(lhs),
                rest: cmps,
            };
        }

        // Jinja2 `is [not] <test_name> [args]`
        if self.eat_keyword("is") {
            let negated = self.eat_keyword("not");
            let test_name = self.expect_ident("test name after 'is'")?;
            let mut args = Vec::new();
            if self.eat_punct("(") {
                if !self.eat_punct(")") {
                    loop {
                        args.push(self.parse_expr()?);
                        if !self.eat_punct(",") {
                            break;
                        }
                        if matches!(
                            self.peek(),
                            Some(Tok {
                                kind: TokKind::Punct(")"),
                                ..
                            })
                        ) {
                            break;
                        }
                    }
                    self.expect_punct(")")?;
                }
            } else if self.can_start_bare_test_arg() {
                // Supports `x is in ['a', 'b']` and `x is sameas y` without parentheses!
                args.push(self.parse_concat()?);
            }
            lhs = Expr::Test {
                value: Box::new(lhs),
                negated,
                name: test_name,
                args,
            };
        }

        Ok(lhs)
    }

    fn can_start_bare_test_arg(&self) -> bool {
        match self.peek() {
            Some(Tok {
                kind:
                    TokKind::Int(_)
                    | TokKind::Float(_)
                    | TokKind::Str(_)
                    | TokKind::Punct("[" | "{"),
                ..
            }) => true,
            Some(Tok {
                kind: TokKind::Ident(s),
                ..
            }) => !matches!(
                s.as_str(),
                "and" | "or" | "not" | "if" | "else" | "elif" | "in" | "is"
            ),
            _ => false,
        }
    }

    fn parse_concat(&mut self) -> Result<Expr, TemplateError> {
        let mut lhs = self.parse_add()?;
        while self.eat_punct("~") {
            let rhs = self.parse_add()?;
            lhs = Expr::BinOp {
                op: BinOp::Concat,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
            };
        }
        Ok(lhs)
    }

    fn parse_add(&mut self) -> Result<Expr, TemplateError> {
        let mut lhs = self.parse_mul()?;
        loop {
            let op = if self.eat_punct("+") {
                Some(BinOp::Add)
            } else if self.eat_punct("-") {
                Some(BinOp::Sub)
            } else {
                None
            };
            if let Some(op) = op {
                let rhs = self.parse_mul()?;
                lhs = Expr::BinOp {
                    op,
                    lhs: Box::new(lhs),
                    rhs: Box::new(rhs),
                };
            } else {
                break;
            }
        }
        Ok(lhs)
    }

    fn parse_mul(&mut self) -> Result<Expr, TemplateError> {
        let mut lhs = self.parse_unary()?;
        loop {
            let op = if self.eat_punct("*") {
                Some(BinOp::Mul)
            } else if self.eat_punct("//") {
                Some(BinOp::FloorDiv)
            } else if self.eat_punct("/") {
                Some(BinOp::Div)
            } else if self.eat_punct("%") {
                Some(BinOp::Mod)
            } else {
                None
            };
            if let Some(op) = op {
                let rhs = self.parse_unary()?;
                lhs = Expr::BinOp {
                    op,
                    lhs: Box::new(lhs),
                    rhs: Box::new(rhs),
                };
            } else {
                break;
            }
        }
        Ok(lhs)
    }

    fn parse_unary(&mut self) -> Result<Expr, TemplateError> {
        if self.eat_punct("-") {
            let operand = self.parse_unary()?;
            Ok(Expr::UnaryOp {
                op: UnaryOp::Neg,
                operand: Box::new(operand),
            })
        } else if self.eat_punct("+") {
            let operand = self.parse_unary()?;
            Ok(Expr::UnaryOp {
                op: UnaryOp::Pos,
                operand: Box::new(operand),
            })
        } else {
            self.parse_pow()
        }
    }

    fn parse_pow(&mut self) -> Result<Expr, TemplateError> {
        let base = self.parse_postfix_and_filter()?;
        if self.eat_punct("**") {
            let exp = self.parse_unary()?;
            Ok(Expr::BinOp {
                op: BinOp::Pow,
                lhs: Box::new(base),
                rhs: Box::new(exp),
            })
        } else {
            Ok(base)
        }
    }

    fn parse_postfix_and_filter(&mut self) -> Result<Expr, TemplateError> {
        let mut expr = self.parse_primary()?;
        loop {
            if self.eat_punct(".") {
                let attr = match self.bump() {
                    Some(Tok {
                        kind: TokKind::Ident(s),
                        ..
                    }) => s.clone(),
                    Some(Tok {
                        kind: TokKind::Int(n),
                        ..
                    }) => n.to_string(),
                    _ => {
                        return Err(TemplateError::Syntax {
                            pos: self.current_pos(),
                            message: "Expected attribute name after '.'".to_string(),
                        });
                    }
                };
                expr = Expr::GetAttr {
                    target: Box::new(expr),
                    attr,
                };
            } else if self.eat_punct("[") {
                let sub = self.parse_subscript()?;
                self.expect_punct("]")?;
                expr = Expr::GetItem {
                    target: Box::new(expr),
                    sub: Box::new(sub),
                };
            } else if self.eat_punct("(") {
                let args = self.parse_call_args()?;
                self.expect_punct(")")?;
                expr = Expr::Call {
                    callee: Box::new(expr),
                    args,
                };
            } else if self.eat_punct("|") {
                let name = self.expect_ident("filter name after '|'")?;
                let args = if self.eat_punct("(") {
                    let a = self.parse_call_args()?;
                    self.expect_punct(")")?;
                    a
                } else {
                    CallArgs {
                        positional: Vec::new(),
                        keywords: Vec::new(),
                    }
                };
                expr = Expr::Filter {
                    value: Box::new(expr),
                    name,
                    args,
                };
            } else {
                break;
            }
        }
        Ok(expr)
    }

    fn parse_subscript(&mut self) -> Result<Subscript, TemplateError> {
        let start = if matches!(
            self.peek(),
            Some(Tok {
                kind: TokKind::Punct(":"),
                ..
            })
        ) {
            None
        } else {
            Some(Box::new(self.parse_expr()?))
        };

        if !self.eat_punct(":") {
            return Ok(Subscript::Index(*start.expect("non-slice index")));
        }

        let stop = if matches!(
            self.peek(),
            Some(Tok {
                kind: TokKind::Punct(":" | "]"),
                ..
            })
        ) {
            None
        } else {
            Some(Box::new(self.parse_expr()?))
        };

        let step = if self.eat_punct(":") {
            if matches!(
                self.peek(),
                Some(Tok {
                    kind: TokKind::Punct("]"),
                    ..
                })
            ) {
                None
            } else {
                Some(Box::new(self.parse_expr()?))
            }
        } else {
            None
        };

        Ok(Subscript::Slice { start, stop, step })
    }

    fn parse_call_args(&mut self) -> Result<CallArgs, TemplateError> {
        let mut positional = Vec::new();
        let mut keywords = Vec::new();
        if matches!(
            self.peek(),
            Some(Tok {
                kind: TokKind::Punct(")"),
                ..
            })
        ) {
            return Ok(CallArgs {
                positional,
                keywords,
            });
        }

        loop {
            if let (
                Some(Tok {
                    kind: TokKind::Ident(kw),
                    ..
                }),
                Some(Tok {
                    kind: TokKind::Punct("="),
                    ..
                }),
            ) = (self.peek(), self.peek_n(1))
            {
                let key = kw.clone();
                self.idx += 2;
                let val = self.parse_expr()?;
                keywords.push((key, val));
            } else {
                positional.push(self.parse_expr()?);
            }

            if !self.eat_punct(",") {
                break;
            }
            if matches!(
                self.peek(),
                Some(Tok {
                    kind: TokKind::Punct(")"),
                    ..
                })
            ) {
                break;
            }
        }

        Ok(CallArgs {
            positional,
            keywords,
        })
    }

    fn parse_primary(&mut self) -> Result<Expr, TemplateError> {
        let pos = self.current_pos();
        match self.bump() {
            Some(Tok {
                kind: TokKind::Int(i),
                ..
            }) => Ok(Expr::Const(TemplateValue::Int(*i))),
            Some(Tok {
                kind: TokKind::Float(f),
                ..
            }) => Ok(Expr::Const(TemplateValue::Float(*f))),
            Some(Tok {
                kind: TokKind::Str(s),
                ..
            }) => Ok(Expr::Const(TemplateValue::Str(s.clone()))),
            Some(Tok {
                kind: TokKind::Ident(s),
                ..
            }) => match s.as_str() {
                "true" | "True" => Ok(Expr::Const(TemplateValue::Bool(true))),
                "false" | "False" => Ok(Expr::Const(TemplateValue::Bool(false))),
                "none" | "None" => Ok(Expr::Const(TemplateValue::None)),
                _ => Ok(Expr::Name(s.clone())),
            },
            Some(Tok {
                kind: TokKind::Punct("("),
                ..
            }) => {
                if self.eat_punct(")") {
                    return Ok(Expr::Tuple(Vec::new()));
                }
                let first = self.parse_expr()?;
                if self.eat_punct(",") {
                    let mut items = vec![first];
                    if !self.eat_punct(")") {
                        loop {
                            items.push(self.parse_expr()?);
                            if !self.eat_punct(",") {
                                break;
                            }
                            if matches!(
                                self.peek(),
                                Some(Tok {
                                    kind: TokKind::Punct(")"),
                                    ..
                                })
                            ) {
                                break;
                            }
                        }
                        self.expect_punct(")")?;
                    }
                    Ok(Expr::Tuple(items))
                } else {
                    self.expect_punct(")")?;
                    Ok(first)
                }
            }
            Some(Tok {
                kind: TokKind::Punct("["),
                ..
            }) => {
                let mut items = Vec::new();
                if !self.eat_punct("]") {
                    loop {
                        items.push(self.parse_expr()?);
                        if !self.eat_punct(",") {
                            break;
                        }
                        if matches!(
                            self.peek(),
                            Some(Tok {
                                kind: TokKind::Punct("]"),
                                ..
                            })
                        ) {
                            break;
                        }
                    }
                    self.expect_punct("]")?;
                }
                Ok(Expr::List(items))
            }
            Some(Tok {
                kind: TokKind::Punct("{"),
                ..
            }) => {
                let mut pairs = Vec::new();
                if !self.eat_punct("}") {
                    loop {
                        let k = self.parse_expr()?;
                        self.expect_punct(":")?;
                        let v = self.parse_expr()?;
                        pairs.push((k, v));
                        if !self.eat_punct(",") {
                            break;
                        }
                        if matches!(
                            self.peek(),
                            Some(Tok {
                                kind: TokKind::Punct("}"),
                                ..
                            })
                        ) {
                            break;
                        }
                    }
                    self.expect_punct("}")?;
                }
                Ok(Expr::Dict(pairs))
            }
            other => Err(TemplateError::Syntax {
                pos,
                message: format!("Unexpected token {:?} in expression", other),
            }),
        }
    }
}

// ============================================================================
// Runtime Statement & Expression Evaluator
// ============================================================================

fn exec_stmts(
    stmts: &[Stmt],
    ctx: &mut EvalContext<'_>,
    out: &mut String,
) -> Result<(), TemplateError> {
    for stmt in stmts {
        match stmt {
            Stmt::Text(t) => out.push_str(t),
            Stmt::Output(expr) => {
                let val = eval_expr(expr, ctx)?;
                out.push_str(&val.to_render_string());
            }
            Stmt::If {
                branches,
                else_body,
            } => {
                let mut matched = false;
                for (cond, body) in branches {
                    if eval_expr(cond, ctx)?.is_truthy() {
                        exec_stmts(body, ctx, out)?;
                        matched = true;
                        break;
                    }
                }
                if !matched && !else_body.is_empty() {
                    exec_stmts(else_body, ctx, out)?;
                }
            }
            Stmt::For {
                targets,
                iter,
                filter,
                body,
                else_body,
            } => {
                let iter_val = eval_expr(iter, ctx)?;
                let raw_items = value_to_iterable_ctx(&iter_val, ctx)?;
                let mut filtered_items = Vec::with_capacity(raw_items.len());
                if let Some(fexpr) = filter {
                    ctx.push_scope();
                    for item in raw_items {
                        bind_targets(targets, item.clone(), ctx)?;
                        if eval_expr(fexpr, ctx)?.is_truthy() {
                            filtered_items.push(item);
                        }
                    }
                    ctx.pop_scope();
                } else {
                    filtered_items = raw_items;
                }

                if filtered_items.is_empty() {
                    if !else_body.is_empty() {
                        exec_stmts(else_body, ctx, out)?;
                    }
                } else {
                    let total = filtered_items.len() as i64;
                    ctx.push_scope();
                    for (idx, item) in filtered_items.into_iter().enumerate() {
                        let idx_i64 = idx as i64;
                        let loop_obj = TemplateValue::dict(vec![
                            ("index".to_string(), TemplateValue::Int(idx_i64 + 1)),
                            ("index0".to_string(), TemplateValue::Int(idx_i64)),
                            (
                                "revindex".to_string(),
                                TemplateValue::Int(total - idx_i64),
                            ),
                            (
                                "revindex0".to_string(),
                                TemplateValue::Int(total - idx_i64 - 1),
                            ),
                            ("first".to_string(), TemplateValue::Bool(idx == 0)),
                            (
                                "last".to_string(),
                                TemplateValue::Bool(idx_i64 + 1 == total),
                            ),
                            ("length".to_string(), TemplateValue::Int(total)),
                        ]);
                        ctx.set_var("loop".to_string(), loop_obj);
                        bind_targets(targets, item, ctx)?;
                        exec_stmts(body, ctx, out)?;
                    }
                    ctx.pop_scope();
                }
            }
            Stmt::SetVars { targets, value } => {
                let val = eval_expr(value, ctx)?;
                bind_targets(targets, val, ctx)?;
            }
            Stmt::SetAttr {
                target_obj,
                target_attr,
                value,
            } => {
                let val = eval_expr(value, ctx)?;
                let obj = ctx.get_var(target_obj);
                match obj {
                    TemplateValue::Namespace(ns) | TemplateValue::Dict(ns) => {
                        let mut guard = ns.lock().unwrap();
                        if let Some(existing) = guard.iter_mut().find(|(k, _)| k == target_attr) {
                            existing.1 = val;
                        } else {
                            guard.push((target_attr.clone(), val));
                        }
                    }
                    other => {
                        return Err(TemplateError::Runtime {
                            message: format!(
                                "Cannot set attribute '{}' on '{}' ({})",
                                target_attr,
                                target_obj,
                                other.type_name()
                            ),
                        });
                    }
                }
            }
        }
    }
    Ok(())
}

fn bind_targets(
    targets: &[String],
    val: TemplateValue,
    ctx: &mut EvalContext<'_>,
) -> Result<(), TemplateError> {
    if targets.len() == 1 {
        ctx.set_var(targets[0].clone(), val);
        return Ok(());
    }
    let items = value_to_iterable_ctx(&val, ctx)?;
    if items.len() != targets.len() {
        return Err(TemplateError::Runtime {
            message: format!(
                "Cannot unpack {} values into {} target variables",
                items.len(),
                targets.len()
            ),
        });
    }
    for (name, v) in targets.iter().zip(items) {
        ctx.set_var(name.clone(), v);
    }
    Ok(())
}

fn value_to_iterable_ctx(
    val: &TemplateValue,
    ctx: &mut EvalContext<'_>,
) -> Result<Vec<TemplateValue>, TemplateError> {
    if matches!(val, TemplateValue::LazyPrinter) {
        return Ok(ctx
            .list_printer_keys()
            .into_iter()
            .map(TemplateValue::Str)
            .collect());
    }
    value_to_iterable(val)
}

fn value_to_iterable(val: &TemplateValue) -> Result<Vec<TemplateValue>, TemplateError> {
    match val {
        TemplateValue::Undefined | TemplateValue::None => Ok(Vec::new()),
        TemplateValue::List(l) => Ok(l.lock().unwrap().clone()),
        TemplateValue::Tuple(t) => Ok(t.clone()),
        TemplateValue::Dict(d) | TemplateValue::Namespace(d) => Ok(d
            .lock()
            .unwrap()
            .iter()
            .map(|(k, _)| TemplateValue::Str(k.clone()))
            .collect()),
        TemplateValue::LazyPrinter => Ok(Vec::new()),
        TemplateValue::Str(s) => Ok(s
            .chars()
            .map(|c| TemplateValue::Str(c.to_string()))
            .collect()),
        other => Err(TemplateError::Runtime {
            message: format!("Value of type '{}' is not iterable", other.type_name()),
        }),
    }
}

fn eval_expr(expr: &Expr, ctx: &mut EvalContext<'_>) -> Result<TemplateValue, TemplateError> {
    match expr {
        Expr::Const(v) => Ok(v.clone()),
        Expr::Name(name) => Ok(ctx.get_var(name)),
        Expr::List(items) => {
            let mut out = Vec::with_capacity(items.len());
            for it in items {
                out.push(eval_expr(it, ctx)?);
            }
            Ok(TemplateValue::list(out))
        }
        Expr::Tuple(items) => {
            let mut out = Vec::with_capacity(items.len());
            for it in items {
                out.push(eval_expr(it, ctx)?);
            }
            Ok(TemplateValue::Tuple(out))
        }
        Expr::Dict(pairs) => {
            let mut out = Vec::with_capacity(pairs.len());
            for (k_expr, v_expr) in pairs {
                let k = eval_expr(k_expr, ctx)?.to_render_string();
                let v = eval_expr(v_expr, ctx)?;
                if let Some(existing) = out.iter_mut().find(|(ek, _): &&mut (String, TemplateValue)| ek == &k) {
                    existing.1 = v;
                } else {
                    out.push((k, v));
                }
            }
            Ok(TemplateValue::dict(out))
        }
        Expr::UnaryOp { op, operand } => {
            let val = eval_expr(operand, ctx)?;
            match op {
                UnaryOp::Not => Ok(TemplateValue::Bool(!val.is_truthy())),
                UnaryOp::Neg => match val {
                    TemplateValue::Int(i) => Ok(TemplateValue::Int(i.wrapping_neg())),
                    TemplateValue::Float(f) => Ok(TemplateValue::Float(-f)),
                    TemplateValue::Bool(b) => Ok(TemplateValue::Int(-(b as i64))),
                    other => Err(TemplateError::Runtime {
                        message: format!("Unary '-' unsupported for {}", other.type_name()),
                    }),
                },
                UnaryOp::Pos => match val {
                    TemplateValue::Int(i) => Ok(TemplateValue::Int(i)),
                    TemplateValue::Float(f) => Ok(TemplateValue::Float(f)),
                    TemplateValue::Bool(b) => Ok(TemplateValue::Int(b as i64)),
                    other => Err(TemplateError::Runtime {
                        message: format!("Unary '+' unsupported for {}", other.type_name()),
                    }),
                },
            }
        }
        Expr::BinOp { op, lhs, rhs } => match op {
            BinOp::Or => {
                let l = eval_expr(lhs, ctx)?;
                if l.is_truthy() {
                    Ok(l)
                } else {
                    eval_expr(rhs, ctx)
                }
            }
            BinOp::And => {
                let l = eval_expr(lhs, ctx)?;
                if !l.is_truthy() {
                    Ok(l)
                } else {
                    eval_expr(rhs, ctx)
                }
            }
            _ => {
                let l = eval_expr(lhs, ctx)?;
                let r = eval_expr(rhs, ctx)?;
                if *op == BinOp::Mod && matches!(r, TemplateValue::LazyPrinter) {
                    let mat = TemplateValue::dict(ctx.materialize_printer_entries());
                    eval_binary_op(*op, l, mat)
                } else {
                    eval_binary_op(*op, l, r)
                }
            }
        },
        Expr::Compare { first, rest } => {
            let mut prev = eval_expr(first, ctx)?;
            for (op, rhs_expr) in rest {
                let next = eval_expr(rhs_expr, ctx)?;
                let ok = eval_cmp_op(*op, &prev, &next, ctx)?;
                if !ok {
                    return Ok(TemplateValue::Bool(false));
                }
                prev = next;
            }
            Ok(TemplateValue::Bool(true))
        }
        Expr::Test {
            value,
            negated,
            name,
            args,
        } => {
            let v = eval_expr(value, ctx)?;
            let mut eval_args = Vec::with_capacity(args.len());
            for a in args {
                eval_args.push(eval_expr(a, ctx)?);
            }
            let res = eval_test(&v, name, &eval_args, ctx)?;
            Ok(TemplateValue::Bool(if *negated { !res } else { res }))
        }
        Expr::Cond {
            if_true,
            cond,
            if_false,
        } => {
            if eval_expr(cond, ctx)?.is_truthy() {
                eval_expr(if_true, ctx)
            } else {
                eval_expr(if_false, ctx)
            }
        }
        Expr::GetAttr { target, attr } => {
            let obj = eval_expr(target, ctx)?;
            Ok(lookup_attr_ctx(&obj, attr, ctx))
        }
        Expr::GetItem { target, sub } => {
            let obj = eval_expr(target, ctx)?;
            eval_subscript(&obj, sub, ctx)
        }
        Expr::Call { callee, args } => eval_call(callee, args, ctx),
        Expr::Filter { value, name, args } => {
            let val = eval_expr(value, ctx)?;
            eval_filter(val, name, args, ctx)
        }
    }
}

fn eval_binary_op(
    op: BinOp,
    l: TemplateValue,
    r: TemplateValue,
) -> Result<TemplateValue, TemplateError> {
    match op {
        BinOp::Concat => Ok(TemplateValue::Str(format!(
            "{}{}",
            l.to_render_string(),
            r.to_render_string()
        ))),
        BinOp::Add => match (&l, &r) {
            (TemplateValue::Int(a), TemplateValue::Int(b)) => Ok(TemplateValue::Int(a.wrapping_add(*b))),
            (TemplateValue::Str(a), TemplateValue::Str(b)) => {
                Ok(TemplateValue::Str(format!("{a}{b}")))
            }
            (TemplateValue::List(a), TemplateValue::List(b)) => {
                let mut v = a.lock().unwrap().clone();
                v.extend(b.lock().unwrap().iter().cloned());
                Ok(TemplateValue::list(v))
            }
            (TemplateValue::Tuple(a), TemplateValue::Tuple(b)) => {
                let mut v = a.clone();
                v.extend(b.iter().cloned());
                Ok(TemplateValue::Tuple(v))
            }
            _ => match (numeric_f64(&l), numeric_f64(&r)) {
                (Some(a), Some(b)) => Ok(TemplateValue::Float(a + b)),
                _ => Err(TemplateError::Runtime {
                    message: format!(
                        "Unsupported '+' between {} and {}",
                        l.type_name(),
                        r.type_name()
                    ),
                }),
            },
        },
        BinOp::Sub => match (&l, &r) {
            (TemplateValue::Int(a), TemplateValue::Int(b)) => Ok(TemplateValue::Int(a.wrapping_sub(*b))),
            _ => match (numeric_f64(&l), numeric_f64(&r)) {
                (Some(a), Some(b)) => Ok(TemplateValue::Float(a - b)),
                _ => Err(TemplateError::Runtime {
                    message: format!(
                        "Unsupported '-' between {} and {}",
                        l.type_name(),
                        r.type_name()
                    ),
                }),
            },
        },
        BinOp::Mul => match (&l, &r) {
            (TemplateValue::Int(a), TemplateValue::Int(b)) => Ok(TemplateValue::Int(a.wrapping_mul(*b))),
            (TemplateValue::Str(s), TemplateValue::Int(n))
            | (TemplateValue::Int(n), TemplateValue::Str(s)) => {
                if *n <= 0 {
                    Ok(TemplateValue::Str(String::new()))
                } else {
                    Ok(TemplateValue::Str(s.repeat((*n).min(65_536) as usize)))
                }
            }
            _ => match (numeric_f64(&l), numeric_f64(&r)) {
                (Some(a), Some(b)) => Ok(TemplateValue::Float(a * b)),
                _ => Err(TemplateError::Runtime {
                    message: format!(
                        "Unsupported '*' between {} and {}",
                        l.type_name(),
                        r.type_name()
                    ),
                }),
            },
        },
        BinOp::Div => match (numeric_f64(&l), numeric_f64(&r)) {
            (Some(_), Some(b)) if b == 0.0 => Err(TemplateError::Runtime {
                message: "Division by zero".to_string(),
            }),
            (Some(a), Some(b)) => Ok(TemplateValue::Float(a / b)),
            _ => Err(TemplateError::Runtime {
                message: format!(
                    "Unsupported '/' between {} and {}",
                    l.type_name(),
                    r.type_name()
                ),
            }),
        },
        BinOp::FloorDiv => match (&l, &r) {
            (TemplateValue::Int(_), TemplateValue::Int(0)) => Err(TemplateError::Runtime {
                message: "Integer floor division by zero".to_string(),
            }),
            (TemplateValue::Int(a), TemplateValue::Int(b)) => {
                if *a == i64::MIN && *b == -1 {
                    return Err(TemplateError::Runtime {
                        message: "Integer floor division overflow".to_string(),
                    });
                }
                Ok(TemplateValue::Int(a.div_euclid_python(*b)))
            }
            _ => match (numeric_f64(&l), numeric_f64(&r)) {
                (Some(_), Some(b)) if b == 0.0 => Err(TemplateError::Runtime {
                    message: "Floor division by zero".to_string(),
                }),
                (Some(a), Some(b)) => Ok(TemplateValue::Float((a / b).floor())),
                _ => Err(TemplateError::Runtime {
                    message: format!(
                        "Unsupported '//' between {} and {}",
                        l.type_name(),
                        r.type_name()
                    ),
                }),
            },
        },
        BinOp::Mod => {
            if let TemplateValue::Str(ref fmt_str) = l {
                return printf_format(fmt_str, &r).map(TemplateValue::Str);
            }
            match (&l, &r) {
                (TemplateValue::Int(_), TemplateValue::Int(0)) => Err(TemplateError::Runtime {
                    message: "Modulo by zero".to_string(),
                }),
                (TemplateValue::Int(a), TemplateValue::Int(b)) => {
                    Ok(TemplateValue::Int(a.rem_euclid_python(*b)))
                }
                _ => match (numeric_f64(&l), numeric_f64(&r)) {
                    (Some(_), Some(b)) if b == 0.0 => Err(TemplateError::Runtime {
                        message: "Modulo by zero".to_string(),
                    }),
                    (Some(a), Some(b)) => {
                        let rem = a - (a / b).floor() * b;
                        Ok(TemplateValue::Float(rem))
                    }
                    _ => Err(TemplateError::Runtime {
                        message: format!(
                            "Unsupported '%' between {} and {}",
                            l.type_name(),
                            r.type_name()
                        ),
                    }),
                },
            }
        }
        BinOp::Pow => match (&l, &r) {
            (TemplateValue::Int(a), TemplateValue::Int(b)) if *b >= 0 && *b <= 62 => {
                Ok(TemplateValue::Int(a.wrapping_pow(*b as u32)))
            }
            _ => match (numeric_f64(&l), numeric_f64(&r)) {
                (Some(a), Some(b)) => Ok(TemplateValue::Float(a.powf(b))),
                _ => Err(TemplateError::Runtime {
                    message: format!(
                        "Unsupported '**' between {} and {}",
                        l.type_name(),
                        r.type_name()
                    ),
                }),
            },
        },
        BinOp::And | BinOp::Or => unreachable!("short-circuited earlier"),
    }
}

trait PythonIntDivRem {
    fn div_euclid_python(self, rhs: Self) -> Self;
    fn rem_euclid_python(self, rhs: Self) -> Self;
}

impl PythonIntDivRem for i64 {
    fn div_euclid_python(self, rhs: i64) -> i64 {
        let q = self.wrapping_div(rhs);
        let r = self.wrapping_rem(rhs);
        if r != 0 && ((r < 0) != (rhs < 0)) {
            q.wrapping_sub(1)
        } else {
            q
        }
    }

    fn rem_euclid_python(self, rhs: i64) -> i64 {
        let r = self.wrapping_rem(rhs);
        if r != 0 && ((r < 0) != (rhs < 0)) {
            r.wrapping_add(rhs)
        } else {
            r
        }
    }
}

fn numeric_f64(v: &TemplateValue) -> Option<f64> {
    match v {
        TemplateValue::Int(i) => Some(*i as f64),
        TemplateValue::Float(f) => Some(*f),
        TemplateValue::Bool(b) => Some(if *b { 1.0 } else { 0.0 }),
        _ => None,
    }
}

fn eval_cmp_op(
    op: CmpOp,
    l: &TemplateValue,
    r: &TemplateValue,
    ctx: &mut EvalContext<'_>,
) -> Result<bool, TemplateError> {
    match op {
        CmpOp::Eq => Ok(l.values_equal(r)),
        CmpOp::Ne => Ok(!l.values_equal(r)),
        CmpOp::Lt => Ok(l.compare_ord(r)? == Ordering::Less),
        CmpOp::Le => Ok(l.compare_ord(r)? != Ordering::Greater),
        CmpOp::Gt => Ok(l.compare_ord(r)? == Ordering::Greater),
        CmpOp::Ge => Ok(l.compare_ord(r)? != Ordering::Less),
        CmpOp::In => value_contains(r, l, ctx),
        CmpOp::NotIn => Ok(!value_contains(r, l, ctx)?),
    }
}

fn value_contains(
    container: &TemplateValue,
    needle: &TemplateValue,
    ctx: &mut EvalContext<'_>,
) -> Result<bool, TemplateError> {
    match container {
        TemplateValue::Undefined | TemplateValue::None => Ok(false),
        TemplateValue::Str(haystack) => {
            let sub = needle.to_render_string();
            Ok(haystack.contains(&sub))
        }
        TemplateValue::List(l) => Ok(l.lock().unwrap().iter().any(|x| x.values_equal(needle))),
        TemplateValue::Tuple(t) => Ok(t.iter().any(|x| x.values_equal(needle))),
        TemplateValue::Dict(d) | TemplateValue::Namespace(d) => {
            let key = needle.to_render_string();
            Ok(d.lock().unwrap().iter().any(|(k, _)| k == &key))
        }
        TemplateValue::LazyPrinter => {
            let key = needle.to_render_string();
            Ok(ctx.lookup_printer_object(&key).is_defined())
        }
        other => Err(TemplateError::Runtime {
            message: format!("'in' test not supported on {}", other.type_name()),
        }),
    }
}

fn eval_test(
    val: &TemplateValue,
    name: &str,
    args: &[TemplateValue],
    ctx: &mut EvalContext<'_>,
) -> Result<bool, TemplateError> {
    match name {
        "defined" => Ok(val.is_defined()),
        "undefined" => Ok(!val.is_defined()),
        "none" | "None" => Ok(val.is_none()),
        "true" | "True" => Ok(matches!(val, TemplateValue::Bool(true))),
        "false" | "False" => Ok(matches!(val, TemplateValue::Bool(false))),
        "boolean" => Ok(matches!(val, TemplateValue::Bool(_))),
        "integer" => Ok(matches!(val, TemplateValue::Int(_))),
        "float" => Ok(matches!(val, TemplateValue::Float(_))),
        "number" => Ok(matches!(val, TemplateValue::Int(_) | TemplateValue::Float(_))),
        "string" => Ok(matches!(val, TemplateValue::Str(_))),
        "mapping" => Ok(matches!(
            val,
            TemplateValue::Dict(_) | TemplateValue::Namespace(_) | TemplateValue::LazyPrinter
        )),
        "sequence" | "iterable" => Ok(matches!(
            val,
            TemplateValue::List(_)
                | TemplateValue::Tuple(_)
                | TemplateValue::Dict(_)
                | TemplateValue::LazyPrinter
                | TemplateValue::Str(_)
        )),
        "odd" => Ok(val.to_i64().is_some_and(|i| i % 2 != 0)),
        "even" => Ok(val.to_i64().is_some_and(|i| i % 2 == 0)),
        "divisibleby" => {
            let n = args.first().and_then(|v| v.to_i64()).unwrap_or(0);
            Ok(n != 0 && val.to_i64().is_some_and(|i| i.wrapping_rem(n) == 0))
        }
        "in" => {
            let Some(seq) = args.first() else {
                return Err(TemplateError::Runtime {
                    message: "'is in' test requires a sequence argument".to_string(),
                });
            };
            value_contains(seq, val, ctx)
        }
        "eq" | "equalto" | "sameas" => Ok(args.first().is_some_and(|other| val.values_equal(other))),
        "ne" => Ok(args.first().is_some_and(|other| !val.values_equal(other))),
        other => Err(TemplateError::Runtime {
            message: format!("Unknown Jinja2 test '{}'", other),
        }),
    }
}

fn lookup_attr_ctx(obj: &TemplateValue, attr: &str, ctx: &mut EvalContext<'_>) -> TemplateValue {
    if matches!(obj, TemplateValue::LazyPrinter) {
        return ctx.lookup_printer_object(attr);
    }
    lookup_attr(obj, attr)
}

fn lookup_attr(obj: &TemplateValue, attr: &str) -> TemplateValue {
    match obj {
        TemplateValue::Undefined => TemplateValue::Undefined,
        TemplateValue::Dict(d) | TemplateValue::Namespace(d) => d
            .lock()
            .unwrap()
            .iter()
            .find(|(k, _)| k == attr)
            .map(|(_, v)| v.clone())
            .unwrap_or(TemplateValue::Undefined),
        TemplateValue::List(l) => {
            let idx = match attr {
                "x" => Some(0usize),
                "y" => Some(1usize),
                "z" => Some(2usize),
                "e" => Some(3usize),
                _ => attr.parse::<usize>().ok(),
            };
            if let Some(i) = idx {
                l.lock()
                    .unwrap()
                    .get(i)
                    .cloned()
                    .unwrap_or(TemplateValue::Undefined)
            } else {
                TemplateValue::Undefined
            }
        }
        TemplateValue::Tuple(items) => {
            let idx = match attr {
                "x" => Some(0usize),
                "y" => Some(1usize),
                "z" => Some(2usize),
                "e" => Some(3usize),
                _ => attr.parse::<usize>().ok(),
            };
            if let Some(i) = idx {
                items.get(i).cloned().unwrap_or(TemplateValue::Undefined)
            } else {
                TemplateValue::Undefined
            }
        }
        _ => TemplateValue::Undefined,
    }
}

fn eval_subscript(
    obj: &TemplateValue,
    sub: &Subscript,
    ctx: &mut EvalContext<'_>,
) -> Result<TemplateValue, TemplateError> {
    match sub {
        Subscript::Index(idx_expr) => {
            let key = eval_expr(idx_expr, ctx)?;
            match obj {
                TemplateValue::Undefined => Ok(TemplateValue::Undefined),
                TemplateValue::Dict(d) | TemplateValue::Namespace(d) => {
                    let k = key.to_render_string();
                    Ok(d.lock()
                        .unwrap()
                        .iter()
                        .find(|(ek, _)| ek == &k)
                        .map(|(_, v)| v.clone())
                        .unwrap_or(TemplateValue::Undefined))
                }
                TemplateValue::LazyPrinter => {
                    let k = key.to_render_string();
                    Ok(ctx.lookup_printer_object(&k))
                }
                TemplateValue::List(l) => {
                    let guard = l.lock().unwrap();
                    if let Some(i) = key.to_i64() {
                        Ok(resolve_seq_index(guard.len(), i)
                            .and_then(|u| guard.get(u).cloned())
                            .unwrap_or(TemplateValue::Undefined))
                    } else if let TemplateValue::Str(ref attr) = key {
                        let mapped = match attr.as_str() {
                            "x" => Some(0),
                            "y" => Some(1),
                            "z" => Some(2),
                            "e" => Some(3),
                            _ => None,
                        };
                        Ok(mapped
                            .and_then(|u| guard.get(u).cloned())
                            .unwrap_or(TemplateValue::Undefined))
                    } else {
                        Ok(TemplateValue::Undefined)
                    }
                }
                TemplateValue::Tuple(items) => {
                    if let Some(i) = key.to_i64() {
                        Ok(resolve_seq_index(items.len(), i)
                            .and_then(|u| items.get(u).cloned())
                            .unwrap_or(TemplateValue::Undefined))
                    } else {
                        Ok(TemplateValue::Undefined)
                    }
                }
                TemplateValue::Str(s) => {
                    let chars: Vec<char> = s.chars().collect();
                    if let Some(i) = key.to_i64() {
                        Ok(resolve_seq_index(chars.len(), i)
                            .map(|u| TemplateValue::Str(chars[u].to_string()))
                            .unwrap_or(TemplateValue::Undefined))
                    } else {
                        Ok(TemplateValue::Undefined)
                    }
                }
                _ => Ok(TemplateValue::Undefined),
            }
        }
        Subscript::Slice { start, stop, step } => {
            let s_val = match start {
                Some(e) => {
                    let v = eval_expr(e, ctx)?;
                    if v.is_none() { None } else { v.to_i64() }
                }
                None => None,
            };
            let e_val = match stop {
                Some(e) => {
                    let v = eval_expr(e, ctx)?;
                    if v.is_none() { None } else { v.to_i64() }
                }
                None => None,
            };
            let step_val = match step {
                Some(e) => {
                    let v = eval_expr(e, ctx)?;
                    if v.is_none() { 1 } else { v.to_i64().unwrap_or(1) }
                }
                None => 1,
            };
            if step_val == 0 {
                return Err(TemplateError::Runtime {
                    message: "Slice step cannot be zero".to_string(),
                });
            }

            match obj {
                TemplateValue::Str(s) => {
                    let chars: Vec<char> = s.chars().collect();
                    let indices = compute_slice_indices(chars.len(), s_val, e_val, step_val);
                    let sliced: String = indices.into_iter().map(|idx| chars[idx]).collect();
                    Ok(TemplateValue::Str(sliced))
                }
                TemplateValue::List(l) => {
                    let guard = l.lock().unwrap();
                    let indices = compute_slice_indices(guard.len(), s_val, e_val, step_val);
                    let sliced: Vec<TemplateValue> =
                        indices.into_iter().map(|idx| guard[idx].clone()).collect();
                    Ok(TemplateValue::list(sliced))
                }
                TemplateValue::Tuple(items) => {
                    let indices = compute_slice_indices(items.len(), s_val, e_val, step_val);
                    let sliced: Vec<TemplateValue> =
                        indices.into_iter().map(|idx| items[idx].clone()).collect();
                    Ok(TemplateValue::Tuple(sliced))
                }
                TemplateValue::Undefined => Ok(TemplateValue::Undefined),
                other => Err(TemplateError::Runtime {
                    message: format!("Slicing unsupported on {}", other.type_name()),
                }),
            }
        }
    }
}

fn resolve_seq_index(len: usize, idx: i64) -> Option<usize> {
    let n = len as i64;
    let adj = if idx < 0 { n + idx } else { idx };
    if adj >= 0 && adj < n {
        Some(adj as usize)
    } else {
        None
    }
}

fn compute_slice_indices(
    len: usize,
    start: Option<i64>,
    stop: Option<i64>,
    step: i64,
) -> Vec<usize> {
    let n = len as i64;
    if n == 0 {
        return Vec::new();
    }
    let mut out = Vec::new();
    if step > 0 {
        let mut i = match start {
            Some(s) => {
                let adj = if s < 0 { n + s } else { s };
                adj.clamp(0, n)
            }
            None => 0,
        };
        let end = match stop {
            Some(e) => {
                let adj = if e < 0 { n + e } else { e };
                adj.clamp(0, n)
            }
            None => n,
        };
        while i < end {
            out.push(i as usize);
            match i.checked_add(step) {
                Some(next) => i = next,
                None => break,
            }
        }
    } else {
        let mut i = match start {
            Some(s) => {
                let adj = if s < 0 { n + s } else { s };
                adj.clamp(-1, n - 1)
            }
            None => n - 1,
        };
        let end = match stop {
            Some(e) => {
                let adj = if e < 0 { n + e } else { e };
                adj.clamp(-1, n - 1)
            }
            None => -1,
        };
        while i > end {
            if i >= 0 && i < n {
                out.push(i as usize);
            }
            match i.checked_add(step) {
                Some(next) => i = next,
                None => break,
            }
        }
    }
    out
}

fn eval_call_args(
    args: &CallArgs,
    ctx: &mut EvalContext<'_>,
) -> Result<(Vec<TemplateValue>, Vec<(String, TemplateValue)>), TemplateError> {
    let mut pos = Vec::with_capacity(args.positional.len());
    for e in &args.positional {
        pos.push(eval_expr(e, ctx)?);
    }
    let mut kw = Vec::with_capacity(args.keywords.len());
    for (k, e) in &args.keywords {
        kw.push((k.clone(), eval_expr(e, ctx)?));
    }
    Ok((pos, kw))
}

fn eval_call(
    callee: &Expr,
    args: &CallArgs,
    ctx: &mut EvalContext<'_>,
) -> Result<TemplateValue, TemplateError> {
    let (pos_args, kw_args) = eval_call_args(args, ctx)?;

    if let Expr::GetAttr { target, attr } = callee {
        let receiver = eval_expr(target, ctx)?;
        return eval_method_call(receiver, attr, &pos_args, &kw_args, ctx);
    }

    if let Expr::Name(func_name) = callee {
        return eval_builtin_function(func_name, &pos_args, &kw_args, ctx);
    }

    Err(TemplateError::Runtime {
        message: "Target expression is not callable".to_string(),
    })
}

fn eval_builtin_function(
    name: &str,
    pos: &[TemplateValue],
    kw: &[(String, TemplateValue)],
    ctx: &mut EvalContext<'_>,
) -> Result<TemplateValue, TemplateError> {
    match name {
        "namespace" => Ok(TemplateValue::namespace(kw.to_vec())),
        "range" => {
            let (start, stop, step) = match pos.len() {
                1 => (0i64, pos[0].to_i64().unwrap_or(0), 1i64),
                2 => (
                    pos[0].to_i64().unwrap_or(0),
                    pos[1].to_i64().unwrap_or(0),
                    1i64,
                ),
                3 => (
                    pos[0].to_i64().unwrap_or(0),
                    pos[1].to_i64().unwrap_or(0),
                    pos[2].to_i64().unwrap_or(1),
                ),
                _ => {
                    return Err(TemplateError::Runtime {
                        message: "range() expects 1 to 3 arguments".to_string(),
                    });
                }
            };
            if step == 0 {
                return Err(TemplateError::Runtime {
                    message: "range() step argument must not be zero".to_string(),
                });
            }
            let mut items = Vec::new();
            let mut cur = start;
            while (step > 0 && cur < stop) || (step < 0 && cur > stop) {
                items.push(TemplateValue::Int(cur));
                if items.len() >= 100_000 {
                    return Err(TemplateError::Runtime {
                        message: "range() exceeded 100000 element safety limit".to_string(),
                    });
                }
                match cur.checked_add(step) {
                    Some(next) => cur = next,
                    None => break,
                }
            }
            Ok(TemplateValue::list(items))
        }
        "int" => {
            let val = pos.first().cloned().unwrap_or(TemplateValue::Int(0));
            let default = pos
                .get(1)
                .cloned()
                .or_else(|| find_kw(kw, "default"))
                .unwrap_or(TemplateValue::Int(0));
            Ok(convert_to_int(&val, default))
        }
        "float" => {
            let val = pos.first().cloned().unwrap_or(TemplateValue::Float(0.0));
            let default = pos
                .get(1)
                .cloned()
                .or_else(|| find_kw(kw, "default"))
                .unwrap_or(TemplateValue::Float(0.0));
            Ok(convert_to_float(&val, default))
        }
        "str" | "string" => Ok(TemplateValue::Str(
            pos.first()
                .map(|v| v.to_render_string())
                .unwrap_or_default(),
        )),
        "bool" => Ok(TemplateValue::Bool(
            pos.first().is_some_and(|v| v.is_truthy()),
        )),
        "abs" => {
            let v = pos.first().cloned().unwrap_or(TemplateValue::Int(0));
            filter_abs(v)
        }
        "len" => {
            let v = pos.first().cloned().unwrap_or(TemplateValue::Undefined);
            filter_length(&v, ctx)
        }
        "min" => {
            if pos.len() == 1 {
                filter_min_max(&pos[0], false, ctx)
            } else {
                filter_min_max(&TemplateValue::Tuple(pos.to_vec()), false, ctx)
            }
        }
        "max" => {
            if pos.len() == 1 {
                filter_min_max(&pos[0], true, ctx)
            } else {
                filter_min_max(&TemplateValue::Tuple(pos.to_vec()), true, ctx)
            }
        }
        "round" => {
            let v = pos.first().cloned().unwrap_or(TemplateValue::Float(0.0));
            let prec = pos
                .get(1)
                .or_else(|| kw.iter().find(|(k, _)| k == "precision").map(|(_, v)| v))
                .and_then(|v| v.to_i64())
                .unwrap_or(0);
            let method = pos
                .get(2)
                .or_else(|| kw.iter().find(|(k, _)| k == "method").map(|(_, v)| v))
                .map(|v| v.to_render_string())
                .unwrap_or_else(|| "common".to_string());
            filter_round(&v, prec, &method)
        }
        "dict" => Ok(TemplateValue::dict(kw.to_vec())),
        "list" => {
            let items = match pos.first() {
                Some(v) => value_to_iterable_ctx(v, ctx)?,
                None => Vec::new(),
            };
            Ok(TemplateValue::list(items))
        }
        "action_respond_info" => {
            let msg = pos
                .first()
                .map(|v| v.to_render_string())
                .unwrap_or_default();
            ctx.actions.respond_info(&msg);
            Ok(TemplateValue::Str(String::new()))
        }
        "action_raise_error" => {
            let msg = pos
                .first()
                .map(|v| v.to_render_string())
                .unwrap_or_else(|| "Macro raised error".to_string());
            Err(TemplateError::ActionRaiseError(msg))
        }
        "action_call_remote_method" => {
            let method = pos
                .first()
                .map(|v| v.to_render_string())
                .unwrap_or_default();
            ctx.actions.call_remote_method(&method, kw);
            Ok(TemplateValue::Str(String::new()))
        }
        "action_emergency_stop" => {
            let msg = pos
                .first()
                .map(|v| v.to_render_string())
                .unwrap_or_else(|| "Shutdown due to action_emergency_stop".to_string());
            ctx.actions.emergency_stop(&msg);
            Ok(TemplateValue::Str(String::new()))
        }
        other => Err(TemplateError::Runtime {
            message: format!("Unknown function '{}'", other),
        }),
    }
}

fn eval_method_call(
    receiver: TemplateValue,
    method: &str,
    pos: &[TemplateValue],
    kw: &[(String, TemplateValue)],
    ctx: &mut EvalContext<'_>,
) -> Result<TemplateValue, TemplateError> {
    match receiver {
        TemplateValue::Str(ref s) => match method {
            "lower" => Ok(TemplateValue::Str(s.to_lowercase())),
            "upper" => Ok(TemplateValue::Str(s.to_uppercase())),
            "capitalize" => Ok(TemplateValue::Str(capitalize_str(s))),
            "title" => Ok(TemplateValue::Str(title_str(s))),
            "strip" => {
                if let Some(chars_arg) = pos.first() {
                    let pat: Vec<char> = chars_arg.to_render_string().chars().collect();
                    Ok(TemplateValue::Str(
                        s.trim_matches(|c| pat.contains(&c)).to_string(),
                    ))
                } else {
                    Ok(TemplateValue::Str(s.trim().to_string()))
                }
            }
            "lstrip" => {
                if let Some(chars_arg) = pos.first() {
                    let pat: Vec<char> = chars_arg.to_render_string().chars().collect();
                    Ok(TemplateValue::Str(
                        s.trim_start_matches(|c| pat.contains(&c)).to_string(),
                    ))
                } else {
                    Ok(TemplateValue::Str(s.trim_start().to_string()))
                }
            }
            "rstrip" => {
                if let Some(chars_arg) = pos.first() {
                    let pat: Vec<char> = chars_arg.to_render_string().chars().collect();
                    Ok(TemplateValue::Str(
                        s.trim_end_matches(|c| pat.contains(&c)).to_string(),
                    ))
                } else {
                    Ok(TemplateValue::Str(s.trim_end().to_string()))
                }
            }
            "split" => {
                let sep_opt = pos.first().and_then(|v| {
                    if v.is_none() {
                        None
                    } else {
                        Some(v.to_render_string())
                    }
                });
                let maxsplit = pos.get(1).and_then(|v| v.to_i64()).unwrap_or(-1);
                let parts: Vec<TemplateValue> = match sep_opt {
                    None => {
                        if maxsplit < 0 {
                            s.split_whitespace()
                                .map(|p| TemplateValue::Str(p.to_string()))
                                .collect()
                        } else {
                            split_whitespace_n(s, maxsplit as usize)
                                .into_iter()
                                .map(TemplateValue::Str)
                                .collect()
                        }
                    }
                    Some(ref sep) => {
                        if sep.is_empty() {
                            return Err(TemplateError::Runtime {
                                message: "empty separator".to_string(),
                            });
                        }
                        if maxsplit < 0 {
                            s.split(sep.as_str())
                                .map(|p| TemplateValue::Str(p.to_string()))
                                .collect()
                        } else {
                            s.splitn((maxsplit as usize) + 1, sep.as_str())
                                .map(|p| TemplateValue::Str(p.to_string()))
                                .collect()
                        }
                    }
                };
                Ok(TemplateValue::list(parts))
            }
            "startswith" => {
                let prefix = pos
                    .first()
                    .map(|v| v.to_render_string())
                    .unwrap_or_default();
                Ok(TemplateValue::Bool(s.starts_with(&prefix)))
            }
            "endswith" => {
                let suffix = pos
                    .first()
                    .map(|v| v.to_render_string())
                    .unwrap_or_default();
                Ok(TemplateValue::Bool(s.ends_with(&suffix)))
            }
            "replace" => {
                let old = pos
                    .first()
                    .map(|v| v.to_render_string())
                    .unwrap_or_default();
                let new = pos
                    .get(1)
                    .map(|v| v.to_render_string())
                    .unwrap_or_default();
                if let Some(cnt) = pos.get(2).and_then(|v| v.to_i64()) {
                    if cnt >= 0 {
                        return Ok(TemplateValue::Str(s.replacen(&old, &new, cnt as usize)));
                    }
                }
                Ok(TemplateValue::Str(s.replace(&old, &new)))
            }
            "join" => {
                let seq = pos.first().cloned().unwrap_or(TemplateValue::Undefined);
                let items = value_to_iterable(&seq)?;
                let strs: Vec<String> = items.iter().map(|v| v.to_render_string()).collect();
                Ok(TemplateValue::Str(strs.join(s)))
            }
            "find" => {
                let sub = pos
                    .first()
                    .map(|v| v.to_render_string())
                    .unwrap_or_default();
                Ok(TemplateValue::Int(
                    s.find(&sub)
                        .map(|u| s[..u].chars().count() as i64)
                        .unwrap_or(-1),
                ))
            }
            "index" => {
                let sub = pos
                    .first()
                    .map(|v| v.to_render_string())
                    .unwrap_or_default();
                match s.find(&sub) {
                    Some(u) => Ok(TemplateValue::Int(s[..u].chars().count() as i64)),
                    None => Err(TemplateError::Runtime {
                        message: "substring not found".to_string(),
                    }),
                }
            }
            "isdigit" => Ok(TemplateValue::Bool(
                !s.is_empty() && s.chars().all(|c| c.is_ascii_digit()),
            )),
            "format" => Ok(TemplateValue::Str(python_brace_format(s, pos, kw)?)),
            other => Err(TemplateError::Runtime {
                message: format!("Unknown str method '{}'", other),
            }),
        },
        TemplateValue::LazyPrinter => match method {
            "get" => {
                let key = pos
                    .first()
                    .map(|v| v.to_render_string())
                    .unwrap_or_default();
                let default = pos.get(1).cloned().unwrap_or(TemplateValue::None);
                let found = ctx.lookup_printer_object(&key);
                Ok(if found.is_defined() { found } else { default })
            }
            "keys" => {
                let keys = ctx
                    .list_printer_keys()
                    .into_iter()
                    .map(TemplateValue::Str)
                    .collect();
                Ok(TemplateValue::list(keys))
            }
            "values" => {
                let vals = ctx
                    .materialize_printer_entries()
                    .into_iter()
                    .map(|(_, v)| v)
                    .collect();
                Ok(TemplateValue::list(vals))
            }
            "items" => {
                let items = ctx
                    .materialize_printer_entries()
                    .into_iter()
                    .map(|(k, v)| TemplateValue::Tuple(vec![TemplateValue::Str(k), v]))
                    .collect();
                Ok(TemplateValue::list(items))
            }
            "copy" => Ok(TemplateValue::dict(ctx.materialize_printer_entries())),
            "update" => Err(TemplateError::Runtime {
                message: "Cannot mutate read-only printer status mapping".to_string(),
            }),
            other => Err(TemplateError::Runtime {
                message: format!("Unknown dict method '{}'", other),
            }),
        },
        TemplateValue::Dict(ref d) | TemplateValue::Namespace(ref d) => match method {
            "get" => {
                let key = pos
                    .first()
                    .map(|v| v.to_render_string())
                    .unwrap_or_default();
                let default = pos.get(1).cloned().unwrap_or(TemplateValue::None);
                let found = d
                    .lock()
                    .unwrap()
                    .iter()
                    .find(|(k, _)| k == &key)
                    .map(|(_, v)| v.clone());
                Ok(found.unwrap_or(default))
            }
            "keys" => {
                let keys: Vec<TemplateValue> = d
                    .lock()
                    .unwrap()
                    .iter()
                    .map(|(k, _)| TemplateValue::Str(k.clone()))
                    .collect();
                Ok(TemplateValue::list(keys))
            }
            "values" => {
                let vals: Vec<TemplateValue> = d
                    .lock()
                    .unwrap()
                    .iter()
                    .map(|(_, v)| v.clone())
                    .collect();
                Ok(TemplateValue::list(vals))
            }
            "items" => {
                let items: Vec<TemplateValue> = d
                    .lock()
                    .unwrap()
                    .iter()
                    .map(|(k, v)| {
                        TemplateValue::Tuple(vec![TemplateValue::Str(k.clone()), v.clone()])
                    })
                    .collect();
                Ok(TemplateValue::list(items))
            }
            "update" => {
                if let Some(TemplateValue::Dict(other) | TemplateValue::Namespace(other)) =
                    pos.first()
                {
                    let updates = other.lock().unwrap().clone();
                    let mut guard = d.lock().unwrap();
                    for (uk, uv) in updates {
                        if let Some(existing) = guard.iter_mut().find(|(k, _)| k == &uk) {
                            existing.1 = uv;
                        } else {
                            guard.push((uk, uv));
                        }
                    }
                }
                for (uk, uv) in kw {
                    let mut guard = d.lock().unwrap();
                    if let Some(existing) = guard.iter_mut().find(|(k, _)| k == uk) {
                        existing.1 = uv.clone();
                    } else {
                        guard.push((uk.clone(), uv.clone()));
                    }
                }
                Ok(TemplateValue::None)
            }
            "copy" => Ok(TemplateValue::dict(d.lock().unwrap().clone())),
            other => Err(TemplateError::Runtime {
                message: format!("Unknown dict method '{}'", other),
            }),
        },
        TemplateValue::List(ref l) => match method {
            "append" => {
                if let Some(v) = pos.first() {
                    l.lock().unwrap().push(v.clone());
                }
                Ok(TemplateValue::None)
            }
            "extend" => {
                if let Some(v) = pos.first() {
                    let extra = value_to_iterable_ctx(v, ctx)?;
                    l.lock().unwrap().extend(extra);
                }
                Ok(TemplateValue::None)
            }
            "index" => {
                let needle = pos.first().cloned().unwrap_or(TemplateValue::None);
                let guard = l.lock().unwrap();
                let idx = guard
                    .iter()
                    .position(|x| x.values_equal(&needle))
                    .ok_or_else(|| TemplateError::Runtime {
                        message: "Value not in list".to_string(),
                    })?;
                Ok(TemplateValue::Int(idx as i64))
            }
            "pop" => {
                let mut guard = l.lock().unwrap();
                if guard.is_empty() {
                    return Err(TemplateError::Runtime {
                        message: "pop from empty list".to_string(),
                    });
                }
                let idx = if let Some(arg) = pos.first() {
                    let raw = arg.to_i64().ok_or_else(|| TemplateError::Runtime {
                        message: "pop index must be an integer".to_string(),
                    })?;
                    resolve_seq_index(guard.len(), raw).ok_or_else(|| TemplateError::Runtime {
                        message: "pop index out of range".to_string(),
                    })?
                } else {
                    guard.len() - 1
                };
                Ok(guard.remove(idx))
            }
            other => Err(TemplateError::Runtime {
                message: format!("Unknown list method '{}'", other),
            }),
        },
        TemplateValue::Undefined => Ok(TemplateValue::Undefined),
        other => Err(TemplateError::Runtime {
            message: format!(
                "Method '{}' is not supported on {}",
                method,
                other.type_name()
            ),
        }),
    }
}

fn split_whitespace_n(s: &str, maxsplit: usize) -> Vec<String> {
    let mut out = Vec::new();
    let mut rest = s.trim_start();
    for _ in 0..maxsplit {
        if rest.is_empty() {
            return out;
        }
        if let Some(ws_idx) = rest.find(|c: char| c.is_ascii_whitespace()) {
            out.push(rest[..ws_idx].to_string());
            rest = rest[ws_idx..].trim_start();
        } else {
            out.push(rest.to_string());
            return out;
        }
    }
    if !rest.is_empty() {
        out.push(rest.to_string());
    }
    out
}

fn find_kw(kw: &[(String, TemplateValue)], key: &str) -> Option<TemplateValue> {
    kw.iter()
        .find(|(k, _)| k == key)
        .map(|(_, v)| v.clone())
}

fn convert_to_int(val: &TemplateValue, default: TemplateValue) -> TemplateValue {
    if let Some(i) = val.to_i64() {
        return TemplateValue::Int(i);
    }
    if let TemplateValue::Str(s) = val {
        if let Ok(f) = s.trim().parse::<f64>() {
            if f.is_finite() {
                return TemplateValue::Int(f as i64);
            }
        }
    }
    default
}

fn convert_to_float(val: &TemplateValue, default: TemplateValue) -> TemplateValue {
    if let Some(f) = val.to_f64() {
        if f.is_finite() {
            return TemplateValue::Float(f);
        }
    }
    default
}

// ============================================================================
// Jinja2 Built-in Filters
// ============================================================================

fn eval_filter(
    val: TemplateValue,
    name: &str,
    args: &CallArgs,
    ctx: &mut EvalContext<'_>,
) -> Result<TemplateValue, TemplateError> {
    let (pos, kw) = eval_call_args(args, ctx)?;
    match name {
        "default" | "d" => {
            let def_val = pos
                .first()
                .cloned()
                .or_else(|| find_kw(&kw, "default_value"))
                .unwrap_or_else(|| TemplateValue::Str(String::new()));
            let boolean = pos
                .get(1)
                .cloned()
                .or_else(|| find_kw(&kw, "boolean"))
                .is_some_and(|v| v.is_truthy());
            if !val.is_defined() || (boolean && !val.is_truthy()) {
                Ok(def_val)
            } else {
                Ok(val)
            }
        }
        "int" => {
            let def_val = pos
                .first()
                .cloned()
                .or_else(|| find_kw(&kw, "default"))
                .unwrap_or(TemplateValue::Int(0));
            Ok(convert_to_int(&val, def_val))
        }
        "float" => {
            let def_val = pos
                .first()
                .cloned()
                .or_else(|| find_kw(&kw, "default"))
                .unwrap_or(TemplateValue::Float(0.0));
            Ok(convert_to_float(&val, def_val))
        }
        "string" => Ok(TemplateValue::Str(val.to_render_string())),
        "abs" => filter_abs(val),
        "lower" => Ok(TemplateValue::Str(val.to_render_string().to_lowercase())),
        "upper" => Ok(TemplateValue::Str(val.to_render_string().to_uppercase())),
        "capitalize" => Ok(TemplateValue::Str(capitalize_str(&val.to_render_string()))),
        "title" => Ok(TemplateValue::Str(title_str(&val.to_render_string()))),
        "trim" => Ok(TemplateValue::Str(val.to_render_string().trim().to_string())),
        "length" | "count" => filter_length(&val, ctx),
        "first" => {
            let items = value_to_iterable_ctx(&val, ctx)?;
            Ok(items.into_iter().next().unwrap_or(TemplateValue::Undefined))
        }
        "last" => {
            let items = value_to_iterable_ctx(&val, ctx)?;
            Ok(items.into_iter().last().unwrap_or(TemplateValue::Undefined))
        }
        "join" => {
            let sep = pos
                .first()
                .cloned()
                .or_else(|| find_kw(&kw, "d"))
                .map(|v| v.to_render_string())
                .unwrap_or_default();
            let attr = pos.get(1).cloned().or_else(|| find_kw(&kw, "attribute"));
            let items = value_to_iterable_ctx(&val, ctx)?;
            let mut strs = Vec::with_capacity(items.len());
            for item in items {
                let target = if let Some(ref a) = attr {
                    lookup_attr_ctx(&item, &a.to_render_string(), ctx)
                } else {
                    item
                };
                strs.push(target.to_render_string());
            }
            Ok(TemplateValue::Str(strs.join(&sep)))
        }
        "replace" => {
            let s = val.to_render_string();
            let old = pos
                .first()
                .map(|v| v.to_render_string())
                .unwrap_or_default();
            let new = pos
                .get(1)
                .map(|v| v.to_render_string())
                .unwrap_or_default();
            if let Some(cnt) = pos
                .get(2)
                .cloned()
                .or_else(|| find_kw(&kw, "count"))
                .and_then(|v| v.to_i64())
            {
                if cnt >= 0 {
                    return Ok(TemplateValue::Str(s.replacen(&old, &new, cnt as usize)));
                }
            }
            Ok(TemplateValue::Str(s.replace(&old, &new)))
        }
        "round" => {
            let prec = pos
                .first()
                .cloned()
                .or_else(|| find_kw(&kw, "precision"))
                .and_then(|v| v.to_i64())
                .unwrap_or(0);
            let method = pos
                .get(1)
                .cloned()
                .or_else(|| find_kw(&kw, "method"))
                .map(|v| v.to_render_string())
                .unwrap_or_else(|| "common".to_string());
            filter_round(&val, prec, &method)
        }
        "min" => filter_min_max(&val, false, ctx),
        "max" => filter_min_max(&val, true, ctx),
        "sum" => {
            let attr = pos.first().cloned().or_else(|| find_kw(&kw, "attribute"));
            let start = pos
                .get(1)
                .cloned()
                .or_else(|| find_kw(&kw, "start"))
                .unwrap_or(TemplateValue::Int(0));
            let items = value_to_iterable_ctx(&val, ctx)?;
            let mut acc = start;
            for item in items {
                let v = match attr {
                    Some(ref a) if !a.is_none() => lookup_attr_ctx(&item, &a.to_render_string(), ctx),
                    _ => item,
                };
                acc = eval_binary_op(BinOp::Add, acc, v)?;
            }
            Ok(acc)
        }
        "map" => {
            let items = value_to_iterable_ctx(&val, ctx)?;
            if let Some(attr_val) = find_kw(&kw, "attribute") {
                let attr_name = attr_val.to_render_string();
                let default_val = find_kw(&kw, "default").unwrap_or(TemplateValue::Undefined);
                let mapped: Vec<TemplateValue> = items
                    .into_iter()
                    .map(|it| {
                        let got = lookup_attr_ctx(&it, &attr_name, ctx);
                        if got.is_defined() {
                            got
                        } else {
                            default_val.clone()
                        }
                    })
                    .collect();
                return Ok(TemplateValue::list(mapped));
            }
            let sub_filter = pos
                .first()
                .map(|v| v.to_render_string())
                .ok_or_else(|| TemplateError::Runtime {
                    message: "map() filter requires a filter name or attribute=...".to_string(),
                })?;
            let sub_args = CallArgs {
                positional: args.positional.iter().skip(1).cloned().collect(),
                keywords: args.keywords.clone(),
            };
            let mut mapped = Vec::with_capacity(items.len());
            for it in items {
                mapped.push(eval_filter(it, &sub_filter, &sub_args, ctx)?);
            }
            Ok(TemplateValue::list(mapped))
        }
        "list" => {
            let items = value_to_iterable_ctx(&val, ctx)?;
            Ok(TemplateValue::list(items))
        }
        "format" => {
            let fmt_str = val.to_render_string();
            if !kw.is_empty() && fmt_str.contains("%(") {
                let dict_arg = TemplateValue::dict(kw);
                Ok(TemplateValue::Str(printf_format(&fmt_str, &dict_arg)?))
            } else {
                let rhs = if pos.len() == 1 {
                    pos[0].clone()
                } else {
                    TemplateValue::Tuple(pos)
                };
                Ok(TemplateValue::Str(printf_format(&fmt_str, &rhs)?))
            }
        }
        other => Err(TemplateError::Runtime {
            message: format!("Unknown Jinja2 filter '{}'", other),
        }),
    }
}

fn filter_abs(val: TemplateValue) -> Result<TemplateValue, TemplateError> {
    match val {
        TemplateValue::Int(i) => Ok(TemplateValue::Int(i.wrapping_abs())),
        TemplateValue::Float(f) => Ok(TemplateValue::Float(f.abs())),
        other => match other.to_f64() {
            Some(f) => Ok(TemplateValue::Float(f.abs())),
            None => Err(TemplateError::Runtime {
                message: format!("abs() unsupported on {}", other.type_name()),
            }),
        },
    }
}

fn filter_length(
    val: &TemplateValue,
    ctx: &mut EvalContext<'_>,
) -> Result<TemplateValue, TemplateError> {
    let n = match val {
        TemplateValue::Undefined | TemplateValue::None => 0,
        TemplateValue::Str(s) => s.chars().count(),
        TemplateValue::List(l) => l.lock().unwrap().len(),
        TemplateValue::Tuple(t) => t.len(),
        TemplateValue::Dict(d) | TemplateValue::Namespace(d) => d.lock().unwrap().len(),
        TemplateValue::LazyPrinter => ctx.list_printer_keys().len(),
        other => {
            return Err(TemplateError::Runtime {
                message: format!("length unsupported on {}", other.type_name()),
            });
        }
    };
    Ok(TemplateValue::Int(n as i64))
}

fn filter_round(
    val: &TemplateValue,
    precision: i64,
    method: &str,
) -> Result<TemplateValue, TemplateError> {
    let f = val.to_f64().unwrap_or(0.0);
    let factor = 10_f64.powi(precision.clamp(-15, 15) as i32);
    let scaled = f * factor;
    let rounded_scaled = match method {
        "ceil" => scaled.ceil(),
        "floor" => scaled.floor(),
        _ => scaled.round(),
    };
    let result = rounded_scaled / factor;
    // Note: Jinja2's `round` filter always returns `float` (matching Python Jinja2 `do_round`,
    // which macro authors commonly follow with `|int`), while keeping clean representation.
    Ok(TemplateValue::Float(result))
}

fn filter_min_max(
    val: &TemplateValue,
    is_max: bool,
    ctx: &mut EvalContext<'_>,
) -> Result<TemplateValue, TemplateError> {
    let items = value_to_iterable_ctx(val, ctx)?;
    let mut iter = items.into_iter();
    let Some(mut best) = iter.next() else {
        return Ok(TemplateValue::Undefined);
    };
    for item in iter {
        let ord = item.compare_ord(&best)?;
        if (is_max && ord == Ordering::Greater) || (!is_max && ord == Ordering::Less) {
            best = item;
        }
    }
    Ok(best)
}

fn capitalize_str(s: &str) -> String {
    let mut chars = s.chars();
    match chars.next() {
        None => String::new(),
        Some(first) => first.to_uppercase().collect::<String>() + &chars.as_str().to_lowercase(),
    }
}

fn title_str(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let mut new_word = true;
    for ch in s.chars() {
        if ch.is_alphabetic() {
            if new_word {
                out.extend(ch.to_uppercase());
                new_word = false;
            } else {
                out.extend(ch.to_lowercase());
            }
        } else {
            out.push(ch);
            new_word = true;
        }
    }
    out
}

// ============================================================================
// Python `%` Printf & `.format()` String Formatting
// ============================================================================

fn printf_format(fmt_str: &str, rhs: &TemplateValue) -> Result<String, TemplateError> {
    let positional: Vec<TemplateValue> = match rhs {
        TemplateValue::Tuple(items) => items.clone(),
        other => vec![other.clone()],
    };
    let mut arg_idx = 0usize;
    let bytes = fmt_str.as_bytes();
    let len = bytes.len();
    let mut i = 0usize;
    let mut out = String::with_capacity(len + 16);

    while i < len {
        if bytes[i] != b'%' {
            let ch = fmt_str[i..].chars().next().unwrap();
            out.push(ch);
            i += ch.len_utf8();
            continue;
        }
        i += 1;
        if i >= len {
            out.push('%');
            break;
        }
        if bytes[i] == b'%' {
            out.push('%');
            i += 1;
            continue;
        }

        // Optional `%(mapping_key)`
        let mut map_key: Option<&str> = None;
        if bytes[i] == b'(' {
            let start = i + 1;
            if let Some(rel_end) = fmt_str[start..].find(')') {
                map_key = Some(&fmt_str[start..start + rel_end]);
                i = start + rel_end + 1;
            }
        }

        let mut left_align = false;
        let mut plus_sign = false;
        let mut space_sign = false;
        let mut zero_pad = false;
        while i < len {
            match bytes[i] {
                b'-' => left_align = true,
                b'+' => plus_sign = true,
                b' ' => space_sign = true,
                b'0' => zero_pad = true,
                b'#' => {}
                _ => break,
            }
            i += 1;
        }

        let mut width: usize = 0;
        if i < len && bytes[i] == b'*' {
            width = positional
                .get(arg_idx)
                .and_then(|v| v.to_i64())
                .unwrap_or(0)
                .unsigned_abs() as usize;
            arg_idx += 1;
            i += 1;
        } else {
            let w_start = i;
            while i < len && bytes[i].is_ascii_digit() {
                i += 1;
            }
            if i > w_start {
                width = fmt_str[w_start..i].parse::<usize>().unwrap_or(0);
            }
        }

        let mut precision: Option<usize> = None;
        if i < len && bytes[i] == b'.' {
            i += 1;
            if i < len && bytes[i] == b'*' {
                precision = Some(
                    positional
                        .get(arg_idx)
                        .and_then(|v| v.to_i64())
                        .unwrap_or(0)
                        .max(0) as usize,
                );
                arg_idx += 1;
                i += 1;
            } else {
                let p_start = i;
                while i < len && bytes[i].is_ascii_digit() {
                    i += 1;
                }
                precision = Some(fmt_str[p_start..i].parse::<usize>().unwrap_or(0));
            }
        }

        if i < len && matches!(bytes[i], b'h' | b'l' | b'L') {
            i += 1;
        }

        if i >= len {
            return Err(TemplateError::Runtime {
                message: format!("Incomplete '%' format specifier in {:?}", fmt_str),
            });
        }
        let spec = bytes[i] as char;
        i += 1;

        let val = if let Some(k) = map_key {
            lookup_attr(rhs, k)
        } else {
            let v = positional
                .get(arg_idx)
                .cloned()
                .ok_or_else(|| TemplateError::Runtime {
                    message: format!("Not enough arguments for format string {:?}", fmt_str),
                })?;
            arg_idx += 1;
            v
        };

        let formatted = format_single_spec(
            &val,
            spec,
            width,
            precision,
            left_align,
            plus_sign,
            space_sign,
            zero_pad,
        )?;
        out.push_str(&formatted);
    }

    Ok(out)
}

#[allow(clippy::too_many_arguments)]
fn format_single_spec(
    val: &TemplateValue,
    spec: char,
    width: usize,
    precision: Option<usize>,
    left_align: bool,
    plus_sign: bool,
    space_sign: bool,
    zero_pad: bool,
) -> Result<String, TemplateError> {
    let raw = match spec {
        's' => {
            let mut s = val.to_render_string();
            if let Some(p) = precision {
                s = s.chars().take(p).collect();
            }
            return Ok(pad_field(&s, width, left_align, ' '));
        }
        'r' => {
            let mut s = val.to_repr_string();
            if let Some(p) = precision {
                s = s.chars().take(p).collect();
            }
            return Ok(pad_field(&s, width, left_align, ' '));
        }
        'd' | 'i' | 'u' => {
            let n = val
                .to_i64()
                .or_else(|| val.to_f64().map(|f| f as i64))
                .ok_or_else(|| TemplateError::Runtime {
                    message: format!("Format '%{}' requires a number, got {}", spec, val.type_name()),
                })?;
            let sign = if n < 0 {
                "-"
            } else if plus_sign {
                "+"
            } else if space_sign {
                " "
            } else {
                ""
            };
            let mut digits = n.unsigned_abs().to_string();
            if let Some(p) = precision {
                while digits.len() < p {
                    digits.insert(0, '0');
                }
            }
            return Ok(pad_numeric(sign, &digits, width, left_align, zero_pad));
        }
        'x' | 'X' => {
            let n = val.to_i64().unwrap_or(0);
            let sign = if n < 0 { "-" } else { "" };
            let digits = if spec == 'X' {
                format!("{:X}", n.unsigned_abs())
            } else {
                format!("{:x}", n.unsigned_abs())
            };
            return Ok(pad_numeric(sign, &digits, width, left_align, zero_pad));
        }
        'o' => {
            let n = val.to_i64().unwrap_or(0);
            let sign = if n < 0 { "-" } else { "" };
            let digits = format!("{:o}", n.unsigned_abs());
            return Ok(pad_numeric(sign, &digits, width, left_align, zero_pad));
        }
        'f' | 'F' => {
            let f = val.to_f64().ok_or_else(|| TemplateError::Runtime {
                message: format!("Format '%{}' requires a float, got {}", spec, val.type_name()),
            })?;
            let prec = precision.unwrap_or(6);
            let sign = if f.is_sign_negative() {
                "-"
            } else if plus_sign {
                "+"
            } else if space_sign {
                " "
            } else {
                ""
            };
            let digits = format!("{:.*}", prec, f.abs());
            return Ok(pad_numeric(sign, &digits, width, left_align, zero_pad));
        }
        'e' | 'E' => {
            let f = val.to_f64().unwrap_or(0.0);
            let prec = precision.unwrap_or(6);
            if spec == 'E' {
                format!("{:.*E}", prec, f)
            } else {
                format!("{:.*e}", prec, f)
            }
        }
        'g' | 'G' => {
            let f = val.to_f64().unwrap_or(0.0);
            let prec = precision.unwrap_or(6).max(1);
            let formatted = format!("{:.*}", prec.saturating_sub(1), f);
            if formatted.contains('.') {
                formatted
                    .trim_end_matches('0')
                    .trim_end_matches('.')
                    .to_string()
            } else {
                formatted
            }
        }
        'c' => {
            if let Some(i) = val.to_i64() {
                char::from_u32(i as u32).unwrap_or('\u{FFFD}').to_string()
            } else {
                val.to_render_string().chars().next().unwrap_or(' ').to_string()
            }
        }
        other => {
            return Err(TemplateError::Runtime {
                message: format!("Unsupported '%' format specifier '{}'", other),
            });
        }
    };

    Ok(pad_field(&raw, width, left_align, if zero_pad { '0' } else { ' ' }))
}

fn pad_field(s: &str, width: usize, left_align: bool, pad_ch: char) -> String {
    let char_len = s.chars().count();
    if char_len >= width {
        return s.to_string();
    }
    let pad: String = std::iter::repeat_n(pad_ch, width - char_len).collect();
    if left_align {
        format!("{s}{pad}")
    } else {
        format!("{pad}{s}")
    }
}

fn pad_numeric(
    sign: &str,
    digits: &str,
    width: usize,
    left_align: bool,
    zero_pad: bool,
) -> String {
    let total_len = sign.len() + digits.len();
    if total_len >= width {
        return format!("{sign}{digits}");
    }
    let pad_count = width - total_len;
    if left_align {
        let pad: String = std::iter::repeat_n(' ', pad_count).collect();
        format!("{sign}{digits}{pad}")
    } else if zero_pad {
        let pad: String = std::iter::repeat_n('0', pad_count).collect();
        format!("{sign}{pad}{digits}")
    } else {
        let pad: String = std::iter::repeat_n(' ', pad_count).collect();
        format!("{pad}{sign}{digits}")
    }
}

fn python_brace_format(
    fmt_str: &str,
    pos: &[TemplateValue],
    kw: &[(String, TemplateValue)],
) -> Result<String, TemplateError> {
    let bytes = fmt_str.as_bytes();
    let len = bytes.len();
    let mut i = 0usize;
    let mut auto_idx = 0usize;
    let mut out = String::with_capacity(len + 16);

    while i < len {
        if bytes[i] == b'{' {
            if i + 1 < len && bytes[i + 1] == b'{' {
                out.push('{');
                i += 2;
                continue;
            }
            let close = fmt_str[i + 1..]
                .find('}')
                .map(|r| i + 1 + r)
                .ok_or_else(|| TemplateError::Runtime {
                    message: "Unclosed '{' in str.format()".to_string(),
                })?;
            let field = &fmt_str[i + 1..close];
            let (name_part, spec_part) = match field.split_once(':') {
                Some((n, sp)) => (n.trim(), Some(sp)),
                None => (field.trim(), None),
            };
            let val = if name_part.is_empty() {
                let v = pos.get(auto_idx).cloned().unwrap_or(TemplateValue::Undefined);
                auto_idx += 1;
                v
            } else if let Ok(idx) = name_part.parse::<usize>() {
                pos.get(idx).cloned().unwrap_or(TemplateValue::Undefined)
            } else {
                find_kw(kw, name_part).unwrap_or(TemplateValue::Undefined)
            };

            if let Some(sp) = spec_part {
                let fake_printf = format!("%{}", sp);
                out.push_str(&printf_format(&fake_printf, &val)?);
            } else {
                out.push_str(&val.to_render_string());
            }
            i = close + 1;
        } else if bytes[i] == b'}' && i + 1 < len && bytes[i + 1] == b'}' {
            out.push('}');
            i += 2;
        } else {
            let ch = fmt_str[i..].chars().next().unwrap();
            out.push(ch);
            i += ch.len_utf8();
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::KlipperConfig;
    use serde_json::json;
    use std::path::PathBuf;

    fn repo_root() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .expect("workspace root")
            .to_path_buf()
    }

    fn compile_all_templates_in_cfg(cfg: &KlipperConfig, label: &str) -> usize {
        let mut compiled_count = 0usize;
        for sec in cfg.sections() {
            if sec.starts_with("gcode_macro ") {
                for (var_key, var_raw) in cfg.options_with_prefix(sec, "variable_") {
                    parse_python_literal(var_raw).unwrap_or_else(|e| {
                        panic!(
                            "Failed to parse Python literal [{}] {} = {:?} in {}: {}",
                            sec, var_key, var_raw, label, e
                        )
                    });
                }
            }
            for opt in cfg.options(sec).unwrap_or_default() {
                if opt == "gcode" || opt.ends_with("_gcode") {
                    let raw = cfg.get_multiline(sec, opt).unwrap();
                    CompiledTemplate::compile(raw).unwrap_or_else(|e| {
                        panic!(
                            "Failed to compile template [{}] {} in {}: {}\n--- SOURCE ---\n{}",
                            sec, opt, label, e, raw
                        )
                    });
                    compiled_count += 1;
                }
            }
        }
        compiled_count
    }

    #[test]
    fn compiles_every_macro_delayed_gcode_and_homing_override_across_repo_configs() {
        let root = repo_root();
        let cfg_files = [
            "config/mainline_stage2_k2plus.cfg",
            "config/mainline_stage2.cfg",
            "config/ORCA-K2-PROFILE.cfg",
            "config/k2plus-overrides.example.cfg",
            "tools/pa/pa_cal.cfg",
        ];

        let mut total_templates = 0usize;
        for rel in cfg_files {
            let path = root.join(rel);
            let cfg = KlipperConfig::load(&path)
                .unwrap_or_else(|e| panic!("load {}: {}", path.display(), e));
            let count = compile_all_templates_in_cfg(&cfg, rel);
            total_templates += count;
        }

        assert!(
            total_templates >= 180,
            "Expected >= 180 compiled real Klipper templates, got {}",
            total_templates
        );
    }

    fn build_dry_run_printer_state(cfg: &KlipperConfig) -> TemplateValue {
        let mut root_entries: Vec<(String, TemplateValue)> = vec![
            ("configfile".to_string(), TemplateValue::from_json(&cfg.get_status())),
            (
                "pause_resume".to_string(),
                TemplateValue::from_json(&json!({ "is_paused": false })),
            ),
            (
                "idle_timeout".to_string(),
                TemplateValue::from_json(&json!({ "state": "Idle", "printing_time": 0.0 })),
            ),
            (
                "print_stats".to_string(),
                TemplateValue::from_json(&json!({
                    "state": "standby",
                    "filename": "",
                    "total_duration": 0.0,
                    "print_duration": 0.0,
                    "filament_used": 0.0,
                })),
            ),
            (
                "virtual_sdcard".to_string(),
                TemplateValue::from_json(&json!({
                    "is_active": false,
                    "progress": 0.0,
                    "file_position": 0,
                    "file_size": 0,
                })),
            ),
            (
                "toolhead".to_string(),
                TemplateValue::from_json(&json!({
                    "homed_axes": "xyz",
                    "position": [175.0, 175.0, 10.0, 0.0],
                    "axis_minimum": [-5.0, -5.0, -5.0, 0.0],
                    "axis_maximum": [355.0, 360.0, 350.0, 0.0],
                    "max_velocity": 800.0,
                    "max_accel": 30000.0,
                    "minimum_cruise_ratio": 0.0,
                    "square_corner_velocity": 8.0,
                    "extruder": "extruder",
                })),
            ),
            (
                "gcode_move".to_string(),
                TemplateValue::from_json(&json!({
                    "speed_factor": 1.0,
                    "extrude_factor": 1.0,
                    "absolute_coordinates": true,
                    "absolute_extrude": false,
                    "homing_origin": [0.0, 0.0, 0.0, 0.0],
                    "position": [175.0, 175.0, 10.0, 0.0],
                    "gcode_position": [175.0, 175.0, 10.0, 0.0],
                })),
            ),
            (
                "extruder".to_string(),
                TemplateValue::from_json(&json!({
                    "temperature": 215.0,
                    "target": 220.0,
                    "power": 0.4,
                    "can_extrude": true,
                    "pressure_advance": 0.04,
                    "smooth_time": 0.04,
                })),
            ),
            (
                "heater_bed".to_string(),
                TemplateValue::from_json(&json!({
                    "temperature": 60.0,
                    "target": 60.0,
                    "power": 0.3,
                })),
            ),
            (
                "heater_generic chamber_heater".to_string(),
                TemplateValue::from_json(&json!({
                    "temperature": 32.0,
                    "target": 0.0,
                    "power": 0.0,
                })),
            ),
            (
                "temperature_sensor chamber_temperature".to_string(),
                TemplateValue::from_json(&json!({ "temperature": 32.0 })),
            ),
            (
                "fan".to_string(),
                TemplateValue::from_json(&json!({ "speed": 0.5 })),
            ),
            (
                "fan_generic auxiliary_fan".to_string(),
                TemplateValue::from_json(&json!({ "speed": 0.25 })),
            ),
            (
                "fan_generic exhaust_fan".to_string(),
                TemplateValue::from_json(&json!({ "speed": 0.0 })),
            ),
            (
                "filament_switch_sensor filament_sensor".to_string(),
                TemplateValue::from_json(&json!({
                    "filament_detected": true,
                    "enabled": true,
                })),
            ),
            (
                "exclude_object".to_string(),
                TemplateValue::from_json(&json!({
                    "objects": [],
                    "current_object": null,
                    "excluded_objects": [],
                })),
            ),
            (
                "bed_mesh".to_string(),
                TemplateValue::from_json(&json!({
                    "profile_name": "default",
                    "mesh_min": [10.0, 10.0],
                    "mesh_max": [340.0, 340.0],
                    "probed_matrix": [[0.0, 0.01], [-0.01, 0.02]],
                })),
            ),
            (
                "k2_cfs".to_string(),
                TemplateValue::from_json(&json!({
                    "online": false,
                    "cfs_fitted": false,
                    "active_slot": "",
                    "change_pending": false,
                })),
            ),
            (
                "hark_cfs_slots".to_string(),
                TemplateValue::from_json(&json!({
                    "slots": {},
                    "tool_map": {"0": "E", "1": "B", "2": "C", "3": "D"},
                    "external": {
                        "material": "PLA",
                        "nozzle_temp": 220,
                        "bed_temp": 60,
                        "pa": 0.04,
                        "flow_ratio": 1.0,
                        "max_volumetric_speed": 18.0,
                    },
                })),
            ),
            (
                "prtouch_mainline".to_string(),
                TemplateValue::from_json(&json!({
                    "last_z": 0.0,
                    "scrub_contact_drop": 0.0,
                    "scrub_contact_after": 0.0,
                })),
            ),
        ];

        // Load every `[gcode_macro <name>]`'s `variable_*` values into `printer["gcode_macro <name>"]`!
        for sec in cfg.sections_with_prefix("gcode_macro ") {
            let mut vars = Vec::new();
            for (opt, raw) in cfg.options_with_prefix(sec, "variable_") {
                let var_name = opt.trim_start_matches("variable_").to_string();
                let val = parse_python_literal(raw).expect("valid variable literal");
                vars.push((var_name, val));
            }
            root_entries.push((sec.to_string(), TemplateValue::dict(vars)));
        }

        TemplateValue::dict(root_entries)
    }

    #[test]
    fn executes_m141_pause_resume_cancel_print_and_start_print_from_k2plus_cfg() {
        let root = repo_root();
        let cfg =
            KlipperConfig::load(root.join("config/mainline_stage2_k2plus.cfg")).expect("load cfg");
        let printer = build_dry_run_printer_state(&cfg);
        let mut actions = CollectedActions::default();

        // 1. M141 S55 -> sets chamber target & chamber heater / fan commands
        let m141 = CompiledTemplate::compile(cfg.get_multiline("gcode_macro M141", "gcode").unwrap())
            .unwrap();
        let mut ctx = EvalContext::new(
            printer.clone(),
            TemplateValue::from_json(&json!({ "S": "55" })),
            "S55",
            &mut actions,
        );
        let m141_lines = m141.render_gcode_lines(&mut ctx).unwrap();
        assert!(
            m141_lines.iter().any(|l| l.contains("55")),
            "M141 S55 should emit target 55 lines, got: {:?}",
            m141_lines
        );

        // 2. PAUSE -> saves targets via SET_GCODE_VARIABLE, calls PAUSE_BASE, retracts, lifts Z+2 to 12.0 & parks!
        let pause =
            CompiledTemplate::compile(cfg.get_multiline("gcode_macro PAUSE", "gcode").unwrap())
                .unwrap();
        let mut ctx = EvalContext::new(
            printer.clone(),
            TemplateValue::dict(Vec::new()),
            "",
            &mut actions,
        );
        let pause_lines = pause.render_gcode_lines(&mut ctx).unwrap();
        assert!(
            pause_lines.contains(&"PAUSE_BASE".to_string()),
            "PAUSE must invoke PAUSE_BASE: {:?}",
            pause_lines
        );
        assert!(
            pause_lines.iter().any(|l| l.starts_with("SET_GCODE_VARIABLE MACRO=PAUSE VARIABLE=extruder_target VALUE=220")),
            "PAUSE must record extruder_target: {:?}",
            pause_lines
        );
        assert!(
            pause_lines.iter().any(|l| l.starts_with("G1 Z12")),
            "PAUSE must lift Z from 10.0 to 12.0 via Coord.z: {:?}",
            pause_lines
        );

        // Simulate SET_GCODE_VARIABLE mutating `printer["gcode_macro PAUSE"]` and `pause_resume.is_paused = true`
        if let TemplateValue::Dict(ref root_map) = printer {
            let mut guard = root_map.lock().unwrap();
            if let Some((_, pr)) = guard.iter_mut().find(|(k, _)| k == "pause_resume") {
                *pr = TemplateValue::from_json(&json!({ "is_paused": true }));
            }
            if let Some((_, TemplateValue::Dict(ref pvars))) =
                guard.iter().find(|(k, _)| k == "gcode_macro PAUSE")
            {
                let mut pv = pvars.lock().unwrap();
                for (k, v) in [
                    ("extruder_target", TemplateValue::Float(220.0)),
                    ("bed_target", TemplateValue::Float(60.0)),
                    ("part_fan", TemplateValue::Float(0.5)),
                    ("aux_fan", TemplateValue::Float(0.25)),
                    ("retracted", TemplateValue::Int(1)),
                ] {
                    if let Some(entry) = pv.iter_mut().find(|(ek, _)| ek == k) {
                        entry.1 = v;
                    } else {
                        pv.push((k.to_string(), v));
                    }
                }
            }
        }

        // 3. RESUME -> restores temperatures, fans, unretracts, and invokes RESUME_BASE!
        let resume =
            CompiledTemplate::compile(cfg.get_multiline("gcode_macro RESUME", "gcode").unwrap())
                .unwrap();
        let mut ctx = EvalContext::new(
            printer.clone(),
            TemplateValue::dict(Vec::new()),
            "",
            &mut actions,
        );
        let resume_lines = resume.render_gcode_lines(&mut ctx).unwrap();
        assert!(
            resume_lines.iter().any(|l| l.contains("RESUME_BASE")),
            "RESUME must invoke RESUME_BASE: {:?}",
            resume_lines
        );

        // 4. CANCEL_PRINT -> cancels cleanly and invokes CANCEL_PRINT_BASE!
        let cancel = CompiledTemplate::compile(
            cfg.get_multiline("gcode_macro CANCEL_PRINT", "gcode")
                .unwrap(),
        )
        .unwrap();
        let mut ctx = EvalContext::new(
            printer.clone(),
            TemplateValue::dict(Vec::new()),
            "",
            &mut actions,
        );
        let cancel_lines = cancel.render_gcode_lines(&mut ctx).unwrap();
        assert!(
            cancel_lines
                .iter()
                .any(|l| l.contains("CANCEL_PRINT_BASE") || l.contains("END_PRINT")),
            "CANCEL_PRINT rendered unexpected lines: {:?}",
            cancel_lines
        );

        // 5. START_PRINT dry-run context -> renders homing, heating, mesh, and prime G-code!
        let start_print = CompiledTemplate::compile(
            cfg.get_multiline("gcode_macro START_PRINT", "gcode")
                .unwrap(),
        )
        .unwrap();
        let mut ctx = EvalContext::new(
            printer.clone(),
            TemplateValue::from_json(&json!({
                "EXTRUDER_TEMP": "220",
                "BED_TEMP": "60",
                "CHAMBER_TEMP": "0",
                "MATERIAL": "PLA",
            })),
            "EXTRUDER_TEMP=220 BED_TEMP=60 CHAMBER_TEMP=0 MATERIAL=PLA",
            &mut actions,
        );
        let start_lines = start_print.render_gcode_lines(&mut ctx).unwrap();
        assert!(
            start_lines.len() >= 10,
            "START_PRINT should render full startup G-code sequence, got: {:?}",
            start_lines
        );
        assert!(
            start_lines.iter().any(|l| l.contains("140") || l.contains("220")),
            "START_PRINT should include nozzle temperature commands: {:?}",
            start_lines
        );
        assert!(
            start_lines.iter().any(|l| l.contains("BED_MESH") || l.contains("G28")),
            "START_PRINT should include homing / bed mesh commands: {:?}",
            start_lines
        );
    }

    #[test]
    fn supports_double_braces_whitespace_trim_namespace_and_remote_actions() {
        let tpl = CompiledTemplate::compile(
            "{% set ns = namespace(total=0) -%}\n\
             {% for k, v in items.items() -%}\n\
               {% set ns.total = ns.total + v %}\n\
               {{ k|upper }}={{ \"%.2f\" % v }};\n\
             {%- endfor %}\n\
             SUM={ns.total}\n\
             { action_call_remote_method('notify_test', total=ns.total) }",
        )
        .unwrap();

        let mut actions = CollectedActions::default();
        let mut ctx = EvalContext::empty(&mut actions);
        ctx.set_global(
            "items",
            TemplateValue::dict(vec![
                ("a".to_string(), TemplateValue::Int(2)),
                ("b".to_string(), TemplateValue::Float(3.5)),
            ]),
        );

        let rendered = tpl.render(&mut ctx).unwrap();
        assert!(rendered.contains("A=2.00;"));
        assert!(rendered.contains("B=3.50;"));
        assert!(rendered.contains("SUM=5.5"));
        assert_eq!(actions.remote_calls.len(), 1);
        assert_eq!(actions.remote_calls[0].0, "notify_test");
        assert_eq!(
            actions.remote_calls[0].1,
            vec![("total".to_string(), TemplateValue::Float(5.5))]
        );
    }

    #[test]
    fn executes_start_print_adaptive_mesh_unload_filament_timelapse_and_hark_tool() {
        let root = repo_root();
        let cfg =
            KlipperConfig::load(root.join("config/mainline_stage2_k2plus.cfg")).expect("load cfg");
        let printer = build_dry_run_printer_state(&cfg);
        let mut actions = CollectedActions::default();

        // Populate `exclude_object.objects` with a model polygon + CFS `tool_map` `"T2": "C"`
        // so `START_PRINT` exercises full adaptive mesh math (`TOWER_W=35`) and `_HARK_TOOL`
        // exercises `"ABCD".index(slot)`!
        if let TemplateValue::Dict(ref root_map) = printer {
            let mut guard = root_map.lock().unwrap();
            if let Some((_, eo)) = guard.iter_mut().find(|(k, _)| k == "exclude_object") {
                *eo = TemplateValue::from_json(&json!({
                    "objects": [
                        {
                            "name": "cube",
                            "polygon": [[100.0, 100.0], [160.0, 100.0], [160.0, 160.0], [100.0, 160.0]]
                        }
                    ],
                    "current_object": null,
                    "excluded_objects": [],
                }));
            }
            if let Some((_, cfs)) = guard.iter_mut().find(|(k, _)| k == "k2_cfs") {
                *cfs = TemplateValue::from_json(&json!({
                    "online": true,
                    "fitted": false,
                    "cfs_fitted": false,
                    "active_slot": "",
                    "change_pending": false,
                }));
            }
            if let Some((_, slots)) = guard.iter_mut().find(|(k, _)| k == "hark_cfs_slots") {
                *slots = TemplateValue::from_json(&json!({
                    "slots": {},
                    "tool_map": {"T0": "A", "T1": "B", "T2": "C", "T3": "D"},
                    "tool_map_external": false,
                }));
            }
        }

        // 1. START_PRINT with TOWER_W=35 & polygon -> computes adaptive mesh bounds & probe counts!
        let start_print = CompiledTemplate::compile(
            cfg.get_multiline("gcode_macro START_PRINT", "gcode")
                .unwrap(),
        )
        .unwrap();
        let mut ctx = EvalContext::new(
            printer.clone(),
            TemplateValue::from_json(&json!({
                "EXTRUDER_TEMP": "220",
                "BED_TEMP": "60",
                "CHAMBER_TEMP": "0",
                "MATERIAL": "PLA",
                "TOWER_W": "35",
                "TOWER_X": "200",
                "TOWER_Y": "200",
            })),
            "EXTRUDER_TEMP=220 BED_TEMP=60 TOWER_W=35 TOWER_X=200 TOWER_Y=200",
            &mut actions,
        );
        let start_lines = start_print.render_gcode_lines(&mut ctx).unwrap();
        assert!(
            start_lines
                .iter()
                .any(|l| l.contains("MESH_MIN=") && l.contains("PROBE_COUNT=")),
            "Expected START_PRINT adaptive mesh calculation, got: {:?}",
            start_lines
        );

        // 2. UNLOAD_FILAMENT (`fitted=false` rear-spool path) wraps `_UNLOAD_FILAMENT_RUN`
        //    via `RUN_SAFE`, and `_UNLOAD_FILAMENT_RUN` emits `CFS_PURGE_RETURN CONFIRM=1` + `F360`!
        let unload = CompiledTemplate::compile(
            cfg.get_multiline("gcode_macro UNLOAD_FILAMENT", "gcode")
                .unwrap(),
        )
        .unwrap();
        let mut ctx = EvalContext::new(
            printer.clone(),
            TemplateValue::from_json(&json!({ "SLOT": "E" })),
            "SLOT=E",
            &mut actions,
        );
        let unload_lines = unload.render_gcode_lines(&mut ctx).unwrap();
        assert!(
            unload_lines
                .iter()
                .any(|l| l.contains("RUN_SAFE RUN=_UNLOAD_FILAMENT_RUN FINALLY=_UNLOAD_FILAMENT_DONE")),
            "UNLOAD_FILAMENT must wrap body with RUN_SAFE, got: {:?}",
            unload_lines
        );
        let unload_run = CompiledTemplate::compile(
            cfg.get_multiline("gcode_macro _UNLOAD_FILAMENT_RUN", "gcode")
                .unwrap(),
        )
        .unwrap();
        let mut ctx_run = EvalContext::new(
            printer.clone(),
            TemplateValue::from_json(&json!({ "TEMP": "240", "ACCEL": "5000" })),
            "TEMP=240 ACCEL=5000",
            &mut actions,
        );
        let unload_run_lines = unload_run.render_gcode_lines(&mut ctx_run).unwrap();
        assert!(
            unload_run_lines.iter().any(|l| l.contains("F360")),
            "_UNLOAD_FILAMENT_RUN must compute numeric F360 (6 * 60), got: {:?}",
            unload_run_lines
        );
        assert!(
            unload_run_lines.iter().any(|l| l.contains("CFS_PURGE_RETURN CONFIRM=1")),
            "_UNLOAD_FILAMENT_RUN must exit chute cleanly before cutter move, got: {:?}",
            unload_run_lines
        );

        // 3. _SET_TIMELAPSE_SETUP -> emits `SET_GCODE_VARIABLE ... VALUE="{tl.park}"` with single-quoted keys
        //    that parse cleanly through `gcode::parse_gcode_line` AND `parse_python_literal`!
        let tl_setup = CompiledTemplate::compile(
            cfg.get_multiline("gcode_macro _SET_TIMELAPSE_SETUP", "gcode")
                .unwrap(),
        )
        .unwrap();
        let mut ctx = EvalContext::new(
            printer.clone(),
            TemplateValue::from_json(&json!({
                "ENABLE": "True",
                "PARK_ENABLE": "True",
                "PARK_POS": "back_left",
                "PARK_TIME": "0.2",
            })),
            "ENABLE=True PARK_ENABLE=True PARK_POS=back_left PARK_TIME=0.2",
            &mut actions,
        );
        let tl_lines = tl_setup.render_gcode_lines(&mut ctx).unwrap();
        assert!(!tl_lines.is_empty());
        for line in &tl_lines {
            let parsed = crate::gcode::parse_gcode_line(line)
                .unwrap_or_else(|e| panic!("Failed to parse _SET_TIMELAPSE_SETUP line {:?}: {}", line, e))
                .expect("non-empty gcode command");
            if parsed.command == "SET_GCODE_VARIABLE" {
                let var_name = parsed.get_str("VARIABLE").unwrap();
                let val_raw = parsed.get_str("VALUE").unwrap();
                let val = parse_python_literal(val_raw).unwrap_or_else(|e| {
                    panic!("Invalid Python literal VALUE={:?} in {:?}: {}", val_raw, line, e)
                });
                if matches!(var_name, "park" | "speed" | "extruder" | "macro") {
                    assert!(matches!(val, TemplateValue::Dict(_)));
                }
            }
        }

        // 4. _HARK_TOOL (`cfs.fitted=true`, `T=2` -> `slot="C"` -> `"ABCD".index("C")` == `2` -> `M8802`)!
        if let TemplateValue::Dict(ref root_map) = printer {
            let mut guard = root_map.lock().unwrap();
            if let Some((_, cfs)) = guard.iter_mut().find(|(k, _)| k == "k2_cfs") {
                *cfs = TemplateValue::from_json(&json!({
                    "online": true,
                    "fitted": true,
                    "cfs_fitted": true,
                    "active_slot": "A",
                    "change_pending": false,
                }));
            }
        }
        let hark_tool = CompiledTemplate::compile(
            cfg.get_multiline("gcode_macro _HARK_TOOL", "gcode")
                .unwrap(),
        )
        .unwrap();
        let mut ctx = EvalContext::new(
            printer,
            TemplateValue::from_json(&json!({ "T": "2" })),
            "T=2",
            &mut actions,
        );
        let tool_lines = hark_tool.render_gcode_lines(&mut ctx).unwrap();
        assert!(
            tool_lines.contains(&"M8802".to_string()),
            "_HARK_TOOL T=2 with slot C must emit M8802 via str.index(), got: {:?}",
            tool_lines
        );
    }

    #[test]
    fn test_template_bug11_edge_cases_filters_methods_and_control_flow() {
        let eval = |src: &str, vars: serde_json::Value| -> Result<String, TemplateError> {
            let tpl = CompiledTemplate::compile(src)?;
            let mut actions = CollectedActions::default();
            let mut ctx = EvalContext::new(
                TemplateValue::from_json(&vars),
                TemplateValue::from_json(&json!({})),
                "",
                &mut actions,
            );
            tpl.render(&mut ctx)
        };

        // Bug #11 regressions: no panic on i64::MIN // -1, i64::MIN % -1, divisibleby(-1), huge range/slice steps
        let min_vars = json!({ "min_i": i64::MIN, "max_i": i64::MAX });
        assert!(eval("{{ printer.min_i // -1 }}", min_vars.clone()).is_err());
        assert_eq!(eval("{{ printer.min_i % -1 }}", min_vars.clone()).unwrap(), "0");
        assert_eq!(
            eval("{{ printer.min_i is divisibleby(-1) }}", min_vars.clone()).unwrap(),
            "True"
        );
        assert_eq!(
            eval("{{ range(0, 10, printer.max_i)|length }}", min_vars.clone()).unwrap(),
            "1"
        );
        assert_eq!(
            eval("{{ [1,2,3][::printer.max_i]|length }}", min_vars.clone()).unwrap(),
            "1"
        );
        assert_eq!(
            eval("{{ [1,2,3][::-printer.max_i]|length }}", min_vars).unwrap(),
            "1"
        );

        // Bug #11 regressions: list.pop(out_of_range) errors, str.split("") errors
        assert!(eval("{% set xs = [1, 2] %}{{ xs.pop(99) }}", json!({})).is_err());
        assert!(eval("{% set xs = [1, 2] %}{{ xs.pop(-5) }}", json!({})).is_err());
        assert_eq!(
            eval("{% set xs = [10, 20, 30] %}{{ xs.pop(1) }}-{{ xs.pop() }}-{{ xs|length }}", json!({})).unwrap(),
            "20-30-1"
        );
        assert!(eval("{{ 'abc'.split('') }}", json!({})).is_err());
        assert_eq!(eval("{{ 'a,b,c'.split(',', 1)|join('|') }}", json!({})).unwrap(), "a|b,c");
        assert_eq!(eval("{{ '  a   b  c '.split(None, 1)|join('|') }}", json!({})).unwrap(), "a|b  c ");

        // Rich Jinja2 filters, tests, methods, slicing, loops, formatting, and namespace
        let data = json!({
            "nums": [3, -1, 4, 1, 5, 9],
            "text": "  Hello World  ",
            "d": { "a": 1, "b": 2 }
        });
        assert_eq!(
            eval(
                "{{ (-7.5)|abs }}|{{ 3.14159|round(2) }}|{{ printer.nums|min }}|{{ printer.nums|max }}|{{ printer.nums|sum }}|{{ printer.nums|first }}|{{ printer.nums|last }}",
                data.clone()
            ).unwrap(),
            "7.5|3.14|-1|9|21|3|9"
        );
        assert_eq!(
            eval(
                "{{ printer.text|trim|lower }}|{{ printer.text|trim|upper }}|{{ 'ababa'|replace('a', 'x', 2) }}|{{ 'hello'.startswith('he') }}|{{ 'hello'.endswith('lo') }}|{{ '1234'.isdigit() }}|{{ 'hello'.find('ll') }}",
                data.clone()
            ).unwrap(),
            "hello world|HELLO WORLD|xbxba|True|True|True|2"
        );
        assert_eq!(
            eval(
                "{{ '%.2f:%04d:%s' % (3.5, 42, 'ok') }}|{{ '{0}-{k}'.format('hi', k=9) }}|{{ 'yes' if 2 > 1 else 'no' }}",
                data.clone()
            ).unwrap(),
            "3.50:0042:ok|hi-9|yes"
        );
        assert_eq!(
            eval(
                "{% set ns = namespace(acc='') %}{% for x in [10, 20, 30] %}{% set ns.acc = ns.acc ~ loop.index0 ~ ':' ~ x ~ (',' if not loop.last else '') %}{% endfor %}{{ ns.acc }}",
                data.clone()
            ).unwrap(),
            "0:10,1:20,2:30"
        );
        assert_eq!(
            eval(
                "{% set d = printer.d.copy() %}{% set _ = d.update(c=3) %}{{ d.get('c', 0) }}|{{ d.keys()|join(',') }}|{{ d.values()|sum }}|{{ 'a' in d }}|{{ 'z' not in d }}",
                data
            ).unwrap(),
            "3|a,b,c|6|True|True"
        );
        assert_eq!(
            eval(
                "{{ none is none }}|{{ missing is undefined }}|{{ 4 is even }}|{{ 5 is odd }}|{{ 12 is divisibleby(4) }}|{{ 'x' is string }}|{{ 3.5 is float }}|{{ 3 is integer }}|{{ true is boolean }}",
                json!({})
            ).unwrap(),
            "True|True|True|True|True|True|True|True|True"
        );
        // Division by zero & unknown filter/test errors
        assert!(eval("{{ 1 / 0 }}", json!({})).is_err());
        assert!(eval("{{ 1 // 0 }}", json!({})).is_err());
        assert!(eval("{{ 1 % 0 }}", json!({})).is_err());
        assert!(eval("{{ range(0, 5, 0) }}", json!({})).is_err());
    }

    #[test]
    fn lazy_printer_resolver_queries_only_touched_objects_and_caches() {
        use std::cell::{Cell, RefCell};

        struct CountingResolver {
            objects: FxHashMap<String, JsonValue>,
            queries: RefCell<Vec<String>>,
            list_calls: Cell<usize>,
        }
        impl PrinterObjectResolver for CountingResolver {
            fn get_object(&self, name: &str) -> Option<TemplateValue> {
                self.queries.borrow_mut().push(name.to_string());
                self.objects.get(name).map(TemplateValue::from_json)
            }
            fn list_object_names(&self) -> Vec<String> {
                self.list_calls.set(self.list_calls.get() + 1);
                let mut keys: Vec<String> = self.objects.keys().cloned().collect();
                keys.sort();
                keys
            }
        }

        let mut objects = FxHashMap::default();
        objects.insert("hark_fans".to_string(), json!({"min_duty": 0.15}));
        objects.insert(
            "gcode_macro _FIRST_LAYER_PAUSE".to_string(),
            json!({"enabled": 0, "done": 0}),
        );
        objects.insert("configfile".to_string(), json!({"settings": {"huge": 1}}));
        objects.insert("system_stats".to_string(), json!({"cputime": 12.3}));
        let res = CountingResolver {
            objects,
            queries: RefCell::new(Vec::new()),
            list_calls: Cell::new(0),
        };

        // 1. M106-style macro touches ONLY `hark_fans` once even when referenced twice,
        //    never `configfile`, `system_stats`, or `list_object_names()`.
        let m106_tpl = CompiledTemplate::compile(
            "{% set md = printer.hark_fans.min_duty if 'hark_fans' in printer and printer.hark_fans is defined else 0 %}{{ md }}|{{ printer.get('missing', 'fb') }}",
        )
        .unwrap();
        let mut actions = CollectedActions::default();
        let mut ctx = EvalContext::new_lazy(&res, TemplateValue::dict(Vec::new()), "", &mut actions);
        assert_eq!(m106_tpl.render(&mut ctx).unwrap(), "0.15|fb");
        assert_eq!(
            *res.queries.borrow(),
            vec!["hark_fans".to_string(), "missing".to_string()]
        );
        assert_eq!(res.list_calls.get(), 0);

        // 2. TIMELAPSE_TAKE_FRAME with enable=False touches 0 printer objects!
        res.queries.borrow_mut().clear();
        let tl_tpl = CompiledTemplate::compile(
            "{% if enable %}{{ printer.toolhead.position }}{% else %}noop{% endif %}",
        )
        .unwrap();
        let mut ctx = EvalContext::new_lazy(&res, TemplateValue::dict(Vec::new()), "", &mut actions);
        ctx.set_global("enable", TemplateValue::Bool(false));
        assert_eq!(tl_tpl.render(&mut ctx).unwrap(), "noop");
        assert!(res.queries.borrow().is_empty());
        assert_eq!(res.list_calls.get(), 0);

        // 3. SET_PRINT_STATS_INFO-style bracket lookup touches only its macro object.
        let fl_tpl = CompiledTemplate::compile(
            "{% set fl = printer['gcode_macro _FIRST_LAYER_PAUSE'] %}{{ fl.enabled }}",
        )
        .unwrap();
        let mut ctx = EvalContext::new_lazy(&res, TemplateValue::dict(Vec::new()), "", &mut actions);
        assert_eq!(fl_tpl.render(&mut ctx).unwrap(), "0");
        assert_eq!(
            *res.queries.borrow(),
            vec!["gcode_macro _FIRST_LAYER_PAUSE".to_string()]
        );
        assert_eq!(res.list_calls.get(), 0);

        // 4. Iteration, keys(), length, mapping/defined tests work when explicitly requested.
        let iter_tpl = CompiledTemplate::compile(
            "{{ printer is mapping }}|{{ printer is defined }}|{{ printer|length }}|{{ printer.keys()|join(',') }}|{% for k in printer %}{{ k }}{% if not loop.last %};{% endif %}{% endfor %}",
        )
        .unwrap();
        let mut ctx = EvalContext::new_lazy(&res, TemplateValue::dict(Vec::new()), "", &mut actions);
        assert_eq!(
            iter_tpl.render(&mut ctx).unwrap(),
            "True|True|4|configfile,gcode_macro _FIRST_LAYER_PAUSE,hark_fans,system_stats|configfile;gcode_macro _FIRST_LAYER_PAUSE;hark_fans;system_stats"
        );
        assert_eq!(res.list_calls.get(), 1);
    }
}
