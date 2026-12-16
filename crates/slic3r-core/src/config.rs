//! Port of libslic3r/Config.{hpp,cpp} (OrcaSlicer v2.3.2): the configuration
//! option type system, its serialization grammar, the option definition tables and
//! the dynamic configuration store.
//!
//! The upstream design is a class hierarchy rooted at `ConfigOption` with one class
//! per option type (`ConfigOptionFloat`, `ConfigOptionFloatsNullable`, ...). Rust has
//! no cheap virtual dispatch over an open set, and the set of option types is closed,
//! so the hierarchy is folded into a single [`ConfigOption`] enum with one variant per
//! upstream class. The serialize / deserialize grammars, the "nil" sentinels, the
//! `get_at` fallback rule and the forward-compatibility substitution rules are ported
//! verbatim - profile JSON produced by OrcaSlicer must round-trip identically.

use std::collections::BTreeMap;
use std::fmt;

use crate::point::{Vec2d, Vec3d};

// ---------------------------------------------------------------------------
// Errors (upstream: ConfigurationError and its subclasses in Config.hpp)
// ---------------------------------------------------------------------------

/// Upstream `Slic3r::ConfigurationError` and its derived exception classes.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum ConfigError {
    /// `UnknownOptionException`
    #[error("Unknown option exception: {0}")]
    UnknownOption(String),
    /// `NoDefinitionException`
    #[error("No definition exception: {0}")]
    NoDefinition(String),
    /// `BadOptionTypeException`
    #[error("{0}")]
    BadOptionType(String),
    /// `BadOptionValueException`
    #[error("{0}")]
    BadOptionValue(String),
    /// Plain `ConfigurationError`.
    #[error("{0}")]
    Configuration(String),
    /// I/O failures while loading a configuration file.
    #[error("{0}")]
    Io(String),
}

impl ConfigError {
    pub fn configuration(msg: impl Into<String>) -> Self {
        ConfigError::Configuration(msg.into())
    }
    pub fn bad_option_type(msg: impl Into<String>) -> Self {
        ConfigError::BadOptionType(msg.into())
    }
}

pub type ConfigResult<T> = Result<T, ConfigError>;

// ---------------------------------------------------------------------------
// Numeric formatting matching C++ `std::ostringstream << double`
// ---------------------------------------------------------------------------

/// Format a double exactly like `std::ostringstream << value` does with the default
/// stream state, i.e. `printf("%g")` with a precision of 6 significant digits.
///
/// Upstream serializes every float through an `ostringstream`, so profile files and
/// G-code comments carry this exact spelling; reproducing it is required for the
/// serialize/deserialize round trip and for byte-identical output.
pub fn format_double(v: f64) -> String {
    if v.is_nan() {
        return if v.is_sign_negative() {
            "-nan".to_string()
        } else {
            "nan".to_string()
        };
    }
    if v.is_infinite() {
        return if v < 0.0 { "-inf".into() } else { "inf".into() };
    }
    if v == 0.0 {
        return if v.is_sign_negative() {
            "-0".into()
        } else {
            "0".into()
        };
    }
    // Round to 6 significant digits first; that also gives us the decimal exponent
    // after rounding (9.9999996 -> 1.00000e1).
    let sci = format!("{:.*e}", 5, v);
    let (mantissa, exp_str) = sci.split_once('e').expect("rust scientific format");
    let exp: i32 = exp_str.parse().expect("rust scientific exponent");
    if !(-4..6).contains(&exp) {
        let m = trim_trailing_zeros(mantissa);
        let sign = if exp < 0 { '-' } else { '+' };
        format!("{}e{}{:02}", m, sign, exp.abs())
    } else {
        let prec = (5 - exp).max(0) as usize;
        let s = format!("{:.*}", prec, v);
        trim_trailing_zeros(&s)
    }
}

fn trim_trailing_zeros(s: &str) -> String {
    if !s.contains('.') {
        return s.to_string();
    }
    let t = s.trim_end_matches('0');
    let t = t.strip_suffix('.').unwrap_or(t);
    t.to_string()
}

/// Upstream `float_to_string_decimal_point()`: the same as [`format_double`] but with
/// a guaranteed `.` decimal separator (we are always locale independent).
pub fn float_to_string_decimal_point(v: f64) -> String {
    format_double(v)
}

/// Emulates `std::istringstream >> double`: skip leading whitespace, then parse the
/// longest valid floating point prefix. Trailing garbage (`"50%"`, `"3 x"`) is left
/// alone, exactly as the C++ extraction operator does.
pub fn parse_leading_f64(s: &str) -> Option<f64> {
    let b = s.as_bytes();
    let mut i = 0;
    while i < b.len() && (b[i] as char).is_whitespace() {
        i += 1;
    }
    if i == b.len() {
        return None;
    }
    let start = i;
    let negative = b[i] == b'-';
    if b[i] == b'+' || b[i] == b'-' {
        i += 1;
    }
    // inf / nan spellings accepted by the C++ extractor
    let lower = s[i..].to_ascii_lowercase();
    if lower.starts_with("inf") {
        return Some(if negative {
            f64::NEG_INFINITY
        } else {
            f64::INFINITY
        });
    }
    if lower.starts_with("nan") {
        return Some(f64::NAN);
    }
    let mut digits = 0;
    while i < b.len() && b[i].is_ascii_digit() {
        i += 1;
        digits += 1;
    }
    if i < b.len() && b[i] == b'.' {
        i += 1;
        while i < b.len() && b[i].is_ascii_digit() {
            i += 1;
            digits += 1;
        }
    }
    if digits == 0 {
        return None;
    }
    // Optional exponent; only consumed if it is well formed.
    if i < b.len() && (b[i] == b'e' || b[i] == b'E') {
        let mut j = i + 1;
        if j < b.len() && (b[j] == b'+' || b[j] == b'-') {
            j += 1;
        }
        let mut edigits = 0;
        while j < b.len() && b[j].is_ascii_digit() {
            j += 1;
            edigits += 1;
        }
        if edigits > 0 {
            i = j;
        }
    }
    s[start..i].parse::<f64>().ok()
}

/// Emulates `std::istringstream >> int`.
pub fn parse_leading_i32(s: &str) -> Option<i32> {
    let b = s.as_bytes();
    let mut i = 0;
    while i < b.len() && (b[i] as char).is_whitespace() {
        i += 1;
    }
    if i == b.len() {
        return None;
    }
    let start = i;
    let negative = b[i] == b'-';
    if b[i] == b'+' || b[i] == b'-' {
        i += 1;
    }
    let mut digits = 0;
    while i < b.len() && b[i].is_ascii_digit() {
        i += 1;
        digits += 1;
    }
    if digits == 0 {
        return None;
    }
    match s[start..i].parse::<i64>() {
        Ok(v) => Some(v.clamp(i32::MIN as i64, i32::MAX as i64) as i32),
        // Overflow: the C++11 extractor clamps to the numeric limits.
        Err(_) => Some(if negative { i32::MIN } else { i32::MAX }),
    }
}

// ---------------------------------------------------------------------------
// String escaping (Config.cpp)
// ---------------------------------------------------------------------------

/// `escape_string_cstyle()`: escape `\r`, `\n`, `\\` and `"`.
pub fn escape_string_cstyle(str: &str) -> String {
    let mut out = String::with_capacity(str.len() * 2);
    for c in str.chars() {
        match c {
            '\r' => out.push_str("\\r"),
            '\n' => out.push_str("\\n"),
            '\\' | '"' => {
                out.push('\\');
                out.push(c);
            }
            _ => out.push(c),
        }
    }
    out
}

/// `escape_strings_cstyle()`: `;`-separated, quoting the items that need it.
pub fn escape_strings_cstyle(strs: &[String]) -> String {
    let mut out = String::new();
    for (j, s) in strs.iter().enumerate() {
        if j > 0 {
            out.push(';');
        }
        let mut should_quote = strs.len() == 1 && s.is_empty();
        for c in s.chars() {
            if matches!(c, ' ' | '\t' | '\\' | '"' | '\r' | '\n') {
                should_quote = true;
                break;
            }
        }
        if should_quote {
            out.push('"');
            for c in s.chars() {
                match c {
                    '\\' | '"' => {
                        out.push('\\');
                        out.push(c);
                    }
                    '\r' => out.push_str("\\r"),
                    '\n' => out.push_str("\\n"),
                    _ => out.push(c),
                }
            }
            out.push('"');
        } else {
            out.push_str(s);
        }
    }
    out
}

/// `unescape_string_cstyle()`.
pub fn unescape_string_cstyle(s: &str) -> Option<String> {
    let b: Vec<char> = s.chars().collect();
    let mut out = String::with_capacity(s.len());
    let mut i = 0;
    while i < b.len() {
        let c = b[i];
        if c == '\\' {
            i += 1;
            if i == b.len() {
                return None;
            }
            match b[i] {
                'r' => out.push('\r'),
                'n' => out.push('\n'),
                other => out.push(other),
            }
        } else {
            out.push(c);
        }
        i += 1;
    }
    Some(out)
}

/// `unescape_strings_cstyle()`: parse a `;`-separated, optionally quoted list.
pub fn unescape_strings_cstyle(s: &str, out: &mut Vec<String>) -> bool {
    if s.is_empty() {
        return true;
    }
    let b: Vec<char> = s.chars().collect();
    let mut i = 0usize;
    loop {
        // Skip white spaces.
        let mut c = b[i];
        while c == ' ' || c == '\t' {
            i += 1;
            if i == b.len() {
                return true;
            }
            c = b[i];
        }
        let mut buf = String::new();
        c = b[i];
        if c == '"' {
            i += 1;
            while i < b.len() {
                c = b[i];
                if c == '"' {
                    break;
                }
                if c == '\\' {
                    i += 1;
                    if i == b.len() {
                        return false;
                    }
                    c = match b[i] {
                        'r' => '\r',
                        'n' => '\n',
                        other => other,
                    };
                }
                buf.push(c);
                i += 1;
            }
            if i == b.len() {
                return false;
            }
            i += 1;
        } else {
            while i < b.len() {
                c = b[i];
                if c == ';' {
                    break;
                }
                buf.push(c);
                i += 1;
            }
        }
        out.push(buf);
        if i == b.len() {
            return true;
        }
        c = b[i];
        while c == ' ' || c == '\t' {
            i += 1;
            if i == b.len() {
                return true;
            }
            c = b[i];
        }
        if c != ';' {
            return false;
        }
        i += 1;
        if i == b.len() {
            // Emit one additional empty string.
            out.push(String::new());
            return true;
        }
    }
}

/// `escape_ampersand()`.
pub fn escape_ampersand(s: &str) -> String {
    s.replace('&', "&&")
}

// ---------------------------------------------------------------------------
// ConfigOptionType / helpers
// ---------------------------------------------------------------------------

/// `ConfigOptionType`. The numeric values match upstream, including the
/// `coVectorType` (0x4000) bit that marks the vector-valued variants.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(i32)]
pub enum ConfigOptionType {
    None = 0,
    Float = 1,
    Floats = 1 + 0x4000,
    Int = 2,
    Ints = 2 + 0x4000,
    String = 3,
    Strings = 3 + 0x4000,
    Percent = 4,
    Percents = 4 + 0x4000,
    FloatOrPercent = 5,
    FloatsOrPercents = 5 + 0x4000,
    Point = 6,
    Points = 6 + 0x4000,
    Point3 = 7,
    Bool = 8,
    Bools = 8 + 0x4000,
    Enum = 9,
    Enums = 9 + 0x4000,
    PointsGroups = 10 + 0x4000,
    IntsGroups = 11 + 0x4000,
}

pub const CO_VECTOR_TYPE: i32 = 0x4000;

impl ConfigOptionType {
    #[inline]
    pub fn is_scalar(self) -> bool {
        (self as i32) & CO_VECTOR_TYPE == 0
    }
    #[inline]
    pub fn is_vector(self) -> bool {
        !self.is_scalar()
    }
    /// `ConfigOptionVectorBase::scalar_type()`.
    pub fn scalar_type(self) -> ConfigOptionType {
        use ConfigOptionType::*;
        match self {
            Floats => Float,
            Ints => Int,
            Strings => String,
            Percents => Percent,
            FloatsOrPercents => FloatOrPercent,
            Points => Point,
            Bools => Bool,
            Enums => Enum,
            other => other,
        }
    }
}

/// `ConfigOptionMode`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ConfigOptionMode {
    #[default]
    Simple,
    Advanced,
    Develop,
}

/// `PrinterTechnology`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PrinterTechnology {
    Fff,
    Sla,
    #[default]
    Unknown,
    Any,
}

/// `ForwardCompatibilitySubstitutionRule`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ForwardCompatibilitySubstitutionRule {
    Disable,
    Enable,
    EnableSilent,
    EnableSystemSilent,
    EnableSilentDisableSystem,
}

/// `ConfigHelpers::DeserializationSubstitution`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeserializationSubstitution {
    Disabled,
    DefaultsToFalse,
    DefaultsToTrue,
}

/// `ConfigHelpers::DeserializationResult`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeserializationResult {
    Loaded,
    Substituted,
    Failed,
}

/// `ConfigHelpers::looks_like_enum_value()`.
pub fn looks_like_enum_value(value: &str) -> bool {
    let value = value.trim();
    if value.is_empty() || value.len() > 64 || !value.as_bytes()[0].is_ascii_alphabetic() {
        return false;
    }
    value
        .bytes()
        .all(|c| c.is_ascii_alphanumeric() || c == b'_' || c == b'-')
}

/// `ConfigHelpers::enum_looks_like_true_value()`.
pub fn enum_looks_like_true_value(value: &str) -> bool {
    let v = value.trim();
    v.eq_ignore_ascii_case("enabled") || v.eq_ignore_ascii_case("on")
}

// ---------------------------------------------------------------------------
// FloatOrPercent
// ---------------------------------------------------------------------------

/// Upstream `Slic3r::FloatOrPercent`.
#[derive(Debug, Clone, Copy, Default)]
pub struct FloatOrPercent {
    pub value: f64,
    pub percent: bool,
}

impl FloatOrPercent {
    pub const fn new(value: f64, percent: bool) -> Self {
        Self { value, percent }
    }
    /// `ConfigOptionFloatOrPercent::get_abs_value(ratio_over)`.
    #[inline]
    pub fn get_abs_value(&self, ratio_over: f64) -> f64 {
        if self.percent {
            ratio_over * self.value / 100.0
        } else {
            self.value
        }
    }
}

impl PartialEq for FloatOrPercent {
    /// `operator==(const FloatOrPercent&, const FloatOrPercent&)`
    /// (Config.hpp:102, OrcaSlicer v2.3.2). `f91971baf` replaced the exact
    /// `l.value == r.value` with `is_approx`, i.e. a 1e-4 (`EPSILON`)
    /// tolerance. This is what config diffing and therefore step invalidation
    /// compare with.
    fn eq(&self, other: &Self) -> bool {
        crate::libslic3r::is_approx_f64(self.value, other.value, crate::libslic3r::EPSILON)
            && self.percent == other.percent
    }
}

// ---------------------------------------------------------------------------
// Enum maps
// ---------------------------------------------------------------------------

/// Static replacement for `t_config_enum_values` (`std::map<std::string,int>`).
///
/// Upstream stores the map sorted by name; `ConfigOptionEnumGeneric::serialize()`
/// returns the first key whose value matches, which in a `std::map` means the
/// lexicographically smallest name. [`EnumMap::name_of`] reproduces that.
#[derive(Debug, Clone, Copy)]
pub struct EnumMap {
    pub entries: &'static [(&'static str, i32)],
}

impl EnumMap {
    pub const fn new(entries: &'static [(&'static str, i32)]) -> Self {
        Self { entries }
    }
    /// `t_config_enum_values::find(str)`.
    pub fn value_of(&self, name: &str) -> Option<i32> {
        self.entries.iter().find(|(n, _)| *n == name).map(|(_, v)| *v)
    }
    /// First (lexicographically smallest) name mapping to `value`.
    pub fn name_of(&self, value: i32) -> Option<&'static str> {
        let mut best: Option<&'static str> = None;
        for (n, v) in self.entries {
            if *v == value && (best.is_none() || *n < best.unwrap()) {
                best = Some(n);
            }
        }
        best
    }
    pub fn has_value(&self, value: i32) -> bool {
        self.entries.iter().any(|(_, v)| *v == value)
    }
    /// Names in declaration order - upstream `enum_values` of a `ConfigOptionDef`.
    pub fn names(&self) -> Vec<String> {
        self.entries.iter().map(|(n, _)| n.to_string()).collect()
    }
}

/// Implemented by every ported `enum` that is used as a `ConfigOptionEnum<T>`.
pub trait ConfigEnum: Copy + Sized + 'static {
    /// `ConfigOptionEnum<T>::get_enum_values()`.
    fn enum_map() -> &'static EnumMap;
    fn from_i32(v: i32) -> Option<Self>;
    fn to_i32(self) -> i32;
    fn from_config_str(s: &str) -> Option<Self> {
        Self::enum_map().value_of(s).and_then(Self::from_i32)
    }
    fn to_config_str(self) -> Option<&'static str> {
        Self::enum_map().name_of(self.to_i32())
    }
}

// ---------------------------------------------------------------------------
// ConfigOption
// ---------------------------------------------------------------------------

/// The `nil` sentinel of `ConfigOptionIntsNullable` (`numeric_limits<int>::max()`).
pub const INTS_NIL: i32 = i32::MAX;
/// The `nil` sentinel of `ConfigOptionBoolsNullable` (`numeric_limits<uchar>::max()`).
pub const BOOLS_NIL: u8 = u8::MAX;

/// A configuration value. One variant per upstream `ConfigOption` subclass; the
/// `nullable` flag distinguishes e.g. `ConfigOptionFloats` from
/// `ConfigOptionFloatsNullable`.
#[derive(Debug, Clone)]
pub enum ConfigOption {
    Float(f64),
    Floats {
        values: Vec<f64>,
        nullable: bool,
    },
    Int(i32),
    Ints {
        values: Vec<i32>,
        nullable: bool,
    },
    String(String),
    Strings(Vec<String>),
    Percent(f64),
    Percents {
        values: Vec<f64>,
        nullable: bool,
    },
    FloatOrPercent(FloatOrPercent),
    FloatsOrPercents {
        values: Vec<FloatOrPercent>,
        nullable: bool,
    },
    Point(Vec2d),
    Points(Vec<Vec2d>),
    Point3(Vec3d),
    Bool(bool),
    Bools {
        values: Vec<u8>,
        nullable: bool,
    },
    Enum {
        value: i32,
        keys: Option<EnumMap>,
    },
    Enums {
        values: Vec<i32>,
        nullable: bool,
        keys: Option<EnumMap>,
    },
    PointsGroups(Vec<Vec<Vec2d>>),
    IntsGroups(Vec<Vec<i32>>),
}

impl ConfigOption {
    // -- construction helpers used by the option table ----------------------
    pub fn floats(v: impl Into<Vec<f64>>) -> Self {
        ConfigOption::Floats {
            values: v.into(),
            nullable: false,
        }
    }
    pub fn floats_nullable(v: impl Into<Vec<f64>>) -> Self {
        ConfigOption::Floats {
            values: v.into(),
            nullable: true,
        }
    }
    pub fn ints(v: impl Into<Vec<i32>>) -> Self {
        ConfigOption::Ints {
            values: v.into(),
            nullable: false,
        }
    }
    pub fn ints_nullable(v: impl Into<Vec<i32>>) -> Self {
        ConfigOption::Ints {
            values: v.into(),
            nullable: true,
        }
    }
    pub fn percents(v: impl Into<Vec<f64>>) -> Self {
        ConfigOption::Percents {
            values: v.into(),
            nullable: false,
        }
    }
    pub fn percents_nullable(v: impl Into<Vec<f64>>) -> Self {
        ConfigOption::Percents {
            values: v.into(),
            nullable: true,
        }
    }
    pub fn bools(v: impl Into<Vec<u8>>) -> Self {
        ConfigOption::Bools {
            values: v.into(),
            nullable: false,
        }
    }
    pub fn bools_nullable(v: impl Into<Vec<u8>>) -> Self {
        ConfigOption::Bools {
            values: v.into(),
            nullable: true,
        }
    }
    pub fn floats_or_percents(v: impl Into<Vec<FloatOrPercent>>) -> Self {
        ConfigOption::FloatsOrPercents {
            values: v.into(),
            nullable: false,
        }
    }
    pub fn floats_or_percents_nullable(v: impl Into<Vec<FloatOrPercent>>) -> Self {
        ConfigOption::FloatsOrPercents {
            values: v.into(),
            nullable: true,
        }
    }
    pub fn strings<S: Into<String>>(v: impl IntoIterator<Item = S>) -> Self {
        ConfigOption::Strings(v.into_iter().map(Into::into).collect())
    }
    pub fn string(v: impl Into<String>) -> Self {
        ConfigOption::String(v.into())
    }
    pub fn points(v: impl Into<Vec<Vec2d>>) -> Self {
        ConfigOption::Points(v.into())
    }
    pub fn enum_value<T: ConfigEnum>(v: T) -> Self {
        ConfigOption::Enum {
            value: v.to_i32(),
            keys: Some(*T::enum_map()),
        }
    }
    pub fn enums<T: ConfigEnum>(v: impl IntoIterator<Item = T>) -> Self {
        ConfigOption::Enums {
            values: v.into_iter().map(|x| x.to_i32()).collect(),
            nullable: false,
            keys: Some(*T::enum_map()),
        }
    }

    /// `ConfigOption::type()`.
    pub fn ty(&self) -> ConfigOptionType {
        use ConfigOptionType as T;
        match self {
            ConfigOption::Float(_) => T::Float,
            ConfigOption::Floats { .. } => T::Floats,
            ConfigOption::Int(_) => T::Int,
            ConfigOption::Ints { .. } => T::Ints,
            ConfigOption::String(_) => T::String,
            ConfigOption::Strings(_) => T::Strings,
            ConfigOption::Percent(_) => T::Percent,
            ConfigOption::Percents { .. } => T::Percents,
            ConfigOption::FloatOrPercent(_) => T::FloatOrPercent,
            ConfigOption::FloatsOrPercents { .. } => T::FloatsOrPercents,
            ConfigOption::Point(_) => T::Point,
            ConfigOption::Points(_) => T::Points,
            ConfigOption::Point3(_) => T::Point3,
            ConfigOption::Bool(_) => T::Bool,
            ConfigOption::Bools { .. } => T::Bools,
            ConfigOption::Enum { .. } => T::Enum,
            ConfigOption::Enums { .. } => T::Enums,
            ConfigOption::PointsGroups(_) => T::PointsGroups,
            ConfigOption::IntsGroups(_) => T::IntsGroups,
        }
    }

    /// `ConfigOption::nullable()`.
    pub fn nullable(&self) -> bool {
        match self {
            ConfigOption::Floats { nullable, .. }
            | ConfigOption::Ints { nullable, .. }
            | ConfigOption::Percents { nullable, .. }
            | ConfigOption::FloatsOrPercents { nullable, .. }
            | ConfigOption::Bools { nullable, .. }
            | ConfigOption::Enums { nullable, .. } => *nullable,
            _ => false,
        }
    }

    pub fn is_scalar(&self) -> bool {
        self.ty().is_scalar()
    }
    pub fn is_vector(&self) -> bool {
        self.ty().is_vector()
    }

    /// `ConfigOptionVectorBase::size()`. Scalars report 1.
    pub fn size(&self) -> usize {
        match self {
            ConfigOption::Floats { values, .. } | ConfigOption::Percents { values, .. } => values.len(),
            ConfigOption::Ints { values, .. } | ConfigOption::Enums { values, .. } => values.len(),
            ConfigOption::Strings(v) => v.len(),
            ConfigOption::FloatsOrPercents { values, .. } => values.len(),
            ConfigOption::Points(v) => v.len(),
            ConfigOption::Bools { values, .. } => values.len(),
            ConfigOption::PointsGroups(v) => v.len(),
            ConfigOption::IntsGroups(v) => v.len(),
            _ => 1,
        }
    }

    pub fn is_empty(&self) -> bool {
        self.is_vector() && self.size() == 0
    }

    /// `ConfigOption::getInt()`.
    pub fn get_int(&self) -> ConfigResult<i32> {
        match self {
            ConfigOption::Int(v) => Ok(*v),
            ConfigOption::Enum { value, .. } => Ok(*value),
            _ => Err(ConfigError::BadOptionType(
                "Calling ConfigOption::getInt on a non-int ConfigOption".into(),
            )),
        }
    }

    /// `ConfigOption::getFloat()`.
    pub fn get_float(&self) -> ConfigResult<f64> {
        match self {
            ConfigOption::Float(v)
            | ConfigOption::Percent(v)
            | ConfigOption::FloatOrPercent(FloatOrPercent { value: v, .. }) => Ok(*v),
            _ => Err(ConfigError::BadOptionType(
                "Calling ConfigOption::getFloat on a non-float ConfigOption".into(),
            )),
        }
    }

    /// `ConfigOption::getBool()`.
    pub fn get_bool(&self) -> ConfigResult<bool> {
        match self {
            ConfigOption::Bool(v) => Ok(*v),
            _ => Err(ConfigError::BadOptionType(
                "Calling ConfigOption::getBool on a non-boolean ConfigOption".into(),
            )),
        }
    }

    /// `ConfigOption::is_nil()`: a scalar is nil, or all values of a vector are nil.
    pub fn is_nil(&self) -> bool {
        match self {
            ConfigOption::Floats { values, .. } | ConfigOption::Percents { values, .. } => {
                values.iter().all(|v| v.is_nan())
            }
            ConfigOption::Ints { values, .. } | ConfigOption::Enums { values, .. } => {
                values.iter().all(|v| *v == INTS_NIL)
            }
            ConfigOption::Bools { values, .. } => values.iter().all(|v| *v == BOOLS_NIL),
            ConfigOption::FloatsOrPercents { values, .. } => values.iter().all(|v| v.value.is_nan()),
            _ => false,
        }
    }

    /// `ConfigOptionVectorBase::is_nil(idx)`.
    pub fn is_nil_at(&self, idx: usize) -> bool {
        match self {
            ConfigOption::Floats { values, .. } | ConfigOption::Percents { values, .. } => {
                values.get(idx).is_some_and(|v| v.is_nan())
            }
            ConfigOption::Ints { values, .. } | ConfigOption::Enums { values, .. } => {
                values.get(idx).is_some_and(|v| *v == INTS_NIL)
            }
            ConfigOption::Bools { values, .. } => values.get(idx).is_some_and(|v| *v == BOOLS_NIL),
            ConfigOption::FloatsOrPercents { values, .. } => {
                values.get(idx).is_some_and(|v| v.value.is_nan())
            }
            _ => false,
        }
    }

    /// `ConfigOptionVector<T>::get_at(i)`: out-of-range indices fall back to the
    /// first element, matching the per-extruder lookup semantics upstream relies on.
    pub fn get_float_at(&self, i: usize) -> ConfigResult<f64> {
        match self {
            ConfigOption::Floats { values, .. } | ConfigOption::Percents { values, .. } => {
                vec_get_at(values, i).copied().ok_or_else(empty_vector_error)
            }
            ConfigOption::Float(v) | ConfigOption::Percent(v) => Ok(*v),
            _ => Err(ConfigError::bad_option_type("get_float_at on a non-float option")),
        }
    }

    pub fn get_int_at(&self, i: usize) -> ConfigResult<i32> {
        match self {
            ConfigOption::Ints { values, .. } | ConfigOption::Enums { values, .. } => {
                vec_get_at(values, i).copied().ok_or_else(empty_vector_error)
            }
            ConfigOption::Int(v) => Ok(*v),
            ConfigOption::Enum { value, .. } => Ok(*value),
            _ => Err(ConfigError::bad_option_type("get_int_at on a non-int option")),
        }
    }

    pub fn get_bool_at(&self, i: usize) -> ConfigResult<bool> {
        match self {
            ConfigOption::Bools { values, .. } => vec_get_at(values, i)
                .map(|v| *v != 0)
                .ok_or_else(empty_vector_error),
            ConfigOption::Bool(v) => Ok(*v),
            _ => Err(ConfigError::bad_option_type("get_bool_at on a non-bool option")),
        }
    }

    pub fn get_string_at(&self, i: usize) -> ConfigResult<&str> {
        match self {
            ConfigOption::Strings(values) => vec_get_at(values, i)
                .map(|s| s.as_str())
                .ok_or_else(empty_vector_error),
            ConfigOption::String(s) => Ok(s.as_str()),
            _ => Err(ConfigError::bad_option_type(
                "get_string_at on a non-string option",
            )),
        }
    }

    pub fn get_point_at(&self, i: usize) -> ConfigResult<Vec2d> {
        match self {
            ConfigOption::Points(values) => vec_get_at(values, i).copied().ok_or_else(empty_vector_error),
            ConfigOption::Point(p) => Ok(*p),
            _ => Err(ConfigError::bad_option_type("get_point_at on a non-point option")),
        }
    }

    pub fn get_float_or_percent_at(&self, i: usize) -> ConfigResult<FloatOrPercent> {
        match self {
            ConfigOption::FloatsOrPercents { values, .. } => {
                vec_get_at(values, i).copied().ok_or_else(empty_vector_error)
            }
            ConfigOption::FloatOrPercent(v) => Ok(*v),
            _ => Err(ConfigError::bad_option_type(
                "get_float_or_percent_at on a non-FloatOrPercent option",
            )),
        }
    }

    /// `ConfigOptionVector<T>::resize(n, opt_default)`: extend by duplicating the
    /// first value (upstream deliberately duplicates `front()`, not `back()`).
    pub fn resize(&mut self, n: usize, opt_default: Option<&ConfigOption>) -> ConfigResult<()> {
        macro_rules! do_resize {
            ($values:expr, $default_extract:expr) => {{
                if n == 0 {
                    $values.clear();
                } else if n < $values.len() {
                    $values.truncate(n);
                } else if n > $values.len() {
                    if $values.is_empty() {
                        let d = match opt_default {
                            None => {
                                return Err(ConfigError::configuration(
                                    "ConfigOptionVector::resize(): No default value provided.",
                                ))
                            }
                            Some(d) => $default_extract(d)?,
                        };
                        $values.resize(n, d);
                    } else {
                        let f = $values[0].clone();
                        $values.resize(n, f);
                    }
                }
            }};
        }
        match self {
            ConfigOption::Floats { values, .. } | ConfigOption::Percents { values, .. } => {
                do_resize!(values, |d: &ConfigOption| d.get_float_at(0))
            }
            ConfigOption::Ints { values, .. } | ConfigOption::Enums { values, .. } => {
                do_resize!(values, |d: &ConfigOption| d.get_int_at(0))
            }
            ConfigOption::Bools { values, .. } => {
                do_resize!(values, |d: &ConfigOption| d.get_bool_at(0).map(|b| b as u8))
            }
            ConfigOption::Strings(values) => {
                do_resize!(values, |d: &ConfigOption| d
                    .get_string_at(0)
                    .map(|s| s.to_string()))
            }
            ConfigOption::Points(values) => {
                do_resize!(values, |d: &ConfigOption| d.get_point_at(0))
            }
            ConfigOption::FloatsOrPercents { values, .. } => {
                do_resize!(values, |d: &ConfigOption| d.get_float_or_percent_at(0))
            }
            _ => {
                return Err(ConfigError::configuration(
                    "ConfigOptionVector::resize(): not a vector option",
                ))
            }
        }
        Ok(())
    }

    /// `ConfigOptionVectorBase::clear()`.
    pub fn clear(&mut self) {
        match self {
            ConfigOption::Floats { values, .. } | ConfigOption::Percents { values, .. } => values.clear(),
            ConfigOption::Ints { values, .. } | ConfigOption::Enums { values, .. } => values.clear(),
            ConfigOption::Strings(v) => v.clear(),
            ConfigOption::FloatsOrPercents { values, .. } => values.clear(),
            ConfigOption::Points(v) => v.clear(),
            ConfigOption::Bools { values, .. } => values.clear(),
            ConfigOption::PointsGroups(v) => v.clear(),
            ConfigOption::IntsGroups(v) => v.clear(),
            _ => {}
        }
    }

    /// `ConfigOptionVectorBase::set_at_to_nil(i)`.
    pub fn set_at_to_nil(&mut self, i: usize) {
        match self {
            ConfigOption::Floats {
                values,
                nullable: true,
            }
            | ConfigOption::Percents {
                values,
                nullable: true,
            } => {
                if i < values.len() {
                    values[i] = f64::NAN;
                }
            }
            ConfigOption::Ints {
                values,
                nullable: true,
            }
            | ConfigOption::Enums {
                values,
                nullable: true,
                ..
            } => {
                if i < values.len() {
                    values[i] = INTS_NIL;
                }
            }
            ConfigOption::Bools {
                values,
                nullable: true,
            } => {
                if i < values.len() {
                    values[i] = BOOLS_NIL;
                }
            }
            ConfigOption::FloatsOrPercents {
                values,
                nullable: true,
            } if i < values.len() => {
                values[i] = FloatOrPercent {
                    value: f64::NAN,
                    percent: false,
                };
            }
            _ => {}
        }
    }

    /// `ConfigOption::set(const ConfigOption*)`.
    pub fn set(&mut self, rhs: &ConfigOption) -> ConfigResult<()> {
        // Enum options may be assigned across ConfigOptionEnum<T>/ConfigOptionEnumGeneric.
        if let (ConfigOption::Enum { value, .. }, ConfigOption::Enum { value: rv, .. }) = (&mut *self, rhs) {
            *value = *rv;
            return Ok(());
        }
        if self.ty() != rhs.ty() {
            return Err(ConfigError::configuration(
                "ConfigOption: Assigning an incompatible type",
            ));
        }
        // Preserve our own enum key map (the def owns it), take only the values.
        match (&mut *self, rhs) {
            (
                ConfigOption::Enums { values, nullable, .. },
                ConfigOption::Enums {
                    values: rv,
                    nullable: rn,
                    ..
                },
            ) => {
                *values = rv.clone();
                *nullable = *rn;
            }
            _ => *self = rhs.clone(),
        }
        Ok(())
    }

    /// `ConfigOptionPercent::get_abs_value()` / `ConfigOptionFloatOrPercent::get_abs_value()`.
    pub fn get_abs_value(&self, ratio_over: f64) -> ConfigResult<f64> {
        match self {
            ConfigOption::Percent(v) => Ok(ratio_over * v / 100.0),
            ConfigOption::FloatOrPercent(v) => Ok(v.get_abs_value(ratio_over)),
            _ => Err(ConfigError::configuration(
                "ConfigBase::get_abs_value(): opt_key is not of coFloatOrPercent",
            )),
        }
    }

    // -- serialization ------------------------------------------------------

    /// `ConfigOption::serialize()`.
    pub fn serialize(&self) -> ConfigResult<String> {
        Ok(match self {
            ConfigOption::Float(v) => format_double(*v),
            ConfigOption::Int(v) => v.to_string(),
            ConfigOption::String(v) => escape_string_cstyle(v),
            ConfigOption::Strings(v) => escape_strings_cstyle(v),
            ConfigOption::Percent(v) => format!("{}%", format_double(*v)),
            ConfigOption::FloatOrPercent(v) => {
                let mut s = format_double(v.value);
                if v.percent {
                    s.push('%');
                }
                s
            }
            ConfigOption::Bool(v) => (if *v { "1" } else { "0" }).to_string(),
            ConfigOption::Point(p) => format!("{},{}", format_double(p.x), format_double(p.y)),
            ConfigOption::Point3(p) => {
                format!(
                    "{},{},{}",
                    format_double(p.x),
                    format_double(p.y),
                    format_double(p.z)
                )
            }
            ConfigOption::Points(v) => v
                .iter()
                .map(|p| format!("{}x{}", format_double(p.x), format_double(p.y)))
                .collect::<Vec<_>>()
                .join(","),
            ConfigOption::Floats { values, nullable } => {
                let mut parts = Vec::with_capacity(values.len());
                for v in values {
                    parts.push(serialize_float_value(*v, *nullable)?);
                }
                parts.join(",")
            }
            ConfigOption::Percents { values, nullable } => {
                let mut parts = Vec::with_capacity(values.len());
                for v in values {
                    let mut s = serialize_float_value(*v, *nullable)?;
                    if !v.is_nan() {
                        s.push('%');
                    }
                    parts.push(s);
                }
                parts.join(",")
            }
            ConfigOption::Ints { values, nullable } => {
                let mut parts = Vec::with_capacity(values.len());
                for v in values {
                    if *v == INTS_NIL {
                        if !*nullable {
                            return Err(ConfigError::configuration("Serializing NaN"));
                        }
                        parts.push("nil".to_string());
                    } else {
                        parts.push(v.to_string());
                    }
                }
                parts.join(",")
            }
            ConfigOption::Bools { values, nullable } => {
                let mut parts = Vec::with_capacity(values.len());
                for v in values {
                    if *v == BOOLS_NIL {
                        if !*nullable {
                            return Err(ConfigError::configuration("Serializing NaN"));
                        }
                        parts.push("nil".to_string());
                    } else {
                        parts.push((if *v != 0 { "1" } else { "0" }).to_string());
                    }
                }
                parts.join(",")
            }
            ConfigOption::FloatsOrPercents { values, nullable } => {
                let mut parts = Vec::with_capacity(values.len());
                for v in values {
                    if v.value.is_finite() {
                        let mut s = format_double(v.value);
                        if v.percent {
                            s.push('%');
                        }
                        parts.push(s);
                    } else if v.value.is_nan() {
                        if !*nullable {
                            return Err(ConfigError::configuration("Serializing NaN"));
                        }
                        parts.push("nil".to_string());
                    } else {
                        return Err(ConfigError::configuration("Serializing invalid number"));
                    }
                }
                parts.join(",")
            }
            ConfigOption::Enum { value, keys } => match keys {
                Some(map) => map.name_of(*value).unwrap_or("").to_string(),
                None => String::new(),
            },
            ConfigOption::Enums {
                values,
                nullable,
                keys,
            } => {
                let mut parts = Vec::with_capacity(values.len());
                for v in values {
                    if *v == INTS_NIL {
                        if !*nullable {
                            return Err(ConfigError::configuration("Serializing NaN"));
                        }
                        parts.push("nil".to_string());
                    } else {
                        parts.push(keys.and_then(|m| m.name_of(*v)).unwrap_or("").to_string());
                    }
                }
                parts.join(",")
            }
            ConfigOption::PointsGroups(groups) => groups
                .iter()
                .map(|g| {
                    g.iter()
                        .map(|p| format!("{}x{}", format_double(p.x), format_double(p.y)))
                        .collect::<Vec<_>>()
                        .join(",")
                })
                .collect::<Vec<_>>()
                .join("#"),
            ConfigOption::IntsGroups(groups) => groups
                .iter()
                .map(|g| g.iter().map(|v| v.to_string()).collect::<Vec<_>>().join(","))
                .collect::<Vec<_>>()
                .join("#"),
        })
    }

    /// `ConfigOptionVectorBase::vserialize()`.
    pub fn vserialize(&self) -> ConfigResult<Vec<String>> {
        Ok(match self {
            ConfigOption::Strings(v) => v.clone(),
            ConfigOption::Floats { values, nullable } => values
                .iter()
                .map(|v| serialize_float_value(*v, *nullable))
                .collect::<ConfigResult<Vec<_>>>()?,
            ConfigOption::Percents { values, nullable } => values
                .iter()
                .map(|v| {
                    let mut s = serialize_float_value(*v, *nullable)?;
                    if !v.is_nan() {
                        s.push('%');
                    }
                    Ok(s)
                })
                .collect::<ConfigResult<Vec<_>>>()?,
            ConfigOption::Points(v) => v
                .iter()
                .map(|p| format!("{}x{}", format_double(p.x), format_double(p.y)))
                .collect(),
            _ => {
                // Everything else has a 1:1 mapping between items and their scalar form.
                let s = self.serialize()?;
                if self.is_vector() {
                    if s.is_empty() {
                        Vec::new()
                    } else {
                        s.split(',').map(|x| x.to_string()).collect()
                    }
                } else {
                    vec![s]
                }
            }
        })
    }

    /// `ConfigOption::deserialize()`. Returns `Ok(false)` when the string could not
    /// be parsed (upstream returns `false`); returns `Err` for the cases where
    /// upstream throws (`nil` into a non-nullable option).
    pub fn deserialize(&mut self, str: &str, append: bool) -> ConfigResult<bool> {
        match self {
            ConfigOption::Float(v) | ConfigOption::Percent(v) => match parse_leading_f64(str) {
                Some(x) => {
                    *v = x;
                    Ok(true)
                }
                None => Ok(false),
            },
            ConfigOption::Int(v) => match parse_leading_i32(str) {
                Some(x) => {
                    *v = x;
                    Ok(true)
                }
                None => Ok(false),
            },
            ConfigOption::FloatOrPercent(v) => {
                v.percent = str.contains('%');
                match parse_leading_f64(str) {
                    Some(x) => {
                        v.value = x;
                        Ok(true)
                    }
                    None => Ok(false),
                }
            }
            ConfigOption::String(v) => match unescape_string_cstyle(str) {
                Some(s) => {
                    *v = s;
                    Ok(true)
                }
                None => Ok(false),
            },
            ConfigOption::Strings(v) => {
                if !append {
                    v.clear();
                }
                Ok(unescape_strings_cstyle(str, v))
            }
            ConfigOption::Bool(v) => {
                // Orca: take the first value if the input is an array.
                match str.split(',').next() {
                    Some(item) => match item.trim() {
                        "1" => {
                            *v = true;
                            Ok(true)
                        }
                        "0" => {
                            *v = false;
                            Ok(true)
                        }
                        _ => Ok(false),
                    },
                    None => Ok(false),
                }
            }
            ConfigOption::Point(p) => Ok(parse_point2(str).map(|q| *p = q).is_some()),
            ConfigOption::Point3(p) => Ok(parse_point3(str).map(|q| *p = q).is_some()),
            ConfigOption::Points(values) => {
                if !append {
                    values.clear();
                }
                for point_str in split_getline(str, ',') {
                    values.push(parse_point_xy(point_str));
                }
                Ok(true)
            }
            ConfigOption::Floats { values, nullable } | ConfigOption::Percents { values, nullable } => {
                if !append {
                    values.clear();
                }
                if str.is_empty() {
                    values.push(0.0);
                    return Ok(true);
                }
                for item in split_getline(str, ',') {
                    let item = item.trim();
                    if item == "nil" {
                        if !*nullable {
                            return Err(ConfigError::configuration(
                                "Deserializing nil into a non-nullable object",
                            ));
                        }
                        values.push(f64::NAN);
                    } else {
                        values.push(parse_leading_f64(item).unwrap_or(0.0));
                    }
                }
                Ok(true)
            }
            ConfigOption::Ints { values, nullable } => {
                if !append {
                    values.clear();
                }
                for item in split_getline(str, ',') {
                    let item = item.trim();
                    if item == "nil" {
                        if !*nullable {
                            return Err(ConfigError::configuration(
                                "Deserializing nil into a non-nullable object",
                            ));
                        }
                        values.push(INTS_NIL);
                    } else {
                        values.push(parse_leading_i32(item).unwrap_or(0));
                    }
                }
                Ok(true)
            }
            ConfigOption::FloatsOrPercents { values, nullable } => {
                if !append {
                    values.clear();
                }
                for item in split_getline(str, ',') {
                    let item = item.trim();
                    if item == "nil" {
                        if !*nullable {
                            return Err(ConfigError::configuration(
                                "Deserializing nil into a non-nullable object",
                            ));
                        }
                        values.push(FloatOrPercent {
                            value: f64::NAN,
                            percent: false,
                        });
                    } else {
                        let percent = item.contains('%');
                        let value = parse_leading_f64(item).unwrap_or(0.0);
                        values.push(FloatOrPercent { value, percent });
                    }
                }
                Ok(true)
            }
            ConfigOption::Bools { .. } => Ok(self.deserialize_bools_with_substitutions(
                str,
                append,
                DeserializationSubstitution::Disabled,
            )? == DeserializationResult::Loaded),
            ConfigOption::Enum { value, keys } => match keys.and_then(|m| m.value_of(str)) {
                Some(v) => {
                    *value = v;
                    Ok(true)
                }
                None => Ok(false),
            },
            ConfigOption::Enums {
                values,
                nullable,
                keys,
            } => {
                if !append {
                    values.clear();
                }
                for item in split_getline(str, ',') {
                    let item = item.trim();
                    if item == "nil" {
                        if !*nullable {
                            return Err(ConfigError::configuration(
                                "Deserializing nil into a non-nullable object",
                            ));
                        }
                        values.push(INTS_NIL);
                    } else {
                        match keys.and_then(|m| m.value_of(item)) {
                            Some(v) => values.push(v),
                            None => return Ok(false),
                        }
                    }
                }
                Ok(true)
            }
            ConfigOption::PointsGroups(groups) => {
                if !append {
                    groups.clear();
                }
                for group_str in split_getline(str, '#') {
                    let group = split_getline(group_str, ',')
                        .into_iter()
                        .map(parse_point_xy)
                        .collect();
                    groups.push(group);
                }
                Ok(true)
            }
            ConfigOption::IntsGroups(groups) => {
                if !append {
                    groups.clear();
                }
                for group_str in split_getline(str, '#') {
                    let group = split_getline(group_str, ',')
                        .into_iter()
                        .map(|v| parse_leading_i32(v).unwrap_or(0))
                        .collect();
                    groups.push(group);
                }
                Ok(true)
            }
        }
    }

    /// `ConfigOptionBoolsTempl::deserialize_with_substitutions()`.
    pub fn deserialize_bools_with_substitutions(
        &mut self,
        str: &str,
        append: bool,
        substitution: DeserializationSubstitution,
    ) -> ConfigResult<DeserializationResult> {
        let ConfigOption::Bools { values, nullable } = self else {
            return Err(ConfigError::bad_option_type(
                "deserialize_with_substitutions() on a non-coBools option",
            ));
        };
        if !append {
            values.clear();
        }
        let mut substituted = false;
        for item in split_getline(str, ',') {
            let item = item.trim();
            let new_value: u8 = if item == "nil" {
                if !*nullable {
                    return Err(ConfigError::configuration(
                        "Deserializing nil into a non-nullable object",
                    ));
                }
                BOOLS_NIL
            } else if item == "1" {
                1
            } else if item == "0" {
                0
            } else if substitution != DeserializationSubstitution::Disabled && looks_like_enum_value(item) {
                substituted = true;
                u8::from(
                    enum_looks_like_true_value(item)
                        || substitution == DeserializationSubstitution::DefaultsToTrue,
                )
            } else {
                return Ok(DeserializationResult::Failed);
            };
            values.push(new_value);
        }
        Ok(if substituted {
            DeserializationResult::Substituted
        } else {
            DeserializationResult::Loaded
        })
    }
}

fn empty_vector_error() -> ConfigError {
    ConfigError::configuration("ConfigOptionVector::get_at(): empty vector")
}

fn serialize_float_value(v: f64, nullable: bool) -> ConfigResult<String> {
    if v.is_finite() {
        Ok(format_double(v))
    } else if v.is_nan() {
        if nullable {
            Ok("nil".to_string())
        } else {
            Err(ConfigError::configuration("Serializing NaN"))
        }
    } else {
        Err(ConfigError::configuration("Serializing invalid number"))
    }
}

#[inline]
fn vec_get_at<T>(values: &[T], i: usize) -> Option<&T> {
    if values.is_empty() {
        None
    } else if i < values.len() {
        Some(&values[i])
    } else {
        Some(&values[0])
    }
}

/// `std::getline(is, item, sep)` semantics: an empty input yields no items, and a
/// trailing separator does *not* produce a trailing empty item.
fn split_getline(s: &str, sep: char) -> Vec<&str> {
    if s.is_empty() {
        return Vec::new();
    }
    let mut out: Vec<&str> = s.split(sep).collect();
    if s.ends_with(sep) {
        out.pop();
    }
    out
}

/// One `AxB` item of a `ConfigOptionPoints` serialization.
fn parse_point_xy(point_str: &str) -> Vec2d {
    let mut point = Vec2d::new(0.0, 0.0);
    let mut it = split_getline(point_str, 'x').into_iter();
    if let Some(c0) = it.next() {
        if let Some(x) = parse_leading_f64(c0) {
            point.x = x;
        }
        if let Some(c1) = it.next() {
            if let Some(y) = parse_leading_f64(c1) {
                point.y = y;
            }
        }
    }
    point
}

/// `ConfigOptionPoint::deserialize()`: `" %lf , %lf %c"` or `" %lf x %lf %c"`, both
/// of which require the whole string to be consumed by exactly two numbers.
fn parse_point2(str: &str) -> Option<Vec2d> {
    for sep in [',', 'x'] {
        let parts: Vec<&str> = str.split(sep).collect();
        if parts.len() != 2 {
            continue;
        }
        let (Some(x), Some(y)) = (parse_leading_f64(parts[0]), parse_leading_f64(parts[1])) else {
            continue;
        };
        if !is_pure_number(parts[0]) || !is_pure_number(parts[1]) {
            continue;
        }
        return Some(Vec2d::new(x, y));
    }
    None
}

/// `ConfigOptionPoint3::deserialize()`.
fn parse_point3(str: &str) -> Option<Vec3d> {
    for sep in [',', 'x'] {
        let parts: Vec<&str> = str.split(sep).collect();
        if parts.len() != 3 {
            continue;
        }
        let (Some(x), Some(y), Some(z)) = (
            parse_leading_f64(parts[0]),
            parse_leading_f64(parts[1]),
            parse_leading_f64(parts[2]),
        ) else {
            continue;
        };
        if !parts.iter().all(|p| is_pure_number(p)) {
            continue;
        }
        return Some(Vec3d::new(x, y, z));
    }
    None
}

/// Whether the token consists of a number and surrounding whitespace only, i.e.
/// whether `sscanf`'s trailing `%c` conversion would fail (which is what upstream
/// requires for a successful point parse).
fn is_pure_number(s: &str) -> bool {
    let t = s.trim();
    if t.is_empty() {
        return false;
    }
    let mut seen_digit = false;
    let mut seen_dot = false;
    let mut seen_exp = false;
    for (i, c) in t.char_indices() {
        match c {
            '+' | '-' => {
                if i != 0 {
                    let prev = t.as_bytes()[i - 1];
                    if prev != b'e' && prev != b'E' {
                        return false;
                    }
                }
            }
            '.' => {
                if seen_dot || seen_exp {
                    return false;
                }
                seen_dot = true;
            }
            'e' | 'E' => {
                if seen_exp || !seen_digit {
                    return false;
                }
                seen_exp = true;
            }
            c if c.is_ascii_digit() => seen_digit = true,
            _ => return false,
        }
    }
    seen_digit
}

impl PartialEq for ConfigOption {
    fn eq(&self, other: &Self) -> bool {
        use ConfigOption::*;
        match (self, other) {
            // `ConfigOptionFloat::operator==` (Config.hpp:765) and the
            // `ConfigOptionPercent` that derives from it: `is_approx`, not
            // `==`, since `f91971baf`.
            (Float(a), Float(b)) | (Percent(a), Percent(b)) => {
                crate::libslic3r::is_approx_f64(*a, *b, crate::libslic3r::EPSILON)
            }
            (Int(a), Int(b)) => a == b,
            (String(a), String(b)) => a == b,
            (Strings(a), Strings(b)) => a == b,
            (FloatOrPercent(a), FloatOrPercent(b)) => a == b,
            (Point(a), Point(b)) => a == b,
            (Point3(a), Point3(b)) => a == b,
            (Points(a), Points(b)) => a == b,
            (Bool(a), Bool(b)) => a == b,
            (Bools { values: a, .. }, Bools { values: b, .. }) => a == b,
            (Ints { values: a, .. }, Ints { values: b, .. }) => a == b,
            (Enum { value: a, .. }, Enum { value: b, .. }) => a == b,
            (Enums { values: a, .. }, Enums { values: b, .. }) => a == b,
            (
                Floats {
                    values: a,
                    nullable: na,
                },
                Floats {
                    values: b,
                    nullable: nb,
                },
            )
            | (
                Percents {
                    values: a,
                    nullable: na,
                },
                Percents {
                    values: b,
                    nullable: nb,
                },
            ) => floats_equal(a, b, *na || *nb),
            (
                FloatsOrPercents {
                    values: a,
                    nullable: na,
                },
                FloatsOrPercents {
                    values: b,
                    nullable: nb,
                },
            ) => {
                if *na || *nb {
                    a.len() == b.len()
                        && a.iter()
                            .zip(b.iter())
                            .all(|(x, y)| (x.value.is_nan() && y.value.is_nan()) || x == y)
                } else {
                    a == b
                }
            }
            (PointsGroups(a), PointsGroups(b)) => a == b,
            (IntsGroups(a), IntsGroups(b)) => a == b,
            _ => false,
        }
    }
}

/// `ConfigOptionFloatsTempl::vectors_equal` (Config.hpp:912-923, OrcaSlicer
/// v2.3.2).
///
/// The asymmetry is upstream's and is preserved: the nullable branch compares
/// element-wise with `is_approx`, while the non-nullable branch keeps the exact
/// `v1 == v2` because, in upstream's words, "the default vector compare is
/// cheaper". So `machine_max_acceleration_x` (non-nullable) compares exactly
/// and `filament_retraction_speed` (nullable) compares to 1e-4.
fn floats_equal(a: &[f64], b: &[f64], nullable: bool) -> bool {
    if nullable {
        a.len() == b.len()
            && a.iter().zip(b.iter()).all(|(x, y)| {
                (x.is_nan() && y.is_nan())
                    || crate::libslic3r::is_approx_f64(*x, *y, crate::libslic3r::EPSILON)
            })
    } else {
        a == b
    }
}

impl fmt::Display for ConfigOption {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.serialize() {
            Ok(s) => f.write_str(&s),
            Err(_) => f.write_str("<invalid>"),
        }
    }
}

// ---------------------------------------------------------------------------
// ConfigOptionDef / ConfigDef
// ---------------------------------------------------------------------------

/// `ConfigOptionDef`. GUI-only members (label, tooltip, sidetext, widths, ...) are
/// not ported; everything that affects parsing or value resolution is.
#[derive(Debug, Clone)]
pub struct ConfigOptionDef {
    pub opt_key: String,
    pub ty: ConfigOptionType,
    pub nullable: bool,
    pub default_value: Option<ConfigOption>,
    /// GUI category; kept because the CLI help groups by it.
    pub category: &'static str,
    pub printer_technology: PrinterTechnology,
    /// For `coFloatOrPercent`: the key this option is a ratio of.
    pub ratio_over: &'static str,
    /// `ConfigOptionDef::min`. **`float`, not `int`.** Until v2.3.2 these were
    /// `int`, defaulting to `INT_MIN`/`INT_MAX`, so every fractional bound
    /// `PrintConfig.cpp` wrote (`def->min = 0.01`) truncated to `0` and did
    /// nothing. `dc27345b0` made them `float` with `-FLT_MAX`/`FLT_MAX`
    /// defaults, which is when those bounds started to bite
    /// (Config.hpp:461-463, OrcaSlicer v2.3.2).
    pub min: f32,
    pub max: f32,
    pub max_literal: f64,
    pub mode: ConfigOptionMode,
    /// Legacy names for this option.
    pub aliases: Vec<String>,
    /// One value defining several options (e.g. `solid_layers`).
    pub shortcut: Vec<String>,
    pub enum_values: Vec<String>,
    pub enum_keys_map: Option<EnumMap>,
    pub cli: Option<&'static str>,
}

/// `ConfigOptionDef::nocli`.
pub const NOCLI: &str = "~~~noCLI";

/// The literal types `PrintConfig.cpp` writes into `def->min` / `def->max`.
///
/// Upstream assigns to a `float` member, so `def->min = 0` and `def->min = 0.01`
/// are the same statement with different implicit conversions. Rust has no
/// implicit numeric conversion and no default arguments, so the two literal
/// forms are admitted through this trait instead of rewriting 458 call sites
/// into `0.0f32`. The stored value is the `f32` upstream stores.
pub trait IntoBound {
    fn into_bound(self) -> f32;
}
impl IntoBound for i32 {
    #[inline]
    fn into_bound(self) -> f32 {
        self as f32
    }
}
impl IntoBound for f32 {
    #[inline]
    fn into_bound(self) -> f32 {
        self
    }
}
impl IntoBound for f64 {
    #[inline]
    fn into_bound(self) -> f32 {
        self as f32
    }
}

impl ConfigOptionDef {
    pub fn new(opt_key: impl Into<String>, ty: ConfigOptionType) -> Self {
        Self {
            opt_key: opt_key.into(),
            ty,
            nullable: false,
            default_value: None,
            category: "",
            printer_technology: PrinterTechnology::Unknown,
            ratio_over: "",
            min: -f32::MAX,
            max: f32::MAX,
            max_literal: 1.0,
            mode: ConfigOptionMode::Simple,
            aliases: Vec::new(),
            shortcut: Vec::new(),
            enum_values: Vec::new(),
            enum_keys_map: None,
            cli: None,
        }
    }

    pub fn is_scalar(&self) -> bool {
        self.ty.is_scalar()
    }

    /// `ConfigOptionDef::is_value_valid(value, max_precision = 4)`
    /// (Config.cpp:103-118, OrcaSlicer v2.3.2). New in v2.3.2; it replaced the
    /// four open-coded `v < min || v > max` tests in `validate(FullPrintConfig)`.
    ///
    /// It is not a plain range test. Three upstream quirks are preserved:
    ///
    /// * `NaN` is the nil marker, and is valid exactly for a nullable option;
    /// * when `min == 0` a negative value is rejected **before** the
    ///   tolerance below can rescue it, so `-1e-9` fails against `min = 0`
    ///   even though it is within `ep` of it;
    /// * a value within `10^-max_precision` of *either* bound is accepted,
    ///   which is how a profile that stores `0.0100` against `min = 0.01`
    ///   survives the round trip.
    ///
    /// The comparison against `min`/`max` is done after widening the `f32`
    /// bound to `f64`, as upstream does (`(double) this->min`).
    pub fn is_value_valid(&self, value: f64) -> bool {
        self.is_value_valid_with_precision(value, 4)
    }

    /// `is_value_valid` with the `max_precision` upstream defaults to 4.
    pub fn is_value_valid_with_precision(&self, value: f64, max_precision: i32) -> bool {
        // Special handling for the nil values: the nil value is a valid one
        // only for nullable options.
        if value.is_nan() {
            return self.nullable;
        }
        // Special handling of 0.
        if self.min == 0.0 && value < 0.0 {
            return false;
        }
        let ep = 0.1f64.powi(max_precision);
        if crate::libslic3r::is_approx_f64(value, f64::from(self.min), ep)
            || crate::libslic3r::is_approx_f64(value, f64::from(self.max), ep)
        {
            return true;
        }
        f64::from(self.min) <= value && value <= f64::from(self.max)
    }

    pub fn has_enum_value(&self, value: &str) -> bool {
        self.enum_values.iter().any(|v| v == value)
    }

    /// `ConfigOptionDef::create_empty_option()`.
    pub fn create_empty_option(&self) -> ConfigResult<ConfigOption> {
        use ConfigOptionType as T;
        let n = self.nullable;
        Ok(match self.ty {
            T::Float => ConfigOption::Float(0.0),
            T::Floats => ConfigOption::Floats {
                values: Vec::new(),
                nullable: n,
            },
            T::Int => ConfigOption::Int(0),
            T::Ints => ConfigOption::Ints {
                values: Vec::new(),
                nullable: n,
            },
            T::String => ConfigOption::String(String::new()),
            T::Strings => ConfigOption::Strings(Vec::new()),
            T::Percent => ConfigOption::Percent(0.0),
            T::Percents => ConfigOption::Percents {
                values: Vec::new(),
                nullable: n,
            },
            T::FloatOrPercent => ConfigOption::FloatOrPercent(FloatOrPercent::default()),
            T::FloatsOrPercents => ConfigOption::FloatsOrPercents {
                values: Vec::new(),
                nullable: n,
            },
            T::Point => ConfigOption::Point(Vec2d::new(0.0, 0.0)),
            T::Points => ConfigOption::Points(Vec::new()),
            T::Point3 => ConfigOption::Point3(Vec3d::new(0.0, 0.0, 0.0)),
            T::Bool => ConfigOption::Bool(false),
            T::Bools => ConfigOption::Bools {
                values: Vec::new(),
                nullable: n,
            },
            T::Enum => ConfigOption::Enum {
                value: 0,
                keys: self.enum_keys_map,
            },
            T::Enums => ConfigOption::Enums {
                values: Vec::new(),
                nullable: n,
                keys: self.enum_keys_map,
            },
            T::PointsGroups => ConfigOption::PointsGroups(Vec::new()),
            T::IntsGroups => ConfigOption::IntsGroups(Vec::new()),
            T::None => {
                return Err(ConfigError::configuration(format!(
                    "Unknown option type for option {}",
                    self.opt_key
                )))
            }
        })
    }

    /// `ConfigOptionDef::create_default_option()`.
    pub fn create_default_option(&self) -> ConfigResult<ConfigOption> {
        match &self.default_value {
            Some(v) => {
                let mut opt = v.clone();
                match &mut opt {
                    ConfigOption::Enum { keys, .. } => *keys = self.enum_keys_map,
                    ConfigOption::Enums { keys, .. } => *keys = self.enum_keys_map,
                    _ => {}
                }
                Ok(opt)
            }
            None => self.create_empty_option(),
        }
    }

    /// `ConfigOptionDef::cli_args()`.
    pub fn cli_args(&self, key: &str) -> Vec<String> {
        match self.cli {
            Some(NOCLI) => Vec::new(),
            Some(cli) if !cli.is_empty() => cli.split('|').map(|s| s.to_string()).collect(),
            _ => vec![key.replace('_', "-")],
        }
    }

    // -- builder helpers used by the PrintConfigDef constructor --------------
    pub fn set_default_value(&mut self, v: ConfigOption) -> &mut Self {
        self.default_value = Some(v);
        self
    }
    pub fn set_category(&mut self, c: &'static str) -> &mut Self {
        self.category = c;
        self
    }
    pub fn set_ratio_over(&mut self, r: &'static str) -> &mut Self {
        self.ratio_over = r;
        self
    }
    pub fn set_min(&mut self, v: impl IntoBound) -> &mut Self {
        self.min = v.into_bound();
        self
    }
    pub fn set_max(&mut self, v: impl IntoBound) -> &mut Self {
        self.max = v.into_bound();
        self
    }
    pub fn set_max_literal(&mut self, v: f64) -> &mut Self {
        self.max_literal = v;
        self
    }
    pub fn set_mode(&mut self, m: ConfigOptionMode) -> &mut Self {
        self.mode = m;
        self
    }
    pub fn set_aliases(&mut self, a: &[&str]) -> &mut Self {
        self.aliases = a.iter().map(|s| s.to_string()).collect();
        self
    }
    pub fn set_shortcut(&mut self, s: &[&str]) -> &mut Self {
        self.shortcut = s.iter().map(|x| x.to_string()).collect();
        self
    }
    pub fn set_enum_values(&mut self, v: &[&str]) -> &mut Self {
        self.enum_values = v.iter().map(|s| s.to_string()).collect();
        self
    }
    pub fn set_enum_keys_map(&mut self, m: EnumMap) -> &mut Self {
        self.enum_keys_map = Some(m);
        self
    }
    pub fn set_cli(&mut self, c: &'static str) -> &mut Self {
        self.cli = Some(c);
        self
    }
    pub fn set_printer_technology(&mut self, t: PrinterTechnology) -> &mut Self {
        self.printer_technology = t;
        self
    }
    /// Convenience for `coEnum` options: default value, keys map and `enum_values`
    /// all derive from the ported Rust enum.
    pub fn set_enum<T: ConfigEnum>(&mut self, default: T) -> &mut Self {
        let map = *T::enum_map();
        self.enum_keys_map = Some(map);
        self.enum_values = map.names();
        self.default_value = Some(ConfigOption::Enum {
            value: default.to_i32(),
            keys: Some(map),
        });
        self
    }
}

/// `ConfigDef`: the map from an option key to its definition.
#[derive(Debug, Default, Clone)]
pub struct ConfigDef {
    pub options: BTreeMap<String, ConfigOptionDef>,
}

impl ConfigDef {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn has(&self, opt_key: &str) -> bool {
        self.options.contains_key(opt_key)
    }
    pub fn get(&self, opt_key: &str) -> Option<&ConfigOptionDef> {
        self.options.get(opt_key)
    }
    pub fn keys(&self) -> Vec<String> {
        self.options.keys().cloned().collect()
    }
    pub fn is_empty(&self) -> bool {
        self.options.is_empty()
    }
    pub fn len(&self) -> usize {
        self.options.len()
    }
    /// `ConfigDef::add()`.
    pub fn add(&mut self, opt_key: &str, ty: ConfigOptionType) -> &mut ConfigOptionDef {
        self.options
            .entry(opt_key.to_string())
            .or_insert_with(|| ConfigOptionDef::new(opt_key, ty))
    }
    /// `ConfigDef::add_nullable()`.
    pub fn add_nullable(&mut self, opt_key: &str, ty: ConfigOptionType) -> &mut ConfigOptionDef {
        let def = self
            .options
            .entry(opt_key.to_string())
            .or_insert_with(|| ConfigOptionDef::new(opt_key, ty));
        def.nullable = true;
        def
    }
    /// Resolve `opt_key`, following `aliases` like `set_deserialize_raw()` does.
    pub fn resolve(&self, opt_key: &str) -> Option<(&str, &ConfigOptionDef)> {
        if let Some((k, d)) = self.options.get_key_value(opt_key) {
            return Some((k.as_str(), d));
        }
        for (k, d) in &self.options {
            if d.aliases.iter().any(|a| a == opt_key) {
                return Some((k.as_str(), d));
            }
        }
        None
    }
}

// ---------------------------------------------------------------------------
// Substitutions
// ---------------------------------------------------------------------------

/// `ConfigSubstitution`.
#[derive(Debug, Clone)]
pub struct ConfigSubstitution {
    pub opt_key: String,
    pub old_value: String,
    pub new_value: ConfigOption,
}

/// `ConfigSubstitutionContext`.
#[derive(Debug, Clone)]
pub struct ConfigSubstitutionContext {
    pub rule: ForwardCompatibilitySubstitutionRule,
    pub substitutions: Vec<ConfigSubstitution>,
    pub unrecognized_keys: Vec<String>,
}

impl ConfigSubstitutionContext {
    pub fn new(rule: ForwardCompatibilitySubstitutionRule) -> Self {
        Self {
            rule,
            substitutions: Vec::new(),
            unrecognized_keys: Vec::new(),
        }
    }
    pub fn is_empty(&self) -> bool {
        self.substitutions.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ostream_double_formatting() {
        assert_eq!(format_double(0.2), "0.2");
        assert_eq!(format_double(0.0), "0");
        assert_eq!(format_double(1.0), "1");
        assert_eq!(format_double(-1.5), "-1.5");
        assert_eq!(format_double(1234567.0), "1.23457e+06");
        assert_eq!(format_double(0.0000001), "1e-07");
        assert_eq!(format_double(100.0), "100");
        assert_eq!(format_double(1.0 / 3.0), "0.333333");
    }

    #[test]
    fn float_round_trip() {
        let mut o = ConfigOption::Float(0.0);
        assert!(o.deserialize("0.35", false).unwrap());
        assert_eq!(o.serialize().unwrap(), "0.35");
    }

    #[test]
    fn percent_and_float_or_percent() {
        let mut p = ConfigOption::Percent(0.0);
        assert!(p.deserialize("20%", false).unwrap());
        assert_eq!(p.serialize().unwrap(), "20%");
        assert_eq!(p.get_abs_value(50.0).unwrap(), 10.0);

        let mut f = ConfigOption::FloatOrPercent(FloatOrPercent::default());
        assert!(f.deserialize("50%", false).unwrap());
        assert_eq!(f.serialize().unwrap(), "50%");
        assert_eq!(f.get_abs_value(0.4).unwrap(), 0.2);
        assert!(f.deserialize("0.45", false).unwrap());
        assert_eq!(f.serialize().unwrap(), "0.45");
        assert_eq!(f.get_abs_value(0.4).unwrap(), 0.45);
    }

    #[test]
    fn nullable_vectors() {
        let mut o = ConfigOption::floats_nullable(vec![]);
        assert!(o.deserialize("1,nil,3", false).unwrap());
        assert_eq!(o.serialize().unwrap(), "1,nil,3");
        assert!(o.is_nil_at(1));
        assert!(!o.is_nil());

        let mut bad = ConfigOption::floats(vec![]);
        assert!(bad.deserialize("1,nil", false).is_err());
    }

    #[test]
    fn strings_escaping() {
        let mut o = ConfigOption::Strings(Vec::new());
        assert!(o.deserialize("a;\"b c\";d", false).unwrap());
        match &o {
            ConfigOption::Strings(v) => assert_eq!(v, &["a", "b c", "d"]),
            _ => unreachable!(),
        }
        assert_eq!(o.serialize().unwrap(), "a;\"b c\";d");
    }

    #[test]
    fn points_grammar() {
        let mut o = ConfigOption::Points(Vec::new());
        assert!(o.deserialize("0x0,200x0,200x200,0x200", false).unwrap());
        assert_eq!(o.size(), 4);
        assert_eq!(o.serialize().unwrap(), "0x0,200x0,200x200,0x200");

        let mut p = ConfigOption::Point(Vec2d::new(0.0, 0.0));
        assert!(p.deserialize("10x20", false).unwrap());
        assert_eq!(p.serialize().unwrap(), "10,20");
        assert!(p.deserialize("5,6", false).unwrap());
        assert_eq!(p.serialize().unwrap(), "5,6");
    }

    #[test]
    fn get_at_falls_back_to_front() {
        let o = ConfigOption::floats(vec![1.5, 2.5]);
        assert_eq!(o.get_float_at(0).unwrap(), 1.5);
        assert_eq!(o.get_float_at(1).unwrap(), 2.5);
        assert_eq!(o.get_float_at(7).unwrap(), 1.5);
    }

    #[test]
    fn bools_substitution() {
        let mut o = ConfigOption::bools(vec![]);
        assert_eq!(
            o.deserialize_bools_with_substitutions(
                "enabled,disabled",
                false,
                DeserializationSubstitution::DefaultsToFalse
            )
            .unwrap(),
            DeserializationResult::Substituted
        );
        assert_eq!(o.serialize().unwrap(), "1,0");
        assert_eq!(
            o.deserialize_bools_with_substitutions("1,0", false, DeserializationSubstitution::Disabled)
                .unwrap(),
            DeserializationResult::Loaded
        );
    }
}
