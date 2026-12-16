//! Port of libslic3r/PlaceholderParser.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! The macro language every custom G-code block is written in: `{...}` code
//! blocks, `[legacy_variable]` expansion, arithmetic / boolean / comparison
//! operators, `{if}{elsif}{else}{endif}`, the built-in functions, vector
//! indexing and configuration lookups.
//!
//! Upstream implements this as a Boost.Spirit Qi grammar. Spirit has no Rust
//! equivalent, so the grammar is transcribed into a hand-written recursive
//! descent parser whose rule functions carry the upstream rule names
//! ([`Parser::text_block`], [`Parser::conditional_expression`],
//! [`Parser::unary_expression`], ...) and whose alternatives are tried in the
//! upstream order, so that operator precedence, greediness and evaluation order
//! all match. Spirit's expectation operator `>` (a hard error) and its sequence
//! operator `>>` (a soft, backtrackable failure) become [`PErr::Hard`] and
//! [`PErr::Soft`].
//!
//! Deliberate deviations, each documented at its definition:
//!
//! * `OptWithPos` holds an owned `ConfigOption` clone rather than a
//!   `const ConfigOption*`, so that reads and writes of the same variable store
//!   do not fight the borrow checker.
//! * `m_external_config` is owned here instead of borrowed.
//! * `std::regex` becomes the small backtracking matcher in [`regex`]; it covers
//!   the ECMAScript subset that appears in slicer profiles and reports an error
//!   for anything beyond it, rather than silently mis-matching.
//! * `std::uniform_int_distribution` / `std::uniform_real_distribution` are
//!   libstdc++ implementation details; [`ContextData::rng`] is a faithful
//!   MT19937 but the mapping onto a range is our own, so `random()` produces a
//!   different (still deterministic) sequence.
//!
//! Not ported: `PlaceholderParser::update_user_name()` (reads the OS user name,
//! GUI-only), the `switch_output` rule (commented out upstream), and the
//! `Flow::extrusion_width()` hook of `scalar_variable_to_expr` (flagged with a
//! `TODO(wave-4)` at its site).

use std::collections::BTreeMap;
use std::fmt;

use crate::config::{ConfigOption, ConfigOptionType};
use crate::print_config::{print_config_def, ConfigBase, DynamicConfig, DynamicPrintConfig};

// ---------------------------------------------------------------------------
// Errors
// ---------------------------------------------------------------------------

/// `Slic3r::PlaceholderParserError`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PlaceholderParserError {
    pub message: String,
}

impl fmt::Display for PlaceholderParserError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for PlaceholderParserError {}

impl From<PlaceholderParserError> for crate::libslic3r::SlicingError {
    fn from(e: PlaceholderParserError) -> Self {
        crate::libslic3r::SlicingError::Runtime(e.message)
    }
}

/// Spirit's two failure modes. `Soft` is a plain rule mismatch, which lets the
/// enclosing alternative backtrack; `Hard` is `qi::expectation_failure`, raised
/// by the `>` operator and by every `throw_exception` in the upstream semantic
/// actions, and is never caught by an alternative.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PErr {
    Soft,
    Hard(String),
}

type PResult<T> = Result<T, PErr>;

fn hard<T>(msg: impl Into<String>) -> PResult<T> {
    Err(PErr::Hard(msg.into()))
}

// ---------------------------------------------------------------------------
// MT19937 + ContextData
// ---------------------------------------------------------------------------

/// `std::mt19937`.
#[derive(Debug, Clone)]
pub struct Mt19937 {
    state: [u32; 624],
    index: usize,
}

impl Default for Mt19937 {
    /// libstdc++ default-constructs `mt19937` with the seed 5489.
    fn default() -> Self {
        Self::new(5489)
    }
}

impl Mt19937 {
    pub fn new(seed: u32) -> Self {
        let mut state = [0u32; 624];
        state[0] = seed;
        for i in 1..624 {
            state[i] = 1812433253u32
                .wrapping_mul(state[i - 1] ^ (state[i - 1] >> 30))
                .wrapping_add(i as u32);
        }
        Self { state, index: 624 }
    }

    fn generate(&mut self) {
        const MATRIX_A: u32 = 0x9908_b0df;
        const UPPER_MASK: u32 = 0x8000_0000;
        const LOWER_MASK: u32 = 0x7fff_ffff;
        for i in 0..624 {
            let y = (self.state[i] & UPPER_MASK) | (self.state[(i + 1) % 624] & LOWER_MASK);
            let mut next = self.state[(i + 397) % 624] ^ (y >> 1);
            if y & 1 != 0 {
                next ^= MATRIX_A;
            }
            self.state[i] = next;
        }
        self.index = 0;
    }

    pub fn next_u32(&mut self) -> u32 {
        if self.index >= 624 {
            self.generate();
        }
        let mut y = self.state[self.index];
        self.index += 1;
        y ^= y >> 11;
        y ^= (y << 7) & 0x9d2c_5680;
        y ^= (y << 15) & 0xefc6_0000;
        y ^= y >> 18;
        y
    }

    /// A uniform double in `[0, 1)` built from two draws. Not libstdc++'s
    /// `generate_canonical`; see the module doc.
    pub fn next_f64(&mut self) -> f64 {
        let a = f64::from(self.next_u32() >> 5);
        let b = f64::from(self.next_u32() >> 6);
        (a * 67_108_864.0 + b) / 9_007_199_254_740_992.0
    }
}

/// `PlaceholderParser::ContextData`.
#[derive(Debug, Default)]
pub struct ContextData {
    pub rng: Mt19937,
    /// If set, this dictionary is used by the scripts to define user variables
    /// and to persist them between `PlaceholderParser::process()` invocations.
    pub global_config: Option<DynamicConfig>,
}

// ---------------------------------------------------------------------------
// expr
// ---------------------------------------------------------------------------

/// `client::expr`: the dynamically typed value the expression evaluator works on.
#[derive(Debug, Clone, PartialEq, Default)]
pub enum Expr {
    /// `TYPE_EMPTY`: inside an `if`/`else` block that is being skipped.
    #[default]
    Empty,
    Bool(bool),
    Int(i32),
    Double(f64),
    String(String),
}

impl Expr {
    /// `expr::numeric_type()`.
    pub fn numeric_type(&self) -> bool {
        matches!(self, Expr::Int(_) | Expr::Double(_))
    }

    /// `expr::as_i()`.
    pub fn as_i(&self) -> i32 {
        match self {
            Expr::Int(i) => *i,
            Expr::Double(d) => *d as i32,
            _ => 0,
        }
    }

    /// `expr::as_i_rounded()`.
    pub fn as_i_rounded(&self) -> i32 {
        match self {
            Expr::Int(i) => *i,
            Expr::Double(d) => d.round() as i32,
            _ => 0,
        }
    }

    /// `expr::as_d()`.
    pub fn as_d(&self) -> f64 {
        match self {
            Expr::Double(d) => *d,
            Expr::Int(i) => f64::from(*i),
            _ => 0.,
        }
    }

    /// `expr::to_string()`. A double is rendered by `std::ostringstream`'s
    /// default format, i.e. six significant digits with no trailing zeros.
    #[allow(clippy::inherent_to_string)]
    pub fn to_string(&self) -> String {
        match self {
            Expr::Empty => String::new(),
            Expr::Bool(b) => if *b { "true" } else { "false" }.to_string(),
            Expr::Int(i) => i.to_string(),
            Expr::Double(d) => crate::gcode::gcode_writer::ostream_double(*d),
            Expr::String(s) => s.clone(),
        }
    }

    fn throw_if_not_numeric(&self, msg: &str) -> PResult<()> {
        if self.numeric_type() {
            Ok(())
        } else {
            hard(msg)
        }
    }
}

// ---------------------------------------------------------------------------
// A tiny ECMAScript-subset regular expression matcher
// ---------------------------------------------------------------------------

/// A stand-in for `std::regex` (see the module doc). Supports literals, `.`,
/// character classes `[...]` with ranges and negation, the escapes
/// `\d \D \w \W \s \S` plus escaped literals, groups `(...)` and `(?:...)`,
/// alternation `|`, and the greedy quantifiers `* + ? {m} {m,} {m,n}`.
/// Anything else is reported as a compilation error rather than mis-matched.
pub mod regex {
    #[derive(Debug, Clone)]
    enum Node {
        Char(char),
        Any,
        Class {
            negated: bool,
            items: Vec<ClassItem>,
        },
        Group(Box<Alt>),
        Repeat {
            node: Box<Node>,
            min: usize,
            max: Option<usize>,
        },
    }

    #[derive(Debug, Clone)]
    enum ClassItem {
        Char(char),
        Range(char, char),
        Digit(bool),
        Word(bool),
        Space(bool),
    }

    #[derive(Debug, Clone)]
    struct Seq(Vec<Node>);
    #[derive(Debug, Clone)]
    struct Alt(Vec<Seq>);

    struct P<'a> {
        s: &'a [char],
        i: usize,
    }

    impl P<'_> {
        fn alt(&mut self) -> Result<Alt, String> {
            let mut branches = vec![self.seq()?];
            while self.peek() == Some('|') {
                self.i += 1;
                branches.push(self.seq()?);
            }
            Ok(Alt(branches))
        }

        fn seq(&mut self) -> Result<Seq, String> {
            let mut out = Vec::new();
            while let Some(c) = self.peek() {
                if c == '|' || c == ')' {
                    break;
                }
                let atom = self.atom()?;
                out.push(self.quantifier(atom)?);
            }
            Ok(Seq(out))
        }

        fn quantifier(&mut self, node: Node) -> Result<Node, String> {
            let (min, max) = match self.peek() {
                Some('*') => {
                    self.i += 1;
                    (0, None)
                }
                Some('+') => {
                    self.i += 1;
                    (1, None)
                }
                Some('?') => {
                    self.i += 1;
                    (0, Some(1))
                }
                Some('{') => {
                    // Only a numeric repetition is a quantifier; a bare `{` is a literal.
                    let save = self.i;
                    self.i += 1;
                    let min = self.number();
                    match (min, self.peek()) {
                        (Some(m), Some('}')) => {
                            self.i += 1;
                            (m, Some(m))
                        }
                        (Some(m), Some(',')) => {
                            self.i += 1;
                            let max = self.number();
                            if self.peek() != Some('}') {
                                return Err("unbalanced { in a repetition".to_string());
                            }
                            self.i += 1;
                            (m, max)
                        }
                        _ => {
                            self.i = save;
                            return Ok(node);
                        }
                    }
                }
                _ => return Ok(node),
            };
            if self.peek() == Some('?') {
                return Err("lazy quantifiers are not supported".to_string());
            }
            Ok(Node::Repeat {
                node: Box::new(node),
                min,
                max,
            })
        }

        fn number(&mut self) -> Option<usize> {
            let start = self.i;
            while matches!(self.peek(), Some(c) if c.is_ascii_digit()) {
                self.i += 1;
            }
            if start == self.i {
                None
            } else {
                self.s[start..self.i].iter().collect::<String>().parse().ok()
            }
        }

        fn atom(&mut self) -> Result<Node, String> {
            let c = self
                .peek()
                .ok_or_else(|| "unexpected end of pattern".to_string())?;
            self.i += 1;
            match c {
                '.' => Ok(Node::Any),
                '(' => {
                    if self.peek() == Some('?') {
                        if self.s.get(self.i + 1) == Some(&':') {
                            self.i += 2;
                        } else {
                            return Err("only (?:...) groups are supported".to_string());
                        }
                    }
                    let inner = self.alt()?;
                    if self.peek() != Some(')') {
                        return Err("unbalanced ( in the pattern".to_string());
                    }
                    self.i += 1;
                    Ok(Node::Group(Box::new(inner)))
                }
                '[' => self.class(),
                '\\' => {
                    let e = self.peek().ok_or_else(|| "trailing backslash".to_string())?;
                    self.i += 1;
                    Ok(match e {
                        'd' | 'D' | 'w' | 'W' | 's' | 'S' => Node::Class {
                            negated: false,
                            items: vec![escape_class(e)],
                        },
                        'n' => Node::Char('\n'),
                        'r' => Node::Char('\r'),
                        't' => Node::Char('\t'),
                        other => Node::Char(other),
                    })
                }
                // `regex_match` anchors the whole subject, so an explicit anchor is
                // either redundant or unmatchable; refuse it rather than guess.
                '^' | '$' => Err("anchors are not supported".to_string()),
                other => Ok(Node::Char(other)),
            }
        }

        fn class(&mut self) -> Result<Node, String> {
            let negated = if self.peek() == Some('^') {
                self.i += 1;
                true
            } else {
                false
            };
            let mut items = Vec::new();
            let mut first = true;
            loop {
                let c = self
                    .peek()
                    .ok_or_else(|| "unbalanced [ in the pattern".to_string())?;
                if c == ']' && !first {
                    self.i += 1;
                    break;
                }
                first = false;
                self.i += 1;
                let lo = if c == '\\' {
                    let e = self.peek().ok_or_else(|| "trailing backslash".to_string())?;
                    self.i += 1;
                    match e {
                        'd' | 'D' | 'w' | 'W' | 's' | 'S' => {
                            items.push(escape_class(e));
                            continue;
                        }
                        'n' => '\n',
                        'r' => '\r',
                        't' => '\t',
                        other => other,
                    }
                } else {
                    c
                };
                let ranged =
                    self.peek() == Some('-') && self.s.get(self.i + 1).map(|&c| c != ']').unwrap_or(false);
                if ranged {
                    self.i += 1;
                    let hi = self.s[self.i];
                    self.i += 1;
                    items.push(ClassItem::Range(lo, hi));
                } else {
                    items.push(ClassItem::Char(lo));
                }
            }
            Ok(Node::Class { negated, items })
        }

        fn peek(&self) -> Option<char> {
            self.s.get(self.i).copied()
        }
    }

    fn escape_class(e: char) -> ClassItem {
        match e {
            'd' => ClassItem::Digit(false),
            'D' => ClassItem::Digit(true),
            'w' => ClassItem::Word(false),
            'W' => ClassItem::Word(true),
            's' => ClassItem::Space(false),
            _ => ClassItem::Space(true),
        }
    }

    fn class_item_matches(item: &ClassItem, c: char) -> bool {
        match item {
            ClassItem::Char(x) => *x == c,
            ClassItem::Range(a, b) => c >= *a && c <= *b,
            ClassItem::Digit(neg) => c.is_ascii_digit() != *neg,
            ClassItem::Word(neg) => (c.is_alphanumeric() || c == '_') != *neg,
            ClassItem::Space(neg) => c.is_whitespace() != *neg,
        }
    }

    /// A compiled pattern.
    #[derive(Debug, Clone)]
    pub struct Regex {
        root: Alt,
    }

    impl Regex {
        /// `std::regex(pattern)`; the error string stands in for `regex_error::what()`.
        pub fn new(pattern: &str) -> Result<Self, String> {
            let chars: Vec<char> = pattern.chars().collect();
            let mut p = P { s: &chars, i: 0 };
            let root = p.alt()?;
            if p.i != chars.len() {
                return Err("unbalanced ) in the pattern".to_string());
            }
            Ok(Self { root })
        }

        /// `std::regex_match(subject, re)`: the pattern must match the whole subject.
        pub fn is_match(&self, subject: &str) -> bool {
            let s: Vec<char> = subject.chars().collect();
            match_alt(&self.root, &s, 0, &mut |i| i == s.len())
        }
    }

    fn match_alt(alt: &Alt, s: &[char], pos: usize, k: &mut dyn FnMut(usize) -> bool) -> bool {
        alt.0.iter().any(|seq| match_seq(&seq.0, s, pos, k))
    }

    fn match_seq(nodes: &[Node], s: &[char], pos: usize, k: &mut dyn FnMut(usize) -> bool) -> bool {
        match nodes.split_first() {
            None => k(pos),
            Some((head, tail)) => match_node(head, s, pos, &mut |p| match_seq(tail, s, p, k)),
        }
    }

    fn match_node(node: &Node, s: &[char], pos: usize, k: &mut dyn FnMut(usize) -> bool) -> bool {
        match node {
            Node::Char(c) => pos < s.len() && s[pos] == *c && k(pos + 1),
            Node::Any => pos < s.len() && k(pos + 1),
            Node::Class { negated, items } => {
                pos < s.len()
                    && (items.iter().any(|i| class_item_matches(i, s[pos])) != *negated)
                    && k(pos + 1)
            }
            Node::Group(alt) => match_alt(alt, s, pos, k),
            Node::Repeat { node, min, max } => match_repeat(node, s, pos, *min, *max, 0, k),
        }
    }

    fn match_repeat(
        node: &Node,
        s: &[char],
        pos: usize,
        min: usize,
        max: Option<usize>,
        done: usize,
        k: &mut dyn FnMut(usize) -> bool,
    ) -> bool {
        // Greedy: try one more repetition first, then fall back to stopping here.
        let may_repeat = max.map(|m| done < m).unwrap_or(true);
        if may_repeat
            && match_node(node, s, pos, &mut |p| {
                // Guard against an infinite loop on an empty match.
                p != pos && match_repeat(node, s, p, min, max, done + 1, k)
            })
        {
            return true;
        }
        done >= min && k(pos)
    }
}

// ---------------------------------------------------------------------------
// OptWithPos
// ---------------------------------------------------------------------------

/// Which store a writable variable lives in, so that an assignment can find it
/// again. Upstream keeps a raw pointer into the store instead.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Store {
    ReadOnly,
    Outputs,
    Global,
    Local,
}

/// `client::OptWithPos`: a resolved variable reference, optionally indexed.
///
/// Deviation: `opt` is an owned clone rather than `const ConfigOption*`.
#[derive(Debug, Clone)]
struct OptWithPos {
    name: String,
    opt: Option<ConfigOption>,
    /// `OptWithPos::index`, which is `-1` upstream when absent.
    index: Option<i32>,
    writable: bool,
    store: Store,
}

impl OptWithPos {
    /// `OptWithPos::has_index()`.
    fn has_index(&self) -> bool {
        self.index.is_some()
    }
}

// ---------------------------------------------------------------------------
// PlaceholderParser
// ---------------------------------------------------------------------------

/// `class PlaceholderParser`.
#[derive(Debug, Clone, Default)]
pub struct PlaceholderParser {
    /// `PlaceholderParser::m_config`.
    config: DynamicConfig,
    /// `PlaceholderParser::m_external_config`, owned here (see the module doc).
    external_config: Option<DynamicConfig>,
}

impl PlaceholderParser {
    /// `PlaceholderParser::PlaceholderParser(external_config)`.
    pub fn new(external_config: Option<DynamicConfig>) -> Self {
        Self {
            config: DynamicConfig::new(),
            external_config,
        }
    }

    /// `PlaceholderParser::clear_config()`.
    pub fn clear_config(&mut self) {
        self.config.clear();
    }

    /// `PlaceholderParser::config()`.
    pub fn config(&self) -> &DynamicConfig {
        &self.config
    }

    /// `PlaceholderParser::config_writable()`.
    pub fn config_writable(&mut self) -> &mut DynamicConfig {
        &mut self.config
    }

    /// `PlaceholderParser::external_config()`.
    pub fn external_config(&self) -> Option<&DynamicConfig> {
        self.external_config.as_ref()
    }

    /// `PlaceholderParser::option(key)`.
    pub fn option(&self, key: &str) -> Option<&ConfigOption> {
        self.config.option(key)
    }

    /// `PlaceholderParser::set(key, ConfigOption*)`.
    pub fn set(&mut self, key: &str, opt: ConfigOption) {
        self.config.set_key_value(key, opt);
    }

    /// `PlaceholderParser::set(key, const std::string&)`.
    pub fn set_string(&mut self, key: &str, value: impl Into<String>) {
        self.set(key, ConfigOption::String(value.into()));
    }

    /// `PlaceholderParser::set(key, int)`.
    pub fn set_int(&mut self, key: &str, value: i32) {
        self.set(key, ConfigOption::Int(value));
    }

    /// `PlaceholderParser::set(key, bool)`.
    pub fn set_bool(&mut self, key: &str, value: bool) {
        self.set(key, ConfigOption::Bool(value));
    }

    /// `PlaceholderParser::set(key, double)`.
    pub fn set_float(&mut self, key: &str, value: f64) {
        self.set(key, ConfigOption::Float(value));
    }

    /// `PlaceholderParser::set(key, const std::vector<std::string>&)`.
    pub fn set_strings(&mut self, key: &str, values: Vec<String>) {
        self.set(key, ConfigOption::Strings(values));
    }

    /// `PlaceholderParser::config_diff(rhs)`: the keys of `rhs` that are missing
    /// from, or differ in, `m_config`.
    pub fn config_diff(&self, rhs: &DynamicPrintConfig) -> Vec<String> {
        let mut out = Vec::new();
        for key in rhs.keys() {
            let Some(rv) = rhs.option(&key) else { continue };
            match self.config.option(&key) {
                Some(lv) if lv == rv => {}
                _ => out.push(key),
            }
        }
        out
    }

    /// `PlaceholderParser::apply_config(config)`; returns true if modified.
    pub fn apply_config(&mut self, config: &DynamicPrintConfig) -> bool {
        let mut modified = false;
        for key in config.keys() {
            let Some(rv) = config.option(&key) else { continue };
            if self.config.option(&key) != Some(rv) {
                let v = rv.clone();
                self.config.set_key_value(&key, v);
                modified = true;
            }
        }
        modified
    }

    /// `PlaceholderParser::apply_only(config, keys)`.
    pub fn apply_only(&mut self, config: &DynamicPrintConfig, keys: &[String]) {
        for key in keys {
            if let Some(v) = config.option(key) {
                let v = v.clone();
                self.config.set_key_value(key, v);
            }
        }
    }

    /// `PlaceholderParser::apply_env_variables()`: import every `SLIC3R_*`
    /// environment variable as a string option.
    pub fn apply_env_variables(&mut self) {
        for (k, v) in std::env::vars() {
            if k.starts_with("SLIC3R_") {
                self.config.set_key_value(&k, ConfigOption::String(v));
            }
        }
    }

    /// `PlaceholderParser::update_timestamp(config)`.
    ///
    /// Deviation: upstream decomposes `time(nullptr)` with `localtime()`. This
    /// port takes the broken-down time from the caller so that the crate needs
    /// no clock dependency and the result stays deterministic under test.
    #[allow(clippy::too_many_arguments)]
    pub fn update_timestamp_with(
        config: &mut DynamicConfig,
        year: i32,
        month: i32,
        day: i32,
        hour: i32,
        minute: i32,
        second: i32,
    ) {
        config.set_key_value(
            "timestamp",
            ConfigOption::String(format!(
                "{year:04}{month:02}{day:02}-{hour:02}{minute:02}{second:02}"
            )),
        );
        config.set_key_value("year", ConfigOption::Int(year));
        config.set_key_value("month", ConfigOption::Int(month));
        config.set_key_value("day", ConfigOption::Int(day));
        config.set_key_value("hour", ConfigOption::Int(hour));
        config.set_key_value("minute", ConfigOption::Int(minute));
        config.set_key_value("second", ConfigOption::Int(second));
    }

    /// `PlaceholderParser::process(templ, current_extruder_id, config_override, config_outputs, context)`.
    pub fn process(
        &self,
        templ: &str,
        current_extruder_id: u32,
        config_override: Option<&DynamicConfig>,
        config_outputs: Option<&mut DynamicConfig>,
        context_data: Option<&mut ContextData>,
    ) -> Result<String, PlaceholderParserError> {
        let ctx = MyContext {
            external_config: self.external_config.as_ref(),
            config: Some(&self.config),
            config_override,
            config_outputs,
            config_local: DynamicConfig::new(),
            current_extruder_id: current_extruder_id as usize,
            context_data,
            just_boolean_expression: false,
            depth_suppressed: 0,
        };
        process_macro(templ, ctx)
    }

    /// The short `PlaceholderParser::process(templ, current_extruder_id)` overload.
    pub fn process_simple(
        &self,
        templ: &str,
        current_extruder_id: u32,
    ) -> Result<String, PlaceholderParserError> {
        self.process(templ, current_extruder_id, None, None, None)
    }

    /// `PlaceholderParser::evaluate_boolean_expression(templ, config, config_override)`.
    pub fn evaluate_boolean_expression(
        templ: &str,
        config: &DynamicConfig,
        config_override: Option<&DynamicConfig>,
    ) -> Result<bool, PlaceholderParserError> {
        let ctx = MyContext {
            external_config: None,
            config: Some(config),
            config_override,
            config_outputs: None,
            config_local: DynamicConfig::new(),
            current_extruder_id: 0,
            context_data: None,
            // Let the macro processor parse just a boolean expression, not the
            // full macro language.
            just_boolean_expression: true,
            depth_suppressed: 0,
        };
        Ok(process_macro(templ, ctx)? == "true")
    }
}

/// `client::process_macro(templ, context)`.
fn process_macro(templ: &str, ctx: MyContext<'_>) -> Result<String, PlaceholderParserError> {
    let src: Vec<char> = templ.chars().collect();
    let mut parser = Parser { src, pos: 0, ctx };
    match parser.start() {
        Ok(out) => Ok(out),
        Err(PErr::Hard(msg)) => Err(parser.error(msg)),
        Err(PErr::Soft) => Err(parser.error("Unknown syntax error".to_string())),
    }
}

// ---------------------------------------------------------------------------
// MyContext
// ---------------------------------------------------------------------------

/// `client::MyContext`.
struct MyContext<'a> {
    external_config: Option<&'a DynamicConfig>,
    config: Option<&'a DynamicConfig>,
    config_override: Option<&'a DynamicConfig>,
    config_outputs: Option<&'a mut DynamicConfig>,
    config_local: DynamicConfig,
    /// `MyContext::current_extruder_id`. This is the filament id, actually.
    current_extruder_id: usize,
    context_data: Option<&'a mut ContextData>,
    just_boolean_expression: bool,
    /// `MyContext::m_depth_suppressed`.
    depth_suppressed: i32,
}

impl MyContext<'_> {
    /// `MyContext::skipping()`.
    fn skipping(&self) -> bool {
        self.depth_suppressed > 0
    }

    /// `MyContext::block_enter(condition)`.
    fn block_enter(&mut self, condition: bool) {
        if self.skipping() || !condition {
            self.depth_suppressed += 1;
        }
    }

    /// The `if (ctx->skipping()) -- m_depth_suppressed;` half of
    /// `MyContext::block_exit`; the data move is left to the caller, which is
    /// where the `not_yet_consumed` bookkeeping lives.
    fn block_exit_leave(&mut self) -> bool {
        if self.skipping() {
            self.depth_suppressed -= 1;
            true
        } else {
            false
        }
    }

    /// `MyContext::optptr(opt_key)`: override, then config, then external config.
    fn resolve_symbol(&self, opt_key: &str) -> Option<&ConfigOption> {
        self.config_override
            .and_then(|c| c.option(opt_key))
            .or_else(|| self.config.and_then(|c| c.option(opt_key)))
            .or_else(|| self.external_config.and_then(|c| c.option(opt_key)))
    }

    /// `MyContext::resolve_output_symbol(opt_key)`.
    fn resolve_output_symbol(&self, opt_key: &str) -> Option<(&ConfigOption, Store)> {
        if let Some(outputs) = self.config_outputs.as_ref() {
            if let Some(o) = outputs.option(opt_key) {
                return Some((o, Store::Outputs));
            }
        }
        if let Some(cd) = self.context_data.as_ref() {
            if let Some(g) = cd.global_config.as_ref() {
                if let Some(o) = g.option(opt_key) {
                    return Some((o, Store::Global));
                }
            }
        }
        self.config_local.option(opt_key).map(|o| (o, Store::Local))
    }

    /// `MyContext::store_new_variable(opt_key, opt, global_variable)`.
    fn store_new_variable(&mut self, opt_key: &str, opt: ConfigOption, global_variable: bool) -> PResult<()> {
        if global_variable {
            match self.context_data.as_mut().and_then(|c| c.global_config.as_mut()) {
                Some(g) => g.set_key_value(opt_key, opt),
                None => return hard("Global variables are not available in this context."),
            }
        } else {
            self.config_local.set_key_value(opt_key, opt);
        }
        Ok(())
    }

    /// Write back a variable resolved through [`Self::resolve_output_symbol`].
    fn write_variable(&mut self, store: Store, key: &str, opt: ConfigOption) -> PResult<()> {
        match store {
            Store::ReadOnly => hard("Cannot modify a read-only variable"),
            Store::Outputs => {
                match self.config_outputs.as_mut() {
                    Some(c) => c.set_key_value(key, opt),
                    None => return hard("Cannot modify a read-only variable"),
                }
                Ok(())
            }
            Store::Global => {
                match self.context_data.as_mut().and_then(|c| c.global_config.as_mut()) {
                    Some(c) => c.set_key_value(key, opt),
                    None => return hard("Cannot modify a read-only variable"),
                }
                Ok(())
            }
            Store::Local => {
                self.config_local.set_key_value(key, opt);
                Ok(())
            }
        }
    }

    /// `MyContext::get_extruder_id()`: `filament_map[current_extruder_id]`.
    ///
    /// Upstream returns the raw 1-based `filament_map` entry here (unlike
    /// `Extruder::extruder_id()`, which subtracts one); reproduced.
    fn get_extruder_id(&self) -> usize {
        if let Some(ext) = self.external_config {
            if let Some(ConfigOption::Ints { values, .. }) = ext.option("filament_map") {
                if self.current_extruder_id < values.len() {
                    return values[self.current_extruder_id].max(0) as usize;
                }
            }
        }
        0
    }
}

// ---------------------------------------------------------------------------
// The grammar
// ---------------------------------------------------------------------------

/// `macro_processor::keywords`.
const KEYWORDS: [&str; 27] = [
    "and",
    "digits",
    "zdigits",
    "empty",
    "if",
    "int",
    "is_nil",
    "local",
    "else",
    "elsif",
    "endif",
    "false",
    "global",
    "interpolate_table",
    "min",
    "max",
    "random",
    "filament_change",
    "repeat",
    "round",
    "floor",
    "ceil",
    "not",
    "one_of",
    "or",
    "size",
    "true",
];

struct Parser<'a> {
    src: Vec<char>,
    pos: usize,
    ctx: MyContext<'a>,
}

impl Parser<'_> {
    // -- lexing ------------------------------------------------------------

    /// `MyContext::process_error_message`. The line framing is reproduced; the
    /// exact Spirit rule-name lookup (`tag_to_error_message`) is not, because
    /// the hand-written parser reports the failing rule's own message directly.
    fn error(&self, msg: String) -> PlaceholderParserError {
        let mut line = 1usize;
        let mut line_start = 0usize;
        for (i, &c) in self.src.iter().enumerate().take(self.pos) {
            if c == '\n' {
                line += 1;
                line_start = i + 1;
            }
        }
        let line_end = self.src[line_start..]
            .iter()
            .position(|&c| c == '\n')
            .map(|p| line_start + p)
            .unwrap_or(self.src.len());
        let text: String = self.src[line_start..line_end].iter().collect();
        let col = self.pos.saturating_sub(line_start);
        let msg = msg.strip_prefix('*').unwrap_or(&msg).to_string();
        PlaceholderParserError {
            message: format!(
                "Parsing error at line {line}:\n{text}\n{:>width$}\n{msg}\n",
                "^",
                width = col + 1
            ),
        }
    }

    #[inline]
    fn peek(&self) -> Option<char> {
        self.src.get(self.pos).copied()
    }

    #[inline]
    fn at(&self, off: usize) -> Option<char> {
        self.src.get(self.pos + off).copied()
    }

    fn eof(&self) -> bool {
        self.pos >= self.src.len()
    }

    /// `client::skipper` (`ascii_char_skipper_parser`): skip ` `, `\t`, `\r` and
    /// `\n`, and reject a non-ASCII character inside a code block.
    fn skip_ws(&mut self) -> PResult<()> {
        while let Some(c) = self.peek() {
            if c == ' ' || c == '\t' || c == '\r' || c == '\n' {
                self.pos += 1;
            } else if !c.is_ascii() {
                return hard(
                    "Non-ASCII7 characters are only allowed inside text blocks and string literals, not inside code blocks.",
                );
            } else {
                break;
            }
        }
        Ok(())
    }

    /// Match a literal character, skipping leading whitespace. Soft failure.
    fn lit(&mut self, c: char) -> PResult<()> {
        self.skip_ws()?;
        if self.peek() == Some(c) {
            self.pos += 1;
            Ok(())
        } else {
            Err(PErr::Soft)
        }
    }

    /// Spirit's `> 'c'`: a mismatch is a hard error.
    fn expect(&mut self, c: char) -> PResult<()> {
        match self.lit(c) {
            Ok(()) => Ok(()),
            Err(PErr::Soft) => hard(format!("Expecting '{c}'")),
            Err(e) => Err(e),
        }
    }

    /// Match a multi-character operator. Soft failure.
    fn lit_str(&mut self, s: &str) -> PResult<()> {
        self.skip_ws()?;
        let chars: Vec<char> = s.chars().collect();
        if self.src[self.pos..].starts_with(&chars[..]) {
            self.pos += chars.len();
            Ok(())
        } else {
            Err(PErr::Soft)
        }
    }

    /// `kw["word"]`: a keyword not followed by an identifier character.
    fn kw(&mut self, word: &str) -> PResult<()> {
        self.skip_ws()?;
        let save = self.pos;
        let chars: Vec<char> = word.chars().collect();
        if !self.src[self.pos..].starts_with(&chars[..]) {
            return Err(PErr::Soft);
        }
        self.pos += chars.len();
        if matches!(self.peek(), Some(c) if c.is_ascii_alphanumeric() || c == '_') {
            self.pos = save;
            return Err(PErr::Soft);
        }
        Ok(())
    }

    /// `identifier = ! kw[keywords] >> raw[lexeme[(alpha | '_') >> *(alnum | '_')]]`.
    fn identifier(&mut self) -> PResult<String> {
        self.skip_ws()?;
        let start = self.pos;
        match self.peek() {
            Some(c) if c.is_ascii_alphabetic() || c == '_' => {}
            _ => return Err(PErr::Soft),
        }
        while matches!(self.peek(), Some(c) if c.is_ascii_alphanumeric() || c == '_') {
            self.pos += 1;
        }
        let s: String = self.src[start..self.pos].iter().collect();
        if KEYWORDS.contains(&s.as_str()) {
            self.pos = start;
            return Err(PErr::Soft);
        }
        Ok(s)
    }

    // -- start / text ------------------------------------------------------

    /// The `start` rule: a full macro, or - under
    /// `evaluate_boolean_expression` - a single boolean expression.
    fn start(&mut self) -> PResult<String> {
        let out = if !self.ctx.just_boolean_expression {
            self.text_block()?
        } else {
            let e = self.conditional_expression()?;
            // `expr::evaluate_boolean_to_string`.
            match e {
                Expr::Bool(b) => if b { "true" } else { "false" }.to_string(),
                _ => return hard("Not a boolean expression"),
            }
        };
        self.skip_ws()?;
        if !self.eof() {
            return hard("Unknown syntax error");
        }
        Ok(out)
    }

    /// The `text_block` rule.
    fn text_block(&mut self) -> PResult<String> {
        let mut out = String::new();
        loop {
            // `text`: free-form text up to the first brace, spaces and newlines
            // included, inserted verbatim into the output.
            let start = self.pos;
            while let Some(c) = self.peek() {
                if c == '[' || c == '{' {
                    break;
                }
                self.pos += 1;
            }
            if self.pos > start {
                out.extend(self.src[start..self.pos].iter());
                continue;
            }
            match self.peek() {
                Some('{') => {
                    // `lit('{') >> (macros > '}') | '}'`
                    let save = self.pos;
                    self.pos += 1;
                    match self.macros() {
                        Ok(s) => {
                            out.push_str(&s);
                            self.expect('}')?;
                        }
                        Err(PErr::Soft) => {
                            // Allow back tracking after '{' in case of a
                            // text_block embedded inside a condition: this '{'
                            // opens a block terminator such as `{else}` or
                            // `{endif}` that our caller has to see.
                            self.pos = save;
                            break;
                        }
                        Err(e) => return Err(e),
                    }
                }
                Some('}') => {
                    self.pos += 1;
                }
                Some('[') => {
                    self.pos += 1;
                    let s = self.legacy_variable_expansion()?;
                    out.push_str(&s);
                    self.expect(']')?;
                }
                _ => break,
            }
        }
        Ok(out)
    }

    /// `macros = +(block | (statement > (+';' | &'}')) | +';')`.
    fn macros(&mut self) -> PResult<String> {
        self.macros_inner(&[], true, true)
    }

    /// `if_macros = kw["then"] > *(block | (statement > (+';' | &(elsif|else|endif))) | +';')`.
    fn if_macros(&mut self) -> PResult<String> {
        self.kw("then")?;
        self.macros_inner(&["elsif", "else", "endif"], false, false)
    }

    /// `else_macros = *(block | (statement > (+';' | &endif)) | +';')`.
    fn else_macros(&mut self) -> PResult<String> {
        self.macros_inner(&["endif"], false, false)
    }

    /// The shared body of `macros` / `if_macros` / `else_macros`. `followers`
    /// are the look-ahead keywords that may stand in for the trailing `;`;
    /// `brace_follower` is the `&lit('}')` look-ahead of the plain `macros`
    /// rule; `at_least_one` distinguishes its `+` from the others' `*`.
    fn macros_inner(
        &mut self,
        followers: &[&str],
        brace_follower: bool,
        at_least_one: bool,
    ) -> PResult<String> {
        let mut out = String::new();
        let mut any = false;
        loop {
            self.skip_ws()?;
            // `+lit(';')`
            if self.peek() == Some(';') {
                while self.peek() == Some(';') {
                    self.pos += 1;
                }
                any = true;
                continue;
            }
            // `block`
            let save = self.pos;
            match self.block() {
                Ok(s) => {
                    out.push_str(&s);
                    any = true;
                    continue;
                }
                Err(PErr::Soft) => self.pos = save,
                Err(e) => return Err(e),
            }
            // `statement > (+';' | &follower)`
            let save = self.pos;
            match self.statement() {
                Ok(s) => {
                    self.skip_ws()?;
                    if self.peek() == Some(';') {
                        while self.peek() == Some(';') {
                            self.pos += 1;
                        }
                    } else {
                        let ok = (brace_follower && self.peek() == Some('}'))
                            || followers.iter().any(|f| self.look_ahead_kw(f));
                        if !ok {
                            return hard("Expecting a ';' after a statement");
                        }
                    }
                    out.push_str(&s);
                    any = true;
                    continue;
                }
                Err(PErr::Soft) => {
                    self.pos = save;
                    break;
                }
                Err(e) => return Err(e),
            }
        }
        if any || !at_least_one {
            Ok(out)
        } else {
            Err(PErr::Soft)
        }
    }

    fn look_ahead_kw(&mut self, word: &str) -> bool {
        let save = self.pos;
        let ok = self.kw(word).is_ok();
        self.pos = save;
        ok
    }

    /// `block = kw["if"] > if_else_output`. (`switch` is commented out upstream.)
    fn block(&mut self) -> PResult<String> {
        self.kw("if")?;
        self.if_else_output()
    }

    /// The `statement` rule.
    fn statement(&mut self) -> PResult<String> {
        let save = self.pos;
        match self.assignment_statement() {
            Ok(s) => return Ok(s),
            Err(PErr::Soft) => self.pos = save,
            Err(e) => return Err(e),
        }
        let save = self.pos;
        match self.new_variable_statement() {
            Ok(s) => return Ok(s),
            Err(PErr::Soft) => self.pos = save,
            Err(e) => return Err(e),
        }
        // `conditional_expression [expr::to_string2]`
        let e = self.conditional_expression()?;
        Ok(match e {
            // Inside an if / else block to be skipped.
            Expr::Empty => String::new(),
            other => other.to_string(),
        })
    }

    /// The `if_else_output` rule.
    fn if_else_output(&mut self) -> PResult<String> {
        // `_a` upstream: no branch has produced its output yet.
        let mut not_yet_consumed = true;
        let mut out = String::new();

        let cond = self.bool_expr_eval()?;
        self.ctx.block_enter(cond);
        let data = self.if_body()?;
        if !self.ctx.block_exit_leave() && cond && not_yet_consumed {
            out = data;
            not_yet_consumed = false;
        }

        loop {
            let save = self.pos;
            if self.kw("elsif").is_err() {
                self.pos = save;
                break;
            }
            let cond = self.bool_expr_eval()?;
            self.ctx.block_enter(cond && not_yet_consumed);
            let data = self.if_body()?;
            if !self.ctx.block_exit_leave() && cond && not_yet_consumed {
                out = data;
                not_yet_consumed = false;
            }
        }

        let save = self.pos;
        if self.kw("else").is_ok() {
            self.ctx.block_enter(not_yet_consumed);
            let data = self.else_body()?;
            if !self.ctx.block_exit_leave() && not_yet_consumed {
                out = data;
            }
        } else {
            self.pos = save;
        }

        match self.kw("endif") {
            Ok(()) => Ok(out),
            _ => hard("Not an {if}{else}{endif} macro."),
        }
    }

    /// `if_text_block(_r1) | if_macros(_r1)`.
    fn if_body(&mut self) -> PResult<String> {
        let save = self.pos;
        match self.if_text_block() {
            Ok(s) => return Ok(s),
            Err(PErr::Soft) => self.pos = save,
            Err(e) => return Err(e),
        }
        self.if_macros()
    }

    /// `if_text_block(_r1) | else_macros(_r1)`.
    fn else_body(&mut self) -> PResult<String> {
        let save = self.pos;
        match self.if_text_block() {
            Ok(s) => return Ok(s),
            Err(PErr::Soft) => self.pos = save,
            Err(e) => return Err(e),
        }
        self.else_macros()
    }

    /// `if_text_block = (lit('}') > text_block > '{')`.
    fn if_text_block(&mut self) -> PResult<String> {
        self.lit('}')?;
        let s = self.text_block()?;
        self.expect('{')?;
        Ok(s)
    }

    /// `legacy_variable_expansion`: the original Slic3r `[var]` / `[vec[idx]]` form.
    fn legacy_variable_expansion(&mut self) -> PResult<String> {
        let key = match self.identifier() {
            Ok(k) => k,
            Err(_) => return hard("Expecting a legacy variable expansion format"),
        };
        self.skip_ws()?;
        if self.peek() == Some('[') {
            self.pos += 1;
            let index_key = match self.identifier() {
                Ok(k) => k,
                Err(_) => return hard("Expecting an identifier."),
            };
            self.expect(']')?;
            return self.legacy_variable_expansion2(&key, &index_key);
        }
        if self.ctx.skipping() {
            return Ok(String::new());
        }

        let mut idx = self.ctx.current_extruder_id;
        let mut opt = self.ctx.resolve_symbol(&key).cloned();
        if opt.is_none() {
            // Check whether this is a legacy vector indexing.
            if let Some(us) = key.rfind('_') {
                if let Some(base) = self.ctx.resolve_symbol(&key[..us]).cloned() {
                    if !base.is_vector() {
                        return hard("Trying to index a scalar variable");
                    }
                    match key[us + 1..].parse::<usize>() {
                        Ok(v) => idx = v,
                        Err(_) => return hard("Invalid vector index"),
                    }
                    opt = Some(base);
                }
            }
        }
        let Some(opt) = opt else {
            return hard("Variable does not exist");
        };
        if opt.is_scalar() {
            if opt.is_nil() {
                return hard("Trying to reference an undefined (nil) optional variable");
            }
            opt.serialize().map_err(|e| PErr::Hard(e.to_string()))
        } else {
            if opt.size() == 0 {
                return hard("Indexing an empty vector variable");
            }
            if idx >= opt.size() {
                idx = 0;
            }
            if opt.is_nil_at(idx) {
                return hard("Trying to reference an undefined (nil) element of vector of optional values");
            }
            let v = opt.vserialize().map_err(|e| PErr::Hard(e.to_string()))?;
            Ok(v[idx].clone())
        }
    }

    /// `MyContext::legacy_variable_expansion2`.
    fn legacy_variable_expansion2(&mut self, key: &str, index_key: &str) -> PResult<String> {
        if self.ctx.skipping() {
            return Ok(String::new());
        }
        let mut opt = self.ctx.resolve_symbol(key).cloned();
        if opt.is_none() {
            // Check whether the opt_key ends with '_'.
            if let Some(base) = key.strip_suffix('_') {
                opt = self.ctx.resolve_symbol(base).cloned();
            }
            if opt.is_none() {
                return hard("Variable does not exist");
            }
        }
        let opt = opt.unwrap();
        if !opt.is_vector() {
            return hard("Trying to index a scalar variable");
        }
        if opt.size() == 0 {
            return hard("Indexing an empty vector variable");
        }
        let Some(opt_index) = self.ctx.resolve_symbol(index_key) else {
            return hard("Variable does not exist");
        };
        if opt_index.ty() != ConfigOptionType::Int {
            return hard("Indexing variable has to be integer");
        }
        let mut idx = opt_index.get_int().unwrap_or(0);
        if idx < 0 {
            return hard("Negative vector index");
        }
        if idx as usize >= opt.size() {
            idx = 0;
        }
        if opt.is_nil_at(idx as usize) {
            return hard("Trying to reference an undefined (nil) element of vector of optional values");
        }
        let v = opt.vserialize().map_err(|e| PErr::Hard(e.to_string()))?;
        Ok(v[idx as usize].clone())
    }

    // -- expressions -------------------------------------------------------

    /// `bool_expr_eval = conditional_expression [expr::evaluate_boolean]`.
    fn bool_expr_eval(&mut self) -> PResult<bool> {
        let e = self.conditional_expression()?;
        match e {
            // Inside an if / else block to be skipped: `out` keeps its old value,
            // which the caller initialises to false.
            Expr::Empty => Ok(false),
            Expr::Bool(b) => Ok(b),
            _ => hard("Not a boolean expression"),
        }
    }

    /// `conditional_expression`: the ternary `?:` over `logical_or_expression`.
    fn conditional_expression(&mut self) -> PResult<Expr> {
        let mut val = self.logical_or_expression()?;
        let save = self.pos;
        if self.lit('?').is_err() {
            self.pos = save;
            return Ok(val);
        }
        // `expr::evaluate_boolean(_val, _a)`
        let cond = match val {
            Expr::Empty => false,
            Expr::Bool(b) => b,
            _ => return hard("Not a boolean expression"),
        };
        self.ctx.block_enter(cond);
        let a = self.conditional_expression()?;
        if !self.ctx.block_exit_leave() {
            val = a;
        }
        self.expect(':')?;
        self.ctx.block_enter(!cond);
        let b = self.conditional_expression()?;
        if !self.ctx.block_exit_leave() {
            val = b;
        }
        Ok(val)
    }

    /// `logical_or_expression`.
    fn logical_or_expression(&mut self) -> PResult<Expr> {
        let mut lhs = self.logical_and_expression()?;
        loop {
            let save = self.pos;
            if self.kw("or").is_err() && self.lit_str("||").is_err() {
                self.pos = save;
                return Ok(lhs);
            }
            let rhs = self.logical_and_expression()?;
            lhs = logical_op(lhs, rhs, '|')?;
        }
    }

    /// `logical_and_expression`.
    fn logical_and_expression(&mut self) -> PResult<Expr> {
        let mut lhs = self.equality_expression()?;
        loop {
            let save = self.pos;
            if self.kw("and").is_err() && self.lit_str("&&").is_err() {
                self.pos = save;
                return Ok(lhs);
            }
            let rhs = self.equality_expression()?;
            lhs = logical_op(lhs, rhs, '&')?;
        }
    }

    /// `equality_expression`: `==`, `!=`, `<>`, `=~`, `!~`.
    fn equality_expression(&mut self) -> PResult<Expr> {
        let mut lhs = self.relational_expression()?;
        loop {
            self.skip_ws()?;
            if self.lit_str("==").is_ok() {
                let rhs = self.relational_expression()?;
                lhs = compare_op(lhs, rhs, '=', false)?;
            } else if self.lit_str("!=").is_ok() || self.lit_str("<>").is_ok() {
                let rhs = self.relational_expression()?;
                lhs = compare_op(lhs, rhs, '=', true)?;
            } else if self.lit_str("=~").is_ok() {
                let pattern = self.regular_expression()?;
                lhs = regex_op(lhs, &pattern, '=')?;
            } else if self.lit_str("!~").is_ok() {
                let pattern = self.regular_expression()?;
                lhs = regex_op(lhs, &pattern, '!')?;
            } else {
                return Ok(lhs);
            }
        }
    }

    /// `relational_expression`: `<=`, `>=`, `<`, `>`.
    fn relational_expression(&mut self) -> PResult<Expr> {
        let mut lhs = self.additive_expression()?;
        loop {
            self.skip_ws()?;
            // The two-character operators have to be tried first, and `<>` (the
            // alternative spelling of `!=`) must not be read as `<`.
            if self.lit_str("<=").is_ok() {
                let rhs = self.additive_expression()?;
                lhs = compare_op(lhs, rhs, '>', true)?;
            } else if self.lit_str(">=").is_ok() {
                let rhs = self.additive_expression()?;
                lhs = compare_op(lhs, rhs, '<', true)?;
            } else if self.peek() == Some('<') && self.at(1) != Some('>') {
                self.pos += 1;
                let rhs = self.additive_expression()?;
                lhs = compare_op(lhs, rhs, '<', false)?;
            } else if self.peek() == Some('>') {
                self.pos += 1;
                let rhs = self.additive_expression()?;
                lhs = compare_op(lhs, rhs, '>', false)?;
            } else {
                return Ok(lhs);
            }
        }
    }

    /// `additive_expression`.
    fn additive_expression(&mut self) -> PResult<Expr> {
        let mut lhs = self.multiplicative_expression()?;
        loop {
            self.skip_ws()?;
            match self.peek() {
                Some('+') => {
                    self.pos += 1;
                    let rhs = self.multiplicative_expression()?;
                    lhs = expr_add(lhs, rhs)?;
                }
                Some('-') => {
                    self.pos += 1;
                    let rhs = self.multiplicative_expression()?;
                    lhs = expr_arith(lhs, rhs, '-')?;
                }
                _ => return Ok(lhs),
            }
        }
    }

    /// `multiplicative_expression`.
    fn multiplicative_expression(&mut self) -> PResult<Expr> {
        let mut lhs = self.unary_expression()?;
        loop {
            self.skip_ws()?;
            match self.peek() {
                Some(op @ ('*' | '/' | '%')) => {
                    self.pos += 1;
                    let rhs = self.unary_expression()?;
                    lhs = expr_arith(lhs, rhs, op)?;
                }
                _ => return Ok(lhs),
            }
        }
    }

    /// `unary_expression`: the alternatives are tried in the upstream order.
    fn unary_expression(&mut self) -> PResult<Expr> {
        self.skip_ws()?;
        let skipping = self.ctx.skipping();

        // `variable_reference [MyContext::variable_value]` is the first
        // alternative; `identifier` rejects every keyword, so the function
        // alternatives below stay reachable.
        let save = self.pos;
        match self.variable_reference() {
            Ok(opt) => return self.variable_value(&opt),
            Err(PErr::Soft) => self.pos = save,
            Err(e) => return Err(e),
        }

        match self.peek() {
            Some('(') => {
                self.pos += 1;
                let v = self.conditional_expression()?;
                self.expect(')')?;
                return Ok(v);
            }
            Some('-') => {
                self.pos += 1;
                let v = self.unary_expression()?;
                return unary_minus(v);
            }
            Some('+') => {
                self.pos += 1;
                return self.unary_expression();
            }
            Some('!') => {
                self.pos += 1;
                let v = self.unary_expression()?;
                return unary_not(v);
            }
            _ => {}
        }
        if self.kw("not").is_ok() {
            let v = self.unary_expression()?;
            return unary_not(v);
        }

        // min / max / random: two conditional expressions.
        for (name, which) in [("min", 0u8), ("max", 1), ("random", 2)] {
            let save = self.pos;
            if self.kw(name).is_ok() {
                self.expect('(')?;
                let a = self.conditional_expression()?;
                self.expect(',')?;
                let b = self.conditional_expression()?;
                self.expect(')')?;
                return match which {
                    0 => function_2params(a, b, false),
                    1 => function_2params(a, b, true),
                    _ => {
                        if skipping {
                            Ok(Expr::Empty)
                        } else {
                            let Some(cd) = self.ctx.context_data.as_mut() else {
                                return hard("Random number generator not available in this context.");
                            };
                            random(a, b, &mut cd.rng)
                        }
                    }
                };
            }
            self.pos = save;
        }

        let save = self.pos;
        if self.kw("filament_change").is_ok() {
            self.expect('(')?;
            let v = self.conditional_expression()?;
            self.expect(')')?;
            // `MyContext::filament_change`: mutates the context, yields nothing.
            if !skipping {
                self.ctx.current_extruder_id = v.as_i().max(0) as usize;
            }
            return Ok(Expr::Empty);
        }
        self.pos = save;

        for (name, leading_zeros) in [("digits", false), ("zdigits", true)] {
            let save = self.pos;
            if self.kw(name).is_ok() {
                self.expect('(')?;
                let a = self.conditional_expression()?;
                self.expect(',')?;
                let b = self.conditional_expression()?;
                // `optional_parameter`: either `)` or `, conditional_expression )`.
                self.skip_ws()?;
                let c = if self.peek() == Some(')') {
                    self.pos += 1;
                    Expr::Empty
                } else {
                    self.expect(',')?;
                    let c = self.conditional_expression()?;
                    self.expect(')')?;
                    c
                };
                return digits(a, b, c, leading_zeros);
            }
            self.pos = save;
        }

        for name in ["int", "round", "ceil", "floor"] {
            let save = self.pos;
            if self.kw(name).is_ok() {
                self.expect('(')?;
                let v = self.conditional_expression()?;
                self.expect(')')?;
                return match name {
                    "int" => unary_integer(v),
                    "round" => expr_round(v),
                    "ceil" => expr_ceil(v),
                    _ => expr_floor(v),
                };
            }
            self.pos = save;
        }

        for name in ["is_nil", "empty", "size"] {
            let save = self.pos;
            if self.kw(name).is_ok() {
                self.expect('(')?;
                let opt = match self.variable_reference() {
                    Ok(o) => o,
                    Err(PErr::Soft) => return hard("Expecting a variable reference."),
                    Err(e) => return Err(e),
                };
                self.expect(')')?;
                if skipping {
                    return Ok(Expr::Empty);
                }
                let o = opt.opt.as_ref().expect("resolved variable");
                return match name {
                    // `MyContext::is_nil_test`
                    "is_nil" => {
                        if o.is_vector() {
                            if !opt.has_index() {
                                return hard("Referencing a vector variable when scalar is expected");
                            }
                            if o.size() == 0 {
                                return hard("Indexing an empty vector variable");
                            }
                            let i = opt.index.unwrap_or(0);
                            let i = if i < 0 || i as usize >= o.size() {
                                0
                            } else {
                                i as usize
                            };
                            Ok(Expr::Bool(o.is_nil_at(i)))
                        } else {
                            Ok(Expr::Bool(o.is_nil()))
                        }
                    }
                    // `MyContext::is_vector_empty`
                    "empty" => {
                        if opt.has_index() || !o.is_vector() {
                            return hard("parameter of empty() is not a vector variable");
                        }
                        Ok(Expr::Bool(o.size() == 0))
                    }
                    // `MyContext::vector_size`
                    _ => {
                        if opt.has_index() || !o.is_vector() {
                            return hard("parameter of size() is not a vector variable");
                        }
                        Ok(Expr::Int(o.size() as i32))
                    }
                };
            }
            self.pos = save;
        }

        let save = self.pos;
        if self.kw("one_of").is_ok() {
            self.expect('(')?;
            let v = self.one_of()?;
            self.expect(')')?;
            return Ok(v);
        }
        self.pos = save;

        // `save` still marks this position: `kw()` restores `self.pos` itself
        // when it fails, and the branch above returned if it succeeded.
        if self.kw("interpolate_table").is_ok() {
            self.expect('(')?;
            let v = self.interpolate_table()?;
            self.expect(')')?;
            return Ok(v);
        }
        self.pos = save;

        // Literals: strict_double, int_, bool_, string.
        if let Some(v) = self.number_literal()? {
            return Ok(if skipping { Expr::Empty } else { v });
        }
        if self.kw("true").is_ok() {
            return Ok(if skipping { Expr::Empty } else { Expr::Bool(true) });
        }
        if self.kw("false").is_ok() {
            return Ok(if skipping { Expr::Empty } else { Expr::Bool(false) });
        }
        if self.peek() == Some('"') {
            let s = self.string_literal()?;
            return Ok(if skipping { Expr::Empty } else { Expr::String(s) });
        }
        Err(PErr::Soft)
    }

    /// `strict_double` then `int_`. `strict_double` requires a decimal point or
    /// an exponent, and the NaN / inf literals are disabled upstream
    /// (`strict_double_policies::parse_nan` / `parse_inf` return false).
    fn number_literal(&mut self) -> PResult<Option<Expr>> {
        self.skip_ws()?;
        let start = self.pos;
        // A leading sign is handled by the unary +/- alternatives.
        while matches!(self.peek(), Some(c) if c.is_ascii_digit()) {
            self.pos += 1;
        }
        let int_end = self.pos;
        let mut is_double = false;
        if self.peek() == Some('.') && matches!(self.at(1), Some(c) if c.is_ascii_digit()) {
            is_double = true;
            self.pos += 1;
            while matches!(self.peek(), Some(c) if c.is_ascii_digit()) {
                self.pos += 1;
            }
        }
        if int_end == start && !is_double {
            self.pos = start;
            return Ok(None);
        }
        if matches!(self.peek(), Some('e' | 'E')) {
            let save = self.pos;
            self.pos += 1;
            if matches!(self.peek(), Some('+' | '-')) {
                self.pos += 1;
            }
            if matches!(self.peek(), Some(c) if c.is_ascii_digit()) {
                while matches!(self.peek(), Some(c) if c.is_ascii_digit()) {
                    self.pos += 1;
                }
                is_double = true;
            } else {
                self.pos = save;
            }
        }
        let text: String = self.src[start..self.pos].iter().collect();
        if is_double {
            match text.parse::<f64>() {
                Ok(v) => Ok(Some(Expr::Double(v))),
                Err(_) => hard("Invalid floating point literal"),
            }
        } else {
            match text.parse::<i32>() {
                Ok(v) => Ok(Some(Expr::Int(v))),
                Err(_) => hard("Invalid integer literal"),
            }
        }
    }

    /// The string literal rule plus `FactorActions::string_`'s unescaping. Only
    /// `\r`, `\n`, `\"` and `\\` are valid escape sequences.
    fn string_literal(&mut self) -> PResult<String> {
        debug_assert_eq!(self.peek(), Some('"'));
        self.pos += 1;
        let mut out = String::new();
        loop {
            let Some(c) = self.peek() else {
                return hard("Unterminated string literal");
            };
            self.pos += 1;
            match c {
                '"' => return Ok(out),
                '\\' => {
                    let Some(e) = self.peek() else {
                        return hard("Invalid escape sequence");
                    };
                    self.pos += 1;
                    match e {
                        'r' => out.push('\r'),
                        'n' => out.push('\n'),
                        '"' => out.push('"'),
                        '\\' => out.push('\\'),
                        _ => return hard("Invalid escape sequence"),
                    }
                }
                other => out.push(other),
            }
        }
    }

    /// `regular_expression = raw[lexeme['/' > *(...) > '/']]`, with the
    /// enclosing slashes stripped as `regex_op` does.
    fn regular_expression(&mut self) -> PResult<String> {
        self.skip_ws()?;
        if self.peek() != Some('/') {
            return hard("Expecting a regular expression.");
        }
        self.pos += 1;
        let mut out = String::new();
        loop {
            let Some(c) = self.peek() else {
                return hard("Expecting a regular expression.");
            };
            self.pos += 1;
            match c {
                '/' => return Ok(out),
                '\\' => {
                    let Some(e) = self.peek() else {
                        return hard("Expecting a regular expression.");
                    };
                    self.pos += 1;
                    out.push('\\');
                    out.push(e);
                }
                other => out.push(other),
            }
        }
    }

    /// `one_of = (unary_expression[_a] > one_of_list(_a))`.
    fn one_of(&mut self) -> PResult<Expr> {
        let matched = self.unary_expression()?;
        // `expr::one_of_test_init`
        let mut out = Expr::Bool(false);
        self.skip_ws()?;
        if self.peek() != Some(',') {
            return Ok(out);
        }
        self.pos += 1;
        loop {
            self.skip_ws()?;
            if self.peek() == Some(')') || self.peek().is_none() {
                break;
            }
            if self.peek() == Some('/') {
                let pattern = self.regular_expression()?;
                out = one_of_test_regex(&matched, &pattern, out)?;
            } else if self.peek() == Some('~') {
                self.pos += 1;
                let pattern = self.unary_expression()?;
                out = one_of_test(&matched, &pattern, out, true)?;
            } else {
                let save = self.pos;
                match self.unary_expression() {
                    Ok(pattern) => out = one_of_test(&matched, &pattern, out, false)?,
                    Err(PErr::Soft) => {
                        self.pos = save;
                        break;
                    }
                    Err(e) => return Err(e),
                }
            }
            self.skip_ws()?;
            if self.peek() == Some(',') {
                self.pos += 1;
            }
        }
        Ok(out)
    }

    /// `interpolate_table = (unary_expression[_a] > ',' > interpolate_table_list(_a))`.
    fn interpolate_table(&mut self) -> PResult<Expr> {
        let x = self.unary_expression()?;
        // `InterpolateTableContext::init`
        if x != Expr::Empty && !x.numeric_type() {
            return hard("Interpolation value must be a number.");
        }
        self.expect(',')?;
        let mut table: Vec<(f64, f64)> = Vec::new();
        loop {
            self.skip_ws()?;
            if self.peek() != Some('(') {
                break;
            }
            self.pos += 1;
            let px = self.unary_expression()?;
            self.expect(',')?;
            let py = self.unary_expression()?;
            self.expect(')')?;
            // `InterpolateTableContext::add_pair`
            if px != Expr::Empty {
                if !px.numeric_type() {
                    return hard("X value of a table point must be a number.");
                }
                if !py.numeric_type() {
                    return hard("Y value of a table point must be a number.");
                }
                table.push((px.as_d(), py.as_d()));
            }
            self.skip_ws()?;
            if self.peek() == Some(',') {
                self.pos += 1;
            }
        }
        interpolate_table_evaluate(&x, &table)
    }

    /// `variable_reference = variable[_a] >> ('[' > additive_expression > ']' | eps)`.
    fn variable_reference(&mut self) -> PResult<OptWithPos> {
        let name = self.identifier()?;
        // `MyContext::resolve_variable`
        let mut out = OptWithPos {
            name: name.clone(),
            opt: None,
            index: None,
            writable: false,
            store: Store::ReadOnly,
        };
        if !self.ctx.skipping() {
            if let Some(opt) = self.ctx.resolve_symbol(&name) {
                out.opt = Some(opt.clone());
            } else if let Some((opt, store)) = self.ctx.resolve_output_symbol(&name) {
                out.opt = Some(opt.clone());
                out.writable = true;
                out.store = store;
            } else {
                return hard(format!("Not a variable name: {name}"));
            }
        }
        self.skip_ws()?;
        if self.peek() == Some('[') {
            self.pos += 1;
            let index_expr = self.additive_expression()?;
            self.expect(']')?;
            // `MyContext::evaluate_index`
            let mut index = 0;
            if index_expr != Expr::Empty {
                match index_expr {
                    Expr::Int(i) => index = i,
                    _ => return hard("Non-integer index is not allowed to address a vector variable."),
                }
            }
            if !self.ctx.skipping() {
                // `MyContext::store_variable_index`. Orca: fall back to the first
                // element for a negative index, and ignore the index entirely for
                // a scalar variable; both match BambuStudio.
                if index < 0 {
                    index = 0;
                }
                let is_vector = out.opt.as_ref().is_some_and(|o| o.is_vector());
                out.index = if is_vector { Some(index) } else { None };
            }
        }
        Ok(out)
    }

    /// `MyContext::variable_value`.
    fn variable_value(&mut self, opt: &OptWithPos) -> PResult<Expr> {
        if self.ctx.skipping() {
            return Ok(Expr::Empty);
        }
        let o = opt.opt.as_ref().expect("resolved variable");
        if o.is_vector() {
            self.vector_element_to_expr(opt)
        } else {
            self.scalar_variable_to_expr(opt)
        }
    }

    /// `MyContext::scalar_variable_to_expr`.
    fn scalar_variable_to_expr(&self, opt: &OptWithPos) -> PResult<Expr> {
        let o = opt.opt.as_ref().expect("resolved variable");
        if o.is_nil() {
            return hard("Trying to reference an undefined (nil) optional variable");
        }
        Ok(match o {
            ConfigOption::Float(v) => Expr::Double(*v),
            ConfigOption::Int(v) => Expr::Int(*v),
            ConfigOption::String(s) => Expr::String(s.clone()),
            ConfigOption::Percent(v) => Expr::Double(*v),
            ConfigOption::Enum { .. } | ConfigOption::Point(_) => {
                Expr::String(o.serialize().map_err(|e| PErr::Hard(e.to_string()))?)
            }
            ConfigOption::Bool(b) => Expr::Bool(*b),
            ConfigOption::FloatOrPercent(fp) => {
                if opt.name.ends_with("extrusion_width") {
                    // TODO(wave-4): upstream calls
                    // `Flow::extrusion_width(opt_key, ctx, current_extruder_id)`,
                    // which resolves the extrusion-width default graph. Not wired
                    // up yet; the raw value is returned instead.
                    Expr::Double(fp.value)
                } else if !fp.percent {
                    // Not a percent, just return the value.
                    Expr::Double(fp.value)
                } else {
                    // Resolve dependencies using the "ratio_over" link to a parent.
                    Expr::Double(self.resolve_ratio_over(&opt.name, fp.value * 0.01)?)
                }
            }
            _ => return hard("Unsupported scalar variable type"),
        })
    }

    /// The `ratio_over` walk of `scalar_variable_to_expr`'s `coFloatOrPercent` case.
    fn resolve_ratio_over(&self, opt_key: &str, mut v: f64) -> PResult<f64> {
        let err = "FloatOrPercent variable failed to resolve the \"ratio_over\" dependencies";
        let mut cur = opt_key.to_string();
        loop {
            let Some(d) = print_config_def().get(&cur) else {
                return hard(err);
            };
            if d.ratio_over.is_empty() {
                return hard(err);
            }
            let Some(parent) = self.ctx.resolve_symbol(d.ratio_over) else {
                return hard(err);
            };
            if d.ratio_over.ends_with("extrusion_width") {
                // TODO(wave-4): see `scalar_variable_to_expr`.
                v *= parent.get_float().unwrap_or(0.);
                return Ok(v);
            }
            match parent {
                ConfigOption::Float(pv) => {
                    v *= pv;
                    return Ok(v);
                }
                ConfigOption::FloatOrPercent(pfp) => {
                    v *= pfp.value;
                    if !pfp.percent {
                        return Ok(v);
                    }
                    v *= 0.01;
                }
                _ => {}
            }
            cur = d.ratio_over.to_string();
        }
    }

    /// `MyContext::vector_element_to_expr`.
    fn vector_element_to_expr(&self, opt: &OptWithPos) -> PResult<Expr> {
        let o = opt.opt.as_ref().expect("resolved variable");
        if o.size() == 0 {
            return hard("Indexing an empty vector variable");
        }
        if !opt.has_index() {
            // Allow omitting the extruder id when referencing a float vector; a
            // single-element vector is the "old version" of such a setting.
            return match o {
                ConfigOption::Floats { values, .. } => {
                    let idx = if values.len() == 1 {
                        0
                    } else {
                        self.ctx.get_extruder_id()
                    };
                    Ok(Expr::Double(values[idx.min(values.len() - 1)]))
                }
                _ => hard("Referencing a vector variable when scalar is expected"),
            };
        }
        let idx = opt.index.unwrap_or(0);
        let idx = if idx < 0 || idx as usize >= o.size() {
            0
        } else {
            idx as usize
        };
        if o.is_nil_at(idx) {
            return hard("Trying to reference an undefined (nil) element of vector of optional values");
        }
        Ok(match o {
            ConfigOption::Floats { values, .. } | ConfigOption::Percents { values, .. } => {
                Expr::Double(values[idx])
            }
            ConfigOption::Ints { values, .. } | ConfigOption::Enums { values, .. } => Expr::Int(values[idx]),
            ConfigOption::Strings(values) => Expr::String(values[idx].clone()),
            ConfigOption::Points(values) => Expr::String(format!("{}x{}", values[idx].x, values[idx].y)),
            ConfigOption::Bools { values, .. } => Expr::Bool(values[idx] != 0),
            _ => return hard("Unsupported vector variable type"),
        })
    }

    // -- statements --------------------------------------------------------

    /// `assignment_statement`.
    fn assignment_statement(&mut self) -> PResult<String> {
        let lhs = self.variable_reference()?;
        // `(variable_reference >> '=')`: `==`, `=~` must not be mistaken for it.
        self.skip_ws()?;
        if self.peek() != Some('=') || self.at(1) == Some('=') || self.at(1) == Some('~') {
            return Err(PErr::Soft);
        }
        self.pos += 1;
        // `MyContext::check_writable`
        if !self.ctx.skipping() && !lhs.writable {
            return hard("Cannot modify a read-only variable");
        }
        let value = self.right_hand_side(&lhs)?;
        if !self.ctx.skipping() {
            self.ctx.write_variable(lhs.store, &lhs.name, value)?;
        }
        Ok(String::new())
    }

    /// `new_variable_statement`.
    fn new_variable_statement(&mut self) -> PResult<String> {
        let global_variable = if self.kw("local").is_ok() {
            false
        } else if self.kw("global").is_ok() {
            true
        } else {
            return Err(PErr::Soft);
        };
        let name = match self.identifier() {
            Ok(n) => n,
            Err(_) => return hard("Expecting an identifier."),
        };
        // `MyContext::new_old_variable`
        if !self.ctx.skipping() && self.ctx.resolve_symbol(&name).is_some() {
            return hard("Symbol is already defined in read-only system dictionary");
        }
        self.expect('=')?;
        let existing = if self.ctx.skipping() {
            None
        } else {
            self.ctx.resolve_output_symbol(&name).map(|(o, s)| (o.clone(), s))
        };
        let lhs = OptWithPos {
            name: name.clone(),
            opt: existing.as_ref().map(|(o, _)| o.clone()),
            index: None,
            writable: true,
            store: existing.as_ref().map(|(_, s)| *s).unwrap_or(if global_variable {
                Store::Global
            } else {
                Store::Local
            }),
        };
        let value = self.right_hand_side(&lhs)?;
        if !self.ctx.skipping() {
            match existing {
                Some((_, store)) => self.ctx.write_variable(store, &name, value)?,
                None => self.ctx.store_new_variable(&name, value, global_variable)?,
            }
        }
        Ok(String::new())
    }

    /// The shared right-hand side of `assignment_statement` and
    /// `new_variable_statement`: an initializer list, a naked vector variable
    /// reference, a scalar expression, or `repeat(count, value)` - tried in
    /// that order, as upstream does.
    fn right_hand_side(&mut self, lhs: &OptWithPos) -> PResult<ConfigOption> {
        self.skip_ws()?;
        // `initializer_list`: '(' [expr {',' expr}] ')'. Note that enclosing a
        // single expression in braces therefore makes it a one-element vector.
        if self.peek() == Some('(') {
            let save = self.pos;
            self.pos += 1;
            let mut items: Vec<Expr> = Vec::new();
            self.skip_ws()?;
            if self.peek() == Some(')') {
                self.pos += 1;
            } else {
                loop {
                    let e = self.conditional_expression()?;
                    items.push(e);
                    self.skip_ws()?;
                    if self.peek() == Some(',') {
                        self.pos += 1;
                        continue;
                    }
                    break;
                }
                if self.lit(')').is_err() {
                    // Not an initializer list after all: back track and try the
                    // scalar expression alternative.
                    self.pos = save;
                    let e = self.conditional_expression()?;
                    return scalar_option_from_expr(&e, lhs);
                }
            }
            return vector_option_from_exprs(&items, lhs);
        }
        // `kw["repeat"] > "(" > additive_expression > "," > conditional_expression > ")"`
        let save = self.pos;
        if self.kw("repeat").is_ok() {
            self.expect('(')?;
            let count = self.additive_expression()?;
            self.expect(',')?;
            let value = self.conditional_expression()?;
            self.expect(')')?;
            if self.ctx.skipping() {
                return Ok(ConfigOption::Int(0));
            }
            let n = evaluate_count(&count)?;
            return vector_option_from_exprs(&vec![value; n], lhs);
        }
        self.pos = save;
        // A naked vector variable reference copies the whole vector. `save`
        // still marks this position, see above.
        if let Ok(rhs) = self.variable_reference() {
            let is_naked_vector = !rhs.has_index() && rhs.opt.as_ref().is_some_and(|o| o.is_vector());
            if is_naked_vector {
                self.skip_ws()?;
                // Only when nothing follows that would make this an expression.
                if matches!(self.peek(), None | Some(';') | Some('}')) {
                    return Ok(rhs.opt.unwrap());
                }
            }
        }
        self.pos = save;
        let e = self.conditional_expression()?;
        scalar_option_from_expr(&e, lhs)
    }
}

// ---------------------------------------------------------------------------
// expr operations
// ---------------------------------------------------------------------------

/// `expr::operator+=`: string concatenation, or numeric addition.
fn expr_add(lhs: Expr, rhs: Expr) -> PResult<Expr> {
    Ok(match (&lhs, &rhs) {
        // Inside an if / else block to be skipped.
        (Expr::Empty, _) => Expr::Empty,
        (Expr::String(s), _) => Expr::String(format!("{s}{}", rhs.to_string())),
        (_, Expr::String(r)) => Expr::String(format!("{}{r}", lhs.to_string())),
        _ => {
            let msg = "Cannot add non-numeric types.";
            lhs.throw_if_not_numeric(msg)?;
            rhs.throw_if_not_numeric(msg)?;
            if matches!(lhs, Expr::Double(_)) || matches!(rhs, Expr::Double(_)) {
                Expr::Double(lhs.as_d() + rhs.as_d())
            } else {
                Expr::Int(lhs.as_i().wrapping_add(rhs.as_i()))
            }
        }
    })
}

/// `expr::operator-=` / `*=` / `/=` / `%=`.
fn expr_arith(lhs: Expr, rhs: Expr, op: char) -> PResult<Expr> {
    if lhs == Expr::Empty {
        return Ok(Expr::Empty);
    }
    let (msg_l, msg_r) = match op {
        '-' => (
            "Cannot subtract non-numeric types.",
            "Cannot subtract non-numeric types.",
        ),
        '*' => (
            "Cannot multiply with non-numeric type.",
            "Cannot multiply with non-numeric type.",
        ),
        _ => (
            "Cannot divide a non-numeric type.",
            "Cannot divide with a non-numeric type.",
        ),
    };
    lhs.throw_if_not_numeric(msg_l)?;
    rhs.throw_if_not_numeric(msg_r)?;
    if matches!(op, '/' | '%') {
        let zero = match rhs {
            Expr::Int(i) => i == 0,
            _ => rhs.as_d() == 0.,
        };
        if zero {
            return hard("Division by zero");
        }
    }
    let double = matches!(lhs, Expr::Double(_)) || matches!(rhs, Expr::Double(_));
    Ok(if double {
        Expr::Double(match op {
            '-' => lhs.as_d() - rhs.as_d(),
            '*' => lhs.as_d() * rhs.as_d(),
            '/' => lhs.as_d() / rhs.as_d(),
            // `std::fmod`
            _ => lhs.as_d() % rhs.as_d(),
        })
    } else {
        Expr::Int(match op {
            '-' => lhs.as_i().wrapping_sub(rhs.as_i()),
            '*' => lhs.as_i().wrapping_mul(rhs.as_i()),
            '/' => lhs.as_i() / rhs.as_i(),
            _ => lhs.as_i() % rhs.as_i(),
        })
    })
}

/// `expr::compare_op(lhs, rhs, op, invert)`.
///
/// Upstream quirk preserved: two numeric operands compare *equal* within `1e-8`
/// when either side is a double, but with exact integer equality when both are
/// integers. Pinned by [`tests::float_equality_uses_a_1e_8_tolerance`].
fn compare_op(lhs: Expr, rhs: Expr, op: char, invert: bool) -> PResult<Expr> {
    if lhs == Expr::Empty {
        return Ok(Expr::Empty);
    }
    let value = if lhs.numeric_type() && rhs.numeric_type() {
        let double = matches!(lhs, Expr::Double(_)) || matches!(rhs, Expr::Double(_));
        match op {
            '=' => {
                if double {
                    (lhs.as_d() - rhs.as_d()).abs() < 1e-8
                } else {
                    lhs.as_i() == rhs.as_i()
                }
            }
            '<' => {
                if double {
                    lhs.as_d() < rhs.as_d()
                } else {
                    lhs.as_i() < rhs.as_i()
                }
            }
            _ => {
                if double {
                    lhs.as_d() > rhs.as_d()
                } else {
                    lhs.as_i() > rhs.as_i()
                }
            }
        }
    } else if matches!(lhs, Expr::Bool(_)) && matches!(rhs, Expr::Bool(_)) {
        if op != '=' {
            return hard("Cannot compare the types.");
        }
        lhs == rhs
    } else if matches!(lhs, Expr::String(_)) || matches!(rhs, Expr::String(_)) {
        let l = lhs.to_string();
        let r = rhs.to_string();
        match op {
            '=' => l == r,
            '<' => l < r,
            _ => l > r,
        }
    } else {
        return hard("Cannot compare the types.");
    };
    Ok(Expr::Bool(if invert { !value } else { value }))
}

/// `expr::logical_op(lhs, rhs, op)`. Note that both sides are always evaluated:
/// there is no short-circuiting upstream, and none here.
fn logical_op(lhs: Expr, rhs: Expr, op: char) -> PResult<Expr> {
    if lhs == Expr::Empty {
        return Ok(Expr::Empty);
    }
    match (&lhs, &rhs) {
        (Expr::Bool(l), Expr::Bool(r)) => Ok(Expr::Bool(if op == '|' { *l || *r } else { *l && *r })),
        _ => hard("Cannot apply logical operation to non-boolean operators."),
    }
}

/// `expr::unary_minus`.
fn unary_minus(v: Expr) -> PResult<Expr> {
    Ok(match v {
        Expr::Empty => Expr::Empty,
        Expr::Int(i) => Expr::Int(-i),
        Expr::Double(d) => Expr::Double(-d),
        _ => return hard("Cannot apply unary minus operator."),
    })
}

/// `expr::unary_not`.
fn unary_not(v: Expr) -> PResult<Expr> {
    Ok(match v {
        Expr::Empty => Expr::Empty,
        Expr::Bool(b) => Expr::Bool(!b),
        _ => return hard("Cannot apply a not operator."),
    })
}

/// `expr::unary_integer`.
fn unary_integer(v: Expr) -> PResult<Expr> {
    Ok(match v {
        Expr::Empty => Expr::Empty,
        Expr::Int(i) => Expr::Int(i),
        Expr::Double(d) => Expr::Int(d as i32),
        _ => return hard("Cannot convert to integer."),
    })
}

/// `expr::round`.
fn expr_round(v: Expr) -> PResult<Expr> {
    Ok(match v {
        Expr::Empty => Expr::Empty,
        Expr::Int(i) => Expr::Int(i),
        Expr::Double(d) => Expr::Int(d.round() as i32),
        _ => return hard("Cannot round a non-numeric value."),
    })
}

/// `expr::floor`.
///
/// Upstream quirk preserved: unlike `round`, `floor` has no `TYPE_EMPTY` case,
/// so calling it inside a skipped block reports
/// "Cannot floor a non-numeric value.".
fn expr_floor(v: Expr) -> PResult<Expr> {
    Ok(match v {
        Expr::Int(i) => Expr::Int(i),
        Expr::Double(d) => Expr::Int(d.floor() as i32),
        _ => return hard("Cannot floor a non-numeric value."),
    })
}

/// `expr::ceil`. Same missing `TYPE_EMPTY` case as [`expr_floor`].
fn expr_ceil(v: Expr) -> PResult<Expr> {
    Ok(match v {
        Expr::Int(i) => Expr::Int(i),
        Expr::Double(d) => Expr::Int(d.ceil() as i32),
        _ => return hard("Cannot ceil a non-numeric value."),
    })
}

/// `expr::function_2params` for `min()` / `max()`.
fn function_2params(a: Expr, b: Expr, is_max: bool) -> PResult<Expr> {
    if a == Expr::Empty {
        return Ok(Expr::Empty);
    }
    a.throw_if_not_numeric("Not a numeric type.")?;
    b.throw_if_not_numeric("Not a numeric type.")?;
    Ok(if matches!(a, Expr::Double(_)) || matches!(b, Expr::Double(_)) {
        Expr::Double(if is_max {
            a.as_d().max(b.as_d())
        } else {
            a.as_d().min(b.as_d())
        })
    } else {
        Expr::Int(if is_max {
            a.as_i().max(b.as_i())
        } else {
            a.as_i().min(b.as_i())
        })
    })
}

/// `expr::random(param1, param2, rng)`. See the module doc: the range mapping is
/// ours, not libstdc++'s.
fn random(a: Expr, b: Expr, rng: &mut Mt19937) -> PResult<Expr> {
    if a == Expr::Empty {
        return Ok(Expr::Empty);
    }
    a.throw_if_not_numeric("Not a numeric type.")?;
    b.throw_if_not_numeric("Not a numeric type.")?;
    Ok(if matches!(a, Expr::Double(_)) || matches!(b, Expr::Double(_)) {
        let (lo, hi) = (a.as_d(), b.as_d());
        Expr::Double(lo + (hi - lo) * rng.next_f64())
    } else {
        let (lo, hi) = (a.as_i(), b.as_i());
        if hi <= lo {
            Expr::Int(lo)
        } else {
            let span = (i64::from(hi) - i64::from(lo) + 1) as u64;
            Expr::Int((i64::from(lo) + (u64::from(rng.next_u32()) % span) as i64) as i32)
        }
    })
}

/// `expr::digits<leading_zeros>(param1, param2, param3)`.
fn digits(a: Expr, b: Expr, c: Expr, leading_zeros: bool) -> PResult<Expr> {
    if a == Expr::Empty {
        return Ok(Expr::Empty);
    }
    a.throw_if_not_numeric("Not a numeric type.")?;
    if !matches!(b, Expr::Int(_)) {
        return hard("digits: second parameter must be integer");
    }
    let has_decimals = c != Expr::Empty;
    if has_decimals && !matches!(c, Expr::Int(_)) {
        return hard("digits: third parameter must be integer");
    }
    let ndigits = b.as_i().clamp(0, 64) as usize;
    let s = if has_decimals {
        // `sprintf("%0*.*lf" | "%*.*lf", ndigits, decimals, param1.as_d())`
        let decimals = c.as_i().clamp(0, 64) as usize;
        pad(&format!("{:.*}", decimals, a.as_d()), ndigits, leading_zeros)
    } else {
        // `sprintf("%0*d" | "%*d", ndigits, param1.as_i_rounded())`
        pad(&a.as_i_rounded().to_string(), ndigits, leading_zeros)
    };
    Ok(Expr::String(s))
}

/// `printf`'s width padding: spaces on the left, or zeros after the sign.
fn pad(body: &str, width: usize, zeros: bool) -> String {
    if body.len() >= width {
        return body.to_string();
    }
    let fill = width - body.len();
    if zeros {
        if let Some(rest) = body.strip_prefix('-') {
            format!("-{}{}", "0".repeat(fill), rest)
        } else {
            format!("{}{}", "0".repeat(fill), body)
        }
    } else {
        format!("{}{}", " ".repeat(fill), body)
    }
}

/// `expr::regex_op(lhs, rhs, op, out)`.
fn regex_op(lhs: Expr, pattern: &str, op: char) -> PResult<Expr> {
    if lhs == Expr::Empty {
        return Ok(Expr::Empty);
    }
    let Expr::String(subject) = &lhs else {
        return hard("Left hand side of a regex match must be a string.");
    };
    match regex::Regex::new(pattern) {
        Ok(re) => {
            let mut result = re.is_match(subject);
            if op == '!' {
                result = !result;
            }
            Ok(Expr::Bool(result))
        }
        Err(e) => hard(format!("Regular expression compilation failed: {e}")),
    }
}

/// `expr::one_of_test<RegEx>`.
fn one_of_test(matched: &Expr, pattern: &Expr, out: Expr, is_regex: bool) -> PResult<Expr> {
    if *matched == Expr::Empty {
        return Ok(Expr::Empty);
    }
    if out == Expr::Bool(true) {
        return Ok(out);
    }
    let Expr::String(m) = matched else {
        return hard("one_of(): First parameter (the string to match against) has to be a string value");
    };
    let Expr::String(p) = pattern else {
        return hard("one_of(): Pattern has to be a string value");
    };
    Ok(Expr::Bool(if is_regex {
        match regex::Regex::new(p) {
            Ok(re) => re.is_match(m),
            Err(_) => return hard("Regular expression compilation failed"),
        }
    } else {
        m == p
    }))
}

/// `expr::one_of_test_regex`.
fn one_of_test_regex(matched: &Expr, pattern: &str, out: Expr) -> PResult<Expr> {
    if *matched == Expr::Empty {
        return Ok(Expr::Empty);
    }
    if out == Expr::Bool(true) {
        return Ok(out);
    }
    if !matches!(matched, Expr::String(_)) {
        return hard("one_of(): First parameter (the string to match against) has to be a string value");
    }
    regex_op(matched.clone(), pattern, '=')
}

/// `InterpolateTableContext::evaluate`.
fn interpolate_table_evaluate(x: &Expr, table: &[(f64, f64)]) -> PResult<Expr> {
    if *x == Expr::Empty {
        return Ok(Expr::Empty);
    }
    let xv = x.as_d();
    let mut out: Option<f64> = None;
    for i in 1..table.len() {
        let (x0, y0) = table[i - 1];
        let (x1, y1) = table[i];
        if x0 > x1 {
            return hard("X coordinates of the table must be increasing");
        }
        if out.is_none() && xv >= x0 && xv <= x1 {
            out = Some(if xv == x0 {
                y0
            } else if xv == x1 {
                y1
            } else if crate::libslic3r::is_approx_f64(x0, x1, crate::libslic3r::EPSILON) {
                0.5 * (y0 + y1)
            } else {
                // `Slic3r::lerp(y0, y1, t)`
                y0 * (1. - (xv - x0) / (x1 - x0)) + y1 * ((xv - x0) / (x1 - x0))
            });
        }
    }
    if let Some(v) = out {
        return Ok(Expr::Double(v));
    }
    // Clamp x into the table range with EPSILON.
    let eps = crate::libslic3r::EPSILON;
    if let (Some(&(fx, fy)), Some(&(lx, ly))) = (table.first(), table.last()) {
        if xv > fx - eps && xv < fx {
            return Ok(Expr::Double(fy));
        }
        if xv > lx && xv < lx + eps {
            return Ok(Expr::Double(ly));
        }
    }
    hard("Interpolation value is outside the table range")
}

/// `MyContext::evaluate_count`.
fn evaluate_count(e: &Expr) -> PResult<usize> {
    match e {
        Expr::Int(i) if *i >= 0 => Ok(*i as usize),
        Expr::Int(_) => hard("Negative vector size is not allowed"),
        _ => hard("Vector size must be an integer"),
    }
}

/// `MyContext::scalar_variable_assign_scalar`: keep the type of the existing
/// variable, or take the type of the expression for a brand new one.
fn scalar_option_from_expr(e: &Expr, lhs: &OptWithPos) -> PResult<ConfigOption> {
    if let Some(existing) = &lhs.opt {
        match existing {
            ConfigOption::Int(_) => {
                if !e.numeric_type() {
                    return hard("Right side is not a numeric expression");
                }
                return Ok(ConfigOption::Int(e.as_i()));
            }
            ConfigOption::Float(_) => {
                if !e.numeric_type() {
                    return hard("Right side is not a numeric expression");
                }
                return Ok(ConfigOption::Float(e.as_d()));
            }
            ConfigOption::Bool(_) => {
                return match e {
                    Expr::Bool(b) => Ok(ConfigOption::Bool(*b)),
                    _ => hard("Right side is not a boolean expression"),
                }
            }
            ConfigOption::String(_) => return Ok(ConfigOption::String(e.to_string())),
            _ => {}
        }
    }
    Ok(match e {
        Expr::Bool(b) => ConfigOption::Bool(*b),
        Expr::Int(i) => ConfigOption::Int(*i),
        Expr::Double(d) => ConfigOption::Float(*d),
        Expr::String(s) => ConfigOption::String(s.clone()),
        Expr::Empty => return hard("Cannot assign an empty value"),
    })
}

/// `MyContext::fill_vector_from_initializer_list`: the element type follows the
/// existing vector variable, or the type of the first element for a new one.
fn vector_option_from_exprs(items: &[Expr], lhs: &OptWithPos) -> PResult<ConfigOption> {
    let kind = match &lhs.opt {
        Some(ConfigOption::Ints { .. }) => 'i',
        Some(ConfigOption::Floats { .. }) => 'f',
        Some(ConfigOption::Bools { .. }) => 'b',
        Some(ConfigOption::Strings(_)) => 's',
        _ => match items.first() {
            Some(Expr::Bool(_)) => 'b',
            Some(Expr::Int(_)) => 'i',
            Some(Expr::Double(_)) => 'f',
            _ => 's',
        },
    };
    Ok(match kind {
        'i' => ConfigOption::Ints {
            values: items.iter().map(|e| e.as_i()).collect(),
            nullable: false,
        },
        'f' => ConfigOption::Floats {
            values: items.iter().map(|e| e.as_d()).collect(),
            nullable: false,
        },
        'b' => ConfigOption::Bools {
            values: items
                .iter()
                .map(|e| match e {
                    Expr::Bool(b) => u8::from(*b),
                    other => u8::from(other.as_i() != 0),
                })
                .collect(),
            nullable: false,
        },
        _ => ConfigOption::Strings(items.iter().map(|e| e.to_string()).collect()),
    })
}

/// `MyContext::tag_to_error_message`, preserved verbatim for parity with the
/// upstream error texts.
pub fn tag_to_error_message() -> &'static BTreeMap<&'static str, &'static str> {
    use std::sync::OnceLock;
    static MAP: OnceLock<BTreeMap<&'static str, &'static str>> = OnceLock::new();
    MAP.get_or_init(|| {
        BTreeMap::from([
            ("eoi", "Unknown syntax error"),
            ("start", "Unknown syntax error"),
            ("text", "Invalid text."),
            ("text_block", "Invalid text block."),
            ("macro", "Invalid macro."),
            ("repeat", "Unknown syntax error"),
            ("if_else_output", "Not an {if}{else}{endif} macro."),
            ("switch_output", "Not a {switch}{case}{endswitch} macro."),
            (
                "legacy_variable_expansion",
                "Expecting a legacy variable expansion format",
            ),
            ("identifier", "Expecting an identifier."),
            ("conditional_expression", "Expecting a conditional expression."),
            ("logical_or_expression", "Expecting a boolean expression."),
            ("logical_and_expression", "Expecting a boolean expression."),
            ("equality_expression", "Expecting an equality expression."),
            ("bool_expr_eval", "Expecting a boolean expression."),
            ("relational_expression", "Expecting a relational expression."),
            ("additive_expression", "Expecting an arithmetic expression."),
            ("multiplicative_expression", "Expecting an arithmetic expression."),
            ("unary_expression", "Expecting an expression."),
            (
                "scalar_variable_reference",
                "Expecting a scalar variable reference.",
            ),
            ("variable_reference", "Expecting a variable reference."),
            ("regular_expression", "Expecting a regular expression."),
        ])
    })
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    fn pp() -> PlaceholderParser {
        let mut p = PlaceholderParser::new(None);
        p.set_int("num_extruders", 4);
        p.set_string("printer_notes", "PRINTER_VENDOR_PRUSA3D PRINTER_MODEL_MK2");
        p.set_float("layer_height", 0.2);
        p.set_bool("has_wipe_tower", true);
        p.set(
            "temperature",
            ConfigOption::Ints {
                values: vec![205, 210, 215],
                nullable: false,
            },
        );
        p.set(
            "nozzle_diameter",
            ConfigOption::Floats {
                values: vec![0.4, 0.6],
                nullable: false,
            },
        );
        p.set_strings("filament_type", vec!["PLA".to_string(), "PETG".to_string()]);
        p
    }

    fn run(templ: &str) -> String {
        pp().process_simple(templ, 0).expect(templ)
    }

    fn run_err(templ: &str) -> String {
        pp().process_simple(templ, 0).unwrap_err().message
    }

    // -- Ported from tests/fff_print/test_custom_gcode.cpp / the Perl
    //    placeholder parser tests: plain text and simple substitution. --

    #[test]
    fn plain_text_passes_through() {
        assert_eq!(run("G28 ; home\n"), "G28 ; home\n");
        assert_eq!(run(""), "");
    }

    #[test]
    fn legacy_bracket_expansion() {
        assert_eq!(run("[num_extruders]"), "4");
        assert_eq!(run("M104 S[temperature]"), "M104 S205");
        // A legacy `name_N` suffix indexes the vector.
        assert_eq!(run("[temperature_1]"), "210");
    }

    #[test]
    fn brace_expansion_and_arithmetic() {
        assert_eq!(run("{num_extruders}"), "4");
        assert_eq!(run("{num_extruders * 2}"), "8");
        assert_eq!(run("{num_extruders + 1}"), "5");
        assert_eq!(run("{10 - 3}"), "7");
        assert_eq!(run("{7 / 2}"), "3", "integer division truncates");
        assert_eq!(run("{7.0 / 2}"), "3.5");
        assert_eq!(run("{7 % 3}"), "1");
        assert_eq!(run("{2 * (3 + 4)}"), "14");
        assert_eq!(run("{-num_extruders}"), "-4");
    }

    #[test]
    fn double_formatting_has_no_trailing_zeros() {
        assert_eq!(run("{layer_height}"), "0.2");
        assert_eq!(run("{layer_height * 2}"), "0.4");
        assert_eq!(run("{1.0}"), "1");
    }

    #[test]
    fn comparisons_and_booleans() {
        assert_eq!(run("{num_extruders > 2}"), "true");
        assert_eq!(run("{num_extruders < 2}"), "false");
        assert_eq!(run("{num_extruders >= 4}"), "true");
        assert_eq!(run("{num_extruders <= 3}"), "false");
        assert_eq!(run("{num_extruders == 4}"), "true");
        assert_eq!(run("{num_extruders != 4}"), "false");
        assert_eq!(run("{num_extruders <> 4}"), "false");
        assert_eq!(run("{true and false}"), "false");
        assert_eq!(run("{true or false}"), "true");
        assert_eq!(run("{true && false}"), "false");
        assert_eq!(run("{true || false}"), "true");
        assert_eq!(run("{not true}"), "false");
        assert_eq!(run("{!has_wipe_tower}"), "false");
    }

    /// Upstream compares doubles with a hard-coded `1e-8` tolerance, but
    /// integers exactly.
    #[test]
    fn float_equality_uses_a_1e_8_tolerance() {
        assert_eq!(run("{0.1 + 0.2 == 0.3}"), "true");
        assert_eq!(run("{1.0 == 1.000000001}"), "true");
        assert_eq!(run("{1.0 == 1.0001}"), "false");
    }

    #[test]
    fn ternary_operator() {
        assert_eq!(run("{num_extruders > 1 ? \"multi\" : \"single\"}"), "multi");
        assert_eq!(run("{num_extruders > 9 ? \"multi\" : \"single\"}"), "single");
    }

    #[test]
    fn builtin_functions() {
        assert_eq!(run("{min(3, 5)}"), "3");
        assert_eq!(run("{max(3, 5)}"), "5");
        assert_eq!(run("{min(3, 5.5)}"), "3", "mixed types promote to double");
        assert_eq!(run("{int(3.7)}"), "3");
        assert_eq!(run("{round(3.5)}"), "4");
        assert_eq!(run("{floor(3.7)}"), "3");
        assert_eq!(run("{ceil(3.2)}"), "4");
        assert_eq!(run("{size(temperature)}"), "3");
        assert_eq!(run("{empty(temperature)}"), "false");
        assert_eq!(run("{is_nil(layer_height)}"), "false");
    }

    #[test]
    fn digits_and_zdigits() {
        assert_eq!(run("{digits(7, 3)}"), "  7");
        assert_eq!(run("{zdigits(7, 3)}"), "007");
        assert_eq!(run("{zdigits(3.14159, 8, 3)}"), "0003.142");
        assert_eq!(run("{digits(-7, 4)}"), "  -7");
        assert_eq!(run("{zdigits(-7, 4)}"), "-007");
    }

    #[test]
    fn string_concatenation_and_literals() {
        assert_eq!(run("{\"a\" + \"b\"}"), "ab");
        assert_eq!(run("{\"n=\" + num_extruders}"), "n=4");
        assert_eq!(run("{num_extruders + \" extruders\"}"), "4 extruders");
        assert_eq!(run("{\"line\\nbreak\"}"), "line\nbreak");
        assert_eq!(run("{\"quote\\\"d\"}"), "quote\"d");
    }

    #[test]
    fn vector_indexing() {
        assert_eq!(run("{temperature[0]}"), "205");
        assert_eq!(run("{temperature[2]}"), "215");
        // Orca: a negative index falls back to element 0, and an out of range
        // index wraps to 0 as well.
        assert_eq!(run("{temperature[-1]}"), "205");
        assert_eq!(run("{temperature[99]}"), "205");
        assert_eq!(run("{filament_type[1]}"), "PETG");
        assert_eq!(run("{temperature[num_extruders - 3]}"), "210");
    }

    #[test]
    fn omitted_index_on_a_float_vector_uses_the_extruder_id() {
        // `vector_element_to_expr` allows an unindexed coFloats reference.
        assert_eq!(run("{nozzle_diameter}"), "0.4");
    }

    #[test]
    fn one_of_matches_literals_and_regexes() {
        assert_eq!(run("{one_of(filament_type[0], \"PLA\", \"PETG\")}"), "true");
        assert_eq!(run("{one_of(filament_type[0], \"ABS\", \"PETG\")}"), "false");
        assert_eq!(run("{one_of(filament_type[0], /PL./)}"), "true");
        assert_eq!(run("{one_of(filament_type[0], /AB./)}"), "false");
    }

    #[test]
    fn regex_match_operators() {
        assert_eq!(run("{printer_notes =~ /.*PRINTER_MODEL_MK2.*/}"), "true");
        assert_eq!(run("{printer_notes =~ /.*PRINTER_MODEL_MK3.*/}"), "false");
        assert_eq!(run("{printer_notes !~ /.*PRINTER_MODEL_MK3.*/}"), "true");
        assert_eq!(run("{filament_type[0] =~ /P[LE]A/}"), "true");
        assert_eq!(run("{filament_type[1] =~ /PLA|PETG/}"), "true");
    }

    #[test]
    fn if_else_endif_with_text_blocks() {
        assert_eq!(run("{if num_extruders > 1}multi{else}single{endif}"), "multi");
        assert_eq!(run("{if num_extruders > 9}multi{else}single{endif}"), "single");
        assert_eq!(run("{if false}a{elsif true}b{else}c{endif}"), "b");
        assert_eq!(run("{if false}a{elsif false}b{else}c{endif}"), "c");
        assert_eq!(run("{if true}a{elsif true}b{endif}"), "a");
        assert_eq!(run("{if false}a{endif}"), "");
        // Surrounding text is preserved verbatim.
        assert_eq!(
            run("M104 S{if num_extruders > 1}210{else}200{endif} ; nozzle\n"),
            "M104 S210 ; nozzle\n"
        );
    }

    #[test]
    fn if_then_statement_form() {
        assert_eq!(run("{if num_extruders > 1 then \"multi\"; endif}"), "multi");
        assert_eq!(
            run("{if num_extruders > 9 then \"multi\"; else \"single\"; endif}"),
            "single"
        );
    }

    #[test]
    fn a_skipped_branch_is_not_evaluated() {
        // `1 / 0` in the untaken branch must not raise: the whole branch is
        // parsed with the expression evaluator suppressed.
        assert_eq!(run("{if false}{1 / 0}{else}ok{endif}"), "ok");
        assert_eq!(run("{true ? 1 : 1 / 0}"), "1");
    }

    #[test]
    fn local_and_global_variables() {
        assert_eq!(run("{local a = 3}{a * 2}"), "6");
        assert_eq!(run("{local a = 3; a = a + 1; a}"), "4");
        assert_eq!(run("{local s = \"x\"; s + \"y\"}"), "xy");
    }

    #[test]
    fn interpolate_table_lerps() {
        assert_eq!(run("{interpolate_table(1.5, (1, 10), (2, 20))}"), "15");
        assert_eq!(run("{interpolate_table(1, (1, 10), (2, 20))}"), "10");
        assert_eq!(run("{interpolate_table(2, (1, 10), (2, 20))}"), "20");
        assert!(run_err("{interpolate_table(5, (1, 10), (2, 20))}")
            .contains("Interpolation value is outside the table range"));
    }

    #[test]
    fn evaluate_boolean_expression_entry_point() {
        let p = pp();
        assert!(
            PlaceholderParser::evaluate_boolean_expression("num_extruders > 1", p.config(), None).unwrap()
        );
        assert!(
            !PlaceholderParser::evaluate_boolean_expression("num_extruders > 9", p.config(), None).unwrap()
        );
        // A non-boolean expression is a runtime error.
        assert!(PlaceholderParser::evaluate_boolean_expression("num_extruders", p.config(), None).is_err());
    }

    #[test]
    fn config_override_wins_over_the_stored_config() {
        let p = pp();
        let mut over = DynamicConfig::new();
        over.set_key_value("num_extruders", ConfigOption::Int(9));
        assert_eq!(
            p.process("{num_extruders}", 0, Some(&over), None, None).unwrap(),
            "9"
        );
    }

    #[test]
    fn errors_report_the_line_and_the_message() {
        let e = run_err("{no_such_variable}");
        assert!(e.contains("Not a variable name"), "{e}");
        assert!(e.starts_with("Parsing error at line 1:"), "{e}");
        assert!(run_err("{1 / 0}").contains("Division by zero"));
        assert!(run_err("{\"a\" - 1}").contains("Cannot subtract non-numeric types."));
        assert!(run_err("{true + 1}").contains("Cannot add non-numeric types."));
        assert!(run_err("{1 and 2}").contains("Cannot apply logical operation to non-boolean operators."));
        let e = run_err("{if true}x");
        assert!(e.contains("{if}{else}{endif}") || e.contains("Expecting"), "{e}");
    }

    #[test]
    fn multi_line_errors_report_the_right_line() {
        let e = run_err("G28\nG1 Z5\n{no_such_variable}\n");
        assert!(e.contains("Parsing error at line 3:"), "{e}");
    }

    /// A realistic `machine_start_gcode` in the shape the bundled profiles use.
    #[test]
    fn realistic_machine_start_gcode() {
        let mut p = PlaceholderParser::new(None);
        p.set(
            "nozzle_temperature_initial_layer",
            ConfigOption::Ints {
                values: vec![220, 240],
                nullable: false,
            },
        );
        p.set(
            "bed_temperature_initial_layer_single",
            ConfigOption::Ints {
                values: vec![60],
                nullable: false,
            },
        );
        p.set("filament_type", ConfigOption::Strings(vec!["PLA".to_string()]));
        p.set_bool("is_bbl_printer", false);
        p.set_int("initial_extruder", 0);

        let templ = "\
M140 S[bed_temperature_initial_layer_single] ; set bed temp
M104 S{nozzle_temperature_initial_layer[initial_extruder]} ; set nozzle temp
G28 ; home all axes
{if filament_type[0] == \"PLA\"}M106 S255 ; part cooling on for PLA
{else}M106 S0 ; no cooling
{endif}G92 E0
";
        let out = p.process_simple(templ, 0).unwrap();
        assert_eq!(
            out,
            "\
M140 S60 ; set bed temp
M104 S220 ; set nozzle temp
G28 ; home all axes
M106 S255 ; part cooling on for PLA
G92 E0
"
        );
    }

    #[test]
    fn non_ascii_is_allowed_in_text_but_not_in_code() {
        assert_eq!(run("; naïve comment\n"), "; naïve comment\n");
        assert_eq!(run("{\"naïve\"}"), "naïve");
        // The skipper is what rejects a non-ASCII byte, so the error only
        // surfaces once a rule reaches it: `{naïve}` fails earlier, in
        // `resolve_variable`, exactly as upstream does.
        assert!(run_err("{naïve}").contains("Not a variable name"));
        assert!(run_err("{layer_height ï}").contains("Non-ASCII7"));
    }

    #[test]
    fn mt19937_matches_the_reference_stream() {
        // The canonical MT19937 test vector: seeded with 5489, the first output
        // is 3499211612.
        let mut rng = Mt19937::default();
        assert_eq!(rng.next_u32(), 3_499_211_612);
        assert_eq!(rng.next_u32(), 581_869_302);
        assert_eq!(rng.next_u32(), 3_890_346_734);
    }

    #[test]
    fn regex_subset_behaves_like_ecmascript_regex_match() {
        use super::regex::Regex;
        assert!(Regex::new("abc").unwrap().is_match("abc"));
        assert!(!Regex::new("abc").unwrap().is_match("abcd"), "anchored");
        assert!(Regex::new(".*abc.*").unwrap().is_match("xxabcyy"));
        assert!(Regex::new("a|b").unwrap().is_match("b"));
        assert!(Regex::new("[a-c]+").unwrap().is_match("abcabc"));
        assert!(!Regex::new("[^a-c]+").unwrap().is_match("abc"));
        assert!(Regex::new(r"\d{3}").unwrap().is_match("123"));
        assert!(!Regex::new(r"\d{3}").unwrap().is_match("12"));
        assert!(Regex::new("(ab)+c").unwrap().is_match("ababc"));
        assert!(Regex::new("colou?r").unwrap().is_match("color"));
        assert!(Regex::new("colou?r").unwrap().is_match("colour"));
        assert!(Regex::new("^abc").is_err(), "anchors are refused");
    }
}
