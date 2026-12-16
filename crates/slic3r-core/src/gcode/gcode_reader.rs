//! Port of libslic3r/GCodeReader.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! A tiny line-oriented G-code parser: splits a buffer or file into lines,
//! extracts the command word and the numeric axis words (X Y Z E F I J P),
//! and tracks the current position for G0/G1/G2/G3/G92.
//!
//! Upstream stores a full `GCodeConfig` in the reader; only a handful of its
//! fields are ever read (`use_relative_e_distances` here, the retraction
//! values by `GCodeProcessor::process_G10/G11`, and four filament vectors by
//! `export_config_for_render`). Until the config module lands, those fields
//! live in the local [`GCodeReaderConfig`] stub.

use std::path::Path;

/// Axis indices as used by `GCodeLine::m_axis` (upstream `Axis` enum:
/// X, Y, Z, E, F, I, J, P, NUM_AXES, UNKNOWN_AXIS = NUM_AXES).
pub const X: usize = 0;
pub const Y: usize = 1;
pub const Z: usize = 2;
pub const E: usize = 3;
pub const F: usize = 4;
pub const I: usize = 5;
pub const J: usize = 6;
pub const P: usize = 7;
pub const NUM_AXES: usize = 8;
pub const UNKNOWN_AXIS: usize = NUM_AXES;
pub const NUM_AXES_WITH_UNKNOWN: usize = 9;

/// Subset of upstream `GCodeConfig` consumed by the reader and by the
/// processor's G10/G11 handling. Vector options follow `ConfigOptionVector::get_at`
/// semantics (index, falling back to the first value).
#[derive(Debug, Clone, PartialEq)]
pub struct GCodeReaderConfig {
    pub use_relative_e_distances: bool,
    pub retraction_length: Vec<f64>,
    pub retraction_speed: Vec<f64>,
    pub deretraction_speed: Vec<f64>,
    pub retract_restart_extra: Vec<f64>,
    pub filament_colour: Vec<String>,
    pub filament_is_support: Vec<bool>,
    pub filament_type: Vec<String>,
    pub filament_map: Vec<i32>,
}

impl Default for GCodeReaderConfig {
    fn default() -> Self {
        Self {
            use_relative_e_distances: false,
            retraction_length: vec![0.8],
            retraction_speed: vec![30.0],
            deretraction_speed: vec![0.0],
            retract_restart_extra: vec![0.0],
            filament_colour: Vec::new(),
            filament_is_support: Vec::new(),
            filament_type: Vec::new(),
            filament_map: Vec::new(),
        }
    }
}

/// `ConfigOptionVector<T>::get_at(i)`: `values[i]` if in range, else `values.front()`.
pub fn get_at<T: Copy + Default>(values: &[T], i: usize) -> T {
    debug_assert!(!values.is_empty());
    match values.get(i) {
        Some(v) => *v,
        None => values.first().copied().unwrap_or_default(),
    }
}

#[inline]
pub(crate) fn is_whitespace(c: u8) -> bool {
    c == b' ' || c == b'\t'
}
#[inline]
pub(crate) fn is_end_of_line(c: u8) -> bool {
    c == b'\r' || c == b'\n' || c == 0
}
#[inline]
pub(crate) fn is_end_of_gcode_line(c: u8) -> bool {
    c == b';' || is_end_of_line(c)
}
#[inline]
pub(crate) fn is_end_of_word(c: u8) -> bool {
    is_whitespace(c) || is_end_of_gcode_line(c)
}
/// Byte at `i`, or NUL past the end (mirrors reading the C string terminator).
#[inline]
pub(crate) fn at(s: &[u8], i: usize) -> u8 {
    if i < s.len() {
        s[i]
    } else {
        0
    }
}
#[inline]
pub(crate) fn skip_whitespaces(s: &[u8], mut i: usize) -> usize {
    while is_whitespace(at(s, i)) {
        i += 1;
    }
    i
}
#[inline]
pub(crate) fn skip_word(s: &[u8], mut i: usize) -> usize {
    while !is_end_of_word(at(s, i)) {
        i += 1;
    }
    i
}

/// Equivalent of `fast_float::from_chars(begin, end, double)`: parses a
/// decimal floating point number (optional '-', digits, optional fraction,
/// optional exponent) starting at `i`. Returns `(value, end_index)` where
/// `end_index == i` means nothing was parsed.
pub(crate) fn parse_double(s: &[u8], i: usize) -> (f64, usize) {
    let mut p = i;
    if at(s, p) == b'-' {
        p += 1;
    }
    let mant_start = p;
    let mut digits = 0usize;
    while at(s, p).is_ascii_digit() {
        p += 1;
        digits += 1;
    }
    if at(s, p) == b'.' {
        p += 1;
        while at(s, p).is_ascii_digit() {
            p += 1;
            digits += 1;
        }
    }
    if digits == 0 {
        return (0.0, i);
    }
    let mant_end = p;
    // exponent
    if at(s, p) == b'e' || at(s, p) == b'E' {
        let mut q = p + 1;
        if at(s, q) == b'+' || at(s, q) == b'-' {
            q += 1;
        }
        if at(s, q).is_ascii_digit() {
            while at(s, q).is_ascii_digit() {
                q += 1;
            }
            p = q;
        }
    }
    let _ = mant_start;
    let _ = mant_end;
    let text = std::str::from_utf8(&s[i..p]).unwrap_or("");
    match text.parse::<f64>() {
        Ok(v) => (v, p),
        Err(_) => (0.0, i),
    }
}

/// `strtod`-like parse used by `GCodeLine::has_value`: skips leading
/// whitespace, accepts an optional sign.
fn parse_strtod(s: &[u8], i: usize) -> (f64, usize) {
    let mut p = i;
    while at(s, p) == b' ' || at(s, p) == b'\t' {
        p += 1;
    }
    let sign_pos = p;
    if at(s, p) == b'+' || at(s, p) == b'-' {
        p += 1;
    }
    let (v, end) = parse_double(s, p);
    if end == p {
        return (0.0, i);
    }
    if at(s, sign_pos) == b'-' {
        (-v, end)
    } else {
        (v, end)
    }
}

/// One parsed G-code line (`GCodeReader::GCodeLine`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct GCodeLine {
    raw: String,
    axis: [f32; NUM_AXES],
    mask: u32,
}

impl GCodeLine {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn reset(&mut self) {
        self.mask = 0;
        self.axis = [0.0; NUM_AXES];
        self.raw.clear();
    }

    #[inline]
    pub fn raw(&self) -> &str {
        &self.raw
    }

    /// The command word (first word after leading whitespace, up to the end
    /// of word / comment). Empty for blank and comment lines.
    pub fn cmd(&self) -> &str {
        let s = self.raw.as_bytes();
        let b = skip_whitespaces(s, 0);
        let e = skip_word(s, b);
        &self.raw[b..e]
    }

    /// Text after the first ';', or empty.
    pub fn comment(&self) -> &str {
        match self.raw.find(';') {
            Some(pos) => &self.raw[pos + 1..],
            None => "",
        }
    }

    pub fn clear(&mut self) {
        self.raw.clear();
    }

    #[inline]
    pub fn has(&self, axis: usize) -> bool {
        (self.mask & (1u32 << axis)) != 0
    }
    #[inline]
    pub fn value(&self, axis: usize) -> f32 {
        self.axis[axis]
    }

    /// `has(char)`: scans the raw string for a word starting with `axis`.
    pub fn has_char(&self, axis: u8) -> bool {
        let s = self.raw.as_bytes();
        let mut c = skip_whitespaces(s, 0);
        c = skip_word(s, c);
        while !is_end_of_gcode_line(at(s, c)) {
            c = skip_whitespaces(s, c);
            if is_end_of_gcode_line(at(s, c)) {
                break;
            }
            if at(s, c) == axis {
                return true;
            }
            c = skip_word(s, c);
        }
        false
    }

    /// `has_value(char, float&)`: like [`has_char`](Self::has_char) but also
    /// parses the number following the axis letter (`strtod` semantics).
    pub fn has_value(&self, axis: u8) -> Option<f32> {
        let s = self.raw.as_bytes();
        let mut c = skip_whitespaces(s, 0);
        c = skip_word(s, c);
        while !is_end_of_gcode_line(at(s, c)) {
            c = skip_whitespaces(s, c);
            if is_end_of_gcode_line(at(s, c)) {
                break;
            }
            if at(s, c) == axis {
                let (v, pend) = parse_strtod(s, c + 1);
                // strtod always yields a pointer; the value is accepted when the
                // number (possibly none, then pend == c + 1) ends at a word boundary.
                let pend = if pend == c + 1 { c + 1 } else { pend };
                if is_end_of_word(at(s, pend)) {
                    return Some(v as f32);
                }
            }
            c = skip_word(s, c);
        }
        None
    }

    pub fn new_x(&self, reader: &GCodeReader) -> f32 {
        if self.has(X) {
            self.x()
        } else {
            reader.x()
        }
    }
    pub fn new_y(&self, reader: &GCodeReader) -> f32 {
        if self.has(Y) {
            self.y()
        } else {
            reader.y()
        }
    }
    pub fn new_z(&self, reader: &GCodeReader) -> f32 {
        if self.has(Z) {
            self.z()
        } else {
            reader.z()
        }
    }
    pub fn new_e(&self, reader: &GCodeReader) -> f32 {
        if self.has(E) {
            self.e()
        } else {
            reader.e()
        }
    }
    pub fn new_f(&self, reader: &GCodeReader) -> f32 {
        if self.has(F) {
            self.f()
        } else {
            reader.f()
        }
    }
    pub fn dist_x(&self, reader: &GCodeReader) -> f32 {
        if self.has(X) {
            self.x() - reader.x()
        } else {
            0.0
        }
    }
    pub fn dist_y(&self, reader: &GCodeReader) -> f32 {
        if self.has(Y) {
            self.y() - reader.y()
        } else {
            0.0
        }
    }
    pub fn dist_z(&self, reader: &GCodeReader) -> f32 {
        if self.has(Z) {
            self.z() - reader.z()
        } else {
            0.0
        }
    }
    pub fn dist_e(&self, reader: &GCodeReader) -> f32 {
        if self.has(E) {
            self.e() - reader.e()
        } else {
            0.0
        }
    }
    pub fn dist_xy(&self, reader: &GCodeReader) -> f32 {
        let x = if self.has(X) { self.x() - reader.x() } else { 0.0 };
        let y = if self.has(Y) { self.y() - reader.y() } else { 0.0 };
        (x * x + y * y).sqrt()
    }

    pub fn cmd_is(&self, cmd_test: &str) -> bool {
        Self::cmd_is_str(&self.raw, cmd_test)
    }

    /// BBS: modified to support G2 and G3.
    fn is_move_cmd(&self) -> bool {
        self.cmd_is("G1") || self.cmd_is("G2") || self.cmd_is("G3")
    }
    pub fn extruding(&self, reader: &GCodeReader) -> bool {
        self.is_move_cmd() && self.dist_e(reader) > 0.0
    }
    pub fn retracting(&self, reader: &GCodeReader) -> bool {
        self.is_move_cmd() && self.dist_e(reader) < 0.0
    }
    pub fn travel(&self) -> bool {
        self.is_move_cmd() && !self.has(E)
    }

    /// `set(axis, value, decimal_digits)`: rewrites (or appends) the axis word in `raw`.
    pub fn set(&mut self, axis: usize, new_value: f32, decimal_digits: usize) {
        let value_str = format!("{:.*}", decimal_digits, new_value);
        let letter = match axis {
            X => 'X',
            Y => 'Y',
            Z => 'Z',
            F => 'F',
            I => 'I',
            J => 'J',
            _ => {
                debug_assert!(axis == E);
                'E'
            }
        };
        let match_str = format!(" {letter}");

        if self.has(axis) {
            // find(match) + 2; end = find(' ', pos + 1)
            if let Some(pos0) = self.raw.find(&match_str) {
                let pos = pos0 + 2;
                let end = self.raw[pos + 1..]
                    .find(' ')
                    .map(|e| e + pos + 1)
                    .unwrap_or(self.raw.len());
                self.raw.replace_range(pos..end, &value_str);
            }
        } else {
            match self.raw.find(' ') {
                None => {
                    self.raw.push_str(&match_str);
                    self.raw.push_str(&value_str);
                }
                Some(pos) => {
                    self.raw.insert_str(pos, &format!("{match_str}{value_str}"));
                }
            }
        }
        self.axis[axis] = new_value;
        self.mask |= 1u32 << axis;
    }

    pub fn has_x(&self) -> bool {
        self.has(X)
    }
    pub fn has_y(&self) -> bool {
        self.has(Y)
    }
    pub fn has_z(&self) -> bool {
        self.has(Z)
    }
    pub fn has_e(&self) -> bool {
        self.has(E)
    }
    pub fn has_f(&self) -> bool {
        self.has(F)
    }
    pub fn has_i(&self) -> bool {
        self.has(I)
    }
    pub fn has_j(&self) -> bool {
        self.has(J)
    }
    pub fn has_p(&self) -> bool {
        self.has(P)
    }
    pub fn has_unknown_axis(&self) -> bool {
        self.has(UNKNOWN_AXIS)
    }
    pub fn x(&self) -> f32 {
        self.axis[X]
    }
    pub fn y(&self) -> f32 {
        self.axis[Y]
    }
    pub fn z(&self) -> f32 {
        self.axis[Z]
    }
    pub fn e(&self) -> f32 {
        self.axis[E]
    }
    pub fn f(&self) -> f32 {
        self.axis[F]
    }
    pub fn i(&self) -> f32 {
        self.axis[I]
    }
    pub fn j(&self) -> f32 {
        self.axis[J]
    }
    pub fn p(&self) -> f32 {
        self.axis[P]
    }

    /// `cmd_is(gcode_line, cmd_test)`: the line's command word equals `cmd_test`.
    pub fn cmd_is_str(gcode_line: &str, cmd_test: &str) -> bool {
        let s = gcode_line.as_bytes();
        let c = skip_whitespaces(s, 0);
        let t = cmd_test.as_bytes();
        s.len() >= c + t.len() && &s[c..c + t.len()] == t && is_end_of_word(at(s, c + t.len()))
    }

    pub fn cmd_starts_with(gcode_line: &str, cmd_test: &str) -> bool {
        let s = gcode_line.as_bytes();
        let c = skip_whitespaces(s, 0);
        s[c..].starts_with(cmd_test.as_bytes())
    }

    pub fn extract_cmd(gcode_line: &str) -> String {
        let s = gcode_line.as_bytes();
        let b = skip_whitespaces(s, 0);
        let e = skip_word(s, b);
        gcode_line[b..e].to_string()
    }
}

/// Line-oriented G-code reader (`GCodeReader`).
#[derive(Debug, Clone)]
pub struct GCodeReader {
    config: GCodeReaderConfig,
    position: [f32; NUM_AXES],
    verbose: bool,
    /// To be set by the callback to stop parsing.
    parsing: bool,
}

impl Default for GCodeReader {
    fn default() -> Self {
        Self::new()
    }
}

impl GCodeReader {
    pub fn new() -> Self {
        Self {
            config: GCodeReaderConfig::default(),
            position: [0.0; NUM_AXES],
            verbose: false,
            parsing: false,
        }
    }

    pub fn reset(&mut self) {
        self.position = [0.0; NUM_AXES];
    }

    pub fn apply_config(&mut self, config: &GCodeReaderConfig) {
        self.config = config.clone();
    }

    pub fn config(&self) -> &GCodeReaderConfig {
        &self.config
    }

    pub fn get_config(&self) -> GCodeReaderConfig {
        self.config.clone()
    }

    /// `parse_buffer(buffer, callback)`.
    pub fn parse_buffer<C>(&mut self, buffer: &str, mut callback: C)
    where
        C: FnMut(&mut GCodeReader, &GCodeLine),
    {
        let bytes = buffer.as_bytes();
        let mut ptr = 0usize;
        let mut gline = GCodeLine::new();
        self.parsing = true;
        while self.parsing && at(bytes, ptr) != 0 {
            gline.reset();
            ptr = self.parse_line(bytes, ptr, &mut gline, &mut callback);
        }
    }

    /// `parse_buffer(buffer)` without a callback: only updates the tracked position.
    pub fn parse_buffer_silent(&mut self, buffer: &str) {
        self.parse_buffer(buffer, |_, _| {});
    }

    /// `parse_line(ptr, end, gline, callback)`: parses one line starting at
    /// `ptr`, invokes the callback, updates coordinates and returns the index
    /// of the next line.
    pub fn parse_line<C>(
        &mut self,
        bytes: &[u8],
        ptr: usize,
        gline: &mut GCodeLine,
        callback: &mut C,
    ) -> usize
    where
        C: FnMut(&mut GCodeReader, &GCodeLine),
    {
        let (line_end, cmd) = self.parse_line_internal(bytes, ptr, gline);
        callback(self, gline);
        self.update_coordinates(gline, bytes, cmd);
        line_end
    }

    /// `parse_line(const std::string&, callback)`.
    pub fn parse_line_str<C>(&mut self, line: &str, mut callback: C)
    where
        C: FnMut(&mut GCodeReader, &GCodeLine),
    {
        let mut gline = GCodeLine::new();
        self.parse_line(line.as_bytes(), 0, &mut gline, &mut callback);
    }

    /// Convenience: parse a single line into a `GCodeLine` (no callback).
    pub fn parse_single_line(line: &str) -> GCodeLine {
        let mut reader = GCodeReader::new();
        let mut out = GCodeLine::new();
        reader.parse_line_str(line, |_, l| out = l.clone());
        out
    }

    /// Returns false if reading the file failed.
    pub fn parse_file<C>(&mut self, file: &Path, callback: C) -> bool
    where
        C: FnMut(&mut GCodeReader, &GCodeLine),
    {
        let mut lines_ends = Vec::new();
        self.parse_file_internal(file, callback, &mut lines_ends, false)
    }

    /// Collect positions of line ends in the binary G-code to be used by the
    /// G-code viewer when memory mapping and displaying section of G-code as an
    /// overlay in the 3D scene.
    pub fn parse_file_with_line_ends<C>(
        &mut self,
        file: &Path,
        callback: C,
        lines_ends: &mut Vec<usize>,
    ) -> bool
    where
        C: FnMut(&mut GCodeReader, &GCodeLine),
    {
        lines_ends.clear();
        self.parse_file_internal(file, callback, lines_ends, true)
    }

    /// Just read the G-code file line by line, calls callback (begin, end).
    /// Returns false if reading the file failed.
    pub fn parse_file_raw<C>(&mut self, file: &Path, mut callback: C) -> bool
    where
        C: FnMut(&mut GCodeReader, &[u8]),
    {
        let Ok(data) = std::fs::read(file) else {
            return false;
        };
        self.parse_raw_bytes(&data, |reader, line| callback(reader, line), |_| {});
        true
    }

    /// `parse_file_raw_internal`: splits `data` into lines (on '\r' / '\n'),
    /// invoking `parse_line_callback` on each and `line_end_callback` with the
    /// file position after every '\n'.
    pub fn parse_raw_bytes<C, L>(&mut self, data: &[u8], mut parse_line_callback: C, mut line_end_callback: L)
    where
        C: FnMut(&mut GCodeReader, &[u8]),
        L: FnMut(usize),
    {
        self.parsing = true;
        let mut it = 0usize;
        let end = data.len();
        while it < end {
            let mut it_end = it;
            while it_end < end && !(data[it_end] == b'\r' || data[it_end] == b'\n') {
                it_end += 1;
            }
            parse_line_callback(self, &data[it..it_end]);
            if !self.parsing {
                // The callback wishes to exit.
                return;
            }
            it = it_end;
            if it < end && data[it] == b'\r' {
                it += 1;
            }
            if it < end && data[it] == b'\n' {
                line_end_callback(it + 1);
                it += 1;
            }
        }
    }

    fn parse_file_internal<C>(
        &mut self,
        file: &Path,
        mut callback: C,
        lines_ends: &mut Vec<usize>,
        collect: bool,
    ) -> bool
    where
        C: FnMut(&mut GCodeReader, &GCodeLine),
    {
        let Ok(data) = std::fs::read(file) else {
            return false;
        };
        let mut gline = GCodeLine::new();
        self.parse_raw_bytes(
            &data,
            |reader, line| {
                gline.reset();
                let mut begin_new = skip_whitespaces(line, 0);
                if at(line, begin_new).eq_ignore_ascii_case(&b'N') {
                    begin_new = skip_word(line, begin_new);
                }
                begin_new = skip_whitespaces(line, begin_new);
                reader.parse_line(line, begin_new, &mut gline, &mut callback);
            },
            |pos| {
                if collect {
                    lines_ends.push(pos);
                }
            },
        );
        true
    }

    /// To be called by the callback to stop parsing.
    pub fn quit_parsing(&mut self) {
        self.parsing = false;
    }

    pub fn x(&self) -> f32 {
        self.position[X]
    }
    pub fn y(&self) -> f32 {
        self.position[Y]
    }
    pub fn z(&self) -> f32 {
        self.position[Z]
    }
    pub fn e(&self) -> f32 {
        self.position[E]
    }
    pub fn f(&self) -> f32 {
        self.position[F]
    }
    pub fn i(&self) -> f32 {
        self.position[I]
    }
    pub fn j(&self) -> f32 {
        self.position[J]
    }
    pub fn x_mut(&mut self) -> &mut f32 {
        &mut self.position[X]
    }
    pub fn y_mut(&mut self) -> &mut f32 {
        &mut self.position[Y]
    }
    pub fn z_mut(&mut self) -> &mut f32 {
        &mut self.position[Z]
    }
    pub fn e_mut(&mut self) -> &mut f32 {
        &mut self.position[E]
    }
    pub fn f_mut(&mut self) -> &mut f32 {
        &mut self.position[F]
    }

    /// Returns (index of next line, (cmd_begin, cmd_end)).
    fn parse_line_internal(
        &mut self,
        s: &[u8],
        ptr: usize,
        gline: &mut GCodeLine,
    ) -> (usize, (usize, usize)) {
        // command and args
        let mut c = ptr;
        // Skip the whitespaces.
        let cmd_first = skip_whitespaces(s, c);
        // Skip the command.
        let cmd_second = skip_word(s, cmd_first);
        c = cmd_second;
        // Up to the end of line or comment.
        while !is_end_of_gcode_line(at(s, c)) {
            // Skip whitespaces.
            c = skip_whitespaces(s, c);
            if is_end_of_gcode_line(at(s, c)) {
                break;
            }
            // Check the name of the axis.
            let mut axis = NUM_AXES_WITH_UNKNOWN;
            match at(s, c) {
                b'X' => axis = X,
                b'Y' => axis = Y,
                b'Z' => axis = Z,
                b'F' => axis = F,
                // BBS: add I and J axis
                b'I' => axis = I,
                b'J' => axis = J,
                b'E' => axis = E,
                b'P' => axis = P,
                ch => {
                    if ch.is_ascii_uppercase() {
                        // Unknown axis, but we still want to remember that such a axis was seen.
                        axis = UNKNOWN_AXIS;
                    }
                }
            }
            if axis != NUM_AXES_WITH_UNKNOWN {
                // Try to parse the numeric value.
                c += 1;
                let (v, pend) = parse_double(s, c);
                if pend != c && is_end_of_word(at(s, pend)) {
                    // The axis value has been parsed correctly.
                    if axis != UNKNOWN_AXIS {
                        gline.axis[axis] = v as f32;
                    }
                    gline.mask |= 1u32 << axis;
                    c = pend;
                } else {
                    // Skip the rest of the word.
                    c = skip_word(s, c);
                }
            } else {
                // Skip the rest of the word.
                c = skip_word(s, c);
            }
        }

        if gline.has(E) && self.config.use_relative_e_distances {
            self.position[E] = 0.0;
        }

        // Skip the rest of the line.
        while !is_end_of_line(at(s, c)) {
            c += 1;
        }

        // Copy the raw string including the comment, without the trailing newlines.
        if c > ptr {
            gline.raw = String::from_utf8_lossy(&s[ptr..c]).into_owned();
        }

        // Skip the trailing newlines.
        if at(s, c) == b'\r' {
            c += 1;
        }
        if at(s, c) == b'\n' {
            c += 1;
        }

        if self.verbose {
            println!("{}", gline.raw);
        }

        (c, (cmd_first, cmd_second))
    }

    fn update_coordinates(&mut self, gline: &GCodeLine, s: &[u8], command: (usize, usize)) {
        let (first, second) = command;
        if at(s, first) == b'G' {
            let cmd_len = second - first;
            // BBS: add support of G2 and G3
            let c1 = at(s, first + 1);
            let c2 = at(s, first + 2);
            if (cmd_len == 2 && matches!(c1, b'0' | b'1' | b'2' | b'3'))
                || (cmd_len == 3 && c1 == b'9' && c2 == b'2')
            {
                for i in 0..NUM_AXES {
                    if gline.has(i) {
                        self.position[i] = gline.value(i);
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_axes_and_comment() {
        let l = GCodeReader::parse_single_line("G1 X10.5 Y-2 E0.123 F3000 ; hello");
        assert_eq!(l.cmd(), "G1");
        assert!(l.has_x() && l.has_y() && l.has_e() && l.has_f());
        assert!(!l.has_z());
        assert_eq!(l.x(), 10.5);
        assert_eq!(l.y(), -2.0);
        assert_eq!(l.f(), 3000.0);
        assert_eq!(l.comment(), " hello");
        assert!(l.cmd_is("G1"));
        assert!(!l.cmd_is("G10"));
        assert!(l.has_char(b'E'));
        assert_eq!(l.has_value(b'F'), Some(3000.0));
        assert_eq!(l.has_value(b'S'), None);
    }

    #[test]
    fn unknown_axis_and_bad_numbers() {
        let l = GCodeReader::parse_single_line("G92 A0 B0");
        assert!(l.has_unknown_axis());
        let l = GCodeReader::parse_single_line("M104 S220 T0");
        assert_eq!(l.has_value(b'S'), Some(220.0));
        assert!(!l.has_x());
        let l = GCodeReader::parse_single_line("G1 Xabc Y1");
        assert!(!l.has_x());
        assert!(l.has_y());
        let l = GCodeReader::parse_single_line(";TYPE:Outer wall");
        assert_eq!(l.cmd(), "");
        assert_eq!(l.raw(), ";TYPE:Outer wall");
    }

    #[test]
    fn buffer_positions_and_relative_e() {
        let mut r = GCodeReader::new();
        let cfg = GCodeReaderConfig {
            use_relative_e_distances: true,
            ..Default::default()
        };
        r.apply_config(&cfg);
        let mut seen = Vec::new();
        r.parse_buffer("G1 X1 Y2 E0.5\r\nG1 X3 E0.25\n\nG92 E0\n", |reader, line| {
            seen.push((line.raw().to_string(), line.dist_e(reader), reader.x()));
        });
        assert_eq!(seen.len(), 4);
        assert_eq!(seen[0].2, 0.0);
        assert_eq!(seen[1].2, 1.0);
        // relative E: reader position E is reset to 0 before the callback
        assert_eq!(seen[1].1, 0.25);
        assert_eq!(seen[2].0, "");
        assert_eq!(r.x(), 3.0);
        assert_eq!(r.e(), 0.0);
    }

    #[test]
    fn set_axis_rewrites_raw() {
        let mut l = GCodeReader::parse_single_line("G1 X1 E2");
        l.set(E, -0.8, 3);
        assert_eq!(l.raw(), "G1 X1 E-0.800");
        assert_eq!(l.e(), -0.8);
        l.set(F, 1800.0, 3);
        assert_eq!(l.raw(), "G1 F1800.000 X1 E-0.800");
        let mut g = GCodeLine::new();
        g.set(E, 0.8, 3);
        g.set(F, 1800.0, 3);
        assert_eq!(g.raw(), " F1800.000 E0.800");
        assert!(g.has_e() && g.has_f());
    }

    #[test]
    fn raw_bytes_line_ends() {
        let mut r = GCodeReader::new();
        let mut lines = Vec::new();
        let mut ends = Vec::new();
        r.parse_raw_bytes(
            b"a\r\nb\nc",
            |_, l| lines.push(String::from_utf8_lossy(l).into_owned()),
            |p| ends.push(p),
        );
        assert_eq!(lines, vec!["a", "b", "c"]);
        assert_eq!(ends, vec![3, 5]);
    }
}
