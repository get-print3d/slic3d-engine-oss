//! Port of `src/libslic3r/Format/objparser.hpp` and `src/libslic3r/Format/objparser.cpp`
//! (OrcaSlicer v2.3.2): the whole `ObjParser` namespace, i.e. the low-level Wavefront
//! OBJ/MTL *tokenizer*. It turns a byte stream into flat coordinate/index arrays; it does
//! not build a mesh.
//!
//! | upstream                                   | here                                           |
//! |--------------------------------------------|------------------------------------------------|
//! | `ObjVertex`, `ObjUseMtl`, `ObjObject`, `ObjGroup`, `ObjSmoothingGroup`, `ObjData` | same names, snake_cased fields |
//! | `ObjNewMtl`, `MtlData`                     | same                                           |
//! | `obj_parseline`                            | [`parse_line`]                                 |
//! | `objparse(const char*, ObjData&)`          | [`parse_file`]                                 |
//! | `objparse(std::istream&, ObjData&)`        | [`parse_stream`] / [`parse_bytes`]             |
//! | `mtl_parseline`                            | [`mtl_parse_line`]                             |
//! | `mtlparse(const char*, MtlData&)`          | [`mtl_parse_file`] / [`mtl_parse_bytes`]       |
//! | `objequal`                                 | [`obj_equal`]                                  |
//!
//! Not ported:
//! * `objbinsave` / `objbinload` — a private cache format that `fwrite`s raw `size_t`s and
//!   raw `std::vector<T>` storage; it is neither portable nor reachable from the loader.
//! * `Format/OBJ.cpp`'s `ObjInfo` colour extraction (`mtllib` colours, UVs, `map_Kd`), which
//!   only feeds the GUI's "turn OBJ colours into multi-material painting" dialog. The
//!   geometry half of `Format/OBJ.cpp` *is* ported, at the bottom of this module:
//!   [`load_obj_mesh`], [`load_obj`] and [`store_obj`].
//! * `Slic3r::CNumericLocalesSetter` / `is_decimal_separator_point()` — the Rust float
//!   scanners below are locale-independent by construction, so there is nothing to pin.
//!
//! Faithfulness notes (upstream quirks deliberately preserved; each is re-stated at the site):
//! * A trailing line that is **not** terminated by `\r` or `\n` is silently dropped: the C++
//!   chunk loop only dispatches lines it has seen a terminator for, and the leftover in the
//!   reassembly buffer is abandoned when `fread` finally returns 0.
//! * `objparse` **ignores** the result of `obj_parseline` (upstream has a `FIXME` there), so a
//!   malformed statement never fails the parse. [`parse_line`] returns the `Err` that upstream
//!   returns `false` for; [`parse_bytes`] discards it exactly like upstream does.
//! * `g` does not skip the separator after the command letter, so group names keep a leading
//!   space; `o` skips *over* the name and always stores an empty string.
//! * `vt` pushes 2 floats per statement, but negative (relative) `vt` indices in `f` are
//!   resolved against `textureCoordinates.size() / 3`.
//! * `s off` is rejected (only a decimal group id parses), despite upstream's own comment.
//!
//! Strings (`mtllib`/`usemtl`/`g` names) are raw bytes upstream (`std::string`); they are
//! converted here with `String::from_utf8_lossy`.

use std::collections::HashMap;
use std::path::Path;

// ---------------------------------------------------------------------------
// Constants (objparser.hpp `#define`s)
// ---------------------------------------------------------------------------

/// `OBJ_VERTEX_COLOR_ALPHA`: offset of the alpha channel inside one coordinate record.
pub const OBJ_VERTEX_COLOR_ALPHA: usize = 6;
/// `OBJ_VERTEX_LENGTH`: floats per vertex in [`ObjData::coordinates`]
/// (x, y, z, color_x, color_y, color_z, color_w).
pub const OBJ_VERTEX_LENGTH: usize = 7;
/// `ONE_FACE_SIZE`: `f 8/4/6 7/3/6 6/2/6 -1/-1/-1`, i.e. a face plus its `-1` delimiter.
pub const ONE_FACE_SIZE: usize = 4;

/// Upstream reassembles lines in a `char buf[65536 * 2]` and bails out once an unterminated
/// line exceeds half of it.
const MAX_LINE_LENGTH: usize = 65536;

// ---------------------------------------------------------------------------
// Errors
// ---------------------------------------------------------------------------

/// Failure of the OBJ/MTL tokenizer.
///
/// Upstream signals all of these with `BOOST_LOG_TRIVIAL(error)` plus a `false` return value.
#[derive(Debug, thiserror::Error)]
pub enum ObjParseError {
    /// `boost::nowide::fopen(path, "rt")` returned null, or the read failed.
    #[error("ObjParser: couldn't open {path} for reading: {source}")]
    Open {
        /// The path that could not be read.
        path: String,
        /// The underlying I/O error.
        #[source]
        source: std::io::Error,
    },
    /// I/O failure while reading from a stream.
    #[error("ObjParser: {0}")]
    Io(#[from] std::io::Error),
    /// `ObjParser: Excessive line length` — a line longer than 64 KiB.
    #[error("ObjParser: excessive line length (over {MAX_LINE_LENGTH} bytes)")]
    ExcessiveLineLength,
    /// A statement `obj_parseline` / `mtl_parseline` returns `false` for.
    #[error("ObjParser: malformed `{statement}` statement ({reason}): `{line}`")]
    Malformed {
        /// The command letter that introduced the statement.
        statement: char,
        /// What the C++ terminator/format check rejected.
        reason: &'static str,
        /// The offending line.
        line: String,
    },
}

/// Build a [`ObjParseError::Malformed`] for the statement introduced by `statement`.
fn malformed(statement: u8, reason: &'static str, line: &[u8]) -> ObjParseError {
    ObjParseError::Malformed {
        statement: statement as char,
        reason,
        line: String::from_utf8_lossy(line).into_owned(),
    }
}

// ---------------------------------------------------------------------------
// Data model (objparser.hpp)
// ---------------------------------------------------------------------------

/// `ObjParser::ObjVertex`: one `v[/vt][/vn]` reference of a face.
///
/// All three indices are stored **zero-based**; an absent `vt`/`vn` is `-1` (upstream reaches
/// that value by decrementing the `0` left by a missing token). A vertex with all three
/// members set to `-1` is the face delimiter inside [`ObjData::vertices`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ObjVertex {
    /// `coordIdx`.
    pub coord_idx: i32,
    /// `textureCoordIdx`.
    pub texture_coord_idx: i32,
    /// `normalIdx`.
    pub normal_idx: i32,
}

/// `ObjParser::ObjUseMtl`: a `usemtl` statement and the vertex/face span it covers.
#[derive(Clone, Debug)]
pub struct ObjUseMtl {
    /// `vertexIdxFirst`: index into [`ObjData::vertices`] where this material starts.
    pub vertex_idx_first: i32,
    /// `vertexIdxEnd`, default `-1`. Updated by every `f` and by the next `usemtl`.
    pub vertex_idx_end: i32,
    /// `face_start`. Upstream leaves this uninitialized until the `usemtl` handler sets it.
    pub face_start: i32,
    /// `face_end`, default `-1`; counted in *triangles* (a quad bumps it twice).
    pub face_end: i32,
    /// `name`: everything after `usemtl ` on the line.
    pub name: String,
}

impl Default for ObjUseMtl {
    fn default() -> Self {
        // `vertexIdxEnd{-1}` and `face_end{-1}` are the only NSDMIs upstream; `vertexIdxFirst`
        // and `face_start` are uninitialized there and always assigned before use.
        ObjUseMtl {
            vertex_idx_first: 0,
            vertex_idx_end: -1,
            face_start: 0,
            face_end: -1,
            name: String::new(),
        }
    }
}

impl PartialEq for ObjUseMtl {
    /// Mirrors upstream's `operator==`, which compares **only** `vertexIdxFirst` and `name`
    /// (it is written for `objequal`, not for structural equality).
    fn eq(&self, other: &Self) -> bool {
        self.vertex_idx_first == other.vertex_idx_first && self.name == other.name
    }
}

/// `ObjParser::ObjNewMtl`: one `newmtl` block of an `.mtl` file.
#[derive(Clone, Debug, PartialEq)]
pub struct ObjNewMtl {
    /// `name`. Upstream never fills this in — `mtl_parseline` stores the material under its
    /// map key and leaves the member default-constructed. Preserved.
    pub name: String,
    /// `Ns`: specular exponent.
    pub ns: f32,
    /// `Ni`: index of refraction.
    pub ni: f32,
    /// `d`: dissolve (opacity).
    pub d: f32,
    /// `illum`: illumination model (a float upstream, not an int).
    pub illum: f32,
    /// `Tr`: transmission, default `1.0`.
    pub tr: f32,
    /// `Tf`: transmission filter.
    pub tf: [f32; 3],
    /// `Ka`: ambient colour.
    pub ka: [f32; 3],
    /// `Kd`: diffuse colour.
    pub kd: [f32; 3],
    /// `Ks`: specular colour.
    pub ks: [f32; 3],
    /// `Ke`: emissive colour.
    pub ke: [f32; 3],
    /// `map_Kd`: diffuse texture path (a PNG by default).
    pub map_kd: String,
}

impl Default for ObjNewMtl {
    fn default() -> Self {
        // Only `Tr{1.0f}` has an NSDMI upstream; the remaining scalars/arrays are left
        // uninitialized by `std::make_shared<ObjNewMtl>()`'s value-initialization... which,
        // being value-initialization, actually zeroes them. Zero here too.
        ObjNewMtl {
            name: String::new(),
            ns: 0.0,
            ni: 0.0,
            d: 0.0,
            illum: 0.0,
            tr: 1.0,
            tf: [0.0; 3],
            ka: [0.0; 3],
            kd: [0.0; 3],
            ks: [0.0; 3],
            ke: [0.0; 3],
            map_kd: String::new(),
        }
    }
}

/// `ObjParser::ObjObject`: an `o` statement.
#[derive(Clone, Debug, Default)]
pub struct ObjObject {
    /// `vertexIdxFirst`.
    pub vertex_idx_first: i32,
    /// `name` — always empty in practice, see [`parse_line`].
    pub name: String,
}

impl PartialEq for ObjObject {
    /// Upstream `operator==`: `vertexIdxFirst` and `name`.
    fn eq(&self, other: &Self) -> bool {
        self.vertex_idx_first == other.vertex_idx_first && self.name == other.name
    }
}

/// `ObjParser::ObjGroup`: a `g` statement.
#[derive(Clone, Debug, Default)]
pub struct ObjGroup {
    /// `vertexIdxFirst`.
    pub vertex_idx_first: i32,
    /// `name`, including the leading separator, see [`parse_line`].
    pub name: String,
}

impl PartialEq for ObjGroup {
    /// Upstream `operator==`: `vertexIdxFirst` and `name`.
    fn eq(&self, other: &Self) -> bool {
        self.vertex_idx_first == other.vertex_idx_first && self.name == other.name
    }
}

/// `ObjParser::ObjSmoothingGroup`: an `s` statement.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ObjSmoothingGroup {
    /// `vertexIdxFirst`.
    pub vertex_idx_first: i32,
    /// `smoothingGroupID` (`long` upstream, narrowed to `int` on assignment).
    pub smoothing_group_id: i32,
}

/// `ObjParser::ObjData`: the whole parsed file, as flat arrays.
#[derive(Clone, Debug, Default)]
pub struct ObjData {
    /// Version of the data structure for load/store in the private binary format.
    pub version: i32,
    /// `v` records, [`OBJ_VERTEX_LENGTH`] floats each: x, y, z, color_x, color_y, color_z,
    /// color_w.
    pub coordinates: Vec<f32>,
    /// Set once any `v` carried colour components.
    pub has_vertex_color: bool,
    /// `vt` records. Upstream's comment says "u, v, w" but only **two** floats are pushed
    /// (the `w` block is commented out there).
    pub texture_coordinates: Vec<f32>,
    /// `vn` records, 3 floats each.
    pub normals: Vec<f32>,
    /// `vp` records, 3 floats each.
    pub parameters: Vec<f32>,
    /// `mtllib` file names.
    pub mtllibs: Vec<String>,
    /// `usemtl` spans.
    pub usemtls: Vec<ObjUseMtl>,
    /// `o` statements.
    pub objects: Vec<ObjObject>,
    /// `g` statements.
    pub groups: Vec<ObjGroup>,
    /// `s` statements.
    pub smoothing_groups: Vec<ObjSmoothingGroup>,
    /// List of faces, delimited by an [`ObjVertex`] with all members set to `-1`.
    pub vertices: Vec<ObjVertex>,
}

/// `ObjParser::MtlData`: the parsed `.mtl` side car.
#[derive(Clone, Debug, Default)]
pub struct MtlData {
    /// Version of the data structure for load/store in the private binary format.
    pub version: i32,
    /// `new_mtl_unmap`. Upstream stores `std::shared_ptr<ObjNewMtl>`; the values are owned
    /// here because nothing shares them.
    pub new_mtl_unmap: HashMap<String, ObjNewMtl>,
}

// ---------------------------------------------------------------------------
// C runtime scanners
// ---------------------------------------------------------------------------

/// A NUL-terminated `const char *line` walker.
///
/// [`Cursor::peek`] answers `0` past the end, so every `*line == 0` test upstream maps onto
/// "at end of line" here without bounds checks, and an embedded NUL terminates the line just
/// as it does in C.
struct Cursor<'a> {
    b: &'a [u8],
    i: usize,
}

impl<'a> Cursor<'a> {
    fn new(b: &'a [u8]) -> Self {
        Cursor { b, i: 0 }
    }

    /// `*line`
    fn peek(&self) -> u8 {
        self.b.get(self.i).copied().unwrap_or(0)
    }

    /// `*line++`
    fn bump(&mut self) -> u8 {
        let c = self.peek();
        self.i += 1;
        c
    }

    /// `EATWS()`
    fn eat_ws(&mut self) {
        while matches!(self.peek(), b' ' | b'\t') {
            self.i += 1;
        }
    }

    /// `*line == 0`
    fn at_end(&self) -> bool {
        self.peek() == 0
    }

    /// `std::string(line)`: the remainder of the line up to the (implicit) NUL.
    fn rest(&self) -> String {
        let start = self.i.min(self.b.len());
        let tail = &self.b[start..];
        let end = tail.iter().position(|&c| c == 0).unwrap_or(tail.len());
        String::from_utf8_lossy(&tail[..end]).into_owned()
    }

    /// Match a literal continuation of the command word, one `*(line++) != 'x'` at a time.
    fn expect(&mut self, word: &[u8]) -> bool {
        for &want in word {
            if self.bump() != want {
                return false;
            }
        }
        true
    }

    /// `strtod(line, &endptr)`, decimal forms only, advancing to `endptr`.
    ///
    /// Returns `0.0` and leaves the position untouched when no conversion is possible — the
    /// `endptr == line` case, which every caller detects through the terminator check that
    /// follows. Hex floats and `inf`/`nan` are not accepted (they cannot appear in an OBJ
    /// coordinate and upstream pins the C locale anyway). Out-of-range magnitudes become
    /// +/-infinity, matching `HUGE_VAL`.
    fn strtod(&mut self) -> f64 {
        let at = |k: usize| -> u8 { self.b.get(k).copied().unwrap_or(0) };
        let mut j = self.i;
        // strtod() skips leading isspace() before the number.
        while matches!(at(j), b' ' | b'\t' | b'\n' | 0x0b | 0x0c | b'\r') {
            j += 1;
        }
        let num_start = j;
        if matches!(at(j), b'+' | b'-') {
            j += 1;
        }
        let mut int_digits = 0usize;
        while at(j).is_ascii_digit() {
            j += 1;
            int_digits += 1;
        }
        let mut frac_digits = 0usize;
        if at(j) == b'.' {
            let mut m = j + 1;
            while at(m).is_ascii_digit() {
                m += 1;
                frac_digits += 1;
            }
            // "1." and ".5" both convert; a bare "." does not.
            if int_digits > 0 || frac_digits > 0 {
                j = m;
            }
        }
        if int_digits == 0 && frac_digits == 0 {
            return 0.0; // no conversion performed, endptr == line
        }
        // The exponent is only consumed when it is complete ("1e" converts as "1").
        if matches!(at(j), b'e' | b'E') {
            let mut m = j + 1;
            if matches!(at(m), b'+' | b'-') {
                m += 1;
            }
            if at(m).is_ascii_digit() {
                while at(m).is_ascii_digit() {
                    m += 1;
                }
                j = m;
            }
        }
        self.i = j;
        let text = &self.b[num_start..j];
        // ASCII by construction, and the grammar above is a subset of Rust's f64 grammar.
        std::str::from_utf8(text)
            .ok()
            .and_then(|s| s.parse::<f64>().ok())
            .unwrap_or(0.0)
    }

    /// `strtol(line, &endptr, 10)` narrowed to `int`, advancing to `endptr`.
    ///
    /// Absurd magnitudes saturate at [`i32::MIN`]/[`i32::MAX`]; upstream saturates at
    /// `LONG_MAX`/`LONG_MIN` and then narrows implementation-definedly, which no real OBJ
    /// file can reach.
    fn strtol(&mut self) -> i32 {
        let at = |k: usize| -> u8 { self.b.get(k).copied().unwrap_or(0) };
        let mut j = self.i;
        while matches!(at(j), b' ' | b'\t' | b'\n' | 0x0b | 0x0c | b'\r') {
            j += 1;
        }
        let num_start = j;
        let negative = at(j) == b'-';
        if matches!(at(j), b'+' | b'-') {
            j += 1;
        }
        let digits_start = j;
        while at(j).is_ascii_digit() {
            j += 1;
        }
        if j == digits_start {
            return 0; // no conversion performed, endptr == line
        }
        self.i = j;
        let text = std::str::from_utf8(&self.b[num_start..j]).unwrap_or("0");
        match text.parse::<i64>() {
            Ok(v) => v.clamp(i32::MIN as i64, i32::MAX as i64) as i32,
            Err(_) => {
                if negative {
                    i32::MIN
                } else {
                    i32::MAX
                }
            }
        }
    }
}

/// `*endptr` must be a separator (space/tab) — the strict form used for the leading
/// components of `v`/`vn`/`vt`.
fn is_sep(c: u8) -> bool {
    c == b' ' || c == b'\t'
}

/// `*endptr` must be a separator or the end of the line.
fn is_sep_or_end(c: u8) -> bool {
    c == b' ' || c == b'\t' || c == 0
}

// ---------------------------------------------------------------------------
// obj_parseline
// ---------------------------------------------------------------------------

/// `ObjParser::obj_parseline`: parse one already-trimmed line into `data`.
///
/// `line` must not contain its terminator. Upstream is `static`; it is public here because it
/// is the only place that reports malformed input (see [`parse_bytes`], which throws the
/// result away exactly as upstream does).
pub fn parse_line(line: &[u8], data: &mut ObjData) -> Result<(), ObjParseError> {
    let mut c = Cursor::new(line);
    // Note the order upstream: the empty check runs *before* whitespace is eaten, so a line of
    // nothing but spaces falls through to the "unknown command" branch with c1 == '\0'.
    if c.at_end() {
        return Ok(());
    }
    // Ignore whitespaces at the beginning of the line. //FIXME is this a good idea?
    c.eat_ws();

    let c1 = c.bump();
    match c1 {
        b'#' => {
            // Comment, ignore the rest of the line.
        }
        b'v' => {
            // Parse vertex geometry (position, normal, texture coordinates)
            let c2 = c.bump();
            match c2 {
                b't' => {
                    // vt - vertex texture parameter: u v [w], w == 0 (or w == 1)
                    if !is_sep(c.bump()) {
                        return Err(malformed(c1, "expected a separator after `vt`", line));
                    }
                    c.eat_ws();
                    let u = c.strtod();
                    if !is_sep(c.peek()) {
                        return Err(malformed(c1, "malformed `u`", line));
                    }
                    c.eat_ws();
                    let mut v = 0.0;
                    if !c.at_end() {
                        v = c.strtod();
                        if !is_sep_or_end(c.peek()) {
                            return Err(malformed(c1, "malformed `v`", line));
                        }
                        c.eat_ws();
                    }
                    // The `w` component is commented out upstream, so a third value is a hard
                    // error and only two floats land in `texture_coordinates`.
                    if !c.at_end() {
                        return Err(malformed(c1, "trailing data after `vt`", line));
                    }
                    data.texture_coordinates.push(u as f32);
                    data.texture_coordinates.push(v as f32);
                }
                b'n' => {
                    // vn - vertex normal: x y z
                    if !is_sep(c.bump()) {
                        return Err(malformed(c1, "expected a separator after `vn`", line));
                    }
                    c.eat_ws();
                    let x = c.strtod();
                    if !is_sep(c.peek()) {
                        return Err(malformed(c1, "malformed `x`", line));
                    }
                    c.eat_ws();
                    let y = c.strtod();
                    if !is_sep(c.peek()) {
                        return Err(malformed(c1, "malformed `y`", line));
                    }
                    c.eat_ws();
                    let z = c.strtod();
                    if !is_sep_or_end(c.peek()) {
                        return Err(malformed(c1, "malformed `z`", line));
                    }
                    c.eat_ws();
                    if !c.at_end() {
                        return Err(malformed(c1, "trailing data after `vn`", line));
                    }
                    data.normals.push(x as f32);
                    data.normals.push(y as f32);
                    data.normals.push(z as f32);
                }
                b'p' => {
                    // vp - vertex parameter
                    if !is_sep(c.bump()) {
                        return Err(malformed(c1, "expected a separator after `vp`", line));
                    }
                    c.eat_ws();
                    let u = c.strtod();
                    if !is_sep_or_end(c.peek()) {
                        return Err(malformed(c1, "malformed `u`", line));
                    }
                    c.eat_ws();
                    let v = c.strtod();
                    if !is_sep_or_end(c.peek()) {
                        return Err(malformed(c1, "malformed `v`", line));
                    }
                    c.eat_ws();
                    let mut w = 0.0;
                    if !c.at_end() {
                        w = c.strtod();
                        if !is_sep_or_end(c.peek()) {
                            return Err(malformed(c1, "malformed `w`", line));
                        }
                        c.eat_ws();
                    }
                    if !c.at_end() {
                        return Err(malformed(c1, "trailing data after `vp`", line));
                    }
                    data.parameters.push(u as f32);
                    data.parameters.push(v as f32);
                    data.parameters.push(w as f32);
                }
                _ => {
                    // v - vertex geometry. `c2` was already consumed and has to be the
                    // separator; anything else (`vx ...`) is rejected here rather than in a
                    // dedicated branch.
                    if !is_sep(c2) {
                        return Err(malformed(c1, "unknown `v` sub-command", line));
                    }
                    c.eat_ws();
                    let x = c.strtod();
                    if !is_sep(c.peek()) {
                        return Err(malformed(c1, "malformed `x`", line));
                    }
                    c.eat_ws();
                    let y = c.strtod();
                    if !is_sep(c.peek()) {
                        return Err(malformed(c1, "malformed `y`", line));
                    }
                    c.eat_ws();
                    let z = c.strtod();
                    if !is_sep_or_end(c.peek()) {
                        return Err(malformed(c1, "malformed `z`", line));
                    }
                    c.eat_ws();
                    // undefined colour
                    let (mut color_x, mut color_y, mut color_z, mut color_w) = (0.0, 0.0, 0.0, 0.0);
                    if !c.at_end() {
                        data.has_vertex_color = true;
                        color_x = c.strtod();
                        if !is_sep_or_end(c.peek()) {
                            return Err(malformed(c1, "malformed `color_x`", line));
                        }
                        c.eat_ws();
                        color_y = c.strtod();
                        if !is_sep_or_end(c.peek()) {
                            return Err(malformed(c1, "malformed `color_y`", line));
                        }
                        c.eat_ws();
                        color_z = c.strtod();
                        if !is_sep_or_end(c.peek()) {
                            return Err(malformed(c1, "malformed `color_z`", line));
                        }
                        c.eat_ws();
                        color_w = 1.0; // default define alpha = 1.0
                        if !c.at_end() {
                            color_w = c.strtod();
                            if !is_sep_or_end(c.peek()) {
                                return Err(malformed(c1, "malformed `color_w`", line));
                            }
                            c.eat_ws();
                        }
                    }
                    // The end-of-line check is commented out upstream because some obj files
                    // carry extra per-vertex data (e.g. Meshlab exports, PrusaSlicer SPE-1019);
                    // rejecting them would drop every vertex. Same here: no check.
                    data.coordinates.push(x as f32);
                    data.coordinates.push(y as f32);
                    data.coordinates.push(z as f32);
                    data.coordinates.push(color_x as f32);
                    data.coordinates.push(color_y as f32);
                    data.coordinates.push(color_z as f32);
                    data.coordinates.push(color_w as f32);
                }
            }
        }
        b'f' => {
            // face
            c.eat_ws();
            if c.at_end() {
                return Err(malformed(c1, "empty face", line));
            }
            while !c.at_end() {
                // Parse a single vertex reference. Missing components stay 0 and become -1
                // through the "else -- idx" branch below.
                let mut vertex = ObjVertex {
                    coord_idx: 0,
                    texture_coord_idx: 0,
                    normal_idx: 0,
                };
                vertex.coord_idx = c.strtol();
                // Coordinate has to be defined
                if !matches!(c.peek(), b' ' | b'\t' | b'/' | 0) {
                    return Err(malformed(c1, "malformed vertex index", line));
                }
                if c.peek() == b'/' {
                    c.bump();
                    // Texture coordinate index may be missing after a 1st slash, but then the
                    // normal index has to be present.
                    if c.peek() != b'/' {
                        vertex.texture_coord_idx = c.strtol();
                        if !matches!(c.peek(), b' ' | b'\t' | b'/' | 0) {
                            return Err(malformed(c1, "malformed texture coordinate index", line));
                        }
                    }
                    if c.peek() == b'/' {
                        // Parse normal index.
                        c.bump();
                        vertex.normal_idx = c.strtol();
                        if !is_sep_or_end(c.peek()) {
                            return Err(malformed(c1, "malformed normal index", line));
                        }
                    }
                }
                // Resolve relative (negative) references against what has been seen so far;
                // absolute references are 1-based and simply decremented.
                if vertex.coord_idx < 0 {
                    vertex.coord_idx += (data.coordinates.len() / OBJ_VERTEX_LENGTH) as i32;
                } else {
                    vertex.coord_idx -= 1;
                }
                if vertex.normal_idx < 0 {
                    vertex.normal_idx += (data.normals.len() / 3) as i32;
                } else {
                    vertex.normal_idx -= 1;
                }
                if vertex.texture_coord_idx < 0 {
                    // Upstream divides by 3 even though `vt` pushes 2 floats per statement, so
                    // negative `vt` references land 1.5x too low. Preserved verbatim.
                    vertex.texture_coord_idx += (data.texture_coordinates.len() / 3) as i32;
                } else {
                    vertex.texture_coord_idx -= 1;
                }
                data.vertices.push(vertex);
                c.eat_ws();
            }
            let vertex_count = data.vertices.len() as i32;
            // Upstream tests `usemtls.size() > 0` twice in a row; merged.
            if let Some(last) = data.usemtls.last_mut() {
                last.vertex_idx_end = vertex_count;
                // Count back to the previous face delimiter to learn this face's arity.
                let mut face_index_count = 0;
                for v in data.vertices.iter().rev() {
                    if v.coord_idx == -1 {
                        break;
                    }
                    face_index_count += 1;
                }
                let last = data.usemtls.last_mut().expect("checked non-empty");
                if face_index_count == 3 {
                    // tri
                    last.face_end += 1;
                } else if face_index_count == 4 {
                    // quad: two triangles
                    last.face_end += 2;
                }
            }
            data.vertices.push(ObjVertex {
                coord_idx: -1,
                texture_coord_idx: -1,
                normal_idx: -1,
            });
        }
        b'm' => {
            if !c.expect(b"tllib") {
                return Err(malformed(c1, "expected `mtllib`", line));
            }
            // mtllib [external .mtl file name]
            c.eat_ws();
            data.mtllibs.push(c.rest());
        }
        b'u' => {
            if !c.expect(b"semtl") {
                return Err(malformed(c1, "expected `usemtl`", line));
            }
            // usemtl [material name]
            c.eat_ws();
            let vertex_count = data.vertices.len() as i32;
            if let Some(last) = data.usemtls.last_mut() {
                last.vertex_idx_end = vertex_count;
            }
            // `face_start` continues after the previous material's last triangle; `face_end`
            // starts one below it so the first face bumps it to `face_start`.
            let face_start = match data.usemtls.last() {
                None => 0,
                Some(prev) => prev.face_end + 1,
            };
            data.usemtls.push(ObjUseMtl {
                vertex_idx_first: vertex_count,
                vertex_idx_end: -1,
                face_start,
                face_end: face_start - 1,
                name: c.rest(),
            });
        }
        b'o' => {
            // o [object name]
            c.eat_ws();
            // Upstream walks *past* the name ("// copy name to line." never happened), so the
            // stored name is always empty and a second token is a hard error.
            while !matches!(c.peek(), b' ' | b'\t' | 0) {
                c.bump();
            }
            c.eat_ws();
            if !c.at_end() {
                return Err(malformed(c1, "trailing data after the object name", line));
            }
            data.objects.push(ObjObject {
                vertex_idx_first: data.vertices.len() as i32,
                name: c.rest(),
            });
        }
        b'g' => {
            // g [group name]
            // No `EATWS()` here upstream, and the separator after `g` was never consumed, so
            // the name keeps its leading space: "g cube" stores " cube". Preserved.
            data.groups.push(ObjGroup {
                vertex_idx_first: data.vertices.len() as i32,
                name: c.rest(),
            });
        }
        b's' => {
            // s 1 / off  --  despite the comment, only a decimal id parses; `s off` fails the
            // terminator check below because strtol stops on 'o'.
            if !is_sep(c.bump()) {
                return Err(malformed(c1, "expected a separator after `s`", line));
            }
            c.eat_ws();
            let g = c.strtol();
            if !is_sep_or_end(c.peek()) {
                return Err(malformed(c1, "malformed smoothing group id", line));
            }
            c.eat_ws();
            if !c.at_end() {
                return Err(malformed(c1, "trailing data after `s`", line));
            }
            data.smoothing_groups.push(ObjSmoothingGroup {
                vertex_idx_first: data.vertices.len() as i32,
                smoothing_group_id: g,
            });
        }
        _ => {
            // BOOST_LOG_TRIVIAL(error) << "ObjParser: Unknown command: " << c1;
            // Upstream logs and still returns true, so unknown statements are not an error.
        }
    }

    Ok(())
}

// ---------------------------------------------------------------------------
// mtl_parseline
// ---------------------------------------------------------------------------

/// `ObjParser::mtl_parseline`: parse one line of a `.mtl` file.
///
/// `cur_mtl_name` is the material `newmtl` last opened; upstream keeps it in a file-static
/// `cur_mtl_name` that `mtlparse` resets on entry. Values written before any `newmtl` are
/// dropped (the map lookup misses), exactly as upstream.
pub fn mtl_parse_line(
    line: &[u8],
    cur_mtl_name: &mut String,
    data: &mut MtlData,
) -> Result<(), ObjParseError> {
    /// `Ka`/`Kd`/`Ks`/`Ke`/`Tf` share one three-float body.
    fn triple(c: &mut Cursor<'_>, stmt: u8, line: &[u8]) -> Result<[f32; 3], ObjParseError> {
        c.eat_ws();
        let x = c.strtod();
        if !is_sep(c.peek()) {
            return Err(malformed(stmt, "malformed 1st component", line));
        }
        c.eat_ws();
        let y = c.strtod();
        if !is_sep(c.peek()) {
            return Err(malformed(stmt, "malformed 2nd component", line));
        }
        c.eat_ws();
        let z = c.strtod();
        if !is_sep_or_end(c.peek()) {
            return Err(malformed(stmt, "malformed 3rd component", line));
        }
        c.eat_ws();
        Ok([x as f32, y as f32, z as f32])
    }

    let mut c = Cursor::new(line);
    if c.at_end() {
        return Ok(());
    }
    // Ignore whitespaces at the beginning of the line. // FIXME is this a good idea?
    c.eat_ws();

    let c1 = c.bump();
    match c1 {
        b'#' => {
            // Comment, ignore the rest of the line.
        }
        b'n' => {
            if !c.expect(b"ewmtl") {
                return Err(malformed(c1, "expected `newmtl`", line));
            }
            c.eat_ws();
            // Upstream constructs a local `ObjNewMtl new_mtl;` that it never uses and stores a
            // fresh default-constructed material instead, leaving `ObjNewMtl::name` empty.
            *cur_mtl_name = c.rest();
            data.new_mtl_unmap
                .insert(cur_mtl_name.clone(), ObjNewMtl::default());
        }
        b'm' => {
            if !c.expect(b"ap_Kd") {
                return Err(malformed(c1, "expected `map_Kd`", line));
            }
            c.eat_ws();
            let value = c.rest();
            if let Some(mtl) = data.new_mtl_unmap.get_mut(cur_mtl_name.as_str()) {
                mtl.map_kd = value;
            }
        }
        b'N' => {
            // Ns / Ni: upstream performs no terminator check at all here.
            let cur_char = c.bump();
            if cur_char == b's' {
                c.eat_ws();
                let ns = c.strtod();
                if let Some(mtl) = data.new_mtl_unmap.get_mut(cur_mtl_name.as_str()) {
                    mtl.ns = ns as f32;
                }
            } else if cur_char == b'i' {
                c.eat_ws();
                let ni = c.strtod();
                if let Some(mtl) = data.new_mtl_unmap.get_mut(cur_mtl_name.as_str()) {
                    mtl.ni = ni as f32;
                }
            }
        }
        b'K' => {
            let cur_char = c.bump();
            if matches!(cur_char, b'a' | b'd' | b's' | b'e') {
                let v = triple(&mut c, c1, line)?;
                if let Some(mtl) = data.new_mtl_unmap.get_mut(cur_mtl_name.as_str()) {
                    match cur_char {
                        b'a' => mtl.ka = v,
                        b'd' => mtl.kd = v,
                        b's' => mtl.ks = v,
                        _ => mtl.ke = v,
                    }
                }
            }
        }
        b'i' => {
            if !c.expect(b"llum") {
                return Err(malformed(c1, "expected `illum`", line));
            }
            c.eat_ws();
            let illum = c.strtod();
            if let Some(mtl) = data.new_mtl_unmap.get_mut(cur_mtl_name.as_str()) {
                mtl.illum = illum as f32;
            }
        }
        b'd' => {
            // Matches every statement starting with 'd' (`disp`, `decal`, ...), which then
            // stores a `d` of 0. Upstream behaviour, preserved.
            c.eat_ws();
            let d = c.strtod();
            if let Some(mtl) = data.new_mtl_unmap.get_mut(cur_mtl_name.as_str()) {
                mtl.d = d as f32;
            }
        }
        b'T' => {
            let cur_char = c.bump();
            if cur_char == b'r' {
                c.eat_ws();
                let tr = c.strtod();
                if let Some(mtl) = data.new_mtl_unmap.get_mut(cur_mtl_name.as_str()) {
                    mtl.tr = tr as f32;
                }
            } else if cur_char == b'f' {
                let v = triple(&mut c, c1, line)?;
                if let Some(mtl) = data.new_mtl_unmap.get_mut(cur_mtl_name.as_str()) {
                    mtl.tf = v;
                }
            }
        }
        _ => {
            // No `default:` label upstream: unknown commands are silently ignored (unlike the
            // OBJ side, which at least logs them).
        }
    }

    Ok(())
}

// ---------------------------------------------------------------------------
// objparse / mtlparse
// ---------------------------------------------------------------------------

/// The line splitter shared by `objparse` and `mtlparse`.
///
/// Upstream refills a `char buf[65536 * 2]` in 64 KiB chunks, NUL-terminates at every `\r` or
/// `\n`, strips leading spaces/tabs and dispatches. Two consequences are load bearing and are
/// reproduced here:
/// 1. bytes after the **last** terminator are never dispatched (the loop exits on `fread == 0`
///    with them still sitting in the reassembly buffer);
/// 2. `\r\n` yields one real line plus one empty line, which every handler ignores.
fn split_lines<F>(input: &[u8], mut dispatch: F) -> Result<(), ObjParseError>
where
    F: FnMut(&[u8]),
{
    let mut last_line = 0usize;
    for (i, &ch) in input.iter().enumerate() {
        if ch == b'\r' || ch == b'\n' {
            let mut line = &input[last_line..i];
            while let [b' ' | b'\t', rest @ ..] = line {
                line = rest;
            }
            // FIXME check the return value and exit on error?
            // Will it break parsing of some obj files?
            dispatch(line);
            last_line = i + 1;
        } else if i - last_line >= MAX_LINE_LENGTH {
            // "ObjParser: Excessive line length"
            return Err(ObjParseError::ExcessiveLineLength);
        }
    }
    // The unterminated tail is dropped, see (1) above.
    Ok(())
}

/// `ObjParser::objparse(const char *path, ObjData &data)`.
///
/// Upstream streams the file in 64 KiB chunks; the whole file is read up front here. `"rt"`
/// mode is irrelevant because both `\r` and `\n` end a line either way.
pub fn parse_file<P: AsRef<Path>>(path: P) -> Result<ObjData, ObjParseError> {
    let path = path.as_ref();
    let bytes = std::fs::read(path).map_err(|source| ObjParseError::Open {
        path: path.display().to_string(),
        source,
    })?;
    parse_bytes(&bytes)
}

/// `ObjParser::objparse(std::istream &stream, ObjData &data)`.
pub fn parse_stream<R: std::io::Read>(mut reader: R) -> Result<ObjData, ObjParseError> {
    let mut bytes = Vec::new();
    reader.read_to_end(&mut bytes)?;
    parse_bytes(&bytes)
}

/// Parse an OBJ from memory — the body shared by [`parse_file`] and [`parse_stream`].
///
/// Malformed statements are **discarded**, not reported: upstream ignores `obj_parseline`'s
/// return value on purpose (its `FIXME` asks whether checking it "will break parsing of some
/// obj files"). Call [`parse_line`] directly to see those errors.
///
/// The only failure modes are the ones upstream returns `false` for: an unreadable file (see
/// [`parse_file`]) and an excessive line length. Note that upstream's `std::istream` overload
/// omits the length check, which lets its `memmove` run past the reassembly buffer; the check
/// is applied on both paths here.
pub fn parse_bytes(input: &[u8]) -> Result<ObjData, ObjParseError> {
    let mut data = ObjData::default();
    split_lines(input, |line| {
        let _ = parse_line(line, &mut data);
    })?;
    Ok(data)
}

/// `ObjParser::mtlparse(const char *path, MtlData &data)`.
pub fn mtl_parse_file<P: AsRef<Path>>(path: P) -> Result<MtlData, ObjParseError> {
    let path = path.as_ref();
    let bytes = std::fs::read(path).map_err(|source| ObjParseError::Open {
        path: path.display().to_string(),
        source,
    })?;
    mtl_parse_bytes(&bytes)
}

/// Parse an MTL from memory. Like [`parse_bytes`], per-line errors are discarded.
pub fn mtl_parse_bytes(input: &[u8]) -> Result<MtlData, ObjParseError> {
    let mut data = MtlData::default();
    // `mtlparse` resets the file-static `cur_mtl_name` here; a local does the same job.
    let mut cur_mtl_name = String::new();
    split_lines(input, |line| {
        let _ = mtl_parse_line(line, &mut cur_mtl_name, &mut data);
    })?;
    Ok(data)
}

/// `ObjParser::objequal`.
///
/// Compares the same fields upstream does — which notably skips `version` (its own `FIXME`),
/// `has_vertex_color` and `smoothingGroups` — and uses the partial `operator==` of
/// [`ObjUseMtl`]/[`ObjObject`]/[`ObjGroup`].
pub fn obj_equal(data1: &ObjData, data2: &ObjData) -> bool {
    data1.coordinates == data2.coordinates
        && data1.texture_coordinates == data2.texture_coordinates
        && data1.normals == data2.normals
        && data1.parameters == data2.parameters
        && data1.mtllibs == data2.mtllibs
        && data1.usemtls == data2.usemtls
        && data1.objects == data2.objects
        && data1.groups == data2.groups
        && data1.vertices == data2.vertices
}

// ---------------------------------------------------------------------------
// Format/OBJ.cpp: ObjData -> TriangleMesh -> Model
// ---------------------------------------------------------------------------

/// The path separator `Format/OBJ.cpp` splits the object name on (`DIR_SEPARATOR`).
#[cfg(windows)]
const DIR_SEPARATOR: char = '\\';
#[cfg(not(windows))]
const DIR_SEPARATOR: char = '/';

/// `load_obj(const char *path, TriangleMesh *meshptr, ObjInfo&, std::string &message)`,
/// without the `ObjInfo` half.
///
/// `ObjInfo` collects per-vertex and per-face colours out of the `mtllib` side cars so the
/// GUI can offer to turn them into multi-material painting
/// (`Model::obj_import_vertex_color_deal` / `obj_import_face_color_deal`). Painting data is
/// not ported, so the MTL pass, the UV collection and the `map_Kd` bookkeeping are skipped;
/// the geometry half below is all the headless pipeline needs. [`mtl_parse_file`] is
/// available for a caller that does want the materials.
pub fn load_obj_mesh<P: AsRef<Path>>(
    path: P,
) -> Result<crate::triangle_mesh::TriangleMesh, crate::libslic3r::SlicingError> {
    use crate::libslic3r::SlicingError;
    use slic3r_admesh::{IndexedTriangleSet, Vertex};

    let path = path.as_ref();
    let data = parse_file(path).map_err(|_| SlicingError::runtime("load_obj: failed to parse"))?;

    // Count the faces and verify that all faces are triangular (or quads, which are
    // triangulated below).
    let mut num_faces = 0usize;
    let mut num_quads = 0usize;
    let mut i = 0usize;
    while i < data.vertices.len() {
        let mut j = i;
        while j < data.vertices.len() && data.vertices[j].coord_idx != -1 {
            j += 1;
        }
        let num_face_vertices = j - i;
        if num_face_vertices > 0 {
            if num_face_vertices > 4 {
                return Err(SlicingError::runtime(
                    "The file contains polygons with more than 4 vertices.",
                ));
            } else if num_face_vertices < 3 {
                // Upstream's message says "less than 2" although the test is `< 3`.
                return Err(SlicingError::runtime(
                    "The file contains polygons with less than 2 vertices.",
                ));
            }
            if num_face_vertices == 4 {
                num_quads += 1;
            }
            num_faces += 1;
            i = j;
        }
        i += 1;
    }

    // Convert the ObjData into an indexed triangle set.
    let num_vertices = data.coordinates.len() / OBJ_VERTEX_LENGTH;
    let mut vertices = Vec::with_capacity(num_vertices);
    let mut indices = Vec::with_capacity(num_faces + num_quads);
    for v in 0..num_vertices {
        let j = v * OBJ_VERTEX_LENGTH;
        vertices.push(Vertex::new(
            data.coordinates[j],
            data.coordinates[j + 1],
            data.coordinates[j + 2],
        ));
    }

    let mut face = [0i32; ONE_FACE_SIZE];
    let mut i = 0usize;
    while i < data.vertices.len() {
        if data.vertices[i].coord_idx == -1 {
            i += 1;
            continue;
        }
        let mut cnt = 0usize;
        while i < data.vertices.len() {
            let vertex = data.vertices[i];
            i += 1;
            if vertex.coord_idx == -1 {
                break;
            }
            // Upstream asserts `cnt < OBJ_VERTEX_LENGTH` here, although the arrays it
            // writes into are `ONE_FACE_SIZE` long; the face-length check above already
            // guarantees `cnt <= 4`.
            debug_assert!(cnt < OBJ_VERTEX_LENGTH);
            if vertex.coord_idx < 0 || vertex.coord_idx >= vertices.len() as i32 {
                return Err(SlicingError::runtime("The file contains invalid vertex index."));
            }
            if cnt < ONE_FACE_SIZE {
                face[cnt] = vertex.coord_idx;
            }
            cnt += 1;
        }
        if cnt > 0 {
            debug_assert!(cnt == 3 || cnt == 4);
            // Insert one or two faces (triangulating a quad).
            indices.push([face[0], face[1], face[2]]);
            if cnt == 4 {
                indices.push([face[0], face[2], face[3]]);
            }
        }
    }

    let mut mesh = crate::triangle_mesh::TriangleMesh::from_its(IndexedTriangleSet::new(indices, vertices));
    if mesh.is_empty() {
        return Err(SlicingError::runtime(
            "This OBJ file couldn't be read because it's empty.",
        ));
    }
    if mesh.volume() < 0.0 {
        mesh.flip_triangles();
    }
    Ok(mesh)
}

/// `load_obj(const char *path, Model *model, ObjInfo&, std::string &message, const char *object_name_in)`.
///
/// Adds the parsed mesh to `model` as a single object, named after `object_name_in` if given
/// and after the file name otherwise.
pub fn load_obj<P: AsRef<Path>>(
    path: P,
    model: &mut crate::model::Model,
    object_name_in: Option<&str>,
) -> Result<(), crate::libslic3r::SlicingError> {
    let path = path.as_ref();
    let mesh = load_obj_mesh(path)?;
    let path_str = path.to_string_lossy();
    let object_name = match object_name_in {
        Some(name) => name.to_string(),
        None => match path_str.rfind(DIR_SEPARATOR) {
            Some(i) => path_str[i + 1..].to_string(),
            None => path_str.to_string(),
        },
    };
    model.add_object_with_mesh(&object_name, &path_str, mesh);
    Ok(())
}

/// `store_obj(const char *path, TriangleMesh *mesh)`.
///
/// Upstream returns `true` even when the write failed (its own `FIXME`); the error is
/// reported here.
pub fn store_obj<P: AsRef<Path>>(
    path: P,
    mesh: &crate::triangle_mesh::TriangleMesh,
) -> Result<(), crate::libslic3r::SlicingError> {
    mesh.write_obj_file(path)
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    /// Exercises `mtllib`, `v` (with and without vertex colours), `vt`, `vn`, `g`, `o`,
    /// `usemtl`, `s`, and the `f a b c`, `f a/b/c`, `f a//c` and negative-index forms.
    const QUAD: &str = concat!(
        "# a comment\n",
        "mtllib cube.mtl\n",
        "v 0 0 0\n",
        "v 1 0 0\n",
        "v 1 1 0\n",
        "v 0 1 0 0.5 0.25 0.125\n",
        "vt 0 0\n",
        "vt 1 0\n",
        "vn 0 0 1\n",
        "vp 1 2\n",
        "g mygroup\n",
        "o myobject\n",
        "usemtl red\n",
        "s 1\n",
        "f 1 2 3\n",
        "f 1/1/1 2/2/1 3//1\n",
        "f -4 -3 -2\n",
    );

    fn parse(s: &str) -> ObjData {
        parse_bytes(s.as_bytes()).expect("parses")
    }

    #[test]
    fn vertices_and_colors() {
        let d = parse(QUAD);
        assert_eq!(d.coordinates.len(), 4 * OBJ_VERTEX_LENGTH);
        // Plain `v x y z` leaves the colour zeroed, alpha included.
        assert_eq!(&d.coordinates[0..7], &[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        // A coloured `v` defaults alpha to 1.0 when only rgb is given.
        assert_eq!(&d.coordinates[21..28], &[0.0, 1.0, 0.0, 0.5, 0.25, 0.125, 1.0]);
        assert!(d.has_vertex_color);
        // `vt` stores two floats, not three (the `w` block is commented out upstream).
        assert_eq!(d.texture_coordinates, vec![0.0, 0.0, 1.0, 0.0]);
        assert_eq!(d.normals, vec![0.0, 0.0, 1.0]);
        // `vp` always stores three, defaulting the missing `w`.
        assert_eq!(d.parameters, vec![1.0, 2.0, 0.0]);
        assert_eq!(d.mtllibs, vec!["cube.mtl".to_string()]);
    }

    #[test]
    fn groups_objects_and_smoothing() {
        let d = parse(QUAD);
        assert_eq!(d.groups.len(), 1);
        // Quirk: `g` never eats the separator, so the name keeps its leading space.
        assert_eq!(d.groups[0].name, " mygroup");
        assert_eq!(d.groups[0].vertex_idx_first, 0);
        assert_eq!(d.objects.len(), 1);
        // Quirk: `o` walks past the name and stores an empty string.
        assert_eq!(d.objects[0].name, "");
        assert_eq!(d.objects[0].vertex_idx_first, 0);
        assert_eq!(
            d.smoothing_groups,
            vec![ObjSmoothingGroup {
                vertex_idx_first: 0,
                smoothing_group_id: 1
            }]
        );
    }

    #[test]
    fn faces_positive_slash_forms_and_delimiters() {
        let d = parse(QUAD);
        // 3 faces x (3 vertices + 1 delimiter).
        assert_eq!(d.vertices.len(), 12);
        let delim = ObjVertex {
            coord_idx: -1,
            texture_coord_idx: -1,
            normal_idx: -1,
        };
        assert_eq!(d.vertices[3], delim);
        assert_eq!(d.vertices[7], delim);
        assert_eq!(d.vertices[11], delim);

        // `f 1 2 3`: 1-based, and the absent vt/vn become -1.
        assert_eq!(
            d.vertices[0],
            ObjVertex {
                coord_idx: 0,
                texture_coord_idx: -1,
                normal_idx: -1
            }
        );
        assert_eq!(
            d.vertices[2],
            ObjVertex {
                coord_idx: 2,
                texture_coord_idx: -1,
                normal_idx: -1
            }
        );

        // `f a/b/c`
        assert_eq!(
            d.vertices[4],
            ObjVertex {
                coord_idx: 0,
                texture_coord_idx: 0,
                normal_idx: 0
            }
        );
        assert_eq!(
            d.vertices[5],
            ObjVertex {
                coord_idx: 1,
                texture_coord_idx: 1,
                normal_idx: 0
            }
        );
        // `f a//c`: the texture index stays absent.
        assert_eq!(
            d.vertices[6],
            ObjVertex {
                coord_idx: 2,
                texture_coord_idx: -1,
                normal_idx: 0
            }
        );
    }

    #[test]
    fn negative_relative_indices() {
        let d = parse(QUAD);
        // `f -4 -3 -2` with 4 vertices seen so far resolves to 0, 1, 2.
        assert_eq!(d.vertices[8].coord_idx, 0);
        assert_eq!(d.vertices[9].coord_idx, 1);
        assert_eq!(d.vertices[10].coord_idx, 2);
    }

    #[test]
    fn negative_texture_index_uses_the_upstream_divisor() {
        // 3 `vt` statements push 6 floats; upstream divides by 3, so `-1` resolves to 6/3-1 = 1
        // instead of the correct 3-1 = 2. Locking in the quirk.
        let d = parse("vt 0 0\nvt 1 0\nvt 1 1\nv 0 0 0\nf 1/-1\n");
        assert_eq!(d.vertices[0].texture_coord_idx, 1);
    }

    #[test]
    fn usemtl_spans() {
        let d = parse(QUAD);
        assert_eq!(d.usemtls.len(), 1);
        let m = &d.usemtls[0];
        assert_eq!(m.name, "red");
        assert_eq!(m.vertex_idx_first, 0);
        // Set before the last face's delimiter is pushed.
        assert_eq!(m.vertex_idx_end, 11);
        assert_eq!(m.face_start, 0);
        // Three triangles: face_end walks -1 -> 2.
        assert_eq!(m.face_end, 2);
    }

    #[test]
    fn usemtl_face_ranges_chain_and_quads_count_twice() {
        let d = parse(concat!(
            "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\n",
            "usemtl a\n",
            "f 1 2 3\n",
            "usemtl b\n",
            "f 1 2 3 4\n",
        ));
        assert_eq!(d.usemtls.len(), 2);
        assert_eq!((d.usemtls[0].face_start, d.usemtls[0].face_end), (0, 0));
        // A quad counts as two triangles.
        assert_eq!((d.usemtls[1].face_start, d.usemtls[1].face_end), (1, 2));
    }

    #[test]
    fn unknown_commands_are_ignored() {
        // Upstream logs "Unknown command" and returns true.
        let d = parse("l 1 2\nv 0 0 0\n");
        assert_eq!(d.coordinates.len(), OBJ_VERTEX_LENGTH);
    }

    #[test]
    fn malformed_lines_are_reported_by_parse_line() {
        let mut d = ObjData::default();
        // `v` needs three components; `y` here is terminated by end-of-line, not a separator.
        assert!(parse_line(b"v 1 2", &mut d).is_err());
        // `s off` does not parse, despite upstream's "s 1 / off" comment.
        assert!(parse_line(b"s off", &mut d).is_err());
        // A truncated command word.
        assert!(parse_line(b"mtlli foo.mtl", &mut d).is_err());
        // An empty face.
        assert!(parse_line(b"f ", &mut d).is_err());
        // Garbage where a vertex index belongs.
        assert!(parse_line(b"f 1 x 3", &mut d).is_err());
        // `o` rejects a second token.
        assert!(parse_line(b"o name extra", &mut d).is_err());
        // No statement that failed before its first push stored anything.
        assert!(d.coordinates.is_empty() && d.objects.is_empty());
        // `f` is the exception: upstream pushes each vertex as it parses the line and only
        // then returns false on a later malformed index (objparser.cpp pushes inside the
        // while loop, with the error returns above it), so a partly-parsed face leaves its
        // earlier indices behind. `f 1 x 3` therefore stores the vertex for index 1.
        assert_eq!(d.vertices.len(), 1);
        assert_eq!(d.vertices[0].coord_idx, 0);
    }

    #[test]
    fn parse_bytes_swallows_malformed_lines() {
        // Upstream ignores obj_parseline()'s return value (its FIXME), so a bad line only
        // loses itself.
        let d = parse_bytes(b"v 1 2\nv 0 0 0\n").expect("never fails on a bad statement");
        assert_eq!(d.coordinates.len(), OBJ_VERTEX_LENGTH);
    }

    #[test]
    fn unterminated_last_line_is_dropped() {
        // Quirk: the chunk loop never dispatches the tail left in its reassembly buffer.
        let d = parse_bytes(b"v 0 0 0\nv 1 1 1").expect("parses");
        assert_eq!(d.coordinates.len(), OBJ_VERTEX_LENGTH);
    }

    #[test]
    fn crlf_and_leading_whitespace() {
        let d = parse_bytes(b"\t  v 0 0 0\r\n   \r\nv 1 1 1\r\n").expect("parses");
        assert_eq!(d.coordinates.len(), 2 * OBJ_VERTEX_LENGTH);
    }

    #[test]
    fn excessive_line_length() {
        let mut input = vec![b'#'; MAX_LINE_LENGTH + 8];
        input.push(b'\n');
        assert!(matches!(
            parse_bytes(&input),
            Err(ObjParseError::ExcessiveLineLength)
        ));
    }

    #[test]
    fn scientific_and_signed_floats() {
        let d = parse("v -1.5e1 +.5 2.\n");
        assert_eq!(&d.coordinates[0..3], &[-15.0, 0.5, 2.0]);
    }

    #[test]
    fn obj_equal_compares_upstream_fields() {
        let a = parse(QUAD);
        let mut b = parse(QUAD);
        assert!(obj_equal(&a, &b));
        // `smoothingGroups` is not part of objequal().
        b.smoothing_groups.clear();
        assert!(obj_equal(&a, &b));
        b.normals.push(1.0);
        assert!(!obj_equal(&a, &b));
    }

    #[test]
    fn mtl_basics() {
        let d = mtl_parse_bytes(
            concat!(
                "# comment\n",
                "newmtl red\n",
                "Ns 250\n",
                "Ni 1.45\n",
                "d 1\n",
                "Tr 0.25\n",
                "Tf 1 1 1\n",
                "illum 2\n",
                "Ka 0.1 0.2 0.3\n",
                "Kd 0.8 0 0\n",
                "Ks 0.5 0.5 0.5\n",
                "Ke 0 0 0\n",
                "map_Kd red.png\n",
                "newmtl blue\n",
                "Kd 0 0 1\n",
            )
            .as_bytes(),
        )
        .expect("parses");
        assert_eq!(d.new_mtl_unmap.len(), 2);
        let red = &d.new_mtl_unmap["red"];
        assert_eq!(red.ns, 250.0);
        assert_eq!(red.ni, 1.45);
        assert_eq!(red.d, 1.0);
        assert_eq!(red.tr, 0.25);
        assert_eq!(red.tf, [1.0, 1.0, 1.0]);
        assert_eq!(red.illum, 2.0);
        assert_eq!(red.ka, [0.1, 0.2, 0.3]);
        assert_eq!(red.kd, [0.8, 0.0, 0.0]);
        assert_eq!(red.ks, [0.5, 0.5, 0.5]);
        assert_eq!(red.map_kd, "red.png");
        // Quirk: `newmtl` never fills ObjNewMtl::name in.
        assert_eq!(red.name, "");
        assert_eq!(d.new_mtl_unmap["blue"].kd, [0.0, 0.0, 1.0]);
        // Quirk: Tr defaults to 1.0, everything else to 0.
        assert_eq!(d.new_mtl_unmap["blue"].tr, 1.0);
    }

    #[test]
    fn mtl_values_before_newmtl_are_dropped() {
        let d = mtl_parse_bytes(b"Kd 1 1 1\nnewmtl a\n").expect("parses");
        assert_eq!(d.new_mtl_unmap.len(), 1);
        assert_eq!(d.new_mtl_unmap["a"].kd, [0.0, 0.0, 0.0]);
    }

    #[test]
    fn mtl_malformed_line_is_reported() {
        let mut name = String::new();
        let mut d = MtlData::default();
        assert!(mtl_parse_line(b"newmtl a", &mut name, &mut d).is_ok());
        // A `Kd` with two components fails the 3rd-component terminator check.
        assert!(mtl_parse_line(b"Kd 1 1", &mut name, &mut d).is_err());
        assert!(mtl_parse_line(b"illu 2", &mut name, &mut d).is_err());
    }
}
