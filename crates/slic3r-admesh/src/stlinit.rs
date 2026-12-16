//! Port of deps_src/admesh/stlinit.cpp (OrcaSlicer v2.3.2): `stl_open`,
//! `stl_open_count_facets`, `stl_read`, `stl_allocate`, `stl_reallocate`, `stl_facet_stats`.
//!
//! Upstream reads through a `FILE*`. Here the whole file is read into memory and parsed from
//! a byte slice, which also gives [`StlFile::from_bytes`] for free. The binary/ASCII
//! heuristics, the ASCII line counting (including the `fgets(linebuf, 100)` chunking) and
//! the `fscanf`-driven facet parser are reproduced instruction by instruction; see the
//! comments on [`Scanner`] for the `scanf` semantics that matter.
//!
//! The ASCII path is reopened in text mode upstream (`freopen(file, "r")`); on Windows that
//! turns `CRLF` into `LF`, and this port does the same conversion on every host so that the
//! header and the line counts are platform independent.

use std::path::Path;

use crate::stl::*;
use crate::AdmeshError;

/// `LOAD_STL_UNIT_NUM`: the progress callback fires this many times per file (+1).
pub const LOAD_STL_UNIT_NUM: u32 = 5;

/// `ImportstlProgressFn` minus the MakerWorld fields: called with
/// `(facets read so far, total facets)`; return `true` to cancel the import.
pub type ProgressFn<'a> = &'a mut dyn FnMut(u32, u32) -> bool;

/// What `stl_open_count_facets` hands to `stl_read`: the raw bytes for a binary file, or
/// the text-mode converted bytes for an ASCII file.
enum Source<'a> {
    Binary(&'a [u8]),
    Ascii(Vec<u8>),
}

impl StlFile {
    /// `stl_open(stl, file)` with the default 80-byte header.
    pub fn open(path: impl AsRef<Path>) -> Result<StlFile, AdmeshError> {
        Self::open_with(path, None, LABEL_SIZE)
    }

    /// `stl_open(stl, file, stlFn, custom_header_length)`.
    pub fn open_with(
        path: impl AsRef<Path>,
        progress: Option<ProgressFn<'_>>,
        custom_header_length: usize,
    ) -> Result<StlFile, AdmeshError> {
        let path = path.as_ref();
        let bytes = std::fs::read(path).map_err(|_| AdmeshError::Open(path.display().to_string()))?;
        Self::from_bytes_with(
            &bytes,
            &path.display().to_string(),
            progress,
            custom_header_length,
        )
    }

    /// Parse an STL (binary or ASCII, auto-detected) from memory.
    pub fn from_bytes(bytes: &[u8]) -> Result<StlFile, AdmeshError> {
        Self::from_bytes_with(bytes, "<memory>", None, LABEL_SIZE)
    }

    /// Parse an STL from memory; `name` is only used in error messages.
    pub fn from_bytes_with(
        bytes: &[u8],
        name: &str,
        progress: Option<ProgressFn<'_>>,
        custom_header_length: usize,
    ) -> Result<StlFile, AdmeshError> {
        let custom_header_length = custom_header_length.max(LABEL_SIZE);
        let mut stl = StlFile::new(); // stl->clear()
        stl.stats.reset_header(custom_header_length);
        let source = stl.open_count_facets(bytes, name, custom_header_length)?;
        stl.allocate();
        stl.read(&source, 0, true, progress, custom_header_length)?;
        Ok(stl)
    }

    /// `stl_open_count_facets`: detect the file type, validate the size of a binary file,
    /// count the facets of an ASCII file, read the header.
    fn open_count_facets<'a>(
        &mut self,
        bytes: &'a [u8],
        name: &str,
        custom_header_length: usize,
    ) -> Result<Source<'a>, AdmeshError> {
        let file_size = bytes.len();
        let header_size = custom_header_length + NUM_FACET_SIZE;
        // fseek(fp, header_size, SEEK_SET); fread(chtest, 128, 1, fp) -- a short read is
        // reported as "empty file".
        if file_size < header_size + 128 {
            return Err(AdmeshError::Empty(name.to_string()));
        }
        let chtest = &bytes[header_size..header_size + 128];
        self.stats.type_ = StlType::Ascii;
        if chtest.iter().any(|&c| c > 127) {
            self.stats.type_ = StlType::Binary;
        }

        let num_facets: u32;
        let source;
        if self.stats.type_ == StlType::Binary {
            // Test if the STL file has the right size.
            if (file_size - header_size) % SIZEOF_STL_FACET != 0 || file_size < STL_MIN_FILE_SIZE {
                return Err(AdmeshError::WrongSize(name.to_string()));
            }
            num_facets = ((file_size - header_size) / SIZEOF_STL_FACET) as u32;
            // Read the header (the terminating NUL is already there from reset_header()).
            self.stats.header[..custom_header_length].copy_from_slice(&bytes[..custom_header_length]);
            // Read the int following the header. This should contain # of facets.
            let h = &bytes[custom_header_length..header_size];
            let _header_num_facets = u32::from_le_bytes([h[0], h[1], h[2], h[3]]);
            // Upstream only logs "File size doesn't match number of facets in the header"
            // when `num_facets != header_num_facets`; the file size wins.
            source = Source::Binary(bytes);
        } else {
            // Reopen the file in text mode (for getting correct newlines on Windows).
            let text = text_mode(bytes);
            // Find the number of facets: emulate `fgets(linebuf, 100, fp)`, which returns a
            // long line in chunks of at most 99 bytes.
            let mut num_lines: u32 = 1;
            for line in split_lines_inclusive(&text) {
                for chunk in line.chunks(99) {
                    // Don't count short lines.
                    if c_strlen(chunk) <= 4 {
                        continue;
                    }
                    // Skip solid/endsolid lines as broken STL file generators may put several of them.
                    if chunk.starts_with(b"solid") || chunk.starts_with(b"endsolid") {
                        continue;
                    }
                    num_lines += 1;
                }
            }
            // Get the header: characters up to (not including) the first '\n'.
            let mut i = 0;
            while i < custom_header_length {
                let c = text.get(i).copied().unwrap_or(0xFF); // getc() == EOF != '\n'
                self.stats.header[i] = c;
                if c == b'\n' {
                    break;
                }
                i += 1;
            }
            self.stats.header[i] = 0; // Lose the '\n'
            self.stats.header[custom_header_length] = 0;
            num_facets = num_lines / ASCII_LINES_PER_FACET as u32;
            source = Source::Ascii(text);
        }
        self.stats.number_of_facets += num_facets;
        self.stats.original_num_facets = self.stats.number_of_facets as i32;
        Ok(source)
    }

    /// `stl_read(stl, fp, first_facet, first, stlFn, custom_header_length)`: reads facets
    /// `first_facet..number_of_facets` from `source` into `facet_start`, updating the
    /// bounding box statistics.
    fn read(
        &mut self,
        source: &Source<'_>,
        first_facet: u32,
        mut first: bool,
        mut progress: Option<ProgressFn<'_>>,
        custom_header_length: usize,
    ) -> Result<(), AdmeshError> {
        let mut scanner = match source {
            Source::Binary(bytes) => Scanner::new(bytes, custom_header_length + NUM_FACET_SIZE),
            // rewind(fp); the MakerWorld "MW" marker scan of the solid line is not ported.
            Source::Ascii(text) => Scanner::new(text, 0),
        };
        let facets_num = self.stats.number_of_facets;
        let unit = facets_num / LOAD_STL_UNIT_NUM + 1;
        for i in first_facet..facets_num {
            if i % unit == 0 {
                if let Some(cb) = progress.as_mut() {
                    if cb(i, facets_num) {
                        return Err(AdmeshError::Cancelled);
                    }
                }
            }
            let facet = match source {
                Source::Binary(_) => {
                    // Read a single facet from a binary .STL file. Little-endian on disk.
                    match scanner.take(SIZEOF_STL_FACET) {
                        Some(rec) => Facet::from_le_bytes(rec),
                        None => return Err(AdmeshError::ShortRead(i)),
                    }
                }
                Source::Ascii(_) => scanner.read_ascii_facet().ok_or(AdmeshError::Syntax(i))?,
            };
            // Write the facet into memory if none of facet vertices is NAN.
            if facet.vertex.iter().any(|v| v.is_nan_any()) {
                // Upstream leaves facet_start[i] untouched (a zero facet from stl_allocate).
                continue;
            }
            self.facet_start[i as usize] = facet;
            self.facet_stats(&facet, &mut first);
        }
        self.stats.size = self.stats.max - self.stats.min;
        self.stats.bounding_diameter = self.stats.size.norm();
        Ok(())
    }

    /// `stl_allocate`: size `facet_start` / `neighbors_start` to `stats.number_of_facets`,
    /// filled with zero facets and reset neighbors.
    pub fn allocate(&mut self) {
        let n = self.stats.number_of_facets as usize;
        self.facet_start.clear();
        self.facet_start.resize(n, Facet::default());
        self.neighbors_start.clear();
        self.neighbors_start.resize(n, Neighbors::default());
    }

    /// `stl_reallocate`: resize both arrays to `stats.number_of_facets`.
    pub fn reallocate(&mut self) {
        let n = self.stats.number_of_facets as usize;
        self.facet_start.resize(n, Facet::default());
        self.neighbors_start.resize(n, Neighbors::default());
    }

    /// `stl_facet_stats`: fold one facet into the min/max bounding box; the first call also
    /// seeds `shortest_edge` with the max-norm length of the facet's first edge.
    pub fn facet_stats(&mut self, facet: &Facet, first: &mut bool) {
        if *first {
            // Initialize the max and min values the first time through
            self.stats.min = facet.vertex[0];
            self.stats.max = facet.vertex[0];
            let diff = (facet.vertex[1] - facet.vertex[0]).cwise_abs();
            self.stats.shortest_edge = diff.max_coeff_admesh();
            *first = false;
        }
        // Now find the max and min values.
        for v in &facet.vertex {
            self.stats.min = self.stats.min.cwise_min(*v);
            self.stats.max = self.stats.max.cwise_max(*v);
        }
    }
}

/// Text-mode read (`fopen(file, "r")` on Windows): `\r\n` becomes `\n`.
fn text_mode(bytes: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'\r' && i + 1 < bytes.len() && bytes[i + 1] == b'\n' {
            i += 1;
            continue;
        }
        out.push(bytes[i]);
        i += 1;
    }
    out
}

/// Split into lines that keep their trailing `\n` (what `fgets` returns).
fn split_lines_inclusive(text: &[u8]) -> impl Iterator<Item = &[u8]> {
    let mut rest = text;
    std::iter::from_fn(move || {
        if rest.is_empty() {
            return None;
        }
        let end = rest
            .iter()
            .position(|&c| c == b'\n')
            .map(|p| p + 1)
            .unwrap_or(rest.len());
        let (line, tail) = rest.split_at(end);
        rest = tail;
        Some(line)
    })
}

/// `strlen` on a buffer that may contain embedded NULs.
fn c_strlen(b: &[u8]) -> usize {
    b.iter().position(|&c| c == 0).unwrap_or(b.len())
}

/// C `isspace` in the "C" locale.
#[inline]
pub(crate) fn c_isspace(c: u8) -> bool {
    c == b' ' || (b'\t'..=b'\r').contains(&c)
}

/// Length of the longest prefix of `b` that `strtod` / `scanf("%f")` would accept:
/// optional sign, then `inf` / `infinity` / `nan` (case-insensitive) or a decimal mantissa
/// with at least one digit and an optional exponent. Hexadecimal floats are not supported.
/// Returns `None` when no conversion is possible. Leading whitespace is **not** skipped.
pub fn float_prefix(b: &[u8]) -> Option<usize> {
    let mut i = 0;
    if i < b.len() && (b[i] == b'+' || b[i] == b'-') {
        i += 1;
    }
    let starts_ci = |at: usize, word: &[u8]| {
        b.len() >= at + word.len()
            && b[at..at + word.len()]
                .iter()
                .zip(word)
                .all(|(x, y)| x.eq_ignore_ascii_case(y))
    };
    if starts_ci(i, b"infinity") {
        return Some(i + 8);
    }
    if starts_ci(i, b"inf") {
        return Some(i + 3);
    }
    if starts_ci(i, b"nan") {
        i += 3;
        // Optional "(n-char-sequence)".
        if i < b.len() && b[i] == b'(' {
            if let Some(close) = b[i + 1..]
                .iter()
                .position(|&c| !(c.is_ascii_alphanumeric() || c == b'_'))
            {
                if b[i + 1 + close] == b')' {
                    i += close + 2;
                }
            }
        }
        return Some(i);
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
    if i < b.len() && (b[i] == b'e' || b[i] == b'E') {
        let mut j = i + 1;
        if j < b.len() && (b[j] == b'+' || b[j] == b'-') {
            j += 1;
        }
        let exp_start = j;
        while j < b.len() && b[j].is_ascii_digit() {
            j += 1;
        }
        if j > exp_start {
            i = j;
        }
    }
    Some(i)
}

/// Parse the float prefix of `b` as `f32` (`scanf("%f")` / `strtof` rounding).
pub fn parse_f32_prefix(b: &[u8]) -> Option<(f32, usize)> {
    let n = float_prefix(b)?;
    let s = std::str::from_utf8(&b[..n]).ok()?;
    // Rust's parser rejects a bare "nan(...)" payload; strip it.
    let s = s.split('(').next().unwrap_or(s);
    s.parse::<f32>().ok().map(|v| (v, n))
}

/// Parse the float prefix of `b` as `f64` (`strtod` rounding).
pub fn parse_f64_prefix(b: &[u8]) -> Option<(f64, usize)> {
    let n = float_prefix(b)?;
    let s = std::str::from_utf8(&b[..n]).ok()?;
    let s = s.split('(').next().unwrap_or(s);
    s.parse::<f64>().ok().map(|v| (v, n))
}

/// A cursor over the file bytes with `fscanf` / `fgets` semantics:
///
/// * a whitespace character in a format skips any amount of input whitespace (including none);
/// * a literal character consumes one input byte if it matches and otherwise **stops the
///   whole directive, keeping what was consumed so far** (this is why upstream can probe
///   for `" endsolid"` / `" solid"` at the start of each facet without harm);
/// * `%31s` skips whitespace and reads at most 31 non-whitespace bytes, leaving the rest;
/// * `%f` skips whitespace and reads the longest valid float prefix.
pub struct Scanner<'a> {
    b: &'a [u8],
    pos: usize,
}

impl<'a> Scanner<'a> {
    pub fn new(b: &'a [u8], pos: usize) -> Self {
        Scanner { b, pos }
    }

    /// `fread(buf, 1, n)`: exactly `n` bytes or `None`.
    fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        if self.pos + n > self.b.len() {
            return None;
        }
        let s = &self.b[self.pos..self.pos + n];
        self.pos += n;
        Some(s)
    }

    fn skip_ws(&mut self) {
        while self.pos < self.b.len() && c_isspace(self.b[self.pos]) {
            self.pos += 1;
        }
    }

    /// Match a `fscanf` format made of whitespace and literal characters.
    fn literal(&mut self, fmt: &[u8]) -> bool {
        for &c in fmt {
            if c_isspace(c) {
                self.skip_ws();
            } else if self.pos < self.b.len() && self.b[self.pos] == c {
                self.pos += 1;
            } else {
                return false;
            }
        }
        true
    }

    /// `%*[^\n]`: consume up to (not including) the next `\n`.
    fn skip_to_eol(&mut self) {
        while self.pos < self.b.len() && self.b[self.pos] != b'\n' {
            self.pos += 1;
        }
    }

    /// `%31s`.
    fn token(&mut self, max: usize) -> Option<&'a [u8]> {
        self.skip_ws();
        if self.pos >= self.b.len() {
            return None;
        }
        let start = self.pos;
        while self.pos < self.b.len() && self.pos - start < max && !c_isspace(self.b[self.pos]) {
            self.pos += 1;
        }
        Some(&self.b[start..self.pos])
    }

    /// `%f`.
    fn float(&mut self) -> Option<f32> {
        self.skip_ws();
        let (v, n) = parse_f32_prefix(&self.b[self.pos..])?;
        self.pos += n;
        Some(v)
    }

    /// `fgets(buf, 2047, fp)`: up to 2046 bytes, stopping after a `\n`.
    fn fgets(&mut self, max: usize) -> &'a [u8] {
        let start = self.pos;
        while self.pos < self.b.len() && self.pos - start < max - 1 {
            let c = self.b[self.pos];
            self.pos += 1;
            if c == b'\n' {
                break;
            }
        }
        &self.b[start..self.pos]
    }

    /// One facet of an ASCII STL, exactly as the `fscanf` sequence in `stl_read`.
    fn read_ascii_facet(&mut self) -> Option<Facet> {
        // skip solid/endsolid (in this order, otherwise it won't work when they are paired in
        // the middle of a file)
        if self.literal(b" endsolid") {
            self.skip_to_eol();
            self.skip_ws();
        }
        // name might contain spaces so %*s doesn't work and it also can be empty (just "solid")
        if self.literal(b" solid") {
            self.skip_to_eol();
            self.skip_ws();
        }
        let mut facet = Facet::default();
        let mut normal_buf: [&[u8]; 3] = [&[], &[], &[]];
        let mut res_normal = 0;
        if self.literal(b" facet normal") {
            for slot in normal_buf.iter_mut() {
                match self.token(31) {
                    Some(t) => {
                        *slot = t;
                        res_normal += 1;
                    }
                    None => break,
                }
            }
        }
        let res_outer_loop = self.literal(b" outer loop");
        let mut res_vertex = [0; 3];
        for (k, res) in res_vertex.iter_mut().enumerate() {
            if self.literal(b" vertex") {
                for c in 0..3 {
                    match self.float() {
                        Some(v) => {
                            facet.vertex[k][c] = v;
                            *res += 1;
                        }
                        None => break,
                    }
                }
            }
        }
        // Trailing whitespace is there to eat all whitespaces and empty lines up to the next non-whitespace.
        self.skip_ws();
        // Some G-code generators tend to produce text after "endloop" and "endfacet". Just ignore it.
        let tag_ok = |buf: &[u8], tag: &[u8]| {
            buf.starts_with(tag) && matches!(buf.get(tag.len()), Some(b'\r' | b'\n' | b' ' | b'\t'))
        };
        let buf = self.fgets(2047);
        let endloop_ok = tag_ok(buf, b"endloop");
        // Skip the trailing whitespaces and empty lines.
        self.skip_ws();
        let buf = self.fgets(2047);
        let endfacet_ok = tag_ok(buf, b"endfacet");
        if res_normal != 3 || !res_outer_loop || res_vertex != [3, 3, 3] || !endloop_ok || !endfacet_ok {
            return None;
        }
        // The facet normal has been parsed as a single string as to workaround for not a numbers
        // in the normal definition.
        let mut n = Normal::zero();
        let mut ok = true;
        for c in 0..3 {
            match parse_f32_prefix(normal_buf[c]) {
                Some((v, _)) => n[c] = v,
                None => {
                    ok = false;
                    break;
                }
            }
        }
        // Normal was mangled. Maybe denormals or "not a number" were stored? Just reset the normal
        // and silently ignore it.
        facet.normal = if ok { n } else { Normal::zero() };
        Some(facet)
    }
}
