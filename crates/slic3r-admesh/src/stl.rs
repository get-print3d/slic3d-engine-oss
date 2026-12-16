//! Port of deps_src/admesh/stl.h (OrcaSlicer v2.3.2): the admesh data model
//! (`stl_vertex`, `stl_normal`, `stl_facet`, `stl_neighbors`, `stl_stats`, `stl_file`,
//! `indexed_triangle_set`, `FaceProperty`) and the inline helpers declared in the header
//! (`stl_calculate_normal`, `stl_normalize_vector`, `stl_transform`, `its_translate`,
//! `its_transform`).
//!
//! This crate is a leaf crate: it must not depend on `slic3r-core`. The vector types here
//! are therefore standalone `#[repr(C)]` structs with the same field layout as the
//! `Eigen::Matrix<float, 3, 1, DontAlign>` typedefs upstream; `slic3r-core` adds its own
//! `From` impls to and from its `Vec3f`.
//!
//! Floating point notes (bit-for-bit fidelity with the C++ build):
//! * `Vec3f::dot()` / `squaredNorm()` / `sum()` on a 3-float vector are reduced by Eigen's
//!   scalar unroller as `p0 + (p1 + p2)` (no SSE packet fits three floats). [`Vertex::dot`]
//!   reproduces that order.
//! * `stl_normalize_vector` calls `norm()` directly on the unevaluated `cast<double>()`
//!   expression. Eigen's `scalar_cast_op` has no packet access, so that reduction also goes
//!   through the scalar unroller as `p0 + (p1 + p2)`; [`Vertex::norm_f64`] reproduces that
//!   order. (A *materialized* `Vector3d` would reduce as `(p0 + p1) + p2` instead.)
//! * Matrix-vector products use the sequential `((m0*v0 + m1*v1) + m2*v2)` order of Eigen's
//!   packet path. Rows that Eigen evaluates through its scalar path may differ by one ULP in
//!   `f64`, which is invisible after the final cast to `f32` in practice.

use std::ops::{Add, AddAssign, Index, IndexMut, Mul, MulAssign, Neg, Sub, SubAssign};

/// Size of the binary STL header, free form.
pub const LABEL_SIZE: usize = 80;
/// Binary STL, length of the "number of faces" counter.
pub const NUM_FACET_SIZE: usize = 4;
/// Binary STL, sizeof header + number of faces.
pub const HEADER_SIZE: usize = 84;
/// Smallest file admesh accepts as a binary STL (header + 4 facets).
pub const STL_MIN_FILE_SIZE: usize = 284;
/// Lines per facet in an ASCII STL.
pub const ASCII_LINES_PER_FACET: usize = 7;
/// On-disk size of one binary facet record (normal + 3 vertices + 2 attribute bytes).
pub const SIZEOF_STL_FACET: usize = 50;

// ---------------------------------------------------------------------------
// stl_vertex / stl_normal
// ---------------------------------------------------------------------------

/// `stl_vertex` (`Eigen::Matrix<float, 3, 1, DontAlign>`).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vertex {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

/// `stl_normal`: upstream is the very same Eigen typedef as `stl_vertex`.
pub type Normal = Vertex;

/// `stl_triangle_vertex_indices` (`Eigen::Matrix<int, 3, 1, DontAlign>`).
pub type TriangleVertexIndices = [i32; 3];

const _: () = assert!(
    std::mem::size_of::<Vertex>() == 12,
    "size of stl_vertex incorrect"
);

impl Vertex {
    #[inline]
    pub const fn new(x: f32, y: f32, z: f32) -> Self {
        Vertex { x, y, z }
    }
    /// `stl_vertex::Zero()`.
    #[inline]
    pub const fn zero() -> Self {
        Vertex {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        }
    }
    #[inline]
    pub const fn from_array(a: [f32; 3]) -> Self {
        Vertex {
            x: a[0],
            y: a[1],
            z: a[2],
        }
    }
    #[inline]
    pub const fn to_array(self) -> [f32; 3] {
        [self.x, self.y, self.z]
    }
    /// `cast<double>()`.
    #[inline]
    pub fn to_f64(self) -> [f64; 3] {
        [self.x as f64, self.y as f64, self.z as f64]
    }
    /// `cast<float>()` of a double vector.
    #[inline]
    pub fn from_f64(a: [f64; 3]) -> Self {
        Vertex {
            x: a[0] as f32,
            y: a[1] as f32,
            z: a[2] as f32,
        }
    }
    /// `cwiseAbs()`.
    #[inline]
    pub fn cwise_abs(self) -> Self {
        Vertex {
            x: self.x.abs(),
            y: self.y.abs(),
            z: self.z.abs(),
        }
    }
    /// `cwiseMin(o)`. Uses `std::min` semantics (`a < b ? a : b`) like Eigen's scalar path.
    #[inline]
    pub fn cwise_min(self, o: Vertex) -> Self {
        Vertex {
            x: if o.x < self.x { o.x } else { self.x },
            y: if o.y < self.y { o.y } else { self.y },
            z: if o.z < self.z { o.z } else { self.z },
        }
    }
    /// `cwiseMax(o)`.
    #[inline]
    pub fn cwise_max(self, o: Vertex) -> Self {
        Vertex {
            x: if o.x > self.x { o.x } else { self.x },
            y: if o.y > self.y { o.y } else { self.y },
            z: if o.z > self.z { o.z } else { self.z },
        }
    }
    /// Component-wise product (`.array() * s.array()`).
    #[inline]
    pub fn cwise_mul(self, o: Vertex) -> Self {
        Vertex {
            x: self.x * o.x,
            y: self.y * o.y,
            z: self.z * o.z,
        }
    }
    /// `std::max(v(0), std::max(v(1), v(2)))` as used by admesh for the "shortest edge" metric.
    #[inline]
    pub fn max_coeff_admesh(self) -> f32 {
        let inner = if self.z > self.y { self.z } else { self.y };
        if inner > self.x {
            inner
        } else {
            self.x
        }
    }
    /// Eigen `cross()`.
    #[inline]
    pub fn cross(self, o: Vertex) -> Self {
        Vertex {
            x: self.y * o.z - self.z * o.y,
            y: self.z * o.x - self.x * o.z,
            z: self.x * o.y - self.y * o.x,
        }
    }
    /// Eigen `dot()` on a 3-float vector: `p0 + (p1 + p2)` (see module docs).
    #[inline]
    pub fn dot(self, o: Vertex) -> f32 {
        let p0 = self.x * o.x;
        let p1 = self.y * o.y;
        let p2 = self.z * o.z;
        p0 + (p1 + p2)
    }
    /// Eigen `squaredNorm()`.
    #[inline]
    pub fn squared_norm(self) -> f32 {
        self.dot(self)
    }
    /// Eigen `norm()` (float).
    #[inline]
    pub fn norm(self) -> f32 {
        self.squared_norm().sqrt()
    }
    /// `v.cast<double>().norm()` on the unevaluated cast expression: `p0 + (p1 + p2)`.
    #[inline]
    pub fn norm_f64(self) -> f64 {
        let [a, b, c] = self.to_f64();
        (a * a + (b * b + c * c)).sqrt()
    }
    #[inline]
    pub fn is_nan_any(self) -> bool {
        self.x.is_nan() || self.y.is_nan() || self.z.is_nan()
    }
}

impl From<[f32; 3]> for Vertex {
    #[inline]
    fn from(a: [f32; 3]) -> Self {
        Vertex::from_array(a)
    }
}
impl From<Vertex> for [f32; 3] {
    #[inline]
    fn from(v: Vertex) -> Self {
        v.to_array()
    }
}
impl From<(f32, f32, f32)> for Vertex {
    #[inline]
    fn from(t: (f32, f32, f32)) -> Self {
        Vertex::new(t.0, t.1, t.2)
    }
}

impl Index<usize> for Vertex {
    type Output = f32;
    #[inline]
    fn index(&self, i: usize) -> &f32 {
        match i {
            0 => &self.x,
            1 => &self.y,
            2 => &self.z,
            _ => panic!("Vertex index out of range: {i}"),
        }
    }
}
impl IndexMut<usize> for Vertex {
    #[inline]
    fn index_mut(&mut self, i: usize) -> &mut f32 {
        match i {
            0 => &mut self.x,
            1 => &mut self.y,
            2 => &mut self.z,
            _ => panic!("Vertex index out of range: {i}"),
        }
    }
}
impl Add for Vertex {
    type Output = Vertex;
    #[inline]
    fn add(self, o: Vertex) -> Vertex {
        Vertex {
            x: self.x + o.x,
            y: self.y + o.y,
            z: self.z + o.z,
        }
    }
}
impl Sub for Vertex {
    type Output = Vertex;
    #[inline]
    fn sub(self, o: Vertex) -> Vertex {
        Vertex {
            x: self.x - o.x,
            y: self.y - o.y,
            z: self.z - o.z,
        }
    }
}
impl Neg for Vertex {
    type Output = Vertex;
    #[inline]
    fn neg(self) -> Vertex {
        Vertex {
            x: -self.x,
            y: -self.y,
            z: -self.z,
        }
    }
}
impl Mul<f32> for Vertex {
    type Output = Vertex;
    #[inline]
    fn mul(self, s: f32) -> Vertex {
        Vertex {
            x: self.x * s,
            y: self.y * s,
            z: self.z * s,
        }
    }
}
impl Mul<Vertex> for f32 {
    type Output = Vertex;
    #[inline]
    fn mul(self, v: Vertex) -> Vertex {
        Vertex {
            x: self * v.x,
            y: self * v.y,
            z: self * v.z,
        }
    }
}
impl AddAssign for Vertex {
    #[inline]
    fn add_assign(&mut self, o: Vertex) {
        self.x += o.x;
        self.y += o.y;
        self.z += o.z;
    }
}
impl SubAssign for Vertex {
    #[inline]
    fn sub_assign(&mut self, o: Vertex) {
        self.x -= o.x;
        self.y -= o.y;
        self.z -= o.z;
    }
}
impl MulAssign<f32> for Vertex {
    #[inline]
    fn mul_assign(&mut self, s: f32) {
        self.x *= s;
        self.y *= s;
        self.z *= s;
    }
}

// ---------------------------------------------------------------------------
// Quaternion (only what stl_facet::rotated needs)
// ---------------------------------------------------------------------------

/// `Eigen::Quaternion<float, DontAlign>` coefficients `(x, y, z, w)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quaternionf {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub w: f32,
}

impl Quaternionf {
    pub const IDENTITY: Quaternionf = Quaternionf {
        x: 0.0,
        y: 0.0,
        z: 0.0,
        w: 1.0,
    };

    #[inline]
    pub fn vec(&self) -> Vertex {
        Vertex::new(self.x, self.y, self.z)
    }
    /// `QuaternionBase::_transformVector`: `uv = 2 * vec x v; v + w * uv + vec x uv`.
    #[inline]
    pub fn transform_vector(&self, v: Vertex) -> Vertex {
        let mut uv = self.vec().cross(v);
        uv += uv;
        v + self.w * uv + self.vec().cross(uv)
    }
}

// ---------------------------------------------------------------------------
// stl_facet
// ---------------------------------------------------------------------------

/// `EnumFaceTypes` (Bambu face property tag stored in 3MF metadata).
#[repr(i32)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum FaceType {
    #[default]
    Normal = 0,
    SmallOverhang = 1,
    SmallHole = 2,
    ExteriorAppearance = 3,
    MaxNumFaceTypes = 4,
}

impl FaceType {
    fn from_i32(v: i32) -> FaceType {
        match v {
            1 => FaceType::SmallOverhang,
            2 => FaceType::SmallHole,
            3 => FaceType::ExteriorAppearance,
            4 => FaceType::MaxNumFaceTypes,
            _ => FaceType::Normal,
        }
    }
}

/// `stl_facet`: `normal`, `vertex[3]`, `extra[2]`. The Rust struct keeps the same field
/// order; the on-disk record is always 50 bytes little-endian (see `to_le_bytes`).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Facet {
    pub normal: Normal,
    pub vertex: [Vertex; 3],
    pub extra: [u8; 2],
}

const _: () = assert!(
    std::mem::size_of::<Facet>() >= SIZEOF_STL_FACET,
    "size of stl_facet incorrect"
);

impl Facet {
    #[inline]
    pub fn new(normal: Normal, vertex: [Vertex; 3]) -> Self {
        Facet {
            normal,
            vertex,
            extra: [0, 0],
        }
    }

    /// `stl_facet::rotated(const Eigen::Quaternion<float>&)`.
    pub fn rotated(&self, rot: &Quaternionf) -> Facet {
        Facet {
            normal: rot.transform_vector(self.normal),
            vertex: [
                rot.transform_vector(self.vertex[0]),
                rot.transform_vector(self.vertex[1]),
                rot.transform_vector(self.vertex[2]),
            ],
            extra: [0, 0],
        }
    }

    /// Decode one 50-byte little-endian binary STL record.
    pub fn from_le_bytes(b: &[u8]) -> Facet {
        debug_assert!(b.len() >= SIZEOF_STL_FACET);
        let f = |i: usize| f32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]);
        let v = |i: usize| Vertex::new(f(i), f(i + 4), f(i + 8));
        Facet {
            normal: v(0),
            vertex: [v(12), v(24), v(36)],
            extra: [b[48], b[49]],
        }
    }

    /// Encode as a 50-byte little-endian binary STL record.
    pub fn to_le_bytes(&self) -> [u8; SIZEOF_STL_FACET] {
        let mut out = [0u8; SIZEOF_STL_FACET];
        let mut put = |i: usize, v: Vertex| {
            out[i..i + 4].copy_from_slice(&v.x.to_le_bytes());
            out[i + 4..i + 8].copy_from_slice(&v.y.to_le_bytes());
            out[i + 8..i + 12].copy_from_slice(&v.z.to_le_bytes());
        };
        put(0, self.normal);
        put(12, self.vertex[0]);
        put(24, self.vertex[1]);
        put(36, self.vertex[2]);
        out[48] = self.extra[0];
        out[49] = self.extra[1];
        out
    }
}

/// `stl_type`. Upstream's zero value (the `stl_stats` default) is `binary`.
#[repr(i32)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum StlType {
    #[default]
    Binary = 0,
    Ascii = 1,
    InMemory = 2,
}

// ---------------------------------------------------------------------------
// stl_neighbors
// ---------------------------------------------------------------------------

/// `stl_neighbors`: per facet, the index of the neighbor across each edge and the index
/// of the opposite vertex on that neighbor (`+3` when the neighbor is flipped).
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Neighbors {
    /// Index of a neighbor facet, `-1` if the edge is open.
    pub neighbor: [i32; 3],
    /// Index of an opposite vertex at the neighbor face (`char` upstream).
    pub which_vertex_not: [i8; 3],
}

impl Default for Neighbors {
    fn default() -> Self {
        Neighbors {
            neighbor: [-1; 3],
            which_vertex_not: [-1; 3],
        }
    }
}

impl Neighbors {
    #[inline]
    pub fn reset(&mut self) {
        *self = Neighbors::default();
    }
    /// `3 - (number of -1 entries)`.
    #[inline]
    pub fn num_neighbors(&self) -> i32 {
        3 - ((self.neighbor[0] == -1) as i32
            + (self.neighbor[1] == -1) as i32
            + (self.neighbor[2] == -1) as i32)
    }
}

// ---------------------------------------------------------------------------
// stl_stats
// ---------------------------------------------------------------------------

/// `stl_stats`. Counters are `i32` like upstream; `number_of_facets` is `u32`.
#[derive(Clone, Debug, PartialEq)]
pub struct Stats {
    /// NUL-terminated header buffer of `custom_header_length + 1` bytes (`std::vector<char>`).
    pub header: Vec<u8>,
    pub type_: StlType,
    /// Should always match the number of facets stored inside `StlFile::facet_start`.
    pub number_of_facets: u32,
    // Bounding box.
    pub max: Vertex,
    pub min: Vertex,
    pub size: Vertex,
    pub bounding_diameter: f32,
    pub shortest_edge: f32,
    /// After repair, the volume shall always be positive.
    pub volume: f32,
    /// Number of face edges connected to another face.
    /// Don't use this statistics after repair, use the connected_facets_1/2/3_edge instead!
    pub connected_edges: i32,
    /// Faces with >=1, >=2 and 3 edges connected to another face.
    pub connected_facets_1_edge: i32,
    pub connected_facets_2_edge: i32,
    pub connected_facets_3_edge: i32,
    /// Faces with 1, 2 and 3 open edges after exact chaining, but before repair.
    pub facets_w_1_bad_edge: i32,
    pub facets_w_2_bad_edge: i32,
    pub facets_w_3_bad_edge: i32,
    /// Number of faces read form an STL file.
    pub original_num_facets: i32,
    /// Number of edges connected one to another by snapping their end vertices.
    pub edges_fixed: i32,
    /// Number of faces removed because they were degenerated.
    pub degenerate_facets: i32,
    /// Total number of facets removed: Degenerate faces and unconnected faces.
    pub facets_removed: i32,
    /// Number of faces added by hole filling.
    pub facets_added: i32,
    /// Number of faces reversed because of negative volume or because one patch was connected
    /// to another patch with incompatible normals.
    pub facets_reversed: i32,
    /// Number of incompatible edges remaining after the patches were connected together and
    /// possibly their normals flipped.
    pub backwards_edges: i32,
    /// Number of triangles, which were flipped during the fixing process.
    pub normals_fixed: i32,
    /// Number of connected triangle patches.
    pub number_of_parts: i32,
}

impl Default for Stats {
    fn default() -> Self {
        Stats {
            header: Vec::new(),
            type_: StlType::Binary,
            number_of_facets: 0,
            max: Vertex::zero(),
            min: Vertex::zero(),
            size: Vertex::zero(),
            bounding_diameter: 0.0,
            shortest_edge: 0.0,
            volume: -1.0,
            connected_edges: 0,
            connected_facets_1_edge: 0,
            connected_facets_2_edge: 0,
            connected_facets_3_edge: 0,
            facets_w_1_bad_edge: 0,
            facets_w_2_bad_edge: 0,
            facets_w_3_bad_edge: 0,
            original_num_facets: 0,
            edges_fixed: 0,
            degenerate_facets: 0,
            facets_removed: 0,
            facets_added: 0,
            facets_reversed: 0,
            backwards_edges: 0,
            normals_fixed: 0,
            number_of_parts: 0,
        }
    }
}

impl Stats {
    /// `reset_header(size)`: `size + 1` zero bytes.
    pub fn reset_header(&mut self, size: usize) {
        self.header.clear();
        self.header.resize(size + 1, 0);
    }
    /// The header as text up to the first NUL (what `header.data()` prints as a C string).
    pub fn header_str(&self) -> String {
        let end = self
            .header
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(self.header.len());
        String::from_utf8_lossy(&self.header[..end]).into_owned()
    }
    pub fn clear(&mut self) {
        *self = Stats::default();
    }
}

// ---------------------------------------------------------------------------
// stl_file
// ---------------------------------------------------------------------------

/// `stl_file`: facets, neighbor table and statistics.
///
/// `stl_file::mw_data[256]` (an unused Bambu scratch buffer) is not ported.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct StlFile {
    pub facet_start: Vec<Facet>,
    pub neighbors_start: Vec<Neighbors>,
    pub stats: Stats,
}

impl StlFile {
    pub fn new() -> Self {
        Self::default()
    }

    /// Build an in-memory mesh from facets (as `TriangleMesh(const std::vector<stl_facet>&)`
    /// does upstream): `stats.type = inmemory`, neighbors reset, bounding box computed.
    pub fn from_facets(facets: Vec<Facet>) -> Self {
        let mut stl = StlFile::new();
        stl.stats.type_ = StlType::InMemory;
        stl.stats.number_of_facets = facets.len() as u32;
        stl.stats.original_num_facets = facets.len() as i32;
        stl.facet_start = facets;
        stl.neighbors_start = vec![Neighbors::default(); stl.facet_start.len()];
        let mut first = true;
        for i in 0..stl.facet_start.len() {
            let facet = stl.facet_start[i];
            stl.facet_stats(&facet, &mut first);
        }
        stl.stats.size = stl.stats.max - stl.stats.min;
        stl.stats.bounding_diameter = stl.stats.size.norm();
        stl
    }

    pub fn clear(&mut self) {
        self.facet_start.clear();
        self.neighbors_start.clear();
        self.stats.clear();
    }

    /// `memsize()`: approximate heap footprint.
    pub fn memsize(&self) -> usize {
        std::mem::size_of::<Self>()
            + std::mem::size_of::<Facet>() * self.facet_start.len()
            + std::mem::size_of::<Neighbors>() * self.neighbors_start.len()
    }

    /// `stl_transform(stl, const Eigen::Transform<double, 3, Affine>&)`: row-major 4x4
    /// affine matrix (last row `0 0 0 1`). Vertices are transformed in double precision and
    /// cast back to float; normals are multiplied by the inverse transpose of the 3x3 block.
    pub fn transform_affine(&mut self, t: &Matrix4x4d) {
        let block = [
            [t[0][0], t[0][1], t[0][2]],
            [t[1][0], t[1][1], t[1][2]],
            [t[2][0], t[2][1], t[2][2]],
        ];
        let r = transpose3(&eigen_inverse3(&block));
        for i in 0..self.stats.number_of_facets as usize {
            let f = &mut self.facet_start[i];
            for j in 0..3 {
                f.vertex[j] = Vertex::from_f64(affine_mul_vec3(t, f.vertex[j].to_f64()));
            }
            f.normal = Vertex::from_f64(mat3_mul_vec3(&r, f.normal.to_f64()));
        }
        self.get_size();
    }

    /// `stl_transform(stl, const Eigen::Matrix<double, 3, 3>&)`: row-major 3x3 matrix.
    pub fn transform_3x3(&mut self, m: &Matrix3x3d) {
        let r = transpose3(&eigen_inverse3(m));
        for i in 0..self.stats.number_of_facets as usize {
            let f = &mut self.facet_start[i];
            for j in 0..3 {
                f.vertex[j] = Vertex::from_f64(mat3_mul_vec3(m, f.vertex[j].to_f64()));
            }
            f.normal = Vertex::from_f64(mat3_mul_vec3(&r, f.normal.to_f64()));
        }
        self.get_size();
    }
}

// ---------------------------------------------------------------------------
// FaceProperty / indexed_triangle_set
// ---------------------------------------------------------------------------

/// `FaceProperty`: triangle face property (Bambu 3MF metadata).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FaceProperty {
    pub type_: FaceType,
    pub area: f64,
}

impl FaceProperty {
    /// `FaceProperty::to_string()`.
    pub fn to_string_repr(&self) -> String {
        let mut s = String::new();
        // skip normal type facet to improve performance
        if self.type_ as i32 > FaceType::Normal as i32
            && (self.type_ as i32) < FaceType::MaxNumFaceTypes as i32
        {
            s.push_str(&(self.type_ as i32).to_string());
            if self.area != 0.0 {
                s.push(' ');
                s.push_str(&format_c_f(self.area));
            }
        }
        s
    }

    /// `FaceProperty::from_string()`.
    pub fn from_string(&mut self, s: &str) {
        if !s.is_empty() {
            self.type_ = FaceType::from_i32(c_atoi(s));
            let t = self.type_ as i32;
            if t > FaceType::Normal as i32 && t < FaceType::MaxNumFaceTypes as i32 {
                match s.find(' ') {
                    None => {
                        self.area = 0.0;
                    }
                    Some(pos) => {
                        let area_str = &s[pos + 1..];
                        self.area = if area_str.is_empty() {
                            0.0
                        } else {
                            c_atof(area_str)
                        };
                    }
                }
                return;
            }
        }
        self.type_ = FaceType::Normal;
        self.area = 0.0;
    }
}

/// `indexed_triangle_set`: shared vertices plus `int` index triples.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct IndexedTriangleSet {
    pub indices: Vec<TriangleVertexIndices>,
    pub vertices: Vec<Vertex>,
    pub properties: Vec<FaceProperty>,
}

impl IndexedTriangleSet {
    pub fn new(indices: Vec<TriangleVertexIndices>, vertices: Vec<Vertex>) -> Self {
        let properties = vec![FaceProperty::default(); indices.len()];
        IndexedTriangleSet {
            indices,
            vertices,
            properties,
        }
    }

    pub fn clear(&mut self) {
        self.indices.clear();
        self.vertices.clear();
        self.properties.clear();
    }

    pub fn memsize(&self) -> usize {
        std::mem::size_of::<Self>()
            + (std::mem::size_of::<TriangleVertexIndices>() + std::mem::size_of::<FaceProperty>())
                * self.indices.len()
            + std::mem::size_of::<Vertex>() * self.vertices.len()
    }

    /// `empty()`: true if there are no indices **or** no vertices.
    pub fn is_empty(&self) -> bool {
        self.indices.is_empty() || self.vertices.is_empty()
    }

    #[inline]
    pub fn get_vertex(&self, facet_idx: usize, vertex_idx: usize) -> Vertex {
        self.vertices[self.indices[facet_idx][vertex_idx] as usize]
    }

    /// `facet_area()`: `|(v0 - v1) x (v0 - v2)| / 2` in float.
    pub fn facet_area(&self, facet_idx: usize) -> f32 {
        let v0 = self.get_vertex(facet_idx, 0);
        let v1 = self.get_vertex(facet_idx, 1);
        let v2 = self.get_vertex(facet_idx, 2);
        ((v0 - v1).cross(v0 - v2).norm()).abs() / 2.0
    }

    /// `get_property(face_idx)`: lazily resizes `properties` to match `indices`.
    pub fn get_property(&mut self, face_idx: usize) -> &mut FaceProperty {
        if self.properties.len() != self.indices.len() {
            self.properties.clear();
            self.properties
                .resize(self.indices.len(), FaceProperty::default());
        }
        &mut self.properties[face_idx]
    }

    /// `its_translate(its, v)`.
    pub fn translate(&mut self, v: Vertex) {
        for v_dst in &mut self.vertices {
            *v_dst += v;
        }
    }

    /// `its_transform(its, const T *trafo3x4)`: 12 row-major coefficients (3 rows of 4).
    pub fn transform_3x4(&mut self, trafo3x4: &[f64; 12]) {
        for v_dst in &mut self.vertices {
            let v_src = *v_dst;
            v_dst.x = (trafo3x4[0] * v_src.x as f64
                + trafo3x4[1] * v_src.y as f64
                + trafo3x4[2] * v_src.z as f64
                + trafo3x4[3]) as f32;
            v_dst.y = (trafo3x4[4] * v_src.x as f64
                + trafo3x4[5] * v_src.y as f64
                + trafo3x4[6] * v_src.z as f64
                + trafo3x4[7]) as f32;
            v_dst.z = (trafo3x4[8] * v_src.x as f64
                + trafo3x4[9] * v_src.y as f64
                + trafo3x4[10] * v_src.z as f64
                + trafo3x4[11]) as f32;
        }
    }

    /// `its_transform(its, const Eigen::Transform<double, 3, Affine>&, fix_left_handed)`.
    pub fn transform_affine(&mut self, t: &Matrix4x4d, fix_left_handed: bool) {
        for v in &mut self.vertices {
            *v = Vertex::from_f64(affine_mul_vec3(t, v.to_f64()));
        }
        let block = [
            [t[0][0], t[0][1], t[0][2]],
            [t[1][0], t[1][1], t[1][2]],
            [t[2][0], t[2][1], t[2][2]],
        ];
        if fix_left_handed && eigen_det3(&block) < 0.0 {
            for i in &mut self.indices {
                i.swap(0, 1);
            }
        }
    }

    /// `its_transform(its, const Eigen::Matrix<double, 3, 3>&, fix_left_handed)`.
    pub fn transform_3x3(&mut self, m: &Matrix3x3d, fix_left_handed: bool) {
        for v in &mut self.vertices {
            *v = Vertex::from_f64(mat3_mul_vec3(m, v.to_f64()));
        }
        if fix_left_handed && eigen_det3(m) < 0.0 {
            for i in &mut self.indices {
                i.swap(0, 1);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Inline helpers from stl.h
// ---------------------------------------------------------------------------

/// `stl_calculate_normal(normal, facet)`: unnormalized `(v1 - v0) x (v2 - v0)`.
#[inline]
pub fn stl_calculate_normal(facet: &Facet) -> Normal {
    (facet.vertex[1] - facet.vertex[0]).cross(facet.vertex[2] - facet.vertex[0])
}

/// `stl_normalize_vector(normal)`: length computed in double, zeroed below 1e-12.
#[inline]
pub fn stl_normalize_vector(normal: &mut Normal) {
    let length = normal.norm_f64();
    if length < 0.000000000001 {
        *normal = Normal::zero();
    } else {
        *normal *= (1.0 / length) as f32;
    }
}

// ---------------------------------------------------------------------------
// Small dense-matrix helpers (Eigen op order, see module docs)
// ---------------------------------------------------------------------------

/// Row-major 3x3 double matrix (`Eigen::Matrix<double, 3, 3, DontAlign>`).
pub type Matrix3x3d = [[f64; 3]; 3];
/// Row-major 4x4 double matrix (`Eigen::Transform<double, 3, Affine>::matrix()`).
pub type Matrix4x4d = [[f64; 4]; 4];

/// Eigen `cofactor_3x3<i, j>(m)`.
#[inline]
fn cofactor_3x3(m: &Matrix3x3d, i: usize, j: usize) -> f64 {
    let i1 = (i + 1) % 3;
    let i2 = (i + 2) % 3;
    let j1 = (j + 1) % 3;
    let j2 = (j + 2) % 3;
    m[i1][j1] * m[i2][j2] - m[i1][j2] * m[i2][j1]
}

/// Eigen `compute_inverse<3>`: cofactor expansion with the same operation order.
pub fn eigen_inverse3(m: &Matrix3x3d) -> Matrix3x3d {
    let c0 = cofactor_3x3(m, 0, 0);
    let c1 = cofactor_3x3(m, 1, 0);
    let c2 = cofactor_3x3(m, 2, 0);
    // (cofactors_col0.cwiseProduct(matrix.col(0))).sum() on a contiguous 3-double vector.
    let det = (c0 * m[0][0] + c1 * m[1][0]) + c2 * m[2][0];
    let invdet = 1.0 / det;
    [
        [c0 * invdet, c1 * invdet, c2 * invdet],
        [
            cofactor_3x3(m, 0, 1) * invdet,
            cofactor_3x3(m, 1, 1) * invdet,
            cofactor_3x3(m, 2, 1) * invdet,
        ],
        [
            cofactor_3x3(m, 0, 2) * invdet,
            cofactor_3x3(m, 1, 2) * invdet,
            cofactor_3x3(m, 2, 2) * invdet,
        ],
    ]
}

/// Eigen `determinant()` for a 3x3 (`bruteforce_det3_helper` expansion).
pub fn eigen_det3(m: &Matrix3x3d) -> f64 {
    let h = |a: usize, b: usize, c: usize| m[0][a] * (m[1][b] * m[2][c] - m[1][c] * m[2][b]);
    h(0, 1, 2) - h(1, 0, 2) + h(2, 0, 1)
}

#[inline]
pub fn transpose3(m: &Matrix3x3d) -> Matrix3x3d {
    [
        [m[0][0], m[1][0], m[2][0]],
        [m[0][1], m[1][1], m[2][1]],
        [m[0][2], m[1][2], m[2][2]],
    ]
}

/// `m * v` with the sequential `((m0*v0 + m1*v1) + m2*v2)` order.
#[inline]
pub fn mat3_mul_vec3(m: &Matrix3x3d, v: [f64; 3]) -> [f64; 3] {
    let row = |r: &[f64; 3]| (r[0] * v[0] + r[1] * v[1]) + r[2] * v[2];
    [row(&m[0]), row(&m[1]), row(&m[2])]
}

/// `t * v` for an affine transform: `T.matrix() * (v, 1)` then take the head.
#[inline]
pub fn affine_mul_vec3(t: &Matrix4x4d, v: [f64; 3]) -> [f64; 3] {
    let row = |r: &[f64; 4]| ((r[0] * v[0] + r[1] * v[1]) + r[2] * v[2]) + r[3] * 1.0;
    [row(&t[0]), row(&t[1]), row(&t[2])]
}

// ---------------------------------------------------------------------------
// C library shims used by FaceProperty
// ---------------------------------------------------------------------------

/// `std::to_string(double)` / `printf("%f")`: six decimals.
pub fn format_c_f(v: f64) -> String {
    if v.is_nan() {
        return if v.is_sign_negative() {
            "-nan".into()
        } else {
            "nan".into()
        };
    }
    if v.is_infinite() {
        return if v < 0.0 { "-inf".into() } else { "inf".into() };
    }
    format!("{v:.6}")
}

/// `atoi`: optional whitespace, optional sign, digits; 0 if none.
pub(crate) fn c_atoi(s: &str) -> i32 {
    let b = s.as_bytes();
    let mut i = 0;
    while i < b.len() && (b[i] == b' ' || (b'\t'..=b'\r').contains(&b[i])) {
        i += 1;
    }
    let mut neg = false;
    if i < b.len() && (b[i] == b'+' || b[i] == b'-') {
        neg = b[i] == b'-';
        i += 1;
    }
    let mut v: i64 = 0;
    while i < b.len() && b[i].is_ascii_digit() {
        v = (v * 10 + (b[i] - b'0') as i64).min(i32::MAX as i64 + 1);
        i += 1;
    }
    let v = if neg { -v } else { v };
    v.clamp(i32::MIN as i64, i32::MAX as i64) as i32
}

/// `atof`: parse the longest decimal float prefix, 0 if none.
pub(crate) fn c_atof(s: &str) -> f64 {
    let b = s.as_bytes();
    let mut i = 0;
    while i < b.len() && (b[i] == b' ' || (b'\t'..=b'\r').contains(&b[i])) {
        i += 1;
    }
    match crate::stlinit::float_prefix(&b[i..]) {
        Some(n) => std::str::from_utf8(&b[i..i + n])
            .ok()
            .and_then(|t| t.parse::<f64>().ok())
            .unwrap_or(0.0),
        None => 0.0,
    }
}
