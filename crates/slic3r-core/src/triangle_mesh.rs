//! Port of libslic3r/TriangleMesh.{hpp,cpp} (OrcaSlicer v2.3.2), together with the
//! `its_split` / `its_number_of_patches` / `create_face_neighbors_index` templates that
//! upstream keeps in `MeshSplitImpl.hpp` (they are only ever instantiated for
//! `indexed_triangle_set`, so they live here rather than in a module of their own).
//!
//! The mesh container itself (`stl_file`, `indexed_triangle_set`, the STL reader/writer,
//! connectivity, normals, shared vertices and the admesh repair passes) is the
//! `slic3r-admesh` crate; [`TriangleMesh`] is the libslic3r layer on top of it: statistics,
//! transforms, splitting, bounding boxes and the entry point into the slicer.
//!
//! Not ported:
//! * `its_make_frustum`, `its_make_torus`, `its_make_cone`, `its_make_frustum_dowel`,
//!   `its_make_snap`, `its_make_groove_plane` — only reached from GUI / SLA / cut tools.
//! * `its_convex_hull` (3D) and therefore `TriangleMesh::convex_hull_3d` — upstream calls
//!   qhull, which is not vendored here.
//! * `TriangleMesh::convex_hull` / `its_convex_hull_2d_above` — blocked on
//!   `geometry::convex_hull`, which is being ported in `geometry/convex_hull.rs`.
//!   [`its_collect_mesh_projection_points_above`], the point-collection half, is ported.
//! * `TriangleMesh::horizontal_projection` — needs `project_mesh`, which
//!   `triangle_mesh_slicer` does not port (the rest of that file's slab family,
//!   `slice_mesh_slabs` and its helpers, is ported).
//! * `its_store_triangle(s)` (OBJ debug dumps) and the cereal serialization.

use slic3r_admesh::{IndexedTriangleSet, StlFile, TriangleVertexIndices, Vertex};

use crate::bounding_box::BoundingBoxf3;
use crate::libslic3r::{scaling_factor, Axis, CoordT, SlicingError};
use crate::point::{Matrix3d, Point, Points, Transform3d, Vec3d, Vec3i32};

// ---------------------------------------------------------------------------
// Statistics
// ---------------------------------------------------------------------------

/// `RepairedMeshErrors`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RepairedMeshErrors {
    /// How many edges were united by merging their end points in an epsilon neighborhood?
    pub edges_fixed: i32,
    /// How many degenerate faces were removed?
    pub degenerate_facets: i32,
    /// How many faces were removed during fixing (degenerate and disconnected)?
    pub facets_removed: i32,
    /// How many facets were reversed?
    pub facets_reversed: i32,
    /// Edges shared by two triangles, oriented incorrectly.
    pub backwards_edges: i32,
}

impl RepairedMeshErrors {
    pub fn clear(&mut self) {
        *self = RepairedMeshErrors::default();
    }

    pub fn merge(&mut self, rhs: &RepairedMeshErrors) {
        self.edges_fixed += rhs.edges_fixed;
        self.degenerate_facets += rhs.degenerate_facets;
        self.facets_removed += rhs.facets_removed;
        self.facets_reversed += rhs.facets_reversed;
        self.backwards_edges += rhs.backwards_edges;
    }

    pub fn repaired(&self) -> bool {
        self.degenerate_facets > 0
            || self.edges_fixed > 0
            || self.facets_removed > 0
            || self.facets_reversed > 0
            || self.backwards_edges > 0
    }
}

/// `TriangleMeshStats`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TriangleMeshStats {
    pub number_of_facets: u32,
    pub max: Vertex,
    pub min: Vertex,
    pub size: Vertex,
    pub volume: f32,
    pub number_of_parts: i32,
    /// Mesh errors, remaining.
    pub open_edges: i32,
    /// Mesh errors, fixed.
    pub repaired_errors: RepairedMeshErrors,
}

impl Default for TriangleMeshStats {
    fn default() -> Self {
        TriangleMeshStats {
            number_of_facets: 0,
            max: Vertex::zero(),
            min: Vertex::zero(),
            size: Vertex::zero(),
            volume: -1.0,
            number_of_parts: 0,
            open_edges: 0,
            repaired_errors: RepairedMeshErrors::default(),
        }
    }
}

impl TriangleMeshStats {
    pub fn clear(&mut self) {
        *self = TriangleMeshStats::default();
    }

    /// `TriangleMeshStats::merge` — returns a new value, it does not mutate.
    pub fn merge(&self, rhs: &TriangleMeshStats) -> TriangleMeshStats {
        if self.number_of_facets == 0 {
            *rhs
        } else if rhs.number_of_facets == 0 {
            *self
        } else {
            let mut out = TriangleMeshStats {
                number_of_facets: self.number_of_facets + rhs.number_of_facets,
                min: self.min.cwise_min(rhs.min),
                max: self.max.cwise_max(rhs.max),
                size: Vertex::zero(),
                number_of_parts: self.number_of_parts + rhs.number_of_parts,
                open_edges: self.open_edges + rhs.open_edges,
                volume: self.volume + rhs.volume,
                repaired_errors: self.repaired_errors,
            };
            out.size = out.max - out.min;
            out.repaired_errors.merge(&rhs.repaired_errors);
            out
        }
    }

    pub fn manifold(&self) -> bool {
        self.open_edges == 0
    }

    pub fn repaired(&self) -> bool {
        self.repaired_errors.repaired()
    }
}

// ---------------------------------------------------------------------------
// TriangleMesh
// ---------------------------------------------------------------------------

/// `Slic3r::TriangleMesh`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TriangleMesh {
    pub its: IndexedTriangleSet,
    stats: TriangleMeshStats,
    init_shift: Vec3d,
}

fn update_bounding_box(its: &IndexedTriangleSet, out: &mut TriangleMeshStats) {
    let bbox = bounding_box(its);
    out.min = Vertex::from_f64([bbox.min.x, bbox.min.y, bbox.min.z]);
    out.max = Vertex::from_f64([bbox.max.x, bbox.max.y, bbox.max.z]);
    out.size = out.max - out.min;
}

fn fill_initial_stats(its: &IndexedTriangleSet, out: &mut TriangleMeshStats) {
    out.number_of_facets = its.indices.len() as u32;
    out.volume = its_volume(its);
    update_bounding_box(its, out);

    let face_neighbors = its_face_neighbors(its);
    out.number_of_parts = its_number_of_patches_with(its, &face_neighbors) as i32;
    out.open_edges = its_num_open_edges_neighbors(&face_neighbors) as i32;
}

impl TriangleMesh {
    /// `TriangleMesh(const std::vector<Vec3f>&, const std::vector<Vec3i32>&)`.
    pub fn from_vertices_faces(vertices: Vec<Vertex>, faces: Vec<TriangleVertexIndices>) -> Self {
        Self::from_its(IndexedTriangleSet::new(faces, vertices))
    }

    /// `explicit TriangleMesh(indexed_triangle_set&&)`.
    pub fn from_its(its: IndexedTriangleSet) -> Self {
        let mut stats = TriangleMeshStats::default();
        fill_initial_stats(&its, &mut stats);
        TriangleMesh {
            its,
            stats,
            init_shift: Vec3d::zero(),
        }
    }

    /// `explicit TriangleMesh(indexed_triangle_set&&, const RepairedMeshErrors&)`.
    pub fn from_its_repaired(its: IndexedTriangleSet, errors: RepairedMeshErrors) -> Self {
        let mut stats = TriangleMeshStats {
            repaired_errors: errors,
            ..TriangleMeshStats::default()
        };
        fill_initial_stats(&its, &mut stats);
        TriangleMesh {
            its,
            stats,
            init_shift: Vec3d::zero(),
        }
    }

    pub fn clear(&mut self) {
        self.its.clear();
        self.stats.clear();
    }

    /// `TriangleMesh::from_stl`: run the admesh repair chain when `repair` is set, then
    /// generate the shared vertices and recompute the statistics.
    pub fn from_stl(stl: &mut StlFile, repair: bool) -> Self {
        if repair {
            trianglemesh_repair_on_import(stl);
        }
        Self::from_its(stl.generate_shared_vertices())
    }

    /// `TriangleMesh::ReadSTLFile`.
    pub fn read_stl_file(path: impl AsRef<std::path::Path>, repair: bool) -> Result<Self, SlicingError> {
        let mut stl = StlFile::open(path).map_err(|e| SlicingError::runtime(e.to_string()))?;
        Ok(Self::from_stl(&mut stl, repair))
    }

    pub fn write_ascii(&self, path: impl AsRef<std::path::Path>) -> Result<(), SlicingError> {
        its_write_stl_ascii(path, "", &self.its)
    }

    pub fn write_binary(&self, path: impl AsRef<std::path::Path>) -> Result<(), SlicingError> {
        its_write_stl_binary(path, "", &self.its)
    }

    /// `TriangleMesh::volume()` — lazily fills in the cached volume.
    pub fn volume(&mut self) -> f32 {
        if self.stats.volume == -1.0 {
            self.stats.volume = its_volume(&self.its);
        }
        self.stats.volume
    }

    pub fn write_obj_file(&self, path: impl AsRef<std::path::Path>) -> Result<(), SlicingError> {
        self.its
            .write_obj(path)
            .map_err(|e| SlicingError::runtime(e.to_string()))
    }

    pub fn scale(&mut self, factor: f32) {
        self.scale_versor(Vertex::new(factor, factor, factor));
    }

    /// `TriangleMesh::scale(const Vec3f&)`.
    pub fn scale_versor(&mut self, versor: Vertex) {
        self.stats.min = self.stats.min.cwise_mul(versor);
        self.stats.max = self.stats.max.cwise_mul(versor);
        self.stats.size = self.stats.size.cwise_mul(versor);
        if self.stats.volume > 0.0 {
            self.stats.volume *= versor.x * versor.y * versor.z;
        }
        if versor.x == versor.y && versor.x == versor.z {
            let s = versor.x;
            for v in &mut self.its.vertices {
                *v *= s;
            }
        } else {
            for v in &mut self.its.vertices {
                v.x *= versor.x;
                v.y *= versor.y;
                v.z *= versor.z;
            }
        }
    }

    /// `TriangleMesh::translate(const Vec3f&)`.
    pub fn translate_vec(&mut self, displacement: Vertex) {
        if displacement.x != 0.0 || displacement.y != 0.0 || displacement.z != 0.0 {
            for v in &mut self.its.vertices {
                *v += displacement;
            }
            self.stats.min += displacement;
            self.stats.max += displacement;
        }
    }

    pub fn translate(&mut self, x: f32, y: f32, z: f32) {
        self.translate_vec(Vertex::new(x, y, z));
    }

    /// `TriangleMesh::rotate(float angle, const Axis&)`.
    ///
    /// Upstream quirk, preserved: the angle is converted with `rad2deg` before being
    /// handed to `its_rotate_*`, which converts it straight back with `deg2rad`. The net
    /// effect is a rotation by `angle` radians; the round trip only costs precision.
    /// See `TriangleMesh.cpp:286` and `admesh/util.cpp:its_rotate_x`.
    pub fn rotate_axis(&mut self, angle: f32, axis: Axis) {
        if angle != 0.0 {
            let angle = crate::geometry::rad2deg(angle as f64) as f32;
            match axis {
                Axis::X => self.its.rotate_x(angle),
                Axis::Y => self.its.rotate_y(angle),
                Axis::Z => self.its.rotate_z(angle),
                _ => {
                    debug_assert!(false, "TriangleMesh::rotate: bad axis");
                    return;
                }
            }
            update_bounding_box(&self.its, &mut self.stats);
        }
    }

    /// `TriangleMesh::rotate(float angle, const Vec3d& axis)`.
    pub fn rotate_about_axis(&mut self, angle: f32, axis: Vec3d) {
        if angle != 0.0 {
            let m = axis_angle_rotation(axis.normalized(), angle as f64);
            its_transform(&mut self.its, &m, false);
            update_bounding_box(&self.its, &mut self.stats);
        }
    }

    pub fn mirror(&mut self, axis: Axis) {
        match axis {
            Axis::X => {
                for v in &mut self.its.vertices {
                    v.x *= -1.0;
                }
            }
            Axis::Y => {
                for v in &mut self.its.vertices {
                    v.y *= -1.0;
                }
            }
            Axis::Z => {
                for v in &mut self.its.vertices {
                    v.z *= -1.0;
                }
            }
            _ => {
                debug_assert!(false, "TriangleMesh::mirror: bad axis");
                return;
            }
        }
        its_flip_triangles(&mut self.its);
        let iaxis = axis as usize;
        let lo = self.stats.min[iaxis];
        let hi = self.stats.max[iaxis];
        self.stats.min[iaxis] = -hi;
        self.stats.max[iaxis] = -lo;
    }

    /// `TriangleMesh::transform(const Transform3d&, bool)`.
    pub fn transform(&mut self, t: &Transform3d, fix_left_handed: bool) {
        its_transform(&mut self.its, t, false);
        let mut det = t.linear.determinant();
        if fix_left_handed && det < 0.0 {
            its_flip_triangles(&mut self.its);
            det = -det;
        }
        self.stats.volume *= det as f32;
        update_bounding_box(&self.its, &mut self.stats);
    }

    /// `TriangleMesh::transform(const Matrix3d&, bool)`.
    pub fn transform_linear(&mut self, m: &Matrix3d, fix_left_handed: bool) {
        its_transform_linear(&mut self.its, m, false);
        let mut det = m.determinant();
        if fix_left_handed && det < 0.0 {
            its_flip_triangles(&mut self.its);
            det = -det;
        }
        self.stats.volume *= det as f32;
        update_bounding_box(&self.its, &mut self.stats);
    }

    pub fn flip_triangles(&mut self) {
        its_flip_triangles(&mut self.its);
        self.stats.volume = -self.stats.volume;
    }

    pub fn align_to_origin(&mut self) {
        let min = self.stats.min;
        self.translate(-min.x, -min.y, -min.z);
    }

    /// `TriangleMesh::rotate(double angle, Point* center)`.
    pub fn rotate_around_point(&mut self, angle: f64, center: Point) {
        if angle != 0.0 {
            let cx = center.x as f32;
            let cy = center.y as f32;
            self.translate(-cx, -cy, 0.0);
            self.its.rotate_z(angle as f32);
            self.translate(cx, cy, 0.0);
        }
    }

    pub fn is_splittable(&self) -> bool {
        its_is_splittable(&self.its)
    }

    /// `TriangleMesh::split()`. Parts with a negative volume are flipped.
    pub fn split(&self) -> Vec<TriangleMesh> {
        its_split(&self.its)
            .into_iter()
            .map(|m| {
                let mut mesh = TriangleMesh::from_its(m);
                if mesh.volume() < 0.0 {
                    mesh.flip_triangles();
                }
                mesh
            })
            .collect()
    }

    pub fn merge(&mut self, mesh: &TriangleMesh) {
        its_merge(&mut self.its, &mesh.its);
        self.stats = self.stats.merge(&mesh.stats);
    }

    /// `TriangleMesh::bounding_box()` — read off the cached statistics, not recomputed.
    pub fn bounding_box(&self) -> BoundingBoxf3 {
        BoundingBoxf3 {
            min: Vec3d::new(
                self.stats.min.x as f64,
                self.stats.min.y as f64,
                self.stats.min.z as f64,
            ),
            max: Vec3d::new(
                self.stats.max.x as f64,
                self.stats.max.y as f64,
                self.stats.max.z as f64,
            ),
            defined: true,
        }
    }

    /// `TriangleMesh::transformed_bounding_box(const Transform3d&)`.
    pub fn transformed_bounding_box(&self, trafo: &Transform3d) -> BoundingBoxf3 {
        let mut bbox = BoundingBoxf3::new();
        for v in &self.its.vertices {
            bbox.merge(*trafo * Vec3d::new(v.x as f64, v.y as f64, v.z as f64));
        }
        bbox
    }

    /// `TriangleMesh::transformed_bounding_box(const Transform3d&, double world_min_z)`:
    /// the bbox of the part of the mesh at or above `world_min_z`, including the
    /// intersections of triangle edges with that plane. All arithmetic is in `float`,
    /// because upstream casts the transform to `Transform3f` first.
    pub fn transformed_bounding_box_above(&self, trafod: &Transform3d, world_min_z: f64) -> BoundingBoxf3 {
        let trafo = Transform3f::from(trafod);
        let world_min_z = world_min_z as f32;
        let mut sides: Vec<i8> = Vec::with_capacity(self.its.vertices.len());
        let mut num_above = 0usize;
        let mut bb_min = Vertex::new(f32::MAX, f32::MAX, f32::MAX);
        let mut bb_max = Vertex::new(f32::MIN, f32::MIN, f32::MIN);
        let mut empty = true;

        for v in &self.its.vertices {
            let pt = trafo.apply(*v);
            let sign: i8 = if pt.z > world_min_z {
                1
            } else if pt.z < world_min_z {
                -1
            } else {
                0
            };
            sides.push(sign);
            if sign >= 0 {
                num_above += 1;
                bb_min = bb_min.cwise_min(pt);
                bb_max = bb_max.cwise_max(pt);
                empty = false;
            }
        }

        if num_above < self.its.vertices.len() {
            for tri in &self.its.indices {
                let s = [
                    sides[tri[0] as usize],
                    sides[tri[1] as usize],
                    sides[tri[2] as usize],
                ];
                if s.iter().copied().min().unwrap() < 0 && s.iter().copied().max().unwrap() > 0 {
                    let mut iprev = 2usize;
                    for iedge in 0..3usize {
                        if s[iprev] * s[iedge] == -1 {
                            let p1 = trafo.apply(self.its.vertices[tri[iprev] as usize]);
                            let p2 = trafo.apply(self.its.vertices[tri[iedge] as usize]);
                            let t = (world_min_z - p1.z) / (p2.z - p1.z);
                            let pt =
                                Vertex::new(p1.x + (p2.x - p1.x) * t, p1.y + (p2.y - p1.y) * t, world_min_z);
                            bb_min = bb_min.cwise_min(pt);
                            bb_max = bb_max.cwise_max(pt);
                            empty = false;
                        }
                        iprev = iedge;
                    }
                }
            }
        }

        let mut out = BoundingBoxf3::new();
        if !empty {
            out.min = Vec3d::new(bb_min.x as f64, bb_min.y as f64, bb_min.z as f64);
            out.max = Vec3d::new(bb_max.x as f64, bb_max.y as f64, bb_max.z as f64);
            out.defined = true;
        }
        out
    }

    /// `TriangleMesh::size()`.
    pub fn size(&self) -> Vec3d {
        Vec3d::new(
            self.stats.size.x as f64,
            self.stats.size.y as f64,
            self.stats.size.z as f64,
        )
    }

    /// `TriangleMesh::center()`.
    pub fn center(&self) -> Vec3d {
        self.bounding_box().center()
    }

    pub fn facets_count(&self) -> usize {
        debug_assert_eq!(self.stats.number_of_facets as usize, self.its.indices.len());
        self.stats.number_of_facets as usize
    }

    pub fn is_empty(&self) -> bool {
        self.facets_count() == 0
    }

    pub fn repaired(&self) -> bool {
        self.stats.repaired()
    }

    pub fn memsize(&self) -> usize {
        8 + self.its.memsize() + std::mem::size_of::<TriangleMeshStats>()
    }

    pub fn stats(&self) -> &TriangleMeshStats {
        &self.stats
    }

    pub fn set_init_shift(&mut self, offset: Vec3d) {
        self.init_shift = offset;
    }

    pub fn get_init_shift(&self) -> Vec3d {
        self.init_shift
    }

    /// `TriangleMesh::slice(const std::vector<double>&)`: slice at the given unscaled Zs
    /// with the fixed `closing_radius = 0.0004` upstream hardcodes here.
    pub fn slice(&self, z: &[f64]) -> Vec<crate::expolygon::ExPolygons> {
        // convert doubles to floats
        let z_f: Vec<f32> = z.iter().map(|&v| v as f32).collect();
        let params = crate::triangle_mesh_slicer::MeshSlicingParamsEx {
            closing_radius: 0.0004,
            ..Default::default()
        };
        crate::triangle_mesh_slicer::slice_mesh_ex(&self.its, &z_f, &params, &|| {})
    }
}

/// `trianglemesh_repair_on_import` — the admesh chain libslic3r runs on STL import.
pub fn trianglemesh_repair_on_import(stl: &mut StlFile) {
    // admesh fails when repairing empty meshes.
    if stl.stats.number_of_facets == 0 {
        return;
    }

    // checking exact
    stl.check_facets_exact();
    stl.stats.facets_w_1_bad_edge = stl.stats.connected_facets_2_edge - stl.stats.connected_facets_3_edge;
    stl.stats.facets_w_2_bad_edge = stl.stats.connected_facets_1_edge - stl.stats.connected_facets_2_edge;
    stl.stats.facets_w_3_bad_edge = stl.stats.number_of_facets as i32 - stl.stats.connected_facets_1_edge;

    // checking nearby
    let mut tolerance = stl.stats.shortest_edge;
    let increment = stl.stats.bounding_diameter / 10000.0;
    let iterations = 2;
    if stl.stats.connected_facets_3_edge < stl.stats.number_of_facets as i32 {
        for _ in 0..iterations {
            if stl.stats.connected_facets_3_edge < stl.stats.number_of_facets as i32 {
                // Still not a manifold, some triangles have unconnected edges.
                stl.check_facets_nearby(tolerance);
                tolerance += increment;
            } else {
                break;
            }
        }
    }

    // remove_unconnected
    if stl.stats.connected_facets_3_edge < stl.stats.number_of_facets as i32 {
        stl.remove_unconnected_facets();
    }

    // fill_holes is deliberately skipped, as upstream (`#if 0`): the algorithm does more
    // harm than good on complex holes; gaps are rather closed in 2D during slicing.

    stl.fix_normal_directions();
    stl.fix_normal_values();
    // If the volume is negative, all facets are flipped and counted in stats.facets_reversed.
    stl.calculate_volume();
    stl.verify_neighbors();

    // The admesh repair may break the face connectivity; refresh it here, the slicing
    // code relies on it.
    if stl.stats.number_of_facets > 0 && stl.stats.degenerate_facets > 0 {
        stl.check_facets_exact();
    }
}

// ---------------------------------------------------------------------------
// Transform helpers
// ---------------------------------------------------------------------------

/// `Eigen::Transform<float, 3, Affine>`: the `float` transform libslic3r uses whenever it
/// touches mesh vertices. Kept separate from [`Transform3d`] so that the `float` rounding
/// of upstream's `trafo.cast<float>()` is reproduced exactly.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Transform3f {
    pub linear: [[f32; 3]; 3],
    pub translation: [f32; 3],
}

impl From<&Transform3d> for Transform3f {
    fn from(t: &Transform3d) -> Self {
        let m = &t.linear.m;
        Transform3f {
            linear: [
                [m[0][0] as f32, m[0][1] as f32, m[0][2] as f32],
                [m[1][0] as f32, m[1][1] as f32, m[1][2] as f32],
                [m[2][0] as f32, m[2][1] as f32, m[2][2] as f32],
            ],
            translation: [
                t.translation.x as f32,
                t.translation.y as f32,
                t.translation.z as f32,
            ],
        }
    }
}

impl Default for Transform3f {
    fn default() -> Self {
        Self::identity()
    }
}

impl Transform3f {
    pub const fn identity() -> Self {
        Transform3f {
            linear: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            translation: [0.0; 3],
        }
    }

    #[inline]
    pub fn apply(&self, v: Vertex) -> Vertex {
        let l = &self.linear;
        Vertex::new(
            l[0][0] * v.x + l[0][1] * v.y + l[0][2] * v.z + self.translation[0],
            l[1][0] * v.x + l[1][1] * v.y + l[1][2] * v.z + self.translation[1],
            l[2][0] * v.x + l[2][1] * v.y + l[2][2] * v.z + self.translation[2],
        )
    }
}

/// `Eigen::AngleAxisd(angle, axis)` as a `Transform3d` (Rodrigues' rotation formula).
/// `axis` must already be normalized.
pub fn axis_angle_rotation(axis: Vec3d, angle: f64) -> Transform3d {
    let (s, c) = (angle.sin(), angle.cos());
    let t = 1.0 - c;
    let (x, y, z) = (axis.x, axis.y, axis.z);
    Transform3d::from_linear(Matrix3d::from_rows(
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ))
}

fn transform3d_to_matrix4(t: &Transform3d) -> slic3r_admesh::Matrix4x4d {
    let m = &t.linear.m;
    [
        [m[0][0], m[0][1], m[0][2], t.translation.x],
        [m[1][0], m[1][1], m[1][2], t.translation.y],
        [m[2][0], m[2][1], m[2][2], t.translation.z],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

/// `its_transform(indexed_triangle_set&, const Transform3d&, bool fix_left_handed)`.
pub fn its_transform(its: &mut IndexedTriangleSet, t: &Transform3d, fix_left_handed: bool) {
    its.transform_affine(&transform3d_to_matrix4(t), fix_left_handed);
}

/// `its_transform(indexed_triangle_set&, const Matrix3d&, bool fix_left_handed)`.
pub fn its_transform_linear(its: &mut IndexedTriangleSet, m: &Matrix3d, fix_left_handed: bool) {
    its.transform_3x3(&m.m, fix_left_handed);
}

/// `Eigen::Vector3f::normalized()`: no zero-length guard, exactly as upstream.
#[inline]
fn vnormalized(v: Vertex) -> Vertex {
    let n = v.norm();
    Vertex::new(v.x / n, v.y / n, v.z / n)
}

// ---------------------------------------------------------------------------
// Free `its_*` helpers over the triangle indices
// ---------------------------------------------------------------------------

/// Index of a vertex inside `triangle_indices`, or -1.
#[inline]
pub fn its_triangle_vertex_index(triangle_indices: &TriangleVertexIndices, vertex_idx: i32) -> i32 {
    if vertex_idx == triangle_indices[0] {
        0
    } else if vertex_idx == triangle_indices[1] {
        1
    } else if vertex_idx == triangle_indices[2] {
        2
    } else {
        -1
    }
}

/// `its_triangle_edge`: the `edge_idx`-th directed edge of a triangle.
#[inline]
pub fn its_triangle_edge(triangle_indices: &TriangleVertexIndices, edge_idx: usize) -> [i32; 2] {
    let next_edge_idx = if edge_idx == 2 { 0 } else { edge_idx + 1 };
    [triangle_indices[edge_idx], triangle_indices[next_edge_idx]]
}

/// Index of a directed edge inside a triangle, or -1.
#[inline]
pub fn its_triangle_edge_index(triangle_indices: &TriangleVertexIndices, triangle_edge: [i32; 2]) -> i32 {
    if triangle_edge[0] == triangle_indices[0] && triangle_edge[1] == triangle_indices[1] {
        0
    } else if triangle_edge[0] == triangle_indices[1] && triangle_edge[1] == triangle_indices[2] {
        1
    } else if triangle_edge[0] == triangle_indices[2] && triangle_edge[1] == triangle_indices[0] {
        2
    } else {
        -1
    }
}

/// Do two triangles reference the same three vertices (in either winding)?
pub fn its_triangle_vertex_the_same(a: &TriangleVertexIndices, b: &TriangleVertexIndices) -> bool {
    if a[0] == b[0] {
        (a[1] == b[1] && a[2] == b[2]) || (a[1] == b[2] && a[2] == b[1])
    } else if a[0] == b[1] {
        (a[1] == b[0] && a[2] == b[2]) || (a[1] == b[2] && a[2] == b[0])
    } else if a[0] == b[2] {
        (a[1] == b[0] && a[2] == b[1]) || (a[1] == b[1] && a[2] == b[0])
    } else {
        false
    }
}

#[inline]
pub fn its_triangle_vertices(its: &IndexedTriangleSet, face_id: usize) -> [Vertex; 3] {
    let f = &its.indices[face_id];
    [
        its.vertices[f[0] as usize],
        its.vertices[f[1] as usize],
        its.vertices[f[2] as usize],
    ]
}

#[inline]
pub fn its_unnormalized_normal(its: &IndexedTriangleSet, face_id: usize) -> Vertex {
    let tri = its_triangle_vertices(its, face_id);
    (tri[1] - tri[0]).cross(tri[2] - tri[0])
}

/// `face_normal(const stl_vertex vertex[3])`.
///
/// Upstream quirk, preserved: `face_normal()` already normalizes and
/// `face_normal_normalized()` normalizes the result a second time. Both are kept so that
/// call sites read the same as upstream (`TriangleMesh.hpp:329`).
#[inline]
pub fn face_normal(vertex: &[Vertex; 3]) -> Vertex {
    vnormalized((vertex[1] - vertex[0]).cross(vertex[2] - vertex[1]))
}

#[inline]
pub fn face_normal_normalized(vertex: &[Vertex; 3]) -> Vertex {
    vnormalized(face_normal(vertex))
}

#[inline]
pub fn its_face_normal(its: &IndexedTriangleSet, face: &TriangleVertexIndices) -> Vertex {
    let vertices = [
        its.vertices[face[0] as usize],
        its.vertices[face[1] as usize],
        its.vertices[face[2] as usize],
    ];
    face_normal_normalized(&vertices)
}

pub fn its_face_normals(its: &IndexedTriangleSet) -> Vec<Vertex> {
    its.indices.iter().map(|f| its_face_normal(its, f)).collect()
}

/// `bounding_box(const indexed_triangle_set&)`.
pub fn bounding_box(its: &IndexedTriangleSet) -> BoundingBoxf3 {
    if its.vertices.is_empty() {
        return BoundingBoxf3::new();
    }
    let mut bmin = its.vertices[0];
    let mut bmax = its.vertices[0];
    for p in &its.vertices {
        bmin = p.cwise_min(bmin);
        bmax = p.cwise_max(bmax);
    }
    BoundingBoxf3 {
        min: Vec3d::new(bmin.x as f64, bmin.y as f64, bmin.z as f64),
        max: Vec3d::new(bmax.x as f64, bmax.y as f64, bmax.z as f64),
        defined: true,
    }
}

/// `its_volume`: signed volume, summed over tetrahedra spanned from the first vertex.
pub fn its_volume(its: &IndexedTriangleSet) -> f32 {
    if its.is_empty() {
        return 0.0;
    }
    let p0 = its.vertices[0];
    let mut volume = 0.0f32;
    for i in 0..its.indices.len() {
        // Do a dot product to get the distance from the point to the plane.
        let triangle = its_triangle_vertices(its, i);
        let u = triangle[1] - triangle[0];
        let v = triangle[2] - triangle[0];
        let c = u.cross(v);
        let normal = vnormalized(c);
        let area = 0.5 * c.norm();
        let height = normal.dot(triangle[0] - p0);
        volume += (area * height) / 3.0;
    }
    volume
}

pub fn its_average_edge_length(its: &IndexedTriangleSet) -> f32 {
    if its.indices.is_empty() {
        return 0.0;
    }
    let mut edge_length = 0.0f64;
    for i in 0..its.indices.len() {
        let v = its_triangle_vertices(its, i);
        edge_length += (v[1] - v[0]).norm_f64() + (v[2] - v[0]).norm_f64() + (v[1] - v[2]).norm_f64();
    }
    (edge_length / (3 * its.indices.len()) as f64) as f32
}

/// `its_flip_triangles`: swap vertices 1 and 2, negating the volume.
pub fn its_flip_triangles(its: &mut IndexedTriangleSet) {
    for face in &mut its.indices {
        face.swap(1, 2);
    }
}

/// `its_reverse_all_facets`: swaps vertices 0 and 1 (not 1 and 2 like `its_flip_triangles`).
pub fn its_reverse_all_facets(its: &mut IndexedTriangleSet) {
    for face in &mut its.indices {
        face.swap(0, 1);
    }
}

/// `its_merge(A, B)`.
pub fn its_merge(a: &mut IndexedTriangleSet, b: &IndexedTriangleSet) {
    let n = a.vertices.len() as i32;
    let n_f = a.indices.len();
    a.vertices.extend_from_slice(&b.vertices);
    a.indices.extend_from_slice(&b.indices);
    for face in &mut a.indices[n_f..] {
        face[0] += n;
        face[1] += n;
        face[2] += n;
    }
    a.properties.resize(a.indices.len(), Default::default());
}

/// `its_merge(A, const std::vector<Vec3f>&)`: append a loose triangle soup.
///
/// Deviation: upstream emits a face for every third vertex regardless of whether the
/// input length is a multiple of 3, so a trailing partial triangle references vertices
/// past the end of the array. A trailing partial triangle is dropped here.
pub fn its_merge_triangles(a: &mut IndexedTriangleSet, triangles: &[Vertex]) {
    let offs = a.vertices.len();
    a.vertices.extend_from_slice(triangles);
    a.indices.reserve(a.vertices.len() / 3);
    let mut i = offs as i32;
    while (i as usize) + 3 <= a.vertices.len() {
        a.indices.push([i, i + 1, i + 2]);
        i += 3;
    }
    a.properties.resize(a.indices.len(), Default::default());
}

/// `its_merge_vertices`: merge duplicate vertices, return the number removed.
///
/// Happily creates non-manifolds if more than two faces share the same vertex position
/// or more than two faces share the same edge position — as upstream.
pub fn its_merge_vertices(its: &mut IndexedTriangleSet, shrink_to_fit: bool) -> i32 {
    // 1) Sort indices to vertices lexicographically by coordinates AND vertex index.
    let mut sorted: Vec<i32> = (0..its.vertices.len() as i32).collect();
    sorted.sort_by(|&il, &ir| {
        let l = its.vertices[il as usize];
        let r = its.vertices[ir as usize];
        l.x.partial_cmp(&r.x)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| l.y.partial_cmp(&r.y).unwrap_or(std::cmp::Ordering::Equal))
            .then_with(|| l.z.partial_cmp(&r.z).unwrap_or(std::cmp::Ordering::Equal))
            .then(il.cmp(&ir))
    });

    // 2) Map duplicate vertices to the one with the lowest vertex index.
    let mut map_vertices: Vec<i32> = vec![-1; its.vertices.len()];
    let mut i = 0usize;
    while i < sorted.len() {
        let u = sorted[i];
        let p = its.vertices[u as usize];
        let mut j = i + 1;
        while j < sorted.len() {
            let v = sorted[j];
            if its.vertices[v as usize] != p {
                break;
            }
            debug_assert!(v > u);
            map_vertices[v as usize] = u;
            j += 1;
        }
        i = j;
    }

    // 3) Shrink its.vertices, update map_vertices with the new vertex indices.
    let mut k = 0i32;
    for i in 0..its.vertices.len() {
        if map_vertices[i] == -1 {
            map_vertices[i] = k;
            if (k as usize) < i {
                its.vertices[k as usize] = its.vertices[i];
            }
            k += 1;
        } else {
            debug_assert!(map_vertices[i] < i as i32);
            map_vertices[i] = map_vertices[map_vertices[i] as usize];
        }
    }

    let num_erased = its.vertices.len() as i32 - k;
    if num_erased != 0 {
        its.vertices.truncate(k as usize);
        for face in &mut its.indices {
            for i in 0..3 {
                face[i] = map_vertices[face[i] as usize];
            }
        }
        if shrink_to_fit {
            its.vertices.shrink_to_fit();
        }
    }
    num_erased
}

/// `its_remove_degenerate_faces`.
pub fn its_remove_degenerate_faces(its: &mut IndexedTriangleSet, shrink_to_fit: bool) -> i32 {
    let keep: Vec<bool> = its
        .indices
        .iter()
        .map(|f| !(f[0] == f[1] || f[0] == f[2] || f[1] == f[2]))
        .collect();
    let removed = keep.iter().filter(|&&k| !k).count() as i32;
    if removed != 0 {
        let mut it = keep.iter();
        its.indices.retain(|_| *it.next().unwrap());
        if its.properties.len() == keep.len() {
            let mut it = keep.iter();
            its.properties.retain(|_| *it.next().unwrap());
        }
        if shrink_to_fit {
            its.indices.shrink_to_fit();
        }
    }
    removed
}

/// `its_compactify_vertices`: drop vertices no face references.
pub fn its_compactify_vertices(its: &mut IndexedTriangleSet, shrink_to_fit: bool) -> i32 {
    // First used to mark referenced vertices, later to map old to new vertex index.
    let mut vertex_map: Vec<i32> = vec![0; its.vertices.len()];
    for face in &its.indices {
        for i in 0..3 {
            vertex_map[face[i] as usize] = 1;
        }
    }
    let mut last = 0i32;
    #[allow(clippy::needless_range_loop)]
    for i in 0..vertex_map.len() {
        if vertex_map[i] != 0 {
            if (last as usize) < i {
                its.vertices[last as usize] = its.vertices[i];
            }
            vertex_map[i] = last;
            last += 1;
        }
    }
    let removed = its.vertices.len() as i32 - last;
    if removed != 0 {
        its.vertices.truncate(last as usize);
        for face in &mut its.indices {
            for slot in face.iter_mut() {
                *slot = vertex_map[*slot as usize];
            }
        }
        if shrink_to_fit {
            its.vertices.shrink_to_fit();
        }
    }
    removed
}

pub fn its_shrink_to_fit(its: &mut IndexedTriangleSet) {
    its.indices.shrink_to_fit();
    its.vertices.shrink_to_fit();
}

/// For convex hull calculation: transform the mesh, trim it by the Z plane and collect all
/// vertices at or above it. Duplicate points are produced on purpose.
pub fn its_collect_mesh_projection_points_above(
    its: &IndexedTriangleSet,
    transform_fn: &dyn Fn(Vertex) -> Vertex,
    z: f32,
    all_pts: &mut Points,
) {
    all_pts.reserve(its.indices.len() * 3);
    // scaled<coord_t>(float): a float division by float(SCALING_FACTOR), then truncation.
    let scaled = |v: f32| -> CoordT { (v / scaling_factor() as f32) as CoordT };
    for tri in &its.indices {
        let pts = [
            transform_fn(its.vertices[tri[0] as usize]),
            transform_fn(its.vertices[tri[1] as usize]),
            transform_fn(its.vertices[tri[2] as usize]),
        ];
        let mut iprev = 2usize;
        for iedge in 0..3usize {
            let p1 = pts[iprev];
            let p2 = pts[iedge];
            if (p1.z < z && p2.z > z) || (p2.z < z && p1.z > z) {
                // Edge crosses the z plane. Calculate the intersection point with the plane.
                let t = (z - p1.z) / (p2.z - p1.z);
                all_pts.push(Point::new(
                    scaled(p1.x + (p2.x - p1.x) * t),
                    scaled(p1.y + (p2.y - p1.y) * t),
                ));
            }
            if p2.z >= z {
                all_pts.push(Point::new(scaled(p2.x), scaled(p2.y)));
            }
            iprev = iedge;
        }
    }
}

// ---------------------------------------------------------------------------
// Face connectivity
// ---------------------------------------------------------------------------

/// `VertexFaceIndex`: index of the face indices incident with a vertex index.
#[derive(Clone, Debug, Default)]
pub struct VertexFaceIndex {
    vertex_to_face_start: Vec<usize>,
    vertex_faces_all: Vec<usize>,
}

impl VertexFaceIndex {
    pub fn new(its: &IndexedTriangleSet) -> Self {
        let mut out = VertexFaceIndex::default();
        out.create(its);
        out
    }

    pub fn create(&mut self, its: &IndexedTriangleSet) {
        self.vertex_to_face_start = vec![0; its.vertices.len() + 1];
        // 1) Calculate vertex incidence by scatter.
        for face in &its.indices {
            self.vertex_to_face_start[face[0] as usize + 1] += 1;
            self.vertex_to_face_start[face[1] as usize + 1] += 1;
            self.vertex_to_face_start[face[2] as usize + 1] += 1;
        }
        // 2) Prefix sum to calculate offsets into vertex_faces_all.
        for i in 2..self.vertex_to_face_start.len() {
            self.vertex_to_face_start[i] += self.vertex_to_face_start[i - 1];
        }
        // 3) Scatter indices of faces incident to a vertex into vertex_faces_all.
        self.vertex_faces_all = vec![0; *self.vertex_to_face_start.last().unwrap()];
        for (face_idx, face) in its.indices.iter().enumerate() {
            for &vi in face.iter() {
                let slot = self.vertex_to_face_start[vi as usize];
                self.vertex_faces_all[slot] = face_idx;
                self.vertex_to_face_start[vi as usize] += 1;
            }
        }
        // 4) The previous loop modified vertex_to_face_start. Revert the change.
        for i in (1..self.vertex_to_face_start.len()).rev() {
            self.vertex_to_face_start[i] = self.vertex_to_face_start[i - 1];
        }
        self.vertex_to_face_start[0] = 0;
    }

    pub fn clear(&mut self) {
        self.vertex_to_face_start.clear();
        self.vertex_faces_all.clear();
    }

    /// Face indices incident with `vertex_id`.
    #[inline]
    pub fn faces(&self, vertex_id: usize) -> &[usize] {
        &self.vertex_faces_all[self.vertex_to_face_start[vertex_id]..self.vertex_to_face_start[vertex_id + 1]]
    }

    #[inline]
    pub fn count(&self, vertex_id: usize) -> usize {
        self.vertex_to_face_start[vertex_id + 1] - self.vertex_to_face_start[vertex_id]
    }
}

/// `create_face_neighbors_index`: for each face, the neighbor face across each of its
/// three edges, or -1. Face orientations are ignored.
///
/// Deviation: upstream runs this under `execution::for_each`, where the per-face writes
/// into *other* faces' neighbor slots race. It is run in face order here, which is what
/// `create_face_neighbors_index(ex_seq, ...)` — i.e. `its_face_neighbors` — does, and it
/// makes the result deterministic.
pub fn its_face_neighbors(its: &IndexedTriangleSet) -> Vec<Vec3i32> {
    let indices = &its.indices;
    if indices.is_empty() {
        return Vec::new();
    }
    debug_assert!(!its.vertices.is_empty());

    let vertex_triangles = VertexFaceIndex::new(its);
    const NO_VALUE: i32 = -1;
    let mut neighbors: Vec<Vec3i32> = vec![Vec3i32::new(NO_VALUE, NO_VALUE, NO_VALUE); indices.len()];

    for face_idx in 0..indices.len() {
        let triangle_indices = indices[face_idx];
        for edge_index in 0..3usize {
            if neighbors[face_idx][edge_index] != NO_VALUE {
                // This edge already has a neighbor assigned.
                continue;
            }
            let edge_indices = its_triangle_edge(&triangle_indices, edge_index);
            for &other_face in vertex_triangles.faces(edge_indices[0] as usize) {
                if other_face <= face_idx {
                    continue;
                }
                let face_indices = indices[other_face];
                let vertex_index = its_triangle_vertex_index(&face_indices, edge_indices[1]);
                // Does NOT contain the second vertex?
                if vertex_index < 0 {
                    continue;
                }
                // Has NOT the opposite direction?
                if edge_indices[0] != face_indices[(vertex_index as usize + 1) % 3] {
                    continue;
                }
                // If this neighbor has already been marked, skip it.
                if neighbors[other_face][vertex_index as usize] != NO_VALUE {
                    continue;
                }
                neighbors[face_idx][edge_index] = other_face as i32;
                neighbors[other_face][vertex_index as usize] = face_idx as i32;
                break;
            }
        }
    }

    neighbors
}

/// `its_face_neighbors_par` — same result; upstream only differs in the execution policy.
pub fn its_face_neighbors_par(its: &IndexedTriangleSet) -> Vec<Vec3i32> {
    its_face_neighbors(its)
}

/// `EdgeToFace`: a mapping from a triangle edge to a face.
#[derive(Clone, Copy, Debug, Default)]
struct EdgeToFace {
    /// Index of the 1st vertex of the triangle edge; `vertex_low <= vertex_high`.
    vertex_low: i32,
    /// Index of the 2nd vertex of the triangle edge.
    vertex_high: i32,
    /// Index of a triangular face.
    face: i32,
    /// Index of the edge in the face, 1 based. Negative if the edge was stored reversed.
    face_edge: i32,
}

impl EdgeToFace {
    #[inline]
    fn same_edge(&self, other: &EdgeToFace) -> bool {
        self.vertex_low == other.vertex_low && self.vertex_high == other.vertex_high
    }
}

fn create_edge_map(
    its: &IndexedTriangleSet,
    face_filter: &dyn Fn(u32) -> bool,
    throw_on_cancel: &dyn Fn(),
) -> Vec<EdgeToFace> {
    let mut edges_map: Vec<EdgeToFace> = Vec::with_capacity(its.indices.len() * 3);
    for facet_idx in 0..its.indices.len() as u32 {
        if face_filter(facet_idx) {
            for i in 0..3usize {
                let mut e2f = EdgeToFace {
                    vertex_low: its.indices[facet_idx as usize][i],
                    vertex_high: its.indices[facet_idx as usize][(i + 1) % 3],
                    face: facet_idx as i32,
                    // 1 based indexing, to always be strictly positive.
                    face_edge: i as i32 + 1,
                };
                if e2f.vertex_low > e2f.vertex_high {
                    // Sort the vertices, and make the face_edge negative to flag a flipped edge.
                    std::mem::swap(&mut e2f.vertex_low, &mut e2f.vertex_high);
                    e2f.face_edge = -e2f.face_edge;
                }
                edges_map.push(e2f);
            }
        }
    }
    throw_on_cancel();
    // std::sort is not stable; sort_unstable_by matches it, and the comparator only
    // orders by the vertex pair exactly as upstream's operator<.
    edges_map.sort_unstable_by_key(|e| (e.vertex_low, e.vertex_high));
    edges_map
}

fn its_face_edge_ids_impl(
    its: &IndexedTriangleSet,
    face_filter: &dyn Fn(u32) -> bool,
    throw_on_cancel: &dyn Fn(),
) -> Vec<Vec3i32> {
    let mut out: Vec<Vec3i32> = vec![Vec3i32::new(-1, -1, -1); its.indices.len()];

    let mut edges_map = create_edge_map(its, face_filter, throw_on_cancel);

    // Assign a unique common edge id to touching triangle edges.
    let mut num_edges: i32 = 0;
    for i in 0..edges_map.len() {
        let edge_i = edges_map[i];
        if edge_i.face == -1 {
            // This edge has been connected to some neighbor already.
            continue;
        }
        // Unconnected edge. Find its neighbor with the correct orientation.
        let mut j = i + 1;
        let mut found = false;
        while j < edges_map.len() && edge_i.same_edge(&edges_map[j]) {
            if edge_i.face_edge * edges_map[j].face_edge < 0 && edges_map[j].face != -1 {
                // Faces touching with opposite oriented edges, neither edge connected yet.
                found = true;
                break;
            }
            j += 1;
        }
        if !found {
            // admesh can assign the same edge ID to more than two facets (which is still
            // topologically correct), so search for a duplicate of this edge in the same
            // orientation too.
            j = i + 1;
            while j < edges_map.len() && edge_i.same_edge(&edges_map[j]) {
                if edges_map[j].face != -1 {
                    found = true;
                    break;
                }
                j += 1;
            }
        }
        // Assign an edge index to the 1st face.
        out[edge_i.face as usize][edge_i.face_edge.unsigned_abs() as usize - 1] = num_edges;
        if found {
            let edge_j = edges_map[j];
            out[edge_j.face as usize][edge_j.face_edge.unsigned_abs() as usize - 1] = num_edges;
            // Mark the edge as connected.
            edges_map[j].face = -1;
        }
        num_edges += 1;
        if (i & 0x0ffff) == 0 {
            throw_on_cancel();
        }
    }

    out
}

/// Map from a face edge to a unique edge identifier, or -1 if no neighbor exists.
/// Two neighbor faces share a unique edge identifier even if they are flipped.
pub fn its_face_edge_ids(its: &IndexedTriangleSet) -> Vec<Vec3i32> {
    its_face_edge_ids_impl(its, &|_| true, &|| {})
}

pub fn its_face_edge_ids_cancellable(its: &IndexedTriangleSet, throw_on_cancel: &dyn Fn()) -> Vec<Vec3i32> {
    its_face_edge_ids_impl(its, &|_| true, throw_on_cancel)
}

pub fn its_face_edge_ids_masked(its: &IndexedTriangleSet, face_mask: &[bool]) -> Vec<Vec3i32> {
    its_face_edge_ids_impl(its, &|idx| face_mask[idx as usize], &|| {})
}

/// Having the face neighbors available, assign unique edge IDs to face edges for chaining
/// of polygons over slices. Returns the ids and the total number of edges assigned
/// (upstream's `int *num_edges` out parameter).
pub fn its_face_edge_ids_from_neighbors(
    its: &IndexedTriangleSet,
    face_neighbors: &[Vec3i32],
    assign_unbound_edges: bool,
) -> (Vec<Vec3i32>, i32) {
    // Upstream leaves `out` uninitialized; every slot is written by the loop below.
    let mut out: Vec<Vec3i32> = vec![Vec3i32::new(0, 0, 0); face_neighbors.len()];
    let mut last_edge_id = 0i32;
    for i in 0..face_neighbors.len() as i32 {
        let triangle = its.indices[i as usize];
        let neighbors = face_neighbors[i as usize];
        for j in 0..3usize {
            let n = neighbors[j];
            if n > i {
                let triangle2 = its.indices[n as usize];
                let edge_id = last_edge_id;
                last_edge_id += 1;
                let e = its_triangle_edge(&triangle, j);
                // First find an edge with the opposite orientation.
                let mut k = its_triangle_edge_index(&triangle2, [e[1], e[0]]);
                if k == -1 {
                    // Then an edge with the same orientation (the neighbor may be flipped).
                    k = its_triangle_edge_index(&triangle2, [e[0], e[1]]);
                }
                debug_assert!(k >= 0);
                out[i as usize][j] = edge_id;
                out[n as usize][k as usize] = edge_id;
            } else if n == -1 {
                out[i as usize][j] = if assign_unbound_edges {
                    let id = last_edge_id;
                    last_edge_id += 1;
                    id
                } else {
                    -1
                };
            } else {
                // A triangle shall never be its own neighbor.
                debug_assert!(n < i);
                // The neighbor will assign us an edge ID in a later iteration.
            }
        }
    }
    (out, last_edge_id)
}

/// Number of unconnected face edges. There should be none in a manifold mesh.
pub fn its_num_open_edges_neighbors(face_neighbors: &[Vec3i32]) -> usize {
    let mut num_open_edges = 0usize;
    for neighbors in face_neighbors {
        for i in 0..3 {
            if neighbors[i] < 0 {
                num_open_edges += 1;
            }
        }
    }
    num_open_edges
}

pub fn its_num_open_edges(its: &IndexedTriangleSet) -> usize {
    its_num_open_edges_neighbors(&its_face_neighbors(its))
}

// ---------------------------------------------------------------------------
// Splitting (upstream MeshSplitImpl.hpp)
// ---------------------------------------------------------------------------

/// `meshsplit_detail::NeighborVisitor`: discovers connected patches of facets one by one.
struct NeighborVisitor<'a> {
    neighbor_index: &'a [Vec3i32],
    visited: Vec<bool>,
    facestack: Vec<usize>,
    /// Last face visited.
    seed: usize,
}

impl<'a> NeighborVisitor<'a> {
    fn new(num_faces: usize, neighbor_index: &'a [Vec3i32]) -> Self {
        NeighborVisitor {
            neighbor_index,
            visited: vec![false; num_faces],
            facestack: Vec::with_capacity(num_faces),
            seed: 0,
        }
    }

    /// Visit the next patch. `visitor` returns `false` to abort the traversal early.
    fn visit(&mut self, visitor: &mut dyn FnMut(usize) -> bool) {
        // Find the next unvisited facet and push its index.
        let Some(off) = self.visited[self.seed..].iter().position(|&v| !v) else {
            self.seed = self.visited.len();
            return;
        };
        self.seed += off;
        // Skip this element in the next round.
        let idx = self.seed;
        self.seed += 1;
        if !visitor(idx) {
            return;
        }
        self.facestack.push(idx);
        self.visited[idx] = true;
        while let Some(facet_idx) = self.facestack.pop() {
            for i in 0..3usize {
                let neighbor_idx = self.neighbor_index[facet_idx][i];
                debug_assert!(neighbor_idx < self.visited.len() as i32);
                if neighbor_idx >= 0 && !self.visited[neighbor_idx as usize] {
                    if !visitor(neighbor_idx as usize) {
                        return;
                    }
                    self.visited[neighbor_idx as usize] = true;
                    self.facestack.push(neighbor_idx as usize);
                }
            }
        }
    }
}

/// `its_split(const indexed_triangle_set&)`: split a mesh into its connected patches.
pub fn its_split(its: &IndexedTriangleSet) -> Vec<IndexedTriangleSet> {
    let neighbors = its_face_neighbors(its);
    its_split_with(its, &neighbors)
}

/// `its_split(const indexed_triangle_set&, std::vector<Vec3i32>&)`.
pub fn its_split_with(its: &IndexedTriangleSet, face_neighbors: &[Vec3i32]) -> Vec<IndexedTriangleSet> {
    #[derive(Clone, Copy)]
    struct VertexConv {
        part_id: usize,
        vertex_image: usize,
    }
    let mut vidx_conv = vec![
        VertexConv {
            part_id: usize::MAX,
            vertex_image: 0,
        };
        its.vertices.len()
    ];

    let mut visitor = NeighborVisitor::new(its.indices.len(), face_neighbors);
    let mut out: Vec<IndexedTriangleSet> = Vec::with_capacity(3);
    let mut facets: Vec<usize> = Vec::new();
    let mut part_id = 0usize;
    loop {
        // Collect all faces of the next patch.
        facets.clear();
        visitor.visit(&mut |idx| {
            facets.push(idx);
            true
        });
        if facets.is_empty() {
            break;
        }

        // Create a new mesh for the part that was just split off.
        let mut mesh = IndexedTriangleSet::default();
        mesh.indices.reserve(facets.len());
        mesh.vertices
            .reserve(std::cmp::min(facets.len() * 3, its.vertices.len()));

        for &face_id in &facets {
            let face = its.indices[face_id];
            let mut new_face = [0i32; 3];
            for v in 0..3usize {
                let vi = face[v] as usize;
                if vidx_conv[vi].part_id != part_id {
                    vidx_conv[vi] = VertexConv {
                        part_id,
                        vertex_image: mesh.vertices.len(),
                    };
                    mesh.vertices.push(its.vertices[vi]);
                }
                new_face[v] = vidx_conv[vi].vertex_image as i32;
            }
            mesh.indices.push(new_face);
        }
        mesh.properties.resize(mesh.indices.len(), Default::default());

        out.push(mesh);
        part_id += 1;
    }
    out
}

/// Number of disconnected patches (faces are connected if they share an edge).
pub fn its_number_of_patches(its: &IndexedTriangleSet) -> usize {
    let neighbors = its_face_neighbors(its);
    its_number_of_patches_with(its, &neighbors)
}

pub fn its_number_of_patches_with(its: &IndexedTriangleSet, face_neighbors: &[Vec3i32]) -> usize {
    let mut visitor = NeighborVisitor::new(its.indices.len(), face_neighbors);
    let mut num_patches = 0usize;
    loop {
        let mut has_some = false;
        // Traverse the patch fully.
        visitor.visit(&mut |_| {
            has_some = true;
            true
        });
        if !has_some {
            break;
        }
        num_patches += 1;
    }
    num_patches
}

/// Same as `its_number_of_patches(its) > 1`, but faster.
pub fn its_is_splittable(its: &IndexedTriangleSet) -> bool {
    let neighbors = its_face_neighbors(its);
    its_is_splittable_with(its, &neighbors)
}

pub fn its_is_splittable_with(its: &IndexedTriangleSet, face_neighbors: &[Vec3i32]) -> bool {
    let mut visitor = NeighborVisitor::new(its.indices.len(), face_neighbors);
    let mut has_some = false;
    let mut has_some2 = false;
    // Traverse the 1st patch fully.
    visitor.visit(&mut |_| {
        has_some = true;
        true
    });
    if has_some {
        // Just check whether there is any face of the 2nd patch.
        visitor.visit(&mut |_| {
            has_some2 = true;
            false
        });
    }
    has_some && has_some2
}

// ---------------------------------------------------------------------------
// Mesh generators (only the ones the headless pipeline and the tests use)
// ---------------------------------------------------------------------------

/// `its_make_cube`.
pub fn its_make_cube(xd: f64, yd: f64, zd: f64) -> IndexedTriangleSet {
    let (x, y, z) = (xd as f32, yd as f32, zd as f32);
    IndexedTriangleSet::new(
        vec![
            [0, 1, 2],
            [0, 2, 3],
            [4, 5, 6],
            [4, 6, 7],
            [0, 4, 7],
            [0, 7, 1],
            [1, 7, 6],
            [1, 6, 2],
            [2, 6, 5],
            [2, 5, 3],
            [4, 0, 3],
            [4, 3, 5],
        ],
        vec![
            Vertex::new(x, y, 0.0),
            Vertex::new(x, 0.0, 0.0),
            Vertex::new(0.0, 0.0, 0.0),
            Vertex::new(0.0, y, 0.0),
            Vertex::new(x, y, z),
            Vertex::new(0.0, y, z),
            Vertex::new(0.0, 0.0, z),
            Vertex::new(x, 0.0, z),
        ],
    )
}

/// `its_make_prism`.
pub fn its_make_prism(width: f32, length: f32, height: f32) -> IndexedTriangleSet {
    // We need two upward facing triangles.
    let (x, y) = (width / 2.0, length / 2.0);
    IndexedTriangleSet::new(
        vec![
            [0, 1, 2], // side 1
            [4, 3, 5], // side 2
            [1, 4, 2],
            [2, 4, 5], // roof 1
            [0, 2, 5],
            [0, 5, 3], // roof 2
            [3, 4, 1],
            [3, 1, 0], // bottom
        ],
        vec![
            Vertex::new(-x, -y, 0.0),
            Vertex::new(x, -y, 0.0),
            Vertex::new(0.0, -y, height),
            Vertex::new(-x, y, 0.0),
            Vertex::new(x, y, 0.0),
            Vertex::new(0.0, y, height),
        ],
    )
}

/// `its_make_pyramid`.
pub fn its_make_pyramid(base: f32, height: f32) -> IndexedTriangleSet {
    let a = base / 2.0;
    IndexedTriangleSet::new(
        vec![[0, 1, 2], [0, 2, 3], [0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]],
        vec![
            Vertex::new(-a, -a, 0.0),
            Vertex::new(a, -a, 0.0),
            Vertex::new(a, a, 0.0),
            Vertex::new(-a, a, 0.0),
            Vertex::new(0.0, 0.0, height),
        ],
    )
}

/// `its_make_cylinder`: a cylinder standing on Z=0. `fa` is the angle step in radians.
pub fn its_make_cylinder(r: f64, h: f64, fa: f64) -> IndexedTriangleSet {
    let n_steps = (2.0 * std::f64::consts::PI / fa).ceil() as usize;
    let angle_step = 2.0 * std::f64::consts::PI / n_steps as f64;

    let mut vertices: Vec<Vertex> = Vec::with_capacity(2 * n_steps + 2);
    let mut facets: Vec<TriangleVertexIndices> = Vec::with_capacity(4 * n_steps);

    // 2 special vertices, top and bottom center; the rest are relative to these.
    vertices.push(Vertex::new(0.0, 0.0, 0.0));
    vertices.push(Vertex::new(0.0, 0.0, h as f32));

    // Rotation2Df(0) * (0, r).
    vertices.push(Vertex::new(0.0, r as f32, 0.0));
    vertices.push(Vertex::new(0.0, r as f32, h as f32));
    for i in 1..n_steps {
        // Rotation2Df(a) * (0, r) == (-sin(a) * r, cos(a) * r)
        let a = (angle_step * i as f64) as f32;
        let px = -a.sin() * r as f32;
        let py = a.cos() * r as f32;
        vertices.push(Vertex::new(px, py, 0.0));
        vertices.push(Vertex::new(px, py, h as f32));
        let id = vertices.len() as i32 - 1;
        facets.push([0, id - 1, id - 3]); // top
        facets.push([id, 1, id - 2]); // bottom
        facets.push([id, id - 2, id - 3]); // upper-right of side
        facets.push([id, id - 3, id - 1]); // bottom-left of side
    }
    // Connect the last set of vertices with the first.
    let id = vertices.len() as i32 - 1;
    facets.push([0, 2, id - 1]);
    facets.push([3, 1, id]);
    facets.push([id, 2, 3]);
    facets.push([id, id - 1, 2]);

    IndexedTriangleSet::new(facets, vertices)
}

/// `its_make_sphere`: a sphere centered on the origin. `fa` is the angle step in radians.
pub fn its_make_sphere(radius: f64, fa: f64) -> IndexedTriangleSet {
    use std::f64::consts::PI;
    let sector_count = (2.0 * PI / fa).ceil() as i32;
    let stack_count = (PI / fa).ceil() as i32;
    let sector_step = (2.0 * PI / sector_count as f64) as f32;
    let stack_step = (PI / stack_count as f64) as f32;

    let mut vertices: Vec<Vertex> =
        Vec::with_capacity(((stack_count - 1) * sector_count + 2).max(0) as usize);
    for i in 0..=stack_count {
        // from pi/2 to -pi/2
        let stack_angle = 0.5 * PI - stack_step as f64 * i as f64;
        let xy = radius * stack_angle.cos();
        let z = radius * stack_angle.sin();
        if i == 0 || i == stack_count {
            vertices.push(Vertex::new(xy as f32, 0.0, z as f32));
        } else {
            for j in 0..sector_count {
                // from 0 to 2pi
                let sector_angle = sector_step as f64 * j as f64;
                vertices.push(Vertex::from_f64([
                    xy * sector_angle.cos(),
                    xy * sector_angle.sin(),
                    z,
                ]));
            }
        }
    }

    let mut facets: Vec<TriangleVertexIndices> =
        Vec::with_capacity((2 * (stack_count - 1) * sector_count).max(0) as usize);
    for i in 0..stack_count {
        // Beginning of the current stack.
        let mut k1 = if i == 0 { 0 } else { 1 + (i - 1) * sector_count };
        let k1_first = k1;
        // Beginning of the next stack.
        let mut k2 = if i == 0 { 1 } else { k1 + sector_count };
        let k2_first = k2;
        for j in 0..sector_count {
            // 2 triangles per sector excluding the first and last stacks.
            let mut k1_next = k1;
            let mut k2_next = k2;
            if i != 0 {
                k1_next = if j + 1 == sector_count { k1_first } else { k1 + 1 };
                facets.push([k1, k2, k1_next]);
            }
            if i + 1 != stack_count {
                k2_next = if j + 1 == sector_count { k2_first } else { k2 + 1 };
                facets.push([k1_next, k2, k2_next]);
            }
            k1 = k1_next;
            k2 = k2_next;
        }
    }

    IndexedTriangleSet::new(facets, vertices)
}

// ---------------------------------------------------------------------------
// STL output at the indexed_triangle_set level
// ---------------------------------------------------------------------------

/// `its_write_stl_ascii`.
pub fn its_write_stl_ascii(
    path: impl AsRef<std::path::Path>,
    label: &str,
    its: &IndexedTriangleSet,
) -> Result<(), SlicingError> {
    use std::io::Write;
    let file = std::fs::File::create(path)?;
    let mut w = std::io::BufWriter::new(file);
    let e8 = slic3r_admesh::stl_io::format_c_e8_space;
    writeln!(w, "solid  {label}")?;
    for face in &its.indices {
        let vertex = [
            its.vertices[face[0] as usize],
            its.vertices[face[1] as usize],
            its.vertices[face[2] as usize],
        ];
        let normal = face_normal(&vertex);
        writeln!(
            w,
            "  facet normal {} {} {}",
            e8(normal.x),
            e8(normal.y),
            e8(normal.z)
        )?;
        writeln!(w, "    outer loop")?;
        for v in &vertex {
            writeln!(w, "      vertex {} {} {}", e8(v.x), e8(v.y), e8(v.z))?;
        }
        writeln!(w, "    endloop")?;
        writeln!(w, "  endfacet")?;
    }
    writeln!(w, "endsolid  {label}")?;
    w.flush()?;
    Ok(())
}

/// `its_write_stl_binary`. Little-endian only, like the admesh writer.
pub fn its_write_stl_binary(
    path: impl AsRef<std::path::Path>,
    label: &str,
    its: &IndexedTriangleSet,
) -> Result<(), SlicingError> {
    use std::io::Write;
    let file = std::fs::File::create(path)?;
    let mut w = std::io::BufWriter::new(file);

    let mut header = [0u8; 80];
    let bytes = label.as_bytes();
    let n = std::cmp::min(bytes.len(), 80);
    header[..n].copy_from_slice(&bytes[..n]);
    w.write_all(&header)?;

    let nfaces = its.indices.len() as u32;
    w.write_all(&nfaces.to_le_bytes())?;

    for face in &its.indices {
        let vertex = [
            its.vertices[face[0] as usize],
            its.vertices[face[1] as usize],
            its.vertices[face[2] as usize],
        ];
        let normal = face_normal(&vertex);
        let facet = slic3r_admesh::Facet::new(normal, vertex);
        w.write_all(&facet.to_le_bytes())?;
    }
    w.flush()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    // Ported from tests/libslic3r/test_indexed_triangle_set.cpp.
    // The Quadric-edge-collapse and AABB-tree cases are skipped: neither
    // QuadricEdgeCollapse.cpp nor AABBTreeIndirect.hpp is ported.

    #[test]
    fn split_empty_mesh() {
        let its = IndexedTriangleSet::default();
        let res = its_split(&its);
        assert!(res.is_empty());
    }

    #[test]
    fn split_simple_mesh_one_part() {
        let cube = its_make_cube(10.0, 10.0, 10.0);
        let res = its_split(&cube);
        assert_eq!(res.len(), 1);
        assert_eq!(res[0].indices.len(), cube.indices.len());
        assert_eq!(res[0].vertices.len(), cube.vertices.len());
    }

    #[test]
    fn split_two_non_watertight_meshes() {
        let mut cube1 = its_make_cube(10.0, 10.0, 10.0);
        cube1.indices.pop();
        cube1.properties.pop();
        let mut cube2 = cube1.clone();

        cube1.translate(Vertex::new(-5.0, 0.0, 0.0));
        cube2.translate(Vertex::new(5.0, 0.0, 0.0));

        its_merge(&mut cube1, &cube2);

        let res = its_split(&cube1);
        assert_eq!(res.len(), 2);
        assert_eq!(res[0].indices.len(), res[1].indices.len());
        assert_eq!(res[0].indices.len(), cube2.indices.len());
        assert_eq!(res[0].vertices.len(), res[1].vertices.len());
        assert_eq!(res[0].vertices.len(), cube2.vertices.len());
    }

    #[test]
    fn split_non_manifold_mesh() {
        let mut cube = its_make_cube(10.0, 10.0, 10.0);
        let mut cube_low = cube.clone();

        cube_low.translate(Vertex::new(10.0, 10.0, 10.0));
        its_merge(&mut cube, &cube_low);
        its_merge_vertices(&mut cube, true);

        let res = its_split(&cube);
        assert_eq!(res.len(), 2);
        assert_eq!(res[0].indices.len(), res[1].indices.len());
        assert_eq!(res[0].indices.len(), cube_low.indices.len());
        assert_eq!(res[0].vertices.len(), res[1].vertices.len());
        assert_eq!(res[0].vertices.len(), cube_low.vertices.len());
    }

    #[test]
    fn split_two_watertight_meshes() {
        use std::f64::consts::PI;
        let mut sphere1 = its_make_sphere(10.0, 2.0 * PI / 200.0);
        let mut sphere2 = sphere1.clone();

        sphere1.translate(Vertex::new(-5.0, 0.0, 0.0));
        sphere2.translate(Vertex::new(5.0, 0.0, 0.0));

        its_merge(&mut sphere1, &sphere2);

        let res = its_split(&sphere1);
        assert_eq!(res.len(), 2);
        assert_eq!(res[0].indices.len(), res[1].indices.len());
        assert_eq!(res[0].indices.len(), sphere2.indices.len());
        assert_eq!(res[0].vertices.len(), res[1].vertices.len());
        assert_eq!(res[0].vertices.len(), sphere2.vertices.len());
    }

    #[test]
    fn cube_stats_and_volume() {
        let mesh = TriangleMesh::from_its(its_make_cube(20.0, 20.0, 20.0));
        assert_eq!(mesh.facets_count(), 12);
        assert_eq!(mesh.stats().number_of_parts, 1);
        assert_eq!(mesh.stats().open_edges, 0);
        assert!((mesh.stats().volume - 8000.0).abs() < 1e-2);
        let size = mesh.size();
        assert!((size.x - 20.0).abs() < 1e-6);
        assert!((size.y - 20.0).abs() < 1e-6);
        assert!((size.z - 20.0).abs() < 1e-6);
    }

    #[test]
    fn face_edge_ids_are_shared_by_neighbors() {
        let cube = its_make_cube(10.0, 10.0, 10.0);
        let ids = its_face_edge_ids(&cube);
        assert_eq!(ids.len(), cube.indices.len());
        // A closed cube: every edge id must occur exactly twice and none may be -1.
        let mut counts: HashMap<i32, usize> = HashMap::new();
        for e in &ids {
            for i in 0..3 {
                assert!(e[i] >= 0);
                *counts.entry(e[i]).or_insert(0) += 1;
            }
        }
        assert_eq!(counts.len(), 18);
        assert!(counts.values().all(|&c| c == 2));
    }

    #[test]
    fn face_neighbors_of_a_cube_are_complete() {
        let cube = its_make_cube(10.0, 10.0, 10.0);
        let neighbors = its_face_neighbors(&cube);
        assert_eq!(its_num_open_edges_neighbors(&neighbors), 0);
        assert_eq!(its_number_of_patches_with(&cube, &neighbors), 1);
        assert!(!its_is_splittable_with(&cube, &neighbors));
    }
}
