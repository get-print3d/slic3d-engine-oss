//! Port of libslic3r/TriangleMeshSlicer.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! Slicing a triangle set at a set of Z planes, in three stages:
//!
//! 1. [`slice_facet`] classifies one triangle against one plane and produces an oriented
//!    [`IntersectionLine`] carrying the mesh vertex / mesh edge identifiers of its two end
//!    points.
//! 2. [`make_loops`] chains those segments into closed [`Polygon`]s, first greedily by
//!    triangle connectivity, then by matching the surviving open polylines end-to-end
//!    exactly, and finally by closing gaps of up to 2 mm.
//! 3. [`slice_mesh_ex`] turns the loops into `ExPolygon`s.
//!
//! 4. [`slice_mesh_slabs`] is the separate slab path: instead of one closed contour per
//!    plane it produces, per slab between two planes, the projection of a triangle
//!    subset's boundary onto that slab. `slice_facet_with_slabs` classifies one facet
//!    against the whole Z stack, `slice_slabs_make_lines` runs it over the facets and
//!    `make_slab_loops` chains the result. Its consumer is
//!    `PrintObject::project_and_append_custom_facets`, i.e. painted support enforcers
//!    and blockers.
//!
//! Not ported (each needs a subsystem that is out of scope here):
//! * `project_mesh` — the whole-mesh projection used by SLA and by the GUI's
//!   supports-on-build-plate check.
//! * `cut_mesh`, `triangulate_slice`, `slice_facet_for_cut_mesh` — the object cutting
//!   path, which needs `Tesselate.cpp` and `MeshBoolean.cpp` (CGAL).
//! * `remove_tangent_edges` — already `#if 0`-ed out upstream, kept out here too.
//!
//! Deviation from upstream, deliberate: upstream collects the per-plane intersection
//! lines from a `tbb::parallel_for` under a 64-way mutex array, so the order of the lines
//! inside one plane depends on thread scheduling and the greedy loop extraction is not
//! reproducible run to run. Here every face is sliced in parallel into its own bucket and
//! the buckets are appended in face order, which is exactly the single-threaded order and
//! is reproducible (see AGENTS.md rule 4).

use rayon::prelude::*;

use slic3r_admesh::{IndexedTriangleSet, TriangleVertexIndices, Vertex};

use crate::clipper_utils::{
    offset2_ex, offset_ex, union_ex_fill_type, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT,
};
use crate::expolygon::{keep_largest_contour_only, ExPolygon, ExPolygons};
use crate::libslic3r::{scale_, scaling_factor, CoordT};
use crate::multipoint;
use crate::point::{Point, Points, Transform3d, Vec3f, Vec3i32};
use crate::polygon::{Polygon, Polygons};
use crate::triangle_mesh::{
    its_face_edge_ids_cancellable, its_face_edge_ids_from_neighbors, its_face_edge_ids_masked,
    its_face_neighbors_par, Transform3f,
};

// ---------------------------------------------------------------------------
// Parameters
// ---------------------------------------------------------------------------

/// `MeshSlicingParams::SlicingMode`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum SlicingMode {
    /// Regular slicing, maintain all contours and their orientation.
    /// `slice_mesh_ex()` applies the `pftNonZero` rule to the result of `slice_mesh()`.
    #[default]
    Regular,
    /// For slicing 3DLabPrints plane models (S3D-compatible default strategy).
    /// `slice_mesh_ex()` applies `pftEvenOdd`; `slice_mesh()` slices EvenOdd as Regular.
    EvenOdd,
    /// Maintain all contours, orient all contours CCW.
    /// `slice_mesh_ex()` applies `pftNonZero`, thus holes will be closed.
    Positive,
    /// Orient all contours CCW and keep only the contour with the largest area.
    /// Useful for slicing complex objects in vase mode.
    PositiveLargestContour,
}

/// `MeshSlicingParams`.
#[derive(Clone, Debug)]
pub struct MeshSlicingParams {
    pub mode: SlicingMode,
    /// For vase mode: below this layer a different slicing mode produces a single contour.
    /// 0 = ignore.
    pub slicing_mode_normal_below_layer: usize,
    /// Mode applied below `slicing_mode_normal_below_layer`. Ignored if that is 0.
    pub mode_below: SlicingMode,
    /// Transformation applied to the faces during slicing.
    pub trafo: Transform3d,
}

impl Default for MeshSlicingParams {
    fn default() -> Self {
        MeshSlicingParams {
            mode: SlicingMode::Regular,
            slicing_mode_normal_below_layer: 0,
            mode_below: SlicingMode::Regular,
            trafo: Transform3d::identity(),
        }
    }
}

/// `MeshSlicingParamsEx : public MeshSlicingParams`.
#[derive(Clone, Debug, Default)]
pub struct MeshSlicingParamsEx {
    pub base: MeshSlicingParams,
    /// Morphological closing operation when creating output expolygons, unscaled.
    pub closing_radius: f32,
    /// Positive offset applied when creating output expolygons, unscaled.
    pub extra_offset: f32,
    /// Resolution for contour simplification, unscaled. 0 = don't simplify.
    pub resolution: f64,
}

// ---------------------------------------------------------------------------
// Intersection primitives
// ---------------------------------------------------------------------------

/// `IntersectionReference`: where an intersection point sits — on a mesh vertex or on a
/// mesh edge. Only one of the two is ever set, the other stays -1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IntersectionReference {
    /// Index of the mesh vertex.
    pub point_id: i32,
    /// Index of the mesh edge.
    pub edge_id: i32,
}

impl Default for IntersectionReference {
    fn default() -> Self {
        IntersectionReference {
            point_id: -1,
            edge_id: -1,
        }
    }
}

impl IntersectionReference {
    pub fn new(point_id: i32, edge_id: i32) -> Self {
        IntersectionReference { point_id, edge_id }
    }
}

/// `IntersectionPoint : public Point, public IntersectionReference`.
#[derive(Clone, Copy, Debug, Default)]
struct IntersectionPoint {
    pt: Point,
    point_id: i32,
    edge_id: i32,
}

impl IntersectionPoint {
    fn blank() -> Self {
        IntersectionPoint {
            pt: Point::new(0, 0),
            point_id: -1,
            edge_id: -1,
        }
    }
}

/// `IntersectionLine::FacetEdgeType`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum FacetEdgeType {
    /// A general case: the cutting plane intersects a face at two different edges.
    #[default]
    General,
    /// Two vertices are aligned with the cutting plane, the third vertex is below it.
    Top,
    /// Two vertices are aligned with the cutting plane, the third vertex is above it.
    Bottom,
    /// Two vertices are aligned with the cutting plane, the edge is shared by two
    /// triangles, one below or at the plane and one above or at it.
    TopBottom,
    /// All three vertices of a face are aligned with the cutting plane.
    Horizontal,
    /// A slab projection edge.
    Slab,
}

/// Triangle edge added because it has no neighbor.
pub const EDGE0_NO_NEIGHBOR: u32 = 0x001;
pub const EDGE1_NO_NEIGHBOR: u32 = 0x002;
pub const EDGE2_NO_NEIGHBOR: u32 = 0x004;
/// Triangle edge added because it makes a fold with another horizontal edge.
pub const EDGE0_FOLD: u32 = 0x010;
pub const EDGE1_FOLD: u32 = 0x020;
pub const EDGE2_FOLD: u32 = 0x040;
/// The edge cannot seed a greedy loop extraction (folds are not safe to become seeds).
pub const NO_SEED: u32 = 0x100;
pub const SKIP: u32 = 0x200;

/// `IntersectionLine : public Line`.
#[derive(Clone, Copy, Debug)]
pub struct IntersectionLine {
    pub a: Point,
    pub b: Point,
    /// Vertex indices of the line end points; -1 when the end point is on an edge.
    pub a_id: i32,
    pub b_id: i32,
    /// Source mesh edges of the line end points; -1 when the end point is on a vertex.
    pub edge_a_id: i32,
    pub edge_b_id: i32,
    pub edge_type: FacetEdgeType,
    /// Used to skip duplicate edges.
    pub flags: u32,
}

impl Default for IntersectionLine {
    fn default() -> Self {
        IntersectionLine {
            a: Point::new(0, 0),
            b: Point::new(0, 0),
            a_id: -1,
            b_id: -1,
            edge_a_id: -1,
            edge_b_id: -1,
            edge_type: FacetEdgeType::General,
            flags: 0,
        }
    }
}

impl IntersectionLine {
    #[inline]
    pub fn skip(&self) -> bool {
        (self.flags & SKIP) != 0
    }
    #[inline]
    pub fn set_skip(&mut self) {
        self.flags |= SKIP;
    }
    #[inline]
    pub fn is_seed_candidate(&self) -> bool {
        (self.flags & NO_SEED) == 0 && !self.skip()
    }
    #[inline]
    pub fn set_no_seed(&mut self, set: bool) {
        if set {
            self.flags |= NO_SEED;
        } else {
            self.flags &= !NO_SEED;
        }
    }
    #[inline]
    pub fn reverse(&mut self) {
        std::mem::swap(&mut self.a, &mut self.b);
        std::mem::swap(&mut self.a_id, &mut self.b_id);
        std::mem::swap(&mut self.edge_a_id, &mut self.edge_b_id);
    }
}

pub type IntersectionLines = Vec<IntersectionLine>;

/// `FacetSliceType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FacetSliceType {
    NoSlice = 0,
    Slicing = 1,
    Cutting = 2,
}

// ---------------------------------------------------------------------------
// Facet classification
// ---------------------------------------------------------------------------

/// `slice_facet`: classify one triangle against one Z plane.
///
/// `slice_z` and `vertices[].z` are in the same units (the callers keep Z unscaled while
/// X and Y are scaled). `idx_vertex_lowest` is the index of the vertex with the lowest Z,
/// `horizontal` says whether all three vertices are at the same Z.
///
/// Returns `Slicing` when `line_out` was filled with a segment that participates in the
/// slice, `Cutting` when the segment is only usable for object cutting, `NoSlice` otherwise.
#[allow(clippy::needless_range_loop)]
pub fn slice_facet(
    slice_z: f32,
    vertices: &[Vertex; 3],
    indices: &TriangleVertexIndices,
    edge_ids: &Vec3i32,
    idx_vertex_lowest: usize,
    horizontal: bool,
    line_out: &mut IntersectionLine,
) -> FacetSliceType {
    let mut points = [IntersectionPoint::blank(); 3];
    let mut num_points = 0usize;
    let mut point_on_layer = usize::MAX;

    // Reorder vertices so that the first one is the one with the lowest Z. This is needed
    // to get all intersection lines in a consistent order (external on the right).
    for j in 0..3usize {
        // loop through facet edges
        let k = (idx_vertex_lowest + j) % 3;
        let l = (k + 1) % 3;
        let edge_id = edge_ids[k];
        let mut a_id = indices[k];
        let mut a = vertices[k];
        let mut b_id = indices[l];
        let mut b = vertices[l];

        // Is the edge or the face aligned with the cutting plane?
        if a.z == slice_z && b.z == slice_z {
            // Edge is horizontal and belongs to the current layer.
            let v0 = vertices[0];
            let v1 = vertices[1];
            let v2 = vertices[2];
            // We may ignore this edge for slicing purposes, but still use it for cutting.
            #[allow(unused_assignments)]
            let mut result = FacetSliceType::Slicing;
            if horizontal {
                // All three vertices are aligned with slice_z.
                line_out.edge_type = FacetEdgeType::Horizontal;
                result = FacetSliceType::Cutting;
                let normal = (v1.x as f64 - v0.x as f64) * (v2.y as f64 - v1.y as f64)
                    - (v1.y as f64 - v0.y as f64) * (v2.x as f64 - v1.x as f64);
                if normal < 0.0 {
                    // Normal points downwards: a bottom horizontal facet, reverse the order.
                    std::mem::swap(&mut a, &mut b);
                    std::mem::swap(&mut a_id, &mut b_id);
                }
            } else {
                // Two vertices are aligned with the cutting plane, the third is below or
                // above it. Is the third vertex below the cutting plane?
                let third_below = v0.z < slice_z || v1.z < slice_z || v2.z < slice_z;
                // Consider the edge to be part of the slice only if it is the upper edge:
                // the bottom-most edge resp. vertex of a triangle is not owned by the
                // triangle, but the top-most edge resp. vertex is.
                result = if third_below {
                    FacetSliceType::Slicing
                } else {
                    FacetSliceType::Cutting
                };
                if third_below {
                    line_out.edge_type = FacetEdgeType::Top;
                    std::mem::swap(&mut a, &mut b);
                    std::mem::swap(&mut a_id, &mut b_id);
                } else {
                    line_out.edge_type = FacetEdgeType::Bottom;
                }
            }
            line_out.a = Point::new(a.x as CoordT, a.y as CoordT);
            line_out.b = Point::new(b.x as CoordT, b.y as CoordT);
            line_out.a_id = a_id;
            line_out.b_id = b_id;
            line_out.edge_a_id = -1;
            line_out.edge_b_id = -1;
            debug_assert!(line_out.a != line_out.b);
            return result;
        }

        if a.z == slice_z {
            // Only point a aligns with the cutting plane.
            if point_on_layer == usize::MAX || points[point_on_layer].point_id != a_id {
                point_on_layer = num_points;
                points[num_points].pt = Point::new(a.x as CoordT, a.y as CoordT);
                points[num_points].point_id = a_id;
                num_points += 1;
            }
        } else if b.z == slice_z {
            // Only point b aligns with the cutting plane.
            if point_on_layer == usize::MAX || points[point_on_layer].point_id != b_id {
                point_on_layer = num_points;
                points[num_points].pt = Point::new(b.x as CoordT, b.y as CoordT);
                points[num_points].point_id = b_id;
                num_points += 1;
            }
        } else if (a.z < slice_z && b.z > slice_z) || (b.z < slice_z && a.z > slice_z) {
            // A general case: the face edge intersects the cutting plane.
            debug_assert!(a_id != b_id);
            // Sort the edge to give a consistent answer.
            if a_id > b_id {
                std::mem::swap(&mut a_id, &mut b_id);
                std::mem::swap(&mut a, &mut b);
            }
            let t = (slice_z as f64 - b.z as f64) / (a.z as f64 - b.z as f64);
            if t <= 0.0 {
                if point_on_layer == usize::MAX || points[point_on_layer].point_id != a_id {
                    points[num_points].pt = Point::new(a.x as CoordT, a.y as CoordT);
                    point_on_layer = num_points;
                    points[num_points].point_id = a_id;
                    num_points += 1;
                }
            } else if t >= 1.0 {
                if point_on_layer == usize::MAX || points[point_on_layer].point_id != b_id {
                    points[num_points].pt = Point::new(b.x as CoordT, b.y as CoordT);
                    point_on_layer = num_points;
                    points[num_points].point_id = b_id;
                    num_points += 1;
                }
            } else {
                points[num_points].pt = Point::new(
                    (b.x as f64 + (a.x as f64 - b.x as f64) * t + 0.5).floor() as CoordT,
                    (b.y as f64 + (a.y as f64 - b.y as f64) * t + 0.5).floor() as CoordT,
                );
                points[num_points].edge_id = edge_id;
                num_points += 1;
            }
        }
    }

    // Facets must intersect each plane 0 or 2 times, or touch it at a single vertex only.
    debug_assert!(num_points < 3);
    if num_points == 2 {
        line_out.edge_type = FacetEdgeType::General;
        line_out.a = points[1].pt;
        line_out.b = points[0].pt;
        line_out.a_id = points[1].point_id;
        line_out.b_id = points[0].point_id;
        line_out.edge_a_id = points[1].edge_id;
        line_out.edge_b_id = points[0].edge_id;
        // Upstream quirk: the zero-length-edge assertion is disabled, because
        // slice_facet() may create zero length edges by rounding doubles into coord_t.
        // The plane cuts at least one edge in a general position.
        debug_assert!(line_out.a_id == -1 || line_out.b_id == -1);
        debug_assert!(line_out.edge_a_id != -1 || line_out.edge_b_id != -1);
        return FacetSliceType::Slicing;
    }
    FacetSliceType::NoSlice
}

/// `slice_facet_at_zs`: slice one facet at every plane it spans, appending to `out`
/// as `(slice_id, line)` pairs.
fn slice_facet_at_zs(
    mesh_vertices: &[Vertex],
    transform_vertex_fn: &dyn Fn(Vertex) -> Vertex,
    indices: &TriangleVertexIndices,
    edge_ids: &Vec3i32,
    zs: &[f32],
    out: &mut Vec<(usize, IntersectionLine)>,
) {
    let vertices = [
        transform_vertex_fn(mesh_vertices[indices[0] as usize]),
        transform_vertex_fn(mesh_vertices[indices[1] as usize]),
        transform_vertex_fn(mesh_vertices[indices[2] as usize]),
    ];

    // find facet extents
    let min_z = vertices[0].z.min(vertices[1].z.min(vertices[2].z));
    let max_z = vertices[0].z.max(vertices[1].z.max(vertices[2].z));

    // find layer extents
    // first layer whose slice_z is >= min_z
    let min_layer = zs.partition_point(|&z| z < min_z);
    // first layer whose slice_z is > max_z
    let max_layer = min_layer + zs[min_layer..].partition_point(|&z| z <= max_z);
    let idx_vertex_lowest = if vertices[1].z == min_z {
        1
    } else if vertices[2].z == min_z {
        2
    } else {
        0
    };

    #[allow(clippy::needless_range_loop)]
    for slice_id in min_layer..max_layer {
        let mut il = IntersectionLine::default();
        // Ignore horizontal triangles. Any valid horizontal triangle must have a vertical
        // triangle connected, otherwise the part has zero volume.
        if min_z != max_z
            && slice_facet(
                zs[slice_id],
                &vertices,
                indices,
                edge_ids,
                idx_vertex_lowest,
                false,
                &mut il,
            ) == FacetSliceType::Slicing
        {
            debug_assert!(il.edge_type != FacetEdgeType::Horizontal);
            out.push((slice_id, il));
        }
    }
}

/// `slice_make_lines` (multi-plane). See the module doc for the ordering deviation.
fn slice_make_lines(
    vertices: &[Vertex],
    transform_vertex_fn: &(dyn Fn(Vertex) -> Vertex + Sync),
    indices: &[TriangleVertexIndices],
    face_edge_ids: &[Vec3i32],
    zs: &[f32],
    throw_on_cancel_fn: &(dyn Fn() + Sync),
) -> Vec<IntersectionLines> {
    let per_face: Vec<Vec<(usize, IntersectionLine)>> = (0..indices.len())
        .into_par_iter()
        .map(|face_idx| {
            if (face_idx & 0x0ffff) == 0 {
                throw_on_cancel_fn();
            }
            let mut out = Vec::new();
            slice_facet_at_zs(
                vertices,
                transform_vertex_fn,
                &indices[face_idx],
                &face_edge_ids[face_idx],
                zs,
                &mut out,
            );
            out
        })
        .collect();

    let mut lines: Vec<IntersectionLines> = vec![IntersectionLines::new(); zs.len()];
    for face_lines in per_face {
        for (slice_id, il) in face_lines {
            lines[slice_id].push(il);
        }
    }
    lines
}

/// `slice_make_lines` (single plane, single thread, filtered by `face_filter`).
fn slice_make_lines_single(
    mesh_vertices: &[Vertex],
    transform_vertex_fn: &dyn Fn(Vertex) -> Vertex,
    mesh_faces: &[TriangleVertexIndices],
    face_edge_ids: &[Vec3i32],
    plane_z: f32,
    face_filter: &dyn Fn(usize) -> bool,
) -> IntersectionLines {
    let mut lines = IntersectionLines::new();
    for face_idx in 0..mesh_faces.len() {
        if face_filter(face_idx) {
            let indices = mesh_faces[face_idx];
            let vertices = [
                transform_vertex_fn(mesh_vertices[indices[0] as usize]),
                transform_vertex_fn(mesh_vertices[indices[1] as usize]),
                transform_vertex_fn(mesh_vertices[indices[2] as usize]),
            ];
            let min_z = vertices[0].z.min(vertices[1].z.min(vertices[2].z));
            let max_z = vertices[0].z.max(vertices[1].z.max(vertices[2].z));
            debug_assert!(min_z <= plane_z && max_z >= plane_z);
            let idx_vertex_lowest = if vertices[1].z == min_z {
                1
            } else if vertices[2].z == min_z {
                2
            } else {
                0
            };
            let mut il = IntersectionLine::default();
            if min_z != max_z
                && slice_facet(
                    plane_z,
                    &vertices,
                    &indices,
                    &face_edge_ids[face_idx],
                    idx_vertex_lowest,
                    false,
                    &mut il,
                ) == FacetSliceType::Slicing
            {
                debug_assert!(il.edge_type != FacetEdgeType::Horizontal);
                lines.push(il);
            }
        }
    }
    lines
}

// ---------------------------------------------------------------------------
// Loop assembly
// ---------------------------------------------------------------------------

/// `OpenPolyline`.
#[derive(Clone, Debug, Default)]
struct OpenPolyline {
    start: IntersectionReference,
    end: IntersectionReference,
    points: Points,
    length: f64,
    consumed: bool,
}

impl OpenPolyline {
    fn new(start: IntersectionReference, end: IntersectionReference, points: Points) -> Self {
        let length = multipoint::length(&points);
        OpenPolyline {
            start,
            end,
            points,
            length,
            consumed: false,
        }
    }
}

/// `chain_lines_by_triangle_connectivity`: connect sliced triangles into closed loops and
/// open polylines by triangle connectivity. Only connects segments crossing triangles of
/// the same orientation. Modifies the `skip` flags of `lines`.
fn chain_lines_by_triangle_connectivity(
    lines: &mut IntersectionLines,
    loops: &mut Polygons,
    open_polylines: &mut Vec<OpenPolyline>,
) {
    // Build a map of lines by edge_a_id and a_id.
    let mut by_edge_a_id: Vec<usize> = Vec::with_capacity(lines.len());
    let mut by_a_id: Vec<usize> = Vec::with_capacity(lines.len());
    for (i, line) in lines.iter().enumerate() {
        if !line.skip() {
            if line.edge_a_id != -1 {
                by_edge_a_id.push(i);
            }
            if line.a_id != -1 {
                by_a_id.push(i);
            }
        }
    }
    // std::sort with a `<` on a single key: an unstable sort matches upstream.
    by_edge_a_id.sort_unstable_by_key(|&i| lines[i].edge_a_id);
    by_a_id.sort_unstable_by_key(|&i| lines[i].a_id);

    // Chain the segments with a greedy algorithm, collecting loops and unclosed polylines.
    let mut it_line_seed = 0usize;
    loop {
        // Take the first spare line and start a new loop.
        let mut first_line: Option<usize> = None;
        while it_line_seed < lines.len() {
            if lines[it_line_seed].is_seed_candidate() {
                first_line = Some(it_line_seed);
                it_line_seed += 1;
                break;
            }
            it_line_seed += 1;
        }
        let Some(first_line) = first_line else { break };
        lines[first_line].set_skip();
        let mut loop_pts: Points = vec![lines[first_line].a];
        let mut last_line = first_line;

        loop {
            // Find a line starting where the last one finishes.
            let mut next_line: Option<usize> = None;
            if lines[last_line].edge_b_id != -1 {
                let key = lines[last_line].edge_b_id;
                let begin = by_edge_a_id.partition_point(|&i| lines[i].edge_a_id < key);
                let mut it = begin;
                while it < by_edge_a_id.len() && lines[by_edge_a_id[it]].edge_a_id == key {
                    if !lines[by_edge_a_id[it]].skip() {
                        next_line = Some(by_edge_a_id[it]);
                        break;
                    }
                    it += 1;
                }
            }
            if next_line.is_none() && lines[last_line].b_id != -1 {
                let key = lines[last_line].b_id;
                let begin = by_a_id.partition_point(|&i| lines[i].a_id < key);
                let mut it = begin;
                while it < by_a_id.len() && lines[by_a_id[it]].a_id == key {
                    if !lines[by_a_id[it]].skip() {
                        next_line = Some(by_a_id[it]);
                        break;
                    }
                    it += 1;
                }
            }
            let Some(next_line) = next_line else {
                // Check whether we closed this loop.
                if (lines[first_line].edge_a_id != -1
                    && lines[first_line].edge_a_id == lines[last_line].edge_b_id)
                    || (lines[first_line].a_id != -1 && lines[first_line].a_id == lines[last_line].b_id)
                {
                    // The current loop is complete. Add it to the output.
                    debug_assert!(lines[first_line].a == lines[last_line].b);
                    loops.push(Polygon::from_points(std::mem::take(&mut loop_pts)));
                } else {
                    // An open polyline; it will be processed later.
                    loop_pts.push(lines[last_line].b);
                    open_polylines.push(OpenPolyline::new(
                        IntersectionReference::new(lines[first_line].a_id, lines[first_line].edge_a_id),
                        IntersectionReference::new(lines[last_line].b_id, lines[last_line].edge_b_id),
                        std::mem::take(&mut loop_pts),
                    ));
                }
                break;
            };
            debug_assert!(lines[last_line].b == lines[next_line].a);
            loop_pts.push(lines[next_line].a);
            last_line = next_line;
            lines[next_line].set_skip();
        }
    }
}

/// `open_polylines_sorted`: indices of the not yet consumed polylines, longest first.
fn open_polylines_sorted(open_polylines: &mut [OpenPolyline], update_lengths: bool) -> Vec<usize> {
    let mut out: Vec<usize> = Vec::with_capacity(open_polylines.len());
    for (i, opl) in open_polylines.iter_mut().enumerate() {
        if !opl.consumed {
            if update_lengths {
                opl.length = multipoint::length(&opl.points);
            }
            out.push(i);
        }
    }
    out.sort_by(|&l, &r| {
        open_polylines[r]
            .length
            .partial_cmp(&open_polylines[l].length)
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    out
}

/// `chain_open_polylines_exact`'s `OpenPolylineEnd`: an end point of an open polyline.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct OpenPolylineEnd {
    pl: usize,
    /// Is it the start or the end point?
    start: bool,
}

/// A unique ID for the intersection point: positive for a mesh vertex, negative for an
/// edge.
#[inline]
fn ope_id(pls: &[OpenPolyline], e: OpenPolylineEnd) -> i32 {
    let r = if e.start { pls[e.pl].start } else { pls[e.pl].end };
    if r.point_id >= 0 {
        r.point_id
    } else {
        -r.edge_id
    }
}

/// `chain_open_polylines_exact`: connect the remaining open polylines across shared
/// triangle edges and vertices. Depending on `try_connect_reversed`, it may or may not
/// connect segments crossing triangles of opposite orientation.
fn chain_open_polylines_exact(
    open_polylines: &mut [OpenPolyline],
    loops: &mut Polygons,
    try_connect_reversed: bool,
) {
    // Store the end points of open_polylines into a vector sorted by their id.
    let mut by_id: Vec<OpenPolylineEnd> = Vec::with_capacity(2 * open_polylines.len());
    for (i, opl) in open_polylines.iter().enumerate() {
        if opl.start.point_id != -1 || opl.start.edge_id != -1 {
            by_id.push(OpenPolylineEnd { pl: i, start: true });
        }
        if try_connect_reversed && (opl.end.point_id != -1 || opl.end.edge_id != -1) {
            by_id.push(OpenPolylineEnd { pl: i, start: false });
        }
    }
    by_id.sort_by_key(|&e| ope_id(open_polylines, e));

    // Find the index in by_id of a particular end of an OpenPolyline.
    fn find_polyline_end(
        by_id: &[OpenPolylineEnd],
        pls: &[OpenPolyline],
        end: OpenPolylineEnd,
    ) -> Option<usize> {
        let target = ope_id(pls, end);
        let mut it = by_id.partition_point(|&e| ope_id(pls, e) < target);
        while it < by_id.len() && ope_id(pls, by_id[it]) == target {
            if by_id[it] == end {
                return Some(it);
            }
            it += 1;
        }
        None
    }

    // Try to connect the loops.
    let sorted_by_length = open_polylines_sorted(open_polylines, false);
    for opl_idx in sorted_by_length {
        if open_polylines[opl_idx].consumed {
            continue;
        }
        open_polylines[opl_idx].consumed = true;
        let end = OpenPolylineEnd {
            pl: opl_idx,
            start: false,
        };
        loop {
            // Find a line starting where the last one finishes.
            let target = ope_id(open_polylines, end);
            let mut it = by_id.partition_point(|&e| ope_id(open_polylines, e) < target);
            let mut found: Option<usize> = None;
            while it < by_id.len() && ope_id(open_polylines, by_id[it]) == target {
                if !open_polylines[by_id[it].pl].consumed {
                    found = Some(it);
                    break;
                }
                it += 1;
            }
            let Some(it_next_start) = found else {
                // The current loop could not be closed. Unmark the segment.
                open_polylines[opl_idx].consumed = false;
                break;
            };
            let next = by_id[it_next_start];

            // Attach this polyline to the end of the initial polyline.
            let appended: Points = if next.start {
                open_polylines[next.pl].points[1..].to_vec()
            } else {
                open_polylines[next.pl]
                    .points
                    .iter()
                    .rev()
                    .skip(1)
                    .copied()
                    .collect()
            };
            open_polylines[opl_idx].points.extend(appended);
            let next_len = open_polylines[next.pl].length;
            open_polylines[opl_idx].length += next_len;
            // Mark the next polyline as consumed.
            open_polylines[next.pl].points.clear();
            open_polylines[next.pl].length = 0.0;
            open_polylines[next.pl].consumed = true;

            if try_connect_reversed {
                // The polylines may be connected by mixing their orientations. Update the
                // end point lookup structure after extending the current polyline.
                let it_end = find_polyline_end(&by_id, open_polylines, end);
                let far_end = OpenPolylineEnd {
                    pl: next.pl,
                    start: !next.start,
                };
                let it_next_end = find_polyline_end(&by_id, open_polylines, far_end);
                if let (Some(it_end), Some(it_next_end)) = (it_end, it_next_end) {
                    // Swap the end points of the current and the next polyline, but keep
                    // the polyline index and the start flag in place.
                    let other = if by_id[it_next_end].start {
                        open_polylines[next.pl].start
                    } else {
                        open_polylines[next.pl].end
                    };
                    let mine = open_polylines[opl_idx].end;
                    open_polylines[opl_idx].end = other;
                    if by_id[it_next_end].start {
                        open_polylines[next.pl].start = mine;
                    } else {
                        open_polylines[next.pl].end = mine;
                    }
                    // Swap the positions of the OpenPolylineEnd structures to match their
                    // respective end point positions.
                    by_id.swap(it_end, it_next_end);
                } else {
                    debug_assert!(false, "chain_open_polylines_exact: end point not indexed");
                }
            }

            // Check whether we closed this loop.
            let (s, e2) = (open_polylines[opl_idx].start, open_polylines[opl_idx].end);
            if (s.edge_id != -1 && s.edge_id == e2.edge_id) || (s.point_id != -1 && s.point_id == e2.point_id)
            {
                // The current loop is complete. Remove the duplicate last point.
                open_polylines[opl_idx].points.pop();
                if open_polylines[opl_idx].points.len() >= 3 {
                    let mut pts = std::mem::take(&mut open_polylines[opl_idx].points);
                    if try_connect_reversed && multipoint::area(&pts) < 0.0 {
                        // The closed polygon is patched from pieces with messed up
                        // orientation, so its orientation is not known. Orient it CCW;
                        // this heuristic may close some holes and cavities.
                        pts.reverse();
                    }
                    loops.push(Polygon::from_points(pts));
                }
                open_polylines[opl_idx].points.clear();
                break;
            }
            // Continue with the current loop.
        }
    }
}

/// `ClosestPointInRadiusLookup<OpenPolylineEnd, OpenPolylineEndAccessor>` specialised for
/// the gap-closing pass.
///
/// `point.rs`'s general port of `ClosestPointInRadiusLookup` has no `erase()`, which this
/// pass needs, and its accessor cannot borrow the polyline vector that the pass mutates.
/// The grid arithmetic below is identical to that port.
struct ClosestEndPointLookup {
    search_radius: CoordT,
    grid_resolution: CoordT,
    grid_log2: u32,
    map: std::collections::HashMap<(CoordT, CoordT), Vec<OpenPolylineEnd>>,
}

/// `OpenPolylineEndAccessor`: no point for a consumed polyline.
#[inline]
fn ope_point(pls: &[OpenPolyline], e: OpenPolylineEnd) -> Option<Point> {
    if pls[e.pl].consumed {
        None
    } else if e.start {
        pls[e.pl].points.first().copied()
    } else {
        pls[e.pl].points.last().copied()
    }
}

impl ClosestEndPointLookup {
    fn new(search_radius: CoordT) -> Self {
        // Resolution of the grid, twice the search radius plus some epsilon.
        let gridres: CoordT = 2 * search_radius + 4;
        let mut grid_resolution = gridres;
        let mut grid_log2: u32 = 0;
        if grid_resolution > 32767 {
            grid_resolution >>= 16;
            grid_log2 += 16;
        }
        if grid_resolution > 127 {
            grid_resolution >>= 8;
            grid_log2 += 8;
        }
        if grid_resolution > 7 {
            grid_resolution >>= 4;
            grid_log2 += 4;
        }
        if grid_resolution > 1 {
            grid_resolution >>= 2;
            grid_log2 += 2;
        }
        if grid_resolution > 0 {
            grid_log2 += 1;
        }
        grid_resolution = 1 << grid_log2;
        ClosestEndPointLookup {
            search_radius,
            grid_resolution,
            grid_log2,
            map: std::collections::HashMap::new(),
        }
    }

    #[inline]
    fn cell(&self, p: Point) -> (CoordT, CoordT) {
        (p.x >> self.grid_log2, p.y >> self.grid_log2)
    }

    fn insert(&mut self, pls: &[OpenPolyline], e: OpenPolylineEnd) {
        if let Some(pt) = ope_point(pls, e) {
            let key = self.cell(pt);
            self.map.entry(key).or_default().push(e);
        }
    }

    fn erase(&mut self, pls: &[OpenPolyline], e: OpenPolylineEnd) {
        if let Some(pt) = ope_point(pls, e) {
            let key = self.cell(pt);
            if let Some(bucket) = self.map.get_mut(&key) {
                if let Some(pos) = bucket.iter().position(|&x| x == e) {
                    bucket.remove(pos);
                }
            }
        }
    }

    /// Returns the closest end point within the search radius and its squared distance.
    fn find(&self, pls: &[OpenPolyline], pt: Point) -> Option<(OpenPolylineEnd, f64)> {
        let mut value_min: Option<OpenPolylineEnd> = None;
        let mut dist_min = f64::MAX;
        let grid_corner = (
            (pt.x + (self.grid_resolution >> 1)) >> self.grid_log2,
            (pt.y + (self.grid_resolution >> 1)) >> self.grid_log2,
        );
        for neighbor_y in -1..1 {
            for neighbor_x in -1..1 {
                if let Some(bucket) = self
                    .map
                    .get(&(grid_corner.0 + neighbor_x, grid_corner.1 + neighbor_y))
                {
                    for &e in bucket {
                        if let Some(pt2) = ope_point(pls, e) {
                            let dx = (pt.x - pt2.x) as f64;
                            let dy = (pt.y - pt2.y) as f64;
                            let d2 = dx * dx + dy * dy;
                            if d2 < dist_min {
                                dist_min = d2;
                                value_min = Some(e);
                            }
                        }
                    }
                }
            }
        }
        match value_min {
            Some(e) if dist_min < (self.search_radius as f64) * (self.search_radius as f64) => {
                Some((e, dist_min))
            }
            _ => None,
        }
    }
}

/// `chain_open_polylines_close_gaps`: connect the remaining open polylines across shared
/// triangle edges and vertices, closing gaps of up to `max_gap` (mm).
fn chain_open_polylines_close_gaps(
    open_polylines: &mut [OpenPolyline],
    loops: &mut Polygons,
    max_gap: f64,
    try_connect_reversed: bool,
) {
    let max_gap_scaled: CoordT = crate::libslic3r::scale_(max_gap) as CoordT;

    // Sort the open polylines by their length, so new loops are seeded from longer chains.
    let sorted_by_length = open_polylines_sorted(open_polylines, true);

    let mut lookup = ClosestEndPointLookup::new(max_gap_scaled);
    for &opl in &sorted_by_length {
        lookup.insert(open_polylines, OpenPolylineEnd { pl: opl, start: true });
        if try_connect_reversed {
            lookup.insert(
                open_polylines,
                OpenPolylineEnd {
                    pl: opl,
                    start: false,
                },
            );
        }
    }

    // Try to connect the loops.
    for opl_idx in sorted_by_length {
        if open_polylines[opl_idx].consumed {
            continue;
        }
        let end = OpenPolylineEnd {
            pl: opl_idx,
            start: false,
        };
        if try_connect_reversed {
            // The end point of this polyline will be modified, so the entry becomes
            // invalid. Remove it.
            lookup.erase(open_polylines, end);
        }
        open_polylines[opl_idx].consumed = true;
        let mut n_segments_joined = 1usize;
        loop {
            // Find a line starting where the last one finishes.
            let end_point = *open_polylines[opl_idx].points.last().unwrap();
            let next_start_and_dist = lookup.find(open_polylines, end_point);

            // Check whether we closed this loop.
            let front = *open_polylines[opl_idx].points.first().unwrap();
            let back = *open_polylines[opl_idx].points.last().unwrap();
            let dx = (back.x - front.x) as f64;
            let dy = (back.y - front.y) as f64;
            let current_loop_closing_distance2 = dx * dx + dy * dy;
            let mut loop_closed =
                current_loop_closing_distance2 < (max_gap_scaled as f64) * (max_gap_scaled as f64);
            if let Some((_, dist2)) = next_start_and_dist {
                if loop_closed && current_loop_closing_distance2 < dist2 {
                    // Heuristics to decide whether to close the loop or to connect another
                    // polyline. One should avoid closing loops shorter than max_gap_scaled.
                    loop_closed = current_loop_closing_distance2.sqrt()
                        < 0.3 * multipoint::length(&open_polylines[opl_idx].points);
                }
            }

            if loop_closed {
                // Remove the start point of the current polyline from the lookup. Mark the
                // current segment as not consumed, otherwise erase() would fail.
                open_polylines[opl_idx].consumed = false;
                lookup.erase(
                    open_polylines,
                    OpenPolylineEnd {
                        pl: opl_idx,
                        start: true,
                    },
                );
                if current_loop_closing_distance2 == 0.0 {
                    // Remove the duplicate last point.
                    open_polylines[opl_idx].points.pop();
                } else {
                    // The end points are different, keep both of them.
                }
                if open_polylines[opl_idx].points.len() >= 3 {
                    let mut pts = std::mem::take(&mut open_polylines[opl_idx].points);
                    if try_connect_reversed && n_segments_joined > 1 && multipoint::area(&pts) < 0.0 {
                        // The closed polygon is patched from pieces with messed up
                        // orientation, so its orientation is not known. Orient it CCW.
                        pts.reverse();
                    }
                    loops.push(Polygon::from_points(pts));
                }
                open_polylines[opl_idx].points.clear();
                open_polylines[opl_idx].consumed = true;
                break;
            }

            let Some((next_start, _)) = next_start_and_dist else {
                // The current loop could not be closed. Unmark the segment.
                open_polylines[opl_idx].consumed = false;
                if try_connect_reversed {
                    // Re-insert the end point.
                    lookup.insert(
                        open_polylines,
                        OpenPolylineEnd {
                            pl: opl_idx,
                            start: false,
                        },
                    );
                }
                break;
            };

            // Attach this polyline to the end of the initial polyline.
            let back = *open_polylines[opl_idx].points.last().unwrap();
            let appended: Points = if next_start.start {
                let src = &open_polylines[next_start.pl].points;
                let skip = usize::from(src.first() == Some(&back));
                src[skip..].to_vec()
            } else {
                let src = &open_polylines[next_start.pl].points;
                let skip = usize::from(src.last() == Some(&back));
                src.iter().rev().skip(skip).copied().collect()
            };
            open_polylines[opl_idx].points.extend(appended);
            n_segments_joined += 1;

            // Remove the end points of the consumed polyline segment from the lookup.
            let opl2 = next_start.pl;
            lookup.erase(
                open_polylines,
                OpenPolylineEnd {
                    pl: opl2,
                    start: true,
                },
            );
            if try_connect_reversed {
                lookup.erase(
                    open_polylines,
                    OpenPolylineEnd {
                        pl: opl2,
                        start: false,
                    },
                );
            }
            open_polylines[opl2].points.clear();
            open_polylines[opl2].consumed = true;
            // Continue with the current loop.
        }
    }
}

/// `make_loops(IntersectionLines&)`: chain the segments of one slicing plane into closed
/// polygons. `lines` will have their flags modified.
pub fn make_loops(lines: &mut IntersectionLines) -> Polygons {
    let mut loops = Polygons::new();

    // There should be no tangent edges: horizontal triangles are ignored, and if two
    // triangles touch at a cutting plane only the bottom triangle cuts the plane.
    // (upstream `remove_tangent_edges(lines)` is commented out)

    let mut open_polylines: Vec<OpenPolyline> = Vec::new();
    chain_lines_by_triangle_connectivity(lines, &mut loops, &mut open_polylines);

    // Now process the open polylines. Do it in two rounds: first try to connect in the
    // same direction only, then try the reversed order as well.
    chain_open_polylines_exact(&mut open_polylines, &mut loops, false);
    chain_open_polylines_exact(&mut open_polylines, &mut loops, true);

    // Try to close gaps, again in two rounds.
    const MAX_GAP: f64 = 2.0; // mm
    chain_open_polylines_close_gaps(&mut open_polylines, &mut loops, MAX_GAP, false);
    chain_open_polylines_close_gaps(&mut open_polylines, &mut loops, MAX_GAP, true);

    loops
}

/// `make_loops(std::vector<IntersectionLines>&, params, throw_on_cancel)`.
fn make_loops_all(
    lines: &mut [IntersectionLines],
    params: &MeshSlicingParams,
    throw_on_cancel: &(dyn Fn() + Sync),
) -> Vec<Polygons> {
    let mut layers: Vec<Polygons> = vec![Polygons::new(); lines.len()];
    layers
        .par_iter_mut()
        .zip(lines.par_iter_mut())
        .enumerate()
        .for_each(|(line_idx, (polygons, layer_lines))| {
            if (line_idx & 0x0ffff) == 0 {
                throw_on_cancel();
            }
            *polygons = make_loops(layer_lines);

            let this_mode = if line_idx < params.slicing_mode_normal_below_layer {
                params.mode_below
            } else {
                params.mode
            };
            if !polygons.is_empty() {
                if this_mode == SlicingMode::Positive {
                    // Reorient all loops to be CCW.
                    for p in polygons.iter_mut() {
                        p.make_counter_clockwise();
                    }
                } else if this_mode == SlicingMode::PositiveLargestContour {
                    // Keep just the largest polygon, make it CCW.
                    let mut max_area = 0.0f64;
                    let mut max_area_polygon: Option<usize> = None;
                    for (i, p) in polygons.iter().enumerate() {
                        let a = p.area();
                        if a.abs() > max_area.abs() {
                            max_area = a;
                            max_area_polygon = Some(i);
                        }
                    }
                    debug_assert!(max_area_polygon.is_some());
                    if let Some(i) = max_area_polygon {
                        if max_area < 0.0 {
                            polygons[i].points.reverse();
                        }
                        let p = std::mem::take(&mut polygons[i]);
                        polygons.clear();
                        polygons.push(p);
                    }
                }
            }
        });
    layers
}

// ---------------------------------------------------------------------------
// ExPolygon assembly
// ---------------------------------------------------------------------------

/// The nesting half of `make_expolygons_simple`: assign every clockwise loop to the
/// smallest counter-clockwise loop that contains it.
pub fn make_expolygons_from_loops(loops: Polygons) -> ExPolygons {
    let mut slices: ExPolygons = Vec::new();
    let mut holes: Polygons = Vec::new();

    for l in loops {
        if l.area() >= 0.0 {
            slices.push(ExPolygon::from_contour(l));
        } else {
            holes.push(l);
        }
    }

    // If there are holes, then there should also be outer contours.
    debug_assert!(holes.is_empty() || !slices.is_empty());
    if !slices.is_empty() {
        // Assign holes to outer contours.
        for hole in holes {
            // Find an outer contour for the hole.
            let mut slice_idx: i32 = -1;
            let mut current_contour_area = f64::MAX;
            for (i, slice) in slices.iter().enumerate() {
                if slice.contour.contains(hole.points[0]) {
                    let area = slice.contour.area();
                    if area < current_contour_area {
                        slice_idx = i as i32;
                        current_contour_area = area;
                    }
                }
            }
            if slice_idx == -1 {
                // Ignore this hole.
                continue;
            }
            slices[slice_idx as usize].holes.push(hole);
        }
    }

    slices
}

/// `make_expolygons_simple(std::vector<IntersectionLine>&)`.
pub fn make_expolygons_simple(lines: &mut IntersectionLines) -> ExPolygons {
    make_expolygons_from_loops(make_loops(lines))
}

/// `make_expolygons(loops, closing_radius, extra_offset, fill_type, slices)`.
///
/// The input loops are not suitable for the even-odd nor for the non-zero fill rule on
/// their own, as two consecutive concentric loops may have the same winding order and that
/// order has to be respected: even-odd would create wrong inversions and non-zero would
/// ignore holes inside two concentric contours. Upstream's answer, kept here, is to let
/// Clipper union the loops under `fill_type` and then apply the morphological closing as a
/// pair of offsets.
///
/// Upstream quirk, preserved: the loop-sorting and safety-offset code paths above the
/// offsets are commented out, because they generate wrong polygons (Slic3r issue #661).
/// `extra_offset` is allowed to be negative — shrinking a contour, which likely only makes
/// sense when slicing a single region.
pub fn make_expolygons(
    loops: &Polygons,
    closing_radius: f32,
    extra_offset: f32,
    fill_type: SlicingMode,
    slices: &mut ExPolygons,
) {
    debug_assert!(closing_radius >= 0.0);
    let offset_out: f64;
    let offset_in: f64;
    if closing_radius >= extra_offset {
        offset_out = scale_(closing_radius as f64);
        offset_in = -scale_((closing_radius - extra_offset) as f64);
    } else {
        offset_out = scale_(extra_offset as f64);
        offset_in = 0.0;
    }

    let pft = clipper_fill_type(fill_type);
    let unioned = union_ex_fill_type(loops, pft);
    let out = if offset_out > 0.0 && offset_in < 0.0 {
        offset2_ex(
            &unioned,
            offset_out as f32,
            offset_in as f32,
            DEFAULT_JOIN_TYPE,
            DEFAULT_MITER_LIMIT,
        )
    } else if offset_out > 0.0 {
        offset_ex(&unioned, offset_out as f32)
    } else if offset_in < 0.0 {
        offset_ex(&unioned, offset_in as f32)
    } else {
        unioned
    };
    slices.extend(out);
}

/// The Clipper fill rule `slice_mesh_ex()` picks for a slicing mode.
fn clipper_fill_type(mode: SlicingMode) -> slic3r_clipper::PolyFillType {
    match mode {
        SlicingMode::EvenOdd => slic3r_clipper::PolyFillType::EvenOdd,
        SlicingMode::PositiveLargestContour => slic3r_clipper::PolyFillType::Positive,
        _ => slic3r_clipper::PolyFillType::NonZero,
    }
}

// ---------------------------------------------------------------------------
// Entry points
// ---------------------------------------------------------------------------

/// `make_trafo_for_slicing`: scale up in XY, not in Z, then cast to float.
fn make_trafo_for_slicing(trafo: &Transform3d) -> Transform3f {
    let s = 1.0 / scaling_factor();
    // t.prescale(Vec3d(s, s, 1.)): scale the columns of the linear part.
    let mut t = *trafo;
    for row in t.linear.m.iter_mut() {
        row[0] *= s;
        row[1] *= s;
    }
    Transform3f::from(&t)
}

fn is_identity(trafo: &Transform3d) -> bool {
    *trafo == Transform3d::identity()
}

/// `transform_mesh_vertices_for_slicing`: copy and scale the vertices in XY, don't scale
/// in Z, possibly applying the transformation.
fn transform_mesh_vertices_for_slicing(mesh: &IndexedTriangleSet, trafo: &Transform3d) -> Vec<Vertex> {
    let s = 1.0 / scaling_factor();
    let mut out = mesh.vertices.clone();
    if is_identity(trafo) {
        // Identity. Scale just XY, leave Z unscaled.
        for v in &mut out {
            v.x *= s as f32;
            v.y *= s as f32;
        }
    } else {
        let tf = make_trafo_for_slicing(trafo);
        for v in &mut out {
            *v = tf.apply(*v);
        }
    }
    out
}

/// `scaled<float>(v)`: a float divided by `float(SCALING_FACTOR)`.
#[inline]
fn scaled_f32(v: f32) -> f32 {
    v / scaling_factor() as f32
}

/// `slice_mesh(mesh, zs, params, throw_on_cancel)`: slice a triangle set at the given
/// unscaled Zs, producing the closed loops of each layer in scaled coordinates.
pub fn slice_mesh(
    mesh: &IndexedTriangleSet,
    zs: &[f32],
    params: &MeshSlicingParams,
    throw_on_cancel: &(dyn Fn() + Sync),
) -> Vec<Polygons> {
    let mut lines: Vec<IntersectionLines>;

    {
        // FIXME (upstream): facets_edges is likely not needed and quite costly to
        // calculate; a sorted pair of edge vertex indices would do. However
        // its_face_edge_ids assigns a single edge ID to two triangles only, so factoring
        // it out requires making sure that no code relies on it.
        let face_edge_ids = its_face_edge_ids_cancellable(mesh, throw_on_cancel);
        if zs.len() <= 1 {
            // It likely is not worthwhile to copy the vertices; transform in place.
            if is_identity(&params.trafo) {
                lines = slice_make_lines(
                    &mesh.vertices,
                    &|p: Vertex| Vertex::new(scaled_f32(p.x), scaled_f32(p.y), p.z),
                    &mesh.indices,
                    &face_edge_ids,
                    zs,
                    throw_on_cancel,
                );
            } else {
                // Transform the vertices, scale up in XY, not in Z.
                let tf = make_trafo_for_slicing(&params.trafo);
                lines = slice_make_lines(
                    &mesh.vertices,
                    &move |p: Vertex| tf.apply(p),
                    &mesh.indices,
                    &face_edge_ids,
                    zs,
                    throw_on_cancel,
                );
            }
        } else {
            // Copy and scale the vertices in XY, don't scale in Z.
            let vertices = transform_mesh_vertices_for_slicing(mesh, &params.trafo);
            lines = slice_make_lines(
                &vertices,
                &|p: Vertex| p,
                &mesh.indices,
                &face_edge_ids,
                zs,
                throw_on_cancel,
            );
        }
    }

    throw_on_cancel();

    make_loops_all(&mut lines, params, throw_on_cancel)
}

/// `slice_mesh(mesh, plane_z, params)`: specialized version for a single slicing plane,
/// running on a single thread.
pub fn slice_mesh_at(mesh: &IndexedTriangleSet, plane_z: f32, params: &MeshSlicingParams) -> Polygons {
    let mut lines: Vec<IntersectionLines> = Vec::new();

    {
        let trafo_identity = is_identity(&params.trafo);
        let tf = make_trafo_for_slicing(&params.trafo);
        let mut face_mask = vec![false; mesh.indices.len()];

        {
            // 1) Mark vertices as below or above the slicing plane.
            let mut vertex_side = vec![0i8; mesh.vertices.len()];
            for (i, v) in mesh.vertices.iter().enumerate() {
                // FIXME (upstream): no need to transform x & y, just Z.
                let z = if trafo_identity { v.z } else { tf.apply(*v).z };
                vertex_side[i] = if z < plane_z {
                    -1
                } else if z == plane_z {
                    0
                } else {
                    1
                };
            }

            // 2) Mark faces crossing the plane.
            for (i, face) in mesh.indices.iter().enumerate() {
                let sides = [
                    vertex_side[face[0] as usize],
                    vertex_side[face[1] as usize],
                    vertex_side[face[2] as usize],
                ];
                face_mask[i] =
                    sides[0] * sides[1] <= 0 || sides[1] * sides[2] <= 0 || sides[0] * sides[2] <= 0;
            }
        }

        // 3) Calculate the face edge ids for just the faces in face_mask.
        let face_edge_ids = its_face_edge_ids_masked(mesh, &face_mask);

        // 4) Slice the "face_mask" triangles, collecting line segments.
        if trafo_identity {
            lines.push(slice_make_lines_single(
                &mesh.vertices,
                &|p: Vertex| Vertex::new(scaled_f32(p.x), scaled_f32(p.y), p.z),
                &mesh.indices,
                &face_edge_ids,
                plane_z,
                &|face_idx| face_mask[face_idx],
            ));
        } else {
            lines.push(slice_make_lines_single(
                &mesh.vertices,
                &|p: Vertex| tf.apply(p),
                &mesh.indices,
                &face_edge_ids,
                plane_z,
                &|face_idx| face_mask[face_idx],
            ));
        }
    }

    // 5) Chain the line segments.
    let mut layers = make_loops_all(&mut lines, params, &|| {});
    debug_assert_eq!(layers.len(), 1);
    layers.remove(0)
}

/// `slice_mesh_ex(mesh, zs, params, throw_on_cancel)`.
///
/// See [`make_expolygons`] for what the `ClipperUtils`-dependent part currently does.
pub fn slice_mesh_ex(
    mesh: &IndexedTriangleSet,
    zs: &[f32],
    params: &MeshSlicingParamsEx,
    throw_on_cancel: &(dyn Fn() + Sync),
) -> Vec<ExPolygons> {
    let layers_p = {
        let mut slicing_params = params.base.clone();
        if slicing_params.mode == SlicingMode::PositiveLargestContour {
            slicing_params.mode = SlicingMode::Positive;
        }
        if slicing_params.mode_below == SlicingMode::PositiveLargestContour {
            slicing_params.mode_below = SlicingMode::Positive;
        }
        slice_mesh(mesh, zs, &slicing_params, throw_on_cancel)
    };

    let mut layers: Vec<ExPolygons> = vec![ExPolygons::new(); layers_p.len()];
    layers
        .par_iter_mut()
        .zip(layers_p.into_par_iter())
        .enumerate()
        .for_each(|(layer_id, (expolygons, loops))| {
            throw_on_cancel();
            // scaled<float>(params.resolution)
            let resolution = (params.resolution / scaling_factor()) as f32;
            let this_mode = if layer_id < params.base.slicing_mode_normal_below_layer {
                params.base.mode_below
            } else {
                params.base.mode
            };
            make_expolygons(
                &loops,
                params.closing_radius,
                params.extra_offset,
                this_mode,
                expolygons,
            );
            // FIXME (upstream): simplify.
            if this_mode == SlicingMode::PositiveLargestContour {
                keep_largest_contour_only(expolygons);
            }
            if resolution != 0.0 {
                let mut simplified: ExPolygons = Vec::with_capacity(expolygons.len());
                for ex in expolygons.iter() {
                    simplified.extend(ex.simplify(resolution as f64));
                }
                *expolygons = simplified;
            }
        });

    layers
}

// ---------------------------------------------------------------------------
// Slab projection
// ---------------------------------------------------------------------------

/// `SlabLines`: the two line sets a slab projection collects, for projecting triangle
/// sets onto slice slabs.
#[derive(Clone, Debug, Default)]
pub struct SlabLines {
    /// Intersection lines of a slice with a triangle set, CCW oriented.
    pub at_slice: Vec<IntersectionLines>,
    /// Projections of triangle set boundary lines into the layer below (for projection
    /// from the top) or into the layer above (for projection from the bottom). In both
    /// cases the intersection lines are CCW oriented.
    pub between_slices: Vec<IntersectionLines>,
}

/// `FaceOrientation`: orientation of the face normal in regard to a XY plane pointing
/// upwards.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FaceOrientation {
    /// Z component of the normal is positive.
    Up,
    /// Z component of the normal is negative.
    Down,
    /// Z component of the normal is zero.
    Vertical,
    /// Triangle is degenerate, thus its normal is undefined. Degenerate triangles are
    /// still sliced, for the connectivity information they carry.
    Degenerate,
}

/// `to_2d(v).cast<coord_t>()` on a vertex whose XY are already scaled.
#[inline]
fn to_2d_scaled(v: Vertex) -> Point {
    Point::new(v.x as CoordT, v.y as CoordT)
}

/// What one facet contributed to a [`SlabLines`], as `(line_id, line)` pairs.
///
/// Upstream appends straight into the shared `SlabLines` from a `tbb::parallel_for` under
/// a 64-way mutex array, so the order inside one bucket depends on thread scheduling.
/// One bucket per facet, merged in facet order, reproduces the single-threaded order
/// exactly and is reproducible run to run (see the module doc and AGENTS.md rule 4).
#[derive(Default)]
struct FacetSlabLines {
    at_slice: Vec<(usize, IntersectionLine)>,
    between_slices: Vec<(usize, IntersectionLine)>,
}

/// `slice_facet_with_slabs<ProjectionFromTop>`: classify one triangle against the whole Z
/// stack, emitting both its on-slice lines and its in-between-slices (slab) lines.
///
/// `num_edges` is the total edge count; the top plane's edge IDs are offset by it so that
/// chaining can run from the bottom plane of a slab to its top plane and back.
#[allow(clippy::too_many_arguments)]
fn slice_facet_with_slabs<const PROJECTION_FROM_TOP: bool>(
    // Scaled or unscaled vertices, as `slice_mesh_slabs` prepared them.
    mesh_vertices: &[Vertex],
    mesh_triangles: &[TriangleVertexIndices],
    facet_idx: usize,
    facet_neighbors: &Vec3i32,
    facet_edge_ids: &Vec3i32,
    num_edges: i32,
    zs: &[f32],
    out: &mut FacetSlabLines,
) {
    let indices = mesh_triangles[facet_idx];
    let vertices = [
        mesh_vertices[indices[0] as usize],
        mesh_vertices[indices[1] as usize],
        mesh_vertices[indices[2] as usize],
    ];

    // find facet extents
    let min_z = vertices[0].z.min(vertices[1].z.min(vertices[2].z));
    let max_z = vertices[0].z.max(vertices[1].z.max(vertices[2].z));
    let horizontal = min_z == max_z;

    // find layer extents
    // first layer whose slice_z is >= min_z
    let min_layer = zs.partition_point(|&z| z < min_z);
    // first layer whose slice_z is > max_z
    let max_layer = min_layer + zs[min_layer..].partition_point(|&z| z <= max_z);
    debug_assert!(min_layer == zs.len() || zs[min_layer] >= min_z);
    debug_assert!(max_layer == zs.len() || zs[max_layer] > max_z);

    // `emit_slab_edge`.
    let emit_slab_edge =
        |out: &mut FacetSlabLines, mut il: IntersectionLine, slab_id: usize, reverse: bool| {
            if reverse {
                il.reverse();
            }
            out.between_slices.push((slab_id, il));
        };

    if min_layer == max_layer || horizontal {
        // Horizontal face, or a nearly horizontal face that fits between two layers or
        // below the bottom most or above the top most layer.
        if horizontal && min_layer != zs.len() && zs[min_layer] == min_z {
            // Slicing a horizontal triangle with a slicing plane. The triangle has to be
            // upwards facing for ProjectionFromTop and downwards facing otherwise.
            debug_assert!(min_layer != max_layer);
            // Slicing plane with which the triangle is coplanar.
            let slice_id = min_layer;
            // Project the coplanar bottom facing triangles to the plane above the slicing
            // plane to match the behavior of slice_mesh() / slice_mesh_ex(), where the
            // slicing plane slices the top facing surfaces but misses the bottom facing
            // ones.
            let line_id = if PROJECTION_FROM_TOP {
                slice_id
            } else {
                slice_id + 1
            };
            if PROJECTION_FROM_TOP || line_id < zs.len() {
                for iedge in 0..3usize {
                    if facet_neighbors[iedge] == -1 {
                        let i = iedge;
                        let j = (i + 1) % 3;
                        debug_assert!(vertices[i].z == zs[slice_id]);
                        debug_assert!(vertices[j].z == zs[slice_id]);
                        // Don't flip the FacetEdgeType::Top edge, it will be flipped when
                        // chaining.
                        out.at_slice.push((
                            line_id,
                            IntersectionLine {
                                a: to_2d_scaled(vertices[i]),
                                b: to_2d_scaled(vertices[j]),
                                a_id: indices[i],
                                b_id: indices[j],
                                edge_a_id: -1,
                                edge_b_id: -1,
                                edge_type: if PROJECTION_FROM_TOP {
                                    FacetEdgeType::Bottom
                                } else {
                                    FacetEdgeType::Top
                                },
                                flags: 0,
                            },
                        ));
                    }
                }
            }
        } else {
            // Triangle is completely between two slicing planes. It may or may not be
            // horizontal, which does not matter for the processing of such a triangle.
            let mut slab_id;
            if PROJECTION_FROM_TOP {
                if max_layer == 0 {
                    // Not slicing the triangle and it is below the lowest layer.
                    return;
                }
                // Not slicing the triangle and it could be projected into a slab.
                slab_id = max_layer;
            } else {
                // projection from bottom
                if min_layer == zs.len() {
                    // Not slicing the triangle and it is above the highest layer.
                    return;
                }
                slab_id = min_layer;
            }
            if PROJECTION_FROM_TOP {
                slab_id -= 1;
            }
            for iedge in 0..3usize {
                if facet_neighbors[iedge] == -1 {
                    let i = iedge;
                    let j = (i + 1) % 3;
                    emit_slab_edge(
                        out,
                        IntersectionLine {
                            a: to_2d_scaled(vertices[i]),
                            b: to_2d_scaled(vertices[j]),
                            a_id: indices[i],
                            b_id: indices[j],
                            edge_a_id: -1,
                            edge_b_id: -1,
                            edge_type: FacetEdgeType::Slab,
                            flags: 0,
                        },
                        slab_id,
                        !PROJECTION_FROM_TOP,
                    );
                }
            }
        }
    } else {
        // The triangle is not horizontal and at least a single slicing plane intersects it.
        let idx_vertex_lowest = if vertices[1].z == min_z {
            1
        } else if vertices[2].z == min_z {
            2
        } else {
            0
        };
        let mut il_prev = IntersectionLine::default();
        for it in min_layer..max_layer {
            let mut il = IntersectionLine::default();
            let mut slice_type = slice_facet(
                zs[it],
                &vertices,
                &indices,
                facet_edge_ids,
                idx_vertex_lowest,
                false,
                &mut il,
            );
            // NoSlice: one and exactly one vertex is touching the slicing plane.
            if slice_type != FacetSliceType::NoSlice {
                if il.edge_type == FacetEdgeType::Top || il.edge_type == FacetEdgeType::Bottom {
                    // The non-horizontal triangle is being sliced at one of its edges. If
                    // the edge is open (it has no neighbor), add it. If it has a neighbor,
                    // add it as TopBottom, and do it just once.
                    debug_assert!(il.a_id != -1 && il.b_id != -1);
                    debug_assert!(il.edge_a_id == -1 && il.edge_b_id == -1);
                    // Identify the edge ID from the edge vertices.
                    let edge_id: usize = if slice_type == FacetSliceType::Cutting {
                        // The edge is oriented CCW along the face perimeter.
                        debug_assert!(il.edge_type == FacetEdgeType::Bottom);
                        if il.a_id == indices[0] {
                            0
                        } else if il.a_id == indices[1] {
                            1
                        } else {
                            2
                        }
                    } else {
                        // The edge is oriented CW along the face perimeter.
                        debug_assert!(slice_type == FacetSliceType::Slicing);
                        debug_assert!(il.edge_type == FacetEdgeType::Top);
                        if il.b_id == indices[0] {
                            0
                        } else if il.b_id == indices[1] {
                            1
                        } else {
                            2
                        }
                    };
                    if facet_neighbors[edge_id] == -1 {
                        // Save the open edge for sure.
                        slice_type = FacetSliceType::Slicing;
                    } else if il.edge_type == FacetEdgeType::Top {
                        // Indicate that the edge belongs to both the slab below and above
                        // the plane.
                        debug_assert!(slice_type == FacetSliceType::Slicing);
                        il.edge_type = FacetEdgeType::TopBottom;
                    } else {
                        // Don't add this edge: the neighbor triangle will add the same
                        // edge as FacetEdgeType::TopBottom.
                        debug_assert!(slice_type == FacetSliceType::Cutting);
                        debug_assert!(il.edge_type == FacetEdgeType::Bottom);
                    }
                }
                if slice_type == FacetSliceType::Slicing {
                    if !PROJECTION_FROM_TOP {
                        il.reverse();
                    }
                    out.at_slice.push((it, il));
                }
            }
            if !PROJECTION_FROM_TOP || it != 0 {
                let slab_id = if PROJECTION_FROM_TOP { it - 1 } else { it };
                // Try to project unbound edges.
                for iedge in 0..3usize {
                    if facet_neighbors[iedge] == -1 {
                        // Unbound edge.
                        let edge_id = facet_edge_ids[iedge];
                        let intersects_this = il.edge_a_id == edge_id || il.edge_b_id == edge_id;
                        let intersects_prev = il_prev.edge_a_id == edge_id || il_prev.edge_b_id == edge_id;
                        let i = iedge;
                        let j = (i + 1) % 3;
                        debug_assert!(
                            (!intersects_this && !intersects_prev) || vertices[j].z != vertices[i].z
                        );
                        let edge_up = vertices[j].z > vertices[i].z;
                        if intersects_this && intersects_prev {
                            // Intersects both, emit the segment between these intersections.
                            emit_slab_edge(
                                out,
                                IntersectionLine {
                                    a: if il_prev.edge_a_id == edge_id {
                                        il_prev.a
                                    } else {
                                        il_prev.b
                                    },
                                    b: if il.edge_a_id == edge_id { il.a } else { il.b },
                                    a_id: -1,
                                    b_id: -1,
                                    edge_a_id: edge_id,
                                    edge_b_id: edge_id + num_edges,
                                    edge_type: FacetEdgeType::Slab,
                                    flags: 0,
                                },
                                slab_id,
                                PROJECTION_FROM_TOP != edge_up,
                            );
                        } else if intersects_this {
                            // Intersects just the top plane, may touch the bottom plane.
                            debug_assert!(
                                (vertices[i].z > zs[it] && vertices[j].z < zs[it])
                                    || (vertices[i].z < zs[it] && vertices[j].z > zs[it])
                            );
                            emit_slab_edge(
                                out,
                                IntersectionLine {
                                    a: to_2d_scaled(if edge_up { vertices[i] } else { vertices[j] }),
                                    b: if il.edge_a_id == edge_id { il.a } else { il.b },
                                    a_id: if edge_up { indices[i] } else { indices[j] },
                                    b_id: -1,
                                    edge_a_id: -1,
                                    edge_b_id: edge_id + num_edges,
                                    edge_type: FacetEdgeType::Slab,
                                    flags: 0,
                                },
                                slab_id,
                                PROJECTION_FROM_TOP != edge_up,
                            );
                        } else if intersects_prev {
                            // Intersects just the bottom plane, may touch the top vertex.
                            debug_assert!(zs[it] <= max_z);
                            debug_assert!(
                                (vertices[i].z > zs[it - 1] && vertices[j].z < zs[it - 1])
                                    || (vertices[i].z < zs[it - 1] && vertices[j].z > zs[it - 1])
                            );
                            emit_slab_edge(
                                out,
                                IntersectionLine {
                                    a: if il_prev.edge_a_id == edge_id {
                                        il_prev.a
                                    } else {
                                        il_prev.b
                                    },
                                    b: to_2d_scaled(if edge_up { vertices[j] } else { vertices[i] }),
                                    a_id: -1,
                                    b_id: if edge_up { indices[j] } else { indices[i] },
                                    edge_a_id: edge_id,
                                    edge_b_id: -1,
                                    edge_type: FacetEdgeType::Slab,
                                    flags: 0,
                                },
                                slab_id,
                                PROJECTION_FROM_TOP != edge_up,
                            );
                        } else {
                            let zi = vertices[i].z;
                            let zj = vertices[j].z;
                            if zi < zs[it] || zj < zs[it] {
                                // The edge intersects neither the current plane nor the
                                // previous one, so both points have to be inside the slab.
                                debug_assert!(zi <= zs[it] && zj <= zs[it]);
                                // Is it inside the slab?
                                let mut inside_slab = true;
                                if it != min_layer {
                                    let z_prev = zs[it - 1];
                                    debug_assert!(z_prev >= zs[min_layer] && z_prev < zs[it]);
                                    // One point may touch the plane below, the other must not.
                                    inside_slab = zi > z_prev || zj > z_prev;
                                    // Both points have to be inside the slab.
                                    debug_assert!(!inside_slab || (zi >= z_prev && zj >= z_prev));
                                }
                                if inside_slab {
                                    emit_slab_edge(
                                        out,
                                        IntersectionLine {
                                            a: to_2d_scaled(vertices[i]),
                                            b: to_2d_scaled(vertices[j]),
                                            a_id: indices[i],
                                            b_id: indices[j],
                                            edge_a_id: -1,
                                            edge_b_id: -1,
                                            edge_type: FacetEdgeType::Slab,
                                            flags: 0,
                                        },
                                        slab_id,
                                        !PROJECTION_FROM_TOP,
                                    );
                                }
                            }
                        }
                    }
                }
            }
            il_prev = il;
        }
        if PROJECTION_FROM_TOP || max_layer != zs.len() {
            // Try to project unbound edges above the last slicing plane to the last slab.
            // Last layer slicing this triangle.
            let it = max_layer - 1;
            let slab_id = if PROJECTION_FROM_TOP {
                max_layer - 1
            } else {
                max_layer
            };
            for iedge in 0..3usize {
                if facet_neighbors[iedge] == -1 {
                    // Unbound edge.
                    let edge_id = facet_edge_ids[iedge];
                    let i = iedge;
                    let j = (i + 1) % 3;
                    if il_prev.edge_a_id == edge_id || il_prev.edge_b_id == edge_id {
                        // Intersects just the bottom plane, may touch the top vertex.
                        debug_assert!(
                            (vertices[i].z > zs[it] && vertices[j].z < zs[it])
                                || (vertices[i].z < zs[it] && vertices[j].z > zs[it])
                        );
                        let edge_up = vertices[j].z > vertices[i].z;
                        emit_slab_edge(
                            out,
                            IntersectionLine {
                                a: if il_prev.edge_a_id == edge_id {
                                    il_prev.a
                                } else {
                                    il_prev.b
                                },
                                b: to_2d_scaled(if edge_up { vertices[j] } else { vertices[i] }),
                                a_id: -1,
                                b_id: if edge_up { indices[j] } else { indices[i] },
                                edge_a_id: edge_id,
                                edge_b_id: -1,
                                edge_type: FacetEdgeType::Slab,
                                flags: 0,
                            },
                            slab_id,
                            PROJECTION_FROM_TOP != edge_up,
                        );
                    } else {
                        let zi = vertices[i].z;
                        let zj = vertices[j].z;
                        if zi > zs[it] || zj > zs[it] {
                            // The edge intersects neither the current plane nor the
                            // previous one, so both points have to be inside the slab.
                            debug_assert!(zi >= zs[it] && zj >= zs[it]);
                            debug_assert!(
                                max_layer == zs.len() || (zi < zs[max_layer] && zj < zs[max_layer])
                            );
                            emit_slab_edge(
                                out,
                                IntersectionLine {
                                    a: to_2d_scaled(vertices[i]),
                                    b: to_2d_scaled(vertices[j]),
                                    a_id: indices[i],
                                    b_id: indices[j],
                                    edge_a_id: -1,
                                    edge_b_id: -1,
                                    edge_type: FacetEdgeType::Slab,
                                    flags: 0,
                                },
                                slab_id,
                                !PROJECTION_FROM_TOP,
                            );
                        }
                    }
                }
            }
        }
    }
}

/// `slice_slabs_make_lines`: produce the on-slice and between-slices lines, returning the
/// top / bottom [`SlabLines`].
#[allow(clippy::too_many_arguments)]
fn slice_slabs_make_lines(
    vertices: &[Vertex],
    indices: &[TriangleVertexIndices],
    face_neighbors: &[Vec3i32],
    face_edge_ids: &[Vec3i32],
    // Total number of edges. All face_edge_ids are lower than num_edges; num_edges is used
    // to distinguish between intersections with the top and the bottom plane.
    num_edges: i32,
    face_orientation: &[FaceOrientation],
    zs: &[f32],
    top: bool,
    bottom: bool,
    throw_on_cancel_fn: &(dyn Fn() + Sync),
) -> (SlabLines, SlabLines) {
    let per_face: Vec<(FacetSlabLines, FacetSlabLines)> = (0..indices.len())
        .into_par_iter()
        .map(|face_idx| {
            if (face_idx & 0x0ffff) == 0 {
                throw_on_cancel_fn();
            }
            let fo = face_orientation[face_idx];
            let edge_ids = face_edge_ids[face_idx];
            let mut out_top = FacetSlabLines::default();
            let mut out_bottom = FacetSlabLines::default();
            if top && (fo == FaceOrientation::Up || fo == FaceOrientation::Degenerate) {
                let mut neighbors = face_neighbors[face_idx];
                // Reset neighborship of this triangle in case the other triangle is
                // oriented backwards from this one.
                for i in 0..3usize {
                    if neighbors[i] != -1 {
                        let fo2 = face_orientation[neighbors[i] as usize];
                        if fo2 != FaceOrientation::Up && fo2 != FaceOrientation::Degenerate {
                            neighbors[i] = -1;
                        }
                    }
                }
                slice_facet_with_slabs::<true>(
                    vertices,
                    indices,
                    face_idx,
                    &neighbors,
                    &edge_ids,
                    num_edges,
                    zs,
                    &mut out_top,
                );
            }
            if bottom && (fo == FaceOrientation::Down || fo == FaceOrientation::Degenerate) {
                let mut neighbors = face_neighbors[face_idx];
                for i in 0..3usize {
                    if neighbors[i] != -1 {
                        let fo2 = face_orientation[neighbors[i] as usize];
                        if fo2 != FaceOrientation::Down && fo2 != FaceOrientation::Degenerate {
                            neighbors[i] = -1;
                        }
                    }
                }
                slice_facet_with_slabs::<false>(
                    vertices,
                    indices,
                    face_idx,
                    &neighbors,
                    &edge_ids,
                    num_edges,
                    zs,
                    &mut out_bottom,
                );
            }
            (out_top, out_bottom)
        })
        .collect();

    let mut lines_top = SlabLines::default();
    let mut lines_bottom = SlabLines::default();
    if top {
        lines_top.at_slice = vec![IntersectionLines::new(); zs.len()];
        lines_top.between_slices = vec![IntersectionLines::new(); zs.len()];
    }
    if bottom {
        lines_bottom.at_slice = vec![IntersectionLines::new(); zs.len()];
        lines_bottom.between_slices = vec![IntersectionLines::new(); zs.len()];
    }
    for (face_top, face_bottom) in per_face {
        for (id, il) in face_top.at_slice {
            lines_top.at_slice[id].push(il);
        }
        for (id, il) in face_top.between_slices {
            lines_top.between_slices[id].push(il);
        }
        for (id, il) in face_bottom.at_slice {
            lines_bottom.at_slice[id].push(il);
        }
        for (id, il) in face_bottom.between_slices {
            lines_bottom.between_slices[id].push(il);
        }
    }
    (lines_top, lines_bottom)
}

/// `make_slab_loops<ProjectionFromTop>`: chain each slab's on-slice and between-slices
/// lines into closed loops.
///
/// Unlike [`make_loops`] this runs the greedy triangle-connectivity chaining only: a slab
/// boundary closes by construction, so upstream asserts that no open polyline survives and
/// only logs if one does.
fn make_slab_loops<const PROJECTION_FROM_TOP: bool>(
    lines: &SlabLines,
    // To differentiate edge IDs of the top plane from the edge IDs of the bottom plane for
    // chaining.
    num_edges: i32,
    throw_on_cancel: &(dyn Fn() + Sync),
) -> Vec<Polygons> {
    debug_assert!(!lines.at_slice.is_empty() && lines.at_slice.len() == lines.between_slices.len());
    let n = lines.at_slice.len() as i32;
    let mut layers: Vec<Polygons> = vec![Polygons::new(); lines.at_slice.len()];
    layers.par_iter_mut().enumerate().for_each(|(idx, loops)| {
        let line_idx = idx as i32;
        if (line_idx & 0x0ffff) == 0 {
            throw_on_cancel();
        }
        let slice_below = if PROJECTION_FROM_TOP {
            line_idx
        } else {
            line_idx - 1
        };
        let slice_above = if PROJECTION_FROM_TOP {
            line_idx + 1
        } else {
            line_idx
        };
        let has_slice_below = PROJECTION_FROM_TOP || line_idx > 0;
        let has_slice_above = !PROJECTION_FROM_TOP || line_idx + 1 < n;
        let mut nlines = lines.between_slices[idx].len();
        if has_slice_below {
            nlines += lines.at_slice[slice_below as usize].len();
        }
        if has_slice_above {
            nlines += lines.at_slice[slice_above as usize].len();
        }
        if nlines == 0 {
            return;
        }
        let mut input: IntersectionLines = IntersectionLines::with_capacity(nlines);
        if has_slice_below {
            for l in &lines.at_slice[slice_below as usize] {
                if l.edge_type != FacetEdgeType::Top {
                    input.push(*l);
                }
            }
        }
        // Edges in between slice_below and slice_above. Edge IDs of end points on
        // in-between lines that touch the layer above are already increased with num_edges.
        input.extend_from_slice(&lines.between_slices[idx]);
        if has_slice_above {
            for lsrc in &lines.at_slice[slice_above as usize] {
                if lsrc.edge_type != FacetEdgeType::Bottom {
                    let mut l = *lsrc;
                    l.reverse();
                    // Differentiate edge IDs of the top plane from the edge IDs of the
                    // bottom plane for chaining.
                    if l.edge_a_id >= 0 {
                        l.edge_a_id += num_edges;
                    }
                    if l.edge_b_id >= 0 {
                        l.edge_b_id += num_edges;
                    }
                    input.push(l);
                }
            }
        }
        if input.is_empty() {
            return;
        }
        let mut open_polylines: Vec<OpenPolyline> = Vec::new();
        chain_lines_by_triangle_connectivity(&mut input, loops, &mut open_polylines);
        debug_assert!(!loops.is_empty());
        debug_assert!(open_polylines.is_empty());
    });
    layers
}

/// `slice_mesh_slabs(mesh, zs, trafo, out_top, out_bottom, vertical_points, throw_on_cancel)`.
///
/// Slice a triangle set with a set of Z slabs (thick layers). The effect is similar to
/// producing the usual top / bottom layers from a sliced mesh by subtracting `layer[i]`
/// from `layer[i - 1]` for the top surfaces resp. `layer[i]` from `layer[i + 1]` for the
/// bottom surfaces, except that the triangle set this function processes may not cover the
/// whole top resp. bottom surface. Top resp. bottom surfaces are produced only if
/// `out_top` resp. `out_bottom` is `Some`.
pub fn slice_mesh_slabs(
    mesh: &IndexedTriangleSet,
    // Unscaled Zs
    zs: &[f32],
    trafo: &Transform3d,
    out_top: Option<&mut Vec<Polygons>>,
    out_bottom: Option<&mut Vec<Polygons>>,
    mut vertical_points: Option<&mut Vec<(Vec3f, Vec3f)>>,
    throw_on_cancel: &(dyn Fn() + Sync),
) {
    let vertices_transformed = transform_mesh_vertices_for_slicing(mesh, trafo);
    let mirrored_sign: CoordT = if trafo.linear.determinant() < 0.0 { -1 } else { 1 };

    let mut face_orientation: Vec<FaceOrientation> = vec![FaceOrientation::Up; mesh.indices.len()];
    for (tri_idx, tri) in mesh.indices.iter().enumerate() {
        let fa = vertices_transformed[tri[0] as usize];
        let fb = vertices_transformed[tri[1] as usize];
        let fc = vertices_transformed[tri[2] as usize];
        debug_assert!(fa != fb && fa != fc && fb != fc);
        let a = to_2d_scaled(fa);
        let b = to_2d_scaled(fb);
        let c = to_2d_scaled(fc);
        // cross2((b - a).cast<int64_t>(), (c - b).cast<int64_t>()) * mirrored_sign; CoordT
        // is already i64.
        let d = ((b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x)) * mirrored_sign;
        let fo = if d > 0 {
            FaceOrientation::Up
        } else if d < 0 {
            FaceOrientation::Down
        } else {
            // Is the triangle vertical or degenerate?
            let fo = if fa == fb || fa == fc || fb == fc {
                FaceOrientation::Degenerate
            } else {
                FaceOrientation::Vertical
            };
            if let Some(vp) = vertical_points.as_deref_mut() {
                if fo == FaceOrientation::Vertical {
                    // (fb - fa).cross(fc - fa).normalized()
                    let n = (fb - fa).cross(fc - fa);
                    let len = n.norm();
                    let centroid = fa + fb + fc;
                    vp.push((
                        Vec3f::new(centroid.x / 3.0, centroid.y / 3.0, centroid.z / 3.0),
                        Vec3f::new(n.x / len, n.y / len, n.z / len),
                    ));
                }
            }
            fo
        };
        face_orientation[tri_idx] = fo;
    }

    let face_neighbors = its_face_neighbors_par(mesh);
    let (face_edge_ids, num_edges) = its_face_edge_ids_from_neighbors(mesh, &face_neighbors, true);
    let (lines_top, lines_bottom) = slice_slabs_make_lines(
        &vertices_transformed,
        &mesh.indices,
        &face_neighbors,
        &face_edge_ids,
        num_edges,
        &face_orientation,
        zs,
        out_top.is_some(),
        out_bottom.is_some(),
        throw_on_cancel,
    );

    throw_on_cancel();

    if let Some(out) = out_top {
        *out = make_slab_loops::<true>(&lines_top, num_edges, throw_on_cancel);
    }
    if let Some(out) = out_bottom {
        *out = make_slab_loops::<false>(&lines_bottom, num_edges, throw_on_cancel);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::point::Vec3d;
    use crate::triangle_mesh::{its_make_cube, its_make_cylinder};

    fn zs(from: f32, step: f32, n: usize) -> Vec<f32> {
        (0..n).map(|i| from + step * i as f32).collect()
    }

    #[test]
    fn slice_cube_produces_one_square_per_layer() {
        // A 20 mm cube standing at z in [0, 20], sliced at the mid-height of every
        // 0.2 mm layer.
        let cube = its_make_cube(20.0, 20.0, 20.0);
        let zs = zs(0.1, 0.2, 100);
        let layers = slice_mesh(&cube, &zs, &MeshSlicingParams::default(), &|| {});
        assert_eq!(layers.len(), 100);
        for (i, polys) in layers.iter().enumerate() {
            assert_eq!(polys.len(), 1, "layer {i} is not a single loop");
            let area = polys[0].area() * crate::libslic3r::scaling_factor().powi(2);
            assert!((area.abs() - 400.0).abs() < 0.01, "layer {i} area {area} != 400");
            assert!(area > 0.0, "layer {i} contour is not CCW");
        }
    }

    #[test]
    fn slice_single_plane_matches_multi_plane() {
        let cube = its_make_cube(10.0, 10.0, 10.0);
        let params = MeshSlicingParams::default();
        let multi = slice_mesh(&cube, &[5.0], &params, &|| {});
        let single = slice_mesh_at(&cube, 5.0, &params);
        assert_eq!(multi.len(), 1);
        assert_eq!(multi[0].len(), single.len());
        assert!((multi[0][0].area() - single[0].area()).abs() < 1.0);
    }

    #[test]
    fn slice_cylinder_is_a_closed_convex_loop() {
        let cyl = its_make_cylinder(5.0, 10.0, 2.0 * std::f64::consts::PI / 180.0);
        let layers = slice_mesh(&cyl, &[1.0, 5.0, 9.0], &MeshSlicingParams::default(), &|| {});
        for polys in &layers {
            assert_eq!(polys.len(), 1);
            let area = polys[0].area() * crate::libslic3r::scaling_factor().powi(2);
            // 180-gon inscribed in r = 5: area = 0.5 * n * r^2 * sin(2 pi / n).
            let expected = 0.5 * 180.0 * 25.0 * (2.0 * std::f64::consts::PI / 180.0).sin();
            assert!((area - expected).abs() < 0.01, "area {area} != {expected}");
        }
    }

    #[test]
    fn empty_above_and_below_the_mesh() {
        let cube = its_make_cube(10.0, 10.0, 10.0);
        let layers = slice_mesh(&cube, &[-1.0, 5.0, 11.0], &MeshSlicingParams::default(), &|| {});
        assert!(layers[0].is_empty());
        assert_eq!(layers[1].len(), 1);
        assert!(layers[2].is_empty());
    }

    // -----------------------------------------------------------------------
    // Golden tests against tests/fixtures/accuracy_validation.
    // -----------------------------------------------------------------------

    fn fixture_dir() -> std::path::PathBuf {
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures/accuracy_validation")
    }

    /// Slice a fixture at `layer_height`, one plane per layer at its mid-height.
    fn slice_fixture(name: &str, layer_height: f32) -> (Vec<Polygons>, Vec<f32>) {
        let mesh = crate::triangle_mesh::TriangleMesh::read_stl_file(fixture_dir().join(name), true)
            .unwrap_or_else(|e| panic!("cannot read fixture {name}: {e}"));
        let bb = mesh.bounding_box();
        let height = (bb.max.z - bb.min.z) as f32;
        let n = (height / layer_height).round() as usize;
        let zs: Vec<f32> = (0..n)
            .map(|i| bb.min.z as f32 + 0.5 * layer_height + layer_height * i as f32)
            .collect();
        let layers = slice_mesh(&mesh.its, &zs, &MeshSlicingParams::default(), &|| {});
        (layers, zs)
    }

    fn unscaled_area(p: &Polygon) -> f64 {
        p.area() * crate::libslic3r::scaling_factor().powi(2)
    }

    fn unscaled_perimeter(p: &Polygon) -> f64 {
        let n = p.points.len();
        let mut len = 0.0;
        for i in 0..n {
            len += p.points[i].distance_to(p.points[(i + 1) % n]);
        }
        len * crate::libslic3r::scaling_factor()
    }

    #[test]
    fn fixture_m1_calibration_cube_slices_into_100_squares() {
        let (layers, _) = slice_fixture("M1_calibration_cube_20mm.stl", 0.2);
        assert_eq!(layers.len(), 100, "20 mm at 0.2 mm must give 100 layers");
        for (i, polys) in layers.iter().enumerate() {
            assert_eq!(polys.len(), 1, "layer {i} is not a single loop");
            let area = unscaled_area(&polys[0]);
            assert!(area > 0.0, "layer {i} contour is not CCW");
            assert!((area - 400.0).abs() < 0.01, "layer {i} area {area} != 400");
            let perimeter = unscaled_perimeter(&polys[0]);
            assert!(
                (perimeter - 80.0).abs() < 0.01,
                "layer {i} perimeter {perimeter} != 80"
            );
        }
    }

    #[test]
    fn fixture_m4_thin_wall_cylinder_slices_into_annuli() {
        let (layers, _) = slice_fixture("M4_thin_wall_cylinder.stl", 0.2);
        assert_eq!(layers.len(), 200, "40 mm at 0.2 mm must give 200 layers");
        let mut outer_area = None;
        let mut inner_area = None;
        for (i, polys) in layers.iter().enumerate() {
            assert_eq!(polys.len(), 2, "layer {i} is not an annulus");
            let contours: Vec<&Polygon> = polys.iter().filter(|p| p.area() > 0.0).collect();
            let holes: Vec<&Polygon> = polys.iter().filter(|p| p.area() < 0.0).collect();
            assert_eq!(contours.len(), 1, "layer {i} has {} contours", contours.len());
            assert_eq!(holes.len(), 1, "layer {i} has {} holes", holes.len());
            // The hole must nest inside the contour.
            let ex = make_expolygons_from_loops(polys.clone());
            assert_eq!(ex.len(), 1, "layer {i} did not nest into one ExPolygon");
            assert_eq!(ex[0].holes.len(), 1, "layer {i} lost its hole");
            // A straight-walled tube: every layer is the same annulus.
            let a_out = unscaled_area(contours[0]);
            let a_in = -unscaled_area(holes[0]);
            assert!(a_in < a_out, "layer {i}: hole is not smaller than the contour");
            match (outer_area, inner_area) {
                (None, None) => {
                    outer_area = Some(a_out);
                    inner_area = Some(a_in);
                }
                (Some(o), Some(n)) => {
                    // Straight walls: the only variation is the float rounding of the
                    // scaled XY coordinates at different Z.
                    assert!((a_out - o).abs() < 0.05, "layer {i} outer area drifted");
                    assert!((a_in - n).abs() < 0.05, "layer {i} inner area drifted");
                }
                _ => unreachable!(),
            }
        }
    }

    #[test]
    fn fixture_m3_bridge_pillars_gains_the_deck_contour_at_z25() {
        let (layers, zs) = slice_fixture("M3_bridge_pillars.stl", 0.2);
        assert_eq!(layers.len(), 150, "30 mm at 0.2 mm must give 150 layers");

        // The first layer whose slice gains a third loop: the bridge deck spanning the
        // two pillars. slice_mesh() returns raw loops, so the deck is a separate contour
        // overlapping the two pillar contours; a ClipperUtils union (slice_mesh_ex with
        // clipper_utils in place) is what would collapse the three into one contour.
        let merge_layer = layers
            .iter()
            .position(|l| l.len() > 2)
            .expect("the deck never appears");
        assert_eq!(merge_layer, 125);
        assert!((zs[merge_layer] - 25.1).abs() < 1e-4);

        for (i, polys) in layers.iter().enumerate() {
            if i < merge_layer {
                // Two 10 x 10 pillars.
                assert_eq!(polys.len(), 2, "layer {i}");
                for p in polys {
                    assert!((unscaled_area(p) - 100.0).abs() < 0.01, "layer {i}");
                    assert!((unscaled_perimeter(p) - 40.0).abs() < 0.01, "layer {i}");
                }
            } else {
                // Two pillars plus the 50 x 10 deck.
                assert_eq!(polys.len(), 3, "layer {i}");
                let total: f64 = polys.iter().map(unscaled_area).sum();
                assert!((total - 700.0).abs() < 0.05, "layer {i} total area {total}");
            }
        }
    }

    /// Slice a fixture into ExPolygons (through Clipper's union), one plane per layer.
    fn slice_fixture_ex(name: &str, layer_height: f32) -> (Vec<ExPolygons>, Vec<f32>) {
        let mesh = crate::triangle_mesh::TriangleMesh::read_stl_file(fixture_dir().join(name), true)
            .unwrap_or_else(|e| panic!("cannot read fixture {name}: {e}"));
        let bb = mesh.bounding_box();
        let height = (bb.max.z - bb.min.z) as f32;
        let n = (height / layer_height).round() as usize;
        let zs: Vec<f32> = (0..n)
            .map(|i| bb.min.z as f32 + 0.5 * layer_height + layer_height * i as f32)
            .collect();
        let layers = slice_mesh_ex(&mesh.its, &zs, &MeshSlicingParamsEx::default(), &|| {});
        (layers, zs)
    }

    #[test]
    fn fixture_m3_bridge_pillars_merge_into_one_contour_at_layer_125() {
        // Same fixture through slice_mesh_ex: Clipper's non-zero union collapses the two
        // pillar contours and the deck contour into a single 50 x 10 contour as soon as
        // the deck appears.
        let (layers, zs) = slice_fixture_ex("M3_bridge_pillars.stl", 0.2);
        assert_eq!(layers.len(), 150);

        let merge_layer = layers
            .iter()
            .position(|l| l.len() == 1)
            .expect("the pillars never merge");
        assert_eq!(merge_layer, 125);
        assert!((zs[merge_layer] - 25.1).abs() < 1e-4);

        for (i, exs) in layers.iter().enumerate() {
            let scale2 = crate::libslic3r::scaling_factor().powi(2);
            if i < merge_layer {
                assert_eq!(exs.len(), 2, "layer {i}");
                for ex in exs {
                    assert!(ex.holes.is_empty(), "layer {i}");
                    assert!((ex.contour.area() * scale2 - 100.0).abs() < 0.01, "layer {i}");
                }
            } else {
                assert_eq!(exs.len(), 1, "layer {i}");
                assert!(exs[0].holes.is_empty(), "layer {i}");
                assert!((exs[0].contour.area() * scale2 - 500.0).abs() < 0.01, "layer {i}");
            }
        }
    }

    #[test]
    fn fixture_m4_thin_wall_cylinder_ex_is_one_expolygon_with_one_hole() {
        let (layers, _) = slice_fixture_ex("M4_thin_wall_cylinder.stl", 0.2);
        assert_eq!(layers.len(), 200);
        for (i, exs) in layers.iter().enumerate() {
            assert_eq!(exs.len(), 1, "layer {i} is not a single ExPolygon");
            assert_eq!(exs[0].holes.len(), 1, "layer {i} is not an annulus");
        }
    }

    /// Indices of the points lying within `max_nm` of the chord between their
    /// two neighbours (the loop is closed).
    fn near_collinear(points: &[crate::point::Point], max_nm: f64) -> Vec<usize> {
        let n = points.len();
        (0..n)
            .filter(|&i| {
                let d2 = crate::line::Line::distance_to_squared_pts(
                    points[i],
                    points[(i + n - 1) % n],
                    points[(i + 1) % n],
                );
                d2.sqrt() <= max_nm
            })
            .collect()
    }

    /// Where `M4-P1`'s "1 nm off the chord" wall points come from, pinned so
    /// nobody mistakes them for a port bug and cleans them away.
    ///
    /// Each side quad of the 48-gon tube is two triangles, so the slice plane
    /// crosses every quad's diagonal as well as its two vertical edges: the raw
    /// loop has 96 points, and every second one is within rounding of the
    /// straight edge it splits. `union_ex` (Clipper, collinear removal only for
    /// *exactly* collinear points) keeps all of them. The 0.0025 mm Douglas-Peucker
    /// of `slice_mesh_ex` (TriangleMeshSlicer.cpp:2038-2044) then drops most but
    /// not all: it always keeps a loop's first point, and it keeps an interior
    /// point that happens to be the farthest from its span's chord. Which ones
    /// survive moves with Z, because the diagonal crossing slides along the
    /// edge. OrcaSlicer 2.3.2 has the same survivors (its layer-10 contour wall
    /// in `M4_P1_*.gcode` carries four of them).
    #[test]
    fn fixture_m4_diagonal_crossings_survive_the_slice_simplify() {
        let mesh = crate::triangle_mesh::TriangleMesh::read_stl_file(
            fixture_dir().join("M4_thin_wall_cylinder.stl"),
            true,
        )
        .expect("fixture");
        // Layers 2..198 of 200: at the very bottom and top the diagonal crossing
        // sits within rounding of a vertex, and the count check below is about
        // the crossings, not about that degenerate case.
        let zs: Vec<f32> = (2..198).map(|i| 0.1 + 0.2 * i as f32).collect();

        let raw = slice_mesh(&mesh.its, &zs, &MeshSlicingParams::default(), &|| {});
        for (i, loops) in raw.iter().enumerate() {
            for l in loops {
                assert_eq!(l.points.len(), 96, "layer {i}: 48 facet edges + 48 diagonals");
                assert_eq!(
                    near_collinear(&l.points, 2.0).len(),
                    48,
                    "layer {i}: every diagonal crossing sits on its edge"
                );
            }
        }

        // `PrintObjectSlice`'s parameters: slice_closing_radius 0.049, resolution 0.0025.
        let params = MeshSlicingParamsEx {
            closing_radius: 0.049,
            resolution: 0.0025,
            ..MeshSlicingParamsEx::default()
        };
        let layers = slice_mesh_ex(&mesh.its, &zs, &params, &|| {});
        let mut survivors_per_layer = Vec::new();
        for (i, exs) in layers.iter().enumerate() {
            assert_eq!(exs.len(), 1);
            let mut survivors = 0;
            for p in std::iter::once(&exs[0].contour).chain(exs[0].holes.iter()) {
                let s = near_collinear(&p.points, 2.0).len();
                assert_eq!(
                    p.points.len(),
                    48 + s,
                    "layer {i}: only diagonal crossings are extra"
                );
                assert!(s < 48, "layer {i}: the simplify removed no diagonal at all");
                survivors += s;
            }
            survivors_per_layer.push(survivors);
        }
        assert!(
            survivors_per_layer.iter().all(|&s| s > 0),
            "every layer keeps at least the loops' first points: {survivors_per_layer:?}"
        );
        let (lo, hi) = (
            survivors_per_layer.iter().min().copied().unwrap_or(0),
            survivors_per_layer.iter().max().copied().unwrap_or(0),
        );
        assert!(lo < hi, "the survivor count moves with Z: {lo}..{hi}");
    }

    #[test]
    fn expolygon_nesting_assigns_holes() {
        // Outer 20x20 square (CCW) with an inner 10x10 hole (CW).
        let outer = Polygon::from_points(vec![
            Point::new_scale(0.0, 0.0),
            Point::new_scale(20.0, 0.0),
            Point::new_scale(20.0, 20.0),
            Point::new_scale(0.0, 20.0),
        ]);
        let hole = Polygon::from_points(vec![
            Point::new_scale(5.0, 5.0),
            Point::new_scale(5.0, 15.0),
            Point::new_scale(15.0, 15.0),
            Point::new_scale(15.0, 5.0),
        ]);
        assert!(outer.area() > 0.0);
        assert!(hole.area() < 0.0);
        let ex = make_expolygons_from_loops(vec![outer, hole]);
        assert_eq!(ex.len(), 1);
        assert_eq!(ex[0].holes.len(), 1);
    }

    // -----------------------------------------------------------------------
    // Slab projection
    // -----------------------------------------------------------------------

    /// A triangle set from literal millimetre vertices and faces.
    fn its_from(verts: &[[f32; 3]], faces: &[[i32; 3]]) -> IndexedTriangleSet {
        IndexedTriangleSet::new(
            faces.to_vec(),
            verts.iter().map(|v| Vertex::new(v[0], v[1], v[2])).collect(),
        )
    }

    fn area_mm2(polys: &Polygons) -> f64 {
        polys
            .iter()
            .map(|p| p.area() * crate::libslic3r::scaling_factor().powi(2))
            .sum()
    }

    /// Two triangles forming a 10 x 10 square at z = 5, wound so that the normal points
    /// **down** (`FaceOrientation::Down`), with the diagonal bound and the four outer
    /// edges open.
    fn down_facing_square(z: f32) -> IndexedTriangleSet {
        its_from(
            &[[0., 0., z], [0., 10., z], [10., 10., z], [10., 0., z]],
            &[[0, 1, 2], [0, 2, 3]],
        )
    }

    /// The same square wound the other way: normal up.
    fn up_facing_square(z: f32) -> IndexedTriangleSet {
        its_from(
            &[[0., 0., z], [0., 10., z], [10., 10., z], [10., 0., z]],
            &[[0, 2, 1], [0, 3, 2]],
        )
    }

    /// A single open triangle whose normal points down, spanning z in [0, 10] and
    /// covering 200 mm² in XY.
    fn down_facing_ramp() -> IndexedTriangleSet {
        its_from(&[[0., 0., 0.], [20., 0., 10.], [0., 20., 10.]], &[[0, 2, 1]])
    }

    fn slabs_bottom(its: &IndexedTriangleSet, zs: &[f32]) -> Vec<Polygons> {
        let mut bottom = Vec::new();
        slice_mesh_slabs(
            its,
            zs,
            &Transform3d::identity(),
            None,
            Some(&mut bottom),
            None,
            &|| {},
        );
        bottom
    }

    fn slabs_top(its: &IndexedTriangleSet, zs: &[f32]) -> Vec<Polygons> {
        let mut top = Vec::new();
        slice_mesh_slabs(
            its,
            zs,
            &Transform3d::identity(),
            Some(&mut top),
            None,
            None,
            &|| {},
        );
        top
    }

    /// A horizontal down-facing patch sitting strictly between two slicing planes belongs
    /// to the slab above it, and comes out CCW.
    #[test]
    fn a_down_facing_patch_between_two_planes_lands_in_the_slab_above_it() {
        let its = down_facing_square(5.0);
        let zs = [4.9f32, 5.1];
        let bottom = slabs_bottom(&its, &zs);
        assert_eq!(bottom.len(), 2);
        assert!(bottom[0].is_empty(), "the slab below the patch is empty");
        assert_eq!(bottom[1].len(), 1, "one loop in the slab above the patch");
        let a = area_mm2(&bottom[1]);
        assert!((a - 100.0).abs() < 1e-6, "projected area {a} != 100 mm²");
        assert!(bottom[1][0].area() > 0.0, "the loop is not CCW");
    }

    /// `FaceOrientation` gates the two directions: a down-facing patch contributes nothing
    /// to the top projection and an up-facing one nothing to the bottom projection. This is
    /// the whole reason painting an enforcer on a *top* surface does nothing.
    #[test]
    fn the_projection_direction_follows_the_face_orientation() {
        let zs = [4.9f32, 5.1];
        assert!(slabs_top(&down_facing_square(5.0), &zs)
            .iter()
            .all(|l| l.is_empty()));
        assert!(slabs_bottom(&up_facing_square(5.0), &zs)
            .iter()
            .all(|l| l.is_empty()));
        // The up-facing patch does land in the top projection, in the slab *below* it.
        let top = slabs_top(&up_facing_square(5.0), &zs);
        assert_eq!(top.len(), 2);
        assert_eq!(top[0].len(), 1);
        assert!(top[1].is_empty());
        assert!((area_mm2(&top[0]) - 100.0).abs() < 1e-6);
    }

    /// A horizontal down-facing patch lying *exactly* on a slicing plane is projected to the
    /// plane **above** it, not to its own plane — upstream's `line_id = slice_id + 1`, which
    /// matches `slice_mesh()`, where a slicing plane slices top facing surfaces and misses
    /// bottom facing ones.
    #[test]
    fn a_down_facing_patch_exactly_on_a_plane_goes_to_the_plane_above() {
        let its = down_facing_square(5.0);
        let bottom = slabs_bottom(&its, &[4.0f32, 5.0, 6.0]);
        assert_eq!(bottom.len(), 3);
        assert!(bottom[0].is_empty());
        assert!(bottom[1].is_empty(), "not the coplanar plane itself");
        assert_eq!(bottom[2].len(), 1);
        let a = area_mm2(&bottom[2]);
        assert!((a - 100.0).abs() < 1e-6, "projected area {a} != 100 mm²");
        assert!(bottom[2][0].area() > 0.0, "the loop is not CCW");
    }

    /// The same patch when there *is* no plane above it: upstream's
    /// `line_id < lines.at_slice.size()` guard drops it rather than indexing off the end.
    #[test]
    fn a_down_facing_patch_on_the_topmost_plane_is_dropped() {
        let its = down_facing_square(5.0);
        let bottom = slabs_bottom(&its, &[4.0f32, 5.0]);
        assert_eq!(bottom.len(), 2);
        assert!(bottom.iter().all(|l| l.is_empty()));
    }

    /// A sloped open triangle is cut into one strip per slab, and the strips tile its XY
    /// projection: no gaps, no overlap. Each strip is bounded below and above by the same
    /// intersection points the neighbouring slab uses, so the areas add up exactly.
    #[test]
    fn a_sloped_down_facing_facet_tiles_the_slabs_it_spans() {
        let its = down_facing_ramp();
        let zs = [1.0f32, 3.0, 5.0, 7.0, 9.0, 11.0];
        let bottom = slabs_bottom(&its, &zs);
        assert_eq!(bottom.len(), 6);
        let mut total = 0.0;
        for (i, layer) in bottom.iter().enumerate() {
            assert_eq!(layer.len(), 1, "slab {i} is not a single loop: {layer:?}");
            let a = area_mm2(layer);
            assert!(a > 0.0, "slab {i} area {a} is not positive / CCW");
            total += a;
        }
        assert!(
            (total - 200.0).abs() < 1e-3,
            "the strips cover {total} mm², not the facet's 200 mm²"
        );
    }

    /// The same facet with a slicing plane passing exactly through two of its vertices, so
    /// the whole top edge is coplanar with the plane and `slice_facet` reports
    /// `FacetEdgeType::Top` instead of a general intersection. The strips must still tile.
    #[test]
    fn a_facet_whose_edge_lies_in_a_slicing_plane_still_tiles() {
        let its = down_facing_ramp();
        // The facet's two upper vertices are at z = 10 and so is the second plane. The third
        // plane is above the whole facet, so slab 2 must come out empty — and that is only
        // true because `make_slab_loops` drops the `FacetEdgeType::Top` line of its slice
        // below, which is exactly the line the coplanar edge produced in `at_slice[1]`.
        let zs = [5.0f32, 10.0, 15.0];
        let bottom = slabs_bottom(&its, &zs);
        assert_eq!(bottom.len(), 3);
        let mut total = 0.0;
        for (i, layer) in bottom.iter().take(2).enumerate() {
            assert_eq!(layer.len(), 1, "slab {i} is not a single loop: {layer:?}");
            let a = area_mm2(layer);
            assert!(a > 0.0, "slab {i} area {a} is not positive / CCW");
            total += a;
        }
        assert!(
            (total - 200.0).abs() < 1e-3,
            "the strips cover {total} mm², not the facet's 200 mm²"
        );
        assert!(
            bottom[2].is_empty(),
            "nothing of the facet reaches the slab above it: {:?}",
            bottom[2]
        );
    }

    /// An open edge whose two ends both sit inside one slab, with one of them exactly on the
    /// plane below it, still belongs to that slab: upstream's `inside_slab` test is
    /// `zi > *it_prev || zj > *it_prev`, so *one* end may touch the plane below. Tightening
    /// that to `&&` drops the edge and the slab's loop no longer closes.
    #[test]
    fn an_open_edge_touching_the_plane_below_is_still_inside_the_slab() {
        // Down-facing, z from 2 to 8, with the first plane exactly at the lowest vertex.
        // The V0-V1 edge runs from z = 2 (on plane 0) to z = 4, entirely inside slab 1.
        let its = its_from(&[[0., 0., 2.], [10., 0., 4.], [0., 10., 8.]], &[[0, 2, 1]]);
        let bottom = slabs_bottom(&its, &[2.0f32, 6.0]);
        assert_eq!(bottom.len(), 2);
        assert!(bottom[0].is_empty(), "nothing lies below the lowest plane");
        assert_eq!(bottom[1].len(), 1, "slab 1 is not a single loop: {:?}", bottom[1]);
        // The part of the facet under z = 6 is the quad (0,0), (10,0), (5,5), (0, 20/3).
        let a = area_mm2(&bottom[1]);
        assert!((a - 125.0 / 3.0).abs() < 1e-3, "slab 1 covers {a} mm², not 125/3");
    }

    /// A facet entirely below the lowest plane contributes nothing when projecting from the
    /// top (upstream's `max_layer == zs.begin()` early return), and one entirely above the
    /// highest plane contributes nothing when projecting from the bottom
    /// (`min_layer == zs.end()`).
    #[test]
    fn a_facet_outside_the_plane_stack_is_dropped() {
        let zs = [4.9f32, 5.1];
        assert!(slabs_top(&up_facing_square(1.0), &zs)
            .iter()
            .all(|l| l.is_empty()));
        assert!(slabs_bottom(&down_facing_square(9.0), &zs)
            .iter()
            .all(|l| l.is_empty()));
    }

    /// `slice_mesh_slabs` reads the mesh through `trafo`: the same patch shifted in Z by the
    /// transform lands in the slab the shifted geometry occupies, and a mirroring transform
    /// (negative determinant) flips which direction the face projects into.
    #[test]
    fn the_trafo_moves_and_mirrors_the_projection() {
        let its = down_facing_square(0.0);
        let zs = [4.9f32, 5.1];
        let lifted = Transform3d::from_translation(Vec3d::new(0., 0., 5.));
        let mut bottom = Vec::new();
        slice_mesh_slabs(&its, &zs, &lifted, None, Some(&mut bottom), None, &|| {});
        assert_eq!(bottom[1].len(), 1);
        assert!((area_mm2(&bottom[1]) - 100.0).abs() < 1e-6);

        // Mirror in X about the patch's own centre and lift it. The 2D winding seen from
        // above flips, but `mirrored_sign` (the determinant's sign) compensates for it, so
        // the face keeps the orientation its winding gives it: it still projects downwards.
        // The loop that comes out is clockwise, though, because the geometry was mirrored
        // and its winding was not fixed. That is upstream's behaviour at this pin, not a
        // choice of this port.
        let mirror = Transform3d {
            linear: crate::point::Matrix3d::from_rows([-1., 0., 0.], [0., 1., 0.], [0., 0., 1.]),
            translation: Vec3d::new(10., 0., 5.),
        };
        let mut bottom = Vec::new();
        let mut top = Vec::new();
        slice_mesh_slabs(
            &its,
            &zs,
            &mirror,
            Some(&mut top),
            Some(&mut bottom),
            None,
            &|| {},
        );
        assert!(
            top.iter().all(|l| l.is_empty()),
            "mirrored_sign keeps the patch down-facing, so nothing projects from the top"
        );
        assert_eq!(bottom[1].len(), 1);
        let a = area_mm2(&bottom[1]);
        assert!((a + 100.0).abs() < 1e-6, "mirrored projection area {a}");
    }

    /// A vertical facet is neither up nor down facing; it is reported through
    /// `vertical_points` as its centroid and unit normal, and projects into neither slab set.
    #[test]
    fn a_vertical_facet_is_reported_through_vertical_points() {
        // A triangle in the x = 0 plane.
        let its = its_from(&[[0., 0., 0.], [0., 10., 0.], [0., 0., 10.]], &[[0, 1, 2]]);
        let zs = [2.0f32, 4.0, 6.0];
        let mut bottom = Vec::new();
        let mut vertical = Vec::new();
        slice_mesh_slabs(
            &its,
            &zs,
            &Transform3d::identity(),
            None,
            Some(&mut bottom),
            Some(&mut vertical),
            &|| {},
        );
        assert!(bottom.iter().all(|l| l.is_empty()));
        assert_eq!(vertical.len(), 1);
        let (centroid, normal) = vertical[0];
        // The centroid's X and Y are scaled, Z is not (that is what
        // `transform_mesh_vertices_for_slicing` produces).
        assert!(centroid.z > 3.3 && centroid.z < 3.4, "{centroid:?}");
        assert!((normal.x.abs() - 1.0).abs() < 1e-5, "{normal:?}");
        assert!(normal.y.abs() < 1e-5 && normal.z.abs() < 1e-5, "{normal:?}");
    }
}
