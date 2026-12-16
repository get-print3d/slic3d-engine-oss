//! Port of libslic3r/Fill/FillAdaptive.{hpp,cpp} (OrcaSlicer v2.3.2), the
//! adaptive cubic (`ipAdaptiveCubic`) and adaptive internal support cubic
//! (`ipSupportCubic`) infills. Upstream's own header credits Cura's `SubDivCube`.
//!
//! # Structure
//!
//! * [`Octree`] plus [`build_octree`] rasterise a triangle mesh into a cube
//!   hierarchy in the octree's own frame (the cube standing on one of its
//!   corners, see [`transform_to_octree`]), splitting only the cubes a triangle
//!   actually touches;
//! * [`adaptive_fill_line_spacing`] derives the two line spacings the octrees are
//!   built at from the print object's regions;
//! * [`Filler`] slices the cubes at `z` in three directions
//!   ([`generate_infill_lines_recursive`]), then anchors the resulting lines onto
//!   each other with T-joint hooks ([`connect_lines_using_hooks`]).
//!
//! # Boundary with `PrintObject`
//!
//! `PrintObject::prepare_adaptive_infill_data(surfaces_w_bottom_z)` is the caller
//! that owns the octrees; `PrintObject.cpp` is out of this module's scope.
//!
//! **TODO(print-object): the body that side has to grow is**
//!
//! ```text
//! let (adaptive_line_spacing, support_line_spacing) =
//!     fill_adaptive::adaptive_fill_line_spacing(&region_fill_inputs, max_nozzle_diameter);
//! if adaptive_line_spacing == 0. && support_line_spacing == 0. { return (None, None); }
//! let mut mesh = self.model_object().raw_mesh();          // its = indexed_triangle_set
//! mesh.transform(&self.trafo());                          // into object space
//! its_transform(&mut mesh.its, fill_adaptive::transform_to_octree());
//! let overhangs = /* the stInternalBridge fill surfaces of `surfaces_w_bottom_z`,
//!                    triangulated and rotated by transform_to_octree() */;
//! (adaptive_line_spacing > 0.).then(|| fill_adaptive::build_octree(
//!         &mesh.its.vertices, &mesh.its.indices, &overhangs, adaptive_line_spacing, false)),
//! (support_line_spacing  > 0.).then(|| fill_adaptive::build_octree(
//!         &mesh.its.vertices, &mesh.its.indices, &overhangs, support_line_spacing, true))
//! ```
//!
//! Until that exists, [`Filler::octree`] is `None` and the two patterns emit
//! nothing; `Fill.cpp`'s `f->adapt_fill_octree = ...` assignment is likewise
//! marked TODO in [`super::fill::make_fill`] and
//! [`super::fill::generate_sparse_infill_polylines_for_anchoring`].
//!
//! # Deviation: the R-tree
//!
//! `connect_lines_using_hooks` indexes the infill lines in a
//! `boost::geometry::index::rtree<..., rstar<16, 4>>` over `float` segments, and
//! queries it with `intersects` and `nearest(pt, 1)`. [`SegmentIndex`] replaces
//! it with a linear scan over the same `float`-rounded segments and the same two
//! predicates — the tree only prunes. The one place this is observable is a
//! `nearest` query with two exactly equidistant candidates, where the R\*-tree's
//! answer depends on its node layout and this one takes the first inserted.
//! `crate::algorithm` and `crate::gcode::seam_placer` took the same route.
//!
//! # Not ported
//!
//! * `verify_traversal_order`, `validate_intersection_t_joint`,
//!   `validate_intersections` and `has_no_collinear_lines`: `#ifndef NDEBUG`
//!   assertions. The cheap ones are `debug_assert!`s at their call sites.
//! * `export_infill_lines_to_svg` and the `ADAPTIVE_CUBIC_INFILL_DEBUG_OUTPUT`
//!   blocks, the `#if 0` "collect the lines, trim them by the expolygon" branch
//!   of `_fill_surface_single`, the `#if 0` self-intersection check in
//!   `connect_lines_using_hooks`, and the commented-out `dist2_to_triangle` /
//!   `bbox_max_radius`.

use crate::bounding_box::BoundingBoxf3;
use crate::clipper_utils::intersection_pl;
use crate::expolygon::{to_polygons as expolygon_to_polygons, ExPolygon};
use crate::flow::{Flow, FlowRole};
use crate::geometry;
use crate::libslic3r::{scale_, CoordT, EPSILON, PI};
use crate::line::Line;
use crate::point::{cross2, perp, Matrix3d, Point, Points, Vec2d, Vec3d};
use crate::polyline::{Polyline, Polylines};

use super::fill_base::{chain_or_connect_infill, multiline_fill, Fill, FillBase, FillParams};

// ---------------------------------------------------------------------------
// Triangle / AABB intersection
// ---------------------------------------------------------------------------

/// `triangle_AABB_intersects(a, b, c, aabb)`, a standard SAT test derived from
/// MathGeoLib. Transcribed with its fully unrolled cross-axis tests.
pub fn triangle_aabb_intersects(a: Vec3d, b: Vec3d, c: Vec3d, aabb: &BoundingBoxf3) -> bool {
    let t_min = a.cwise_min(b.cwise_min(c));
    let t_max = a.cwise_max(b.cwise_max(c));

    if t_min.x >= aabb.max.x
        || t_max.x <= aabb.min.x
        || t_min.y >= aabb.max.y
        || t_max.y <= aabb.min.y
        || t_min.z >= aabb.max.z
        || t_max.z <= aabb.min.z
    {
        return false;
    }

    let center = (aabb.min + aabb.max) * 0.5;
    let h = aabb.max - center;

    let t = [b - a, c - a, c - b];
    let ac = a - center;

    let n = t[0].cross(t[1]);
    let s = n.dot(ac);
    let r0 = h.dot(n.cwise_abs()).abs();
    if s.abs() >= r0 {
        return false;
    }

    let at = [t[0].cwise_abs(), t[1].cwise_abs(), t[2].cwise_abs()];
    let bc = b - center;
    let cc = c - center;

    // SAT test on all cross-axes, the fully unrolled loop upstream keeps.
    let mut d1;
    let mut d2;
    let mut tc;
    let mut r;
    // eX x t[0]
    d1 = t[0].y * ac.z - t[0].z * ac.y;
    d2 = t[0].y * cc.z - t[0].z * cc.y;
    tc = (d1 + d2) * 0.5;
    r = (h.y * at[0].z + h.z * at[0].y).abs();
    if r + (tc - d1).abs() < tc.abs() {
        return false;
    }
    // eX x t[1]
    d1 = t[1].y * ac.z - t[1].z * ac.y;
    d2 = t[1].y * bc.z - t[1].z * bc.y;
    tc = (d1 + d2) * 0.5;
    r = (h.y * at[1].z + h.z * at[1].y).abs();
    if r + (tc - d1).abs() < tc.abs() {
        return false;
    }
    // eX x t[2]
    d1 = t[2].y * ac.z - t[2].z * ac.y;
    d2 = t[2].y * bc.z - t[2].z * bc.y;
    tc = (d1 + d2) * 0.5;
    r = (h.y * at[2].z + h.z * at[2].y).abs();
    if r + (tc - d1).abs() < tc.abs() {
        return false;
    }
    // eY x t[0]
    d1 = t[0].z * ac.x - t[0].x * ac.z;
    d2 = t[0].z * cc.x - t[0].x * cc.z;
    tc = (d1 + d2) * 0.5;
    r = (h.x * at[0].z + h.z * at[0].x).abs();
    if r + (tc - d1).abs() < tc.abs() {
        return false;
    }
    // eY x t[1]
    d1 = t[1].z * ac.x - t[1].x * ac.z;
    d2 = t[1].z * bc.x - t[1].x * bc.z;
    tc = (d1 + d2) * 0.5;
    r = (h.x * at[1].z + h.z * at[1].x).abs();
    if r + (tc - d1).abs() < tc.abs() {
        return false;
    }
    // eY x t[2]
    d1 = t[2].z * ac.x - t[2].x * ac.z;
    d2 = t[2].z * bc.x - t[2].x * bc.z;
    tc = (d1 + d2) * 0.5;
    r = (h.x * at[2].z + h.z * at[2].x).abs();
    if r + (tc - d1).abs() < tc.abs() {
        return false;
    }
    // eZ x t[0]
    d1 = t[0].x * ac.y - t[0].y * ac.x;
    d2 = t[0].x * cc.y - t[0].y * cc.x;
    tc = (d1 + d2) * 0.5;
    r = (h.y * at[0].x + h.x * at[0].y).abs();
    if r + (tc - d1).abs() < tc.abs() {
        return false;
    }
    // eZ x t[1]
    d1 = t[1].x * ac.y - t[1].y * ac.x;
    d2 = t[1].x * bc.y - t[1].y * bc.x;
    tc = (d1 + d2) * 0.5;
    r = (h.y * at[1].x + h.x * at[1].y).abs();
    if r + (tc - d1).abs() < tc.abs() {
        return false;
    }
    // eZ x t[2]
    d1 = t[2].x * ac.y - t[2].y * ac.x;
    d2 = t[2].x * bc.y - t[2].y * bc.x;
    tc = (d1 + d2) * 0.5;
    r = (h.y * at[2].x + h.x * at[2].y).abs();
    if r + (tc - d1).abs() < tc.abs() {
        return false;
    }

    true
}

// ---------------------------------------------------------------------------
// Octree
// ---------------------------------------------------------------------------

/// `static const std::array<Vec3d, 8> child_centers`: the ordering of the child
/// cubes.
const CHILD_CENTERS: [Vec3d; 8] = [
    Vec3d::new(-1., -1., -1.),
    Vec3d::new(1., -1., -1.),
    Vec3d::new(-1., 1., -1.),
    Vec3d::new(1., 1., -1.),
    Vec3d::new(-1., -1., 1.),
    Vec3d::new(1., -1., 1.),
    Vec3d::new(-1., 1., 1.),
    Vec3d::new(1., 1., 1.),
];

/// `child_traversal_order`: the traversal order of the octree children for the
/// three infill directions, so that a single line is discretized in a strictly
/// monotonic order.
const CHILD_TRAVERSAL_ORDER: [[usize; 8]; 3] = [
    [2, 3, 0, 1, 6, 7, 4, 5],
    [4, 0, 6, 2, 5, 1, 7, 3],
    [1, 5, 0, 4, 3, 7, 2, 6],
];

/// `struct CubeProperties`.
#[derive(Debug, Clone, Copy, Default)]
pub struct CubeProperties {
    /// Length of an edge of a cube.
    pub edge_length: f64,
    /// Height of the rotated cube (standing on its corner).
    pub height: f64,
    /// Length of the diagonal of a cube face.
    pub diagonal_length: f64,
    /// Maximal distance from the centre of a cube on the Z axis at which lines
    /// will be created.
    pub line_z_distance: f64,
    /// Maximal distance from the centre of a cube on the X and Y axes at which
    /// lines will be created.
    pub line_xy_distance: f64,
}

/// `struct Cube`. Upstream allocates these from a `boost::object_pool`; they live
/// in the octree's own vector here and `Cube*` becomes an index.
#[derive(Debug, Clone)]
struct Cube {
    center: Vec3d,
    /// `center_octree`, kept unconditionally (upstream guards it with `NDEBUG`).
    center_octree: Vec3d,
    children: [Option<usize>; 8],
}

impl Cube {
    fn new(center: Vec3d) -> Self {
        Self {
            center,
            center_octree: center,
            children: [None; 8],
        }
    }
}

/// `struct Octree`.
#[derive(Debug, Clone)]
pub struct Octree {
    cubes: Vec<Cube>,
    root_cube: usize,
    pub origin: Vec3d,
    pub cubes_properties: Vec<CubeProperties>,
}

impl Octree {
    /// `Octree(origin, cubes_properties)`.
    pub fn new(origin: Vec3d, cubes_properties: Vec<CubeProperties>) -> Self {
        Self {
            cubes: vec![Cube::new(origin)],
            root_cube: 0,
            origin,
            cubes_properties,
        }
    }

    /// `Octree::insert_triangle(a, b, c, current_cube, current_bbox, depth)`.
    pub fn insert_triangle(
        &mut self,
        a: Vec3d,
        b: Vec3d,
        c: Vec3d,
        current_cube: usize,
        current_bbox: &BoundingBoxf3,
        depth: i32,
    ) {
        debug_assert!(depth > 0);
        let depth = depth - 1;

        for i in 0..8 {
            let child_center_dir = CHILD_CENTERS[i];
            // A slightly expanded bounding box of the child cube, to cope with
            // triangles touching a cube wall and with other numeric errors. We
            // would rather densify the octree a bit more than necessary than miss
            // a triangle.
            let cube_center = self.cubes[current_cube].center;
            let mut bmin = Vec3d::new(0., 0., 0.);
            let mut bmax = Vec3d::new(0., 0., 0.);
            for k in 0..3 {
                if child_center_dir[k] == -1. {
                    bmin[k] = current_bbox.min[k];
                    bmax[k] = cube_center[k] + EPSILON;
                } else {
                    bmin[k] = cube_center[k] - EPSILON;
                    bmax[k] = current_bbox.max[k];
                }
            }
            let mut bbox = BoundingBoxf3::new();
            bbox.min = bmin;
            bbox.max = bmax;
            bbox.defined = true;

            if triangle_aabb_intersects(a, b, c, &bbox) {
                if self.cubes[current_cube].children[i].is_none() {
                    let child_center = cube_center
                        + child_center_dir * (self.cubes_properties[depth as usize].edge_length / 2.);
                    self.cubes.push(Cube::new(child_center));
                    let new_idx = self.cubes.len() - 1;
                    self.cubes[current_cube].children[i] = Some(new_idx);
                }
                if depth > 0 {
                    let child = self.cubes[current_cube].children[i].expect("just created");
                    self.insert_triangle(a, b, c, child, &bbox, depth);
                }
            }
        }
    }

    /// `transform_center(root_cube, rot)`, applied to the whole hierarchy.
    fn transform_center(&mut self, cube: usize, rot: &Matrix3d) {
        self.cubes[cube].center_octree = self.cubes[cube].center;
        self.cubes[cube].center = *rot * self.cubes[cube].center;
        for i in 0..8 {
            if let Some(child) = self.cubes[cube].children[i] {
                self.transform_center(child, rot);
            }
        }
    }

    /// The root cube's index.
    #[inline]
    pub fn root(&self) -> usize {
        self.root_cube
    }

    /// The number of cubes in the hierarchy, for tests and diagnostics.
    #[inline]
    pub fn cube_count(&self) -> usize {
        self.cubes.len()
    }

    /// The centre of a cube, in world coordinates.
    #[inline]
    pub fn cube_center(&self, idx: usize) -> Vec3d {
        self.cubes[idx].center
    }

    /// The centre of a cube, in the octree's own frame.
    #[inline]
    pub fn cube_center_octree(&self, idx: usize) -> Vec3d {
        self.cubes[idx].center_octree
    }

    /// The maximum depth the hierarchy was built to.
    #[inline]
    pub fn max_depth(&self) -> i32 {
        self.cubes_properties.len() as i32 - 1
    }
}

/// `static constexpr double octree_rot[3]`.
fn octree_rot() -> [f64; 3] {
    [5.0 * PI / 4.0, geometry::deg2rad(215.264), PI / 6.0]
}

/// `transform_to_world()`: the rotation that stands the octree on one of its
/// corners.
///
/// Upstream composes `AngleAxisd(rot[2], Z) * AngleAxisd(rot[1], Y) *
/// AngleAxisd(rot[0], X)`, which is exactly what
/// [`crate::geometry::rotation_transform`] builds.
pub fn transform_to_world() -> Matrix3d {
    let r = octree_rot();
    geometry::rotation_transform(Vec3d::new(r[0], r[1], r[2])).linear
}

/// `transform_to_octree()`: the inverse of [`transform_to_world`].
pub fn transform_to_octree() -> Matrix3d {
    transform_to_world().transpose()
}

/// `make_cubes_properties(max_cube_edge_length, line_spacing)`.
fn make_cubes_properties(mut max_cube_edge_length: f64, line_spacing: f64) -> Vec<CubeProperties> {
    max_cube_edge_length += EPSILON;

    let mut cubes_properties = Vec::new();
    let mut edge_length = line_spacing * 2.;
    loop {
        cubes_properties.push(CubeProperties {
            edge_length,
            height: edge_length * 3.0f64.sqrt(),
            diagonal_length: edge_length * 2.0f64.sqrt(),
            line_z_distance: edge_length / 3.0f64.sqrt(),
            line_xy_distance: edge_length / 6.0f64.sqrt(),
        });
        if edge_length > max_cube_edge_length {
            break;
        }
        edge_length *= 2.;
    }
    cubes_properties
}

/// `is_overhang_triangle(a, b, c, up)`.
fn is_overhang_triangle(a: Vec3d, b: Vec3d, c: Vec3d, up: Vec3d) -> bool {
    // Calculate the triangle normal.
    let n = (b - a).cross(c - b);
    n.dot(up) > 0.707 * n.norm()
}

/// `build_octree(triangle_mesh, overhang_triangles, line_spacing, support_overhangs_only)`.
///
/// `vertices` / `indices` are the mesh **already rotated into the octree's frame**
/// by [`transform_to_octree`], as upstream's comment demands; so are
/// `overhang_triangles`, which come in flattened, three vertices per triangle.
pub fn build_octree(
    vertices: &[slic3r_admesh::Vertex],
    indices: &[[i32; 3]],
    overhang_triangles: &[Vec3d],
    line_spacing: f64,
    support_overhangs_only: bool,
) -> Octree {
    debug_assert!(line_spacing > 0.);
    debug_assert!(!line_spacing.is_nan());

    // `BoundingBox3Base<Vec3f> bbox(triangle_mesh.vertices)`.
    let mut bmin = Vec3d::new(0., 0., 0.);
    let mut bmax = Vec3d::new(0., 0., 0.);
    for (i, v) in vertices.iter().enumerate() {
        let p = vertex_to_vec3d(v);
        if i == 0 {
            bmin = p;
            bmax = p;
        } else {
            bmin = bmin.cwise_min(p);
            bmax = bmax.cwise_max(p);
        }
    }
    let cube_center = (bmin + bmax) * 0.5;
    let size = bmax - bmin;
    let cubes_properties = make_cubes_properties(size.x.max(size.y).max(size.z), line_spacing);
    let mut octree = Octree::new(cube_center, cubes_properties);

    if octree.cubes_properties.len() > 1 {
        let edge_length_half = 0.5 * octree.cubes_properties.last().expect("non-empty").edge_length;
        let diag_half = Vec3d::new(edge_length_half, edge_length_half, edge_length_half);
        let max_depth = octree.max_depth();
        let up_vector = if support_overhangs_only {
            transform_to_octree() * Vec3d::new(0., 0., 1.)
        } else {
            Vec3d::new(0., 0., 0.)
        };

        let root = octree.root_cube;
        let root_center = octree.cubes[root].center;
        let root_bbox = {
            let mut bb = BoundingBoxf3::new();
            bb.min = root_center - diag_half;
            bb.max = root_center + diag_half;
            bb.defined = true;
            bb
        };

        for tri in indices {
            let a = vertex_to_vec3d(&vertices[tri[0] as usize]);
            let b = vertex_to_vec3d(&vertices[tri[1] as usize]);
            let c = vertex_to_vec3d(&vertices[tri[2] as usize]);
            if !support_overhangs_only || is_overhang_triangle(a, b, c, up_vector) {
                octree.insert_triangle(a, b, c, root, &root_bbox, max_depth);
            }
        }
        let mut i = 0;
        while i + 2 < overhang_triangles.len() {
            octree.insert_triangle(
                overhang_triangles[i],
                overhang_triangles[i + 1],
                overhang_triangles[i + 2],
                root,
                &root_bbox,
                max_depth,
            );
            i += 3;
        }

        // Transform the octree to world coordinates, to reduce the computation
        // when extracting the infill lines.
        let rot = transform_to_world();
        octree.transform_center(root, &rot);
        octree.origin = rot * octree.origin;
    }

    octree
}

#[inline]
fn vertex_to_vec3d(v: &slic3r_admesh::Vertex) -> Vec3d {
    Vec3d::new(f64::from(v.x), f64::from(v.y), f64::from(v.z))
}

// ---------------------------------------------------------------------------
// adaptive_fill_line_spacing
// ---------------------------------------------------------------------------

/// `0.333333333f` as `to_line_spacing` spells it. Kept verbatim: rounding it to
/// the nearest `f32` literal would be the same value, but the source has to stay
/// diffable against the C++.
#[allow(clippy::excessive_precision)]
const ONE_THIRD_F32: f32 = 0.333333333;

/// One region's contribution to [`adaptive_fill_line_spacing`], i.e. what
/// upstream reads off `print_object.printing_region(i).config()` plus whether any
/// layer of that region has non-empty fill surfaces.
#[derive(Debug, Clone, Copy)]
pub struct RegionFillInput {
    /// `config.sparse_infill_density`.
    pub sparse_infill_density: f64,
    /// `config.sparse_infill_pattern == ipAdaptiveCubic`.
    pub is_adaptive_cubic: bool,
    /// `config.sparse_infill_pattern == ipSupportCubic`.
    pub is_support_cubic: bool,
    /// `config.sparse_infill_line_width.get_abs_value(max_nozzle_diameter)`.
    pub sparse_infill_line_width: f64,
    /// Whether *some* layer has a non-empty `fill_surfaces` for this region —
    /// upstream's `Tristate::Maybe -> Yes` sweep over all layers.
    pub has_any_fill_surfaces: bool,
}

/// `adaptive_fill_line_spacing(print_object)`: the line spacing for adaptive
/// cubic infill and for adaptive internal support cubic infill, in that order.
/// Zero for a kind of infill that is not to be generated.
pub fn adaptive_fill_line_spacing(regions: &[RegionFillInput], max_nozzle_diameter: f64) -> (f64, f64) {
    let default_infill_extrusion_width = f64::from(Flow::auto_extrusion_width(
        FlowRole::Infill,
        max_nozzle_diameter as f32,
    ));

    let mut build_octree = false;
    // `RegionFillData`, with the tristate collapsed: `Yes` is
    // `is_* && nonempty && has_any_fill_surfaces`.
    let mut data: Vec<(bool, bool, f64, f64)> = Vec::with_capacity(regions.len());
    for r in regions {
        let nonempty = r.sparse_infill_density > 0.;
        let has_adaptive_infill = nonempty && r.is_adaptive_cubic;
        let has_support_infill = nonempty && r.is_support_cubic;
        data.push((
            has_adaptive_infill && r.has_any_fill_surfaces,
            has_support_infill && r.has_any_fill_surfaces,
            r.sparse_infill_density,
            if r.sparse_infill_line_width != 0. {
                r.sparse_infill_line_width
            } else {
                default_infill_extrusion_width
            },
        ));
        build_octree |= has_adaptive_infill || has_support_infill;
    }

    if !build_octree {
        return (0., 0.);
    }

    let mut adaptive_fill_density = 0.;
    let mut adaptive_infill_extrusion_width = 0.;
    let mut adaptive_cnt = 0i32;
    let mut support_fill_density = 0.;
    let mut support_infill_extrusion_width = 0.;
    let mut support_cnt = 0i32;

    for &(adaptive_yes, support_yes, density, extrusion_width) in &data {
        if adaptive_yes {
            adaptive_fill_density += density;
            adaptive_infill_extrusion_width += extrusion_width;
            adaptive_cnt += 1;
        } else if support_yes {
            support_fill_density += density;
            support_infill_extrusion_width += extrusion_width;
            support_cnt += 1;
        }
    }

    let to_line_spacing = |cnt: i32, mut density: f64, mut extrusion_width: f64| -> f64 {
        if cnt != 0 {
            density /= f64::from(cnt);
            extrusion_width /= f64::from(cnt);
            // `100.0f` and `0.333333333f` are single precision upstream; the
            // divisions themselves are done in double.
            extrusion_width / ((density / f64::from(100.0f32)) * f64::from(ONE_THIRD_F32))
        } else {
            0.
        }
    };
    (
        to_line_spacing(
            adaptive_cnt,
            adaptive_fill_density,
            adaptive_infill_extrusion_width,
        ),
        to_line_spacing(support_cnt, support_fill_density, support_infill_extrusion_width),
    )
}

// ---------------------------------------------------------------------------
// Line generation
// ---------------------------------------------------------------------------

/// `std::numeric_limits<coord_t>::max()`, the "unused" marker of
/// `FillContext::temp_lines`.
const UNUSED: CoordT = CoordT::MAX;

/// `struct FillContext`: the context `generate_infill_lines_recursive` carries
/// while traversing the octree in a DDA fashion.
pub struct AdaptiveFillContext<'a> {
    cubes_properties: &'a [CubeProperties],
    /// Top of the current layer.
    z_position: f64,
    /// Order of traversal for this line direction.
    traversal_order: [usize; 8],
    cos_a: f64,
    sin_a: f64,
    /// A linearized tree spanning a single octree wall, used to connect the lines
    /// spanning neighbouring octree cells. Unused lines have `a.x` set to
    /// `coord_t::MAX`.
    temp_lines: Vec<Line>,
    output_lines: Vec<Line>,
}

impl<'a> AdaptiveFillContext<'a> {
    /// `static constexpr double direction_angles[3]`; the angles have to agree
    /// with `child_traversal_order`.
    const DIRECTION_ANGLES: [f64; 3] = [0., (2.0 * PI) / 3.0, -(2.0 * PI) / 3.0];

    pub fn new(octree: &'a Octree, z_position: f64, direction_idx: usize) -> Self {
        let a = Self::DIRECTION_ANGLES[direction_idx];
        let n = (1usize << octree.cubes_properties.len()) - 1;
        Self {
            cubes_properties: &octree.cubes_properties,
            z_position,
            traversal_order: CHILD_TRAVERSAL_ORDER[direction_idx],
            cos_a: a.cos(),
            sin_a: a.sin(),
            temp_lines: vec![
                Line {
                    a: Point::new(UNUSED, UNUSED),
                    b: Point::new(UNUSED, UNUSED),
                };
                n
            ],
            output_lines: Vec::new(),
        }
    }

    /// `FillContext::rotate(v)`, the same convention as `Point::rotate()`.
    #[inline]
    fn rotate(&self, v: Vec2d) -> Vec2d {
        Vec2d::new(
            self.cos_a * v.x - self.sin_a * v.y,
            self.sin_a * v.x + self.cos_a * v.y,
        )
    }

    /// The lines this context produced: the finished ones plus the still open
    /// entries of `temp_lines`, in upstream's `append` order.
    pub fn into_lines(self) -> Vec<Line> {
        let mut lines = self.output_lines;
        for line in &self.temp_lines {
            if line.a.x != UNUSED {
                lines.push(*line);
            }
        }
        lines
    }
}

/// `generate_infill_lines_recursive(context, cube, address, depth)`.
pub fn generate_infill_lines_recursive(
    context: &mut AdaptiveFillContext<'_>,
    octree: &Octree,
    cube: usize,
    address: i32,
    depth: i32,
) {
    let cube_center = octree.cubes[cube].center;
    let d = depth as usize;
    let z_diff = context.z_position - cube_center.z;
    let z_diff_abs = z_diff.abs();

    if z_diff_abs > context.cubes_properties[d].height / 2. {
        return;
    }

    if z_diff_abs < context.cubes_properties[d].line_z_distance {
        // Discretize a single wall splitting the cube into two.
        let zdist = context.cubes_properties[d].line_z_distance;
        let mut from = Vec2d::new(
            0.5 * context.cubes_properties[d].diagonal_length * (zdist - z_diff_abs) / zdist,
            context.cubes_properties[d].line_xy_distance - (zdist + z_diff) / 2.0f64.sqrt(),
        );
        let mut to = Vec2d::new(-from.x, from.y);
        from = context.rotate(from);
        to = context.rotate(to);
        // Relative to the cube centre.
        let offset = Vec2d::new(cube_center.x, cube_center.y);
        from += offset;
        to += offset;

        // Either extend an existing line or start a new one.
        let new_line = Line {
            a: Point::new_scale(from.x, from.y),
            b: Point::new_scale(to.x, to.y),
        };
        let last_line = context.temp_lines[address as usize];
        if last_line.a.x == UNUSED {
            context.temp_lines[address as usize].a = new_line.a;
        } else {
            let d = (new_line.a - last_line.b).cwise_abs();
            if d.x.max(d.y) > 1000 {
                // `SCALED_EPSILON` is 100 and it is not enough.
                context.output_lines.push(last_line);
                context.temp_lines[address as usize].a = new_line.a;
            }
        }
        context.temp_lines[address as usize].b = new_line.b;
    }

    // Left child index.
    let mut address = address * 2 + 1;
    let depth = depth - 1;
    let mut i = 0usize;
    for slot in 0..8 {
        let child_idx = context.traversal_order[slot];
        if let Some(child) = octree.cubes[cube].children[child_idx] {
            debug_assert!(depth >= 0);
            generate_infill_lines_recursive(context, octree, child, address, depth);
        }
        i += 1;
        if i == 4 {
            // Right child index.
            address += 1;
        }
    }
}

// ---------------------------------------------------------------------------
// SegmentIndex: the linear-scan stand-in for the boost R*-tree
// ---------------------------------------------------------------------------

/// A segment as the R-tree stores it: `float` coordinates. Upstream's comment —
/// "float is needed because for coord_t bgi::intersects throws bad numeric
/// conversion: positive overflow" — makes this rounding part of the algorithm,
/// not an implementation detail, so it is reproduced.
#[derive(Debug, Clone, Copy)]
struct SegF {
    ax: f32,
    ay: f32,
    bx: f32,
    by: f32,
}

impl SegF {
    #[inline]
    fn new(a: Point, b: Point) -> Self {
        Self {
            ax: a.x as f32,
            ay: a.y as f32,
            bx: b.x as f32,
            by: b.y as f32,
        }
    }
    #[inline]
    fn a(&self) -> Vec2d {
        Vec2d::new(f64::from(self.ax), f64::from(self.ay))
    }
    #[inline]
    fn b(&self) -> Vec2d {
        Vec2d::new(f64::from(self.bx), f64::from(self.by))
    }
}

/// `bgi::rtree<std::pair<rtree_segment_t, size_t>, bgi::rstar<16, 4>>`, as a
/// linear scan. See the deviation note in the module doc.
#[derive(Debug, Default)]
struct SegmentIndex {
    entries: Vec<(SegF, usize)>,
    removed: Vec<bool>,
}

impl SegmentIndex {
    fn insert(&mut self, a: Point, b: Point, idx: usize) {
        self.entries.push((SegF::new(a, b), idx));
        self.removed.push(false);
    }

    fn remove_slot(&mut self, slot: usize) {
        self.removed[slot] = true;
    }

    /// `rtree.query(bgi::intersects(seg) && bgi::satisfies(filter))`.
    fn query_intersects(
        &self,
        a: Point,
        b: Point,
        filter: &dyn Fn(usize) -> bool,
        out: &mut Vec<(SegF, usize)>,
    ) {
        let q = SegF::new(a, b);
        for (slot, &(seg, idx)) in self.entries.iter().enumerate() {
            if self.removed[slot] || !filter(idx) {
                continue;
            }
            if segments_intersect_f(&q, &seg) {
                out.push((seg, idx));
            }
        }
    }

    /// `rtree.query(bgi::nearest(pt, 1) && bgi::satisfies(filter))`, returning the
    /// entry and its slot. Ties go to the first inserted entry.
    fn query_nearest(&self, pt: Point, filter: &dyn Fn(usize) -> bool) -> Option<(SegF, usize, usize)> {
        let p = Vec2d::new(f64::from(pt.x as f32), f64::from(pt.y as f32));
        let mut best: Option<(f64, usize)> = None;
        for (slot, &(seg, idx)) in self.entries.iter().enumerate() {
            if self.removed[slot] || !filter(idx) {
                continue;
            }
            let d = point_segment_distance2(p, seg.a(), seg.b());
            if best.map(|(bd, _)| d < bd).unwrap_or(true) {
                best = Some((d, slot));
            }
        }
        best.map(|(_, slot)| (self.entries[slot].0, self.entries[slot].1, slot))
    }
}

/// The squared distance from a point to a segment.
fn point_segment_distance2(p: Vec2d, a: Vec2d, b: Vec2d) -> f64 {
    let v = b - a;
    let va = p - a;
    let l2 = v.x * v.x + v.y * v.y;
    if l2 == 0. {
        return va.x * va.x + va.y * va.y;
    }
    let t = ((va.x * v.x + va.y * v.y) / l2).clamp(0., 1.);
    let d = va - v * t;
    d.x * d.x + d.y * d.y
}

/// `boost::geometry::intersects(segment, segment)`: true when the two segments
/// share at least one point, collinear overlap and endpoint touching included.
/// `line_alg::intersection` is *not* usable here: it reports no intersection for
/// a near-parallel pair.
fn segments_intersect_f(p: &SegF, q: &SegF) -> bool {
    let (p1, p2, q1, q2) = (p.a(), p.b(), q.a(), q.b());
    let o = |a: Vec2d, b: Vec2d, c: Vec2d| -> f64 { cross2(b - a, c - a) };
    let d1 = o(q1, q2, p1);
    let d2 = o(q1, q2, p2);
    let d3 = o(p1, p2, q1);
    let d4 = o(p1, p2, q2);
    if ((d1 > 0. && d2 < 0.) || (d1 < 0. && d2 > 0.)) && ((d3 > 0. && d4 < 0.) || (d3 < 0. && d4 > 0.)) {
        return true;
    }
    let on_segment = |a: Vec2d, b: Vec2d, c: Vec2d| -> bool {
        c.x.min(a.x) <= b.x && b.x <= c.x.max(a.x) && c.y.min(a.y) <= b.y && b.y <= c.y.max(a.y)
    };
    (d1 == 0. && on_segment(q1, p1, q2))
        || (d2 == 0. && on_segment(q1, p2, q2))
        || (d3 == 0. && on_segment(p1, q1, p2))
        || (d4 == 0. && on_segment(p1, q2, p2))
}

// ---------------------------------------------------------------------------
// connect_lines_using_hooks
// ---------------------------------------------------------------------------

/// `struct Intersection`, a T-joint between two infill lines. The three pointers
/// become indices: `closest_line` and `intersect_line` into `lines_src`,
/// `intersect_pl` into `lines`.
#[derive(Debug, Clone, Copy)]
struct Intersection {
    closest_line: usize,
    intersect_line: usize,
    intersect_pl: usize,
    intersect_point: Point,
    /// Is `intersect_point` the first or the last point of `intersect_pl`?
    front: bool,
    /// The sign of `intersect_line_dir.cross(closest_line.dir())`.
    left: bool,
    used: bool,
}

impl Intersection {
    fn new(
        lines_src: &[Line],
        closest_line: usize,
        intersect_line: usize,
        intersect_pl: usize,
        intersect_point: Point,
        front: bool,
    ) -> Self {
        let mut out = Intersection {
            closest_line,
            intersect_line,
            intersect_pl,
            intersect_point,
            front,
            left: false,
            used: false,
        };
        // Calculate the side of this intersection line relative to the closest
        // line.
        let cl = lines_src[closest_line];
        let v1 = (cl.b - cl.a).to_vec2d();
        let v2 = out.intersect_line_dir(lines_src);
        out.left = cross2(v1, v2) > 0.;
        out
    }

    fn fresh(&self, lines: &[Polyline]) -> bool {
        !self.used && !lines[self.intersect_pl].points.is_empty()
    }

    /// `Intersection::other_hook()`.
    fn other_hook(&self, lines: &[Polyline]) -> Option<Line> {
        let pts = &lines[self.intersect_pl].points;
        if pts.len() >= 3 {
            Some(if self.front {
                Line { a: pts[1], b: pts[2] }
            } else {
                Line {
                    a: pts[pts.len() - 2],
                    b: pts[pts.len() - 3],
                }
            })
        } else {
            None
        }
    }

    fn other_hook_intersects(&self, lines: &[Polyline], l: &Line) -> Option<Point> {
        self.other_hook(lines).and_then(|h| h.intersection(l))
    }

    /// `Intersection::intersect_line_dir()`: the direction *towards*
    /// `intersect_point`.
    fn intersect_line_dir(&self, lines_src: &[Line]) -> Vec2d {
        let il = lines_src[self.intersect_line];
        if self.intersect_point == il.a {
            (il.b - il.a).to_vec2d()
        } else {
            (il.a - il.b).to_vec2d()
        }
    }
}

/// `get_nearest_intersection(intersect_line, first_idx)`.
fn get_nearest_intersection(
    intersect_line: &[(usize, f64)],
    first_idx: usize,
    intersections: &[Intersection],
    lines: &[Polyline],
) -> usize {
    debug_assert!(intersect_line.len() >= 2);
    let take_next = if first_idx == 0 {
        true
    } else if first_idx + 1 == intersect_line.len() {
        false
    } else {
        // Has both prev and next.
        let ithis = intersect_line[first_idx];
        let iprev = intersect_line[first_idx - 1];
        let inext = intersect_line[first_idx + 1];
        let prev_fresh = intersections[iprev.0].fresh(lines);
        let next_fresh = intersections[inext.0].fresh(lines);
        if prev_fresh && next_fresh {
            inext.1 - ithis.1 < ithis.1 - iprev.1
        } else {
            next_fresh
        }
    };
    intersect_line[if take_next { first_idx + 1 } else { first_idx - 1 }].0
}

/// `create_offset_line(offset_line, intersection, scaled_offset)`: the anchor
/// (hook) line, translated in the direction of the intersection line.
fn create_offset_line(
    mut offset_line: Line,
    intersection: &Intersection,
    lines_src: &[Line],
    scaled_offset: f64,
) -> Line {
    let cl = lines_src[intersection.closest_line];
    let dir = perp((cl.b - cl.a).to_vec2d().normalized())
        * if intersection.left {
            scaled_offset
        } else {
            -scaled_offset
        };
    offset_line.translate(Point::new(dir.x as CoordT, dir.y as CoordT));
    // Extend the line by a small value to guarantee a collision with adjacent
    // lines. (`/ cos(PI/6)`.)
    offset_line.extend(scaled_offset * 1.16);
    offset_line
}

/// `add_hook(intersection, scaled_offset, hook_length, scaled_trim_distance, rtree, lines_src)`.
fn add_hook(
    intersection: &Intersection,
    scaled_offset: f64,
    hook_length: f64,
    scaled_trim_distance: f64,
    rtree: &SegmentIndex,
    lines_src: &[Line],
    lines: &mut [Polyline],
) {
    if hook_length < crate::libslic3r::scaled_epsilon() {
        // Ignore open hooks.
        return;
    }

    // Trim the hook start by the infill line it will connect to.
    let offset = create_offset_line(
        lines_src[intersection.closest_line],
        intersection,
        lines_src,
        scaled_offset,
    );
    let Some(hook_start) = lines_src[intersection.intersect_line].intersection(&offset) else {
        // Upstream asserts this cannot happen.
        return;
    };

    let other_hook = intersection.other_hook(lines);

    let cl = lines_src[intersection.closest_line];
    let hook_vector_norm = (cl.b - cl.a).to_vec2d().normalized();
    // `hook_vector` is extended by the thickness of the infill line, so that a
    // collision is found against the infill centreline to be later trimmed by the
    // thickened line.
    let hv = hook_vector_norm * (hook_length + 1.16 * scaled_trim_distance);
    let hook_vector = Point::new(hv.x as CoordT, hv.y as CoordT);
    let hook_forward = Line {
        a: hook_start,
        b: hook_start + hook_vector,
    };

    let intersect_line_idx = intersection.intersect_line;
    let filter_itself = move |idx: usize| idx != intersect_line_idx;

    let mut hook_intersections: Vec<(SegF, usize)> = Vec::new();
    rtree.query_intersects(
        hook_forward.a,
        hook_forward.b,
        &filter_itself,
        &mut hook_intersections,
    );
    let mut self_intersection_point = Point::new(0, 0);
    let mut self_intersection = false;
    if let Some(h) = other_hook {
        if let Some(p) = h.intersection(&hook_forward) {
            self_intersection = true;
            self_intersection_point = p;
        }
    }

    let n_lines_src = lines_src.len();
    // `max_hook_length(pt, dir, hook_intersections, ...)`.
    let max_hook_length = |pt: Vec2d,
                           dir: Vec2d,
                           hook_intersections: &[(SegF, usize)],
                           self_intersection: bool,
                           self_intersection_line: Option<Line>,
                           self_intersection_point: Point|
     -> f64 {
        // No hook is longer than `hook_length`, there should not be any
        // intersection closer than that.
        let mut max_length = hook_length;
        // Shift the trimming point away from the colliding thick line.
        let shift_from_thick_line =
            |dir2: Vec2d| -> f64 { scaled_trim_distance * cross2(dir, dir2.normalized()).abs() };
        for &(segment, idx) in hook_intersections {
            let pt2 = segment.a();
            let dir2 = segment.b() - pt2;
            // Intersection of (pt, dir) with (pt2, dir2); `dir` is normalized.
            let denom = cross2(dir, dir2);
            let mut t = cross2(pt2 - pt, dir2) / denom;
            if idx < n_lines_src {
                // Trimming by another infill line: reduce the overlap.
                t -= shift_from_thick_line(dir2);
            }
            if t < max_length {
                max_length = t;
            }
        }
        if self_intersection {
            let line = self_intersection_line.expect("set together with the flag");
            let t = (self_intersection_point.to_vec2d() - pt).dot(dir)
                - shift_from_thick_line((line.b - line.a).to_vec2d());
            max_length = max_length.min(t);
        }
        max_length.max(0.)
    };

    let hook_startf = hook_start.to_vec2d();
    let hook_forward_max_length = max_hook_length(
        hook_startf,
        hook_vector_norm,
        &hook_intersections,
        self_intersection,
        other_hook,
        self_intersection_point,
    );
    let mut hook_backward_max_length = 0.;
    if hook_forward_max_length < hook_length - crate::libslic3r::scaled_epsilon() {
        // Try the other side.
        hook_intersections.clear();
        let hook_backward = Line {
            a: hook_start,
            b: hook_start - hook_vector,
        };
        rtree.query_intersects(
            hook_backward.a,
            hook_backward.b,
            &filter_itself,
            &mut hook_intersections,
        );
        self_intersection = false;
        if let Some(h) = other_hook {
            if let Some(p) = h.intersection(&hook_backward) {
                self_intersection = true;
                self_intersection_point = p;
            }
        }
        hook_backward_max_length = max_hook_length(
            hook_startf,
            -hook_vector_norm,
            &hook_intersections,
            self_intersection,
            other_hook,
            self_intersection_point,
        );
    }

    // Take the longer hook.
    let hook_dir = hook_vector_norm
        * if hook_forward_max_length > hook_backward_max_length {
            hook_forward_max_length
        } else {
            -hook_backward_max_length
        };
    let hook_end = hook_start + Point::new(hook_dir.x as CoordT, hook_dir.y as CoordT);

    let pl = &mut lines[intersection.intersect_pl].points;
    if pl.is_empty() {
        return;
    }
    if intersection.front {
        pl[0] = hook_start;
        pl.insert(0, hook_end);
    } else {
        let last = pl.len() - 1;
        pl[last] = hook_start;
        pl.push(hook_end);
    }
}

/// `connect_lines_using_hooks(lines, boundary, spacing, hook_length, hook_length_max)`.
pub fn connect_lines_using_hooks(
    mut lines: Polylines,
    boundary: &ExPolygon,
    spacing: f64,
    hook_length: f64,
    hook_length_max: f64,
) -> Polylines {
    let mut rtree = SegmentIndex::default();
    let mut poly_idx = 0usize;

    // 19 % overlap, slightly lower than the allowed overlap in
    // `Fill::connect_infill()`.
    let scaled_offset = f64::from((scale_(spacing) * 0.81) as f32);
    // 25 % overlap.
    let scaled_trim_distance = f64::from((scale_(spacing) * 0.5 * 0.75) as f32);

    // Pairs of lines touching at one end point, sorted to make the end-point
    // connection test symmetric.
    let mut lines_touching_at_endpoints: Vec<(usize, usize)> = Vec::new();
    {
        // Insert the infill lines into the index, merge close collinear segments
        // split by the infill boundary, and collect
        // `lines_touching_at_endpoints`.
        let r2_close = 1200.0f64 * 1200.0;
        for poly_i in 0..lines.len() {
            if poly_i != 0 {
                // Join collinear segments separated by a tiny gap. These gaps were
                // likely created by clipping the infill lines with a concave dent
                // in an infill boundary.
                let collinear_segment = |pt: Point,
                                         pt_other: Point,
                                         polyline: usize,
                                         rtree: &mut SegmentIndex,
                                         lines: &[Polyline],
                                         touching: &mut Vec<(usize, usize)>|
                 -> Option<(usize, bool)> {
                    let (_, other_idx, slot) = rtree.query_nearest(pt, &|_| true)?;
                    let other = &lines[other_idx];
                    if other.points.is_empty() {
                        return None;
                    }
                    let other_front = other.points[0];
                    let other_back = *other.points.last().expect("non-empty");
                    let dist2_front = (other_front - pt).to_vec2d().squared_norm();
                    let dist2_back = (other_back - pt).to_vec2d().squared_norm();
                    let dist2_min = dist2_front.min(dist2_back);
                    if dist2_min < r2_close {
                        // Don't connect the segments in an opposite direction.
                        let dist2_min_other = (other_front - pt_other)
                            .to_vec2d()
                            .squared_norm()
                            .min((other_back - pt_other).to_vec2d().squared_norm());
                        if dist2_min_other > dist2_min {
                            // The end points of the two lines are very close; they
                            // should have been merged together if they are
                            // collinear.
                            let v1 = (pt_other - pt).to_vec2d();
                            let v2 = (other_back - other_front).to_vec2d();
                            let d = v1.normalized().dot(v2.normalized());
                            if d.abs() > f64::from(0.99f32) {
                                // Lines are collinear, merge them.
                                rtree.remove_slot(slot);
                                return Some((other_idx, dist2_min == dist2_front));
                            } else {
                                let (lo, hi) = if polyline > other_idx {
                                    (other_idx, polyline)
                                } else {
                                    (polyline, other_idx)
                                };
                                touching.push((lo, hi));
                            }
                        }
                    }
                    None
                };

                let front = lines[poly_i].points[0];
                let back = *lines[poly_i].points.last().expect("two points");
                let collinear_front = collinear_segment(
                    front,
                    back,
                    poly_i,
                    &mut rtree,
                    &lines,
                    &mut lines_touching_at_endpoints,
                );
                let collinear_back = collinear_segment(
                    back,
                    front,
                    poly_i,
                    &mut rtree,
                    &lines,
                    &mut lines_touching_at_endpoints,
                );
                if let Some((other, take_back)) = collinear_front {
                    if other != poly_i && !lines[other].points.is_empty() {
                        let p = if take_back {
                            *lines[other].points.last().expect("non-empty")
                        } else {
                            lines[other].points[0]
                        };
                        lines[poly_i].points[0] = p;
                        lines[other].points.clear();
                    }
                }
                if let Some((other, take_back)) = collinear_back {
                    if other != poly_i && !lines[other].points.is_empty() {
                        let p = if take_back {
                            *lines[other].points.last().expect("non-empty")
                        } else {
                            lines[other].points[0]
                        };
                        let last = lines[poly_i].points.len() - 1;
                        lines[poly_i].points[last] = p;
                        lines[other].points.clear();
                    }
                }
            }
            let a = lines[poly_i].points[0];
            let b = *lines[poly_i].points.last().expect("two points");
            rtree.insert(a, b, poly_idx);
            poly_idx += 1;
        }
    }

    // Convert the input polylines to `lines_src` after the collinear segments
    // were merged.
    let lines_src: Vec<Line> = lines
        .iter()
        .map(|pl| {
            if pl.points.is_empty() {
                Line {
                    a: Point::new(0, 0),
                    b: Point::new(0, 0),
                }
            } else {
                Line {
                    a: pl.points[0],
                    b: *pl.points.last().expect("non-empty"),
                }
            }
        })
        .collect();

    // `sort_remove_duplicates`.
    lines_touching_at_endpoints.sort_unstable();
    lines_touching_at_endpoints.dedup();

    let mut intersections: Vec<Intersection> = Vec::new();
    {
        // The minimum length of an infill line to anchor. Very short lines cannot
        // be trimmed from both sides; it does not help to anchor extremely short
        // infill lines, it consumes too much plastic while not adding to the
        // object's rigidity.
        debug_assert!(scaled_offset > scaled_trim_distance);
        let seps = crate::libslic3r::scaled_epsilon();
        let line_len_threshold_drop_both_sides = scaled_offset * (2. / (PI / 6.).cos() + 0.5) + seps;
        let line_len_threshold_anchor_both_sides = line_len_threshold_drop_both_sides + scaled_offset;
        let line_len_threshold_drop_single_side = scaled_offset * (1. / (PI / 6.).cos() + 1.5) + seps;
        let line_len_threshold_anchor_single_side = line_len_threshold_drop_single_side + scaled_offset;

        for line_idx in 0..lines.len() {
            if lines[line_idx].points.is_empty() {
                continue;
            }
            let front_point = lines[line_idx].points[0];
            let back_point = *lines[line_idx].points.last().expect("non-empty");

            // Find the nearest line from the start point of the line.
            let has_tjoint = |pt: Point, lines: &[Polyline]| -> Option<usize> {
                let filter_t_joint = |idx: usize| -> bool {
                    if idx != line_idx {
                        // Verify that the point projects onto the line.
                        let line = lines_src[idx];
                        let v = (line.b - line.a).to_vec2d();
                        let va = (pt - line.a).to_vec2d();
                        let l2 = v.squared_norm();
                        if l2 > 0. {
                            let t = va.dot(v);
                            return t > seps && t < l2 - seps;
                        }
                    }
                    false
                };
                let (_, idx, _) = rtree.query_nearest(pt, &filter_t_joint)?;
                let pl = &lines[idx];
                if pl.points.is_empty() {
                    // The closest infill line was already dropped as it was too
                    // short. Such an infill line should not make a T-joint anyway.
                    None
                } else if pl.points.len() >= 2
                    && (Line {
                        a: pl.points[0],
                        b: *pl.points.last().expect("non-empty"),
                    })
                    .distance_to_squared(pt)
                        <= 1000. * 1000.
                {
                    Some(idx)
                } else {
                    None
                }
            };
            // Refuse to create a T-joint if the infill lines touch at their ends.
            let filter_end_point_connections = |i: Option<usize>| -> Option<usize> {
                let i = i?;
                let (lo, hi) = if line_idx > i {
                    (i, line_idx)
                } else {
                    (line_idx, i)
                };
                if lines_touching_at_endpoints.binary_search(&(lo, hi)).is_err() {
                    // Not an end-point connection, it is a valid T-joint.
                    Some(i)
                } else {
                    None
                }
            };
            let tjoint_front = filter_end_point_connections(has_tjoint(front_point, &lines));
            let tjoint_back = filter_end_point_connections(has_tjoint(back_point, &lines));

            let num_tjoints = i32::from(tjoint_front.is_some()) + i32::from(tjoint_back.is_some());
            if num_tjoints > 0 {
                let line_len = crate::multipoint::MultiPoint::length(&lines[line_idx]);
                let (drop, anchor) = if num_tjoints == 1 {
                    // Connected to perimeters on a single side only, connected to
                    // another infill line on the other side.
                    (
                        line_len < line_len_threshold_drop_single_side,
                        line_len > line_len_threshold_anchor_single_side,
                    )
                } else {
                    // Not connected to perimeters at all, connected to two infill
                    // lines.
                    debug_assert_eq!(num_tjoints, 2);
                    (
                        line_len < line_len_threshold_drop_both_sides,
                        line_len > line_len_threshold_anchor_both_sides,
                    )
                };
                if drop {
                    // Drop a very short line if it is connected to another infill
                    // line. Lines shorter than the spacing are skipped because a
                    // line has to be shrunk by the spacing, and a shorter one
                    // would produce a degenerate polyline.
                    lines[line_idx].points.clear();
                } else if anchor {
                    if let Some(t) = tjoint_front {
                        intersections.push(Intersection::new(
                            &lines_src,
                            t,
                            line_idx,
                            line_idx,
                            front_point,
                            true,
                        ));
                    }
                    if let Some(t) = tjoint_back {
                        intersections.push(Intersection::new(
                            &lines_src, t, line_idx, line_idx, back_point, false,
                        ));
                    }
                } else {
                    // A T-joint at a 60 degree angle, the line is very short: trim
                    // that side.
                    if tjoint_front.is_some() {
                        let dir = (back_point - front_point).to_vec2d().normalized()
                            * (scaled_trim_distance * 1.155);
                        lines[line_idx].points[0] =
                            front_point + Point::new(dir.x as CoordT, dir.y as CoordT);
                    }
                    if tjoint_back.is_some() {
                        let front_now = lines[line_idx].points[0];
                        let dir =
                            (front_now - back_point).to_vec2d().normalized() * (scaled_trim_distance * 1.155);
                        let last = lines[line_idx].points.len() - 1;
                        lines[line_idx].points[last] =
                            back_point + Point::new(dir.x as CoordT, dir.y as CoordT);
                    }
                }
            }
        }
        // Remove the intersections that point to a dropped line.
        let mut i = 0;
        while i < intersections.len() {
            if lines[intersections[i].closest_line].points.is_empty() {
                let last = intersections.pop().expect("non-empty");
                if i < intersections.len() {
                    intersections[i] = last;
                }
            } else {
                i += 1;
            }
        }
    }

    // Sort lexicographically by `closest_line` and left/right orientation
    // (`std::sort`, FillAdaptive.cpp:1024). Ties are the point of this sort -
    // the loop below walks runs of equal (closest_line, left) - and the tie
    // order survives into the output through the projection sort inside each
    // run, which itself ties for two intersections at the same position along
    // the line. `msvc_sort_by` leaves the ties where the Windows build of
    // OrcaSlicer 2.3.2 leaves them. No corpus case can arbitrate it: adaptive
    // and support-cubic infill appear in none of the 56.
    crate::algorithm::msvc_sort::msvc_sort_by(&mut intersections, |i1, i2| {
        if i1.closest_line == i2.closest_line {
            i32::from(i1.left) < i32::from(i2.left)
        } else {
            i1.closest_line < i2.closest_line
        }
    });

    let mut merged_with: Vec<usize> = (0..lines.len()).collect();

    // Append the boundary polygon with all its holes to the index, so that hooks
    // can be checked against the boundary.
    {
        if let Some(&last) = boundary.contour.points.last() {
            let mut prev = last;
            for &point in &boundary.contour.points {
                rtree.insert(prev, point, poly_idx);
                poly_idx += 1;
                prev = point;
            }
        }
        for polygon in &boundary.holes {
            if let Some(&last) = polygon.points.last() {
                let mut prev = last;
                for &point in &polygon.points {
                    rtree.insert(prev, point, poly_idx);
                    poly_idx += 1;
                    prev = point;
                }
            }
        }
    }

    fn update_merged_polyline_idx(merged_with: &mut [usize], pl_idx: usize) -> usize {
        let mut last = pl_idx;
        loop {
            let lower = merged_with[last];
            if lower == last {
                merged_with[pl_idx] = lower;
                return lower;
            }
            last = lower;
        }
    }

    let update_merged_polyline = |intersection: &mut Intersection,
                                  merged_with: &mut [usize],
                                  lines: &[Polyline]| {
        let idx = update_merged_polyline_idx(merged_with, intersection.intersect_pl);
        intersection.intersect_pl = idx;
        // After the polylines are merged, `front` has to be recomputed from
        // whether `intersect_point` is the first or the last point.
        if intersection.fresh(lines) {
            intersection.front = lines[intersection.intersect_pl].points[0] == intersection.intersect_point;
        }
    };

    // Merge the polylines touching at their ends. This should be a very rare
    // case, but it happens surprisingly often.
    for i in (0..lines_touching_at_endpoints.len()).rev() {
        let (pl1, pl2_in) = lines_touching_at_endpoints[i];
        debug_assert!(pl1 < pl2_in);
        // `pl1` was visited for the first time; `pl2` may already have been merged
        // with another polyline, even with this one.
        let pl2 = update_merged_polyline_idx(&mut merged_with, pl2_in);
        // Avoid closing a loop, ignore dropped infill lines.
        if pl1 != pl2 && !lines[pl1].points.is_empty() && !lines[pl2].points.is_empty() {
            let p1f = lines[pl1].points[0];
            let p1b = *lines[pl1].points.last().expect("non-empty");
            let p2f = lines[pl2].points[0];
            let p2b = *lines[pl2].points.last().expect("non-empty");
            let d11 = (p1f - p2f).to_vec2d().squared_norm();
            let d12 = (p1f - p2b).to_vec2d().squared_norm();
            let d21 = (p1b - p2f).to_vec2d().squared_norm();
            let d22 = (p1b - p2b).to_vec2d().squared_norm();
            let d1min = d11.min(d12);
            let d2min = d21.min(d22);
            if d1min < d2min {
                lines[pl1].reverse();
                if d12 == d1min {
                    lines[pl2].reverse();
                }
            } else if d22 == d2min {
                lines[pl2].reverse();
            }
            let mid = {
                let a = *lines[pl1].points.last().expect("non-empty");
                let b = lines[pl2].points[0];
                Point::new((a.x + b.x) / 2, (a.y + b.y) / 2)
            };
            let last = lines[pl1].points.len() - 1;
            lines[pl1].points[last] = mid;
            let tail: Points = lines[pl2].points[1..].to_vec();
            lines[pl1].points.extend(tail);
            lines[pl2].points.clear();
            merged_with[pl2] = pl1;
        }
    }

    // Keep `intersect_line` outside the loop so it does not get reallocated.
    let mut intersect_line: Vec<(usize, f64)> = Vec::new();
    let mut min_idx = 0usize;
    while min_idx < intersections.len() {
        intersect_line.clear();
        // All the nearest points (T-joints) ending at the same line are projected
        // onto this line, which makes finding the nearest point easy.
        {
            let cl = lines_src[intersections[min_idx].closest_line];
            let line_dir = (cl.b - cl.a).to_vec2d();
            let mut max_idx = min_idx;
            while max_idx < intersections.len()
                && intersections[min_idx].closest_line == intersections[max_idx].closest_line
                && intersections[min_idx].left == intersections[max_idx].left
            {
                intersect_line.push((
                    max_idx,
                    line_dir.dot(intersections[max_idx].intersect_point.to_vec2d()),
                ));
                max_idx += 1;
            }
            min_idx = max_idx;
            debug_assert!(!intersect_line.is_empty());
            // Sort the intersections along `line_dir` (`std::sort`,
            // FillAdaptive.cpp:1125). Two intersections that project onto the
            // same point along the line tie, and `intersect_line.front()` /
            // `back()` are read straight out of this order to decide which hook
            // is grown. `msvc_sort_by` leaves the ties where the Windows build
            // of OrcaSlicer 2.3.2 leaves them.
            crate::algorithm::msvc_sort::msvc_sort_by(&mut intersect_line, |a, b| a.1 < b.1);
        }

        if intersect_line.len() == 1 {
            // Simple case: the current intersection is the only one touching its
            // adjacent line.
            let fi = intersect_line[0].0;
            let mut first_i = intersections[fi];
            update_merged_polyline(&mut first_i, &mut merged_with, &lines);
            intersections[fi] = first_i;
            if first_i.fresh(&lines) {
                // Try to connect left or right. If there is not enough space for
                // `hook_length`, take the longer side.
                add_hook(
                    &first_i,
                    scaled_offset,
                    hook_length,
                    scaled_trim_distance,
                    &rtree,
                    &lines_src,
                    &mut lines,
                );
                intersections[fi].used = true;
            }
            continue;
        }

        for first_idx in 0..intersect_line.len() {
            let fi = intersect_line[first_idx].0;
            let mut first_i = intersections[fi];
            update_merged_polyline(&mut first_i, &mut merged_with, &lines);
            intersections[fi] = first_i;
            if !first_i.fresh(&lines) {
                // The intersection has been processed, or the polyline has been
                // merged into another polyline.
                continue;
            }

            // Get the previous or the next intersection on the same line, and pick
            // the closer one.
            if first_idx > 0 {
                let pi = intersect_line[first_idx - 1].0;
                let mut prev = intersections[pi];
                update_merged_polyline(&mut prev, &mut merged_with, &lines);
                intersections[pi] = prev;
            }
            if first_idx + 1 < intersect_line.len() {
                let ni = intersect_line[first_idx + 1].0;
                let mut next = intersections[ni];
                update_merged_polyline(&mut next, &mut merged_with, &lines);
                intersections[ni] = next;
            }
            let ni = get_nearest_intersection(&intersect_line, first_idx, &intersections, &lines);
            let mut nearest_i = intersections[ni];
            debug_assert_eq!(first_i.closest_line, nearest_i.closest_line);

            // A line between the two intersection points.
            let offset_line = create_offset_line(
                Line {
                    a: first_i.intersect_point,
                    b: nearest_i.intersect_point,
                },
                &first_i,
                &lines_src,
                scaled_offset,
            );
            // Check whether both intersections lie on `offset_line` and get their
            // points of intersection at the same time. Those become the start and
            // the end of the hook.
            let mut first_i_point = Point::new(0, 0);
            let mut nearest_i_point = Point::new(0, 0);
            let mut could_connect = false;
            if nearest_i.fresh(&lines) {
                let a = lines_src[first_i.intersect_line].intersection(&offset_line);
                let b = lines_src[nearest_i.intersect_line].intersection(&offset_line);
                if let (Some(a), Some(b)) = (a, b) {
                    first_i_point = a;
                    nearest_i_point = b;
                    could_connect = true;
                }
            }
            could_connect &= (nearest_i_point - first_i_point).to_vec2d().squared_norm()
                <= hook_length_max * hook_length_max;
            if could_connect {
                // Both intersections are so close that their polylines can be
                // connected. Verify that no other infill line intersects this
                // anchor line.
                let a_line = first_i.intersect_line;
                let b_line = nearest_i.intersect_line;
                let filter = move |idx: usize| idx != a_line && idx != b_line;
                let mut closest = Vec::new();
                rtree.query_intersects(first_i_point, nearest_i_point, &filter, &mut closest);
                could_connect = closest.is_empty();
            }
            let mut connected = false;
            if could_connect {
                // No other infill line intersects this anchor line: extrude it as
                // a whole.
                if first_i.intersect_pl == nearest_i.intersect_pl {
                    // Both intersections are on the same polyline, so a loop is
                    // being closed.
                    if !first_i.front {
                        std::mem::swap(&mut first_i_point, &mut nearest_i_point);
                    }
                    let pts = &mut lines[first_i.intersect_pl].points;
                    pts[0] = first_i_point;
                    let last = pts.len() - 1;
                    pts[last] = nearest_i_point;
                    pts.insert(0, nearest_i_point);
                } else {
                    // Both intersections are on different polylines.
                    let cl = lines_src[first_i.closest_line];
                    let dir = perp((cl.b - cl.a).to_vec2d().normalized())
                        * if first_i.left {
                            scaled_trim_distance
                        } else {
                            -scaled_trim_distance
                        };
                    let mut l = Line {
                        a: first_i_point,
                        b: nearest_i_point,
                    };
                    l.translate(Point::new(dir.x as CoordT, dir.y as CoordT));
                    let pt_start = if lines[first_i.intersect_pl].points.len() == 3 {
                        first_i.other_hook_intersects(&lines, &l)
                    } else {
                        None
                    };
                    let pt_end = if lines[nearest_i.intersect_pl].points.len() == 3 {
                        nearest_i.other_hook_intersects(&lines, &l)
                    } else {
                        None
                    };

                    let mut first_points = std::mem::take(&mut lines[first_i.intersect_pl].points);
                    let second_points = lines[nearest_i.intersect_pl].points.clone();
                    first_points.reserve(second_points.len());
                    if first_i.front {
                        first_points.reverse();
                    }
                    if let Some(p) = pt_start {
                        first_points[0] = p;
                    }
                    let last = first_points.len() - 1;
                    first_points[last] = first_i_point;
                    first_points.push(nearest_i_point);
                    if nearest_i.front {
                        first_points.extend(second_points[1..].iter().copied());
                    } else {
                        // `second_points.rbegin() + 1` to `rend()`.
                        first_points.extend(second_points[..second_points.len() - 1].iter().rev().copied());
                    }
                    if let Some(p) = pt_end {
                        let last = first_points.len() - 1;
                        first_points[last] = p;
                    }
                    // Keep the polyline at the lower index slot.
                    if first_i.intersect_pl < nearest_i.intersect_pl {
                        lines[first_i.intersect_pl].points = first_points;
                        lines[nearest_i.intersect_pl].points.clear();
                        merged_with[nearest_i.intersect_pl] = first_i.intersect_pl;
                    } else {
                        lines[nearest_i.intersect_pl].points = first_points;
                        lines[first_i.intersect_pl].points.clear();
                        merged_with[first_i.intersect_pl] = nearest_i.intersect_pl;
                    }
                }
                nearest_i.used = true;
                intersections[ni] = nearest_i;
                connected = true;
            }
            if !connected {
                // Try to connect left or right. If there is not enough space for
                // `hook_length`, take the longer side.
                add_hook(
                    &first_i,
                    scaled_offset,
                    hook_length,
                    scaled_trim_distance,
                    &rtree,
                    &lines_src,
                    &mut lines,
                );
            }
            intersections[fi].used = true;
        }
    }

    lines.into_iter().filter(|pl| !pl.points.is_empty()).collect()
}

// ---------------------------------------------------------------------------
// Filler
// ---------------------------------------------------------------------------

/// `Slic3r::FillAdaptive::Filler`, serving both `ipAdaptiveCubic` and
/// `ipSupportCubic`.
#[derive(Debug, Clone, Default)]
pub struct Filler<'a> {
    pub base: FillBase<'a>,
    /// `Fill::adapt_fill_octree`, built by
    /// `PrintObject::prepare_adaptive_infill_data()`. See the module doc.
    pub octree: Option<&'a Octree>,
}

impl<'a> Fill<'a> for Filler<'a> {
    fn base(&self) -> &FillBase<'a> {
        &self.base
    }
    fn base_mut(&mut self) -> &mut FillBase<'a> {
        &mut self.base
    }
    /// `f->adapt_fill_octree = ...` from `Layer::make_fills`.
    fn set_adaptive_octree(&mut self, octree: Option<&'a Octree>) {
        self.octree = octree;
    }
    /// `FillAdaptive::Filler::is_self_crossing()`.
    fn is_self_crossing(&self) -> bool {
        true
    }
    /// `FillAdaptive::Filler::no_sort()`: let the G-code export reorder the
    /// infill lines.
    fn no_sort(&self) -> bool {
        false
    }

    /// `FillAdaptive::Filler::_fill_surface_single`.
    ///
    /// Upstream `assert`s the octree is present and would dereference a null
    /// pointer in a release build; without one the surface is skipped here.
    fn fill_surface_single(
        &mut self,
        params: &FillParams<'a>,
        _thickness_layers: u16,
        _direction: (f32, Point),
        expolygon: ExPolygon,
        polylines_out: &mut Polylines,
    ) {
        let Some(octree) = self.octree else {
            return;
        };

        let mut all_polylines: Polylines;
        {
            // Three contexts for the three directions of the infill lines.
            let mut lines: Vec<Line> = Vec::new();
            for direction_idx in 0..3 {
                let mut context = AdaptiveFillContext::new(octree, self.base.z, direction_idx);
                generate_infill_lines_recursive(
                    &mut context,
                    octree,
                    octree.root_cube,
                    0,
                    octree.max_depth(),
                );
                lines.append(&mut context.into_lines());
            }
            // Convert the lines to polylines.
            all_polylines = lines
                .into_iter()
                .map(|l| Polyline::from_two_points(l.a, l.b))
                .collect();

            // Apply the multiline offset if needed.
            multiline_fill(&mut all_polylines, params, self.base.spacing as f32);

            // Crop all the polylines.
            all_polylines = intersection_pl(&all_polylines, &expolygon_to_polygons(&expolygon));
        }

        // After `intersection_pl` some polylines with only one line are split into
        // more lines.
        for polyline in all_polylines.iter_mut() {
            if polyline.points.len() > 2 {
                let first = polyline.points[0];
                let last = *polyline.points.last().expect("non-empty");
                polyline.points.clear();
                polyline.points.push(first);
                polyline.points.push(last);
            }
        }
        // `connect_lines_using_hooks` opens with `assert(poly.points.size() == 2)`
        // and indexes the end points unconditionally. The trimming above leaves
        // exactly two points on everything that had more; this guard stands in for
        // that assertion for anything `intersection_pl` may have left shorter.
        all_polylines.retain(|pl| pl.points.len() >= 2);

        let hook_length = f64::from((CoordT::MAX as f32).min(scale_(f64::from(params.anchor_length)) as f32));
        let hook_length_max =
            f64::from((CoordT::MAX as f32).min(scale_(f64::from(params.anchor_length_max)) as f32));

        let all_polylines_with_hooks = if all_polylines.len() > 1 {
            connect_lines_using_hooks(
                all_polylines,
                &expolygon,
                self.base.spacing,
                hook_length,
                hook_length_max,
            )
        } else {
            all_polylines
        };

        chain_or_connect_infill(
            all_polylines_with_hooks,
            &expolygon,
            polylines_out,
            self.base.spacing,
            params,
        );
    }
}

#[cfg(test)]
mod tests;
