//! Port of libslic3r/GCode/SeamPlacer.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! Decides where each perimeter loop starts. Every point of every external
//! perimeter of every layer becomes a [`SeamCandidate`]; each candidate is scored
//! by how visible it is (a ray-cast occlusion model over the object's mesh), how
//! sharp the corner is, whether it overhangs, whether it is buried inside the
//! print, and whether the user painted a seam enforcer or blocker over it. One
//! candidate per loop wins ([`pick_seam_point`]), and in the aligned modes the
//! winners are then clustered into cross-layer "seam strings" and smoothed onto a
//! cubic B-spline ([`SeamPlacer::align_seam_points`]) so that the seam runs
//! straight up the print.
//!
//! [`SeamPlacer::place_seam`] is the entry point `extrude_loop` calls to rotate a
//! loop onto its chosen seam.
//!
//! # Ownership model
//!
//! * `std::unordered_map<const PrintObject*, PrintObjectSeamData>` becomes a
//!   `Vec<PrintObjectSeamData>` indexed by the object's index in
//!   `Print::objects()`. That also fixes the iteration order, which upstream
//!   leaves to the hash map.
//! * `SeamCandidate::Perimeter &perimeter` - a reference shared by every point of
//!   a loop, which is why upstream stores the perimeters in a `deque` - becomes
//!   [`SeamCandidate::perimeter`], an index into [`LayerSeams::perimeters`].
//! * `layer->object()->print()` back pointers become explicit arguments.
//!
//! # Deviations
//!
//! * **Decimation is skipped.** `compute_global_occlusion` runs
//!   `its_short_edge_collpase(triangle_set, 16000)` before sampling and
//!   ray-casting. That routine shuffles a face list with `std::shuffle` over
//!   `std::mt19937_64`, and `std::shuffle`'s consumption of the engine is
//!   unspecified, so upstream's own decimated mesh differs between standard
//!   libraries. It is purely a speed optimisation for the ray casts, which the
//!   AABB tree already makes logarithmic in the triangle count, so the full
//!   triangle set is sampled and ray-cast here. Visibility is computed against
//!   more geometry, not less.
//! * **Seam painting is live.** [`gather_enforcers_blockers`] reads
//!   `ModelVolume::seam_facets`, which a project file fills through
//!   [`crate::format::bbs_3mf`] (`paint_seam`) and
//!   [`crate::triangle_selector::TriangleSelector`] decodes. An unpainted model still
//!   yields empty enforcer and blocker meshes, as upstream does.
//! * `AABBTreeLines::LinesDistancer` is a linear scan - see
//!   [`aabb_tree::LinesDistancer`].
//! * `tbb::parallel_for` becomes `rayon`. In
//!   [`SeamPlacer::calculate_overhangs_and_layer_embedding`] upstream carries one
//!   `prev_layer_distancer` across a whole `blocked_range`; here every layer
//!   builds the distancer for the layer below it, which is order independent and
//!   yields the same values.
//! * `#ifdef DEBUG_FILES` (`GlobalModelInfo::debug_export`, `debug_export_points`
//!   and the cluster / aligned-cluster `.obj` dumps in `align_seam_points`) is not
//!   ported: debug output only.

pub mod aabb_tree;
pub mod curves;
pub mod kd_tree;
pub mod sampling;

use rayon::prelude::*;
use slic3r_admesh::IndexedTriangleSet;

use crate::extrusion_entity::{ClosestPathPoint, ExtrusionEntity, ExtrusionLoop};
use crate::extrusion_role::ExtrusionRole;
use crate::flow::FlowRole;
use crate::layer::Layer;
use crate::libslic3r::{scaled, unscale, EPSILON};
use crate::model::ModelVolumeType;
use crate::point::{angle, Point, Vec2d, Vec2f, Vec3f};
use crate::polygon::{Polygon, Polygons};
use crate::print::Print;
use crate::print_config::SeamPosition;
use crate::triangle_mesh::its_transform;
use crate::triangle_selector::EnforcerBlockerType;

use aabb_tree::{Linef, LinesDistancer, Tree3f};
use kd_tree::{KdTree3f, NPOS};

// ---------------------------------------------------------------------------
// SeamPlacer constants (SeamPlacer.hpp)
// ---------------------------------------------------------------------------

/// Number of samples generated on the mesh. `SQR_RAYS_PER_SAMPLE_POINT^2` rays
/// are cast from each of them.
pub const RAYCASTING_VISIBILITY_SAMPLES_COUNT: usize = 30000;
/// Target triangle count of the decimation pass - see the module doc on why the
/// decimation itself is not ported.
pub const FAST_DECIMATION_TRIANGLE_COUNT_TARGET: usize = 16000;
/// Square root of the number of rays per sample point.
pub const SQR_RAYS_PER_SAMPLE_POINT: usize = 5;

/// Snapping angle: angles larger than this are snapped to during seam painting.
pub const SHARP_ANGLE_SNAPPING_THRESHOLD: f32 = 55.0 * std::f32::consts::PI / 180.0;
/// Overhang angle, measured from the vertical, that still yields good seams.
pub const OVERHANG_ANGLE_THRESHOLD: f32 = 45.0 * std::f32::consts::PI / 180.0;

/// How important the corner angle is compared to visibility (1.0 is neutral).
pub const ANGLE_IMPORTANCE_ALIGNED: f32 = 0.6;
/// Nearest mode uses a much higher angle importance, to beat the noise in the
/// visibility information.
pub const ANGLE_IMPORTANCE_NEAREST: f32 = 1.0;

/// Long polygon sides close to a custom seam drawing are oversampled with this
/// step size.
pub const ENFORCER_OVERSAMPLING_DISTANCE: f32 = 0.2;

/// How much worse a point may score and still be pulled into a seam cluster
/// instead of the original seam point on the same layer.
pub const SEAM_ALIGN_SCORE_TOLERANCE: f32 = 0.3;
/// How far to search for a seam from the current position: this times the flow
/// width.
pub const SEAM_ALIGN_TOLERABLE_DIST_FACTOR: f32 = 4.0;
/// Minimum number of seams in a cluster for alignment to happen.
pub const SEAM_ALIGN_MINIMUM_STRING_SEAMS: usize = 6;
/// Millimetres covered by one spline segment; determines the number of segments.
///
/// Upstream quirk, preserved: this is declared `static constexpr size_t` but
/// initialised from the literal `4.0f`, so it really is the integer 4, and the
/// division it takes part in (`total_length / seam_align_mm_per_segment`) is a
/// float divided by a `size_t`.
pub const SEAM_ALIGN_MM_PER_SEGMENT: usize = 4;

// ---------------------------------------------------------------------------
// SeamPlacerImpl free functions
// ---------------------------------------------------------------------------

/// `sgn(val)`.
#[inline]
fn sgn(val: f32) -> i32 {
    i32::from(0.0 < val) - i32::from(val < 0.0)
}

/// `gauss(value, mean_x_coord, mean_value, falloff_speed)`.
///
/// The base function is `(e^(1/(x^2+1)) - 1) / (e - 1)`.
#[inline]
pub fn gauss(value: f32, mean_x_coord: f32, mean_value: f32, falloff_speed: f32) -> f32 {
    let shifted = value - mean_x_coord;
    let denominator = falloff_speed * shifted * shifted + 1.0;
    let exponent = 1.0 / denominator;
    mean_value * (exponent.exp() - 1.0) / (std::f32::consts::E - 1.0)
}

/// `compute_angle_penalty(ccw_angle)`: a gaussian combined with a sigmoid, so
/// that concave points are penalised much less than convex ones.
#[inline]
pub fn compute_angle_penalty(ccw_angle: f32) -> f32 {
    gauss(ccw_angle, 0.0, 1.0, 3.0) + 1.0 / (2.0 + (-ccw_angle).exp())
}

/// `class Frame`: a coordinate frame built from its Z axis.
#[derive(Debug, Clone, Copy)]
struct Frame {
    m_x: Vec3f,
    m_y: Vec3f,
    m_z: Vec3f,
}

impl Frame {
    /// `Frame::set_from_z(z)`.
    fn from_z(z: Vec3f) -> Self {
        let m_z = z.normalized();
        let tmp_z = m_z;
        let tmp_x = if tmp_z.x.abs() > 0.99 {
            Vec3f::new(0.0, 1.0, 0.0)
        } else {
            Vec3f::new(1.0, 0.0, 0.0)
        };
        let m_y = tmp_z.cross(tmp_x).normalized();
        let m_x = m_y.cross(tmp_z);
        Self { m_x, m_y, m_z }
    }

    /// `Frame::to_world(a)`.
    #[inline]
    fn to_world(self, a: Vec3f) -> Vec3f {
        self.m_x * a.x + self.m_y * a.y + self.m_z * a.z
    }
}

/// `sample_hemisphere_uniform(samples)`.
#[inline]
fn sample_hemisphere_uniform(samples: [f32; 2]) -> Vec3f {
    let term1 = 2.0 * std::f32::consts::PI * samples[0];
    let term2 = 2.0 * (samples[1] - samples[1] * samples[1]).sqrt();
    Vec3f::new(
        term1.cos() * term2,
        term1.sin() * term2,
        (1.0 - 2.0 * samples[1]).abs(),
    )
}

/// `its_face_normal(triangles, face_id)` for the local `Vec3f` mesh.
fn its_face_normal(vertices: &[Vec3f], indices: &[[i32; 3]], face_id: usize) -> Vec3f {
    let f = indices[face_id];
    let v0 = vertices[f[0] as usize];
    let v1 = vertices[f[1] as usize];
    let v2 = vertices[f[2] as usize];
    (v1 - v0).cross(v2 - v1).normalized()
}

/// `raycast_visibility(raycasting_tree, triangles, samples, negative_volumes_start_index, seam_position)`.
///
/// A hemisphere of rays is cast from every mesh sample; each ray that hits the
/// model from the front subtracts one `DECREASE_STEP` from that sample's
/// visibility. With negative volumes present the winding is counted instead,
/// walking the hits in reverse because the state of the ray is known at its last
/// hit: outside the model and outside any negative volume.
fn raycast_visibility(
    raycasting_tree: &Tree3f,
    vertices: &[Vec3f],
    indices: &[[i32; 3]],
    samples: &sampling::TriangleSetSamples,
    negative_volumes_start_index: usize,
    seam_position: SeamPosition,
) -> Vec<f32> {
    // Uniform samples over a hemisphere.
    let step_size = 1.0 / SQR_RAYS_PER_SAMPLE_POINT as f32;
    let mut precomputed_sample_directions =
        vec![Vec3f::zero(); SQR_RAYS_PER_SAMPLE_POINT * SQR_RAYS_PER_SAMPLE_POINT];
    for x_idx in 0..SQR_RAYS_PER_SAMPLE_POINT {
        // Upstream writes `x_idx * step_size + step_size / 2.0` with a `double`
        // literal, so the addition happens in double and is narrowed afterwards.
        let sample_x = (x_idx as f64 * f64::from(step_size) + f64::from(step_size) / 2.0) as f32;
        for y_idx in 0..SQR_RAYS_PER_SAMPLE_POINT {
            let dir_index = x_idx * SQR_RAYS_PER_SAMPLE_POINT + y_idx;
            let sample_y = (y_idx as f64 * f64::from(step_size) + f64::from(step_size) / 2.0) as f32;
            precomputed_sample_directions[dir_index] = sample_hemisphere_uniform([sample_x, sample_y]);
        }
    }

    let model_contains_negative_parts = negative_volumes_start_index < indices.len();
    let eps = aabb_tree::intersect_triangle_epsilon(raycasting_tree);
    const DECREASE_STEP: f32 = 1.0 / (SQR_RAYS_PER_SAMPLE_POINT * SQR_RAYS_PER_SAMPLE_POINT) as f32;

    let mut result = vec![0.0f32; samples.positions.len()];
    result.par_iter_mut().enumerate().for_each(|(s_idx, out)| {
        // Kept outside the ray loop so it is not reallocated per query, as
        // upstream keeps its `hits` outside the `blocked_range` loop.
        let mut hits: Vec<aabb_tree::Hit> = Vec::new();
        *out = 1.0;

        let center = samples.positions[s_idx];
        let normal = samples.normals[s_idx];
        if seam_position == SeamPosition::AlignedBack {
            let front_adjustment = ((normal.dot(Vec3f::new(0.0, -1.0, 0.0)) + 1.2) * 0.5).clamp(0.0, 1.0);
            *out += front_adjustment;
        }

        // Apply the local direction through the Frame; the local direction is
        // relative to +Z being forward.
        let f = Frame::from_z(normal);

        for &dir in &precomputed_sample_directions {
            let mut final_ray_dir = f.to_world(dir);
            if !model_contains_negative_parts {
                // Start above the surface. Upstream casts the origin and the
                // direction up to `Vec3d` for the query - the ray arithmetic and
                // the box tests run in double, the mesh and the tree stay float
                // (`SeamPlacer.cpp:180-183`).
                let ray_origin = (center + normal * 0.01).cast::<f64>();
                if let Some(hitpoint) = aabb_tree::intersect_ray_first_hit(
                    vertices,
                    indices,
                    raycasting_tree,
                    ray_origin,
                    final_ray_dir.cast::<f64>(),
                    eps,
                ) {
                    if its_face_normal(vertices, indices, hitpoint.id as usize).dot(final_ray_dir) <= 0.0 {
                        *out -= DECREASE_STEP;
                    }
                }
            } else {
                // TODO improve the logic for order-based boolean operations -
                // consider the order of the volumes (upstream's own note).
                let casting_from_negative_volume =
                    samples.triangle_indices[s_idx] >= negative_volumes_start_index;

                let mut ray_origin = center + normal * 0.01;
                if casting_from_negative_volume {
                    // Casting from a negative volume face: invert the direction
                    // and move the start below the surface.
                    final_ray_dir *= -1.0;
                    ray_origin = center - normal * 0.01;
                }
                let some_hit = aabb_tree::intersect_ray_all_hits(
                    vertices,
                    indices,
                    raycasting_tree,
                    ray_origin.cast::<f64>(),
                    final_ray_dir.cast::<f64>(),
                    &mut hits,
                    eps,
                );
                if some_hit {
                    let mut counter = 0i32;
                    // Iterate in reverse, from the last hit, for one simple
                    // reason: the state of the ray there is known - it can be
                    // neither inside the model nor inside a negative volume.
                    for hit in hits.iter().rev() {
                        let face_normal = its_face_normal(vertices, indices, hit.id as usize);
                        if hit.id >= negative_volumes_start_index as i32 {
                            // A negative volume hit: a face aligned with the ray
                            // direction means we are leaving negative space, which
                            // under reverse analysis means entering it.
                            counter -= sgn(face_normal.dot(final_ray_dir));
                        } else {
                            counter += sgn(face_normal.dot(final_ray_dir));
                        }
                    }
                    if counter == 0 {
                        *out -= DECREASE_STEP;
                    }
                }
            }
        }
    });

    result
}

/// `calculate_polygon_angles_at_vertices(polygon, lengths, min_arm_length)`.
///
/// Upstream quirk, preserved: `idx_curr` is incremented past the end of the
/// polygon on the last iteration, and the running `distance_to_prev` /
/// `distance_to_next` are updated with it, but the loop stops there so the stale
/// index is never read. The two `while` loops that move `idx_prev` and `idx_next`
/// are also asymmetric - `idx_prev` is *pulled forward* with `next_idx_modulo`
/// while `idx_next` is *pushed forward* with the same call - which is what makes
/// the two arms straddle the current vertex.
pub fn calculate_polygon_angles_at_vertices(
    polygon: &Polygon,
    lengths: &[f32],
    min_arm_length: f32,
) -> Vec<f32> {
    let n = polygon.points.len();
    let mut result = vec![0.0f32; n];
    if n == 0 {
        return result;
    }
    if n == 1 {
        result[0] = 0.0;
        return result;
    }

    let mut idx_prev = 0usize;
    let mut idx_curr = 0usize;
    let mut idx_next = 0usize;

    let mut distance_to_prev = 0.0f32;
    let mut distance_to_next = 0.0f32;

    // Push idx_prev far enough back as initialization.
    while distance_to_prev < min_arm_length {
        idx_prev = prev_idx_modulo(idx_prev, n);
        distance_to_prev += lengths[idx_prev];
    }

    for _i in 0..n {
        // Pull idx_prev towards the current index as far as the arm length allows.
        while distance_to_prev - lengths[idx_prev] > min_arm_length {
            distance_to_prev -= lengths[idx_prev];
            idx_prev = next_idx_modulo(idx_prev, n);
        }

        // Push idx_next forward as far as needed.
        while distance_to_next < min_arm_length {
            distance_to_next += lengths[idx_next];
            idx_next = next_idx_modulo(idx_next, n);
        }

        // Angle between idx_prev, idx_curr and idx_next.
        let p0 = polygon.points[idx_prev];
        let p1 = polygon.points[idx_curr];
        let p2 = polygon.points[idx_next];
        result[idx_curr] = angle((p1 - p0).to_vec2d(), (p2 - p1).to_vec2d()) as f32;

        let curr_distance = lengths[idx_curr];
        idx_curr += 1;
        distance_to_prev += curr_distance;
        distance_to_next -= curr_distance;
    }

    result
}

/// `Slic3r::next_idx_modulo(idx, count)`.
#[inline]
fn next_idx_modulo(idx: usize, count: usize) -> usize {
    let idx = idx + 1;
    if idx == count {
        0
    } else {
        idx
    }
}

/// `Slic3r::prev_idx_modulo(idx, count)`.
#[inline]
fn prev_idx_modulo(idx: usize, count: usize) -> usize {
    if idx == 0 {
        count - 1
    } else {
        idx - 1
    }
}

/// `unscale(point)` as an unscaled 2D vector.
#[inline]
fn unscale_point(p: Point) -> Vec2d {
    Vec2d::new(unscale(p.x), unscale(p.y))
}

// ---------------------------------------------------------------------------
// SeamCandidate / Perimeter
// ---------------------------------------------------------------------------

/// `enum class EnforcedBlockedSeamPoint`.
///
/// The discriminants are load bearing: `SeamComparator` compares them with `>`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum EnforcedBlockedSeamPoint {
    Blocked = 0,
    Neutral = 1,
    Enforced = 2,
}

/// `struct Perimeter`: one perimeter loop.
#[derive(Debug, Clone, Default)]
pub struct Perimeter {
    pub start_index: usize,
    /// Upstream's comment says "inclusive"; its code assigns
    /// `result.points.size()` after the loop's points have been appended and every
    /// loop over it runs `start_index..end_index`, so it is exclusive.
    pub end_index: usize,
    pub seam_index: usize,
    pub flow_width: f32,

    /// During alignment a final position may be stored here, in which case
    /// `finalized` is set. The final seam position is not restricted to points of
    /// the loop - in theory it can be anywhere. The random mode uses the same
    /// flexibility to place its seam.
    pub finalized: bool,
    pub final_seam_position: Vec3f,
}

/// `struct SeamCandidate`.
#[derive(Debug, Clone)]
pub struct SeamCandidate {
    pub position: Vec3f,
    /// Index into [`LayerSeams::perimeters`] of the loop this point belongs to.
    /// Upstream is a reference shared by every point of the loop.
    pub perimeter: usize,
    pub visibility: f32,
    pub overhang: f32,
    /// Upstream quirk, defused: `unsupported_dist` is the one member the
    /// `SeamCandidate` constructor does not initialise, so on the bottom layer -
    /// where `calculate_overhangs_and_layer_embedding` has no previous layer to
    /// measure against and never writes it - `place_seam` reads an uninitialised
    /// float into its `overhang` out-parameter. It is initialised to zero here.
    pub unsupported_dist: f32,
    /// Distance inside the merged layer regions, used to detect perimeter points
    /// hidden inside the print (e.g. a multi-material join). A negative sign means
    /// inside the print; it comes from the `EdgeGrid` structure.
    pub embedded_distance: f32,
    pub local_ccw_angle: f32,
    pub type_: EnforcedBlockedSeamPoint,
    /// Marks this candidate as the central point of an enforced segment on the
    /// perimeter - important for alignment.
    pub central_enforcer: bool,
}

impl SeamCandidate {
    /// `SeamCandidate(pos, perimeter, local_ccw_angle, type)`.
    fn new(pos: Vec3f, perimeter: usize, local_ccw_angle: f32, type_: EnforcedBlockedSeamPoint) -> Self {
        Self {
            position: pos,
            perimeter,
            visibility: 0.0,
            overhang: 0.0,
            unsupported_dist: 0.0,
            embedded_distance: 0.0,
            local_ccw_angle,
            type_,
            central_enforcer: false,
        }
    }
}

/// `PrintObjectSeamData::LayerSeams`.
#[derive(Debug, Clone, Default)]
pub struct LayerSeams {
    pub perimeters: Vec<Perimeter>,
    pub points: Vec<SeamCandidate>,
    pub points_tree: KdTree3f,
}

/// `struct PrintObjectSeamData`.
#[derive(Debug, Clone, Default)]
pub struct PrintObjectSeamData {
    /// One entry per layer of the print object.
    pub layers: Vec<LayerSeams>,
}

impl PrintObjectSeamData {
    /// `PrintObjectSeamData::clear()`.
    pub fn clear(&mut self) {
        self.layers.clear();
    }
}

// ---------------------------------------------------------------------------
// GlobalModelInfo
// ---------------------------------------------------------------------------

/// `struct GlobalModelInfo`: the occlusion samples plus the painted enforcers and
/// blockers.
#[derive(Default)]
pub struct GlobalModelInfo {
    mesh_samples: sampling::TriangleSetSamples,
    mesh_samples_visibility: Vec<f32>,
    mesh_samples_tree: KdTree3f,
    mesh_samples_radius: f32,

    enforcers_vertices: Vec<Vec3f>,
    enforcers_indices: Vec<[i32; 3]>,
    blockers_vertices: Vec<Vec3f>,
    blockers_indices: Vec<[i32; 3]>,
    enforcers_tree: Tree3f,
    blockers_tree: Tree3f,
}

impl std::fmt::Debug for GlobalModelInfo {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("GlobalModelInfo")
            .field("mesh_samples", &self.mesh_samples.positions.len())
            .field("mesh_samples_radius", &self.mesh_samples_radius)
            .finish()
    }
}

impl GlobalModelInfo {
    /// `GlobalModelInfo::is_enforced(position, radius)`.
    fn is_enforced(&self, position: Vec3f, radius: f32) -> bool {
        if self.enforcers_indices.is_empty() {
            return false;
        }
        let radius_sqr = radius * radius;
        aabb_tree::is_any_triangle_in_radius(
            &self.enforcers_vertices,
            &self.enforcers_indices,
            &self.enforcers_tree,
            position,
            radius_sqr,
        )
    }

    /// `GlobalModelInfo::is_blocked(position, radius)`.
    fn is_blocked(&self, position: Vec3f, radius: f32) -> bool {
        if self.blockers_indices.is_empty() {
            return false;
        }
        let radius_sqr = radius * radius;
        aabb_tree::is_any_triangle_in_radius(
            &self.blockers_vertices,
            &self.blockers_indices,
            &self.blockers_tree,
            position,
            radius_sqr,
        )
    }

    /// `GlobalModelInfo::calculate_point_visibility(position)`: the mesh samples
    /// near `position`, weighted by how close they are to it both in space and
    /// along their own tangent planes.
    fn calculate_point_visibility(&self, position: Vec3f) -> f32 {
        let points = self
            .mesh_samples_tree
            .find_nearby_points(position, self.mesh_samples_radius);
        if points.is_empty() {
            return 1.0;
        }

        let compute_dist_to_plane = |position: Vec3f, plane_origin: Vec3f, plane_normal: Vec3f| -> f32 {
            let orig_to_point = position - plane_origin;
            orig_to_point.dot(plane_normal).abs()
        };

        let mut total_weight = 0.0f32;
        let mut total_visibility = 0.0f32;
        for &sample_idx in &points {
            let sample_point = self.mesh_samples.positions[sample_idx];
            let sample_normal = self.mesh_samples.normals[sample_idx];

            let mut weight =
                self.mesh_samples_radius - compute_dist_to_plane(position, sample_point, sample_normal);
            weight += self.mesh_samples_radius - (position - sample_point).norm() as f32;
            total_visibility += weight * self.mesh_samples_visibility[sample_idx];
            total_weight += weight;
        }

        total_visibility / total_weight
    }
}

/// `its_merge(a, b)` for the local `Vec3f` mesh representation.
fn its_merge_into(
    vertices: &mut Vec<Vec3f>,
    indices: &mut Vec<[i32; 3]>,
    src: &slic3r_admesh::IndexedTriangleSet,
) {
    let offset = vertices.len() as i32;
    vertices.extend(src.vertices.iter().map(|v| Vec3f::new(v.x, v.y, v.z)));
    indices.extend(
        src.indices
            .iter()
            .map(|f| [f[0] + offset, f[1] + offset, f[2] + offset]),
    );
}

/// `its_transform(its, t)`, restricted to the vertex positions.
fn transform_points(vertices: &mut [Vec3f], t: &crate::point::Transform3d) {
    for v in vertices.iter_mut() {
        let p = t.apply(v.cast::<f64>());
        *v = p.cast::<f32>();
    }
}

/// `compute_global_occlusion(result, po, throw_if_canceled, seam_position)`.
///
/// See the module doc: `its_short_edge_collpase` is deliberately not applied.
fn compute_global_occlusion(
    result: &mut GlobalModelInfo,
    print: &Print,
    object_idx: usize,
    seam_position: SeamPosition,
) {
    let object = &print.objects()[object_idx];
    let obj_transform = object.trafo_centered();

    let mut vertices: Vec<Vec3f> = Vec::new();
    let mut indices: Vec<[i32; 3]> = Vec::new();
    let mut negative_vertices: Vec<Vec3f> = Vec::new();
    let mut negative_indices: Vec<[i32; 3]> = Vec::new();

    // Add all parts.
    if let Some(model_object) = print.model_object_of(object) {
        for model_volume in &model_object.volumes {
            let vt = model_volume.volume_type();
            if vt == ModelVolumeType::ModelPart || vt == ModelVolumeType::NegativeVolume {
                let model_transformation = *model_volume.get_matrix();
                let mut its = model_volume.mesh().its.clone();
                crate::triangle_mesh::its_transform(&mut its, &model_transformation, true);
                if vt == ModelVolumeType::ModelPart {
                    its_merge_into(&mut vertices, &mut indices, &its);
                } else {
                    its_merge_into(&mut negative_vertices, &mut negative_indices, &its);
                }
            }
        }
    }

    // `its_short_edge_collpase(..., FAST_DECIMATION_TRIANGLE_COUNT_TARGET)` on
    // both sets would go here; see the module doc.
    let negative_volumes_start_index = indices.len();
    let vertex_offset = vertices.len() as i32;
    vertices.extend_from_slice(&negative_vertices);
    indices.extend(
        negative_indices
            .iter()
            .map(|f| [f[0] + vertex_offset, f[1] + vertex_offset, f[2] + vertex_offset]),
    );
    transform_points(&mut vertices, &obj_transform);

    if indices.is_empty() {
        return;
    }

    result.mesh_samples =
        sampling::sample_its_uniform_parallel(RAYCASTING_VISIBILITY_SAMPLES_COUNT, &vertices, &indices);
    result.mesh_samples_tree = KdTree3f::build(result.mesh_samples.positions.clone());

    // The search area for the random visibility samples on the mesh. The number of
    // random samples within a given radius is approximately Poisson distributed;
    // the complementary exponential distribution gives the area that holds more
    // than `samples` samples with probability `probability`:
    // P(S > samples in A) = e^-(samples/(density*A)), solved for A.
    let probability = 0.9f32;
    let samples = 4.0f32;
    let density = RAYCASTING_VISIBILITY_SAMPLES_COUNT as f32 / result.mesh_samples.total_area;
    let search_area = samples / (-probability.ln() * density);
    let search_radius = (search_area / std::f32::consts::PI).sqrt();
    result.mesh_samples_radius = search_radius;

    let raycasting_tree = aabb_tree::build_aabb_tree_over_indexed_triangle_set(&vertices, &indices);
    result.mesh_samples_visibility = raycast_visibility(
        &raycasting_tree,
        &vertices,
        &indices,
        &result.mesh_samples,
        negative_volumes_start_index,
        seam_position,
    );
}

/// `gather_enforcers_blockers(result, po)` (`SeamPlacer.cpp:711-740`).
///
/// Collects every seam-painted volume's ENFORCER and BLOCKER facets, transforms each into the
/// object's centred frame and merges them into the two meshes `is_enforced` / `is_blocked`
/// raycast against. The paint comes from a project file's `paint_seam` attribute; an unpainted
/// model leaves both meshes empty, as upstream does.
fn gather_enforcers_blockers(result: &mut GlobalModelInfo, print: &Print, object_idx: usize) {
    let object = &print.objects()[object_idx];
    let obj_transform = object.trafo_centered();

    if let Some(model_object) = print.model_object_of(object) {
        for mv in &model_object.volumes {
            if !mv.is_seam_painted() {
                continue;
            }
            let model_transformation = obj_transform * *mv.get_transformation().get_matrix();

            let mut enforcers = mv.seam_facets.get_facets(mv, EnforcerBlockerType::ENFORCER);
            // "ORCA: Keep normals outward when mirroring seam enforcers" — the `true` is
            // `fix_left_handed`.
            its_transform(&mut enforcers, &model_transformation, true);
            merge_into(
                &mut result.enforcers_vertices,
                &mut result.enforcers_indices,
                &enforcers,
            );

            let mut blockers = mv.seam_facets.get_facets(mv, EnforcerBlockerType::BLOCKER);
            its_transform(&mut blockers, &model_transformation, true);
            merge_into(
                &mut result.blockers_vertices,
                &mut result.blockers_indices,
                &blockers,
            );
        }
    }

    result.enforcers_tree = aabb_tree::build_aabb_tree_over_indexed_triangle_set(
        &result.enforcers_vertices,
        &result.enforcers_indices,
    );
    result.blockers_tree = aabb_tree::build_aabb_tree_over_indexed_triangle_set(
        &result.blockers_vertices,
        &result.blockers_indices,
    );
}

/// `its_merge(a, b)` onto the split vertex / index vectors this module keeps instead of an
/// `indexed_triangle_set`: the appended faces are rebased onto the existing vertex count,
/// which is what `its_merge` does.
fn merge_into(vertices: &mut Vec<Vec3f>, indices: &mut Vec<[i32; 3]>, b: &IndexedTriangleSet) {
    let base = vertices.len() as i32;
    vertices.extend(b.vertices.iter().map(|v| Vec3f::new(v.x, v.y, v.z)));
    indices.extend(b.indices.iter().map(|t| [t[0] + base, t[1] + base, t[2] + base]));
}

// ---------------------------------------------------------------------------
// perimeter extraction
// ---------------------------------------------------------------------------

/// `extract_perimeter_polygons(layer, corresponding_regions_out)`: the external
/// perimeter polygons of a layer, each with the index of the layer region it came
/// from (`None` where upstream stores a null pointer).
///
/// Upstream quirk, preserved: the `if (polygons.empty())` fallback inside the
/// collection branch tests the *whole* output vector, not just what the current
/// collection contributed, so it can only fire for the first collection of the
/// layer.
pub fn extract_perimeter_polygons(layer: &Layer) -> (Polygons, Vec<Option<usize>>) {
    let mut polygons: Polygons = Vec::new();
    let mut regions: Vec<Option<usize>> = Vec::new();

    for (region_idx, layer_region) in layer.regions().iter().enumerate() {
        for ex_entity in &layer_region.perimeters.entities {
            if let ExtrusionEntity::Collection(collection) = ex_entity {
                // A collection of inner, outer and overhang perimeters.
                for perimeter in &collection.entities {
                    let mut role = perimeter.role();
                    if let ExtrusionEntity::Loop(l) = perimeter {
                        for path in &l.paths {
                            if path.role() == ExtrusionRole::ExternalPerimeter {
                                role = ExtrusionRole::ExternalPerimeter;
                            }
                        }
                    }
                    if role == ExtrusionRole::ExternalPerimeter {
                        let mut p = Vec::new();
                        perimeter.collect_points(&mut p);
                        polygons.push(Polygon::from_points(p));
                        regions.push(Some(region_idx));
                    }
                }
                if polygons.is_empty() {
                    let mut p = Vec::new();
                    ex_entity.collect_points(&mut p);
                    polygons.push(Polygon::from_points(p));
                    regions.push(Some(region_idx));
                }
            } else {
                let mut p = Vec::new();
                ex_entity.collect_points(&mut p);
                polygons.push(Polygon::from_points(p));
                regions.push(Some(region_idx));
            }
        }
    }

    if polygons.is_empty() {
        // No perimeter polygons at all (perimeters disabled, ...): insert a dummy
        // point. That is easier than checking everywhere whether the layer is
        // empty, and no seam will be placed on this layer anyway.
        polygons.push(Polygon::from_points(vec![Point::new(0, 0)]));
        regions.push(None);
    }

    (polygons, regions)
}

/// `process_perimeter_polygon(orig_polygon, z_coord, region, global_model_info, result)`.
///
/// Builds the [`SeamCandidate`]s of one loop: the corner angles, the
/// enforcer/blocker classification, the oversampling of long sides that lie close
/// to a custom seam drawing, and the "central enforcer" marking of the longest
/// enforced patch.
///
/// `flow` carries `(width, nozzle_diameter)` of the region's external perimeter
/// flow, which upstream reads through `region->flow(frExternalPerimeter)`.
fn process_perimeter_polygon(
    orig_polygon: &Polygon,
    z_coord: f32,
    flow: Option<(f32, f32)>,
    global_model_info: &GlobalModelInfo,
    result: &mut LayerSeams,
) {
    if orig_polygon.points.is_empty() {
        return;
    }
    let mut polygon = orig_polygon.clone();
    let was_clockwise = polygon.make_counter_clockwise();
    // `region != nullptr ? region->flow(frExternalPerimeter).nozzle_diameter() : 0.5f`.
    let angle_arm_len = flow.map_or(0.5f32, |(_, nozzle)| nozzle);

    let n = polygon.points.len();
    let mut lengths: Vec<f32> = Vec::with_capacity(n);
    for point_idx in 0..n - 1 {
        lengths.push(
            (unscale_point(polygon.points[point_idx]) - unscale_point(polygon.points[point_idx + 1])).norm()
                as f32,
        );
    }
    // Upstream quirk, preserved: only the closing edge is floored at 0.1, and the
    // floor is a `double` literal so the `max` is evaluated in double.
    lengths.push(
        (unscale_point(polygon.points[0]) - unscale_point(polygon.points[n - 1]))
            .norm()
            .max(0.1) as f32,
    );
    let polygon_angles = calculate_polygon_angles_at_vertices(&polygon, &lengths, angle_arm_len);

    let perimeter_idx = result.perimeters.len();
    result.perimeters.push(Perimeter::default());

    // `std::queue<Vec3f> orig_polygon_points`, drained by an index.
    let orig_points: Vec<Vec3f> = polygon
        .points
        .iter()
        .map(|p| {
            let u = unscale_point(*p);
            Vec3f::new(u.x as f32, u.y as f32, z_coord)
        })
        .collect();
    let first = orig_points[0];
    let mut orig_queue_head = 0usize;
    let mut oversampled_points: std::collections::VecDeque<Vec3f> = std::collections::VecDeque::new();
    let mut orig_angle_index = 0usize;

    let start_index = result.points.len();
    let width = flow.map_or(0.0f32, |(w, _)| w);
    result.perimeters[perimeter_idx].start_index = start_index;
    result.perimeters[perimeter_idx].flow_width = width;

    let mut some_point_enforced = false;
    while orig_queue_head < orig_points.len() || !oversampled_points.is_empty() {
        let mut type_ = EnforcedBlockedSeamPoint::Neutral;
        let position;
        let mut local_ccw_angle = 0.0f32;
        let mut orig_point = false;
        if let Some(p) = oversampled_points.pop_front() {
            position = p;
        } else {
            position = orig_points[orig_queue_head];
            orig_queue_head += 1;
            local_ccw_angle = if was_clockwise {
                -polygon_angles[orig_angle_index]
            } else {
                polygon_angles[orig_angle_index]
            };
            orig_angle_index += 1;
            orig_point = true;
        }

        if global_model_info.is_enforced(position, width) {
            type_ = EnforcedBlockedSeamPoint::Enforced;
        }
        if global_model_info.is_blocked(position, width) {
            type_ = EnforcedBlockedSeamPoint::Blocked;
        }
        some_point_enforced = some_point_enforced || type_ == EnforcedBlockedSeamPoint::Enforced;

        if orig_point {
            let pos_of_next = if orig_queue_head >= orig_points.len() {
                first
            } else {
                orig_points[orig_queue_head]
            };
            let distance_to_next = (position - pos_of_next).norm() as f32;
            if global_model_info.is_enforced(position, distance_to_next) {
                let vec_to_next = (pos_of_next - position).normalized();
                let step_size = ENFORCER_OVERSAMPLING_DISTANCE;
                let mut step = step_size;
                while step < distance_to_next {
                    oversampled_points.push_back(position + vec_to_next * step);
                    step += step_size;
                }
            }
        }

        result.points.push(SeamCandidate::new(
            position,
            perimeter_idx,
            local_ccw_angle,
            type_,
        ));
    }

    let end_index = result.points.len();
    result.perimeters[perimeter_idx].end_index = end_index;

    if some_point_enforced {
        // Find the patches of enforced points (a patch being a continuous run of
        // them), take the longest, and mark its middle - or its sharpest point -
        // so that it gets high priority on this perimeter.
        let perimeter_size = end_index - start_index;
        let next_index =
            |idx: usize| -> usize { start_index + next_idx_modulo(idx - start_index, perimeter_size) };

        let mut patches_starts_ends: Vec<usize> = Vec::new();
        for i in start_index..end_index {
            let this_enforced = result.points[i].type_ == EnforcedBlockedSeamPoint::Enforced;
            let next_enforced = result.points[next_index(i)].type_ == EnforcedBlockedSeamPoint::Enforced;
            if !this_enforced && next_enforced {
                patches_starts_ends.push(next_index(i));
            }
            if this_enforced && !next_enforced {
                patches_starts_ends.push(next_index(i));
            }
        }
        // An empty list means the whole perimeter is enforced; do nothing then.
        if !patches_starts_ends.is_empty() {
            debug_assert!(patches_starts_ends.len() % 2 == 0);
            // If the first entry is not an enforced point it marks a patch *end*;
            // move it to the back and start on the second, to simplify the loop.
            let mut start_on_second = false;
            if result.points[patches_starts_ends[0]].type_ != EnforcedBlockedSeamPoint::Enforced {
                start_on_second = true;
                patches_starts_ends.push(patches_starts_ends[0]);
            }
            // Now pick the longest patch.
            //
            // Upstream quirk, preserved: `patches_starts_ends` holds *absolute* indices into
            // `result.points` (`next_index` adds `start_index`), while `perimeter_size` is a
            // *relative* count, so the wrapping branch subtracts an absolute index from a
            // relative size. For any perimeter other than the layer's first that underflows,
            // which on upstream's `size_t` wraps to a huge number and makes that patch win.
            // `wrapping_sub` / `wrapping_add` reproduce it exactly; Rust's debug overflow
            // check would otherwise panic where upstream silently carries on. Found by
            // `a_painted_seam_enforcer_pulls_the_seam_into_its_wedge`, which is the first test
            // to reach this code at all.
            let patch_len = |start_end: (usize, usize)| -> usize {
                if start_end.1 < start_end.0 {
                    start_end.0.wrapping_add(perimeter_size.wrapping_sub(start_end.1))
                } else {
                    start_end.1 - start_end.0
                }
            };
            let mut longest_patch = (0usize, 0usize);
            let mut patch_idx = usize::from(start_on_second);
            while patch_idx + 1 < patches_starts_ends.len() {
                let current_patch = (patches_starts_ends[patch_idx], patches_starts_ends[patch_idx + 1]);
                if patch_len(longest_patch) < patch_len(current_patch) {
                    longest_patch = current_patch;
                }
                patch_idx += 2;
            }
            let mut viable_points_indices: Vec<usize> = Vec::new();
            let mut large_angle_points_indices: Vec<usize> = Vec::new();
            let mut point_idx = longest_patch.0;
            while point_idx != longest_patch.1 {
                viable_points_indices.push(point_idx);
                if result.points[point_idx].local_ccw_angle.abs() > SHARP_ANGLE_SNAPPING_THRESHOLD {
                    large_angle_points_indices.push(point_idx);
                }
                point_idx = next_index(point_idx);
            }
            debug_assert!(!viable_points_indices.is_empty());
            if viable_points_indices.is_empty() {
                return;
            }
            if large_angle_points_indices.is_empty() {
                let central_idx = viable_points_indices[viable_points_indices.len() / 2];
                result.points[central_idx].central_enforcer = true;
            } else {
                // Upstream quirk, preserved: this branch halves the index list's
                // *length* and then indexes into it, unlike the branch above which
                // halves and indexes in one expression - the two are the same thing
                // written differently, and both take the middle element.
                let central_idx = large_angle_points_indices.len() / 2;
                result.points[large_angle_points_indices[central_idx]].central_enforcer = true;
            }
        }
    }
}

/// `find_previous_and_next_perimeter_point(perimeter_points, point_index)`.
///
/// Upstream defines this but no longer calls it at this pin; it is ported for
/// completeness. Upstream quirk, preserved: the "previous" neighbour of the first
/// point is `end_index`, one past the last point of the loop, not `end_index - 1`.
#[allow(dead_code)]
fn find_previous_and_next_perimeter_point(
    perimeter_points: &[SeamCandidate],
    perimeters: &[Perimeter],
    point_index: usize,
) -> (usize, usize) {
    let current = &perimeter_points[point_index];
    let perimeter = &perimeters[current.perimeter];
    // For the majority of points the neighbours lie right behind and in front of
    // them in the vector.
    let mut prev = point_index.wrapping_sub(1);
    let mut next = point_index + 1;

    if point_index == perimeter.start_index {
        prev = perimeter.end_index;
    }
    if point_index == perimeter.end_index - 1 {
        next = perimeter.start_index;
    }
    (prev, next)
}

// ---------------------------------------------------------------------------
// SeamComparator
// ---------------------------------------------------------------------------

/// `struct SeamComparator`.
#[derive(Debug, Clone, Copy)]
pub struct SeamComparator {
    pub setup: SeamPosition,
    pub angle_importance: f32,
}

impl SeamComparator {
    /// `SeamComparator(setup)`.
    pub fn new(setup: SeamPosition) -> Self {
        let angle_importance = if setup == SeamPosition::Nearest {
            ANGLE_IMPORTANCE_NEAREST
        } else {
            ANGLE_IMPORTANCE_ALIGNED
        };
        Self {
            setup,
            angle_importance,
        }
    }

    /// `SeamComparator::is_first_better(a, b, preffered_location = {0, 0})`: is
    /// `a` a better seam candidate than `b`?
    ///
    /// The order of the tests *is* the algorithm and is reproduced exactly:
    /// central enforcers (aligned modes only), then the enforcer/blocker type,
    /// then overhang avoidance, then hidden points, then - for `Rear` - the raw Y
    /// coordinate, and only then the combined penalty.
    pub fn is_first_better(&self, a: &SeamCandidate, b: &SeamCandidate, preffered_location: Vec2f) -> bool {
        if (self.setup == SeamPosition::Aligned || self.setup == SeamPosition::AlignedBack)
            && a.central_enforcer != b.central_enforcer
        {
            return a.central_enforcer;
        }

        // Blockers / enforcers, top priority.
        if a.type_ != b.type_ {
            return a.type_ > b.type_;
        }

        // Avoid overhangs.
        if a.overhang > 0.0 || b.overhang > 0.0 {
            return a.overhang < b.overhang;
        }

        // Prefer hidden points (more than 0.5 mm inside).
        if a.embedded_distance < -0.5 && b.embedded_distance > -0.5 {
            return true;
        }
        if b.embedded_distance < -0.5 && a.embedded_distance > -0.5 {
            return false;
        }

        if self.setup == SeamPosition::Rear && a.position.y != b.position.y {
            return a.position.y > b.position.y;
        }

        let mut distance_penalty_a = 0.0f32;
        let mut distance_penalty_b = 0.0f32;
        if self.setup == SeamPosition::Nearest {
            distance_penalty_a = 1.0
                - gauss(
                    (Vec2f::new(a.position.x, a.position.y) - preffered_location).norm() as f32,
                    0.0,
                    1.0,
                    0.005,
                );
            distance_penalty_b = 1.0
                - gauss(
                    (Vec2f::new(b.position.x, b.position.y) - preffered_location).norm() as f32,
                    0.0,
                    1.0,
                    0.005,
                );
        }

        // The penalties are kept close to the range [0, 1.x], but that should not
        // be relied upon.
        let penalty_a = a.overhang
            + a.visibility
            + self.angle_importance * compute_angle_penalty(a.local_ccw_angle)
            + distance_penalty_a;
        let penalty_b = b.overhang
            + b.visibility
            + self.angle_importance * compute_angle_penalty(b.local_ccw_angle)
            + distance_penalty_b;

        penalty_a < penalty_b
    }

    /// `SeamComparator::is_first_not_much_worse(a, b)`: used during alignment to
    /// decide whether an aligned candidate is close enough in quality to the
    /// current seam of its perimeter, and by the random seam generator.
    pub fn is_first_not_much_worse(
        &self,
        a: &SeamCandidate,
        b: &SeamCandidate,
        perimeters: &[Perimeter],
    ) -> bool {
        if (self.setup == SeamPosition::Aligned || self.setup == SeamPosition::AlignedBack)
            && a.central_enforcer != b.central_enforcer
        {
            // Prefer the centres of enforcers.
            return a.central_enforcer;
        }

        if a.type_ == EnforcedBlockedSeamPoint::Enforced {
            return true;
        }
        if a.type_ == EnforcedBlockedSeamPoint::Blocked {
            return false;
        }
        if a.type_ != b.type_ {
            return a.type_ > b.type_;
        }

        // Avoid overhangs.
        if (a.overhang > 0.0 || b.overhang > 0.0)
            && (a.overhang - b.overhang).abs() > (0.1 * perimeters[a.perimeter].flow_width)
        {
            return a.overhang < b.overhang;
        }

        // Prefer hidden points (more than 0.5 mm inside).
        if a.embedded_distance < -0.5 && b.embedded_distance > -0.5 {
            return true;
        }
        if b.embedded_distance < -0.5 && a.embedded_distance > -0.5 {
            return false;
        }

        if self.setup == SeamPosition::Random {
            return true;
        }

        if self.setup == SeamPosition::Rear {
            return a.position.y + SEAM_ALIGN_SCORE_TOLERANCE * 5.0 > b.position.y;
        }

        let penalty_a =
            a.overhang + a.visibility + self.angle_importance * compute_angle_penalty(a.local_ccw_angle);
        let penalty_b =
            b.overhang + b.visibility + self.angle_importance * compute_angle_penalty(b.local_ccw_angle);

        penalty_a <= penalty_b || penalty_a - penalty_b < SEAM_ALIGN_SCORE_TOLERANCE
    }

    /// `SeamComparator::are_similar(a, b)`.
    pub fn are_similar(&self, a: &SeamCandidate, b: &SeamCandidate, perimeters: &[Perimeter]) -> bool {
        self.is_first_not_much_worse(a, b, perimeters) && self.is_first_not_much_worse(b, a, perimeters)
    }
}

// ---------------------------------------------------------------------------
// seam point picking
// ---------------------------------------------------------------------------

/// `pick_seam_point(perimeter_points, start_index, comparator)`.
pub fn pick_seam_point(layer: &mut LayerSeams, start_index: usize, comparator: &SeamComparator) {
    let perimeter_idx = layer.points[start_index].perimeter;
    let end_index = layer.perimeters[perimeter_idx].end_index;

    let mut seam_index = start_index;
    for index in start_index..end_index {
        if comparator.is_first_better(
            &layer.points[index],
            &layer.points[seam_index],
            Vec2f::new(0.0, 0.0),
        ) {
            seam_index = index;
        }
    }
    layer.perimeters[perimeter_idx].seam_index = seam_index;
}

/// `pick_nearest_seam_point_index(perimeter_points, start_index, preffered_location)`.
fn pick_nearest_seam_point_index(layer: &LayerSeams, start_index: usize, preffered_location: Vec2f) -> usize {
    let perimeter_idx = layer.points[start_index].perimeter;
    let end_index = layer.perimeters[perimeter_idx].end_index;
    let comparator = SeamComparator::new(SeamPosition::Nearest);

    let mut seam_index = start_index;
    for index in start_index..end_index {
        if comparator.is_first_better(
            &layer.points[index],
            &layer.points[seam_index],
            preffered_location,
        ) {
            seam_index = index;
        }
    }
    seam_index
}

/// `pick_random_seam_point(perimeter_points, start_index)`.
///
/// Keeps a list of viable points and their edge lengths; a point that is
/// distinctly *better* than the current example throws the list away and restarts
/// from there, so the surviving list holds points of one type that do not badly
/// overhang. One of them is then picked with a probability proportional to its
/// outgoing edge length.
///
/// Upstream quirk, preserved: the "random" number is a hash of the *first* point
/// of the loop (`fract(|sin(dot(pos, (12.9898, 78.233, 133.3333))) * 43758.5453|)`),
/// so it is deterministic per loop position, and the seed is read before the scan
/// - from `viable_example_index == start_index` - not after it.
pub fn pick_random_seam_point(layer: &mut LayerSeams, start_index: usize) {
    let comparator = SeamComparator::new(SeamPosition::Random);

    struct Viable {
        index: usize,
        edge_length: f32,
        edge: Vec3f,
    }

    let mut viable_example_index = start_index;
    let perimeter_idx = layer.points[start_index].perimeter;
    let end_index = layer.perimeters[perimeter_idx].end_index;
    let mut viables: Vec<Viable> = Vec::new();

    let pseudornd_seed = layer.points[viable_example_index].position;
    // The magic numbers are upstream's verbatim; `43758.5453` carries more digits
    // than a float holds, which is exactly the point of the hash.
    #[allow(clippy::excessive_precision)]
    let mut rand = (pseudornd_seed.dot(Vec3f::new(12.9898, 78.233, 133.3333)).sin() * 43758.5453).abs();
    rand -= rand as i32 as f32;

    let edge_to_next = |layer: &LayerSeams, index: usize| -> Vec3f {
        let next = if index == end_index - 1 {
            start_index
        } else {
            index + 1
        };
        layer.points[next].position - layer.points[index].position
    };

    for index in start_index..end_index {
        if comparator.are_similar(
            &layer.points[index],
            &layer.points[viable_example_index],
            &layer.perimeters,
        ) {
            let edge = edge_to_next(layer, index);
            viables.push(Viable {
                index,
                edge_length: edge.norm() as f32,
                edge,
            });
        } else if comparator.is_first_not_much_worse(
            &layer.points[viable_example_index],
            &layer.points[index],
            &layer.perimeters,
        ) {
            // `index` is worse than `viable_example_index`; skip this point.
        } else {
            // `index` is better: make it the new example, drop everything
            // gathered so far and start again.
            viable_example_index = index;
            viables.clear();
            let edge = edge_to_next(layer, index);
            viables.push(Viable {
                index,
                edge_length: edge.norm() as f32,
                edge,
            });
        }
    }

    if viables.is_empty() {
        return;
    }

    // Now pick a random point from the stored options.
    let len_sum: f32 = viables.iter().fold(0.0, |acc, v| acc + v.edge_length);
    let mut picked_len = len_sum * rand;

    let mut point_idx = 0usize;
    while picked_len - viables[point_idx].edge_length > 0.0 {
        picked_len -= viables[point_idx].edge_length;
        point_idx += 1;
        if point_idx == viables.len() {
            // Upstream walks off the end of the vector here when rounding makes
            // the accumulated lengths fall short of `picked_len`. Clamp to the
            // last viable point rather than reading out of bounds.
            point_idx -= 1;
            break;
        }
    }

    let seam_index = viables[point_idx].index;
    let final_seam_position =
        layer.points[seam_index].position + viables[point_idx].edge.normalized() * picked_len;
    let perimeter = &mut layer.perimeters[perimeter_idx];
    perimeter.seam_index = seam_index;
    perimeter.final_seam_position = final_seam_position;
    perimeter.finalized = true;
}

// ---------------------------------------------------------------------------
// SeamPlacer
// ---------------------------------------------------------------------------

/// `class SeamPlacer`.
#[derive(Debug, Default)]
pub struct SeamPlacer {
    /// `m_seam_per_object`, indexed by the object's index in `Print::objects()`.
    seam_per_object: Vec<PrintObjectSeamData>,
}

/// The per-layer values [`SeamPlacer::place_seam`] reads out of the `Print`.
///
/// Upstream's `place_seam` takes `const Layer *layer` and walks
/// `layer->object()->config()` and `layer->slice_z` from it. This crate has no
/// back pointers, and the G-code generator's `extrude_loop` does not hold a
/// `Print`, so the values are gathered once per layer by
/// [`SeamPlacer::layer_context`] instead.
#[derive(Debug, Clone, Copy)]
pub struct SeamLayerContext {
    /// Index into `Print::objects()`.
    pub object_idx: usize,
    /// Index into `PrintObject::layers()`.
    pub layer_idx: usize,
    /// `layer->slice_z`.
    pub slice_z: f64,
    /// `po->config().seam_position`.
    pub seam_position: SeamPosition,
    /// `po->config().staggered_inner_seams`.
    pub staggered_inner_seams: bool,
}

impl SeamPlacer {
    pub fn new() -> Self {
        Self {
            seam_per_object: Vec::new(),
        }
    }

    /// Whether [`SeamPlacer::init`] has been run and holds data for this object.
    pub fn has_object(&self, object_idx: usize) -> bool {
        self.seam_per_object
            .get(object_idx)
            .is_some_and(|d| !d.layers.is_empty())
    }

    /// The per-object seam data, for tests and inspection.
    pub fn object_data(&self, object_idx: usize) -> Option<&PrintObjectSeamData> {
        self.seam_per_object.get(object_idx)
    }

    /// `SeamPlacer::init(print, throw_if_canceled_func)`.
    ///
    /// The cancellation callback is dropped: this crate has no background job to
    /// cancel.
    pub fn init(&mut self, print: &Print) {
        self.seam_per_object.clear();
        self.seam_per_object
            .resize_with(print.objects().len(), PrintObjectSeamData::default);

        for object_idx in 0..print.objects().len() {
            let configured_seam_preference = print.objects()[object_idx].config().seam_position();
            let comparator = SeamComparator::new(configured_seam_preference);

            {
                let mut global_model_info = GlobalModelInfo::default();
                gather_enforcers_blockers(&mut global_model_info, print, object_idx);
                if matches!(
                    configured_seam_preference,
                    SeamPosition::Aligned | SeamPosition::Nearest | SeamPosition::AlignedBack
                ) {
                    compute_global_occlusion(
                        &mut global_model_info,
                        print,
                        object_idx,
                        configured_seam_preference,
                    );
                }
                self.gather_seam_candidates(print, object_idx, &global_model_info);
                if matches!(
                    configured_seam_preference,
                    SeamPosition::Aligned | SeamPosition::Nearest | SeamPosition::AlignedBack
                ) {
                    self.calculate_candidates_visibility(object_idx, &global_model_info);
                }
            } // global_model_info (a large structure) is no longer needed

            self.calculate_overhangs_and_layer_embedding(print, object_idx);

            if configured_seam_preference != SeamPosition::Nearest {
                // For Nearest the seam is picked in `place_seam`, where the actual
                // nozzle position is known.
                let layers = &mut self.seam_per_object[object_idx].layers;
                layers.par_iter_mut().for_each(|layer| {
                    let mut current = 0usize;
                    while current < layer.points.len() {
                        let perimeter_idx = layer.points[current].perimeter;
                        let next = layer.perimeters[perimeter_idx].end_index;
                        if configured_seam_preference == SeamPosition::Random {
                            pick_random_seam_point(layer, current);
                        } else {
                            pick_seam_point(layer, current, &comparator);
                        }
                        current = next;
                    }
                });
            }

            if matches!(
                configured_seam_preference,
                SeamPosition::Aligned | SeamPosition::Rear | SeamPosition::AlignedBack
            ) {
                self.align_seam_points(print, object_idx, &comparator);
            }
        }
    }

    /// `SeamPlacer::gather_seam_candidates(po, global_model_info)`.
    fn gather_seam_candidates(
        &mut self,
        print: &Print,
        object_idx: usize,
        global_model_info: &GlobalModelInfo,
    ) {
        let object = &print.objects()[object_idx];
        let seam_data = &mut self.seam_per_object[object_idx];
        seam_data.layers = vec![LayerSeams::default(); object.layers().len()];

        // Resolve the external perimeter flow of every layer region up front:
        // `LayerRegion::flow` needs the print region and the layer context, which
        // are not reachable from inside the parallel loop below.
        let flows: Vec<Vec<Option<(f32, f32)>>> = object
            .layers()
            .iter()
            .map(|layer| {
                let ctx = layer.context(print.config(), object.config());
                layer
                    .regions()
                    .iter()
                    .map(|lr| {
                        let region = &print.print_regions()[lr.region_id()];
                        lr.flow(region, &ctx, FlowRole::ExternalPerimeter)
                            .ok()
                            .map(|f| (f.width(), f.nozzle_diameter()))
                    })
                    .collect()
            })
            .collect();

        seam_data
            .layers
            .par_iter_mut()
            .enumerate()
            .for_each(|(layer_idx, layer_seams)| {
                let layer = &object.layers()[layer_idx];
                let unscaled_z = layer.slice_z as f32;
                // NOTE: the corresponding region may be absent if the layer has
                // zero perimeters.
                let (polygons, regions) = extract_perimeter_polygons(layer);
                for (poly_index, polygon) in polygons.iter().enumerate() {
                    let flow = regions[poly_index].and_then(|ri| flows[layer_idx][ri]);
                    process_perimeter_polygon(polygon, unscaled_z, flow, global_model_info, layer_seams);
                }
                layer_seams.points_tree =
                    KdTree3f::build(layer_seams.points.iter().map(|p| p.position).collect());
            });
    }

    /// `SeamPlacer::calculate_candidates_visibility(po, global_model_info)`.
    fn calculate_candidates_visibility(&mut self, object_idx: usize, global_model_info: &GlobalModelInfo) {
        let layers = &mut self.seam_per_object[object_idx].layers;
        layers.par_iter_mut().for_each(|layer| {
            for perimeter_point in layer.points.iter_mut() {
                perimeter_point.visibility =
                    global_model_info.calculate_point_visibility(perimeter_point.position);
            }
        });
    }

    /// `SeamPlacer::calculate_overhangs_and_layer_embedding(po)`.
    ///
    /// The overhang of a point is how far it hangs past the layer below, less the
    /// amount the layer height allows at [`OVERHANG_ANGLE_THRESHOLD`].
    /// `embedded_distance` is only computed for layers with more than one region
    /// carrying perimeters - the multi-material join case it exists for.
    fn calculate_overhangs_and_layer_embedding(&mut self, print: &Print, object_idx: usize) {
        let object = &print.objects()[object_idx];
        let layers = &mut self.seam_per_object[object_idx].layers;

        layers
            .par_iter_mut()
            .enumerate()
            .for_each(|(layer_idx, layer_seams)| {
                let prev_layer_distancer = (layer_idx > 0).then(|| {
                    LinesDistancer::new(to_unscaled_linesf(&object.layers()[layer_idx - 1].lslices))
                });

                let mut regions_with_perimeter = 0usize;
                for region in object.layers()[layer_idx].regions() {
                    if !region.perimeters.entities.is_empty() {
                        regions_with_perimeter += 1;
                    }
                }
                let should_compute_layer_embedding = regions_with_perimeter > 1;
                let current_layer_distancer =
                    LinesDistancer::new(to_unscaled_linesf(&object.layers()[layer_idx].lslices));
                let layer_height = object.layers()[layer_idx].height as f32;

                for perimeter_point in layer_seams.points.iter_mut() {
                    let point = Vec2d::new(
                        f64::from(perimeter_point.position.x),
                        f64::from(perimeter_point.position.y),
                    );
                    let flow_width = layer_seams.perimeters[perimeter_point.perimeter].flow_width;
                    if let Some(prev) = &prev_layer_distancer {
                        let dist = prev.signed_distance_from_lines(point) as f32;
                        perimeter_point.overhang =
                            dist + 0.65 * flow_width - OVERHANG_ANGLE_THRESHOLD.tan() * layer_height;
                        if perimeter_point.overhang < 0.0 {
                            perimeter_point.overhang = 0.0;
                        }
                        perimeter_point.unsupported_dist = dist + 0.4 * flow_width;
                    }

                    if should_compute_layer_embedding {
                        // Search for perimeter points hidden inside the print
                        // (e.g. a multi-material join): the best seam positions.
                        perimeter_point.embedded_distance =
                            current_layer_distancer.signed_distance_from_lines(point) as f32
                                + 0.65 * flow_width;
                    }
                }
            });
    }

    /// `SeamPlacer::find_next_seam_in_layer(layers, projected_position, layer_idx, max_distance, comparator)`.
    ///
    /// Returns the seam of `layer_idx` that should join the string being built, if
    /// any: the central enforcer if one is close enough, else the nearest point if
    /// it is not much worse than that layer's current seam, else the best nearby
    /// point under the same test.
    fn find_next_seam_in_layer(
        layers: &[LayerSeams],
        projected_position: Vec3f,
        layer_idx: usize,
        max_distance: f32,
        comparator: &SeamComparator,
    ) -> Option<(usize, usize)> {
        let layer = &layers[layer_idx];
        let nearby_points_indices = layer
            .points_tree
            .find_nearby_points(projected_position, max_distance);
        if nearby_points_indices.is_empty() {
            return None;
        }

        let mut best_nearby_point_index = nearby_points_indices[0];
        let mut nearest_point_index = nearby_points_indices[0];

        let finalized = |idx: usize| layer.perimeters[layer.points[idx].perimeter].finalized;

        // Now find the best nearby point, the nearest point, and their indices.
        for &nearby_point_index in &nearby_points_indices {
            let point = &layer.points[nearby_point_index];
            if finalized(nearby_point_index) {
                // Skip finalized perimeters, try to find one that is not.
                continue;
            }
            if comparator.is_first_better(
                point,
                &layer.points[best_nearby_point_index],
                Vec2f::new(projected_position.x, projected_position.y),
            ) || finalized(best_nearby_point_index)
            {
                best_nearby_point_index = nearby_point_index;
            }
            if (point.position - projected_position).squared_norm()
                < (layer.points[nearest_point_index].position - projected_position).squared_norm()
                || finalized(nearest_point_index)
            {
                nearest_point_index = nearby_point_index;
            }
        }

        if finalized(nearest_point_index) {
            // All points come from an already finalized perimeter; skip.
            return None;
        }

        // From the nearest point, deduce the index of the seam in the next layer.
        let nearest_perimeter = &layer.perimeters[layer.points[nearest_point_index].perimeter];
        let next_layer_seam_index = nearest_perimeter.seam_index;
        let next_layer_seam = &layer.points[next_layer_seam_index];

        // First try to pick a central enforcer if there is one.
        if next_layer_seam.central_enforcer
            && (next_layer_seam.position - projected_position).squared_norm() < (3.0 * max_distance).powi(2)
        {
            return Some((layer_idx, next_layer_seam_index));
        }

        // First try to align the nearest, then the best nearby.
        if comparator.is_first_not_much_worse(
            &layer.points[nearest_point_index],
            next_layer_seam,
            &layer.perimeters,
        ) {
            return Some((layer_idx, nearest_point_index));
        }
        if comparator.is_first_not_much_worse(
            &layer.points[best_nearby_point_index],
            next_layer_seam,
            &layer.perimeters,
        ) {
            return Some((layer_idx, best_nearby_point_index));
        }

        None
    }

    /// `SeamPlacer::find_seam_string(po, start_seam, comparator)`: the cluster of
    /// nearby seams on the layers above and below `start_seam`.
    ///
    /// Upstream quirk, preserved: the walk starts upwards, and when it runs out of
    /// layers - either off the top, or because no seam matched - it reverses to
    /// walk downwards from the *original* start, not from where it stopped.
    fn find_seam_string(
        &self,
        print: &Print,
        object_idx: usize,
        start_seam: (usize, usize),
        comparator: &SeamComparator,
    ) -> Vec<(usize, usize)> {
        let object = &print.objects()[object_idx];
        let layers = &self.seam_per_object[object_idx].layers;
        let layer_idx = start_seam.0 as i64;

        let mut next_layer = layer_idx + 1;
        let mut step = 1i64;
        let mut prev_point_index = start_seam;
        let mut seam_string: Vec<(usize, usize)> = vec![start_seam];

        while next_layer >= 0 {
            if next_layer >= layers.len() as i64 {
                // reverse_lookup_direction()
                step = -1;
                prev_point_index = start_seam;
                next_layer = layer_idx - 1;
                if next_layer < 0 {
                    break;
                }
            }
            let start_perimeter = layers[start_seam.0].points[start_seam.1].perimeter;
            let max_distance = SEAM_ALIGN_TOLERABLE_DIST_FACTOR
                * layers[start_seam.0].perimeters[start_perimeter].flow_width;
            let prev_position = layers[prev_point_index.0].points[prev_point_index.1].position;
            let mut projected_position = prev_position;
            projected_position.z = object.get_layer(next_layer as usize).slice_z as f32;

            let maybe_next_seam = Self::find_next_seam_in_layer(
                layers,
                projected_position,
                next_layer as usize,
                max_distance,
                comparator,
            );

            if let Some(next_seam) = maybe_next_seam {
                seam_string.push(next_seam);
                prev_point_index = next_seam;
            } else if step == 1 {
                // reverse_lookup_direction()
                step = -1;
                prev_point_index = start_seam;
                next_layer = layer_idx - 1;
                if next_layer < 0 {
                    break;
                }
            } else {
                break;
            }
            next_layer += step;
        }
        seam_string
    }

    /// `SeamPlacer::align_seam_points(po, comparator)`.
    ///
    /// Clusters the already chosen seams into cross-layer strings and fits a cubic
    /// B-spline through each. The `SeamCandidate` positions are never moved; the
    /// fitted position is stored in the shared [`Perimeter`], and it need not lie
    /// on the perimeter at all.
    fn align_seam_points(&mut self, print: &Print, object_idx: usize, comparator: &SeamComparator) {
        // Gather every seam of the print object as (layer index, seam index).
        let mut seams: Vec<(usize, usize)> = Vec::new();
        {
            let layers = &self.seam_per_object[object_idx].layers;
            for (layer_idx, layer) in layers.iter().enumerate() {
                let mut current_point_index = 0usize;
                while current_point_index < layer.points.len() {
                    let perimeter_idx = layer.points[current_point_index].perimeter;
                    seams.push((layer_idx, layer.perimeters[perimeter_idx].seam_index));
                    current_point_index = layer.perimeters[perimeter_idx].end_index;
                }
            }

            // Sort before alignment: alignment is sensitive to its initialization,
            // and starting from the best seams gives it a better chance of picking
            // something nice. Upstream uses `std::stable_sort` with
            // `is_first_better` as the comparator; `sort_by` is stable too.
            seams.sort_by(|left, right| {
                let l = &layers[left.0].points[left.1];
                let r = &layers[right.0].points[right.1];
                if comparator.is_first_better(l, r, Vec2f::new(0.0, 0.0)) {
                    std::cmp::Ordering::Less
                } else if comparator.is_first_better(r, l, Vec2f::new(0.0, 0.0)) {
                    std::cmp::Ordering::Greater
                } else {
                    std::cmp::Ordering::Equal
                }
            });
        }

        // Align the seam points: start with the best and skip those already
        // aligned, otherwise start an alignment.
        let mut global_index = 0i64;
        while global_index < seams.len() as i64 {
            let (layer_idx, seam_index) = seams[global_index as usize];
            global_index += 1;
            {
                let layers = &self.seam_per_object[object_idx].layers;
                let perimeter_idx = layers[layer_idx].points[seam_index].perimeter;
                if layers[layer_idx].perimeters[perimeter_idx].finalized {
                    // This perimeter is already aligned; skip the seam.
                    continue;
                }
            }

            let mut seam_string =
                self.find_seam_string(print, object_idx, (layer_idx, seam_index), comparator);
            let step_size = 1 + seam_string.len() / 20;
            let mut alternative_start = 0usize;
            while alternative_start < seam_string.len() {
                let start_layer_idx = seam_string[alternative_start].0;
                let seam_idx = {
                    let layers = &self.seam_per_object[object_idx].layers;
                    let p = layers[start_layer_idx].points[seam_string[alternative_start].1].perimeter;
                    layers[start_layer_idx].perimeters[p].seam_index
                };
                let alternative_seam_string =
                    self.find_seam_string(print, object_idx, (start_layer_idx, seam_idx), comparator);
                if alternative_seam_string.len() > seam_string.len() {
                    seam_string = alternative_seam_string;
                }
                alternative_start += step_size;
            }
            if seam_string.len() < SEAM_ALIGN_MINIMUM_STRING_SEAMS {
                // The string is not long enough to be worth aligning; skip.
                continue;
            }

            // Sort by layer index.
            seam_string.sort_by_key(|s| s.0);

            // Repeat the alignment for the current seam, since it could have been
            // skipped because an alternative path got aligned instead.
            global_index -= 1;

            // Gather the positions of the seams and their weights.
            let (observations, observation_points, weights, total_length) = {
                let layers = &self.seam_per_object[object_idx].layers;
                let angle_3d =
                    |a: Vec3f, b: Vec3f| -> f32 { a.normalized().dot(b.normalized()).acos().abs() };
                let angle_weight = |angle: f32| -> f32 { 1.0 / (0.1 + compute_angle_penalty(angle)) };

                let mut observations: Vec<[f32; 2]> = vec![[0.0, 0.0]; seam_string.len()];
                let mut observation_points: Vec<f32> = vec![0.0; seam_string.len()];
                let mut weights: Vec<f32> = vec![0.0; seam_string.len()];

                let mut total_length = 0.0f32;
                let mut last_point_pos = layers[seam_string[0].0].points[seam_string[0].1].position;
                for index in 0..seam_string.len() {
                    let current = &layers[seam_string[index].0].points[seam_string[index].1];
                    let mut layer_angle = 0.0f32;
                    if index > 0 && index < seam_string.len() - 1 {
                        let prev = layers[seam_string[index - 1].0].points[seam_string[index - 1].1].position;
                        let next = layers[seam_string[index + 1].0].points[seam_string[index + 1].1].position;
                        layer_angle = angle_3d(current.position - prev, next - current.position);
                    }
                    observations[index] = [current.position.x, current.position.y];
                    observation_points[index] = current.position.z;
                    weights[index] = angle_weight(current.local_ccw_angle);
                    let mut curling_influence = if layer_angle > 2.0 * current.local_ccw_angle.abs() {
                        -0.8f32
                    } else {
                        1.0f32
                    };
                    if current.type_ == EnforcedBlockedSeamPoint::Enforced {
                        curling_influence = 1.0;
                        weights[index] += 3.0;
                    }
                    total_length += curling_influence * (last_point_pos - current.position).norm() as f32;
                    last_point_pos = current.position;
                }

                if comparator.setup == SeamPosition::Rear {
                    total_length *= 0.3;
                }
                (observations, observation_points, weights, total_length)
            };

            // Curve fitting.
            let number_of_segments = std::cmp::max(
                1,
                (total_length.max(0.0) / SEAM_ALIGN_MM_PER_SEGMENT as f32) as usize,
            );
            // `fit_curve` asserts `segments_count <= observations.size()`; the
            // clamp keeps a very long string from tripping it in a debug build.
            let number_of_segments = number_of_segments.min(observations.len());
            let curve = curves::fit_cubic_bspline(
                &observations,
                &observation_points,
                &weights,
                number_of_segments,
                0,
            );

            // Compute the fitted point for each point of the string from its Z,
            // store it in that point's `Perimeter` and flag it aligned.
            let layers = &mut self.seam_per_object[object_idx].layers;
            for &(pair_layer, pair_point) in &seam_string {
                let (current_pos, local_ccw_angle, type_, perimeter_idx) = {
                    let p = &layers[pair_layer].points[pair_point];
                    (p.position, p.local_ccw_angle, p.type_, p.perimeter)
                };
                let mut t = 1.0f32.min((local_ccw_angle.abs() / SHARP_ANGLE_SNAPPING_THRESHOLD).powf(3.0));
                if type_ == EnforcedBlockedSeamPoint::Enforced {
                    t = t.max(0.4);
                }

                let fitted_pos = curve.get_fitted_value(current_pos.z);
                // Interpolate between the current and the fitted position,
                // preferring the current one for large weights.
                let final_position =
                    current_pos * t + Vec3f::new(fitted_pos[0], fitted_pos[1], current_pos.z) * (1.0 - t);

                let perimeter = &mut layers[pair_layer].perimeters[perimeter_idx];
                perimeter.seam_index = pair_point;
                perimeter.final_seam_position = final_position;
                perimeter.finalized = true;
            }
        }
    }

    /// `SeamPlacer::layer(...)`: the handful of values [`SeamPlacer::place_seam`]
    /// reads out of the `Print`, gathered once per layer so that the G-code
    /// generator's `extrude_loop` - which has no `Print` in hand - can call
    /// `place_seam` without one.
    ///
    /// `layer_idx` is the index into `PrintObject::layers()`; upstream derives the
    /// same value as `layer->id() - slicing_parameters().raft_layers()`.
    pub fn layer_context(&self, print: &Print, object_idx: usize, layer_idx: usize) -> SeamLayerContext {
        let object = &print.objects()[object_idx];
        SeamLayerContext {
            object_idx,
            layer_idx,
            slice_z: object.layers()[layer_idx].slice_z,
            seam_position: object.config().seam_position(),
            staggered_inner_seams: object.config().staggered_inner_seams(),
        }
    }

    /// `SeamPlacer::place_seam(layer, loop, last_pos, overhang)`.
    ///
    /// Rotates `loop_` so that it starts at the seam chosen for it, and returns the
    /// `unsupported_dist` of the seam candidate, which upstream hands back through
    /// its `float &overhang` out-parameter.
    ///
    /// Upstream asserts that the layer is not a support layer; the caller is
    /// responsible for that here too.
    pub fn place_seam(&self, ctx: &SeamLayerContext, loop_: &mut ExtrusionLoop, last_pos: Point) -> f32 {
        let object_idx = ctx.object_idx;
        let layer_idx = ctx.layer_idx;
        let unscaled_z = ctx.slice_z;
        let Some(seam_data) = self.seam_per_object.get(object_idx) else {
            return 0.0;
        };
        let Some(layer_perimeters) = seam_data.layers.get(layer_idx) else {
            return 0.0;
        };
        if layer_perimeters.points.is_empty() || loop_.paths.is_empty() {
            return 0.0;
        }

        let get_next_loop_point =
            |loop_: &ExtrusionLoop, mut current: ClosestPathPoint| -> ClosestPathPoint {
                current.segment_idx += 1;
                if current.segment_idx >= loop_.paths[current.path_idx].polyline.points.len() {
                    current.path_idx = next_idx_modulo(current.path_idx, loop_.paths.len());
                    current.segment_idx = 0;
                }
                current.foot_pt = loop_.paths[current.path_idx].polyline.points[current.segment_idx];
                current
            };

        // Find the closest perimeter in the seam data to this loop. Repeat the
        // search until two consecutive points of the loop resolve to the same
        // closest perimeter: with Arachne, T-junctions exist and sometimes the
        // wrong perimeter was chosen.
        let mut closest_perimeter_point_index = 0usize;
        {
            let mut closest_perimeter: Option<usize> = None;
            let mut closest_point = ClosestPathPoint {
                path_idx: 0,
                segment_idx: 0,
                foot_pt: loop_.paths[0].polyline.points[0],
            };
            let points_count: usize = loop_.paths.iter().map(|p| p.polyline.points.len()).sum();
            for _ in 0..points_count {
                let unscaled_p = unscale_point(closest_point.foot_pt);
                let query = Vec3f::new(unscaled_p.x as f32, unscaled_p.y as f32, unscaled_z as f32);
                closest_perimeter_point_index = layer_perimeters.points_tree.find_closest_point(query);
                if closest_perimeter_point_index == NPOS {
                    return 0.0;
                }
                let this_perimeter = layer_perimeters.points[closest_perimeter_point_index].perimeter;
                if closest_perimeter != Some(this_perimeter) {
                    closest_perimeter = Some(this_perimeter);
                    closest_point = get_next_loop_point(loop_, closest_point);
                } else {
                    break;
                }
            }
        }

        let perimeter_idx = layer_perimeters.points[closest_perimeter_point_index].perimeter;
        let perimeter = &layer_perimeters.perimeters[perimeter_idx];
        let (seam_position, seam_index) = if perimeter.finalized {
            (perimeter.final_seam_position, perimeter.seam_index)
        } else {
            let seam_index = if ctx.seam_position == SeamPosition::Nearest {
                let last = unscale_point(last_pos);
                pick_nearest_seam_point_index(
                    layer_perimeters,
                    perimeter.start_index,
                    Vec2f::new(last.x as f32, last.y as f32),
                )
            } else {
                perimeter.seam_index
            };
            (layer_perimeters.points[seam_index].position, seam_index)
        };

        let mut seam_point = Point::new_scale(f64::from(seam_position.x), f64::from(seam_position.y));
        let overhang = layer_perimeters.points[seam_index].unsupported_dist;

        if loop_.role() == ExtrusionRole::Perimeter {
            // Hopefully an inner perimeter.
            let perimeter_point = &layer_perimeters.points[seam_index];
            let point_perimeter = &layer_perimeters.perimeters[perimeter_point.perimeter];
            let mut projected_point = loop_.get_closest_path_and_point(seam_point, false);
            // Determine the depth of the seam point.
            let mut depth = unscale_point(seam_point - projected_point.foot_pt).norm() as f32;
            let beta_angle = (perimeter_point.local_ccw_angle / 2.0).cos();
            let index_of_prev = if seam_index == point_perimeter.start_index {
                point_perimeter.end_index - 1
            } else {
                seam_index - 1
            };
            let index_of_next = if seam_index == point_perimeter.end_index - 1 {
                point_perimeter.start_index
            } else {
                seam_index + 1
            };

            // Upstream quirk, preserved: the first test compares a *squared* 3D
            // norm against the un-squared `depth`.
            if (seam_position - perimeter_point.position).squared_norm() < depth
                && perimeter_point.local_ccw_angle < -(EPSILON as f32)
            {
                // We are on an internal perimeter whose external perimeter has its
                // seam in a concave angle. Align the internal seam into the concave
                // corner rather than onto the perpendicular projection on the
                // closest edge, which is what `split_at` would give.
                let prev = layer_perimeters.points[index_of_prev].position;
                let next = layer_perimeters.points[index_of_next].position;
                let a = Vec2f::new(
                    perimeter_point.position.x - prev.x,
                    perimeter_point.position.y - prev.y,
                )
                .normalized();
                let b = Vec2f::new(
                    perimeter_point.position.x - next.x,
                    perimeter_point.position.y - next.y,
                )
                .normalized();
                let dir_to_middle = (a + b) * 0.5;
                // There are nice geometric identities behind the depth of the new
                // seam point. Overshoot the target depth: in a concave angle that
                // snaps correctly to the corner. (Upstream's own TODO asks why such
                // a big overshoot is needed.)
                // `1.4142` is upstream's own truncated sqrt(2); using the exact
                // constant would change the result, so the literal stays.
                #[allow(clippy::approx_constant)]
                {
                    depth = 1.4142 * depth / beta_angle;
                }
                let final_pos = Vec2f::new(
                    perimeter_point.position.x + depth * dir_to_middle.x,
                    perimeter_point.position.y + depth * dir_to_middle.y,
                );
                projected_point = loop_.get_closest_path_and_point(
                    Point::new_scale(f64::from(final_pos.x), f64::from(final_pos.y)),
                    false,
                );
            } else {
                // Not a concave angle: the nearest point is a good candidate. For
                // staggering, the depth of the inner perimeter still has to be
                // recomputed, because in a convex corner the distance is larger
                // than the layer width and we want the perpendicular depth.
                #[allow(clippy::approx_constant)]
                {
                    depth = depth * beta_angle / 1.4142;
                }
            }

            seam_point = projected_point.foot_pt;

            // Lastly, for internal perimeters, do the staggering if requested.
            if ctx.staggered_inner_seams && loop_.length() > 0.0 {
                // Fix the depth: it is sometimes strongly underestimated.
                depth = loop_.paths[projected_point.path_idx].width.max(depth);

                while depth > 0.0 {
                    let mut next_point = get_next_loop_point(loop_, projected_point);
                    let a = unscale_point(projected_point.foot_pt);
                    let b = unscale_point(next_point.foot_pt);
                    let af = Vec2f::new(a.x as f32, a.y as f32);
                    let bf = Vec2f::new(b.x as f32, b.y as f32);
                    let dist = (af - bf).norm() as f32;
                    if dist > depth {
                        let final_pos = af + (bf - af) * (depth / dist);
                        next_point.foot_pt = Point::new_scale(f64::from(final_pos.x), f64::from(final_pos.y));
                    }
                    depth -= dist;
                    projected_point = next_point;
                }
                seam_point = projected_point.foot_pt;
            }
        }

        // The G-code export has 1 um resolution, so do not generate segments
        // shorter than 1.5 microns; that way no empty path segment is produced.
        if !loop_.split_at_vertex(seam_point, scaled(0.0015) as f64) {
            // The point is not in the original loop; insert it.
            loop_.split_at(seam_point, true, scaled(0.001) as f64);
        }

        overhang
    }
}

/// `to_unscaled_linesf(expolygons)`.
fn to_unscaled_linesf(src: &[crate::expolygon::ExPolygon]) -> Vec<Linef> {
    let mut out: Vec<Linef> = Vec::new();
    let mut push_contour = |poly: &Polygon| {
        let n = poly.points.len();
        if n < 2 {
            return;
        }
        let mut p1 = unscale_point(poly.points[n - 1]);
        for &pt in &poly.points {
            let p2 = unscale_point(pt);
            out.push(Linef { a: p1, b: p2 });
            p1 = p2;
        }
    };
    for ex in src {
        push_contour(&ex.contour);
        for hole in &ex.holes {
            push_contour(hole);
        }
    }
    out
}

#[cfg(test)]
pub(crate) mod tests;
