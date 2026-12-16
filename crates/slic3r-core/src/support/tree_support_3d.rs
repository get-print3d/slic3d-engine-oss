//! Port of libslic3r/Support/TreeSupport3D.{hpp,cpp} (OrcaSlicer v2.3.2):
//! the *organic* tree support generator.
//!
//! Upstream header:
//!
//! > Tree supports by Thomas Rahm, loosely based on Tree Supports by CuraEngine.
//! > Original source of Thomas Rahm's tree supports:
//! > <https://github.com/ThomasRahm/CuraEngine>
//! > Original CuraEngine copyright: Copyright (c) 2021 Ultimaker B.V.
//! > CuraEngine is released under the terms of the AGPLv3 or higher.
//!
//! # Shape of the algorithm
//!
//! 1. [`generate_overhangs`] projects each object layer against the one below to
//!    find what has to be supported.
//! 2. [`generate_initial_areas`] samples those overhangs into *tips*: one
//!    [`SupportElement`] per sample point, on the layer where the overhang is,
//!    with a tiny circular *influence area*.
//! 3. [`create_layer_pathing`] walks downwards one layer at a time. On each step
//!    [`increase_areas_one_layer`] grows every influence area by the branch's
//!    maximum move distance while subtracting the model collision / avoidance,
//!    and [`merge_influence_areas`] fuses areas that overlap into a single
//!    thicker branch.
//! 4. [`set_points_on_areas`] picks one concrete point inside every influence
//!    area (the branch centre on that layer), [`set_to_model_contact_simple`] and
//!    [`set_to_model_contact_to_model_gracious`] resolve branches that failed to
//!    reach the build plate, and [`create_nodes_from_area`] deletes the ones that
//!    could not be placed and then compacts the arena
//!    ([`remove_deleted_elements`]). (Prusa's `drop_non_gracious_areas` does not
//!    exist at this pin; the two `set_to_model_contact_*` helpers do its job.)
//! 5. [`organic_draw_branches`] turns the resulting node graph into a mesh
//!    (circles swept along the branch axes), nudges the branch axes away from the
//!    object ([`organic_smooth_branches_avoid_collisions`]), slices that mesh at
//!    the support layer heights and hands the resulting polygons to the interface
//!    and support layer storage.
//!
//! # Ownership model
//!
//! Upstream's `SupportElements` is a `std::deque<SupportElement>` and
//! `SupportElement::parents` holds `int32_t` indices into the *layer above*'s
//! deque. That is already an index arena, so it ports over directly: here
//! [`SupportElements`] is a `Vec<SupportElement>` and `parents` a `Vec<i32>`.
//! `move_bounds[layer_idx]` owns the elements of that layer;
//! `move_bounds[layer_idx][i].parents[k]` indexes `move_bounds[layer_idx + 1]`.
//! Elements are only appended within a layer while that layer is being built, and
//! [`remove_deleted_elements`] is the single place that compacts a layer and
//! rewrites the child layer's parent indices.
//!
//! The support *layer* outputs use the arena documented in
//! [`crate::support`]: `SupportGeneratorLayerStorage` + `SupportGeneratorLayerId`.
//!
//! # Parallelism
//!
//! Upstream runs `increase_areas_one_layer`, `generate_initial_areas` and the
//! branch drawing under `tbb::parallel_for`, sharing a `const TreeModelVolumes&`
//! whose caches are guarded by internal mutexes.
//! [`crate::support::tree_model_volumes::TreeModelVolumes`] takes `&mut self` on
//! its getters instead (the caches are plain maps), so those loops run
//! sequentially here. Every one of them is order-independent — each
//! element / layer is computed from read-only inputs into its own output slot — so
//! the result is identical, only slower. The loops that do *not* touch
//! `TreeModelVolumes` keep `rayon`, collecting into a pre-sized `Vec`.
//!
//! # Not ported
//!
//! * All `TREESUPPORT_DEBUG_SVG` / `SVG::export_expolygons` / `its_write_obj`
//!   output, and the `TREE_SUPPORT_SHOW_ERRORS_WIN32` `MessageBoxA` calls
//!   (`check_self_intersections`, `tree_supports_show_error`) — debugging aids.
//! * `group_meshes()` and the multi-object `generate_support_areas(Print&, ...)`
//!   driver: upstream's `#if 0` already restricts a group to a single object, and
//!   this port's entry point is per-object.
//! * The `TREE_SUPPORT_ORGANIC_NUDGE_NEW == 0` OpenVDB branch of
//!   `organic_smooth_branches_avoid_collisions` (upstream: "works but it is
//!   extremely slow for complex meshes").
//! * The progress-bar (`SLIC3R_TREESUPPORTS_PROGRESS`) and `throw_on_cancel`
//!   plumbing.

use std::collections::HashSet;

use crate::bounding_box::BoundingBox;
use crate::clipper_utils::{
    clip_clipper_polygons_with_subject_bbox, diff, diff_clipped, diff_ex, expand, intersection,
    intersection_clipped, intersection_ex, offset as cl_offset, offset2_ex, offset_ex, offset_jt,
    offset_polylines, polygons_simplify, union_, union_ex, union_two, ApplySafetyOffset, DEFAULT_JOIN_TYPE,
    DEFAULT_MITER_LIMIT,
};
use crate::edge_grid::Grid as EdgeGridGrid;
use crate::expolygon::{to_polygons, to_polygons_expolygons};
use crate::fill::fill_base::{new_from_type, FillParams};
use crate::flow::{Flow, FlowRole};
use crate::layer::SupportLayer;
use crate::libslic3r::{scale_, scaled, sqr, unscale, CoordF, CoordT, EPSILON};
use crate::multipoint::{length as points_length, MultiPoint};
use crate::mutable_polygon::smooth_outward_polygons;
use crate::point::{perp, Point, Vec2d, Vec3d, Vec3f};
use crate::polygon::{
    area_polygons, contains_polygons, get_extents_polygons, make_circle_num_segments, remove_small,
    to_lines_polygons, to_polylines, total_length, Polygon, Polygons,
};
use crate::polyline::{Polyline, Polylines};
use crate::print_config::PrintConfig;
use crate::print_region::nozzle_diameter_at;
use crate::slicing::SlicingParameters;
use crate::surface::{Surface, SurfaceType};
use crate::triangle_mesh_slicer::{slice_mesh, MeshSlicingParams, SlicingMode};

use super::support_common::{
    generate_interface_layers, generate_raft_base, generate_support_layers, generate_support_toolpaths,
    remove_bridges_from_contacts, BridgeRemovalRegion, SupportLayerSpec,
};
use super::support_layer::{
    SupportGeneratorLayerId, SupportGeneratorLayerStorage, SupportGeneratorLayerType,
};
use super::support_material::SupportObjectView;
use super::support_parameters::SupportParameters;
use super::tree_model_volumes::{AvoidanceType, TreeModelVolumes, TreeModelVolumesInput};
use super::tree_support_common::{
    layer_allocate, layer_idx_ceil, layer_idx_floor, layer_z, round_up_divide, tiny_area_threshold,
    InterfacePlacer, LayerIndex, LineStatus, TreeSupportMeshGroupSettings, TreeSupportSettings,
    POLYGONS_STRICTLY_SIMPLE, SUPPORT_TREE_CIRCLE_RESOLUTION,
};

use slic3r_admesh::{FaceProperty, IndexedTriangleSet, Vertex};
use slic3r_clipper::{EndType, JoinType};

/// `using LineInformation = std::vector<std::pair<Point, LineStatus>>;`
pub type LineInformation = Vec<(Point, LineStatus)>;
/// `using LineInformations = std::vector<LineInformation>;`
pub type LineInformations = Vec<LineInformation>;

/// `SCALED_EPSILON`.
#[inline]
fn scaled_epsilon() -> f64 {
    crate::libslic3r::scaled_epsilon()
}

// ---------------------------------------------------------------------------
// validate_range
// ---------------------------------------------------------------------------

/// `validate_range(const Point&)`.
///
/// Upstream throws `ClipperLib::clipperException("Coordinate outside allowed
/// range")` when a coordinate leaves the range Clipper's 64 bit intermediate
/// arithmetic can handle. Nothing catches it, so it is purely an internal
/// consistency check; per AGENTS.md rule 6 it becomes a `debug_assert!`.
#[inline]
pub fn validate_range(pt: Point) {
    const HI: CoordT = 65536 * 16384;
    debug_assert!(pt.x <= HI && pt.y <= HI && -pt.x <= HI && -pt.y <= HI);
}

#[inline]
fn validate_range_points(points: &[Point]) {
    if cfg!(debug_assertions) {
        for p in points {
            validate_range(*p);
        }
    }
}

#[inline]
fn validate_range_polylines(polylines: &[Polyline]) {
    if cfg!(debug_assertions) {
        for pl in polylines {
            validate_range_points(&pl.points);
        }
    }
}

#[inline]
fn validate_range_lines(lines: &LineInformations) {
    if cfg!(debug_assertions) {
        for l in lines {
            for p in l {
                validate_range(p.0);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// AreaIncreaseSettings
// ---------------------------------------------------------------------------

/// `struct AreaIncreaseSettings`.
///
/// The knobs [`increase_single_area`] uses for one attempt at growing an
/// influence area. [`increase_areas_one_layer`] tries a fixed ordered list of
/// these per element and keeps the first that succeeds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AreaIncreaseSettings {
    pub increase_speed: CoordT,
    pub ty: AvoidanceType,
    pub increase_radius: bool,
    pub no_error: bool,
    pub use_min_distance: bool,
    pub move_: bool,
}

impl Default for AreaIncreaseSettings {
    /// `AreaIncreaseSettings(AvoidanceType::Fast, 0, false, false, false, false)`.
    fn default() -> Self {
        AreaIncreaseSettings {
            increase_speed: 0,
            ty: AvoidanceType::Fast,
            increase_radius: false,
            no_error: false,
            use_min_distance: false,
            move_: false,
        }
    }
}

impl AreaIncreaseSettings {
    pub fn new(
        ty: AvoidanceType,
        increase_speed: CoordT,
        increase_radius: bool,
        no_error: bool,
        use_min_distance: bool,
        move_: bool,
    ) -> Self {
        AreaIncreaseSettings {
            increase_speed,
            ty,
            increase_radius,
            no_error,
            use_min_distance,
            move_,
        }
    }
}

// ---------------------------------------------------------------------------
// SupportElementState
// ---------------------------------------------------------------------------

/// The `std::numeric_limits<coord_t>::max()` sentinel `result_on_layer` is reset to.
#[inline]
fn result_on_layer_unset() -> Point {
    Point::new(CoordT::MAX, CoordT::MAX)
}

/// `struct SupportElementState : public SupportElementStateBits`.
///
/// The bitfields of `SupportElementStateBits` are plain `bool`s here; upstream
/// packs them only to shrink `SupportElementMerging`.
#[derive(Debug, Clone, PartialEq)]
pub struct SupportElementState {
    // --- SupportElementStateBits ---
    /// The element tries to reach the build plate.
    pub to_buildplate: bool,
    /// Will the branch be able to rest completely on a flat surface, be it build
    /// plate or model?
    pub to_model_gracious: bool,
    /// Whether `min_xy_distance` can be used to get avoidance or similar. Only
    /// true if `support_xy_overrides_z = Z overrides X/Y`.
    pub use_min_xy_dist: bool,
    /// True if this element or any parent (element above) supports a support roof.
    pub supports_roof: bool,
    /// An influence area is considered safe when it can use the holefree
    /// avoidance, i.e. it will not encounter holes on its way downward.
    pub can_use_safe_radius: bool,
    /// Skip the ovalisation to parent and children when generating the final
    /// circles.
    pub skip_ovalisation: bool,
    /// `TREE_SUPPORTS_TRACK_LOST`: likely a lost branch, debugging information.
    pub lost: bool,
    pub verylost: bool,
    /// Not valid any more, to be deleted.
    pub deleted: bool,
    /// General purpose flag marking a visited element.
    pub marked: bool,

    // --- SupportElementState ---
    pub ty: i32,
    pub radius: CoordF,
    pub print_z: f32,
    /// The layer this support element wants to reach.
    pub target_height: LayerIndex,
    /// The position this support element wants to support on `target_height`.
    pub target_position: Point,
    /// The next position this element wants to reach. A suggestion regarding the
    /// direction inside the influence area, not a hard target.
    pub next_position: Point,
    /// The next height this support element wants to reach.
    pub layer_idx: LayerIndex,
    /// The effective distance to the top of this element regarding radius
    /// increases and collision calculations.
    pub effective_radius_height: u32,
    /// The number of layers this element is below the topmost layer of its branch.
    pub distance_to_top: u32,
    /// The resulting centre point around which a circle will be drawn later. Set
    /// by [`set_points_on_areas`].
    pub result_on_layer: Point,
    /// The extra radius gained from merging branches that could have reached the
    /// build plate with ones that can not.
    pub increased_to_model_radius: CoordT,
    /// How many times the elephant foot was increased. Fractional for merge
    /// reasons.
    pub elephant_foot_increases: f64,
    /// The element tries not to move until this `distance_to_top` is reached; set
    /// to 0 once the element had to move.
    pub dont_move_until: u32,
    /// Settings used to increase the influence area to its current state.
    pub last_area_increase: AreaIncreaseSettings,
    /// Number of roof layers that were not yet added because the branch had to
    /// move.
    pub missing_roof_layers: u32,
}

impl Default for SupportElementState {
    fn default() -> Self {
        SupportElementState {
            to_buildplate: false,
            to_model_gracious: false,
            use_min_xy_dist: false,
            supports_roof: false,
            can_use_safe_radius: false,
            skip_ovalisation: false,
            lost: false,
            verylost: false,
            deleted: false,
            marked: false,
            ty: 0,
            radius: 0.,
            print_z: 0.,
            target_height: 0,
            target_position: Point::new(0, 0),
            next_position: Point::new(0, 0),
            layer_idx: 0,
            effective_radius_height: 0,
            distance_to_top: 0,
            result_on_layer: result_on_layer_unset(),
            increased_to_model_radius: 0,
            elephant_foot_increases: 0.,
            dont_move_until: 0,
            last_area_increase: AreaIncreaseSettings::default(),
            missing_roof_layers: 0,
        }
    }
}

impl SupportElementState {
    #[inline]
    pub fn result_on_layer_is_set(&self) -> bool {
        self.result_on_layer != result_on_layer_unset()
    }

    #[inline]
    pub fn result_on_layer_reset(&mut self) {
        self.result_on_layer = result_on_layer_unset();
    }

    /// `SupportElementState::propagate_down(const SupportElementState&)`.
    ///
    /// Called by [`increase_single_area`] and [`increase_areas_one_layer`].
    #[must_use]
    pub fn propagate_down(src: &SupportElementState) -> SupportElementState {
        let mut dst = src.clone();
        dst.distance_to_top += 1;
        dst.layer_idx -= 1;
        // Set to invalid as we are a new node on a new layer.
        dst.result_on_layer_reset();
        dst.skip_ovalisation = false;
        dst
    }

    #[inline]
    pub fn locked(&self) -> bool {
        self.distance_to_top < self.dont_move_until
    }
}

/// `getEffectiveDTT(settings, elem)`: the distance to top regarding the *real*
/// radius this part will have, which differs from `distance_to_top` (that one is
/// used to find the topmost layer of the branch).
#[inline]
pub fn get_effective_dtt(settings: &TreeSupportSettings, elem: &SupportElementState) -> usize {
    if (elem.effective_radius_height as usize) < settings.increase_radius_until_layer {
        if (elem.distance_to_top as usize) < settings.increase_radius_until_layer {
            elem.distance_to_top as usize
        } else {
            settings.increase_radius_until_layer
        }
    } else {
        elem.effective_radius_height as usize
    }
}

/// `support_element_radius(settings, elem)`: the radius this element will have.
#[inline]
pub fn support_element_radius(settings: &TreeSupportSettings, elem: &SupportElementState) -> CoordT {
    settings.get_radius(get_effective_dtt(settings, elem), elem.elephant_foot_increases)
}

/// `support_element_collision_radius(settings, elem)`.
///
/// Can be smaller than the actual radius, as the branch drawing cuts off areas
/// that may collide with the model.
#[inline]
pub fn support_element_collision_radius(
    settings: &TreeSupportSettings,
    elem: &SupportElementState,
) -> CoordT {
    settings.get_radius(
        elem.effective_radius_height as usize,
        elem.elephant_foot_increases,
    )
}

// ---------------------------------------------------------------------------
// SupportElement
// ---------------------------------------------------------------------------

/// `struct SupportElement`.
#[derive(Debug, Clone, PartialEq)]
pub struct SupportElement {
    pub state: SupportElementState,
    /// Indices into `move_bounds[state.layer_idx + 1]`: all elements on the layer
    /// above that are supported by this element.
    pub parents: Vec<i32>,
    /// The resulting influence area. Only set in the results of
    /// [`create_layer_pathing`]; emptied by [`organic_draw_branches`].
    pub influence_area: Polygons,
}

impl SupportElement {
    /// `SupportElement(state, std::move(influence_area))`.
    pub fn new(state: SupportElementState, influence_area: Polygons) -> Self {
        SupportElement {
            state,
            parents: Vec::new(),
            influence_area,
        }
    }

    /// `SupportElement(state, std::move(parents), std::move(influence_area))`.
    pub fn with_parents(state: SupportElementState, parents: Vec<i32>, influence_area: Polygons) -> Self {
        SupportElement {
            state,
            parents,
            influence_area,
        }
    }
}

/// `using SupportElements = std::deque<SupportElement>;`
pub type SupportElements = Vec<SupportElement>;

// ---------------------------------------------------------------------------
// Line helpers
// ---------------------------------------------------------------------------

/// `get_avoidance_status(p, radius, layer_idx, volumes, config)`.
pub fn get_avoidance_status(
    p: Point,
    radius: CoordT,
    layer_idx: LayerIndex,
    volumes: &mut TreeModelVolumes,
    config: &TreeSupportSettings,
) -> LineStatus {
    let min_xy_dist = config.xy_distance > config.xy_min_distance;
    if !contains_polygons(
        &volumes.get_avoidance(radius, layer_idx, AvoidanceType::FastSafe, false, min_xy_dist),
        p,
        true,
    ) {
        LineStatus::ToBpSafe
    } else if !contains_polygons(
        &volumes.get_avoidance(radius, layer_idx, AvoidanceType::Fast, false, min_xy_dist),
        p,
        true,
    ) {
        LineStatus::ToBp
    } else if config.support_rests_on_model
        && !contains_polygons(
            &volumes.get_avoidance(radius, layer_idx, AvoidanceType::FastSafe, true, min_xy_dist),
            p,
            true,
        )
    {
        LineStatus::ToModelGraciousSafe
    } else if config.support_rests_on_model
        && !contains_polygons(
            &volumes.get_avoidance(radius, layer_idx, AvoidanceType::Fast, true, min_xy_dist),
            p,
            true,
        )
    {
        LineStatus::ToModelGracious
    } else if config.support_rests_on_model
        && !contains_polygons(volumes.get_collision(radius, layer_idx, min_xy_dist), p, true)
    {
        LineStatus::ToModel
    } else {
        LineStatus::Invalid
    }
}

/// `convert_lines_to_internal(volumes, config, polylines, layer_idx)`.
///
/// Converts polylines into the internal per-point avoidance-status format,
/// dropping points that are valid nowhere and splitting the line there. Upstream
/// spells the `if / else if` chain out a second time; it is exactly
/// [`get_avoidance_status`] with `radius = config.getRadius(0)`.
pub fn convert_lines_to_internal(
    volumes: &mut TreeModelVolumes,
    config: &TreeSupportSettings,
    polylines: &Polylines,
    layer_idx: LayerIndex,
) -> LineInformations {
    let radius = config.get_radius(0, 0.);
    let mut result: LineInformations = Vec::new();
    // Also checks if the position is valid; if it is NOT, it deletes that point.
    for line in polylines {
        let mut res_line: LineInformation = Vec::new();
        for p in &line.points {
            let p = *p;
            match get_avoidance_status(p, radius, layer_idx, volumes, config) {
                LineStatus::Invalid => {
                    if !res_line.is_empty() {
                        result.push(std::mem::take(&mut res_line));
                    }
                }
                status => res_line.push((p, status)),
            }
        }
        if !res_line.is_empty() {
            result.push(res_line);
        }
    }

    validate_range_lines(&result);
    result
}

/// `evaluate_point_for_next_layer_function(volumes, config, current_layer, p)`.
///
/// Whether a point stays valid one layer below. Required for the [`split_lines`]
/// calls in [`generate_initial_areas`].
pub fn evaluate_point_for_next_layer_function(
    volumes: &mut TreeModelVolumes,
    config: &TreeSupportSettings,
    current_layer: usize,
    p: &(Point, LineStatus),
) -> bool {
    let min_xy_dist = config.xy_distance > config.xy_min_distance;
    let radius = config.get_radius(0, 0.);
    let below = current_layer as LayerIndex - 1;
    let ty = if p.1 == LineStatus::ToBpSafe {
        AvoidanceType::FastSafe
    } else {
        AvoidanceType::Fast
    };
    if !contains_polygons(
        &volumes.get_avoidance(radius, below, ty, false, min_xy_dist),
        p.0,
        true,
    ) {
        return true;
    }
    if config.support_rests_on_model && p.1 != LineStatus::ToBp && p.1 != LineStatus::ToBpSafe {
        let area = if p.1 == LineStatus::ToModelGracious || p.1 == LineStatus::ToModelGraciousSafe {
            let ty = if p.1 == LineStatus::ToModelGraciousSafe {
                AvoidanceType::FastSafe
            } else {
                AvoidanceType::Fast
            };
            volumes.get_avoidance(radius, below, ty, true, min_xy_dist)
        } else {
            volumes.get_collision(radius, below, min_xy_dist).clone()
        };
        return !contains_polygons(&area, p.0, true);
    }
    false
}

/// `split_lines(lines, evaluatePoint)`.
///
/// Splits the lines into the points that stay valid (first slot) and those that
/// do not (second slot). Assumes all points are valid on the current layer.
pub fn split_lines<F>(lines: &LineInformations, mut evaluate_point: F) -> (LineInformations, LineInformations)
where
    F: FnMut(&(Point, LineStatus)) -> bool,
{
    let mut keep: LineInformations = Vec::new();
    let mut set_free: LineInformations = Vec::new();
    for line in lines {
        let mut current_keep = true;
        let mut resulting_line: LineInformation = Vec::new();
        for me in line {
            if evaluate_point(me) != current_keep {
                if !resulting_line.is_empty() {
                    if current_keep {
                        keep.push(std::mem::take(&mut resulting_line));
                    } else {
                        set_free.push(std::mem::take(&mut resulting_line));
                    }
                }
                current_keep = !current_keep;
            }
            resulting_line.push(*me);
        }
        if !resulting_line.is_empty() {
            if current_keep {
                keep.push(resulting_line);
            } else {
                set_free.push(resulting_line);
            }
        }
    }
    validate_range_lines(&keep);
    validate_range_lines(&set_free);
    (keep, set_free)
}

/// `polyline_sample_next_point_at_distance(polyline, start_pt, start_idx, dist)`.
///
/// Ported from Cura's `PolygonUtils::getNextPointWithDistance()`: sample the next
/// point at distance `dist` from `start_pt` on the polyline segment
/// `(start_idx, start_idx + 1)`. Returns the sample and the start index of its
/// segment, if such a sample exists.
pub fn polyline_sample_next_point_at_distance(
    polyline: &[Point],
    start_pt: Point,
    start_idx: usize,
    dist: f64,
) -> Option<(Point, usize)> {
    let dist2 = sqr(dist);
    let dist2i = dist2 as i64;
    let eps = scale_(0.01);

    for i in (start_idx + 1)..polyline.len() {
        let p1 = polyline[i];
        if (p1 - start_pt).squared_norm() >= dist2i {
            // The end point is outside the circle with centre `start_pt` and radius `dist`.
            let p0 = polyline[i - 1];
            let v: Vec2d = (p1 - p0).to_vec2d();
            let l2v = v.squared_norm();
            if l2v < sqr(eps) {
                // Very short segment.
                let c = (p0 + p1) / 2;
                if ((start_pt - c).to_vec2d().norm() - dist).abs() < eps {
                    return Some((c, i - 1));
                } else {
                    continue;
                }
            }
            let p0f: Vec2d = (start_pt - p0).to_vec2d();
            // Foot point of `start_pt` on v.
            let foot_pt = v * (p0f.dot(v) / l2v);
            // Vector from the foot point of `start_pt` to `start_pt`.
            let xf = p0f - foot_pt;
            // Squared distance of `start_pt` from the ray (p0, p1).
            let l2_from_line = xf.squared_norm();
            // Squared distance of an intersection point of a circle with centre at the foot point.
            let mut l2_intersection = dist2 - l2_from_line;
            if l2_intersection > -scaled_epsilon() {
                // The ray (p0, p1) touches or intersects a circle centred at `start_pt` with radius `dist`.
                l2_intersection = l2_intersection.max(0.);
                if (v - foot_pt).squared_norm() >= l2_intersection {
                    // The intersection of the circle with the segment (p0, p1) is
                    // on the right side (close to p1) of the foot point.
                    let d = foot_pt + v * (l2_intersection / l2v).sqrt();
                    let p = p0 + Point::new(d.x as CoordT, d.y as CoordT);
                    validate_range(p);
                    return Some((p, i - 1));
                }
            }
        }
    }
    None
}

/// `ensure_maximum_distance_polyline(input, distance, min_points)`.
///
/// Ensures that every line segment is about `distance` in length. The resulting
/// lines may differ from the original but all points lie on the original.
pub fn ensure_maximum_distance_polyline(input: &Polylines, distance: f64, min_points: usize) -> Polylines {
    let mut result: Polylines = Vec::new();
    for part in input {
        let mut part = part.clone();
        if part.points.is_empty() {
            continue;
        }

        let len = points_length(&part.points);
        let mut line = Polyline::new();
        let mut current_distance = distance.max(scale_(0.1));
        if len < 2. * distance && min_points <= 1 {
            // Insert the opposite point of the first one.
            // Upstream FIXME: pretty expensive.
            let mut pl = part.clone();
            pl.clip_end(len / 2.);
            if let Some(p) = pl.points.last() {
                line.points.push(*p);
            }
        } else {
            let mut optimal_end_index = part.points.len() - 1;

            if part.points.first() == part.points.last() {
                let mut optimal_start_index = 0usize;
                // If the polyline was a polygon, there is a high chance it was an
                // overhang. Overhangs that are < 60 degrees tend to be very thin
                // areas, so get the beginning and end of them and ensure that they
                // are supported. The first point of the line will always be
                // supported, so rotate the order of points in this polyline so that
                // one of the two corresponding points that are furthest from each
                // other is at the beginning. The other is added manually
                // (`optimal_end_index`).
                let mut max_dist2_between_vertecies = 0f64;
                for idx in 0..part.points.len() - 1 {
                    for inner_idx in 0..part.points.len() - 1 {
                        let d2 = (part.points[idx] - part.points[inner_idx])
                            .to_vec2d()
                            .squared_norm();
                        if d2 > max_dist2_between_vertecies {
                            optimal_start_index = idx;
                            optimal_end_index = inner_idx;
                            max_dist2_between_vertecies = d2;
                        }
                    }
                }
                // `std::rotate(part.begin(), part.begin() + optimal_start_index, part.end() - 1)`
                // rotates all but the last element.
                let n = part.points.len();
                part.points[..n - 1].rotate_left(optimal_start_index);
                // Restore the property that this polyline ends where it started.
                part.points[n - 1] = part.points[0];
                optimal_end_index = (n + optimal_end_index - optimal_start_index - 1) % (n - 1);
            }

            while line.points.len() < min_points && current_distance >= scale_(0.1) {
                line.points.clear();
                let mut current_point = part.points[0];
                line.points.push(part.points[0]);
                if min_points > 1
                    || (part.points[0] - part.points[optimal_end_index])
                        .to_vec2d()
                        .norm()
                        > current_distance
                {
                    line.points.push(part.points[optimal_end_index]);
                }
                let mut current_index = 0usize;
                let mut next_distance = current_distance;
                // Get points so that at least `min_points` are added and they are
                // each `current_distance` away from each other. If that is
                // impossible, decrease `current_distance` a bit. The input are
                // lines, which means the line from the last to the first vertex
                // does not have to exist, so exclude all points on it.
                while let Some(next_point) = polyline_sample_next_point_at_distance(
                    &part.points,
                    current_point,
                    current_index,
                    next_distance,
                ) {
                    // Not every point that is `distance` away is valid, as it may be
                    // much closer to another point. This is especially the case when
                    // the overhang is very thin.
                    let mut min_distance_to_existing_point = f64::MAX;
                    for p in &line.points {
                        min_distance_to_existing_point =
                            min_distance_to_existing_point.min((*p - next_point.0).to_vec2d().norm());
                    }
                    if min_distance_to_existing_point >= current_distance {
                        // A viable point was found. Add to the possible result.
                        line.points.push(next_point.0);
                        current_point = next_point.0;
                        current_index = next_point.1;
                        next_distance = current_distance;
                    } else {
                        if current_point == next_point.0 {
                            // In case a fixpoint is encountered, better aggressively
                            // overcompensate so the code does not become stuck here.
                            if next_distance > 2. * current_distance {
                                // This case should never happen, but better safe than sorry.
                                break;
                            }
                            next_distance += current_distance;
                            continue;
                        }
                        // If the point was too close, the next possible viable point
                        // is at least `distance - min_distance_to_existing_point`
                        // away from the one that was just checked.
                        next_distance = (current_distance - min_distance_to_existing_point).max(scale_(0.1));
                        current_point = next_point.0;
                        current_index = next_point.1;
                    }
                }
                current_distance *= 0.9;
            }
        }
        result.push(line);
    }
    validate_range_polylines(&result);
    result
}

/// The filler angle [`generate_support_infill_lines`] uses.
///
/// # Upstream quirk preserved
///
/// ```text
/// filler->angle = roof ?
///     (support_params.interface_angle + (layer_idx & 1) ? float(-M_PI/4.) : float(+M_PI/4.)) :
///     support_params.base_angle;
/// ```
///
/// C++ precedence binds the whole sum as the *condition* of the ternary, so the
/// interface angle is never added to the result: the filler angle is `-PI/4`
/// whenever `interface_angle + (layer_idx & 1) != 0` and `+PI/4` otherwise.
/// Reproduced verbatim and pinned by
/// `interface_filler_angle_reproduces_the_precedence_bug`.
#[inline]
fn interface_filler_angle(support_params: &SupportParameters, roof: bool, layer_idx: LayerIndex) -> f32 {
    if roof {
        if support_params.interface_angle + ((layer_idx & 1) as f32) != 0. {
            -std::f32::consts::FRAC_PI_4
        } else {
            std::f32::consts::FRAC_PI_4
        }
    } else {
        support_params.base_angle
    }
}

/// `generate_support_infill_lines(polygon, support_params, roof, layer_idx, support_infill_distance)`.
///
/// The (infill) lines that would result from filling `polygon`; used to sample
/// tip positions and to test whether an area can be filled at all, not to emit
/// toolpaths.
pub fn generate_support_infill_lines(
    polygon: &Polygons,
    support_params: &SupportParameters,
    roof: bool,
    layer_idx: LayerIndex,
    support_infill_distance: CoordT,
) -> Polylines {
    let flow: &Flow = if roof {
        &support_params.support_material_interface_flow
    } else {
        &support_params.support_material_flow
    };
    let pattern = if roof {
        support_params.interface_fill_pattern
    } else {
        support_params.base_fill_pattern
    };
    let mut filler = match new_from_type(pattern) {
        Some(f) => f,
        None => return Polylines::new(),
    };

    filler.base_mut().layer_id = layer_idx.max(0) as usize;
    filler.base_mut().spacing = flow.spacing() as f64;
    filler.base_mut().angle = interface_filler_angle(support_params, roof, layer_idx);

    let spacing_scaled = scale_(filler.base().spacing) as f32;
    let fill_params = FillParams {
        density: if roof {
            support_params.interface_density as f32
        } else {
            spacing_scaled / (spacing_scaled + support_infill_distance as f32)
        },
        dont_adjust: true,
        pattern,
        ..Default::default()
    };

    let mut out: Polylines = Vec::new();
    for expoly in union_ex(polygon) {
        // The surface type does not matter.
        let surface = Surface::with_expolygon(SurfaceType::Internal, expoly);
        // Upstream catches `InfillFailedException` and emits nothing; the Rust
        // fillers do not throw, a failure surfaces as an empty polyline set.
        let pl = filler.fill_surface(&surface, &fill_params);
        out.extend(pl);
    }
    validate_range_polylines(&out);
    out
}

/// `safe_union(first, second)`.
///
/// Unions two `Polygons`, ensuring that a non-empty input produces a non-empty
/// output.
///
/// # Upstream quirk preserved
///
/// `union_` can slowly *destroy* polygons with a very thin area because of
/// rounding, and influence areas (which represent centre points) are routinely
/// that thin. When the union comes back empty from a non-empty input, upstream
/// falls back to offsetting the input as *polylines* by 2 um. Pinned by
/// `safe_union_recovers_an_area_destroying_union`.
pub fn safe_union(first: &Polygons, second: &Polygons) -> Polygons {
    let mut result = Polygons::new();
    if !first.is_empty() || !second.is_empty() {
        result = union_two(first, second);
        if result.is_empty() {
            // Just take the few lines we have and offset them a tiny bit. Needs to
            // be an offset of polylines, as offset may already have problems with
            // the area.
            let a = offset_polylines(
                &to_polylines(first),
                scale_(0.002) as f32,
                JoinType::Miter,
                1.2,
                EndType::OpenButt,
            );
            let b = offset_polylines(
                &to_polylines(second),
                scale_(0.002) as f32,
                JoinType::Miter,
                1.2,
                EndType::OpenButt,
            );
            result = union_two(&a, &b);
        }
    }
    result
}

/// `safe_union(first)`: the single-argument overload.
#[inline]
pub fn safe_union_one(first: &Polygons) -> Polygons {
    safe_union(first, &Polygons::new())
}

/// `safe_offset_inc(me, distance, collision, safe_step_size, last_step_offset_without_check, min_amount_offset)`.
///
/// Offsets (increases the area of) a `Polygons` in multiple steps so that it can
/// not "lag through" a given obstacle. `distance` is expected to be >= 0.
pub fn safe_offset_inc(
    me: &Polygons,
    distance: CoordT,
    collision: &Polygons,
    safe_step_size: CoordT,
    last_step_offset_without_check: CoordT,
    min_amount_offset: usize,
) -> Polygons {
    let mut do_final_difference = last_step_offset_without_check == 0;
    // Ensure sane input.
    let mut ret = safe_union_one(me);

    // Trim the collision polygons with the region of interest for diff() efficiency.
    // Upstream computes this lazily behind a lambda; the inputs (`ret` before any
    // offsetting, `distance`) do not change, so hoisting it is equivalent.
    let collision_trimmed: Polygons = if collision.is_empty() {
        Polygons::new()
    } else {
        let bbox = get_extents_polygons(&ret).inflated((distance.max(0) as f64) + scaled_epsilon());
        clip_clipper_polygons_with_subject_bbox(collision, &bbox)
    };

    if distance == 0 {
        return if do_final_difference {
            diff(&ret, &collision_trimmed, ApplySafetyOffset::No)
        } else {
            union_(&ret)
        };
    }
    if safe_step_size < 0 || last_step_offset_without_check < 0 {
        // Upstream: "Negative offset distance... How did you manage this ?"
        return if do_final_difference {
            diff(&ret, &collision_trimmed, ApplySafetyOffset::No)
        } else {
            union_(&ret)
        };
    }

    let mut step_size = safe_step_size;
    let mut steps: i64 = if distance > last_step_offset_without_check {
        (distance - last_step_offset_without_check) / step_size
    } else {
        0
    };
    if distance - steps * step_size > last_step_offset_without_check {
        if (steps + 1) * step_size <= distance {
            // This is the case when last_step_offset_without_check >= safe_step_size.
            steps += 1;
        } else {
            do_final_difference = true;
        }
    }
    // Upstream note: "yes one can add a bool as the standard specifies that a
    // result from compare operators has to be 0 or 1".
    let extra = i64::from(distance < last_step_offset_without_check || (distance % step_size) != 0);
    if steps + extra < min_amount_offset as i64 && min_amount_offset > 1 {
        // Reduce the step size to ensure it is offset the required number of times.
        step_size = distance / min_amount_offset as CoordT;
        if step_size >= safe_step_size {
            // Effectively reduce last_step_offset_without_check.
            step_size = safe_step_size;
            steps = min_amount_offset as i64;
        } else {
            steps = distance / step_size;
        }
    }
    // Offset in steps.
    for i in 0..steps {
        let grown = offset_jt(&ret, step_size as f32, JoinType::Round, scale_(0.01));
        ret = diff(&grown, &collision_trimmed, ApplySafetyOffset::No);
        // Ensure that if many offsets are done the performance does not suffer
        // extremely from the new vertices of jtRound.
        if i % 10 == 7 {
            ret = polygons_simplify(&ret, scale_(0.015), POLYGONS_STRICTLY_SIMPLE);
        }
    }
    // Offset the remainder.
    let last_offset = (distance - steps * step_size) as f32;
    if last_offset > scaled_epsilon() as f32 {
        ret = offset_jt(&ret, last_offset, JoinType::Round, scale_(0.01));
    }
    ret = polygons_simplify(&ret, scale_(0.015), POLYGONS_STRICTLY_SIMPLE);

    if do_final_difference {
        ret = diff(&ret, &collision_trimmed, ApplySafetyOffset::No);
    }
    union_(&ret)
}

// ---------------------------------------------------------------------------
// generate_overhangs
// ---------------------------------------------------------------------------

/// `g_config_tree_support_collision_resolution` (`libslic3r.h`), in mm.
///
/// Distinct from `SUPPORT_TREE_COLLISION_RESOLUTION` in
/// [`crate::support::tree_model_volumes`], which is 0.5 mm. Declared here rather
/// than in `libslic3r.rs` because that file is outside this module's scope.
pub const G_CONFIG_TREE_SUPPORT_COLLISION_RESOLUTION: f64 = 0.2;

/// `generate_overhangs(settings, print_object, throw_on_cancel)`.
///
/// The areas of every layer that have to be supported, indexed by
/// `layer_idx + num_raft_layers`. Also fills in `Layer::lslices_extrudable` for
/// every object layer, which upstream computes in the same pass.
///
/// Upstream's `#if 0` block that would seed `out[num_raft_layers]` from the first
/// object layer when a raft is present is not ported (it is disabled upstream).
pub fn generate_overhangs(
    settings: &TreeSupportSettings,
    object: &mut SupportObjectView<'_>,
) -> Vec<Polygons> {
    let num_raft_layers = settings.raft_layers.len();
    let num_object_layers = object.layers.len();
    let num_layers = num_object_layers + num_raft_layers;
    let mut out: Vec<Polygons> = vec![Polygons::new(); num_layers];

    let print_config = object.print_config;
    let config = object.object_config;
    let support_auto = config.enable_support() && config.support_type().is_auto();
    let support_enforce_layers = config.enforce_support_layers();
    let enforcers_layers = object.enforcers_layers.clone();
    let blockers_layers = object.blockers_layers.clone();
    let support_threshold = config.support_threshold_angle();
    let support_threshold_auto = support_threshold == 0;
    // `+1` makes the threshold inclusive.
    let tan_threshold = if support_threshold_auto {
        0.
    } else {
        (std::f64::consts::PI * f64::from(support_threshold + 1) / 180.).tan()
    };
    // Upstream FIXME, preserved: this is a fudge constant!
    let enforcer_overhang_offset = scale_(config.tree_support_tip_diameter());
    let radius_sample_resolution = G_CONFIG_TREE_SUPPORT_COLLISION_RESOLUTION;

    // Calculate the extrudable expolygons of each layer.
    let extrusion_width = config.line_width().value;
    let extrusion_width_scaled = scale_(extrusion_width) as f32;
    for layer in object.layers.iter_mut() {
        // Filter out areas whose diameter is smaller than `extrusion_width`, but
        // do not lose any details.
        let opened = offset2_ex(
            &layer.lslices,
            -extrusion_width_scaled / 2.,
            extrusion_width_scaled,
            DEFAULT_JOIN_TYPE,
            DEFAULT_MITER_LIMIT,
        );
        layer.lslices_extrudable = intersection_ex(&layer.lslices, &opened, ApplySafetyOffset::No);
    }

    let num_overhang_layers = if support_auto {
        num_object_layers
    } else {
        num_object_layers.min((support_enforce_layers.max(0) as usize).max(enforcers_layers.len()))
    };

    for layer_id in 1..num_overhang_layers {
        // Full overhangs with zero lower_layer_offset and no blockers applied.
        let mut raw_overhangs = Polygons::new();
        let mut raw_overhangs_calculated = false;
        // Final overhangs.
        let mut overhangs = Polygons::new();
        // For how many layers full overhangs shall be supported.
        let enforced_layer = (layer_id as i32) < support_enforce_layers;
        if support_auto || enforced_layer {
            let lower_layer_offset: f32 = if enforced_layer {
                0.
            } else if support_threshold_auto {
                let mut external_perimeter_width = 0f32;
                let ctx = object.layers[layer_id - 1].context(print_config, config);
                let lower = &object.layers[layer_id - 1];
                for layerm in lower.regions() {
                    external_perimeter_width += object
                        .regions
                        .get(layerm.print_object_region_id())
                        .and_then(|r| layerm.flow(r, &ctx, FlowRole::ExternalPerimeter).ok())
                        .map(|f| f.scaled_width() as f32)
                        .unwrap_or(0.);
                }
                external_perimeter_width /= lower.region_count() as f32;
                external_perimeter_width
                    - scale_(
                        config
                            .support_threshold_overlap()
                            .get_abs_value(unscale(external_perimeter_width as CoordT)),
                    ) as f32
            } else {
                scale_(object.layers[layer_id - 1].height / tan_threshold) as f32
            };
            let lower_layer_offseted = cl_offset(
                &object.layers[layer_id - 1].lslices_extrudable,
                lower_layer_offset,
            );
            overhangs = diff(
                &object.layers[layer_id].lslices_extrudable,
                &lower_layer_offseted,
                ApplySafetyOffset::No,
            );
            if lower_layer_offset == 0. {
                raw_overhangs = overhangs.clone();
                raw_overhangs_calculated = true;
            }
            if !(enforced_layer || blockers_layers.is_empty() || blockers_layers[layer_id].is_empty()) {
                let blocked = offset_ex(
                    &union_(&blockers_layers[layer_id]),
                    scale_(radius_sample_resolution) as f32,
                );
                overhangs = diff(&overhangs, &blocked, ApplySafetyOffset::Yes);
            }
            if config.bridge_no_support() {
                remove_bridges_from_overhangs(object, layer_id, &mut overhangs);
            }
        }
        if !enforcers_layers.is_empty() && !enforcers_layers[layer_id].is_empty() {
            // There are some support enforcers at this layer: apply them to the
            // overhangs and do not apply the support threshold angle.
            let base = if raw_overhangs_calculated {
                raw_overhangs.clone()
            } else {
                diff(
                    &object.layers[layer_id].lslices,
                    &object.layers[layer_id - 1].lslices,
                    ApplySafetyOffset::No,
                )
            };
            let mut enforced_overhangs =
                intersection(&base, &enforcers_layers[layer_id], ApplySafetyOffset::No);
            if !enforced_overhangs.is_empty() {
                // Upstream FIXME, preserved: this is a hack to make enforcers work
                // on steep overhangs, and `enforcer_overhang_offset` is a fudge
                // constant.
                let grown = cl_offset(&union_ex(&enforced_overhangs), enforcer_overhang_offset as f32);
                enforced_overhangs = diff(
                    &grown,
                    &object.layers[layer_id - 1].lslices,
                    ApplySafetyOffset::No,
                );
                overhangs = if overhangs.is_empty() {
                    enforced_overhangs
                } else {
                    union_two(&overhangs, &enforced_overhangs)
                };
            }
        }
        out[layer_id + num_raft_layers] = overhangs;
    }

    out
}

/// The `config.bridge_no_support` branch of [`generate_overhangs`], factored out
/// so the borrows of `object` stay disjoint.
fn remove_bridges_from_overhangs(object: &SupportObjectView<'_>, layer_id: usize, overhangs: &mut Polygons) {
    let print_config = object.print_config;
    let object_config = object.object_config;
    let ctx = object.layers[layer_id].context(print_config, object_config);
    let n_regions = object.layers[layer_id].regions().len();
    for region_idx in 0..n_regions {
        let layerm = &object.layers[layer_id].regions()[region_idx];
        let region = match object.regions.get(layerm.print_object_region_id()) {
            Some(r) => r,
            None => continue,
        };
        let fw = match layerm.flow(region, &ctx, FlowRole::ExternalPerimeter) {
            Ok(f) => f.scaled_width() as f32,
            Err(_) => continue,
        };
        let perimeter_bridge_flow =
            match layerm.bridging_flow(region, &ctx, FlowRole::Perimeter, object_config.thick_bridges()) {
                Ok(f) => f,
                Err(_) => continue,
            };
        let mut perimeter_polylines = Polylines::new();
        layerm.perimeters.collect_polylines(&mut perimeter_polylines);
        let bridge_region = BridgeRemovalRegion {
            wall_nozzle_diameter: nozzle_diameter_at(
                print_config,
                (region.config().wall_filament() - 1).max(0) as usize,
            ),
            perimeter_polylines,
            perimeter_bridge_flow,
            fill_surfaces: &layerm.fill_surfaces.surfaces,
            unsupported_bridge_edges: &layerm.unsupported_bridge_edges,
        };
        let lower = &object.layers[layer_id - 1];
        remove_bridges_from_contacts(
            &lower.lslices,
            &lower.lslices_bboxes,
            &bridge_region,
            fw,
            overhangs,
        );
    }
}

// ---------------------------------------------------------------------------
// RichInterfacePlacer
// ---------------------------------------------------------------------------

/// `class RichInterfacePlacer : public InterfacePlacer`.
///
/// Upstream copy-constructs the base [`InterfacePlacer`], whose output vectors
/// are *references*, so the copy shares them. Here the outputs are owned by the
/// placer, so this type borrows it mutably instead — same aliasing, checked.
///
/// The `m_mutex_movebounds` / `m_mutex_layer_storage` guards are dropped: the
/// tip generation loop runs sequentially here (see the module doc).
pub struct RichInterfacePlacer<'a, 'b> {
    pub placer: &'b mut InterfacePlacer<'a>,
    pub volumes: &'b mut TreeModelVolumes,
    pub layer_storage: &'b mut SupportGeneratorLayerStorage,
    /// Output: `std::vector<SupportElements> &move_bounds`.
    pub move_bounds: &'b mut Vec<SupportElements>,
    /// Radius of the tree tip is large enough to be covered by an interface.
    pub force_tip_to_roof: bool,
    pub min_xy_dist: bool,
    base_radius: CoordT,
    base_circle: Polygon,
    already_inserted: Vec<HashSet<Point>>,
}

impl<'a, 'b> RichInterfacePlacer<'a, 'b> {
    /// `RichInterfacePlacer(interface_placer, volumes, force_tip_to_roof, num_support_layers, move_bounds)`.
    pub fn new(
        placer: &'b mut InterfacePlacer<'a>,
        volumes: &'b mut TreeModelVolumes,
        layer_storage: &'b mut SupportGeneratorLayerStorage,
        force_tip_to_roof: bool,
        num_support_layers: usize,
        move_bounds: &'b mut Vec<SupportElements>,
    ) -> Self {
        let min_xy_dist = placer.config.xy_distance > placer.config.xy_min_distance;
        let base_radius = scaled(0.01);
        let base_circle = make_circle_num_segments(base_radius as f64, SUPPORT_TREE_CIRCLE_RESOLUTION);
        RichInterfacePlacer {
            placer,
            volumes,
            layer_storage,
            move_bounds,
            force_tip_to_roof,
            min_xy_dist,
            base_radius,
            base_circle,
            already_inserted: vec![HashSet::new(); num_support_layers],
        }
    }

    #[inline]
    fn config(&self) -> &'a TreeSupportSettings {
        self.placer.config
    }

    #[inline]
    fn support_parameters(&self) -> &'a SupportParameters {
        self.placer.support_parameters
    }

    /// `RichInterfacePlacer::add_points_along_lines(lines, insert_layer_idx, roof_tip_layers, supports_roof_layers, dont_move_until)`.
    ///
    /// Called by [`sample_overhang_area`].
    pub fn add_points_along_lines(
        &mut self,
        mut lines: LineInformations,
        insert_layer_idx: LayerIndex,
        roof_tip_layers: usize,
        supports_roof_layers: usize,
        dont_move_until: usize,
    ) {
        validate_range_lines(&lines);
        let config = self.config();
        // Add the tip area as roof (happens when minimum roof area > minimum tip
        // area) if possible.
        let mut dtt_roof_tip: usize = 0;
        while dtt_roof_tip < roof_tip_layers && insert_layer_idx - (dtt_roof_tip as LayerIndex) >= 1 {
            let this_layer_idx = insert_layer_idx - dtt_roof_tip as LayerIndex;

            {
                // Keep all lines that are still valid on the next layer.
                let (keep, points_below) = {
                    let volumes = &mut *self.volumes;
                    split_lines(&lines, |p| {
                        evaluate_point_for_next_layer_function(volumes, config, this_layer_idx as usize, p)
                    })
                };
                // Upstream then splits `keep` again by `evaluateRoofWillGenerate`,
                // which is `#if 0`-ed down to `return true`, so the second split
                // moves nothing. Kept as a comment rather than a no-op call.
                let mut points = points_below;
                let _ = &keep;
                lines = keep;
                // Add all points that would not be valid.
                let pts: Vec<(Point, LineStatus)> = points.drain(..).flatten().collect();
                for point_data in pts {
                    self.add_point_as_influence_area(
                        point_data,
                        this_layer_idx,
                        // Don't move until.
                        roof_tip_layers - dtt_roof_tip,
                        // Supports roof.
                        dtt_roof_tip + supports_roof_layers > 0,
                        // Disable ovalisation.
                        false,
                    );
                }
            }

            // Add all tips as roof to the roof storage.
            let mut new_roofs = Polygons::new();
            for line in &lines {
                // Upstream FIXME, preserved: sweep the tip radius along the line?
                for p in line {
                    let mut roof_circle = self.base_circle.clone();
                    roof_circle.scale(config.min_radius as f64 / self.base_radius as f64);
                    roof_circle.translate(p.0);
                    new_roofs.push(roof_circle);
                }
            }
            self.placer.add_roof(
                new_roofs,
                this_layer_idx as usize,
                dtt_roof_tip + supports_roof_layers,
                self.layer_storage,
            );

            dtt_roof_tip += 1;
        }

        for line in std::mem::take(&mut lines) {
            // If a line consists of enough tips, the assumption is that it is not a
            // single tip but part of a simulated support pattern. Ovalisation
            // should be disabled for these to improve the quality of the lines when
            // tip_diameter == line_width.
            let disable_ovalistation = config.min_radius < 3 * config.support_line_width
                && roof_tip_layers == 0
                && dtt_roof_tip == 0
                && line.len() > 5;
            for point_data in line {
                self.add_point_as_influence_area(
                    point_data,
                    insert_layer_idx - dtt_roof_tip as LayerIndex,
                    // Don't move until.
                    dont_move_until.saturating_sub(dtt_roof_tip),
                    // Supports roof.
                    dtt_roof_tip + supports_roof_layers > 0,
                    disable_ovalistation,
                );
            }
        }
    }

    /// `RichInterfacePlacer::add_point_as_influence_area(p, insert_layer, dont_move_until, roof, skip_ovalisation)`.
    fn add_point_as_influence_area(
        &mut self,
        p: (Point, LineStatus),
        insert_layer: LayerIndex,
        dont_move_until: usize,
        roof: bool,
        skip_ovalisation: bool,
    ) {
        let config = self.config();
        let to_bp = p.1 == LineStatus::ToBp || p.1 == LineStatus::ToBpSafe;
        let gracious = to_bp || p.1 == LineStatus::ToModelGracious || p.1 == LineStatus::ToModelGraciousSafe;
        let safe_radius = p.1 == LineStatus::ToBpSafe || p.1 == LineStatus::ToModelGraciousSafe;
        if !config.support_rests_on_model && !to_bp {
            // Upstream: "Tried to add an invalid support point".
            return;
        }
        let mut circle = self.base_circle.clone();
        circle.translate(p.0);
        // Normalise the point a bit to also catch points which are so close that
        // inserting them would achieve nothing.
        let hash_pos = p.0 / ((config.min_radius + 1) / 10);
        let insert_layer_u = insert_layer as usize;
        if insert_layer < 0 || insert_layer_u >= self.already_inserted.len() {
            return;
        }
        if self.already_inserted[insert_layer_u].contains(&hash_pos) {
            return;
        }
        self.already_inserted[insert_layer_u].insert(hash_pos);
        const DTT: u32 = 0;
        let state = SupportElementState {
            target_height: insert_layer,
            target_position: p.0,
            next_position: p.0,
            layer_idx: insert_layer,
            effective_radius_height: DTT,
            to_buildplate: to_bp,
            distance_to_top: DTT,
            result_on_layer: p.0,
            increased_to_model_radius: 0,
            to_model_gracious: gracious,
            elephant_foot_increases: 0.,
            use_min_xy_dist: self.min_xy_dist,
            supports_roof: roof,
            dont_move_until: dont_move_until as u32,
            can_use_safe_radius: safe_radius,
            missing_roof_layers: if self.force_tip_to_roof {
                dont_move_until as u32
            } else {
                0
            },
            skip_ovalisation,
            ..Default::default()
        };
        debug_assert!(state.result_on_layer_is_set());
        self.move_bounds[insert_layer_u].push(SupportElement::new(state, vec![circle]));
    }
}

// ---------------------------------------------------------------------------
// Raft contact
// ---------------------------------------------------------------------------

/// `generate_raft_contact(print_object, config, interface_placer)`.
///
/// Produces the raft contact layer outside of the tree support loop, so that no
/// trees are generated for it. The raft layers supporting the raft contact
/// interface are produced by the classic raft generator.
pub fn generate_raft_contact(
    object: &SupportObjectView<'_>,
    config: &TreeSupportSettings,
    interface_placer: &mut InterfacePlacer<'_>,
    layer_storage: &mut SupportGeneratorLayerStorage,
) -> i32 {
    let mut raft_contact_layer_idx: i32 = -1;
    if object.slicing_params.has_raft() && !object.layers.is_empty() {
        // Find the raft contact layer.
        raft_contact_layer_idx = config.raft_layers.len() as i32 - 1;
        while raft_contact_layer_idx > 0
            && config.raft_layers[raft_contact_layer_idx as usize]
                > object.slicing_params.raft_contact_top_z + EPSILON
        {
            raft_contact_layer_idx -= 1;
        }
        // Create the raft contact layer.
        let lslices = &object.layers[0].lslices;
        let expansion = object.object_config.raft_expansion();
        let polys = if expansion > 0. {
            expand(lslices, scale_(expansion) as f32)
        } else {
            to_polygons_expolygons(lslices)
        };
        interface_placer.add_roof_unguarded(polys, raft_contact_layer_idx.max(0) as usize, 0, layer_storage);
    }
    raft_contact_layer_idx
}

/// `finalize_raft_contact(print_object, raft_contact_layer_idx, top_contacts, move_bounds)`.
pub fn finalize_raft_contact(
    object: &SupportObjectView<'_>,
    raft_contact_layer_idx: i32,
    top_contacts: &mut [Option<SupportGeneratorLayerId>],
    move_bounds: &mut [SupportElements],
    layer_storage: &SupportGeneratorLayerStorage,
) {
    if raft_contact_layer_idx < 0 {
        return;
    }
    let first_tree_layer = object.slicing_params.raft_layers().saturating_sub(1);
    // Remove tree tips that start below the raft contact, and remove interface
    // layers below the raft contact.
    for i in 0..first_tree_layer.min(top_contacts.len()) {
        top_contacts[i] = None;
    }
    for i in 0..first_tree_layer.min(move_bounds.len()) {
        move_bounds[i].clear();
    }
    if object.object_config.raft_expansion() > 0. && first_tree_layer < move_bounds.len() {
        // If any tips at `first_tree_layer` are now completely inside the expanded
        // raft layer, remove them as well before they are propagated to the ground.
        let raft_polygons = match top_contacts.get(raft_contact_layer_idx as usize).and_then(|o| *o) {
            Some(id) => layer_storage.get(id).polygons.clone(),
            None => return,
        };
        let mut grid =
            EdgeGridGrid::with_bbox(get_extents_polygons(&raft_polygons).inflated(scaled_epsilon()));
        grid.create_from_polygons(&raft_polygons, scaled(10.));
        let threshold = scale_(object.object_config.raft_expansion()) * 2.;
        move_bounds[first_tree_layer].retain(|el| {
            if let Some((dist, _)) = grid.signed_distance_edges(el.state.result_on_layer, threshold as CoordT)
            {
                debug_assert!(dist.abs() < threshold + scaled_epsilon());
                // The support point is inside the expanded raft: remove it.
                // Upstream: `return dist < -0.;` inside a `remove_if`, i.e. the
                // point is dropped when it is strictly inside. `retain` keeps
                // instead of dropping, hence the inversion.
                return dist >= -0.;
            }
            true
        });
    }
}

// ---------------------------------------------------------------------------
// sample_overhang_area
// ---------------------------------------------------------------------------

/// `sample_overhang_area(overhang_area, large_horizontal_roof, layer_idx, num_support_roof_layers, connect_length, mesh_group_settings, interface_placer)`.
///
/// Called by [`generate_initial_areas`], once per connected overhang region.
/// Produces
///
/// 1. at most `num_support_roof_layers` roof (top contact and top interface)
///    layers, and
/// 2. tree tips supporting either those roof layers or the object itself.
///
/// `num_support_roof_layers` is always respected: if that many contact layers
/// could not be produced, the tree tip is augmented with
/// `SupportElementState::missing_roof_layers` and the top `missing_roof_layers`
/// of such tips are converted to interface layers by the tool path generator.
///
/// Upstream's `evaluateRoofWillGenerate` lambda is `#if 0`-ed down to
/// `return true`, so the roof lines are never re-filtered here; the live code
/// path is reproduced.
#[allow(clippy::too_many_arguments)]
pub fn sample_overhang_area(
    mut overhang_area: Polygons,
    // If true the overhang area is likely large and wide, so it is worth trying
    // to cover it with continuous interfaces supported by zig-zag patterned tips.
    large_horizontal_roof: bool,
    // Index of the top support layer generated by this call.
    layer_idx: usize,
    // Maximum number of roof layers between the overhang and the tree tips.
    num_support_roof_layers: usize,
    connect_length: CoordT,
    mesh_group_settings: &TreeSupportMeshGroupSettings,
    interface_placer: &mut RichInterfacePlacer<'_, '_>,
) {
    // Assumption: a roof will support the roof further up, to avoid a lot of
    // unnecessary branches. Each layer down it is checked whether the roof area is
    // still large enough to be a roof, and aborted as soon as it is not.
    //
    // Upstream note: the main problem is that some patterns change each layer, so
    // just calculating points and checking if they are still valid a layer below
    // is not useful, as the pattern may be different one layer below. Implementing
    // a separate roof support behaviour for each pattern harms maintainability.
    let config = interface_placer.config();
    let support_params = interface_placer.support_parameters();
    let roof_line_distance = mesh_group_settings.support_roof_line_distance;

    let mut overhang_lines: LineInformations = Vec::new();
    // Track how many top contact / interface layers were already generated.
    let mut dtt_roof: usize = 0;
    let mut layer_generation_dtt: usize = 0;

    if large_horizontal_roof {
        debug_assert!(num_support_roof_layers > 0);
        // Sometimes roofs can be empty as the pattern does not generate lines if
        // the area is narrow enough (concentric infill). To catch these cases the
        // added roofs are saved to be evaluated later.
        let mut added_roofs: Vec<Polygons> = vec![Polygons::new(); num_support_roof_layers];
        let mut last_overhang = overhang_area.clone();
        while dtt_roof < num_support_roof_layers && layer_idx as LayerIndex - dtt_roof as LayerIndex >= 1 {
            // Here the roof is handled. If a roof can not be added the branches
            // will try not to move instead.
            let forbidden_next = {
                let min_xy_dist = config.xy_distance > config.xy_min_distance;
                let below = layer_idx as LayerIndex - (dtt_roof as LayerIndex + 1);
                let forbidden_next_raw = if config.support_rests_on_model {
                    interface_placer
                        .volumes
                        .get_collision(config.get_radius(0, 0.), below, min_xy_dist)
                        .clone()
                } else {
                    interface_placer.volumes.get_avoidance(
                        config.get_radius(0, 0.),
                        below,
                        AvoidanceType::Fast,
                        false,
                        min_xy_dist,
                    )
                };
                // Prevent rounding errors down the line.
                offset_jt(
                    &union_ex(&forbidden_next_raw),
                    scale_(0.005) as f32,
                    JoinType::Miter,
                    1.2,
                )
            };
            let overhang_area_next = diff(&overhang_area, &forbidden_next, ApplySafetyOffset::No);
            if area_polygons(&overhang_area_next) < mesh_group_settings.minimum_roof_area {
                // Next layer down the roof area would be too small, so the roof
                // support has to be inserted here.
                if dtt_roof > 0 {
                    let dtt_before = dtt_roof - 1;
                    let at_layer = layer_idx as LayerIndex - dtt_before as LayerIndex;
                    // Produce support head points supporting an interface layer:
                    // first produce the interface lines, then sample them.
                    let roof_lines = generate_support_infill_lines(
                        &last_overhang,
                        support_params,
                        true,
                        at_layer,
                        roof_line_distance,
                    );
                    let sampled = ensure_maximum_distance_polyline(&roof_lines, connect_length as f64, 1);
                    let internal =
                        convert_lines_to_internal(interface_placer.volumes, config, &sampled, at_layer);
                    let volumes = &mut *interface_placer.volumes;
                    overhang_lines = split_lines(&internal, |p| {
                        evaluate_point_for_next_layer_function(volumes, config, at_layer as usize, p)
                    })
                    .0;
                }
                break;
            }
            added_roofs[dtt_roof] = overhang_area.clone();
            last_overhang = overhang_area;
            overhang_area = overhang_area_next;
            dtt_roof += 1;
        }

        // 1 inside max and -1 outside to avoid underflow:
        // `layer_generation_dtt = dtt_roof - 1` if `dtt_roof != 0`.
        layer_generation_dtt = dtt_roof.max(1) - 1;
        // If the roof should be valid, check that the area does generate lines.
        // This is NOT guaranteed.
        if overhang_lines.is_empty()
            && dtt_roof != 0
            && generate_support_infill_lines(
                &overhang_area,
                support_params,
                true,
                layer_idx as LayerIndex - layer_generation_dtt as LayerIndex,
                roof_line_distance,
            )
            .is_empty()
        {
            // `dtt_roof` is deliberately reassigned inside the loop; upstream
            // breaks immediately afterwards, so the bound never changes twice.
            #[allow(clippy::mut_range_bound)]
            #[allow(clippy::needless_range_loop)]
            for idx in 0..dtt_roof {
                // Check for every roof area that it has resulting lines. Remember
                // idx 1 means the 2nd layer of roof, so a higher idx is a lower
                // layer.
                if generate_support_infill_lines(
                    &added_roofs[idx],
                    support_params,
                    true,
                    layer_idx as LayerIndex - idx as LayerIndex,
                    roof_line_distance,
                )
                .is_empty()
                {
                    dtt_roof = idx;
                    layer_generation_dtt = dtt_roof.max(1) - 1;
                    break;
                }
            }
        }
        added_roofs.truncate(dtt_roof);
        interface_placer
            .placer
            .add_roofs(added_roofs, layer_idx, interface_placer.layer_storage);
    }

    if overhang_lines.is_empty() {
        // `support_line_width` to form a line here, as otherwise most would be
        // unsupported. Technically this violates the branch distance, but not only
        // is it the only reasonable choice, it also ensures consistent behaviour as
        // some infill patterns generate each line segment as its own polyline part,
        // causing a similar line forming behaviour. This is not done when a roof is
        // above, as the roof will support the model and the trees only need to
        // support the roof.
        let supports_roof = dtt_roof > 0;
        let continuous_tips = !supports_roof && large_horizontal_roof;
        let mut polylines = ensure_maximum_distance_polyline(
            &generate_support_infill_lines(
                &overhang_area,
                support_params,
                supports_roof,
                layer_idx as LayerIndex - layer_generation_dtt as LayerIndex,
                if supports_roof {
                    roof_line_distance
                } else {
                    mesh_group_settings.support_tree_branch_distance
                },
            ),
            if continuous_tips {
                (config.min_radius / 2) as f64
            } else {
                connect_length as f64
            },
            1,
        );
        let point_count: usize = polylines.iter().map(|p| p.points.len()).sum();
        let min_support_points =
            (total_length(&overhang_area) as CoordT / connect_length).clamp(1, 3) as usize;
        if point_count <= min_support_points {
            // Add the outer wall (of the overhang) to ensure it is supported
            // correctly instead. Try placing the support points so that they fully
            // support the outer wall instead of just with half of the support line
            // width. Even small overhangs are assumed to be over one line width
            // wide. This will NOT be the case when supporting an angle of about
            // < 60 degrees, so there is a fallback: some support is better than
            // none.
            let reduced_overhang_area = offset_jt(
                &union_ex(&overhang_area),
                -(config.support_line_width as f32) / 2.2,
                JoinType::Miter,
                1.2,
            );
            let use_reduced = !reduced_overhang_area.is_empty() && {
                let lost = diff_ex(&overhang_area, &reduced_overhang_area, ApplySafetyOffset::No);
                area_polygons(&offset_jt(
                    &lost,
                    config.support_line_width.max(connect_length) as f32,
                    JoinType::Miter,
                    1.2,
                )) < sqr(scale_(0.001))
            };
            polylines = ensure_maximum_distance_polyline(
                &to_polylines(if use_reduced {
                    &reduced_overhang_area
                } else {
                    &overhang_area
                }),
                connect_length as f64,
                min_support_points,
            );
        }
        overhang_lines = convert_lines_to_internal(
            interface_placer.volumes,
            config,
            &polylines,
            layer_idx as LayerIndex - dtt_roof as LayerIndex,
        );
    }

    debug_assert!(dtt_roof <= layer_idx);
    if dtt_roof >= layer_idx && large_horizontal_roof {
        // Reached the build plate when generating contact, interface and base
        // interface layers.
        interface_placer
            .placer
            .add_roof_build_plate(overhang_area, dtt_roof, interface_placer.layer_storage);
    } else {
        // Normal trees have to be generated.
        let roof_enabled = num_support_roof_layers > 0;
        let force_tip_to_roof = interface_placer.force_tip_to_roof;
        interface_placer.add_points_along_lines(
            // Sample along these lines.
            overhang_lines,
            // First layer index to insert the tree tips or interfaces.
            layer_idx as LayerIndex - dtt_roof as LayerIndex,
            // Remaining roof tip layers.
            if force_tip_to_roof {
                num_support_roof_layers - dtt_roof
            } else {
                0
            },
            // Supports roof already? How many roof layers were already produced
            // above these tips?
            dtt_roof,
            // Don't move until the following distance to top is reached.
            if roof_enabled {
                num_support_roof_layers - dtt_roof
            } else {
                0
            },
        );
    }
}

// ---------------------------------------------------------------------------
// generate_initial_areas
// ---------------------------------------------------------------------------

/// `generate_initial_areas(print_object, volumes, config, overhangs, move_bounds, interface_placer, throw_on_cancel)`.
///
/// Creates the initial influence areas (which are later propagated down) by
/// placing them below the overhang: generates the points where the model should
/// be supported and the areas in which those points may be placed.
///
/// Upstream's `#if 0` "xy distance overrides z distance" lag loop is not ported
/// (it is disabled upstream and depends on `convert_internal_to_lines`, which is
/// itself `#if 0`).
#[allow(clippy::too_many_arguments)]
pub fn generate_initial_areas(
    object: &SupportObjectView<'_>,
    volumes: &mut TreeModelVolumes,
    config: &TreeSupportSettings,
    overhangs: &[Polygons],
    move_bounds: &mut Vec<SupportElements>,
    interface_placer: &mut InterfacePlacer<'_>,
    layer_storage: &mut SupportGeneratorLayerStorage,
) {
    // `TreeSupportMeshGroupSettings(const PrintObject&)` computes the maximum
    // external perimeter width over all printing regions at the default layer
    // height; there is no back-pointer to the object here, so it is computed by
    // the caller of `from_config`.
    let external_perimeter_width = max_external_perimeter_width(object);
    let mesh_group_settings = TreeSupportMeshGroupSettings::from_config(
        object.print_config,
        object.object_config,
        object.slicing_params,
        external_perimeter_width,
    );

    // To ensure `z_distance_top_layers` are left empty between the overhang (the
    // zeroth empty layer), the support has to be added `z_distance_top_layers + 1`
    // layers below.
    let z_distance_delta = config.z_distance_top_layers + 1;

    let min_xy_dist = config.xy_distance > config.xy_min_distance;

    let connect_length = ((config.support_line_width as f64) * 100.
        / mesh_group_settings.support_tree_top_rate) as CoordT
        + (2. * config.min_radius as f64 - 1.0 * config.support_line_width as f64).max(0.0) as CoordT;
    // As `r*r = x*x + y*y` (the circle equation): for a circle centred at (0, 0)
    // the topmost point is at (0, r). This calculates how far one has to move on
    // the x axis so that `y = r - support_line_width/2`, i.e. how far to move on
    // the x axis to be `support_line_width/2` away from the circle line. As a
    // circle is round this length is identical for every axis as long as the
    // 90 degree angle between both remains.
    let circle_length_to_half_linewidth_change = if config.min_radius < config.support_line_width {
        config.min_radius / 2
    } else {
        scale_(
            (sqr(unscale(config.min_radius))
                - sqr(unscale(config.min_radius - config.support_line_width / 2)))
            .sqrt(),
        ) as CoordT
    };
    // Extra support offset to compensate for larger tip radii. Also outset a bit
    // more when z overwrites xy, because supporting something with a part of a
    // support line is better than not supporting it at all.
    //
    // Upstream FIXMEs, preserved: this is not sufficient for support enforcers to
    // work; there is no account for the support overhang angle; there is no
    // account for the width of the collision regions.
    let extra_outset = (config.min_radius - config.support_line_width / 2).max(0)
        + if min_xy_dist {
            config.support_line_width / 2
        } else {
            0
        };
    let num_support_roof_layers = mesh_group_settings.support_roof_layers.max(0) as usize;
    let roof_enabled = num_support_roof_layers > 0;
    let force_tip_to_roof = roof_enabled
        && (interface_placer.support_parameters.soluble_interface
            || sqr(config.min_radius as f64) * std::f64::consts::PI > mesh_group_settings.minimum_roof_area);

    // `max_overhang_insert_lag` is only used by the `#if 0` lag loop above, which
    // is not ported; it is computed upstream regardless and has no other effect.

    let num_raft_layers = config.raft_layers.len();
    let first_support_layer = ((num_raft_layers as i64 - z_distance_delta as i64).max(1)) as usize;
    let num_support_layers =
        (object.layers.len() as i64 + num_raft_layers as i64 - z_distance_delta as i64).max(0) as usize;
    let raft_contact_layer_idx = generate_raft_contact(object, config, interface_placer, layer_storage);
    // Enumerate the layers for which support tips may be generated from overhangs above.
    let mut raw_overhangs: Vec<(usize, Polygons)> = Vec::new();
    for layer_idx in first_support_layer..num_support_layers {
        let overhang_idx = layer_idx + z_distance_delta;
        if overhang_idx < overhangs.len() && !overhangs[overhang_idx].is_empty() {
            raw_overhangs.push((layer_idx, overhangs[overhang_idx].clone()));
        }
    }

    if move_bounds.len() < num_support_layers {
        move_bounds.resize(num_support_layers, SupportElements::new());
    }

    let mut rich = RichInterfacePlacer::new(
        interface_placer,
        volumes,
        layer_storage,
        force_tip_to_roof,
        num_support_layers,
        move_bounds,
    );

    for (layer_idx, overhang_raw) in raw_overhangs {
        // Take the least restrictive avoidance possible.
        let relevant_forbidden = {
            let raw = if config.support_rests_on_model {
                rich.volumes
                    .get_collision(config.get_radius(0, 0.), layer_idx as LayerIndex, min_xy_dist)
                    .clone()
            } else {
                rich.volumes.get_avoidance(
                    config.get_radius(0, 0.),
                    layer_idx as LayerIndex,
                    AvoidanceType::Fast,
                    false,
                    min_xy_dist,
                )
            };
            // Prevent rounding errors down the line: points placed directly on the
            // line of the forbidden area may not be added otherwise.
            offset_jt(&union_ex(&raw), scale_(0.005) as f32, JoinType::Miter, 1.2)
        };

        // Every overhang has saved whether a roof should be generated for it. This
        // can NOT be done in the loop below, as an area may NOT have a roof even if
        // it is larger than `minimum_roof_area` when it is only larger because of
        // the support horizontal expansion, and it would not have a roof if the
        // overhang were offset by the support roof horizontal expansion instead.
        let mut overhang_regular = {
            // When `support_offset == 0`, `safe_offset_inc` is only the difference
            // between `overhang_raw` and `relevant_forbidden`, which has to be
            // calculated anyway.
            let mut overhang_regular = safe_offset_inc(
                &overhang_raw,
                mesh_group_settings.support_offset,
                &relevant_forbidden,
                (config.min_radius as f64 * 1.75) as CoordT + config.xy_min_distance,
                0,
                1,
            );

            // The offset ensures that areas which could be supported by a part of a
            // support line are not considered unsupported overhang.
            let expanded_raw = if mesh_group_settings.support_offset == 0 {
                overhang_raw.clone()
            } else {
                offset_jt(
                    &union_ex(&overhang_raw),
                    mesh_group_settings.support_offset as f32,
                    JoinType::Miter,
                    1.2,
                )
            };
            let regular_grown = offset_jt(
                &union_ex(&overhang_regular),
                config.support_line_width as f32 * 0.5,
                JoinType::Miter,
                1.2,
            );
            let mut remaining_overhang = intersection(
                &diff(&expanded_raw, &regular_grown, ApplySafetyOffset::No),
                &relevant_forbidden,
                ApplySafetyOffset::No,
            );

            // Offset the area to compensate for large tip radii. The offset happens
            // in multiple steps to ensure the tip is as close to the original
            // overhang as possible. `+ config.support_line_width / 8` avoids
            // calculating very small (useless) offsets because of rounding errors.
            //
            // Upstream FIXME, preserved: a better approach would be to find
            // correspondences between the full overhang and the trimmed overhang
            // and, if there is no correspondence, project the missing points onto
            // the clipping curve.
            let mut extra_total_offset_acc: CoordT = 0;
            while !remaining_overhang.is_empty()
                && extra_total_offset_acc + config.support_line_width / 8 < extra_outset
            {
                let offset_current_step =
                    if extra_total_offset_acc + 2 * config.support_line_width > config.min_radius {
                        config.support_line_width / 8
                    } else {
                        circle_length_to_half_linewidth_change
                    }
                    .min(extra_outset - extra_total_offset_acc);
                extra_total_offset_acc += offset_current_step;
                let raw_collision = rich
                    .volumes
                    .get_collision(0, layer_idx as LayerIndex, true)
                    .clone();
                let offset_step = config.xy_min_distance + config.support_line_width;
                // Reduce the remaining overhang by the areas already supported.
                //
                // Upstream FIXME, preserved: `1.5 * extra_total_offset_acc` seems
                // to be too much, it may remove some remaining overhang without
                // being supported at all.
                let supported = safe_offset_inc(
                    &overhang_regular,
                    (1.5 * extra_total_offset_acc as f64) as CoordT,
                    &raw_collision,
                    offset_step,
                    0,
                    1,
                );
                remaining_overhang = diff(&remaining_overhang, &supported, ApplySafetyOffset::No);
                // Extend the overhangs by the inflated remaining overhangs.
                let inflated = safe_offset_inc(
                    &remaining_overhang,
                    extra_total_offset_acc,
                    &raw_collision,
                    offset_step,
                    0,
                    1,
                );
                overhang_regular = union_two(
                    &overhang_regular,
                    &diff(&inflated, &relevant_forbidden, ApplySafetyOffset::No),
                );
            }
            overhang_regular
        };

        if roof_enabled {
            // Try to support the overhangs by dense interfaces for
            // `num_support_roof_layers`, covering the bottom most interface with
            // tree tips.
            const SUPPORT_ROOF_OFFSET: CoordT = 0;
            let mut overhang_roofs = safe_offset_inc(
                &overhang_raw,
                SUPPORT_ROOF_OFFSET,
                &relevant_forbidden,
                config.min_radius * 2 + config.xy_min_distance,
                0,
                1,
            );
            if mesh_group_settings.minimum_support_area > 0 {
                remove_small(&mut overhang_roofs, mesh_group_settings.minimum_roof_area);
            }
            overhang_regular = diff(&overhang_regular, &overhang_roofs, ApplySafetyOffset::Yes);
            for roof_part in union_ex(&overhang_roofs) {
                sample_overhang_area(
                    to_polygons(&roof_part),
                    true,
                    layer_idx,
                    num_support_roof_layers,
                    connect_length,
                    &mesh_group_settings,
                    &mut rich,
                );
            }
        }
        // Either the roof is not enabled, in which case these are all the overhangs
        // to be supported, or the roof is enabled and these are the thin overhangs
        // at object slopes (not horizontal overhangs).
        if mesh_group_settings.minimum_support_area > 0 {
            remove_small(
                &mut overhang_regular,
                mesh_group_settings.minimum_support_area as f64,
            );
        }

        for support_part in union_ex(&overhang_regular) {
            sample_overhang_area(
                to_polygons(&support_part),
                false,
                layer_idx,
                num_support_roof_layers,
                connect_length,
                &mesh_group_settings,
                &mut rich,
            );
        }
    }

    finalize_raft_contact(
        object,
        raft_contact_layer_idx,
        &mut interface_placer.top_contacts,
        move_bounds,
        layer_storage,
    );
}

/// `TreeSupportMeshGroupSettings`'s "maximum external perimeter width over all
/// printing regions, taking into account the default layer height".
pub fn max_external_perimeter_width(object: &SupportObjectView<'_>) -> CoordF {
    let mut external_perimeter_width = 0.;
    for region in object.regions {
        if let Ok(flow) = region.flow(
            object.print_config,
            object.object_config,
            FlowRole::ExternalPerimeter,
            object.object_config.layer_height(),
            false,
        ) {
            external_perimeter_width = f64::max(external_perimeter_width, flow.width() as CoordF);
        }
    }
    external_perimeter_width
}

// ---------------------------------------------------------------------------
// move_inside
// ---------------------------------------------------------------------------

/// `std::min(a, b)`: returns `b` only when `b < a`, so a NaN second argument
/// yields `a`. `f64::min` returns the non-NaN operand instead, which is a
/// different function; [`increase_single_area`] depends on the C++ behaviour.
#[inline]
fn cpp_min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// `move_inside(polygons, from, distance, maxDist2)`.
///
/// Moves `from` to the closest point on (or `distance` inside of) `polygons`,
/// returning the index of the polygon it was moved onto, or `None` for upstream's
/// `(unsigned int)-1`. Ported from CuraEngine's `PolygonUtils::moveInside`.
pub fn move_inside(polygons: &Polygons, from: &mut Point, distance: CoordT, max_dist2: i64) -> Option<usize> {
    let mut ret = *from;
    let mut best_dist2 = f64::MAX;
    let mut best_poly: Option<usize> = None;
    // Whether `from` is already on the right side of the boundary.
    let mut is_already_on_correct_side_of_boundary = false;
    for (poly_idx, poly) in polygons.iter().enumerate() {
        if poly.points.len() < 2 {
            continue;
        }
        let mut p0 = poly.points[poly.points.len() - 2];
        let mut p1 = *poly.points.last().unwrap();
        // Because the comparison uses squared lengths (no division by zero), the
        // comparison inside the loop must be squared too to avoid integer rounding
        // edge cases.
        let mut projected_p_beyond_prev_segment = (p1 - p0).dot(*from - p0) >= (p1 - p0).squared_norm();
        for p2 in &poly.points {
            // X = A + (B-A) * ((B-A) dot (P-A)) / |B-A|^2, i.e. P projected onto AB.
            let a = p1;
            let b = *p2;
            let p = *from;
            let ab = b - a;
            let ap = p - a;
            let ab_length2 = ab.squared_norm();
            if ab_length2 <= 0 {
                // A == B: the input polygon had two adjacent points on top of each
                // other. Skip only one of the points.
                p1 = *p2;
                continue;
            }
            let dot_prod = ab.dot(ap);
            if dot_prod <= 0 {
                // x is projected to before ab.
                if projected_p_beyond_prev_segment {
                    // The case which looks like `> .`
                    projected_p_beyond_prev_segment = false;
                    let x = p1;
                    let dist2 = (x - p).squared_norm() as f64;
                    if dist2 < best_dist2 {
                        best_dist2 = dist2;
                        best_poly = Some(poly_idx);
                        if distance == 0 {
                            ret = x;
                        } else {
                            let abd = ab.to_vec2d();
                            let p1p2 = (p1 - p0).to_vec2d();
                            let lab = abd.norm();
                            let lp1p2 = p1p2.norm();
                            // Inward direction irrespective of the sign of `distance`.
                            // `scale_(10.)` retains precision for the eventual
                            // normalization.
                            let inward_dir = perp(abd * (scale_(10.0) / lab) + p1p2 * (scale_(10.0) / lp1p2));
                            let d = inward_dir * (distance as f64 / inward_dir.norm());
                            ret = x + Point::new(d.x as CoordT, d.y as CoordT);
                            is_already_on_correct_side_of_boundary =
                                inward_dir.dot((p - x).to_vec2d()) * distance as f64 >= 0.;
                        }
                    }
                } else {
                    projected_p_beyond_prev_segment = false;
                    p0 = p1;
                    p1 = *p2;
                    continue;
                }
            } else if dot_prod >= ab_length2 {
                // x is projected to beyond ab.
                projected_p_beyond_prev_segment = true;
                p0 = p1;
                p1 = *p2;
                continue;
            } else {
                // x is projected onto a point properly on the line segment (not onto
                // a vertex). The case which looks like `| .`
                projected_p_beyond_prev_segment = false;
                let abd = ab.to_vec2d();
                let scaled_ab = abd * (dot_prod as f64 / ab_length2 as f64);
                let x = a + Point::new(scaled_ab.x as CoordT, scaled_ab.y as CoordT);
                let dist2 = (p - x).squared_norm() as f64;
                if dist2 < best_dist2 {
                    best_dist2 = dist2;
                    best_poly = Some(poly_idx);
                    if distance == 0 {
                        ret = x;
                    } else {
                        // Inward or outward depending on the sign of `distance`.
                        let inward_dir = perp(abd * (distance as f64 / abd.norm()));
                        ret = x + Point::new(inward_dir.x as CoordT, inward_dir.y as CoordT);
                        is_already_on_correct_side_of_boundary = inward_dir.dot((p - x).to_vec2d()) >= 0.;
                    }
                }
            }
            p0 = p1;
            p1 = *p2;
        }
    }
    // When the best point is already inside and we are moving inside, or when the
    // best point is already outside and we are moving outside.
    if is_already_on_correct_side_of_boundary {
        if best_dist2 < (distance * distance) as f64 {
            *from = ret;
        }
        // Otherwise the original point stays unaltered: it is already inside by
        // enough distance.
        best_poly
    } else if best_dist2 < max_dist2 as f64 {
        *from = ret;
        best_poly
    } else {
        None
    }
}

/// `move_inside_if_outside(polygons, from, distance, maxDist2)`.
///
/// # Upstream quirk preserved
///
/// The `distance` and `maxDist2` parameters are accepted but *never forwarded*:
/// upstream calls `move_inside(polygons, from)` with the defaults. Both call
/// sites pass the defaults anyway, so the observable behaviour is unchanged, and
/// the parameters are dropped here rather than silently ignored.
pub fn move_inside_if_outside(polygons: &Polygons, mut from: Point) -> Point {
    if !contains_polygons(polygons, from, true) {
        move_inside(polygons, &mut from, 0, i64::MAX);
    }
    from
}

// ---------------------------------------------------------------------------
// increase_single_area
// ---------------------------------------------------------------------------

/// `increase_single_area(volumes, config, settings, layer_idx, parent, relevant_offset, to_bp_data, to_model_data, increased, overspeed, mergelayer)`.
///
/// Checks whether an influence area contains a valid subsection and returns the
/// corresponding metadata plus the new influence area.
///
/// Calculates the influence area of the layer below from the influence area of
/// one element on the current layer. Increases the area by
/// `maximum_move_distance_slow`; if that is not enough — as in, it would change
/// the gracious or to-build-plate status — the area is increased by
/// `maximum_move_distance` instead. Also ensures that increasing the radius of a
/// branch does not change its status; if it would, the radius is not increased.
///
/// Upstream's warning applies here too: the format used inside is different, as
/// the `SupportElement` does not have a valid area member — the area travels
/// through the `increased` / `to_bp_data` / `to_model_data` out-parameters.
#[allow(clippy::too_many_arguments)]
pub fn increase_single_area(
    volumes: &mut TreeModelVolumes,
    config: &TreeSupportSettings,
    settings: &AreaIncreaseSettings,
    layer_idx: LayerIndex,
    parent_state: &SupportElementState,
    parent_influence_area: &Polygons,
    relevant_offset: &Polygons,
    to_bp_data: &mut Polygons,
    to_model_data: &mut Polygons,
    increased: &mut Polygons,
    overspeed: CoordT,
    mergelayer: bool,
) -> Option<SupportElementState> {
    let mut current_elem = SupportElementState::propagate_down(parent_state);
    if settings.increase_radius {
        current_elem.effective_radius_height += 1;
    }
    let mut radius = support_element_collision_radius(config, &current_elem);

    let tiny = tiny_area_threshold();
    if settings.move_ {
        *increased = relevant_offset.clone();
        if overspeed > 0 {
            let safe_movement_distance =
                (if current_elem.use_min_xy_dist {
                    config.xy_min_distance
                } else {
                    config.xy_distance
                }) + if config.z_distance_top_layers.min(config.z_distance_bottom_layers) > 0 {
                    config.min_feature_size
                } else {
                    0
                };
            // The difference ensures that the result conforms not only to the wall
            // restriction; the collision / avoidance is subtracted later. The higher
            // `last_step_offset_without_check` comes exactly from the fact that the
            // collision will be subtracted later.
            let wall = volumes.get_wall_restriction(
                support_element_collision_radius(config, parent_state),
                layer_idx,
                parent_state.use_min_xy_dist,
            );
            *increased = safe_offset_inc(
                increased,
                overspeed,
                &wall,
                safe_movement_distance,
                safe_movement_distance + radius,
                1,
            );
        }
        if settings.no_error && settings.move_ {
            // As `jtRound` has to be used for offsets, this simplify is VERY
            // important for performance.
            *increased = polygons_simplify(increased, scale_(0.025), POLYGONS_STRICTLY_SIMPLE);
        }
    } else {
        // If no movement is done the areas keep the parent area, as no move == offset(0).
        *increased = parent_influence_area.clone();
    }

    if mergelayer || current_elem.to_buildplate {
        let avoid = volumes.get_avoidance(
            radius,
            layer_idx - 1,
            settings.ty,
            false,
            settings.use_min_distance,
        );
        *to_bp_data = safe_union_one(&diff_clipped(increased, &avoid, ApplySafetyOffset::No));
        if !current_elem.to_buildplate && area_polygons(to_bp_data) > tiny {
            // Mostly happens in the tip, but with merges one should check every time
            // just to be sure. Sometimes nodes that can reach the build plate are
            // marked as "can't reach", tainting subtrees; this corrects it.
            current_elem.to_buildplate = true;
        }
    }
    if config.support_rests_on_model {
        if mergelayer || current_elem.to_model_gracious {
            let avoid = volumes.get_avoidance(
                radius,
                layer_idx - 1,
                settings.ty,
                true,
                settings.use_min_distance,
            );
            *to_model_data = safe_union_one(&diff_clipped(increased, &avoid, ApplySafetyOffset::No));
        }
        if !current_elem.to_model_gracious {
            if mergelayer && area_polygons(to_model_data) >= tiny {
                current_elem.to_model_gracious = true;
            } else {
                // Cannot route to gracious areas. Push the tree away from the object
                // and route it down anyway.
                let coll = volumes
                    .get_collision(radius, layer_idx - 1, settings.use_min_distance)
                    .clone();
                *to_model_data = safe_union_one(&diff_clipped(increased, &coll, ApplySafetyOffset::No));
            }
        }
    }

    let mut check_layer_data = if current_elem.to_buildplate {
        to_bp_data.clone()
    } else {
        to_model_data.clone()
    };

    if settings.increase_radius && area_polygons(&check_layer_data) > tiny {
        let ceil_radius_before = volumes.ceil_radius_xy(radius, settings.use_min_distance);

        if support_element_collision_radius(config, &current_elem) < config.increase_radius_until_radius
            && support_element_collision_radius(config, &current_elem)
                < support_element_radius(config, &current_elem)
        {
            let target_radius =
                support_element_radius(config, &current_elem).min(config.increase_radius_until_radius);
            let mut current_ceil_radius = volumes.get_radius_next_ceil(radius, settings.use_min_distance);

            loop {
                if current_ceil_radius >= target_radius {
                    break;
                }
                let next = volumes.get_radius_next_ceil(current_ceil_radius + 1, settings.use_min_distance);
                if !valid_with_radius(
                    volumes,
                    config,
                    settings,
                    layer_idx,
                    &current_elem,
                    increased,
                    radius,
                    next,
                    tiny,
                ) {
                    break;
                }
                current_ceil_radius = next;
            }
            let mut resulting_eff_dtt = current_elem.effective_radius_height as usize;
            while resulting_eff_dtt + 1 < current_elem.distance_to_top as usize
                && config.get_radius(resulting_eff_dtt + 1, current_elem.elephant_foot_increases)
                    <= current_ceil_radius
                && config.get_radius(resulting_eff_dtt + 1, current_elem.elephant_foot_increases)
                    <= support_element_radius(config, &current_elem)
            {
                resulting_eff_dtt += 1;
            }
            current_elem.effective_radius_height = resulting_eff_dtt as u32;
        }
        radius = support_element_collision_radius(config, &current_elem);

        let foot_radius_increase = (config.bp_radius_increase_per_layer
            - config.branch_radius_increase_per_layer)
            .max(0.0) as CoordT;
        // Nearly always 1, but sometimes an increase of 1 could cause the radius to
        // become bigger than `recommended_min_radius`, which could cause it to
        // become bigger than precalculated.
        //
        // Upstream quirk preserved: when `foot_radius_increase` is zero this is a
        // division by zero, producing +/-inf or (0/0) NaN. `std::min(1.0, NaN)`
        // returns 1.0 and `std::min(1.0, -inf)` returns -inf, so the guard below
        // (`planned_foot_increase > 0`) is what actually keeps this safe. See
        // [`cpp_min`].
        let planned_foot_increase = cpp_min(
            1.0,
            (config.recommended_min_radius(layer_idx - 1) - support_element_radius(config, &current_elem))
                as f64
                / foot_radius_increase as f64,
        );
        // Upstream FIXME, preserved: the alternative `increase_bp_foot = false` is
        // commented out just below this line.
        let increase_bp_foot = planned_foot_increase > 0. && current_elem.to_buildplate;

        if increase_bp_foot
            && support_element_radius(config, &current_elem) >= config.branch_radius
            && support_element_radius(config, &current_elem) >= config.increase_radius_until_radius
            && valid_with_radius(
                volumes,
                config,
                settings,
                layer_idx,
                &current_elem,
                increased,
                radius,
                config.get_radius(
                    current_elem.effective_radius_height as usize,
                    current_elem.elephant_foot_increases + planned_foot_increase,
                ),
                tiny,
            )
        {
            current_elem.elephant_foot_increases += planned_foot_increase;
            radius = support_element_collision_radius(config, &current_elem);
        }

        if ceil_radius_before != volumes.ceil_radius_xy(radius, settings.use_min_distance) {
            if current_elem.to_buildplate {
                let avoid = volumes.get_avoidance(
                    radius,
                    layer_idx - 1,
                    settings.ty,
                    false,
                    settings.use_min_distance,
                );
                *to_bp_data = safe_union_one(&diff_clipped(increased, &avoid, ApplySafetyOffset::No));
            }
            if config.support_rests_on_model && (!current_elem.to_buildplate || mergelayer) {
                let clip = if current_elem.to_model_gracious {
                    volumes.get_avoidance(
                        radius,
                        layer_idx - 1,
                        settings.ty,
                        true,
                        settings.use_min_distance,
                    )
                } else {
                    volumes
                        .get_collision(radius, layer_idx - 1, settings.use_min_distance)
                        .clone()
                };
                *to_model_data = safe_union_one(&diff_clipped(increased, &clip, ApplySafetyOffset::No));
            }
            check_layer_data = if current_elem.to_buildplate {
                to_bp_data.clone()
            } else {
                to_model_data.clone()
            };
            // Upstream logs "Lost area by doing catch up from ..." here when the
            // area became tiny.
        }
    }

    if area_polygons(&check_layer_data) > tiny {
        Some(current_elem)
    } else {
        None
    }
}

/// The `validWithRadius` lambda inside `increase_single_area`.
#[allow(clippy::too_many_arguments)]
fn valid_with_radius(
    volumes: &mut TreeModelVolumes,
    config: &TreeSupportSettings,
    settings: &AreaIncreaseSettings,
    layer_idx: LayerIndex,
    current_elem: &SupportElementState,
    increased: &Polygons,
    radius: CoordT,
    next_radius: CoordT,
    tiny: f64,
) -> bool {
    if volumes.ceil_radius_xy(next_radius, settings.use_min_distance)
        <= volumes.ceil_radius_xy(radius, settings.use_min_distance)
    {
        return true;
    }

    let mut to_bp_data_2 = Polygons::new();
    if current_elem.to_buildplate {
        // A regular union, as the output will not be used later; this area should
        // always be a subset of the `safe_union` one.
        let avoid = volumes.get_avoidance(
            next_radius,
            layer_idx - 1,
            settings.ty,
            false,
            settings.use_min_distance,
        );
        to_bp_data_2 = diff_clipped(increased, &avoid, ApplySafetyOffset::No);
    }
    let mut to_model_data_2 = Polygons::new();
    if config.support_rests_on_model && !current_elem.to_buildplate {
        let clip = if current_elem.to_model_gracious {
            volumes.get_avoidance(
                next_radius,
                layer_idx - 1,
                settings.ty,
                true,
                settings.use_min_distance,
            )
        } else {
            volumes
                .get_collision(next_radius, layer_idx - 1, settings.use_min_distance)
                .clone()
        };
        to_model_data_2 = diff_clipped(increased, &clip, ApplySafetyOffset::No);
    }
    let check_layer_data_2 = if current_elem.to_buildplate {
        to_bp_data_2
    } else {
        to_model_data_2
    };
    area_polygons(&check_layer_data_2) > tiny
}

// ---------------------------------------------------------------------------
// SupportElementMerging
// ---------------------------------------------------------------------------

/// `struct SupportElementInfluenceAreas`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SupportElementInfluenceAreas {
    /// All influence areas: both to build plate and to model.
    pub influence_areas: Polygons,
    /// Influence areas just to the build plate.
    pub to_bp_areas: Polygons,
    /// Influence areas just to the model.
    pub to_model_areas: Polygons,
}

impl SupportElementInfluenceAreas {
    pub fn clear(&mut self) {
        self.influence_areas.clear();
        self.to_bp_areas.clear();
        self.to_model_areas.clear();
    }
}

/// `struct SupportElementMerging`.
///
/// The working record for one element while a layer is being propagated and
/// merged. Upstream keeps an `Eigen::AlignedBox<coord_t, 2>` here for the AABB
/// tree; [`BoundingBox`] carries the same min/max pair.
#[derive(Debug, Clone, PartialEq)]
pub struct SupportElementMerging {
    pub state: SupportElementState,
    /// All elements in the layer above the current one that are supported by this
    /// element.
    pub parents: Vec<i32>,
    pub areas: SupportElementInfluenceAreas,
    /// Bounding box of all influence areas, inflated by `SCALED_EPSILON`.
    pub bbox_data: BoundingBox,
}

impl SupportElementMerging {
    pub fn new(state: SupportElementState, parents: Vec<i32>) -> Self {
        SupportElementMerging {
            state,
            parents,
            areas: SupportElementInfluenceAreas::default(),
            bbox_data: BoundingBox::from_min_max(Point::new(0, 0), Point::new(-1, -1)),
        }
    }

    #[inline]
    pub fn bbox(&self) -> &BoundingBox {
        &self.bbox_data
    }

    #[inline]
    pub fn centroid(&self) -> Point {
        (self.bbox_data.min + self.bbox_data.max) / 2
    }

    /// `set_bbox(const BoundingBox&)`: stores the box inflated by `SCALED_EPSILON`
    /// in both directions.
    pub fn set_bbox(&mut self, abbox: &BoundingBox) {
        let eps = Point::new(scaled_epsilon() as CoordT, scaled_epsilon() as CoordT);
        self.bbox_data = BoundingBox::from_min_max(abbox.min - eps, abbox.max + eps);
    }
}

// ---------------------------------------------------------------------------
// increase_areas_one_layer
// ---------------------------------------------------------------------------

/// `increase_areas_one_layer(volumes, config, merging_areas, layer_idx, layer_elements, mergelayer, throw_on_cancel)`.
///
/// Calculates the influence areas of the layer below from the influence areas of
/// the current layer, trying a fixed ordered list of [`AreaIncreaseSettings`] per
/// element and keeping the first that yields a non-degenerate area.
///
/// `merging_areas[i].parents` must contain exactly one parent index on entry;
/// merging happens afterwards in [`merge_influence_areas`].
pub fn increase_areas_one_layer(
    volumes: &mut TreeModelVolumes,
    config: &TreeSupportSettings,
    // New areas at the layer below `layer_idx`.
    merging_areas: &mut [SupportElementMerging],
    layer_idx: LayerIndex,
    // Layer elements above `merging_areas`.
    layer_elements: &mut SupportElements,
    // If false, `merging_areas` will not be merged, for performance reasons.
    mergelayer: bool,
) {
    #[allow(clippy::needless_range_loop)]
    for merging_area_idx in 0..merging_areas.len() {
        debug_assert_eq!(merging_areas[merging_area_idx].parents.len(), 1);
        let parent_idx = merging_areas[merging_area_idx].parents[0] as usize;
        let parent_state = layer_elements[parent_idx].state.clone();
        let parent_influence_area = layer_elements[parent_idx].influence_area.clone();
        let mut elem = SupportElementState::propagate_down(&parent_state);
        // Abstract representation of the model outline. If an influence area moved
        // through it, it could teleport through a wall.
        let wall_restriction = volumes.get_wall_restriction(
            support_element_collision_radius(config, &parent_state),
            layer_idx,
            parent_state.use_min_xy_dist,
        );

        let mut to_bp_data = Polygons::new();
        let mut to_model_data = Polygons::new();
        let mut radius = support_element_collision_radius(config, &elem);

        // When the radius increases, the outer "support wall" of the branch will
        // have moved farther away from the centre (as this is the definition of
        // radius). As it is not specified that `support_tree_angle` has to refer to
        // the centre of the branch, it is seen here as the smaller angle of the
        // outer wall of the branch to the outer wall of the same branch one layer
        // above. As the branch may have become larger, the distance between these
        // two walls is smaller than the distance of the centre points. This extra
        // distance is added to the movement distance possible for this layer.

        // The extra speed is added to both movement distances. Also move 5 microns
        // faster than allowed to avoid rounding errors; this may cause issues at
        // VERY VERY small layer heights.
        let mut extra_speed: CoordT = 5;
        // Only added to the slow movement distance.
        let mut extra_slow_speed: CoordT = 0;
        let ceiled_parent_radius = volumes.ceil_radius_xy(
            support_element_collision_radius(config, &parent_state),
            parent_state.use_min_xy_dist,
        );
        let projected_radius_increased = config.get_radius(
            parent_state.effective_radius_height as usize + 1,
            parent_state.elephant_foot_increases,
        );
        let projected_radius_delta =
            projected_radius_increased - support_element_collision_radius(config, &parent_state);

        // When the z distance is more than one layer up and down, the collision used
        // to calculate the wall restriction will always include the wall (and not
        // just `xy_min_distance`) of the layer above and below like this
        // (`d` = blocked area because of the z distance):
        //
        // ```text
        //  layer z+1:dddddiiiiiioooo
        //  layer z+0:xxxxxdddddddddd
        //  layer z-1:dddddxxxxxxxxxx
        // ```
        let safe_movement_distance =
            (if elem.use_min_xy_dist {
                config.xy_min_distance
            } else {
                config.xy_distance
            }) + if config.z_distance_top_layers.min(config.z_distance_bottom_layers) > 0 {
                config.min_feature_size
            } else {
                0
            };
        if ceiled_parent_radius
            == volumes.ceil_radius_xy(projected_radius_increased, parent_state.use_min_xy_dist)
            || projected_radius_increased < config.increase_radius_until_radius
        {
            // If it is guaranteed possible to increase the radius, the maximum
            // movement speed can be increased, as the maximum movement speed is
            // assumed to be the one of the slower moving wall.
            extra_speed += projected_radius_delta;
        } else {
            // If a guaranteed radius increase is not possible, only increase the
            // slow speed, and ensure that the slow movement distance can not become
            // larger than the fast one.
            extra_slow_speed += projected_radius_delta.min(
                (config.maximum_move_distance + extra_speed)
                    - (config.maximum_move_distance_slow + extra_slow_speed),
            );
        }

        if config.layer_start_bp_radius > layer_idx
            && config.recommended_min_radius(layer_idx - 1)
                < config.get_radius(
                    elem.effective_radius_height as usize + 1,
                    elem.elephant_foot_increases,
                )
        {
            // Can guarantee an elephant foot radius increase.
            if ceiled_parent_radius
                == volumes.ceil_radius_xy(
                    config.get_radius(
                        parent_state.effective_radius_height as usize + 1,
                        parent_state.elephant_foot_increases + 1.,
                    ),
                    parent_state.use_min_xy_dist,
                )
            {
                extra_speed += config.bp_radius_increase_per_layer as CoordT;
            } else {
                extra_slow_speed += (config.bp_radius_increase_per_layer as CoordT).min(
                    config.maximum_move_distance - (config.maximum_move_distance_slow + extra_slow_speed),
                );
            }
        }

        let fast_speed = config.maximum_move_distance + extra_speed;
        let slow_speed = config.maximum_move_distance_slow + extra_speed + extra_slow_speed;

        let mut offset_slow = Polygons::new();
        let mut offset_fast = Polygons::new();

        let mut add = false;
        let mut bypass_merge = false;
        // Aliases for better readability, matching upstream.
        const INCREASE_RADIUS: bool = true;
        const NO_ERROR: bool = true;
        const USE_MIN_RADIUS: bool = true;
        const MOVE: bool = true;

        // Determine in which order configurations are checked; the check stops as
        // soon as a valid area is found.
        let mut order: Vec<AreaIncreaseSettings> = Vec::new();
        fn insert_setting(order: &mut Vec<AreaIncreaseSettings>, settings: AreaIncreaseSettings, back: bool) {
            if !order.contains(&settings) {
                if back {
                    order.push(settings);
                } else {
                    order.insert(0, settings);
                }
            }
        }

        let parent_moved_slow = elem.last_area_increase.increase_speed < config.maximum_move_distance;
        let avoidance_speed_mismatch = parent_moved_slow && elem.last_area_increase.ty != AvoidanceType::Slow;
        if elem.last_area_increase.move_
            && elem.last_area_increase.no_error
            && elem.can_use_safe_radius
            && !mergelayer
            && !avoidance_speed_mismatch
            && (elem.distance_to_top as usize >= config.tip_layers || parent_moved_slow)
        {
            // Assume that the avoidance type that was best for the parent is best
            // here too. Makes this function about 7% faster.
            let speed = if elem.last_area_increase.increase_speed < config.maximum_move_distance {
                slow_speed
            } else {
                fast_speed
            };
            insert_setting(
                &mut order,
                AreaIncreaseSettings::new(
                    elem.last_area_increase.ty,
                    speed,
                    INCREASE_RADIUS,
                    elem.last_area_increase.no_error,
                    !USE_MIN_RADIUS,
                    elem.last_area_increase.move_,
                ),
                true,
            );
            insert_setting(
                &mut order,
                AreaIncreaseSettings::new(
                    elem.last_area_increase.ty,
                    speed,
                    !INCREASE_RADIUS,
                    elem.last_area_increase.no_error,
                    !USE_MIN_RADIUS,
                    elem.last_area_increase.move_,
                ),
                true,
            );
        }
        // A branch may still go through a hole, so a check has to be done whether
        // the hole was already passed and the regular avoidance can be used.
        if !elem.can_use_safe_radius {
            // If the radius until which it is always increased can not be
            // guaranteed, move fast. This is to avoid holes smaller than the real
            // branch radius. It does not guarantee the avoidance of such holes, but
            // ensures they are avoided if possible.
            // Did we go through the hole?
            insert_setting(
                &mut order,
                AreaIncreaseSettings::new(
                    AvoidanceType::Slow,
                    slow_speed,
                    INCREASE_RADIUS,
                    NO_ERROR,
                    !USE_MIN_RADIUS,
                    !MOVE,
                ),
                true,
            );
            // In many cases the definition of a hole is overly restrictive, so to
            // avoid unnecessary fast movement in the tip it is ignored there for a
            // bit. This CAN cause a branch to go through a hole it otherwise may
            // have avoided.
            if (elem.distance_to_top as usize) < round_up_divide(config.tip_layers as CoordT, 2) {
                insert_setting(
                    &mut order,
                    AreaIncreaseSettings::new(
                        AvoidanceType::Fast,
                        slow_speed,
                        INCREASE_RADIUS,
                        NO_ERROR,
                        !USE_MIN_RADIUS,
                        !MOVE,
                    ),
                    true,
                );
            }
            // Did we manage to avoid the hole?
            insert_setting(
                &mut order,
                AreaIncreaseSettings::new(
                    AvoidanceType::FastSafe,
                    fast_speed,
                    INCREASE_RADIUS,
                    NO_ERROR,
                    !USE_MIN_RADIUS,
                    !MOVE,
                ),
                true,
            );
            insert_setting(
                &mut order,
                AreaIncreaseSettings::new(
                    AvoidanceType::FastSafe,
                    fast_speed,
                    !INCREASE_RADIUS,
                    NO_ERROR,
                    !USE_MIN_RADIUS,
                    MOVE,
                ),
                true,
            );
            insert_setting(
                &mut order,
                AreaIncreaseSettings::new(
                    AvoidanceType::Fast,
                    fast_speed,
                    !INCREASE_RADIUS,
                    NO_ERROR,
                    !USE_MIN_RADIUS,
                    MOVE,
                ),
                true,
            );
        } else {
            insert_setting(
                &mut order,
                AreaIncreaseSettings::new(
                    AvoidanceType::Slow,
                    slow_speed,
                    INCREASE_RADIUS,
                    NO_ERROR,
                    !USE_MIN_RADIUS,
                    MOVE,
                ),
                true,
            );
            // While moving fast to be able to increase the radius (b) may seem
            // preferable over (a), it can cause a sudden skip in movement which
            // looks similar to a layer shift and can reduce stability. As such the
            // user setting for radius increases is only used as a friendly
            // recommendation.
            insert_setting(
                &mut order,
                AreaIncreaseSettings::new(
                    AvoidanceType::Slow,
                    slow_speed,
                    !INCREASE_RADIUS,
                    NO_ERROR,
                    !USE_MIN_RADIUS,
                    MOVE,
                ),
                true,
            );
            if (elem.distance_to_top as usize) < config.tip_layers {
                insert_setting(
                    &mut order,
                    AreaIncreaseSettings::new(
                        AvoidanceType::FastSafe,
                        slow_speed,
                        INCREASE_RADIUS,
                        NO_ERROR,
                        !USE_MIN_RADIUS,
                        MOVE,
                    ),
                    true,
                );
            }
            insert_setting(
                &mut order,
                AreaIncreaseSettings::new(
                    AvoidanceType::FastSafe,
                    fast_speed,
                    INCREASE_RADIUS,
                    NO_ERROR,
                    !USE_MIN_RADIUS,
                    MOVE,
                ),
                true,
            );
            insert_setting(
                &mut order,
                AreaIncreaseSettings::new(
                    AvoidanceType::FastSafe,
                    fast_speed,
                    !INCREASE_RADIUS,
                    NO_ERROR,
                    !USE_MIN_RADIUS,
                    MOVE,
                ),
                true,
            );
        }

        if elem.use_min_xy_dist {
            // If the branch currently has to use `min_xy_dist`, check whether the
            // configuration would also be valid with the regular `xy_distance`
            // before checking with `use_min_radius`. Only happens when the support
            // distance priority is "z overrides xy".
            let mut new_order: Vec<AreaIncreaseSettings> = Vec::new();
            for settings in &order {
                new_order.push(*settings);
                new_order.push(AreaIncreaseSettings::new(
                    settings.ty,
                    settings.increase_speed,
                    settings.increase_radius,
                    settings.no_error,
                    USE_MIN_RADIUS,
                    settings.move_,
                ));
            }
            order = new_order;
        }
        if elem.to_buildplate
            || (elem.to_model_gracious && {
                let placeable = volumes.get_placeable_areas(radius, layer_idx);
                intersection(&parent_influence_area, &placeable, ApplySafetyOffset::No).is_empty()
            })
        {
            // Error case. It is normal that a new area can not be found at some
            // point in time if layer 0 can not be reached, i.e. the branch has to
            // connect with the model.
            insert_setting(
                &mut order,
                AreaIncreaseSettings::new(
                    AvoidanceType::Fast,
                    fast_speed,
                    !INCREASE_RADIUS,
                    !NO_ERROR,
                    elem.use_min_xy_dist,
                    MOVE,
                ),
                true,
            );
        }
        if elem.distance_to_top < elem.dont_move_until && elem.can_use_safe_radius {
            // Only do not move when holes would be avoided in every case, i.e. when
            // already in a no-hole avoidance with the regular xy distance.
            insert_setting(
                &mut order,
                AreaIncreaseSettings::new(
                    AvoidanceType::Slow,
                    0,
                    INCREASE_RADIUS,
                    NO_ERROR,
                    !USE_MIN_RADIUS,
                    !MOVE,
                ),
                false,
            );
        }

        let mut inc_wo_collision = Polygons::new();
        // Check whether it is faster to calculate the area increased with the fast
        // speed independently from the slow area, or whether time could be saved by
        // reusing the slow area to calculate the fast one. Calculated by comparing
        // the steps saved when calculating independently with the saved steps when
        // not.
        let offset_independant_faster = radius / safe_movement_distance
            - i64::from(config.maximum_move_distance + extra_speed < radius + safe_movement_distance)
            > round_up_divide(
                extra_speed + extra_slow_speed + config.maximum_move_distance_slow,
                safe_movement_distance,
            ) as i64;
        for settings in &order {
            if settings.move_ {
                if offset_slow.is_empty()
                    && (settings.increase_speed == slow_speed || !offset_independant_faster)
                {
                    // Offsetting in 2 steps makes the offset area rounder, preventing
                    // (rounding) errors created by too pointy areas.
                    offset_slow = safe_offset_inc(
                        &parent_influence_area,
                        extra_speed + extra_slow_speed + config.maximum_move_distance_slow,
                        &wall_restriction,
                        safe_movement_distance,
                        if offset_independant_faster {
                            safe_movement_distance + radius
                        } else {
                            0
                        },
                        2,
                    );
                }
                if offset_fast.is_empty() && settings.increase_speed != slow_speed {
                    if offset_independant_faster {
                        offset_fast = safe_offset_inc(
                            &parent_influence_area,
                            extra_speed + config.maximum_move_distance,
                            &wall_restriction,
                            safe_movement_distance,
                            safe_movement_distance + radius,
                            1,
                        );
                    } else {
                        let delta_slow_fast = config.maximum_move_distance
                            - (config.maximum_move_distance_slow + extra_slow_speed);
                        offset_fast = safe_offset_inc(
                            &offset_slow,
                            delta_slow_fast,
                            &wall_restriction,
                            safe_movement_distance,
                            safe_movement_distance + radius,
                            1,
                        );
                    }
                }
            }
            inc_wo_collision.clear();
            let result = if !settings.no_error {
                // ERROR CASE. If the area becomes, for whatever reason, something
                // that Clipper sees as a line, offset would stop working, so ensure
                // that even if it would wrongly be a line it still actually has an
                // area that can be increased.
                let lines_offset = offset_polylines(
                    &to_polylines(&parent_influence_area),
                    scale_(0.005) as f32,
                    JoinType::Miter,
                    1.2,
                    EndType::OpenButt,
                );
                let base_error_area = union_two(&parent_influence_area, &lines_offset);
                let r = increase_single_area(
                    volumes,
                    config,
                    settings,
                    layer_idx,
                    &parent_state,
                    &parent_influence_area,
                    &base_error_area,
                    &mut to_bp_data,
                    &mut to_model_data,
                    &mut inc_wo_collision,
                    ((config.maximum_move_distance + extra_speed) as f64 * 1.5) as CoordT,
                    mergelayer,
                );
                // Upstream logs "Influence area could not be increased!" with the
                // full element dump here.
                r.map(|mut s| {
                    s.lost = true;
                    s
                })
            } else {
                increase_single_area(
                    volumes,
                    config,
                    settings,
                    layer_idx,
                    &parent_state,
                    &parent_influence_area,
                    if settings.increase_speed == slow_speed {
                        &offset_slow
                    } else {
                        &offset_fast
                    },
                    &mut to_bp_data,
                    &mut to_model_data,
                    &mut inc_wo_collision,
                    0,
                    mergelayer,
                )
            };

            if let Some(result) = result {
                elem = result;
                radius = support_element_collision_radius(config, &elem);
                elem.last_area_increase = *settings;
                add = true;
                // Do not merge if the branch should not move, or if the priority has
                // to be to get farther away from the model.
                bypass_merge = !settings.move_
                    || (settings.use_min_distance && (elem.distance_to_top as usize) < config.tip_layers);
                if settings.move_ {
                    elem.dont_move_until = 0;
                } else {
                    elem.result_on_layer = parent_state.result_on_layer;
                }

                elem.can_use_safe_radius = settings.ty != AvoidanceType::Fast;

                if !settings.use_min_distance {
                    elem.use_min_xy_dist = false;
                }
                break;
            }
        }

        if add {
            // The union seems useless, but some rounding errors somewhere can cause
            // `to_bp_data` to be slightly bigger than it should be.
            debug_assert!(
                !inc_wo_collision.is_empty() || !to_bp_data.is_empty() || !to_model_data.is_empty()
            );
            let coll = volumes
                .get_collision(radius, layer_idx - 1, elem.use_min_xy_dist)
                .clone();
            let max_influence_area = safe_union(
                &diff_clipped(&inc_wo_collision, &coll, ApplySafetyOffset::No),
                &safe_union(&to_bp_data, &to_model_data),
            );
            let merging_area = &mut merging_areas[merging_area_idx];
            merging_area.state = elem.clone();
            debug_assert!(!max_influence_area.is_empty());
            merging_area.set_bbox(&get_extents_polygons(&max_influence_area));
            merging_area.areas.influence_areas = max_influence_area;
            if !bypass_merge {
                if elem.to_buildplate {
                    merging_area.areas.to_bp_areas = std::mem::take(&mut to_bp_data);
                }
                if config.support_rests_on_model {
                    merging_area.areas.to_model_areas = std::mem::take(&mut to_model_data);
                }
            }
        } else {
            // If the bottom most point of a branch is set, later functions will
            // assume that the position is valid and ignore it. But as branches
            // connecting with the model that are too small have to be culled, the
            // bottom most point has to be *not* set. A point can be set on the top
            // most tip layer (maybe more if it should not move for a few layers).
            let parent = &mut layer_elements[parent_idx];
            parent.state.result_on_layer_reset();
            parent.state.to_model_gracious = false;
            parent.state.verylost = true;
        }
    }
}

// ---------------------------------------------------------------------------
// Merging influence areas
// ---------------------------------------------------------------------------

/// `merge_support_element_states(first, second, next_position, layer_idx, config)`.
pub fn merge_support_element_states(
    first: &SupportElementState,
    second: &SupportElementState,
    next_position: Point,
    layer_idx: LayerIndex,
    config: &TreeSupportSettings,
) -> SupportElementState {
    let mut out = SupportElementState {
        next_position,
        layer_idx,
        use_min_xy_dist: first.use_min_xy_dist || second.use_min_xy_dist,
        supports_roof: first.supports_roof || second.supports_roof,
        dont_move_until: first.dont_move_until.max(second.dont_move_until),
        can_use_safe_radius: first.can_use_safe_radius || second.can_use_safe_radius,
        missing_roof_layers: first.missing_roof_layers.min(second.missing_roof_layers),
        skip_ovalisation: false,
        effective_radius_height: first.effective_radius_height.max(second.effective_radius_height),
        distance_to_top: first.distance_to_top.max(second.distance_to_top),
        to_buildplate: first.to_buildplate && second.to_buildplate,
        // Valid, as gracious is never merged with non-gracious.
        to_model_gracious: first.to_model_gracious && second.to_model_gracious,
        elephant_foot_increases: 0.,
        ..Default::default()
    };
    if first.target_height > second.target_height {
        out.target_height = first.target_height;
        out.target_position = first.target_position;
    } else {
        out.target_height = second.target_height;
        out.target_position = second.target_position;
    }

    if config.bp_radius_increase_per_layer > 0. {
        let foot_increase_radius = (support_element_collision_radius(config, second)
            .max(support_element_collision_radius(config, first))
            - support_element_collision_radius(config, &out))
        .abs();
        // `elephant_foot_increases` has to be recalculated: when a smaller tree with
        // a larger `elephant_foot_increases` merges with a larger branch, the value
        // may have to be lower, as otherwise the radius suddenly increases. This
        // often results in a non-integer value.
        out.elephant_foot_increases = foot_increase_radius as f64
            / (config.bp_radius_increase_per_layer - config.branch_radius_increase_per_layer);
    }

    // Set the last settings to the best out of both parents. If this is wrong it
    // only causes a small performance penalty instead of weird behaviour.
    out.last_area_increase = AreaIncreaseSettings::new(
        first.last_area_increase.ty.min(second.last_area_increase.ty),
        first
            .last_area_increase
            .increase_speed
            .min(second.last_area_increase.increase_speed),
        first.last_area_increase.increase_radius || second.last_area_increase.increase_radius,
        first.last_area_increase.no_error || second.last_area_increase.no_error,
        first.last_area_increase.use_min_distance && second.last_area_increase.use_min_distance,
        first.last_area_increase.move_ || second.last_area_increase.move_,
    );

    out
}

/// The `intersect_small_with_bigger` lambda of
/// [`merge_influence_areas_two_elements`].
fn intersect_small_with_bigger(
    config: &TreeSupportSettings,
    real_radius_delta: CoordT,
    smaller_collision_radius: CoordT,
    collision: &Polygons,
    small: &Polygons,
    bigger: &Polygons,
) -> Polygons {
    intersection(
        &safe_offset_inc(
            small,
            real_radius_delta,
            collision,
            // `- 3` avoids possible rounding errors.
            2 * (config.xy_distance + smaller_collision_radius - 3),
            0,
            0,
        ),
        bigger,
        ApplySafetyOffset::No,
    )
}

/// `merge_influence_areas_two_elements(volumes, config, layer_idx, dst, src)`.
///
/// Merges `src` into `dst` if the two branches may be merged at all, returning
/// whether the merge happened. On success `src`'s areas and parents are cleared.
///
/// The `TREES_MERGE_RATHER_LATER` alternative (an unfiltered `intersection` for
/// the overlap test, followed by a re-computation) is not defined upstream, so
/// only the live branch is ported.
pub fn merge_influence_areas_two_elements(
    volumes: &mut TreeModelVolumes,
    config: &TreeSupportSettings,
    layer_idx: LayerIndex,
    dst: &mut SupportElementMerging,
    src: &mut SupportElementMerging,
) -> bool {
    // Don't merge a gracious with a non-gracious area, as bad placement could
    // negatively impact the reliability of the whole subtree.
    let merging_gracious_and_non_gracious = dst.state.to_model_gracious != src.state.to_model_gracious;
    // Could cause some issues with the increase of one area, as it is assumed that
    // if the smaller is increased by the delta to the larger it is engulfed by it
    // already. But because a different collision may be removed from the circles
    // generated in the branch drawing, this assumption could be wrong.
    let merging_min_and_regular_xy = dst.state.use_min_xy_dist != src.state.use_min_xy_dist;

    if merging_gracious_and_non_gracious || merging_min_and_regular_xy {
        return false;
    }

    let dst_radius_bigger = support_element_collision_radius(config, &dst.state)
        > support_element_collision_radius(config, &src.state);
    let real_radius_delta = {
        let (smaller, bigger) = if dst_radius_bigger {
            (&*src, &*dst)
        } else {
            (&*dst, &*src)
        };
        (support_element_radius(config, &bigger.state) - support_element_radius(config, &smaller.state)).abs()
    };
    {
        // Testing intersection of bounding boxes. Expand the smaller radius branch
        // bounding box to match `intersect_small_with_bigger` below. Because that
        // applies a rounded offset, a snug offset of the bounding box is
        // sufficient; with a mitered offset the expansion would have to account for
        // the mitered extension of the sharp corners.
        let (smaller, bigger) = if dst_radius_bigger {
            (&*src, &*dst)
        } else {
            (&*dst, &*src)
        };
        let d = Point::new(real_radius_delta, real_radius_delta);
        let smaller_bbox = BoundingBox::from_min_max(smaller.bbox().min - d, smaller.bbox().max + d);
        if !smaller_bbox.overlap(bigger.bbox()) {
            return false;
        }
    }

    // Accumulator of a radius increase of a "to model" branch by merging in a
    // "to build plate" branch.
    let mut increased_to_model_radius: CoordT = 0;
    let merging_to_bp = dst.state.to_buildplate && src.state.to_buildplate;
    if !merging_to_bp {
        // Get the real radius increase, as the user does not care for the collision
        // model.
        if dst.state.to_buildplate != src.state.to_buildplate {
            // Merging a "to build plate" branch with a "to model" branch. Don't
            // allow merging a thick "to build plate" branch into a thinner
            // "to model" branch.
            let rdst = support_element_radius(config, &dst.state);
            let rsrc = support_element_radius(config, &src.state);
            if dst.state.to_buildplate {
                if rsrc < rdst {
                    increased_to_model_radius = src.state.increased_to_model_radius + rdst - rsrc;
                }
            } else if rsrc > rdst {
                increased_to_model_radius = dst.state.increased_to_model_radius + rsrc - rdst;
            }
            if increased_to_model_radius > config.max_to_model_radius_increase {
                return false;
            }
        }
        // If a merge could place a stable branch on unstable ground, would increase
        // the radius further than allowed when merging "to model" and "to build
        // plate" trees, or would merge to model before it is even known they will
        // be drawn, the merge is skipped.
        if !dst.state.supports_roof
            && !src.state.supports_roof
            && (src.state.distance_to_top.max(dst.state.distance_to_top) as usize) < config.min_dtt_to_model
        {
            return false;
        }
    }

    {
        // The area of the bigger radius is used to ensure correct placement
        // regarding the relevant avoidance, so if that changed an invalid area may
        // be created.
        let (smaller, bigger) = if dst_radius_bigger {
            (&*src, &*dst)
        } else {
            (&*dst, &*src)
        };
        if !bigger.state.can_use_safe_radius && smaller.state.can_use_safe_radius {
            return false;
        }
    }

    // The bigger radius is used to verify that the area is still valid after the
    // increase with the delta. If there were a point where the big influence area
    // could be valid with `can_use_safe_radius`, the element would already be
    // `can_use_safe_radius`. The smaller radius, which gets increased by delta, may
    // reach into the area where `use_min_xy_dist` is no longer required.
    let use_min_radius = {
        let (smaller, bigger) = if dst_radius_bigger {
            (&*src, &*dst)
        } else {
            (&*dst, &*src)
        };
        bigger.state.use_min_xy_dist && smaller.state.use_min_xy_dist
    };

    // The idea is that the influence area with the smaller collision radius is
    // increased by the radius difference. If this area intersects the influence
    // area of the larger collision radius, a branch (of the larger collision
    // radius) placed in this intersection has already engulfed the branch of the
    // smaller collision radius. Because of this a merge may happen even if the
    // influence areas (which represent possible centre points of branches) do not
    // intersect yet. Remember that collision radius <= real radius, as otherwise
    // this assumption would be false.
    let smaller_collision_radius = {
        let smaller = if dst_radius_bigger { &*src } else { &*dst };
        support_element_collision_radius(config, &smaller.state)
    };
    let collision = volumes
        .get_collision(smaller_collision_radius, layer_idx - 1, use_min_radius)
        .clone();

    let (smaller_areas, bigger_areas) = if dst_radius_bigger {
        (&src.areas, &dst.areas)
    } else {
        (&dst.areas, &src.areas)
    };

    let mut intersect = intersect_small_with_bigger(
        config,
        real_radius_delta,
        smaller_collision_radius,
        &collision,
        if merging_to_bp {
            &smaller_areas.to_bp_areas
        } else {
            &smaller_areas.to_model_areas
        },
        if merging_to_bp {
            &bigger_areas.to_bp_areas
        } else {
            &bigger_areas.to_model_areas
        },
    );

    let tiny = tiny_area_threshold();
    // Do not use `empty()` as a line is not empty, but for this use case it very
    // well may be (and would be one layer down, as union does not keep lines).
    // Check if the overlap is large enough; small areas tend to attract rounding
    // errors in Clipper.
    if area_polygons(&intersect) <= tiny {
        return false;
    }

    // Upstream: "While 0.025 was guessed as enough, i did not have reason to change it."
    if area_polygons(&offset_jt(
        &intersect,
        scale_(-0.025) as f32,
        JoinType::Miter,
        1.2,
    )) <= tiny
    {
        return false;
    }

    // Do the actual merge now that the branches are confirmed to be able to
    // intersect. Calculate which point is closest to the point of the last merge
    // (or the tip centre if no merge above it has happened); used at the end to
    // estimate where to best place the branch on the bottom most layer.
    let new_pos = move_inside_if_outside(&intersect, dst.state.next_position);

    let mut new_state = merge_support_element_states(&dst.state, &src.state, new_pos, layer_idx - 1, config);
    new_state.increased_to_model_radius = if increased_to_model_radius == 0 {
        // `increased_to_model_radius` was not set yet: propagate the maximum.
        dst.state
            .increased_to_model_radius
            .max(src.state.increased_to_model_radius)
    } else {
        increased_to_model_radius
    };

    // Union with `intersect` rather than nothing, due to some rounding errors.
    let influence_areas = safe_union(
        &intersect_small_with_bigger(
            config,
            real_radius_delta,
            smaller_collision_radius,
            &collision,
            &smaller_areas.influence_areas,
            &bigger_areas.influence_areas,
        ),
        &intersect,
    );

    let mut to_model_areas = Polygons::new();
    if merging_to_bp && config.support_rests_on_model {
        to_model_areas = if new_state.to_model_gracious {
            safe_union(
                &intersect_small_with_bigger(
                    config,
                    real_radius_delta,
                    smaller_collision_radius,
                    &collision,
                    &smaller_areas.to_model_areas,
                    &bigger_areas.to_model_areas,
                ),
                &intersect,
            )
        } else {
            influence_areas.clone()
        };
    }

    let src_parents = std::mem::take(&mut src.parents);
    dst.parents.extend(src_parents);
    dst.state = new_state;
    dst.areas.influence_areas = influence_areas;
    dst.areas.to_bp_areas.clear();
    dst.areas.to_model_areas.clear();
    if merging_to_bp {
        dst.areas.to_bp_areas = std::mem::take(&mut intersect);
        if config.support_rests_on_model {
            dst.areas.to_model_areas = to_model_areas;
        }
    } else {
        dst.areas.to_model_areas = std::mem::take(&mut intersect);
    }
    // Update the bounding box.
    let mut bbox = get_extents_polygons(&dst.areas.influence_areas);
    bbox.merge_bbox(&get_extents_polygons(&dst.areas.to_bp_areas));
    bbox.merge_bbox(&get_extents_polygons(&dst.areas.to_model_areas));
    dst.set_bbox(&bbox);
    // Clear the source data.
    src.areas.clear();
    src.parents.clear();
    true
}

/// Calls [`merge_influence_areas_two_elements`] on two distinct indices of the
/// same slice.
fn merge_two(
    volumes: &mut TreeModelVolumes,
    config: &TreeSupportSettings,
    layer_idx: LayerIndex,
    areas: &mut [SupportElementMerging],
    dst_idx: usize,
    src_idx: usize,
) -> bool {
    debug_assert_ne!(dst_idx, src_idx);
    let (lo, hi) = if dst_idx < src_idx {
        (dst_idx, src_idx)
    } else {
        (src_idx, dst_idx)
    };
    let (a, b) = areas.split_at_mut(hi);
    let (dst, src) = if dst_idx < src_idx {
        (&mut a[lo], &mut b[0])
    } else {
        (&mut b[0], &mut a[lo])
    };
    merge_influence_areas_two_elements(volumes, config, layer_idx, dst, src)
}

// ---------------------------------------------------------------------------
// AABB ordering
// ---------------------------------------------------------------------------

/// The reordering half of `AABBTreeIndirect::Tree<2, coord_t>::build_modify_input`.
///
/// `merge_influence_areas` builds an AABB tree over the influence areas purely to
/// get the elements sorted so that spatially close elements end up in adjacent
/// buckets; the tree nodes themselves are never queried afterwards. Only the
/// in-place reordering is ported, so no AABB tree type is needed. The split
/// dimension and the quickselect partition follow upstream exactly, because the
/// resulting order decides which branches get merged first.
///
/// (There is no crate-level `AABBTreeIndirect` port; see the module doc.)
fn aabb_order_recursive(input: &mut [SupportElementMerging], left: usize, right: usize) {
    debug_assert!(left <= right);
    if left == right {
        return;
    }
    // Calculate the bounding box of the input.
    let mut bbox = *input[left].bbox();
    for item in input.iter().take(right + 1).skip(left + 1) {
        bbox.merge_bbox(item.bbox());
    }
    // `bbox.diagonal().maxCoeff(&dimension)`: Eigen returns the *first* index that
    // attains the maximum, so ties go to x.
    let diag = bbox.max - bbox.min;
    let dimension = usize::from(diag.y > diag.x);

    // Partition the input into left / right pieces of the same length to produce a
    // balanced tree.
    let center = (left + right) / 2;
    aabb_partition_input(input, dimension, left, right, center);
    aabb_order_recursive(input, left, center);
    aabb_order_recursive(input, center + 1, right);
}

#[inline]
fn centroid_coord(e: &SupportElementMerging, dimension: usize) -> CoordT {
    let c = e.centroid();
    if dimension == 0 {
        c.x
    } else {
        c.y
    }
}

/// `AABBTreeIndirect::Tree::partition_input`: quickselect at `k` along `dimension`.
fn aabb_partition_input(
    input: &mut [SupportElementMerging],
    dimension: usize,
    mut left: usize,
    mut right: usize,
    k: usize,
) {
    while left < right {
        let center = (left + right) / 2;
        let pivot: CoordT;
        {
            // Bubble sort input[left], input[center], input[right] so that the
            // median of the three ends up in input[center].
            let mut left_value = centroid_coord(&input[left], dimension);
            let mut center_value = centroid_coord(&input[center], dimension);
            let mut right_value = centroid_coord(&input[right], dimension);
            if left_value > center_value {
                input.swap(left, center);
                std::mem::swap(&mut left_value, &mut center_value);
            }
            if left_value > right_value {
                input.swap(left, right);
                right_value = left_value;
            }
            if center_value > right_value {
                input.swap(center, right);
                center_value = right_value;
            }
            pivot = center_value;
        }
        if right <= left + 2 {
            // The <left, right> interval is already sorted.
            break;
        }
        let mut i = left;
        let mut j = right - 1;
        input.swap(center, j);
        // Partition the set based on the pivot.
        loop {
            // Skip left points that are already at correct positions. The search
            // certainly stops at position (right - 1), which stores the pivot.
            loop {
                i += 1;
                if centroid_coord(&input[i], dimension) >= pivot {
                    break;
                }
            }
            // Skip right points that are already at correct positions.
            loop {
                j -= 1;
                if !(centroid_coord(&input[j], dimension) > pivot && i < j) {
                    break;
                }
            }
            if i >= j {
                break;
            }
            input.swap(i, j);
        }
        // Restore the pivot to the centre of the sequence.
        input.swap(i, right - 1);
        // Which side is the kth element on?
        if k < i {
            right = i - 1;
        } else if k == i {
            // The sequence is partitioned, the kth element is at its place.
            break;
        } else {
            left = i + 1;
        }
    }
}

// ---------------------------------------------------------------------------
// merge_influence_areas
// ---------------------------------------------------------------------------

/// `merge_influence_areas_leaves(volumes, config, layer_idx, dst_begin, dst_end)`.
///
/// Merging at the lowest level of the AABB tree: everything against everything,
/// O(n^2). Returns the new end index of the range.
fn merge_influence_areas_leaves(
    volumes: &mut TreeModelVolumes,
    config: &TreeSupportSettings,
    layer_idx: LayerIndex,
    areas: &mut [SupportElementMerging],
    dst_begin: usize,
    mut dst_end: usize,
) -> usize {
    debug_assert!(dst_begin < dst_end);
    let mut i = dst_begin;
    while i + 1 < dst_end {
        let mut merged = false;
        let mut j = i + 1;
        while j != dst_end {
            if merge_two(volumes, config, layer_idx, areas, i, j) {
                // i was merged with j, j is empty.
                dst_end -= 1;
                if j != dst_end {
                    areas.swap(j, dst_end);
                }
                merged = true;
                break;
            }
            j += 1;
        }
        if !merged {
            i += 1;
        }
    }
    dst_end
}

/// `merge_influence_areas_two_sets(volumes, config, layer_idx, dst_begin, dst_end, src_begin, src_end)`.
///
/// Merges the `src` range into the `dst` range. Areas of `src` do not overlap
/// each other, and neither do areas of `dst`. The storage from `dst_begin` to
/// `src_end` is reserved for the merging operation; `src` follows `dst`.
#[allow(clippy::too_many_arguments)]
fn merge_influence_areas_two_sets(
    volumes: &mut TreeModelVolumes,
    config: &TreeSupportSettings,
    layer_idx: LayerIndex,
    areas: &mut [SupportElementMerging],
    dst_begin: usize,
    mut dst_end: usize,
    mut src_begin: usize,
    src_end: usize,
) -> usize {
    debug_assert!(src_begin < src_end);
    debug_assert!(dst_begin < dst_end);
    debug_assert!(dst_end <= src_begin);
    let mut src = src_begin;
    while src != src_end {
        let mut dst = dst_begin;
        let mut merged: Option<usize> = None;
        while dst != dst_end {
            if merge_two(volumes, config, layer_idx, areas, dst, src) {
                merged = Some(dst);
                dst += 1;
                if src != src_begin {
                    // Compactify src.
                    areas.swap(src, src_begin);
                }
                src_begin += 1;
                break;
            }
            dst += 1;
        }
        if let Some(merged) = merged {
            while dst != dst_end {
                if merge_two(volumes, config, layer_idx, areas, merged, dst) {
                    // Compactify dst.
                    dst_end -= 1;
                    if dst != dst_end {
                        areas.swap(dst, dst_end);
                    }
                } else {
                    dst += 1;
                }
            }
        }
        src += 1;
    }
    // Compactify src elements that were not merged with dst to the end of dst.
    debug_assert!(dst_end <= src_begin);
    if dst_end == src_begin {
        dst_end = src_end;
    } else {
        while src_begin != src_end {
            areas.swap(dst_end, src_begin);
            dst_end += 1;
            src_begin += 1;
        }
    }

    dst_end
}

/// `merge_influence_areas(volumes, config, layer_idx, influence_areas, throw_on_cancel)`.
///
/// Merges the influence areas of one layer where they overlap, using the same
/// divide-and-conquer schedule as upstream over an AABB ordering of the input.
///
/// # Upstream quirk preserved
///
/// The initial bucket size depends on `tbb::this_task_arena::max_concurrency()`,
/// so upstream's *result*, not just its speed, depends on the number of hardware
/// threads: a different bucket size changes which branches are offered for
/// merging first, and merging is order dependent. `rayon::current_num_threads()`
/// stands in for the TBB call to reproduce that, even though the merge loops
/// themselves run sequentially here (see the module doc on parallelism).
///
/// The function also never *shrinks* `influence_areas`: merging compacts the
/// survivors to the front of each bucket and leaves the merged-away elements
/// behind with their areas and parents cleared. `create_layer_pathing`'s
/// `reduced_by_merging = count_before_merge > influence_areas.size()` is
/// therefore always false, so `merge_every_x_layers` keeps growing towards
/// `max_merge_every_x_layers` — which is itself 0 at the default scaling (see
/// [`create_layer_pathing`]), leaving merging enabled on every layer. Both
/// quirks are reproduced; the emptied elements are skipped by the
/// `! elem.areas.influence_areas.empty()` test in the caller.
pub fn merge_influence_areas(
    volumes: &mut TreeModelVolumes,
    config: &TreeSupportSettings,
    layer_idx: LayerIndex,
    influence_areas: &mut [SupportElementMerging],
) {
    let input_size = influence_areas.len();
    if input_size == 0 {
        return;
    }

    // Merging by divide and conquer. The majority of the time is consumed by
    // Clipper polygon operations; intersection is accelerated by bounding boxes.
    // Sorting the input into an AABB tree helps to perform most of the
    // intersections in the first iterations, thus reducing computation when
    // merging larger subtrees.
    aabb_order_recursive(influence_areas, 0, input_size - 1);

    // Prepare the initial buckets as ranges of influence areas. The initial buckets
    // contain a power of 2 influence areas to follow the branching of the AABB tree.
    let mut buckets: Vec<(usize, usize)> = Vec::new();
    let num_buckets_initial;
    {
        let num_threads = rayon::current_num_threads().max(1);
        // 4 buckets per thread if possible,
        let num_buckets_min = (input_size + 2) / 4;
        // 2 buckets per thread otherwise.
        let num_buckets_max = input_size / 2;
        num_buckets_initial = if num_buckets_min >= num_threads {
            num_buckets_min
        } else {
            num_buckets_max
        };
        let bucket_size = if num_buckets_min >= num_threads { 4 } else { 2 };
        let mut it = 0usize;
        buckets.reserve(num_buckets_initial + 1);
        for _ in 0..num_buckets_initial {
            buckets.push((it, it + bucket_size));
            it += bucket_size;
        }
        let it_end = input_size;
        if buckets.is_empty() {
            // `input_size < 2`: nothing can be merged.
            return;
        }
        if buckets.last().unwrap().1 >= it_end {
            // The last bucket is smaller than `bucket_size` but bigger than size 1.
            let last = buckets.last_mut().unwrap();
            last.1 = last.1.min(it_end);
        } else {
            // The last bucket is size 1, it will not be merged in the first iteration.
            debug_assert_eq!(it + 1, it_end);
            buckets.push((it, it_end));
        }
    }

    // 1st merge iteration: merge one with each other.
    for bucket in buckets.iter_mut().take(num_buckets_initial) {
        bucket.1 =
            merge_influence_areas_leaves(volumes, config, layer_idx, influence_areas, bucket.0, bucket.1);
    }

    // Further merge iterations, merging one AABB subtree with another one,
    // hopefully minimizing intersections between the elements of each subtree.
    while buckets.len() > 1 {
        for idx in 0..buckets.len() / 2 {
            let bucket_pair_idx = idx * 2;
            let (d0, d1) = buckets[bucket_pair_idx];
            let (s0, s1) = buckets[bucket_pair_idx + 1];
            buckets[bucket_pair_idx].1 =
                merge_influence_areas_two_sets(volumes, config, layer_idx, influence_areas, d0, d1, s0, s1);
        }
        // Remove odd buckets, which were merged into even buckets.
        let new_size = buckets.len().div_ceil(2);
        for i in 1..new_size {
            buckets[i] = buckets[i * 2];
        }
        buckets.truncate(new_size);
    }
}

// ---------------------------------------------------------------------------
// create_layer_pathing
// ---------------------------------------------------------------------------

/// `create_layer_pathing(volumes, config, move_bounds, throw_on_cancel)`.
///
/// Propagates the influence areas downwards one layer at a time and merges
/// overlapping ones.
///
/// # Upstream quirk preserved
///
/// `max_merge_every_x_layers` divides bare integer constants by *scaled*
/// distances (`5000 / maximum_move_distance` and friends), so with the default
/// 1e-6 scaling factor every term truncates to 0 and merging happens on every
/// layer. Reproduced verbatim — the intent ("at least one merge per 3 mm height,
/// 50 layers, 1 mm slow movement or 5 mm fast movement, whatever is lowest") is
/// unreachable as written. Pinned by
/// `max_merge_every_x_layers_collapses_to_zero_at_the_default_scale`.
pub fn create_layer_pathing(
    volumes: &mut TreeModelVolumes,
    config: &TreeSupportSettings,
    move_bounds: &mut [SupportElements],
) {
    let mut last_merge_layer_idx = move_bounds.len() as LayerIndex;
    let mut new_element = false;
    let tiny = tiny_area_threshold();

    let max_merge_every_x_layers = (5000 / config.maximum_move_distance.max(100))
        .min(1000 / config.maximum_move_distance_slow.max(20))
        .min(3000 / config.layer_height)
        .max(0) as usize;
    let mut merge_every_x_layers: usize = 1;

    // Calculate the influence areas for each layer below (top down). This is done by
    // first increasing the influence area by the allowed movement distance and
    // merging them with other influence areas if possible.
    for layer_idx in (1..move_bounds.len()).rev() {
        if move_bounds[layer_idx].is_empty() {
            continue;
        }
        // Merging is expensive and only parallelized to a max speedup of 2. As such
        // it may be useful in some cases to only merge every few layers to improve
        // performance.
        let had_new_element = new_element;
        let merge_this_layer = had_new_element
            || (last_merge_layer_idx - layer_idx as LayerIndex) as usize >= merge_every_x_layers;
        if had_new_element {
            merge_every_x_layers = 1;
        }

        // ### Increase the influence areas by the allowed movement distance.
        let mut influence_areas: Vec<SupportElementMerging> =
            Vec::with_capacity(move_bounds[layer_idx].len());
        #[allow(clippy::needless_range_loop)]
        for element_idx in 0..move_bounds[layer_idx].len() {
            debug_assert!(!move_bounds[layer_idx][element_idx].influence_area.is_empty());
            influence_areas.push(SupportElementMerging::new(
                move_bounds[layer_idx][element_idx].state.clone(),
                vec![element_idx as i32],
            ));
        }
        {
            let (below, above) = move_bounds.split_at_mut(layer_idx);
            let _ = &below;
            increase_areas_one_layer(
                volumes,
                config,
                &mut influence_areas,
                layer_idx as LayerIndex,
                &mut above[0],
                merge_this_layer,
            );
        }

        // Place already fully constructed elements into the output and remove them
        // from `influence_areas`.
        {
            let mut kept: Vec<SupportElementMerging> = Vec::with_capacity(influence_areas.len());
            for mut elem in influence_areas.drain(..) {
                if elem.areas.influence_areas.is_empty() {
                    // This area was removed completely due to collisions.
                    continue;
                }
                if elem.areas.to_bp_areas.is_empty() && elem.areas.to_model_areas.is_empty() {
                    // Upstream logs "Insert Error of Influence area bypass" when the
                    // area is below the tiny threshold; the area is inserted anyway.
                    let _ = area_polygons(&elem.areas.influence_areas) < tiny;
                    // Move the area to the output.
                    let state = elem.state.clone();
                    let parents = std::mem::take(&mut elem.parents);
                    let area = std::mem::take(&mut elem.areas.influence_areas);
                    move_bounds[layer_idx - 1].push(SupportElement::with_parents(state, parents, area));
                    continue;
                }
                // Keep the area.
                kept.push(elem);
            }
            influence_areas = kept;
        }

        new_element = !move_bounds[layer_idx - 1].is_empty();
        if merge_this_layer {
            let mut reduced_by_merging = false;
            let count_before_merge = influence_areas.len();
            if count_before_merge > 1 {
                // ### Calculate which influence areas overlap and merge them into a
                // new influence area (simplified: an intersection of influence areas
                // that have such an intersection).
                merge_influence_areas(volumes, config, layer_idx as LayerIndex, &mut influence_areas);
                reduced_by_merging = count_before_merge > influence_areas.len();
            }
            last_merge_layer_idx = layer_idx as LayerIndex;
            if !reduced_by_merging && !had_new_element {
                merge_every_x_layers = max_merge_every_x_layers.min(merge_every_x_layers + 1);
            }
        }

        // Save the calculated elements to the output.
        for mut elem in influence_areas {
            if !elem.areas.influence_areas.is_empty() {
                let new_area = safe_union_one(&elem.areas.influence_areas);
                // Upstream logs "Insert Error of Influence area" when the merged area
                // is below the tiny threshold; the area is inserted anyway.
                let _ = area_polygons(&new_area) < tiny;
                let state = elem.state.clone();
                let parents = std::mem::take(&mut elem.parents);
                move_bounds[layer_idx - 1].push(SupportElement::with_parents(state, parents, new_area));
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Node creation
// ---------------------------------------------------------------------------

/// `set_points_on_areas(elem, layer_above)`.
///
/// Sets `result_on_layer` for all parents of `elem` based on the branch centre
/// point of the current layer, and marks them as reached from a valid child.
pub fn set_points_on_areas(
    elem_state: &SupportElementState,
    parents: &[i32],
    layer_above: Option<&mut SupportElements>,
) {
    debug_assert!(!elem_state.deleted);
    debug_assert!(layer_above.is_some() || parents.is_empty());

    if !elem_state.result_on_layer_is_set() {
        // Upstream: "Uninitialized support element. A branch may be missing."
        return;
    }

    if let Some(layer_above) = layer_above {
        for &next_elem_idx in parents {
            debug_assert!(next_elem_idx >= 0);
            let next_elem = &mut layer_above[next_elem_idx as usize];
            debug_assert!(!next_elem.state.deleted);
            // If the value was set somewhere else it is kept. This happens when a
            // branch tries not to move after being unable to create a roof.
            if !next_elem.state.result_on_layer_is_set() {
                // `move_inside` has edge cases, so do NOT use `Polygons::inside` to
                // confirm a correct move (the error with distance 0 is <= 1). It is
                // not required to check how far this moved a point, as it can be
                // larger than `maximum_move_distance`; while that seems like a
                // problem it may for example occur after merges.
                next_elem.state.result_on_layer =
                    move_inside_if_outside(&next_elem.influence_area, elem_state.result_on_layer);
                // Not recursive, because then the number of layers would be
                // restricted by the stack size.
            }
            // Mark the parent element as accessed from a valid child element.
            next_elem.state.marked = true;
        }
    }
}

/// `set_to_model_contact_simple(elem)`.
pub fn set_to_model_contact_simple(elem: &mut SupportElement) {
    let best = move_inside_if_outside(&elem.influence_area, elem.state.next_position);
    elem.state.result_on_layer = best;
}

/// `set_to_model_contact_to_model_gracious(volumes, config, move_bounds, first_elem, throw_on_cancel)`.
///
/// Finds the best point to connect to the model and sets `result_on_layer` of the
/// relevant `SupportElement` accordingly. `first_elem` is addressed by
/// `(layer_idx, elem_idx)` because the walk moves up through `move_bounds`.
pub fn set_to_model_contact_to_model_gracious(
    volumes: &mut TreeModelVolumes,
    config: &TreeSupportSettings,
    move_bounds: &mut [SupportElements],
    first_layer_idx: usize,
    first_elem_idx: usize,
) {
    let mut last_successfull: Option<(usize, usize)> = None;

    // Check for every layer upwards, up to the point where this influence area was
    // created (either by initial insert or merge), whether the branch could be
    // placed on it, and the highest such layer index.
    {
        let mut layer_check = first_layer_idx;
        let mut elem_idx = first_elem_idx;
        loop {
            let radius = support_element_collision_radius(config, &move_bounds[layer_check][elem_idx].state);
            let placeable = volumes.get_placeable_areas(radius, layer_check as LayerIndex);
            if intersection(
                &move_bounds[layer_check][elem_idx].influence_area,
                &placeable,
                ApplySafetyOffset::No,
            )
            .is_empty()
            {
                break;
            }
            debug_assert_eq!(
                move_bounds[layer_check][elem_idx].state.layer_idx,
                layer_check as LayerIndex
            );
            debug_assert!(!move_bounds[layer_check][elem_idx].state.deleted);
            debug_assert!(move_bounds[layer_check][elem_idx].state.to_model_gracious);
            last_successfull = Some((layer_check, elem_idx));
            if move_bounds[layer_check][elem_idx].parents.len() != 1 {
                // Reached a merge point.
                break;
            }
            let parent = move_bounds[layer_check][elem_idx].parents[0] as usize;
            layer_check += 1;
            if layer_check >= move_bounds.len() || parent >= move_bounds[layer_check].len() {
                break;
            }
            elem_idx = parent;
        }
    }

    match last_successfull {
        None => {
            // Could not find a valid placement even though it should exist.
            // Upstream: "Could not fine valid placement on model! Just placing it
            // down anyway. Could cause floating branches."
            let elem = &mut move_bounds[first_layer_idx][first_elem_idx];
            elem.state.to_model_gracious = false;
            set_to_model_contact_simple(elem);
        }
        Some((last_layer, last_idx)) => {
            // Found a gracious area above `first_elem`. Remove everything below
            // `last_successfull_layer`.
            let mut parent_layer_idx = first_layer_idx;
            let mut elem_idx = first_elem_idx;
            while (parent_layer_idx, elem_idx) != (last_layer, last_idx) {
                debug_assert!(!move_bounds[parent_layer_idx][elem_idx].state.deleted);
                move_bounds[parent_layer_idx][elem_idx].state.deleted = true;
                let parent = move_bounds[parent_layer_idx][elem_idx].parents[0] as usize;
                parent_layer_idx += 1;
                elem_idx = parent;
            }
            // Guess a point inside the influence area in which the branch will be
            // placed.
            let elem = &mut move_bounds[last_layer][last_idx];
            elem.state.result_on_layer =
                move_inside_if_outside(&elem.influence_area, elem.state.next_position);
        }
    }
}

/// `remove_deleted_elements(move_bounds)`.
///
/// Removes the elements marked as "deleted" and updates the parent indices of the
/// layer below. This is the only place that compacts a layer, so parent indices
/// stay valid everywhere else (see the module doc on the ownership model).
pub fn remove_deleted_elements(move_bounds: &mut [SupportElements]) {
    let mut map_parents: Vec<i32> = Vec::new();
    let mut map_current: Vec<i32> = Vec::new();
    for layer_idx in (0..move_bounds.len()).rev() {
        let layer = &mut move_bounds[layer_idx];
        map_current.clear();
        let mut i: usize = 0;
        while i < layer.len() {
            if layer[i].state.deleted {
                if map_current.is_empty() {
                    // Initialize with the identity map.
                    map_current = (0..layer.len() as i32).collect();
                }
                // Delete all "deleted" elements from the end of the layer vector.
                while i < layer.len() && layer.last().unwrap().state.deleted {
                    layer.pop();
                    // Mark as deleted in the map.
                    map_current[layer.len()] = -1;
                }
                debug_assert!(i == layer.len() || i + 1 < layer.len());
                if i + 1 < layer.len() {
                    let moved = layer.pop().unwrap();
                    layer[i] = moved;
                    // Mark the current element as deleted.
                    map_current[i] = -1;
                    // Mark the moved element as moved to index i.
                    map_current[layer.len()] = i as i32;
                }
            } else {
                // The current element is not deleted: update its parent indices.
                if !map_parents.is_empty() {
                    for parent_idx in &mut layer[i].parents {
                        *parent_idx = map_parents[*parent_idx as usize];
                    }
                }
                i += 1;
            }
        }
        std::mem::swap(&mut map_current, &mut map_parents);
    }
}

/// `create_nodes_from_area(volumes, config, move_bounds, throw_on_cancel)`.
///
/// Sets the `result_on_layer` point for all influence areas, deletes the branches
/// that could not be placed and compacts the arena afterwards.
pub fn create_nodes_from_area(
    volumes: &mut TreeModelVolumes,
    config: &TreeSupportSettings,
    move_bounds: &mut [SupportElements],
) {
    if move_bounds.is_empty() {
        return;
    }
    // Initialize the points on layer 0 with a "random" point in the influence area.
    // The point is chosen based on an inaccurate estimate of where the branches will
    // split into two, but every point inside the influence area would produce a
    // valid result.
    {
        let (first, rest) = move_bounds.split_at_mut(1);
        if let Some(layer_above) = rest.first_mut() {
            for elem in layer_above.iter_mut() {
                elem.state.marked = false;
            }
        }
        for init in first[0].iter_mut() {
            init.state.result_on_layer =
                move_inside_if_outside(&init.influence_area, init.state.next_position);
            // Also set the parent nodes, as these will be required for the first
            // iteration of the loop below, and mark the parent nodes.
            set_points_on_areas(&init.state, &init.parents, rest.first_mut());
        }
    }

    for layer_idx in 1..move_bounds.len() {
        if layer_idx + 1 < move_bounds.len() {
            for elem in move_bounds[layer_idx + 1].iter_mut() {
                elem.state.marked = false;
            }
        }
        for i in 0..move_bounds[layer_idx].len() {
            debug_assert!(!move_bounds[layer_idx][i].state.deleted);
            debug_assert_eq!(move_bounds[layer_idx][i].state.layer_idx, layer_idx as LayerIndex);
            // Check if the resulting centre point is not yet set.
            if !move_bounds[layer_idx][i].state.result_on_layer_is_set() {
                let state = move_bounds[layer_idx][i].state.clone();
                if state.to_buildplate
                    || ((state.distance_to_top as usize) < config.min_dtt_to_model && !state.supports_roof)
                {
                    // Upstream warns "Uninitialized support element! A branch could
                    // be missing or exist partially." when `to_buildplate`.
                    //
                    // The parents do not need to be removed yet, as they will have a
                    // lower dtt and also no `result_on_layer` set.
                    move_bounds[layer_idx][i].state.deleted = true;
                } else {
                    // Set the point where the branch will be placed on the model.
                    if state.to_model_gracious {
                        set_to_model_contact_to_model_gracious(volumes, config, move_bounds, layer_idx, i);
                    } else {
                        set_to_model_contact_simple(&mut move_bounds[layer_idx][i]);
                    }
                }
            }
            {
                let elem = &mut move_bounds[layer_idx][i];
                if !elem.state.deleted
                    && !elem.state.marked
                    && elem.state.target_height == layer_idx as LayerIndex
                {
                    // Just a tip surface with no supporting element.
                    elem.state.deleted = true;
                }
            }
            let (lower, upper) = move_bounds.split_at_mut(layer_idx + 1);
            let elem = &lower[layer_idx][i];
            if elem.state.deleted {
                if let Some(layer_above) = upper.first_mut() {
                    for &parent_idx in &elem.parents {
                        // When the roof was not able to generate downwards far
                        // enough, the top elements may not have moved and have
                        // `result_on_layer` already set. As this branch needs to be
                        // removed, all parents' `result_on_layer` have to be
                        // invalidated.
                        layer_above[parent_idx as usize].state.result_on_layer_reset();
                    }
                }
            } else {
                // The element is valid: set the points in the layer above and mark
                // the parent nodes.
                set_points_on_areas(&elem.state, &elem.parents, upper.first_mut());
            }
        }
    }

    remove_deleted_elements(move_bounds);
}

// ---------------------------------------------------------------------------
// Branch meshing
// ---------------------------------------------------------------------------

#[inline]
fn to_vertex(v: Vec3f) -> Vertex {
    Vertex {
        x: v.x,
        y: v.y,
        z: v.z,
    }
}

#[inline]
fn from_vertex(v: Vertex) -> Vec3f {
    Vec3f::new(v.x, v.y, v.z)
}

/// `triangulate_fan<flip_normals>(its, ifan, ibegin, iend)`.
pub fn triangulate_fan(its: &mut IndexedTriangleSet, flip_normals: bool, ifan: i32, ibegin: i32, iend: i32) {
    // At least 3 vertices, increasing order.
    debug_assert!(ibegin + 3 <= iend);
    debug_assert!(ibegin >= 0 && iend as usize <= its.vertices.len());
    debug_assert!(ifan >= 0 && (ifan as usize) < its.vertices.len());
    let num_faces = (iend - ibegin) as usize;
    its.indices.reserve(num_faces);
    let mut u = iend - 1;
    let mut v = ibegin;
    while v < iend {
        if flip_normals {
            its.indices.push([ifan, u, v]);
        } else {
            its.indices.push([ifan, v, u]);
        }
        u = v;
        v += 1;
    }
    its.properties.resize(its.indices.len(), FaceProperty::default());
}

/// `triangulate_strip(its, ibegin1, iend1, ibegin2, iend2)`.
pub fn triangulate_strip(its: &mut IndexedTriangleSet, ibegin1: i32, iend1: i32, ibegin2: i32, iend2: i32) {
    // At least 3 vertices, increasing order.
    debug_assert!(ibegin1 + 3 <= iend1);
    debug_assert!(ibegin1 >= 0 && iend1 as usize <= its.vertices.len());
    debug_assert!(ibegin2 + 3 <= iend2);
    debug_assert!(ibegin2 >= 0 && iend2 as usize <= its.vertices.len());
    let mut n1 = iend1 - ibegin1;
    let mut n2 = iend2 - ibegin2;
    its.indices.reserve((n1 + n2) as usize);

    // For the first vertex of the 1st strip, find the closest vertex on the 2nd strip.
    let mut istart2 = ibegin2;
    {
        let p1 = from_vertex(its.vertices[ibegin1 as usize]);
        let mut d2min = f32::MAX;
        for i in ibegin2..iend2 {
            let p2 = from_vertex(its.vertices[i as usize]);
            let d2 = (p2 - p1).squared_norm();
            if d2 < d2min {
                d2min = d2;
                istart2 = i;
            }
        }
    }

    // Now triangulate the strip zig-zag fashion, always taking the shortest
    // connection if possible.
    let mut u = ibegin1;
    let mut v = istart2;
    while n1 > 0 || n2 > 0 {
        let mut u2 = u;
        let mut v2 = v;
        let update_u2 = |u2: &mut i32| {
            *u2 = u + 1;
            if *u2 == iend1 {
                *u2 = ibegin1;
            }
        };
        let update_v2 = |v2: &mut i32| {
            *v2 = v + 1;
            if *v2 == iend2 {
                *v2 = ibegin2;
            }
        };
        let take_first = if n1 == 0 {
            update_v2(&mut v2);
            false
        } else if n2 == 0 {
            update_u2(&mut u2);
            true
        } else {
            update_u2(&mut u2);
            update_v2(&mut v2);
            let l1 = (from_vertex(its.vertices[u2 as usize]) - from_vertex(its.vertices[v as usize]))
                .squared_norm();
            let l2 = (from_vertex(its.vertices[v2 as usize]) - from_vertex(its.vertices[u as usize]))
                .squared_norm();
            l1 < l2
        };
        if take_first {
            its.indices.push([u, u2, v]);
            n1 -= 1;
            u = u2;
        } else {
            its.indices.push([u, v2, v]);
            n2 -= 1;
            v = v2;
        }
    }
    its.properties.resize(its.indices.len(), FaceProperty::default());
}

/// `discretize_circle(center, normal, radius, eps, pts)`.
///
/// Discretizes a 3D circle, appending to `pts` and returning the index range of
/// the added points.
pub fn discretize_circle(
    center: Vec3f,
    normal: Vec3f,
    radius: f32,
    eps: f32,
    pts: &mut Vec<Vertex>,
) -> (i32, i32) {
    // Calculate the discretization step and the number of steps.
    let mut angle_step = 2. * (1. - eps / radius).acos();
    let nsteps = (2. * std::f32::consts::PI / angle_step).ceil() as i32;
    angle_step = 2. * std::f32::consts::PI / nsteps as f32;

    // Prepare a coordinate system for the circle plane.
    let mut x = normal.cross(Vec3f::new(0., -1., 0.)).normalized();
    let mut y = normal.cross(x).normalized();

    // Discretize the circle.
    let begin = pts.len() as i32;
    pts.reserve(nsteps.max(0) as usize);
    let mut angle = 0f32;
    x *= radius;
    y *= radius;
    for _ in 0..nsteps {
        pts.push(to_vertex(center + x * angle.cos() + y * angle.sin()));
        angle += angle_step;
    }
    (begin, pts.len() as i32)
}

/// `extrude_branch(path, config, slicing_params, move_bounds, result)`.
///
/// Sweeps a sphere along the branch axis, producing a closed tube capped by half
/// spheres. Returns the Z span of the generated mesh.
pub fn extrude_branch(
    path: &[SupportElementState],
    config: &TreeSupportSettings,
    slicing_params: &SlicingParameters,
    result: &mut IndexedTriangleSet,
) -> (f32, f32) {
    debug_assert!(path.len() >= 2);
    const EPS: f32 = 0.015;
    let mut prev_strip = (0i32, 0i32);
    let mut zmin = 0f32;
    let mut zmax = 0f32;

    for ipath in 1..path.len() {
        let prev = &path[ipath - 1];
        let current = &path[ipath];
        debug_assert_eq!(prev.layer_idx + 1, current.layer_idx);
        let p1 = unscaled_point_3d(
            prev.result_on_layer,
            layer_z(slicing_params, config, prev.layer_idx as usize),
        );
        let p2 = unscaled_point_3d(
            current.result_on_layer,
            layer_z(slicing_params, config, current.layer_idx as usize),
        );
        let v1 = (p2 - p1).normalized();
        if ipath == 1 {
            let nprev = v1;
            // Extrude the bottom half sphere.
            let radius = unscale(support_element_radius(config, prev)) as f32;
            let mut angle_step = 2. * (1. - EPS / radius).acos();
            let nsteps = (std::f32::consts::PI / (2. * angle_step)).ceil() as i32;
            angle_step = std::f32::consts::PI / (2. * nsteps as f32);
            let ifan = result.vertices.len() as i32;
            result
                .vertices
                .push(to_vertex((p1 - nprev * radius as f64).cast::<f32>()));
            zmin = result.vertices.last().unwrap().z;
            let mut angle = angle_step;
            for i in 1..nsteps {
                let strip = discretize_circle(
                    (p1 - nprev * (radius as f64 * angle.cos() as f64)).cast::<f32>(),
                    nprev.cast::<f32>(),
                    radius * angle.sin(),
                    EPS,
                    &mut result.vertices,
                );
                if i == 1 {
                    triangulate_fan(result, false, ifan, strip.0, strip.1);
                } else {
                    triangulate_strip(result, prev_strip.0, prev_strip.1, strip.0, strip.1);
                }
                prev_strip = strip;
                angle += angle_step;
            }
        }
        if ipath + 1 == path.len() {
            // End of the tube: extrude the top half sphere.
            let ncurrent = v1;
            let radius = unscale(support_element_radius(config, current)) as f32;
            let mut angle_step = 2. * (1. - EPS / radius).acos();
            let nsteps = (std::f32::consts::PI / (2. * angle_step)).ceil() as i32;
            angle_step = std::f32::consts::PI / (2. * nsteps as f32);
            let mut angle = std::f32::consts::FRAC_PI_2;
            for _ in 0..nsteps {
                let strip = discretize_circle(
                    (p2 + ncurrent * (radius as f64 * angle.cos() as f64)).cast::<f32>(),
                    ncurrent.cast::<f32>(),
                    radius * angle.sin(),
                    EPS,
                    &mut result.vertices,
                );
                triangulate_strip(result, prev_strip.0, prev_strip.1, strip.0, strip.1);
                prev_strip = strip;
                angle -= angle_step;
            }
            let ifan = result.vertices.len() as i32;
            result
                .vertices
                .push(to_vertex((p2 + ncurrent * radius as f64).cast::<f32>()));
            zmax = result.vertices.last().unwrap().z;
            triangulate_fan(result, true, ifan, prev_strip.0, prev_strip.1);
        } else {
            let next = &path[ipath + 1];
            debug_assert_eq!(current.layer_idx + 1, next.layer_idx);
            let p3 = unscaled_point_3d(
                next.result_on_layer,
                layer_z(slicing_params, config, next.layer_idx as usize),
            );
            let v2 = (p3 - p2).normalized();
            let ncurrent = (v1 + v2).normalized();
            let radius = unscale(support_element_radius(config, current)) as f32;
            let strip = discretize_circle(
                p2.cast::<f32>(),
                ncurrent.cast::<f32>(),
                radius,
                EPS,
                &mut result.vertices,
            );
            triangulate_strip(result, prev_strip.0, prev_strip.1, strip.0, strip.1);
            prev_strip = strip;
        }
    }

    (zmin, zmax)
}

/// `to_3d(unscaled<double>(pt), z)`.
#[inline]
fn unscaled_point_3d(pt: Point, z: f64) -> Vec3d {
    Vec3d::new(unscale(pt.x), unscale(pt.y), z)
}

// ---------------------------------------------------------------------------
// organic_smooth_branches_avoid_collisions
// ---------------------------------------------------------------------------

/// A stand-in for `AABBTreeLines::squared_distance_to_indexed_lines`, over the
/// unscaled 2D collision outline of one layer.
///
/// There is no crate-level `AABBTreeLines` port (see the module doc), and the
/// tree is used here purely as an accelerator, so this is a linear scan with the
/// *same* return contract: it starts from `max_sqr_dist` and only lowers it on a
/// strictly closer line, so
///
/// * when nothing is within `max_sqr_dist` it returns `max_sqr_dist` unchanged
///   and leaves `hit_point_out` untouched — exactly what
///   `squared_distance_to_indexed_primitives_recursive` does, and what the caller
///   relies on (`collision_depth` then comes out as 0 and is ignored);
/// * on a tie the *first* line wins, which upstream resolves in AABB traversal
///   order instead. A tie means two lines at the very same distance, so the hit
///   point is the same distance away either way.
fn squared_distance_to_lines(lines: &[(Vec2d, Vec2d)], point: Vec2d, max_sqr_dist: f64) -> (f64, Vec2d) {
    let mut up_sqr_d = max_sqr_dist;
    let mut hit = Vec2d::new(0., 0.);
    for (a, b) in lines {
        let ab = *b - *a;
        let l2 = ab.squared_norm();
        let c = if l2 <= 0. {
            *a
        } else {
            let t = ((point - *a).dot(ab) / l2).clamp(0., 1.);
            *a + ab * t
        };
        let d2 = (point - c).squared_norm();
        if d2 < up_sqr_d {
            up_sqr_d = d2;
            hit = c;
        }
    }
    (up_sqr_d, hit)
}

/// `LayerCollisionCache`.
#[derive(Default, Clone)]
struct LayerCollisionCache {
    min_element_radius: Option<CoordT>,
    collision_radius: CoordT,
    lines: Vec<(Vec2d, Vec2d)>,
}

impl LayerCollisionCache {
    #[inline]
    fn is_empty(&self) -> bool {
        self.lines.is_empty()
    }
}

/// `CollisionSphere`.
struct CollisionSphere {
    /// `(layer_idx, index within layer)` of the element this sphere belongs to;
    /// upstream keeps a `const SupportElement&`.
    layer_idx: LayerIndex,
    num_parents: usize,
    parents: Vec<i32>,
    element_below_id: i32,
    locked: bool,
    radius: f32,
    /// Current position, nudged away from the collision.
    position: Vec3f,
    /// Previous position, for Laplacian smoothing.
    prev_position: Vec3f,
    last_collision: Vec3f,
    last_collision_depth: f64,
    /// Minimum Z for which the sphere collision will be evaluated. Limited by the
    /// minimum sloping angle and by the bottom of the tree.
    min_z: f32,
    /// Maximum Z for which the sphere collision will be evaluated. Limited by the
    /// minimum sloping angle and by the tip of the current branch.
    max_z: f32,
    layer_begin: u32,
    layer_end: u32,
}

/// `organic_smooth_branches_avoid_collisions(print_object, volumes, config, move_bounds, elements_with_link_down, linear_data_layers, throw_on_cancel)`.
///
/// The `TREE_SUPPORT_ORGANIC_NUDGE_NEW` version: per-layer line sets of the
/// object collision are used to nudge the branch centre spheres away from the
/// object, interleaved with Laplacian smoothing along the branch.
///
/// `elements_with_link_down` is `(layer_idx, elem_idx, link_down)` here rather
/// than a raw `SupportElement*`; `linear_data_layers[l]` is the offset of layer
/// `l` in that flat array, exactly as upstream.
#[allow(clippy::too_many_arguments)]
pub fn organic_smooth_branches_avoid_collisions(
    slicing_params: &SlicingParameters,
    volumes: &TreeModelVolumes,
    config: &TreeSupportSettings,
    move_bounds: &mut [SupportElements],
    elements_with_link_down: &[(usize, usize, i32)],
    linear_data_layers: &[usize],
) {
    let mut layer_collision_cache: Vec<LayerCollisionCache> = Vec::new();
    for &(layer_idx, elem_idx, _) in elements_with_link_down {
        let num_layers = layer_idx + 1;
        if num_layers > layer_collision_cache.len() {
            layer_collision_cache.resize(num_layers, LayerCollisionCache::default());
        }
        let r = support_element_radius(config, &move_bounds[layer_idx][elem_idx].state);
        let l = &mut layer_collision_cache[layer_idx];
        l.min_element_radius = Some(match l.min_element_radius {
            Some(m) => m.min(r),
            None => r,
        });
    }

    #[allow(clippy::needless_range_loop)]
    for layer_idx in 0..layer_collision_cache.len() {
        if layer_collision_cache[layer_idx].min_element_radius.is_none() {
            layer_collision_cache[layer_idx].min_element_radius = Some(0);
            continue;
        }
        // Upstream FIXME, preserved: the minimum element radius is overwritten
        // with 0 right after it was computed, so the lower bound lookup below
        // always asks for radius 0.
        layer_collision_cache[layer_idx].min_element_radius = Some(0);
        let res = volumes.get_collision_lower_bound_area(layer_idx as LayerIndex, 0);
        let (radius, polys) = match res {
            Some((r, p)) => (r, p.clone()),
            None => continue,
        };
        let l = &mut layer_collision_cache[layer_idx];
        l.collision_radius = radius;
        let alines = to_lines_polygons(&polys);
        l.lines.reserve(alines.len());
        for line in &alines {
            l.lines.push((
                Vec2d::new(unscale(line.a.x), unscale(line.a.y)),
                Vec2d::new(unscale(line.b.x), unscale(line.b.y)),
            ));
        }
    }

    let mut collision_spheres: Vec<CollisionSphere> = Vec::with_capacity(elements_with_link_down.len());
    for &(layer_idx, elem_idx, link_down) in elements_with_link_down {
        let state = &move_bounds[layer_idx][elem_idx].state;
        let parents = move_bounds[layer_idx][elem_idx].parents.clone();
        let position = Vec3f::new(
            unscale(state.result_on_layer.x) as f32,
            unscale(state.result_on_layer.y) as f32,
            layer_z(slicing_params, config, layer_idx) as f32,
        );
        let min_z = if link_down != -1 {
            let offset_below = linear_data_layers[layer_idx - 1];
            collision_spheres[offset_below + link_down as usize].min_z
        } else {
            position.z
        };
        collision_spheres.push(CollisionSphere {
            layer_idx: layer_idx as LayerIndex,
            num_parents: parents.len(),
            parents,
            element_below_id: link_down,
            locked: move_bounds[layer_idx][elem_idx].parents.is_empty() || (link_down == -1 && layer_idx > 0),
            radius: unscale(support_element_radius(config, state)) as f32,
            position,
            prev_position: position,
            last_collision: Vec3f::new(0., 0., 0.),
            last_collision_depth: 0.,
            min_z,
            max_z: f32::MAX,
            layer_begin: 0,
            layer_end: 0,
        });
    }

    // Update max_z by propagating max_z from the tips of the branches.
    for collision_sphere_id in (0..collision_spheres.len()).rev() {
        if collision_spheres[collision_sphere_id].num_parents == 0 {
            // Tip.
            collision_spheres[collision_sphere_id].max_z = collision_spheres[collision_sphere_id].position.z;
        } else {
            // Below the tip.
            let layer_idx = collision_spheres[collision_sphere_id].layer_idx as usize;
            let offset_above = linear_data_layers[layer_idx + 1];
            let parents = collision_spheres[collision_sphere_id].parents.clone();
            for iparent in parents {
                let parent_z = collision_spheres[offset_above + iparent as usize].max_z;
                collision_spheres[collision_sphere_id].max_z =
                    collision_spheres[collision_sphere_id].max_z.min(parent_z);
            }
        }
    }

    // Update min_z / max_z to limit the search Z span of a given sphere for
    // collision detection.
    for cs in &mut collision_spheres {
        // Upstream FIXME, preserved: limit the collision span by the tree slope.
        cs.min_z = cs.min_z.max(cs.position.z - cs.radius);
        cs.max_z = cs.max_z.min(cs.position.z + cs.radius);
        cs.layer_begin = cs
            .layer_idx
            .min(layer_idx_ceil(slicing_params, config, cs.min_z as f64))
            .max(0) as u32;
        cs.layer_end = (layer_collision_cache.len() as LayerIndex)
            .min(
                cs.layer_idx
                    .max(layer_idx_floor(slicing_params, config, cs.max_z as f64))
                    + 1,
            )
            .max(0) as u32;
    }

    const COLLISION_EXTRA_GAP: f64 = 0.1;
    const MAX_NUDGE_COLLISION_AVOIDANCE: f64 = 0.5;
    const MAX_NUDGE_SMOOTHING: f64 = 0.2;
    const NUM_ITER: usize = 100;
    for _iter in 0..NUM_ITER {
        // Back up the previous position before Laplacian smoothing.
        for cs in &mut collision_spheres {
            cs.prev_position = cs.position;
        }
        let mut num_moved: usize = 0;
        for collision_sphere_id in 0..collision_spheres.len() {
            if collision_spheres[collision_sphere_id].locked {
                continue;
            }
            // Calculate the collision of multiple 2D layers against a collision sphere.
            collision_spheres[collision_sphere_id].last_collision_depth = -f64::MAX;
            let (layer_begin, layer_end, radius, layer_idx, position) = {
                let cs = &collision_spheres[collision_sphere_id];
                (cs.layer_begin, cs.layer_end, cs.radius, cs.layer_idx, cs.position)
            };
            for layer_id in layer_begin..layer_end {
                let dz = (layer_id as f64 - layer_idx as f64) * slicing_params.layer_height;
                let r2 = sqr(radius as f64) - sqr(dz);
                if r2 <= 0. {
                    continue;
                }
                let item = &layer_collision_cache[layer_id as usize];
                if item.is_empty() {
                    continue;
                }
                let (d2, hit_point) = squared_distance_to_lines(
                    &item.lines,
                    Vec2d::new(position.x as f64, position.y as f64),
                    r2,
                );
                let dist = d2.sqrt();
                if dist >= 0. {
                    let collision_depth = r2.sqrt() - dist;
                    let cs = &mut collision_spheres[collision_sphere_id];
                    if collision_depth > cs.last_collision_depth {
                        cs.last_collision_depth = collision_depth;
                        cs.last_collision = Vec3f::new(
                            hit_point.x as f32,
                            hit_point.y as f32,
                            layer_z(slicing_params, config, layer_id as usize) as f32,
                        );
                    }
                }
            }
            {
                let cs = &mut collision_spheres[collision_sphere_id];
                if cs.last_collision_depth > 0. {
                    // A collision was detected: nudge the circle centre away from it.
                    if cs.last_collision_depth > EPSILON {
                        // A little bit of hysteresis to detect the end.
                        num_moved += 1;
                    }
                    // `std::min(std::max(0., x), MAX)`: not `clamp`, which
                    // propagates NaN where `max`/`min` fold it to the bound.
                    #[allow(clippy::manual_clamp)]
                    let nudge_dist = (cs.last_collision_depth + COLLISION_EXTRA_GAP)
                        .max(0.)
                        .min(MAX_NUDGE_COLLISION_AVOIDANCE);
                    let delta = Vec2d::new(
                        (cs.position.x - cs.last_collision.x) as f64,
                        (cs.position.y - cs.last_collision.y) as f64,
                    );
                    let nudge_vector = delta.normalized() * nudge_dist;
                    // Upstream quirk preserved: the already scaled `nudge_vector` is
                    // multiplied by `nudge_dist` a second time, so the nudge is
                    // quadratic in the collision depth rather than linear.
                    let shift = nudge_vector * nudge_dist;
                    cs.position.x += shift.x as f32;
                    cs.position.y += shift.y as f32;
                }
            }
            // Laplacian smoothing.
            let (avg, weight) = {
                let cs = &collision_spheres[collision_sphere_id];
                let offset_above = linear_data_layers[cs.layer_idx as usize + 1];
                let mut avg = Vec2d::new(0., 0.);
                let mut weight = 0.;
                for &iparent in &cs.parents {
                    let w = cs.radius as f64;
                    let pp = collision_spheres[offset_above + iparent as usize].prev_position;
                    avg += Vec2d::new(pp.x as f64, pp.y as f64) * w;
                    weight += w;
                }
                if cs.element_below_id != -1 {
                    let offset_below = linear_data_layers[cs.layer_idx as usize - 1];
                    let w = weight;
                    let pp = collision_spheres[offset_below + cs.element_below_id as usize].prev_position;
                    avg += Vec2d::new(pp.x as f64, pp.y as f64) * w;
                    weight += w;
                }
                (avg / weight, weight)
            };
            let _ = weight;
            const SMOOTHING_FACTOR: f64 = 0.5;
            let cs = &mut collision_spheres[collision_sphere_id];
            let old_pos = Vec2d::new(cs.position.x as f64, cs.position.y as f64);
            let new_pos = old_pos * (1. - SMOOTHING_FACTOR) + avg * SMOOTHING_FACTOR;
            let shift = new_pos - old_pos;
            let nudge_dist_max = shift.norm();
            // Shift by at most 1 mm, less than the collision avoidance factor.
            // See above: `max`/`min` rather than `clamp` for the NaN behaviour.
            #[allow(clippy::manual_clamp)]
            let nudge_dist = nudge_dist_max.max(0.).min(MAX_NUDGE_SMOOTHING);
            let s = shift.normalized() * nudge_dist;
            if s.x.is_finite() && s.y.is_finite() {
                cs.position.x += s.x as f32;
                cs.position.y += s.y as f32;
            }
        }
        if num_moved == 0 {
            break;
        }
    }

    for (i, &(layer_idx, elem_idx, _)) in elements_with_link_down.iter().enumerate() {
        let p = collision_spheres[i].position;
        move_bounds[layer_idx][elem_idx].state.result_on_layer =
            Point::new(scaled(p.x as f64), scaled(p.y as f64));
    }
}

// ---------------------------------------------------------------------------
// organic_draw_branches
// ---------------------------------------------------------------------------

/// One straight run of a tree, from a bifurcation (or the root) up to the next
/// bifurcation (or a tip). `struct Branch` upstream.
struct Branch {
    /// The elements along the branch, bottom up. Upstream keeps
    /// `std::vector<const SupportElement*>`; the state is copied here because the
    /// arena is mutated while the branch is being drawn.
    path: Vec<SupportElementState>,
    has_root: bool,
    has_tip: bool,
}

/// `struct Slice`.
#[derive(Default, Clone)]
struct Slice {
    polygons: Polygons,
    bottom_contacts: Polygons,
    num_branches: usize,
}

/// `struct Tree`.
#[derive(Default)]
struct Tree {
    branches: Vec<Branch>,
    slices: Vec<Slice>,
    first_layer_id: LayerIndex,
}

/// `TreeVisitor::visit_recursive(move_bounds, start_element, out)`.
///
/// Collects the branches of one tree, marking every visited element. Upstream
/// recurses; the recursion depth is bounded by the number of bifurcations, not
/// by the number of layers, so it is kept.
fn visit_recursive(
    move_bounds: &mut [SupportElements],
    start_layer: usize,
    start_idx: usize,
    out: &mut Tree,
) {
    debug_assert!(!move_bounds[start_layer][start_idx].state.marked);
    debug_assert!(!move_bounds[start_layer][start_idx].parents.is_empty());
    // Collect elements up to a bifurcation above.
    move_bounds[start_layer][start_idx].state.marked = true;
    let root = out.branches.is_empty();
    let start_parents = move_bounds[start_layer][start_idx].parents.clone();
    // For each branch bifurcating from this point:
    for &parent in &start_parents {
        let mut branch = Branch {
            path: vec![move_bounds[start_layer][start_idx].state.clone()],
            has_root: false,
            has_tip: false,
        };
        // Traverse each branch until it branches again.
        let first_parent_layer = start_layer + 1;
        let first_parent_idx = parent as usize;
        debug_assert!(!move_bounds[first_parent_layer][first_parent_idx].state.marked);
        branch
            .path
            .push(move_bounds[first_parent_layer][first_parent_idx].state.clone());
        let first_parent_nparents = move_bounds[first_parent_layer][first_parent_idx].parents.len();
        if first_parent_nparents < 2 {
            move_bounds[first_parent_layer][first_parent_idx].state.marked = true;
        }
        let mut next_branch: Option<(usize, usize)> = None;
        if first_parent_nparents == 1 {
            let mut parent_layer = first_parent_layer;
            let mut parent_idx = first_parent_idx;
            loop {
                debug_assert!(move_bounds[parent_layer][parent_idx].state.marked);
                let next_layer = parent_layer + 1;
                let next_idx = move_bounds[parent_layer][parent_idx].parents[0] as usize;
                debug_assert!(!move_bounds[next_layer][next_idx].state.marked);
                branch.path.push(move_bounds[next_layer][next_idx].state.clone());
                if move_bounds[next_layer][next_idx].parents.len() > 1 {
                    // A branching point was reached.
                    next_branch = Some((next_layer, next_idx));
                    break;
                }
                move_bounds[next_layer][next_idx].state.marked = true;
                if move_bounds[next_layer][next_idx].parents.is_empty() {
                    // A tip was reached.
                    break;
                }
                parent_layer = next_layer;
                parent_idx = next_idx;
            }
        } else if first_parent_nparents > 1 {
            // A branching point was reached.
            next_branch = Some((first_parent_layer, first_parent_idx));
        }
        debug_assert!(branch.path.len() >= 2);
        branch.has_root = root;
        branch.has_tip = next_branch.is_none();
        out.branches.push(branch);
        if let Some((l, i)) = next_branch {
            visit_recursive(move_bounds, l, i, out);
        }
    }
}

/// `organic_draw_branches(print_object, volumes, config, move_bounds, bottom_contacts, top_contacts, interface_placer, intermediate_layers, layer_storage, throw_on_cancel)`.
///
/// Organic specific: smooths the branches, produces one cumulative mesh per
/// branch, slices it at the support layer heights and turns the result into
/// base / bottom contact layers.
///
/// The `#if 0` block that would add the top slices of a branch to the top
/// contacts is not ported — upstream disables it with the note "branch.has_tip
/// seems to not be reliable".
#[allow(clippy::too_many_arguments)]
pub fn organic_draw_branches(
    slicing_params: &SlicingParameters,
    volumes: &mut TreeModelVolumes,
    config: &TreeSupportSettings,
    move_bounds: &mut [SupportElements],
    // I/O:
    bottom_contacts: &mut Vec<Option<SupportGeneratorLayerId>>,
    top_contacts: &[Option<SupportGeneratorLayerId>],
    // Output:
    intermediate_layers: &mut Vec<Option<SupportGeneratorLayerId>>,
    layer_storage: &mut SupportGeneratorLayerStorage,
) {
    // All support elements are put into a layer independent storage to improve
    // parallelization. Upstream stores `(SupportElement*, int child)`; here the
    // element is addressed by `(layer_idx, elem_idx)`.
    let mut elements_with_link_down: Vec<(usize, usize, i32)> = Vec::new();
    let mut linear_data_layers: Vec<usize> = Vec::new();
    {
        // `map_downwards_*` maps an element of the layer above to the index of the
        // element below that links to it. Upstream sorts by pointer and does a
        // binary search; here the key is the element index in its layer, so a plain
        // `Vec<i32>` sized to the layer works and is order-independent.
        let mut map_downwards_old: Vec<i32> = Vec::new();
        let mut map_downwards_new: Vec<i32> = Vec::new();
        linear_data_layers.push(0);
        for layer_idx in 0..move_bounds.len() {
            map_downwards_new.clear();
            if layer_idx + 1 < move_bounds.len() {
                map_downwards_new.resize(move_bounds[layer_idx + 1].len(), -1);
            }
            for elem_idx in 0..move_bounds[layer_idx].len() {
                let mut child: i32 = -1;
                if layer_idx > 0 && elem_idx < map_downwards_old.len() {
                    child = map_downwards_old[elem_idx];
                }
                if layer_idx + 1 < move_bounds.len() {
                    let parents = move_bounds[layer_idx][elem_idx].parents.clone();
                    for parent_idx in parents {
                        if move_bounds[layer_idx + 1][parent_idx as usize]
                            .state
                            .result_on_layer_is_set()
                        {
                            // Only one link points to a node above from below;
                            // upstream asserts this. If it were violated, upstream's
                            // `lower_bound` would take the first entry in pointer
                            // order, so keep the first writer here.
                            if map_downwards_new[parent_idx as usize] == -1 {
                                map_downwards_new[parent_idx as usize] = elem_idx as i32;
                            }
                        }
                    }
                }
                elements_with_link_down.push((layer_idx, elem_idx, child));
            }
            std::mem::swap(&mut map_downwards_old, &mut map_downwards_new);
            linear_data_layers.push(elements_with_link_down.len());
        }
    }

    organic_smooth_branches_avoid_collisions(
        slicing_params,
        volumes,
        config,
        move_bounds,
        &elements_with_link_down,
        &linear_data_layers,
    );

    // Reduce the memory footprint. After this point only the layer finalization
    // uses `volumes`, and from that only collisions with zero radius.
    volumes.clear_all_but_object_collision();

    // Unmark all nodes.
    for elements in move_bounds.iter_mut() {
        for element in elements.iter_mut() {
            element.state.marked = false;
        }
    }

    // Traverse all nodes, generate tubes.
    let mut trees: Vec<Tree> = Vec::new();
    for layer_idx in 0..move_bounds.len().saturating_sub(1) {
        for elem_idx in 0..move_bounds[layer_idx].len() {
            if !move_bounds[layer_idx][elem_idx].state.marked
                && !move_bounds[layer_idx][elem_idx].parents.is_empty()
            {
                let mut tree = Tree {
                    first_layer_id: -1,
                    ..Default::default()
                };
                visit_recursive(move_bounds, layer_idx, elem_idx, &mut tree);
                debug_assert!(!tree.branches.is_empty());
                trees.push(tree);
            }
        }
    }

    let mesh_slicing_params = MeshSlicingParams {
        mode: SlicingMode::Positive,
        ..Default::default()
    };

    for tree in &mut trees {
        for branch_idx in 0..tree.branches.len() {
            // Triangulate the tube.
            let mut partial_mesh = IndexedTriangleSet::new(Vec::new(), Vec::new());
            let (has_root, has_tip, front_state, back_state) = {
                let branch = &tree.branches[branch_idx];
                (
                    branch.has_root,
                    branch.has_tip,
                    branch.path.first().unwrap().clone(),
                    branch.path.last().unwrap().clone(),
                )
            };
            let zspan = extrude_branch(
                &tree.branches[branch_idx].path,
                config,
                slicing_params,
                &mut partial_mesh,
            );
            let mut layer_begin = if has_root {
                front_state.layer_idx
            } else {
                front_state
                    .layer_idx
                    .min(layer_idx_ceil(slicing_params, config, zspan.0 as f64))
            };
            let mut layer_end = if has_tip {
                back_state.layer_idx
            } else {
                back_state
                    .layer_idx
                    .max(layer_idx_floor(slicing_params, config, zspan.1 as f64))
            } + 1;
            let mut slice_z: Vec<f32> = Vec::new();
            for layer_idx in layer_begin..layer_end {
                let print_z = layer_z(slicing_params, config, layer_idx.max(0) as usize);
                let bottom_z = if layer_idx > 0 {
                    layer_z(slicing_params, config, layer_idx as usize - 1)
                } else {
                    0.
                };
                slice_z.push((0.5 * (bottom_z + print_z)) as f32);
            }
            let mut slices = slice_mesh(&partial_mesh, &slice_z, &mesh_slicing_params, &|| {});
            let mut bottom_contacts_branch: Vec<Polygons> = Vec::new();
            #[allow(clippy::needless_range_loop)]
            for i in 0..slices.len() {
                let coll = volumes
                    .get_collision(0, layer_begin + i as LayerIndex, true)
                    .clone();
                slices[i] = diff_clipped(&slices[i], &coll, ApplySafetyOffset::No);
                slices[i] = intersection(
                    &slices[i],
                    std::slice::from_ref(&volumes.bed_area),
                    ApplySafetyOffset::No,
                );
            }
            let mut num_empty = 0usize;
            if slices.first().map(|s| s.is_empty()).unwrap_or(true) {
                // Some of the initial layers are empty.
                num_empty = slices.iter().position(|s| !s.is_empty()).unwrap_or(slices.len());
            } else if has_root {
                if front_state.to_model_gracious {
                    if config.settings.support_floor_layers > 0 {
                        // Upstream FIXME, preserved: one may just take the whole tree
                        // slice as the bottom interface.
                        let placeable = volumes.get_placeable_areas(0, layer_begin);
                        bottom_contacts_branch.push(intersection_clipped(
                            &slices[0],
                            &placeable,
                            ApplySafetyOffset::No,
                        ));
                    }
                } else if layer_begin > 0 {
                    // Drop down the areas that rest non-gracefully on the model, to
                    // ensure the branch actually rests on something.
                    let mut bottom_extra_slices: Vec<Polygons> = Vec::new();
                    let mut rest_support = Polygons::new();
                    let bottom_radius = support_element_radius(config, &front_state);
                    // Don't propagate further than 5 * the bottom radius. (Upstream
                    // keeps a commented-out `2 *` variant.)
                    let layers_propagate_max = (5 * bottom_radius / config.layer_height) as LayerIndex;
                    let layer_bottommost = if front_state.verylost {
                        // If the tree bottom is hanging in the air, bring it down to
                        // some surface. Upstream FIXME: the "verylost" branches
                        // should stop when crossing another support.
                        0
                    } else {
                        (layer_begin - layers_propagate_max).max(0)
                    };
                    let support_area_min_radius = std::f64::consts::PI * sqr(config.branch_radius as f64);
                    let support_area_stop = (0.2 * std::f64::consts::PI * sqr(bottom_radius as f64))
                        .max(0.5 * support_area_min_radius);
                    let mut layer_idx = layer_begin - 1;
                    while layer_idx >= layer_bottommost {
                        let coll = volumes.get_collision(0, layer_idx, false).clone();
                        let src = if rest_support.is_empty() {
                            slices[0].clone()
                        } else {
                            rest_support
                        };
                        rest_support = diff_clipped(&src, &coll, ApplySafetyOffset::No);
                        if area_polygons(&rest_support) < support_area_stop {
                            // Don't propagate a fraction of the tree contact surface.
                            break;
                        }
                        bottom_extra_slices.push(rest_support.clone());
                        layer_idx -= 1;
                    }
                    if config.settings.support_floor_layers > 0 {
                        for i in (0..bottom_extra_slices.len().saturating_sub(1)).rev() {
                            let placeable = volumes.get_placeable_areas(0, layer_begin - i as LayerIndex - 1);
                            bottom_contacts_branch.push(intersection_clipped(
                                &bottom_extra_slices[i],
                                &placeable,
                                ApplySafetyOffset::No,
                            ));
                        }
                    }
                    layer_begin -= bottom_extra_slices.len() as LayerIndex;
                    let mut prefix: Vec<Polygons> = Vec::with_capacity(bottom_extra_slices.len());
                    for polys in bottom_extra_slices.into_iter().rev() {
                        prefix.push(polys);
                    }
                    prefix.extend(slices);
                    slices = prefix;
                }
            }

            layer_begin += num_empty as LayerIndex;
            while slices.last().map(|s| s.is_empty()).unwrap_or(false) {
                slices.pop();
                layer_end -= 1;
            }
            if layer_begin < layer_end {
                let new_begin = if tree.first_layer_id == -1 {
                    layer_begin
                } else {
                    tree.first_layer_id.min(layer_begin)
                };
                let new_end = if tree.first_layer_id == -1 {
                    layer_end
                } else {
                    (tree.first_layer_id + tree.slices.len() as LayerIndex).max(layer_end)
                };
                let new_size = (new_end - new_begin) as usize;
                if tree.first_layer_id != -1 {
                    let dif = tree.first_layer_id - new_begin;
                    if dif > 0 {
                        let mut new_slices: Vec<Slice> = vec![Slice::default(); dif as usize];
                        new_slices.append(&mut tree.slices);
                        tree.slices = new_slices;
                    }
                }
                if tree.slices.len() < new_size {
                    tree.slices.resize(new_size, Slice::default());
                }
                layer_begin -= num_empty as LayerIndex;
                for i in layer_begin..layer_end {
                    let j = (i - layer_begin) as usize;
                    if !slices[j].is_empty() {
                        let dst = &mut tree.slices[(i - new_begin) as usize];
                        dst.num_branches += 1;
                        if dst.num_branches > 1 {
                            dst.polygons.append(&mut slices[j]);
                            if j < bottom_contacts_branch.len() {
                                dst.bottom_contacts.append(&mut bottom_contacts_branch[j]);
                            }
                        } else {
                            dst.polygons = std::mem::take(&mut slices[j]);
                            if j < bottom_contacts_branch.len() {
                                dst.bottom_contacts = std::mem::take(&mut bottom_contacts_branch[j]);
                            }
                        }
                    }
                }
                tree.first_layer_id = new_begin;
            }
        }
    }

    for tree in &mut trees {
        for slice in &mut tree.slices {
            if slice.num_branches > 1 {
                slice.polygons = union_(&slice.polygons);
                slice.bottom_contacts = union_(&slice.bottom_contacts);
                slice.num_branches = 1;
            }
        }
    }

    let mut num_layers = 0usize;
    for tree in &trees {
        if tree.first_layer_id >= 0 {
            num_layers = num_layers.max(tree.first_layer_id as usize + tree.slices.len());
        }
    }

    let mut slices: Vec<Slice> = vec![Slice::default(); num_layers];
    for tree in &mut trees {
        if tree.first_layer_id >= 0 {
            for i in 0..tree.slices.len() {
                let src = &mut tree.slices[i];
                if !src.polygons.is_empty() {
                    let dst = &mut slices[tree.first_layer_id as usize + i];
                    dst.num_branches += 1;
                    if dst.num_branches > 1 {
                        dst.polygons.append(&mut src.polygons);
                        dst.bottom_contacts.append(&mut src.bottom_contacts);
                    } else {
                        dst.polygons = std::mem::take(&mut src.polygons);
                        dst.bottom_contacts = std::mem::take(&mut src.bottom_contacts);
                    }
                }
            }
        }
    }

    let n = move_bounds.len().min(slices.len());
    for layer_idx in 0..n {
        let slice = &mut slices[layer_idx];
        debug_assert!(intermediate_layers
            .get(layer_idx)
            .map(|o| o.is_none())
            .unwrap_or(true));
        let mut base_layer_polygons = if slice.num_branches > 1 {
            union_(&slice.polygons)
        } else {
            std::mem::take(&mut slice.polygons)
        };
        let mut bottom_contact_polygons = if slice.num_branches > 1 {
            union_(&slice.bottom_contacts)
        } else {
            std::mem::take(&mut slice.bottom_contacts)
        };

        if !base_layer_polygons.is_empty() {
            // Most of the time in this function is spent in this union call; it can
            // take 300+ ms when a lot of areas are to be unioned.
            base_layer_polygons =
                smooth_outward_polygons(union_(&base_layer_polygons), config.support_line_width);
            // Simplify a bit, to ensure the output does not contain outrageous
            // amounts of vertices. Should not be necessary, just a precaution.
            base_layer_polygons = polygons_simplify(
                &base_layer_polygons,
                scale_(0.03).min(config.resolution as f64),
                POLYGONS_STRICTLY_SIMPLE,
            );
        }

        // Subtract the top contact layer polygons from the support base.
        if let Some(Some(top_id)) = top_contacts.get(layer_idx) {
            let top_polys = layer_storage.get(*top_id).polygons.clone();
            if !top_polys.is_empty() && !base_layer_polygons.is_empty() {
                base_layer_polygons = diff(&base_layer_polygons, &top_polys, ApplySafetyOffset::No);
                if !bottom_contact_polygons.is_empty() {
                    // Upstream FIXME, preserved: it may be better to clip the bottom
                    // contacts with the top contacts first, after they are propagated
                    // to produce interface layers.
                    bottom_contact_polygons =
                        diff(&bottom_contact_polygons, &top_polys, ApplySafetyOffset::No);
                }
            }
        }
        if !bottom_contact_polygons.is_empty() {
            base_layer_polygons = diff(
                &base_layer_polygons,
                &bottom_contact_polygons,
                ApplySafetyOffset::No,
            );
            let id = layer_allocate(
                layer_storage,
                SupportGeneratorLayerType::BottomContact,
                slicing_params,
                config,
                layer_idx,
            );
            layer_storage.get_mut(id).polygons = bottom_contact_polygons;
            if bottom_contacts.len() <= layer_idx {
                bottom_contacts.resize(layer_idx + 1, None);
            }
            bottom_contacts[layer_idx] = Some(id);
        }
        if !base_layer_polygons.is_empty() {
            let id = layer_allocate(
                layer_storage,
                SupportGeneratorLayerType::Base,
                slicing_params,
                config,
                layer_idx,
            );
            layer_storage.get_mut(id).polygons = union_(&base_layer_polygons);
            if intermediate_layers.len() <= layer_idx {
                intermediate_layers.resize(layer_idx + 1, None);
            }
            intermediate_layers[layer_idx] = Some(id);
        }
    }
}

// ---------------------------------------------------------------------------
// Driver
// ---------------------------------------------------------------------------

/// `precalculate(print, overhangs, config, object_ids, volumes, throw_on_cancel)`.
///
/// Precalculates all the avoidances that could be required, and returns the
/// topmost layer that is relevant for support.
pub fn precalculate(
    num_object_layers: usize,
    overhangs: &[Polygons],
    config: &TreeSupportSettings,
    volumes: &mut TreeModelVolumes,
) -> LayerIndex {
    // Calculate the topmost layer that is relevant for support.
    let num_raft_layers = config.raft_layers.len() as i32;
    let num_layers = num_object_layers as i32 + num_raft_layers;
    let mut max_support_layer_id = 0i32;
    for layer_id in num_raft_layers.max(1)..num_layers {
        if (layer_id as usize) < overhangs.len() && !overhangs[layer_id as usize].is_empty() {
            max_support_layer_id = layer_id;
        }
    }
    let max_layer = (max_support_layer_id - config.z_distance_top_layers as i32).max(0);
    if max_layer > 0 {
        // The actual precalculation happens in `TreeModelVolumes`.
        volumes.precalculate(config, max_layer);
    }
    max_layer
}

/// `BuildVolume::polygon()` for the print's rectangular / custom bed.
pub fn bed_polygon(print_config: &PrintConfig) -> Polygon {
    Polygon::new_scale(print_config.printable_area())
}

/// What [`generate_support_areas`] produces: the same shape as
/// [`crate::support::support_material::SupportGeneratorOutput`].
pub struct TreeSupportOutput {
    /// The `SupportLayer`s to install into `PrintObject::support_layers`.
    pub support_layers: Vec<SupportLayer>,
    /// The layer arena, kept alive for inspection and tests.
    pub storage: SupportGeneratorLayerStorage,
    /// The specs that produced `support_layers`, in order.
    pub layer_specs: Vec<SupportLayerSpec>,
    /// The final node graph, kept for inspection and tests. Empty when only a
    /// raft was produced.
    pub move_bounds: Vec<SupportElements>,
    /// The settings the run was driven with, so a caller can interpret
    /// `move_bounds` (branch radii in particular).
    pub config: TreeSupportSettings,
}

/// Everything `generate_support_areas` sets up before it can place the first
/// tree tip: the settings bundle, the model volume caches, the overhangs and the
/// number of support layers.
///
/// Split out of [`generate_support_areas`] so that the branch-growing half of
/// the pipeline (tips, influence areas, merging, node placement) can be driven
/// and inspected on its own, without also emitting toolpaths.
pub struct TreeSupportPrep {
    pub config: TreeSupportSettings,
    pub volumes: TreeModelVolumes,
    pub overhangs: Vec<Polygons>,
    /// `std::max(precalculate(...), config.raft_layers.size())`.
    pub num_support_layers: usize,
    /// Whether `precalculate` found any layer that needs support at all.
    pub has_support: bool,
    pub has_raft: bool,
}

/// The prologue of `generate_support_areas`: build the settings, the
/// [`TreeModelVolumes`] caches and the overhangs, then precalculate the
/// avoidances. See [`generate_support_areas`] for the `overhangs` deviation.
pub fn prepare_tree_support(
    object: &mut SupportObjectView<'_>,
    bed: &Polygon,
    overhangs: Option<Vec<Polygons>>,
) -> TreeSupportPrep {
    let external_perimeter_width = max_external_perimeter_width(object);
    let mesh_group_settings = TreeSupportMeshGroupSettings::from_config(
        object.print_config,
        object.object_config,
        object.slicing_params,
        external_perimeter_width,
    );
    let config = TreeSupportSettings::new(&mesh_group_settings, object.slicing_params);

    // Generator for the model collision, avoidance and internal guide volumes.
    let layer_outlines: Vec<Polygons> = object
        .layers
        .iter()
        .map(|l| to_polygons_expolygons(&l.lslices))
        .collect();
    let mut volumes = TreeModelVolumes::new(
        TreeModelVolumesInput {
            anti_overhang: object.blockers_layers.clone(),
            layer_outlines,
            bed_polygon: bed.clone(),
            config: &config,
        },
        config.maximum_move_distance,
        config.maximum_move_distance_slow,
    );

    let overhangs = overhangs.unwrap_or_else(|| generate_overhangs(&config, object));

    // ### Precalculate the avoidances, collisions etc.
    let mut num_support_layers =
        precalculate(object.layers.len(), &overhangs, &config, &mut volumes) as usize;
    let has_support = num_support_layers > 0;
    let has_raft = !config.raft_layers.is_empty();
    num_support_layers = num_support_layers.max(config.raft_layers.len());

    TreeSupportPrep {
        config,
        volumes,
        overhangs,
        num_support_layers,
        has_support,
        has_raft,
    }
}

/// `generate_support_areas(print, tree_support, build_volume, print_object_ids, throw_on_cancel)`,
/// specialised to a single print object.
///
/// Upstream groups objects with `group_meshes()` and then asserts
/// `processing.second.size() == 1`, so the group loop only ever runs one object
/// at a time; the grouping is therefore not ported (see the module doc).
///
/// # Deviation: where the overhangs come from
///
/// Upstream's live `#if 1` branch obtains the overhangs from
/// `TreeSupport::detect_overhangs()` (BBS smart overhang detection: sharp tails,
/// cantilevers, small-overhang removal) plus the vertical enforcer points. Both
/// are ported, in
/// [`crate::support::tree_support::detect_overhangs_for_organic`], and
/// [`generate_tree_support_3d`] — the entry point `TreeSupport::generate()`
/// reaches for the organic style — passes the result in as `Some(..)`, so the
/// live branch is what production runs. `None` falls back to the `#else` branch
/// of the very same upstream function, [`generate_overhangs`], which is
/// TreeSupport3D's own overhang detector; that changes *which* areas get
/// supported, not how the branches are grown, and the tests use it to drive the
/// branch growing in isolation.
#[allow(clippy::too_many_arguments)]
pub fn generate_support_areas(
    object: &mut SupportObjectView<'_>,
    support_params: &SupportParameters,
    bed: &Polygon,
    overhangs: Option<Vec<Polygons>>,
) -> TreeSupportOutput {
    let empty = || TreeSupportOutput {
        support_layers: Vec::new(),
        storage: SupportGeneratorLayerStorage::new(),
        layer_specs: Vec::new(),
        move_bounds: Vec::new(),
        config: TreeSupportSettings::new(&TreeSupportMeshGroupSettings::default(), object.slicing_params),
    };

    let TreeSupportPrep {
        config,
        mut volumes,
        overhangs,
        num_support_layers,
        has_support,
        has_raft,
    } = prepare_tree_support(object, bed, overhangs);

    if num_support_layers == 0 {
        return empty();
    }

    let mut layer_storage = SupportGeneratorLayerStorage::new();
    let mut bottom_contacts: Vec<Option<SupportGeneratorLayerId>> = Vec::new();
    let mut intermediate_layers: Vec<Option<SupportGeneratorLayerId>> = vec![None; num_support_layers];
    let mut interface_placer = InterfacePlacer::new(
        object.slicing_params,
        support_params,
        &config,
        if support_params.has_top_contacts || has_raft {
            num_support_layers
        } else {
            0
        },
    );
    if !(support_params.has_interfaces() || has_raft) {
        interface_placer.top_interfaces.clear();
    }
    if !(support_params.has_base_interfaces() || has_raft) {
        interface_placer.top_base_interfaces.clear();
    }
    if support_params.has_bottom_contacts {
        bottom_contacts = vec![None; num_support_layers];
    }

    let mut move_bounds: Vec<SupportElements> = Vec::new();

    if has_support {
        // The value is the area in which support may be placed. As this is
        // calculated in `create_layer_pathing` it is saved and reused in the branch
        // drawing.
        move_bounds = vec![SupportElements::new(); num_support_layers];

        // ### Place the tips of the support tree.
        generate_initial_areas(
            object,
            &mut volumes,
            &config,
            &overhangs,
            &mut move_bounds,
            &mut interface_placer,
            &mut layer_storage,
        );

        // ### Propagate the influence areas downwards. Inherently serial.
        create_layer_pathing(&mut volumes, &config, &mut move_bounds);

        // ### Set a point in each influence area.
        create_nodes_from_area(&mut volumes, &config, &mut move_bounds);

        // ### Draw these points as circles.
        organic_draw_branches(
            object.slicing_params,
            &mut volumes,
            &config,
            &mut move_bounds,
            &mut bottom_contacts,
            &interface_placer.top_contacts,
            &mut intermediate_layers,
            &mut layer_storage,
        );
    } else if generate_raft_contact(object, &config, &mut interface_placer, &mut layer_storage) < 0 {
        // No raft.
        return empty();
    }

    // `remove_undefined_layers()`: compact the `nullptr` slots away.
    let compact = |v: &[Option<SupportGeneratorLayerId>]| -> Vec<SupportGeneratorLayerId> {
        v.iter().filter_map(|o| *o).collect()
    };
    let bottom_contacts_c = compact(&bottom_contacts);
    let top_contacts_c = compact(&interface_placer.top_contacts);
    let mut interface_layers_c = compact(&interface_placer.top_interfaces);
    let mut base_interface_layers_c = compact(&interface_placer.top_base_interfaces);
    let intermediate_layers_c = compact(&intermediate_layers);

    let (interface_layers_c2, base_interface_layers_c2) = generate_interface_layers(
        support_params,
        &bottom_contacts_c,
        &top_contacts_c,
        &mut interface_layers_c,
        &mut base_interface_layers_c,
        &intermediate_layers_c,
        &mut layer_storage,
    );
    let interface_layers_c = interface_layers_c2;
    let base_interface_layers_c = base_interface_layers_c2;

    // Produce the support G-code.
    let first_layer_lslices = object
        .layers
        .first()
        .map(|l| l.lslices.clone())
        .unwrap_or_default();
    let raft_layers = generate_raft_base(
        object.object_config,
        object.has_brim,
        &first_layer_lslices,
        support_params,
        object.slicing_params,
        &top_contacts_c,
        &interface_layers_c,
        &base_interface_layers_c,
        &intermediate_layers_c,
        &mut layer_storage,
    );
    let (layers_sorted, layer_specs) = generate_support_layers(
        &raft_layers,
        &bottom_contacts_c,
        &top_contacts_c,
        &intermediate_layers_c,
        &interface_layers_c,
        &base_interface_layers_c,
        &mut layer_storage,
    );

    // BBS: a hack to avoid the support being generated outside the bed area.
    for id in &layers_sorted {
        let trimmed = intersection(
            &layer_storage.get(*id).polygons,
            std::slice::from_ref(&volumes.bed_area),
            ApplySafetyOffset::No,
        );
        layer_storage.get_mut(*id).polygons = trimmed;
    }

    let mut support_layers: Vec<SupportLayer> = layer_specs
        .iter()
        .map(|s| SupportLayer::new(s.id, s.interface_id, s.height, s.print_z, -1.))
        .collect();

    // Don't fill in the tree supports, make them hollow with just a single sheath
    // line: `tree_supports_generate_paths` does that, driven by the support style.
    generate_support_toolpaths(
        &mut support_layers,
        object.object_config,
        support_params,
        object.slicing_params,
        &raft_layers,
        &bottom_contacts_c,
        &top_contacts_c,
        &intermediate_layers_c,
        &interface_layers_c,
        &base_interface_layers_c,
        &mut layer_storage,
    );

    TreeSupportOutput {
        support_layers,
        storage: layer_storage,
        layer_specs,
        move_bounds,
        config,
    }
}

/// `generate_tree_support_3D(print_object, tree_support, throw_on_cancel)`.
///
/// The entry point `PrintObject::_generate_support_material()` reaches for an
/// object whose `support_type` is a tree style *and* whose `support_style`
/// resolves to organic — which is what `smsDefault` resolves to in Orca, and
/// therefore what Bambu / Orca profiles get. `PrintObjectSupportMaterial::generate`
/// is *not* the entry point for a tree style; upstream dispatches before it:
///
/// ```text
/// if (is_tree(m_config.support_type.value)) { TreeSupport tree_support(...); tree_support.generate(); }
/// else                                      { PrintObjectSupportMaterial support_material(...); ... }
/// ```
///
/// and `TreeSupport::generate()` immediately delegates to this function when the
/// style is organic.
///
/// # Overhangs
///
/// Upstream's live `#if 1` branch takes the overhangs from
/// `TreeSupport::detect_overhangs()` — the BBS sharp-tail / cantilever /
/// small-overhang detection — rather than from [`generate_overhangs`], which is
/// the disabled `#else` arm. Now that
/// [`crate::support::tree_support::detect_overhangs_for_organic`] exists, this
/// drives the generator the same way; [`generate_support_areas`] still falls
/// back to [`generate_overhangs`] when it is handed `None`.
pub fn generate_tree_support_3d(
    object: &mut SupportObjectView<'_>,
    support_params: &SupportParameters,
) -> TreeSupportOutput {
    let bed = bed_polygon(object.print_config);
    // The raft layer count decides where the object layers start inside
    // `overhangs`; it is only known from the settings, which
    // `prepare_tree_support` rebuilds identically.
    let external_perimeter_width = max_external_perimeter_width(object);
    let mesh_group_settings = TreeSupportMeshGroupSettings::from_config(
        object.print_config,
        object.object_config,
        object.slicing_params,
        external_perimeter_width,
    );
    let config = TreeSupportSettings::new(&mesh_group_settings, object.slicing_params);
    let num_raft_layers = config.raft_layers.len();
    let per_object_layer = crate::support::tree_support::detect_overhangs_for_organic(object, support_params);
    let mut overhangs: Vec<Polygons> = vec![Polygons::new(); object.layers.len() + num_raft_layers];
    for (i, polys) in per_object_layer.into_iter().enumerate() {
        overhangs[i + num_raft_layers] = polys;
    }
    generate_support_areas(object, support_params, &bed, Some(overhangs))
}
