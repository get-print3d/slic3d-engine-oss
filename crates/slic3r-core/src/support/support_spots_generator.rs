//! Port of libslic3r/Support/SupportSpotsGenerator.{hpp,cpp} (OrcaSlicer
//! v2.3.2) — the curled-extrusion estimator behind `posEstimateCurledExtrusions`.
//!
//! # What is actually live upstream
//!
//! Most of this file is **commented out** in OrcaSlicer. The header keeps
//! `Params` and one declaration,
//!
//! ```text
//! void estimate_malformations(std::vector<Layer *> &layers, const Params &params);
//! ```
//!
//! and wraps `SupportPoint`, `SupportPoints`, `Malformations`, `PartialObject`,
//! `full_search`, `estimate_supports_malformations` and `gather_issues` in a
//! single `/* ... */`. The `.cpp` matches: everything from line 218 to line
//! 1299 — `to_short_lines`, `check_extrusion_entity_stability`,
//! `estimate_slice_connection`, `build_object_part_from_slice`,
//! `check_stability`, `debug_export`, `full_search`,
//! `estimate_supports_malformations` and `gather_issues` — sits inside that
//! block comment. None of it is compiled, so none of it is ported; the
//! stability / toppling estimator this module's name suggests does not exist in
//! this OrcaSlicer revision.
//!
//! What is live, and is ported here in full:
//!
//! | upstream | here |
//! |---|---|
//! | `SupportSpotsGenerator::Params` | [`Params`] |
//! | `class ExtrusionLine` | [`ExtrusionLine`] |
//! | `get_flow_width` | [`get_flow_width`] |
//! | `estimate_curled_up_height` | [`estimate_curled_up_height`] |
//! | `estimate_malformations` | [`estimate_malformations`] |
//!
//! `PrintObject::estimate_curled_extrusions()`, the milestone body that calls
//! it, is `crate::print_object::PrintObject::estimate_curled_extrusions`.
//!
//! # Borrowed from an unported module
//!
//! `estimate_malformations` needs `estimate_points_properties<true, true,
//! false, false>` and `ExtendedPoint` from `libslic3r/GCode/ExtrusionProcessor.hpp`,
//! which belongs to `gcode/**` and is not ported yet. Project rule 9 says to
//! stub the missing API inside the consuming module and flag it, so
//! [`ExtendedPoint`] and [`estimate_points_properties`] live here, specialised
//! to the single instantiation this file uses — `SCALED_INPUT = true`,
//! `ADD_INTERSECTIONS = true`, `PREV_LAYER_BOUNDARY_OFFSET = false`,
//! `SIGNED_DISTANCE = false`. **When `gcode/extrusion_processor.rs` lands, these
//! two must move there and the generic template parameters must come back**;
//! the `ExtrusionQualityEstimator` half of that header, which the G-code
//! exporter needs, is untouched by this.
//!
//! # Deviations
//!
//! * Upstream's `ExtrusionLine` carries `Vec2f` end points and the AABB tree is
//!   built over them, so every distance query runs in `float`. The tree here
//!   ([`crate::aabb_tree_lines::LinesDistancer`]) only accepts `Point` (`i64`)
//!   or `Vec2d` (`f64`) vertices — `TreeVertex` is implemented for those two in
//!   `aabb_tree_lines.rs`, a crate-root module that is not this module's to
//!   change. The line end points therefore stay `f32`, exactly as upstream, and
//!   the *tree* is built over their `f64` widening. Distances come out with
//!   `f64` rather than `f32` rounding, a relative difference of about `1e-7`; it
//!   can only change the outcome for a sample sitting exactly on one of
//!   [`estimate_curled_up_height`]'s flow-width thresholds.
//! * `ExtrusionLine::origin_entity` (and with it `is_external_perimeter`),
//!   `support_point_generated` and `form_quality` are read only by the
//!   commented-out half, so they are not carried.
//! * `Params::get_bed_adhesion_yield_strength()` needs `MaterialType`'s filament
//!   table, which is not ported; its only caller is inside the block comment.
//!   [`Params::support_spots_adhesion_strength`] — the constant half — is here.
//! * The `DEBUG_FILES` `.obj` dumps are not ported.

use crate::aabb_tree_lines::LinesDistancer;
use crate::expolygon::to_unscaled_linesf;
use crate::extrusion_role::ExtrusionRole;
use crate::flow::FlowRole;
use crate::layer::Layer;
use crate::layer_region::{LayerContext, LayerRegion};
use crate::libslic3r::EPSILON;
use crate::line::{CurledLine, Linef};
use crate::point::{angle, Point, Points, Vec2d, Vec2f};
use crate::print_config::{BrimType, PrintConfig, PrintObjectConfig};
use crate::print_region::PrintRegion;

// ---------------------------------------------------------------------------
// Params
// ---------------------------------------------------------------------------

/// `SupportSpotsGenerator::Params`.
///
/// Upstream's note on the unit system, preserved: the algorithm uses distance in
/// mm, mass in g, time in s and force in `g*mm/s²`.
#[derive(Debug, Clone)]
pub struct Params {
    /// `bridge_distance`, in mm.
    pub bridge_distance: f32,
    /// `max_acceleration`, in mm/s²: the max acceleration of the object in XY.
    ///
    /// Upstream comment, preserved: this should apply only to printers with a
    /// bed slinger, but there is no such information available; the force is
    /// usually small anyway.
    pub max_acceleration: f32,
    pub raft_layers_count: i32,
    /// The first entry of `filament_type`. Upstream warns when there is more
    /// than one (it handles only the first) and falls back to `"PLA"` when the
    /// list is empty or its first entry is.
    pub filament_type: String,
    pub brim_type: BrimType,
    pub brim_width: f32,

    /// `malformation_distance_factors`, as `(low, high)` multiples of the flow
    /// width.
    pub malformation_distance_factors: (f32, f32),
    pub max_curled_height_factor: f32,
    /// Controls the spread of the area where the slow-down for curled overhangs
    /// is applied.
    pub curled_distance_expansion: f32,
    pub curling_tolerance_limit: f32,

    pub min_distance_between_support_points: f32,
    pub support_points_interface_radius: f32,
    pub min_distance_to_allow_local_supports: f32,

    /// `gravity_constant`, in mm/s²: the gravitational acceleration at the
    /// Earth's surface. The algorithm assumes the printer is upright.
    pub gravity_constant: f32,
    /// `filament_density`, in g/mm³.
    pub filament_density: f64,
    /// `material_yield_strength`, in `(g*mm/s²)/mm²`. 33 MPa is the yield
    /// strength of ABS, the lowest of the common materials.
    pub material_yield_strength: f64,
    /// The force that can occasionally push the model for various reasons
    /// (filament leaks, small curling, ...).
    pub standard_extruder_conflict_force: f32,
    /// The same, for areas with possibly high layered curled filament.
    pub malformations_additive_conflict_extruder_force: f32,
}

impl Params {
    /// `Params(filament_types, max_acceleration, raft_layers_count, brim_type, brim_width)`.
    pub fn new(
        filament_types: &[String],
        max_acceleration: f32,
        raft_layers_count: i32,
        brim_type: BrimType,
        brim_width: f32,
    ) -> Self {
        let filament_type = match filament_types.first() {
            Some(t) if !t.is_empty() => t.clone(),
            _ => String::from("PLA"),
        };
        let gravity_constant = 9806.65f32;
        Params {
            bridge_distance: 16.0,
            max_acceleration,
            raft_layers_count,
            filament_type,
            brim_type,
            brim_width,
            malformation_distance_factors: (0.2, 1.1),
            max_curled_height_factor: 10.0,
            curled_distance_expansion: 1.0,
            curling_tolerance_limit: 0.1,
            min_distance_between_support_points: 3.0,
            support_points_interface_radius: 1.5,
            min_distance_to_allow_local_supports: 1.0,
            gravity_constant,
            filament_density: 1.25e-3,
            material_yield_strength: 33.0 * 1e6,
            standard_extruder_conflict_force: 10.0 * gravity_constant,
            malformations_additive_conflict_extruder_force: 65.0 * gravity_constant,
        }
    }

    /// `Params::get_support_spots_adhesion_strength()`.
    ///
    /// Its companion `get_bed_adhesion_yield_strength()` needs
    /// `MaterialType::get_yield_strength`, which is not ported; see the module
    /// doc.
    #[inline]
    pub fn support_spots_adhesion_strength(&self) -> f64 {
        0.016f32 as f64 * 1e6
    }
}

// ---------------------------------------------------------------------------
// ExtrusionLine
// ---------------------------------------------------------------------------

/// `Slic3r::ExtrusionLine`, reduced to the members the live half reads.
///
/// See the module doc for `origin_entity`, `support_point_generated` and
/// `form_quality`, which only the commented-out half uses.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ExtrusionLine {
    pub a: Vec2f,
    pub b: Vec2f,
    pub len: f32,
    pub curled_up_height: f32,
}

impl ExtrusionLine {
    /// `ExtrusionLine(a, b, len, origin_entity)`.
    pub fn new(a: Vec2f, b: Vec2f, len: f32) -> Self {
        ExtrusionLine {
            a,
            b,
            len,
            curled_up_height: 0.0,
        }
    }

    /// The `Linef` the AABB tree is built over; see the module doc's first
    /// deviation.
    #[inline]
    pub fn to_linef(self) -> Linef {
        Linef {
            a: Vec2d::new(self.a.x as f64, self.a.y as f64),
            b: Vec2d::new(self.b.x as f64, self.b.y as f64),
        }
    }
}

// ---------------------------------------------------------------------------
// get_flow_width / estimate_curled_up_height
// ---------------------------------------------------------------------------

/// `get_flow_width(region, role)`.
///
/// Upstream reaches the flow through `LayerRegion::flow(FlowRole)`; here the
/// region's `PrintRegion` and the layer context arrive explicitly, as everywhere
/// else in this port. A flow that fails to build (a zero nozzle diameter, which
/// `Print::validate` rejects) yields `0`.
pub fn get_flow_width(
    layer_region: &LayerRegion,
    region: &PrintRegion,
    ctx: &LayerContext<'_>,
    role: ExtrusionRole,
) -> f32 {
    let flow_role = match role {
        ExtrusionRole::BridgeInfill => FlowRole::ExternalPerimeter,
        ExtrusionRole::ExternalPerimeter => FlowRole::ExternalPerimeter,
        ExtrusionRole::GapFill => FlowRole::Infill,
        ExtrusionRole::Perimeter => FlowRole::Perimeter,
        ExtrusionRole::SolidInfill => FlowRole::SolidInfill,
        ExtrusionRole::InternalInfill => FlowRole::Infill,
        ExtrusionRole::TopSolidInfill => FlowRole::TopSolidInfill,
        // Default.
        _ => FlowRole::Perimeter,
    };
    layer_region
        .flow(region, ctx, flow_role)
        .map(|f| f.width())
        .unwrap_or(0.0)
}

/// `estimate_curled_up_height(distance, curvature, layer_height, flow_width, prev_line_curled_height, params)`.
///
/// Upstream's reasoning, preserved in the comments: the part of the extrusion
/// profile that has melted into the layer below is the *anchored* section and
/// the rest is the *curling* section; the curling section shrinks back towards
/// the rounded nozzle shape while the anchored part does not, and on a convex
/// turn the extra tension on the floating edge curls it up.
pub fn estimate_curled_up_height(
    distance: f32,
    curvature: f32,
    layer_height: f32,
    flow_width: f32,
    prev_line_curled_height: f32,
    params: &Params,
) -> f32 {
    let mut curled_up_height = 0f32;
    if distance.abs() < 3.0 * flow_width {
        curled_up_height = (prev_line_curled_height - layer_height * 0.75).max(0.0);
    }

    if distance > params.malformation_distance_factors.0 * flow_width
        && distance < params.malformation_distance_factors.1 * flow_width
    {
        // `float anchored_section = flow_width - point.distance;` upstream,
        // computed and unused.
        let curling_section = distance;

        // Assume, for simplicity, perfect equalization of the layer height and
        // the raising part's width.
        let swelling_radius = (layer_height + curling_section) / 2.0;
        curled_up_height += (swelling_radius - layer_height).max(0.0) / 2.0;

        if curvature > 0.01 {
            let radius = 1.0 / curvature;
            let curling_t = (radius / 100.).sqrt();
            let b = curling_t * flow_width;
            let a = curling_section;
            let c = (a * a - b * b).max(0.0).sqrt();
            curled_up_height += c;
        }
        curled_up_height = curled_up_height.min(params.max_curled_height_factor * layer_height);
    }

    curled_up_height
}

// ---------------------------------------------------------------------------
// ExtendedPoint / estimate_points_properties
//
// On loan from GCode/ExtrusionProcessor.hpp; see the module doc.
// ---------------------------------------------------------------------------

/// `Slic3r::ExtendedPoint` from `GCode/ExtrusionProcessor.hpp`.
#[derive(Debug, Clone, Copy, Default)]
pub struct ExtendedPoint {
    pub position: Vec2d,
    pub distance: f32,
    pub curvature: f32,
}

/// `estimate_points_properties<SCALED_INPUT = true, ADD_INTERSECTIONS = true,
/// PREV_LAYER_BOUNDARY_OFFSET = false, SIGNED_DISTANCE = false>(input_points,
/// unscaled_prev_layer, flow_width, max_line_length)`: the one instantiation
/// [`estimate_malformations`] uses.
///
/// Specialising the four `bool` template parameters removes two whole blocks:
///
/// * `boundary_offset` is `PREV_LAYER_BOUNDARY_OFFSET ? 0.5 * flow_width : 0`,
///   hence `0`, so every `+ boundary_offset` disappears and the intersection
///   test degenerates to a sign change of `distance` around `EPSILON`;
/// * the "Segmentation handling" pass is guarded by
///   `PREV_LAYER_BOUNDARY_OFFSET && ADD_INTERSECTIONS`, so it never runs, and
///   with it `min_distance` — the only parameter it reads — keeps its default
///   `-1`.
///
/// `SCALED_INPUT = true` means the input `Points` are unscaled on the way in.
pub fn estimate_points_properties(
    input_points: &Points,
    unscaled_prev_layer: &LinesDistancer<Linef>,
    flow_width: f32,
    max_line_length: f32,
) -> Vec<ExtendedPoint> {
    if input_points.is_empty() {
        return Vec::new();
    }
    let looped = input_points.first() == input_points.last();
    // `get_prev_index` / `get_next_index`: they clamp on an open polyline and
    // wrap on a closed one.
    let get_prev_index = |idx: usize, count: usize| -> usize {
        if looped {
            if idx == 0 {
                count - 1
            } else {
                idx - 1
            }
        } else if idx > 0 {
            idx - 1
        } else {
            idx
        }
    };
    let get_next_index = |idx: usize, count: usize| -> usize {
        if looped {
            if idx + 1 == count {
                0
            } else {
                idx + 1
            }
        } else if idx + 1 < count {
            idx + 1
        } else {
            idx
        }
    };

    // Orca: the minimum spacing for any newly generated point. 25% of the flow
    // width keeps the points far enough apart to avoid micro stutters while the
    // head movement stays fine-grained enough for print quality.
    let min_spacing = flow_width as f64 * 0.25;
    let unscale_pt =
        |p: Point| -> Vec2d { Vec2d::new(crate::libslic3r::unscale(p.x), crate::libslic3r::unscale(p.y)) };

    let mut points: Vec<ExtendedPoint> = Vec::with_capacity(input_points.len() * 3 / 2);
    {
        let position = unscale_pt(input_points[0]);
        let (distance, _, _) = unscaled_prev_layer.distance_from_lines_extra(position, false);
        points.push(ExtendedPoint {
            position,
            distance: distance as f32,
            curvature: 0.0,
        });
    }
    for &input in &input_points[1..] {
        let position = unscale_pt(input);
        let (distance, _, _) = unscaled_prev_layer.distance_from_lines_extra(position, false);
        let next_point = ExtendedPoint {
            position,
            distance: distance as f32,
            curvature: 0.0,
        };
        // Intersection handling. With `boundary_offset == 0` the test is a sign
        // change of `distance > EPSILON`.
        let prev = *points.last().expect("non-empty");
        if (prev.distance > EPSILON as f32) != (next_point.distance > EPSILON as f32) {
            let intersections = unscaled_prev_layer.intersections_with_line(
                &Linef {
                    a: prev.position,
                    b: next_point.position,
                },
                true,
            );
            for (intersection, _) in intersections {
                // Orca: drop points introduced at an intersection whose distance
                // from the previous or the next point is not meaningful.
                if (intersection - prev.position).norm() > min_spacing
                    && (next_point.position - intersection).norm() > min_spacing
                {
                    points.push(ExtendedPoint {
                        position: intersection,
                        distance: 0.0,
                        curvature: 0.0,
                    });
                }
            }
        }
        points.push(next_point);
    }

    // Maximum line length handling.
    if max_line_length > 0. {
        let mut new_points: Vec<ExtendedPoint> = Vec::with_capacity(points.len() * 2);
        for i in 0..points.len().saturating_sub(1) {
            let curr = points[i];
            let next = points[i + 1];
            new_points.push(curr);
            let len = (next.position - curr.position).squared_norm();
            let t = ((max_line_length as f64 * max_line_length as f64) / len).sqrt();
            // `size_t new_point_count = 1.0 / t;` truncates; a zero-length
            // segment makes `t` infinite and the count zero.
            let new_point_count = if t.is_finite() && t > 0. {
                (1.0 / t) as usize
            } else {
                0
            };
            for j in 1..new_point_count + 1 {
                let jt = j as f64 * t;
                let pos = curr.position * (1.0 - jt) + next.position * jt;
                let (p_dist, _, _) = unscaled_prev_layer.distance_from_lines_extra(pos, false);
                if (pos - curr.position).norm() > min_spacing && (next.position - pos).norm() > min_spacing {
                    new_points.push(ExtendedPoint {
                        position: pos,
                        distance: p_dist as f32,
                        curvature: 0.0,
                    });
                }
            }
        }
        new_points.push(*points.last().expect("non-empty"));
        points = new_points;
    }

    // Curvature calculation.
    let n = points.len();
    let mut accumulated_distance = 0f32;
    let mut distances_for_curvature = vec![0f32; n];
    for point_idx in 0..n {
        let a = points[point_idx].position;
        let b = points[get_prev_index(point_idx, n)].position;
        distances_for_curvature[point_idx] = (b - a).norm() as f32;
        accumulated_distance += distances_for_curvature[point_idx];
    }

    if accumulated_distance > EPSILON as f32 {
        for window_size in [3.0f32, 9.0, 16.0] {
            for point_idx in 0..n {
                let current_position = points[point_idx].position;

                let mut back_position = current_position;
                {
                    let mut back_point_index = point_idx;
                    let mut dist_backwards = 0f32;
                    while dist_backwards < window_size * 0.5
                        && back_point_index != get_prev_index(back_point_index, n)
                    {
                        let prev = get_prev_index(back_point_index, n);
                        let line_dist = distances_for_curvature[prev];
                        if dist_backwards + line_dist > window_size * 0.5 {
                            let dir =
                                (points[prev].position - points[back_point_index].position).normalized();
                            back_position = points[back_point_index].position
                                + dir * ((window_size * 0.5 - dist_backwards) as f64);
                            dist_backwards += window_size * 0.5 - dist_backwards + EPSILON as f32;
                        } else {
                            dist_backwards += line_dist;
                            back_point_index = prev;
                        }
                    }
                }

                let mut front_position = current_position;
                {
                    let mut front_point_index = point_idx;
                    let mut dist_forwards = 0f32;
                    while dist_forwards < window_size * 0.5
                        && front_point_index != get_next_index(front_point_index, n)
                    {
                        let line_dist = distances_for_curvature[front_point_index];
                        if dist_forwards + line_dist > window_size * 0.5 {
                            let next = get_next_index(front_point_index, n);
                            let dir =
                                (points[next].position - points[front_point_index].position).normalized();
                            front_position = points[front_point_index].position
                                + dir * ((window_size * 0.5 - dist_forwards) as f64);
                            dist_forwards += window_size * 0.5 - dist_forwards + EPSILON as f32;
                        } else {
                            dist_forwards += line_dist;
                            front_point_index = get_next_index(front_point_index, n);
                        }
                    }
                }

                let new_curvature = (angle(
                    current_position - back_position,
                    front_position - current_position,
                ) / window_size as f64) as f32;
                if points[point_idx].curvature.abs() < new_curvature.abs() {
                    points[point_idx].curvature = new_curvature;
                }
            }
        }
    }

    points
}

// ---------------------------------------------------------------------------
// estimate_malformations
// ---------------------------------------------------------------------------

/// `estimate_malformations(LayerPtrs &layers, const Params &params)`.
///
/// Walks the object bottom up, re-samples every external perimeter against the
/// previous layer's external perimeters, estimates how far each sample has
/// curled up, and records the ones above `curling_tolerance_limit` in
/// `Layer::curled_lines`.
///
/// `l->lower_layer->lslices` is used only for the sign correction, so the
/// previous layer's slices are snapshotted before the walk rather than reached
/// through a back-pointer.
pub fn estimate_malformations(
    layers: &mut [Layer],
    regions: &[PrintRegion],
    print_config: &PrintConfig,
    object_config: &PrintObjectConfig,
    params: &Params,
) {
    let lslices: Vec<crate::expolygon::ExPolygons> = layers.iter().map(|l| l.lslices.clone()).collect();

    // `LD prev_layer_lines{}` plus the curled height of each of its lines: the
    // tree is built over `Linef`, so the extra field travels alongside. See the
    // module doc.
    let mut prev_layer_lines: LinesDistancer<Linef> = LinesDistancer::default();
    let mut prev_curled_heights: Vec<f32> = Vec::new();

    for layer_idx in 0..layers.len() {
        let boundary_lines: Vec<Linef> = if layer_idx > 0 {
            to_unscaled_linesf(&lslices[layer_idx - 1])
        } else {
            Vec::new()
        };
        let prev_layer_boundary = LinesDistancer::new(boundary_lines);

        let mut current_layer_lines: Vec<ExtrusionLine> = Vec::new();
        {
            let l = &layers[layer_idx];
            let ctx = l.context(print_config, object_config);
            let layer_height = l.height as f32;
            for layer_region in l.regions() {
                let Some(region) = regions.get(layer_region.print_object_region_id()) else {
                    continue;
                };
                for extrusion in &layer_region.perimeters.flatten(false).entities {
                    if extrusion.role() != ExtrusionRole::ExternalPerimeter {
                        continue;
                    }
                    let mut extrusion_pts: Points = Points::new();
                    extrusion.collect_points(&mut extrusion_pts);
                    if extrusion_pts.is_empty() {
                        continue;
                    }
                    let flow_width = get_flow_width(layer_region, region, &ctx, extrusion.role());
                    let annotated_points = estimate_points_properties(
                        &extrusion_pts,
                        &prev_layer_lines,
                        flow_width,
                        params.bridge_distance,
                    );
                    for i in 0..annotated_points.len() {
                        let a = if i > 0 {
                            annotated_points[i - 1]
                        } else {
                            annotated_points[i]
                        };
                        let b = annotated_points[i];
                        let mut line_out = ExtrusionLine::new(
                            Vec2f::new(a.position.x as f32, a.position.y as f32),
                            Vec2f::new(b.position.x as f32, b.position.y as f32),
                            (a.position - b.position).norm() as f32,
                        );

                        let middle = (line_out.a + line_out.b) * 0.5f32;
                        let middle_d = Vec2d::new(middle.x as f64, middle.y as f64);
                        let (middle_distance, bottom_line_idx, _) =
                            prev_layer_lines.distance_from_lines_extra(middle_d, false);
                        let bottom_line_curled = if prev_layer_lines.get_lines().is_empty() {
                            // `ExtrusionLine{}`: a default-constructed line, so
                            // a zero curled height.
                            0.0
                        } else {
                            prev_curled_heights[bottom_line_idx]
                        };

                        // Correct the distance's sign using the slice polygons.
                        let sign = if (prev_layer_boundary.signed_distance_from_lines(middle_d)
                            + 0.5 * flow_width as f64)
                            < 0.0
                        {
                            -1.0f32
                        } else {
                            1.0f32
                        };

                        line_out.curled_up_height = estimate_curled_up_height(
                            middle_distance as f32 * sign * params.curled_distance_expansion,
                            0.5 * (a.curvature + b.curvature),
                            layer_height,
                            flow_width,
                            bottom_line_curled,
                            params,
                        );
                        current_layer_lines.push(line_out);
                    }
                }
            }
        }

        {
            let l = &mut layers[layer_idx];
            l.curled_lines.clear();
            for line in &current_layer_lines {
                if line.curled_up_height > params.curling_tolerance_limit {
                    l.curled_lines.push(CurledLine::new(
                        Point::new_scale(line.a.x as f64, line.a.y as f64),
                        Point::new_scale(line.b.x as f64, line.b.y as f64),
                        line.curled_up_height,
                    ));
                }
            }
        }

        prev_curled_heights = current_layer_lines.iter().map(|l| l.curled_up_height).collect();
        prev_layer_lines = LinesDistancer::new(current_layer_lines.iter().map(|l| l.to_linef()).collect());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn params() -> Params {
        Params::new(&[String::from("PLA")], 1000.0, 0, BrimType::NoBrim, 0.0)
    }

    /// The constructor falls back to `"PLA"` for an empty list and for an empty
    /// first entry, and ignores everything past the first entry.
    #[test]
    fn the_filament_type_falls_back_to_pla() {
        assert_eq!(Params::new(&[], 0., 0, BrimType::NoBrim, 0.).filament_type, "PLA");
        assert_eq!(
            Params::new(&[String::new()], 0., 0, BrimType::NoBrim, 0.).filament_type,
            "PLA"
        );
        assert_eq!(
            Params::new(
                &[String::from("ABS"), String::from("PETG")],
                0.,
                0,
                BrimType::NoBrim,
                0.
            )
            .filament_type,
            "ABS"
        );
    }

    /// Outside the `malformation_distance_factors` window nothing new curls up;
    /// the only contribution left is the decay of the line below, and only when
    /// the sample is within three flow widths of it.
    #[test]
    fn no_curling_outside_the_distance_window() {
        let p = params();
        let (lh, fw) = (0.2f32, 0.45f32);
        // Far away: no decay term either.
        assert_eq!(estimate_curled_up_height(10.0 * fw, 0., lh, fw, 1.0, &p), 0.0);
        // Close but below the low factor: the previous height decays by
        // 0.75 * layer_height and nothing is added.
        let decayed = estimate_curled_up_height(0.05 * fw, 0., lh, fw, 1.0, &p);
        assert!((decayed - (1.0 - 0.15)).abs() < 1e-6, "got {decayed}");
        // The decay floors at zero rather than going negative.
        assert_eq!(estimate_curled_up_height(0.05 * fw, 0., lh, fw, 0.01, &p), 0.0);
    }

    /// Inside the window the swelling term appears, a convex turn adds to it,
    /// and the total is clamped at `max_curled_height_factor * layer_height`.
    #[test]
    fn curling_grows_inside_the_window_and_is_clamped() {
        let p = params();
        let (lh, fw) = (0.2f32, 0.45f32);
        let d = 0.6 * fw;
        let flat = estimate_curled_up_height(d, 0., lh, fw, 0.0, &p);
        // ((layer_height + d) / 2 - layer_height) / 2.
        let expected = ((lh + d) / 2.0 - lh) / 2.0;
        assert!((flat - expected).abs() < 1e-6, "got {flat}, expected {expected}");
        // A convex turn curls more.
        let curved = estimate_curled_up_height(d, 0.5, lh, fw, 0.0, &p);
        assert!(curved > flat, "a convex turn must curl more: {curved} vs {flat}");
        // And the result never exceeds the cap. A large curvature means a
        // *small* radius, hence a small `b` and `c` close to the curling
        // section, so the cap only binds for a thin layer: at 0.02 mm it is
        // 0.2 mm while the unclamped total is about 0.33 mm.
        let thin = 0.02f32;
        let unclamped = ((thin + d) / 2.0 - thin) / 2.0 + d;
        assert!(
            unclamped > p.max_curled_height_factor * thin,
            "the fixture must exceed the cap: {unclamped}"
        );
        let huge = estimate_curled_up_height(d, 1000.0, thin, fw, 0.0, &p);
        assert!(
            (huge - p.max_curled_height_factor * thin).abs() < 1e-3,
            "the cap must bind, got {huge}"
        );
        // `curvature > 0.01` is a strict threshold: just below it adds nothing.
        assert_eq!(estimate_curled_up_height(d, 0.005, lh, fw, 0.0, &p), flat);
    }

    /// `estimate_points_properties` on a straight open polyline with an empty
    /// previous layer: the max-line split runs and the curvature stays zero.
    #[test]
    fn point_properties_of_a_straight_line() {
        use crate::libslic3r::scaled;
        let pts: Points = vec![Point::new(0, 0), Point::new(scaled(50.), 0)];
        let out = estimate_points_properties(&pts, &LinesDistancer::default(), 0.45, 16.0);
        // 50 mm split at 16 mm: three intermediate points, five in total.
        assert!(
            out.len() >= 4,
            "the 16 mm split must add points, got {}",
            out.len()
        );
        assert!(out[0].position.x.abs() < 1e-9);
        assert!((out.last().expect("non-empty").position.x - 50.0).abs() < 1e-9);
        for p in &out {
            assert!(p.curvature.abs() < 1e-6, "a straight line has no curvature");
        }
    }

    /// A closed square is detected as looped, so the previous / next index wraps
    /// and the corners pick up a non-zero curvature.
    #[test]
    fn point_properties_of_a_closed_square_find_curvature() {
        use crate::libslic3r::scaled;
        let s = scaled(10.);
        let pts: Points = vec![
            Point::new(0, 0),
            Point::new(s, 0),
            Point::new(s, s),
            Point::new(0, s),
            Point::new(0, 0),
        ];
        let out = estimate_points_properties(&pts, &LinesDistancer::default(), 0.45, -1.0);
        assert_eq!(out.len(), 5);
        assert!(
            out.iter().any(|p| p.curvature.abs() > 1e-6),
            "a square must have curvature at its corners"
        );
    }

    /// An empty input is an empty output rather than an out-of-bounds read.
    #[test]
    fn point_properties_of_nothing_is_nothing() {
        assert!(
            estimate_points_properties(&Points::new(), &LinesDistancer::default(), 0.45, 16.0).is_empty()
        );
    }
}
