//! Port of libslic3r/GCode/ExtrusionProcessor.hpp (OrcaSlicer v2.3.2).
//!
//! Two things live here:
//!
//! * [`estimate_points_properties`] — resamples an extrusion path against the
//!   *previous* layer's outline and tags every point with how far it hangs over
//!   the edge. Upstream is a template over four `bool`s; this is the
//!   `<SCALED_INPUT = true, ADD_INTERSECTIONS = true,
//!   PREV_LAYER_BOUNDARY_OFFSET = true, SIGNED_DISTANCE = true>` instantiation,
//!   the only one `GCode.cpp` asks for.
//! * [`ExtrusionQualityEstimator`] — turns those distances into a per-point
//!   feedrate through the `overhang_1_4_speed` … `overhang_4_4_speed` ladder,
//!   and (with `slowdown_for_curled_perimeters`) slows down again over the
//!   curled extrusions the previous layer left behind.
//!
//! # Relationship to `support/support_spots_generator.rs`
//!
//! That module carries its own copy of `ExtendedPoint` /
//! `estimate_points_properties`, specialised to `<true, true, false, false>`,
//! because it landed before this file did and project rule 9 told it to stub
//! the missing API locally. The two specialisations share no code: with
//! `PREV_LAYER_BOUNDARY_OFFSET = false` the boundary offset is zero, the whole
//! "segmentation handling" pass is compiled out, and the distances are
//! unsigned. Merging them means re-introducing the four template parameters as
//! runtime flags; that is a follow-up, not a silent refactor of a module this
//! change does not own.
//!
//! # Deviations
//!
//! * The curvature pass at the tail of upstream's `estimate_points_properties`
//!   is not run here. It writes `ExtendedPoint::curvature` and nothing else,
//!   and the only consumer of this instantiation —
//!   [`ExtrusionQualityEstimator::estimate_extrusion_quality`] — reads
//!   `position` and `distance` only. Skipping it provably cannot change the
//!   returned speeds, and it would otherwise cost three windowed passes over
//!   every perimeter point of every layer.
//! * Upstream keys its four per-object caches on `const PrintObject *`. Objects
//!   are indices into `Print::objects()` here, so the maps are keyed on
//!   `usize`.
//! * Upstream stores the curled extrusions in an `AABBTreeLines::LinesDistancer
//!   <CurledLine>`. `CurledLine` has no `TreeLine` impl in this crate and
//!   `aabb_tree_lines.rs` is not this module's to extend, so the tree is built
//!   over the plain `Line` halves and the `curled_height` of each rides in a
//!   parallel vector at the same index ([`CurledExtrusions`]). Both forms hold
//!   *scaled* coordinates, exactly as upstream, so every query is unchanged.

use std::collections::HashMap;

use crate::aabb_tree_lines::LinesDistancer;
use crate::clipper_utils::intersection_ln;
use crate::expolygon::to_unscaled_linesf;
use crate::extrusion_entity::ExtrusionPath;
use crate::libslic3r::{scale_, unscale, unscale_, EPSILON};
use crate::line::{CurledLine, Line, Linef};
use crate::point::{Point, Vec2d};
use crate::polygon::Polygon;

/// `Slic3r::ExtendedPoint`.
///
/// `curvature` is not carried: see the module header.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ExtendedPoint {
    pub position: Vec2d,
    pub distance: f32,
}

/// `Slic3r::ProcessedPoint`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ProcessedPoint {
    pub p: Point,
    pub speed: f32,
    pub overlap: f32,
}

/// `estimate_points_properties<true, true, true, true>(input_points,
/// unscaled_prev_layer, flow_width, max_line_length, min_distance)`.
///
/// `input_points` are scaled; `unscaled_prev_layer` holds the previous layer's
/// outline in millimetres. The returned distances are *signed* — negative
/// inside the previous layer, positive hanging over it — and shifted by
/// `boundary_offset = 0.5 * flow_width`, so `distance == 0` is the point where
/// the extrusion's centre line sits half a width outside the layer below.
pub fn estimate_points_properties(
    input_points: &[Point],
    unscaled_prev_layer: &LinesDistancer<Linef>,
    flow_width: f32,
    max_line_length: f32,
    min_distance: f32,
) -> Vec<ExtendedPoint> {
    if input_points.is_empty() {
        return Vec::new();
    }

    // Orca: the minimum spacing for any newly generated point. 25% of the flow
    // width keeps the points far enough apart to avoid micro stutters while the
    // head movement stays fine-grained enough for print quality.
    let min_spacing = f64::from(flow_width) * 0.25;
    let boundary_offset = 0.5 * flow_width;
    let unscale_pt = |p: Point| Vec2d::new(unscale(p.x), unscale(p.y));
    let distance_at = |p: Vec2d| unscaled_prev_layer.distance_from_lines_extra(p, true).0;

    let mut points: Vec<ExtendedPoint> = Vec::with_capacity(input_points.len() * 3 / 2);
    {
        let position = unscale_pt(input_points[0]);
        points.push(ExtendedPoint {
            position,
            distance: distance_at(position) as f32 + boundary_offset,
        });
    }
    for &input in &input_points[1..] {
        let position = unscale_pt(input);
        let next_point = ExtendedPoint {
            position,
            distance: distance_at(position) as f32 + boundary_offset,
        };

        // Intersection handling: the segment crosses the `boundary_offset`
        // contour, so add the crossing points themselves.
        let prev = *points.last().expect("non-empty");
        if (prev.distance > boundary_offset + EPSILON as f32)
            != (next_point.distance > boundary_offset + EPSILON as f32)
        {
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
                        distance: boundary_offset,
                    });
                }
            }
        }
        points.push(next_point);
    }

    // Segmentation handling. Guarded upstream by
    // `PREV_LAYER_BOUNDARY_OFFSET && ADD_INTERSECTIONS`, both true here.
    {
        let mut new_points: Vec<ExtendedPoint> = Vec::with_capacity(points.len() * 2);
        new_points.push(points[0]);
        for point_idx in 0..points.len().saturating_sub(1) {
            let curr = points[point_idx];
            let next = points[point_idx + 1];

            if (curr.distance > -boundary_offset && curr.distance < boundary_offset + 2.0)
                || (next.distance > -boundary_offset && next.distance < boundary_offset + 2.0)
            {
                let line_len = (next.position - curr.position).norm();

                // Orca: only segment the path when it carries an overhang that
                // will trigger a slowdown *and* the segment is worth splitting,
                // i.e. 2 mm or longer. `min_distance <= 0` disables that gate
                // and falls back to the plain 4 mm rule.
                let split = (min_distance > 0.
                    && (curr.distance.abs() > min_distance || next.distance.abs() > min_distance)
                    && line_len >= 2.)
                    || (min_distance <= 0. && line_len > 4.0);
                if split {
                    let a0 = (f64::from(curr.distance + 3. * boundary_offset) / line_len).clamp(0.0, 1.0);
                    let a1 =
                        (1.0 - f64::from(next.distance + 3. * boundary_offset) / line_len).clamp(0.0, 1.0);
                    let t0 = a0.min(a1);
                    let t1 = a0.max(a1);

                    // Note the two gates are *not* symmetric: `t0` is taken when
                    // it is below 1 and `t1` when it is above 0, so when the two
                    // coincide upstream emits the same point twice -- once from
                    // each arm -- and the duplicate survives into the G-code as a
                    // zero-length segment that `_extrude` later skips. Preserved.
                    let push_at = |t: f64, new_points: &mut Vec<ExtendedPoint>| {
                        let p = curr.position + (next.position - curr.position) * t;
                        let p_dist = distance_at(p);
                        // Orca: only add the point when its overhang distance
                        // will actually drive a speed change, and only when it
                        // is far enough from the segment's own ends to matter.
                        if (p_dist.abs() > f64::from(min_distance) || min_distance <= 0.)
                            && (p - curr.position).norm() > min_spacing
                            && (next.position - p).norm() > min_spacing
                        {
                            new_points.push(ExtendedPoint {
                                position: p,
                                distance: (p_dist + f64::from(boundary_offset)) as f32,
                            });
                        }
                    };
                    if t0 < 1.0 {
                        push_at(t0, &mut new_points);
                    }
                    if t1 > 0.0 {
                        push_at(t1, &mut new_points);
                    }
                }
            }
            new_points.push(next);
        }
        points = new_points;
    }

    // Maximum line length handling.
    if max_line_length > 0. {
        let mut new_points: Vec<ExtendedPoint> = Vec::with_capacity(points.len() * 2);
        for i in 0..points.len().saturating_sub(1) {
            let curr = points[i];
            let next = points[i + 1];
            new_points.push(curr);
            let len = (next.position - curr.position).squared_norm();
            let t = (f64::from(max_line_length) * f64::from(max_line_length) / len).sqrt();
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
                if (pos - curr.position).norm() > min_spacing && (next.position - pos).norm() > min_spacing {
                    new_points.push(ExtendedPoint {
                        position: pos,
                        distance: (distance_at(pos) + f64::from(boundary_offset)) as f32,
                    });
                }
            }
        }
        new_points.push(*points.last().expect("non-empty"));
        points = new_points;
    }

    points
}

/// The scaled curled extrusions of one layer, in the shape
/// [`ExtrusionQualityEstimator`] queries them.
///
/// Stands in for upstream's `LinesDistancer<CurledLine>`; see the module header.
#[derive(Debug, Default, Clone)]
pub struct CurledExtrusions {
    lines: LinesDistancer<Line>,
    curled_heights: Vec<f32>,
}

impl CurledExtrusions {
    pub fn new(curled: &[CurledLine]) -> Self {
        Self {
            lines: LinesDistancer::new(curled.iter().map(|c| c.line()).collect()),
            curled_heights: curled.iter().map(|c| c.curled_height).collect(),
        }
    }

    #[inline]
    fn all_lines_in_radius(&self, point: Point, radius: f64) -> Vec<usize> {
        if self.curled_heights.is_empty() {
            return Vec::new();
        }
        self.lines.all_lines_in_radius(point, radius)
    }

    #[inline]
    fn get_line(&self, idx: usize) -> CurledLine {
        let l = *self.lines.get_line(idx);
        CurledLine::new(l.a, l.b, self.curled_heights[idx])
    }
}

/// `Slic3r::ExtrusionQualityEstimator`.
#[derive(Debug, Default)]
pub struct ExtrusionQualityEstimator {
    prev_layer_boundaries: HashMap<usize, LinesDistancer<Linef>>,
    next_layer_boundaries: HashMap<usize, LinesDistancer<Linef>>,
    prev_curled_extrusions: HashMap<usize, CurledExtrusions>,
    next_curled_extrusions: HashMap<usize, CurledExtrusions>,
    current_object: usize,
}

/// `ConfigOptionPercents overhang_overlap_levels({90, 75, 50, 25, 13, 0})` —
/// the fixed overlap ladder `GCode::_extrude` hands the estimator.
const OVERHANG_OVERLAP_LEVELS: [f64; 6] = [90., 75., 50., 25., 13., 0.];

impl ExtrusionQualityEstimator {
    pub fn new() -> Self {
        Self::default()
    }

    /// `set_current_object(object)`.
    pub fn set_current_object(&mut self, object_idx: usize) {
        self.current_object = object_idx;
    }

    /// `prepare_for_new_layer(obj, layer)`: shift last layer's caches down and
    /// fill the new ones from this layer's outline and curled extrusions.
    ///
    /// Upstream returns early on a null layer; the caller here passes `None`
    /// for a support-only `LayerToPrint`, which is the same thing.
    pub fn prepare_for_new_layer(
        &mut self,
        object_idx: usize,
        lslices: Option<&[crate::expolygon::ExPolygon]>,
        curled_lines: &[CurledLine],
    ) {
        let Some(lslices) = lslices else { return };
        let next_boundary = self.next_layer_boundaries.remove(&object_idx).unwrap_or_default();
        self.prev_layer_boundaries.insert(object_idx, next_boundary);
        self.next_layer_boundaries
            .insert(object_idx, LinesDistancer::new(to_unscaled_linesf(lslices)));
        let next_curled = self
            .next_curled_extrusions
            .remove(&object_idx)
            .unwrap_or_default();
        self.prev_curled_extrusions.insert(object_idx, next_curled);
        self.next_curled_extrusions
            .insert(object_idx, CurledExtrusions::new(curled_lines));
    }

    /// True once [`Self::prepare_for_new_layer`] has run at least twice for the
    /// current object, i.e. there is a previous layer to hang over.
    ///
    /// Upstream reaches the same state through `std::unordered_map::operator[]`
    /// default-constructing an empty distancer; making it explicit keeps the
    /// caller from paying for an `estimate_points_properties` that can only
    /// return `+inf` distances.
    pub fn has_previous_layer(&self) -> bool {
        self.prev_layer_boundaries
            .get(&self.current_object)
            .is_some_and(|d| !d.get_lines().is_empty())
    }

    /// `estimate_extrusion_quality(path, overlaps, speeds, ext_perimeter_speed,
    /// original_speed, slowdown_for_curled_edges)`.
    ///
    /// `overhang_speeds` is the six-entry ladder `GCode::_extrude` builds, in
    /// *percent of `ext_perimeter_speed`*, already through the `< 0.5 -> 100%`
    /// gate. Keeping it as percentages rather than absolute speeds is upstream's
    /// own representation and matters: the conversion back is
    /// `ext_perimeter_speed * percent / 100`, not `min(speed, …)`.
    pub fn estimate_extrusion_quality(
        &self,
        path: &ExtrusionPath,
        overhang_speed_percents: &[f64; 6],
        ext_perimeter_speed: f32,
        original_speed: f32,
        slowdown_for_curled_edges: bool,
    ) -> Vec<ProcessedPoint> {
        let mut speed_sections: Vec<(f32, f32)> = (0..6)
            .map(|i| {
                let distance = path.width * (1.0 - (OVERHANG_OVERLAP_LEVELS[i] / 100.0) as f32);
                let speed = (f64::from(ext_perimeter_speed) * overhang_speed_percents[i] / 100.0) as f32;
                (distance, speed)
            })
            .collect();
        // "if (a.first == b.first) return a.second > b.second; return a.first < b.first;"
        speed_sections.sort_by(|a, b| {
            if a.0 == b.0 {
                b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal)
            } else {
                a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal)
            }
        });
        // Collapse duplicate distances onto the first (fastest) of them.
        let mut last_section = (f32::INFINITY, 0.0f32);
        for section in speed_sections.iter_mut() {
            if section.0 == last_section.0 {
                section.1 = last_section.1;
            } else {
                last_section = *section;
            }
        }

        // Orca: the smallest overhang distance at which a slowdown starts. When
        // no section is slower than the path's own speed there is nothing to
        // ramp towards, and `-1` tells `estimate_points_properties` not to
        // bother splitting the lines.
        let smallest_distance_with_lower_speed = speed_sections
            .iter()
            .filter(|s| s.1 <= original_speed)
            .map(|s| s.0)
            .fold(f32::INFINITY, f32::min);
        let min_distance = if smallest_distance_with_lower_speed.is_finite() {
            smallest_distance_with_lower_speed
        } else {
            -1.
        };

        let empty = LinesDistancer::<Linef>::default();
        let prev_layer = self
            .prev_layer_boundaries
            .get(&self.current_object)
            .unwrap_or(&empty);
        let extended_points =
            estimate_points_properties(&path.polyline.points, prev_layer, path.width, -1., min_distance);

        let width_inv = 1.0 / path.width;
        let no_curled = CurledExtrusions::default();
        let prev_curled = self
            .prev_curled_extrusions
            .get(&self.current_object)
            .unwrap_or(&no_curled);

        // `calculate_speed(distance)`: linear interpolation between the two
        // bracketing sections, clamped to the ends, rounded to whole mm/s.
        let calculate_speed = |distance: f32| -> f32 {
            let final_speed = if distance <= speed_sections[0].0 {
                original_speed
            } else if distance >= speed_sections[speed_sections.len() - 1].0 {
                speed_sections[speed_sections.len() - 1].1
            } else {
                let mut section_idx = 0usize;
                while distance > speed_sections[section_idx + 1].0 {
                    section_idx += 1;
                }
                let t = ((distance - speed_sections[section_idx].0)
                    / (speed_sections[section_idx + 1].0 - speed_sections[section_idx].0))
                    .clamp(0.0, 1.0);
                (1.0 - t) * speed_sections[section_idx].1 + t * speed_sections[section_idx + 1].1
            };
            final_speed.round()
        };

        let mut processed_points = Vec::with_capacity(extended_points.len());
        for i in 0..extended_points.len() {
            let curr = extended_points[i];
            let next = extended_points[if i + 1 < extended_points.len() { i + 1 } else { i }];

            let mut artificial_distance_to_curled_lines = 0.0f32;
            if slowdown_for_curled_edges {
                // Artificially inflate the overhang distance over extrusions the
                // previous layer curled up, so the head slows down for them too.
                let dist_limit = 10.0 * f64::from(path.width);
                let middle = (curr.position + next.position) * 0.5;
                let mut line_indices =
                    prev_curled.all_lines_in_radius(Point::new_scale(middle.x, middle.y), scale_(dist_limit));
                if !line_indices.is_empty() {
                    let len = (next.position - curr.position).norm();
                    // For a long line one stray curled line near its middle
                    // would slow the whole segment down for nothing, so check
                    // whether the curling actually covers enough of it. Still a
                    // rough approximation: only lines near the middle point are
                    // looked at.
                    if len > 2. {
                        let dir = (next.position - curr.position) / len;
                        let right = Vec2d::new(-dir.y, dir.x);
                        let box_of_influence = Polygon::from_points(vec![
                            Point::new_scale_vec(curr.position + right * dist_limit),
                            Point::new_scale_vec(next.position + right * dist_limit),
                            Point::new_scale_vec(next.position - right * dist_limit),
                            Point::new_scale_vec(curr.position - right * dist_limit),
                        ]);
                        let mut projected_lengths_sum = 0.0f64;
                        for &idx in &line_indices {
                            let line = prev_curled.get_line(idx);
                            let inside =
                                intersection_ln(&[line.line()], std::slice::from_ref(&box_of_influence));
                            let Some(last) = inside.last() else { continue };
                            let v = (last.b - last.a).cast::<f64>();
                            projected_lengths_sum += dir.dot(Vec2d::new(unscale_(v.x), unscale_(v.y))).abs();
                        }
                        if projected_lengths_sum < 0.4 * len {
                            line_indices.clear();
                        }
                    }

                    for &idx in &line_indices {
                        let line = prev_curled.get_line(idx);
                        let distance_from_curled =
                            unscale_(line.line().distance_to(Point::new_scale(middle.x, middle.y))) as f32;
                        let dl = dist_limit as f32;
                        // `max_curled_height_factor` from the support spot
                        // generator is the `* 10` on the layer height.
                        let dist = path.width
                            * (1.0 - (distance_from_curled / dl))
                            * (1.0 - (distance_from_curled / dl))
                            * (line.curled_height / (path.height * 10.0));
                        artificial_distance_to_curled_lines = artificial_distance_to_curled_lines.max(dist);
                    }
                }
            }

            let mut extrusion_speed = calculate_speed(curr.distance).min(calculate_speed(next.distance));
            // Orca: clamp to the path's own speed. Without this an overhang can
            // come out *faster* than the surrounding wall when the volumetric
            // limit has already pulled the wall's speed down.
            extrusion_speed = extrusion_speed.min(original_speed);

            if slowdown_for_curled_edges {
                let curled_speed = calculate_speed(artificial_distance_to_curled_lines);
                extrusion_speed = curled_speed.min(extrusion_speed);
            }

            let overlap = (1. - (curr.distance + artificial_distance_to_curled_lines) * width_inv)
                .min(1. - (next.distance + artificial_distance_to_curled_lines) * width_inv);

            processed_points.push(ProcessedPoint {
                p: Point::new_scale_vec(curr.position),
                speed: extrusion_speed,
                overlap,
            });
        }
        processed_points
    }
}

/// The `ConfigOptionFloatsOrPercents dynamic_overhang_speeds({...})` literal of
/// `GCode::_extrude`, as six percentages of `ref_speed`.
///
/// Upstream builds it twice, once per side of the
/// `slowdown_for_curled_perimeters` branch; the two differ in the last entry
/// only, and only there does the `< 0.5 -> 100%` gate not apply:
///
/// * with curled-perimeter slowdown on, entry 5 repeats `overhang_4_4_speed`
///   (so a zeroed `overhang_4_4_speed` gives `100%`, i.e. *no* slowdown at full
///   overhang);
/// * with it off, entry 5 is `bridge_speed` as a raw percentage of `ref_speed`
///   with **no** zero gate, so a zero `bridge_speed` really does mean "stop".
///
/// That asymmetry is upstream's, and it is the whole reason
/// `slowdown_for_curled_perimeters` can change the speed of a fully unsupported
/// extrusion even where nothing is curled. Pinned by
/// `tests::curled_slowdown_swaps_the_last_speed_section`.
pub fn dynamic_overhang_speed_percents(
    overhang_quarter_speeds: [f64; 4],
    bridge_speed: f64,
    ref_speed: f64,
    slowdown_for_curled_perimeters: bool,
) -> [f64; 6] {
    let gate = |v: f64| {
        if v < 0.5 {
            100.
        } else {
            v * 100. / ref_speed
        }
    };
    [
        100.,
        gate(overhang_quarter_speeds[0]),
        gate(overhang_quarter_speeds[1]),
        gate(overhang_quarter_speeds[2]),
        gate(overhang_quarter_speeds[3]),
        if slowdown_for_curled_perimeters {
            gate(overhang_quarter_speeds[3])
        } else {
            bridge_speed * 100. / ref_speed
        },
    ]
}

#[cfg(test)]
mod tests;
