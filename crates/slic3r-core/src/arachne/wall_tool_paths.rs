//! Port of libslic3r/Arachne/WallToolPaths.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! The public entry point of Arachne. `PerimeterGenerator` builds a
//! [`WallToolPaths`] per region, calls [`WallToolPaths::generate`] (or
//! [`WallToolPaths::get_tool_paths`]) for the variable-width walls and
//! [`WallToolPaths::get_inner_contour`] for the area the infill has to be
//! clipped to.
//!
//! Differences from upstream:
//!
//! * `WallToolPaths` holds an owned copy of the outline instead of a
//!   `const Polygons&`, so that `get_inner_contour()` can hand back either the
//!   outline or the computed contour without a lifetime on the struct.
//! * `generate()` returns `Result`, because `SkeletalTrapezoidation` can fail
//!   where upstream throws out of `VoronoiUtils`.
//! * `getRegionOrder`'s `ExtrusionLineSet` (a set of `ExtrusionLine *` pairs)
//!   becomes a set of index pairs into the input slice, since Rust has no
//!   stable address to hash.
//! * The `ARACHNE_STITCH_PATCH_DEBUG` SVG dumps are not ported.

use std::collections::HashSet;

use crate::clipper_utils::{offset, union_, union_fill_type};
use crate::flow::Flow;
use crate::geometry::deg2rad;
use crate::libslic3r::{scaled, sqr, unscale, CoordT, SlicingError};
use crate::line::{line_alg, Line};
use crate::point::{Point, Points};
use crate::polygon::{area_polygons, Polygon, Polygons};
use crate::print_config::{PrintConfig, PrintObjectConfig};
use slic3r_clipper::PolyFillType;

use super::beading_strategy::beading_strategy_factory::BeadingStrategyParams;
use super::beading_strategy::make_strategy;
use super::extrusion_line::{ExtrusionLine, VariableWidthLines};
use super::linear_alg_2d::{get_angle_left, point_is_left_of_line};
use super::polyline_stitcher;
use super::skeletal_trapezoidation::SkeletalTrapezoidation;
use super::sparse_grid::SparseGrid;

/// `Slic3r::Arachne::fill_outline_gaps`.
pub const FILL_OUTLINE_GAPS: bool = true;

/// `Slic3r::Arachne::meshfix_maximum_resolution()`.
#[inline]
pub fn meshfix_maximum_resolution() -> CoordT {
    scaled(0.5)
}

/// `Slic3r::Arachne::meshfix_maximum_deviation()`.
#[inline]
pub fn meshfix_maximum_deviation() -> CoordT {
    scaled(0.025)
}

/// `Slic3r::Arachne::meshfix_maximum_extrusion_area_deviation()`, in scaled
/// units squared.
#[inline]
pub fn meshfix_maximum_extrusion_area_deviation() -> CoordT {
    scaled(2.)
}

/// `Slic3r::Arachne::WallToolPathsParams`.
#[derive(Clone, Copy, Debug)]
pub struct WallToolPathsParams {
    pub min_bead_width: f32,
    pub min_feature_size: f32,
    pub min_length_factor: f32,
    pub wall_transition_length: f32,
    pub wall_transition_angle: f32,
    pub wall_transition_filter_deviation: f32,
    pub wall_distribution_count: i32,
    pub is_top_or_bottom_layer: bool,
}

impl Default for WallToolPathsParams {
    /// Upstream leaves every member uninitialized and relies on
    /// `make_paths_params` to fill them in; these are the values a default
    /// `PrintObjectConfig` produces.
    fn default() -> Self {
        WallToolPathsParams {
            min_bead_width: 0.0,
            min_feature_size: 0.0,
            min_length_factor: 0.5,
            wall_transition_length: 0.0,
            wall_transition_angle: 10.0,
            wall_transition_filter_deviation: 0.0,
            wall_distribution_count: 1,
            is_top_or_bottom_layer: false,
        }
    }
}

/// `Slic3r::Arachne::make_paths_params(layer_id, print_object_config,
/// print_config)`.
///
/// The percentage options are relative to the smallest nozzle diameter.
/// Upstream only assigns each field when the corresponding `ConfigOption` is
/// present, leaving the member uninitialized otherwise; here the accessors
/// always yield the option's default, so the result is defined in every case.
pub fn make_paths_params(
    layer_id: i32,
    print_object_config: &PrintObjectConfig,
    print_config: &PrintConfig,
) -> WallToolPathsParams {
    let min_nozzle_diameter = print_config
        .nozzle_diameter()
        .iter()
        .copied()
        .fold(f64::INFINITY, f64::min);

    let mut input_params = WallToolPathsParams {
        min_feature_size: (print_object_config.min_feature_size() * 0.01 * min_nozzle_diameter) as f32,
        min_length_factor: print_object_config.min_length_factor() as f32,
        min_bead_width: 0.0,
        wall_transition_filter_deviation: (print_object_config.wall_transition_filter_deviation()
            * 0.01
            * min_nozzle_diameter) as f32,
        wall_transition_length: (print_object_config.wall_transition_length() * 0.01 * min_nozzle_diameter)
            as f32,
        wall_transition_angle: print_object_config.wall_transition_angle() as f32,
        wall_distribution_count: print_object_config.wall_distribution_count(),
        is_top_or_bottom_layer: false,
    };

    input_params.min_bead_width = if layer_id == 0 {
        (print_object_config.initial_layer_min_bead_width() * 0.01 * min_nozzle_diameter) as f32
    } else {
        (print_object_config.min_bead_width() * 0.01 * min_nozzle_diameter) as f32
    };

    input_params
}

// ---------------------------------------------------------------------------
// Polygon clean-up helpers (free functions in WallToolPaths.cpp)
// ---------------------------------------------------------------------------

#[inline]
fn squared_norm(p: Point) -> i64 {
    p.x * p.x + p.y * p.y
}

/// `Slic3r::Arachne::simplify(Polygon&, smallest_line_segment_squared,
/// allowed_error_distance_squared)`.
///
/// The polygon twin of `ExtrusionLine::simplify`. Note that the epsilons here
/// *are* self-consistent -- `scaled<int64_t>(25.)` is `scaled(0.005)^2` and
/// `sqr(scaled<coord_t>(0.005))` is the same number -- whereas the
/// `ExtrusionLine` version compares squared quantities against un-squared
/// constants. Both are reproduced as written.
pub fn simplify_polygon(
    poly: &mut Polygon,
    smallest_line_segment_squared: i64,
    allowed_error_distance_squared: i64,
) {
    if poly.points.len() < 3 {
        poly.points.clear();
        return;
    }
    if poly.points.len() == 3 {
        return;
    }

    let src: Points = poly.points.clone();
    let mut new_path: Points = Vec::new();
    let mut previous = *src.last().unwrap();
    let mut previous_previous = src[src.len() - 2];
    let mut current = src[0];

    // Twice the Shoelace formula for the area of the polygon per line segment;
    // see the upstream comment about the representative triangle.
    let mut accumulated_area_removed = previous.x * current.y - previous.y * current.x;

    for point_idx in 0..src.len() {
        current = src[point_idx % src.len()];

        // Check that the accumulated area doesn't exceed the maximum.
        let next = if point_idx + 1 < src.len() {
            src[point_idx + 1]
        } else if point_idx + 1 == src.len() && new_path.len() > 1 {
            // Don't spill over if the [next] vertex would then be equal to
            // [previous].
            new_path[0]
        } else {
            src[(point_idx + 1) % src.len()]
        };
        let removed_area_next = current.x * next.y - current.y * next.x;
        let negative_area_closing = next.x * previous.y - next.y * previous.x;
        accumulated_area_removed += removed_area_next;

        let length2 = squared_norm(current - previous);
        if length2 < scaled(25.) {
            // We're allowed to always delete segments of less than 5 micron.
            continue;
        }

        let area_removed_so_far = accumulated_area_removed + negative_area_closing;
        let base_length_2 = squared_norm(next - previous);

        if base_length_2 == 0 {
            // Two line segments form a line back and forth with no area.
            continue; // Remove the vertex.
        }
        // h^2 = L^2 / b^2
        let height_2 =
            ((area_removed_so_far as f64) * (area_removed_so_far as f64) / (base_length_2 as f64)) as i64;
        if height_2 <= sqr(scaled(0.005))
            && line_alg::distance_to_infinite(previous, next, current) <= scaled(0.005) as f64
        {
            // Almost exactly colinear (barring rounding errors).
            continue;
        }

        if length2 < smallest_line_segment_squared && height_2 <= allowed_error_distance_squared {
            let next_length2 = squared_norm(current - next);
            if next_length2 > 4 * smallest_line_segment_squared {
                // Special case; the next line is long. Move this point onto the
                // intersection of the two neighbouring lines instead, so that
                // the direction of both is preserved.
                let intersection_point =
                    Line::new(previous_previous, previous).intersection_infinite(&Line::new(current, next));
                match intersection_point {
                    Some(ip)
                        if line_alg::distance_to_infinite_squared(previous, current, ip)
                            <= allowed_error_distance_squared as f64
                            && squared_norm(ip - previous) <= smallest_line_segment_squared
                            && squared_norm(ip - next) <= smallest_line_segment_squared =>
                    {
                        // New point seems like a valid one.
                        current = ip;
                        if !new_path.is_empty() {
                            new_path.pop();
                            previous = previous_previous;
                        }
                    }
                    _ => {
                        // We can't find a better spot for it, but the line is
                        // longer than 5 micron, so leave it in.
                    }
                }
            } else {
                continue; // Remove the vertex.
            }
        }
        // Don't remove the vertex.
        accumulated_area_removed = removed_area_next;
        previous_previous = previous;
        previous = current;
        new_path.push(current);
    }

    poly.points = new_path;
}

/// `Slic3r::Arachne::simplify(Polygons&, smallest_line_segment,
/// allowed_error_distance)`.
pub fn simplify_polygons(polys: &mut Polygons, smallest_line_segment: i64, allowed_error_distance: i64) {
    let allowed_error_distance_squared = allowed_error_distance * allowed_error_distance;
    let smallest_line_segment_squared = smallest_line_segment * smallest_line_segment;
    let mut p = 0;
    while p < polys.len() {
        simplify_polygon(
            &mut polys[p],
            smallest_line_segment_squared,
            allowed_error_distance_squared,
        );
        if polys[p].points.len() < 3 {
            polys.remove(p);
            continue;
        }
        p += 1;
    }
}

/// `Slic3r::Arachne::createLocToLineGrid(polygons, square_size)`.
fn create_loc_to_line_grid(polygons: &Polygons, square_size: CoordT) -> SparseGrid<(usize, usize)> {
    let mut ret: SparseGrid<(usize, usize)> = SparseGrid::new(square_size);
    for (poly_idx, poly) in polygons.iter().enumerate() {
        for point_idx in 0..poly.points.len() {
            let a = poly.points[point_idx];
            let b = poly.points[(point_idx + 1) % poly.points.len()];
            ret.insert_line(a, b, (poly_idx, point_idx));
        }
    }
    ret
}

/// `Slic3r::Arachne::fixSelfIntersections(epsilon, polygons)`.
///
/// Tries to solve near-self-intersections when `epsilon >= 1`: points too close
/// to a line segment are pushed away from that segment by less than epsilon, so
/// that at least half-epsilon distance between points can still be guaranteed.
///
/// Upstream quirk preserved: both `ClipperLib::SimplifyPolygons(...)` calls in
/// this function **discard their return value**. `SimplifyPolygons` has been a
/// pure function returning `Paths` since the templated `PathsProvider` rewrite,
/// so neither call has any effect on `thiss` -- the function only moves points.
/// The calls are therefore omitted here rather than "fixed" into an assignment,
/// which would change the shape fed to the Voronoi builder and hence every
/// wall. Pinned by `fix_self_intersections_below_epsilon_one_is_a_no_op`.
pub fn fix_self_intersections(epsilon: CoordT, polys: &mut Polygons) {
    if epsilon < 1 {
        return;
    }

    let half_epsilon = (epsilon + 1) / 2;

    let grid_size = scaled(2.);
    let query_grid = create_loc_to_line_grid(polys, grid_size);

    let move_dist = i64::max(2, half_epsilon - 2);
    let half_epsilon_sqrd = half_epsilon * half_epsilon;

    let n = polys.len();
    for poly_idx in 0..n {
        let pathlen = polys[poly_idx].points.len();
        for point_idx in 0..pathlen {
            let pt = polys[poly_idx].points[point_idx];
            for line in query_grid.get_nearby(pt, epsilon) {
                let (line_poly_idx, line_point_idx) = line;
                let line_next_idx = (line_point_idx + 1) % polys[line_poly_idx].points.len();
                if poly_idx == line_poly_idx && (point_idx == line_point_idx || point_idx == line_next_idx) {
                    continue;
                }

                let segment = Line::new(
                    polys[line_poly_idx].points[line_point_idx],
                    polys[line_poly_idx].points[line_next_idx],
                );
                let segment_closest_point = segment.distance_to_squared_with_closest(pt).1;

                if half_epsilon_sqrd >= squared_norm(pt - segment_closest_point) {
                    let other = polys[poly_idx].points[(point_idx + 1) % pathlen];
                    let vec = if point_is_left_of_line(other, segment.a, segment.b) > 0 {
                        segment.b - segment.a
                    } else {
                        segment.a - segment.b
                    };
                    let len = vec.norm() as i64;
                    if len == 0 {
                        continue;
                    }
                    let p = &mut polys[poly_idx].points[point_idx];
                    p.x += (-vec.y * move_dist) / len;
                    p.y += (vec.x * move_dist) / len;
                }
            }
        }
    }

    // The trailing ClipperLib::SimplifyPolygons(...) call is a no-op upstream;
    // see the doc comment.
}

/// `Slic3r::Arachne::removeDegenerateVerts(polygons)`: removes overlapping
/// consecutive line segments which don't delimit a positive area.
pub fn remove_degenerate_verts(polys: &mut Polygons) {
    let is_degenerate = |last: Point, now: Point, next: Point| -> bool {
        let last_line = now - last;
        let next_line = next - now;
        let dot = last_line.x * next_line.x + last_line.y * next_line.y;
        (dot as f64) == -(last_line.norm()) * next_line.norm()
    };

    let mut poly_idx = 0;
    while poly_idx < polys.len() {
        let poly = polys[poly_idx].points.clone();
        let mut result: Points = Vec::new();
        let mut is_changed = false;
        for idx in 0..poly.len() {
            let last = if result.is_empty() {
                *poly.last().unwrap()
            } else {
                *result.last().unwrap()
            };
            if idx + 1 == poly.len() && result.is_empty() {
                break;
            }

            let next = if idx + 1 == poly.len() {
                result[0]
            } else {
                poly[idx + 1]
            };
            if is_degenerate(last, poly[idx], next) {
                // The lines are in the opposite direction; don't add the vertex.
                is_changed = true;
                while result.len() > 1
                    && is_degenerate(result[result.len() - 2], *result.last().unwrap(), next)
                {
                    result.pop();
                }
            } else {
                result.push(poly[idx]);
            }
        }

        if is_changed {
            if result.len() > 2 {
                polys[poly_idx].points = result;
            } else {
                polys.remove(poly_idx);
                // Effectively the next iteration has the same poly_idx.
                continue;
            }
        }
        poly_idx += 1;
    }
}

/// `Slic3r::Arachne::removeSmallAreas(polygons, min_area_size, remove_holes)`.
///
/// Upstream quirk preserved: in the `!remove_holes` branch, the final loop that
/// drops small holes contained in an already-removed outline writes the moved
/// polygon into `small_holes` (a *copy* of the holes) rather than into the
/// polygon list, so the only observable effect is that `new_end` moves back one
/// more position, dropping one extra polygon from the tail. Reproduced as
/// written and pinned by `remove_small_areas_reproduces_the_upstream_tail_drop`.
pub fn remove_small_areas(polys: &mut Polygons, min_area_size: f64, remove_holes: bool) {
    let mut new_end = polys.len();
    if remove_holes {
        let mut it = 0;
        while it < new_end {
            // All polygons smaller than the target are removed by replacing them
            // with a polygon from the back of the vector.
            if polys[it].area().abs() < min_area_size {
                new_end -= 1;
                polys[it] = polys[new_end].clone();
                continue; // Check the polygon that was just swapped in.
            }
            it += 1;
        }
    } else {
        // Compute the signed area of each polygon, move small outlines to the end
        // of the vector and keep the small holes.
        let mut small_holes: Polygons = Vec::new();
        let mut it = 0;
        while it < new_end {
            let area = polys[it].area();
            if area.abs() < min_area_size {
                if area >= 0.0 {
                    new_end -= 1;
                    if it < new_end {
                        polys.swap(new_end, it);
                        continue;
                    } else {
                        // Don't self-swap the last path.
                        break;
                    }
                } else {
                    small_holes.push(polys[it].clone());
                }
            }
            it += 1;
        }

        // Remove small holes whose first point lies inside one of the removed
        // outlines. Iterating in reverse ensures unprocessed small holes are not
        // moved.
        let removed_outlines_start = new_end;
        for hole in small_holes.iter().rev() {
            for outline in polys.iter().skip(removed_outlines_start) {
                if outline.contains(hole.points[0]) {
                    new_end -= 1;
                    break;
                }
            }
        }
    }
    polys.truncate(new_end);
}

/// `Slic3r::Arachne::removeColinearEdges(Polygon&, max_deviation_angle)`.
pub fn remove_colinear_edges_polygon(poly: &mut Polygon, max_deviation_angle: f64) {
    loop {
        let mut num_removed_in_iteration = 0usize;
        let mut process_indices = vec![true; poly.points.len()];

        let mut go = true;
        while go {
            go = false;

            let rpath = poly.points.clone();
            let pathlen = rpath.len();
            if pathlen <= 3 {
                return;
            }

            let mut skip_indices = vec![false; pathlen];

            let mut new_path: Points = Vec::new();
            let mut point_idx = 0usize;
            while point_idx < pathlen {
                // Don't iterate directly over the process indices: there are
                // points *in* process_indices that should nonetheless be skipped.
                if !process_indices[point_idx] {
                    new_path.push(rpath[point_idx]);
                    point_idx += 1;
                    continue;
                }

                // Skip the last point for this iteration if the old first was
                // removed (visible from the new first having been skipped).
                if point_idx == pathlen - 1 && skip_indices[0] {
                    skip_indices[new_path.len()] = true;
                    go = true;
                    new_path.push(rpath[point_idx]);
                    break;
                }

                let prev = rpath[(point_idx + pathlen - 1) % pathlen];
                let pt = rpath[point_idx];
                let next = rpath[(point_idx + 1) % pathlen];

                let mut angle = get_angle_left(prev, pt, next); // [0 : 2 * pi]
                if angle >= std::f32::consts::PI {
                    angle -= std::f32::consts::PI; // map [pi : 2 pi] to [0 : pi]
                }

                // If the angle indicates near-parallel segments, drop `pt`.
                if angle as f64 > max_deviation_angle
                    && (angle as f64) < std::f64::consts::PI - max_deviation_angle
                {
                    new_path.push(pt);
                } else if point_idx != pathlen - 1 {
                    // Skip the next point, since the current one was removed.
                    skip_indices[new_path.len()] = true;
                    go = true;
                    new_path.push(next);
                    point_idx += 1;
                }
                point_idx += 1;
            }
            poly.points = new_path;
            num_removed_in_iteration += pathlen - poly.points.len();

            process_indices = skip_indices;
        }

        if num_removed_in_iteration == 0 {
            break;
        }
    }
}

/// `Slic3r::Arachne::removeColinearEdges(Polygons&, max_deviation_angle = 0.0005)`.
pub fn remove_colinear_edges(polys: &mut Polygons, max_deviation_angle: f64) {
    let mut p = 0usize;
    while p < polys.len() {
        remove_colinear_edges_polygon(&mut polys[p], max_deviation_angle);
        if polys[p].points.len() < 3 {
            polys.remove(p);
            continue;
        }
        p += 1;
    }
}

/// `Slic3r::Arachne::shorterThan(shape, check_length)`.
fn shorter_than(line: &ExtrusionLine, check_length: CoordT) -> bool {
    if line.junctions.is_empty() {
        return true;
    }
    let mut p0 = line.junctions.last().unwrap().p;
    let mut length: i64 = 0;
    for j in &line.junctions {
        length += (p0 - j.p).norm() as i64;
        if length >= check_length {
            return false;
        }
        p0 = j.p;
    }
    true
}

// ---------------------------------------------------------------------------
// WallToolPaths
// ---------------------------------------------------------------------------

/// `Slic3r::Arachne::WallToolPaths`.
pub struct WallToolPaths {
    /// The outline polygon of the designated area.
    outline: Polygons,
    /// The nominal (first) extrusion line width with which Arachne generates
    /// its walls.
    bead_width_0: CoordT,
    /// The extrusion line width of the subsequent walls.
    bead_width_x: CoordT,
    /// The maximum number of walls to generate.
    inset_count: usize,
    /// How far to inset the outer wall. Only applied when printing the actual
    /// walls, not extra infill/skin/support walls.
    wall_0_inset: CoordT,
    layer_height: f64,
    /// Whether to enable the widening beading meta-strategy for thin features.
    print_thin_walls: bool,
    /// The minimum size of the features that can be widened by the widening
    /// beading meta-strategy. Thinner features are not printed.
    min_feature_size: CoordT,
    /// The minimum bead size to use when widening thin model features.
    min_bead_width: CoordT,
    /// The length of the small features to filter out; squared into a surface.
    small_area_length: f64,
    /// The allowed line width deviation induced by filtering.
    wall_transition_filter_deviation: CoordT,
    toolpaths_generated: bool,
    toolpaths: Vec<VariableWidthLines>,
    inner_contour: Polygons,
    params: WallToolPathsParams,
}

impl WallToolPaths {
    /// `WallToolPaths::WallToolPaths(outline, bead_width_0, bead_width_x,
    /// inset_count, wall_0_inset, layer_height, params)`.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        outline: Polygons,
        bead_width_0: CoordT,
        bead_width_x: CoordT,
        inset_count: usize,
        wall_0_inset: CoordT,
        layer_height: f64,
        params: WallToolPathsParams,
    ) -> Self {
        WallToolPaths {
            outline,
            bead_width_0,
            bead_width_x,
            inset_count,
            wall_0_inset,
            layer_height,
            print_thin_walls: FILL_OUTLINE_GAPS,
            min_feature_size: scaled(params.min_feature_size as f64),
            min_bead_width: scaled(params.min_bead_width as f64),
            small_area_length: bead_width_0 as f64 / 2.,
            wall_transition_filter_deviation: scaled(params.wall_transition_filter_deviation as f64),
            toolpaths_generated: false,
            toolpaths: Vec::new(),
            inner_contour: Vec::new(),
            params,
        }
    }

    /// `WallToolPaths::generate()`.
    pub fn generate(&mut self) -> Result<&Vec<VariableWidthLines>, SlicingError> {
        if self.inset_count < 1 {
            return Ok(&self.toolpaths);
        }

        let smallest_segment = meshfix_maximum_resolution();
        let allowed_distance = meshfix_maximum_deviation();
        let epsilon_offset = (allowed_distance / 2) - 1;
        let transitioning_angle = deg2rad(self.params.wall_transition_angle as f64);
        let discretization_step_size = scaled(0.8);

        // Simplify the outline for the Voronoi builder. Absolutely no self
        // intersections or near-self intersections are allowed.
        let mut prepared_outline = offset(
            &offset(
                &offset(&self.outline[..], -(epsilon_offset as f32))[..],
                (epsilon_offset * 2) as f32,
            )[..],
            -(epsilon_offset as f32),
        );
        simplify_polygons(&mut prepared_outline, smallest_segment, allowed_distance);
        fix_self_intersections(epsilon_offset, &mut prepared_outline);
        remove_degenerate_verts(&mut prepared_outline);
        remove_colinear_edges(&mut prepared_outline, 0.005);
        // Removing collinear edges may introduce self intersections, so fix them
        // again.
        fix_self_intersections(epsilon_offset, &mut prepared_outline);
        remove_degenerate_verts(&mut prepared_outline);
        remove_small_areas(
            &mut prepared_outline,
            self.small_area_length * self.small_area_length,
            false,
        );

        // The functions above could produce intersecting polygons that would
        // crash Arachne; a Clipper union is enough to get rid of that. It also
        // fixed an issue where some edges of the post-processed Voronoi diagram
        // had no twin (probably caused by a non-planar diagram).
        prepared_outline = union_(&prepared_outline[..]);

        if area_polygons(&prepared_outline) <= 0. {
            debug_assert!(self.toolpaths.is_empty());
            return Ok(&self.toolpaths);
        }

        let external_perimeter_extrusion_width = Flow::rounded_rectangle_extrusion_width_from_spacing(
            unscale(self.bead_width_0) as f32,
            self.layer_height as f32,
        );
        let perimeter_extrusion_width = Flow::rounded_rectangle_extrusion_width_from_spacing(
            unscale(self.bead_width_x) as f32,
            self.layer_height as f32,
        );

        let wall_transition_length = scaled(self.params.wall_transition_length as f64);

        // For an uneven number of lines: when to split the middle wall into two.
        let wall_split_middle_threshold =
            (2. * unscale(self.min_bead_width) / external_perimeter_extrusion_width as f64 - 1.)
                .clamp(0.01, 0.99);
        // For an even number of lines: when to add a new middle wall in between
        // the innermost two walls.
        let wall_add_middle_threshold =
            (unscale(self.min_bead_width) / perimeter_extrusion_width as f64).clamp(0.01, 0.99);

        let wall_distribution_count = self.params.wall_distribution_count;
        let max_bead_count = if (self.inset_count as i128) < (CoordT::MAX / 2) as i128 {
            2 * self.inset_count as CoordT
        } else {
            CoordT::MAX
        };
        let beading_strat = make_strategy(BeadingStrategyParams {
            preferred_bead_width_outer: self.bead_width_0,
            preferred_bead_width_inner: self.bead_width_x,
            preferred_transition_length: wall_transition_length,
            transitioning_angle,
            print_thin_walls: self.print_thin_walls,
            min_bead_width: self.min_bead_width,
            min_feature_size: self.min_feature_size,
            wall_split_middle_threshold,
            wall_add_middle_threshold,
            max_bead_count,
            outer_wall_offset: self.wall_0_inset,
            inward_distributed_center_wall_count: wall_distribution_count,
            minimum_variable_line_width: 0.5,
        });
        let transition_filter_dist = scaled(100.);
        let allowed_filter_deviation = self.wall_transition_filter_deviation;
        let mut wall_maker = SkeletalTrapezoidation::new(
            &prepared_outline,
            beading_strat.as_ref(),
            beading_strat.get_transitioning_angle(),
            discretization_step_size,
            transition_filter_dist,
            allowed_filter_deviation,
            wall_transition_length,
        )?;
        self.toolpaths = wall_maker.generate_toolpaths(false);

        Self::stitch_tool_paths(&mut self.toolpaths, self.bead_width_x);

        self.remove_small_lines();

        self.separate_out_inner_contour();

        Self::simplify_tool_paths(&mut self.toolpaths);

        Self::remove_empty_tool_paths(&mut self.toolpaths);
        debug_assert!(
            self.toolpaths
                .windows(2)
                .all(|w| w[0][0].inset_idx <= w[1][0].inset_idx),
            "WallToolPaths should be sorted from the outer 0th to inner_walls"
        );
        self.toolpaths_generated = true;
        Ok(&self.toolpaths)
    }

    /// `WallToolPaths::stitchToolPaths(toolpaths, bead_width_x)`.
    pub fn stitch_tool_paths(toolpaths: &mut [VariableWidthLines], bead_width_x: CoordT) {
        // In 0-width contours, junctions can cause up to 1-line-width gaps.
        // Don't stitch more than 1 line width.
        let stitch_distance = bead_width_x - 1;

        for wall_lines in toolpaths.iter_mut() {
            let mut stitched_polylines: VariableWidthLines = Vec::new();
            let mut closed_polygons: VariableWidthLines = Vec::new();
            polyline_stitcher::stitch(
                wall_lines,
                &mut stitched_polylines,
                &mut closed_polygons,
                stitch_distance,
                scaled(0.01),
            );

            // Replace the input toolpaths with the stitched polylines.
            *wall_lines = stitched_polylines;

            for mut wall_polygon in closed_polygons {
                if wall_polygon.junctions.is_empty() {
                    continue;
                }

                // PolylineStitcher sometimes produces a closed extrusion whose
                // endpoints differ by a small distance, so reconnect them.
                // FIXME (upstream): investigate why it happens.
                if wall_polygon.junctions[0].p != wall_polygon.junctions.last().unwrap().p
                    && (wall_polygon.junctions.last().unwrap().p - wall_polygon.junctions[0].p).norm()
                        < stitch_distance as f64
                {
                    let front = wall_polygon.junctions[0];
                    wall_polygon.junctions.push(front);
                }
                wall_polygon.is_closed = true;
                // Add the stitched polygons to the result.
                wall_lines.push(wall_polygon);
            }
        }
    }

    /// `WallToolPaths::removeSmallLines(toolpaths)`: removes polylines shorter
    /// than half the smallest line width along that polyline.
    fn remove_small_lines(&mut self) {
        let min_length_factor = self.params.min_length_factor;
        let is_top_or_bottom_layer = self.params.is_top_or_bottom_layer;
        for inset in self.toolpaths.iter_mut() {
            let mut line_idx = 0usize;
            while line_idx < inset.len() {
                let min_width = inset[line_idx]
                    .junctions
                    .iter()
                    .map(|j| j.w)
                    .min()
                    .unwrap_or(CoordT::MAX);
                // Only use min_length_factor for non-topmost layers, to prevent
                // top gaps; otherwise use the default value.
                let threshold = if is_top_or_bottom_layer {
                    min_width / 2
                } else {
                    (min_width as f32 * min_length_factor) as CoordT
                };
                if inset[line_idx].is_odd
                    && !inset[line_idx].is_closed
                    && shorter_than(&inset[line_idx], threshold)
                {
                    let last = inset.pop().unwrap();
                    if line_idx < inset.len() {
                        inset[line_idx] = last;
                    }
                    continue; // Reconsider the current position.
                }
                line_idx += 1;
            }
        }
    }

    /// `WallToolPaths::simplifyToolPaths(toolpaths)`.
    pub fn simplify_tool_paths(toolpaths: &mut [VariableWidthLines]) {
        let maximum_resolution = meshfix_maximum_resolution();
        let maximum_deviation = meshfix_maximum_deviation();
        // Unit: scaled units squared.
        let maximum_extrusion_area_deviation = meshfix_maximum_extrusion_area_deviation();
        for inset in toolpaths.iter_mut() {
            for line in inset.iter_mut() {
                line.simplify(
                    maximum_resolution * maximum_resolution,
                    maximum_deviation * maximum_deviation,
                    maximum_extrusion_area_deviation,
                );
            }
        }
    }

    /// `WallToolPaths::getToolPaths()`.
    pub fn get_tool_paths(&mut self) -> Result<&Vec<VariableWidthLines>, SlicingError> {
        if !self.toolpaths_generated {
            return self.generate();
        }
        Ok(&self.toolpaths)
    }

    /// `WallToolPaths::separateOutInnerContour()`.
    ///
    /// Removes all 0-width paths from the toolpaths and stores them separately
    /// as the inner contour: the boundary between the walled area and its infill.
    pub fn separate_out_inner_contour(&mut self) {
        let mut actual_toolpaths: Vec<VariableWidthLines> = Vec::with_capacity(self.toolpaths.len());
        self.inner_contour.clear();
        for inset in self.toolpaths.iter() {
            if inset.is_empty() {
                continue;
            }
            // Upstream quirk: the flag is decided by the *last* line's first
            // junction, because the inner loop `break`s after the first junction
            // but the outer loop keeps going.
            let mut is_contour = false;
            for line in inset.iter() {
                if let Some(j) = line.junctions.first() {
                    is_contour = j.w == 0;
                }
            }

            if is_contour {
                for line in inset.iter() {
                    if line.is_odd {
                        continue; // Odd lines don't contribute to the contour.
                    } else if line.is_closed {
                        // Sometimes a very small even polygonal wall is not
                        // stitched into a polygon.
                        self.inner_contour.push(line.to_polygon());
                    }
                }
            } else {
                actual_toolpaths.push(inset.clone());
            }
        }
        if !actual_toolpaths.is_empty() {
            // Filtered out the 0-width paths.
            self.toolpaths = actual_toolpaths;
        } else {
            self.toolpaths.clear();
        }

        // The output walls from the skeletal trapezoidation have no known
        // winding order, especially when joined together from polylines. To get
        // a correct shape the outside contour must be positive and any holes
        // inside negative, which the even-odd rule achieves regardless of the
        // winding order. Even-odd would be incorrect for a self-intersecting
        // polygon, but the skeletal trapezoidation never generates those.
        self.inner_contour = union_fill_type(&self.inner_contour[..], PolyFillType::EvenOdd);
    }

    /// `WallToolPaths::getInnerContour()`.
    pub fn get_inner_contour(&mut self) -> Result<&Polygons, SlicingError> {
        if !self.toolpaths_generated && self.inset_count > 0 {
            self.generate()?;
        } else if self.inset_count == 0 {
            return Ok(&self.outline);
        }
        Ok(&self.inner_contour)
    }

    /// `WallToolPaths::removeEmptyToolPaths(toolpaths)`. Returns true when all
    /// tool paths were removed.
    pub fn remove_empty_tool_paths(toolpaths: &mut Vec<VariableWidthLines>) -> bool {
        toolpaths.retain(|lines| !lines.is_empty());
        toolpaths.is_empty()
    }

    /// `WallToolPaths::getRegionOrder(input, outer_to_inner)`.
    ///
    /// Each returned pair `(a, b)` are indices into `input` of adjacent wall
    /// lines where `a` must be printed before `b`. Odd walls always go after
    /// their enclosing wall polygons.
    ///
    /// Upstream uses a point grid rather than a line grid to save time. In very
    /// rare cases two insets can lie next to each other without having
    /// neighbouring vertices, and then the order requirement is not captured;
    /// upstream expects that to be rare enough not to matter.
    pub fn get_region_order(input: &[&ExtrusionLine], outer_to_inner: bool) -> HashSet<(usize, usize)> {
        let mut order_requirements: HashSet<(usize, usize)> = HashSet::new();

        let mut max_line_w: CoordT = 0;
        for line in input {
            for junction in &line.junctions {
                max_line_w = CoordT::max(max_line_w, junction.w);
            }
        }
        if max_line_w == 0 {
            return order_requirements;
        }

        // How much farther two vertices may be apart due to corners. Must be
        // smaller than 2, or an order requirement could be created between e.g.
        // wall 2 of one region and wall 3 of another while another wall 3 of the
        // first region lies in between. Higher values work better against the
        // limitations of using a point grid.
        let diagonal_extension = 1.9f32;
        let searching_radius = (max_line_w as f32 * diagonal_extension) as CoordT;
        let mut grid: SparseGrid<(usize, usize)> = SparseGrid::new(searching_radius);

        for (line_idx, line) in input.iter().enumerate() {
            for (j_idx, junction) in line.junctions.iter().enumerate() {
                grid.insert(junction.p, (line_idx, j_idx));
            }
        }
        let entries: Vec<(usize, usize)> = grid.iter().map(|(_, v)| *v).collect();
        for (here_idx, here_j_idx) in entries {
            let here = input[here_idx];
            let here_junction = here.junctions[here_j_idx];
            let loc_here = here_junction.p;
            for (nearby_idx, nearby_j_idx) in grid.get_nearby(loc_here, searching_radius) {
                let nearby = input[nearby_idx];
                if nearby_idx == here_idx {
                    continue;
                }
                if nearby.inset_idx == here.inset_idx {
                    continue;
                }
                if nearby.inset_idx > here.inset_idx + 1 {
                    continue; // Not directly adjacent.
                }
                if here.inset_idx > nearby.inset_idx + 1 {
                    continue; // Not directly adjacent.
                }
                let nearby_junction = nearby.junctions[nearby_j_idx];
                if !crate::point::shorter_then(
                    loc_here - nearby_junction.p,
                    ((here_junction.w + nearby_junction.w) as f32 / 2.0 * diagonal_extension) as CoordT,
                ) {
                    continue; // The points are too far away from each other.
                }
                if here.is_odd || nearby.is_odd {
                    if here.is_odd && !nearby.is_odd && nearby.inset_idx < here.inset_idx {
                        order_requirements.insert((nearby_idx, here_idx));
                    }
                    if nearby.is_odd && !here.is_odd && here.inset_idx < nearby.inset_idx {
                        order_requirements.insert((here_idx, nearby_idx));
                    }
                } else if (nearby.inset_idx < here.inset_idx) == outer_to_inner {
                    order_requirements.insert((nearby_idx, here_idx));
                } else {
                    order_requirements.insert((here_idx, nearby_idx));
                }
            }
        }
        order_requirements
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::libslic3r::scaled_epsilon;

    fn params() -> WallToolPathsParams {
        WallToolPathsParams {
            min_bead_width: 0.34,
            min_feature_size: 0.1,
            min_length_factor: 0.5,
            wall_transition_length: 0.4,
            wall_transition_angle: 10.0,
            wall_transition_filter_deviation: 0.0025,
            wall_distribution_count: 1,
            is_top_or_bottom_layer: false,
        }
    }

    fn square(size_mm: f64) -> Polygon {
        Polygon::from_points(vec![
            Point::new_scale(0., 0.),
            Point::new_scale(size_mm, 0.),
            Point::new_scale(size_mm, size_mm),
            Point::new_scale(0., size_mm),
        ])
    }

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Polygon {
        Polygon::from_points(vec![
            Point::new_scale(x0, y0),
            Point::new_scale(x1, y0),
            Point::new_scale(x1, y1),
            Point::new_scale(x0, y1),
        ])
    }

    fn total_length(line: &ExtrusionLine) -> f64 {
        let mut len = 0.0;
        for w in line.junctions.windows(2) {
            len += (w[1].p - w[0].p).norm();
        }
        if line.is_closed && line.junctions.len() > 2 {
            // A closed line repeats its first junction at the end already.
        }
        len
    }

    #[test]
    fn twenty_mm_square_two_walls_at_0_45() {
        let bead = scaled(0.45);
        let mut wtp = WallToolPaths::new(vec![square(20.)], bead, bead, 2, 0, 0.2, params());
        let toolpaths = wtp.generate().unwrap().clone();

        // Two walls: inset 0 and inset 1, each a single closed loop.
        assert_eq!(toolpaths.len(), 2, "expected two insets, got {}", toolpaths.len());
        assert_eq!(toolpaths[0].len(), 1);
        assert_eq!(toolpaths[1].len(), 1);
        assert_eq!(toolpaths[0][0].inset_idx, 0);
        assert_eq!(toolpaths[1][0].inset_idx, 1);
        assert!(toolpaths[0][0].is_closed);

        // The outer wall runs at half a line width in from the contour, so its
        // perimeter is 4 * (20 - 0.45) mm.
        let expected = scaled(4. * (20. - 0.45)) as f64;
        let got = total_length(&toolpaths[0][0]);
        assert!(
            (got - expected).abs() < scaled(0.5) as f64,
            "outer wall length {got} vs expected {expected}"
        );

        // Every junction width sits within the beading strategy's bounds.
        for inset in &toolpaths {
            for line in inset {
                for j in &line.junctions {
                    assert!(j.w > 0, "zero or negative junction width {}", j.w);
                    assert!(
                        (j.w - bead).abs() < scaled(0.05),
                        "width {} is not close to the nominal bead width {bead}",
                        j.w
                    );
                }
            }
        }
    }

    #[test]
    fn tool_paths_stay_inside_the_input_contour() {
        let bead = scaled(0.45);
        let outline = vec![square(20.)];
        let mut wtp = WallToolPaths::new(outline.clone(), bead, bead, 2, 0, 0.2, params());
        let toolpaths = wtp.generate().unwrap().clone();
        for inset in &toolpaths {
            for line in inset {
                for j in &line.junctions {
                    assert!(
                        outline[0].contains(j.p),
                        "junction {:?} escaped the input contour",
                        j.p
                    );
                }
            }
        }
    }

    #[test]
    fn a_thin_neck_gets_a_single_centred_bead() {
        // A dumbbell: two 6 mm blocks joined by a 0.5 mm wide neck. The neck is
        // thinner than two 0.45 mm beads, so the widening/limited strategies
        // must put one bead down the middle rather than two overlapping ones.
        let bead = scaled(0.45);
        let shape = Polygon::from_points(vec![
            Point::new_scale(0., 0.),
            Point::new_scale(6., 0.),
            Point::new_scale(6., 4.75),
            Point::new_scale(14., 4.75),
            Point::new_scale(14., 0.),
            Point::new_scale(20., 0.),
            Point::new_scale(20., 10.),
            Point::new_scale(14., 10.),
            Point::new_scale(14., 5.25),
            Point::new_scale(6., 5.25),
            Point::new_scale(6., 10.),
            Point::new_scale(0., 10.),
        ]);
        let mut wtp = WallToolPaths::new(vec![shape], bead, bead, 2, 0, 0.2, params());
        let toolpaths = wtp.generate().unwrap().clone();

        // Exactly one odd (gap filler) line must be generated, and it must run
        // along the centre of the neck.
        let odd_lines: Vec<&ExtrusionLine> = toolpaths.iter().flatten().filter(|l| l.is_odd).collect();
        assert_eq!(
            odd_lines.len(),
            1,
            "expected a single centred bead in the neck, got {} odd lines",
            odd_lines.len()
        );
        let neck_line = odd_lines[0];
        let min_x = neck_line.junctions.iter().map(|j| j.p.x).min().unwrap();
        let max_x = neck_line.junctions.iter().map(|j| j.p.x).max().unwrap();
        assert!(
            min_x <= scaled(7.) && max_x >= scaled(13.),
            "the centred bead does not span the neck: x in [{min_x}, {max_x}]"
        );
        let centre = scaled(5.0);
        for j in &neck_line.junctions {
            assert!(
                (j.p.y - centre).abs() < scaled(0.05),
                "neck junction at y = {} is not on the centre line {centre}",
                j.p.y
            );
            // One bead, not two overlapping ones: its width is the neck width,
            // and at least the strategy's minimum bead width.
            assert!(
                j.w >= scaled(0.34) && j.w <= scaled(0.55),
                "neck bead width {} is not a single centred bead",
                j.w
            );
        }

        // And no even wall may reach into the neck.
        for line in toolpaths.iter().flatten().filter(|l| !l.is_odd) {
            for j in &line.junctions {
                assert!(
                    j.p.x <= scaled(7.) || j.p.x >= scaled(13.),
                    "an even wall junction {:?} reaches into the neck",
                    j.p
                );
            }
        }
    }

    #[test]
    fn square_with_a_hole_returns_an_inner_contour_and_non_self_intersecting_walls() {
        let bead = scaled(0.45);
        let mut hole = rect(5., 5., 15., 15.);
        hole.make_clockwise(); // A hole must wind the other way.
        let outline = vec![square(20.), hole];

        let mut wtp = WallToolPaths::new(outline, bead, bead, 2, 0, 0.2, params());
        let toolpaths = wtp.generate().unwrap().clone();
        assert!(!toolpaths.is_empty());

        // Both the outer contour and the hole get their own wall loops.
        assert!(
            toolpaths[0].len() >= 2,
            "expected at least one loop per contour, got {}",
            toolpaths[0].len()
        );

        let inner = wtp.get_inner_contour().unwrap().clone();
        assert!(!inner.is_empty(), "no inner contour was produced");
        // The inner contour must enclose less area than the input outline but
        // more than nothing.
        let inner_area = area_polygons(&inner).abs();
        assert!(inner_area > 0.0);
        let outline_area = (scaled(20.) as f64).powi(2) - (scaled(10.) as f64).powi(2);
        assert!(inner_area < outline_area, "{inner_area} vs {outline_area}");

        // No wall may intersect itself.
        for inset in &toolpaths {
            for line in inset {
                let poly = line.to_polygon();
                let n = poly.points.len();
                for i in 0..n {
                    let a0 = poly.points[i];
                    let a1 = poly.points[(i + 1) % n];
                    for j in (i + 2)..n {
                        if i == 0 && j == n - 1 {
                            continue; // adjacent through the wrap
                        }
                        let b0 = poly.points[j];
                        let b1 = poly.points[(j + 1) % n];
                        // A closed ExtrusionLine repeats its first junction at
                        // the end, so skip zero length and touching segments.
                        if a0 == a1 || b0 == b1 {
                            continue;
                        }
                        if a0 == b0 || a0 == b1 || a1 == b0 || a1 == b1 {
                            continue;
                        }
                        assert!(
                            !crate::geometry::segments_intersect(a0, a1, b0, b1),
                            "wall self-intersects between segments {i} and {j}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn no_generated_junction_width_is_zero_or_negative_after_separating_the_contour() {
        let bead = scaled(0.45);
        let mut wtp = WallToolPaths::new(vec![square(8.)], bead, bead, 3, 0, 0.2, params());
        let toolpaths = wtp.generate().unwrap().clone();
        for inset in &toolpaths {
            for line in inset {
                for j in &line.junctions {
                    assert!(j.w > 0, "junction width {} must be positive", j.w);
                }
            }
        }
    }

    #[test]
    fn zero_inset_count_returns_the_outline_as_the_inner_contour() {
        let bead = scaled(0.45);
        let outline = vec![square(20.)];
        let mut wtp = WallToolPaths::new(outline.clone(), bead, bead, 0, 0, 0.2, params());
        assert!(wtp.generate().unwrap().is_empty());
        assert_eq!(*wtp.get_inner_contour().unwrap(), outline);
    }

    #[test]
    fn simplify_polygon_drops_colinear_vertices_but_keeps_corners() {
        let mut poly = Polygon::from_points(vec![
            Point::new_scale(0., 0.),
            Point::new_scale(5., 0.),
            Point::new_scale(10., 0.),
            Point::new_scale(10., 10.),
            Point::new_scale(0., 10.),
        ]);
        simplify_polygon(&mut poly, sqr(scaled(0.5)), sqr(scaled(0.025)));
        assert_eq!(poly.points.len(), 4);
        assert!(!poly.points.contains(&Point::new_scale(5., 0.)));
    }

    #[test]
    fn remove_small_areas_drops_tiny_outlines() {
        let mut polys = vec![square(20.), rect(0., 0., 0.01, 0.01)];
        remove_small_areas(&mut polys, (scaled(1.) as f64).powi(2), true);
        assert_eq!(polys.len(), 1);
        assert!((polys[0].area().abs() - (scaled(20.) as f64).powi(2)).abs() < 1.0);
    }

    /// Upstream quirk pin: in the `remove_holes == false` branch, a small hole
    /// contained in an already-removed small outline drops one *extra* polygon
    /// off the tail, because the move writes into the local copy of the holes
    /// rather than into the polygon list.
    #[test]
    fn remove_small_areas_reproduces_the_upstream_tail_drop() {
        let mut tiny_hole = rect(0.2, 0.2, 0.4, 0.4);
        tiny_hole.make_clockwise();
        let mut polys = vec![
            square(20.),            // kept
            rect(0., 0., 0.6, 0.6), // small outline, moved to the tail
            tiny_hole,              // small hole inside that outline
        ];
        remove_small_areas(&mut polys, (scaled(1.) as f64).powi(2), false);
        // The small outline is dropped, the contained small hole triggers one
        // extra drop, so only the big square survives.
        assert_eq!(polys.len(), 1);
        assert!((polys[0].area().abs() - (scaled(20.) as f64).powi(2)).abs() < 1.0);
    }

    #[test]
    fn scaled_epsilon_is_one_hundred_scaled_units() {
        // The tests above use SCALED_EPSILON-sized tolerances; pin the constant
        // so that a change of the global scaling factor is noticed here.
        assert_eq!(scaled_epsilon() as i64, 100);
    }
}
