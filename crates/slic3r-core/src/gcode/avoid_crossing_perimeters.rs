//! Port of libslic3r/GCode/AvoidCrossingPerimeters.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! Routes a travel move around the perimeters of the layer it would otherwise
//! cross, so the nozzle does not scar a wall that has already been printed.
//! Driven by `reduce_crossing_wall`; the detour is thrown away again when it is
//! longer than `max_travel_detour_distance`.
//!
//! # Ownership model
//!
//! Upstream reaches through `gcodegen.layer()->object()->print()` for almost
//! everything. This crate keeps no back pointers (see [`crate::layer`]), so the
//! same values arrive explicitly in a [`TravelContext`].
//!
//! # Deviations
//!
//! * Upstream's `Boundary` caches an `EdgeGrid::Grid` next to the `Polygons` it
//!   was built from. The ported [`Grid`] borrows its polygons, so a struct
//!   holding both would be self-referential; this crate uses no `unsafe`, so the
//!   grid is rebuilt from the cached polygons where it is needed
//!   ([`Boundary::build_grid`], [`AvoidCrossingPerimeters::build_grid_lslice`]).
//!   The expensive half of `init_boundary` - the variable inner offset, the
//!   resampling and [`contour_distance`] - is still computed once per layer, and
//!   the output is identical; only the cost differs.
//! * `check_if_could_cross_perimeters` does not exist at this pin; it is a
//!   PrusaSlicer-only entry point. Orca's equivalent guard is
//!   [`any_expolygon_contains_line`] - "is the whole travel inside one island" -
//!   which `travel_to` uses to decide whether a detour is needed at all, and that
//!   is ported.
//! * Debug SVG output (`AVOID_CROSSING_PERIMETERS_DEBUG_OUTPUT`,
//!   `export_travel_to_svg`) is not ported.
//! * `INCLUDE_SUPPORTS_IN_BOUNDARY` is not defined upstream, so the
//!   support-island branches of `get_boundary` / `get_boundary_external` are not
//!   ported. The `#if 0` second half of the file (the older
//!   `simplify_travel_heuristics` / `split_expolygon` implementation, ~330 lines)
//!   is dead upstream and is not ported either.

use std::collections::HashSet;

use crate::bounding_box::{BoundingBox, BoundingBoxf};
use crate::clipper_utils::{
    diff_ex, expand, offset, offset_ex, union_ex, variable_offset_inner_ex, ApplySafetyOffset,
};
use crate::config::FloatOrPercent;
use crate::edge_grid::{Contour, Grid};
use crate::expolygon::{
    get_extents as expoly_extents, get_extents_expolygons, to_polygons_expolygons, ExPolygon, ExPolygons,
};
use crate::flow::FlowRole;
use crate::layer::Layer;
use crate::libslic3r::{scaled, scaled_epsilon, CoordT, EPSILON};
use crate::line::{line_alg, Line};
use crate::multipoint::MultiPoint;
use crate::point::{cross2, perp, Point, Vec2d};
use crate::polygon::{get_extents_polygons, polygons_reverse, Polygon, Polygons};
use crate::polyline::Polyline;
use crate::print::Print;

/// `SCALED_EPSILON`, i.e. `scale_(EPSILON)` = 100 scaled units at the default
/// scaling factor. Kept as a function so the global scaling factor stays the
/// single source of truth (AGENTS rule 3).
#[inline]
fn scaled_epsilon_c() -> CoordT {
    scaled_epsilon() as CoordT
}

/// `variable_offset_inner_ex`'s default `miter_limit` argument.
const VARIABLE_OFFSET_MITER_LIMIT: f64 = 2.0;

// ---------------------------------------------------------------------------
// small helpers upstream takes from libslic3r.h
// ---------------------------------------------------------------------------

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

// ---------------------------------------------------------------------------
// TravelPoint / Intersection / ClosestLine
// ---------------------------------------------------------------------------

/// `struct TravelPoint`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct TravelPoint {
    point: Point,
    /// Index of the polygon containing this point; negative means the point is
    /// not on any border.
    border_idx: i32,
    /// [`simplify_travel`] does not remove this point.
    do_not_remove: bool,
}

impl TravelPoint {
    #[inline]
    fn new(point: Point, border_idx: i32) -> Self {
        Self {
            point,
            border_idx,
            do_not_remove: false,
        }
    }
}

/// `struct Intersection`.
#[derive(Debug, Clone, Copy)]
struct Intersection {
    /// Index of the polygon containing this point of intersection.
    border_idx: usize,
    /// Index of the line on that polygon.
    line_idx: usize,
    point: Point,
    /// Distance from the first point of the corresponding boundary.
    distance: f32,
    do_not_remove: bool,
}

/// `struct ClosestLine`.
#[derive(Debug, Clone, Copy)]
struct ClosestLine {
    border_idx: usize,
    line_idx: usize,
    /// Closest point on the line.
    point: Point,
}

// ---------------------------------------------------------------------------
// grid visitors
// ---------------------------------------------------------------------------

/// `AllIntersectionsVisitor`: every intersection of `travel_line` with the
/// contours rasterized into the grid, each `(contour, segment)` pair reported at
/// most once.
///
/// Upstream deduplicates with an `unordered_set`; the set only ever answers "have
/// I already seen this pair", it never dictates order, so a [`HashSet`] is
/// equivalent. Emission order is the grid traversal order in both.
fn all_intersections(grid: &Grid<'_>, travel_line: Line, out: &mut Vec<Intersection>) {
    let mut seen: HashSet<(usize, usize)> = HashSet::new();
    let mut visit = |iy: CoordT, ix: CoordT| -> bool {
        for &cs in grid.cell_data_range(iy, ix) {
            if let Some(intersection_point) = travel_line.intersection(&grid.line(cs)) {
                if seen.insert(cs) {
                    out.push(Intersection {
                        border_idx: cs.0,
                        line_idx: cs.1,
                        point: intersection_point,
                        distance: 0.0,
                        do_not_remove: false,
                    });
                }
            }
        }
        // Continue traversing the grid along the edge.
        true
    };
    grid.visit_cells_intersecting_line(travel_line.a, travel_line.b, &mut visit);
}

/// `FirstIntersectionVisitor`: does the segment `pt_current -> pt_next` cross any
/// contour in the grid?
fn first_intersection(grid: &Grid<'_>, pt_current: Point, pt_next: Point) -> bool {
    let mut intersect = false;
    let mut visit = |iy: CoordT, ix: CoordT| -> bool {
        for &cs in grid.cell_data_range(iy, ix) {
            let (a, b) = grid.segment(cs);
            if crate::geometry::segments_intersect(a, b, pt_current, pt_next) {
                intersect = true;
                return false;
            }
        }
        true
    };
    grid.visit_cells_intersecting_line(pt_current, pt_next, &mut visit);
    intersect
}

/// `get_closest_lines_in_radius(grid, center, search_radius)`: the lines within
/// `search_radius` of `center`, sorted by squared distance from `center`.
///
/// Upstream quirk, preserved: the gather is guarded by an `unordered_set` and the
/// result is sorted with `std::sort`, which is *not* stable, so ties are resolved
/// arbitrarily. Here the gather order is the deterministic grid traversal order
/// and the sort is stable, so ties keep grid order - one of the orders
/// `std::sort` is permitted to produce.
fn get_closest_lines_in_radius(grid: &Grid<'_>, center: Point, search_radius: f32) -> Vec<ClosestLine> {
    let max_distance_squared = f64::from(search_radius) * f64::from(search_radius);
    let mut closest_lines: Vec<ClosestLine> = Vec::new();
    let mut seen: HashSet<(usize, usize)> = HashSet::new();
    {
        let mut visit = |iy: CoordT, ix: CoordT| -> bool {
            for &cs in grid.cell_data_range(iy, ix) {
                let (a, b) = grid.segment(cs);
                let (dist2, closest_point) = line_alg::distance_to_squared_with_nearest(a, b, center);
                if !seen.contains(&cs) && dist2 <= max_distance_squared {
                    closest_lines.push(ClosestLine {
                        border_idx: cs.0,
                        line_idx: cs.1,
                        point: closest_point,
                    });
                    seen.insert(cs);
                }
            }
            true
        };
        let radius_vector = Point::new(search_radius as CoordT, search_radius as CoordT);
        grid.visit_cells_intersecting_box(
            BoundingBox::from_min_max(center - radius_vector, center + radius_vector),
            &mut visit,
        );
    }
    closest_lines.sort_by(|l, r| {
        let dl = (center - l.point).to_vec2d().squared_norm();
        let dr = (center - r.point).to_vec2d().squared_norm();
        dl.partial_cmp(&dr).unwrap_or(std::cmp::Ordering::Equal)
    });
    closest_lines
}

// ---------------------------------------------------------------------------
// Boundary
// ---------------------------------------------------------------------------

/// `AvoidCrossingPerimeters::Boundary`.
#[derive(Debug, Clone, Default)]
pub struct Boundary {
    /// Collection of boundaries used for detection of crossing perimeters.
    pub boundaries: Polygons,
    /// Bounding box of `boundaries`.
    pub bbox: BoundingBoxf,
    /// Precomputed distances of all points in `boundaries`.
    pub boundaries_params: Vec<Vec<f32>>,
    /// The bbox the grid was set up with, kept so [`Boundary::build_grid`] can
    /// reproduce upstream's cached grid exactly.
    grid_bbox: BoundingBox,
}

impl Boundary {
    /// `Boundary::clear()`.
    pub fn clear(&mut self) {
        self.boundaries.clear();
        self.boundaries_params.clear();
    }

    /// The `EdgeGrid::Grid grid` member of upstream's `Boundary`, rebuilt on
    /// demand - see the module doc for why it cannot be stored.
    fn build_grid(&self) -> Grid<'_> {
        let mut grid = Grid::with_bbox(self.grid_bbox);
        // FIXME 1mm grid? (upstream's own comment)
        grid.create_from_polygons(&self.boundaries, scaled(1.0));
        grid
    }
}

/// `init_boundary_distances(boundary)`.
fn init_boundary_distances(boundary: &mut Boundary) {
    boundary.boundaries_params = vec![Vec::new(); boundary.boundaries.len()];
    for poly_idx in 0..boundary.boundaries.len() {
        let mut params = std::mem::take(&mut boundary.boundaries_params[poly_idx]);
        precompute_polygon_distances(&boundary.boundaries[poly_idx], &mut params);
        boundary.boundaries_params[poly_idx] = params;
    }
}

/// `init_boundary(boundary, boundary_polygons, merge_points)`.
///
/// Upstream also has a two-argument `init_boundary` without `merge_points`; it is
/// never reached at this pin (both call sites pass `{start, end}`), so only the
/// three-argument form is ported.
fn init_boundary(boundary: &mut Boundary, boundary_polygons: Polygons, merge_points: &[Point]) {
    boundary.clear();
    boundary.boundaries = boundary_polygons;

    let mut bbox = get_extents_polygons(&boundary.boundaries);
    for &merge_point in merge_points {
        bbox.merge(merge_point);
    }
    bbox.offset(bbox.radius());
    boundary.bbox = BoundingBoxf::from_min_max(bbox.min.to_vec2d(), bbox.max.to_vec2d());
    boundary.grid_bbox = bbox;
    init_boundary_distances(boundary);
}

// ---------------------------------------------------------------------------
// polygon vertex offsets
// ---------------------------------------------------------------------------

/// `find_first_different_vertex<forward>(polygon, point_idx, point)`.
fn find_first_different_vertex(polygon: &Polygon, point_idx: usize, point: Point, forward: bool) -> Point {
    debug_assert!(point_idx < polygon.points.len());
    // Handle the case where the vertex at `point_idx` already differs from
    // `point`; that keeps the loop below simple.
    if point != polygon.points[point_idx] {
        return polygon.points[point_idx];
    }
    let n = polygon.points.len() as i64;
    let mut line_idx = (point_idx as i64 + 1) % n;
    while point == polygon.points[line_idx as usize] && line_idx != point_idx as i64 {
        line_idx = if forward {
            if line_idx + 1 < n {
                line_idx + 1
            } else {
                0
            }
        } else if line_idx > 0 {
            line_idx - 1
        } else {
            n - 1
        };
    }
    polygon.points[line_idx as usize]
}

/// `three_points_inward_normal(left, middle, right)`.
fn three_points_inward_normal(left: Point, middle: Point, right: Point) -> Vec2d {
    debug_assert!(left != middle);
    debug_assert!(middle != right);
    (perp((middle - left).to_vec2d()).normalized() + perp((right - middle).to_vec2d()).normalized())
        .normalized()
}

/// `get_polygon_vertex_inward_normal(polygon, point_idx)`.
fn get_polygon_vertex_inward_normal(polygon: &Polygon, point_idx: usize) -> Vec2d {
    let left_idx = prev_idx_modulo(point_idx, polygon.points.len());
    let right_idx = next_idx_modulo(point_idx, polygon.points.len());
    let middle = polygon.points[point_idx];
    let left = find_first_different_vertex(polygon, left_idx, middle, false);
    let right = find_first_different_vertex(polygon, right_idx, middle, true);
    three_points_inward_normal(left, middle, right)
}

/// `get_polygon_vertex_offset(polygon, point_idx, offset)`.
fn get_polygon_vertex_offset(polygon: &Polygon, point_idx: usize, offset_val: i32) -> Point {
    let n = get_polygon_vertex_inward_normal(polygon, point_idx) * f64::from(offset_val);
    polygon.points[point_idx] + Point::new(n.x as CoordT, n.y as CoordT)
}

/// `get_middle_point_offset(polygon, left_idx, right_idx, middle, offset)`.
fn get_middle_point_offset(
    polygon: &Polygon,
    left_idx: usize,
    right_idx: usize,
    middle: Point,
    offset_val: CoordT,
) -> Point {
    let left = find_first_different_vertex(polygon, left_idx, middle, false);
    let right = find_first_different_vertex(polygon, right_idx, middle, true);
    let n = three_points_inward_normal(left, middle, right) * offset_val as f64;
    middle + Point::new(n.x as CoordT, n.y as CoordT)
}

/// `to_polyline(travel)`.
fn to_polyline(travel: &[TravelPoint]) -> Polyline {
    let mut result = Polyline::new();
    result.points.reserve(travel.len());
    for t in travel {
        result.append(t.point);
    }
    result
}

// ---------------------------------------------------------------------------
// shortest direction along a boundary
// ---------------------------------------------------------------------------

/// `enum class Direction`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Direction {
    Forward,
    Backward,
}

/// `get_shortest_direction(boundary, intersection_first, intersection_second, contour_length)`.
fn get_shortest_direction(
    boundary: &Boundary,
    intersection_first: &Intersection,
    intersection_second: &Intersection,
    contour_length: f32,
) -> Direction {
    debug_assert_eq!(intersection_first.border_idx, intersection_second.border_idx);
    let poly = &boundary.boundaries[intersection_first.border_idx];
    let mut dist_first = intersection_first.distance;
    let mut dist_second = intersection_second.distance;

    let mut reversed = false;
    if dist_first > dist_second {
        std::mem::swap(&mut dist_first, &mut dist_second);
        reversed = true;
    }
    let mut total_length_forward = dist_second - dist_first;
    let mut total_length_backward = dist_first + contour_length - dist_second;
    if reversed {
        std::mem::swap(&mut total_length_forward, &mut total_length_backward);
    }

    let n = poly.points.len();
    total_length_forward -= (intersection_first.point - poly.points[intersection_first.line_idx])
        .to_vec2d()
        .norm() as f32;
    total_length_backward -= (poly.points[(intersection_first.line_idx + 1) % n] - intersection_first.point)
        .to_vec2d()
        .norm() as f32;

    total_length_forward -= (poly.points[(intersection_second.line_idx + 1) % n] - intersection_second.point)
        .to_vec2d()
        .norm() as f32;
    total_length_backward -= (intersection_second.point - poly.points[intersection_second.line_idx])
        .to_vec2d()
        .norm() as f32;

    if total_length_forward < total_length_backward {
        Direction::Forward
    } else {
        Direction::Backward
    }
}

// ---------------------------------------------------------------------------
// extend_for_closest_lines
// ---------------------------------------------------------------------------

/// `extend_for_closest_lines(intersections, boundary, start, end, search_radius)`.
///
/// When the boundary offset is so large that the original travel does not cross
/// it at all, this pulls in the lines nearest the travel's two end points so a
/// detour can still be built.
fn extend_for_closest_lines(
    intersections: &[Intersection],
    boundary: &Boundary,
    grid: &Grid<'_>,
    start: Point,
    end: Point,
    search_radius: f32,
) -> Vec<Intersection> {
    let start_lines = get_closest_lines_in_radius(grid, start, search_radius);
    let end_lines = get_closest_lines_in_radius(grid, end, search_radius);

    // Distance of the closest point from the beginning of its contour.
    let compute_distance = |closest_line: &ClosestLine| -> f32 {
        let dist_from_line_begin = (closest_line.point
            - boundary.boundaries[closest_line.border_idx].points[closest_line.line_idx])
            .to_vec2d()
            .norm() as f32;
        boundary.boundaries_params[closest_line.border_idx][closest_line.line_idx] + dist_from_line_begin
    };

    let make = |cl: &ClosestLine| -> Intersection {
        Intersection {
            border_idx: cl.border_idx,
            line_idx: cl.line_idx,
            point: cl.point,
            distance: compute_distance(cl),
            do_not_remove: true,
        }
    };

    // `endpoints_close_to_same_boundary()`.
    let endpoints_close_to_same_boundary = || -> Option<(usize, usize)> {
        let boundaries_from_start: HashSet<usize> = start_lines.iter().map(|cl| cl.border_idx).collect();
        for (cl_end_idx, cl_end) in end_lines.iter().enumerate() {
            if boundaries_from_start.contains(&cl_end.border_idx) {
                for (cl_start_idx, cl_start) in start_lines.iter().enumerate() {
                    if cl_start.border_idx == cl_end.border_idx {
                        return Some((cl_start_idx, cl_end_idx));
                    }
                }
            }
        }
        None
    };

    // If lines within the search radius of both end points belong to the same
    // boundary, discard every intersection: the whole detour can run on that one
    // boundary.
    if !start_lines.is_empty() && !end_lines.is_empty() {
        if let Some((first, second)) = endpoints_close_to_same_boundary() {
            return vec![make(&start_lines[first]), make(&end_lines[second])];
        }
    }

    // `get_closer(closest_lines, intersection, close_to)`.
    //
    // Upstream quirk, preserved: `old_dist` does not depend on `cl` yet is
    // recomputed on every iteration, and it is declared `double` while being
    // assigned a `float` squared norm. The `f32` narrowing is what decides the
    // comparison, so both are kept.
    let get_closer =
        |closest_lines: &[ClosestLine], intersection: &Intersection, close_to: Point| -> Option<usize> {
            for (idx, cl) in closest_lines.iter().enumerate() {
                let old_dist = f64::from((close_to - intersection.point).to_vec2d().squared_norm() as f32);
                if cl.border_idx == intersection.border_idx
                    && old_dist <= f64::from(search_radius * search_radius)
                    && f64::from((close_to - cl.point).to_vec2d().squared_norm() as f32) < old_dist
                {
                    return Some(idx);
                }
            }
            None
        };

    // `find_closest_line_with_same_boundary_idx(closest_lines, intersections, reverse)`.
    let find_closest_line_with_same_boundary_idx =
        |closest_lines: &[ClosestLine], intersections: &[Intersection], reverse: bool| -> Option<usize> {
            let boundaries_indices: HashSet<usize> = closest_lines.iter().map(|cl| cl.border_idx).collect();
            let find_closest_line_index = |intersection: &Intersection| -> Option<usize> {
                closest_lines
                    .iter()
                    .position(|cl| cl.border_idx == intersection.border_idx)
            };
            if reverse {
                for intersection in intersections.iter().rev() {
                    if boundaries_indices.contains(&intersection.border_idx) {
                        return find_closest_line_index(intersection);
                    }
                }
            } else {
                for intersection in intersections.iter() {
                    if boundaries_indices.contains(&intersection.border_idx) {
                        return find_closest_line_index(intersection);
                    }
                }
            }
            None
        };

    let mut new_intersections: Vec<Intersection> = intersections.to_vec();
    if !new_intersections.is_empty() && !start_lines.is_empty() {
        let front = new_intersections[0];
        if let Some(cl_start_idx) = get_closer(&start_lines, &front, start) {
            // A line around the start point is closer than the first
            // intersection: replace the intersection with it.
            new_intersections[0] = make(&start_lines[cl_start_idx]);
        } else {
            // Prefer a closest line that sits on a boundary some intersection is
            // already on: that minimises the number of contours (and so the
            // length) of the resulting detour. Otherwise take the line nearest to
            // the start point.
            let idx = find_closest_line_with_same_boundary_idx(&start_lines, &new_intersections, true);
            let cl_start = idx.map_or(&start_lines[0], |i| &start_lines[i]);
            new_intersections.insert(0, make(cl_start));
        }
    }

    if !new_intersections.is_empty() && !end_lines.is_empty() {
        let back = new_intersections[new_intersections.len() - 1];
        if let Some(cl_end_idx) = get_closer(&end_lines, &back, end) {
            let last = new_intersections.len() - 1;
            new_intersections[last] = make(&end_lines[cl_end_idx]);
        } else {
            let idx = find_closest_line_with_same_boundary_idx(&end_lines, &new_intersections, false);
            let cl_end = idx.map_or(&end_lines[0], |i| &end_lines[i]);
            new_intersections.push(make(cl_end));
        }
    }
    new_intersections
}

// ---------------------------------------------------------------------------
// simplify_travel
// ---------------------------------------------------------------------------

/// `simplify_travel(boundary, travel)`: straighten the path as long as doing so
/// does not make it collide with a contour in the grid.
///
/// Upstream quirk, preserved: the inner loop assigns to the *outer* loop variable
/// `point_idx`, so accepting a shortcut also skips every point it jumped over,
/// and the `continue` taken on an exactly repeated point advances `point_idx` as
/// well. Both fall out of `for` loops sharing a variable in C++ and are load
/// bearing: they are what actually shortens the path.
fn simplify_travel(grid: &Grid<'_>, travel: &[TravelPoint]) -> Vec<TravelPoint> {
    let mut simplified_path: Vec<TravelPoint> = Vec::with_capacity(travel.len());
    simplified_path.push(travel[0]);
    // Try to skip some points in the path.
    let mut point_idx = 1usize;
    while point_idx < travel.len() {
        let current_point = travel[point_idx - 1].point;
        let mut next = travel[point_idx];

        if !next.do_not_remove {
            let mut point_idx_2 = point_idx + 1;
            while point_idx_2 < travel.len() {
                if travel[point_idx_2].do_not_remove {
                    break;
                }
                if travel[point_idx_2].point == current_point {
                    next = travel[point_idx_2];
                    point_idx = point_idx_2;
                    point_idx_2 += 1;
                    continue;
                }
                // Check whether deleting the point would cross a boundary.
                if !first_intersection(grid, current_point, travel[point_idx_2].point) {
                    next = travel[point_idx_2];
                    point_idx = point_idx_2;
                }
                point_idx_2 += 1;
            }
        }

        simplified_path.push(next);
        point_idx += 1;
    }

    simplified_path
}

// ---------------------------------------------------------------------------
// perimeter spacing / width, from the layer's regions
// ---------------------------------------------------------------------------

/// `get_default_perimeter_spacing(print_object)`.
fn get_default_perimeter_spacing(print: &Print, object_idx: usize) -> f32 {
    let object = &print.objects()[object_idx];
    let nozzle = print.config().nozzle_diameter();
    let printing_extruders = match print.model_object_of(object) {
        Some(mo) => object.object_extruders(print.config(), print.print_regions(), mo),
        None => Vec::new(),
    };
    if printing_extruders.is_empty() {
        // Upstream asserts here; a headless caller can still hand us an object
        // with no regions, so fall back to the first nozzle instead of panicking.
        return scaled(nozzle.first().copied().unwrap_or(0.4)) as f32;
    }
    let mut avg_extruder = 0.0f32;
    for &extruder_id in &printing_extruders {
        let d = nozzle[(extruder_id as usize).min(nozzle.len() - 1)];
        avg_extruder += scaled(d) as f32;
    }
    avg_extruder /= printing_extruders.len() as f32;
    avg_extruder
}

/// The `layer_region->flow(role).scaled_*()` sums upstream reads through the
/// layer's back pointers. `LayerRegion::flow` needs the print region and the
/// layer context, so both are resolved here.
fn sum_region_flow(
    print: &Print,
    object_idx: usize,
    layer: &Layer,
    role: FlowRole,
    width: bool,
) -> (f32, usize) {
    let object = &print.objects()[object_idx];
    let ctx = layer.context(print.config(), object.config());
    let mut regions_count = 0usize;
    let mut acc = 0.0f32;
    for layer_region in layer.regions() {
        if !layer_region.slices.empty() {
            let region = &print.print_regions()[layer_region.region_id()];
            if let Ok(flow) = layer_region.flow(region, &ctx, role) {
                acc += if width {
                    flow.scaled_width() as f32
                } else {
                    flow.scaled_spacing() as f32
                };
                regions_count += 1;
            }
        }
    }
    (acc, regions_count)
}

/// `get_perimeter_spacing(layer)`.
fn get_perimeter_spacing(print: &Print, object_idx: usize, layer: &Layer) -> f32 {
    let (mut perimeter_spacing, regions_count) =
        sum_region_flow(print, object_idx, layer, FlowRole::Perimeter, false);
    debug_assert!(perimeter_spacing >= 0.0);
    if regions_count != 0 {
        perimeter_spacing /= regions_count as f32;
    } else {
        perimeter_spacing = get_default_perimeter_spacing(print, object_idx);
    }
    perimeter_spacing
}

/// `get_perimeter_spacing_external(layer)`: averaged over every object printed at
/// this `print_z`, not only the one being travelled inside.
fn get_perimeter_spacing_external(print: &Print, object_idx: usize, layer: &Layer) -> f32 {
    let mut regions_count = 0usize;
    let mut perimeter_spacing = 0.0f32;
    for (other_idx, object) in print.objects().iter().enumerate() {
        if let Some(li) = object.get_layer_at_printz_eps(layer.print_z, EPSILON) {
            let l = &object.layers()[li];
            let (acc, count) = sum_region_flow(print, other_idx, l, FlowRole::Perimeter, false);
            perimeter_spacing += acc;
            regions_count += count;
        }
    }
    debug_assert!(perimeter_spacing >= 0.0);
    if regions_count != 0 {
        perimeter_spacing /= regions_count as f32;
    } else {
        perimeter_spacing = get_default_perimeter_spacing(print, object_idx);
    }
    perimeter_spacing
}

/// `get_external_perimeter_width(layer)`.
fn get_external_perimeter_width(print: &Print, object_idx: usize, layer: &Layer) -> f32 {
    let (mut perimeter_width, regions_count) =
        sum_region_flow(print, object_idx, layer, FlowRole::ExternalPerimeter, true);
    debug_assert!(perimeter_width >= 0.0);
    if regions_count != 0 {
        perimeter_width /= regions_count as f32;
    } else {
        perimeter_width = get_default_perimeter_spacing(print, object_idx);
    }
    perimeter_width
}

// ---------------------------------------------------------------------------
// avoid_perimeters
// ---------------------------------------------------------------------------

/// `avoid_perimeters_inner(boundary, start_point, end_point, layer, result_out)`.
///
/// Returns the number of intersections found, which `travel_to` uses to decide
/// whether a wipe is needed.
fn avoid_perimeters_inner(
    boundary: &Boundary,
    grid: &Grid<'_>,
    start_point: Point,
    end_point: Point,
    perimeter_spacing: f32,
    result_out: &mut Vec<TravelPoint>,
) -> usize {
    let boundaries = &boundary.boundaries;
    let mut start = start_point;
    let mut end = end_point;

    // All intersections between the boundaries and the travel segment, sorted
    // along the segment.
    let mut intersections: Vec<Intersection> = Vec::with_capacity(boundaries.len());
    all_intersections(grid, Line::new(start, end), &mut intersections);
    let mut dir = (end - start).to_vec2d();

    // If the travel misses every boundary because of the inner offset, retry from
    // the closest points on the boundaries instead.
    if intersections.is_empty() {
        let search_radius = 1.5 * f64::from(perimeter_spacing);
        let closest_line_to_start = get_closest_lines_in_radius(grid, start, search_radius as f32);
        let closest_line_to_end = get_closest_lines_in_radius(grid, end, search_radius as f32);
        if !(closest_line_to_start.is_empty() && closest_line_to_end.is_empty()) {
            let new_start_point = closest_line_to_start.first().map_or(start, |cl| cl.point);
            let new_end_point = closest_line_to_end.first().map_or(end, |cl| cl.point);
            dir = (new_end_point - new_start_point).to_vec2d();
            let unit_direction = dir.normalized();
            // Push both end points out by an epsilon along the line so that the
            // intersection test does report the boundary lines they sit on.
            let off = unit_direction * (scaled_epsilon_c() as f64);
            let off = Point::new(off.x as CoordT, off.y as CoordT);
            let new_start_point = new_start_point - off;
            let new_end_point = new_end_point + off;
            all_intersections(
                grid,
                Line::new(new_start_point, new_end_point),
                &mut intersections,
            );
            if !intersections.is_empty() {
                start = new_start_point;
                end = new_end_point;
            }
        }
    }

    for intersection in intersections.iter_mut() {
        let dist_from_line_begin = (intersection.point
            - boundary.boundaries[intersection.border_idx].points[intersection.line_idx])
            .to_vec2d()
            .norm() as f32;
        intersection.distance =
            boundary.boundaries_params[intersection.border_idx][intersection.line_idx] + dist_from_line_begin;
    }
    // Upstream sorts with `std::sort` and the comparator
    // `(r.point - l.point).dot(dir) > 0.`. `sort_by` is stable, which is one of
    // the orders `std::sort` may produce for equal keys.
    intersections.sort_by(|l, r| {
        if (r.point - l.point).to_vec2d().dot(dir) > 0.0 {
            std::cmp::Ordering::Less
        } else {
            std::cmp::Ordering::Greater
        }
    });

    // The search radius must be at least the offset used to build the boundaries.
    let search_radius = 2.0 * perimeter_spacing;
    // When the offset is too big the original travel need not cross the created
    // boundaries at all; `extend_for_closest_lines` fixes those cases.
    let intersections = extend_for_closest_lines(&intersections, boundary, grid, start, end, search_radius);

    let mut result: Vec<TravelPoint> = Vec::new();
    result.push(TravelPoint::new(start, -1));

    let mut it_first = 0usize;
    while it_first < intersections.len() {
        // The entry point into the boundary polygon.
        let intersection_first = intersections[it_first];
        // Search backwards from the end for the farthest intersection other than
        // `it_first` but on the same border.
        let it_second = intersections[it_first + 1..]
            .iter()
            .rposition(|i| i.border_idx == intersection_first.border_idx)
            .map(|off| it_first + 1 + off);

        // Append the first intersection. The point is nudged along the inward
        // normal so it lies strictly inside the polygon rather than on its
        // border, which keeps the later intersection tests simple.
        let poly_first = &boundaries[intersection_first.border_idx];
        let left_idx = intersection_first.line_idx;
        let right_idx = if intersection_first.line_idx + 1 == poly_first.points.len() {
            0
        } else {
            intersection_first.line_idx + 1
        };
        result.push(TravelPoint {
            point: get_middle_point_offset(
                poly_first,
                left_idx,
                right_idx,
                intersection_first.point,
                scaled_epsilon_c(),
            ),
            border_idx: intersection_first.border_idx as i32,
            do_not_remove: intersection_first.do_not_remove,
        });

        if let Some(it_second) = it_second {
            let intersection_second = intersections[it_second];
            let shortest_direction = get_shortest_direction(
                boundary,
                &intersection_first,
                &intersection_second,
                *boundary.boundaries_params[intersection_first.border_idx]
                    .last()
                    .expect("boundaries_params entries are never empty"),
            );
            // Walk the border between the two intersections.
            let n_first = boundaries[intersection_first.border_idx].points.len() as i32;
            let eps = scaled_epsilon_c() as i32;
            if shortest_direction == Direction::Forward {
                let mut line_idx = intersection_first.line_idx as i32;
                while line_idx != intersection_second.line_idx as i32 {
                    let vertex_idx = if line_idx + 1 == n_first { 0 } else { line_idx + 1 };
                    result.push(TravelPoint::new(
                        get_polygon_vertex_offset(
                            &boundaries[intersection_first.border_idx],
                            vertex_idx as usize,
                            eps,
                        ),
                        intersection_first.border_idx as i32,
                    ));
                    line_idx = if line_idx + 1 < n_first { line_idx + 1 } else { 0 };
                }
            } else {
                let mut line_idx = intersection_first.line_idx as i32;
                while line_idx != intersection_second.line_idx as i32 {
                    result.push(TravelPoint::new(
                        get_polygon_vertex_offset(
                            &boundaries[intersection_second.border_idx],
                            line_idx as usize,
                            eps,
                        ),
                        intersection_first.border_idx as i32,
                    ));
                    line_idx = if line_idx > 0 { line_idx - 1 } else { n_first - 1 };
                }
            }

            // Append the farthest intersection.
            let poly_second = &boundaries[intersection_second.border_idx];
            let left_idx = intersection_second.line_idx;
            let right_idx = if intersection_second.line_idx >= poly_second.points.len() - 1 {
                0
            } else {
                intersection_second.line_idx + 1
            };
            result.push(TravelPoint {
                point: get_middle_point_offset(
                    poly_second,
                    left_idx,
                    right_idx,
                    intersection_second.point,
                    scaled_epsilon_c(),
                ),
                border_idx: intersection_second.border_idx as i32,
                do_not_remove: intersection_second.do_not_remove,
            });
            // Skip the intersections in between.
            it_first = it_second;
        }
        it_first += 1;
    }

    result.push(TravelPoint::new(end, -1));

    if !intersections.is_empty() {
        result = simplify_travel(grid, &result);
    }

    result_out.extend(result);
    intersections.len()
}

/// `avoid_perimeters(boundary, start, end, layer, result_out)`.
fn avoid_perimeters(
    boundary: &Boundary,
    grid: &Grid<'_>,
    start: Point,
    end: Point,
    perimeter_spacing: f32,
    result_out: &mut Polyline,
) -> usize {
    let mut path: Vec<TravelPoint> = Vec::new();
    let num_intersections = avoid_perimeters_inner(boundary, grid, start, end, perimeter_spacing, &mut path);
    *result_out = to_polyline(&path);
    num_intersections
}

// ---------------------------------------------------------------------------
// "is the whole travel inside one island" tests
// ---------------------------------------------------------------------------

/// `any_expolygon_contains(ex_polygons, ex_polygons_bboxes, grid_lslice, travel)`
/// for a single `Line`.
fn any_expolygon_contains_line(
    ex_polygons: &[ExPolygon],
    ex_polygons_bboxes: &[BoundingBox],
    grid_lslice: &Grid<'_>,
    travel: &Line,
) -> bool {
    debug_assert_eq!(ex_polygons.len(), ex_polygons_bboxes.len());
    if !grid_lslice.bbox().contains(travel.a) || !grid_lslice.bbox().contains(travel.b) {
        return false;
    }
    if !first_intersection(grid_lslice, travel.a, travel.b) {
        for (ex_polygon, bbox) in ex_polygons.iter().zip(ex_polygons_bboxes) {
            if bbox.contains(travel.a) && bbox.contains(travel.b) && ex_polygon.contains(travel.a, false) {
                return true;
            }
        }
    }
    false
}

/// `any_expolygon_contains(...)` for a `Polyline`.
fn any_expolygon_contains_polyline(
    ex_polygons: &[ExPolygon],
    ex_polygons_bboxes: &[BoundingBox],
    grid_lslice: &Grid<'_>,
    travel: &Polyline,
) -> bool {
    debug_assert_eq!(ex_polygons.len(), ex_polygons_bboxes.len());
    if travel.points.iter().any(|&p| !grid_lslice.bbox().contains(p)) {
        return false;
    }
    let mut any_intersection = false;
    for line_idx in 1..travel.points.len() {
        any_intersection =
            first_intersection(grid_lslice, travel.points[line_idx - 1], travel.points[line_idx]);
        if any_intersection {
            break;
        }
    }
    if !any_intersection {
        for (ex_polygon, bbox) in ex_polygons.iter().zip(ex_polygons_bboxes) {
            if travel.points.iter().all(|&p| bbox.contains(p)) && ex_polygon.contains(travel.points[0], false)
            {
                return true;
            }
        }
    }
    false
}

/// `need_wipe(gcodegen, lslices_offset, ..., original_travel, result_travel, intersection_count)`.
fn need_wipe(
    z_lift_enabled: bool,
    lslices_offset: &[ExPolygon],
    lslices_offset_bboxes: &[BoundingBox],
    grid_lslices_offset: &Grid<'_>,
    original_travel: &Line,
    result_travel: &Polyline,
    intersection_count: usize,
) -> bool {
    let mut wipe_needed = false;
    // If the original path does not intersect the boundary it is either entirely
    // inside or entirely outside the object.
    if intersection_count > 0 {
        if z_lift_enabled {
            // With Z-lift on, a wipe is needed when the original travel passes
            // over a hole.
            if any_expolygon_contains_line(
                lslices_offset,
                lslices_offset_bboxes,
                grid_lslices_offset,
                original_travel,
            ) {
                // If the two travels are the same there is no need to test the
                // detour as well.
                wipe_needed = !(result_travel.points.len() > 2
                    && *result_travel.first_point() == original_travel.a
                    && *result_travel.last_point() == original_travel.b)
                    && !any_expolygon_contains_polyline(
                        lslices_offset,
                        lslices_offset_bboxes,
                        grid_lslices_offset,
                        result_travel,
                    );
            } else {
                wipe_needed = true;
            }
        } else {
            wipe_needed = !any_expolygon_contains_polyline(
                lslices_offset,
                lslices_offset_bboxes,
                grid_lslices_offset,
                result_travel,
            );
        }
    }
    wipe_needed
}

// ---------------------------------------------------------------------------
// boundary construction
// ---------------------------------------------------------------------------

/// `resample_polygon(polygon, dist_from_vertex, max_allowed_distance)`: add
/// points around every vertex so that the variable offset that follows only
/// affects small sections around them.
fn resample_polygon(polygon: &mut Polygon, dist_from_vertex: f64, max_allowed_distance: f64) {
    let mut resampled_poly: Vec<Point> = Vec::with_capacity(3 * polygon.points.len());
    for pt_idx in 0..polygon.points.len() {
        resampled_poly.push(polygon.points[pt_idx]);

        let p1 = polygon.points[pt_idx];
        let p2 = polygon.points[next_idx_modulo(pt_idx, polygon.points.len())];
        let line_vec = (p2 - p1).to_vec2d();
        let line_length = line_vec.norm();
        let v = line_vec.normalized() * dist_from_vertex;
        let vertex_offset_vec = Point::new(v.x as CoordT, v.y as CoordT);
        if line_length > 2.0 * dist_from_vertex && vertex_offset_vec != Point::new(0, 0) {
            resampled_poly.push(p1 + vertex_offset_vec);

            let new_vertex_vec = (p2 - p1 - vertex_offset_vec - vertex_offset_vec).to_vec2d();
            let new_vertex_vec_length = new_vertex_vec.norm();
            if new_vertex_vec_length > max_allowed_distance {
                let prev_point = resampled_poly[resampled_poly.len() - 1].to_vec2d();
                let parts_count = (new_vertex_vec_length / max_allowed_distance).ceil() as usize;
                for part_idx in 1..parts_count {
                    let part_param = part_idx as f64 / parts_count as f64;
                    let new_point = prev_point + new_vertex_vec * part_param;
                    resampled_poly.push(Point::new(new_point.x as CoordT, new_point.y as CoordT));
                }
            }

            resampled_poly.push(p2 - vertex_offset_vec);
        }
    }
    polygon.points = resampled_poly;
}

/// `resample_expolygon(...)`.
fn resample_expolygon(ex_polygon: &mut ExPolygon, dist_from_vertex: f64, max_allowed_distance: f64) {
    resample_polygon(&mut ex_polygon.contour, dist_from_vertex, max_allowed_distance);
    for polygon in ex_polygon.holes.iter_mut() {
        resample_polygon(polygon, dist_from_vertex, max_allowed_distance);
    }
}

/// `resample_expolygons(...)`.
fn resample_expolygons(ex_polygons: &mut [ExPolygon], dist_from_vertex: f64, max_allowed_distance: f64) {
    for ex_poly in ex_polygons.iter_mut() {
        resample_expolygon(ex_poly, dist_from_vertex, max_allowed_distance);
    }
}

/// `precompute_polygon_distances(polygon, polygon_distances_out)`: the arc length
/// from the polygon's first point to each of its points, the closing edge landing
/// in an extra last slot.
fn precompute_polygon_distances(polygon: &Polygon, out: &mut Vec<f32>) {
    out.clear();
    out.resize(polygon.points.len() + 1, 0.0);
    for point_idx in 1..polygon.points.len() {
        out[point_idx] = out[point_idx - 1]
            + (polygon.points[point_idx] - polygon.points[point_idx - 1])
                .to_vec2d()
                .norm() as f32;
    }
    let n = polygon.points.len();
    let last = out[n - 1] + (polygon.points[n - 1] - polygon.points[0]).to_vec2d().norm() as f32;
    *out.last_mut().expect("resized to len + 1") = last;
}

/// `precompute_expolygon_distances(ex_polygon, expolygon_distances_out)`.
fn precompute_expolygon_distances(ex_polygon: &ExPolygon, out: &mut Vec<Vec<f32>>) {
    out.clear();
    out.resize(ex_polygon.holes.len() + 1, Vec::new());
    precompute_polygon_distances(&ex_polygon.contour, &mut out[0]);
    for hole_idx in 0..ex_polygon.holes.len() {
        let mut params = std::mem::take(&mut out[hole_idx + 1]);
        precompute_polygon_distances(&ex_polygon.holes[hole_idx], &mut params);
        out[hole_idx + 1] = params;
    }
}

/// `Visitor::dir_inside_at_point(contour, i)`.
fn dir_inside_at_point(contour: &[Point], i: usize) -> Vec2d {
    let iprev = prev_idx_modulo(i, contour.len());
    let inext = next_idx_modulo(i, contour.len());
    let v1 = (contour[i] - contour[iprev]).to_vec2d();
    let v2 = (contour[inext] - contour[i]).to_vec2d();
    Vec2d::new(-v1.y - v2.y, v1.x + v2.x)
}

/// `Visitor::inside_corner(contour, i, pt_oposite)`.
fn inside_corner(contour: &Contour<'_>, i: usize, pt_oposite: Point) -> bool {
    let pt = pt_oposite.to_vec2d();
    let pt_prev = contour.segment_prev(i);
    let pt_this = contour.segment_start(i);
    let pt_next = contour.segment_end(i);
    let v1 = (pt_this - pt_prev).to_vec2d();
    let v2 = (pt_next - pt_this).to_vec2d();
    let left_of_v1 = cross2(v1, pt - pt_prev.to_vec2d()) > 0.0;
    let left_of_v2 = cross2(v2, pt - pt_this.to_vec2d()) > 0.0;
    if cross2(v1, v2) > 0.0 {
        // Convex corner.
        left_of_v1 && left_of_v2
    } else {
        // Concave corner.
        left_of_v1 || left_of_v2
    }
}

/// `Visitor::left_of_segment(contour, i, pt_oposite)`.
fn left_of_segment(contour: &Contour<'_>, i: usize, pt_oposite: Point) -> bool {
    let pt = pt_oposite.to_vec2d();
    let pt_this = contour.segment_start(i);
    let pt_next = contour.segment_end(i);
    let v = (pt_next - pt_this).to_vec2d();
    cross2(v, pt - pt_this.to_vec2d()) > 0.0
}

/// `contour_distance(grid, poly_distances, contour_idx, polygon, compensation, search_radius)`.
///
/// AvoidCrossingPerimeters' own copy of `ElephantFootCompensation.cpp`'s
/// `contour_distance2`, differing only in that the arc-length parameters come
/// from a precomputed `poly_distances` array rather than a resampling table. It
/// is duplicated here because upstream duplicates it; the epsilon handling and
/// the convex/concave acceptance rule are identical.
fn contour_distance(
    grid: &Grid<'_>,
    poly_distances: &[f32],
    contour_idx: usize,
    polygon: &Polygon,
    compensation: f64,
    search_radius: f64,
) -> Vec<f32> {
    debug_assert!(!polygon.points.is_empty());
    debug_assert!(polygon.points.len() >= 2);

    let mut out: Vec<f32> = Vec::new();
    if polygon.points.len() <= 2 {
        return out;
    }

    let dist_same_contour_accept = 0.5 * compensation * std::f64::consts::PI;
    let dist_same_contour_reject = search_radius;
    let eps = scaled_epsilon();

    out.reserve(polygon.points.len());
    let radius_vector = Point::new(search_radius as CoordT, search_radius as CoordT);
    for (idx_point, &point) in polygon.points.iter().enumerate() {
        // `Visitor::init`.
        let dir_inside = dir_inside_at_point(&polygon.points, idx_point);
        let mut found = false;
        let mut distance = f64::MAX;

        {
            let mut visit = |iy: CoordT, ix: CoordT| -> bool {
                for &cs in grid.cell_data_range(iy, ix) {
                    let (seg_a, seg_b) = grid.segment(cs);
                    let v = (seg_b - seg_a).to_vec2d();
                    let va = (point - seg_a).to_vec2d();
                    let l2 = v.squared_norm(); // avoid a sqrt
                    let t = if l2 == 0.0 {
                        0.0
                    } else {
                        (va.dot(v) / l2).clamp(0.0, 1.0)
                    };
                    // Closest point on the segment to `point`.
                    let foot = seg_a.to_vec2d() + v * t;
                    let bisector = foot - point.to_vec2d();
                    let dist = bisector.norm();

                    if (!found || dist < distance) && dir_inside.dot(bisector) > 0.0 {
                        let mut accept = true;
                        if cs.0 == contour_idx {
                            // The closest segment comes from the same contour as
                            // the starting point: reject it if the distance along
                            // the contour is reasonable compared to the bisector.
                            let seg_contour = &grid.contours()[cs.0];
                            let mut param_lo = f64::from(poly_distances[idx_point]);
                            let mut param_hi = t * l2.sqrt();
                            let param_end = f64::from(poly_distances[poly_distances.len() - 1]);
                            let ipt = cs.1;
                            if ipt + 1 < seg_contour.points().len() {
                                param_hi += f64::from(poly_distances[ipt]);
                            }
                            if param_lo > param_hi {
                                std::mem::swap(&mut param_lo, &mut param_hi);
                            }
                            let dist_along_contour =
                                (param_hi - param_lo).min(param_lo + param_end - param_hi);
                            if dist_along_contour < dist_same_contour_accept {
                                accept = false;
                            } else if dist < dist_same_contour_reject + eps {
                                // `point` is close to `foot`: accept it only if
                                // the path along the contour is significantly
                                // longer than the bisector, i.e. the contour does
                                // not bulge away from it too far. The bulge is
                                // estimated as 0.6 of the circumference of the
                                // circle drawn around the bisector.
                                let inside = if t == 0.0 {
                                    inside_corner(seg_contour, ipt, point)
                                } else if t == 1.0 {
                                    inside_corner(seg_contour, seg_contour.segment_idx_next(ipt), point)
                                } else {
                                    left_of_segment(seg_contour, ipt, point)
                                };
                                accept = inside && dist_along_contour > 0.6 * std::f64::consts::PI * dist;
                            }
                        }
                        if accept && (!found || dist < distance) {
                            // Simple case: just measure the shortest distance.
                            distance = dist;
                            found = true;
                        }
                    }
                }
                // Continue traversing the grid.
                true
            };
            grid.visit_cells_intersecting_box(
                BoundingBox::from_min_max(point - radius_vector, point + radius_vector),
                &mut visit,
            );
        }
        out.push(if found {
            distance.min(search_radius) as f32
        } else {
            search_radius as f32
        });
    }

    out
}

/// `inner_offset(ex_polygons, offset_dis)`: a polygon offset that falls back to
/// the original polygon wherever the offset would break the shape into pieces.
///
/// Upstream quirk, preserved: the three `min_contour_width_values` are tried in
/// order and the loop `break`s on the first one that keeps the hole count, so the
/// smallest usable offset wins.
fn inner_offset(ex_polygons: &[ExPolygon], offset_dis: f64) -> ExPolygons {
    let min_contour_width_values = [
        offset_dis / 2.0,
        offset_dis,
        2.0 * offset_dis + scaled_epsilon_c() as f64,
    ];
    let mut ex_poly_result: ExPolygons = ex_polygons.to_vec();
    // Remove holes too small to matter.
    for ex_poly in ex_poly_result.iter_mut() {
        ex_poly
            .holes
            .retain(|hole| !offset(hole, scaled(0.1) as f32).is_empty());
    }
    resample_expolygons(&mut ex_poly_result, offset_dis / 2.0, scaled(0.5) as f64);

    for ex_poly in ex_poly_result.iter_mut() {
        let mut bbox = expoly_extents(ex_poly);
        bbox.offset(scaled_epsilon_c() as f64);

        // Filter out expolygons smaller than 0.1 mm^2.
        let bbox_size = bbox.size().to_vec2d();
        let min_area = (scaled(0.1) as f64) * (scaled(0.1) as f64);
        if bbox_size.x * bbox_size.y < min_area {
            continue;
        }

        for (min_contour_width_idx, &min_contour_width) in min_contour_width_values.iter().enumerate() {
            let search_radius = 2.0 * (offset_dis + min_contour_width);

            let offsets = {
                let mut grid = Grid::with_bbox(bbox);
                grid.create_from_expolygon(ex_poly, (0.7 * search_radius) as CoordT);

                let mut ex_poly_distances: Vec<Vec<f32>> = Vec::new();
                precompute_expolygon_distances(ex_poly, &mut ex_poly_distances);

                let mut offsets: Vec<Vec<f32>> = Vec::with_capacity(ex_poly.holes.len() + 1);
                #[allow(clippy::needless_range_loop)]
                for idx_contour in 0..=ex_poly.holes.len() {
                    let poly = if idx_contour == 0 {
                        &ex_poly.contour
                    } else {
                        &ex_poly.holes[idx_contour - 1]
                    };
                    let mut distances = contour_distance(
                        &grid,
                        &ex_poly_distances[idx_contour],
                        idx_contour,
                        poly,
                        offset_dis,
                        search_radius,
                    );
                    for distance in distances.iter_mut() {
                        if f64::from(*distance) < min_contour_width {
                            *distance = 0.0;
                        } else if f64::from(*distance) > min_contour_width + 2.0 * offset_dis {
                            *distance = -(offset_dis as f32);
                        } else {
                            *distance = -(*distance - min_contour_width as f32) / 2.0;
                        }
                    }
                    offsets.push(distances);
                }
                offsets
            };

            let offset_ex_poly = variable_offset_inner_ex(ex_poly, &offsets, VARIABLE_OFFSET_MITER_LIMIT);
            if offset_ex_poly.len() == 1 && offset_ex_poly[0].holes.len() == ex_poly.holes.len() {
                *ex_poly = offset_ex_poly.into_iter().next().expect("len == 1");
                break;
            } else if min_contour_width_idx + 1 < min_contour_width_values.len() {
                continue; // Try the next round with a bigger min_contour_width.
            } else if offset_ex_poly.len() == 1 {
                *ex_poly = offset_ex_poly.into_iter().next().expect("len == 1");
                break;
            } else if offset_ex_poly.len() > 1 {
                // `fix_after_inner_offset` inside `variable_offset_inner_ex`
                // sometimes leaves tiny artefact polygons behind; keep the
                // biggest one only.
                let mut max_area = offset_ex_poly[0].area();
                let mut max_area_idx = 0usize;
                for (poly_idx, poly) in offset_ex_poly.iter().enumerate().skip(1) {
                    let area = poly.area();
                    if max_area < area {
                        max_area = area;
                        max_area_idx = poly_idx;
                    }
                }
                *ex_poly = offset_ex_poly
                    .into_iter()
                    .nth(max_area_idx)
                    .expect("index in range");
                break;
            }
        }
    }
    ex_poly_result
}

/// `get_boundary(layer, perimeter_spacing)`: the boundary for travels that stay
/// inside one object.
///
/// Not ported: the `INCLUDE_SUPPORTS_IN_BOUNDARY` branch (not defined upstream)
/// and, with it, the `support_layer` special case that also folds the layer below
/// into the boundary.
fn get_boundary(snapshot: &LayerSnapshot) -> ExPolygons {
    let perimeter_spacing = snapshot.perimeter_spacing;
    let perimeter_offset = perimeter_spacing / 2.0;
    let boundary = union_ex(&inner_offset(
        &snapshot.lslices,
        1.5 * f64::from(perimeter_spacing),
    ));

    // The top surfaces the travel must not cross were collected into the
    // snapshot; upstream counts them first and copies them only then, which is
    // the same `polygons_count > 0` test as `!is_empty()` here.
    if !snapshot.top_surfaces.is_empty() {
        let top_layer_polygons = union_ex(&snapshot.top_surfaces);
        return diff_ex(
            &boundary,
            &offset_ex(&top_layer_polygons, -1.2 * perimeter_offset),
            ApplySafetyOffset::No,
        );
    }

    boundary
}

/// `get_boundary_external(layer)`: the boundary for travels between objects,
/// built from the holes of every object printed at this `print_z`.
fn get_boundary_external(snapshot: &LayerSnapshot) -> Polygons {
    let perimeter_offset = snapshot.external_perimeter_spacing / 2.0;
    // `expand` is used so that another object sitting inside a hole is handled.
    let mut boundary = expand(&snapshot.external_holes, perimeter_offset);
    // Reverse every polygon so that the normals point out of it.
    for poly in boundary.iter_mut() {
        poly.reverse();
    }
    boundary
}

/// The hole gathering half of `get_boundary_external(layer)`: every hole of every
/// object printed at this `print_z`, made counter-clockwise and translated by
/// each instance's shift.
fn gather_external_holes(print: &Print, layer: &Layer) -> Polygons {
    let mut boundary: Polygons = Vec::new();
    for object in print.objects().iter() {
        let mut holes_per_obj: Polygons = Vec::new();
        if let Some(li) = object.get_layer_at_printz_eps(layer.print_z, EPSILON) {
            for island in &object.layers()[li].lslices {
                holes_per_obj.extend(island.holes.iter().cloned());
            }
        }
        // Since the union that turned CW into CCW is no longer called, expanding
        // a CW polygon (a hole) shrinks it instead. Make them CCW first.
        polygons_reverse(&mut holes_per_obj);

        for instance in object.instances() {
            let boundary_idx = boundary.len();
            boundary.extend(holes_per_obj.iter().cloned());
            for poly in boundary.iter_mut().skip(boundary_idx) {
                poly.translate(instance.shift);
            }
        }
    }
    boundary
}

/// Everything [`AvoidCrossingPerimeters::travel_to`] needs from the `Layer` and
/// the `Print`, copied out once per layer by
/// [`AvoidCrossingPerimeters::init_layer`].
///
/// Deviation: upstream reads all of this through
/// `gcodegen.layer()->object()->print()` at the moment a travel needs it. This
/// crate has no such back pointers, and threading a `&Print` down through
/// `GCode::travel_to` would change the whole extrusion call chain, so the
/// *inputs* - not the results - are snapshotted here. Both boundaries are still
/// built lazily on the first travel that needs them, exactly as upstream builds
/// them.
#[derive(Debug, Clone, Default)]
struct LayerSnapshot {
    /// `layer.lslices`.
    lslices: ExPolygons,
    /// The `surface.is_top()` surfaces of every region of the layer.
    top_surfaces: ExPolygons,
    /// `get_perimeter_spacing(layer)`.
    perimeter_spacing: f32,
    /// `get_perimeter_spacing_external(layer)`.
    external_perimeter_spacing: f32,
    /// The hole half of `get_boundary_external(layer)`; see [`gather_external_holes`].
    external_holes: Polygons,
}

// ---------------------------------------------------------------------------
// TravelContext
// ---------------------------------------------------------------------------

/// The parts of `GCode` and of `layer->object()->print()` that
/// [`AvoidCrossingPerimeters::travel_to`] reads.
///
/// Upstream takes `const GCode &gcodegen` and walks back pointers from
/// `gcodegen.layer()`; this crate has none, so the caller supplies them.
#[derive(Debug, Clone, Copy)]
pub struct TravelContext {
    /// `dynamic_cast<const SupportLayer *>(gcodegen.layer()) != nullptr`.
    pub is_support_layer: bool,
    /// `gcodegen.origin()`, unscaled.
    pub origin: Vec2d,
    /// `gcodegen.last_pos()`.
    pub last_pos: Point,
    /// `gcodegen.config().z_hop.get_at(current filament) > 0.`
    pub z_lift_enabled: bool,
    /// `gcodegen.config().max_travel_detour_distance`.
    pub max_travel_detour_distance: FloatOrPercent,
}

// ---------------------------------------------------------------------------
// AvoidCrossingPerimeters
// ---------------------------------------------------------------------------

/// `class AvoidCrossingPerimeters`.
#[derive(Debug)]
pub struct AvoidCrossingPerimeters {
    use_external_mp: bool,
    /// Just for the next travel move.
    use_external_mp_once: bool,
    /// Disables `reduce_crossing_wall` just for the next travel move; enabled by
    /// default for the first travel of the print.
    disabled_once: bool,

    /// `lslices` offset by half an external perimeter width, used to test whether
    /// a line or polyline is inside any island.
    lslices_offset: ExPolygons,
    lslices_offset_bboxes: Vec<BoundingBox>,
    /// The bbox `m_grid_lslice` was set up with; the grid itself is rebuilt on
    /// demand (see the module doc).
    grid_lslice_bbox: BoundingBox,

    /// Everything needed for travels inside the object.
    internal: Boundary,
    /// Everything needed for travels outside the object.
    external: Boundary,

    /// The layer inputs `travel_to` needs; see [`LayerSnapshot`].
    snapshot: LayerSnapshot,
}

impl Default for AvoidCrossingPerimeters {
    fn default() -> Self {
        Self::new()
    }
}

impl AvoidCrossingPerimeters {
    pub fn new() -> Self {
        Self {
            use_external_mp: false,
            use_external_mp_once: false,
            // Upstream default: the first travel move of the print is exempt.
            disabled_once: true,
            lslices_offset: ExPolygons::new(),
            lslices_offset_bboxes: Vec::new(),
            grid_lslice_bbox: BoundingBox::default(),
            internal: Boundary::default(),
            external: Boundary::default(),
            snapshot: LayerSnapshot::default(),
        }
    }

    /// `use_external_mp(use)`.
    pub fn set_use_external_mp(&mut self, value: bool) {
        self.use_external_mp = value;
    }
    /// `used_external_mp()`.
    pub fn used_external_mp(&self) -> bool {
        self.use_external_mp
    }
    /// `use_external_mp_once()`.
    pub fn use_external_mp_once(&mut self) {
        self.use_external_mp_once = true;
    }
    /// `used_external_mp_once()`.
    pub fn used_external_mp_once(&self) -> bool {
        self.use_external_mp_once
    }
    /// `disable_once()`.
    pub fn disable_once(&mut self) {
        self.disabled_once = true;
    }
    /// `disabled_once()`.
    pub fn disabled_once(&self) -> bool {
        self.disabled_once
    }
    /// `reset_once_modifiers()`.
    pub fn reset_once_modifiers(&mut self) {
        self.use_external_mp_once = false;
        self.disabled_once = false;
    }

    /// Whether [`AvoidCrossingPerimeters::init_layer`] has been given a layer with
    /// any island at all. `travel_to` is a no-op detour otherwise.
    pub fn initialized(&self) -> bool {
        !self.lslices_offset.is_empty()
    }

    /// The `EdgeGrid::Grid m_grid_lslice` member, rebuilt on demand.
    fn build_grid_lslice(&self) -> Grid<'_> {
        let mut grid = Grid::with_bbox(self.grid_lslice_bbox);
        // FIXME 1mm grid? (upstream's own comment)
        grid.create_from_expolygons(&self.lslices_offset, scaled(1.0));
        grid
    }

    /// `AvoidCrossingPerimeters::init_layer(layer)`, plus the [`LayerSnapshot`]
    /// this port takes in place of upstream's back pointers.
    pub fn init_layer(&mut self, print: &Print, object_idx: usize, layer_idx: usize) {
        self.internal.clear();
        self.external.clear();

        let layer_ref = &print.objects()[object_idx].layers()[layer_idx];
        let mut top_surfaces: ExPolygons = Vec::new();
        for layer_region in layer_ref.regions() {
            for surface in &layer_region.fill_surfaces.surfaces {
                if surface.is_top() {
                    top_surfaces.push(surface.expolygon.clone());
                }
            }
        }
        self.snapshot = LayerSnapshot {
            lslices: layer_ref.lslices.clone(),
            top_surfaces,
            perimeter_spacing: get_perimeter_spacing(print, object_idx, layer_ref),
            external_perimeter_spacing: get_perimeter_spacing_external(print, object_idx, layer_ref),
            external_holes: gather_external_holes(print, layer_ref),
        };

        self.lslices_offset.clear();
        self.lslices_offset_bboxes.clear();
        let layer = &print.objects()[object_idx].layers()[layer_idx];
        let external_perimeter_width = get_external_perimeter_width(print, object_idx, layer);
        for coeff in [0.6f32, 0.5f32, 0.45f32] {
            self.lslices_offset = offset_ex(&layer.lslices, -external_perimeter_width * coeff);
            if !self.lslices_offset.is_empty() {
                break;
            }
        }
        self.lslices_offset_bboxes.reserve(self.lslices_offset.len());
        for ex_polygon in &self.lslices_offset {
            self.lslices_offset_bboxes.push(expoly_extents(ex_polygon));
        }

        let mut bbox_slice = get_extents_expolygons(&layer.lslices);
        bbox_slice.offset(scaled_epsilon_c() as f64);
        self.grid_lslice_bbox = bbox_slice;
    }

    /// `AvoidCrossingPerimeters::travel_to(gcodegen, point, could_be_wipe_disabled)`.
    ///
    /// Returns the (possibly detoured) travel and `could_be_wipe_disabled`.
    pub fn travel_to(&mut self, ctx: &TravelContext, point: Point) -> (Polyline, bool) {
        // With `use_external`, planning happens in world coordinates (correcting
        // for the G-code generator's origin); otherwise in the active object's.
        let use_external = self.use_external_mp || self.use_external_mp_once;
        let scaled_origin = if use_external {
            Point::new_scale(ctx.origin.x, ctx.origin.y)
        } else {
            Point::new(0, 0)
        };
        let start = ctx.last_pos + scaled_origin;
        let end = point + scaled_origin;
        let travel = Line::new(start, end);
        let mut result_pl = Polyline::new();
        let mut travel_intersection_count = 0usize;
        let startf = start.to_vec2d();
        let endf = end.to_vec2d();

        let perimeter_spacing = self.snapshot.perimeter_spacing;

        let inside_one_island = !self.lslices_offset.is_empty() && {
            let grid_lslice = self.build_grid_lslice();
            any_expolygon_contains_line(
                &self.lslices_offset,
                &self.lslices_offset_bboxes,
                &grid_lslice,
                &travel,
            )
        };

        if !use_external && (ctx.is_support_layer || (!self.lslices_offset.is_empty() && !inside_one_island))
        {
            // Initialise `m_internal` only when it is actually needed.
            let needs_init = self.internal.boundaries.is_empty()
                || !(self.internal.bbox.contains(startf) && self.internal.bbox.contains(endf));
            if needs_init {
                // Start or end fell outside the cached bbox; rebuild around them.
                self.internal.clear();
                let polys = to_polygons_expolygons(&get_boundary(&self.snapshot));
                init_boundary(&mut self.internal, polys, &[start, end]);
            }

            if !self.internal.boundaries.is_empty() {
                let grid = self.internal.build_grid();
                travel_intersection_count = avoid_perimeters(
                    &self.internal,
                    &grid,
                    start,
                    end,
                    perimeter_spacing,
                    &mut result_pl,
                );
                if !result_pl.points.is_empty() {
                    let last = result_pl.points.len() - 1;
                    result_pl.points[0] = start;
                    result_pl.points[last] = end;
                }
            }
        } else if use_external {
            // Initialise `m_external` only if an external travel actually happens.
            let needs_init = self.external.boundaries.is_empty()
                || !(self.external.bbox.contains(startf) && self.external.bbox.contains(endf));
            if needs_init {
                self.external.clear();
                let polys = get_boundary_external(&self.snapshot);
                init_boundary(&mut self.external, polys, &[start, end]);
            }

            if !self.external.boundaries.is_empty() {
                let grid = self.external.build_grid();
                travel_intersection_count = avoid_perimeters(
                    &self.external,
                    &grid,
                    start,
                    end,
                    perimeter_spacing,
                    &mut result_pl,
                );
                if !result_pl.points.is_empty() {
                    let last = result_pl.points.len() - 1;
                    result_pl.points[0] = start;
                    result_pl.points[last] = end;
                }
            }
        }

        if result_pl.points.is_empty() {
            // The travel is completely outside the bounding box.
            result_pl = Polyline::from_two_points(start, end);
            travel_intersection_count = 0;
        }

        let opt_max_detour = ctx.max_travel_detour_distance;
        let mut max_detour_length_exceeded = false;
        if opt_max_detour.value > 0.0 {
            let direct_length = travel.length();
            let detour = result_pl.length() - direct_length;
            let max_detour_length = if opt_max_detour.percent {
                direct_length * 0.01 * opt_max_detour.value
            } else {
                scaled(opt_max_detour.value) as f64
            };
            if detour > max_detour_length {
                result_pl = Polyline::from_two_points(start, end);
                max_detour_length_exceeded = true;
            }
        }

        let could_be_wipe_disabled = if use_external {
            result_pl.translate(Point::new(0, 0) - scaled_origin);
            false
        } else if max_detour_length_exceeded {
            false
        } else {
            let grid_lslice = self.build_grid_lslice();
            !need_wipe(
                ctx.z_lift_enabled,
                &self.lslices_offset,
                &self.lslices_offset_bboxes,
                &grid_lslice,
                &travel,
                &result_pl,
                travel_intersection_count,
            )
        };

        (result_pl, could_be_wipe_disabled)
    }
}

#[cfg(test)]
mod tests;
