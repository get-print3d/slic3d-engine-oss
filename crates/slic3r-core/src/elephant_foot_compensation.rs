//! Port of libslic3r/ElephantFootCompensation.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! Shrinks the first layer inwards by up to `compensation`, but only where the
//! contour is wide enough to afford it, so that thin features are not pinched
//! off. The available width at each contour point is measured with
//! `contour_distance2` against an [`crate::edge_grid::Grid`] built over the
//! (simplified) input, the resulting per-point deltas are smoothed along the
//! contour and finally applied with `variable_offset_inner_ex`.
//!
//! Not ported:
//!
//! * `contour_distance` — the SDF fan-of-rays distance. Upstream's own comment
//!   says it "has been superseded by contour_distance2()", and nothing calls it
//!   at this commit; it is dead code in the C++ tree as well.
//! * `smooth_compensation` — inside `#if 0` upstream.
//! * the `CONTOUR_DISTANCE_DEBUG_SVG` / `TESTS_EXPORT_SVGS` blocks.

use crate::bounding_box::BoundingBox;
use crate::clipper_utils::variable_offset_inner_ex;
use crate::edge_grid::Grid;
use crate::expolygon::{get_extents, ExPolygon, ExPolygons};
use crate::flow::Flow;
use crate::libslic3r::{scale_, scaled_epsilon, CoordT, PI};
use crate::point::{cross2, Point, Points, Vec2d, Vec2f};

/// `Slic3r::prev_idx_modulo(i, container)`.
#[inline]
fn prev_idx_modulo(idx: usize, count: usize) -> usize {
    if idx == 0 {
        count - 1
    } else {
        idx - 1
    }
}

/// `Slic3r::next_idx_modulo(i, container)`.
#[inline]
fn next_idx_modulo(idx: usize, count: usize) -> usize {
    let idx = idx + 1;
    if idx == count {
        0
    } else {
        idx
    }
}

/// `Slic3r::lerp(a, b, t)` for `float` values: the arithmetic happens in `double`
/// (because `1. - t` and `t` are `double` in C++) and only the result is narrowed.
#[inline]
fn lerp_f32(a: f32, b: f32, t: f64) -> f32 {
    ((1.0 - t) * (a as f64) + t * (b as f64)) as f32
}

/// `struct ResampledPoint`.
#[derive(Clone, Copy, Debug)]
pub struct ResampledPoint {
    pub idx_src: usize,
    /// Is this point interpolated or an original one?
    pub interpolated: bool,
    /// Euclidean distance along the curve from the 0th point.
    pub curve_parameter: f64,
}

// ---------------------------------------------------------------------------
// resample_polygon
// ---------------------------------------------------------------------------

/// `resample_polygon(contour, dist, resampled_point_parameters)`.
///
/// Inserts interpolated points so that no segment is longer than `dist`, and
/// records for every output point which source point it belongs to and its
/// arc-length parameter.
///
/// Upstream quirk, preserved: during the first pass `curve_parameter` holds the
/// *step length* of the segment the point belongs to, not the arc length; the
/// running sum that turns it into an arc length is a separate second pass. The
/// consequence is that the very first output point keeps the step length of the
/// wrap-around segment (`contour.back() -> contour[0]`) as its parameter rather
/// than zero, and every later parameter is offset by that amount.
pub fn resample_polygon(contour: &Points, dist: f64) -> (Points, Vec<ResampledPoint>) {
    let mut out = Points::with_capacity(contour.len());
    let mut resampled_point_parameters: Vec<ResampledPoint> = Vec::with_capacity(contour.len());
    if contour.len() > 2 {
        let mut pt_prev = contour[contour.len() - 1].to_vec2d();
        for (idx_this, pt) in contour.iter().enumerate() {
            let pt_this = pt.to_vec2d();
            let v = pt_this - pt_prev;
            let l = v.norm();
            let n = (l / dist).ceil() as usize;
            let n = n.max(1);
            let l_step = l / (n as f64);
            for i in 1..n {
                let interpolation_parameter = (i as f64) / (n as f64);
                let new_pt = pt_prev + v * interpolation_parameter;
                out.push(Point::new(new_pt.x as CoordT, new_pt.y as CoordT));
                resampled_point_parameters.push(ResampledPoint {
                    idx_src: idx_this,
                    interpolated: true,
                    curve_parameter: l_step,
                });
            }
            out.push(*pt);
            resampled_point_parameters.push(ResampledPoint {
                idx_src: idx_this,
                interpolated: false,
                curve_parameter: l_step,
            });
            pt_prev = pt_this;
        }
        for i in 1..resampled_point_parameters.len() {
            resampled_point_parameters[i].curve_parameter +=
                resampled_point_parameters[i - 1].curve_parameter;
        }
    }
    (out, resampled_point_parameters)
}

// ---------------------------------------------------------------------------
// contour_distance2
// ---------------------------------------------------------------------------

/// `Visitor::dir_inside_at_point(contour, i)`: the (unnormalized) inward normal
/// at a contour vertex.
fn dir_inside_at_point(contour: &Points, i: usize) -> Vec2d {
    let iprev = prev_idx_modulo(i, contour.len());
    let inext = next_idx_modulo(i, contour.len());
    let v1 = (contour[i] - contour[iprev]).to_vec2d();
    let v2 = (contour[inext] - contour[i]).to_vec2d();
    Vec2d::new(-v1.y - v2.y, v1.x + v2.x)
}

/// `Visitor::inside_corner(contour, i, pt_oposite)`.
fn inside_corner(contour: &crate::edge_grid::Contour<'_>, i: usize, pt_oposite: Point) -> bool {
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
fn left_of_segment(contour: &crate::edge_grid::Contour<'_>, i: usize, pt_oposite: Point) -> bool {
    let pt = pt_oposite.to_vec2d();
    let pt_this = contour.segment_start(i);
    let pt_next = contour.segment_end(i);
    let v = (pt_next - pt_this).to_vec2d();
    cross2(v, pt - pt_this.to_vec2d()) > 0.0
}

/// `std::lower_bound(resampled_point_parameters, ResampledPoint(ipt, false, 0.), lower)`
/// with `lower(l, r) = l.idx_src < r.idx_src || (l.idx_src == r.idx_src && int(l.interpolated) > int(r.interpolated))`.
#[inline]
fn lower_bound_resampled(params: &[ResampledPoint], ipt: usize) -> usize {
    params.partition_point(|e| e.idx_src < ipt || (e.idx_src == ipt && e.interpolated))
}

/// `contour_distance2(grid, idx_contour, contour, resampled_point_parameters, compensation, search_radius)`.
///
/// The distance to the closest point of the `ExPolygon` stored in the grid,
/// filtering out points of the *same* contour in concave regions or in convex
/// regions with low curvature (curvature estimated as the ratio between contour
/// length and the chordal distance crossing the contour ends).
pub fn contour_distance2(
    grid: &Grid<'_>,
    idx_contour: usize,
    contour: &Points,
    resampled_point_parameters: &[ResampledPoint],
    compensation: f64,
    search_radius: f64,
) -> Vec<f32> {
    debug_assert!(!contour.is_empty());
    debug_assert!(contour.len() >= 2);

    let mut out: Vec<f32> = Vec::new();
    if contour.len() <= 2 {
        return out;
    }

    let dist_same_contour_accept = 0.5 * compensation * PI;
    let dist_same_contour_reject = search_radius;
    let se = scaled_epsilon();

    out.reserve(contour.len());
    let radius_vector = Point::new(search_radius as CoordT, search_radius as CoordT);
    for (idx_point, &point) in contour.iter().enumerate() {
        // `Visitor::init`.
        let dir_inside = dir_inside_at_point(contour, idx_point);
        let mut found = false;
        let mut distance = f64::MAX;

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
                // Closest point from `point` to the segment.
                let foot = seg_a.to_vec2d() + v * t;
                let bisector = foot - point.to_vec2d();
                let dist = bisector.norm();
                if (!found || dist < distance) && dir_inside.dot(bisector) > 0.0 {
                    let mut accept = true;
                    if cs.0 == idx_contour {
                        // Complex case: the closest segment originates from the
                        // same contour as the starting point. Reject the closest
                        // point if its distance along the contour is reasonable
                        // compared to the current contour bisector.
                        let mut param_lo = resampled_point_parameters[idx_point].curve_parameter;
                        let mut param_hi;
                        let param_end =
                            resampled_point_parameters[resampled_point_parameters.len() - 1].curve_parameter;
                        let seg_contour = &grid.contours()[cs.0];
                        let ipt = cs.1;
                        {
                            let it = lower_bound_resampled(resampled_point_parameters, ipt);
                            debug_assert!(
                                it < resampled_point_parameters.len()
                                    && resampled_point_parameters[it].idx_src == ipt
                                    && !resampled_point_parameters[it].interpolated
                            );
                            param_hi = t * l2.sqrt();
                            if ipt + 1 < seg_contour.points().len() && it < resampled_point_parameters.len() {
                                param_hi += resampled_point_parameters[it].curve_parameter;
                            }
                        }
                        if param_lo > param_hi {
                            std::mem::swap(&mut param_lo, &mut param_hi);
                        }
                        let dist_along_contour = (param_hi - param_lo).min(param_lo + param_end - param_hi);
                        if dist_along_contour < dist_same_contour_accept {
                            accept = false;
                        } else if dist < dist_same_contour_reject + se {
                            // `point` is close to `foot`. Accept it only if the
                            // path along the contour is significantly longer than
                            // the bisector, i.e. the path does not bulge away from
                            // the bisector too much. The bulge is estimated as 0.6
                            // of the circumference of the circle drawn around the
                            // bisector. Test whether the contour is convex or
                            // concave.
                            let inside = if t == 0.0 {
                                inside_corner(seg_contour, ipt, point)
                            } else if t == 1.0 {
                                inside_corner(seg_contour, seg_contour.segment_idx_next(ipt), point)
                            } else {
                                left_of_segment(seg_contour, ipt, point)
                            };
                            accept = inside && dist_along_contour > 0.6 * PI * dist;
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
        out.push(if found {
            distance.min(search_radius) as f32
        } else {
            search_radius as f32
        });
    }

    out
}

// ---------------------------------------------------------------------------
// smooth_compensation_banded
// ---------------------------------------------------------------------------

/// `smooth_compensation_banded(contour, band, compensation, strength, num_iterations)`.
///
/// A Laplacian smoothing pass whose neighbours are taken at an arc length of at
/// least `band` along the contour rather than at the immediate neighbours, so
/// that a densely resampled contour is not over-smoothed.
///
/// Upstream quirk, preserved: `use_min` is a `static constexpr bool` set to
/// `false`, so the `std::min` variants are compiled out. Only the interpolating
/// branch is ported; the `use_min` alternative is noted here and left out.
pub fn smooth_compensation_banded(
    contour: &Points,
    band: f32,
    compensation: &mut [f32],
    strength: f32,
    num_iterations: usize,
) {
    debug_assert_eq!(contour.len(), compensation.len());
    debug_assert!(contour.len() > 2);
    if contour.len() != compensation.len() || contour.len() < 3 {
        return;
    }
    let n = contour.len();
    let mut out: Vec<f32> = compensation.to_vec();
    let dist_min2 = band * band;
    for _iter in 0..num_iterations {
        for i in 0..n {
            let pthis = Vec2f::new(contour[i].x as f32, contour[i].y as f32);

            // Backwards along the contour.
            let mut j = prev_idx_modulo(i, n);
            let mut pprev = Vec2f::new(contour[j].x as f32, contour[j].y as f32);
            let mut prev = compensation[j];
            let mut l2 = (pthis - pprev).squared_norm();
            if l2 < dist_min2 {
                let mut l = l2.sqrt();
                let mut jprev = j;
                j = prev_idx_modulo(j, n);
                while j != i {
                    let pp = Vec2f::new(contour[j].x as f32, contour[j].y as f32);
                    let lthis = (pp - pprev).norm() as f32;
                    let lnext = l + lthis;
                    if lnext > band {
                        // Interpolate the compensation value.
                        prev = lerp_f32(compensation[jprev], compensation[j], ((band - l) / lthis) as f64);
                        break;
                    }
                    prev = compensation[j];
                    pprev = pp;
                    l = lnext;
                    jprev = j;
                    j = prev_idx_modulo(j, n);
                }
            }

            // Forwards along the contour.
            j = next_idx_modulo(i, n);
            pprev = Vec2f::new(contour[j].x as f32, contour[j].y as f32);
            let mut next = compensation[j];
            l2 = (pprev - pthis).squared_norm();
            if l2 < dist_min2 {
                let mut l = l2.sqrt();
                let mut jprev = j;
                j = next_idx_modulo(j, n);
                while j != i {
                    let pp = Vec2f::new(contour[j].x as f32, contour[j].y as f32);
                    let lthis = (pp - pprev).norm() as f32;
                    let lnext = l + lthis;
                    if lnext > band {
                        next = lerp_f32(compensation[jprev], compensation[j], ((band - l) / lthis) as f64);
                        break;
                    }
                    next = compensation[j];
                    pprev = pp;
                    l = lnext;
                    jprev = j;
                    j = next_idx_modulo(j, n);
                }
            }

            let laplacian = compensation[i] * (1.0 - strength) + 0.5 * strength * (prev + next);
            // Compensations are negative. Only apply the Laplacian if it leads to
            // lower compensation.
            out[i] = laplacian.max(compensation[i]);
        }
        compensation.copy_from_slice(&out);
    }
}

// ---------------------------------------------------------------------------
// elephant_foot_compensation
// ---------------------------------------------------------------------------

/// `validate_expoly_orientation(expoly)` (debug only upstream).
fn validate_expoly_orientation(expoly: &ExPolygon) -> bool {
    let mut valid = expoly.contour.is_counter_clockwise();
    for h in &expoly.holes {
        valid &= h.is_clockwise();
    }
    valid
}

/// `elephant_foot_compensation(const ExPolygon&, double min_contour_width, double compensation)`.
pub fn elephant_foot_compensation(
    input_expoly: &ExPolygon,
    min_contour_width: f64,
    compensation: f64,
) -> ExPolygon {
    debug_assert!(validate_expoly_orientation(input_expoly));

    let scaled_compensation = scale_(compensation);
    let min_contour_width = scale_(min_contour_width);
    let min_contour_width_compensated = min_contour_width + 2.0 * scaled_compensation;
    // Make the search radius a bit larger for the averaging in contour_distance
    // over a fan of rays to work.
    let search_radius = min_contour_width_compensated + min_contour_width * 0.5;

    let bbox = get_extents(input_expoly);
    let bbox_size = bbox.size();
    let se = scaled_epsilon();

    if (bbox_size.x as f64) < min_contour_width_compensated + se
        || (bbox_size.y as f64) < min_contour_width_compensated + se
        || input_expoly.area() < min_contour_width_compensated * min_contour_width_compensated * 5.0
    {
        // The contour is tiny. Don't correct it.
        return input_expoly.clone();
    }

    let simplified_vec = input_expoly.simplify(se);
    let Some(simplified) = simplified_vec.into_iter().next() else {
        // `simplify()` returned nothing; upstream would dereference `front()` on
        // an empty vector. Don't compensate.
        return input_expoly.clone();
    };
    debug_assert!(validate_expoly_orientation(&simplified));

    let mut grid_bbox = crate::polygon::get_extents(&simplified.contour);
    grid_bbox.offset(se);
    let mut grid = Grid::with_bbox(grid_bbox);
    grid.create_from_expolygon(&simplified, (0.7 * search_radius) as CoordT);

    let mut deltas: Vec<Vec<f32>> = Vec::with_capacity(simplified.holes.len() + 1);
    let mut resampled = simplified.clone();
    let resample_interval = scale_(0.5);
    for idx_contour in 0..=simplified.holes.len() {
        let poly = if idx_contour == 0 {
            &mut resampled.contour
        } else {
            &mut resampled.holes[idx_contour - 1]
        };
        let (points, resampled_point_parameters) = resample_polygon(&poly.points, resample_interval);
        poly.points = points;
        debug_assert_eq!(poly.is_counter_clockwise(), idx_contour == 0);
        let poly_points = poly.points.clone();
        let mut dists = contour_distance2(
            &grid,
            idx_contour,
            &poly_points,
            &resampled_point_parameters,
            scaled_compensation,
            search_radius,
        );
        for d in dists.iter_mut() {
            // Convert the contour width to the available compensation distance.
            if (*d as f64) < min_contour_width {
                *d = 0.0;
            } else if (*d as f64) > min_contour_width_compensated {
                *d = -(scaled_compensation as f32);
            } else {
                *d = -(*d - min_contour_width as f32) / 2.0;
            }
            debug_assert!(*d >= -(scaled_compensation as f32) && *d <= 0.0);
        }
        if poly_points.len() > 2 && dists.len() == poly_points.len() {
            smooth_compensation_banded(&poly_points, (0.8 * resample_interval) as f32, &mut dists, 0.3, 3);
        }
        deltas.push(dists);
    }

    let out_vec = variable_offset_inner_ex(&resampled, &deltas, 2.0);
    let out = if out_vec.len() == 1 {
        out_vec.into_iter().next().unwrap()
    } else {
        // Something went wrong, don't compensate.
        input_expoly.clone()
    };

    debug_assert!(validate_expoly_orientation(&out));
    out
}

/// `elephant_foot_compensation(const ExPolygons&, double min_contour_width, double compensation)`.
pub fn elephant_foot_compensation_expolygons(
    input: &ExPolygons,
    min_contour_width: f64,
    compensation: f64,
) -> ExPolygons {
    let mut out = ExPolygons::with_capacity(input.len());
    for expoly in input {
        out.push(elephant_foot_compensation(
            expoly,
            min_contour_width,
            compensation,
        ));
    }
    out
}

/// `elephant_foot_compensation(const ExPolygon&, const Flow&, double compensation)`.
///
/// The contour must be wide enough to fit the external perimeter plus the
/// compensation on both sides.
pub fn elephant_foot_compensation_flow(
    input: &ExPolygon,
    external_perimeter_flow: &Flow,
    compensation: f64,
) -> ExPolygon {
    let min_contour_width = (external_perimeter_flow.width() + external_perimeter_flow.spacing()) as f64;
    elephant_foot_compensation(input, min_contour_width, compensation)
}

/// `elephant_foot_compensation(const ExPolygons&, const Flow&, double compensation)`.
pub fn elephant_foot_compensation_expolygons_flow(
    input: &ExPolygons,
    external_perimeter_flow: &Flow,
    compensation: f64,
) -> ExPolygons {
    let mut out = ExPolygons::with_capacity(input.len());
    for expoly in input {
        out.push(elephant_foot_compensation_flow(
            expoly,
            external_perimeter_flow,
            compensation,
        ));
    }
    out
}

#[cfg(test)]
mod tests {
    //! Ported from third_party/OrcaSlicer/tests/libslic3r/test_elephant_foot_compensation.cpp.

    use super::*;
    use crate::libslic3r::unscale;
    use crate::polygon::Polygon;

    fn sp(x: f64, y: f64) -> Point {
        Point::new_scale(x, y)
    }

    /// A CCW square of side `s` mm centered on the origin.
    fn square(s: f64) -> ExPolygon {
        let h = s / 2.0;
        ExPolygon::from_contour(Polygon::from_points(vec![
            sp(-h, -h),
            sp(h, -h),
            sp(h, h),
            sp(-h, h),
        ]))
    }

    #[test]
    fn resample_polygon_densifies_and_parameterises() {
        // A 10 mm square resampled at 1 mm: 10 points per side.
        let contour = square(10.0).contour.points;
        let (out, params) = resample_polygon(&contour, scale_(1.0));
        assert_eq!(out.len(), params.len());
        assert!(out.len() >= 40, "got {} points", out.len());
        // Exactly four non-interpolated points, one per source vertex.
        assert_eq!(params.iter().filter(|p| !p.interpolated).count(), 4);
        // The curve parameter is monotonically non-decreasing.
        for w in params.windows(2) {
            assert!(w[1].curve_parameter >= w[0].curve_parameter);
        }
        // Every original vertex survives.
        for p in &contour {
            assert!(out.contains(p), "vertex {p} lost");
        }
    }

    #[test]
    fn resample_polygon_ignores_degenerate_contours() {
        let (out, params) = resample_polygon(&vec![sp(0.0, 0.0), sp(1.0, 0.0)], scale_(0.1));
        assert!(out.is_empty());
        assert!(out.len() == params.len());
    }

    #[test]
    fn tiny_contours_are_left_alone() {
        // `test_elephant_foot_compensation.cpp`: a contour smaller than the
        // compensated minimum width must come back unchanged.
        let input = square(0.3);
        let out = elephant_foot_compensation(&input, 0.6, 0.2);
        assert_eq!(out.contour.points, input.contour.points);
    }

    #[test]
    fn zero_compensation_barely_changes_a_square() {
        let input = square(20.0);
        let out = elephant_foot_compensation(&input, 0.6, 0.0);
        let area_in = unscale(1) * unscale(1) * input.area();
        let area_out = unscale(1) * unscale(1) * out.area();
        assert!((area_in - area_out).abs() < 0.05, "area {area_in} -> {area_out}");
    }

    #[test]
    fn a_wide_square_shrinks_by_the_compensation() {
        // `test_elephant_foot_compensation.cpp`, "sacrificial" case: a large
        // square is wide everywhere, so the full compensation is applied and the
        // result is the square inset by `compensation` on every side.
        let input = square(20.0);
        let compensation = 0.2;
        let out = elephant_foot_compensation(&input, 0.6, compensation);
        assert!(!out.contour.points.is_empty());
        let bbox = crate::polygon::get_extents(&out.contour);
        let w = unscale(bbox.size().x);
        let h = unscale(bbox.size().y);
        assert!(
            (w - (20.0 - 2.0 * compensation)).abs() < 0.05,
            "width {w}, expected {}",
            20.0 - 2.0 * compensation
        );
        assert!((h - (20.0 - 2.0 * compensation)).abs() < 0.05, "height {h}");
        assert!(out.contour.is_counter_clockwise());
    }

    #[test]
    fn a_square_with_a_hole_keeps_its_hole_and_orientation() {
        let mut input = square(20.0);
        // A CW hole of 6 mm.
        let mut hole = square(6.0).contour;
        hole.make_clockwise();
        input.holes.push(hole);
        let out = elephant_foot_compensation(&input, 0.6, 0.2);
        assert_eq!(out.holes.len(), 1);
        assert!(out.contour.is_counter_clockwise());
        assert!(out.holes[0].is_clockwise());
        // The hole grows: the compensation moves material away from the walls.
        let hole_bbox = crate::polygon::get_extents(&out.holes[0]);
        assert!(unscale(hole_bbox.size().x) >= 6.0 - 0.05);
    }

    #[test]
    fn a_thin_bar_is_not_pinched_off() {
        // A 40 x 0.4 mm bar is narrower than `min_contour_width`, so no
        // compensation may be applied: pinching it off would delete the feature.
        let input = ExPolygon::from_contour(Polygon::from_points(vec![
            sp(-20.0, -0.2),
            sp(20.0, -0.2),
            sp(20.0, 0.2),
            sp(-20.0, 0.2),
        ]));
        let out = elephant_foot_compensation(&input, 0.6, 0.2);
        assert!(!out.contour.points.is_empty());
        assert!(out.area() > 0.0);
    }

    #[test]
    fn expolygons_overload_maps_elementwise() {
        let input: ExPolygons = vec![square(20.0), square(0.3)];
        let out = elephant_foot_compensation_expolygons(&input, 0.6, 0.2);
        assert_eq!(out.len(), 2);
        // The tiny one is untouched.
        assert_eq!(out[1].contour.points, input[1].contour.points);
    }

    #[test]
    fn smooth_compensation_banded_never_raises_the_compensation() {
        // Compensations are negative; the Laplacian is applied only when it makes
        // the value larger (less negative), so no point ever gets *more*
        // compensation than it started with.
        let contour = square(10.0).contour.points;
        let (pts, _) = resample_polygon(&contour, scale_(0.5));
        let mut comp: Vec<f32> = (0..pts.len())
            .map(|i| if i % 7 == 0 { -200.0 } else { -100.0 })
            .collect();
        let before = comp.clone();
        smooth_compensation_banded(&pts, (0.8 * scale_(0.5)) as f32, &mut comp, 0.3, 3);
        assert_eq!(comp.len(), before.len());
        for (a, b) in comp.iter().zip(before.iter()) {
            assert!(*a >= *b - 1e-3, "{a} < {b}");
            assert!(*a <= 0.0);
        }
    }
}
