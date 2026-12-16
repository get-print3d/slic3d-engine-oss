//! Port of libslic3r/Arachne/utils/ExtrusionLine.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! Not ported: the two `Slic3r::extrusion_paths_append` free functions at the
//! bottom of `ExtrusionLine.cpp`. They call `thick_polyline_to_multi_path` from
//! `libslic3r/VariableWidth.cpp`, which is a separate module and not part of
//! this wave; `to_thick_polyline` below is the half of that path that does
//! belong to Arachne, and the conversion to `ExtrusionPaths` will sit next to
//! `VariableWidth` when that lands.

use crate::libslic3r::scaled;
use crate::line::line_alg;
use crate::point::{cross2, Point, Points};
use crate::polygon::Polygon;
use crate::polyline::ThickPolyline;

use super::extrusion_junction::ExtrusionJunction;

/// `Arachne::ExtrusionLine`: a polyline extruded with a variable line width.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ExtrusionLine {
    /// Which inset this path represents, counted from the outside inwards.
    /// The outer wall has index 0.
    pub inset_idx: usize,
    /// Whether this is the odd (single, unpaired) wall in the middle of a thin
    /// feature, i.e. a line without a companion going back on the other side.
    pub is_odd: bool,
    /// Whether this is a closed polygonal path.
    pub is_closed: bool,
    /// The vertices this path runs along, each carrying its own width.
    pub junctions: Vec<ExtrusionJunction>,
}

impl Default for ExtrusionLine {
    /// `ExtrusionLine()`: upstream default-constructs `inset_idx` from `-1`
    /// assigned to a `size_t`, i.e. `SIZE_MAX`.
    fn default() -> Self {
        ExtrusionLine {
            inset_idx: usize::MAX,
            is_odd: true,
            is_closed: false,
            junctions: Vec::new(),
        }
    }
}

impl ExtrusionLine {
    /// `ExtrusionLine(inset_idx, is_odd)`.
    pub fn new(inset_idx: usize, is_odd: bool) -> Self {
        ExtrusionLine {
            inset_idx,
            is_odd,
            is_closed: false,
            junctions: Vec::new(),
        }
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.junctions.len()
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.junctions.is_empty()
    }

    #[inline]
    pub fn front(&self) -> ExtrusionJunction {
        self.junctions[0]
    }

    #[inline]
    pub fn back(&self) -> ExtrusionJunction {
        *self.junctions.last().unwrap()
    }

    #[inline]
    pub fn reverse(&mut self) {
        self.junctions.reverse();
    }

    /// `ExtrusionLine::getLength()` / `polylineLength()`.
    ///
    /// Upstream quirk kept: the loop starts with `prev = junctions.front()` and
    /// then immediately visits `junctions.front()` again, so the first segment
    /// contributes a zero length; the sum is still the polyline length.
    pub fn get_length(&self) -> i64 {
        if self.junctions.is_empty() {
            return 0;
        }
        let mut len: i64 = 0;
        let mut prev = self.junctions[0];
        for next in &self.junctions {
            len += (next.p - prev.p).norm() as i64;
            prev = *next;
        }
        if self.is_closed {
            len += (self.front().p - self.back().p).norm() as i64;
        }
        len
    }

    #[inline]
    pub fn polyline_length(&self) -> i64 {
        self.get_length()
    }

    /// `ExtrusionLine::toPolygon()`. When the line is not closed the result must
    /// be treated as a polyline.
    pub fn to_polygon(&self) -> Polygon {
        Polygon::from_points(self.junctions.iter().map(|j| j.p).collect())
    }

    /// `ExtrusionLine::is_contour()`.
    ///
    /// Arachne emits contours clockwise and holes counter-clockwise, the
    /// opposite of the rest of libslic3r; the test below is upstream's.
    pub fn is_contour(&self) -> bool {
        if !self.is_closed {
            return false;
        }
        self.to_polygon().is_clockwise()
    }

    /// `ExtrusionLine::area()`. Only meaningful on a closed line.
    pub fn area(&self) -> f64 {
        debug_assert!(self.is_closed);
        let mut a = 0.0;
        if self.junctions.len() >= 3 {
            let mut p1 = self.back().p.to_vec2d();
            for junction in &self.junctions {
                let p2 = junction.p.to_vec2d();
                a += cross2(p1, p2);
                p1 = p2;
            }
        }
        0.5 * a
    }

    /// `ExtrusionLine::calculateExtrusionAreaDeviationError(A, B, C)`.
    ///
    /// The extrusion area error (in scaled units squared) introduced by dropping
    /// the middle junction `b` of a straight `a-b-c` run and letting the merged
    /// segment use the length-weighted average width.
    pub fn calculate_extrusion_area_deviation_error(
        a: ExtrusionJunction,
        b: ExtrusionJunction,
        c: ExtrusionJunction,
    ) -> i64 {
        let ab_length = (b.p - a.p).norm() as i64;
        let bc_length = (c.p - b.p).norm() as i64;
        let width_diff = (b.w - a.w).abs().max((c.w - b.w).abs());
        if width_diff > 1 {
            // Adjust the width only if there is a difference, or else the
            // rounding errors may produce the wrong weighted average value.
            let ab_weight = (a.w + b.w) / 2;
            let bc_weight = (b.w + c.w) / 2;
            let weighted_average_width =
                (ab_length * ab_weight + bc_length * bc_weight) / (ab_length + bc_length);
            let ac_length = (c.p - a.p).norm() as i64;
            ((ab_weight * ab_length + bc_weight * bc_length) - (weighted_average_width * ac_length)).abs()
        } else {
            // If the width difference is very small, select the width of the
            // longer segment.
            if ab_length > bc_length {
                width_diff * bc_length
            } else {
                width_diff * ab_length
            }
        }
    }

    /// `ExtrusionLine::simplify(smallest_line_segment_squared,
    /// allowed_error_distance_squared, maximum_extrusion_area_deviation)`.
    ///
    /// Upstream quirks preserved and pinned by
    /// `simplify_removes_only_sub_micron_and_colinear_vertices` below:
    ///
    /// * the "5 micron" shortcut compares a *squared* length against
    ///   `scaled<coord_t>(0.025)` (25 000 scaled units), not against
    ///   `scaled(0.005)^2`; likewise the near-colinear test compares a squared
    ///   height against `scaled<coord_t>(0.001)` (1 000). Both are much smaller
    ///   than the comment suggests, so the shortcuts fire far less often than
    ///   the comment implies. Reproduced verbatim -- the numbers pick which
    ///   vertices survive and therefore the G-code.
    /// * `dist_greater` compares a *squared* norm against the un-squared
    ///   `smallest_line_segment_squared` threshold after a component-wise
    ///   pre-check against that same value.
    pub fn simplify(
        &mut self,
        smallest_line_segment_squared: i64,
        allowed_error_distance_squared: i64,
        maximum_extrusion_area_deviation: i64,
    ) {
        let min_path_size = if self.is_closed { 3 } else { 2 };
        if self.junctions.len() <= min_path_size {
            return;
        }

        // ExtrusionLines are treated as (open) polylines, so for a closed one the
        // first and last junction coincide and must not be touched; simplification
        // starts at index 1.
        let mut new_junctions: Vec<ExtrusionJunction> = Vec::new();
        new_junctions.push(self.junctions[0]);

        let mut previous = self.junctions[0];
        let mut previous_previous = if self.is_closed {
            self.junctions[self.junctions.len() - 2]
        } else {
            self.junctions[0]
        };

        // Twice the Shoelace formula for the area of the polygon per segment; see
        // the upstream comment about the "representative triangle".
        let initial = self.junctions[1];
        let mut accumulated_area_removed = previous.p.x * initial.p.y - previous.p.y * initial.p.x;

        let last_idx = self.junctions.len() - if self.is_closed { 0 } else { 1 };
        for point_idx in 1..last_idx {
            // For the last point of a closed polygon, use the first point of the
            // new polygon in case we modified it.
            let is_last = point_idx + 1 == self.junctions.len();
            let current = if is_last {
                new_junctions[0]
            } else {
                self.junctions[point_idx]
            };

            // Don't simplify closed polygons below 3 junctions.
            if self.is_closed && new_junctions.len() + (self.junctions.len() - point_idx) <= 3 {
                new_junctions.push(current);
                continue;
            }

            // Spill over in case of overflow, unless the [next] vertex would then
            // be equal to [previous].
            let spill_over = self.is_closed
                && point_idx + 2 >= self.junctions.len()
                && point_idx + 2 - self.junctions.len() < new_junctions.len();
            let next = if spill_over {
                new_junctions[point_idx + 2 - self.junctions.len()]
            } else {
                self.junctions[point_idx + 1]
            };

            let removed_area_next = current.p.x * next.p.y - current.p.y * next.p.x;
            let negative_area_closing = next.p.x * previous.p.y - next.p.y * previous.p.x;
            accumulated_area_removed += removed_area_next;

            let length2 = squared_norm_i64(current.p - previous.p);
            if length2 < scaled(0.025) {
                // Segments below the rounding error may always be deleted; the
                // width does not matter much in that case.
                continue;
            }

            let area_removed_so_far = accumulated_area_removed + negative_area_closing;
            let base_length_2 = squared_norm_i64(next.p - previous.p);

            if base_length_2 == 0 {
                // Two line segments form a line back and forth with no area.
                continue; // Remove the junction.
            }

            // h^2 = L^2 / b^2, with L twice the shoelace area of the cut-off region.
            let height_2 =
                ((area_removed_so_far as f64) * (area_removed_so_far as f64) / (base_length_2 as f64)) as i64;
            let extrusion_area_error =
                Self::calculate_extrusion_area_deviation_error(previous, current, next);
            if height_2 <= scaled(0.001)
                && line_alg::distance_to_infinite(previous.p, next.p, current.p) <= scaled(0.001) as f64
                && extrusion_area_error <= maximum_extrusion_area_deviation
            {
                // Almost exactly colinear and the extrusion area barely changes:
                // remove the current junction.
                continue;
            }

            if length2 < smallest_line_segment_squared && height_2 <= allowed_error_distance_squared {
                let next_length2 = squared_norm_i64(current.p - next.p);
                if next_length2 > 4 * smallest_line_segment_squared {
                    // Special case; the next line is long. Removing this vertex
                    // could produce a noticeable artifact, so try to move it onto
                    // the intersection of the two neighbouring lines instead and
                    // drop the previous vertex.
                    //                o < prev_prev
                    //                |
                    //                o < prev
                    //                  \  < short segment
                    // intersection > +   o-------------------o < next
                    //                    ^ current
                    let intersection_point = crate::line::Line::new(previous_previous.p, previous.p)
                        .intersection_infinite(&crate::line::Line::new(current.p, next.p));
                    let dist_greater = |p1: Point, p2: Point, threshold: i64| -> bool {
                        let vec = (p1 - p2).cwise_abs();
                        if vec.x > threshold || vec.y > threshold {
                            // Definitely greater; skip the squared norm to avoid
                            // an arithmetic overflow.
                            return true;
                        }
                        squared_norm_i64(vec) > threshold
                    };
                    match intersection_point {
                        Some(ip)
                            if line_alg::distance_to_infinite_squared(previous.p, current.p, ip)
                                <= allowed_error_distance_squared as f64
                                && !dist_greater(ip, previous.p, smallest_line_segment_squared)
                                && !dist_greater(ip, current.p, smallest_line_segment_squared) =>
                        {
                            // New point seems like a valid one.
                            let new_to_add = ExtrusionJunction::new(ip, current.w, current.perimeter_index);
                            // If there was a previous point added, remove it.
                            if !new_junctions.is_empty() {
                                new_junctions.pop();
                                previous = previous_previous;
                            }
                            accumulated_area_removed = removed_area_next;
                            previous_previous = previous;
                            previous = new_to_add;
                            new_junctions.push(new_to_add);
                            continue;
                        }
                        _ => {
                            // We can't find a better spot for it, but the line is
                            // longer than the rounding error, so leave it in.
                        }
                    }
                } else {
                    continue; // Remove the junction.
                }
            }
            // The junction isn't removed.
            accumulated_area_removed = removed_area_next;
            previous_previous = previous;
            previous = current;
            new_junctions.push(current);
        }

        if self.is_closed {
            // The first and last points should be the same for a closed polygon;
            // the last one was processed above, so copy it into the first.
            let back = new_junctions.last().unwrap().p;
            new_junctions[0].p = back;
        } else {
            new_junctions.push(*self.junctions.last().unwrap());
        }

        self.junctions = new_junctions;
    }
}

#[inline]
fn squared_norm_i64(p: Point) -> i64 {
    p.x * p.x + p.y * p.y
}

/// `Arachne::to_thick_polyline(path)`.
///
/// Every segment takes the width of its start junction on the `a` side and of
/// its end junction on the `b` side, so the widths vector has `2*(n-1)` entries.
pub fn to_thick_polyline(path: &[ExtrusionJunction]) -> ThickPolyline {
    debug_assert!(path.len() >= 2);
    let mut out = ThickPolyline::new();
    out.points.push(path[0].p);
    out.width.push(path[0].z() as f64);
    out.points.push(path[1].p);
    out.width.push(path[1].z() as f64);

    let mut it_prev = 1usize;
    for (idx, j) in path.iter().enumerate().skip(2) {
        out.points.push(j.p);
        out.width.push(path[it_prev].z() as f64);
        out.width.push(j.z() as f64);
        it_prev = idx;
    }
    out
}

/// `Arachne::to_polygon(const ExtrusionLine&)`: the closed line without its
/// duplicated last junction.
pub fn to_polygon(line: &ExtrusionLine) -> Polygon {
    debug_assert!(line.junctions.len() >= 3);
    debug_assert_eq!(line.junctions[0].p, line.junctions[line.junctions.len() - 1].p);
    Polygon::from_points(
        line.junctions[..line.junctions.len() - 1]
            .iter()
            .map(|j| j.p)
            .collect(),
    )
}

/// `Arachne::to_points(const ExtrusionLine&)`.
pub fn to_points(line: &ExtrusionLine) -> Points {
    line.junctions.iter().map(|j| j.p).collect()
}

/// `Arachne::VariableWidthLines`: the lines generated by libArachne.
pub type VariableWidthLines = Vec<ExtrusionLine>;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::libslic3r::scaled;

    fn junction(x: f64, y: f64, w: f64) -> ExtrusionJunction {
        ExtrusionJunction::new(Point::new_scale(x, y), scaled(w), 0)
    }

    #[test]
    fn get_length_of_open_and_closed_lines() {
        let mut line = ExtrusionLine::new(0, false);
        line.junctions = vec![
            junction(0., 0., 0.45),
            junction(3., 0., 0.45),
            junction(3., 4., 0.45),
        ];
        assert_eq!(line.get_length(), scaled(7.0));
        line.is_closed = true;
        // The closing segment is 5 mm (3-4-5 triangle).
        assert_eq!(line.get_length(), scaled(12.0));
    }

    #[test]
    fn area_and_is_contour_follow_arachne_winding() {
        let mut line = ExtrusionLine::new(0, false);
        // Clockwise in libslic3r's y-up convention -> Arachne calls this a contour.
        line.junctions = vec![
            junction(0., 0., 0.45),
            junction(0., 10., 0.45),
            junction(10., 10., 0.45),
            junction(10., 0., 0.45),
        ];
        line.is_closed = true;
        assert!(line.area() < 0.0);
        assert!(line.is_contour());
        line.junctions.reverse();
        assert!(line.area() > 0.0);
        assert!(!line.is_contour());
    }

    #[test]
    fn simplify_removes_only_sub_micron_and_colinear_vertices() {
        // Upstream quirk pin: the "5 micron" shortcut compares a squared length
        // against scaled(0.025) == 25000, i.e. any segment shorter than about
        // 158 scaled units (0.000158 mm). A 0.001 mm segment is *longer* than
        // that, so it is not removed by that rule -- but it is exactly colinear,
        // so the colinearity rule removes it anyway.
        let mut line = ExtrusionLine::new(0, false);
        line.junctions = vec![
            junction(0., 0., 0.45),
            junction(1., 0., 0.45),
            junction(1.001, 0., 0.45),
            junction(5., 0., 0.45),
        ];
        let res = scaled(0.5);
        let dev = scaled(0.025);
        line.simplify(res * res, dev * dev, scaled(2.));
        assert_eq!(line.junctions.len(), 2);
        assert_eq!(line.junctions[0].p, Point::new_scale(0., 0.));
        assert_eq!(line.junctions[1].p, Point::new_scale(5., 0.));
    }

    #[test]
    fn simplify_keeps_short_lines_untouched() {
        let mut line = ExtrusionLine::new(0, false);
        line.junctions = vec![junction(0., 0., 0.45), junction(1., 0., 0.45)];
        line.simplify(
            scaled(0.5) * scaled(0.5),
            scaled(0.025) * scaled(0.025),
            scaled(2.),
        );
        assert_eq!(line.junctions.len(), 2);
    }

    #[test]
    fn simplify_keeps_a_real_corner() {
        let mut line = ExtrusionLine::new(0, false);
        line.junctions = vec![
            junction(0., 0., 0.45),
            junction(5., 0., 0.45),
            junction(5., 5., 0.45),
        ];
        let before = line.junctions.clone();
        line.simplify(
            scaled(0.5) * scaled(0.5),
            scaled(0.025) * scaled(0.025),
            scaled(2.),
        );
        assert_eq!(line.junctions, before);
    }

    #[test]
    fn extrusion_area_deviation_is_zero_for_constant_width() {
        let a = junction(0., 0., 0.45);
        let b = junction(1., 0., 0.45);
        let c = junction(3., 0., 0.45);
        assert_eq!(
            ExtrusionLine::calculate_extrusion_area_deviation_error(a, b, c),
            0
        );
    }

    #[test]
    fn to_thick_polyline_duplicates_interior_widths() {
        let js = vec![
            junction(0., 0., 0.4),
            junction(1., 0., 0.5),
            junction(2., 0., 0.6),
        ];
        let tp = to_thick_polyline(&js);
        assert_eq!(tp.points.len(), 3);
        assert_eq!(tp.width.len(), 4);
        assert_eq!(tp.width[0], scaled(0.4) as f64);
        assert_eq!(tp.width[1], scaled(0.5) as f64);
        assert_eq!(tp.width[2], scaled(0.5) as f64);
        assert_eq!(tp.width[3], scaled(0.6) as f64);
    }
}
