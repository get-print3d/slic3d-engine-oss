//! Port of libslic3r/MultiPoint.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! Upstream `MultiPoint` is the common base class of `Polygon` and `Polyline`.
//! Here it is the [`MultiPoint`] trait: implementors provide `points()`,
//! `last_point()` and `lines()`, everything else is a provided method that
//! `Polygon` / `Polyline` may override exactly where upstream overrides it.

use crate::bounding_box::{BoundingBox, BoundingBox3};
use crate::libslic3r::{scaled_epsilon, sqr, CoordT, SlicingError};
use crate::line::{Line, Line3, Lines, Lines3};
use crate::point::{cross2, Point, Points, Points3, Vec2d};

/// `MultiPoint`: a sequence of scaled integer points.
pub trait MultiPoint {
    fn points(&self) -> &Points;
    fn points_mut(&mut self) -> &mut Points;
    /// Last point of the sequence (first point again for a closed `Polygon`).
    fn last_point(&self) -> &Point;
    fn lines(&self) -> Lines;

    fn scale(&mut self, factor: f64) {
        for pt in self.points_mut() {
            *pt *= factor;
        }
    }

    fn scale_xy(&mut self, factor_x: f64, factor_y: f64) {
        for pt in self.points_mut() {
            pt.x = (pt.x as f64 * factor_x) as CoordT;
            pt.y = (pt.y as f64 * factor_y) as CoordT;
        }
    }

    /// `translate(double x, double y)`: `Point(coord_t(x), coord_t(y))` truncates.
    fn translate_xy(&mut self, x: f64, y: f64) {
        self.translate(Point::new(x as CoordT, y as CoordT));
    }

    fn translate(&mut self, v: Point) {
        for pt in self.points_mut() {
            *pt += v;
        }
    }

    fn rotate(&mut self, angle: f64) {
        self.rotate_cs(angle.cos(), angle.sin());
    }

    fn rotate_cs(&mut self, cos_angle: f64, sin_angle: f64) {
        for pt in self.points_mut() {
            let cur_x = pt.x as f64;
            let cur_y = pt.y as f64;
            pt.x = (cos_angle * cur_x - sin_angle * cur_y).round() as CoordT;
            pt.y = (cos_angle * cur_y + sin_angle * cur_x).round() as CoordT;
        }
    }

    fn rotate_about(&mut self, angle: f64, center: Point) {
        let s = angle.sin();
        let c = angle.cos();
        for pt in self.points_mut() {
            let v = *pt - center;
            pt.x = (center.x as f64 + c * v.x as f64 - s * v.y as f64).round() as CoordT;
            pt.y = (center.y as f64 + c * v.y as f64 + s * v.x as f64).round() as CoordT;
        }
    }

    fn reverse(&mut self) {
        self.points_mut().reverse();
    }

    fn front(&self) -> &Point {
        &self.points()[0]
    }

    fn back(&self) -> &Point {
        self.points().last().expect("MultiPoint::back on empty point set")
    }

    fn first_point(&self) -> &Point {
        self.front()
    }

    fn size(&self) -> usize {
        self.points().len()
    }

    fn empty(&self) -> bool {
        self.points().is_empty()
    }

    fn length(&self) -> f64 {
        self.lines().iter().map(|l| l.length()).sum()
    }

    fn is_valid(&self) -> bool {
        self.points().len() >= 2
    }

    /// Return index of a polygon point exactly equal to point.
    fn find_point(&self, point: Point) -> Option<usize> {
        self.points().iter().position(|pt| *pt == point)
    }

    /// Return index of the closest point to point closer than scaled_epsilon.
    fn find_point_eps(&self, point: Point, scaled_epsilon: f64) -> Option<usize> {
        if scaled_epsilon == 0.0 {
            return self.find_point(point);
        }
        let mut dist2_min = f64::MAX;
        let eps2 = scaled_epsilon * scaled_epsilon;
        let mut idx_min = None;
        for (i, pt) in self.points().iter().enumerate() {
            let d2 = (*pt - point).to_vec2d().squared_norm();
            if d2 < dist2_min {
                idx_min = Some(i);
                dist2_min = d2;
            }
        }
        if dist2_min < eps2 {
            idx_min
        } else {
            None
        }
    }

    fn has_boundary_point(&self, point: Point) -> bool
    where
        Self: Sized,
    {
        let dist = (point.projection_onto(self) - point).to_vec2d().norm();
        dist < scaled_epsilon()
    }

    fn closest_point_index(&self, point: Point) -> Option<usize> {
        let points = self.points();
        if points.is_empty() {
            return None;
        }
        let mut idx = 0;
        let mut dist_min = (point - points[0]).to_vec2d().norm();
        for (i, p) in points.iter().enumerate().skip(1) {
            let d = (*p - point).to_vec2d().norm();
            if d < dist_min {
                dist_min = d;
                idx = i;
            }
        }
        Some(idx)
    }

    fn closest_point(&self, point: Point) -> Option<&Point> {
        self.closest_point_index(point).map(|i| &self.points()[i])
    }

    /// The distance of polygon to point is defined as the minimum distance of
    /// all points to that point. Upstream dereferences a null pointer for an
    /// empty set; here it is a debug assertion.
    fn distance_to(&self, point: Point) -> f64 {
        let cl = self
            .closest_point(point)
            .expect("MultiPoint::distance_to on empty point set");
        (*cl - point).to_vec2d().norm()
    }

    fn bounding_box(&self) -> BoundingBox {
        BoundingBox::from_points(self.points())
    }

    /// Return true if there are exact duplicates (successive points only).
    fn has_duplicate_points(&self) -> bool {
        self.points().windows(2).any(|w| w[0] == w[1])
    }

    /// Remove exact duplicates, return true if any duplicate has been removed.
    fn remove_duplicate_points(&mut self) -> bool {
        remove_duplicate_points_impl(self.points_mut())
    }

    fn clear(&mut self) {
        self.points_mut().clear();
    }

    fn append(&mut self, point: Point) {
        self.points_mut().push(point);
    }

    fn append_points(&mut self, src: &[Point]) {
        self.points_mut().extend_from_slice(src);
    }

    fn append_owned(&mut self, mut src: Points) {
        if self.points().is_empty() {
            *self.points_mut() = src;
        } else {
            self.points_mut().append(&mut src);
        }
    }

    fn intersection(&self, line: &Line) -> Option<Point> {
        for l in self.lines() {
            if let Some(p) = l.intersection(line) {
                return Some(p);
            }
        }
        None
    }

    fn first_intersection(&self, line: &Line) -> Option<Point> {
        let mut found: Option<Point> = None;
        let mut dmin = 0.0;
        for l in self.lines() {
            if let Some(ip) = l.intersection(line) {
                match found {
                    None => {
                        dmin = (line.a - ip).to_vec2d().norm();
                        found = Some(ip);
                    }
                    Some(_) => {
                        let d = (line.a - ip).to_vec2d().norm();
                        if d < dmin {
                            dmin = d;
                            found = Some(ip);
                        }
                    }
                }
            }
        }
        found
    }

    fn intersections(&self, line: &Line, intersections: &mut Points) -> bool {
        let intersections_size = intersections.len();
        for polygon_line in self.lines() {
            if let Some(p) = polygon_line.intersection(line) {
                intersections.push(p);
            }
        }
        intersections.len() > intersections_size
    }

    /// `symmetric_y(x_axis)`: mirror about the vertical line `x == x_axis`
    /// (the upstream parameter is misnamed).
    fn symmetric_y(&mut self, x_axis: CoordT) {
        for pt in self.points_mut() {
            pt.x = 2 * x_axis - pt.x;
        }
    }
}

/// Shared body of `MultiPoint::remove_duplicate_points` / `MultiPoint3::remove_duplicate_points`.
pub fn remove_duplicate_points_impl<T: PartialEq + Copy>(points: &mut Vec<T>) -> bool {
    let mut j = 0;
    for i in 1..points.len() {
        if points[j] == points[i] {
            // Just increase index i.
        } else {
            j += 1;
            if j < i {
                points[j] = points[i];
            }
        }
    }
    j += 1;
    if j < points.len() {
        points.truncate(j);
        true
    } else {
        false
    }
}

/// `MultiPoint::_douglas_peucker(points, tolerance)`.
pub fn douglas_peucker(pts: &[Point], tolerance: f64) -> Points {
    let mut result_pts = Points::new();
    let tolerance_sq = tolerance * tolerance;
    if !pts.is_empty() {
        let mut anchor_idx = 0usize;
        let mut floater_idx = pts.len() - 1;
        result_pts.reserve(pts.len());
        result_pts.push(pts[anchor_idx]);
        if anchor_idx != floater_idx {
            debug_assert!(pts.len() > 1);
            let mut dp_stack: Vec<usize> = Vec::with_capacity(pts.len());
            dp_stack.push(floater_idx);
            loop {
                let mut max_dist_sq = 0.0;
                let mut furthest_idx = anchor_idx;
                // find point furthest from line seg created by (anchor, floater) and note it
                for i in anchor_idx + 1..floater_idx {
                    let dist_sq = Line::distance_to_squared_pts(pts[i], pts[anchor_idx], pts[floater_idx]);
                    if dist_sq > max_dist_sq {
                        max_dist_sq = dist_sq;
                        furthest_idx = i;
                    }
                }
                // remove point if less than tolerance
                if max_dist_sq <= tolerance_sq {
                    result_pts.push(pts[floater_idx]);
                    anchor_idx = floater_idx;
                    debug_assert!(*dp_stack.last().unwrap() == floater_idx);
                    dp_stack.pop();
                    if dp_stack.is_empty() {
                        break;
                    }
                    floater_idx = *dp_stack.last().unwrap();
                } else {
                    floater_idx = furthest_idx;
                    dp_stack.push(floater_idx);
                }
            }
        }
        debug_assert!(result_pts[0] == pts[0]);
        debug_assert!(*result_pts.last().unwrap() == *pts.last().unwrap());
    }
    result_pts
}

/// `MultiPoint::visivalingam(pts, tolerance)`.
///
/// Note: upstream builds a `std::vector<vis_node*>` heap and calls
/// `std::make_heap` on the raw pointers, so the C++ ordering is by pointer
/// address rather than by the intended `vis_node::operator<`. That behaviour
/// is not reproducible; this port orders the heap by effective area, which
/// is the documented intent. The function is not called by the FDM pipeline.
pub fn visivalingam(pts: &[Point], tolerance: f64) -> Points {
    debug_assert!(pts.len() >= 2);
    let effective_area = |curr_pt_idx: usize, prev_pt_idx: usize, next_pt_idx: usize| -> f64 {
        let curr = pts[curr_pt_idx];
        let prev = pts[prev_pt_idx];
        let next = pts[next_pt_idx];
        let curr_to_next = (next - curr).to_vec2d();
        let prev_to_next = (prev - curr).to_vec2d();
        0.50 * cross2(curr_to_next, prev_to_next).abs()
    };
    #[derive(Clone, Copy)]
    struct VisNode {
        prev_idx: usize,
        next_idx: usize,
        area: f64,
    }
    let n = pts.len();
    let mut areas = vec![0.0f64; n];
    let mut node_list: Vec<Option<VisNode>> = vec![None; n];
    let mut heap: Vec<usize> = Vec::with_capacity(n);
    // Each node stores its neighbours' indices, so the loop needs `i` itself, not just
    // the element at `i`.
    #[allow(clippy::needless_range_loop)]
    for i in 1..n.saturating_sub(1) {
        let area = effective_area(i, i - 1, i + 1);
        node_list[i] = Some(VisNode {
            prev_idx: i - 1,
            next_idx: i + 1,
            area,
        });
        heap.push(i);
    }
    let mut min_area = -f64::MAX;
    while !heap.is_empty() {
        // Pop the node with the largest area (max-heap semantics of std::make_heap / pop_heap).
        let (pos, _) = heap
            .iter()
            .enumerate()
            .fold((0usize, -f64::MAX), |acc, (k, &idx)| {
                let a = node_list[idx].unwrap().area;
                if a > acc.1 {
                    (k, a)
                } else {
                    acc
                }
            });
        let curr_idx = heap.swap_remove(pos);
        let curr = node_list[curr_idx].unwrap();
        min_area = min_area.max(curr.area);
        if let Some(prev) = node_list[curr.prev_idx].as_mut() {
            prev.next_idx = curr.next_idx;
            let (p, pp, pn) = (curr.prev_idx, prev.prev_idx, prev.next_idx);
            prev.area = effective_area(p, pp, pn);
        }
        if let Some(next) = node_list[curr.next_idx].as_mut() {
            next.prev_idx = curr.prev_idx;
            let (q, qp, qn) = (curr.next_idx, next.prev_idx, next.next_idx);
            next.area = effective_area(q, qp, qn);
        }
        areas[curr_idx] = min_area;
        node_list[curr_idx] = None;
    }
    let use_point = |idx: usize| -> bool { idx == 0 || idx == areas.len() - 1 || areas[idx] > tolerance };
    let results: Points = (0..n).filter(|&i| use_point(i)).map(|i| pts[i]).collect();
    debug_assert!(results.len() >= 2);
    results
}

/// `MultiPoint::concave_hull_2d(pts, tolerance)`.
pub fn concave_hull_2d(pts: &[Point], tolerance: f64) -> Points {
    let mut hull = Points::new();
    let n = pts.len();
    if n >= 3 {
        let mut k = 0usize;
        hull.resize(n, Point::default());
        for pt in pts.iter().take(n) {
            while k >= 2
                && pt.ccw(hull[k - 2], hull[k - 1]) <= 0.0
                && -pt.ccw(hull[k - 2], hull[k - 1]) / (*pt - hull[k - 1]).norm() < tolerance
            {
                k -= 1;
            }
            hull[k] = *pt;
            k += 1;
        }
        hull.truncate(k);
        if hull.len() >= 2 && hull[0] == *hull.last().unwrap() {
            hull.pop();
        }
    }
    hull
}

/// Orca: squared distance between a point and a line segment, used by the IOI
/// wall ordering algorithm for Arachne. Uses `coord_t` squared norms as upstream.
fn squared_distance_to_line_segment(p: Point, v: Point, w: Point) -> f64 {
    let l2 = (v - w).squared_norm() as f64;
    if l2 == 0.0 {
        return (p - v).squared_norm() as f64;
    }
    let t = (((p - v).dot(w - v)) as f64 / l2).clamp(0.0, 1.0);
    // `Point{v.x() + t * (w.x() - v.x()), ...}` uses the rounding double constructor.
    let projection = Point::from_f64(
        v.x as f64 + t * (w.x - v.x) as f64,
        v.y as f64 + t * (w.y - v.y) as f64,
    );
    (p - projection).squared_norm() as f64
}

/// Orca: minimum distance between two polylines given as point sets.
pub fn minimum_distance_between_lines_defined_by_points(a: &[Point], b: &[Point]) -> f64 {
    let mut min_distance = f64::INFINITY;
    for i in 0..a.len().saturating_sub(1) {
        for pb in b {
            let distance = squared_distance_to_line_segment(*pb, a[i], a[i + 1]);
            min_distance = min_distance.min(distance.sqrt());
        }
    }
    for i in 0..b.len().saturating_sub(1) {
        for pa in a {
            let distance = squared_distance_to_line_segment(*pa, b[i], b[i + 1]);
            min_distance = min_distance.min(distance.sqrt());
        }
    }
    min_distance
}

/// `MultiPoint3`: a sequence of scaled integer 3D points (`Polyline3`).
pub trait MultiPoint3 {
    fn points(&self) -> &Points3;
    fn points_mut(&mut self) -> &mut Points3;
    fn lines(&self) -> Lines3;

    fn append(&mut self, point: Vec2crd3) {
        self.points_mut().push(point);
    }

    fn translate_xy(&mut self, x: f64, y: f64) {
        for p in self.points_mut() {
            p.x += x as CoordT;
            p.y += y as CoordT;
        }
    }

    fn translate(&mut self, v: Point) {
        self.translate_xy(v.x as f64, v.y as f64);
    }

    fn length(&self) -> f64 {
        self.lines().iter().map(Line3::length).sum()
    }

    fn is_valid(&self) -> bool {
        self.points().len() >= 2
    }

    fn bounding_box(&self) -> Result<BoundingBox3, SlicingError> {
        BoundingBox3::from_points(self.points())
    }

    fn remove_duplicate_points(&mut self) -> bool {
        remove_duplicate_points_impl(self.points_mut())
    }
}

/// Element type of `Points3`.
pub type Vec2crd3 = crate::point::Vec3crd;

/// `get_extents(const MultiPoint&)`.
pub fn get_extents_multipoint<M: MultiPoint + ?Sized>(mp: &M) -> BoundingBox {
    BoundingBox::from_points(mp.points())
}

/// `get_extents_rotated(const Points&, double angle)`.
pub fn get_extents_rotated(points: &[Point], angle: f64) -> BoundingBox {
    let mut bbox = BoundingBox::new();
    if let Some((first, rest)) = points.split_first() {
        let s = angle.sin();
        let c = angle.cos();
        let cur_x = first.x as f64;
        let cur_y = first.y as f64;
        bbox.min.x = (c * cur_x - s * cur_y).round() as CoordT;
        bbox.max.x = bbox.min.x;
        bbox.min.y = (c * cur_y + s * cur_x).round() as CoordT;
        bbox.max.y = bbox.min.y;
        for pt in rest {
            let cur_x = pt.x as f64;
            let cur_y = pt.y as f64;
            let x = (c * cur_x - s * cur_y).round() as CoordT;
            let y = (c * cur_y + s * cur_x).round() as CoordT;
            bbox.min.x = x.min(bbox.min.x);
            bbox.min.y = y.min(bbox.min.y);
            bbox.max.x = x.max(bbox.max.x);
            bbox.max.y = y.max(bbox.max.y);
        }
        bbox.defined = true;
    }
    bbox
}

/// `get_extents_rotated(const MultiPoint&, double angle)`.
pub fn get_extents_rotated_multipoint<M: MultiPoint + ?Sized>(mp: &M, angle: f64) -> BoundingBox {
    get_extents_rotated(mp.points(), angle)
}

/// `length(const Points&)`: open polyline length.
pub fn length(pts: &[Point]) -> f64 {
    let mut total = 0.0;
    for w in pts.windows(2) {
        total += (w[1] - w[0]).to_vec2d().norm();
    }
    total
}

/// `area(const Points&)`: twice the signed area with the shoelace variant used upstream
/// (`sum (x_i + x_j) * (y_i - y_j)`), NOT divided by two.
pub fn area(polygon: &[Point]) -> f64 {
    let mut area = 0.0;
    if polygon.is_empty() {
        return area;
    }
    let mut j = polygon.len() - 1;
    for i in 0..polygon.len() {
        area += (polygon[i].x + polygon[j].x) as f64 * (polygon[i].y - polygon[j].y) as f64;
        j = i;
    }
    area
}

/// Helper re-export so callers can compute `sqr` on distances without importing libslic3r.
#[inline]
pub fn squared(v: f64) -> f64 {
    sqr(v)
}

#[allow(dead_code)]
fn _vec2d_used(_: Vec2d) {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn douglas_peucker_keeps_end_points_and_corners() {
        let pts = vec![
            Point::new(0, 0),
            Point::new(10, 1),
            Point::new(20, 0),
            Point::new(30, 50),
            Point::new(40, 0),
        ];
        let out = douglas_peucker(&pts, 5.0);
        assert_eq!(
            out,
            vec![
                Point::new(0, 0),
                Point::new(20, 0),
                Point::new(30, 50),
                Point::new(40, 0)
            ]
        );
        let one = douglas_peucker(&pts[..1], 5.0);
        assert_eq!(one, vec![Point::new(0, 0)]);
        assert!(douglas_peucker(&[], 1.0).is_empty());
    }

    #[test]
    fn remove_duplicates() {
        let mut pts = vec![
            Point::new(0, 0),
            Point::new(0, 0),
            Point::new(1, 1),
            Point::new(1, 1),
            Point::new(2, 2),
        ];
        assert!(remove_duplicate_points_impl(&mut pts));
        assert_eq!(pts, vec![Point::new(0, 0), Point::new(1, 1), Point::new(2, 2)]);
        assert!(!remove_duplicate_points_impl(&mut pts));
    }

    #[test]
    fn extents_rotated_and_area() {
        let pts = vec![
            Point::new(0, 0),
            Point::new(100, 0),
            Point::new(100, 100),
            Point::new(0, 100),
        ];
        let bb = get_extents_rotated(&pts, std::f64::consts::FRAC_PI_2);
        assert_eq!(bb.min, Point::new(-100, 0));
        assert_eq!(bb.max, Point::new(0, 100));
        assert_eq!(area(&pts), 2.0 * 10000.0);
        assert_eq!(length(&pts), 300.0);
        let hull = concave_hull_2d(&pts, 0.0);
        assert_eq!(hull.len(), 4);
    }

    #[test]
    fn minimum_distance() {
        let a = vec![Point::new(0, 0), Point::new(10, 0)];
        let b = vec![Point::new(0, 5), Point::new(10, 5)];
        assert_eq!(minimum_distance_between_lines_defined_by_points(&a, &b), 5.0);
    }
}
