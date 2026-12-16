//! Port of libslic3r/Polygon.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! `Polygon` is upstream a `MultiPoint` subclass with an implied closing segment
//! from the last point back to the first. Here it is a plain struct implementing
//! the [`MultiPoint`] trait, overriding `last_point()`, `lines()`, `length()` and
//! `is_valid()` exactly where upstream overrides them.
//!
//! Deferred to `clipper_utils` (ClipperLib dependencies), with a note at each site:
//! `Polygon::simplify`, `polygons_simplify`, `Polygon::overlaps`, `overlaps(Polygons,
//! Polygons)`. The two ClipperLib primitives that the rest of this file needs --
//! `ClipperLib::Orientation` (which is `Area(poly) >= 0`) and
//! `ClipperLib::PointInPolygon` -- are ported here verbatim as private helpers so
//! that `is_counter_clockwise()` and `contains()` keep their exact semantics without
//! pulling in Clipper.
//!
//! The boost::polygon `polygon_traits` / `polygon_set_traits` glue is not ported.

use crate::bounding_box::BoundingBox;
use crate::libslic3r::{scaled_epsilon, CoordT, SlicingError, EPSILON, PI};
use crate::line::{Line, Lines};
use crate::multipoint::{douglas_peucker, get_extents_rotated, MultiPoint};
use crate::point::{cross2, has_duplicate_points, Point, Points, Transform3d, Vec2d, Vec3d, VecOfPoints};
use crate::polyline::{Polyline, Polylines};

/// `Slic3r::Polygon`.
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash)]
pub struct Polygon {
    pub points: Points,
}

pub type Polygons = Vec<Polygon>;

impl Polygon {
    #[inline]
    pub fn new() -> Self {
        Polygon {
            points: Points::new(),
        }
    }

    #[inline]
    pub fn from_points(points: Points) -> Self {
        Polygon { points }
    }

    /// `Polygon::new_scale(const std::vector<Vec2d>&)`.
    pub fn new_scale(points: &[Vec2d]) -> Self {
        Polygon {
            points: points.iter().map(|pt| Point::new_scale(pt.x, pt.y)).collect(),
        }
    }

    /// `Polygon::split_at_vertex(const Point&)`.
    pub fn split_at_vertex(&self, point: Point) -> Result<Polyline, SlicingError> {
        // find index of point
        for (i, pt) in self.points.iter().enumerate() {
            if *pt == point {
                return Ok(self.split_at_index(i));
            }
        }
        Err(SlicingError::InvalidArgument("Point not found".into()))
    }

    /// `Polygon::split_at_index(int index)`: split a closed polygon into an open
    /// polyline, with the split point duplicated at both ends.
    pub fn split_at_index(&self, index: usize) -> Polyline {
        let mut polyline = Polyline::new();
        polyline.points.reserve(self.points.len() + 1);
        polyline.points.extend_from_slice(&self.points[index..]);
        polyline.points.extend_from_slice(&self.points[..index + 1]);
        polyline
    }

    /// `Polygon::split_at_first_point()`.
    #[inline]
    pub fn split_at_first_point(&self) -> Polyline {
        self.split_at_index(0)
    }

    /// `Polygon::equally_spaced_points(double distance)`.
    #[inline]
    pub fn equally_spaced_points(&self, distance: f64) -> Points {
        self.split_at_first_point().equally_spaced_points(distance)
    }

    /// `Polygon::area(const Points &points)`: the signed shoelace area.
    pub fn area_of(points: &[Point]) -> f64 {
        let mut a = 0.0;
        if points.len() >= 3 {
            let mut p1 = points.last().unwrap().to_vec2d();
            for p in points {
                let p2 = p.to_vec2d();
                a += cross2(p1, p2);
                p1 = p2;
            }
        }
        0.5 * a
    }

    /// `Polygon::area()`.
    #[inline]
    pub fn area(&self) -> f64 {
        Polygon::area_of(&self.points)
    }

    /// `Polygon::is_counter_clockwise()` == `ClipperLib::Orientation(points)`.
    #[inline]
    pub fn is_counter_clockwise(&self) -> bool {
        clipper_area(&self.points) >= 0.0
    }

    #[inline]
    pub fn is_clockwise(&self) -> bool {
        !self.is_counter_clockwise()
    }

    pub fn make_counter_clockwise(&mut self) -> bool {
        if !self.is_counter_clockwise() {
            self.reverse();
            true
        } else {
            false
        }
    }

    pub fn make_clockwise(&mut self) -> bool {
        if self.is_counter_clockwise() {
            self.reverse();
            true
        } else {
            false
        }
    }

    /// `Polygon::douglas_peucker(double tolerance)`: run on the closed contour by
    /// repeating the first point at the end.
    pub fn douglas_peucker(&mut self, tolerance: f64) {
        self.points.push(self.points[0]);
        let mut p = douglas_peucker(&self.points, tolerance);
        p.pop();
        self.points = p;
    }

    /// `Polygon::contains(const Point&)`: unoriented point-in-polygon, boundary included.
    #[inline]
    pub fn contains(&self, point: Point) -> bool {
        contains(self, point, true)
    }

    /// `Polygon::on_boundary(const Point&, double eps)`: approximate boundary test.
    pub fn on_boundary(&self, point: Point, eps: f64) -> bool {
        (self.point_projection(point) - point).to_vec2d().squared_norm() < eps * eps
    }

    /// `Polygon::triangulate_convex(Polygons*)`. Only valid for convex polygons.
    pub fn triangulate_convex(&self, polygons: &mut Polygons) {
        for i in 2..self.points.len() {
            let p = Polygon::from_points(vec![self.points[0], self.points[i - 1], self.points[i]]);
            // this should be replaced with a more efficient call to a merge_collinear_segments() method
            if p.area() > 0.0 {
                polygons.push(p);
            }
        }
    }

    /// `Polygon::centroid()`: centre of mass (<https://en.wikipedia.org/wiki/Centroid>).
    pub fn centroid(&self) -> Point {
        let mut area_sum = 0.0;
        let mut c = Vec2d::new(0.0, 0.0);
        if self.points.len() >= 3 {
            let mut p1 = self.points.last().unwrap().to_vec2d();
            for p in &self.points {
                let p2 = p.to_vec2d();
                let a = cross2(p1, p2);
                area_sum += a;
                c += (p1 + p2) * a;
                p1 = p2;
            }
        }
        // `Point(Vec2d)` rounds.
        Point::from_vec2d(c / (3.0 * area_sum))
    }

    /// `Polygon::intersection(const Line&, Point*)`.
    ///
    /// Note the upstream quirk: the closing segment is tested as
    /// `Line(points.front(), points.back())`, i.e. reversed relative to `lines()`.
    pub fn intersection(&self, line: &Line) -> Option<Point> {
        if self.points.len() < 2 {
            return None;
        }
        if let Some(p) = Line::new(self.points[0], *self.points.last().unwrap()).intersection(line) {
            return Some(p);
        }
        for i in 1..self.points.len() {
            if let Some(p) = Line::new(self.points[i - 1], self.points[i]).intersection(line) {
                return Some(p);
            }
        }
        None
    }

    /// `Polygon::first_intersection(const Line&, Point*)`.
    pub fn first_intersection(&self, line: &Line) -> Option<Point> {
        if self.points.len() < 2 {
            return None;
        }
        let mut found: Option<Point> = None;
        let mut dmin = 0.0;
        let mut l = Line::new(*self.points.last().unwrap(), self.points[0]);
        for i in 0..self.points.len() {
            l.b = self.points[i];
            if let Some(ip) = l.intersection(line) {
                if found.is_none() {
                    dmin = (line.a - ip).to_vec2d().squared_norm();
                    found = Some(ip);
                } else {
                    let d = (line.a - ip).to_vec2d().squared_norm();
                    if d < dmin {
                        dmin = d;
                        found = Some(ip);
                    }
                }
            }
            l.a = l.b;
        }
        found
    }

    /// `Polygon::intersections(const Line&, Points*)`.
    pub fn intersections(&self, line: &Line, intersections: &mut Points) -> bool {
        if self.points.len() < 2 {
            return false;
        }
        let intersections_size = intersections.len();
        let mut l = Line::new(*self.points.last().unwrap(), self.points[0]);
        for i in 0..self.points.len() {
            l.b = self.points[i];
            if let Some(p) = l.intersection(line) {
                intersections.push(p);
            }
            l.a = l.b;
        }
        intersections.len() > intersections_size
    }

    /// `Polygon::convex_points(double angle_threshold)`: considering a CCW
    /// orientation, all convex points with a vertex angle above the threshold.
    pub fn convex_points(&self, angle_threshold: f64) -> Points {
        filter_convex_concave_points_by_angle_threshold(&self.points, angle_threshold, |v1, v2| {
            cross2(v1, v2) > 0.0
        })
    }

    /// `Polygon::concave_points(double angle_threshold)`.
    pub fn concave_points(&self, angle_threshold: f64) -> Points {
        filter_convex_concave_points_by_angle_threshold(&self.points, angle_threshold, |v1, v2| {
            cross2(v1, v2) < 0.0
        })
    }

    /// `Polygon::point_projection(const Point&)`: projection of a point onto the polygon.
    pub fn point_projection(&self, point: Point) -> Point {
        let mut proj = point;
        let mut dmin = f64::MAX;
        if !self.points.is_empty() {
            for i in 0..self.points.len() {
                let pt0 = self.points[i];
                let pt1 = self.points[if i + 1 == self.points.len() { 0 } else { i + 1 }];
                let mut d = (point - pt0).to_vec2d().norm();
                if d < dmin {
                    dmin = d;
                    proj = pt0;
                }
                d = (point - pt1).to_vec2d().norm();
                if d < dmin {
                    dmin = d;
                    proj = pt1;
                }
                let v1 = Vec2d::new((pt1.x - pt0.x) as f64, (pt1.y - pt0.y) as f64);
                let div = v1.squared_norm();
                if div > 0.0 {
                    let v2 = Vec2d::new((point.x - pt0.x) as f64, (point.y - pt0.y) as f64);
                    let t = v1.dot(v2) / div;
                    if t > 0.0 && t < 1.0 {
                        // `coord_t(floor(x + 0.5))`
                        let foot = Point::new(
                            (pt0.x as f64 + t * v1.x + 0.5).floor() as CoordT,
                            (pt0.y as f64 + t * v1.y + 0.5).floor() as CoordT,
                        );
                        d = (point - foot).to_vec2d().norm();
                        if d < dmin {
                            dmin = d;
                            proj = foot;
                        }
                    }
                }
            }
        }
        proj
    }

    /// `Polygon::parameter_by_length()`: parametrise the polygon by its length.
    pub fn parameter_by_length(&self) -> Vec<f32> {
        let mut lengths = vec![0.0f32; self.points.len() + 1];
        for i in 1..self.points.len() {
            lengths[i] = lengths[i - 1] + (self.points[i] - self.points[i - 1]).to_vec2d().norm() as f32;
        }
        let n = lengths.len();
        lengths[n - 1] =
            lengths[n - 2] + (self.points[0] - *self.points.last().unwrap()).to_vec2d().norm() as f32;
        lengths
    }

    /// `Polygon::densify(float min_length, std::vector<float>* lengths)`.
    pub fn densify(&mut self, min_length: f32, lengths_in: Option<&mut Vec<f32>>) {
        let mut lengths_local;
        let lengths: &mut Vec<f32> = match lengths_in {
            Some(l) => l,
            None => {
                // Length parametrization has not been provided. Calculate our own.
                lengths_local = self.parameter_by_length();
                &mut lengths_local
            }
        };
        debug_assert_eq!(self.points.len(), lengths.len() - 1);

        let mut j = 1usize;
        while j <= self.points.len() {
            let last = j == self.points.len();
            let i = if last { 0 } else { j };

            if lengths[j] - lengths[j - 1] > min_length {
                let diff = self.points[i] - self.points[j - 1];
                let diff_len = lengths[j] - lengths[j - 1];
                let r = min_length / diff_len;
                // `Point(r * diff[0], r * diff[1])` rounds.
                let new_pt =
                    self.points[j - 1] + Point::from_f64(r as f64 * diff.x as f64, r as f64 * diff.y as f64);
                self.points.insert(j, new_pt);
                lengths.insert(j, lengths[j - 1] + min_length);
            }
            j += 1;
        }
        debug_assert_eq!(self.points.len(), lengths.len() - 1);
    }

    /// `Polygon::transform(const Transform3d&)`: the polygon is lifted to `z == 0`,
    /// transformed, and the result truncated back to `coord_t`.
    pub fn transform(&self, trafo: &Transform3d) -> Polygon {
        let mut dst = Polygon::new();
        dst.points.reserve(self.points.len());
        for p in &self.points {
            let v = trafo.apply(Vec3d::new(p.x as f64, p.y as f64, 0.0));
            // `dstpoly.points[i] = { dst(0,i), dst(1,i) }` -> `Point(double, double)` rounds.
            dst.points.push(Point::from_f64(v.x, v.y));
        }
        dst
    }
}

impl MultiPoint for Polygon {
    #[inline]
    fn points(&self) -> &Points {
        &self.points
    }
    #[inline]
    fn points_mut(&mut self) -> &mut Points {
        &mut self.points
    }
    /// last point == first point for polygons
    #[inline]
    fn last_point(&self) -> &Point {
        &self.points[0]
    }
    #[inline]
    fn lines(&self) -> Lines {
        to_lines(self)
    }
    /// `Polygon::length()`: the closed contour length.
    fn length(&self) -> f64 {
        let mut l = 0.0;
        if self.points.len() > 1 {
            l = (*self.points.last().unwrap() - self.points[0]).to_vec2d().norm();
            for i in 1..self.points.len() {
                l += (self.points[i] - self.points[i - 1]).to_vec2d().norm();
            }
        }
        l
    }
    #[inline]
    fn is_valid(&self) -> bool {
        self.points.len() >= 3
    }
}

impl std::ops::Index<usize> for Polygon {
    type Output = Point;
    #[inline]
    fn index(&self, idx: usize) -> &Point {
        &self.points[idx]
    }
}

impl std::ops::IndexMut<usize> for Polygon {
    #[inline]
    fn index_mut(&mut self, idx: usize) -> &mut Point {
        &mut self.points[idx]
    }
}

impl From<Points> for Polygon {
    #[inline]
    fn from(points: Points) -> Self {
        Polygon { points }
    }
}

// ---------------------------------------------------------------------------
// ClipperLib primitives reproduced so that Polygon needs no Clipper
// ---------------------------------------------------------------------------

/// `ClipperLib::Area(const Path&)`.
fn clipper_area(poly: &[Point]) -> f64 {
    let size = poly.len();
    if size < 3 {
        return 0.0;
    }
    let mut a = 0.0;
    let mut j = size - 1;
    for i in 0..size {
        a += (poly[j].x as f64 + poly[i].x as f64) * (poly[j].y as f64 - poly[i].y as f64);
        j = i;
    }
    -a * 0.5
}

/// `ClipperLib::PointInPolygon(const IntPoint&, const Path&)`:
/// 0 if outside, +1 if inside, -1 if on the polygon boundary.
///
/// See "The Point in Polygon Problem for Arbitrary Polygons" by Hormann and Agathos.
/// `CrossProductType` is `double` for a 64 bit `cInt`, as it is here.
fn point_in_polygon(pt: Point, path: &[Point]) -> i32 {
    let mut result = 0;
    let cnt = path.len();
    if cnt < 3 {
        return 0;
    }
    let mut ip = path[0];
    for i in 1..=cnt {
        let ip_next = if i == cnt { path[0] } else { path[i] };
        if ip_next.y == pt.y
            && ((ip_next.x == pt.x) || (ip.y == pt.y && ((ip_next.x > pt.x) == (ip.x < pt.x))))
        {
            return -1;
        }
        if (ip.y < pt.y) != (ip_next.y < pt.y) {
            if ip.x >= pt.x {
                if ip_next.x > pt.x {
                    result = 1 - result;
                } else {
                    let d = (ip.x - pt.x) as f64 * (ip_next.y - pt.y) as f64
                        - (ip_next.x - pt.x) as f64 * (ip.y - pt.y) as f64;
                    if d == 0.0 {
                        return -1;
                    }
                    if (d > 0.0) == (ip_next.y > ip.y) {
                        result = 1 - result;
                    }
                }
            } else if ip_next.x > pt.x {
                let d = (ip.x - pt.x) as f64 * (ip_next.y - pt.y) as f64
                    - (ip_next.x - pt.x) as f64 * (ip.y - pt.y) as f64;
                if d == 0.0 {
                    return -1;
                }
                if (d > 0.0) == (ip_next.y > ip.y) {
                    result = 1 - result;
                }
            }
        }
        ip = ip_next;
    }
    result
}

// ---------------------------------------------------------------------------
// Free functions
// ---------------------------------------------------------------------------

/// `contains(const Polygon&, const Point&, bool border_result)`.
pub fn contains(polygon: &Polygon, p: Point, border_result: bool) -> bool {
    let poly_count_inside = point_in_polygon(p, &polygon.points);
    if poly_count_inside == -1 {
        border_result
    } else {
        (poly_count_inside % 2) == 1
    }
}

/// `contains(const Polygons&, const Point&, bool border_result)`.
pub fn contains_polygons(polygons: &[Polygon], p: Point, border_result: bool) -> bool {
    let mut poly_count_inside = 0;
    for poly in polygons {
        let is_inside_this_poly = point_in_polygon(p, &poly.points);
        if is_inside_this_poly == -1 {
            return border_result;
        }
        poly_count_inside += is_inside_this_poly;
    }
    (poly_count_inside % 2) == 1
}

/// Filter points from `poly` with the help of a filter function receiving
/// `v1 = this_point - previous_point` and `v2 = next_point - this_point`.
fn filter_points_by_vectors<F: Fn(Vec2d, Vec2d) -> bool>(poly: &[Point], filter: F) -> Points {
    // Last point is the first point visited.
    let mut p1 = *poly.last().unwrap();
    // Previous vector to p1.
    let mut v1 = (p1 - poly[poly.len() - 2]).to_vec2d();

    let mut out = Points::new();
    for &p2 in poly {
        // p2 is next point to the currently visited point p1.
        let v2 = (p2 - p1).to_vec2d();
        if filter(v1, v2) {
            out.push(p1);
        }
        v1 = v2;
        p1 = p2;
    }
    out
}

fn filter_convex_concave_points_by_angle_threshold<F: Fn(Vec2d, Vec2d) -> bool>(
    poly: &[Point],
    angle_threshold: f64,
    convex_concave_filter: F,
) -> Points {
    debug_assert!(angle_threshold >= 0.0);
    if poly.len() < 2 {
        return Points::new();
    }
    if angle_threshold > EPSILON {
        let cos_angle = angle_threshold.cos();
        filter_points_by_vectors(poly, |v1, v2| {
            convex_concave_filter(v1, v2) && v1.normalized().dot(v2.normalized()) < cos_angle
        })
    } else {
        filter_points_by_vectors(poly, convex_concave_filter)
    }
}

/// `get_extents(const Polygon&)`.
#[inline]
pub fn get_extents(poly: &Polygon) -> BoundingBox {
    poly.bounding_box()
}

/// `get_extents(const Polygons&)`.
pub fn get_extents_polygons(polygons: &[Polygon]) -> BoundingBox {
    let mut bb = BoundingBox::new();
    if !polygons.is_empty() {
        bb = get_extents(&polygons[0]);
        for p in &polygons[1..] {
            let other = get_extents(p);
            bb.merge_bbox(&other);
        }
    }
    bb
}

/// `get_extents_rotated(const Polygon&, double angle)`.
#[inline]
pub fn get_extents_rotated_polygon(poly: &Polygon, angle: f64) -> BoundingBox {
    get_extents_rotated(&poly.points, angle)
}

/// `get_extents_rotated(const Polygons&, double angle)`.
pub fn get_extents_rotated_polygons(polygons: &[Polygon], angle: f64) -> BoundingBox {
    let mut bb = BoundingBox::new();
    if !polygons.is_empty() {
        bb = get_extents_rotated(&polygons[0].points, angle);
        for p in &polygons[1..] {
            let other = get_extents_rotated(&p.points, angle);
            bb.merge_bbox(&other);
        }
    }
    bb
}

/// `get_extents_vector(const Polygons&)`.
pub fn get_extents_vector(polygons: &[Polygon]) -> Vec<BoundingBox> {
    polygons.iter().map(get_extents).collect()
}

/// `polygon_is_convex(const Points&)`. The polygon must be valid (at least three
/// points), with collinear and duplicate points removed.
pub fn polygon_is_convex(poly: &[Point]) -> bool {
    if poly.len() < 3 {
        return false;
    }
    let mut p0 = poly[poly.len() - 2];
    let mut p1 = poly[poly.len() - 1];
    for &p2 in poly {
        let det = cross2((p1 - p0).as_vec2crd(), (p2 - p1).as_vec2crd());
        if det < 0 {
            return false;
        }
        p0 = p1;
        p1 = p2;
    }
    true
}

/// `polygon_is_convex(const Polygon&)`.
#[inline]
pub fn polygon_is_convex_poly(poly: &Polygon) -> bool {
    polygon_is_convex(&poly.points)
}

/// `count_points(const Polygons&)`.
#[inline]
pub fn count_points(polys: &[Polygon]) -> usize {
    polys.iter().map(|p| p.points.len()).sum()
}

/// `has_duplicate_points(const Polygon&)`: sorted global duplicate test.
#[inline]
pub fn polygon_has_duplicate_points(poly: &Polygon) -> bool {
    has_duplicate_points(&poly.points)
}

/// `has_duplicate_points(const Polygons&)`: checked globally, across contours.
pub fn polygons_have_duplicate_points(polys: &[Polygon]) -> bool {
    let mut allpts = Points::with_capacity(count_points(polys));
    for poly in polys {
        allpts.extend_from_slice(&poly.points);
    }
    has_duplicate_points(&allpts)
}

/// `remove_same_neighbor(Polygon&)`: returns true when something was erased.
pub fn remove_same_neighbor(polygon: &mut Polygon) -> bool {
    let points = &mut polygon.points;
    if points.is_empty() {
        return false;
    }
    // std::unique
    let mut last = 1usize;
    for i in 1..points.len() {
        if points[i] != points[last - 1] {
            points[last] = points[i];
            last += 1;
        }
    }
    // remove first and last neighbor duplication
    if points[last - 1] == points[0] {
        last -= 1;
    }
    // no duplicits
    if last == points.len() {
        return false;
    }
    points.truncate(last);
    true
}

/// `remove_same_neighbor(Polygons&)`. Also drops polygons with fewer than 3 points.
pub fn remove_same_neighbor_polygons(polygons: &mut Polygons) -> bool {
    if polygons.is_empty() {
        return false;
    }
    let mut exist = false;
    for polygon in polygons.iter_mut() {
        exist |= remove_same_neighbor(polygon);
    }
    // remove empty polygons
    polygons.retain(|p| p.points.len() > 2);
    exist
}

/// `is_stick(p1, p2, p3)`.
fn is_stick(p1: Point, p2: Point, p3: Point) -> bool {
    let v1 = p2 - p1;
    let v2 = p3 - p2;
    let dir = v1.x * v2.x + v1.y * v2.y;
    if dir > 0 {
        // p3 does not turn back to p1. Do not remove p2.
        return false;
    }
    let l2_1 = (v1.x as f64) * (v1.x as f64) + (v1.y as f64) * (v1.y as f64);
    let l2_2 = (v2.x as f64) * (v2.x as f64) + (v2.y as f64) * (v2.y as f64);
    if dir == 0 {
        // p1, p2, p3 may make a perpendicular corner, or there is a zero edge length.
        // Remove p2 if it is coincident with p1 or p2.
        return l2_1 == 0.0 || l2_2 == 0.0;
    }
    // p3 turns back to p1 after p2. Are p1, p2, p3 collinear?
    // Calculate distance from p3 to a segment (p1, p2) or from p1 to a segment (p2, p3),
    // whichever segment is longer.
    let cross = (v1.x as f64) * (v2.y as f64) - (v2.x as f64) * (v1.y as f64);
    let dist2 = cross * cross / l2_1.max(l2_2);
    dist2 < EPSILON * EPSILON
}

/// `remove_sticks(Polygon&)`: remove tentacles with zero area.
pub fn remove_sticks(poly: &mut Polygon) -> bool {
    let mut modified = false;
    let mut j = 1usize;
    let mut i = 1usize;
    while i + 1 < poly.points.len() {
        if !is_stick(poly.points[j - 1], poly.points[i], poly.points[i + 1]) {
            // Keep the point.
            if j < i {
                poly.points[j] = poly.points[i];
            }
            j += 1;
        }
        i += 1;
    }
    j += 1;
    if j < poly.points.len() {
        poly.points[j - 1] = *poly.points.last().unwrap();
        poly.points.truncate(j);
        modified = true;
    }
    while poly.points.len() >= 3
        && is_stick(
            poly.points[poly.points.len() - 2],
            *poly.points.last().unwrap(),
            poly.points[0],
        )
    {
        poly.points.pop();
        modified = true;
    }
    while poly.points.len() >= 3 && is_stick(*poly.points.last().unwrap(), poly.points[0], poly.points[1]) {
        poly.points.remove(0);
    }
    modified
}

/// `remove_sticks(Polygons&)`. Also drops polygons with fewer than 3 points.
pub fn remove_sticks_polygons(polys: &mut Polygons) -> bool {
    let mut modified = false;
    for p in polys.iter_mut() {
        modified |= remove_sticks(p);
    }
    polys.retain(|p| p.points.len() >= 3);
    modified
}

/// `remove_degenerate(Polygons&)`: drop polygons with fewer than 3 edges.
pub fn remove_degenerate(polys: &mut Polygons) -> bool {
    let before = polys.len();
    polys.retain(|p| p.points.len() >= 3);
    polys.len() != before
}

/// `remove_small(Polygons&, double min_area)`.
pub fn remove_small(polys: &mut Polygons, min_area: f64) -> bool {
    let before = polys.len();
    polys.retain(|p| p.area().abs() >= min_area);
    polys.len() != before
}

/// `remove_collinear(Polygon&)`.
pub fn remove_collinear(poly: &mut Polygon) {
    if poly.points.len() > 2 {
        // copy points and append both 1 and last point in place to cover the boundaries
        let mut pp = Points::with_capacity(poly.points.len() + 2);
        pp.push(*poly.points.last().unwrap());
        pp.extend_from_slice(&poly.points);
        pp.push(poly.points[0]);
        // delete old points vector. Will be re-filled in the loop
        poly.points.clear();

        let mut i = 0usize;
        let mut k;
        while i < pp.len() - 2 {
            k = i + 1;
            let p1 = pp[i];
            while k < pp.len() - 1 {
                let p2 = pp[k];
                let p3 = pp[k + 1];
                let l = Line::new(p1, p3);
                if l.distance_to(p2) < scaled_epsilon() {
                    k += 1;
                } else {
                    if i > 0 {
                        // implicitly removes the first point we appended above
                        poly.points.push(p1);
                    }
                    i = k;
                    break;
                }
            }
            if k > pp.len() - 2 {
                // all remaining points are collinear and can be skipped
                break;
            }
        }
        poly.points.push(pp[i]);
    }
}

/// `remove_collinear(Polygons&)`.
pub fn remove_collinear_polygons(polys: &mut Polygons) {
    for poly in polys.iter_mut() {
        remove_collinear(poly);
    }
}

/// `polygons_append(Polygons &dst, const Polygons &src)`.
#[inline]
pub fn polygons_append(dst: &mut Polygons, src: &[Polygon]) {
    dst.extend_from_slice(src);
}

/// `polygons_rotate(Polygons&, double angle)`.
pub fn polygons_rotate(polys: &mut Polygons, angle: f64) {
    let cos_angle = angle.cos();
    let sin_angle = angle.sin();
    for p in polys.iter_mut() {
        p.rotate_cs(cos_angle, sin_angle);
    }
}

/// `polygons_reverse(Polygons&)`.
pub fn polygons_reverse(polys: &mut Polygons) {
    for p in polys.iter_mut() {
        p.reverse();
    }
}

/// `to_points(const Polygon&)`.
#[inline]
pub fn to_points(poly: &Polygon) -> Points {
    poly.points.clone()
}

/// `to_points(const Polygons&)`.
pub fn to_points_polygons(polys: &[Polygon]) -> Points {
    let mut points = Points::with_capacity(count_points(polys));
    for poly in polys {
        points.extend_from_slice(&poly.points);
    }
    points
}

/// `to_lines(const Polygon&)`: the closed contour, including the closing segment.
pub fn to_lines(poly: &Polygon) -> Lines {
    let mut lines = Lines::with_capacity(poly.points.len());
    if poly.points.len() > 2 {
        for w in poly.points.windows(2) {
            lines.push(Line::new(w[0], w[1]));
        }
        lines.push(Line::new(*poly.points.last().unwrap(), poly.points[0]));
    }
    lines
}

/// `to_lines(const Polygons&)`.
pub fn to_lines_polygons(polys: &[Polygon]) -> Lines {
    let mut lines = Lines::with_capacity(count_points(polys));
    for poly in polys {
        for w in poly.points.windows(2) {
            lines.push(Line::new(w[0], w[1]));
        }
        lines.push(Line::new(*poly.points.last().unwrap(), poly.points[0]));
    }
    lines
}

/// `to_polyline(const Polygon&)`: the contour with the first point repeated at the end.
pub fn to_polyline(polygon: &Polygon) -> Polyline {
    let mut out = Polyline::new();
    out.points.reserve(polygon.points.len() + 1);
    out.points.extend_from_slice(&polygon.points);
    out.points.push(polygon.points[0]);
    out
}

/// `to_polylines(const Polygons&)`.
pub fn to_polylines(polygons: &[Polygon]) -> Polylines {
    polygons.iter().map(to_polyline).collect()
}

/// `to_polygons(const Polylines&)`: close each polyline into a polygon.
pub fn to_polygons_from_polylines(polylines: &[Polyline]) -> Polygons {
    polylines
        .iter()
        .filter(|pl| !pl.points.is_empty())
        .map(|pl| Polygon::from_points(pl.points.clone()))
        .collect()
}

/// `to_polygons(const VecOfPoints&)`.
pub fn to_polygons_from_paths(paths: &VecOfPoints) -> Polygons {
    paths.iter().map(|p| Polygon::from_points(p.clone())).collect()
}

/// `total_length(const Polygons&)`.
pub fn total_length(polygons: &[Polygon]) -> f64 {
    polygons.iter().map(|p| p.length()).sum()
}

/// `area(const Polygons&)`.
pub fn area_polygons(polys: &[Polygon]) -> f64 {
    polys.iter().map(|p| p.area()).sum()
}

/// `polygons_match(const Polygon&, const Polygon&)`: do the polygons match up to a
/// rotation of the contour?
pub fn polygons_match(l: &Polygon, r: &Polygon) -> bool {
    if l.points.len() != r.points.len() {
        return false;
    }
    if r.points.is_empty() {
        return true;
    }
    let Some(start) = l.points.iter().position(|p| *p == r.points[0]) else {
        return false;
    };
    let n = l.points.len();
    for k in 0..n {
        if l.points[(start + k) % n] != r.points[k] {
            return false;
        }
    }
    true
}

/// `make_circle(double radius, double error)`.
pub fn make_circle(radius: f64, error: f64) -> Polygon {
    let angle = 2.0 * (1.0 - error / radius).acos();
    let num_segments = (2.0 * PI / angle).ceil() as usize;
    make_circle_num_segments(radius, num_segments)
}

/// `make_circle_num_segments(double radius, size_t num_segments)`.
pub fn make_circle_num_segments(radius: f64, num_segments: usize) -> Polygon {
    let mut out = Polygon::new();
    out.points.reserve(num_segments);
    let angle_inc = 2.0 * PI / num_segments as f64;
    for i in 0..num_segments {
        let angle = angle_inc * i as f64;
        // `coord_t(cos(angle) * radius)` truncates.
        out.points.push(Point::new(
            (angle.cos() * radius) as CoordT,
            (angle.sin() * radius) as CoordT,
        ));
    }
    out
}

/// `PolygonPoint`: a point lying on a polygon, with the index of the polygon line
/// it lies on (line `i` goes from `polygon[i]` to `polygon[i + 1]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PolygonPoint {
    pub index: usize,
    pub point: Point,
}

pub type PolygonPoints = Vec<PolygonPoint>;

#[cfg(test)]
mod tests {
    use super::*;

    fn square() -> Polygon {
        // test_polygon.cpp: the CCW square used by most cases.
        Polygon::from_points(vec![
            Point::new(100, 100),
            Point::new(200, 100),
            Point::new(200, 200),
            Point::new(100, 200),
        ])
    }

    #[test]
    fn area_and_orientation() {
        // test_polygon.cpp: "Polygon::area", "Polygon::is_counter_clockwise"
        let p = square();
        assert_eq!(p.area(), 100.0 * 100.0);
        assert!(p.is_counter_clockwise());
        let mut q = p.clone();
        q.reverse();
        assert!(q.is_clockwise());
        assert_eq!(q.area(), -100.0 * 100.0);
        assert!(q.make_counter_clockwise());
        assert!(!q.make_counter_clockwise());
        assert_eq!(q.points, p.points);
    }

    #[test]
    fn length_and_lines() {
        let p = square();
        assert_eq!(p.length(), 400.0);
        let lines = p.lines();
        assert_eq!(lines.len(), 4);
        assert_eq!(lines[3], Line::new(Point::new(100, 200), Point::new(100, 100)));
        assert_eq!(*p.last_point(), Point::new(100, 100));
    }

    #[test]
    fn contains_point() {
        // test_polygon.cpp: "Polygon::contains"
        let p = square();
        assert!(p.contains(Point::new(150, 150)));
        assert!(!p.contains(Point::new(50, 150)));
        // On the boundary: border_result decides.
        assert!(contains(&p, Point::new(100, 150), true));
        assert!(!contains(&p, Point::new(100, 150), false));
        assert!(!contains_polygons(
            std::slice::from_ref(&p),
            Point::new(0, 0),
            true
        ));
        assert!(contains_polygons(&[p], Point::new(150, 150), true));
    }

    #[test]
    fn split_at() {
        // test_polygon.cpp: "Polygon::split_at_index", "Polygon::split_at_vertex"
        let p = square();
        let pl = p.split_at_index(2);
        assert_eq!(pl.points.len(), 5);
        assert_eq!(pl.points[0], Point::new(200, 200));
        assert_eq!(*pl.points.last().unwrap(), Point::new(200, 200));
        let pl0 = p.split_at_first_point();
        assert_eq!(pl0.points[0], Point::new(100, 100));
        assert_eq!(*pl0.points.last().unwrap(), Point::new(100, 100));
        assert!(p.split_at_vertex(Point::new(200, 100)).is_ok());
        assert!(p.split_at_vertex(Point::new(0, 0)).is_err());
    }

    #[test]
    fn centroid_of_square() {
        assert_eq!(square().centroid(), Point::new(150, 150));
    }

    #[test]
    fn convex_and_concave_points() {
        // A CCW L-shape: exactly one concave vertex.
        let p = Polygon::from_points(vec![
            Point::new(0, 0),
            Point::new(200, 0),
            Point::new(200, 100),
            Point::new(100, 100),
            Point::new(100, 200),
            Point::new(0, 200),
        ]);
        assert_eq!(p.concave_points(0.0), vec![Point::new(100, 100)]);
        assert_eq!(p.convex_points(0.0).len(), 5);
        assert!(!polygon_is_convex(&p.points));
        assert!(polygon_is_convex(&square().points));
    }

    #[test]
    fn intersections_with_line() {
        let p = square();
        let line = Line::new(Point::new(0, 150), Point::new(300, 150));
        assert!(p.intersection(&line).is_some());
        assert!(p.first_intersection(&line).is_some());
        let mut pts = Points::new();
        assert!(p.intersections(&line, &mut pts));
        assert_eq!(pts.len(), 2);
    }

    #[test]
    fn point_projection_and_boundary() {
        let p = square();
        assert_eq!(p.point_projection(Point::new(50, 150)), Point::new(100, 150));
        assert!(p.on_boundary(Point::new(100, 150), 1.0));
        assert!(!p.on_boundary(Point::new(150, 150), 1.0));
    }

    #[test]
    fn douglas_peucker_on_polygon() {
        let mut p = Polygon::from_points(vec![
            Point::new(0, 0),
            Point::new(50, 1),
            Point::new(100, 0),
            Point::new(100, 100),
            Point::new(0, 100),
        ]);
        p.douglas_peucker(5.0);
        assert_eq!(
            p.points,
            vec![
                Point::new(0, 0),
                Point::new(100, 0),
                Point::new(100, 100),
                Point::new(0, 100)
            ]
        );
    }

    #[test]
    fn sticks_and_collinear() {
        // Coordinates must be given in SCALED units: remove_collinear's tolerance is
        // SCALED_EPSILON (= EPSILON / SCALING_FACTOR = 100 scaled units = 0.1 mm), so a
        // polygon whose vertices are only tens of scaled units apart is entirely within
        // collinearity tolerance and legitimately collapses to a single point.
        // A 20 mm square with a zero-area tentacle sticking out of the top edge.
        let mut p = Polygon::from_points(vec![
            Point::new_scale(0.0, 0.0),
            Point::new_scale(20.0, 0.0),
            Point::new_scale(20.0, 20.0),
            Point::new_scale(10.0, 20.0),
            Point::new_scale(10.0, 30.0),
            Point::new_scale(10.0, 20.0),
            Point::new_scale(0.0, 20.0),
        ]);
        assert!(remove_sticks(&mut p));
        // Upstream remove_sticks drops only the spike, never collinear vertices, so the
        // (10,20) that remains between (20,20) and (0,20) is kept: 5 points, not 4.
        assert_eq!(p.points.len(), 5);
        assert!(!p.points.contains(&Point::new_scale(10.0, 30.0)));
        // Collinear removal is a separate pass, and it is what takes this down to 4.
        remove_collinear(&mut p);
        assert_eq!(p.points.len(), 4);

        let mut c = Polygon::from_points(vec![
            Point::new_scale(0.0, 0.0),
            Point::new_scale(10.0, 0.0),
            Point::new_scale(20.0, 0.0),
            Point::new_scale(20.0, 20.0),
            Point::new_scale(0.0, 20.0),
        ]);
        remove_collinear(&mut c);
        assert_eq!(c.points.len(), 4);
    }

    #[test]
    fn same_neighbor_and_degenerate() {
        let mut p = Polygon::from_points(vec![
            Point::new(0, 0),
            Point::new(0, 0),
            Point::new(100, 0),
            Point::new(100, 100),
            Point::new(0, 0),
        ]);
        assert!(remove_same_neighbor(&mut p));
        assert_eq!(p.points.len(), 3);

        let mut polys = vec![
            p.clone(),
            Polygon::from_points(vec![Point::new(1, 1), Point::new(2, 2)]),
        ];
        assert!(remove_degenerate(&mut polys));
        assert_eq!(polys.len(), 1);

        let mut small = vec![p.clone()];
        assert!(remove_small(&mut small, 1e9));
        assert!(small.is_empty());
    }

    #[test]
    fn duplicate_points() {
        let p = Polygon::from_points(vec![Point::new(0, 0), Point::new(1, 1), Point::new(0, 0)]);
        assert!(polygon_has_duplicate_points(&p));
        assert!(polygons_have_duplicate_points(&[
            Polygon::from_points(vec![Point::new(0, 0)]),
            Polygon::from_points(vec![Point::new(0, 0)])
        ]));
        assert!(!polygons_have_duplicate_points(&[square()]));
    }

    #[test]
    fn polygons_match_up_to_rotation() {
        // test_polygon.cpp: "Polygons match"
        let l = square();
        let r = Polygon::from_points(vec![
            Point::new(200, 200),
            Point::new(100, 200),
            Point::new(100, 100),
            Point::new(200, 100),
        ]);
        assert!(polygons_match(&l, &r));
        let mut rr = r.clone();
        rr.points.reverse();
        assert!(!polygons_match(&l, &rr));
    }

    #[test]
    fn circles() {
        let c = make_circle_num_segments(1000.0, 24);
        assert_eq!(c.points.len(), 24);
        assert_eq!(c.points[0], Point::new(1000, 0));
        assert!(make_circle(1000.0, 1.0).points.len() > 24);
    }

    #[test]
    fn conversions() {
        let p = square();
        assert_eq!(to_polyline(&p).points.len(), 5);
        assert_eq!(to_lines(&p).len(), 4);
        assert_eq!(to_lines_polygons(std::slice::from_ref(&p)).len(), 4);
        assert_eq!(count_points(&[p.clone(), p.clone()]), 8);
        assert_eq!(to_points_polygons(std::slice::from_ref(&p)).len(), 4);
        assert_eq!(total_length(std::slice::from_ref(&p)), 400.0);
        assert_eq!(area_polygons(std::slice::from_ref(&p)), 10000.0);
        assert_eq!(
            to_polygons_from_polylines(&to_polylines(std::slice::from_ref(&p))).len(),
            1
        );
        assert_eq!(
            get_extents_polygons(std::slice::from_ref(&p)).min,
            Point::new(100, 100)
        );
        assert_eq!(get_extents_vector(&[p]).len(), 1);
    }

    #[test]
    fn triangulate_convex_square() {
        let mut out = Polygons::new();
        square().triangulate_convex(&mut out);
        assert_eq!(out.len(), 2);
        assert!(out.iter().all(|t| t.points.len() == 3));
    }

    #[test]
    fn densify_adds_points() {
        let mut p = square();
        p.densify(30.0, None);
        assert!(p.points.len() > 4);
    }

    #[test]
    fn parameter_by_length_is_cumulative() {
        let l = square().parameter_by_length();
        assert_eq!(l.len(), 5);
        assert_eq!(l[0], 0.0);
        assert_eq!(l[4], 400.0);
    }
}
