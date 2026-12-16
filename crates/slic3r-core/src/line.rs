//! Port of libslic3r/Line.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! `Line` (scaled integer segment), `ThickLine`, `CurledLine`, `Line3`,
//! `Linef`, `Linef3` and the generic `line_alg` helpers. The `line_alg`
//! templates are expressed over the [`LineVec`] trait, which provides the
//! `cast<double>()` / `cast<Scalar>()` conversions upstream relies on.
//!
//! The boost::polygon `segment_traits` glue is not ported (Voronoi consumers
//! will adapt `Line` themselves).

use crate::bounding_box::{BoundingBox, BoundingBoxf};
use crate::geometry;
use crate::libslic3r::{sqr, CoordT, EPSILON, PI};
use crate::point::{cross2, Point, Scalar, Transform3d, Vec2, Vec2d, Vec3, Vec3crd, Vec3d};

pub type Lines = Vec<Line>;
pub type Lines3 = Vec<Line3>;
pub type ThickLines = Vec<ThickLine>;
pub type CurledLines = Vec<CurledLine>;
pub type Linesf = Vec<Linef>;

// ---------------------------------------------------------------------------
// line_alg
// ---------------------------------------------------------------------------

/// A floating point vector type used as the `Vec<Dim, double>` temporary of `line_alg`.
pub trait FloatVec:
    Copy + std::ops::Sub<Output = Self> + std::ops::Add<Output = Self> + std::ops::Mul<f64, Output = Self>
{
    fn dot(self, o: Self) -> f64;
    fn squared_norm(self) -> f64;
}

impl FloatVec for Vec2d {
    #[inline]
    fn dot(self, o: Self) -> f64 {
        Vec2::dot(self, o)
    }
    #[inline]
    fn squared_norm(self) -> f64 {
        Vec2::squared_norm(self)
    }
}

impl FloatVec for Vec3d {
    #[inline]
    fn dot(self, o: Self) -> f64 {
        Vec3::dot(self, o)
    }
    #[inline]
    fn squared_norm(self) -> f64 {
        Vec3::squared_norm(self)
    }
}

/// A point type usable as a `line_alg` line end point.
pub trait LineVec: Copy + PartialEq {
    type F: FloatVec;
    /// `cast<double>()`.
    fn to_f(self) -> Self::F;
    /// `cast<Scalar>()` (truncation for integer scalars).
    fn from_f(f: Self::F) -> Self;
}

impl<T: Scalar> LineVec for Vec2<T> {
    type F = Vec2d;
    #[inline]
    fn to_f(self) -> Vec2d {
        self.cast::<f64>()
    }
    #[inline]
    fn from_f(f: Vec2d) -> Self {
        f.cast::<T>()
    }
}

impl<T: Scalar> LineVec for Vec3<T> {
    type F = Vec3d;
    #[inline]
    fn to_f(self) -> Vec3d {
        self.cast::<f64>()
    }
    #[inline]
    fn from_f(f: Vec3d) -> Self {
        f.cast::<T>()
    }
}

impl LineVec for Point {
    type F = Vec2d;
    #[inline]
    fn to_f(self) -> Vec2d {
        self.to_vec2d()
    }
    #[inline]
    fn from_f(f: Vec2d) -> Self {
        Point::new(f.x as CoordT, f.y as CoordT)
    }
}

/// `line_alg`: generic segment helpers.
pub mod line_alg {
    use super::{FloatVec, LineVec};
    use crate::libslic3r::EPSILON;

    /// Squared distance to the closest point of the segment `(a, b)`; also returns that point.
    pub fn distance_to_squared_with_nearest<V: LineVec>(a: V, b: V, point: V) -> (f64, V) {
        let v = b.to_f() - a.to_f();
        let va = point.to_f() - a.to_f();
        let l2 = v.squared_norm(); // avoid a sqrt
        if l2 == 0.0 {
            // a == b case
            return (va.squared_norm(), a);
        }
        // Consider the line extending the segment, parameterized as a + t (b - a).
        // We find projection of this point onto the line.
        // It falls where t = [(this-a) . (b-a)] / |b-a|^2
        let t = va.dot(v) / l2;
        if t <= 0.0 {
            // beyond the 'a' end of the segment
            (va.squared_norm(), a)
        } else if t >= 1.0 {
            // beyond the 'b' end of the segment
            ((point.to_f() - b.to_f()).squared_norm(), b)
        } else {
            let nearest = V::from_f(a.to_f() + v * t);
            ((v * t - va).squared_norm(), nearest)
        }
    }

    /// Squared distance to the closest point of the segment.
    #[inline]
    pub fn distance_to_squared<V: LineVec>(a: V, b: V, point: V) -> f64 {
        distance_to_squared_with_nearest(a, b, point).0
    }

    #[inline]
    pub fn distance_to<V: LineVec>(a: V, b: V, point: V) -> f64 {
        distance_to_squared(a, b, point).sqrt()
    }

    /// Squared distance to the closest point on the infinite line; the closest
    /// point may lie beyond the segment end points.
    pub fn distance_to_infinite_squared_with_closest<V: LineVec>(a: V, b: V, point: V) -> (f64, V) {
        let v = b.to_f() - a.to_f();
        let va = point.to_f() - a.to_f();
        let l2 = v.squared_norm();
        if l2 == 0.0 {
            return (va.squared_norm(), a);
        }
        let t = va.dot(v) / l2;
        let closest = V::from_f(a.to_f() + v * t);
        ((v * t - va).squared_norm(), closest)
    }

    #[inline]
    pub fn distance_to_infinite_squared<V: LineVec>(a: V, b: V, point: V) -> f64 {
        distance_to_infinite_squared_with_closest(a, b, point).0
    }

    #[inline]
    pub fn distance_to_infinite<V: LineVec>(a: V, b: V, point: V) -> f64 {
        distance_to_infinite_squared(a, b, point).sqrt()
    }

    /// `line_alg::intersection(l1, l2, &pt)` for 2D lines. The floating temporaries
    /// are always `double` here (upstream uses the line's own scalar for float lines).
    pub fn intersection<V>(l1a: V, l1b: V, l2a: V, l2b: V) -> Option<V>
    where
        V: LineVec<F = crate::point::Vec2d>,
    {
        use crate::point::cross2;
        let v1 = l1b.to_f() - l1a.to_f();
        let v2 = l2b.to_f() - l2a.to_f();
        let denom = cross2(v1, v2);
        if denom.abs() < EPSILON {
            return None;
        }
        let v12 = l1a.to_f() - l2a.to_f();
        let nume_a = cross2(v2, v12);
        let nume_b = cross2(v1, v12);
        let t1 = nume_a / denom;
        let t2 = nume_b / denom;
        if (0.0..=1.0).contains(&t1) && (0.0..=1.0).contains(&t2) {
            // Get the intersection point.
            Some(V::from_f(l1a.to_f() + v1 * t1))
        } else {
            None // not intersecting
        }
    }
}

// ---------------------------------------------------------------------------
// Line
// ---------------------------------------------------------------------------

/// `Slic3r::Line`: a segment in scaled integer coordinates.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct Line {
    pub a: Point,
    pub b: Point,
}

impl Line {
    #[inline]
    pub const fn new(a: Point, b: Point) -> Self {
        Line { a, b }
    }

    pub fn scale(&mut self, factor: f64) {
        self.a *= factor;
        self.b *= factor;
    }

    pub fn translate(&mut self, v: Point) {
        self.a += v;
        self.b += v;
    }

    /// `translate(double x, double y)`: `Point(x, y)` rounds.
    pub fn translate_xy(&mut self, x: f64, y: f64) {
        self.translate(Point::from_f64(x, y));
    }

    pub fn rotate(&mut self, angle: f64, center: Point) {
        self.a.rotate_about(angle, center);
        self.b.rotate_about(angle, center);
    }

    pub fn reverse(&mut self) {
        std::mem::swap(&mut self.a, &mut self.b);
    }

    #[inline]
    pub fn length(&self) -> f64 {
        (self.b - self.a).to_vec2d().norm()
    }

    #[inline]
    pub fn midpoint(&self) -> Point {
        (self.a + self.b) / 2
    }

    /// `Line::intersection_infinite`.
    pub fn intersection_infinite(&self, other: &Line) -> Option<Point> {
        let a1 = self.a.to_vec2d();
        let v12 = (other.a - self.a).to_vec2d();
        let v1 = (self.b - self.a).to_vec2d();
        let v2 = (other.b - other.a).to_vec2d();
        let denom = cross2(v1, v2);
        if denom.abs() < EPSILON {
            return None;
        }
        let t1 = cross2(v12, v2) / denom;
        let result = a1 + v1 * t1;
        if result.x > CoordT::MAX as f64
            || result.x < CoordT::MIN as f64
            || result.y > CoordT::MAX as f64
            || result.y < CoordT::MIN as f64
        {
            // Intersection has at least one of the coordinates much bigger (or smaller) than coord_t maximum value (or minimum).
            // So it can not be stored into the Point without integer overflows. That could mean that input lines are parallel or near parallel.
            return None;
        }
        Some(Point::new(result.x as CoordT, result.y as CoordT))
    }

    #[inline]
    pub fn distance_to_squared(&self, point: Point) -> f64 {
        Self::distance_to_squared_pts(point, self.a, self.b)
    }

    #[inline]
    pub fn distance_to_squared_with_closest(&self, point: Point) -> (f64, Point) {
        line_alg::distance_to_squared_with_nearest(self.a, self.b, point)
    }

    #[inline]
    pub fn distance_to(&self, point: Point) -> f64 {
        Self::distance_to_pts(point, self.a, self.b)
    }

    #[inline]
    pub fn distance_to_infinite_squared_with_closest(&self, point: Point) -> (f64, Point) {
        line_alg::distance_to_infinite_squared_with_closest(self.a, self.b, point)
    }

    /// `Line::perp_distance_to`.
    pub fn perp_distance_to(&self, point: Point) -> f64 {
        let v = (self.b - self.a).to_vec2d();
        let va = (point - self.a).to_vec2d();
        if self.a == self.b {
            return va.norm();
        }
        cross2(v, va).abs() / v.norm()
    }

    pub fn parallel_to_angle(&self, angle: f64) -> bool {
        geometry::directions_parallel(self.direction(), angle, 0.0)
    }

    pub fn parallel_to(&self, line: &Line) -> bool {
        let v1 = (self.b - self.a).to_vec2d();
        let v2 = (line.b - line.a).to_vec2d();
        sqr(cross2(v1, v2)) < sqr(EPSILON) * v1.squared_norm() * v2.squared_norm()
    }

    pub fn perpendicular_to_angle(&self, angle: f64) -> bool {
        geometry::directions_perpendicular(self.direction(), angle, 0.0)
    }

    pub fn perpendicular_to(&self, line: &Line) -> bool {
        let v1 = (self.b - self.a).to_vec2d();
        let v2 = (line.b - line.a).to_vec2d();
        sqr(v1.dot(v2)) < sqr(EPSILON) * v1.squared_norm() * v2.squared_norm()
    }

    #[inline]
    pub fn atan2_(&self) -> f64 {
        ((self.b.y - self.a.y) as f64).atan2((self.b.x - self.a.x) as f64)
    }

    pub fn orientation(&self) -> f64 {
        let mut angle = self.atan2_();
        if angle < 0.0 {
            angle += 2.0 * PI;
        }
        angle
    }

    pub fn direction(&self) -> f64 {
        let atan2 = self.atan2_();
        if (atan2 - PI).abs() < EPSILON {
            0.0
        } else if atan2 < 0.0 {
            atan2 + PI
        } else {
            atan2
        }
    }

    #[inline]
    pub fn vector(&self) -> Point {
        self.b - self.a
    }

    #[inline]
    pub fn normal(&self) -> Point {
        Point::new(self.b.y - self.a.y, -(self.b.x - self.a.x))
    }

    /// `Line::intersection(line, &pt)`.
    #[inline]
    pub fn intersection(&self, line: &Line) -> Option<Point> {
        line_alg::intersection(self.a, self.b, line.a, line.b)
    }

    /// Clip a line with a bounding box. Returns false if the line is completely outside of the bounding box.
    pub fn clip_with_bbox(&mut self, bbox: &BoundingBox) -> bool {
        let bboxf = BoundingBoxf::from_min_max(bbox.min.to_vec2d(), bbox.max.to_vec2d());
        if let Some((x0clip, x1clip)) =
            geometry::liang_barsky_line_clipping(self.a.to_vec2d(), self.b.to_vec2d(), &bboxf)
        {
            self.a = Point::new(x0clip.x as CoordT, x0clip.y as CoordT);
            self.b = Point::new(x1clip.x as CoordT, x1clip.y as CoordT);
            true
        } else {
            false
        }
    }

    /// Extend the line from both sides by an offset.
    pub fn extend(&mut self, offset: f64) {
        let v = self.vector().to_vec2d().normalized() * offset;
        let offset_vector = Point::new(v.x as CoordT, v.y as CoordT);
        self.a -= offset_vector;
        self.b += offset_vector;
    }

    #[inline]
    pub fn distance_to_squared_pts(point: Point, a: Point, b: Point) -> f64 {
        line_alg::distance_to_squared(a, b, point)
    }

    #[inline]
    pub fn distance_to_pts(point: Point, a: Point, b: Point) -> f64 {
        Self::distance_to_squared_pts(point, a, b).sqrt()
    }

    /// Returns a squared distance to the closest point on the infinite line.
    #[inline]
    pub fn distance_to_infinite_squared_pts(point: Point, a: Point, b: Point) -> f64 {
        line_alg::distance_to_infinite_squared(a, b, point)
    }

    #[inline]
    pub fn distance_to_infinite_pts(point: Point, a: Point, b: Point) -> f64 {
        Self::distance_to_infinite_squared_pts(point, a, b).sqrt()
    }
}

impl From<(Point, Point)> for Line {
    #[inline]
    fn from((a, b): (Point, Point)) -> Self {
        Line { a, b }
    }
}

/// `ThickLine`: a `Line` with per-end widths.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ThickLine {
    pub a: Point,
    pub b: Point,
    pub a_width: f64,
    pub b_width: f64,
}

impl ThickLine {
    #[inline]
    pub fn new(a: Point, b: Point, wa: f64, wb: f64) -> Self {
        ThickLine {
            a,
            b,
            a_width: wa,
            b_width: wb,
        }
    }
    #[inline]
    pub fn from_points(a: Point, b: Point) -> Self {
        Self::new(a, b, 0.0, 0.0)
    }
    #[inline]
    pub fn line(&self) -> Line {
        Line::new(self.a, self.b)
    }
}

/// `CurledLine`: a `Line` with a curled height (overhang / curling estimation).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CurledLine {
    pub a: Point,
    pub b: Point,
    pub curled_height: f32,
}

impl CurledLine {
    #[inline]
    pub fn new(a: Point, b: Point, curled_height: f32) -> Self {
        CurledLine { a, b, curled_height }
    }
    #[inline]
    pub fn line(&self) -> Line {
        Line::new(self.a, self.b)
    }
}

/// `Line3`: a scaled integer 3D segment.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Line3 {
    pub a: Vec3crd,
    pub b: Vec3crd,
}

impl Line3 {
    #[inline]
    pub const fn new(a: Vec3crd, b: Vec3crd) -> Self {
        Line3 { a, b }
    }
    #[inline]
    pub fn length(&self) -> f64 {
        (self.a - self.b).cast::<f64>().norm()
    }
    #[inline]
    pub fn vector(&self) -> Vec3crd {
        self.b - self.a
    }
}

/// `Linef`: a double precision 2D segment.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Linef {
    pub a: Vec2d,
    pub b: Vec2d,
}

impl Linef {
    #[inline]
    pub const fn new(a: Vec2d, b: Vec2d) -> Self {
        Linef { a, b }
    }
}

/// `Linef3`: a double precision 3D segment.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Linef3 {
    pub a: Vec3d,
    pub b: Vec3d,
}

impl Linef3 {
    #[inline]
    pub const fn new(a: Vec3d, b: Vec3d) -> Self {
        Linef3 { a, b }
    }

    pub fn intersect_plane(&self, z: f64) -> Vec3d {
        let v = self.b - self.a;
        let t = (z - self.a.z) / v.z;
        Vec3d::new(self.a.x + v.x * t, self.a.y + v.y * t, z)
    }

    pub fn scale(&mut self, factor: f64) {
        self.a *= factor;
        self.b *= factor;
    }

    #[inline]
    pub fn vector(&self) -> Vec3d {
        self.b - self.a
    }

    pub fn unit_vector(&self) -> Vec3d {
        if self.length() == 0.0 {
            Vec3d::zero()
        } else {
            self.vector().normalized()
        }
    }

    #[inline]
    pub fn length(&self) -> f64 {
        self.vector().norm()
    }
}

/// `transform(const Linef3&, const Transform3d&)`.
pub fn transform_linef3(line: &Linef3, t: &Transform3d) -> Linef3 {
    Linef3::new(t.apply(line.a), t.apply(line.b))
}

/// `get_extents(const Lines&)`.
pub fn get_extents_lines(lines: &[Line]) -> BoundingBox {
    let mut bbox = BoundingBox::new();
    for line in lines {
        bbox.merge(line.a);
        bbox.merge(line.b);
    }
    bbox
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn line_parallel_to() {
        // test_geometry.cpp: "Line::parallel_to"
        let mut l = Line::new(Point::new(100000, 0), Point::new(0, 0));
        let l2 = Line::new(Point::new(200000, 0), Point::new(0, 0));
        assert!(l.parallel_to(&l));
        assert!(l.parallel_to(&l2));

        let mut l3 = l2;
        l3.rotate(0.9 * EPSILON, Point::new(0, 0));
        assert!(l.parallel_to(&l3));

        let mut l4 = l2;
        l4.rotate(1.1 * EPSILON, Point::new(0, 0));
        assert!(!l.parallel_to(&l4));

        // The angle epsilon is so low that vectors shorter than 100um rotated by epsilon radians are not rotated at all.
        let mut l5 = Line::new(Point::new(20000, 0), Point::new(0, 0));
        l5.rotate(1.1 * EPSILON, Point::new(0, 0));
        assert!(l.parallel_to(&l5));

        l.rotate(1.0, Point::new(0, 0));
        let offset = Point::new(342876, 97636249);
        l.translate(offset);
        l3.rotate(1.0, Point::new(0, 0));
        l3.translate(offset);
        l4.rotate(1.0, Point::new(0, 0));
        l4.translate(offset);
        assert!(l.parallel_to(&l3));
        assert!(!l.parallel_to(&l4));
    }

    #[test]
    fn line_perpendicular_to() {
        // test_geometry.cpp: "Line::perpendicular_to"
        let mut l = Line::new(Point::new(100000, 0), Point::new(0, 0));
        let l2 = Line::new(Point::new(0, 200000), Point::new(0, 0));
        assert!(!l.perpendicular_to(&l));
        assert!(l.perpendicular_to(&l2));

        let mut l3 = l2;
        l3.rotate(0.9 * EPSILON, Point::new(0, 0));
        assert!(l.perpendicular_to(&l3));

        let mut l4 = l2;
        l4.rotate(1.1 * EPSILON, Point::new(0, 0));
        assert!(!l.perpendicular_to(&l4));

        let mut l5 = Line::new(Point::new(0, 20000), Point::new(0, 0));
        l5.rotate(1.1 * EPSILON, Point::new(0, 0));
        assert!(l.perpendicular_to(&l5));

        l.rotate(1.0, Point::new(0, 0));
        let offset = Point::new(342876, 97636249);
        l.translate(offset);
        l3.rotate(1.0, Point::new(0, 0));
        l3.translate(offset);
        l4.rotate(1.0, Point::new(0, 0));
        l4.translate(offset);
        assert!(l.perpendicular_to(&l3));
        assert!(!l.perpendicular_to(&l4));
    }

    #[test]
    fn intersections_of_line_segments() {
        // test_geometry.cpp: "Intersections of line segments"
        let line1 = Line::new(Point::new(5, 15), Point::new(30, 15));
        let line2 = Line::new(Point::new(10, 20), Point::new(10, 10));
        assert_eq!(line1.intersection(&line2), Some(Point::new(10, 15)));

        let line1 = Line::new(
            Point::from_f64(73.6310778185108 / 0.00001, 371.74239268924 / 0.00001),
            Point::from_f64(73.6310778185108 / 0.00001, 501.74239268924 / 0.00001),
        );
        let line2 = Line::new(
            Point::from_f64(75.0 / 0.00001, 437.9853 / 0.00001),
            Point::from_f64(62.7484 / 0.00001, 440.4223 / 0.00001),
        );
        assert!(line1.intersection(&line2).is_some());
    }

    #[test]
    fn line_distances() {
        // test_geometry.cpp: "Line distances"
        let line = Line::new(Point::new(0, 0), Point::new(20, 0));
        assert_eq!(line.distance_to(Point::new(0, 0)), 0.0);
        assert_eq!(line.distance_to(Point::new(20, 0)), 0.0);
        assert_eq!(line.distance_to(Point::new(10, 0)), 0.0);
        assert_eq!(line.distance_to(Point::new(10, 10)), 10.0);
        assert_eq!(line.distance_to(Point::new(50, 0)), 30.0);
    }

    #[test]
    fn clip_and_extend() {
        let bbox = BoundingBox::from_min_max(Point::new(0, 0), Point::new(100, 100));
        let mut l = Line::new(Point::new(-50, 50), Point::new(150, 50));
        assert!(l.clip_with_bbox(&bbox));
        assert_eq!(l, Line::new(Point::new(0, 50), Point::new(100, 50)));
        let mut outside = Line::new(Point::new(-50, 150), Point::new(150, 150));
        assert!(!outside.clip_with_bbox(&bbox));
        let mut e = Line::new(Point::new(0, 0), Point::new(10, 0));
        e.extend(5.0);
        assert_eq!(e, Line::new(Point::new(-5, 0), Point::new(15, 0)));
        assert_eq!(e.midpoint(), Point::new(5, 0));
        assert!(
            (Line::new(Point::new(0, 0), Point::new(0, 10)).perp_distance_to(Point::new(3, 5)) - 3.0).abs()
                < 1e-12
        );
    }
}
