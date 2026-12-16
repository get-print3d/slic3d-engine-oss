//! Port of libslic3r/BoundingBox.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! Upstream defines `BoundingBoxBase<PointType>` / `BoundingBox3Base<PointType>`
//! templates and the concrete `BoundingBox` (scaled `Point`), `BoundingBoxf`
//! (`Vec2d`), `BoundingBox3` (`Vec3crd`) and `BoundingBoxf3` (`Vec3d`) classes.
//! The generic behaviour is expressed here with the [`BBoxPoint`] /
//! [`BBoxPoint3`] traits, which encode the per-type conversions upstream gets
//! implicitly from the point constructors (`Point(double, double)` rounds,
//! `Point * double` truncates, integer `/ 2` truncates, ...).

use crate::libslic3r::{scaling_factor, CoordT, SlicingError};
use crate::point::{
    align_to_grid, Point, Points, Scalar, Transform3d, Vec2, Vec2d, Vec2f, Vec3, Vec3crd, Vec3d,
};
use crate::polygon::Polygon;

// ---------------------------------------------------------------------------
// Point abstraction
// ---------------------------------------------------------------------------

/// Operations a 2D point type has to provide for `BoundingBoxBase<P>`.
pub trait BBoxPoint: Copy + PartialEq + Default + std::fmt::Debug {
    type Coord: Copy + PartialOrd + std::fmt::Debug + std::fmt::Display;
    fn zero() -> Self;
    fn x(self) -> Self::Coord;
    fn y(self) -> Self::Coord;
    fn cwise_min(self, o: Self) -> Self;
    fn cwise_max(self, o: Self) -> Self;
    fn add(self, o: Self) -> Self;
    fn sub(self, o: Self) -> Self;
    /// `PointType(x, y)` from `coordf_t` arguments.
    fn from_xy_f64(x: f64, y: f64) -> Self;
    /// `PointType(x, y)` from own coordinates.
    fn from_xy(x: Self::Coord, y: Self::Coord) -> Self;
    /// `pt * factor` (`Point` truncates).
    fn scaled_by(self, factor: f64) -> Self;
    /// `pt / 2` (integer division truncates).
    fn half(self) -> Self;
    fn to_vec2d(self) -> Vec2d;
    fn coord_sub_f64(a: Self::Coord, b: Self::Coord) -> f64;
}

impl BBoxPoint for Point {
    type Coord = CoordT;
    #[inline]
    fn zero() -> Self {
        Point::new(0, 0)
    }
    #[inline]
    fn x(self) -> CoordT {
        self.x
    }
    #[inline]
    fn y(self) -> CoordT {
        self.y
    }
    #[inline]
    fn cwise_min(self, o: Self) -> Self {
        Point::cwise_min(self, o)
    }
    #[inline]
    fn cwise_max(self, o: Self) -> Self {
        Point::cwise_max(self, o)
    }
    #[inline]
    fn add(self, o: Self) -> Self {
        self + o
    }
    #[inline]
    fn sub(self, o: Self) -> Self {
        self - o
    }
    #[inline]
    fn from_xy_f64(x: f64, y: f64) -> Self {
        Point::from_f64(x, y)
    }
    #[inline]
    fn from_xy(x: CoordT, y: CoordT) -> Self {
        Point::new(x, y)
    }
    #[inline]
    fn scaled_by(self, factor: f64) -> Self {
        self * factor
    }
    #[inline]
    fn half(self) -> Self {
        self / 2
    }
    #[inline]
    fn to_vec2d(self) -> Vec2d {
        Point::to_vec2d(self)
    }
    #[inline]
    fn coord_sub_f64(a: CoordT, b: CoordT) -> f64 {
        (a - b) as f64
    }
}

macro_rules! impl_bbox_point_float2 {
    ($t:ty) => {
        impl BBoxPoint for Vec2<$t> {
            type Coord = $t;
            #[inline]
            fn zero() -> Self {
                Vec2::zero()
            }
            #[inline]
            fn x(self) -> $t {
                self.x
            }
            #[inline]
            fn y(self) -> $t {
                self.y
            }
            #[inline]
            fn cwise_min(self, o: Self) -> Self {
                Vec2::cwise_min(self, o)
            }
            #[inline]
            fn cwise_max(self, o: Self) -> Self {
                Vec2::cwise_max(self, o)
            }
            #[inline]
            fn add(self, o: Self) -> Self {
                self + o
            }
            #[inline]
            fn sub(self, o: Self) -> Self {
                self - o
            }
            #[inline]
            fn from_xy_f64(x: f64, y: f64) -> Self {
                Vec2::new(x as $t, y as $t)
            }
            #[inline]
            fn from_xy(x: $t, y: $t) -> Self {
                Vec2::new(x, y)
            }
            #[inline]
            fn scaled_by(self, factor: f64) -> Self {
                self * (factor as $t)
            }
            #[inline]
            fn half(self) -> Self {
                self / (2.0 as $t)
            }
            #[inline]
            fn to_vec2d(self) -> Vec2d {
                self.cast::<f64>()
            }
            #[inline]
            fn coord_sub_f64(a: $t, b: $t) -> f64 {
                (a - b) as f64
            }
        }
    };
}
impl_bbox_point_float2!(f64);
impl_bbox_point_float2!(f32);

/// Operations a 3D point type has to provide for `BoundingBox3Base<P>`.
pub trait BBoxPoint3: Copy + PartialEq + Default + std::fmt::Debug {
    type Coord: Copy + PartialOrd + std::fmt::Debug;
    fn zero() -> Self;
    fn x(self) -> Self::Coord;
    fn y(self) -> Self::Coord;
    fn z(self) -> Self::Coord;
    fn cwise_min(self, o: Self) -> Self;
    fn cwise_max(self, o: Self) -> Self;
    fn add(self, o: Self) -> Self;
    fn sub(self, o: Self) -> Self;
    /// `PointType(x, y, z)` from `coordf_t` arguments.
    fn from_xyz_f64(x: f64, y: f64, z: f64) -> Self;
    fn scaled_by(self, factor: f64) -> Self;
    fn half(self) -> Self;
    fn to_vec3d(self) -> Vec3d;
    fn coord_to_f64(c: Self::Coord) -> f64;
}

macro_rules! impl_bbox_point3 {
    ($t:ty, $two:expr) => {
        impl BBoxPoint3 for Vec3<$t> {
            type Coord = $t;
            #[inline]
            fn zero() -> Self {
                Vec3::zero()
            }
            #[inline]
            fn x(self) -> $t {
                self.x
            }
            #[inline]
            fn y(self) -> $t {
                self.y
            }
            #[inline]
            fn z(self) -> $t {
                self.z
            }
            #[inline]
            fn cwise_min(self, o: Self) -> Self {
                Vec3::cwise_min(self, o)
            }
            #[inline]
            fn cwise_max(self, o: Self) -> Self {
                Vec3::cwise_max(self, o)
            }
            #[inline]
            fn add(self, o: Self) -> Self {
                self + o
            }
            #[inline]
            fn sub(self, o: Self) -> Self {
                self - o
            }
            #[inline]
            fn from_xyz_f64(x: f64, y: f64, z: f64) -> Self {
                Vec3::new(
                    <$t as Scalar>::from_f64(x),
                    <$t as Scalar>::from_f64(y),
                    <$t as Scalar>::from_f64(z),
                )
            }
            #[inline]
            fn scaled_by(self, factor: f64) -> Self {
                Vec3::new(
                    <$t as Scalar>::from_f64(self.x.to_f64() * factor),
                    <$t as Scalar>::from_f64(self.y.to_f64() * factor),
                    <$t as Scalar>::from_f64(self.z.to_f64() * factor),
                )
            }
            #[inline]
            fn half(self) -> Self {
                self / $two
            }
            #[inline]
            fn to_vec3d(self) -> Vec3d {
                self.cast::<f64>()
            }
            #[inline]
            fn coord_to_f64(c: $t) -> f64 {
                c as f64
            }
        }
    };
}
impl_bbox_point3!(f64, 2.0);
impl_bbox_point3!(f32, 2.0);
impl_bbox_point3!(CoordT, 2);

// ---------------------------------------------------------------------------
// BoundingBoxBase<PointType>
// ---------------------------------------------------------------------------

/// `BoundingBoxBase<PointType, PointsType>`.
#[derive(Clone, Copy, Debug, Default)]
pub struct BoundingBoxBase<P: BBoxPoint> {
    pub min: P,
    pub max: P,
    pub defined: bool,
}

/// `BoundingBox`: scaled integer bounding box.
pub type BoundingBox = BoundingBoxBase<Point>;
/// `BoundingBoxf`: unscaled double bounding box.
pub type BoundingBoxf = BoundingBoxBase<Vec2d>;
pub type BoundingBoxes = Vec<BoundingBox>;

/// Upstream `operator==` compares only `min` and `max`, not `defined`.
impl<P: BBoxPoint> PartialEq for BoundingBoxBase<P> {
    fn eq(&self, rhs: &Self) -> bool {
        self.min == rhs.min && self.max == rhs.max
    }
}

impl<P: BBoxPoint> BoundingBoxBase<P> {
    /// Undefined bounding box (`BoundingBoxBase()`).
    #[inline]
    pub fn new() -> Self {
        BoundingBoxBase {
            min: P::zero(),
            max: P::zero(),
            defined: false,
        }
    }

    /// `BoundingBoxBase(pmin, pmax)`: defined only if the box has positive area.
    #[inline]
    pub fn from_min_max(pmin: P, pmax: P) -> Self {
        BoundingBoxBase {
            min: pmin,
            max: pmax,
            defined: pmin.x() < pmax.x() && pmin.y() < pmax.y(),
        }
    }

    /// `BoundingBoxBase(p1, p2, p3)`. Note upstream initialises with `p1` but
    /// `defined = false`, so the first `merge(p2)` overwrites it; `p1` is
    /// effectively ignored. Kept as upstream.
    pub fn from_three_points(p1: P, p2: P, p3: P) -> Self {
        let mut bb = BoundingBoxBase {
            min: p1,
            max: p1,
            defined: false,
        };
        bb.merge(p2);
        bb.merge(p3);
        bb
    }

    /// `BoundingBoxBase(const PointsType&)`: `construct<false>`; the box is only
    /// defined when it has a positive area.
    pub fn from_points(points: &[P]) -> Self {
        let mut out = Self::new();
        Self::construct(&mut out, points, false);
        out
    }

    /// `construct<true>`: a bounding box is defined even for a single point.
    pub fn from_points_include_boundary(points: &[P]) -> Self {
        let mut out = Self::new();
        Self::construct(&mut out, points, true);
        out
    }

    /// `BoundingBoxBase::construct<IncludeBoundary>(out, from, to)`.
    pub fn construct(out: &mut Self, points: &[P], include_boundary: bool) {
        if let Some((first, rest)) = points.split_first() {
            out.min = *first;
            out.max = out.min;
            for p in rest {
                out.min = out.min.cwise_min(*p);
                out.max = out.max.cwise_max(*p);
            }
            out.defined = include_boundary || (out.min.x() < out.max.x() && out.min.y() < out.max.y());
        }
    }

    pub fn reset(&mut self) {
        self.defined = false;
        self.min = P::zero();
        self.max = P::zero();
    }

    pub fn merge(&mut self, point: P) {
        if self.defined {
            self.min = self.min.cwise_min(point);
            self.max = self.max.cwise_max(point);
        } else {
            self.min = point;
            self.max = point;
            self.defined = true;
        }
    }

    pub fn merge_points(&mut self, points: &[P]) {
        self.merge_bbox(&Self::from_points(points));
    }

    pub fn merge_bbox(&mut self, bb: &Self) {
        debug_assert!(bb.defined || bb.min.x() >= bb.max.x() || bb.min.y() >= bb.max.y());
        if bb.defined {
            if self.defined {
                self.min = self.min.cwise_min(bb.min);
                self.max = self.max.cwise_max(bb.max);
            } else {
                self.min = bb.min;
                self.max = bb.max;
                self.defined = true;
            }
        }
    }

    pub fn scale(&mut self, factor: f64) {
        self.min = self.min.scaled_by(factor);
        self.max = self.max.scaled_by(factor);
    }

    #[inline]
    pub fn size(&self) -> P {
        self.max.sub(self.min)
    }

    pub fn radius(&self) -> f64 {
        debug_assert!(self.defined);
        0.5 * self.max.sub(self.min).to_vec2d().norm()
    }

    /// BBS: `double(max(0) - min(0)) * (max(1) - min(1))`.
    pub fn area(&self) -> f64 {
        P::coord_sub_f64(self.max.x(), self.min.x()) * P::coord_sub_f64(self.max.y(), self.min.y())
    }

    /// `translate(coordf_t x, coordf_t y)`: builds `PointType(x, y)` (rounds for `Point`).
    pub fn translate_xy(&mut self, x: f64, y: f64) {
        debug_assert!(self.defined);
        let v = P::from_xy_f64(x, y);
        self.min = self.min.add(v);
        self.max = self.max.add(v);
    }

    pub fn translate(&mut self, v: P) {
        self.min = self.min.add(v);
        self.max = self.max.add(v);
    }

    /// `offset(coordf_t delta)`: `PointType v(delta, delta)` (rounds for `Point`).
    pub fn offset(&mut self, delta: f64) {
        let v = P::from_xy_f64(delta, delta);
        self.min = self.min.sub(v);
        self.max = self.max.add(v);
    }

    pub fn inflated(&self, delta: f64) -> Self {
        let mut out = *self;
        out.offset(delta);
        out
    }

    #[inline]
    pub fn center(&self) -> P {
        self.min.add(self.max).half()
    }

    #[inline]
    pub fn contains(&self, point: P) -> bool {
        point.x() >= self.min.x()
            && point.x() <= self.max.x()
            && point.y() >= self.min.y()
            && point.y() <= self.max.y()
    }

    #[inline]
    pub fn contains_bbox(&self, other: &Self) -> bool {
        self.contains(other.min) && self.contains(other.max)
    }

    #[inline]
    pub fn overlap(&self, other: &Self) -> bool {
        !(self.max.x() < other.min.x()
            || self.min.x() > other.max.x()
            || self.max.y() < other.min.y()
            || self.min.y() > other.max.y())
    }

    /// `operator[](idx)`: corners in CCW order starting at `min`.
    pub fn vertex(&self, idx: usize) -> P {
        match idx {
            0 => self.min,
            1 => P::from_xy(self.max.x(), self.min.y()),
            2 => self.max,
            3 => P::from_xy(self.min.x(), self.max.y()),
            _ => P::default(),
        }
    }
}

impl<P: BBoxPoint> std::fmt::Display for BoundingBoxBase<P> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "[{} x {}] from ({}, {})",
            P::coord_sub_f64(self.max.x(), self.min.x()),
            P::coord_sub_f64(self.max.y(), self.min.y()),
            self.min.x(),
            self.min.y()
        )
    }
}

// ---------------------------------------------------------------------------
// BoundingBox (Point) specifics
// ---------------------------------------------------------------------------

impl BoundingBox {
    /// `BoundingBox::polygon(Polygon*)`.
    pub fn polygon_into(&self, polygon: &mut Polygon) {
        polygon.points = vec![
            self.min,
            Point::new(self.max.x, self.min.y),
            self.max,
            Point::new(self.min.x, self.max.y),
        ];
    }

    pub fn polygon(&self) -> Polygon {
        let mut p = Polygon::default();
        self.polygon_into(&mut p);
        p
    }

    pub fn rotated(&self, angle: f64) -> BoundingBox {
        let mut out = BoundingBox::new();
        out.merge(self.min.rotated(angle));
        out.merge(self.max.rotated(angle));
        out.merge(Point::new(self.min.x, self.max.y).rotated(angle));
        out.merge(Point::new(self.max.x, self.min.y).rotated(angle));
        out
    }

    pub fn rotated_about(&self, angle: f64, center: Point) -> BoundingBox {
        let mut out = BoundingBox::new();
        out.merge(self.min.rotated_about(angle, center));
        out.merge(self.max.rotated_about(angle, center));
        out.merge(Point::new(self.min.x, self.max.y).rotated_about(angle, center));
        out.merge(Point::new(self.max.x, self.min.y).rotated_about(angle, center));
        out
    }

    pub fn rotate(&mut self, angle: f64) {
        *self = self.rotated(angle);
    }

    pub fn rotate_about(&mut self, angle: f64, center: Point) {
        *self = self.rotated_about(angle, center);
    }

    /// Align the min corner to a grid of `cell_size x cell_size` cells, to
    /// encompass the original bounding box.
    pub fn align_to_grid(&mut self, cell_size: CoordT) {
        if self.defined {
            self.min.x = align_to_grid(self.min.x, cell_size);
            self.min.y = align_to_grid(self.min.y, cell_size);
        }
    }

    pub fn scaled(&self, factor: f64) -> BoundingBox {
        let mut out = *self;
        out.scale(factor);
        out
    }
}

// ---------------------------------------------------------------------------
// BoundingBox3Base<PointType>
// ---------------------------------------------------------------------------

/// `BoundingBox3Base<PointType>`.
#[derive(Clone, Copy, Debug, Default)]
pub struct BoundingBox3Base<P: BBoxPoint3> {
    pub min: P,
    pub max: P,
    pub defined: bool,
}

/// `BoundingBox3`: scaled integer 3D bounding box.
pub type BoundingBox3 = BoundingBox3Base<Vec3crd>;
/// `BoundingBoxf3`: unscaled double 3D bounding box.
pub type BoundingBoxf3 = BoundingBox3Base<Vec3d>;

impl<P: BBoxPoint3> PartialEq for BoundingBox3Base<P> {
    fn eq(&self, rhs: &Self) -> bool {
        self.min == rhs.min && self.max == rhs.max
    }
}

impl<P: BBoxPoint3> BoundingBox3Base<P> {
    #[inline]
    pub fn new() -> Self {
        BoundingBox3Base {
            min: P::zero(),
            max: P::zero(),
            defined: false,
        }
    }

    pub fn from_min_max(pmin: P, pmax: P) -> Self {
        let mut defined = pmin.x() < pmax.x() && pmin.y() < pmax.y();
        if pmin.z() >= pmax.z() {
            defined = false;
        }
        BoundingBox3Base {
            min: pmin,
            max: pmax,
            defined,
        }
    }

    /// `BoundingBox3Base(p1, p2, p3)`: as in 2D, `p1` is effectively discarded
    /// because the base is constructed with `defined == false`.
    pub fn from_three_points(p1: P, p2: P, p3: P) -> Self {
        let mut bb = Self::from_min_max(p1, p1);
        bb.merge(p2);
        bb.merge(p3);
        bb
    }

    /// `BoundingBox3Base(It from, It to)`: throws `InvalidArgument` on an empty range.
    pub fn from_points(points: &[P]) -> Result<Self, SlicingError> {
        let Some((first, rest)) = points.split_first() else {
            return Err(SlicingError::InvalidArgument(
                "Empty point set supplied to BoundingBox3Base constructor".into(),
            ));
        };
        let mut bb = Self::new();
        bb.min = *first;
        bb.max = bb.min;
        for p in rest {
            bb.min = bb.min.cwise_min(*p);
            bb.max = bb.max.cwise_max(*p);
        }
        bb.defined = bb.min.x() < bb.max.x() && bb.min.y() < bb.max.y() && bb.min.z() < bb.max.z();
        Ok(bb)
    }

    pub fn reset(&mut self) {
        self.defined = false;
        self.min = P::zero();
        self.max = P::zero();
    }

    /// BBS: 2D footprint polygon. Coordinates are converted to `coord_t` by
    /// truncation, as the upstream assignment `coord_t = double` does.
    pub fn polygon(&self, is_scaled: bool) -> Polygon {
        let scale_factor = 1.0 / (if is_scaled { scaling_factor() } else { 1.0 });
        let c = |v: P::Coord| (P::coord_to_f64(v) * scale_factor) as CoordT;
        Polygon {
            points: vec![
                Point::new(c(self.min.x()), c(self.min.y())),
                Point::new(c(self.max.x()), c(self.min.y())),
                Point::new(c(self.max.x()), c(self.max.y())),
                Point::new(c(self.min.x()), c(self.max.y())),
            ],
        }
    }

    pub fn merge(&mut self, point: P) {
        if self.defined {
            self.min = self.min.cwise_min(point);
            self.max = self.max.cwise_max(point);
        } else {
            self.min = point;
            self.max = point;
            self.defined = true;
        }
    }

    /// `merge(const PointsType&)`: merges `BoundingBox3Base(points)`, which
    /// throws on an empty set upstream.
    pub fn merge_points(&mut self, points: &[P]) -> Result<(), SlicingError> {
        let bb = Self::from_points(points)?;
        self.merge_bbox(&bb);
        Ok(())
    }

    pub fn merge_bbox(&mut self, bb: &Self) {
        debug_assert!(
            bb.defined || bb.min.x() >= bb.max.x() || bb.min.y() >= bb.max.y() || bb.min.z() >= bb.max.z()
        );
        if bb.defined {
            if self.defined {
                self.min = self.min.cwise_min(bb.min);
                self.max = self.max.cwise_max(bb.max);
            } else {
                self.min = bb.min;
                self.max = bb.max;
                self.defined = true;
            }
        }
    }

    pub fn scale(&mut self, factor: f64) {
        self.min = self.min.scaled_by(factor);
        self.max = self.max.scaled_by(factor);
    }

    #[inline]
    pub fn size(&self) -> P {
        self.max.sub(self.min)
    }

    pub fn radius(&self) -> f64 {
        0.5 * self.max.sub(self.min).to_vec3d().norm()
    }

    pub fn translate_xyz(&mut self, x: f64, y: f64, z: f64) {
        debug_assert!(self.defined);
        let v = P::from_xyz_f64(x, y, z);
        self.min = self.min.add(v);
        self.max = self.max.add(v);
    }

    pub fn translate(&mut self, v: P) {
        self.min = self.min.add(v);
        self.max = self.max.add(v);
    }

    pub fn offset(&mut self, delta: f64) {
        let v = P::from_xyz_f64(delta, delta, delta);
        self.min = self.min.sub(v);
        self.max = self.max.add(v);
    }

    pub fn inflated(&self, delta: f64) -> Self {
        let mut out = *self;
        out.offset(delta);
        out
    }

    #[inline]
    pub fn center(&self) -> P {
        self.min.add(self.max).half()
    }

    pub fn max_size(&self) -> f64 {
        let s = self.size();
        let (x, y, z) = (
            P::coord_to_f64(s.x()),
            P::coord_to_f64(s.y()),
            P::coord_to_f64(s.z()),
        );
        x.max(y.max(z))
    }

    #[inline]
    pub fn contains(&self, point: P) -> bool {
        point.x() >= self.min.x()
            && point.x() <= self.max.x()
            && point.y() >= self.min.y()
            && point.y() <= self.max.y()
            && point.z() >= self.min.z()
            && point.z() <= self.max.z()
    }

    #[inline]
    pub fn contains_bbox(&self, other: &Self) -> bool {
        self.contains(other.min) && self.contains(other.max)
    }

    /// Intersects without boundaries.
    #[inline]
    pub fn intersects(&self, other: &Self) -> bool {
        self.min.x() < other.max.x()
            && self.max.x() > other.min.x()
            && self.min.y() < other.max.y()
            && self.max.y() > other.min.y()
            && self.min.z() < other.max.z()
            && self.max.z() > other.min.z()
    }
}

impl BoundingBoxf3 {
    /// `BoundingBoxf3::transformed(const Transform3d&)`.
    pub fn transformed(&self, matrix: &Transform3d) -> BoundingBoxf3 {
        let (min, max) = (self.min, self.max);
        let src = [
            Vec3d::new(min.x, min.y, min.z),
            Vec3d::new(max.x, min.y, min.z),
            Vec3d::new(max.x, max.y, min.z),
            Vec3d::new(min.x, max.y, min.z),
            Vec3d::new(min.x, min.y, max.z),
            Vec3d::new(max.x, min.y, max.z),
            Vec3d::new(max.x, max.y, max.z),
            Vec3d::new(min.x, max.y, max.z),
        ];
        let mut v_min = matrix.apply(src[0]);
        let mut v_max = v_min;
        for p in &src[1..] {
            let d = matrix.apply(*p);
            for j in 0..3 {
                v_min[j] = v_min[j].min(d[j]);
                v_max[j] = v_max[j].max(d[j]);
            }
        }
        BoundingBoxf3::from_min_max(v_min, v_max)
    }
}

// ---------------------------------------------------------------------------
// Free helpers
// ---------------------------------------------------------------------------

/// `empty(const BoundingBoxBase&)`.
#[inline]
pub fn empty<P: BBoxPoint>(bb: &BoundingBoxBase<P>) -> bool {
    !bb.defined || bb.min.x() >= bb.max.x() || bb.min.y() >= bb.max.y()
}

/// `empty(const BoundingBox3Base&)`.
#[inline]
pub fn empty3<P: BBoxPoint3>(bb: &BoundingBox3Base<P>) -> bool {
    !bb.defined || bb.min.x() >= bb.max.x() || bb.min.y() >= bb.max.y() || bb.min.z() >= bb.max.z()
}

/// `scaled(const BoundingBoxf&) -> BoundingBox` (truncating conversion).
pub fn scaled_bbox(bb: &BoundingBoxf) -> BoundingBox {
    let s = scaling_factor();
    BoundingBox::from_min_max(
        Point::new((bb.min.x / s) as CoordT, (bb.min.y / s) as CoordT),
        Point::new((bb.max.x / s) as CoordT, (bb.max.y / s) as CoordT),
    )
}

/// `scaled(const BoundingBoxf3&) -> BoundingBox3Base<Vec3crd>`.
pub fn scaled_bbox3(bb: &BoundingBoxf3) -> BoundingBox3 {
    let s = scaling_factor();
    BoundingBox3::from_min_max(
        Vec3crd::new(
            (bb.min.x / s) as CoordT,
            (bb.min.y / s) as CoordT,
            (bb.min.z / s) as CoordT,
        ),
        Vec3crd::new(
            (bb.max.x / s) as CoordT,
            (bb.max.y / s) as CoordT,
            (bb.max.z / s) as CoordT,
        ),
    )
}

/// `unscaled(const BoundingBox&) -> BoundingBoxf`.
pub fn unscaled_bbox(bb: &BoundingBox) -> BoundingBoxf {
    let s = scaling_factor();
    BoundingBoxf::from_min_max(
        Vec2d::new(bb.min.x as f64 * s, bb.min.y as f64 * s),
        Vec2d::new(bb.max.x as f64 * s, bb.max.y as f64 * s),
    )
}

/// `unscaled(const BoundingBox3&) -> BoundingBoxf3`.
pub fn unscaled_bbox3(bb: &BoundingBox3) -> BoundingBoxf3 {
    let s = scaling_factor();
    BoundingBoxf3::from_min_max(
        Vec3d::new(bb.min.x as f64 * s, bb.min.y as f64 * s, bb.min.z as f64 * s),
        Vec3d::new(bb.max.x as f64 * s, bb.max.y as f64 * s, bb.max.z as f64 * s),
    )
}

/// `cast<Tout>(const BoundingBoxBase<Tin>&)` for the float boxes.
pub fn cast_bbox2<U: Scalar, T: Scalar>(b: &BoundingBoxBase<Vec2<T>>) -> BoundingBoxBase<Vec2<U>>
where
    Vec2<T>: BBoxPoint,
    Vec2<U>: BBoxPoint,
{
    BoundingBoxBase::from_min_max(b.min.cast::<U>(), b.max.cast::<U>())
}

/// `cast<Tout>(const BoundingBox3Base<Tin>&)`.
pub fn cast_bbox3<U: Scalar, T: Scalar>(b: &BoundingBox3Base<Vec3<T>>) -> BoundingBox3Base<Vec3<U>>
where
    Vec3<T>: BBoxPoint3,
    Vec3<U>: BBoxPoint3,
{
    BoundingBox3Base::from_min_max(b.min.cast::<U>(), b.max.cast::<U>())
}

/// `BoundingBox(const Points&)` convenience with the upstream name.
#[inline]
pub fn bounding_box_of(points: &Points) -> BoundingBox {
    BoundingBox::from_points(points)
}

/// Keep `Vec2f` boxes constructible with the same API (`BoundingBoxBase<Vec2f>` upstream).
pub type BoundingBoxf32 = BoundingBoxBase<Vec2f>;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::point::Matrix3d;

    #[test]
    fn bounding_boxes_are_scaled_appropriately() {
        // test_geometry.cpp: "Bounding boxes are scaled appropriately"
        let mut bb = BoundingBox::from_points(&[Point::new(0, 1), Point::new(10, 2), Point::new(20, 2)]);
        bb.scale(2.0);
        assert_eq!(bb.min, Point::new(0, 2));
        assert_eq!(bb.max, Point::new(40, 4));
    }

    #[test]
    fn defined_semantics() {
        // A degenerate (zero area) point set is not "defined" unless the boundary is included.
        let pts = [Point::new(0, 0), Point::new(10, 0)];
        assert!(!BoundingBox::from_points(&pts).defined);
        assert!(BoundingBox::from_points_include_boundary(&pts).defined);
        assert!(empty(&BoundingBox::from_points(&pts)));
        assert!(!BoundingBox::from_points(&[]).defined);
        let bb = BoundingBox::from_min_max(Point::new(0, 0), Point::new(5, 5));
        assert!(bb.defined && !empty(&bb));
    }

    #[test]
    fn merge_contains_overlap_center() {
        let mut bb = BoundingBox::new();
        bb.merge(Point::new(3, 4));
        assert!(bb.defined);
        assert_eq!(bb.min, Point::new(3, 4));
        bb.merge(Point::new(-1, 10));
        assert_eq!(bb.min, Point::new(-1, 4));
        assert_eq!(bb.max, Point::new(3, 10));
        assert_eq!(bb.size(), Point::new(4, 6));
        assert_eq!(bb.center(), Point::new(1, 7));
        assert!(bb.contains(Point::new(0, 5)));
        assert!(!bb.contains(Point::new(4, 5)));
        let other = BoundingBox::from_min_max(Point::new(3, 10), Point::new(8, 12));
        assert!(bb.overlap(&other));
        let far = BoundingBox::from_min_max(Point::new(4, 10), Point::new(8, 12));
        assert!(!bb.overlap(&far));
        let mut merged = bb;
        merged.merge_bbox(&far);
        assert_eq!(merged.max, Point::new(8, 12));
        assert_eq!(bb.vertex(1), Point::new(3, 4));
        assert_eq!(bb.vertex(3), Point::new(-1, 10));
        assert_eq!(bb.polygon().points.len(), 4);
        assert!((bb.area() - 24.0).abs() < 1e-12);
    }

    #[test]
    fn offset_rounds_and_align_to_grid() {
        let mut bb = BoundingBox::from_min_max(Point::new(7, 7), Point::new(13, 13));
        bb.offset(1.5); // Point(double, double) rounds -> 2
        assert_eq!(bb.min, Point::new(5, 5));
        assert_eq!(bb.max, Point::new(15, 15));
        bb.align_to_grid(4);
        assert_eq!(bb.min, Point::new(4, 4));
        let inflated = bb.inflated(-1.0);
        assert_eq!(inflated.min, Point::new(5, 5));
        assert_eq!(inflated.max, Point::new(14, 14));
    }

    #[test]
    fn rotated_and_float_boxes() {
        let bb = BoundingBox::from_min_max(Point::new(0, 0), Point::new(100, 50));
        let r = bb.rotated(std::f64::consts::FRAC_PI_2);
        assert_eq!(r.min, Point::new(-50, 0));
        assert_eq!(r.max, Point::new(0, 100));
        let mut bf = BoundingBoxf::from_points(&[Vec2d::new(1.0, 2.0), Vec2d::new(3.0, 5.0)]);
        assert!(bf.defined);
        bf.offset(0.5);
        assert!((bf.min.x - 0.5).abs() < 1e-12 && (bf.max.y - 5.5).abs() < 1e-12);
        assert!((bf.radius() - 0.5 * (9.0f64 + 16.0).sqrt()).abs() < 1e-12);
        let sb = scaled_bbox(&bf);
        assert_eq!(sb.min, Point::new(500_000, 1_500_000));
        let ub = unscaled_bbox(&sb);
        assert!((ub.max.x - 3.5).abs() < 1e-9);
    }

    #[test]
    fn three_d_boxes() {
        assert!(BoundingBoxf3::from_points(&[]).is_err());
        let bb = BoundingBoxf3::from_points(&[Vec3d::new(0.0, 0.0, 0.0), Vec3d::new(2.0, 4.0, 6.0)]).unwrap();
        assert!(bb.defined);
        assert_eq!(bb.center(), Vec3d::new(1.0, 2.0, 3.0));
        assert_eq!(bb.max_size(), 6.0);
        assert!(bb.contains(Vec3d::new(1.0, 1.0, 1.0)));
        let t = Transform3d {
            linear: Matrix3d::from_rows([0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
            translation: Vec3d::new(10.0, 0.0, 0.0),
        };
        let tb = bb.transformed(&t);
        assert!((tb.min.x - 6.0).abs() < 1e-12 && (tb.max.x - 10.0).abs() < 1e-12);
        assert!((tb.min.y - 0.0).abs() < 1e-12 && (tb.max.y - 2.0).abs() < 1e-12);
        let poly = bb.polygon(true);
        assert_eq!(poly.points[2], Point::new(2_000_000, 4_000_000));
        let b3 = BoundingBox3::from_min_max(Vec3crd::new(0, 0, 0), Vec3crd::new(1, 1, 0));
        assert!(!b3.defined);
        assert!(empty3(&b3));
    }
}
