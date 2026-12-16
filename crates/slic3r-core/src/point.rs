//! Port of libslic3r/Point.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! Upstream builds on Eigen fixed-size vectors. We provide small generic
//! `Vec2<T>` / `Vec3<T>` types with the subset of Eigen operations libslic3r
//! uses, plus the integer `Point` type (scaled coordinates, `i64`).
//!
//! Base types and operators are defined here so that every other module can
//! compile against them. Additional `Point` helpers that need `Line` /
//! `MultiPoint` / `BoundingBox` (`projection_onto`, `ccw(&Line)`,
//! `get_extents`, `ClosestPointInRadiusLookup`) are added by the geometry port.

use crate::libslic3r::{scale_, scaling_factor, unscale, CoordT, EPSILON};
use std::hash::{Hash, Hasher};
use std::ops::{Add, AddAssign, Div, DivAssign, Index, IndexMut, Mul, MulAssign, Neg, Sub, SubAssign};

// ---------------------------------------------------------------------------
// Generic fixed-size vectors (Eigen::Matrix<T, N, 1> subset)
// ---------------------------------------------------------------------------

/// Numeric scalar bound shared by `Vec2`/`Vec3`.
pub trait Scalar:
    Copy
    + PartialOrd
    + PartialEq
    + Default
    + Add<Output = Self>
    + Sub<Output = Self>
    + Mul<Output = Self>
    + Div<Output = Self>
    + Neg<Output = Self>
    + AddAssign
    + SubAssign
    + MulAssign
    + DivAssign
    + std::fmt::Debug
{
    fn zero() -> Self;
    fn one() -> Self;
    fn to_f64(self) -> f64;
    fn from_f64(v: f64) -> Self;
    fn abs(self) -> Self;
}

macro_rules! impl_scalar_float {
    ($t:ty) => {
        impl Scalar for $t {
            #[inline]
            fn zero() -> Self {
                0.0
            }
            #[inline]
            fn one() -> Self {
                1.0
            }
            #[inline]
            fn to_f64(self) -> f64 {
                self as f64
            }
            #[inline]
            fn from_f64(v: f64) -> Self {
                v as $t
            }
            #[inline]
            fn abs(self) -> Self {
                <$t>::abs(self)
            }
        }
    };
}
macro_rules! impl_scalar_int {
    ($t:ty) => {
        impl Scalar for $t {
            #[inline]
            fn zero() -> Self {
                0
            }
            #[inline]
            fn one() -> Self {
                1
            }
            #[inline]
            fn to_f64(self) -> f64 {
                self as f64
            }
            /// Eigen `cast<int>()` truncates toward zero, as does `as`.
            #[inline]
            fn from_f64(v: f64) -> Self {
                v as $t
            }
            #[inline]
            fn abs(self) -> Self {
                <$t>::abs(self)
            }
        }
    };
}
impl_scalar_float!(f32);
impl_scalar_float!(f64);
impl_scalar_int!(i32);
impl_scalar_int!(i64);

#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[repr(C)]
pub struct Vec2<T> {
    pub x: T,
    pub y: T,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[repr(C)]
pub struct Vec3<T> {
    pub x: T,
    pub y: T,
    pub z: T,
}

pub type Vec2d = Vec2<f64>;
pub type Vec3d = Vec3<f64>;
pub type Vec2f = Vec2<f32>;
pub type Vec3f = Vec3<f32>;
pub type Vec2crd = Vec2<CoordT>;
pub type Vec3crd = Vec3<CoordT>;
pub type Vec2i32 = Vec2<i32>;
pub type Vec3i32 = Vec3<i32>;
pub type Vec2i64 = Vec2<i64>;
pub type Vec3i64 = Vec3<i64>;

pub type Pointfs = Vec<Vec2d>;
pub type Vec2ds = Vec<Vec2d>;
pub type Pointf3s = Vec<Vec3d>;
pub type Points3 = Vec<Vec3crd>;

impl<T: Scalar> Vec2<T> {
    #[inline]
    pub const fn new(x: T, y: T) -> Self {
        Self { x, y }
    }
    #[inline]
    pub fn zero() -> Self {
        Self {
            x: T::zero(),
            y: T::zero(),
        }
    }
    #[inline]
    pub fn dot(self, o: Self) -> T {
        self.x * o.x + self.y * o.y
    }
    #[inline]
    pub fn squared_norm(self) -> T {
        self.dot(self)
    }
    #[inline]
    pub fn norm(self) -> f64 {
        self.squared_norm().to_f64().sqrt()
    }
    #[inline]
    pub fn cast<U: Scalar>(self) -> Vec2<U> {
        Vec2 {
            x: U::from_f64(self.x.to_f64()),
            y: U::from_f64(self.y.to_f64()),
        }
    }
    #[inline]
    pub fn cwise_abs(self) -> Self {
        Self {
            x: self.x.abs(),
            y: self.y.abs(),
        }
    }
    #[inline]
    pub fn cwise_min(self, o: Self) -> Self {
        Self {
            x: if o.x < self.x { o.x } else { self.x },
            y: if o.y < self.y { o.y } else { self.y },
        }
    }
    #[inline]
    pub fn cwise_max(self, o: Self) -> Self {
        Self {
            x: if o.x > self.x { o.x } else { self.x },
            y: if o.y > self.y { o.y } else { self.y },
        }
    }
    #[inline]
    pub fn cwise_product(self, o: Self) -> Self {
        Self {
            x: self.x * o.x,
            y: self.y * o.y,
        }
    }
    #[inline]
    pub fn min_coeff(self) -> T {
        if self.y < self.x {
            self.y
        } else {
            self.x
        }
    }
    #[inline]
    pub fn max_coeff(self) -> T {
        if self.y > self.x {
            self.y
        } else {
            self.x
        }
    }
    #[inline]
    pub fn is_zero(self) -> bool {
        self.x == T::zero() && self.y == T::zero()
    }
    /// `to_3d(pt, z)`.
    #[inline]
    pub fn to_3d(self, z: T) -> Vec3<T> {
        Vec3 {
            x: self.x,
            y: self.y,
            z,
        }
    }
}

impl Vec2<f64> {
    #[inline]
    pub fn normalized(self) -> Self {
        let n = self.norm();
        if n == 0.0 {
            self
        } else {
            self / n
        }
    }
    #[inline]
    pub fn normalize(&mut self) {
        *self = self.normalized();
    }
}
impl Vec2<f32> {
    #[inline]
    pub fn normalized(self) -> Self {
        let n = self.norm() as f32;
        if n == 0.0 {
            self
        } else {
            self / n
        }
    }
    #[inline]
    pub fn normalize(&mut self) {
        *self = self.normalized();
    }
}

impl<T: Scalar> Vec3<T> {
    #[inline]
    pub const fn new(x: T, y: T, z: T) -> Self {
        Self { x, y, z }
    }
    #[inline]
    pub fn zero() -> Self {
        Self {
            x: T::zero(),
            y: T::zero(),
            z: T::zero(),
        }
    }
    #[inline]
    pub fn dot(self, o: Self) -> T {
        self.x * o.x + self.y * o.y + self.z * o.z
    }
    #[inline]
    pub fn cross(self, o: Self) -> Self {
        Self {
            x: self.y * o.z - self.z * o.y,
            y: self.z * o.x - self.x * o.z,
            z: self.x * o.y - self.y * o.x,
        }
    }
    #[inline]
    pub fn squared_norm(self) -> T {
        self.dot(self)
    }
    #[inline]
    pub fn norm(self) -> f64 {
        self.squared_norm().to_f64().sqrt()
    }
    #[inline]
    pub fn cast<U: Scalar>(self) -> Vec3<U> {
        Vec3 {
            x: U::from_f64(self.x.to_f64()),
            y: U::from_f64(self.y.to_f64()),
            z: U::from_f64(self.z.to_f64()),
        }
    }
    #[inline]
    pub fn cwise_abs(self) -> Self {
        Self {
            x: self.x.abs(),
            y: self.y.abs(),
            z: self.z.abs(),
        }
    }
    #[inline]
    pub fn cwise_min(self, o: Self) -> Self {
        Self {
            x: if o.x < self.x { o.x } else { self.x },
            y: if o.y < self.y { o.y } else { self.y },
            z: if o.z < self.z { o.z } else { self.z },
        }
    }
    #[inline]
    pub fn cwise_max(self, o: Self) -> Self {
        Self {
            x: if o.x > self.x { o.x } else { self.x },
            y: if o.y > self.y { o.y } else { self.y },
            z: if o.z > self.z { o.z } else { self.z },
        }
    }
    #[inline]
    pub fn cwise_product(self, o: Self) -> Self {
        Self {
            x: self.x * o.x,
            y: self.y * o.y,
            z: self.z * o.z,
        }
    }
    #[inline]
    pub fn min_coeff(self) -> T {
        let m = if self.y < self.x { self.y } else { self.x };
        if self.z < m {
            self.z
        } else {
            m
        }
    }
    #[inline]
    pub fn max_coeff(self) -> T {
        let m = if self.y > self.x { self.y } else { self.x };
        if self.z > m {
            self.z
        } else {
            m
        }
    }
    /// `to_2d(pt)`: drop z.
    #[inline]
    pub fn to_2d(self) -> Vec2<T> {
        Vec2 { x: self.x, y: self.y }
    }
    #[inline]
    pub fn is_zero(self) -> bool {
        self.x == T::zero() && self.y == T::zero() && self.z == T::zero()
    }
}

impl Vec3<f64> {
    #[inline]
    pub fn normalized(self) -> Self {
        let n = self.norm();
        if n == 0.0 {
            self
        } else {
            self / n
        }
    }
    #[inline]
    pub fn normalize(&mut self) {
        *self = self.normalized();
    }
    pub const UNIT_X: Vec3d = Vec3d::new(1.0, 0.0, 0.0);
    pub const UNIT_Y: Vec3d = Vec3d::new(0.0, 1.0, 0.0);
    pub const UNIT_Z: Vec3d = Vec3d::new(0.0, 0.0, 1.0);
}
impl Vec3<f32> {
    #[inline]
    pub fn normalized(self) -> Self {
        let n = self.norm() as f32;
        if n == 0.0 {
            self
        } else {
            self / n
        }
    }
    #[inline]
    pub fn normalize(&mut self) {
        *self = self.normalized();
    }
}

macro_rules! impl_vec_ops {
    ($V:ident { $($f:ident),+ }) => {
        impl<T: Scalar> Add for $V<T> {
            type Output = Self;
            #[inline]
            fn add(self, o: Self) -> Self { $V { $($f: self.$f + o.$f),+ } }
        }
        impl<T: Scalar> Sub for $V<T> {
            type Output = Self;
            #[inline]
            fn sub(self, o: Self) -> Self { $V { $($f: self.$f - o.$f),+ } }
        }
        impl<T: Scalar> Neg for $V<T> {
            type Output = Self;
            #[inline]
            fn neg(self) -> Self { $V { $($f: -self.$f),+ } }
        }
        impl<T: Scalar> Mul<T> for $V<T> {
            type Output = Self;
            #[inline]
            fn mul(self, s: T) -> Self { $V { $($f: self.$f * s),+ } }
        }
        impl<T: Scalar> Div<T> for $V<T> {
            type Output = Self;
            #[inline]
            fn div(self, s: T) -> Self { $V { $($f: self.$f / s),+ } }
        }
        impl<T: Scalar> AddAssign for $V<T> {
            #[inline]
            fn add_assign(&mut self, o: Self) { $(self.$f += o.$f;)+ }
        }
        impl<T: Scalar> SubAssign for $V<T> {
            #[inline]
            fn sub_assign(&mut self, o: Self) { $(self.$f -= o.$f;)+ }
        }
        impl<T: Scalar> MulAssign<T> for $V<T> {
            #[inline]
            fn mul_assign(&mut self, s: T) { $(self.$f *= s;)+ }
        }
        impl<T: Scalar> DivAssign<T> for $V<T> {
            #[inline]
            fn div_assign(&mut self, s: T) { $(self.$f /= s;)+ }
        }
        impl Mul<$V<f64>> for f64 {
            type Output = $V<f64>;
            #[inline]
            fn mul(self, v: $V<f64>) -> $V<f64> { $V { $($f: self * v.$f),+ } }
        }
        impl Mul<$V<f32>> for f32 {
            type Output = $V<f32>;
            #[inline]
            fn mul(self, v: $V<f32>) -> $V<f32> { $V { $($f: self * v.$f),+ } }
        }
    };
}
impl_vec_ops!(Vec2 { x, y });
impl_vec_ops!(Vec3 { x, y, z });

impl<T> Index<usize> for Vec2<T> {
    type Output = T;
    #[inline]
    fn index(&self, i: usize) -> &T {
        match i {
            0 => &self.x,
            1 => &self.y,
            _ => panic!("Vec2 index out of range"),
        }
    }
}
impl<T> IndexMut<usize> for Vec2<T> {
    #[inline]
    fn index_mut(&mut self, i: usize) -> &mut T {
        match i {
            0 => &mut self.x,
            1 => &mut self.y,
            _ => panic!("Vec2 index out of range"),
        }
    }
}
impl<T> Index<usize> for Vec3<T> {
    type Output = T;
    #[inline]
    fn index(&self, i: usize) -> &T {
        match i {
            0 => &self.x,
            1 => &self.y,
            2 => &self.z,
            _ => panic!("Vec3 index out of range"),
        }
    }
}
impl<T> IndexMut<usize> for Vec3<T> {
    #[inline]
    fn index_mut(&mut self, i: usize) -> &mut T {
        match i {
            0 => &mut self.x,
            1 => &mut self.y,
            2 => &mut self.z,
            _ => panic!("Vec3 index out of range"),
        }
    }
}

impl<T> From<[T; 2]> for Vec2<T> {
    #[inline]
    fn from(a: [T; 2]) -> Self {
        let [x, y] = a;
        Vec2 { x, y }
    }
}
impl<T> From<[T; 3]> for Vec3<T> {
    #[inline]
    fn from(a: [T; 3]) -> Self {
        let [x, y, z] = a;
        Vec3 { x, y, z }
    }
}

/// Lexicographic ordering used upstream for `Vec2d` and `Point` (`operator<`).
#[inline]
pub fn vec2_less<T: Scalar>(l: Vec2<T>, r: Vec2<T>) -> bool {
    l.x < r.x || (l.x == r.x && l.y < r.y)
}

/// `cross2(v1, v2)`: 2D cross product (z of the 3D cross).
#[inline]
pub fn cross2<T: Scalar>(v1: Vec2<T>, v2: Vec2<T>) -> T {
    v1.x * v2.y - v1.y * v2.x
}

/// `perp(v)`: rotate 90 degrees counter-clockwise.
#[inline]
pub fn perp<T: Scalar>(v: Vec2<T>) -> Vec2<T> {
    Vec2 { x: -v.y, y: v.x }
}

/// `angle(v1, v2)`: signed angle from v1 to v2 in radians.
#[inline]
pub fn angle<T: Scalar>(v1: Vec2<T>, v2: Vec2<T>) -> f64 {
    let v1d: Vec2d = v1.cast();
    let v2d: Vec2d = v2.cast();
    cross2(v1d, v2d).atan2(v1d.dot(v2d))
}

#[inline]
pub fn unscale_vec2(pt: Vec2crd) -> Vec2d {
    Vec2d::new(unscale(pt.x), unscale(pt.y))
}
#[inline]
pub fn unscale_vec3(pt: Vec3crd) -> Vec3d {
    Vec3d::new(unscale(pt.x), unscale(pt.y), unscale(pt.z))
}
#[inline]
pub fn unscale_vec2d(pt: Vec2d) -> Vec2d {
    Vec2d::new(pt.x * scaling_factor(), pt.y * scaling_factor())
}
#[inline]
pub fn unscale_vec3d(pt: Vec3d) -> Vec3d {
    let s = scaling_factor();
    Vec3d::new(pt.x * s, pt.y * s, pt.z * s)
}

/// `scaled<coord_t>(Vec2d)`: `(v / SCALING_FACTOR).cast<coord_t>()` (truncation).
#[inline]
pub fn scaled_vec2(v: Vec2d) -> Vec2crd {
    let s = scaling_factor();
    Vec2crd::new((v.x / s) as CoordT, (v.y / s) as CoordT)
}
#[inline]
pub fn scaled_vec3(v: Vec3d) -> Vec3crd {
    let s = scaling_factor();
    Vec3crd::new((v.x / s) as CoordT, (v.y / s) as CoordT, (v.z / s) as CoordT)
}
#[inline]
pub fn unscaled_vec2(v: Vec2crd) -> Vec2d {
    unscale_vec2(v)
}
#[inline]
pub fn unscaled_vec3(v: Vec3crd) -> Vec3d {
    unscale_vec3(v)
}

#[inline]
pub fn is_approx_vec2d(p1: Vec2d, p2: Vec2d, epsilon: f64) -> bool {
    let d = (p2 - p1).cwise_abs();
    d.x < epsilon && d.y < epsilon
}
#[inline]
pub fn is_approx_vec2f(p1: Vec2f, p2: Vec2f, epsilon: f32) -> bool {
    let d = (p2 - p1).cwise_abs();
    d.x < epsilon && d.y < epsilon
}
#[inline]
pub fn is_approx_vec3d(p1: Vec3d, p2: Vec3d, epsilon: f64) -> bool {
    let d = (p2 - p1).cwise_abs();
    d.x < epsilon && d.y < epsilon && d.z < epsilon
}
#[inline]
pub fn is_approx_vec3f(p1: Vec3f, p2: Vec3f, epsilon: f32) -> bool {
    let d = (p2 - p1).cwise_abs();
    d.x < epsilon && d.y < epsilon && d.z < epsilon
}

// ---------------------------------------------------------------------------
// Point: integer (scaled) 2D point
// ---------------------------------------------------------------------------

/// `Slic3r::Point`: scaled integer coordinates. Upstream derives from `Vec2crd`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(C)]
pub struct Point {
    pub x: CoordT,
    pub y: CoordT,
}

pub type Points = Vec<Point>;
pub type VecOfPoints = Vec<Points>;

impl Point {
    #[inline]
    pub const fn new(x: CoordT, y: CoordT) -> Self {
        Point { x, y }
    }
    /// `Point(double x, double y)`: rounds half away from zero (`std::round`).
    #[inline]
    pub fn from_f64(x: f64, y: f64) -> Self {
        Point {
            x: x.round() as CoordT,
            y: y.round() as CoordT,
        }
    }
    /// `explicit Point(const Vec2d&)`.
    #[inline]
    pub fn from_vec2d(v: Vec2d) -> Self {
        Self::from_f64(v.x, v.y)
    }
    /// `Point::new_scale(x, y)`: millimetres to scaled, truncating (`coord_t(scale_(x))`).
    #[inline]
    pub fn new_scale(x: f64, y: f64) -> Self {
        Point {
            x: scale_(x) as CoordT,
            y: scale_(y) as CoordT,
        }
    }
    #[inline]
    pub fn new_scale_vec(v: Vec2d) -> Self {
        Self::new_scale(v.x, v.y)
    }
    #[inline]
    pub fn as_vec2crd(self) -> Vec2crd {
        Vec2crd::new(self.x, self.y)
    }
    #[inline]
    pub fn cast<U: Scalar>(self) -> Vec2<U> {
        Vec2 {
            x: U::from_f64(self.x as f64),
            y: U::from_f64(self.y as f64),
        }
    }
    #[inline]
    pub fn to_vec2d(self) -> Vec2d {
        Vec2d::new(self.x as f64, self.y as f64)
    }
    #[inline]
    pub fn cwise_abs(self) -> Self {
        Point {
            x: self.x.abs(),
            y: self.y.abs(),
        }
    }
    #[inline]
    pub fn cwise_min(self, o: Self) -> Self {
        Point {
            x: self.x.min(o.x),
            y: self.y.min(o.y),
        }
    }
    #[inline]
    pub fn cwise_max(self, o: Self) -> Self {
        Point {
            x: self.x.max(o.x),
            y: self.y.max(o.y),
        }
    }
    #[inline]
    pub fn dot(self, o: Self) -> CoordT {
        self.x * o.x + self.y * o.y
    }
    #[inline]
    pub fn squared_norm(self) -> CoordT {
        self.x * self.x + self.y * self.y
    }
    #[inline]
    pub fn norm(self) -> f64 {
        (self.squared_norm() as f64).sqrt()
    }
    #[inline]
    pub fn is_zero(self) -> bool {
        self.x == 0 && self.y == 0
    }

    #[inline]
    pub fn rotate(&mut self, angle: f64) {
        self.rotate_cs(angle.cos(), angle.sin());
    }
    #[inline]
    pub fn rotate_cs(&mut self, cos_a: f64, sin_a: f64) {
        let cur_x = self.x as f64;
        let cur_y = self.y as f64;
        self.x = (cos_a * cur_x - sin_a * cur_y).round() as CoordT;
        self.y = (cos_a * cur_y + sin_a * cur_x).round() as CoordT;
    }
    /// `Point::rotate(double angle, const Point &center)` (Point.cpp).
    pub fn rotate_about(&mut self, angle: f64, center: Point) {
        let cur_x = self.x as f64;
        let cur_y = self.y as f64;
        let s = angle.sin();
        let c = angle.cos();
        let dx = cur_x - center.x as f64;
        let dy = cur_y - center.y as f64;
        self.x = (center.x as f64 + c * dx - s * dy).round() as CoordT;
        self.y = (center.y as f64 + c * dy + s * dx).round() as CoordT;
    }
    #[inline]
    pub fn rotated(self, angle: f64) -> Self {
        let mut r = self;
        r.rotate(angle);
        r
    }
    #[inline]
    pub fn rotated_cs(self, cos_a: f64, sin_a: f64) -> Self {
        let mut r = self;
        r.rotate_cs(cos_a, sin_a);
        r
    }
    #[inline]
    pub fn rotated_about(self, angle: f64, center: Point) -> Self {
        let mut r = self;
        r.rotate_about(angle, center);
        r
    }
    #[inline]
    pub fn rotate_90_degree_ccw(self) -> Self {
        Point {
            x: -self.y,
            y: self.x,
        }
    }

    /// `Point::nearest_point_index(const Points&)` (Point.cpp): index of the closest
    /// point, using an early-out on the axis-distance bound like upstream.
    pub fn nearest_point_index(&self, points: &[Point]) -> Option<usize> {
        let mut idx: Option<usize> = None;
        let mut distance: f64 = -1.0;
        for (i, p) in points.iter().enumerate() {
            let dx = (self.x - p.x).abs() as f64;
            if distance != -1.0 && dx > distance {
                continue;
            }
            let dy = (self.y - p.y).abs() as f64;
            if distance != -1.0 && dy > distance {
                continue;
            }
            let d = (dx * dx + dy * dy).sqrt();
            if distance == -1.0 || d < distance {
                idx = Some(i);
                distance = d;
            }
        }
        idx
    }
    pub fn nearest_point(&self, points: &[Point]) -> Option<Point> {
        self.nearest_point_index(points).map(|i| points[i])
    }

    /// `Point::ccw(p1, p2)`: positive if `p1 -> p2 -> self` turns counter-clockwise.
    #[inline]
    pub fn ccw(&self, p1: Point, p2: Point) -> f64 {
        let dx1 = (p2.x - p1.x) as f64;
        let dy1 = (p2.y - p1.y) as f64;
        let dx2 = (self.x - p1.x) as f64;
        let dy2 = (self.y - p1.y) as f64;
        dx1 * dy2 - dy1 * dx2
    }

    /// `Point::ccw_angle(p1, p2)`: angle at `self` between `p1` and `p2`, in `[0, 2pi)`.
    pub fn ccw_angle(&self, p1: Point, p2: Point) -> f64 {
        let angle1 = ((self.y - p1.y) as f64).atan2((self.x - p1.x) as f64);
        let angle2 = ((self.y - p2.y) as f64).atan2((self.x - p2.x) as f64);
        let a = angle2 - angle1;
        if a >= 0.0 {
            a
        } else {
            a + 2.0 * std::f64::consts::PI
        }
    }

    #[inline]
    pub fn distance_to(&self, p: Point) -> f64 {
        (p - *self).cast::<f64>().norm()
    }
    #[inline]
    pub fn distance_to_squared(&self, p: Point) -> f64 {
        (p - *self).cast::<f64>().squared_norm()
    }
}

impl Add for Point {
    type Output = Point;
    #[inline]
    fn add(self, o: Point) -> Point {
        Point {
            x: self.x + o.x,
            y: self.y + o.y,
        }
    }
}
impl Sub for Point {
    type Output = Point;
    #[inline]
    fn sub(self, o: Point) -> Point {
        Point {
            x: self.x - o.x,
            y: self.y - o.y,
        }
    }
}
impl Neg for Point {
    type Output = Point;
    #[inline]
    fn neg(self) -> Point {
        Point {
            x: -self.x,
            y: -self.y,
        }
    }
}
impl AddAssign for Point {
    #[inline]
    fn add_assign(&mut self, o: Point) {
        self.x += o.x;
        self.y += o.y;
    }
}
impl SubAssign for Point {
    #[inline]
    fn sub_assign(&mut self, o: Point) {
        self.x -= o.x;
        self.y -= o.y;
    }
}
/// `Point * double` truncates (`coord_t(x * rhs)`), unlike the rounding constructor.
impl Mul<f64> for Point {
    type Output = Point;
    #[inline]
    fn mul(self, r: f64) -> Point {
        Point {
            x: (self.x as f64 * r) as CoordT,
            y: (self.y as f64 * r) as CoordT,
        }
    }
}
impl MulAssign<f64> for Point {
    #[inline]
    fn mul_assign(&mut self, r: f64) {
        self.x = (self.x as f64 * r) as CoordT;
        self.y = (self.y as f64 * r) as CoordT;
    }
}
impl Mul<CoordT> for Point {
    type Output = Point;
    #[inline]
    fn mul(self, r: CoordT) -> Point {
        Point {
            x: self.x * r,
            y: self.y * r,
        }
    }
}
impl Div<CoordT> for Point {
    type Output = Point;
    #[inline]
    fn div(self, r: CoordT) -> Point {
        Point {
            x: self.x / r,
            y: self.y / r,
        }
    }
}
impl Index<usize> for Point {
    type Output = CoordT;
    #[inline]
    fn index(&self, i: usize) -> &CoordT {
        match i {
            0 => &self.x,
            1 => &self.y,
            _ => panic!("Point index out of range"),
        }
    }
}
impl IndexMut<usize> for Point {
    #[inline]
    fn index_mut(&mut self, i: usize) -> &mut CoordT {
        match i {
            0 => &mut self.x,
            1 => &mut self.y,
            _ => panic!("Point index out of range"),
        }
    }
}
impl From<Vec2crd> for Point {
    #[inline]
    fn from(v: Vec2crd) -> Self {
        Point { x: v.x, y: v.y }
    }
}
impl From<Point> for Vec2crd {
    #[inline]
    fn from(p: Point) -> Self {
        Vec2crd { x: p.x, y: p.y }
    }
}
impl From<(CoordT, CoordT)> for Point {
    #[inline]
    fn from((x, y): (CoordT, CoordT)) -> Self {
        Point { x, y }
    }
}

/// Lexicographic `operator<`.
impl PartialOrd for Point {
    #[inline]
    fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Point {
    #[inline]
    fn cmp(&self, o: &Self) -> std::cmp::Ordering {
        self.x.cmp(&o.x).then(self.y.cmp(&o.y))
    }
}

/// `PointHash`: `coord_t((89 * 31 + x) * 31 + y)`.
impl Hash for Point {
    #[inline]
    fn hash<H: Hasher>(&self, state: &mut H) {
        let h = (89i64 * 31 + self.x).wrapping_mul(31).wrapping_add(self.y);
        state.write_i64(h);
    }
}

impl std::fmt::Display for Point {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{},{}", unscale(self.x), unscale(self.y))
    }
}

#[inline]
pub fn is_approx_point(p1: Point, p2: Point, epsilon: CoordT) -> bool {
    let d = (p2 - p1).cwise_abs();
    d.x < epsilon && d.y < epsilon
}
#[inline]
pub fn is_approx_point_default(p1: Point, p2: Point) -> bool {
    is_approx_point(p1, p2, crate::libslic3r::scaled_epsilon() as CoordT)
}

/// `lerp(a, b, t)` for points: `((1-t)*a + t*b).cast<coord_t>()` (truncation).
#[inline]
pub fn lerp_point(a: Point, b: Point, t: f64) -> Point {
    debug_assert!((-EPSILON..=1.0 + EPSILON).contains(&t));
    let v = a.cast::<f64>() * (1.0 - t) + b.cast::<f64>() * t;
    Point {
        x: v.x as CoordT,
        y: v.y as CoordT,
    }
}

/// `has_duplicate_points(Points&&)`: sort and look for equal neighbours.
pub fn has_duplicate_points(pts: &[Point]) -> bool {
    let mut cpy = pts.to_vec();
    cpy.sort();
    cpy.windows(2).any(|w| w[0] == w[1])
}
#[inline]
pub fn has_duplicate_successive_points(pts: &[Point]) -> bool {
    pts.windows(2).any(|w| w[0] == w[1])
}
#[inline]
pub fn has_duplicate_successive_points_closed(pts: &[Point]) -> bool {
    has_duplicate_successive_points(pts) || (pts.len() >= 2 && pts[0] == pts[pts.len() - 1])
}

/// `collect_duplicates(Points)`: sorted unique list of points that occur more than once.
pub fn collect_duplicates(mut pts: Points) -> Points {
    pts.sort();
    let mut out = Points::new();
    let mut i = 0;
    while i < pts.len() {
        let mut j = i + 1;
        while j < pts.len() && pts[j] == pts[i] {
            j += 1;
        }
        if j - i > 1 {
            out.push(pts[i]);
        }
        i = j;
    }
    out
}

/// `shorter_then(p0, len)`: true if |p0| <= len, with a cheap bounding pre-check.
#[inline]
pub fn shorter_then(p0: Point, len: CoordT) -> bool {
    if p0.x > len || p0.x < -len {
        return false;
    }
    if p0.y > len || p0.y < -len {
        return false;
    }
    (p0.x as i128 * p0.x as i128 + p0.y as i128 * p0.y as i128) <= (len as i128 * len as i128)
}

/// `int128::orient` / `int128::cross`: exact orientation tests on i64 coordinates.
pub mod int128 {
    use super::Vec2crd;
    #[inline]
    pub fn cross(v1: Vec2crd, v2: Vec2crd) -> i32 {
        let c = v1.x as i128 * v2.y as i128 - v1.y as i128 * v2.x as i128;
        if c > 0 {
            1
        } else if c < 0 {
            -1
        } else {
            0
        }
    }
    #[inline]
    pub fn orient(p1: Vec2crd, p2: Vec2crd, p3: Vec2crd) -> i32 {
        cross(p2 - p1, p3 - p2)
    }
}

/// `align_to_grid(coord, spacing)`: largest multiple of `spacing` not above `coord`.
#[inline]
pub fn align_to_grid(coord: CoordT, spacing: CoordT) -> CoordT {
    let aligned = if coord < 0 {
        ((coord - spacing + 1) / spacing) * spacing
    } else {
        (coord / spacing) * spacing
    };
    debug_assert!(aligned <= coord);
    aligned
}
#[inline]
pub fn align_to_grid_base(coord: CoordT, spacing: CoordT, base: CoordT) -> CoordT {
    base + align_to_grid(coord - base, spacing)
}
#[inline]
pub fn align_point_to_grid(coord: Point, spacing: Point) -> Point {
    Point::new(
        align_to_grid(coord.x, spacing.x),
        align_to_grid(coord.y, spacing.y),
    )
}
#[inline]
pub fn align_point_to_grid_base(coord: Point, spacing: Point, base: Point) -> Point {
    Point::new(
        align_to_grid_base(coord.x, spacing.x, base.x),
        align_to_grid_base(coord.y, spacing.y, base.y),
    )
}

// ---------------------------------------------------------------------------
// Small dense matrices / affine transforms (Eigen::Matrix3d, Eigen::Transform3d subset)
// ---------------------------------------------------------------------------

/// Row-major 3x3 matrix of f64 (`Matrix3d`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Matrix3d {
    pub m: [[f64; 3]; 3],
}

impl Default for Matrix3d {
    fn default() -> Self {
        Self::identity()
    }
}

impl Matrix3d {
    pub const fn identity() -> Self {
        Matrix3d {
            m: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        }
    }
    pub fn from_rows(r0: [f64; 3], r1: [f64; 3], r2: [f64; 3]) -> Self {
        Matrix3d { m: [r0, r1, r2] }
    }
    #[inline]
    pub fn col(&self, c: usize) -> Vec3d {
        Vec3d::new(self.m[0][c], self.m[1][c], self.m[2][c])
    }
    #[inline]
    pub fn row(&self, r: usize) -> Vec3d {
        Vec3d::new(self.m[r][0], self.m[r][1], self.m[r][2])
    }
    pub fn determinant(&self) -> f64 {
        let m = &self.m;
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    }
    pub fn transpose(&self) -> Self {
        let m = &self.m;
        Matrix3d {
            m: [
                [m[0][0], m[1][0], m[2][0]],
                [m[0][1], m[1][1], m[2][1]],
                [m[0][2], m[1][2], m[2][2]],
            ],
        }
    }
    pub fn inverse(&self) -> Self {
        let m = &self.m;
        let det = self.determinant();
        let inv = 1.0 / det;
        Matrix3d {
            m: [
                [
                    (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * inv,
                    (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inv,
                    (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv,
                ],
                [
                    (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * inv,
                    (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv,
                    (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inv,
                ],
                [
                    (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * inv,
                    (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inv,
                    (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv,
                ],
            ],
        }
    }
}

impl Mul<Vec3d> for Matrix3d {
    type Output = Vec3d;
    #[inline]
    fn mul(self, v: Vec3d) -> Vec3d {
        Vec3d::new(self.row(0).dot(v), self.row(1).dot(v), self.row(2).dot(v))
    }
}
impl Mul<Matrix3d> for Matrix3d {
    type Output = Matrix3d;
    fn mul(self, o: Matrix3d) -> Matrix3d {
        let mut r = [[0.0; 3]; 3];
        for (i, row) in r.iter_mut().enumerate() {
            for (j, cell) in row.iter_mut().enumerate() {
                *cell = self.m[i][0] * o.m[0][j] + self.m[i][1] * o.m[1][j] + self.m[i][2] * o.m[2][j];
            }
        }
        Matrix3d { m: r }
    }
}

/// Affine 3D transform (`Transform3d`): linear 3x3 part plus translation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Transform3d {
    pub linear: Matrix3d,
    pub translation: Vec3d,
}

impl Default for Transform3d {
    fn default() -> Self {
        Self::identity()
    }
}

impl Transform3d {
    pub const fn identity() -> Self {
        Transform3d {
            linear: Matrix3d::identity(),
            translation: Vec3d::new(0.0, 0.0, 0.0),
        }
    }
    pub fn from_translation(t: Vec3d) -> Self {
        Transform3d {
            linear: Matrix3d::identity(),
            translation: t,
        }
    }
    pub fn from_linear(l: Matrix3d) -> Self {
        Transform3d {
            linear: l,
            translation: Vec3d::zero(),
        }
    }
    /// Apply to a point (rotation/scale + translation).
    #[inline]
    pub fn apply(&self, v: Vec3d) -> Vec3d {
        self.linear * v + self.translation
    }
    /// Apply the linear part only (direction vectors).
    #[inline]
    pub fn apply_linear(&self, v: Vec3d) -> Vec3d {
        self.linear * v
    }
    pub fn inverse(&self) -> Self {
        let li = self.linear.inverse();
        Transform3d {
            linear: li,
            translation: -(li * self.translation),
        }
    }
    /// 4x4 row-major matrix, as `Transform3d::matrix()` would expose.
    pub fn matrix(&self) -> [[f64; 4]; 4] {
        let l = &self.linear.m;
        let t = self.translation;
        [
            [l[0][0], l[0][1], l[0][2], t.x],
            [l[1][0], l[1][1], l[1][2], t.y],
            [l[2][0], l[2][1], l[2][2], t.z],
            [0.0, 0.0, 0.0, 1.0],
        ]
    }
}

impl Mul<Transform3d> for Transform3d {
    type Output = Transform3d;
    /// `a * b` applies `b` first, then `a`.
    fn mul(self, b: Transform3d) -> Transform3d {
        Transform3d {
            linear: self.linear * b.linear,
            translation: self.linear * b.translation + self.translation,
        }
    }
}
impl Mul<Vec3d> for Transform3d {
    type Output = Vec3d;
    #[inline]
    fn mul(self, v: Vec3d) -> Vec3d {
        self.apply(v)
    }
}

/// `has_reflection(transform)`: negative determinant of the linear part.
#[inline]
pub fn has_reflection(t: &Transform3d) -> bool {
    t.linear.determinant() < 0.0
}

/// `transform(points, t)` for `Vec3f`.
pub fn transform_vec3f(points: &[Vec3f], t: &Transform3d) -> Vec<Vec3f> {
    points
        .iter()
        .map(|p| t.apply(p.cast::<f64>()).cast::<f32>())
        .collect()
}
/// `transform(points, t)` for `Vec3d`.
pub fn transform_vec3d(points: &[Vec3d], t: &Transform3d) -> Vec<Vec3d> {
    points.iter().map(|p| t.apply(*p)).collect()
}

// ---------------------------------------------------------------------------
// Point projections and extents (Point.cpp remainder)
// ---------------------------------------------------------------------------

impl Point {
    /// `Point::ccw(const Line &line)`.
    #[inline]
    pub fn ccw_line(&self, line: &crate::line::Line) -> f64 {
        self.ccw(line.a, line.b)
    }

    /// `Point::projection_onto(const Line &line)`.
    ///
    /// Ported from VisiLibity by Karl J. Obermeyer (upstream comment).
    pub fn projection_onto_line(&self, line: &crate::line::Line) -> Point {
        if line.a == line.b {
            return line.a;
        }
        let lx = (line.b.x - line.a.x) as f64;
        let ly = (line.b.y - line.a.y) as f64;
        let theta = ((line.b.x - self.x) as f64 * lx + (line.b.y - self.y) as f64 * ly)
            / (crate::libslic3r::sqr(lx) + crate::libslic3r::sqr(ly));
        if (0.0..=1.0).contains(&theta) {
            // `(theta * a + (1 - theta) * b).cast<coord_t>()` truncates.
            let v = line.a.to_vec2d() * theta + line.b.to_vec2d() * (1.0 - theta);
            return Point::new(v.x as CoordT, v.y as CoordT);
        }
        // Else pick closest endpoint.
        if (line.a - *self).to_vec2d().squared_norm() < (line.b - *self).to_vec2d().squared_norm() {
            line.a
        } else {
            line.b
        }
    }

    /// `Point::projection_onto(const MultiPoint &poly)`.
    pub fn projection_onto<M: crate::multipoint::MultiPoint + ?Sized>(&self, poly: &M) -> Point {
        let mut running_projection = *poly.first_point();
        let mut running_min = (running_projection - *self).to_vec2d().norm();
        for line in poly.lines() {
            let point_temp = self.projection_onto_line(&line);
            if (point_temp - *self).to_vec2d().norm() < running_min {
                running_projection = point_temp;
                running_min = (running_projection - *self).to_vec2d().norm();
            }
        }
        running_projection
    }
}

/// `get_extents<IncludeBoundary>(const Points &pts)`.
pub fn get_extents_points(pts: &[Point], include_boundary: bool) -> crate::bounding_box::BoundingBox {
    let mut out = crate::bounding_box::BoundingBox::new();
    crate::bounding_box::BoundingBox::construct(&mut out, pts, include_boundary);
    out
}

/// `get_extents<IncludeBoundary>(const VecOfPoints &pts)`.
pub fn get_extents_vec_of_points(pts: &[Points], include_boundary: bool) -> crate::bounding_box::BoundingBox {
    let mut bbox = crate::bounding_box::BoundingBox::new();
    for p in pts {
        let bb = get_extents_points(p, include_boundary);
        bbox.merge_bbox(&bb);
    }
    bbox
}

/// `get_extents(const std::vector<Vec2d> &pts)`.
pub fn get_extents_vec2d(pts: &[Vec2d]) -> crate::bounding_box::BoundingBoxf {
    let mut bbox = crate::bounding_box::BoundingBoxf::new();
    for p in pts {
        bbox.merge(*p);
    }
    bbox
}

// ---------------------------------------------------------------------------
// ClosestPointInRadiusLookup
// ---------------------------------------------------------------------------

/// `ClosestPointInRadiusLookup<ValueType, PointAccessor>`: a 2D spatial hash for
/// closest-point-in-radius queries. Upstream uses `std::unordered_multimap`; here
/// values live in a flat array and the map holds bucket index lists, which
/// preserves the query semantics (bucket iteration order is unspecified upstream
/// too, and ties are broken by a strict `<` in both).
///
/// `accessor` returns `None` for values that carry no point (upstream `nullptr`).
pub struct ClosestPointInRadiusLookup<V, F>
where
    F: Fn(&V) -> Option<Vec2crd>,
{
    search_radius: CoordT,
    grid_resolution: CoordT,
    grid_log2: u32,
    accessor: F,
    values: Vec<V>,
    map: std::collections::HashMap<(CoordT, CoordT), Vec<usize>>,
}

impl<V, F> ClosestPointInRadiusLookup<V, F>
where
    F: Fn(&V) -> Option<Vec2crd>,
{
    pub fn new(search_radius: CoordT, accessor: F) -> Self {
        // Resolution of a grid, twice the search radius + some epsilon.
        let gridres: CoordT = 2 * search_radius + 4;
        let mut grid_resolution = gridres;
        let mut grid_log2: u32 = 0;
        debug_assert!(grid_resolution > 0);
        debug_assert!(grid_resolution < (1 << 30));
        if grid_resolution > 32767 {
            grid_resolution >>= 16;
            grid_log2 += 16;
        }
        if grid_resolution > 127 {
            grid_resolution >>= 8;
            grid_log2 += 8;
        }
        if grid_resolution > 7 {
            grid_resolution >>= 4;
            grid_log2 += 4;
        }
        if grid_resolution > 1 {
            grid_resolution >>= 2;
            grid_log2 += 2;
        }
        if grid_resolution > 0 {
            grid_log2 += 1;
        }
        grid_resolution = 1 << grid_log2;
        debug_assert!(grid_resolution >= gridres);
        debug_assert!(gridres >= grid_resolution / 2);
        ClosestPointInRadiusLookup {
            search_radius,
            grid_resolution,
            grid_log2,
            accessor,
            values: Vec::new(),
            map: std::collections::HashMap::new(),
        }
    }

    pub fn insert(&mut self, value: V) {
        if let Some(pt) = (self.accessor)(&value) {
            let key = (pt.x >> self.grid_log2, pt.y >> self.grid_log2);
            let idx = self.values.len();
            self.values.push(value);
            self.map.entry(key).or_default().push(idx);
        }
    }

    /// Returns the closest value and its squared distance, if within the radius.
    pub fn find(&self, pt: Vec2crd) -> Option<(&V, f64)> {
        let mut value_min: Option<usize> = None;
        let mut dist_min = f64::MAX;
        let grid_corner = (
            (pt.x + (self.grid_resolution >> 1)) >> self.grid_log2,
            (pt.y + (self.grid_resolution >> 1)) >> self.grid_log2,
        );
        for neighbor_y in -1..1 {
            for neighbor_x in -1..1 {
                if let Some(bucket) = self
                    .map
                    .get(&(grid_corner.0 + neighbor_x, grid_corner.1 + neighbor_y))
                {
                    for &i in bucket {
                        if let Some(pt2) = (self.accessor)(&self.values[i]) {
                            let d2 = (pt - pt2).cast::<f64>().squared_norm();
                            if d2 < dist_min {
                                dist_min = d2;
                                value_min = Some(i);
                            }
                        }
                    }
                }
            }
        }
        match value_min {
            Some(i) if dist_min < (self.search_radius as f64) * (self.search_radius as f64) => {
                Some((&self.values[i], dist_min))
            }
            _ => None,
        }
    }

    /// Returns all pairs of values and squared distances within the search radius.
    pub fn find_all(&self, pt: Vec2crd) -> Vec<(&V, f64)> {
        let grid_corner = (
            (pt.x + (self.grid_resolution >> 1)) >> self.grid_log2,
            (pt.y + (self.grid_resolution >> 1)) >> self.grid_log2,
        );
        let mut out = Vec::new();
        let r2 = (self.search_radius as f64) * (self.search_radius as f64);
        for neighbor_y in -1..1 {
            for neighbor_x in -1..1 {
                if let Some(bucket) = self
                    .map
                    .get(&(grid_corner.0 + neighbor_x, grid_corner.1 + neighbor_y))
                {
                    for &i in bucket {
                        if let Some(pt2) = (self.accessor)(&self.values[i]) {
                            let d2 = (pt - pt2).cast::<f64>().squared_norm();
                            if d2 <= r2 {
                                out.push((&self.values[i], d2));
                            }
                        }
                    }
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn point_from_f64_rounds_half_away_from_zero() {
        assert_eq!(Point::from_f64(0.5, -0.5), Point::new(1, -1));
        assert_eq!(Point::from_f64(1.4999, 2.5), Point::new(1, 3));
    }

    #[test]
    fn point_mul_truncates() {
        assert_eq!(Point::new(3, -3) * 0.5, Point::new(1, -1));
    }

    #[test]
    fn ccw_sign() {
        let p = Point::new(0, 10);
        assert!(p.ccw(Point::new(0, 0), Point::new(10, 0)) > 0.0);
        assert!(Point::new(0, -10).ccw(Point::new(0, 0), Point::new(10, 0)) < 0.0);
    }

    #[test]
    fn nearest_point_index_matches_brute_force() {
        let pts = vec![
            Point::new(0, 0),
            Point::new(10, 10),
            Point::new(3, 4),
            Point::new(-5, 0),
        ];
        let q = Point::new(4, 4);
        assert_eq!(q.nearest_point_index(&pts), Some(2));
    }

    #[test]
    fn align_to_grid_negative() {
        assert_eq!(align_to_grid(-1, 10), -10);
        assert_eq!(align_to_grid(-10, 10), -10);
        assert_eq!(align_to_grid(19, 10), 10);
    }

    #[test]
    fn transform_roundtrip() {
        let t = Transform3d {
            linear: Matrix3d::from_rows([0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 2.0]),
            translation: Vec3d::new(1.0, 2.0, 3.0),
        };
        let p = Vec3d::new(4.0, 5.0, 6.0);
        let q = t.inverse().apply(t.apply(p));
        assert!(is_approx_vec3d(p, q, 1e-9));
    }

    #[test]
    fn duplicates() {
        let pts = vec![Point::new(1, 1), Point::new(2, 2), Point::new(1, 1)];
        assert!(has_duplicate_points(&pts));
        assert_eq!(collect_duplicates(pts), vec![Point::new(1, 1)]);
    }
}
