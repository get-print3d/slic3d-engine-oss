//! Port of the point / coordinate-type section of deps_src/clipper/clipper.hpp
//! (OrcaSlicer v2.3.2): `cInt`, `loRange`/`hiRange`, `IntPoint`, `DoublePoint`,
//! `IntRect` and the `Round()` helper of clipper.cpp.
//!
//! Upstream compiles the library twice, once with a 2-D `IntPoint` and once with a
//! 3-D `IntPoint` (`CLIPPERLIB_USE_XYZ`), and libslic3r substitutes its own
//! `Slic3r::Point` for the 2-D instantiation. This port expresses that as the
//! [`ClipperPoint`] trait: [`IntPoint2`] and [`IntPoint3`] implement it here, and
//! downstream crates may implement it for their own point types.

use std::fmt;

/// Point coordinate type (`cInt` upstream, 64-bit build).
pub type CInt = i64;

/// Maximum `cInt` value that allows cross products to be computed with 64-bit
/// arithmetic (`loRange` upstream, 0x3FFFFFFF = 1 073 741 823).
pub const LO_RANGE: CInt = 0x3FFF_FFFF;
/// Maximum allowed `cInt` value (`hiRange` upstream).
pub const HI_RANGE: CInt = 0x3FFF_FFFF_FFFF_FFFF;

/// Behaviour Clipper needs from a point type. Mirrors the accessors used on the
/// Eigen-based `IntPoint` upstream.
///
/// Equality inside the clipping algorithm is always performed on `x`/`y` only
/// (upstream overrides `operator==` inside `clipper.cpp` to ignore `z`); the
/// `PartialEq` implementation of a concrete type is free to compare `z` as well,
/// which is what callers outside the library observe upstream.
pub trait ClipperPoint: Copy + Default + fmt::Debug + PartialEq {
    /// True for the `ClipperLib_Z` flavour where the point carries a `z` payload.
    const HAS_Z: bool;

    /// `IntPoint2d(x, y)` upstream: construct a point with `z == 0`.
    fn from_xy(x: CInt, y: CInt) -> Self;
    fn x(&self) -> CInt;
    fn y(&self) -> CInt;
    fn set_x(&mut self, x: CInt);
    fn set_y(&mut self, y: CInt);
    #[inline]
    fn z(&self) -> CInt {
        0
    }
    #[inline]
    fn set_z(&mut self, _z: CInt) {}

    /// Equality on `x` and `y` only (the `operator==` used inside clipper.cpp).
    #[inline]
    fn eq_xy(&self, other: &Self) -> bool {
        self.x() == other.x() && self.y() == other.y()
    }
}

/// The 2-D `ClipperLib::IntPoint`.
#[derive(Clone, Copy, Default, PartialEq, Eq, Hash, Debug)]
pub struct IntPoint2 {
    pub x: CInt,
    pub y: CInt,
}

impl IntPoint2 {
    #[inline]
    pub const fn new(x: CInt, y: CInt) -> Self {
        Self { x, y }
    }
}

impl ClipperPoint for IntPoint2 {
    const HAS_Z: bool = false;
    #[inline]
    fn from_xy(x: CInt, y: CInt) -> Self {
        Self { x, y }
    }
    #[inline]
    fn x(&self) -> CInt {
        self.x
    }
    #[inline]
    fn y(&self) -> CInt {
        self.y
    }
    #[inline]
    fn set_x(&mut self, x: CInt) {
        self.x = x;
    }
    #[inline]
    fn set_y(&mut self, y: CInt) {
        self.y = y;
    }
}

impl From<(CInt, CInt)> for IntPoint2 {
    fn from((x, y): (CInt, CInt)) -> Self {
        Self { x, y }
    }
}

impl fmt::Display for IntPoint2 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "({},{})", self.x, self.y)
    }
}

/// The 3-D `ClipperLib_Z::IntPoint`: `x`, `y` plus a `z` payload that is carried
/// through the clipping and filled in at intersections by the `ZFillCallback`.
#[derive(Clone, Copy, Default, PartialEq, Eq, Hash, Debug)]
pub struct IntPoint3 {
    pub x: CInt,
    pub y: CInt,
    pub z: CInt,
}

impl IntPoint3 {
    #[inline]
    pub const fn new(x: CInt, y: CInt, z: CInt) -> Self {
        Self { x, y, z }
    }
}

impl ClipperPoint for IntPoint3 {
    const HAS_Z: bool = true;
    #[inline]
    fn from_xy(x: CInt, y: CInt) -> Self {
        Self { x, y, z: 0 }
    }
    #[inline]
    fn x(&self) -> CInt {
        self.x
    }
    #[inline]
    fn y(&self) -> CInt {
        self.y
    }
    #[inline]
    fn set_x(&mut self, x: CInt) {
        self.x = x;
    }
    #[inline]
    fn set_y(&mut self, y: CInt) {
        self.y = y;
    }
    #[inline]
    fn z(&self) -> CInt {
        self.z
    }
    #[inline]
    fn set_z(&mut self, z: CInt) {
        self.z = z;
    }
}

impl From<(CInt, CInt, CInt)> for IntPoint3 {
    fn from((x, y, z): (CInt, CInt, CInt)) -> Self {
        Self { x, y, z }
    }
}

impl fmt::Display for IntPoint3 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "({},{},{})", self.x, self.y, self.z)
    }
}

/// `DoublePoint` upstream (used for offset normals).
#[derive(Clone, Copy, Default, PartialEq, Debug)]
pub struct DoublePoint {
    pub x: f64,
    pub y: f64,
}

impl DoublePoint {
    #[inline]
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }
}

/// `IntRect` upstream. Note that Clipper's `top` is the minimum Y and `bottom` the
/// maximum Y (the scan beam sweeps from `bottom` towards `top`).
#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
pub struct IntRect {
    pub left: CInt,
    pub top: CInt,
    pub right: CInt,
    pub bottom: CInt,
}

/// `FRound()` upstream: fast rounding, with the Java `Math.round(0.49999999999999994)`
/// quirk handled explicitly.
#[inline]
pub(crate) fn fround(a: f64) -> f64 {
    if a == 0.499_999_999_999_999_94 {
        0.0
    } else {
        (a + 0.5).floor()
    }
}

/// `Round<cInt>()` upstream (the range assertion exists only in 32-bit debug builds).
#[inline]
pub(crate) fn round(val: f64) -> CInt {
    fround(val) as CInt
}
