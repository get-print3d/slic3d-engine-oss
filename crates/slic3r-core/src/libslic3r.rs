//! Port of libslic3r/libslic3r.{h,cpp} (OrcaSlicer v2.3.2): core constants,
//! the scaled integer coordinate system, and the error type used across the crate.
//!
//! Upstream keeps `SCALING_FACTOR` as a mutable global (`double SCALING_FACTOR =
//! SCALING_FACTOR_INTERNAL;`) that is switched to the large-printer value when the
//! bed exceeds `LARGE_BED_THRESHOLD`. We keep the same semantics with an atomic.

use std::sync::atomic::{AtomicU64, Ordering};

/// Internal integer coordinate type (`coord_t`). Upstream: `int64_t`.
pub type CoordT = i64;
/// Floating coordinate type (`coordf_t`).
pub type CoordF = f64;

pub const EPSILON: f64 = 1e-4;
pub const SCALING_FACTOR_INTERNAL: f64 = 0.000001;
pub const SCALING_FACTOR_INTERNAL_LARGE_PRINTER: f64 = 0.00001;
pub const LARGE_BED_THRESHOLD: f64 = 2147.0;
pub const MAXIMUM_EXTRUDER_NUMBER: usize = 64;
pub const MAX_LINE_WIDTH_MULTIPLIER: f32 = 5.0;
pub const PI: f64 = std::f64::consts::PI;
pub const POLY_SIDE_COUNT: usize = 24;
pub const RESOLUTION: f64 = 0.0125;
pub const SPARSE_INFILL_RESOLUTION: f64 = 0.04;
pub const SUPPORT_RESOLUTION: f64 = 0.0375;
pub const INSET_OVERLAP_TOLERANCE: f64 = 0.4;
pub const EXTERNAL_INFILL_MARGIN: f64 = 3.0;
pub const BRIDGE_INFILL_MARGIN: f64 = 1.0;
pub const WIPE_TOWER_MARGIN: f64 = 1.0;

pub const G_CONFIG_SUPPORT_SHARP_TAILS: bool = true;
pub const G_CONFIG_REMOVE_SMALL_OVERHANGS: bool = true;
pub const G_CONFIG_TREE_SUPPORT_COLLISION_RESOLUTION: f32 = 0.2;

static SCALING_FACTOR_BITS: AtomicU64 = AtomicU64::new(0x3EB0C6F7A0B5ED8D); // f64 bits of 1e-6

/// Current global scaling factor (`SCALING_FACTOR`).
#[inline]
pub fn scaling_factor() -> f64 {
    f64::from_bits(SCALING_FACTOR_BITS.load(Ordering::Relaxed))
}

/// Override the global scaling factor (upstream does this for very large beds).
pub fn set_scaling_factor(v: f64) {
    SCALING_FACTOR_BITS.store(v.to_bits(), Ordering::Relaxed);
}

/// `scale_(val)`: millimetres to scaled units (as f64, caller rounds/truncates as upstream does).
#[inline]
pub fn scale_(val: f64) -> f64 {
    val / scaling_factor()
}

/// `unscale_(val)`: scaled units to millimetres.
#[inline]
pub fn unscale_(val: f64) -> f64 {
    val * scaling_factor()
}

/// `unscale<T>(v)`: scaled integer to millimetres.
#[inline]
pub fn unscale(v: CoordT) -> f64 {
    (v as f64) * scaling_factor()
}

/// `scaled<T>(v)`: millimetres to scaled integer via truncation (upstream `coord_t(scale_(v))`).
#[inline]
pub fn scaled(v: f64) -> CoordT {
    scale_(v) as CoordT
}

#[inline]
pub fn scaled_epsilon() -> f64 {
    scale_(EPSILON)
}
#[inline]
pub fn scaled_resolution() -> f64 {
    RESOLUTION / scaling_factor()
}
#[inline]
pub fn scaled_sparse_infill_resolution() -> f64 {
    SPARSE_INFILL_RESOLUTION / scaling_factor()
}
#[inline]
pub fn scaled_support_resolution() -> f64 {
    SUPPORT_RESOLUTION / scaling_factor()
}
/// `SMALL_PERIMETER_LENGTH(LENGTH)`.
#[inline]
pub fn small_perimeter_length(length: f64) -> f64 {
    (length / scaling_factor()) * 2.0 * PI
}

#[inline]
pub fn sqr<T: Copy + std::ops::Mul<Output = T>>(x: T) -> T {
    x * x
}

/// `is_approx(a, b, eps)` for floats.
#[inline]
pub fn is_approx_f64(a: f64, b: f64, eps: f64) -> bool {
    (a - b).abs() < eps
}

/// Axis enumeration (`Axis`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum Axis {
    X = 0,
    Y,
    Z,
    E,
    F,
    I,
    J,
    P,
    NumAxes,
}

/// Errors raised by the slicing pipeline. Upstream throws `Slic3r::SlicingError`,
/// `Slic3r::RuntimeError`, `Slic3r::InvalidArgument`, `Slic3r::IOError` and
/// `std::runtime_error`; the wrapper pattern-matches on their messages, so messages
/// must be preserved verbatim when porting.
#[derive(Debug, Clone, thiserror::Error)]
pub enum SlicingError {
    #[error("{0}")]
    Slicing(String),
    #[error("{0}")]
    Runtime(String),
    #[error("{0}")]
    InvalidArgument(String),
    #[error("{0}")]
    Io(String),
}

impl SlicingError {
    pub fn slicing(msg: impl Into<String>) -> Self {
        SlicingError::Slicing(msg.into())
    }
    pub fn runtime(msg: impl Into<String>) -> Self {
        SlicingError::Runtime(msg.into())
    }
}

impl From<std::io::Error> for SlicingError {
    fn from(e: std::io::Error) -> Self {
        SlicingError::Io(e.to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_scaling_factor_is_one_micron() {
        assert_eq!(scaling_factor(), 1e-6);
        assert_eq!(scaled(1.0), 1_000_000);
        assert!((unscale(1_000_000) - 1.0).abs() < 1e-12);
    }
}
