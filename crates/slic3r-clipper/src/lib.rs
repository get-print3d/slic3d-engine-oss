//! Rust port of Clipper 6.4.2 (Boost Software License 1.0, Angus Johnson),
//! in the form vendored and modified by PrusaSlicer/OrcaSlicer under
//! `deps_src/clipper/clipper.{hpp,cpp}` (ref: third_party/OrcaSlicer at v2.3.2).
//!
//! Two instantiations exist upstream: `ClipperLib` (plain 2D `IntPoint`) and
//! `ClipperLib_Z` (`IntPoint` carrying a `z` payload, with a `ZFillCallback`
//! invoked at intersections). This crate provides both through the
//! [`ClipperPoint`] trait: every type is generic over the point type, with
//! [`IntPoint`] (2-D) and [`IntPointZ`] (3-D) as the two upstream flavours.
//!
//! Module layout (one upstream file split by concern):
//! - [`int_point`] — `cInt`, `loRange`/`hiRange`, `IntPoint`, `DoublePoint`, `IntRect`.
//! - [`poly_tree`] — `PolyNode` / `PolyTree`.
//! - [`clipper`] — `ClipperBase` / `Clipper` (the Vatti scan-beam engine).
//! - [`clipper_offset`] — `ClipperOffset`.
//! - [`functions`] — the free functions (`Area`, `Orientation`, `PointInPolygon`,
//!   `SimplifyPolygon(s)`, `CleanPolygon(s)`, `MinkowskiSum/Diff`,
//!   `PolyTreeToPaths`, `ClosedPathsFromPolyTree`, `OpenPathsFromPolyTree`,
//!   `ReversePath(s)`).
//!
//! Upstream `clipperException` becomes [`ClipperError`].

use std::fmt;

pub mod clipper;
pub mod clipper_offset;
pub mod functions;
pub mod int_point;
pub mod poly_tree;

#[cfg(test)]
mod tests;

pub use clipper::{Clipper, ZFillCallback, IO_PRESERVE_COLLINEAR, IO_REVERSE_SOLUTION, IO_STRICTLY_SIMPLE};
pub use clipper_offset::ClipperOffset;
pub use functions::*;
pub use int_point::{CInt, ClipperPoint, DoublePoint, IntPoint2, IntPoint3, IntRect, HI_RANGE, LO_RANGE};
pub use poly_tree::{PolyNode, PolyTree};

/// The 2-D `ClipperLib::IntPoint`.
pub type IntPoint = IntPoint2;
/// The 3-D `ClipperLib_Z::IntPoint`.
pub type IntPointZ = IntPoint3;

/// `ClipperLib::Path`: a sequence of points, closed implicitly unless added as an
/// open path.
pub type Path<P> = Vec<P>;
/// `ClipperLib::Paths`.
pub type Paths<P> = Vec<Path<P>>;

/// `ClipType` upstream.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum ClipType {
    Intersection,
    Union,
    Difference,
    Xor,
}

/// `PolyType` upstream.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum PolyType {
    Subject,
    Clip,
}

/// `PolyFillType` upstream. By far the most widely used winding rules for polygon
/// filling are EvenOdd & NonZero (GDI, GDI+, XLib, OpenGL, Cairo, AGG, Quartz, SVG,
/// Gr32). Others rules include Positive, Negative and ABS_GTR_EQ_TWO (only in
/// OpenGL); see <http://glprogramming.com/red/chapter11.html>.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug, Default)]
pub enum PolyFillType {
    #[default]
    EvenOdd,
    NonZero,
    Positive,
    Negative,
}

/// `JoinType` upstream (offsetting).
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum JoinType {
    Square,
    Round,
    Miter,
}

/// `EndType` upstream (offsetting).
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum EndType {
    ClosedPolygon,
    ClosedLine,
    OpenButt,
    OpenSquare,
    OpenRound,
}

/// `clipperException` upstream. Each variant carries the upstream message.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ClipperError {
    /// "Coordinate outside allowed range" (`RangeTest()`).
    CoordinateOutsideAllowedRange,
    /// "AddPath: Open paths must be subject."
    OpenPathsMustBeSubject,
    /// "Error: PolyTree struct is needed for open path clipping."
    PolyTreeNeededForOpenPaths,
    /// "UpdateEdgeIntoAEL: invalid call"
    UpdateEdgeIntoAelInvalidCall,
    /// "DoMaxima error"
    DoMaximaError,
    /// "ProcessIntersections error"
    ProcessIntersectionsError,
}

impl ClipperError {
    /// The upstream exception message.
    pub fn message(&self) -> &'static str {
        match self {
            ClipperError::CoordinateOutsideAllowedRange => "Coordinate outside allowed range",
            ClipperError::OpenPathsMustBeSubject => "AddPath: Open paths must be subject.",
            ClipperError::PolyTreeNeededForOpenPaths => {
                "Error: PolyTree struct is needed for open path clipping."
            }
            ClipperError::UpdateEdgeIntoAelInvalidCall => "UpdateEdgeIntoAEL: invalid call",
            ClipperError::DoMaximaError => "DoMaxima error",
            ClipperError::ProcessIntersectionsError => "ProcessIntersections error",
        }
    }
}

impl fmt::Display for ClipperError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.message())
    }
}

impl std::error::Error for ClipperError {}
