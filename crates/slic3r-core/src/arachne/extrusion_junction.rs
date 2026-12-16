//! Port of libslic3r/Arachne/utils/ExtrusionJunction.hpp (OrcaSlicer v2.3.2).

use crate::libslic3r::CoordT;
use crate::point::Point;

/// `Arachne::ExtrusionJunction`: one vertex of a variable-width extruded path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ExtrusionJunction {
    /// Position of the centreline of the path at this junction.
    pub p: Point,
    /// Width of the extruded path at this junction.
    pub w: CoordT,
    /// Which perimeter this junction belongs to, counted from the outside in;
    /// the outer wall has index 0.
    pub perimeter_index: usize,
}

impl ExtrusionJunction {
    #[inline]
    pub const fn new(p: Point, w: CoordT, perimeter_index: usize) -> Self {
        ExtrusionJunction {
            p,
            w,
            perimeter_index,
        }
    }

    #[inline]
    pub fn x(&self) -> CoordT {
        self.p.x
    }

    #[inline]
    pub fn y(&self) -> CoordT {
        self.p.y
    }

    /// `ExtrusionJunction::z()`: upstream aliases the *width* to `z()` so that
    /// `to_thick_polyline` can be templated over `Point3`-like inputs. Kept
    /// under the same name for the same reason.
    #[inline]
    pub fn z(&self) -> CoordT {
        self.w
    }
}

impl std::ops::Sub for ExtrusionJunction {
    type Output = Point;
    #[inline]
    fn sub(self, rhs: Self) -> Point {
        self.p - rhs.p
    }
}

/// `Arachne::LineJunctions` / `Arachne::ExtrusionJunctions`.
pub type ExtrusionJunctions = Vec<ExtrusionJunction>;
/// The junctions along one line, without the `ExtrusionLine` metadata.
pub type LineJunctions = Vec<ExtrusionJunction>;
