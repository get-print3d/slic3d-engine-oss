//! Port of libslic3r/Arachne/utils/PolygonsPointIndex.hpp and
//! PolygonsSegmentIndex.hpp (OrcaSlicer v2.3.2).
//!
//! Upstream `PathsPointIndex<Paths>` stores `const Paths *polygons` plus two
//! indices. Here the container is borrowed with a lifetime instead, and the
//! "which container element type" template parameter becomes the [`PointPath`]
//! trait so that the same index works over `Polygons` and over
//! `VariableWidthLines`, the two instantiations upstream uses.

use crate::point::Point;
use crate::polygon::Polygon;

use super::extrusion_line::ExtrusionLine;

/// One path of a `Paths` container, as seen by `PathsPointIndex`.
///
/// This is upstream's overloaded `make_point()`: for `Polygons` a path element
/// is already a `Point`, for `VariableWidthLines` it is an `ExtrusionJunction`
/// whose `p` is taken.
pub trait PointPath {
    fn n_points(&self) -> usize;
    fn point_at(&self, idx: usize) -> Point;
}

impl PointPath for Polygon {
    #[inline]
    fn n_points(&self) -> usize {
        self.points.len()
    }
    #[inline]
    fn point_at(&self, idx: usize) -> Point {
        self.points[idx]
    }
}

impl PointPath for ExtrusionLine {
    #[inline]
    fn n_points(&self) -> usize {
        self.junctions.len()
    }
    #[inline]
    fn point_at(&self, idx: usize) -> Point {
        self.junctions[idx].p
    }
}

/// `Arachne::PathsPointIndex<Paths>`: an index into one vertex of one path.
#[derive(Debug)]
pub struct PathsPointIndex<'a, P: PointPath> {
    pub polygons: &'a [P],
    pub poly_idx: usize,
    pub point_idx: usize,
}

// Derived `Clone`/`Copy` would demand `P: Copy`, which `Polygon` is not; the
// index only holds a shared slice plus two integers, so it is trivially
// copyable regardless of `P`.
impl<P: PointPath> Clone for PathsPointIndex<'_, P> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<P: PointPath> Copy for PathsPointIndex<'_, P> {}

impl<'a, P: PointPath> PathsPointIndex<'a, P> {
    #[inline]
    pub fn new(polygons: &'a [P], poly_idx: usize, point_idx: usize) -> Self {
        PathsPointIndex {
            polygons,
            poly_idx,
            point_idx,
        }
    }

    /// `PathsPointIndex::p()`.
    #[inline]
    pub fn p(&self) -> Point {
        self.polygons[self.poly_idx].point_at(self.point_idx)
    }

    /// `PathsPointIndex::getPolygon()`.
    #[inline]
    pub fn get_polygon(&self) -> &'a P {
        &self.polygons[self.poly_idx]
    }

    /// `PathsPointIndex::next()`: move forward, wrapping at the end.
    #[inline]
    pub fn next(&self) -> Self {
        let n = self.polygons[self.poly_idx].n_points();
        PathsPointIndex {
            polygons: self.polygons,
            poly_idx: self.poly_idx,
            point_idx: (self.point_idx + 1) % n,
        }
    }

    /// `PathsPointIndex::prev()`: move backward, wrapping at the beginning.
    #[inline]
    pub fn prev(&self) -> Self {
        let n = self.polygons[self.poly_idx].n_points();
        let point_idx = if self.point_idx == 0 {
            n - 1
        } else {
            self.point_idx - 1
        };
        PathsPointIndex {
            polygons: self.polygons,
            poly_idx: self.poly_idx,
            point_idx,
        }
    }
}

impl<P: PointPath> PartialEq for PathsPointIndex<'_, P> {
    fn eq(&self, other: &Self) -> bool {
        std::ptr::eq(self.polygons.as_ptr(), other.polygons.as_ptr())
            && self.poly_idx == other.poly_idx
            && self.point_idx == other.point_idx
    }
}

impl<P: PointPath> Eq for PathsPointIndex<'_, P> {}

/// `Arachne::PolygonsPointIndex`.
pub type PolygonsPointIndex<'a> = PathsPointIndex<'a, Polygon>;

/// `Arachne::PolygonsSegmentIndex`: a `PolygonsPointIndex` read as the segment
/// starting at that vertex. This is the type fed to the Voronoi builder as the
/// input segment set, so `from()`/`to()` define the source geometry that
/// `VoronoiUtils` maps cells back to.
#[derive(Debug)]
pub struct PolygonsSegmentIndex<'a>(pub PolygonsPointIndex<'a>);

impl Clone for PolygonsSegmentIndex<'_> {
    fn clone(&self) -> Self {
        *self
    }
}

impl Copy for PolygonsSegmentIndex<'_> {}

impl<'a> PolygonsSegmentIndex<'a> {
    #[inline]
    pub fn new(polygons: &'a [Polygon], poly_idx: usize, point_idx: usize) -> Self {
        PolygonsSegmentIndex(PathsPointIndex::new(polygons, poly_idx, point_idx))
    }

    /// `PolygonsSegmentIndex::from()`.
    #[inline]
    pub fn from(&self) -> Point {
        self.0.p()
    }

    /// `PolygonsSegmentIndex::to()`.
    #[inline]
    pub fn to(&self) -> Point {
        self.0.next().p()
    }

    /// The underlying point index (`PolygonsPointIndex`).
    #[inline]
    pub fn point_index(&self) -> PolygonsPointIndex<'a> {
        self.0
    }

    #[inline]
    pub fn next(&self) -> PolygonsPointIndex<'a> {
        self.0.next()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::polygon::Polygons;

    fn square() -> Polygons {
        vec![Polygon::from_points(vec![
            Point::new_scale(0., 0.),
            Point::new_scale(10., 0.),
            Point::new_scale(10., 10.),
            Point::new_scale(0., 10.),
        ])]
    }

    #[test]
    fn next_and_prev_wrap_around() {
        let polys = square();
        let idx = PolygonsPointIndex::new(&polys, 0, 3);
        assert_eq!(idx.next().point_idx, 0);
        assert_eq!(idx.next().p(), Point::new_scale(0., 0.));
        let idx0 = PolygonsPointIndex::new(&polys, 0, 0);
        assert_eq!(idx0.prev().point_idx, 3);
    }

    #[test]
    fn segment_index_reports_both_endpoints() {
        let polys = square();
        let seg = PolygonsSegmentIndex::new(&polys, 0, 3);
        assert_eq!(seg.from(), Point::new_scale(0., 10.));
        assert_eq!(seg.to(), Point::new_scale(0., 0.));
    }
}
