//! Shared helpers for the `fill` unit tests. Not part of the port.

use crate::expolygon::ExPolygon;
use crate::libslic3r::CoordT;
use crate::point::Point;
use crate::polygon::Polygon;
use crate::polyline::Polylines;
use crate::surface::{Surface, SurfaceType};

/// An axis-aligned square of `side` mm with its lower-left corner at the origin,
/// in scaled coordinates.
pub fn square_mm(side: f64) -> Polygon {
    Polygon::from_points(vec![
        Point::new_scale(0.0, 0.0),
        Point::new_scale(side, 0.0),
        Point::new_scale(side, side),
        Point::new_scale(0.0, side),
    ])
}

/// A square of `side` mm with a concentric square hole of `hole` mm.
pub fn annulus_mm(side: f64, hole: f64) -> ExPolygon {
    let off = (side - hole) / 2.0;
    let mut inner = Polygon::from_points(vec![
        Point::new_scale(off, off),
        Point::new_scale(off + hole, off),
        Point::new_scale(off + hole, off + hole),
        Point::new_scale(off, off + hole),
    ]);
    // Holes are stored clockwise.
    inner.points.reverse();
    ExPolygon {
        contour: square_mm(side),
        holes: vec![inner],
    }
}

/// An `ExPolygon` wrapped as an internal `Surface`, which is what the fillers
/// take.
pub fn surface_of(expolygon: ExPolygon) -> Surface {
    let mut s = Surface::with_expolygon(SurfaceType::Internal, expolygon);
    s.thickness_layers = 1;
    s.bridge_angle = -1.0;
    s
}

/// Total length of a set of polylines, in scaled units.
pub fn total_length(pls: &Polylines) -> f64 {
    use crate::multipoint::MultiPoint;
    pls.iter().map(|pl| pl.length()).sum()
}

/// Bounding box check: every point of every polyline is inside `[min, max]`
/// (scaled), with `slack` scaled units of tolerance.
pub fn all_points_within(pls: &Polylines, min: Point, max: Point, slack: CoordT) -> bool {
    pls.iter().all(|pl| {
        pl.points.iter().all(|p| {
            p.x >= min.x - slack && p.x <= max.x + slack && p.y >= min.y - slack && p.y <= max.y + slack
        })
    })
}
