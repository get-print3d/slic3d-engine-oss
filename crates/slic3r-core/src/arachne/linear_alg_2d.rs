//! Port of libslic3r/Arachne/utils/linearAlg2D.hpp (OrcaSlicer v2.3.2).

use crate::libslic3r::PI;
use crate::point::{cross2, Point, Vec2i64};

/// `LinearAlg2D::pointIsLeftOfLine(p, a, b)`.
///
/// Positive when `p` lies to the left of the directed line `a -> b`.
#[inline]
pub fn point_is_left_of_line(p: Point, a: Point, b: Point) -> i64 {
    (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x)
}

/// `LinearAlg2D::getAngleLeft(a, b, c)`: the angle in `b` measured on the left
/// side when looking from `a` to `c`, in `[0, 2*pi)`.
///
/// Upstream computes this in `float`; kept as `f32` so the comparisons in
/// `remove_colinear_edges` fall the same way.
pub fn get_angle_left(a: Point, b: Point, c: Point) -> f32 {
    let ba: Vec2i64 = Vec2i64::new(a.x - b.x, a.y - b.y);
    let bc: Vec2i64 = Vec2i64::new(c.x - b.x, c.y - b.y);
    let dott = ba.dot(bc); // dot product
    let det = cross2(ba, bc); // determinant
    if det == 0 {
        return if (ba.x != 0 && (ba.x > 0) == (bc.x > 0)) || (ba.x == 0 && (ba.y > 0) == (bc.y > 0)) {
            0.0 // pointy bit
        } else {
            PI as f32 // straight bit
        };
    }
    let angle = -f64::atan2(det as f64, dott as f64) as f32; // from -pi to pi
    if angle >= 0.0 {
        angle
    } else {
        (PI as f32) * 2.0 + angle
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn point_is_left_of_line_sign() {
        let a = Point::new(0, 0);
        let b = Point::new(1000, 0);
        assert!(point_is_left_of_line(Point::new(500, 10), a, b) > 0);
        assert!(point_is_left_of_line(Point::new(500, -10), a, b) < 0);
        assert_eq!(point_is_left_of_line(Point::new(500, 0), a, b), 0);
    }

    #[test]
    fn get_angle_left_right_angle_and_degenerate_cases() {
        // Straight line through b: upstream returns exactly pi.
        let straight = get_angle_left(Point::new(-100, 0), Point::new(0, 0), Point::new(100, 0));
        assert!((straight - std::f32::consts::PI).abs() < 1e-5);
        // Fully folded back ("pointy bit"): upstream returns 0, not 2*pi.
        let pointy = get_angle_left(Point::new(100, 0), Point::new(0, 0), Point::new(100, 0));
        assert_eq!(pointy, 0.0);
        // Right angle.
        let right = get_angle_left(Point::new(-100, 0), Point::new(0, 0), Point::new(0, 100));
        assert!((right - std::f32::consts::FRAC_PI_2).abs() < 1e-5);
    }
}
