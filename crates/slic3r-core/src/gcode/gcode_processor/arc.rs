//! The `Circle` / `ArcSegment` helpers of libslic3r/Circle.{hpp,cpp}
//! (OrcaSlicer v2.3.2) that `GCodeProcessor::process_G2_G3` needs.
//!
//! Only the X-Y plane parts are ported here; the arc *fitting* side of
//! Circle.cpp belongs to the (not yet ported) `arc_fitting` module.
//!
//! The two `Geometry::ArcWelder` free functions at the bottom of the file
//! (`arc_center`, `arc_discretization_steps`) are what v2.3.2's
//! `process_G2_G3` calls instead of the `Circle` helpers. They belong in a
//! `geometry/arc_welder.rs` module, which is not ported yet, and
//! `gcode_processor` is their only caller so far.

use crate::libslic3r::EPSILON;
use crate::point::{Vec2f, Vec3f};

/// Eigen's `Vec3f::norm()`, evaluated in `f32` like the C++ original.
#[inline]
pub fn norm3(v: Vec3f) -> f32 {
    (v.x * v.x + v.y * v.y + v.z * v.z).sqrt()
}

/// Eigen's `Vec3f::normalize()`.
#[inline]
pub fn normalize3(v: Vec3f) -> Vec3f {
    let n = norm3(v);
    Vec3f::new(v.x / n, v.y / n, v.z / n)
}

/// `Circle::calc_tangential_vector` -- only supports the X-Y plane, Z is useless.
pub fn calc_tangential_vector(pos: Vec3f, center_pos: Vec3f, is_ccw: bool) -> Vec3f {
    let mut dir = Vec3f::new(center_pos.x - pos.x, center_pos.y - pos.y, 0.0);
    dir = normalize3(dir);
    if is_ccw {
        Vec3f::new(dir.y, -dir.x, 0.0)
    } else {
        Vec3f::new(-dir.y, dir.x, 0.0)
    }
}

/// `ArcSegment::calc_arc_radian`: arc radian in the X-Y plane.
pub fn calc_arc_radian(start_pos: Vec3f, end_pos: Vec3f, center_pos: Vec3f, is_ccw: bool) -> f32 {
    let delta1 = Vec3f::new(center_pos.x - start_pos.x, center_pos.y - start_pos.y, 0.0);
    let delta2 = Vec3f::new(center_pos.x - end_pos.x, center_pos.y - end_pos.y, 0.0);

    let diff = Vec3f::new(delta1.x - delta2.x, delta1.y - delta2.y, 0.0);
    if norm3(diff) < 1e-6 {
        // start_pos is same with end_pos, we think it's a full circle
        return 2.0 * std::f32::consts::PI;
    }
    let dot = (delta1.x * delta2.x + delta1.y * delta2.y) as f64;
    let cross = delta1.x as f64 * delta2.y as f64 - delta1.y as f64 * delta2.x as f64;
    let mut radian = cross.atan2(dot) as f32;
    if is_ccw {
        if radian < 0.0 {
            radian += 2.0 * std::f32::consts::PI;
        }
    } else if radian < 0.0 {
        radian = radian.abs();
    } else {
        radian = 2.0 * std::f32::consts::PI - radian;
    }
    radian
}

/// `ArcSegment::calc_arc_radius`.
pub fn calc_arc_radius(start_pos: Vec3f, center_pos: Vec3f) -> f32 {
    let d = Vec3f::new(center_pos.x - start_pos.x, center_pos.y - start_pos.y, 0.0);
    norm3(d)
}

/// `ArcSegment::calc_arc_length`: arc length in the X-Y plane.
pub fn calc_arc_length(start_pos: Vec3f, end_pos: Vec3f, center_pos: Vec3f, is_ccw: bool) -> f32 {
    calc_arc_radius(start_pos, center_pos) * calc_arc_radian(start_pos, end_pos, center_pos, is_ccw)
}

// ---------------------------------------------------------------------------
// Geometry/ArcWelder.hpp
// ---------------------------------------------------------------------------

/// `Geometry::ArcWelder::arc_center` (Geometry/ArcWelder.hpp:14-43, OrcaSlicer
/// v2.3.2), instantiated for `float`, which is how `process_G2_G3` calls it.
///
/// Returns the center of the arc of the given signed `radius` running from
/// `start_pos` to `end_pos`.
pub fn arc_center(start_pos: Vec2f, end_pos: Vec2f, radius: f32, is_ccw: bool) -> Vec2f {
    debug_assert!(radius != 0.0);
    let v = Vec2f::new(end_pos.x - start_pos.x, end_pos.y - start_pos.y);
    let q2 = v.x * v.x + v.y * v.y;
    debug_assert!(q2 > 0.0);
    let t2 = radius * radius / q2 - 0.25f32;
    // If the start_pos and end_pos are nearly antipodal, t2 may become slightly
    // negative. In that case return a centroid of start_point & end_point.
    let t = if t2 > 0.0 { t2.sqrt() } else { 0.0 };
    let mid = Vec2f::new(0.5 * (start_pos.x + end_pos.x), 0.5 * (start_pos.y + end_pos.y));
    let vp = Vec2f::new(-v.y * t, v.x * t);
    if (radius > 0.0) == is_ccw {
        Vec2f::new(mid.x + vp.x, mid.y + vp.y)
    } else {
        Vec2f::new(mid.x - vp.x, mid.y - vp.y)
    }
}

/// `Geometry::ArcWelder::arc_discretization_steps` (Geometry/ArcWelder.hpp:45-67,
/// OrcaSlicer v2.3.2), instantiated for `double`.
///
/// Number of linear segments necessary to interpolate an arc of the given
/// positive `radius` and positive `angle` so that the interpolating polyline
/// stays within `deviation` of the analytic arc.
pub fn arc_discretization_steps(radius: f64, angle: f64, deviation: f64) -> usize {
    debug_assert!(radius > 0.0);
    debug_assert!(angle > 0.0);
    debug_assert!(angle <= 2.0 * std::f64::consts::PI);
    debug_assert!(deviation > 0.0);

    let d = radius - deviation;
    if d < EPSILON {
        // Radius smaller than deviation.
        if
        // Acute angle: a single segment interpolates the arc with sufficient accuracy.
        angle < std::f64::consts::PI
            // Obtuse angle: Test whether the furthest point (center) of an arc is closer
            // than deviation to the center of a line segment.
            || radius * (1.0 + (std::f64::consts::PI - 0.5 * angle).cos()) < deviation
        {
            // Single segment is sufficient
            1
        } else {
            // Two segments are necessary, the middle point is at the center of the arc.
            2
        }
    } else {
        (angle / (2.0 * (d / radius).acos())).ceil() as usize
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quarter_arc_ccw() {
        let c = Vec3f::new(0.0, 0.0, 0.0);
        let s = Vec3f::new(1.0, 0.0, 0.0);
        let e = Vec3f::new(0.0, 1.0, 0.0);
        assert!((calc_arc_radius(s, c) - 1.0).abs() < 1e-6);
        let r = calc_arc_radian(s, e, c, true);
        assert!((r - std::f32::consts::FRAC_PI_2).abs() < 1e-5, "{r}");
        // clockwise the same geometry is 3/4 of a turn
        let r = calc_arc_radian(s, e, c, false);
        assert!((r - 1.5 * std::f32::consts::PI).abs() < 1e-5, "{r}");
        // full circle
        assert!((calc_arc_radian(s, s, c, true) - 2.0 * std::f32::consts::PI).abs() < 1e-5);
    }

    #[test]
    fn arc_center_from_signed_radius() {
        // Half of a radius-2 circle from (0,0) to (2,0): the center is one of
        // the two points at distance 2 from both ends, picked by the sign of
        // the radius against the direction.
        let s = Vec2f::new(0.0, 0.0);
        let e = Vec2f::new(2.0, 0.0);
        let c = arc_center(s, e, 2.0, true);
        assert!(
            (c.x - 1.0).abs() < 1e-6 && (c.y - 3.0f32.sqrt()).abs() < 1e-6,
            "{c:?}"
        );
        // Same radius, clockwise: mirrored across the chord.
        let c = arc_center(s, e, 2.0, false);
        assert!(
            (c.x - 1.0).abs() < 1e-6 && (c.y + 3.0f32.sqrt()).abs() < 1e-6,
            "{c:?}"
        );
        // A negative radius flips the choice back.
        let c = arc_center(s, e, -2.0, true);
        assert!(
            (c.x - 1.0).abs() < 1e-6 && (c.y + 3.0f32.sqrt()).abs() < 1e-6,
            "{c:?}"
        );
        // Antipodal ends (t2 == 0): the center is the midpoint of the chord.
        let c = arc_center(s, e, 1.0, true);
        assert!((c.x - 1.0).abs() < 1e-6 && c.y.abs() < 1e-6, "{c:?}");
    }

    #[test]
    fn discretization_steps() {
        use std::f64::consts::PI;
        const TOL: f64 = 0.0125; // gcode_arc_tolerance of process_G2_G3
                                 // ceil(angle / (2 * acos((r - dev) / r)))
        assert_eq!(arc_discretization_steps(2.0, 2.0 * PI, TOL), 29);
        assert_eq!(arc_discretization_steps(5.0, 0.5 * PI, TOL), 12);
        assert_eq!(arc_discretization_steps(0.4, 2.0 * PI, TOL), 13);
        // Radius smaller than the deviation: one segment for an acute angle,
        // two for an obtuse one whose furthest point is beyond the deviation.
        assert_eq!(arc_discretization_steps(0.01, 0.5 * PI, TOL), 1);
        assert_eq!(arc_discretization_steps(0.01, 2.0 * PI, TOL), 2);
        assert_eq!(arc_discretization_steps(0.005, 2.0 * PI, TOL), 1);
        // The small-radius branch is taken while `radius - deviation` is below
        // EPSILON, not below zero.
        assert_eq!(arc_discretization_steps(TOL + 5e-5, 2.0 * PI, TOL), 2);
    }

    #[test]
    fn tangential_vector() {
        let c = Vec3f::new(0.0, 0.0, 0.0);
        let s = Vec3f::new(1.0, 0.0, 0.0);
        // ccw at (1,0) points to +Y
        let t = calc_tangential_vector(s, c, true);
        assert!((t.x - 0.0).abs() < 1e-6 && (t.y - 1.0).abs() < 1e-6, "{t:?}");
        let t = calc_tangential_vector(s, c, false);
        assert!((t.x - 0.0).abs() < 1e-6 && (t.y + 1.0).abs() < 1e-6, "{t:?}");
    }
}
