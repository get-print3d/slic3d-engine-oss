//! Port of the arc-fitting half of libslic3r/Circle.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! `Circle` and `ArcSegment`, the geometric primitives `ArcFitter` builds on.
//! Upstream's header comment credits ArcWelderLib for the algorithm.
//!
//! **Why this lives under `gcode/` and not `geometry/`.** `geometry/circle.rs`
//! already ports the *other* half of `Circle.hpp` -- the least-squares circle
//! fitters used by seam placement and `Geometry::circle_*` -- and explicitly
//! notes that arc fitting is a port of its own. Arc fitting has exactly one
//! consumer, the `G2`/`G3` emission in [`crate::gcode::export`], so it is kept
//! next to it. `ArcSegment::calc_arc_{radian,radius,length}`, which the G-code
//! *processor* needs to time an arc it reads back, are already ported at
//! [`crate::gcode::gcode_processor::arc`] and are not duplicated here.

use crate::libslic3r::{scale_, scaled_epsilon, CoordT, EPSILON, PI};
use crate::line::Line;
use crate::point::{Point, Points};

/// `ZERO_TOLERANCE`.
pub const ZERO_TOLERANCE: f64 = 0.000005;

/// `Parallel_area_threshold`: threshold used to judge collineation.
const PARALLEL_AREA_THRESHOLD: f64 = 0.0001;

/// `DEFAULT_SCALED_MAX_RADIUS` (`scale_(2000)`, i.e. 2000 mm).
#[inline]
pub fn default_scaled_max_radius() -> f64 {
    scale_(2000.)
}

/// `DEFAULT_SCALED_RESOLUTION` (`scale_(0.05)`).
#[inline]
pub fn default_scaled_resolution() -> f64 {
    scale_(0.05)
}

/// `DEFAULT_ARC_LENGTH_PERCENT_TOLERANCE`: 5 percent.
pub const DEFAULT_ARC_LENGTH_PERCENT_TOLERANCE: f64 = 0.05;

/// `Circle::is_equal(x, y, tolerance)`.
#[inline]
pub fn is_equal(x: f64, y: f64, tolerance: f64) -> bool {
    (x - y).abs() < tolerance
}

/// `Circle::less_than_or_equal(x, y, tolerance)`.
#[inline]
fn less_than_or_equal(x: f64, y: f64, tolerance: f64) -> bool {
    x < y || is_equal(x, y, tolerance)
}

/// `Circle::greater_than_or_equal(x, y, tolerance)`.
#[inline]
fn greater_than_or_equal(x: f64, y: f64, tolerance: f64) -> bool {
    x > y || is_equal(x, y, tolerance)
}

/// `Slic3r::ArcDirection`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ArcDirection {
    #[default]
    Unknown,
    Ccw,
    Cw,
}

/// `Slic3r::Circle`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Circle {
    pub center: Point,
    pub radius: f64,
}

impl Circle {
    #[inline]
    pub fn new(center: Point, radius: f64) -> Self {
        Self { center, radius }
    }

    /// `Circle::get_closest_point(input)`.
    pub fn get_closest_point(&self, input: Point) -> Point {
        let dx = (input.x - self.center.x) as f64;
        let dy = (input.y - self.center.y) as f64;
        let norm = (dx * dx + dy * dy).sqrt();
        let (vx, vy) = if norm == 0. {
            (0., 0.)
        } else {
            (dx / norm, dy / norm)
        };
        // `(center + (v * radius).cast<coord_t>())`: Eigen's `cast<coord_t>()`
        // is a C-style narrowing conversion, i.e. it truncates towards zero.
        Point::new(
            self.center.x + (vx * self.radius) as CoordT,
            self.center.y + (vy * self.radius) as CoordT,
        )
    }

    /// `Circle::try_create_circle(p1, p2, p3, max_radius, new_circle)`.
    pub fn try_create_circle_3(p1: Point, p2: Point, p3: Point, max_radius: f64) -> Option<Circle> {
        let x1 = p1.x as f64;
        let y1 = p1.y as f64;
        let x2 = p2.x as f64;
        let y2 = p2.y as f64;
        let x3 = p3.x as f64;
        let y3 = p3.y as f64;

        // Use the area of the triangle to judge whether the three points are
        // almost on one line. The points are scaled once, so the area is
        // scaled twice.
        if ((y1 - y2) * (x1 - x3) - (y1 - y3) * (x1 - x2)).abs() <= scale_(scale_(PARALLEL_AREA_THRESHOLD)) {
            return None;
        }

        let a = x1 * (y2 - y3) - y1 * (x2 - x3) + x2 * y3 - x3 * y2;
        if a.abs() < scaled_epsilon() {
            return None;
        }

        let b = (x1 * x1 + y1 * y1) * (y3 - y2)
            + (x2 * x2 + y2 * y2) * (y1 - y3)
            + (x3 * x3 + y3 * y3) * (y2 - y1);

        let c = (x1 * x1 + y1 * y1) * (x2 - x3)
            + (x2 * x2 + y2 * y2) * (x3 - x1)
            + (x3 * x3 + y3 * y3) * (x1 - x2);

        let center_x = -b / (2.0 * a);
        let center_y = -c / (2.0 * a);

        let delta_x = center_x - x1;
        let delta_y = center_y - y1;
        let radius = (delta_x * delta_x + delta_y * delta_y).sqrt();
        if radius > max_radius {
            return None;
        }

        // `Point(double, double)` rounds (`coord_t(std::round(x))`).
        Some(Circle {
            center: Point::from_f64(center_x, center_y),
            radius,
        })
    }

    /// `Circle::try_create_circle(points, max_radius, tolerance, new_circle)`.
    pub fn try_create_circle(points: &[Point], max_radius: f64, tolerance: f64) -> Option<Circle> {
        let count = points.len();
        let middle_index = count / 2;
        // The middle point will almost always produce the best arcs.
        if count == 3 {
            let c =
                Circle::try_create_circle_3(points[0], points[middle_index], points[count - 1], max_radius)?;
            return if c.is_over_deviation(points, tolerance) {
                None
            } else {
                Some(c)
            };
        } else {
            // Integer midpoint: Eigen's `operator/(int)` on an integer vector
            // truncates towards zero, and so does Rust's `i64` division.
            let sum = if count % 2 == 0 {
                points[middle_index] + points[middle_index - 1]
            } else {
                points[middle_index - 1] + points[middle_index + 1]
            };
            let middle_point = Point::new(sum.x / 2, sum.y / 2);
            if let Some(c) =
                Circle::try_create_circle_3(points[0], middle_point, points[count - 1], max_radius)
            {
                if !c.is_over_deviation(points, tolerance) {
                    return Some(c);
                }
            }
        }

        // Find the circle with the least deviation, if one exists.
        let mut least_deviation = 0.0f64;
        let mut found: Option<Circle> = None;
        for index in 1..count - 1 {
            if index == middle_index {
                // Already checked above, and it failed.
                continue;
            }
            if let Some(test_circle) =
                Circle::try_create_circle_3(points[0], points[index], points[count - 1], max_radius)
            {
                if let Some(current_deviation) = test_circle.get_deviation_sum_squared(points, tolerance) {
                    if found.is_none() || current_deviation < least_deviation {
                        least_deviation = current_deviation;
                        found = Some(test_circle);
                    }
                }
            }
        }
        found
    }

    /// `Circle::get_polar_radians(p1)`.
    pub fn get_polar_radians(&self, p1: Point) -> f64 {
        let mut polar_radians = ((p1.y - self.center.y) as f64).atan2((p1.x - self.center.x) as f64);
        if polar_radians < 0. {
            polar_radians += 2.0 * PI;
        }
        polar_radians
    }

    /// `Circle::is_over_deviation(points, tolerance)`.
    ///
    /// Upstream's comment says it skips the first and last point; the code
    /// skips only the first (`if (index != 0)`) and stops one short of the
    /// last, and additionally checks the perpendicular foot of every segment.
    pub fn is_over_deviation(&self, points: &[Point], tolerance: f64) -> bool {
        for index in 0..points.len() - 1 {
            if index != 0 {
                let temp = points[index] - self.center;
                let distance_from_center =
                    ((temp.x as f64) * (temp.x as f64) + (temp.y as f64) * (temp.y as f64)).sqrt();
                if (distance_from_center - self.radius).abs() > tolerance {
                    return true;
                }
            }
            if let Some(closest_point) =
                get_closest_perpendicular_point(points[index], points[index + 1], self.center)
            {
                let temp = closest_point - self.center;
                let distance_from_center =
                    ((temp.x as f64) * (temp.x as f64) + (temp.y as f64) * (temp.y as f64)).sqrt();
                if (distance_from_center - self.radius).abs() > tolerance {
                    return true;
                }
            }
        }
        false
    }

    /// `Circle::get_deviation_sum_squared(points, tolerance, total_deviation)`:
    /// `None` where upstream returns `false`.
    pub fn get_deviation_sum_squared(&self, points: &[Point], tolerance: f64) -> Option<f64> {
        let mut total_deviation = 0.0f64;
        // Skip the first and last points: they are on the circle by construction.
        for p in &points[1..points.len() - 1] {
            let temp = *p - self.center;
            let distance_from_center =
                ((temp.x as f64) * (temp.x as f64) + (temp.y as f64) * (temp.y as f64)).sqrt();
            let deviation = (distance_from_center - self.radius).abs();
            total_deviation += deviation * deviation;
            if deviation > tolerance {
                return None;
            }
        }
        for index in 0..points.len() - 1 {
            if let Some(closest_point) =
                get_closest_perpendicular_point(points[index], points[index + 1], self.center)
            {
                let temp = closest_point - self.center;
                let distance_from_center =
                    ((temp.x as f64) * (temp.x as f64) + (temp.y as f64) * (temp.y as f64)).sqrt();
                let deviation = (distance_from_center - self.radius).abs();
                total_deviation += deviation * deviation;
                if deviation > tolerance {
                    return None;
                }
            }
        }
        Some(total_deviation)
    }
}

/// `Circle::get_closest_perpendicular_point(p1, p2, c, out)`.
///
/// Preserved quirk: upstream writes `out[0] = x1 + t * (x2 - x1)` into a
/// `coord_t` lvalue, so the double is *truncated* towards zero, not rounded --
/// unlike every `Point(double, double)` construction elsewhere in this file.
/// Pinned by [`tests::perpendicular_foot_truncates_towards_zero`].
pub fn get_closest_perpendicular_point(p1: Point, p2: Point, c: Point) -> Option<Point> {
    let x1 = p1.x as f64;
    let y1 = p1.y as f64;
    let x2 = p2.x as f64;
    let y2 = p2.y as f64;
    let x_dif = x2 - x1;
    let y_dif = y2 - y1;
    let num = (c.x as f64 - x1) * x_dif + (c.y as f64 - y1) * y_dif;
    let denom = x_dif * x_dif + y_dif * y_dif;
    let t = num / denom;

    // Considering this a failure if t == 0 or t == 1 within tolerance. In that
    // case we hit the endpoint, which is OK.
    if less_than_or_equal(t, 0., ZERO_TOLERANCE) || greater_than_or_equal(t, 1., ZERO_TOLERANCE) {
        return None;
    }

    Some(Point::new(
        (x1 + t * (x2 - x1)) as CoordT,
        (y1 + t * (y2 - y1)) as CoordT,
    ))
}

/// `Slic3r::ArcSegment`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ArcSegment {
    pub circle: Circle,
    pub is_arc: bool,
    pub length: f64,
    pub angle_radians: f64,
    pub polar_start_theta: f64,
    pub polar_end_theta: f64,
    pub start_point: Point,
    pub end_point: Point,
    pub direction: ArcDirection,
}

impl ArcSegment {
    /// `ArcSegment::ArcSegment(center, radius, start, end, dir)`.
    pub fn new(
        center: Point,
        radius: f64,
        start_point: Point,
        end_point: Point,
        direction: ArcDirection,
    ) -> Self {
        let mut a = ArcSegment {
            circle: Circle::new(center, radius),
            start_point,
            end_point,
            direction,
            ..Default::default()
        };
        if radius == 0.0 || start_point == center || end_point == center || start_point == end_point {
            a.is_arc = false;
            return a;
        }
        a.update_angle_and_length();
        a.is_arc = true;
        a
    }

    #[inline]
    pub fn is_valid(&self) -> bool {
        self.is_arc
    }

    #[inline]
    pub fn center(&self) -> Point {
        self.circle.center
    }

    #[inline]
    pub fn radius(&self) -> f64 {
        self.circle.radius
    }

    #[inline]
    fn get_polar_radians(&self, p: Point) -> f64 {
        self.circle.get_polar_radians(p)
    }

    /// `ArcSegment::reverse()`.
    pub fn reverse(&mut self) -> bool {
        if !self.is_valid() {
            return false;
        }
        std::mem::swap(&mut self.start_point, &mut self.end_point);
        self.direction = match self.direction {
            ArcDirection::Ccw => ArcDirection::Cw,
            _ => ArcDirection::Ccw,
        };
        self.angle_radians *= -1.0;
        std::mem::swap(&mut self.polar_start_theta, &mut self.polar_end_theta);
        true
    }

    /// `ArcSegment::clip_start(point)`.
    pub fn clip_start(&mut self, point: Point) -> bool {
        if !self.is_valid() || point == self.center() || !self.is_point_inside(point) {
            return false;
        }
        self.start_point = self.circle.get_closest_point(point);
        self.update_angle_and_length();
        true
    }

    /// `ArcSegment::clip_end(point)`.
    pub fn clip_end(&mut self, point: Point) -> bool {
        if !self.is_valid() || point == self.center() || !self.is_point_inside(point) {
            return false;
        }
        self.end_point = self.circle.get_closest_point(point);
        self.update_angle_and_length();
        true
    }

    /// `ArcSegment::split_at(point, p1, p2)`.
    pub fn split_at(&self, point: Point) -> Option<(ArcSegment, ArcSegment)> {
        if !self.is_valid() || point == self.center() || !self.is_point_inside(point) {
            return None;
        }
        let segment_point = self.circle.get_closest_point(point);
        Some((
            ArcSegment::new(
                self.center(),
                self.radius(),
                self.start_point,
                segment_point,
                self.direction,
            ),
            ArcSegment::new(
                self.center(),
                self.radius(),
                segment_point,
                self.end_point,
                self.direction,
            ),
        ))
    }

    /// `ArcSegment::is_point_inside(point)`.
    pub fn is_point_inside(&self, point: Point) -> bool {
        let polar_theta = self.get_polar_radians(point);
        let mut radian_delta = polar_theta - self.polar_start_theta;
        if radian_delta > 0. && self.direction == ArcDirection::Cw {
            radian_delta -= 2. * PI;
        } else if radian_delta < 0. && self.direction == ArcDirection::Ccw {
            radian_delta += 2. * PI;
        }
        if self.direction == ArcDirection::Ccw {
            radian_delta > 0.0 && radian_delta < self.angle_radians
        } else {
            radian_delta < 0.0 && radian_delta > self.angle_radians
        }
    }

    /// `ArcSegment::update_angle_and_length()`.
    fn update_angle_and_length(&mut self) {
        self.polar_start_theta = self.get_polar_radians(self.start_point);
        self.polar_end_theta = self.get_polar_radians(self.end_point);
        self.angle_radians = self.polar_end_theta - self.polar_start_theta;
        if self.angle_radians < 0. && self.direction == ArcDirection::Ccw {
            self.angle_radians += 2. * PI;
        } else if self.angle_radians > 0. && self.direction == ArcDirection::Cw {
            self.angle_radians -= 2. * PI;
        }
        self.length = self.angle_radians.abs() * self.radius();
        self.is_arc = true;
    }

    /// `ArcSegment::try_create_arc(points, target_arc, approximate_length, max_radius, tolerance, path_tolerance_percent)`.
    pub fn try_create_arc(
        points: &[Point],
        approximate_length: f64,
        max_radius: f64,
        tolerance: f64,
        path_tolerance_percent: f64,
    ) -> Option<ArcSegment> {
        let test_circle = Circle::try_create_circle(points, max_radius, tolerance)?;

        let mid_point_index = ((points.len() - 2) / 2) + 1;
        let test_arc = ArcSegment::try_create_arc_from_circle(
            &test_circle,
            points[0],
            points[mid_point_index],
            points[points.len() - 1],
            approximate_length,
            path_tolerance_percent,
        )?;

        if ArcSegment::are_points_within_slice(&test_arc, points) {
            Some(test_arc)
        } else {
            None
        }
    }

    /// The private `ArcSegment::try_create_arc(c, start, mid, end, ...)` overload.
    fn try_create_arc_from_circle(
        c: &Circle,
        start_point: Point,
        mid_point: Point,
        end_point: Point,
        approximate_length: f64,
        path_tolerance_percent: f64,
    ) -> Option<ArcSegment> {
        let polar_start_theta = c.get_polar_radians(start_point);
        let polar_mid_theta = c.get_polar_radians(mid_point);
        let polar_end_theta = c.get_polar_radians(end_point);

        let mut angle_radians = 0.0f64;
        let mut direction = ArcDirection::Unknown;
        if polar_end_theta > polar_start_theta {
            if polar_start_theta < polar_mid_theta && polar_mid_theta < polar_end_theta {
                direction = ArcDirection::Ccw;
                angle_radians = polar_end_theta - polar_start_theta;
            } else if (0.0 <= polar_mid_theta && polar_mid_theta < polar_start_theta)
                || (polar_end_theta < polar_mid_theta && polar_mid_theta < (2.0 * PI))
            {
                direction = ArcDirection::Cw;
                angle_radians = polar_start_theta + ((2.0 * PI) - polar_end_theta);
            }
        } else if polar_start_theta > polar_end_theta {
            if (polar_start_theta < polar_mid_theta && polar_mid_theta < (2.0 * PI))
                || (0.0 < polar_mid_theta && polar_mid_theta < polar_end_theta)
            {
                direction = ArcDirection::Ccw;
                angle_radians = polar_end_theta + ((2.0 * PI) - polar_start_theta);
            } else if polar_end_theta < polar_mid_theta && polar_mid_theta < polar_start_theta {
                direction = ArcDirection::Cw;
                angle_radians = polar_start_theta - polar_end_theta;
            }
        }

        // This doesn't always work: in rare situations the angle may be backward.
        if direction == ArcDirection::Unknown || angle_radians.abs() < EPSILON {
            return None;
        }

        // Check the length against the original length. This can trigger simply
        // due to the differing path lengths, but could also indicate that the
        // vector calculation above got the direction wrong.
        let mut arc_length = c.radius * angle_radians;
        let mut difference = (arc_length - approximate_length) / approximate_length;
        if difference.abs() >= path_tolerance_percent {
            // See if an arc moving in the opposite direction had the correct
            // length. Find the rest of the angle across the circle.
            let test_radians = (angle_radians - 2. * PI).abs();
            let test_arc_length = c.radius * test_radians;
            difference = (test_arc_length - approximate_length) / approximate_length;
            if difference.abs() >= path_tolerance_percent {
                return None;
            }
            // Set the new length and flip the direction (but not the angle).
            arc_length = test_arc_length;
            direction = if direction == ArcDirection::Ccw {
                ArcDirection::Cw
            } else {
                ArcDirection::Ccw
            };
        }

        if direction == ArcDirection::Cw {
            angle_radians *= -1.0;
        }

        Some(ArcSegment {
            circle: *c,
            is_arc: true,
            direction,
            start_point,
            end_point,
            length: arc_length,
            angle_radians,
            polar_start_theta,
            polar_end_theta,
        })
    }

    /// `ArcSegment::are_points_within_slice(test_arc, points)`.
    ///
    /// Preserved quirk: upstream's loop runs `for (int index = point_count - 2;
    /// index < point_count; index++)`, i.e. it inspects only the last two
    /// points, while `previous_polar` is still seeded with the arc's *start*
    /// angle. The interior points are therefore never checked for monotonic
    /// polar progression here -- only `Circle::is_over_deviation` constrains
    /// them. Pinned by [`tests::are_points_within_slice_only_checks_the_tail`].
    pub fn are_points_within_slice(test_arc: &ArcSegment, points: &[Point]) -> bool {
        let mut previous_polar = test_arc.polar_start_theta;
        let mut crossed_zero = false;
        let point_count = points.len() as isize;

        let start_norm = (
            (test_arc.start_point.x as f64 - test_arc.center().x as f64) / test_arc.radius(),
            (test_arc.start_point.y as f64 - test_arc.center().y as f64) / test_arc.radius(),
        );
        let end_norm = (
            (test_arc.end_point.x as f64 - test_arc.center().x as f64) / test_arc.radius(),
            (test_arc.end_point.y as f64 - test_arc.center().y as f64) / test_arc.radius(),
        );

        let will_cross_zero = if test_arc.direction == ArcDirection::Ccw {
            test_arc.polar_start_theta > test_arc.polar_end_theta
        } else {
            test_arc.polar_start_theta < test_arc.polar_end_theta
        };

        let mut index = point_count - 2;
        while index < point_count {
            let polar_test = if index < point_count - 1 {
                test_arc.get_polar_radians(points[index as usize])
            } else {
                test_arc.polar_end_theta
            };

            if test_arc.direction == ArcDirection::Ccw {
                if index < point_count - 1 {
                    if will_cross_zero {
                        if !(polar_test > test_arc.polar_start_theta || polar_test < test_arc.polar_end_theta)
                        {
                            return false;
                        }
                    } else if !(test_arc.polar_start_theta < polar_test
                        && polar_test < test_arc.polar_end_theta)
                    {
                        return false;
                    }
                }
                if previous_polar > polar_test {
                    if !will_cross_zero {
                        return false;
                    }
                    if crossed_zero {
                        return false;
                    }
                    crossed_zero = true;
                }
            } else {
                if index < point_count - 1 {
                    if will_cross_zero {
                        if !(polar_test < test_arc.polar_start_theta || polar_test > test_arc.polar_end_theta)
                        {
                            return false;
                        }
                    } else if !(test_arc.polar_start_theta > polar_test
                        && polar_test > test_arc.polar_end_theta)
                    {
                        return false;
                    }
                }
                if previous_polar < polar_test {
                    if !will_cross_zero {
                        return false;
                    }
                    if crossed_zero {
                        return false;
                    }
                    crossed_zero = true;
                }
            }

            // Check whether the segment intersects either of the vectors from
            // the centre of the circle to the endpoints of the arc.
            let segment = Line {
                a: points[(index - 1) as usize],
                b: points[index as usize],
            };
            if (index != 1 && ray_intersects_segment(test_arc.center(), start_norm, &segment))
                || (index != point_count - 1 && ray_intersects_segment(test_arc.center(), end_norm, &segment))
            {
                return false;
            }
            previous_polar = polar_test;
            index += 1;
        }
        // Ensure that all arcs that cross zero do so.
        will_cross_zero == crossed_zero
    }
}

/// `ArcSegment::ray_intersects_segment(rayOrigin, rayDirection, segment)`.
pub fn ray_intersects_segment(ray_origin: Point, ray_direction: (f64, f64), segment: &Line) -> bool {
    let v1 = (
        ray_origin.x as f64 - segment.a.x as f64,
        ray_origin.y as f64 - segment.a.y as f64,
    );
    let v2 = (
        segment.b.x as f64 - segment.a.x as f64,
        segment.b.y as f64 - segment.a.y as f64,
    );
    let v3 = (-ray_direction.1, ray_direction.0);

    let dot = v2.0 * v3.0 + v2.1 * v3.1;
    if dot.abs() < scaled_epsilon() {
        return false;
    }

    let t1 = (v2.0 * v1.1 - v2.1 * v1.0) / dot;
    let t2 = (v1.0 * v3.0 + v1.1 * v3.1) / dot;

    t1 >= 0.0 && (0.0..=1.0).contains(&t2)
}

/// Convenience for the fitter: `Points` is upstream's parameter type.
pub type ArcPoints = Points;

#[cfg(test)]
mod tests {
    use super::*;

    /// A quarter circle of radius 10 mm sampled every 5 degrees fits.
    fn quarter_circle(radius_mm: f64, step_deg: f64, count: usize) -> Points {
        (0..count)
            .map(|i| {
                let a = (i as f64) * step_deg * PI / 180.;
                Point::new_scale(radius_mm * a.cos(), radius_mm * a.sin())
            })
            .collect()
    }

    #[test]
    fn three_points_on_a_circle_recover_its_centre_and_radius() {
        let pts = quarter_circle(10., 30., 3);
        let c = Circle::try_create_circle_3(pts[0], pts[1], pts[2], default_scaled_max_radius())
            .expect("three non-collinear points define a circle");
        assert!(
            (c.radius - scale_(10.)).abs() < scale_(0.001),
            "radius {} vs {}",
            c.radius,
            scale_(10.)
        );
        assert!(
            c.center.x.abs() < 1000 && c.center.y.abs() < 1000,
            "{:?}",
            c.center
        );
    }

    #[test]
    fn collinear_points_do_not_make_a_circle() {
        let a = Point::new_scale(0., 0.);
        let b = Point::new_scale(1., 0.);
        let c = Point::new_scale(2., 0.);
        assert!(Circle::try_create_circle_3(a, b, c, default_scaled_max_radius()).is_none());
    }

    #[test]
    fn a_circle_larger_than_max_radius_is_rejected() {
        let pts = quarter_circle(5000., 1., 3);
        assert!(Circle::try_create_circle_3(pts[0], pts[1], pts[2], default_scaled_max_radius()).is_none());
    }

    /// Upstream assigns a `double` into a `coord_t` lvalue here, which
    /// truncates towards zero instead of rounding.
    #[test]
    fn perpendicular_foot_truncates_towards_zero() {
        // Segment (0,0) -> (3,4), centre (1,1): t = 7/25 = 0.28, so the foot is
        // (0.84, 1.12). Rounding would give (1, 1); the assignment into a
        // `coord_t` lvalue truncates, giving (0, 1).
        let p = get_closest_perpendicular_point(Point::new(0, 0), Point::new(3, 4), Point::new(1, 1))
            .expect("foot is interior");
        assert_eq!(p, Point::new(0, 1));
        assert_ne!(p, Point::from_f64(0.84, 1.12), "rounding would give (1, 1)");
    }

    /// The tail-only loop of `are_points_within_slice` is a faithful quirk: an
    /// interior point wildly off the arc's angular sweep is not rejected here.
    #[test]
    fn are_points_within_slice_only_checks_the_tail() {
        let mut pts = quarter_circle(10., 10., 6);
        let arc = ArcSegment::new(Point::new(0, 0), scale_(10.), pts[0], pts[5], ArcDirection::Ccw);
        assert!(ArcSegment::are_points_within_slice(&arc, &pts));
        // Move an interior point to the far side of the circle: still accepted,
        // because only indices `len-2` and `len-1` are inspected.
        pts[2] = Point::new_scale(-10., 0.);
        assert!(ArcSegment::are_points_within_slice(&arc, &pts));
    }

    #[test]
    fn reverse_flips_direction_and_angle() {
        let arc = ArcSegment::new(
            Point::new(0, 0),
            scale_(10.),
            Point::new_scale(10., 0.),
            Point::new_scale(0., 10.),
            ArcDirection::Ccw,
        );
        let mut r = arc;
        assert!(r.reverse());
        assert_eq!(r.direction, ArcDirection::Cw);
        assert_eq!(r.start_point, arc.end_point);
        assert_eq!(r.end_point, arc.start_point);
        assert!((r.angle_radians + arc.angle_radians).abs() < 1e-12);
    }
}
