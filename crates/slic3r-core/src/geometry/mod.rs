//! Port of libslic3r/Geometry.{hpp,cpp} (OrcaSlicer v2.3.2), the non-Voronoi
//! parts, plus the `Geometry/` sub-directory modules that this crate needs.
//!
//! Skipped from upstream, with reasons:
//!
//! * `Geometry/VoronoiVisualUtils` and the `#if 0` boost::polygon Voronoi helpers
//!   in `Geometry.cpp` -- SVG debug output only.
//! * `Geometry/VoronoiOffset` is ported only as far as `annotate_inside_outside`
//!   (see [`voronoi_offset`]); `Geometry/MedialAxis` is ported in full (see
//!   [`medial_axis`]).
//! * `arrange()` (both overloads) -- bed arrangement is a GUI/plater feature, not on
//!   the FDM slicing path.
//! * `simplify_polygons()` -- delegates to `Slic3r::simplify_polygons`, which is
//!   ClipperLib; it belongs in `clipper_utils`.
//! * `transform3d_from_string` -- 3MF/AMF parsing, belongs with `format`.
//! * `mat_around_a_point_rotate`, `generate_transform`, `rotation_xyz_diff`,
//!   `rotation_diff_z`, `rotation_from_two_vectors`, `TransformationSVD` and the
//!   SVD-backed `Transformation` accessors (`get_rotation`, `get_scaling_factor`,
//!   `get_mirror`, `has_skew`, `reset_rotation` / `reset_scaling_factor` /
//!   `reset_skew`, `volume_to_bed_transformation`) -- they need Eigen's
//!   `computeRotationScaling` (a 3x3 Jacobi SVD polar decomposition). Deferred to
//!   the `model` wave together with that helper; none of them is reachable from the
//!   toolpath generator.

pub mod circle;
pub mod convex_hull;
pub mod medial_axis;
pub mod voronoi;
pub mod voronoi_offset;

use crate::bounding_box::BoundingBoxBase;
use crate::libslic3r::{CoordT, EPSILON, PI};
use crate::line::Line;
use crate::point::{cross2, perp, Matrix3d, Point, Transform3d, Vec2, Vec2d, Vec3d};
use crate::polygon::Polygon;

// ---------------------------------------------------------------------------
// Orientation predicates
// ---------------------------------------------------------------------------

/// `Geometry::Orientation`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(i8)]
pub enum Orientation {
    Cw = -1,
    Colinear = 0,
    Ccw = 1,
}

/// `Geometry::orient(a, b, c)`.
///
/// Exact for coordinates that fit into 32 bits (the `int64_t` temporaries do not
/// overflow); falls back to `double` above that, exactly as upstream does now that
/// `coord_t` is `int64_t`.
pub fn orient(a: Point, b: Point, c: Point) -> Orientation {
    if a.x <= 0xffff_ffff
        && b.x <= 0xffff_ffff
        && c.x <= 0xffff_ffff
        && a.y <= 0xffff_ffff
        && b.y <= 0xffff_ffff
        && c.y <= 0xffff_ffff
    {
        let u = b.x.wrapping_mul(c.y).wrapping_sub(b.y.wrapping_mul(c.x));
        let v = a.x.wrapping_mul(c.y).wrapping_sub(a.y.wrapping_mul(c.x));
        let w = a.x.wrapping_mul(b.y).wrapping_sub(a.y.wrapping_mul(b.x));
        let d = u.wrapping_sub(v).wrapping_add(w);
        match d.cmp(&0) {
            std::cmp::Ordering::Greater => Orientation::Ccw,
            std::cmp::Ordering::Equal => Orientation::Colinear,
            std::cmp::Ordering::Less => Orientation::Cw,
        }
    } else {
        let u = (b.x as f64) * (c.y as f64) - (b.y as f64) * (c.x as f64);
        let v = (a.x as f64) * (c.y as f64) - (a.y as f64) * (c.x as f64);
        let w = (a.x as f64) * (b.y as f64) - (a.y as f64) * (b.x as f64);
        let d = u - v + w;
        if d > 0.0 {
            Orientation::Ccw
        } else if d == 0.0 {
            Orientation::Colinear
        } else {
            Orientation::Cw
        }
    }
}

/// `Geometry::is_ccw(const Polygon &poly)`: orientation from the exact predicate
/// at the lexicographically lowest corner. Requires a duplicate-free polygon.
pub fn is_ccw(poly: &Polygon) -> bool {
    debug_assert!(poly.points.len() >= 3);
    if poly.points.len() < 3 {
        return true;
    }
    // 1) Find the lowest lexicographical point.
    let mut imin = 0usize;
    for i in 1..poly.points.len() {
        let pmin = poly.points[imin];
        let p = poly.points[i];
        if p.x < pmin.x || (p.x == pmin.x && p.y < pmin.y) {
            imin = i;
        }
    }
    // 2) Detect the orientation of the corner imin.
    let i_prev = (if imin == 0 { poly.points.len() } else { imin }) - 1;
    let i_next = if imin + 1 == poly.points.len() {
        0
    } else {
        imin + 1
    };
    let o = orient(poly.points[i_prev], poly.points[imin], poly.points[i_next]);
    // The lowest bottom point must not be collinear if the polygon does not contain
    // duplicate points or overlapping segments.
    debug_assert!(o != Orientation::Colinear);
    o == Orientation::Ccw
}

// ---------------------------------------------------------------------------
// Ray / segment intersections
// ---------------------------------------------------------------------------

/// `Geometry::ray_ray_intersection`.
pub fn ray_ray_intersection(p1: Vec2d, v1: Vec2d, p2: Vec2d, v2: Vec2d) -> Option<Vec2d> {
    let denom = v1.x * v2.y - v2.x * v1.y;
    if denom.abs() < EPSILON {
        return None;
    }
    let t = (v2.x * (p1.y - p2.y) - v2.y * (p1.x - p2.x)) / denom;
    Some(Vec2d::new(p1.x + t * v1.x, p1.y + t * v1.y))
}

/// `Geometry::segment_segment_intersection`.
///
/// UPSTREAM QUIRK — DO NOT "FIX" THIS. Upstream declares `bool denom_is_positive = false`
/// and sets it to `true` inside `if (denom < 0.)`, so the flag actually means "denom was
/// negative", and the later `if (! denom_is_positive) t_numer = -t_numer;` negates the
/// numerator exactly when the denominator is positive. The consequence is that segment
/// pairs crossing with a positive denominator are reported as non-intersecting. This port
/// reproduces that deliberately: matching upstream output is the goal. The sole upstream
/// caller (Fill/Lightning/TreeNode.cpp) additionally passes segment endpoints where this
/// signature documents direction vectors.
pub fn segment_segment_intersection(p1: Vec2d, v1: Vec2d, p2: Vec2d, v2: Vec2d) -> Option<Vec2d> {
    let mut denom = v1.x * v2.y - v2.x * v1.y;
    if denom.abs() < EPSILON {
        // Lines are collinear.
        return None;
    }
    let s12_x = p1.x - p2.x;
    let s12_y = p1.y - p2.y;
    let mut s_numer = v1.x * s12_y - v1.y * s12_x;
    let mut denom_is_positive = false;
    if denom < 0.0 {
        denom_is_positive = true;
        denom = -denom;
        s_numer = -s_numer;
    }
    if s_numer < 0.0 {
        // Intersection outside of the 1st segment.
        return None;
    }
    let mut t_numer = v2.x * s12_y - v2.y * s12_x;
    if !denom_is_positive {
        t_numer = -t_numer;
    }
    if t_numer < 0.0 || s_numer > denom || t_numer > denom {
        // Intersection outside of the 1st or 2nd segment.
        return None;
    }
    // Intersection inside both of the segments.
    let t = t_numer / denom;
    Some(Vec2d::new(p1.x + t * v1.x, p1.y + t * v1.y))
}

/// `Geometry::segments_intersect`: exact integer segment intersection test.
pub fn segments_intersect(ip1: Point, ip2: Point, jp1: Point, jp2: Point) -> bool {
    debug_assert!(ip1 != ip2);
    debug_assert!(jp1 != jp2);

    fn segments_could_intersect(ip1: Point, ip2: Point, jp1: Point, jp2: Point) -> (i32, i32) {
        let iv = (ip2 - ip1).as_vec2crd();
        let vij1 = (jp1 - ip1).as_vec2crd();
        let vij2 = (jp2 - ip1).as_vec2crd();
        let tij1 = cross2(iv, vij1);
        let tij2 = cross2(iv, vij2);
        // signum
        let s = |t: CoordT| {
            if t > 0 {
                1
            } else if t < 0 {
                -1
            } else {
                0
            }
        };
        (s(tij1), s(tij2))
    }

    let sign1 = segments_could_intersect(ip1, ip2, jp1, jp2);
    let sign2 = segments_could_intersect(jp1, jp2, ip1, ip2);
    let test1 = sign1.0 * sign1.1;
    let test2 = sign2.0 * sign2.1;
    if test1 <= 0 && test2 <= 0 {
        // The segments possibly intersect. They may also be collinear, but not intersect.
        if test1 != 0 || test2 != 0 {
            // Certainly not collinear, then the segments intersect.
            return true;
        }
        // If the first segment is collinear with the other, the other is collinear with the first segment.
        debug_assert_eq!(sign1.0 == 0 && sign1.1 == 0, sign2.0 == 0 && sign2.1 == 0);
        if sign1.0 == 0 && sign1.1 == 0 {
            // The segments are certainly collinear. Now verify whether they overlap.
            let vi = ip2 - ip1;
            // Project both on the longer coordinate of vi.
            let axis = if vi.x.abs() > vi.y.abs() { 0 } else { 1 };
            let (mut i, mut j) = (ip1[axis], ip2[axis]);
            let (mut k, mut l) = (jp1[axis], jp2[axis]);
            if i > j {
                std::mem::swap(&mut i, &mut j);
            }
            if k > l {
                std::mem::swap(&mut k, &mut l);
            }
            return (k >= i && k <= j) || (i >= k && i <= l);
        }
    }
    false
}

// ---------------------------------------------------------------------------
// Foot point / ray distances
// ---------------------------------------------------------------------------

/// `Geometry::foot_pt<Vec2d>(line_pt, line_dir, pt)`.
#[inline]
pub fn foot_pt_2d(line_pt: Vec2d, line_dir: Vec2d, pt: Vec2d) -> Vec2d {
    let v = pt - line_pt;
    let l2 = line_dir.squared_norm();
    let t = if l2 == 0.0 { 0.0 } else { v.dot(line_dir) / l2 };
    line_pt + line_dir * t
}

/// `Geometry::foot_pt<Vec3d>(line_pt, line_dir, pt)`.
#[inline]
pub fn foot_pt_3d(line_pt: Vec3d, line_dir: Vec3d, pt: Vec3d) -> Vec3d {
    let v = pt - line_pt;
    let l2 = line_dir.squared_norm();
    let t = if l2 == 0.0 { 0.0 } else { v.dot(line_dir) / l2 };
    line_pt + line_dir * t
}

/// `Geometry::foot_pt(const Line &iline, const Point &ipt)`.
#[inline]
pub fn foot_pt(iline: &Line, ipt: Point) -> Vec2d {
    foot_pt_2d(iline.a.to_vec2d(), (iline.b - iline.a).to_vec2d(), ipt.to_vec2d())
}

/// `Geometry::ray_point_distance_squared(ray_pt, ray_dir, pt)`.
#[inline]
pub fn ray_point_distance_squared_2d(ray_pt: Vec2d, ray_dir: Vec2d, pt: Vec2d) -> f64 {
    (foot_pt_2d(ray_pt, ray_dir, pt) - pt).squared_norm()
}

/// `Geometry::ray_point_distance(ray_pt, ray_dir, pt)`.
#[inline]
pub fn ray_point_distance_2d(ray_pt: Vec2d, ray_dir: Vec2d, pt: Vec2d) -> f64 {
    (foot_pt_2d(ray_pt, ray_dir, pt) - pt).norm()
}

/// `Geometry::ray_point_distance_squared(const Line&, const Point&)`.
#[inline]
pub fn ray_point_distance_squared(iline: &Line, ipt: Point) -> f64 {
    (foot_pt(iline, ipt) - ipt.to_vec2d()).squared_norm()
}

/// `Geometry::ray_point_distance(const Line&, const Point&)`.
#[inline]
pub fn ray_point_distance(iline: &Line, ipt: Point) -> f64 {
    (foot_pt(iline, ipt) - ipt.to_vec2d()).norm()
}

// ---------------------------------------------------------------------------
// Liang-Barsky line clipping
// ---------------------------------------------------------------------------

/// `Geometry::liang_barsky_line_clipping_interval`.
///
/// Based on the Liang-Barsky function by Daniel White
/// (<http://www.skytopia.com/project/articles/compsci/clipping.html>).
pub fn liang_barsky_line_clipping_interval(
    x0: Vec2d,
    v: Vec2d,
    bbox: &BoundingBoxBase<Vec2d>,
) -> Option<(f64, f64)> {
    let mut t0 = 0.0f64;
    let mut t1 = 1.0f64;
    // Traverse through left, right, bottom, top edges.
    let mut clip_side = |p: f64, q: f64| -> bool {
        if p == 0.0 {
            if q < 0.0 {
                // Line parallel to the bounding box edge is fully outside of the bounding box.
                return false;
            }
            // else don't clip
        } else {
            let r = q / p;
            if p < 0.0 {
                if r > t1 {
                    // Fully clipped.
                    return false;
                }
                if r > t0 {
                    // Partially clipped.
                    t0 = r;
                }
            } else {
                debug_assert!(p > 0.0);
                if r < t0 {
                    // Fully clipped.
                    return false;
                }
                if r < t1 {
                    // Partially clipped.
                    t1 = r;
                }
            }
        }
        true
    };

    if clip_side(-v.x, -bbox.min.x + x0.x)
        && clip_side(v.x, bbox.max.x - x0.x)
        && clip_side(-v.y, -bbox.min.y + x0.y)
        && clip_side(v.y, bbox.max.y - x0.y)
    {
        Some((t0, t1))
    } else {
        None
    }
}

/// `Geometry::liang_barsky_line_clipping(x0src, x1src, bbox, x0clip, x1clip)`.
pub fn liang_barsky_line_clipping(
    x0src: Vec2d,
    x1src: Vec2d,
    bbox: &BoundingBoxBase<Vec2d>,
) -> Option<(Vec2d, Vec2d)> {
    let v = x1src - x0src;
    liang_barsky_line_clipping_interval(x0src, v, bbox).map(|(t0, t1)| (x0src + v * t0, x0src + v * t1))
}

// ---------------------------------------------------------------------------
// Angles
// ---------------------------------------------------------------------------

/// `Geometry::directions_parallel(angle1, angle2, max_diff)`.
pub fn directions_parallel(angle1: f64, angle2: f64, max_diff: f64) -> bool {
    let diff = (angle1 - angle2).abs();
    let max_diff = max_diff + EPSILON;
    diff < max_diff || (diff - PI).abs() < max_diff
}

/// `Geometry::directions_perpendicular(angle1, angle2, max_diff)`.
pub fn directions_perpendicular(angle1: f64, angle2: f64, max_diff: f64) -> bool {
    let diff = (angle1 - angle2).abs();
    let max_diff = max_diff + EPSILON;
    (diff - 0.5 * PI).abs() < max_diff || (diff - 1.5 * PI).abs() < max_diff
}

/// `Geometry::rad2deg(angle)`.
#[inline]
pub fn rad2deg(angle: f64) -> f64 {
    180.0 * angle / PI
}

/// `Geometry::deg2rad(angle)`.
#[inline]
pub fn deg2rad(angle: f64) -> f64 {
    PI * angle / 180.0
}

/// `Geometry::rad2deg_dir(angle)`.
pub fn rad2deg_dir(angle: f64) -> f64 {
    let mut angle = if angle < PI {
        -angle + PI / 2.0
    } else {
        angle + PI / 2.0
    };
    if angle < 0.0 {
        angle += PI;
    }
    rad2deg(angle)
}

/// `Geometry::angle_to_0_2PI(angle)`.
pub fn angle_to_0_2pi(mut angle: f64) -> f64 {
    const TWO_PI: f64 = 2.0 * PI;
    while angle < 0.0 {
        angle += TWO_PI;
    }
    while TWO_PI < angle {
        angle -= TWO_PI;
    }
    angle
}

/// `Geometry::to_range_pi_pi(angle)`.
pub fn to_range_pi_pi(angle: &mut f64) {
    if *angle > PI || *angle <= -PI {
        let count = (*angle / (2.0 * PI)).round();
        *angle -= count * 2.0 * PI;
        debug_assert!(*angle <= PI && *angle > -PI);
    }
}

/// `Geometry::is_rotation_ninety_degrees(double)`.
pub fn is_rotation_ninety_degrees(a: f64) -> bool {
    let mut a = a.abs() % (0.5 * PI);
    if a > 0.25 * PI {
        a = 0.5 * PI - a;
    }
    a < 0.001
}

/// `Geometry::is_rotation_ninety_degrees(const Vec3d&)`.
pub fn is_rotation_ninety_degrees_vec(rotation: Vec3d) -> bool {
    is_rotation_ninety_degrees(rotation.x)
        && is_rotation_ninety_degrees(rotation.y)
        && is_rotation_ninety_degrees(rotation.z)
}

/// `Geometry::linint(value, oldmin, oldmax, newmin, newmax)`.
#[inline]
pub fn linint(value: f64, oldmin: f64, oldmax: f64, newmin: f64, newmax: f64) -> f64 {
    (value - oldmin) * (newmax - newmin) / (oldmax - oldmin) + newmin
}

// ---------------------------------------------------------------------------
// Corner test
// ---------------------------------------------------------------------------

/// `Geometry::is_point_inside_polygon_corner(a, b, c, query_point)`.
///
/// The corner is given by three points `a`, `b`, `c` in counter-clockwise order,
/// `b` being the common vertex. Adapted upstream from CuraEngine
/// `LinearAlg2D::isInsideCorner` by Tim Kuipers (@BagelOrb) and @Ghostkeeper.
pub fn is_point_inside_polygon_corner(a: Point, b: Point, c: Point, query_point: Point) -> bool {
    // Shift every point to a base in vertex B, then normalize so the vectors end on the
    // unit circle. Upstream widens to int64 first to avoid overflow near the coord_t
    // limits; CoordT is already i64 here, so that cast is the identity.
    let ba = (a - b).cast::<f64>().normalized();
    let bc = (c - b).cast::<f64>().normalized();
    let bq = (query_point - b).cast::<f64>().normalized();

    // Points A and C have to be different.
    debug_assert!(ba != bc);

    // A normal of BQ pointing to the left of BQ.
    let bq_left_normal = perp(bq);

    let proj_a_on_bq_normal = ba.dot(bq_left_normal);
    let proj_c_on_bq_normal = bc.dot(bq_left_normal);
    if (proj_a_on_bq_normal > 0.0 && proj_c_on_bq_normal <= 0.0)
        || (proj_a_on_bq_normal <= 0.0 && proj_c_on_bq_normal > 0.0)
    {
        // Q lies between A and C, or on BA / BC. Given the CCW order of contours and of
        // the corner ABC, Q is then inside the corner exactly when A is on the left.
        proj_a_on_bq_normal > 0.0
    } else {
        // Q is not between A and C, but can still be inside the corner: it is when it lies
        // on the same side of BA as of the bisector of the oriented angle ABC.
        let proj_a_on_bq = ba.dot(bq);
        let proj_c_on_bq = bc.dot(bq);
        (proj_a_on_bq_normal > 0.0 && proj_c_on_bq < proj_a_on_bq)
            || (proj_a_on_bq_normal <= 0.0 && proj_c_on_bq >= proj_a_on_bq)
    }
}

// ---------------------------------------------------------------------------
// Affine transform builders
// ---------------------------------------------------------------------------

/// Rotation matrix about the X axis (`Eigen::AngleAxisd(a, Vec3d::UnitX())`).
pub fn rotation_x(a: f64) -> Matrix3d {
    let (s, c) = a.sin_cos();
    Matrix3d::from_rows([1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c])
}

/// Rotation matrix about the Y axis.
pub fn rotation_y(a: f64) -> Matrix3d {
    let (s, c) = a.sin_cos();
    Matrix3d::from_rows([c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c])
}

/// Rotation matrix about the Z axis.
pub fn rotation_z(a: f64) -> Matrix3d {
    let (s, c) = a.sin_cos();
    Matrix3d::from_rows([c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0])
}

/// `Geometry::translation_transform(translation)`.
#[inline]
pub fn translation_transform(translation: Vec3d) -> Transform3d {
    Transform3d::from_translation(translation)
}

/// `Geometry::rotation_transform(rotation)`: rotate X, then Y, then Z.
pub fn rotation_transform(rotation: Vec3d) -> Transform3d {
    Transform3d::from_linear(rotation_z(rotation.z) * rotation_y(rotation.y) * rotation_x(rotation.x))
}

/// `Geometry::scale_transform(const Vec3d&)`.
pub fn scale_transform(scale: Vec3d) -> Transform3d {
    Transform3d::from_linear(Matrix3d::from_rows(
        [scale.x, 0.0, 0.0],
        [0.0, scale.y, 0.0],
        [0.0, 0.0, scale.z],
    ))
}

/// `Geometry::scale_transform(double)`.
#[inline]
pub fn scale_transform_uniform(scale: f64) -> Transform3d {
    scale_transform(Vec3d::new(scale, scale, scale))
}

/// `Geometry::assemble_transform(translation, rotation, scale, mirror)`.
///
/// Assembles in the order: mirror, scale, rotate X, rotate Y, rotate Z, translate.
pub fn assemble_transform(translation: Vec3d, rotation: Vec3d, scale: Vec3d, mirror: Vec3d) -> Transform3d {
    translation_transform(translation)
        * rotation_transform(rotation)
        * scale_transform(scale.cwise_product(mirror))
}

/// `Geometry::assemble_transform(Transform3d, Transform3d, Transform3d, Transform3d)`:
/// `T = translation * rotation * scale * mirror`.
pub fn assemble_transform_mats(
    translation: &Transform3d,
    rotation: &Transform3d,
    scale: &Transform3d,
    mirror: &Transform3d,
) -> Transform3d {
    *translation * *rotation * *scale * *mirror
}

/// `Geometry::extract_euler_angles(const Matrix3d&)`.
///
/// The extracted "rotation" is the triplet for which [`rotation_transform`] rebuilds
/// the original matrix; because of the chosen rotation order it is not a triplet of
/// Euler angles in the usual sense.
pub fn extract_euler_angles(rotation_matrix: &Matrix3d) -> Vec3d {
    let mut angles = euler_angles(rotation_matrix, 2, 1, 0);
    std::mem::swap(&mut angles.x, &mut angles.z);
    angles
}

/// `Geometry::extract_euler_angles(const Transform3d&)`: uses only the linear part
/// with its columns normalised, so that any scale is removed first.
pub fn extract_euler_angles_transform(transform: &Transform3d) -> Vec3d {
    let mut m = transform.linear;
    for c in 0..3 {
        let col = m.col(c).normalized();
        m.m[0][c] = col.x;
        m.m[1][c] = col.y;
        m.m[2][c] = col.z;
    }
    extract_euler_angles(&m)
}

/// `Eigen::MatrixBase::eulerAngles(a0, a1, a2)` (implemented from Graphics Gems IV).
///
/// Reproduced here because the whole `Transformation` API is defined in terms of it.
pub fn euler_angles(m: &Matrix3d, a0: usize, a1: usize, a2: usize) -> Vec3d {
    let coeff = |r: usize, c: usize| m.m[r][c];
    let odd = usize::from((a0 + 1) % 3 != a1);
    let i = a0;
    let j = (a0 + 1 + odd) % 3;
    let k = (a0 + 2 - odd) % 3;
    let mut res = [0.0f64; 3];

    if a0 == a2 {
        res[0] = coeff(j, i).atan2(coeff(k, i));
        if (odd == 1 && res[0] < 0.0) || (odd == 0 && res[0] > 0.0) {
            if res[0] > 0.0 {
                res[0] -= PI;
            } else {
                res[0] += PI;
            }
            let s2 = Vec2::<f64>::new(coeff(j, i), coeff(k, i)).norm();
            res[1] = -s2.atan2(coeff(i, i));
        } else {
            let s2 = Vec2::<f64>::new(coeff(j, i), coeff(k, i)).norm();
            res[1] = s2.atan2(coeff(i, i));
        }
        let s1 = res[0].sin();
        let c1 = res[0].cos();
        res[2] = (c1 * coeff(j, k) - s1 * coeff(k, k)).atan2(c1 * coeff(j, j) - s1 * coeff(k, j));
    } else {
        res[0] = coeff(j, k).atan2(coeff(k, k));
        let c2 = Vec2::<f64>::new(coeff(i, i), coeff(i, j)).norm();
        if (odd == 1 && res[0] < 0.0) || (odd == 0 && res[0] > 0.0) {
            if res[0] > 0.0 {
                res[0] -= PI;
            } else {
                res[0] += PI;
            }
            res[1] = (-coeff(i, k)).atan2(-c2);
        } else {
            res[1] = (-coeff(i, k)).atan2(c2);
        }
        let s1 = res[0].sin();
        let c1 = res[0].cos();
        res[2] = (s1 * coeff(k, i) - c1 * coeff(j, i)).atan2(c1 * coeff(j, j) - s1 * coeff(k, j));
    }
    if odd == 0 {
        res = [-res[0], -res[1], -res[2]];
    }
    Vec3d::new(res[0], res[1], res[2])
}

// ---------------------------------------------------------------------------
// Transformation
// ---------------------------------------------------------------------------

/// `Geometry::Transformation`: an affine transform with named accessors.
///
/// Only the offset-related members and matrix composition are ported here; the
/// rotation / scaling factor / mirror accessors need Eigen's
/// `computeRotationScaling` (a 3x3 SVD polar decomposition) and are deferred (see
/// the module doc comment).
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Transformation {
    matrix: Transform3d,
}

impl Transformation {
    #[inline]
    pub fn new() -> Self {
        Self::default()
    }

    #[inline]
    pub fn from_transform(transform: Transform3d) -> Self {
        Transformation { matrix: transform }
    }

    #[inline]
    pub fn get_offset(&self) -> Vec3d {
        self.matrix.translation
    }

    #[inline]
    pub fn get_offset_axis(&self, axis: usize) -> f64 {
        let o = self.get_offset();
        [o.x, o.y, o.z][axis]
    }

    #[inline]
    pub fn get_offset_matrix(&self) -> Transform3d {
        translation_transform(self.get_offset())
    }

    #[inline]
    pub fn set_offset(&mut self, offset: Vec3d) {
        self.matrix.translation = offset;
    }

    pub fn set_offset_axis(&mut self, axis: usize, offset: f64) {
        match axis {
            0 => self.matrix.translation.x = offset,
            1 => self.matrix.translation.y = offset,
            _ => self.matrix.translation.z = offset,
        }
    }

    #[inline]
    pub fn reset(&mut self) {
        self.matrix = Transform3d::identity();
    }

    #[inline]
    pub fn reset_offset(&mut self) {
        self.set_offset(Vec3d::zero());
    }

    #[inline]
    pub fn get_matrix(&self) -> &Transform3d {
        &self.matrix
    }

    #[inline]
    pub fn set_matrix(&mut self, transform: Transform3d) {
        self.matrix = transform;
    }

    /// `Transformation::get_matrix_no_offset()`.
    pub fn get_matrix_no_offset(&self) -> Transform3d {
        let mut copy = *self;
        copy.reset_offset();
        copy.matrix
    }

    /// `Transformation::is_left_handed()`.
    #[inline]
    pub fn is_left_handed(&self) -> bool {
        self.matrix.linear.determinant() < 0.0
    }
}

impl std::ops::Mul for Transformation {
    type Output = Transformation;
    #[inline]
    fn mul(self, other: Transformation) -> Transformation {
        Transformation::from_transform(self.matrix * other.matrix)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bounding_box::BoundingBoxf;

    #[test]
    fn directions_parallel_and_perpendicular() {
        assert!(directions_parallel(0.0, 0.0, 0.0));
        assert!(directions_parallel(0.0, PI, 0.0));
        assert!(!directions_parallel(0.0, 0.5 * PI, 0.0));
        assert!(directions_parallel(0.0, 0.5 * PI, 0.6 * PI));
        assert!(directions_perpendicular(0.0, 0.5 * PI, 0.0));
        assert!(directions_perpendicular(0.0, 1.5 * PI, 0.0));
        assert!(!directions_perpendicular(0.0, PI, 0.0));
    }

    #[test]
    fn orientation_predicate() {
        let a = Point::new(0, 0);
        let b = Point::new(10, 0);
        assert_eq!(orient(a, b, Point::new(5, 5)), Orientation::Ccw);
        assert_eq!(orient(a, b, Point::new(5, -5)), Orientation::Cw);
        assert_eq!(orient(a, b, Point::new(5, 0)), Orientation::Colinear);
    }

    #[test]
    fn ccw_polygon() {
        let ccw = Polygon::from_points(vec![
            Point::new(0, 0),
            Point::new(100, 0),
            Point::new(100, 100),
            Point::new(0, 100),
        ]);
        assert!(is_ccw(&ccw));
        let mut cw = ccw.clone();
        cw.points.reverse();
        assert!(!is_ccw(&cw));
    }

    #[test]
    fn segments_intersect_cases() {
        assert!(segments_intersect(
            Point::new(0, 0),
            Point::new(10, 0),
            Point::new(5, -5),
            Point::new(5, 5)
        ));
        assert!(!segments_intersect(
            Point::new(0, 0),
            Point::new(10, 0),
            Point::new(5, 1),
            Point::new(5, 5)
        ));
        // Collinear, overlapping.
        assert!(segments_intersect(
            Point::new(0, 0),
            Point::new(10, 0),
            Point::new(5, 0),
            Point::new(15, 0)
        ));
        // Collinear, disjoint.
        assert!(!segments_intersect(
            Point::new(0, 0),
            Point::new(10, 0),
            Point::new(11, 0),
            Point::new(15, 0)
        ));
    }

    #[test]
    fn liang_barsky() {
        let bbox = BoundingBoxf::from_min_max(Vec2d::new(0.0, 0.0), Vec2d::new(10.0, 10.0));
        let clipped =
            liang_barsky_line_clipping(Vec2d::new(-5.0, 5.0), Vec2d::new(15.0, 5.0), &bbox).unwrap();
        assert_eq!(clipped.0, Vec2d::new(0.0, 5.0));
        assert_eq!(clipped.1, Vec2d::new(10.0, 5.0));
        assert!(liang_barsky_line_clipping(Vec2d::new(-5.0, 20.0), Vec2d::new(15.0, 20.0), &bbox).is_none());
    }

    #[test]
    fn ray_and_segment_intersection() {
        let p = ray_ray_intersection(
            Vec2d::new(0.0, 0.0),
            Vec2d::new(1.0, 0.0),
            Vec2d::new(5.0, -5.0),
            Vec2d::new(0.0, 1.0),
        )
        .unwrap();
        assert!((p - Vec2d::new(5.0, 0.0)).norm() < 1e-12);
        // Segment version rejects an intersection outside of the segments.
        assert!(segment_segment_intersection(
            Vec2d::new(0.0, 0.0),
            Vec2d::new(1.0, 0.0),
            Vec2d::new(5.0, -5.0),
            Vec2d::new(0.0, 1.0)
        )
        .is_none());
        // A genuine crossing: (0,0)->(10,0) and (5,-5)->(5,5) meet at (5, 0). Upstream
        // reports NO intersection, in either operand order, because of the inverted
        // denom_is_positive flag documented on segment_segment_intersection.
        assert!(segment_segment_intersection(
            Vec2d::new(0.0, 0.0),
            Vec2d::new(10.0, 0.0),
            Vec2d::new(5.0, -5.0),
            Vec2d::new(0.0, 10.0)
        )
        .is_none());
        assert!(segment_segment_intersection(
            Vec2d::new(5.0, -5.0),
            Vec2d::new(0.0, 10.0),
            Vec2d::new(0.0, 0.0),
            Vec2d::new(10.0, 0.0)
        )
        .is_none());
        // Upstream only returns a point when the true intersection parameter is in
        // [-1, 0] — i.e. the crossing lies behind p1 along v1 — and the point it then
        // reports is mirrored through p1. Here the crosser at x = 5 sits behind p1 for
        // v1 = (-10, 0), and upstream yields (-5, 0) rather than (5, 0).
        let p = segment_segment_intersection(
            Vec2d::new(0.0, 0.0),
            Vec2d::new(-10.0, 0.0),
            Vec2d::new(5.0, -5.0),
            Vec2d::new(0.0, 10.0),
        )
        .expect("upstream reports the behind-p1 case");
        assert!((p - Vec2d::new(-5.0, 0.0)).norm() < 1e-12);
    }

    #[test]
    fn foot_point() {
        let l = Line::new(Point::new(0, 0), Point::new(10, 0));
        let f = foot_pt(&l, Point::new(3, 7));
        assert!((f - Vec2d::new(3.0, 0.0)).norm() < 1e-12);
        assert!((ray_point_distance(&l, Point::new(3, 7)) - 7.0).abs() < 1e-12);
    }

    #[test]
    fn rotation_transform_roundtrip() {
        let r = Vec3d::new(0.3, -0.7, 1.1);
        let t = rotation_transform(r);
        let back = extract_euler_angles(&t.linear);
        let t2 = rotation_transform(back);
        for c in 0..3 {
            let a = t.linear.col(c);
            let b = t2.linear.col(c);
            assert!((a - b).norm() < 1e-9, "column {c}: {a:?} vs {b:?}");
        }
    }

    #[test]
    fn assemble_transform_order() {
        let t = assemble_transform(
            Vec3d::new(1.0, 2.0, 3.0),
            Vec3d::zero(),
            Vec3d::new(2.0, 2.0, 2.0),
            Vec3d::new(1.0, 1.0, 1.0),
        );
        let p = t.apply(Vec3d::new(1.0, 0.0, 0.0));
        assert!((p - Vec3d::new(3.0, 2.0, 3.0)).norm() < 1e-12);
    }

    #[test]
    fn angle_helpers() {
        assert!((angle_to_0_2pi(-0.5 * PI) - 1.5 * PI).abs() < 1e-12);
        // 2.5*PI wraps cleanly: count = round(1.25) = 1, so 2.5*PI - 2*PI = 0.5*PI.
        let mut a = 2.5 * PI;
        to_range_pi_pi(&mut a);
        assert!((a - 0.5 * PI).abs() < 1e-12);
        let mut a = -2.5 * PI;
        to_range_pi_pi(&mut a);
        assert!((a + 0.5 * PI).abs() < 1e-12);
        // Odd multiples of PI are an upstream edge case: count = round(±1.5) rounds away
        // from zero, so 3*PI lands on -PI, which trips upstream's own assert in a debug
        // build. We do not exercise it here, and we do not "fix" the rounding.
        assert!(is_rotation_ninety_degrees(0.5 * PI));
        assert!(!is_rotation_ninety_degrees(0.25 * PI));
        assert!((rad2deg(PI) - 180.0).abs() < 1e-12);
        assert!((deg2rad(180.0) - PI).abs() < 1e-12);
    }

    /// Pins `is_point_inside_polygon_corner` against the upstream algorithm.
    ///
    /// The first case is a regression: an earlier version of this function used a plain
    /// cross-product sign test rather than upstream's normalized-projection/bisector test,
    /// and reported the interior point of an ordinary CCW corner as OUTSIDE. That broke
    /// Arachne's point-cell range computation, which rejected every point cell and left
    /// untwinned edges behind.
    #[test]
    fn point_inside_polygon_corner() {
        let s = |x: f64, y: f64| Point::new_scale(x, y);
        // Convex CCW corner of the square (0,0),(10,0),(10,10),(0,10) at vertex (0,0):
        // previous vertex (0,10), next vertex (10,0). (5,5) is plainly inside.
        let (a, b, c) = (s(0.0, 10.0), s(0.0, 0.0), s(10.0, 0.0));
        assert!(is_point_inside_polygon_corner(a, b, c, s(5.0, 5.0)));
        // Points beyond either edge are outside.
        assert!(!is_point_inside_polygon_corner(a, b, c, s(-5.0, 5.0)));
        assert!(!is_point_inside_polygon_corner(a, b, c, s(5.0, -5.0)));
        assert!(!is_point_inside_polygon_corner(a, b, c, s(-5.0, -5.0)));
        // A reflex corner covers everything except the wedge between its edges: reverse the
        // corner above, so the interior is the three quadrants outside the first quadrant.
        let (ra, rb, rc) = (s(10.0, 0.0), s(0.0, 0.0), s(0.0, 10.0));
        assert!(is_point_inside_polygon_corner(ra, rb, rc, s(-5.0, 5.0)));
        assert!(is_point_inside_polygon_corner(ra, rb, rc, s(-5.0, -5.0)));
        assert!(is_point_inside_polygon_corner(ra, rb, rc, s(5.0, -5.0)));
        assert!(!is_point_inside_polygon_corner(ra, rb, rc, s(5.0, 5.0)));
    }
}
