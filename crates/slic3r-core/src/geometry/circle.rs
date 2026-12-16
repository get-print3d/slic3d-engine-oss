//! Port of libslic3r/Geometry/Circle.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! Circumcircle construction (`circle_center`), the `CircleSq` / `Circle` value
//! types, Taubin-Newton circle regression, RANSAC circle fitting, Welzl's
//! smallest-enclosing-circle and the ray/circle intersection helpers.
//!
//! Not in this revision of `Geometry/Circle.hpp`: `ArcSegment` / `Arc` fitting.
//! Upstream keeps arc fitting in `libslic3r/Arc.hpp` / `ArcFitter.*` and the
//! G-code-side arc writer; nothing in `Circle.{hpp,cpp}` at this commit defines
//! an arc type, so there is nothing to port here.
//!
//! Upstream templates `circle_center` / `CircleSq` / `Circle` on an Eigen vector
//! type. Only the `Vec2d` (`double`) instantiation is reachable from the FDM
//! path, so this port is written against `Vec2d`.

use crate::libslic3r::{scaled_epsilon, unscale, EPSILON};
use crate::point::{Point, Points, Vec2d, Vec2ds};

// ---------------------------------------------------------------------------
// Circumcenter
// ---------------------------------------------------------------------------

/// `Geometry::circle_center(a, bsrc, csrc, epsilon)`.
///
/// <https://en.wikipedia.org/wiki/Circumscribed_circle>, Cartesian circumcenter
/// coordinates.
///
/// Upstream quirk, preserved: when the three points are (nearly) collinear the
/// function returns the *midpoint of the two points furthest apart* rather than
/// an invalid marker, and the chain of ternaries is evaluated in exactly this
/// order — `lb > lc && lb > lbc` first, then `lc > lb && lc > lbc`, else the
/// midpoint of `bsrc`/`csrc`. Ties therefore fall through to the last branch.
pub fn circle_center(a: Vec2d, bsrc: Vec2d, csrc: Vec2d, epsilon: f64) -> Vec2d {
    let b = bsrc - a;
    let c = csrc - a;
    let lb = b.squared_norm();
    let lc = c.squared_norm();
    let d = b.x * c.y - b.y * c.x;
    if d.abs() < epsilon {
        // The three points are collinear. Take the center of the two points
        // furthest away from each other.
        let lbc = (csrc - bsrc).squared_norm();
        let sum = if lb > lc && lb > lbc {
            a + bsrc
        } else if lc > lb && lc > lbc {
            a + csrc
        } else {
            bsrc + csrc
        };
        sum * 0.5
    } else {
        let v = b * lc - c * lb;
        a + Vec2d::new(-v.y, v.x) / (2.0 * d)
    }
}

// ---------------------------------------------------------------------------
// CircleSq / Circle
// ---------------------------------------------------------------------------

/// `Geometry::CircleSq<Vector>`: a 2D circle stored as center + squared radius.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CircleSq {
    pub center: Vec2d,
    pub radius2: f64,
}

/// `Geometry::CircleSqd`.
pub type CircleSqd = CircleSq;

impl CircleSq {
    pub fn new(center: Vec2d, radius2: f64) -> Self {
        Self { center, radius2 }
    }

    /// `CircleSq(const Vector &a, const Vector &b)`: the circle with `ab` as its
    /// diameter.
    pub fn from_two_points(a: Vec2d, b: Vec2d) -> Self {
        let center = (a + b) * 0.5;
        Self {
            center,
            radius2: (a - center).squared_norm(),
        }
    }

    /// `CircleSq(a, b, c, epsilon)`: the circumcircle.
    pub fn from_three_points(a: Vec2d, b: Vec2d, c: Vec2d, epsilon: f64) -> Self {
        let center = circle_center(a, b, c, epsilon);
        Self {
            center,
            radius2: (a - center).squared_norm(),
        }
    }

    pub fn invalid(&self) -> bool {
        self.radius2 < 0.0
    }
    pub fn valid(&self) -> bool {
        !self.invalid()
    }
    pub fn contains(&self, p: Vec2d) -> bool {
        (p - self.center).squared_norm() < self.radius2
    }
    pub fn contains_eps2(&self, p: Vec2d, epsilon2: f64) -> bool {
        (p - self.center).squared_norm() < self.radius2 + epsilon2
    }
    pub fn inflated(&self, epsilon: f64) -> Self {
        debug_assert!(self.radius2 >= 0.0);
        let r = self.radius2.sqrt() + epsilon;
        Self {
            center: self.center,
            radius2: r * r,
        }
    }
    pub fn make_invalid() -> Self {
        Self {
            center: Vec2d::new(0.0, 0.0),
            radius2: -1.0,
        }
    }
}

impl Default for CircleSq {
    fn default() -> Self {
        Self {
            center: Vec2d::new(0.0, 0.0),
            radius2: 0.0,
        }
    }
}

/// `Geometry::Circle<Vector>`, i.e. upstream's `Circled` for `Vec2d`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Circle {
    pub center: Vec2d,
    pub radius: f64,
}

/// `Geometry::Circled`.
pub type Circled = Circle;

impl Circle {
    pub fn new(center: Vec2d, radius: f64) -> Self {
        Self { center, radius }
    }

    /// `Circle(const Vector &a, const Vector &b)`.
    pub fn from_two_points(a: Vec2d, b: Vec2d) -> Self {
        let center = (a + b) * 0.5;
        Self {
            center,
            radius: (a - center).norm(),
        }
    }

    /// `Circle(a, b, c, epsilon)`.
    pub fn from_three_points(a: Vec2d, b: Vec2d, c: Vec2d, epsilon: f64) -> Self {
        Self::from(CircleSq::from_three_points(a, b, c, epsilon))
    }

    pub fn invalid(&self) -> bool {
        self.radius < 0.0
    }
    pub fn valid(&self) -> bool {
        !self.invalid()
    }
    pub fn contains(&self, p: Vec2d) -> bool {
        (p - self.center).squared_norm() <= self.radius * self.radius
    }
    pub fn contains_eps(&self, p: Vec2d, epsilon: f64) -> bool {
        let re = self.radius + epsilon;
        (p - self.center).squared_norm() < re * re
    }
    pub fn inflated(&self, epsilon: f64) -> Self {
        debug_assert!(self.radius >= 0.0);
        Self {
            center: self.center,
            radius: self.radius + epsilon,
        }
    }
    pub fn make_invalid() -> Self {
        Self {
            center: Vec2d::new(0.0, 0.0),
            radius: -1.0,
        }
    }
}

impl Default for Circle {
    fn default() -> Self {
        Self {
            center: Vec2d::new(0.0, 0.0),
            radius: 0.0,
        }
    }
}

impl From<CircleSq> for Circle {
    /// `explicit Circle(const CircleSq<Vector2> &c)`.
    ///
    /// Upstream quirk, preserved: a *negative* `radius2` is copied to `radius`
    /// verbatim rather than square-rooted, which is how `make_invalid()`
    /// (`radius2 = -1`) survives the conversion as `radius = -1`. `radius2 == 0`
    /// also takes that branch and yields 0, which agrees with `sqrt(0)`.
    fn from(c: CircleSq) -> Self {
        Self {
            center: c.center,
            radius: if c.radius2 <= 0.0 {
                c.radius2
            } else {
                c.radius2.sqrt()
            },
        }
    }
}

// ---------------------------------------------------------------------------
// Taubin-Newton circle regression
// ---------------------------------------------------------------------------

/// `Geometry::circle_center_taubin_newton(const Vec2ds &input, size_t cycles)`.
///
/// Adapted from "Circular and Linear Regression: Fitting circles and lines by
/// least squares", p. 126. Returns the center of the circle on which all input
/// points lie.
///
/// Upstream quirks, preserved:
///
/// * If a Newton step increases `|y|` the fit is declared to be going the wrong
///   way and `(NaN, NaN)` is returned (upstream also logs an error).
/// * The convergence test is `|(xnew - xold) / xnew| < 1e-12` — it divides by the
///   *new* iterate, so a step that lands exactly on zero yields an infinity that
///   compares false and simply keeps iterating.
/// * Convergence is signalled by assigning `i = cycles` inside the loop body,
///   before `++i`, so the loop is left after the current iteration completes.
pub fn circle_center_taubin_newton(input: &[Vec2d], cycles: usize) -> Vec2d {
    // Calculate the centroid of the data set.
    let sum = input.iter().fold(Vec2d::new(0.0, 0.0), |acc, &p| acc + p);
    let n = input.len();
    let n_flt = n as f64;
    let centroid = sum / n_flt;

    // Compute the normalized moments of the data set.
    let (mut mxx, mut myy, mut mxy, mut mxz, mut myz, mut mzz) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    for it in input {
        // Center / normalize the data.
        let xi = it.x - centroid.x;
        let yi = it.y - centroid.y;
        let zi = xi * xi + yi * yi;
        mxy += xi * yi;
        mxx += xi * xi;
        myy += yi * yi;
        mxz += xi * zi;
        myz += yi * zi;
        mzz += zi * zi;
    }

    // Divide by the number of points to get the moments.
    mxx /= n_flt;
    myy /= n_flt;
    mxy /= n_flt;
    mxz /= n_flt;
    myz /= n_flt;
    mzz /= n_flt;

    // Coefficients of the characteristic polynomial for the circle, eq. 5.60.
    let mz = mxx + myy; // xx + yy = z
    let cov_xy = mxx * myy - mxy * mxy;
    let c3 = 4.0 * mz;
    let c2 = -3.0 * (mz * mz) - mzz;
    let c1 = mz * (mzz - (mz * mz)) + 4.0 * mz * cov_xy - (mxz * mxz) - (myz * myz);
    let c0 = (mxz * mxz) * myy + (myz * myz) * mxx - 2.0 * mxz * myz * mxy - cov_xy * (mzz - (mz * mz));

    let c22 = c2 + c2;
    let c33 = c3 + c3 + c3;

    // Solve the characteristic polynomial with Newton's method.
    let mut xnew = 0.0f64;
    let mut ynew = 1e20f64;

    let mut i = 0usize;
    while i < cycles {
        let yold = ynew;
        ynew = c0 + xnew * (c1 + xnew * (c2 + xnew * c3));
        if ynew.abs() > yold.abs() {
            // "Geometry: Fit is going in the wrong direction."
            return Vec2d::new(f64::NAN, f64::NAN);
        }
        let dy = c1 + xnew * (c22 + xnew * c33);

        let xold = xnew;
        xnew = xold - (ynew / dy);

        if ((xnew - xold) / xnew).abs() < 1e-12 {
            // Converged, we're done here.
            i = cycles;
        }

        if xnew < 0.0 {
            // Reset, we went negative.
            xnew = 0.0;
        }
        i = i.wrapping_add(1);
    }

    // Compute the determinant and the circle's parameters now that we've solved.
    let det = xnew * xnew - xnew * mz + cov_xy;

    let center = Vec2d::new(mxz * (myy - xnew) - myz * mxy, myz * (mxx - xnew) - mxz * mxy) / (det * 2.0);
    center + centroid
}

/// `Geometry::circle_center_taubin_newton(const Points&, size_t)`: unscale, fit,
/// re-scale.
pub fn circle_center_taubin_newton_points(input: &Points, cycles: usize) -> Point {
    let tmp: Vec2ds = input
        .iter()
        .map(|p| Vec2d::new(unscale(p.x), unscale(p.y)))
        .collect();
    let center = circle_center_taubin_newton(&tmp, cycles);
    Point::new_scale(center.x, center.y)
}

/// `Geometry::circle_taubin_newton(const Vec2ds &input, size_t cycles)`: the fit
/// center plus the *mean* distance from it as the radius.
pub fn circle_taubin_newton(input: &[Vec2d], cycles: usize) -> Circled {
    if input.len() < 3 {
        Circled::make_invalid()
    } else {
        let center = circle_center_taubin_newton(input, cycles);
        let mut radius = input.iter().fold(0.0, |acc, &pt| (pt - center).norm() + acc);
        radius /= input.len() as f64;
        Circled { center, radius }
    }
}

// ---------------------------------------------------------------------------
// RANSAC
// ---------------------------------------------------------------------------

/// A deterministic stand-in for `std::mt19937` seeded with its default seed.
///
/// Upstream constructs `std::mt19937 rng;` (default seed 5489) and drives
/// `std::sample`. `std::sample`'s selection algorithm is implementation-defined,
/// so an exact bit-match with any particular C++ standard library is not
/// achievable; this port uses a full MT19937 with the same default seed and the
/// selection-sampling algorithm libstdc++ uses for forward iterators, so the
/// result is deterministic and stable across runs and platforms.
struct Mt19937 {
    mt: [u32; 624],
    index: usize,
}

impl Mt19937 {
    fn new(seed: u32) -> Self {
        let mut mt = [0u32; 624];
        mt[0] = seed;
        for i in 1..624 {
            mt[i] = 1_812_433_253u32
                .wrapping_mul(mt[i - 1] ^ (mt[i - 1] >> 30))
                .wrapping_add(i as u32);
        }
        Self { mt, index: 624 }
    }

    fn generate(&mut self) {
        for i in 0..624 {
            let y = (self.mt[i] & 0x8000_0000) | (self.mt[(i + 1) % 624] & 0x7fff_ffff);
            self.mt[i] = self.mt[(i + 397) % 624] ^ (y >> 1);
            if y % 2 != 0 {
                self.mt[i] ^= 2_567_483_615;
            }
        }
        self.index = 0;
    }

    fn next_u32(&mut self) -> u32 {
        if self.index >= 624 {
            self.generate();
        }
        let mut y = self.mt[self.index];
        y ^= y >> 11;
        y ^= (y << 7) & 2_636_928_640;
        y ^= (y << 15) & 4_022_730_752;
        y ^= y >> 18;
        self.index += 1;
        y
    }

    /// Uniform in `[0, n)`.
    fn below(&mut self, n: usize) -> usize {
        debug_assert!(n > 0);
        (self.next_u32() as usize) % n
    }
}

/// `Geometry::circle_ransac(const Vec2ds &input, size_t iterations, double *min_error)`.
///
/// Returns the best-fitting circle over `iterations` random three-point samples,
/// scoring each candidate by the maximum absolute radial residual over *all*
/// input points. `min_error` receives that best score.
pub fn circle_ransac(input: &[Vec2d], iterations: usize, min_error: Option<&mut f64>) -> Circled {
    if input.len() < 3 {
        return Circled::make_invalid();
    }

    let mut rng = Mt19937::new(5489);
    let mut samples: Vec<Vec2d> = Vec::new();
    let mut circle_best = Circled::make_invalid();
    let mut err_min = f64::MAX;
    for _iter in 0..iterations {
        samples.clear();
        // `std::sample(input.begin(), input.end(), back_inserter(samples), 3, rng)`:
        // selection sampling of 3 elements, preserving input order.
        let mut k = 3usize.min(input.len());
        let mut remaining = input.len();
        for &p in input {
            if k == 0 {
                break;
            }
            if rng.below(remaining) < k {
                samples.push(p);
                k -= 1;
            }
            remaining -= 1;
        }
        if samples.len() < 3 {
            continue;
        }
        let center = circle_center(samples[0], samples[1], samples[2], EPSILON);
        let mut radius = input.iter().fold(0.0, |acc, &pt| (pt - center).norm() + acc);
        radius /= input.len() as f64;
        let c = Circled { center, radius };
        let mut err = 0.0f64;
        for &pt in input {
            err = err.max(((pt - c.center).norm() - c.radius).abs());
        }
        if err < err_min {
            err_min = err;
            circle_best = c;
        }
    }
    if let Some(slot) = min_error {
        *slot = err_min;
    }
    circle_best
}

// ---------------------------------------------------------------------------
// Welzl smallest enclosing circle
// ---------------------------------------------------------------------------

/// `Geometry::smallest_enclosing_circle2_welzl<Vector, Points>(points, epsilon)`.
///
/// Randomized algorithm by Emo Welzl, working with squared radii for efficiency.
/// The returned circle radius is inflated by `epsilon`.
pub fn smallest_enclosing_circle2_welzl(points: &[Vec2d], epsilon: f64) -> CircleSq {
    let mut circle = CircleSq::default();

    if !points.is_empty() {
        let p0 = points[0];
        if points.len() == 1 {
            circle.center = p0;
            circle.radius2 = epsilon * epsilon;
        } else {
            circle = CircleSq::from_two_points(p0, points[1]).inflated(epsilon);
            for i in 2..points.len() {
                let p = points[i];
                if !circle.contains(p) {
                    // p is the first point on the smallest circle enclosing
                    // points[0..i].
                    circle = CircleSq::from_two_points(p0, p).inflated(epsilon);
                    for j in 1..i {
                        let q = points[j];
                        if !circle.contains(q) {
                            // q is the second point on the smallest circle
                            // enclosing points[0..i].
                            circle = CircleSq::from_two_points(p, q).inflated(epsilon);
                            for r in points.iter().take(j) {
                                if !circle.contains(*r) {
                                    circle = CircleSq::from_three_points(p, q, *r, epsilon).inflated(epsilon);
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    circle
}

/// `Geometry::smallest_enclosing_circle_welzl<Vector, Points>(points, epsilon)`.
pub fn smallest_enclosing_circle_welzl(points: &[Vec2d], epsilon: f64) -> Circled {
    Circled::from(smallest_enclosing_circle2_welzl(points, epsilon))
}

/// `Geometry::smallest_enclosing_circle_welzl(const Points &points)`: the scaled
/// overload, inflating by `SCALED_EPSILON`.
pub fn smallest_enclosing_circle_welzl_points(points: &Points) -> Circled {
    let pts: Vec2ds = points
        .iter()
        .map(|p| Vec2d::new(p.x as f64, p.y as f64))
        .collect();
    smallest_enclosing_circle_welzl(&pts, scaled_epsilon())
}

// ---------------------------------------------------------------------------
// Ray / circle intersections
// ---------------------------------------------------------------------------

/// `Geometry::ray_circle_intersections_r2_lv2_c(r2, a, b, lv2, c, out)`: the
/// intersections of the circle of squared radius `r2` centered at the origin with
/// the line `a*x + b*y + c = 0`, where `lv2 == a*a + b*b`.
///
/// Returns the number of intersections (0, 1 or 2) and writes both into `out`.
/// Don't call this with a nearly zero-length direction vector.
pub fn ray_circle_intersections_r2_lv2_c(
    r2: f64,
    a: f64,
    b: f64,
    lv2: f64,
    c: f64,
    out: &mut (Vec2d, Vec2d),
) -> i32 {
    let x0 = -a * c;
    let y0 = -b * c;
    let d2 = r2 * lv2 - c * c;
    if d2 < 0.0 {
        return 0;
    }
    let d = d2.sqrt();
    out.0 = Vec2d::new((x0 + b * d) / lv2, (y0 - a * d) / lv2);
    out.1 = Vec2d::new((x0 - b * d) / lv2, (y0 + a * d) / lv2);
    if d == 0.0 {
        1
    } else {
        2
    }
}

/// `Geometry::ray_circle_intersections(r, a, b, c, out)`.
///
/// Upstream quirk, **not** reproducible verbatim: the C++ body calls
/// `ray_circle_intersections_r2_lv2_c2(...)` — a name that does not exist in the
/// header (note the trailing `2`) — and its early-out spells `return false;` from
/// an `int`-returning function. The template is never instantiated upstream, so
/// neither mistake breaks the build. This port calls the real helper and returns
/// `0` for the degenerate case, which is what `false` would have converted to.
pub fn ray_circle_intersections(r: f64, a: f64, b: f64, c: f64, out: &mut (Vec2d, Vec2d)) -> i32 {
    let lv2 = a * a + b * b;
    let se = scaled_epsilon();
    if lv2 < se * se {
        // FIXME what is the correct epsilon? What if the line touches the circle?
        return 0;
    }
    ray_circle_intersections_r2_lv2_c(r * r, a, b, lv2, c, out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn v(x: f64, y: f64) -> Vec2d {
        Vec2d::new(x, y)
    }

    #[test]
    fn circumcenter_of_a_right_triangle() {
        // Right angle at the origin: the circumcenter is the hypotenuse midpoint.
        let c = circle_center(v(0.0, 0.0), v(4.0, 0.0), v(0.0, 3.0), EPSILON);
        assert!((c.x - 2.0).abs() < 1e-9);
        assert!((c.y - 1.5).abs() < 1e-9);
    }

    #[test]
    fn circumcenter_of_collinear_points_is_the_far_pair_midpoint() {
        // a=(0,0), b=(1,0), c=(5,0): lb = 1, lc = 25, lbc = 16 ->
        // `lc > lb && lc > lbc` -> midpoint of a and csrc = (2.5, 0).
        let c = circle_center(v(0.0, 0.0), v(1.0, 0.0), v(5.0, 0.0), EPSILON);
        assert!((c.x - 2.5).abs() < 1e-9);
        assert!(c.y.abs() < 1e-9);

        // a=(2,0), b=(0,0), c=(1,0): lb = 4, lc = 1, lbc = 1 ->
        // `lb > lc && lb > lbc` -> midpoint of a and bsrc = (1, 0).
        let c = circle_center(v(2.0, 0.0), v(0.0, 0.0), v(1.0, 0.0), EPSILON);
        assert!((c.x - 1.0).abs() < 1e-9);
    }

    #[test]
    fn circle_sq_to_circle_keeps_invalid_marker() {
        let inv = CircleSq::make_invalid();
        assert!(inv.invalid());
        let c = Circled::from(inv);
        assert!(c.invalid());
        assert_eq!(c.radius, -1.0);
    }

    #[test]
    fn taubin_newton_recovers_a_known_circle() {
        // Points sampled on the circle of radius 5 centered at (3, -2).
        let center = v(3.0, -2.0);
        let r = 5.0;
        let input: Vec2ds = (0..16)
            .map(|i| {
                let a = std::f64::consts::TAU * (i as f64) / 16.0;
                center + v(r * a.cos(), r * a.sin())
            })
            .collect();
        let c = circle_taubin_newton(&input, 20);
        assert!(c.valid());
        assert!((c.center.x - 3.0).abs() < 1e-6, "cx = {}", c.center.x);
        assert!((c.center.y + 2.0).abs() < 1e-6, "cy = {}", c.center.y);
        assert!((c.radius - 5.0).abs() < 1e-6, "r = {}", c.radius);
    }

    #[test]
    fn taubin_newton_needs_three_points() {
        assert!(circle_taubin_newton(&[v(0.0, 0.0), v(1.0, 0.0)], 20).invalid());
    }

    #[test]
    fn ransac_recovers_a_known_circle() {
        let center = v(-1.0, 4.0);
        let r = 2.5;
        let input: Vec2ds = (0..24)
            .map(|i| {
                let a = std::f64::consts::TAU * (i as f64) / 24.0;
                center + v(r * a.cos(), r * a.sin())
            })
            .collect();
        let mut err = 0.0;
        let c = circle_ransac(&input, 20, Some(&mut err));
        assert!(c.valid());
        assert!((c.radius - 2.5).abs() < 1e-6, "r = {}", c.radius);
        assert!(err < 1e-6, "err = {err}");
    }

    #[test]
    fn ransac_is_deterministic() {
        let input: Vec2ds = (0..12)
            .map(|i| {
                let a = std::f64::consts::TAU * (i as f64) / 12.0;
                v(a.cos(), a.sin())
            })
            .collect();
        let a = circle_ransac(&input, 10, None);
        let b = circle_ransac(&input, 10, None);
        assert_eq!(a, b);
    }

    #[test]
    fn welzl_encloses_every_point() {
        let pts = vec![
            v(0.0, 0.0),
            v(10.0, 0.0),
            v(10.0, 10.0),
            v(0.0, 10.0),
            v(5.0, 5.0),
            v(3.0, 7.0),
        ];
        let c = smallest_enclosing_circle_welzl(&pts, 1e-9);
        assert!(c.valid());
        for &p in &pts {
            assert!((p - c.center).norm() <= c.radius + 1e-6, "point {p:?} outside");
        }
        // The smallest enclosing circle of the square is its circumcircle.
        assert!((c.radius - (50.0f64).sqrt()).abs() < 1e-6, "r = {}", c.radius);
    }

    #[test]
    fn welzl_handles_zero_and_one_point() {
        let empty: Vec2ds = Vec::new();
        let c = smallest_enclosing_circle2_welzl(&empty, 1.0);
        assert_eq!(c.radius2, 0.0);
        let one = vec![v(2.0, 3.0)];
        let c = smallest_enclosing_circle2_welzl(&one, 2.0);
        assert_eq!(c.center, v(2.0, 3.0));
        assert_eq!(c.radius2, 4.0);
    }

    #[test]
    fn ray_circle_intersections_unit_circle_through_origin() {
        // Line x = 0 (a = 1, b = 0, c = 0) meets the unit circle at (0, +-1).
        let mut out = (v(0.0, 0.0), v(0.0, 0.0));
        let n = ray_circle_intersections_r2_lv2_c(1.0, 1.0, 0.0, 1.0, 0.0, &mut out);
        assert_eq!(n, 2);
        assert!((out.0.y.abs() - 1.0).abs() < 1e-12);
        assert!((out.1.y + out.0.y).abs() < 1e-12);

        // Tangent line x = 1 -> exactly one intersection.
        let n = ray_circle_intersections_r2_lv2_c(1.0, 1.0, 0.0, 1.0, -1.0, &mut out);
        assert_eq!(n, 1);
        assert!((out.0.x - 1.0).abs() < 1e-12);

        // Line x = 2 misses the unit circle.
        let n = ray_circle_intersections_r2_lv2_c(1.0, 1.0, 0.0, 1.0, -2.0, &mut out);
        assert_eq!(n, 0);
    }

    #[test]
    fn ray_circle_intersections_rejects_degenerate_direction() {
        let mut out = (v(0.0, 0.0), v(0.0, 0.0));
        assert_eq!(ray_circle_intersections(1.0, 0.0, 0.0, 0.0, &mut out), 0);
    }

    #[test]
    fn taubin_newton_points_round_trips_through_scaled_coordinates() {
        // Test coordinates are SCALED: SCALED_EPSILON is 100 scaled units, so raw
        // small integers would all collapse inside tolerance.
        let center = v(3.0, -2.0);
        let r = 5.0;
        let input: Points = (0..16)
            .map(|i| {
                let a = std::f64::consts::TAU * (i as f64) / 16.0;
                Point::new_scale(center.x + r * a.cos(), center.y + r * a.sin())
            })
            .collect();
        let c = circle_center_taubin_newton_points(&input, 20);
        assert!((unscale(c.x) - 3.0).abs() < 1e-3);
        assert!((unscale(c.y) + 2.0).abs() < 1e-3);
    }
}
