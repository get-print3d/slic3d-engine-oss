//! Port of libslic3r/Geometry/ConvexHull.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! Andrew's monotone chain 2D convex hull, the `Polygons` / `ExPolygons` /
//! `Polylines` / `Pointf3s` overloads, the rotating-calipers
//! `convex_polygons_intersect` predicate and the top/bottom chain decomposition
//! used for O(log n) point-in-convex-polygon queries.
//!
//! Rotating calipers note: upstream's `rotcalip::cmp_angles` computes in
//! `boost::multiprecision::int128_t` / `int256_t` because the products of scaled
//! `coord_t` (i64) coordinates overflow 64 bits. Rust's widest integer is `i128`,
//! so `cmp_angles` here takes an exact `i128` path whenever the products fit and
//! falls back to `f64` above that. See [`rotcalip::cmp_angles`].

use crate::expolygon::ExPolygons;
use crate::libslic3r::CoordT;
use crate::point::{cross2, Point, Pointf3s, Points, Vec2d, Vec3d};
use crate::polygon::{Polygon, Polygons};
use crate::polyline::Polylines;

use super::{orient, Orientation};

// ---------------------------------------------------------------------------
// Monotone chain convex hull
// ---------------------------------------------------------------------------

/// `Geometry::convex_hull(Points pts)`: Andrew's monotone chain 2D convex hull.
///
/// Returns an empty polygon for fewer than three *distinct* input points, exactly
/// as upstream does (`n >= 3` is tested after the duplicate removal).
///
/// Upstream quirk, preserved: the orientation predicate is called with the
/// *candidate* point first — `orient(pts[i], hull[k-2], hull[k-1])` rather than
/// the textbook `orient(hull[k-2], hull[k-1], pts[i])`. The two spellings are
/// cyclic rotations of the same triangle, so the sign agrees, but the argument
/// order is kept so the collinear/overflow behaviour of [`super::orient`] is
/// bit-identical.
pub fn convex_hull(mut pts: Points) -> Polygon {
    pts.sort_by_key(|a| (a.x, a.y));
    pts.dedup_by(|a, b| a.x == b.x && a.y == b.y);

    let mut hull = Polygon::new();
    let n = pts.len();
    if n >= 3 {
        let mut k = 0usize;
        hull.points.resize(2 * n, Point::new(0, 0));
        // Build lower hull.
        for &p in pts.iter() {
            while k >= 2 && orient(p, hull.points[k - 2], hull.points[k - 1]) != Orientation::Ccw {
                k -= 1;
            }
            hull.points[k] = p;
            k += 1;
        }
        // Build upper hull.
        let t = k + 1;
        for i in (0..=n - 2).rev() {
            let p = pts[i];
            while k >= t && orient(p, hull.points[k - 2], hull.points[k - 1]) != Orientation::Ccw {
                k -= 1;
            }
            hull.points[k] = p;
            k += 1;
        }
        hull.points.truncate(k);
        debug_assert_eq!(hull.points.first(), hull.points.last());
        hull.points.pop();
    }
    hull
}

/// `Geometry::convex_hull(Pointf3s points)`: the 2D hull of the XY projection,
/// carrying the original Z of each retained point.
///
/// Upstream quirk, preserved: the orientation tests scale the doubles back to
/// integer coordinates via `Point::new_scale`, so the hull of a `Pointf3s` can
/// differ from the hull of the same points computed in `double`. Also, unlike the
/// `Points` overload, no duplicate removal happens first.
pub fn convex_hull_3d(mut points: Pointf3s) -> Pointf3s {
    debug_assert!(points.len() >= 3);
    points.sort_by(|a, b| {
        a.x.partial_cmp(&b.x)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| a.y.partial_cmp(&b.y).unwrap_or(std::cmp::Ordering::Equal))
    });

    let n = points.len();
    let mut k = 0usize;
    let mut hull: Pointf3s = Pointf3s::new();

    if n >= 3 {
        hull.resize(2 * n, Vec3d::new(0.0, 0.0, 0.0));

        // Build lower hull.
        for pt3 in points.iter() {
            let p = Point::new_scale(pt3.x, pt3.y);
            while k >= 2 {
                let k1 = Point::new_scale(hull[k - 1].x, hull[k - 1].y);
                let k2 = Point::new_scale(hull[k - 2].x, hull[k - 2].y);
                if orient(p, k2, k1) != Orientation::Ccw {
                    k -= 1;
                } else {
                    break;
                }
            }
            hull[k] = *pt3;
            k += 1;
        }

        // Build upper hull.
        let t = k + 1;
        for i in (0..=n - 2).rev() {
            let p = Point::new_scale(points[i].x, points[i].y);
            while k >= t {
                let k1 = Point::new_scale(hull[k - 1].x, hull[k - 1].y);
                let k2 = Point::new_scale(hull[k - 2].x, hull[k - 2].y);
                if orient(p, k2, k1) != Orientation::Ccw {
                    k -= 1;
                } else {
                    break;
                }
            }
            hull[k] = points[i];
            k += 1;
        }

        hull.truncate(k);
        hull.pop();
    }

    hull
}

/// `Geometry::convex_hull(const Polygons &polygons)`.
pub fn convex_hull_polygons(polygons: &[Polygon]) -> Polygon {
    let mut pp: Points = Points::new();
    for p in polygons {
        pp.extend_from_slice(&p.points);
    }
    convex_hull(pp)
}

/// `Geometry::convex_hull(const ExPolygons &expolygons)`: contours only, holes are
/// irrelevant to the hull.
pub fn convex_hull_expolygons(expolygons: &ExPolygons) -> Polygon {
    let sz: usize = expolygons.iter().map(|e| e.contour.points.len()).sum();
    let mut pp: Points = Points::with_capacity(sz);
    for expoly in expolygons {
        pp.extend_from_slice(&expoly.contour.points);
    }
    convex_hull(pp)
}

/// `Geometry::convex_hulll(const Polylines &polylines)` (upstream really does
/// spell it with three `l`s).
pub fn convex_hulll(polylines: &Polylines) -> Polygon {
    let sz: usize = polylines.iter().map(|p| p.points.len()).sum();
    let mut pp: Points = Points::with_capacity(sz);
    for polyline in polylines {
        pp.extend_from_slice(&polyline.points);
    }
    convex_hull(pp)
}

/// Alias for [`convex_hull`] under the name the `TriangleMesh` /
/// `its_convex_hull_2d` callers use.
pub fn convex_hull_2d(pts: Points) -> Polygon {
    convex_hull(pts)
}

/// `its_convex_hull_2d_above`'s geometry half: the XY projection of every vertex
/// at or above `z`, scaled to `Point`s, hulled.
///
/// The mesh-side entry points (`TriangleMesh::convex_hull`,
/// `its_convex_hull_2d_above`) live in `triangle_mesh.rs`.
pub fn convex_hull_2d_above(vertices: &[Vec3d], z: f64) -> Polygon {
    let mut pts = Points::with_capacity(vertices.len());
    for v in vertices {
        if v.z >= z {
            pts.push(Point::new_scale(v.x, v.y));
        }
    }
    convex_hull(pts)
}

/// Like [`convex_hull_2d_above`] but applying an explicit scaling factor and
/// returning the raw points instead of the hull.
pub fn points_above_z(vertices: &[Vec3d], z: f64, trafo_scale: f64) -> Points {
    let mut out = Points::new();
    for v in vertices {
        if v.z >= z {
            out.push(Point::new(
                (v.x * trafo_scale) as CoordT,
                (v.y * trafo_scale) as CoordT,
            ));
        }
    }
    out
}

// ---------------------------------------------------------------------------
// Rotating calipers (`namespace rotcalip`)
// ---------------------------------------------------------------------------

pub mod rotcalip {
    use super::*;

    /// `rotcalip::magnsq<Scalar>`.
    #[inline]
    pub fn magnsq(p: Point) -> i128 {
        (p.x as i128) * (p.x as i128) + (p.y as i128) * (p.y as i128)
    }

    /// `rotcalip::dot<Scalar>`.
    #[inline]
    pub fn dot(a: Point, b: Point) -> i128 {
        (a.x as i128) * (b.x as i128) + (a.y as i128) * (b.y as i128)
    }

    /// `rotcalip::dotperp<Scalar>`.
    #[inline]
    pub fn dotperp(a: Point, b: Point) -> i128 {
        (a.x as i128) * (b.y as i128) - (a.y as i128) * (b.x as i128)
    }

    /// `rotcalip::cmp_angles(dir, dirA, dirB)`.
    ///
    /// Compares the angle enclosed by `dir` and `dirA` (alpha) against the angle
    /// enclosed by `-dir` and `dirB` (beta). Returns -1 if alpha < beta, 0 if
    /// equal, 1 if alpha > beta. `dir` is reversed for beta because it represents
    /// the opposite side of a caliper.
    ///
    /// Upstream computes `dcosa = magnsq(dirB) * |dotA| * dotA` in
    /// `boost::multiprecision::int256_t`. Rust's widest integer is `i128`, so this
    /// port uses `i128` when every factor provably fits — which covers all
    /// realistic scaled build-plate coordinates — and falls back to `f64` above
    /// that. The `f64` fallback can only mis-order pairs whose exact comparison
    /// differs by less than one part in 2^53.
    pub fn cmp_angles(dir: Point, dir_a: Point, dir_b: Point) -> i32 {
        let dot_a = dot(dir, dir_a);
        let dot_b = dot(-dir, dir_b);
        let ma = magnsq(dir_a);
        let mb = magnsq(dir_b);

        let exact = |m: i128, d: i128| -> Option<i128> { m.checked_mul(d.checked_abs()?)?.checked_mul(d) };
        if let (Some(dcosa), Some(dcosb)) = (exact(mb, dot_a), exact(ma, dot_b)) {
            return match dcosa.cmp(&dcosb) {
                std::cmp::Ordering::Greater => -1,
                std::cmp::Ordering::Less => 1,
                std::cmp::Ordering::Equal => 0,
            };
        }

        let dcosa = (mb as f64) * (dot_a as f64).abs() * (dot_a as f64);
        let dcosb = (ma as f64) * (dot_b as f64).abs() * (dot_b as f64);
        let diff = dcosa - dcosb;
        if diff > 0.0 {
            -1
        } else if diff < 0.0 {
            1
        } else {
            0
        }
    }

    /// `rotcalip::Idx`: a cursor into one of the two polygons being compared.
    ///
    /// Upstream stores a `const Polygon*`; the two calipers may point at either
    /// input and the algorithm compares those pointers for identity, so this port
    /// carries a `poly_b` tag alongside the index and resolves it through [`Pair`].
    #[derive(Clone, Copy)]
    pub struct Idx {
        pub idx: usize,
        /// `false` = the first polygon, `true` = the second (upstream's pointer
        /// identity).
        pub poly_b: bool,
    }

    /// The pair of polygons an [`Idx`] resolves against.
    pub struct Pair<'a> {
        pub a: &'a Polygon,
        pub b: &'a Polygon,
    }

    impl<'a> Pair<'a> {
        #[inline]
        pub fn poly(&self, i: &Idx) -> &'a Polygon {
            if i.poly_b {
                self.b
            } else {
                self.a
            }
        }
        #[inline]
        pub fn next(&self, i: &Idx) -> usize {
            (i.idx + 1) % self.poly(i).points.len()
        }
        #[inline]
        pub fn inc(&self, i: &mut Idx) -> usize {
            i.idx = (i.idx + 1) % self.poly(i).points.len();
            i.idx
        }
        #[inline]
        pub fn prev_dir(&self, i: &Idx) -> Point {
            let p = self.poly(i);
            let n = p.points.len();
            self.pt(i) - p.points[(i.idx + n - 1) % n]
        }
        #[inline]
        pub fn pt(&self, i: &Idx) -> Point {
            self.poly(i).points[i.idx]
        }
        #[inline]
        pub fn dir(&self, i: &Idx) -> Point {
            self.poly(i).points[self.next(i)] - self.pt(i)
        }
        #[inline]
        pub fn next_dir(&self, i: &Idx) -> Point {
            let p = self.poly(i);
            let n = p.points.len();
            p.points[(i.idx + 2) % n] - p.points[self.next(i)]
        }
    }

    /// `rotcalip::AntipodalVisitMode`.
    #[derive(Clone, Copy, PartialEq, Eq)]
    pub enum AntipodalVisitMode {
        Full,
        EdgesOnly,
    }

    /// `rotcalip::visit_antipodals`: visit every antipodal pair starting from the
    /// (assumed valid, not checked) `ia`/`ib` pair. The callback returns `false`
    /// to stop.
    pub fn visit_antipodals<F>(
        pair: &Pair<'_>,
        ia: &mut Idx,
        ib: &mut Idx,
        mode: AntipodalVisitMode,
        mut f: F,
    ) where
        F: FnMut(usize, usize, Point) -> bool,
    {
        // Set the current caliper direction to be the lower edge angle from X.
        let mut cmp = cmp_angles(pair.prev_dir(ia), pair.dir(ia), pair.dir(ib));
        // Mirrors upstream's `current = cmp <= 0 ? &ia : &ib`.
        let mut current_is_a = cmp <= 0;
        let initial_is_a = current_is_a;
        let mut visitor_continue = true;

        let start = if initial_is_a { ia.idx } else { ib.idx };
        let mut finished = false;

        while visitor_continue && !finished {
            let cur_dir = if current_is_a { pair.dir(ia) } else { -pair.dir(ib) };
            visitor_continue = f(ia.idx, ib.idx, cur_dir);

            // Parallel edges encountered: an additional pair of antipodals can be
            // yielded.
            if mode == AntipodalVisitMode::Full && cmp == 0 && visitor_continue {
                let a_i = if current_is_a { ia.idx } else { pair.next(ia) };
                let b_i = if !current_is_a { ib.idx } else { pair.next(ib) };
                visitor_continue = f(a_i, b_i, cur_dir);
            }

            cmp = if current_is_a {
                cmp_angles(pair.dir(ia), pair.next_dir(ia), pair.dir(ib))
            } else {
                cmp_angles(pair.dir(ib), pair.next_dir(ib), pair.dir(ia))
            };

            if current_is_a {
                pair.inc(ia);
            } else {
                pair.inc(ib);
            }
            if cmp > 0 {
                current_is_a = !current_is_a;
            }

            let initial_idx = if initial_is_a { ia.idx } else { ib.idx };
            if initial_idx == start {
                finished = true;
            }
        }
    }
}

/// `Geometry::convex_polygons_intersect(A, B)`: true if the intersection of the
/// two convex polygons is not an empty set.
///
/// Upstream quirk, preserved: the bounding-box early-out is commented out in the
/// C++ source (`// if (!bbA.overlap(bbB)) return false;`), so upstream computes
/// both boxes and then discards them. They are not computed at all here, which
/// cannot change the result.
pub fn convex_polygons_intersect(a: &Polygon, b: &Polygon) -> bool {
    use rotcalip::{visit_antipodals, AntipodalVisitMode, Idx, Pair};

    if a.points.is_empty() || b.points.is_empty() {
        return false;
    }

    /// `struct BB` in upstream: extreme vertex indices of a polygon.
    struct Bb {
        xmin: usize,
        xmax: usize,
        ymin: usize,
        ymax: usize,
    }
    /// `BB::cmpy`.
    fn cmpy(l: Point, u: Point) -> bool {
        l.y < u.y || (l.y == u.y && l.x < u.x)
    }
    /// `Point::operator<`: lexicographic on (x, y).
    fn cmpx(l: Point, u: Point) -> bool {
        l.x < u.x || (l.x == u.x && l.y < u.y)
    }
    fn bb_of(p: &Polygon) -> Bb {
        let mut bb = Bb {
            xmin: 0,
            xmax: 0,
            ymin: 0,
            ymax: 0,
        };
        for i in 0..p.points.len() {
            if cmpx(p.points[i], p.points[bb.xmin]) {
                bb.xmin = i;
            }
            if cmpx(p.points[bb.xmax], p.points[i]) {
                bb.xmax = i;
            }
            if cmpy(p.points[i], p.points[bb.ymin]) {
                bb.ymin = i;
            }
            if cmpy(p.points[bb.ymax], p.points[i]) {
                bb.ymax = i;
            }
        }
        bb
    }

    let ba = bb_of(a);
    let bb = bb_of(b);
    let pair = Pair { a, b };

    // Establish starting antipodals as extreme vertex pairs in X or Y direction
    // which reside on different polygons. If no such pair is found, the two
    // polygons are certainly not disjoint.
    let mut imin = Idx {
        idx: ba.xmin,
        poly_b: false,
    };
    let mut imax = Idx {
        idx: bb.xmax,
        poly_b: true,
    };
    if cmpx(b.points[bb.xmin], pair.pt(&imin)) {
        imin = Idx {
            idx: bb.xmin,
            poly_b: true,
        };
    }
    if cmpx(pair.pt(&imax), a.points[ba.xmax]) {
        imax = Idx {
            idx: ba.xmax,
            poly_b: false,
        };
    }
    if imin.poly_b == imax.poly_b {
        imin = Idx {
            idx: ba.ymin,
            poly_b: false,
        };
        imax = Idx {
            idx: bb.ymax,
            poly_b: true,
        };
        if cmpx(b.points[bb.ymin], pair.pt(&imin)) {
            imin = Idx {
                idx: bb.ymin,
                poly_b: true,
            };
        }
        if cmpx(pair.pt(&imax), a.points[ba.ymax]) {
            imax = Idx {
                idx: ba.ymax,
                poly_b: false,
            };
        }
    }

    if imin.poly_b == imax.poly_b {
        return true;
    }

    // Upstream rebinds `const Polygon &A = imin.poly(), &B = imax.poly()` inside
    // the visitor, i.e. the roles of A and B may be swapped w.r.t. the arguments.
    let pa: &Polygon = if imin.poly_b { b } else { a };
    let pb: &Polygon = if imax.poly_b { b } else { a };

    let visit_pair = Pair { a: pa, b: pb };
    let mut ia = Idx {
        idx: imin.idx,
        poly_b: false,
    };
    let mut ib = Idx {
        idx: imax.idx,
        poly_b: true,
    };

    let mut found_divisor = false;
    visit_antipodals(
        &visit_pair,
        &mut ia,
        &mut ib,
        AntipodalVisitMode::EdgesOnly,
        |ia_i, ib_i, dir| {
            let ref_a = pa.points[(ia_i + 2) % pa.points.len()];
            let ref_b = pb.points[(ib_i + 2) % pb.points.len()];

            let is_left_a = rotcalip::dotperp(dir, ref_a - pa.points[ia_i]) > 0;
            let is_left_b = rotcalip::dotperp(-dir, ref_b - pb.points[ib_i]) > 0;

            // If both reference points are on the left (or right) of their
            // respective support lines and the opposite support line is to the
            // right (or left), the divisor line is found. Only the reference point
            // is tested: by definition, if that is on one side, all other points
            // must be on the same side of a support line.
            let d = rotcalip::dotperp(dir, pb.points[ib_i] - pa.points[ia_i]);
            if d == 0 {
                // The caliper lines are collinear, not just parallel.
                found_divisor = (is_left_a && is_left_b) || (!is_left_a && !is_left_b);
            } else if d > 0 {
                // B is to the left of (A, A+1).
                found_divisor = !is_left_a && !is_left_b;
            } else {
                // B is to the right of (A, A+1).
                found_divisor = is_left_a && is_left_b;
            }

            !found_divisor
        },
    );

    // Intersects if the divisor was not found.
    !found_divisor
}

// ---------------------------------------------------------------------------
// Top / bottom chain decomposition
// ---------------------------------------------------------------------------

/// The result of [`decompose_convex_polygon_top_bottom`]: `(bottom, top)`, both
/// with monotonically increasing x.
pub type TopBottomDecomposition = (Vec<Vec2d>, Vec<Vec2d>);

/// `Geometry::decompose_convex_polygon_top_bottom(const std::vector<Vec2d> &src)`.
///
/// Decomposes a CCW convex polygon into bottom / top chains with monotonically
/// increasing x, an implicit trapezoidal decomposition. O(n).
pub fn decompose_convex_polygon_top_bottom(src: &[Vec2d]) -> TopBottomDecomposition {
    let mut bottom: Vec<Vec2d> = Vec::new();
    let mut top: Vec<Vec2d> = Vec::new();

    if src.is_empty() {
        return (bottom, top);
    }

    // `std::min_element` / `std::max_element` under the lexicographic (x, y)
    // comparator. Both keep the earliest element unless a strictly better one is
    // found, so the loop below reproduces their tie-breaking exactly.
    let lex_less = |l: &Vec2d, r: &Vec2d| l.x < r.x || (l.x == r.x && l.y < r.y);
    let mut left_bottom = 0usize;
    let mut right_top = 0usize;
    for i in 1..src.len() {
        if lex_less(&src[i], &src[left_bottom]) {
            left_bottom = i;
        }
        if lex_less(&src[right_top], &src[i]) {
            right_top = i;
        }
    }

    if left_bottom != right_top {
        if left_bottom < right_top {
            bottom.extend_from_slice(&src[left_bottom..=right_top]);
            top.reserve((src.len() - right_top) + (left_bottom + 1));
            top.extend_from_slice(&src[right_top..]);
            top.extend_from_slice(&src[..=left_bottom]);
        } else {
            bottom.reserve((src.len() - left_bottom) + (right_top + 1));
            bottom.extend_from_slice(&src[left_bottom..]);
            bottom.extend_from_slice(&src[..=right_top]);
            top.extend_from_slice(&src[right_top..=left_bottom]);
        }
        // Remove strictly vertical segments at the end.
        trim_trailing_vertical(&mut bottom);
        trim_trailing_vertical(&mut top);
        top.reverse();
    }

    if top.len() < 2 || bottom.len() < 2 {
        // Invalid.
        top.clear();
        bottom.clear();
    }
    (bottom, top)
}

/// The `for (--it; it != begin && (it - 1)->x() == back().x(); --it);` loop from
/// `decompose_convex_polygon_top_bottom`: drop the run of trailing points that
/// share the last point's x, keeping exactly one of them.
fn trim_trailing_vertical(chain: &mut Vec<Vec2d>) {
    if chain.len() > 1 {
        let back_x = chain[chain.len() - 1].x;
        let mut it = chain.len() - 1;
        while it != 0 && chain[it - 1].x == back_x {
            it -= 1;
        }
        chain.truncate(it + 1);
    }
}

/// `Geometry::inside_convex_polygon(top_bottom_decomposition, pt)`: O(log n)
/// point-in-convex-polygon test.
pub fn inside_convex_polygon(decomposition: &TopBottomDecomposition, pt: Vec2d) -> bool {
    let (bottom, top) = decomposition;
    if bottom.is_empty() || top.is_empty() {
        return false;
    }
    // `std::lower_bound` comparing x only.
    let lower_bound = |v: &[Vec2d]| -> usize { v.partition_point(|q| q.x < pt.x) };
    let it_bottom = lower_bound(bottom);
    let it_top = lower_bound(top);

    if it_bottom == bottom.len() {
        // Above max x.
        debug_assert_eq!(it_top, top.len());
        return false;
    }
    if it_bottom == 0 {
        // Below or at min x.
        if pt.x < bottom[0].x {
            // Below min x.
            return false;
        }
        // At min x.
        debug_assert!(it_top < top.len());
        if it_top >= top.len() {
            return false;
        }
        return pt.y >= bottom[0].y && pt.y <= top[it_top].y;
    }

    // Trapezoid or a triangle.
    debug_assert!(it_top > 0 && it_top < top.len());
    if it_top == 0 || it_top >= top.len() {
        return false;
    }
    let it_top_prev = it_top - 1;
    let it_bottom_prev = it_bottom - 1;
    let det = cross2(
        bottom[it_bottom] - bottom[it_bottom_prev],
        pt - bottom[it_bottom_prev],
    );
    if det < 0.0 {
        return false;
    }
    let det = cross2(top[it_top] - top[it_top_prev], pt - top[it_top_prev]);
    det <= 0.0
}

/// Convenience wrapper: take a CCW convex `Polygon`'s coordinates as doubles and
/// decompose them.
pub fn decompose_convex_polygon_top_bottom_polygon(poly: &Polygon) -> TopBottomDecomposition {
    let src: Vec<Vec2d> = poly
        .points
        .iter()
        .map(|p| Vec2d::new(p.x as f64, p.y as f64))
        .collect();
    decompose_convex_polygon_top_bottom(&src)
}

/// `Polygons` -> hull; kept next to [`convex_hull_polygons`] so both spellings of
/// the upstream overload set resolve.
pub fn convex_hull_of_polygons(polygons: &Polygons) -> Polygon {
    convex_hull_polygons(polygons)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sp(x: f64, y: f64) -> Point {
        Point::new_scale(x, y)
    }

    #[test]
    fn convex_hull_of_a_square_with_interior_points() {
        // A 10x10 mm square plus points strictly inside it and on an edge.
        let pts = vec![
            sp(0.0, 0.0),
            sp(10.0, 0.0),
            sp(10.0, 10.0),
            sp(0.0, 10.0),
            sp(5.0, 5.0),
            sp(2.0, 8.0),
            sp(9.0, 1.0),
            sp(5.0, 0.0), // on the bottom edge: collinear, must be dropped
        ];
        let hull = convex_hull(pts);
        // Andrew's monotone chain starts at the lexicographically smallest point
        // and walks the lower hull first, so the result is CCW from (0,0).
        assert_eq!(
            hull.points,
            vec![sp(0.0, 0.0), sp(10.0, 0.0), sp(10.0, 10.0), sp(0.0, 10.0)]
        );
        assert!(hull.is_counter_clockwise());
    }

    #[test]
    fn convex_hull_hand_computed_pentagon() {
        // Hull is the convex pentagon; (3,3) is strictly inside.
        let pts = vec![
            sp(0.0, 0.0),
            sp(6.0, 0.0),
            sp(8.0, 4.0),
            sp(4.0, 8.0),
            sp(-2.0, 4.0),
            sp(3.0, 3.0),
        ];
        let hull = convex_hull(pts);
        assert_eq!(
            hull.points,
            vec![
                sp(-2.0, 4.0),
                sp(0.0, 0.0),
                sp(6.0, 0.0),
                sp(8.0, 4.0),
                sp(4.0, 8.0),
            ]
        );
    }

    #[test]
    fn convex_hull_degenerate_inputs() {
        assert!(convex_hull(vec![]).points.is_empty());
        assert!(convex_hull(vec![sp(0.0, 0.0)]).points.is_empty());
        assert!(convex_hull(vec![sp(0.0, 0.0), sp(1.0, 1.0)]).points.is_empty());
    }

    #[test]
    fn convex_hull_deduplicates_before_counting() {
        // Four points, only two distinct -> fewer than three distinct -> empty.
        let pts = vec![sp(0.0, 0.0), sp(0.0, 0.0), sp(1.0, 1.0), sp(1.0, 1.0)];
        assert!(convex_hull(pts).points.is_empty());
    }

    #[test]
    fn convex_hull_polygons_and_expolygons_agree() {
        let square = Polygon::from_points(vec![sp(0.0, 0.0), sp(10.0, 0.0), sp(10.0, 10.0), sp(0.0, 10.0)]);
        let other = Polygon::from_points(vec![sp(20.0, 0.0), sp(30.0, 0.0), sp(30.0, 10.0), sp(20.0, 10.0)]);
        let hull = convex_hull_polygons(&[square.clone(), other.clone()]);
        assert_eq!(
            hull.points,
            vec![sp(0.0, 0.0), sp(30.0, 0.0), sp(30.0, 10.0), sp(0.0, 10.0)]
        );

        let expolys = vec![
            crate::expolygon::ExPolygon::from_contour(square),
            crate::expolygon::ExPolygon::from_contour(other),
        ];
        assert_eq!(convex_hull_expolygons(&expolys).points, hull.points);
    }

    #[test]
    fn convex_polygons_intersect_overlapping_and_disjoint() {
        let a = Polygon::from_points(vec![sp(0.0, 0.0), sp(10.0, 0.0), sp(10.0, 10.0), sp(0.0, 10.0)]);
        let overlapping =
            Polygon::from_points(vec![sp(5.0, 5.0), sp(15.0, 5.0), sp(15.0, 15.0), sp(5.0, 15.0)]);
        let disjoint = Polygon::from_points(vec![
            sp(20.0, 20.0),
            sp(30.0, 20.0),
            sp(30.0, 30.0),
            sp(20.0, 30.0),
        ]);
        assert!(convex_polygons_intersect(&a, &overlapping));
        assert!(!convex_polygons_intersect(&a, &disjoint));
    }

    #[test]
    fn inside_convex_polygon_via_decomposition() {
        // CCW square in unscaled coordinates.
        let src = vec![
            Vec2d::new(0.0, 0.0),
            Vec2d::new(10.0, 0.0),
            Vec2d::new(10.0, 10.0),
            Vec2d::new(0.0, 10.0),
        ];
        let decomp = decompose_convex_polygon_top_bottom(&src);
        assert!(decomp.0.len() >= 2 && decomp.1.len() >= 2);
        for w in decomp.0.windows(2) {
            assert!(w[0].x <= w[1].x);
        }
        for w in decomp.1.windows(2) {
            assert!(w[0].x <= w[1].x);
        }
        assert!(inside_convex_polygon(&decomp, Vec2d::new(5.0, 5.0)));
        assert!(!inside_convex_polygon(&decomp, Vec2d::new(-1.0, 5.0)));
        assert!(!inside_convex_polygon(&decomp, Vec2d::new(11.0, 5.0)));
        assert!(!inside_convex_polygon(&decomp, Vec2d::new(5.0, -1.0)));
        assert!(!inside_convex_polygon(&decomp, Vec2d::new(5.0, 11.0)));
    }

    #[test]
    fn convex_hull_3d_projects_to_xy() {
        let pts = vec![
            Vec3d::new(0.0, 0.0, 0.0),
            Vec3d::new(10.0, 0.0, 1.0),
            Vec3d::new(10.0, 10.0, 2.0),
            Vec3d::new(0.0, 10.0, 3.0),
            Vec3d::new(5.0, 5.0, 4.0),
        ];
        let hull = convex_hull_3d(pts);
        assert_eq!(hull.len(), 4);
        for p in &hull {
            assert!(p.x == 0.0 || p.x == 10.0);
        }
    }

    #[test]
    fn convex_hull_2d_above_filters_by_z() {
        let vertices = vec![
            Vec3d::new(0.0, 0.0, 0.0),
            Vec3d::new(100.0, 0.0, 0.0),
            Vec3d::new(0.0, 100.0, 0.0),
            Vec3d::new(0.0, 0.0, 5.0),
            Vec3d::new(10.0, 0.0, 5.0),
            Vec3d::new(0.0, 10.0, 5.0),
        ];
        let hull = convex_hull_2d_above(&vertices, 1.0);
        assert_eq!(hull.points.len(), 3);
        // Only the three vertices above z = 1 mm contribute: area = 50 mm^2.
        let area_mm2 = hull.area() * crate::libslic3r::scaling_factor().powi(2);
        assert!((area_mm2 - 50.0).abs() < 1e-6, "area was {area_mm2}");
    }
}
