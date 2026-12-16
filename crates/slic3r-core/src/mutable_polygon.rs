//! Port of libslic3r/MutablePolygon.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! A polygon implemented as a loop of doubly linked elements. All elements live
//! in a single `Vec`, so integer indices reference the previous and next element
//! and survive a reallocation of the vector.
//!
//! Upstream models the cursors as `MutablePolygon::iterator` /
//! `const_iterator`, which hold a raw pointer back to the polygon and mutate it
//! through that pointer. Here the cursor is a bare index ([`Cursor`]) and every
//! mutating operation is a method on [`MutablePolygon`]; the arithmetic, the
//! free-list reuse and the traversal order are unchanged.
//!
//! `smooth_outward` and its helper `clip_narrow_corner` are adapted upstream from
//! Cura's `ConstPolygonRef::smooth_outward()` / `smooth_corner_complex()` by Tim
//! Kuipers.

use crate::expolygon::{ExPolygon, ExPolygons};
use crate::libslic3r::{scaled, scaled_epsilon, sqr, CoordT};
use crate::point::{cross2, Point, Vec2, Vec2d};
use crate::polygon::{Polygon, Polygons};

/// `MutablePolygon::IndexType`.
pub type IndexType = i32;

type Vec2i64 = Vec2<i64>;

#[derive(Clone, Copy, Debug)]
struct LinkedPoint {
    point: Point,
    prev: IndexType,
    next: IndexType,
}

/// `MutablePolygon::iterator` / `const_iterator`, as a bare index into the
/// polygon's storage. An index of `-1` is an invalid (past the end) cursor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cursor(pub IndexType);

impl Cursor {
    /// `iterator::valid()`.
    #[inline]
    pub fn valid(self) -> bool {
        self.0 >= 0
    }
    /// The invalid cursor (`m_idx == -1`).
    #[inline]
    pub fn invalid() -> Self {
        Cursor(-1)
    }
}

/// `Slic3r::MutablePolygon`.
#[derive(Clone, Debug)]
pub struct MutablePolygon {
    data: Vec<LinkedPoint>,
    /// Number of points in the linked list.
    size: IndexType,
    head: IndexType,
    /// Head of the free list.
    head_free: IndexType,
}

impl Default for MutablePolygon {
    fn default() -> Self {
        MutablePolygon {
            data: Vec::new(),
            size: 0,
            head: -1,
            head_free: -1,
        }
    }
}

impl MutablePolygon {
    #[inline]
    pub fn new() -> Self {
        Self::default()
    }

    /// `MutablePolygon(const Polygon &rhs, size_t reserve = 0)`.
    pub fn from_polygon(rhs: &Polygon, reserve: usize) -> Self {
        let mut out = Self::default();
        out.assign_inner(&rhs.points, reserve);
        out
    }

    /// `MutablePolygon(IT begin, IT end, size_t reserve = 0)`.
    pub fn from_points(points: &[Point], reserve: usize) -> Self {
        let mut out = Self::default();
        out.assign_inner(points, reserve);
        out
    }

    /// `assign(IT begin, IT end, size_t reserve = 0)`.
    ///
    /// Upstream resets `m_head_free` but *not* `m_size`; `assign_inner`
    /// overwrites `m_size` unconditionally, so the observable state is the same.
    pub fn assign_points(&mut self, points: &[Point], reserve: usize) {
        self.data.clear();
        self.head = -1;
        self.head_free = -1;
        self.assign_inner(points, reserve);
    }

    /// `assign(const Polygon &rhs, size_t reserve = 0)`.
    #[inline]
    pub fn assign(&mut self, rhs: &Polygon, reserve: usize) {
        self.assign_points(&rhs.points, reserve);
    }

    fn assign_inner(&mut self, points: &[Point], reserve: usize) {
        self.size = points.len() as IndexType;
        if self.size > 0 {
            self.head = 0;
            self.data.reserve(std::cmp::max(points.len(), reserve));
            // `m_data.push_back({ *it, i ++, j ++ })` with `i` starting at -1 and
            // `j` at 1, i.e. element k links to k-1 and k+1.
            for (k, pt) in points.iter().enumerate() {
                let k = k as IndexType;
                self.data.push(LinkedPoint {
                    point: *pt,
                    prev: k - 1,
                    next: k + 1,
                });
            }
            let last = self.data.len() - 1;
            self.data[0].prev = self.size - 1;
            self.data[last].next = 0;
        }
    }

    /// `polygon(Polygon &out)`.
    pub fn polygon_into(&self, out: &mut Polygon) {
        out.points.clear();
        if self.valid() {
            out.points.reserve(self.len());
            let begin = self.begin();
            let mut it = begin;
            out.points.push(self.point(it));
            it = self.next(it);
            while it != begin {
                out.points.push(self.point(it));
                it = self.next(it);
            }
        }
    }

    /// `Polygon polygon() const`.
    pub fn polygon(&self) -> Polygon {
        let mut out = Polygon::new();
        self.polygon_into(&mut out);
        out
    }

    #[inline]
    pub fn empty(&self) -> bool {
        self.size == 0
    }
    #[inline]
    pub fn len(&self) -> usize {
        self.size as usize
    }
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.empty()
    }
    #[inline]
    pub fn capacity(&self) -> usize {
        self.data.capacity()
    }
    /// `valid()`: at least three points, i.e. a polygon rather than a degenerate loop.
    #[inline]
    pub fn valid(&self) -> bool {
        self.size >= 3
    }

    pub fn clear(&mut self) {
        self.data.clear();
        self.size = 0;
        self.head = -1;
        self.head_free = -1;
    }

    /// `begin()` / `cbegin()`.
    #[inline]
    pub fn begin(&self) -> Cursor {
        Cursor(self.head)
    }

    /// `end()`: points to the *last* item before the roll over. This is different
    /// from the usual `end()` concept.
    #[inline]
    pub fn end(&self) -> Cursor {
        Cursor(if self.empty() {
            -1
        } else {
            self.data[self.head as usize].prev
        })
    }

    #[inline]
    pub fn prev(&self, it: Cursor) -> Cursor {
        debug_assert!(it.valid());
        Cursor(self.data[it.0 as usize].prev)
    }

    #[inline]
    pub fn next(&self, it: Cursor) -> Cursor {
        debug_assert!(it.valid());
        Cursor(self.data[it.0 as usize].next)
    }

    /// `*it`.
    #[inline]
    pub fn point(&self, it: Cursor) -> Point {
        self.data[it.0 as usize].point
    }

    /// `*it` as an assignable reference.
    #[inline]
    pub fn point_mut(&mut self, it: Cursor) -> &mut Point {
        &mut self.data[it.0 as usize].point
    }

    /// `remove(const iterator it)`: returns the cursor following the removed
    /// element. The returned cursor is invalid if the last point was removed. If
    /// `begin()` is removed, the next element becomes the new `begin()`.
    pub fn remove(&mut self, it: Cursor) -> Cursor {
        let i = it.0;
        debug_assert!(i >= 0);
        debug_assert!(self.size > 0);
        debug_assert!(self.head != -1);
        let prev = self.data[i as usize].prev;
        let next = self.data[i as usize].next;
        self.data[i as usize].next = self.head_free;
        self.head_free = i;
        self.size -= 1;
        if self.size == 0 {
            self.head = -1;
        } else if self.head == i {
            self.head = next;
        }
        debug_assert!(!self.empty() || (prev == i && next == i));
        if self.empty() {
            return Cursor(-1);
        }
        self.data[prev as usize].next = next;
        self.data[next as usize].prev = prev;
        Cursor(next)
    }

    /// `insert(const iterator it, const PointType pt)`: insert a new point
    /// *before* `it`, returning a cursor to it. `begin()` does not change,
    /// `end()` may come to point at the newly inserted point.
    pub fn insert(&mut self, it: Cursor, pt: Point) -> Cursor {
        let i = it.0;
        debug_assert!(i >= 0);
        let j = self.data[i as usize].prev;
        let n;
        if self.head_free == -1 {
            // Allocate a new item.
            n = self.data.len() as IndexType;
            self.data.push(LinkedPoint {
                point: pt,
                prev: j,
                next: i,
            });
        } else {
            n = self.head_free;
            self.head_free = self.data[n as usize].next;
            self.data[n as usize] = LinkedPoint {
                point: pt,
                prev: j,
                next: i,
            };
        }
        self.data[j as usize].next = n;
        self.data[i as usize].prev = n;
        self.size += 1;
        Cursor(n)
    }
}

impl PartialEq for MutablePolygon {
    /// `operator==(const MutablePolygon&, const MutablePolygon&)`.
    fn eq(&self, other: &Self) -> bool {
        if self.len() != other.len() {
            return false;
        }
        if self.empty() {
            return true;
        }
        let begin = self.begin();
        let mut it = begin;
        let mut it2 = other.begin();
        loop {
            if self.point(it) != other.point(it2) {
                return false;
            }
            it = self.next(it);
            if it == begin {
                return true;
            }
            it2 = other.next(it2);
        }
    }
}

/// `MutablePolygon::range`: an iterator range maintaining the set of unprocessed
/// items, see [`smooth_outward`]. The range is inclusive at both ends; when it is
/// empty both cursors are invalid.
#[derive(Clone, Copy, Debug)]
pub struct Range {
    begin: Cursor,
    end: Cursor,
}

impl Range {
    /// `range(MutablePolygon &poly)`.
    pub fn new(poly: &MutablePolygon) -> Self {
        Range {
            begin: poly.begin(),
            end: poly.end(),
        }
    }

    /// `range(begin, end)`.
    pub fn from_cursors(begin: Cursor, end: Cursor) -> Self {
        Range { begin, end }
    }

    /// Start of the range, inclusive.
    #[inline]
    pub fn begin(&self) -> Cursor {
        self.begin
    }
    /// End of the range, inclusive.
    #[inline]
    pub fn end(&self) -> Cursor {
        self.end
    }
    #[inline]
    pub fn empty(&self) -> bool {
        !self.begin.valid()
    }

    fn make_empty(&mut self) {
        self.begin = Cursor::invalid();
        self.end = Cursor::invalid();
    }

    /// Return `begin()` and shorten the range by advancing its front.
    pub fn process_next(&mut self, poly: &MutablePolygon) -> Cursor {
        debug_assert!(!self.empty());
        let out = self.begin;
        self.advance_front(poly);
        out
    }

    pub fn advance_front(&mut self, poly: &MutablePolygon) {
        debug_assert!(!self.empty());
        if self.begin == self.end {
            self.make_empty();
        } else {
            self.begin = poly.next(self.begin);
        }
    }

    pub fn retract_back(&mut self, poly: &MutablePolygon) {
        debug_assert!(!self.empty());
        if self.begin == self.end {
            self.make_empty();
        } else {
            self.end = poly.prev(self.end);
        }
    }

    pub fn remove_front(&mut self, poly: &mut MutablePolygon, it: Cursor) -> Cursor {
        if !self.empty() && self.begin == it {
            self.advance_front(poly);
        }
        poly.remove(it)
    }

    pub fn remove_back(&mut self, poly: &mut MutablePolygon, it: Cursor) -> Cursor {
        if !self.empty() && self.end == it {
            self.retract_back(poly);
        }
        poly.remove(it)
    }
}

/// `remove_duplicates(MutablePolygon&)`: remove exact duplicate points. May
/// reduce the polygon down to an empty polygon.
pub fn remove_duplicates(polygon: &mut MutablePolygon) {
    if !polygon.empty() {
        let begin = polygon.begin();
        let mut it = polygon.next(begin);
        while it != begin {
            let prev = polygon.prev(it);
            if polygon.point(prev) == polygon.point(it) {
                it = polygon.remove(it);
                if !it.valid() {
                    return;
                }
            } else {
                it = polygon.next(it);
            }
        }
    }
}

/// `remove_duplicates(MutablePolygon&, double eps)`: remove nearly duplicate
/// points. May reduce the polygon down to an empty polygon.
pub fn remove_duplicates_eps(polygon: &mut MutablePolygon, eps: f64) {
    if !polygon.empty() {
        let eps2 = eps * eps;
        let begin = polygon.begin();
        let mut it = polygon.next(begin);
        while it != begin {
            let prev = polygon.prev(it);
            if (polygon.point(it) - polygon.point(prev))
                .to_vec2d()
                .squared_norm()
                < eps2
            {
                it = polygon.remove(it);
                if !it.valid() {
                    return;
                }
            } else {
                it = polygon.next(it);
            }
        }
    }
}

/// `remove_duplicates(MutablePolygon&, coord_t scaled_eps, const double max_angle)`:
/// drop a point whose incoming edge is shorter than `scaled_eps` as long as the
/// resulting shortcut deviates from it by less than `max_angle`.
pub fn remove_duplicates_angle(polygon: &mut MutablePolygon, scaled_eps: CoordT, max_angle: f64) {
    if polygon.len() >= 3 {
        let cos_max_angle_2 = sqr(max_angle.cos());
        let scaled_eps_sqr = sqr(scaled_eps);
        let begin = polygon.begin();
        let mut it = polygon.next(begin);
        while it != begin {
            let prev = polygon.prev(it);
            let next = polygon.next(it);
            let v1: Vec2i64 = (polygon.point(it) - polygon.point(prev)).cast::<i64>();
            let v1_sqr_norm = v1.squared_norm();
            if v1_sqr_norm < scaled_eps_sqr {
                let v2: Vec2i64 = (polygon.point(next) - polygon.point(prev)).cast::<i64>();
                if sqr(v1.dot(v2) as f64)
                    > cos_max_angle_2 * (v1_sqr_norm as f64) * (v2.squared_norm() as f64)
                {
                    it = polygon.remove(it);
                    if !it.valid() {
                        break;
                    }
                    continue;
                }
            }
            it = next;
        }
    }

    if polygon.len() < 3 {
        polygon.clear();
    }
}

/// `remove_duplicates(ExPolygons expolygons, coord_t scaled_eps, double max_angle)`.
pub fn remove_duplicates_expolygons(
    mut expolygons: ExPolygons,
    scaled_eps: CoordT,
    max_angle: f64,
) -> ExPolygons {
    let mut mp = MutablePolygon::new();
    for expolygon in &mut expolygons {
        mp.assign(&expolygon.contour, expolygon.contour.points.len() * 2);
        remove_duplicates_angle(&mut mp, scaled_eps, max_angle);
        mp.polygon_into(&mut expolygon.contour);
        for hole in &mut expolygon.holes {
            mp.assign(hole, hole.points.len() * 2);
            remove_duplicates_angle(&mut mp, scaled_eps, max_angle);
            mp.polygon_into(hole);
        }
        expolygon.holes.retain(|p| !p.points.is_empty());
    }
    expolygons.retain(|p| !p.contour.points.is_empty());
    expolygons
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Status {
    Free,
    Blocked,
    Far,
}

/// `clip_narrow_corner(p1, it0, it2, unprocessed_range, dist2_current, shortcut_length)`.
///
/// A concave corner at `it1` with position `p1` has been removed by the caller
/// between `it0` and `it2`, where `|p2 - p0| < shortcut_length`. Now try to close
/// a concave crack by walking left from `it0` and right from `it2` as long as the
/// new clipping edge is smaller than `shortcut_length` and the new clipping edge
/// is still inside the polygon (it is a diagonal, it does not intersect the
/// polygon boundary). Once the traversal stops (always at a clipping edge shorter
/// than `shortcut_length`), the final trapezoid is clipped with a new clipping
/// edge of `shortcut_length`.
///
/// Returns true if a hole was completely closed (degenerated to an empty polygon)
/// or a single CCW triangle was left, which is not to be simplified any further.
/// `it0` and `it2` are updated to the final clipping edge.
#[allow(clippy::too_many_arguments)]
fn clip_narrow_corner(
    polygon: &mut MutablePolygon,
    p1: Vec2i64,
    it0: &mut Cursor,
    it2: &mut Cursor,
    unprocessed_range: &mut Range,
    mut dist2_current: i64,
    shortcut_length: i64,
) -> bool {
    debug_assert!(polygon.len() >= 2);

    let shortcut_length2 = sqr(shortcut_length);

    let mut forward = Status::Free;
    let mut backward = Status::Free;

    let mut p0: Vec2i64 = polygon.point(*it0).cast::<i64>();
    let mut p2: Vec2i64 = polygon.point(*it2).cast::<i64>();
    let mut p02: Vec2i64 = Vec2i64::new(0, 0);
    let mut p22: Vec2i64 = Vec2i64::new(0, 0);
    let mut dist2_next: i64 = 0;

    // As long as there is at least a single triangle left in the polygon.
    while polygon.len() >= 3 {
        debug_assert!(dist2_current <= shortcut_length2);
        if forward == Status::Far && backward == Status::Far {
            p02 = polygon.point(polygon.prev(*it0)).cast::<i64>();
            p22 = polygon.point(polygon.next(*it2)).cast::<i64>();
            let d2 = (p22 - p02).squared_norm();
            if d2 <= shortcut_length2 {
                // The region was narrow until now and it is still narrow. Trim at
                // both sides.
                let removed = unprocessed_range.remove_back(polygon, *it0);
                *it0 = if removed.valid() {
                    polygon.prev(removed)
                } else {
                    removed
                };
                *it2 = unprocessed_range.remove_front(polygon, *it2);
                if polygon.len() <= 2 {
                    // A hole degenerated to an empty polygon.
                    return true;
                }
                forward = Status::Free;
                backward = Status::Free;
                dist2_current = d2;
                p0 = p02;
                p2 = p22;
            } else {
                // The region is widening. Stop traversal and trim the final
                // trapezoid.
                dist2_next = d2;
                break;
            }
        } else if forward != Status::Free && backward != Status::Free {
            // One of the corners is blocked, the other is blocked or too far.
            // Stop traversal.
            break;
        }
        // Try to proceed by flipping a diagonal.
        // Progress by keeping the distance of the clipping edge end points equal
        // to the initial p1.
        //
        // Upstream FIXME: this is an arbitrary condition, maybe a more local
        // condition will be better (take a shorter diagonal?).
        if forward == Status::Free
            && (backward != Status::Free || (p2 - p1).squared_norm() < (p0 - p1).squared_norm())
        {
            p22 = polygon.point(polygon.next(*it2)).cast::<i64>();
            if cross2(p2 - p0, p22 - p0) > 0 {
                forward = Status::Blocked;
            } else {
                // New clipping edge length.
                let d2 = (p22 - p0).squared_norm();
                if d2 > shortcut_length2 {
                    forward = Status::Far;
                    dist2_next = d2;
                } else {
                    forward = Status::Free;
                    // Make one step in the forward direction.
                    *it2 = unprocessed_range.remove_front(polygon, *it2);
                    p2 = p22;
                    dist2_current = d2;
                }
            }
        } else {
            debug_assert!(backward == Status::Free);
            p02 = polygon.point(polygon.prev(*it0)).cast::<i64>();
            if cross2(p02 - p2, p0 - p2) > 0 {
                backward = Status::Blocked;
            } else {
                // New clipping edge length.
                let d2 = (p2 - p02).squared_norm();
                if d2 > shortcut_length2 {
                    backward = Status::Far;
                    dist2_next = d2;
                } else {
                    backward = Status::Free;
                    // Make one step in the backward direction.
                    let removed = unprocessed_range.remove_back(polygon, *it0);
                    *it0 = if removed.valid() {
                        polygon.prev(removed)
                    } else {
                        removed
                    };
                    p0 = p02;
                    dist2_current = d2;
                }
            }
        }
    }

    debug_assert!(dist2_current <= shortcut_length2);
    debug_assert!(polygon.len() >= 2);

    if polygon.len() <= 3 {
        // A hole degenerated to an empty polygon, or a tiny triangle remained.
        if polygon.len() < 3 || (forward == Status::Far && backward == Status::Far) {
            polygon.clear();
        } else {
            // The remaining triangle is CCW oriented, keep it.
            debug_assert!(forward == Status::Blocked || backward == Status::Blocked);
        }
        return true;
    }

    debug_assert!(dist2_current <= shortcut_length2);
    let scaled_eps = scaled_epsilon() as i64;
    if (forward == Status::Blocked && backward == Status::Blocked)
        || dist2_current > sqr(shortcut_length - scaled_eps)
    {
        // The crack is filled, keep the last clipping edge.
    } else if dist2_next < sqr(shortcut_length - scaled_eps) {
        // To avoid creating tiny edges.
        if forward == Status::Far {
            let removed = unprocessed_range.remove_back(polygon, *it0);
            *it0 = if removed.valid() {
                polygon.prev(removed)
            } else {
                removed
            };
        }
        if backward == Status::Far {
            *it2 = unprocessed_range.remove_front(polygon, *it2);
        }
        if polygon.len() <= 2 {
            // A hole degenerated to an empty polygon.
            return true;
        }
    } else if forward == Status::Blocked || backward == Status::Blocked {
        // One side is far, the other blocked.
        debug_assert!(forward == Status::Far || backward == Status::Far);
        if forward == Status::Far {
            // Sort, so we will clip the 1st edge.
            std::mem::swap(&mut p0, &mut p2);
            std::mem::swap(&mut p02, &mut p22);
        }
        // Find the point on (p0, p02) at distance shortcut_length from p2. The
        // circle intersects the line at two points, however because
        // |p2 - p0| < shortcut_length only the second intersection is valid.
        // Because |p2 - p02| > shortcut_length such an intersection should always
        // be found on (p0, p02).
        //
        // # Preserved quirk: `t` is not always inside (0, 1)
        //
        // Upstream guards this block with two `#ifndef NDEBUG` assertions,
        // `assert(dfar2 >= shortcut_length2)` on the precondition spelled in the
        // comment above and `assert(t > 0. && t < 1.)` on the result. The second
        // one only holds while the first one does: `t < 1` *is* the statement
        // `|p02 - p2| >= shortcut_length`, since `t` is where the segment
        // `p0 -> p02` leaves the circle of radius `shortcut_length` about `p2`.
        //
        // The precondition does not always hold, because `Far` is latched but
        // never revisited. `dist2_next` is recorded at the moment one side is
        // first marked `Far`; the loop then keeps walking on the *other* side
        // while it is still `Free`, which moves the very endpoint the far
        // distance was measured against. By the time that side becomes
        // `Blocked`, `|p02 - p2|` no longer equals the recorded `dist2_next` and
        // can have fallen back below `shortcut_length`. `M2_overhang_shelves`
        // layer 130 reaches here from `smooth_outward` with
        // `dfar2 = 125678404597 < shortcut_length2 = 144399240001` (and a stale
        // `dist2_next = 146661135669`), giving `t = 1.101`.
        //
        // Upstream ships with `NDEBUG`, so this is the behaviour every OrcaSlicer
        // build has: `t` is used as computed and the point is shifted slightly
        // past `p02`. That is reproduced verbatim — a clamp to 1 would put the
        // point somewhere OrcaSlicer never puts it, and this port exists to match
        // its G-code. The assertion is kept, scoped to the case where upstream's
        // own precondition holds, so that a *different* violation still trips it.
        let v: Vec2d = (p02 - p0).cast::<f64>();
        let d: Vec2d = (p0 - p2).cast::<f64>();
        let a = v.squared_norm();
        let b = 2.0 * d.dot(v);
        let mut u = b * b - 4.0 * a * (d.squared_norm() - shortcut_length2 as f64);
        debug_assert!(u > 0.0);
        u = u.sqrt();
        let t = (-b + u) / (2.0 * a);
        // `assert(dfar2 >= shortcut_length2)`, upstream's unported precondition.
        let dfar2 = (p02 - p2).squared_norm();
        debug_assert!(dfar2 < shortcut_length2 || (t > 0.0 && t < 1.0));
        let delta: Vec2i64 = (v * t).cast::<i64>();
        let target = if backward == Status::Far { *it2 } else { *it0 };
        *polygon.point_mut(target) += Point::new(delta.x, delta.y);
    } else {
        // The trapezoid (it0.prev(), it0, it2, it2.next()) is widening. Trim it.
        debug_assert!(forward == Status::Far && backward == Status::Far);
        debug_assert!(dist2_next > shortcut_length2);
        let dcurrent = (dist2_current as f64).sqrt();
        let t = (shortcut_length as f64 - dcurrent) / ((dist2_next as f64).sqrt() - dcurrent);
        debug_assert!(t > 0.0 && t < 1.0);
        let d0: Vec2i64 = ((p02 - p0).cast::<f64>() * t).cast::<i64>();
        let d2: Vec2i64 = ((p22 - p2).cast::<f64>() * t).cast::<i64>();
        *polygon.point_mut(*it0) += Point::new(d0.x, d0.y);
        *polygon.point_mut(*it2) += Point::new(d2.x, d2.y);
    }
    false
}

/// `smooth_outward(MutablePolygon&, coord_t clip_dist_scaled)`.
pub fn smooth_outward(polygon: &mut MutablePolygon, clip_dist_scaled: CoordT) {
    remove_duplicates_eps(polygon, scaled(0.01) as f64);

    let clip_dist_scaled2 = sqr(clip_dist_scaled);
    let scaled_eps = scaled_epsilon() as i64;
    let clip_dist_scaled2eps = sqr(clip_dist_scaled + scaled_eps);
    let foot_dist_min2 = sqr(scaled_eps);

    // Each source point will be visited exactly once.
    let mut unprocessed_range = Range::new(polygon);
    while !unprocessed_range.empty() && polygon.len() > 2 {
        let it1 = unprocessed_range.process_next(polygon);
        let it0 = polygon.prev(it1);
        let it2 = polygon.next(it1);
        let p0 = polygon.point(it0);
        let p1 = polygon.point(it1);
        let p2 = polygon.point(it2);
        let v1: Vec2i64 = (p0 - p1).cast::<i64>();
        let v2: Vec2i64 = (p2 - p1).cast::<i64>();
        if cross2(v1, v2) > 0 {
            // Concave corner.
            let dot = v1.dot(v2);
            let mut l2v1 = v1.squared_norm() as f64;
            let mut l2v2 = v2.squared_norm() as f64;
            if dot > 0 || sqr(dot as f64) * 2.0 < l2v1 * l2v2 {
                // Angle between v1 and v2 bigger than 135 degrees. Simplify the
                // sharp angle.
                let v02: Vec2i64 = (p2 - p0).cast::<i64>();
                let l2v02 = v02.squared_norm();
                let mut it0 = it0;
                let mut it2 = it2;
                polygon.remove(it1);
                if l2v02 < clip_dist_scaled2 {
                    // (p0, p2) is short. Clip a sharp concave corner by possibly
                    // expanding the trimming region left of it0 and right of it2.
                    if clip_narrow_corner(
                        polygon,
                        p1.cast::<i64>(),
                        &mut it0,
                        &mut it2,
                        &mut unprocessed_range,
                        l2v02,
                        clip_dist_scaled,
                    ) {
                        // Trimmed down to an empty polygon or to a single CCW
                        // triangle.
                        return;
                    }
                } else {
                    // Clip an obtuse corner.
                    if l2v02 > clip_dist_scaled2eps {
                        let mut v1d: Vec2d = v1.cast::<f64>();
                        let mut v2d: Vec2d = v2.cast::<f64>();
                        // Sort v1d, v2d, shorter first.
                        let swap = l2v1 > l2v2;
                        if swap {
                            std::mem::swap(&mut v1d, &mut v2d);
                            std::mem::swap(&mut l2v1, &mut l2v2);
                        }
                        let lv1 = l2v1.sqrt();
                        let lv2 = l2v2.sqrt();
                        // Bisector between v1 and v2.
                        let bisector = v1d / lv1 + v2d / lv2;
                        let l2bisector = bisector.squared_norm();
                        // Squared distance of the end point of v1 to the bisector.
                        let d2 = l2v1 - sqr(v1d.dot(bisector)) / l2bisector;
                        if d2 < foot_dist_min2 as f64 {
                            // Height of the p1, p0, p2 triangle is tiny. Just
                            // remove p1.
                        } else if d2 < 0.25 * clip_dist_scaled2 as f64 + scaled_eps as f64 {
                            // The shorter vector is too close to the bisector.
                            // Trim the shorter vector fully, trim the longer
                            // vector partially: intersect a circle at p2 of
                            // radius clip_dist_scaled with the ray (p1, p0) and
                            // take the intersection after the foot point. The
                            // intersection shall always exist because
                            // |p2 - p1| > clip_dist_scaled.
                            let b = -2.0 * v1d.dot(v2d);
                            let u = b * b - 4.0 * l2v2 * (l2v1 - clip_dist_scaled2 as f64);
                            debug_assert!(u > 0.0);
                            // Take the second intersection along v2.
                            let t = (-b + u.sqrt()) / (2.0 * l2v2);
                            debug_assert!(t > 0.0 && t < 1.0);
                            let dv: Vec2i64 = (v2d * t).cast::<i64>();
                            let pt_new = p1 + Point::new(dv.x, dv.y);
                            polygon.insert(it2, pt_new);
                        } else {
                            // Cut the corner with a line perpendicular to the
                            // bisector.
                            let t = (0.25 * clip_dist_scaled2 as f64 / d2).sqrt();
                            let t2 = t * lv1 / lv2;
                            debug_assert!(t > 0.0 && t < 1.0);
                            debug_assert!(t2 > 0.0 && t2 < 1.0);
                            let a: Vec2i64 = (v1d * t).cast::<i64>();
                            let c: Vec2i64 = (v2d * t2).cast::<i64>();
                            let mut np0 = p1 + Point::new(a.x, a.y);
                            let mut np2 = p1 + Point::new(c.x, c.y);
                            if swap {
                                std::mem::swap(&mut np0, &mut np2);
                            }
                            let inserted = polygon.insert(it2, np2);
                            polygon.insert(inserted, np0);
                        }
                    } else {
                        // Just remove p1.
                        debug_assert!(l2v02 >= clip_dist_scaled2 && l2v02 <= clip_dist_scaled2eps);
                    }
                }
                // Upstream assigns `it1 = it2` here and `++ it1` in the two else
                // branches; `it1` is re-read from the range at the top of the next
                // iteration, so both are dead stores.
            }
        }
    }

    if polygon.len() == 3 {
        // Check whether the last triangle is clockwise oriented (it is a hole)
        // and its height is below clip_dist_scaled. If so, fill in the hole.
        let begin = polygon.begin();
        let p0 = polygon.point(polygon.prev(begin));
        let p1 = polygon.point(begin);
        let p2 = polygon.point(polygon.next(begin));
        let mut v1: Vec2i64 = (p0 - p1).cast::<i64>();
        let mut v2: Vec2i64 = (p2 - p1).cast::<i64>();
        if cross2(v1, v2) > 0 {
            // CW triangle. Measure its height.
            let v3: Vec2i64 = (p2 - p0).cast::<i64>();
            let mut l12 = v1.squared_norm();
            let mut l22 = v2.squared_norm();
            let l32 = v3.squared_norm();
            if l22 > l12 && l22 > l32 {
                std::mem::swap(&mut v1, &mut v2);
                std::mem::swap(&mut l12, &mut l22);
            } else if l32 > l12 && l32 > l22 {
                v1 = v3;
                l12 = l32;
            }
            let h2 = l22 as f64 - sqr(v1.dot(v2) as f64) / (l12 as f64);
            if h2 < clip_dist_scaled2 as f64 {
                // CW triangle with a low height. Close the hole.
                polygon.clear();
            }
        }
    } else if polygon.len() < 3 {
        polygon.clear();
    }
}

/// `smooth_outward(Polygon polygon, coord_t clip_dist_scaled)`.
pub fn smooth_outward_polygon(polygon: Polygon, clip_dist_scaled: CoordT) -> Polygon {
    let mut polygon = polygon;
    let mut mp = MutablePolygon::from_polygon(&polygon, polygon.points.len() * 2);
    smooth_outward(&mut mp, clip_dist_scaled);
    mp.polygon_into(&mut polygon);
    polygon
}

/// `smooth_outward(Polygons polygons, coord_t clip_dist_scaled)`.
pub fn smooth_outward_polygons(polygons: Polygons, clip_dist_scaled: CoordT) -> Polygons {
    let mut polygons = polygons;
    let mut mp = MutablePolygon::new();
    for polygon in &mut polygons {
        mp.assign(polygon, polygon.points.len() * 2);
        smooth_outward(&mut mp, clip_dist_scaled);
        mp.polygon_into(polygon);
    }
    polygons.retain(|p| !p.points.is_empty());
    polygons
}

/// `smooth_outward(ExPolygons expolygons, coord_t clip_dist_scaled)`.
pub fn smooth_outward_expolygons(expolygons: ExPolygons, clip_dist_scaled: CoordT) -> ExPolygons {
    let mut expolygons = expolygons;
    let mut mp = MutablePolygon::new();
    for expolygon in &mut expolygons {
        mp.assign(&expolygon.contour, expolygon.contour.points.len() * 2);
        smooth_outward(&mut mp, clip_dist_scaled);
        mp.polygon_into(&mut expolygon.contour);
        for hole in &mut expolygon.holes {
            mp.assign(hole, hole.points.len() * 2);
            smooth_outward(&mut mp, clip_dist_scaled);
            mp.polygon_into(hole);
        }
        expolygon.holes.retain(|p| !p.points.is_empty());
    }
    expolygons.retain(|p: &ExPolygon| !p.contour.points.is_empty());
    expolygons
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(size_mm: f64) -> Polygon {
        Polygon::from_points(vec![
            Point::new_scale(0.0, 0.0),
            Point::new_scale(size_mm, 0.0),
            Point::new_scale(size_mm, size_mm),
            Point::new_scale(0.0, size_mm),
        ])
    }

    #[test]
    fn round_trip_through_the_linked_list() {
        let sq = square(10.0);
        let mp = MutablePolygon::from_polygon(&sq, 0);
        assert_eq!(mp.len(), 4);
        assert!(mp.valid());
        assert_eq!(mp.polygon(), sq);
    }

    #[test]
    fn end_points_at_the_last_element() {
        let mp = MutablePolygon::from_polygon(&square(10.0), 0);
        assert_eq!(mp.point(mp.end()), Point::new_scale(0.0, 10.0));
        assert_eq!(mp.next(mp.end()), mp.begin());
    }

    #[test]
    fn remove_advances_and_moves_begin() {
        let mut mp = MutablePolygon::from_polygon(&square(10.0), 0);
        let begin = mp.begin();
        let next = mp.remove(begin);
        assert_eq!(mp.len(), 3);
        assert_eq!(mp.begin(), next);
        assert_eq!(mp.point(mp.begin()), Point::new_scale(10.0, 0.0));
        // The loop is still consistent in both directions.
        assert_eq!(mp.prev(mp.begin()), mp.end());
    }

    #[test]
    fn remove_everything_yields_an_invalid_cursor() {
        let mut mp = MutablePolygon::from_points(&[Point::new(0, 0)], 0);
        assert_eq!(mp.remove(mp.begin()), Cursor::invalid());
        assert!(mp.empty());
    }

    #[test]
    fn insert_reuses_the_free_list() {
        let mut mp = MutablePolygon::from_polygon(&square(10.0), 0);
        let cap_before = mp.capacity();
        let it = mp.next(mp.begin());
        mp.remove(it);
        assert_eq!(mp.len(), 3);
        let new_pt = Point::new_scale(5.0, 0.0);
        mp.insert(mp.next(mp.begin()), new_pt);
        assert_eq!(mp.len(), 4);
        // The free slot was reused, so the storage did not grow.
        assert_eq!(mp.capacity(), cap_before);
        assert_eq!(mp.polygon().points[1], new_pt);
    }

    #[test]
    fn insert_puts_the_point_before_the_cursor() {
        let mut mp = MutablePolygon::from_polygon(&square(10.0), 8);
        let it = mp.next(mp.begin());
        let pt = Point::new_scale(5.0, 0.0);
        let inserted = mp.insert(it, pt);
        assert_eq!(mp.next(inserted), it);
        assert_eq!(mp.polygon().points[1], pt);
        // begin() did not move.
        assert_eq!(mp.point(mp.begin()), Point::new_scale(0.0, 0.0));
    }

    #[test]
    fn remove_duplicates_drops_exact_repeats() {
        let mut mp = MutablePolygon::from_points(
            &[
                Point::new_scale(0.0, 0.0),
                Point::new_scale(10.0, 0.0),
                Point::new_scale(10.0, 0.0),
                Point::new_scale(10.0, 10.0),
                Point::new_scale(0.0, 10.0),
            ],
            0,
        );
        remove_duplicates(&mut mp);
        assert_eq!(mp.len(), 4);
        assert_eq!(mp.polygon(), square(10.0));
    }

    #[test]
    fn remove_duplicates_eps_drops_near_repeats() {
        let mut mp = MutablePolygon::from_points(
            &[
                Point::new_scale(0.0, 0.0),
                Point::new_scale(10.0, 0.0),
                Point::new_scale(10.000_01, 0.0),
                Point::new_scale(10.0, 10.0),
                Point::new_scale(0.0, 10.0),
            ],
            0,
        );
        remove_duplicates_eps(&mut mp, crate::libslic3r::scaled(0.001) as f64);
        assert_eq!(mp.len(), 4);
    }

    #[test]
    fn remove_duplicates_angle_keeps_a_real_corner() {
        // A short edge whose shortcut turns by more than max_angle is kept ...
        let sharp = vec![
            Point::new_scale(0.0, 0.0),
            Point::new_scale(10.0, 0.0),
            Point::new_scale(10.0, 0.001),
            Point::new_scale(0.0, 10.0),
            Point::new_scale(0.0, 5.0),
        ];
        let mut mp = MutablePolygon::from_points(&sharp, 0);
        remove_duplicates_angle(&mut mp, crate::libslic3r::scaled(0.01), 0.1);
        assert_eq!(mp.len(), 5);

        // ... a short edge nearly collinear with its shortcut is dropped.
        let flat = vec![
            Point::new_scale(0.0, 0.0),
            Point::new_scale(5.0, 0.0),
            Point::new_scale(5.001, 0.0),
            Point::new_scale(10.0, 0.0),
            Point::new_scale(10.0, 10.0),
            Point::new_scale(0.0, 10.0),
        ];
        let mut mp = MutablePolygon::from_points(&flat, 0);
        remove_duplicates_angle(&mut mp, crate::libslic3r::scaled(0.01), 0.1);
        assert_eq!(mp.len(), 5);
        assert!(!mp.polygon().points.contains(&Point::new_scale(5.001, 0.0)));
    }

    #[test]
    fn range_walks_and_empties() {
        let mp = MutablePolygon::from_polygon(&square(10.0), 0);
        let mut r = Range::new(&mp);
        assert!(!r.empty());
        assert_eq!(r.begin(), mp.begin());
        assert_eq!(r.end(), mp.end());
        for _ in 0..4 {
            assert!(!r.empty());
            r.process_next(&mp);
        }
        assert!(r.empty());
    }

    #[test]
    fn smooth_outward_leaves_a_convex_square_alone() {
        let sq = square(10.0);
        let out = smooth_outward_polygon(sq.clone(), crate::libslic3r::scaled(0.5));
        assert_eq!(out.points.len(), 4);
        assert_eq!(out, sq);
    }

    #[test]
    fn smooth_outward_clips_a_narrow_notch() {
        // A square with a narrow concave notch cut into its top edge. The notch
        // is narrower than the clipping distance, so it gets filled in.
        let poly = Polygon::from_points(vec![
            Point::new_scale(0.0, 0.0),
            Point::new_scale(10.0, 0.0),
            Point::new_scale(10.0, 10.0),
            Point::new_scale(5.1, 10.0),
            Point::new_scale(5.0, 5.0),
            Point::new_scale(4.9, 10.0),
            Point::new_scale(0.0, 10.0),
        ]);
        let before = poly.points.len();
        let out = smooth_outward_polygon(poly, crate::libslic3r::scaled(1.0));
        assert!(out.points.len() < before, "{} points left", out.points.len());
    }

    #[test]
    fn smooth_outward_expolygons_drops_emptied_holes() {
        // A tiny CW triangular hole is closed by smooth_outward.
        let mut hole = Polygon::from_points(vec![
            Point::new_scale(5.0, 5.0),
            Point::new_scale(5.1, 5.0),
            Point::new_scale(5.05, 5.02),
        ]);
        hole.make_clockwise();
        let ex = ExPolygon::from_contour_and_hole(square(10.0), hole);
        let out = smooth_outward_expolygons(vec![ex], crate::libslic3r::scaled(1.0));
        assert_eq!(out.len(), 1);
        assert!(out[0].holes.is_empty());
    }

    /// Pins the preserved quirk documented in [`clip_narrow_corner`]: upstream's
    /// unported `assert(dfar2 >= shortcut_length2)` precondition can be false, and
    /// the release build every OrcaSlicer user runs then shifts the clipped point
    /// *past* `p02`, with `t > 1`.
    ///
    /// The fixture is that case, reduced from a real tree-support branch cross
    /// section: `M2_overhang_shelves.stl` sliced with organic tree supports on the
    /// Ender 3 S1 fixture profiles reaches `clip_narrow_corner` from
    /// `organic_draw_branches` -> `smooth_outward` on layer 130 with
    /// `dfar2 = 125678404597 < shortcut_length2 = 144399240001`, giving
    /// `t = 1.101`. A greedy point-removal reduction of that 123 point contour
    /// leaves these six points, which reproduce it exactly.
    ///
    /// The golden output is what pins the behaviour: the third vertex ends up at
    /// x = 10737322, roughly 0.4 mm *beyond* the `p02` the shift was supposed to
    /// stop short of. Clamping `t` to 1 - the tempting "fix" - would put it on
    /// `p02` instead and silently diverge from OrcaSlicer here.
    #[test]
    fn clip_narrow_corner_shifts_past_p02_when_the_far_side_went_stale() {
        let pts: Vec<Point> = [
            (11066582i64, 2148245i64),
            (11099381, 2585490),
            (11133858, 2622842),
            (11239919, 2489735),
            (11371421, 2329219),
            (9874059, 3928322),
        ]
        .iter()
        .map(|(x, y)| Point::new(*x, *y))
        .collect();
        let mut mp = MutablePolygon::from_points(&pts, 0);
        // 379999 is `clip_dist_scaled` as `organic_draw_branches` computes it for
        // this object's flow.
        smooth_outward(&mut mp, 379_999);
        assert_eq!(
            mp.polygon().points,
            vec![
                Point::new(11066582, 2148245),
                Point::new(11099381, 2585490),
                Point::new(10737322, 2700867),
                Point::new(9874059, 3928322),
            ]
        );
    }

    #[test]
    fn mutable_polygons_compare_by_content() {
        let a = MutablePolygon::from_polygon(&square(10.0), 0);
        let b = MutablePolygon::from_polygon(&square(10.0), 16);
        assert!(a == b);
        let c = MutablePolygon::from_polygon(&square(11.0), 0);
        assert!(a != c);
    }
}
