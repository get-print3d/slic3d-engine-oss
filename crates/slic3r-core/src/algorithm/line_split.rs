//! Port of libslic3r/Algorithm/LineSplit.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! Splits a polyline or polygon by a set of clipping expolygons, returning the
//! original path annotated with which of its pieces lie inside the clip region and
//! where each junction came from.
//!
//! Deviation: upstream resolves a clip-polygon point back to the source edge it
//! lies on with an `AABBTreeLines::LinesDistancer` (`all_lines_in_radius`).
//! `AABBTreeLines` is not ported, so [`do_split_line`] scans the source edges in
//! index order and keeps those within `SCALED_EPSILON`. The candidate *set* is the
//! same; only its order differs, which is observable solely in the "couldn't find
//! the src edge" fallback that picks the first candidate.

use slic3r_clipper::{self as clipper, ClipType, IntPointZ, PolyFillType, PolyTree, PolyType};

use crate::clipper_utils::{self, ZPath, ZPaths};
use crate::expolygon::ExPolygon;
use crate::libslic3r::{scaled_epsilon, CoordT};
use crate::line::Line;
use crate::point::Point;

/// Z assigned to points coming from the clip polygon.
const CLIP_IDX: CoordT = CoordT::MAX;

/// `SplitLineJunction`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SplitLineJunction {
    pub p: Point,
    /// True if the line between this point and the next point is inside the clip
    /// polygon (or on the edge of the clip polygon).
    pub clipped: bool,
    /// Index from the original input:
    /// - if this junction is present in the source polygon/polyline, this is the
    ///   index of the point within the source;
    /// - if this is a new point caused by an intersection, this is
    ///   `-(1 + index of the first point of the source line involved)`;
    /// - if this junction came from the clip polygon, it is treated as a new point.
    pub src_idx: i64,
}

impl SplitLineJunction {
    #[inline]
    pub fn new(p: Point, clipped: bool, src_idx: i64) -> Self {
        SplitLineJunction { p, clipped, src_idx }
    }
    #[inline]
    pub fn is_src(&self) -> bool {
        self.src_idx >= 0
    }
    #[inline]
    pub fn get_src_index(&self) -> usize {
        if self.is_src() {
            self.src_idx as usize
        } else {
            (-self.src_idx - 1) as usize
        }
    }
}

/// `SplittedLine`.
pub type SplittedLine = Vec<SplitLineJunction>;

/// `cb_split_line`: the Z-fill callback, tagging an intersection point with the
/// lowest of the four source Z values, `-1` based and negated.
fn cb_split_line(
    e1bot: &IntPointZ,
    e1top: &IntPointZ,
    e2bot: &IntPointZ,
    e2top: &IntPointZ,
    pt: &mut IntPointZ,
) {
    let mut zs = [e1bot.z, e1top.z, e2bot.z, e2top.z];
    zs.sort_unstable();
    pt.z = -(zs[0] + 1);
}

#[inline]
fn is_src(p: &IntPointZ) -> bool {
    p.z >= 0 && p.z != CLIP_IDX
}
#[inline]
fn is_clip(p: &IntPointZ) -> bool {
    p.z == CLIP_IDX
}
#[inline]
fn is_new(p: &IntPointZ) -> bool {
    p.z < 0
}
#[inline]
fn to_src_idx(p: &IntPointZ) -> usize {
    debug_assert!(!is_clip(p));
    if is_src(p) {
        p.z as usize
    } else {
        (-p.z - 1) as usize
    }
}
#[inline]
fn to_point(p: &IntPointZ) -> Point {
    Point::new(p.x, p.y)
}

/// `point_on_line(p, l)`: is `p` strictly between the ends of `l` and collinear
/// with it? Note that `p` must not be one of the line ends.
fn point_on_line(p: Point, l: &Line) -> bool {
    // Check collinearity.
    let d1 = l.b - l.a;
    let d2 = p - l.a;
    if d1.x * d2.y != d1.y * d2.x {
        return false;
    }
    // Make sure p is in between line.a and line.b.
    if l.a.x != l.b.x {
        (p.x > l.a.x) == (p.x < l.b.x)
    } else {
        (p.y > l.a.y) == (p.y < l.b.y)
    }
}

/// `do_split_line(path, clip, closed)`. `path` must be an *open* z-path; a closed
/// source contour has its first point repeated at the end with a fresh Z (see
/// [`split_line`]).
pub fn do_split_line(path: &ZPath, clip: &[ExPolygon], closed: bool) -> SplittedLine {
    debug_assert!(path.len() > 1);

    // Perform an intersection.
    let mut intersections: ZPaths = {
        // Convert the clip polygons to closed contours.
        let mut clip_path = ZPaths::new();
        for exp in clip {
            clip_path.push(clipper_utils::to_zpath(&exp.contour.points, CLIP_IDX, false));
            for hole in &exp.holes {
                clip_path.push(clipper_utils::to_zpath(&hole.points, CLIP_IDX, false));
            }
        }

        let mut zclipper = clipper::Clipper::<IntPointZ>::new();
        zclipper.set_preserve_collinear(true);
        zclipper.set_z_fill_function(cb_split_line);
        zclipper
            .add_paths(&clip_path, PolyType::Clip, true)
            .expect("ClipperLib: AddPaths failed");
        zclipper
            .add_path(path, PolyType::Subject, false)
            .expect("ClipperLib: AddPath failed");
        let mut polytree: PolyTree<IntPointZ> = PolyTree::new();
        zclipper
            .execute_poly_tree(
                ClipType::Intersection,
                &mut polytree,
                PolyFillType::NonZero,
                PolyFillType::NonZero,
            )
            .expect("ClipperLib: Execute failed");
        clipper::poly_tree_into_paths(polytree)
    };
    if intersections.is_empty() {
        return SplittedLine::new();
    }

    // Connect the intersections back to the remaining loop.
    // `split_chain[i]` holds indices into `intersections` for source point `i`.
    let mut split_chain: Vec<Vec<usize>> = vec![Vec::new(); path.len()];
    {
        // Source edges, only built if needed: that is, if any of the clipped
        // segments has a first point that came from the clip polygon and we need to
        // find out which source edge that point came from.
        let mut src_lines: Option<Vec<Line>> = None;
        let eps = scaled_epsilon();
        let eps2 = eps * eps;

        for i_seg in 0..intersections.len() {
            debug_assert!(intersections[i_seg].len() >= 2);

            // Resolve all clip points.
            for i_pt in 0..intersections[i_seg].len() {
                if !is_clip(&intersections[i_seg][i_pt]) {
                    continue;
                }
                let lines = src_lines.get_or_insert_with(|| {
                    let mut lines = Vec::with_capacity(path.len() - 1);
                    for w in path.windows(2) {
                        lines.push(Line::new(to_point(&w[0]), to_point(&w[1])));
                    }
                    lines
                });
                let p = to_point(&intersections[i_seg][i_pt]);
                let possible_edges: Vec<usize> = (0..lines.len())
                    .filter(|&l| lines[l].distance_to_squared(p) <= eps2)
                    .collect();
                debug_assert!(!possible_edges.is_empty());
                if possible_edges.is_empty() {
                    continue;
                }
                for &l in &possible_edges {
                    // Check if the point is on the line.
                    let line = lines[l];
                    if p == line.a {
                        intersections[i_seg][i_pt].z = path[l].z;
                        break;
                    }
                    if p == line.b {
                        intersections[i_seg][i_pt].z = path[l + 1].z;
                        break;
                    }
                    if point_on_line(p, &line) {
                        intersections[i_seg][i_pt].z = -(path[l].z + 1);
                        break;
                    }
                }
                if is_clip(&intersections[i_seg][i_pt]) {
                    // Too bad! Could not find the src edge, so just pick the first
                    // one and hope it works.
                    intersections[i_seg][i_pt].z = -(path[possible_edges[0]].z + 1);
                }
            }

            // Ensure the point order in the segment.
            intersections[i_seg].sort_by(|a, b| {
                let less = |a: &IntPointZ, b: &IntPointZ| -> bool {
                    if is_new(a) && is_new(b) && a.z == b.z {
                        // Make sure a point is closer to the src point than b.
                        let src = to_point(&path[(-a.z - 1) as usize]);
                        return (to_point(a) - src).to_vec2d().squared_norm()
                            < (to_point(b) - src).to_vec2d().squared_norm();
                    }
                    let a_idx = to_src_idx(a);
                    let b_idx = to_src_idx(b);
                    if a_idx == b_idx {
                        // On the same line, prefer the src point first.
                        is_src(a)
                    } else {
                        a_idx < b_idx
                    }
                };
                if less(a, b) {
                    std::cmp::Ordering::Less
                } else if less(b, a) {
                    std::cmp::Ordering::Greater
                } else {
                    std::cmp::Ordering::Equal
                }
            });

            // Chain the segment back to the original path.
            let front = intersections[i_seg][0];
            let mut previous_src_z: CoordT;
            if is_src(&front) {
                // The segment starts with a point from the src path, which means
                // that apart from the last point, all other points on this segment
                // should come from the src path or the clip polygon.
                split_chain[front.z as usize].insert(0, i_seg);
                previous_src_z = front.z;
            } else if is_new(&front) {
                // Get the src path index and the corresponding src point.
                let id = (-front.z - 1) as usize;
                let src_p = path[id];
                // Distance between the src point and the current point.
                let dist2 = (to_point(&front) - to_point(&src_p)).to_vec2d().squared_norm();
                // Find the place on the src line that the current point should lie
                // on.
                let node = &split_chain[id];
                let pos = node
                    .iter()
                    .position(|&pi| {
                        let p_front = intersections[pi][0];
                        if is_src(&p_front) {
                            return false;
                        }
                        let dist2_2 = (to_point(&p_front) - to_point(&src_p)).to_vec2d().squared_norm();
                        dist2_2 > dist2
                    })
                    .unwrap_or(node.len());
                split_chain[id].insert(pos, i_seg);
                previous_src_z = src_p.z;
            } else {
                debug_assert!(false, "segment front is neither src nor new");
                continue;
            }

            // Once the start point is known, normalize the remaining points of the
            // segment.
            for i_pt in 0..intersections[i_seg].len() {
                let p = intersections[i_seg][i_pt];
                if is_src(&p) {
                    previous_src_z = p.z;
                } else if is_clip(&p) {
                    // Treat a point from the clip polygon as a new point.
                    intersections[i_seg][i_pt].z = -(previous_src_z + 1);
                }
            }
        }
    }

    // Now reconstruct the final path by connecting the splits.
    let mut result = SplittedLine::new();
    let mut idx = 0usize;
    while idx < split_chain.len() {
        let p = path[idx];
        if split_chain[idx].is_empty() {
            result.push(SplitLineJunction::new(to_point(&p), false, idx as i64));
            idx += 1;
        } else {
            // Upstream reads `result.back()` before testing `result.empty()`; the
            // short-circuit below is what that test intends.
            if !is_src(&intersections[split_chain[idx][0]][0])
                && (result.is_empty() || result[result.len() - 1].get_src_index() != to_src_idx(&p))
            {
                result.push(SplitLineJunction::new(to_point(&p), false, idx as i64));
            }
            for &i_seg in &split_chain[idx] {
                for sp in &intersections[i_seg] {
                    debug_assert!(!is_clip(sp));
                    result.push(SplitLineJunction::new(to_point(sp), true, sp.z));
                }
                // Mark the end of the clipped line.
                let last = result.len() - 1;
                result[last].clipped = false;
            }

            // Determine the next start point.
            let back = result[result.len() - 1].src_idx;
            if back < 0 {
                let mut next_idx = (-back - 1) as usize;
                // Upstream: `if (next_idx == idx) next_idx++; else if
                // (split_chain[next_idx].empty()) next_idx++;` -- the same
                // increment in both arms, folded here with the bounds guard the
                // C++ indexing does not have.
                if next_idx == idx || (next_idx < split_chain.len() && split_chain[next_idx].is_empty()) {
                    next_idx += 1;
                }
                idx = next_idx;
            } else {
                result.pop();
                idx = back as usize;
            }
        }
    }

    if closed && !result.is_empty() {
        // Remove the last point, which was duplicated.
        result.pop();
    }

    result
}

/// `split_line(path, clip, closed)`: returns the split line, or an empty result if
/// no intersection was found.
///
/// Upstream quirk, preserved as a no-op: the reservation reads
/// `p.reserve(path.size() + closed ? 1 : 0)`, which parses as
/// `(path.size() + closed) ? 1 : 0` and therefore reserves one element rather than
/// `size + 1`.
pub fn split_line(path: &[Point], clip: &[ExPolygon], closed: bool) -> SplittedLine {
    if path.is_empty() {
        return SplittedLine::new();
    }

    // Convert the input path into an open ZPath.
    let mut p = ZPath::with_capacity(path.len() + if closed { 1 } else { 0 });
    let mut z: CoordT = 0;
    for point in path {
        p.push(IntPointZ::new(point.x, point.y, z));
        z += 1;
    }
    if closed {
        // Duplicate the first point at the end to make a closed path open.
        let mut first = p[0];
        first.z = z;
        p.push(first);
    }

    do_split_line(&p, clip, closed)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::polygon::Polygon;

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> ExPolygon {
        ExPolygon::from_contour(Polygon::from_points(vec![
            Point::new_scale(x0, y0),
            Point::new_scale(x1, y0),
            Point::new_scale(x1, y1),
            Point::new_scale(x0, y1),
        ]))
    }

    #[test]
    fn junction_src_index() {
        let a = SplitLineJunction::new(Point::new(0, 0), false, 3);
        assert!(a.is_src());
        assert_eq!(a.get_src_index(), 3);
        let b = SplitLineJunction::new(Point::new(0, 0), true, -4);
        assert!(!b.is_src());
        assert_eq!(b.get_src_index(), 3);
    }

    #[test]
    fn point_on_line_is_strictly_between() {
        let l = Line::new(Point::new_scale(0.0, 0.0), Point::new_scale(10.0, 0.0));
        assert!(point_on_line(Point::new_scale(5.0, 0.0), &l));
        // The ends are not "on" the line by this definition.
        assert!(!point_on_line(Point::new_scale(0.0, 0.0), &l));
        assert!(!point_on_line(Point::new_scale(10.0, 0.0), &l));
        // Off the line.
        assert!(!point_on_line(Point::new_scale(5.0, 1.0), &l));
        // A vertical line takes the y branch.
        let v = Line::new(Point::new_scale(0.0, 0.0), Point::new_scale(0.0, 10.0));
        assert!(point_on_line(Point::new_scale(0.0, 5.0), &v));
    }

    #[test]
    fn split_line_without_intersection_is_empty() {
        let clip = vec![rect(100.0, 100.0, 110.0, 110.0)];
        let path = vec![Point::new_scale(0.0, 0.0), Point::new_scale(10.0, 0.0)];
        assert!(split_line(&path, &clip, false).is_empty());
        assert!(split_line(&[], &clip, false).is_empty());
    }

    #[test]
    fn split_line_marks_the_clipped_middle() {
        // A horizontal line crossing a clip rectangle in the middle.
        let clip = vec![rect(4.0, -1.0, 6.0, 1.0)];
        let path = vec![Point::new_scale(0.0, 0.0), Point::new_scale(10.0, 0.0)];
        let out = split_line(&path, &clip, false);
        assert!(out.len() >= 4, "{out:?}");
        // The first and the last junction are the source end points.
        assert_eq!(out[0].p, path[0]);
        assert_eq!(out[out.len() - 1].p, path[1]);
        // Exactly the middle stretch is marked as clipped.
        let clipped: Vec<&SplitLineJunction> = out.iter().filter(|j| j.clipped).collect();
        assert!(!clipped.is_empty());
        // The clipped run starts at x = 4 mm and the following junction is at 6 mm.
        let start = out.iter().position(|j| j.clipped).unwrap();
        assert_eq!(out[start].p.x, Point::new_scale(4.0, 0.0).x);
        assert_eq!(out[start + 1].p.x, Point::new_scale(6.0, 0.0).x);
        assert!(!out[start + 1].clipped);
    }

    #[test]
    fn split_line_fully_inside_is_all_clipped() {
        let clip = vec![rect(-1.0, -1.0, 11.0, 1.0)];
        let path = vec![Point::new_scale(0.0, 0.0), Point::new_scale(10.0, 0.0)];
        let out = split_line(&path, &clip, false);
        assert_eq!(out.len(), 2);
        assert!(out[0].clipped);
        assert!(!out[1].clipped);
        assert_eq!(out[0].p, path[0]);
        assert_eq!(out[1].p, path[1]);
    }

    #[test]
    fn split_closed_polygon_drops_the_duplicated_point() {
        // A square whose right half is covered by the clip.
        let clip = vec![rect(5.0, -1.0, 20.0, 20.0)];
        let square = vec![
            Point::new_scale(0.0, 0.0),
            Point::new_scale(10.0, 0.0),
            Point::new_scale(10.0, 10.0),
            Point::new_scale(0.0, 10.0),
        ];
        let out = split_line(&square, &clip, true);
        assert!(!out.is_empty());
        // The first point is not repeated at the end.
        assert_ne!(out[0].p, out[out.len() - 1].p);
        // Every source corner still shows up somewhere in the result.
        for corner in &square {
            assert!(out.iter().any(|j| j.p == *corner), "missing {corner:?}");
        }
        // Some stretch is inside the clip and some is not.
        assert!(out.iter().any(|j| j.clipped));
        assert!(out.iter().any(|j| !j.clipped));
    }
}
