//! Port of the free functions of deps_src/clipper/clipper.{hpp,cpp}
//! (OrcaSlicer v2.3.2): `Area`, `Orientation`, `PointInPolygon`,
//! `ReversePath(s)`, `SimplifyPolygon(s)`, `CleanPolygon(s)`, `MinkowskiSum`,
//! `MinkowskiDiff`, `PolyTreeToPaths`, `ClosedPathsFromPolyTree` and
//! `OpenPathsFromPolyTree`.
//!
//! Upstream output parameters (`Paths& solution`, `Path& out_poly`) are returned
//! by value here; the computation is identical.

use crate::clipper::Clipper;
use crate::int_point::{CInt, ClipperPoint};
use crate::poly_tree::{PolyNode, PolyTree};
use crate::{ClipType, ClipperError, Path, Paths, PolyFillType, PolyType};

/// `Area(const Path&)` upstream. Positive for counter-clockwise polygons (in a
/// Y-up coordinate system).
pub fn area<P: ClipperPoint>(poly: &[P]) -> f64 {
    let size = poly.len();
    if size < 3 {
        return 0.0;
    }
    let mut a = 0.0;
    let mut j = size - 1;
    for i in 0..size {
        a += (poly[j].x() as f64 + poly[i].x() as f64) * (poly[j].y() as f64 - poly[i].y() as f64);
        j = i;
    }
    -a * 0.5
}

/// `Orientation()` upstream: `Area(poly) >= 0`.
#[inline]
pub fn orientation<P: ClipperPoint>(poly: &[P]) -> bool {
    area(poly) >= 0.0
}

/// `PointInPolygon(const IntPoint&, const Path&)` upstream. Returns 0 if false,
/// +1 if true, -1 if `pt` is ON the polygon boundary.
///
/// See "The Point in Polygon Problem for Arbitrary Polygons" by Hormann & Agathos.
pub fn point_in_polygon<P: ClipperPoint>(pt: &P, path: &[P]) -> i32 {
    let mut result = 0;
    let cnt = path.len();
    if cnt < 3 {
        return 0;
    }
    let mut ip = path[0];
    for i in 1..=cnt {
        let ip_next = if i == cnt { path[0] } else { path[i] };
        if ip_next.y() == pt.y()
            && (ip_next.x() == pt.x() || (ip.y() == pt.y() && ((ip_next.x() > pt.x()) == (ip.x() < pt.x()))))
        {
            return -1;
        }
        if (ip.y() < pt.y()) != (ip_next.y() < pt.y()) {
            if ip.x() >= pt.x() {
                if ip_next.x() > pt.x() {
                    result = 1 - result;
                } else {
                    let d = cross_product_term(&ip, &ip_next, pt);
                    if d == 0.0 {
                        return -1;
                    }
                    if (d > 0.0) == (ip_next.y() > ip.y()) {
                        result = 1 - result;
                    }
                }
            } else if ip_next.x() > pt.x() {
                let d = cross_product_term(&ip, &ip_next, pt);
                if d == 0.0 {
                    return -1;
                }
                if (d > 0.0) == (ip_next.y() > ip.y()) {
                    result = 1 - result;
                }
            }
        }
        ip = ip_next;
    }
    result
}

/// `CrossProductType(ip.x() - pt.x()) * CrossProductType(ipNext.y() - pt.y()) -
///  CrossProductType(ipNext.x() - pt.x()) * CrossProductType(ip.y() - pt.y())`
/// with `CrossProductType == double` (64-bit build).
#[inline]
fn cross_product_term<P: ClipperPoint>(ip: &P, ip_next: &P, pt: &P) -> f64 {
    (ip.x().wrapping_sub(pt.x())) as f64 * (ip_next.y().wrapping_sub(pt.y())) as f64
        - (ip_next.x().wrapping_sub(pt.x())) as f64 * (ip.y().wrapping_sub(pt.y())) as f64
}

/// `ReversePath()` upstream.
#[inline]
pub fn reverse_path<P>(p: &mut Path<P>) {
    p.reverse();
}

/// `ReversePaths()` upstream.
pub fn reverse_paths<P>(p: &mut Paths<P>) {
    for path in p.iter_mut() {
        reverse_path(path);
    }
}

/// `SimplifyPolygon()` upstream: union of a single path with the "strictly simple"
/// fix enabled by default.
pub fn simplify_polygon<P: ClipperPoint>(
    in_poly: &[P],
    fill_type: PolyFillType,
    strictly_simple: bool,
) -> Result<Paths<P>, ClipperError> {
    let mut c = Clipper::<P>::new();
    c.set_strictly_simple(strictly_simple);
    c.add_path(in_poly, PolyType::Subject, true)?;
    let mut out = Paths::new();
    c.execute(ClipType::Union, &mut out, fill_type, fill_type)?;
    Ok(out)
}

/// `SimplifyPolygons()` upstream (template in clipper.hpp): union of the paths
/// with the "strictly simple" fix enabled by default.
pub fn simplify_polygons<P, I>(
    in_polys: I,
    fill_type: PolyFillType,
    strictly_simple: bool,
) -> Result<Paths<P>, ClipperError>
where
    P: ClipperPoint,
    I: IntoIterator,
    I::Item: AsRef<[P]>,
    I::IntoIter: Clone,
{
    let mut c = Clipper::<P>::new();
    c.set_strictly_simple(strictly_simple);
    c.add_paths(in_polys, PolyType::Subject, true)?;
    let mut out = Paths::new();
    c.execute(ClipType::Union, &mut out, fill_type, fill_type)?;
    Ok(out)
}

// ---------------------------------------------------------------------------
// CleanPolygon
// ---------------------------------------------------------------------------

/// `DistanceFromLineSqrd()` upstream.
fn distance_from_line_sqrd<P: ClipperPoint>(pt: &P, ln1: &P, ln2: &P) -> f64 {
    // The equation of a line in general form (Ax + By + C = 0)
    // given 2 points (x¹,y¹) & (x²,y²) is ...
    // (y¹ - y²)x + (x² - x¹)y + (y² - y¹)x¹ - (x² - x¹)y¹ = 0
    // A = (y¹ - y²); B = (x² - x¹); C = (y² - y¹)x¹ - (x² - x¹)y¹
    // perpendicular distance of point (x³,y³) = (Ax³ + By³ + C)/Sqrt(A² + B²)
    // see http://en.wikipedia.org/wiki/Perpendicular_distance
    let a = (ln1.y().wrapping_sub(ln2.y())) as f64;
    let b = (ln2.x().wrapping_sub(ln1.x())) as f64;
    let mut c = a * ln1.x() as f64 + b * ln1.y() as f64;
    c = a * pt.x() as f64 + b * pt.y() as f64 - c;
    (c * c) / (a * a + b * b)
}

/// `SlopesNearCollinear()` upstream.
fn slopes_near_collinear<P: ClipperPoint>(pt1: &P, pt2: &P, pt3: &P, dist_sqrd: f64) -> bool {
    // this function is more accurate when the point that's geometrically
    // between the other 2 points is the one that's tested for distance.
    // ie makes it more likely to pick up 'spikes' ...
    if (pt1.x().wrapping_sub(pt2.x())).abs() > (pt1.y().wrapping_sub(pt2.y())).abs() {
        if (pt1.x() > pt2.x()) == (pt1.x() < pt3.x()) {
            distance_from_line_sqrd(pt1, pt2, pt3) < dist_sqrd
        } else if (pt2.x() > pt1.x()) == (pt2.x() < pt3.x()) {
            distance_from_line_sqrd(pt2, pt1, pt3) < dist_sqrd
        } else {
            distance_from_line_sqrd(pt3, pt1, pt2) < dist_sqrd
        }
    } else if (pt1.y() > pt2.y()) == (pt1.y() < pt3.y()) {
        distance_from_line_sqrd(pt1, pt2, pt3) < dist_sqrd
    } else if (pt2.y() > pt1.y()) == (pt2.y() < pt3.y()) {
        distance_from_line_sqrd(pt2, pt1, pt3) < dist_sqrd
    } else {
        distance_from_line_sqrd(pt3, pt1, pt2) < dist_sqrd
    }
}

/// `PointsAreClose()` upstream.
#[inline]
fn points_are_close<P: ClipperPoint>(pt1: &P, pt2: &P, dist_sqrd: f64) -> bool {
    let dx = (pt1.x().wrapping_sub(pt2.x())) as f64;
    let dy = (pt1.y().wrapping_sub(pt2.y())) as f64;
    (dx * dx) + (dy * dy) <= dist_sqrd
}

/// The `OutPt` ring used by `CleanPolygon()` upstream (a local, index-linked copy).
#[derive(Clone, Copy)]
struct CleanPt<P> {
    idx: i32,
    pt: P,
    next: usize,
    prev: usize,
}

/// `ExcludeOp()` upstream: unlink `op`, return its predecessor with `Idx` reset.
#[inline]
fn exclude_op<P: Copy>(pts: &mut [CleanPt<P>], op: usize) -> usize {
    let result = pts[op].prev;
    let next = pts[op].next;
    pts[result].next = next;
    pts[next].prev = result;
    pts[result].idx = 0;
    result
}

/// `CleanPolygon(const Path&, Path&, double)` upstream: removes vertices that are
/// within `distance` of their neighbours or of the line through their neighbours
/// (`distance` in units/pixels, default 1.415 ≈ sqrt(2)). Simplifies the polygon
/// using a linked list of points.
pub fn clean_polygon<P: ClipperPoint>(in_poly: &[P], distance: f64) -> Path<P> {
    let mut size = in_poly.len();
    if size == 0 {
        return Path::new();
    }

    let mut out_pts: Vec<CleanPt<P>> = Vec::with_capacity(size);
    for (i, pt) in in_poly.iter().enumerate() {
        out_pts.push(CleanPt {
            idx: 0,
            pt: *pt,
            next: (i + 1) % size,
            prev: (i + size - 1) % size,
        });
    }

    let dist_sqrd = distance * distance;
    let mut op = 0usize;
    while out_pts[op].idx == 0 && out_pts[op].next != out_pts[op].prev {
        let (prev, next) = (out_pts[op].prev, out_pts[op].next);
        if points_are_close(&out_pts[op].pt, &out_pts[prev].pt, dist_sqrd) {
            op = exclude_op(&mut out_pts, op);
            size -= 1;
        } else if points_are_close(&out_pts[prev].pt, &out_pts[next].pt, dist_sqrd) {
            exclude_op(&mut out_pts, next);
            op = exclude_op(&mut out_pts, op);
            size -= 2;
        } else if slopes_near_collinear(&out_pts[prev].pt, &out_pts[op].pt, &out_pts[next].pt, dist_sqrd) {
            op = exclude_op(&mut out_pts, op);
            size -= 1;
        } else {
            out_pts[op].idx = 1;
            op = next;
        }
    }

    if size < 3 {
        size = 0;
    }
    let mut out_poly = Path::with_capacity(size);
    for _ in 0..size {
        out_poly.push(out_pts[op].pt);
        op = out_pts[op].next;
    }
    out_poly
}

/// `CleanPolygon(Path&, double)` upstream: in-place variant.
pub fn clean_polygon_in_place<P: ClipperPoint>(poly: &mut Path<P>, distance: f64) {
    *poly = clean_polygon(poly, distance);
}

/// `CleanPolygons(const Paths&, Paths&, double)` upstream.
pub fn clean_polygons<P: ClipperPoint>(in_polys: &[Path<P>], distance: f64) -> Paths<P> {
    in_polys.iter().map(|p| clean_polygon(p, distance)).collect()
}

/// `CleanPolygons(Paths&, double)` upstream: in-place variant.
pub fn clean_polygons_in_place<P: ClipperPoint>(polys: &mut Paths<P>, distance: f64) {
    for poly in polys.iter_mut() {
        clean_polygon_in_place(poly, distance);
    }
}

/// Default `distance` of `CleanPolygon(s)` upstream.
pub const CLEAN_POLYGON_DEFAULT_DISTANCE: f64 = 1.415;

// ---------------------------------------------------------------------------
// Minkowski
// ---------------------------------------------------------------------------

/// `Minkowski()` upstream (internal).
fn minkowski<P: ClipperPoint>(poly: &[P], path: &[P], is_sum: bool, is_closed: bool) -> Paths<P> {
    let delta = if is_closed { 1 } else { 0 };
    let poly_cnt = poly.len();
    let path_cnt = path.len();
    let mut pp: Paths<P> = Vec::with_capacity(path_cnt);
    if is_sum {
        for pi in path {
            let mut p = Path::with_capacity(poly_cnt);
            for pj in poly {
                p.push(P::from_xy(
                    pi.x().wrapping_add(pj.x()),
                    pi.y().wrapping_add(pj.y()),
                ));
            }
            pp.push(p);
        }
    } else {
        for pi in path {
            let mut p = Path::with_capacity(poly_cnt);
            for pj in poly {
                p.push(P::from_xy(
                    pi.x().wrapping_sub(pj.x()),
                    pi.y().wrapping_sub(pj.y()),
                ));
            }
            pp.push(p);
        }
    }

    let mut solution: Paths<P> = Vec::with_capacity((path_cnt + delta) * (poly_cnt + 1));
    if path_cnt == 0 || poly_cnt == 0 {
        // Upstream would index out of bounds here; an empty result is the only
        // sensible outcome.
        return solution;
    }
    for i in 0..(path_cnt - 1 + delta) {
        for j in 0..poly_cnt {
            let mut quad: Path<P> = Vec::with_capacity(4);
            quad.push(pp[i % path_cnt][j % poly_cnt]);
            quad.push(pp[(i + 1) % path_cnt][j % poly_cnt]);
            quad.push(pp[(i + 1) % path_cnt][(j + 1) % poly_cnt]);
            quad.push(pp[i % path_cnt][(j + 1) % poly_cnt]);
            if !orientation(&quad) {
                reverse_path(&mut quad);
            }
            solution.push(quad);
        }
    }
    solution
}

/// `MinkowskiSum(const Path& pattern, const Path& path, Paths&, bool)` upstream.
pub fn minkowski_sum<P: ClipperPoint>(
    pattern: &[P],
    path: &[P],
    path_is_closed: bool,
) -> Result<Paths<P>, ClipperError> {
    let quads = minkowski(pattern, path, true, path_is_closed);
    let mut c = Clipper::<P>::new();
    c.add_paths(&quads, PolyType::Subject, true)?;
    let mut solution = Paths::new();
    c.execute(
        ClipType::Union,
        &mut solution,
        PolyFillType::NonZero,
        PolyFillType::NonZero,
    )?;
    Ok(solution)
}

/// `TranslatePath()` upstream.
fn translate_path<P: ClipperPoint>(input: &[P], delta: &P) -> Path<P> {
    input
        .iter()
        .map(|p| P::from_xy(p.x().wrapping_add(delta.x()), p.y().wrapping_add(delta.y())))
        .collect()
}

/// `MinkowskiSum(const Path& pattern, const Paths& paths, Paths&, bool)` upstream.
pub fn minkowski_sum_paths<P: ClipperPoint>(
    pattern: &[P],
    paths: &[Path<P>],
    path_is_closed: bool,
) -> Result<Paths<P>, ClipperError> {
    let mut c = Clipper::<P>::new();
    for path in paths {
        let tmp = minkowski(pattern, path, true, path_is_closed);
        c.add_paths(&tmp, PolyType::Subject, true)?;
        if path_is_closed {
            if let Some(first) = pattern.first() {
                let tmp2 = translate_path(path, first);
                c.add_path(&tmp2, PolyType::Clip, true)?;
            }
        }
    }
    let mut solution = Paths::new();
    c.execute(
        ClipType::Union,
        &mut solution,
        PolyFillType::NonZero,
        PolyFillType::NonZero,
    )?;
    Ok(solution)
}

/// `MinkowskiDiff()` upstream.
pub fn minkowski_diff<P: ClipperPoint>(poly1: &[P], poly2: &[P]) -> Result<Paths<P>, ClipperError> {
    let quads = minkowski(poly1, poly2, false, true);
    let mut c = Clipper::<P>::new();
    c.add_paths(&quads, PolyType::Subject, true)?;
    let mut solution = Paths::new();
    c.execute(
        ClipType::Union,
        &mut solution,
        PolyFillType::NonZero,
        PolyFillType::NonZero,
    )?;
    Ok(solution)
}

// ---------------------------------------------------------------------------
// PolyTree conversions
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, PartialEq, Eq)]
enum NodeType {
    Any,
    Open,
    Closed,
}

/// `AddPolyNodeToPaths()` upstream: depth-first, the node's own contour first.
fn add_poly_node_to_paths<P: ClipperPoint>(polynode: &PolyNode<P>, nodetype: NodeType, paths: &mut Paths<P>) {
    let mut matches = true;
    if nodetype == NodeType::Closed {
        matches = !polynode.is_open();
    } else if nodetype == NodeType::Open {
        return;
    }

    if !polynode.contour.is_empty() && matches {
        paths.push(polynode.contour.clone());
    }
    for child in &polynode.childs {
        add_poly_node_to_paths(child, nodetype, paths);
    }
}

/// Owning variant of `AddPolyNodeToPaths()` (upstream `PolyNode&&` overload).
fn add_poly_node_into_paths<P: ClipperPoint>(
    polynode: PolyNode<P>,
    nodetype: NodeType,
    paths: &mut Paths<P>,
) {
    let mut matches = true;
    if nodetype == NodeType::Closed {
        matches = !polynode.is_open();
    } else if nodetype == NodeType::Open {
        return;
    }

    let PolyNode { contour, childs, .. } = polynode;
    if !contour.is_empty() && matches {
        paths.push(contour);
    }
    for child in childs {
        add_poly_node_into_paths(child, nodetype, paths);
    }
}

/// `PolyTreeToPaths(const PolyTree&, Paths&)` upstream: all contours, open and
/// closed, in depth-first order.
pub fn poly_tree_to_paths<P: ClipperPoint>(polytree: &PolyTree<P>) -> Paths<P> {
    let mut paths = Paths::with_capacity(polytree.total());
    add_poly_node_to_paths(polytree, NodeType::Any, &mut paths);
    paths
}

/// `PolyTreeToPaths(PolyTree&&, Paths&)` upstream: consumes the tree, moving the
/// contours out without copying.
pub fn poly_tree_into_paths<P: ClipperPoint>(polytree: PolyTree<P>) -> Paths<P> {
    let mut paths = Paths::with_capacity(polytree.total());
    let root = polytree.into_root();
    add_poly_node_into_paths(root, NodeType::Any, &mut paths);
    paths
}

/// `ClosedPathsFromPolyTree()` upstream.
pub fn closed_paths_from_poly_tree<P: ClipperPoint>(polytree: &PolyTree<P>) -> Paths<P> {
    let mut paths = Paths::with_capacity(polytree.total());
    add_poly_node_to_paths(polytree, NodeType::Closed, &mut paths);
    paths
}

/// `OpenPathsFromPolyTree()` upstream. Open paths are top level only.
pub fn open_paths_from_poly_tree<P: ClipperPoint>(polytree: &PolyTree<P>) -> Paths<P> {
    let mut paths = Paths::with_capacity(polytree.total());
    for child in &polytree.childs {
        if child.is_open() {
            paths.push(child.contour.clone());
        }
    }
    paths
}

/// Helper mirroring `IntPoint2d(x, y)` upstream: a point with `z == 0`.
#[inline]
pub fn int_point_2d<P: ClipperPoint>(x: CInt, y: CInt) -> P {
    P::from_xy(x, y)
}
