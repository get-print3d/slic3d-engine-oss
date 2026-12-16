//! Port of libslic3r/ClipperUtils.{hpp,cpp} and libslic3r/ClipperZUtils.hpp
//! (OrcaSlicer v2.3.2).
//!
//! # Providers
//!
//! Upstream funnels every geometry container into ClipperLib through a family of
//! zero-copy input iterators (`ClipperUtils::EmptyPathsProvider`,
//! `SinglePathProvider`, `PathsProvider`, `MultiPointsProvider` and its
//! `PolygonsProvider` / `PolylinesProvider` aliases, `ExPolygonProvider`,
//! `ExPolygonsProvider`, `SurfacesProvider`, `SurfacesPtrProvider`). Here that
//! role is played by the [`AsPaths`] trait: one implementation per source
//! container, each visiting exactly the contours the matching upstream provider
//! yields, in the same order. [`EmptyPaths`] is `EmptyPathsProvider`; a `Polygon`,
//! a `Polyline` or a bare `Points` is a `SinglePathProvider`.
//!
//! Upstream's `ClipperLib::IntPoint` *is* `Slic3r::Point`, so no conversion
//! happens there. In this port the two are distinct types, so each provider is
//! materialised into [`ClipperPaths`] by [`slic3r_multi_points_to_clipper_paths`]
//! before it reaches the clipper. The traversal order, and therefore the clipper
//! input order, is unchanged.
//!
//! # Overloads
//!
//! C++ overloading is replaced by generic functions over [`AsPaths`] (for the
//! boolean operations) and [`OffsetSource`] / [`ExPolygonSource`] (for the offset
//! family, whose algorithm genuinely differs per input type). Where upstream
//! relies on default arguments the short name applies the upstream defaults and a
//! `_jt` suffixed twin takes the join type and miter limit explicitly.
//!
//! # Errors
//!
//! `ClipperLib` throws `clipperException` on coordinates outside its allowed
//! range; upstream `ClipperUtils` never catches it, so it aborts slicing. The
//! ported clipper returns `Result`, and this module panics with the upstream
//! message, which keeps every public signature infallible as upstream's is.
//!
//! # Not ported
//!
//! - `export_clipper_input_polygons_bin` (a `CLIPPER_UTILS_DEBUG` dump).

use crate::shortest_path::chain_clipper_polynodes;
use slic3r_clipper::{
    self as clipper, ClipType, ClipperError, ClipperOffset, EndType, IntPoint, IntPointZ, JoinType,
    PolyFillType, PolyNode, PolyTree, PolyType,
};

use crate::bounding_box::BoundingBox;
use crate::expolygon::{self, ExPolygon, ExPolygons};
use crate::libslic3r::{scaled_epsilon, CoordT};
use crate::line::{Line, Lines};
use crate::multipoint::MultiPoint;
use crate::point::{cross2, Point, Points, Vec2d, Vec3i32};
use crate::polygon::{Polygon, Polygons};
use crate::polyline::{Polyline, Polylines};
use crate::surface::Surface;

/// `ClipperLib::Path` over the 2-D point type.
pub type ClipperPath = Vec<IntPoint>;
/// `ClipperLib::Paths`.
pub type ClipperPaths = Vec<ClipperPath>;
/// `ClipperLib_Z::Path`.
pub type ZPath = Vec<IntPointZ>;
/// `ClipperLib_Z::Paths`.
pub type ZPaths = Vec<ZPath>;

/// `ClipperUtils::ZPoint` (`Vec3i32`, *not* `ClipperLib_Z::IntPoint`): the point
/// type of `clip_clipper_polygon_with_subject_bbox`'s Z overload.
pub type ZPoint = Vec3i32;
/// `ClipperUtils::ZPoints`.
pub type ZPoints = Vec<Vec3i32>;

// ---------------------------------------------------------------------------
// Constants
// ---------------------------------------------------------------------------

/// `ClipperSafetyOffset`: 10 scaled units (10 um at the default scaling factor).
pub const CLIPPER_SAFETY_OFFSET: f32 = 10.0;

/// `DefaultJoinType`.
pub const DEFAULT_JOIN_TYPE: JoinType = JoinType::Miter;

/// `DefaultEndType`.
pub const DEFAULT_END_TYPE: EndType = EndType::OpenButt;

/// `DefaultMiterLimit`.
///
/// Upstream FIXME, kept verbatim: "evaluate the default miter limit. 3 seems to
/// be extreme, Cura uses 1.2. Mitter Limit 3 is useful for perimeter generator,
/// where sharp corners are extruded without needing a gap fill. However such a
/// high limit causes issues with large positive or negative offsets, where a
/// sharp corner is extended excessively."
pub const DEFAULT_MITER_LIMIT: f64 = 3.0;

/// `DefaultLineJoinType`.
pub const DEFAULT_LINE_JOIN_TYPE: JoinType = JoinType::Square;

/// `DefaultLineMiterLimit`. The miter limit is ignored for `jtSquare`.
pub const DEFAULT_LINE_MITER_LIMIT: f64 = 0.0;

/// `ClipperOffsetShortestEdgeFactor`: decimation factor applied on the input
/// contour when offsetting, multiplied by the offset distance.
pub const CLIPPER_OFFSET_SHORTEST_EDGE_FACTOR: f64 = 0.005;

/// `enum class ApplySafetyOffset`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
pub enum ApplySafetyOffset {
    #[default]
    No,
    Yes,
}

#[inline]
fn unwrap_clipper<T>(r: Result<T, ClipperError>) -> T {
    match r {
        Ok(v) => v,
        Err(e) => panic!("ClipperLib: {}", e.message()),
    }
}

// ---------------------------------------------------------------------------
// Slic3r <-> Clipper conversions
// ---------------------------------------------------------------------------

/// One `Slic3r::Points` as a `ClipperLib::Path` (the identity upstream, where
/// `ClipperLib::IntPoint` is `Slic3r::Point`).
#[inline]
pub fn slic3r_points_to_clipper_path(points: &[Point]) -> ClipperPath {
    points.iter().map(|p| IntPoint::new(p.x, p.y)).collect()
}

/// `ClipperPath_to_Slic3rPolygon`.
#[inline]
pub fn clipper_path_to_slic3r_polygon(path: &[IntPoint]) -> Polygon {
    Polygon::from_points(path.iter().map(|p| Point::new(p.x, p.y)).collect())
}

/// `ClipperPath_to_Slic3rPolyline`.
#[inline]
pub fn clipper_path_to_slic3r_polyline(path: &[IntPoint]) -> Polyline {
    Polyline::from_points(path.iter().map(|p| Point::new(p.x, p.y)).collect())
}

/// `ClipperPaths_to_Slic3rPolygons` (`to_polygons(ClipperLib::Paths&&)`).
#[inline]
pub fn clipper_paths_to_slic3r_polygons(paths: &[ClipperPath]) -> Polygons {
    paths.iter().map(|p| clipper_path_to_slic3r_polygon(p)).collect()
}

/// `ClipperPaths_to_Slic3rPolylines`.
#[inline]
pub fn clipper_paths_to_slic3r_polylines(paths: &[ClipperPath]) -> Polylines {
    paths.iter().map(|p| clipper_path_to_slic3r_polyline(p)).collect()
}

/// `Slic3rMultiPoints_to_ClipperPaths`: materialise any [`AsPaths`] source into
/// clipper paths, in the traversal order of the matching upstream provider.
pub fn slic3r_multi_points_to_clipper_paths<S: AsPaths + ?Sized>(src: &S) -> ClipperPaths {
    let mut out = ClipperPaths::with_capacity(src.paths_len());
    src.visit_paths(&mut |pts: &Points| out.push(slic3r_points_to_clipper_path(pts)));
    out
}

/// `ClipperPaths_to_Slic3rExPolygons(input, do_union = false)`: perform a union of
/// the input polygons (non-zero rule when `do_union`, even-odd otherwise) and
/// convert to `ExPolygons`.
pub fn clipper_paths_to_slic3r_expolygons(input: &[ClipperPath], do_union: bool) -> ExPolygons {
    poly_tree_to_expolygons(clipper_union_pt(
        input,
        if do_union {
            PolyFillType::NonZero
        } else {
            PolyFillType::EvenOdd
        },
    ))
}

/// `PolyTreeToExPolygons(ClipperLib::PolyTree&&)`.
pub fn poly_tree_to_expolygons(polytree: PolyTree<IntPoint>) -> ExPolygons {
    fn count(polynode: &PolyNode<IntPoint>) -> usize {
        let mut cnt = 1;
        for child in &polynode.childs {
            for grandchild in &child.childs {
                cnt += count(grandchild);
            }
        }
        cnt
    }

    fn recurse(polynode: PolyNode<IntPoint>, expolygons: &mut ExPolygons) {
        let cnt = expolygons.len();
        expolygons.push(ExPolygon::default());
        expolygons[cnt].contour = clipper_path_to_slic3r_polygon(&polynode.contour);
        expolygons[cnt].holes = Polygons::with_capacity(polynode.childs.len());
        // Push the holes first, then recurse into the outer polygons nested
        // within them, exactly as upstream does.
        for child in &polynode.childs {
            expolygons[cnt]
                .holes
                .push(clipper_path_to_slic3r_polygon(&child.contour));
        }
        for child in polynode.childs {
            for grandchild in child.childs {
                recurse(grandchild, expolygons);
            }
        }
    }

    let root = polytree.into_root();
    let mut retval = ExPolygons::with_capacity(root.childs.iter().map(count).sum());
    for child in root.childs {
        recurse(child, &mut retval);
    }
    retval
}

/// `PolyTreeToPolylines(ClipperLib::PolyTree&&)`: pre-order traversal, skipping
/// empty contours (the tree root).
pub fn poly_tree_to_polylines(polytree: PolyTree<IntPoint>) -> Polylines {
    fn add(polynode: PolyNode<IntPoint>, out: &mut Polylines) {
        if !polynode.contour.is_empty() {
            out.push(clipper_path_to_slic3r_polyline(&polynode.contour));
        }
        for child in polynode.childs {
            add(child, out);
        }
    }
    let total = polytree.total();
    let mut out = Polylines::with_capacity(total);
    add(polytree.into_root(), &mut out);
    out
}

/// `has_duplicate_points(const ClipperLib::PolyTree&)`: local test inside each of
/// the contours (upstream keeps a disabled global variant next to it).
pub fn poly_tree_has_duplicate_points(polytree: &PolyTree<IntPoint>) -> bool {
    fn recurse(polynode: &PolyNode<IntPoint>) -> bool {
        let pts: Points = polynode.contour.iter().map(|p| Point::new(p.x, p.y)).collect();
        if crate::point::has_duplicate_points(&pts) {
            return true;
        }
        polynode.childs.iter().any(recurse)
    }
    polytree.childs.iter().any(recurse)
}

// ---------------------------------------------------------------------------
// Path providers
// ---------------------------------------------------------------------------

/// A source of closed or open contours for the clipper, mirroring the upstream
/// `ClipperUtils::*Provider` iterator adaptors.
pub trait AsPaths {
    /// `size()` of the upstream provider: the number of contours that will be
    /// visited.
    fn paths_len(&self) -> usize;
    /// Visit each contour in the upstream provider's traversal order.
    fn visit_paths(&self, f: &mut dyn FnMut(&Points));
}

/// `ClipperUtils::EmptyPathsProvider`.
#[derive(Clone, Copy, Debug, Default)]
pub struct EmptyPaths;

impl AsPaths for EmptyPaths {
    #[inline]
    fn paths_len(&self) -> usize {
        0
    }
    #[inline]
    fn visit_paths(&self, _f: &mut dyn FnMut(&Points)) {}
}

/// `ClipperUtils::SinglePathProvider(points)`.
impl AsPaths for Points {
    #[inline]
    fn paths_len(&self) -> usize {
        1
    }
    #[inline]
    fn visit_paths(&self, f: &mut dyn FnMut(&Points)) {
        f(self)
    }
}

/// `ClipperUtils::SinglePathProvider(polygon.points)`.
impl AsPaths for Polygon {
    #[inline]
    fn paths_len(&self) -> usize {
        1
    }
    #[inline]
    fn visit_paths(&self, f: &mut dyn FnMut(&Points)) {
        f(&self.points)
    }
}

/// `ClipperUtils::SinglePathProvider(polyline.points)`.
impl AsPaths for Polyline {
    #[inline]
    fn paths_len(&self) -> usize {
        1
    }
    #[inline]
    fn visit_paths(&self, f: &mut dyn FnMut(&Points)) {
        f(&self.points)
    }
}

/// `ClipperUtils::PolygonsProvider`.
impl AsPaths for [Polygon] {
    #[inline]
    fn paths_len(&self) -> usize {
        self.len()
    }
    #[inline]
    fn visit_paths(&self, f: &mut dyn FnMut(&Points)) {
        for p in self {
            f(&p.points);
        }
    }
}

/// `ClipperUtils::PolylinesProvider`.
impl AsPaths for [Polyline] {
    #[inline]
    fn paths_len(&self) -> usize {
        self.len()
    }
    #[inline]
    fn visit_paths(&self, f: &mut dyn FnMut(&Points)) {
        for p in self {
            f(&p.points);
        }
    }
}

/// `ClipperUtils::ExPolygonProvider`: contour first, then holes in order.
impl AsPaths for ExPolygon {
    #[inline]
    fn paths_len(&self) -> usize {
        self.holes.len() + 1
    }
    fn visit_paths(&self, f: &mut dyn FnMut(&Points)) {
        f(&self.contour.points);
        for hole in &self.holes {
            f(&hole.points);
        }
    }
}

/// `ClipperUtils::ExPolygonsProvider`.
impl AsPaths for [ExPolygon] {
    #[inline]
    fn paths_len(&self) -> usize {
        expolygon::number_polygons(self)
    }
    fn visit_paths(&self, f: &mut dyn FnMut(&Points)) {
        for ex in self {
            ex.visit_paths(f);
        }
    }
}

/// `ClipperUtils::SurfacesProvider`.
impl AsPaths for [Surface] {
    #[inline]
    fn paths_len(&self) -> usize {
        crate::surface::number_polygons(self)
    }
    fn visit_paths(&self, f: &mut dyn FnMut(&Points)) {
        for s in self {
            s.expolygon.visit_paths(f);
        }
    }
}

/// `ClipperUtils::SurfacesPtrProvider`.
impl AsPaths for [&Surface] {
    #[inline]
    fn paths_len(&self) -> usize {
        crate::surface::number_polygons_ptr(self)
    }
    fn visit_paths(&self, f: &mut dyn FnMut(&Points)) {
        for s in self {
            s.expolygon.visit_paths(f);
        }
    }
}

impl<T: ?Sized + AsPaths> AsPaths for &T {
    #[inline]
    fn paths_len(&self) -> usize {
        (**self).paths_len()
    }
    #[inline]
    fn visit_paths(&self, f: &mut dyn FnMut(&Points)) {
        (**self).visit_paths(f)
    }
}

macro_rules! as_paths_for_vec {
    ($($t:ty),* $(,)?) => {$(
        impl AsPaths for Vec<$t> {
            #[inline]
            fn paths_len(&self) -> usize {
                <[$t] as AsPaths>::paths_len(self)
            }
            #[inline]
            fn visit_paths(&self, f: &mut dyn FnMut(&Points)) {
                <[$t] as AsPaths>::visit_paths(self, f)
            }
        }
    )*};
}
as_paths_for_vec!(Polygon, Polyline, ExPolygon, Surface, &Surface);

/// A source of `ExPolygon`s for the offset routines that offset each expolygon
/// separately (`expolygons_offset*` upstream, instantiated for `ExPolygons`,
/// `Surfaces` and `SurfacesPtr`).
pub trait ExPolygonSource {
    fn expolygons_len(&self) -> usize;
    fn visit_expolygons(&self, f: &mut dyn FnMut(&ExPolygon));
}

impl ExPolygonSource for [ExPolygon] {
    #[inline]
    fn expolygons_len(&self) -> usize {
        self.len()
    }
    #[inline]
    fn visit_expolygons(&self, f: &mut dyn FnMut(&ExPolygon)) {
        for ex in self {
            f(ex);
        }
    }
}

impl ExPolygonSource for [Surface] {
    #[inline]
    fn expolygons_len(&self) -> usize {
        self.len()
    }
    #[inline]
    fn visit_expolygons(&self, f: &mut dyn FnMut(&ExPolygon)) {
        for s in self {
            f(&s.expolygon);
        }
    }
}

impl ExPolygonSource for [&Surface] {
    #[inline]
    fn expolygons_len(&self) -> usize {
        self.len()
    }
    #[inline]
    fn visit_expolygons(&self, f: &mut dyn FnMut(&ExPolygon)) {
        for s in self {
            f(&s.expolygon);
        }
    }
}

impl<T: ?Sized + ExPolygonSource> ExPolygonSource for &T {
    #[inline]
    fn expolygons_len(&self) -> usize {
        (**self).expolygons_len()
    }
    #[inline]
    fn visit_expolygons(&self, f: &mut dyn FnMut(&ExPolygon)) {
        (**self).visit_expolygons(f)
    }
}

macro_rules! expolygon_source_for_vec {
    ($($t:ty),* $(,)?) => {$(
        impl ExPolygonSource for Vec<$t> {
            #[inline]
            fn expolygons_len(&self) -> usize {
                <[$t] as ExPolygonSource>::expolygons_len(self)
            }
            #[inline]
            fn visit_expolygons(&self, f: &mut dyn FnMut(&ExPolygon)) {
                <[$t] as ExPolygonSource>::visit_expolygons(self, f)
            }
        }
    )*};
}
expolygon_source_for_vec!(ExPolygon, Surface, &Surface);

// ---------------------------------------------------------------------------
// clip_clipper_polygon_with_subject_bbox
// ---------------------------------------------------------------------------

/// The coordinate accessors `clip_clipper_polygon_with_subject_bbox_templ` needs
/// from its point type (`Point` and `ClipperUtils::ZPoint`).
trait BBoxClipPoint: Copy {
    fn cx(self) -> CoordT;
    fn cy(self) -> CoordT;
}

impl BBoxClipPoint for Point {
    #[inline]
    fn cx(self) -> CoordT {
        self.x
    }
    #[inline]
    fn cy(self) -> CoordT {
        self.y
    }
}

impl BBoxClipPoint for Vec3i32 {
    #[inline]
    fn cx(self) -> CoordT {
        self.x as CoordT
    }
    #[inline]
    fn cy(self) -> CoordT {
        self.y as CoordT
    }
}

/// `clip_clipper_polygon_with_subject_bbox_templ`.
///
/// Clips a source polygon that is to be used as a *clipping* polygon against a
/// bounding box around the *subject* polygon. Useful as an optimisation for
/// expensive ClipperLib operations, for example when clipping source polygons one
/// by one with a set of polygons covering the whole layer below.
///
/// Upstream quirk, preserved: the trailing "never produce just a single point
/// output polygon" block appends `src.back()` (the *last source* point) when the
/// side test passes, not the point the test was computed for, and the `if` has no
/// braces so only the `emplace_back` is guarded. Pinned by
/// `clip_with_subject_bbox_appends_last_source_point`.
fn clip_clipper_polygon_with_subject_bbox_templ<P: BBoxClipPoint>(
    src: &[P],
    bbox: &BoundingBox,
    out: &mut Vec<P>,
    get_entire_polygons: bool,
) {
    out.clear();
    let cnt = src.len();
    if cnt < 3 {
        return;
    }

    // Side::Left = 1, Right = 2, Top = 4, Bottom = 8.
    let sides = |p: P| -> i32 {
        (p.cx() < bbox.min.x) as i32
            + ((p.cx() > bbox.max.x) as i32) * 2
            + ((p.cy() < bbox.min.y) as i32) * 8
            + ((p.cy() > bbox.max.y) as i32) * 4
    };

    let mut sides_prev = sides(src[cnt - 1]);
    let mut sides_this = sides(src[0]);
    let last = cnt - 1;
    for i in 0..last {
        let sides_next = sides(src[i + 1]);
        if
        // This point is inside. Take it.
        sides_this == 0 ||
            // Either this point is outside and previous or next is inside, or
            // the edge possibly cuts corner of the bounding box.
            (sides_prev & sides_this & sides_next) == 0
        {
            out.push(src[i]);
            sides_prev = sides_this;
        } else {
            // All the three points (this, prev, next) are outside at the same
            // side. Ignore this point.
        }
        sides_this = sides_next;
    }

    // Never produce just a single point output polygon.
    if !out.is_empty() {
        if get_entire_polygons {
            out.clear();
            out.extend_from_slice(src);
        } else {
            let sides_next = sides(out[0]);
            if sides_this == 0 || (sides_prev & sides_this & sides_next) == 0 {
                out.push(src[cnt - 1]);
            }
        }
    }
}

/// `clip_clipper_polygon_with_subject_bbox(const Points&, const BoundingBox&, Points&, bool)`.
pub fn clip_clipper_polygon_with_subject_bbox_into(
    src: &[Point],
    bbox: &BoundingBox,
    out: &mut Points,
    get_entire_polygons: bool,
) {
    clip_clipper_polygon_with_subject_bbox_templ(src, bbox, out, get_entire_polygons);
}

/// `clip_clipper_polygon_with_subject_bbox(const ZPoints&, const BoundingBox&, ZPoints&)`.
pub fn clip_clipper_zpolygon_with_subject_bbox_into(src: &[ZPoint], bbox: &BoundingBox, out: &mut ZPoints) {
    clip_clipper_polygon_with_subject_bbox_templ(src, bbox, out, false);
}

/// `[[nodiscard]] Points clip_clipper_polygon_with_subject_bbox(const Points&, const BoundingBox&)`.
pub fn clip_clipper_polygon_with_subject_bbox_points(src: &[Point], bbox: &BoundingBox) -> Points {
    let mut out = Points::new();
    clip_clipper_polygon_with_subject_bbox_templ(src, bbox, &mut out, false);
    out
}

/// `[[nodiscard]] ZPoints clip_clipper_polygon_with_subject_bbox(const ZPoints&, const BoundingBox&)`.
pub fn clip_clipper_polygon_with_subject_bbox_zpoints(src: &[ZPoint], bbox: &BoundingBox) -> ZPoints {
    let mut out = ZPoints::new();
    clip_clipper_polygon_with_subject_bbox_templ(src, bbox, &mut out, false);
    out
}

/// `[[nodiscard]] Polygon clip_clipper_polygon_with_subject_bbox(const Polygon&, const BoundingBox&, bool)`.
pub fn clip_clipper_polygon_with_subject_bbox(
    src: &Polygon,
    bbox: &BoundingBox,
    get_entire_polygons: bool,
) -> Polygon {
    let mut out = Polygon::new();
    clip_clipper_polygon_with_subject_bbox_templ(&src.points, bbox, &mut out.points, get_entire_polygons);
    out
}

/// `[[nodiscard]] Polygons clip_clipper_polygons_with_subject_bbox(const Polygons&, const BoundingBox&)`.
pub fn clip_clipper_polygons_with_subject_bbox(src: &[Polygon], bbox: &BoundingBox) -> Polygons {
    let mut out = Polygons::with_capacity(src.len());
    for p in src {
        out.push(clip_clipper_polygon_with_subject_bbox(p, bbox, false));
    }
    out.retain(|p| !p.points.is_empty());
    out
}

/// `[[nodiscard]] Polygons clip_clipper_polygons_with_subject_bbox(const ExPolygon&, const BoundingBox&, bool)`.
pub fn clip_clipper_polygons_with_subject_bbox_expolygon(
    src: &ExPolygon,
    bbox: &BoundingBox,
    get_entire_polygons: bool,
) -> Polygons {
    let mut out = Polygons::with_capacity(src.num_contours());
    out.push(clip_clipper_polygon_with_subject_bbox(
        &src.contour,
        bbox,
        get_entire_polygons,
    ));
    for p in &src.holes {
        out.push(clip_clipper_polygon_with_subject_bbox(
            p,
            bbox,
            get_entire_polygons,
        ));
    }
    out.retain(|p| !p.points.is_empty());
    out
}

/// `[[nodiscard]] Polygons clip_clipper_polygons_with_subject_bbox(const ExPolygons&, const BoundingBox&, bool)`.
pub fn clip_clipper_polygons_with_subject_bbox_expolygons(
    src: &[ExPolygon],
    bbox: &BoundingBox,
    get_entire_polygons: bool,
) -> Polygons {
    let mut out = Polygons::with_capacity(expolygon::number_polygons(src));
    for p in src {
        out.extend(clip_clipper_polygons_with_subject_bbox_expolygon(
            p,
            bbox,
            get_entire_polygons,
        ));
    }
    out.retain(|p| !p.points.is_empty());
    out
}

// ---------------------------------------------------------------------------
// ClipperZUtils
// ---------------------------------------------------------------------------

/// `ClipperZUtils::zpoint_lower`.
#[inline]
pub fn zpoint_lower(l: &IntPointZ, r: &IntPointZ) -> bool {
    l.x < r.x || (l.x == r.x && (l.y < r.y || (l.y == r.y && l.z < r.z)))
}

/// `ClipperZUtils::to_zpath<Open>(path, z)`: convert a single path to a path with
/// a given Z coordinate; if `open`, duplicate the first point at the end.
///
/// Upstream quirk, preserved: the reservation reads
/// `out.reserve((path.size() + Open) ? 1 : 0)`, which is a misplaced parenthesis
/// (it reserves 1 for every non-empty path) and has no effect on the result.
pub fn to_zpath(path: &[Point], z: CoordT, open: bool) -> ZPath {
    let mut out = ZPath::new();
    if !path.is_empty() {
        for p in path {
            out.push(IntPointZ::new(p.x, p.y, z));
        }
        if open {
            out.push(out[0]);
        }
    }
    out
}

/// `ClipperZUtils::to_zpaths<Open>(paths, z)`.
pub fn to_zpaths(paths: &[Points], z: CoordT, open: bool) -> ZPaths {
    paths.iter().map(|p| to_zpath(p, z, open)).collect()
}

/// `ClipperZUtils::expolygons_to_zpaths<Open>(src, base_idx)`: convert multiple
/// expolygons into z-paths with Z given by the index of the source expolygon
/// offset by `base_idx`, which is advanced past the converted expolygons.
pub fn expolygons_to_zpaths(src: &[ExPolygon], base_idx: &mut CoordT, open: bool) -> ZPaths {
    let mut out = ZPaths::with_capacity(src.iter().map(|ex| ex.num_contours()).sum());
    for expoly in src {
        out.push(to_zpath(&expoly.contour.points, *base_idx, open));
        for hole in &expoly.holes {
            out.push(to_zpath(&hole.points, *base_idx, open));
        }
        *base_idx += 1;
    }
    out
}

/// `ClipperZUtils::from_zpath<Open>(path)`.
pub fn from_zpath(path: &[IntPointZ], open: bool) -> Points {
    let mut out = Points::new();
    if !path.is_empty() {
        for p in path {
            out.push(Point::new(p.x, p.y));
        }
        if open {
            out.push(out[0]);
        }
    }
    out
}

/// `ClipperZUtils::from_zpaths<Open>(paths, out)`.
pub fn from_zpaths_into(paths: &[ZPath], out: &mut Vec<Points>, open: bool) {
    out.reserve(paths.len());
    for path in paths {
        out.push(from_zpath(path, open));
    }
}

/// `ClipperZUtils::from_zpaths<Open>(paths)`.
pub fn from_zpaths(paths: &[ZPath], open: bool) -> Vec<Points> {
    let mut out = Vec::new();
    from_zpaths_into(paths, &mut out, open);
    out
}

/// `ClipperZUtils::ClipperZIntersectionVisitor`: a `ZFillCallback` that records
/// which two source contours produced each intersection point and stores a
/// `-1`-based negative index into its `intersections` vector in the point's Z.
#[derive(Debug, Default)]
pub struct ClipperZIntersectionVisitor {
    intersections: Vec<(CoordT, CoordT)>,
}

impl ClipperZIntersectionVisitor {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn reset(&mut self) {
        self.intersections.clear();
    }

    /// `operator()(e1bot, e1top, e2bot, e2top, pt)`.
    pub fn visit(
        &mut self,
        e1bot: &IntPointZ,
        e1top: &IntPointZ,
        e2bot: &IntPointZ,
        e2top: &IntPointZ,
        pt: &mut IntPointZ,
    ) {
        let srcs_orig = [e1bot.z, e1top.z, e2bot.z, e2top.z];
        let mut srcs = srcs_orig;
        srcs.sort_unstable();
        let unique = {
            let mut n = 0usize;
            for i in 0..4 {
                if i == 0 || srcs[i] != srcs[n - 1] {
                    srcs[n] = srcs[i];
                    n += 1;
                }
            }
            n
        };
        if unique == 1 {
            // Self intersection may happen on the source contour. Just copy the Z value.
            pt.z = srcs[0];
        } else {
            debug_assert_eq!(unique, 2);
            // Store a -1 based negative index into the "intersections" vector here.
            // Upstream reads srcs[0]/srcs[1] of the *sorted* array.
            self.intersections.push((srcs[0], srcs[1]));
            pt.z = -(self.intersections.len() as CoordT);
        }
    }

    pub fn intersections(&self) -> &[(CoordT, CoordT)] {
        &self.intersections
    }
}

// ---------------------------------------------------------------------------
// Offsetting internals
// ---------------------------------------------------------------------------

/// `raw_offset(paths, offset, joinType, miterLimit, endType = etClosedPolygon)`:
/// offset CCW contours outside, CW contours (holes) inside, without a union of
/// the output paths.
fn raw_offset(
    paths: &[ClipperPath],
    offset: f32,
    join_type: JoinType,
    miter_limit: f64,
    end_type: EndType,
) -> ClipperPaths {
    let mut co: ClipperOffset<IntPoint> = ClipperOffset::new();
    let mut out = ClipperPaths::with_capacity(paths.len());
    let mut out_this = ClipperPaths::new();
    if join_type == JoinType::Round {
        co.arc_tolerance = miter_limit;
    } else {
        co.miter_limit = miter_limit;
    }
    co.shortest_edge_length = (offset as f64 * CLIPPER_OFFSET_SHORTEST_EDGE_FACTOR).abs();
    for path in paths {
        co.clear();
        // Execute reorients the contours so that the outer most contour has a
        // positive area. Thus the output contours will be CCW oriented even
        // though the input paths are CW oriented. Offset is applied after contour
        // reorientation, thus the signum of the offset value is reversed.
        co.add_path(path, join_type, end_type);
        let ccw = if end_type == EndType::ClosedPolygon {
            clipper::orientation(path)
        } else {
            true
        };
        unwrap_clipper(co.execute(&mut out_this, if ccw { offset as f64 } else { -(offset as f64) }));
        if !ccw {
            // Reverse the resulting contours.
            for p in &mut out_this {
                p.reverse();
            }
        }
        out.append(&mut out_this);
    }
    out
}

/// `safety_offset(paths)`: offset outside by 10 scaled units, one path at a time.
pub fn safety_offset(paths: &[ClipperPath]) -> ClipperPaths {
    raw_offset(
        paths,
        CLIPPER_SAFETY_OFFSET,
        DEFAULT_JOIN_TYPE,
        DEFAULT_MITER_LIMIT,
        EndType::ClosedPolygon,
    )
}

/// `raw_offset_polyline(paths, offset, joinType, miterLimit, end_type = etOpenButt)`.
fn raw_offset_polyline(
    paths: &[ClipperPath],
    offset: f32,
    join_type: JoinType,
    miter_limit: f64,
    end_type: EndType,
) -> ClipperPaths {
    debug_assert!(offset > 0.0);
    raw_offset(paths, offset, join_type, miter_limit, end_type)
}

/// `clipper_do<ClipperLib::Paths>(clipType, subject, clip, fillType)`.
fn clipper_do_paths(
    clip_type: ClipType,
    subject: &[ClipperPath],
    clip: &[ClipperPath],
    fill_type: PolyFillType,
) -> ClipperPaths {
    let mut clipper = clipper::Clipper::<IntPoint>::new();
    unwrap_clipper(clipper.add_paths(subject, PolyType::Subject, true));
    unwrap_clipper(clipper.add_paths(clip, PolyType::Clip, true));
    let mut retval = ClipperPaths::new();
    unwrap_clipper(clipper.execute(clip_type, &mut retval, fill_type, fill_type));
    retval
}

/// `clipper_do<ClipperLib::PolyTree>(clipType, subject, clip, fillType)`.
fn clipper_do_polytree_raw(
    clip_type: ClipType,
    subject: &[ClipperPath],
    clip: &[ClipperPath],
    fill_type: PolyFillType,
) -> PolyTree<IntPoint> {
    let mut clipper = clipper::Clipper::<IntPoint>::new();
    unwrap_clipper(clipper.add_paths(subject, PolyType::Subject, true));
    unwrap_clipper(clipper.add_paths(clip, PolyType::Clip, true));
    let mut retval = PolyTree::new();
    unwrap_clipper(clipper.execute_poly_tree(clip_type, &mut retval, fill_type, fill_type));
    retval
}

/// `clipper_union<ClipperLib::Paths>(subject, fillType = pftNonZero)`.
fn clipper_union_paths(subject: &[ClipperPath], fill_type: PolyFillType) -> ClipperPaths {
    let mut clipper = clipper::Clipper::<IntPoint>::new();
    unwrap_clipper(clipper.add_paths(subject, PolyType::Subject, true));
    let mut retval = ClipperPaths::new();
    unwrap_clipper(clipper.execute(ClipType::Union, &mut retval, fill_type, fill_type));
    retval
}

/// `clipper_union<ClipperLib::PolyTree>(subject, fillType = pftNonZero)`.
fn clipper_union_pt(subject: &[ClipperPath], fill_type: PolyFillType) -> PolyTree<IntPoint> {
    let mut clipper = clipper::Clipper::<IntPoint>::new();
    unwrap_clipper(clipper.add_paths(subject, PolyType::Subject, true));
    let mut retval = PolyTree::new();
    unwrap_clipper(clipper.execute_poly_tree(ClipType::Union, &mut retval, fill_type, fill_type));
    retval
}

/// `expand_paths<ClipperLib::Paths>`.
fn expand_paths_p(paths: &[ClipperPath], offset: f32, join_type: JoinType, miter_limit: f64) -> ClipperPaths {
    clipper_union_paths(
        &raw_offset(paths, offset, join_type, miter_limit, EndType::ClosedPolygon),
        PolyFillType::NonZero,
    )
}

/// The shared body of `shrink_paths<TResult>`: the negative offset plus the
/// enclosing rectangle trick that turns the reversed solution into a polygon set
/// whose outermost contour is the rectangle.
fn shrink_paths_setup(
    paths: &[ClipperPath],
    offset: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> Option<(clipper::Clipper<'static, IntPoint>, ClipperPaths)> {
    let raw = raw_offset(paths, -offset, join_type, miter_limit, EndType::ClosedPolygon);
    if raw.is_empty() {
        return None;
    }
    let mut clipper = clipper::Clipper::<IntPoint>::new();
    unwrap_clipper(clipper.add_paths(&raw, PolyType::Subject, true));
    let r = clipper.get_bounds();
    let frame: ClipperPath = vec![
        IntPoint::new(r.left - 10, r.bottom + 10),
        IntPoint::new(r.right + 10, r.bottom + 10),
        IntPoint::new(r.right + 10, r.top - 10),
        IntPoint::new(r.left - 10, r.top - 10),
    ];
    unwrap_clipper(clipper.add_path(&frame, PolyType::Subject, true));
    clipper.set_reverse_solution(true);
    Some((clipper, raw))
}

/// `shrink_paths<ClipperLib::Paths>`.
fn shrink_paths_p(paths: &[ClipperPath], offset: f32, join_type: JoinType, miter_limit: f64) -> ClipperPaths {
    let mut out = ClipperPaths::new();
    if let Some((mut clipper, _raw)) = shrink_paths_setup(paths, offset, join_type, miter_limit) {
        unwrap_clipper(clipper.execute(
            ClipType::Union,
            &mut out,
            PolyFillType::Negative,
            PolyFillType::Negative,
        ));
        // remove_outermost_polygon<ClipperLib::Paths>
        if !out.is_empty() {
            out.remove(0);
        }
    }
    out
}

/// `shrink_paths<ClipperLib::PolyTree>`.
fn shrink_paths_pt(
    paths: &[ClipperPath],
    offset: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> PolyTree<IntPoint> {
    let mut out = PolyTree::new();
    if let Some((mut clipper, _raw)) = shrink_paths_setup(paths, offset, join_type, miter_limit) {
        unwrap_clipper(clipper.execute_poly_tree(
            ClipType::Union,
            &mut out,
            PolyFillType::Negative,
            PolyFillType::Negative,
        ));
        // remove_outermost_polygon<ClipperLib::PolyTree>
        out.remove_outermost_polygon();
    }
    out
}

/// `offset_paths<ClipperLib::Paths>`.
fn offset_paths_p(paths: &[ClipperPath], offset: f32, join_type: JoinType, miter_limit: f64) -> ClipperPaths {
    if offset > 0.0 {
        expand_paths_p(paths, offset, join_type, miter_limit)
    } else {
        shrink_paths_p(paths, -offset, join_type, miter_limit)
    }
}

/// `offset_paths<ClipperLib::PolyTree>`.
fn offset_paths_pt(
    paths: &[ClipperPath],
    offset: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> PolyTree<IntPoint> {
    if offset > 0.0 {
        clipper_union_pt(
            &raw_offset(paths, offset, join_type, miter_limit, EndType::ClosedPolygon),
            PolyFillType::NonZero,
        )
    } else {
        shrink_paths_pt(paths, -offset, join_type, miter_limit)
    }
}

/// `offset_expolygon_inner(expoly, delta, joinType, miterLimit, out)`: returns the
/// number of expolygons collected (0 or 1).
fn offset_expolygon_inner(
    expoly: &ExPolygon,
    delta: f32,
    join_type: JoinType,
    miter_limit: f64,
    out: &mut ClipperPaths,
) -> usize {
    // 1) Offset the outer contour.
    let mut contours = ClipperPaths::new();
    {
        let mut co: ClipperOffset<IntPoint> = ClipperOffset::new();
        if join_type == JoinType::Round {
            co.arc_tolerance = miter_limit;
        } else {
            co.miter_limit = miter_limit;
        }
        co.shortest_edge_length = (delta as f64 * CLIPPER_OFFSET_SHORTEST_EDGE_FACTOR).abs();
        co.add_path(
            &slic3r_points_to_clipper_path(&expoly.contour.points),
            join_type,
            EndType::ClosedPolygon,
        );
        unwrap_clipper(co.execute(&mut contours, delta as f64));
    }
    if contours.is_empty() {
        // No need to try to offset the holes.
        return 0;
    }

    if expoly.holes.is_empty() {
        // No need to subtract holes from the offsetted expolygon, we are done.
        out.append(&mut contours);
    } else {
        // 2) Offset the holes one by one, collect the offsetted holes.
        let mut holes = ClipperPaths::new();
        for hole in &expoly.holes {
            let mut co: ClipperOffset<IntPoint> = ClipperOffset::new();
            if join_type == JoinType::Round {
                co.arc_tolerance = miter_limit;
            } else {
                co.miter_limit = miter_limit;
            }
            co.shortest_edge_length = (delta as f64 * CLIPPER_OFFSET_SHORTEST_EDGE_FACTOR).abs();
            co.add_path(
                &slic3r_points_to_clipper_path(&hole.points),
                join_type,
                EndType::ClosedPolygon,
            );
            let mut out2 = ClipperPaths::new();
            // Execute reorients the contours so that the outer most contour has a
            // positive area. Thus the output contours will be CCW oriented even
            // though the input paths are CW oriented. Offset is applied after
            // contour reorientation, thus the signum of the offset is reversed.
            unwrap_clipper(co.execute(&mut out2, -(delta as f64)));
            holes.append(&mut out2);
        }

        // 3) Subtract holes from the contours.
        if holes.is_empty() {
            // No hole remaining after an offset. Just copy the outer contour.
            out.append(&mut contours);
        } else if delta < 0.0 {
            // Negative offset. There is a chance that the offsetted hole
            // intersects the outer contour. Subtract the offsetted holes from the
            // offsetted contours.
            let mut output = clipper_do_paths(ClipType::Difference, &contours, &holes, PolyFillType::NonZero);
            if !output.is_empty() {
                out.append(&mut output);
            } else {
                // The offsetted holes have eaten up the offsetted outer contour.
                return 0;
            }
        } else {
            // Positive offset. As long as the Clipper offset does what one expects
            // it to do, the offsetted hole will have a smaller area than the
            // original hole or even disappear, therefore there will be no new
            // intersections. Just collect the reversed holes.
            out.reserve(contours.len() + holes.len());
            out.append(&mut contours);
            // Reverse the holes in place.
            for h in &mut holes {
                h.reverse();
            }
            out.append(&mut holes);
        }
    }

    1
}

/// `expolygon_offset(expolygon, delta, joinType, miterLimit)`.
pub fn expolygon_offset(
    expolygon: &ExPolygon,
    delta: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> ClipperPaths {
    let mut out = ClipperPaths::new();
    offset_expolygon_inner(expolygon, delta, join_type, miter_limit, &mut out);
    out
}

/// `expolygons_offset_raw(expolygons, delta, joinType, miterLimit)`.
fn expolygons_offset_raw<S: ExPolygonSource + ?Sized>(
    expolygons: &S,
    delta: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> (ClipperPaths, usize) {
    let mut output = ClipperPaths::with_capacity(expolygons.expolygons_len());
    let mut expolygons_collected = 0usize;
    expolygons.visit_expolygons(&mut |expoly: &ExPolygon| {
        expolygons_collected += offset_expolygon_inner(expoly, delta, join_type, miter_limit, &mut output);
    });
    (output, expolygons_collected)
}

/// `expolygons_offset(expolygons, delta, joinType, miterLimit)`.
fn expolygons_offset<S: ExPolygonSource + ?Sized>(
    expolygons: &S,
    delta: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> ClipperPaths {
    let (output, expolygons_collected) = expolygons_offset_raw(expolygons, delta, join_type, miter_limit);
    if expolygons_collected > 1 && delta > 0.0 {
        // There is a chance that the outwards offsetted expolygons may intersect.
        // Perform a union.
        clipper_union_paths(&output, PolyFillType::NonZero)
    } else {
        // Negative offset. The shrunk expolygons shall not mutually intersect.
        // Just copy the output.
        output
    }
}

/// `expolygons_offset_pt(expolygons, delta, joinType, miterLimit)`.
fn expolygons_offset_pt<S: ExPolygonSource + ?Sized>(
    expolygons: &S,
    delta: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> PolyTree<IntPoint> {
    let (output, _expolygons_collected) = expolygons_offset_raw(expolygons, delta, join_type, miter_limit);
    clipper_union_pt(&output, PolyFillType::NonZero)
}

// ---------------------------------------------------------------------------
// Public offset API
// ---------------------------------------------------------------------------

/// Sources the `offset` / `offset_ex` overload family accepts. Each
/// implementation reproduces the algorithm of the matching upstream overload,
/// which differs per input type: a lone `Polygon` is offset raw (no union), a
/// `Polygons` set is offset and united, and an expolygon-shaped source is offset
/// contour-by-contour with its holes subtracted.
pub trait OffsetSource {
    /// `offset(src, delta, joinType, miterLimit)`.
    fn offset_jt(&self, delta: f32, join_type: JoinType, miter_limit: f64) -> Polygons;
    /// `offset_ex(src, delta, joinType, miterLimit)`.
    fn offset_ex_jt(&self, delta: f32, join_type: JoinType, miter_limit: f64) -> ExPolygons;
}

impl OffsetSource for Polygon {
    fn offset_jt(&self, delta: f32, join_type: JoinType, miter_limit: f64) -> Polygons {
        clipper_paths_to_slic3r_polygons(&raw_offset(
            &slic3r_multi_points_to_clipper_paths(self),
            delta,
            join_type,
            miter_limit,
            EndType::ClosedPolygon,
        ))
    }
    /// The BBS inline overload: wrap the polygon into a `Polygons` and offset that.
    fn offset_ex_jt(&self, delta: f32, join_type: JoinType, miter_limit: f64) -> ExPolygons {
        let temp = vec![self.clone()];
        <[Polygon] as OffsetSource>::offset_ex_jt(&temp, delta, join_type, miter_limit)
    }
}

impl OffsetSource for [Polygon] {
    fn offset_jt(&self, delta: f32, join_type: JoinType, miter_limit: f64) -> Polygons {
        clipper_paths_to_slic3r_polygons(&offset_paths_p(
            &slic3r_multi_points_to_clipper_paths(self),
            delta,
            join_type,
            miter_limit,
        ))
    }
    fn offset_ex_jt(&self, delta: f32, join_type: JoinType, miter_limit: f64) -> ExPolygons {
        poly_tree_to_expolygons(offset_paths_pt(
            &slic3r_multi_points_to_clipper_paths(self),
            delta,
            join_type,
            miter_limit,
        ))
    }
}

impl OffsetSource for ExPolygon {
    fn offset_jt(&self, delta: f32, join_type: JoinType, miter_limit: f64) -> Polygons {
        clipper_paths_to_slic3r_polygons(&expolygon_offset(self, delta, join_type, miter_limit))
    }
    fn offset_ex_jt(&self, delta: f32, join_type: JoinType, miter_limit: f64) -> ExPolygons {
        // Upstream FIXME: one may spare one Clipper Union call.
        clipper_paths_to_slic3r_expolygons(&expolygon_offset(self, delta, join_type, miter_limit), false)
    }
}

macro_rules! offset_source_expolygon_like {
    ($($t:ty),* $(,)?) => {$(
        impl OffsetSource for [$t] {
            fn offset_jt(&self, delta: f32, join_type: JoinType, miter_limit: f64) -> Polygons {
                clipper_paths_to_slic3r_polygons(&expolygons_offset(self, delta, join_type, miter_limit))
            }
            fn offset_ex_jt(&self, delta: f32, join_type: JoinType, miter_limit: f64) -> ExPolygons {
                poly_tree_to_expolygons(expolygons_offset_pt(self, delta, join_type, miter_limit))
            }
        }
    )*};
}
offset_source_expolygon_like!(ExPolygon, Surface, &Surface);

impl<T: ?Sized + OffsetSource> OffsetSource for &T {
    fn offset_jt(&self, delta: f32, join_type: JoinType, miter_limit: f64) -> Polygons {
        (**self).offset_jt(delta, join_type, miter_limit)
    }
    fn offset_ex_jt(&self, delta: f32, join_type: JoinType, miter_limit: f64) -> ExPolygons {
        (**self).offset_ex_jt(delta, join_type, miter_limit)
    }
}

macro_rules! offset_source_for_vec {
    ($($t:ty),* $(,)?) => {$(
        impl OffsetSource for Vec<$t> {
            fn offset_jt(&self, delta: f32, join_type: JoinType, miter_limit: f64) -> Polygons {
                <[$t] as OffsetSource>::offset_jt(self, delta, join_type, miter_limit)
            }
            fn offset_ex_jt(&self, delta: f32, join_type: JoinType, miter_limit: f64) -> ExPolygons {
                <[$t] as OffsetSource>::offset_ex_jt(self, delta, join_type, miter_limit)
            }
        }
    )*};
}
offset_source_for_vec!(Polygon, ExPolygon, Surface, &Surface);

/// `offset(src, delta, joinType = DefaultJoinType, miterLimit = DefaultMiterLimit)`.
///
/// Wherever applicable prefer [`expand`] / [`shrink`], they convey their purpose
/// better. Input polygons for a negative offset shall be "normalized": there must
/// be no overlap / intersection between the input polygons.
#[inline]
pub fn offset<S: OffsetSource + ?Sized>(src: &S, delta: f32) -> Polygons {
    src.offset_jt(delta, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT)
}

/// `offset` with an explicit join type and miter limit.
#[inline]
pub fn offset_jt<S: OffsetSource + ?Sized>(
    src: &S,
    delta: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> Polygons {
    src.offset_jt(delta, join_type, miter_limit)
}

/// `offset_ex(src, delta, joinType = DefaultJoinType, miterLimit = DefaultMiterLimit)`.
#[inline]
pub fn offset_ex<S: OffsetSource + ?Sized>(src: &S, delta: f32) -> ExPolygons {
    src.offset_ex_jt(delta, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT)
}

/// `offset_ex` with an explicit join type and miter limit.
#[inline]
pub fn offset_ex_jt<S: OffsetSource + ?Sized>(
    src: &S,
    delta: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> ExPolygons {
    src.offset_ex_jt(delta, join_type, miter_limit)
}

/// `offset(const Polyline&, delta, joinType = DefaultLineJoinType, miterLimit = DefaultLineMiterLimit, end_type = DefaultEndType)`.
pub fn offset_polyline(
    polyline: &Polyline,
    delta: f32,
    join_type: JoinType,
    miter_limit: f64,
    end_type: EndType,
) -> Polygons {
    debug_assert!(delta > 0.0);
    clipper_paths_to_slic3r_polygons(&clipper_union_paths(
        &raw_offset_polyline(
            &slic3r_multi_points_to_clipper_paths(polyline),
            delta,
            join_type,
            miter_limit,
            end_type,
        ),
        PolyFillType::NonZero,
    ))
}

/// `offset(const Polylines&, ...)`.
pub fn offset_polylines(
    polylines: &[Polyline],
    delta: f32,
    join_type: JoinType,
    miter_limit: f64,
    end_type: EndType,
) -> Polygons {
    debug_assert!(delta > 0.0);
    clipper_paths_to_slic3r_polygons(&clipper_union_paths(
        &raw_offset_polyline(
            &slic3r_multi_points_to_clipper_paths(polylines),
            delta,
            join_type,
            miter_limit,
            end_type,
        ),
        PolyFillType::NonZero,
    ))
}

/// `contour_to_polygons(const Polygon&, line_width, join_type, miter_limit)`:
/// convert a stroke to a path by offsetting the contour by half the line width
/// with `etClosedLine` ends.
pub fn contour_to_polygons(
    polygon: &Polygon,
    line_width: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> Polygons {
    debug_assert!(line_width > 1.0);
    clipper_paths_to_slic3r_polygons(&clipper_union_paths(
        &raw_offset(
            &slic3r_multi_points_to_clipper_paths(polygon),
            line_width / 2.0,
            join_type,
            miter_limit,
            EndType::ClosedLine,
        ),
        PolyFillType::NonZero,
    ))
}

/// `contour_to_polygons(const Polygons&, line_width, join_type, miter_limit)`.
pub fn contour_to_polygons_multi(
    polygons: &[Polygon],
    line_width: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> Polygons {
    debug_assert!(line_width > 1.0);
    clipper_paths_to_slic3r_polygons(&clipper_union_paths(
        &raw_offset(
            &slic3r_multi_points_to_clipper_paths(polygons),
            line_width / 2.0,
            join_type,
            miter_limit,
            EndType::ClosedLine,
        ),
        PolyFillType::NonZero,
    ))
}

/// `union_safety_offset(src)`: `offset(src, ClipperSafetyOffset)`.
#[inline]
pub fn union_safety_offset<S: OffsetSource + ?Sized>(src: &S) -> Polygons {
    offset(src, CLIPPER_SAFETY_OFFSET)
}

/// `union_safety_offset_ex(src)`: `offset_ex(src, ClipperSafetyOffset)`.
#[inline]
pub fn union_safety_offset_ex<S: OffsetSource + ?Sized>(src: &S) -> ExPolygons {
    offset_ex(src, CLIPPER_SAFETY_OFFSET)
}

/// `expand(src, delta, ...)`: an alias for a positive `offset`.
#[inline]
pub fn expand<S: OffsetSource + ?Sized>(src: &S, delta: f32) -> Polygons {
    debug_assert!(delta > 0.0);
    offset(src, delta)
}

/// `expand` with an explicit join type and miter limit.
#[inline]
pub fn expand_jt<S: OffsetSource + ?Sized>(
    src: &S,
    delta: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> Polygons {
    debug_assert!(delta > 0.0);
    offset_jt(src, delta, join_type, miter_limit)
}

/// `expand_ex(src, delta, ...)`.
#[inline]
pub fn expand_ex<S: OffsetSource + ?Sized>(src: &S, delta: f32) -> ExPolygons {
    debug_assert!(delta > 0.0);
    offset_ex(src, delta)
}

/// `expand_ex` with an explicit join type and miter limit.
#[inline]
pub fn expand_ex_jt<S: OffsetSource + ?Sized>(
    src: &S,
    delta: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> ExPolygons {
    debug_assert!(delta > 0.0);
    offset_ex_jt(src, delta, join_type, miter_limit)
}

/// `shrink(src, delta, ...)`: an alias for a negative `offset`. The input
/// polygons shall be "normalized": there must be no overlap / intersection
/// between them.
#[inline]
pub fn shrink<S: OffsetSource + ?Sized>(src: &S, delta: f32) -> Polygons {
    debug_assert!(delta > 0.0);
    offset(src, -delta)
}

/// `shrink` with an explicit join type and miter limit.
#[inline]
pub fn shrink_jt<S: OffsetSource + ?Sized>(
    src: &S,
    delta: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> Polygons {
    debug_assert!(delta > 0.0);
    offset_jt(src, -delta, join_type, miter_limit)
}

/// `shrink_ex(src, delta, ...)`.
#[inline]
pub fn shrink_ex<S: OffsetSource + ?Sized>(src: &S, delta: f32) -> ExPolygons {
    debug_assert!(delta > 0.0);
    offset_ex(src, -delta)
}

/// `shrink_ex` with an explicit join type and miter limit.
#[inline]
pub fn shrink_ex_jt<S: OffsetSource + ?Sized>(
    src: &S,
    delta: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> ExPolygons {
    debug_assert!(delta > 0.0);
    offset_ex_jt(src, -delta, join_type, miter_limit)
}

/// `offset2(const ExPolygons&, delta1, delta2, joinType, miterLimit)`.
pub fn offset2<S: ExPolygonSource + ?Sized>(
    expolygons: &S,
    delta1: f32,
    delta2: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> Polygons {
    clipper_paths_to_slic3r_polygons(&offset_paths_p(
        &expolygons_offset(expolygons, delta1, join_type, miter_limit),
        delta2,
        join_type,
        miter_limit,
    ))
}

/// `offset2_ex(const ExPolygons&, delta1, delta2, joinType, miterLimit)` and the
/// `Surfaces` overload (upstream FIXME: it may be more efficient to offset
/// `to_expolygons(surfaces)` instead of `to_polygons(surfaces)`).
pub fn offset2_ex<S: ExPolygonSource + ?Sized>(
    expolygons: &S,
    delta1: f32,
    delta2: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> ExPolygons {
    poly_tree_to_expolygons(offset_paths_pt(
        &expolygons_offset(expolygons, delta1, join_type, miter_limit),
        delta2,
        join_type,
        miter_limit,
    ))
}

/// `closing(const Polygons&, delta1, delta2, joinType, miterLimit)`: offset
/// outside, then inside, producing a morphological closing. All deltas should be
/// positive.
pub fn closing(
    polygons: &[Polygon],
    delta1: f32,
    delta2: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> Polygons {
    debug_assert!(delta1 > 0.0);
    debug_assert!(delta2 > 0.0);
    clipper_paths_to_slic3r_polygons(&shrink_paths_p(
        &expand_paths_p(
            &slic3r_multi_points_to_clipper_paths(polygons),
            delta1,
            join_type,
            miter_limit,
        ),
        delta2,
        join_type,
        miter_limit,
    ))
}

/// `closing_ex(const Polygons&, delta1, delta2, joinType, miterLimit)`.
pub fn closing_ex(
    polygons: &[Polygon],
    delta1: f32,
    delta2: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> ExPolygons {
    debug_assert!(delta1 > 0.0);
    debug_assert!(delta2 > 0.0);
    poly_tree_to_expolygons(shrink_paths_pt(
        &expand_paths_p(
            &slic3r_multi_points_to_clipper_paths(polygons),
            delta1,
            join_type,
            miter_limit,
        ),
        delta2,
        join_type,
        miter_limit,
    ))
}

/// `closing_ex(const Surfaces&, delta1, delta2, joinType, miterLimit)`.
pub fn closing_ex_surfaces(
    surfaces: &[Surface],
    delta1: f32,
    delta2: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> ExPolygons {
    debug_assert!(delta1 > 0.0);
    debug_assert!(delta2 > 0.0);
    poly_tree_to_expolygons(shrink_paths_pt(
        &expand_paths_p(
            &slic3r_multi_points_to_clipper_paths(surfaces),
            delta1,
            join_type,
            miter_limit,
        ),
        delta2,
        join_type,
        miter_limit,
    ))
}

/// `closing_ex(const ExPolygons&, delta, ...)` / `closing_ex(const Surfaces&, delta, ...)`:
/// the single-delta inline overloads, which route through `offset2_ex`.
#[inline]
pub fn closing_ex_expolygon_source<S: ExPolygonSource + ?Sized>(
    src: &S,
    delta: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> ExPolygons {
    debug_assert!(delta > 0.0);
    offset2_ex(src, delta, -delta, join_type, miter_limit)
}

/// `opening(const Polygons&, delta1, delta2, joinType, miterLimit)`: offset
/// inside, then outside, producing a morphological opening. All deltas should be
/// positive. The input polygons shall be "normalized".
pub fn opening<S: AsPaths + ?Sized>(
    src: &S,
    delta1: f32,
    delta2: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> Polygons {
    debug_assert!(delta1 > 0.0);
    debug_assert!(delta2 > 0.0);
    clipper_paths_to_slic3r_polygons(&expand_paths_p(
        &shrink_paths_p(
            &slic3r_multi_points_to_clipper_paths(src),
            delta1,
            join_type,
            miter_limit,
        ),
        delta2,
        join_type,
        miter_limit,
    ))
}

/// `opening_ex(const ExPolygons&, delta, ...)` / `opening_ex(const Surfaces&, delta, ...)`.
#[inline]
pub fn opening_ex<S: ExPolygonSource + ?Sized>(
    src: &S,
    delta: f32,
    join_type: JoinType,
    miter_limit: f64,
) -> ExPolygons {
    debug_assert!(delta > 0.0);
    offset2_ex(src, -delta, delta, join_type, miter_limit)
}

// ---------------------------------------------------------------------------
// Boolean operations
// ---------------------------------------------------------------------------

/// `_clipper(clipType, subject, clip, do_safety_offset)`.
fn clipper_op<S: AsPaths + ?Sized, C: AsPaths + ?Sized>(
    clip_type: ClipType,
    subject: &S,
    clip: &C,
    do_safety_offset: ApplySafetyOffset,
) -> Polygons {
    let subject = slic3r_multi_points_to_clipper_paths(subject);
    let clip = slic3r_multi_points_to_clipper_paths(clip);
    // Safety offset only allowed on intersection and difference.
    debug_assert!(do_safety_offset == ApplySafetyOffset::No || clip_type != ClipType::Union);
    let clip = if do_safety_offset == ApplySafetyOffset::Yes {
        safety_offset(&clip)
    } else {
        clip
    };
    clipper_paths_to_slic3r_polygons(&clipper_do_paths(
        clip_type,
        &subject,
        &clip,
        PolyFillType::NonZero,
    ))
}

/// `clipper_do_polytree(clipType, subject, clip, fillType, do_safety_offset)`.
///
/// Fix of upstream issue #117 ("A large fractal pyramid takes ages to slice"):
/// the Clipper library has difficulties processing overlapping polygons, namely
/// `ClipperLib::JoinCommonEdges()` has potentially a terrible time complexity if
/// the output of the operation is of the `PolyTree` type. The workaround is to
/// (1) perform the Clipper operation with the output to `Paths`, which handles
/// overlaps in a reasonable time, then (2) run a Clipper union once again to
/// extract the `PolyTree` from the result of (1).
fn clipper_do_polytree(
    clip_type: ClipType,
    subject: &[ClipperPath],
    clip: &[ClipperPath],
    fill_type: PolyFillType,
) -> PolyTree<IntPoint> {
    let output = clipper_do_paths(clip_type, subject, clip, fill_type);
    if !output.is_empty() {
        clipper_union_pt(&output, fill_type)
    } else {
        PolyTree::new()
    }
}

/// `_clipper_ex(clipType, subject, clip, do_safety_offset, fill_type = pftNonZero)`.
fn clipper_op_ex<S: AsPaths + ?Sized, C: AsPaths + ?Sized>(
    clip_type: ClipType,
    subject: &S,
    clip: &C,
    do_safety_offset: ApplySafetyOffset,
    fill_type: PolyFillType,
) -> ExPolygons {
    let subject = slic3r_multi_points_to_clipper_paths(subject);
    let clip = slic3r_multi_points_to_clipper_paths(clip);
    debug_assert!(do_safety_offset == ApplySafetyOffset::No || clip_type != ClipType::Union);
    let clip = if do_safety_offset == ApplySafetyOffset::Yes {
        safety_offset(&clip)
    } else {
        clip
    };
    poly_tree_to_expolygons(clipper_do_polytree(clip_type, &subject, &clip, fill_type))
}

/// `_clipper_ex(ClipperLib::ClipType, const Polygons&, const Polygons&, bool safety_offset_)` (BBS).
pub fn clipper_ex(
    clip_type: ClipType,
    subject: &[Polygon],
    clip: &[Polygon],
    safety_offset_: bool,
) -> ExPolygons {
    clipper_op_ex(
        clip_type,
        subject,
        clip,
        if safety_offset_ {
            ApplySafetyOffset::Yes
        } else {
            ApplySafetyOffset::No
        },
        PolyFillType::NonZero,
    )
}

/// `diff(subject, clip, do_safety_offset = ApplySafetyOffset::No)`. The safety
/// offset is applied to the clipping polygons only.
#[inline]
pub fn diff<S: AsPaths + ?Sized, C: AsPaths + ?Sized>(
    subject: &S,
    clip: &C,
    do_safety_offset: ApplySafetyOffset,
) -> Polygons {
    clipper_op(ClipType::Difference, subject, clip, do_safety_offset)
}

/// `diff_ex(subject, clip, do_safety_offset = ApplySafetyOffset::No)`.
#[inline]
pub fn diff_ex<S: AsPaths + ?Sized, C: AsPaths + ?Sized>(
    subject: &S,
    clip: &C,
    do_safety_offset: ApplySafetyOffset,
) -> ExPolygons {
    clipper_op_ex(
        ClipType::Difference,
        subject,
        clip,
        do_safety_offset,
        PolyFillType::NonZero,
    )
}

/// `diff_clipped(const Polygons&, const Polygons&, do_safety_offset)`: an
/// optimised `diff` clipping the "clipping" polygons with
/// `clip_clipper_polygons_with_subject_bbox()`. To be used with complex clipping
/// polygons, where the majority of them lie outside of the source polygon.
pub fn diff_clipped(src: &[Polygon], clipping: &[Polygon], do_safety_offset: ApplySafetyOffset) -> Polygons {
    let bbox = crate::polygon::get_extents_polygons(src).inflated(scaled_epsilon());
    diff(
        src,
        &clip_clipper_polygons_with_subject_bbox(clipping, &bbox),
        do_safety_offset,
    )
}

/// `diff_clipped(const ExPolygons&, const Polygons&, do_safety_offset)`.
pub fn diff_clipped_ex(
    src: &[ExPolygon],
    clipping: &[Polygon],
    do_safety_offset: ApplySafetyOffset,
) -> ExPolygons {
    let bbox = expolygon::get_extents_expolygons(src).inflated(scaled_epsilon());
    diff_ex(
        src,
        &clip_clipper_polygons_with_subject_bbox(clipping, &bbox),
        do_safety_offset,
    )
}

/// `diff_clipped(const ExPolygons&, const ExPolygons&, do_safety_offset)`.
pub fn diff_clipped_ex_ex(
    src: &[ExPolygon],
    clipping: &[ExPolygon],
    do_safety_offset: ApplySafetyOffset,
) -> ExPolygons {
    let bbox = expolygon::get_extents_expolygons(src).inflated(scaled_epsilon());
    diff_ex(
        src,
        &clip_clipper_polygons_with_subject_bbox_expolygons(clipping, &bbox, false),
        do_safety_offset,
    )
}

/// `intersection(subject, clip, do_safety_offset = ApplySafetyOffset::No)`.
#[inline]
pub fn intersection<S: AsPaths + ?Sized, C: AsPaths + ?Sized>(
    subject: &S,
    clip: &C,
    do_safety_offset: ApplySafetyOffset,
) -> Polygons {
    clipper_op(ClipType::Intersection, subject, clip, do_safety_offset)
}

/// `intersection_ex(subject, clip, do_safety_offset = ApplySafetyOffset::No)`.
#[inline]
pub fn intersection_ex<S: AsPaths + ?Sized, C: AsPaths + ?Sized>(
    subject: &S,
    clip: &C,
    do_safety_offset: ApplySafetyOffset,
) -> ExPolygons {
    clipper_op_ex(
        ClipType::Intersection,
        subject,
        clip,
        do_safety_offset,
        PolyFillType::NonZero,
    )
}

/// `intersection_clipped(const Polygons&, const Polygons&, do_safety_offset)`.
pub fn intersection_clipped(
    subject: &[Polygon],
    clip: &[Polygon],
    do_safety_offset: ApplySafetyOffset,
) -> Polygons {
    let bbox = crate::polygon::get_extents_polygons(subject).inflated(scaled_epsilon());
    intersection(
        subject,
        &clip_clipper_polygons_with_subject_bbox(clip, &bbox),
        do_safety_offset,
    )
}

/// `xor_ex(subject, clip, do_safety_offset = ApplySafetyOffset::No)`.
#[inline]
pub fn xor_ex<S: AsPaths + ?Sized, C: AsPaths + ?Sized>(
    subject: &S,
    clip: &C,
    do_safety_offset: ApplySafetyOffset,
) -> ExPolygons {
    clipper_op_ex(
        ClipType::Xor,
        subject,
        clip,
        do_safety_offset,
        PolyFillType::NonZero,
    )
}

/// `union_(subject)`.
#[inline]
pub fn union_<S: AsPaths + ?Sized>(subject: &S) -> Polygons {
    clipper_op(ClipType::Union, subject, &EmptyPaths, ApplySafetyOffset::No)
}

/// `union_(const Polygons&, const ClipperLib::PolyFillType)`.
pub fn union_fill_type<S: AsPaths + ?Sized>(subject: &S, fill_type: PolyFillType) -> Polygons {
    clipper_paths_to_slic3r_polygons(&clipper_do_paths(
        ClipType::Union,
        &slic3r_multi_points_to_clipper_paths(subject),
        &[],
        fill_type,
    ))
}

/// `union_(const Polygons&, const Polygons&)` (BBS): concatenate, then unite.
pub fn union_two(subject: &[Polygon], subject2: &[Polygon]) -> Polygons {
    let mut polys = subject.to_vec();
    polys.extend_from_slice(subject2);
    union_(&polys)
}

/// `union_ex(subject)` with the non-zero rule.
#[inline]
pub fn union_ex<S: AsPaths + ?Sized>(subject: &S) -> ExPolygons {
    clipper_op_ex(
        ClipType::Union,
        subject,
        &EmptyPaths,
        ApplySafetyOffset::No,
        PolyFillType::NonZero,
    )
}

/// `union_ex(const Polygons&, ClipperLib::PolyFillType fill_type = pftNonZero)`:
/// may be used to "heal" unusual models (3DLabPrints etc.) by providing a
/// different fill rule.
#[inline]
pub fn union_ex_fill_type<S: AsPaths + ?Sized>(subject: &S, fill_type: PolyFillType) -> ExPolygons {
    clipper_op_ex(
        ClipType::Union,
        subject,
        &EmptyPaths,
        ApplySafetyOffset::No,
        fill_type,
    )
}

/// `union_ex(const ExPolygons&, const Polygons&)`.
#[inline]
pub fn union_ex_two<S: AsPaths + ?Sized, C: AsPaths + ?Sized>(subject: &S, subject2: &C) -> ExPolygons {
    clipper_op_ex(
        ClipType::Union,
        subject,
        subject2,
        ApplySafetyOffset::No,
        PolyFillType::NonZero,
    )
}

/// `union_pt(subject)`: convert polygons / expolygons into a `ClipperLib::PolyTree`
/// using `pftEvenOdd`, thus a union will NOT be performed. If the contours are not
/// intersecting, their orientation shall not be modified by `union_pt()`.
pub fn union_pt<S: AsPaths + ?Sized>(subject: &S) -> PolyTree<IntPoint> {
    clipper_do_polytree_raw(
        ClipType::Union,
        &slic3r_multi_points_to_clipper_paths(subject),
        &[],
        PolyFillType::EvenOdd,
    )
}

/// The first point of a node's contour, as `traverse_pt_outside_in` and
/// `order_nodes` read it (`node->Contour.front()`). Upstream dereferences an
/// empty contour; Clipper never emits one, and this port reads (0, 0).
fn contour_front(node: &PolyNode<IntPoint>) -> Point {
    node.contour
        .first()
        .map(|p| Point::new(p.x, p.y))
        .unwrap_or(Point::new(0, 0))
}

/// `order_nodes(const ClipperLib::PolyNodes&)` (ClipperUtils.cpp:952-966): "simple
/// spatial ordering of Polynodes", chaining the nodes by the first point of their
/// contours with `chain_clipper_polynodes`.
///
/// Its one upstream caller, `_foreach_node<e_ordering::ON>`, computes the order
/// and then iterates the unordered nodes, so on the FDM path the result is never
/// used; see [`traverse_pt_noholes`].
pub fn order_nodes(nodes: &[PolyNode<IntPoint>]) -> Vec<&PolyNode<IntPoint>> {
    let ordering_points: Points = nodes.iter().map(contour_front).collect();
    chain_clipper_polynodes(&ordering_points)
        .into_iter()
        .map(|i| &nodes[i])
        .collect()
}

/// `traverse_pt_outside_in(ClipperLib::PolyNodes&&, Polygons*)`
/// (ClipperUtils.cpp:979-997): siblings in `chain_clipper_polynodes` order by
/// their contours' first points, each node followed by its children, holes
/// reversed to counter-clockwise.
fn traverse_pt_outside_in(nodes: &[PolyNode<IntPoint>], retval: &mut Polygons) {
    // Collect the ordering points.
    let ordering_points: Points = nodes.iter().map(contour_front).collect();
    // Perform the ordering, push the results recursively.
    // Upstream FIXME: pass the last point to `chain_clipper_polynodes`?
    for idx in chain_clipper_polynodes(&ordering_points) {
        let node = &nodes[idx];
        let mut poly = clipper_path_to_slic3r_polygon(&node.contour);
        if node.is_hole() {
            // Orient a hole, which is clockwise oriented, to CCW.
            poly.reverse();
        }
        retval.push(poly);
        // Traverse the next depth.
        traverse_pt_outside_in(&node.childs, retval);
    }
}

/// `union_pt_chained_outside_in(const Polygons&)` (ClipperUtils.cpp:999-1004):
/// an even-odd `union_pt` of the loops, walked outside-in. Upstream's FDM callers
/// are `Brim.cpp` (brim loops) and `FillConcentric.cpp` (concentric infill loops).
pub fn union_pt_chained_outside_in(subject: &[Polygon]) -> Polygons {
    let mut retval = Polygons::new();
    let tree = union_pt(subject);
    traverse_pt_outside_in(&tree.into_root().childs, &mut retval);
    retval
}

/// `traverse_pt(const ClipperLib::PolyNode*, Polygons*)`: collect the polygons of
/// the tree into a list of `Polygons`, holes keeping their clockwise orientation.
pub fn traverse_pt_polygons(tree: &PolyNode<IntPoint>, out: &mut Polygons) {
    out.push(clipper_path_to_slic3r_polygon(&tree.contour));
    for child in &tree.childs {
        traverse_pt_polygons(child, out);
    }
}

/// `traverse_pt(const ClipperLib::PolyNode*, ExPolygons*)`: collect the polygons
/// of the tree into a list of `ExPolygons`. Hole levels are skipped and handled
/// together with the contour levels.
pub fn traverse_pt_expolygons(tree: &PolyNode<IntPoint>, out: &mut ExPolygons) {
    if tree.is_hole() {
        for child in &tree.childs {
            traverse_pt_expolygons(child, out);
        }
        return;
    }

    let mut level = ExPolygon {
        contour: clipper_path_to_slic3r_polygon(&tree.contour),
        holes: Polygons::new(),
    };
    for node in &tree.childs {
        // Holes are collected here.
        level.holes.push(clipper_path_to_slic3r_polygon(&node.contour));
        // By doing a recursion, a new level expoly is created with the contour
        // and holes of the lower level. Doing this for all the children.
        for grandchild in &node.childs {
            traverse_pt_expolygons(grandchild, out);
        }
    }
    out.push(level);
}

/// `traverse_pt_noholes(const ClipperLib::PolyNodes&, Polygons*)`.
///
/// Upstream quirk, preserved: this is called through
/// `foreach_node<e_ordering::ON>`, whose specialisation computes
/// `order_nodes(nodes)` and then iterates the *unordered* `nodes` anyway, so the
/// ordering has no effect. The ported version simply iterates the nodes in order.
pub fn traverse_pt_noholes(nodes: &[PolyNode<IntPoint>], out: &mut Polygons) {
    for node in nodes {
        traverse_pt_noholes(&node.childs, out);
        let mut poly = clipper_path_to_slic3r_polygon(&node.contour);
        if node.is_hole() {
            poly.reverse(); // ccw
        }
        out.push(poly);
    }
}

/// `_clipper_pl_open(clipType, subject, clip)`: the subject paths are added as
/// *open* paths.
fn clipper_pl_open(clip_type: ClipType, subject: &[ClipperPath], clip: &[ClipperPath]) -> Polylines {
    let mut clipper = clipper::Clipper::<IntPoint>::new();
    unwrap_clipper(clipper.add_paths(subject, PolyType::Subject, false));
    unwrap_clipper(clipper.add_paths(clip, PolyType::Clip, true));
    let mut retval = PolyTree::new();
    unwrap_clipper(clipper.execute_poly_tree(
        clip_type,
        &mut retval,
        PolyFillType::NonZero,
        PolyFillType::NonZero,
    ));
    poly_tree_to_polylines(retval)
}

/// `_clipper_pl_recombine(Polylines&)`.
///
/// If the `split_at_first_point()` call happens to split the polygon inside the
/// clipping area we get two consecutive polylines instead of a single one, so we
/// go through them in order to recombine continuous polylines. Clipper does not
/// preserve the orientation of polylines, hence the head-to-head and
/// tail-to-tail cases.
fn clipper_pl_recombine(polylines: &mut Polylines) {
    let mut i = 0usize;
    while i < polylines.len() {
        let mut j = i + 1;
        while j < polylines.len() {
            let i_first = polylines[i].points[0];
            let i_last = *polylines[i].points.last().unwrap();
            let j_first = polylines[j].points[0];
            let j_last = *polylines[j].points.last().unwrap();
            if i_last == j_first {
                // If last point of i coincides with first point of j, append the
                // points of j to i and delete j.
                let tail: Points = polylines[j].points[1..].to_vec();
                polylines[i].points.extend(tail);
                polylines.remove(j);
            } else if i_first == j_last {
                // If first point of i coincides with last point of j, prepend the
                // points of j to i and delete j.
                let head: Points = polylines[j].points[..polylines[j].points.len() - 1].to_vec();
                polylines[i].points.splice(0..0, head);
                polylines.remove(j);
            } else if i_first == j_first {
                polylines[j].reverse();
                let head: Points = polylines[j].points[..polylines[j].points.len() - 1].to_vec();
                polylines[i].points.splice(0..0, head);
                polylines.remove(j);
            } else if i_last == j_last {
                polylines[j].reverse();
                let tail: Points = polylines[j].points[1..].to_vec();
                polylines[i].points.extend(tail);
                polylines.remove(j);
            } else {
                j += 1;
            }
        }
        i += 1;
    }
}

/// `_clipper_pl_closed(clipType, subject, clip)`: transform the input polygons
/// into open paths by duplicating their first point, clip, then recombine.
fn clipper_pl_closed<S: AsPaths + ?Sized, C: AsPaths + ?Sized>(
    clip_type: ClipType,
    subject: &S,
    clip: &C,
) -> Polylines {
    let mut paths = ClipperPaths::with_capacity(subject.paths_len());
    subject.visit_paths(&mut |poly: &Points| {
        // Emplace polygon, duplicate the 1st point.
        let mut path = slic3r_points_to_clipper_path(poly);
        path.push(IntPoint::new(poly[0].x, poly[0].y));
        paths.push(path);
    });
    let mut retval = clipper_pl_open(clip_type, &paths, &slic3r_multi_points_to_clipper_paths(clip));
    clipper_pl_recombine(&mut retval);
    retval
}

/// `diff_pl(subject, clip)` for **open** subjects (`Polyline` / `Polylines`):
/// the subject paths are clipped exactly as given.
///
/// # Choosing between this and [`diff_pl_closed`]
///
/// Upstream overloads `diff_pl` on the subject type and the two overloads do
/// different things: a `Polygons` subject selects `_clipper_pl_closed`, which
/// duplicates each contour's first point so that the closing edge is clipped
/// too. Rust has no overloading, so that overload lives in [`diff_pl_closed`].
///
/// Because both functions are generic over [`AsPaths`], which `Polygon`,
/// `[Polygon]` and `ExPolygon` all implement, passing a *closed* contour to this
/// function compiles silently and drops its closing edge. Always check which
/// overload the upstream line you are porting resolves to.
#[inline]
pub fn diff_pl<S: AsPaths + ?Sized, C: AsPaths + ?Sized>(subject: &S, clip: &C) -> Polylines {
    clipper_pl_open(
        ClipType::Difference,
        &slic3r_multi_points_to_clipper_paths(subject),
        &slic3r_multi_points_to_clipper_paths(clip),
    )
}

/// `diff_pl(const Polygons&, const Polygons&)`: the **closed**-subject overload,
/// which duplicates each subject contour's first point and recombines the result.
///
/// Use this, not [`diff_pl`], whenever the upstream call passes a `Polygons`
/// (including a braced `{polygon}` temporary). See [`diff_pl`] for why the
/// compiler will not catch the mistake.
#[inline]
pub fn diff_pl_closed<S: AsPaths + ?Sized, C: AsPaths + ?Sized>(subject: &S, clip: &C) -> Polylines {
    clipper_pl_closed(ClipType::Difference, subject, clip)
}

/// `intersection_pl(subject, clip)` for **open** subjects (`Polyline` /
/// `Polylines`): the subject paths are clipped exactly as given.
///
/// The closed-subject overload is [`intersection_ppl`]; see [`diff_pl`] for the
/// distinction and why the type system will not enforce it here.
#[inline]
pub fn intersection_pl<S: AsPaths + ?Sized, C: AsPaths + ?Sized>(subject: &S, clip: &C) -> Polylines {
    clipper_pl_open(
        ClipType::Intersection,
        &slic3r_multi_points_to_clipper_paths(subject),
        &slic3r_multi_points_to_clipper_paths(clip),
    )
}

/// `intersection_pl(const Polygons&, const Polygons&)`: the **closed**-subject
/// overload, which duplicates each subject contour's first point and recombines
/// the result.
///
/// The name follows upstream's own shorthand for this overload -- `PrintObject.cpp`
/// calls it `intersection_ppl` ("polygons x polygons -> polylines") in a comment --
/// because the Rust port cannot reuse the `intersection_pl` name for both.
///
/// Use this, not [`intersection_pl`], whenever the upstream call passes a
/// `Polygons` (including a braced `{polygon}` temporary). See [`diff_pl`] for why
/// the compiler will not catch the mistake.
#[inline]
pub fn intersection_ppl<S: AsPaths + ?Sized, C: AsPaths + ?Sized>(subject: &S, clip: &C) -> Polylines {
    clipper_pl_closed(ClipType::Intersection, subject, clip)
}

/// `_clipper_ln(clipType, const Lines&, const Polygons&)`.
pub fn clipper_ln(clip_type: ClipType, subject: &[Line], clip: &[Polygon]) -> Lines {
    // Convert Lines to Polylines.
    let mut polylines = Polylines::with_capacity(subject.len());
    for line in subject {
        polylines.push(Polyline::from_two_points(line.a, line.b));
    }

    // Perform the operation.
    let polylines = clipper_pl_open(
        clip_type,
        &slic3r_multi_points_to_clipper_paths(&polylines),
        &slic3r_multi_points_to_clipper_paths(clip),
    );

    // Convert Polylines back to Lines.
    //
    // Upstream FIXME: it may happen that Clipper produces a polyline with more
    // than 2 collinear points by clipping a single line with polygons. It is a
    // very rare issue, but it happens; see upstream GH #6933.
    let mut retval = Lines::new();
    for polyline in &polylines {
        if polyline.points.len() >= 2 {
            retval.push(Line::new(polyline.points[0], *polyline.points.last().unwrap()));
        }
    }
    retval
}

/// `diff_ln(const Lines&, const Polygons&)`.
#[inline]
pub fn diff_ln(subject: &[Line], clip: &[Polygon]) -> Lines {
    clipper_ln(ClipType::Difference, subject, clip)
}

/// `intersection_ln(const Lines&, const Polygons&)`.
#[inline]
pub fn intersection_ln(subject: &[Line], clip: &[Polygon]) -> Lines {
    clipper_ln(ClipType::Intersection, subject, clip)
}

/// `intersection_ln(const Line&, const Polygons&)`.
#[inline]
pub fn intersection_ln_line(subject: Line, clip: &[Polygon]) -> Lines {
    clipper_ln(ClipType::Intersection, &[subject], clip)
}

// ---------------------------------------------------------------------------
// Other
// ---------------------------------------------------------------------------

/// `simplify_polygons(const Polygons&)`.
///
/// Upstream FIXME, kept: `StrictlySimple` is very expensive; is it needed?
pub fn simplify_polygons(subject: &[Polygon]) -> Polygons {
    let mut c = clipper::Clipper::<IntPoint>::new();
    c.set_strictly_simple(true);
    unwrap_clipper(c.add_paths(
        slic3r_multi_points_to_clipper_paths(subject),
        PolyType::Subject,
        true,
    ));
    let mut output = ClipperPaths::new();
    unwrap_clipper(c.execute(
        ClipType::Union,
        &mut output,
        PolyFillType::NonZero,
        PolyFillType::NonZero,
    ));
    clipper_paths_to_slic3r_polygons(&output)
}

/// `simplify_polygons_ex(const Polygons&)`.
pub fn simplify_polygons_ex(subject: &[Polygon]) -> ExPolygons {
    let mut c = clipper::Clipper::<IntPoint>::new();
    c.set_strictly_simple(true);
    unwrap_clipper(c.add_paths(
        slic3r_multi_points_to_clipper_paths(subject),
        PolyType::Subject,
        true,
    ));
    let mut polytree = PolyTree::new();
    unwrap_clipper(c.execute_poly_tree(
        ClipType::Union,
        &mut polytree,
        PolyFillType::NonZero,
        PolyFillType::NonZero,
    ));
    poly_tree_to_expolygons(polytree)
}

/// `top_level_islands(const Slic3r::Polygons&)`.
pub fn top_level_islands(polygons: &[Polygon]) -> Polygons {
    let mut clipper = clipper::Clipper::<IntPoint>::new();
    clipper.clear();
    unwrap_clipper(clipper.add_paths(
        slic3r_multi_points_to_clipper_paths(polygons),
        PolyType::Subject,
        true,
    ));
    let mut polytree = PolyTree::new();
    unwrap_clipper(clipper.execute_poly_tree(
        ClipType::Union,
        &mut polytree,
        PolyFillType::EvenOdd,
        PolyFillType::EvenOdd,
    ));
    // Convert only the top level islands to the output.
    polytree
        .childs
        .iter()
        .map(|c| clipper_path_to_slic3r_polygon(&c.contour))
        .collect()
}

/// `Polygon::simplify(tolerance)` (declared in Polygon.hpp, defined against
/// Clipper): Douglas-Peucker on the closed contour, then `simplify_polygons`.
/// Works on CCW polygons only; a CW contour will be reoriented to CCW.
pub fn polygon_simplify(polygon: &Polygon, tolerance: f64) -> Polygons {
    debug_assert!(polygon.is_counter_clockwise());
    // Repeat the first point at the end in order to apply Douglas-Peucker on the
    // whole polygon.
    let mut points = polygon.points.clone();
    points.push(points[0]);
    let mut simplified = crate::multipoint::douglas_peucker(&points, tolerance);
    simplified.pop();
    simplify_polygons(&[Polygon::from_points(simplified)])
}

/// `polygons_simplify(const Polygons&, double tolerance, bool strictly_simple = true)`.
pub fn polygons_simplify(source_polygons: &[Polygon], tolerance: f64, strictly_simple: bool) -> Polygons {
    let mut out = Polygons::with_capacity(source_polygons.len());
    for source_polygon in source_polygons {
        // Run the Douglas/Peucker simplification algorithm on an open polyline
        // (by repeating the first point at the end of the polyline), ...
        let open = crate::polygon::to_polyline(source_polygon);
        let mut simplified = crate::multipoint::douglas_peucker(&open.points, tolerance);
        // ... then remove the last (repeated) point.
        simplified.pop();
        // Simplify the decimated contour by ClipperLib.
        let path = slic3r_points_to_clipper_path(&simplified);
        let ccw = clipper::area(&path) > 0.0;
        for mut p in unwrap_clipper(clipper::simplify_polygons(
            std::iter::once(path.as_slice()),
            PolyFillType::NonZero,
            strictly_simple,
        )) {
            if !ccw {
                // ClipperLib likely reoriented negative area contours to become
                // positive. Reverse holes back to CW.
                p.reverse();
            }
            out.push(clipper_path_to_slic3r_polygon(&p));
        }
    }
    out
}

/// `Polygon::overlaps(const Polygons&)` (declared in Polygon.hpp, defined against
/// Clipper).
pub fn polygon_overlaps(polygon: &Polygon, other: &[Polygon]) -> bool {
    if polygon.points.is_empty() || other.is_empty() {
        return false;
    }
    let pl_out = intersection_pl(&crate::polygon::to_polylines(other), polygon);
    // See upstream unit test SCENARIO("Clipper diff with polyline", "[Clipper]")
    // for when intersection_pl produces any intersection.
    !pl_out.is_empty()
        // If *this is completely inside other, then pl_out is empty, but the
        // polygons overlap. Test for that situation.
        || other.iter().any(|poly| poly.contains(polygon.points[0]))
}

/// `overlaps(const Polygons&, const Polygons&)`.
pub fn polygons_overlap(polys1: &[Polygon], polys2: &[Polygon]) -> bool {
    polys1.iter().any(|poly1| polygon_overlaps(poly1, polys2))
}

/// `MinkowskiSum(pattern, path, pathIsClosed)`, on Slic3r polygons.
pub fn minkowski_sum(pattern: &Polygon, path: &Polygon, path_is_closed: bool) -> Polygons {
    let solution = unwrap_clipper(clipper::minkowski_sum(
        &slic3r_points_to_clipper_path(&pattern.points),
        &slic3r_points_to_clipper_path(&path.points),
        path_is_closed,
    ));
    clipper_paths_to_slic3r_polygons(&solution)
}

/// `MinkowskiSum(pattern, paths, pathIsClosed)`, on Slic3r polygons.
pub fn minkowski_sum_paths(pattern: &Polygon, paths: &[Polygon], path_is_closed: bool) -> Polygons {
    let solution = unwrap_clipper(clipper::minkowski_sum_paths(
        &slic3r_points_to_clipper_path(&pattern.points),
        &slic3r_multi_points_to_clipper_paths(paths),
        path_is_closed,
    ));
    clipper_paths_to_slic3r_polygons(&solution)
}

/// `MinkowskiDiff(poly1, poly2)`, on Slic3r polygons.
pub fn minkowski_diff(poly1: &Polygon, poly2: &Polygon) -> Polygons {
    let solution = unwrap_clipper(clipper::minkowski_diff(
        &slic3r_points_to_clipper_path(&poly1.points),
        &slic3r_points_to_clipper_path(&poly2.points),
    ));
    clipper_paths_to_slic3r_polygons(&solution)
}

/// `fix_after_outer_offset(input, filltype, reverse_result)`.
///
/// An outer offset shall not split the input contour into multiples. It is
/// expected that the solution will be non-empty and contain just a single
/// polygon. The default arguments upstream (`pftPositive`, `false`) correspond to
/// `ClipperOffset::Execute(Paths&, double delta)` producing a CCW output contour
/// from a CCW input contour for a positive offset.
pub fn fix_after_outer_offset(
    input: &[IntPoint],
    filltype: PolyFillType,
    reverse_result: bool,
) -> ClipperPaths {
    let mut solution = ClipperPaths::new();
    if !input.is_empty() {
        let mut clipper = clipper::Clipper::<IntPoint>::new();
        unwrap_clipper(clipper.add_path(input, PolyType::Subject, true));
        clipper.set_reverse_solution(reverse_result);
        unwrap_clipper(clipper.execute(ClipType::Union, &mut solution, filltype, filltype));
    }
    solution
}

/// `fix_after_inner_offset(input, filltype, reverse_result)`.
///
/// An inner offset may split the source contour into multiple contours, but one
/// resulting contour shall not lie inside another. The default arguments upstream
/// are (`pftNegative`, `true`).
pub fn fix_after_inner_offset(
    input: &[IntPoint],
    filltype: PolyFillType,
    reverse_result: bool,
) -> ClipperPaths {
    let mut solution = ClipperPaths::new();
    if !input.is_empty() {
        let mut clipper = clipper::Clipper::<IntPoint>::new();
        unwrap_clipper(clipper.add_path(input, PolyType::Subject, true));
        let mut r = clipper.get_bounds();
        r.left -= 10;
        r.top -= 10;
        r.right += 10;
        r.bottom += 10;
        let frame: ClipperPath = if filltype == PolyFillType::Positive {
            vec![
                IntPoint::new(r.left, r.bottom),
                IntPoint::new(r.left, r.top),
                IntPoint::new(r.right, r.top),
                IntPoint::new(r.right, r.bottom),
            ]
        } else {
            vec![
                IntPoint::new(r.left, r.bottom),
                IntPoint::new(r.right, r.bottom),
                IntPoint::new(r.right, r.top),
                IntPoint::new(r.left, r.top),
            ]
        };
        unwrap_clipper(clipper.add_path(&frame, PolyType::Subject, true));
        clipper.set_reverse_solution(reverse_result);
        unwrap_clipper(clipper.execute(ClipType::Union, &mut solution, filltype, filltype));
        if !solution.is_empty() {
            solution.remove(0);
        }
    }
    solution
}

/// `mittered_offset_path_scaled(contour, deltas, miter_limit)`: a per-vertex
/// (variable) mitered offset of a single contour.
pub fn mittered_offset_path_scaled(contour: &[Point], deltas: &[f32], miter_limit: f64) -> ClipperPath {
    debug_assert_eq!(contour.len(), deltas.len());
    #[cfg(debug_assertions)]
    {
        // Verify that the deltas are either all positive, or all negative.
        let mut positive = false;
        let mut negative = false;
        for &delta in deltas {
            if delta < 0.0 {
                negative = true;
            } else if delta > 0.0 {
                positive = true;
            }
        }
        debug_assert!(!(negative && positive));
    }

    let mut out = ClipperPath::new();

    if deltas.len() > 2 {
        // Upstream quirk, preserved: the function defines its own local
        // `perp` lambda, `Vec2d(v.y(), -v.x())`, which is the *negation* of the
        // global `Slic3r::perp` (`{-v.y(), v.x()}`) declared in Point.hpp and
        // shadows it for the whole body. Using the global one here turns an
        // outward offset into an inward one. Pinned by
        // `variable_offset_outer_matches_uniform_offset`.
        let perp = |v: Vec2d| Vec2d::new(v.y, -v.x);

        out.reserve(contour.len() * 2);

        // Clamp miter limit to 2.
        let miter_limit = if miter_limit > 2.0 {
            2.0 / (miter_limit * miter_limit)
        } else {
            0.5
        };

        // Add a new point to the output, rounding half away from zero.
        let add_offset_point = |out: &mut ClipperPath, mut pt: Vec2d| {
            pt += Vec2d::new(
                0.5 - if pt.x < 0.0 { 1.0 } else { 0.0 },
                0.5 - if pt.y < 0.0 { 1.0 } else { 0.0 },
            );
            out.push(IntPoint::new(pt.x as i64, pt.y as i64));
        };

        // Minimum edge length, squared.
        let lmin = deltas.iter().copied().fold(f32::NEG_INFINITY, f32::max) as f64
            * CLIPPER_OFFSET_SHORTEST_EDGE_FACTOR;
        let l2min = lmin * lmin;
        // Minimum angle to consider two edges to be parallel.
        // (Vojtech's estimate was EPSILON + 1/CLIPPER_OFFSET_SCALE; the value
        // below is the implementation equal to Clipper.)
        let sin_min_parallel = 1.0f64;

        // Find the last point further from pt by l2min.
        let mut pt: Vec2d = contour[0].to_vec2d();
        let mut iprev = contour.len() - 1;
        let mut ptprev = Vec2d::new(0.0, 0.0);
        while iprev > 0 {
            ptprev = contour[iprev].to_vec2d();
            if (ptprev - pt).squared_norm() > l2min {
                break;
            }
            iprev -= 1;
        }

        if iprev != 0 {
            let ilast = iprev;
            // Normal to the (pt - ptprev) segment.
            let mut nprev = perp(pt - ptprev).normalized();
            let mut i = 0usize;
            loop {
                // Find the next point further from pt by l2min.
                let mut j = i + 1;
                let mut ptnext = Vec2d::new(0.0, 0.0);
                while j <= ilast {
                    ptnext = contour[j].to_vec2d();
                    if (ptnext - pt).squared_norm() > l2min {
                        break;
                    }
                    j += 1;
                }
                if j > ilast {
                    debug_assert!(i <= ilast);
                    // If the last edge is too short, merge it with the previous edge.
                    i = ilast;
                    ptnext = contour[0].to_vec2d();
                }

                // Normal to the (ptnext - pt) segment.
                let nnext = perp(ptnext - pt).normalized();

                let delta = deltas[i] as f64;
                let sin_a = cross2(nprev, nnext).clamp(-1.0, 1.0);
                let convex = sin_a * delta;
                if convex <= -sin_min_parallel {
                    // Concave corner.
                    add_offset_point(&mut out, pt + nprev * delta);
                    add_offset_point(&mut out, pt);
                    add_offset_point(&mut out, pt + nnext * delta);
                } else {
                    let dot = nprev.dot(nnext);
                    if convex < sin_min_parallel && dot > 0.0 {
                        // Nearly parallel.
                        add_offset_point(
                            &mut out,
                            if nprev.dot(nnext) > 0.0 {
                                pt + nprev * delta
                            } else {
                                pt
                            },
                        );
                    } else {
                        // Convex corner, possibly extremely sharp if
                        // convex < sin_min_parallel.
                        let r = 1.0 + dot;
                        if r >= miter_limit {
                            add_offset_point(&mut out, pt + (nprev + nnext) * (delta / r));
                        } else {
                            let dx = (sin_a.atan2(dot) / 4.0).tan();
                            let newpt1 = pt + (nprev - perp(nprev) * dx) * delta;
                            let newpt2 = pt + (nnext + perp(nnext) * dx) * delta;
                            #[cfg(debug_assertions)]
                            {
                                let vedge = (newpt1 + newpt2) * 0.5 - pt;
                                let dist_norm = vedge.norm();
                                debug_assert!((dist_norm - delta.abs()).abs() < scaled_epsilon());
                            }
                            add_offset_point(&mut out, newpt1);
                            add_offset_point(&mut out, newpt2);
                        }
                    }
                }

                if i == ilast {
                    break;
                }

                nprev = nnext;
                pt = ptnext;
                i = j;
            }
        }
    }

    out
}

/// `variable_offset_inner(expoly, deltas, miter_limit = 2.)`.
pub fn variable_offset_inner(expoly: &ExPolygon, deltas: &[Vec<f32>], miter_limit: f64) -> Polygons {
    debug_assert_eq!(expoly.holes.len() + 1, deltas.len());
    // 1) Offset the outer contour.
    let contours = fix_after_inner_offset(
        &mittered_offset_path_scaled(&expoly.contour.points, &deltas[0], miter_limit),
        PolyFillType::Negative,
        true,
    );

    // 2) Offset the holes one by one, collect the results.
    let mut holes = ClipperPaths::with_capacity(expoly.holes.len());
    for (i, hole) in expoly.holes.iter().enumerate() {
        holes.extend(fix_after_outer_offset(
            &mittered_offset_path_scaled(&hole.points, &deltas[1 + i], miter_limit),
            PolyFillType::Negative,
            false,
        ));
    }

    // 3) Subtract holes from the contours.
    let output = if holes.is_empty() {
        contours
    } else {
        clipper_do_paths(ClipType::Difference, &contours, &holes, PolyFillType::NonZero)
    };
    clipper_paths_to_slic3r_polygons(&output)
}

/// `variable_offset_outer(expoly, deltas, miter_limit = 2.)`.
pub fn variable_offset_outer(expoly: &ExPolygon, deltas: &[Vec<f32>], miter_limit: f64) -> Polygons {
    debug_assert_eq!(expoly.holes.len() + 1, deltas.len());
    let contours = fix_after_outer_offset(
        &mittered_offset_path_scaled(&expoly.contour.points, &deltas[0], miter_limit),
        PolyFillType::Positive,
        false,
    );

    let mut holes = ClipperPaths::with_capacity(expoly.holes.len());
    for (i, hole) in expoly.holes.iter().enumerate() {
        holes.extend(fix_after_inner_offset(
            &mittered_offset_path_scaled(&hole.points, &deltas[1 + i], miter_limit),
            PolyFillType::Positive,
            true,
        ));
    }

    let output = if holes.is_empty() {
        contours
    } else {
        clipper_do_paths(ClipType::Difference, &contours, &holes, PolyFillType::NonZero)
    };
    clipper_paths_to_slic3r_polygons(&output)
}

/// `variable_offset_outer_ex(expoly, deltas, miter_limit = 2.)`.
pub fn variable_offset_outer_ex(expoly: &ExPolygon, deltas: &[Vec<f32>], miter_limit: f64) -> ExPolygons {
    debug_assert_eq!(expoly.holes.len() + 1, deltas.len());
    let contours = fix_after_outer_offset(
        &mittered_offset_path_scaled(&expoly.contour.points, &deltas[0], miter_limit),
        PolyFillType::Positive,
        false,
    );

    let mut holes = ClipperPaths::with_capacity(expoly.holes.len());
    for (i, hole) in expoly.holes.iter().enumerate() {
        holes.extend(fix_after_inner_offset(
            &mittered_offset_path_scaled(&hole.points, &deltas[1 + i], miter_limit),
            PolyFillType::Positive,
            true,
        ));
    }

    if holes.is_empty() {
        contours
            .iter()
            .map(|path| ExPolygon::from_contour(clipper_path_to_slic3r_polygon(path)))
            .collect()
    } else {
        poly_tree_to_expolygons(clipper_do_polytree_raw(
            ClipType::Difference,
            &contours,
            &holes,
            PolyFillType::NonZero,
        ))
    }
}

/// `variable_offset_inner_ex(expoly, deltas, miter_limit = 2.)`.
pub fn variable_offset_inner_ex(expoly: &ExPolygon, deltas: &[Vec<f32>], miter_limit: f64) -> ExPolygons {
    debug_assert_eq!(expoly.holes.len() + 1, deltas.len());
    let contours = fix_after_inner_offset(
        &mittered_offset_path_scaled(&expoly.contour.points, &deltas[0], miter_limit),
        PolyFillType::Negative,
        true,
    );

    let mut holes = ClipperPaths::with_capacity(expoly.holes.len());
    for (i, hole) in expoly.holes.iter().enumerate() {
        holes.extend(fix_after_outer_offset(
            &mittered_offset_path_scaled(&hole.points, &deltas[1 + i], miter_limit),
            PolyFillType::Negative,
            false,
        ));
    }

    if holes.is_empty() {
        contours
            .iter()
            .map(|path| ExPolygon::from_contour(clipper_path_to_slic3r_polygon(path)))
            .collect()
    } else {
        poly_tree_to_expolygons(clipper_do_polytree_raw(
            ClipType::Difference,
            &contours,
            &holes,
            PolyFillType::NonZero,
        ))
    }
}

/// `make_counter_clockwise(const Pointfs&)`.
pub fn make_counter_clockwise(pointfs: &[Vec2d]) -> Vec<Vec2d> {
    let mut ps = pointfs.to_vec();
    if Polygon::new_scale(pointfs).is_clockwise() {
        ps.reverse();
    }
    ps
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Moved from `brim.rs`, where the traversal lived while this file stubbed it.
    #[test]
    fn union_pt_chained_outside_in_visits_the_outer_contour_first() {
        // Two nested squares: the union polytree has the outer square as a child
        // of the root and the inner one as its hole.
        let outer = Polygon::from_points(vec![
            Point::new_scale(-10., -10.),
            Point::new_scale(10., -10.),
            Point::new_scale(10., 10.),
            Point::new_scale(-10., 10.),
        ]);
        let mut inner = Polygon::from_points(vec![
            Point::new_scale(-5., -5.),
            Point::new_scale(5., -5.),
            Point::new_scale(5., 5.),
            Point::new_scale(-5., 5.),
        ]);
        inner.reverse();
        let out = union_pt_chained_outside_in(&[outer, inner][..]);
        assert_eq!(out.len(), 2);
        assert!(out[0].area().abs() > out[1].area().abs());
        // The hole is re-oriented CCW.
        assert!(out[1].area() > 0.);
    }

    /// Siblings are chained nearest-first from the first node's first point, not
    /// kept in input order: three islands listed far, near, middle come out in
    /// walking order.
    #[test]
    fn union_pt_chained_outside_in_chains_siblings_by_first_point() {
        let sq = |cx: f64| {
            Polygon::from_points(vec![
                Point::new_scale(cx - 1., -1.),
                Point::new_scale(cx + 1., -1.),
                Point::new_scale(cx + 1., 1.),
                Point::new_scale(cx - 1., 1.),
            ])
        };
        let out = union_pt_chained_outside_in(&[sq(0.), sq(40.), sq(10.)][..]);
        assert_eq!(out.len(), 3);
        let xs: Vec<i64> = out
            .iter()
            .map(|p| p.points.iter().map(|q| q.x).sum::<i64>() / p.points.len() as i64)
            .collect();
        // Whatever node the chain starts from, consecutive islands are neighbours:
        // 0 and 40 are never adjacent in the walk.
        for w in xs.windows(2) {
            assert!(
                (w[0] - w[1]).abs() < crate::libslic3r::scale_(35.) as i64,
                "{xs:?}"
            );
        }
        // `order_nodes` applies the same chaining to a PolyNodes list.
        let tree = union_pt(&[sq(0.), sq(40.), sq(10.)][..]);
        let root = tree.into_root();
        let ordered: Vec<i64> = order_nodes(&root.childs)
            .iter()
            .map(|n| n.contour.iter().map(|q| q.x).sum::<i64>() / n.contour.len() as i64)
            .collect();
        assert_eq!(ordered, xs);
    }
    use crate::libslic3r::scaled;

    fn square(size_mm: f64) -> Polygon {
        Polygon::from_points(vec![
            Point::new_scale(0.0, 0.0),
            Point::new_scale(size_mm, 0.0),
            Point::new_scale(size_mm, size_mm),
            Point::new_scale(0.0, size_mm),
        ])
    }

    fn square_at(x: f64, y: f64, size_mm: f64) -> Polygon {
        let mut p = square(size_mm);
        p.translate(Point::new_scale(x, y));
        p
    }

    fn mm2(v: f64) -> f64 {
        let s = scaled(1.0) as f64;
        v * s * s
    }

    // -- Providers -------------------------------------------------------

    #[test]
    fn providers_visit_in_upstream_order() {
        let mut hole = square_at(3.0, 3.0, 4.0);
        hole.make_clockwise();
        let ex = ExPolygon::from_contour_and_hole(square(10.0), hole);
        // ExPolygonProvider: contour, then holes.
        let paths = slic3r_multi_points_to_clipper_paths(&ex);
        assert_eq!(paths.len(), 2);
        assert_eq!(paths[0][0], IntPoint::new(0, 0));
        assert_eq!(paths[0].len(), 4);
        assert_eq!(paths[1].len(), 4);
        // The hole path is the reversed (clockwise) 4x4 square.
        assert!(paths[1].iter().all(
            |p| (p.x == scaled(3.0) || p.x == scaled(7.0)) && (p.y == scaled(3.0) || p.y == scaled(7.0))
        ));

        // ExPolygonsProvider: expolygon after expolygon.
        let v = vec![ex.clone(), ExPolygon::from_contour(square_at(20.0, 0.0, 5.0))];
        assert_eq!(slic3r_multi_points_to_clipper_paths(&v).len(), 3);
        assert_eq!(v.paths_len(), 3);

        // EmptyPathsProvider.
        assert_eq!(EmptyPaths.paths_len(), 0);
        assert!(slic3r_multi_points_to_clipper_paths(&EmptyPaths).is_empty());

        // SinglePathProvider.
        assert_eq!(slic3r_multi_points_to_clipper_paths(&square(1.0)).len(), 1);

        // SurfacesProvider / SurfacesPtrProvider.
        use crate::surface::{Surface, SurfaceType};
        let surfaces = vec![Surface::with_expolygon(SurfaceType::Internal, ex.clone())];
        assert_eq!(slic3r_multi_points_to_clipper_paths(&surfaces).len(), 2);
        let ptrs: Vec<&Surface> = surfaces.iter().collect();
        assert_eq!(slic3r_multi_points_to_clipper_paths(&ptrs).len(), 2);
    }

    // -- Boolean operations ----------------------------------------------

    #[test]
    fn union_of_two_overlapping_squares() {
        let a = square(10.0);
        let b = square_at(5.0, 0.0, 10.0);
        let u = union_(&vec![a, b]);
        assert_eq!(u.len(), 1);
        assert!((crate::polygon::area_polygons(&u) - mm2(150.0)).abs() < mm2(0.01));
    }

    #[test]
    fn diff_punches_a_hole() {
        let outer = square(10.0);
        let inner = square_at(3.0, 3.0, 4.0);
        let d = diff_ex(&vec![outer], &vec![inner], ApplySafetyOffset::No);
        assert_eq!(d.len(), 1);
        assert_eq!(d[0].holes.len(), 1);
        assert!((d[0].area() - mm2(100.0 - 16.0)).abs() < mm2(0.01));
    }

    #[test]
    fn intersection_of_two_squares() {
        let a = square(10.0);
        let b = square_at(5.0, 5.0, 10.0);
        let i = intersection(&vec![a], &vec![b], ApplySafetyOffset::No);
        assert_eq!(i.len(), 1);
        assert!((crate::polygon::area_polygons(&i) - mm2(25.0)).abs() < mm2(0.01));
    }

    #[test]
    fn xor_of_two_squares() {
        let a = ExPolygon::from_contour(square(10.0));
        let b = ExPolygon::from_contour(square_at(5.0, 0.0, 10.0));
        let x = xor_ex(&vec![a], &vec![b], ApplySafetyOffset::No);
        assert!((expolygon::area_expolygons(&x) - mm2(100.0)).abs() < mm2(0.01));
    }

    #[test]
    fn diff_with_safety_offset_grows_the_clip() {
        let a = square(10.0);
        let b = square_at(10.0, 0.0, 10.0);
        // Touching but not overlapping: without the safety offset the result is
        // the full square, with it the clip eats 10 scaled units of it.
        let plain = diff(&vec![a.clone()], &vec![b.clone()], ApplySafetyOffset::No);
        let safe = diff(&vec![a], &vec![b], ApplySafetyOffset::Yes);
        assert!(crate::polygon::area_polygons(&safe) < crate::polygon::area_polygons(&plain));
    }

    // -- Offsets ----------------------------------------------------------

    #[test]
    fn expand_and_shrink_a_square() {
        let sq = vec![square(10.0)];
        let bigger = expand(&sq, scaled(1.0) as f32);
        assert_eq!(bigger.len(), 1);
        // A mitered expansion of a square by 1 mm gives a 12x12 square.
        assert!((crate::polygon::area_polygons(&bigger) - mm2(144.0)).abs() < mm2(0.05));

        let smaller = shrink(&sq, scaled(1.0) as f32);
        assert_eq!(smaller.len(), 1);
        assert!((crate::polygon::area_polygons(&smaller) - mm2(64.0)).abs() < mm2(0.05));
    }

    #[test]
    fn shrink_to_nothing_yields_no_polygons() {
        let sq = vec![square(1.0)];
        assert!(shrink(&sq, scaled(1.0) as f32).is_empty());
    }

    #[test]
    fn offset_expolygon_keeps_hole() {
        let mut hole = square_at(3.0, 3.0, 4.0);
        hole.make_clockwise();
        let ex = ExPolygon::from_contour_and_hole(square(10.0), hole);
        // Expanding the expolygon expands the contour and shrinks the hole.
        let out = offset_ex(&ex, scaled(0.5) as f32);
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].holes.len(), 1);
        assert!((out[0].area() - mm2(121.0 - 9.0)).abs() < mm2(0.05));
    }

    #[test]
    fn offset_polygon_is_raw_without_union() {
        // The lone-Polygon overload does no union, so two overlapping expansions
        // of the same input stay separate paths.
        let out = offset(&square(10.0), scaled(1.0) as f32);
        assert_eq!(out.len(), 1);
    }

    #[test]
    fn opening_removes_a_thin_neck() {
        // Two squares joined by a 0.2 mm wide neck: an opening by 0.3 mm splits
        // them apart.
        let left = square(5.0);
        let right = square_at(6.0, 0.0, 5.0);
        let neck = Polygon::from_points(vec![
            Point::new_scale(5.0, 2.4),
            Point::new_scale(6.0, 2.4),
            Point::new_scale(6.0, 2.6),
            Point::new_scale(5.0, 2.6),
        ]);
        let joined = union_(&vec![left, right, neck]);
        assert_eq!(joined.len(), 1);
        let opened = opening(
            &joined,
            scaled(0.3) as f32,
            scaled(0.3) as f32,
            DEFAULT_JOIN_TYPE,
            DEFAULT_MITER_LIMIT,
        );
        assert_eq!(opened.len(), 2);
    }

    #[test]
    fn closing_fills_a_thin_gap() {
        let left = square(5.0);
        let right = square_at(5.2, 0.0, 5.0);
        let closed = closing(
            &[left, right],
            scaled(0.3) as f32,
            scaled(0.3) as f32,
            DEFAULT_JOIN_TYPE,
            DEFAULT_MITER_LIMIT,
        );
        assert_eq!(closed.len(), 1);
    }

    #[test]
    fn offset2_ex_round_trip() {
        let ex = vec![ExPolygon::from_contour(square(10.0))];
        let out = offset2_ex(
            &ex,
            scaled(1.0) as f32,
            -(scaled(1.0) as f32),
            DEFAULT_JOIN_TYPE,
            DEFAULT_MITER_LIMIT,
        );
        assert_eq!(out.len(), 1);
        assert!((expolygon::area_expolygons(&out) - mm2(100.0)).abs() < mm2(0.05));
    }

    // -- Polyline clipping ------------------------------------------------

    #[test]
    fn intersection_pl_clips_a_polyline() {
        let sq = vec![square(10.0)];
        let pl = Polyline::from_points(vec![Point::new_scale(-5.0, 5.0), Point::new_scale(15.0, 5.0)]);
        let out = intersection_pl(&pl, &sq);
        assert_eq!(out.len(), 1);
        assert!((out[0].length() - scaled(10.0) as f64).abs() < 100.0);
    }

    #[test]
    fn diff_pl_removes_the_inside_part() {
        let sq = vec![square(10.0)];
        let pl = Polyline::from_points(vec![Point::new_scale(-5.0, 5.0), Point::new_scale(15.0, 5.0)]);
        let out = diff_pl(&pl, &sq);
        assert_eq!(out.len(), 2);
        let total: f64 = out.iter().map(|p| p.length()).sum();
        assert!((total - scaled(10.0) as f64).abs() < 100.0);
    }

    #[test]
    fn diff_pl_closed_recombines_split_contours() {
        // A closed square clipped by a box covering its left half comes back as a
        // single polyline (the recombination step joins the two open pieces).
        let subject = vec![square(10.0)];
        let clip = vec![square_at(-5.0, -5.0, 10.0)];
        let out = diff_pl_closed(&subject, &clip);
        assert_eq!(out.len(), 1);
    }

    #[test]
    fn clipper_ln_clips_lines() {
        let sq = vec![square(10.0)];
        let l = Line::new(Point::new_scale(-5.0, 5.0), Point::new_scale(15.0, 5.0));
        let inside = intersection_ln_line(l, &sq);
        assert_eq!(inside.len(), 1);
        assert!((inside[0].length() - scaled(10.0) as f64).abs() < 100.0);
        assert_eq!(diff_ln(&[l], &sq).len(), 2);
    }

    // -- bbox clipping ----------------------------------------------------

    #[test]
    fn clip_with_subject_bbox_keeps_polygons_inside() {
        let bbox = crate::polygon::get_extents(&square(10.0));
        let inside = square_at(1.0, 1.0, 2.0);
        let clipped = clip_clipper_polygon_with_subject_bbox(&inside, &bbox, false);
        assert_eq!(clipped.points.len(), 4);

        // A polygon completely outside on one side collapses.
        let outside = square_at(100.0, 100.0, 2.0);
        let clipped = clip_clipper_polygon_with_subject_bbox(&outside, &bbox, false);
        assert!(clipped.points.is_empty());
    }

    #[test]
    fn clip_with_subject_bbox_appends_last_source_point() {
        // Upstream appends `src.back()` in the trailing block rather than the
        // point the side test was computed for; with a contour whose last point
        // lies inside the box this is observable as a repeated final vertex.
        let bbox = crate::polygon::get_extents(&square(10.0));
        // A triangle with two vertices far to the right and the last one inside.
        let src = vec![
            Point::new_scale(100.0, 1.0),
            Point::new_scale(100.0, 9.0),
            Point::new_scale(5.0, 5.0),
        ];
        let out = clip_clipper_polygon_with_subject_bbox_points(&src, &bbox);
        assert_eq!(*out.last().unwrap(), src[2]);
    }

    #[test]
    fn clip_polygons_with_subject_bbox_drops_empty() {
        let bbox = crate::polygon::get_extents(&square(10.0));
        let src = vec![square_at(1.0, 1.0, 2.0), square_at(100.0, 100.0, 2.0)];
        assert_eq!(clip_clipper_polygons_with_subject_bbox(&src, &bbox).len(), 1);
    }

    #[test]
    fn clip_with_subject_bbox_get_entire_polygons_returns_source() {
        let bbox = crate::polygon::get_extents(&square(10.0));
        let src = square_at(-1.0, -1.0, 20.0);
        let out = clip_clipper_polygon_with_subject_bbox(&src, &bbox, true);
        assert_eq!(out.points, src.points);
    }

    // -- Simplify / misc --------------------------------------------------

    #[test]
    fn simplify_polygons_removes_self_intersection() {
        // A bow tie: strictly-simple union splits it into two triangles.
        let bow = Polygon::from_points(vec![
            Point::new_scale(0.0, 0.0),
            Point::new_scale(10.0, 10.0),
            Point::new_scale(10.0, 0.0),
            Point::new_scale(0.0, 10.0),
        ]);
        let out = simplify_polygons(&[bow]);
        assert_eq!(out.len(), 2);
    }

    #[test]
    fn top_level_islands_drops_holes() {
        let mut hole = square_at(3.0, 3.0, 4.0);
        hole.make_clockwise();
        let out = top_level_islands(&[square(10.0), hole]);
        assert_eq!(out.len(), 1);
    }

    #[test]
    fn union_pt_uses_even_odd_and_keeps_orientation() {
        let mut hole = square_at(3.0, 3.0, 4.0);
        hole.make_clockwise();
        let tree = union_pt(&vec![square(10.0), hole]);
        assert_eq!(tree.child_count(), 1);
        assert_eq!(tree.childs[0].child_count(), 1);
        assert!(tree.childs[0].childs[0].is_hole());
    }

    #[test]
    fn polygon_overlaps_matches_expolygon_overlaps() {
        let a = square(10.0);
        let b = square_at(5.0, 5.0, 10.0);
        let c = square_at(50.0, 50.0, 10.0);
        assert!(polygon_overlaps(&a, std::slice::from_ref(&b)));
        assert!(!polygon_overlaps(&a, std::slice::from_ref(&c)));
        assert!(polygons_overlap(std::slice::from_ref(&a), &[b]));
        assert!(!polygons_overlap(&[a], &[c]));
    }

    #[test]
    fn polygons_simplify_keeps_hole_orientation() {
        let mut hole = square_at(3.0, 3.0, 4.0);
        hole.make_clockwise();
        let out = polygons_simplify(&[square(10.0), hole], scaled(0.01) as f64, true);
        assert_eq!(out.len(), 2);
        assert!(out[0].is_counter_clockwise());
        assert!(out[1].is_clockwise());
    }

    #[test]
    fn make_counter_clockwise_reverses_cw_input() {
        let cw = vec![
            Vec2d::new(0.0, 0.0),
            Vec2d::new(0.0, 10.0),
            Vec2d::new(10.0, 10.0),
            Vec2d::new(10.0, 0.0),
        ];
        let out = make_counter_clockwise(&cw);
        assert!(Polygon::new_scale(&out).is_counter_clockwise());
        // Already CCW input is left alone.
        let out2 = make_counter_clockwise(&out);
        assert_eq!(out2, out);
    }

    #[test]
    fn zpaths_round_trip() {
        let mut base = 7;
        let ex = vec![ExPolygon::from_contour(square(10.0))];
        let zp = expolygons_to_zpaths(&ex, &mut base, false);
        assert_eq!(zp.len(), 1);
        assert_eq!(base, 8);
        assert!(zp[0].iter().all(|p| p.z == 7));
        let back = from_zpaths(&zp, false);
        assert_eq!(back[0], ex[0].contour.points);
    }

    #[test]
    fn zpoint_lower_orders_lexicographically() {
        let a = IntPointZ::new(1, 2, 3);
        let b = IntPointZ::new(1, 2, 4);
        assert!(zpoint_lower(&a, &b));
        assert!(!zpoint_lower(&b, &a));
    }

    #[test]
    fn union_safety_offset_grows_by_ten_units() {
        let sq = vec![square(10.0)];
        let out = union_safety_offset(&sq);
        let bb = crate::polygon::get_extents_polygons(&out);
        assert_eq!(bb.min.x, -10);
        assert_eq!(bb.max.x, scaled(10.0) + 10);
    }

    #[test]
    fn variable_offset_outer_matches_uniform_offset() {
        let ex = ExPolygon::from_contour(square(10.0));
        let d = scaled(1.0) as f32;
        let deltas = vec![vec![d; ex.contour.points.len()]];
        let out = variable_offset_outer(&ex, &deltas, 2.0);
        assert_eq!(out.len(), 1);
        assert!((crate::polygon::area_polygons(&out) - mm2(144.0)).abs() < mm2(0.5));
    }
}

/// Tests ported from `tests/libslic3r/test_clipper_utils.cpp`
/// (`SCENARIO("Various Clipper operations - xs/t/11_clipper.t")`,
/// `SCENARIO("Various Clipper operations - t/clipper.t")` and
/// `TEST_CASE("Traversing Clipper PolyTree")`).
///
/// The first two scenarios use tiny raw integer coordinates upstream; here every
/// coordinate is multiplied by `S` so that the geometry lives in scaled units and
/// nothing collapses inside `SCALED_EPSILON`. The offsets are scaled by the same
/// factor, so the exact expected contours scale with it.
#[cfg(test)]
mod upstream_clipper_utils_tests {
    use super::*;
    use crate::libslic3r::scaled;
    use crate::multipoint::MultiPoint;

    /// Scale factor applied to the upstream literal coordinates.
    const S: CoordT = 100_000;

    fn poly(pts: &[(CoordT, CoordT)]) -> Polygon {
        Polygon::from_points(pts.iter().map(|&(x, y)| Point::new(x * S, y * S)).collect())
    }

    fn approx_eq(a: f64, b: f64) -> bool {
        (a - b).abs() <= 1e-5 * f64::max(a.abs(), b.abs()).max(1.0)
    }

    /// CCW oriented contour.
    fn square() -> Polygon {
        poly(&[(200, 100), (200, 200), (100, 200), (100, 100)])
    }
    /// CW oriented contour.
    fn hole_in_square() -> Polygon {
        poly(&[(160, 140), (140, 140), (140, 160), (160, 160)])
    }
    fn square_with_hole() -> ExPolygon {
        ExPolygon::from_contour_and_hole(square(), hole_in_square())
    }

    #[test]
    fn offset_of_a_square_with_a_hole_matches() {
        let result = offset(&square_with_hole(), (5 * S) as f32);
        assert_eq!(
            result,
            vec![
                poly(&[(205, 205), (95, 205), (95, 95), (205, 95)]),
                poly(&[(155, 145), (145, 145), (145, 155), (155, 155)]),
            ]
        );
    }

    #[test]
    fn offset_ex_of_a_square_with_a_hole_matches() {
        let result = offset_ex(&square_with_hole(), (5 * S) as f32);
        assert_eq!(
            result,
            vec![ExPolygon::from_contour_and_hole(
                poly(&[(205, 205), (95, 205), (95, 95), (205, 95)]),
                poly(&[(145, 145), (145, 155), (155, 155), (155, 145)]),
            )]
        );
    }

    #[test]
    fn offset2_ex_of_a_square_with_a_hole_matches() {
        let result = offset2_ex(
            &vec![square_with_hole()],
            (5 * S) as f32,
            -((2 * S) as f32),
            DEFAULT_JOIN_TYPE,
            DEFAULT_MITER_LIMIT,
        );
        assert_eq!(
            result,
            vec![ExPolygon::from_contour_and_hole(
                poly(&[(203, 203), (97, 203), (97, 97), (203, 97)]),
                poly(&[(143, 143), (143, 157), (157, 157), (157, 143)]),
            )]
        );
    }

    #[test]
    fn offset2_ex_shrink_then_expand_preserves_area() {
        // "square_with_hole 2": already in scaled units upstream.
        let ex = ExPolygon::from_contour_and_hole(
            Polygon::from_points(vec![
                Point::new(20000000, 20000000),
                Point::new(0, 20000000),
                Point::new(0, 0),
                Point::new(20000000, 0),
            ]),
            Polygon::from_points(vec![
                Point::new(5000000, 15000000),
                Point::new(15000000, 15000000),
                Point::new(15000000, 5000000),
                Point::new(5000000, 5000000),
            ]),
        );
        let result = offset2_ex(
            &vec![ex.clone()],
            -1.0,
            1.0,
            DEFAULT_JOIN_TYPE,
            DEFAULT_MITER_LIMIT,
        );
        assert_eq!(result.len(), 1);
        assert_eq!(ex.area(), result[0].area());
    }

    #[test]
    fn diff_ex_creates_a_hole() {
        let result = diff_ex(&vec![square()], &vec![hole_in_square()], ApplySafetyOffset::No);
        assert_eq!(result.len(), 1);
        assert_eq!(square_with_hole().area(), result[0].area());
    }

    #[test]
    fn intersection_pl_of_a_polyline_with_a_square_and_hole() {
        let polyline = Polyline::from_points(vec![Point::new(50 * S, 150 * S), Point::new(300 * S, 150 * S)]);
        let result = intersection_pl(&vec![polyline], &vec![square(), hole_in_square()]);
        assert_eq!(result.len(), 2);
        // Results are in no particular order.
        assert!(approx_eq(result[0].length(), (40 * S) as f64));
        assert!(approx_eq(result[1].length(), (40 * S) as f64));
    }

    #[test]
    fn diff_pl_of_a_polyline_with_a_square_and_hole() {
        let polyline = Polyline::from_points(vec![Point::new(50 * S, 150 * S), Point::new(300 * S, 150 * S)]);
        let result = diff_pl(&vec![polyline], &vec![square(), hole_in_square()]);
        assert_eq!(result.len(), 3);
        // Results are in no particular order.
        let count = |len: CoordT| {
            result
                .iter()
                .filter(|pl| approx_eq(pl.length(), (len * S) as f64))
                .count()
        };
        assert_eq!(count(50), 1, "the left result line");
        assert_eq!(count(100), 1, "the right result line");
        assert_eq!(count(20), 1, "the central result line");
    }

    #[test]
    fn clipper_bug_96_slic3r_issue_2028() {
        let subject = Polyline::from_points(
            [
                (44735000, 31936670),
                (55270000, 31936670),
                (55270000, 25270000),
                (74730000, 25270000),
                (74730000, 44730000),
                (68063296, 44730000),
                (68063296, 55270000),
                (74730000, 55270000),
                (74730000, 74730000),
                (55270000, 74730000),
                (55270000, 68063296),
                (44730000, 68063296),
                (44730000, 74730000),
                (25270000, 74730000),
                (25270000, 55270000),
                (31936670, 55270000),
                (31936670, 44730000),
                (25270000, 44730000),
                (25270000, 25270000),
                (44730000, 25270000),
                (44730000, 31936670),
            ]
            .iter()
            .map(|&(x, y)| Point::new(x, y))
            .collect(),
        );
        let clip = Polygon::from_points(vec![
            Point::new(75200000, 45200000),
            Point::new(54800000, 45200000),
            Point::new(54800000, 24800000),
            Point::new(75200000, 24800000),
        ]);
        let result = intersection_pl(&subject, &vec![clip]);
        assert_eq!(result.len(), 1);
    }

    #[test]
    fn clipper_bug_122() {
        let subject = Polyline::from_points(vec![
            Point::new(1975, 1975),
            Point::new(25, 1975),
            Point::new(25, 25),
            Point::new(1975, 25),
            Point::new(1975, 1975),
        ]);
        let clip = vec![
            Polygon::from_points(vec![
                Point::new(2025, 2025),
                Point::new(-25, 2025),
                Point::new(-25, -25),
                Point::new(2025, -25),
            ]),
            Polygon::from_points(vec![
                Point::new(525, 525),
                Point::new(525, 1475),
                Point::new(1475, 1475),
                Point::new(1475, 525),
            ]),
        ];
        let result = intersection_pl(&vec![subject], &clip);
        assert_eq!(result.len(), 1);
        assert_eq!(result[0].points.len(), 5);
    }

    #[test]
    fn clipper_bug_126() {
        let subject = Polyline::from_points(vec![
            Point::new(200000, 19799999),
            Point::new(200000, 200000),
            Point::new(24304692, 200000),
            Point::new(15102879, 17506106),
            Point::new(13883200, 19799999),
            Point::new(200000, 19799999),
        ]);
        let clip = Polygon::from_points(vec![
            Point::new(15257205, 18493894),
            Point::new(14350057, 20200000),
            Point::new(-200000, 20200000),
            Point::new(-200000, -200000),
            Point::new(25196917, -200000),
        ]);
        let result = intersection_pl(&subject, &vec![clip]);
        assert_eq!(result.len(), 1);
        assert!(approx_eq(result[0].length(), subject.length()));
    }

    // -- SCENARIO("Various Clipper operations - t/clipper.t") ------------

    #[test]
    fn intersection_ex_preserves_the_hole() {
        let sq = poly(&[(10, 10), (20, 10), (20, 20), (10, 20)]);
        let sq2 = poly(&[(5, 12), (25, 12), (25, 18), (5, 18)]);
        let hole = poly(&[(14, 14), (14, 16), (16, 16), (16, 14)]);
        let intersection = intersection_ex(&vec![sq, hole], &vec![sq2], ApplySafetyOffset::No);
        let expected = ExPolygon::from_contour_and_hole(
            poly(&[(20, 18), (10, 18), (10, 12), (20, 12)]),
            poly(&[(14, 16), (16, 16), (16, 14), (14, 14)]),
        );
        assert_eq!(intersection.len(), 1);
        assert!(approx_eq(intersection[0].area(), expected.area()));
    }

    #[test]
    fn union_ex_of_two_ccw_and_one_cw_has_no_holes() {
        let sq = poly(&[(0, 0), (40, 0), (40, 40), (0, 40)]);
        let sq2 = poly(&[(10, 10), (30, 10), (30, 30), (10, 30)]);
        let hole = poly(&[(15, 15), (15, 25), (25, 25), (25, 15)]);
        let u = union_ex(&vec![sq, sq2, hole]);
        assert_eq!(u.len(), 1);
        assert_eq!(
            u[0],
            ExPolygon::from_contour(poly(&[(40, 40), (0, 40), (0, 0), (40, 0)]))
        );
    }

    #[test]
    fn diff_ex_of_a_cw_from_two_ccw_has_one_hole() {
        let sq = poly(&[(0, 0), (40, 0), (40, 40), (0, 40)]);
        let sq2 = poly(&[(10, 10), (30, 10), (30, 30), (10, 30)]);
        let hole = poly(&[(15, 15), (15, 25), (25, 25), (25, 15)]);
        let d = diff_ex(&vec![sq, sq2], &vec![hole], ApplySafetyOffset::No);
        let expected = ExPolygon::from_contour_and_hole(
            poly(&[(40, 40), (0, 40), (0, 0), (40, 0)]),
            poly(&[(15, 25), (25, 25), (25, 15), (15, 15)]),
        );
        assert_eq!(d.len(), 1);
        assert!(approx_eq(d[0].area(), expected.area()));
    }

    #[test]
    fn no_op_diff_pl_returns_the_input() {
        let sq = poly(&[(10, 10), (20, 10), (20, 20), (10, 20)]);
        let square_pl = sq.split_at_first_point();
        let res = diff_pl(&vec![square_pl.clone()], &Polygons::new());
        assert_eq!(res.len(), 1);
        assert_eq!(res[0].points.len(), square_pl.points.len());
    }

    // -- TEST_CASE("Traversing Clipper PolyTree") ------------------------

    fn count_polys(expolys: &[ExPolygon]) -> usize {
        expolys.iter().map(|ep| ep.holes.len() + 1).sum()
    }

    #[test]
    fn traversing_clipper_polytree() {
        let unit = scaled(1.0);
        let unitbox = Polygon::from_points(vec![
            Point::new(0, 0),
            Point::new(unit, 0),
            Point::new(unit, unit),
            Point::new(0, unit),
        ]);

        let mut box_frame = unitbox.clone();
        box_frame.scale_xy(20.0, 10.0);

        let mut hole_left = unitbox.clone();
        hole_left.scale(8.0);
        hole_left.translate(Point::new(unit, unit));
        hole_left.reverse();

        let mut hole_right = hole_left.clone();
        hole_right.translate(Point::new(unit * 10, 0));

        let mut inner_left = unitbox.clone();
        inner_left.scale(4.0);
        inner_left.translate(Point::new(unit * 3, unit * 3));

        let mut inner_right = inner_left.clone();
        inner_right.translate(Point::new(unit * 10, 0));

        let reference = union_(&vec![
            box_frame.clone(),
            hole_left.clone(),
            hole_right.clone(),
            inner_left.clone(),
            inner_right.clone(),
        ]);

        let tree = union_pt(&reference);
        let area_sum =
            box_frame.area() + hole_left.area() + hole_right.area() + inner_left.area() + inner_right.area();
        assert!(area_sum > 0.0);

        let first = tree.get_first().expect("non empty polytree");

        // Traverse into Polygons.
        let mut output = Polygons::new();
        traverse_pt_polygons(first, &mut output);
        let sum: f64 = output.iter().map(|p| p.area()).sum();
        assert!(approx_eq(sum, area_sum), "{sum} vs {area_sum}");
        assert_eq!(output.len(), reference.len());

        // Traverse into ExPolygons.
        let mut output_ex = ExPolygons::new();
        traverse_pt_expolygons(first, &mut output_ex);
        let sum: f64 = output_ex.iter().map(|p| p.area()).sum();
        assert!(approx_eq(sum, area_sum), "{sum} vs {area_sum}");
        assert_eq!(count_polys(&output_ex), reference.len());
    }
}

/// Tests ported from `tests/libslic3r/test_clipper_offset.cpp`
/// (`SCENARIO("Constant offset")`). All coordinates are already scaled upstream.
#[cfg(test)]
mod upstream_clipper_offset_tests {
    use super::*;

    const S: CoordT = 1_000_000;

    fn approx_eq(a: f64, b: f64) -> bool {
        (a - b).abs() <= 1e-5 * f64::max(a.abs(), b.abs()).max(1.0)
    }

    fn box20mm() -> ExPolygon {
        ExPolygon::from_contour(Polygon::from_points(vec![
            Point::new(0, 0),
            Point::new(20 * S, 0),
            Point::new(20 * S, 20 * S),
            Point::new(0, 20 * S),
        ]))
    }

    fn box20mm_with_hole() -> ExPolygon {
        ExPolygon::from_contour_and_hole(
            box20mm().contour,
            Polygon::from_points(vec![
                Point::new(5 * S, 5 * S),
                Point::new(5 * S, 15 * S),
                Point::new(15 * S, 15 * S),
                Point::new(15 * S, 5 * S),
            ]),
        )
    }

    const MITERS: [f64; 3] = [2.0, 1.5, 1.2];

    #[test]
    fn constant_offset_of_a_20mm_box() {
        let sq = box20mm();
        for miter in MITERS {
            let output = offset_jt(&sq, S as f32, JoinType::Miter, miter);
            assert_eq!(output.len(), 1);
            assert!(approx_eq(output[0].area(), 22.0 * 22.0 * (S * S) as f64));

            let output = offset_jt(&sq, -(S as f32), JoinType::Miter, miter);
            assert_eq!(output.len(), 1);
            assert!(approx_eq(output[0].area(), 18.0 * 18.0 * (S * S) as f64));
        }
    }

    #[test]
    fn variable_offset_of_a_20mm_box() {
        let sq = box20mm();
        let deltas_plus = vec![vec![S as f32; sq.contour.points.len()]];
        let deltas_minus = vec![vec![-(S as f32); sq.contour.points.len()]];
        for miter in MITERS {
            let output = variable_offset_outer(&sq, &deltas_plus, miter);
            assert_eq!(output.len(), 1);
            assert!(approx_eq(output[0].area(), 22.0 * 22.0 * (S * S) as f64));

            let output = variable_offset_inner(&sq, &deltas_minus, miter);
            assert_eq!(output.len(), 1);
            assert!(approx_eq(output[0].area(), 18.0 * 18.0 * (S * S) as f64));
        }
    }

    #[test]
    fn constant_offset_of_a_20mm_box_with_a_10mm_hole() {
        let ex = box20mm_with_hole();
        for miter in MITERS {
            let output = offset_ex_jt(&ex, S as f32, JoinType::Miter, miter);
            assert_eq!(output.len(), 1);
            assert!(approx_eq(
                output[0].area(),
                (22.0 * 22.0 - 8.0 * 8.0) * (S * S) as f64
            ));

            let output = offset_ex_jt(&ex, -(S as f32), JoinType::Miter, miter);
            assert_eq!(output.len(), 1);
            assert!(approx_eq(
                output[0].area(),
                (18.0 * 18.0 - 12.0 * 12.0) * (S * S) as f64
            ));
        }
    }

    #[test]
    fn variable_offset_of_a_20mm_box_with_a_10mm_hole() {
        let ex = box20mm_with_hole();
        let n = ex.contour.points.len();
        let deltas_plus = vec![vec![S as f32; n], vec![S as f32; n]];
        let deltas_minus = vec![vec![-(S as f32); n], vec![-(S as f32); n]];
        for miter in MITERS {
            let output = variable_offset_outer_ex(&ex, &deltas_plus, miter);
            assert_eq!(output.len(), 1);
            assert!(approx_eq(
                output[0].area(),
                (22.0 * 22.0 - 8.0 * 8.0) * (S * S) as f64
            ));

            let output = variable_offset_inner_ex(&ex, &deltas_minus, miter);
            assert_eq!(output.len(), 1);
            assert!(approx_eq(
                output[0].area(),
                (18.0 * 18.0 - 12.0 * 12.0) * (S * S) as f64
            ));
        }
    }

    /// The 20 mm right angle triangle. Upstream loops over three miter limits but
    /// passes the constant 2.0 to both `offset()` and `variable_offset_outer()`,
    /// so the loop variable is unused; preserved here.
    #[test]
    fn offset_of_a_20mm_right_angle_triangle() {
        let triangle = ExPolygon::from_contour(Polygon::from_points(vec![
            Point::new(0, 0),
            Point::new(20 * S, 0),
            Point::new(0, 20 * S),
        ]));
        let offset_mm = 1.0f64;
        // Angle of the sharp corner bisector.
        let angle_bisector = std::f64::consts::PI / 8.0;
        // Area tapered by mitering one sharp corner.
        let area_tapered = (offset_mm * (1.0 / angle_bisector.sin() - 1.0)).powi(2) * angle_bisector.tan();
        let l_side = 20.0 + offset_mm * (1.0 + 1.0 / angle_bisector.tan());
        let area_offsetted = (0.5 * l_side * l_side - 2.0 * area_tapered) * (S * S) as f64;

        for _miter in MITERS {
            let output = offset_jt(&triangle, (offset_mm * S as f64) as f32, JoinType::Miter, 2.0);
            assert_eq!(output.len(), 1);
            assert!(
                approx_eq(output[0].area(), area_offsetted),
                "{} vs {area_offsetted}",
                output[0].area()
            );
        }

        let deltas = vec![vec![S as f32; triangle.contour.points.len()]];
        for _miter in MITERS {
            let output = variable_offset_outer(&triangle, &deltas, 2.0);
            assert_eq!(output.len(), 1);
            assert!(
                approx_eq(output[0].area(), area_offsetted),
                "{} vs {area_offsetted}",
                output[0].area()
            );
        }
    }
}
