//! Port of the `ClipperBase` / `Clipper` classes of deps_src/clipper/clipper.{hpp,cpp}
//! (OrcaSlicer v2.3.2), i.e. the Vatti scan-beam polygon clipper.
//!
//! Upstream links `TEdge`, `OutPt` and `OutRec` records with raw pointers. Here every
//! record lives in an arena (`Vec`) owned by the [`Clipper`] and links are indices
//! (`Option<usize>` where upstream may hold a null pointer). Algorithm, iteration
//! order, rounding and tolerance constants are preserved verbatim.

use std::collections::BinaryHeap;

use crate::int_point::{round, CInt, ClipperPoint, IntRect, HI_RANGE, LO_RANGE};
use crate::poly_tree::{PolyNode, PolyTree};
use crate::{ClipType, ClipperError, Path, Paths, PolyFillType, PolyType};

/// `ioReverseSolution` init option flag.
pub const IO_REVERSE_SOLUTION: u32 = 1;
/// `ioStrictlySimple` init option flag.
pub const IO_STRICTLY_SIMPLE: u32 = 2;
/// `ioPreserveCollinear` init option flag.
pub const IO_PRESERVE_COLLINEAR: u32 = 4;

/// Slope value marking a horizontal edge (`HORIZONTAL` upstream).
const HORIZONTAL: f64 = -1.0e40;
/// Edge not currently 'owning' a solution (`Unassigned` upstream).
const UNASSIGNED: i32 = -1;
/// Edge that would otherwise close a path (`Skip` upstream).
const SKIP: i32 = -2;

/// Callback invoked at intersection points to fill in the `z` payload
/// (`ZFillCallback` upstream): `(e1bot, e1top, e2bot, e2top, &mut pt)`.
pub type ZFillCallback<'z, P> = Box<dyn FnMut(&P, &P, &P, &P, &mut P) + 'z>;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum EdgeSide {
    Left,
    Right,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Direction {
    RightToLeft,
    LeftToRight,
}

/// `TEdge` upstream.
#[derive(Clone, Debug)]
struct TEdge<P> {
    /// Bottom point of this edge (with maximum Y).
    bot: P,
    /// Current position.
    curr: P,
    /// Top point of this edge (with minimum Y).
    top: P,
    /// Slope (dx/dy). For horizontal edges the slope is set to `HORIZONTAL`.
    dx: f64,
    poly_typ: PolyType,
    side: EdgeSide,
    /// Winding number delta: 1 or -1 depending on winding direction, 0 for open
    /// paths and flat closed paths.
    wind_delta: i32,
    wind_cnt: i32,
    /// Winding count of the opposite polytype.
    wind_cnt2: i32,
    out_idx: i32,
    /// Next edge in the input path.
    next: usize,
    /// Previous edge in the input path.
    prev: usize,
    /// Next edge in the Local Minima List chain.
    next_in_lml: Option<usize>,
    next_in_ael: Option<usize>,
    prev_in_ael: Option<usize>,
    next_in_sel: Option<usize>,
    prev_in_sel: Option<usize>,
}

impl<P: ClipperPoint> TEdge<P> {
    /// `InitEdge()` upstream: zero-initialised, then `Next`, `Prev`, `Curr` and
    /// `OutIdx = Unassigned` set.
    fn init(next: usize, prev: usize, pt: P) -> Self {
        Self {
            bot: P::default(),
            curr: pt,
            top: P::default(),
            dx: 0.0,
            poly_typ: PolyType::Subject,
            side: EdgeSide::Left,
            wind_delta: 0,
            wind_cnt: 0,
            wind_cnt2: 0,
            out_idx: UNASSIGNED,
            next,
            prev,
            next_in_lml: None,
            next_in_ael: None,
            prev_in_ael: None,
            next_in_sel: None,
            prev_in_sel: None,
        }
    }
}

/// `IntersectNode` upstream.
#[derive(Clone, Copy, Debug)]
struct IntersectNode<P> {
    edge1: usize,
    edge2: usize,
    pt: P,
}

/// `LocalMinimum` upstream.
#[derive(Clone, Copy, Debug)]
struct LocalMinimum {
    y: CInt,
    left_bound: Option<usize>,
    right_bound: Option<usize>,
}

/// `OutPt` upstream: point of an output polygon, a doubly linked ring.
#[derive(Clone, Copy, Debug)]
pub(crate) struct OutPt<P> {
    pub(crate) idx: usize,
    pub(crate) pt: P,
    pub(crate) next: usize,
    pub(crate) prev: usize,
}

/// `OutRec` upstream: output polygon.
#[derive(Clone, Copy, Debug)]
struct OutRec {
    idx: usize,
    is_hole: bool,
    is_open: bool,
    /// The 'FirstLeft' field points to another OutRec that contains or is the
    /// 'parent' of OutRec. It is 'first left' because the ActiveEdgeList (AEL) is
    /// parsed left from the current edge (owning OutRec) until the owner OutRec
    /// is found. This field simplifies sorting the polygons into a tree structure
    /// which reflects the parent/child relationships of all polygons.
    first_left: Option<usize>,
    /// Used only by `build_result2()`.
    poly_nd: Option<usize>,
    /// Linked ring of output points.
    pts: Option<usize>,
    bottom_pt: Option<usize>,
}

/// `Join` upstream.
#[derive(Clone, Copy, Debug)]
struct Join<P> {
    out_pt1: usize,
    out_pt2: usize,
    off_pt: P,
}

/// A `Join` with a null `OutPt2` as stored in `m_GhostJoins` upstream.
#[derive(Clone, Copy, Debug)]
struct GhostJoin<P> {
    out_pt1: usize,
    off_pt: P,
}

// ---------------------------------------------------------------------------
// Free helper functions operating on points / edges
// ---------------------------------------------------------------------------

/// `SlopesEqual(dx1, dy1, dx2, dy2, UseFullInt64Range)` upstream.
///
/// With the full range enabled upstream evaluates the sign of the 2x2 determinant
/// with a 31-bit filter falling back to `Int128`; the result is the exact sign,
/// which is what the `i128` product below computes directly.
#[inline]
fn slopes_equal4(dx1: CInt, dy1: CInt, dx2: CInt, dy2: CInt, use_full_range: bool) -> bool {
    if use_full_range {
        (dx1 as i128) * (dy2 as i128) == (dy1 as i128) * (dx2 as i128)
    } else {
        dy1.wrapping_mul(dx2) == dx1.wrapping_mul(dy2)
    }
}

#[inline]
fn slopes_equal_edges<P: ClipperPoint>(e1: &TEdge<P>, e2: &TEdge<P>, use_full_range: bool) -> bool {
    slopes_equal4(
        e1.top.x().wrapping_sub(e1.bot.x()),
        e1.top.y().wrapping_sub(e1.bot.y()),
        e2.top.x().wrapping_sub(e2.bot.x()),
        e2.top.y().wrapping_sub(e2.bot.y()),
        use_full_range,
    )
}

#[inline]
pub(crate) fn slopes_equal3<P: ClipperPoint>(pt1: &P, pt2: &P, pt3: &P, use_full_range: bool) -> bool {
    slopes_equal4(
        pt1.x().wrapping_sub(pt2.x()),
        pt1.y().wrapping_sub(pt2.y()),
        pt2.x().wrapping_sub(pt3.x()),
        pt2.y().wrapping_sub(pt3.y()),
        use_full_range,
    )
}

#[inline]
fn slopes_equal_pts4<P: ClipperPoint>(pt1: &P, pt2: &P, pt3: &P, pt4: &P, use_full_range: bool) -> bool {
    slopes_equal4(
        pt1.x().wrapping_sub(pt2.x()),
        pt1.y().wrapping_sub(pt2.y()),
        pt3.x().wrapping_sub(pt4.x()),
        pt3.y().wrapping_sub(pt4.y()),
        use_full_range,
    )
}

#[inline]
fn is_horizontal<P>(e: &TEdge<P>) -> bool {
    e.dx == HORIZONTAL
}

#[inline]
fn get_dx<P: ClipperPoint>(pt1: &P, pt2: &P) -> f64 {
    if pt1.y() == pt2.y() {
        HORIZONTAL
    } else {
        (pt2.x().wrapping_sub(pt1.x())) as f64 / (pt2.y().wrapping_sub(pt1.y())) as f64
    }
}

#[inline]
fn top_x<P: ClipperPoint>(edge: &TEdge<P>, current_y: CInt) -> CInt {
    if current_y == edge.top.y() {
        edge.top.x()
    } else {
        edge.bot
            .x()
            .wrapping_add(round(edge.dx * (current_y.wrapping_sub(edge.bot.y())) as f64))
    }
}

/// `IntersectPoint()` upstream.
fn intersect_point<P: ClipperPoint>(edge1: &TEdge<P>, edge2: &TEdge<P>) -> P {
    let mut ip = P::default();
    ip.set_z(0);

    if edge1.dx == edge2.dx {
        ip.set_y(edge1.curr.y());
        ip.set_x(top_x(edge1, ip.y()));
        return ip;
    }

    let mut y: i64;
    if edge1.dx == 0.0 {
        ip.set_x(edge1.bot.x());
        y = if is_horizontal(edge2) {
            edge2.bot.y()
        } else {
            round(ip.x() as f64 / edge2.dx + edge2.bot.y() as f64 - (edge2.bot.x() as f64 / edge2.dx))
        };
    } else if edge2.dx == 0.0 {
        ip.set_x(edge2.bot.x());
        y = if is_horizontal(edge1) {
            edge1.bot.y()
        } else {
            round(ip.x() as f64 / edge1.dx + edge1.bot.y() as f64 - (edge1.bot.x() as f64 / edge1.dx))
        };
    } else {
        let b1 = edge1.bot.x() as f64 - edge1.bot.y() as f64 * edge1.dx;
        let b2 = edge2.bot.x() as f64 - edge2.bot.y() as f64 * edge2.dx;
        let q = (b2 - b1) / (edge1.dx - edge2.dx);
        y = round(q);
        ip.set_x(if edge1.dx.abs() < edge2.dx.abs() {
            round(edge1.dx * q + b1)
        } else {
            round(edge2.dx * q + b2)
        });
    }

    ip.set_y(y);
    if y < edge1.top.y() || y < edge2.top.y() {
        ip.set_y(if edge1.top.y() > edge2.top.y() {
            edge1.top.y()
        } else {
            edge2.top.y()
        });
        y = ip.y();
        ip.set_x(top_x(
            if edge1.dx.abs() < edge2.dx.abs() {
                edge1
            } else {
                edge2
            },
            ip.y(),
        ));
    }
    // finally, don't allow 'ip' to be BELOW curr.y() (ie bottom of scanbeam) ...
    if y > edge1.curr.y() {
        ip.set_y(edge1.curr.y());
        // use the more vertical edge to derive X ...
        ip.set_x(top_x(
            if edge1.dx.abs() > edge2.dx.abs() {
                edge2
            } else {
                edge1
            },
            ip.y(),
        ));
    }
    ip
}

/// `Pt2IsBetweenPt1AndPt3()` upstream.
pub(crate) fn pt2_is_between_pt1_and_pt3<P: ClipperPoint>(pt1: &P, pt2: &P, pt3: &P) -> bool {
    if pt1.eq_xy(pt3) || pt1.eq_xy(pt2) || pt3.eq_xy(pt2) {
        false
    } else if pt1.x() != pt3.x() {
        (pt2.x() > pt1.x()) == (pt2.x() < pt3.x())
    } else {
        (pt2.y() > pt1.y()) == (pt2.y() < pt3.y())
    }
}

/// `HorzSegmentsOverlap()` upstream.
fn horz_segments_overlap(mut seg1a: CInt, mut seg1b: CInt, mut seg2a: CInt, mut seg2b: CInt) -> bool {
    if seg1a > seg1b {
        std::mem::swap(&mut seg1a, &mut seg1b);
    }
    if seg2a > seg2b {
        std::mem::swap(&mut seg2a, &mut seg2b);
    }
    (seg1a < seg2b) && (seg2a < seg1b)
}

/// `GetOverlap()` upstream.
fn get_overlap(a1: CInt, a2: CInt, b1: CInt, b2: CInt) -> (bool, CInt, CInt) {
    let (left, right) = if a1 < a2 {
        if b1 < b2 {
            (a1.max(b1), a2.min(b2))
        } else {
            (a1.max(b2), a2.min(b1))
        }
    } else if b1 < b2 {
        (a2.max(b1), a1.min(b2))
    } else {
        (a2.max(b2), a1.min(b1))
    };
    (left < right, left, right)
}

/// `RangeTest()` upstream: verify the scale of the input polygon coordinates.
#[inline]
fn range_test<P: ClipperPoint>(pt: &P, use_full_range: &mut bool) -> Result<(), ClipperError> {
    if *use_full_range {
        if pt.x() > HI_RANGE || pt.y() > HI_RANGE || -pt.x() > HI_RANGE || -pt.y() > HI_RANGE {
            return Err(ClipperError::CoordinateOutsideAllowedRange);
        }
    } else if pt.x() > LO_RANGE || pt.y() > LO_RANGE || -pt.x() > LO_RANGE || -pt.y() > LO_RANGE {
        *use_full_range = true;
        return range_test(pt, use_full_range);
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// Clipper
// ---------------------------------------------------------------------------

/// `ClipperBase` + `Clipper` upstream (the base class is never instantiated on its
/// own, so both are folded into one struct here).
///
/// The `'z` lifetime bounds the optional Z-fill callback; for the plain 2-D flavour
/// it is simply `'static`.
pub struct Clipper<'z, P: ClipperPoint> {
    // --- ClipperBase ---
    /// Local minima (Y, left edge, right edge), sorted by ascending Y after `reset()`.
    minima_list: Vec<LocalMinimum>,
    /// True if the input polygons have abs values higher than `LO_RANGE`, but lower
    /// than `HI_RANGE`.
    use_full_range: bool,
    /// Edge arena (all input paths).
    edges: Vec<TEdge<P>>,
    /// Don't remove intermediate vertices of a collinear sequence of points.
    preserve_collinear: bool,
    /// Is any of the paths inserted by `add_path()` or `add_paths()` open?
    has_open_paths: bool,

    // --- Clipper ---
    poly_outs: Vec<OutRec>,
    out_pts: Vec<OutPt<P>>,
    /// Head of the list of released output points (linked through `next`).
    out_pts_free: Option<usize>,
    joins: Vec<Join<P>>,
    ghost_joins: Vec<GhostJoin<P>>,
    intersect_list: Vec<IntersectNode<P>>,
    clip_type: ClipType,
    /// A priority queue (a binary heap) of Y coordinates.
    scanbeam: BinaryHeap<CInt>,
    /// Maxima are collected by `process_edges_at_top_of_scanbeam()`, consumed by
    /// `process_horizontal()`.
    maxima: Vec<CInt>,
    active_edges: Option<usize>,
    sorted_edges: Option<usize>,
    clip_fill_type: PolyFillType,
    subj_fill_type: PolyFillType,
    reverse_output: bool,
    /// Does the result go to a PolyTree or Paths?
    using_poly_tree: bool,
    strict_simple: bool,
    z_fill: Option<ZFillCallback<'z, P>>,
}

impl<P: ClipperPoint> Default for Clipper<'_, P> {
    fn default() -> Self {
        Self::new()
    }
}

impl<'z, P: ClipperPoint> Clipper<'z, P> {
    /// `Clipper(int initOptions = 0)`.
    pub fn new() -> Self {
        Self::with_init_options(0)
    }

    /// `Clipper(int initOptions)` with a combination of [`IO_REVERSE_SOLUTION`],
    /// [`IO_STRICTLY_SIMPLE`] and [`IO_PRESERVE_COLLINEAR`].
    pub fn with_init_options(init_options: u32) -> Self {
        Self {
            minima_list: Vec::new(),
            use_full_range: false,
            edges: Vec::new(),
            preserve_collinear: (init_options & IO_PRESERVE_COLLINEAR) != 0,
            has_open_paths: false,
            poly_outs: Vec::new(),
            out_pts: Vec::new(),
            out_pts_free: None,
            joins: Vec::new(),
            ghost_joins: Vec::new(),
            intersect_list: Vec::new(),
            clip_type: ClipType::Intersection,
            scanbeam: BinaryHeap::new(),
            maxima: Vec::new(),
            active_edges: None,
            sorted_edges: None,
            clip_fill_type: PolyFillType::EvenOdd,
            subj_fill_type: PolyFillType::EvenOdd,
            reverse_output: (init_options & IO_REVERSE_SOLUTION) != 0,
            using_poly_tree: false,
            strict_simple: (init_options & IO_STRICTLY_SIMPLE) != 0,
            z_fill: None,
        }
    }

    // ----- properties -----

    /// `ClipperBase::PreserveCollinear()` getter. By default, when three or more
    /// vertices are collinear in input polygons (subject or clip), the Clipper
    /// object removes the 'inner' vertices before clipping. When enabled the
    /// PreserveCollinear property prevents this default behavior to allow these
    /// inner vertices to appear in the solution.
    pub fn preserve_collinear(&self) -> bool {
        self.preserve_collinear
    }
    /// `ClipperBase::PreserveCollinear(bool)` setter.
    pub fn set_preserve_collinear(&mut self, value: bool) {
        self.preserve_collinear = value;
    }
    /// `Clipper::ReverseSolution()` getter.
    pub fn reverse_solution(&self) -> bool {
        self.reverse_output
    }
    /// `Clipper::ReverseSolution(bool)` setter.
    pub fn set_reverse_solution(&mut self, value: bool) {
        self.reverse_output = value;
    }
    /// `Clipper::StrictlySimple()` getter.
    pub fn strictly_simple(&self) -> bool {
        self.strict_simple
    }
    /// `Clipper::StrictlySimple(bool)` setter.
    pub fn set_strictly_simple(&mut self, value: bool) {
        self.strict_simple = value;
    }
    /// `Clipper::ZFillFunction()`: set the callback function for z value filling on
    /// intersections (otherwise Z is 0). Only meaningful for point types with
    /// `HAS_Z == true`; it is never invoked otherwise.
    pub fn set_z_fill_function<F>(&mut self, f: F)
    where
        F: FnMut(&P, &P, &P, &P, &mut P) + 'z,
    {
        self.z_fill = Some(Box::new(f));
    }
    /// Remove a previously set Z-fill callback.
    pub fn clear_z_fill_function(&mut self) {
        self.z_fill = None;
    }

    /// `Clipper::Clear()`.
    pub fn clear(&mut self) {
        // ClipperBase::Clear()
        self.minima_list.clear();
        self.edges.clear();
        self.use_full_range = false;
        self.has_open_paths = false;
        self.dispose_all_out_recs();
    }

    // ----- ClipperBase: adding paths -----

    /// `ClipperBase::AddPath()`. Returns `Ok(false)` if the path was degenerate and
    /// contributed no edges.
    pub fn add_path(&mut self, pg: &[P], poly_typ: PolyType, closed: bool) -> Result<bool, ClipperError> {
        // Remove duplicate end point from a closed input path.
        // Remove duplicate points from the end of the input path.
        let mut high_i = pg.len() as isize - 1;
        if closed {
            while high_i > 0 && pg[high_i as usize].eq_xy(&pg[0]) {
                high_i -= 1;
            }
        }
        while high_i > 0 && pg[high_i as usize].eq_xy(&pg[high_i as usize - 1]) {
            high_i -= 1;
        }
        if (closed && high_i < 2) || (!closed && high_i < 1) {
            return Ok(false);
        }
        let high_i = high_i as usize;
        // Allocate a new edge array.
        let base = self.edges.len();
        self.edges
            .resize_with(base + high_i + 1, || TEdge::init(0, 0, P::default()));
        // Fill in the edge array.
        let result = self.add_path_internal(pg, high_i, poly_typ, closed, base);
        match result {
            Ok(true) => Ok(true),
            other => {
                // Failure: discard the edge array.
                self.edges.truncate(base);
                other
            }
        }
    }

    /// `ClipperBase::AddPaths()`. Accepts anything iterable over path-like items
    /// (`&Paths<P>`, `&[Path<P>]`, an iterator of `&[P]`, ...); the iterator is
    /// walked more than once, hence the `Clone` bound.
    pub fn add_paths<I>(&mut self, paths: I, poly_typ: PolyType, closed: bool) -> Result<bool, ClipperError>
    where
        I: IntoIterator,
        I::Item: AsRef<[P]>,
        I::IntoIter: Clone,
    {
        let iter = paths.into_iter();
        let num_paths = iter.clone().count();
        if num_paths == 0 {
            return Ok(false);
        }
        if num_paths == 1 {
            let first = iter.clone().next().expect("one path");
            return self.add_path(first.as_ref(), poly_typ, closed);
        }

        let mut num_edges: Vec<usize> = Vec::with_capacity(num_paths);
        let mut num_edges_total = 0usize;
        for pg in iter.clone() {
            let pg = pg.as_ref();
            // Remove duplicate end point from a closed input path.
            // Remove duplicate points from the end of the input path.
            let mut high_i = pg.len() as isize - 1;
            if closed {
                while high_i > 0 && pg[high_i as usize].eq_xy(&pg[0]) {
                    high_i -= 1;
                }
            }
            while high_i > 0 && pg[high_i as usize].eq_xy(&pg[high_i as usize - 1]) {
                high_i -= 1;
            }
            if (closed && high_i < 2) || (!closed && high_i < 1) {
                high_i = -1;
            }
            num_edges.push((high_i + 1) as usize);
            num_edges_total += (high_i + 1) as usize;
        }
        if num_edges_total == 0 {
            return Ok(false);
        }

        // Fill in the edge array.
        let mut result = false;
        for (pg, &n) in iter.zip(num_edges.iter()) {
            let pg = pg.as_ref();
            if n != 0 && !pg.is_empty() {
                let base = self.edges.len();
                self.edges
                    .resize_with(base + n, || TEdge::init(0, 0, P::default()));
                match self.add_path_internal(pg, n - 1, poly_typ, closed, base) {
                    Ok(true) => result = true,
                    Ok(false) => self.edges.truncate(base),
                    Err(e) => {
                        self.edges.truncate(base);
                        return Err(e);
                    }
                }
            }
        }
        Ok(result)
    }

    /// `ClipperBase::AddPathInternal()`. `base` is the index of the first of the
    /// `high_i + 1` pre-allocated edges in `self.edges`.
    fn add_path_internal(
        &mut self,
        pg: &[P],
        high_i: usize,
        poly_typ: PolyType,
        closed: bool,
        base: usize,
    ) -> Result<bool, ClipperError> {
        // use_lines is defined upstream.
        if !closed && poly_typ == PolyType::Clip {
            return Err(ClipperError::OpenPathsMustBeSubject);
        }
        debug_assert!(high_i < pg.len());

        // 1. Basic (first) edge initialization ...
        let ed = |i: usize| base + i;
        self.edges[ed(1)].curr = pg[1];
        range_test(&pg[0], &mut self.use_full_range)?;
        range_test(&pg[high_i], &mut self.use_full_range)?;
        self.edges[ed(0)] = TEdge::init(ed(1), ed(high_i), pg[0]);
        self.edges[ed(high_i)] = TEdge::init(ed(0), ed(high_i - 1), pg[high_i]);
        let mut i = high_i - 1;
        while i >= 1 {
            range_test(&pg[i], &mut self.use_full_range)?;
            self.edges[ed(i)] = TEdge::init(ed(i + 1), ed(i - 1), pg[i]);
            i -= 1;
        }
        let mut e_start = ed(0);

        // 2. Remove duplicate vertices, and (when closed) collinear edges ...
        let mut e = e_start;
        let mut e_loop_stop = e_start;
        loop {
            // nb: allows matching start and end points when not Closed ...
            let e_next = self.edges[e].next;
            if self.edges[e].curr.eq_xy(&self.edges[e_next].curr) && (closed || e_next != e_start) {
                if e == e_next {
                    break;
                }
                if e == e_start {
                    e_start = e_next;
                }
                e = self.remove_edge(e);
                e_loop_stop = e;
                continue;
            }
            let e_prev = self.edges[e].prev;
            if e_prev == e_next {
                break; // only two vertices
            } else if closed
                && slopes_equal3(
                    &self.edges[e_prev].curr,
                    &self.edges[e].curr,
                    &self.edges[e_next].curr,
                    self.use_full_range,
                )
                && (!self.preserve_collinear
                    || !pt2_is_between_pt1_and_pt3(
                        &self.edges[e_prev].curr,
                        &self.edges[e].curr,
                        &self.edges[e_next].curr,
                    ))
            {
                // Collinear edges are allowed for open paths but in closed paths
                // the default is to merge adjacent collinear edges into a single edge.
                // However, if the PreserveCollinear property is enabled, only overlapping
                // collinear edges (ie spikes) will be removed from closed paths.
                if e == e_start {
                    e_start = e_next;
                }
                e = self.remove_edge(e);
                e = self.edges[e].prev;
                e_loop_stop = e;
                continue;
            }
            e = self.edges[e].next;
            if e == e_loop_stop || (!closed && self.edges[e].next == e_start) {
                break;
            }
        }

        if (!closed && e == self.edges[e].next) || (closed && self.edges[e].prev == self.edges[e].next) {
            return Ok(false);
        }

        if !closed {
            self.has_open_paths = true;
            let p = self.edges[e_start].prev;
            self.edges[p].out_idx = SKIP;
        }

        // 3. Do second stage of edge initialization ...
        // IsFlat means all vertices have the same Y coordinate.
        let mut is_flat = true;
        e = e_start;
        loop {
            self.init_edge2(e, poly_typ);
            e = self.edges[e].next;
            if is_flat && self.edges[e].curr.y() != self.edges[e_start].curr.y() {
                is_flat = false;
            }
            if e == e_start {
                break;
            }
        }

        // 4. Finally, add edge bounds to LocalMinima list ...

        // Totally flat paths must be handled differently when adding them
        // to LocalMinima list to avoid endless loops etc ...
        if is_flat {
            if closed {
                return Ok(false);
            }
            let p = self.edges[e].prev;
            self.edges[p].out_idx = SKIP;
            let loc_min = LocalMinimum {
                y: self.edges[e].bot.y(),
                left_bound: None,
                right_bound: Some(e),
            };
            self.edges[e].side = EdgeSide::Right;
            self.edges[e].wind_delta = 0;
            loop {
                let p = self.edges[e].prev;
                if self.edges[e].bot.x() != self.edges[p].top.x() {
                    self.reverse_horizontal(e);
                }
                let n = self.edges[e].next;
                if self.edges[n].out_idx == SKIP {
                    break;
                }
                self.edges[e].next_in_lml = Some(n);
                e = n;
            }
            self.minima_list.push(loc_min);
            return Ok(true);
        }

        let mut left_bound_is_forward;
        let mut e_min: Option<usize> = None;

        // workaround to avoid an endless loop in the while loop below when
        // open paths have matching start and end points ...
        {
            let p = self.edges[e].prev;
            if self.edges[p].bot.eq_xy(&self.edges[p].top) {
                e = self.edges[e].next;
            }
        }

        // Find local minima and store them into a Local Minima List.
        // Multiple Local Minima could be created for a single path.
        loop {
            e = self.find_next_loc_min(e);
            if Some(e) == e_min {
                break;
            } else if e_min.is_none() {
                e_min = Some(e);
            }

            // E and E.Prev now share a local minima (left aligned if horizontal).
            // Compare their slopes to find which starts which bound ...
            let e_prev = self.edges[e].prev;
            let mut loc_min = LocalMinimum {
                y: self.edges[e].bot.y(),
                left_bound: None,
                right_bound: None,
            };
            let (lb, rb);
            if self.edges[e].dx < self.edges[e_prev].dx {
                lb = e_prev;
                rb = e;
                left_bound_is_forward = false; // Q.nextInLML = Q.prev
            } else {
                lb = e;
                rb = e_prev;
                left_bound_is_forward = true; // Q.nextInLML = Q.next
            }
            loc_min.left_bound = Some(lb);
            loc_min.right_bound = Some(rb);

            if !closed {
                self.edges[lb].wind_delta = 0;
            } else if self.edges[lb].next == rb {
                self.edges[lb].wind_delta = -1;
            } else {
                self.edges[lb].wind_delta = 1;
            }
            self.edges[rb].wind_delta = -self.edges[lb].wind_delta;

            e = self.process_bound(lb, left_bound_is_forward);
            if self.edges[e].out_idx == SKIP {
                e = self.process_bound(e, left_bound_is_forward);
            }

            let mut e2 = self.process_bound(rb, !left_bound_is_forward);
            if self.edges[e2].out_idx == SKIP {
                e2 = self.process_bound(e2, !left_bound_is_forward);
            }

            if self.edges[lb].out_idx == SKIP {
                loc_min.left_bound = None;
            } else if self.edges[rb].out_idx == SKIP {
                loc_min.right_bound = None;
            }
            self.minima_list.push(loc_min);
            if !left_bound_is_forward {
                e = e2;
            }
        }
        Ok(true)
    }

    /// `InitEdge2()` upstream.
    fn init_edge2(&mut self, e: usize, pt: PolyType) {
        let next = self.edges[e].next;
        let curr = self.edges[e].curr;
        let next_curr = self.edges[next].curr;
        let edge = &mut self.edges[e];
        if curr.y() >= next_curr.y() {
            edge.bot = curr;
            edge.top = next_curr;
        } else {
            edge.top = curr;
            edge.bot = next_curr;
        }
        let dy = edge.top.y().wrapping_sub(edge.bot.y());
        if dy == 0 {
            edge.dx = HORIZONTAL;
        } else {
            edge.dx = (edge.top.x().wrapping_sub(edge.bot.x())) as f64 / dy as f64;
        }
        edge.poly_typ = pt;
    }

    /// `RemoveEdge()` upstream: removes `e` from the double linked list (but without
    /// removing it from memory). Returns the next edge.
    fn remove_edge(&mut self, e: usize) -> usize {
        let (prev, next) = (self.edges[e].prev, self.edges[e].next);
        self.edges[prev].next = next;
        self.edges[next].prev = prev;
        // Upstream nulls e->Prev to flag the edge as removed; nothing reads it afterwards.
        next
    }

    /// `ReverseHorizontal()` upstream: swap horizontal edges' Top and Bottom x's so
    /// they follow the natural progression of the bounds - ie so their xbots will
    /// align with the adjoining lower edge. [Helpful in the ProcessHorizontal() method.]
    fn reverse_horizontal(&mut self, e: usize) {
        let edge = &mut self.edges[e];
        let (tx, bx) = (edge.top.x(), edge.bot.x());
        edge.top.set_x(bx);
        edge.bot.set_x(tx);
        if P::HAS_Z {
            let (tz, bz) = (edge.top.z(), edge.bot.z());
            edge.top.set_z(bz);
            edge.bot.set_z(tz);
        }
    }

    /// `FindNextLocMin()` upstream: find a local minimum edge on the path starting
    /// with `e`.
    fn find_next_loc_min(&self, mut e: usize) -> usize {
        loop {
            loop {
                let p = self.edges[e].prev;
                if self.edges[e].bot.eq_xy(&self.edges[p].bot)
                    && !self.edges[e].curr.eq_xy(&self.edges[e].top)
                {
                    break;
                }
                e = self.edges[e].next;
            }
            let p = self.edges[e].prev;
            if !is_horizontal(&self.edges[e]) && !is_horizontal(&self.edges[p]) {
                break;
            }
            while is_horizontal(&self.edges[self.edges[e].prev]) {
                e = self.edges[e].prev;
            }
            let e2 = e;
            while is_horizontal(&self.edges[e]) {
                e = self.edges[e].next;
            }
            let p = self.edges[e].prev;
            if self.edges[e].top.y() == self.edges[p].bot.y() {
                continue; // ie just an intermediate horz.
            }
            let e2p = self.edges[e2].prev;
            if self.edges[e2p].bot.x() < self.edges[e].bot.x() {
                e = e2;
            }
            break;
        }
        e
    }

    /// `ClipperBase::ProcessBound()` upstream.
    fn process_bound(&mut self, mut e: usize, next_is_forward: bool) -> usize {
        let mut result = e;

        if self.edges[e].out_idx == SKIP {
            // if edges still remain in the current bound beyond the skip edge then
            // create another LocMin and call ProcessBound once more
            if next_is_forward {
                while self.edges[e].top.y() == self.edges[self.edges[e].next].bot.y() {
                    e = self.edges[e].next;
                }
                // don't include top horizontals when parsing a bound a second time,
                // they will be contained in the opposite bound ...
                while e != result && is_horizontal(&self.edges[e]) {
                    e = self.edges[e].prev;
                }
            } else {
                while self.edges[e].top.y() == self.edges[self.edges[e].prev].bot.y() {
                    e = self.edges[e].prev;
                }
                while e != result && is_horizontal(&self.edges[e]) {
                    e = self.edges[e].next;
                }
            }

            if e == result {
                result = if next_is_forward {
                    self.edges[e].next
                } else {
                    self.edges[e].prev
                };
            } else {
                // there are more edges in the bound beyond result starting with E
                e = if next_is_forward {
                    self.edges[result].next
                } else {
                    self.edges[result].prev
                };
                let loc_min = LocalMinimum {
                    y: self.edges[e].bot.y(),
                    left_bound: None,
                    right_bound: Some(e),
                };
                self.edges[e].wind_delta = 0;
                result = self.process_bound(e, next_is_forward);
                self.minima_list.push(loc_min);
            }
            return result;
        }

        if is_horizontal(&self.edges[e]) {
            // We need to be careful with open paths because this may not be a
            // true local minima (ie E may be following a skip edge).
            // Also, consecutive horz. edges may start heading left before going right.
            let e_start = if next_is_forward {
                self.edges[e].prev
            } else {
                self.edges[e].next
            };
            if is_horizontal(&self.edges[e_start]) {
                // ie an adjoining horizontal skip edge
                if self.edges[e_start].bot.x() != self.edges[e].bot.x()
                    && self.edges[e_start].top.x() != self.edges[e].bot.x()
                {
                    self.reverse_horizontal(e);
                }
            } else if self.edges[e_start].bot.x() != self.edges[e].bot.x() {
                self.reverse_horizontal(e);
            }
        }

        let e_start = e;
        if next_is_forward {
            loop {
                let n = self.edges[result].next;
                if self.edges[result].top.y() == self.edges[n].bot.y() && self.edges[n].out_idx != SKIP {
                    result = n;
                } else {
                    break;
                }
            }
            if is_horizontal(&self.edges[result]) && self.edges[self.edges[result].next].out_idx != SKIP {
                // nb: at the top of a bound, horizontals are added to the bound
                // only when the preceding edge attaches to the horizontal's left vertex
                // unless a Skip edge is encountered when that becomes the top divide
                let mut horz = result;
                while is_horizontal(&self.edges[self.edges[horz].prev]) {
                    horz = self.edges[horz].prev;
                }
                let hp = self.edges[horz].prev;
                let rn = self.edges[result].next;
                if self.edges[hp].top.x() > self.edges[rn].top.x() {
                    result = hp;
                }
            }
            while e != result {
                let n = self.edges[e].next;
                self.edges[e].next_in_lml = Some(n);
                let p = self.edges[e].prev;
                if is_horizontal(&self.edges[e])
                    && e != e_start
                    && self.edges[e].bot.x() != self.edges[p].top.x()
                {
                    self.reverse_horizontal(e);
                }
                e = n;
            }
            let p = self.edges[e].prev;
            if is_horizontal(&self.edges[e]) && e != e_start && self.edges[e].bot.x() != self.edges[p].top.x()
            {
                self.reverse_horizontal(e);
            }
            result = self.edges[result].next; // move to the edge just beyond current bound
        } else {
            loop {
                let p = self.edges[result].prev;
                if self.edges[result].top.y() == self.edges[p].bot.y() && self.edges[p].out_idx != SKIP {
                    result = p;
                } else {
                    break;
                }
            }
            if is_horizontal(&self.edges[result]) && self.edges[self.edges[result].prev].out_idx != SKIP {
                let mut horz = result;
                while is_horizontal(&self.edges[self.edges[horz].next]) {
                    horz = self.edges[horz].next;
                }
                let hn = self.edges[horz].next;
                let rp = self.edges[result].prev;
                if self.edges[hn].top.x() == self.edges[rp].top.x()
                    || self.edges[hn].top.x() > self.edges[rp].top.x()
                {
                    result = hn;
                }
            }

            while e != result {
                let p = self.edges[e].prev;
                self.edges[e].next_in_lml = Some(p);
                let n = self.edges[e].next;
                if is_horizontal(&self.edges[e])
                    && e != e_start
                    && self.edges[e].bot.x() != self.edges[n].top.x()
                {
                    self.reverse_horizontal(e);
                }
                e = p;
            }
            let n = self.edges[e].next;
            if is_horizontal(&self.edges[e]) && e != e_start && self.edges[e].bot.x() != self.edges[n].top.x()
            {
                self.reverse_horizontal(e);
            }
            result = self.edges[result].prev; // move to the edge just beyond current bound
        }

        result
    }

    /// `ClipperBase::Reset()`: sort the LML entries, initialize the left / right
    /// bound edges of each Local Minima.
    fn reset_base(&mut self) {
        if self.minima_list.is_empty() {
            return; // ie nothing to process
        }
        // Upstream uses std::sort (unstable); a stable sort is deterministic and
        // agrees with it whenever the Y values are distinct.
        self.minima_list.sort_by_key(|lm| lm.y);

        // reset all edges ...
        for i in 0..self.minima_list.len() {
            let lm = self.minima_list[i];
            if let Some(e) = lm.left_bound {
                let edge = &mut self.edges[e];
                edge.curr = edge.bot;
                edge.side = EdgeSide::Left;
                edge.out_idx = UNASSIGNED;
            }
            if let Some(e) = lm.right_bound {
                let edge = &mut self.edges[e];
                edge.curr = edge.bot;
                edge.side = EdgeSide::Right;
                edge.out_idx = UNASSIGNED;
            }
        }
    }

    /// `ClipperBase::GetBounds()`: get bounds of the edges referenced by the Local
    /// Minima List. Returns (0,0,0,0) for an empty rectangle.
    pub fn get_bounds(&self) -> IntRect {
        let mut result = IntRect::default();
        // Upstream dereferences LeftBound unconditionally (it is only ever called
        // with closed paths); a local minimum without a left bound arises from open
        // paths, in which case the right bound is used instead of a null pointer.
        let bound = |lm: &LocalMinimum| lm.left_bound.or(lm.right_bound);
        let Some(first_lb) = self.minima_list.first().and_then(bound) else {
            return result;
        };
        result.left = self.edges[first_lb].bot.x();
        result.top = self.edges[first_lb].bot.y();
        result.right = self.edges[first_lb].bot.x();
        result.bottom = self.edges[first_lb].bot.y();
        for lm in &self.minima_list {
            let Some(lb) = bound(lm) else {
                continue;
            };
            result.bottom = result.bottom.max(self.edges[lb].bot.y());
            let mut e = lb;
            loop {
                let bottom_e = e;
                while let Some(n) = self.edges[e].next_in_lml {
                    if self.edges[e].bot.x() < result.left {
                        result.left = self.edges[e].bot.x();
                    }
                    if self.edges[e].bot.x() > result.right {
                        result.right = self.edges[e].bot.x();
                    }
                    e = n;
                }
                result.left = result.left.min(self.edges[e].bot.x());
                result.right = result.right.max(self.edges[e].bot.x());
                result.left = result.left.min(self.edges[e].top.x());
                result.right = result.right.max(self.edges[e].top.x());
                result.top = result.top.min(self.edges[e].top.y());
                match lm.right_bound {
                    Some(rb) if bottom_e == lb && rb != lb => e = rb,
                    _ => break,
                }
            }
        }
        result
    }

    // ----- Clipper: execution -----

    /// `Clipper::Reset()`.
    fn reset(&mut self) {
        self.reset_base();
        self.scanbeam = BinaryHeap::new();
        self.maxima.clear();
        self.active_edges = None;
        self.sorted_edges = None;
        for lm in self.minima_list.iter().rev() {
            self.scanbeam.push(lm.y);
        }
    }

    /// `Clipper::Execute(ClipType, Paths&, PolyFillType, PolyFillType)`.
    ///
    /// Returns `Ok(false)` if the clipping failed internally (the solution is then
    /// empty), and `Err` if open paths were added (a `PolyTree` result is required
    /// for open path clipping, see [`Clipper::execute_poly_tree`]).
    pub fn execute(
        &mut self,
        clip_type: ClipType,
        solution: &mut Paths<P>,
        subj_fill_type: PolyFillType,
        clip_fill_type: PolyFillType,
    ) -> Result<bool, ClipperError> {
        if self.has_open_paths {
            return Err(ClipperError::PolyTreeNeededForOpenPaths);
        }
        solution.clear();
        self.subj_fill_type = subj_fill_type;
        self.clip_fill_type = clip_fill_type;
        self.clip_type = clip_type;
        self.using_poly_tree = false;
        let succeeded = self.execute_internal();
        if succeeded {
            self.build_result(solution);
        }
        self.dispose_all_out_recs();
        Ok(succeeded)
    }

    /// `Clipper::Execute(ClipType, PolyTree&, PolyFillType, PolyFillType)`.
    pub fn execute_poly_tree(
        &mut self,
        clip_type: ClipType,
        polytree: &mut PolyTree<P>,
        subj_fill_type: PolyFillType,
        clip_fill_type: PolyFillType,
    ) -> Result<bool, ClipperError> {
        self.subj_fill_type = subj_fill_type;
        self.clip_fill_type = clip_fill_type;
        self.clip_type = clip_type;
        self.using_poly_tree = true;
        let succeeded = self.execute_internal();
        if succeeded {
            self.build_result2(polytree);
        }
        self.dispose_all_out_recs();
        Ok(succeeded)
    }

    /// `Clipper::ExecuteInternal()`.
    fn execute_internal(&mut self) -> bool {
        // The body of the upstream try block; any exception yields `succeeded = false`.
        let succeeded = match self.execute_scanbeams() {
            Ok(true) => true,
            Ok(false) | Err(_) => false,
        };

        if succeeded {
            // fix orientations ...
            for i in 0..self.poly_outs.len() {
                let out_rec = self.poly_outs[i];
                if let Some(pts) = out_rec.pts {
                    if !out_rec.is_open
                        && (out_rec.is_hole ^ self.reverse_output) == (self.area_out_pts(pts) > 0.0)
                    {
                        self.reverse_poly_pt_links(pts);
                    }
                }
            }

            self.join_common_edges();

            // unfortunately FixupOutPolygon() must be done after JoinCommonEdges()
            for i in 0..self.poly_outs.len() {
                if self.poly_outs[i].pts.is_some() {
                    if self.poly_outs[i].is_open {
                        // Removes duplicate points.
                        self.fixup_out_polyline(i);
                    } else {
                        // Removes duplicate points and simplifies consecutive parallel
                        // edges by removing the middle vertex.
                        self.fixup_out_polygon(i);
                    }
                }
            }
            // For each polygon, search for exactly duplicate non-successive points.
            // If such a point is found, the loop is split into two pieces.
            // Search for the duplicate points is O(n^2)!
            if self.strict_simple {
                self.do_simple_polygons();
            }
        }

        self.joins.clear();
        self.ghost_joins.clear();
        succeeded
    }

    /// The scan-beam loop inside the upstream `ExecuteInternal()` try block.
    fn execute_scanbeams(&mut self) -> Result<bool, ClipperError> {
        self.reset();
        if self.minima_list.is_empty() {
            return Ok(true);
        }
        let mut bot_y = self.pop_scanbeam().expect("non-empty scanbeam");
        loop {
            self.insert_local_minima_into_ael(bot_y);
            self.process_horizontals()?;
            self.ghost_joins.clear();
            if self.scanbeam.is_empty() {
                break;
            }
            let top_y = self.pop_scanbeam().expect("non-empty scanbeam");
            if !self.process_intersections(top_y)? {
                return Ok(false);
            }
            self.process_edges_at_top_of_scanbeam(top_y)?;
            bot_y = top_y;
            if self.scanbeam.is_empty() && self.minima_list.is_empty() {
                break;
            }
        }
        Ok(true)
    }

    /// Pop the top Y of the scan beam together with all its duplicates.
    fn pop_scanbeam(&mut self) -> Option<CInt> {
        let y = self.scanbeam.pop()?;
        while self.scanbeam.peek() == Some(&y) {
            self.scanbeam.pop();
        }
        Some(y)
    }

    // ----- OutPt / OutRec memory management -----

    /// `Clipper::AllocateOutPt()`.
    fn allocate_out_pt(&mut self) -> usize {
        if let Some(pt) = self.out_pts_free {
            // Recycle some of the already released points.
            self.out_pts_free = Some(self.out_pts[pt].next);
            // The free list is terminated by a self-link (see dispose_out_pt).
            if self.out_pts_free == Some(pt) {
                self.out_pts_free = None;
            }
            pt
        } else {
            self.out_pts.push(OutPt {
                idx: 0,
                pt: P::default(),
                next: 0,
                prev: 0,
            });
            self.out_pts.len() - 1
        }
    }

    /// `Clipper::DisposeOutPt()`: add the point to the list of free points.
    fn dispose_out_pt(&mut self, pt: usize) {
        // Upstream: pt->Next = m_OutPtsFree; m_OutPtsFree = pt; (null terminated).
        // A null link is represented by a self-link here.
        self.out_pts[pt].next = self.out_pts_free.unwrap_or(pt);
        self.out_pts_free = Some(pt);
    }

    /// `Clipper::DisposeOutPts()`: release a whole ring of points.
    fn dispose_out_pts(&mut self, pp: usize) {
        // Upstream: pp->Prev->Next = m_OutPtsFree; m_OutPtsFree = pp;
        let last = self.out_pts[pp].prev;
        self.out_pts[last].next = self.out_pts_free.unwrap_or(last);
        self.out_pts_free = Some(pp);
    }

    /// `Clipper::DisposeAllOutRecs()`.
    fn dispose_all_out_recs(&mut self) {
        self.out_pts.clear();
        self.out_pts_free = None;
        self.poly_outs.clear();
    }

    /// `Clipper::CreateOutRec()`.
    fn create_out_rec(&mut self) -> usize {
        let idx = self.poly_outs.len();
        self.poly_outs.push(OutRec {
            idx,
            is_hole: false,
            is_open: false,
            first_left: None,
            poly_nd: None,
            pts: None,
            bottom_pt: None,
        });
        idx
    }

    /// `Clipper::GetOutRec()`: follow the `Idx` redirection chain.
    fn get_out_rec(&self, idx: usize) -> usize {
        let mut outrec = idx;
        while outrec != self.poly_outs[outrec].idx {
            outrec = self.poly_outs[outrec].idx;
        }
        outrec
    }

    // ----- winding -----

    #[inline]
    fn is_even_odd_fill_type(&self, edge: &TEdge<P>) -> bool {
        if edge.poly_typ == PolyType::Subject {
            self.subj_fill_type == PolyFillType::EvenOdd
        } else {
            self.clip_fill_type == PolyFillType::EvenOdd
        }
    }

    #[inline]
    fn is_even_odd_alt_fill_type(&self, edge: &TEdge<P>) -> bool {
        if edge.poly_typ == PolyType::Subject {
            self.clip_fill_type == PolyFillType::EvenOdd
        } else {
            self.subj_fill_type == PolyFillType::EvenOdd
        }
    }

    /// `Clipper::SetWindingCount()`.
    fn set_winding_count(&mut self, edge: usize) {
        let edge_poly_typ = self.edges[edge].poly_typ;
        let edge_wind_delta = self.edges[edge].wind_delta;
        let mut e = self.edges[edge].prev_in_ael;
        // find the edge of the same polytype that immediately preceeds 'edge' in AEL
        while let Some(ei) = e {
            if self.edges[ei].poly_typ != edge_poly_typ || self.edges[ei].wind_delta == 0 {
                e = self.edges[ei].prev_in_ael;
            } else {
                break;
            }
        }
        match e {
            None => {
                if edge_wind_delta == 0 {
                    let pft = if edge_poly_typ == PolyType::Subject {
                        self.subj_fill_type
                    } else {
                        self.clip_fill_type
                    };
                    self.edges[edge].wind_cnt = if pft == PolyFillType::Negative { -1 } else { 1 };
                } else {
                    self.edges[edge].wind_cnt = edge_wind_delta;
                }
                self.edges[edge].wind_cnt2 = 0;
                e = self.active_edges; // ie get ready to calc WindCnt2
            }
            Some(ei) if edge_wind_delta == 0 && self.clip_type != ClipType::Union => {
                self.edges[edge].wind_cnt = 1;
                self.edges[edge].wind_cnt2 = self.edges[ei].wind_cnt2;
                e = self.edges[ei].next_in_ael; // ie get ready to calc WindCnt2
            }
            Some(ei) if self.is_even_odd_fill_type(&self.edges[edge]) => {
                // EvenOdd filling ...
                if edge_wind_delta == 0 {
                    // are we inside a subj polygon ...
                    let mut inside = true;
                    let mut e2 = self.edges[ei].prev_in_ael;
                    while let Some(e2i) = e2 {
                        if self.edges[e2i].poly_typ == self.edges[ei].poly_typ
                            && self.edges[e2i].wind_delta != 0
                        {
                            inside = !inside;
                        }
                        e2 = self.edges[e2i].prev_in_ael;
                    }
                    self.edges[edge].wind_cnt = if inside { 0 } else { 1 };
                } else {
                    self.edges[edge].wind_cnt = edge_wind_delta;
                }
                self.edges[edge].wind_cnt2 = self.edges[ei].wind_cnt2;
                e = self.edges[ei].next_in_ael; // ie get ready to calc WindCnt2
            }
            Some(ei) => {
                // nonZero, Positive or Negative filling ...
                let (e_wind_cnt, e_wind_delta) = (self.edges[ei].wind_cnt, self.edges[ei].wind_delta);
                if e_wind_cnt * e_wind_delta < 0 {
                    // prev edge is 'decreasing' WindCount (WC) toward zero
                    // so we're outside the previous polygon ...
                    if e_wind_cnt.abs() > 1 {
                        // outside prev poly but still inside another.
                        // when reversing direction of prev poly use the same WC
                        if e_wind_delta * edge_wind_delta < 0 {
                            self.edges[edge].wind_cnt = e_wind_cnt;
                        } else {
                            // otherwise continue to 'decrease' WC ...
                            self.edges[edge].wind_cnt = e_wind_cnt + edge_wind_delta;
                        }
                    } else {
                        // now outside all polys of same polytype so set own WC ...
                        self.edges[edge].wind_cnt = if edge_wind_delta == 0 { 1 } else { edge_wind_delta };
                    }
                } else {
                    // prev edge is 'increasing' WindCount (WC) away from zero
                    // so we're inside the previous polygon ...
                    if edge_wind_delta == 0 {
                        self.edges[edge].wind_cnt = if e_wind_cnt < 0 {
                            e_wind_cnt - 1
                        } else {
                            e_wind_cnt + 1
                        };
                    } else if e_wind_delta * edge_wind_delta < 0 {
                        // if wind direction is reversing prev then use same WC
                        self.edges[edge].wind_cnt = e_wind_cnt;
                    } else {
                        // otherwise add to WC ...
                        self.edges[edge].wind_cnt = e_wind_cnt + edge_wind_delta;
                    }
                }
                self.edges[edge].wind_cnt2 = self.edges[ei].wind_cnt2;
                e = self.edges[ei].next_in_ael; // ie get ready to calc WindCnt2
            }
        }

        // update WindCnt2 ...
        if self.is_even_odd_alt_fill_type(&self.edges[edge]) {
            // EvenOdd filling ...
            while e != Some(edge) {
                let ei = e.expect("edge is in AEL");
                if self.edges[ei].wind_delta != 0 {
                    self.edges[edge].wind_cnt2 = if self.edges[edge].wind_cnt2 == 0 { 1 } else { 0 };
                }
                e = self.edges[ei].next_in_ael;
            }
        } else {
            // nonZero, Positive or Negative filling ...
            while e != Some(edge) {
                let ei = e.expect("edge is in AEL");
                self.edges[edge].wind_cnt2 += self.edges[ei].wind_delta;
                e = self.edges[ei].next_in_ael;
            }
        }
    }

    /// `Clipper::IsContributing()`.
    fn is_contributing(&self, edge: &TEdge<P>) -> bool {
        let (pft, pft2) = if edge.poly_typ == PolyType::Subject {
            (self.subj_fill_type, self.clip_fill_type)
        } else {
            (self.clip_fill_type, self.subj_fill_type)
        };

        match pft {
            PolyFillType::EvenOdd => {
                // return false if a subj line has been flagged as inside a subj polygon
                if edge.wind_delta == 0 && edge.wind_cnt != 1 {
                    return false;
                }
            }
            PolyFillType::NonZero => {
                if edge.wind_cnt.abs() != 1 {
                    return false;
                }
            }
            PolyFillType::Positive => {
                if edge.wind_cnt != 1 {
                    return false;
                }
            }
            PolyFillType::Negative => {
                if edge.wind_cnt != -1 {
                    return false;
                }
            }
        }

        match self.clip_type {
            ClipType::Intersection => match pft2 {
                PolyFillType::EvenOdd | PolyFillType::NonZero => edge.wind_cnt2 != 0,
                PolyFillType::Positive => edge.wind_cnt2 > 0,
                PolyFillType::Negative => edge.wind_cnt2 < 0,
            },
            ClipType::Union => match pft2 {
                PolyFillType::EvenOdd | PolyFillType::NonZero => edge.wind_cnt2 == 0,
                PolyFillType::Positive => edge.wind_cnt2 <= 0,
                PolyFillType::Negative => edge.wind_cnt2 >= 0,
            },
            ClipType::Difference => {
                if edge.poly_typ == PolyType::Subject {
                    match pft2 {
                        PolyFillType::EvenOdd | PolyFillType::NonZero => edge.wind_cnt2 == 0,
                        PolyFillType::Positive => edge.wind_cnt2 <= 0,
                        PolyFillType::Negative => edge.wind_cnt2 >= 0,
                    }
                } else {
                    match pft2 {
                        PolyFillType::EvenOdd | PolyFillType::NonZero => edge.wind_cnt2 != 0,
                        PolyFillType::Positive => edge.wind_cnt2 > 0,
                        PolyFillType::Negative => edge.wind_cnt2 < 0,
                    }
                }
            }
            ClipType::Xor => {
                if edge.wind_delta == 0 {
                    // XOr always contributing unless open
                    match pft2 {
                        PolyFillType::EvenOdd | PolyFillType::NonZero => edge.wind_cnt2 == 0,
                        PolyFillType::Positive => edge.wind_cnt2 <= 0,
                        PolyFillType::Negative => edge.wind_cnt2 >= 0,
                    }
                } else {
                    true
                }
            }
        }
    }

    // ----- local minima / maxima -----

    /// `Clipper::AddLocalMinPoly()`. Called from `insert_local_minima_into_ael()`
    /// and `intersect_edges()`.
    ///
    /// `needless_late_init` is allowed rather than satisfied: the three
    /// declarations mirror upstream's, and collapsing `prev_e` into its `if`
    /// would mean returning a tuple from a branch pair that also assigns
    /// `out_idx` and both `side`s, i.e. restructuring ported control flow to
    /// please a style lint. Clippy 1.97 does not raise it and 1.99 does, which
    /// is also why the toolchain is pinned (see `rust-toolchain.toml`).
    #[allow(clippy::needless_late_init)]
    fn add_local_min_poly(&mut self, e1: usize, e2: usize, pt: P) -> usize {
        let result;
        let e;
        let prev_e;
        if is_horizontal(&self.edges[e2]) || (self.edges[e1].dx > self.edges[e2].dx) {
            result = self.add_out_pt(e1, pt);
            self.edges[e2].out_idx = self.edges[e1].out_idx;
            self.edges[e1].side = EdgeSide::Left;
            self.edges[e2].side = EdgeSide::Right;
            e = e1;
            prev_e = if self.edges[e].prev_in_ael == Some(e2) {
                self.edges[e2].prev_in_ael
            } else {
                self.edges[e].prev_in_ael
            };
        } else {
            result = self.add_out_pt(e2, pt);
            self.edges[e1].out_idx = self.edges[e2].out_idx;
            self.edges[e1].side = EdgeSide::Right;
            self.edges[e2].side = EdgeSide::Left;
            e = e2;
            prev_e = if self.edges[e].prev_in_ael == Some(e1) {
                self.edges[e1].prev_in_ael
            } else {
                self.edges[e].prev_in_ael
            };
        }

        if let Some(pe) = prev_e {
            if self.edges[pe].out_idx >= 0
                && self.edges[pe].top.y() < pt.y()
                && self.edges[e].top.y() < pt.y()
            {
                let x_prev = top_x(&self.edges[pe], pt.y());
                let x_e = top_x(&self.edges[e], pt.y());
                if x_prev == x_e
                    && self.edges[e].wind_delta != 0
                    && self.edges[pe].wind_delta != 0
                    && slopes_equal_pts4(
                        &P::from_xy(x_prev, pt.y()),
                        &self.edges[pe].top,
                        &P::from_xy(x_e, pt.y()),
                        &self.edges[e].top,
                        self.use_full_range,
                    )
                {
                    let out_pt = self.add_out_pt(pe, pt);
                    let off_pt = self.edges[e].top;
                    self.joins.push(Join {
                        out_pt1: result,
                        out_pt2: out_pt,
                        off_pt,
                    });
                }
            }
        }
        result
    }

    /// `Clipper::AddLocalMaxPoly()`.
    fn add_local_max_poly(&mut self, e1: usize, e2: usize, pt: P) {
        self.add_out_pt(e1, pt);
        if self.edges[e2].wind_delta == 0 {
            self.add_out_pt(e2, pt);
        }
        if self.edges[e1].out_idx == self.edges[e2].out_idx {
            self.edges[e1].out_idx = UNASSIGNED;
            self.edges[e2].out_idx = UNASSIGNED;
        } else if self.edges[e1].out_idx < self.edges[e2].out_idx {
            self.append_polygon(e1, e2);
        } else {
            self.append_polygon(e2, e1);
        }
    }

    /// `Clipper::AddEdgeToSEL()`: SEL pointers in PEdge are reused to build a list
    /// of horizontal edges. However, we don't need to worry about order with
    /// horizontal edge processing.
    fn add_edge_to_sel(&mut self, edge: usize) {
        match self.sorted_edges {
            None => {
                self.sorted_edges = Some(edge);
                self.edges[edge].prev_in_sel = None;
                self.edges[edge].next_in_sel = None;
            }
            Some(se) => {
                self.edges[edge].next_in_sel = Some(se);
                self.edges[edge].prev_in_sel = None;
                self.edges[se].prev_in_sel = Some(edge);
                self.sorted_edges = Some(edge);
            }
        }
    }

    /// `Clipper::CopyAELToSEL()`.
    fn copy_ael_to_sel(&mut self) {
        let mut e = self.active_edges;
        self.sorted_edges = e;
        while let Some(ei) = e {
            self.edges[ei].prev_in_sel = self.edges[ei].prev_in_ael;
            self.edges[ei].next_in_sel = self.edges[ei].next_in_ael;
            e = self.edges[ei].next_in_ael;
        }
    }

    /// `Clipper::InsertLocalMinimaIntoAEL()`. Called from `execute_internal()`.
    fn insert_local_minima_into_ael(&mut self, bot_y: CInt) {
        while self.minima_list.last().is_some_and(|lm| lm.y == bot_y) {
            let lm = self.minima_list.pop().expect("checked");
            let lb = lm.left_bound;
            let rb = lm.right_bound;

            let mut op1: Option<usize> = None;
            match (lb, rb) {
                (None, Some(rb)) => {
                    // nb: don't insert LB into either AEL or SEL
                    self.insert_edge_into_ael(rb, None);
                    self.set_winding_count(rb);
                    if self.is_contributing(&self.edges[rb]) {
                        let bot = self.edges[rb].bot;
                        op1 = Some(self.add_out_pt(rb, bot));
                    }
                }
                (Some(lb), None) => {
                    self.insert_edge_into_ael(lb, None);
                    self.set_winding_count(lb);
                    if self.is_contributing(&self.edges[lb]) {
                        let bot = self.edges[lb].bot;
                        op1 = Some(self.add_out_pt(lb, bot));
                    }
                    self.scanbeam.push(self.edges[lb].top.y());
                }
                (Some(lb), Some(rb)) => {
                    self.insert_edge_into_ael(lb, None);
                    self.insert_edge_into_ael(rb, Some(lb));
                    self.set_winding_count(lb);
                    self.edges[rb].wind_cnt = self.edges[lb].wind_cnt;
                    self.edges[rb].wind_cnt2 = self.edges[lb].wind_cnt2;
                    if self.is_contributing(&self.edges[lb]) {
                        let bot = self.edges[lb].bot;
                        op1 = Some(self.add_local_min_poly(lb, rb, bot));
                    }
                    self.scanbeam.push(self.edges[lb].top.y());
                }
                (None, None) => {
                    debug_assert!(false, "local minimum without bounds");
                }
            }

            if let Some(rb) = rb {
                if is_horizontal(&self.edges[rb]) {
                    self.add_edge_to_sel(rb);
                    if let Some(n) = self.edges[rb].next_in_lml {
                        self.scanbeam.push(self.edges[n].top.y());
                    }
                } else {
                    self.scanbeam.push(self.edges[rb].top.y());
                }
            }

            let (Some(lb), Some(rb)) = (lb, rb) else {
                continue;
            };

            // if any output polygons share an edge, they'll need joining later ...
            if let Some(op1) = op1 {
                if is_horizontal(&self.edges[rb])
                    && !self.ghost_joins.is_empty()
                    && self.edges[rb].wind_delta != 0
                {
                    let (rb_bot_x, rb_top_x) = (self.edges[rb].bot.x(), self.edges[rb].top.x());
                    for gi in 0..self.ghost_joins.len() {
                        let jr = self.ghost_joins[gi];
                        // if the horizontal Rb and a 'ghost' horizontal overlap, then convert
                        // the 'ghost' join to a real join ready for later ...
                        if horz_segments_overlap(
                            self.out_pts[jr.out_pt1].pt.x(),
                            jr.off_pt.x(),
                            rb_bot_x,
                            rb_top_x,
                        ) {
                            self.joins.push(Join {
                                out_pt1: jr.out_pt1,
                                out_pt2: op1,
                                off_pt: jr.off_pt,
                            });
                        }
                    }
                }
            }

            if self.edges[lb].out_idx >= 0 {
                if let Some(lp) = self.edges[lb].prev_in_ael {
                    if self.edges[lp].curr.x() == self.edges[lb].bot.x()
                        && self.edges[lp].out_idx >= 0
                        && slopes_equal_pts4(
                            &self.edges[lp].bot,
                            &self.edges[lp].top,
                            &self.edges[lb].curr,
                            &self.edges[lb].top,
                            self.use_full_range,
                        )
                        && self.edges[lb].wind_delta != 0
                        && self.edges[lp].wind_delta != 0
                    {
                        let bot = self.edges[lb].bot;
                        let op2 = self.add_out_pt(lp, bot);
                        let off_pt = self.edges[lb].top;
                        self.joins.push(Join {
                            out_pt1: op1.expect("Op1 set"),
                            out_pt2: op2,
                            off_pt,
                        });
                    }
                }
            }

            if self.edges[lb].next_in_ael != Some(rb) {
                if self.edges[rb].out_idx >= 0 {
                    let rp = self.edges[rb].prev_in_ael.expect("rb has a predecessor");
                    if self.edges[rp].out_idx >= 0
                        && slopes_equal_pts4(
                            &self.edges[rp].curr,
                            &self.edges[rp].top,
                            &self.edges[rb].curr,
                            &self.edges[rb].top,
                            self.use_full_range,
                        )
                        && self.edges[rb].wind_delta != 0
                        && self.edges[rp].wind_delta != 0
                    {
                        let bot = self.edges[rb].bot;
                        let op2 = self.add_out_pt(rp, bot);
                        let off_pt = self.edges[rb].top;
                        self.joins.push(Join {
                            out_pt1: op1.expect("Op1 set"),
                            out_pt2: op2,
                            off_pt,
                        });
                    }
                }

                let mut e = self.edges[lb].next_in_ael;
                while let Some(ei) = e {
                    if ei == rb {
                        break;
                    }
                    // nb: For calculating winding counts etc, IntersectEdges() assumes
                    // that param1 will be to the Right of param2 ABOVE the intersection ...
                    let mut pt = self.edges[lb].curr;
                    self.intersect_edges(rb, ei, &mut pt); // order important here
                    self.edges[lb].curr = pt;
                    e = self.edges[ei].next_in_ael;
                }
            }
        }
    }

    /// `Clipper::DeleteFromAEL()`.
    fn delete_from_ael(&mut self, e: usize) {
        let ael_prev = self.edges[e].prev_in_ael;
        let ael_next = self.edges[e].next_in_ael;
        if ael_prev.is_none() && ael_next.is_none() && self.active_edges != Some(e) {
            return; // already deleted
        }
        match ael_prev {
            Some(p) => self.edges[p].next_in_ael = ael_next,
            None => self.active_edges = ael_next,
        }
        if let Some(n) = ael_next {
            self.edges[n].prev_in_ael = ael_prev;
        }
        self.edges[e].next_in_ael = None;
        self.edges[e].prev_in_ael = None;
    }

    /// `Clipper::DeleteFromSEL()`.
    fn delete_from_sel(&mut self, e: usize) {
        let sel_prev = self.edges[e].prev_in_sel;
        let sel_next = self.edges[e].next_in_sel;
        if sel_prev.is_none() && sel_next.is_none() && self.sorted_edges != Some(e) {
            return; // already deleted
        }
        match sel_prev {
            Some(p) => self.edges[p].next_in_sel = sel_next,
            None => self.sorted_edges = sel_next,
        }
        if let Some(n) = sel_next {
            self.edges[n].prev_in_sel = sel_prev;
        }
        self.edges[e].next_in_sel = None;
        self.edges[e].prev_in_sel = None;
    }

    /// `Clipper::SetZ()` (`CLIPPERLIB_USE_XYZ` only).
    fn set_z(&mut self, pt: &mut P, e1: usize, e2: usize) {
        if !P::HAS_Z {
            return;
        }
        if pt.z() != 0 || self.z_fill.is_none() {
            return;
        }
        let (e1_bot, e1_top) = (self.edges[e1].bot, self.edges[e1].top);
        let (e2_bot, e2_top) = (self.edges[e2].bot, self.edges[e2].top);
        if pt.eq_xy(&e1_bot) {
            pt.set_z(e1_bot.z());
        } else if pt.eq_xy(&e1_top) {
            pt.set_z(e1_top.z());
        } else if pt.eq_xy(&e2_bot) {
            pt.set_z(e2_bot.z());
        } else if pt.eq_xy(&e2_top) {
            pt.set_z(e2_top.z());
        } else if let Some(cb) = self.z_fill.as_mut() {
            cb(&e1_bot, &e1_top, &e2_bot, &e2_top, pt);
        }
    }

    /// `Clipper::IntersectEdges()`.
    fn intersect_edges(&mut self, e1: usize, e2: usize, pt: &mut P) {
        let e1_contributing = self.edges[e1].out_idx >= 0;
        let e2_contributing = self.edges[e2].out_idx >= 0;

        self.set_z(pt, e1, e2);
        let pt = *pt;

        // use_lines: if either edge is on an OPEN path ...
        if self.edges[e1].wind_delta == 0 || self.edges[e2].wind_delta == 0 {
            // ignore subject-subject open path intersections UNLESS they
            // are both open paths, AND they are both 'contributing maximas' ...
            if self.edges[e1].wind_delta == 0 && self.edges[e2].wind_delta == 0 {
                return;
            }
            // if intersecting a subj line with a subj poly ...
            else if self.edges[e1].poly_typ == self.edges[e2].poly_typ
                && self.edges[e1].wind_delta != self.edges[e2].wind_delta
                && self.clip_type == ClipType::Union
            {
                if self.edges[e1].wind_delta == 0 {
                    if e2_contributing {
                        self.add_out_pt(e1, pt);
                        if e1_contributing {
                            self.edges[e1].out_idx = UNASSIGNED;
                        }
                    }
                } else if e1_contributing {
                    self.add_out_pt(e2, pt);
                    if e2_contributing {
                        self.edges[e2].out_idx = UNASSIGNED;
                    }
                }
            } else if self.edges[e1].poly_typ != self.edges[e2].poly_typ {
                // toggle subj open path OutIdx on/off when Abs(clip.WndCnt) == 1 ...
                if self.edges[e1].wind_delta == 0
                    && self.edges[e2].wind_cnt.abs() == 1
                    && (self.clip_type != ClipType::Union || self.edges[e2].wind_cnt2 == 0)
                {
                    self.add_out_pt(e1, pt);
                    if e1_contributing {
                        self.edges[e1].out_idx = UNASSIGNED;
                    }
                } else if self.edges[e2].wind_delta == 0
                    && self.edges[e1].wind_cnt.abs() == 1
                    && (self.clip_type != ClipType::Union || self.edges[e1].wind_cnt2 == 0)
                {
                    self.add_out_pt(e2, pt);
                    if e2_contributing {
                        self.edges[e2].out_idx = UNASSIGNED;
                    }
                }
            }
            return;
        }

        // update winding counts...
        // assumes that e1 will be to the Right of e2 ABOVE the intersection
        if self.edges[e1].poly_typ == self.edges[e2].poly_typ {
            if self.is_even_odd_fill_type(&self.edges[e1]) {
                let old_e1_wind_cnt = self.edges[e1].wind_cnt;
                self.edges[e1].wind_cnt = self.edges[e2].wind_cnt;
                self.edges[e2].wind_cnt = old_e1_wind_cnt;
            } else {
                if self.edges[e1].wind_cnt + self.edges[e2].wind_delta == 0 {
                    self.edges[e1].wind_cnt = -self.edges[e1].wind_cnt;
                } else {
                    self.edges[e1].wind_cnt += self.edges[e2].wind_delta;
                }
                if self.edges[e2].wind_cnt - self.edges[e1].wind_delta == 0 {
                    self.edges[e2].wind_cnt = -self.edges[e2].wind_cnt;
                } else {
                    self.edges[e2].wind_cnt -= self.edges[e1].wind_delta;
                }
            }
        } else {
            if !self.is_even_odd_fill_type(&self.edges[e2]) {
                self.edges[e1].wind_cnt2 += self.edges[e2].wind_delta;
            } else {
                self.edges[e1].wind_cnt2 = if self.edges[e1].wind_cnt2 == 0 { 1 } else { 0 };
            }
            if !self.is_even_odd_fill_type(&self.edges[e1]) {
                self.edges[e2].wind_cnt2 -= self.edges[e1].wind_delta;
            } else {
                self.edges[e2].wind_cnt2 = if self.edges[e2].wind_cnt2 == 0 { 1 } else { 0 };
            }
        }

        let (e1_fill_type, e1_fill_type2) = if self.edges[e1].poly_typ == PolyType::Subject {
            (self.subj_fill_type, self.clip_fill_type)
        } else {
            (self.clip_fill_type, self.subj_fill_type)
        };
        let (e2_fill_type, e2_fill_type2) = if self.edges[e2].poly_typ == PolyType::Subject {
            (self.subj_fill_type, self.clip_fill_type)
        } else {
            (self.clip_fill_type, self.subj_fill_type)
        };

        let e1_wc: CInt = match e1_fill_type {
            PolyFillType::Positive => self.edges[e1].wind_cnt as CInt,
            PolyFillType::Negative => -(self.edges[e1].wind_cnt as CInt),
            _ => self.edges[e1].wind_cnt.abs() as CInt,
        };
        let e2_wc: CInt = match e2_fill_type {
            PolyFillType::Positive => self.edges[e2].wind_cnt as CInt,
            PolyFillType::Negative => -(self.edges[e2].wind_cnt as CInt),
            _ => self.edges[e2].wind_cnt.abs() as CInt,
        };

        if e1_contributing && e2_contributing {
            if (e1_wc != 0 && e1_wc != 1)
                || (e2_wc != 0 && e2_wc != 1)
                || (self.edges[e1].poly_typ != self.edges[e2].poly_typ && self.clip_type != ClipType::Xor)
            {
                self.add_local_max_poly(e1, e2, pt);
            } else {
                self.add_out_pt(e1, pt);
                self.add_out_pt(e2, pt);
                self.swap_sides(e1, e2);
                self.swap_poly_indexes(e1, e2);
            }
        } else if e1_contributing {
            if e2_wc == 0 || e2_wc == 1 {
                self.add_out_pt(e1, pt);
                self.swap_sides(e1, e2);
                self.swap_poly_indexes(e1, e2);
            }
        } else if e2_contributing {
            if e1_wc == 0 || e1_wc == 1 {
                self.add_out_pt(e2, pt);
                self.swap_sides(e1, e2);
                self.swap_poly_indexes(e1, e2);
            }
        } else if (e1_wc == 0 || e1_wc == 1) && (e2_wc == 0 || e2_wc == 1) {
            // neither edge is currently contributing ...

            let e1_wc2: CInt = match e1_fill_type2 {
                PolyFillType::Positive => self.edges[e1].wind_cnt2 as CInt,
                PolyFillType::Negative => -(self.edges[e1].wind_cnt2 as CInt),
                _ => self.edges[e1].wind_cnt2.abs() as CInt,
            };
            let e2_wc2: CInt = match e2_fill_type2 {
                PolyFillType::Positive => self.edges[e2].wind_cnt2 as CInt,
                PolyFillType::Negative => -(self.edges[e2].wind_cnt2 as CInt),
                _ => self.edges[e2].wind_cnt2.abs() as CInt,
            };

            if self.edges[e1].poly_typ != self.edges[e2].poly_typ {
                self.add_local_min_poly(e1, e2, pt);
            } else if e1_wc == 1 && e2_wc == 1 {
                match self.clip_type {
                    ClipType::Intersection => {
                        if e1_wc2 > 0 && e2_wc2 > 0 {
                            self.add_local_min_poly(e1, e2, pt);
                        }
                    }
                    ClipType::Union => {
                        if e1_wc2 <= 0 && e2_wc2 <= 0 {
                            self.add_local_min_poly(e1, e2, pt);
                        }
                    }
                    ClipType::Difference => {
                        if (self.edges[e1].poly_typ == PolyType::Clip && e1_wc2 > 0 && e2_wc2 > 0)
                            || (self.edges[e1].poly_typ == PolyType::Subject && e1_wc2 <= 0 && e2_wc2 <= 0)
                        {
                            self.add_local_min_poly(e1, e2, pt);
                        }
                    }
                    ClipType::Xor => {
                        self.add_local_min_poly(e1, e2, pt);
                    }
                }
            } else {
                self.swap_sides(e1, e2);
            }
        }
    }

    #[inline]
    fn swap_sides(&mut self, e1: usize, e2: usize) {
        let s = self.edges[e1].side;
        self.edges[e1].side = self.edges[e2].side;
        self.edges[e2].side = s;
    }

    #[inline]
    fn swap_poly_indexes(&mut self, e1: usize, e2: usize) {
        let i = self.edges[e1].out_idx;
        self.edges[e1].out_idx = self.edges[e2].out_idx;
        self.edges[e2].out_idx = i;
    }

    /// `Clipper::SetHoleState()`.
    fn set_hole_state(&mut self, e: usize, outrec: usize) {
        let mut e2 = self.edges[e].prev_in_ael;
        let mut e_tmp: Option<usize> = None;
        while let Some(e2i) = e2 {
            if self.edges[e2i].out_idx >= 0 && self.edges[e2i].wind_delta != 0 {
                match e_tmp {
                    None => e_tmp = Some(e2i),
                    Some(t) => {
                        if self.edges[t].out_idx == self.edges[e2i].out_idx {
                            e_tmp = None;
                        }
                    }
                }
            }
            e2 = self.edges[e2i].prev_in_ael;
        }
        match e_tmp {
            None => {
                self.poly_outs[outrec].first_left = None;
                self.poly_outs[outrec].is_hole = false;
            }
            Some(t) => {
                let fl = self.edges[t].out_idx as usize;
                self.poly_outs[outrec].first_left = Some(fl);
                self.poly_outs[outrec].is_hole = !self.poly_outs[fl].is_hole;
            }
        }
    }

    /// `GetLowermostRec()` upstream: work out which polygon fragment has the correct
    /// hole state.
    // The `if / else if` ladder below is upstream's, branch for branch; several
    // branches deliberately return the same value.
    #[allow(clippy::if_same_then_else)]
    fn get_lowermost_rec(&mut self, out_rec1: usize, out_rec2: usize) -> usize {
        if self.poly_outs[out_rec1].bottom_pt.is_none() {
            let pts = self.poly_outs[out_rec1].pts.expect("pts");
            self.poly_outs[out_rec1].bottom_pt = Some(self.get_bottom_pt(pts));
        }
        if self.poly_outs[out_rec2].bottom_pt.is_none() {
            let pts = self.poly_outs[out_rec2].pts.expect("pts");
            self.poly_outs[out_rec2].bottom_pt = Some(self.get_bottom_pt(pts));
        }
        let out_pt1 = self.poly_outs[out_rec1].bottom_pt.expect("bottom pt");
        let out_pt2 = self.poly_outs[out_rec2].bottom_pt.expect("bottom pt");
        let p1 = self.out_pts[out_pt1].pt;
        let p2 = self.out_pts[out_pt2].pt;
        if p1.y() > p2.y() {
            out_rec1
        } else if p1.y() < p2.y() {
            out_rec2
        } else if p1.x() < p2.x() {
            out_rec1
        } else if p1.x() > p2.x() {
            out_rec2
        } else if self.out_pts[out_pt1].next == out_pt1 {
            out_rec2
        } else if self.out_pts[out_pt2].next == out_pt2 {
            out_rec1
        } else if self.first_is_bottom_pt(out_pt1, out_pt2) {
            out_rec1
        } else {
            out_rec2
        }
    }

    /// `OutRec1RightOfOutRec2()` upstream.
    fn out_rec1_right_of_out_rec2(&self, mut out_rec1: usize, out_rec2: usize) -> bool {
        loop {
            match self.poly_outs[out_rec1].first_left {
                Some(fl) => {
                    if fl == out_rec2 {
                        return true;
                    }
                    out_rec1 = fl;
                }
                None => return false,
            }
        }
    }

    /// `Clipper::AppendPolygon()`.
    fn append_polygon(&mut self, e1: usize, e2: usize) {
        // get the start and ends of both output polygons ...
        let out_rec1 = self.edges[e1].out_idx as usize;
        let out_rec2 = self.edges[e2].out_idx as usize;

        let hole_state_rec = if self.out_rec1_right_of_out_rec2(out_rec1, out_rec2) {
            out_rec2
        } else if self.out_rec1_right_of_out_rec2(out_rec2, out_rec1) {
            out_rec1
        } else {
            self.get_lowermost_rec(out_rec1, out_rec2)
        };

        // get the start and ends of both output polygons and
        // join e2 poly onto e1 poly and delete pointers to e2 ...
        let p1_lft = self.poly_outs[out_rec1].pts.expect("pts");
        let p1_rt = self.out_pts[p1_lft].prev;
        let p2_lft = self.poly_outs[out_rec2].pts.expect("pts");
        let p2_rt = self.out_pts[p2_lft].prev;

        // join e2 poly onto e1 poly and delete pointers to e2 ...
        if self.edges[e1].side == EdgeSide::Left {
            if self.edges[e2].side == EdgeSide::Left {
                // z y x a b c
                self.reverse_poly_pt_links(p2_lft);
                self.out_pts[p2_lft].next = p1_lft;
                self.out_pts[p1_lft].prev = p2_lft;
                self.out_pts[p1_rt].next = p2_rt;
                self.out_pts[p2_rt].prev = p1_rt;
                self.poly_outs[out_rec1].pts = Some(p2_rt);
            } else {
                // x y z a b c
                self.out_pts[p2_rt].next = p1_lft;
                self.out_pts[p1_lft].prev = p2_rt;
                self.out_pts[p2_lft].prev = p1_rt;
                self.out_pts[p1_rt].next = p2_lft;
                self.poly_outs[out_rec1].pts = Some(p2_lft);
            }
        } else if self.edges[e2].side == EdgeSide::Right {
            // a b c z y x
            self.reverse_poly_pt_links(p2_lft);
            self.out_pts[p1_rt].next = p2_rt;
            self.out_pts[p2_rt].prev = p1_rt;
            self.out_pts[p2_lft].next = p1_lft;
            self.out_pts[p1_lft].prev = p2_lft;
        } else {
            // a b c x y z
            self.out_pts[p1_rt].next = p2_lft;
            self.out_pts[p2_lft].prev = p1_rt;
            self.out_pts[p1_lft].prev = p2_rt;
            self.out_pts[p2_rt].next = p1_lft;
        }

        self.poly_outs[out_rec1].bottom_pt = None;
        if hole_state_rec == out_rec2 {
            if self.poly_outs[out_rec2].first_left != Some(out_rec1) {
                self.poly_outs[out_rec1].first_left = self.poly_outs[out_rec2].first_left;
            }
            self.poly_outs[out_rec1].is_hole = self.poly_outs[out_rec2].is_hole;
        }
        self.poly_outs[out_rec2].pts = None;
        self.poly_outs[out_rec2].bottom_pt = None;
        self.poly_outs[out_rec2].first_left = Some(out_rec1);

        let ok_idx = self.edges[e1].out_idx;
        let obsolete_idx = self.edges[e2].out_idx;

        self.edges[e1].out_idx = UNASSIGNED; // nb: safe because we only get here via AddLocalMaxPoly
        self.edges[e2].out_idx = UNASSIGNED;

        let mut e = self.active_edges;
        while let Some(ei) = e {
            if self.edges[ei].out_idx == obsolete_idx {
                self.edges[ei].out_idx = ok_idx;
                self.edges[ei].side = self.edges[e1].side;
                break;
            }
            e = self.edges[ei].next_in_ael;
        }

        self.poly_outs[out_rec2].idx = self.poly_outs[out_rec1].idx;
    }

    /// `Clipper::AddOutPt()`.
    fn add_out_pt(&mut self, e: usize, pt: P) -> usize {
        if self.edges[e].out_idx < 0 {
            let out_rec = self.create_out_rec();
            self.poly_outs[out_rec].is_open = self.edges[e].wind_delta == 0;
            let new_op = self.allocate_out_pt();
            self.poly_outs[out_rec].pts = Some(new_op);
            self.out_pts[new_op] = OutPt {
                idx: self.poly_outs[out_rec].idx,
                pt,
                next: new_op,
                prev: new_op,
            };
            if !self.poly_outs[out_rec].is_open {
                self.set_hole_state(e, out_rec);
            }
            self.edges[e].out_idx = self.poly_outs[out_rec].idx as i32;
            new_op
        } else {
            let out_rec = self.edges[e].out_idx as usize;
            // OutRec.Pts is the 'Left-most' point & OutRec.Pts.Prev is the 'Right-most'
            let op = self.poly_outs[out_rec].pts.expect("pts");

            let to_front = self.edges[e].side == EdgeSide::Left;
            if to_front && pt.eq_xy(&self.out_pts[op].pt) {
                return op;
            } else if !to_front {
                let op_prev = self.out_pts[op].prev;
                if pt.eq_xy(&self.out_pts[op_prev].pt) {
                    return op_prev;
                }
            }

            let new_op = self.allocate_out_pt();
            let op_prev = self.out_pts[op].prev;
            self.out_pts[new_op] = OutPt {
                idx: self.poly_outs[out_rec].idx,
                pt,
                next: op,
                prev: op_prev,
            };
            self.out_pts[op_prev].next = new_op;
            self.out_pts[op].prev = new_op;
            if to_front {
                self.poly_outs[out_rec].pts = Some(new_op);
            }
            new_op
        }
    }

    /// `Clipper::GetLastOutPt()`.
    fn get_last_out_pt(&self, e: usize) -> usize {
        let out_rec = self.edges[e].out_idx as usize;
        let pts = self.poly_outs[out_rec].pts.expect("pts");
        if self.edges[e].side == EdgeSide::Left {
            pts
        } else {
            self.out_pts[pts].prev
        }
    }

    // ----- horizontals -----

    /// `Clipper::ProcessHorizontals()`.
    fn process_horizontals(&mut self) -> Result<(), ClipperError> {
        while let Some(horz_edge) = self.sorted_edges {
            self.delete_from_sel(horz_edge);
            self.process_horizontal(horz_edge)?;
        }
        Ok(())
    }

    /// `GetMaximaPair()` upstream.
    fn get_maxima_pair(&self, e: usize) -> Option<usize> {
        let (n, p) = (self.edges[e].next, self.edges[e].prev);
        if self.edges[n].top.eq_xy(&self.edges[e].top) && self.edges[n].next_in_lml.is_none() {
            Some(n)
        } else if self.edges[p].top.eq_xy(&self.edges[e].top) && self.edges[p].next_in_lml.is_none() {
            Some(p)
        } else {
            None
        }
    }

    /// `GetMaximaPairEx()` upstream: as `get_maxima_pair()` but returns `None` if
    /// MaxPair isn't in AEL (unless it's horizontal).
    fn get_maxima_pair_ex(&self, e: usize) -> Option<usize> {
        let result = self.get_maxima_pair(e)?;
        let r = &self.edges[result];
        if r.out_idx == SKIP || (r.next_in_ael == r.prev_in_ael && !is_horizontal(r)) {
            None
        } else {
            Some(result)
        }
    }

    /// `Clipper::SwapPositionsInAEL()`.
    fn swap_positions_in_ael(&mut self, edge1: usize, edge2: usize) {
        // check that one or other edge hasn't already been removed from AEL ...
        if self.edges[edge1].next_in_ael == self.edges[edge1].prev_in_ael
            || self.edges[edge2].next_in_ael == self.edges[edge2].prev_in_ael
        {
            return;
        }

        if self.edges[edge1].next_in_ael == Some(edge2) {
            let next = self.edges[edge2].next_in_ael;
            if let Some(n) = next {
                self.edges[n].prev_in_ael = Some(edge1);
            }
            let prev = self.edges[edge1].prev_in_ael;
            if let Some(p) = prev {
                self.edges[p].next_in_ael = Some(edge2);
            }
            self.edges[edge2].prev_in_ael = prev;
            self.edges[edge2].next_in_ael = Some(edge1);
            self.edges[edge1].prev_in_ael = Some(edge2);
            self.edges[edge1].next_in_ael = next;
        } else if self.edges[edge2].next_in_ael == Some(edge1) {
            let next = self.edges[edge1].next_in_ael;
            if let Some(n) = next {
                self.edges[n].prev_in_ael = Some(edge2);
            }
            let prev = self.edges[edge2].prev_in_ael;
            if let Some(p) = prev {
                self.edges[p].next_in_ael = Some(edge1);
            }
            self.edges[edge1].prev_in_ael = prev;
            self.edges[edge1].next_in_ael = Some(edge2);
            self.edges[edge2].prev_in_ael = Some(edge1);
            self.edges[edge2].next_in_ael = next;
        } else {
            let next = self.edges[edge1].next_in_ael;
            let prev = self.edges[edge1].prev_in_ael;
            self.edges[edge1].next_in_ael = self.edges[edge2].next_in_ael;
            if let Some(n) = self.edges[edge1].next_in_ael {
                self.edges[n].prev_in_ael = Some(edge1);
            }
            self.edges[edge1].prev_in_ael = self.edges[edge2].prev_in_ael;
            if let Some(p) = self.edges[edge1].prev_in_ael {
                self.edges[p].next_in_ael = Some(edge1);
            }
            self.edges[edge2].next_in_ael = next;
            if let Some(n) = self.edges[edge2].next_in_ael {
                self.edges[n].prev_in_ael = Some(edge2);
            }
            self.edges[edge2].prev_in_ael = prev;
            if let Some(p) = self.edges[edge2].prev_in_ael {
                self.edges[p].next_in_ael = Some(edge2);
            }
        }

        if self.edges[edge1].prev_in_ael.is_none() {
            self.active_edges = Some(edge1);
        } else if self.edges[edge2].prev_in_ael.is_none() {
            self.active_edges = Some(edge2);
        }
    }

    /// `Clipper::SwapPositionsInSEL()`.
    fn swap_positions_in_sel(&mut self, edge1: usize, edge2: usize) {
        if self.edges[edge1].next_in_sel.is_none() && self.edges[edge1].prev_in_sel.is_none() {
            return;
        }
        if self.edges[edge2].next_in_sel.is_none() && self.edges[edge2].prev_in_sel.is_none() {
            return;
        }

        if self.edges[edge1].next_in_sel == Some(edge2) {
            let next = self.edges[edge2].next_in_sel;
            if let Some(n) = next {
                self.edges[n].prev_in_sel = Some(edge1);
            }
            let prev = self.edges[edge1].prev_in_sel;
            if let Some(p) = prev {
                self.edges[p].next_in_sel = Some(edge2);
            }
            self.edges[edge2].prev_in_sel = prev;
            self.edges[edge2].next_in_sel = Some(edge1);
            self.edges[edge1].prev_in_sel = Some(edge2);
            self.edges[edge1].next_in_sel = next;
        } else if self.edges[edge2].next_in_sel == Some(edge1) {
            let next = self.edges[edge1].next_in_sel;
            if let Some(n) = next {
                self.edges[n].prev_in_sel = Some(edge2);
            }
            let prev = self.edges[edge2].prev_in_sel;
            if let Some(p) = prev {
                self.edges[p].next_in_sel = Some(edge1);
            }
            self.edges[edge1].prev_in_sel = prev;
            self.edges[edge1].next_in_sel = Some(edge2);
            self.edges[edge2].prev_in_sel = Some(edge1);
            self.edges[edge2].next_in_sel = next;
        } else {
            let next = self.edges[edge1].next_in_sel;
            let prev = self.edges[edge1].prev_in_sel;
            self.edges[edge1].next_in_sel = self.edges[edge2].next_in_sel;
            if let Some(n) = self.edges[edge1].next_in_sel {
                self.edges[n].prev_in_sel = Some(edge1);
            }
            self.edges[edge1].prev_in_sel = self.edges[edge2].prev_in_sel;
            if let Some(p) = self.edges[edge1].prev_in_sel {
                self.edges[p].next_in_sel = Some(edge1);
            }
            self.edges[edge2].next_in_sel = next;
            if let Some(n) = self.edges[edge2].next_in_sel {
                self.edges[n].prev_in_sel = Some(edge2);
            }
            self.edges[edge2].prev_in_sel = prev;
            if let Some(p) = self.edges[edge2].prev_in_sel {
                self.edges[p].next_in_sel = Some(edge2);
            }
        }

        if self.edges[edge1].prev_in_sel.is_none() {
            self.sorted_edges = Some(edge1);
        } else if self.edges[edge2].prev_in_sel.is_none() {
            self.sorted_edges = Some(edge2);
        }
    }

    /// `GetHorzDirection()` upstream.
    fn get_horz_direction(&self, horz_edge: usize) -> (Direction, CInt, CInt) {
        let e = &self.edges[horz_edge];
        if e.bot.x() < e.top.x() {
            (Direction::LeftToRight, e.bot.x(), e.top.x())
        } else {
            (Direction::RightToLeft, e.top.x(), e.bot.x())
        }
    }

    /// `Clipper::ProcessHorizontal()`.
    ///
    /// Notes: Horizontal edges (HEs) at scanline intersections (ie at the Top or
    /// Bottom of a scanbeam) are processed as if layered. The order in which HEs
    /// are processed doesn't matter. HEs intersect with other HE Bot.x()s only
    /// (or they could intersect with Top.x()s only, ie EITHER Bot.x()s OR Top.x()s),
    /// and with other non-horizontal edges. Once these intersections are
    /// processed, intermediate HEs then 'promote' the Edge above (NextInLML) into
    /// the AEL. These 'promoted' edges may in turn intersect with other HEs.
    fn process_horizontal(&mut self, mut horz_edge: usize) -> Result<(), ClipperError> {
        let is_open = self.edges[horz_edge].wind_delta == 0;

        let (mut dir, mut horz_left, mut horz_right) = self.get_horz_direction(horz_edge);

        let mut e_last_horz = horz_edge;
        let mut e_max_pair: Option<usize> = None;
        while let Some(n) = self.edges[e_last_horz].next_in_lml {
            if is_horizontal(&self.edges[n]) {
                e_last_horz = n;
            } else {
                break;
            }
        }
        if self.edges[e_last_horz].next_in_lml.is_none() {
            e_max_pair = self.get_maxima_pair(e_last_horz);
        }

        // Iterators over m_Maxima: forward index for LeftToRight, number of elements
        // consumed from the back for RightToLeft.
        let max_len = self.maxima.len();
        let mut max_it: usize = max_len;
        let mut max_rit: usize = max_len;
        if !self.maxima.is_empty() {
            // get the first maxima in range (X) ...
            if dir == Direction::LeftToRight {
                max_it = 0;
                while max_it != max_len && self.maxima[max_it] <= self.edges[horz_edge].bot.x() {
                    max_it += 1;
                }
                if max_it != max_len && self.maxima[max_it] >= self.edges[e_last_horz].top.x() {
                    max_it = max_len;
                }
            } else {
                max_rit = 0;
                while max_rit != max_len && self.maxima[max_len - 1 - max_rit] > self.edges[horz_edge].bot.x()
                {
                    max_rit += 1;
                }
                if max_rit != max_len && self.maxima[max_len - 1 - max_rit] <= self.edges[e_last_horz].top.x()
                {
                    max_rit = max_len;
                }
            }
        }

        let mut op1: Option<usize> = None;

        loop {
            // loop through consec. horizontal edges
            let is_last_horz = horz_edge == e_last_horz;
            let mut e = if dir == Direction::LeftToRight {
                self.edges[horz_edge].next_in_ael
            } else {
                self.edges[horz_edge].prev_in_ael
            };
            while let Some(ei) = e {
                // this code block inserts extra coords into horizontal edges (in output
                // polygons) whereever maxima touch these horizontal edges. This helps
                // 'simplifying' polygons (ie if the Simplify property is set).
                if !self.maxima.is_empty() {
                    if dir == Direction::LeftToRight {
                        while max_it != max_len && self.maxima[max_it] < self.edges[ei].curr.x() {
                            if self.edges[horz_edge].out_idx >= 0 && !is_open {
                                let pt = P::from_xy(self.maxima[max_it], self.edges[horz_edge].bot.y());
                                self.add_out_pt(horz_edge, pt);
                            }
                            max_it += 1;
                        }
                    } else {
                        while max_rit != max_len
                            && self.maxima[max_len - 1 - max_rit] > self.edges[ei].curr.x()
                        {
                            if self.edges[horz_edge].out_idx >= 0 && !is_open {
                                let pt = P::from_xy(
                                    self.maxima[max_len - 1 - max_rit],
                                    self.edges[horz_edge].bot.y(),
                                );
                                self.add_out_pt(horz_edge, pt);
                            }
                            max_rit += 1;
                        }
                    }
                }

                if (dir == Direction::LeftToRight && self.edges[ei].curr.x() > horz_right)
                    || (dir == Direction::RightToLeft && self.edges[ei].curr.x() < horz_left)
                {
                    break;
                }

                // Also break if we've got to the end of an intermediate horizontal edge ...
                // nb: Smaller Dx's are to the right of larger Dx's ABOVE the horizontal.
                if self.edges[ei].curr.x() == self.edges[horz_edge].top.x() {
                    if let Some(n) = self.edges[horz_edge].next_in_lml {
                        if self.edges[ei].dx < self.edges[n].dx {
                            break;
                        }
                    }
                }

                if self.edges[horz_edge].out_idx >= 0 && !is_open {
                    // note: may be done multiple times
                    if P::HAS_Z {
                        let mut curr = self.edges[ei].curr;
                        if dir == Direction::LeftToRight {
                            self.set_z(&mut curr, horz_edge, ei);
                        } else {
                            self.set_z(&mut curr, ei, horz_edge);
                        }
                        self.edges[ei].curr = curr;
                    }
                    let curr = self.edges[ei].curr;
                    let op = self.add_out_pt(horz_edge, curr);
                    op1 = Some(op);
                    let mut e_next_horz = self.sorted_edges;
                    while let Some(enh) = e_next_horz {
                        if self.edges[enh].out_idx >= 0
                            && horz_segments_overlap(
                                self.edges[horz_edge].bot.x(),
                                self.edges[horz_edge].top.x(),
                                self.edges[enh].bot.x(),
                                self.edges[enh].top.x(),
                            )
                        {
                            let op2 = self.get_last_out_pt(enh);
                            let off_pt = self.edges[enh].top;
                            self.joins.push(Join {
                                out_pt1: op2,
                                out_pt2: op,
                                off_pt,
                            });
                        }
                        e_next_horz = self.edges[enh].next_in_sel;
                    }
                    let off_pt = self.edges[horz_edge].bot;
                    self.ghost_joins.push(GhostJoin { out_pt1: op, off_pt });
                }

                // OK, so far we're still in range of the horizontal Edge  but make sure
                // we're at the last of consec. horizontals when matching with eMaxPair
                if Some(ei) == e_max_pair && is_last_horz {
                    let emp = e_max_pair.expect("checked");
                    if self.edges[horz_edge].out_idx >= 0 {
                        let top = self.edges[horz_edge].top;
                        self.add_local_max_poly(horz_edge, emp, top);
                    }
                    self.delete_from_ael(horz_edge);
                    self.delete_from_ael(emp);
                    return Ok(());
                }

                if dir == Direction::LeftToRight {
                    let mut pt = P::from_xy(self.edges[ei].curr.x(), self.edges[horz_edge].curr.y());
                    self.intersect_edges(horz_edge, ei, &mut pt);
                } else {
                    let mut pt = P::from_xy(self.edges[ei].curr.x(), self.edges[horz_edge].curr.y());
                    self.intersect_edges(ei, horz_edge, &mut pt);
                }
                let e_next = if dir == Direction::LeftToRight {
                    self.edges[ei].next_in_ael
                } else {
                    self.edges[ei].prev_in_ael
                };
                self.swap_positions_in_ael(horz_edge, ei);
                e = e_next;
            } // end while(e)

            // Break out of loop if HorzEdge.NextInLML is not also horizontal ...
            match self.edges[horz_edge].next_in_lml {
                Some(n) if is_horizontal(&self.edges[n]) => {}
                _ => break,
            }

            self.update_edge_into_ael(&mut horz_edge)?;
            if self.edges[horz_edge].out_idx >= 0 {
                let bot = self.edges[horz_edge].bot;
                self.add_out_pt(horz_edge, bot);
            }
            let d = self.get_horz_direction(horz_edge);
            dir = d.0;
            horz_left = d.1;
            horz_right = d.2;
        } // end for (;;)

        if self.edges[horz_edge].out_idx >= 0 && op1.is_none() {
            // Upstream assigns op1 here as well; it is never read afterwards.
            let op = self.get_last_out_pt(horz_edge);
            let mut e_next_horz = self.sorted_edges;
            while let Some(enh) = e_next_horz {
                if self.edges[enh].out_idx >= 0
                    && horz_segments_overlap(
                        self.edges[horz_edge].bot.x(),
                        self.edges[horz_edge].top.x(),
                        self.edges[enh].bot.x(),
                        self.edges[enh].top.x(),
                    )
                {
                    let op2 = self.get_last_out_pt(enh);
                    let off_pt = self.edges[enh].top;
                    self.joins.push(Join {
                        out_pt1: op2,
                        out_pt2: op,
                        off_pt,
                    });
                }
                e_next_horz = self.edges[enh].next_in_sel;
            }
            let off_pt = self.edges[horz_edge].top;
            self.ghost_joins.push(GhostJoin { out_pt1: op, off_pt });
        }

        if self.edges[horz_edge].next_in_lml.is_some() {
            if self.edges[horz_edge].out_idx >= 0 {
                let top = self.edges[horz_edge].top;
                let op1 = self.add_out_pt(horz_edge, top);
                self.update_edge_into_ael(&mut horz_edge)?;
                if self.edges[horz_edge].wind_delta == 0 {
                    return Ok(());
                }
                // nb: HorzEdge is no longer horizontal here
                let e_prev = self.edges[horz_edge].prev_in_ael;
                let e_next = self.edges[horz_edge].next_in_ael;
                let (hb, ht) = (self.edges[horz_edge].bot, self.edges[horz_edge].top);
                let prev_matches = e_prev.is_some_and(|ep| {
                    let p = &self.edges[ep];
                    p.curr.x() == hb.x()
                        && p.curr.y() == hb.y()
                        && p.wind_delta != 0
                        && (p.out_idx >= 0
                            && p.curr.y() > p.top.y()
                            && slopes_equal_edges(&self.edges[horz_edge], p, self.use_full_range))
                });
                if prev_matches {
                    let ep = e_prev.expect("checked");
                    let op2 = self.add_out_pt(ep, hb);
                    self.joins.push(Join {
                        out_pt1: op1,
                        out_pt2: op2,
                        off_pt: ht,
                    });
                } else {
                    let next_matches = e_next.is_some_and(|en| {
                        let n = &self.edges[en];
                        n.curr.x() == hb.x()
                            && n.curr.y() == hb.y()
                            && n.wind_delta != 0
                            && n.out_idx >= 0
                            && n.curr.y() > n.top.y()
                            && slopes_equal_edges(&self.edges[horz_edge], n, self.use_full_range)
                    });
                    if next_matches {
                        let en = e_next.expect("checked");
                        let op2 = self.add_out_pt(en, hb);
                        self.joins.push(Join {
                            out_pt1: op1,
                            out_pt2: op2,
                            off_pt: ht,
                        });
                    }
                }
            } else {
                self.update_edge_into_ael(&mut horz_edge)?;
            }
        } else {
            if self.edges[horz_edge].out_idx >= 0 {
                let top = self.edges[horz_edge].top;
                self.add_out_pt(horz_edge, top);
            }
            self.delete_from_ael(horz_edge);
        }
        Ok(())
    }

    /// `Clipper::UpdateEdgeIntoAEL()`: replace `e` in the AEL by its `next_in_lml`
    /// successor; `e` is updated to point to that successor.
    fn update_edge_into_ael(&mut self, e: &mut usize) -> Result<(), ClipperError> {
        let Some(nl) = self.edges[*e].next_in_lml else {
            return Err(ClipperError::UpdateEdgeIntoAelInvalidCall);
        };

        self.edges[nl].out_idx = self.edges[*e].out_idx;
        let ael_prev = self.edges[*e].prev_in_ael;
        let ael_next = self.edges[*e].next_in_ael;
        match ael_prev {
            Some(p) => self.edges[p].next_in_ael = Some(nl),
            None => self.active_edges = Some(nl),
        }
        if let Some(n) = ael_next {
            self.edges[n].prev_in_ael = Some(nl);
        }
        self.edges[nl].side = self.edges[*e].side;
        self.edges[nl].wind_delta = self.edges[*e].wind_delta;
        self.edges[nl].wind_cnt = self.edges[*e].wind_cnt;
        self.edges[nl].wind_cnt2 = self.edges[*e].wind_cnt2;
        *e = nl;
        let edge = &mut self.edges[nl];
        edge.curr = edge.bot;
        edge.prev_in_ael = ael_prev;
        edge.next_in_ael = ael_next;
        if !is_horizontal(edge) {
            let top_y = edge.top.y();
            self.scanbeam.push(top_y);
        }
        Ok(())
    }

    // ----- intersections -----

    /// `Clipper::ProcessIntersections()`.
    fn process_intersections(&mut self, top_y: CInt) -> Result<bool, ClipperError> {
        if self.active_edges.is_none() {
            return Ok(true);
        }
        // The upstream try block; nothing inside it can throw in this port, but the
        // cleanup on failure is kept for fidelity.
        self.build_intersect_list(top_y);
        let il_size = self.intersect_list.len();
        if il_size == 0 {
            return Ok(true);
        }
        if il_size == 1 || self.fixup_intersection_order() {
            for i in 0..self.intersect_list.len() {
                let node = self.intersect_list[i];
                let mut pt = node.pt;
                self.intersect_edges(node.edge1, node.edge2, &mut pt);
                self.swap_positions_in_ael(node.edge1, node.edge2);
            }
            self.intersect_list.clear();
        } else {
            return Ok(false);
        }
        self.sorted_edges = None;
        Ok(true)
    }

    /// `Clipper::BuildIntersectList()`.
    fn build_intersect_list(&mut self, top_y: CInt) {
        let Some(first) = self.active_edges else {
            return;
        };

        // prepare for sorting ...
        let mut e = Some(first);
        self.sorted_edges = e;
        while let Some(ei) = e {
            self.edges[ei].prev_in_sel = self.edges[ei].prev_in_ael;
            self.edges[ei].next_in_sel = self.edges[ei].next_in_ael;
            let x = top_x(&self.edges[ei], top_y);
            self.edges[ei].curr.set_x(x);
            e = self.edges[ei].next_in_ael;
        }

        // bubblesort ...
        loop {
            let mut is_modified = false;
            let mut ei = self.sorted_edges.expect("sorted edges");
            while let Some(e_next) = self.edges[ei].next_in_sel {
                if self.edges[ei].curr.x() > self.edges[e_next].curr.x() {
                    let mut pt = intersect_point(&self.edges[ei], &self.edges[e_next]);
                    if pt.y() < top_y {
                        pt = P::from_xy(top_x(&self.edges[ei], top_y), top_y);
                    }
                    self.intersect_list.push(IntersectNode {
                        edge1: ei,
                        edge2: e_next,
                        pt,
                    });
                    self.swap_positions_in_sel(ei, e_next);
                    is_modified = true;
                } else {
                    ei = e_next;
                }
            }
            match self.edges[ei].prev_in_sel {
                Some(p) => self.edges[p].next_in_sel = None,
                None => break,
            }
            if !is_modified {
                break;
            }
        }
        self.sorted_edges = None; // important
    }

    /// `EdgesAdjacent()` upstream.
    #[inline]
    fn edges_adjacent(&self, inode: &IntersectNode<P>) -> bool {
        self.edges[inode.edge1].next_in_sel == Some(inode.edge2)
            || self.edges[inode.edge1].prev_in_sel == Some(inode.edge2)
    }

    /// `Clipper::FixupIntersectionOrder()`.
    fn fixup_intersection_order(&mut self) -> bool {
        // pre-condition: intersections are sorted Bottom-most first.
        // Now it's crucial that intersections are made only between adjacent edges,
        // so to ensure this the order of intersections may need adjusting ...
        self.copy_ael_to_sel();
        // Upstream uses std::sort (unstable); a stable sort is deterministic and
        // agrees with it whenever the Y values are distinct.
        // `IntersectListSort()` upstream: descending Y. Upstream sorts with the
        // unstable `std::sort`; the stable sort here only pins down the order of
        // equal-Y nodes, which `fixup_intersection_order()` re-derives anyway.
        self.intersect_list
            .sort_by_key(|node| std::cmp::Reverse(node.pt.y()));

        let cnt = self.intersect_list.len();
        for i in 0..cnt {
            if !self.edges_adjacent(&self.intersect_list[i]) {
                let mut j = i + 1;
                while j < cnt && !self.edges_adjacent(&self.intersect_list[j]) {
                    j += 1;
                }
                if j == cnt {
                    return false;
                }
                self.intersect_list.swap(i, j);
            }
            let node = self.intersect_list[i];
            self.swap_positions_in_sel(node.edge1, node.edge2);
        }
        true
    }

    // ----- top of scanbeam -----

    /// `Clipper::DoMaxima()`.
    fn do_maxima(&mut self, e: usize) -> Result<(), ClipperError> {
        let Some(e_max_pair) = self.get_maxima_pair_ex(e) else {
            if self.edges[e].out_idx >= 0 {
                let top = self.edges[e].top;
                self.add_out_pt(e, top);
            }
            self.delete_from_ael(e);
            return Ok(());
        };

        let mut e_next = self.edges[e].next_in_ael;
        while let Some(en) = e_next {
            if en == e_max_pair {
                break;
            }
            let mut pt = self.edges[e].top;
            self.intersect_edges(e, en, &mut pt);
            self.edges[e].top = pt;
            self.swap_positions_in_ael(e, en);
            e_next = self.edges[e].next_in_ael;
        }

        if self.edges[e].out_idx == UNASSIGNED && self.edges[e_max_pair].out_idx == UNASSIGNED {
            self.delete_from_ael(e);
            self.delete_from_ael(e_max_pair);
        } else if self.edges[e].out_idx >= 0 && self.edges[e_max_pair].out_idx >= 0 {
            if self.edges[e].out_idx >= 0 {
                let top = self.edges[e].top;
                self.add_local_max_poly(e, e_max_pair, top);
            }
            self.delete_from_ael(e);
            self.delete_from_ael(e_max_pair);
        } else if self.edges[e].wind_delta == 0 {
            // use_lines
            if self.edges[e].out_idx >= 0 {
                let top = self.edges[e].top;
                self.add_out_pt(e, top);
                self.edges[e].out_idx = UNASSIGNED;
            }
            self.delete_from_ael(e);

            if self.edges[e_max_pair].out_idx >= 0 {
                let top = self.edges[e].top;
                self.add_out_pt(e_max_pair, top);
                self.edges[e_max_pair].out_idx = UNASSIGNED;
            }
            self.delete_from_ael(e_max_pair);
        } else {
            return Err(ClipperError::DoMaximaError);
        }
        Ok(())
    }

    /// `IsMaxima()` upstream.
    #[inline]
    fn is_maxima(&self, e: usize, y: CInt) -> bool {
        self.edges[e].top.y() == y && self.edges[e].next_in_lml.is_none()
    }

    /// `IsIntermediate()` upstream.
    #[inline]
    fn is_intermediate(&self, e: usize, y: CInt) -> bool {
        self.edges[e].top.y() == y && self.edges[e].next_in_lml.is_some()
    }

    /// `Clipper::ProcessEdgesAtTopOfScanbeam()`.
    fn process_edges_at_top_of_scanbeam(&mut self, top_y: CInt) -> Result<(), ClipperError> {
        let mut e = self.active_edges;
        while let Some(ei) = e {
            // 1. process maxima, treating them as if they're 'bent' horizontal edges,
            //    but exclude maxima with horizontal edges. nb: e can't be a horizontal.
            let mut is_maxima_edge = self.is_maxima(ei, top_y);

            if is_maxima_edge {
                let e_max_pair = self.get_maxima_pair_ex(ei);
                is_maxima_edge = match e_max_pair {
                    None => true,
                    Some(mp) => !is_horizontal(&self.edges[mp]),
                };
            }

            if is_maxima_edge {
                if self.strict_simple {
                    self.maxima.push(self.edges[ei].top.x());
                }
                let e_prev = self.edges[ei].prev_in_ael;
                self.do_maxima(ei)?;
                e = match e_prev {
                    None => self.active_edges,
                    Some(p) => self.edges[p].next_in_ael,
                };
            } else {
                // 2. promote horizontal edges, otherwise update Curr.x() and Curr.y() ...
                let mut ei = ei;
                let promote = self.is_intermediate(ei, top_y)
                    && is_horizontal(&self.edges[self.edges[ei].next_in_lml.expect("intermediate")]);
                if promote {
                    self.update_edge_into_ael(&mut ei)?;
                    if self.edges[ei].out_idx >= 0 {
                        let bot = self.edges[ei].bot;
                        self.add_out_pt(ei, bot);
                    }
                    self.add_edge_to_sel(ei);
                } else {
                    let x = top_x(&self.edges[ei], top_y);
                    let edge = &mut self.edges[ei];
                    edge.curr.set_x(x);
                    edge.curr.set_y(top_y);
                    if P::HAS_Z {
                        let z = if top_y == edge.top.y() {
                            edge.top.z()
                        } else if top_y == edge.bot.y() {
                            edge.bot.z()
                        } else {
                            0
                        };
                        edge.curr.set_z(z);
                    }
                }

                // When StrictlySimple and 'e' is being touched by another edge, then
                // make sure both edges have a vertex here ...
                if self.strict_simple {
                    if let Some(ep) = self.edges[ei].prev_in_ael {
                        if self.edges[ei].out_idx >= 0
                            && self.edges[ei].wind_delta != 0
                            && self.edges[ep].out_idx >= 0
                            && self.edges[ep].curr.x() == self.edges[ei].curr.x()
                            && self.edges[ep].wind_delta != 0
                        {
                            let mut pt = self.edges[ei].curr;
                            self.set_z(&mut pt, ep, ei);
                            let op = self.add_out_pt(ep, pt);
                            let op2 = self.add_out_pt(ei, pt);
                            self.joins.push(Join {
                                out_pt1: op,
                                out_pt2: op2,
                                off_pt: pt,
                            }); // StrictlySimple (type-3) join
                        }
                    }
                }

                e = self.edges[ei].next_in_ael;
            }
        }

        // 3. Process horizontals at the Top of the scanbeam ...
        self.maxima.sort_unstable();
        self.process_horizontals()?;
        self.maxima.clear();

        // 4. Promote intermediate vertices ...
        e = self.active_edges;
        while let Some(mut ei) = e {
            if self.is_intermediate(ei, top_y) {
                let mut op: Option<usize> = None;
                if self.edges[ei].out_idx >= 0 {
                    let top = self.edges[ei].top;
                    op = Some(self.add_out_pt(ei, top));
                }
                self.update_edge_into_ael(&mut ei)?;

                // if output polygons share an edge, they'll need joining later ...
                let e_prev = self.edges[ei].prev_in_ael;
                let e_next = self.edges[ei].next_in_ael;
                let (eb, ec, et) = (self.edges[ei].bot, self.edges[ei].curr, self.edges[ei].top);
                let prev_matches = e_prev.is_some_and(|ep| {
                    let p = &self.edges[ep];
                    p.curr.x() == eb.x()
                        && p.curr.y() == eb.y()
                        && op.is_some()
                        && p.out_idx >= 0
                        && p.curr.y() > p.top.y()
                        && slopes_equal_pts4(&ec, &et, &p.curr, &p.top, self.use_full_range)
                        && self.edges[ei].wind_delta != 0
                        && p.wind_delta != 0
                });
                if prev_matches {
                    let ep = e_prev.expect("checked");
                    let op2 = self.add_out_pt(ep, eb);
                    self.joins.push(Join {
                        out_pt1: op.expect("op"),
                        out_pt2: op2,
                        off_pt: et,
                    });
                } else {
                    let next_matches = e_next.is_some_and(|en| {
                        let n = &self.edges[en];
                        n.curr.x() == eb.x()
                            && n.curr.y() == eb.y()
                            && op.is_some()
                            && n.out_idx >= 0
                            && n.curr.y() > n.top.y()
                            && slopes_equal_pts4(&ec, &et, &n.curr, &n.top, self.use_full_range)
                            && self.edges[ei].wind_delta != 0
                            && n.wind_delta != 0
                    });
                    if next_matches {
                        let en = e_next.expect("checked");
                        let op2 = self.add_out_pt(en, eb);
                        self.joins.push(Join {
                            out_pt1: op.expect("op"),
                            out_pt2: op2,
                            off_pt: et,
                        });
                    }
                }
            }
            e = self.edges[ei].next_in_ael;
        }
        Ok(())
    }

    // ----- output fixups -----

    /// `Clipper::FixupOutPolyline()`: removes duplicate points.
    fn fixup_out_polyline(&mut self, outrec: usize) {
        let mut pp = self.poly_outs[outrec].pts.expect("pts");
        let mut last_pp = self.out_pts[pp].prev;
        while pp != last_pp {
            pp = self.out_pts[pp].next;
            let prev = self.out_pts[pp].prev;
            if self.out_pts[pp].pt.eq_xy(&self.out_pts[prev].pt) {
                if pp == last_pp {
                    last_pp = prev;
                }
                let tmp_pp = prev;
                let next = self.out_pts[pp].next;
                self.out_pts[tmp_pp].next = next;
                self.out_pts[next].prev = tmp_pp;
                self.dispose_out_pt(pp);
                pp = tmp_pp;
            }
        }

        if pp == self.out_pts[pp].prev {
            self.dispose_out_pts(pp);
            self.poly_outs[outrec].pts = None;
        }
    }

    /// `Clipper::FixupOutPolygon()`: removes duplicate points and simplifies
    /// consecutive parallel edges by removing the middle vertex.
    fn fixup_out_polygon(&mut self, outrec: usize) {
        let mut last_ok: Option<usize> = None;
        self.poly_outs[outrec].bottom_pt = None;
        let mut pp = self.poly_outs[outrec].pts.expect("pts");
        let preserve_col = self.preserve_collinear || self.strict_simple;

        loop {
            let (prev, next) = (self.out_pts[pp].prev, self.out_pts[pp].next);
            if prev == pp || prev == next {
                // Empty loop or a stick. Release the polygon.
                self.dispose_out_pts(pp);
                self.poly_outs[outrec].pts = None;
                return;
            }

            // test for duplicate points and collinear edges ...
            let (pp_pt, prev_pt, next_pt) =
                (self.out_pts[pp].pt, self.out_pts[prev].pt, self.out_pts[next].pt);
            if pp_pt.eq_xy(&next_pt)
                || pp_pt.eq_xy(&prev_pt)
                || (slopes_equal3(&prev_pt, &pp_pt, &next_pt, self.use_full_range)
                    && (!preserve_col || !pt2_is_between_pt1_and_pt3(&prev_pt, &pp_pt, &next_pt)))
            {
                last_ok = None;
                let tmp = pp;
                self.out_pts[prev].next = next;
                self.out_pts[next].prev = prev;
                pp = prev;
                self.dispose_out_pt(tmp);
            } else if Some(pp) == last_ok {
                break;
            } else {
                if last_ok.is_none() {
                    last_ok = Some(pp);
                }
                pp = self.out_pts[pp].next;
            }
        }
        self.poly_outs[outrec].pts = Some(pp);
    }

    /// `PointCount()` upstream: count the number of points in a closed linked loop.
    fn point_count(&self, pts: Option<usize>) -> usize {
        let Some(start) = pts else {
            return 0;
        };
        let mut result = 0;
        let mut p = start;
        loop {
            result += 1;
            p = self.out_pts[p].next;
            if p == start {
                break;
            }
        }
        result
    }

    /// `Clipper::BuildResult()`.
    fn build_result(&self, polys: &mut Paths<P>) {
        polys.reserve(self.poly_outs.len());
        for out_rec in &self.poly_outs {
            debug_assert!(!out_rec.is_open);
            let Some(pts) = out_rec.pts else {
                continue;
            };
            let mut p = self.out_pts[pts].prev;
            let cnt = self.point_count(Some(p));
            if cnt < 2 {
                continue;
            }
            let mut pg: Path<P> = Vec::with_capacity(cnt);
            for _ in 0..cnt {
                pg.push(self.out_pts[p].pt);
                p = self.out_pts[p].prev;
            }
            polys.push(pg);
        }
    }

    /// `Clipper::BuildResult2()`.
    fn build_result2(&mut self, polytree: &mut PolyTree<P>) {
        polytree.clear();
        let mut nodes: Vec<PolyNode<P>> = Vec::with_capacity(self.poly_outs.len());
        // add each output polygon/contour to polytree ...
        for i in 0..self.poly_outs.len() {
            let out_rec = self.poly_outs[i];
            let cnt = self.point_count(out_rec.pts);
            if (out_rec.is_open && cnt < 2) || (!out_rec.is_open && cnt < 3) {
                // Ignore an invalid output loop or a polyline.
                continue;
            }

            // skip OutRecs that (a) contain outermost polygons or
            // (b) already have the correct owner/child linkage ...
            if let Some(fl) = out_rec.first_left {
                if out_rec.is_hole == self.poly_outs[fl].is_hole || self.poly_outs[fl].pts.is_none() {
                    let mut orfl = Some(fl);
                    while let Some(o) = orfl {
                        if self.poly_outs[o].is_hole == out_rec.is_hole || self.poly_outs[o].pts.is_none() {
                            orfl = self.poly_outs[o].first_left;
                        } else {
                            break;
                        }
                    }
                    self.poly_outs[i].first_left = orfl;
                }
            }

            // nb: polytree takes ownership of all the PolyNodes
            let mut pn = PolyNode::new();
            self.poly_outs[i].poly_nd = Some(nodes.len());
            pn.contour.reserve(cnt);
            let mut op = self.out_pts[out_rec.pts.expect("pts")].prev;
            for _ in 0..cnt {
                pn.contour.push(self.out_pts[op].pt);
                op = self.out_pts[op].prev;
            }
            nodes.push(pn);
        }

        // fixup PolyNode links etc ...
        let mut parents: Vec<Option<usize>> = vec![None; nodes.len()];
        for out_rec in &self.poly_outs {
            let Some(pn) = out_rec.poly_nd else {
                continue;
            };
            if out_rec.is_open {
                nodes[pn].is_open = true;
                parents[pn] = None;
            } else if let Some(fl_pn) = out_rec.first_left.and_then(|fl| self.poly_outs[fl].poly_nd) {
                parents[pn] = Some(fl_pn);
            } else {
                parents[pn] = None;
            }
        }
        *polytree = PolyTree::from_flat(nodes, parents);
    }

    /// `E2InsertsBeforeE1()` upstream.
    fn e2_inserts_before_e1(&self, e1: usize, e2: usize) -> bool {
        let (e1, e2) = (&self.edges[e1], &self.edges[e2]);
        if e2.curr.x() == e1.curr.x() {
            if e2.top.y() > e1.top.y() {
                e2.top.x() < top_x(e1, e2.top.y())
            } else {
                e1.top.x() > top_x(e2, e1.top.y())
            }
        } else {
            e2.curr.x() < e1.curr.x()
        }
    }

    /// `Clipper::InsertEdgeIntoAEL()`.
    fn insert_edge_into_ael(&mut self, edge: usize, start_edge: Option<usize>) {
        let Some(active) = self.active_edges else {
            self.edges[edge].prev_in_ael = None;
            self.edges[edge].next_in_ael = None;
            self.active_edges = Some(edge);
            return;
        };
        if start_edge.is_none() && self.e2_inserts_before_e1(active, edge) {
            self.edges[edge].prev_in_ael = None;
            self.edges[edge].next_in_ael = Some(active);
            self.edges[active].prev_in_ael = Some(edge);
            self.active_edges = Some(edge);
        } else {
            let mut start_edge = start_edge.unwrap_or(active);
            while let Some(n) = self.edges[start_edge].next_in_ael {
                if self.e2_inserts_before_e1(n, edge) {
                    break;
                }
                start_edge = n;
            }
            let next = self.edges[start_edge].next_in_ael;
            self.edges[edge].next_in_ael = next;
            if let Some(n) = next {
                self.edges[n].prev_in_ael = Some(edge);
            }
            self.edges[edge].prev_in_ael = Some(start_edge);
            self.edges[start_edge].next_in_ael = Some(edge);
        }
    }

    // ----- OutPt helpers (geometry) -----

    /// `Area(const OutPt*)` upstream.
    fn area_out_pts(&self, op: usize) -> f64 {
        let start_op = op;
        let mut op = op;
        let mut a = 0.0;
        loop {
            let prev = self.out_pts[op].prev;
            let (pp, p) = (self.out_pts[prev].pt, self.out_pts[op].pt);
            a += (pp.x().wrapping_add(p.x())) as f64 * (pp.y().wrapping_sub(p.y())) as f64;
            op = self.out_pts[op].next;
            if op == start_op {
                break;
            }
        }
        a * 0.5
    }

    /// `ReversePolyPtLinks()` upstream: reverse a linked loop of points
    /// representing a closed polygon. O(n).
    fn reverse_poly_pt_links(&mut self, pp: usize) {
        let mut pp1 = pp;
        loop {
            let pp2 = self.out_pts[pp1].next;
            self.out_pts[pp1].next = self.out_pts[pp1].prev;
            self.out_pts[pp1].prev = pp2;
            pp1 = pp2;
            if pp1 == pp {
                break;
            }
        }
    }

    /// `PointInPolygon(const IntPoint&, OutPt*)` upstream, called by
    /// `poly2_contains_poly1()`. Returns 0 if false, +1 if true, -1 if pt ON
    /// polygon boundary.
    fn point_in_out_pts(&self, pt: &P, op: usize) -> i32 {
        let mut result = 0;
        let start_op = op;
        let mut op = op;
        loop {
            let next = self.out_pts[op].next;
            let (p, n) = (self.out_pts[op].pt, self.out_pts[next].pt);
            if n.y() == pt.y()
                && (n.x() == pt.x() || (p.y() == pt.y() && ((n.x() > pt.x()) == (p.x() < pt.x()))))
            {
                return -1;
            }
            if (p.y() < pt.y()) != (n.y() < pt.y()) {
                // CrossProductType is double in the 64-bit build.
                let cross = || {
                    (p.x().wrapping_sub(pt.x())) as f64 * (n.y().wrapping_sub(pt.y())) as f64
                        - (n.x().wrapping_sub(pt.x())) as f64 * (p.y().wrapping_sub(pt.y())) as f64
                };
                if p.x() >= pt.x() {
                    if n.x() > pt.x() {
                        result = 1 - result;
                    } else {
                        let d = cross();
                        if d == 0.0 {
                            return -1;
                        }
                        if (d > 0.0) == (n.y() > p.y()) {
                            result = 1 - result;
                        }
                    }
                } else if n.x() > pt.x() {
                    let d = cross();
                    if d == 0.0 {
                        return -1;
                    }
                    if (d > 0.0) == (n.y() > p.y()) {
                        result = 1 - result;
                    }
                }
            }
            op = next;
            if start_op == op {
                break;
            }
        }
        result
    }

    /// `Poly2ContainsPoly1()` upstream. This is potentially very expensive! O(n^2)!
    fn poly2_contains_poly1(&self, out_pt1: usize, out_pt2: usize) -> bool {
        let mut op = out_pt1;
        loop {
            // nb: PointInPolygon returns 0 if false, +1 if true, -1 if pt on polygon
            let res = self.point_in_out_pts(&self.out_pts[op].pt, out_pt2);
            if res >= 0 {
                return res > 0;
            }
            op = self.out_pts[op].next;
            if op == out_pt1 {
                break;
            }
        }
        true
    }

    /// `FirstIsBottomPt()` upstream.
    fn first_is_bottom_pt(&self, btm_pt1: usize, btm_pt2: usize) -> bool {
        let pt1 = self.out_pts[btm_pt1].pt;
        let mut p = self.out_pts[btm_pt1].prev;
        while self.out_pts[p].pt.eq_xy(&pt1) && p != btm_pt1 {
            p = self.out_pts[p].prev;
        }
        let dx1p = get_dx(&pt1, &self.out_pts[p].pt).abs();
        p = self.out_pts[btm_pt1].next;
        while self.out_pts[p].pt.eq_xy(&pt1) && p != btm_pt1 {
            p = self.out_pts[p].next;
        }
        let dx1n = get_dx(&pt1, &self.out_pts[p].pt).abs();

        let pt2 = self.out_pts[btm_pt2].pt;
        p = self.out_pts[btm_pt2].prev;
        while self.out_pts[p].pt.eq_xy(&pt2) && p != btm_pt2 {
            p = self.out_pts[p].prev;
        }
        let dx2p = get_dx(&pt2, &self.out_pts[p].pt).abs();
        p = self.out_pts[btm_pt2].next;
        while self.out_pts[p].pt.eq_xy(&pt2) && p != btm_pt2 {
            p = self.out_pts[p].next;
        }
        let dx2n = get_dx(&pt2, &self.out_pts[p].pt).abs();

        if dx1p.max(dx1n) == dx2p.max(dx2n) && dx1p.min(dx1n) == dx2p.min(dx2n) {
            self.area_out_pts(btm_pt1) > 0.0 // if otherwise identical use orientation
        } else {
            (dx1p >= dx2p && dx1p >= dx2n) || (dx1n >= dx2p && dx1n >= dx2n)
        }
    }

    /// `GetBottomPt()` upstream, called by `get_lowermost_rec()`.
    fn get_bottom_pt(&self, mut pp: usize) -> usize {
        let mut dups: Option<usize> = None;
        let mut p = self.out_pts[pp].next;
        while p != pp {
            let (ppt, pppt) = (self.out_pts[p].pt, self.out_pts[pp].pt);
            if ppt.y() > pppt.y() {
                pp = p;
                dups = None;
            } else if ppt.y() == pppt.y() && ppt.x() <= pppt.x() {
                if ppt.x() < pppt.x() {
                    dups = None;
                    pp = p;
                } else if self.out_pts[p].next != pp && self.out_pts[p].prev != pp {
                    dups = Some(p);
                }
            }
            p = self.out_pts[p].next;
        }
        if let Some(mut d) = dups {
            // there appears to be at least 2 vertices at BottomPt so ...
            while d != p {
                if !self.first_is_bottom_pt(p, d) {
                    pp = d;
                }
                d = self.out_pts[d].next;
                while !self.out_pts[d].pt.eq_xy(&self.out_pts[pp].pt) {
                    d = self.out_pts[d].next;
                }
            }
        }
        pp
    }

    /// `Clipper::DupOutPt()`.
    fn dup_out_pt(&mut self, out_pt: usize, insert_after: bool) -> usize {
        let result = self.allocate_out_pt();
        let (pt, idx) = (self.out_pts[out_pt].pt, self.out_pts[out_pt].idx);
        if insert_after {
            let next = self.out_pts[out_pt].next;
            self.out_pts[result] = OutPt {
                idx,
                pt,
                next,
                prev: out_pt,
            };
            self.out_pts[next].prev = result;
            self.out_pts[out_pt].next = result;
        } else {
            let prev = self.out_pts[out_pt].prev;
            self.out_pts[result] = OutPt {
                idx,
                pt,
                next: out_pt,
                prev,
            };
            self.out_pts[prev].next = result;
            self.out_pts[out_pt].prev = result;
        }
        result
    }

    // ----- joins -----

    /// `Clipper::JoinHorz()`.
    #[allow(clippy::too_many_arguments)]
    fn join_horz(
        &mut self,
        mut op1: usize,
        mut op1b: usize,
        mut op2: usize,
        mut op2b: usize,
        pt: P,
        discard_left: bool,
    ) -> bool {
        let dir1 = if self.out_pts[op1].pt.x() > self.out_pts[op1b].pt.x() {
            Direction::RightToLeft
        } else {
            Direction::LeftToRight
        };
        let dir2 = if self.out_pts[op2].pt.x() > self.out_pts[op2b].pt.x() {
            Direction::RightToLeft
        } else {
            Direction::LeftToRight
        };
        if dir1 == dir2 {
            return false;
        }

        // When DiscardLeft, we want Op1b to be on the Left of Op1, otherwise we
        // want Op1b to be on the Right. (And likewise with Op2 and Op2b.)
        // So, to facilitate this while inserting Op1b and Op2b ...
        // when DiscardLeft, make sure we're AT or RIGHT of Pt before adding Op1b,
        // otherwise make sure we're AT or LEFT of Pt. (Likewise with Op2b.)
        if dir1 == Direction::LeftToRight {
            loop {
                let n = self.out_pts[op1].next;
                let (np, p) = (self.out_pts[n].pt, self.out_pts[op1].pt);
                if np.x() <= pt.x() && np.x() >= p.x() && np.y() == pt.y() {
                    op1 = n;
                } else {
                    break;
                }
            }
            if discard_left && self.out_pts[op1].pt.x() != pt.x() {
                op1 = self.out_pts[op1].next;
            }
            op1b = self.dup_out_pt(op1, !discard_left);
            if !self.out_pts[op1b].pt.eq_xy(&pt) {
                op1 = op1b;
                self.out_pts[op1].pt = pt;
                op1b = self.dup_out_pt(op1, !discard_left);
            }
        } else {
            loop {
                let n = self.out_pts[op1].next;
                let (np, p) = (self.out_pts[n].pt, self.out_pts[op1].pt);
                if np.x() >= pt.x() && np.x() <= p.x() && np.y() == pt.y() {
                    op1 = n;
                } else {
                    break;
                }
            }
            if !discard_left && self.out_pts[op1].pt.x() != pt.x() {
                op1 = self.out_pts[op1].next;
            }
            op1b = self.dup_out_pt(op1, discard_left);
            if !self.out_pts[op1b].pt.eq_xy(&pt) {
                op1 = op1b;
                self.out_pts[op1].pt = pt;
                op1b = self.dup_out_pt(op1, discard_left);
            }
        }

        if dir2 == Direction::LeftToRight {
            loop {
                let n = self.out_pts[op2].next;
                let (np, p) = (self.out_pts[n].pt, self.out_pts[op2].pt);
                if np.x() <= pt.x() && np.x() >= p.x() && np.y() == pt.y() {
                    op2 = n;
                } else {
                    break;
                }
            }
            if discard_left && self.out_pts[op2].pt.x() != pt.x() {
                op2 = self.out_pts[op2].next;
            }
            op2b = self.dup_out_pt(op2, !discard_left);
            if !self.out_pts[op2b].pt.eq_xy(&pt) {
                op2 = op2b;
                self.out_pts[op2].pt = pt;
                op2b = self.dup_out_pt(op2, !discard_left);
            }
        } else {
            loop {
                let n = self.out_pts[op2].next;
                let (np, p) = (self.out_pts[n].pt, self.out_pts[op2].pt);
                if np.x() >= pt.x() && np.x() <= p.x() && np.y() == pt.y() {
                    op2 = n;
                } else {
                    break;
                }
            }
            if !discard_left && self.out_pts[op2].pt.x() != pt.x() {
                op2 = self.out_pts[op2].next;
            }
            op2b = self.dup_out_pt(op2, discard_left);
            if !self.out_pts[op2b].pt.eq_xy(&pt) {
                op2 = op2b;
                self.out_pts[op2].pt = pt;
                op2b = self.dup_out_pt(op2, discard_left);
            }
        }

        if (dir1 == Direction::LeftToRight) == discard_left {
            self.out_pts[op1].prev = op2;
            self.out_pts[op2].next = op1;
            self.out_pts[op1b].next = op2b;
            self.out_pts[op2b].prev = op1b;
        } else {
            self.out_pts[op1].next = op2;
            self.out_pts[op2].prev = op1;
            self.out_pts[op1b].prev = op2b;
            self.out_pts[op2b].next = op1b;
        }
        true
    }

    /// `Clipper::JoinPoints()`.
    fn join_points(&mut self, j: &mut Join<P>, out_rec1: usize, out_rec2: usize) -> bool {
        let mut op1 = j.out_pt1;
        let mut op2 = j.out_pt2;
        let mut op1b;
        let mut op2b;

        // There are 3 kinds of joins for output polygons ...
        // 1. Horizontal joins where Join.OutPt1 & Join.OutPt2 are vertices anywhere
        // along (horizontal) collinear edges (& Join.OffPt is on the same horizontal).
        // 2. Non-horizontal joins where Join.OutPt1 & Join.OutPt2 are at the same
        // location at the Bottom of the overlapping segment (& Join.OffPt is above).
        // 3. StrictSimple joins where edges touch but are not collinear and where
        // Join.OutPt1, Join.OutPt2 & Join.OffPt all share the same point.
        let is_horizontal = self.out_pts[j.out_pt1].pt.y() == j.off_pt.y();

        if is_horizontal
            && j.off_pt.eq_xy(&self.out_pts[j.out_pt1].pt)
            && j.off_pt.eq_xy(&self.out_pts[j.out_pt2].pt)
        {
            // Strictly Simple join ...
            if out_rec1 != out_rec2 {
                return false;
            }
            op1b = self.out_pts[j.out_pt1].next;
            while op1b != op1 && self.out_pts[op1b].pt.eq_xy(&j.off_pt) {
                op1b = self.out_pts[op1b].next;
            }
            let reverse1 = self.out_pts[op1b].pt.y() > j.off_pt.y();
            op2b = self.out_pts[j.out_pt2].next;
            while op2b != op2 && self.out_pts[op2b].pt.eq_xy(&j.off_pt) {
                op2b = self.out_pts[op2b].next;
            }
            let reverse2 = self.out_pts[op2b].pt.y() > j.off_pt.y();
            if reverse1 == reverse2 {
                return false;
            }
            if reverse1 {
                op1b = self.dup_out_pt(op1, false);
                op2b = self.dup_out_pt(op2, true);
                self.out_pts[op1].prev = op2;
                self.out_pts[op2].next = op1;
                self.out_pts[op1b].next = op2b;
                self.out_pts[op2b].prev = op1b;
                j.out_pt1 = op1;
                j.out_pt2 = op1b;
                true
            } else {
                op1b = self.dup_out_pt(op1, true);
                op2b = self.dup_out_pt(op2, false);
                self.out_pts[op1].next = op2;
                self.out_pts[op2].prev = op1;
                self.out_pts[op1b].prev = op2b;
                self.out_pts[op2b].next = op1b;
                j.out_pt1 = op1;
                j.out_pt2 = op1b;
                true
            }
        } else if is_horizontal {
            // treat horizontal joins differently to non-horizontal joins since with
            // them we're not yet sure where the overlapping is. OutPt1.Pt & OutPt2.Pt
            // may be anywhere along the horizontal edge.
            op1b = op1;
            loop {
                let p = self.out_pts[op1].prev;
                if self.out_pts[p].pt.y() == self.out_pts[op1].pt.y() && p != op1b && p != op2 {
                    op1 = p;
                } else {
                    break;
                }
            }
            loop {
                let n = self.out_pts[op1b].next;
                if self.out_pts[n].pt.y() == self.out_pts[op1b].pt.y() && n != op1 && n != op2 {
                    op1b = n;
                } else {
                    break;
                }
            }
            if self.out_pts[op1b].next == op1 || self.out_pts[op1b].next == op2 {
                return false; // a flat 'polygon'
            }

            op2b = op2;
            loop {
                let p = self.out_pts[op2].prev;
                if self.out_pts[p].pt.y() == self.out_pts[op2].pt.y() && p != op2b && p != op1b {
                    op2 = p;
                } else {
                    break;
                }
            }
            loop {
                let n = self.out_pts[op2b].next;
                if self.out_pts[n].pt.y() == self.out_pts[op2b].pt.y() && n != op2 && n != op1 {
                    op2b = n;
                } else {
                    break;
                }
            }
            if self.out_pts[op2b].next == op2 || self.out_pts[op2b].next == op1 {
                return false; // a flat 'polygon'
            }

            // Op1 --> Op1b & Op2 --> Op2b are the extremites of the horizontal edges
            let (ok, left, right) = get_overlap(
                self.out_pts[op1].pt.x(),
                self.out_pts[op1b].pt.x(),
                self.out_pts[op2].pt.x(),
                self.out_pts[op2b].pt.x(),
            );
            if !ok {
                return false;
            }

            // DiscardLeftSide: when overlapping edges are joined, a spike will created
            // which needs to be cleaned up. However, we don't want Op1 or Op2 caught up
            // on the discard Side as either may still be needed for other joins ...
            let (pt, discard_left_side);
            let (p1, p1b, p2, p2b) = (
                self.out_pts[op1].pt,
                self.out_pts[op1b].pt,
                self.out_pts[op2].pt,
                self.out_pts[op2b].pt,
            );
            if p1.x() >= left && p1.x() <= right {
                pt = p1;
                discard_left_side = p1.x() > p1b.x();
            } else if p2.x() >= left && p2.x() <= right {
                pt = p2;
                discard_left_side = p2.x() > p2b.x();
            } else if p1b.x() >= left && p1b.x() <= right {
                pt = p1b;
                discard_left_side = p1b.x() > p1.x();
            } else {
                pt = p2b;
                discard_left_side = p2b.x() > p2.x();
            }
            j.out_pt1 = op1;
            j.out_pt2 = op2;
            self.join_horz(op1, op1b, op2, op2b, pt, discard_left_side)
        } else {
            // nb: For non-horizontal joins ...
            //    1. Jr.OutPt1.Pt.y() == Jr.OutPt2.Pt.y()
            //    2. Jr.OutPt1.Pt > Jr.OffPt.y()

            // make sure the polygons are correctly oriented ...
            op1b = self.out_pts[op1].next;
            while self.out_pts[op1b].pt.eq_xy(&self.out_pts[op1].pt) && op1b != op1 {
                op1b = self.out_pts[op1b].next;
            }
            let reverse1 = self.out_pts[op1b].pt.y() > self.out_pts[op1].pt.y()
                || !slopes_equal3(
                    &self.out_pts[op1].pt,
                    &self.out_pts[op1b].pt,
                    &j.off_pt,
                    self.use_full_range,
                );
            if reverse1 {
                op1b = self.out_pts[op1].prev;
                while self.out_pts[op1b].pt.eq_xy(&self.out_pts[op1].pt) && op1b != op1 {
                    op1b = self.out_pts[op1b].prev;
                }
                if self.out_pts[op1b].pt.y() > self.out_pts[op1].pt.y()
                    || !slopes_equal3(
                        &self.out_pts[op1].pt,
                        &self.out_pts[op1b].pt,
                        &j.off_pt,
                        self.use_full_range,
                    )
                {
                    return false;
                }
            }
            op2b = self.out_pts[op2].next;
            while self.out_pts[op2b].pt.eq_xy(&self.out_pts[op2].pt) && op2b != op2 {
                op2b = self.out_pts[op2b].next;
            }
            let reverse2 = self.out_pts[op2b].pt.y() > self.out_pts[op2].pt.y()
                || !slopes_equal3(
                    &self.out_pts[op2].pt,
                    &self.out_pts[op2b].pt,
                    &j.off_pt,
                    self.use_full_range,
                );
            if reverse2 {
                op2b = self.out_pts[op2].prev;
                while self.out_pts[op2b].pt.eq_xy(&self.out_pts[op2].pt) && op2b != op2 {
                    op2b = self.out_pts[op2b].prev;
                }
                if self.out_pts[op2b].pt.y() > self.out_pts[op2].pt.y()
                    || !slopes_equal3(
                        &self.out_pts[op2].pt,
                        &self.out_pts[op2b].pt,
                        &j.off_pt,
                        self.use_full_range,
                    )
                {
                    return false;
                }
            }

            if op1b == op1 || op2b == op2 || op1b == op2b || (out_rec1 == out_rec2 && reverse1 == reverse2) {
                return false;
            }

            if reverse1 {
                op1b = self.dup_out_pt(op1, false);
                op2b = self.dup_out_pt(op2, true);
                self.out_pts[op1].prev = op2;
                self.out_pts[op2].next = op1;
                self.out_pts[op1b].next = op2b;
                self.out_pts[op2b].prev = op1b;
                j.out_pt1 = op1;
                j.out_pt2 = op1b;
                true
            } else {
                op1b = self.dup_out_pt(op1, true);
                op2b = self.dup_out_pt(op2, false);
                self.out_pts[op1].next = op2;
                self.out_pts[op2].prev = op1;
                self.out_pts[op1b].prev = op2b;
                self.out_pts[op2b].next = op1b;
                j.out_pt1 = op1;
                j.out_pt2 = op1b;
                true
            }
        }
    }

    /// `ParseFirstLeft()` upstream.
    fn parse_first_left(&self, mut first_left: Option<usize>) -> Option<usize> {
        while let Some(fl) = first_left {
            if self.poly_outs[fl].pts.is_some() {
                break;
            }
            first_left = self.poly_outs[fl].first_left;
        }
        first_left
    }

    /// `Clipper::FixupFirstLefts1()`: tests if NewOutRec contains the polygon before
    /// reassigning FirstLeft. This is potentially very expensive! O(n^3)!
    fn fixup_first_lefts1(&mut self, old_out_rec: usize, new_out_rec: usize) {
        for i in 0..self.poly_outs.len() {
            let first_left = self.parse_first_left(self.poly_outs[i].first_left);
            if let Some(pts) = self.poly_outs[i].pts {
                if first_left == Some(old_out_rec)
                    && self.poly2_contains_poly1(pts, self.poly_outs[new_out_rec].pts.expect("pts"))
                {
                    self.poly_outs[i].first_left = Some(new_out_rec);
                }
            }
        }
    }

    /// `Clipper::FixupFirstLefts2()`: a polygon has split into two such that one is
    /// now the inner of the other. It's possible that these polygons now wrap
    /// around other polygons, so check every polygon that's also contained by
    /// OuterOutRec's FirstLeft container (including 0) to see if they've become
    /// inner to the new inner polygon ...
    fn fixup_first_lefts2(&mut self, inner_out_rec: usize, outer_out_rec: usize) {
        let orfl = self.poly_outs[outer_out_rec].first_left;
        for i in 0..self.poly_outs.len() {
            let Some(pts) = self.poly_outs[i].pts else {
                continue;
            };
            if i == outer_out_rec || i == inner_out_rec {
                continue;
            }
            let first_left = self.parse_first_left(self.poly_outs[i].first_left);
            if first_left != orfl && first_left != Some(inner_out_rec) && first_left != Some(outer_out_rec) {
                continue;
            }
            if self.poly2_contains_poly1(pts, self.poly_outs[inner_out_rec].pts.expect("pts")) {
                self.poly_outs[i].first_left = Some(inner_out_rec);
            } else if self.poly2_contains_poly1(pts, self.poly_outs[outer_out_rec].pts.expect("pts")) {
                self.poly_outs[i].first_left = Some(outer_out_rec);
            } else if self.poly_outs[i].first_left == Some(inner_out_rec)
                || self.poly_outs[i].first_left == Some(outer_out_rec)
            {
                self.poly_outs[i].first_left = orfl;
            }
        }
    }

    /// `Clipper::FixupFirstLefts3()`: reassigns FirstLeft WITHOUT testing if
    /// NewOutRec contains the polygon.
    fn fixup_first_lefts3(&mut self, old_out_rec: usize, new_out_rec: usize) {
        for i in 0..self.poly_outs.len() {
            let first_left = self.parse_first_left(self.poly_outs[i].first_left);
            if self.poly_outs[i].pts.is_some() && first_left == Some(old_out_rec) {
                self.poly_outs[i].first_left = Some(new_out_rec);
            }
        }
    }

    /// `Clipper::JoinCommonEdges()`.
    fn join_common_edges(&mut self) {
        for ji in 0..self.joins.len() {
            let mut join = self.joins[ji];
            let out_rec1 = self.get_out_rec(self.out_pts[join.out_pt1].idx);
            let mut out_rec2 = self.get_out_rec(self.out_pts[join.out_pt2].idx);

            if self.poly_outs[out_rec1].pts.is_none() || self.poly_outs[out_rec2].pts.is_none() {
                continue;
            }
            if self.poly_outs[out_rec1].is_open || self.poly_outs[out_rec2].is_open {
                continue;
            }

            // get the polygon fragment with the correct hole state (FirstLeft)
            // before calling JoinPoints() ...
            let hole_state_rec = if out_rec1 == out_rec2 {
                out_rec1
            } else if self.out_rec1_right_of_out_rec2(out_rec1, out_rec2) {
                out_rec2
            } else if self.out_rec1_right_of_out_rec2(out_rec2, out_rec1) {
                out_rec1
            } else {
                self.get_lowermost_rec(out_rec1, out_rec2)
            };

            if !self.join_points(&mut join, out_rec1, out_rec2) {
                continue;
            }
            self.joins[ji] = join;

            if out_rec1 == out_rec2 {
                // instead of joining two polygons, we've just created a new one by
                // splitting one polygon into two.
                self.poly_outs[out_rec1].pts = Some(join.out_pt1);
                self.poly_outs[out_rec1].bottom_pt = None;
                out_rec2 = self.create_out_rec();
                self.poly_outs[out_rec2].pts = Some(join.out_pt2);

                // update all OutRec2.Pts Idx's ...
                self.update_out_pt_idxs(out_rec2);

                let (pts1, pts2) = (join.out_pt1, join.out_pt2);
                if self.poly2_contains_poly1(pts2, pts1) {
                    // outRec1 contains outRec2 ...
                    self.poly_outs[out_rec2].is_hole = !self.poly_outs[out_rec1].is_hole;
                    self.poly_outs[out_rec2].first_left = Some(out_rec1);

                    // For each m_PolyOuts, replace FirstLeft from outRec2 to outRec1.
                    if self.using_poly_tree {
                        self.fixup_first_lefts2(out_rec2, out_rec1);
                    }

                    if (self.poly_outs[out_rec2].is_hole ^ self.reverse_output)
                        == (self.area_out_pts(pts2) > 0.0)
                    {
                        self.reverse_poly_pt_links(pts2);
                    }
                } else if self.poly2_contains_poly1(pts1, pts2) {
                    // outRec2 contains outRec1 ...
                    self.poly_outs[out_rec2].is_hole = self.poly_outs[out_rec1].is_hole;
                    self.poly_outs[out_rec1].is_hole = !self.poly_outs[out_rec2].is_hole;
                    self.poly_outs[out_rec2].first_left = self.poly_outs[out_rec1].first_left;
                    self.poly_outs[out_rec1].first_left = Some(out_rec2);

                    // For each m_PolyOuts, replace FirstLeft from outRec1 to outRec2.
                    if self.using_poly_tree {
                        self.fixup_first_lefts2(out_rec1, out_rec2);
                    }

                    if (self.poly_outs[out_rec1].is_hole ^ self.reverse_output)
                        == (self.area_out_pts(pts1) > 0.0)
                    {
                        self.reverse_poly_pt_links(pts1);
                    }
                } else {
                    // the 2 polygons are completely separate ...
                    self.poly_outs[out_rec2].is_hole = self.poly_outs[out_rec1].is_hole;
                    self.poly_outs[out_rec2].first_left = self.poly_outs[out_rec1].first_left;

                    // fixup FirstLeft pointers that may need reassigning to OutRec2
                    // For each polygon of m_PolyOuts, replace FirstLeft from outRec1 to
                    // outRec2 if the polygon is inside outRec2.
                    // This is potentially very expensive! O(n^3)!
                    if self.using_poly_tree {
                        self.fixup_first_lefts1(out_rec1, out_rec2);
                    }
                }
            } else {
                // joined 2 polygons together ...
                self.poly_outs[out_rec2].pts = None;
                self.poly_outs[out_rec2].bottom_pt = None;
                self.poly_outs[out_rec2].idx = self.poly_outs[out_rec1].idx;

                self.poly_outs[out_rec1].is_hole = self.poly_outs[hole_state_rec].is_hole;
                if hole_state_rec == out_rec2 {
                    self.poly_outs[out_rec1].first_left = self.poly_outs[out_rec2].first_left;
                }
                self.poly_outs[out_rec2].first_left = Some(out_rec1);

                // For each m_PolyOuts, replace FirstLeft from outRec2 to outRec1.
                if self.using_poly_tree {
                    self.fixup_first_lefts3(out_rec2, out_rec1);
                }
            }
        }
    }

    /// `UpdateOutPtIdxs()` upstream: make all points of outrec point to outrec.Idx.
    fn update_out_pt_idxs(&mut self, outrec: usize) {
        let start = self.poly_outs[outrec].pts.expect("pts");
        let idx = self.poly_outs[outrec].idx;
        let mut op = start;
        loop {
            self.out_pts[op].idx = idx;
            op = self.out_pts[op].prev;
            if op == start {
                break;
            }
        }
    }

    /// `Clipper::DoSimplePolygons()`: for each polygon, search for exactly duplicate
    /// non-successive points. If such a point is found, the loop is split into two
    /// pieces. Search for the duplicate points is O(n^2)!
    fn do_simple_polygons(&mut self) {
        let mut i = 0;
        while i < self.poly_outs.len() {
            let outrec = i;
            i += 1;
            let Some(start) = self.poly_outs[outrec].pts else {
                continue;
            };
            if self.poly_outs[outrec].is_open {
                continue;
            }
            let mut op = start;
            loop {
                // for each Pt in Polygon until duplicate found do ...
                let mut op2 = self.out_pts[op].next;
                while op2 != self.poly_outs[outrec].pts.expect("pts") {
                    if self.out_pts[op].pt.eq_xy(&self.out_pts[op2].pt)
                        && self.out_pts[op2].next != op
                        && self.out_pts[op2].prev != op
                    {
                        // split the polygon into two ...
                        let op3 = self.out_pts[op].prev;
                        let op4 = self.out_pts[op2].prev;
                        self.out_pts[op].prev = op4;
                        self.out_pts[op4].next = op;
                        self.out_pts[op2].prev = op3;
                        self.out_pts[op3].next = op2;

                        self.poly_outs[outrec].pts = Some(op);
                        let outrec2 = self.create_out_rec();
                        self.poly_outs[outrec2].pts = Some(op2);
                        self.update_out_pt_idxs(outrec2);
                        if self.poly2_contains_poly1(op2, op) {
                            // OutRec2 is contained by OutRec1 ...
                            self.poly_outs[outrec2].is_hole = !self.poly_outs[outrec].is_hole;
                            self.poly_outs[outrec2].first_left = Some(outrec);
                            // For each m_PolyOuts, replace FirstLeft from outRec2 to outrec.
                            if self.using_poly_tree {
                                self.fixup_first_lefts2(outrec2, outrec);
                            }
                        } else if self.poly2_contains_poly1(op, op2) {
                            // OutRec1 is contained by OutRec2 ...
                            self.poly_outs[outrec2].is_hole = self.poly_outs[outrec].is_hole;
                            self.poly_outs[outrec].is_hole = !self.poly_outs[outrec2].is_hole;
                            self.poly_outs[outrec2].first_left = self.poly_outs[outrec].first_left;
                            self.poly_outs[outrec].first_left = Some(outrec2);
                            // For each m_PolyOuts, replace FirstLeft from outrec to outrec2.
                            if self.using_poly_tree {
                                self.fixup_first_lefts2(outrec, outrec2);
                            }
                        } else {
                            // the 2 polygons are separate ...
                            self.poly_outs[outrec2].is_hole = self.poly_outs[outrec].is_hole;
                            self.poly_outs[outrec2].first_left = self.poly_outs[outrec].first_left;
                            // For each polygon of m_PolyOuts, replace FirstLeft from outrec to
                            // outrec2 if the polygon is inside outRec2.
                            // This is potentially very expensive! O(n^3)!
                            if self.using_poly_tree {
                                self.fixup_first_lefts1(outrec, outrec2);
                            }
                        }
                        op2 = op; // ie get ready for the Next iteration
                    }
                    op2 = self.out_pts[op2].next;
                }
                op = self.out_pts[op].next;
                if op == self.poly_outs[outrec].pts.expect("pts") {
                    break;
                }
            }
        }
    }
}
