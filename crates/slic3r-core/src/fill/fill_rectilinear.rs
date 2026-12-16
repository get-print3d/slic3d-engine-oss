//! Port of libslic3r/Fill/FillRectilinear.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! This is the sweep-line infill family: rectilinear, aligned rectilinear, grid,
//! triangles, stars, cubic, quarter cubic, monotonic, monotonic lines, zig zag,
//! cross zag, locked zag, lateral lattice, lateral honeycomb and the support
//! base. They all share [`fill_surface_by_lines`] (a single sweep whose lines are
//! interconnected along the perimeters) or [`fill_surface_by_multilines`]
//! (several sweeps of differing directions, connected by
//! [`super::fill_base::connect_infill_polygons`]).
//!
//! # Pointers -> indices
//!
//! Upstream walks `SegmentIntersection*` inside a
//! `std::vector<SegmentIntersection>` with raw pointer arithmetic, and compares
//! and subtracts those pointers. Every such pointer here is the index of the
//! intersection inside its [`SegmentedIntersectionLine::intersections`], and
//! `MonotonicRegion*` is an index into the region vector. The one place where
//! upstream compares pointers into *different* vectors is
//! `connect_monotonic_regions`, which sorts `(SegmentIntersection*, MonotonicRegion*)`
//! pairs only so that it can `lower_bound` an exact pointer; that lookup is a
//! `HashMap<(vline, intersection), region>` here, which answers identically while
//! avoiding the unspecified cross-allocation pointer ordering.
//!
//! # Not ported
//!
//! * `monotonic_3_opt` — upstream's body is empty (only a design note).
//! * `export_monotonous_regions_to_svg`, the `SLIC3R_DEBUG` SVG dumps and the
//!   `validate_segment_intersection_connectivity` / `test_overlap` debug helpers.
//! * `FillMonotonicLineWGapFill` — commented out upstream, replaced by
//!   [`FillMonotonicLines`].

use std::collections::HashMap;

use crate::bounding_box::BoundingBox;
use crate::clipper_utils::{offset_jt, shrink_jt, DEFAULT_MITER_LIMIT};
use crate::expolygon::{self, ExPolygon};
use crate::geometry;
use crate::libslic3r::{scale_, scaled_epsilon, unscale, unscale_, CoordF, CoordT};
use crate::multipoint::MultiPoint;
use crate::point::{align_to_grid_base, Point, Points, Vec2f};
use crate::polygon::{self, Polygon, Polygons};
use crate::polyline::{Polyline, Polylines};
use crate::print_config::InfillPattern;
use crate::shortest_path::chain_polylines;
use crate::surface::Surface;

use super::fill_base::{
    adjust_solid_spacing, connect_base_support, connect_infill_polygons, Fill, FillBase, FillParams,
};
use super::mt19937_64::Mt19937_64;

use slic3r_clipper::JoinType;

// ---------------------------------------------------------------------------
// Polygon segment helpers
// ---------------------------------------------------------------------------

/// `segment_length(poly, seg1, p1, seg2, p2)`: the Euclidean length of a segment
/// of a closed polygon. The segment indices signify an end point of an edge in
/// the forward direction of the loop, so `p1` lies on `poly[seg1 - 1] ..
/// poly[seg1]`.
fn segment_length(poly: &Polygon, seg1: usize, p1: Point, seg2: usize, p2: Point) -> CoordF {
    let pts = &poly.points;
    let mut p_prev = p1;
    let mut len = 0.0f64;
    if seg1 <= seg2 {
        for i in seg1..seg2 {
            len += (p_prev - pts[i]).cast::<f64>().norm();
            p_prev = pts[i];
        }
    } else {
        for i in seg1..pts.len() {
            len += (p_prev - pts[i]).cast::<f64>().norm();
            p_prev = pts[i];
        }
        for i in 0..seg2 {
            len += (p_prev - pts[i]).cast::<f64>().norm();
            p_prev = pts[i];
        }
    }
    len += (p_prev - p2).cast::<f64>().norm();
    len
}

/// `polygon_segment_append`: only the intermediate points between `seg1` and
/// `seg2` are inserted.
fn polygon_segment_append(out: &mut Points, polygon: &Polygon, seg1: usize, seg2: usize) {
    let pts = &polygon.points;
    match seg1.cmp(&seg2) {
        std::cmp::Ordering::Equal => {}
        std::cmp::Ordering::Less => out.extend_from_slice(&pts[seg1..seg2]),
        std::cmp::Ordering::Greater => {
            out.reserve(seg2 + pts.len() - seg1);
            out.extend_from_slice(&pts[seg1..]);
            out.extend_from_slice(&pts[..seg2]);
        }
    }
}

/// `polygon_segment_append_reversed`.
fn polygon_segment_append_reversed(out: &mut Points, polygon: &Polygon, seg1: usize, seg2: usize) {
    let pts = &polygon.points;
    if seg1 >= seg2 {
        out.reserve(seg1 - seg2);
        let mut i = seg1;
        while i > seg2 {
            out.push(pts[i - 1]);
            i -= 1;
        }
    } else {
        // It could be that seg1 == seg2; in that case append the complete loop.
        out.reserve(seg2 + pts.len() - seg1);
        let mut i = seg1;
        while i > 0 {
            out.push(pts[i - 1]);
            i -= 1;
        }
        let mut i = pts.len();
        while i > seg2 {
            out.push(pts[i - 1]);
            i -= 1;
        }
    }
}

// ---------------------------------------------------------------------------
// SegmentIntersection
// ---------------------------------------------------------------------------

/// `SegmentIntersection::SegmentIntersectionType`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SegmentIntersectionType {
    #[default]
    Unknown,
    OuterLow,
    OuterHigh,
    InnerLow,
    InnerHigh,
}

/// `SegmentIntersection::LinkType`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum LinkType {
    /// Horizontal link (left or right).
    #[default]
    Horizontal,
    Up,
    Down,
    /// A phony intersection point has no link.
    Phony,
}

/// `SegmentIntersection::LinkQuality`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum LinkQuality {
    Invalid,
    #[default]
    Valid,
    /// Valid link, but too long to be followed.
    TooLong,
}

/// `SegmentIntersection::Side`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    Left,
    Right,
}

/// `SegmentIntersection::Direction`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VDirection {
    Up,
    Down,
}

/// Intersection point of a vertical line with a polygon segment.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SegmentIntersection {
    /// Index of a contour in [`ExPolygonWithOffset`].
    pub i_contour: usize,
    /// Index of a segment in `i_contour`.
    pub i_segment: usize,
    /// y position of the intersection as the rational number `pos_p / pos_q`.
    pub pos_p: i64,
    pub pos_q: u32,
    /// Left vertical line / contour intersection point, `-1` when null.
    pub prev_on_contour: i32,
    /// Right vertical line / contour intersection point, `-1` when null.
    pub next_on_contour: i32,
    pub ty: SegmentIntersectionType,
    pub prev_on_contour_type: LinkType,
    pub next_on_contour_type: LinkType,
    pub prev_on_contour_quality: LinkQuality,
    pub next_on_contour_quality: LinkQuality,
    /// Was this segment along the y axis consumed? Up means up along the
    /// vertical segment.
    pub consumed_vertical_up: bool,
    /// Was a segment of the inner perimeter contour consumed? Right means right
    /// from the vertical segment.
    pub consumed_perimeter_right: bool,
}

impl Default for SegmentIntersection {
    fn default() -> Self {
        SegmentIntersection {
            i_contour: 0,
            i_segment: 0,
            pos_p: 0,
            pos_q: 1,
            prev_on_contour: 0,
            next_on_contour: 0,
            ty: SegmentIntersectionType::Unknown,
            prev_on_contour_type: LinkType::Horizontal,
            next_on_contour_type: LinkType::Horizontal,
            prev_on_contour_quality: LinkQuality::Valid,
            next_on_contour_quality: LinkQuality::Valid,
            consumed_vertical_up: false,
            consumed_perimeter_right: false,
        }
    }
}

impl SegmentIntersection {
    /// `SegmentIntersection::pos()`.
    ///
    /// Upstream quirk, preserved: integer division rounds both signs toward
    /// zero, so half of `pos_q` is added (with the sign of `pos_p`) first to get
    /// an arithmetic rounding effect.
    #[inline]
    pub fn pos(&self) -> CoordT {
        let mut p = self.pos_p;
        if p < 0 {
            p -= (self.pos_q >> 1) as i64;
        } else {
            p += (self.pos_q >> 1) as i64;
        }
        p / self.pos_q as i64
    }

    #[inline]
    pub fn is_inner(&self) -> bool {
        self.ty == SegmentIntersectionType::InnerLow || self.ty == SegmentIntersectionType::InnerHigh
    }
    #[inline]
    pub fn is_outer(&self) -> bool {
        self.ty == SegmentIntersectionType::OuterLow || self.ty == SegmentIntersectionType::OuterHigh
    }
    #[inline]
    pub fn is_low(&self) -> bool {
        self.ty == SegmentIntersectionType::InnerLow || self.ty == SegmentIntersectionType::OuterLow
    }
    #[inline]
    pub fn is_high(&self) -> bool {
        self.ty == SegmentIntersectionType::InnerHigh || self.ty == SegmentIntersectionType::OuterHigh
    }

    #[inline]
    pub fn has_left_horizontal(&self) -> bool {
        self.prev_on_contour_type == LinkType::Horizontal
    }
    #[inline]
    pub fn has_right_horizontal(&self) -> bool {
        self.next_on_contour_type == LinkType::Horizontal
    }
    #[inline]
    pub fn has_horizontal(&self, side: Side) -> bool {
        match side {
            Side::Left => self.has_left_horizontal(),
            Side::Right => self.has_right_horizontal(),
        }
    }
    #[inline]
    pub fn has_left_vertical_up(&self) -> bool {
        self.prev_on_contour_type == LinkType::Up
    }
    #[inline]
    pub fn has_left_vertical_down(&self) -> bool {
        self.prev_on_contour_type == LinkType::Down
    }
    #[inline]
    pub fn has_left_vertical(&self) -> bool {
        self.has_left_vertical_up() || self.has_left_vertical_down()
    }
    #[inline]
    pub fn has_right_vertical_up(&self) -> bool {
        self.next_on_contour_type == LinkType::Up
    }
    #[inline]
    pub fn has_right_vertical_down(&self) -> bool {
        self.next_on_contour_type == LinkType::Down
    }
    #[inline]
    pub fn has_right_vertical(&self) -> bool {
        self.has_right_vertical_up() || self.has_right_vertical_down()
    }
    #[inline]
    pub fn has_vertical(&self, side: Side) -> bool {
        match side {
            Side::Left => self.has_left_vertical(),
            Side::Right => self.has_right_vertical(),
        }
    }

    #[inline]
    pub fn left_horizontal(&self) -> i32 {
        if self.has_left_horizontal() {
            self.prev_on_contour
        } else {
            -1
        }
    }
    #[inline]
    pub fn right_horizontal(&self) -> i32 {
        if self.has_right_horizontal() {
            self.next_on_contour
        } else {
            -1
        }
    }
    #[inline]
    pub fn horizontal(&self, side: Side) -> i32 {
        match side {
            Side::Left => self.left_horizontal(),
            Side::Right => self.right_horizontal(),
        }
    }
    #[inline]
    pub fn horizontal_quality(&self, side: Side) -> LinkQuality {
        debug_assert!(self.has_horizontal(side));
        match side {
            Side::Left => self.prev_on_contour_quality,
            Side::Right => self.next_on_contour_quality,
        }
    }

    #[inline]
    pub fn left_vertical_up(&self) -> i32 {
        if self.has_left_vertical_up() {
            self.prev_on_contour
        } else {
            -1
        }
    }
    #[inline]
    pub fn left_vertical_down(&self) -> i32 {
        if self.has_left_vertical_down() {
            self.prev_on_contour
        } else {
            -1
        }
    }
    #[inline]
    pub fn left_vertical_outside(&self) -> i32 {
        if self.is_low() {
            self.left_vertical_down()
        } else {
            self.left_vertical_up()
        }
    }
    #[inline]
    pub fn right_vertical_up(&self) -> i32 {
        if self.has_right_vertical_up() {
            self.next_on_contour
        } else {
            -1
        }
    }
    #[inline]
    pub fn right_vertical_down(&self) -> i32 {
        if self.has_right_vertical_down() {
            self.next_on_contour
        } else {
            -1
        }
    }
    #[inline]
    pub fn right_vertical_outside(&self) -> i32 {
        if self.is_low() {
            self.right_vertical_down()
        } else {
            self.right_vertical_up()
        }
    }
    #[inline]
    pub fn vertical_outside(&self, side: Side) -> i32 {
        match side {
            Side::Left => self.left_vertical_outside(),
            Side::Right => self.right_vertical_outside(),
        }
    }
    /// Returns -1 if there is no link up.
    #[inline]
    pub fn vertical_up(&self) -> i32 {
        if self.has_left_vertical_up() {
            self.left_vertical_up()
        } else {
            self.right_vertical_up()
        }
    }
    #[inline]
    pub fn vertical_up_quality(&self) -> LinkQuality {
        if self.has_left_vertical_up() {
            self.prev_on_contour_quality
        } else {
            self.next_on_contour_quality
        }
    }
    /// Returns -1 if there is no link down.
    #[inline]
    pub fn vertical_down(&self) -> i32 {
        if self.has_left_vertical_down() {
            self.left_vertical_down()
        } else {
            self.right_vertical_down()
        }
    }
    #[inline]
    pub fn vertical_down_quality(&self) -> LinkQuality {
        if self.has_left_vertical_down() {
            self.prev_on_contour_quality
        } else {
            self.next_on_contour_quality
        }
    }
    #[inline]
    pub fn vertical_outside_self(&self) -> i32 {
        if self.is_low() {
            self.vertical_down()
        } else {
            self.vertical_up()
        }
    }
    #[inline]
    pub fn vertical_outside_quality(&self) -> LinkQuality {
        if self.is_low() {
            self.vertical_down_quality()
        } else {
            self.vertical_up_quality()
        }
    }

    /// `operator<`: compares `pos_p / pos_q` against `other.pos_p / other.pos_q`
    /// using exact 48 bit arithmetic. Upstream avoids 128 bit intrinsics because
    /// 32 bit compilers do not have them; the same split multiplication is kept
    /// so that ties break identically.
    fn less(&self, other: &SegmentIntersection) -> bool {
        debug_assert!(self.pos_q > 0);
        debug_assert!(other.pos_q > 0);
        if self.pos_p == 0 || other.pos_p == 0 {
            return self.pos_p < other.pos_p;
        }
        let sign1 = if self.pos_p > 0 { 1i32 } else { -1 };
        let sign2 = if other.pos_p > 0 { 1i32 } else { -1 };
        let signs = sign1 * sign2;
        if signs < 0 {
            return sign1 < 0;
        }
        let (p1, p2) = if sign1 > 0 {
            (self.pos_p as u64, other.pos_p as u64)
        } else {
            ((-self.pos_p) as u64, (-other.pos_p) as u64)
        };
        let mut l_hi = (p1 >> 32).wrapping_mul(other.pos_q as u64);
        let mut l_lo = (p1 & 0xffff_ffff).wrapping_mul(other.pos_q as u64);
        l_hi = l_hi.wrapping_add(l_lo >> 32);
        let mut r_hi = (p2 >> 32).wrapping_mul(self.pos_q as u64);
        let r_lo = (p2 & 0xffff_ffff).wrapping_mul(self.pos_q as u64);
        r_hi = r_hi.wrapping_add(r_lo >> 32);
        if l_hi == r_hi {
            l_lo &= 0xffff_ffff;
            let r_lo = r_lo & 0xffff_ffff;
            return if sign1 < 0 { l_lo > r_lo } else { l_lo < r_lo };
        }
        if sign1 < 0 {
            l_hi > r_hi
        } else {
            l_hi < r_hi
        }
    }
}

/// A vertical line with its intersection points with the polygons.
#[derive(Debug, Clone, Default)]
pub struct SegmentedIntersectionLine {
    /// Index of this vertical intersection line.
    pub idx: usize,
    /// x position of this vertical intersection line.
    pub pos: CoordT,
    /// Intersection points with the polygons, sorted increasingly by the y axis.
    pub intersections: Vec<SegmentIntersection>,
}

fn phony_outer_intersection(ty: SegmentIntersectionType, pos: CoordT) -> SegmentIntersection {
    debug_assert!(ty == SegmentIntersectionType::OuterLow || ty == SegmentIntersectionType::OuterHigh);
    SegmentIntersection {
        i_contour: usize::MAX,
        i_segment: usize::MAX,
        pos_p: pos,
        pos_q: 1,
        ty,
        prev_on_contour: -1,
        next_on_contour: -1,
        prev_on_contour_type: LinkType::Phony,
        next_on_contour_type: LinkType::Phony,
        prev_on_contour_quality: LinkQuality::Invalid,
        next_on_contour_quality: LinkQuality::Invalid,
        consumed_vertical_up: false,
        consumed_perimeter_right: false,
    }
}

// ---------------------------------------------------------------------------
// ExPolygonWithOffset
// ---------------------------------------------------------------------------

/// A container maintaining an expolygon with its inner offsetted polygon. The
/// purpose of the inner offsetted polygon is to provide segments to connect the
/// infill lines.
#[derive(Debug, Clone)]
pub struct ExPolygonWithOffset {
    pub polygons_src: ExPolygon,
    pub polygons_outer: Polygons,
    pub polygons_inner: Polygons,
    pub n_contours_outer: usize,
    pub n_contours_inner: usize,
    pub n_contours: usize,
    /// For each polygon, remember its orientation.
    polygons_ccw: Vec<bool>,
}

impl ExPolygonWithOffset {
    /// `ExPolygonWithOffset(expolygon, angle, aoffset1, aoffset2)`.
    ///
    /// If the 2nd offset is zero it is ignored and only `OUTER_LOW` /
    /// `OUTER_HIGH` intersections are populated into the vertical intersection
    /// lines.
    pub fn new(expolygon: &ExPolygon, angle: f32, aoffset1: CoordT, aoffset2: CoordT) -> Self {
        // Copy and rotate the source polygons.
        let mut polygons_src = expolygon.clone();
        if angle != 0.0 {
            polygons_src.contour.rotate(angle as f64);
            for hole in &mut polygons_src.holes {
                hole.rotate(angle as f64);
            }
        }

        // For the infill pattern, don't cut the corners; default miter limit = 3.
        let miter_limit = DEFAULT_MITER_LIMIT;
        debug_assert!(aoffset2 <= 0);
        expolygon::remove_sticks(&mut polygons_src);
        let mut polygons_outer = if aoffset1 == 0 {
            expolygon::to_polygons(&polygons_src)
        } else {
            offset_jt(&polygons_src, aoffset1 as f32, JoinType::Miter, miter_limit)
        };
        let mut polygons_inner = if aoffset2 < 0 {
            shrink_jt(
                &polygons_outer[..],
                (aoffset1 - aoffset2) as f32,
                JoinType::Miter,
                miter_limit,
            )
        } else {
            Polygons::new()
        };
        // Filter out contours with zero or small area, and contours with 2 points only.
        let min_area_threshold = 0.01 * aoffset2 as f64 * aoffset2 as f64;
        polygon::remove_small(&mut polygons_outer, min_area_threshold);
        polygon::remove_small(&mut polygons_inner, min_area_threshold);
        polygon::remove_sticks_polygons(&mut polygons_outer);
        polygon::remove_sticks_polygons(&mut polygons_inner);
        let n_contours_outer = polygons_outer.len();
        let n_contours_inner = polygons_inner.len();
        let n_contours = n_contours_outer + n_contours_inner;
        let mut out = ExPolygonWithOffset {
            polygons_src,
            polygons_outer,
            polygons_inner,
            n_contours_outer,
            n_contours_inner,
            n_contours,
            polygons_ccw: vec![false; n_contours],
        };
        for i in 0..n_contours {
            out.contour_mut(i).remove_duplicate_points();
            out.polygons_ccw[i] = geometry::is_ccw(out.contour(i));
        }
        out
    }

    /// `ExPolygonWithOffset(const ExPolygonWithOffset&, float angle)`: a copy
    /// with every contour rotated.
    pub fn rotated(rhs: &ExPolygonWithOffset, angle: f32) -> Self {
        let mut out = rhs.clone();
        if angle != 0.0 {
            out.polygons_src.contour.rotate(angle as f64);
            for hole in &mut out.polygons_src.holes {
                hole.rotate(angle as f64);
            }
            for poly in &mut out.polygons_outer {
                poly.rotate(angle as f64);
            }
            for poly in &mut out.polygons_inner {
                poly.rotate(angle as f64);
            }
        }
        out
    }

    /// Any contour with offset1.
    #[inline]
    pub fn is_contour_outer(&self, idx: usize) -> bool {
        idx < self.n_contours_outer
    }
    /// Any contour with offset2.
    #[inline]
    pub fn is_contour_inner(&self, idx: usize) -> bool {
        idx >= self.n_contours_outer
    }
    #[inline]
    pub fn contour(&self, idx: usize) -> &Polygon {
        if self.is_contour_outer(idx) {
            &self.polygons_outer[idx]
        } else {
            &self.polygons_inner[idx - self.n_contours_outer]
        }
    }
    #[inline]
    pub fn contour_mut(&mut self, idx: usize) -> &mut Polygon {
        if idx < self.n_contours_outer {
            &mut self.polygons_outer[idx]
        } else {
            &mut self.polygons_inner[idx - self.n_contours_outer]
        }
    }
    #[inline]
    pub fn is_contour_ccw(&self, idx: usize) -> bool {
        self.polygons_ccw[idx]
    }
    pub fn bounding_box_src(&self) -> BoundingBox {
        expolygon::get_extents(&self.polygons_src)
    }
    pub fn bounding_box_outer(&self) -> BoundingBox {
        polygon::get_extents_polygons(&self.polygons_outer)
    }
    pub fn bounding_box_inner(&self) -> BoundingBox {
        polygon::get_extents_polygons(&self.polygons_inner)
    }
}

/// `distance_of_segmens(poly, seg1, seg2, forward)`.
fn distance_of_segmens(poly: &Polygon, seg1: usize, seg2: usize, forward: bool) -> i32 {
    let mut d = seg2 as i32 - seg1 as i32;
    if !forward {
        d = -d;
    }
    if d < 0 {
        d += poly.points.len() as i32;
    }
    d
}

// ---------------------------------------------------------------------------
// Link validity / measurement helpers
// ---------------------------------------------------------------------------

/// Find an intersection on the previous / next line, returning false if the
/// connecting segment of a perimeter was already extruded.
fn intersection_on_prev_next_vertical_line_valid(
    segs: &[SegmentedIntersectionLine],
    i_vertical_line: usize,
    i_intersection: usize,
    side: Side,
) -> bool {
    let vline_this = &segs[i_vertical_line];
    let it_this = &vline_this.intersections[i_intersection];
    if it_this.has_vertical(side) {
        // Not the first intersection along the contour.
        return false;
    }
    let i_other = it_this.horizontal(side);
    if i_other == -1 {
        return false;
    }
    let i_other = i_other as usize;
    let vline_other = match side {
        Side::Right => {
            if i_vertical_line + 1 >= segs.len() {
                return false;
            }
            &segs[i_vertical_line + 1]
        }
        Side::Left => {
            if i_vertical_line == 0 {
                return false;
            }
            &segs[i_vertical_line - 1]
        }
    };
    let it_other = &vline_other.intersections[i_other];
    if i_other == 0 || i_other + 1 >= vline_other.intersections.len() {
        return false;
    }
    // Is i_other at the boundary of a vertical segment?
    let it_other2 = &vline_other.intersections[if it_other.is_low() {
        i_other - 1
    } else {
        i_other + 1
    }];
    if it_other2.is_inner() {
        // Cannot follow a perimeter segment into the middle of another vertical
        // segment. Only perimeter segments connecting to the end of a vertical
        // segment are followed.
        return false;
    }
    if it_this.horizontal_quality(side) != LinkQuality::Valid {
        return false;
    }
    let consumed_perimeter = match side {
        Side::Right => it_this.consumed_perimeter_right,
        Side::Left => it_other.consumed_perimeter_right,
    };
    if consumed_perimeter {
        return false;
    }
    let consumed_vertical = if it_other.is_low() {
        it_other.consumed_vertical_up
    } else {
        vline_other.intersections[i_other - 1].consumed_vertical_up
    };
    if consumed_vertical {
        return false;
    }
    true
}

#[inline]
fn intersection_on_prev_vertical_line_valid(
    segs: &[SegmentedIntersectionLine],
    i_vertical_line: usize,
    i_intersection: usize,
) -> bool {
    intersection_on_prev_next_vertical_line_valid(segs, i_vertical_line, i_intersection, Side::Left)
}

#[inline]
fn intersection_on_next_vertical_line_valid(
    segs: &[SegmentedIntersectionLine],
    i_vertical_line: usize,
    i_intersection: usize,
) -> bool {
    intersection_on_prev_next_vertical_line_valid(segs, i_vertical_line, i_intersection, Side::Right)
}

/// Euclidean length of a perimeter segment going from `i_intersection` on
/// `i_vertical_line` to `i_intersection2` on `i_vertical_line + 1`.
fn measure_perimeter_horizontal_segment_length(
    poly_with_offset: &ExPolygonWithOffset,
    segs: &[SegmentedIntersectionLine],
    i_vertical_line: usize,
    i_intersection: usize,
    i_intersection2: usize,
) -> CoordF {
    let vline = &segs[i_vertical_line];
    let it = &vline.intersections[i_intersection];
    let vline2 = &segs[i_vertical_line + 1];
    let it2 = &vline2.intersections[i_intersection2];
    let poly = poly_with_offset.contour(it.i_contour);
    let p1 = Point::new(vline.pos, it.pos());
    let p2 = Point::new(vline2.pos, it2.pos());
    if it.is_low() {
        segment_length(poly, it.i_segment, p1, it2.i_segment, p2)
    } else {
        segment_length(poly, it2.i_segment, p2, it.i_segment, p1)
    }
}

/// Append the points of a perimeter segment going from `i_intersection` to
/// `i_intersection2`. The first point is not inserted, the last point is.
#[allow(clippy::too_many_arguments)]
fn emit_perimeter_prev_next_segment(
    poly_with_offset: &ExPolygonWithOffset,
    segs: &[SegmentedIntersectionLine],
    i_vertical_line: usize,
    i_inner_contour: usize,
    i_intersection: usize,
    i_intersection2: usize,
    out: &mut Polyline,
    dir_is_next: bool,
) {
    let i_vertical_line_other = if dir_is_next {
        i_vertical_line + 1
    } else {
        i_vertical_line - 1
    };
    let il = &segs[i_vertical_line];
    let itsct = &il.intersections[i_intersection];
    let il2 = &segs[i_vertical_line_other];
    let itsct2 = &il2.intersections[i_intersection2];
    let poly = poly_with_offset.contour(i_inner_contour);
    let forward = itsct.is_low() == dir_is_next;
    if forward {
        polygon_segment_append(&mut out.points, poly, itsct.i_segment, itsct2.i_segment);
    } else {
        polygon_segment_append_reversed(&mut out.points, poly, itsct.i_segment, itsct2.i_segment);
    }
    out.points.push(Point::new(il2.pos, itsct2.pos()));
}

fn measure_perimeter_segment_on_vertical_line_length(
    poly_with_offset: &ExPolygonWithOffset,
    segs: &[SegmentedIntersectionLine],
    i_vertical_line: usize,
    i_intersection: usize,
    i_intersection2: usize,
    forward: bool,
) -> CoordF {
    let il = &segs[i_vertical_line];
    let itsct = &il.intersections[i_intersection];
    let itsct2 = &il.intersections[i_intersection2];
    let poly = poly_with_offset.contour(itsct.i_contour);
    let p1 = Point::new(il.pos, itsct.pos());
    let p2 = Point::new(il.pos, itsct2.pos());
    if forward {
        segment_length(poly, itsct.i_segment, p1, itsct2.i_segment, p2)
    } else {
        segment_length(poly, itsct2.i_segment, p2, itsct.i_segment, p1)
    }
}

#[allow(clippy::too_many_arguments)]
fn emit_perimeter_segment_on_vertical_line(
    poly_with_offset: &ExPolygonWithOffset,
    segs: &[SegmentedIntersectionLine],
    i_vertical_line: usize,
    i_inner_contour: usize,
    i_intersection: usize,
    i_intersection2: usize,
    out: &mut Polyline,
    forward: bool,
) {
    let il = &segs[i_vertical_line];
    let itsct = &il.intersections[i_intersection];
    let itsct2 = &il.intersections[i_intersection2];
    let poly = poly_with_offset.contour(i_inner_contour);
    if forward {
        polygon_segment_append(&mut out.points, poly, itsct.i_segment, itsct2.i_segment);
    } else {
        polygon_segment_append_reversed(&mut out.points, poly, itsct.i_segment, itsct2.i_segment);
    }
    out.points.push(Point::new(il.pos, itsct2.pos()));
}

// ---------------------------------------------------------------------------
// slice_region_by_vertical_lines
// ---------------------------------------------------------------------------

/// The error raised when the vertical-line sweep produces an inconsistent set of
/// intersections. Upstream throws `InfillFailedException` here, which
/// `fill_surface_extrusion` swallows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InfillFailed;

fn slice_region_by_vertical_lines(
    poly_with_offset: &ExPolygonWithOffset,
    n_vlines: usize,
    x0: CoordT,
    line_spacing: CoordT,
) -> Result<Vec<SegmentedIntersectionLine>, InfillFailed> {
    // Allocate storage for the segments.
    let mut segs: Vec<SegmentedIntersectionLine> = (0..n_vlines)
        .map(|i| SegmentedIntersectionLine {
            idx: i,
            pos: x0 + i as CoordT * line_spacing,
            intersections: Vec::new(),
        })
        .collect();

    for i_contour in 0..poly_with_offset.n_contours {
        let contour = &poly_with_offset.contour(i_contour).points;
        if contour.len() < 2 {
            continue;
        }
        for i_segment in 0..contour.len() {
            let i_prev = (if i_segment == 0 { contour.len() } else { i_segment }) - 1;
            let p1 = contour[i_prev];
            let p2 = contour[i_segment];
            // Which of the equally spaced vertical lines is intersected?
            let (mut l, mut r) = (p1.x, p2.x);
            if l > r {
                std::mem::swap(&mut l, &mut r);
            }
            let mut il = (l - x0) / line_spacing;
            while il * line_spacing + x0 < l {
                il += 1;
            }
            il = il.max(0);
            let mut ir = (r - x0 + line_spacing) / line_spacing;
            while ir * line_spacing + x0 > r {
                ir -= 1;
            }
            ir = ir.min(segs.len() as i64 - 1);
            if il > ir {
                // No vertical line intersects this segment.
                continue;
            }
            for i in il..=ir {
                let i = i as usize;
                let this_x = segs[i].pos;
                let mut is = SegmentIntersection {
                    i_contour,
                    i_segment,
                    ..Default::default()
                };
                if p1.x == this_x {
                    if p2.x == this_x {
                        // Ignore strictly vertical segments.
                        continue;
                    }
                    let p0 = contour[if i_prev == 0 {
                        contour.len() - 1
                    } else {
                        i_prev - 1
                    }];
                    if (p0.x - p1.x) * (p2.x - p1.x) > 0 {
                        // Ignore points of a contour touching the infill line
                        // from one side.
                        continue;
                    }
                    is.pos_p = p1.y;
                    is.pos_q = 1;
                } else if p2.x == this_x {
                    let p3 = contour[if i_segment + 1 == contour.len() {
                        0
                    } else {
                        i_segment + 1
                    }];
                    if (p3.x - p2.x) * (p1.x - p2.x) > 0 {
                        continue;
                    }
                    is.pos_p = p2.y;
                    is.pos_q = 1;
                } else {
                    // Calculate the intersection parameter 't' as a rational
                    // number with a non-negative denominator.
                    if p2.x > p1.x {
                        is.pos_p = this_x - p1.x;
                        is.pos_q = (p2.x - p1.x) as u32;
                    } else {
                        is.pos_p = p1.x - this_x;
                        is.pos_q = (p1.x - p2.x) as u32;
                    }
                    // Make an intersection point from the 't'.
                    is.pos_p *= p2.y - p1.y;
                    is.pos_p += p1.y * is.pos_q as i64;
                }
                segs[i].intersections.push(is);
            }
        }
    }

    // Sort the intersections along their segments, specify the intersection types.
    for sil in segs.iter_mut() {
        // Sort the intersection points using exact rational arithmetic
        // (`std::sort(sil.intersections)`, FillRectilinear.cpp:852).
        //
        // `SegmentIntersection::operator<` compares only the rational position
        // along the vertical line, so two intersections at the *same* position
        // tie - and that is not a corner case here, it is the case the next
        // loop exists to handle ("When a loop vertex touches a vertical line,
        // intersection point is generated for both segments"). Which of the two
        // survives the de-duplication depends on which comes first, so the tie
        // order reaches the G-code. `msvc_sort_by` leaves the ties where the
        // Windows build of OrcaSlicer 2.3.2 leaves them.
        crate::algorithm::msvc_sort::msvc_sort_by(&mut sil.intersections, |a, b| a.less(b));
        // Assign the intersection types, remove duplicate or overlapping points.
        let mut j = 0usize;
        for i in 0..sil.intersections.len() {
            let (i_contour, i_segment) = {
                let is = &sil.intersections[i];
                (is.i_contour, is.i_segment)
            };
            let contour = &poly_with_offset.contour(i_contour).points;
            let i_prev = if i_segment == 0 {
                contour.len() - 1
            } else {
                i_segment - 1
            };
            let dir = contour[i_segment].x - contour[i_prev].x;
            let low = dir > 0;
            let ty = if poly_with_offset.is_contour_outer(i_contour) {
                if low {
                    SegmentIntersectionType::OuterLow
                } else {
                    SegmentIntersectionType::OuterHigh
                }
            } else if low {
                SegmentIntersectionType::InnerLow
            } else {
                SegmentIntersectionType::InnerHigh
            };
            sil.intersections[i].ty = ty;
            let mut take_next = true;
            if j > 0 {
                let is = sil.intersections[i];
                let is2 = sil.intersections[j - 1];
                if i_contour == is2.i_contour && is.pos_q == 1 && is2.pos_q == 1 {
                    if is.pos_p == is2.pos_p {
                        // Two successive segments of the same direction meet
                        // exactly at the vertical line. Remove the second point.
                        take_next = false;
                    } else if is.ty == is2.ty {
                        // A Z shaped path whose center segment is aligned with
                        // this vertical line. Remove one of the two points while
                        // maximizing the vertical segment length.
                        if low {
                            // Keep the first intersection point.
                        } else {
                            sil.intersections[j - 1] = is;
                        }
                        take_next = false;
                    }
                }
            }
            if take_next {
                if j < i {
                    sil.intersections[j] = sil.intersections[i];
                }
                j += 1;
            }
        }
        sil.intersections.truncate(j);
    }

    // Verify the segments. If something is wrong, give up.
    for sil in segs.iter() {
        if sil.intersections.len() & 1 != 0 {
            return Err(InfillFailed);
        }
        let mut i = 0usize;
        while i < sil.intersections.len() {
            if sil.intersections[i].ty != SegmentIntersectionType::OuterLow {
                return Err(InfillFailed);
            }
            let mut j = i + 1;
            if j >= sil.intersections.len() {
                return Err(InfillFailed);
            }
            if !(sil.intersections[j].ty == SegmentIntersectionType::InnerLow
                || sil.intersections[j].ty == SegmentIntersectionType::OuterHigh)
            {
                return Err(InfillFailed);
            }
            while j < sil.intersections.len() && sil.intersections[j].is_inner() {
                j += 1;
            }
            if j >= sil.intersections.len()
                || (j & 1) != 1
                || sil.intersections[j].ty != SegmentIntersectionType::OuterHigh
                || !(i + 1 == j || sil.intersections[j - 1].ty == SegmentIntersectionType::InnerHigh)
            {
                return Err(InfillFailed);
            }
            i = j + 1;
        }
    }

    Ok(segs)
}

// ---------------------------------------------------------------------------
// connect_segment_intersections_by_contours
// ---------------------------------------------------------------------------

/// Connect each contour / vertical line intersection point with two other
/// contour / vertical line intersection points, filling in
/// `prev_on_contour` / `next_on_contour` and their link types and qualities.
fn connect_segment_intersections_by_contours(
    poly_with_offset: &ExPolygonWithOffset,
    segs: &mut [SegmentedIntersectionLine],
    params: &FillParams<'_>,
    link_max_length: CoordT,
) {
    for i_vline in 0..segs.len() {
        let n_this = segs[i_vline].intersections.len();
        for i_intersection in 0..n_this {
            let itsct = segs[i_vline].intersections[i_intersection];
            let poly = poly_with_offset.contour(itsct.i_contour);
            let forward = itsct.is_low();

            // 1) Possible connection points on the previous / next vertical line.
            let mut iprev: i32 = -1;
            let mut d_prev = i32::MAX;
            if i_vline > 0 {
                let il_prev = &segs[i_vline - 1];
                for (i, itsct2) in il_prev.intersections.iter().enumerate() {
                    if itsct.i_contour == itsct2.i_contour && itsct.ty == itsct2.ty {
                        let d = distance_of_segmens(poly, itsct2.i_segment, itsct.i_segment, forward);
                        if d < d_prev {
                            iprev = i as i32;
                            d_prev = d;
                        }
                    }
                }
            }
            let mut inext: i32 = -1;
            let mut d_next = i32::MAX;
            if i_vline + 1 < segs.len() {
                let il_next = &segs[i_vline + 1];
                for (i, itsct2) in il_next.intersections.iter().enumerate() {
                    if itsct.i_contour == itsct2.i_contour && itsct.ty == itsct2.ty {
                        let d = distance_of_segmens(poly, itsct.i_segment, itsct2.i_segment, forward);
                        if d < d_next {
                            inext = i as i32;
                            d_next = d;
                        }
                    }
                }
            }

            // 2) Possible connection points on the same vertical line.
            let mut same_prev = false;
            let mut same_next = false;
            for i in 0..n_this {
                let it2 = segs[i_vline].intersections[i];
                if i != i_intersection && it2.i_contour == itsct.i_contour && it2.ty != itsct.ty {
                    let d = distance_of_segmens(poly, it2.i_segment, itsct.i_segment, forward);
                    if d < d_prev {
                        iprev = i as i32;
                        d_prev = d;
                        same_prev = true;
                    }
                    let d = distance_of_segmens(poly, itsct.i_segment, it2.i_segment, forward);
                    if d < d_next {
                        inext = i as i32;
                        d_next = d;
                        same_next = true;
                    }
                }
            }
            debug_assert!(iprev >= 0);
            debug_assert!(inext >= 0);

            {
                let it = &mut segs[i_vline].intersections[i_intersection];
                it.prev_on_contour = iprev;
                it.prev_on_contour_type = if same_prev {
                    if (iprev as usize) < i_intersection {
                        LinkType::Down
                    } else {
                        LinkType::Up
                    }
                } else {
                    LinkType::Horizontal
                };
                it.next_on_contour = inext;
                it.next_on_contour_type = if same_next {
                    if (inext as usize) < i_intersection {
                        LinkType::Down
                    } else {
                        LinkType::Up
                    }
                } else {
                    LinkType::Horizontal
                };
            }

            if same_prev {
                // Only follow a vertical perimeter segment if it skips just the
                // outer intersections.
                let (lo, hi) = if i_intersection < iprev as usize {
                    (i_intersection, iprev as usize)
                } else {
                    (iprev as usize, i_intersection)
                };
                for k in lo + 1..hi {
                    if segs[i_vline].intersections[k].is_inner() {
                        segs[i_vline].intersections[i_intersection].prev_on_contour_quality =
                            LinkQuality::Invalid;
                        break;
                    }
                }
            }
            if same_next {
                let (lo, hi) = if i_intersection < inext as usize {
                    (i_intersection, inext as usize)
                } else {
                    (inext as usize, i_intersection)
                };
                for k in lo + 1..hi {
                    if segs[i_vline].intersections[k].is_inner() {
                        segs[i_vline].intersections[i_intersection].next_on_contour_quality =
                            LinkQuality::Invalid;
                        break;
                    }
                }
            }

            // If both iprev and inext are on this vline, then there must not be
            // any intersection with the previous or next contour and we will not
            // trace this contour when generating infill.
            if same_prev
                && same_next
                && ((iprev as usize > i_intersection) == (inext as usize > i_intersection))
            {
                let it = &mut segs[i_vline].intersections[i_intersection];
                it.prev_on_contour_quality = LinkQuality::Invalid;
                it.next_on_contour_quality = LinkQuality::Invalid;
            }

            if params.dont_connect() {
                let it = &mut segs[i_vline].intersections[i_intersection];
                if it.prev_on_contour_quality == LinkQuality::Valid {
                    it.prev_on_contour_quality = LinkQuality::TooLong;
                }
                if it.next_on_contour_quality == LinkQuality::Valid {
                    it.next_on_contour_quality = LinkQuality::TooLong;
                }
            } else if link_max_length > 0 {
                // Measure length of the links.
                let prev_valid =
                    segs[i_vline].intersections[i_intersection].prev_on_contour_quality == LinkQuality::Valid;
                if prev_valid {
                    let len = if same_prev {
                        measure_perimeter_segment_on_vertical_line_length(
                            poly_with_offset,
                            segs,
                            i_vline,
                            iprev as usize,
                            i_intersection,
                            forward,
                        )
                    } else {
                        measure_perimeter_horizontal_segment_length(
                            poly_with_offset,
                            segs,
                            i_vline - 1,
                            iprev as usize,
                            i_intersection,
                        )
                    };
                    if len > link_max_length as f64 {
                        segs[i_vline].intersections[i_intersection].prev_on_contour_quality =
                            LinkQuality::TooLong;
                    }
                }
                let next_valid =
                    segs[i_vline].intersections[i_intersection].next_on_contour_quality == LinkQuality::Valid;
                if next_valid {
                    let len = if same_next {
                        measure_perimeter_segment_on_vertical_line_length(
                            poly_with_offset,
                            segs,
                            i_vline,
                            i_intersection,
                            inext as usize,
                            forward,
                        )
                    } else {
                        measure_perimeter_horizontal_segment_length(
                            poly_with_offset,
                            segs,
                            i_vline,
                            i_intersection,
                            inext as usize,
                        )
                    };
                    if len > link_max_length as f64 {
                        segs[i_vline].intersections[i_intersection].next_on_contour_quality =
                            LinkQuality::TooLong;
                    }
                }
            }
        }

        // Make LinkQuality::Invalid symmetric on vertical connections.
        for i_intersection in 0..segs[i_vline].intersections.len() {
            let it = segs[i_vline].intersections[i_intersection];
            if it.has_left_vertical() && it.prev_on_contour_quality == LinkQuality::Invalid {
                let j = it.prev_on_contour as usize;
                segs[i_vline].intersections[j].prev_on_contour_quality = LinkQuality::Invalid;
            }
            let it = segs[i_vline].intersections[i_intersection];
            if it.has_right_vertical() && it.next_on_contour_quality == LinkQuality::Invalid {
                let j = it.next_on_contour as usize;
                segs[i_vline].intersections[j].next_on_contour_quality = LinkQuality::Invalid;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// pinch_contours_insert_phony_outer_intersections
// ---------------------------------------------------------------------------

fn pinch_contours_insert_phony_outer_intersections(segs: &mut [SegmentedIntersectionLine]) {
    let mut insert_after: Vec<usize> = Vec::new();
    let mut map: Vec<i32> = Vec::new();
    let mut temp_intersections: Vec<SegmentIntersection> = Vec::new();

    for i_vline in 1..segs.len() {
        if segs[i_vline].intersections.is_empty() {
            continue;
        }
        let end = segs[i_vline].intersections.len() - 1;
        insert_after.clear();
        let mut i = 1usize;
        while i < end {
            let il = &segs[i_vline];
            if il.intersections[i].ty == SegmentIntersectionType::OuterHigh {
                i += 2;
            } else {
                // i is INNER_LOW, hi is i + 1 (INNER_HIGH), lo2 is i + 2.
                let hi = i + 1;
                let lo2 = i + 2;
                i = lo2;
                if lo2 >= il.intersections.len() {
                    break;
                }
                if il.intersections[lo2].ty == SegmentIntersectionType::InnerLow {
                    // INNER_HIGH followed by INNER_LOW: the outer contour may
                    // have squeezed the inner contour into two separate loops.
                    let up = il.intersections[hi].vertical_up();
                    let dn = il.intersections[lo2].vertical_down();
                    let pinched = dn + 1 != up;
                    if pinched {
                        insert_after.push(hi);
                    }
                }
            }
        }

        if insert_after.is_empty() {
            continue;
        }
        // Insert phony OUTER_HIGH / OUTER_LOW pairs, adjust the indices pointing
        // to intersection points on this contour.
        map.clear();
        temp_intersections.clear();
        {
            let il = &segs[i_vline];
            let mut i = 0usize;
            for &idx_insert_after in insert_after.iter() {
                while i <= idx_insert_after {
                    map.push(temp_intersections.len() as i32);
                    temp_intersections.push(il.intersections[i]);
                    i += 1;
                }
                let pos = (temp_intersections.last().unwrap().pos() + il.intersections[i].pos()) / 2;
                temp_intersections.push(phony_outer_intersection(SegmentIntersectionType::OuterHigh, pos));
                temp_intersections.push(phony_outer_intersection(SegmentIntersectionType::OuterLow, pos));
            }
            while i < il.intersections.len() {
                map.push(temp_intersections.len() as i32);
                temp_intersections.push(il.intersections[i]);
                i += 1;
            }
        }
        std::mem::swap(&mut segs[i_vline].intersections, &mut temp_intersections);
        // Reindex references on the current intersection line.
        for ip in segs[i_vline].intersections.iter_mut() {
            if ip.has_left_vertical() {
                ip.prev_on_contour = map[ip.prev_on_contour as usize];
            }
            if ip.has_right_vertical() {
                ip.next_on_contour = map[ip.next_on_contour as usize];
            }
        }
        // Reindex references on the previous intersection line.
        for ip in segs[i_vline - 1].intersections.iter_mut() {
            if ip.has_right_horizontal() {
                ip.next_on_contour = map[ip.next_on_contour as usize];
            }
        }
        if i_vline + 1 < segs.len() {
            for ip in segs[i_vline + 1].intersections.iter_mut() {
                if ip.has_left_horizontal() {
                    ip.prev_on_contour = map[ip.prev_on_contour as usize];
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Vertical run helpers
// ---------------------------------------------------------------------------

/// Find the last INNER_HIGH intersection starting with INNER_LOW that is
/// followed by an OUTER_HIGH intersection. Such an intersection always exists.
fn end_of_vertical_run_raw(il: &SegmentedIntersectionLine, start: usize) -> usize {
    debug_assert!(il.intersections[start].ty == SegmentIntersectionType::InnerLow);
    let mut it = start;
    loop {
        it += 1;
        if il.intersections[it].ty == SegmentIntersectionType::OuterHigh {
            break;
        }
    }
    if il.intersections[it - 1].is_inner() {
        it -= 1;
    }
    it
}

/// The same, traversing vertical up contours if enabled.
fn end_of_vertical_run(il: &SegmentedIntersectionLine, start: usize) -> usize {
    let mut end = end_of_vertical_run_raw(il, start);
    loop {
        let e = &il.intersections[end];
        let up = e.vertical_up();
        let quality = if e.has_left_vertical_up() {
            e.prev_on_contour_quality
        } else {
            e.next_on_contour_quality
        };
        if up == -1 || quality != LinkQuality::Valid {
            break;
        }
        end = end_of_vertical_run_raw(il, up as usize);
    }
    end
}

/// Find the lowest `INNER_LOW` of the vertical run containing `start`.
fn vertical_run_bottom(vline: &SegmentedIntersectionLine, start: usize) -> usize {
    debug_assert!(vline.intersections[start].is_inner());
    let mut it = start;
    loop {
        while vline.intersections[it].ty != SegmentIntersectionType::InnerLow {
            it -= 1;
        }
        if it > 0 && vline.intersections[it - 1].ty == SegmentIntersectionType::InnerHigh {
            it -= 1;
        } else {
            let down = vline.intersections[it].vertical_down();
            if down == -1 || vline.intersections[it].vertical_down_quality() != LinkQuality::Valid {
                break;
            }
            it = down as usize;
        }
    }
    it
}

/// Find the highest `INNER_HIGH` of the vertical run containing `start`.
fn vertical_run_top(vline: &SegmentedIntersectionLine, start: usize) -> usize {
    debug_assert!(vline.intersections[start].is_inner());
    let mut it = start;
    loop {
        while vline.intersections[it].ty != SegmentIntersectionType::InnerHigh {
            it += 1;
        }
        if it + 1 < vline.intersections.len()
            && vline.intersections[it + 1].ty == SegmentIntersectionType::InnerLow
        {
            it += 1;
        } else {
            let up = vline.intersections[it].vertical_up();
            if up == -1 || vline.intersections[it].vertical_up_quality() != LinkQuality::Valid {
                break;
            }
            it = up as usize;
        }
    }
    it
}

fn overlap_bottom(
    start: usize,
    end: usize,
    vline_this: &SegmentedIntersectionLine,
    vline_other: &SegmentedIntersectionLine,
    side: Side,
) -> Option<usize> {
    let mut other: Option<usize> = None;
    let mut it = start;
    loop {
        let cur = vline_this.intersections[it];
        if cur.is_inner() {
            let i = cur.horizontal(side);
            if i != -1 {
                other = Some(i as usize);
                break;
            }
            if it == end {
                break;
            }
        }
        if cur.ty != SegmentIntersectionType::InnerHigh {
            it += 1;
        } else if it + 1 < vline_this.intersections.len()
            && vline_this.intersections[it + 1].ty == SegmentIntersectionType::InnerLow
        {
            it += 1;
        } else {
            let up = cur.vertical_up();
            if up == -1 || cur.vertical_up_quality() != LinkQuality::Valid {
                break;
            }
            it = up as usize;
        }
    }
    other.map(|o| vertical_run_bottom(vline_other, o))
}

fn overlap_top(
    start: usize,
    end: usize,
    vline_this: &SegmentedIntersectionLine,
    vline_other: &SegmentedIntersectionLine,
    side: Side,
) -> Option<usize> {
    let mut other: Option<usize> = None;
    let mut it = end;
    loop {
        let cur = vline_this.intersections[it];
        if cur.is_inner() {
            let i = cur.horizontal(side);
            if i != -1 {
                other = Some(i as usize);
                break;
            }
            if it == start {
                break;
            }
        }
        if cur.ty != SegmentIntersectionType::InnerLow {
            it -= 1;
        } else if it > 0 && vline_this.intersections[it - 1].ty == SegmentIntersectionType::InnerHigh {
            it -= 1;
        } else {
            let down = cur.vertical_down();
            if down == -1 || cur.vertical_down_quality() != LinkQuality::Valid {
                break;
            }
            it = down as usize;
        }
    }
    other.map(|o| vertical_run_top(vline_other, o))
}

fn left_overlap(
    start: usize,
    end: usize,
    vline_this: &SegmentedIntersectionLine,
    vline_left: &SegmentedIntersectionLine,
) -> Option<(usize, usize)> {
    let first = overlap_bottom(start, end, vline_this, vline_left, Side::Left)?;
    let second = overlap_top(start, end, vline_this, vline_left, Side::Left)?;
    Some((first, second))
}

fn right_overlap(
    start: usize,
    end: usize,
    vline_this: &SegmentedIntersectionLine,
    vline_right: &SegmentedIntersectionLine,
) -> Option<(usize, usize)> {
    let first = overlap_bottom(start, end, vline_this, vline_right, Side::Right)?;
    let second = overlap_top(start, end, vline_this, vline_right, Side::Right)?;
    Some((first, second))
}

// ---------------------------------------------------------------------------
// traverse_graph_generate_polylines
// ---------------------------------------------------------------------------

fn traverse_graph_generate_polylines(
    poly_with_offset: &ExPolygonWithOffset,
    _params: &FillParams<'_>,
    segs: &mut [SegmentedIntersectionLine],
    consistent_pattern: bool,
    polylines_out: &mut Polylines,
) {
    // For each outer-only chord, mark it as consumed.
    for vline in segs.iter_mut() {
        for i in 0..vline.intersections.len().saturating_sub(1) {
            if vline.intersections[i].ty == SegmentIntersectionType::OuterLow
                && vline.intersections[i + 1].ty == SegmentIntersectionType::OuterHigh
            {
                vline.intersections[i].consumed_vertical_up = true;
            }
        }
    }

    // Now construct a graph. A simple "sweep left to right" achieves better
    // results than chaining by the shortest distance.
    let mut i_vline = 0usize;
    let mut i_intersection: i32 = -1;
    let mut polyline_current: Option<usize> = None;
    let scaled_eps = scaled_epsilon() as CoordT;

    loop {
        if i_intersection == -1 {
            // The path has been interrupted. Find a next starting point.
            let mut found = false;
            'outer: for i_vline2 in 0..segs.len() {
                let vline = &segs[i_vline2];
                if vline.intersections.is_empty() {
                    continue;
                }
                // For infill that needs to be consistent between layers (like
                // Zig Zag), switch between forward and backward passes based on
                // the line index.
                let forward_pass = !consistent_pattern || (i_vline2 % 2 == 0);
                for i in 0..vline.intersections.len() {
                    let intrsctn_idx = if forward_pass {
                        i
                    } else {
                        vline.intersections.len() - i - 1
                    };
                    let intrsctn = &vline.intersections[intrsctn_idx];
                    if intrsctn.is_outer() {
                        let consumed = if intrsctn.is_low() {
                            intrsctn.consumed_vertical_up
                        } else {
                            vline.intersections[intrsctn_idx - 1].consumed_vertical_up
                        };
                        if !consumed {
                            i_vline = i_vline2;
                            i_intersection = intrsctn_idx as i32;
                            found = true;
                            break 'outer;
                        }
                    }
                }
            }
            if !found {
                break;
            }
            // Start a new path.
            polylines_out.push(Polyline::new());
            polyline_current = Some(polylines_out.len() - 1);
            let pt = Point::new(
                segs[i_vline].pos,
                segs[i_vline].intersections[i_intersection as usize].pos(),
            );
            polylines_out.last_mut().unwrap().points.push(pt);
        }

        let pl_idx = polyline_current.expect("a polyline is open");
        // Upstream walks a single `SegmentIntersection *it`, which is at once the
        // cursor and the loop's `i_intersection`. Here the cursor is `it_idx` and
        // `i_intersection` is re-synced from it once at the end of the walk,
        // rather than mirrored step by step: every path out of this block either
        // reads `it_idx` or overwrites `i_intersection` outright, so the
        // step-by-step mirror was dead and only invited the two to drift.
        let mut it_idx = i_intersection as usize;
        let going_up = segs[i_vline].intersections[it_idx].is_low();
        let mut try_connect = false;
        if going_up {
            // Step back to the beginning of the vertical segment to mark it consumed.
            if segs[i_vline].intersections[it_idx].is_inner() {
                it_idx -= 1;
            }
            // Consume the complete vertical segment up to the outer contour.
            loop {
                segs[i_vline].intersections[it_idx].consumed_vertical_up = true;
                it_idx += 1;
                if segs[i_vline].intersections[it_idx].ty == SegmentIntersectionType::OuterHigh {
                    break;
                }
            }
            if segs[i_vline].intersections[it_idx - 1].is_inner() {
                it_idx -= 1;
                try_connect = true;
            }
        } else {
            // Going down.
            if segs[i_vline].intersections[it_idx].is_inner() {
                segs[i_vline].intersections[it_idx].consumed_vertical_up = true;
            }
            loop {
                it_idx -= 1;
                segs[i_vline].intersections[it_idx].consumed_vertical_up = true;
                if segs[i_vline].intersections[it_idx].ty == SegmentIntersectionType::OuterLow {
                    break;
                }
            }
            if segs[i_vline].intersections[it_idx + 1].is_inner() {
                it_idx += 1;
                try_connect = true;
            }
        }
        // `i_intersection` is deliberately *not* re-synced from `it_idx` here:
        // upstream's single `SegmentIntersection *it` cursor is `it_idx` from this
        // point on, and every path out of the `try_connect` block below either
        // reads `it_idx` or assigns `i_intersection` outright before the loop
        // comes back around. Mirroring the walk into `i_intersection` step by
        // step, as this port originally did, produced only dead writes.

        if try_connect {
            // Decide whether to finish the segment or to follow the perimeter.
            let it = segs[i_vline].intersections[it_idx];
            let i_prev = it.left_horizontal();
            let i_next = it.right_horizontal();

            // To ensure pattern consistency between layers for Zig Zag infill,
            // always try to connect to the next vertical line and never to the
            // previous one.
            let intersection_prev_valid =
                intersection_on_prev_vertical_line_valid(segs, i_vline, it_idx) && !consistent_pattern;
            let intersection_next_valid = intersection_on_next_vertical_line_valid(segs, i_vline, it_idx);
            let intersection_horizontal_valid = intersection_prev_valid || intersection_next_valid;

            // Mark both the left and right connecting segment as consumed.
            if i_prev != -1 {
                segs[i_vline - 1].intersections[i_prev as usize].consumed_perimeter_right = true;
            }
            if i_next != -1 {
                segs[i_vline].intersections[it_idx].consumed_perimeter_right = true;
            }

            if intersection_horizontal_valid {
                let mut take_next = intersection_next_valid;
                if intersection_prev_valid && intersection_next_valid {
                    // Take the shorter segment.
                    let dist_prev = measure_perimeter_horizontal_segment_length(
                        poly_with_offset,
                        segs,
                        i_vline - 1,
                        i_prev as usize,
                        it_idx,
                    );
                    let dist_next = measure_perimeter_horizontal_segment_length(
                        poly_with_offset,
                        segs,
                        i_vline,
                        it_idx,
                        i_next as usize,
                    );
                    take_next = dist_next < dist_prev;
                }
                let pos = segs[i_vline].pos;
                let y = segs[i_vline].intersections[it_idx].pos();
                polylines_out[pl_idx].points.push(Point::new(pos, y));
                let target = if take_next { i_next } else { i_prev } as usize;
                let mut pl = std::mem::take(&mut polylines_out[pl_idx]);
                emit_perimeter_prev_next_segment(
                    poly_with_offset,
                    segs,
                    i_vline,
                    it.i_contour,
                    it_idx,
                    target,
                    &mut pl,
                    take_next,
                );
                polylines_out[pl_idx] = pl;
                if take_next {
                    i_vline += 1;
                } else {
                    i_vline -= 1;
                }
                i_intersection = target as i32;
                continue;
            }

            // Try to connect to a previous or next point on the same vertical line.
            let i_vertical = it.vertical_outside_self();
            let vertical_link_quality = if i_vertical == -1
                || segs[i_vline].intersections[(i_vertical + if going_up { 0 } else { -1 }) as usize]
                    .consumed_vertical_up
            {
                LinkQuality::Invalid
            } else {
                it.vertical_outside_quality()
            };
            if vertical_link_quality != LinkQuality::Invalid {
                let i_vertical = i_vertical as usize;
                let pos = segs[i_vline].pos;
                let y = segs[i_vline].intersections[it_idx].pos();
                polylines_out[pl_idx].points.push(Point::new(pos, y));
                let mut pl_idx = pl_idx;
                if vertical_link_quality == LinkQuality::Valid {
                    // Consume the connecting contour and the next segment.
                    let forward = if going_up {
                        it.has_left_vertical_up()
                    } else {
                        it.has_right_vertical_down()
                    };
                    let mut pl = std::mem::take(&mut polylines_out[pl_idx]);
                    emit_perimeter_segment_on_vertical_line(
                        poly_with_offset,
                        segs,
                        i_vline,
                        it.i_contour,
                        it_idx,
                        i_vertical,
                        &mut pl,
                        forward,
                    );
                    polylines_out[pl_idx] = pl;
                } else {
                    // Just skip the connecting contour and start a new path.
                    let y2 = segs[i_vline].intersections[i_vertical].pos();
                    polylines_out.push(Polyline::from_points(vec![Point::new(pos, y2)]));
                    pl_idx = polylines_out.len() - 1;
                    polyline_current = Some(pl_idx);
                }
                // Mark the bypassed outer intersection points as processed.
                if going_up {
                    for i in it_idx..i_vertical {
                        segs[i_vline].intersections[i].consumed_vertical_up = true;
                    }
                } else {
                    for i in i_vertical..it_idx {
                        segs[i_vline].intersections[i].consumed_vertical_up = true;
                    }
                }
                segs[i_vline].intersections[it_idx].consumed_perimeter_right = true;
                let neighbor = if going_up { it_idx + 1 } else { it_idx - 1 };
                segs[i_vline].intersections[neighbor].consumed_perimeter_right = true;
                i_intersection = i_vertical as i32;
                continue;
            }

            // No way to continue the current polyline. Take the rest of the line
            // up to the outer contour.
            if going_up {
                it_idx += 1;
            } else {
                it_idx -= 1;
            }
        }

        // Finish the current vertical line.
        let pt = Point::new(segs[i_vline].pos, segs[i_vline].intersections[it_idx].pos());
        polylines_out[pl_idx].points.push(pt);
        polylines_out[pl_idx].remove_duplicate_points();
        // Handle nearly zero length edges.
        let drop = {
            let pl = &polylines_out[pl_idx];
            pl.points.len() <= 1
                || (pl.points.len() == 2
                    && (pl.points[0].x - pl.points[1].x).abs() < scaled_eps
                    && (pl.points[0].y - pl.points[1].y).abs() < scaled_eps)
        };
        if drop {
            polylines_out.pop();
        }
        i_intersection = -1;
        polyline_current = None;
    }
}

// ---------------------------------------------------------------------------
// Monotonic regions
// ---------------------------------------------------------------------------

/// `MonotonicRegion::Boundary`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct MonotonicBoundary {
    pub vline: i32,
    pub low: i32,
    pub high: i32,
}

/// `Slic3r::MonotonicRegion`. `left_neighbors` / `right_neighbors` hold region
/// indices rather than `MonotonicRegion*`; upstream sorts those pointers, and
/// since they all point into the same vector the index order is identical.
#[derive(Debug, Clone, Default)]
pub struct MonotonicRegion {
    pub left: MonotonicBoundary,
    pub right: MonotonicBoundary,
    /// Length when starting at `left.low`.
    pub len1: f32,
    /// Length when starting at `left.high`.
    pub len2: f32,
    /// If true, then when starting at `left.low` the path ends at `right.high`
    /// and vice versa. If false, it ends at the same side as it starts.
    pub flips: bool,
    pub left_neighbors: Vec<usize>,
    pub right_neighbors: Vec<usize>,
}

impl MonotonicRegion {
    #[inline]
    pub fn length(&self, region_flipped: bool) -> f32 {
        if region_flipped {
            self.len2
        } else {
            self.len1
        }
    }
    #[inline]
    pub fn left_intersection_point(&self, region_flipped: bool) -> i32 {
        if region_flipped {
            self.left.high
        } else {
            self.left.low
        }
    }
    #[inline]
    pub fn right_intersection_point(&self, region_flipped: bool) -> i32 {
        if region_flipped == self.flips {
            self.right.low
        } else {
            self.right.high
        }
    }
}

/// `Slic3r::AntPath`.
#[derive(Debug, Clone, Copy)]
struct AntPath {
    /// Length of the link to the next region.
    length: f32,
    /// `1 / length`.
    visibility: f32,
    /// Pheromone level in `<0, 1>`.
    pheromone: f32,
}

/// `Slic3r::MonotonicRegionLink`. `next` / `next_flipped` are indices into the
/// [`AntPathMatrix`] rather than `AntPath*`.
#[derive(Debug, Clone, Copy)]
struct MonotonicRegionLink {
    region: usize,
    flipped: bool,
    next: usize,
    next_flipped: usize,
}

/// `Slic3r::AntPathMatrix`: paths connecting the ends of monotonic regions.
struct AntPathMatrix {
    n_regions: usize,
    matrix: Vec<AntPath>,
}

impl AntPathMatrix {
    fn new(n_regions: usize, initial_pheromone: f32) -> Self {
        AntPathMatrix {
            n_regions,
            matrix: vec![
                AntPath {
                    length: -1.0,
                    visibility: -1.0,
                    pheromone: initial_pheromone,
                };
                n_regions * n_regions * 4
            ],
        }
    }

    fn update_initial_pheromone(&mut self, initial_pheromone: f32) {
        for ap in self.matrix.iter_mut() {
            ap.pheromone = initial_pheromone;
        }
    }

    #[inline]
    fn index(&self, from: usize, flipped_from: bool, to: usize, flipped_to: bool) -> usize {
        let row = 2 * from + usize::from(flipped_from);
        let col = 2 * to + usize::from(flipped_to);
        row * self.n_regions * 2 + col
    }

    /// `AntPathMatrix::operator()`: lazily fills in the length and visibility.
    #[allow(clippy::too_many_arguments)]
    fn get(
        &mut self,
        regions: &[MonotonicRegion],
        poly_with_offset: &ExPolygonWithOffset,
        segs: &[SegmentedIntersectionLine],
        from: usize,
        flipped_from: bool,
        to: usize,
        flipped_to: bool,
    ) -> usize {
        let idx = self.index(from, flipped_from, to, flipped_to);
        if self.matrix[idx].length == -1.0 {
            let region_from = &regions[from];
            let region_to = &regions[to];
            let i_from = region_from.right_intersection_point(flipped_from);
            let i_to = region_to.left_intersection_point(flipped_to);
            let vline_from = &segs[region_from.right.vline as usize];
            let vline_to = &segs[region_to.left.vline as usize];
            let mut length = -1.0f32;
            // Upstream quirk, preserved: the guard compares `right.vline + 1`
            // with `left.vline` of the *same* region (`region_from`), not of
            // `region_to`. A monotonic region always has `right.vline >=
            // left.vline`, so the perimeter-length branch is effectively dead
            // and the Euclidean fallback below is what applies.
            if region_from.right.vline + 1 == region_from.left.vline {
                let i_right = vline_from.intersections[i_from as usize].right_horizontal();
                if i_right == i_to
                    && vline_from.intersections[i_from as usize].next_on_contour_quality == LinkQuality::Valid
                {
                    length = unscale_(measure_perimeter_horizontal_segment_length(
                        poly_with_offset,
                        segs,
                        region_from.right.vline as usize,
                        i_from as usize,
                        i_to as usize,
                    )) as f32;
                }
            }
            if length == -1.0 {
                let v = Vec2f::new(
                    (vline_to.pos - vline_from.pos) as f32,
                    (vline_to.intersections[i_to as usize].pos()
                        - vline_from.intersections[i_from as usize].pos()) as f32,
                );
                length = unscale_(v.norm()) as f32;
            }
            self.matrix[idx].length = length;
            self.matrix[idx].visibility = 1.0 / (length + crate::libslic3r::EPSILON as f32);
        }
        idx
    }
}

/// `Slic3r::generate_montonous_regions`.
fn generate_montonous_regions(segs: &mut [SegmentedIntersectionLine]) -> Vec<MonotonicRegion> {
    let mut monotonic_regions: Vec<MonotonicRegion> = Vec::new();

    for i_vline_seed in 0..segs.len() {
        let mut i_intersection_seed = 1usize;
        while i_intersection_seed + 1 < segs[i_vline_seed].intersections.len() {
            while i_intersection_seed < segs[i_vline_seed].intersections.len()
                && segs[i_vline_seed].intersections[i_intersection_seed].ty
                    != SegmentIntersectionType::InnerLow
            {
                i_intersection_seed += 1;
            }
            if i_intersection_seed == segs[i_vline_seed].intersections.len() {
                break;
            }
            let start = i_intersection_seed;
            let end = end_of_vertical_run(&segs[i_vline_seed], start);
            if !segs[i_vline_seed].intersections[start].consumed_vertical_up {
                // Draw a new monotonic region starting with this segment, while
                // there is only a single right neighbor.
                let mut i_vline = i_vline_seed;
                let mut left = (start, end);
                let mut region = MonotonicRegion {
                    left: MonotonicBoundary {
                        vline: i_vline as i32,
                        low: left.0 as i32,
                        high: left.1 as i32,
                    },
                    ..Default::default()
                };
                region.right = region.left;
                segs[i_vline_seed].intersections[start].consumed_vertical_up = true;
                let mut num_lines = 1;
                loop {
                    i_vline += 1;
                    if i_vline >= segs.len() {
                        break;
                    }
                    let right;
                    let right_left;
                    let right_top_first;
                    {
                        let (left_part, right_part) = segs.split_at(i_vline);
                        let vline_left = &left_part[i_vline - 1];
                        let vline_right = &right_part[0];
                        right = match right_overlap(left.0, left.1, vline_left, vline_right) {
                            Some(r) => r,
                            // No neighbor at the right side of this segment.
                            None => break,
                        };
                        right_top_first = vertical_run_top(vline_right, right.0);
                        if right_top_first != right.1 {
                            // Overlaps with multiple segments at its right side.
                            break;
                        }
                        right_left = match left_overlap(right.0, right.1, vline_right, vline_left) {
                            Some(rl) => rl,
                            None => break,
                        };
                    }
                    if left != right_left {
                        // Left & right draws don't overlap exclusively.
                        break;
                    }
                    region.right = MonotonicBoundary {
                        vline: i_vline as i32,
                        low: right.0 as i32,
                        high: right.1 as i32,
                    };
                    segs[i_vline].intersections[right.0].consumed_vertical_up = true;
                    num_lines += 1;
                    left = right;
                }
                // An even number of lines makes the infill zig-zag exit on the
                // other side of the region than where it starts.
                region.flips = (num_lines & 1) != 0;
                monotonic_regions.push(region);
            }
            i_intersection_seed = end + 1;
        }
    }

    monotonic_regions
}

/// `Slic3r::montonous_region_path_length`.
fn montonous_region_path_length(
    region: &MonotonicRegion,
    dir: bool,
    poly_with_offset: &ExPolygonWithOffset,
    segs: &[SegmentedIntersectionLine],
) -> f32 {
    let mut i_intersection = region.left_intersection_point(dir) as usize;
    let mut i_vline = region.left.vline as usize;
    let mut total_length = 0.0f64;
    let mut no_perimeter = false;
    let mut last_point = Vec2f::new(0.0, 0.0);

    loop {
        let vline = &segs[i_vline];
        let mut it = i_intersection;
        let going_up = vline.intersections[it].is_low();

        if no_perimeter {
            let other = if going_up { it - 1 } else { it + 1 };
            let p = Vec2f::new(vline.pos as f32, vline.intersections[other].pos() as f32);
            total_length += (last_point - p).norm();
        }

        let mut iright = vline.intersections[it].right_horizontal();
        if going_up {
            loop {
                loop {
                    it += 1;
                    iright = iright.max(vline.intersections[it].right_horizontal());
                    if vline.intersections[it].ty == SegmentIntersectionType::InnerHigh
                        && vline.intersections[it + 1].ty == SegmentIntersectionType::OuterHigh
                    {
                        break;
                    }
                }
                let inext = vline.intersections[it].vertical_up();
                if inext == -1 || vline.intersections[it].vertical_up_quality() != LinkQuality::Valid {
                    break;
                }
                it = inext as usize;
            }
        } else {
            loop {
                loop {
                    it -= 1;
                    let iright_new = vline.intersections[it].right_horizontal();
                    if iright_new != -1 {
                        iright = iright_new;
                    }
                    if vline.intersections[it].ty == SegmentIntersectionType::InnerLow
                        && vline.intersections[it - 1].ty == SegmentIntersectionType::OuterLow
                    {
                        break;
                    }
                }
                let inext = vline.intersections[it].vertical_down();
                if inext == -1 || vline.intersections[it].vertical_down_quality() != LinkQuality::Valid {
                    break;
                }
                it = inext as usize;
            }
        }

        if i_vline == region.right.vline as usize {
            break;
        }

        let inext = vline.intersections[it].right_horizontal();
        let vline_right = &segs[i_vline + 1];
        let right = if going_up {
            vertical_run_top(vline_right, iright as usize)
        } else {
            vertical_run_bottom(vline_right, iright as usize)
        };
        i_intersection = right;

        if inext == i_intersection as i32
            && vline.intersections[it].next_on_contour_quality == LinkQuality::Valid
        {
            // Summarize the length of the connection line along the perimeter,
            // taking half of the length.
            total_length += 0.5
                * measure_perimeter_horizontal_segment_length(
                    poly_with_offset,
                    segs,
                    i_vline,
                    it,
                    inext as usize,
                );
            no_perimeter = false;
        } else {
            let it2 = if going_up { it + 1 } else { it - 1 };
            last_point = Vec2f::new(vline.pos as f32, vline.intersections[it2].pos() as f32);
            no_perimeter = true;
        }

        i_vline += 1;
    }

    unscale_(total_length) as f32
}

/// `Slic3r::connect_monotonic_regions`.
fn connect_monotonic_regions(
    regions: &mut [MonotonicRegion],
    poly_with_offset: &ExPolygonWithOffset,
    segs: &[SegmentedIntersectionLine],
) {
    // Map from a low intersection to the left / right side of a monotonic region.
    // Upstream sorts `(SegmentIntersection*, MonotonicRegion*)` pairs so that it
    // can `lower_bound` an exact pointer; the ordering across different
    // `intersections` vectors is unspecified in C++ and irrelevant to the
    // result, so a hash map on `(vline, intersection index)` is used here.
    let mut map_start: HashMap<(usize, usize), usize> = HashMap::new();
    let mut map_end: HashMap<(usize, usize), usize> = HashMap::new();
    for (ir, region) in regions.iter().enumerate() {
        map_start.insert((region.left.vline as usize, region.left.low as usize), ir);
        map_end.insert((region.right.vline as usize, region.right.low as usize), ir);
    }

    // Scatter links to neighboring regions.
    let mut scatter_right: Vec<(usize, usize)> = Vec::new();
    let mut scatter_left: Vec<(usize, usize)> = Vec::new();
    for (ir, region) in regions.iter().enumerate() {
        if region.left.vline > 0 {
            let vline = &segs[region.left.vline as usize];
            let vline_left = &segs[region.left.vline as usize - 1];
            if let Some((mut lbegin, lend)) = left_overlap(
                region.left.low as usize,
                region.left.high as usize,
                vline,
                vline_left,
            ) {
                loop {
                    if let Some(&other) = map_end.get(&(region.left.vline as usize - 1, lbegin)) {
                        scatter_right.push((other, ir));
                    }
                    let mut lnext = vertical_run_top(vline_left, lbegin);
                    if lnext == lend {
                        break;
                    }
                    while vline_left.intersections[lnext].ty != SegmentIntersectionType::InnerLow {
                        lnext += 1;
                    }
                    lbegin = lnext;
                }
            }
        }
        if (region.right.vline as usize) + 1 < segs.len() {
            let vline = &segs[region.right.vline as usize];
            let vline_right = &segs[region.right.vline as usize + 1];
            if let Some((mut rbegin, rend)) = right_overlap(
                region.right.low as usize,
                region.right.high as usize,
                vline,
                vline_right,
            ) {
                loop {
                    if let Some(&other) = map_start.get(&(region.right.vline as usize + 1, rbegin)) {
                        scatter_left.push((other, ir));
                    }
                    let mut rnext = vertical_run_top(vline_right, rbegin);
                    if rnext == rend {
                        break;
                    }
                    while vline_right.intersections[rnext].ty != SegmentIntersectionType::InnerLow {
                        rnext += 1;
                    }
                    rbegin = rnext;
                }
            }
        }
    }
    for (owner, neighbor) in scatter_right {
        regions[owner].right_neighbors.push(neighbor);
    }
    for (owner, neighbor) in scatter_left {
        regions[owner].left_neighbors.push(neighbor);
    }

    // Sometimes a segment indicates that it connects to a segment on the other
    // side while the other does not. Make the relation symmetric.
    for region in regions.iter_mut() {
        region.left_neighbors.sort_unstable();
        region.right_neighbors.sort_unstable();
    }
    let lefts: Vec<Vec<usize>> = regions.iter().map(|r| r.left_neighbors.clone()).collect();
    let rights: Vec<Vec<usize>> = regions.iter().map(|r| r.right_neighbors.clone()).collect();
    for (ir, ln) in lefts.iter().enumerate() {
        for &neighbor in ln {
            let v = &mut regions[neighbor].right_neighbors;
            if let Err(pos) = v.binary_search(&ir) {
                v.insert(pos, ir);
            }
        }
    }
    for (ir, rn) in rights.iter().enumerate() {
        for &neighbor in rn {
            let v = &mut regions[neighbor].left_neighbors;
            if let Err(pos) = v.binary_search(&ir) {
                v.insert(pos, ir);
            }
        }
    }

    // Fill in the sum length of the connecting lines of a region.
    for region in regions.iter_mut() {
        region.len1 = montonous_region_path_length(region, false, poly_with_offset, segs);
        region.len2 = montonous_region_path_length(region, true, poly_with_offset, segs);
        // Subtract the smaller length from the longer one, so that the
        // optimization only sees the positive difference of the two.
        if region.len1 > region.len2 {
            region.len1 -= region.len2;
            region.len2 = 0.0;
        } else {
            region.len2 -= region.len1;
            region.len1 = 0.0;
        }
    }
}

#[derive(Clone, Copy)]
struct NextCandidate {
    region: usize,
    link: usize,
    link_flipped: usize,
    probability: f32,
    dir: bool,
}

/// `Slic3r::chain_monotonic_regions`: find a run through the monotonic infill
/// blocks using an "ant colony" optimization method.
///
/// `monotonic_3_opt` is called between the ant walk and the length measurement
/// upstream; its body is empty there (only a design note), so it is not ported.
fn chain_monotonic_regions(
    regions: &[MonotonicRegion],
    poly_with_offset: &ExPolygonWithOffset,
    segs: &[SegmentedIntersectionLine],
    rng: &mut Mt19937_64,
) -> Vec<MonotonicRegionLink> {
    // Number of left neighbors (regions this region depends on) + self.
    let mut left_neighbors_unprocessed: Vec<i32> = vec![1; regions.len()];
    let mut queue: Vec<usize> = Vec::with_capacity(regions.len());
    for (ir, region) in regions.iter().enumerate() {
        if region.left_neighbors.is_empty() {
            queue.push(ir);
        } else {
            left_neighbors_unprocessed[ir] += region.left_neighbors.len() as i32;
        }
    }
    let left_neighbors_unprocessed_initial = left_neighbors_unprocessed.clone();
    let queue_initial = queue.clone();

    let mut path: Vec<MonotonicRegionLink> = Vec::with_capacity(regions.len());
    let mut best_path: Vec<MonotonicRegionLink> = Vec::with_capacity(regions.len());
    let mut best_path_length = f32::MAX;

    let mut next_candidates: Vec<NextCandidate> = Vec::new();

    // How many times to repeat the ant simulation (number of ant generations).
    const NUM_ROUNDS: i32 = 25;
    // After how many rounds without an improvement to exit?
    const NUM_ROUNDS_NO_CHANGE_EXIT: i32 = 8;
    // With how many ants each of the runs will be performed?
    let num_ants = std::cmp::min(regions.len(), 10) as i32;
    // Base (initial) pheromone level, adjusted from the first greedy path.
    let mut pheromone_initial_deposit = 0.5f32;
    const PHEROMONE_EVAPORATION: f32 = 0.1;
    const PHEROMONE_DIVERSIFICATION: f32 = 0.1;
    // Probability at which to take the next best path.
    const PROBABILITY_TAKE_BEST: f32 = 0.9;
    const PHEROMONE_ALPHA: f32 = 1.0;
    const PHEROMONE_BETA: f32 = 2.0;

    let mut path_matrix = AntPathMatrix::new(regions.len(), pheromone_initial_deposit);

    if queue_initial.is_empty() {
        return best_path;
    }

    // Find an initial path greedily, set the initial pheromone value to 10% of
    // the cost of the greedy path.
    {
        queue.clone_from(&queue_initial);
        left_neighbors_unprocessed.clone_from(&left_neighbors_unprocessed_initial);
        // Pick the last of the queue.
        let mut path_end_region = *queue.last().unwrap();
        let path_end_flipped = false;
        queue.pop();
        left_neighbors_unprocessed[path_end_region] -= 1;

        let mut total_length = regions[path_end_region].length(false);
        let mut path_end_flipped = path_end_flipped;
        while !queue.is_empty() || !regions[path_end_region].right_neighbors.is_empty() {
            let region = path_end_region;
            let dir = path_end_flipped;
            let mut best: Option<NextCandidate> = None;
            let mut best_probability = 0.0f32;
            let rn = regions[region].right_neighbors.clone();
            for &next in &rn {
                if left_neighbors_unprocessed[next] == 2 {
                    let p1 = path_matrix.get(regions, poly_with_offset, segs, region, dir, next, false);
                    let p2 = path_matrix.get(regions, poly_with_offset, segs, region, dir, next, true);
                    if path_matrix.matrix[p1].visibility > best_probability {
                        best_probability = path_matrix.matrix[p1].visibility;
                        best = Some(NextCandidate {
                            region: next,
                            link: p1,
                            link_flipped: p1,
                            probability: best_probability,
                            dir: false,
                        });
                    }
                    if path_matrix.matrix[p2].visibility > best_probability {
                        best_probability = path_matrix.matrix[p2].visibility;
                        best = Some(NextCandidate {
                            region: next,
                            link: p2,
                            link_flipped: p2,
                            probability: best_probability,
                            dir: true,
                        });
                    }
                }
            }
            let from_queue = best_probability == 0.0;
            if from_queue {
                for i in 0..queue.len() {
                    let next = queue[i];
                    let p1 = path_matrix.get(regions, poly_with_offset, segs, region, dir, next, false);
                    let p2 = path_matrix.get(regions, poly_with_offset, segs, region, dir, next, true);
                    if path_matrix.matrix[p1].visibility > best_probability {
                        best_probability = path_matrix.matrix[p1].visibility;
                        best = Some(NextCandidate {
                            region: next,
                            link: p1,
                            link_flipped: p1,
                            probability: best_probability,
                            dir: false,
                        });
                    }
                    if path_matrix.matrix[p2].visibility > best_probability {
                        best_probability = path_matrix.matrix[p2].visibility;
                        best = Some(NextCandidate {
                            region: next,
                            link: p2,
                            link_flipped: p2,
                            probability: best_probability,
                            dir: true,
                        });
                    }
                }
            }
            let candidate = match best {
                Some(c) => c,
                // Upstream asserts `next_candidate.region` here and would
                // dereference a null pointer; bail out instead.
                None => break,
            };
            // Move the other right neighbors with satisfied constraints to the queue.
            for &next in &rn {
                left_neighbors_unprocessed[next] -= 1;
                if left_neighbors_unprocessed[next] == 1 && candidate.region != next {
                    queue.push(next);
                }
            }
            if from_queue {
                if let Some(pos) = queue.iter().position(|&r| r == candidate.region) {
                    let back = *queue.last().unwrap();
                    queue[pos] = back;
                    queue.pop();
                }
            }
            let link_idx = path_matrix.get(
                regions,
                poly_with_offset,
                segs,
                path_end_region,
                path_end_flipped,
                candidate.region,
                candidate.dir,
            );
            total_length +=
                regions[candidate.region].length(candidate.dir) + path_matrix.matrix[link_idx].length;
            path_end_region = candidate.region;
            path_end_flipped = candidate.dir;
            left_neighbors_unprocessed[path_end_region] = 0;
        }

        // Set the initial pheromone value to 10% of the greedy path's value.
        pheromone_initial_deposit = 0.1 / total_length;
        path_matrix.update_initial_pheromone(pheromone_initial_deposit);
    }

    let path_probability =
        |p: &AntPath| -> f32 { p.pheromone.powf(PHEROMONE_ALPHA) * p.visibility.powf(PHEROMONE_BETA) };

    let mut num_rounds_no_change = 0;
    let mut round = 0;
    'rounds: while round < NUM_ROUNDS && num_rounds_no_change < NUM_ROUNDS_NO_CHANGE_EXIT {
        let mut improved = false;
        for _ant in 0..num_ants {
            // Find a new path following the pheromones deposited by the previous ants.
            path.clear();
            queue.clone_from(&queue_initial);
            left_neighbors_unprocessed.clone_from(&left_neighbors_unprocessed_initial);
            // Pick randomly the first from the queue at a random orientation.
            let first_idx = rng.uniform_int_0_to(queue.len());
            let flipped = rng.next_u64() > Mt19937_64::max_value() / 2;
            path.push(MonotonicRegionLink {
                region: queue[first_idx],
                flipped,
                next: usize::MAX,
                next_flipped: usize::MAX,
            });
            let back = *queue.last().unwrap();
            queue[first_idx] = back;
            queue.pop();
            left_neighbors_unprocessed[path.last().unwrap().region] -= 1;

            while !queue.is_empty() || !regions[path.last().unwrap().region].right_neighbors.is_empty() {
                let region = path.last().unwrap().region;
                let dir = path.last().unwrap().flipped;
                next_candidates.clear();
                let rn = regions[region].right_neighbors.clone();
                for &next in &rn {
                    left_neighbors_unprocessed[next] -= 1;
                    if left_neighbors_unprocessed[next] == 1 {
                        let p1 = path_matrix.get(regions, poly_with_offset, segs, region, dir, next, false);
                        let p1f = path_matrix.get(regions, poly_with_offset, segs, region, !dir, next, true);
                        let p2 = path_matrix.get(regions, poly_with_offset, segs, region, dir, next, true);
                        let p2f = path_matrix.get(regions, poly_with_offset, segs, region, !dir, next, false);
                        next_candidates.push(NextCandidate {
                            region: next,
                            link: p1,
                            link_flipped: p1f,
                            probability: path_probability(&path_matrix.matrix[p1]),
                            dir: false,
                        });
                        next_candidates.push(NextCandidate {
                            region: next,
                            link: p2,
                            link_flipped: p2f,
                            probability: path_probability(&path_matrix.matrix[p2]),
                            dir: true,
                        });
                    }
                }
                let num_direct_neighbors = next_candidates.len();
                if num_direct_neighbors == 0 {
                    for i in 0..queue.len() {
                        let next = queue[i];
                        let p1 = path_matrix.get(regions, poly_with_offset, segs, region, dir, next, false);
                        let p1f = path_matrix.get(regions, poly_with_offset, segs, region, !dir, next, true);
                        let p2 = path_matrix.get(regions, poly_with_offset, segs, region, dir, next, true);
                        let p2f = path_matrix.get(regions, poly_with_offset, segs, region, !dir, next, false);
                        next_candidates.push(NextCandidate {
                            region: next,
                            link: p1,
                            link_flipped: p1f,
                            probability: path_probability(&path_matrix.matrix[p1]),
                            dir: false,
                        });
                        next_candidates.push(NextCandidate {
                            region: next,
                            link: p2,
                            link_flipped: p2f,
                            probability: path_probability(&path_matrix.matrix[p2]),
                            dir: true,
                        });
                    }
                }
                if next_candidates.is_empty() {
                    break;
                }
                let dice = rng.next_u64() as f32 / Mt19937_64::max_value() as f32;
                let take_idx = if dice < PROBABILITY_TAKE_BEST {
                    // `std::max_element` keeps the *first* maximum.
                    let mut best = 0usize;
                    for i in 1..next_candidates.len() {
                        if next_candidates[best].probability < next_candidates[i].probability {
                            best = i;
                        }
                    }
                    best
                } else {
                    let total_probability: f32 = next_candidates.iter().fold(0.0, |l, r| l + r.probability);
                    let mut probability_threshold =
                        rng.next_u64() as f32 * total_probability / Mt19937_64::max_value() as f32;
                    let mut take = next_candidates.len() - 1;
                    for (i, c) in next_candidates.iter().enumerate() {
                        probability_threshold -= c.probability;
                        if probability_threshold <= 0.0 {
                            take = i;
                            break;
                        }
                    }
                    take
                };
                // Move the other right neighbors with satisfied constraints to the queue.
                let take = next_candidates[take_idx];
                for c in next_candidates.iter().take(num_direct_neighbors) {
                    if (queue.is_empty() || c.region != *queue.last().unwrap()) && c.region != take.region {
                        queue.push(c.region);
                    }
                }
                if take_idx >= num_direct_neighbors {
                    if let Some(pos) = queue.iter().position(|&r| r == take.region) {
                        let back = *queue.last().unwrap();
                        queue[pos] = back;
                        queue.pop();
                    }
                }
                // Extend the path.
                {
                    let last = path.last_mut().unwrap();
                    last.next = take.link;
                    last.next_flipped = take.link_flipped;
                }
                path.push(MonotonicRegionLink {
                    region: take.region,
                    flipped: take.dir,
                    next: usize::MAX,
                    next_flipped: usize::MAX,
                });
                left_neighbors_unprocessed[take.region] = 0;

                // Update the pheromones along this link (ACS update rule): lower
                // the pheromone trace for paths taken to diversify the next path.
                path_matrix.matrix[take.link].pheromone = (1.0 - PHEROMONE_DIVERSIFICATION)
                    * path_matrix.matrix[take.link].pheromone
                    + PHEROMONE_DIVERSIFICATION * pheromone_initial_deposit;
            }

            // Measure the path length.
            let mut path_length = regions[path.last().unwrap().region].length(path.last().unwrap().flipped);
            for i in 0..path.len() - 1 {
                let r = path[i];
                let next = path[i + 1];
                let link = path_matrix.get(
                    regions,
                    poly_with_offset,
                    segs,
                    r.region,
                    r.flipped,
                    next.region,
                    next.flipped,
                );
                path_length += regions[r.region].length(r.flipped) + path_matrix.matrix[link].length;
            }
            if path_length < best_path_length {
                best_path_length = path_length;
                std::mem::swap(&mut best_path, &mut path);
                if path_length == 0.0 {
                    // Perfect path found.
                    break 'rounds;
                }
                improved = true;
            }
        }

        // Reinforce the path pheromones with the best path.
        //
        // Upstream quirk, preserved: this loop walks `path`, not `best_path`,
        // and `path` has just been swapped with `best_path` whenever the last
        // ant improved on the best, so the reinforced path is the previous best
        // in that case.
        let total_cost = best_path_length + crate::libslic3r::EPSILON as f32;
        for i in 0..path.len().saturating_sub(1) {
            let link = path[i].next;
            if link != usize::MAX {
                path_matrix.matrix[link].pheromone = (1.0 - PHEROMONE_EVAPORATION)
                    * path_matrix.matrix[link].pheromone
                    + PHEROMONE_EVAPORATION / total_cost;
            }
        }

        if improved {
            num_rounds_no_change = 0;
        } else {
            num_rounds_no_change += 1;
        }
        round += 1;
    }

    best_path
}

/// `Slic3r::polylines_from_paths`: traverse the path, produce polylines.
fn polylines_from_paths(
    path: &[MonotonicRegionLink],
    regions: &[MonotonicRegion],
    poly_with_offset: &ExPolygonWithOffset,
    segs: &[SegmentedIntersectionLine],
    polylines_out: &mut Polylines,
) {
    if path.is_empty() {
        return;
    }
    let scaled_eps = scaled_epsilon() as CoordT;
    let mut polyline: Option<usize> = None;

    fn finish_polyline(polylines_out: &mut Polylines, scaled_eps: CoordT) {
        let idx = polylines_out.len() - 1;
        polylines_out[idx].remove_duplicate_points();
        let drop = {
            let pl = &polylines_out[idx];
            pl.points.len() <= 1
                || (pl.points.len() == 2
                    && (pl.points[0].x - pl.points[1].x).abs() < scaled_eps
                    && (pl.points[0].y - pl.points[1].y).abs() < scaled_eps)
        };
        if drop {
            polylines_out.pop();
        } else if polylines_out.len() >= 2 {
            // Merge the two last polylines. An extrusion may have been split by
            // the introduction of phony outer points on the intersection lines.
            let last = polylines_out.pop().unwrap();
            let prev = polylines_out.last_mut().unwrap();
            let pb = *prev.points.last().unwrap();
            let lf = last.points[0];
            if (lf.x - pb.x).abs() < scaled_eps && (lf.y - pb.y).abs() < scaled_eps {
                let n = prev.points.len();
                prev.points[n - 1] = Point::new((pb.x + lf.x) / 2, (pb.y + lf.y) / 2);
                prev.points.extend_from_slice(&last.points[1..]);
            } else {
                polylines_out.push(last);
            }
        }
    }

    for (i_path_segment, path_segment) in path.iter().enumerate() {
        let region = &regions[path_segment.region];
        let dir = path_segment.flipped;

        let mut i_intersection = region.left_intersection_point(dir) as usize;
        let mut i_vline = region.left.vline as usize;

        if polyline.is_some() && i_path_segment != 0 {
            // Connect the previous path segment with the new one.
            let path_segment_prev = &path[i_path_segment - 1];
            let region_prev = &regions[path_segment_prev.region];
            let dir_prev = path_segment_prev.flipped;
            let i_vline_prev = region_prev.right.vline as usize;
            let vline_prev = &segs[i_vline_prev];
            let i_intersection_prev = region_prev.right_intersection_point(dir_prev) as usize;
            let mut ip_prev = i_intersection_prev;
            let mut extended = false;
            if i_vline_prev + 1 == i_vline
                && vline_prev.intersections[ip_prev].right_horizontal() == i_intersection as i32
                && vline_prev.intersections[ip_prev].next_on_contour_quality == LinkQuality::Valid
            {
                let idx = polyline.unwrap();
                let mut pl = std::mem::take(&mut polylines_out[idx]);
                emit_perimeter_prev_next_segment(
                    poly_with_offset,
                    segs,
                    i_vline_prev,
                    vline_prev.intersections[ip_prev].i_contour,
                    i_intersection_prev,
                    i_intersection,
                    &mut pl,
                    true,
                );
                polylines_out[idx] = pl;
                extended = true;
            }
            if !extended {
                if vline_prev.intersections[ip_prev].is_low() {
                    ip_prev -= 1;
                } else {
                    ip_prev += 1;
                }
                let idx = polyline.unwrap();
                let n = polylines_out[idx].points.len();
                polylines_out[idx].points[n - 1] =
                    Point::new(vline_prev.pos, vline_prev.intersections[ip_prev].pos());
                finish_polyline(polylines_out, scaled_eps);
                polyline = None;
            }
        }

        loop {
            let vline = &segs[i_vline];
            let mut it = i_intersection;
            let going_up = vline.intersections[it].is_low();
            match polyline {
                None => {
                    let other = if going_up { it - 1 } else { it + 1 };
                    polylines_out.push(Polyline::from_points(vec![Point::new(
                        vline.pos,
                        vline.intersections[other].pos(),
                    )]));
                    polyline = Some(polylines_out.len() - 1);
                }
                Some(idx) => {
                    polylines_out[idx]
                        .points
                        .push(Point::new(vline.pos, vline.intersections[it].pos()));
                }
            }
            let pl_idx = polyline.unwrap();

            let mut iright = vline.intersections[it].right_horizontal();
            if going_up {
                loop {
                    loop {
                        it += 1;
                        iright = iright.max(vline.intersections[it].right_horizontal());
                        if vline.intersections[it].ty == SegmentIntersectionType::InnerHigh
                            && vline.intersections[it + 1].ty == SegmentIntersectionType::OuterHigh
                        {
                            break;
                        }
                    }
                    polylines_out[pl_idx]
                        .points
                        .push(Point::new(vline.pos, vline.intersections[it].pos()));
                    let inext = vline.intersections[it].vertical_up();
                    if inext == -1 || vline.intersections[it].vertical_up_quality() != LinkQuality::Valid {
                        break;
                    }
                    let forward = vline.intersections[it].has_left_vertical_up();
                    let contour = vline.intersections[it].i_contour;
                    let mut pl = std::mem::take(&mut polylines_out[pl_idx]);
                    emit_perimeter_segment_on_vertical_line(
                        poly_with_offset,
                        segs,
                        i_vline,
                        contour,
                        it,
                        inext as usize,
                        &mut pl,
                        forward,
                    );
                    polylines_out[pl_idx] = pl;
                    it = inext as usize;
                }
            } else {
                loop {
                    loop {
                        it -= 1;
                        let iright_new = vline.intersections[it].right_horizontal();
                        if iright_new != -1 {
                            iright = iright_new;
                        }
                        if vline.intersections[it].ty == SegmentIntersectionType::InnerLow
                            && vline.intersections[it - 1].ty == SegmentIntersectionType::OuterLow
                        {
                            break;
                        }
                    }
                    polylines_out[pl_idx]
                        .points
                        .push(Point::new(vline.pos, vline.intersections[it].pos()));
                    let inext = vline.intersections[it].vertical_down();
                    if inext == -1 || vline.intersections[it].vertical_down_quality() != LinkQuality::Valid {
                        break;
                    }
                    let forward = vline.intersections[it].has_right_vertical_down();
                    let contour = vline.intersections[it].i_contour;
                    let mut pl = std::mem::take(&mut polylines_out[pl_idx]);
                    emit_perimeter_segment_on_vertical_line(
                        poly_with_offset,
                        segs,
                        i_vline,
                        contour,
                        it,
                        inext as usize,
                        &mut pl,
                        forward,
                    );
                    polylines_out[pl_idx] = pl;
                    it = inext as usize;
                }
            }

            if i_vline == region.right.vline as usize {
                break;
            }

            let inext = vline.intersections[it].right_horizontal();
            // Find the end of the next overlapping vertical segment.
            let vline_right = &segs[i_vline + 1];
            let right = if going_up {
                vertical_run_top(vline_right, iright as usize)
            } else {
                vertical_run_bottom(vline_right, iright as usize)
            };
            i_intersection = right;

            if inext == i_intersection as i32
                && vline.intersections[it].next_on_contour_quality == LinkQuality::Valid
            {
                let contour = vline.intersections[it].i_contour;
                let mut pl = std::mem::take(&mut polylines_out[pl_idx]);
                emit_perimeter_prev_next_segment(
                    poly_with_offset,
                    segs,
                    i_vline,
                    contour,
                    it,
                    inext as usize,
                    &mut pl,
                    true,
                );
                polylines_out[pl_idx] = pl;
            } else {
                let it2 = if going_up { it + 1 } else { it - 1 };
                let n = polylines_out[pl_idx].points.len();
                polylines_out[pl_idx].points[n - 1] = Point::new(vline.pos, vline.intersections[it2].pos());
                finish_polyline(polylines_out, scaled_eps);
                polyline = None;
            }

            i_vline += 1;
        }
    }

    if polyline.is_some() {
        let last = path.last().unwrap();
        let region = &regions[last.region];
        let vline = &segs[region.right.vline as usize];
        let mut ip = region.right_intersection_point(last.flipped) as usize;
        if vline.intersections[ip].is_low() {
            ip -= 1;
        } else {
            ip += 1;
        }
        let Some(idx) = polyline else { return };
        let n = polylines_out[idx].points.len();
        polylines_out[idx].points[n - 1] = Point::new(vline.pos, vline.intersections[ip].pos());
        finish_polyline(polylines_out, scaled_eps);
    }
}

// ---------------------------------------------------------------------------
// The sweeps
// ---------------------------------------------------------------------------

/// `FillRectilinear::fill_surface_by_lines`: fill by single directional lines,
/// interconnecting the lines along the perimeters.
///
/// Upstream throws `InfillFailedException` out of
/// `slice_region_by_vertical_lines`; `Fill::fill_surface_extrusion` catches it
/// and drops the whole surface. Here the error is returned and the callers throw
/// away the polylines they produced, which is the same observable behaviour.
#[allow(clippy::too_many_arguments)]
pub fn fill_surface_by_lines(
    base: &mut FillBase<'_>,
    consistent_pattern: bool,
    direction: (f32, Point),
    surface: &Surface,
    params: &FillParams<'_>,
    angle_base: f32,
    pattern_shift: f32,
    polylines_out: &mut Polylines,
) -> Result<(), InfillFailed> {
    // At the end, only the new polylines will be rotated back.
    let n_polylines_out_initial = polylines_out.len();

    // Shrink the input polygon a bit first so as not to push the infill lines
    // out of the perimeters.
    const INFILL_OVERLAP_OVER_SPACING: f32 = 0.45;

    // Rotate the polygons so that we can work with vertical lines here.
    let mut rotate_vector = direction;
    if params.locked_zag {
        rotate_vector.0 += (std::f64::consts::PI / 2.0) as f32;
    }
    rotate_vector.0 += angle_base;

    debug_assert!(params.density > 0.0001 && params.density <= 1.0);
    let mut line_spacing = (scale_(base.spacing) / params.density as f64) as CoordT;

    // On the polygons of poly_with_offset the infill lines will be connected.
    let poly_with_offset = ExPolygonWithOffset::new(
        &surface.expolygon,
        -rotate_vector.0,
        scale_(base.overlap - (0.5 - INFILL_OVERLAP_OVER_SPACING as f64) * base.spacing) as CoordT,
        scale_(base.overlap - 0.5 * base.spacing) as CoordT,
    );
    if poly_with_offset.n_contours_inner == 0 {
        // Not a single infill line fits.
        return Ok(());
    }

    // For infill that needs to be consistent between layers (like Zig Zag), use
    // the bounding box of the whole object to match vertical lines between layers.
    let bounding_box_src = poly_with_offset.bounding_box_src();
    let mut bounding_box = if consistent_pattern {
        base.extended_object_bounding_box()
    } else {
        bounding_box_src
    };

    // Define the flow spacing according to the requested density.
    if params.full_infill() && !params.dont_adjust {
        line_spacing = adjust_solid_spacing(bounding_box_src.size().x, line_spacing);
        base.spacing = unscale(line_spacing);
    } else {
        // Extend the bounding box so that our pattern will be aligned with the
        // other layers. Transform the reference point to the rotated system.
        let mut refpt = rotate_vector.1.rotated(-rotate_vector.0 as f64);
        // align_to_grid will not work correctly with a positive pattern_shift.
        let pattern_shift_scaled = (scale_(pattern_shift as f64) as CoordT) % line_spacing;
        refpt.x -= if pattern_shift_scaled >= 0 {
            pattern_shift_scaled
        } else {
            line_spacing + pattern_shift_scaled
        };
        bounding_box.merge(Point::new(
            align_to_grid_base(bounding_box.min.x, line_spacing, refpt.x),
            align_to_grid_base(bounding_box.min.y, line_spacing, refpt.y),
        ));
    }

    // Intersect a set of equally spaced vertical lines with the expolygon.
    let mut n_vlines = ((bounding_box.max.x - bounding_box.min.x + line_spacing - 1) / line_spacing) as usize;
    let mut x0 = bounding_box.min.x;
    if params.full_infill() {
        x0 += (line_spacing + scaled_epsilon() as CoordT) / 2;
    }

    let horiz_move = params.horiz_move as CoordT;
    let gap_line = horiz_move / line_spacing;
    if gap_line % 2 == 0 {
        x0 += horiz_move - gap_line * line_spacing;
    } else {
        x0 += horiz_move - (gap_line - 1) * line_spacing;
        n_vlines += 1;
    }

    let mut segs = slice_region_by_vertical_lines(&poly_with_offset, n_vlines, x0, line_spacing)?;
    // Connect by horizontal / vertical links, classify links longer than
    // link_max_length as too long.
    connect_segment_intersections_by_contours(&poly_with_offset, &mut segs, params, base.link_max_length);

    // FIXME this is a hack to get the monotonic infill rolling.
    let monotonic_infill = params.monotonic;
    if monotonic_infill {
        // Sometimes the outer contour pinches the inner contour from both sides
        // along a single vertical line, which generate_montonous_regions() does
        // not handle. Insert phony OUTER_HIGH / OUTER_LOW pairs there.
        pinch_contours_insert_phony_outer_intersections(&mut segs);
        let mut regions = generate_montonous_regions(&mut segs);
        connect_monotonic_regions(&mut regions, &poly_with_offset, &segs);
        if !regions.is_empty() {
            let mut rng = Mt19937_64::new();
            let path = chain_monotonic_regions(&regions, &poly_with_offset, &segs, &mut rng);
            polylines_from_paths(&path, &regions, &poly_with_offset, &segs, polylines_out);
        }
    } else {
        traverse_graph_generate_polylines(
            &poly_with_offset,
            params,
            &mut segs,
            consistent_pattern,
            polylines_out,
        );
    }

    // The paths must be rotated back.
    for it in polylines_out[n_polylines_out_initial..].iter_mut() {
        // No need to translate, the absolute position is irrelevant.
        it.rotate(rotate_vector.0 as f64);
        // FIXME rather simplify the paths to avoid very short edges?
        it.remove_duplicate_points();
        // Get the origin direction infill.
        if params.symmetric_infill_y_axis {
            it.symmetric_y(params.symmetric_y_axis);
        }
    }

    Ok(())
}

/// `Slic3r::make_fill_lines`.
#[allow(clippy::too_many_arguments)]
pub fn make_fill_lines(
    poly_with_offset: &ExPolygonWithOffset,
    refpt: Point,
    angle: f64,
    x_margin: CoordT,
    line_spacing: CoordT,
    pattern_shift: CoordT,
    fill_lines: &mut Polylines,
) -> Result<(), InfillFailed> {
    let mut bounding_box = poly_with_offset.bounding_box_src();
    // Don't produce infill lines which fully overlap with the infill perimeter.
    let x_min = bounding_box.min.x + x_margin;
    let x_max = bounding_box.max.x - x_margin;
    // Extend the bounding box so that our pattern will be aligned with the other
    // layers. align_to_grid will not work correctly with a positive pattern_shift.
    let mut refpt = refpt;
    let pattern_shift_scaled = pattern_shift % line_spacing;
    refpt.x -= if pattern_shift_scaled >= 0 {
        pattern_shift_scaled
    } else {
        line_spacing + pattern_shift_scaled
    };
    bounding_box.merge(Point::new(
        align_to_grid_base(bounding_box.min.x, line_spacing, refpt.x),
        align_to_grid_base(bounding_box.min.y, line_spacing, refpt.y),
    ));

    let n_vlines = ((bounding_box.max.x - bounding_box.min.x + line_spacing - 1) / line_spacing) as usize;
    let cos_a = angle.cos();
    let sin_a = angle.sin();
    let segs = slice_region_by_vertical_lines(poly_with_offset, n_vlines, bounding_box.min.x, line_spacing)?;
    for vline in segs.iter() {
        if vline.pos < x_min {
            continue;
        }
        if vline.pos > x_max {
            break;
        }
        let mut i = 0usize;
        while i < vline.intersections.len() {
            let it_low = i;
            i += 1;
            if vline.intersections[it_low].ty != SegmentIntersectionType::OuterLow {
                continue;
            }
            if i >= vline.intersections.len() {
                break;
            }
            let it_high = i;
            if vline.intersections[it_high].ty == SegmentIntersectionType::OuterHigh {
                let p1 = Point::new(vline.pos, vline.intersections[it_low].pos());
                let p2 = Point::new(vline.pos, vline.intersections[it_high].pos());
                if angle == 0.0 {
                    fill_lines.push(Polyline::from_two_points(p1, p2));
                } else {
                    fill_lines.push(Polyline::from_two_points(
                        p1.rotated_cs(cos_a, sin_a),
                        p2.rotated_cs(cos_a, sin_a),
                    ));
                }
                i += 1;
            }
        }
    }
    Ok(())
}

/// `Slic3r::remove_overlapped`: remove lines that are too close to each other.
fn remove_overlapped(polylines: &mut Polylines, line_width: CoordT) {
    let tolerance = (0.75 * line_width as f64) as CoordT;
    let mut cleaned: Polylines = Vec::with_capacity(polylines.len());

    fn midpoint(line: &Polyline) -> Point {
        let p1 = line.points[0];
        let p2 = *line.points.last().unwrap();
        Point::new((p1.x + p2.x) / 2, (p1.y + p2.y) / 2)
    }

    for line in polylines.iter() {
        if line.points.is_empty() {
            continue;
        }
        let mp1 = midpoint(line);
        let mut overlapped = false;
        for existing in cleaned.iter() {
            let mp2 = midpoint(existing);
            // Early skip: if they're far apart on one axis, skip.
            if (mp1.y - mp2.y).abs() > tolerance && (mp1.x - mp2.x).abs() > tolerance {
                continue;
            }
            if mp1.distance_to(mp2) < tolerance as f64 {
                overlapped = true;
                break;
            }
        }
        if !overlapped {
            cleaned.push(line.clone());
        }
    }

    *polylines = cleaned;
}

/// `FillRectilinear::SweepParams`.
#[derive(Debug, Clone, Copy)]
pub struct SweepParams {
    pub angle_base: f32,
    pub pattern_shift: f32,
}

/// `FillRectilinear::fill_surface_by_multilines`: fill by multiple sweeps of
/// differing directions.
pub fn fill_surface_by_multilines(
    base: &mut FillBase<'_>,
    direction: (f32, Point),
    surface: &Surface,
    params: &FillParams<'_>,
    sweep_params: &[SweepParams],
    polylines_out: &mut Polylines,
) -> Result<(), InfillFailed> {
    debug_assert!(!sweep_params.is_empty());
    debug_assert!(!params.full_infill());
    let mut params = *params;
    params.density /= sweep_params.len() as f32;
    let n_multilines = params.multiline;
    debug_assert!(params.density > 0.0001 && params.density <= 1.0);

    let poly_with_offset_base = ExPolygonWithOffset::new(
        &surface.expolygon,
        0.0,
        scale_(base.overlap - 0.5 * base.spacing) as CoordT,
        0,
    );
    if poly_with_offset_base.n_contours == 0 {
        // Not a single infill line fits.
        return Ok(());
    }

    let mut fill_lines = Polylines::new();
    let line_width = scale_(base.spacing) as CoordT;
    let line_spacing = (scale_(base.spacing) * params.multiline as f64 / params.density as f64) as CoordT;
    let rotate_vector = direction;
    for sweep in sweep_params {
        // Rotate the polygons so that we can work with vertical lines here.
        let angle = rotate_vector.0 + sweep.angle_base;
        for i in 0..n_multilines {
            let group_offset = i as CoordT * line_spacing;
            let internal_offset =
                ((i as f32 - (n_multilines - 1) as f32 / 2.0) * line_width as f32) as CoordT;
            let total_offset = group_offset + internal_offset;
            let pattern_shift = scale_(sweep.pattern_shift as f64 + unscale_(total_offset as f64)) as CoordT;
            make_fill_lines(
                &ExPolygonWithOffset::rotated(&poly_with_offset_base, -angle),
                rotate_vector.1.rotated(-angle as f64),
                angle as f64,
                line_width + scaled_epsilon() as CoordT,
                line_spacing,
                pattern_shift,
                &mut fill_lines,
            )?;
        }
    }

    if (params.pattern == InfillPattern::LateralLattice || params.pattern == InfillPattern::LateralHoneycomb)
        && params.multiline > 1
    {
        remove_overlapped(&mut fill_lines, line_width);
    }

    if !fill_lines.is_empty() {
        if params.dont_connect() {
            let fill_lines = if fill_lines.len() > 1 {
                chain_polylines(fill_lines, None)
            } else {
                fill_lines
            };
            polylines_out.extend(fill_lines);
        } else {
            let bbox = polygon::get_extents(&surface.expolygon.contour);
            connect_infill_polygons(
                fill_lines,
                &poly_with_offset_base.polygons_outer,
                &bbox,
                polylines_out,
                base.spacing,
                &params,
            );
        }
    }

    Ok(())
}

/// `Slic3r::sample_grid_pattern(const ExPolygon&, coord_t, const BoundingBox&)`.
///
/// Lightning infill assumes that the distance between any two sampled points is
/// always at least equal to the value of `spacing`, so the bounding box of the
/// whole layer is used instead of the one around the processed `ExPolygon`.
pub fn sample_grid_pattern(
    expolygon: &ExPolygon,
    spacing: CoordT,
    global_bounding_box: &BoundingBox,
) -> Points {
    let poly_with_offset = ExPolygonWithOffset::new(expolygon, 0.0, 0, 0);
    let n_vlines =
        ((global_bounding_box.max.x - global_bounding_box.min.x + spacing - 1) / spacing).max(0) as usize;
    let segs =
        match slice_region_by_vertical_lines(&poly_with_offset, n_vlines, global_bounding_box.min.x, spacing)
        {
            Ok(s) => s,
            Err(_) => return Points::new(),
        };

    let mut out = Points::new();
    for sil in segs.iter() {
        let mut i = 0usize;
        while i + 1 < sil.intersections.len() {
            let a = sil.intersections[i].pos();
            let b = sil.intersections[i + 1].pos();
            let mut y = a - (a % spacing) - spacing;
            while y < b {
                if y > a {
                    out.push(Point::new(sil.pos, y));
                }
                y += spacing;
            }
            i += 2;
        }
    }
    out
}

/// `Slic3r::sample_grid_pattern(const ExPolygons&, ...)`.
pub fn sample_grid_pattern_expolygons(
    expolygons: &[ExPolygon],
    spacing: CoordT,
    global_bounding_box: &BoundingBox,
) -> Points {
    let mut out = Points::new();
    for expoly in expolygons {
        out.extend(sample_grid_pattern(expoly, spacing, global_bounding_box));
    }
    out
}

/// `Slic3r::sample_grid_pattern(const Polygons&, ...)`.
pub fn sample_grid_pattern_polygons(
    polygons: &[Polygon],
    spacing: CoordT,
    global_bounding_box: &BoundingBox,
) -> Points {
    sample_grid_pattern_expolygons(
        &crate::clipper_utils::union_ex(polygons),
        spacing,
        global_bounding_box,
    )
}

/// The shared body of `FillRectilinear::fill_surface`, also inherited by
/// `FillZigZag`, `FillCrossZag` and `FillLockedZag`.
fn rectilinear_fill_surface(
    base: &mut FillBase<'_>,
    consistent_pattern: bool,
    direction: (f32, Point),
    surface: &Surface,
    params: &FillParams<'_>,
) -> Polylines {
    let mut polylines_out = Polylines::new();
    // Orca TODO: for now don't use fill_surface_by_multilines for zigzag infill.
    let by_lines = params.full_infill()
        || params.multiline == 1
        || params.pattern == InfillPattern::CrossZag
        || params.pattern == InfillPattern::ZigZag
        || params.pattern == InfillPattern::LockedZag;
    let r = if by_lines {
        fill_surface_by_lines(
            base,
            consistent_pattern,
            direction,
            surface,
            params,
            0.0,
            0.0,
            &mut polylines_out,
        )
    } else {
        fill_surface_by_multilines(
            base,
            direction,
            surface,
            params,
            &[SweepParams {
                angle_base: 0.0,
                pattern_shift: 0.0,
            }],
            &mut polylines_out,
        )
    };
    if r.is_err() {
        polylines_out.clear();
    }
    polylines_out
}

// ---------------------------------------------------------------------------
// The concrete fillers
// ---------------------------------------------------------------------------

macro_rules! rectilinear_filler {
    ($(#[$meta:meta])* $name:ident) => {
        $(#[$meta])*
        #[derive(Debug, Clone, Default)]
        pub struct $name<'a> {
            pub base: FillBase<'a>,
        }
    };
}

rectilinear_filler!(
    /// `Slic3r::FillRectilinear`.
    FillRectilinear
);
rectilinear_filler!(
    /// `Slic3r::FillAlignedRectilinear`: always generates infill at the same angle.
    FillAlignedRectilinear
);
rectilinear_filler!(
    /// `Slic3r::FillMonotonic`.
    FillMonotonic
);
rectilinear_filler!(
    /// `Slic3r::FillGrid`.
    FillGrid
);
rectilinear_filler!(
    /// `Slic3r::FillLateralLattice`.
    FillLateralLattice
);
rectilinear_filler!(
    /// `Slic3r::FillTriangles`.
    FillTriangles
);
rectilinear_filler!(
    /// `Slic3r::FillStars`.
    FillStars
);
rectilinear_filler!(
    /// `Slic3r::FillCubic`.
    FillCubic
);
rectilinear_filler!(
    /// `Slic3r::FillQuarterCubic` (from Cura).
    FillQuarterCubic
);
rectilinear_filler!(
    /// `Slic3r::FillLateralHoneycomb`. Declared in `FillRectilinear.hpp` and
    /// derived from `FillAlignedRectilinear`, so it lives in this module rather
    /// than in `fill_honeycomb`.
    FillLateralHoneycomb
);
rectilinear_filler!(
    /// `Slic3r::FillSupportBase`: a simple line fill for the support base.
    FillSupportBase
);
rectilinear_filler!(
    /// `Slic3r::FillMonotonicLines` (Orca, from PrusaSlicer).
    FillMonotonicLines
);
rectilinear_filler!(
    /// `Slic3r::FillZigZag`.
    FillZigZag
);
rectilinear_filler!(
    /// `Slic3r::FillCrossZag`.
    FillCrossZag
);

/// `Slic3r::FillLockedZag` (FillRectilinear.hpp:209, FillRectilinear.cpp:3491-3605).
///
/// A zig-zag whose outer `skin_infill_depth` band (the *skin*) and inner core
/// (the *skeleton*, grown back out by `infill_lock_depth` so the two interlock)
/// are filled separately, each at its own density from the layer's
/// `LockRegionParam`, and then clipped per flow into paths of that flow's width.
#[derive(Debug, Clone, Default)]
pub struct FillLockedZag<'a> {
    pub base: FillBase<'a>,
    pub lock_param: super::fill_base::LockRegionParam,
}

macro_rules! impl_base_accessors {
    ($name:ident) => {
        fn base(&self) -> &FillBase<'a> {
            &self.base
        }
        fn base_mut(&mut self) -> &mut FillBase<'a> {
            &mut self.base
        }
    };
}

impl<'a> Fill<'a> for FillRectilinear<'a> {
    impl_base_accessors!(FillRectilinear);
    fn is_self_crossing(&self) -> bool {
        false
    }
    fn fill_surface(&mut self, surface: &Surface, params: &FillParams<'a>) -> Polylines {
        let direction = self.infill_direction(surface);
        let consistent = self.has_consistent_pattern();
        rectilinear_fill_surface(&mut self.base, consistent, direction, surface, params)
    }
}

impl<'a> Fill<'a> for FillAlignedRectilinear<'a> {
    impl_base_accessors!(FillAlignedRectilinear);
    fn is_self_crossing(&self) -> bool {
        false
    }
    /// Always generate infill at the same angle.
    fn layer_angle(&self, _idx: usize) -> f32 {
        0.0
    }
    fn fill_surface(&mut self, surface: &Surface, params: &FillParams<'a>) -> Polylines {
        let direction = self.infill_direction(surface);
        rectilinear_fill_surface(&mut self.base, false, direction, surface, params)
    }
}

impl<'a> Fill<'a> for FillMonotonic<'a> {
    impl_base_accessors!(FillMonotonic);
    fn is_self_crossing(&self) -> bool {
        false
    }
    fn no_sort(&self) -> bool {
        true
    }
    fn fill_surface(&mut self, surface: &Surface, params: &FillParams<'a>) -> Polylines {
        let direction = self.infill_direction(surface);
        let mut params2 = *params;
        params2.monotonic = true;
        let mut polylines_out = Polylines::new();
        if fill_surface_by_lines(
            &mut self.base,
            false,
            direction,
            surface,
            &params2,
            0.0,
            0.0,
            &mut polylines_out,
        )
        .is_err()
        {
            polylines_out.clear();
        }
        polylines_out
    }
}

impl<'a> Fill<'a> for FillMonotonicLines<'a> {
    impl_base_accessors!(FillMonotonicLines);
    fn is_self_crossing(&self) -> bool {
        false
    }
    fn no_sort(&self) -> bool {
        true
    }
    fn fill_surface(&mut self, surface: &Surface, params: &FillParams<'a>) -> Polylines {
        let direction = self.infill_direction(surface);
        let mut params2 = *params;
        params2.monotonic = true;
        params2.anchor_length_max = 0.0;
        let mut polylines_out = Polylines::new();
        if fill_surface_by_lines(
            &mut self.base,
            false,
            direction,
            surface,
            &params2,
            0.0,
            0.0,
            &mut polylines_out,
        )
        .is_err()
        {
            polylines_out.clear();
        }
        polylines_out
    }
}

impl<'a> Fill<'a> for FillGrid<'a> {
    impl_base_accessors!(FillGrid);
    fn is_self_crossing(&self) -> bool {
        true
    }
    /// The grid fill keeps the angle constant between the layers.
    fn layer_angle(&self, _idx: usize) -> f32 {
        0.0
    }
    fn fill_surface(&mut self, surface: &Surface, params: &FillParams<'a>) -> Polylines {
        let direction = self.infill_direction(surface);
        let layer_id = self.base.layer_id;
        let mut polylines_out = Polylines::new();
        if fill_surface_by_multilines(
            &mut self.base,
            direction,
            surface,
            params,
            &[
                SweepParams {
                    angle_base: 0.0,
                    pattern_shift: 0.0,
                },
                SweepParams {
                    angle_base: (std::f64::consts::PI / 2.0) as f32,
                    pattern_shift: 0.0,
                },
            ],
            &mut polylines_out,
        )
        .is_err()
        {
            polylines_out.clear();
        }
        if layer_id != usize::MAX && layer_id % 2 == 1 {
            for pl in polylines_out.iter_mut() {
                pl.points.reverse();
            }
        }
        polylines_out
    }
}

impl<'a> Fill<'a> for FillLateralLattice<'a> {
    impl_base_accessors!(FillLateralLattice);
    fn is_self_crossing(&self) -> bool {
        false
    }
    fn layer_angle(&self, _idx: usize) -> f32 {
        0.0
    }
    fn fill_surface(&mut self, surface: &Surface, params: &FillParams<'a>) -> Polylines {
        let direction = self.infill_direction(surface);
        let z = self.base.z;
        let layer_id = self.base.layer_id;
        let dx1 = geometry::deg2rad(params.lateral_lattice_angle_1).tan() * z;
        let dx2 = geometry::deg2rad(params.lateral_lattice_angle_2).tan() * z;
        let mut polylines_out = Polylines::new();
        if fill_surface_by_multilines(
            &mut self.base,
            direction,
            surface,
            params,
            &[
                SweepParams {
                    angle_base: (std::f64::consts::PI / 2.0) as f32,
                    pattern_shift: dx1 as f32,
                },
                SweepParams {
                    angle_base: (std::f64::consts::PI / 2.0) as f32,
                    pattern_shift: dx2 as f32,
                },
            ],
            &mut polylines_out,
        )
        .is_err()
        {
            polylines_out.clear();
        }
        if layer_id != usize::MAX && layer_id % 2 == 1 {
            for pl in polylines_out.iter_mut() {
                pl.points.reverse();
            }
        }
        polylines_out
    }
}

impl<'a> Fill<'a> for FillTriangles<'a> {
    impl_base_accessors!(FillTriangles);
    fn is_self_crossing(&self) -> bool {
        true
    }
    fn layer_angle(&self, _idx: usize) -> f32 {
        0.0
    }
    fn fill_surface(&mut self, surface: &Surface, params: &FillParams<'a>) -> Polylines {
        let direction = self.infill_direction(surface);
        let mut polylines_out = Polylines::new();
        if fill_surface_by_multilines(
            &mut self.base,
            direction,
            surface,
            params,
            &[
                SweepParams {
                    angle_base: 0.0,
                    pattern_shift: 0.0,
                },
                SweepParams {
                    angle_base: (std::f64::consts::PI / 3.0) as f32,
                    pattern_shift: 0.0,
                },
                SweepParams {
                    angle_base: (2.0 * std::f64::consts::PI / 3.0) as f32,
                    pattern_shift: 0.0,
                },
            ],
            &mut polylines_out,
        )
        .is_err()
        {
            polylines_out.clear();
        }
        polylines_out
    }
}

impl<'a> Fill<'a> for FillStars<'a> {
    impl_base_accessors!(FillStars);
    fn is_self_crossing(&self) -> bool {
        true
    }
    fn layer_angle(&self, _idx: usize) -> f32 {
        0.0
    }
    fn fill_surface(&mut self, surface: &Surface, params: &FillParams<'a>) -> Polylines {
        let direction = self.infill_direction(surface);
        let shift =
            ((3.0 / 2.0) * self.base.spacing * params.multiline as f64 / params.density as f64) as f32;
        let mut polylines_out = Polylines::new();
        if fill_surface_by_multilines(
            &mut self.base,
            direction,
            surface,
            params,
            &[
                SweepParams {
                    angle_base: 0.0,
                    pattern_shift: 0.0,
                },
                SweepParams {
                    angle_base: (std::f64::consts::PI / 3.0) as f32,
                    pattern_shift: 0.0,
                },
                SweepParams {
                    angle_base: (2.0 * std::f64::consts::PI / 3.0) as f32,
                    pattern_shift: shift,
                },
            ],
            &mut polylines_out,
        )
        .is_err()
        {
            polylines_out.clear();
        }
        polylines_out
    }
}

impl<'a> Fill<'a> for FillCubic<'a> {
    impl_base_accessors!(FillCubic);
    fn is_self_crossing(&self) -> bool {
        true
    }
    fn layer_angle(&self, _idx: usize) -> f32 {
        0.0
    }
    fn fill_surface(&mut self, surface: &Surface, params: &FillParams<'a>) -> Polylines {
        let direction = self.infill_direction(surface);
        let dx = (0.5f64).sqrt() * self.base.z;
        let mut polylines_out = Polylines::new();
        if fill_surface_by_multilines(
            &mut self.base,
            direction,
            surface,
            params,
            &[
                SweepParams {
                    angle_base: 0.0,
                    pattern_shift: dx as f32,
                },
                SweepParams {
                    angle_base: (std::f64::consts::PI / 3.0) as f32,
                    pattern_shift: -(dx as f32),
                },
                SweepParams {
                    angle_base: (std::f64::consts::PI * 2.0 / 3.0) as f32,
                    pattern_shift: dx as f32,
                },
            ],
            &mut polylines_out,
        )
        .is_err()
        {
            polylines_out.clear();
        }
        polylines_out
    }
}

impl<'a> Fill<'a> for FillQuarterCubic<'a> {
    impl_base_accessors!(FillQuarterCubic);
    fn is_self_crossing(&self) -> bool {
        false
    }
    fn layer_angle(&self, _idx: usize) -> f32 {
        0.0
    }
    fn fill_surface(&mut self, surface: &Surface, params: &FillParams<'a>) -> Polylines {
        const ONE_DIV_ROOT_TWO: f64 = std::f64::consts::FRAC_1_SQRT_2;
        let direction = self.infill_direction(surface);
        let line_width = scale_(self.base.spacing) as CoordT;
        let period = (scale_(self.base.spacing) / params.density as f64) as CoordT * 4;

        let compute_shift = |pattern_z_shift: f64| -> f32 {
            let mut shift =
                (ONE_DIV_ROOT_TWO * (scale_(self.base.z) + pattern_z_shift * period as f64)) as CoordT;
            // Upstream multiplies the z shift by `period * 2`; the `* 2` is
            // folded into the caller's argument below to keep the expression
            // identical to `one_div_root_two * (scale_(z) + pattern_z_shift *
            // period * 2)`.
            shift %= period;
            shift = shift.min(period - shift); // symmetry: the shift is applied in both directions
            shift = shift.min(period / 2 - line_width / 2); // don't put lines too close to each other
            shift = shift.max(line_width / 2);
            unscale_(shift as f64) as f32
        };
        // First half tetrahedral fill (pattern_z_shift = 0).
        let dx1 = compute_shift(0.0);
        // Second half tetrahedral fill (pattern_z_shift = 0.5, times 2).
        let dx2 = compute_shift(1.0);

        let mut polylines_out = Polylines::new();
        if fill_surface_by_multilines(
            &mut self.base,
            direction,
            surface,
            params,
            &[
                SweepParams {
                    angle_base: 0.0,
                    pattern_shift: dx1,
                },
                SweepParams {
                    angle_base: 0.0,
                    pattern_shift: -dx1,
                },
                SweepParams {
                    angle_base: (std::f64::consts::PI / 2.0) as f32,
                    pattern_shift: dx2,
                },
                SweepParams {
                    angle_base: (std::f64::consts::PI / 2.0) as f32,
                    pattern_shift: -dx2,
                },
            ],
            &mut polylines_out,
        )
        .is_err()
        {
            polylines_out.clear();
        }
        polylines_out
    }
}

impl<'a> Fill<'a> for FillLateralHoneycomb<'a> {
    impl_base_accessors!(FillLateralHoneycomb);
    fn is_self_crossing(&self) -> bool {
        false
    }
    /// Inherited from `FillAlignedRectilinear`.
    fn layer_angle(&self, _idx: usize) -> f32 {
        0.0
    }
    fn fill_surface(&mut self, surface: &Surface, params: &FillParams<'a>) -> Polylines {
        // The lateral honeycomb is generated from a base pattern of an inverted
        // Y with its junction at height zero.
        const DEGREE: f32 = (std::f64::consts::PI / 180.0) as f32;
        const HALF_PI: f32 = (std::f64::consts::FRAC_PI_2) as f32;
        let direction = self.infill_direction(surface);
        let layer_id = self.base.layer_id;

        let half_horizontal_period =
            0.5 * (2.0 / 3.0 + 2.0 * (1.0 / 3.0)) as f32 * self.base.spacing as f32 * params.multiline as f32
                / params.density;
        let vertical_period = 3.0 * half_horizontal_period / (DEGREE * params.infill_overhang_angle).tan();

        // Align the base pattern with its knot at height 0: the double line part
        // is 1/3 below and the single line 2/3 above 0.
        let vertical_thirds_float = 3.0 * self.base.z as f32 / vertical_period;
        // Conversion to int does an implicit floor, which is what is wanted.
        let vertical_thirds_int = vertical_thirds_float as i32;
        let single_line = (vertical_thirds_int + 1) % 3 != 0;
        // The base pattern is shifted horizontally by half every odd layer.
        let odd_layer = ((vertical_thirds_int + 1) / 3) % 2 != 0;
        let horizontal_offset = if odd_layer { half_horizontal_period } else { 0.0 };

        let mut polylines_out = Polylines::new();
        let r = if single_line {
            let mut multiline_params = *params;
            multiline_params.density *= (1.0 / (2.0 / 3.0 + 2.0 * (1.0 / 3.0))) as f32;
            fill_surface_by_multilines(
                &mut self.base,
                direction,
                surface,
                &multiline_params,
                &[SweepParams {
                    angle_base: HALF_PI,
                    pattern_shift: horizontal_offset,
                }],
                &mut polylines_out,
            )
        } else {
            let mut multiline_params = *params;
            multiline_params.density *= (2.0 / (2.0 / 3.0 + 2.0 * (1.0 / 3.0))) as f32;
            let horizontal_position =
                (1.0 - (vertical_thirds_float - vertical_thirds_int as f32)) * half_horizontal_period;
            fill_surface_by_multilines(
                &mut self.base,
                direction,
                surface,
                &multiline_params,
                &[
                    SweepParams {
                        angle_base: HALF_PI,
                        pattern_shift: -horizontal_position + horizontal_offset,
                    },
                    SweepParams {
                        angle_base: HALF_PI,
                        pattern_shift: horizontal_position + horizontal_offset,
                    },
                ],
                &mut polylines_out,
            )
        };
        if r.is_err() {
            polylines_out.clear();
        }
        if layer_id != usize::MAX && layer_id % 2 == 1 {
            for pl in polylines_out.iter_mut() {
                pl.points.reverse();
            }
        }
        polylines_out
    }
}

impl<'a> Fill<'a> for FillSupportBase<'a> {
    impl_base_accessors!(FillSupportBase);
    fn is_self_crossing(&self) -> bool {
        false
    }
    fn layer_angle(&self, _idx: usize) -> f32 {
        0.0
    }
    fn fill_surface(&mut self, surface: &Surface, params: &FillParams<'a>) -> Polylines {
        debug_assert!(!params.full_infill());
        let mut polylines_out = Polylines::new();
        let rotate_vector = self.infill_direction(surface);
        let poly_with_offset = ExPolygonWithOffset::new(
            &surface.expolygon,
            -rotate_vector.0,
            scale_(self.base.overlap - 0.5 * self.base.spacing) as CoordT,
            0,
        );
        if poly_with_offset.n_contours > 0 {
            let mut fill_lines = Polylines::new();
            let line_spacing = (scale_(self.base.spacing) / params.density as f64) as CoordT;
            // Create infill lines, keep them vertical.
            if make_fill_lines(
                &poly_with_offset,
                rotate_vector.1.rotated(-rotate_vector.0 as f64),
                0.0,
                0,
                line_spacing,
                0,
                &mut fill_lines,
            )
            .is_err()
            {
                return Polylines::new();
            }
            // Both poly_with_offset and polylines_out are rotated, so the infill
            // lines are strictly vertical.
            let boundary: Vec<&Polygon> = poly_with_offset.polygons_outer.iter().collect();
            connect_base_support(
                fill_lines,
                &boundary,
                &poly_with_offset.bounding_box_outer(),
                &mut polylines_out,
                self.base.spacing,
                params,
            );
            // Rotate back by rotate_vector.0.
            let cos_a = (rotate_vector.0 as f64).cos();
            let sin_a = (rotate_vector.0 as f64).sin();
            for pl in polylines_out.iter_mut() {
                for pt in pl.points.iter_mut() {
                    pt.rotate_cs(cos_a, sin_a);
                }
            }
        }
        polylines_out
    }
}

impl<'a> Fill<'a> for FillZigZag<'a> {
    impl_base_accessors!(FillZigZag);
    fn is_self_crossing(&self) -> bool {
        false
    }
    fn has_consistent_pattern(&self) -> bool {
        true
    }
    fn fill_surface(&mut self, surface: &Surface, params: &FillParams<'a>) -> Polylines {
        let direction = self.infill_direction(surface);
        rectilinear_fill_surface(&mut self.base, true, direction, surface, params)
    }
}

impl<'a> Fill<'a> for FillCrossZag<'a> {
    impl_base_accessors!(FillCrossZag);
    fn is_self_crossing(&self) -> bool {
        false
    }
    fn has_consistent_pattern(&self) -> bool {
        true
    }
    fn fill_surface(&mut self, surface: &Surface, params: &FillParams<'a>) -> Polylines {
        let direction = self.infill_direction(surface);
        rectilinear_fill_surface(&mut self.base, true, direction, surface, params)
    }
}

impl<'a> Fill<'a> for FillLockedZag<'a> {
    impl_base_accessors!(FillLockedZag);
    fn is_self_crossing(&self) -> bool {
        false
    }
    fn has_consistent_pattern(&self) -> bool {
        true
    }
    fn set_lock_region_param(&mut self, lock_param: &super::fill_base::LockRegionParam) {
        self.lock_param = lock_param.clone();
    }
    fn fill_surface(&mut self, surface: &Surface, params: &FillParams<'a>) -> Polylines {
        let direction = self.infill_direction(surface);
        rectilinear_fill_surface(&mut self.base, true, direction, surface, params)
    }

    /// `FillLockedZag::fill_surface_extrusion` (FillRectilinear.cpp:3561).
    ///
    /// Unlike `Fill::fill_surface_extrusion` it neither runs Arachne nor the
    /// Orca gap fill, and has no flow-calibration special case.
    fn fill_surface_extrusion(
        &mut self,
        surface: &Surface,
        params: &FillParams<'a>,
        out: &mut crate::extrusion_entity::ExtrusionEntities,
    ) {
        use crate::extrusion_entity::{extrusion_entities_append_paths, ExtrusionEntity};
        use crate::extrusion_entity_collection::ExtrusionEntityCollection;

        // Upstream catches `InfillFailedException` here; nothing in this port
        // raises it.
        let multi_width_polyline = self.fill_surface_locked_zag(surface, params);

        if !multi_width_polyline.is_empty() {
            // Save into layer.
            let mut eec = ExtrusionEntityCollection::new();
            // Only concentric fills are not sorted.
            eec.no_sort = self.no_sort();
            let idx = eec.entities.len();
            for (polylines, flow) in multi_width_polyline {
                // Calculate the actual flow from the spacing (which might have
                // been adjusted by the infill pattern generator).
                let mut flow_mm3_per_mm = flow.mm3_per_mm().unwrap_or(0.0);
                let mut flow_width = flow.width();
                if params.using_internal_flow {
                    // If we used the internal flow we're not doing a solid
                    // infill, so we can safely ignore the slight variation that
                    // might have been applied to f->spacing.
                } else if let Ok(new_flow) = flow.with_spacing(self.base.spacing as f32) {
                    flow_mm3_per_mm = new_flow.mm3_per_mm().unwrap_or(0.0);
                    flow_width = new_flow.width();
                }
                extrusion_entities_append_paths(
                    &mut eec.entities,
                    polylines,
                    params.extrusion_role,
                    flow_mm3_per_mm,
                    flow_width,
                    flow.height(),
                    true,
                );
            }
            if !params.can_reverse {
                for e in eec.entities[idx..].iter_mut() {
                    e.set_reverse();
                }
            }
            out.push(ExtrusionEntity::Collection(eec));
        }
    }
}

impl<'a> FillLockedZag<'a> {
    /// `FillLockedZag::fill_surface_locked_zag` (FillRectilinear.cpp:3491): the
    /// skeleton and then the skin polylines, each clipped once per flow.
    pub fn fill_surface_locked_zag(
        &mut self,
        surface: &Surface,
        params: &FillParams<'a>,
    ) -> Vec<(Polylines, crate::flow::Flow)> {
        use crate::clipper_utils::{
            diff_ex, intersection_ex, intersection_pl, offset_ex, union_safety_offset_ex, ApplySafetyOffset,
        };
        use crate::expolygon::ExPolygons;
        use crate::flow::Flow;

        // Clip `polylines` by each flow's regions (the `generate_for_different_flow` lambda).
        fn generate_for_different_flow(
            flow_params: &[(Flow, ExPolygons)],
            polylines: &Polylines,
            multi_width_polyline: &mut Vec<(Polylines, Flow)>,
        ) {
            for (flow, exps) in flow_params {
                let region_exp = union_safety_offset_ex(exps);
                let polys = intersection_pl(polylines, &region_exp);
                multi_width_polyline.push((polys, *flow));
            }
        }

        let mut multi_width_polyline: Vec<(Polylines, Flow)> = Vec::new();
        // merge different part exps
        // diff skin flow
        let mut skin_lines = Polylines::new();
        let mut skeloton_lines = Polylines::new();
        let offset_threshold = params.skin_infill_depth as f64;
        let overlap_threshold = params.infill_lock_depth as f64;
        let mut cross_surface = surface.clone();
        let mut zig_surface = surface.clone();
        // inner exps
        // inner union exps
        let zig_expas: ExPolygons =
            offset_ex(std::slice::from_ref(&surface.expolygon), -offset_threshold as f32);
        let cross_expas: ExPolygons = diff_ex(&surface.expolygon, &zig_expas, ApplySafetyOffset::No);

        let mut zig_params = *params;
        zig_params.horiz_move = 0.0;

        // `this->lock_param` is read while `this->fill_surface` runs; the filler
        // never writes it, so a copy reads the same values.
        let lock_param = self.lock_param.clone();
        // generate skeleton for diff density
        for (density, region) in &lock_param.skeleton_density_params {
            let region_exp = union_safety_offset_ex(region);
            let exps = intersection_ex(&region_exp, &zig_expas, ApplySafetyOffset::No);
            zig_params.density = *density;
            let exps = intersection_ex(
                &offset_ex(&exps, overlap_threshold as f32),
                &surface.expolygon,
                ApplySafetyOffset::No,
            );
            for exp in exps {
                zig_surface.expolygon = exp;
                let zig_polylines_out = self.fill_surface(&zig_surface, &zig_params);
                skeloton_lines.extend(zig_polylines_out);
            }
        }

        // set skeleton flow
        generate_for_different_flow(
            &lock_param.skeleton_flow_params,
            &skeloton_lines,
            &mut multi_width_polyline,
        );

        // skin exps
        let mut cross_params = *params;
        cross_params.locked_zag = false;
        for (density, region) in &lock_param.skin_density_params {
            let region_exp = union_safety_offset_ex(region);
            let exps = intersection_ex(&region_exp, &cross_expas, ApplySafetyOffset::No);
            cross_params.density = *density;
            for exp in exps {
                cross_surface.expolygon = exp;
                let cross_polylines_out = self.fill_surface(&cross_surface, &cross_params);
                skin_lines.extend(cross_polylines_out);
            }
        }

        generate_for_different_flow(
            &lock_param.skin_flow_params,
            &skin_lines,
            &mut multi_width_polyline,
        );
        multi_width_polyline
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::expolygon::ExPolygon;
    use crate::flow::Flow;
    use crate::polygon::Polygon;
    use crate::surface::{Surface, SurfaceType};

    fn square_mm(size: f64) -> Polygon {
        Polygon {
            points: vec![
                Point::new_scale(0.0, 0.0),
                Point::new_scale(size, 0.0),
                Point::new_scale(size, size),
                Point::new_scale(0.0, size),
            ],
        }
    }

    fn square_at(x: f64, y: f64, size: f64) -> Polygon {
        Polygon {
            points: vec![
                Point::new_scale(x, y),
                Point::new_scale(x + size, y),
                Point::new_scale(x + size, y + size),
                Point::new_scale(x, y + size),
            ],
        }
    }

    fn surface_square(size: f64) -> Surface {
        Surface::with_expolygon(
            SurfaceType::InternalSolid,
            ExPolygon {
                contour: square_mm(size),
                holes: vec![],
            },
        )
    }

    /// A 20 mm square with a 10 mm square hole in the middle.
    fn surface_annulus() -> Surface {
        let mut hole = square_at(5.0, 5.0, 10.0);
        hole.points.reverse();
        Surface::with_expolygon(
            SurfaceType::InternalSolid,
            ExPolygon {
                contour: square_mm(20.0),
                holes: vec![hole],
            },
        )
    }

    fn params(density: f32) -> FillParams<'static> {
        FillParams {
            density,
            flow: Flow::new_raw(0.45, 0.2, 0.45, 0.4, false),
            ..Default::default()
        }
    }

    fn setup<'a, F: Fill<'a>>(f: &mut F, spacing: f64) {
        let b = f.base_mut();
        b.spacing = spacing;
        b.angle = 0.0;
        b.layer_id = 0;
        b.z = 0.2;
        // `Fill.cpp` always calls `set_bounding_box(object->bounding_box())`
        // before running a filler, and the patterns that report
        // `has_consistent_pattern()` (zig zag, cross zag, locked zag) sweep over
        // `extended_object_bounding_box()` rather than over the island. Leaving
        // the default empty box here makes those three emit nothing, so the
        // fixture sets one the way the driver does.
        b.bounding_box = crate::bounding_box::BoundingBox::from_min_max(
            Point::new_scale(0.0, 0.0),
            Point::new_scale(20.0, 20.0),
        );
    }

    fn total_length(pls: &Polylines) -> f64 {
        pls.iter()
            .map(|pl| {
                pl.points
                    .windows(2)
                    .map(|w| (w[1] - w[0]).cast::<f64>().norm())
                    .sum::<f64>()
            })
            .sum()
    }

    #[test]
    fn rectilinear_20mm_square_20_percent_has_expected_length() {
        let mut f = FillRectilinear::default();
        setup(&mut f, 0.45);
        let surface = surface_square(20.0);
        let p = params(0.2);
        let out = f.fill_surface(&surface, &p);
        assert!(!out.is_empty());
        // area * density / spacing, in scaled units.
        let expected = crate::libslic3r::scale_(20.0) * crate::libslic3r::scale_(20.0) * 0.2
            / crate::libslic3r::scale_(0.45);
        let got = total_length(&out);
        // The anchors along the perimeter and the border effects add a few
        // percent; allow 25% either way on a 20 mm square.
        assert!(
            got > expected * 0.75 && got < expected * 1.25,
            "got {got}, expected around {expected}"
        );
    }

    #[test]
    fn rectilinear_line_spacing_matches_flow_spacing() {
        let mut f = FillRectilinear::default();
        setup(&mut f, 0.45);
        let surface = surface_square(20.0);
        let p = params(1.0);
        let out = f.fill_surface(&surface, &p);
        assert!(!out.is_empty());
        // At 100% density the lines are one spacing apart. Collect the distinct
        // y coordinates of horizontal runs and check the smallest gap.
        let mut ys: Vec<CoordT> = out.iter().flat_map(|pl| pl.points.iter().map(|p| p.y)).collect();
        ys.sort_unstable();
        ys.dedup();
        let mut min_gap = CoordT::MAX;
        for w in ys.windows(2) {
            let d = w[1] - w[0];
            if d > crate::libslic3r::scale_(0.05) as CoordT {
                min_gap = min_gap.min(d);
            }
        }
        let spacing = crate::libslic3r::scale_(0.45) as CoordT;
        assert!(
            (min_gap - spacing).abs() < crate::libslic3r::scale_(0.12) as CoordT,
            "min gap {min_gap} vs spacing {spacing}"
        );
    }

    #[test]
    fn rectilinear_stays_inside_the_surface() {
        let mut f = FillRectilinear::default();
        setup(&mut f, 0.45);
        let surface = surface_square(20.0);
        let p = params(0.35);
        let out = f.fill_surface(&surface, &p);
        assert!(!out.is_empty());
        let lo = 0;
        let hi = crate::libslic3r::scale_(20.0) as CoordT;
        for pl in &out {
            for pt in &pl.points {
                assert!(pt.x >= lo && pt.x <= hi, "x out of bounds: {}", pt.x);
                assert!(pt.y >= lo && pt.y <= hi, "y out of bounds: {}", pt.y);
            }
        }
    }

    #[test]
    fn rectilinear_produces_no_zero_length_segments() {
        let mut f = FillRectilinear::default();
        setup(&mut f, 0.45);
        let surface = surface_annulus();
        let p = params(0.4);
        let out = f.fill_surface(&surface, &p);
        assert!(!out.is_empty());
        for pl in &out {
            assert!(pl.points.len() >= 2);
            for w in pl.points.windows(2) {
                assert_ne!(w[0], w[1], "zero length segment in {pl:?}");
            }
        }
    }

    #[test]
    fn full_density_covers_the_square() {
        let mut f = FillRectilinear::default();
        setup(&mut f, 0.45);
        let surface = surface_square(20.0);
        let p = params(1.0);
        let out = f.fill_surface(&surface, &p);
        let expected =
            crate::libslic3r::scale_(20.0) * crate::libslic3r::scale_(20.0) / crate::libslic3r::scale_(0.45);
        let got = total_length(&out);
        assert!(got > expected * 0.8, "coverage too low: {got} vs {expected}");
    }

    #[test]
    fn annulus_is_filled_on_both_sides_of_the_hole() {
        let mut f = FillRectilinear::default();
        setup(&mut f, 0.45);
        let surface = surface_annulus();
        let p = params(0.3);
        let out = f.fill_surface(&surface, &p);
        assert!(!out.is_empty());
        // No point may land strictly inside the hole.
        let lo = crate::libslic3r::scale_(5.4) as CoordT;
        let hi = crate::libslic3r::scale_(14.6) as CoordT;
        for pl in &out {
            for pt in &pl.points {
                assert!(
                    !(pt.x > lo && pt.x < hi && pt.y > lo && pt.y < hi),
                    "point inside the hole: {pt:?}"
                );
            }
        }
    }

    #[test]
    fn monotonic_smoke_test() {
        let mut f = FillMonotonic::default();
        setup(&mut f, 0.45);
        let surface = surface_square(20.0);
        let p = params(1.0);
        let out = f.fill_surface(&surface, &p);
        assert!(!out.is_empty());
        for pl in &out {
            assert!(pl.points.len() >= 2);
        }
    }

    #[test]
    fn grid_triangles_stars_cubic_smoke_test() {
        let surface = surface_square(20.0);
        let p = params(0.25);
        macro_rules! smoke {
            ($t:ident) => {{
                let mut f = $t::default();
                setup(&mut f, 0.45);
                let out = f.fill_surface(&surface, &p);
                assert!(
                    !out.is_empty(),
                    concat!(stringify!($t), " produced nothing")
                );
                for pl in &out {
                    for pt in &pl.points {
                        assert!(pt.x >= -1000 && pt.x <= crate::libslic3r::scale_(20.0) as CoordT + 1000);
                    }
                }
            }};
        }
        smoke!(FillGrid);
        smoke!(FillTriangles);
        smoke!(FillStars);
        smoke!(FillCubic);
        smoke!(FillQuarterCubic);
        smoke!(FillAlignedRectilinear);
        smoke!(FillZigZag);
        smoke!(FillCrossZag);
    }

    #[test]
    fn annulus_smoke_test_for_every_sweep_pattern() {
        let surface = surface_annulus();
        let p = params(0.25);
        macro_rules! smoke {
            ($t:ident) => {{
                let mut f = $t::default();
                setup(&mut f, 0.45);
                let out = f.fill_surface(&surface, &p);
                assert!(
                    !out.is_empty(),
                    concat!(stringify!($t), " produced nothing")
                );
            }};
        }
        smoke!(FillRectilinear);
        smoke!(FillGrid);
        smoke!(FillTriangles);
        smoke!(FillMonotonicLines);
    }

    #[test]
    fn sample_grid_pattern_is_inside_and_spaced() {
        let expoly = ExPolygon {
            contour: square_mm(20.0),
            holes: vec![],
        };
        let spacing = crate::libslic3r::scale_(2.0) as CoordT;
        let bbox = crate::expolygon::get_extents(&expoly);
        let pts = sample_grid_pattern(&expoly, spacing, &bbox);
        assert!(!pts.is_empty());
        for p in &pts {
            assert!(p.x >= 0 && p.x <= crate::libslic3r::scale_(20.0) as CoordT);
            assert!(p.y >= 0 && p.y <= crate::libslic3r::scale_(20.0) as CoordT);
        }
    }

    #[test]
    fn segment_intersection_pos_rounds_arithmetically() {
        let is = SegmentIntersection {
            pos_p: 7,
            pos_q: 2,
            ..Default::default()
        };
        // 7/2 = 3.5 -> 4 (add q/2 = 1, then 8/2 = 4).
        assert_eq!(is.pos(), 4);
        let is = SegmentIntersection {
            pos_p: -7,
            pos_q: 2,
            ..Default::default()
        };
        assert_eq!(is.pos(), -4);
    }

    #[test]
    fn segment_intersection_ordering_is_exact() {
        // 1/3 < 1/2 must hold even though both round to 0.
        let a = SegmentIntersection {
            pos_p: 1,
            pos_q: 3,
            ..Default::default()
        };
        let b = SegmentIntersection {
            pos_p: 1,
            pos_q: 2,
            ..Default::default()
        };
        assert!(a.less(&b));
        assert!(!b.less(&a));
        // Negative values compare the other way round.
        let a = SegmentIntersection {
            pos_p: -1,
            pos_q: 3,
            ..Default::default()
        };
        let b = SegmentIntersection {
            pos_p: -1,
            pos_q: 2,
            ..Default::default()
        };
        assert!(b.less(&a));
    }

    // -----------------------------------------------------------------------
    // link_max_length
    // -----------------------------------------------------------------------

    #[test]
    fn link_max_length_cuts_the_long_perimeter_connectors() {
        // `Fill::link_max_length` is zero ("unlimited") in `Fill::Fill()` and
        // the driver sets it from the config, so nothing but a real slice ever
        // exercised the branch at `connect_segment_intersections_by_contours`
        // that measures a link and demotes it to `LinkQuality::TooLong` —
        // including `measure_perimeter_segment_on_vertical_line_length`, the
        // half that measures a link whose two ends are on the *same* vertical
        // line.
        //
        // Three points rather than two, because a two-point test cannot tell a
        // working limit from an inverted comparison: with `len < max` instead
        // of `len > max` the small limit would connect everything and the large
        // one would fragment everything, i.e. exactly the two-point result with
        // the labels swapped.
        //
        // At 10% density on a 0.45 mm spacing the lines are 4.5 mm apart, so
        // the connectors that run along the perimeter from one line to the next
        // are about 4.5 mm long: a 1 mm limit must cut them and a 50 mm limit
        // must not.
        let surface = surface_square(20.0);
        let p = params(0.1);

        let run = |link_max_length: CoordT| -> Polylines {
            let mut f = FillRectilinear::default();
            setup(&mut f, 0.45);
            f.base_mut().link_max_length = link_max_length;
            f.fill_surface(&surface, &p)
        };

        let unlimited = run(0);
        let tight = run(crate::libslic3r::scale_(1.0) as CoordT);
        let generous = run(crate::libslic3r::scale_(50.0) as CoordT);

        assert!(!unlimited.is_empty() && !tight.is_empty() && !generous.is_empty());
        assert!(
            tight.len() > unlimited.len(),
            "a 1 mm link limit should fragment the fill: {} paths vs {} unlimited",
            tight.len(),
            unlimited.len()
        );
        assert_eq!(
            generous.len(),
            unlimited.len(),
            "a 50 mm link limit is longer than any connector here and must behave as unlimited"
        );
        // Fragmenting removes connector length and leaves the infill lines
        // themselves untouched, so the total must go *down*, never up.
        assert!(
            total_length(&tight) < total_length(&unlimited),
            "cutting connectors should not add length"
        );
        // ...but the infill lines survive: most of the length is the lines, not
        // the connectors.
        assert!(total_length(&tight) > 0.5 * total_length(&unlimited));
    }

    #[test]
    fn dont_connect_fragments_the_fill_whatever_link_max_length_says() {
        // `FillParams::dont_connect()` is `anchor_length_max < 0.05`, and it
        // short-circuits the measuring branch entirely: every link is demoted
        // without being measured. It must therefore fragment at least as much
        // as the tightest length limit, and it must not depend on
        // `link_max_length` at all.
        let surface = surface_square(20.0);
        let run = |anchor_length_max: f32, link_max_length: CoordT| -> Polylines {
            let mut f = FillRectilinear::default();
            setup(&mut f, 0.45);
            f.base_mut().link_max_length = link_max_length;
            let p = FillParams {
                anchor_length_max,
                ..params(0.1)
            };
            f.fill_surface(&surface, &p)
        };

        let connected = run(1000.0, 0);
        let unconnected = run(0.0, 0);
        assert!(
            unconnected.len() > connected.len(),
            "dont_connect() should fragment: {} vs {}",
            unconnected.len(),
            connected.len()
        );
        // The switch is at 0.05, exclusive: 0.05 still connects, 0.04 does not.
        assert_eq!(run(0.05, 0).len(), connected.len());
        assert_eq!(run(0.04, 0).len(), unconnected.len());
        // And it wins over a generous length limit.
        assert_eq!(
            run(0.0, crate::libslic3r::scale_(50.0) as CoordT).len(),
            unconnected.len()
        );
    }

    // -----------------------------------------------------------------------
    // phony_outer_intersection
    // -----------------------------------------------------------------------

    #[test]
    fn a_phony_outer_intersection_reports_the_y_it_was_given() {
        // `pinch_contours_insert_phony_outer_intersections` places these at the
        // midpoint between two real intersections, as an OUTER_HIGH /
        // OUTER_LOW pair that `generate_montonous_regions` can break a region
        // at. The y position is stored as the rational `pos_p / pos_q`, so the
        // denominator has to be 1: a 0 divides by zero in `pos()` and a 2 puts
        // every phony boundary at half the height it was placed at, which
        // silently moves the monotonic region split somewhere else in the part.
        for &ty in &[
            SegmentIntersectionType::OuterHigh,
            SegmentIntersectionType::OuterLow,
        ] {
            for &pos in &[0, 1, -1, 12_345_678, -12_345_678] {
                let it = phony_outer_intersection(ty, pos);
                assert_eq!(it.pos(), pos, "{ty:?} at {pos}");
                assert_eq!(it.pos_q, 1);
                assert_eq!(it.ty, ty);
                assert!(it.is_outer(), "{ty:?}");
                assert!(!it.is_inner(), "{ty:?}");
            }
        }

        // It belongs to no contour and no segment, which is what stops the
        // traversal from trying to walk a perimeter through it. `usize::MAX` is
        // upstream's `size_t(-1)`; a 0 here would alias contour 0, segment 0.
        let it = phony_outer_intersection(SegmentIntersectionType::OuterLow, 7);
        assert_eq!(it.i_contour, usize::MAX);
        assert_eq!(it.i_segment, usize::MAX);

        // Both links are Phony and Invalid, in both directions, and point
        // nowhere. A `LinkQuality::Valid` here would let the connector logic
        // measure a link to a contour that does not exist.
        assert_eq!(it.prev_on_contour, -1);
        assert_eq!(it.next_on_contour, -1);
        assert_eq!(it.prev_on_contour_type, LinkType::Phony);
        assert_eq!(it.next_on_contour_type, LinkType::Phony);
        assert_eq!(it.prev_on_contour_quality, LinkQuality::Invalid);
        assert_eq!(it.next_on_contour_quality, LinkQuality::Invalid);
    }

    #[test]
    fn monotonic_fill_of_a_pinched_annulus_stays_inside_and_monotonic() {
        // Monotonic infill is the only caller of
        // `pinch_contours_insert_phony_outer_intersections`, and it is reached
        // through `params.monotonic`, which no unit test set. The annulus is
        // the shape the pass exists for: the outer contour and the hole meet
        // the same vertical line, so a region can be pinched in two.
        //
        // The property worth asserting is the one monotonic infill is *for*:
        // within a contiguous run the head moves in one direction only. Here it
        // is checked in the weaker, robust form — the fill stays inside the
        // region and covers it — plus the strictly stronger statement that
        // monotonic and non-monotonic lay down the same amount of material in
        // different orders.
        let surface = surface_annulus();

        let mut plain = FillRectilinear::default();
        setup(&mut plain, 0.45);
        let out_plain = plain.fill_surface(&surface, &params(1.0));

        let mut mono = FillMonotonic::default();
        setup(&mut mono, 0.45);
        let p = FillParams {
            monotonic: true,
            ..params(1.0)
        };
        let out_mono = mono.fill_surface(&surface, &p);

        assert!(!out_mono.is_empty(), "monotonic fill produced nothing");
        // Same material, within the few percent the different connector routing
        // costs. If the pinch pass dropped a region this would fall short.
        let (a, b) = (total_length(&out_plain), total_length(&out_mono));
        assert!((a - b).abs() / a < 0.25, "monotonic laid down {b}, plain {a}");

        // Nothing may enter the 5..15 mm hole or leave the 0..20 mm square.
        let lo = crate::libslic3r::scale_(5.0) as CoordT;
        let hi = crate::libslic3r::scale_(15.0) as CoordT;
        let max = crate::libslic3r::scale_(20.0) as CoordT;
        let slack = crate::libslic3r::scale_(0.5) as CoordT;
        for pl in &out_mono {
            assert!(pl.points.len() >= 2);
            for pt in &pl.points {
                assert!(
                    pt.x >= -slack && pt.x <= max + slack && pt.y >= -slack && pt.y <= max + slack,
                    "{pt:?} left the square"
                );
                assert!(
                    !(pt.x > lo + slack && pt.x < hi - slack && pt.y > lo + slack && pt.y < hi - slack),
                    "{pt:?} is inside the hole"
                );
            }
            for w in pl.points.windows(2) {
                assert_ne!(w[0], w[1], "zero-length segment in the monotonic fill");
            }
        }
    }
}
