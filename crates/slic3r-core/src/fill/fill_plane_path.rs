//! Port of libslic3r/Fill/FillPlanePath.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! The original Perl code used path generators from the `Math::PlanePath`
//! library. Three of them survive: Archimedean chords, the Hilbert curve and the
//! octagram spiral.
//!
//! # Virtual dispatch -> enum
//!
//! Upstream has an abstract `FillPlanePath` whose `generate()` is templated on
//! the output sink and dispatched twice: once on the concrete filler and once on
//! whether the sink clips (`output.clips()`). Here [`PlanePathKind`] replaces the
//! filler hierarchy and [`InfillPolylineOutput`] is a single type carrying an
//! optional clip box, which collapses the second dispatch. The point sequence is
//! unchanged.

use crate::bounding_box::BoundingBox;
use crate::clipper_utils::intersection_pl;
use crate::expolygon::{self, ExPolygon};
use crate::libslic3r::{scale_, scaled_epsilon, CoordF, CoordT};
use crate::multipoint::MultiPoint;
use crate::point::{Point, Points, Vec2d};
use crate::polyline::{Polyline, Polylines};
use crate::shortest_path::chain_polylines;

use super::fill_base::{connect_infill_expolygon, Fill, FillBase, FillParams};

/// `Slic3r::InfillPolylineOutput` and `Slic3r::InfillPolylineClipper` merged.
///
/// With `clip_bbox == None` this is the plain collector; with `Some(bbox)` it is
/// the clipper, which drops a point whenever the previous, current and next
/// points are all outside the box on the same side.
struct InfillPolylineOutput {
    out: Points,
    /// Scaling coefficient of the generated points before they are tested
    /// against the clip box.
    scale_out: CoordF,
    clip_bbox: Option<BoundingBox>,
    /// Classification of the two last points processed.
    sides_prev: i32,
    sides_this: i32,
}

/// `InfillPolylineClipper::Side`.
const SIDE_LEFT: i32 = 1;
const SIDE_RIGHT: i32 = 2;
const SIDE_TOP: i32 = 4;
const SIDE_BOTTOM: i32 = 8;

impl InfillPolylineOutput {
    fn new(scale_out: CoordF) -> Self {
        InfillPolylineOutput {
            out: Points::new(),
            scale_out,
            clip_bbox: None,
            sides_prev: 0,
            sides_this: 0,
        }
    }

    fn new_clipper(bbox: BoundingBox, scale_out: CoordF) -> Self {
        InfillPolylineOutput {
            out: Points::new(),
            scale_out,
            clip_bbox: Some(bbox),
            sides_prev: 0,
            sides_this: 0,
        }
    }

    #[inline]
    fn clips(&self) -> bool {
        self.clip_bbox.is_some()
    }

    fn reserve(&mut self, n: usize) {
        self.out.reserve(n);
    }

    /// `InfillPolylineOutput::scaled`.
    #[inline]
    fn scaled(&self, fpt: Vec2d) -> Point {
        Point::new(
            (fpt.x * self.scale_out + 0.5).floor() as CoordT,
            (fpt.y * self.scale_out + 0.5).floor() as CoordT,
        )
    }

    fn sides(&self, p: Point) -> i32 {
        let bbox = self.clip_bbox.as_ref().unwrap();
        (p.x < bbox.min.x) as i32 * SIDE_LEFT
            + (p.x > bbox.max.x) as i32 * SIDE_RIGHT
            + (p.y < bbox.min.y) as i32 * SIDE_BOTTOM
            + (p.y > bbox.max.y) as i32 * SIDE_TOP
    }

    fn add_point(&mut self, fpt: Vec2d) {
        let pt = self.scaled(fpt);
        if !self.clips() {
            self.out.push(pt);
            return;
        }
        if self.out.len() < 2 {
            // Collect the two first points and their status.
            let s = self.sides(pt);
            if self.out.is_empty() {
                self.sides_prev = s;
            } else {
                self.sides_this = s;
            }
            self.out.push(pt);
        } else {
            // Classify the last inserted point, possibly remove it.
            let sides_next = self.sides(pt);
            if
            // This point is inside. Take it.
            self.sides_this == 0
                // Either this point is outside and previous or next is inside,
                // or the edge possibly cuts a corner of the bounding box.
                || (self.sides_prev & self.sides_this & sides_next) == 0
            {
                // Keep the last point.
                self.sides_prev = self.sides_this;
            } else {
                // All three points (this, prev, next) are outside on the same
                // side. Ignore the last point.
                self.out.pop();
            }
            // And save the current point.
            self.out.push(pt);
            self.sides_this = sides_next;
        }
    }
}

/// Which `Math::PlanePath` generator a [`FillPlanePath`] runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PlanePathKind {
    /// `Slic3r::FillArchimedeanChords`.
    #[default]
    ArchimedeanChords,
    /// `Slic3r::FillHilbertCurve`.
    HilbertCurve,
    /// `Slic3r::FillOctagramSpiral`.
    OctagramSpiral,
}

impl PlanePathKind {
    /// `FillPlanePath::centered()`.
    #[inline]
    fn centered(self) -> bool {
        match self {
            PlanePathKind::ArchimedeanChords | PlanePathKind::OctagramSpiral => true,
            PlanePathKind::HilbertCurve => false,
        }
    }
}

/// Follow an Archimedean spiral, in polar coordinates: `r = a + b*theta`.
///
/// FIXME (upstream, Vojtech): if used as a solid infill, there is a gap left at
/// the centre.
fn generate_archimedean_chords(
    _min_x: CoordT,
    _min_y: CoordT,
    max_x: CoordT,
    max_y: CoordT,
    resolution: CoordF,
    output: &mut InfillPolylineOutput,
) {
    // Radius to achieve.
    let rmax = ((max_x as CoordF) * (max_x as CoordF) + (max_y as CoordF) * (max_y as CoordF)).sqrt()
        * 2.0f64.sqrt()
        + 1.5;
    // Now unwind the spiral.
    let a = 1.0;
    let b = 1.0 / (2.0 * std::f64::consts::PI);
    let mut theta = 0.0f64;
    let mut r = 1.0f64;
    output.add_point(Vec2d::new(0.0, 0.0));
    output.add_point(Vec2d::new(1.0, 0.0));
    while r < rmax {
        // Discretization angle to achieve a discretization error lower than the
        // resolution.
        theta += 2.0 * (1.0 - resolution / r).acos();
        r = a + b * theta;
        output.add_point(Vec2d::new(r * theta.cos(), r * theta.sin()));
    }
}

/// Adapted from `Math::PlanePath::HilbertCurve`.
///
/// ```text
/// state=0    3--2   plain
///               |
///            0--1
///
/// state=4    1--2  transpose
///            |  |
///            0  3
///
/// state=12   3  0  rot180 + transpose
///            |  |
///            2--1
/// ```
fn hilbert_n_to_xy(n: usize) -> Point {
    const NEXT_STATE: [usize; 16] = [4, 0, 0, 12, 0, 4, 4, 8, 12, 8, 8, 4, 8, 12, 12, 0];
    const DIGIT_TO_X: [CoordT; 16] = [0, 1, 1, 0, 0, 0, 1, 1, 1, 0, 0, 1, 1, 1, 0, 0];
    const DIGIT_TO_Y: [CoordT; 16] = [0, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 0, 1, 0, 0, 1];

    // Number of 2 bit digits.
    let mut ndigits = 0usize;
    {
        let mut nc = n;
        while nc > 0 {
            nc >>= 2;
            ndigits += 1;
        }
    }
    let mut state = if ndigits & 1 != 0 { 4usize } else { 0usize };
    let mut x: CoordT = 0;
    let mut y: CoordT = 0;
    for i in (0..ndigits as i32).rev() {
        let digit = (n >> (i * 2)) & 3;
        state += digit;
        x |= DIGIT_TO_X[state] << i;
        y |= DIGIT_TO_Y[state] << i;
        state = NEXT_STATE[state];
    }
    Point::new(x, y)
}

fn generate_hilbert_curve(
    min_x: CoordT,
    min_y: CoordT,
    max_x: CoordT,
    max_y: CoordT,
    output: &mut InfillPolylineOutput,
) {
    // Minimum power-of-two square to fit the domain.
    let mut sz: u64 = 2;
    {
        let sz0 = std::cmp::max(max_x + 1 - min_x, max_y + 1 - min_y).max(0) as u64;
        while sz < sz0 {
            sz <<= 1;
        }
    }

    let sz2 = (sz * sz) as usize;
    output.reserve(sz2);
    for i in 0..sz2 {
        let p = hilbert_n_to_xy(i);
        output.add_point(Vec2d::new((p.x + min_x) as CoordF, (p.y + min_y) as CoordF));
    }
}

fn generate_octagram_spiral(
    _min_x: CoordT,
    _min_y: CoordT,
    max_x: CoordT,
    max_y: CoordT,
    output: &mut InfillPolylineOutput,
) {
    // Radius to achieve.
    let rmax = ((max_x as CoordF) * (max_x as CoordF) + (max_y as CoordF) * (max_y as CoordF)).sqrt()
        * 2.0f64.sqrt()
        + 1.5;
    // Now unwind the spiral.
    let mut r = 0.0f64;
    let r_inc = 2.0f64.sqrt();
    output.add_point(Vec2d::new(0.0, 0.0));
    while r < rmax {
        r += r_inc;
        let rx = r / 2.0f64.sqrt();
        let r2 = r + rx;
        output.add_point(Vec2d::new(r, 0.0));
        output.add_point(Vec2d::new(r2, rx));
        output.add_point(Vec2d::new(rx, rx));
        output.add_point(Vec2d::new(rx, r2));
        output.add_point(Vec2d::new(0.0, r));
        output.add_point(Vec2d::new(-rx, r2));
        output.add_point(Vec2d::new(-rx, rx));
        output.add_point(Vec2d::new(-r2, rx));
        output.add_point(Vec2d::new(-r, 0.0));
        output.add_point(Vec2d::new(-r2, -rx));
        output.add_point(Vec2d::new(-rx, -rx));
        output.add_point(Vec2d::new(-rx, -r2));
        output.add_point(Vec2d::new(0.0, -r));
        output.add_point(Vec2d::new(rx, -r2));
        output.add_point(Vec2d::new(rx, -rx));
        output.add_point(Vec2d::new(r2 + r_inc, -rx));
    }
}

/// `Slic3r::FillPlanePath`, parameterised by [`PlanePathKind`].
#[derive(Debug, Clone, Default)]
pub struct FillPlanePath<'a> {
    pub base: FillBase<'a>,
    pub kind: PlanePathKind,
}

impl<'a> FillPlanePath<'a> {
    pub fn new(kind: PlanePathKind) -> Self {
        FillPlanePath {
            base: FillBase::default(),
            kind,
        }
    }

    fn generate(
        &self,
        min_x: CoordT,
        min_y: CoordT,
        max_x: CoordT,
        max_y: CoordT,
        resolution: CoordF,
        output: &mut InfillPolylineOutput,
    ) {
        match self.kind {
            PlanePathKind::ArchimedeanChords => {
                generate_archimedean_chords(min_x, min_y, max_x, max_y, resolution, output)
            }
            PlanePathKind::HilbertCurve => generate_hilbert_curve(min_x, min_y, max_x, max_y, output),
            PlanePathKind::OctagramSpiral => generate_octagram_spiral(min_x, min_y, max_x, max_y, output),
        }
    }
}

impl<'a> Fill<'a> for FillPlanePath<'a> {
    fn base(&self) -> &FillBase<'a> {
        &self.base
    }
    fn base_mut(&mut self) -> &mut FillBase<'a> {
        &mut self.base
    }
    fn is_self_crossing(&self) -> bool {
        false
    }
    /// `FillPlanePath::_layer_angle`: the plane-path patterns never alternate.
    fn layer_angle(&self, _idx: usize) -> f32 {
        0.0
    }

    fn fill_surface_single(
        &mut self,
        params: &FillParams<'a>,
        _thickness_layers: u16,
        direction: (f32, Point),
        mut expolygon: ExPolygon,
        polylines_out: &mut Polylines,
    ) {
        let spacing = self.base.spacing;
        expolygon.rotate(-direction.0 as f64);

        // FIXME (upstream, Vojtech): we are not sure whether the user expects
        // the fill patterns on visible surfaces to be aligned across all the
        // islands of a single layer.
        let align = params.density < 0.995;

        let mut snug_bounding_box = expolygon::get_extents(&expolygon).inflated(scaled_epsilon());

        // Rotated bounding box of the area to fill in with the pattern.
        let mut bounding_box = if align {
            // Sparse infill needs to be aligned across layers. Align infill
            // across layers using the object's bounding box.
            self.base.bounding_box.rotated(-direction.0 as f64)
        } else {
            // Solid infill does not need to be aligned across layers; generate
            // the infill pattern around the clipping expolygon only.
            snug_bounding_box
        };

        let shift = if self.kind.centered() {
            bounding_box.center()
        } else {
            bounding_box.min
        };
        expolygon.translate(Point::new(-shift.x, -shift.y));
        bounding_box.translate(Point::new(-shift.x, -shift.y));

        let mut polyline = Polyline::new();
        {
            let distance_between_lines = scale_(spacing) / params.density as f64;
            let min_x = (bounding_box.min.x as CoordF / distance_between_lines).ceil() as CoordT;
            let min_y = (bounding_box.min.y as CoordF / distance_between_lines).ceil() as CoordT;
            let max_x = (bounding_box.max.x as CoordF / distance_between_lines).ceil() as CoordT;
            let max_y = (bounding_box.max.y as CoordF / distance_between_lines).ceil() as CoordT;
            let resolution = scale_(params.resolution) / distance_between_lines;
            if align {
                // Filling in a bounding box over the whole object; clip the
                // generated polyline against the snug bounding box.
                snug_bounding_box.translate(Point::new(-shift.x, -shift.y));
                let mut output = InfillPolylineOutput::new_clipper(snug_bounding_box, distance_between_lines);
                self.generate(min_x, min_y, max_x, max_y, resolution, &mut output);
                polyline.points = output.out;
            } else {
                // Filling in a snug bounding box, no need to clip.
                let mut output = InfillPolylineOutput::new(distance_between_lines);
                self.generate(min_x, min_y, max_x, max_y, resolution, &mut output);
                polyline.points = output.out;
            }
        }

        if polyline.points.len() >= 2 {
            let polylines = intersection_pl(&polyline, &expolygon);
            if !polylines.is_empty() {
                let mut chained = Polylines::new();
                if params.dont_connect() || params.density > 0.5 {
                    // ORCA: special flag for the flow rate calibration.
                    let is_flow_calib = params.extrusion_role
                        == crate::extrusion_role::ExtrusionRole::TopSolidInfill
                        && self
                            .base
                            .print_object_config
                            .map(|c| c.calib_flowrate_topinfill_special_order())
                            .unwrap_or(false)
                        && self.kind == PlanePathKind::ArchimedeanChords;
                    if is_flow_calib {
                        // We want the spiral part to be printed inside-out. Find
                        // the centre spiral line first, by looking for the
                        // longest one.
                        let mut polylines = polylines;
                        let mut best = 0usize;
                        let mut best_len = f64::NEG_INFINITY;
                        for (i, pl) in polylines.iter().enumerate() {
                            let l = pl.length();
                            // `std::max_element` keeps the *first* maximum.
                            if l > best_len {
                                best_len = l;
                                best = i;
                            }
                        }
                        let mut center_spiral = polylines.remove(best);
                        // Ensure the spiral is printed from inside to out.
                        if center_spiral.points[0].squared_norm()
                            > center_spiral.points.last().unwrap().squared_norm()
                        {
                            center_spiral.reverse();
                        }
                        chained = chain_polylines(polylines, None);
                        chained.push(center_spiral);
                    } else {
                        chained = chain_polylines(polylines, None);
                    }
                } else {
                    connect_infill_expolygon(polylines, &expolygon, &mut chained, spacing, params);
                }
                // Paths must be repositioned and rotated back.
                for pl in chained.iter_mut() {
                    pl.translate(shift);
                    pl.rotate(direction.0 as f64);
                }
                polylines_out.extend(chained);
            }
        }
    }
}

macro_rules! plane_path_alias {
    ($(#[$meta:meta])* $name:ident, $kind:expr) => {
        $(#[$meta])*
        #[derive(Debug, Clone)]
        pub struct $name<'a>(pub FillPlanePath<'a>);

        impl Default for $name<'_> {
            fn default() -> Self {
                Self(FillPlanePath::new($kind))
            }
        }

        impl<'a> Fill<'a> for $name<'a> {
            fn base(&self) -> &FillBase<'a> {
                self.0.base()
            }
            fn base_mut(&mut self) -> &mut FillBase<'a> {
                self.0.base_mut()
            }
            fn is_self_crossing(&self) -> bool {
                false
            }
            fn layer_angle(&self, _idx: usize) -> f32 {
                0.0
            }
            fn fill_surface_single(
                &mut self,
                params: &FillParams<'a>,
                thickness_layers: u16,
                direction: (f32, Point),
                expolygon: ExPolygon,
                polylines_out: &mut Polylines,
            ) {
                self.0.fill_surface_single(
                    params,
                    thickness_layers,
                    direction,
                    expolygon,
                    polylines_out,
                )
            }
        }
    };
}

plane_path_alias!(
    /// `Slic3r::FillArchimedeanChords`.
    FillArchimedeanChords,
    PlanePathKind::ArchimedeanChords
);
plane_path_alias!(
    /// `Slic3r::FillHilbertCurve`.
    FillHilbertCurve,
    PlanePathKind::HilbertCurve
);
plane_path_alias!(
    /// `Slic3r::FillOctagramSpiral`.
    FillOctagramSpiral,
    PlanePathKind::OctagramSpiral
);
