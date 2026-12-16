//! Port of libslic3r/ExPolygon.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! An `ExPolygon` is one CCW outer contour plus a set of CW hole contours.
//!
//! Not ported:
//! - the `boost::polygon` trait specialisations at the bottom of the header
//!   (`polygon_traits`, `polygon_with_holes_traits`, `polygon_set_traits`): they
//!   only exist so that Boost.Polygon can consume `ExPolygon`, which nothing in
//!   the headless FDM pipeline does.

use crate::bounding_box::BoundingBox;
use crate::libslic3r::{scaled_epsilon, CoordT};
use crate::line::{Line, Linef, Lines, Linesf};
use crate::multipoint::{douglas_peucker, MultiPoint};
use crate::point::{unscale_vec2, Point, Points, Vec2d};
use crate::polygon::{self, Polygon, Polygons};
use crate::polyline::{Polyline, Polylines, ThickPolyline, ThickPolylines};

/// `Vec2d::cast<coord_t>()`.
///
/// Upstream quirk, preserved: `Eigen::cast<int64_t>` truncates toward zero, it
/// does not round. `ExPolygon::medial_axis` builds the extension rays this way,
/// so the ray endpoints match upstream's to the unit.
#[inline]
fn vec2d_to_point(v: Vec2d) -> Point {
    Point::new(v.x as CoordT, v.y as CoordT)
}

/// `ThickPolyline::length()`, i.e. `MultiPoint::length()` over its points.
#[inline]
fn thick_polyline_length(pl: &ThickPolyline) -> f64 {
    pl.points
        .windows(2)
        .map(|w| (w[1] - w[0]).to_vec2d().norm())
        .sum()
}

/// `Slic3r::ExPolygon`.
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash)]
pub struct ExPolygon {
    /// CCW outer contour.
    pub contour: Polygon,
    /// CW hole contours.
    pub holes: Polygons,
}

/// `Slic3r::ExPolygons`.
pub type ExPolygons = Vec<ExPolygon>;

impl ExPolygon {
    #[inline]
    pub fn new() -> Self {
        Self::default()
    }

    /// `explicit ExPolygon(const Polygon &contour)`.
    #[inline]
    pub fn from_contour(contour: Polygon) -> Self {
        ExPolygon {
            contour,
            holes: Polygons::new(),
        }
    }

    /// `explicit ExPolygon(const Points &contour)`.
    #[inline]
    pub fn from_points(contour: Points) -> Self {
        ExPolygon::from_contour(Polygon::from_points(contour))
    }

    /// `explicit ExPolygon(const Polygon &contour, const Polygon &hole)`.
    #[inline]
    pub fn from_contour_and_hole(contour: Polygon, hole: Polygon) -> Self {
        ExPolygon {
            contour,
            holes: vec![hole],
        }
    }

    #[inline]
    pub fn clear(&mut self) {
        self.contour.points.clear();
        self.holes.clear();
    }

    pub fn scale(&mut self, factor: f64) {
        self.contour.scale(factor);
        for hole in &mut self.holes {
            hole.scale(factor);
        }
    }

    pub fn scale_xy(&mut self, factor_x: f64, factor_y: f64) {
        self.contour.scale_xy(factor_x, factor_y);
        for hole in &mut self.holes {
            hole.scale_xy(factor_x, factor_y);
        }
    }

    /// `translate(double x, double y)`: `Point(coord_t(x), coord_t(y))` truncates.
    #[inline]
    pub fn translate_xy(&mut self, x: f64, y: f64) {
        self.translate(Point::new(x as CoordT, y as CoordT));
    }

    pub fn translate(&mut self, v: Point) {
        self.contour.translate(v);
        for hole in &mut self.holes {
            hole.translate(v);
        }
    }

    pub fn rotate(&mut self, angle: f64) {
        self.contour.rotate(angle);
        for hole in &mut self.holes {
            hole.rotate(angle);
        }
    }

    pub fn rotate_about(&mut self, angle: f64, center: Point) {
        self.contour.rotate_about(angle, center);
        for hole in &mut self.holes {
            hole.rotate_about(angle, center);
        }
    }

    /// `ExPolygon::area()`.
    ///
    /// Upstream quirk, preserved verbatim: the body reads
    /// `a -= - hole.area(); // holes have negative area`, a double negation that
    /// works out to `a += hole.area()`. Since holes are stored clockwise their
    /// area is negative, so the hole areas are in fact subtracted, which is the
    /// intended result. Pinned by `expolygon_area_subtracts_holes`.
    pub fn area(&self) -> f64 {
        let mut a = self.contour.area();
        for hole in &self.holes {
            a -= -hole.area();
        }
        a
    }

    #[inline]
    pub fn empty(&self) -> bool {
        self.contour.points.is_empty()
    }

    /// `ExPolygon::is_valid()`: contour CCW with at least 3 points, holes CW with
    /// at least 3 points.
    pub fn is_valid(&self) -> bool {
        if !self.contour.is_valid() || !self.contour.is_counter_clockwise() {
            return false;
        }
        for hole in &self.holes {
            if !hole.is_valid() || hole.is_counter_clockwise() {
                return false;
            }
        }
        true
    }

    pub fn douglas_peucker(&mut self, tolerance: f64) {
        self.contour.douglas_peucker(tolerance);
        for poly in &mut self.holes {
            poly.douglas_peucker(tolerance);
        }
    }

    /// `ExPolygon::contains(const Line&)`: contains the line COMPLETELY.
    #[inline]
    pub fn contains_line(&self, line: &Line) -> bool {
        self.contains_polyline(&Polyline::from_two_points(line.a, line.b))
    }

    /// `ExPolygon::contains(const Polyline&)`: contains the polyline COMPLETELY.
    ///
    /// Upstream quirk, preserved: `bbox2.inflated(1)` returns a new bounding box
    /// and its result is discarded, so the intended one-unit inflation never
    /// happens. Pinned by `expolygon_contains_polyline_ignores_inflate`.
    pub fn contains_polyline(&self, polyline: &Polyline) -> bool {
        let bbox1 = get_extents(self);
        let bbox2 = crate::polyline::get_extents(polyline);
        let _ = bbox2.inflated(1.0);
        if !bbox1.overlap(&bbox2) {
            return false;
        }
        crate::clipper_utils::diff_pl(polyline, self).is_empty()
    }

    /// `ExPolygon::contains(const Polylines&)`.
    pub fn contains_polylines(&self, polylines: &Polylines) -> bool {
        crate::clipper_utils::diff_pl(polylines, self).is_empty()
    }

    /// `ExPolygon::contains(const Point&, bool border_result = true)`.
    pub fn contains(&self, point: Point, border_result: bool) -> bool {
        if !polygon::contains(&self.contour, point, border_result) {
            // Outside the outer contour, not on the contour boundary.
            return false;
        }
        for hole in &self.holes {
            if polygon::contains(hole, point, !border_result) {
                // Inside a hole, not on the hole boundary.
                return false;
            }
        }
        true
    }

    /// Approximate on-boundary test.
    pub fn on_boundary(&self, point: Point, eps: f64) -> bool {
        if self.contour.on_boundary(point, eps) {
            return true;
        }
        self.holes.iter().any(|hole| hole.on_boundary(point, eps))
    }

    /// Projection of a point onto the expolygon.
    pub fn point_projection(&self, point: Point) -> Point {
        if self.holes.is_empty() {
            self.contour.point_projection(point)
        } else {
            let mut dist_min2 = f64::MAX;
            let mut closest_pt_min = Point::default();
            for i in 0..self.num_contours() {
                let closest_pt = self.contour_or_hole(i).point_projection(point);
                let d2 = (closest_pt - point).to_vec2d().squared_norm();
                if d2 < dist_min2 {
                    dist_min2 = d2;
                    closest_pt_min = closest_pt;
                }
            }
            closest_pt_min
        }
    }

    /// `symmetric_y(y_axis)`: mirror about the vertical line `x == y_axis`
    /// (the upstream parameter is misnamed, as in `MultiPoint`).
    pub fn symmetric_y(&mut self, y_axis: CoordT) {
        self.contour.symmetric_y(y_axis);
        for hole in &mut self.holes {
            hole.symmetric_y(y_axis);
        }
    }

    /// Does this expolygon overlap another expolygon?
    ///
    /// Either the ExPolygons intersect, or one is fully inside the other and not
    /// inside a hole of the other expolygon. The test may not be commutative if
    /// the two expolygons touch by a boundary only: expolygons touching at a
    /// vertical boundary are considered overlapping, while expolygons touching at
    /// a horizontal boundary are NOT.
    pub fn overlaps(&self, other: &ExPolygon) -> bool {
        if self.empty() || other.empty() {
            return false;
        }
        let pl_out = crate::clipper_utils::intersection_pl(&to_polylines(other), self);
        !pl_out.is_empty()
            // If *this is completely inside other, then pl_out is empty, but the
            // expolygons overlap. Test for that situation.
            || other.contains(self.contour.points[0], true)
    }

    /// `ExPolygon::simplify_p(tolerance, Polygons*)`.
    pub fn simplify_p_into(&self, tolerance: f64, polygons: &mut Polygons) {
        let pp = self.simplify_p(tolerance);
        polygons.extend(pp);
    }

    /// `ExPolygon::simplify_p(tolerance)`: Douglas-Peucker on each closed contour,
    /// then `simplify_polygons` (a Clipper "strictly simple" union).
    pub fn simplify_p(&self, tolerance: f64) -> Polygons {
        let mut pp = Polygons::with_capacity(self.holes.len() + 1);
        // contour
        {
            let mut points = self.contour.points.clone();
            points.push(points[0]);
            let mut simplified = douglas_peucker(&points, tolerance);
            simplified.pop();
            pp.push(Polygon::from_points(simplified));
        }
        // holes
        for hole in &self.holes {
            let mut points = hole.points.clone();
            points.push(points[0]);
            let mut simplified = douglas_peucker(&points, tolerance);
            simplified.pop();
            pp.push(Polygon::from_points(simplified));
        }
        crate::clipper_utils::simplify_polygons(&pp)
    }

    /// `ExPolygon::simplify(tolerance)`.
    pub fn simplify(&self, tolerance: f64) -> ExPolygons {
        crate::clipper_utils::union_ex(&self.simplify_p(tolerance))
    }

    /// `ExPolygon::simplify(tolerance, ExPolygons*)`.
    pub fn simplify_into(&self, tolerance: f64, expolygons: &mut ExPolygons) {
        expolygons.extend(self.simplify(tolerance));
    }

    /// `ExPolygon::medial_axis(double min_width, double max_width, ThickPolylines*)`.
    ///
    /// Runs `Geometry::MedialAxis` over this expolygon, then extends the free
    /// endpoints of the raw skeleton out to the boundary, drops the pieces that
    /// stay too short even after the extension, and stitches whatever is left
    /// back together so that loops can be detected.
    ///
    /// This is the overload `PerimeterGenerator` needs: the widths are what the
    /// thin-wall and gap-fill extrusions are sized from.
    pub fn medial_axis_thick(&self, min_width: f64, max_width: f64) -> ThickPolylines {
        let mut out = ThickPolylines::new();
        self.medial_axis_thick_append(min_width, max_width, &mut out);
        out
    }

    /// `ExPolygon::medial_axis(min_width, max_width, ThickPolylines *polylines)`,
    /// appending to an existing collection exactly like the upstream out-param.
    pub fn medial_axis_thick_append(&self, min_width: f64, max_width: f64, polylines: &mut ThickPolylines) {
        // Init the helper object; compute the Voronoi diagram and extract medial
        // axis polylines.
        let mut pp = ThickPolylines::new();
        crate::geometry::medial_axis::MedialAxis::new(min_width, max_width, self).build_thick(&mut pp);

        // Find the maximum width returned; we're going to use this for
        // validating and filtering the output segments.
        //
        // Upstream quirk, preserved: this is `fmaxf`, a *float* max over
        // `double` widths, so the running maximum is rounded to f32 precision at
        // every step. It only feeds the `length() < max_w * 2` cut-off below, so
        // the f32 rounding can flip that comparison for a polyline sitting
        // exactly on the threshold. Reproduced with the explicit `as f32`.
        let mut max_w: f32 = 0.;
        for it in &pp {
            let m = it.width.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            max_w = max_w.max(m as f32);
        }
        let max_w = max_w as f64;

        // Loop through all returned polylines in order to extend their endpoints
        // to the expolygon boundaries.
        let mut removed = false;
        let mut i = 0usize;
        while i < pp.len() {
            {
                let polyline = &mut pp[i];

                // Extend the initial and final segments of each polyline if
                // they're actual endpoints.
                //
                // We assign new endpoints to temporary variables because in the
                // case of a single-line polyline, after we extend the start point
                // it will be caught by the intersection() call, so we keep the
                // inner point until we perform the second intersection() as well.
                let mut new_front = polyline.points[0];
                let mut new_back = *polyline.points.last().unwrap();
                if polyline.endpoints.0 && !self.on_boundary(new_front, scaled_epsilon()) {
                    let p1 = polyline.points[0].to_vec2d();
                    let mut p2 = polyline.points[1].to_vec2d();
                    // Prevent the line from touching on the other side, otherwise
                    // intersection() might return that solution.
                    if polyline.points.len() == 2 {
                        p2 = (p1 + p2) * 0.5;
                    }
                    // Extend the start of the segment.
                    let p1 = p1 - (p2 - p1).normalized() * max_width;
                    if let Some(p) = self
                        .contour
                        .intersection(&Line::new(vec2d_to_point(p1), vec2d_to_point(p2)))
                    {
                        new_front = p;
                    }
                }
                if polyline.endpoints.1 && !self.on_boundary(new_back, scaled_epsilon()) {
                    let n = polyline.points.len();
                    let mut p1 = polyline.points[n - 2].to_vec2d();
                    let p2 = polyline.points[n - 1].to_vec2d();
                    if polyline.points.len() == 2 {
                        p1 = (p1 + p2) * 0.5;
                    }
                    // Extend the end of the segment.
                    let p2 = p2 + (p2 - p1).normalized() * max_width;
                    if let Some(p) = self
                        .contour
                        .intersection(&Line::new(vec2d_to_point(p1), vec2d_to_point(p2)))
                    {
                        new_back = p;
                    }
                }
                polyline.points[0] = new_front;
                let n = polyline.points.len();
                polyline.points[n - 1] = new_back;
            }

            // Remove too short polylines. (We can't do this check before the
            // endpoint extension and clipping, because we don't know how far the
            // endpoints will be extended -- it depends on the polygon thickness,
            // which is variable; the extension will be <= max_width/2 on each
            // side.)
            if (pp[i].endpoints.0 || pp[i].endpoints.1) && thick_polyline_length(&pp[i]) < max_w * 2. {
                pp.remove(i);
                removed = true;
                continue;
            }
            i += 1;
        }

        // If we removed any short polylines we now try to connect consecutive
        // polylines in order to allow loop detection. Note that this algorithm is
        // greedier than MedialAxis::process_edge_neighbors() as it will connect
        // random pairs of polylines even when more than two start from the same
        // point. This has no drawbacks since we optimize later using
        // nearest-neighbor, which would do the same, but should we use a more
        // sophisticated optimization algorithm we should not connect polylines
        // when more than two meet.
        if removed {
            let mut i = 0usize;
            while i < pp.len() {
                if pp[i].endpoints.0 && pp[i].endpoints.1 {
                    // Optimization.
                    i += 1;
                    continue;
                }

                // Find another polyline starting here.
                let mut j = i + 1;
                while j < pp.len() {
                    let first_i = pp[i].points[0];
                    let last_i = *pp[i].points.last().unwrap();
                    let first_j = pp[j].points[0];
                    let last_j = *pp[j].points.last().unwrap();
                    if last_i == last_j {
                        pp[j].reverse();
                    } else if first_i == last_j {
                        pp[i].reverse();
                        pp[j].reverse();
                    } else if first_i == first_j {
                        pp[i].reverse();
                    } else if last_i != first_j {
                        j += 1;
                        continue;
                    }

                    let other = pp.remove(j);
                    let polyline = &mut pp[i];
                    polyline.points.extend_from_slice(&other.points[1..]);
                    polyline.width.extend_from_slice(&other.width);
                    polyline.endpoints.1 = other.endpoints.1;
                    debug_assert_eq!(polyline.width.len(), polyline.points.len() * 2 - 2);

                    // Restart the search from i + 1.
                    //
                    // Upstream quirk, preserved: this is written `j = i;` just
                    // before the for loop's `++j`, so the inner scan restarts at
                    // i + 1 after every successful merge rather than continuing
                    // where it left off. It re-examines already-rejected
                    // candidates, which is what lets a chain grow in both
                    // directions.
                    j = i + 1;
                }
                i += 1;
            }
        }

        polylines.extend(pp);
    }

    /// `ExPolygon::medial_axis(double min_width, double max_width, Polylines*)`.
    pub fn medial_axis(&self, min_width: f64, max_width: f64) -> Polylines {
        let tp = self.medial_axis_thick(min_width, max_width);
        let mut polylines = Polylines::with_capacity(tp.len());
        for pl in tp {
            polylines.push(Polyline::from_points(pl.points));
        }
        polylines
    }

    /// `ExPolygon::lines()`.
    pub fn lines(&self) -> Lines {
        let mut lines = self.contour.lines();
        for h in &self.holes {
            lines.extend(h.lines());
        }
        lines
    }

    /// Number of contours (outer contour plus holes).
    #[inline]
    pub fn num_contours(&self) -> usize {
        self.holes.len() + 1
    }

    #[inline]
    pub fn contour_or_hole(&self, idx: usize) -> &Polygon {
        if idx == 0 {
            &self.contour
        } else {
            &self.holes[idx - 1]
        }
    }

    #[inline]
    pub fn contour_or_hole_mut(&mut self, idx: usize) -> &mut Polygon {
        if idx == 0 {
            &mut self.contour
        } else {
            &mut self.holes[idx - 1]
        }
    }
}

impl From<Polygon> for ExPolygon {
    #[inline]
    fn from(contour: Polygon) -> Self {
        ExPolygon::from_contour(contour)
    }
}

impl From<Points> for ExPolygon {
    #[inline]
    fn from(contour: Points) -> Self {
        ExPolygon::from_points(contour)
    }
}

// ---------------------------------------------------------------------------
// Free functions from the header
// ---------------------------------------------------------------------------

/// `count_points(const ExPolygon&)`.
pub fn count_points(expoly: &ExPolygon) -> usize {
    let mut n = expoly.contour.points.len();
    for hole in &expoly.holes {
        n += hole.points.len();
    }
    n
}

/// `count_points(const ExPolygons&)`.
pub fn count_points_expolygons(expolys: &[ExPolygon]) -> usize {
    expolys.iter().map(count_points).sum()
}

/// `number_polygons(const ExPolygons&)`: number of polygons stored inside the
/// vector of expolygons.
pub fn number_polygons(expolys: &[ExPolygon]) -> usize {
    expolys.iter().map(|ex| ex.holes.len() + 1).sum()
}

/// `to_lines(const ExPolygon&)`.
pub fn to_lines(src: &ExPolygon) -> Lines {
    let mut lines = Lines::with_capacity(count_points(src));
    for i in 0..=src.holes.len() {
        let pts = &src.contour_or_hole(i).points;
        for w in pts.windows(2) {
            lines.push(Line::new(w[0], w[1]));
        }
        lines.push(Line::new(pts[pts.len() - 1], pts[0]));
    }
    lines
}

/// `to_lines(const ExPolygons&)`.
pub fn to_lines_expolygons(src: &[ExPolygon]) -> Lines {
    let mut lines = Lines::with_capacity(count_points_expolygons(src));
    for expoly in src {
        for i in 0..=expoly.holes.len() {
            let pts = &expoly.contour_or_hole(i).points;
            for w in pts.windows(2) {
                lines.push(Line::new(w[0], w[1]));
            }
            lines.push(Line::new(pts[pts.len() - 1], pts[0]));
        }
    }
    lines
}

/// `to_linesf(const ExPolygons&, uint32_t count_lines = 0)`: line `i` goes from
/// point index `i` (see `to_points`) to the next point, the successor of the last
/// point of a contour being its first point.
pub fn to_linesf(src: &[ExPolygon]) -> Linesf {
    let count_lines = count_points_expolygons(src);
    let mut lines = Linesf::with_capacity(count_lines);
    let mut prev_pd = Vec2d::new(0.0, 0.0);
    for expoly in src {
        for i in 0..=expoly.holes.len() {
            let pts = &expoly.contour_or_hole(i).points;
            debug_assert!(pts.len() >= 3);
            if pts.len() < 2 {
                continue;
            }
            let mut is_first = true;
            for p in pts {
                let pd = p.to_vec2d();
                if is_first {
                    is_first = false;
                } else {
                    lines.push(Linef::new(prev_pd, pd));
                }
                prev_pd = pd;
            }
            lines.push(Linef::new(prev_pd, pts[0].to_vec2d()));
        }
    }
    debug_assert_eq!(lines.len(), count_lines);
    lines
}

/// `to_unscaled_linesf(const ExPolygons&)`.
pub fn to_unscaled_linesf(src: &[ExPolygon]) -> Linesf {
    let mut lines = Linesf::with_capacity(count_points_expolygons(src));
    for expoly in src {
        for i in 0..=expoly.holes.len() {
            let points = &expoly.contour_or_hole(i).points;
            let mut unscaled_a = unscale_vec2(points[0].as_vec2crd());
            for p in &points[1..] {
                let unscaled_b = unscale_vec2(p.as_vec2crd());
                lines.push(Linef::new(unscaled_a, unscaled_b));
                unscaled_a = unscaled_b;
            }
            lines.push(Linef::new(unscaled_a, unscale_vec2(points[0].as_vec2crd())));
        }
    }
    lines
}

/// `to_points(const ExPolygon&)`.
pub fn to_points(expoly: &ExPolygon) -> Points {
    let mut out = Points::with_capacity(count_points(expoly));
    out.extend_from_slice(&expoly.contour.points);
    for hole in &expoly.holes {
        out.extend_from_slice(&hole.points);
    }
    out
}

/// `to_points(const ExPolygons&)`.
pub fn to_points_expolygons(src: &[ExPolygon]) -> Points {
    let mut points = Points::with_capacity(count_points_expolygons(src));
    for expolygon in src {
        points.extend_from_slice(&expolygon.contour.points);
        for hole in &expolygon.holes {
            points.extend_from_slice(&hole.points);
        }
    }
    points
}

/// `to_polylines(const ExPolygon&)`: every contour becomes a closed polyline
/// (first point repeated at the end).
pub fn to_polylines(src: &ExPolygon) -> Polylines {
    let mut polylines = Polylines::with_capacity(src.holes.len() + 1);
    for i in 0..=src.holes.len() {
        let mut pts = src.contour_or_hole(i).points.clone();
        pts.push(pts[0]);
        polylines.push(Polyline::from_points(pts));
    }
    polylines
}

/// `to_polylines(const ExPolygons&)`.
pub fn to_polylines_expolygons(src: &[ExPolygon]) -> Polylines {
    let mut polylines = Polylines::with_capacity(number_polygons(src));
    for expoly in src {
        for i in 0..=expoly.holes.len() {
            let mut pts = expoly.contour_or_hole(i).points.clone();
            pts.push(pts[0]);
            polylines.push(Polyline::from_points(pts));
        }
    }
    polylines
}

/// `to_polygons(const ExPolygon&)`.
pub fn to_polygons(src: &ExPolygon) -> Polygons {
    let mut polygons = Polygons::with_capacity(src.holes.len() + 1);
    polygons.push(src.contour.clone());
    polygons.extend_from_slice(&src.holes);
    polygons
}

/// `to_polygons(const ExPolygons&)`.
pub fn to_polygons_expolygons(src: &[ExPolygon]) -> Polygons {
    let mut polygons = Polygons::with_capacity(number_polygons(src));
    for ex in src {
        polygons.push(ex.contour.clone());
        polygons.extend_from_slice(&ex.holes);
    }
    polygons
}

/// `to_polygons(ExPolygon &&)`.
pub fn into_polygons(src: ExPolygon) -> Polygons {
    let mut polygons = Polygons::with_capacity(src.holes.len() + 1);
    polygons.push(src.contour);
    polygons.extend(src.holes);
    polygons
}

/// `to_polygons(ExPolygons &&)`.
pub fn into_polygons_expolygons(src: ExPolygons) -> Polygons {
    let mut polygons = Polygons::with_capacity(number_polygons(&src));
    for expoly in src {
        polygons.push(expoly.contour);
        polygons.extend(expoly.holes);
    }
    polygons
}

/// `to_polygon_ptrs(const ExPolygon&)`, as borrows instead of raw pointers.
pub fn to_polygon_refs(src: &ExPolygon) -> Vec<&Polygon> {
    let mut polygons = Vec::with_capacity(src.holes.len() + 1);
    polygons.push(&src.contour);
    polygons.extend(src.holes.iter());
    polygons
}

/// `to_polygon_ptrs(const ExPolygons&)`, as borrows instead of raw pointers.
pub fn to_polygon_refs_expolygons(src: &[ExPolygon]) -> Vec<&Polygon> {
    let mut polygons = Vec::with_capacity(number_polygons(src));
    for expoly in src {
        polygons.push(&expoly.contour);
        polygons.extend(expoly.holes.iter());
    }
    polygons
}

/// `to_expolygons(const Polygons&)`: each polygon becomes a hole-less expolygon.
pub fn to_expolygons(polys: &[Polygon]) -> ExPolygons {
    polys.iter().map(|p| ExPolygon::from_contour(p.clone())).collect()
}

/// `to_expolygons(Polygons &&)`.
pub fn into_expolygons(polys: Polygons) -> ExPolygons {
    polys.into_iter().map(ExPolygon::from_contour).collect()
}

/// `translate(ExPolygons&, const Point&)`.
pub fn translate_expolygons(expolys: &mut [ExPolygon], p: Point) {
    for expoly in expolys {
        expoly.translate(p);
    }
}

/// `polygons_append(Polygons&, const ExPolygon&)`.
pub fn polygons_append_expolygon(dst: &mut Polygons, src: &ExPolygon) {
    dst.reserve(src.holes.len() + 1);
    dst.push(src.contour.clone());
    dst.extend_from_slice(&src.holes);
}

/// `polygons_append(Polygons&, const ExPolygons&)`.
pub fn polygons_append_expolygons(dst: &mut Polygons, src: &[ExPolygon]) {
    dst.reserve(number_polygons(src));
    for ex in src {
        dst.push(ex.contour.clone());
        dst.extend_from_slice(&ex.holes);
    }
}

/// `expolygons_append(ExPolygons&, const ExPolygons&)`.
pub fn expolygons_append(dst: &mut ExPolygons, src: &[ExPolygon]) {
    dst.extend_from_slice(src);
}

/// `expolygons_append(ExPolygons&, ExPolygons&&)`.
pub fn expolygons_append_owned(dst: &mut ExPolygons, src: ExPolygons) {
    if dst.is_empty() {
        *dst = src;
    } else {
        dst.extend(src);
    }
}

/// `expolygons_rotate(ExPolygons&, double)`.
pub fn expolygons_rotate(expolys: &mut [ExPolygon], angle: f64) {
    for expoly in expolys {
        expoly.rotate(angle);
    }
}

/// `expolygons_contain(ExPolygons&, const Point&, bool border_result = true)`.
pub fn expolygons_contain(expolys: &[ExPolygon], pt: Point, border_result: bool) -> bool {
    expolys.iter().any(|expoly| expoly.contains(pt, border_result))
}

/// `expolygons_simplify(const ExPolygons&, double)`.
pub fn expolygons_simplify(expolys: &[ExPolygon], tolerance: f64) -> ExPolygons {
    let mut out = ExPolygons::with_capacity(expolys.len());
    for exp in expolys {
        exp.simplify_into(tolerance, &mut out);
    }
    out
}

/// `expolygons_match(l, r)`: do the expolygons match? If they match they must
/// have the same topology, however their contours may be rotated.
pub fn expolygons_match(l: &ExPolygon, r: &ExPolygon) -> bool {
    if l.holes.len() != r.holes.len() || !polygon::polygons_match(&l.contour, &r.contour) {
        return false;
    }
    for hole_idx in 0..l.holes.len() {
        if !polygon::polygons_match(&l.holes[hole_idx], &r.holes[hole_idx]) {
            return false;
        }
    }
    true
}

/// `overlaps(const ExPolygons&, const ExPolygons&)`.
pub fn overlaps(expolys1: &[ExPolygon], expolys2: &[ExPolygon]) -> bool {
    for expoly1 in expolys1 {
        for expoly2 in expolys2 {
            if expoly1.overlaps(expoly2) {
                return true;
            }
        }
    }
    false
}

/// `overlaps(const ExPolygons&, const ExPolygon&)`.
pub fn overlaps_expolygon(expolys: &[ExPolygon], expoly: &ExPolygon) -> bool {
    expolys.iter().any(|el| el.overlaps(expoly))
}

/// `projection_onto(const ExPolygons&, const Point&)`.
pub fn projection_onto(polygons: &[ExPolygon], from: Point) -> Point {
    let mut projected_pt = Point::default();
    let mut min_dist = f64::MAX;
    for poly in polygons {
        for i in 0..poly.num_contours() {
            let p = from.projection_onto(poly.contour_or_hole(i));
            let dist = (from - p).to_vec2d().squared_norm();
            if dist < min_dist {
                projected_pt = p;
                min_dist = dist;
            }
        }
    }
    projected_pt
}

/// `get_extents(const ExPolygon&)`: the extents of the outer contour.
pub fn get_extents(expolygon: &ExPolygon) -> BoundingBox {
    polygon::get_extents(&expolygon.contour)
}

/// `get_extents(const ExPolygons&)`.
pub fn get_extents_expolygons(expolygons: &[ExPolygon]) -> BoundingBox {
    let mut bbox = BoundingBox::new();
    for expolygon in expolygons {
        if !expolygon.contour.points.is_empty() {
            bbox.merge_bbox(&get_extents(expolygon));
        }
    }
    bbox
}

/// `get_extents_rotated(const ExPolygon&, double)`.
pub fn get_extents_rotated(expolygon: &ExPolygon, angle: f64) -> BoundingBox {
    polygon::get_extents_rotated_polygon(&expolygon.contour, angle)
}

/// `get_extents_rotated(const ExPolygons&, double)`.
pub fn get_extents_rotated_expolygons(expolygons: &[ExPolygon], angle: f64) -> BoundingBox {
    let mut bbox = BoundingBox::new();
    if !expolygons.is_empty() {
        bbox = polygon::get_extents_rotated_polygon(&expolygons[0].contour, angle);
        for expolygon in &expolygons[1..] {
            bbox.merge_bbox(&polygon::get_extents_rotated_polygon(&expolygon.contour, angle));
        }
    }
    bbox
}

/// `get_extents_vector(const ExPolygons&)`.
pub fn get_extents_vector(polygons: &[ExPolygon]) -> Vec<BoundingBox> {
    polygons.iter().map(get_extents).collect()
}

/// `has_duplicate_points(const ExPolygon&)`: the points of every contour are
/// collected, sorted and checked for duplicates globally.
pub fn has_duplicate_points(expoly: &ExPolygon) -> bool {
    crate::point::has_duplicate_points(&to_points(expoly))
}

/// `has_duplicate_points(const ExPolygons&)`.
///
/// Upstream inserts each expolygon's contour at `allpts.begin()` and its holes at
/// the end, so the collected order interleaves oddly; the points are sorted right
/// afterwards, so the outcome is the same as collecting them in order.
pub fn has_duplicate_points_expolygons(expolys: &[ExPolygon]) -> bool {
    crate::point::has_duplicate_points(&to_points_expolygons(expolys))
}

/// `remove_same_neighbor(ExPolygons&)`: returns true when something was erased.
pub fn remove_same_neighbor(expolygons: &mut ExPolygons) -> bool {
    if expolygons.is_empty() {
        return false;
    }
    let mut remove_from_holes = false;
    let mut remove_from_contour = false;
    for expoly in expolygons.iter_mut() {
        remove_from_contour |= polygon::remove_same_neighbor(&mut expoly.contour);
        remove_from_holes |= polygon::remove_same_neighbor_polygons(&mut expoly.holes);
    }
    // Removing of expolygons without contour.
    if remove_from_contour {
        expolygons.retain(|p| p.contour.points.len() > 2);
    }
    remove_from_holes || remove_from_contour
}

/// `remove_sticks(ExPolygon&)`.
///
/// Upstream short-circuits with `||`, so the holes are only processed when the
/// contour had no stick to remove. Preserved.
pub fn remove_sticks(poly: &mut ExPolygon) -> bool {
    polygon::remove_sticks(&mut poly.contour) || polygon::remove_sticks_polygons(&mut poly.holes)
}

/// `keep_largest_contour_only(ExPolygons&)`.
pub fn keep_largest_contour_only(polygons: &mut ExPolygons) {
    if polygons.len() > 1 {
        let mut max_area = 0.0;
        let mut max_area_idx: Option<usize> = None;
        for (i, p) in polygons.iter().enumerate() {
            let a = p.contour.area();
            if a > max_area {
                max_area = a;
                max_area_idx = Some(i);
            }
        }
        let idx = max_area_idx.expect("keep_largest_contour_only: no positive area contour");
        let p = polygons.swap_remove(idx);
        polygons.clear();
        polygons.push(p);
    }
}

/// `area(const ExPolygon&)`.
#[inline]
pub fn area(poly: &ExPolygon) -> f64 {
    poly.area()
}

/// `area(const ExPolygons&)`.
#[inline]
pub fn area_expolygons(polys: &[ExPolygon]) -> f64 {
    polys.iter().map(|p| p.area()).sum()
}

/// `remove_small_and_small_holes(ExPolygons&, double)`: removes all expolygons
/// smaller than `min_area` and also removes all holes smaller than `min_area`.
pub fn remove_small_and_small_holes(expolygons: &mut ExPolygons, min_area: f64) -> bool {
    let mut modified = false;
    let mut free_idx = 0usize;
    for expoly_idx in 0..expolygons.len() {
        if expolygons[expoly_idx].area().abs() >= min_area {
            // Expolygon is big enough, so also check all its holes.
            modified |= polygon::remove_small(&mut expolygons[expoly_idx].holes, min_area);
            if free_idx < expoly_idx {
                expolygons.swap(expoly_idx, free_idx);
            }
            free_idx += 1;
        } else {
            modified = true;
        }
    }
    if free_idx < expolygons.len() {
        expolygons.truncate(free_idx);
    }
    modified
}

#[cfg(test)]
mod tests {
    use super::*;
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

    /// A 10x10 square with a centred 4x4 CW hole.
    fn square_with_hole() -> ExPolygon {
        let mut hole = square_at(3.0, 3.0, 4.0);
        hole.make_clockwise();
        ExPolygon::from_contour_and_hole(square(10.0), hole)
    }

    #[test]
    fn expolygon_area_subtracts_holes() {
        let ex = square_with_hole();
        // (100 - 16) mm^2, in scaled units.
        let s = scaled(1.0) as f64;
        let expected = (100.0 - 16.0) * s * s;
        assert!(
            (ex.area() - expected).abs() < 1.0,
            "{} vs {}",
            ex.area(),
            expected
        );
    }

    #[test]
    fn expolygon_is_valid_requires_ccw_contour_and_cw_holes() {
        let ex = square_with_hole();
        assert!(ex.is_valid());
        let mut bad = ex.clone();
        bad.holes[0].make_counter_clockwise();
        assert!(!bad.is_valid());
        let mut bad2 = ex.clone();
        bad2.contour.make_clockwise();
        assert!(!bad2.is_valid());
    }

    #[test]
    fn expolygon_contains_point_and_hole() {
        let ex = square_with_hole();
        assert!(ex.contains(Point::new_scale(1.0, 1.0), true));
        // Inside the hole.
        assert!(!ex.contains(Point::new_scale(5.0, 5.0), true));
        // Outside.
        assert!(!ex.contains(Point::new_scale(20.0, 20.0), true));
        // On the outer boundary: border_result decides.
        assert!(ex.contains(Point::new_scale(0.0, 5.0), true));
        assert!(!ex.contains(Point::new_scale(0.0, 5.0), false));
    }

    #[test]
    fn expolygons_contain_scans_all() {
        let a = ExPolygon::from_contour(square(10.0));
        let b = ExPolygon::from_contour(square_at(20.0, 0.0, 10.0));
        let v = vec![a, b];
        assert!(expolygons_contain(&v, Point::new_scale(25.0, 5.0), true));
        assert!(!expolygons_contain(&v, Point::new_scale(15.0, 5.0), true));
    }

    #[test]
    fn expolygon_num_contours_and_conversions() {
        let ex = square_with_hole();
        assert_eq!(ex.num_contours(), 2);
        assert_eq!(count_points(&ex), 8);
        assert_eq!(to_polygons(&ex).len(), 2);
        // to_polylines closes each contour by repeating the first point.
        let pls = to_polylines(&ex);
        assert_eq!(pls.len(), 2);
        assert_eq!(pls[0].points.len(), 5);
        assert_eq!(pls[0].points[0], *pls[0].points.last().unwrap());
        assert_eq!(to_lines(&ex).len(), 8);
        assert_eq!(to_linesf(std::slice::from_ref(&ex)).len(), 8);
    }

    #[test]
    fn expolygon_contains_polyline_ignores_inflate() {
        // The upstream `bbox2.inflated(1)` result is discarded; the bounding box
        // test therefore uses the un-inflated extents.
        let ex = ExPolygon::from_contour(square(10.0));
        let inside = Polyline::from_points(vec![Point::new_scale(1.0, 1.0), Point::new_scale(9.0, 9.0)]);
        assert!(ex.contains_polyline(&inside));
        let crossing = Polyline::from_points(vec![Point::new_scale(5.0, 5.0), Point::new_scale(15.0, 5.0)]);
        assert!(!ex.contains_polyline(&crossing));
        // Fully outside: rejected by the bounding box test.
        let outside = Polyline::from_points(vec![Point::new_scale(20.0, 20.0), Point::new_scale(30.0, 30.0)]);
        assert!(!ex.contains_polyline(&outside));
    }

    #[test]
    fn expolygon_overlaps() {
        let a = ExPolygon::from_contour(square(10.0));
        let b = ExPolygon::from_contour(square_at(5.0, 5.0, 10.0));
        let c = ExPolygon::from_contour(square_at(50.0, 50.0, 10.0));
        assert!(a.overlaps(&b));
        assert!(!a.overlaps(&c));
        // Fully contained.
        let inner = ExPolygon::from_contour(square_at(2.0, 2.0, 2.0));
        assert!(inner.overlaps(&a));
    }

    #[test]
    fn expolygons_match_ignores_contour_rotation() {
        let a = square_with_hole();
        let mut b = a.clone();
        b.contour.points.rotate_left(2);
        assert!(expolygons_match(&a, &b));
        let c = ExPolygon::from_contour(square(10.0));
        assert!(!expolygons_match(&a, &c));
    }

    #[test]
    fn remove_small_and_small_holes_drops_tiny() {
        let big = ExPolygon::from_contour(square(10.0));
        let small = ExPolygon::from_contour(square_at(50.0, 50.0, 0.1));
        let mut v = vec![big.clone(), small];
        let s = scaled(1.0) as f64;
        assert!(remove_small_and_small_holes(&mut v, s * s));
        assert_eq!(v.len(), 1);
        assert_eq!(v[0].contour, big.contour);
    }

    #[test]
    fn keep_largest_contour_only_keeps_biggest() {
        let small = ExPolygon::from_contour(square(1.0));
        let big = ExPolygon::from_contour(square_at(10.0, 10.0, 20.0));
        let mut v = vec![small, big.clone()];
        keep_largest_contour_only(&mut v);
        assert_eq!(v.len(), 1);
        assert_eq!(v[0].contour, big.contour);
    }

    #[test]
    fn point_projection_uses_nearest_contour() {
        let ex = square_with_hole();
        // A point at the centre of the hole projects onto the hole boundary,
        // 2 mm away, not onto the outer contour 5 mm away.
        let p = ex.point_projection(Point::new_scale(5.0, 5.0));
        let d = (p - Point::new_scale(5.0, 5.0)).to_vec2d().norm();
        assert!((d - scaled(2.0) as f64).abs() < 10.0, "distance {d}");
    }
}
