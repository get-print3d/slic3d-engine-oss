//! Port of libslic3r/Polyline.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! `Polyline`, `ThickPolyline`, `Polyline3` and the free helpers.
//!
//! **BBS arc fitting.** Upstream `Polyline` carries a
//! `std::vector<PathFittingData> fitting_result`, filled by
//! `simplify_by_fitting_arc` in `PrintObject::simplify_extrusion_path` and read
//! by `GCode::_extrude` to emit `G2`/`G3`. About half of `Polyline.cpp` keeps that
//! side table consistent while the points are edited in between (the seam split
//! and the seam-gap clip in `GCode::extrude_loop`, chaining reversals): `reverse`,
//! `clip_end`, `split_at_index` (through `split_fitting_result_before/after_index`),
//! `append(Point)` / `append(Points)` (`append_fitting_result_after_append_points`)
//! and `append(Polyline)` (`append_fitting_result_after_append_polyline`). All of
//! them are ported here with the table. `Polyline::simplify` clears it, as
//! upstream. Direct writes to `points` bypass the bookkeeping, as upstream's
//! `MultiPoint` members do; they are only used before the simplify step fills
//! the table. Equality and hashing compare points only (`MultiPoint::operator==`).
//!
//! Also skipped: `simplify_by_visibility` (upstream `#if 0`), `PolylineCollection`
//! (Perl bindings only).

use crate::bounding_box::{BoundingBox, BoundingBox3};
use crate::gcode::arc_fitter::{self, EMovePathType, PathFittingData};
use crate::libslic3r::{is_approx_f64, scaled_epsilon, CoordT, SlicingError};
use crate::line::{Line, Lines, Lines3, ThickLine, ThickLines};
use crate::multipoint::{douglas_peucker, MultiPoint, MultiPoint3};
use crate::point::{lerp_point, Point, Points, Points3, Vec2d};

pub type Polylines = Vec<Polyline>;
pub type ThickPolylines = Vec<ThickPolyline>;
pub type Polylines3 = Vec<Polyline3>;

/// `Slic3r::Polyline`: an open sequence of points.
#[derive(Clone, Debug, Default)]
pub struct Polyline {
    pub points: Points,
    /// BBS: `std::vector<PathFittingData> fitting_result`, the arc-fitting side
    /// table `simplify_by_fitting_arc` fills and every point edit below keeps
    /// consistent.
    pub fitting_result: Vec<PathFittingData>,
}

// `MultiPoint::operator==` compares points only.
impl PartialEq for Polyline {
    fn eq(&self, other: &Self) -> bool {
        self.points == other.points
    }
}
impl Eq for Polyline {}
impl std::hash::Hash for Polyline {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        self.points.hash(state);
    }
}

impl Polyline {
    #[inline]
    pub fn new() -> Self {
        Polyline {
            points: Points::new(),
            fitting_result: Vec::new(),
        }
    }

    #[inline]
    pub fn from_points(points: Points) -> Self {
        Polyline {
            points,
            fitting_result: Vec::new(),
        }
    }

    /// `explicit Polyline(const Point &p1, const Point &p2)`.
    #[inline]
    pub fn from_two_points(p1: Point, p2: Point) -> Self {
        Polyline {
            points: vec![p1, p2],
            fitting_result: Vec::new(),
        }
    }

    /// `Polyline::new_scale(const std::vector<Vec2d>&)`.
    pub fn new_scale(points: &[Vec2d]) -> Self {
        Polyline {
            points: points.iter().map(|pt| Point::new_scale(pt.x, pt.y)).collect(),
            fitting_result: Vec::new(),
        }
    }

    /// `Polyline::append(const Point&)`. Unlike `MultiPoint::append`, a point equal
    /// to the current last point is dropped.
    pub fn append_point(&mut self, point: Point) {
        if !self.points.is_empty() && *self.last_point() == point {
            return;
        }
        self.points.push(point);
        self.append_fitting_result_after_append_points();
    }

    /// `Polyline::append_before(const Point&)`.
    pub fn append_before(&mut self, point: Point) {
        if !self.points.is_empty() && *self.first_point() == point {
            return;
        }
        if self.points.len() == 1 {
            self.fitting_result.clear();
            self.points.push(point);
            self.points.reverse();
        } else {
            self.reverse();
            self.append_point(point);
            self.reverse();
        }
    }

    /// `Polyline::append(const Points &src)`: skips a leading point equal to the
    /// current last point.
    pub fn append_slice(&mut self, src: &[Point]) {
        if !self.points.is_empty() && !src.is_empty() && *self.last_point() == src[0] {
            self.points.extend_from_slice(&src[1..]);
        } else {
            self.points.extend_from_slice(src);
        }
        self.append_fitting_result_after_append_points();
    }

    /// `Polyline::append(const Polyline &src)`.
    pub fn append_polyline(&mut self, src: &Polyline) {
        if !src.is_valid() {
            return;
        }
        if self.points.is_empty() {
            self.points = src.points.clone();
            self.fitting_result = src.fitting_result.clone();
        } else {
            self.append_point(src.points[0]);
            if self.fitting_result.is_empty() && !src.fitting_result.is_empty() {
                self.fitting_result.push(PathFittingData {
                    start_point_index: 0,
                    end_point_index: self.points.len() - 1,
                    path_type: EMovePathType::LinearMove,
                    arc_data: Default::default(),
                });
            }
            self.points.extend_from_slice(&src.points[1..]);
            self.append_fitting_result_after_append_polyline(src);
        }
    }

    /// `Polyline::append_fitting_result_after_append_points()`.
    fn append_fitting_result_after_append_points(&mut self) {
        let n = self.points.len();
        if let Some(back) = self.fitting_result.last_mut() {
            if back.is_linear_move() {
                back.end_point_index = n - 1;
            } else {
                let new_start = back.end_point_index;
                let new_end = n - 1;
                if new_start != new_end {
                    self.fitting_result.push(PathFittingData {
                        start_point_index: new_start,
                        end_point_index: new_end,
                        path_type: EMovePathType::LinearMove,
                        arc_data: Default::default(),
                    });
                }
            }
        }
    }

    /// `Polyline::append_fitting_result_after_append_polyline(src)`.
    fn append_fitting_result_after_append_polyline(&mut self, src: &Polyline) {
        let Some(back) = self.fitting_result.last().copied() else {
            return;
        };
        if !src.fitting_result.is_empty() {
            let old_size = self.fitting_result.len();
            let index_offset = back.end_point_index;
            self.fitting_result.extend_from_slice(&src.fitting_result);
            for d in &mut self.fitting_result[old_size..] {
                d.start_point_index += index_offset;
                d.end_point_index += index_offset;
            }
        } else {
            let new_start = back.end_point_index;
            let new_end = self.points.len() - 1;
            if new_start != new_end {
                self.fitting_result.push(PathFittingData {
                    start_point_index: new_start,
                    end_point_index: new_end,
                    path_type: EMovePathType::LinearMove,
                    arc_data: Default::default(),
                });
            }
        }
    }

    /// `Polyline::simplify_by_fitting_arc(tolerance)`.
    pub fn simplify_by_fitting_arc(&mut self, tolerance: f64) {
        self.fitting_result = arc_fitter::do_arc_fitting_and_simplify(&mut self.points, tolerance);
    }

    /// `Polyline::split_fitting_result_before_index(index, new_endpoint, data)`.
    fn split_fitting_result_before_index(&self, index: usize) -> Option<(Point, Vec<PathFittingData>)> {
        let mut new_endpoint = self.points[index];
        if self.fitting_result.is_empty() {
            return None;
        }
        let mut data = Vec::with_capacity(self.fitting_result.len());
        for d in &self.fitting_result {
            if d.start_point_index < index {
                data.push(*d);
            } else {
                break;
            }
        }
        if let Some(back) = data.last_mut() {
            if back.is_arc_move() && back.end_point_index > index {
                if !back.arc_data.clip_end(self.points[index]) {
                    back.path_type = EMovePathType::LinearMove;
                } else {
                    new_endpoint = back.arc_data.end_point;
                }
            }
            back.end_point_index = index;
        }
        Some((new_endpoint, data))
    }

    /// `Polyline::split_fitting_result_after_index(index, new_startpoint, data)`.
    fn split_fitting_result_after_index(&self, index: usize) -> Option<(Point, Vec<PathFittingData>)> {
        let mut new_startpoint = self.points[index];
        if self.fitting_result.is_empty() {
            return None;
        }
        let mut data: Vec<PathFittingData> = self
            .fitting_result
            .iter()
            .filter(|d| d.end_point_index > index)
            .copied()
            .collect();
        for i in 0..data.len() {
            if i != 0 {
                data[i].start_point_index -= index;
                data[i].end_point_index -= index;
            } else {
                data[i].end_point_index -= index;
                if data[0].is_arc_move() && data[0].start_point_index < index {
                    if !data[0].arc_data.clip_start(self.points[index]) {
                        data[0].path_type = EMovePathType::LinearMove;
                    } else {
                        new_startpoint = data[0].arc_data.start_point;
                    }
                }
                data[i].start_point_index = 0;
            }
        }
        Some((new_startpoint, data))
    }

    /// `Polyline::leftmost_point()`.
    pub fn leftmost_point(&self) -> &Point {
        let mut p = &self.points[0];
        for it in &self.points[1..] {
            if it.x < p.x {
                p = it;
            }
        }
        p
    }

    /// `Polyline::reverse()`: reverses the points and mirrors the fitting table,
    /// flipping every arc (Polyline.cpp:33-49).
    pub fn reverse(&mut self) {
        self.points.reverse();
        if !self.fitting_result.is_empty() {
            let n = self.points.len();
            for d in &mut self.fitting_result {
                std::mem::swap(&mut d.start_point_index, &mut d.end_point_index);
                d.start_point_index = n - 1 - d.start_point_index;
                d.end_point_index = n - 1 - d.end_point_index;
                if d.is_arc_move() {
                    d.reverse_arc_path();
                }
            }
            self.fitting_result.reverse();
        }
    }

    /// `Polyline::clip_end(double distance)`: remove the given distance from the end.
    ///
    /// Drops the table entries past the cut and clips an arc the cut lands in;
    /// an arc that cannot be clipped becomes a linear move (Polyline.cpp:53-91).
    pub fn clip_end(&mut self, mut distance: f64) {
        let mut remove_after_index = self.points.len();
        while distance > 0.0 {
            let last_point = self.last_point().to_vec2d();
            self.points.pop();
            remove_after_index -= 1;
            if self.points.is_empty() {
                self.fitting_result.clear();
                return;
            }
            let v = self.last_point().to_vec2d() - last_point;
            let lsqr = v.squared_norm();
            if lsqr > distance * distance {
                // `.cast<coord_t>()` truncates.
                let p = last_point + v * (distance / lsqr.sqrt());
                self.points.push(Point::new(p.x as CoordT, p.y as CoordT));
                break;
            }
            distance -= lsqr.sqrt();
        }

        if self.fitting_result.is_empty() {
            return;
        }
        while self
            .fitting_result
            .last()
            .is_some_and(|d| d.start_point_index >= remove_after_index)
        {
            self.fitting_result.pop();
        }
        let last = *self.last_point();
        let n = self.points.len();
        if let Some(back) = self.fitting_result.last_mut() {
            if back.is_arc_move() {
                if back.arc_data.clip_end(last) {
                    *self.points.last_mut().expect("non-empty") = back.arc_data.end_point;
                } else {
                    back.path_type = EMovePathType::LinearMove;
                }
            }
            back.end_point_index = n - 1;
        }
    }

    /// `Polyline::clip_start(double distance)`.
    pub fn clip_start(&mut self, distance: f64) {
        self.reverse();
        self.clip_end(distance);
        if self.points.len() >= 2 {
            self.reverse();
        }
    }

    /// `Polyline::extend_end(double distance)`: extend the last segment.
    pub fn extend_end(&mut self, distance: f64) {
        let n = self.points.len();
        let v = (self.points[n - 1] - self.points[n - 2]).to_vec2d().normalized();
        let d = v * distance;
        let new_last_point = self.points[n - 1] + Point::new(d.x as CoordT, d.y as CoordT);
        self.append_point(new_last_point);
    }

    /// `Polyline::extend_start(double distance)`.
    pub fn extend_start(&mut self, distance: f64) {
        self.reverse();
        self.extend_end(distance);
        self.reverse();
    }

    /// `Polyline::equally_spaced_points(double distance)`: points picked on the
    /// contour so that they are evenly spaced by `distance`.
    pub fn equally_spaced_points(&self, distance: f64) -> Points {
        let mut points = Points::new();
        points.push(*self.first_point());
        let mut len = 0.0;

        let mut i = 1usize;
        while i < self.points.len() {
            let p1 = self.points[i - 1].to_vec2d();
            let v = self.points[i].to_vec2d() - p1;
            let segment_length = v.norm();
            len += segment_length;
            if len < distance {
                i += 1;
                continue;
            }
            if len == distance {
                points.push(self.points[i]);
                len = 0.0;
                i += 1;
                continue;
            }
            // how much we take of this segment
            let take = segment_length - (len - distance);
            let p = p1 + v * (take / v.norm());
            points.push(Point::new(p.x as CoordT, p.y as CoordT));
            // `--it` then `++it` -> revisit the same segment.
            len = -take;
        }
        points
    }

    /// `Polyline::simplify(double tolerance)`.
    pub fn simplify(&mut self, tolerance: f64) {
        self.points = douglas_peucker(&self.points, tolerance);
        self.fitting_result.clear();
    }

    /// `Polyline::equally_spaced_lines(double distance)`.
    pub fn equally_spaced_lines(&self, distance: f64) -> Polylines {
        let mut lines = Polylines::new();
        let mut line = Polyline::new();
        line.append_point(*self.first_point());
        let mut len = 0.0;

        let mut i = 1usize;
        while i < self.points.len() {
            let p1 = line.points.last().unwrap().to_vec2d();
            let v = self.points[i].to_vec2d() - p1;
            let segment_length = v.norm();
            len += segment_length;
            if len < distance {
                i += 1;
                continue;
            }
            if len == distance {
                line.append_point(self.points[i]);
                lines.push(line.clone());
                line.points.clear();
                line.append_point(self.points[i]);
                len = 0.0;
                i += 1;
                continue;
            }
            // how much we take of this segment
            let take = distance;
            let p = p1 + v * (take / v.norm());
            line.append_point(Point::new(p.x as CoordT, p.y as CoordT));
            lines.push(line.clone());

            line.points.clear();
            line.append_point(*lines.last().unwrap().last_point());
            // `--it` then `++it` -> revisit the same segment.
            len = -take;
        }
        // add the last reminder
        if line.points.len() == 1 {
            line.append_point(*self.last_point());
            if line.first_point() != line.last_point() {
                lines.push(line);
            }
        }
        lines
    }

    /// `Polyline::split_at_index(size_t index, Polyline *p1, Polyline *p2)`.
    ///
    /// An inner split carries the fitting table to both halves, clipping an arc
    /// the split lands in (Polyline.cpp:267-293).
    pub fn split_at_index(&self, index: usize) -> Option<(Polyline, Polyline)> {
        if self.points.is_empty() || index > self.points.len() - 1 {
            return None;
        }
        if index == 0 {
            let mut p1 = Polyline::new();
            p1.append_point(*self.first_point());
            return Some((p1, self.clone()));
        }
        if index == self.points.len() - 1 {
            let mut p2 = Polyline::new();
            p2.append_point(*self.last_point());
            return Some((self.clone(), p2));
        }
        let mut p1 = Polyline::from_points(self.points[..index + 1].to_vec());
        if let Some((new_endpoint, data)) = self.split_fitting_result_before_index(index) {
            p1.fitting_result = data;
            *p1.points.last_mut().expect("non-empty") = new_endpoint;
        }
        let mut p2 = Polyline::from_points(self.points[index..].to_vec());
        if let Some((new_startpoint, data)) = self.split_fitting_result_after_index(index) {
            p2.fitting_result = data;
            p2.points[0] = new_startpoint;
        }
        Some((p1, p2))
    }

    /// `Polyline::split_at(Point &point, Polyline *p1, Polyline *p2)`.
    ///
    /// Returns the (possibly adjusted) split point together with the two halves,
    /// mirroring the upstream in/out `point` parameter.
    pub fn split_at(&self, point: Point) -> Option<(Point, Polyline, Polyline)> {
        if self.points.is_empty() {
            return None;
        }

        // 0 judge whether the point is on the polyline
        if let Some(index) = self.find_point(point) {
            // the split point is on the polyline, then easy
            let (p1, p2) = self.split_at_index(index)?;
            let pt = if p1.is_valid() {
                *p1.last_point()
            } else {
                *p2.first_point()
            };
            return Some((pt, p1, p2));
        }

        // 1 find the line to split at
        let mut line_idx = 0usize;
        let mut p = *self.first_point();
        let mut min = (p - point).to_vec2d().norm();
        let lines = self.lines();
        for (i, line) in lines.iter().enumerate() {
            let p_tmp = point.projection_onto_line(line);
            if (p_tmp - point).to_vec2d().norm() < min {
                p = p_tmp;
                min = (p - point).to_vec2d().norm();
                line_idx = i;
            }
        }

        // 2 judge whether the closest point is one vertex of the polyline
        if let Some(index) = self.find_point(p) {
            let (mut p1, mut p2) = self.split_at_index(index)?;
            p1.append_point(point);
            p2.append_before(point);
            Some((point, p1, p2))
        } else {
            let (mut p1, _) = self.split_at_index(line_idx)?;
            p1.append_point(point);
            let (_, mut p2) = self.split_at_index(line_idx + 1)?;
            p2.append_before(point);
            Some((point, p1, p2))
        }
    }

    /// `Polyline::split_at_length(double length, Polyline *p1, Polyline *p2)`.
    pub fn split_at_length(&self, length: f64) -> Option<(Polyline, Polyline)> {
        if self.points.is_empty() {
            return None;
        }
        let total = self.length();
        if length < 0.0 || length > total {
            return None;
        }

        if length < scaled_epsilon() {
            let mut p1 = Polyline::new();
            p1.append_point(*self.first_point());
            return Some((p1, self.clone()));
        }
        if is_approx_f64(length, total, scaled_epsilon()) {
            let mut p2 = Polyline::new();
            p2.append_point(*self.last_point());
            return Some((self.clone(), p2));
        }

        // 1 find the line to split at
        let mut line_idx = 0usize;
        let mut acc_length = 0.0;
        let mut p = *self.first_point();
        for l in self.lines() {
            p = l.b;
            let current_length = l.length();
            if acc_length + current_length >= length {
                p = lerp_point(l.a, l.b, (length - acc_length) / current_length);
                break;
            }
            acc_length += current_length;
            line_idx += 1;
        }

        // 2 judge whether the closest point is one vertex of the polyline
        if let Some(index) = self.find_point(p) {
            self.split_at_index(index)
        } else {
            let (mut p1, _) = self.split_at_index(line_idx)?;
            p1.append_point(p);
            let (_, mut p2) = self.split_at_index(line_idx + 1)?;
            p2.append_before(p);
            Some((p1, p2))
        }
    }

    /// `Polyline::is_straight()`.
    pub fn is_straight(&self) -> bool {
        // Check that each segment's direction is equal to the line connecting
        // first point and last point. (Checking each line against the previous
        // one would cause the error to accumulate.)
        let dir = Line::new(*self.first_point(), *self.last_point()).direction();
        self.lines().iter().all(|line| line.parallel_to_angle(dir))
    }

    /// `Polyline::is_closed()`.
    #[inline]
    pub fn is_closed(&self) -> bool {
        self.points[0] == *self.points.last().unwrap()
    }
}

impl MultiPoint for Polyline {
    #[inline]
    fn points(&self) -> &Points {
        &self.points
    }
    #[inline]
    fn points_mut(&mut self) -> &mut Points {
        &mut self.points
    }
    #[inline]
    fn last_point(&self) -> &Point {
        self.points
            .last()
            .expect("Polyline::last_point on empty polyline")
    }
    #[inline]
    fn lines(&self) -> Lines {
        to_lines(self)
    }
}

impl std::ops::Index<usize> for Polyline {
    type Output = Point;
    #[inline]
    fn index(&self, idx: usize) -> &Point {
        &self.points[idx]
    }
}

impl std::ops::IndexMut<usize> for Polyline {
    #[inline]
    fn index_mut(&mut self, idx: usize) -> &mut Point {
        &mut self.points[idx]
    }
}

impl From<Points> for Polyline {
    #[inline]
    fn from(points: Points) -> Self {
        Polyline {
            points,
            fitting_result: Vec::new(),
        }
    }
}

// ---------------------------------------------------------------------------
// Free functions
// ---------------------------------------------------------------------------

/// `get_extents(const Polyline&)`.
#[inline]
pub fn get_extents(polyline: &Polyline) -> BoundingBox {
    polyline.bounding_box()
}

/// `get_extents(const Polylines&)`.
pub fn get_extents_polylines(polylines: &[Polyline]) -> BoundingBox {
    let mut bb = BoundingBox::new();
    if !polylines.is_empty() {
        bb = polylines[0].bounding_box();
        for pl in &polylines[1..] {
            bb.merge_points(&pl.points);
        }
    }
    bb
}

/// `remove_same_neighbor(Polyline&)`: returns true when something was erased.
pub fn remove_same_neighbor(polyline: &mut Polyline) -> bool {
    let points = &mut polyline.points;
    if points.is_empty() {
        return false;
    }
    let before = points.len();
    points.dedup();
    points.len() != before
}

/// `remove_same_neighbor(Polylines&)`. Also drops polylines with fewer than 2 points.
pub fn remove_same_neighbor_polylines(polylines: &mut Polylines) -> bool {
    if polylines.is_empty() {
        return false;
    }
    let mut exist = false;
    for polyline in polylines.iter_mut() {
        exist |= remove_same_neighbor(polyline);
    }
    polylines.retain(|p| p.points.len() > 1);
    exist
}

/// `total_length(const Polylines&)`.
pub fn total_length(polylines: &[Polyline]) -> f64 {
    polylines.iter().map(|pl| pl.length()).sum()
}

/// `to_lines(const Polyline&)`.
pub fn to_lines(poly: &Polyline) -> Lines {
    let mut lines = Lines::new();
    if poly.points.len() >= 2 {
        lines.reserve(poly.points.len() - 1);
        for w in poly.points.windows(2) {
            lines.push(Line::new(w[0], w[1]));
        }
    }
    lines
}

/// `to_lines(const Polylines&)`.
pub fn to_lines_polylines(polys: &[Polyline]) -> Lines {
    let n_lines: usize = polys
        .iter()
        .filter(|p| p.points.len() > 1)
        .map(|p| p.points.len() - 1)
        .sum();
    let mut lines = Lines::with_capacity(n_lines);
    for poly in polys {
        for w in poly.points.windows(2) {
            lines.push(Line::new(w[0], w[1]));
        }
    }
    lines
}

/// `to_polylines(const std::vector<Points>&)`.
pub fn to_polylines(paths: &[Points]) -> Polylines {
    paths.iter().map(|p| Polyline::from_points(p.clone())).collect()
}

/// `polylines_append(Polylines &dst, const Polylines &src)`.
#[inline]
pub fn polylines_append(dst: &mut Polylines, src: &[Polyline]) {
    dst.extend_from_slice(src);
}

/// `polylines_merge(dst, dst_first, src, src_first)`: merge two point sequences at
/// their respective end points. The orientation of the result is unspecified.
pub fn polylines_merge(dst: &mut Points, dst_first: bool, mut src: Points, src_first: bool) {
    if dst_first {
        if src_first {
            dst.reverse();
        } else {
            std::mem::swap(dst, &mut src);
        }
    } else if !src_first {
        src.reverse();
    }
    // Merge src into dst.
    dst.append(&mut src);
}

/// `leftmost_point(const Polylines&)`.
pub fn leftmost_point(polylines: &[Polyline]) -> Result<Point, SlicingError> {
    if polylines.is_empty() {
        return Err(SlicingError::InvalidArgument(
            "leftmost_point() called on empty PolylineCollection".into(),
        ));
    }
    let mut p = *polylines[0].leftmost_point();
    for pl in &polylines[1..] {
        let p2 = *pl.leftmost_point();
        if p2.x < p.x {
            p = p2;
        }
    }
    Ok(p)
}

/// `remove_degenerate(Polylines&)`: drop polylines with fewer than 2 points.
pub fn remove_degenerate(polylines: &mut Polylines) -> bool {
    let before = polylines.len();
    polylines.retain(|p| p.points.len() >= 2);
    polylines.len() != before
}

/// `foot_pt(const Points &polyline, const Point &pt)`: index of the segment of the
/// polyline and the foot point of `pt` on it. Returns `None` for a degenerate input
/// (upstream returns `{-1, Point(0, 0)}`).
pub fn foot_pt(polyline: &[Point], pt: Point) -> Option<(usize, Point)> {
    if polyline.len() < 2 {
        return None;
    }
    let mut d2_min = f64::MAX;
    let mut foot_pt_min = Point::new(0, 0);
    let mut prev = polyline[0];
    let mut it_proj = 0usize;
    for (i, p) in polyline.iter().enumerate().skip(1) {
        let foot = pt.projection_onto_line(&Line::new(prev, *p));
        let d2 = (foot - pt).to_vec2d().squared_norm();
        if d2 < d2_min {
            d2_min = d2;
            foot_pt_min = foot;
            it_proj = i;
        }
        prev = *p;
    }
    Some((it_proj - 1, foot_pt_min))
}

// ---------------------------------------------------------------------------
// ThickPolyline
// ---------------------------------------------------------------------------

/// `Slic3r::ThickPolyline`: a polyline with two widths per segment.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ThickPolyline {
    pub points: Points,
    pub width: Vec<f64>,
    pub endpoints: (bool, bool),
}

impl ThickPolyline {
    #[inline]
    pub fn new() -> Self {
        ThickPolyline {
            points: Points::new(),
            width: Vec::new(),
            endpoints: (false, false),
        }
    }

    /// `ThickPolyline::thicklines()`.
    pub fn thicklines(&self) -> ThickLines {
        let mut lines = ThickLines::new();
        if self.points.len() >= 2 {
            lines.reserve(self.points.len() - 1);
            for i in 0..self.points.len() - 1 {
                lines.push(ThickLine::new(
                    self.points[i],
                    self.points[i + 1],
                    self.width[2 * i],
                    self.width[2 * i + 1],
                ));
            }
        }
        lines
    }

    /// `ThickPolyline::reverse()`.
    pub fn reverse(&mut self) {
        self.points.reverse();
        self.width.reverse();
        std::mem::swap(&mut self.endpoints.0, &mut self.endpoints.1);
    }

    /// `ThickPolyline::clear()`.
    pub fn clear(&mut self) {
        self.points.clear();
        self.width.clear();
    }

    /// `ThickPolyline::start_at_index(int index)`: rotate a closed thick polyline so
    /// that it starts at `index`. A no-op on an open polyline.
    pub fn start_at_index(&mut self, index: usize) {
        debug_assert!(index < self.points.len());
        debug_assert!(
            self.points[0] == *self.points.last().unwrap() && self.width[0] == *self.width.last().unwrap()
        );
        if index != 0
            && index + 1 != self.points.len()
            && self.points[0] == *self.points.last().unwrap()
            && self.width[0] == *self.width.last().unwrap()
        {
            self.points.pop();
            debug_assert_eq!(self.points.len() * 2, self.width.len());
            self.points.rotate_left(index);
            self.width.rotate_left(2 * index);
            self.points.push(self.points[0]);
        }
    }
}

impl MultiPoint for ThickPolyline {
    #[inline]
    fn points(&self) -> &Points {
        &self.points
    }
    #[inline]
    fn points_mut(&mut self) -> &mut Points {
        &mut self.points
    }
    #[inline]
    fn last_point(&self) -> &Point {
        self.points
            .last()
            .expect("ThickPolyline::last_point on empty polyline")
    }
    #[inline]
    fn lines(&self) -> Lines {
        let mut lines = Lines::new();
        if self.points.len() >= 2 {
            for w in self.points.windows(2) {
                lines.push(Line::new(w[0], w[1]));
            }
        }
        lines
    }
}

/// `to_thick_polylines(Polylines&&, coordf_t width)`.
pub fn to_thick_polylines(polylines: Polylines, width: f64) -> ThickPolylines {
    polylines
        .into_iter()
        .map(|polyline| ThickPolyline {
            width: vec![width; (polyline.points.len() - 1) * 2],
            points: polyline.points,
            endpoints: (false, false),
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Polyline3
// ---------------------------------------------------------------------------

/// `Slic3r::Polyline3`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Polyline3 {
    pub points: Points3,
}

impl Polyline3 {
    #[inline]
    pub fn new() -> Self {
        Polyline3 {
            points: Points3::new(),
        }
    }
}

impl MultiPoint3 for Polyline3 {
    #[inline]
    fn points(&self) -> &Points3 {
        &self.points
    }
    #[inline]
    fn points_mut(&mut self) -> &mut Points3 {
        &mut self.points
    }
    fn lines(&self) -> Lines3 {
        let mut lines = Lines3::new();
        if self.points.len() >= 2 {
            lines.reserve(self.points.len() - 1);
            for w in self.points.windows(2) {
                lines.push(crate::line::Line3::new(w[0], w[1]));
            }
        }
        lines
    }
}

/// `Polyline3::bounding_box()` helper re-exported for callers that only have the struct.
pub fn bounding_box3(pl: &Polyline3) -> Result<BoundingBox3, SlicingError> {
    pl.bounding_box()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn zigzag() -> Polyline {
        Polyline::from_points(vec![
            Point::new(0, 0),
            Point::new(100, 0),
            Point::new(100, 100),
            Point::new(200, 100),
        ])
    }

    #[test]
    fn length_and_lines() {
        let pl = zigzag();
        assert_eq!(pl.length(), 300.0);
        assert_eq!(pl.lines().len(), 3);
        assert_eq!(*pl.last_point(), Point::new(200, 100));
        assert_eq!(*pl.first_point(), Point::new(0, 0));
        assert_eq!(*pl.leftmost_point(), Point::new(0, 0));
    }

    #[test]
    fn append_skips_duplicate_last_point() {
        let mut pl = Polyline::from_points(vec![Point::new(0, 0)]);
        pl.append_point(Point::new(0, 0));
        assert_eq!(pl.points.len(), 1);
        pl.append_point(Point::new(10, 0));
        assert_eq!(pl.points.len(), 2);
        pl.append_before(Point::new(-10, 0));
        assert_eq!(pl.points[0], Point::new(-10, 0));
        pl.append_before(Point::new(-10, 0));
        assert_eq!(pl.points.len(), 3);
    }

    #[test]
    fn append_slice_and_polyline() {
        let mut pl = Polyline::from_points(vec![Point::new(0, 0), Point::new(10, 0)]);
        pl.append_slice(&[Point::new(10, 0), Point::new(20, 0)]);
        assert_eq!(pl.points.len(), 3);
        let other = Polyline::from_points(vec![Point::new(20, 0), Point::new(30, 0)]);
        pl.append_polyline(&other);
        assert_eq!(
            pl.points,
            vec![
                Point::new(0, 0),
                Point::new(10, 0),
                Point::new(20, 0),
                Point::new(30, 0)
            ]
        );
    }

    #[test]
    fn clip_and_extend() {
        // test_geometry.cpp / test_polyline: clip_end, clip_start, extend_end
        let mut pl = Polyline::from_points(vec![Point::new(0, 0), Point::new(100, 0)]);
        pl.clip_end(20.0);
        assert_eq!(*pl.last_point(), Point::new(80, 0));
        pl.clip_start(20.0);
        assert_eq!(*pl.first_point(), Point::new(20, 0));
        pl.extend_end(10.0);
        assert_eq!(*pl.last_point(), Point::new(90, 0));
        pl.extend_start(10.0);
        assert_eq!(*pl.first_point(), Point::new(10, 0));

        // Clipping away the whole polyline empties it.
        let mut all = Polyline::from_points(vec![Point::new(0, 0), Point::new(10, 0)]);
        all.clip_end(100.0);
        assert!(all.points.is_empty());
    }

    #[test]
    fn equally_spaced() {
        let pl = Polyline::from_points(vec![Point::new(0, 0), Point::new(100, 0)]);
        let pts = pl.equally_spaced_points(25.0);
        assert_eq!(
            pts,
            vec![
                Point::new(0, 0),
                Point::new(25, 0),
                Point::new(50, 0),
                Point::new(75, 0),
                Point::new(100, 0)
            ]
        );
        let lines = pl.equally_spaced_lines(50.0);
        assert_eq!(lines.len(), 2);
        assert_eq!(*lines[0].last_point(), Point::new(50, 0));
    }

    /// A quarter circle of radius 10 mm sampled every 2.25 degrees, arc-fitted
    /// at the default 0.012 mm resolution, with a straight tail so the table
    /// holds both kinds of entry.
    fn fitted_arc_with_tail() -> Polyline {
        let mut pts: Points = (0..=40)
            .map(|i| {
                let a = (i as f64) * 2.25_f64.to_radians();
                Point::new_scale(10. * a.cos(), 10. * a.sin())
            })
            .collect();
        for i in 1..=5 {
            pts.push(Point::new_scale(-(i as f64), 10.));
        }
        let mut pl = Polyline::from_points(pts);
        pl.simplify_by_fitting_arc(crate::libslic3r::scale_(0.012));
        pl
    }

    /// Every entry chains onto the previous one and the last ends on the last
    /// point: the invariant `GCode::_extrude` indexes against.
    fn assert_table_matches(pl: &Polyline) {
        let fr = &pl.fitting_result;
        assert!(!fr.is_empty());
        assert_eq!(fr[0].start_point_index, 0, "{fr:?}");
        for w in fr.windows(2) {
            assert_eq!(w[0].end_point_index, w[1].start_point_index, "{fr:?}");
        }
        assert_eq!(fr.last().unwrap().end_point_index, pl.points.len() - 1, "{fr:?}");
        for d in fr.iter().filter(|d| d.is_arc_move()) {
            assert_eq!(d.arc_data.start_point, pl.points[d.start_point_index], "{d:?}");
            assert_eq!(d.arc_data.end_point, pl.points[d.end_point_index], "{d:?}");
        }
    }

    #[test]
    fn simplify_by_fitting_arc_stores_arcs_and_simplify_clears_them() {
        let mut pl = fitted_arc_with_tail();
        assert!(pl.fitting_result.iter().any(|d| d.is_arc_move()));
        assert!(pl.fitting_result.iter().any(|d| d.is_linear_move()));
        assert_table_matches(&pl);
        pl.simplify(crate::libslic3r::scale_(0.012));
        assert!(
            pl.fitting_result.is_empty(),
            "Polyline::simplify clears the table"
        );
    }

    /// `Polyline::reverse` (Polyline.cpp:33-49) mirrors every index and flips
    /// every arc's direction.
    #[test]
    fn reverse_mirrors_the_fitting_table() {
        let pl = fitted_arc_with_tail();
        let mut r = pl.clone();
        r.reverse();
        assert_table_matches(&r);
        assert_eq!(r.fitting_result.len(), pl.fitting_result.len());
        let (a, b) = (
            pl.fitting_result.iter().find(|d| d.is_arc_move()).unwrap(),
            r.fitting_result.iter().find(|d| d.is_arc_move()).unwrap(),
        );
        assert_ne!(a.path_type, b.path_type, "the arc direction must flip");
        r.reverse();
        assert_eq!(r.points, pl.points);
        assert_eq!(r.fitting_result, pl.fitting_result);
    }

    /// `Polyline::split_at_index` inside an arc clips it on both halves
    /// (`split_fitting_result_before/after_index`, Polyline.cpp:467-535): each
    /// half keeps a table that ends on its own last point.
    #[test]
    fn split_at_index_inside_an_arc_clips_the_arc_on_both_halves() {
        let pl = fitted_arc_with_tail();
        let arc = *pl.fitting_result.iter().find(|d| d.is_arc_move()).unwrap();
        assert!(arc.end_point_index - arc.start_point_index >= 2, "{arc:?}");
        let idx = (arc.start_point_index + arc.end_point_index) / 2;
        let (p1, p2) = pl.split_at_index(idx).unwrap();
        assert_table_matches(&p1);
        assert_table_matches(&p2);
        assert!(p1.fitting_result.last().unwrap().is_arc_move());
        assert!(p2.fitting_result.first().unwrap().is_arc_move());
        assert_eq!(p1.points.len() + p2.points.len(), pl.points.len() + 1);
    }

    /// `Polyline::clip_end` (Polyline.cpp:53-91) drops the entries past the cut
    /// and clips an arc that the cut lands in.
    #[test]
    fn clip_end_clips_the_last_arc() {
        let pl = fitted_arc_with_tail();
        let tail_len = crate::libslic3r::scale_(5.);
        let mut c = pl.clone();
        // Cut past the straight tail, into the arc.
        c.clip_end(tail_len + crate::libslic3r::scale_(1.));
        assert_table_matches(&c);
        assert!(
            c.fitting_result.last().unwrap().is_arc_move(),
            "{:?}",
            c.fitting_result
        );
        assert!(c.fitting_result.len() < pl.fitting_result.len());
    }

    /// `Polyline::append(const Polyline&)` (Polyline.cpp:359-380) offsets the
    /// appended table, and a plain point append extends the linear tail.
    #[test]
    fn append_keeps_the_table_consistent() {
        let a = fitted_arc_with_tail();
        let mut b = Polyline::from_points(vec![*a.last_point(), Point::new_scale(-6., 12.)]);
        b.append_polyline(&a);
        assert_table_matches(&b);
        let mut c = a.clone();
        c.append_point(Point::new_scale(-7., 11.));
        assert_table_matches(&c);
    }

    #[test]
    fn split_at_index_and_length() {
        let pl = zigzag();
        let (p1, p2) = pl.split_at_index(1).unwrap();
        assert_eq!(p1.points, vec![Point::new(0, 0), Point::new(100, 0)]);
        assert_eq!(p2.points.len(), 3);
        let (a, b) = pl.split_at_index(0).unwrap();
        assert_eq!(a.points.len(), 1);
        assert_eq!(b.points.len(), 4);
        assert!(pl.split_at_index(9).is_none());

        let (l1, l2) = pl.split_at_length(150.0).unwrap();
        assert!((l1.length() - 150.0).abs() < 1.0);
        assert!((l2.length() - 150.0).abs() < 1.0);
        assert!(pl.split_at_length(1000.0).is_none());
    }

    #[test]
    fn split_at_point() {
        let pl = Polyline::from_points(vec![Point::new(0, 0), Point::new(100, 0)]);
        let (pt, p1, p2) = pl.split_at(Point::new(50, 0)).unwrap();
        assert_eq!(pt, Point::new(50, 0));
        assert_eq!(*p1.last_point(), Point::new(50, 0));
        assert_eq!(*p2.first_point(), Point::new(50, 0));
        // Splitting at an existing vertex.
        let (_, q1, q2) = pl.split_at(Point::new(0, 0)).unwrap();
        assert_eq!(q1.points.len(), 1);
        assert_eq!(q2.points.len(), 2);
    }

    /// The split point must appear in *both* halves, and the two halves must add
    /// up to the whole. That is what makes `ExtrusionLoop::split_at`'s
    /// `p2.append(p1)` rotation come out closed; see
    /// `extrusion_entity::tests::loop_split_at_preserves_length_and_closure`.
    #[test]
    fn split_at_shares_the_split_point_between_both_halves() {
        // A closed square, stored the way `Polygon::split_at_first_point()`
        // stores it: the first point repeated at the end.
        let closed = Polyline::from_points(vec![
            Point::new(0, 0),
            Point::new(100, 0),
            Point::new(100, 100),
            Point::new(0, 100),
            Point::new(0, 0),
        ]);
        // At a vertex, mid segment, at the first point and at the last point.
        for (name, at) in [
            ("vertex", Point::new(100, 100)),
            ("mid segment", Point::new(50, 100)),
            ("first point", Point::new(0, 0)),
            ("last point", Point::new(0, 100)),
        ] {
            let (pt, p1, p2) = closed.split_at(at).unwrap();
            assert_eq!(pt, at, "{name}: the split point moved");
            if p1.is_valid() {
                assert_eq!(*p1.last_point(), pt, "{name}: p1 does not end at the split");
                assert_eq!(*p1.first_point(), *closed.first_point());
            }
            if p2.is_valid() {
                assert_eq!(*p2.first_point(), pt, "{name}: p2 does not start at the split");
                assert_eq!(*p2.last_point(), *closed.last_point());
            }
            // `p2` then `p1` is the rotated loop; it must have the original
            // length, which only holds because the split point is in both.
            let rotated = p2.length() + p1.length();
            assert!(
                (rotated - closed.length()).abs() < 1e-6,
                "{name}: p1 + p2 = {rotated}, not {}",
                closed.length()
            );
        }
    }

    #[test]
    fn straight_and_closed() {
        assert!(
            Polyline::from_points(vec![Point::new(0, 0), Point::new(100, 0), Point::new(200, 0)])
                .is_straight()
        );
        assert!(!zigzag().is_straight());
        assert!(
            Polyline::from_points(vec![Point::new(0, 0), Point::new(100, 0), Point::new(0, 0)]).is_closed()
        );
    }

    #[test]
    fn simplify_removes_collinear() {
        let mut pl = Polyline::from_points(vec![
            Point::new(0, 0),
            Point::new(50, 1),
            Point::new(100, 0),
            Point::new(100, 100),
        ]);
        pl.simplify(5.0);
        assert_eq!(
            pl.points,
            vec![Point::new(0, 0), Point::new(100, 0), Point::new(100, 100)]
        );
    }

    #[test]
    fn free_helpers() {
        let pl = zigzag();
        assert_eq!(get_extents(&pl).min, Point::new(0, 0));
        assert_eq!(
            get_extents_polylines(std::slice::from_ref(&pl)).max,
            Point::new(200, 100)
        );
        assert_eq!(total_length(std::slice::from_ref(&pl)), 300.0);
        assert_eq!(to_lines_polylines(std::slice::from_ref(&pl)).len(), 3);
        assert_eq!(
            leftmost_point(std::slice::from_ref(&pl)).unwrap(),
            Point::new(0, 0)
        );
        assert!(leftmost_point(&[]).is_err());

        let mut dup = Polyline::from_points(vec![Point::new(0, 0), Point::new(0, 0), Point::new(1, 1)]);
        assert!(remove_same_neighbor(&mut dup));
        assert_eq!(dup.points.len(), 2);

        let mut degenerate = vec![pl.clone(), Polyline::from_points(vec![Point::new(0, 0)])];
        assert!(remove_degenerate(&mut degenerate));
        assert_eq!(degenerate.len(), 1);

        let (idx, foot) = foot_pt(&pl.points, Point::new(50, 20)).unwrap();
        assert_eq!(idx, 0);
        assert_eq!(foot, Point::new(50, 0));
        assert!(foot_pt(&[Point::new(0, 0)], Point::new(0, 0)).is_none());
    }

    #[test]
    fn merge_at_end_points() {
        let mut dst = vec![Point::new(0, 0), Point::new(10, 0)];
        polylines_merge(&mut dst, false, vec![Point::new(10, 0), Point::new(20, 0)], true);
        assert_eq!(dst.len(), 4);
        assert_eq!(*dst.last().unwrap(), Point::new(20, 0));
    }

    #[test]
    fn thick_polyline_ops() {
        let mut tp = ThickPolyline {
            points: vec![Point::new(0, 0), Point::new(10, 0), Point::new(0, 0)],
            width: vec![1.0, 2.0, 3.0, 1.0],
            endpoints: (true, false),
        };
        assert_eq!(tp.thicklines().len(), 2);
        let before = tp.points.clone();
        tp.reverse();
        assert_eq!(tp.endpoints, (false, true));
        assert_eq!(tp.points, before.iter().rev().copied().collect::<Points>());

        let converted = to_thick_polylines(vec![zigzag()], 0.4);
        assert_eq!(converted[0].width.len(), 6);
        assert_eq!(converted[0].points.len(), 4);
    }

    #[test]
    fn polyline3_lines() {
        use crate::point::Vec3crd;
        let pl = Polyline3 {
            points: vec![
                Vec3crd::new(0, 0, 0),
                Vec3crd::new(10, 0, 0),
                Vec3crd::new(10, 10, 0),
            ],
        };
        assert_eq!(pl.lines().len(), 2);
        assert_eq!(pl.length(), 20.0);
        assert!(bounding_box3(&pl).is_ok());
    }
}
