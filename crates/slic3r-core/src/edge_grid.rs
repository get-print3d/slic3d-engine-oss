//! Port of libslic3r/EdgeGrid.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! A uniform grid over the bounding box of a set of contours, where each cell
//! holds the indices of the contour segments that rasterise into it. Used for
//! fast closest-edge and signed-distance queries and for self-intersection
//! detection.
//!
//! Upstream's `EdgeGrid::Contour` keeps raw `const Point*` begin/end pointers into
//! the source geometry; this port keeps a borrowed slice instead, so a [`Grid`]
//! borrows the polygons it was created from.
//!
//! Not ported:
//! - `EdgeGrid::save_png` and `export_intersections_to_svg` (debug image output).
//! - `Grid::intersect`, `Grid::line_cell_intersect` and `Grid::inside`: upstream
//!   has them inside `#if 0`.

use std::collections::HashMap;

use crate::bounding_box::BoundingBox;
use crate::expolygon::ExPolygon;
use crate::geometry::segments_intersect;
use crate::libslic3r::{CoordF, CoordT};
use crate::line::{Line, Lines};
use crate::point::{Point, Points};
use crate::polygon::{Polygon, Polygons};
use crate::polyline::Polyline;

/// `EdgeGrid::Contour`: a borrowed run of points, either an open polyline or a
/// closed contour (in which case the first point is *not* repeated at the end).
#[derive(Clone, Copy, Debug)]
pub struct Contour<'a> {
    points: &'a [Point],
    open: bool,
}

impl<'a> Contour<'a> {
    #[inline]
    pub fn new(points: &'a [Point], open: bool) -> Self {
        Contour { points, open }
    }

    #[inline]
    pub fn points(&self) -> &'a [Point] {
        self.points
    }
    #[inline]
    pub fn open(&self) -> bool {
        self.open
    }
    #[inline]
    pub fn closed(&self) -> bool {
        !self.open
    }
    #[inline]
    pub fn front(&self) -> Point {
        self.points[0]
    }
    #[inline]
    pub fn back(&self) -> Point {
        self.points[self.points.len() - 1]
    }
    #[inline]
    fn size(&self) -> usize {
        self.points.len()
    }

    /// Start point of segment `idx`.
    #[inline]
    pub fn segment_start(&self, idx: usize) -> Point {
        debug_assert!(idx < self.num_segments());
        self.points[idx]
    }

    /// End point of segment `idx`.
    #[inline]
    pub fn segment_end(&self, idx: usize) -> Point {
        debug_assert!(idx < self.num_segments());
        let n = idx + 1;
        if n == self.size() {
            self.points[0]
        } else {
            self.points[n]
        }
    }

    /// Start point of the segment preceding `idx`.
    #[inline]
    pub fn segment_prev(&self, idx: usize) -> Point {
        debug_assert!(idx < self.num_segments());
        debug_assert!(idx > 0 || !self.open);
        if idx == 0 {
            self.points[self.size() - 1]
        } else {
            self.points[idx - 1]
        }
    }

    /// Index of the segment preceding `idx`.
    #[inline]
    pub fn segment_idx_prev(&self, idx: usize) -> usize {
        debug_assert!(idx < self.num_segments());
        debug_assert!(idx > 0 || !self.open);
        (if idx == 0 { self.size() } else { idx }) - 1
    }

    /// Index of the segment following `idx`. (Upstream calls both accessors
    /// "Index of a segment preceding idx" in their comments; this one advances.)
    #[inline]
    pub fn segment_idx_next(&self, idx: usize) -> usize {
        debug_assert!(idx < self.num_segments());
        let idx = idx + 1;
        if idx == self.size() {
            0
        } else {
            idx
        }
    }

    #[inline]
    pub fn num_segments(&self) -> usize {
        self.size() - if self.open { 1 } else { 0 }
    }

    pub fn get_segment(&self, idx: usize) -> Line {
        debug_assert!(idx < self.num_segments());
        Line::new(self.segment_start(idx), self.segment_end(idx))
    }

    /// `Contour::get_segments()`.
    ///
    /// Upstream quirk, preserved: the whole body is guarded by
    /// `if (this->num_segments() > 2)`, so a contour with two segments or fewer
    /// yields no lines at all rather than the one or two it has.
    pub fn get_segments(&self) -> Lines {
        let mut lines = Lines::with_capacity(self.num_segments());
        if self.num_segments() > 2 {
            for w in self.points.windows(2) {
                lines.push(Line::new(w[0], w[1]));
            }
            if !self.open {
                lines.push(Line::new(self.back(), self.front()));
            }
        }
        lines
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct Cell {
    begin: usize,
    end: usize,
}

/// The result of [`Grid::closest_point_signed_distance`].
#[derive(Clone, Copy, Debug)]
pub struct ClosestPointResult {
    /// Index into [`Grid::contours`], `usize::MAX` when invalid.
    pub contour_idx: usize,
    pub start_point_idx: usize,
    /// Signed distance to the closest point.
    pub distance: f64,
    /// Parameter of the closest point on the edge starting at `start_point_idx`,
    /// in `[0, 1)`.
    pub t: f64,
}

impl Default for ClosestPointResult {
    fn default() -> Self {
        ClosestPointResult {
            contour_idx: usize::MAX,
            start_point_idx: usize::MAX,
            distance: f64::MAX,
            t: 0.0,
        }
    }
}

impl ClosestPointResult {
    #[inline]
    pub fn valid(&self) -> bool {
        self.contour_idx != usize::MAX
    }
}

/// `EdgeGrid::Grid::ContourEdge` / `ContourPoint`: a contour index paired with a
/// segment (or point) index. Upstream keys on `const Contour*`; the index into
/// [`Grid::contours`] orders identically because the contours live in a vector.
pub type ContourEdge = (usize, usize);

/// `EdgeGrid::Grid`.
#[derive(Clone, Debug, Default)]
pub struct Grid<'a> {
    /// Bounding box around the contours.
    bbox: BoundingBox,
    resolution: CoordT,
    rows: usize,
    cols: usize,
    /// Referencing the source contours.
    contours: Vec<Contour<'a>>,
    /// Referencing a contour and a line segment of `contours`.
    cell_data: Vec<(usize, usize)>,
    /// Full grid of cells.
    cells: Vec<Cell>,
    /// Distance field derived from the edge grid, seed filled by the Danielsson
    /// chamfer metric. May be empty.
    signed_distance_field: Vec<f32>,
}

impl<'a> Grid<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    /// `Grid(const BoundingBox &bbox)`.
    pub fn with_bbox(bbox: BoundingBox) -> Self {
        Grid {
            bbox,
            ..Default::default()
        }
    }

    pub fn set_bbox(&mut self, bbox: BoundingBox) {
        self.bbox = bbox;
    }

    /// `create(const Polygons&, coord_t resolution)`.
    pub fn create_from_polygons(&mut self, polygons: &'a [Polygon], resolution: CoordT) {
        self.contours.clear();
        for polygon in polygons {
            if !polygon.points.is_empty() {
                self.contours.push(Contour::new(&polygon.points, false));
            }
        }
        self.create_from_contours(resolution);
    }

    /// `create(const std::vector<const Polygon*>&, coord_t resolution)`.
    pub fn create_from_polygon_refs(&mut self, polygons: &[&'a Polygon], resolution: CoordT) {
        self.contours.clear();
        for polygon in polygons {
            if !polygon.points.is_empty() {
                self.contours.push(Contour::new(&polygon.points, false));
            }
        }
        self.create_from_contours(resolution);
    }

    /// `create(const std::vector<Points>&, coord_t resolution, bool open)`.
    ///
    /// If `open` is set the paths are considered open by default; only if the
    /// first point equals the last point is the path treated as closed and the
    /// repeated last point dropped. Most of the `Grid` functions expect all the
    /// contours to be closed, you have been warned!
    pub fn create_from_paths(&mut self, polygons: &'a [Points], resolution: CoordT, open: bool) {
        self.contours.clear();
        for points in polygons {
            if points.len() > 1 {
                let mut end = points.len();
                let mut this_open = open;
                if open {
                    if points[0] == points[end - 1] {
                        this_open = false;
                        end -= 1;
                    }
                } else {
                    debug_assert!(points[0] != points[end - 1]);
                }
                self.contours.push(Contour::new(&points[..end], this_open));
            }
        }
        self.create_from_contours(resolution);
    }

    /// `create(const Polygons&, const Polylines&, coord_t resolution)`: the
    /// polylines are inserted first, then the polygons.
    pub fn create_from_polygons_and_polylines(
        &mut self,
        polygons: &'a [Polygon],
        polylines: &'a [Polyline],
        resolution: CoordT,
    ) {
        self.contours.clear();
        for polyline in polylines {
            if polyline.points.len() > 1 {
                let mut end = polyline.points.len();
                let mut open = true;
                if polyline.points[0] == polyline.points[end - 1] {
                    open = false;
                    end -= 1;
                }
                self.contours.push(Contour::new(&polyline.points[..end], open));
            }
        }
        for polygon in polygons {
            if polygon.points.len() > 1 {
                self.contours.push(Contour::new(&polygon.points, false));
            }
        }
        self.create_from_contours(resolution);
    }

    /// `create(const ExPolygon&, coord_t resolution)`.
    pub fn create_from_expolygon(&mut self, expoly: &'a ExPolygon, resolution: CoordT) {
        self.contours.clear();
        if !expoly.contour.points.is_empty() {
            self.contours.push(Contour::new(&expoly.contour.points, false));
        }
        for hole in &expoly.holes {
            if !hole.points.is_empty() {
                self.contours.push(Contour::new(&hole.points, false));
            }
        }
        self.create_from_contours(resolution);
    }

    /// `create(const ExPolygons&, coord_t resolution)`.
    pub fn create_from_expolygons(&mut self, expolygons: &'a [ExPolygon], resolution: CoordT) {
        self.contours.clear();
        for expoly in expolygons {
            if !expoly.contour.points.is_empty() {
                self.contours.push(Contour::new(&expoly.contour.points, false));
            }
            for hole in &expoly.holes {
                if !hole.points.is_empty() {
                    self.contours.push(Contour::new(&hole.points, false));
                }
            }
        }
        self.create_from_contours(resolution);
    }

    #[inline]
    pub fn contours(&self) -> &[Contour<'a>] {
        &self.contours
    }
    #[inline]
    pub fn bbox(&self) -> &BoundingBox {
        &self.bbox
    }
    #[inline]
    pub fn resolution(&self) -> CoordT {
        self.resolution
    }
    #[inline]
    pub fn rows(&self) -> usize {
        self.rows
    }
    #[inline]
    pub fn cols(&self) -> usize {
        self.cols
    }
    #[inline]
    pub fn signed_distance_field(&self) -> &[f32] {
        &self.signed_distance_field
    }

    /// `create_from_m_contours(coord_t resolution)`: `contours` has been
    /// initialised, now fill in the edge grid.
    fn create_from_contours(&mut self, resolution: CoordT) {
        debug_assert!(resolution > 0);
        // 1) Measure the bounding box.
        for contour in &self.contours {
            debug_assert!(contour.num_segments() > 0);
            debug_assert!(contour.front() != contour.back());
            for pt in contour.points {
                self.bbox.merge(*pt);
            }
        }

        let eps: CoordT = 16;
        self.bbox.min.x -= eps;
        self.bbox.min.y -= eps;
        self.bbox.max.x += eps;
        self.bbox.max.y += eps;

        // 2) Initialize the edge grid.
        self.resolution = resolution;
        self.cols = ((self.bbox.max.x - self.bbox.min.x + self.resolution - 1) / self.resolution) as usize;
        self.rows = ((self.bbox.max.y - self.bbox.min.y + self.resolution - 1) / self.resolution) as usize;
        self.cells.clear();
        self.cells.resize(self.rows * self.cols, Cell::default());

        // 3) First round of contour rasterization, count the edges per grid cell.
        let cols = self.cols;
        for i in 0..self.contours.len() {
            let num_segments = self.contours[i].num_segments();
            for j in 0..num_segments {
                let p1 = self.contours[i].segment_start(j);
                let p2 = self.contours[i].segment_end(j);
                let cells = &mut self.cells;
                Self::rasterize_segment(
                    p1,
                    p2,
                    self.bbox.min,
                    self.resolution,
                    &mut |iy: CoordT, ix: CoordT| {
                        cells[iy as usize * cols + ix as usize].end += 1;
                        true
                    },
                );
            }
        }

        // 4) Prefix sum the numbers of hits per cell to get an index into cell_data.
        let mut cnt = if self.cells.is_empty() {
            0
        } else {
            self.cells[0].end
        };
        for i in 1..self.cells.len() {
            self.cells[i].begin = cnt;
            cnt += self.cells[i].end;
            self.cells[i].end = cnt;
        }

        // 5) Allocate the cell data.
        self.cell_data.clear();
        self.cell_data.resize(cnt, (usize::MAX, usize::MAX));

        // 6) Finally fill in cell_data by rasterizing the lines once again.
        for cell in &mut self.cells {
            cell.end = cell.begin;
        }
        for i in 0..self.contours.len() {
            let num_segments = self.contours[i].num_segments();
            for j in 0..num_segments {
                let p1 = self.contours[i].segment_start(j);
                let p2 = self.contours[i].segment_end(j);
                let cells = &mut self.cells;
                let cell_data = &mut self.cell_data;
                Self::rasterize_segment(
                    p1,
                    p2,
                    self.bbox.min,
                    self.resolution,
                    &mut |iy: CoordT, ix: CoordT| {
                        let cell = &mut cells[iy as usize * cols + ix as usize];
                        cell_data[cell.end] = (i, j);
                        cell.end += 1;
                        // Continue traversing the grid along the edge.
                        true
                    },
                );
            }
        }
    }

    /// The body of `visit_cells_intersecting_line`, factored out so that the two
    /// rasterization passes of `create_from_m_contours` (which cannot borrow
    /// `self` immutably while filling the cells) share it verbatim.
    fn rasterize_segment(
        p1: Point,
        p2: Point,
        bbox_min: Point,
        resolution: CoordT,
        visitor: &mut dyn FnMut(CoordT, CoordT) -> bool,
    ) {
        // End points of the line segment.
        let p1 = p1 - bbox_min;
        let p2 = p2 - bbox_min;
        // Get the cells of the end points.
        let mut ix = p1.x / resolution;
        let mut iy = p1.y / resolution;
        let ixb = p2.x / resolution;
        let iyb = p2.y / resolution;
        // Account for the end points.
        if !visitor(iy, ix) || (ix == ixb && iy == iyb) {
            // Both ends fall into the same cell.
            return;
        }
        // Raster the central part of the line.
        let dx = (p2.x - p1.x).abs();
        let dy = (p2.y - p1.y).abs();
        if p1.x < p2.x {
            let mut ex = ((ix + 1) * resolution - p1.x) * dy;
            if p1.y < p2.y {
                // x positive, y positive
                let mut ey = ((iy + 1) * resolution - p1.y) * dx;
                loop {
                    if ex < ey {
                        ey -= ex;
                        ex = dy * resolution;
                        ix += 1;
                    } else if ex == ey {
                        ex = dy * resolution;
                        ey = dx * resolution;
                        ix += 1;
                        iy += 1;
                    } else {
                        ex -= ey;
                        ey = dx * resolution;
                        iy += 1;
                    }
                    if !visitor(iy, ix) {
                        return;
                    }
                    if ix == ixb && iy == iyb {
                        return;
                    }
                }
            } else {
                // x positive, y non positive
                let mut ey = (p1.y - iy * resolution) * dx;
                loop {
                    if ex <= ey {
                        ey -= ex;
                        ex = dy * resolution;
                        ix += 1;
                    } else {
                        ex -= ey;
                        ey = dx * resolution;
                        iy -= 1;
                    }
                    if !visitor(iy, ix) {
                        return;
                    }
                    if ix == ixb && iy == iyb {
                        return;
                    }
                }
            }
        } else {
            let mut ex = (p1.x - ix * resolution) * dy;
            if p1.y < p2.y {
                // x non positive, y positive
                let mut ey = ((iy + 1) * resolution - p1.y) * dx;
                loop {
                    if ex < ey {
                        ey -= ex;
                        ex = dy * resolution;
                        ix -= 1;
                    } else {
                        ex -= ey;
                        ey = dx * resolution;
                        iy += 1;
                    }
                    if !visitor(iy, ix) {
                        return;
                    }
                    if ix == ixb && iy == iyb {
                        return;
                    }
                }
            } else {
                // x non positive, y non positive
                let mut ey = (p1.y - iy * resolution) * dx;
                loop {
                    if ex < ey {
                        ey -= ex;
                        ex = dy * resolution;
                        ix -= 1;
                    } else if ex == ey {
                        // The lower edge of a grid cell belongs to the cell.
                        // Handle the case where the ray may cross the lower left
                        // corner of a cell in a general case, or a left or lower
                        // edge in a degenerate case (horizontal or vertical line).
                        if dx > 0 {
                            ex = dy * resolution;
                            ix -= 1;
                        }
                        if dy > 0 {
                            ey = dx * resolution;
                            iy -= 1;
                        }
                    } else {
                        ex -= ey;
                        ey = dx * resolution;
                        iy -= 1;
                    }
                    if !visitor(iy, ix) {
                        return;
                    }
                    if ix == ixb && iy == iyb {
                        return;
                    }
                }
            }
        }
    }

    /// `visit_cells_intersecting_line(p1, p2, visitor)`: call `visitor(row, col)`
    /// for every cell the segment crosses, stopping as soon as it returns false.
    pub fn visit_cells_intersecting_line(
        &self,
        p1: Point,
        p2: Point,
        visitor: &mut dyn FnMut(CoordT, CoordT) -> bool,
    ) {
        debug_assert!(self.bbox.contains(p1));
        debug_assert!(self.bbox.contains(p2));
        Self::rasterize_segment(p1, p2, self.bbox.min, self.resolution, visitor);
    }

    /// `visit_cells_intersecting_box(bbox, visitor)`.
    pub fn visit_cells_intersecting_box(
        &self,
        bbox: BoundingBox,
        visitor: &mut dyn FnMut(CoordT, CoordT) -> bool,
    ) {
        let mut bbox = bbox;
        bbox.min -= self.bbox.min;
        bbox.max -= self.bbox.min + Point::new(1, 1);
        // Get the cells of the end points.
        bbox.min.x /= self.resolution;
        bbox.min.y /= self.resolution;
        bbox.max.x /= self.resolution;
        bbox.max.y /= self.resolution;
        // Trim with the cells.
        bbox.min.x = bbox.min.x.max(0);
        bbox.min.y = bbox.min.y.max(0);
        bbox.max.x = bbox.max.x.min(self.cols as CoordT - 1);
        bbox.max.y = bbox.max.y.min(self.rows as CoordT - 1);
        let mut iy = bbox.min.y;
        while iy <= bbox.max.y {
            let mut ix = bbox.min.x;
            while ix <= bbox.max.x {
                if !visitor(iy, ix) {
                    return;
                }
                ix += 1;
            }
            iy += 1;
        }
    }

    /// `cell_data_range(row, col)`: the `(contour index, segment index)` pairs
    /// rasterized into that cell.
    pub fn cell_data_range(&self, row: CoordT, col: CoordT) -> &[(usize, usize)] {
        debug_assert!(row >= 0 && (row as usize) < self.rows);
        debug_assert!(col >= 0 && (col as usize) < self.cols);
        let cell = self.cells[row as usize * self.cols + col as usize];
        &self.cell_data[cell.begin..cell.end]
    }

    /// `segment(const std::pair<size_t, size_t>&)`.
    pub fn segment(&self, contour_and_segment_idx: (usize, usize)) -> (Point, Point) {
        let contour = &self.contours[contour_and_segment_idx.0];
        let iseg = contour_and_segment_idx.1;
        (contour.segment_start(iseg), contour.segment_end(iseg))
    }

    /// `line(const std::pair<size_t, size_t>&)`.
    pub fn line(&self, contour_and_segment_idx: (usize, usize)) -> Line {
        let (a, b) = self.segment(contour_and_segment_idx);
        Line::new(a, b)
    }

    fn cell_inside_or_crossing(&self, r: i64, c: i64) -> bool {
        if r < 0 || r as usize >= self.rows || c < 0 || c as usize >= self.cols {
            // The cell is outside the domain. Hoping that the contours were
            // correctly oriented, so there is a CCW outmost contour and the out of
            // domain cells are outside.
            return false;
        }
        let cell = self.cells[r as usize * self.cols + c as usize];
        (cell.begin < cell.end)
            || (!self.signed_distance_field.is_empty()
                && self.signed_distance_field[r as usize * (self.cols + 1) + c as usize] <= 0.0)
    }

    /// `calculate_sdf()`: fill in a rough signed distance field from the edge
    /// grid, used by [`Grid::signed_distance`] for distances outside of the
    /// search radius. Only call this for closed contours!
    pub fn calculate_sdf(&mut self) {
        // 1) Initialize a signum and an unsigned vector to a zero iso surface.
        let nrows = self.rows + 1;
        let ncols = self.cols + 1;
        // Unsigned vectors towards the closest point on the surface.
        let mut l = vec![f32::MAX; nrows * ncols * 2];
        // Bit 0 set - negative.
        // Bit 1 set - original value, the distance value shall not be changed by
        //             the Danielsson propagation.
        // Bit 2 set - signum not propagated yet.
        let mut signs = vec![4u8; nrows * ncols];
        // The SDF is initially filled with the unsigned DF.
        let search_radius = (self.resolution << 1) as f32;
        self.signed_distance_field.clear();
        self.signed_distance_field.resize(nrows * ncols, search_radius);
        // For each cell:
        for r in 0..self.rows {
            for c in 0..self.cols {
                let cell = self.cells[r * self.cols + c];
                // For each segment in the cell:
                for i in cell.begin..cell.end {
                    let contour = &self.contours[self.cell_data[i].0];
                    debug_assert!(contour.closed());
                    let ipt = self.cell_data[i].1;
                    // End points of the line segment.
                    let p1 = contour.segment_start(ipt);
                    let p2 = contour.segment_end(ipt);
                    // Segment vector.
                    let v_seg = p2 - p1;
                    let l2_seg = v_seg.x * v_seg.x + v_seg.y * v_seg.y;
                    // For each corner of this cell and its 1 ring neighbours:
                    for corner_y in -1i64..3 {
                        let corner_r = r as i64 + corner_y;
                        if corner_r < 0 || corner_r as usize >= nrows {
                            continue;
                        }
                        for corner_x in -1i64..3 {
                            let corner_c = c as i64 + corner_x;
                            if corner_c < 0 || corner_c as usize >= ncols {
                                continue;
                            }
                            let addr = corner_r as usize * ncols + corner_c as usize;
                            let pt = Point::new(
                                self.bbox.min.x + corner_c * self.resolution,
                                self.bbox.min.y + corner_r * self.resolution,
                            );
                            let v_pt = pt - p1;
                            // dot(p2 - p1, pt - p1)
                            let t_pt = v_seg.x * v_pt.x + v_seg.y * v_pt.y;
                            if t_pt < 0 {
                                // Closest to p1.
                                let dabs = ((v_pt.x * v_pt.x + v_pt.y * v_pt.y) as f64).sqrt();
                                if (dabs as f32) < self.signed_distance_field[addr] {
                                    // Previous point.
                                    let p0 = contour.segment_prev(ipt);
                                    let v_seg_prev = p1 - p0;
                                    let t2_pt = v_seg_prev.x * v_pt.x + v_seg_prev.y * v_pt.y;
                                    if t2_pt > 0 {
                                        // Inside the wedge between the previous and
                                        // the next segment. Set the signum depending
                                        // on whether the vertex is convex or reflex.
                                        let det = v_seg_prev.x * v_seg.y - v_seg_prev.y * v_seg.x;
                                        debug_assert!(det != 0);
                                        self.signed_distance_field[addr] = dabs as f32;
                                        // Fill in an unsigned vector towards the
                                        // zero iso surface.
                                        l[addr << 1] = v_pt.x.abs() as f32;
                                        l[(addr << 1) + 1] = v_pt.y.abs() as f32;
                                        signs[addr] = (if det < 0 { 1 } else { 0 }) | 2;
                                    }
                                }
                            } else if t_pt > l2_seg {
                                // Closest to p2. Then p2 is the starting point of
                                // another segment, which shall be discovered in the
                                // same cell.
                                continue;
                            } else {
                                // Closest to the segment.
                                let d_seg = v_seg.y * v_pt.x - v_seg.x * v_pt.y;
                                let d = d_seg as f64 / (l2_seg as f64).sqrt();
                                let dabs = d.abs();
                                if (dabs as f32) < self.signed_distance_field[addr] {
                                    self.signed_distance_field[addr] = dabs as f32;
                                    // Fill in an unsigned vector towards the zero
                                    // iso surface.
                                    let linv = d_seg as f32 / l2_seg as f32;
                                    l[addr << 1] = (v_seg.y as f32 * linv).abs();
                                    l[(addr << 1) + 1] = (v_seg.x as f32 * linv).abs();
                                    signs[addr] = (if d_seg < 0 { 1 } else { 0 }) | 2;
                                }
                            }
                        }
                    }
                }
            }
        }

        // 2) Propagate the signum.
        let propagate_signum = |signs: &mut Vec<u8>, addr: usize, other: usize| {
            if signs[addr] & 4 != 0 {
                let old_val = signs[other];
                if (old_val & 4) == 0 {
                    signs[addr] = old_val & 1;
                }
            }
        };
        // Top to bottom propagation.
        for r in 0..nrows {
            if r > 0 {
                for c in 0..ncols {
                    let addr = r * ncols + c;
                    propagate_signum(&mut signs, addr, addr - ncols);
                }
            }
            for c in 1..ncols {
                let addr = r * ncols + c;
                propagate_signum(&mut signs, addr, addr - 1);
            }
            for c in (0..ncols.saturating_sub(1)).rev() {
                let addr = r * ncols + c;
                propagate_signum(&mut signs, addr, addr + 1);
            }
        }
        // Bottom to top propagation.
        for r in (0..nrows.saturating_sub(1)).rev() {
            for c in 0..ncols {
                let addr = r * ncols + c;
                propagate_signum(&mut signs, addr, addr + ncols);
            }
            for c in 1..ncols {
                let addr = r * ncols + c;
                propagate_signum(&mut signs, addr, addr - 1);
            }
            for c in (0..ncols.saturating_sub(1)).rev() {
                let addr = r * ncols + c;
                propagate_signum(&mut signs, addr, addr + 1);
            }
        }

        // 3) Propagate the distance by the Danielsson chamfer metric.
        // `PropagateDanielssonSingleStep<INCX, INCY>` upstream. The unused
        // `PropagateDanielssonSingleVStep3` is not ported: upstream only calls it
        // from commented-out lines.
        let resolution = self.resolution as f32;
        let danielsson_step =
            |l: &mut Vec<f32>, signs: &[u8], addr: usize, addr2: usize, incx: f32, incy: f32| {
                if (signs[addr] & 2) == 0 {
                    let v0 = l[addr << 1];
                    let v1 = l[(addr << 1) + 1];
                    let ll = v0 * v0 + v1 * v1;
                    let w0 = l[addr2 << 1] + incx * resolution;
                    let w1 = l[(addr2 << 1) + 1] + incy * resolution;
                    let l2 = w0 * w0 + w1 * w1;
                    if l2 < ll {
                        l[addr << 1] = w0;
                        l[(addr << 1) + 1] = w1;
                    }
                }
            };
        // Top to bottom propagation.
        for r in 0..nrows {
            if r > 0 {
                for c in 0..ncols {
                    let addr = r * ncols + c;
                    danielsson_step(&mut l, &signs, addr, addr - ncols, 0.0, 1.0);
                }
            }
            for c in 1..ncols {
                let addr = r * ncols + c;
                danielsson_step(&mut l, &signs, addr, addr - 1, 1.0, 0.0);
            }
            for c in (0..ncols.saturating_sub(1)).rev() {
                let addr = r * ncols + c;
                danielsson_step(&mut l, &signs, addr, addr + 1, 1.0, 0.0);
            }
        }
        // Bottom to top propagation.
        for r in (0..nrows.saturating_sub(1)).rev() {
            for c in 0..ncols {
                let addr = r * ncols + c;
                danielsson_step(&mut l, &signs, addr, addr + ncols, 0.0, 1.0);
            }
            for c in 1..ncols {
                let addr = r * ncols + c;
                danielsson_step(&mut l, &signs, addr, addr - 1, 1.0, 0.0);
            }
            for c in (0..ncols.saturating_sub(1)).rev() {
                let addr = r * ncols + c;
                danielsson_step(&mut l, &signs, addr, addr + 1, 1.0, 0.0);
            }
        }

        // Update the signed distance field from the absolute vectors to the
        // iso-surface.
        for addr in 0..nrows * ncols {
            let v0 = l[addr << 1];
            let v1 = l[(addr << 1) + 1];
            let mut d = (v0 * v0 + v1 * v1).sqrt();
            if signs[addr] & 1 != 0 {
                d = -d;
            }
            self.signed_distance_field[addr] = d;
        }
    }

    /// `signed_distance_bilinear(const Point &pt)`: an estimate of the signed
    /// distance based on the `signed_distance_field` grid.
    pub fn signed_distance_bilinear(&self, pt: Point) -> f32 {
        let x = pt.x - self.bbox.min.x;
        let y = pt.y - self.bbox.min.y;
        let w = self.resolution * self.cols as CoordT;
        let h = self.resolution * self.rows as CoordT;
        let mut clamped = false;
        let mut xcl = x;
        let mut ycl = y;
        if x < 0 {
            xcl = 0;
            clamped = true;
        } else if x >= w {
            xcl = w - 1;
            clamped = true;
        }
        if y < 0 {
            ycl = 0;
            clamped = true;
        } else if y >= h {
            ycl = h - 1;
            clamped = true;
        }

        // Upstream writes `coord_t(floor(xcl / m_resolution))`: the division is
        // integer, so `floor` is applied to an already truncated value.
        let cell_c = xcl / self.resolution;
        let cell_r = ycl / self.resolution;
        let tx = (xcl - cell_c * self.resolution) as f32 / self.resolution as f32;
        let ty = (ycl - cell_r * self.resolution) as f32 / self.resolution as f32;
        let mut addr = cell_r as usize * (self.cols + 1) + cell_c as usize;
        let f00 = self.signed_distance_field[addr];
        let f01 = self.signed_distance_field[addr + 1];
        addr += self.cols + 1;
        let f10 = self.signed_distance_field[addr];
        let f11 = self.signed_distance_field[addr + 1];
        let f0 = (1.0 - tx) * f00 + tx * f01;
        let f1 = (1.0 - tx) * f10 + tx * f11;
        let mut f = (1.0 - ty) * f0 + ty * f1;

        if clamped {
            if f > 0.0 {
                if x < 0 {
                    f += -x as f32;
                } else if x >= w {
                    f += (x - w + 1) as f32;
                }
                if y < 0 {
                    f += -y as f32;
                } else if y >= h {
                    f += (y - h + 1) as f32;
                }
            } else {
                if x < 0 {
                    f -= -x as f32;
                } else if x >= w {
                    f -= (x - w + 1) as f32;
                }
                if y < 0 {
                    f -= -y as f32;
                } else if y >= h {
                    f -= (y - h + 1) as f32;
                }
            }
        }

        f
    }

    /// Clamp the search box around `pt` to the grid, returning the inclusive cell
    /// index range, or `None` if it does not overlap the grid. Shared by
    /// `closest_point_signed_distance` and `signed_distance_edges`, which build it
    /// identically.
    fn search_cell_range(&self, pt: Point, search_radius: CoordT) -> Option<(Point, Point)> {
        let mut min = Point::new(pt.x - self.bbox.min.x, pt.y - self.bbox.min.y);
        let mut max = min;
        // Upper boundary, round to grid and test validity.
        max.x += search_radius;
        max.y += search_radius;
        if max.x < 0 || max.y < 0 {
            return None;
        }
        max.x /= self.resolution;
        max.y /= self.resolution;
        if max.x as usize >= self.cols {
            max.x = self.cols as CoordT - 1;
        }
        if max.y as usize >= self.rows {
            max.y = self.rows as CoordT - 1;
        }
        // Lower boundary, round to grid and test validity.
        min.x -= search_radius;
        min.y -= search_radius;
        if min.x < 0 {
            min.x = 0;
        }
        if min.y < 0 {
            min.y = 0;
        }
        min.x /= self.resolution;
        min.y /= self.resolution;
        // Is the interval empty?
        if min.x > max.x || min.y > max.y {
            return None;
        }
        Some((min, max))
    }

    /// `closest_point_signed_distance(const Point &pt, coord_t search_radius)`.
    /// Only call this for closed contours!
    pub fn closest_point_signed_distance(&self, pt: Point, search_radius: CoordT) -> ClosestPointResult {
        let mut result = ClosestPointResult::default();
        let Some((min, max)) = self.search_cell_range(pt, search_radius) else {
            return result;
        };
        // Traverse all cells in the bounding box.
        let mut d_min = search_radius as f64;
        // Signum of the distance field at pt.
        let mut sign_min = 0i32;
        let mut l2_seg_min = 1.0f64;
        for r in min.y..=max.y {
            for c in min.x..=max.x {
                let cell = self.cells[r as usize * self.cols + c as usize];
                for i in cell.begin..cell.end {
                    let contour_idx = self.cell_data[i].0;
                    let contour = &self.contours[contour_idx];
                    debug_assert!(contour.closed());
                    let ipt = self.cell_data[i].1;
                    let p1 = contour.segment_start(ipt);
                    let p2 = contour.segment_end(ipt);
                    let v_seg = p2 - p1;
                    let v_pt = pt - p1;
                    // dot(p2 - p1, pt - p1)
                    let t_pt = v_seg.x * v_pt.x + v_seg.y * v_pt.y;
                    let l2_seg = v_seg.x * v_seg.x + v_seg.y * v_seg.y;
                    if t_pt < 0 {
                        // Closest to p1.
                        let dabs = ((v_pt.x * v_pt.x + v_pt.y * v_pt.y) as f64).sqrt();
                        if dabs < d_min {
                            let p0 = contour.segment_prev(ipt);
                            let v_seg_prev = p1 - p0;
                            let t2_pt = v_seg_prev.x * v_pt.x + v_seg_prev.y * v_pt.y;
                            if t2_pt > 0 {
                                // Inside the wedge between the previous and the
                                // next segment.
                                d_min = dabs;
                                // Set the signum depending on whether the vertex is
                                // convex or reflex.
                                let det = v_seg_prev.x * v_seg.y - v_seg_prev.y * v_seg.x;
                                debug_assert!(det != 0);
                                sign_min = if det > 0 { 1 } else { -1 };
                                result.contour_idx = contour_idx;
                                result.start_point_idx = ipt;
                                result.t = 0.0;
                            }
                        }
                    } else if t_pt > l2_seg {
                        // Closest to p2. Then p2 is the starting point of another
                        // segment, which shall be discovered in the same cell.
                        continue;
                    } else {
                        // Closest to the segment.
                        let d_seg = v_seg.y * v_pt.x - v_seg.x * v_pt.y;
                        let d = d_seg as f64 / (l2_seg as f64).sqrt();
                        let dabs = d.abs();
                        if dabs < d_min {
                            d_min = dabs;
                            sign_min = if d_seg < 0 {
                                -1
                            } else if d_seg == 0 {
                                0
                            } else {
                                1
                            };
                            l2_seg_min = l2_seg as f64;
                            result.contour_idx = contour_idx;
                            result.start_point_idx = ipt;
                            result.t = t_pt as f64;
                        }
                    }
                }
            }
        }
        if result.contour_idx != usize::MAX && d_min <= search_radius as f64 {
            result.distance = d_min * sign_min as f64;
            result.t /= l2_seg_min;
            debug_assert!(result.t >= 0.0 && result.t <= 1.0);
        } else {
            result = ClosestPointResult::default();
        }
        result
    }

    /// `signed_distance_edges(pt, search_radius, result_min_dist, pon_segment)`.
    /// Only call this for closed contours! Returns `(signed distance, on segment)`
    /// when an edge was found within the search radius.
    pub fn signed_distance_edges(&self, pt: Point, search_radius: CoordT) -> Option<(CoordF, bool)> {
        let (min, max) = self.search_cell_range(pt, search_radius)?;
        // Traverse all cells in the bounding box.
        let mut d_min = search_radius as f64;
        // Signum of the distance field at pt.
        let mut sign_min = 0i32;
        let mut on_segment = false;
        for r in min.y..=max.y {
            for c in min.x..=max.x {
                let cell = self.cells[r as usize * self.cols + c as usize];
                for i in cell.begin..cell.end {
                    let contour = &self.contours[self.cell_data[i].0];
                    debug_assert!(contour.closed());
                    let ipt = self.cell_data[i].1;
                    let p1 = contour.segment_start(ipt);
                    let p2 = contour.segment_end(ipt);
                    let v_seg = p2 - p1;
                    let v_pt = pt - p1;
                    let t_pt = v_seg.x * v_pt.x + v_seg.y * v_pt.y;
                    let l2_seg = v_seg.x * v_seg.x + v_seg.y * v_seg.y;
                    if t_pt < 0 {
                        // Closest to p1.
                        let dabs = ((v_pt.x * v_pt.x + v_pt.y * v_pt.y) as f64).sqrt();
                        if dabs < d_min {
                            let p0 = contour.segment_prev(ipt);
                            let v_seg_prev = p1 - p0;
                            let t2_pt = v_seg_prev.x * v_pt.x + v_seg_prev.y * v_pt.y;
                            if t2_pt > 0 {
                                d_min = dabs;
                                let det = v_seg_prev.x * v_seg.y - v_seg_prev.y * v_seg.x;
                                debug_assert!(det != 0);
                                sign_min = if det > 0 { 1 } else { -1 };
                                on_segment = false;
                            }
                        }
                    } else if t_pt > l2_seg {
                        continue;
                    } else {
                        let d_seg = v_seg.y * v_pt.x - v_seg.x * v_pt.y;
                        let d = d_seg as f64 / (l2_seg as f64).sqrt();
                        let dabs = d.abs();
                        if dabs < d_min {
                            d_min = dabs;
                            sign_min = if d_seg < 0 {
                                -1
                            } else if d_seg == 0 {
                                0
                            } else {
                                1
                            };
                            on_segment = true;
                        }
                    }
                }
            }
        }
        if d_min >= search_radius as f64 {
            return None;
        }
        Some((d_min * sign_min as f64, on_segment))
    }

    /// `signed_distance(pt, search_radius, result_min_dist)`: the signed distance
    /// to the contours within `search_radius`; if no edge is found there, an
    /// interpolated value from the signed distance field, if it exists. Only call
    /// this for closed contours!
    pub fn signed_distance(&self, pt: Point, search_radius: CoordT) -> Option<CoordF> {
        if let Some((d, _on_segment)) = self.signed_distance_edges(pt, search_radius) {
            return Some(d);
        }
        if self.signed_distance_field.is_empty() {
            return None;
        }
        Some(self.signed_distance_bilinear(pt) as CoordF)
    }

    /// `contours_simplified(coord_t offset, bool fill_holes)`: for supports, the
    /// contours enclosing the rasterized edges.
    pub fn contours_simplified(&self, offset: CoordT, fill_holes: bool) -> Polygons {
        debug_assert!((2 * offset).abs() < self.resolution);

        // 0) Prepare a binary grid.
        let cell_rows = self.rows + 2;
        let cell_cols = self.cols + 2;
        let mut cell_inside = vec![false; cell_rows * cell_cols];
        for r in 0..cell_rows {
            for c in 0..cell_cols {
                cell_inside[r * cell_cols + c] = self.cell_inside_or_crossing(r as i64 - 1, c as i64 - 1);
            }
        }
        // Fill in empty cells which have a left/right neighbour filled, or a
        // top/bottom neighbour filled.
        if fill_holes {
            let cell_inside2 = cell_inside.clone();
            for r in 1..cell_rows.saturating_sub(1) {
                for c in 1..cell_cols.saturating_sub(1) {
                    let addr = r * cell_cols + c;
                    if (cell_inside2[addr - 1] && cell_inside2[addr + 1])
                        || (cell_inside2[addr - cell_cols] && cell_inside2[addr + cell_cols])
                    {
                        cell_inside[addr] = true;
                    }
                }
            }
        }

        // 1) Collect the lines.
        let mut lines: Vec<Line> = Vec::new();
        let mut start_point_to_line_idx: HashMap<Point, Vec<usize>> = HashMap::new();
        for r in 0..=self.rows as CoordT {
            for c in 0..=self.cols as CoordT {
                let addr = (r as usize + 1) * cell_cols + c as usize + 1;
                let left = cell_inside[addr - 1];
                let top = cell_inside[addr - cell_cols];
                let current = cell_inside[addr];
                if left != current {
                    lines.push(if left {
                        Line::new(Point::new(c, r + 1), Point::new(c, r))
                    } else {
                        Line::new(Point::new(c, r), Point::new(c, r + 1))
                    });
                    start_point_to_line_idx
                        .entry(lines[lines.len() - 1].a)
                        .or_default()
                        .push(lines.len() - 1);
                }
                if top != current {
                    lines.push(if top {
                        Line::new(Point::new(c, r), Point::new(c + 1, r))
                    } else {
                        Line::new(Point::new(c + 1, r), Point::new(c, r))
                    });
                    start_point_to_line_idx
                        .entry(lines[lines.len() - 1].a)
                        .or_default()
                        .push(lines.len() - 1);
                }
            }
        }

        // 2) Chain the lines.
        let mut line_processed = vec![false; lines.len()];
        let mut out = Polygons::new();
        for i_candidate in 0..lines.len() {
            if line_processed[i_candidate] {
                continue;
            }
            let mut poly = Polygon::new();
            line_processed[i_candidate] = true;
            poly.points.push(lines[i_candidate].b);
            let mut i_line_current = i_candidate;
            loop {
                let empty = Vec::new();
                let range = start_point_to_line_idx
                    .get(&lines[i_line_current].b)
                    .unwrap_or(&empty);
                // The interval has to be non empty, there shall be at least one
                // line continuing the current one.
                debug_assert!(!range.is_empty());
                let mut i_next: Option<usize> = None;
                let mut closed = false;
                for &idx in range {
                    if idx == i_candidate {
                        // Closing the loop.
                        closed = true;
                        break;
                    }
                    if line_processed[idx] {
                        continue;
                    }
                    if i_next.is_none() {
                        i_next = Some(idx);
                    } else {
                        // This is a corner where two lines meet exactly. Pick the
                        // line which encloses the smallest angle with the current
                        // edge.
                        let v1 = lines[i_line_current].vector();
                        let v2 = lines[idx].vector();
                        let cross = v1.x * v2.y - v2.x * v1.y;
                        if cross > 0 {
                            // This has to be a convex right angle. There is no
                            // better next line.
                            i_next = Some(idx);
                            break;
                        }
                    }
                }
                if closed {
                    break;
                }
                let i_next = i_next.expect("contours_simplified: dangling chain");
                line_processed[i_next] = true;
                i_line_current = i_next;
                poly.points.push(lines[i_line_current].b);
            }
            out.push(poly);
        }

        // 3) Scale the polygons back into world, shrink slightly and remove
        //    collinear points.
        for poly in &mut out {
            for p in &mut poly.points {
                p.x *= self.resolution;
                p.y *= self.resolution;
                p.x += self.bbox.min.x;
                p.y += self.bbox.min.y;
            }
            // Shrink the contour slightly, so if the same contour gets discretized
            // and simplified again one gets the same result. Remove collinear
            // points.
            let n = poly.points.len();
            let mut pts = Points::with_capacity(n);
            for j in 0..n {
                let j0 = if j == 0 { n - 1 } else { j - 1 };
                let j2 = if j + 1 == n { 0 } else { j + 1 };
                let v = poly.points[j2] - poly.points[j0];
                if v.x != 0 && v.y != 0 {
                    // This is a corner point. Copy it to the output contour.
                    let mut p = poly.points[j];
                    p.y += if v.x < 0 { -offset } else { offset };
                    p.x += if v.y > 0 { -offset } else { offset };
                    pts.push(p);
                }
            }
            poly.points = pts;
        }
        out
    }

    /// `intersecting_edges()`: all pairs of intersecting edges in the grid.
    ///
    /// Upstream quirk, preserved: the `jfirst` flag chooses between two *identical*
    /// ternary branches, so the pair is always emitted as `(i, j)` in cell order.
    /// Pinned by `intersecting_edges_emits_pairs_in_cell_order`.
    pub fn intersecting_edges(&self) -> Vec<(ContourEdge, ContourEdge)> {
        let mut out: Vec<(ContourEdge, ContourEdge)> = Vec::new();
        // For each cell:
        for r in 0..self.rows {
            for c in 0..self.cols {
                let cell = self.cells[r * self.cols + c];
                // For each pair of segments in the cell:
                for i in cell.begin..cell.end {
                    let (icontour_idx, ipt) = self.cell_data[i];
                    let icontour = &self.contours[icontour_idx];
                    let ip1 = icontour.segment_start(ipt);
                    let ip2 = icontour.segment_end(ipt);
                    for j in i + 1..cell.end {
                        let (jcontour_idx, jpt) = self.cell_data[j];
                        let jcontour = &self.contours[jcontour_idx];
                        let jp1 = jcontour.segment_start(jpt);
                        let jp2 = jcontour.segment_end(jpt);
                        if icontour_idx == jcontour_idx
                            && (ipt == jcontour.segment_idx_next(jpt)
                                || jpt == icontour.segment_idx_next(ipt))
                        {
                            // Segments of the same contour share a common vertex.
                            continue;
                        }
                        if segments_intersect(ip1, ip2, jp1, jp2) {
                            out.push(((icontour_idx, ipt), (jcontour_idx, jpt)));
                        }
                    }
                }
            }
        }
        // Slic3r::sort_remove_duplicates(out)
        out.sort_unstable();
        out.dedup();
        out
    }

    /// `has_intersecting_edges()`.
    pub fn has_intersecting_edges(&self) -> bool {
        for r in 0..self.rows {
            for c in 0..self.cols {
                let cell = self.cells[r * self.cols + c];
                for i in cell.begin..cell.end {
                    let (icontour_idx, ipt) = self.cell_data[i];
                    let icontour = &self.contours[icontour_idx];
                    let ip1 = icontour.segment_start(ipt);
                    let ip2 = icontour.segment_end(ipt);
                    for j in i + 1..cell.end {
                        let (jcontour_idx, jpt) = self.cell_data[j];
                        let jcontour = &self.contours[jcontour_idx];
                        let jp1 = jcontour.segment_start(jpt);
                        let jp2 = jcontour.segment_end(jpt);
                        let shares_vertex = icontour_idx == jcontour_idx
                            && (ipt == jcontour.segment_idx_next(jpt)
                                || jpt == icontour.segment_idx_next(ipt));
                        if !shares_vertex && segments_intersect(ip1, ip2, jp1, jp2) {
                            return true;
                        }
                    }
                }
            }
        }
        false
    }
}

/// `Slic3r::intersecting_edges(const Polygons&)`: find all pairs of intersecting
/// edges in a set of polygons. The grid resolution is the average edge length.
pub fn intersecting_edges(polygons: &[Polygon]) -> Vec<(ContourEdge, ContourEdge)> {
    let mut len = 0.0f64;
    let mut cnt = 0usize;
    let mut bbox = BoundingBox::new();
    for poly in polygons {
        if poly.points.len() < 2 {
            continue;
        }
        for i in 0..poly.points.len() {
            bbox.merge(poly.points[i]);
            let j = if i == 0 { poly.points.len() - 1 } else { i - 1 };
            len += (poly.points[j] - poly.points[i]).to_vec2d().norm();
            cnt += 1;
        }
    }

    if cnt == 0 {
        return Vec::new();
    }
    len /= cnt as f64;
    bbox.offset(20.0);
    let mut grid = Grid::new();
    grid.set_bbox(bbox);
    grid.create_from_polygons(polygons, len as CoordT);
    grid.intersecting_edges()
}

/// A convenience wrapper for `Polylines`, mirroring `create(Polygons, Polylines, ...)`.
pub fn grid_from_polygons_and_polylines<'a>(
    polygons: &'a [Polygon],
    polylines: &'a [Polyline],
    resolution: CoordT,
) -> Grid<'a> {
    let mut grid = Grid::new();
    grid.create_from_polygons_and_polylines(polygons, polylines, resolution);
    grid
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::libslic3r::scaled;
    use crate::multipoint::MultiPoint;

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

    #[test]
    fn contour_segment_accessors() {
        let pts = square(10.0).points;
        let c = Contour::new(&pts, false);
        assert_eq!(c.num_segments(), 4);
        assert_eq!(c.segment_start(0), Point::new_scale(0.0, 0.0));
        assert_eq!(c.segment_end(3), Point::new_scale(0.0, 0.0));
        assert_eq!(c.segment_prev(0), Point::new_scale(0.0, 10.0));
        assert_eq!(c.segment_idx_prev(0), 3);
        assert_eq!(c.segment_idx_next(3), 0);
        assert_eq!(c.get_segments().len(), 4);

        let open = Contour::new(&pts, true);
        assert_eq!(open.num_segments(), 3);
        assert_eq!(open.get_segments().len(), 3);
    }

    #[test]
    fn grid_rasterizes_every_segment() {
        let polys = vec![square(10.0)];
        let mut grid = Grid::new();
        grid.create_from_polygons(&polys, scaled(1.0));
        assert_eq!(grid.contours().len(), 1);
        assert!(grid.rows() > 0 && grid.cols() > 0);
        // Every segment of the contour is registered at least once.
        let mut seen = [false; 4];
        for r in 0..grid.rows() as CoordT {
            for c in 0..grid.cols() as CoordT {
                for &(ci, si) in grid.cell_data_range(r, c) {
                    assert_eq!(ci, 0);
                    seen[si] = true;
                }
            }
        }
        assert!(seen.iter().all(|s| *s));
    }

    #[test]
    fn visit_cells_intersecting_line_walks_from_end_to_end() {
        let polys = vec![square(10.0)];
        let mut grid = Grid::new();
        grid.create_from_polygons(&polys, scaled(1.0));
        let mut visited: Vec<(CoordT, CoordT)> = Vec::new();
        grid.visit_cells_intersecting_line(
            Point::new_scale(0.5, 0.5),
            Point::new_scale(9.5, 9.5),
            &mut |r, c| {
                visited.push((r, c));
                true
            },
        );
        assert!(visited.len() > 5);
        // The walk is monotone and each step moves by one cell.
        for w in visited.windows(2) {
            let (dr, dc) = (w[1].0 - w[0].0, w[1].1 - w[0].1);
            assert!(dr >= 0 && dc >= 0 && dr + dc >= 1 && dr <= 1 && dc <= 1);
        }
    }

    #[test]
    fn visit_cells_intersecting_line_stops_when_the_visitor_says_so() {
        let polys = vec![square(10.0)];
        let mut grid = Grid::new();
        grid.create_from_polygons(&polys, scaled(1.0));
        let mut n = 0;
        grid.visit_cells_intersecting_line(
            Point::new_scale(0.5, 0.5),
            Point::new_scale(9.5, 9.5),
            &mut |_, _| {
                n += 1;
                n < 3
            },
        );
        assert_eq!(n, 3);
    }

    #[test]
    fn visit_cells_intersecting_box_covers_the_clamped_range() {
        let polys = vec![square(10.0)];
        let mut grid = Grid::new();
        grid.create_from_polygons(&polys, scaled(1.0));
        let mut cells: Vec<(CoordT, CoordT)> = Vec::new();
        // A box well outside the grid on one side is clamped, not skipped.
        let bbox = BoundingBox::from_min_max(Point::new_scale(-100.0, 0.0), Point::new_scale(2.0, 2.0));
        grid.visit_cells_intersecting_box(bbox, &mut |r, c| {
            cells.push((r, c));
            true
        });
        assert!(!cells.is_empty());
        assert!(cells
            .iter()
            .all(|(r, c)| *r >= 0 && *c >= 0 && (*r as usize) < grid.rows() && (*c as usize) < grid.cols()));
    }

    #[test]
    fn signed_distance_edges_is_negative_inside() {
        let polys = vec![square(10.0)];
        let mut grid = Grid::new();
        grid.create_from_polygons(&polys, scaled(1.0));
        // 1 mm inside the left edge of a CCW square: negative distance.
        let (d, on_segment) = grid
            .signed_distance_edges(Point::new_scale(1.0, 5.0), scaled(2.0))
            .expect("edge found");
        assert!(on_segment);
        assert!(d < 0.0, "d = {d}");
        assert!((d.abs() - scaled(1.0) as f64).abs() < 10.0);

        // 1 mm outside: positive distance.
        let (d, _) = grid
            .signed_distance_edges(Point::new_scale(-1.0, 5.0), scaled(2.0))
            .expect("edge found");
        assert!(d > 0.0, "d = {d}");

        // Far away: nothing within the search radius.
        assert!(grid
            .signed_distance_edges(Point::new_scale(5.0, 5.0), scaled(1.0))
            .is_none());
    }

    #[test]
    fn closest_point_signed_distance_names_the_edge() {
        let polys = vec![square(10.0)];
        let mut grid = Grid::new();
        grid.create_from_polygons(&polys, scaled(1.0));
        let r = grid.closest_point_signed_distance(Point::new_scale(5.0, 1.0), scaled(2.0));
        assert!(r.valid());
        assert_eq!(r.contour_idx, 0);
        // The bottom edge is segment 0 of the square.
        assert_eq!(r.start_point_idx, 0);
        assert!(r.t > 0.0 && r.t < 1.0);
        assert!(r.distance < 0.0);
        assert!((r.distance.abs() - scaled(1.0) as f64).abs() < 10.0);

        // Nothing within the radius.
        assert!(!grid
            .closest_point_signed_distance(Point::new_scale(5.0, 5.0), scaled(1.0))
            .valid());
    }

    #[test]
    fn signed_distance_falls_back_to_the_field() {
        let polys = vec![square(10.0)];
        let mut grid = Grid::new();
        grid.create_from_polygons(&polys, scaled(1.0));
        // Without the SDF, a point far from every edge has no answer.
        assert!(grid
            .signed_distance(Point::new_scale(5.0, 5.0), scaled(1.0))
            .is_none());
        grid.calculate_sdf();
        let d = grid
            .signed_distance(Point::new_scale(5.0, 5.0), scaled(1.0))
            .expect("sdf");
        assert!(d < 0.0, "the centre of the square is inside: {d}");
        let d = grid
            .signed_distance(Point::new_scale(-5.0, 5.0), scaled(1.0))
            .expect("sdf");
        assert!(d > 0.0, "outside the square: {d}");
    }

    #[test]
    fn has_intersecting_edges_finds_a_bow_tie() {
        let clean = vec![square(10.0)];
        let mut grid = Grid::new();
        grid.create_from_polygons(&clean, scaled(1.0));
        assert!(!grid.has_intersecting_edges());
        assert!(grid.intersecting_edges().is_empty());

        let bow = vec![Polygon::from_points(vec![
            Point::new_scale(0.0, 0.0),
            Point::new_scale(10.0, 10.0),
            Point::new_scale(10.0, 0.0),
            Point::new_scale(0.0, 10.0),
        ])];
        let mut grid = Grid::new();
        grid.create_from_polygons(&bow, scaled(1.0));
        assert!(grid.has_intersecting_edges());
    }

    #[test]
    fn intersecting_edges_emits_pairs_in_cell_order() {
        let bow = vec![Polygon::from_points(vec![
            Point::new_scale(0.0, 0.0),
            Point::new_scale(10.0, 10.0),
            Point::new_scale(10.0, 0.0),
            Point::new_scale(0.0, 10.0),
        ])];
        let edges = intersecting_edges(&bow);
        assert!(!edges.is_empty());
        // The pair is always (i, j) with i before j in the cell, never swapped.
        for ((ci, si), (cj, sj)) in &edges {
            assert_eq!(*ci, 0);
            assert_eq!(*cj, 0);
            assert!(si < sj, "{si} vs {sj}");
        }
        // The list is sorted and free of duplicates.
        let mut sorted = edges.clone();
        sorted.sort_unstable();
        sorted.dedup();
        assert_eq!(sorted, edges);
    }

    #[test]
    fn contours_simplified_encloses_the_rasterized_edges() {
        let polys = vec![square(10.0)];
        let mut grid = Grid::new();
        grid.create_from_polygons(&polys, scaled(1.0));
        let out = grid.contours_simplified(0, false);
        assert!(!out.is_empty());
        // The enclosing contour is at least as big as the source square.
        let bb = crate::polygon::get_extents_polygons(&out);
        assert!(bb.min.x <= 0 && bb.min.y <= 0);
        assert!(bb.max.x >= scaled(10.0) && bb.max.y >= scaled(10.0));
    }

    #[test]
    fn grid_from_expolygon_registers_contour_and_holes() {
        let mut hole = square_at(3.0, 3.0, 4.0);
        hole.make_clockwise();
        let ex = ExPolygon::from_contour_and_hole(square(10.0), hole);
        let mut grid = Grid::new();
        grid.create_from_expolygon(&ex, scaled(1.0));
        assert_eq!(grid.contours().len(), 2);

        let exs = vec![ex];
        let mut grid = Grid::new();
        grid.create_from_expolygons(&exs, scaled(1.0));
        assert_eq!(grid.contours().len(), 2);
    }

    #[test]
    fn grid_from_paths_closes_a_repeated_first_point() {
        let mut closed = square(10.0).points;
        closed.push(closed[0]);
        let paths = vec![closed];
        let mut grid = Grid::new();
        grid.create_from_paths(&paths, scaled(1.0), true);
        assert_eq!(grid.contours().len(), 1);
        assert!(grid.contours()[0].closed());
        assert_eq!(grid.contours()[0].num_segments(), 4);
    }

    #[test]
    fn grid_from_polygons_and_polylines_orders_polylines_first() {
        let polys = vec![square(10.0)];
        let plines = vec![Polyline::from_points(vec![
            Point::new_scale(20.0, 0.0),
            Point::new_scale(30.0, 0.0),
        ])];
        let grid = grid_from_polygons_and_polylines(&polys, &plines, scaled(1.0));
        assert_eq!(grid.contours().len(), 2);
        assert!(grid.contours()[0].open());
        assert!(grid.contours()[1].closed());
    }
}
