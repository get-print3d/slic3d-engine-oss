//! Port of libslic3r/Geometry/Voronoi.{hpp,cpp} and
//! libslic3r/Geometry/VoronoiUtils.{hpp,cpp} (OrcaSlicer v2.3.2),
//! restricted to what `Arachne` needs.
//!
//! Upstream builds the diagram with `boost::polygon::construct_voronoi`. This
//! crate uses the `boostvoronoi` crate, a Rust port of the same
//! boost::polygon sweepline, so the diagram itself has the same topology,
//! ordering and `source_index` numbering (site events are numbered per input
//! geometry, in input order, exactly like boost).
//!
//! Structural differences from upstream, all forced by the substitute library:
//!
//! * boost hands out `const vertex_type *` / `const edge_type *` / `const
//!   cell_type *`; `boostvoronoi` uses index newtypes into three `Vec`s. This
//!   module therefore exposes plain `usize` ids ([`EdgeIdx`], [`VertexIdx`],
//!   [`CellIdx`]) and puts the navigation on [`VoronoiDiagram`] rather than on
//!   the elements. `edge->vertex1()` is `twin->vertex0()` in both libraries.
//! * boost's `edge.is_infinite()` means "one of the two vertices is missing";
//!   `boostvoronoi` spells the same thing `edge_is_infinite`. Kept.
//! * The input coordinate type is `i64` here (`coord_t`), matching upstream's
//!   `coord_t` after OrcaSlicer widened it; `boostvoronoi` supports `i64` input
//!   with `f64` output, same as upstream's `voronoi_diagram<double>`.
//!
//! Not ported, with reasons:
//!
//! * `VoronoiDiagram::detect_known_issues`, `try_to_repair_degenerated_voronoi_diagram`
//!   and `try_to_repair_degenerated_voronoi_diagram_by_rotation` (the
//!   `IssueType` / `State` machinery and `copy_to_local`). The repair pass
//!   rebuilds the diagram on a rotated copy of the input when boost produces a
//!   degenerate diagram, and its planarity check goes through
//!   `VoronoiUtilsCgal`, which needs CGAL. [`VoronoiDiagram::state`] therefore
//!   always reports [`VoronoiState::Unknown`], which is what upstream also
//!   reports when repairs are disabled.
//! * `libslic3r/Geometry/VoronoiUtilsCgal.{hpp,cpp}`
//!   (`is_voronoi_diagram_planar_intersection`, `is_voronoi_diagram_planar_angle`)
//!   -- CGAL-only, used exclusively from the repair pass and from
//!   `ARACHNE_DEBUG` assertions.
//! * `VoronoiUtils::make_rotated_vertex` -- only used by the rotation repair.
//! * `Geometry/VoronoiOffset` and `Geometry/VoronoiVisualUtils` -- not on the
//!   Arachne path (see the note in `geometry/mod.rs`).

use boostvoronoi::diagram as bvd;
use boostvoronoi::geometry as bvg;
use boostvoronoi::prelude::Builder;

use crate::libslic3r::{CoordT, SlicingError, PI};
use crate::line::{line_alg, Line};
use crate::point::{perp, Point, Points, Vec2d, Vec2i64};

/// Index of a Voronoi edge (`const VD::edge_type *` upstream).
pub type EdgeIdx = usize;
/// Index of a Voronoi vertex (`const VD::vertex_type *` upstream).
pub type VertexIdx = usize;
/// Index of a Voronoi cell (`const VD::cell_type *` upstream).
pub type CellIdx = usize;

/// `VoronoiDiagram::State`. Only `Unknown` is ever produced here; see the module
/// docs on the repair pass.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VoronoiState {
    RepairNotNeeded,
    RepairSuccessful,
    RepairUnsuccessful,
    Unknown,
}

/// `Slic3r::Geometry::VoronoiDiagram`.
pub struct VoronoiDiagram {
    diagram: bvd::Diagram,
    state: VoronoiState,
}

impl VoronoiDiagram {
    /// `VoronoiDiagram::construct_voronoi(segment_begin, segment_end)` for a
    /// segment-only input, the only form Arachne uses.
    ///
    /// `try_to_repair_if_needed` is not implemented; see the module docs.
    pub fn from_segments<S: VoronoiSegment>(segments: &[S]) -> Result<Self, SlicingError> {
        let lines: Vec<bvg::Line<i64>> = segments
            .iter()
            .map(|s| {
                let a = s.seg_from();
                let b = s.seg_to();
                bvg::Line::new(bvg::Point { x: a.x, y: a.y }, bvg::Point { x: b.x, y: b.y })
            })
            .collect();
        let diagram = Builder::<i64>::default()
            .with_segments(lines.iter())
            .map_err(|e| SlicingError::runtime(format!("Voronoi construction failed: {e}")))?
            .build()
            .map_err(|e| SlicingError::runtime(format!("Voronoi construction failed: {e}")))?;
        Ok(VoronoiDiagram {
            diagram,
            state: VoronoiState::Unknown,
        })
    }

    /// `VoronoiDiagram::get_state()`.
    #[inline]
    pub fn state(&self) -> VoronoiState {
        self.state
    }

    /// `VoronoiDiagram::is_valid()`.
    #[inline]
    pub fn is_valid(&self) -> bool {
        self.state != VoronoiState::RepairUnsuccessful
    }

    #[inline]
    pub fn num_cells(&self) -> usize {
        self.diagram.num_cells()
    }

    #[inline]
    pub fn num_edges(&self) -> usize {
        self.diagram.num_edges()
    }

    #[inline]
    pub fn num_vertices(&self) -> usize {
        self.diagram.num_vertices()
    }

    /// `cell.incident_edge()`.
    #[inline]
    pub fn cell_incident_edge(&self, cell: CellIdx) -> Option<EdgeIdx> {
        self.diagram.cells()[cell].get_incident_edge().map(|e| e.usize())
    }

    /// `cell.contains_point()`.
    #[inline]
    pub fn cell_contains_point(&self, cell: CellIdx) -> bool {
        self.diagram.cells()[cell].contains_point()
    }

    /// `cell.contains_segment()`.
    #[inline]
    pub fn cell_contains_segment(&self, cell: CellIdx) -> bool {
        self.diagram.cells()[cell].contains_segment()
    }

    /// `cell.source_index()`: the index of the input geometry this cell came
    /// from.
    #[inline]
    pub fn cell_source_index(&self, cell: CellIdx) -> usize {
        self.diagram.cells()[cell].source_index().usize()
    }

    /// `cell.source_category()`.
    #[inline]
    pub fn cell_source_category(&self, cell: CellIdx) -> bvd::SourceCategory {
        self.diagram.cells()[cell].source_category()
    }

    /// `edge->cell()`.
    #[inline]
    pub fn edge_cell(&self, edge: EdgeIdx) -> CellIdx {
        self.diagram.edges()[edge]
            .cell()
            .expect("Voronoi edge without a cell")
            .usize()
    }

    /// `edge->twin()`.
    #[inline]
    pub fn edge_twin(&self, edge: EdgeIdx) -> EdgeIdx {
        self.diagram.edges()[edge]
            .twin()
            .expect("Voronoi edge without a twin")
            .usize()
    }

    /// `edge->next()`: the CCW next edge around the cell.
    #[inline]
    pub fn edge_next(&self, edge: EdgeIdx) -> EdgeIdx {
        self.diagram.edges()[edge]
            .next()
            .expect("Voronoi edge without a next")
            .usize()
    }

    /// `edge->prev()`.
    #[inline]
    pub fn edge_prev(&self, edge: EdgeIdx) -> EdgeIdx {
        self.diagram.edges()[edge]
            .prev()
            .expect("Voronoi edge without a prev")
            .usize()
    }

    /// `edge->vertex0()`.
    #[inline]
    pub fn edge_vertex0(&self, edge: EdgeIdx) -> Option<VertexIdx> {
        self.diagram.edges()[edge].vertex0().map(|v| v.usize())
    }

    /// `edge->vertex1()`, i.e. `edge->twin()->vertex0()`.
    #[inline]
    pub fn edge_vertex1(&self, edge: EdgeIdx) -> Option<VertexIdx> {
        self.diagram.edges()[edge]
            .twin()
            .ok()
            .and_then(|t| self.diagram.edges()[t.usize()].vertex0())
            .map(|v| v.usize())
    }

    /// `edge->is_infinite()`: one of the two endpoints is missing.
    #[inline]
    pub fn edge_is_infinite(&self, edge: EdgeIdx) -> bool {
        self.edge_vertex0(edge).is_none() || self.edge_vertex1(edge).is_none()
    }

    /// `edge->is_finite()`.
    #[inline]
    pub fn edge_is_finite(&self, edge: EdgeIdx) -> bool {
        !self.edge_is_infinite(edge)
    }

    /// `edge->is_primary()`.
    #[inline]
    pub fn edge_is_primary(&self, edge: EdgeIdx) -> bool {
        self.diagram.edges()[edge].is_primary()
    }

    /// `edge->is_secondary()`.
    #[inline]
    pub fn edge_is_secondary(&self, edge: EdgeIdx) -> bool {
        self.diagram.edges()[edge].is_secondary()
    }

    /// `vertex.x()` / `vertex.y()`.
    #[inline]
    pub fn vertex_xy(&self, vertex: VertexIdx) -> (f64, f64) {
        let v = &self.diagram.vertices()[vertex];
        (v.x(), v.y())
    }

    /// `VoronoiUtils::to_point(vertex)`, rounded to the nearest integer.
    #[inline]
    pub fn vertex_to_point(&self, vertex: VertexIdx) -> Vec2i64 {
        let (x, y) = self.vertex_xy(vertex);
        debug_assert!(x.is_finite() && y.is_finite());
        debug_assert!(is_in_range_i64(x) && is_in_range_i64(y));
        Vec2i64::new(x.round() as i64, y.round() as i64)
    }

    /// `VoronoiUtils::to_point(edge->vertex0())` as a `Point`.
    #[inline]
    pub fn edge_point0(&self, edge: EdgeIdx) -> Point {
        let v = self
            .edge_vertex0(edge)
            .expect("infinite Voronoi edge has no vertex0");
        let p = self.vertex_to_point(v);
        Point::new(p.x, p.y)
    }

    /// `VoronoiUtils::to_point(edge->vertex1())` as a `Point`.
    #[inline]
    pub fn edge_point1(&self, edge: EdgeIdx) -> Point {
        let v = self
            .edge_vertex1(edge)
            .expect("infinite Voronoi edge has no vertex1");
        let p = self.vertex_to_point(v);
        Point::new(p.x, p.y)
    }

    /// `VoronoiUtils::is_finite(vertex)`.
    #[inline]
    pub fn vertex_is_finite(&self, vertex: VertexIdx) -> bool {
        let (x, y) = self.vertex_xy(vertex);
        x.is_finite() && y.is_finite()
    }

    /// `VoronoiUtils::is_in_range<coord_t>(vertex)`.
    #[inline]
    pub fn vertex_is_in_range(&self, vertex: VertexIdx) -> bool {
        let (x, y) = self.vertex_xy(vertex);
        x.is_finite() && y.is_finite() && is_in_range_i64(x) && is_in_range_i64(y)
    }

    /// `VoronoiUtils::is_in_range<coord_t>(edge)`.
    pub fn edge_is_in_range(&self, edge: EdgeIdx) -> bool {
        match (self.edge_vertex0(edge), self.edge_vertex1(edge)) {
            (Some(v0), Some(v1)) => self.vertex_is_in_range(v0) && self.vertex_is_in_range(v1),
            _ => false,
        }
    }
}

/// `Geometry::is_point_inside_polygon_corner(a, b, c, query_point)`
/// (libslic3r/Geometry.cpp), adapted upstream from CuraEngine
/// `LinearAlg2D::isInsideCorner`.
///
/// The corner is `a -> b -> c` taken in the polygon's own (counter-clockwise for
/// contours) order, with `b` the common vertex.
///
/// This deliberately duplicates the free function of the same name in
/// `geometry/mod.rs`: that one is a different, simpler predicate which answers
/// "inside the corner" incorrectly for a convex corner of a counter-clockwise
/// contour -- for the corner (0,10) -> (0,0) -> (10,0) it reports the interior
/// point (5,5) as outside -- and `compute_point_cell_range` cannot use it
/// without dropping every point cell. Pinned by
/// `point_inside_corner_matches_the_upstream_predicate` below. Fixing
/// `geometry::is_point_inside_polygon_corner` belongs to that module's owner;
/// once it matches upstream this copy should go away.
fn is_point_inside_polygon_corner(a: Point, b: Point, c: Point, query_point: Point) -> bool {
    // Shift all points to have their base in vertex b, then normalize so that we
    // work with vectors whose endpoints lie on the unit circle.
    let ba = Vec2d::new((a.x - b.x) as f64, (a.y - b.y) as f64).normalized();
    let bc = Vec2d::new((c.x - b.x) as f64, (c.y - b.y) as f64).normalized();
    let bq = Vec2d::new((query_point.x - b.x) as f64, (query_point.y - b.y) as f64).normalized();

    // A normal of bq pointing to the left of bq.
    let bq_left_normal = perp(bq);

    let proj_a_on_bq_normal = ba.dot(bq_left_normal);
    let proj_c_on_bq_normal = bc.dot(bq_left_normal);
    if (proj_a_on_bq_normal > 0. && proj_c_on_bq_normal <= 0.)
        || (proj_a_on_bq_normal <= 0. && proj_c_on_bq_normal > 0.)
    {
        // q is between a and c, or lies on one of ba / bc. Given the CCW order
        // of the contour and of the corner abc, that means q is inside.
        proj_a_on_bq_normal > 0.
    } else {
        // q is not between a and c, but can still be inside the corner.
        let proj_a_on_bq = ba.dot(bq);
        let proj_c_on_bq = bc.dot(bq);
        // proj_a_on_bq_normal > 0 means q is on the right of ba, < 0 on its
        // left; proj_c_on_bq < proj_a_on_bq means q is on the right of the
        // bisector of the oriented angle abc.
        (proj_a_on_bq_normal > 0. && proj_c_on_bq < proj_a_on_bq)
            || (proj_a_on_bq_normal <= 0. && proj_c_on_bq >= proj_a_on_bq)
    }
}

/// `VoronoiUtils::is_in_range<T>(double value)` for `T = coord_t = int64_t`.
#[inline]
pub fn is_in_range_i64(value: f64) -> bool {
    (i64::MIN as f64) <= value && value <= (i64::MAX as f64)
}

// ---------------------------------------------------------------------------
// Source geometry
// ---------------------------------------------------------------------------

/// A segment of the Voronoi input, i.e. upstream's `segment_traits<Segment>`.
pub trait VoronoiSegment: Copy {
    /// `boost::polygon::segment_traits<Segment>::get(s, LOW)`.
    fn seg_from(&self) -> Point;
    /// `boost::polygon::segment_traits<Segment>::get(s, HIGH)`.
    fn seg_to(&self) -> Point;
}

/// A Voronoi input segment that also knows the polygon corners at its two
/// endpoints.
///
/// Upstream reaches these through `Arachne::PolygonsPointIndex::prev()/next()`
/// inside `VoronoiUtils::compute_point_cell_range`; the only instantiation of
/// that function is over `PolygonsSegmentIndex`, so the corner lookup is modelled
/// as this extra trait rather than as another type parameter.
pub trait VoronoiCornerSegment: VoronoiSegment {
    /// `(prev vertex, this segment's start, this segment's end)`.
    fn corner_at_start(&self) -> (Point, Point, Point);
    /// `(this segment's start, this segment's end, next vertex)`.
    fn corner_at_end(&self) -> (Point, Point, Point);
}

impl VoronoiSegment for Line {
    #[inline]
    fn seg_from(&self) -> Point {
        self.a
    }
    #[inline]
    fn seg_to(&self) -> Point {
        self.b
    }
}

impl VoronoiSegment for (Point, Point) {
    #[inline]
    fn seg_from(&self) -> Point {
        self.0
    }
    #[inline]
    fn seg_to(&self) -> Point {
        self.1
    }
}

// ---------------------------------------------------------------------------
// VoronoiUtils
// ---------------------------------------------------------------------------

/// `VoronoiUtils::get_source_segment(cell, segment_begin, segment_end)`.
pub fn get_source_segment<S: VoronoiSegment>(
    vd: &VoronoiDiagram,
    cell: CellIdx,
    segments: &[S],
) -> Result<S, SlicingError> {
    if !vd.cell_contains_segment(cell) {
        return Err(SlicingError::InvalidArgument(
            "Voronoi cell doesn't contain a source segment!".to_string(),
        ));
    }
    let idx = vd.cell_source_index(cell);
    if idx >= segments.len() {
        return Err(SlicingError::InvalidArgument(
            "Voronoi cell source index is out of range!".to_string(),
        ));
    }
    Ok(segments[idx])
}

/// `VoronoiUtils::get_source_point(cell, segment_begin, segment_end)`.
pub fn get_source_point<S: VoronoiSegment>(
    vd: &VoronoiDiagram,
    cell: CellIdx,
    segments: &[S],
) -> Result<Point, SlicingError> {
    if !vd.cell_contains_point(cell) {
        return Err(SlicingError::InvalidArgument(
            "Voronoi cell doesn't contain a source point!".to_string(),
        ));
    }
    let idx = vd.cell_source_index(cell);
    match vd.cell_source_category(cell) {
        bvd::SourceCategory::SegmentStart => {
            debug_assert!(idx < segments.len());
            Ok(segments[idx].seg_from())
        }
        bvd::SourceCategory::SegmentEnd => {
            debug_assert!(idx < segments.len());
            Ok(segments[idx].seg_to())
        }
        bvd::SourceCategory::SinglePoint => Err(SlicingError::runtime(
            "Voronoi diagram is always constructed using segments, so cell.source_category() shouldn't be SOURCE_CATEGORY_SINGLE_POINT!",
        )),
        bvd::SourceCategory::Segment => Err(SlicingError::InvalidArgument(
            "Function get_source_point() should only be called on point cells!".to_string(),
        )),
    }
}

/// `VoronoiUtils::get_source_point_index(cell, segment_begin, segment_end)`,
/// returning the polygon corner around the source point rather than an index.
///
/// Upstream returns an `Arachne::PolygonsPointIndex` and the single caller
/// immediately reads `prev().p()`, `p()` and `next().p()` off it.
pub fn get_source_point_corner<S: VoronoiCornerSegment>(
    vd: &VoronoiDiagram,
    cell: CellIdx,
    segments: &[S],
) -> Result<(Point, Point, Point), SlicingError> {
    if !vd.cell_contains_point(cell) {
        return Err(SlicingError::InvalidArgument(
            "Voronoi cell doesn't contain a source point!".to_string(),
        ));
    }
    let idx = vd.cell_source_index(cell);
    match vd.cell_source_category(cell) {
        bvd::SourceCategory::SegmentStart => {
            debug_assert!(idx < segments.len());
            Ok(segments[idx].corner_at_start())
        }
        bvd::SourceCategory::SegmentEnd => {
            debug_assert!(idx < segments.len());
            Ok(segments[idx].corner_at_end())
        }
        bvd::SourceCategory::SinglePoint => Err(SlicingError::runtime(
            "Voronoi diagram is always constructed using segments, so cell.source_category() shouldn't be SOURCE_CATEGORY_SINGLE_POINT!",
        )),
        bvd::SourceCategory::Segment => Err(SlicingError::InvalidArgument(
            "Function get_source_point_index() should only be called on point cells!".to_string(),
        )),
    }
}

/// `Geometry::SegmentCellRange<PT>`: the trapezoid Voronoi cell around a
/// segment.
#[derive(Clone, Copy, Debug)]
pub struct SegmentCellRange {
    /// The start point of the source segment of this cell.
    pub source_segment_start_point: Point,
    /// The end point of the source segment of this cell.
    pub source_segment_end_point: Point,
    /// The edge where the loop around the cell starts.
    pub edge_begin: Option<EdgeIdx>,
    /// The edge where the loop around the cell ends.
    pub edge_end: Option<EdgeIdx>,
}

impl SegmentCellRange {
    pub fn is_valid(&self) -> bool {
        self.edge_begin.is_some() && self.edge_end.is_some() && self.edge_begin != self.edge_end
    }
}

/// `Geometry::PointCellRange<PT>`: the triangular Voronoi cell around a corner.
#[derive(Clone, Copy, Debug)]
pub struct PointCellRange {
    /// The source point of this cell.
    pub source_point: Point,
    pub edge_begin: Option<EdgeIdx>,
    pub edge_end: Option<EdgeIdx>,
}

impl PointCellRange {
    pub fn is_valid(&self) -> bool {
        self.edge_begin.is_some() && self.edge_end.is_some() && self.edge_begin != self.edge_end
    }
}

/// `VoronoiUtils::compute_segment_cell_range(cell, segment_begin, segment_end)`.
///
/// Note the deliberate swap in the constructor call upstream:
/// `SegmentCellRange cell_range(to, from)`, so
/// `source_segment_start_point` is the source segment's *end* point. Arachne
/// walks the cell from the segment's `to` back to its `from`.
pub fn compute_segment_cell_range<S: VoronoiSegment>(
    vd: &VoronoiDiagram,
    cell: CellIdx,
    segments: &[S],
) -> Result<SegmentCellRange, SlicingError> {
    let source_segment = get_source_segment(vd, cell, segments)?;
    let from = source_segment.seg_from();
    let to = source_segment.seg_to();

    let mut cell_range = SegmentCellRange {
        source_segment_start_point: to,
        source_segment_end_point: from,
        edge_begin: None,
        edge_end: None,
    };

    // Find the starting and the ending edge.
    // FIXME (upstream): ensure that there is no infinite edge between
    // edge_begin and edge_end.
    let mut seen_possible_start = false;
    let mut after_start = false;
    let mut ending_edge_is_set_before_start = false;
    let incident = vd.cell_incident_edge(cell).expect("cell without incident edge");
    let mut edge = incident;
    loop {
        if !vd.edge_is_infinite(edge) {
            let v0 = vd.edge_point0(edge);
            let v1 = vd.edge_point1(edge);
            debug_assert!(v0 != to || v1 != from);

            if v0 == to && !after_start {
                // Use the last edge which starts in source_segment.to
                cell_range.edge_begin = Some(edge);
                seen_possible_start = true;
            } else if seen_possible_start {
                after_start = true;
            }

            if v1 == from && (cell_range.edge_end.is_none() || ending_edge_is_set_before_start) {
                ending_edge_is_set_before_start = !after_start;
                cell_range.edge_end = Some(edge);
            }
        }
        edge = vd.edge_next(edge);
        if edge == incident {
            break;
        }
    }

    Ok(cell_range)
}

/// `VoronoiUtils::compute_point_cell_range(cell, segment_begin, segment_end)`.
///
/// Returns a range without `edge_begin`/`edge_end` for cells outside the input
/// polygons; the caller skips those.
pub fn compute_point_cell_range<S: VoronoiCornerSegment>(
    vd: &VoronoiDiagram,
    cell: CellIdx,
    segments: &[S],
) -> Result<PointCellRange, SlicingError> {
    let source_point = get_source_point(vd, cell, segments)?;
    let mut cell_range = PointCellRange {
        source_point,
        edge_begin: None,
        edge_end: None,
    };

    let incident = vd.cell_incident_edge(cell).expect("cell without incident edge");
    if vd.edge_is_infinite(incident) || !vd.edge_is_in_range(incident) {
        // Ignore infinite edges, they only occur outside the polygon; and ignore
        // edges whose endpoints don't fit into coord_t, which are definitely
        // outside the polygon too.
        return Ok(cell_range);
    }

    let (corner_prev, corner_pt, corner_next) = get_source_point_corner(vd, cell, segments)?;
    let edge_v0 = vd.edge_point0(incident);
    let edge_v1 = vd.edge_point1(incident);
    let edge_query_point = if edge_v0 == source_point { edge_v1 } else { edge_v0 };

    // Check if the edge has another endpoint inside the corner of the polygon.
    if !is_point_inside_polygon_corner(corner_prev, corner_pt, corner_next, edge_query_point) {
        // The whole cell is outside the polygons; ignore it.
        return Ok(cell_range);
    }

    let mut edge = incident;
    loop {
        // Upstream asserts the edge is finite here and then dereferences
        // `edge->vertex1()` unconditionally, which is a null dereference in a
        // release build whenever that assert would have fired. Skipping such an
        // edge is the benign reading of the same code.
        if !vd.edge_is_finite(edge) {
            edge = vd.edge_next(edge);
            if edge == incident {
                break;
            }
            continue;
        }
        if vd.edge_point1(edge) == source_point {
            cell_range.edge_begin = Some(vd.edge_next(edge));
            cell_range.edge_end = Some(edge);
        } else {
            // FIXME (upstream): with Arachne we don't support polygons with
            // collinear edges, because those need secondary edges handled.
            debug_assert!(
                vd.edge_point0(edge) == source_point || vd.edge_is_primary(edge),
                "Point cells must end in the point! They cannot cross the point with an edge, because collinear edges are not allowed in the input."
            );
        }
        edge = vd.edge_next(edge);
        if edge == incident {
            break;
        }
    }

    Ok(cell_range)
}

/// `VoronoiUtils::discretize_parabola(source_point, source_segment, start, end,
/// approximate_step_size, transitioning_angle)`.
///
/// `approximate_step_size` is measured parallel to `source_segment`, not along
/// the parabola.
///
/// Upstream quirk preserved: the "marking bound" is `atan(transitioning_angle *
/// 0.5)` -- the tangent of half the *angle value*, not `tan` of a half angle, so
/// the two extra marking vertices land where upstream puts them and nowhere
/// else. `discretize` in `SkeletalTrapezoidation` uses a different (and more
/// conventional) `0.5 / tan((pi - angle) * 0.5)` for the straight case.
pub fn discretize_parabola<S: VoronoiSegment>(
    source_point: Point,
    source_segment: &S,
    start: Point,
    end: Point,
    approximate_step_size: CoordT,
    transitioning_angle: f32,
) -> Points {
    let mut discretized: Points = Points::new();
    // x is the distance of a point projected on the segment ab; xx is that
    // projected point.
    let a = source_segment.seg_from();
    let b = source_segment.seg_to();
    let ab = b - a;
    let as_ = start - a;
    let ae = end - a;
    let ab_size = ab.norm() as CoordT;
    let sx = dot_i64(as_, ab) / ab_size;
    let ex = dot_i64(ae, ab) / ab_size;
    let sxex = ex - sx;

    let ap = source_point - a;
    let px = dot_i64(ap, ab) / ab_size;

    let pxx = line_alg::distance_to_infinite_squared_with_closest(a, b, source_point).1;
    let ppxx = pxx - source_point;
    let d = ppxx.norm() as CoordT;

    if d == 0 {
        discretized.push(start);
        discretized.push(end);
        return discretized;
    }

    let rot: Vec2d = perp(ppxx.as_vec2crd()).cast::<f64>().normalized();
    let rot_cos_theta = rot.x;
    let rot_sin_theta = rot.y;

    let marking_bound = f64::atan(transitioning_angle as f64 * 0.5);
    let mut msx = (-marking_bound * d as f64) as i64; // projected marking_start
    let mut mex = (marking_bound * d as f64) as i64; // projected marking_end

    let marking_start_end_h = msx * msx / (2 * d) + d / 2;
    let mut marking_start =
        Point::new(msx, marking_start_end_h).rotated_cs(rot_cos_theta, rot_sin_theta) + pxx;
    let mut marking_end = Point::new(mex, marking_start_end_h).rotated_cs(rot_cos_theta, rot_sin_theta) + pxx;
    let dir: i64 = if sx > ex { -1 } else { 1 };
    if dir < 0 {
        std::mem::swap(&mut marking_start, &mut marking_end);
        std::mem::swap(&mut msx, &mut mex);
    }

    let mut add_marking_start = msx * dir > (sx - px) * dir && msx * dir < (ex - px) * dir;
    let mut add_marking_end = mex * dir > (sx - px) * dir && mex * dir < (ex - px) * dir;

    let apex = Point::new(0, d / 2).rotated_cs(rot_cos_theta, rot_sin_theta) + pxx;
    let mut add_apex = (sx - px) * dir < 0 && (ex - px) * dir > 0;

    debug_assert!(!add_marking_start || !add_marking_end || add_apex);

    let step_count = (((ex - sx).abs() as f64) / approximate_step_size as f64).round() as i64;
    discretized.push(start);
    for step in 1..step_count {
        let x = sx + sxex * step / step_count - px;
        let y = x * x / (2 * d) + d / 2;

        if add_marking_start && msx * dir < x * dir {
            discretized.push(marking_start);
            add_marking_start = false;
        }

        if add_apex && x * dir > 0 {
            discretized.push(apex);
            add_apex = false; // only add the apex once
        }

        if add_marking_end && mex * dir < x * dir {
            discretized.push(marking_end);
            add_marking_end = false;
        }

        let result = Point::new(x, y).rotated_cs(rot_cos_theta, rot_sin_theta) + pxx;
        discretized.push(result);
    }

    if add_apex {
        discretized.push(apex);
    }
    if add_marking_end {
        discretized.push(marking_end);
    }
    discretized.push(end);
    discretized
}

/// `M_PI` re-export for the callers that need upstream's exact constant.
pub const VORONOI_PI: f64 = PI;

#[inline]
fn dot_i64(a: Point, b: Point) -> i64 {
    a.x * b.x + a.y * b.y
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::libslic3r::scaled;

    fn square_segments(size_mm: f64) -> Vec<(Point, Point)> {
        let s = size_mm;
        let pts = [(0., 0.), (s, 0.), (s, s), (0., s)];
        (0..4)
            .map(|i| {
                let a = pts[i];
                let b = pts[(i + 1) % 4];
                (Point::new_scale(a.0, a.1), Point::new_scale(b.0, b.1))
            })
            .collect()
    }

    /// Ported from tests/libslic3r/test_voronoi.cpp, "Voronoi diagram for a
    /// square" style cases: the diagram of a closed square has one cell per
    /// input site (4 segments + 4 endpoints) and its finite vertices sit on the
    /// diagonals.
    #[test]
    fn voronoi_of_a_square_has_a_cell_per_site() {
        let segs = square_segments(20.);
        let vd = VoronoiDiagram::from_segments(&segs).unwrap();
        // boost::polygon creates one cell per segment plus one per endpoint.
        assert_eq!(vd.num_cells(), 8);
        assert!(vd.num_edges() > 0);
        assert!(vd.num_vertices() > 0);
    }

    #[test]
    fn every_edge_has_a_twin_and_a_next_forming_a_cell_loop() {
        let segs = square_segments(20.);
        let vd = VoronoiDiagram::from_segments(&segs).unwrap();
        for cell in 0..vd.num_cells() {
            let Some(incident) = vd.cell_incident_edge(cell) else {
                continue;
            };
            let mut edge = incident;
            let mut guard = 0;
            loop {
                assert_eq!(vd.edge_cell(edge), cell);
                assert_eq!(vd.edge_twin(vd.edge_twin(edge)), edge);
                edge = vd.edge_next(edge);
                guard += 1;
                assert!(guard < 10_000, "cell loop did not terminate");
                if edge == incident {
                    break;
                }
            }
        }
    }

    #[test]
    fn source_index_maps_cells_back_to_input_segments() {
        let segs = square_segments(20.);
        let vd = VoronoiDiagram::from_segments(&segs).unwrap();
        let mut seen_segment_cells = vec![false; segs.len()];
        for cell in 0..vd.num_cells() {
            let idx = vd.cell_source_index(cell);
            assert!(idx < segs.len());
            if vd.cell_contains_segment(cell) {
                seen_segment_cells[idx] = true;
                let s = get_source_segment(&vd, cell, &segs).unwrap();
                assert_eq!(s.seg_from(), segs[idx].0);
                assert_eq!(s.seg_to(), segs[idx].1);
            } else {
                let p = get_source_point(&vd, cell, &segs).unwrap();
                assert!(p == segs[idx].0 || p == segs[idx].1);
            }
        }
        assert!(seen_segment_cells.iter().all(|s| *s));
    }

    #[test]
    fn interior_voronoi_vertices_of_a_square_lie_on_the_centre() {
        // For a 20 mm square, the medial axis is the pair of diagonals meeting
        // in the middle, so the centre point must be a Voronoi vertex.
        let segs = square_segments(20.);
        let vd = VoronoiDiagram::from_segments(&segs).unwrap();
        let centre = Point::new_scale(10., 10.);
        let found = (0..vd.num_vertices()).any(|v| {
            let p = vd.vertex_to_point(v);
            (p.x - centre.x).abs() < 100 && (p.y - centre.y).abs() < 100
        });
        assert!(found, "expected a Voronoi vertex at the square's centre");
    }

    fn segments_of(pts: &[(i64, i64)]) -> Vec<(Point, Point)> {
        (0..pts.len())
            .map(|i| {
                let a = pts[i];
                let b = pts[(i + 1) % pts.len()];
                (Point::new(a.0, a.1), Point::new(b.0, b.1))
            })
            .collect()
    }

    fn every_cell_loop_closes(vd: &VoronoiDiagram) {
        for cell in 0..vd.num_cells() {
            let Some(incident) = vd.cell_incident_edge(cell) else {
                continue;
            };
            let mut edge = incident;
            let mut guard = 0;
            loop {
                assert_eq!(vd.edge_twin(vd.edge_twin(edge)), edge);
                edge = vd.edge_next(edge);
                guard += 1;
                assert!(guard <= vd.num_edges(), "cell {cell} loop did not close");
                if edge == incident {
                    break;
                }
            }
        }
    }

    /// Ported from tests/libslic3r/test_voronoi.cpp, "Duplicate Voronoi
    /// vertices". Upstream's only live requirements are that the polygon has a
    /// positive area and no intersecting edges; its `has_duplicate_vertices`
    /// check is commented out because boost does produce duplicates here. What
    /// carries over is that the diagram is built at all and stays navigable.
    #[test]
    fn duplicate_voronoi_vertices_polygon_still_builds_a_navigable_diagram() {
        let segs = segments_of(&[
            (25_000_000, 25_000_000),
            (-25_000_000, 25_000_000),
            (-25_000_000, -25_000_000),
            (146_872, -25_000_000),
            (9_912_498, -25_000_000),
            (25_000_000, -25_000_000),
            (25_000_000, -8_056_252),
            (25_000_000, -146_873),
            (25_000_000, 10_790_627),
        ]);
        let vd = VoronoiDiagram::from_segments(&segs).unwrap();
        assert_eq!(vd.num_cells(), 2 * segs.len());
        every_cell_loop_closes(&vd);
    }

    /// Ported from tests/libslic3r/test_voronoi.cpp, "Intersecting Voronoi
    /// edges". Upstream's `has_intersecting_edges` requirement is commented out
    /// (boost really does emit intersecting edges for this input, which is what
    /// the diagram repair pass exists for), so only the construction is checked.
    #[test]
    fn intersecting_voronoi_edges_polygon_still_builds_a_navigable_diagram() {
        let segs = segments_of(&[
            (25_000_000, 25_000_000),
            (-25_000_000, 25_000_000),
            (-25_000_000, -25_000_000),
            (146_872, -25_000_000),
            (25_000_000, -25_000_000),
            (25_000_000, -146_873),
        ]);
        let vd = VoronoiDiagram::from_segments(&segs).unwrap();
        assert_eq!(vd.num_cells(), 2 * segs.len());
        every_cell_loop_closes(&vd);
    }

    #[test]
    fn get_source_segment_rejects_point_cells() {
        let segs = square_segments(20.);
        let vd = VoronoiDiagram::from_segments(&segs).unwrap();
        let point_cell = (0..vd.num_cells()).find(|c| vd.cell_contains_point(*c)).unwrap();
        assert!(get_source_segment(&vd, point_cell, &segs).is_err());
        let seg_cell = (0..vd.num_cells())
            .find(|c| vd.cell_contains_segment(*c))
            .unwrap();
        assert!(get_source_point(&vd, seg_cell, &segs).is_err());
    }

    #[test]
    fn discretize_parabola_starts_and_ends_at_the_given_points() {
        // A point 5 mm above the middle of a 20 mm long segment: the medial axis
        // between them is a parabola.
        let seg = (Point::new_scale(0., 0.), Point::new_scale(20., 0.));
        let focus = Point::new_scale(10., 5.);
        let start = Point::new_scale(4., 2.);
        let end = Point::new_scale(16., 2.);
        let pts = discretize_parabola(focus, &seg, start, end, scaled(0.8), std::f32::consts::FRAC_PI_3);
        assert_eq!(pts[0], start);
        assert_eq!(*pts.last().unwrap(), end);
        // The step size is 0.8 mm over 12 mm, so we expect on the order of 15
        // vertices plus the apex and markings.
        assert!(pts.len() >= 10, "got {} points", pts.len());
        // All discretized points must be at least roughly equidistant from the
        // focus and the segment: that is what makes it the medial axis.
        for p in &pts[1..pts.len() - 1] {
            let d_focus = (*p - focus).norm();
            let d_seg = p.y as f64;
            assert!(
                (d_focus - d_seg).abs() < scaled(0.2) as f64,
                "point {p:?} is not on the parabola: {d_focus} vs {d_seg}"
            );
        }
    }

    #[test]
    fn point_inside_corner_matches_the_upstream_predicate() {
        // A convex corner of a counter-clockwise square: prev (0,10),
        // vertex (0,0), next (10,0). The material is the first quadrant.
        let a = Point::new_scale(0., 10.);
        let b = Point::new_scale(0., 0.);
        let c = Point::new_scale(10., 0.);
        assert!(is_point_inside_polygon_corner(a, b, c, Point::new_scale(5., 5.)));
        assert!(is_point_inside_polygon_corner(a, b, c, Point::new_scale(1., 9.)));
        assert!(!is_point_inside_polygon_corner(
            a,
            b,
            c,
            Point::new_scale(-5., 5.)
        ));
        assert!(!is_point_inside_polygon_corner(
            a,
            b,
            c,
            Point::new_scale(5., -5.)
        ));
        assert!(!is_point_inside_polygon_corner(
            a,
            b,
            c,
            Point::new_scale(-5., -5.)
        ));

        // Taking the same corner the other way round makes it reflex, so the
        // interior is everything except the first quadrant.
        assert!(!is_point_inside_polygon_corner(c, b, a, Point::new_scale(5., 5.)));
        assert!(is_point_inside_polygon_corner(c, b, a, Point::new_scale(-5., 5.)));
        assert!(is_point_inside_polygon_corner(
            c,
            b,
            a,
            Point::new_scale(-5., -5.)
        ));
    }

    #[test]
    fn discretize_parabola_degenerates_to_a_segment_when_the_focus_is_on_the_line() {
        let seg = (Point::new_scale(0., 0.), Point::new_scale(20., 0.));
        let focus = Point::new_scale(10., 0.);
        let start = Point::new_scale(4., 0.);
        let end = Point::new_scale(16., 0.);
        let pts = discretize_parabola(focus, &seg, start, end, scaled(0.8), 1.0);
        assert_eq!(pts, vec![start, end]);
    }
}
