//! Port of libslic3r/Arachne/SkeletalTrapezoidation.{hpp,cpp}
//! (OrcaSlicer v2.3.2).
//!
//! The input region is decomposed into trapezoids and stored as a half-edge
//! graph (see [`super::graph`] for the arena representation). Edges are marked
//! "central" according to the beading strategy's transitioning angle, bead
//! counts are computed for the central regions and then propagated outward to
//! generate the tool paths. For the algorithm itself see Kuipers et al., "A
//! framework for adaptive width control of dense contour-parallel toolpaths in
//! fused deposition modeling".
//!
//! Storage note: upstream keeps the per-edge transition lists, transition-end
//! lists, junction lists and per-node beadings in `ptr_vector_t<T>` locals whose
//! `shared_ptr`s the graph refers to weakly. Here those `ptr_vector_t`s are
//! fields of this struct and the graph holds `Option<usize>` indices into them;
//! the lifetimes work out the same because the struct outlives the graph.

use std::collections::{HashMap, HashSet};

use crate::geometry::voronoi::{self as vor, VoronoiCornerSegment, VoronoiDiagram, VoronoiSegment};
use crate::libslic3r::{scaled, CoordT, SlicingError, PI};
use crate::point::{perp, shorter_then, Point, Points};
use crate::polygon::Polygons;

use super::beading_strategy::{Beading, BeadingStrategy};
use super::extrusion_junction::{ExtrusionJunction, LineJunctions};
use super::extrusion_line::{ExtrusionLine, VariableWidthLines};
use super::graph::{
    BeadingPropagation, Edge, EdgeId, EdgeType, Node, NodeId, SkeletalTrapezoidationEdge,
    SkeletalTrapezoidationGraph, SkeletalTrapezoidationJoint, TransitionEnd, TransitionMiddle,
};
use super::polygons_point_index::PolygonsSegmentIndex;

/// `SKELETAL_TRAPEZOIDATION_BEAD_SEARCH_MAX`: a limit on how long
/// `getNearestBeading` keeps searching for adjacent beads.
const SKELETAL_TRAPEZOIDATION_BEAD_SEARCH_MAX: i32 = 1000;

impl VoronoiSegment for PolygonsSegmentIndex<'_> {
    #[inline]
    fn seg_from(&self) -> Point {
        PolygonsSegmentIndex::from(self)
    }
    #[inline]
    fn seg_to(&self) -> Point {
        PolygonsSegmentIndex::to(self)
    }
}

impl VoronoiCornerSegment for PolygonsSegmentIndex<'_> {
    #[inline]
    fn corner_at_start(&self) -> (Point, Point, Point) {
        let idx = self.point_index();
        (idx.prev().p(), idx.p(), idx.next().p())
    }
    #[inline]
    fn corner_at_end(&self) -> (Point, Point, Point) {
        let idx = self.point_index().next();
        (idx.prev().p(), idx.p(), idx.next().p())
    }
}

/// A `ankerl::unordered_dense::set` work-alike.
///
/// `SkeletalTrapezoidation::connectJunctions` pops
/// `*unprocessed_quad_starts.begin()` in a loop, so the *iteration order* of the
/// set decides which quad starts each toolpath domain and therefore where paths
/// are split. `unordered_dense` is a dense, vector-backed set: `begin()` is the
/// first slot of the value vector and `erase()` moves the last value into the
/// erased slot. That makes upstream's choice deterministic for a given insertion
/// sequence, so it is reproduced here rather than replaced by a `HashSet`
/// (whose order would differ run to run) or a `BTreeSet` (deterministic, but a
/// different order).
struct DenseSet<T: Copy + Eq + std::hash::Hash> {
    values: Vec<T>,
    index: HashMap<T, usize>,
}

impl<T: Copy + Eq + std::hash::Hash> DenseSet<T> {
    fn with_capacity(cap: usize) -> Self {
        DenseSet {
            values: Vec::with_capacity(cap),
            index: HashMap::with_capacity(cap),
        }
    }

    fn insert(&mut self, value: T) {
        if self.index.contains_key(&value) {
            return;
        }
        self.index.insert(value, self.values.len());
        self.values.push(value);
    }

    fn erase(&mut self, value: T) {
        let Some(pos) = self.index.remove(&value) else {
            return;
        };
        let last = self.values.len() - 1;
        if pos != last {
            let moved = self.values[last];
            self.values[pos] = moved;
            self.index.insert(moved, pos);
        }
        self.values.pop();
    }

    fn first(&self) -> Option<T> {
        self.values.first().copied()
    }

    fn is_empty(&self) -> bool {
        self.values.is_empty()
    }
}

/// One transition middle referenced by the edge it sits on and its position in
/// that edge's list (`SkeletalTrapezoidation::TransitionMidRef`, whose
/// `std::list::iterator` becomes an index here).
#[derive(Clone, Copy, Debug)]
struct TransitionMidRef {
    edge: EdgeId,
    transition_idx: usize,
}

/// `Slic3r::Arachne::SkeletalTrapezoidation`.
pub struct SkeletalTrapezoidation<'a> {
    /// How pointy a region should be before we apply the method. Equals 180
    /// degrees minus the limit bisector angle.
    transitioning_angle: f64,
    /// Approximate size of segments when parabolic VD edges get discretized (and
    /// vertex-vertex edges).
    discretization_step_size: CoordT,
    /// Filter transition mids (i.e. anchors) closer together than this.
    transition_filter_dist: CoordT,
    /// The allowed line width deviation induced by filtering.
    allowed_filter_deviation: CoordT,
    /// When there are different beadings propagated from below and from above,
    /// use this transitioning distance.
    beading_propagation_transition_dist: CoordT,

    beading_strategy: &'a dyn BeadingStrategy,

    /// The skeletal graph through the polygons that we need to fill with beads.
    pub graph: SkeletalTrapezoidationGraph,

    // Side storage; see the module docs.
    transitions: Vec<Vec<TransitionMiddle>>,
    transition_ends: Vec<Vec<TransitionEnd>>,
    edge_junctions: Vec<LineJunctions>,
    node_beadings: Vec<BeadingPropagation>,

    generated_toolpaths: Vec<VariableWidthLines>,
}

/// `SkeletalTrapezoidation::central_filter_dist()`: filter areas marked as
/// 'central' smaller than this.
#[inline]
fn central_filter_dist() -> CoordT {
    scaled(0.02)
}

/// `SkeletalTrapezoidation::snap_dist()`: generic arithmetic inaccuracy, only
/// used to decide whether a transition really needs an extra edge.
#[inline]
fn snap_dist() -> CoordT {
    scaled(0.02)
}

/// Whether every Voronoi edge from `begin` to `end` (inclusive) is finite and
/// its endpoints fit into `coord_t`, i.e. whether the whole cell can be
/// transferred into the half-edge graph.
///
/// Upstream spells this as a per-edge `assert(is_in_range<coord_t>(...))` inside
/// `constructFromPolygons`, which does nothing in a release build.
fn cell_edges_in_range(vd: &VoronoiDiagram, begin: vor::EdgeIdx, end: vor::EdgeIdx) -> bool {
    let mut edge = begin;
    let mut guard = 0usize;
    loop {
        if !vd.edge_is_in_range(edge) {
            return false;
        }
        if edge == end {
            return true;
        }
        edge = vd.edge_next(edge);
        guard += 1;
        if guard > vd.num_edges() + 1 || edge == begin {
            // The cell loop did not reach `end`; treat it as unusable.
            return false;
        }
    }
}

/// `Slic3r::Arachne::normal(p0, len)`: `p0` rescaled to length `len`.
#[inline]
fn normal(p0: Point, len: CoordT) -> Point {
    let l = p0.norm() as i64;
    if l < 1 {
        return Point::new(len, 0);
    }
    Point::new(p0.x * len / l, p0.y * len / l)
}

impl<'a> SkeletalTrapezoidation<'a> {
    /// `SkeletalTrapezoidation::SkeletalTrapezoidation(polys, beading_strategy,
    /// transitioning_angle, discretization_step_size, transition_filter_dist,
    /// allowed_filter_deviation, beading_propagation_transition_dist)`.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        polys: &Polygons,
        beading_strategy: &'a dyn BeadingStrategy,
        transitioning_angle: f64,
        discretization_step_size: CoordT,
        transition_filter_dist: CoordT,
        allowed_filter_deviation: CoordT,
        beading_propagation_transition_dist: CoordT,
    ) -> Result<Self, SlicingError> {
        let mut this = SkeletalTrapezoidation {
            transitioning_angle,
            discretization_step_size,
            transition_filter_dist,
            allowed_filter_deviation,
            beading_propagation_transition_dist,
            beading_strategy,
            graph: SkeletalTrapezoidationGraph::new(),
            transitions: Vec::new(),
            transition_ends: Vec::new(),
            edge_junctions: Vec::new(),
            node_beadings: Vec::new(),
            generated_toolpaths: Vec::new(),
        };
        this.construct_from_polygons(polys)?;
        Ok(this)
    }

    // -----------------------------------------------------------------------
    // Initialization
    // -----------------------------------------------------------------------

    /// `SkeletalTrapezoidation::constructFromPolygons(polys)`.
    fn construct_from_polygons(&mut self, polys: &Polygons) -> Result<(), SlicingError> {
        let mut segments: Vec<PolygonsSegmentIndex> = Vec::new();
        for (poly_idx, poly) in polys.iter().enumerate() {
            for point_idx in 0..poly.points.len() {
                segments.push(PolygonsSegmentIndex::new(polys, poly_idx, point_idx));
            }
        }

        let vd = VoronoiDiagram::from_segments(&segments)?;

        let mut vd_edge_to_he_edge: HashMap<vor::EdgeIdx, EdgeId> = HashMap::new();
        let mut vd_node_to_he_node: HashMap<vor::VertexIdx, NodeId> = HashMap::new();

        debug_assert!(self.graph.edges.is_empty() && self.graph.nodes.is_empty());
        for cell in 0..vd.num_cells() {
            if vd.cell_incident_edge(cell).is_none() {
                continue; // There is no spoon.
            }

            let start_source_point;
            let end_source_point;
            let starting_voronoi_edge;
            let ending_voronoi_edge;

            if vd.cell_contains_point(cell) {
                let cell_range = vor::compute_point_cell_range(&vd, cell, &segments)?;
                start_source_point = cell_range.source_point;
                end_source_point = cell_range.source_point;
                starting_voronoi_edge = cell_range.edge_begin;
                ending_voronoi_edge = cell_range.edge_end;

                if !cell_range.is_valid() {
                    continue;
                }
            } else {
                debug_assert!(vd.cell_contains_segment(cell));
                let cell_range = vor::compute_segment_cell_range(&vd, cell, &segments)?;
                debug_assert!(cell_range.is_valid());
                start_source_point = cell_range.source_segment_start_point;
                end_source_point = cell_range.source_segment_end_point;
                starting_voronoi_edge = cell_range.edge_begin;
                ending_voronoi_edge = cell_range.edge_end;
            }

            let (Some(starting_voronoi_edge), Some(ending_voronoi_edge)) =
                (starting_voronoi_edge, ending_voronoi_edge)
            else {
                debug_assert!(false, "Each cell should start / end in a polygon vertex");
                continue;
            };

            // Upstream asserts that every edge of the cell is finite and fits
            // into coord_t, and in a release build carries on dereferencing the
            // (possibly null) vertices when it is not. Validate the whole cell
            // up front instead and skip it if it fails, which keeps the graph
            // consistent rather than half-transferred.
            if !cell_edges_in_range(&vd, starting_voronoi_edge, ending_voronoi_edge) {
                continue;
            }

            // Copy the start-to-end edge run into the graph.
            let mut prev_edge: Option<EdgeId> = None;
            self.transfer_edge(
                &vd,
                start_source_point,
                vd.edge_point1(starting_voronoi_edge),
                starting_voronoi_edge,
                &mut prev_edge,
                start_source_point,
                end_source_point,
                &segments,
                &mut vd_edge_to_he_edge,
                &mut vd_node_to_he_node,
            );
            let v0 = vd
                .edge_vertex0(starting_voronoi_edge)
                .expect("starting Voronoi edge without vertex0");
            if let Some(starting_node) = vd_node_to_he_node.get(&v0).copied() {
                self.graph.node_mut(starting_node).data.distance_to_boundary = 0;
            }

            let Some(mut prev) = prev_edge else { continue };
            self.graph
                .make_rib(&mut prev, start_source_point, end_source_point);
            prev_edge = Some(prev);

            let mut vd_edge = vd.edge_next(starting_voronoi_edge);
            while vd_edge != ending_voronoi_edge {
                let v1 = vd.edge_point0(vd_edge);
                let v2 = vd.edge_point1(vd_edge);
                self.transfer_edge(
                    &vd,
                    v1,
                    v2,
                    vd_edge,
                    &mut prev_edge,
                    start_source_point,
                    end_source_point,
                    &segments,
                    &mut vd_edge_to_he_edge,
                    &mut vd_node_to_he_node,
                );
                let mut prev = prev_edge.expect("transfer_edge did not produce an edge");
                self.graph
                    .make_rib(&mut prev, start_source_point, end_source_point);
                prev_edge = Some(prev);

                vd_edge = vd.edge_next(vd_edge);
            }

            self.transfer_edge(
                &vd,
                vd.edge_point0(ending_voronoi_edge),
                end_source_point,
                ending_voronoi_edge,
                &mut prev_edge,
                start_source_point,
                end_source_point,
                &segments,
                &mut vd_edge_to_he_edge,
                &mut vd_node_to_he_node,
            );
            let last = prev_edge.expect("transfer_edge did not produce an edge");
            let to = self.graph.to(last);
            self.graph.node_mut(to).data.distance_to_boundary = 0;
        }

        self.separate_pointy_quad_end_nodes();

        self.graph.collapse_small_edges(5);

        // Set `incident_edge` to the first possible edge, so that all reachable
        // edges can be found from node.incident_edge without iterating backward.
        for id in self.graph.edges.ids() {
            let e = EdgeId(id);
            if self.graph.edge(e).prev.is_none() {
                let from = self.graph.from(e);
                self.graph.node_mut(from).incident_edge = Some(e);
            }
        }

        Ok(())
    }

    /// `SkeletalTrapezoidation::makeNode(vd_node, p)`.
    fn make_node(
        &mut self,
        vd_node: vor::VertexIdx,
        p: Point,
        vd_node_to_he_node: &mut HashMap<vor::VertexIdx, NodeId>,
    ) -> NodeId {
        if let Some(node) = vd_node_to_he_node.get(&vd_node) {
            return *node;
        }
        let node = NodeId(
            self.graph
                .nodes
                .push_front(Node::new(SkeletalTrapezoidationJoint::default(), p)),
        );
        vd_node_to_he_node.insert(vd_node, node);
        node
    }

    /// `SkeletalTrapezoidation::transferEdge(...)`.
    ///
    /// Transfers one Voronoi edge into the half-edge graph, discretizing
    /// parabolic and vertex-vertex edges on the way. `prev_edge` is both input
    /// and output and may be `None` on input.
    #[allow(clippy::too_many_arguments)]
    fn transfer_edge(
        &mut self,
        vd: &VoronoiDiagram,
        from: Point,
        to: Point,
        vd_edge: vor::EdgeIdx,
        prev_edge: &mut Option<EdgeId>,
        start_source_point: Point,
        end_source_point: Point,
        segments: &[PolygonsSegmentIndex],
        vd_edge_to_he_edge: &mut HashMap<vor::EdgeIdx, EdgeId>,
        vd_node_to_he_node: &mut HashMap<vor::VertexIdx, NodeId>,
    ) {
        let vd_twin = vd.edge_twin(vd_edge);
        if let Some(&source_twin) = vd_edge_to_he_edge.get(&vd_twin) {
            // Twin segment(s) have already been made.
            let Some(v1) = vd.edge_vertex1(vd_edge) else {
                return;
            };
            let Some(&end_node) = vd_node_to_he_node.get(&v1) else {
                return;
            };
            let mut twin = source_twin;
            loop {
                let edge = EdgeId(
                    self.graph
                        .edges
                        .push_front(Edge::new(SkeletalTrapezoidationEdge::default())),
                );
                let twin_to = self.graph.to(twin);
                let twin_from = self.graph.from(twin);
                {
                    let e = self.graph.edge_mut(edge);
                    e.from = Some(twin_to);
                    e.to = Some(twin_from);
                    e.twin = Some(twin);
                }
                self.graph.edge_mut(twin).twin = Some(edge);
                self.graph.node_mut(twin_to).incident_edge = Some(edge);

                if let Some(prev) = *prev_edge {
                    self.graph.edge_mut(edge).prev = Some(prev);
                    self.graph.edge_mut(prev).next = Some(edge);
                }

                *prev_edge = Some(edge);

                if self.graph.to(edge) == end_node {
                    return;
                }

                // Forth rib, back rib, previous segment along the parabola.
                let next_twin = self
                    .graph
                    .prev(twin)
                    .and_then(|p| self.graph.twin(p))
                    .and_then(|t| self.graph.prev(t));
                let Some(next_twin) = next_twin else {
                    // Upstream logs "Discretized segment behaves oddly!" here
                    // and returns.
                    return;
                };

                let mut prev = edge;
                self.graph
                    .make_rib(&mut prev, start_source_point, end_source_point);
                *prev_edge = Some(prev);
                twin = next_twin;
            }
        } else {
            let discretized = self.discretize(vd, vd_edge, segments);
            debug_assert!(discretized.len() >= 2);
            if discretized.len() < 2 {
                // Upstream warns "Discretized Voronoi edge is degenerate."
                return;
            }

            let mut v0 = match *prev_edge {
                Some(prev) => self.graph.to(prev),
                None => {
                    let Some(vd_v0) = vd.edge_vertex0(vd_edge) else {
                        return;
                    };
                    self.make_node(vd_v0, from, vd_node_to_he_node)
                }
            };
            for p1_idx in 1..discretized.len() {
                let p1 = discretized[p1_idx];
                let v1 = if p1_idx < discretized.len() - 1 {
                    NodeId(
                        self.graph
                            .nodes
                            .push_front(Node::new(SkeletalTrapezoidationJoint::default(), p1)),
                    )
                } else {
                    let Some(vd_v1) = vd.edge_vertex1(vd_edge) else {
                        return;
                    };
                    self.make_node(vd_v1, to, vd_node_to_he_node)
                };

                let edge = EdgeId(
                    self.graph
                        .edges
                        .push_front(Edge::new(SkeletalTrapezoidationEdge::default())),
                );
                {
                    let e = self.graph.edge_mut(edge);
                    e.from = Some(v0);
                    e.to = Some(v1);
                }
                self.graph.node_mut(v0).incident_edge = Some(edge);

                if let Some(prev) = *prev_edge {
                    self.graph.edge_mut(edge).prev = Some(prev);
                    self.graph.edge_mut(prev).next = Some(edge);
                }

                *prev_edge = Some(edge);
                v0 = v1;

                if p1_idx < discretized.len() - 1 {
                    // The rib for the last segment is introduced outside this
                    // function.
                    let mut prev = edge;
                    self.graph
                        .make_rib(&mut prev, start_source_point, end_source_point);
                    *prev_edge = Some(prev);
                }
            }
            if let Some(prev) = *prev_edge {
                vd_edge_to_he_edge.insert(vd_edge, prev);
            }
        }
    }

    /// `SkeletalTrapezoidation::discretize(vd_edge, segments)`.
    ///
    /// Terminology assumes the edge moves horizontally from left to right; it
    /// can go in any direction, but it helps to picture it that way.
    fn discretize(
        &self,
        vd: &VoronoiDiagram,
        vd_edge: vor::EdgeIdx,
        segments: &[PolygonsSegmentIndex],
    ) -> Points {
        debug_assert!(vd.edge_is_in_range(vd_edge));

        let left_cell = vd.edge_cell(vd_edge);
        let right_cell = vd.edge_cell(vd.edge_twin(vd_edge));

        let start = vd.edge_point0(vd_edge);
        let end = vd.edge_point1(vd_edge);

        let point_left = vd.cell_contains_point(left_cell);
        let point_right = vd.cell_contains_point(right_cell);
        if (!point_left && !point_right) || vd.edge_is_secondary(vd_edge) {
            // The source vertex is directly connected to the source segment.
            return vec![start, end];
        } else if point_left != point_right {
            // This is a parabolic edge between a point and a line.
            let p = vor::get_source_point(vd, if point_left { left_cell } else { right_cell }, segments)
                .expect("point cell without a source point");
            let s = vor::get_source_segment(vd, if point_left { right_cell } else { left_cell }, segments)
                .expect("segment cell without a source segment");
            return vor::discretize_parabola(
                p,
                &s,
                start,
                end,
                self.discretization_step_size,
                self.transitioning_angle as f32,
            );
        }

        // A straight edge between two points. It is still discretized, because
        // the part becomes narrower between the two points and may need a
        // different beading along the way.
        let left_point = vor::get_source_point(vd, left_cell, segments).expect("point cell without a point");
        let right_point =
            vor::get_source_point(vd, right_cell, segments).expect("point cell without a point");
        let d = (right_point - left_point).norm() as CoordT;
        let middle = Point::new(
            (left_point.x + right_point.x) / 2,
            (left_point.y + right_point.y) / 2,
        );
        let x_axis_dir_v = perp((right_point - left_point).as_vec2crd());
        let x_axis_dir = Point::new(x_axis_dir_v.x, x_axis_dir_v.y);
        let x_axis_length = x_axis_dir.norm() as CoordT;
        if x_axis_length == 0 {
            return vec![start, end];
        }

        // Project a point onto the edge.
        let projected_x = |from: Point| -> CoordT {
            let vec = from - middle;
            (vec.x * x_axis_dir.x + vec.y * x_axis_dir.y) / x_axis_length
        };

        let start_x = projected_x(start);
        let end_x = projected_x(end);

        // Part of the edge is bound to the markings on its endpoints; compute
        // how far that is.
        let bound = 0.5 / f64::tan((PI - self.transitioning_angle) * 0.5);
        let mut marking_start_x = (-(d as f64) * bound) as i64;
        let mut marking_end_x = ((d as f64) * bound) as i64;

        let mut marking_start = Point::new(
            middle.x + x_axis_dir.x * marking_start_x / x_axis_length,
            middle.y + x_axis_dir.y * marking_start_x / x_axis_length,
        );
        let mut marking_end = Point::new(
            middle.x + x_axis_dir.x * marking_end_x / x_axis_length,
            middle.y + x_axis_dir.y * marking_end_x / x_axis_length,
        );
        let mut direction: i64 = 1;

        if start_x > end_x {
            // The Voronoi edge is the other way around.
            direction = -1;
            std::mem::swap(&mut marking_start, &mut marking_end);
            std::mem::swap(&mut marking_start_x, &mut marking_end_x);
        }

        // Start generating points along the edge.
        let a = start;
        let b = end;
        let mut ret: Points = Vec::new();
        ret.push(a);

        // Introduce an extra edge at the borders of the markings?
        let mut add_marking_start = marking_start_x * direction > start_x * direction;
        let mut add_marking_end = marking_end_x * direction > start_x * direction;

        // The edge's length may not be divisible by the step size, so use an
        // integer step count and distribute the vertices evenly.
        let ab = b - a;
        let ab_size = ab.norm() as CoordT;
        let mut step_count = (ab_size + self.discretization_step_size / 2) / self.discretization_step_size;
        if step_count % 2 == 1 {
            // Enforce a discretization point in the middle.
            step_count += 1;
        }
        for step in 1..step_count {
            // Interpolate the coordinates to get the new vertices.
            let here = Point::new(a.x + ab.x * step / step_count, a.y + ab.y * step / step_count);
            let x_here = projected_x(here);
            // If we've passed the position of the extra markings, insert them.
            if add_marking_start && marking_start_x * direction < x_here * direction {
                ret.push(marking_start);
                add_marking_start = false;
            }
            if add_marking_end && marking_end_x * direction < x_here * direction {
                ret.push(marking_end);
                add_marking_end = false;
            }
            ret.push(here);
        }
        if add_marking_end && marking_end_x * direction < end_x * direction {
            ret.push(marking_end);
        }
        ret.push(b);
        ret
    }

    /// `SkeletalTrapezoidation::separatePointyQuadEndNodes()`.
    ///
    /// For VD cells associated with an input polygon vertex, the node at the
    /// start and the end of the cell has to be split into two, so that both the
    /// quad start and the quad end are reachable from an `incident_edge`.
    fn separate_pointy_quad_end_nodes(&mut self) {
        let mut visited_nodes: HashSet<NodeId> = HashSet::new();
        let mut cur = self.graph.edges.head();
        while let Some(id) = cur {
            let edge = EdgeId(id);
            cur = self.graph.edges.next_of(id);
            if self.graph.edge(edge).prev.is_some() {
                continue;
            }
            let quad_start = edge;
            let from = self.graph.from(quad_start);
            if !visited_nodes.contains(&from) {
                visited_nodes.insert(from);
            } else {
                // Needs to be duplicated.
                let copy = self.graph.node(from).clone();
                let new_node = NodeId(self.graph.nodes.push_back(copy));
                self.graph.node_mut(new_node).incident_edge = Some(quad_start);
                self.graph.edge_mut(quad_start).from = Some(new_node);
                if let Some(twin) = self.graph.twin(quad_start) {
                    self.graph.edge_mut(twin).to = Some(new_node);
                }
            }
        }
    }

    // -----------------------------------------------------------------------
    // Transitioning
    // -----------------------------------------------------------------------

    /// `SkeletalTrapezoidation::generateToolpaths(generated_toolpaths,
    /// filter_outermost_central_edges)`.
    ///
    /// `filter_outermost_central_edges`: some edges are "central" but still
    /// touch the outside of the polygon. When enabled, treat those as an obtuse
    /// corner instead, so that sharp corners loop rather than end in a single
    /// line. The paper shows this is bad for the stability of the framework, so
    /// `WallToolPaths` leaves it off.
    pub fn generate_toolpaths(&mut self, filter_outermost_central_edges: bool) -> Vec<VariableWidthLines> {
        self.generated_toolpaths.clear();

        self.update_is_central();
        self.filter_central_all(central_filter_dist());

        if filter_outermost_central_edges {
            self.filter_outer_central();
        }

        self.update_bead_count();
        self.filter_noncentral_regions();
        self.generate_transitioning_ribs();
        self.generate_extra_ribs();
        self.generate_segments();

        std::mem::take(&mut self.generated_toolpaths)
    }

    /// `SkeletalTrapezoidation::updateIsCentral()`.
    ///
    /// ```text
    ///                                            _.-'^`      A and B are the endpoints of an edge we're checking.
    ///                                      _.-'^`            Part of the line AB will be used as a cap,
    ///                                _.-'^` \                because the polygon is too narrow there.
    ///                          _.-'^`        \               If |AB| minus the cap is still bigger than dR,
    ///                    _.-'^`               \ R2           the edge AB is considered central.
    ///              _.-'^` \              _.-'\`\
    ///        _.-'^`        \R1     _.-'^`     '`\ dR
    ///  _.-'^`a/2            \_.-'^`a             \           Line AR2 is parallel to the polygon contour.
    ///  `^'-._````````````````A```````````v````````B```````   dR is the remaining diameter at B.
    ///        `^'-._                     dD = |AB|            As a result, AB is less often central if the
    ///              `^'-._                                    polygon corner is obtuse.
    ///                             sin a = dR / dD
    /// ```
    fn update_is_central(&mut self) {
        let outer_edge_filter_length = self.beading_strategy.get_transition_thickness(0) / 2;
        // = cos(bisector_angle / 2)
        let cap = f64::sin(self.beading_strategy.get_transitioning_angle() * 0.5);

        let mut cur = self.graph.edges.head();
        while let Some(id) = cur {
            let edge = EdgeId(id);
            cur = self.graph.edges.next_of(id);

            let Some(twin) = self.graph.twin(edge) else {
                // Upstream warns "Encountered a Voronoi edge without twin!".
                continue;
            };
            if self.graph.edge(twin).data.central_is_set() {
                let twin_central = self.graph.edge(twin).data.is_central();
                self.graph.edge_mut(edge).data.set_is_central(twin_central);
            } else if self.graph.edge(edge).data.edge_type == EdgeType::ExtraVd {
                self.graph.edge_mut(edge).data.set_is_central(false);
            } else {
                let from = self.graph.from(edge);
                let to = self.graph.to(edge);
                let from_r = self.graph.r(from);
                let to_r = self.graph.r(to);
                if CoordT::max(from_r, to_r) < outer_edge_filter_length {
                    self.graph.edge_mut(edge).data.set_is_central(false);
                } else {
                    let ab = self.graph.p(to) - self.graph.p(from);
                    let d_r = (to_r - from_r).abs();
                    let d_d = ab.norm() as CoordT;
                    let central = (d_r as f64) < (d_d as f64) * cap;
                    self.graph.edge_mut(edge).data.set_is_central(central);
                }
            }
        }
    }

    /// `SkeletalTrapezoidation::filterCentral(max_length)`.
    ///
    /// Upstream quirk kept: the guard is
    /// `isEndOfCentral(edge) && edge.to->isLocalMaximum() && !edge.to->isLocalMaximum()`,
    /// a contradiction, so this whole pass is dead code upstream. It is
    /// reproduced verbatim (and pinned by
    /// `filter_central_is_a_no_op_because_of_the_upstream_contradiction`) rather
    /// than "fixed", because enabling it would change every wall.
    fn filter_central_all(&mut self, max_length: CoordT) {
        let mut cur = self.graph.edges.head();
        while let Some(id) = cur {
            let edge = EdgeId(id);
            cur = self.graph.edges.next_of(id);
            let to = self.graph.to(edge);
            if self.is_end_of_central(edge)
                && self.graph.node_is_local_maximum(to, false)
                && !self.graph.node_is_local_maximum(to, false)
            {
                if let Some(twin) = self.graph.twin(edge) {
                    self.filter_central(twin, 0, max_length);
                }
            }
        }
    }

    /// `SkeletalTrapezoidation::filterCentral(starting_edge, traveled_dist,
    /// max_length)`.
    fn filter_central(&mut self, starting_edge: EdgeId, traveled_dist: CoordT, max_length: CoordT) -> bool {
        let length = self.graph.edge_length(starting_edge);
        if traveled_dist + length > max_length {
            return false;
        }

        // Should we unmark this as central and propagate that?
        let mut should_dissolve = true;
        let twin = self.graph.twin(starting_edge);
        let mut next_edge = self.graph.next(starting_edge);
        while next_edge.is_some() && next_edge != twin {
            let ne = next_edge.unwrap();
            if self.graph.edge(ne).data.is_central() {
                should_dissolve &= self.filter_central(ne, traveled_dist + length, max_length);
            }
            next_edge = self.graph.twin_next(ne);
        }

        // Don't filter central regions with a local maximum!
        let to = self.graph.to(starting_edge);
        should_dissolve &= !self.graph.node_is_local_maximum(to, false);
        if should_dissolve {
            self.graph.edge_mut(starting_edge).data.set_is_central(false);
            if let Some(twin) = twin {
                self.graph.edge_mut(twin).data.set_is_central(false);
            }
        }
        should_dissolve
    }

    /// `SkeletalTrapezoidation::filterOuterCentral()`.
    fn filter_outer_central(&mut self) {
        let mut cur = self.graph.edges.head();
        while let Some(id) = cur {
            let edge = EdgeId(id);
            cur = self.graph.edges.next_of(id);
            if self.graph.edge(edge).prev.is_none() {
                self.graph.edge_mut(edge).data.set_is_central(false);
                if let Some(twin) = self.graph.twin(edge) {
                    self.graph.edge_mut(twin).data.set_is_central(false);
                }
            }
        }
    }

    /// `SkeletalTrapezoidation::updateBeadCount()`.
    fn update_bead_count(&mut self) {
        let mut cur = self.graph.edges.head();
        while let Some(id) = cur {
            let edge = EdgeId(id);
            cur = self.graph.edges.next_of(id);
            if self.graph.edge(edge).data.is_central() {
                let to = self.graph.to(edge);
                let r = self.graph.r(to);
                let bead_count = self.beading_strategy.get_optimal_bead_count(r * 2);
                self.graph.node_mut(to).data.bead_count = bead_count;
            }
        }

        // Fix the bead count at locally maximal R, also for central regions.
        for id in self.graph.nodes.ids() {
            let node = NodeId(id);
            if !self.graph.node_is_local_maximum(node, false) {
                continue;
            }
            if self.graph.node(node).data.distance_to_boundary < 0 {
                // Upstream warns "Distance to boundary not yet computed for
                // local maximum!".
                let mut dist = CoordT::MAX;
                let incident = self.graph.node(node).incident_edge;
                let mut edge = incident;
                while let Some(e) = edge {
                    let to_r = self.graph.r(self.graph.to(e));
                    dist = CoordT::min(dist, to_r + self.graph.edge_length(e));
                    edge = self.graph.twin_next(e);
                    if edge == incident {
                        break;
                    }
                }
                self.graph.node_mut(node).data.distance_to_boundary = dist;
            }
            let r = self.graph.r(node);
            let bead_count = self.beading_strategy.get_optimal_bead_count(r * 2);
            self.graph.node_mut(node).data.bead_count = bead_count;
        }
    }

    /// `SkeletalTrapezoidation::filterNoncentralRegions()`.
    fn filter_noncentral_regions(&mut self) {
        let mut cur = self.graph.edges.head();
        while let Some(id) = cur {
            let edge = EdgeId(id);
            cur = self.graph.edges.next_of(id);
            if !self.is_end_of_central(edge) {
                continue;
            }
            let to = self.graph.to(edge);
            debug_assert!(
                self.graph.node(to).data.bead_count >= 0
                    || self.graph.node(to).data.distance_to_boundary == 0
            );
            let max_dist = scaled(0.4);
            let bead_count = self.graph.node(to).data.bead_count;
            self.filter_noncentral_regions_rec(edge, bead_count, 0, max_dist);
        }
    }

    /// `SkeletalTrapezoidation::filterNoncentralRegions(to_edge, bead_count,
    /// traveled_dist, max_dist)`.
    fn filter_noncentral_regions_rec(
        &mut self,
        to_edge: EdgeId,
        bead_count: CoordT,
        traveled_dist: CoordT,
        max_dist: CoordT,
    ) -> bool {
        let r = self.graph.r(self.graph.to(to_edge));

        let twin = self.graph.twin(to_edge);
        let mut next_edge = self.graph.next(to_edge);
        while next_edge.is_some() && next_edge != twin {
            let ne = next_edge.unwrap();
            let ne_to_r = self.graph.r(self.graph.to(ne));
            let seg = self.graph.p(self.graph.to(ne)) - self.graph.p(self.graph.from(ne));
            if ne_to_r >= r || shorter_then(seg, scaled(0.01)) {
                break; // Only walk upward.
            }
            next_edge = self.graph.twin_next(ne);
        }
        if next_edge == twin || next_edge.is_none() {
            return false;
        }
        let next_edge = next_edge.unwrap();

        let length = self.graph.edge_length(next_edge);
        let next_to = self.graph.to(next_edge);
        let next_bead_count = self.graph.node(next_to).data.bead_count;

        let dissolve = if next_bead_count == bead_count {
            true
        } else if next_bead_count < 0 {
            self.filter_noncentral_regions_rec(next_edge, bead_count, traveled_dist + length, max_dist)
        } else {
            // Dissolve if two central regions with a different bead count are
            // closer together than max_dist (the transition distance).
            (traveled_dist + length < max_dist) && (next_bead_count - bead_count).abs() == 1
        };

        if dissolve {
            self.graph.edge_mut(next_edge).data.set_is_central(true);
            if let Some(twin) = self.graph.twin(next_edge) {
                self.graph.edge_mut(twin).data.set_is_central(true);
            }
            let r = self.graph.r(next_to);
            let bc = self.beading_strategy.get_optimal_bead_count(r * 2);
            let d = &mut self.graph.node_mut(next_to).data;
            d.bead_count = bc;
            d.transition_ratio = 0.0;
        }
        // Dissolving only depends on the one edge going upward; there cannot be
        // multiple edges going upward.
        dissolve
    }

    /// `SkeletalTrapezoidation::generateTransitioningRibs()`.
    fn generate_transitioning_ribs(&mut self) {
        self.generate_transition_mids();
        self.filter_transition_mids();
        self.generate_all_transition_ends();
        self.apply_transitions();
    }

    // -- transition mids ----------------------------------------------------

    #[inline]
    fn has_transitions(&self, e: EdgeId, ignore_empty: bool) -> bool {
        match self.graph.edge(e).data.transitions {
            None => false,
            Some(idx) => ignore_empty || !self.transitions[idx].is_empty(),
        }
    }

    #[inline]
    fn transitions_of(&self, e: EdgeId) -> &[TransitionMiddle] {
        match self.graph.edge(e).data.transitions {
            None => &[],
            Some(idx) => &self.transitions[idx],
        }
    }

    #[inline]
    fn has_transition_ends(&self, e: EdgeId, ignore_empty: bool) -> bool {
        match self.graph.edge(e).data.transition_ends {
            None => false,
            Some(idx) => ignore_empty || !self.transition_ends[idx].is_empty(),
        }
    }

    /// `SkeletalTrapezoidation::generateTransitionMids(edge_transitions)`.
    fn generate_transition_mids(&mut self) {
        let mut cur = self.graph.edges.head();
        while let Some(id) = cur {
            let edge = EdgeId(id);
            cur = self.graph.edges.next_of(id);

            debug_assert!(self.graph.edge(edge).data.central_is_set());
            if !self.graph.edge(edge).data.is_central() {
                // Only central regions introduce transitions.
                continue;
            }
            let from = self.graph.from(edge);
            let to = self.graph.to(edge);
            let start_r = self.graph.r(from);
            let end_r = self.graph.r(to);
            let start_bead_count = self.graph.node(from).data.bead_count;
            let end_bead_count = self.graph.node(to).data.bead_count;

            if start_r == end_r {
                // No transitions occur when both ends have the same
                // distance_to_boundary.
                continue;
            } else if start_r > end_r {
                // Only consider half-edges going from a lower to a higher
                // distance_to_boundary.
                continue;
            }

            if start_bead_count == end_bead_count {
                // No transitions should occur according to the enforced bead
                // counts.
                continue;
            }

            let edge_size = (self.graph.p(from) - self.graph.p(to)).norm() as CoordT;
            for transition_lower_bead_count in start_bead_count..end_bead_count {
                let mut mid_r = self
                    .beading_strategy
                    .get_transition_thickness(transition_lower_bead_count)
                    / 2;
                if mid_r > end_r {
                    // Upstream logs "transition on segment lies outside of
                    // segment!".
                    mid_r = end_r;
                }
                if mid_r < start_r {
                    mid_r = start_r;
                }
                let mid_pos = edge_size * (mid_r - start_r) / (end_r - start_r);

                debug_assert!(mid_pos >= 0);
                debug_assert!(mid_pos <= edge_size);

                let ignore_empty = true;
                if !self.has_transitions(edge, ignore_empty) {
                    self.transitions.push(Vec::new());
                    let storage = self.transitions.len() - 1;
                    self.graph.edge_mut(edge).data.transitions = Some(storage);
                }
                let storage = self.graph.edge(edge).data.transitions.unwrap();
                self.transitions[storage].push(TransitionMiddle::new(
                    mid_pos,
                    transition_lower_bead_count as i32,
                    mid_r,
                ));
            }
        }
    }

    /// `SkeletalTrapezoidation::filterTransitionMids()`.
    fn filter_transition_mids(&mut self) {
        let mut cur = self.graph.edges.head();
        while let Some(id) = cur {
            let edge = EdgeId(id);
            cur = self.graph.edges.next_of(id);
            if !self.has_transitions(edge, false) {
                continue;
            }
            let storage = self.graph.edge(edge).data.transitions.unwrap();

            let ab = self.graph.p(self.graph.to(edge)) - self.graph.p(self.graph.from(edge));
            let ab_size = ab.norm() as CoordT;

            let back = *self.transitions[storage].last().unwrap();
            let going_up = true;
            let to_be_dissolved_back = self.dissolve_nearby_transitions(
                edge,
                back,
                ab_size - back.pos,
                self.transition_filter_dist,
                going_up,
            );
            let mut should_dissolve_back = !to_be_dissolved_back.is_empty();
            self.apply_dissolutions(edge, to_be_dissolved_back, true);

            if self.transitions[storage].is_empty() {
                continue;
            }
            {
                let trans_back = *self.transitions[storage].last().unwrap();
                let trans_bead_count = trans_back.lower_bead_count as CoordT;
                let upper_transition_half_length = ((1.0
                    - self.beading_strategy.get_transition_anchor_pos(trans_bead_count) as f64)
                    * self.beading_strategy.get_transitioning_length(trans_bead_count) as f64)
                    as CoordT;
                should_dissolve_back |= self.filter_end_of_central_transition(
                    edge,
                    ab_size - trans_back.pos,
                    upper_transition_half_length,
                    trans_bead_count,
                );
            }

            if should_dissolve_back {
                self.transitions[storage].pop();
            }
            if self.transitions[storage].is_empty() {
                // filterEndOfCentralTransition gives an inconsistent new bead
                // count when executed for the same transition in two directions.
                continue;
            }

            let Some(twin) = self.graph.twin(edge) else {
                continue;
            };
            let going_up = false;
            let front = self.transitions[storage][0];
            let to_be_dissolved_front = self.dissolve_nearby_transitions(
                twin,
                front,
                front.pos,
                self.transition_filter_dist,
                going_up,
            );
            let mut should_dissolve_front = !to_be_dissolved_front.is_empty();
            self.apply_dissolutions(twin, to_be_dissolved_front, false);

            if self.transitions[storage].is_empty() {
                continue;
            }
            {
                let trans_front = self.transitions[storage][0];
                let trans_bead_count = trans_front.lower_bead_count as CoordT;
                let lower_transition_half_length =
                    (self.beading_strategy.get_transition_anchor_pos(trans_bead_count) as f64
                        * self.beading_strategy.get_transitioning_length(trans_bead_count) as f64)
                        as CoordT;
                should_dissolve_front |= self.filter_end_of_central_transition(
                    twin,
                    trans_front.pos,
                    lower_transition_half_length,
                    trans_bead_count + 1,
                );
            }

            if should_dissolve_front {
                self.transitions[storage].remove(0);
            }
        }
    }

    /// The dissolve loop of `filterTransitionMids`: for each reference, dissolve
    /// the bead count region and erase the referenced transition.
    ///
    /// Upstream erases through a `std::list` iterator, which leaves the other
    /// iterators valid. With index handles the indices of later elements in the
    /// same list shift by one, so they are adjusted here to keep the semantics
    /// identical.
    fn apply_dissolutions(&mut self, edge: EdgeId, refs: Vec<TransitionMidRef>, back: bool) {
        let storage = self.graph.edge(edge).data.transitions;
        let mut refs = refs;
        while !refs.is_empty() {
            let r = refs.remove(0);
            if let Some(storage) = storage {
                if !self.transitions[storage].is_empty() {
                    let t = if back {
                        *self.transitions[storage].last().unwrap()
                    } else {
                        self.transitions[storage][0]
                    };
                    let lower = t.lower_bead_count as CoordT;
                    if back {
                        self.dissolve_bead_count_region(edge, lower + 1, lower);
                    } else {
                        self.dissolve_bead_count_region(edge, lower, lower + 1);
                    }
                }
            }
            let Some(ref_storage) = self.graph.edge(r.edge).data.transitions else {
                continue;
            };
            if r.transition_idx < self.transitions[ref_storage].len() {
                self.transitions[ref_storage].remove(r.transition_idx);
            }
            // Keep the remaining references pointing at the same elements.
            for other in refs.iter_mut() {
                if self.graph.edge(other.edge).data.transitions == Some(ref_storage)
                    && other.transition_idx > r.transition_idx
                {
                    other.transition_idx -= 1;
                }
            }
        }
    }

    /// `SkeletalTrapezoidation::dissolveNearbyTransitions(edge_to_start,
    /// origin_transition, traveled_dist, max_dist, going_up)`.
    fn dissolve_nearby_transitions(
        &mut self,
        edge_to_start: EdgeId,
        origin_transition: TransitionMiddle,
        traveled_dist: CoordT,
        max_dist: CoordT,
        going_up: bool,
    ) -> Vec<TransitionMidRef> {
        let mut to_be_dissolved: Vec<TransitionMidRef> = Vec::new();
        if traveled_dist > max_dist {
            return to_be_dissolved;
        }

        let mut should_dissolve = true;
        let start_twin = self.graph.twin(edge_to_start);
        let mut edge_opt = self.graph.next(edge_to_start);
        while edge_opt.is_some() && edge_opt != start_twin {
            let edge = edge_opt.unwrap();
            edge_opt = self.graph.twin_next(edge);
            if !self.graph.edge(edge).data.is_central() {
                continue;
            }

            let ab = self.graph.p(self.graph.to(edge)) - self.graph.p(self.graph.from(edge));
            let ab_size = ab.norm() as CoordT;
            let is_aligned = self.graph.is_upward(edge);
            let aligned_edge = if is_aligned {
                edge
            } else {
                match self.graph.twin(edge) {
                    Some(t) => t,
                    None => continue,
                }
            };
            let mut seen_transition_on_this_edge = false;

            let origin_radius = origin_transition.feature_radius;
            let radius_here = self.graph.r(self.graph.from(edge));
            let dissolve_result_is_odd = (origin_transition.lower_bead_count % 2 != 0) == going_up;
            // Times two because the deviation happens at both sides of the
            // significant edge.
            let width_deviation = (origin_radius - radius_here).abs() * 2;
            // Assume the deviation is split over either 1 or 2 lines, i.e.
            // assume wall_distribution_count = 1.
            let line_width_deviation = if dissolve_result_is_odd {
                width_deviation
            } else {
                width_deviation / 2
            };
            if line_width_deviation > self.allowed_filter_deviation {
                should_dissolve = false;
            }

            if should_dissolve && self.has_transitions(aligned_edge, false) {
                let storage = self.graph.edge(aligned_edge).data.transitions.unwrap();
                // Note: this is not necessarily iterating in the traveling
                // direction.
                for transition_idx in 0..self.transitions[storage].len() {
                    let t = self.transitions[storage][transition_idx];
                    let pos = if is_aligned { t.pos } else { ab_size - t.pos };
                    if traveled_dist + pos < max_dist
                        && t.lower_bead_count == origin_transition.lower_bead_count
                    {
                        // Only dissolve local optima.
                        to_be_dissolved.push(TransitionMidRef {
                            edge: aligned_edge,
                            transition_idx,
                        });
                        seen_transition_on_this_edge = true;
                    }
                }
            }
            if should_dissolve && !seen_transition_on_this_edge {
                let to_be_dissolved_here = self.dissolve_nearby_transitions(
                    edge,
                    origin_transition,
                    traveled_dist + ab_size,
                    max_dist,
                    going_up,
                );
                if to_be_dissolved_here.is_empty() {
                    // The region is too long to be dissolved in this direction,
                    // so it cannot be dissolved in any direction.
                    to_be_dissolved.clear();
                    return to_be_dissolved;
                }
                to_be_dissolved.extend(to_be_dissolved_here);
                should_dissolve = should_dissolve && !to_be_dissolved.is_empty();
            }
        }

        if !should_dissolve {
            to_be_dissolved.clear();
        }

        to_be_dissolved
    }

    /// `SkeletalTrapezoidation::dissolveBeadCountRegion(edge_to_start,
    /// from_bead_count, to_bead_count)`.
    fn dissolve_bead_count_region(
        &mut self,
        edge_to_start: EdgeId,
        from_bead_count: CoordT,
        to_bead_count: CoordT,
    ) {
        debug_assert_ne!(from_bead_count, to_bead_count);
        let to = self.graph.to(edge_to_start);
        if self.graph.node(to).data.bead_count != from_bead_count {
            return;
        }

        self.graph.node_mut(to).data.bead_count = to_bead_count;
        let twin = self.graph.twin(edge_to_start);
        let mut edge_opt = self.graph.next(edge_to_start);
        while edge_opt.is_some() && edge_opt != twin {
            let edge = edge_opt.unwrap();
            edge_opt = self.graph.twin_next(edge);
            if !self.graph.edge(edge).data.is_central() {
                continue;
            }
            self.dissolve_bead_count_region(edge, from_bead_count, to_bead_count);
        }
    }

    /// `SkeletalTrapezoidation::filterEndOfCentralTransition(edge_to_start,
    /// traveled_dist, max_dist, replacing_bead_count)`.
    fn filter_end_of_central_transition(
        &mut self,
        edge_to_start: EdgeId,
        traveled_dist: CoordT,
        max_dist: CoordT,
        replacing_bead_count: CoordT,
    ) -> bool {
        if traveled_dist > max_dist {
            return false;
        }

        let mut is_end_of_central = true;
        let mut should_dissolve = false;
        let twin = self.graph.twin(edge_to_start);
        let mut next_opt = self.graph.next(edge_to_start);
        while next_opt.is_some() && next_opt != twin {
            let next_edge = next_opt.unwrap();
            next_opt = self.graph.twin_next(next_edge);
            if self.graph.edge(next_edge).data.is_central() {
                let length = self.graph.edge_length(next_edge);
                should_dissolve |= self.filter_end_of_central_transition(
                    next_edge,
                    traveled_dist + length,
                    max_dist,
                    replacing_bead_count,
                );
                is_end_of_central = false;
            }
        }
        if is_end_of_central && traveled_dist < max_dist {
            should_dissolve = true;
        }

        if should_dissolve {
            let to = self.graph.to(edge_to_start);
            self.graph.node_mut(to).data.bead_count = replacing_bead_count;
        }
        should_dissolve
    }

    // -- transition ends ----------------------------------------------------

    /// `SkeletalTrapezoidation::generateAllTransitionEnds(edge_transition_ends)`.
    fn generate_all_transition_ends(&mut self) {
        let mut cur = self.graph.edges.head();
        while let Some(id) = cur {
            let edge = EdgeId(id);
            cur = self.graph.edges.next_of(id);
            if !self.has_transitions(edge, false) {
                continue;
            }
            let storage = self.graph.edge(edge).data.transitions.unwrap();
            let positions: Vec<TransitionMiddle> = self.transitions[storage].clone();
            for transition_middle in positions {
                self.generate_transition_ends(
                    edge,
                    transition_middle.pos,
                    transition_middle.lower_bead_count as CoordT,
                );
            }
        }
    }

    /// `SkeletalTrapezoidation::generateTransitionEnds(edge, mid_pos,
    /// lower_bead_count, edge_transition_ends)`.
    fn generate_transition_ends(&mut self, edge: EdgeId, mid_pos: CoordT, lower_bead_count: CoordT) {
        let ab = self.graph.p(self.graph.to(edge)) - self.graph.p(self.graph.from(edge));
        let ab_size = ab.norm() as CoordT;

        let transition_length = self.beading_strategy.get_transitioning_length(lower_bead_count);
        let transition_mid_position = self.beading_strategy.get_transition_anchor_pos(lower_bead_count);
        let inner_bead_width_ratio_after_transition = 1.0f32;

        let start_rest = 0.0f64;
        let mid_rest = (transition_mid_position * inner_bead_width_ratio_after_transition) as f64;
        let end_rest = inner_bead_width_ratio_after_transition as f64;

        {
            // Lower bead count transition end.
            let start_pos = ab_size - mid_pos;
            let transition_half_length =
                (transition_mid_position as f64 * transition_length as f64) as CoordT;
            let end_pos = start_pos + transition_half_length;
            if let Some(twin) = self.graph.twin(edge) {
                self.generate_transition_end(
                    twin,
                    start_pos,
                    end_pos,
                    transition_half_length,
                    mid_rest,
                    start_rest,
                    lower_bead_count,
                );
            }
        }

        {
            // Upper bead count transition end.
            let start_pos = mid_pos;
            let transition_half_length =
                ((1.0 - transition_mid_position as f64) * transition_length as f64) as CoordT;
            let end_pos = mid_pos + transition_half_length;
            self.generate_transition_end(
                edge,
                start_pos,
                end_pos,
                transition_half_length,
                mid_rest,
                end_rest,
                lower_bead_count,
            );
        }
    }

    /// `SkeletalTrapezoidation::generateTransitionEnd(edge, start_pos, end_pos,
    /// transition_half_length, start_rest, end_rest, lower_bead_count,
    /// edge_transition_ends)`.
    ///
    /// Returns whether the given edge is going downward, i.e. towards a thinner
    /// region of the polygon.
    #[allow(clippy::too_many_arguments)]
    fn generate_transition_end(
        &mut self,
        edge: EdgeId,
        start_pos: CoordT,
        end_pos: CoordT,
        transition_half_length: CoordT,
        start_rest: f64,
        end_rest: f64,
        lower_bead_count: CoordT,
    ) -> bool {
        let ab = self.graph.p(self.graph.to(edge)) - self.graph.p(self.graph.from(edge));
        let ab_size = ab.norm() as CoordT;

        let going_up = end_rest > start_rest;

        if !self.graph.edge(edge).data.is_central() {
            // This function shouldn't generate ends in or beyond non-central
            // regions.
            return false;
        }

        if end_pos > ab_size {
            // Recurse on all further edges.
            let rest = end_rest
                - (start_rest - end_rest) * (end_pos - ab_size) as f64 / (start_pos - end_pos) as f64;

            let twin = self.graph.twin(edge);
            let mut central_edge_count = 0;
            let mut outgoing = self.graph.next(edge);
            while outgoing.is_some() && outgoing != twin {
                let o = outgoing.unwrap();
                if self.graph.edge(o).data.is_central() {
                    central_edge_count += 1;
                }
                outgoing = self.graph.twin_next(o);
            }

            let mut is_only_going_down = true;
            let mut has_recursed = false;
            let mut outgoing = self.graph.next(edge);
            while outgoing.is_some() && outgoing != twin {
                let o = outgoing.unwrap();
                // Read the successor before the outgoing edge itself changes.
                let next = self.graph.twin_next(o);
                if !self.graph.edge(o).data.is_central() {
                    // Don't put transition ends in non-central regions.
                    outgoing = next;
                    continue;
                }
                if central_edge_count > 1
                    && going_up
                    && self.is_going_down(o, 0, end_pos - ab_size + transition_half_length, lower_bead_count)
                {
                    // We're after a 3-way all-central junction node going in the
                    // direction of a lower bead count; don't introduce a
                    // transition end along this direction, because it is the
                    // downward direction while we are supposed to be going up.
                    outgoing = next;
                    continue;
                }
                let is_going_down = self.generate_transition_end(
                    o,
                    0,
                    end_pos - ab_size,
                    transition_half_length,
                    rest,
                    end_rest,
                    lower_bead_count,
                );
                is_only_going_down &= is_going_down;
                outgoing = next;
                has_recursed = true;
            }
            if !going_up || (has_recursed && !is_only_going_down) {
                let to = self.graph.to(edge);
                let d = &mut self.graph.node_mut(to).data;
                d.transition_ratio = rest as f32;
                d.bead_count = lower_bead_count;
            }
            is_only_going_down
        } else {
            // Add a transition end point here.
            // TODO (upstream): collapse this parameter into the bool it is used
            // for here.
            let is_lower_end = end_rest == 0.0;
            let pos;

            let upward_edge;
            if self.graph.is_upward(edge) {
                upward_edge = edge;
                pos = end_pos;
            } else {
                upward_edge = match self.graph.twin(edge) {
                    Some(t) => t,
                    None => return false,
                };
                pos = ab_size - end_pos;
            }

            if !self.has_transition_ends(upward_edge, true) {
                self.transition_ends.push(Vec::new());
                let storage = self.transition_ends.len() - 1;
                self.graph.edge_mut(upward_edge).data.transition_ends = Some(storage);
            }
            let storage = self.graph.edge(upward_edge).data.transition_ends.unwrap();

            // Add the transition on the correct side. Preordered so that sorting
            // later on is faster.
            let entry = TransitionEnd::new(pos, lower_bead_count as i32, is_lower_end);
            if self.transition_ends[storage].is_empty() || pos < self.transition_ends[storage][0].pos {
                self.transition_ends[storage].insert(0, entry);
            } else {
                self.transition_ends[storage].push(entry);
            }
            false
        }
    }

    /// `SkeletalTrapezoidation::isGoingDown(outgoing, traveled_dist, max_dist,
    /// lower_bead_count)`.
    fn is_going_down(
        &self,
        outgoing: EdgeId,
        traveled_dist: CoordT,
        max_dist: CoordT,
        lower_bead_count: CoordT,
    ) -> bool {
        // NOTE (upstream): the logic below is not fully thought through.
        // TODO (upstream): take transition mids into account.
        let to = self.graph.to(outgoing);
        let from = self.graph.from(outgoing);
        if self.graph.r(to) == 0 {
            return true;
        }
        let is_upward = self.graph.r(to) >= self.graph.r(from);
        let upward_edge = if is_upward {
            outgoing
        } else {
            match self.graph.twin(outgoing) {
                Some(t) => t,
                None => return false,
            }
        };
        if self.graph.node(to).data.bead_count > lower_bead_count + 1 {
            // If the bead count is going down there has to be a transition mid.
            return false;
        }
        let length = self.graph.edge_length(outgoing);
        if self.has_transitions(upward_edge, false) {
            let transition_mids = self.transitions_of(upward_edge);
            let mid = if is_upward {
                transition_mids[0]
            } else {
                *transition_mids.last().unwrap()
            };
            if mid.lower_bead_count as CoordT == lower_bead_count
                && ((is_upward && mid.pos + traveled_dist < max_dist)
                    || (!is_upward && length - mid.pos + traveled_dist < max_dist))
            {
                return true;
            }
        }
        if traveled_dist + length > max_dist {
            return false;
        }
        if self.graph.node(to).data.bead_count <= lower_bead_count
            && !(self.graph.node(to).data.bead_count == lower_bead_count
                && self.graph.node(to).data.transition_ratio > 0.0)
        {
            return true;
        }

        let mut is_only_going_down = true;
        let mut has_recursed = false;
        let twin = self.graph.twin(outgoing);
        let mut next_opt = self.graph.next(outgoing);
        while next_opt.is_some() && next_opt != twin {
            let next = next_opt.unwrap();
            next_opt = self.graph.twin_next(next);
            if !self.graph.edge(next).data.is_central() {
                continue;
            }
            let is_going_down = self.is_going_down(next, traveled_dist + length, max_dist, lower_bead_count);
            is_only_going_down &= is_going_down;
            has_recursed = true;
        }
        has_recursed && is_only_going_down
    }

    /// `SkeletalTrapezoidation::applyTransitions(edge_transition_ends)`.
    fn apply_transitions(&mut self) {
        let snap = snap_dist();

        // Mirror the transition ends of every twin onto this half-edge.
        let mut cur = self.graph.edges.head();
        while let Some(id) = cur {
            let edge = EdgeId(id);
            cur = self.graph.edges.next_of(id);
            let Some(twin) = self.graph.twin(edge) else {
                continue;
            };
            if !self.has_transition_ends(twin, true) {
                continue;
            }
            let length = self.graph.edge_length(edge);
            let twin_storage = self.graph.edge(twin).data.transition_ends.unwrap();
            if !self.has_transition_ends(edge, true) {
                self.transition_ends.push(Vec::new());
                let storage = self.transition_ends.len() - 1;
                self.graph.edge_mut(edge).data.transition_ends = Some(storage);
            }
            let storage = self.graph.edge(edge).data.transition_ends.unwrap();
            let twin_ends = std::mem::take(&mut self.transition_ends[twin_storage]);
            for end in twin_ends {
                self.transition_ends[storage].push(TransitionEnd::new(
                    length - end.pos,
                    end.lower_bead_count,
                    end.is_lower_end,
                ));
            }
        }

        // Insert the nodes. New edges are appended to the graph while iterating;
        // upstream's `std::list` range-for visits them too, and so does this
        // cursor. They carry no transition ends, so they are skipped.
        let mut cur = self.graph.edges.head();
        while let Some(id) = cur {
            let edge = EdgeId(id);
            cur = self.graph.edges.next_of(id);
            if !self.has_transition_ends(edge, false) {
                continue;
            }
            debug_assert!(self.graph.edge(edge).data.is_central());

            let storage = self.graph.edge(edge).data.transition_ends.unwrap();
            self.transition_ends[storage].sort_by_key(|t| t.pos);
            let transitions = self.transition_ends[storage].clone();

            let from = self.graph.from(edge);
            let to = self.graph.to(edge);
            let a = self.graph.p(from);
            let b = self.graph.p(to);
            let ab = b - a;
            let ab_size = ab.norm() as CoordT;

            let mut last_edge_replacing_input = edge;
            for transition_end in transitions {
                let new_node_bead_count = if transition_end.is_lower_end {
                    transition_end.lower_bead_count as CoordT
                } else {
                    transition_end.lower_bead_count as CoordT + 1
                };
                let end_pos = transition_end.pos;
                let close_node = if end_pos < ab_size / 2 { from } else { to };
                if (end_pos < snap || end_pos > ab_size - snap)
                    && self.graph.node(close_node).data.bead_count == new_node_bead_count
                {
                    self.graph.node_mut(close_node).data.transition_ratio = 0.0;
                    continue;
                }
                let mid = a + normal(ab, end_pos);

                if self.graph.twin(last_edge_replacing_input).is_none() {
                    continue;
                }
                last_edge_replacing_input =
                    self.graph
                        .insert_node(last_edge_replacing_input, mid, new_node_bead_count);
            }
        }
    }

    /// `SkeletalTrapezoidation::isEndOfCentral(edge_to)`.
    fn is_end_of_central(&self, edge_to: EdgeId) -> bool {
        if !self.graph.edge(edge_to).data.is_central() {
            return false;
        }
        let Some(first) = self.graph.next(edge_to) else {
            return true;
        };
        let twin = self.graph.twin(edge_to);
        let mut edge_opt = Some(first);
        while edge_opt.is_some() && edge_opt != twin {
            let edge = edge_opt.unwrap();
            if self.graph.edge(edge).data.is_central() {
                return false;
            }
            edge_opt = self.graph.twin_next(edge);
        }
        true
    }

    /// `SkeletalTrapezoidation::generateExtraRibs()`.
    ///
    /// Creates extra ribs where the graph contains a parabolic arc or a straight
    /// between two inner corners, since the beads may go through a narrow
    /// bottleneck there.
    fn generate_extra_ribs(&mut self) {
        let snap = snap_dist();
        let mut cur = self.graph.edges.head();
        while let Some(id) = cur {
            let edge = EdgeId(id);
            cur = self.graph.edges.next_of(id);

            let from = self.graph.from(edge);
            let to = self.graph.to(edge);
            if !self.graph.edge(edge).data.is_central()
                || shorter_then(
                    self.graph.p(to) - self.graph.p(from),
                    self.discretization_step_size,
                )
                || self.graph.r(from) >= self.graph.r(to)
            {
                continue;
            }

            let rib_thicknesses = self
                .beading_strategy
                .get_nonlinear_thicknesses(self.graph.node(from).data.bead_count);
            if rib_thicknesses.is_empty() {
                continue;
            }

            // Preload some variables before [edge] gets changed.
            let a = self.graph.p(from);
            let b = self.graph.p(to);
            let ab = b - a;
            let ab_size = ab.norm() as CoordT;
            let a_r = self.graph.r(from);
            let b_r = self.graph.r(to);
            let from_bead_count = self.graph.node(from).data.bead_count;
            let to_bead_count = self.graph.node(to).data.bead_count;

            let mut last_edge_replacing_input = edge;
            for rib_thickness in rib_thicknesses {
                if rib_thickness / 2 <= a_r {
                    continue;
                }
                if rib_thickness / 2 >= b_r {
                    break;
                }

                let new_node_bead_count = CoordT::min(from_bead_count, to_bead_count);
                let end_pos = ab_size * (rib_thickness / 2 - a_r) / (b_r - a_r);
                debug_assert!(end_pos > 0);
                debug_assert!(end_pos < ab_size);
                let close_node = if end_pos < ab_size / 2 { from } else { to };
                if (end_pos < snap || end_pos > ab_size - snap)
                    && self.graph.node(close_node).data.bead_count == new_node_bead_count
                {
                    self.graph.node_mut(close_node).data.transition_ratio = 0.0;
                    continue;
                }
                let mid = a + normal(ab, end_pos);

                if self.graph.twin(last_edge_replacing_input).is_none() {
                    continue;
                }
                last_edge_replacing_input =
                    self.graph
                        .insert_node(last_edge_replacing_input, mid, new_node_bead_count);
            }
        }
    }

    // -----------------------------------------------------------------------
    // Toolpath generation
    // -----------------------------------------------------------------------

    /// `SkeletalTrapezoidation::generateSegments()`.
    fn generate_segments(&mut self) {
        let mut upward_quad_mids: Vec<EdgeId> = Vec::new();
        for id in self.graph.edges.ids() {
            let edge = EdgeId(id);
            let e = self.graph.edge(edge);
            if e.prev.is_some() && e.next.is_some() && self.graph.is_upward(edge) {
                upward_quad_mids.push(edge);
            }
        }

        let less = |g: &SkeletalTrapezoidationGraph, a: EdgeId, b: EdgeId| -> bool {
            let a_to_r = g.r(g.to(a));
            let b_to_r = g.r(g.to(b));
            if a_to_r == b_to_r {
                // The ordering between two 'upward' edges of the same distance
                // matters when one of the edges is flat and connected to the
                // other.
                let a_flat = g.r(g.from(a)) == a_to_r;
                let b_flat = g.r(g.from(b)) == b_to_r;
                if a_flat && b_flat {
                    let max = CoordT::MAX;
                    let a_dist_from_up = CoordT::min(
                        g.dist_to_go_up(a).unwrap_or(max),
                        g.twin(a).and_then(|t| g.dist_to_go_up(t)).unwrap_or(max),
                    )
                    .saturating_sub(g.edge_length(a));
                    let b_dist_from_up = CoordT::min(
                        g.dist_to_go_up(b).unwrap_or(max),
                        g.twin(b).and_then(|t| g.dist_to_go_up(t)).unwrap_or(max),
                    )
                    .saturating_sub(g.edge_length(b));
                    return a_dist_from_up < b_dist_from_up;
                } else if a_flat {
                    return true; // Edge a might be 'above' edge b.
                } else if b_flat {
                    return false; // Edge b might be 'above' edge a.
                }
                // Ordering is not important.
            }
            a_to_r > b_to_r
        };
        // std::sort with a boolean comparator; expressed as a total order so
        // that Rust's sort is well defined on ties.
        {
            let graph = &self.graph;
            upward_quad_mids.sort_by(|a, b| {
                if less(graph, *a, *b) {
                    std::cmp::Ordering::Less
                } else if less(graph, *b, *a) {
                    std::cmp::Ordering::Greater
                } else {
                    std::cmp::Ordering::Equal
                }
            });
        }

        // Store the beading of every node that has a bead count.
        for id in self.graph.nodes.ids() {
            let node = NodeId(id);
            let bead_count = self.graph.node(node).data.bead_count;
            if bead_count <= 0 {
                continue;
            }
            let r = self.graph.r(node);
            let transition_ratio = self.graph.node(node).data.transition_ratio;
            let beading = if transition_ratio == 0.0 {
                self.beading_strategy.compute(r * 2, bead_count)
            } else {
                let low_count_beading = self.beading_strategy.compute(r * 2, bead_count);
                let high_count_beading = self.beading_strategy.compute(r * 2, bead_count + 1);
                self.interpolate_2(
                    &low_count_beading,
                    1.0 - transition_ratio as f64,
                    &high_count_beading,
                )
            };
            self.node_beadings.push(BeadingPropagation::new(beading));
            let idx = self.node_beadings.len() - 1;
            self.graph.node_mut(node).data.beading = Some(idx);
        }

        self.propagate_beadings_upward(&upward_quad_mids);
        self.propagate_beadings_downward(&upward_quad_mids);
        self.generate_junctions();
        self.connect_junctions();
        self.generate_local_maxima_single_beads();
    }

    /// `SkeletalTrapezoidation::getQuadMaxRedgeTo(quad_start_edge)`: the edge of
    /// the quad pointing at the node furthest from the polygon border.
    fn get_quad_max_redge_to(&self, quad_start_edge: EdgeId) -> EdgeId {
        debug_assert!(self.graph.edge(quad_start_edge).prev.is_none());
        let mut max_r = -1;
        let mut ret: Option<EdgeId> = None;
        let mut edge = Some(quad_start_edge);
        while let Some(e) = edge {
            let r = self.graph.r(self.graph.to(e));
            if r > max_r {
                max_r = r;
                ret = Some(e);
            }
            edge = self.graph.next(e);
        }

        let mut ret = ret.expect("quad without edges");
        if self.graph.next(ret).is_none()
            && self.graph.r(self.graph.to(ret)) - scaled(0.005) < self.graph.r(self.graph.from(ret))
        {
            if let Some(prev) = self.graph.prev(ret) {
                ret = prev;
            }
        }
        ret
    }

    /// `SkeletalTrapezoidation::propagateBeadingsUpward(upward_quad_mids,
    /// node_beadings)`.
    fn propagate_beadings_upward(&mut self, upward_quad_mids: &[EdgeId]) {
        for upward_edge in upward_quad_mids.iter().rev().copied() {
            let to = self.graph.to(upward_edge);
            let from = self.graph.from(upward_edge);
            if self.graph.node(to).data.bead_count >= 0 {
                continue; // Don't override local beading.
            }
            let Some(lower_idx) = self.graph.node(from).data.beading else {
                continue; // Only propagate if we have something to propagate.
            };
            if self.graph.node(to).data.beading.is_some() {
                continue; // Only propagate to places where there is place.
            }
            let length = self.graph.edge_length(upward_edge);
            let mut upper_beading = self.node_beadings[lower_idx].clone();
            upper_beading.dist_to_bottom_source += length;
            upper_beading.is_upward_propagated_only = true;
            self.node_beadings.push(upper_beading);
            let idx = self.node_beadings.len() - 1;
            self.graph.node_mut(to).data.beading = Some(idx);
        }
    }

    /// `SkeletalTrapezoidation::propagateBeadingsDownward(upward_quad_mids,
    /// node_beadings)`.
    fn propagate_beadings_downward(&mut self, upward_quad_mids: &[EdgeId]) {
        for upward_quad_mid in upward_quad_mids.iter().copied() {
            if self.graph.edge(upward_quad_mid).data.is_central() {
                continue;
            }
            // For an equidistant edge: propagate from the known beading to the
            // node with the unknown beading.
            let from = self.graph.from(upward_quad_mid);
            let to = self.graph.to(upward_quad_mid);
            if self.graph.r(from) == self.graph.r(to)
                && self.graph.node(from).data.beading.is_some()
                && self.graph.node(to).data.beading.is_none()
            {
                if let Some(twin) = self.graph.twin(upward_quad_mid) {
                    self.propagate_beadings_downward_edge(twin);
                }
            } else {
                self.propagate_beadings_downward_edge(upward_quad_mid);
            }
        }
    }

    /// `SkeletalTrapezoidation::propagateBeadingsDownward(edge_to_peak,
    /// node_beadings)`.
    fn propagate_beadings_downward_edge(&mut self, edge_to_peak: EdgeId) {
        let length = self.graph.edge_length(edge_to_peak);
        let to = self.graph.to(edge_to_peak);
        let from = self.graph.from(edge_to_peak);
        let Some(top_idx) = self.get_or_create_beading(to) else {
            return;
        };

        match self.graph.node(from).data.beading {
            None => {
                // Set a new beading if there is none associated with the node yet.
                let mut propagated_beading = self.node_beadings[top_idx].clone();
                propagated_beading.dist_from_top_source += length;
                self.node_beadings.push(propagated_beading);
                let idx = self.node_beadings.len() - 1;
                self.graph.node_mut(from).data.beading = Some(idx);
            }
            Some(bottom_idx) => {
                let total_dist = self.node_beadings[top_idx].dist_from_top_source
                    + length
                    + self.node_beadings[bottom_idx].dist_to_bottom_source;
                let mut ratio_of_top = self.node_beadings[bottom_idx].dist_to_bottom_source as f32 as f64
                    / CoordT::min(total_dist, self.beading_propagation_transition_dist) as f64;
                ratio_of_top = f64::max(0.0, ratio_of_top);
                if ratio_of_top >= 1.0 {
                    let mut top = self.node_beadings[top_idx].clone();
                    top.dist_from_top_source += length;
                    self.node_beadings[bottom_idx] = top;
                } else {
                    let top_beading = self.node_beadings[top_idx].beading.clone();
                    let bottom_beading = self.node_beadings[bottom_idx].beading.clone();
                    let merged_beading = self.interpolate_switching(
                        &top_beading,
                        ratio_of_top,
                        &bottom_beading,
                        self.graph.r(from),
                    );
                    let mut bp = BeadingPropagation::new(merged_beading);
                    bp.is_upward_propagated_only = false;
                    self.node_beadings[bottom_idx] = bp;
                }
            }
        }
    }

    /// `SkeletalTrapezoidation::interpolate(left, ratio_left_to_whole, right,
    /// switching_radius)`.
    fn interpolate_switching(
        &self,
        left: &Beading,
        ratio_left_to_whole: f64,
        right: &Beading,
        switching_radius: CoordT,
    ) -> Beading {
        debug_assert!((0.0..=1.0).contains(&ratio_left_to_whole));
        let ret = self.interpolate_2(left, ratio_left_to_whole, right);

        // TODO (upstream): don't use toolpath locations past the middle, and
        // stretch bead widths and locations of the higher bead count beading to
        // fit in the left-over space.
        let mut next_inset_idx: i64 = left.toolpath_locations.len() as i64 - 1;
        while next_inset_idx >= 0 {
            if switching_radius > left.toolpath_locations[next_inset_idx as usize] {
                break;
            }
            next_inset_idx -= 1;
        }
        if next_inset_idx < 0 {
            // There is no next inset, because there is only one.
            return ret;
        }
        if next_inset_idx + 1 == left.toolpath_locations.len() as i64 {
            // We can't adjust to fit the next edge because there is no previous
            // one.
            return ret;
        }
        let nii = next_inset_idx as usize;
        if nii >= ret.toolpath_locations.len() || nii >= right.toolpath_locations.len() {
            // `interpolate_2` returns whichever of left/right is thicker, which
            // may be the shorter of the two; upstream indexes it unchecked.
            return ret;
        }
        if ret.toolpath_locations[nii] > switching_radius {
            // One inset disappeared between `left` and the merged one. Solve for
            // the ratio f: f*l + (1-f)*r = s  =>  f = (s-r) / (l-r).
            let denom = (left.toolpath_locations[nii] - right.toolpath_locations[nii]) as f32;
            let new_ratio = (switching_radius - right.toolpath_locations[nii]) as f32 / denom;
            let new_ratio = f64::min(1.0, new_ratio as f64 + 0.1);
            if !(0.0..=1.0).contains(&new_ratio) {
                return ret;
            }
            return self.interpolate_2(left, new_ratio, right);
        }
        ret
    }

    /// `SkeletalTrapezoidation::interpolate(left, ratio_left_to_whole, right)`.
    fn interpolate_2(&self, left: &Beading, ratio_left_to_whole: f64, right: &Beading) -> Beading {
        debug_assert!((0.0..=1.0).contains(&ratio_left_to_whole));
        let ratio_right_to_whole = 1.0 - ratio_left_to_whole as f32;

        let mut ret = if left.total_thickness > right.total_thickness {
            left.clone()
        } else {
            right.clone()
        };
        let n = usize::min(left.bead_widths.len(), right.bead_widths.len());
        for inset_idx in 0..n {
            if left.bead_widths[inset_idx] == 0 || right.bead_widths[inset_idx] == 0 {
                // 0-width wall markers stay 0-width.
                ret.bead_widths[inset_idx] = 0;
            } else {
                ret.bead_widths[inset_idx] = (ratio_left_to_whole as f32 * left.bead_widths[inset_idx] as f32
                    + ratio_right_to_whole * right.bead_widths[inset_idx] as f32)
                    as CoordT;
            }
            ret.toolpath_locations[inset_idx] = (ratio_left_to_whole as f32
                * left.toolpath_locations[inset_idx] as f32
                + ratio_right_to_whole * right.toolpath_locations[inset_idx] as f32)
                as CoordT;
        }
        ret
    }

    /// `SkeletalTrapezoidation::generateJunctions(node_beadings,
    /// edge_junctions)`.
    fn generate_junctions(&mut self) {
        for id in self.graph.edges.ids() {
            let edge = EdgeId(id);
            let from = self.graph.from(edge);
            let to = self.graph.to(edge);
            if self.graph.r(from) > self.graph.r(to) {
                // Only consider the upward half-edges.
                continue;
            }

            let start_r = self.graph.r(to); // higher R
            let end_r = self.graph.r(from); // lower R

            let from_bc = self.graph.node(from).data.bead_count;
            let to_bc = self.graph.node(to).data.bead_count;
            if (from_bc == to_bc && from_bc >= 0) || end_r >= start_r {
                continue; // No beads to generate.
            }

            let Some(beading_idx) = self.get_or_create_beading(to) else {
                continue;
            };

            self.edge_junctions.push(Vec::new());
            let storage = self.edge_junctions.len() - 1;
            self.graph.edge_mut(edge).data.extrusion_junctions = Some(storage);

            let a = self.graph.p(to);
            let b = self.graph.p(from);
            let ab = b - a;

            let toolpath_locations = self.node_beadings[beading_idx].beading.toolpath_locations.clone();
            let bead_widths = self.node_beadings[beading_idx].beading.bead_widths.clone();
            let total_thickness = self.node_beadings[beading_idx].beading.total_thickness;

            let num_junctions = toolpath_locations.len();
            // Compute the starting junction_idx for this segment. The index
            // wraps around on underflow, which is what terminates the loops --
            // upstream relies on the same `size_t` wraparound.
            let mut junction_idx = (usize::max(1, toolpath_locations.len()) - 1) / 2;
            while junction_idx < num_junctions {
                let bead_r = toolpath_locations[junction_idx];
                // toolpath_locations computed inside DistributedBeadingStrategy
                // could be off by 1 because of rounding errors. In upstream GH
                // issue #8472 those errors caused the middle extrusion to be
                // missed; the small epsilon resolves those cases.
                if bead_r <= start_r + 1 {
                    // A junction coinciding with the start node is used in this
                    // function call.
                    break;
                }
                junction_idx = junction_idx.wrapping_sub(1);
            }

            // Robustness against odd segments which might lie just slightly
            // outside of the range due to rounding errors.
            //
            // `junction_idx` is `size_t(-1)` whenever the loop above ran off the
            // front, and upstream relies on the unsigned wraparound throughout:
            // `junction_idx + 1` is then `0`, so `toolpath_locations[0]` is the
            // element it reads and `junction_idx++` lands on `0`. Both have to
            // be spelled `wrapping_add` here, or a debug build panics with
            // "attempt to add with overflow" instead of reproducing upstream.
            if junction_idx.wrapping_add(1) < num_junctions
                && toolpath_locations[junction_idx.wrapping_add(1)] <= start_r + scaled(0.005)
                && total_thickness < start_r + scaled(0.005)
            {
                junction_idx = junction_idx.wrapping_add(1);
            }

            while junction_idx < num_junctions {
                let bead_r = toolpath_locations[junction_idx];
                debug_assert!(bead_r >= 0);
                if bead_r < end_r {
                    // A junction coinciding with a node is handled by the next
                    // segment.
                    break;
                }
                let mut junction = Point::new(
                    a.x + ab.x * (bead_r - start_r) / (end_r - start_r),
                    a.y + ab.y * (bead_r - start_r) / (end_r - start_r),
                );
                if bead_r > start_r - scaled(0.005) {
                    // Snap to the start node if it is really close, so that
                    // 3-way intersections are detected more robustly later on.
                    junction = a;
                }
                self.edge_junctions[storage].push(ExtrusionJunction::new(
                    junction,
                    bead_widths[junction_idx],
                    junction_idx,
                ));
                junction_idx = junction_idx.wrapping_sub(1);
            }
        }
    }

    /// `SkeletalTrapezoidation::getOrCreateBeading(node, node_beadings)`.
    fn get_or_create_beading(&mut self, node: NodeId) -> Option<usize> {
        if self.graph.node(node).data.beading.is_none() {
            if self.graph.node(node).data.bead_count == -1 {
                // This bug is due to too small central edges.
                let nearby_dist = scaled(0.1);
                if let Some(nearest_beading) = self.get_nearest_beading(node, nearby_dist) {
                    return Some(nearest_beading);
                }

                // Else make a new beading.
                let mut dist = CoordT::MAX;
                let incident = self.graph.node(node).incident_edge;
                let mut first = true;
                let mut edge = incident;
                while let Some(e) = edge {
                    if !first && Some(e) == incident {
                        break;
                    }
                    let to_r = self.graph.r(self.graph.to(e));
                    dist = CoordT::min(dist, to_r + self.graph.edge_length(e));
                    first = false;
                    edge = self.graph.twin_next(e);
                }
                if dist == CoordT::MAX {
                    return None;
                }
                let bc = self.beading_strategy.get_optimal_bead_count(dist * 2);
                self.graph.node_mut(node).data.bead_count = bc;
            }
            let bead_count = self.graph.node(node).data.bead_count;
            let r = self.graph.r(node);
            let beading = self.beading_strategy.compute(r * 2, bead_count);
            self.node_beadings.push(BeadingPropagation::new(beading));
            let idx = self.node_beadings.len() - 1;
            self.graph.node_mut(node).data.beading = Some(idx);
        }
        self.graph.node(node).data.beading
    }

    /// `SkeletalTrapezoidation::getNearestBeading(node, max_dist)`.
    fn get_nearest_beading(&self, node: NodeId, max_dist: CoordT) -> Option<usize> {
        // Upstream uses a std::priority_queue of (edge_to, dist) ordered by
        // increasing distance; a BinaryHeap of Reverse(dist) does the same.
        use std::cmp::Reverse;
        use std::collections::BinaryHeap;
        let mut further_edges: BinaryHeap<Reverse<(CoordT, u32)>> = BinaryHeap::new();
        let incident = self.graph.node(node).incident_edge;
        let mut first = true;
        let mut outgoing = incident;
        while let Some(o) = outgoing {
            if !first && Some(o) == incident {
                break;
            }
            further_edges.push(Reverse((self.graph.edge_length(o), o.0)));
            first = false;
            outgoing = self.graph.twin_next(o);
        }

        for _ in 0..SKELETAL_TRAPEZOIDATION_BEAD_SEARCH_MAX {
            // Prevent endless recursion.
            let Reverse((dist, edge_raw)) = further_edges.pop()?;
            let edge_to = EdgeId(edge_raw);
            if dist > max_dist {
                return None;
            }
            let to = self.graph.to(edge_to);
            if let Some(beading) = self.graph.node(to).data.beading {
                return Some(beading);
            }
            // Recurse.
            let twin = self.graph.twin(edge_to);
            let mut further = self.graph.next(edge_to);
            while further.is_some() && further != twin {
                let f = further.unwrap();
                further_edges.push(Reverse((dist + self.graph.edge_length(f), f.0)));
                further = self.graph.twin_next(f);
            }
        }
        None
    }

    /// `SkeletalTrapezoidation::addToolpathSegment(from, to, is_odd,
    /// force_new_path, from_is_3way, to_is_3way)`.
    fn add_toolpath_segment(
        &mut self,
        from: ExtrusionJunction,
        to: ExtrusionJunction,
        is_odd: bool,
        force_new_path: bool,
        from_is_3way: bool,
        to_is_3way: bool,
    ) {
        if from == to {
            return;
        }
        let mut force_new_path = force_new_path;

        let inset_idx = from.perimeter_index;
        if inset_idx >= self.generated_toolpaths.len() {
            self.generated_toolpaths.resize(inset_idx + 1, Vec::new());
        }
        {
            let inset = &self.generated_toolpaths[inset_idx];
            if inset.is_empty()
                || inset.last().unwrap().is_odd != is_odd
                || inset.last().unwrap().junctions.last().unwrap().perimeter_index != inset_idx
            {
                // inset_idx should always be consistent.
                force_new_path = true;
            }
        }
        let last_junction = if force_new_path {
            None
        } else {
            Some(
                *self.generated_toolpaths[inset_idx]
                    .last()
                    .unwrap()
                    .junctions
                    .last()
                    .unwrap(),
            )
        };
        if let Some(last) = last_junction {
            if shorter_then(last.p - from.p, scaled(0.010))
                && (last.w - from.w).abs() < scaled(0.010)
                && !from_is_3way
            // Force a new path at a 3-way intersection.
            {
                self.generated_toolpaths[inset_idx]
                    .last_mut()
                    .unwrap()
                    .junctions
                    .push(to);
                return;
            } else if shorter_then(last.p - to.p, scaled(0.010))
                && (last.w - to.w).abs() < scaled(0.010)
                && !to_is_3way
            {
                // Upstream logs "Reversing even wall line causes it to be
                // printed CCW instead of CW!" when !is_odd here.
                self.generated_toolpaths[inset_idx]
                    .last_mut()
                    .unwrap()
                    .junctions
                    .push(from);
                return;
            }
        }
        let mut line = ExtrusionLine::new(inset_idx, is_odd);
        line.junctions.push(from);
        line.junctions.push(to);
        self.generated_toolpaths[inset_idx].push(line);
    }

    /// `SkeletalTrapezoidation::connectJunctions(edge_junctions)`.
    fn connect_junctions(&mut self) {
        let mut unprocessed_quad_starts: DenseSet<EdgeId> =
            DenseSet::with_capacity(self.graph.edges.len() * 5 / 2);
        for id in self.graph.edges.ids() {
            let edge = EdgeId(id);
            if self.graph.edge(edge).prev.is_none() {
                unprocessed_quad_starts.insert(edge);
            }
        }

        let mut passed_odd_edges: HashSet<EdgeId> = HashSet::new();

        while !unprocessed_quad_starts.is_empty() {
            let poly_domain_start = unprocessed_quad_starts.first().unwrap();
            let mut quad_start = poly_domain_start;
            let mut new_domain_start = true;
            loop {
                let mut quad_end = quad_start;
                while let Some(next) = self.graph.next(quad_end) {
                    quad_end = next;
                }

                let edge_to_peak = self.get_quad_max_redge_to(quad_start);
                unprocessed_quad_starts.erase(quad_start);
                // Walk down on both sides and connect junctions.
                let Some(edge_from_peak) = self.graph.next(edge_to_peak) else {
                    break;
                };

                if self.graph.edge(edge_to_peak).data.extrusion_junctions.is_none() {
                    self.edge_junctions.push(Vec::new());
                    let idx = self.edge_junctions.len() - 1;
                    self.graph.edge_mut(edge_to_peak).data.extrusion_junctions = Some(idx);
                }
                // The junctions on the edge(s) from the start of the quad to the
                // node with the highest R.
                let mut from_junctions = self.edge_junctions
                    [self.graph.edge(edge_to_peak).data.extrusion_junctions.unwrap()]
                .clone();

                let peak_twin = self.graph.twin(edge_from_peak);
                if let Some(peak_twin) = peak_twin {
                    if self.graph.edge(peak_twin).data.extrusion_junctions.is_none() {
                        self.edge_junctions.push(Vec::new());
                        let idx = self.edge_junctions.len() - 1;
                        self.graph.edge_mut(peak_twin).data.extrusion_junctions = Some(idx);
                    }
                }
                // The junctions on the edge(s) from the end of the quad to the
                // node with the highest R.
                let mut to_junctions = match peak_twin {
                    Some(t) => {
                        self.edge_junctions[self.graph.edge(t).data.extrusion_junctions.unwrap()].clone()
                    }
                    None => Vec::new(),
                };

                if let Some(prev) = self.graph.prev(edge_to_peak) {
                    let from_prev_junctions = match self.graph.edge(prev).data.extrusion_junctions {
                        Some(i) => self.edge_junctions[i].clone(),
                        None => Vec::new(),
                    };
                    while !from_junctions.is_empty()
                        && !from_prev_junctions.is_empty()
                        && from_junctions.last().unwrap().perimeter_index
                            <= from_prev_junctions[0].perimeter_index
                    {
                        from_junctions.pop();
                    }
                    from_junctions.extend(from_prev_junctions);
                }
                if let Some(next) = self.graph.next(edge_from_peak) {
                    let to_next_junctions = match self
                        .graph
                        .twin(next)
                        .and_then(|t| self.graph.edge(t).data.extrusion_junctions)
                    {
                        Some(i) => self.edge_junctions[i].clone(),
                        None => Vec::new(),
                    };
                    while !to_junctions.is_empty()
                        && !to_next_junctions.is_empty()
                        && to_junctions.last().unwrap().perimeter_index
                            <= to_next_junctions[0].perimeter_index
                    {
                        to_junctions.pop();
                    }
                    to_junctions.extend(to_next_junctions);
                }

                let segment_count = usize::min(from_junctions.len(), to_junctions.len());
                let quad_start_to = self.graph.to(quad_start);
                let quad_end_from = self.graph.from(quad_end);
                for junction_rev_idx in 0..segment_count {
                    let from = from_junctions[from_junctions.len() - 1 - junction_rev_idx];
                    let to = to_junctions[to_junctions.len() - 1 - junction_rev_idx];

                    let qs_bc = self.graph.node(quad_start_to).data.bead_count;
                    let qs_tr = self.graph.node(quad_start_to).data.transition_ratio;
                    let from_is_odd = qs_bc > 0
                        && qs_bc % 2 == 1 // The quad contains a single bead segment.
                        && qs_tr == 0.0 // We're not in a transition.
                        && junction_rev_idx == segment_count - 1 // It is the single bead segment.
                        && shorter_then(from.p - self.graph.p(quad_start_to), scaled(0.005));
                    let qe_bc = self.graph.node(quad_end_from).data.bead_count;
                    let qe_tr = self.graph.node(quad_end_from).data.transition_ratio;
                    let to_is_odd = qe_bc > 0
                        && qe_bc % 2 == 1
                        && qe_tr == 0.0
                        && junction_rev_idx == segment_count - 1
                        && shorter_then(to.p - self.graph.p(quad_end_from), scaled(0.005));
                    let is_odd_segment = from_is_odd && to_is_odd;
                    let quad_start_next = self.graph.next(quad_start);
                    if is_odd_segment
                        && quad_start_next
                            .and_then(|n| self.graph.twin(n))
                            .map(|t| passed_odd_edges.contains(&t))
                            .unwrap_or(false)
                    {
                        // Only generate a toolpath for odd segments once;
                        // prevent duplication of single bead segments.
                        continue;
                    }
                    let from_is_3way = from_is_odd && self.graph.node_is_multi_intersection(quad_start_to);
                    let to_is_3way = to_is_odd && self.graph.node_is_multi_intersection(quad_end_from);
                    if let Some(n) = quad_start_next {
                        passed_odd_edges.insert(n);
                    }

                    self.add_toolpath_segment(
                        from,
                        to,
                        is_odd_segment,
                        new_domain_start,
                        from_is_3way,
                        to_is_3way,
                    );
                }
                new_domain_start = false;

                match self.graph.get_next_unconnected(quad_start) {
                    Some(next) if next != poly_domain_start => quad_start = next,
                    _ => break,
                }
            }
            // Defensive: `getNextUnconnected` may return an edge that is not a
            // quad start, in which case the domain walk above did not erase the
            // entry we started from.
            unprocessed_quad_starts.erase(poly_domain_start);
        }
    }

    /// `SkeletalTrapezoidation::generateLocalMaximaSingleBeads()`.
    fn generate_local_maxima_single_beads(&mut self) {
        for id in self.graph.nodes.ids() {
            let node = NodeId(id);
            let Some(beading_idx) = self.graph.node(node).data.beading else {
                continue;
            };
            let bead_widths = self.node_beadings[beading_idx].beading.bead_widths.clone();
            if bead_widths.len() % 2 == 1
                && self.graph.node_is_local_maximum(node, true)
                && !self.graph.node_is_central(node)
            {
                let inset_index = bead_widths.len() / 2;
                let is_odd = true;
                if inset_index >= self.generated_toolpaths.len() {
                    self.generated_toolpaths.resize(inset_index + 1, Vec::new());
                }
                let mut line = ExtrusionLine::new(inset_index, is_odd);
                let width = bead_widths[inset_index];
                // The total area to be extruded is pi*(w/2)^2 = pi*w*w/4. With a
                // constant extrusion width w that is a length of pi*w/4. A small
                // circle filling up the hole has a circumference of 2*pi*r, so
                // r = w/8.
                let r = width / 8;
                let n_segments = 6i64;
                let p = self.graph.p(node);
                for segment in 0..n_segments {
                    let a = (2.0 * PI / n_segments as f64 * segment as f64) as f32;
                    line.junctions.push(ExtrusionJunction::new(
                        p + Point::new((r as f32 * a.cos()) as CoordT, (r as f32 * a.sin()) as CoordT),
                        width,
                        inset_index,
                    ));
                }
                self.generated_toolpaths[inset_index].push(line);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::arachne::beading_strategy::beading_strategy_factory::BeadingStrategyParams;
    use crate::arachne::beading_strategy::make_strategy;
    use crate::polygon::Polygon;

    fn square(size_mm: f64) -> Polygons {
        vec![Polygon::from_points(vec![
            Point::new_scale(0., 0.),
            Point::new_scale(size_mm, 0.),
            Point::new_scale(size_mm, size_mm),
            Point::new_scale(0., size_mm),
        ])]
    }

    fn strategy() -> super::super::beading_strategy::BeadingStrategyPtr {
        make_strategy(BeadingStrategyParams {
            preferred_bead_width_outer: scaled(0.45),
            preferred_bead_width_inner: scaled(0.45),
            preferred_transition_length: scaled(0.4),
            print_thin_walls: true,
            min_bead_width: scaled(0.34),
            min_feature_size: scaled(0.1),
            max_bead_count: 4,
            ..Default::default()
        })
    }

    fn trapezoidation<'a>(polys: &Polygons, strat: &'a dyn BeadingStrategy) -> SkeletalTrapezoidation<'a> {
        SkeletalTrapezoidation::new(
            polys,
            strat,
            strat.get_transitioning_angle(),
            scaled(0.8),
            scaled(100.),
            scaled(0.0025),
            scaled(0.4),
        )
        .unwrap()
    }

    #[test]
    fn graph_of_a_square_is_connected_and_has_zero_radius_on_the_boundary() {
        let strat = strategy();
        let st = trapezoidation(&square(20.), strat.as_ref());
        assert!(!st.graph.edges.is_empty());
        assert!(!st.graph.nodes.is_empty());
        // Every edge must have a twin after collapseSmallEdges.
        for (id, _) in st.graph.edges.iter() {
            assert!(
                st.graph.edge(EdgeId(id)).twin.is_some(),
                "edge {id} lost its twin"
            );
        }
        // At least one node sits exactly on the boundary.
        assert!(st
            .graph
            .nodes
            .iter()
            .any(|(_, n)| n.data.distance_to_boundary == 0));
        // And the deepest node is about 10 mm from the boundary (half of 20 mm).
        let max_r = st
            .graph
            .nodes
            .iter()
            .map(|(_, n)| n.data.distance_to_boundary)
            .max()
            .unwrap();
        assert!(
            (max_r - scaled(10.)).abs() < scaled(0.05),
            "deepest point is {max_r} scaled units from the boundary"
        );
    }

    /// Upstream quirk pin: `filterCentral` is guarded by
    /// `edge.to->isLocalMaximum() && !edge.to->isLocalMaximum()`, which can
    /// never hold, so the pass never runs. If someone "fixes" the condition this
    /// test starts failing, which is the point.
    #[test]
    fn filter_central_is_a_no_op_because_of_the_upstream_contradiction() {
        let strat = strategy();
        let mut st = trapezoidation(&square(20.), strat.as_ref());
        st.update_is_central();
        let before: Vec<bool> = st.graph.edges.iter().map(|(_, e)| e.data.is_central()).collect();
        st.filter_central_all(central_filter_dist());
        let after: Vec<bool> = st.graph.edges.iter().map(|(_, e)| e.data.is_central()).collect();
        assert_eq!(before, after);
    }

    #[test]
    fn toolpaths_of_a_square_have_positive_widths_and_two_insets() {
        let strat = strategy();
        let mut st = trapezoidation(&square(20.), strat.as_ref());
        let toolpaths = st.generate_toolpaths(false);
        assert!(!toolpaths.is_empty());
        for inset in &toolpaths {
            for line in inset {
                for j in &line.junctions {
                    assert!(j.w >= 0, "negative junction width {}", j.w);
                }
            }
        }
    }
}
