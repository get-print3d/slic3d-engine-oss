//! Port of libslic3r/Arachne/SkeletalTrapezoidationEdge.hpp,
//! SkeletalTrapezoidationJoint.hpp and SkeletalTrapezoidationGraph.{hpp,cpp}
//! (OrcaSlicer v2.3.2), plus the `utils/HalfEdge*.hpp` base templates they
//! instantiate.
//!
//! See the `arachne` module docs for why the graph is an arena of ids rather
//! than the upstream intrusive pointer graph.
//!
//! The `std::shared_ptr`/`std::weak_ptr` side tables on edges and nodes
//! (`transitions`, `transition_ends`, `extrusion_junctions`, `beading`) are
//! `Option<usize>` handles here; the storage lives in
//! [`super::skeletal_trapezoidation::SkeletalTrapezoidation`], mirroring
//! upstream's `ptr_vector_t` locals that keep the objects alive while the graph
//! only holds weak references. A handle is therefore only meaningful together
//! with the storage it indexes, exactly as a `weak_ptr` is only meaningful while
//! its `ptr_vector_t` is in scope.

use crate::libslic3r::CoordT;
use crate::line::{line_alg, Line};
use crate::point::{shorter_then, vec2_less, Point};

use super::list_arena::{ArenaIdx, ListArena};

/// Handle of an edge in [`SkeletalTrapezoidationGraph::edges`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct EdgeId(pub ArenaIdx);

/// Handle of a node in [`SkeletalTrapezoidationGraph::nodes`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct NodeId(pub ArenaIdx);

/// `SkeletalTrapezoidationEdge::EdgeType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EdgeType {
    /// From the Voronoi diagram.
    Normal = 0,
    /// Introduced into the Voronoi diagram in order to make the gMAT.
    ExtraVd = 1,
    /// Introduced into the Voronoi diagram in order to make the gMAT.
    TransitionEnd = 2,
}

/// `SkeletalTrapezoidationEdge::Central`: tri-state, `Unknown` until computed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Central {
    Unknown,
    No,
    Yes,
}

/// `SkeletalTrapezoidationEdge::TransitionMiddle`.
#[derive(Clone, Copy, Debug)]
pub struct TransitionMiddle {
    /// Position along the edge, measured from `edge.from.p`.
    pub pos: CoordT,
    pub lower_bead_count: i32,
    /// The feature radius at which this transition is placed.
    pub feature_radius: CoordT,
}

impl TransitionMiddle {
    pub fn new(pos: CoordT, lower_bead_count: i32, feature_radius: CoordT) -> Self {
        TransitionMiddle {
            pos,
            lower_bead_count,
            feature_radius,
        }
    }
}

/// `SkeletalTrapezoidationEdge::TransitionEnd`.
#[derive(Clone, Copy, Debug)]
pub struct TransitionEnd {
    /// Position along the edge, measured from `edge.from.p`, where the edge is
    /// always the half edge oriented from lower to higher R.
    pub pos: CoordT,
    pub lower_bead_count: i32,
    /// Whether this is the end of the transition with the lower bead count.
    pub is_lower_end: bool,
}

impl TransitionEnd {
    pub fn new(pos: CoordT, lower_bead_count: i32, is_lower_end: bool) -> Self {
        TransitionEnd {
            pos,
            lower_bead_count,
            is_lower_end,
        }
    }
}

/// `Slic3r::Arachne::SkeletalTrapezoidationEdge`.
#[derive(Clone, Debug)]
pub struct SkeletalTrapezoidationEdge {
    pub edge_type: EdgeType,
    /// Whether the edge is significant, i.e. whether the source segments make a
    /// sharp angle. `Unknown` until [`updateIsCentral`] has run.
    is_central: Central,
    /// Handle into the owner's transition-middle storage.
    pub transitions: Option<usize>,
    /// Handle into the owner's transition-end storage.
    pub transition_ends: Option<usize>,
    /// Handle into the owner's extrusion-junction storage.
    pub extrusion_junctions: Option<usize>,
}

impl Default for SkeletalTrapezoidationEdge {
    fn default() -> Self {
        Self::new(EdgeType::Normal)
    }
}

impl SkeletalTrapezoidationEdge {
    pub fn new(edge_type: EdgeType) -> Self {
        SkeletalTrapezoidationEdge {
            edge_type,
            is_central: Central::Unknown,
            transitions: None,
            transition_ends: None,
            extrusion_junctions: None,
        }
    }

    /// `SkeletalTrapezoidationEdge::isCentral()`.
    ///
    /// Upstream asserts that the flag has been computed, but `updateIsCentral`
    /// leaves it `UNKNOWN` on any edge that has no twin (it logs a warning and
    /// skips), and those edges are still queried afterwards. In a release build
    /// upstream's `is_central == YES` comparison then simply yields false, which
    /// is what this does; the assert is not reproduced because it would turn an
    /// upstream warning into a panic.
    #[inline]
    pub fn is_central(&self) -> bool {
        self.is_central == Central::Yes
    }

    /// `SkeletalTrapezoidationEdge::setIsCentral(b)`.
    #[inline]
    pub fn set_is_central(&mut self, b: bool) {
        self.is_central = if b { Central::Yes } else { Central::No };
    }

    /// `SkeletalTrapezoidationEdge::centralIsSet()`.
    #[inline]
    pub fn central_is_set(&self) -> bool {
        self.is_central != Central::Unknown
    }
}

/// `SkeletalTrapezoidationJoint::BeadingPropagation`.
#[derive(Clone, Debug)]
pub struct BeadingPropagation {
    pub beading: super::beading_strategy::Beading,
    pub dist_to_bottom_source: CoordT,
    pub dist_from_top_source: CoordT,
    pub is_upward_propagated_only: bool,
}

impl BeadingPropagation {
    pub fn new(beading: super::beading_strategy::Beading) -> Self {
        BeadingPropagation {
            beading,
            dist_to_bottom_source: 0,
            dist_from_top_source: 0,
            is_upward_propagated_only: false,
        }
    }
}

/// `Slic3r::Arachne::SkeletalTrapezoidationJoint`.
#[derive(Clone, Debug)]
pub struct SkeletalTrapezoidationJoint {
    pub distance_to_boundary: CoordT,
    pub bead_count: CoordT,
    /// The distance near the skeleton to leave free because this joint is in the
    /// middle of a transition, as a fraction of the inner bead width of the bead
    /// at the higher transition.
    pub transition_ratio: f32,
    /// Handle into the owner's beading storage.
    pub beading: Option<usize>,
}

impl Default for SkeletalTrapezoidationJoint {
    fn default() -> Self {
        SkeletalTrapezoidationJoint {
            distance_to_boundary: -1,
            bead_count: -1,
            transition_ratio: 0.0,
            beading: None,
        }
    }
}

/// `Slic3r::Arachne::STHalfEdge` without its pointer soup.
#[derive(Clone, Debug)]
pub struct Edge {
    pub data: SkeletalTrapezoidationEdge,
    pub twin: Option<EdgeId>,
    pub next: Option<EdgeId>,
    pub prev: Option<EdgeId>,
    pub from: Option<NodeId>,
    pub to: Option<NodeId>,
}

impl Edge {
    pub fn new(data: SkeletalTrapezoidationEdge) -> Self {
        Edge {
            data,
            twin: None,
            next: None,
            prev: None,
            from: None,
            to: None,
        }
    }
}

/// `Slic3r::Arachne::STHalfEdgeNode`.
#[derive(Clone, Debug)]
pub struct Node {
    pub data: SkeletalTrapezoidationJoint,
    pub p: Point,
    pub incident_edge: Option<EdgeId>,
}

impl Node {
    pub fn new(data: SkeletalTrapezoidationJoint, p: Point) -> Self {
        Node {
            data,
            p,
            incident_edge: None,
        }
    }
}

/// `Slic3r::Arachne::SkeletalTrapezoidationGraph`.
#[derive(Debug, Default)]
pub struct SkeletalTrapezoidationGraph {
    pub edges: ListArena<Edge>,
    pub nodes: ListArena<Node>,
}

impl SkeletalTrapezoidationGraph {
    pub fn new() -> Self {
        Self::default()
    }

    // -- raw accessors ------------------------------------------------------

    #[inline]
    pub fn edge(&self, e: EdgeId) -> &Edge {
        self.edges.get(e.0)
    }
    #[inline]
    pub fn edge_mut(&mut self, e: EdgeId) -> &mut Edge {
        self.edges.get_mut(e.0)
    }
    #[inline]
    pub fn node(&self, n: NodeId) -> &Node {
        self.nodes.get(n.0)
    }
    #[inline]
    pub fn node_mut(&mut self, n: NodeId) -> &mut Node {
        self.nodes.get_mut(n.0)
    }

    #[inline]
    pub fn twin(&self, e: EdgeId) -> Option<EdgeId> {
        self.edge(e).twin
    }
    #[inline]
    pub fn next(&self, e: EdgeId) -> Option<EdgeId> {
        self.edge(e).next
    }
    #[inline]
    pub fn prev(&self, e: EdgeId) -> Option<EdgeId> {
        self.edge(e).prev
    }
    /// `edge->from` -- the graph is always built with both ends set.
    #[inline]
    pub fn from(&self, e: EdgeId) -> NodeId {
        self.edge(e).from.expect("edge without a from node")
    }
    /// `edge->to`.
    #[inline]
    pub fn to(&self, e: EdgeId) -> NodeId {
        self.edge(e).to.expect("edge without a to node")
    }
    #[inline]
    pub fn p(&self, n: NodeId) -> Point {
        self.node(n).p
    }
    #[inline]
    pub fn r(&self, n: NodeId) -> CoordT {
        self.node(n).data.distance_to_boundary
    }
    /// Length of an edge in scaled units.
    #[inline]
    pub fn edge_length(&self, e: EdgeId) -> CoordT {
        (self.p(self.to(e)) - self.p(self.from(e))).norm() as CoordT
    }

    /// `edge->twin->next`, the rotation step used by every "walk around a node"
    /// loop upstream.
    #[inline]
    pub fn twin_next(&self, e: EdgeId) -> Option<EdgeId> {
        self.twin(e).and_then(|t| self.next(t))
    }

    // -- STHalfEdge ---------------------------------------------------------

    /// `STHalfEdge::canGoUp(strict)`.
    ///
    /// Upstream dereferences `next` without a null check inside the recursion;
    /// a null `next` there would be undefined behaviour, so this port stops the
    /// walk instead (there is no outgoing edge left to climb).
    pub fn can_go_up(&self, e: EdgeId, strict: bool) -> bool {
        let to_r = self.r(self.to(e));
        let from_r = self.r(self.from(e));
        if to_r > from_r {
            return true;
        }
        if to_r < from_r || strict {
            return false;
        }

        // Edge is between equidistant vertices; recurse.
        let twin = self.twin(e);
        let mut outgoing = self.next(e);
        while outgoing.is_some() && outgoing != twin {
            let out = outgoing.unwrap();
            if self.can_go_up(out, false) {
                return true;
            }
            let Some(out_twin) = self.twin(out) else {
                return false;
            };
            match self.next(out_twin) {
                // This point is on the boundary?! Should never occur.
                None => return true,
                Some(nxt) => outgoing = Some(nxt),
            }
        }
        false
    }

    /// `STHalfEdge::isUpward()`.
    pub fn is_upward(&self, e: EdgeId) -> bool {
        let to = self.to(e);
        let from = self.from(e);
        if self.r(to) > self.r(from) {
            return true;
        }
        if self.r(to) < self.r(from) {
            return false;
        }

        // Equidistant edge case.
        let forward_up_dist = self.dist_to_go_up(e);
        let backward_up_dist = self.twin(e).and_then(|t| self.dist_to_go_up(t));
        match (forward_up_dist, backward_up_dist) {
            (Some(f), Some(b)) => f < b,
            (Some(_), None) => true,
            (None, Some(_)) => false,
            // Arbitrary ordering, which returns the opposite for the twin edge.
            (None, None) => vec2_less(self.p(to).as_vec2crd(), self.p(from).as_vec2crd()),
        }
    }

    /// `STHalfEdge::distToGoUp()`.
    pub fn dist_to_go_up(&self, e: EdgeId) -> Option<CoordT> {
        let to = self.to(e);
        let from = self.from(e);
        if self.r(to) > self.r(from) {
            return Some(0);
        }
        if self.r(to) < self.r(from) {
            return None;
        }

        // Edge is between equidistant vertices; recurse.
        let mut ret: Option<CoordT> = None;
        let twin = self.twin(e);
        let mut outgoing = self.next(e);
        while outgoing.is_some() && outgoing != twin {
            let out = outgoing.unwrap();
            if let Some(dist_to_up) = self.dist_to_go_up(out) {
                ret = Some(match ret {
                    Some(r) => r.min(dist_to_up),
                    None => dist_to_up,
                });
            }
            let out_twin = self.twin(out)?;
            match self.next(out_twin) {
                // This point is on the boundary?! Should never occur.
                None => return Some(0),
                Some(nxt) => outgoing = Some(nxt),
            }
        }
        ret.map(|r| r + (self.p(to) - self.p(from)).norm() as CoordT)
    }

    /// `STHalfEdge::getNextUnconnected()`.
    pub fn get_next_unconnected(&self, e: EdgeId) -> Option<EdgeId> {
        let mut result = e;
        while let Some(next) = self.next(result) {
            result = next;
            if result == e {
                return None;
            }
        }
        self.twin(result)
    }

    // -- STHalfEdgeNode -----------------------------------------------------

    /// `STHalfEdgeNode::isMultiIntersection()`.
    pub fn node_is_multi_intersection(&self, n: NodeId) -> bool {
        let mut odd_path_count = 0;
        let incident = self.node(n).incident_edge;
        let mut outgoing = incident;
        loop {
            let Some(out) = outgoing else {
                // This is a node on the outside.
                return false;
            };
            if self.edge(out).data.is_central() {
                odd_path_count += 1;
            }
            outgoing = self.twin_next(out);
            if outgoing == incident {
                break;
            }
        }
        odd_path_count > 2
    }

    /// `STHalfEdgeNode::isCentral()`.
    pub fn node_is_central(&self, n: NodeId) -> bool {
        let incident = self.node(n).incident_edge;
        let mut edge = incident;
        while let Some(e) = edge {
            if self.edge(e).data.is_central() {
                return true;
            }
            let Some(twin) = self.twin(e) else { return false };
            edge = self.next(twin);
            if edge == incident {
                break;
            }
        }
        false
    }

    /// `STHalfEdgeNode::isLocalMaximum(strict)`.
    pub fn node_is_local_maximum(&self, n: NodeId, strict: bool) -> bool {
        if self.node(n).data.distance_to_boundary == 0 {
            return false;
        }

        let incident = self.node(n).incident_edge;
        let mut edge = incident;
        while let Some(e) = edge {
            if self.can_go_up(e, strict) {
                return false;
            }
            let Some(twin) = self.twin(e) else { return false };
            let next = self.next(twin);
            if next.is_none() {
                // This point is on the boundary.
                return false;
            }
            edge = next;
            if edge == incident {
                break;
            }
        }
        true
    }

    // -- SkeletalTrapezoidationGraph ----------------------------------------

    /// `SkeletalTrapezoidationGraph::collapseSmallEdges(snap_dist)`.
    ///
    /// Don't collapse support edges unless the whole quad can be collapsed:
    ///
    /// ```text
    /// o-,
    /// |  "-o
    /// |    | > Don't collapse this edge only.
    /// o    o
    /// ```
    pub fn collapse_small_edges(&mut self, snap_dist: CoordT) {
        let should_collapse = |g: &Self, a: NodeId, b: NodeId| shorter_then(g.p(a) - g.p(b), snap_dist);

        let mut edge_it = self.edges.head();
        while let Some(edge_id) = edge_it {
            if self.edge(EdgeId(edge_id)).prev.is_some() {
                edge_it = self.edges.next_of(edge_id);
                continue;
            }

            let quad_start = EdgeId(edge_id);
            let mut quad_end = quad_start;
            while let Some(next) = self.next(quad_end) {
                quad_end = next;
            }
            let quad_mid = match self.next(quad_start) {
                Some(m) if m != quad_end => Some(m),
                _ => None,
            };

            let mut edge_it_is_updated = false;
            if let Some(quad_mid) = quad_mid {
                let qm_from = self.from(quad_mid);
                let qm_to = self.to(quad_mid);
                if should_collapse(self, qm_from, qm_to) {
                    let Some(qm_twin) = self.twin(quad_mid) else {
                        // Upstream logs "Encountered a quad edge without a twin"
                        // and `continue`s the for-loop without advancing the
                        // iterator, which is an infinite loop; advance instead.
                        edge_it = self.edges.next_of(edge_id);
                        continue;
                    };

                    let mut count = 0;
                    let mut edge_from_3 = Some(quad_end);
                    while let Some(e3) = edge_from_3 {
                        if e3 == qm_twin {
                            break;
                        }
                        self.edge_mut(e3).from = Some(qm_from);
                        if let Some(t) = self.twin(e3) {
                            self.edge_mut(t).to = Some(qm_from);
                        }
                        count += 1;
                        if count > 1000 {
                            break;
                        }
                        edge_from_3 = self.twin_next(e3);
                    }

                    // o-o > collapse top
                    // | |
                    // | |
                    // | |
                    // o o
                    if self.node(qm_from).incident_edge == Some(quad_mid) {
                        let replacement = match self.twin(quad_mid).and_then(|t| self.next(t)) {
                            Some(n) => Some(n),
                            None => self.prev(quad_mid).and_then(|p| self.twin(p)),
                        };
                        self.node_mut(qm_from).incident_edge = replacement;
                    }

                    self.nodes.erase(qm_to.0);

                    let qm_prev = self.prev(quad_mid);
                    let qm_next = self.next(quad_mid);
                    let qt_prev = self.prev(qm_twin);
                    let qt_next = self.next(qm_twin);
                    if let Some(p) = qm_prev {
                        self.edge_mut(p).next = qm_next;
                    }
                    if let Some(n) = qm_next {
                        self.edge_mut(n).prev = qm_prev;
                    }
                    if let Some(n) = qt_next {
                        self.edge_mut(n).prev = qt_prev;
                    }
                    if let Some(p) = qt_prev {
                        self.edge_mut(p).next = qt_next;
                    }

                    self.safely_remove_edge(qm_twin, &mut edge_it, &mut edge_it_is_updated);
                    self.safely_remove_edge(quad_mid, &mut edge_it, &mut edge_it_is_updated);
                }
            }

            //  o-o
            //  | | > collapse sides
            //  o o
            let qs_from = self.from(quad_start);
            let qs_to = self.to(quad_start);
            let qe_from = self.from(quad_end);
            let qe_to = self.to(quad_end);
            if should_collapse(self, qs_from, qe_to) && should_collapse(self, qs_to, qe_from) {
                // Collapse start and end edges and remove the whole cell.
                let qs_twin = self.twin(quad_start);
                let qe_twin = self.twin(quad_end);
                if let Some(t) = qs_twin {
                    self.edge_mut(t).to = Some(qe_to);
                }
                self.node_mut(qe_to).incident_edge = qe_twin;
                if self.node(qe_from).incident_edge == Some(quad_end) {
                    let replacement = match qe_twin.and_then(|t| self.next(t)) {
                        Some(n) => Some(n),
                        None => self.prev(quad_end).and_then(|p| self.twin(p)),
                    };
                    self.node_mut(qe_from).incident_edge = replacement;
                }
                self.nodes.erase(qs_from.0);

                if let (Some(qs_twin), Some(qe_twin)) = (qs_twin, qe_twin) {
                    self.edge_mut(qs_twin).twin = Some(qe_twin);
                    self.edge_mut(qe_twin).twin = Some(qs_twin);
                }
                self.safely_remove_edge(quad_start, &mut edge_it, &mut edge_it_is_updated);
                self.safely_remove_edge(quad_end, &mut edge_it, &mut edge_it_is_updated);
            }
            // If only one side had a collapsible length then the cell on the
            // other side of that edge has to collapse: collapsing that one edge
            // would change the quad_start and/or quad_end of neighbouring cells,
            // which breaks the `!prev == !twin.next` constraint.

            if !edge_it_is_updated {
                edge_it = self.edges.next_of(edge_id);
            }
        }
    }

    /// The `safelyRemoveEdge` lambda of `collapseSmallEdges`: erase an edge and
    /// keep the traversal cursor valid.
    fn safely_remove_edge(
        &mut self,
        to_be_removed: EdgeId,
        current_edge_it: &mut Option<ArenaIdx>,
        edge_it_is_updated: &mut bool,
    ) {
        if !self.edges.is_linked(to_be_removed.0) {
            return;
        }
        if *current_edge_it == Some(to_be_removed.0) {
            *current_edge_it = self.edges.erase(to_be_removed.0);
            *edge_it_is_updated = true;
        } else {
            self.edges.erase(to_be_removed.0);
        }
    }

    /// `SkeletalTrapezoidationGraph::makeRib(prev_edge, start_source_point,
    /// end_source_point)`.
    ///
    /// Adds a rib from `prev_edge->to` perpendicular to the source segment and
    /// leaves `prev_edge` pointing at the rib's back edge.
    pub fn make_rib(&mut self, prev_edge: &mut EdgeId, start_source_point: Point, end_source_point: Point) {
        let prev_to = self.to(*prev_edge);
        let prev_to_p = self.p(prev_to);
        let p = line_alg::distance_to_infinite_squared_with_closest(
            start_source_point,
            end_source_point,
            prev_to_p,
        )
        .1;
        let dist = (prev_to_p - p).norm() as CoordT;
        self.node_mut(prev_to).data.distance_to_boundary = dist;
        debug_assert!(dist >= 0);

        let node = NodeId(
            self.nodes
                .push_front(Node::new(SkeletalTrapezoidationJoint::default(), p)),
        );
        self.node_mut(node).data.distance_to_boundary = 0;

        let forth_edge = EdgeId(
            self.edges
                .push_front(Edge::new(SkeletalTrapezoidationEdge::new(EdgeType::ExtraVd))),
        );
        let back_edge = EdgeId(
            self.edges
                .push_front(Edge::new(SkeletalTrapezoidationEdge::new(EdgeType::ExtraVd))),
        );

        self.edge_mut(*prev_edge).next = Some(forth_edge);
        {
            let e = self.edge_mut(forth_edge);
            e.prev = Some(*prev_edge);
            e.from = Some(prev_to);
            e.to = Some(node);
            e.twin = Some(back_edge);
        }
        {
            let e = self.edge_mut(back_edge);
            e.twin = Some(forth_edge);
            e.from = Some(node);
            e.to = Some(prev_to);
        }
        self.node_mut(node).incident_edge = Some(back_edge);

        *prev_edge = back_edge;
    }

    /// `SkeletalTrapezoidationGraph::insertRib(edge, mid_node)`.
    ///
    /// Returns the first and last edge of the edges replacing `edge`.
    pub fn insert_rib(&mut self, edge: EdgeId, mid_node: NodeId) -> (EdgeId, EdgeId) {
        let edge_before = self.prev(edge);
        let edge_after = self.next(edge);
        let node_before = self.from(edge);
        let node_after = self.to(edge);

        let p = self.p(mid_node);

        let source_segment = self.get_source(edge);
        let px = line_alg::distance_to_squared_with_nearest(source_segment.a, source_segment.b, p).1;
        let dist = (p - px).norm() as CoordT;
        debug_assert!(dist > 0);
        {
            let d = &mut self.node_mut(mid_node).data;
            d.distance_to_boundary = dist;
            // Both transition ends should have rest = 0, because at the ends a
            // whole number of beads fits without rest.
            d.transition_ratio = 0.0;
        }

        let source_node = NodeId(
            self.nodes
                .push_back(Node::new(SkeletalTrapezoidationJoint::default(), px)),
        );
        self.node_mut(source_node).data.distance_to_boundary = 0;

        let first = edge;
        let second = EdgeId(
            self.edges
                .push_back(Edge::new(SkeletalTrapezoidationEdge::default())),
        );
        let outward_edge = EdgeId(self.edges.push_back(Edge::new(SkeletalTrapezoidationEdge::new(
            EdgeType::TransitionEnd,
        ))));
        let inward_edge = EdgeId(self.edges.push_back(Edge::new(SkeletalTrapezoidationEdge::new(
            EdgeType::TransitionEnd,
        ))));

        if let Some(before) = edge_before {
            self.edge_mut(before).next = Some(first);
        }
        self.edge_mut(first).next = Some(outward_edge);
        self.edge_mut(outward_edge).next = None;
        self.edge_mut(inward_edge).next = Some(second);
        self.edge_mut(second).next = edge_after;

        if let Some(after) = edge_after {
            self.edge_mut(after).prev = Some(second);
        }
        self.edge_mut(second).prev = Some(inward_edge);
        self.edge_mut(inward_edge).prev = None;
        self.edge_mut(outward_edge).prev = Some(first);
        self.edge_mut(first).prev = edge_before;

        self.edge_mut(first).to = Some(mid_node);
        self.edge_mut(outward_edge).to = Some(source_node);
        self.edge_mut(inward_edge).to = Some(mid_node);
        self.edge_mut(second).to = Some(node_after);

        self.edge_mut(first).from = Some(node_before);
        self.edge_mut(outward_edge).from = Some(mid_node);
        self.edge_mut(inward_edge).from = Some(source_node);
        self.edge_mut(second).from = Some(mid_node);

        self.node_mut(node_before).incident_edge = Some(first);
        self.node_mut(mid_node).incident_edge = Some(outward_edge);
        self.node_mut(source_node).incident_edge = Some(inward_edge);
        if edge_after.is_some() {
            self.node_mut(node_after).incident_edge = edge_after;
        }

        self.edge_mut(first).data.set_is_central(true);
        // TODO (upstream): verify this is always the case.
        self.edge_mut(outward_edge).data.set_is_central(false);
        self.edge_mut(inward_edge).data.set_is_central(false);
        self.edge_mut(second).data.set_is_central(true);

        self.edge_mut(outward_edge).twin = Some(inward_edge);
        self.edge_mut(inward_edge).twin = Some(outward_edge);

        // We don't know these yet.
        self.edge_mut(first).twin = None;
        self.edge_mut(second).twin = None;

        (first, second)
    }

    /// `SkeletalTrapezoidationGraph::insertNode(edge, mid, mid_node_bead_count)`.
    ///
    /// Inserts a node into the graph and connects it to the input polygon with
    /// ribs; returns the last edge that replaced `edge` and points at the same
    /// `to` node.
    pub fn insert_node(&mut self, edge: EdgeId, mid: Point, mid_node_bead_count: CoordT) -> EdgeId {
        let mut last_edge_replacing_input = edge;

        let mid_node = NodeId(
            self.nodes
                .push_back(Node::new(SkeletalTrapezoidationJoint::default(), mid)),
        );

        let twin = self
            .twin(last_edge_replacing_input)
            .expect("insertNode on an edge without twin");
        self.edge_mut(last_edge_replacing_input).twin = None;
        self.edge_mut(twin).twin = None;
        let left_pair = self.insert_rib(last_edge_replacing_input, mid_node);
        let right_pair = self.insert_rib(twin, mid_node);
        let first_edge_replacing_input = left_pair.0;
        last_edge_replacing_input = left_pair.1;
        let first_edge_replacing_twin = right_pair.0;
        let last_edge_replacing_twin = right_pair.1;

        self.edge_mut(first_edge_replacing_input).twin = Some(last_edge_replacing_twin);
        self.edge_mut(last_edge_replacing_twin).twin = Some(first_edge_replacing_input);
        self.edge_mut(last_edge_replacing_input).twin = Some(first_edge_replacing_twin);
        self.edge_mut(first_edge_replacing_twin).twin = Some(last_edge_replacing_input);

        self.node_mut(mid_node).data.bead_count = mid_node_bead_count;

        last_edge_replacing_input
    }

    /// `SkeletalTrapezoidationGraph::getSource(edge)`: the input segment the
    /// quad containing `edge` was generated from.
    pub fn get_source(&self, edge: EdgeId) -> Line {
        let mut from_edge = edge;
        while let Some(prev) = self.prev(from_edge) {
            from_edge = prev;
        }
        let mut to_edge = edge;
        while let Some(next) = self.next(to_edge) {
            to_edge = next;
        }
        Line::new(self.p(self.from(from_edge)), self.p(self.to(to_edge)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Build a trivial two-edge/two-node graph: a --e0--> b, b --e1--> a.
    fn pair(
        graph: &mut SkeletalTrapezoidationGraph,
        pa: Point,
        ra: CoordT,
        pb: Point,
        rb: CoordT,
    ) -> (EdgeId, EdgeId, NodeId, NodeId) {
        let a = NodeId(
            graph
                .nodes
                .push_back(Node::new(SkeletalTrapezoidationJoint::default(), pa)),
        );
        let b = NodeId(
            graph
                .nodes
                .push_back(Node::new(SkeletalTrapezoidationJoint::default(), pb)),
        );
        graph.node_mut(a).data.distance_to_boundary = ra;
        graph.node_mut(b).data.distance_to_boundary = rb;
        let e0 = EdgeId(
            graph
                .edges
                .push_back(Edge::new(SkeletalTrapezoidationEdge::default())),
        );
        let e1 = EdgeId(
            graph
                .edges
                .push_back(Edge::new(SkeletalTrapezoidationEdge::default())),
        );
        graph.edge_mut(e0).from = Some(a);
        graph.edge_mut(e0).to = Some(b);
        graph.edge_mut(e0).twin = Some(e1);
        graph.edge_mut(e1).from = Some(b);
        graph.edge_mut(e1).to = Some(a);
        graph.edge_mut(e1).twin = Some(e0);
        graph.node_mut(a).incident_edge = Some(e0);
        graph.node_mut(b).incident_edge = Some(e1);
        (e0, e1, a, b)
    }

    #[test]
    fn is_upward_follows_the_radius() {
        let mut g = SkeletalTrapezoidationGraph::new();
        let (e0, e1, _, _) = pair(&mut g, Point::new(0, 0), 100, Point::new(1000, 0), 500);
        assert!(g.is_upward(e0));
        assert!(!g.is_upward(e1));
        assert!(g.can_go_up(e0, false));
        assert!(!g.can_go_up(e1, false));
        assert_eq!(g.dist_to_go_up(e0), Some(0));
        assert_eq!(g.dist_to_go_up(e1), None);
    }

    #[test]
    fn equidistant_edges_break_the_tie_by_point_order() {
        let mut g = SkeletalTrapezoidationGraph::new();
        let (e0, e1, _, _) = pair(&mut g, Point::new(0, 0), 300, Point::new(1000, 0), 300);
        // Neither side can go up; the tie-break is `to.p < from.p`, and it must
        // be the opposite for the twin.
        assert_ne!(g.is_upward(e0), g.is_upward(e1));
        assert!(!g.is_upward(e0));
        assert!(g.is_upward(e1));
    }

    #[test]
    fn central_flag_is_tri_state() {
        let mut data = SkeletalTrapezoidationEdge::default();
        assert!(!data.central_is_set());
        data.set_is_central(true);
        assert!(data.central_is_set());
        assert!(data.is_central());
        data.set_is_central(false);
        assert!(!data.is_central());
    }

    #[test]
    fn get_source_walks_to_the_ends_of_the_quad() {
        let mut g = SkeletalTrapezoidationGraph::new();
        let (e0, _, a, b) = pair(&mut g, Point::new(0, 0), 100, Point::new(1000, 0), 100);
        let src = g.get_source(e0);
        assert_eq!(src.a, g.p(a));
        assert_eq!(src.b, g.p(b));
    }
}
