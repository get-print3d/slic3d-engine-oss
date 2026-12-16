//! Port of libslic3r/Fill/Lightning/TreeNode.{hpp,cpp} (OrcaSlicer v2.3.2),
//! itself derived from CuraEngine.
//!
//! # Ownership model
//!
//! Upstream's `Node` is `std::enable_shared_from_this<Node>`: children are held
//! by `NodeSPtr` (strong) and the parent by `std::weak_ptr`. Here every node of
//! every layer lives in one arena, [`Forest`], and a `NodeSPtr` becomes a
//! `usize` index into it. That is the same substitution `crate::arachne` made
//! for `SkeletalTrapezoidation`'s intrusive lists.
//!
//! Two consequences, both benign:
//!
//! * nodes are never destroyed, so a `weak_ptr` can never be expired. Upstream
//!   only ever locks weak pointers in `Layer::getBestGroundingLocation`, where
//!   every node in the locator is still reachable from a root (see the note
//!   there), so the `lock()` there never fails upstream either;
//! * pointer *ordering* is never used by this algorithm (unlike
//!   `FillAdaptive`'s `connect_lines_using_hooks`), so index identity is a
//!   faithful stand-in for pointer identity.
//!
//! # Deliberately preserved upstream quirks
//!
//! * [`line_segment_polygons_intersection`] compares the *previously stored*
//!   intersection point against the query end point rather than the candidate it
//!   has just computed, so its "closest" test lags by one hit. See the note at
//!   its definition.
//! * It also calls `Geometry::segment_segment_intersection` with segment *end
//!   points* where that function's signature documents direction vectors, and
//!   that function carries an inverted flag of its own. Both are reproduced
//!   through [`crate::geometry::segment_segment_intersection`], which documents
//!   them.
//!
//! # Deviation
//!
//! [`convert_to_polylines`] picks the child that continues the long line with
//! `rand()` upstream. `rand()` is neither portable nor reproducible (its
//! sequence depends on the libc and on how many times the process has called it
//! before, and this very file seeds it from `time(NULL)` in its debug SVG
//! helper), so the first child is taken here instead. The set of printed
//! segments is identical either way; only the split into polylines, and hence
//! the travel moves between them, differs. This is the same call that
//! `ShortEdgeCollapse` was skipped for.

use crate::bounding_box::BoundingBox;
use crate::edge_grid::Grid;
use crate::geometry;
use crate::libslic3r::CoordT;
use crate::line::line_alg;
use crate::point::{Point, Vec2d};
use crate::polygon::Polygons;
use crate::polyline::{Polyline, Polylines};

/// `inline coord_t locator_cell_size() { return scaled<coord_t>(4.); }`
#[inline]
pub fn locator_cell_size() -> CoordT {
    crate::libslic3r::scaled(4.0)
}

/// `Slic3r::FillLightning::Node`.
#[derive(Debug, Clone)]
pub struct Node {
    /// `m_is_root`.
    pub is_root: bool,
    /// `m_p`: the position on this layer that this node represents.
    pub p: Point,
    /// `m_parent`.
    pub parent: Option<usize>,
    /// `m_children`.
    pub children: Vec<usize>,
    /// `m_last_grounding_location`.
    pub last_grounding_location: Option<Point>,
}

/// The arena every `NodeSPtr` indexes into.
#[derive(Debug, Clone, Default)]
pub struct Forest {
    nodes: Vec<Node>,
}

impl Forest {
    pub fn new() -> Self {
        Self { nodes: Vec::new() }
    }

    /// `Node::create(p, last_grounding_location)`.
    pub fn create(&mut self, p: Point, last_grounding_location: Option<Point>) -> usize {
        self.nodes.push(Node {
            is_root: true,
            p,
            parent: None,
            children: Vec::new(),
            last_grounding_location,
        });
        self.nodes.len() - 1
    }

    #[inline]
    pub fn node(&self, idx: usize) -> &Node {
        &self.nodes[idx]
    }
    #[inline]
    pub fn node_mut(&mut self, idx: usize) -> &mut Node {
        &mut self.nodes[idx]
    }
    /// `Node::getLocation()`.
    #[inline]
    pub fn location(&self, idx: usize) -> Point {
        self.nodes[idx].p
    }
    #[inline]
    pub fn set_location(&mut self, idx: usize, p: Point) {
        self.nodes[idx].p = p;
    }
    #[inline]
    pub fn len(&self) -> usize {
        self.nodes.len()
    }
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    /// `Node::addChild(const Point &child_loc)`.
    pub fn add_child_at(&mut self, parent: usize, child_loc: Point) -> usize {
        debug_assert!(self.nodes[parent].p != child_loc);
        let child = self.create(child_loc, None);
        self.add_child(parent, child)
    }

    /// `Node::addChild(NodeSPtr &new_child)`.
    pub fn add_child(&mut self, parent: usize, new_child: usize) -> usize {
        debug_assert!(new_child != parent);
        self.nodes[parent].children.push(new_child);
        self.nodes[new_child].parent = Some(parent);
        self.nodes[new_child].is_root = false;
        new_child
    }

    /// `Node::getWeightedDistance(unsupported_location, supporting_radius)`.
    pub fn get_weighted_distance(
        &self,
        idx: usize,
        unsupported_location: Point,
        supporting_radius: CoordT,
    ) -> CoordT {
        const MIN_VALENCE_FOR_BOOST: usize = 0;
        const MAX_VALENCE_FOR_BOOST: usize = 4;
        const VALENCE_BOOST_MULTIPLIER: CoordT = 4;

        let node = &self.nodes[idx];
        let valence = usize::from(!node.is_root) + node.children.len();
        let valence_boost = if MIN_VALENCE_FOR_BOOST < valence && valence < MAX_VALENCE_FOR_BOOST {
            VALENCE_BOOST_MULTIPLIER * supporting_radius
        } else {
            0
        };
        let dist_here = (node.p - unsupported_location).to_vec2d().norm() as CoordT;
        dist_here - valence_boost
    }

    /// `Node::hasOffspring(to_be_checked)`. The node itself counts.
    pub fn has_offspring(&self, idx: usize, to_be_checked: usize) -> bool {
        if to_be_checked == idx {
            return true;
        }
        self.nodes[idx]
            .children
            .iter()
            .any(|&c| self.has_offspring(c, to_be_checked))
    }

    /// `Node::visitNodes(visitor)`, depth first, this node first (pre-order).
    pub fn visit_nodes(&self, idx: usize, out: &mut Vec<usize>) {
        out.push(idx);
        for i in 0..self.nodes[idx].children.len() {
            let c = self.nodes[idx].children[i];
            self.visit_nodes(c, out);
        }
    }

    /// `Node::visitBranches(visitor)`, depth first. The segment from this node's
    /// parent to this node itself is not included.
    pub fn visit_branches(&self, idx: usize, out: &mut Vec<(Point, Point)>) {
        let p = self.nodes[idx].p;
        for i in 0..self.nodes[idx].children.len() {
            let c = self.nodes[idx].children[i];
            out.push((p, self.nodes[c].p));
            self.visit_branches(c, out);
        }
    }

    /// `Node::deepCopy()`.
    pub fn deep_copy(&mut self, idx: usize) -> usize {
        let (p, is_root, last_grounding, children) = {
            let n = &self.nodes[idx];
            (n.p, n.is_root, n.last_grounding_location, n.children.clone())
        };
        let local_root = self.create(p, None);
        self.nodes[local_root].is_root = is_root;
        if is_root {
            self.nodes[local_root].last_grounding_location = Some(last_grounding.unwrap_or(p));
        }
        for child in children {
            let copy = self.deep_copy(child);
            self.nodes[copy].parent = Some(local_root);
            self.nodes[local_root].children.push(copy);
        }
        local_root
    }

    /// `Node::reroot(new_parent)`: reverse the parent-child relationship all the
    /// way to the root, from this node onward.
    pub fn reroot(&mut self, idx: usize, new_parent: Option<usize>) {
        if !self.nodes[idx].is_root {
            let old_parent = self.nodes[idx].parent.expect("a non-root node has a parent");
            self.reroot(old_parent, Some(idx));
            self.nodes[idx].children.push(old_parent);
        }

        match new_parent {
            Some(parent) => {
                self.nodes[idx].children.retain(|&c| c != parent);
                self.nodes[idx].is_root = false;
                self.nodes[idx].parent = Some(parent);
            }
            None => {
                self.nodes[idx].is_root = true;
                self.nodes[idx].parent = None;
            }
        }
    }

    /// `Node::closestNode(loc)`.
    ///
    /// Upstream names the accumulator `closest_dist2` but stores the *unsquared*
    /// distance in it; the comparison is consistent, so only the name lies.
    pub fn closest_node(&self, idx: usize, loc: Point) -> usize {
        let mut result = idx;
        let mut closest_dist = (self.nodes[idx].p - loc).to_vec2d().norm() as CoordT;
        for &child in &self.nodes[idx].children {
            let candidate = self.closest_node(child, loc);
            let child_dist = (self.nodes[candidate].p - loc).to_vec2d().norm() as CoordT;
            if child_dist < closest_dist {
                closest_dist = child_dist;
                result = candidate;
            }
        }
        result
    }

    /// `Node::propagateToNextLayer(next_trees, next_outlines, outline_locator,
    /// prune_distance, smooth_magnitude, max_remove_colinear_dist)`.
    pub fn propagate_to_next_layer(
        &mut self,
        idx: usize,
        next_trees: &mut Vec<usize>,
        next_outlines: &Polygons,
        outline_locator: &Grid<'_>,
        prune_distance: CoordT,
        smooth_magnitude: CoordT,
        max_remove_colinear_dist: CoordT,
    ) {
        let tree_below = self.deep_copy(idx);
        self.prune(tree_below, prune_distance);
        self.straighten(tree_below, smooth_magnitude, max_remove_colinear_dist);
        if self.realign(tree_below, next_outlines, outline_locator, next_trees) {
            next_trees.push(tree_below);
        }
    }

    /// `Node::realign(outlines, outline_locator, rerooted_parts)`.
    pub fn realign(
        &mut self,
        idx: usize,
        outlines: &Polygons,
        outline_locator: &Grid<'_>,
        rerooted_parts: &mut Vec<usize>,
    ) -> bool {
        if outlines.is_empty() {
            return false;
        }

        if inside(outlines, self.nodes[idx].p) {
            // Only keep children that have an unbroken connection to here;
            // `realign` will put the rest in `rerooted_parts` due to recursion.
            let mut reground_me = false;
            let children = std::mem::take(&mut self.nodes[idx].children);
            let mut kept = Vec::with_capacity(children.len());
            for child in children {
                let mut connect_branch = self.realign(child, outlines, outline_locator, rerooted_parts);
                // Find an intersection of the line segment from p to child->p, at
                // maximum `outline_locator.resolution() * 2` distance from p.
                if connect_branch
                    && line_segment_polygons_intersection(
                        self.nodes[child].p,
                        self.nodes[idx].p,
                        outline_locator,
                        outline_locator.resolution() * 2,
                    )
                    .is_some()
                {
                    self.nodes[child].last_grounding_location = None;
                    self.nodes[child].parent = None;
                    self.nodes[child].is_root = true;
                    rerooted_parts.push(child);
                    reground_me = true;
                    connect_branch = false;
                }
                if connect_branch {
                    kept.push(child);
                }
            }
            self.nodes[idx].children = kept;
            if reground_me {
                self.nodes[idx].last_grounding_location = None;
            }
            return true;
        }

        // 'Lift' any descendants out of this tree.
        let children = std::mem::take(&mut self.nodes[idx].children);
        let p = self.nodes[idx].p;
        for child in children {
            if self.realign(child, outlines, outline_locator, rerooted_parts) {
                self.nodes[child].last_grounding_location = Some(p);
                self.nodes[child].parent = None;
                self.nodes[child].is_root = true;
                rerooted_parts.push(child);
            }
        }
        // `m_children.clear()` — already emptied by the `take` above.
        false
    }

    /// `Node::straighten(magnitude, max_remove_colinear_dist)`.
    pub fn straighten(&mut self, idx: usize, magnitude: CoordT, max_remove_colinear_dist: CoordT) {
        let p = self.nodes[idx].p;
        self.straighten_rec(
            idx,
            magnitude,
            p,
            0,
            // `int64_t(max_remove_colinear_dist) * int64_t(max_remove_colinear_dist)`;
            // `coord_t` is already `i64` here.
            max_remove_colinear_dist * max_remove_colinear_dist,
        );
    }

    /// The recursive part of `Node::straighten`. Returns
    /// `RectilinearJunction { total_recti_dist, junction_loc }`.
    fn straighten_rec(
        &mut self,
        idx: usize,
        magnitude: CoordT,
        junction_above: Point,
        accumulated_dist: CoordT,
        max_remove_colinear_dist2: i64,
    ) -> (CoordT, Point) {
        const JUNCTION_MAGNITUDE_FACTOR_NUMERATOR: CoordT = 3;
        const JUNCTION_MAGNITUDE_FACTOR_DENOMINATOR: CoordT = 4;

        let junction_magnitude =
            magnitude * JUNCTION_MAGNITUDE_FACTOR_NUMERATOR / JUNCTION_MAGNITUDE_FACTOR_DENOMINATOR;

        if self.nodes[idx].children.len() == 1 {
            let child_p = self.nodes[idx].children[0];
            let child_dist = (self.nodes[idx].p - self.nodes[child_p].p).to_vec2d().norm() as CoordT;
            let junction_below = self.straighten_rec(
                child_p,
                magnitude,
                junction_above,
                accumulated_dist + child_dist,
                max_remove_colinear_dist2,
            );
            let total_dist_to_junction_below = junction_below.0;
            let a = junction_above;
            let b = junction_below.1;
            if a != b {
                // Should always be true!
                let ab = b - a;
                let denom = total_dist_to_junction_below.max(1);
                let destination = Point::new(
                    a.x + (ab.x * accumulated_dist) / denom,
                    a.y + (ab.y * accumulated_dist) / denom,
                );
                let d = destination - self.nodes[idx].p;
                if d.x * d.x + d.y * d.y <= magnitude * magnitude {
                    self.nodes[idx].p = destination;
                } else {
                    let step = d.to_vec2d().normalized() * magnitude as f64;
                    self.nodes[idx].p += Point::new(step.x as CoordT, step.y as CoordT);
                }
            }
            {
                // Remove nodes on linear segments.
                const CLOSE_ENOUGH: CoordT = 10;
                // The recursive call to straighten might have removed the child.
                let child_p = self.nodes[idx].children[0];
                if let Some(parent_node) = self.nodes[idx].parent {
                    let d = self.nodes[child_p].p - self.nodes[parent_node].p;
                    let d2 = d.x * d.x + d.y * d.y;
                    if d2 < max_remove_colinear_dist2
                        && line_alg::distance_to_squared(
                            self.nodes[parent_node].p,
                            self.nodes[child_p].p,
                            self.nodes[idx].p,
                        ) < f64::from(CLOSE_ENOUGH as i32 * CLOSE_ENOUGH as i32)
                    {
                        self.nodes[child_p].parent = Some(parent_node);
                        // Find this node among the siblings and replace it by the
                        // child.
                        if let Some(slot) = self.nodes[parent_node].children.iter().position(|&s| s == idx) {
                            self.nodes[parent_node].children[slot] = child_p;
                        }
                    }
                }
            }
            junction_below
        } else {
            const WEIGHT: f64 = 1000.;
            let above_dir = (junction_above - self.nodes[idx].p).to_vec2d().normalized() * WEIGHT;
            let mut junction_moving_dir = Point::new(above_dir.x as CoordT, above_dir.y as CoordT);
            let mut prevent_junction_moving = false;
            let children = self.nodes[idx].children.clone();
            for child_p in children {
                let child_dist = (self.nodes[idx].p - self.nodes[child_p].p).to_vec2d().norm() as CoordT;
                let p = self.nodes[idx].p;
                let below = self.straighten_rec(child_p, magnitude, p, child_dist, max_remove_colinear_dist2);

                let dir = (below.1 - self.nodes[idx].p).to_vec2d().normalized() * WEIGHT;
                junction_moving_dir += Point::new(dir.x as CoordT, dir.y as CoordT);
                if below.0 < magnitude {
                    // Prevent flip-flopping in branches due to straightening and
                    // junction moving clashing. TODO (upstream): make configurable?
                    prevent_junction_moving = true;
                }
            }
            if junction_moving_dir != Point::new(0, 0)
                && !self.nodes[idx].children.is_empty()
                && !self.nodes[idx].is_root
                && !prevent_junction_moving
            {
                let junction_moving_dir_len = junction_moving_dir.norm() as CoordT;
                if junction_moving_dir_len > junction_magnitude {
                    junction_moving_dir = Point::new(
                        junction_moving_dir.x * junction_magnitude / junction_moving_dir_len,
                        junction_moving_dir.y * junction_magnitude / junction_moving_dir_len,
                    );
                }
                self.nodes[idx].p += junction_moving_dir;
            }
            (accumulated_dist, self.nodes[idx].p)
        }
    }

    /// `Node::prune(pruning_distance)`: prune the tree from the extremities
    /// (leaf nodes) until the pruning distance is reached. Returns the distance
    /// that has been pruned.
    pub fn prune(&mut self, idx: usize, pruning_distance: CoordT) -> CoordT {
        if pruning_distance <= 0 {
            return 0;
        }

        let mut max_distance_pruned: CoordT = 0;
        let children = std::mem::take(&mut self.nodes[idx].children);
        let mut kept = Vec::with_capacity(children.len());
        for child in children {
            let dist_pruned_child = self.prune(child, pruning_distance);
            if dist_pruned_child >= pruning_distance {
                // Pruning is finished for the child; don't modify further.
                max_distance_pruned = max_distance_pruned.max(dist_pruned_child);
                kept.push(child);
            } else {
                let a = self.nodes[idx].p;
                let b = self.nodes[child].p;
                let ba = a - b;
                let ab_len = ba.to_vec2d().norm() as CoordT;
                if dist_pruned_child + ab_len <= pruning_distance {
                    // We're still in the process of pruning.
                    debug_assert!(
                        self.nodes[child].children.is_empty(),
                        "when pruning away a node all its children must already have been pruned away"
                    );
                    max_distance_pruned = max_distance_pruned.max(dist_pruned_child + ab_len);
                    // Drop the child.
                } else {
                    // Pruning stops in between this node and the child.
                    let dir = ba.to_vec2d().normalized() * (pruning_distance - dist_pruned_child) as f64;
                    let n = b + Point::new(dir.x as CoordT, dir.y as CoordT);
                    max_distance_pruned = max_distance_pruned.max(pruning_distance);
                    self.nodes[child].p = n;
                    kept.push(child);
                }
            }
        }
        self.nodes[idx].children = kept;
        max_distance_pruned
    }

    /// `Node::convertToPolylines(output, line_overlap)`.
    pub fn convert_to_polylines(&self, idx: usize, output: &mut Polylines, line_overlap: CoordT) {
        let mut result: Polylines = vec![Polyline::new()];
        self.convert_to_polylines_rec(idx, 0, &mut result);
        remove_junction_overlap(&mut result, line_overlap);
        output.append(&mut result);
    }

    /// `Node::convertToPolylines(long_line_idx, output)`.
    ///
    /// Deviation: upstream chooses `first_child_idx = rand() % m_children.size()`.
    /// See the module doc.
    fn convert_to_polylines_rec(&self, idx: usize, long_line_idx: usize, output: &mut Polylines) {
        let children = &self.nodes[idx].children;
        if children.is_empty() {
            output[long_line_idx].points.push(self.nodes[idx].p);
            return;
        }
        let first_child_idx = 0usize;
        self.convert_to_polylines_rec(children[first_child_idx], long_line_idx, output);
        output[long_line_idx].points.push(self.nodes[idx].p);

        for idx_offset in 1..children.len() {
            let child_idx = (first_child_idx + idx_offset) % children.len();
            let child = children[child_idx];
            output.push(Polyline::new());
            let child_line_idx = output.len() - 1;
            self.convert_to_polylines_rec(child, child_line_idx, output);
            output[child_line_idx].points.push(self.nodes[idx].p);
        }
    }

    /// `get_extents(const NodeSPtr&)`.
    pub fn get_extents_node(&self, idx: usize) -> BoundingBox {
        let mut bbox = BoundingBox::default();
        for &child in &self.nodes[idx].children {
            bbox.merge_bbox(&self.get_extents_node(child));
        }
        bbox.merge(self.nodes[idx].p);
        bbox
    }

    /// `get_extents(const std::vector<NodeSPtr>&)`.
    pub fn get_extents_roots(&self, tree_roots: &[usize]) -> BoundingBox {
        let mut bbox = BoundingBox::default();
        for &root in tree_roots {
            bbox.merge_bbox(&self.get_extents_node(root));
        }
        bbox
    }
}

/// `Node::removeJunctionOverlap(result_lines, line_overlap)`.
fn remove_junction_overlap(result_lines: &mut Polylines, line_overlap: CoordT) {
    let reduction = line_overlap;
    let mut res_line_idx = 0usize;
    while res_line_idx < result_lines.len() {
        if result_lines[res_line_idx].points.len() <= 1 {
            let last = result_lines.pop().expect("non-empty");
            if res_line_idx < result_lines.len() {
                result_lines[res_line_idx] = last;
            }
            continue;
        }

        let mut to_be_reduced = reduction;
        let mut a = *result_lines[res_line_idx].points.last().expect("size > 1");
        let mut point_idx = result_lines[res_line_idx].points.len() as i64 - 2;
        while point_idx >= 0 {
            let b = result_lines[res_line_idx].points[point_idx as usize];
            let ab = b - a;
            let ab_len = ab.to_vec2d().norm() as CoordT;
            if ab_len >= to_be_reduced {
                let scaled = ab.to_vec2d() * (to_be_reduced as f64 / ab_len as f64);
                let last = result_lines[res_line_idx].points.len() - 1;
                result_lines[res_line_idx].points[last] =
                    a + Point::new(scaled.x as CoordT, scaled.y as CoordT);
                break;
            } else {
                to_be_reduced -= ab_len;
                result_lines[res_line_idx].points.pop();
            }
            a = b;
            point_idx -= 1;
        }

        if result_lines[res_line_idx].points.len() <= 1 {
            let last = result_lines.pop().expect("non-empty");
            if res_line_idx < result_lines.len() {
                result_lines[res_line_idx] = last;
            }
        } else {
            res_line_idx += 1;
        }
    }
}

/// `bool inside(const Polygons &polygons, const Point &p)`.
pub fn inside(polygons: &Polygons, p: Point) -> bool {
    let pt = slic3r_clipper::IntPoint::new(p.x, p.y);
    let mut poly_count_inside = 0i32;
    for poly in polygons {
        let path = crate::clipper_utils::slic3r_points_to_clipper_path(&poly.points);
        // Returns 0 if false, +1 if true, -1 if the point is on the polygon.
        let is_inside_this_poly = slic3r_clipper::point_in_polygon(&pt, &path);
        if is_inside_this_poly == -1 {
            return true;
        }
        poly_count_inside += is_inside_this_poly;
    }
    poly_count_inside % 2 == 1
}

/// `lineSegmentPolygonsIntersection(a, b, outline_locator, result, within_max_dist)`.
///
/// **Upstream quirk, preserved.** The visitor's leaf body reads
///
/// ```text
/// if (Vec2d ip; Geometry::segment_segment_intersection(...., ip))
///     if (double d = (this->intersection_pt - this->line_b).squaredNorm(); d < d2min) {
///         this->d2min = d;
///         this->intersection_pt = ip;
///     }
/// ```
///
/// — the distance is measured from `this->intersection_pt`, the point stored by
/// the *previous* accepted hit, not from `ip`. So the "keep the hit closest to
/// `b`" test lags one hit behind, and on the first hit it reads a member that
/// upstream never initialises (`Vec2d` value-initialises to Eigen's default
/// constructor, which leaves the coefficients uninitialised). That first read
/// cannot be reproduced; the field starts at the origin here, which — with
/// `d2min` starting at infinity — makes the first hit accepted either way.
/// Pinned by `line_segment_polygons_intersection_lags_one_hit_behind`.
pub fn line_segment_polygons_intersection(
    a: Point,
    b: Point,
    outline_locator: &Grid<'_>,
    within_max_dist: CoordT,
) -> Option<Point> {
    let line_a = a.to_vec2d();
    let line_b = b.to_vec2d();
    // See the quirk note: upstream leaves this uninitialised.
    let mut intersection_pt = Vec2d::new(0., 0.);
    let mut d2min = f64::MAX;

    if !outline_locator.bbox().contains(a) || !outline_locator.bbox().contains(b) {
        // `visit_cells_intersecting_line` asserts both end points are inside the
        // grid; upstream's rasterizer clamps instead of asserting in release.
        return None;
    }

    {
        let mut visitor = |iy: CoordT, ix: CoordT| -> bool {
            for &it in outline_locator.cell_data_range(iy, ix) {
                let segment = outline_locator.segment(it);
                if let Some(ip) = geometry::segment_segment_intersection(
                    segment.0.to_vec2d(),
                    segment.1.to_vec2d(),
                    line_a,
                    line_b,
                ) {
                    let d = (intersection_pt - line_b).squared_norm();
                    if d < d2min {
                        d2min = d;
                        intersection_pt = ip;
                    }
                }
            }
            // Continue traversing the grid along the edge.
            true
        };
        outline_locator.visit_cells_intersecting_line(a, b, &mut visitor);
    }

    if d2min < within_max_dist as f64 * within_max_dist as f64 {
        Some(Point::from_vec2d(intersection_pt))
    } else {
        None
    }
}

/// `polygonCollidesWithLineSegment(from, to, loc_to_line)` from `Layer.cpp`.
pub fn polygon_collides_with_line_segment(from: Point, to: Point, loc_to_line: &Grid<'_>) -> bool {
    if from == to {
        // `Geometry::segments_intersect` debug-asserts on a degenerate segment.
        return false;
    }
    if !loc_to_line.bbox().contains(from) || !loc_to_line.bbox().contains(to) {
        return false;
    }
    let mut intersect = false;
    {
        let mut visitor = |iy: CoordT, ix: CoordT| -> bool {
            for &it in loc_to_line.cell_data_range(iy, ix) {
                let segment = loc_to_line.segment(it);
                if segment.0 == segment.1 {
                    continue;
                }
                if geometry::segments_intersect(segment.0, segment.1, from, to) {
                    intersect = true;
                    // Stop traversing the grid.
                    return false;
                }
            }
            true
        };
        loc_to_line.visit_cells_intersecting_line(from, to, &mut visitor);
    }
    intersect
}
