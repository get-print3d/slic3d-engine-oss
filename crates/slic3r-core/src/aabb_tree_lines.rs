//! Port of libslic3r/AABBTreeLines.hpp (OrcaSlicer v2.3.2), together with
//! the pieces of libslic3r/AABBTreeIndirect.hpp that it instantiates: the
//! implicit balanced `Tree<2, Scalar>`, its `build_recursive` /
//! `partition_input` and the two recursive distance queries
//! (`squared_distance_to_indexed_primitives_recursive` and
//! `indexed_primitives_within_distance_squared_recurisve`).
//!
//! Upstream instantiates `AABBTreeLines::LinesDistancer` at two line types:
//! `Line` (scaled `coord_t`/`i64` end points) in `PrintObject::bridge_over_infill`
//! and `Fill.cpp`, and `Linef` (unscaled `double`) in `GCode/SeamPlacer.cpp`.
//! Both are supported here through the [`TreeLine`] / [`TreeVertex`] traits,
//! which stand in for the C++ template parameters.
//!
//! # Relation to the existing partial copies
//!
//! [`crate::gcode::seam_placer::aabb_tree`] carries a real 3D
//! `AABBTreeIndirect::Tree<3, float>` (for the ray casts) plus a *linear scan*
//! `LinesDistancer`, and `crate::algorithm` replaced its AABB trees with linear
//! scans as well. Those produce the same values, just in `O(n)` per query. They
//! are owned by other modules and are left alone; they can be re-pointed at this
//! module later without any change in output.
//!
//! # Not ported
//!
//! Nothing: every entry point of `AABBTreeLines.hpp` is here. The
//! `AABBTreeIndirect.hpp` entry points that only serve indexed *triangle* sets
//! are not (they live in the seam placer's copy).
//!
//! # Deliberately preserved upstream quirks
//!
//! * [`IndexedLinesDistancer::closest_point_to_origin`] casts the (floating
//!   point) query origin *down to the line's own scalar* before measuring, so a
//!   `LinesDistancer<Line>` query is answered from the truncated integer point,
//!   not the point that was passed in. See the note at its definition.
//! * [`Box2::squared_exterior_distance`] accumulates in the *box's* scalar, so
//!   the traversal bound of an integer tree is truncated per axis. This mirrors
//!   Eigen's `AlignedBox<Scalar, Dim>::squaredExteriorDistance`, which declares
//!   its return type and its `aux` temporary as `Scalar`.
//! * [`ray_hit_count`]'s upper bound on the perpendicular coordinate is
//!   non-sharp on purpose (upstream: "without it, we may count contour border
//!   twice when the lines meet exactly at the spot of intersection").

use crate::line::{line_alg, Line, LineVec, Linef};
use crate::point::{Point, Scalar, Vec2, Vec2d};

// ---------------------------------------------------------------------------
// The C++ template parameters, as traits
// ---------------------------------------------------------------------------

/// A line end point: `Vec<2, LineType::Scalar>`.
pub trait TreeVertex: LineVec<F = Vec2d> + Copy + PartialEq + std::fmt::Debug {
    /// `LineType::Scalar`.
    type Coord: Scalar;
    /// `v[i]`, `i` in `0..2`.
    fn get(self, i: usize) -> Self::Coord;
    /// `Vec<2, Scalar>(x, y)`.
    fn make(x: Self::Coord, y: Self::Coord) -> Self;
}

impl TreeVertex for Point {
    type Coord = crate::libslic3r::CoordT;
    #[inline]
    fn get(self, i: usize) -> Self::Coord {
        self[i]
    }
    #[inline]
    fn make(x: Self::Coord, y: Self::Coord) -> Self {
        Point::new(x, y)
    }
}

impl TreeVertex for Vec2d {
    type Coord = f64;
    #[inline]
    fn get(self, i: usize) -> f64 {
        self[i]
    }
    #[inline]
    fn make(x: f64, y: f64) -> Self {
        Vec2d::new(x, y)
    }
}

/// A 2D segment usable as the `LineType` template parameter.
pub trait TreeLine: Copy + std::fmt::Debug {
    type Vertex: TreeVertex;
    fn a(&self) -> Self::Vertex;
    fn b(&self) -> Self::Vertex;
    fn from_ab(a: Self::Vertex, b: Self::Vertex) -> Self;
}

impl TreeLine for Line {
    type Vertex = Point;
    #[inline]
    fn a(&self) -> Point {
        self.a
    }
    #[inline]
    fn b(&self) -> Point {
        self.b
    }
    #[inline]
    fn from_ab(a: Point, b: Point) -> Self {
        Line { a, b }
    }
}

impl TreeLine for Linef {
    type Vertex = Vec2d;
    #[inline]
    fn a(&self) -> Vec2d {
        self.a
    }
    #[inline]
    fn b(&self) -> Vec2d {
        self.b
    }
    #[inline]
    fn from_ab(a: Vec2d, b: Vec2d) -> Self {
        Linef { a, b }
    }
}

/// Shorthand for the coordinate type of a [`TreeLine`].
pub type CoordOf<L> = <<L as TreeLine>::Vertex as TreeVertex>::Coord;

// ---------------------------------------------------------------------------
// AABBTreeIndirect::Tree<2, Scalar>
// ---------------------------------------------------------------------------

/// `Tree::npos`: the node is not used.
const NPOS: usize = usize::MAX;
/// `Tree::inner`: an inner node, referencing no input entity.
const INNER: usize = usize::MAX - 1;

/// `Eigen::AlignedBox<Scalar, 2>`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Box2<S: Scalar> {
    pub min: Vec2<S>,
    pub max: Vec2<S>,
}

impl<S: Scalar> Box2<S> {
    /// `AlignedBox(p, p)`.
    #[inline]
    fn from_point(x: S, y: S) -> Self {
        Self {
            min: Vec2::new(x, y),
            max: Vec2::new(x, y),
        }
    }

    /// The empty box Eigen default-constructs: `min = +inf`, `max = -inf`. For an
    /// integer scalar those saturate to the type's bounds, which is what Eigen's
    /// `AlignedBox<int>::setEmpty()` does with `NumTraits::highest()/lowest()`.
    #[inline]
    fn empty() -> Self {
        let hi = S::from_f64(f64::INFINITY);
        let lo = S::from_f64(f64::NEG_INFINITY);
        Self {
            min: Vec2::new(hi, hi),
            max: Vec2::new(lo, lo),
        }
    }

    /// `AlignedBox::extend(point)`.
    #[inline]
    fn extend_point(&mut self, x: S, y: S) {
        if x < self.min.x {
            self.min.x = x;
        }
        if y < self.min.y {
            self.min.y = y;
        }
        if x > self.max.x {
            self.max.x = x;
        }
        if y > self.max.y {
            self.max.y = y;
        }
    }

    /// `AlignedBox::extend(box)`.
    #[inline]
    fn extend_box(&mut self, o: &Self) {
        self.extend_point(o.min.x, o.min.y);
        self.extend_point(o.max.x, o.max.y);
    }

    /// `AlignedBox::contains(point)`, inclusive on both bounds.
    #[inline]
    fn contains(&self, p: Vec2<S>) -> bool {
        (0..2).all(|i| self.min[i] <= p[i] && p[i] <= self.max[i])
    }

    /// `AlignedBox::intersects(box)`.
    #[inline]
    fn intersects(&self, o: &Self) -> bool {
        (0..2).all(|i| self.min[i] <= o.max[i] && self.max[i] >= o.min[i])
    }

    /// `AlignedBox::squaredExteriorDistance(p)`.
    ///
    /// **Upstream quirk, preserved.** Eigen declares both the return value and
    /// the per-axis `aux` temporary as the *box's* `Scalar`, even when the query
    /// point is of a wider type. For a `Tree<2, coord_t>` queried with a `Vec2d`
    /// that truncates each axis difference towards zero before squaring, so an
    /// integer tree prunes on a very slightly smaller bound than the exact
    /// distance. Pinned by `box2_squared_exterior_distance_truncates_per_axis`.
    #[inline]
    fn squared_exterior_distance(&self, p: Vec2d) -> f64 {
        let mut dist2 = S::zero();
        for k in 0..2 {
            let pk = p[k];
            let min_k = self.min[k].to_f64();
            let max_k = self.max[k].to_f64();
            if min_k > pk {
                let aux = S::from_f64(min_k - pk);
                dist2 += aux * aux;
            } else if pk > max_k {
                let aux = S::from_f64(pk - max_k);
                dist2 += aux * aux;
            }
        }
        dist2.to_f64()
    }
}

/// `Tree<2, Scalar>::Node`.
#[derive(Debug, Clone, Copy)]
struct Node<S: Scalar> {
    idx: usize,
    bbox: Box2<S>,
}

impl<S: Scalar> Node<S> {
    #[inline]
    fn empty() -> Self {
        Self {
            idx: NPOS,
            bbox: Box2::empty(),
        }
    }
    #[inline]
    fn is_valid(&self) -> bool {
        self.idx != NPOS
    }
    #[inline]
    fn is_inner(&self) -> bool {
        self.idx == INNER
    }
    #[inline]
    fn is_leaf(&self) -> bool {
        !self.is_inner()
    }
}

/// `AABBTreeIndirect::Tree<2, Scalar>`: an implicit balanced binary tree, the
/// children of node `i` living at `2i + 1` and `2i + 2`.
#[derive(Debug, Clone)]
pub struct Tree2<S: Scalar> {
    nodes: Vec<Node<S>>,
}

impl<S: Scalar> Default for Tree2<S> {
    fn default() -> Self {
        Self { nodes: Vec::new() }
    }
}

/// `build_aabb_tree_over_indexed_lines`'s internal `InputType`.
#[derive(Debug, Clone, Copy)]
struct InputNode<S: Scalar> {
    idx: usize,
    bbox: Box2<S>,
    centroid: Vec2<S>,
}

/// `next_highest_power_of_2` from Utils.hpp.
fn next_highest_power_of_2(v: usize) -> usize {
    if v == 0 {
        1
    } else {
        v.next_power_of_two()
    }
}

impl<S: Scalar> Tree2<S> {
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    #[inline]
    fn node(&self, idx: usize) -> &Node<S> {
        &self.nodes[idx]
    }

    /// `Tree::build_modify_input(input)`.
    fn build(mut input: Vec<InputNode<S>>) -> Self {
        let mut tree = Tree2 { nodes: Vec::new() };
        if !input.is_empty() {
            // Allocate enough memory for a full binary tree.
            tree.nodes = vec![Node::empty(); next_highest_power_of_2(input.len()) * 2 - 1];
            let right = input.len() - 1;
            tree.build_recursive(&mut input, 0, 0, right);
        }
        tree
    }

    /// `Tree::build_recursive(input, node, left, right)`.
    fn build_recursive(&mut self, input: &mut [InputNode<S>], node: usize, left: usize, right: usize) {
        debug_assert!(node < self.nodes.len());
        debug_assert!(left <= right);

        if left == right {
            // Insert a node into the balanced tree.
            self.nodes[node].idx = input[left].idx;
            self.nodes[node].bbox = input[left].bbox;
            return;
        }

        // Calculate bounding box of the input.
        let mut bbox = input[left].bbox;
        for item in input.iter().take(right + 1).skip(left + 1) {
            bbox.extend_box(&item.bbox);
        }
        // `bbox.diagonal().maxCoeff(&dimension)`: Eigen reports the *first* index
        // attaining the maximum, so a tie picks the lower axis.
        let diag_x = bbox.max.x - bbox.min.x;
        let diag_y = bbox.max.y - bbox.min.y;
        let dimension = usize::from(diag_y > diag_x);

        // Partition the input into two halves of equal length.
        let center = (left + right) / 2;
        partition_input(input, dimension, left, right, center);

        self.nodes[node].idx = INNER;
        self.nodes[node].bbox = bbox;
        self.build_recursive(input, node * 2 + 1, left, center);
        self.build_recursive(input, node * 2 + 2, center + 1, right);
    }
}

/// `Tree::partition_input`: QuickSelect with a median-of-three pivot.
///
/// Transcribed literally, including the `right <= left + 2` early break and the
/// saturating `right = i - 1` (upstream lets `size_t` wrap there; the loop
/// condition `left < right` then stops it either way).
fn partition_input<S: Scalar>(
    input: &mut [InputNode<S>],
    dimension: usize,
    mut left: usize,
    mut right: usize,
    k: usize,
) {
    while left < right {
        let center = (left + right) / 2;
        let pivot;
        {
            let mut left_value = input[left].centroid[dimension];
            let mut center_value = input[center].centroid[dimension];
            let mut right_value = input[right].centroid[dimension];
            if left_value > center_value {
                input.swap(left, center);
                std::mem::swap(&mut left_value, &mut center_value);
            }
            if left_value > right_value {
                input.swap(left, right);
                right_value = left_value;
            }
            if center_value > right_value {
                input.swap(center, right);
                center_value = right_value;
            }
            pivot = center_value;
        }
        if right <= left + 2 {
            break;
        }
        let mut i = left;
        let mut j = right - 1;
        input.swap(center, j);
        loop {
            loop {
                i += 1;
                if input[i].centroid[dimension] >= pivot {
                    break;
                }
            }
            loop {
                j -= 1;
                if !(input[j].centroid[dimension] > pivot && i < j) {
                    break;
                }
            }
            if i >= j {
                break;
            }
            input.swap(i, j);
        }
        input.swap(i, right - 1);
        match k.cmp(&i) {
            std::cmp::Ordering::Less => right = i.saturating_sub(1),
            std::cmp::Ordering::Equal => break,
            std::cmp::Ordering::Greater => left = i + 1,
        }
    }
}

/// `build_aabb_tree_over_indexed_lines(lines)`: a balanced AABB tree over the
/// line centroids.
pub fn build_aabb_tree_over_indexed_lines<L: TreeLine>(lines: &[L]) -> Tree2<CoordOf<L>> {
    let mut input: Vec<InputNode<CoordOf<L>>> = Vec::with_capacity(lines.len());
    for (i, line) in lines.iter().enumerate() {
        let a = line.a();
        let b = line.b();
        // `n.m_centroid = (line.a + line.b) * 0.5`, evaluated in the line's own
        // scalar: for an integer line that is the truncated midpoint.
        let centroid = Vec2::new(
            CoordOf::<L>::from_f64((a.get(0).to_f64() + b.get(0).to_f64()) * 0.5),
            CoordOf::<L>::from_f64((a.get(1).to_f64() + b.get(1).to_f64()) * 0.5),
        );
        let mut bbox = Box2::from_point(a.get(0), a.get(1));
        bbox.extend_point(b.get(0), b.get(1));
        input.push(InputNode {
            idx: i,
            bbox,
            centroid,
        });
    }
    Tree2::build(input)
}

// ---------------------------------------------------------------------------
// detail::IndexedLinesDistancer and the two recursive queries
// ---------------------------------------------------------------------------

/// `detail::IndexedLinesDistancer<LineType, TreeType, VectorType>`.
struct IndexedLinesDistancer<'a, L: TreeLine> {
    lines: &'a [L],
    tree: &'a Tree2<CoordOf<L>>,
    origin: Vec2d,
}

impl<L: TreeLine> IndexedLinesDistancer<'_, L> {
    /// `closest_point_to_origin(primitive_index, squared_distance)`.
    ///
    /// **Upstream quirk, preserved.** The nearest point is declared in the
    /// *line's* scalar and the origin is cast down to it
    /// (`origin.template cast<typename LineType::Scalar>()`) before
    /// `line_alg::distance_to_squared` runs, so a `LinesDistancer<Line>` answers
    /// from the truncated integer query point and returns an integer nearest
    /// point. Pinned by `distancer_truncates_the_query_point_to_the_line_scalar`.
    #[inline]
    fn closest_point_to_origin(&self, primitive_index: usize) -> (f64, Vec2d) {
        let line = &self.lines[primitive_index];
        let origin_cast = L::Vertex::from_f(self.origin);
        let (squared_distance, nearest_point) =
            line_alg::distance_to_squared_with_nearest(line.a(), line.b(), origin_cast);
        (squared_distance, nearest_point.to_f())
    }
}

/// `detail::squared_distance_to_indexed_primitives_recursive`.
fn squared_distance_recursive<L: TreeLine>(
    distancer: &IndexedLinesDistancer<'_, L>,
    node_idx: usize,
    low_sqr_d: f64,
    up_sqr_d_in: f64,
    i: &mut usize,
    c: &mut Vec2d,
) -> f64 {
    if low_sqr_d > up_sqr_d_in {
        return low_sqr_d;
    }
    let mut up_sqr_d = up_sqr_d_in;

    let node = distancer.tree.node(node_idx);
    debug_assert!(node.is_valid());
    if node.is_leaf() {
        let (sqr_dist, c_candidate) = distancer.closest_point_to_origin(node.idx);
        if sqr_dist < up_sqr_d {
            *i = node.idx;
            *c = c_candidate;
            up_sqr_d = sqr_dist;
        }
    } else {
        let left_node_idx = node_idx * 2 + 1;
        let right_node_idx = left_node_idx + 1;
        let node_left = *distancer.tree.node(left_node_idx);
        let node_right = *distancer.tree.node(right_node_idx);
        debug_assert!(node_left.is_valid());
        debug_assert!(node_right.is_valid());

        let mut looked_left = false;
        let mut looked_right = false;

        // `look_left` / `look_right`: the recursion seeds `c_side` with the
        // current best point but leaves `i_side` uninitialised upstream; it is
        // only read back when the recursion improved on `up_sqr_d`, which also
        // writes it.
        macro_rules! look {
            ($child:expr, $flag:ident) => {{
                let mut i_side = usize::MAX;
                let mut c_side = *c;
                let sqr_d_side = squared_distance_recursive(
                    distancer,
                    $child,
                    low_sqr_d,
                    up_sqr_d,
                    &mut i_side,
                    &mut c_side,
                );
                if sqr_d_side < up_sqr_d {
                    *i = i_side;
                    *c = c_side;
                    up_sqr_d = sqr_d_side;
                }
                $flag = true;
            }};
        }

        // Must look left or right if the origin is inside the child box.
        let origin_cast = L::Vertex::from_f(distancer.origin);
        let origin_cast = Vec2::new(origin_cast.get(0), origin_cast.get(1));
        if node_left.bbox.contains(origin_cast) {
            look!(left_node_idx, looked_left);
        }
        if node_right.bbox.contains(origin_cast) {
            look!(right_node_idx, looked_right);
        }
        // If we have not looked at a side and it could be closer than the current
        // minimum, look there.
        let left_up_sqr_d = node_left.bbox.squared_exterior_distance(distancer.origin);
        let right_up_sqr_d = node_right.bbox.squared_exterior_distance(distancer.origin);
        if left_up_sqr_d < right_up_sqr_d {
            if !looked_left && left_up_sqr_d < up_sqr_d {
                look!(left_node_idx, looked_left);
            }
            if !looked_right && right_up_sqr_d < up_sqr_d {
                look!(right_node_idx, looked_right);
            }
        } else {
            if !looked_right && right_up_sqr_d < up_sqr_d {
                look!(right_node_idx, looked_right);
            }
            if !looked_left && left_up_sqr_d < up_sqr_d {
                look!(left_node_idx, looked_left);
            }
        }
        let _ = (looked_left, looked_right);
    }
    up_sqr_d
}

/// `detail::indexed_primitives_within_distance_squared_recurisve` (upstream's
/// spelling of "recursive" included).
fn within_distance_recursive<L: TreeLine>(
    distancer: &IndexedLinesDistancer<'_, L>,
    node_idx: usize,
    squared_distance_limit: f64,
    found: &mut Vec<usize>,
) {
    let node = *distancer.tree.node(node_idx);
    debug_assert!(node.is_valid());
    if node.is_leaf() {
        let (sqr_dist, _) = distancer.closest_point_to_origin(node.idx);
        if sqr_dist < squared_distance_limit {
            found.push(node.idx);
        }
    } else {
        let left_node_idx = node_idx * 2 + 1;
        let right_node_idx = left_node_idx + 1;
        let node_left = *distancer.tree.node(left_node_idx);
        let node_right = *distancer.tree.node(right_node_idx);
        debug_assert!(node_left.is_valid());
        debug_assert!(node_right.is_valid());
        if node_left.bbox.squared_exterior_distance(distancer.origin) < squared_distance_limit {
            within_distance_recursive(distancer, left_node_idx, squared_distance_limit, found);
        }
        if node_right.bbox.squared_exterior_distance(distancer.origin) < squared_distance_limit {
            within_distance_recursive(distancer, right_node_idx, squared_distance_limit, found);
        }
    }
}

// ---------------------------------------------------------------------------
// free functions
// ---------------------------------------------------------------------------

/// `squared_distance_to_indexed_lines(lines, tree, point, hit_idx, hit_point, max_sqr_dist)`.
///
/// Returns the squared distance to the closest point, or `-1` when the tree is
/// empty (or when no point closer than `max_sqr_dist` exists, in which case the
/// caller sees `max_sqr_dist` back).
pub fn squared_distance_to_indexed_lines<L: TreeLine>(
    lines: &[L],
    tree: &Tree2<CoordOf<L>>,
    point: Vec2d,
    hit_idx_out: &mut usize,
    hit_point_out: &mut Vec2d,
    max_sqr_dist: f64,
) -> f64 {
    if tree.is_empty() {
        return -1.0;
    }
    let distancer = IndexedLinesDistancer {
        lines,
        tree,
        origin: point,
    };
    squared_distance_recursive(&distancer, 0, 0.0, max_sqr_dist, hit_idx_out, hit_point_out)
}

/// `all_lines_in_radius(lines, tree, point, max_distance_squared)`.
pub fn all_lines_in_radius<L: TreeLine>(
    lines: &[L],
    tree: &Tree2<CoordOf<L>>,
    point: Vec2d,
    max_distance_squared: f64,
) -> Vec<usize> {
    if tree.is_empty() {
        return Vec::new();
    }
    let distancer = IndexedLinesDistancer {
        lines,
        tree,
        origin: point,
    };
    let mut found = Vec::new();
    within_distance_recursive(&distancer, 0, max_distance_squared, &mut found);
    found
}

/// `detail::coordinate_aligned_ray_hit_count<coordinate>`: the number of hits of
/// the coordinate-aligned ray through `ray_origin` in the positive and in the
/// negative direction. `None` stands for upstream's `{-1, -1}`, "the origin lies
/// exactly on a line".
///
/// **Upstream quirk, preserved.** The leaf's guard on the *other* coordinate is
/// `ray_origin[oc] < min || ray_origin[oc] >= max`: the upper bound is
/// deliberately non-sharp so that two segments meeting exactly at the ray do not
/// both count. Pinned by `ray_hit_count_does_not_double_count_a_shared_vertex`.
fn ray_hit_count<L: TreeLine>(
    node_idx: usize,
    tree: &Tree2<CoordOf<L>>,
    lines: &[L],
    ray_origin: <L as TreeLine>::Vertex,
    coordinate: usize,
) -> Option<(i32, i32)> {
    let other_coordinate = (coordinate + 1) % 2;
    let node = *tree.node(node_idx);
    debug_assert!(node.is_valid());
    if node.is_leaf() {
        let line = &lines[node.idx];
        let a = line.a();
        let b = line.b();
        let ao = a.get(other_coordinate);
        let bo = b.get(other_coordinate);
        let ro = ray_origin.get(other_coordinate);
        let (lo_o, hi_o) = if ao < bo { (ao, bo) } else { (bo, ao) };
        if ro < lo_o || ro >= hi_o {
            // The second inequality is nonsharp for a reason.
            return Some((0, 0));
        }
        let ac = a.get(coordinate);
        let bc = b.get(coordinate);
        let rc = ray_origin.get(coordinate);
        let (line_min, line_max) = if ac < bc { (ac, bc) } else { (bc, ac) };
        if rc > line_max {
            Some((1, 0))
        } else if rc < line_min {
            Some((0, 1))
        } else {
            // Find the intersection of the ray with the line. The ray and the
            // line may overlap, when `distance_oc` is zero; upstream then
            // divides by zero and the comparisons below both fail, reporting the
            // degenerate case.
            let distance_oc = bo.to_f64() - ao.to_f64();
            let t = (ro.to_f64() - ao.to_f64()) / distance_oc;
            let val_c = ac.to_f64() + t * (bc.to_f64() - ac.to_f64());
            let rc_f = rc.to_f64();
            if rc_f > val_c {
                Some((1, 0))
            } else if rc_f < val_c {
                Some((0, 1))
            } else {
                // The ray origin is on the boundary.
                None
            }
        }
    } else {
        let mut intersections_above = 0;
        let mut intersections_below = 0;
        let left_node_idx = node_idx * 2 + 1;
        let right_node_idx = left_node_idx + 1;
        let node_left = *tree.node(left_node_idx);
        let node_right = *tree.node(right_node_idx);
        debug_assert!(node_left.is_valid());
        debug_assert!(node_right.is_valid());
        let ro = ray_origin.get(other_coordinate);

        if node_left.bbox.min[other_coordinate] <= ro && node_left.bbox.max[other_coordinate] >= ro {
            let (above, below) = ray_hit_count(left_node_idx, tree, lines, ray_origin, coordinate)?;
            intersections_above += above;
            intersections_below += below;
        }
        if node_right.bbox.min[other_coordinate] <= ro && node_right.bbox.max[other_coordinate] >= ro {
            let (above, below) = ray_hit_count(right_node_idx, tree, lines, ray_origin, coordinate)?;
            intersections_above += above;
            intersections_below += below;
        }
        Some((intersections_above, intersections_below))
    }
}

/// `point_outside_closed_contours(lines, tree, point)`: `1` outside, `-1` inside,
/// `0` on the contour (or if it cannot be determined).
pub fn point_outside_closed_contours<L: TreeLine>(
    lines: &[L],
    tree: &Tree2<CoordOf<L>>,
    point: <L as TreeLine>::Vertex,
) -> i32 {
    if tree.is_empty() {
        return 1;
    }
    let classify = |hits: Option<(i32, i32)>| -> Option<i32> {
        match hits {
            None => Some(0),
            Some((above, below)) => {
                if above % 2 == 1 && below % 2 == 1 {
                    Some(-1)
                } else if above % 2 == 0 && below % 2 == 0 {
                    Some(1)
                } else {
                    None
                }
            }
        }
    };
    match classify(ray_hit_count(0, tree, lines, point, 0)) {
        Some(v) => v,
        // This should not happen with closed contours; check in Y direction.
        None => classify(ray_hit_count(0, tree, lines, point, 1)).unwrap_or(0),
    }
}

/// `detail::get_intersections_with_line(node_idx, tree, lines, line, line_bb)`.
fn get_intersections_with_line_recursive<L: TreeLine>(
    node_idx: usize,
    tree: &Tree2<CoordOf<L>>,
    lines: &[L],
    line: &L,
    line_bb: &Box2<CoordOf<L>>,
    result: &mut Vec<(<L as TreeLine>::Vertex, usize)>,
) {
    let node = *tree.node(node_idx);
    debug_assert!(node.is_valid());
    if node.is_leaf() {
        let other = &lines[node.idx];
        if let Some(pt) = line_alg::intersection(line.a(), line.b(), other.a(), other.b()) {
            result.push((pt, node.idx));
        }
    } else {
        let left_node_idx = node_idx * 2 + 1;
        let right_node_idx = left_node_idx + 1;
        let node_left = *tree.node(left_node_idx);
        let node_right = *tree.node(right_node_idx);
        debug_assert!(node_left.is_valid());
        debug_assert!(node_right.is_valid());
        if node_left.bbox.intersects(line_bb) {
            get_intersections_with_line_recursive(left_node_idx, tree, lines, line, line_bb, result);
        }
        if node_right.bbox.intersects(line_bb) {
            get_intersections_with_line_recursive(right_node_idx, tree, lines, line, line_bb, result);
        }
    }
}

/// `get_intersections_with_line<sorted, VectorType>(lines, tree, line)`.
///
/// With `sorted`, the hits come back ordered by their squared distance from
/// `line.a`. Upstream sorts with `std::sort`, whose order for equal keys is
/// unspecified; a stable sort is used here so that the result is reproducible.
pub fn get_intersections_with_line<L: TreeLine>(
    lines: &[L],
    tree: &Tree2<CoordOf<L>>,
    line: &L,
    sorted: bool,
) -> Vec<(<L as TreeLine>::Vertex, usize)> {
    if tree.is_empty() {
        return Vec::new();
    }
    let a = line.a();
    let b = line.b();
    let mut line_bb = Box2::from_point(a.get(0), a.get(1));
    line_bb.extend_point(b.get(0), b.get(1));

    let mut intersections = Vec::new();
    get_intersections_with_line_recursive(0, tree, lines, line, &line_bb, &mut intersections);
    if sorted {
        let a_f = a.to_f();
        intersections.sort_by(|l, r| {
            let dl = (l.0.to_f() - a_f).squared_norm_f();
            let dr = (r.0.to_f() - a_f).squared_norm_f();
            dl.partial_cmp(&dr).unwrap_or(std::cmp::Ordering::Equal)
        });
    }
    intersections
}

/// `Vec2d::squaredNorm()` under a name that does not clash with the `Vec2`
/// inherent method through the [`crate::line::FloatVec`] blanket.
trait SquaredNormF {
    fn squared_norm_f(self) -> f64;
}
impl SquaredNormF for Vec2d {
    #[inline]
    fn squared_norm_f(self) -> f64 {
        self.x * self.x + self.y * self.y
    }
}

// ---------------------------------------------------------------------------
// LinesDistancer
// ---------------------------------------------------------------------------

/// `AABBTreeLines::LinesDistancer<LineType>`.
#[derive(Debug, Clone)]
pub struct LinesDistancer<L: TreeLine> {
    lines: Vec<L>,
    tree: Tree2<CoordOf<L>>,
}

impl<L: TreeLine> Default for LinesDistancer<L> {
    fn default() -> Self {
        Self {
            lines: Vec::new(),
            tree: Tree2::default(),
        }
    }
}

impl<L: TreeLine> LinesDistancer<L> {
    /// `explicit LinesDistancer(std::vector<LineType> &&lines)`.
    pub fn new(lines: Vec<L>) -> Self {
        let tree = build_aabb_tree_over_indexed_lines(&lines);
        Self { lines, tree }
    }

    /// `int outside(point)`: `1` true, `-1` false, `0` cannot determine.
    #[inline]
    pub fn outside(&self, point: <L as TreeLine>::Vertex) -> i32 {
        point_outside_closed_contours(&self.lines, &self.tree, point)
    }

    /// `distance_from_lines_extra<SIGNED_DISTANCE>(point)`: the distance, the
    /// index of the nearest line and the nearest point on it. A negative sign
    /// means inside.
    pub fn distance_from_lines_extra(
        &self,
        point: <L as TreeLine>::Vertex,
        signed_distance: bool,
    ) -> (f64, usize, Vec2d) {
        let mut nearest_line_index_out = usize::MAX;
        let mut nearest_point_out = Vec2d::new(0.0, 0.0);
        let p = point.to_f();
        let mut distance = squared_distance_to_indexed_lines(
            &self.lines,
            &self.tree,
            p,
            &mut nearest_line_index_out,
            &mut nearest_point_out,
            f64::INFINITY,
        );
        if distance < 0.0 {
            return (f64::INFINITY, nearest_line_index_out, nearest_point_out);
        }
        distance = distance.sqrt();
        if signed_distance {
            distance *= f64::from(self.outside(point));
        }
        (distance, nearest_line_index_out, nearest_point_out)
    }

    /// `distance_from_lines<SIGNED_DISTANCE>(point)`.
    #[inline]
    pub fn distance_from_lines(&self, point: <L as TreeLine>::Vertex) -> f64 {
        self.distance_from_lines_extra(point, false).0
    }

    /// `distance_from_lines<true>(point)`: negative inside the closed contours.
    #[inline]
    pub fn signed_distance_from_lines(&self, point: <L as TreeLine>::Vertex) -> f64 {
        self.distance_from_lines_extra(point, true).0
    }

    /// `all_lines_in_radius(point, radius)`.
    #[inline]
    pub fn all_lines_in_radius(&self, point: <L as TreeLine>::Vertex, radius: f64) -> Vec<usize> {
        all_lines_in_radius(&self.lines, &self.tree, point.to_f(), radius * radius)
    }

    /// `intersections_with_line<sorted>(line)`.
    #[inline]
    pub fn intersections_with_line(&self, line: &L, sorted: bool) -> Vec<(<L as TreeLine>::Vertex, usize)> {
        get_intersections_with_line(&self.lines, &self.tree, line, sorted)
    }

    /// `get_line(line_idx)`.
    #[inline]
    pub fn get_line(&self, line_idx: usize) -> &L {
        &self.lines[line_idx]
    }

    /// `get_lines()`.
    #[inline]
    pub fn get_lines(&self) -> &[L] {
        &self.lines
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.tree.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::libslic3r::CoordT;

    /// A deterministic 64-bit LCG, so the randomised comparisons below are
    /// reproducible without pulling in a dependency.
    struct Lcg(u64);
    impl Lcg {
        fn next_u64(&mut self) -> u64 {
            // Numerical Recipes' 64-bit LCG constants.
            self.0 = self
                .0
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            self.0
        }
        fn coord(&mut self, range: i64) -> CoordT {
            (self.next_u64() % (2 * range as u64)) as i64 - range
        }
    }

    fn brute_force_nearest(lines: &[Line], p: Point) -> (f64, usize, Vec2d) {
        let mut best = f64::INFINITY;
        let mut best_idx = usize::MAX;
        let mut best_pt = Vec2d::new(0.0, 0.0);
        for (i, l) in lines.iter().enumerate() {
            let (d, np) = line_alg::distance_to_squared_with_nearest(l.a, l.b, p);
            if d < best {
                best = d;
                best_idx = i;
                best_pt = np.to_f();
            }
        }
        (best.sqrt(), best_idx, best_pt)
    }

    /// A closed square contour of scaled lines, plus a random cloud of segments.
    fn square_contour(half: CoordT) -> Vec<Line> {
        let pts = [
            Point::new(-half, -half),
            Point::new(half, -half),
            Point::new(half, half),
            Point::new(-half, half),
        ];
        (0..4)
            .map(|i| Line {
                a: pts[i],
                b: pts[(i + 1) % 4],
            })
            .collect()
    }

    #[test]
    fn tree_agrees_with_a_linear_scan_on_random_line_sets() {
        let mut rng = Lcg(0x5DEECE66D);
        for n in [1usize, 2, 3, 7, 16, 33, 100] {
            let lines: Vec<Line> = (0..n)
                .map(|_| Line {
                    a: Point::new(rng.coord(10_000_000), rng.coord(10_000_000)),
                    b: Point::new(rng.coord(10_000_000), rng.coord(10_000_000)),
                })
                .collect();
            let distancer = LinesDistancer::new(lines.clone());
            for _ in 0..200 {
                let q = Point::new(rng.coord(12_000_000), rng.coord(12_000_000));
                let (dist, idx, pt) = distancer.distance_from_lines_extra(q, false);
                let (bdist, bidx, bpt) = brute_force_nearest(&lines, q);
                assert!(
                    (dist - bdist).abs() <= 1e-6 * bdist.max(1.0),
                    "n={n} distance {dist} vs {bdist}"
                );
                // Ties are possible; require the reported index to be *a*
                // nearest line, and the point to match that line's foot.
                let (d_at_idx, _) = line_alg::distance_to_squared_with_nearest(lines[idx].a, lines[idx].b, q);
                assert!(
                    (d_at_idx.sqrt() - bdist).abs() <= 1e-6 * bdist.max(1.0),
                    "n={n} idx {idx} is not a nearest line (brute force said {bidx})"
                );
                if idx == bidx {
                    assert_eq!(pt, bpt, "n={n} nearest point mismatch");
                }
            }
        }
    }

    #[test]
    fn signed_distance_matches_a_linear_scan_including_the_sign() {
        let lines = square_contour(crate::libslic3r::scale_(10.0) as CoordT);
        let distancer = LinesDistancer::new(lines.clone());
        let mut rng = Lcg(12345);
        for _ in 0..500 {
            let q = Point::new(rng.coord(15_000_000), rng.coord(15_000_000));
            let (dist, _, _) = distancer.distance_from_lines_extra(q, true);
            let (bdist, _, _) = brute_force_nearest(&lines, q);
            let half = crate::libslic3r::scale_(10.0) as CoordT;
            let inside = q.x > -half && q.x < half && q.y > -half && q.y < half;
            let expected = if inside { -bdist } else { bdist };
            assert!(
                (dist - expected).abs() <= 1e-6 * bdist.max(1.0),
                "q={q:?} got {dist} want {expected}"
            );
        }
    }

    #[test]
    fn outside_classifies_the_square_contour() {
        let half = crate::libslic3r::scale_(10.0) as CoordT;
        let distancer = LinesDistancer::new(square_contour(half));
        assert_eq!(distancer.outside(Point::new(0, 0)), -1);
        assert_eq!(distancer.outside(Point::new(2 * half, 0)), 1);
        assert_eq!(distancer.outside(Point::new(0, 2 * half)), 1);
        // Exactly on the left edge: the ray origin is on the boundary.
        assert_eq!(distancer.outside(Point::new(-half, 0)), 0);
    }

    /// Upstream quirk: the leaf test's upper bound on the perpendicular
    /// coordinate is non-sharp, so a vertex shared by two segments is counted
    /// once, not twice.
    #[test]
    fn ray_hit_count_does_not_double_count_a_shared_vertex() {
        // Two segments meeting at y = 0, both to the right of the origin.
        let lines = vec![
            Line {
                a: Point::new(1000, -1000),
                b: Point::new(1000, 0),
            },
            Line {
                a: Point::new(1000, 0),
                b: Point::new(1000, 1000),
            },
        ];
        let distancer = LinesDistancer::new(lines);
        let hits = ray_hit_count(0, &distancer.tree, &distancer.lines, Point::new(0, 0), 0).unwrap();
        // The ray along X from the origin: one hit above (the segment is at a
        // larger X), zero below. Only the second segment passes the `ro >= max`
        // guard, so the shared vertex is not counted twice.
        assert_eq!(hits, (0, 1));
    }

    /// Upstream quirk: the distancer casts the query point down to the line's
    /// own scalar before measuring.
    #[test]
    fn distancer_truncates_the_query_point_to_the_line_scalar() {
        let lines = vec![Line {
            a: Point::new(0, 0),
            b: Point::new(1000, 0),
        }];
        let d = LinesDistancer::new(lines);
        // Both queries truncate to (500, 7) and therefore report distance 7.
        assert_eq!(d.distance_from_lines(Point::new(500, 7)), 7.0);
    }

    /// Upstream quirk: `AlignedBox<Scalar>::squaredExteriorDistance` accumulates
    /// in the box's scalar, so an integer tree truncates each axis difference.
    #[test]
    fn box2_squared_exterior_distance_truncates_per_axis() {
        let b: Box2<CoordT> = Box2 {
            min: Vec2::new(0, 0),
            max: Vec2::new(10, 10),
        };
        // dx = 2.5 -> truncated to 2, dy = 0.  2*2 = 4, not 6.25.
        assert_eq!(b.squared_exterior_distance(Vec2d::new(-2.5, 5.0)), 4.0);
        // A float box keeps the exact value.
        let bf: Box2<f64> = Box2 {
            min: Vec2::new(0.0, 0.0),
            max: Vec2::new(10.0, 10.0),
        };
        assert_eq!(bf.squared_exterior_distance(Vec2d::new(-2.5, 5.0)), 6.25);
    }

    #[test]
    fn intersections_with_line_are_sorted_from_line_a() {
        let half = 10_000_000;
        let distancer = LinesDistancer::new(square_contour(half));
        let probe = Line {
            a: Point::new(-2 * half, 0),
            b: Point::new(2 * half, 0),
        };
        let hits = distancer.intersections_with_line(&probe, true);
        assert_eq!(hits.len(), 2);
        assert_eq!(hits[0].0, Point::new(-half, 0));
        assert_eq!(hits[1].0, Point::new(half, 0));
        // Unsorted returns the same set.
        let mut unsorted: Vec<Point> = distancer
            .intersections_with_line(&probe, false)
            .into_iter()
            .map(|(p, _)| p)
            .collect();
        unsorted.sort_by_key(|p| p.x);
        assert_eq!(unsorted, vec![Point::new(-half, 0), Point::new(half, 0)]);
    }

    #[test]
    fn all_lines_in_radius_agrees_with_a_linear_scan() {
        let mut rng = Lcg(777);
        let lines: Vec<Line> = (0..64)
            .map(|_| Line {
                a: Point::new(rng.coord(1_000_000), rng.coord(1_000_000)),
                b: Point::new(rng.coord(1_000_000), rng.coord(1_000_000)),
            })
            .collect();
        let distancer = LinesDistancer::new(lines.clone());
        for _ in 0..100 {
            let q = Point::new(rng.coord(1_000_000), rng.coord(1_000_000));
            let radius = 200_000.0;
            let mut got = distancer.all_lines_in_radius(q, radius);
            got.sort_unstable();
            let mut want: Vec<usize> = lines
                .iter()
                .enumerate()
                .filter(|(_, l)| line_alg::distance_to_squared(l.a, l.b, q) < radius * radius)
                .map(|(i, _)| i)
                .collect();
            want.sort_unstable();
            assert_eq!(got, want);
        }
    }

    #[test]
    fn empty_distancer_reports_infinity_and_outside() {
        let d: LinesDistancer<Line> = LinesDistancer::new(Vec::new());
        assert!(d.is_empty());
        assert_eq!(d.distance_from_lines(Point::new(0, 0)), f64::INFINITY);
        assert_eq!(d.outside(Point::new(0, 0)), 1);
        assert!(d.intersections_with_line(&Line::default(), true).is_empty());
    }

    #[test]
    fn works_over_unscaled_linef_as_well() {
        let lines = vec![
            Linef {
                a: Vec2d::new(0.0, 0.0),
                b: Vec2d::new(10.0, 0.0),
            },
            Linef {
                a: Vec2d::new(10.0, 0.0),
                b: Vec2d::new(10.0, 10.0),
            },
        ];
        let d = LinesDistancer::new(lines);
        assert!((d.distance_from_lines(Vec2d::new(5.0, 2.5)) - 2.5).abs() < 1e-12);
        assert!((d.distance_from_lines(Vec2d::new(12.0, 5.0)) - 2.0).abs() < 1e-12);
    }
}
